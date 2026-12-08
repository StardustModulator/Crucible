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
/** True when no column of R points nearly along the camera's line of sight (so every axis reads). */
const readable = (R: Mat, yaw = -0.9, pitch = 0.45, lim = 0.8) => {
  const c = [Math.cos(pitch) * Math.cos(yaw), Math.cos(pitch) * Math.sin(yaw), Math.sin(pitch)];
  return colsOf(R).every((a) => Math.abs(dot(a, c)) < lim);
};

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
    { test: (p, { A, B, C }) => Math.abs(p - dist(A, B)) < 0.15 && Math.abs(dist(A, B) - dist(B, C)) > 0.3, hint: () => [note([-4.5, -3.3], 'B to C, not A', 15)] },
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
    // the two legs of p → q (a leg of length 0 is left out, so no arrow is ever drawn with no length)
    const legs: El2[] = [
      ...(v[0] !== 0 ? [arr(p, [q[0], p[1]], 'hint', `${v[0] > 0 ? '+' : '−'}${Math.abs(v[0])} across`, 2)] : []),
      ...(v[1] !== 0 ? [arr([q[0], p[1]], q, 'hint', `${v[1] > 0 ? '+' : '−'}${Math.abs(v[1])} up`, 2)] : []),
    ];
    return [
      [ring(p, 0.4), ring(r, 0.4)],
      legs,
      [zone(add2(r, v))],
      [v[0] !== 0 ? arr(r, [r[0] + v[0], r[1]], 'hint', undefined, 2.5) : arr(r, [r[0], r[1] + v[1]], 'hint', undefined, 2.5)],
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
    // tails anywhere on the panel grid (both dots inside ±2.6); at least one matching pair sits ≥ 2 away
    // from where v is drawn, so "the same vector can start anywhere" is plain to see
    const fits = (t: V2, w: V2) => [t, add2(t, w)].every((p) => Math.abs(p[0]) <= 2.6 && Math.abs(p[1]) <= 2.6);
    const spots = (w: V2) => [-2, -1, 0, 1, 2].flatMap((x) => [-2, -1, 0, 1, 2].map((y): V2 => [x, y])).filter((t) => fits(t, w) && fits(t, v)); // v fits too: hint 4 draws v from each tail
    const tails = kinds.map((k): V2 => { const s = spots(pvVec(k, v)); return s.length ? r.pick(s) : pvTail(pvVec(k, v)); });
    const j0 = kinds.findIndex((k) => k.startsWith('same'));
    if (!kinds.some((k, j) => k.startsWith('same') && dist(tails[j]!, pvTail(v)) >= 2)) tails[j0] = r.pick(spots(v).filter((t) => dist(t, pvTail(v)) >= 2));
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
// tails far enough apart that no pair of drawn arrows meets, for every v, turn and card (checked over all cases)
const IV_P1: V2 = [-1.0, -0.5], IV_P2: V2 = [0.8, 0.6];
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
    arr(add2([-3.6, 0], IV_P1), add2(add2([-3.6, 0], IV_P1), v), 'given', undefined, 2.5), arr(add2([-3.6, 0], IV_P2), add2(add2([-3.6, 0], IV_P2), v), 'given', undefined, 2.5),
    // the letters sit beside the shafts (below the lower arrow, above the upper one), never on them
    txt(add2(add2([-3.6, 0], add2(IV_P1, sc2(v, 0.5))), sc2(normalize([-v[1], v[0]]), -0.45)), 'v', 'given', 16),
    txt(add2(add2([-3.6, 0], add2(IV_P2, sc2(v, 0.5))), sc2(normalize([-v[1], v[0]]), 0.45)), 'v', 'given', 16),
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
      const v: V2 = [r.int(-2, 2), r.int(-2, 2)], t: V2 = [r.int(2, 4), r.int(-2, 2) || 1], p: V2 = [-4.5, r.int(1, 2)];
      // p_y + t_y ≤ 3 keeps the shifted plate inside the top of the view
      if (Math.abs(v[0]) + Math.abs(v[1]) < 2 || norm(add2(v, t)) > 4.2 || p[1] + t[1] > 3) continue;
      return { v, t, p };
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
  generate: (r) => {
    for (;;) {
      const i: RfZI = { o: [r.pick([-0.5, 0, 0.5]), r.pick([-0.5, 0, 0.5]), r.pick([1, 1.2])], a: r.pick([30, 120, -60, -150]), b: r.pick([45, -45]) };
      if (readable(rfR(i), -0.55, 0.16, 0.86) && readable(mul(MIR, rfR(i)), -0.55, 0.16, 0.86)) return i;
    }
  },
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
  widget: (i) => ({ k: 'point3', start: add3(mir(i.o), [1.4, 1.6, -0.4]), snap: 0.05 }),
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
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map((k) => scene3([...mapTriad(k, [0, 0, 0]), t3([0, 0, -1.25], MAPS[k].txt)], { ...CARD_VIEW, distance: 4.2, target: [0, 0, -0.3] })) }),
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
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'scale'), hint: () => [t3([0, 0, -2.4], 'longer: not rigid', 'hint')] },
  ],
});

// P3: mirror v and w; where is the cross product of the images?
type RfXI = { a: number; b: number; k: number };
const rfVW = ({ a, b, k }: RfXI): [V3, V3] => { const R = axisRot('z', 90 * k); return [P3(mulV(R, [1.2, 0, a])), P3(mulV(R, [0, 1.1, b]))]; };
/** The camera turns with the pair (seen as for k = 1), so v, w and Mv, Mw never line up on screen. */
const rfYaw = (i: RfXI) => -0.8 + (i.k - 1) * PI / 2;
const rfX = defineProbe<RfXI, V3>({
  id: 'rigid.reflection-not-rigid/cross-of-images', concept: 'rigid.reflection-not-rigid', pattern: 'place-point', prompt: 'Place the tip of Mv × Mw.', difficulty: 3,
  generate: (r) => ({ a: r.pick([0.6, 0.9]), b: r.pick([0.5, 0.8]), k: r.int(0, 3) }),
  scene: (i) => {
    const [v, w] = rfVW(i), c = cross(v, w);
    return scene3([
      mirrorPlane, t3(P3(mulV(axisRot('z', 90 * (i.k - 1)), [-2.2, 2.2, 0.05])), 'mirror z = 0', 'fixed'),
      ar3(O3, v, 'given', 'v'), ar3(O3, w, 'given', 'w'), ar3(O3, P3(c), 'fixed', 'v × w', 2),
      ar3(O3, mir(v), 'accent', 'Mv'), ar3(O3, mir(w), 'accent', 'Mw'),
    ], { distance: 7, target: [0, 0, 0], pitch: 0.22, yaw: rfYaw(i) });
  },
  widget: (i) => ({ k: 'point3', start: P3(mulV(axisRot('z', 90 * (i.k - 1)), [1.6, -1.6, -0.8])), snap: 0.05 }),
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
// a strongly unequal L (foot 1.6, stem 2.8), so its mirror image never looks like a turned copy
const LSH: V2[] = ([[-1, -1.2], [0.6, -1.2], [0.6, -0.4], [-0.2, -0.4], [-0.2, 1.6], [-1, 1.6]] as V2[]).map((p) => sc2(add2(p, [0.2, -0.2]), 1.1));
type RtKind = 'turn' | 'turn2' | 'mirror' | 'scale' | 'shear';
const rtShape = (k: RtKind, rot: number): V2[] => LSH.map((p): V2 => {
  const q: V2 = k === 'mirror' ? [-p[0], p[1]] : k === 'scale' ? sc2(p, 0.65) : k === 'shear' ? [p[0] + 0.6 * p[1], p[1]] : p;
  return rot2v(rot, q);
});
const rtPic = (k: RtKind, rot: number): Pic => (o, s) => [...panelGrid(o, s), poly(rtShape(k, rot).map((p) => T(o, s, p)), 'accent', true, true, 2.5), dot2(T(o, s, rtShape(k, rot)[1]!), 'accent', undefined, 5)];
const rtStart: Pic = (o, s) => [...panelGrid(o, s), poly(LSH.map((p) => T(o, s, p)), 'given', true, true, 2.5), dot2(T(o, s, LSH[1]!), 'given', undefined, 5), txt(T(o, s, [0, -2.55]), 'stays on table', 'fixed', 13)];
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
const compass = (at: V3 = [-2.4, -1.8, 0], L = 0.6): El3[] => triad(colsOf(I3), at, L);
/** A point3 widget start that sits to the right of the action for the default camera. */
const SIDE: V3 = [2.1, 1.7, 0.4];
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
      { k: 'axis3', point: O3, dir: AXV[i.ax], length: 3.6, role: 'accent' }, ...spin3(sc3(AXV[i.ax], -1.5), sc3(AXV[i.ax], Math.sign(i.deg)), 0.3), t3(sc3(AXV[i.ax], -1.9), `${sgnDeg(i.deg)} about ${i.ax}`, 'accent'),
    ], VIEW3);
  },
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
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
  misconceptions: [{ test: (p, { bad }) => p.length === 4 - bad.filter(Boolean).length && p.every((j) => !bad[j]), hint: () => [t3([0, 0, -2.4], 'pick NOT rigid', 'hint')] }],
});

// ═════════════ rigid.preserves-dot ═════════════
// P1: a parallelogram with its two diagonal lengths; g turns and shifts it. Set the dot product of the images.
// The lengths of v₁ + v₂ and v₁ − v₂ fix v₁ · v₂; g keeps both lengths, so it keeps the dot product too.
type PdLenI = { a: number; b: number; th: number; phi: number; rot: number };
const PD_PAIRS: [number, number][] = [[5, 3], [4, 2], [6, 4], [5, 1], [3, 5], [2, 4], [6, 2], [3, 1], [4, 6], [1, 3], [2, 6]];
const pdVecs = ({ a, b, th, phi }: PdLenI) => { const s = sc2(dir2(th), a), d = sc2(dir2(th + phi), b); return { v1: sc2(add2(s, d), 0.5), v2: sc2(sub2(s, d), 0.5), s }; };
/** The "before" parallelogram on the left, its image under g on the right, both drawn at a scale that fits the longer diagonal. */
const PD_CB: V2 = [-4.4, -0.3], PD_CA: V2 = [4.0, -0.3];
const pdGeo = (i: PdLenI) => {
  const { v1, v2, s } = pdVecs(i), K = Math.min(1.2, 4.4 / Math.max(i.a, i.b)), k = (u: V2) => sc2(u, K), g = (u: V2) => rot2v(i.rot, u);
  return { O1: sub2(PD_CB, k(sc2(s, 0.5))), b1: k(v1), b2: k(v2), bs: k(s), O2: sub2(PD_CA, k(sc2(g(s), 0.5))), a1: k(g(v1)), a2: k(g(v2)), as: k(g(s)) };
};
const pdLen = defineProbe<PdLenI, number>({
  id: 'rigid.preserves-dot/from-lengths', concept: 'rigid.preserves-dot', pattern: 'set-value', prompt: 'Set the dot product g∗v₁ · g∗v₂.', difficulty: 3,
  generate: (r) => { const [a, b] = r.pick(PD_PAIRS); return { a, b, th: r.int(10, 30), phi: r.pick([70, 80, 100, 110]), rot: r.pick([35, -35, 50, -50, 140]) }; },
  scene: (i) => {
    const { O1, b1, b2, bs, O2, a1, a2, as } = pdGeo(i), d = sub2(b1, b2);
    return scene2([-8, -4.5, 8, 4.5],
      txt([PD_CB[0], 4.0], 'before', 'given', 16), txt([PD_CA[0], 4.0], 'after', 'given', 16),
      arr([-1.2, 3.4], [1.2, 3.4], 'fixed', 'rigid g', 2),
      poly([O1, add2(O1, b1), add2(O1, bs), add2(O1, b2)], 'fixed', true, true, 1),
      arr(O1, add2(O1, b1), 'given', 'v₁'), arr(O1, add2(O1, b2), 'given', 'v₂'),
      seg(O1, add2(O1, bs), 'accent', true, 2.5), seg(add2(O1, b2), add2(O1, b1), 'accent', true, 2.5),
      txt(add2(O1, add2(bs, sc2(dir2(i.th), 1.35))), `|v₁ + v₂| = ${i.a}`, 'accent', 16),
      txt(add2(O1, add2(b1, sc2(normalize(d), 0.6))), `|v₁ − v₂| = ${i.b}`, 'accent', 16),
      poly([O2, add2(O2, a1), add2(O2, as), add2(O2, a2)], 'fixed', true, true, 1),
      arr(O2, add2(O2, a1), 'given', 'g∗v₁'), arr(O2, add2(O2, a2), 'given', 'g∗v₂'));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ a, b }) => (a * a - b * b) / 4,
  reveal: (i) => {
    const { O2, a1, a2, as } = pdGeo(i), dd = sub2(a1, a2);
    const nrm = (u: V2): V2 => sc2(normalize([-u[1], u[0]]), 0.4);
    return [
      seg(O2, add2(O2, as), 'truth', true, 2.5), seg(add2(O2, a2), add2(O2, a1), 'truth', true, 2.5),
      txt(add2(add2(O2, sc2(as, 0.78)), nrm(as)), `${i.a}`, 'truth', 17),
      txt(add2(add2(O2, add2(a2, sc2(dd, 0.36))), nrm(dd)), `${i.b}`, 'truth', 17),
      truthText([0, -3.4], `(${i.a}² − ${i.b}²) ÷ 4 = ${n((i.a * i.a - i.b * i.b) / 4)}`, 20),
    ];
  },
  hints: (i) => {
    const { O1, bs, O2, a1, a2, as } = pdGeo(i);
    return [
      [ring(add2(O1, sc2(bs, 0.5)), 0.5), ring(add2(O2, sc2(as, 0.5)), 0.5)],
      [seg(O2, add2(O2, as), 'hint', true, 2), seg(add2(O2, a2), add2(O2, a1), 'hint', true, 2), note([PD_CA[0], -2.9], 'same diagonals', 14),
        note([0, 2.6], i.a > i.b ? 'long sum: positive' : 'long difference: negative', 15)],
      [note([0, -3.4], '(sum² − diff²) ÷ 4', 16)],
      [note([0, -3.95], `${i.a}² = ${i.a * i.a}, ${i.b}² = ${i.b * i.b}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p) => p === 0, hint: () => [note([0, -2.8], 'lengths kept, so dot kept', 15)] },
    { test: (p, { a, b }) => p === -(a * a - b * b) / 4, hint: () => [note([0, -2.8], 'sum² minus diff²', 15)] },
    { test: (p, { a, b }) => (p === a * b || p === a - b) && p !== (a * a - b * b) / 4, hint: () => [note([0, -2.8], 'use squares', 15)] },
    { test: (p, { a, b }) => Math.abs(p - (a * a - b * b) / 2) < 0.5 && a !== b, hint: () => [note([0, -2.8], 'divide by 4', 15)] },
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

// P3: the angle between v₁ and v₂ is shown; g turns and shifts them. Draw the image of v₂: the angle
// and its sense are kept, so g∗v₂ sits the same angle from g∗v₁, on the same side, with the same length.
type PdAngI = { a1: number; al: number; beta: number };
const PDA_P: V2 = [-3.6, -1], PDA_Q: V2 = [3.2, -0.6], PDA_L = 2.4;
const pdaDir = (i: PdAngI) => i.a1 + i.beta + i.al;
/** Signed angle (deg) from direction a to the arrow u, in (−180, 180]. */
const angTo = (a: number, u: readonly number[]) => wrap(Math.atan2(u[1]!, u[0]!) - a * DEG) / DEG;
const pdAng = defineProbe<PdAngI, V2>({
  id: 'rigid.preserves-dot/kept-angle', concept: 'rigid.preserves-dot', pattern: 'place-vector', prompt: 'Draw the image of v₂.', difficulty: 2,
  generate: (r) => ({ a1: r.int(0, 3) * 10, al: r.pick([45, 60, 120, 135]), beta: r.pick([50, 70, 100, 140, -60, -110]) }),
  scene: ({ a1, al, beta }) => {
    const p = PDA_P, q = PDA_Q;
    return scene2([-7, -3.6, 7, 3.6],
      txt([-3.6, 3.1], 'before', 'given', 16), txt([3.2, 3.1], 'after', 'given', 16),
      arr(p, add2(p, sc2(dir2(a1), PDA_L)), 'given', 'v₁'), arr(p, add2(p, sc2(dir2(a1 + al), PDA_L)), 'given', 'v₂'),
      { k: 'arc', c: p, r: 0.8, a0: a1 * DEG, a1: (a1 + al) * DEG, role: 'given', label: `${al}°` },
      dot2(q, 'accent', undefined, 5), arr(q, add2(q, sc2(dir2(a1 + beta), PDA_L)), 'accent', 'g∗v₁'),
      ...turnArrow([0, 1.2], 0.7, 0, beta, 'fixed'), txt([0, 2.5], `g turns ${sgnDeg(beta)}`, 'fixed', 15));
  },
  // start pointing back along −g∗v₁, short: never the answer, never its mirror
  widget: (i) => ({ k: 'vector', from: PDA_Q, start: add2(PDA_Q, sc2(dir2(i.a1 + i.beta + 180), 1.5)), snap: 0.1 }),
  truth: (i) => add2(PDA_Q, sc2(dir2(pdaDir(i)), PDA_L)),
  judge: (p, i) => {
    const u = sub2(p, PDA_Q), e = Math.abs(angTo(pdaDir(i), u)), de = Math.abs(norm(u) - PDA_L);
    return { ok: e <= 8 && de <= 0.4, err: Math.max(e / 8, de / 0.4) };
  },
  reveal: (i) => {
    const q = PDA_Q, b = i.a1 + i.beta;
    return [truthArrow(q, add2(q, sc2(dir2(pdaDir(i)), PDA_L)), 'g∗v₂'), { k: 'arc', c: q, r: 0.8, a0: b * DEG, a1: (b + i.al) * DEG, role: 'truth', label: `${i.al}°` }];
  },
  hints: (i) => {
    const p = PDA_P, q = PDA_Q, b = i.a1 + i.beta;
    return [
      [{ k: 'arc', c: p, r: 1.3, a0: i.a1 * DEG, a1: (i.a1 + i.al) * DEG, role: 'hint' }, note([-3.6, -2.9], 'this angle', 15)],
      [note([0, -2.6], 'g keeps angles', 15), ...turnArrow(p, 1.7, i.a1 + 8, i.al - 16, 'hint')],
      [...turnArrow(q, 1.4, b + 8, i.al - 16, 'hint'), note([0, -3.2], 'same sense: ↺', 15)],
      [{ k: 'arc', c: q, r: 0.8, a0: b * DEG, a1: (b + i.al) * DEG, role: 'hint', label: `${i.al}°` }, { k: 'circle', c: q, r: PDA_L, role: 'hint', dash: true }],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(angTo(i.a1 + i.beta - i.al, sub2(p, PDA_Q))) <= 8, hint: () => [note([3.2, -3.2], 'wrong side: a mirror', 15)] },
    { test: (p, i) => Math.abs(angTo(i.a1 + i.al, sub2(p, PDA_Q))) <= 8 && Math.abs(angTo(pdaDir(i), sub2(p, PDA_Q))) > 8, hint: () => [note([3.2, -3.2], 'v₂ turns too', 15)] },
    { test: (p, i) => Math.abs(angTo(pdaDir(i), sub2(p, PDA_Q))) <= 8 && Math.abs(norm(sub2(p, PDA_Q)) - PDA_L) > 0.4, hint: () => [note([3.2, -3.2], 'same length as v₂', 15)] },
  ],
});

// ═════════════ rigid.frames-to-frames ═════════════
type FfZI = { o: V3; a: number; b: number; ax2: Ax };
// tilt about x or y first, then turn about z: so z′ depends on both turns (32 directions, not 8)
const ffR = (i: FfZI) => turns([[i.ax2, i.b], ['z', i.a]]);
const ffZ = defineProbe<FfZI, V3>({
  id: 'rigid.frames-to-frames/z-image', concept: 'rigid.frames-to-frames', pattern: 'place-point', prompt: 'Place the tip of the image z′.', difficulty: 2,
  generate: (r) => {
    for (;;) { // every axis of the image frame (z′ above all) stays well off the line of sight
      const i: FfZI = { o: [r.pick([1, 1.5]), r.pick([0.5, 1, 1.5]), r.pick([0.5, 1])], a: r.pick([30, 60, 90, 120, 135, 150, -30, -60, -90, -120, -150, 180]), b: r.pick([45, 90, -45, -90, 135, -135]), ax2: r.pick<Ax>(['x', 'y']) };
      if (readable(ffR(i), -0.9, 0.45, 0.8)) return i; // 24 readable turns, 16 directions of z′
    }
  },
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
  reveal: (i) => { const Rz = axisRot('z', i.deg), R = mul(Rz, ffG0(i)), p = P3(mulV(Rz, i.p0)); return [...frame3(R, p, 'truth', 'B′', 0.8), { k: 'box3', g: pose3(R, p), half: [0.45, 0.3, 0.2], role: 'truth', opacity: 0.2 }]; }, // axis letters, so the learner can match each axis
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
    { test: (p, { kinds }) => kinds[p] === 'attached', hint: () => [note([0, -2.7], 'it rides along', 15)] },
    { test: (p, { kinds }) => kinds[p] === 'spun' || kinds[p] === 'slid', hint: () => [note([0, -2.7], 'it still moved', 15)] },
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
    { test: (t, { q }) => near3(t, q, 0.3), hint: () => [note([3, -3.3], 'q rides along', 15)] },
    { test: (t, { q, p }) => near3(t, add2(p, q), 0.3), hint: () => [note([3, -3.3], 'body turned too', 15)] },
  ],
});

// ═════════════ rigid.rotation-matrix ═════════════
type RmCI = { t1: [Ax, number]; t2: [Ax, number] };
const rmcR = (i: RmCI): Mat => clean(turns([i.t1, i.t2]));
const genTwoTurns = (r: Rng): RmCI => {
  const a1 = r.pick<Ax>(['x', 'y', 'z']), a2 = r.pick<Ax>((['x', 'y', 'z'] as Ax[]).filter((a) => a !== a1));
  return { t1: [a1, r.pick([90, -90])], t2: [a2, r.pick([90, -90, 180])] };
};
/** Where a block of 3D text sits: left of centre for the default camera. */
const TXT_AT: V3 = [-2.4, -1.2, 0.9];
const colTxt = (c: readonly number[]) => `(${c.map((x) => n(Math.round(x) + 0)).join(', ')})`;
const rmCols = defineProbe<RmCI, Mat>({
  id: 'rigid.rotation-matrix/columns-to-frame', concept: 'rigid.rotation-matrix', pattern: 'place-frame', prompt: 'Turn the ghost to frame B.', difficulty: 3,
  generate: genTwoTurns,
  scene: (i) => {
    const R = rmcR(i), c = colsOf(R);
    return scene3([
      floor3(4), ...frame3(I3, O3, 'fixed', 'A', 1.3),
      t3(add3(TXT_AT, [0, 0, 0.9]), 'columns of R_ab:'),
      t3(add3(TXT_AT, [0, 0, 0.6]), `x_B = ${colTxt(c[0]!)}`, 'x'), t3(add3(TXT_AT, [0, 0, 0.3]), `y_B = ${colTxt(c[1]!)}`, 'y'), t3(TXT_AT, `z_B = ${colTxt(c[2]!)}`, 'z'),
    ], { distance: 6, target: [0, 0, 0.5] });
  },
  widget: () => ({ k: 'frame3', start: pose3(I3) }),
  truth: (i) => pose3(rmcR(i)),
  reveal: (i) => frame3(rmcR(i), O3, 'truth', 'B', 1.1),
  hints: (i) => {
    const c = colsOf(rmcR(i));
    return [
      [t3(add3(TXT_AT, [0, 0, 1.2]), 'column j = B’s axis j', 'hint')],
      [ar3(O3, sc3(c[0]!, 1.2), 'hint', 'x_B', 4)],
      [ar3(O3, sc3(c[1]!, 1.2), 'hint', 'y_B', 4)],
      [path3(curl3(c[0]!, c[1]!, 0.6)), t3(sc3(c[2]!, 1.3), 'z_B = x_B × y_B', 'hint')],
    ];
  },
  misconceptions: [{ test: (g, i) => rotDist(rotOf(g), transpose(rmcR(i))) < 0.2 && rotDist(rmcR(i), transpose(rmcR(i))) > 0.3, hint: () => [t3([0, 0, -0.8], 'columns, not rows', 'hint')] }],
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
    floor3(5), ...frame3(I3, rowAt(0, 2), 'fixed', 'A', 1), ...frame3(rmcR(i), rowAt(1, 2), 'given', 'B', 1),
  ], { distance: 6, target: [0, 0, 0.3], yaw: ROW_YAW, pitch: 0.45 }),
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => scene2([-1.4, -1.2, 1.4, 1.2], ...mx(rmVariants(rmcR(i))[o]!, [-1.2, 0.93], { size: 18 }))) }),
  truth: (i) => i.opts.indexOf(0),
  reveal: (i) => frame3(rmcR(i), rowAt(1, 2), 'truth', undefined, 1.2),
  hints: (i) => {
    const c = colsOf(rmcR(i)), o: V3 = rowAt(1, 2);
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

// ═════════════ rigid.orthonormal-columns ═════════════
type OcI = { a: number; b: number };
const ocR = (i: OcI) => turns([['z', i.a], ['x', i.b]]);
const ocThird = defineProbe<OcI, V3>({
  id: 'rigid.orthonormal-columns/third-column', concept: 'rigid.orthonormal-columns', pattern: 'place-point', prompt: 'Place a third column r₃ that fits.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: OcI = { a: r.pick([0, 45, 90, 135, -45, -90]), b: r.pick([45, 90, -45, 135]) };
      const c = colsOf(ocR(i));
      if (readable(ocR(i)) && dist(add(c[2]!, c[2]!), [-1.2, 1.2, -1.2]) > 0.4) return i;
    }
  },
  scene: (i) => {
    const [r1, r2] = colsOf(ocR(i));
    return scene3([floor3(4), ...compass(), ar3(O3, sc3(r1!, 1.5), 'x', 'r₁', 3.5), ar3(O3, sc3(r2!, 1.5), 'y', 'r₂', 3.5), pt3(O3, 'given', undefined, 0.05),
      t3(add3(TXT_AT, [0, 0, 0.6]), 'each column: length 1'), t3(add3(TXT_AT, [0, 0, 0.3]), 'columns ⟂ each other'), t3(TXT_AT, 'drawn ×1.5', 'fixed')], VIEW3);
  },
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: (i) => sc3(colsOf(ocR(i))[2]!, 1.5),
  judge: (p, i) => { const t = sc3(colsOf(ocR(i))[2]!, 1.5), e = Math.min(dist(p, t), dist(p, sc3(t, -1))); return { ok: e <= 0.25, err: e }; },
  reveal: (i) => { const t = sc3(colsOf(ocR(i))[2]!, 1.5); return [ar3(O3, t, 'truth', 'r₃', 4), { k: 'arrow3', from: O3, to: sc3(t, -1), role: 'truth', width: 2, dash: true, label: 'or −r₃' }]; },
  hints: (i) => {
    const [r1, r2, r3] = colsOf(ocR(i)) as [V3, V3, V3];
    return [
      [ring3(O3, 0.25)],
      [path3(curl3(r1, r2, 0.8)), t3(sc3(add(r1, r2), 0.6), 'r₃ ⟂ this sweep', 'hint')],
      [{ k: 'axis3', point: O3, dir: r3, length: 4.2, role: 'hint' }],
      [{ k: 'sphere3', c: O3, r: 1.5, role: 'hint', opacity: 0.08 }, t3([0, 0, -1.75], 'length 1.5 here', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const [r1, r2] = colsOf(ocR(i)); return near3(p, sc3(add(r1!, r2!), 1.5), 0.4); }, hint: () => [t3([0, 0, -2.1], 'not between them', 'hint')] },
    { test: (p) => Math.abs(norm(p) - 1.5) > 0.4, hint: () => [t3([0, 0, -2.1], 'same length as r₁', 'hint')] }, // all drawn ×1.5
  ],
});

// P2: R turns e₁ to the shown arrow; place Rᵀ q.
type OcUI = { th: number; q: V2 };
const OCU_VIEW: View = [-5, -4.5, 7.5, 4.5];
const ocUndo = defineProbe<OcUI, V2>({
  id: 'rigid.orthonormal-columns/transpose-undoes', concept: 'rigid.orthonormal-columns', pattern: 'place-point', prompt: 'Where does Rᵀ send q?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const th = r.pick([90, -90, 45, -45, 135, -135]), q: V2 = [r.int(-3, 3), r.int(-3, 3)];
      if (norm(q) < 2 || norm(q) > 3.6) continue;
      if (dist(rot2v(-th, q), rot2v(th, q)) < 1) continue;
      return { th, q };
    }
  },
  scene: ({ th, q }) => {
    const c = Math.cos(th * DEG), s = Math.sin(th * DEG);
    return G(OCU_VIEW,
      arr([0, 0], [1.5, 0], 'fixed', 'e₁', 2), arr([0, 0], rot2v(th, [1.5, 0]), 'given', 'R e₁', 3),
      { k: 'arc', c: [0, 0], r: 0.7, a0: 0, a1: th * DEG, role: 'given' },
      dot2(q, 'accent', 'q', 7),
      txt([5.6, 3.7], 'R =', 'given', 20), ...mx([[c, -s], [s, c]], [4.7, 3.2], { size: 18 }),
      txt([5.6, 1.4], `turns ${sgnDeg(th)}`, 'given', 16));
  },
  widget: ({ q }) => ({ k: 'point', start: add2(q, [0.5, 0.5]), snap: 0.1 }),
  truth: ({ th, q }) => rot2v(-th, q),
  tolerance: 0.2,
  reveal: ({ th, q }) => [truthPoint(rot2v(-th, q), 'Rᵀq'), { k: 'arc', c: [0, 0], r: norm(q), a0: Math.atan2(q[1], q[0]), a1: Math.atan2(q[1], q[0]) - th * DEG, role: 'truth' }],
  hints: ({ th, q }) => [
    [ring(q, 0.4)],
    [note([5.6, 0.6], `Rᵀ turns ${sgnDeg(-th)}`, 15)],
    [{ k: 'circle', c: [0, 0], r: norm(q), role: 'hint', dash: true }],
    [{ k: 'arc', c: [0, 0], r: norm(q), a0: Math.atan2(q[1], q[0]), a1: Math.atan2(q[1], q[0]) - (th * DEG) / 2, role: 'hint' }],
  ],
  misconceptions: [
    { test: (p, { th, q }) => near3(p, rot2v(th, q), 0.3), hint: () => [note([5.6, -0.6], 'that is R q', 15)] },
    { test: (p, { th, q }) => !near3(p, rot2v(-th, q), 0.3) && (near3(p, [q[1], q[0]], 0.3) || near3(p, [q[0], -q[1]], 0.3)), hint: () => [note([5.6, -0.6], 'turn, don’t flip', 15)] },
  ],
});

// P3: which matrices satisfy RᵀR = I?
type OkK = 'rot' | 'rot45' | 'mirror' | 'long' | 'skew' | 'zero';
const H = Math.SQRT1_2;
const okMat = (k: OkK, R: Mat): Mat => {
  if (k === 'rot') return R;
  if (k === 'rot45') return clean(mul(R, rotZ(45 * DEG)));
  if (k === 'mirror') return R.map((row) => [row[0]!, row[1]!, -row[2]!]);
  if (k === 'long') return R.map((row) => [2 * row[0]!, row[1]!, row[2]!]);
  if (k === 'skew') return R.map((row) => [row[0]!, H * (row[0]! + row[1]!), row[2]!]);
  return R.map((row) => [row[0]!, 0, row[2]!]);
};
const okGood = (k: OkK) => k === 'rot' || k === 'rot45' || k === 'mirror';
type OkI = { kinds: OkK[]; Rs: Mat[] };
const okMx = (M: Mat, at: V2, o: Parameters<typeof mx>[2] = {}) => mx(r2(M), at, { w: 0.95, size: 17, ...o });
const okPick = defineProbe<OkI, number[]>({
  id: 'rigid.orthonormal-columns/pick-orthogonal', concept: 'rigid.orthonormal-columns', pattern: 'pick-picture', prompt: 'Pick every matrix with RᵀR = I.', difficulty: 2,
  generate: (r) => {
    const good = r.pick([1, 2, 3]);
    const kinds = r.shuffle<OkK>([...r.shuffle<OkK>(['rot', 'rot45', 'mirror']).slice(0, good), ...r.shuffle<OkK>(['long', 'skew', 'zero']).slice(0, 4 - good)]);
    return { kinds, Rs: kinds.map(() => quarterR(r)) };
  },
  scene: ({ kinds, Rs }) => scene2([-7.4, -3.4, 7.4, 2.6],
    ...kinds.flatMap((k, j) => [txt([-5.4 + 3.6 * j, 1.9], ABCD[j]!, 'given', 20), ...okMx(okMat(k, Rs[j]!), [-6.8 + 3.6 * j, 1.0])]),
    txt([0, -2.35], 'columns: unit length, ⟂', 'fixed', 15)),
  widget: ({ kinds, Rs }) => ({ k: 'pick', options: kinds.map((k, j) => scene2([-1.6, -1.2, 1.6, 1.2], ...okMx(okMat(k, Rs[j]!), [-1.43, 0.93]))) }),
  truth: ({ kinds }) => kinds.map((k, j) => (okGood(k) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, j) => (okGood(k) ? [poly(rectPts(-6.95 + 3.6 * j, -1.0, -3.95 + 3.6 * j, 1.15), 'truth', false, true, 3)] : [])),
  hints: ({ kinds, Rs }) => [
    kinds.map((_, j) => cellBox([-6.8 + 3.6 * j, 1.0], 0, 0, 2, 0, 0.95)),
    [note([0, 2.3], 'each column: length 1?', 15)],
    [note([0, -2.85], 'columns ⟂: dot 0?', 15)],
    // the sub-step: every column's squared length AND every pair's dot product (a skew matrix has unit
    // columns, so lengths alone would wave it through); a failing line is drawn in the accent colour
    kinds.flatMap((k, j) => {
      const c = colsOf(okMat(k, Rs[j]!)), r2n = (x: number) => n(Math.round(x * 100) / 100 + 0);
      const dots = [dot(c[0]!, c[1]!), dot(c[0]!, c[2]!), dot(c[1]!, c[2]!)];
      return [{ ...note([-5.4 + 3.6 * j, -1.2], `|cols|² ${c.map((v) => r2n(dot(v, v))).join(' ')}`, 13), role: c.some((v) => Math.abs(dot(v, v) - 1) > 1e-6) ? 'accent' : 'hint' } as El2,
        { ...note([-5.4 + 3.6 * j, -1.65], `dots ${dots.map(r2n).join(' ')}`, 13), role: dots.some((d) => Math.abs(d) > 1e-6) ? 'accent' : 'hint' } as El2];
    }),
  ],
  misconceptions: [
    { test: (p, { kinds }) => !p.some((j) => kinds[j] === 'mirror') && kinds.includes('mirror'), hint: () => [note([0, -3.2], 'a mirror passes too', 15)] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'skew'), hint: () => [note([0, -3.2], 'two columns not ⟂', 15)] },
  ],
});

// ═════════════ rigid.det-plus-one ═════════════
type DpI = { R: Mat; flip: number };
const dpCols = ({ R, flip }: DpI): V3[] => colsOf(R).map((c, j) => (j === flip ? sc3(c, -1) : c));
// P1: the columns of R are drawn; the learner builds the evidence for det R themselves: the tip of r₁ × r₂.
// It lands on r₃ (det R = +1) or opposite it (det R = −1), half the time each, shown in the reveal.
const dpSet = defineProbe<DpI, V3>({
  id: 'rigid.det-plus-one/set-det', concept: 'rigid.det-plus-one', pattern: 'place-point', prompt: 'Place the tip of r₁ × r₂.', difficulty: 2,
  generate: (r) => { for (;;) { const R = quarterR(r); if (readable(R, -0.9, 0.45, 0.85)) return { R, flip: r.pick([-1, -1, -1, 0, 1, 2]) }; } },
  scene: (i) => {
    const c = dpCols(i);
    return scene3([floor3(4), pt3(O3, 'fixed', undefined, 0.05), ...c.flatMap((v, j) => [ar3(O3, sc3(v, 1.4), (['x', 'y', 'z'] as const)[j]!, undefined, 3.5), t3(sc3(v, 1.6), ['r₁', 'r₂', 'r₃'][j]!, (['x', 'y', 'z'] as const)[j]!)]),
      t3(TXT_AT, 'R = [r₁ r₂ r₃]'), t3(add3(TXT_AT, [0, 0, -0.3]), 'det R = r₃ · (r₁ × r₂)', 'fixed'), t3(add3(TXT_AT, [0, 0, -0.6]), 'drawn ×1.4', 'fixed')], { distance: 6, target: [0, 0, 0.2] });
  },
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: (i) => { const c = dpCols(i); return sc3(cross(c[0]!, c[1]!), 1.4); },
  tolerance: 0.25,
  reveal: (i) => {
    const c = dpCols(i), d = Math.round(det(fromColsM(c)));
    return [ar3(O3, sc3(cross(c[0]!, c[1]!), 1.4), 'truth', 'r₁ × r₂', 4),
      t3(add3(TXT_AT, [0, 0, -0.9]), d > 0 ? 'r₁ × r₂ = r₃' : 'r₁ × r₂ = −r₃', 'truth'), t3(add3(TXT_AT, [0, 0, -1.2]), `det R = ${d > 0 ? '+1' : '−1'}`, 'truth')];
  },
  hints: (i) => {
    const c = dpCols(i), w = cross(c[0]!, c[1]!);
    return [
      [ring3(sc3(c[0]!, 1.4), 0.22), ring3(sc3(c[1]!, 1.4), 0.22)],
      [path3(curl3(c[0]!, c[1]!, 0.8)), ar3(P3(curl3(c[0]!, c[1]!, 0.8)[13]!), P3(curl3(c[0]!, c[1]!, 0.8)[14]!), 'hint', undefined, 2), t3(sc3(add(c[0]!, c[1]!), 0.65), 'curl r₁ → r₂', 'hint')],
      [{ k: 'axis3', point: O3, dir: P3(w), length: 4.2, role: 'hint' }, t3(add3(TXT_AT, [0, 0, 0.35]), '⟂ to r₁ and r₂', 'hint')],
      [ar3(O3, sc3(w, 0.6), 'hint', 'thumb', 4)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const c = dpCols(i); return near3(p, sc3(cross(c[0]!, c[1]!), -1.4)) && dot(cross(c[0]!, c[1]!), c[2]!) < 0; }, hint: () => [t3(add3(TXT_AT, [0, 0, -0.9]), 'r₃ may point the other way', 'hint')] },
    { test: (p, i) => { const c = dpCols(i); return near3(p, sc3(cross(c[0]!, c[1]!), -1.4)) && dot(cross(c[0]!, c[1]!), c[2]!) > 0; }, hint: () => [t3(add3(TXT_AT, [0, 0, -0.9]), 'curl r₁ toward r₂', 'hint')] },
  ],
});
const fromColsM = (c: readonly (readonly number[])[]): Mat => [0, 1, 2].map((i) => c.map((v) => v[i]!));

// P2: flip some axes of a right-handed frame; set the new determinant.
type DfI = { R: Mat; flips: number[] };
const dfFlip = defineProbe<DfI, number>({
  id: 'rigid.det-plus-one/flip-axes', concept: 'rigid.det-plus-one', pattern: 'set-value', prompt: 'Flip the marked axes: set the new det.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const R = quarterR(r); if (!readable(R, -0.9, 0.45, 0.85)) continue;
      const k = r.pick([1, 2, 3]);
      return { R, flips: r.shuffle([0, 1, 2]).slice(0, k).sort() };
    }
  },
  scene: ({ R, flips }) => {
    const c = colsOf(R);
    return scene3([
      floor3(4), t3(add3(TXT_AT, [0, 0, 0.3]), 'before: det = +1', 'fixed'),
      ...c.flatMap((v, j): El3[] => flips.includes(j)
        ? [{ k: 'arrow3', from: O3, to: sc3(v, 1.3), role: 'fixed', width: 1.5, dash: true }, ar3(O3, sc3(v, -1.3), (['x', 'y', 'z'] as const)[j]!, undefined, 3.5), t3(sc3(v, -1.5), `−${'xyz'[j]} (flipped)`, 'accent')]
        : [ar3(O3, sc3(v, 1.3), (['x', 'y', 'z'] as const)[j]!, undefined, 3.5), t3(sc3(v, 1.5), 'xyz'[j]!, (['x', 'y', 'z'] as const)[j]!)]),
    ], { distance: 6, target: [0, 0, 0.1] });
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 1, start: 0, display: 'slider' }),
  truth: ({ flips }) => (flips.length % 2 === 0 ? 1 : -1),
  reveal: ({ flips }) => [t3(add3(TXT_AT, [0, 0, -0.3]), `${flips.map(() => '(−1)').join('·')} = ${flips.length % 2 === 0 ? '+1' : '−1'}`, 'truth')],
  hints: ({ R, flips }) => [
    flips.map((j) => ring3(sc3(colsOf(R)[j]!, -1.3), 0.22)),
    [t3(add3(TXT_AT, [0, 0, -0.3]), 'each flip: × (−1)', 'hint')],
    [t3(add3(TXT_AT, [0, 0, -0.6]), `${flips.length} flip${flips.length > 1 ? 's' : ''}`, 'hint')],
    [t3(add3(TXT_AT, [0, 0, -0.9]), `(+1)${flips.map(() => '·(−1)').join('')}`, 'hint')],
  ],
  misconceptions: [
    { test: (p, { flips }) => p === -1 && flips.length === 2, hint: () => [t3([0, 0, -1.4], 'two flips cancel', 'hint')] },
    { test: (p) => p === 0 || Math.abs(p) === 2, hint: () => [t3([0, 0, -1.4], 'still orthonormal: ±1', 'hint')] },
  ],
});

// P3: which frames have det R = +1? (pictures in the stage, matrices on the cards)
type DkI = { Rs: Mat[]; bad: boolean[] };
const dpPick = defineProbe<DkI, number[]>({
  id: 'rigid.det-plus-one/pick-frames', concept: 'rigid.det-plus-one', pattern: 'pick-picture', prompt: 'Pick every frame with det R = +1.', difficulty: 3,
  generate: (r) => {
    const nb = r.pick([1, 2, 3]), bad = r.shuffle([0, 1, 2, 3].map((k) => k < nb));
    const Rs = bad.map((b) => { let R = quarterR(r); while (!readable(R, ROW_YAW, 0.62, 0.75)) R = quarterR(r); if (!b) return R; const c = r.int(0, 2); return R.map((row) => row.map((x, j) => (j === c ? -x : x))); });
    return { Rs, bad };
  },
  scene: ({ Rs }) => scene3(Rs.flatMap((R, k) => [...triad(colsOf(R), rowAt(k), 1), t3(under(rowAt(k)), ABCD[k]!)]), { ...ROW_VIEW, pitch: 0.62 }),
  widget: ({ Rs }) => ({ k: 'pick', options: Rs.map((R) => scene2([-1.6, -1.2, 1.6, 1.2], ...mx(R, [-1.2, 0.93], { size: 17 }))) }),
  truth: ({ bad }) => bad.map((b, j) => (b ? -1 : j)).filter((j) => j >= 0),
  reveal: ({ bad }) => bad.flatMap((b, j): El3[] => (b ? [] : [{ k: 'sphere3', c: rowAt(j), r: 1.25, role: 'truth', opacity: 0.12 }])),
  hints: ({ Rs }) => [
    [t3([0, 0, 2.0], 'right-handed ⇔ +1', 'hint')],
    Rs.map((R, k) => path3(curl3(colsOf(R)[0]!, colsOf(R)[1]!, 0.55, 14, rowAt(k)))),
    [t3([0, 0, -2.2], 'z follows curl?', 'hint')],
    Rs.map((R, k) => ar3(rowAt(k), add3(rowAt(k), sc3(cross(colsOf(R)[0]!, colsOf(R)[1]!), 0.7)), 'hint', undefined, 4)),
  ],
  misconceptions: [{ test: (p, { bad }) => p.some((j) => bad[j]), hint: () => [t3([0, 0, -2.6], 'a mirror gives −1', 'hint')] }],
});

// ═════════════ rigid.so3 ═════════════
type SoK = 'rot' | 'rot45' | 'id' | 'mirror' | 'double' | 'skew' | 'shear';
// 'shear' keeps det = +1 but its columns are not orthonormal, so checking det alone is not enough
const SO_SHEAR: Mat = [[1, 1, 0], [0, 1, 0], [0, 0, 1]];
const soMat = (k: SoK, R: Mat): Mat => k === 'id' ? I3 : k === 'double' ? R.map((row) => row.map((x) => 2 * x)) : k === 'shear' ? clean(mul(R, SO_SHEAR))
  : okMat(k === 'rot' ? 'rot' : k === 'rot45' ? 'rot45' : k === 'mirror' ? 'mirror' : 'skew', R);
const soGood = (k: SoK) => k === 'rot' || k === 'rot45' || k === 'id';
const soColSq = (M: Mat) => colsOf(M).map((c) => n(Math.round(dot(c, c) * 100) / 100)).join(', ');
type SoI = { kinds: SoK[]; Rs: Mat[] };
const soPick = defineProbe<SoI, number[]>({
  id: 'rigid.so3/pick-members', concept: 'rigid.so3', pattern: 'pick-picture', prompt: 'Pick every matrix in SO(3).', difficulty: 2,
  generate: (r) => {
    const good = r.pick([1, 2, 2, 3]);
    const kinds = r.shuffle<SoK>([...r.shuffle<SoK>(['rot', 'rot45', 'id']).slice(0, good), ...r.shuffle<SoK>(['mirror', 'double', 'skew', 'shear']).slice(0, 4 - good)]);
    return { kinds, Rs: kinds.map(() => quarterR(r)) };
  },
  scene: ({ kinds, Rs }) => scene2([-7.4, -3.3, 7.4, 2.7],
    ...kinds.flatMap((k, j) => [txt([-5.4 + 3.6 * j, 1.9], ABCD[j]!, 'given', 20), ...okMx(soMat(k, Rs[j]!), [-6.8 + 3.6 * j, 1.0])]),
    txt([0, -2.15], 'SO(3): RᵀR = I and det R = +1', 'fixed', 15)),
  widget: ({ kinds, Rs }) => ({ k: 'pick', options: kinds.map((k, j) => scene2([-1.6, -1.2, 1.6, 1.2], ...okMx(soMat(k, Rs[j]!), [-1.43, 0.93]))) }),
  truth: ({ kinds }) => kinds.map((k, j) => (soGood(k) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, j) => (soGood(k) ? [poly(rectPts(-6.95 + 3.6 * j, -1.0, -3.95 + 3.6 * j, 1.15), 'truth', false, true, 3)] : [])),
  hints: ({ kinds, Rs }) => [
    kinds.map((_, j) => cellBox([-6.8 + 3.6 * j, 1.0], 0, 0, 2, 2, 0.95)),
    [note([0, 2.35], 'columns, then det', 15)],
    [note([0, -2.6], 'unit, ⟂ columns? det?', 15)],
    kinds.flatMap((k, j) => [note([-5.4 + 3.6 * j, -1.15], `|cols|² ${soColSq(soMat(k, Rs[j]!))}`, 13), note([-5.4 + 3.6 * j, -1.6], `det ${n(Math.round(det(soMat(k, Rs[j]!)) * 100) / 100)}`, 13)]),
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'mirror'), hint: () => [note([0, -3.0], 'det −1 is out', 15)] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'shear'), hint: () => [note([0, -3.0], 'det 1, not ⟂', 15)] },
    { test: (p, { kinds }) => !p.some((j) => kinds[j] === 'id') && kinds.includes('id'), hint: () => [note([0, -3.0], 'I is a rotation too', 15)] },
  ],
});

// P2: one column of a mirror frame must be fixed; drag it so the frame is in SO(3).
type SfI = { R: Mat; j: number };
const soFix = defineProbe<SfI, V3>({
  id: 'rigid.so3/fix-mirror', concept: 'rigid.so3', pattern: 'place-point', prompt: 'Move the marked column so R ∈ SO(3).', difficulty: 2,
  generate: (r) => { for (;;) { const R = quarterR(r); if (readable(R, -0.9, 0.45, 0.85)) return { R, j: r.int(0, 2) }; } },
  scene: ({ R, j }) => {
    const c = colsOf(R);
    return scene3([floor3(4), ...compass(),
      ...c.flatMap((v, k): El3[] => k === j
        ? [{ k: 'arrow3', from: O3, to: sc3(v, -1.4), role: 'accent', width: 3.5, dash: true }, t3(sc3(v, -1.65), `r${'₁₂₃'[k]} (move me)`, 'accent')]
        : [ar3(O3, sc3(v, 1.4), (['x', 'y', 'z'] as const)[k]!, undefined, 3.5), t3(sc3(v, 1.6), `r${'₁₂₃'[k]}`, (['x', 'y', 'z'] as const)[k]!)]),
      t3(TXT_AT, 'now det R = −1', 'fixed')], VIEW3);
  },
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: ({ R, j }) => sc3(colsOf(R)[j]!, 1.4),
  reveal: ({ R, j }) => [ar3(O3, sc3(colsOf(R)[j]!, 1.4), 'truth', `r${'₁₂₃'[j]}`, 4)],
  hints: ({ R, j }) => {
    const c = colsOf(R), a = c[(j + 1) % 3]!, b = c[(j + 2) % 3]!;
    return [
      [ring3(sc3(c[j]!, -1.4), 0.22)],
      [t3(add3(TXT_AT, [0, 0, 0.35]), 'keep ⟂, flip handedness', 'hint')],
      [{ k: 'axis3', point: O3, dir: c[j]!, length: 4, role: 'hint' }],
      [path3(curl3(a, b, 0.8)), t3(sc3(add(a, b), 0.65), `curl r${'₁₂₃'[(j + 1) % 3]} → r${'₁₂₃'[(j + 2) % 3]}`, 'hint')],
    ];
  },
  misconceptions: [{ test: (p, { R, j }) => near3(p, sc3(colsOf(R)[j]!, -1.4), 0.3), hint: () => [t3([0, 0, -1.4], 'it must change', 'hint')] }],
});

// P3: which n makes SO(n) fit the motion?
type SnK = 'card' | 'dial' | 'satellite' | 'joint';
const soN = defineProbe<{ k: SnK }, number>({
  id: 'rigid.so3/which-n', concept: 'rigid.so3', pattern: 'count', prompt: 'Set n: these turns form SO(n).', difficulty: 1,
  generate: (r) => ({ k: r.pick<SnK>(['card', 'dial', 'satellite', 'joint']) }),
  scene: ({ k }) => (k === 'card' || k === 'dial')
    ? scene2([-5, -3.2, 5, 3.2], { k: 'grid', step: 1, role: 'fixed' },
      k === 'card' ? bodyEl({ t: 20 * DEG, x: 0, y: 0 }, rectPts(-1.6, -1, 1.6, 1), 'given') : { k: 'circle', c: [0, 0], r: 1.6, role: 'given', fill: true },
      k === 'dial' ? seg([0, 0], [0, 1.4], 'given', false, 4) : dot2([1.2, 0.6], 'accent', undefined, 6),
      ...turnArrow([0, 0], 2.3, 30, 120, 'accent'), ...turnArrow([0, 0], 2.3, 210, 120, 'accent'),
      txt([0, -2.8], k === 'card' ? 'card spins flat' : 'dial turns', 'given', 18))
    : scene3([
      floor3(4),
      ...(k === 'satellite'
        ? [{ k: 'box3', g: pose3(turns([['z', 30], ['x', 20]]), [0, 0, 1]), half: [0.6, 0.35, 0.25], role: 'given', opacity: 0.35 } as El3, t3([0, 0, 2.3], 'satellite tumbles')]
        : [{ k: 'sphere3', c: [0, 0, 0.6], r: 0.3, role: 'given', opacity: 0.6 } as El3, seg3([0, 0, 0.6], [0.6, 0.4, 1.6], 'given'), seg3([0, 0, 0], [0, 0, 0.3], 'given'), t3([0, 0, 2.3], 'ball joint')]),
      ...spin3([0, 0, k === 'satellite' ? 1 : 0.6], [1, 0, 0], 0.75), ...spin3([0, 0, k === 'satellite' ? 1 : 0.6], [0, 1, 0], 0.85), ...spin3([0, 0, k === 'satellite' ? 1 : 0.6], [0, 0, 1], 0.95),
    ], { distance: 6, target: [0, 0, 0.8] }),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ k }) => (k === 'card' || k === 'dial' ? 2 : 3),
  reveal: ({ k }) => (k === 'card' || k === 'dial') ? [truthText([0, 2.8], 'SO(2): plane turns', 18)] : [{ k: 'text3', at: [0, 0, -0.6], text: 'SO(3): space turns', role: 'truth' }],
  hints: ({ k }) => (k === 'card' || k === 'dial')
    ? [[ring([0, 0], 0.5)], [note([0, 2.8], 'how many coordinates?', 15)], [note([-3.6, 0], 'x and y', 16)], [arr([0, 0], [2, 0], 'hint', 'x', 2), arr([0, 0], [0, 2], 'hint', 'y', 2)]]
    : [[ring3([0, 0, k === 'satellite' ? 1 : 0.6], 0.4)], [t3([0, 0, -0.4], 'how many coordinates?', 'hint')], [t3([0, 0, -0.8], 'x, y and z', 'hint')], [ar3([0, 0, 0.6], [1.2, 0, 0.6], 'hint', 'x'), ar3([0, 0, 0.6], [0, 1.2, 0.6], 'hint', 'y'), ar3([0, 0, 0.6], [0, 0, 1.8], 'hint', 'z')]],
  misconceptions: [{ test: (p, { k }) => p === (k === 'card' || k === 'dial' ? 1 : 2), hint: ({ k }) => (k === 'card' || k === 'dial') ? [note([0, -2.2], 'n counts axes', 15)] : [t3([0, 0, -1.2], 'n counts axes', 'hint')] }],
});

// ═════════════ rigid.so3-group ═════════════
type SgI = { t1: [Ax, number]; t2: [Ax, number] };
const sgR = (i: SgI) => clean(turns([i.t1, i.t2]));
const turnTxt = (t: readonly [Ax, number]) => `${sgnDeg(t[1])} about ${t[0]}`;
const sgOne = defineProbe<SgI, Mat>({
  id: 'rigid.so3-group/compose', concept: 'rigid.so3-group', pattern: 'place-frame', prompt: 'Turn the ghost by both turns, in order.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a1 = r.pick<Ax>(['x', 'y', 'z']), a2 = r.pick<Ax>((['x', 'y', 'z'] as Ax[]).filter((a) => a !== a1));
      const i: SgI = { t1: [a1, r.pick([90, -90])], t2: [a2, r.pick([90, -90])] };
      if (readable(sgR(i), -0.9, 0.45, 0.9)) return i;
    }
  },
  scene: (i) => scene3([
    floor3(4), ...refAxes(O3, 1.2, true), t3([0, 0, -0.35], 'dashed: start', 'fixed'),
    t3(add3(TXT_AT, [0, 0, 0.6]), 'fixed axes:'), t3(add3(TXT_AT, [0, 0, 0.3]), `1st: ${turnTxt(i.t1)}`, 'accent'), t3(TXT_AT, `2nd: ${turnTxt(i.t2)}`, 'accent'),
  ], { distance: 6, target: [0, 0, 0.4] }),
  widget: () => ({ k: 'frame3', start: pose3(I3) }),
  truth: (i) => pose3(sgR(i)),
  reveal: (i) => { const { w, theta } = logSO3(sgR(i)); return [...frame3(sgR(i), O3, 'truth', undefined, 1.2), { k: 'axis3', point: O3, dir: w, length: 4, role: 'truth' }, t3(sc3(w, 1.9), `one turn: ${Math.round(theta / DEG)}°`, 'truth')]; },
  hints: (i) => {
    const R1 = axisRot(i.t1[0], i.t1[1]);
    return [
      [ring3(sc3(AXV[i.t1[0]], 1.2), 0.2)],
      [...spin3(sc3(AXV[i.t1[0]], 1.5), sc3(AXV[i.t1[0]], Math.sign(i.t1[1])), 0.3, 'hint'), t3(sc3(AXV[i.t1[0]], 1.9), 'first', 'hint')],
      [t3(add3(TXT_AT, [0, 0, -0.35]), '2nd axis: fixed', 'hint')],
      frame3(R1, O3, 'hint', 'after 1st', 0.9),
    ];
  },
  misconceptions: [{ test: (g, i) => rotDist(rotOf(g), clean(turns([i.t2, i.t1]))) < 0.2, hint: () => [t3([0, 0, -1.0], 'order matters here', 'hint')] }],
});

// P2: place the frame that undoes the rotation.
const sgUndo = defineProbe<SgI, Mat>({
  id: 'rigid.so3-group/undo', concept: 'rigid.so3-group', pattern: 'place-frame', prompt: 'Turn the ghost to Rᵀ, which undoes R.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a1 = r.pick<Ax>(['x', 'y', 'z']), a2 = r.pick<Ax>((['x', 'y', 'z'] as Ax[]).filter((a) => a !== a1));
      const i: SgI = { t1: [a1, r.pick([90, -90])], t2: [a2, r.pick([90, -90])] };
      if (readable(transpose(sgR(i)), ROW_YAW, 0.45, 0.9) && rotDist(sgR(i), transpose(sgR(i))) > 0.3) return i;
    }
  },
  scene: (i) => scene3([
    floor3(5), ...frame3(sgR(i), rowAt(1, 2), 'given', 'R', 1), t3(under(rowAt(1, 2), -0.6), `R: ${turnTxt(i.t1)},`, 'given'), t3(under(rowAt(1, 2), -0.9), `then ${turnTxt(i.t2)}`, 'given'),
    t3(under(rowAt(0, 2), -0.6), 'Rᵀ = ?', 'accent'),
  ], { distance: 6.5, target: [0, 0, 0.3], yaw: ROW_YAW, pitch: 0.45 }),
  widget: () => ({ k: 'frame3', start: pose3(I3, rowAt(0, 2)) }),
  truth: (i) => pose3(transpose(sgR(i)), rowAt(0, 2)),
  reveal: (i) => frame3(transpose(sgR(i)), rowAt(0, 2), 'truth', 'Rᵀ', 1.1),
  hints: (i) => [
    [t3(add3(rowAt(0, 2), [0, 0, 1.6]), 'Rᵀ R = I', 'hint')],
    [t3(add3(rowAt(0, 2), [0, 0, 1.9]), 'last turn first', 'hint')],
    [t3(add3(rowAt(0, 2), [0, 0, 2.2]), `${turnTxt([i.t2[0], -i.t2[1]])}, then ${turnTxt([i.t1[0], -i.t1[1]])}`, 'hint')],
    frame3(axisRot(i.t2[0], -i.t2[1]), rowAt(0, 2), 'hint', 'step 1', 0.8),
  ],
  misconceptions: [
    { test: (g, i) => rotDist(rotOf(g), sgR(i)) < 0.2, hint: () => [t3([0, 0, -1.0], 'that is R again', 'hint')] },
    { test: (g, i) => rotDist(rotOf(g), clean(turns([[i.t1[0], -i.t1[1]], [i.t2[0], -i.t2[1]]]))) < 0.2, hint: () => [t3([0, 0, -1.0], 'reverse the order', 'hint')] },
  ],
});

// P3: a set of 3×3 maps of the plane (each a turn about z, a mirror in a vertical plane, or a stretch) is
// drawn on top; each card tests one group rule on members of that set. Pick every rule that fails.
// The set changes per seed, so which rules fail changes too (mirrors: closure, identity; small turns:
// closure; turns 0°…180°: closure and inverses; stretches by 2ⁿ: inverses). Grouping never fails.
type SgRule = 'closure' | 'identity' | 'inverse' | 'assoc';
type SgSet = 'mirrors' | 'small' | 'half' | 'stretch';
type SgSetI = { set: SgSet; rules: SgRule[]; A: number; B: number };
const SG_TITLE: Record<SgRule, string> = { closure: 'closure', identity: 'identity', inverse: 'inverses', assoc: 'grouping' };
const SG_Q: Record<SgRule, string> = { closure: 'AB in set?', identity: 'I in set?', inverse: 'A⁻¹ in set?', assoc: '(AB)C = A(BC)?' };
const SG_SETS: Record<SgSet, { label: string; fails: SgRule[] }> = {
  mirrors: { label: 'mirrors (det −1)', fails: ['closure', 'identity'] },
  small: { label: 'turns |θ| ≤ 90°', fails: ['closure'] },
  half: { label: 'turns 0° … 180°', fails: ['closure', 'inverse'] },
  stretch: { label: 'stretch ×2ⁿ, n ≥ 0', fails: ['inverse'] },
};
const SG_TOP = 5.1; // centre height of the set picture above the cards
/** A small L (the thing each map moves), drawn at o with scale s. */
const sgL: V2[] = [[0, 0], [0.7, 0], [0.7, 0.22], [0.22, 0.22], [0.22, 1.1], [0, 1.1]];
const sgShape = (o: V2, s: number, f: (p: V2) => V2, role: Role, opacity?: number): El2 => ({ ...poly(sgL.map((p) => T(o, s, f(p))), role, true, true, 2), ...(opacity !== undefined ? { opacity } : {}) });
const mirLine = (o: V2, s: number, deg: number, role: Role, label?: string): El2[] => {
  const u = dir2(deg);
  return [{ ...seg(T(o, s, sc2(u, -1.6)), T(o, s, sc2(u, 1.6)), role, true, 2) }, ...(label ? [txt(T(o, s, sc2(u, 1.95)), label, role, 15)] : [])];
};
const flipAcross = (deg: number) => (p: V2): V2 => rot2v(2 * deg, [p[0], -p[1]]);
/** The set itself, drawn above the cards. */
const sgSetEls = (i: SgSetI): El2[] => {
  const o: V2 = [-3.5, SG_TOP], lab = txt([5.2, SG_TOP + 0.2], SG_SETS[i.set].label, 'accent', 18), head = txt([5.2, SG_TOP - 0.6], 'the set', 'fixed', 14);
  if (i.set === 'mirrors') return [lab, head, sgShape(o, 1, (p) => p, 'given'), ...[0, 60, 120].flatMap((d) => [...mirLine(o, 1, d, 'fixed'), sgShape(o, 1, flipAcross(d), 'accent', 0.5)])];
  if (i.set === 'stretch') return [lab, head, ...[1, 2, 4].map((k) => sgShape([o[0] - 1.6, SG_TOP - 1.2], 0.55 * k, (p) => p, k === 1 ? 'given' : 'accent', k === 1 ? undefined : 0.5)),
    txt([o[0] + 1.6, SG_TOP - 0.9], '×1, ×2, ×4 …', 'accent', 15)];
  const [a0, span] = i.set === 'small' ? [-90, 180] : [0, 180];
  return [lab, head, { k: 'arc', c: o, r: 1.2, a0: a0 * DEG, a1: (a0 + span) * DEG, role: 'accent', wedge: true }, sgShape(o, 1, (p) => p, 'given'),
    txt(add2(o, sc2(dir2(a0), 1.6)), `${a0}°`, 'accent', 13), txt(add2(o, sc2(dir2(a0 + span), 1.6)), `${a0 + span}°`, 'accent', 13)];
};
/** Card pictures: the members each rule test uses (A, B …), never the result. */
const sgCard = (i: SgSetI, k: SgRule): Pic => (o, s) => {
  const top = txt(T(o, s, [0, 2.2]), SG_TITLE[k], 'given', 20), q = txt(T(o, s, [0, -2.45]), SG_Q[k], 'given', 17);
  const c = T(o, s, [0, -0.1]);
  if (k === 'assoc') return [top, q, ...['A', 'B', 'C'].map((t, j) => txt(T(o, s, [(j - 1) * 1.1, 0]), t, 'accent', 24)), txt(T(o, s, [0, -1.0]), 'any three', 'fixed', 14)];
  if (k === 'identity') return [top, q, sgShape(c, s, (p) => sub2(p, [0.35, 0.55]), 'given'), txt(T(o, s, [0, -1.25]), 'I: no change', 'fixed', 14)];
  if (i.set === 'mirrors') {
    if (k === 'closure') return [top, q, ...mirLine(c, s, 20, 'accent', 'A'), ...mirLine(c, s, 80, 'accent', 'B')];
    return [top, q, ...mirLine(c, s, 30, 'accent', 'A'), sgShape(c, s, (p) => p, 'given'), sgShape(c, s, flipAcross(30), 'accent', 0.5)];
  }
  if (i.set === 'stretch') {
    const sq = (m: number, role: Role, lab: string): El2[] => [poly(rectPts(c[0] - 0.3 * m * s, c[1] - 0.3 * m * s, c[0] + 0.3 * m * s, c[1] + 0.3 * m * s), role, false, true, 2), txt([c[0] + 0.3 * m * s + 0.15, c[1] + 0.3 * m * s], lab, role, 14)];
    return k === 'closure' ? [top, q, ...sq(1, 'given', ''), ...sq(2, 'accent', 'A: ×2'), ...sq(4, 'accent', 'B: ×4')] : [top, q, ...sq(1, 'given', ''), ...sq(2, 'accent', 'A: ×2')];
  }
  if (k === 'closure') return [top, q, ...turnArrow(c, 1.0, 0, i.A, 'accent', `A: ${i.A}°`), ...turnArrow(c, 1.6, i.A, i.B, 'accent', `B: ${i.B}°`), seg(c, add2(c, [1.8, 0]), 'fixed', true, 1)];
  return [top, q, ...turnArrow(c, 1.2, 0, i.A, 'accent', `A: ${i.A}°`), seg(c, add2(c, [1.8, 0]), 'fixed', true, 1)];
};
const SG_VIEW: View = [-14.1, -4.3, 14.1, 7.0];
const sgFails = (i: SgSetI) => i.rules.map((k, j) => (SG_SETS[i.set].fails.includes(k) ? j : -1)).filter((j) => j >= 0);
const sgMirror = defineProbe<SgSetI, number[]>({
  id: 'rigid.so3-group/mirror-set', concept: 'rigid.so3-group', pattern: 'pick-picture', prompt: 'Pick every group rule this set breaks.', difficulty: 3,
  generate: (r) => {
    const set = r.pick<SgSet>(['mirrors', 'mirrors', 'small', 'half', 'stretch']);
    const [A, B] = set === 'half' ? [r.pick([100, 120, 150]), r.pick([100, 120, 150])] : [r.pick([50, 60, 70, 80]), r.pick([50, 60, 70, 80])];
    return { set, rules: r.shuffle<SgRule>(['closure', 'identity', 'inverse', 'assoc']), A, B };
  },
  scene: (i) => ({ ...panelScene(i.rules.map((k) => sgCard(i, k)), ABCD, 0.95, sgSetEls(i)), view: SG_VIEW }),
  widget: (i) => ({ k: 'pick', options: i.rules.map((k) => miniScene(sgCard(i, k))) }),
  truth: (i) => sgFails(i),
  reveal: (i) => {
    const O = panelO(4), s = 0.95, at = (k: SgRule) => O[i.rules.indexOf(k)]!, c = (k: SgRule) => T(at(k), s, [0, -0.1]);
    const res: Record<SgRule, El2[]> = {
      assoc: [txt(T(at('assoc'), s, [0, 1.1]), 'always: kept', 'truth', 15)],
      identity: [txt(T(at('identity'), s, [0, 1.3]), i.set === 'mirrors' ? 'det I = 1: out' : i.set === 'stretch' ? '×1 = ×2⁰: in' : '0°: in', 'truth', 15)],
      closure: i.set === 'mirrors' ? [...turnArrow(c('closure'), 1.0, 20, 120, 'truth', 'AB: a turn')]
        : i.set === 'stretch' ? [txt(T(at('closure'), s, [0, 1.4]), 'AB = ×8: in', 'truth', 15)]
        : [...turnArrow(c('closure'), 2.2, 0, i.A + i.B, 'truth', `AB: ${i.A + i.B}°`)],
      inverse: i.set === 'mirrors' ? [txt(T(at('inverse'), s, [0, 1.4]), 'A⁻¹ = A: in', 'truth', 15)]
        : i.set === 'stretch' ? [poly(rectPts(c('inverse')[0] - 0.15 * s, c('inverse')[1] - 0.15 * s, c('inverse')[0] + 0.15 * s, c('inverse')[1] + 0.15 * s), 'truth', false, true, 2.5), txt(T(at('inverse'), s, [0, 1.4]), '×½: out', 'truth', 15)]
        : [...turnArrow(c('inverse'), 1.7, 0, -i.A, 'truth', `A⁻¹: −${i.A}°`)],
    };
    return [...i.rules.flatMap((k) => res[k]), ...sgFails(i).map((j) => poly(rectPts(O[j]![0] - 3.15, -3.15, O[j]![0] + 3.15, 3.15), 'truth', false, true, 4))];
  },
  hints: (i) => {
    const O = panelO(4), at = (k: SgRule) => O[i.rules.indexOf(k)]!, nAt = (k: SgRule, dy: number) => add2(at(k), [0, dy]);
    return [
      [ring([-3.5, SG_TOP], 1.9), note([0, -3.75], 'test each rule', 15)],
      [note(nAt('closure', 1.1), i.set === 'mirrors' ? 'det(AB) = ?' : i.set === 'stretch' ? '×2 then ×4 = ?' : `${i.A}° + ${i.B}° = ?`, 15)],
      [note(nAt('identity', 1.1), i.set === 'mirrors' ? 'det I = ?' : i.set === 'stretch' ? 'I = ×2⁰' : 'I: turn 0°', 15),
        note(nAt('inverse', 1.1), i.set === 'mirrors' ? 'flip back: A' : i.set === 'stretch' ? 'undo ×2: ×½' : `undo: −${i.A}°`, 15)],
      [note(nAt('closure', 1.6), i.set === 'mirrors' ? '(−1)(−1) = 1' : i.set === 'stretch' ? '= ×8' : `= ${i.A + i.B}°`, 15),
        note(nAt('assoc', 1.1), 'matrices: always', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.some((j) => i.rules[j] === 'assoc'), hint: () => [note([0, -3.75], 'matrix products associate', 15)] },
    { test: (p, i) => i.set === 'mirrors' && p.some((j) => i.rules[j] === 'inverse'), hint: () => [note([0, -3.75], 'Aᵀ: also mirror', 15)] },
    { test: (p, i) => i.set !== 'mirrors' && p.some((j) => i.rules[j] === 'identity'), hint: () => [note([0, -3.75], 'doing nothing is allowed', 15)] },
    { test: (p, i) => SG_SETS[i.set].fails.includes('closure') && !p.some((j) => i.rules[j] === 'closure'), hint: () => [note([0, -3.75], 'check AB stays inside', 15)] },
  ],
});

// ═════════════ rigid.configuration-space ═════════════
type CsTopI = { w: number; tilt: number; tq: number };
const csR = (i: CsTopI, t: number) => turns([['z', i.w * t], ['x', i.tilt]]);
const CS_TOP: V3 = [0, 0, 1];
const csTopEls = (R: Mat, role: Role, opacity = 0.2): El3[] => [ // a faint plate, so the top's axes show through it
  { k: 'box3', g: pose3(R, CS_TOP), half: [0.55, 0.3, 0.06], role, opacity },
  seg3(add3(CS_TOP, sc3(colsOf(R)[2]!, -0.9)), add3(CS_TOP, sc3(colsOf(R)[2]!, 0.7)), role === 'given' ? 'given' : role),
];
const CS_SIDE: V3 = [1.9, 1.5, 1];
const csTop = defineProbe<CsTopI, Mat>({
  id: 'rigid.configuration-space/top-later', concept: 'rigid.configuration-space', pattern: 'place-frame', prompt: 'Turn the ghost to the frame R(t) later.', difficulty: 3,
  cause: 1.6,
  generate: (r) => {
    for (;;) {
      const i: CsTopI = { w: r.pick([45, 60, 90, -45, -90]), tilt: r.pick([0, 30, -30]), tq: r.pick([2, 3]) };
      if (Math.abs(i.w * i.tq) <= 270 && readable(csR(i, i.tq), -0.9, 0.45, 0.9)) return i;
    }
  },
  scene: (i, t) => scene3([
    floor3(5), seg3([0, 0, 0], sc3(add(CS_TOP, sc3(colsOf(csR(i, 0))[2]!, -0.9)), 1), 'fixed', true),
    ...csTopEls(csR(i, t), 'given'), ...frame3(csR(i, t), CS_TOP, 'given', undefined, 0.9),
    ...spin3(add3(CS_TOP, sc3(colsOf(csR(i, 0))[2]!, 0.8)), sc3(colsOf(csR(i, 0))[2]!, Math.sign(i.w)), 0.3),
    t3(add3(TXT_AT, [0, 0, 0.6]), `spins ${Math.abs(i.w)}°/s`), t3(add3(TXT_AT, [0, 0, 0.3]), `now: t = ${n(Math.round(t * 10) / 10)} s`, 'accent'),
    t3(add3(CS_SIDE, [0, 0, 1.1]), `R(${i.tq}) = ?`, 'accent'),
  ], { distance: 7, target: [0.6, 0.5, 0.9] }),
  widget: () => ({ k: 'frame3', start: pose3(I3, CS_SIDE) }),
  truth: (i) => pose3(csR(i, i.tq), CS_SIDE),
  reveal: (i) => frame3(csR(i, i.tq), CS_SIDE, 'truth', `R(${i.tq})`, 0.9),
  hints: (i) => [
    [ring3(add3(CS_TOP, sc3(colsOf(csR(i, 1))[0]!, 0.9)), 0.2)],
    [t3(add3(TXT_AT, [0, 0, -0.1]), `${i.tq} s → ${Math.abs(i.w * i.tq)}° total`, 'hint')],
    [t3(add3(TXT_AT, [0, 0, -0.4]), i.tilt ? `${i.w * i.tq > 0 ? '+' : '−'}${Math.abs(i.w * i.tq)}° about z, then tilt` : `turn about z only`, 'hint')],
    [{ k: 'frame3', g: pose3(turns([['z', i.w * i.tq]]), CS_SIDE), len: 0.7, role: 'hint', label: 'spin part' }],
  ],
  misconceptions: [
    { test: (g, i) => rotDist(rotOf(g), csR(i, 1)) < 0.2, hint: () => [t3([0, 0, -0.5], `that is R(1)`, 'hint')] },
    { test: (g, i) => rotDist(rotOf(g), csR({ ...i, w: -i.w }, i.tq)) < 0.2 && rotDist(rotOf(g), csR(i, i.tq)) > 0.2, hint: () => [t3([0, 0, -0.5], 'spin is reversed', 'hint')] },
  ],
});

// P2: which set lists every configuration exactly once? A configuration space must match the body's
// configurations one-to-one: no set that repeats a configuration (ℝ for an angle) or leaves some out.
type CsK = 'ball' | 'wheel' | 'puck' | 'drone';
/** One card: the set, whether it fits, a reveal line (≤ 3 words) and a wrong-answer note (≤ 5 words). */
type CsOpt = { t: string; ok: boolean; rv: string; why: (deg: number) => string };
const csOk = (t: string): CsOpt => ({ t, ok: true, rv: t, why: () => '' });
const csNo = (t: string, rv: string, why: string | ((deg: number) => string)): CsOpt => ({ t, ok: false, rv, why: typeof why === 'string' ? () => why : why });
const CS_OPTS: Record<CsK, CsOpt[]> = {
  wheel: [csOk('[0°, 360°)'), csOk('SO(2)'),
    csNo('ℝ', '✗ ℝ: repeats', (d) => `${d + 360}° is ${d}° again`), csNo('[0°, 720°)', '✗ [0°, 720°): repeats', (d) => `${d + 360}° is ${d}° again`),
    csNo('[0°, 180°)', '✗ [0°, 180°): misses', 'misses 180° to 360°')],
  ball: [csOk('SO(3)'), csNo('3×3 matrices', '✗ matrices: too many', 'most matrices are not turns'),
    csNo('unit vectors in ℝ³', '✗ vectors: no spin', 'misses the spin about it'), csNo('ℝ³', '✗ ℝ³: never moves', 'its centre never moves')],
  puck: [csOk('ℝ²'), csNo('ℝ', '✗ ℝ: misses y', 'it slides in x and y'), csNo('ℝ³', '✗ ℝ³: no height', 'it never leaves the table'),
    csNo('ℝ² × SO(2)', '✗ SO(2): never turns', 'it never turns')],
  drone: [csOk('ℝ³ × SO(3)'), csNo('ℝ³', '✗ ℝ³: misses turns', 'it turns as well'), csNo('SO(3)', '✗ SO(3): misses moves', 'it moves as well'),
    csNo('ℝ³ × SO(2)', '✗ SO(2): misses tilts', 'it tilts as well'), csNo('ℝ² × SO(3)', '✗ ℝ²: misses height', 'it climbs as well')],
};
const WH_C: V3 = [0, 0, 0.9], WH_R = 1.1;
const csKindEls = (k: CsK, deg: number): El3[] => {
  if (k === 'ball') return [{ k: 'sphere3', c: [0, 0, 0.5], r: 0.22, role: 'fixed', opacity: 0.7 }, { k: 'box3', g: pose3(turns([['y', 30], ['z', 30]]), [0.35, 0.2, 1.1]), half: [0.12, 0.12, 0.6], role: 'given', opacity: 0.5 }, seg3([0, 0, 0], [0, 0, 0.3], 'given'),
    ...spin3([0, 0, 0.5], [1, 0, 0], 0.7), ...spin3([0, 0, 0.5], [0, 1, 0], 0.8), ...spin3([0, 0, 0.5], [0, 0, 1], 0.9), t3([0, 0, 2.2], 'turns about pivot')];
  if (k === 'wheel') {
    // one marked spoke: three angle names, one and the same position
    const u: V3 = [Math.cos(deg * DEG), Math.sin(deg * DEG), 0], tip = add3(WH_C, sc3(u, WH_R));
    return [{ k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 2.8, role: 'fixed' },
      path3(Array.from({ length: 36 }, (_, j) => add3(WH_C, [WH_R * Math.cos((j * 10) * DEG), WH_R * Math.sin((j * 10) * DEG), 0])), 'given', true),
      seg3(WH_C, add3(WH_C, [WH_R, 0, 0]), 'fixed', true), t3(add3(WH_C, [WH_R + 0.3, 0, 0]), '0°', 'fixed'),
      { k: 'box3', g: pose3(turns([['z', deg]]), add3(WH_C, sc3(u, WH_R / 2))), half: [WH_R / 2, 0.05, 0.05], role: 'given', opacity: 0.9 }, pt3(tip, 'accent', undefined, 0.08),
      t3(add3(tip, [0, 0, 0.3]), `${deg}°`, 'accent'), t3(add3(tip, [0, 0, 0.58]), `${deg + 360}°`, 'accent'), t3(add3(tip, [0, 0, 0.86]), `${deg - 360}°`, 'accent'),
      ...spin3([0, 0, 2.0], [0, 0, 1], 0.3), t3([0, 0, 2.45], 'wheel spins freely')];
  }
  if (k === 'puck') return [{ k: 'box3', g: pose3(I3, [0, 0, 0.08]), half: [0.4, 0.4, 0.08], role: 'given', opacity: 0.5 }, ar3([0, 0, 0.1], [1.1, 0, 0.1], 'accent'), ar3([0, 0, 0.1], [0, 1.1, 0.1], 'accent'), t3([0, 0, 1.3], 'slides, never turns')];
  return [{ k: 'box3', g: pose3(turns([['z', 20]]), [0, 0, 1.2]), half: [0.5, 0.5, 0.1], role: 'given', opacity: 0.5 }, ar3([0, 0, 1.2], [1, 0, 1.2], 'accent'), ar3([0, 0, 1.2], [0, 1, 1.2], 'accent'), ar3([0, 0, 1.2], [0, 0, 2], 'accent'),
    ...spin3([0, 0, 1.2], [0, 0, 1], 0.8), ...spin3([0, 0, 1.2], [1, 0, 0], 0.7), t3([0, 0, 2.4], 'flies and turns')];
};
type CsWI = { k: CsK; deg: number; opts: number[] };
const csOpt = (i: CsWI, p: number) => CS_OPTS[i.k][i.opts[p]!]!;
const csWhich = defineProbe<CsWI, number>({
  id: 'rigid.configuration-space/which-set', concept: 'rigid.configuration-space', pattern: 'pick-picture', prompt: 'Which set lists every configuration exactly once?', difficulty: 2,
  generate: (r) => {
    const k = r.pick<CsK>(['wheel', 'wheel', 'ball', 'puck', 'drone']), L = CS_OPTS[k];
    const good = r.pick(L.flatMap((o, j) => (o.ok ? [j] : []))), bad = r.shuffle(L.flatMap((o, j) => (o.ok ? [] : [j]))).slice(0, 3);
    return { k, deg: r.pick([30, 45, 60, 120]), opts: r.shuffle([good, ...bad]) };
  },
  scene: ({ k, deg }) => scene3([floor3(4), ...csKindEls(k, deg)], { distance: 6, target: [0, 0, 0.9] }),
  widget: (i) => ({ k: 'choice', options: i.opts.map((_, p) => { const t = csOpt(i, p).t; return scene2([-2, -1, 2, 1], { k: 'text', at: [0, 0], text: t, size: t.length > 11 ? 20 : 28 }); }) }),
  truth: (i) => i.opts.findIndex((_, p) => csOpt(i, p).ok),
  reveal: (i) => [
    { k: 'text3', at: [0, 0, -0.5], text: csOpt(i, i.opts.findIndex((_, p) => csOpt(i, p).ok)).t, role: 'truth', size: 17 },
    t3([0, 0, -0.85], i.k === 'wheel' ? 'each angle once' : i.k === 'ball' ? 'each turn once' : i.k === 'puck' ? 'each spot once' : 'each pose once', 'truth'),
    ...i.opts.flatMap((_, p) => (csOpt(i, p).ok ? [] : [csOpt(i, p).rv])).map((rv, j) => t3([0, 0, -1.2 - 0.3 * j], rv, 'given')),
  ],
  hints: ({ k, deg }) => [
    [ring3(k === 'puck' ? [0, 0, 0.1] : k === 'wheel' ? add3(WH_C, sc3([Math.cos(deg * DEG), Math.sin(deg * DEG), 0], WH_R)) : k === 'ball' ? [0, 0, 0.5] : [0, 0, 1.2], 0.35)],
    [t3([0, 0, -0.4], 'what can change?', 'hint')],
    [t3([0, 0, -0.75], k === 'wheel' ? 'list each once' : k === 'puck' ? 'position only' : k === 'drone' ? 'position and turn' : 'only a turn', 'hint')],
    [t3([0, 0, -1.1], k === 'wheel' ? `${deg}° = ${deg + 360}°` : k === 'puck' ? 'x and y' : k === 'ball' ? 'any 3D turn' : 'x, y, z plus a turn', 'hint')],
  ],
  misconceptions: [{ test: (p, i) => !csOpt(i, p).ok, hint: (i, p) => [t3([0, 0, -1.5], p === undefined ? 'list each once' : csOpt(i, p).why(i.deg), 'hint')] }],
});

// P3: sketch θ(t) of a swinging door from strobe snapshots.
type CsDK = 'steady' | 'slows' | 'swing' | 'late';
const csTheta = (k: CsDK, t: number) => k === 'steady' ? 90 * t : k === 'slows' ? 90 * (1 - (1 - t) ** 2) : k === 'swing' ? 90 * Math.sin(PI * t) : 90 * t * t;
const DX0 = 1.5, DX1 = 9.5, DY = 3 / 90;
const HINGE: V2 = [-7.5, -2.2];
const csDoor = defineProbe<{ k: CsDK }, number[]>({
  id: 'rigid.configuration-space/door-curve', concept: 'rigid.configuration-space', pattern: 'sketch-curve', prompt: 'Sketch the door angle θ over time.', difficulty: 2,
  generate: (r) => ({ k: r.pick<CsDK>(['steady', 'slows', 'swing', 'late']) }),
  scene: ({ k }) => scene2([-9.5, -3.2, 10.5, 3.8],
    dot2(HINGE, 'given', undefined, 6), txt(add2(HINGE, [-0.2, -0.45]), 'hinge', 'given', 14), seg(HINGE, add2(HINGE, [5.5, 0]), 'fixed', true, 1.2),
    ...[0, 0.25, 0.5, 0.75, 1].flatMap((t): El2[] => {
      const th = csTheta(k, t), tip = add2(HINGE, sc2(dir2(th), 4.2));
      const same = [0, 0.25, 0.5, 0.75, 1].filter((u) => Math.abs(csTheta(k, u) - th) < 1);
      return [{ ...seg(HINGE, tip, 'given', false, t === 1 ? 4 : 2.5), opacity: 0.35 + 0.65 * t }, ...(same[0] === t ? [txt(add2(add2(HINGE, sc2(dir2(th), 4.75 + 0.35 * (same.length - 1))), th < 10 ? [0, -0.4] : [0, 0]), `t=${same.join(', ')}`, 'accent', 13)] : [])]; // a label near 0° drops below the dashed 0° line
    }),
    txt([-5, 3.4], 'top view, strobe', 'fixed', 14),
    seg([DX0, 0 - 2.2], [DX1 + 0.3, -2.2], 'fixed', false, 1.4), seg([DX0, -2.2], [DX0, 1.4], 'fixed', false, 1.4),
    txt([DX1 + 0.6, -2.6], 't', 'fixed', 14), txt([DX0, 1.8], 'θ', 'fixed', 16),
    ...[0, 0.5, 1].flatMap((t): El2[] => [seg([DX0 + (DX1 - DX0) * t, -2.3], [DX0 + (DX1 - DX0) * t, -2.1], 'fixed', false, 1.2), txt([DX0 + (DX1 - DX0) * t, -2.65], n(t), 'fixed', 12)]),
    ...[45, 90].flatMap((d): El2[] => [seg([DX0 - 0.1, -2.2 + d * DY], [DX0 + 0.1, -2.2 + d * DY], 'fixed', false, 1.2), txt([DX0 - 0.55, -2.2 + d * DY], `${d}°`, 'fixed', 12)])),
  widget: () => ({ k: 'sketch', from: DX0, to: DX1, samples: 25, yMin: -2.6, yMax: 1.6 }),
  truth: ({ k }) => Array.from({ length: 25 }, (_, j) => -2.2 + csTheta(k, j / 24) * DY),
  reveal: ({ k }) => [{ k: 'param', f: (s) => [DX0 + (DX1 - DX0) * s, -2.2 + csTheta(k, s) * DY], from: 0, to: 1, role: 'truth', width: 3 }],
  hints: ({ k }) => {
    const X = (t: number) => DX0 + (DX1 - DX0) * t, Y = (t: number) => -2.2 + csTheta(k, t) * DY;
    return [
      [ring(add2(HINGE, sc2(dir2(csTheta(k, 0.5)), 3.2)), 0.5)],
      [note([-4.5, -2.9], 'read each angle', 13)],
      [mark([X(0), Y(0)]), mark([X(1), Y(1)])],
      [mark([X(0.5), Y(0.5)]), seg([X(0.5), -2.2], [X(0.5), Y(0.5)], 'hint', true, 1.5)],
    ];
  },
  misconceptions: [{
    test: (p, { k }) => k !== 'steady' && Math.sqrt(p.reduce((s, y, j) => s + (y - (-2.2 + 90 * (j / 24) * DY)) ** 2, 0) / p.length) < 0.25,
    hint: () => [note([-4.5, 3.0], 'gaps differ', 14)],
  }],
});

// ═════════════ rigid.rotate-coordinates ═════════════
/** Two long axis lines through c at angle th (deg), ticked every unit, named at the far end. */
const axLines = (c: V2, th: number, L: number, role: Role, names: [string, string], ticks = 3): El2[] => [0, 90].flatMap((d, k): El2[] => {
  const u = dir2(th + d), w = dir2(th + d + 90);
  return [
    seg(add2(c, sc2(u, -L)), add2(c, sc2(u, L)), role, false, 1.6),
    ...Array.from({ length: 2 * ticks + 1 }, (_, j) => j - ticks).filter((j) => j !== 0).map((j) => seg(add2(c, add2(sc2(u, j), sc2(w, -0.13))), add2(c, add2(sc2(u, j), sc2(w, 0.13))), role, false, 1.6)),
    txt(add2(c, sc2(u, L + 0.45)), names[k]!, role, 15),
  ];
});
type RcI = { th: number; qb: V2 };
const RC_VIEW: View = [-6.5, -4.5, 6.5, 4.5];
const rcPlace = defineProbe<RcI, V2>({
  id: 'rigid.rotate-coordinates/place-in-a', concept: 'rigid.rotate-coordinates', pattern: 'place-point', prompt: 'Place q in A from its B-coordinates.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const th = r.pick([30, 45, 60, 120, -30, -45, -60, -120]), qb: V2 = [r.int(1, 3), r.int(-2, 2)];
      if (norm(qb) < 2 || norm(qb) > 3.4 || qb[1] === 0) continue;
      if (dist(rot2v(th, qb), qb) < 1.2) continue;
      return { th, qb };
    }
  },
  scene: ({ th, qb }) => G(RC_VIEW,
    ...axLines([0, 0], th, 3.8, 'accent', ['x_B', 'y_B']),
    { k: 'arc', c: [0, 0], r: 0.8, a0: 0, a1: th * DEG, role: 'accent' },
    frame2({ t: 0, x: 0, y: 0 }, 'fixed', 'A', 1.2),
    txt([-4.4, 3.9], `q_b = ${fmtV(qb)}`, 'given', 22), txt([-4.4, 3.2], `B turned ${sgnDeg(th)}`, 'accent', 15)),
  widget: () => ({ k: 'point', start: [4.6, -3.8], snap: 0.1 }),
  truth: ({ th, qb }) => rot2v(th, qb),
  tolerance: 0.25,
  reveal: ({ th, qb }) => [truthArrow([0, 0], sc2(dir2(th), qb[0])), truthArrow(sc2(dir2(th), qb[0]), rot2v(th, qb)), truthPoint(rot2v(th, qb), 'q')],
  hints: ({ th, qb }) => [
    [ring(sc2(dir2(th), qb[0]), 0.3)],
    [note([-4.4, 2.5], 'walk x_B, then y_B', 15)],
    [{ k: 'circle', c: [0, 0], r: norm(qb), role: 'hint', dash: true }],
    [nudge([0, 0], sc2(dir2(th), qb[0]), `${qb[0]} along x_B`)],
  ],
  misconceptions: [
    { test: (p, { qb }) => near3(p, qb, 0.35), hint: () => [note([3.4, 3.9], 'read on B’s axes', 15)] },
    { test: (p, { th, qb }) => near3(p, rot2v(-th, qb), 0.35), hint: () => [note([3.4, 3.9], 'turned wrong way', 15)] },
  ],
});

// P2: q is drawn in A with B's axes; place q in B's own upright view.
type RcBI = { th: number; qb: V2 };
const RCB_VIEW: View = [-10, -4.5, 10, 4.5];
const RCL: V2 = [-5, 0], RCR: V2 = [5, 0];
const rcBack = defineProbe<RcBI, V2>({
  id: 'rigid.rotate-coordinates/read-in-b', concept: 'rigid.rotate-coordinates', pattern: 'place-point', prompt: 'Place q where B sees it.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const th = r.pick([30, 45, 60, 90, -30, -45, -60, -90]), qb: V2 = [r.int(-3, 3), r.int(-3, 3)];
      if (norm(qb) < 2 || norm(qb) > 3.4 || qb[0] === 0 || qb[1] === 0) continue;
      if (dist(rot2v(th, qb), qb) < 1.2 || dist(add2(RCR, qb), [8.5, -3.8]) < 1) continue;
      return { th, qb };
    }
  },
  scene: ({ th, qb }) => G(RCB_VIEW,
    { k: 'segment', a: [0, -4.5], b: [0, 4.5], role: 'fixed', width: 2 },
    ...axLines(RCL, th, 3.9, 'accent', ['x_B', 'y_B']), frame2({ t: 0, x: RCL[0], y: RCL[1] }, 'fixed', 'A', 1.1),
    dot2(add2(RCL, rot2v(th, qb)), 'given', 'q', 7),
    txt([-8.2, 3.9], 'seen from A', 'fixed', 15),
    ...axLines(RCR, 0, 3.9, 'accent', ['x_B', 'y_B']), txt([8.2, 3.9], 'B’s own view', 'fixed', 15)),
  widget: () => ({ k: 'point', start: [8.5, -3.8], snap: 0.1 }),
  truth: ({ qb }) => add2(RCR, qb),
  tolerance: 0.25,
  reveal: ({ th, qb }) => [truthPoint(add2(RCR, qb), `q_b = ${fmtV(qb)}`), seg(add2(RCL, rot2v(th, qb)), add2(RCL, sc2(dir2(th), qb[0])), 'truth', true, 1.5), seg(add2(RCL, rot2v(th, qb)), add2(RCL, sc2(dir2(th + 90), qb[1])), 'truth', true, 1.5)],
  hints: ({ th, qb }) => [
    [ring(add2(RCL, rot2v(th, qb)), 0.4)],
    [note([-5, -4.0], 'count B’s ticks', 14)],
    [seg(add2(RCL, rot2v(th, qb)), add2(RCL, sc2(dir2(th), qb[0])), 'hint', true, 2), seg(add2(RCL, rot2v(th, qb)), add2(RCL, sc2(dir2(th + 90), qb[1])), 'hint', true, 2)],
    [mark(add2(RCL, sc2(dir2(th), qb[0])), `x_B = ${qb[0]}`)],
  ],
  misconceptions: [
    { test: (p, { th, qb }) => near3(p, add2(RCR, rot2v(th, qb)), 0.35), hint: () => [note([5, -4.0], 'those are A’s numbers', 14)] },
    { test: (p, { th, qb }) => near3(p, add2(RCR, rot2v(2 * th, qb)), 0.35), hint: () => [note([5, -4.0], 'turn back instead', 14)] },
  ],
});

// P3 (3D): q_b weights on B's axes; place q.
type Rc3I = { R: Mat; qb: V3 };
const RC3_Q: V3[] = [[1, 1, 0], [1, 0, 1], [0, 1, 1], [1, -1, 1], [2, 0, 1], [1, 2, 0], [-1, 1, 1], [0, 2, 1], [2, 1, 0]];
const rc3 = defineProbe<Rc3I, V3>({
  id: 'rigid.rotate-coordinates/weights-3d', concept: 'rigid.rotate-coordinates', pattern: 'place-point', prompt: 'Place q from its B-coordinates.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const R = quarterR(r), qb = r.pick(RC3_Q), q = mulV(R, qb);
      if (!readable(R, -0.9, 0.45, 0.85) || dist(q, qb) < 0.8 || dist(q, SIDE) < 0.8 || q[2]! < -0.6) continue;
      return { R, qb };
    }
  },
  scene: ({ R, qb }) => {
    const c = colsOf(R), nm = ['x_B', 'y_B', 'z_B'], cl = ['x', 'y', 'z'] as const;
    return scene3([floor3(5), ...compass(),
      ...c.flatMap((u, k): El3[] => [ar3(O3, sc3(u, 2.3), cl[k], undefined, 2.5), pt3(u, cl[k], undefined, 0.05), pt3(sc3(u, 2), cl[k], undefined, 0.05), t3(sc3(u, 2.55), nm[k]!, cl[k])]),
      t3(TXT_AT, `q_b = ${fmtV(qb)}`, 'accent'), t3(add3(TXT_AT, [0, 0, -0.3]), 'dots: 1 and 2', 'fixed')], VIEW3);
  },
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: ({ R, qb }) => P3(mulV(R, qb)),
  reveal: ({ R, qb }) => {
    const c = colsOf(R); let at: V3 = O3; const out: El3[] = [];
    qb.forEach((w, k) => { if (w) { const nx = add3(at, sc3(c[k]!, w)); out.push(ar3(at, nx, 'truth', undefined, 2.5)); at = nx; } });
    return [...out, pt3(at, 'truth', 'q', 0.1)];
  },
  hints: ({ R, qb }) => {
    const c = colsOf(R), k0 = qb.findIndex((w) => w !== 0);
    return [
      [ring3(sc3(c[k0]!, qb[k0]!), 0.22)],
      [t3(add3(TXT_AT, [0, 0, 0.35]), 'walk along B’s axes', 'hint')],
      [zone3(P3(mulV(R, qb)), 0.6)],
      [nudge3(O3, sc3(c[k0]!, qb[k0]!), `${qb[k0]} × ${['x_B', 'y_B', 'z_B'][k0]}`)],
    ];
  },
  misconceptions: [
    { test: (p, { qb }) => near3(p, qb, 0.35), hint: () => [t3([0, 0, -1.2], 'use B’s axes, not A’s', 'hint')] },
    { test: (p, { R, qb }) => near3(p, mulV(transpose(R), qb), 0.35) && !near3(p, mulV(R, qb), 0.35), hint: () => [t3([0, 0, -1.2], 'that is Rᵀ q_b', 'hint')] },
  ],
});

// ═════════════ rigid.rotate-vectors ═════════════
type RvFI = { th: number; vb: V2 };
const RVF_VIEW: View = [-7.5, -4.5, 7.5, 4.5];
const RVS: V2 = [-3.2, 0.4], RVI: V2 = [4.4, 0.2];
const rvFree = defineProbe<RvFI, V2>({
  id: 'rigid.rotate-vectors/free-vector', concept: 'rigid.rotate-vectors', pattern: 'place-vector', prompt: 'Draw v_a, the vector v_b in A.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const th = r.pick([45, 90, 135, -45, -90, -135, 60, -60]), vb: V2 = [r.int(-2, 2), r.int(-3, 3)];
      if (norm(vb) < 2 || norm(vb) > 3.2 || vb[0] === 0) continue;
      const t = add2(RVS, rot2v(th, vb));
      if (!inView(t, [-7.5, -3.4, 0.6, 4.5], 0.4) || dist(rot2v(th, vb), vb) < 1.2) continue;
      return { th, vb };
    }
  },
  scene: ({ th, vb }) => G(RVF_VIEW,
    { k: 'segment', a: [1.2, -4.5], b: [1.2, 4.5], role: 'fixed', width: 2 },
    arr([-5.6, -2.4], [-4.4, -2.4], 'fixed', 'x_A', 1.5), arr([-5.6, -2.4], [-5.6, -1.2], 'fixed', 'y_A', 1.5), frame2({ t: th * DEG, x: -5.6, y: -2.4 }, 'accent', 'B', 1.4),
    txt([-3.2, -3.9], `B turned ${sgnDeg(th)}`, 'accent', 15),
    dot2(RVS, 'fixed', undefined, 5),
    ...axLines(RVI, 0, 3.0, 'fixed', ['x_B', 'y_B'], 2), arr(RVI, add2(RVI, vb), 'given', 'v_b', 3.5),
    txt([4.4, 4.0], 'drawn in B', 'fixed', 15)),
  widget: () => ({ k: 'vector', from: RVS, start: add2(RVS, [1, -0.8]), snap: 0.1 }),
  truth: ({ th, vb }) => add2(RVS, rot2v(th, vb)),
  tolerance: 0.25,
  reveal: ({ th, vb }) => [truthArrow(RVS, add2(RVS, rot2v(th, vb)), 'v_a')],
  hints: ({ th, vb }) => [
    [ring([-5.6, -2.4], 0.6)],
    [note([-3.2, 3.9], `turn v_b ${sgnDeg(th)}`, 15)],
    [{ k: 'circle', c: RVS, r: norm(vb), role: 'hint', dash: true }],
    [seg(RVS, add2(RVS, vb), 'hint', true, 2), ...turnArrow(RVS, norm(vb), Math.atan2(vb[1], vb[0]) / DEG, th / 2, 'hint')],
  ],
  misconceptions: [
    { test: (p, { vb }) => near3(p, add2(RVS, vb), 0.35), hint: () => [note([-3.2, -4.3], 'turn it with B', 14)] },
    { test: (p, { th, vb }) => near3(p, add2(RVS, rot2v(-th, vb)), 0.35), hint: () => [note([-3.2, -4.3], 'other way round', 14)] },
  ],
});

// P2: the same vector joins two pairs; rotate both pairs about O.
type RvPI = { th: number; v: V2; p1: V2; p2: V2 };
const RVP_VIEW: View = [-7, -4.5, 7, 4.5];
const rvPairs = defineProbe<RvPI, V2>({
  id: 'rigid.rotate-vectors/two-pairs', concept: 'rigid.rotate-vectors', pattern: 'place-point', prompt: 'Turn the second pair too: place Rq₂.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const th = r.pick([90, -90, 60, -60, 120, -120]), v: V2 = [r.int(-2, 2), r.int(-2, 2)];
      const p1: V2 = [r.int(-4, 4), r.int(-3, 3)], p2: V2 = [r.int(-4, 4), r.int(-3, 3)];
      if (norm(v) < 1.8 || dist(p1, p2) < 3 || norm(p1) < 1 || norm(p2) < 1.5) continue;
      const pts = [p1, add2(p1, v), p2, add2(p2, v)].flatMap((p) => [p, rot2v(th, p)]);
      if (!pts.every((p) => inView(p, RVP_VIEW, 0.6))) continue;
      if (dist(rot2v(th, add2(p2, v)), add2(rot2v(th, p2), v)) < 1.2 || dist(rot2v(th, add2(p2, v)), add2(p2, v)) < 1.2) continue;
      if (dist(rot2v(th, add2(p2, v)), rot2v(th, p1)) < 1 || dist(rot2v(th, add2(p2, v)), rot2v(th, add2(p1, v))) < 1) continue;
      return { th, v, p1, p2 };
    }
  },
  scene: ({ th, v, p1, p2 }) => {
    const q1 = add2(p1, v), q2 = add2(p2, v);
    return G(RVP_VIEW,
      dot2([0, 0], 'fixed', 'O', 5), ...turnArrow([0, 0], 0.8, 0, th, 'accent'), txt([0, -1.3], sgnDeg(th), 'accent', 15),
      { ...arr(p1, q1, 'fixed', undefined, 2), opacity: 0.6 }, { ...arr(p2, q2, 'fixed', undefined, 2), opacity: 0.6 },
      dot2(p1, 'fixed', 'p₁', 5), dot2(q1, 'fixed', 'q₁', 5), dot2(p2, 'fixed', 'p₂', 5), dot2(q2, 'fixed', 'q₂', 5),
      arr(rot2v(th, p1), rot2v(th, q1), 'given', undefined, 3), dot2(rot2v(th, p1), 'given', 'Rp₁', 6), dot2(rot2v(th, q1), 'given', 'Rq₁', 6),
      dot2(rot2v(th, p2), 'given', 'Rp₂', 6));
  },
  widget: ({ th, p2 }) => ({ k: 'point', start: add2(rot2v(th, p2), sc2(normalize(rot2v(th, p2)), -1.1)), snap: 0.1 }),
  truth: ({ th, v, p2 }) => rot2v(th, add2(p2, v)),
  tolerance: 0.25,
  reveal: ({ th, v, p2 }) => [truthPoint(rot2v(th, add2(p2, v)), 'Rq₂'), truthArrow(rot2v(th, p2), rot2v(th, add2(p2, v)))],
  hints: ({ th, v, p1, p2 }) => [
    [ring(rot2v(th, p2), 0.4)],
    [nudge(rot2v(th, p1), rot2v(th, add2(p1, v)), 'copy this arrow')],
    [{ k: 'circle', c: [0, 0], r: norm(add2(p2, v)), role: 'hint', dash: true }],
    [seg(rot2v(th, p2), add2(rot2v(th, p2), [rot2v(th, v)[0], 0]), 'hint', true, 2)],
  ],
  misconceptions: [
    { test: (p, { th, v, p2 }) => near3(p, add2(rot2v(th, p2), v), 0.35), hint: () => [note([0, 4.0], 'arrow turns too', 15)] },
    { test: (p, { v, p2 }) => near3(p, add2(p2, v), 0.35), hint: () => [note([0, 4.0], 'q₂ must turn', 15)] },
  ],
});

// P3 (3D): a vector drawn from p to q; place Rv starting at the origin.
type Rv3I = { ax: Ax; deg: number; p: V3; v: V3 };
const RV3_P: V3[] = [[1.4, -1.2, 0.3], [-0.6, -1.6, 0.5], [1.2, 0.8, 0.2]];
const RV3_V: V3[] = [[0, 1, 1], [1, 0, 1], [1, 1, 0.5], [-1, 0, 1], [0, -1, 1], [1, 1, 1], [-1, -1, 1], [0, 1, 0.5]];
/** The default camera's line of sight (yaw −0.9, pitch 0.45). */
const CAM3: V3 = [Math.cos(0.45) * Math.cos(-0.9), Math.cos(0.45) * Math.sin(-0.9), Math.sin(0.45)];
const offSight = (u: readonly number[], lim = 0.85) => Math.abs(dot(normalize(u), CAM3)) <= lim;
const rv3Arc = (i: { ax: Ax; deg: number; v: V3 }) => Array.from({ length: 13 }, (_, k) => P3(mulV(axisRot(i.ax, (i.deg * k) / 12), i.v)));
const rv3 = defineProbe<Rv3I, V3>({
  id: 'rigid.rotate-vectors/free-in-3d', concept: 'rigid.rotate-vectors', pattern: 'place-point', prompt: 'Place the tip of Rv, drawn from O.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: Rv3I = { ax: r.pick<Ax>(['x', 'z']), deg: r.pick([90, -90]), p: r.pick(RV3_P), v: r.pick(RV3_V) };
      const t = mulV(axisRot(i.ax, i.deg), i.v);
      if (dist(t, i.v) < 1 || dist(t, mulV(axisRot(i.ax, i.deg), add(i.p, i.v))) < 1 || dist(t, SIDE) < 0.8 || t[2]! < -0.8) continue;
      if ([0.25, 0.5, 0.75].some((s) => norm(add(i.p, scale(i.v, s))) < 0.8)) continue;
      if (!offSight(i.v) || !offSight(t)) continue; // v and Rv must not point along the line of sight
      return i;
    }
  },
  scene: (i) => scene3([floor3(5), ...compass(),
    pt3(O3, 'fixed', 'O', 0.07), pt3(i.p, 'given', 'p', 0.06), ar3(i.p, add3(i.p, i.v), 'given', 'v', 3.5), pt3(add3(i.p, i.v), 'given', 'q', 0.06),
    { k: 'axis3', point: O3, dir: AXV[i.ax], length: 3.6, role: 'accent' }, ...spin3(sc3(AXV[i.ax], 1.6), sc3(AXV[i.ax], Math.sign(i.deg)), 0.3), t3(sc3(AXV[i.ax], 2.0), `R: ${sgnDeg(i.deg)} about ${i.ax}`, 'accent')], VIEW3),
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: (i) => P3(mulV(axisRot(i.ax, i.deg), i.v)),
  reveal: (i) => [ar3(O3, i.v, 'fixed', 'v from O', 1.5), path3(rv3Arc(i), 'truth'), ar3(O3, P3(mulV(axisRot(i.ax, i.deg), i.v)), 'truth', 'Rv', 4)],
  hints: (i) => [
    [ring3(add3(i.p, sc3(i.v, 0.5)), 0.25)],
    [ar3(O3, i.v, 'hint', 'v from O', 2.5)],
    [path3(rv3Arc(i)), t3(sc3(rv3Arc(i)[6]!, 1.2), `turn ${sgnDeg(i.deg)}`, 'hint')],
    [zone3(P3(mulV(axisRot(i.ax, i.deg), i.v)), 0.5)],
  ],
  misconceptions: [
    { test: (x, i) => near3(x, i.v, 0.35), hint: () => [t3([0, 0, -1.2], 'v must turn', 'hint')] },
    { test: (x, i) => near3(x, mulV(axisRot(i.ax, i.deg), add(i.p, i.v)), 0.35), hint: () => [t3([0, 0, -1.2], 'that is Rq', 'hint')] },
  ],
});

// ═════════════ rigid.compose-rotations ═════════════
type CpI = { ab: [Ax, number]; bc: [Ax, number] };
const cpAB = (i: CpI) => axisRot(i.ab[0], i.ab[1]), cpBC = (i: CpI) => axisRot(i.bc[0], i.bc[1]);
const cpAC = (i: CpI) => clean(mul(cpAB(i), cpBC(i)));
/** Dashed x, y, z reference axes (an upright frame drawn quietly). */
const refAxes = (o: V3, L = 1.15, letters = false): El3[] => colsOf(I3).flatMap((u, k) => [seg3(o, add3(o, sc3(u, L)), 'fixed', true), ...(letters ? [t3(add3(o, sc3(u, L + 0.25)), 'xyz'[k]!, 'fixed')] : [])]);
const CP_VIEW = { distance: 8.5, target: [0, 0, 0.3] as V3, yaw: ROW_YAW, pitch: 0.45 };
const cpFrame = defineProbe<CpI, Mat>({
  id: 'rigid.compose-rotations/c-in-a', concept: 'rigid.compose-rotations', pattern: 'place-frame', prompt: 'Turn the ghost to C, seen from A.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a1 = r.pick<Ax>(['x', 'y', 'z']), a2 = r.pick<Ax>((['x', 'y', 'z'] as Ax[]).filter((a) => a !== a1));
      const i: CpI = { ab: [a1, r.pick([90, -90])], bc: [a2, r.pick([90, -90])] };
      const R = cpAC(i);
      if (readable(R, ROW_YAW, 0.45, 0.9) && rotDist(R, clean(mul(cpBC(i), cpAB(i)))) > 0.3) return i;
    }
  },
  scene: (i) => scene3([
    floor3(6),
    ...refAxes(rowAt(0, 3)), ...frame3(cpBC(i), rowAt(0, 3), 'given', 'C', 1),
    t3(under(rowAt(0, 3), -0.9), 'C inside B', 'given'), t3(under(rowAt(0, 3), -1.2), `${turnTxt(i.bc)}`, 'given'),
    ...refAxes(rowAt(1, 3)), ...frame3(cpAB(i), rowAt(1, 3), 'given', 'B', 1),
    t3(under(rowAt(1, 3), -0.9), 'B inside A', 'given'), t3(under(rowAt(1, 3), -1.2), `${turnTxt(i.ab)}`, 'given'),
    t3(under(rowAt(2, 3), -0.9), 'C inside A?', 'accent'),
    t3(under(rowAt(0, 3), -1.5), 'dashed: B axes', 'fixed'), t3(under(rowAt(1, 3), -1.5), 'dashed: A axes', 'fixed'), ...refAxes(rowAt(2, 3)),
  ], CP_VIEW),
  widget: () => ({ k: 'frame3', start: pose3(I3, rowAt(2, 3)) }),
  truth: (i) => pose3(cpAC(i), rowAt(2, 3)),
  // the two-step build: the faint "C in B" frame, then the B-in-A turn carrying one of its axis tips to the answer
  reveal: (i) => {
    const o = rowAt(2, 3), u = colsOf(cpBC(i)).find((c) => Math.abs(dot(c, AXV[i.ab[0]])) < 0.5)!;
    const arc = Array.from({ length: 13 }, (_, k) => add3(o, sc3(mulV(axisRot(i.ab[0], (i.ab[1] * k) / 12), u), 0.8)));
    return [{ k: 'frame3', g: pose3(cpBC(i), o), len: 0.8, role: 'hint', dash: true, label: 'C in B' }, path3(arc.slice(0, -1), 'hint'), ar3(arc[10]!, arc[12]!, 'hint', undefined, 2),
      ...frame3(cpAC(i), o, 'truth', 'C', 1.1), t3(under(o, -1.2), 'R_ac = R_ab R_bc', 'truth'), t3(under(o, -1.5), `then ${turnTxt(i.ab)}`, 'hint')];
  },
  hints: (i) => [
    [ring3(rowAt(0, 3), 0.5)],
    [t3(add3(rowAt(2, 3), [0, 0, 1.6]), 'C in B, then B in A', 'hint')],
    [t3(add3(rowAt(2, 3), [0, 0, 1.9]), 'R_ac = R_ab R_bc', 'hint')],
    [{ k: 'frame3', g: pose3(cpBC(i), rowAt(2, 3)), len: 0.8, role: 'hint', label: 'C in B' }, t3(add3(rowAt(2, 3), [0, 0, 2.2]), `now ${turnTxt(i.ab)}`, 'hint')],
  ],
  misconceptions: [
    { test: (g, i) => rotDist(rotOf(g), clean(mul(cpBC(i), cpAB(i)))) < 0.2, hint: () => [t3([0, 0, -1.3], 'order: R_ab R_bc', 'hint')] },
    { test: (g, i) => rotDist(rotOf(g), cpBC(i)) < 0.2, hint: () => [t3([0, 0, -1.3], 'B is turned too', 'hint')] },
    { test: (g, i) => rotDist(rotOf(g), cpAB(i)) < 0.2, hint: () => [t3([0, 0, -1.3], 'C turns inside B', 'hint')] },
  ],
});

// P2: order the factors along a chain of four 3D frames. Each frame is a quarter turn of the one before about
// a different axis, so the turns do not commute: only one order of the tiles builds the target frame.
// The letters are shuffled along the chain and the target runs either way, so no fixed pattern passes.
type CoI = { L: string[]; ts: [Ax, number][]; fwd: boolean; shown: number[] };
const coLo = (i: CoI, k: number) => i.L[k]!.toLowerCase();
/** The k-th tile in the correct order: R_{L0 L1}, R_{L1 L2}, R_{L2 L3} (or, backwards, R_{L3 L2}, R_{L2 L1}, R_{L1 L0}). */
const coTile = (i: CoI, k: number) => (i.fwd ? `R_${coLo(i, k)}${coLo(i, k + 1)}` : `R_${coLo(i, 3 - k)}${coLo(i, 2 - k)}`);
const coMat = (i: CoI, k: number): Mat => (i.fwd ? axisRot(i.ts[k]![0], i.ts[k]![1]) : transpose(axisRot(i.ts[2 - k]![0], i.ts[2 - k]![1])));
const coProd = (i: CoI, o: readonly number[]) => clean(o.reduce<Mat>((R, k) => mul(R, coMat(i, k)), I3));
/** Each frame of the chain as seen from the first one. */
const coAbs = (i: CoI): Mat[] => [0, 1, 2, 3].map((k) => clean(turns(i.ts.slice(0, k).map(([a, d]) => [a, d] as [Ax, number]).reverse())));
const coTarget = (i: CoI) => (i.fwd ? `R_${coLo(i, 0)}${coLo(i, 3)}` : `R_${coLo(i, 3)}${coLo(i, 0)}`);
const CO_PERMS = [[0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
const coArrow = (k: number): [V3, V3] => [add3(rowAt(k), add3(sc3(ROW_RIGHT, 0.55), [0, 0, 1.5])), add3(rowAt(k + 1), add3(sc3(ROW_RIGHT, -0.55), [0, 0, 1.5]))];
const coOrder = defineProbe<CoI, number[]>({
  id: 'rigid.compose-rotations/order-chain', concept: 'rigid.compose-rotations', pattern: 'order-steps', prompt: 'Order the tiles to build the target.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const L = r.shuffle(['A', 'B', 'C', 'D']), ts = r.shuffle<Ax>(['x', 'y', 'z']).map((a): [Ax, number] => [a, r.pick([90, -90])]);
      const i: CoI = { L, ts, fwd: r.sign() > 0, shown: [] };
      if (CO_PERMS.some((o) => rotDist(coProd(i, o), coProd(i, [0, 1, 2])) < 0.3)) continue; // every wrong order is a different frame
      if (!coAbs(i).every((R) => readable(R, ROW_YAW, ROW_PITCH, 0.88))) continue;
      let shown: number[];
      do shown = scramble(r, 3); while (shown.every((k, j) => k === j));
      return { ...i, shown };
    }
  },
  scene: (i) => scene3([
    ...coAbs(i).flatMap((R, k) => frame3(R, rowAt(k), 'given', i.L[k]!, 0.9)),
    ...[0, 1, 2].flatMap((k): El3[] => {
      const [a, b] = coArrow(k), m = sc3(add(a, b), 0.5);
      return [ar3(a, b, 'accent', undefined, 2), t3(add3(m, [0, 0, 0.3]), `R_${coLo(i, k)}${coLo(i, k + 1)}`, 'accent'),
        t3(add3(m, [0, 0, -0.3]), `${sgnDeg(i.ts[k]![1])} about ${i.ts[k]![0]}_${i.L[k]}`, 'fixed')];
    }),
    { k: 'text3', at: [0, 0, 2.6], text: `${coTarget(i)} = ? ? ?`, role: 'given', size: 22 },
    t3([0, 0, -2.5], 'R_xy: y seen from x', 'fixed'),
  ], ROW_VIEW),
  widget: (i) => ({ k: 'order', tiles: i.shown.map((k) => coTile(i, k)) }),
  truth: ({ shown }) => [0, 1, 2].map((k) => shown.indexOf(k)),
  // the build, step by step: under each frame the product so far; the wrong order lands elsewhere
  reveal: (i) => {
    const steps = [0, 1, 2].map((k) => [0, 1, 2].slice(0, k + 1).map((j) => coTile(i, j)).join(' '));
    const slot = (k: number) => (i.fwd ? k + 1 : 2 - k);
    return [
      { k: 'text3', at: [0, 0, 2.2], text: `${coTarget(i)} = ${steps[2]}`, role: 'truth', size: 20 },
      ...steps.map((st, k) => t3(under(rowAt(slot(k)), -1.3), st, 'truth')),
      ...(i.fwd ? [...frame3(coProd(i, [0, 1, 2]), rowAt(3), 'truth', undefined, 1.0, false),
        { k: 'frame3', g: pose3(coProd(i, [2, 1, 0]), rowAt(3)), len: 0.8, role: 'hint', dash: true, label: 'reversed' } as El3] : []),
    ];
  },
  hints: (i) => [
    [ring3(rowAt(0), 0.5), ring3(rowAt(3), 0.5)],
    [t3([0, 0, -1.4], 'touching letters match', 'hint')],
    [t3([0, 0, -1.7], `starts R_${i.fwd ? coLo(i, 0) : coLo(i, 3)}…, ends …${i.fwd ? coLo(i, 3) : coLo(i, 0)}`, 'hint')],
    [t3([0, 0, -2.0], `first tile: ${coTile(i, 0)}`, 'hint')],
  ],
  misconceptions: [{
    test: (p, { shown }) => p.map((j) => shown[j]).join() === '2,1,0',
    hint: (i) => [t3([0, 0, -2.0], `${coTarget(i)}: start R_${i.fwd ? coLo(i, 0) : coLo(i, 3)}…`, 'hint')],
  }],
});

// P3: a point given in C; B sits at α in A, C at β in B. Place it in A.
/** A quiet, dashed upright frame (x and y) named `nm`. */
const refAxes2 = (c: V2, nm: string, L = 1.6): El2[] => [seg(c, add2(c, [L, 0]), 'fixed', true, 1.5), seg(c, add2(c, [0, L]), 'fixed', true, 1.5), txt(add2(c, [L + 0.45, 0]), `x_${nm}`, 'fixed', 13), txt(add2(c, [0, L + 0.35]), `y_${nm}`, 'fixed', 13)];
type CqI = { al: number; be: number; qc: V2 };
const CQ_VIEW: View = [-10, -4.5, 10, 4.5];
const CQL: V2 = [-4.6, 0], CQR: V2 = [5.6, -0.6];
const cqPoint = defineProbe<CqI, V2>({
  id: 'rigid.compose-rotations/point-through', concept: 'rigid.compose-rotations', pattern: 'place-point', prompt: 'Place q in A: through C, then B.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const al = r.pick([30, 45, 60, -30, -45]), be = r.pick([30, 45, 60, -30, -60]), qc: V2 = [r.int(1, 3), r.int(-2, 2)];
      if (Math.abs(al + be) < 30 || norm(qc) < 2 || norm(qc) > 3.4) continue;
      const t = rot2v(al + be, qc);
      const bad = [qc, rot2v(al, qc), rot2v(be, qc), rot2v(al - be, qc)];
      if (bad.some((b) => dist(b, t) < 0.9) || !inView(add2(CQL, t), [-10, -4.5, 0, 4.5], 0.5)) continue;
      return { al, be, qc };
    }
  },
  scene: ({ al, be, qc }) => G(CQ_VIEW,
    { k: 'segment', a: [0, -4.5], b: [0, 4.5], role: 'fixed', width: 2 },
    ...refAxes2(CQL, 'A'), frame2({ t: al * DEG, x: CQL[0], y: CQL[1] }, 'accent', 'B', 2.2),
    { k: 'arc', c: CQL, r: 0.9, a0: 0, a1: al * DEG, role: 'accent' }, txt([CQL[0], -4.0], `B in A: ${sgnDeg(al)}`, 'accent', 15),
    ...refAxes2(CQR, 'B'), frame2({ t: be * DEG, x: CQR[0], y: CQR[1] }, 'given', 'C', 2.2),
    { k: 'arc', c: CQR, r: 0.9, a0: 0, a1: be * DEG, role: 'given' }, txt([CQR[0], -4.0], `C in B: ${sgnDeg(be)}`, 'given', 15),
    txt([CQR[0], 3.6], `q_c = ${fmtV(qc)}`, 'given', 22)),
  widget: () => ({ k: 'point', start: [-1.0, -3.9], snap: 0.1 }),
  truth: ({ al, be, qc }) => add2(CQL, rot2v(al + be, qc)),
  tolerance: 0.25,
  reveal: ({ al, be, qc }) => [truthPoint(add2(CQL, rot2v(al + be, qc)), 'q'), seg(CQL, add2(CQL, sc2(dir2(al + be), 3.6)), 'truth', true, 1.5), txt(add2(CQL, sc2(dir2(al + be), 4.0)), 'x_C', 'truth', 14)],
  hints: ({ al, be, qc }) => [
    [ring(CQR, 0.6)],
    [note([CQR[0], 2.9], 'angles add up', 15)],
    [{ k: 'circle', c: CQL, r: norm(qc), role: 'hint', dash: true }],
    [seg(CQL, add2(CQL, sc2(dir2(al + be), 3.6)), 'hint', true, 2), note(add2(CQL, sc2(dir2(al + be), 4.0)), `C’s x: ${sgnDeg(al + be)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { al, qc }) => near3(p, add2(CQL, rot2v(al, qc)), 0.35), hint: () => [note([CQR[0], 2.3], 'C turns inside B too', 14)] },
    { test: (p, { be, qc }) => near3(p, add2(CQL, rot2v(be, qc)), 0.35), hint: () => [note([CQR[0], 2.3], 'B is turned too', 14)] },
    { test: (p, { qc }) => near3(p, add2(CQL, qc), 0.35), hint: () => [note([CQR[0], 2.3], 'q_c uses C’s axes', 14)] },
  ],
});

// ═════════════ rigid.hat-map ═════════════
/** A 3×3 matrix as 3D text laid out along the default camera's screen axes; brackets drawn as text. */
const SCR_RIGHT: V3 = [Math.sin(0.9), Math.cos(0.9), 0];
const mx3 = (M: readonly (readonly (number | string)[])[], at: V3, role: Role = 'given', dx = 0.42, dz = 0.3): El3[] => M.flatMap((row, i) => [
  t3(add3(at, add3(sc3(SCR_RIGHT, -0.75 * dx), [0, 0, -dz * i])), '[', 'fixed'),
  ...row.map((x, j) => t3(add3(at, add3(sc3(SCR_RIGHT, j * dx), [0, 0, -dz * i])), typeof x === 'number' ? n(x + 0) : x, role)),
  t3(add3(at, add3(sc3(SCR_RIGHT, (row.length - 0.25) * dx), [0, 0, -dz * i])), ']', 'fixed'),
]);
type HbI = { a: V3; b: V3 };
// P1: a and b are drawn and â is written out beside b as a column: place â b. Reading the matrix row by row
// gives a × b, which is the point: crossing with a IS multiplying by â.
const HB_A: V3[] = [[0, 0, 1], [0, 0, 1.5], [1, 0, 0], [0, 1, 0], [1.2, 0, 0], [0, 1.2, 0], [1, 1, 0], [0, 1, 1], [1, 0, 1]];
const HB_B: V3[] = [[1, 0, 0.5], [0, 1.2, 0], [1, 1, 0], [0.8, 0, 1], [0, 1, 1], [1, -1, 0.5], [-1, 0, 1]];
const HB_M = add3(TXT_AT, [0, 0, 0.25]); // top-left entry of â (mx3 layout: columns along the screen, rows 0.3 apart)
const hbCell = (i: number, j: number): V3 => add3(HB_M, add3(sc3(SCR_RIGHT, j * 0.42), [0, 0, -0.3 * i]));
const hmB = defineProbe<HbI, V3>({
  id: 'rigid.hat-map/hat-times-b', concept: 'rigid.hat-map', pattern: 'place-point', prompt: 'Place the tip of â b.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.pick(HB_A), b = r.pick(HB_B), c = cross(a, b);
      if (norm(c) < 0.9 || norm(c) > 2.2 || dist(c, SIDE) < 0.8 || dist(c, b) < 0.8 || dist(c, a) < 0.6 || c[2]! < -0.35) continue;
      return { a, b };
    }
  },
  scene: ({ a, b }) => scene3([floor3(5), ...compass([0.8, 2.4, 0]), ar3(O3, a, 'accent', 'a', 3.5), ar3(O3, b, 'given', 'b', 3),
    t3(add3(TXT_AT, [0, 0, 0.95]), `a = ${fmtV(a)}`, 'accent'), t3(add3(TXT_AT, [0, 0, 0.65]), `b = ${fmtV(b)}`, 'given'),
    t3(add3(hbCell(1, 0), sc3(SCR_RIGHT, -0.75)), 'â b =', 'given'),
    ...mx3(hatOf(a), HB_M, 'accent'), ...mx3(b.map((x) => [x]), add3(HB_M, sc3(SCR_RIGHT, 3.7 * 0.42)), 'given')], VIEW3),
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: ({ a, b }) => P3(cross(a, b)),
  tolerance: 0.2,
  reveal: ({ a, b }) => [ar3(O3, P3(cross(a, b)), 'truth', `â b = ${fmtV(cross(a, b))}`, 4), t3(add3(TXT_AT, [0, 0, -0.8]), 'â b = a × b', 'truth')],
  hints: ({ a, b }) => {
    const h = hatOf(a);
    return [
      [ring3(b, 0.2), ring3(hbCell(0, 1), 0.28)],
      [t3(add3(TXT_AT, [0, 0, 1.25]), 'row 1 · b = x', 'hint')],
      [t3(add3(TXT_AT, [0, 0, 1.55]), `x: ${n(h[0]![1]!)}·${n(b[1])} + ${n(h[0]![2]!)}·${n(b[2])}`, 'hint')],
      [path3(curl3(a, b, 0.7)), t3(sc3(add(a, b), 0.6), 'curl a → b', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => near3(p, cross(b, a), 0.3), hint: () => [t3([0, 0, -1.3], 'a × b, not b × a', 'hint')] },
    { test: (p, { b }) => near3(p, b, 0.3), hint: () => [t3([0, 0, -1.3], 'â moves b', 'hint')] },
  ],
});

// P2: fill one empty entry of â.
type HeI = { a: V3; i: number; j: number };
const hatOf = (a: readonly number[]): number[][] => [[0, -a[2]!, a[1]!], [a[2]!, 0, -a[0]!], [-a[1]!, a[0]!, 0]];
const HE_AT: V2 = [-1.0, 1.8];
const hmEntry = defineProbe<HeI, number>({
  id: 'rigid.hat-map/fill-entry', concept: 'rigid.hat-map', pattern: 'set-value', prompt: 'Set the entry marked ? of â.', difficulty: 2,
  generate: (r) => {
    const a: V3 = [r.pick([1, 2, 3, -1, -2]), r.pick([1, 2, 3, -2, -3]), r.pick([1, 2, 4, -1, -3])];
    const [i, j] = r.pick([[0, 1], [0, 2], [1, 0], [1, 2], [2, 0], [2, 1]]) as [number, number];
    return { a, i, j };
  },
  scene: ({ a, i, j }) => scene2([-6, -3.6, 6, 3.6],
    txt([-1.9, 0.6], 'â =', 'given', 30),
    ...mx(hatOf(a).map((row, ii) => row.map((x, jj) => (ii === i && jj === j ? '?' : ii === j && jj === i ? '·' : x))), HE_AT, { w: 0.9, h: 0.75, size: 26, cell: (ii, jj) => (ii === i && jj === j ? 'accent' : undefined) }),
    txt([0, 3.0], `a = ${fmtV(a)}`, 'given', 26),
    txt([0, -2.4], 'â b = a × b for every b', 'fixed', 15)),
  widget: () => ({ k: 'value', min: -5, max: 5, step: 1, start: 0, display: 'slider' }),
  truth: ({ a, i, j }) => hatOf(a)[i]![j]!,
  reveal: ({ a, i, j }) => [truthText(cellC(HE_AT, i, j, 0.9, 0.75), n(hatOf(a)[i]![j]!), 26)],
  hints: ({ i, j }) => [
    [cellBox(HE_AT, i, j, i, j, 0.9, 0.75)],
    [note([0, -2.95], 'row i ↔ (a × b)ᵢ', 14)],
    [note([4.2, 0.6], ['row 1: −a₃, a₂', 'row 2: a₃, −a₁', 'row 3: −a₂, a₁'][i]!, 15)],
    [note([4.2, -0.2], `here: ${['', '−a₃', 'a₂'][j] && i === 0 ? ['', '−a₃', 'a₂'][j] : i === 1 ? ['a₃', '', '−a₁'][j] : ['−a₂', 'a₁', ''][j]}`, 15)],
  ],
  misconceptions: [{ test: (p, { a, i, j }) => p === -hatOf(a)[i]![j]! && p !== 0, hint: () => [note([0, -3.3], 'check the sign', 15)] }],
});

// P3: a skew matrix is shown; place the arrow a it came from.
const HF_A: V3[] = [[1, 0, 1], [0, 1, 1], [1, 1, 0], [-1, 1, 1], [1, -1, 1], [0, -1, 1], [2, 0, 1], [1, 2, 0], [0, 1, 2], [-1, 0, 1]];
const hmFrom = defineProbe<{ a: V3 }, V3>({
  id: 'rigid.hat-map/arrow-from-matrix', concept: 'rigid.hat-map', pattern: 'place-point', prompt: 'Place the tip of a, given â.', difficulty: 2,
  generate: (r) => { for (;;) { const a = r.pick(HF_A); if (dist(a, SIDE) > 0.8) return { a }; } },
  scene: ({ a }) => scene3([floor3(5), ...axes3(2.2), pt3(O3, 'fixed', undefined, 0.05),
    t3(add3(TXT_AT, [0, 0, 0.6]), 'â ='),
    ...mx3(hatOf(a), add3(TXT_AT, [0, 0, 0.25])),
  ], VIEW3),
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: ({ a }) => a,
  tolerance: 0.2,
  reveal: ({ a }) => [ar3(O3, a, 'truth', `a = ${fmtV(a)}`, 4)],
  hints: ({ a }) => [
    // H1: the three entries that hold a (a₁ row 3 col 2, a₂ row 1 col 3, a₃ row 2 col 1), at mx3's cell positions
    [ring3(hbCell(2, 1), 0.16), ring3(hbCell(0, 2), 0.16), ring3(hbCell(1, 0), 0.16)],
    [t3(add3(TXT_AT, [0, 0, -0.65]), 'â = [0 −a₃ a₂; a₃ 0 −a₁; …]', 'hint')],
    [t3(add3(TXT_AT, [0, 0, -0.95]), 'a₁ = row 3, col 2', 'hint')],
    [nudge3(O3, [a[0], 0, 0], `a₁ = ${n(a[0])}`)],
  ],
  misconceptions: [
    { test: (p, { a }) => near3(p, sc3(a, -1), 0.3), hint: () => [t3([0, 0, -1.3], 'check the signs', 'hint')] },
  ],
});

// ═════════════ rigid.rotation-cross-product ═════════════
// P1: v, w and v × w on the left; the turned frame R with Rv and Rw on the right. Place Rv × Rw there:
// it is R(v × w), so either curl Rv → Rw or carry v × w over and turn it by R.
type CxI = { R: Mat; v: V3; w: V3 };
const CX_PAIRS: [V3, V3][] = [
  [[1.2, 0, 0], [0.6, 1.2, 0]], [[0, 1.2, 0], [0, 0.5, 1.1]], [[1, 0.5, 0], [-0.5, 1, 0]], [[1.2, 0, 0.4], [0, 0, 1.2]], [[0, 1, 0], [1.1, 0, 0]],
  [[1, 0.5, 0.3], [0, 1, 0.6]], [[0.8, 0, 0.6], [0, 1.1, 0.3]], [[1, 0, 0.5], [0.3, 1.1, 0]],
];
const CX_L = rowAt(0, 2), CX_R = rowAt(1, 2);
const CX_START = add3(CX_R, add3(sc3(ROW_RIGHT, 1.7), [0, 0, 0.3]));
const CX_VIEW = { distance: 7.5, target: [0, 0, 0.4] as V3, yaw: ROW_YAW, pitch: 0.42 };
/** The line of sight from CX_VIEW's camera to the right origin. */
const CX_SIGHT = normalize(sub(CX_R, add3([0, 0, 0.4], sc3([Math.cos(0.42) * Math.cos(ROW_YAW), Math.cos(0.42) * Math.sin(ROW_YAW), Math.sin(0.42)], 7.5))));
const cxT = ({ R, v, w }: CxI): V3 => P3(cross(mulV(R, v), mulV(R, w)));
/** The path that turns v × w by R (carried to the right origin). */
const cxTurnPath = ({ R, v, w }: CxI): V3[] => {
  const { w: ax, theta } = logSO3(R), c = cross(v, w);
  return Array.from({ length: 15 }, (_, k) => add3(CX_R, mulV(theta < 1e-9 ? I3 : expSO3(ax, (theta * k) / 14), c)));
};
const cxPlace = defineProbe<CxI, V3>({
  id: 'rigid.rotation-cross-product/turn-the-cross', concept: 'rigid.rotation-cross-product', pattern: 'place-point', prompt: 'Place Rv × Rw from the right origin.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const R = quarterR(r), [v, w] = r.pick(CX_PAIRS), c = cross(v, w), t = mulV(R, c);
      if (!readable(R, ROW_YAW, 0.42, 0.85) || dist(t, c) < 0.8 || norm(c) < 0.9 || dist(add3(CX_R, t), CX_START) < 0.8) continue;
      if (Math.abs(dot(normalize(t), CX_SIGHT)) > 0.75) continue; // the answer never points along the line of sight
      return { R, v, w };
    }
  },
  scene: ({ R, v, w }) => scene3([
    floor3(6),
    ar3(CX_L, add3(CX_L, v), 'given', 'v', 3), ar3(CX_L, add3(CX_L, w), 'given', 'w', 3), ar3(CX_L, add3(CX_L, cross(v, w)), 'accent', 'v × w', 3.5),
    ...refAxes(CX_L, 0.8), t3(under(CX_L, -1.4), 'before', 'fixed'),
    ...refAxes(CX_R, 0.8), ...frame3(R, CX_R, 'given', 'R', 0.8),
    ar3(CX_R, add3(CX_R, mulV(R, v)), 'given', 'Rv', 3), ar3(CX_R, add3(CX_R, mulV(R, w)), 'given', 'Rw', 3),
    t3(under(CX_R, -1.4), 'after R', 'fixed'),
  ], CX_VIEW),
  widget: () => ({ k: 'point3', start: CX_START, snap: 0.05 }),
  truth: (i) => add3(CX_R, cxT(i)),
  tolerance: 0.25,
  reveal: (i) => [path3(cxTurnPath(i), 'truth'), ar3(CX_R, add3(CX_R, cxT(i)), 'truth', 'Rv × Rw = R(v × w)', 4)],
  hints: (i) => {
    const { R, v, w } = i, Rv = mulV(R, v), Rw = mulV(R, w);
    return [
      [ring3(add3(CX_L, cross(v, w)), 0.22)],
      [path3(curl3(Rv, Rw, 0.5, 14, CX_R)), t3(add3(CX_R, sc3(add(normalize(Rv), normalize(Rw)), 0.45)), 'curl Rv → Rw', 'hint')],
      [path3(cxTurnPath(i)), t3(add3(CX_R, [0, 0, 1.8]), 'turn v × w too', 'hint')],
      [zone3(add3(CX_R, cxT(i)), 0.5)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near3(p, add3(CX_R, sc3(cxT(i), -1)), 0.3), hint: () => [t3(add3(CX_R, [0, 0, -1.5]), 'curl Rv → Rw', 'hint')] },
    { test: (p, { v, w }) => near3(p, add3(CX_R, cross(v, w)), 0.3), hint: () => [t3(add3(CX_R, [0, 0, -1.5]), 'it must turn', 'hint')] },
  ],
});

// P2: does the map commute with the cross product? (mirrors flip it)
type CmK = 'rotZ' | 'rotX' | 'mirZ' | 'mirX' | 'negAll' | 'double';
const CM: Record<CmK, { M: Mat; txt: string; ans: number; plane?: V3 }> = {
  rotZ: { M: rotZ(PI / 2), txt: 'turn 90° about z', ans: 0 },
  rotX: { M: rotX(PI / 2), txt: 'turn 90° about x', ans: 0 },
  mirZ: { M: [[1, 0, 0], [0, 1, 0], [0, 0, -1]], txt: 'mirror z ↦ −z', ans: 1, plane: [0, 0, 1] },
  mirX: { M: [[-1, 0, 0], [0, 1, 0], [0, 0, 1]], txt: 'mirror x ↦ −x', ans: 1, plane: [1, 0, 0] },
  negAll: { M: [[-1, 0, 0], [0, -1, 0], [0, 0, -1]], txt: 'p ↦ −p', ans: 1 },
  double: { M: [[2, 0, 0], [0, 2, 0], [0, 0, 2]], txt: 'p ↦ 2p', ans: 2 },
};
const CM_OPTS = ['same arrow', 'opposite arrow', 'twice as long', 'perpendicular'];
type CmI = { k: CmK; v: V3; w: V3 };
const CM_VW: [V3, V3][] = [[[1, 0, 0.3], [0, 0.9, 0.3]], [[0.9, 0.3, 0], [0, 0.4, 0.9]], [[0.8, -0.4, 0.2], [0.3, 0.8, 0.3]]];
const cmChoice = defineProbe<CmI, number>({
  id: 'rigid.rotation-cross-product/mirror-test', concept: 'rigid.rotation-cross-product', pattern: 'pick-picture', prompt: 'Compare Mv × Mw with M(v × w).', difficulty: 3,
  generate: (r) => ({ k: r.pick<CmK>(['rotZ', 'rotX', 'mirZ', 'mirX', 'negAll', 'double']), ...(([v, w]) => ({ v, w }))(r.pick(CM_VW)) }),
  scene: ({ k, v, w }) => {
    const M = CM[k].M, L = CX_L, Rr = CX_R, s = k === 'double' ? 0.6 : 1;
    return scene3([
      floor3(6),
      ar3(L, add3(L, v), 'given', 'v', 3), ar3(L, add3(L, w), 'given', 'w', 3), ar3(L, add3(L, cross(v, w)), 'accent', 'v × w', 3),
      t3(under(L, -0.9), 'before', 'fixed'),
      ...(CM[k].plane ? [{ k: 'plane3', point: Rr, normal: CM[k].plane!, size: 2.2, role: 'fixed', opacity: 0.12 } as El3] : []),
      ar3(Rr, add3(Rr, sc3(mulV(M, v), s)), 'given', 'Mv', 3), ar3(Rr, add3(Rr, sc3(mulV(M, w), s)), 'given', 'Mw', 3),
      t3(under(Rr, -0.9), `M: ${CM[k].txt}`, 'accent'), ...(k === 'double' ? [t3(under(Rr, -1.25), 'drawn ×0.6', 'fixed')] : []),
    ], CX_VIEW);
  },
  widget: () => ({ k: 'choice', options: CM_OPTS.map((t) => scene2([-2, -1, 2, 1], { k: 'text', at: [0, 0], text: t, size: 22 })) }),
  truth: ({ k }) => CM[k].ans,
  reveal: ({ k, v, w }) => {
    const M = CM[k].M, s = k === 'double' ? 0.6 : 1;
    return [ar3(CX_R, add3(CX_R, sc3(cross(mulV(M, v), mulV(M, w)), s)), 'truth', 'Mv × Mw', 4), ar3(CX_R, add3(CX_R, sc3(mulV(M, cross(v, w)), s)), 'hint', 'M(v × w)', 2)];
  },
  hints: ({ k, v, w }) => {
    const M = CM[k].M, s = k === 'double' ? 0.6 : 1;
    return [
      [ring3(add3(CX_L, cross(v, w)), 0.22)],
      [t3(add3(CX_R, [0, 0, 1.7]), 'carry v × w over', 'hint')],
      [ar3(CX_R, add3(CX_R, sc3(mulV(M, cross(v, w)), s)), 'hint', 'M(v × w)', 2.5)],
      [path3(curl3(mulV(M, v), mulV(M, w), 0.5, 14, CX_R)), t3(add3(CX_R, [0, 0, 2.0]), 'curl Mv → Mw', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p === 0 && CM[k].ans === 1, hint: () => [t3([0, 0, -1.6], 'a mirror swaps hands', 'hint')] },
    { test: (p, { k }) => p === 0 && k === 'double', hint: () => [t3([0, 0, -1.6], 'lengths multiply', 'hint')] },
  ],
});

// P3: set |R(v × w)| from the turned pair.
type ClI = { a: number; b: number; th: number; R: Mat };
const clR = (i: ClI) => i.R;
const clLen = defineProbe<ClI, number>({
  id: 'rigid.rotation-cross-product/cross-length', concept: 'rigid.rotation-cross-product', pattern: 'set-value', prompt: 'Set the length of R(v × w).', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: ClI = { a: r.pick([1, 2, 3]), b: r.pick([2, 3, 4]), th: r.pick([30, 90, 150, 90]), R: turns([['z', r.pick([30, 60, -30])], ['x', r.pick([30, -30, 60])]]) };
      if (i.a * i.b * Math.sin(i.th * DEG) <= 12 && (i.a > 1 || i.b > 2)) return i;
    }
  },
  scene: (i) => {
    const R = clR(i), u = sc3(colsOf(R)[0]!, 1), u2 = colsOf(R)[1]!, s = 0.5;
    const v = sc3(u, i.a * s), w = sc3(add(scale(u, Math.cos(i.th * DEG)), scale(u2, Math.sin(i.th * DEG))), i.b * s);
    return scene3([floor3(5), ...compass(),
      ar3(O3, v, 'given', `Rv: ${i.a}`, 3), ar3(O3, w, 'given', `Rw: ${i.b}`, 3),
      path3(Array.from({ length: 13 }, (_, k) => sc3(add(scale(u, Math.cos((i.th * DEG * k) / 12)), scale(u2, Math.sin((i.th * DEG * k) / 12))), 0.45)), 'accent'),
      t3(sc3(add(scale(u, Math.cos((i.th * DEG) / 2)), scale(u2, Math.sin((i.th * DEG) / 2))), 0.7), `${i.th}°`, 'accent'),
      t3(TXT_AT, 'lengths drawn ×0.5', 'fixed'), t3(add3(TXT_AT, [0, 0, -0.3]), 'R turned v, w', 'fixed')], { distance: 6, target: [0, 0, 0.5] });
  },
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => Math.round(i.a * i.b * Math.sin(i.th * DEG) * 2) / 2,
  reveal: (i) => { const R = clR(i), c = colsOf(R)[2]!; return [ar3(O3, sc3(c, 0.5 * i.a * i.b * Math.sin(i.th * DEG)), 'truth', `|R(v × w)| = ${n(i.a * i.b * Math.sin(i.th * DEG))}`, 4)]; },
  hints: (i) => [
    [ring3(sc3(colsOf(clR(i))[0]!, 0.3), 0.2)],
    [t3(add3(TXT_AT, [0, 0, 0.35]), 'R keeps lengths, angles', 'hint')],
    [t3(add3(TXT_AT, [0, 0, -0.65]), '|v × w| = |v||w| sin θ', 'hint')],
    [t3(add3(TXT_AT, [0, 0, -0.95]), `sin ${i.th}° = ${i.th === 90 ? 1 : 0.5}`, 'hint')],
  ],
  misconceptions: [
    { test: (p, i) => i.th !== 90 && p === i.a * i.b, hint: () => [t3([0, 0, -1.2], 'include sin θ', 'hint')] },
    { test: (p, i) => p === i.a + i.b && p !== Math.round(i.a * i.b * Math.sin(i.th * DEG) * 2) / 2, hint: () => [t3([0, 0, -1.2], 'multiply, don’t add', 'hint')] },
  ],
});

// ═════════════ rigid.rotated-hat ═════════════
type RhI = { w: V3; ax: Ax; deg: number };
const RH_W: V3[] = [[1, 0, 0.6], [0, 1, 1], [1, 1, 0], [0.5, 0, 1.2], [1.2, 0.4, 0.4], [0, 1.2, 0.5]];
const rhR = (i: RhI) => axisRot(i.ax, i.deg);
const rhSpinEls = (w: V3, role: Role): El3[] => [ar3(O3, w, role, undefined, 3.5), ...spin3(sc3(w, 0.75), normalize(w), 0.3, role)];
const rhAxis = defineProbe<RhI, V3>({
  id: 'rigid.rotated-hat/new-spin-axis', concept: 'rigid.rotated-hat', pattern: 'place-point', prompt: 'Scene turns by R: place new axis.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: RhI = { w: r.pick(RH_W), ax: r.pick<Ax>(['x', 'y', 'z']), deg: r.pick([90, -90]) };
      const t = mulV(rhR(i), i.w);
      if (dist(t, i.w) < 0.9 || dist(t, mulV(transpose(rhR(i)), i.w)) < 0.9 || dist(t, SIDE) < 0.8) continue;
      return i;
    }
  },
  scene: (i) => scene3([floor3(5), ...compass(), ...rhSpinEls(i.w, 'given'), t3(sc3(i.w, 1.2), 'spin axis w', 'given'),
    { k: 'axis3', point: O3, dir: AXV[i.ax], length: 3.4, role: 'accent' }, ...spin3(sc3(AXV[i.ax], -1.4), sc3(AXV[i.ax], Math.sign(i.deg)), 0.3), t3(add3(sc3(AXV[i.ax], -1.4), [0, 0, 0.5]), `R: ${sgnDeg(i.deg)} about ${i.ax}`, 'accent')], VIEW3),
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: (i) => P3(mulV(rhR(i), i.w)),
  tolerance: 0.25,
  reveal: (i) => [...rhSpinEls(P3(mulV(rhR(i), i.w)), 'truth'), t3(sc3(mulV(rhR(i), i.w), 1.2), 'Rw', 'truth')],
  hints: (i) => [
    [ring3(i.w, 0.22)],
    [t3(add3(TXT_AT, [0, 0, 0]), 'axis turns along', 'hint')],
    [path3(Array.from({ length: 13 }, (_, k) => P3(mulV(axisRot(i.ax, (i.deg * k) / 12), i.w))))],
    [zone3(P3(mulV(rhR(i), i.w)), 0.5)],
  ],
  misconceptions: [
    { test: (p, i) => near3(p, i.w, 0.3), hint: () => [t3([0, 0, -1.3], 'axis moves too', 'hint')] },
    { test: (p, i) => near3(p, mulV(transpose(rhR(i)), i.w), 0.3), hint: () => [t3([0, 0, -1.3], 'turned wrong way', 'hint')] },
  ],
});

// P2: which matrix equals R ŵ Rᵀ?
type RmK = 'right' | 'plain' | 'back' | 'neg';
type RmI2 = { w: V3; ax: Ax; deg: number; opts: RmK[] };
const RM_W: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 2, 0], [0, 1, 2], [2, 0, 1]];
const rmMat = (k: RmK, i: RmI2) => {
  const R = axisRot(i.ax, i.deg), Rw = mulV(R, i.w), Rt = mulV(transpose(R), i.w);
  return clean(k === 'right' ? hat(Rw) : k === 'plain' ? hat(i.w) : k === 'back' ? hat(Rt) : hat(scale(Rw, -1)));
};
const rhPick = defineProbe<RmI2, number>({
  id: 'rigid.rotated-hat/which-matrix', concept: 'rigid.rotated-hat', pattern: 'pick-picture', prompt: 'Which matrix equals R ŵ Rᵀ?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: RmI2 = { w: r.pick(RM_W), ax: r.pick<Ax>(['x', 'y', 'z']), deg: r.pick([90, -90]), opts: r.shuffle<RmK>(['right', 'plain', 'back', 'neg']) };
      const ms = i.opts.map((k) => JSON.stringify(rmMat(k, i)));
      if (new Set(ms).size === 4) return i;
    }
  },
  scene: (i) => scene3([floor3(5), ...compass(), ar3(O3, i.w, 'given', `w = ${fmtV(i.w)}`, 3.5),
    { k: 'axis3', point: O3, dir: AXV[i.ax], length: 3.4, role: 'accent' }, ...spin3(sc3(AXV[i.ax], -1.4), sc3(AXV[i.ax], Math.sign(i.deg)), 0.3), t3(add3(sc3(AXV[i.ax], -1.4), [0, 0, 0.5]), `R: ${sgnDeg(i.deg)} about ${i.ax}`, 'accent')], VIEW3),
  widget: (i) => ({ k: 'choice', options: i.opts.map((k) => scene2([-1.6, -1.2, 1.6, 1.2], ...mx(rmMat(k, i), [-1.2, 0.93], { size: 17 }))) }),
  truth: (i) => i.opts.indexOf('right'),
  reveal: (i) => [ar3(O3, P3(mulV(axisRot(i.ax, i.deg), i.w)), 'truth', 'Rw', 4), t3(add3(TXT_AT, [0, 0, -0.3]), 'R ŵ Rᵀ = (Rw)^', 'truth')],
  hints: (i) => [
    [ring3(i.w, 0.22)],
    [t3(add3(TXT_AT, [0, 0, 0]), 'R ŵ Rᵀ = (Rw)^', 'hint')],
    [path3(Array.from({ length: 13 }, (_, k) => P3(mulV(axisRot(i.ax, (i.deg * k) / 12), i.w))))],
    [t3(add3(TXT_AT, [0, 0, 0.3]), `Rw = ${fmtV(clean([mulV(axisRot(i.ax, i.deg), i.w) as number[]])[0]!)}`, 'hint')],
  ],
  misconceptions: [
    { test: (p, i) => i.opts[p] === 'plain', hint: () => [t3([0, 0, -1.3], 'the axis turns', 'hint')] },
    { test: (p, i) => i.opts[p] === 'back', hint: () => [t3([0, 0, -1.3], 'that uses Rᵀw', 'hint')] },
  ],
});

// P3: place R ŵ Rᵀ p (= (Rw) × p).
type RpI = { w: V3; ax: Ax; deg: number; p: V3 };
const RP_W: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const RP_P: V3[] = [[1, 1, 0], [1, 0, 1], [0, 1, 1], [1.2, -0.6, 0.5], [0.6, 1.2, 0.4], [-0.8, 1, 0.6]];
const rpRw = (i: RpI) => P3(clean([mulV(axisRot(i.ax, i.deg), i.w) as number[]])[0]!);
const rhPoint = defineProbe<RpI, V3>({
  id: 'rigid.rotated-hat/conjugate-point', concept: 'rigid.rotated-hat', pattern: 'place-point', prompt: 'Place the tip of R ŵ Rᵀ p.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: RpI = { w: r.pick(RP_W), ax: r.pick<Ax>(['x', 'y', 'z']), deg: r.pick([90, -90]), p: r.pick(RP_P) };
      const t = cross(rpRw(i), i.p);
      if (dist(rpRw(i), i.w) < 0.5 || norm(t) < 0.7 || dist(t, cross(i.w, i.p)) < 0.8 || dist(t, SIDE) < 0.8 || dist(t, i.p) < 0.6) continue;
      return i;
    }
  },
  scene: (i) => scene3([floor3(5), ...compass(), ar3(O3, i.w, 'given', 'w', 3.5), ar3(O3, i.p, 'fixed', 'p', 3), pt3(i.p, 'fixed', undefined, 0.06),
    { k: 'axis3', point: O3, dir: AXV[i.ax], length: 3.4, role: 'accent' }, ...spin3(sc3(AXV[i.ax], -1.4), sc3(AXV[i.ax], Math.sign(i.deg)), 0.3), t3(add3(sc3(AXV[i.ax], -1.4), [0, 0, 0.5]), `R: ${sgnDeg(i.deg)} about ${i.ax}`, 'accent')], VIEW3),
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: (i) => P3(cross(rpRw(i), i.p)),
  tolerance: 0.25,
  reveal: (i) => [ar3(O3, P3(cross(rpRw(i), i.p)), 'truth', '(Rw) × p', 4), ar3(O3, rpRw(i), 'truth', 'Rw', 1.5)],
  hints: (i) => [
    [ring3(i.w, 0.22)],
    [t3(add3(TXT_AT, [0, 0, 0]), 'R ŵ Rᵀ = (Rw)^', 'hint')],
    [ar3(O3, rpRw(i), 'hint', 'Rw', 2.5)],
    [path3(curl3(rpRw(i), i.p, 0.6)), t3(sc3(add(rpRw(i), i.p), 0.55), 'curl Rw → p', 'hint')],
  ],
  misconceptions: [
    { test: (x, i) => near3(x, cross(i.w, i.p), 0.3), hint: () => [t3([0, 0, -1.3], 'that is ŵ p', 'hint')] },
    { test: (x, i) => near3(x, cross(i.p, rpRw(i)), 0.3), hint: () => [t3([0, 0, -1.3], 'Rw × p, in order', 'hint')] },
  ],
});

// ═════════════ rigid.rotations-are-rigid ═════════════
type RdI = { p: V3; d: V3; ax: Ax; deg: number };
// whole-number lengths 3, 5, 7, 9 (3 and 5 may double to 6 and 10); signs are random per component
const RD_D: V3[] = [[2, 2, 1], [1, 2, 2], [0, 3, 4], [3, 0, 4], [2, 3, 6], [6, 2, 3], [1, 4, 8], [4, 4, 7]];
const rdS = (d: readonly number[]) => 2.6 / norm(d);
const sqTerm = (x: number) => (x < 0 ? `(${n(x)})²` : `${n(x)}²`);
const rdDist = defineProbe<RdI, number>({
  id: 'rigid.rotations-are-rigid/new-distance', concept: 'rigid.rotations-are-rigid', pattern: 'set-value', prompt: 'Set |Rp − Rq| after the turn.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const base = r.pick(RD_D), k = norm(base) < 6 ? r.pick([1, 1, 2]) : 1;
      const d = P3(base.map((x) => x * k * r.sign()));
      const p: V3 = [r.pick([-1, 0, 1]), r.pick([-1, 0, 1]), r.pick([0, 0.5])], ax = r.pick<Ax>(['x', 'z']), deg = r.pick([90, -90, 45]);
      const R = axisRot(ax, deg), s = rdS(d);
      if (dist(mulV(R, p), p) * s < 0.35 || dist(mulV(R, add(p, d)), add(p, d)) * s < 0.35) continue; // Rp, Rq never hide p, q
      return { p, d, ax, deg };
    }
  },
  scene: ({ p, d, ax, deg }) => {
    const q = add3(p, d), s = rdS(d), R = axisRot(ax, deg);
    const P = sc3(p, s), Q = sc3(q, s), RP = P3(mulV(R, P)), RQ = P3(mulV(R, Q));
    return scene3([floor3(5), ...compass(),
      pt3(P, 'fixed', 'p', 0.06), pt3(Q, 'fixed', 'q', 0.06), seg3(P, Q, 'fixed', true),
      pt3(RP, 'given', 'Rp', 0.08), pt3(RQ, 'given', 'Rq', 0.08), seg3(RP, RQ, 'accent', true),
      t3(add3(TXT_AT, [0, 0, 0.3]), `p = ${fmtV(p)}`), t3(TXT_AT, `q = ${fmtV(q)}`), t3(add3(TXT_AT, [0, 0, -0.3]), `R: ${sgnDeg(deg)} about ${ax}`, 'accent'), t3(add3(TXT_AT, [0, 0, -0.6]), `drawn ×${n(s)}`, 'fixed')], VIEW3);
  },
  widget: () => ({ k: 'value', min: 0, max: 14, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ d }) => norm(d),
  reveal: ({ p, d }) => {
    const s = rdS(d), P = sc3(p, s), Q = sc3(add(p, d), s);
    return [seg3(P, Q, 'truth'), t3(add3(TXT_AT, [0, 0, -0.95]), `|q − p| = ${n(norm(d))}`, 'truth')];
  },
  hints: ({ p, d }) => {
    const s = rdS(d), P = sc3(p, s), sq = d.reduce((a, x) => a + x * x, 0);
    const legs: V3[] = [P, add3(P, [d[0]! * s, 0, 0]), add3(P, [d[0]! * s, d[1]! * s, 0]), add3(P, sc3(d, s))];
    return [
      [ring3(P, 0.2), ring3(sc3(add(p, d), s), 0.2)],
      [t3(add3(TXT_AT, [0, 0, 0.65]), 'turns keep distances', 'hint')],
      [path3(legs), t3(add3(TXT_AT, [0, 0, -0.95]), `q − p = ${fmtV(d)}`, 'hint')],
      [t3(add3(TXT_AT, [0, 0, -1.25]), `${d.map(sqTerm).join(' + ')} = ${sq}`, 'hint'), t3(add3(TXT_AT, [0, 0, -1.55]), `|q − p| = √${sq}`, 'hint')],
    ];
  },
  misconceptions: [
    { test: (x, { d }) => x === Math.abs(d[0]) + Math.abs(d[1]) + Math.abs(d[2]), hint: () => [t3([0, 0, -1.3], 'straight-line distance', 'hint')] },
    { test: (x, { d }) => x === d.reduce((a, y) => a + y * y, 0), hint: () => [t3([0, 0, -1.3], 'take the square root', 'hint')] },
  ],
});

// P2: which images of the lettered frame could come from some R in SO(3)?
type RgK = 'rot' | 'rot2' | 'mirror' | 'long' | 'lean';
type RgI = { kinds: RgK[]; Rs: Mat[] };
const rgCols = (k: RgK, R: Mat): V3[] => {
  const c = colsOf(R);
  if (k === 'mirror') return [c[0]!, c[1]!, sc3(c[2]!, -1)];
  if (k === 'long') return [sc3(c[0]!, 1.6), c[1]!, c[2]!];
  if (k === 'lean') return [c[0]!, P3(normalize(add(c[1]!, scale(c[0]!, 0.9)))), c[2]!];
  return c;
};
const rgPick = defineProbe<RgI, number[]>({
  id: 'rigid.rotations-are-rigid/possible-images', concept: 'rigid.rotations-are-rigid', pattern: 'pick-picture', prompt: 'Pick every frame some R could make.', difficulty: 3,
  generate: (r) => {
    const good = r.pick([1, 2, 2, 3]);
    const kinds = r.shuffle<RgK>([...r.shuffle<RgK>(['rot', 'rot2']).concat(['rot']).slice(0, good), ...r.shuffle<RgK>(['mirror', 'long', 'lean']).slice(0, 4 - good)]);
    const Rs = kinds.map(() => { let R = quarterR(r); while (!readable(R, ROW_YAW, 0.62, 0.75)) R = quarterR(r); return R; });
    return { kinds, Rs };
  },
  scene: ({ kinds, Rs }) => scene3([
    ...triad(colsOf(I3), [0, 0, 1.9], 0.7), t3(add3([0, 0, 2.0], sc3(ROW_RIGHT, -0.9)), 'start', 'fixed'),
    ...kinds.flatMap((k, j) => [...triad(rgCols(k, Rs[j]!), rowAt(j), 1), t3(under(rowAt(j)), ABCD[j]!)]),
  ], { ...ROW_VIEW, pitch: 0.62, target: [0, 0, 0.5] }),
  widget: ({ kinds, Rs }) => ({ k: 'pick', options: kinds.map((k, j) => scene3(triad(rgCols(k, Rs[j]!), O3, 1), { ...CARD_VIEW, pitch: 0.62, distance: 4.6, target: [0, 0, 0] })) }),
  truth: ({ kinds }) => kinds.map((k, j) => (k === 'rot' || k === 'rot2' ? j : -1)).filter((j) => j >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, j): El3[] => (k === 'rot' || k === 'rot2' ? [{ k: 'sphere3', c: rowAt(j), r: 1.25, role: 'truth', opacity: 0.12 }] : [])),
  hints: ({ kinds, Rs }) => [
    [t3([0, 0, 2.7], 'three checks', 'hint')],
    [t3([0, 0, -2.0], 'lengths equal?', 'hint')],
    [t3([0, 0, -2.35], 'right angles?', 'hint')],
    kinds.map((k, j) => path3(curl3(rgCols(k, Rs[j]!)[0]!, rgCols(k, Rs[j]!)[1]!, 0.5, 14, rowAt(j)))),
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'mirror'), hint: () => [t3([0, 0, -2.7], 'a mirror swaps hands', 'hint')] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'lean'), hint: () => [t3([0, 0, -2.7], 'x, y not ⟂', 'hint')] },
  ],
});

// P3: O, p, r, q form a rigid piece; R turns it. Rp and Rr are shown — place Rq.
type RqI = { ax: Ax; deg: number; p: V3; r: V3; q: V3 };
const RQ_SETS: [V3, V3, V3][] = [
  [[1.4, 0, 0], [0, 1.2, 0], [0.6, 0.5, 1]], [[1.2, 0, 0.3], [0, 1.2, 0], [0.5, 0.6, -0.8]], [[1.3, 0.3, 0], [0, 0, 1.2], [0.4, 1, 0.5]], [[0, 1.3, 0], [0, 0, 1.2], [1, 0.4, 0.4]],
];
const rqImg = (i: RqI, x: V3) => P3(mulV(axisRot(i.ax, i.deg), x));
const rqPlace = defineProbe<RqI, V3>({
  id: 'rigid.rotations-are-rigid/third-point', concept: 'rigid.rotations-are-rigid', pattern: 'place-point', prompt: 'Rp and Rr are shown: place Rq.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [p, rr, q] = r.pick(RQ_SETS), i: RqI = { ax: r.pick<Ax>(['x', 'y', 'z']), deg: r.pick([90, -90]), p, r: rr, q };
      const t = rqImg(i, q);
      if (dist(t, q) < 0.8 || dist(t, SIDE) < 0.8) continue;
      return i;
    }
  },
  scene: (i) => {
    const Rp = rqImg(i, i.p), Rr = rqImg(i, i.r);
    return scene3([floor3(5), ...compass(),
      pt3(O3, 'fixed', 'O', 0.06), seg3(O3, i.p, 'fixed'), seg3(O3, i.r, 'fixed'), seg3(O3, i.q, 'fixed'), seg3(i.p, i.q, 'fixed'), seg3(i.r, i.q, 'fixed'),
      pt3(i.p, 'fixed', 'p', 0.06), pt3(i.r, 'fixed', 'r', 0.06), pt3(i.q, 'fixed', 'q', 0.06),
      seg3(O3, Rp, 'given'), seg3(O3, Rr, 'given'), pt3(Rp, 'given', 'Rp', 0.08), pt3(Rr, 'given', 'Rr', 0.08),
      t3(TXT_AT, 'O stays put', 'fixed')], VIEW3);
  },
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: (i) => rqImg(i, i.q),
  tolerance: 0.25,
  reveal: (i) => { const t = rqImg(i, i.q); return [pt3(t, 'truth', 'Rq', 0.1), seg3(O3, t, 'truth'), seg3(rqImg(i, i.p), t, 'truth'), seg3(rqImg(i, i.r), t, 'truth')]; },
  hints: (i) => {
    const Rp = rqImg(i, i.p), Rr = rqImg(i, i.r);
    return [
      [ring3(i.q, 0.22)],
      [t3(add3(TXT_AT, [0, 0, 0.35]), 'same lengths, hand', 'hint')],
      [path3(curl3(Rp, Rr, 0.6)), t3(sc3(add(Rp, Rr), 0.55), 'curl Rp → Rr', 'hint')],
      [ar3(O3, sc3(P3(normalize(cross(Rp, Rr))), Math.sign(dot(i.q, cross(i.p, i.r))) * 1.0), 'hint', 'q’s side', 2)],
    ];
  },
  misconceptions: [
    { test: (x, i) => { const Rp = rqImg(i, i.p), Rr = rqImg(i, i.r), m = P3(normalize(cross(Rp, Rr))), t = rqImg(i, i.q); return near3(x, sub(t, scale(m, 2 * dot(t, m))), 0.3); }, hint: () => [t3([0, 0, -1.3], 'mirror: wrong hand', 'hint')] },
    { test: (x, i) => near3(x, i.q, 0.3), hint: () => [t3([0, 0, -1.3], 'q turns too', 'hint')] },
  ],
});

// ═════════════ rigid.rotation-velocity-ode ═════════════
type VvI = { w: V3; q: V3 };
const VV_W: V3[] = [[0, 0, 1], [0, 0, -1], [1, 0, 0], [0, 1, 0]];
const VV_Q: V3[] = [[1.2, 0, 0.5], [0, 1.2, 0.6], [1, 1, 0.3], [-1, 0.8, 0.8], [0.8, -1, 1], [1.2, 0.6, 0]];
const vvVel = defineProbe<VvI, V3>({
  id: 'rigid.rotation-velocity-ode/point-velocity', concept: 'rigid.rotation-velocity-ode', pattern: 'place-point', prompt: 'Place the tip of q’s velocity arrow.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: VvI = { w: r.pick(VV_W), q: r.pick(VV_Q) }, v = cross(i.w, i.q);
      if (norm(v) < 0.8 || dist(add(i.q, v), SIDE) < 0.8) continue;
      return i;
    }
  },
  scene: ({ w, q }) => {
    const foot = sc3(w, dot(w, q));
    return scene3([floor3(5), ...compass(),
      { k: 'axis3', point: O3, dir: w, length: 3.6, role: 'accent' }, ar3(O3, w, 'accent', 'ω (unit)', 3.5), ...spin3(sc3(w, 1.5), w, 0.3),
      seg3(foot, q, 'fixed', true), pt3(q, 'given', 'q', 0.09), t3(TXT_AT, '1 rad/s', 'accent')], VIEW3);
  },
  widget: ({ q }) => ({ k: 'point3', start: add3(q, [0, 0, 0.9]), snap: 0.05 }),
  truth: ({ w, q }) => add3(q, cross(w, q)),
  tolerance: 0.25,
  reveal: ({ w, q }) => [ar3(q, add3(q, cross(w, q)), 'truth', 'ω × q', 4)],
  hints: ({ w, q }) => {
    const foot = sc3(w, dot(w, q)), rr = norm(sub(q, foot)), e1 = P3(normalize(sub(q, foot))), e2 = P3(cross(w, e1));
    return [
      [ring3(q, 0.22)],
      [path3(Array.from({ length: 25 }, (_, k) => add3(foot, add3(sc3(e1, rr * Math.cos((k * PI) / 12)), sc3(e2, rr * Math.sin((k * PI) / 12))))), 'hint', true)],
      [t3(add3(TXT_AT, [0, 0, -0.3]), `speed = ${n(Math.round(rr * 100) / 100)}`, 'hint')],
      [path3(curl3(w, q, 0.6)), t3(add3(TXT_AT, [0, 0, -0.6]), 'v = ω × q', 'hint')],
    ];
  },
  misconceptions: [
    { test: (x, { w, q }) => near3(x, sub(q, cross(w, q)), 0.3), hint: () => [t3([0, 0, -1.3], 'wrong way round', 'hint')] },
    { test: (x, { w, q }) => near3(x, add(q, w), 0.3), hint: () => [t3([0, 0, -1.3], 'not along axis', 'hint')] },
  ],
});

// P2: velocity arrows along a rod; place the point that does not move.
type VzI = { w: V3; s: number; d: V3; a: number; b: number };
const VZ_W: V3[] = [[0, 0, 1], [1, 0, 0], [0, 1, 0]];
const VZ_D: V3[] = [[1, 0.4, 0], [0, 1, 0.5], [0.6, 0, 1], [1, 1, 0.4]];
const vzRod = (i: VzI, t: number) => add3(sc3(i.w, i.s), sc3(i.d, t));
const vzZero = defineProbe<VzI, V3>({
  id: 'rigid.rotation-velocity-ode/still-point', concept: 'rigid.rotation-velocity-ode', pattern: 'place-point', prompt: 'Place the rod point that does not move.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const w = r.pick(VZ_W), d = P3(normalize(r.pick(VZ_D))), s = r.pick([0.4, 0.8, 1.0]);
      if (norm(cross(w, d)) < 0.6) continue;
      const i: VzI = { w, s, d, a: r.pick([0.8, 1.0]), b: r.pick([1.6, 1.8]) };
      if (r.sign() < 0) { i.a = i.b; i.b = 0.9; }
      return i;
    }
  },
  scene: (i) => {
    const ts = [-i.a, -i.a / 2, i.b / 3, (2 * i.b) / 3, i.b];
    return scene3([floor3(5), ...compass(),
      { k: 'box3', g: pose3(fromColsM([i.d, P3(normalize(cross(i.w, i.d))), P3(cross(i.d, normalize(cross(i.w, i.d))))]), vzRod(i, (i.b - i.a) / 2)), half: [(i.a + i.b) / 2, 0.06, 0.06], role: 'given', opacity: 0.5 },
      ...ts.map((t) => ar3(vzRod(i, t), add3(vzRod(i, t), sc3(cross(i.w, vzRod(i, t)), 0.7)), 'accent', undefined, 2.5)),
      t3(TXT_AT, 'arrows: velocities', 'accent'), t3(add3(TXT_AT, [0, 0, -0.3]), 'axis hidden', 'fixed')], VIEW3);
  },
  widget: () => ({ k: 'point3', start: [1.6, -1.9, 0.2], snap: 0.05 }),
  truth: (i) => vzRod(i, 0),
  tolerance: 0.25,
  reveal: (i) => [pt3(vzRod(i, 0), 'truth', 'v = 0', 0.1), { k: 'axis3', point: O3, dir: i.w, length: 4, role: 'truth' }],
  hints: (i) => [
    [ring3(vzRod(i, -i.a), 0.2), ring3(vzRod(i, i.b), 0.2)],
    [t3(add3(TXT_AT, [0, 0, 0.35]), 'arrows flip there', 'hint')],
    [seg3(vzRod(i, -i.a / 2), vzRod(i, i.b / 3), 'hint')],
    [t3(add3(TXT_AT, [0, 0, 0.65]), 'speed ∝ distance', 'hint')],
  ],
  misconceptions: [
    { test: (x, i) => near3(x, vzRod(i, (i.b - i.a) / 2), 0.3), hint: () => [t3([0, 0, -1.3], 'not the middle', 'hint')] },
  ],
});

// P3: top view of a disc spinning out of the page; draw q's velocity.
type V2I = { rate: number; sgn: 1 | -1; q: V2 };
const V2_VIEW: View = [-6.5, -4.5, 6.5, 4.5];
const vv2 = defineProbe<V2I, V2>({
  id: 'rigid.rotation-velocity-ode/disc-velocity', concept: 'rigid.rotation-velocity-ode', pattern: 'place-vector', prompt: 'Draw q’s velocity: q̇ = ω × q.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: V2I = { rate: r.pick([0.5, 1, 1.5]), sgn: r.sign(), q: [r.int(-2, 2), r.int(-2, 2)] };
      if (norm(i.q) < 1.8) continue;
      const t = add2(i.q, sc2([-i.q[1], i.q[0]], i.sgn * i.rate));
      if (!inView(t, V2_VIEW, 0.6) || norm(t) < 0.8) continue;
      return i;
    }
  },
  scene: ({ rate, sgn, q }) => G(V2_VIEW,
    { k: 'circle', c: [0, 0], r: 3.2, role: 'given', fill: true },
    dot2([0, 0], 'accent', sgn > 0 ? 'ω ⊙' : 'ω ⊗', 6), ...turnArrow([0, 0], 3.7, 20, sgn * 70, 'accent'),
    dot2(q, 'given', 'q', 7), seg([0, 0], q, 'fixed', true, 1.5),
    txt([-4.8, 3.9], `${rate} rad/s`, 'accent', 20), txt([-4.8, 3.2], sgn > 0 ? 'out of page' : 'into page', 'accent', 14)),
  widget: ({ q }) => ({ k: 'vector', from: q, start: add2(q, sc2(normalize(q), 0.8)), snap: 0.1 }),
  truth: ({ rate, sgn, q }) => add2(q, sc2([-q[1], q[0]], sgn * rate)),
  tolerance: 0.25,
  reveal: ({ rate, sgn, q }) => [truthArrow(q, add2(q, sc2([-q[1], q[0]], sgn * rate)), 'q̇')],
  hints: ({ rate, sgn, q }) => [
    [ring(q, 0.4)],
    [...turnArrow([0, 0], norm(q), Math.atan2(q[1], q[0]) / DEG, sgn * 40, 'hint')],
    [seg(q, add2(q, sc2([-q[1], q[0]], 0.9 / norm(q) * 3)), 'hint', true, 1.5), seg(q, add2(q, sc2([q[1], -q[0]], 0.9 / norm(q) * 3)), 'hint', true, 1.5)],
    [note([4.4, -3.9], `speed = ${rate} × ${n(Math.round(norm(q) * 100) / 100)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { rate, sgn, q }) => near3(p, add2(q, sc2([-q[1], q[0]], -sgn * rate)), 0.35), hint: () => [note([4.4, 3.9], 'check spin sense', 14)] },
    { test: (p, { q }) => Math.abs(dot(sub2(p, q), q)) > 0.6 * norm(sub2(p, q)) * norm(q), hint: () => [note([4.4, 3.9], 'velocity ⟂ radius', 14)] },
  ],
});

// ═════════════ rigid.exp-rotation ═════════════
type EpI = { ax: Ax; sgn: 1 | -1; th: number; p: V3 };
const EP_P: V3[] = [[1, 0, 0], [0, 1, 0], [1, 0, 1], [0, 1.2, 0.6], [1.2, 0.6, 0], [0.6, 0, 1.2], [1, 1, 0.5]];
const epR = (i: EpI) => expSO3(sc3(AXV[i.ax], i.sgn), i.th * DEG);
const epPoint = defineProbe<EpI, V3>({
  id: 'rigid.exp-rotation/where-point', concept: 'rigid.exp-rotation', pattern: 'place-point', prompt: 'Place e^(ω̂θ) p.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: EpI = { ax: r.pick<Ax>(['x', 'y', 'z']), sgn: r.sign(), th: r.pick([90, 180, 90, 60, 120]), p: r.pick(EP_P) };
      const t = mulV(epR(i), i.p);
      if (dist(t, i.p) < 0.9 || dist(t, SIDE) < 0.8) continue;
      return i;
    }
  },
  scene: (i) => {
    const w = sc3(AXV[i.ax], i.sgn);
    return scene3([floor3(5), ...compass(),
      { k: 'axis3', point: O3, dir: w, length: 3.6, role: 'accent' }, ar3(O3, w, 'accent', 'ω', 3.5), ...spin3(sc3(w, 1.5), w, 0.3),
      pt3(i.p, 'given', 'p', 0.09), seg3(sc3(w, dot(w, i.p)), i.p, 'fixed', true),
      t3(TXT_AT, `ω = ${i.sgn > 0 ? '' : '−'}${i.ax}`, 'accent'), t3(add3(TXT_AT, [0, 0, -0.3]), `θ = ${i.th === 90 ? 'π/2' : i.th === 180 ? 'π' : i.th === 60 ? 'π/3' : '2π/3'}`, 'accent')], VIEW3);
  },
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: (i) => P3(mulV(epR(i), i.p)),
  tolerance: 0.25,
  reveal: (i) => { const w = sc3(AXV[i.ax], i.sgn); return [pt3(P3(mulV(epR(i), i.p)), 'truth', 'e^(ω̂θ)p', 0.1), path3(Array.from({ length: 13 }, (_, k) => P3(mulV(expSO3(w, (i.th * DEG * k) / 12), i.p))), 'truth')]; },
  hints: (i) => {
    const w = sc3(AXV[i.ax], i.sgn), foot = sc3(w, dot(w, i.p));
    return [
      [ring3(i.p, 0.22)],
      [t3(add3(TXT_AT, [0, 0, 0.35]), 'spin about ω for θ', 'hint')],
      // H3: the whole orbit, with a small head just past p showing the +ω sense
      [path3(Array.from({ length: 25 }, (_, k) => P3(mulV(expSO3(w, (k * PI) / 12), i.p))), 'hint', true), pt3(foot, 'hint', 'centre', 0.05),
        ar3(P3(mulV(expSO3(w, 0.15), i.p)), P3(mulV(expSO3(w, 0.45), i.p)), 'hint', undefined, 2)],
      // H4: the first half of the turn, drawn thick with a head, so it stands out from the orbit
      [{ ...path3(Array.from({ length: 6 }, (_, k) => P3(mulV(expSO3(w, (i.th * DEG * k) / 12), i.p)))), width: 5 },
        ar3(P3(mulV(expSO3(w, (i.th * DEG * 4.5) / 12), i.p)), P3(mulV(expSO3(w, (i.th * DEG) / 2), i.p)), 'hint', undefined, 5),
        t3(add3(P3(mulV(expSO3(w, (i.th * DEG) / 2), i.p)), [0, 0, 0.25]), 'halfway', 'hint')],
    ];
  },
  misconceptions: [
    { test: (x, i) => i.th !== 180 && near3(x, mulV(expSO3(sc3(AXV[i.ax], -i.sgn), i.th * DEG), i.p), 0.3), hint: () => [t3([0, 0, -1.3], 'right-hand rule on ω', 'hint')] },
  ],
});

// P2: turn the ghost to e^(ω̂θ) for an axis and angle.
type EfK = 'z90' | 'x90' | 'y180' | 'diag120' | 'xy180' | 'nz90' | 'nz180' | 'nx90' | 'xz180' | 'd2_120' | 'y90' | 'd3_240';
const EF: Record<EfK, { w: V3; th: number; wTxt: string; thTxt: string }> = {
  z90: { w: [0, 0, 1], th: 90, wTxt: 'ω = z', thTxt: 'θ = π/2' },
  nz90: { w: [0, 0, -1], th: 90, wTxt: 'ω = −z', thTxt: 'θ = π/2' },
  x90: { w: [1, 0, 0], th: 90, wTxt: 'ω = x', thTxt: 'θ = π/2' },
  y180: { w: [0, 1, 0], th: 180, wTxt: 'ω = y', thTxt: 'θ = π' },
  diag120: { w: P3(normalize([1, 1, 1])), th: 120, wTxt: 'ω = (1,1,1)/√3', thTxt: 'θ = 2π/3' },
  xy180: { w: P3(normalize([1, 1, 0])), th: 180, wTxt: 'ω = (1,1,0)/√2', thTxt: 'θ = π' },
  nz180: { w: [0, 0, -1], th: 180, wTxt: 'ω = −z', thTxt: 'θ = π' },
  nx90: { w: [-1, 0, 0], th: 90, wTxt: 'ω = −x', thTxt: 'θ = π/2' },
  y90: { w: [0, 1, 0], th: 90, wTxt: 'ω = y', thTxt: 'θ = π/2' },
  xz180: { w: P3(normalize([1, 0, 1])), th: 180, wTxt: 'ω = (1,0,1)/√2', thTxt: 'θ = π' },
  d2_120: { w: P3(normalize([1, -1, 1])), th: 120, wTxt: 'ω = (1,−1,1)/√3', thTxt: 'θ = 2π/3' },
  d3_240: { w: P3(normalize([-1, 1, 1])), th: 240, wTxt: 'ω = (−1,1,1)/√3', thTxt: 'θ = 4π/3' },
};
/** Its own camera: from here (1,1,1), (1,1,0) and the other ω are well off every coordinate axis on screen. */
const EF_VIEW = { distance: 6.5, target: [0, 0, 0.4] as V3, yaw: -1.6, pitch: 0.65 };
const efR = (k: EfK) => clean(expSO3(EF[k].w, EF[k].th * DEG));
const efFrame = defineProbe<{ k: EfK }, Mat>({
  id: 'rigid.exp-rotation/turn-frame', concept: 'rigid.exp-rotation', pattern: 'place-frame', prompt: 'Turn the ghost to e^(ω̂θ).', difficulty: 3,
  generate: (r) => ({ k: r.pick<EfK>(['z90', 'nz90', 'x90', 'y180', 'diag120', 'xy180', 'nz180', 'nx90', 'xz180', 'd2_120', 'y90', 'd3_240']) }),
  scene: ({ k }) => {
    const w = EF[k].w;
    return scene3([floor3(5),
      // the start frame: thin solid grey arrows (dashes vanished under the ghost)
      ...colsOf(I3).flatMap((u, j) => [ar3(O3, sc3(u, 1.2), 'fixed', undefined, 1.5), t3(sc3(u, 1.45), 'xyz'[j]!, 'fixed')]), t3([0, 0, -0.35], 'grey: start', 'fixed'),
      { k: 'axis3', point: O3, dir: w, length: 4, role: 'accent' }, ar3(O3, sc3(w, 1.8), 'accent', 'ω', 3), ...spin3(sc3(w, 2.0), w, 0.3),
      t3(TXT_AT, EF[k].wTxt, 'accent'), t3(add3(TXT_AT, [0, 0, -0.3]), EF[k].thTxt, 'accent')], EF_VIEW);
  },
  widget: () => ({ k: 'frame3', start: pose3(I3) }),
  truth: ({ k }) => pose3(efR(k)),
  reveal: ({ k }) => frame3(efR(k), O3, 'truth', 'e^(ω̂θ)', 1.25),
  hints: ({ k }) => {
    const w = EF[k].w, x = colsOf(I3)[0]!, R = efR(k);
    const ax = Math.abs(dot(w, x)) > 0.99 ? colsOf(I3)[1]! : x; // follow a tip that actually moves
    return [
      [ring3(sc3(ax, 1.2), 0.2)],
      [t3(add3(TXT_AT, [0, 0, 0.35]), 'spin each tip', 'hint')],
      [path3(Array.from({ length: 13 }, (_, j) => sc3(P3(mulV(expSO3(w, (EF[k].th * DEG * j) / 12), ax)), 1.2)))],
      [ar3(O3, sc3(P3(mulV(R, ax)), 1.2), 'hint', Math.abs(dot(w, x)) > 0.99 ? 'new y' : 'new x', 2)],
    ];
  },
  misconceptions: [{ test: (g, { k }) => rotDist(rotOf(g), clean(expSO3(EF[k].w, -EF[k].th * DEG))) < 0.2 && EF[k].th !== 180, hint: () => [t3([0, 0, -1.3], 'right-hand rule on ω', 'hint')] }],
});

// P3: the frame already spun θ₀ about ω; set θ that brings it home.
type EbI = { th0: number; ax: Ax };
const ebBack = defineProbe<EbI, number>({
  id: 'rigid.exp-rotation/back-home', concept: 'rigid.exp-rotation', pattern: 'set-value', prompt: 'Set the smallest θ > 0 to return.', difficulty: 2,
  generate: (r) => ({ th0: r.pick([90, 120, 135, 45, 210, 270, 300]), ax: r.pick<Ax>(['x', 'z']) }),
  scene: ({ th0, ax }) => scene3([floor3(5),
    ...refAxes(O3, 1.3), ...frame3(axisRot(ax, th0), O3, 'given', 'now', 1.2),
    { k: 'axis3', point: O3, dir: AXV[ax], length: 4, role: 'accent' }, ...spin3(sc3(AXV[ax], 1.9), AXV[ax], 0.3),
    t3(TXT_AT, `ω = ${ax}`, 'accent'), t3(add3(TXT_AT, [0, 0, -0.3]), `spun ${th0}° so far`, 'given'), t3(add3(TXT_AT, [0, 0, -0.6]), 'dashed: start', 'fixed')], { distance: 6.5, target: [0, 0, 0.4] }),
  widget: () => ({ k: 'value', min: 0, max: 360, step: 15, start: 0, display: 'slider' }),
  truth: ({ th0 }) => 360 - th0,
  reveal: ({ th0, ax }) => [...frame3(I3, O3, 'truth', 'home', 1.3), t3(add3(TXT_AT, [0, 0, -0.95]), `${th0}° + ${360 - th0}° = 360°`, 'truth'), ...spin3(sc3(AXV[ax], 1.5), AXV[ax], 0.45, 'truth', 360 - th0)],
  hints: ({ th0, ax }) => [
    [ring3(sc3(colsOf(axisRot(ax, th0))[ax === 'z' ? 0 : 1]!, 1.2), 0.2)],
    [t3(add3(TXT_AT, [0, 0, 0.35]), 'same spin direction', 'hint')],
    [t3(add3(TXT_AT, [0, 0, 0.65]), 'one full turn: 360°', 'hint')],
    [t3(add3(TXT_AT, [0, 0, 0.95]), `360° − ${th0}°`, 'hint')],
  ],
  misconceptions: [
    { test: (p, { th0 }) => p === th0 && th0 !== 180, hint: () => [t3([0, 0, -1.3], 'total must be 360°', 'hint')] },
    { test: (p, { th0 }) => p !== 360 - th0 && (p === 180 - th0 || p === 2 * th0), hint: () => [t3([0, 0, -1.3], 'home is 360°', 'hint')] },
  ],
});

// ═════════════ rigid.hat-commutator ═════════════
type HcI = { a: Ax; b: Ax; eps: number };
const hcAB = (i: HcI) => clean(turns([[i.a, i.eps], [i.b, i.eps]]));
const hcBA = (i: HcI) => clean(turns([[i.b, i.eps], [i.a, i.eps]]));
const hcAxisOf = (i: HcI): V3 => { const { w } = logSO3(mul(hcAB(i), transpose(hcBA(i)))); return P3(normalize(w)); };
const hcLine = (i: HcI): V3 => P3(normalize(cross(AXV[i.a], AXV[i.b])));
const hcLeft = rowAt(0, 2), hcRight = rowAt(1, 2);
const hcAxis = defineProbe<HcI, V3>({
  id: 'rigid.hat-commutator/leftover-axis', concept: 'rigid.hat-commutator', pattern: 'place-point', prompt: 'Place a point on the leftover turn’s axis.', difficulty: 3,
  generate: (r) => {
    const a = r.pick<Ax>(['x', 'y', 'z']), b = r.pick<Ax>((['x', 'y', 'z'] as Ax[]).filter((x) => x !== a));
    return { a, b, eps: r.pick([30, -30]) };
  },
  scene: (i) => scene3([
    floor3(6),
    ...refAxes(hcLeft, 1.1), ...frame3(hcAB(i), hcLeft, 'given', undefined, 1.1), t3(under(hcLeft, -0.8), `${i.a} then ${i.b}`, 'given'),
    ...refAxes(hcRight, 1.1), ...frame3(hcBA(i), hcRight, 'given', undefined, 1.1), t3(under(hcRight, -0.8), `${i.b} then ${i.a}`, 'given'),
    t3(under(O3, -1.4), `each turn ${sgnDeg(i.eps)}`, 'accent'), t3(under(O3, -1.75), 'axis through O', 'fixed'), ...compass([0, 0, 1.8], 0.55), pt3(O3, 'fixed', 'O', 0.06),
  ], { distance: 7.5, target: [0, 0, 0.4], yaw: ROW_YAW, pitch: 0.45 }),
  // the start sits ≥ 50° off every coordinate axis, so it is never already on the answer line
  widget: () => ({ k: 'point3', start: [0.7, -0.7, 0.6], snap: 0.05 }),
  // the leftover turn's axis is a × b up to a small tilt (20.8° for these 30° turns, 0 in the limit of small
  // turns): accept the whole a × b line and the exact axis alike
  truth: (i) => sc3(hcLine(i), 1.1),
  judge: (p, i) => {
    const L = norm(p);
    if (L < 0.5) return { ok: false, err: 1 };
    const ang = Math.acos(Math.min(1, Math.abs(dot(p, hcLine(i))) / L)) / DEG;
    return { ok: ang <= 25, err: ang / 25 };
  },
  reveal: (i) => [
    { k: 'axis3', point: O3, dir: hcLine(i), length: 4, role: 'truth', solid: true }, t3(sc3(hcLine(i), 1.9), `${i.a} × ${i.b} line`, 'truth'),
    { k: 'axis3', point: O3, dir: hcAxisOf(i), length: 3.4, role: 'hint', opacity: 0.7 }, t3(sc3(hcAxisOf(i), -1.75), 'exact: tilted a bit', 'hint'),
    t3(under(O3, -1.4), `leftover ≈ ${i.a} × ${i.b}`, 'truth'),
  ],
  hints: (i) => [
    [ring3(add3(hcLeft, sc3(colsOf(hcAB(i))[0]!, 1.1)), 0.2), ring3(add3(hcRight, sc3(colsOf(hcBA(i))[0]!, 1.1)), 0.2)],
    [t3([0, 0, 2.8], 'what differs: a twist', 'hint')],
    [t3([0, 0, 3.1], `⟂ to both ${i.a} and ${i.b}`, 'hint')],
    [{ k: 'plane3', point: O3, normal: AXV[i.a], size: 2, role: 'hint', opacity: 0.1 }, t3(sc3(AXV[i.a], 1.2), `⟂ ${i.a}`, 'hint')],
  ],
  misconceptions: [
    { test: (p, i) => norm(p) > 0.5 && (Math.abs(dot(normalize(p), AXV[i.a])) > 0.9 || Math.abs(dot(normalize(p), AXV[i.b])) > 0.9), hint: () => [t3([0, 0, -1.8], 'a new, third axis', 'hint')] },
  ],
});

// P2: ω₁, ω₂ drawn; place the axis vector of ω̂₁ω̂₂ − ω̂₂ω̂₁.
type HxI = { w1: V3; w2: V3 };
const HX_W: V3[] = [[1.2, 0, 0], [0, 1.2, 0], [1, 1, 0], [0, 0.6, 1], [1, 0, 0.8], [0.8, -0.8, 0]];
const hcCross = defineProbe<HxI, V3>({
  id: 'rigid.hat-commutator/commutator-axis', concept: 'rigid.hat-commutator', pattern: 'place-point', prompt: 'Place the tip of (ω̂₁ω̂₂ − ω̂₂ω̂₁)∨.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      let w1 = r.pick(HX_W), w2 = r.pick(HX_W);
      if (cross(w1, w2)[2]! < -0.1) [w1, w2] = [w2, w1]; // the answer never sits under the floor
      const c = cross(w1, w2);
      if (norm(c) < 0.8 || norm(c) > 2.2 || dist(c, SIDE) < 0.8) continue;
      return { w1, w2 };
    }
  },
  scene: ({ w1, w2 }) => scene3([floor3(5), ...compass(),
    ar3(O3, w1, 'given', 'ω₁', 3.5), ...spin3(sc3(w1, 0.8), normalize(w1), 0.22, 'given'),
    ar3(O3, w2, 'accent', 'ω₂', 3.5), ...spin3(sc3(w2, 0.8), normalize(w2), 0.22, 'accent'),
    t3(TXT_AT, `ω₁ = ${fmtV(w1)}`), t3(add3(TXT_AT, [0, 0, -0.3]), `ω₂ = ${fmtV(w2)}`, 'accent')], VIEW3),
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: ({ w1, w2 }) => P3(cross(w1, w2)),
  tolerance: 0.25,
  reveal: ({ w1, w2 }) => [ar3(O3, P3(cross(w1, w2)), 'truth', 'ω₁ × ω₂', 4)],
  hints: ({ w1, w2 }) => [
    [ring3(w1, 0.2), ring3(w2, 0.2)],
    [t3(add3(TXT_AT, [0, 0, 0.35]), '[ω̂₁, ω̂₂] = (ω₁ × ω₂)^', 'hint')],
    [path3(curl3(w1, w2, 0.6)), t3(sc3(add(w1, w2), 0.55), 'curl ω₁ → ω₂', 'hint')],
    [t3(add3(TXT_AT, [0, 0, -0.65]), `x: ${n(w1[1])}·${n(w2[2])} − ${n(w1[2])}·${n(w2[1])}`, 'hint'),
      t3(add3(TXT_AT, [0, 0, -0.95]), `y: ${n(w1[2])}·${n(w2[0])} − ${n(w1[0])}·${n(w2[2])}`, 'hint'),
      t3(add3(TXT_AT, [0, 0, -1.25]), `z: ${n(w1[0])}·${n(w2[1])} − ${n(w1[1])}·${n(w2[0])}`, 'hint')],
  ],
  misconceptions: [
    { test: (p, { w1, w2 }) => near3(p, cross(w2, w1), 0.3), hint: () => [t3([0, 0, -1.3], 'order: ω₁ first', 'hint')] },
  ],
});

// ═════════════ rigid.twist-bracket ═════════════
type TwK = 'parallel' | 'same' | 'meet' | 'skew';
type TwI = { k: TwK; flip: boolean };
type Tw = { w: V3; q: V3 };
const twPair = (k: TwK, flip: boolean): [Tw, Tw] => {
  const s = flip ? -1 : 1;
  if (k === 'parallel') return [{ w: [0, 0, 1], q: [-0.9 * s, -0.6, 0] }, { w: [0, 0, 1], q: [0.9 * s, 0.6, 0] }];
  if (k === 'same') return [{ w: [0, 0, 1], q: [0.4 * s, 0, 0] }, { w: [0, 0, 2], q: [0.4 * s, 0, 0] }];
  if (k === 'meet') return [{ w: [1, 0, 0], q: [0, 0.3 * s, 1] }, { w: [0, 1, 0], q: [0, 0.3 * s, 1] }];
  return [{ w: [1, 0, 0], q: [0, 0, 0.4] }, { w: [0, 1, 0], q: [0.6 * s, 0, 1.4] }];
};
const twXi = (t: Tw): [V3, V3] => [P3(cross(scale(t.w, -1), t.q)), t.w];
const twBracket = (a: Tw, b: Tw): [V3, V3] => {
  const [v1, w1] = twXi(a), [v2, w2] = twXi(b);
  return [P3(sub(cross(w1, v2), cross(w2, v1))), P3(cross(w1, w2))];
};
const twClass = (a: Tw, b: Tw): number => {
  const [v, w] = twBracket(a, b);
  if (norm(w) < 1e-9) return norm(v) < 1e-9 ? 2 : 1;
  return Math.abs(dot(v, w)) < 1e-9 ? 0 : 3;
};
const TW_OPTS = ['pure turn', 'pure slide', 'zero', 'screw'];
const twAxisEls = (t: Tw, role: Role, name: string): El3[] => [
  { k: 'axis3', point: t.q, dir: P3(normalize(t.w)), length: 3.6, role }, ...spin3(add3(t.q, sc3(normalize(t.w), 1.3)), normalize(t.w), 0.25, role), t3(add3(t.q, sc3(normalize(t.w), 1.7)), name, role),
];
const TB_AT: V3 = [-2.7, -2.4, 1.0];
const tbKind = defineProbe<TwI, number>({
  id: 'rigid.twist-bracket/what-kind', concept: 'rigid.twist-bracket', pattern: 'pick-picture', prompt: 'What kind of twist is [ξ₁, ξ₂]?', difficulty: 3,
  generate: (r) => ({ k: r.pick<TwK>(['parallel', 'same', 'meet', 'skew', 'parallel', 'meet']), flip: r.sign() > 0 }),
  scene: ({ k, flip }) => {
    const [a, b] = twPair(k, flip);
    return scene3([floor3(5), ...compass(), ...twAxisEls(a, 'given', 'ξ₁'), ...twAxisEls(b, 'accent', k === 'same' ? 'ξ₂ (2× rate)' : 'ξ₂'),
      t3(TB_AT, 'pure turns (pitch 0)', 'fixed')], { distance: 6.5, target: [0, 0, 0.6] });
  },
  widget: () => ({ k: 'choice', options: TW_OPTS.map((t) => scene2([-2, -1, 2, 1], { k: 'text', at: [0, 0], text: t, size: 24 })) }),
  truth: ({ k, flip }) => { const [a, b] = twPair(k, flip); return twClass(a, b); },
  reveal: ({ k, flip }) => {
    const [a, b] = twPair(k, flip), [v, w] = twBracket(a, b);
    if (norm(w) > 1e-9) { const q = P3(scale(cross(w, v), 1 / dot(w, w))); return [{ k: 'axis3', point: q, dir: P3(normalize(w)), length: 3.6, role: 'truth' }, t3(add3(q, [0, 0, -0.6]), '[ξ₁, ξ₂] axis', 'truth')]; }
    if (norm(v) > 1e-9) return [ar3([0, 0, 0.1], add3([0, 0, 0.1], sc3(v, 0.8)), 'truth', 'slide', 4)];
    return [t3([0, 0, -0.8], '[ξ₁, ξ₂] = 0', 'truth')];
  },
  hints: ({ k, flip }) => {
    const [a, b] = twPair(k, flip);
    return [
      [ring3(a.q, 0.25), ring3(b.q, 0.25)],
      [t3(add3(TB_AT, [0, 0, 0.35]), 'ω = ω₁ × ω₂', 'hint')],
      [t3(add3(TB_AT, [0, 0, 0.65]), norm(cross(a.w, b.w)) < 1e-9 ? 'axes parallel: ω = 0' : 'axes cross: ω ≠ 0', 'hint')],
      [t3(add3(TB_AT, [0, 0, 0.95]), 'v = ω₁ × v₂ − ω₂ × v₁', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => k === 'parallel' && p === 2, hint: () => [t3([0, 0, -1.4], 'offset: a slide', 'hint')] },
    { test: (p, { k }) => k === 'same' && p !== 2, hint: () => [t3([0, 0, -1.4], 'same axis: commute', 'hint')] },
  ],
});

// P2: two horizontal turn axes meet at c above the floor; place where the bracket axis meets the floor.
type TpI = { c: V3; a1: number; a2: number };
const tpDir = (deg: number): V3 => [Math.cos(deg * DEG), Math.sin(deg * DEG), 0];
const tbPlace = defineProbe<TpI, V3>({
  id: 'rigid.twist-bracket/bracket-axis', concept: 'rigid.twist-bracket', pattern: 'place-point', prompt: 'Place where the bracket’s axis meets the floor.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: TpI = { c: [r.pick([-1, -0.5, 0.5, 1]), r.pick([-1, -0.5, 0.5, 1]), r.pick([1, 1.5])], a1: r.pick([0, 30, 60]), a2: r.pick([90, 120, 150]) };
      if (Math.abs(i.a2 - i.a1) < 60) continue;
      return i;
    }
  },
  scene: ({ c, a1, a2 }) => scene3([floor3(5), ...compass(),
    ...twAxisEls({ w: tpDir(a1), q: c }, 'given', 'ξ₁'), ...twAxisEls({ w: tpDir(a2), q: c }, 'accent', 'ξ₂'),
    pt3(c, 'fixed', 'c', 0.07), t3(TXT_AT, 'both: pure turns', 'fixed'), t3(add3(TXT_AT, [0, 0, -0.3]), 'axes meet at c', 'fixed')], { distance: 7, target: [0, 0, 0.5] }),
  widget: () => ({ k: 'point3', start: SIDE, snap: 0.05 }),
  truth: ({ c }) => [c[0], c[1], 0],
  judge: (p, { c }) => { const e = Math.hypot(p[0] - c[0], p[1] - c[1]); return { ok: e <= 0.25, err: e / 0.25 }; },
  reveal: ({ c }) => [{ k: 'axis3', point: c, dir: [0, 0, 1], length: 4, role: 'truth' }, pt3([c[0], c[1], 0], 'truth', 'on the floor', 0.1)],
  hints: ({ c, a1, a2 }) => [
    [ring3(c, 0.25)],
    [t3(add3(TXT_AT, [0, 0, 0.35]), 'ω = ω₁ × ω₂', 'hint'), ar3(c, add3(c, P3(cross(tpDir(a1), tpDir(a2)))), 'hint', undefined, 2)],
    [t3(add3(TXT_AT, [0, 0, 0.65]), 'it passes through c', 'hint')],
    [seg3(c, [c[0], c[1], 0], 'hint', true)],
  ],
  misconceptions: [
    { test: (p) => Math.hypot(p[0], p[1]) < 0.3, hint: () => [t3([0, 0, -1.3], 'not through O', 'hint')] },
  ],
});

// P3: [ξ₁, ξ₂] is drawn for two parallel spins; draw [ξ₂, ξ₁] (with ξ₂ maybe scaled).
type TsI = { q1: V2; q2: V2; k: number };
const TS_VIEW: View = [-6.5, -4.5, 6.5, 4.5];
const tbSwap = defineProbe<TsI, V2>({
  id: 'rigid.twist-bracket/swap-order', concept: 'rigid.twist-bracket', pattern: 'place-vector', prompt: 'Draw the slide [k ξ₂, ξ₁] from O.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q1: V2 = [r.int(-3, 0), r.int(-2, 2)], q2: V2 = [r.int(0, 3), r.int(-2, 2)], k = r.pick([1, 1, 2]);
      const d = sub2(q2, q1);
      if (norm(d) < 1.5 || norm(sc2(d, k)) > 4 || !inView(sc2(d, -k), TS_VIEW, 0.6)) continue;
      if (dist(sc2(d, -k), q1) < 0.8 || dist(sc2(d, -k), q2) < 0.8) continue;
      return { q1, q2, k };
    }
  },
  scene: ({ q1, q2, k }) => G(TS_VIEW,
    dot2([0, 0], 'fixed', 'O', 5),
    dot2(q1, 'given', 'ξ₁ ⊙', 8), dot2(q2, 'accent', 'ξ₂ ⊙', 8),
    { ...arr([0, 0], sub2(q2, q1), 'fixed', '[ξ₁, ξ₂]', 2.5), opacity: 0.7 },
    txt([-4.6, 3.9], 'top view: spins ⊙', 'fixed', 14), txt([-4.6, 3.3], `k = ${k}`, 'accent', 20)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.6, -0.9], snap: 0.1 }),
  truth: ({ q1, q2, k }) => sc2(sub2(q2, q1), -k),
  tolerance: 0.25,
  reveal: ({ q1, q2, k }) => [truthArrow([0, 0], sc2(sub2(q2, q1), -k), '[k ξ₂, ξ₁]')],
  hints: ({ q1, q2 }) => [
    [ring([0, 0], 0.4)],
    [note([4.4, 3.9], 'swap: sign flips', 15)],
    [note([4.4, 3.3], 'scale ξ₂: bracket scales', 14)],
    [nudge([0, 0], sub2(q1, q2), '−[ξ₁, ξ₂]')],
  ],
  misconceptions: [
    { test: (p, { q1, q2, k }) => near3(p, sc2(sub2(q2, q1), k), 0.35), hint: () => [note([4.4, -3.9], 'order flips sign', 14)] },
    { test: (p, { q1, q2, k }) => k !== 1 && near3(p, sub2(q1, q2), 0.35), hint: () => [note([4.4, -3.9], 'k scales the bracket', 14)] },
  ],
});

// ═════════════ rigid.length-units ═════════════
type LuI = { v: number; w: number; ask: 'v' | 'w' };
const LU_VIEW: View = [-7, -4.5, 7, 4.5];
// P1: the body's twist in m and rad. A ruler under the disc (2 world units per metre) shows lengths; switching to cm
// renames the ruler's numbers (×100) but moves nothing. v is a length per second, so its number grows ×100;
// ω is an angle per second, and an angle is arc ÷ radius with both ×100, so it stays.
const LU_C: V2 = [-3.5, 0.6], LU_S = 2, LU_RM = 0.8, LU_Y = -2.2;
const luRuler = (unit: 'm' | 'cm', y: number, role: Role): El2[] => [0, 0.5, 1, 1.5].map((m) =>
  txt([LU_C[0] + m * LU_S, y], unit === 'm' ? n(m) : n(m * 100), role, 13)).concat([txt([LU_C[0] + 1.5 * LU_S + 0.75, y], unit, role, 14)]);
const luSet = defineProbe<LuI, number>({
  id: 'rigid.length-units/to-centimetres', concept: 'rigid.length-units', pattern: 'set-value', prompt: 'Switch m → cm: set the new entry.', difficulty: 2,
  generate: (r) => ({ v: r.pick([0.2, 0.3, 0.5, 0.8, 1.2, 1.5]), w: r.pick([2, 3, 4]), ask: r.pick<'v' | 'w'>(['v', 'v', 'w']) }),
  scene: ({ v, w, ask }) => scene2(LU_VIEW,
    { k: 'circle', c: LU_C, r: LU_RM * LU_S, role: 'given', fill: true }, dot2(LU_C, 'accent', 'ω', 6), ...turnArrow(LU_C, LU_RM * LU_S + 0.5, 30, 120, 'accent'),
    arr(LU_C, add2(LU_C, [v * LU_S, 0]), 'given', 'v', 3),
    seg([LU_C[0], LU_Y], [LU_C[0] + 1.5 * LU_S, LU_Y], 'fixed', false, 2),
    ...[0, 0.5, 1, 1.5].map((m) => seg([LU_C[0] + m * LU_S, LU_Y - 0.15], [LU_C[0] + m * LU_S, LU_Y + 0.15], 'fixed', false, 2)),
    ...luRuler('m', LU_Y - 0.5, 'fixed'), txt([-3.5, -4.1], '1 m = 100 cm', 'fixed', 14),
    txt([2.8, 2.6], 'ξ = (v, ω)', 'given', 26),
    txt([2.8, 1.4], `v = ${v} m/s`, ask === 'v' ? 'accent' : 'given', 22), txt([2.8, 0.4], `ω = ${w} rad/s`, ask === 'w' ? 'accent' : 'given', 22),
    txt([2.8, -1.2], `new ${ask === 'v' ? 'v' : 'ω'} = ?`, 'accent', 22)),
  widget: () => ({ k: 'value', min: 0, max: 200, step: 1, start: 100, display: 'slider' }),
  truth: ({ v, w, ask }) => (ask === 'v' ? Math.round(v * 100) : w),
  reveal: ({ v, w, ask }) => {
    if (ask === 'v') return [ // the same arrow, read on the same ruler with new numbers
      truthArrow(LU_C, add2(LU_C, [v * LU_S, 0])), ...luRuler('cm', LU_Y - 0.95, 'truth'),
      truthText([2.8, -2.2], `v = ${Math.round(v * 100)} cm/s`, 22), txt([2.8, -2.9], `${v} m/s = ${Math.round(v * 100)} cm/s`, 'truth', 16)];
    // one second of turning: radius and arc both ×100, their ratio (the angle) unchanged
    const a0 = -PI / 2, R = LU_RM * LU_S;
    return [
      seg(LU_C, add2(LU_C, [0, -R]), 'truth', false, 2.5), { k: 'arc', c: LU_C, r: R, a0, a1: a0 + w, role: 'truth', width: 4 },
      truthText([2.8, -2.2], `ω = ${w} rad/s`, 22),
      txt([2.8, -2.8], `r: ${LU_RM} m = ${LU_RM * 100} cm`, 'truth', 15), txt([2.8, -3.35], `arc: ${n(LU_RM * w)} m = ${n(LU_RM * w * 100)} cm`, 'truth', 15),
      txt([2.8, -3.9], `θ = arc ÷ r = ${w}`, 'truth', 15),
    ];
  },
  hints: ({ w, ask }) => {
    const a0 = -PI / 2, R = LU_RM * LU_S;
    return [
      [ring(ask === 'v' ? [2.8, 1.4] : [2.8, 0.4], 0.6)],
      [note([2.8, -2.4], ask === 'v' ? 'v carries metres' : 'radians: no length', 15)],
      ask === 'v' ? [...luRuler('cm', LU_Y - 0.95, 'hint'), note([2.8, -3.0], 'new numbers only', 15)]
        : [seg(LU_C, add2(LU_C, [0, -R]), 'hint', false, 2), { k: 'arc', c: LU_C, r: R, a0, a1: a0 + w, role: 'hint', width: 3 }, note([2.8, -3.0], 'θ = arc ÷ radius', 15)],
      [note([2.8, -3.6], ask === 'v' ? 'multiply by 100' : 'both ×100: θ same', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { w, ask }) => ask === 'w' && p === w * 100, hint: () => [note([2.8, -4.1], 'ω has no metres', 14)] },
    { test: (p, { v, ask }) => ask === 'v' && Math.abs(p - v) < 1, hint: () => [note([2.8, -4.1], 'v has metres', 14)] },
  ],
});

// P2: which quantity stays the same when lengths switch from m to cm?
type LqK = 'omega' | 'force' | 'angle' | 'v' | 'pitch' | 'moment' | 'position';
const LQ: Record<LqK, { t: string; same: boolean }> = {
  omega: { t: 'ω (rad/s)', same: true }, force: { t: 'force f (N)', same: true }, angle: { t: 'angle θ', same: true },
  v: { t: 'v (m/s)', same: false }, pitch: { t: 'pitch h', same: false }, moment: { t: 'moment τ', same: false }, position: { t: 'point q', same: false },
};
type LqI = { opts: LqK[] };
// the two rulers share every tick: the same length, only the numbers change (0 … 6 m is 0 … 600 cm)
const luTicks = (y: number, role: Role, lab: (k: number) => string, dy: number): El2[] => [
  seg([-6, y], [0, y], role, false, 3),
  ...[0, 1, 2, 3, 4, 5, 6].flatMap((k): El2[] => [seg([-6 + k, y - 0.2], [-6 + k, y + 0.2], role, false, 2), txt([-6 + k, y + dy], lab(k), role, 12)]),
];
const luPick = defineProbe<LqI, number>({
  id: 'rigid.length-units/what-stays', concept: 'rigid.length-units', pattern: 'pick-picture', prompt: 'Switch m → cm: which stays the same?', difficulty: 2,
  generate: (r) => ({ opts: r.shuffle<LqK>([r.pick<LqK>(['omega', 'force', 'angle']), ...r.shuffle<LqK>(['v', 'pitch', 'moment', 'position']).slice(0, 3)]) }),
  scene: () => scene2(LU_VIEW,
    ...luTicks(1, 'given', (k) => String(k), 0.5), txt([0.7, 1], 'm', 'given', 16),
    ...luTicks(-1.5, 'accent', (k) => String(k * 100), -0.5), txt([0.8, -1.5], 'cm', 'accent', 16),
    txt([3.5, 1.5], 'same motion', 'given', 22), txt([3.5, 0.5], 'new length unit', 'given', 18), txt([3.5, -0.7], 'what is unchanged?', 'accent', 18)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-2, -1, 2, 1], { k: 'text', at: [0, 0], text: LQ[o].t, size: 24 })) }),
  truth: ({ opts }) => opts.findIndex((o) => LQ[o].same),
  reveal: ({ opts }) => [truthText([3.5, -2.0], `${LQ[opts.find((o) => LQ[o].same)!].t}: same`, 20)],
  hints: () => [
    [ring([-3, -1.5], 0.8)],
    [note([3.5, -2.0], 'holds metres?', 15)],
    [note([3.5, -2.6], 'v, τ, h, q: yes', 15)],
    [note([3.5, -3.2], 'angles and N: no', 15)],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'pitch', hint: () => [note([3.5, -3.8], 'pitch: m per rad', 14)] }],
});

// P3: a wrench on a lever, lengths in metres; set the moment in N·cm. τ itself is not shown: the learner
// builds it from the lever and the force, then rescales only the length part.
type LtI = { r: number; f: number };
const LT_X0 = -5, LT_K = 2.4;
const luTau = defineProbe<LtI, number>({
  id: 'rigid.length-units/moment-in-cm', concept: 'rigid.length-units', pattern: 'set-value', prompt: 'Set the moment τ in N·cm.', difficulty: 2,
  generate: (r) => { for (;;) { const i = { r: r.pick([0.5, 1, 1.5, 2]), f: r.pick([1, 2, 3]) }; if (i.r * i.f <= 4 && i.r * i.f * 100 !== 100) return i; } },
  scene: ({ r, f }) => {
    const L = r * LT_K, x0 = LT_X0;
    return scene2(LU_VIEW,
      { k: 'polyline', pts: [[x0 - 0.3, -0.5], [x0 + 0.3, -0.5], [x0, 0]], role: 'fixed', fill: true, closed: true, width: 2 },
      dot2([x0, 0], 'fixed', 'pivot', 6), seg([x0, 0], [x0 + L, 0], 'given', false, 6),
      arr([x0 + L, 0], [x0 + L, 0.9 * f], 'accent', `f = ${f} N`, 3.5),
      seg([x0, -1.0], [x0 + L, -1.0], 'fixed', false, 1.5), txt([x0 + L / 2, -1.5], `${r} m`, 'fixed', 16),
      txt([3.6, 2.0], 'force ⟂ lever', 'given', 18), txt([3.6, 0.8], 'τ in N·cm?', 'accent', 22));
  },
  widget: () => ({ k: 'value', min: 0, max: 400, step: 10, start: 0, display: 'slider' }),
  truth: ({ r, f }) => Math.round(r * f * 100),
  // the lever renamed in cm (same length), the force unchanged, τ = lever × force
  reveal: ({ r, f }) => [
    seg([LT_X0, -1.0], [LT_X0 + r * LT_K, -1.0], 'truth', false, 2.5), txt([LT_X0 + (r * LT_K) / 2, -2.0], `${r * 100} cm`, 'truth', 16),
    truthText([3.6, -0.6], `τ = ${r * 100} × ${f} = ${Math.round(r * f * 100)}`, 20), txt([3.6, -1.3], 'N·cm, force same', 'truth', 15),
  ],
  hints: ({ r, f }) => [
    [ring([LT_X0 + (r * LT_K) / 2, -1.25], 0.6), ring([LT_X0 + r * LT_K, 0.45 * f], 0.6)],
    [note([3.6, -1.6], 'τ = lever × force', 15)],
    [note([3.6, -2.2], `τ = ${n(r * f)} N·m`, 15)],
    [note([3.6, -2.8], `${r} m = ${r * 100} cm`, 15)],
  ],
  misconceptions: [
    { test: (p, { r, f }) => p === Math.round(r * f), hint: () => [note([3.6, -3.4], 'that is in N·m', 14)] },
    { test: (p, { r, f }) => r !== 1 && p === f * 100, hint: () => [note([3.6, -3.4], 'include the lever', 14)] },
    { test: (p, { r, f }) => f !== 1 && p === Math.round(r * 100), hint: () => [note([3.6, -3.4], 'include the force', 14)] },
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
  ocThird, ocUndo, okPick,
  dpSet, dfFlip, dpPick,
  soPick, soFix, soN,
  sgOne, sgUndo, sgMirror,
  csTop, csWhich, csDoor,
  rcPlace, rcBack, rc3,
  rvFree, rvPairs, rv3,
  cpFrame, coOrder, cqPoint,
  hmB, hmEntry, hmFrom,
  cxPlace, cmChoice, clLen,
  rhAxis, rhPick, rhPoint,
  rdDist, rgPick, rqPlace,
  vvVel, vzZero, vv2,
  epPoint, efFrame, ebBack,
  hcAxis, hcCross,
  tbKind, tbPlace, tbSwap,
  luSet, luPick, luTau,
];
void [ring3, nudge3, note3, shuffled, scramble, cross, mulV, transpose, det, hat, expSO3, logSO3, rotOf, transOf, wrap, angleDiff, frame3, triad, curl3, spin3, zone3, axes3, VIEW3, floor3, path3, seg3, pt3, mx, cellBox, r2, clean, turns, colsOf, I3, pose3, AXV, add3, sc3, sub2, scene3];
export type { El3, Scene3, Rng };
