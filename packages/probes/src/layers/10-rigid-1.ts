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
  transpose, identity, det, hat, expSO3, logSO3, rotOf, transOf, wrap, angleDiff, type Mat,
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

export const probes = [
  rbDot, rbPick, rbKeep,
  rmHalf, rmMovies, rmSketch,
  pvSame, pvPick, pvDiff,
  ivMove, ivTwo, ivShift,
];
void [ring3, nudge3, note3, shuffled, scramble, cross, mulV, transpose, det, hat, expSO3, logSO3, rotOf, transOf, wrap, angleDiff, frame3, triad, curl3, spin3, zone3, axes3, VIEW3, floor3, path3, seg3, pt3, mx, cellBox, r2, clean, turns, colsOf, I3, pose3, AXV, add3, sc3, sub2, scene3];
export type { El3, Scene3, Rng };
