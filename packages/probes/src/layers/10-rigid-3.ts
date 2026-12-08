// Rigid body motion, part 3: poses, SE(3), homogeneous transforms, twists, exponentials, logs and screws.
// Every probe is a picture of frames moving, points carried or axes turning; truths come from @crucible/math.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, shuffled, scramble, n, PI, DEG, v3,
  type El2, type El3, type V2, type V3, type Pose2, type Scene2, type Scene3, type Rng, type ProbeDef,
} from '../kit.ts';
import {
  rotX, rotY, rotZ, homog, mul, mulV, transpose, cross, dot, add, sub, scale, norm, hat, inv, identity, addM, subM,
  expTwist, revoluteTwist, screwTwist, logSE3, invSE3, applySE3, rotOf, transOf, rotationAngle, det, type Mat, type Twist,
} from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ───────────── shared helpers ─────────────
type Ax = 'x' | 'y' | 'z';
const AXES: readonly Ax[] = ['x', 'y', 'z'];
const AX: Record<Ax, V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const axisRot = (ax: Ax, a: number) => (ax === 'x' ? rotX(a) : ax === 'y' ? rotY(a) : rotZ(a));
const I3 = identity(3);
const I4: Mat = homog(I3, [0, 0, 0]);
const fv = (v: readonly number[]) => `(${v.map((x) => n(Math.abs(x) < 1e-9 ? 0 : x)).join(', ')})`;
const deg = (d: number) => `${d < 0 ? '−' : ''}${Math.abs(d)}°`;
const sdeg = (d: number) => `${d > 0 ? '+' : d < 0 ? '−' : ''}${Math.abs(d)}°`;
const clean = (x: number) => (Math.abs(x - Math.round(x)) < 1e-9 ? Math.round(x) : Number(x.toFixed(4)));
const cl3 = (v: readonly number[]): V3 => [clean(v[0]!), clean(v[1]!), clean(v[2]!)];
const sc3 = (v: readonly number[], s: number): V3 => [v[0]! * s, v[1]! * s, v[2]! * s];
const ad3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const up = (p: readonly number[], dz: number): V3 => [p[0]!, p[1]!, p[2]! + dz];
/** Rotation part of P is within `tol` of R. */
const nearR = (Pm: Mat, R: Mat, tol = 12 * DEG) => rotationAngle(mul(transpose(rotOf(Pm)), R)) < tol;
const near3 = (a: readonly number[], b: readonly number[], tol = 0.25) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!) < tol;
const near2 = (a: readonly number[], b: readonly number[], tol = 0.25) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!) < tol;
const poseNear = (p: Pose2, q: Pose2, tp = 0.25, ta = 12 * DEG) => Math.hypot(p.x - q.x, p.y - q.y) < tp && Math.abs(Math.atan2(Math.sin(p.t - q.t), Math.cos(p.t - q.t))) < ta;
/** An arc of points (3D) turning v about unit axis w by angle a, around centre c. */
const arc3 = (c: V3, w: V3, v: V3, a: number, k = 16): V3[] =>
  Array.from({ length: k + 1 }, (_, i) => ad3(c, mulV(rotAbout(w, (a * i) / k), v)));
const rotAbout = (w: readonly number[], a: number) => {
  const W = hat(w), W2 = mul(W, W);
  return addM(addM(I3, W.map((r) => r.map((x) => x * Math.sin(a)))), W2.map((r) => r.map((x) => x * (1 - Math.cos(a)))));
};
type View3 = { distance: number; target: V3; yaw: number; pitch: number };
const cam = (distance: number, target: V3, yaw = -0.9, pitch = 0.45): View3 => ({ distance, target, yaw, pitch });
/** A world point that lands at screen position (sx, sy) ∈ [−1, 1]² (x right, y up) for this camera: keeps 3D labels inside the view. */
function hud(v: View3, sx: number, sy: number): V3 {
  const f = [-Math.cos(v.pitch) * Math.cos(v.yaw), -Math.cos(v.pitch) * Math.sin(v.yaw), -Math.sin(v.pitch)];
  const rr = cross(f, [0, 0, 1]), rn = norm(rr), r = [rr[0] / rn, rr[1] / rn, rr[2] / rn], u = cross(r, f);
  const h = Math.tan(20 * DEG) * v.distance;
  return [0, 1, 2].map((i) => v.target[i]! + r[i]! * sx * h * 2.0 + u[i]! * sy * h * 0.9) as unknown as V3;
}
/** A 3D headline / note pinned to a screen position. */
const hudT = (v: View3, sx: number, sy: number, text: string, role: El3['role'] = 'given'): El3 => ({ k: 'text3', at: hud(v, sx, sy), text, role });
/** Small amber dots (2D) that stay small at any zoom. */
const hdots = (pts: readonly V2[], role: El2['role'] = 'hint'): El2[] => pts.map((at) => ({ k: 'point', at, role, size: 5 }));
const f3 = (g: Mat, role: El3['role'], label?: string, len = 0.8, dash?: boolean): El3 => ({ k: 'frame3', g, role, len, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const t3 = (at: V3, text: string, role: El3['role'] = 'given'): El3 => ({ k: 'text3', at, text, role });

// planar poses (t = angle, ccw)
const PZ = (t: number, x: number, y: number): Pose2 => ({ t, x, y });
const rv = (t: number, v: V2): V2 => [Math.cos(t) * v[0] - Math.sin(t) * v[1], Math.sin(t) * v[0] + Math.cos(t) * v[1]];
const act = (a: Pose2, p: V2): V2 => { const r = rv(a.t, p); return [a.x + r[0], a.y + r[1]]; };
const comp = (a: Pose2, b: Pose2): Pose2 => { const p = act(a, [b.x, b.y]); return { t: a.t + b.t, x: p[0], y: p[1] }; };
const invP = (a: Pose2): Pose2 => { const p = rv(-a.t, [-a.x, -a.y]); return { t: -a.t, x: p[0], y: p[1] }; };
/** Turn a pose about the point c by angle a (a world motion). */
const turnAbout = (c: V2, a: number, g: Pose2): Pose2 => { const d = rv(a, [g.x - c[0], g.y - c[1]]); return { t: g.t + a, x: c[0] + d[0], y: c[1] + d[1] }; };
const c2 = (p: V2): V2 => [clean(p[0]), clean(p[1])];
const cp = (g: Pose2): Pose2 => ({ t: g.t, x: clean(g.x), y: clean(g.y) });
const fr = (pose: Pose2, role: El2['role'], label?: string, len = 1, dash?: boolean): El2 => ({ k: 'frame', pose, role, len, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const txt = (at: V2, text: string, size = 16, role: El2['role'] = 'given'): El2 => ({ k: 'text', at, text, size, role });
const grid = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]) => scene2(view, { k: 'grid', step: 1, role: 'fixed' }, ...els);
const arc2 = (c: V2, r: number, a0: number, a1: number, role: El2['role'] = 'hint', label?: string): El2 => ({ k: 'arc', c, r, a0, a1, role, ...(label ? { label } : {}) });
/** Arrowed arc: a curved arrow about c from angle a0 to a1. */
const turnArrow = (c: V2, r: number, a0: number, a1: number, role: El2['role'] = 'hint', label?: string): El2[] => {
  const e = a0 + (a1 - a0) * 0.92, tip: V2 = [c[0] + r * Math.cos(a1), c[1] + r * Math.sin(a1)], pre: V2 = [c[0] + r * Math.cos(e), c[1] + r * Math.sin(e)];
  return [{ k: 'arc', c, r, a0, a1: e, role }, { k: 'arrow', from: pre, to: tip, role, width: 2.5 }, ...(label ? [{ k: 'text', at: [c[0] + (r + 0.45) * Math.cos((a0 + a1) / 2), c[1] + (r + 0.45) * Math.sin((a0 + a1) / 2)], text: label, role, size: 15 } as El2] : [])];
};
/** A matrix whose numbers print with true minus signs. */
const mx = (at: V2, rows: readonly (readonly (number | string)[])[], role: El2['role'] = 'given', cell?: number): El2 =>
  ({ k: 'matrix', at, rows: rows.map((r) => r.map((x) => (typeof x === 'number' ? n(clean(x)) : x))), role, ...(cell ? { cell } : {}) });
/** A small card scene with centred text. */
const textCard = (s: string, size = 26, extra: El2[] = []): Scene2 => scene2([-2, -1.5, 2, 1.5], { k: 'text', at: [0, 0], text: s, size, role: 'given' }, ...extra);
/** A rotation axis seen end-on (out of the page): a pin with a turn arrow. */
const pin = (c: V2, w: number, role: El2['role'] = 'given', label?: string): El2[] => [
  { k: 'circle', c, r: 0.16, role, fill: true }, { k: 'point', at: c, role, size: 3 },
  ...turnArrow(c, 0.45, w > 0 ? -0.6 : 0.6 + PI, w > 0 ? 1.9 : PI - 1.9, role),
  ...(label ? [{ k: 'text', at: [c[0] - 0.55, c[1] - 0.45], text: label, role, size: 14 } as El2] : []),
];
/** Pick k values by rejection so that `ok` holds (deterministic in the seed). */
function until<T>(r: Rng, make: (r: Rng) => T, ok: (t: T) => boolean): T {
  for (let i = 0; i < 200; i++) { const t = make(r); if (ok(t)) return t; }
  return make(r);
}
/** Sketch truth helper: sample f over [a, b]. */
const samples = (f: (x: number) => number, a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => f(a + ((b - a) * i) / (k - 1)));
const rmsTo = (ys: readonly number[], f: (x: number) => number, a: number, b: number) =>
  Math.sqrt(ys.reduce((s, y, i) => s + (y - f(a + ((b - a) * i) / (ys.length - 1))) ** 2, 0) / ys.length);
/** Plot axes for sketches: horizontal from x0 to x1 at y = 0, vertical from y0 to y1 at x = 0. */
const axes2 = (x0: number, x1: number, y0: number, y1: number, xl: string, yl: string): El2[] => [
  { k: 'arrow', from: [x0, 0], to: [x1, 0], role: 'fixed', width: 1.5 },
  { k: 'arrow', from: [0, y0], to: [0, y1], role: 'fixed', width: 1.5 },
  { k: 'text', at: [x1 - 0.1, -0.35], text: xl, size: 15, role: 'fixed' },
  { k: 'text', at: [-0.4, y1 - 0.1], text: yl, size: 15, role: 'fixed' },
];
/** Tick marks with labels along the horizontal axis. */
const ticks = (xs: readonly [number, string][], y = 0): El2[] => xs.flatMap(([x, s]) => [
  { k: 'segment', a: [x, y - 0.08], b: [x, y + 0.08], role: 'fixed', width: 1.5 } as El2,
  { k: 'text', at: [x, y - 0.35], text: s, size: 13, role: 'fixed' } as El2]);
void [mark, truthArrow, scramble, cross, dot, add, sub, scale, norm, inv, subM, invSE3, applySE3, transOf, screwTwist, revoluteTwist, logSE3, expTwist];

// ═════════════ rigid.cayley ═════════════
const CAY_DEG = [60, 90, 120, -60, -90, -120] as const;
const others = (ax: Ax) => AXES.filter((a) => a !== ax) as [Ax, Ax];
const tanTable = (v: View3, sx: number, sy: number): El3[] => [hudT(v, sx, sy, 'tan 30° ≈ 0.58', 'hint'), hudT(v, sx, sy - 0.12, 'tan 45° = 1', 'hint'), hudT(v, sx, sy - 0.24, 'tan 60° ≈ 1.73', 'hint')];
const cayA = (ax: Ax, d: number) => sc3(AX[ax], Math.sign(d) * Math.tan((Math.abs(d) * DEG) / 2));
const VC = cam(4.6, [0, 0, 0.35]);

P.push(defineProbe<{ ax: Ax; d: number }, Mat>({
  id: 'rigid.cayley/turn-frame', concept: 'rigid.cayley', pattern: 'place-frame', prompt: 'Turn the frame by the Cayley rotation.', difficulty: 3,
  generate: (r) => ({ ax: r.pick(AXES), d: r.pick(CAY_DEG) }),
  scene: ({ ax, d }) => scene3([
    { k: 'floor', size: 3, step: 0.5 },
    f3(I4, 'fixed', 'A', 1.1),
    { k: 'axis3', point: [0, 0, 0], dir: AX[ax], length: 4.2, role: 'fixed' },
    { k: 'arrow3', from: [0, 0, 0], to: cayA(ax, d), role: 'accent', width: 6, label: 'a' },
    hudT(VC, -0.9, 0.9, 'R = (I − â)⁻¹(I + â)'),
    hudT(VC, -0.9, 0.78, `a = ${fv(cl3(cayA(ax, d)))}`, 'accent'),
  ], VC),
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ ax, d }) => homog(axisRot(ax, d * DEG), [0, 0, 0]),
  reveal: ({ ax, d }) => [f3(homog(axisRot(ax, d * DEG), [0, 0, 0]), 'truth', `${deg(d)} turn`, 1.2)],
  hints: ({ ax, d }) => {
    const a = cayA(ax, d), o = AX[others(ax)[0]];
    return [
      [ring3(a, 0.16), note3(up(a, 0.3), 'turn axis')],
      [nudge3(sc3(o, 1.15), v3(mulV(axisRot(ax, Math.sign(d) * 35 * DEG), sc3(o, 1.15))), 'right-hand turn')],
      tanTable(VC, 0.5, 0.9),
      [hudT(VC, -0.9, 0.6, `θ/2 = ${Math.abs(d) / 2}°`, 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { ax, d }) => nearR(p, axisRot(ax, (d / 2) * DEG)), hint: () => [hudT(VC, -0.9, 0.48, 'θ is twice that', 'hint')] },
    { test: (p, { ax, d }) => nearR(p, axisRot(ax, -d * DEG)), hint: () => [hudT(VC, -0.9, 0.48, 'right-hand rule about a', 'hint')] },
  ],
}));

P.push(defineProbe<{ M: number }, number[]>({
  id: 'rigid.cayley/angle-curve', concept: 'rigid.cayley', pattern: 'sketch-curve', prompt: 'Sketch the turn θ as ‖a‖ grows.', difficulty: 3,
  generate: (r) => ({ M: r.pick([3, 4, 6, 8, 10]) }),
  scene: ({ M }) => {
    const st = M > 5 ? 2 : 1;
    return scene2([-1.3, -0.9, M + 0.9, 4.1],
      ...axes2(0, M + 0.6, 0, 3.9, '‖a‖', 'θ'),
      ...ticks(Array.from({ length: Math.floor(M / st) }, (_, k) => [(k + 1) * st, String((k + 1) * st)] as [number, string])),
      { k: 'segment', a: [0, PI], b: [M + 0.4, PI], role: 'fixed', dash: true, width: 1.5 },
      { k: 'text', at: [-0.5, PI], text: 'π', size: 16, role: 'fixed' },
      { k: 'segment', a: [0, PI / 2], b: [M + 0.4, PI / 2], role: 'fixed', dash: true, width: 1 },
      { k: 'text', at: [-0.55, PI / 2], text: 'π/2', size: 14, role: 'fixed' },
      { k: 'text', at: [M * 0.55, 3.75], text: '‖a‖ = tan(θ/2)', size: 20, role: 'given' });
  },
  widget: ({ M }) => ({ k: 'sketch', from: 0, to: M, samples: 31, yMin: 0, yMax: 3.6 }),
  truth: ({ M }) => samples((x) => 2 * Math.atan(x), 0, M, 31),
  reveal: ({ M }) => [{ k: 'curve', f: (x) => 2 * Math.atan(x), from: 0, to: M, role: 'truth', width: 3 }],
  hints: ({ M }) => [
    [ring([0, 0], 0.3), note([M * 0.12 + 0.6, 0.4], 'no turn at 0', 14)],
    [{ k: 'point', at: [1, PI / 2], role: 'hint', size: 6 }, note([1 + M * 0.08, PI / 2 + 0.3], 'tan 45° = 1', 14)],
    [{ k: 'segment', a: [0, PI], b: [M, PI], role: 'hint', width: 2.5 }, note([M * 0.7, PI + 0.3], 'never reaches π', 14)],
    hdots(([[0.27, PI / 6], [0.58, PI / 3], [1.73, (2 * PI) / 3], [3.73, (5 * PI) / 6], [7.6, (11 * PI) / 12]] as V2[]).filter((p) => p[0] <= M)),
  ],
  misconceptions: [
    { test: (p, { M }) => rmsTo(p, (x) => Math.min(x, 3.6), 0, M) < 0.45, hint: ({ M }) => [note([M * 0.7, 2.4], 'it levels off', 15)] },
  ],
}));

// Rotation axes for draw-vector: the coordinate axes plus two diagonals; each with two unit vectors ⊥ to it.
const CR2 = Math.SQRT1_2;
const CAY_AX: { w: V3; p1: V3; p2: V3 }[] = [
  { w: [1, 0, 0], p1: [0, 1, 0], p2: [0, 0, 1] }, { w: [0, 1, 0], p1: [1, 0, 0], p2: [0, 0, 1] }, { w: [0, 0, 1], p1: [1, 0, 0], p2: [0, 1, 0] },
  { w: [CR2, CR2, 0], p1: [0, 0, 1], p2: [CR2, -CR2, 0] }, { w: [CR2, 0, CR2], p1: [0, 1, 0], p2: [CR2, 0, -CR2] },
];
const cayW = (k: number, d: number) => sc3(CAY_AX[k]!.w, Math.sign(d) * Math.tan((Math.abs(d) * DEG) / 2));
P.push(defineProbe<{ k: number; d: number }, V3>({
  id: 'rigid.cayley/draw-vector', concept: 'rigid.cayley', pattern: 'place-point', prompt: 'Where is the tip of a?', difficulty: 3,
  generate: (r) => ({ k: r.int(0, CAY_AX.length - 1), d: r.pick(CAY_DEG) }),
  scene: ({ k, d }) => {
    const w = CAY_AX[k]!.w, o = sc3(CAY_AX[k]!.p1, 1.1), R = rotAbout(w, d * DEG);
    return scene3([
      { k: 'floor', size: 3, step: 0.5 },
      f3(I4, 'fixed', undefined, 1.1, true),
      f3(homog(R, [0, 0, 0]), 'given', undefined, 1.1),
      { k: 'axis3', point: [0, 0, 0], dir: w, length: 4.4, role: 'accent' },
      { k: 'path3', pts: arc3([0, 0, 0], w, o, d * DEG), role: 'accent' },
      t3(v3(mulV(rotAbout(w, (d * DEG) / 2), sc3(o, 1.25))), `θ = ${deg(d)}`, 'accent'),
      hudT(VC, -0.9, 0.9, 'R = (I − â)⁻¹(I + â)'),
      hudT(VC, -0.9, 0.78, 'dashed: before'),
    ], VC);
  },
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ k, d }) => cayW(k, d),
  reveal: ({ k, d }) => { const a = cayW(k, d); return [{ k: 'arrow3', from: [0, 0, 0], to: a, role: 'truth', width: 4, label: `a = ${fv(a.map((x) => Number(x.toFixed(2))))}` }]; },
  hints: ({ k, d }) => [
    [ring3([0, 0, 0], 0.22), note3(ad3(sc3(CAY_AX[k]!.w, 2.3), sc3(CAY_AX[k]!.p2, 0.35)), 'a lies here')],
    [nudge3([0, 0, 0], sc3(CAY_AX[k]!.w, Math.sign(d) * 0.8), 'right-hand side')],
    tanTable(VC, 0.5, 0.9),
    [hudT(VC, -0.9, 0.6, `‖a‖ = tan ${Math.abs(d) / 2}°`, 'hint')],
  ],
  misconceptions: [
    { test: (p, { k, d }) => near3(p, sc3(cayW(k, d), -1), 0.2), hint: () => [hudT(VC, -0.9, 0.48, 'right-hand rule', 'hint')] },
    { test: (p, { k, d }) => near3(p, sc3(CAY_AX[k]!.w, d * DEG), 0.2), hint: () => [hudT(VC, -0.9, 0.48, 'length tan(θ/2), not θ', 'hint')] },
    { test: (p, { k, d }) => Math.abs(d) !== 90 && near3(p, sc3(CAY_AX[k]!.w, Math.sign(d)), 0.2), hint: () => [hudT(VC, -0.9, 0.48, 'not unit: tan(θ/2)', 'hint')] },
  ],
}));

// The planar picture behind Cayley: (I + â) turns x̂ by φ = atan‖a‖ (and stretches it); (I − â)⁻¹ turns by φ again and undoes the stretch.
const CK = 1.5;   // drawn radius of the unit circle
P.push(defineProbe<{ d: number }, number>({
  id: 'rigid.cayley/two-halves', concept: 'rigid.cayley', pattern: 'set-angle', prompt: 'Where does R send x̂?', difficulty: 3,
  generate: (r) => ({ d: r.pick([45, 60, 90, 120, -45, -60, -90, -120]) }),
  scene: ({ d }) => {
    const t = Math.tan((d * DEG) / 2);
    return scene2([-3.6, -3, 3.6, 3],
      { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 },
      { k: 'circle', c: [0, 0], r: CK, role: 'fixed', dash: true },
      { k: 'arrow', from: [0, 0], to: [CK, 0], role: 'given', width: 3, label: 'x̂' },
      { k: 'arrow', from: [0, 0], to: [CK, CK * t], role: 'accent', width: 3, label: '(I + â) x̂' },
      { k: 'segment', a: [CK, 0], b: [CK, CK * t], role: 'accent', dash: true },
      txt([-2.0, 2.6], `a = (0, 0, ${n(t)})`, 17),
      txt([-2.0, 2.1], 'R = (I − â)⁻¹(I + â)', 15));
  },
  widget: () => ({ k: 'angle', center: [0, 0], start: PI, radius: CK }),
  truth: ({ d }) => 2 * Math.atan(Math.tan((d * DEG) / 2)),
  reveal: ({ d }) => {
    const th = d * DEG;
    return [truthArrow([0, 0], [CK * Math.cos(th), CK * Math.sin(th)], 'R x̂'), arc2([0, 0], 0.7, Math.min(0, th / 2), Math.max(0, th / 2), 'truth', 'φ'),
      arc2([0, 0], 0.95, Math.min(th / 2, th), Math.max(th / 2, th), 'truth', 'φ'),
      truthText([1.9, d > 0 ? -2.4 : 2.5], `θ = 2φ = ${deg(d)}`, 18)];
  },
  hints: ({ d }) => {
    const ph = (d * DEG) / 2, t = Math.tan(ph);
    return [
      [arc2([0, 0], 0.8, Math.min(0, ph), Math.max(0, ph), 'hint', 'φ'), note([2.4, d > 0 ? -0.6 : 0.6], `tan φ = ${n(t)}`, 15)],
      [note([-2.0, d > 0 ? -1.4 : 1.0], '(I − â)⁻¹: φ again', 15)],
      [{ k: 'circle', c: [0, 0], r: CK, role: 'hint' }, note([-2.0, d > 0 ? -1.9 : 0.5], 'length back to 1', 14), note([CK + 0.2, CK * t + (t > 0 ? 0.35 : -0.35)], `‖·‖ = ${n(Math.hypot(1, t))}`, 13)],
      turnArrow([0, 0], 1.1, ph, ph + ph * 0.85, 'hint', 'φ'),
    ];
  },
  misconceptions: [
    { test: (a, { d }) => Math.abs(Math.atan2(Math.sin(a - (d * DEG) / 2), Math.cos(a - (d * DEG) / 2))) < 8 * DEG, hint: () => [note([2.2, 2.6], 'turn φ twice', 15)] },
    { test: (a, { d }) => Math.abs(Math.atan2(Math.sin(a + d * DEG), Math.cos(a + d * DEG))) < 8 * DEG, hint: () => [note([2.2, 2.6], 'sign of t', 15)] },
  ],
}));

// ═════════════ rigid.pose ═════════════
const TURNS: readonly { ax: Ax; d: number }[] = [{ ax: 'z', d: 90 }, { ax: 'z', d: -90 }, { ax: 'z', d: 180 }, { ax: 'x', d: 90 }, { ax: 'y', d: 90 }, { ax: 'x', d: -90 }];
const turnName = (t: { ax: Ax; d: number }) => `R${t.ax}(${deg(t.d)})`;
const turnR = (t: { ax: Ax; d: number }) => axisRot(t.ax, t.d * DEG);
const VP = cam(6, [0.5, 0.5, 0.5]);

P.push(defineProbe<{ p: V3; t: { ax: Ax; d: number } }, Mat>({
  id: 'rigid.pose/place-b', concept: 'rigid.pose', pattern: 'place-frame', prompt: 'Place frame B from p_ab and R_ab.', difficulty: 2,
  generate: (r) => ({ p: until(r, (r) => [r.int(-1, 2), r.int(-1, 2), r.pick([0, 0.5, 1])] as V3, (p) => Math.hypot(...p) >= 1.4), t: r.pick(TURNS) }),
  scene: ({ p, t }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    f3(I4, 'fixed', 'A', 1),
    hudT(VP, -0.9, 0.9, `p_ab = ${fv(p)}`),
    hudT(VP, -0.9, 0.78, `R_ab = ${turnName(t)}`),
  ], VP),
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ p, t }) => homog(turnR(t), p),
  reveal: ({ p, t }) => [f3(homog(turnR(t), p), 'truth', 'B'), { k: 'arrow3', from: [0, 0, 0], to: p, role: 'truth', width: 2 }],
  hints: ({ p, t }) => {
    const leg1: V3 = [p[0], 0, 0], leg2: V3 = [p[0], p[1], 0];
    return [
      [ring3([0, 0, 0], 0.22), note3([0, 0, -0.3], 'measure from A')],
      [nudge3([0, 0, 0], p[0] !== 0 ? leg1 : [0, p[1], 0], p[0] !== 0 ? 'x first' : 'y first')],
      [{ k: 'segment3', a: [0, 0, 0], b: leg1, role: 'hint' }, { k: 'segment3', a: leg1, b: leg2, role: 'hint' }, { k: 'segment3', a: leg2, b: p, role: 'hint' }],
      [ring3(p, 0.2), note3(up(p, 0.4), `then ${turnName(t)}`)],
    ];
  },
  misconceptions: [
    { test: (g, { p }) => near3(transOf(g), p) && nearR(g, I3), hint: ({ t }) => [hudT(VP, 0.4, 0.9, `turn by ${turnName(t)}`, 'hint')] },
    { test: (g, { t }) => nearR(g, turnR(t)) && near3(transOf(g), [0, 0, 0], 0.3), hint: () => [hudT(VP, 0.4, 0.9, 'also slide p_ab', 'hint')] },
  ],
}));

const R2 = (t: number) => [[Math.cos(t), -Math.sin(t)], [Math.sin(t), Math.cos(t)]].map((r) => r.map((x) => Number(x.toFixed(2)) + 0));
const sameM = (A: readonly (readonly number[])[], B: readonly (readonly number[])[]) => A.every((r, i) => r.every((x, j) => Math.abs(x - B[i]![j]!) < 1e-6));
function v2r(p: readonly number[]): V2 { return [clean(p[0]!), clean(p[1]!)]; }
P.push(defineProbe<{ th: number; b: V2; opts: number[][][]; answer: number; trans: number }, number>({
  id: 'rigid.pose/read-r', concept: 'rigid.pose', pattern: 'pick-picture', prompt: 'Which matrix is R_ab?', difficulty: 2,
  generate: (r) => {
    const th = r.pick([90, -90, 45, 135, -45, -135]);
    const b = until(r, (r) => [r.int(-2, 2), r.int(-1, 1)] as V2, (b) => Math.hypot(...b) >= 1.9);
    const cands = [th, -th, th + 90, th - 90, th + 180, 0].map((d) => R2(d * DEG));
    const uniq: number[][][] = [];
    for (const c of cands) if (!uniq.some((u) => sameM(u, c))) uniq.push(c);
    const { options, answer } = shuffled(r, uniq[0]!, uniq.slice(1, 4));
    return { th, b, opts: options, answer, trans: options.findIndex((o) => sameM(o, R2(-th * DEG))) };
  },
  scene: ({ th, b }) => grid([-3.8, -2.6, 3.8, 2.6],
    fr(PZ(0, 0, 0), 'fixed', 'A', 1.2), fr(PZ(th * DEG, b[0], b[1]), 'given', 'B', 1.2),
    txt([2.7, 2.2], 'R_ab = ?', 22)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-2, -1.5, 2, 1.5], mx([-0.95, 0.7], o, 'given', 40))) }),
  truth: ({ answer }) => answer,
  reveal: ({ th }) => [
    truthArrow([0, 0], v2r(rv(th * DEG, [1.3, 0])), 'x_b'), truthArrow([0, 0], v2r(rv(th * DEG, [0, 1.3])), 'y_b'),
    { k: 'matrix', at: [-3.6, 2.4], rows: R2(th * DEG).map((r) => r.map((x) => n(x))), role: 'truth', cell: 30 },
  ],
  hints: ({ th, b }) => {
    const xb = rv(th * DEG, [1.2, 0]);
    return [
      [ring([b[0] + xb[0], b[1] + xb[1]], 0.3)],
      [note([-2.2, 2.2], 'columns = B’s axes', 15)],
      [nudge([0, 0], v2r(rv(th * DEG, [1.3, 0])), 'x_b')],
      [note([-2.2, -2.2], `x_b = ${fv(R2(th * DEG).map((r) => r[0]!))}`, 15)],
    ];
  },
  misconceptions: [{ test: (p, { trans }) => p === trans, hint: () => [note([-2.2, -1.7], 'columns, not rows', 15)] }],
}));

const VS = cam(6, [0, 0.4, 0.6]);
const legs = (p0: V3, dv: V3, role: El3['role']): El3[] => [0, 1, 2].filter((i) => dv[i] !== 0).map((i): El3 => {
  const a = ad3(p0, dv.map((x, j) => (j < i ? x : 0))), b = ad3(p0, dv.map((x, j) => (j <= i ? x : 0)));
  return { k: 'segment3', a, b, role, width: 3, label: `Δ${AXES[i]}` };
});
P.push(defineProbe<{ p0: V3; t: number; dv: V3 }, number[]>({
  id: 'rigid.pose/slide-numbers', concept: 'rigid.pose', pattern: 'pick-picture', prompt: 'B only slides. Pick what changes.', difficulty: 1,
  generate: (r) => {
    const set = r.pick([[0], [1], [2], [0, 1], [0, 2], [1, 2]]);
    const dv = [0, 1, 2].map((i) => (set.includes(i) ? r.sign() * (i === 2 ? 1 : 1.5) : 0)) as unknown as V3;
    return { p0: [r.int(-1, 0), r.int(0, 1), r.pick([0.8, 1])], t: r.pick([0, 90, -90, 45]), dv };
  },
  scene: ({ p0, t, dv }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    f3(I4, 'fixed', 'A', 0.8),
    f3(homog(rotZ(t * DEG), p0), 'fixed', 'before', 0.8, true),
    f3(homog(rotZ(t * DEG), ad3(p0, dv)), 'given', 'B after', 0.8),
    { k: 'arrow3', from: p0, to: ad3(p0, dv), role: 'accent', width: 3 },
  ], VS),
  widget: () => ({ k: 'pick', options: ['p_x', 'p_y', 'p_z', 'R_ab'].map((s) => textCard(s, 34)) }),
  truth: ({ dv }) => [0, 1, 2].filter((i) => dv[i] !== 0),
  reveal: ({ p0, dv }) => legs(p0, dv, 'truth'),
  hints: ({ p0, dv }) => [
    [ring3(ad3(p0, dv), 0.25), note3(up(ad3(p0, dv), 0.45), 'what moved?')],
    [hudT(VS, 0.35, 0.9, 'axes stay parallel', 'hint')],
    [hudT(VS, 0.35, 0.78, 'R_ab unchanged', 'hint')],
    legs(p0, dv, 'hint'),
  ],
  misconceptions: [{ test: (p) => p.includes(3), hint: () => [hudT(VS, 0.35, 0.66, 'axes never turned', 'hint')] }],
}));

// ═════════════ rigid.se3 ═════════════
const VB = cam(5, [0.4, 0.4, 0.9]);
P.push(defineProbe<{ half: V3; yaw: number; tilt: number; p: V3 }, number>({
  id: 'rigid.se3/count-free', concept: 'rigid.se3', pattern: 'count', prompt: 'How many numbers pin down this body?', difficulty: 1,
  generate: (r) => ({ half: r.pick([[0.5, 0.3, 0.2], [0.4, 0.4, 0.15], [0.6, 0.2, 0.3]] as V3[]), yaw: r.pick([20, 35, -30, 60]), tilt: r.pick([0, 20, -25]), p: [r.pick([0.5, 1]), r.pick([0.5, 1]), 1.2] }),
  scene: ({ half, yaw, tilt, p }) => {
    const g = homog(mul(rotZ(yaw * DEG), rotX(tilt * DEG)), p);
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      f3(I4, 'fixed', 'S', 0.8),
      { k: 'box3', g, half, role: 'given', opacity: 0.3 },
      f3(g, 'given', 'body', 0.7),
      hudT(VB, -0.9, 0.9, 'free in space'),
    ], VB);
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: () => 6,
  reveal: ({ p }) => [hudT(VB, -0.9, 0.78, '3 slides + 3 turns', 'truth'), ...AXES.map((a): El3 => ({ k: 'arrow3', from: p, to: ad3(p, sc3(AX[a], 0.9)), role: 'truth', width: 2 }))],
  hints: ({ p }) => [
    [ring3(p, 0.3), hudT(VB, 0.35, 0.9, 'where + which way', 'hint')],
    AXES.map((a) => nudge3(p, ad3(p, sc3(AX[a], 1)), `slide ${a}`)),
    [hudT(VB, 0.35, 0.78, '3 slides + ? turns', 'hint')],
    AXES.map((a): El3 => ({ k: 'path3', pts: arc3(p, AX[a], sc3(AX[others(a)[0]], 0.75), 1.6 * PI, 20), role: 'hint' })),
  ],
  misconceptions: [
    { test: (k) => k === 3, hint: () => [hudT(VB, 0.35, 0.66, 'turning counts too', 'hint')] },
    { test: (k) => k === 9 || k === 12, hint: () => [hudT(VB, 0.35, 0.66, 'R has only 3 freedoms', 'hint')] },
  ],
}));

type FKind = 'ok' | 'mirror' | 'stretch' | 'skew' | 'shrink';
const frameOf = (kind: FKind, R: Mat): Mat => {
  const c = [0, 1, 2].map((j) => R.map((row) => row[j]!));
  let cols = c;
  if (kind === 'mirror') cols = [c[0]!, c[1]!, scale(c[2]!, -1)];
  if (kind === 'stretch') cols = [scale(c[0]!, 1.7), c[1]!, c[2]!];
  if (kind === 'skew') cols = [c[0]!, scale(add(c[0]!, c[1]!), Math.SQRT1_2), c[2]!];
  if (kind === 'shrink') cols = c.map((v) => scale(v, 0.5));
  return homog([0, 1, 2].map((i) => cols.map((v) => v[i]!)), [0, 0, 0]);
};
const axisLabels = (g: Mat, len: number, role: El3['role'] = 'given'): El3[] => AXES.map((a, j) => t3([g[0]![j]! * len * 1.12 + g[0]![3]!, g[1]![j]! * len * 1.12 + g[1]![3]!, g[2]![j]! * len * 1.12 + g[2]![3]!], a, role));
const VF = cam(4.2, [0.2, 0.2, 0.4]);
P.push(defineProbe<{ kinds: FKind[]; Rs: { a: number; b: number }[] }, number[]>({
  id: 'rigid.se3/pick-poses', concept: 'rigid.se3', pattern: 'pick-picture', prompt: 'Pick every frame a body could have.', difficulty: 3,
  generate: (r) => {
    const k = r.pick([1, 2, 2, 3]);
    const bad = r.shuffle(['mirror', 'stretch', 'skew', 'shrink'] as FKind[]).slice(0, 4 - k);
    const kinds = r.shuffle([...Array.from({ length: k }, () => 'ok' as FKind), ...bad]);
    return { kinds, Rs: kinds.map(() => ({ a: r.pick([0, 30, 60, -45, 90]), b: r.pick([0, 30, -30, 45]) })) };
  },
  scene: () => scene3([{ k: 'floor', size: 3, step: 0.5 }, f3(I4, 'given', 'S', 1.1), ...axisLabels(I4, 1.1), hudT(VF, -0.9, 0.9, 'a body frame S')], VF),
  widget: ({ kinds, Rs }) => ({ k: 'pick', options: kinds.map((kd, i) => {
    const g = frameOf(kd, mul(rotZ(Rs[i]!.a * DEG), rotX(Rs[i]!.b * DEG)));
    return scene3([f3(g, 'given', undefined, 1), ...axisLabels(g, 1)], cam(2.9, [0.15, 0.15, 0.25]));
  }) }),
  truth: ({ kinds }) => kinds.map((k, i) => (k === 'ok' ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [hudT(VF, -0.9, 0.78, kinds.map((k, i) => (k === 'ok' ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), 'truth')],
  hints: ({ kinds }) => [
    [ring3([0, 0, 0], 0.3), hudT(VF, 0.3, 0.9, 'compare with S', 'hint')],
    [hudT(VF, 0.3, 0.78, 'unit, square, right-handed', 'hint')],
    [hudT(VF, 0.3, 0.66, `${kinds.filter((k) => k === 'ok').length} cards fit`, 'hint')],
    [{ k: 'path3', pts: arc3([0, 0, 0], [0, 0, 1], [0.6, 0, 0], PI / 2, 10), role: 'hint' }, nudge3([0.05, 0.6, 0], [0, 0.6, 0.6], 'x × y = z')],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'mirror'), hint: () => [hudT(VF, 0.3, 0.54, 'a mirror: z flipped', 'hint')] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'stretch' || kinds[i] === 'shrink'), hint: () => [hudT(VF, 0.3, 0.42, 'unit axes only', 'hint')] },
  ],
}));

const CARD: V2[] = [[-0.6, -0.4], [0.6, -0.4], [0.6, 0.4], [-0.6, 0.4]];
const dofCard = (set: string): Scene2 => {
  const els: El2[] = [{ k: 'body', pose: PZ(0, 0, 0), shape: CARD, role: 'fixed' }];
  if (set.includes('x')) els.push({ k: 'arrow', from: [0.7, 0], to: [1.6, 0], role: 'given', width: 3, label: 'x' });
  if (set.includes('y')) els.push({ k: 'arrow', from: [0, 0.5], to: [0, 1.25], role: 'given', width: 3, label: 'y' });
  if (set.includes('t')) els.push(...turnArrow([0, 0], 0.95, -2.6, -0.9, 'given', 'θ'));
  if (set.includes('z')) els.push({ k: 'circle', c: [-1.3, 0.9], r: 0.22, role: 'given' }, { k: 'point', at: [-1.3, 0.9], role: 'given', size: 4 }, { k: 'text', at: [-1.3, 0.35], text: 'lift', size: 14, role: 'given' });
  return scene2([-2, -1.6, 2, 1.8], ...els);
};
const DOF = ['xy', 'xyt', 'xt', 'xytz'] as const;
P.push(defineProbe<{ g0: Pose2; g1: Pose2; order: number[] }, number>({
  id: 'rigid.se3/card-on-table', concept: 'rigid.se3', pattern: 'pick-picture', prompt: 'Which freedoms does the card have?', difficulty: 2,
  generate: (r) => ({ g0: PZ(r.pick([0, 20, -20]) * DEG, -1.6, r.pick([-0.5, 0.5])), g1: PZ(r.pick([60, -50, 110]) * DEG, 1.6, r.pick([-0.6, 0.6])), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ g0, g1 }) => scene2([-4, -2.6, 4, 2.6],
    { k: 'polyline', pts: [[-3.5, -2.2], [3.5, -2.2], [3.5, 2.2], [-3.5, 2.2]], closed: true, fill: true, role: 'fixed' },
    { k: 'body', pose: g0, shape: CARD, role: 'fixed', opacity: 0.6 },
    { k: 'body', pose: g1, shape: CARD, role: 'given' },
    { k: 'arrow', from: [g0.x + 0.7, g0.y], to: [g1.x - 0.8, g1.y], role: 'accent', dash: true },
    txt([0, 1.8], 'card on table', 18)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => dofCard(DOF[k]!)) }),
  truth: ({ order }) => order.indexOf(1),
  reveal: ({ g1 }) => [{ k: 'arrow', from: [g1.x, g1.y], to: [g1.x + 1.1, g1.y], role: 'truth', label: 'x' }, { k: 'arrow', from: [g1.x, g1.y], to: [g1.x, g1.y + 1.1], role: 'truth', label: 'y' }, ...turnArrow([g1.x, g1.y], 0.9, -2.4, -0.8, 'truth', 'θ'), truthText([0, -1.8], 'x, y, θ: 3 numbers', 18)],
  hints: ({ g0, g1 }) => [
    [ring([g1.x, g1.y], 0.9)],
    [nudge([g0.x, g0.y], [g0.x + 1.2, g0.y], 'slide'), nudge([g0.x, g0.y], [g0.x, g0.y + 1.2], 'slide')],
    turnArrow([g1.x, g1.y], 1.1, 0.4, 2.2, 'hint', 'turn'),
    [note([0, -1.8], 'never lifts off', 16)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, -1.3], 'stays on table', 16)] },
    { test: (p, { order }) => order[p] === 0, hint: () => [note([0, -1.3], 'it turns too', 16)] },
  ],
}));

// ═════════════ rigid.transform-point ═════════════
const VT = cam(5.4, [0.4, 0.4, 0.7]);
const QT: readonly V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 0], [1, 0, 1]];
P.push(defineProbe<{ p: V3; t: { ax: Ax; d: number }; q: V3 }, V3>({
  id: 'rigid.transform-point/tool-dot', concept: 'rigid.transform-point', pattern: 'place-point', prompt: 'Where is the dot in S coordinates?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ p: [r.int(-1, 1), r.int(-1, 1), r.pick([0.5, 1])] as V3, t: r.pick(TURNS), q: r.pick(QT) }),
    ({ p, t, q }) => { const s = ad3(p, mulV(turnR(t), q)); return Math.hypot(...s) > 0.6 && s[2] > -0.1 && !near3(s, ad3(p, q), 0.3); }),
  scene: ({ p, t, q }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    f3(I4, 'fixed', 'S', 0.8),
    f3(homog(turnR(t), p), 'given', 'T', 0.8),
    hudT(VT, -0.9, 0.78, `q_t = ${fv(q)}`, 'accent'),
    { k: 'box3', g: homog(turnR(t), p), half: [0.12, 0.12, 0.12], role: 'given', opacity: 0.25 },
    hudT(VT, -0.9, 0.9, 'dot in T coords:'),
  ], VT),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ p, t, q }) => cl3(ad3(p, mulV(turnR(t), q))),
  reveal: ({ p, t, q }) => [{ k: 'point3', at: cl3(ad3(p, mulV(turnR(t), q))), role: 'truth', size: 0.1, label: 'dot' }, { k: 'arrow3', from: p, to: cl3(ad3(p, mulV(turnR(t), q))), role: 'truth', width: 2 }],
  hints: ({ p, t, q }) => {
    const R = turnR(t), i = q.findIndex((x) => x !== 0), e = v3(mulV(R, AX[AXES[i]!]));
    let at: V3 = p; const segs: El3[] = [];
    AXES.forEach((a, j) => { if (q[j]) { const b = ad3(at, sc3(v3(mulV(R, AX[a])), q[j]!)); segs.push({ k: 'segment3', a: at, b, role: 'hint', width: 3 }); at = b; } });
    return [
      [ring3(p, 0.22), note3(up(p, -0.35), 'start at T')],
      [nudge3(p, ad3(p, sc3(e, 0.8)), `along T’s ${AXES[i]}`)],
      segs,
      [hudT(VT, 0.35, 0.9, `R q = ${fv(cl3(mulV(R, q)))}`, 'hint')],
    ];
  },
  misconceptions: [
    { test: (s, { p, q }) => near3(s, ad3(p, q), 0.2), hint: () => [hudT(VT, 0.35, 0.78, 'use T’s axes, not S’s', 'hint')] },
    { test: (s, { t, q }) => near3(s, mulV(turnR(t), q), 0.2), hint: () => [hudT(VT, 0.35, 0.78, 'start from T’s origin', 'hint')] },
  ],
}));

const LA: V2 = [-6, -3], RB: V2 = [4, 0];
const inA = (q: V2): V2 => [LA[0] + q[0], LA[1] + q[1]];
P.push(defineProbe<{ th: number; p: V2; qb: V2 }, V2>({
  id: 'rigid.transform-point/into-b', concept: 'rigid.transform-point', pattern: 'place-point', prompt: 'Place q in B’s own coordinates.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ th: r.pick([90, -90, 180]), p: [r.int(1, 4), r.int(1, 4)] as V2, qb: [r.int(-2, 2), r.int(-2, 2)] as V2 }),
    ({ th, p, qb }) => { const qa = act(PZ(th * DEG, p[0], p[1]), qb); return Math.hypot(...qb) >= 1 && qa[0] >= 0 && qa[0] <= 5 && qa[1] >= 0 && qa[1] <= 6 && (qb[0] !== 0 && qb[1] !== 0 || Math.hypot(...qb) >= 2); }),
  scene: ({ th, p, qb }) => {
    const qa = c2(act(PZ(th * DEG, p[0], p[1]), qb));
    return grid([-7, -3.6, 7, 3.6],
      { k: 'segment', a: [0, -3.6], b: [0, 3.6], role: 'given', width: 2 },
      txt([-3.5, 3.25], 'in A', 18), txt([3.5, 3.25], 'B’s view', 18),
      fr(PZ(0, ...LA), 'fixed', 'A'), fr(PZ(th * DEG, ...inA(p)), 'given', 'B'),
      { k: 'point', at: inA(qa), role: 'accent', size: 7, label: 'q' },
      fr(PZ(0, ...RB), 'given', 'B'));
  },
  widget: () => ({ k: 'point', start: [RB[0], RB[1]], snap: 0.5 }),
  truth: ({ qb }) => [RB[0] + qb[0], RB[1] + qb[1]],
  reveal: ({ qb }) => [truthPoint([RB[0] + qb[0], RB[1] + qb[1]], `q_b = ${fv(qb)}`)],
  hints: ({ th, p, qb }) => {
    const B = PZ(th * DEG, ...inA(p)), q = inA(c2(act(PZ(th * DEG, p[0], p[1]), qb)));
    const xe = rv(B.t, [1, 0]), ye = rv(B.t, [0, 1]), o: V2 = [B.x, B.y];
    const mid = act(B, [qb[0], 0]);
    return [
      [ring(q, 0.35), ring(o, 0.35)],
      [nudge(o, q, 'from B')],
      [{ k: 'segment', a: [o[0] - 3 * xe[0], o[1] - 3 * xe[1]], b: [o[0] + 3 * xe[0], o[1] + 3 * xe[1]], role: 'hint', dash: true }, { k: 'segment', a: [o[0] - 3 * ye[0], o[1] - 3 * ye[1]], b: [o[0] + 3 * ye[0], o[1] + 3 * ye[1]], role: 'hint', dash: true }],
      [{ k: 'segment', a: o, b: mid, role: 'hint', width: 4 }, note([mid[0] + 0.2, mid[1] - 0.45], `${n(qb[0])} along x_b`, 14)],
    ];
  },
  misconceptions: [
    { test: (s, { p, th, qb }) => { const qa = act(PZ(th * DEG, p[0], p[1]), qb); return near2(s, [RB[0] + qa[0] - p[0], RB[1] + qa[1] - p[1]], 0.3); }, hint: () => [note([3.5, -3.1], 'measure along B’s axes', 15)] },
    { test: (s, { th, qb }) => th !== 180 && near2(s, [RB[0] + rv(2 * th * DEG, qb)[0], RB[1] + rv(2 * th * DEG, qb)[1]], 0.3), hint: () => [note([3.5, -3.1], 'undo turn: Rᵀ', 15)] },
  ],
}));

const TP_TILES = ['q_b', 'turn: R_ab q_b', 'shift: + p_ab', 'q_a'];
P.push(defineProbe<{ th: number; p: V2; qb: V2; shown: number[] }, number[]>({
  id: 'rigid.transform-point/order-steps', concept: 'rigid.transform-point', pattern: 'order-steps', prompt: 'Order the steps from q_b to q_a.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ th: r.pick([90, -90, 180]), p: [r.int(-2, 2), r.int(-1, 1)] as V2, qb: r.pick([[1, 0], [0, 1], [1, 1], [2, 1], [1, 2]] as V2[]), shown: scramble(r, 4) }),
    ({ th, p, qb }) => { const q = act(PZ(th * DEG, p[0], p[1]), qb); return Math.hypot(...p) >= 1.5 && Math.abs(q[0]) <= 3.5 && Math.abs(q[1]) <= 2.5; }),
  scene: ({ th, p, qb }) => grid([-4.5, -3, 4.5, 3],
    fr(PZ(0, 0, 0), 'fixed', 'A'), fr(PZ(th * DEG, p[0], p[1]), 'given', 'B'),
    { k: 'point', at: c2(act(PZ(th * DEG, p[0], p[1]), qb)), role: 'accent', size: 7, label: 'q' },
    txt([-3.2, 2.6], `q_b = ${fv(qb)}`, 18)),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => TP_TILES[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  reveal: ({ th, p, qb }) => { const rq = c2(rv(th * DEG, qb)); return [truthArrow([0, 0], rq, 'R_ab q_b'), truthArrow(rq, [rq[0] + p[0], rq[1] + p[1]], '+ p_ab')]; },
  hints: ({ th, p, qb }) => {
    const rq = c2(rv(th * DEG, qb)), q = c2(act(PZ(th * DEG, p[0], p[1]), qb));
    return [
      [ring(q, 0.35), ring([p[0], p[1]], 0.35)],
      [note([2.6, 2.6], 'start from q_b', 15)],
      [nudge([0, 0], rq, 'R_ab q_b')],
      [nudge(rq, [rq[0] + p[0], rq[1] + p[1]], '+ p_ab')],
    ];
  },
  misconceptions: [{ test: (o, { shown }) => o.map((j) => shown[j]).join() === '0,2,1,3', hint: ({ th, p, qb }) => { const w = c2(rv(th * DEG, [qb[0] + p[0], qb[1] + p[1]])); return [mark(w, 'shift first ✗'), note([2.6, -2.6], 'turn before shift', 15)]; } }],
}));

// ═════════════ rigid.transform-vector ═════════════
P.push(defineProbe<{ th: number; p: V2; v: V2 }, V2>({
  id: 'rigid.transform-vector/carry-arrow', concept: 'rigid.transform-vector', pattern: 'place-vector', prompt: 'Draw g∗v, where the arrow goes.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ th: r.pick([90, -90, 180]), p: [r.int(-3, 3), r.int(-2, 2)] as V2, v: r.pick([[1, 0], [2, 0], [0, 1], [1, 1], [2, 1], [-1, 2]] as V2[]) }),
    ({ p }) => Math.hypot(...p) >= 2),
  scene: ({ th, p, v }) => grid([-4.5, -3, 4.5, 3],
    fr(PZ(0, 0, 0), 'fixed', 'A'), fr(PZ(th * DEG, p[0], p[1]), 'given', 'g'),
    { k: 'arrow', from: [0, 0], to: v, role: 'given', width: 3, label: 'v' },
    txt([-3.2, 2.6], `g: turn ${deg(th)}`, 16), txt([-3.2, 2.15], `shift ${fv(p)}`, 16)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ th, v }) => c2(rv(th * DEG, v)),
  reveal: ({ th, v }) => [truthArrow([0, 0], c2(rv(th * DEG, v)), 'g∗v')],
  hints: ({ th, p, v }) => [
    [ring(v, 0.3), ring([p[0], p[1]], 0.35)],
    [note([2.8, 2.6], 'arrows only turn', 15)],
    [{ k: 'circle', c: [0, 0], r: Math.hypot(...v), role: 'hint' }, note([2.8, 2.15], 'same length', 15)],
    turnArrow([0, 0], Math.hypot(...v), Math.atan2(v[1], v[0]), Math.atan2(v[1], v[0]) + th * DEG * 0.6, 'hint', deg(th)),
  ],
  misconceptions: [
    { test: (s, { th, p, v }) => near2(s, [rv(th * DEG, v)[0] + p[0], rv(th * DEG, v)[1] + p[1]], 0.3), hint: () => [note([2.8, -2.6], 'arrows never shift', 15)] },
    { test: (s, { v }) => near2(s, v, 0.3), hint: ({ th }) => [note([2.8, -2.6], `still turn ${deg(th)}`, 15)] },
  ],
}));

const shiftCard = (q: V2, v: V2, p: V2, movePt: boolean, moveV: boolean): Scene2 => {
  const nq: V2 = movePt ? [q[0] + p[0], q[1] + p[1]] : q, nv: V2 = moveV ? [v[0] + p[0], v[1] + p[1]] : v;
  return scene2([-3.2, -1.9, 3.2, 2.3], { k: 'grid', step: 1, role: 'fixed' },
    { k: 'point', at: q, role: 'fixed', size: 5 }, { k: 'arrow', from: [0, 0], to: v, role: 'fixed', width: 2, dash: true },
    { k: 'point', at: nq, role: 'given', size: 7, label: 'q' }, { k: 'arrow', from: [0, 0], to: nv, role: 'given', width: 3, label: 'v' });
};
P.push(defineProbe<{ q: V2; v: V2; p: V2; order: number[] }, number>({
  id: 'rigid.transform-vector/pure-shift', concept: 'rigid.transform-vector', pattern: 'pick-picture', prompt: 'A pure shift acts. Which picture follows?', difficulty: 1,
  generate: (r) => ({ q: [r.int(-2, -1), 0] as V2, v: r.pick([[1, 1], [-1, 1], [1, -1], [2, 1]] as V2[]), p: r.pick([[2, 1], [1, 1], [2, 0], [1, -1]] as V2[]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ q, v, p }) => grid([-4.5, -2.6, 4.5, 2.6],
    { k: 'point', at: [0, 0], role: 'fixed', size: 4 },
    { k: 'point', at: q, role: 'given', size: 7, label: 'point q' },
    { k: 'arrow', from: [0, 0], to: v, role: 'given', width: 3, label: 'vector v' },
    { k: 'arrow', from: [-4, 1.2], to: [-4 + p[0], 1.2 + p[1]], role: 'accent', width: 3, label: 'shift' },
    txt([2.8, 2.2], 'dashed: before', 15)),
  widget: ({ q, v, p, order }) => ({ k: 'choice', options: order.map((k) => shiftCard(q, v, p, k === 0 || k === 2, k === 1 || k === 2)) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ q, v, p }) => [truthPoint([q[0] + p[0], q[1] + p[1]], 'q moves'), truthArrow([0, 0], v, 'v stays')],
  hints: ({ q, v, p }) => [
    [ring(q, 0.35), ring(v, 0.35)],
    [note([2.8, 1.7], 'v = b − a', 16)],
    [{ k: 'point', at: [p[0], p[1]], role: 'hint', size: 6 }, { k: 'arrow', from: p, to: [v[0] + p[0], v[1] + p[1]], role: 'hint', width: 2.5, label: 'b − a again' }],
    [note([2.8, 1.25], 'the shift cancels', 16)],
  ],
  misconceptions: [
    { test: (k, { order }) => order[k] === 2, hint: () => [note([2.8, -2.2], 'b − a: shift cancels', 15)] },
    { test: (k, { order }) => order[k] === 1 || order[k] === 3, hint: () => [note([2.8, -2.2], 'points do move', 15)] },
  ],
}));

const VV = cam(5, [0.5, 0.3, 0.6]);
const VVS: readonly V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 0]];
P.push(defineProbe<{ t: { ax: Ax; d: number }; p: V3; v: V3 }, V3>({
  id: 'rigid.transform-vector/rotate-3d', concept: 'rigid.transform-vector', pattern: 'place-point', prompt: 'Where does the tip of g∗v land?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ t: r.pick(TURNS), p: [r.int(-1, 1), r.pick([1, 2]), r.pick([0.5, 1])] as V3, v: r.pick(VVS) }),
    ({ t, v }) => !near3(mulV(turnR(t), v), v, 0.3)),
  scene: ({ t, p, v }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    f3(I4, 'fixed', 'S', 0.7),
    f3(homog(turnR(t), p), 'given', 'g', 0.7),
    { k: 'arrow3', from: [0, 0, 0], to: v, role: 'accent', width: 4, label: 'v' },
    hudT(VV, -0.9, 0.9, `g: p = ${fv(p)}`),
    hudT(VV, -0.9, 0.78, `R = ${turnName(t)}`),
  ], VV),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ t, v }) => cl3(mulV(turnR(t), v)),
  reveal: ({ t, v }) => [{ k: 'arrow3', from: [0, 0, 0], to: cl3(mulV(turnR(t), v)), role: 'truth', width: 4, label: 'g∗v' }],
  hints: ({ t, v }) => [
    [ring3(v, 0.2), hudT(VV, 0.35, 0.9, 'a vector, not a point', 'hint')],
    [hudT(VV, 0.35, 0.78, 'only R acts', 'hint')],
    [f3(homog(turnR(t), [0, 0, 0]), 'hint', 'R at origin', 0.7)],
    [{ k: 'path3', pts: arc3([0, 0, 0], AX[t.ax], v, t.d * DEG), role: 'hint' }],
  ],
  misconceptions: [
    { test: (s, { t, p, v }) => near3(s, ad3(p, mulV(turnR(t), v)), 0.25), hint: () => [hudT(VV, 0.35, 0.66, 'vectors never shift', 'hint')] },
    { test: (s, { v }) => near3(s, v, 0.2), hint: ({ t }) => [hudT(VV, 0.35, 0.66, `still turn: ${turnName(t)}`, 'hint')] },
  ],
}));

// ═════════════ rigid.homogeneous-coordinates ═════════════
type HOp = { e: string; a: 'p' | 'q' | 'v' | 'w'; b: 'p' | 'q' | 'v' | 'w'; s: 1 | -1 };
const HOPS: readonly HOp[] = [
  { e: 'p − q', a: 'p', b: 'q', s: -1 }, { e: 'p + v', a: 'p', b: 'v', s: 1 }, { e: 'v + w', a: 'v', b: 'w', s: 1 },
  { e: 'w − v', a: 'w', b: 'v', s: -1 }, { e: 'q − v', a: 'q', b: 'v', s: -1 }, { e: 'p + q', a: 'p', b: 'q', s: 1 },
];
const last = (k: string) => (k === 'p' || k === 'q' ? 1 : 0);
const hVal = (op: HOp) => last(op.a) + op.s * last(op.b);
type HPic = { p: V2; q: V2; v: V2; w: V2 };
const hPic = (r: Rng): HPic => ({ p: [r.int(-4, -3), r.int(0, 1)], q: [r.int(-2, -1), r.int(-2, -1)], v: r.pick([[1, 1], [1, 0], [0, 1]] as V2[]), w: r.pick([[1, -1], [2, 0], [-1, 1]] as V2[]) });
const O_H: V2 = [-3.5, -2];
const hEls = (h: HPic): El2[] => [
  { k: 'point', at: O_H, role: 'fixed', size: 4, label: 'O' },
  { k: 'point', at: h.p, role: 'given', size: 7, label: 'p' }, { k: 'point', at: h.q, role: 'given', size: 7, label: 'q' },
  { k: 'arrow', from: O_H, to: [O_H[0] + h.v[0], O_H[1] + h.v[1]], role: 'given', width: 3, label: 'v' },
  { k: 'arrow', from: [-2.6, 1.4], to: [-2.6 + h.w[0], 1.4 + h.w[1]], role: 'given', width: 3, label: 'w' },
];
const col4 = (h: HPic, k: 'p' | 'q' | 'v' | 'w'): (number | string)[][] => { const P2 = k === 'v' || k === 'w' ? h[k] : [h[k][0] - O_H[0], h[k][1] - O_H[1]]; return [[P2[0]], [P2[1]], [0], [last(k)]]; };
P.push(defineProbe<{ op: HOp; h: HPic }, number>({
  id: 'rigid.homogeneous-coordinates/fourth-entry', concept: 'rigid.homogeneous-coordinates', pattern: 'set-value', prompt: 'What is the fourth entry?', difficulty: 1,
  generate: (r) => ({ op: r.pick(HOPS), h: hPic(r) }),
  scene: ({ op, h }) => scene2([-4.8, -2.8, 4.8, 2.8],
    ...hEls(h),
    txt([2.4, 2.35], op.e, 30),
    mx([0.6, 1.6], col4(h, op.a), 'given', 30), txt([1.5, 1.05], op.s > 0 ? '+' : '−', 26),
    mx([1.9, 1.6], col4(h, op.b), 'given', 30), txt([2.8, 1.05], '=', 26),
    mx([3.2, 1.6], [['·'], ['·'], ['·'], ['?']], 'accent', 30),
    txt([0.82, 0.2], op.a, 18), txt([2.12, 0.2], op.b, 18)),
  widget: () => ({ k: 'value', min: -1, max: 2, step: 1, display: 'slider', start: -1 }),
  truth: ({ op }) => hVal(op),
  reveal: ({ op }) => [truthText([3.6, -2.4], `${last(op.a)} ${op.s > 0 ? '+' : '−'} ${last(op.b)} = ${hVal(op)}`, 22)],
  hints: ({ op }) => [
    [note([2.2, -0.8], 'last entries matter', 15)],
    [note([2.2, -1.3], 'point: 1 · vector: 0', 15)],
    [note([0.82, -0.2], op.a === 'p' || op.a === 'q' ? 'point' : 'vector', 14), note([2.12, -0.2], op.b === 'p' || op.b === 'q' ? 'point' : 'vector', 14)],
    [note([2.2, -1.9], `${last(op.a)} ${op.s > 0 ? '+' : '−'} ${last(op.b)}`, 20)],
  ],
  misconceptions: [
    { test: (x, { op }) => op.e === 'p − q' && x === 1, hint: () => [note([-2.5, 2.5], 'point − point = arrow', 15)] },
    { test: (x, { op }) => op.e === 'p + q' && x === 1, hint: () => [note([-2.5, 2.4], '1 + 1 is not 1', 15)] },
  ],
}));

const kindCard = (k: 0 | 1 | 2): Scene2 => scene2([-2, -1.5, 2, 1.5],
  k === 0 ? { k: 'point', at: [0, 0.35], role: 'given', size: 9 } : k === 1 ? { k: 'arrow', from: [-0.8, 0.1], to: [0.8, 0.6], role: 'given', width: 4 } : { k: 'text', at: [0, 0.35], text: '✗', size: 40, role: 'accent' },
  { k: 'text', at: [0, -0.8], text: ['point', 'vector', 'meaningless'][k]!, size: 22, role: 'given' });
P.push(defineProbe<{ op: HOp; h: HPic }, number>({
  id: 'rigid.homogeneous-coordinates/what-is-it', concept: 'rigid.homogeneous-coordinates', pattern: 'pick-picture', prompt: 'What kind of thing is the result?', difficulty: 1,
  generate: (r) => ({ op: r.pick(HOPS), h: hPic(r) }),
  scene: ({ op, h }) => scene2([-4.8, -2.8, 4.8, 2.8], ...hEls(h), txt([2.4, 1.2], `${op.e} = ?`, 34)),
  widget: () => ({ k: 'choice', options: [kindCard(0), kindCard(1), kindCard(2)] }),
  truth: ({ op }) => [1, 0, 2][hVal(op)]!,
  reveal: ({ op }) => [truthText([2.4, -0.4], ['vector', 'point', 'meaningless'][hVal(op)]!, 26)],
  hints: ({ op }) => [
    [box([2.4, 1.2], 2.6, 0.9)],
    [note([2.4, 0.2], 'add last entries', 15)],
    [note([2.4, -0.4], `${op.a}: ${last(op.a)} · ${op.b}: ${last(op.b)}`, 17)],
    [note([2.4, -1.0], `${last(op.a)} ${op.s > 0 ? '+' : '−'} ${last(op.b)} = ?`, 17), note([2.4, -1.6], '1 point · 0 vector', 15)],
  ],
  misconceptions: [{ test: (k, { op }) => op.e === 'p + q' && k === 0, hint: () => [note([2.4, -2.2], 'two 1s make 2', 15)] }],
}));

type HItem = { kind: 'O' | 'P' | 'arrow'; c: V3; tail: V3 };
const VH = cam(4.4, [0.5, 0.5, 0.3]);
const colCard = (c: readonly number[]): Scene2 => scene2([-2, -1.5, 2, 1.5], mx([-0.4, 1.15], c.map((x) => [x]), 'given', 32));
P.push(defineProbe<{ it: HItem; opts: number[][]; answer: number; flip: number }, number>({
  id: 'rigid.homogeneous-coordinates/four-vector', concept: 'rigid.homogeneous-coordinates', pattern: 'pick-picture', prompt: 'Which 4-vector describes the marked thing?', difficulty: 1,
  generate: (r) => {
    const kind = r.pick(['O', 'P', 'P', 'arrow', 'arrow'] as const);
    const c: V3 = kind === 'O' ? [0, 0, 0] : r.pick([[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 0], [1, 0, 1]] as V3[]);
    const tail: V3 = kind === 'arrow' ? r.pick([[0, 1, 0], [1, 0, 0], [0, 0, 1], [1, 1, 0]] as V3[]).filter(() => true) as unknown as V3 : [0, 0, 0];
    const t = [...c, kind === 'arrow' ? 0 : 1];
    const wrong: number[][] = kind === 'O' ? [[0, 0, 0, 0], [1, 1, 1, 1], [1, 0, 0, 0]]
      : kind === 'P' ? [[...c, 0], [0, 0, 0, 1], [c[1], c[2], c[0], 1]]
        : [[...c, 1], [...ad3(tail, c), 1], [...ad3(tail, c), 0]];
    const uniq = wrong.filter((w, i) => w.join() !== t.join() && wrong.findIndex((x) => x.join() === w.join()) === i);
    while (uniq.length < 3) uniq.push([...c.map((x) => x + 2), 1]);
    const { options, answer } = shuffled(r, t, uniq.slice(0, 3));
    return { it: { kind, c, tail }, opts: options, answer, flip: options.findIndex((o) => o.join() === [...c, kind === 'arrow' ? 1 : 0].join()) };
  },
  scene: ({ it }) => scene3([
    { k: 'floor', size: 3, step: 0.5 },
    f3(I4, 'fixed', 'S', 0.5), ...axisLabels(I4, 0.5, 'fixed'),
    it.kind === 'arrow' ? { k: 'arrow3', from: it.tail, to: ad3(it.tail, it.c), role: 'accent', width: 6, label: 'this arrow' }
      : { k: 'point3', at: it.c, role: 'accent', size: 0.09, label: it.kind === 'O' ? 'origin O' : 'this point' },
    it.kind === 'arrow' && { k: 'point3', at: it.tail, role: 'fixed', size: 0.04 },
    ...(it.kind === 'arrow' ? [it.tail, ad3(it.tail, it.c)] : [it.c]).filter((q) => q[2] > 0.05).flatMap((q): El3[] => [
      { k: 'segment3', a: q, b: [q[0], q[1], 0], role: 'fixed', dash: true }, { k: 'point3', at: [q[0], q[1], 0], role: 'fixed', size: 0.035 }]),
  ], VH),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(colCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ it }) => [hudT(VH, -0.9, 0.9, `${fv([...it.c, it.kind === 'arrow' ? 0 : 1])}`, 'truth')],
  hints: ({ it }) => [
    [ring3(it.kind === 'arrow' ? ad3(it.tail, sc3(it.c, 0.5)) : it.c, 0.22), hudT(VH, 0.35, 0.9, 'dot or arrow?', 'hint')],
    [hudT(VH, 0.35, 0.78, 'dot → 1 · arrow → 0', 'hint')],
    [hudT(VH, 0.35, 0.66, it.kind === 'arrow' ? 'arrow: head − tail' : 'dot: its position', 'hint')],
    [hudT(VH, 0.35, 0.54, `${fv(it.c).slice(0, -1)}, ?)`, 'hint')],
  ],
  misconceptions: [{ test: (k, { flip }) => k === flip, hint: ({ it }) => [hudT(VH, -0.9, 0.78, it.kind === 'arrow' ? 'arrows end in 0' : 'points end in 1', 'hint')] }],
}));

// ═════════════ rigid.homogeneous-matrix ═════════════
const gRows = (th: number, p: V2): (number | string)[][] => {
  const c = clean(Math.cos(th * DEG)), s = clean(Math.sin(th * DEG));
  return [[c, -s, 0, p[0]], [s, c, 0, p[1]], [0, 0, 1, 0], [0, 0, 0, 1]];
};
const HMV = [-7.5, -3.5, 4.5, 3.5] as const;
const hmBase = (th: number, p: V2): El2[] => [
  { k: 'grid', step: 1, role: 'fixed' },
  { k: 'polyline', pts: [[-7.4, 0.7], [-4.1, 0.7], [-4.1, 2.9], [-7.4, 2.9]], closed: true, fill: true, role: 'fixed', opacity: 0.25 },
  txt([-5.75, 2.55], 'ḡ =', 20), mx([-7.2, 2.15], gRows(th, p), 'given', 30),
  fr(PZ(0, 0, 0), 'fixed', 'A'),
];
P.push(defineProbe<{ th: number; p: V2; q: V2 }, V2>({
  id: 'rigid.homogeneous-matrix/point-lands', concept: 'rigid.homogeneous-matrix', pattern: 'place-point', prompt: 'Where does ḡ send the point?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ th: r.pick([90, -90, 180]), p: [r.int(-2, 2), r.int(-2, 2)] as V2, q: r.pick([[1, 0], [0, 1], [1, 1], [2, 0]] as V2[]) }),
    ({ th, p, q }) => { const t = act(PZ(th * DEG, p[0], p[1]), q); return Math.hypot(...p) >= 1 && t[0] >= -3 && t[0] <= 4 && Math.abs(t[1]) <= 3 && !near2(t, q, 0.5); }),
  scene: ({ th, p, q }) => scene2(HMV, ...hmBase(th, p), { k: 'point', at: q, role: 'accent', size: 7, label: `(${q[0]}, ${q[1]}, 0, 1)` }),
  widget: ({ q }) => ({ k: 'point', start: q, snap: 0.5 }),
  truth: ({ th, p, q }) => c2(act(PZ(th * DEG, p[0], p[1]), q)),
  reveal: ({ th, p, q }) => [truthPoint(c2(act(PZ(th * DEG, p[0], p[1]), q)), 'ḡ q')],
  hints: ({ th, p, q }) => {
    const rq = c2(rv(th * DEG, q)), a = Math.atan2(q[1], q[0]);
    return [
      [ring(q, 0.35), note([-5.75, -1.4], 'R q, then + p', 15)],
      turnArrow([0, 0], Math.hypot(...q), a, a + th * DEG * 0.6, 'hint', 'turn'),
      [nudge([0, 0], p, 'p column')],
      [mark(rq, 'R q')],
    ];
  },
  misconceptions: [
    { test: (s, { th, q }) => near2(s, rv(th * DEG, q), 0.3), hint: () => [note([-5.75, -2.0], 'add last column', 15)] },
    { test: (s, { p, q }) => near2(s, [q[0] + p[0], q[1] + p[1]], 0.3), hint: () => [note([-5.75, -2.0], 'turn q first', 15)] },
  ],
}));

P.push(defineProbe<{ th: number; p: V2; v: V2 }, V2>({
  id: 'rigid.homogeneous-matrix/vector-goes', concept: 'rigid.homogeneous-matrix', pattern: 'place-vector', prompt: 'Draw where ḡ sends the arrow.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ th: r.pick([90, -90, 180]), p: [r.int(-2, 2), r.int(-2, 2)] as V2, v: r.pick([[1, 0], [0, 1], [2, 0], [1, 1]] as V2[]) }),
    ({ p }) => Math.hypot(...p) >= 1.4),
  scene: ({ th, p, v }) => scene2(HMV, ...hmBase(th, p), { k: 'arrow', from: [0, 0], to: v, role: 'accent', width: 3, label: `(${v[0]}, ${v[1]}, 0, 0)` }),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ th, v }) => c2(rv(th * DEG, v)),
  reveal: ({ th, v }) => [truthArrow([0, 0], c2(rv(th * DEG, v)), 'ḡ v')],
  hints: ({ th, v }) => {
    const a = Math.atan2(v[1], v[0]);
    return [
      [ring(v, 0.3), note([-5.75, -1.4], 'last entry is 0', 15)],
      [note([-5.75, -1.9], 'p × 0 = 0', 15)],
      [{ k: 'circle', c: [0, 0], r: Math.hypot(...v), role: 'hint' }],
      turnArrow([0, 0], Math.hypot(...v), a, a + th * DEG * 0.6, 'hint', deg(th)),
    ];
  },
  misconceptions: [
    { test: (s, { th, p, v }) => near2(s, [rv(th * DEG, v)[0] + p[0], rv(th * DEG, v)[1] + p[1]], 0.3), hint: () => [note([-5.75, -2.4], 'the 0 kills p', 15)] },
    { test: (s, { v }) => near2(s, v, 0.3), hint: () => [note([-5.75, -2.4], 'R still turns it', 15)] },
  ],
}));

type MKind = 'ok' | 'w2' | 'scale' | 'persp' | 'shear';
const m4 = (kind: MKind, th: number, p: V3): (number | string)[][] => {
  const c = clean(Math.cos(th * DEG)), s = clean(Math.sin(th * DEG));
  let R: number[][] = [[c, -s, 0], [s, c, 0], [0, 0, 1]];
  if (kind === 'scale') R = R.map((r) => r.map((x) => 2 * x));
  if (kind === 'shear') R = [[1, 1, 0], [0, 1, 0], [0, 0, 1]];
  const bottom = kind === 'w2' ? [0, 0, 0, 2] : kind === 'persp' ? [0, 0, 1, 1] : [0, 0, 0, 1];
  return [[...R[0]!, p[0]], [...R[1]!, p[1]], [...R[2]!, p[2]], bottom];
};
P.push(defineProbe<{ kinds: MKind[]; ths: number[]; ps: V3[] }, number[]>({
  id: 'rigid.homogeneous-matrix/bottom-row', concept: 'rigid.homogeneous-matrix', pattern: 'pick-picture', prompt: 'Pick every matrix that moves rigidly.', difficulty: 3,
  generate: (r) => {
    const k = r.pick([1, 2, 2]);
    const kinds = r.shuffle([...Array.from({ length: k }, () => 'ok' as MKind), ...r.shuffle(['w2', 'scale', 'persp', 'shear'] as MKind[]).slice(0, 4 - k)]);
    return { kinds, ths: kinds.map(() => r.pick([0, 90, -90, 180])), ps: kinds.map(() => [r.int(-2, 2), r.int(-2, 2), r.int(0, 2)] as V3) };
  },
  scene: () => scene2([-4.5, -2.6, 4.5, 2.6],
    txt([-2.2, 2.1], 'rigid form', 20),
    mx([-3.5, 1.5], [['R', 'R', 'R', 'p'], ['R', 'R', 'R', 'p'], ['R', 'R', 'R', 'p'], [0, 0, 0, 1]], 'fixed', 34),
    { k: 'body', pose: PZ(0, 1.4, 0.6), shape: CARD, role: 'fixed' }, { k: 'body', pose: PZ(PI / 3, 3.2, 1.6), shape: CARD, role: 'given' },
    { k: 'arrow', from: [2.1, 0.9], to: [2.8, 1.3], role: 'given', dash: true }),
  widget: ({ kinds, ths, ps }) => ({ k: 'pick', options: kinds.map((kd, i) => scene2([-2, -1.5, 2, 1.5], mx([-1.4, 0.95], m4(kd, ths[i]!, ps[i]!), 'given', 28))) }),
  truth: ({ kinds }) => kinds.map((k, i) => (k === 'ok' ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([2.2, 2.1], kinds.map((k, i) => (k === 'ok' ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), 24)],
  hints: ({ kinds }) => [
    [note([-2.2, -1.2], 'check bottom row', 15)],
    [note([-2.2, -1.65], 'must read 0 0 0 1', 15)],
    [note([-2.2, -2.1], 'R columns: unit, square', 15)],
    [note([2.2, -2.1], `${kinds.filter((k) => k === 'ok').length} are rigid`, 16)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'w2' || kinds[i] === 'persp'), hint: () => [note([2.2, -1.5], 'bottom row changed', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'scale' || kinds[i] === 'shear'), hint: () => [note([2.2, -1.0], 'R must not stretch', 15)] },
  ],
}));

// Drawn pose → the 4×4 matrix: columns of R are B's axes in A, the last column is p_ab, the bottom row is 0 0 0 1.
type GK = 'ok' | 'Rt' | 'negp' | 'row';
const gCard = (k: GK, R: Mat, p: V3): number[][] => {
  const M = k === 'Rt' ? transpose(R) : R, q = k === 'negp' ? sc3(p, -1) : k === 'row' ? [0, 0, 0] : p;
  return [[...M[0]!, q[0]!], [...M[1]!, q[1]!], [...M[2]!, q[2]!], k === 'row' ? [...p, 1] : [0, 0, 0, 1]].map((r) => r.map(clean));
};
const TURN90 = TURNS.filter((t) => Math.abs(t.d) === 90);
/** Camera looking across p (side-on), so A and B never sit on top of each other on screen. */
const bfV = (p: V3): View3 => {
  const a = Math.atan2(p[1], p[0]), c = [a - PI / 2, a + PI / 2].map((y) => Math.atan2(Math.sin(y), Math.cos(y)));
  const yaw = Math.abs(c[0]! + 0.9) < Math.abs(c[1]! + 0.9) ? c[0]! : c[1]!;
  return cam(4.6, [p[0] / 2, p[1] / 2, 0.5], yaw, 0.5);
};
P.push(defineProbe<{ p: V3; t: { ax: Ax; d: number }; kinds: GK[] }, number>({
  id: 'rigid.homogeneous-matrix/build-from-frame', concept: 'rigid.homogeneous-matrix', pattern: 'pick-picture', prompt: 'Which 4×4 matrix is g_ab?', difficulty: 2,
  generate: (r) => ({
    p: until(r, (r) => [r.int(-1, 2), r.int(-1, 2), r.pick([0, 0.5, 1])] as V3, (p) => Math.hypot(...p) >= 1.4 && p[0] !== 0 && p[1] !== 0),
    t: r.pick(TURN90), kinds: r.shuffle(['ok', 'Rt', 'negp', 'row'] as GK[]),
  }),
  scene: ({ p, t }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    f3(I4, 'fixed', 'A', 0.9), ...axisLabels(I4, 0.9, 'fixed'),
    f3(homog(turnR(t), p), 'given', 'B', 0.9), ...axisLabels(homog(turnR(t), p), 0.9),
    { k: 'arrow3', from: [0, 0, 0], to: p, role: 'accent', width: 2.5, label: 'p_ab' },
    ...(p[2] > 0 ? [{ k: 'segment3', a: p, b: [p[0], p[1], 0], role: 'fixed', dash: true } as El3, { k: 'point3', at: [p[0], p[1], 0], role: 'fixed', size: 0.04 } as El3] : []),
    hudT(bfV(p), -0.9, 0.9, 'g_ab = ?'), hudT(bfV(p), -0.9, 0.78, 'grid step 0.5', 'fixed'),
  ], bfV(p)),
  widget: ({ p, t, kinds }) => ({ k: 'choice', options: kinds.map((k) => scene2([-2, -1.5, 2, 1.5], mx([-1.4, 0.95], gCard(k, turnR(t), p), 'given', 28))) }),
  truth: ({ kinds }) => kinds.indexOf('ok'),
  reveal: ({ p, t }) => {
    const g = homog(turnR(t), p);
    return [f3(g, 'truth', undefined, 1.1), { k: 'arrow3', from: [0, 0, 0], to: p, role: 'truth', width: 3 },
      hudT(bfV(p), 0.3, 0.9, `x_B = ${fv(cl3([g[0]![0]!, g[1]![0]!, g[2]![0]!]))}`, 'truth'), hudT(bfV(p), 0.3, 0.78, `p = ${fv(p)}`, 'truth')];
  },
  hints: ({ p, t }) => {
    const R = turnR(t), xb = cl3([R[0]![0]!, R[1]![0]!, R[2]![0]!]), leg1: V3 = [p[0], 0, 0], leg2: V3 = [p[0], p[1], 0];
    return [
      [ring3(p, 0.22), ring3([0, 0, 0], 0.22), hudT(bfV(p), 0.3, 0.9, 'bottom: 0 0 0 1', 'hint')],
      [nudge3(p, ad3(p, sc3(xb, 1.3)), 'column 1 = x_B')],
      [{ k: 'segment3', a: [0, 0, 0], b: leg1, role: 'hint' }, { k: 'segment3', a: leg1, b: leg2, role: 'hint' }, { k: 'segment3', a: leg2, b: p, role: 'hint' }, hudT(bfV(p), 0.3, 0.78, 'last column = p', 'hint')],
      [hudT(bfV(p), 0.3, 0.66, `x_B = ${fv(xb)} in A`, 'hint')],
    ];
  },
  misconceptions: [
    { test: (k, { kinds }) => kinds[k] === 'Rt', hint: ({ p }) => [hudT(bfV(p), 0.3, 0.54, 'columns, not rows', 'hint')] },
    { test: (k, { kinds }) => kinds[k] === 'row', hint: ({ p }) => [hudT(bfV(p), 0.3, 0.54, 'p in last column', 'hint')] },
    { test: (k, { kinds }) => kinds[k] === 'negp', hint: ({ p }) => [hudT(bfV(p), 0.3, 0.54, 'p points A → B', 'hint')] },
  ],
}));

// ═════════════ rigid.compose-transforms ═════════════
const CT: readonly { ax: Ax; d: number }[] = [{ ax: 'z', d: 0 }, { ax: 'z', d: 90 }, { ax: 'x', d: 90 }, { ax: 'y', d: 90 }, { ax: 'x', d: -90 }, { ax: 'z', d: -90 }];
const ctName = (t: { ax: Ax; d: number }) => (t.d === 0 ? 'I' : turnName(t));
const VCO = cam(6, [0.6, 0.6, 0.6]);
P.push(defineProbe<{ a: number; pab: V3; rbc: { ax: Ax; d: number }; pbc: V3 }, Mat>({
  id: 'rigid.compose-transforms/c-from-a', concept: 'rigid.compose-transforms', pattern: 'place-frame', prompt: 'Place frame C as seen from A.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ a: r.pick([90, -90, 180]), pab: [r.int(-1, 2), r.int(0, 2), r.pick([0, 0.5])] as V3, rbc: r.pick(CT), pbc: r.pick([[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1]] as V3[]) }),
    ({ a, pab, pbc }) => { const c = ad3(pab, mulV(rotZ(a * DEG), pbc)); return Math.hypot(...pab) >= 1.4 && Math.abs(c[0]) <= 3 && Math.abs(c[1]) <= 3 && !near3(c, ad3(pab, pbc), 0.4); }),
  scene: ({ a, pab, rbc, pbc }) => scene3([
    { k: 'floor', size: 6, step: 0.5 },
    f3(I4, 'fixed', 'A', 0.8),
    f3(homog(rotZ(a * DEG), pab), 'given', 'B', 0.8),
    { k: 'segment3', a: [0, 0, 0], b: pab, role: 'fixed', dash: true },
    hudT(VCO, -0.9, 0.9, 'C seen from B:'),
    hudT(VCO, -0.9, 0.78, `p_bc = ${fv(pbc)}`, 'accent'),
    hudT(VCO, -0.9, 0.66, `R_bc = ${ctName(rbc)}`, 'accent'),
  ], VCO),
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ a, pab, rbc, pbc }) => homog(mul(rotZ(a * DEG), turnR(rbc)), cl3(ad3(pab, mulV(rotZ(a * DEG), pbc)))),
  reveal: ({ a, pab, rbc, pbc }) => [f3(homog(mul(rotZ(a * DEG), turnR(rbc)), cl3(ad3(pab, mulV(rotZ(a * DEG), pbc)))), 'truth', 'C'), { k: 'segment3', a: pab, b: cl3(ad3(pab, mulV(rotZ(a * DEG), pbc))), role: 'truth' }],
  hints: ({ a, pab, rbc, pbc }) => {
    const leg = v3(mulV(rotZ(a * DEG), pbc)), c = cl3(ad3(pab, leg));
    return [
      [ring3(pab, 0.22), note3(up(pab, -0.35), 'start at B')],
      [nudge3(pab, ad3(pab, sc3(leg, 0.75)), 'along B’s axes')],
      [{ k: 'segment3', a: pab, b: c, role: 'hint', width: 3 }, ring3(c, 0.15)],
      [f3(homog(rotZ(a * DEG), c), 'hint', `then ${ctName(rbc)}`, 0.6)],
    ];
  },
  misconceptions: [
    { test: (g, { pab, pbc }) => near3(transOf(g), ad3(pab, pbc), 0.3), hint: () => [hudT(VCO, 0.35, 0.9, 'p_bc uses B’s axes', 'hint')] },
    { test: (g, { a, rbc }) => rbc.d !== 0 && rbc.ax !== 'z' && nearR(g, mul(turnR(rbc), rotZ(a * DEG))), hint: () => [hudT(VCO, 0.35, 0.78, 'R_ab, then R_bc', 'hint')] },
  ],
}));

const CH_POS: readonly Pose2[] = [PZ(0, -3.4, -1.6), PZ(PI / 3, -1.2, 0.6), PZ(-PI / 6, 1.0, -0.9), PZ(PI / 2, 3.2, 0.8)];
/** Chain layout: forward (base at the left) or mirrored (base at the right, so reading left to right is wrong). */
const chPos = (back: boolean, i: number): Pose2 => { const g = CH_POS[i]!; return back ? PZ(PI - g.t, -g.x, g.y) : g; };
P.push(defineProbe<{ L: string[]; shown: number[]; back: boolean }, number[]>({
  id: 'rigid.compose-transforms/order-chain', concept: 'rigid.compose-transforms', pattern: 'order-steps', prompt: 'Order the factors of the chain.', difficulty: 2,
  generate: (r) => ({ L: r.shuffle(['a', 'b', 'c', 'd', 'e']).slice(0, 4), shown: scramble(r, 3), back: r.int(0, 9) < 4 }),
  scene: ({ L, back }) => scene2([-4.5, -2.8, 4.5, 2.8],
    ...[0, 1, 2, 3].map((i) => fr(chPos(back, i), i === 0 ? 'fixed' : 'given', L[i]!.toUpperCase(), 0.8)),
    ...[0, 1, 2].flatMap((i): El2[] => {
      const a = chPos(back, i), b = chPos(back, i + 1), m: V2 = [(a.x + b.x) / 2, (a.y + b.y) / 2];
      return [{ k: 'arrow', from: [a.x, a.y], to: [b.x - (b.x - a.x) * 0.12, b.y - (b.y - a.y) * 0.12], role: 'fixed', dash: true }, txt([m[0] - 0.3, m[1] + 0.35], `g_${L[i]}${L[i + 1]}`, 16)];
    }),
    txt([0, 2.35], `g_${L[0]}${L[3]} = ?`, 28)),
  widget: ({ L, shown }) => ({ k: 'order', tiles: shown.map((k) => `g_${L[k]}${L[k + 1]}`) }),
  truth: ({ shown }) => [0, 1, 2].map((k) => shown.indexOf(k)),
  reveal: ({ L }) => [truthText([0, -2.35], `g_${L[0]}${L[1]} g_${L[1]}${L[2]} g_${L[2]}${L[3]}`, 24)],
  hints: ({ L, back }) => {
    const b = chPos(back, 0);
    return [
      [box([0, 2.35], 2.8, 0.75)],
      [ring([b.x, b.y], 0.45), note([0, -1.7], `start from ${L[0]!.toUpperCase()}`, 16)],
      [note([0, -2.15], 'inner letters meet', 16)],
      [note([0, -2.55], `g_${L[0]}${L[1]} · …`, 18)],
    ];
  },
  misconceptions: [{ test: (o, { shown }) => o.map((j) => shown[j]).join() === '2,1,0', hint: () => [note([2.8, -1.7], 'base factor leftmost', 15)] }],
}));

P.push(defineProbe<{ L1: number; L2: number; t1: number; t2: number }, Pose2>({
  id: 'rigid.compose-transforms/arm-tip', concept: 'rigid.compose-transforms', pattern: 'place-frame', prompt: 'Turn both joints. Where is the tip frame?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ L1: r.pick([2, 1.5]), L2: r.pick([1.5, 1]), t1: r.pick([45, 90, -45, 135]), t2: r.pick([90, -90, 45, -45]) }), ({ L1, L2, t1, t2 }) => {
    const e = rv(t1 * DEG, [L1, 0]), t = add(e, rv((t1 + t2) * DEG, [L2, 0])); return Math.abs(t[0]!) <= 3.6 && t[1]! >= -2.4 && t[1]! <= 3.0;
  }),
  scene: ({ L1, L2, t1, t2 }) => scene2([-3.6, -3, 5.4, 3.4],
    { k: 'grid', step: 1, role: 'fixed' },
    fr(PZ(0, 0, 0), 'fixed', 'S', 0.7),
    { k: 'arm', pts: [[0, 0], [L1, 0], [L1 + L2, 0]], role: 'fixed', opacity: 0.55 },
    fr(PZ(0, L1 + L2, 0), 'fixed', 'tip at 0', 0.7, true),
    ...turnArrow([0, 0], 0.7, 0, t1 * DEG * 0.85, 'accent', `θ1 = ${deg(t1)}`),
    ...turnArrow([L1, 0], 0.55, 0, t2 * DEG * 0.85, 'accent', `θ2 = ${deg(t2)}`)),
  widget: ({ L1, L2 }) => ({ k: 'frame', start: PZ(0, L1 + L2, 0), snap: { pos: 0.1, ang: 15 * DEG } }),
  truth: ({ L1, L2, t1, t2 }) => { const e = rv(t1 * DEG, [L1, 0]), t = add(e, rv((t1 + t2) * DEG, [L2, 0])); return PZ((t1 + t2) * DEG, clean(t[0]!), clean(t[1]!)); },
  reveal: ({ L1, L2, t1, t2 }) => { const e = rv(t1 * DEG, [L1, 0]), t = add(e, rv((t1 + t2) * DEG, [L2, 0])) as unknown as V2; return [{ k: 'arm', pts: [[0, 0], e, t], role: 'truth' }, truthFrame(PZ((t1 + t2) * DEG, t[0], t[1]), 'tip')]; },
  hints: ({ L1, L2, t1 }) => {
    const e = rv(t1 * DEG, [L1, 0]), mid = add(e, rv(t1 * DEG, [L2, 0])) as unknown as V2;
    return [
      [ring([0, 0], 0.4), note([-1.6, -0.6], 'base joint first', 15)],
      [nudge([L1 + L2, 0.3], v2r(rv(t1 * DEG * 0.4, [L1 + L2, 0.3])), 'all swings')],
      [{ k: 'arm', pts: [[0, 0], e, mid], role: 'hint' }, note([mid[0], mid[1] + 0.45], 'after θ1', 14)],
      [ring(e, 0.35), note([e[0] - 0.9, e[1] - 0.5], 'now θ2 here', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { L1, L2, t1 }) => { const m = add(rv(t1 * DEG, [L1, 0]), rv(t1 * DEG, [L2, 0])); return poseNear(p, PZ(t1 * DEG, m[0]!, m[1]!)); }, hint: () => [note([-2.5, 2.8], 'θ2 at elbow too', 15)] },
    { test: (p, { L1, L2, t2 }) => { const m = add([L1, 0], rv(t2 * DEG, [L2, 0])); return poseNear(p, PZ(t2 * DEG, m[0]!, m[1]!)); }, hint: () => [note([-2.5, 2.8], 'θ1 swings everything', 15)] },
  ],
}));

// ═════════════ rigid.base-tool-object ═════════════
const TI: V2 = [-6.3, 0];   // inset origin for "O in T"
const btoBase = (st: Pose2, to: Pose2, dot?: V2): El2[] => [
  { k: 'grid', step: 1, role: 'fixed' },
  { k: 'polyline', pts: [[-8.9, -3.3], [-3.7, -3.3], [-3.7, 3.5], [-8.9, 3.5]], closed: true, fill: true, role: 'fixed', opacity: 0.35 },
  txt([-6.3, 3.1], 'O in T', 18), txt([0.6, 3.1], 'in S', 18),
  fr(PZ(0, ...TI), 'given', 'T', 0.9),
  { k: 'body', pose: comp(PZ(0, ...TI), to), shape: [[-0.35, -0.25], [0.35, -0.25], [0.35, 0.25], [-0.35, 0.25]], role: 'fixed', opacity: 0.7 },
  fr(comp(PZ(0, ...TI), to), 'accent', 'O', 0.8),
  ...(dot ? [{ k: 'point', at: act(PZ(0, ...TI), act(to, dot)), role: 'accent', size: 7, label: 'dot' } as El2] : []),
  fr(PZ(0, 0, 0), 'fixed', 'S', 0.8),
  { k: 'body', pose: st, shape: [[-0.25, -0.35], [0.1, -0.35], [0.1, -0.15], [-0.05, -0.15], [-0.05, 0.15], [0.1, 0.15], [0.1, 0.35], [-0.25, 0.35]], role: 'fixed' },
  fr(st, 'given', 'T', 0.9),
];
const BTO_VIEW = [-9, -3.4, 5, 3.6] as const;
const btoGen = (r: Rng) => ({ st: until(r, (r) => PZ(r.pick([90, -90, 180, 45]) * DEG, r.int(0, 3), r.int(-1, 1)), (g) => Math.hypot(g.x, g.y) >= 1), to: until(r, (r) => PZ(r.pick([0, 90, -90, 180]) * DEG, r.int(-2, 2), r.int(-2, 2)), (g) => Math.hypot(g.x, g.y) >= 1 && Math.hypot(g.x, g.y) <= 2.3) });
const inMain = (p: V2) => p[0] >= -2.8 && p[0] <= 4.4 && p[1] >= -2.9 && p[1] <= 2.7;
P.push(defineProbe<{ st: Pose2; to: Pose2 }, Pose2>({
  id: 'rigid.base-tool-object/object-in-base', concept: 'rigid.base-tool-object', pattern: 'place-frame', prompt: 'Place the object frame O in S.', difficulty: 3,
  generate: (r) => until(r, btoGen, ({ st, to }) => { const so = comp(st, to); return inMain([so.x, so.y]) && !poseNear(so, to, 0.6) && Math.hypot(so.x, so.y) > 0.8 && Math.abs(st.t - PI / 4) > 0.01; }),
  scene: ({ st, to }) => scene2(BTO_VIEW, ...btoBase(st, to)),
  widget: () => ({ k: 'frame', start: PZ(0, 0, 0), snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ st, to }) => cp(comp(st, to)),
  reveal: ({ st, to }) => [truthFrame(cp(comp(st, to)), 'O'), { k: 'segment', a: [st.x, st.y], b: v2r([comp(st, to).x, comp(st, to).y]), role: 'truth', dash: true }],
  hints: ({ st, to }) => {
    const leg1 = act(st, [to.x, 0]), o = comp(st, to);
    return [
      [ring([st.x, st.y], 0.45)],
      [nudge([st.x, st.y], v2r(act(st, [to.x !== 0 ? Math.sign(to.x) * 0.9 : 0, to.x !== 0 ? 0 : Math.sign(to.y) * 0.9])), 'T’s axes')],
      [{ k: 'segment', a: [st.x, st.y], b: v2r(leg1), role: 'hint', width: 3 }, { k: 'segment', a: v2r(leg1), b: v2r([o.x, o.y]), role: 'hint', width: 3 }],
      [fr(PZ(st.t, o.x, o.y), 'hint', undefined, 0.8), note([o.x, o.y + (o.y > 1.8 ? -0.6 : 0.6)], `then ${sdeg(Math.round(to.t / DEG))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { to }) => poseNear(p, to, 0.3), hint: () => [note([0.6, -3.0], 'measure from T', 15)] },
    { test: (p, { st, to }) => { const o = comp(st, to); return poseNear(p, PZ(to.t, o.x, o.y), 0.3); }, hint: () => [note([0.6, -3.0], 'add T’s turn too', 15)] },
  ],
}));

P.push(defineProbe<{ st: Pose2; to: Pose2; q: V2 }, V2>({
  id: 'rigid.base-tool-object/object-dot', concept: 'rigid.base-tool-object', pattern: 'place-point', prompt: 'Where is the object’s dot in S?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ ...btoGen(r), q: r.pick([[1, 0], [0, 1], [1, 1]] as V2[]) }), ({ st, to, q }) => {
    const s = act(st, act(to, q)); return inMain(s) && !near2(s, act(to, q), 0.6) && !near2(s, act(st, q), 0.6) && Math.abs(st.t - PI / 4) > 0.01;
  }),
  scene: ({ st, to, q }) => scene2(BTO_VIEW, ...btoBase(st, to, q)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ st, to, q }) => c2(act(st, act(to, q))),
  reveal: ({ st, to, q }) => [truthPoint(c2(act(st, act(to, q))), 'dot in S')],
  hints: ({ st, to, q }) => {
    const qt = c2(act(to, q)), leg = act(st, [qt[0], 0]);
    return [
      [ring(act(PZ(0, ...TI), qt), 0.35), ring([st.x, st.y], 0.45)],
      [note([-6.3, -2.9], `q_t = ${fv(qt)}`, 16)],
      [{ k: 'segment', a: [st.x, st.y], b: v2r(leg), role: 'hint', width: 3 }, note(v2r([leg[0], leg[1] - 0.4]), `${n(qt[0])} along x_t`, 14)],
      [{ k: 'segment', a: v2r(leg), b: c2(act(st, qt)), role: 'hint', width: 3, dash: true }],
    ];
  },
  misconceptions: [
    { test: (s, { to, q }) => near2(s, act(to, q), 0.3), hint: () => [note([0.6, -3.0], 'carry by g_st', 15)] },
    { test: (s, { st, q }) => near2(s, act(st, q), 0.3), hint: () => [note([0.6, -3.0], 'first O → T', 15)] },
  ],
}));

const BTO_ANS: Record<'so' | 'to' | 'st', [string, string, string, string]> = {
  so: ['g_st · g_to', 'g_to · g_st', 'g_st⁻¹ · g_to', 'g_to⁻¹ · g_st'],
  to: ['g_st⁻¹ · g_so', 'g_so · g_st⁻¹', 'g_st · g_so', 'g_so⁻¹ · g_st'],
  st: ['g_so · g_to⁻¹', 'g_to⁻¹ · g_so', 'g_so · g_to', 'g_to · g_so⁻¹'],
};
type BFr = Record<'s' | 't' | 'o', Pose2>;
const BF_LAY: readonly [V2, V2, V2][] = [[[-3.2, -1.6], [-0.4, 1.0], [2.8, -0.6]], [[-3.2, 1.2], [0, -1.4], [3.0, 1.0]], [[2.8, -1.4], [0.2, 1.2], [-3.0, -0.4]], [[-0.4, -1.7], [-3.0, 0.9], [3.0, 0.9]]];
const BF_ANG = [0, 45, -60, 90, -30, 135];
P.push(defineProbe<{ u: 'so' | 'to' | 'st'; opts: string[]; answer: number; swap: number; bf: BFr }, number>({
  id: 'rigid.base-tool-object/which-product', concept: 'rigid.base-tool-object', pattern: 'pick-picture', prompt: 'Which product gives the missing pose?', difficulty: 2,
  generate: (r) => {
    const u = r.pick(['so', 'to', 'st'] as const), [t, ...w] = BTO_ANS[u]; const { options, answer } = shuffled(r, t, w);
    const [ps, pt, po] = r.pick(BF_LAY), [as, at, ao] = r.shuffle([...BF_ANG]).slice(0, 3) as [number, number, number];
    return { u, opts: options, answer, swap: options.indexOf(w[0]!), bf: { s: PZ(as * DEG, ...ps), t: PZ(at * DEG, ...pt), o: PZ(ao * DEG, ...po) } };
  },
  scene: ({ u, bf }) => scene2([-4.5, -2.8, 4.5, 2.8],
    fr(bf.s, 'fixed', 'S', 0.8), fr(bf.t, 'given', 'T', 0.8), fr(bf.o, 'given', 'O', 0.8),
    ...(['st', 'to', 'so'] as const).flatMap((k): El2[] => {
      const a = bf[k[0] as 's']!, b = bf[k[1] as 's']!, L = Math.hypot(b.x - a.x, b.y - a.y), nx = -(b.y - a.y) / L, ny = (b.x - a.x) / L, m: V2 = [(a.x + b.x) / 2 + nx * 0.4, (a.y + b.y) / 2 + ny * 0.4];
      return [{ k: 'arrow', from: [a.x, a.y], to: [b.x - (b.x - a.x) * 0.1, b.y - (b.y - a.y) * 0.1], role: k === u ? 'accent' : 'given', dash: k === u, width: 2.5 }, txt(m, k === u ? `g_${k} = ?` : `g_${k}`, 17, k === u ? 'accent' : 'given')];
    })),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((s) => textCard(s, 24)) }),
  truth: ({ answer }) => answer,
  reveal: ({ u }) => [truthText([0, 2.45], `g_${u} = ${BTO_ANS[u][0]}`, 24)],
  hints: ({ u, bf }) => [
    [ring([(bf[u[0] as 's'].x + bf[u[1] as 's'].x) / 2, (bf[u[0] as 's'].y + bf[u[1] as 's'].y) / 2], 0.6)],
    [note([0, 2.45], 'follow the arrows', 16)],
    [note([0, -2.1], 'inner letters meet', 16)],
    [note([0, -2.55], u === 'so' ? 'S → T → O' : u === 'to' ? 'T → S → O' : 'S → O → T', 18)],
  ],
  misconceptions: [{ test: (k, { swap }) => k === swap, hint: () => [note([2.8, 2.45], 'order matters', 15)] }],
}));

// ═════════════ rigid.inverse-transform ═════════════
P.push(defineProbe<{ th: number; p: V2 }, Pose2>({
  id: 'rigid.inverse-transform/a-from-b', concept: 'rigid.inverse-transform', pattern: 'place-frame', prompt: 'Place frame A as B sees it.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ th: r.pick([90, -90, 180]), p: [r.int(1, 3), r.int(1, 3)] as V2 }), ({ th, p }) => {
    const i = invP(PZ(th * DEG, p[0], p[1])); return RB[0] + i.x >= 0.6 && RB[0] + i.x <= 6.6 && Math.abs(i.y) <= 3.1 && Math.hypot(i.x, i.y + 2.5) > 0.6;
  }),
  scene: ({ th, p }) => grid([-7, -3.6, 7, 3.6],
    { k: 'segment', a: [0, -3.6], b: [0, 3.6], role: 'given', width: 2 },
    txt([-3.5, 3.25], 'in A', 18), txt([3.5, 3.25], 'B’s view', 18),
    fr(PZ(0, ...LA), 'given', 'A'), fr(PZ(th * DEG, ...inA(p)), 'given', 'B'),
    { k: 'segment', a: LA, b: inA(p), role: 'fixed', dash: true },
    fr(PZ(0, ...RB), 'given', 'B')),
  widget: () => ({ k: 'frame', start: PZ(0, RB[0], RB[1] - 2.5), snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ th, p }) => { const i = invP(PZ(th * DEG, p[0], p[1])); return PZ(i.t, clean(RB[0] + i.x), clean(RB[1] + i.y)); },
  reveal: ({ th, p }) => { const i = invP(PZ(th * DEG, p[0], p[1])); return [truthFrame(PZ(i.t, clean(RB[0] + i.x), clean(RB[1] + i.y)), 'A'), { k: 'segment', a: RB, b: v2r([RB[0] + i.x, RB[1] + i.y]), role: 'truth', dash: true }]; },
  hints: ({ th, p }) => {
    const B = PZ(th * DEG, ...inA(p)), xe = rv(B.t, [1, 0]), ye = rv(B.t, [0, 1]), o: V2 = [B.x, B.y];
    return [
      [ring(LA, 0.4), ring(o, 0.4)],
      [nudge(o, [LA[0] + 0.15, LA[1] + 0.15], 'back to A')],
      [{ k: 'segment', a: [o[0] - 4 * xe[0], o[1] - 4 * xe[1]], b: [o[0] + 4 * xe[0], o[1] + 4 * xe[1]], role: 'hint', dash: true }, { k: 'segment', a: [o[0] - 4 * ye[0], o[1] - 4 * ye[1]], b: [o[0] + 4 * ye[0], o[1] + 4 * ye[1]], role: 'hint', dash: true }],
      [fr(PZ(-th * DEG, ...RB), 'hint', `A turned ${sdeg(-th)}`, 1.2)],
    ];
  },
  misconceptions: [
    { test: (g, { th, p }) => poseNear(g, PZ(-th * DEG, RB[0] - p[0], RB[1] - p[1]), 0.3), hint: () => [note([3.5, -3.1], '−p is in A’s axes', 15)] },
    { test: (g, { th, p }) => { const i = invP(PZ(th * DEG, p[0], p[1])); return th !== 180 && poseNear(g, PZ(th * DEG, RB[0] + i.x, RB[1] + i.y), 0.3); }, hint: ({ th }) => [note([3.5, -3.1], `turn back: ${sdeg(-th)}`, 15)] },
  ],
}));

P.push(defineProbe<{ th: number; p: V2 }, V2>({
  id: 'rigid.inverse-transform/translation-part', concept: 'rigid.inverse-transform', pattern: 'place-vector', prompt: 'Draw −Rᵀp, the shift of g⁻¹.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ th: r.pick([90, -90]), p: [r.int(-3, 3), r.int(-2, 2)] as V2 }), ({ p }) => Math.hypot(...p) >= 1.5 && p[0] !== 0 && p[1] !== 0 && Math.abs(p[1]) <= 2.5 && Math.abs(p[0]) <= 2.5),
  scene: ({ th, p }) => grid([-4.5, -3.2, 4.5, 3.2],
    fr(PZ(0, 0, 0), 'fixed', 'A'), fr(PZ(th * DEG, p[0], p[1]), 'given', 'B'),
    { k: 'arrow', from: [0, 0], to: p, role: 'given', width: 2.5, dash: true, label: 'p' },
    txt([-3.3, 2.8], `R: ${deg(th)}`, 18)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ th, p }) => c2(rv(-th * DEG, [-p[0], -p[1]])),
  reveal: ({ th, p }) => [truthArrow([0, 0], c2(rv(-th * DEG, [-p[0], -p[1]])), '−Rᵀp')],
  hints: ({ th, p }) => [
    [ring(p, 0.35)],
    [note([2.9, 2.8], 'A’s origin seen from B', 15)],
    [{ k: 'circle', c: [0, 0], r: Math.hypot(...p), role: 'hint' }, note([2.9, 2.35], 'same length as p', 15)],
    [nudge([0, 0], [-p[0], -p[1]], '−p'), ...turnArrow([0, 0], Math.hypot(...p) * 0.6, Math.atan2(-p[1], -p[0]), Math.atan2(-p[1], -p[0]) - th * DEG * 0.7, 'hint', 'Rᵀ')],
  ],
  misconceptions: [
    { test: (v, { p }) => near2(v, [-p[0], -p[1]], 0.3), hint: () => [note([2.9, -2.8], 'Rᵀ turns it', 15)] },
    { test: (v, { th, p }) => near2(v, rv(th * DEG, [-p[0], -p[1]]), 0.3), hint: () => [note([2.9, -2.8], 'Rᵀ, not R', 15)] },
    { test: (v, { th, p }) => near2(v, rv(-th * DEG, p), 0.3), hint: () => [note([2.9, -2.8], 'then negate it', 15)] },
  ],
}));

const sRows = (th: number, p: V2, Rt: boolean): (number | string)[][] => { const a = (Rt ? -th : th) * DEG; return gRows(a / DEG, p); };
P.push(defineProbe<{ th: number; p: V2; opts: number[]; answer: number }, number>({
  id: 'rigid.inverse-transform/pick-matrix', concept: 'rigid.inverse-transform', pattern: 'pick-picture', prompt: 'Which matrix is g⁻¹?', difficulty: 3,
  generate: (r) => { const th = r.pick([90, -90]), p: V2 = [r.sign() * r.int(1, 2), r.sign() * r.int(1, 2)]; const { options, answer } = shuffled(r, 0, [1, 2, 3]); return { th, p, opts: options, answer }; },
  scene: ({ th, p }) => scene2([-4.5, -2.6, 4.5, 2.6],
    txt([-3.0, 2.25], 'g =', 22), mx([-4.2, 1.85], gRows(th, p), 'given', 28),
    { k: 'grid', step: 1, role: 'fixed', opacity: 0.6 },
    fr(PZ(0, 0.8, -0.6), 'fixed', 'A', 0.8), fr(PZ(th * DEG, 0.8 + p[0], -0.6 + p[1]), 'given', 'B', 0.8)),
  widget: ({ th, p, opts }) => ({ k: 'choice', options: opts.map((k) => {
    const mp = (v: V2): V2 => [-v[0], -v[1]];
    const rows = k === 0 ? sRows(th, c2(rv(-th * DEG, mp(p))), true) : k === 1 ? sRows(th, mp(p), true) : k === 2 ? sRows(th, mp(p), false) : sRows(th, c2(rv(th * DEG, mp(p))), true);
    return scene2([-2, -1.5, 2, 1.5], mx([-1.35, 0.95], rows, 'given', 28));
  }) }),
  truth: ({ opts }) => opts.indexOf(0),
  reveal: ({ th, p }) => [truthArrow([0.8 + p[0], -0.6 + p[1]], [0.8, -0.6], 'A from B'), truthText([2.8, 2.25], `−Rᵀp = ${fv(c2(rv(-th * DEG, [-p[0], -p[1]])))}`, 18)],
  hints: ({ th, p }) => {
    const B: V2 = [0.8 + p[0], -0.6 + p[1]], A: V2 = [0.8, -0.6], xb = rv(th * DEG, [1, 0]), yb = rv(th * DEG, [0, 1]), c = c2(rv(-th * DEG, [-p[0], -p[1]]));
    const K: V2 = [B[0] + c[0] * xb[0], B[1] + c[0] * xb[1]];
    // B's axis lines, long enough to pass A's foot on them but not across the matrix
    const line = (d: V2, k: number): El2 => ({ k: 'segment', a: [B[0] - Math.sign(k) * 0.8 * d[0], B[1] - Math.sign(k) * 0.8 * d[1]], b: [B[0] + (k + Math.sign(k)) * d[0], B[1] + (k + Math.sign(k)) * d[1]], role: 'hint', dash: true });
    return [
      [ring(B, 0.4), note([2.8, 2.25], 'undo the turn', 16)],
      [nudge(B, [A[0] + (B[0] - A[0]) * 0.12, A[1] + (B[1] - A[1]) * 0.12], 'A from B'), note([2.8, 1.8], `rotation: Rᵀ = R(${deg(-th)})`, 15)],
      [line(xb, c[0]), line(yb, c[1]), note([2.8, 1.35], 'shift: in B’s axes', 15)],
      [{ k: 'segment', a: B, b: K, role: 'hint', width: 3.5 }, { k: 'segment', a: K, b: A, role: 'hint', width: 3.5 },
        note([(B[0] + K[0]) / 2 + 0.3 * yb[0], (B[1] + K[1]) / 2 + 0.3 * yb[1]], `${n(c[0])} x_B`, 14), note([(K[0] + A[0]) / 2 + 0.35 * xb[0], (K[1] + A[1]) / 2 + 0.35 * xb[1]], `${n(c[1])} y_B`, 14)],
    ];
  },
  misconceptions: [{ test: (k, { opts }) => opts[k] === 1, hint: () => [note([2.8, -2.2], '−p sits in A’s axes', 15)] }],
}));

// ═════════════ rigid.se3-group ═════════════
P.push(defineProbe<{ f1: Pose2; c: V2; phi: number }, Pose2>({
  id: 'rigid.se3-group/two-in-turn', concept: 'rigid.se3-group', pattern: 'place-frame', prompt: 'One frame that does both moves?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ f1: PZ(r.pick([0, 90, -90]) * DEG, r.int(-2, 2), r.int(-1, 1)), c: [r.int(-2, 2), r.int(-2, 1)] as V2, phi: r.pick([90, -90, 180]) }), ({ f1, c, phi }) => {
    const f = turnAbout(c, phi * DEG, f1); return Math.hypot(f1.x - c[0], f1.y - c[1]) >= 1 && Math.abs(f.x) <= 4 && Math.abs(f.y) <= 2.7 && Math.hypot(f1.x, f1.y) >= 1 && !(c[0] === 0 && c[1] === 0);
  }),
  scene: ({ f1, c, phi }) => grid([-4.5, -3.2, 4.5, 3.2],
    fr(PZ(0, 0, 0), 'fixed', 'start', 0.8, true),
    { k: 'arrow', from: [0, 0], to: [f1.x * 0.85, f1.y * 0.85], role: 'fixed', dash: true },
    fr(f1, 'given', 'after g1', 0.9),
    ...pin(c, Math.sign(phi), 'accent'),
    txt([-2.8, 2.8], `g2: ${deg(phi)} about c`, 18), { k: 'text', at: [c[0] + 0.35, c[1] - 0.45], text: 'c', size: 16, role: 'accent' }),
  widget: ({ f1 }) => ({ k: 'frame', start: f1, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ f1, c, phi }) => cp(turnAbout(c, phi * DEG, f1)),
  reveal: ({ f1, c, phi }) => [truthFrame(cp(turnAbout(c, phi * DEG, f1)), 'g2 g1')],
  hints: ({ f1, c, phi }) => {
    const r0 = Math.hypot(f1.x - c[0], f1.y - c[1]), a0 = Math.atan2(f1.y - c[1], f1.x - c[0]);
    return [
      [ring(c, 0.4)],
      turnArrow(c, r0, a0, a0 + phi * DEG * 0.5, 'hint', 'swing'),
      [{ k: 'circle', c, r: r0, role: 'hint' }],
      [fr(PZ(f1.t + phi * DEG, f1.x, f1.y), 'hint', 'axes turn too', 0.8)],
    ];
  },
  misconceptions: [
    { test: (p, { f1, phi }) => poseNear(p, turnAbout([0, 0], phi * DEG, f1)), hint: () => [note([2.8, -2.8], 'about c, not 0', 15)] },
    { test: (p, { f1, c, phi }) => { const f = turnAbout(c, phi * DEG, f1); return poseNear(p, PZ(f1.t, f.x, f.y)); }, hint: () => [note([2.8, -2.8], 'axes turn too', 15)] },
  ],
}));

const VG = cam(6, [0, 0, 0.3]);
P.push(defineProbe<{ a: number; p: V3 }, Mat>({
  id: 'rigid.se3-group/undo-pose', concept: 'rigid.se3-group', pattern: 'place-frame', prompt: 'Place the frame g⁻¹ that undoes g.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ a: r.pick([90, -90, 180]), p: [r.int(-2, 2), r.int(-2, 2), r.pick([0, 0, 0.5])] as V3 }), ({ p }) => Math.hypot(p[0], p[1]) >= 1.4),
  scene: ({ a, p }) => scene3([
    { k: 'floor', size: 6, step: 0.5 },
    f3(I4, 'fixed', 'A', 0.8),
    f3(homog(rotZ(a * DEG), p), 'given', 'g', 0.8),
    { k: 'arrow3', from: [0, 0, 0], to: sc3(p, 0.93), role: 'fixed', width: 2 },
    hudT(VG, -0.9, 0.9, `g: turn ${deg(a)} about z`),
    hudT(VG, -0.9, 0.78, `shift ${fv(p)}`),
  ], VG),
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ a, p }) => homog(rotZ(-a * DEG), cl3(mulV(rotZ(-a * DEG), sc3(p, -1)))),
  reveal: ({ a, p }) => [f3(homog(rotZ(-a * DEG), cl3(mulV(rotZ(-a * DEG), sc3(p, -1)))), 'truth', 'g⁻¹')],
  hints: ({ a, p }) => {
    const mp = sc3(p, -1), t = cl3(mulV(rotZ(-a * DEG), mp));
    return [
      [hudT(VG, 0.35, 0.9, 'g⁻¹ g = I', 'hint')],
      [hudT(VG, 0.35, 0.78, `turn back ${sdeg(-a)}`, 'hint')],
      [nudge3([0, 0, 0], mp, '−p')],
      [{ k: 'path3', pts: arc3([0, 0, mp[2]], [0, 0, 1], [mp[0], mp[1], 0], -a * DEG), role: 'hint' }, ring3(t, 0.18)],
    ];
  },
  misconceptions: [
    { test: (g, { a, p }) => near3(transOf(g), sc3(p, -1), 0.3) && nearR(g, rotZ(-a * DEG)), hint: () => [hudT(VG, 0.35, 0.66, 'turn −p back too', 'hint')] },
    { test: (g, { a }) => a !== 180 && nearR(g, rotZ(a * DEG)), hint: () => [hudT(VG, 0.35, 0.66, 'rotation: Rᵀ', 'hint')] },
  ],
}));

const cmCard = (A: Pose2, B: Pose2, la: string, lb: string): Scene2 => scene2([-3.2, -3.0, 3.2, 2.7], { k: 'grid', step: 1, role: 'fixed' },
  fr(PZ(0, 0, 0), 'fixed', undefined, 0.6), fr(A, 'given', la, 0.7), fr(B, 'accent', lb, 0.7));
P.push(defineProbe<{ phi: number; d: V2; order: number[] }, number>({
  id: 'rigid.se3-group/commute', concept: 'rigid.se3-group', pattern: 'pick-picture', prompt: 'Where do g1 g2 and g2 g1 land?', difficulty: 3,
  generate: (r) => ({ phi: r.pick([90, -90, 180]), d: r.pick([[2, 0], [0, 2], [2, 1], [1, -1], [-2, 1], [1, 2]] as V2[]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ phi, d }) => grid([-4.5, -2.8, 4.5, 2.8],
    fr(PZ(0, 0, 0), 'given', 'A', 0.9),
    ...turnArrow([0, 0], 1.3, 0.3, 0.3 + phi * DEG * 0.8, 'accent', `g1: ${deg(phi)}`),
    { k: 'arrow', from: [-3.8, -2.2], to: [-3.8 + d[0], -2.2 + d[1]], role: 'accent', width: 3, label: 'g2: shift' }),
  widget: ({ phi, d, order }) => {
    const P12 = cp(PZ(phi * DEG, ...v2r(rv(phi * DEG, d)))), P21 = PZ(phi * DEG, d[0], d[1]);
    const cards = [cmCard(P12, P21, 'g1 g2', 'g2 g1'), cmCard(P21, P12, 'g1 g2', 'g2 g1'), cmCard(P12, P12, 'both', ''), cmCard(P21, P21, 'both', '')];
    return { k: 'choice', options: order.map((k) => cards[k]!) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ phi, d }) => [truthFrame(cp(PZ(phi * DEG, ...v2r(rv(phi * DEG, d)))), 'g1 g2'), truthFrame(PZ(phi * DEG, d[0], d[1]), 'g2 g1')],
  hints: ({ phi, d }) => [
    [note([2.6, 2.4], 'do they agree?', 16)],
    [note([2.6, 1.95], 'rightmost acts first', 15)],
    [fr(PZ(phi * DEG, d[0], d[1]), 'hint', 'turn, then shift', 0.8)],
    [nudge([0, 0], v2r(rv(phi * DEG, d)), 'g1 turns the shift')],
  ],
  misconceptions: [{ test: (k, { order }) => order[k]! >= 2, hint: () => [note([2.6, -2.4], 'they usually differ', 15)] }],
}));

// ═════════════ rigid.se3-is-rigid ═════════════
const VR = cam(6.2, [0.6, 0.6, 0.8]);
const OFFS: readonly [V3, number][] = [[[1, 2, 2], 3], [[2, 1, 2], 3], [[0, 1.5, 2], 2.5], [[2, 0, 1.5], 2.5], [[1.2, 1.6, 0], 2], [[1.6, 0, 1.2], 2]];
P.push(defineProbe<{ p1: V3; off: V3; d: number; yaw: number; tilt: number; t: V3 }, number>({
  id: 'rigid.se3-is-rigid/distance', concept: 'rigid.se3-is-rigid', pattern: 'set-value', prompt: 'How far apart are the moved points?', difficulty: 1,
  generate: (r) => { const [off, d] = r.pick(OFFS); return { p1: [r.int(-1, 0), r.int(-1, 0), 0.3], off, d, yaw: r.pick([60, 120, -90]), tilt: r.pick([30, -45, 60]), t: [r.int(1, 2), r.int(-1, 1), r.pick([0.5, 1])] }; },
  scene: ({ p1, off, d, yaw, tilt, t }) => {
    const g = homog(mul(rotZ(yaw * DEG), rotX(tilt * DEG)), t), p2 = ad3(p1, off);
    return scene3([
      { k: 'floor', size: 6, step: 0.5 },
      f3(I4, 'fixed', 'A', 0.6), f3(g, 'given', 'g', 0.8),
      { k: 'point3', at: p1, role: 'given', size: 0.08, label: 'p1' }, { k: 'point3', at: p2, role: 'given', size: 0.08, label: 'p2' },
      { k: 'segment3', a: p1, b: p2, role: 'accent', width: 3 },
      t3(ad3(sc3(ad3(p1, p2), 0.5), [0, 0, 0.25]), `${n(d)} apart`, 'accent'),
      hudT(VR, -0.9, 0.9, 'both carried by g'),
    ], VR);
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ d }) => d,
  reveal: ({ p1, off, yaw, tilt, t, d }) => { const g = homog(mul(rotZ(yaw * DEG), rotX(tilt * DEG)), t); const a = cl3(applySE3(g, p1)), b = cl3(applySE3(g, ad3(p1, off))); return [{ k: 'segment3', a, b, role: 'truth', width: 3, label: `still ${n(d)}` }]; },
  hints: ({ p1, off, yaw, tilt, t }) => {
    const g = homog(mul(rotZ(yaw * DEG), rotX(tilt * DEG)), t);
    return [
      [ring3(p1, 0.2), ring3(ad3(p1, off), 0.2)],
      [hudT(VR, 0.35, 0.9, 'both shift equally', 'hint')],
      [hudT(VR, 0.35, 0.78, 'turning keeps lengths', 'hint')],
      [{ k: 'point3', at: cl3(applySE3(g, p1)), role: 'hint', size: 0.07 }, { k: 'point3', at: cl3(applySE3(g, ad3(p1, off))), role: 'hint', size: 0.07 }, { k: 'segment3', a: cl3(applySE3(g, p1)), b: cl3(applySE3(g, ad3(p1, off))), role: 'hint', dash: true }],
    ];
  },
  misconceptions: [{ test: (x, { d }) => Math.abs(x - d) > 0.2, hint: () => [hudT(VR, 0.35, 0.66, 'g never stretches', 'hint')] }],
}));

const F_PTS: V2[] = ([[0, 0], [0.35, 0], [0.35, 0.65], [0.9, 0.65], [0.9, 0.95], [0.35, 0.95], [0.35, 1.3], [1.1, 1.3], [1.1, 1.6], [0, 1.6]] as V2[]).map(([x, y]) => [x - 0.55, y - 0.8]);
type IKind = 'rigid' | 'mirror' | 'stretch' | 'shear' | 'shrink';
const fImage = (k: IKind, t: number): V2[] => F_PTS.map(([x, y]) => {
  const q: V2 = k === 'mirror' ? [-x, y] : k === 'stretch' ? [1.6 * x, y] : k === 'shear' ? [x + 0.6 * y, y] : k === 'shrink' ? [0.55 * x, 0.55 * y] : [x, y];
  return rv(t, q);
});
P.push(defineProbe<{ kinds: IKind[]; ts: number[] }, number[]>({
  id: 'rigid.se3-is-rigid/pick-images', concept: 'rigid.se3-is-rigid', pattern: 'pick-picture', prompt: 'Pick every image a rigid g makes.', difficulty: 2,
  generate: (r) => { const k = r.pick([1, 2, 2]); const kinds = r.shuffle([...Array.from({ length: k }, () => 'rigid' as IKind), ...r.shuffle(['mirror', 'stretch', 'shear', 'shrink'] as IKind[]).slice(0, 4 - k)]); return { kinds, ts: kinds.map(() => r.pick([30, 90, 150, -60, 180, -120]) * DEG) }; },
  scene: () => scene2([-4.5, -2.6, 4.5, 2.6], { k: 'polyline', pts: F_PTS.map(([x, y]) => [x * 1.6 - 1.5, y * 1.6]), closed: true, fill: true, role: 'given', width: 2.5 }, txt([-1.5, -1.9], 'the body', 16)),
  widget: ({ kinds, ts }) => ({ k: 'pick', options: kinds.map((k, i) => scene2([-1.8, -1.4, 1.8, 1.4], { k: 'polyline', pts: fImage(k, ts[i]!), closed: true, fill: true, role: 'given', width: 2.5 })) }),
  truth: ({ kinds }) => kinds.map((k, i) => (k === 'rigid' ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([2.4, 0], kinds.map((k, i) => (k === 'rigid' ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), 26)],
  hints: ({ kinds }) => [
    [ring([-0.7, 0.95], 0.45), note([0.6, 1.6], 'long top bar', 15)],
    [note([2.4, 1.6], 'same size, hand', 15)],
    [note([2.4, 1.1], `${kinds.filter((k) => k === 'rigid').length} fit`, 16)],
    [{ k: 'polyline', pts: F_PTS.map(([x, y]) => [-x * 1.2 + 2.4, y * 1.2 - 0.8]), closed: true, role: 'hint', width: 2 }, note([2.4, -2.1], 'a mirror ✗', 15)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'mirror'), hint: () => [note([-1.5, 2.2], 'a mirror flips hand', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] !== 'rigid' && kinds[i] !== 'mirror'), hint: () => [note([-1.5, -2.35], 'lengths must stay', 15)] },
  ],
}));

const VX = cam(3.8, [0.15, 0.15, 0.25]);
const CROSS_PAIRS: readonly [V3, V3][] = [[[1, 0, 0], [0, 1, 0]], [[0, 1, 0], [0, 0, 1]], [[0, 0, 1], [1, 0, 0]], [[0, 1, 0], [1, 0, 0]], [[1, 0, 0], [1, 1, 0]]];
P.push(defineProbe<{ t: { ax: Ax; d: number }; v: V3; w: V3 }, V3>({
  id: 'rigid.se3-is-rigid/cross-carried', concept: 'rigid.se3-is-rigid', pattern: 'place-point', prompt: 'Where is the tip of g∗(v × w)?', difficulty: 3,
  generate: (r) => until(r, (r) => { const [v, w] = r.pick(CROSS_PAIRS); return { t: r.pick(TURNS), v, w }; }, ({ t, v, w }) => !near3(mulV(turnR(t), cross(v, w)), cross(v, w), 0.3) && !near3(mulV(turnR(t), v), v, 0.3) && !near3(mulV(turnR(t), w), w, 0.3)),
  scene: ({ t, v, w }) => {
    const R = turnR(t), gv = cl3(mulV(R, v)), gw = cl3(mulV(R, w));
    return scene3([
      { k: 'floor', size: 3, step: 0.5 },
      { k: 'arrow3', from: [0, 0, 0], to: v, role: 'fixed', width: 2, label: 'v' },
      { k: 'arrow3', from: [0, 0, 0], to: w, role: 'fixed', width: 2, label: 'w' },
      { k: 'arrow3', from: [0, 0, 0], to: cross(v, w), role: 'fixed', width: 2, label: 'v × w' },
      { k: 'arrow3', from: [0, 0, 0], to: gv, role: 'accent', width: 4, label: 'g∗v' },
      { k: 'arrow3', from: [0, 0, 0], to: gw, role: 'given', width: 4, label: 'g∗w' },
      hudT(VX, -0.9, 0.9, `g turns ${turnName(t)}`),
      hudT(VX, -0.9, 0.78, 'grey: before'),
    ], VX);
  },
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ t, v, w }) => cl3(cross(mulV(turnR(t), v), mulV(turnR(t), w))),
  reveal: ({ t, v, w }) => [{ k: 'arrow3', from: [0, 0, 0], to: cl3(cross(mulV(turnR(t), v), mulV(turnR(t), w))), role: 'truth', width: 4, label: 'g∗(v × w)' }],
  hints: ({ t, v, w }) => {
    const gv = cl3(mulV(turnR(t), v)), gw = cl3(mulV(turnR(t), w)), c = cross(gv, gw), cn = norm(c);
    return [
      [ring3(gv, 0.15), ring3(gw, 0.15)],
      [hudT(VX, 0.3, 0.9, 'g∗v × g∗w', 'hint')],
      [hudT(VX, 0.3, 0.78, '⊥ to both arrows', 'hint'), { k: 'axis3', point: [0, 0, 0], dir: v3(scale(c, 1 / cn)), length: 3.4, role: 'hint' }],
      [{ k: 'path3', pts: Array.from({ length: 11 }, (_, k) => v3(add(scale(gv, 0.55 * (1 - k / 10)), scale(gw, 0.55 * k / 10)))), role: 'hint' }, hudT(VX, 0.3, 0.66, 'curl g∗v into g∗w', 'hint')],
    ];
  },
  misconceptions: [
    { test: (s, { t, v, w }) => near3(s, sc3(cross(mulV(turnR(t), v), mulV(turnR(t), w)), -1), 0.25), hint: () => [hudT(VX, -0.9, 0.66, 'right-hand rule', 'hint')] },
    { test: (s, { v, w }) => near3(s, cross(v, w), 0.25), hint: () => [hudT(VX, -0.9, 0.66, 'g carries it too', 'hint')] },
  ],
}));

// ═════════════ rigid.rotation-about-line-pose ═════════════
const VL = cam(5.4, [0, 0.9, 0.6]);
const lineScene = (l1: number, h: number, th: number, extra: El3[] = []): Scene3 => scene3([
  { k: 'floor', size: 5, step: 0.5 },
  f3(I4, 'fixed', 'A', 0.7),
  { k: 'axis3', point: [0, l1, 0], dir: [0, 0, 1], length: 3.6, role: 'accent' },
  { k: 'segment3', a: [0, 0, 0], b: [0, l1, 0], role: 'fixed', dash: true },
  t3([0.12, l1 / 2, 0.1], `l1 = ${n(l1)}`, 'fixed'),
  { k: 'box3', g: homog(I3, [0.55, l1, h]), half: [0.55, 0.1, 0.06], role: 'fixed', opacity: 0.35 },
  f3(homog(I3, [0, l1, h]), 'given', 'B at θ = 0', 0.8),
  hudT(VL, -0.9, 0.9, `turn θ = ${deg(th)}`, 'accent'),
  hudT(VL, -0.9, 0.78, 'about dashed line'),
  ...extra,
], VL);
P.push(defineProbe<{ l1: number; h: number; th: number }, Mat>({
  id: 'rigid.rotation-about-line-pose/frame-after', concept: 'rigid.rotation-about-line-pose', pattern: 'place-frame', prompt: 'Where is frame B after the turn?', difficulty: 2,
  generate: (r) => ({ l1: r.pick([1, 1.5, 2]), h: r.pick([0.5, 1]), th: r.pick([90, -90, 180, 45, -45]) }),
  scene: ({ l1, h, th }) => lineScene(l1, h, th),
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ l1, h, th }) => homog(rotZ(th * DEG), [0, l1, h]),
  reveal: ({ l1, h, th }) => [f3(homog(rotZ(th * DEG), [0, l1, h]), 'truth', 'B', 0.8), { k: 'box3', g: homog(rotZ(th * DEG), add([0, l1, h], mulV(rotZ(th * DEG), [0.55, 0, 0]))), half: [0.55, 0.1, 0.06], role: 'truth', opacity: 0.3 }],
  hints: ({ l1, h, th }) => [
    [ring3([0, l1, h], 0.2), note3([0.2, l1, h - 0.35], 'on the axis')],
    [{ k: 'path3', pts: arc3([0, l1, h], [0, 0, 1], [0.8, 0, 0], th * DEG * 0.5), role: 'hint' }, note3(ad3([0, l1, h], mulV(rotZ(th * DEG * 0.5), [1.0, 0, 0])), 'x swings')],
    [hudT(VL, 0.35, 0.9, 'origin stays put', 'hint')],
    [{ k: 'arrow3', from: [0, l1, h], to: ad3([0, l1, h], mulV(rotZ(th * DEG), [0.8, 0, 0])), role: 'hint', width: 3, label: 'x_B ends here' }],
  ],
  misconceptions: [
    { test: (g, { l1, h, th }) => near3(transOf(g), mulV(rotZ(th * DEG), [0, l1, h]), 0.3), hint: () => [hudT(VL, 0.35, 0.78, 'axis is offset', 'hint')] },
    { test: (g, { l1, h }) => near3(transOf(g), [0, l1, h], 0.25) && nearR(g, I3), hint: ({ th }) => [hudT(VL, 0.35, 0.78, `now turn ${deg(th)}`, 'hint')] },
  ],
}));

P.push(defineProbe<{ l1: number; h: number; th: number; order: number[] }, number>({
  id: 'rigid.rotation-about-line-pose/where-origin', concept: 'rigid.rotation-about-line-pose', pattern: 'pick-picture', prompt: 'Where is B’s origin after the turn?', difficulty: 1,
  generate: (r) => ({ l1: r.pick([1, 1.5, 2]), h: r.pick([0.5, 1]), th: r.pick([90, -90, 180]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ l1, h, th }) => lineScene(l1, h, th),
  widget: ({ l1, h, th, order }) => {
    const o: V3 = [0, l1, h], c = [o, cl3(mulV(rotZ(th * DEG), o)), [0, 0, h] as V3, cl3(ad3(o, mulV(rotZ(th * DEG), [1.1, 0, 0])))];
    return { k: 'choice', options: order.map((k) => scene3([
      { k: 'floor', size: 5, step: 0.5 }, f3(I4, 'fixed', undefined, 0.5),
      { k: 'axis3', point: [0, l1, 0], dir: [0, 0, 1], length: 3, role: 'accent' },
      { k: 'point3', at: c[k]!, role: 'given', size: 0.12, label: 'B' },
      { k: 'segment3', a: c[k]!, b: [c[k]![0], c[k]![1], 0], role: 'fixed', dash: true },
      { k: 'point3', at: [c[k]![0], c[k]![1], 0], role: 'fixed', size: 0.05 },
    ], cam(5.2, [0, 0.6, 0.4]))) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ l1, h }) => [{ k: 'point3', at: [0, l1, h], role: 'truth', size: 0.1, label: 'stays' }],
  hints: ({ l1, h, th }) => [
    [ring3([0, l1, h], 0.22)],
    [hudT(VL, 0.35, 0.9, 'find the axis', 'hint')],
    [{ k: 'path3', pts: arc3([0, l1, h], [0, 0, 1], [1.1, 0, 0], th * DEG), role: 'hint' }, hudT(VL, 0.35, 0.78, 'off-axis points circle', 'hint')],
    [hudT(VL, 0.35, 0.66, 'radius 0: no circle', 'hint')],
  ],
  misconceptions: [{ test: (k, { order }) => order[k] === 1, hint: () => [hudT(VL, 0.35, 0.54, 'turn about line', 'hint')] }],
}));

const TOPC: V2 = [-2.3, 0];
P.push(defineProbe<{ phi: number }, number[]>({
  id: 'rigid.rotation-about-line-pose/sketch-x', concept: 'rigid.rotation-about-line-pose', pattern: 'sketch-curve', prompt: 'Sketch P’s x as θ runs once round.', difficulty: 3,
  generate: (r) => ({ phi: r.pick([0, 90, 180, 270]) }),
  scene: ({ phi }) => scene2([-4, -2.1, 6.9, 2.3],
    ...axes2(0, 6.7, -1.7, 1.9, 'θ', 'x'),
    ...ticks([[PI / 2, 'π/2'], [PI, 'π'], [(3 * PI) / 2, '3π/2'], [2 * PI, '2π']]),
    { k: 'text', at: [-0.3, 1], text: '1', size: 13, role: 'fixed' }, { k: 'text', at: [-0.35, -1], text: '−1', size: 13, role: 'fixed' },
    { k: 'segment', a: [0, 0], b: [2 * PI, 0], role: 'given', width: 4 }, txt([5.4, 0.3], 'B’s origin', 14),
    txt([-2.3, 1.95], 'top view', 15),
    { k: 'circle', c: TOPC, r: 1, role: 'fixed', dash: true },
    ...pin(TOPC, 1, 'accent'),
    { k: 'point', at: [TOPC[0] + Math.cos(phi * DEG), TOPC[1] + Math.sin(phi * DEG)], role: 'given', size: 7, label: 'P' },
    { k: 'arrow', from: [-3.7, -1.6], to: [-2.9, -1.6], role: 'fixed', label: 'x' }),
  widget: () => ({ k: 'sketch', from: 0, to: 2 * PI, samples: 33, yMin: -1.6, yMax: 1.6 }),
  truth: ({ phi }) => samples((t) => Math.cos(t + phi * DEG), 0, 2 * PI, 33),
  reveal: ({ phi }) => [{ k: 'curve', f: (t) => Math.cos(t + phi * DEG), from: 0, to: 2 * PI, role: 'truth', width: 3 }],
  hints: ({ phi }) => [
    [ring([TOPC[0] + Math.cos(phi * DEG), TOPC[1] + Math.sin(phi * DEG)], 0.3), { k: 'point', at: [0, clean(Math.cos(phi * DEG))], role: 'hint', size: 6, label: 'start' }],
    [note([3.2, 2.05], 'a circle → a wave', 15)],
    [{ k: 'segment', a: [0, 1], b: [2 * PI, 1], role: 'hint', dash: true }, { k: 'segment', a: [0, -1], b: [2 * PI, -1], role: 'hint', dash: true }],
    [...hdots([1, 2, 3].map((k) => [(k * PI) / 2, clean(Math.cos((k * PI) / 2 + phi * DEG))] as V2))],
  ],
  misconceptions: [{ test: (p) => rmsTo(p, () => 0, 0, 2 * PI) < 0.3, hint: () => [note([3.2, -1.95], 'P is off-axis', 15)] }],
}));

// Read one entry of g_ab(θ) = [R_z(θ) (0, l1, h); 0 1] from the top view: columns of R are B's axes, the last column is B's origin (it stays on the axis).
const ME_SLOTS: readonly [number, number][] = [[0, 0], [1, 0], [0, 1], [1, 1], [0, 0], [1, 0], [0, 1], [1, 1], [0, 3], [1, 3]];
const meG = (l1: number, th: number) => homog(rotZ(th * DEG), [0, l1, 0.5]);
const ME_Y = -1.6;   // A's origin drawn lower so the picture fills the panel
P.push(defineProbe<{ l1: number; th: number; slot: [number, number] }, number>({
  id: 'rigid.rotation-about-line-pose/matrix-entry', concept: 'rigid.rotation-about-line-pose', pattern: 'set-value', prompt: 'What number goes in the ? slot?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ l1: r.pick([1, 1.5, 2]), th: r.pick([90, -90, 180, 30, -30, 60, -60, 120, 150, -150]), slot: r.pick(ME_SLOTS) }),
    ({ l1, th, slot }) => { const x = meG(l1, th)[slot[0]]![slot[1]]!; return Math.abs(x * 2 - Math.round(x * 2)) < 1e-9 && (slot[1] === 3 || Math.abs(x) > 1e-9); }),
  scene: ({ l1, th, slot }) => {
    const rows = [0, 1, 2, 3].map((i) => [0, 1, 2, 3].map((j) => (i === slot[0] && j === slot[1] ? '?' : i === 3 ? (j === 3 ? '1' : '0') : '·')));
    return scene2(HMV,
      { k: 'grid', step: 1, role: 'fixed' },
      { k: 'polyline', pts: [[-7.4, 0.7], [-4.1, 0.7], [-4.1, 2.9], [-7.4, 2.9]], closed: true, fill: true, role: 'fixed', opacity: 0.25 },
      txt([-5.75, 3.2], 'g_ab(θ) =', 18), mx([-7.2, 2.15], rows, 'given', 30),
      txt([-5.75, 0.2], `θ = ${deg(th)}`, 22), txt([-5.75, -0.4], `l1 = ${n(l1)}`, 18), txt([-5.75, -1.0], 'top view', 14, 'fixed'),
      fr(PZ(0, 0, ME_Y), 'fixed', 'A', 1),
      { k: 'segment', a: [0, ME_Y], b: [0, ME_Y + l1], role: 'fixed', dash: true },
      fr(PZ(0, 0, ME_Y + l1), 'fixed', undefined, 1, true),
      ...pin([0, ME_Y + l1], th, 'accent'),
      fr(PZ(th * DEG, 0, ME_Y + l1), 'given', 'B(θ)', 1));
  },
  widget: () => ({ k: 'value', min: -2, max: 3, step: 0.5, display: 'slider', start: 3 }),
  truth: ({ l1, th, slot }) => clean(meG(l1, th)[slot[0]]![slot[1]]!),
  reveal: ({ l1, th }) => [{ k: 'matrix', at: [-7.2, -1.5], rows: meG(l1, th).map((r, i) => r.map((x, j) => (i === 2 && j === 3 ? 'h' : n(clean(x))))), role: 'truth', cell: 30 }],
  hints: ({ l1, th, slot }) => {
    const [i, j] = slot, o: V2 = [0, ME_Y + l1], ax: V2 = v2r(rv(th * DEG, j === 0 ? [1, 0] : [0, 1]));
    if (j === 3) return [
      [ring(o, 0.35)],
      [note([2.6, 3.1], 'column 4 = origin', 15)],
      [{ k: 'segment', a: [0, ME_Y], b: o, role: 'hint', width: 3 }, note([1.3, ME_Y + l1 / 2], 'origin stays put', 14)],
      [note([2.6, 2.6], `row ${i + 1}: its ${'xy'[i]}`, 15)],
    ];
    const tip: V2 = [ax[0], o[1] + ax[1]], foot: V2 = i === 0 ? [o[0] + ax[0], o[1]] : [o[0], o[1] + ax[1]];
    return [
      [ring(tip, 0.3)],
      [note([2.6, 3.1], `column ${j + 1} = ${'xy'[j]}_B`, 15)],
      [nudge(o, tip, `unit ${'xy'[j]}_B`)],
      [{ k: 'segment', a: o, b: foot, role: 'hint', width: 4 }, { k: 'segment', a: foot, b: tip, role: 'hint', dash: true }, note([2.6, 2.6], `row ${i + 1}: its ${'xy'[i]}`, 15)],
    ];
  },
  misconceptions: [
    { test: (x, { l1, th, slot }) => slot[1] === 3 && Math.abs(x - clean(mulV(rotZ(th * DEG), [0, l1, 0])[slot[0]]!)) < 1e-9 && Math.abs(x - (slot[0] === 1 ? l1 : 0)) > 1e-9, hint: () => [note([2.6, -3.0], 'origin is on the axis', 15)] },
    { test: (x, { l1, th, slot }) => slot[1] < 3 && Math.abs(x + clean(meG(l1, th)[slot[0]]![slot[1]]!)) < 1e-9 && Math.abs(x) > 1e-9, hint: () => [note([2.6, -3.0], 'check the sign', 15)] },
  ],
}));

// ═════════════ rigid.revolute-velocity ═════════════
const omegaTxt = (c: V2, w: number): El2 => ({ k: 'text', at: [c[0] - 0.55, c[1] + 0.55], text: `ω = ${w > 0 ? '+' : '−'}z`, size: 15, role: 'accent' });
P.push(defineProbe<{ q: V2; d: V2; w: number }, V2>({
  id: 'rigid.revolute-velocity/tip-arrow', concept: 'rigid.revolute-velocity', pattern: 'place-vector', prompt: 'Draw the tip’s velocity arrow.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ q: [r.int(-2, 2), r.int(-1, 1)] as V2, d: r.pick([[2, 0], [0, 2], [-2, 0], [2, 1], [-1, 2], [1, -2]] as V2[]), w: r.sign() }), ({ q, d, w }) => {
    const p: V2 = [q[0] + d[0], q[1] + d[1]], t: V2 = [p[0] - w * d[1], p[1] + w * d[0]];
    return Math.hypot(...q) >= 1 && [p, t].every((z) => Math.abs(z[0]) <= 4 && Math.abs(z[1]) <= 2.7);
  }),
  scene: ({ q, d, w }) => grid([-4.5, -3, 4.5, 3],
    fr(PZ(0, 0, 0), 'fixed', 'S', 0.8),
    { k: 'arm', pts: [q, [q[0] + d[0], q[1] + d[1]]], role: 'given', width: 12 },
    ...pin(q, w, 'accent'), omegaTxt(q, w),
    { k: 'text', at: [q[0] + d[0] + 0.35, q[1] + d[1] + 0.4], text: 'tip p', size: 15, role: 'given' },
    txt([-3.2, 2.6], 'unit turn rate', 15)),
  widget: ({ q, d }) => ({ k: 'vector', from: [q[0] + d[0], q[1] + d[1]], snap: 0.5 }),
  truth: ({ q, d, w }) => [q[0] + d[0] - w * d[1], q[1] + d[1] + w * d[0]],
  reveal: ({ q, d, w }) => [truthArrow([q[0] + d[0], q[1] + d[1]], [q[0] + d[0] - w * d[1], q[1] + d[1] + w * d[0]], 'ω × (p − q)')],
  hints: ({ q, d, w }) => {
    const p: V2 = [q[0] + d[0], q[1] + d[1]], a = Math.atan2(d[1], d[0]), L = Math.hypot(...d);
    return [
      [ring(q, 0.35), note([q[0], q[1] - 0.7], 'measure from q', 14)],
      [nudge(q, p, 'p − q')],
      [{ k: 'segment', a: [p[0] + d[1] * 0.8, p[1] - d[0] * 0.8], b: [p[0] - d[1] * 0.8, p[1] + d[0] * 0.8], role: 'hint', dash: true }, note([p[0] + 0.7, p[1] - 0.6], '⊥ to p − q', 14)],
      turnArrow(q, L, a - w * 0.35, a + w * 0.35, 'hint'),
    ];
  },
  misconceptions: [
    { test: (t, { q, d, w }) => { const p: V2 = [q[0] + d[0], q[1] + d[1]]; return near2(t, [p[0] - w * p[1], p[1] + w * p[0]], 0.3) && !(q[0] === 0 && q[1] === 0); }, hint: () => [note([2.8, -2.6], 'measure from q, not 0', 15)] },
    { test: (t, { q, d, w }) => near2(t, [q[0] + d[0] + w * d[1], q[1] + d[1] - w * d[0]], 0.3), hint: () => [note([2.8, -2.6], 'follow the ω arrow', 15)] },
  ],
}));

const VQ = cam(5.2, [0.5, 0.4, 0.8]);
const velCard = (v: V2, kind: number): Scene2 => {
  const s = [1, 1.9, -1, 0][kind]!, t: V2 = [v[0] * s, v[1] * s];
  return scene2([-3, -2, 3, 2], { k: 'point', at: [0, 0], role: 'given', size: 6, label: 'p' },
    { k: 'arrow', from: [0, 0], to: v, role: 'fixed', dash: true, width: 2 },
    kind === 3 ? { k: 'text', at: [0.6, -0.6], text: 'v = 0', size: 18, role: 'given' } : { k: 'arrow', from: [0, 0], to: t, role: 'given', width: 3.5 });
};
P.push(defineProbe<{ q0: V3; p: V3; s: number; order: number[] }, number>({
  id: 'rigid.revolute-velocity/slide-q', concept: 'rigid.revolute-velocity', pattern: 'pick-picture', prompt: 'q slides up the axis. Tip velocity now?', difficulty: 2,
  generate: (r) => ({ q0: [r.int(-1, 0), r.int(-1, 0), 0], p: [r.int(1, 2), r.int(0, 1), r.pick([0.8, 1.2])], s: r.pick([1.2, 1.6]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ q0, p, s }) => {
    const qa: V3 = [q0[0], q0[1], 0.3], qb: V3 = [q0[0], q0[1], 0.3 + s], foot: V3 = [q0[0], q0[1], p[2]];
    const v = cross([0, 0, 1], sub(p, qa)) as unknown as V3;
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'axis3', point: q0, dir: [0, 0, 1], length: 4.4, role: 'accent' },
      { k: 'arm3', joints: [foot, p], width: 0.025, role: 'fixed' },
      { k: 'point3', at: qa, role: 'given', size: 0.07, label: 'q' }, { k: 'point3', at: qb, role: 'accent', size: 0.08, label: 'q′' },
      { k: 'arrow3', from: up(qa, 0.1), to: up(qb, -0.12), role: 'accent', width: 2 },
      { k: 'arrow3', from: p, to: ad3(p, sc3(v, 0.6)), role: 'given', width: 3, label: 'v (with q)' },
      hudT(VQ, -0.9, 0.9, 'v = ω × (p − q)'),
    ], VQ);
  },
  widget: ({ q0, p, order }) => { const v = cross([0, 0, 1], sub(p, q0)), L = Math.hypot(v[0]!, v[1]!); const v2d: V2 = [(v[0]! / L) * 1.0, (v[1]! / L) * 1.0]; return { k: 'choice', options: order.map((k) => velCard(v2d, k)) }; },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ q0, p }) => { const v = cross([0, 0, 1], sub(p, q0)) as unknown as V3; return [{ k: 'arrow3', from: p, to: ad3(p, sc3(v, 0.6)), role: 'truth', width: 4, label: 'unchanged' }]; },
  hints: ({ q0, p, s }) => {
    const qb: V3 = [q0[0], q0[1], 0.3 + s];
    return [
      [ring3(qb, 0.15)],
      [{ k: 'arrow3', from: qb, to: p, role: 'hint', width: 2, label: 'p − q′' }],
      [hudT(VQ, 0.35, 0.9, 'p − q′ = p − q − Δω', 'hint')],
      [hudT(VQ, 0.35, 0.78, 'ω × ω = 0', 'hint')],
    ];
  },
  misconceptions: [{ test: (k, { order }) => order[k] !== 0, hint: () => [hudT(VQ, 0.35, 0.66, 'height never matters', 'hint')] }],
}));

P.push(defineProbe<{ q: V2; w: number; p1: V2; p2: V2 }, V2>({
  id: 'rigid.revolute-velocity/zero-point', concept: 'rigid.revolute-velocity', pattern: 'place-point', prompt: 'Which point of the plate stands still?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ q: [r.int(-2, 2), r.int(-1, 1)] as V2, w: r.sign(), p1: [r.int(-3, 3), r.int(-2, 2)] as V2, p2: [r.int(-3, 3), r.int(-2, 2)] as V2 }), ({ q, p1, p2 }) => {
    const a = sub(p1, q), b = sub(p2, q);
    return norm(a) >= 1 && norm(b) >= 1 && norm(a) <= 2.6 && norm(b) <= 2.6 && Math.abs(a[0]! * b[1]! - a[1]! * b[0]!) >= 1.5 && Math.hypot(p1[0] - p2[0], p1[1] - p2[1]) >= 1.5;
  }),
  scene: ({ q, w, p1, p2 }) => {
    const xs = [q[0], p1[0], p2[0]], ys = [q[1], p1[1], p2[1]];
    const x0 = Math.min(...xs) - 0.7, x1 = Math.max(...xs) + 0.7, y0 = Math.min(...ys) - 0.7, y1 = Math.max(...ys) + 0.7;
    const vel = (p: V2): V2 => [p[0] - 0.6 * w * (p[1] - q[1]), p[1] + 0.6 * w * (p[0] - q[0])];
    return grid([-4.8, -3.3, 4.8, 3.3],
      { k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, fill: true, role: 'fixed', opacity: 0.6 },
      { k: 'point', at: p1, role: 'given', size: 6 }, { k: 'arrow', from: p1, to: vel(p1), role: 'accent', width: 3 },
      { k: 'point', at: p2, role: 'given', size: 6 }, { k: 'arrow', from: p2, to: vel(p2), role: 'accent', width: 3 },
      txt([-3.3, 3.0], 'plate turning', 15));
  },
  widget: () => ({ k: 'point', start: [-4.2, -2.8], snap: 0.5 }),
  truth: ({ q }) => q,
  reveal: ({ q, w }) => [truthPoint(q, 'still'), ...pin(q, w, 'truth')],
  hints: ({ q, w, p1, p2 }) => {
    const perp = (p: V2): El2 => { const d = sub(p, q), u = scale(d, 1 / norm(d)); return { k: 'segment', a: [p[0] - u[0]! * 4, p[1] - u[1]! * 4], b: [p[0] + u[0]! * 1.5, p[1] + u[1]! * 1.5], role: 'hint', dash: true }; };
    void w;
    return [
      [ring(p1, 0.3), ring(p2, 0.3)],
      [note([2.8, 3.0], '⊥ to each v', 15)],
      [perp(p1)],
      [perp(p2)],
    ];
  },
  misconceptions: [{ test: (s, { p1, p2 }) => near2(s, [(p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2], 0.4), hint: () => [note([2.8, -3.0], 'follow the ⊥ lines', 15)] }],
}));

// ═════════════ rigid.prismatic-velocity ═════════════
const plate = (c: V2, w = 2.6, h = 1.6): El2 => ({ k: 'polyline', pts: [[c[0] - w / 2, c[1] - h / 2], [c[0] + w / 2, c[1] - h / 2], [c[0] + w / 2, c[1] + h / 2], [c[0] - w / 2, c[1] + h / 2]], closed: true, fill: true, role: 'fixed', opacity: 0.6 });
const rail = (through: V2, v: V2, L = 9): El2 => { const u = scale(v, 1 / norm(v)); return { k: 'segment', a: [through[0] - u[0]! * L, through[1] - u[1]! * L], b: [through[0] + u[0]! * L, through[1] + u[1]! * L], role: 'fixed', dash: true, width: 1.5 }; };
P.push(defineProbe<{ v: V2; c: V2; p1: V2; p2: V2 }, V2>({
  id: 'rigid.prismatic-velocity/second-point', concept: 'rigid.prismatic-velocity', pattern: 'place-vector', prompt: 'Draw the velocity at P2.', difficulty: 1,
  generate: (r) => until(r, (r) => { const c: V2 = [r.int(-1, 0), r.int(-1, 0)]; return { v: r.pick([[2, 0], [1, 1], [0, -2], [2, 1], [-1, 2], [1.5, 0]] as V2[]), c, p1: [c[0] - 1, c[1] + r.pick([-0.5, 0.5])] as V2, p2: [c[0] + 1, c[1] + r.pick([-0.5, 0.5])] as V2 }; },
    ({ v, p2 }) => Math.abs(p2[0] + v[0]) <= 4 && Math.abs(p2[1] + v[1]) <= 2.7),
  scene: ({ v, c, p1, p2 }) => grid([-4.5, -3, 4.5, 3],
    rail(c, v), plate(c),
    { k: 'point', at: p1, role: 'given', size: 6, label: 'P1' }, { k: 'arrow', from: p1, to: [p1[0] + v[0], p1[1] + v[1]], role: 'accent', width: 3, label: 'v' },
    { k: 'point', at: p2, role: 'given', size: 6, label: 'P2' }, txt([-3.2, 2.6], 'slides, no turn', 15)),
  widget: ({ p2 }) => ({ k: 'vector', from: p2, snap: 0.5 }),
  truth: ({ v, p2 }) => [p2[0] + v[0], p2[1] + v[1]],
  reveal: ({ v, p2 }) => [truthArrow(p2, [p2[0] + v[0], p2[1] + v[1]], 'same v')],
  hints: ({ v, c, p2 }) => [
    [ring(p2, 0.3)],
    [note([2.8, 2.6], 'all points alike', 15)],
    [{ ...rail(p2, v, 2.5), role: 'hint' as const }, note([p2[0] + 0.4, p2[1] - 0.6], 'along the rail', 14)],
    [note([2.8, 2.15], 'copy P1’s arrow', 15)],
  ],
  misconceptions: [
    { test: (t, { v, p2 }) => near2(t, [p2[0] - v[0], p2[1] - v[1]], 0.3), hint: () => [note([2.8, -2.6], 'same direction', 15)] },
    { test: (t, { v, p2 }) => Math.abs(norm(sub(t, p2)) - norm(v)) > 0.4 && Math.abs((t[0] - p2[0]) * v[1] - (t[1] - p2[1]) * v[0]) < 0.3, hint: () => [note([2.8, -2.6], 'same length', 15)] },
  ],
}));

P.push(defineProbe<{ v: V2; t: number; p0: V2 }, V2>({
  id: 'rigid.prismatic-velocity/after-t', concept: 'rigid.prismatic-velocity', pattern: 'place-point', prompt: 'Where is the dot after time t?', difficulty: 1,
  generate: (r) => until(r, (r) => ({ v: r.pick([[1, 0.5], [0.5, 1], [1, -0.5], [-1, 0.5], [1, 0], [0, 1]] as V2[]), t: r.pick([1.5, 2, 3]), p0: [r.int(-3, 0), r.int(-2, 0)] as V2 }),
    ({ v, t, p0 }) => Math.abs(p0[0] + v[0] * t) <= 4 && Math.abs(p0[1] + v[1] * t) <= 2.6),
  scene: ({ v, t, p0 }) => grid([-4.5, -3, 4.5, 3],
    rail(p0, v), plate(p0, 1.4, 1),
    { k: 'point', at: p0, role: 'accent', size: 7, label: 'dot' },
    { k: 'arrow', from: p0, to: [p0[0] + v[0], p0[1] + v[1]], role: 'given', width: 3, label: `v = ${fv(v)}` },
    txt([2.8, 2.6], `t = ${n(t)}`, 22)),
  widget: ({ p0 }) => ({ k: 'point', start: p0, snap: 0.25 }),
  tolerance: 0.15,
  truth: ({ v, t, p0 }) => [p0[0] + v[0] * t, p0[1] + v[1] * t],
  reveal: ({ v, t, p0 }) => [truthPoint([p0[0] + v[0] * t, p0[1] + v[1] * t], 'p + v t'), { k: 'body', pose: PZ(0, p0[0] + v[0] * t, p0[1] + v[1] * t), shape: [[-0.7, -0.5], [0.7, -0.5], [0.7, 0.5], [-0.7, 0.5]], role: 'truth', opacity: 0.4 }],
  hints: ({ v, t, p0 }) => [
    [ring(p0, 0.3)],
    [note([2.8, 2.0], 'move along v', 15)],
    [{ k: 'segment', a: p0, b: [p0[0] + v[0] * (t + 1), p0[1] + v[1] * (t + 1)], role: 'hint', width: 3 }, note([-3, -2.6], 'on this line', 15)],
    hdots(Array.from({ length: Math.floor(t) }, (_, k) => [p0[0] + v[0] * (k + 1), p0[1] + v[1] * (k + 1)] as V2)),
  ],
  misconceptions: [{ test: (s, { v, p0, t }) => t !== 1 && near2(s, [p0[0] + v[0], p0[1] + v[1]], 0.15), hint: ({ t }) => [note([2.8, -2.6], `${n(t)} lots of v`, 15)] }],
}));

const genM = (k: number, v: V3): (number | string)[][] => k === 0 ? [[0, 0, 0, v[0]], [0, 0, 0, v[1]], [0, 0, 0, v[2]], [0, 0, 0, 0]]
  : k === 1 ? [[1, 0, 0, v[0]], [0, 1, 0, v[1]], [0, 0, 1, v[2]], [0, 0, 0, 1]]
    : k === 2 ? [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [v[0], v[1], v[2], 0]]
      : [[0, -v[2], v[1], 0], [v[2], 0, -v[0], 0], [-v[1], v[0], 0, 0], [0, 0, 0, 0]];
P.push(defineProbe<{ v: V3; order: number[] }, number>({
  id: 'rigid.prismatic-velocity/generator', concept: 'rigid.prismatic-velocity', pattern: 'pick-picture', prompt: 'Which 4×4 matrix generates this slide?', difficulty: 3,
  generate: (r) => ({ v: r.pick([[1, 2, 0], [2, -1, 0], [1, 0, 2], [0, 1, -1], [2, 1, 1]] as V3[]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ v }) => {
    const d: V2 = [v[0] * 0.6, v[1] * 0.6 + v[2] * 0.25];
    return scene2([-4.5, -2.6, 4.5, 2.6],
      rail([-2, -1], d), ...[0, 1, 2].map((k): El2 => ({ k: 'body', pose: PZ(0, -2 + d[0] * k, -1 + d[1] * k), shape: CARD, role: k === 2 ? 'given' : 'fixed', opacity: k === 2 ? 1 : 0.4 })),
      { k: 'arrow', from: [-2, -1], to: [-2 + d[0], -1 + d[1]], role: 'accent', width: 3, label: 'v' },
      txt([2.6, 2.1], `v = ${fv(v)}`, 20), txt([2.6, 1.5], 'q̇ = ξ̂ q̄', 22));
  },
  widget: ({ v, order }) => ({ k: 'choice', options: order.map((k) => scene2([-2, -1.5, 2, 1.5], mx([-1.15, 0.95], genM(k, v), 'given', 28))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ v }) => [{ k: 'matrix', at: [1.4, 0.9], rows: genM(0, v).map((r) => r.map((x) => (typeof x === 'number' ? n(x) : x))), role: 'truth', cell: 26 }],
  hints: () => [
    [note([2.6, 0.9], 'velocity = ξ̂ q̄', 15)],
    [note([2.6, 0.45], 'same v everywhere', 15)],
    [note([2.6, 0.0], 'q̄ ends in 1', 15)],
    [note([2.6, -0.45], 'only last column', 15)],
  ],
  misconceptions: [{ test: (k, { order }) => order[k] === 1, hint: () => [note([2.6, -1.0], 'motion, not rate', 15)] }],
}));

// ═════════════ rigid.twist ═════════════
const twRows = (w: number, v: V2): (number | string)[][] => [[0, -w, 0, v[0]], [w, 0, 0, v[1]], [0, 0, 0, 0], [0, 0, 0, 0]];
P.push(defineProbe<{ w: number; v: V2; p: V2 }, V2>({
  id: 'rigid.twist/point-velocity', concept: 'rigid.twist', pattern: 'place-vector', prompt: 'Draw the velocity ξ̂ gives the point.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ w: r.sign(), v: [r.int(-2, 2), r.int(-2, 2)] as V2, p: [r.int(-2, 2), r.int(-2, 2)] as V2 }), ({ w, v, p }) => {
    const u: V2 = [-w * p[1] + v[0], w * p[0] + v[1]], t: V2 = [p[0] + u[0], p[1] + u[1]];
    return Math.hypot(...p) >= 1 && norm(v) >= 1 && norm(u) >= 1 && norm(u) <= 3 && t[0] >= -3 && t[0] <= 4 && Math.abs(t[1]) <= 3;
  }),
  scene: ({ w, v, p }) => scene2(HMV,
    { k: 'grid', step: 1, role: 'fixed' },
    { k: 'polyline', pts: [[-7.4, 0.7], [-4.1, 0.7], [-4.1, 2.9], [-7.4, 2.9]], closed: true, fill: true, role: 'fixed', opacity: 0.25 },
    txt([-5.75, 2.55], 'ξ̂ =', 20), mx([-7.2, 2.15], twRows(w, v), 'given', 30),
    fr(PZ(0, 0, 0), 'fixed', 'A', 0.8),
    { k: 'point', at: p, role: 'accent', size: 7, label: 'p' }),
  widget: ({ p }) => ({ k: 'vector', from: p, snap: 0.5 }),
  truth: ({ w, v, p }) => [p[0] - w * p[1] + v[0], p[1] + w * p[0] + v[1]],
  reveal: ({ w, v, p }) => [truthArrow(p, [p[0] - w * p[1] + v[0], p[1] + w * p[0] + v[1]], 'ω̂p + v')],
  hints: ({ w, v, p }) => [
    [ring(p, 0.3), note([-5.75, -1.4], 'ξ̂ times (p, 1)', 15)],
    [note([-5.75, -1.9], 'ω̂ p + v', 17)],
    [{ k: 'arrow', from: p, to: [p[0] + v[0], p[1] + v[1]], role: 'hint', width: 2.5, label: 'v' }],
    [{ k: 'arrow', from: p, to: [p[0] - w * p[1], p[1] + w * p[0]], role: 'hint', width: 2.5, label: 'ω̂ p' }],
  ],
  misconceptions: [
    { test: (t, { v, p }) => near2(t, [p[0] + v[0], p[1] + v[1]], 0.3), hint: () => [note([-5.75, -2.5], 'add the turn: ω̂ p', 15)] },
    { test: (t, { w, p }) => near2(t, [p[0] - w * p[1], p[1] + w * p[0]], 0.3), hint: () => [note([-5.75, -2.5], 'add the v column', 15)] },
  ],
}));

P.push(defineProbe<{ q: V2; w: number }, V2>({
  id: 'rigid.twist/set-v', concept: 'rigid.twist', pattern: 'place-vector', prompt: 'Draw v so ξ spins about q.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ q: [r.int(-2, 2), r.int(-2, 2)] as V2, w: r.sign() }), ({ q }) => Math.hypot(...q) >= 1 && Math.hypot(...q) <= 2.3),
  scene: ({ q, w }) => grid([-4.5, -3, 4.5, 3],
    fr(PZ(0, 0, 0), 'fixed', 'A', 0.8), ...pin(q, w, 'accent'), omegaTxt(q, w),
    { k: 'text', at: [q[0] + 0.4, q[1] - 0.45], text: 'q', size: 16, role: 'accent' },
    txt([-3.0, 2.6], 'ξ = (v, ω)', 20)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ q, w }) => [w * q[1], -w * q[0]],
  reveal: ({ q, w }) => [truthArrow([0, 0], [w * q[1], -w * q[0]], 'v = −ω × q')],
  hints: ({ q, w }) => [
    [ring([0, 0], 0.3), note([q[0] > 0 ? -1.4 : 1.4, q[1] > 0 ? -0.5 : 0.5], 'the point at 0', 14)],
    [note([2.8, 2.6], 'v = its velocity', 15)],
    [{ k: 'circle', c: q, r: Math.hypot(...q), role: 'hint' }, note([2.8, 2.15], 'it circles q', 15)],
    [{ k: 'segment', a: q, b: [0, 0], role: 'hint', dash: true }, note([q[0] / 2 + 0.5, q[1] / 2 + 0.3], '⊥ to this', 14), ...turnArrow(q, Math.hypot(...q), Math.atan2(-q[1], -q[0]) - w * 0.3, Math.atan2(-q[1], -q[0]) + w * 0.3, 'hint')],
  ],
  misconceptions: [
    { test: (t, { q }) => near2(t, q, 0.3), hint: () => [note([2.8, -2.6], 'v is ⊥ to q', 15)] },
    { test: (t, { q, w }) => near2(t, [-w * q[1], w * q[0]], 0.3), hint: () => [note([2.8, -2.6], 'sign: −ω × q', 15)] },
  ],
}));

const twMat = (k: number, d: V2, q: V2): (number | string)[][] => k === 0 ? twRows(0, d) : k === 1 ? twRows(1, [q[1], -q[0]]) : k === 2 ? twRows(1, [0, 0]) : twRows(1, [-q[1], q[0]]);
P.push(defineProbe<{ kind: 0 | 1; d: V2; q: V2; order: number[] }, number>({
  id: 'rigid.twist/slide-or-turn', concept: 'rigid.twist', pattern: 'pick-picture', prompt: 'Which matrix generates this motion?', difficulty: 3,
  generate: (r) => ({ kind: r.pick([0, 1] as const), d: r.pick([[2, 0], [1, 1], [0, 2], [2, -1]] as V2[]), q: until(r, (r) => [r.int(-2, 2), r.int(-1, 1)] as V2, (q) => q[0] !== 0 && q[1] !== 0), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ kind, d, q }) => {
    const els: El2[] = [{ k: 'grid', step: 1, role: 'fixed' }, fr(PZ(0, 0, 0), 'fixed', 'A', 0.7)];
    const base = PZ(0, q[0] + 1.6, q[1]);
    if (kind === 0) els.push(...[0, 1, 2].map((k): El2 => ({ k: 'body', pose: PZ(0, -2.4 + d[0] * 0.7 * k, -1.4 + d[1] * 0.7 * k), shape: CARD, role: k === 2 ? 'given' : 'fixed', opacity: k === 2 ? 1 : 0.4 })), { k: 'arrow', from: [-2.4, -1.4], to: [-2.4 + d[0] * 1.4, -1.4 + d[1] * 1.4], role: 'accent', dash: true, label: 'slides' });
    else els.push(...[0, 1, 2].map((k): El2 => ({ k: 'body', pose: turnAbout(q, (k * PI) / 4, base), shape: CARD, role: k === 2 ? 'given' : 'fixed', opacity: k === 2 ? 1 : 0.4 })), ...pin(q, 1, 'accent'), { k: 'text', at: [q[0] + 0.35, q[1] - 0.45], text: `q = ${fv(q)}`, size: 14, role: 'accent' });
    return scene2([-4.5, -2.8, 4.5, 2.8], ...els);
  },
  widget: ({ d, q, order }) => ({ k: 'choice', options: order.map((k) => scene2([-2, -1.5, 2, 1.5], mx([-1.2, 0.95], twMat(k, d, q), 'given', 28))) }),
  truth: ({ kind, order }) => order.indexOf(kind === 0 ? 0 : 1),
  reveal: ({ kind, d, q }) => [{ k: 'matrix', at: [1.8, 2.5], rows: twMat(kind === 0 ? 0 : 1, d, q).map((r) => r.map((x) => (typeof x === 'number' ? n(x) : x))), role: 'truth', cell: 26 }],
  hints: ({ kind }) => [
    [note([2.8, 2.4], 'turning or sliding?', 15)],
    [note([2.8, 1.95], 'turning ↔ ω̂ ≠ 0', 15)],
    [note([2.8, 1.5], kind === 0 ? 'so ω = 0' : 'axis through q', 15)],
    [note([2.8, 1.05], kind === 0 ? 'v = slide direction' : 'v = −ω × q', 15)],
  ],
  misconceptions: [
    { test: (k, { order }) => order[k] === 3, hint: () => [note([2.8, -2.4], 'sign: −ω × q', 15)] },
    { test: (k, { order }) => order[k] === 2, hint: () => [note([2.8, -2.4], 'axis not at 0', 15)] },
  ],
}));

// ═════════════ rigid.twist-coordinates ═════════════
const xiHat = (v: V3, w: V3): (number | string)[][] => [[0, -w[2], w[1], v[0]], [w[2], 0, -w[0], v[1]], [-w[1], w[0], 0, v[2]], [0, 0, 0, 0]];
const HAT_T = [['0', '−ω₃', 'ω₂'], ['ω₃', '0', '−ω₁'], ['−ω₂', 'ω₁', '0']];
const sixCard = (v: readonly (number | string)[], w: readonly (number | string)[]): Scene2 => scene2([-2, -1.5, 2, 1.5], mx([-1.3, 0.75], [['v:', ...v], ['ω:', ...w]], 'given', 34));
const OMS: readonly V3[] = [[0, 1, 2], [2, 0, 1], [1, 2, 0], [0, 2, 1], [1, 0, 2], [2, 1, 0]];
P.push(defineProbe<{ v: V3; w: V3; opts: number[]; answer: number }, number>({
  id: 'rigid.twist-coordinates/read-six', concept: 'rigid.twist-coordinates', pattern: 'pick-picture', prompt: 'Which six numbers are this twist?', difficulty: 2,
  generate: (r) => {
    const w = r.pick(OMS).map((x) => x * r.sign()) as unknown as V3;
    const v = until(r, (r) => [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)] as V3, (v) => norm(v) >= 1 && v.join() !== w.join());
    const { options, answer } = shuffled(r, 0, [1, 2, 3]);
    return { v, w, opts: options, answer };
  },
  scene: ({ v, w }) => scene2([-4.5, -2.6, 4.5, 2.6], txt([-3.0, 2.2], 'ξ̂ =', 22), mx([-3.6, 1.7], xiHat(v, w), 'given', 36)),
  widget: ({ v, w, opts }) => ({ k: 'choice', options: opts.map((k) => k === 0 ? sixCard(v, w) : k === 1 ? sixCard(w, v) : k === 2 ? sixCard(v, w.map((x) => -x)) : sixCard(v, [w[2], w[0], w[1]])) }),
  truth: ({ opts }) => opts.indexOf(0),
  reveal: ({ v, w }) => [truthText([2.4, -1.8], `v = ${fv(v)} · ω = ${fv(w)}`, 18)],
  hints: ({ w }) => [
    [note([2.4, 2.2], 'v: last column', 16)],
    [note([2.4, 1.75], 'ω: from the ω̂ block', 15)],
    [{ k: 'matrix', at: [1.3, 1.3], rows: HAT_T, role: 'hint', cell: 30 }],
    [note([2.4, -1.2], `ω₁ = ${n(w[0])} (row 3)`, 16)],
  ],
  misconceptions: [
    { test: (k, { opts }) => opts[k] === 2, hint: () => [note([-2.5, -2.2], 'ω₁ is entry (3,2)', 15)] },
    { test: (k, { opts }) => opts[k] === 1, hint: () => [note([-2.5, -2.2], 'v comes first', 15)] },
  ],
}));

const SLOTS: readonly [number, number, string][] = [[0, 1, '−ω₃'], [0, 2, 'ω₂'], [1, 0, 'ω₃'], [1, 2, '−ω₁'], [2, 0, '−ω₂'], [2, 1, 'ω₁'], [0, 3, 'v₁'], [1, 3, 'v₂'], [2, 3, 'v₃']];
P.push(defineProbe<{ v: V3; w: V3; slot: number }, number>({
  id: 'rigid.twist-coordinates/fill-slot', concept: 'rigid.twist-coordinates', pattern: 'set-value', prompt: 'What number goes in the ? slot?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ v: [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)] as V3, w: [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)] as V3, slot: r.int(0, 8) }), ({ v, w, slot }) => {
    const [i, j] = SLOTS[slot]!; return xiHat(v, w)[i]![j] !== 0 && norm(w) >= 1;
  }),
  scene: ({ v, w, slot }) => {
    const [i, j] = SLOTS[slot]!, rows = xiHat(v, w).map((r, a) => r.map((x, b) => (a === i && b === j ? '?' : x)));
    return scene2([-4.5, -2.6, 4.5, 2.6], txt([-2.5, 2.2], 'ξ̂ =', 22), mx([-3.4, 1.7], rows, 'given', 36),
      txt([2.6, 1.6], `v = ${fv(v)}`, 20), txt([2.6, 1.0], `ω = ${fv(w)}`, 20));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 1, display: 'slider', start: -3 }),
  truth: ({ v, w, slot }) => { const [i, j] = SLOTS[slot]!; return xiHat(v, w)[i]![j] as number; },
  reveal: ({ v, w, slot }) => { const [i, j, s] = SLOTS[slot]!; return [truthText([2.6, -1.6], `? = ${s} = ${n(xiHat(v, w)[i]![j] as number)}`, 22)]; },
  hints: ({ slot }) => [
    [note([2.6, 0.3], SLOTS[slot]![1] === 3 ? 'in the v column' : 'in the ω̂ block', 15)],
    [note([2.6, -0.15], SLOTS[slot]![1] === 3 ? 'copy v straight in' : 'ω̂ is skew', 15)],
    [{ k: 'matrix', at: [-3.4, -0.6], rows: [[...HAT_T[0]!, 'v₁'], [...HAT_T[1]!, 'v₂'], [...HAT_T[2]!, 'v₃']], role: 'hint', cell: 30 }],
    [note([2.6, -0.65], `? = ${SLOTS[slot]![2]}`, 18)],
  ],
  misconceptions: [{ test: (x, { v, w, slot }) => { const [i, j] = SLOTS[slot]!; return j < 3 && x === -(xiHat(v, w)[i]![j] as number); }, hint: () => [note([2.6, -2.2], 'mind the sign', 15)] }],
}));

const zeroCard = (k: 0 | 1 | 2): Scene2 => scene2([-2, -1.5, 2, 1.5], mx([-1.3, 0.75], k === 0 ? [['v:', '∗', '∗', '∗'], ['ω:', 0, 0, 0]] : k === 1 ? [['v:', 0, 0, 0], ['ω:', '∗', '∗', '∗']] : [['v:', '∗', '∗', '∗'], ['ω:', '∗', '∗', '∗']], 'given', 34));
P.push(defineProbe<{ kind: 0 | 1 | 2; d: V2; q: V2 }, number>({
  id: 'rigid.twist-coordinates/zero-block', concept: 'rigid.twist-coordinates', pattern: 'pick-picture', prompt: 'Which block of ξ is zero here?', difficulty: 2,
  generate: (r) => ({ kind: r.pick([0, 1, 2] as const), d: r.pick([[2, 0], [1, 1], [0, 2], [2, -1]] as V2[]), q: r.pick([[1.5, 1], [-1.5, 1], [1.5, -1], [2, 0]] as V2[]) }),
  scene: ({ kind, d, q }) => {
    const els: El2[] = [{ k: 'grid', step: 1, role: 'fixed' }, fr(PZ(0, 0, 0), 'fixed', 'A', 0.7)];
    if (kind === 0) els.push(...[0, 1, 2].map((k): El2 => ({ k: 'body', pose: PZ(0, -2.4 + d[0] * 0.7 * k, -1.2 + d[1] * 0.7 * k), shape: CARD, role: k === 2 ? 'given' : 'fixed', opacity: k === 2 ? 1 : 0.4 })), { k: 'arrow', from: [-2.4, -1.2], to: [-2.4 + d[0] * 1.4, -1.2 + d[1] * 1.4], role: 'accent', dash: true, label: 'slides' });
    else { const c: V2 = kind === 1 ? [0, 0] : q; els.push(...[0, 1, 2].map((k): El2 => ({ k: 'body', pose: turnAbout(c, (k * PI) / 4, PZ(0, c[0] + 1.6, c[1])), shape: CARD, role: k === 2 ? 'given' : 'fixed', opacity: k === 2 ? 1 : 0.4 })), ...pin(c, 1, 'accent')); }
    return scene2([-4.5, -2.8, 4.5, 2.8], ...els);
  },
  widget: () => ({ k: 'choice', options: [zeroCard(0), zeroCard(1), zeroCard(2)] }),
  truth: ({ kind }) => kind,
  reveal: ({ kind }) => [truthText([2.8, -2.3], ['ω = 0', 'v = 0', 'neither'][kind]!, 22)],
  hints: ({ kind, d, q }) => [
    [ring([0, 0], 0.4), note([2.8, 2.4], 'watch the origin', 15)],
    [note([2.8, 1.95], 'v: speed of origin', 15)],
    [note([2.8, 1.5], 'ω: turning rate', 15)],
    [kind === 0 ? nudge([0, 0], [d[0] * 0.7, d[1] * 0.7], 'origin moves') : kind === 1 ? note([0.9, -0.6], 'origin still', 15) : { k: 'arc', c: q, r: Math.hypot(...q), a0: Math.atan2(-q[1], -q[0]) - 0.6, a1: Math.atan2(-q[1], -q[0]) + 0.6, role: 'hint', label: 'origin moves' }],
  ],
  misconceptions: [{ test: (k, { kind }) => kind === 2 && k === 1, hint: () => [note([2.8, -1.8], 'axis off origin', 15)] }],
}));

// ═════════════ rigid.conjugate-twist-trick ═════════════
P.push(defineProbe<{ v: V2; w: number }, V2>({
  id: 'rigid.conjugate-twist-trick/axis-point', concept: 'rigid.conjugate-twist-trick', pattern: 'place-point', prompt: 'Drag the new origin onto the axis.', difficulty: 3,
  generate: (r) => ({ v: r.pick([[2, 0], [0, 2], [-2, 0], [0, -2], [1, 1], [-1, 1], [1, -1], [2, 1], [-1, -2]] as V2[]), w: r.sign() }),
  scene: ({ v, w }) => grid([-4.5, -3, 4.5, 3],
    fr(PZ(0, 0, 0), 'fixed', 'A', 0.8),
    { k: 'arrow', from: [0, 0], to: v, role: 'accent', width: 3.5, label: 'v' },
    txt([-3.1, 2.6], `v = ${fv(v)}`, 20), txt([-3.1, 2.0], `ω = ${w > 0 ? '+' : '−'}z (unit)`, 18), ...pin([-1.45, 2.05], w, 'accent'),
    txt([2.9, 2.6], 'axis ⊥ page', 15)),
  widget: () => ({ k: 'point', start: [3.5, -2.5], snap: 0.5 }),
  truth: ({ v, w }) => c2([-w * v[1], w * v[0]]),
  reveal: ({ v, w }) => { const q = c2([-w * v[1], w * v[0]]); return [truthPoint(q, 'q = ω × v'), ...pin(q, w, 'truth')]; },
  hints: ({ v, w }) => {
    const L = norm(v), u: V2 = [-v[1] / L, v[0] / L], b: V2 = [-v[0] / L, -v[1] / L];
    // both points at distance |v| on the line ⊥ v: the origin circles each one, but only one turn (sense of ω) carries it along v
    const swing = (c: V2): El2[] => { const a0 = Math.atan2(-c[1], -c[0]); return turnArrow(c, L, a0, a0 + w * 0.7, 'hint'); };
    return [
      [ring([0, 0], 0.35), note([-3.1, 1.35], 'origin moves at v', 15)],
      [note([2.9, 2.1], 'origin circles axis', 15)],
      [{ k: 'segment', a: [-u[0] * 3, -u[1] * 3], b: [u[0] * 3, u[1] * 3], role: 'hint', dash: true }, note([b[0] * 1.2, b[1] * 1.2 - 0.35], 'axis on here', 14),
        ...hdots([c2([u[0] * L, u[1] * L]), c2([-u[0] * L, -u[1] * L])]), note([2.9, 1.6], `distance |v| = ${n(clean(L))}`, 15)],
      [...swing(c2([u[0] * L, u[1] * L])), ...swing(c2([-u[0] * L, -u[1] * L])), note([2.9, 1.15], 'which follows v?', 15)],
    ];
  },
  misconceptions: [
    { test: (s, { v, w }) => near2(s, [w * v[1], -w * v[0]], 0.3), hint: () => [note([2.9, -2.6], 'wrong side: check ω', 15)] },
    { test: (s, { v }) => near2(s, v, 0.3), hint: () => [note([2.9, -2.6], 'axis is ⊥ to v', 15)] },
  ],
}));

type CAx = 'z' | 'x';
const VN = cam(5.4, [0.4, 0.4, 0.6]);
const cQ = (ax: CAx, a: number, b: number): V3 => (ax === 'z' ? [a, b, 0] : [0, a, Math.abs(b) + 0.5]);
P.push(defineProbe<{ ax: CAx; q: V3; h: number }, V3>({
  id: 'rigid.conjugate-twist-trick/new-v', concept: 'rigid.conjugate-twist-trick', pattern: 'place-point', prompt: 'From the axis, where does v′ point?', difficulty: 3,
  generate: (r) => until(r, (r) => { const ax = r.pick(['z', 'x'] as const); return { ax, q: cQ(ax, r.int(-1, 1), r.int(-1, 1)), h: r.pick([0.5, 1, -0.5, -1]) }; }, ({ q }) => Math.hypot(...q) >= 1),
  scene: ({ ax, q, h }) => {
    const w = AX[ax], v = cl3(screwTwist(w, q, h).slice(0, 3));
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      f3(I4, 'fixed', 'A', 0.7),
      { k: 'axis3', point: q, dir: w, length: 4, role: 'fixed', dash: true },
      f3(homog(I3, q), 'given', 'A′', 0.6, true),
      { k: 'arrow3', from: [0, 0, 0], to: v, role: 'accent', width: 4, label: 'v' },
      { k: 'arrow3', from: ad3(q, sc3(w, -1.6)), to: ad3(q, sc3(w, -1.0)), role: 'given', width: 3, label: 'ω' },
      hudT(VN, -0.9, 0.9, `v = ${fv(v)}`, 'accent'), hudT(VN, -0.9, 0.78, `ω = ${fv(w)}`),
      hudT(VN, -0.9, 0.66, 'v′ = v + ω × q'), hudT(VN, -0.9, 0.54, 'drag v′’s tip', 'accent'),
    ], VN);
  },
  widget: ({ q }) => ({ k: 'point3', start: q, snap: 0.05 }),
  truth: ({ ax, q, h }) => cl3(ad3(q, sc3(AX[ax], h))),
  reveal: ({ ax, q, h }) => [{ k: 'arrow3', from: q, to: ad3(q, sc3(AX[ax], h)), role: 'truth', width: 4, label: 'v′ = hω' }],
  hints: ({ ax, q }) => {
    const w = AX[ax], wq = cross(w, q) as unknown as V3;
    return [
      [ring3(q, 0.2), note3(up(q, -0.35), 'tail at A′')],
      [hudT(VN, 0.35, 0.9, 'v′ lies along ω', 'hint')],
      [{ k: 'segment3', a: ad3(q, sc3(w, -1.3)), b: ad3(q, sc3(w, 1.3)), role: 'hint', width: 3 }],
      [{ k: 'arrow3', from: [0, 0, 0], to: wq, role: 'hint', width: 2, label: 'ω × q' }],
    ];
  },
  misconceptions: [
    { test: (s, { ax, q, h }) => { const v = screwTwist(AX[ax], q, h).slice(0, 3); return near3(s, ad3(q, v), 0.3); }, hint: () => [hudT(VN, 0.35, 0.78, 'add ω × q first', 'hint')] },
    { test: (s, { ax, q, h }) => near3(s, ad3(q, sc3(AX[ax], -h)), 0.2), hint: () => [hudT(VN, 0.35, 0.78, 'check the sign', 'hint')] },
  ],
}));

// mode 0: e^(ξ̂θ) = g e^(ξ̂′θ) g⁻¹ (go into A′, turn there, come back); mode 1: e^(ξ̂′θ) = g⁻¹ e^(ξ̂θ) g (the same trick read the other way).
const CJ_TILES: readonly (readonly string[])[] = [['g', 'e^(ξ̂′θ)', 'g⁻¹'], ['g⁻¹', 'e^(ξ̂θ)', 'g']];
const CJ_HEAD = ['e^(ξ̂θ) = ? · ? · ?', 'e^(ξ̂′θ) = ? · ? · ?'];
/** A sample offset d for the hint walk: (R − I)d is ⊥ q, so the "go" and "back" arrows (both ±q) run apart, not on top of each other. */
const cjD = (q: V2): V2 => {
  const L = Math.hypot(...q), ok = (d: V2) => [d, [d[0] + q[0], d[1] + q[1]], rv(PI / 2, d), [q[0] + rv(PI / 2, d)[0], q[1] + rv(PI / 2, d)[1]]].every((x) => Math.abs(x[0]!) <= 4 && x[1]! >= -2.8 && x[1]! <= 2.2);
  const c = [1, -1].map((sg) => v2r(rv(-3 * PI / 4, [sg * -q[1] / L * 1.2, sg * q[0] / L * 1.2])));
  return c.find(ok) ?? c[0]!;
};
P.push(defineProbe<{ q: V2; shown: number[]; mode: 0 | 1 }, number[]>({
  id: 'rigid.conjugate-twist-trick/order', concept: 'rigid.conjugate-twist-trick', pattern: 'order-steps', prompt: 'Order the tiles to rebuild e^(ξ̂θ).', difficulty: 2,
  promptFor: ({ mode }) => (mode === 0 ? 'Order the tiles to rebuild e^(ξ̂θ).' : 'Order the tiles to build e^(ξ̂′θ).'),
  generate: (r) => ({ q: until(r, (r) => [r.int(-3, 3), r.int(-2, 1)] as V2, (q) => Math.hypot(...q) >= 2.2), shown: scramble(r, 3), mode: r.pick([0, 1] as const) }),
  scene: ({ q, mode }) => grid([-4.5, -3, 4.5, 3],
    fr(PZ(0, 0, 0), 'fixed', 'A', 0.8), fr(PZ(0, q[0], q[1]), 'given', 'A′', 1.2, true),
    { k: 'circle', c: q, r: 0.14, role: 'accent', fill: true }, { k: 'text', at: [q[0] - 0.5, q[1] + 0.45], text: 'axis', size: 14, role: 'accent' },
    { k: 'arrow', from: [0, 0], to: [q[0] * 0.9, q[1] * 0.9], role: 'fixed', dash: true, label: 'g' },
    txt([0, 2.6], CJ_HEAD[mode]!, 24),
    txt([2.9, -2.6], 'ξ′: ξ seen from A′', 15)),
  widget: ({ shown, mode }) => ({ k: 'order', tiles: shown.map((k) => CJ_TILES[mode]![k]!) }),
  truth: ({ shown }) => [0, 1, 2].map((k) => shown.indexOf(k)),
  reveal: ({ q, mode }) => {
    const d = cjD(q), s = mode === 0 ? -1 : 1, P0: V2 = mode === 0 ? [q[0] + d[0], q[1] + d[1]] : d, P1: V2 = [P0[0] + s * q[0], P0[1] + s * q[1]];
    const c: V2 = mode === 0 ? [0, 0] : q, rr = Math.hypot(...d), a = Math.atan2(d[1], d[0]), P2: V2 = [c[0] + rr * Math.cos(a + PI / 2), c[1] + rr * Math.sin(a + PI / 2)];
    return [truthText([0, q[1] < -0.5 ? 1.95 : -2.0], `${CJ_HEAD[mode]!.split(' = ')[0]} = ${CJ_TILES[mode]!.join(' · ')}`, 24),
      truthPoint(P0), truthArrow(P0, P1, CJ_TILES[mode]![2]), ...turnArrow(c, rr, a, a + PI / 2, 'truth'), truthArrow(P2, [P2[0] - s * q[0], P2[1] - s * q[1]], CJ_TILES[mode]![0])];
  },
  hints: ({ q, mode }) => {
    const d = cjD(q);
    // follow a sample point: mode 0 starts at P = q + d (in A), mode 1 at P′ = d (in A′'s numbers, drawn from A's origin)
    const s = mode === 0 ? -1 : 1, P0: V2 = mode === 0 ? [q[0] + d[0], q[1] + d[1]] : d, P1: V2 = [P0[0] + s * q[0], P0[1] + s * q[1]];
    const c: V2 = mode === 0 ? [0, 0] : q, rr = Math.hypot(...d), a = Math.atan2(d[1], d[0]), P2: V2 = [c[0] + rr * Math.cos(a + PI / 2), c[1] + rr * Math.sin(a + PI / 2)];
    return [
      [ring(q, 0.4), note([q[0], q[1] - 0.75], 'easy at A′', 14), mark(P0, 'P')],
      [nudge(P0, P1, mode === 0 ? 'into A′' : 'into A'), note([-2.9, -1.6], 'rightmost acts first', 15)],
      [...turnArrow(c, rr, a, a + PI / 2, 'hint', 'turn'), note([-2.9, -2.05], mode === 0 ? 'turn at origin' : 'turn about axis', 15)],
      [nudge(P2, [P2[0] - s * q[0], P2[1] - s * q[1]], 'back'), note([-2.9, -2.5], mode === 0 ? 'last: back by g' : 'last: back by g⁻¹', 15)],
    ];
  },
  misconceptions: [{ test: (o, { shown }) => o.map((i) => shown[i]).join() === '2,1,0', hint: ({ mode }) => [note([2.9, -2.1], mode === 0 ? 'g⁻¹ goes rightmost' : 'g goes rightmost', 15)] }],
}));

// After the shift the axis runs through the new origin and v′ = hω: since ω̂ω = 0 nothing swings, so e^(ξ̂′θ) is a turn θ about ω plus a slide hθ along it.
const VSH = cam(5.4, [0.3, 0.3, 0.7]);
const shiftG = (ax: Ax, h: number, th: number) => expTwist([...sc3(AX[ax], h), ...AX[ax]], th * DEG);
P.push(defineProbe<{ ax: Ax; h: number; th: number }, Mat>({
  id: 'rigid.conjugate-twist-trick/after-shift', concept: 'rigid.conjugate-twist-trick', pattern: 'place-frame', prompt: 'Where does e^(ξ̂′θ) move A′?', difficulty: 3,
  generate: (r) => ({ ax: r.pick(['z', 'z', 'x'] as Ax[]), h: r.pick([0.25, 0.5, -0.5]), th: r.pick([90, -90, 180]) }),
  scene: ({ ax, h, th }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    f3(I4, 'given', 'A′', 0.8),
    { k: 'axis3', point: [0, 0, 0], dir: AX[ax], length: 4, role: 'accent' },
    { k: 'arrow3', from: sc3(AX[ax], -1.6), to: sc3(AX[ax], -1.0), role: 'accent', width: 3, label: 'ω' },
    hudT(VSH, -0.9, 0.9, `ω = ${fv(AX[ax])}`, 'accent'), hudT(VSH, -0.9, 0.78, `v′ = hω, h = ${n(h)}`),
    hudT(VSH, -0.9, 0.66, `θ = ${deg(th)} = ${n(th * DEG)}`),
  ], VSH),
  widget: () => ({ k: 'frame3', start: homog(I3, [1.2, -1.2, 0]) }),
  truth: ({ ax, h, th }) => shiftG(ax, h, th),
  reveal: ({ ax, h, th }) => [f3(shiftG(ax, h, th), 'truth', 'A′ after', 0.8), { k: 'segment3', a: [0, 0, 0], b: sc3(AX[ax], h * th * DEG), role: 'truth', width: 4, label: `hθ = ${n(h * th * DEG)}` }],
  hints: ({ ax, h, th }) => {
    const o = AX[others(ax)[0]];
    return [
      [ring3([0, 0, 0], 0.2), note3(ad3(sc3(o, -0.5), [0, 0, -0.3]), 'axis through origin')],
      [{ k: 'path3', pts: arc3([0, 0, 0], AX[ax], sc3(o, 1.0), th * DEG), role: 'hint' }, hudT(VSH, 0.3, 0.9, `turn ${deg(th)} about ω`, 'hint')],
      [hudT(VSH, 0.3, 0.78, 'ω̂ω = 0: no swing', 'hint')],
      [{ k: 'segment3', a: [0, 0, 0], b: sc3(AX[ax], h * th * DEG), role: 'hint', width: 4 }, ring3(sc3(AX[ax], h * th * DEG), 0.12), hudT(VSH, 0.3, 0.66, 'slide hθ along ω', 'hint')],
    ];
  },
  misconceptions: [
    { test: (g, { ax, th }) => nearR(g, axisRot(ax, th * DEG)) && near3(transOf(g), [0, 0, 0], 0.25), hint: () => [hudT(VSH, 0.3, 0.54, 'add slide hθ', 'hint')] },
    { test: (g, { ax, h, th }) => nearR(g, axisRot(ax, th * DEG)) && near3(transOf(g), sc3(AX[ax], h), 0.15), hint: () => [hudT(VSH, 0.3, 0.54, 'slide = h × θ', 'hint')] },
    { test: (g, { ax, h, th }) => nearR(g, I3) && near3(transOf(g), sc3(AX[ax], h * th * DEG), 0.25), hint: () => [hudT(VSH, 0.3, 0.54, 'also turn θ', 'hint')] },
  ],
}));

// Which series terms carry a translation column? (ξ̂)^k has column ω̂^(k−1) v: only ξ̂ itself when v ∥ ω, every term when v has a part across ω.
const SQ_CARDS = ['I', 'ξ̂θ', '(ξ̂θ)²/2!', '(ξ̂θ)³/3!'];
const xiM = (v: V3, w: V3): Mat => xiHat(v, w).map((r) => r.map(Number));
const powM = (M: Mat, k: number): Mat => { let A: Mat = identity(4); for (let i = 0; i < k; i++) A = mul(A, M); return A; };
const colNZ = (M: Mat) => [0, 1, 2].some((i) => Math.abs(M[i]![3]!) > 1e-9);
P.push(defineProbe<{ v: V3; w: V3 }, number[]>({
  id: 'rigid.conjugate-twist-trick/square-column', concept: 'rigid.conjugate-twist-trick', pattern: 'pick-picture', prompt: 'Which terms have a nonzero p-column?', difficulty: 3,
  generate: (r) => {
    const w = r.pick([[0, 0, 1], [1, 0, 0], [0, 1, 0]] as V3[]);
    if (r.int(0, 1) === 0) return { w, v: sc3(w, r.pick([1, 2, -1])) };      // axis through the origin: v = hω
    const [a, b] = others(w[0] ? 'x' : w[1] ? 'y' : 'z');
    return { w, v: cl3(ad3(sc3(AX[a], r.pick([1, -1, 2])), sc3(w, r.pick([0, 1, -1])))) };
  },
  scene: ({ v, w }) => scene2([-4.5, -2.6, 4.5, 2.6],
    txt([-3.6, 1.65], 'ξ̂ =', 22), mx([-2.9, 2.2], xiHat(v, w), 'given', 30),
    txt([2.6, 2.15], `v = ${fv(v)}`, 18), txt([2.6, 1.6], `ω = ${fv(w)}`, 18),
    txt([0, -2.25], 'e^(ξ̂θ) = I + ξ̂θ + (ξ̂θ)²/2! + (ξ̂θ)³/3! + …', 18)),
  widget: () => ({ k: 'pick', options: SQ_CARDS.map((c) => textCard(c, 28)) }),
  truth: ({ v, w }) => [0, 1, 2, 3].filter((k) => colNZ(powM(xiM(v, w), k))),
  reveal: ({ v, w }) => [txt([0.1, -0.35], 'ξ̂² =', 16, 'truth'), mx([0.6, 0.2], powM(xiM(v, w), 2).map((r) => r.map((x) => clean(x))), 'truth', 22),
    truthText([3.4, -1.3], norm(cross(w, v)) < 1e-9 ? 'only ξ̂θ' : 'every power ≥ 1', 20)],
  hints: ({ v, w }) => {
    const M2 = powM(xiM(v, w), 2);
    return [
      [mx([-0.3, 2.2], [[v[0]], [v[1]], [v[2]], [0]], 'hint', 30), note([0.9, 1.45], '= v', 16)],
      [note([-2.6, -0.2], 'ξ̂² column: ω × v', 15)],
      [note([-2.6, -0.7], 'v ∥ ω ⇒ ω × v = 0', 15)],
      [txt([0.1, -0.35], 'ξ̂² =', 16, 'hint'), mx([0.6, 0.2], M2.map((r) => r.map((x) => clean(x))), 'hint', 22)],
    ];
  },
  misconceptions: [
    { test: (s) => s.includes(0), hint: () => [note([-2.6, 2.45], 'I has a zero column', 15)] },
    { test: (s, { v, w }) => norm(cross(w, v)) < 1e-9 && s.some((k) => k >= 2), hint: () => [note([-2.6, 2.45], 'here ω × v = 0', 15)] },
    { test: (s, { v, w }) => norm(cross(w, v)) > 1e-9 && !s.includes(2), hint: () => [note([-2.6, 2.45], 'here ω × v ≠ 0', 15)] },
  ],
}));

// ═════════════ rigid.exp-translation-twist ═════════════
const slideHat = (v: V2): (number | string)[][] => [[0, 0, 0, v[0]], [0, 0, 0, v[1]], [0, 0, 0, 0], [0, 0, 0, 0]];
P.push(defineProbe<{ v: V2; th: number; p0: V2 }, V2>({
  id: 'rigid.exp-translation-twist/point-lands', concept: 'rigid.exp-translation-twist', pattern: 'place-point', prompt: 'Where does e^(ξ̂θ) send the point?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ v: r.pick([[1, 0.5], [0.5, 1], [1, -1], [-1, 0.5], [2, 1], [1, 2], [0, 1]] as V2[]), th: r.pick([1.5, 2, 1, 0.5]), p0: [r.int(-1, 2), r.int(-2, 1)] as V2 }),
    ({ v, th, p0 }) => { const t: V2 = [p0[0] + v[0] * th, p0[1] + v[1] * th]; return t[0] >= -2.5 && t[0] <= 4 && Math.abs(t[1]) <= 3 && Math.hypot(v[0] * th, v[1] * th) >= 1 && Math.hypot(...t) >= 0.8; }),
  scene: ({ v, th, p0 }) => scene2(HMV,
    { k: 'grid', step: 1, role: 'fixed' },
    { k: 'polyline', pts: [[-7.4, 0.7], [-4.1, 0.7], [-4.1, 2.9], [-7.4, 2.9]], closed: true, fill: true, role: 'fixed', opacity: 0.25 },
    txt([-5.75, 2.55], 'ξ̂ =', 20), mx([-7.2, 2.15], slideHat(v), 'given', 30),
    txt([-5.75, 0.2], `θ = ${n(th)}`, 22),
    fr(PZ(0, 0, 0), 'fixed', 'A', 0.8),
    { k: 'point', at: p0, role: 'accent', size: 7, label: 'p' }),
  widget: () => ({ k: 'point', start: [-3, -3], snap: 0.25 }),
  tolerance: 0.15,
  truth: ({ v, th, p0 }) => { const g = expTwist([v[0], v[1], 0, 0, 0, 0], th); const q = applySE3(g, [p0[0], p0[1], 0]); return c2([q[0], q[1]]); },
  reveal: ({ v, th, p0 }) => [truthArrow(p0, [p0[0] + v[0] * th, p0[1] + v[1] * th], 'v θ'), truthPoint([p0[0] + v[0] * th, p0[1] + v[1] * th])],
  hints: ({ v, p0 }) => [
    [ring(p0, 0.3), note([-5.75, -0.4], 'ω block is 0', 15)],
    [note([-5.75, -0.9], 'e^(ξ̂θ) = I + ξ̂θ', 16)],
    [{ k: 'segment', a: p0, b: [p0[0] + v[0] * 4, p0[1] + v[1] * 4], role: 'hint', dash: true }, note([-5.75, -1.4], 'slide along v', 15)],
    [...hdots([[p0[0] + v[0], p0[1] + v[1]]]), note([p0[0] + v[0] + 0.5, p0[1] + v[1] - 0.4], 'θ = 1', 14)],
  ],
  misconceptions: [
    { test: (s, { v, th, p0 }) => th !== 1 && near2(s, [p0[0] + v[0], p0[1] + v[1]], 0.2), hint: ({ th }) => [note([-5.75, -2.0], `scale by θ = ${n(th)}`, 15)] },
    { test: (s, { v, th }) => near2(s, [v[0] * th, v[1] * th], 0.2), hint: () => [note([-5.75, -2.0], 'start from p', 15)] },
  ],
}));

const SER = ['I', '+ ξ̂θ', '+ (ξ̂θ)²/2!', '+ (ξ̂θ)³/3!', '+ …'];
const SER_CARDS = ['1', '2', '3', 'never stops'];
type SerK = 'slide' | 'turn' | 'screw';
/** How many terms of I + ξ̂ + ξ̂²/2! + … are nonzero: 0..3 → card index, or 3 (“never stops”) when the 8th power is still nonzero. */
const serCount = (v: V3, w: V3): number => { const M = xiM(v, w); const nz = [0, 1, 2, 3, 4, 5, 6, 7].filter((k) => powM(M, k).some((r) => r.some((x) => Math.abs(x) > 1e-9))); return nz.includes(7) ? 3 : nz.length - 1; };
P.push(defineProbe<{ kind: SerK; v: V3; w: V3 }, number>({
  id: 'rigid.exp-translation-twist/series-terms', concept: 'rigid.exp-translation-twist', pattern: 'pick-picture', prompt: 'How many series terms are not zero?', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(['slide', 'slide', 'turn', 'screw'] as SerK[]), v = r.pick([[1, 2, 0], [2, 0, 1], [0, 1, 3], [1, 1, 1], [3, 0, 0], [0, 2, 2]] as V3[]), w = r.pick([[0, 0, 1], [1, 0, 0], [0, 1, 0]] as V3[]);
    return { kind, v: kind === 'turn' ? [0, 0, 0] : v, w: kind === 'slide' ? [0, 0, 0] : w };
  },
  scene: ({ kind, v, w }) => scene2([-4.5, -2.6, 4.5, 2.6],
    txt([-3.6, 1.65], 'ξ̂ =', 22), mx([-2.9, 2.2], xiHat(v, w), 'given', 30),
    txt([2.4, 2.15], kind === 'slide' ? 'ξ = (v, 0)' : kind === 'turn' ? 'ξ = (0, ω)' : 'ξ = (v, ω)', 22), txt([2.4, 1.5], kind === 'slide' ? 'a pure slide' : kind === 'turn' ? 'a pure turn' : 'turn and slide', 16),
    txt([-3.9, -1.3], 'e^(ξ̂θ) =', 22),
    ...SER.map((s, i): El2 => txt([-2.1 + i * 1.45 + (i > 1 ? 0.25 : 0), -1.3], s, 20))),
  widget: () => ({ k: 'choice', options: SER_CARDS.map((c) => textCard(c, 30)) }),
  truth: ({ v, w }) => serCount(v, w),
  reveal: ({ v, w }) => [truthText([0, -2.25], serCount(v, w) === 1 ? 'I + ξ̂θ: the rest vanish' : 'ω̂³ = −ω̂: never ends', 22),
    txt([-3.2, -0.05], 'ξ̂² =', 18, 'truth'), mx([-2.6, 0.3], powM(xiM(v, w), 2).map((r) => r.map((x) => clean(x))), 'truth', 17)],
  hints: ({ v, w }) => {
    const M2 = powM(xiM(v, w), 2);
    return [
      [box([-2.0, 1.65], 2.0, 1.25), note([-0.2, 0.75], 'last row 0', 14)],
      [note([2.4, 0.8], 'square ξ̂ first', 15)],
      [txt([-3.2, -0.05], 'ξ̂² =', 18, 'hint'), mx([-2.6, 0.3], M2.map((r) => r.map((x) => clean(x))), 'hint', 17)],
      [note([2.4, -0.1], norm(w) < 1e-9 ? 'ξ̂² = 0: stops' : 'ω̂³ = −ω̂ repeats', 16)],
    ];
  },
  misconceptions: [
    { test: (k, { w }) => norm(w) < 1e-9 && k === 0, hint: () => [note([2.4, -0.6], 'ξ̂θ itself is not 0', 15)] },
    { test: (k, { w }) => norm(w) < 1e-9 && k >= 2, hint: () => [note([2.4, -0.6], 'then ξ̂³ = ξ̂·ξ̂²', 15)] },
    { test: (k, { w }) => norm(w) > 1e-9 && k < 3, hint: () => [note([2.4, -0.6], 'ω̂² is not 0', 15)] },
  ],
}));

const VE = cam(5.6, [0.6, 0.6, 0.6]);
const R0S: { name: string; R: Mat }[] = [{ name: 'I', R: I3 }, { name: 'z90', R: rotZ(PI / 2) }, { name: 'x90', R: rotX(PI / 2) }, { name: 'z45', R: rotZ(PI / 4) }];
P.push(defineProbe<{ r0: number; p0: V3; v: V3; th: number }, Mat>({
  id: 'rigid.exp-translation-twist/body-after', concept: 'rigid.exp-translation-twist', pattern: 'place-frame', prompt: 'Place the body frame after the slide.', difficulty: 2,
  generate: (r) => ({ r0: r.int(0, 3), p0: [r.int(-1, 0), r.int(-1, 0), 0.5], v: r.pick([[1, 0, 0.5], [0, 1, 0.5], [1, 1, 0], [0.5, 0, 1], [1, 0.5, 0]] as V3[]), th: r.pick([1, 2]) }),
  scene: ({ r0, p0, v, th }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    f3(I4, 'fixed', 'A', 0.6),
    f3(homog(R0S[r0]!.R, p0), 'given', 'B now', 0.8),
    { k: 'arrow3', from: p0, to: ad3(p0, v), role: 'accent', width: 4, label: 'v' },
    hudT(VE, -0.9, 0.9, 'ξ = (v, 0)'), hudT(VE, -0.9, 0.78, `v = ${fv(v)}`, 'accent'), hudT(VE, -0.9, 0.66, `θ = ${n(th)}`),
  ], VE),
  widget: ({ r0, p0 }) => ({ k: 'frame3', start: homog(R0S[r0]!.R, p0) }),
  truth: ({ r0, p0, v, th }) => mul(expTwist([v[0], v[1], v[2], 0, 0, 0], th), homog(R0S[r0]!.R, p0)),
  reveal: ({ r0, p0, v, th }) => [f3(homog(R0S[r0]!.R, ad3(p0, sc3(v, th))), 'truth', 'B after', 0.8), { k: 'arrow3', from: p0, to: ad3(p0, sc3(v, th)), role: 'truth', width: 2 }],
  hints: ({ p0, v, th }) => [
    [ring3(p0, 0.2)],
    [hudT(VE, 0.35, 0.9, 'ω = 0: no turn', 'hint')],
    [{ k: 'path3', pts: [p0, ad3(p0, sc3(v, th + 0.8))], role: 'hint' }, hudT(VE, 0.35, 0.78, 'along this line', 'hint')],
    [{ k: 'point3', at: ad3(p0, v), role: 'hint', size: 0.06, label: 'θ = 1' }],
  ],
  misconceptions: [
    { test: (g, { r0 }) => !nearR(g, R0S[r0]!.R), hint: () => [hudT(VE, 0.35, 0.66, 'axes keep pointing', 'hint')] },
    { test: (g, { p0, v, th }) => th !== 1 && near3(transOf(g), ad3(p0, v), 0.25), hint: ({ th }) => [hudT(VE, 0.35, 0.66, `go θ = ${n(th)} lots`, 'hint')] },
  ],
}));

// ═════════════ rigid.exp-twist ═════════════
const VW = cam(5.6, [0.3, 0.3, 0.7]);
P.push(defineProbe<{ q: V3; h: number; th: number }, Mat>({
  id: 'rigid.exp-twist/frame', concept: 'rigid.exp-twist', pattern: 'place-frame', prompt: 'Where does e^(ξ̂θ) move frame A?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ q: [r.int(-1, 1), r.int(-1, 1), 0] as V3, h: r.pick([0, 0, 0.5]), th: r.pick([90, -90, 180]) }),
    ({ q, h, th }) => { const t = transOf(expTwist(screwTwist([0, 0, 1], q, h), th * DEG)); return Math.hypot(...q) >= 1 && t[1]! >= -1.2 && t[2]! >= -1e-9; }),
  scene: ({ q, h, th }) => {
    const xi = screwTwist([0, 0, 1], q, h), v = cl3(xi.slice(0, 3));
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      f3(I4, 'given', 'A', 0.8),
      hudT(VW, -0.9, 0.9, `v = ${fv(v)}`, 'accent'), hudT(VW, -0.9, 0.78, 'ω = (0, 0, 1)'), hudT(VW, -0.9, 0.66, `θ = ${deg(th)}`),
    ], VW);
  },
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ q, h, th }) => expTwist(screwTwist([0, 0, 1], q, h), th * DEG),
  reveal: ({ q, h, th }) => [f3(expTwist(screwTwist([0, 0, 1], q, h), th * DEG), 'truth', 'e^(ξ̂θ)', 0.8), { k: 'axis3', point: q, dir: [0, 0, 1], length: 3, role: 'truth', dash: true }],
  hints: ({ q, h, th }) => [
    [hudT(VW, 0.3, 0.9, 'axis point q = ω × v', 'hint')],
    [{ k: 'axis3', point: q, dir: [0, 0, 1], length: 3, role: 'hint', dash: true }, ring3(q, 0.15)],
    [hudT(VW, 0.3, 0.78, `slide hθ, h = ω·v = ${n(clean(h))}`, 'hint')],
    [{ k: 'path3', pts: arc3(q, [0, 0, 1], sc3(q, -1), th * DEG * 0.5), role: 'hint' }, note3(up(q, 0.35), 'swing about here')],
  ],
  misconceptions: [
    { test: (g, { h, th }) => near3(transOf(g), [0, 0, h * th * DEG], 0.3), hint: () => [hudT(VW, 0.3, 0.66, 'axis not at 0', 'hint')] },
    { test: (g, { q, h, th }) => h !== 0 && near3(transOf(g), transOf(expTwist(revoluteTwist([0, 0, 1], q), th * DEG)), 0.25), hint: () => [hudT(VW, 0.3, 0.66, 'add the slide', 'hint')] },
  ],
}));

const HS_AX = -2.7;
P.push(defineProbe<{ q: V2; h: number; z0: number }, number[]>({
  id: 'rigid.exp-twist/height-sketch', concept: 'rigid.exp-twist', pattern: 'sketch-curve', prompt: 'Sketch the dot’s height as θ grows.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ q: r.pick([[1, 0], [0, 1], [-1, 1], [1, -1], [2, 0]] as V2[]), h: r.pick([0, 0.25, 0.4, -0.15]), z0: r.pick([0.5, 1, 1.5]) }),
    ({ h, z0 }) => z0 + 2 * PI * h <= 3.2 && z0 + 2 * PI * h >= -0.8),
  scene: ({ q, h, z0 }) => {
    const v = cl3(screwTwist([0, 0, 1], [q[0], q[1], 0], h).slice(0, 3));
    return scene2([-4.2, -1.6, 6.9, 3.6],
      ...axes2(0, 6.7, -1.2, 3.3, 'θ', 'z'),
      ...ticks([[PI / 2, 'π/2'], [PI, 'π'], [(3 * PI) / 2, '3π/2'], [2 * PI, '2π']]),
      ...[1, 2, 3].map((k): El2 => ({ k: 'text', at: [-0.3, k], text: String(k), size: 13, role: 'fixed' })),
      { k: 'segment', a: [HS_AX, -0.6], b: [HS_AX, 3.4], role: 'accent', dash: true }, { k: 'text', at: [HS_AX - 0.35, 3.3], text: 'axis', size: 14, role: 'accent' },
      { k: 'segment', a: [-3.9, 0], b: [-1.2, 0], role: 'fixed', width: 1.5 },
      { k: 'segment', a: [HS_AX, z0], b: [HS_AX + 1, z0], role: 'fixed', dash: true },
      { k: 'point', at: [HS_AX + 1, z0], role: 'given', size: 7, label: 'dot' },
      txt([HS_AX, -1.0], 'side view', 14),
      txt([3.6, 3.3], `v = ${fv(v)}`, 17), txt([3.6, 2.85], 'ω = z', 17));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 2 * PI, samples: 33, yMin: -1, yMax: 3.4 }),
  truth: ({ q, h, z0 }) => samples((t) => applySE3(expTwist(screwTwist([0, 0, 1], [q[0], q[1], 0], h), t), [q[0] + 1, q[1], z0])[2], 0, 2 * PI, 33),
  reveal: ({ h, z0 }) => [{ k: 'curve', f: (t) => z0 + h * t, from: 0, to: 2 * PI, role: 'truth', width: 3 }],
  // an honest straight line passes; a flat line at the mean height (no rise) fails on its ends
  judge: (p, { q, h, z0 }) => {
    const t = samples((x) => applySE3(expTwist(screwTwist([0, 0, 1], [q[0], q[1], 0], h), x), [q[0] + 1, q[1], z0])[2], 0, 2 * PI, 33);
    const rms = Math.sqrt(p.reduce((s, y, i) => s + (y - t[i]!) ** 2, 0) / p.length);
    return { ok: rms <= 0.25 && Math.abs(p[0]! - t[0]!) <= 0.3 && Math.abs(p[p.length - 1]! - t[t.length - 1]!) <= 0.3, err: rms };
  },
  hints: ({ z0 }) => [
    [box([3.6, 3.3], 3.4, 0.5), note([3.6, 2.3], 'look at v_z', 14)],
    [note([3.6, 1.85], 'turning keeps height', 15)],
    [{ k: 'point', at: [0, z0], role: 'hint', size: 6, label: 'start' }],
    [note([3.6, 1.4], 'rise ω·v per radian', 15)],
  ],
  misconceptions: [
    { test: (p, { h }) => h !== 0 && Math.max(...p) - Math.min(...p) < 0.3, hint: () => [note([3.6, -1.2], 'v has a z part', 15)] },
    { test: (p, { z0 }) => p.some((y, i) => Math.abs(y - z0) > 0.5 && i > 0) && rmsTo(p, (t) => z0 + Math.sin(t), 0, 2 * PI) < 0.45, hint: () => [note([3.6, -1.2], 'height, not sideways', 15)] },
  ],
}));

type FK = 'rigid' | 'mirror' | 'stretch' | 'back';
const FOFF: V2 = [1.1, 0];
const fPic = (k: FK, th: number, s = 0.95): V2[] => F_PTS.map(([x, y]) => {
  const l: V2 = k === 'mirror' ? [-x, y] : k === 'stretch' ? [1.6 * x, 0.7 * y] : [x, y];
  return rv(k === 'back' ? -th : th, [(l[0] + FOFF[0]) * s, (l[1] + FOFF[1]) * s]);
});
P.push(defineProbe<{ th: number; order: FK[] }, number>({
  id: 'rigid.exp-twist/rigid-result', concept: 'rigid.exp-twist', pattern: 'pick-picture', prompt: 'Which picture can e^(ξ̂θ) make?', difficulty: 2,
  generate: (r) => ({ th: r.pick([90, -90, 120, -60]), order: r.shuffle(['rigid', 'mirror', 'stretch', 'back'] as FK[]) }),
  scene: ({ th }) => scene2([-4.5, -2.6, 4.5, 2.6],
    { k: 'polyline', pts: fPic('rigid', 0, 1.2), closed: true, fill: true, role: 'given', width: 2.5 },
    ...pin([0, 0], th, 'accent'),
    ...turnArrow([0, 0], 1.0, PI * 0.55, PI * 0.55 + th * DEG * 0.8, 'accent'),
    txt([-2.9, 2.2], `θ = ${deg(th)}`, 22), txt([-2.9, 1.6], 'ω = +z, h = 0', 16)),
  widget: ({ th, order }) => ({ k: 'choice', options: order.map((k) => scene2([-2.4, -1.8, 2.4, 1.8],
    { k: 'polyline', pts: fPic('rigid', 0), closed: true, role: 'fixed', dash: true },
    { k: 'polyline', pts: fPic(k, th * DEG), closed: true, fill: true, role: 'given', width: 2.5 },
    { k: 'circle', c: [0, 0], r: 0.1, role: 'accent', fill: true })) }),
  truth: ({ order }) => order.indexOf('rigid'),
  reveal: ({ th }) => [{ k: 'polyline', pts: fPic('rigid', th * DEG, 1.2), closed: true, role: 'truth', width: 3 }],
  hints: ({ th }) => [
    [ring([0, 0], 0.4)],
    [note([2.9, 2.2], 'R stays a rotation', 15)],
    [note([2.9, 1.75], 'never flips, stretches', 15)],
    [{ k: 'polyline', pts: fPic('rigid', th * DEG * 0.5, 1.2), closed: true, role: 'hint', dash: true }, note([2.9, 1.3], 'halfway there', 15)],
  ],
  misconceptions: [
    { test: (k, { order }) => order[k] === 'mirror', hint: () => [note([2.9, -2.2], 'flip ≠ turn', 15)] },
    { test: (k, { order }) => order[k] === 'stretch', hint: () => [note([2.9, -2.2], 'lengths never change', 15)] },
    { test: (k, { order }) => order[k] === 'back', hint: () => [note([2.9, -2.2], 'check turn direction', 15)] },
  ],
}));

// ═════════════ rigid.exp-twist-acts ═════════════
const VA = cam(5.6, [0.3, 0.3, 0.7]);
const R0A: { R: Mat; ax: Ax | null }[] = [{ R: I3, ax: null }, { R: rotX(PI / 2), ax: 'x' }, { R: rotY(PI / 2), ax: 'y' }];
P.push(defineProbe<{ q: V3; th: number; r0: number; p0: V3 }, Mat>({
  id: 'rigid.exp-twist-acts/frame-after', concept: 'rigid.exp-twist-acts', pattern: 'place-frame', prompt: 'Place frame B after the twist acts.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ q: [r.int(-1, 1), r.int(-1, 1), 0] as V3, th: r.pick([90, -90]), r0: r.int(0, 2), p0: [r.int(-1, 1), r.int(0, 1), 0.5] as V3 }),
    ({ q, th, r0, p0 }) => Math.hypot(p0[0] - q[0], p0[1] - q[1]) >= 1 && Math.hypot(p0[0] - q[0], p0[1] - q[1]) <= 2 && transOf(mul(expTwist(revoluteTwist([0, 0, 1], q), th * DEG), homog(R0A[r0]!.R, p0)))[1]! >= -1.2),
  scene: ({ q, th, r0, p0 }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    f3(I4, 'fixed', 'A', 0.6),
    { k: 'axis3', point: q, dir: [0, 0, 1], length: 4, role: 'accent', dash: true },
    { k: 'point3', at: q, role: 'accent', size: 0.05, label: 'q' },
    f3(homog(R0A[r0]!.R, p0), 'given', 'B(0)', 0.8),
    hudT(VA, -0.9, 0.9, `e^(ξ̂θ): θ = ${deg(th)}`), hudT(VA, -0.9, 0.78, 'about dashed z-axis', 'accent'),
  ], VA),
  widget: ({ r0, p0 }) => ({ k: 'frame3', start: homog(R0A[r0]!.R, p0) }),
  truth: ({ q, th, r0, p0 }) => mul(expTwist(revoluteTwist([0, 0, 1], q), th * DEG), homog(R0A[r0]!.R, p0)),
  reveal: ({ q, th, r0, p0 }) => [f3(mul(expTwist(revoluteTwist([0, 0, 1], q), th * DEG), homog(R0A[r0]!.R, p0)), 'truth', 'B(θ)', 0.8)],
  hints: ({ q, th, p0 }) => [
    [ring3(p0, 0.2)],
    [hudT(VA, 0.35, 0.9, 'twist acts in A', 'hint')],
    [{ k: 'path3', pts: arc3([q[0], q[1], p0[2]], [0, 0, 1], [p0[0] - q[0], p0[1] - q[1], 0], th * DEG * 0.5), role: 'hint' }, hudT(VA, 0.35, 0.78, 'origin circles q', 'hint')],
    [hudT(VA, 0.35, 0.66, `every axis turns ${deg(th)}`, 'hint')],
  ],
  misconceptions: [
    { test: (g, { q, th, r0, p0 }) => { const w = mul(homog(R0A[r0]!.R, p0), expTwist(revoluteTwist([0, 0, 1], q), th * DEG)); return near3(transOf(g), transOf(w), 0.25) && nearR(g, rotOf(w)); }, hint: () => [hudT(VA, 0.35, 0.54, 'twist goes left', 'hint')] },
    { test: (g, { q, th, p0 }) => near3(transOf(g), mulV(rotZ(th * DEG), p0), 0.25) && !(q[0] === 0 && q[1] === 0), hint: () => [hudT(VA, 0.35, 0.54, 'turn about q', 'hint')] },
  ],
}));

// Four candidate frames: e^(ξ̂θ) g_ab(0) swings B(0) about the axis fixed in A; g_ab(0) e^(ξ̂θ) swings it about the axis carried along with B.
const OP_NAMES = ['e^(ξ̂θ) g_ab(0)', 'g_ab(0) e^(ξ̂θ)'];
const opPivot = (k: number, q: V2, g0: Pose2): V2 => (k % 2 === 0 ? q : act(g0, q));
const opCand = (k: number, q: V2, th: number, g0: Pose2): Pose2 => cp(turnAbout(opPivot(k, q, g0), (k < 2 ? 1 : -1) * th * DEG, g0));
const OPV = [-4.5, -2.8, 4.5, 2.8] as const;
const inOPV = (g: Pose2) => Math.abs(g.x) <= 3.9 && Math.abs(g.y) <= 2.3;
P.push(defineProbe<{ q: V2; th: number; g0: Pose2; ask: 0 | 1; order: number[] }, number>({
  id: 'rigid.exp-twist-acts/order-pick', concept: 'rigid.exp-twist-acts', pattern: 'pick-picture', prompt: 'Which frame is e^(ξ̂θ) g_ab(0)?', difficulty: 2,
  promptFor: ({ ask }) => `Which frame is ${OP_NAMES[ask]}?`,
  generate: (r) => until(r, (r) => ({ q: [r.int(-2, 0), r.int(-1, 1)] as V2, th: r.pick([90, -90]), g0: PZ(r.pick([0, 45, 90, -45, 180]) * DEG, r.int(0, 2), r.int(-1, 1)), ask: r.pick([0, 1] as const), order: r.shuffle([0, 1, 2, 3]) }), ({ q, th, g0 }) => {
    const c = [0, 1, 2, 3].map((k) => opCand(k, q, th, g0));
    return Math.hypot(g0.x - q[0], g0.y - q[1]) >= 1.5 && Math.hypot(g0.x, g0.y) >= 1 && c.every(inOPV) && c.every((a, i) => !poseNear(a, g0, 0.8) && c.every((b, j) => j <= i || !poseNear(a, b, 0.8)));
  }),
  scene: ({ q, th, g0 }) => grid(OPV,
    fr(PZ(0, 0, 0), 'fixed', 'A', 0.7), ...pin(q, th, 'accent', 'axis'),
    fr(g0, 'given', 'B(0)', 0.8),
    txt([-3.3, 2.45], `θ = ${deg(th)}`, 20)),
  widget: ({ q, th, g0, order }) => ({ k: 'choice', options: order.map((k) => grid(OPV,
    { k: 'point', at: [0, 0], role: 'fixed', size: 4 }, ...pin(q, th, 'accent'),
    { ...fr(g0, 'fixed', undefined, 0.8, true), opacity: 0.35 } as El2, fr(opCand(k, q, th, g0), 'given', undefined, 1.1))) }),
  truth: ({ ask, order }) => order.indexOf(ask),
  reveal: ({ q, th, g0, ask }) => {
    const c = opPivot(ask, q, g0), t = opCand(ask, q, th, g0), a0 = Math.atan2(g0.y - c[1], g0.x - c[0]);
    return [truthFrame(t, 'B(θ)'), ...turnArrow(c, Math.hypot(g0.x - c[0], g0.y - c[1]), a0, a0 + th * DEG, 'truth'), truthPoint(c)];
  },
  hints: ({ q, th, g0, ask }) => {
    const c = opPivot(ask, q, g0), a0 = Math.atan2(g0.y - c[1], g0.x - c[0]), R = Math.hypot(g0.x - c[0], g0.y - c[1]);
    return ask === 0 ? [
      [ring(q, 0.45)],
      [note([2.6, 2.45], 'axis fixed in A', 15)],
      [{ k: 'circle', c: q, r: R, role: 'hint', dash: true }, note([2.6, 2.0], 'B’s origin circles q', 15)],
      turnArrow(q, R, a0, a0 + th * DEG * 0.6, 'hint'),
    ] : [
      [ring([g0.x, g0.y], 0.45)],
      [note([2.6, 2.45], 'axis rides with B', 15)],
      [mark(c, 'q in B’s axes'), { k: 'segment', a: [g0.x, g0.y], b: c, role: 'hint', dash: true }],
      turnArrow(c, R, a0, a0 + th * DEG * 0.6, 'hint'),
    ];
  },
  misconceptions: [
    { test: (k, { ask, order }) => order[k] === 1 - ask, hint: ({ ask }) => [note([2.6, -2.45], ask === 0 ? 'axis stays in A' : 'axis rides with B', 15)] },
    { test: (k, { ask, order }) => order[k] === ask + 2, hint: () => [note([2.6, -2.45], 'check turn sense', 15)] },
  ],
}));

P.push(defineProbe<{ q: V2; th: number; p0: V2 }, V2>({
  id: 'rigid.exp-twist-acts/point-after', concept: 'rigid.exp-twist-acts', pattern: 'place-point', prompt: 'Place p(θ), still in A.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ q: [r.int(-2, 1), r.int(-1, 1)] as V2, th: r.pick([90, -90, 180]), p0: [r.int(-2, 3), r.int(-2, 2)] as V2 }), ({ q, th, p0 }) => {
    const d = Math.hypot(p0[0] - q[0], p0[1] - q[1]), t = rv(th * DEG, [p0[0] - q[0], p0[1] - q[1]]);
    return d >= 1 && d <= 2.3 && Math.hypot(...q) >= 1 && Math.abs(q[0] + t[0]) <= 4 && Math.abs(q[1] + t[1]) <= 2.6;
  }),
  scene: ({ q, th, p0 }) => grid([-4.5, -3, 4.5, 3],
    fr(PZ(0, 0, 0), 'fixed', 'A', 0.8),
    { k: 'arm', pts: [q, p0], role: 'fixed', width: 9 },
    ...pin(q, th, 'accent', 'axis'),
    { k: 'point', at: p0, role: 'given', size: 7, label: 'p(0)' },
    txt([-3.1, 2.6], `θ = ${deg(th)}`, 22), txt([2.9, 2.6], `p(0) = ${fv(p0)}`, 18)),
  widget: () => ({ k: 'point', start: [-4, -2.5], snap: 0.5 }),
  truth: ({ q, th, p0 }) => { const s = applySE3(expTwist(revoluteTwist([0, 0, 1], [q[0], q[1], 0]), th * DEG), [p0[0], p0[1], 0]); return c2([s[0], s[1]]); },
  reveal: ({ q, th, p0 }) => { const t = c2(act(PZ(th * DEG, q[0], q[1]), [p0[0] - q[0], p0[1] - q[1]])); return [truthPoint(t, 'p(θ)'), { k: 'arm', pts: [q, t], role: 'truth', width: 4 }]; },
  hints: ({ q, th, p0 }) => {
    const a = Math.atan2(p0[1] - q[1], p0[0] - q[0]), L = Math.hypot(p0[0] - q[0], p0[1] - q[1]);
    return [
      [ring(q, 0.4)],
      [nudge(q, p0), note([2.9, 2.1], 'measure p − q', 15)],
      [{ k: 'circle', c: q, r: L, role: 'hint', dash: true }, note([2.9, 1.65], 'stays this far', 15)],
      turnArrow(q, L, a, a + th * DEG * 0.45, 'hint'),
    ];
  },
  misconceptions: [
    { test: (s, { th, p0 }) => near2(s, c2(rv(th * DEG, p0)), 0.3), hint: () => [note([2.9, -2.6], 'turn about q, not 0', 15)] },
    { test: (s, { q, th, p0 }) => near2(s, c2(rv(th * DEG, [p0[0] - q[0], p0[1] - q[1]])), 0.3), hint: () => [note([2.9, -2.6], 'then add q back', 15)] },
  ],
}));

// ═════════════ rigid.log-se3 ═════════════
/** Perpendicular bisector of a → b, drawn ±4 about the midpoint. */
const bisector = (a: V2, b: V2): El2 => { const m: V2 = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], L = Math.hypot(b[0] - a[0], b[1] - a[1]), u: V2 = [-(b[1] - a[1]) / L, (b[0] - a[0]) / L]; return { k: 'segment', a: [m[0] - u[0] * 4, m[1] - u[1] * 4], b: [m[0] + u[0] * 4, m[1] + u[1] * 4], role: 'hint', dash: true }; };
/** A second matching pair of points on two frames (an axis tip, 1 unit out) whose bisector is not the origins' one. */
const tipPair = (c: V2, g0: Pose2, g1: Pose2): [V2, V2] => {
  for (const d of [[1, 0], [0, 1]] as V2[]) { const t0 = act(g0, d); if (Math.abs((t0[0] - c[0]) * (g0.y - c[1]) - (t0[1] - c[1]) * (g0.x - c[0])) > 0.4) return [t0, act(g1, d)]; }
  return [act(g0, [1, 0]), act(g1, [1, 0])];
};
/** H4 for "find the turn centre": the tips' bisector crosses the origins' bisector at the axis. */
const secondBisector = (c: V2, g0: Pose2, g1: Pose2): El2[] => { const [t0, t1] = tipPair(c, g0, g1); return [ring(t0, 0.25), ring(t1, 0.25), bisector(t0, t1)]; };
/** Reveal: the origin of B0 swinging about c to B1. */
const swingArc = (c: V2, g0: Pose2, a: number): El2[] => { const a0 = Math.atan2(g0.y - c[1], g0.x - c[0]); return turnArrow(c, Math.hypot(g0.x - c[0], g0.y - c[1]), a0, a0 + a, 'truth'); };

P.push(defineProbe<{ c: V2; th: number; g0: Pose2 }, V2>({
  id: 'rigid.log-se3/find-axis', concept: 'rigid.log-se3', pattern: 'place-point', prompt: 'Drag the axis that carries B0 to B1.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ c: [r.int(-2, 2), r.int(-1, 1)] as V2, th: r.pick([90, -90, 180]), g0: PZ(r.pick([0, 30, -45, 90]) * DEG, r.int(-3, 3), r.int(-2, 2)) }), ({ c, th, g0 }) => {
    const d = Math.hypot(g0.x - c[0], g0.y - c[1]), g1 = turnAbout(c, th * DEG, g0);
    return d >= 1.5 && d <= 2.6 && Math.abs(g1.x) <= 3.8 && Math.abs(g1.y) <= 2.4 && Math.abs(g0.y) <= 2.4;
  }),
  scene: ({ c, th, g0 }) => grid([-4.5, -3, 4.5, 3],
    fr(cp(g0), 'given', 'B0', 0.8), fr(cp(turnAbout(c, th * DEG, g0)), 'accent', 'B1', 0.8),
    txt([-3.2, 2.6], 'axis ⊥ page', 16)),
  widget: () => ({ k: 'point', start: [4, -2.6], snap: 0.5 }),
  truth: ({ c, th, g0 }) => {
    const g = mul(homog(rotZ(g0.t + th * DEG), (() => { const t = turnAbout(c, th * DEG, g0); return [t.x, t.y, 0]; })()), invSE3(homog(rotZ(g0.t), [g0.x, g0.y, 0])));
    const { xi } = logSE3(g); const q = cross(xi.slice(3), xi.slice(0, 3)); return c2([q[0]!, q[1]!]);
  },
  reveal: ({ c, th, g0 }) => [truthPoint(c, 'axis'), ...pin(c, th, 'truth'), ...swingArc(c, g0, th * DEG)],
  hints: ({ c, th, g0 }) => {
    const g1 = turnAbout(c, th * DEG, g0);
    return [
      [ring([g0.x, g0.y], 0.35), ring([g1.x, g1.y], 0.35)],
      [note([2.9, 2.6], 'equidistant from both', 15)],
      [bisector([g0.x, g0.y], [g1.x, g1.y]), note([2.9, 2.15], `turn is ${deg(th)}`, 15)],
      [...secondBisector(c, g0, g1), note([2.9, 1.7], 'tips: lines cross', 15)],
    ];
  },
  misconceptions: [
    { test: (s, { th, g0, c }) => { const g1 = turnAbout(c, th * DEG, g0); return th !== 180 && near2(s, [(g0.x + g1.x) / 2, (g0.y + g1.y) / 2], 0.3); }, hint: ({ th }) => [note([2.9, -2.6], `midpoint fits 180°, not ${deg(th)}`, 14)] },
    { test: (s, { c }) => near2(s, [0, 0], 0.3) && Math.hypot(...c) > 0.5, hint: () => [note([2.9, -2.6], 'not A’s origin', 15)] },
  ],
}));

// The general case: B = (R_z(sφ), p) with a rise along the axis. ω = s·z and θ = φ come from R; then v = −ω × q + (ω·p / θ) ω,
// where q (the axis point) solves (I − R) q = floor part of p. Truths come from the drawn ω, not from logSE3 (which may flip ω at π).
type GV = { s: number; phi: number; p: V3 };
const gvTh = ({ phi }: GV) => phi * DEG;
const gvQ = ({ s, phi, p }: GV): V2 => {   // (I − R) q = (px, py)
  const c = Math.cos(s * phi * DEG), sn = Math.sin(s * phi * DEG), a = 1 - c, b = sn, D = a * a + b * b;   // I − R = [[a, b], [−b, a]]
  return [(a * p[0] + -b * p[1]) / D, (b * p[0] + a * p[1]) / D].map(clean) as unknown as V2;
};
const gvV = (i: GV): V3 => { const q = gvQ(i), w: V3 = [0, 0, i.s]; return cl3(ad3(sc3(cross(w, [q[0], q[1], 0]), -1), sc3(w, dot(w, i.p) / gvTh(i)))); };
const gvG = (i: GV) => homog(rotZ(i.s * i.phi * DEG), i.p);
const gvView = (p: V3): View3 => ({ ...bfV(p), distance: 5.4, target: [p[0] / 2, p[1] / 2, 0.4] });
const thTxt = (phi: number) => (phi === 90 ? 'θ = π/2 ≈ 1.57' : 'θ = π ≈ 3.14');
const gvGen = (r: Rng): GV => until(r, (r) => ({ s: r.sign(), phi: r.pick([90, 180]), p: [r.int(-3, 4) / 2, r.int(-3, 4) / 2, r.pick([0.5, 1, -0.5, -1])] as V3 }), (i) => {
  const q = gvQ(i), v = gvV(i);
  return Math.hypot(i.p[0], i.p[1]) >= 1 && Math.hypot(v[0], v[1]) >= 0.5 && Math.hypot(v[0], v[1]) <= 1.8 && Math.hypot(...q) <= 2 && !near3(v, [-1.2, -1.2, 0.8], 0.5) && !near3(v, i.p, 0.4);
});
const gvBase = (i: GV): El3[] => [
  { k: 'floor', size: 5, step: 0.5 },
  f3(I4, 'given', 'A', 0.8), f3(gvG(i), 'given', 'B', 0.8),
  { k: 'arrow3', from: [0, 0, 0], to: i.p, role: 'accent', width: 3, label: 'p' },
  ...(i.p[2] > 0 ? [{ k: 'segment3', a: i.p, b: [i.p[0], i.p[1], 0], role: 'fixed', dash: true } as El3, { k: 'point3', at: [i.p[0], i.p[1], 0], role: 'fixed', size: 0.04 } as El3] : []),
  hudT(gvView(i.p), -0.9, 0.9, `p = ${fv(i.p)}`, 'accent'), hudT(gvView(i.p), -0.9, 0.78, `ω = (0, 0, ${i.s})`), hudT(gvView(i.p), -0.9, 0.66, thTxt(i.phi)),
];
P.push(defineProbe<GV, V3>({
  id: 'rigid.log-se3/general-v', concept: 'rigid.log-se3', pattern: 'place-point', prompt: 'B turns and rises. Drag the tip of v.', difficulty: 3,
  generate: gvGen,
  scene: (i) => scene3([...gvBase(i), hudT(gvView(i.p), -0.9, 0.54, 'v starts at A')], gvView(i.p)),
  widget: () => ({ k: 'point3', start: [-1.2, -1.2, 0.8], snap: 0.05 }),
  tolerance: 0.1,
  live: (_i, p) => [{ k: 'arrow3', from: [0, 0, 0], to: p, role: 'pred', width: 3 }],
  truth: gvV,
  reveal: (i) => { const q = gvQ(i); return [{ k: 'arrow3', from: [0, 0, 0], to: gvV(i), role: 'truth', width: 4, label: 'v' }, { k: 'axis3', point: [q[0], q[1], 0], dir: [0, 0, 1], length: 4, role: 'truth', dash: true }]; },
  hints: (i) => {
    const { p, s } = i, q = gvQ(i), fl: V3 = [p[0], p[1], 0], up = Math.sign(s * p[2]), wq = sc3(cross([0, 0, s], [q[0], q[1], 0]), -1);
    return [
      [{ k: 'segment3', a: [0, 0, 0], b: fl, role: 'hint', width: 3 }, { k: 'segment3', a: fl, b: p, role: 'hint', width: 3 }, hudT(gvView(i.p), 0.3, 0.9, 'split p: floor, up', 'hint')],
      [nudge3([0, 0, 0], [0, 0, up * 0.45]), hudT(gvView(i.p), 0.3, 0.78, 'v_z = (ω·p) / θ', 'hint')],
      [{ k: 'segment3', a: [p[0] / 2 - 3 * p[1] / Math.hypot(p[0], p[1]), p[1] / 2 + 3 * p[0] / Math.hypot(p[0], p[1]), 0], b: [p[0] / 2 + 3 * p[1] / Math.hypot(p[0], p[1]), p[1] / 2 - 3 * p[0] / Math.hypot(p[0], p[1]), 0], role: 'hint', dash: true },
        ring3([q[0], q[1], 0], 0.15), note3([q[0], q[1], -0.3], 'axis point q')],
      [{ k: 'arrow3', from: [0, 0, 0], to: wq, role: 'hint', width: 3, label: '−ω × q' }, hudT(gvView(i.p), 0.3, 0.66, `v_z = ${n(s * p[2])} / ${n(gvTh(i))}`, 'hint')],
    ];
  },
  misconceptions: [
    { test: (x, i) => { const v = gvV(i); return near2(x, v, 0.15) && Math.abs(x[2] - i.s * i.p[2]) < 0.1; }, hint: (i) => [hudT(gvView(i.p), 0.3, 0.42, 'divide the rise by θ', 'hint')] },
    { test: (x, i) => { const v = gvV(i); return near2(x, v, 0.15) && Math.abs(x[2]) < 0.06; }, hint: (i) => [hudT(gvView(i.p), 0.3, 0.42, 'the rise needs v_z', 'hint')] },
    { test: (x, i) => near3(x, i.p, 0.2), hint: (i) => [hudT(gvView(i.p), 0.3, 0.42, 'v is not p', 'hint')] },
  ],
}));

P.push(defineProbe<GV, number>({
  id: 'rigid.log-se3/screw-pitch', concept: 'rigid.log-se3', pattern: 'set-value', prompt: 'B turns and rises. Set the pitch h.', difficulty: 2,
  generate: gvGen,
  scene: (i) => scene3([...gvBase(i), hudT(gvView(i.p), -0.9, 0.54, 'h = slide per radian')], gvView(i.p)),
  widget: () => ({ k: 'value', min: -1, max: 1, step: 0.01, display: 'slider', start: 1 }),
  tolerance: 0.03,
  truth: (i) => Number((dot([0, 0, i.s], i.p) / gvTh(i)).toFixed(4)),
  reveal: (i) => [hudT(gvView(i.p), 0.3, 0.9, `h = ${n(i.s * i.p[2])} / ${n(gvTh(i))} ≈ ${n(dot([0, 0, i.s], i.p) / gvTh(i))}`, 'truth'),
    { k: 'segment3', a: [i.p[0], i.p[1], 0], b: i.p, role: 'truth', width: 4 }],
  hints: (i) => [
    [ring3(i.p, 0.2), { k: 'segment3', a: [i.p[0], i.p[1], 0], b: i.p, role: 'hint', width: 3 }, hudT(gvView(i.p), 0.3, 0.9, 'how far along ω?', 'hint')],
    [hudT(gvView(i.p), 0.3, 0.78, 'slide = ω·p', 'hint')],
    [hudT(gvView(i.p), 0.3, 0.66, `ω·p = ${n(i.s * i.p[2])}`, 'hint')],
    [hudT(gvView(i.p), 0.3, 0.54, `h = ω·p / ${n(gvTh(i))}`, 'hint')],
  ],
  misconceptions: [
    { test: (x, i) => Math.abs(x - i.s * i.p[2]) < 0.03, hint: (i) => [hudT(gvView(i.p), 0.3, 0.42, 'divide by θ', 'hint')] },
    { test: (x, i) => Math.abs(x + (i.s * i.p[2]) / gvTh(i)) < 0.03, hint: (i) => [hudT(gvView(i.p), 0.3, 0.42, 'along ω or against?', 'hint')] },
    { test: (x) => Math.abs(x) < 0.03, hint: (i) => [hudT(gvView(i.p), 0.3, 0.42, 'B rose: a slide', 'hint')] },
  ],
}));

const VLG = cam(6.6, [0.8, 1.2, 1.2]);
const PYTH: readonly V3[] = [[0, 3, 4], [3, 0, 4], [0, 4, 3], [1, 2, 2], [2, 1, 2], [2, 2, 1], [0, 0.6, 0.8], [0, 1.2, 1.6], [1.2, 1.6, 0], [1, 1.5, 3], [0, 2.4, 3.2]];
P.push(defineProbe<{ p: V3 }, number>({
  id: 'rigid.log-se3/pure-slide', concept: 'rigid.log-se3', pattern: 'set-value', prompt: 'R = I. What is θ?', difficulty: 2,
  generate: (r) => ({ p: r.pick(PYTH) }),
  scene: ({ p }) => scene3([
    { k: 'floor', size: 5, step: 1 },
    f3(I4, 'given', 'A', 0.8), f3(homog(I3, p), 'given', 'B', 0.8),
    { k: 'arrow3', from: [0, 0, 0], to: p, role: 'accent', width: 4, label: 'p' },
    hudT(VLG, -0.9, 0.9, `p = ${fv(p)}`, 'accent'), hudT(VLG, -0.9, 0.78, 'R = I'),
    hudT(VLG, -0.9, 0.66, 'ξ = (v, 0), |v| = 1'),
  ], VLG),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ p }) => logSE3(homog(I3, p)).theta,
  reveal: ({ p }) => [hudT(VLG, 0.35, 0.9, `θ = |p| = ${n(clean(norm(p)))}`, 'truth'), { k: 'arrow3', from: [0, 0, 0], to: p, role: 'truth', width: 5 }],
  hints: ({ p }) => [
    [ring3(p, 0.25)],
    [hudT(VLG, 0.35, 0.78, 'unit v: θ = length', 'hint')],
    [{ k: 'path3', pts: [[0, 0, 0], [p[0], 0, 0], [p[0], p[1], 0], p], role: 'hint' }],
    [hudT(VLG, 0.35, 0.66, `θ² = ${p[0]}² + ${p[1]}² + ${p[2]}²`, 'hint')],
  ],
  misconceptions: [{ test: (x, { p }) => Math.abs(x - (p[0] + p[1] + p[2])) < 0.2 && Math.abs(norm(p) - (p[0] + p[1] + p[2])) > 0.4, hint: () => [hudT(VLG, 0.35, 0.54, 'length, not a sum', 'hint')] }],
}));

// The other half of the R = I case: the unit slide direction v = p / |p|.
P.push(defineProbe<{ p: V3 }, V3>({
  id: 'rigid.log-se3/unit-direction', concept: 'rigid.log-se3', pattern: 'place-point', prompt: 'R = I. Drag the tip of v.', difficulty: 2,
  generate: (r) => ({ p: r.pick(PYTH.filter((p) => norm(p) >= 2)) }),
  scene: ({ p }) => scene3([
    { k: 'floor', size: 5, step: 1 },
    f3(I4, 'given', 'A', 0.8), f3(homog(I3, p), 'given', 'B', 0.8),
    { k: 'arrow3', from: [0, 0, 0], to: p, role: 'accent', width: 4, label: 'p' },
    hudT(VLG, -0.9, 0.9, `p = ${fv(p)}`, 'accent'), hudT(VLG, -0.9, 0.78, 'R = I'),
    hudT(VLG, -0.9, 0.66, 'ξ = (v, 0), |v| = 1'),
  ], VLG),
  widget: () => ({ k: 'point3', start: [1.5, -1, 0.5], snap: 0.05 }),
  live: (_i, x) => [{ k: 'arrow3', from: [0, 0, 0], to: x, role: 'pred', width: 3 }],
  truth: ({ p }) => cl3(sc3(p, 1 / logSE3(homog(I3, p)).theta)),
  reveal: ({ p }) => [{ k: 'arrow3', from: [0, 0, 0], to: sc3(p, 1 / norm(p)), role: 'truth', width: 5, label: 'v' }, hudT(VLG, 0.35, 0.9, `v = p / ${n(clean(norm(p)))}`, 'truth')],
  hints: ({ p }) => [
    [ring3(p, 0.25)],
    [hudT(VLG, 0.35, 0.78, 'v points along p', 'hint')],
    [{ k: 'sphere3', c: [0, 0, 0], r: 1, role: 'hint', opacity: 0.15 }, hudT(VLG, 0.35, 0.66, 'length exactly 1', 'hint')],
    [hudT(VLG, 0.35, 0.54, `|p| = ${n(clean(norm(p)))}`, 'hint')],
  ],
  misconceptions: [
    { test: (x, { p }) => near3(x, p, 0.3), hint: () => [hudT(VLG, 0.35, 0.42, 'unit length', 'hint')] },
    { test: (x, { p }) => near3(x, sc3(p, -1 / norm(p)), 0.2), hint: () => [hudT(VLG, 0.35, 0.42, 'toward B, not away', 'hint')] },
  ],
}));

const VFL = cam(5.2, [0, 0, 0.8]);
// The same motion has other exponential coordinates: (−ω, 2π − θ) flips the axis; (ω, θ − 2π) keeps it and turns backwards.
P.push(defineProbe<{ ax: Ax; s: number; q: V3; th: number; neg: boolean }, V3>({
  id: 'rigid.log-se3/flip-direction', concept: 'rigid.log-se3', pattern: 'place-point', prompt: 'Use 2π − θ. Where does ω point?', difficulty: 3,
  promptFor: ({ neg }) => (neg ? 'Use θ − 2π. Where does ω point?' : 'Use 2π − θ. Where does ω point?'),
  generate: (r) => ({ ax: r.pick(AXES), s: r.sign(), q: [r.pick([-0.5, 0.5]), r.pick([-0.5, 0.5]), 1], th: r.pick([90, 60, 120]), neg: r.int(0, 9) < 3 }),
  scene: ({ ax, s, q, th, neg }) => {
    const w = sc3(AX[ax], s), R = axisRot(ax, s * th * DEG), g1 = homog(R, ad3(q, mulV(R, sc3(q, -1))));
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      f3(I4, 'given', 'start', 0.8), f3(g1, 'accent', 'end', 0.8),
      { k: 'axis3', point: q, dir: w, length: 3.4, role: 'fixed', dash: true },
      { k: 'arrow3', from: q, to: ad3(q, w), role: 'given', width: 4, label: 'ω' },
      hudT(VFL, -0.9, 0.9, `θ = ${th}° about ω`), hudT(VFL, -0.9, 0.78, neg ? `now θ′ = −${360 - th}°` : `now θ′ = ${360 - th}°`, 'accent'),
    ], VFL);
  },
  widget: ({ ax, q }) => ({ k: 'point3', start: ad3(q, sc3(AX[others(ax)[0]], 0.6)), snap: 0.05 }),
  truth: ({ ax, s, q, neg }) => cl3(ad3(q, sc3(AX[ax], neg ? s : -s))),
  reveal: ({ ax, s, q, th, neg }) => [{ k: 'arrow3', from: q, to: ad3(q, sc3(AX[ax], neg ? s : -s)), role: 'truth', width: 4, label: neg ? 'ω′ = ω' : 'ω′ = −ω' },
    { k: 'path3', pts: arc3(q, sc3(AX[ax], s), sc3(AX[others(ax)[0]], 0.9), -(360 - th) * DEG, 30), role: 'truth' }],
  hints: ({ ax, s, q, th, neg }) => {
    const w = sc3(AX[ax], s), o = AX[others(ax)[0]];
    return [
      [ring3(q, 0.2), note3(up(q, -0.3), 'axis line stays')],
      [{ k: 'path3', pts: arc3(q, w, sc3(o, 0.7), th * DEG), role: 'hint' }, hudT(VFL, 0.35, 0.9, 'short way: θ', 'hint')],
      [{ k: 'path3', pts: arc3(q, w, sc3(o, 0.9), -(360 - th) * DEG, 30), role: 'hint' }, hudT(VFL, 0.35, 0.78, 'long way round', 'hint')],
      [hudT(VFL, 0.35, 0.66, neg ? 'θ′ < 0: turn backwards' : 'θ′ > 0: right-hand rule', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { ax, s, q, neg }) => !neg && near3(p, ad3(q, sc3(AX[ax], s)), 0.2), hint: () => [hudT(VFL, 0.35, 0.54, 'same ω: wrong end', 'hint')] },
    { test: (p, { ax, s, q, neg }) => neg && near3(p, ad3(q, sc3(AX[ax], -s)), 0.2), hint: () => [hudT(VFL, 0.35, 0.54, 'negative θ′ already flips', 'hint')] },
  ],
}));

// ═════════════ rigid.log-se3-invertible ═════════════
const VK = cam(4.4, [0, 0, 0.3]);
type KV = { v: V3; par: boolean; perp: boolean };
const kvPool = (ax: Ax): KV[] => {
  const w = AX[ax], [a, b] = others(ax), A = AX[a], B = AX[b];
  const mk = (v: V3): KV => { const c = cross(w, v), d = dot(w, v); return { v, par: norm(c) < 1e-9, perp: Math.abs(d) < 1e-9 }; };
  return [sc3(w, 1), sc3(w, -0.8), A, sc3(B, -1), cl3(ad3(sc3(A, 0.7), sc3(B, 0.7))), cl3(ad3(sc3(A, 0.7), sc3(w, 0.7))), cl3(ad3(sc3(B, -0.6), sc3(w, 0.8)))].map(mk);
};
// mode 0: kernel of ω̂ · mode 1: range of ω̂ · mode 2: kernel of I − e^(ω̂θ) (Rx = x: only the axis line, for 0 < θ < 2π).
const HK_RULE = ['rule: ω̂ x = 0', 'rule: x = ω̂ u', 'rule: (I − e^(ω̂θ)) x = 0'];
const hkFits = (ax: Ax, mode: 0 | 1 | 2, th: number, v: V3) => (mode === 0 ? norm(mulV(hat(AX[ax]), v)) < 1e-9 : mode === 1 ? Math.abs(dot(AX[ax], v)) < 1e-9 : norm(sub(v, mulV(rotAbout(AX[ax], th * DEG), v))) < 1e-9);
P.push(defineProbe<{ ax: Ax; mode: 0 | 1 | 2; th: number; idx: number[] }, number[]>({
  id: 'rigid.log-se3-invertible/hat-kernel', concept: 'rigid.log-se3-invertible', pattern: 'pick-picture', prompt: 'Pick every arrow that fits the rule.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ ax: r.pick(['z', 'x'] as Ax[]), mode: r.pick([0, 1, 2] as const), th: r.pick([90, 180, 270]), idx: r.shuffle([0, 1, 2, 3, 4, 5, 6]).slice(0, 4) }), ({ ax, mode, th, idx }) => {
    const k = idx.filter((i) => hkFits(ax, mode, th, kvPool(ax)[i]!.v)).length; return k >= 1 && k <= 3;
  }),
  scene: ({ ax, mode, th }) => {
    const o = AX[others(ax)[0]];
    return scene3([
      { k: 'floor', size: 3, step: 0.5 },
      { k: 'axis3', point: [0, 0, 0], dir: AX[ax], length: 3, role: 'fixed', dash: true },
      { k: 'arrow3', from: [0, 0, 0], to: AX[ax], role: 'accent', width: 5, label: 'ω' },
      ...(mode === 2 ? [{ k: 'path3', pts: arc3([0, 0, 0], AX[ax], sc3(o, 0.8), th * DEG, 24), role: 'accent' } as El3] : []),
      hudT(VK, -0.9, 0.9, HK_RULE[mode]!, 'accent'),
      hudT(VK, -0.9, 0.78, mode === 0 ? 'ω̂ sends x to 0' : mode === 1 ? 'ω̂ can reach x' : `θ = ${th}°: R x = x?`),
    ], VK);
  },
  widget: ({ ax, idx }) => ({ k: 'pick', options: idx.map((i) => scene3([
    { k: 'floor', size: 2, step: 0.5 },
    { k: 'axis3', point: [0, 0, 0], dir: AX[ax], length: 2.4, role: 'fixed', dash: true },
    { k: 'arrow3', from: [0, 0, 0], to: sc3(AX[ax], 0.5), role: 'accent', width: 4 },
    { k: 'arrow3', from: [0, 0, 0], to: kvPool(ax)[i]!.v, role: 'given', width: 7, label: 'x' },
  ], cam(2.5, [0, 0, 0.25]))) }),
  truth: ({ ax, mode, th, idx }) => idx.map((i, k) => (hkFits(ax, mode, th, kvPool(ax)[i]!.v) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ ax, mode }) => [mode !== 1 ? { k: 'segment3', a: sc3(AX[ax], -1.4), b: sc3(AX[ax], 1.4), role: 'truth', width: 4 } : { k: 'plane3', point: [0, 0, 0], normal: AX[ax], size: 2.4, role: 'truth', opacity: 0.3 },
    hudT(VK, 0.35, 0.9, mode === 0 ? 'along ω only' : mode === 1 ? 'plane across ω' : 'R x = x: axis', 'truth')],
  hints: ({ ax, mode, th }) => {
    const o = AX[others(ax)[0]];
    if (mode === 2) return [
      [hudT(VK, 0.35, 0.78, 'R x = x?', 'hint')],
      [{ k: 'path3', pts: arc3([0, 0, 0], AX[ax], sc3(o, 1.1), th * DEG, 24), role: 'hint' }, { k: 'arrow3', from: [0, 0, 0], to: sc3(o, 1.1), role: 'hint', width: 3 }],
      [hudT(VK, 0.35, 0.66, 'off-axis arrows swing', 'hint')],
      [{ k: 'segment3', a: sc3(AX[ax], -1.4), b: sc3(AX[ax], 1.4), role: 'hint', width: 3 }, hudT(VK, 0.35, 0.54, 'axis line only', 'hint')],
    ];
    return [
      [hudT(VK, 0.35, 0.78, 'ω̂ x = ω × x', 'hint')],
      [hudT(VK, 0.35, 0.66, mode === 0 ? 'cross is 0 when…' : 'ω × u is ⊥ ω', 'hint')],
      [mode === 0 ? { k: 'segment3', a: sc3(AX[ax], -1.4), b: sc3(AX[ax], 1.4), role: 'hint', width: 3 } : { k: 'plane3', point: [0, 0, 0], normal: AX[ax], size: 2.4, role: 'hint', opacity: 0.25 }],
      [hudT(VK, 0.35, 0.54, mode === 0 ? 'parallel to ω' : 'no part along ω', 'hint')],
    ];
  },
  misconceptions: [{ test: (s, { ax, mode, th, idx }) => s.some((k) => (mode === 2 ? !hkFits(ax, mode, th, kvPool(ax)[idx[k]!]!.v) : mode === 1 ? kvPool(ax)[idx[k]!]!.par : kvPool(ax)[idx[k]!]!.perp)), hint: ({ mode }) => [hudT(VK, 0.35, 0.42, mode === 0 ? 'that one is ⊥ ω' : mode === 1 ? 'that one is ∥ ω' : 'that one swings round', 'hint')] }],
}));

P.push(defineProbe<{ v: V2; th: number }, V2>({
  id: 'rigid.log-se3-invertible/i-minus-r', concept: 'rigid.log-se3-invertible', pattern: 'place-vector', prompt: 'Draw (I − e^(ω̂θ)) v.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ v: r.pick([[1, 0], [0, 1], [1, 1], [-1, 1], [2, 0], [0, -2], [1, -1], [-2, 0]] as V2[]), th: r.pick([90, -90, 180]) }), ({ v, th }) => th !== 180 || Math.hypot(...v) <= 1.5),
  scene: ({ v, th }) => grid([-4.5, -3, 4.5, 3],
    ...pin([0, 0], th, 'accent'),
    { k: 'arrow', from: [0, 0], to: v, role: 'given', width: 3.5, label: 'v' },
    txt([-3.1, 2.6], `θ = ${deg(th)}`, 22), txt([-3.1, 2.0], 'ω out of page', 15), txt([2.9, 2.6], 'v ⊥ ω', 18)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ v, th }) => { const R = expSO3z(th); const Rv = mulV(R, [v[0], v[1], 0]); return c2([v[0] - Rv[0]!, v[1] - Rv[1]!]); },
  reveal: ({ v, th }) => { const Rv = c2(rv(th * DEG, v)); return [truthArrow([0, 0], c2([v[0] - Rv[0], v[1] - Rv[1]]), 'v − R v'), { k: 'arrow', from: Rv, to: v, role: 'truth', dash: true }]; },
  hints: ({ v, th }) => {
    const a = Math.atan2(v[1], v[0]), L = Math.hypot(...v), Rv = c2(rv(th * DEG, v));
    return [
      [ring(v, 0.3)],
      [note([2.9, 2.1], 'v minus R v', 16)],
      turnArrow([0, 0], L, a, a + th * DEG * 0.9, 'hint'),
      [{ k: 'arrow', from: [0, 0], to: Rv, role: 'hint', width: 2.5, label: 'R v' }],
    ];
  },
  misconceptions: [
    { test: (t, { v, th }) => { const Rv = rv(th * DEG, v); return near2(t, [Rv[0] - v[0], Rv[1] - v[1]], 0.3); }, hint: () => [note([2.9, -2.6], 'v first, minus R v', 15)] },
    { test: (t, { v, th }) => near2(t, rv(th * DEG, v), 0.3), hint: () => [note([2.9, -2.6], 'that is just R v', 15)] },
  ],
}));
const expSO3z = (th: number) => rotZ(th * DEG);

const THS: readonly [number, string][] = [[0, '0'], [PI / 2, 'π/2'], [PI, 'π'], [(3 * PI) / 2, '3π/2'], [2 * PI, '2π'], [PI / 3, 'π/3'], [(5 * PI) / 3, '5π/3']];
const aMat = (w: V3, th: number): Mat => addM(mul(subM(I3, rotAbout(w, th)), hat(w)), [0, 1, 2].map((i) => [0, 1, 2].map((j) => w[i]! * w[j]! * th)));
const dial = (th: number, s: string): Scene2 => scene2([-2, -1.5, 2, 1.5],
  { k: 'circle', c: [0, 0], r: 1, role: 'fixed', dash: true },
  { k: 'segment', a: [0, 0], b: [1, 0], role: 'fixed', width: 2 },
  ...(th > 0 ? turnArrow([0, 0], 0.7, 0, th, 'given') : []),
  { k: 'segment', a: [0, 0], b: [Math.cos(th), Math.sin(th)], role: 'given', width: 3 },
  { k: 'text', at: [1.45, 1.1], text: `θ = ${s}`, size: 22, role: 'given' });
P.push(defineProbe<{ idx: number[] }, number[]>({
  id: 'rigid.log-se3-invertible/pick-theta', concept: 'rigid.log-se3-invertible', pattern: 'pick-picture', prompt: 'Pick every θ where A can be inverted.', difficulty: 3,
  generate: (r) => until(r, (r) => ({ idx: r.shuffle([0, 1, 2, 3, 4, 5, 6]).slice(0, 4) }), ({ idx }) => { const k = idx.filter((i) => i === 0 || i === 4).length; return k >= 1; }),
  scene: () => scene2([-4.5, -2.6, 4.5, 2.6],
    txt([0, 1.9], 'A = (I − e^(ω̂θ)) ω̂ + ω ωᵀ θ', 26),
    txt([-2.2, 0.6], 'across ω', 16), txt([2.2, 0.6], 'along ω', 16),
    { k: 'arrow', from: [-2.0, 0.95], to: [-0.6, 1.6], role: 'fixed', dash: true }, { k: 'arrow', from: [2.0, 0.95], to: [1.2, 1.6], role: 'fixed', dash: true }),
  widget: ({ idx }) => ({ k: 'pick', options: idx.map((i) => dial(THS[i]![0], THS[i]![1])) }),
  truth: ({ idx }) => idx.map((i, k) => (Math.abs(det(aMat([0, 0, 1], THS[i]![0]))) > 1e-6 ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -1.6], 'every θ strictly in (0, 2π)', 20)],
  hints: () => [
    [box([-0.15, 1.9], 2.1, 0.5), box([1.19, 1.9], 0.95, 0.5)],
    [note([-2.2, 0.1], 'turn moves it', 15), note([2.2, 0.1], 'scaled by θ', 15)],
    [note([-2.2, -0.4], 'zero if R = I', 15), note([2.2, -0.4], 'zero if θ = 0', 15),
      // a full turn lands back on the start ray: R = I again
      { k: 'circle', c: [-3.6, -1.75], r: 0.5, role: 'hint', dash: true }, { k: 'segment', a: [-3.6, -1.75], b: [-3.1, -1.75], role: 'hint', width: 3 },
      ...turnArrow([-3.6, -1.75], 0.32, 0.15, 2 * PI - 0.05, 'hint'), note([-2.5, -1.75], 'R = I', 15)],
    [note([0, -1.0], 'R = I at 0, 2π', 16)],
  ],
  misconceptions: [
    { test: (s, { idx }) => idx.includes(2) && !s.some((k) => idx[k] === 2), hint: () => [note([0, -2.2], 'π is fine: R ≠ I', 15)] },
    { test: (s, { idx }) => s.some((k) => idx[k] === 4), hint: () => [note([0, -2.2], '2π: R = I again', 15)] },
    { test: (s, { idx }) => s.some((k) => idx[k] === 0), hint: () => [note([0, -2.2], 'θ = 0: A = 0', 15)] },
  ],
}));

// ═════════════ rigid.twist-absolute-relative ═════════════
const poleOf = (g: Pose2): V2 => { const { xi } = logSE3(homog(rotZ(g.t), [g.x, g.y, 0])); const q = cross(xi.slice(3), xi.slice(0, 3)); return [q[0]!, q[1]!]; };
const LINK: V2[] = [[-0.2, -0.25], [1.5, -0.25], [1.5, 0.25], [-0.2, 0.25]];
P.push(defineProbe<{ q: V2; al: number; g0: Pose2 }, V2>({
  id: 'rigid.twist-absolute-relative/relative-axis', concept: 'rigid.twist-absolute-relative', pattern: 'place-point', prompt: 'Drag the axis of B(0) → B(α).', difficulty: 3,
  generate: (r) => until(r, (r) => ({ q: [r.int(-2, 2), r.int(-1, 1)] as V2, al: r.pick([90, -90]), g0: PZ(r.pick([0, 45, -45, 90]) * DEG, r.int(-2, 3), r.int(-2, 2)) }), ({ q, al, g0 }) => {
    const g1 = turnAbout(q, al * DEG, g0), d = Math.hypot(g0.x - q[0], g0.y - q[1]);
    return d >= 1.4 && d <= 2.6 && Math.hypot(g1.x, g1.y) >= 1.2 && Math.hypot(g0.x, g0.y) >= 1.2 && Math.abs(g1.x) <= 3.6 && Math.abs(g1.y) <= 2.3 && Math.abs(g0.y) <= 2.3 && Math.abs(g0.x) <= 3.6 && Math.hypot(...sub(poleOf(g1), q) as unknown as V2) >= 1;
  }),
  scene: ({ q, al, g0 }) => {
    const g1 = cp(turnAbout(q, al * DEG, g0));
    return grid([-4.5, -3, 4.5, 3],
      fr(PZ(0, 0, 0), 'fixed', 'A', 0.8),
      { k: 'body', pose: g0, shape: LINK, role: 'fixed', opacity: 0.35 }, fr(cp(g0), 'given', 'B(0)', 0.7, true),
      { k: 'body', pose: g1, shape: LINK, role: 'given', opacity: 0.5 }, fr(g1, 'given', 'B(α)', 0.7),
      txt([-3.2, 2.6], `α = ${deg(al)}`, 20));
  },
  widget: () => ({ k: 'point', start: [4, -2.6], snap: 0.5 }),
  truth: ({ q, al, g0 }) => {
    const G0 = homog(rotZ(g0.t), [g0.x, g0.y, 0]), g1 = turnAbout(q, al * DEG, g0), G1 = homog(rotZ(g1.t), [g1.x, g1.y, 0]);
    const { xi } = logSE3(mul(G1, invSE3(G0))); const c = cross(xi.slice(3), xi.slice(0, 3)); return c2([c[0]!, c[1]!]);
  },
  reveal: ({ q, al, g0 }) => [truthPoint(q, 'joint axis'), ...pin(q, al, 'truth'), ...swingArc(q, g0, al * DEG)],
  hints: ({ q, al, g0 }) => {
    const g1 = turnAbout(q, al * DEG, g0);
    return [
      [ring([g0.x, g0.y], 0.35), ring([g1.x, g1.y], 0.35), note([2.9, 2.6], 'from B(0), not A', 15)],
      [note([2.9, 2.15], 'equidistant from both', 15)],
      [bisector([g0.x, g0.y], [g1.x, g1.y]), note([2.9, 1.7], `the link turned ${deg(al)}`, 15)],
      [...secondBisector(q, g0, g1), note([2.9, 1.25], 'tips: lines cross', 15)],
    ];
  },
  misconceptions: [{ test: (s, { q, al, g0 }) => near2(s, poleOf(turnAbout(q, al * DEG, g0)), 0.4), hint: () => [note([2.9, -2.6], 'that moves A → B(α)', 15)] }],
}));

const r2 = (x: number) => Math.round(x * 100) / 100;
P.push(defineProbe<{ q: V2; al: number; g0: Pose2; order: number[] }, number>({
  id: 'rigid.twist-absolute-relative/simpler', concept: 'rigid.twist-absolute-relative', pattern: 'pick-picture', prompt: 'Which ξ moves B(0) to B(α)?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ q: [r.pick([1, 2, -1]), r.pick([0, 1])] as V2, al: r.pick([90, -90]), g0: PZ(r.pick([45, 30, -45]) * DEG, r.pick([2, 3]), r.pick([-1, 1])), order: r.shuffle([0, 1, 2, 3]) }),
    ({ q, al, g0 }) => { const g1 = turnAbout(q, al * DEG, g0); return Math.abs(g1.x) <= 3.6 && Math.abs(g1.y) <= 2.3 && Math.hypot(g0.x - q[0], g0.y - q[1]) >= 1; }),
  scene: ({ q, al, g0 }) => {
    const g1 = cp(turnAbout(q, al * DEG, g0));
    return grid([-4.5, -3, 4.5, 3],
      fr(PZ(0, 0, 0), 'fixed', 'A', 0.8), ...pin(q, al, 'accent'),
      { k: 'text', at: [q[0] - 0.4, q[1] - 0.55], text: `q = ${fv(q)}`, size: 14, role: 'accent' },
      { k: 'body', pose: g0, shape: LINK, role: 'fixed', opacity: 0.35 }, fr(cp(g0), 'given', 'B(0)', 0.7, true),
      { k: 'body', pose: g1, shape: LINK, role: 'given', opacity: 0.5 }, fr(g1, 'given', 'B(α)', 0.7),
      txt([-3.2, 2.6], `α = ${deg(al)}, ω = ±z`, 18));
  },
  widget: ({ q, al, g0, order }) => {
    const s = Math.sign(al), w: V3 = [0, 0, s], qq: V3 = [q[0], q[1], 0];
    const rel = revoluteTwist(w, qq), g1 = turnAbout(q, al * DEG, g0);
    const { xi } = logSE3(homog(rotZ(g1.t), [g1.x, g1.y, 0]));
    const cards = [[rel.slice(0, 3), w], [xi.slice(0, 3).map(r2), xi.slice(3).map(r2)], [qq, w], [cross(w, qq), w]] as (readonly number[])[][];
    return { k: 'choice', options: order.map((k) => sixCard(cards[k]![0]!.map((x) => n(clean(x))), cards[k]![1]!.map((x) => n(clean(x))))) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ q, al }) => [truthText([2.4, -2.5], `v = −ω × q`, 20), ...pin(q, al, 'truth')],
  hints: ({ q }) => [
    [ring(q, 0.4)],
    [note([2.6, 2.6], 'relative: joint axis', 15)],
    [note([2.6, 2.15], 'ω along ±z', 15)],
    [note([2.6, 1.7], 'v = −ω × q', 17)],
  ],
  misconceptions: [
    { test: (k, { order }) => order[k] === 1, hint: () => [note([2.6, -1.9], 'that starts at A', 15)] },
    { test: (k, { order }) => order[k] === 3, hint: () => [note([2.6, -1.9], 'sign: −ω × q', 15)] },
  ],
}));

const VAR = cam(5.6, [0.6, 0.4, 0.7]);
P.push(defineProbe<{ ax: Ax; q: V3 }, V3>({
  id: 'rigid.twist-absolute-relative/set-v', concept: 'rigid.twist-absolute-relative', pattern: 'place-point', prompt: 'Drag the tip of v for this joint.', difficulty: 3,
  generate: (r) => until(r, (r) => { const ax = r.pick(AXES); const [a, b] = others(ax); const q = ad3(sc3(AX[a], r.pick([1, 1.5, -1])), sc3(AX[b], r.pick([0, 0, 1]))); return { ax, q: cl3(q) }; },
    ({ ax, q }) => { const v = sc3(cross(AX[ax], q), -1); return norm(v) >= 1 && v[2] >= -0.2 && q[2] >= 0; }),
  scene: ({ ax, q }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    f3(I4, 'given', 'A', 0.7),
    { k: 'axis3', point: q, dir: AX[ax], length: 3.6, role: 'accent', dash: true },
    { k: 'point3', at: q, role: 'accent', size: 0.06, label: 'q' },
    { k: 'arrow3', from: q, to: ad3(q, sc3(AX[ax], 0.8)), role: 'accent', width: 3, label: 'ω' },
    hudT(VAR, -0.9, 0.9, `q = ${fv(q)}`, 'accent'), hudT(VAR, -0.9, 0.78, `ω = ${fv(AX[ax])}`),
    hudT(VAR, -0.9, 0.66, 'v starts at A'),
  ], VAR),
  widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.05 }),
  truth: ({ ax, q }) => cl3(revoluteTwist(AX[ax], q).slice(0, 3)),
  reveal: ({ ax, q }) => [{ k: 'arrow3', from: [0, 0, 0], to: cl3(revoluteTwist(AX[ax], q).slice(0, 3)), role: 'truth', width: 4, label: 'v = −ω × q' }],
  hints: ({ ax, q }) => {
    const foot = sc3(AX[ax], -dot(AX[ax], q)), r0 = sub([0, 0, 0], q) as unknown as V3, rp = sub(r0, sc3(AX[ax], dot(AX[ax], r0))) as unknown as V3;
    return [
      [ring3([0, 0, 0], 0.2), note3([0.1, 0.1, -0.35], 'origin’s velocity')],
      [hudT(VAR, 0.35, 0.9, 'A’s origin circles axis', 'hint')],
      [{ k: 'path3', pts: arc3(ad3(q, foot), AX[ax], rp, 2 * PI, 40), role: 'hint' }],
      [{ k: 'path3', pts: arc3(ad3(q, foot), AX[ax], rp, 0.6, 8), role: 'hint' }, hudT(VAR, 0.35, 0.78, 'tangent, ω-way round', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { ax, q }) => near3(p, cross(AX[ax], q), 0.25), hint: () => [hudT(VAR, 0.35, 0.66, 'sign: −ω × q', 'hint')] },
    { test: (p, { q }) => near3(p, q, 0.25), hint: () => [hudT(VAR, 0.35, 0.66, 'v is not q', 'hint')] },
  ],
}));

// ═════════════ rigid.screw-motion ═════════════
const VSM = cam(5.8, [0.3, 0.3, 0.9]);
type SAx = 'z' | 'x';
/** A dashed drop from a raised axis point to the floor (depth cue). */
const drop = (q: V3): El3[] => (q[2] > 0.05 ? [{ k: 'segment3', a: q, b: [q[0], q[1], 0], role: 'fixed', dash: true }, { k: 'point3', at: [q[0], q[1], 0], role: 'fixed', size: 0.04 }] : []);
const screwG = (ax: SAx, q: V3, th: number, d: number, g0: Mat): Mat => {
  const R = axisRot(ax, th), T = homog(R, ad3(sub(q, mulV(R, q)) as unknown as V3, sc3(AX[ax], d)));
  return mul(T, g0);
};
P.push(defineProbe<{ ax: SAx; q: V3; th: number; d: number; p0: V3 }, Mat>({
  id: 'rigid.screw-motion/place-frame', concept: 'rigid.screw-motion', pattern: 'place-frame', prompt: 'Turn, then slide along the axis.', difficulty: 3,
  generate: (r) => until(r, (r) => { const ax = r.pick(['z', 'x'] as SAx[]); return { ax, q: (ax === 'z' ? [r.int(-1, 0), r.int(0, 1), 0] : [0, r.int(-1, 0), 1]) as V3, th: r.pick([90, -90]), d: r.pick([0.5, 1]), p0: [r.int(0, 1), r.int(0, 1), 0.5] as V3 }; },
    ({ ax, q, th, d, p0 }) => { const off = sub(p0, q), along = dot(off, AX[ax]), e = transOf(screwG(ax, q, th * DEG, d, homog(I3, p0))); return norm(sub(off, sc3(AX[ax], along))) >= 0.9 && e[2] >= 0.2; }),
  scene: ({ ax, q, th, d, p0 }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    f3(I4, 'fixed', 'A', 0.5),
    { k: 'axis3', point: q, dir: AX[ax], length: 4.4, role: 'accent', dash: true }, ...drop(q),
    { k: 'arrow3', from: ad3(q, sc3(AX[ax], 1.3)), to: ad3(q, sc3(AX[ax], 1.9)), role: 'accent', width: 3, label: 'axis' },
    f3(homog(I3, p0), 'given', 'start', 0.8),
    hudT(VSM, -0.9, 0.9, `turn ${deg(th)}`, 'accent'), hudT(VSM, -0.9, 0.78, `slide ${n(d)} along`, 'accent'),
  ], VSM),
  widget: ({ p0 }) => ({ k: 'frame3', start: homog(I3, p0) }),
  truth: ({ ax, q, th, d, p0 }) => screwG(ax, q, th * DEG, d, homog(I3, p0)),
  reveal: ({ ax, q, th, d, p0 }) => [f3(screwG(ax, q, th * DEG, d, homog(I3, p0)), 'truth', 'end', 0.8)],
  hints: ({ ax, q, th, p0 }) => {
    const foot = ad3(q, sc3(AX[ax], dot(sub(p0, q), AX[ax]))), rad = sub(p0, foot) as unknown as V3;
    return [
      [ring3(foot, 0.15), note3(up(foot, 0.3), 'measure from axis')],
      [{ k: 'path3', pts: arc3(foot, AX[ax], rad, th * DEG * 0.5), role: 'hint' }],
      [hudT(VSM, 0.35, 0.9, 'turn, then slide', 'hint')],
      [{ k: 'point3', at: ad3(foot, mulV(axisRot(ax, th * DEG), rad)), role: 'hint', size: 0.06, label: 'after turn' }],
    ];
  },
  misconceptions: [
    { test: (g, { ax, q, th, p0 }) => near3(transOf(g), transOf(screwG(ax, q, th * DEG, 0, homog(I3, p0))), 0.25), hint: () => [hudT(VSM, 0.35, 0.78, 'now slide too', 'hint')] },
    { test: (g, { ax, th, d, p0 }) => near3(transOf(g), ad3(mulV(axisRot(ax, th * DEG), p0), sc3(AX[ax], d)), 0.25), hint: () => [hudT(VSM, 0.35, 0.78, 'axis not at 0', 'hint')] },
  ],
}));

type MK = 'screw' | 'perp' | 'offaxis' | 'tilt';
const VSC = cam(5, [0.2, 0.2, 0.8]);
const motionCard = (k: MK, th: number): Scene3 => {
  const q: V3 = [0, 0, 0], p0: V3 = [1, 0, 0.3], g0 = homog(I3, p0);
  const g1 = k === 'screw' ? screwG('z', q, th, 1, g0)
    : k === 'perp' ? mul(homog(I3, [0, 1, 0]), screwG('z', q, th, 0, g0))
      : k === 'offaxis' ? screwG('z', [1.6, 0.4, 0], th, 1, g0)
        : screwG('x', [0, 0, 0.3], th, 1, g0);
  return scene3([
    { k: 'floor', size: 3, step: 0.5 },
    { k: 'axis3', point: q, dir: [0, 0, 1], length: 3, role: 'accent', dash: true },
    f3(g0, 'fixed', undefined, 0.6, true), f3(g1, 'given', undefined, 0.7),
    { k: 'segment3', a: p0, b: transOf(g1), role: 'fixed', dash: true },
  ], cam(4.6, [0.2, 0.1, 0.8]));
};
P.push(defineProbe<{ th: number; order: MK[] }, number>({
  id: 'rigid.screw-motion/which-is-screw', concept: 'rigid.screw-motion', pattern: 'pick-picture', prompt: 'Which is a screw about this axis?', difficulty: 2,
  generate: (r) => ({ th: r.pick([90, -90]), order: r.shuffle(['screw', 'perp', 'offaxis', 'tilt'] as MK[]) }),
  scene: ({ th }) => scene3([
    { k: 'floor', size: 3, step: 0.5 },
    { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 3, role: 'accent', dash: true },
    f3(homog(I3, [1, 0, 0.3]), 'given', 'start', 0.6),
    hudT(VSC, -0.9, 0.9, `θ = ${deg(th)}, d = 1`), hudT(VSC, -0.9, 0.78, 'the dashed axis', 'accent'),
  ], VSC),
  widget: ({ th, order }) => ({ k: 'choice', options: order.map((k) => motionCard(k, th * DEG)) }),
  truth: ({ order }) => order.indexOf('screw'),
  reveal: ({ th }) => [{ k: 'path3', pts: Array.from({ length: 21 }, (_, i) => transOf(screwG('z', [0, 0, 0], (th * DEG * i) / 20, i / 20, homog(I3, [1, 0, 0.3])))), role: 'truth' }, f3(screwG('z', [0, 0, 0], th * DEG, 1, homog(I3, [1, 0, 0.3])), 'truth', 'end', 0.6)],
  hints: ({ th }) => [
    [ring3([1, 0, 0.3], 0.18)],
    [hudT(VSC, 0.35, 0.9, 'turn about axis', 'hint')],
    [hudT(VSC, 0.35, 0.78, 'slide along it', 'hint')],
    [{ k: 'path3', pts: arc3([0, 0, 0.3], [0, 0, 1], [1, 0, 0], th * DEG * 0.5), role: 'hint' }, hudT(VSC, 0.35, 0.66, 'same distance kept', 'hint')],
  ],
  misconceptions: [
    { test: (k, { order }) => order[k] === 'perp', hint: () => [hudT(VSC, 0.35, 0.54, 'slide along axis', 'hint')] },
    { test: (k, { order }) => order[k] === 'offaxis', hint: () => [hudT(VSC, 0.35, 0.54, 'other axis', 'hint')] },
    { test: (k, { order }) => order[k] === 'tilt', hint: () => [hudT(VSC, 0.35, 0.54, 'z must stay put', 'hint')] },
  ],
}));

const SD = 6;
P.push(defineProbe<{ k: number; ph: number }, number[]>({
  id: 'rigid.screw-motion/side-wave', concept: 'rigid.screw-motion', pattern: 'sketch-curve', prompt: 'Sketch the dot’s side view.', difficulty: 2,
  generate: (r) => ({ k: r.pick([1, 1.5, 2]), ph: r.pick([0, 180]) }),
  scene: ({ k, ph }) => scene2([-1.4, -2.1, 7.2, 2.5],
    { k: 'arrow', from: [-0.2, 0], to: [6.8, 0], role: 'accent', dash: true, width: 2 }, { k: 'text', at: [6.7, -0.35], text: 's', size: 15, role: 'accent' },
    { k: 'arrow', from: [-0.6, -1.6], to: [-0.6, 1.8], role: 'fixed', width: 1.5 }, { k: 'text', at: [-0.95, 1.7], text: 'side', size: 14, role: 'fixed' },
    { k: 'text', at: [-0.9, 1], text: '1', size: 13, role: 'fixed' }, { k: 'text', at: [-0.9, -1], text: '−1', size: 13, role: 'fixed' },
    ...ticks([[2, '2'], [4, '4'], [6, '6']]),
    { k: 'point', at: [0, ph === 0 ? 1 : -1], role: 'given', size: 7, label: 'dot' },
    { k: 'segment', a: [0, 0], b: [0, ph === 0 ? 1 : -1], role: 'fixed', dash: true },
    txt([3, 2.25], `${n(k)} turns while sliding ${SD}`, 18)),
  widget: () => ({ k: 'sketch', from: 0, to: SD, samples: 41, yMin: -1.6, yMax: 1.6 }),
  truth: ({ k, ph }) => samples((s) => { const g = screwG('x', [0, 0, 0], (2 * PI * k * s) / SD, s, I4); return applySE3(g, [0, 0, ph === 0 ? 1 : -1])[2]; }, 0, SD, 41).map((y) => clean(y)),
  reveal: ({ k, ph }) => [{ k: 'curve', f: (s) => Math.cos((2 * PI * k * s) / SD + ph * DEG), from: 0, to: SD, role: 'truth', width: 3 }],
  hints: ({ k, ph }) => [
    [ring([0, ph === 0 ? 1 : -1], 0.3)],
    [note([5.3, 1.75], 'a helix, side-on', 15)],
    [{ k: 'segment', a: [0, 1], b: [SD, 1], role: 'hint', dash: true }, { k: 'segment', a: [0, -1], b: [SD, -1], role: 'hint', dash: true }],
    [...hdots([[SD / k, ph === 0 ? 1 : -1]]), note([SD / k, ph === 0 ? 1.35 : -1.35], 'one turn', 14)],
  ],
  misconceptions: [{ test: (p, { k }) => k !== 1 && rmsTo(p, (s) => Math.cos((2 * PI * s) / SD), 0, SD) < 0.3, hint: ({ k }) => [note([3, -1.85], `${n(k)} turns, not 1`, 15)] }],
}));

// ═════════════ rigid.screw-pitch ═════════════
const BOLTS: readonly [number, number][] = [[2, 1], [4, 1], [4, 2], [5, 1], [2, 0.5], [3, 1.5]];
P.push(defineProbe<{ b: number }, number>({
  id: 'rigid.screw-pitch/bolt', concept: 'rigid.screw-pitch', pattern: 'set-value', prompt: 'Set the bolt’s pitch h.', difficulty: 1,
  generate: (r) => ({ b: r.int(0, BOLTS.length - 1) }),
  scene: ({ b }) => {
    const [th, d] = BOLTS[b]!, thread = Array.from({ length: 13 }, (_, i): V2 => [-1.6 + i * 0.3, i % 2 === 0 ? 0.55 : 0.75]);
    return scene2([-4.5, -2.6, 4.5, 2.6],
      { k: 'polyline', pts: [[-1.6, -0.55], [2.0, -0.55], [2.0, 0.55], [-1.6, 0.55]], closed: true, fill: true, role: 'fixed', opacity: 0.5 },
      { k: 'polyline', pts: thread, role: 'fixed', width: 1.5 }, { k: 'polyline', pts: thread.map(([x, y]) => [x + 0.15, -y]), role: 'fixed', width: 1.5 },
      { k: 'polyline', pts: [[-2.4, -0.9], [-1.6, -0.9], [-1.6, 0.9], [-2.4, 0.9]], closed: true, fill: true, role: 'given' },
      { k: 'segment', a: [-3.6, 0], b: [3.6, 0], role: 'accent', dash: true },
      ...turnArrow([-2.9, 0], 0.9, PI * 0.6, PI * 1.6, 'accent'),
      { k: 'text', at: [-3.4, 1.4], text: `θ = ${th} rad`, size: 20, role: 'accent' },
      { k: 'arrow', from: [2.0, -1.3], to: [2.0 + d * 1.2, -1.3], role: 'accent', width: 3 }, { k: 'text', at: [2.0 + d * 0.6, -1.75], text: `d = ${n(d)}`, size: 20, role: 'accent' });
  },
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.05, display: 'slider', start: 0 }),
  truth: ({ b }) => { const [th, d] = BOLTS[b]!; return clean(d / th); },
  reveal: ({ b }) => { const [th, d] = BOLTS[b]!; return [truthText([0, 2.1], `h = ${n(d)} / ${th} = ${n(clean(d / th))}`, 24)]; },
  hints: ({ b }) => [
    [ring([2.0 + BOLTS[b]![1] * 0.6, -1.3], 0.5), ring([-2.9, 0.9], 0.5)],
    [note([2.6, 2.2], 'slide per radian', 16)],
    [note([2.6, 1.7], 'h = d / θ', 18)],
    [note([2.6, 1.2], `${n(BOLTS[b]![1])} shared over ${BOLTS[b]![0]}`, 15)],
  ],
  misconceptions: [
    { test: (x, { b }) => Math.abs(x - clean(BOLTS[b]![0] / BOLTS[b]![1])) < 0.03 || (BOLTS[b]![0] / BOLTS[b]![1] > 1 && x === 1), hint: () => [note([2.6, -2.2], 'd on top', 15)] },
    { test: (x, { b }) => Math.abs(x - BOLTS[b]![1]) < 0.03 && BOLTS[b]![0] !== 1, hint: () => [note([2.6, -2.2], 'divide by θ', 15)] },
  ],
}));

const VPP = cam(5.6, [0, 0, 1.1]);
P.push(defineProbe<{ h: number; k: number; a: number }, V3>({
  id: 'rigid.screw-pitch/place-point', concept: 'rigid.screw-pitch', pattern: 'place-point', prompt: 'Place the dot after the screw.', difficulty: 2,
  generate: (r) => ({ h: r.pick([0.2, 0.1, 0.15]), k: r.pick([1, 2, 3]), a: r.pick([0, 90, 180, 270]) }),
  scene: ({ h, k, a }) => {
    const p0: V3 = cl3([Math.cos(a * DEG), Math.sin(a * DEG), 0.2]);
    return scene3([
      { k: 'floor', size: 3.4, step: 0.5 },
      { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 4.4, role: 'accent', dash: true },
      { k: 'arrow3', from: [0, 0, 2.2], to: [0, 0, 2.7], role: 'accent', width: 3, label: 'ω' },
      { k: 'path3', pts: arc3([0, 0, 0.2], [0, 0, 1], [1, 0, 0], 2 * PI, 40), role: 'fixed', closed: true },
      { k: 'point3', at: p0, role: 'given', size: 0.08, label: 'dot' },
      hudT(VPP, -0.9, 0.9, `h = ${n(h)}`, 'accent'), hudT(VPP, -0.9, 0.78, `θ = ${k === 1 ? '' : k}π`, 'accent'),
    ], VPP);
  },
  widget: ({ a }) => ({ k: 'point3', start: cl3([Math.cos(a * DEG), Math.sin(a * DEG), 0.2]), snap: 0.05 }),
  truth: ({ h, k, a }) => cl3(applySE3(expTwist(screwTwist([0, 0, 1], [0, 0, 0], h), k * PI), [Math.cos(a * DEG), Math.sin(a * DEG), 0.2])),
  reveal: ({ h, k, a }) => [{ k: 'path3', pts: Array.from({ length: 41 }, (_, i) => applySE3(expTwist(screwTwist([0, 0, 1], [0, 0, 0], h), (k * PI * i) / 40), [Math.cos(a * DEG), Math.sin(a * DEG), 0.2])), role: 'truth' }],
  hints: ({ h, k, a }) => {
    const p0: V3 = [Math.cos(a * DEG), Math.sin(a * DEG), 0.2];
    return [
      [ring3(p0, 0.15)],
      [hudT(VPP, 0.35, 0.9, 'rise = h θ', 'hint')],
      [hudT(VPP, 0.35, 0.78, k % 2 === 0 ? 'even π: same side' : 'odd π: opposite', 'hint')],
      [{ k: 'path3', pts: Array.from({ length: 21 }, (_, i) => applySE3(expTwist(screwTwist([0, 0, 1], [0, 0, 0], h), (PI * i) / 20), p0)), role: 'hint' }, hudT(VPP, 0.35, 0.66, 'first π shown', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { h, k, a }) => Math.abs(p[2] - (0.2 + h * k)) < 0.1 && h * k * (PI - 1) > 0.15, hint: () => [hudT(VPP, 0.35, 0.54, 'θ in radians: × π', 'hint')] },
    { test: (p, { k, a }) => near2(p, k % 2 === 0 ? [-Math.cos(a * DEG), -Math.sin(a * DEG)] : [Math.cos(a * DEG), Math.sin(a * DEG)], 0.3), hint: () => [hudT(VPP, 0.35, 0.54, 'count half turns', 'hint')] },
  ],
}));

type PK = 'door' | 'drawer' | 'bolt';
const PITCH_TXT = ['h = 0', '0 < h < ∞', 'h = ∞'];
P.push(defineProbe<{ kind: PK }, number>({
  id: 'rigid.screw-pitch/which-pitch', concept: 'rigid.screw-pitch', pattern: 'pick-picture', prompt: 'What is the pitch of this motion?', difficulty: 1,
  generate: (r) => ({ kind: r.pick(['door', 'drawer', 'bolt'] as PK[]) }),
  scene: ({ kind }) => {
    if (kind === 'drawer') return scene2([-4.5, -2.6, 4.5, 2.6],
      { k: 'polyline', pts: [[-3, -1.5], [0, -1.5], [0, 1.5], [-3, 1.5]], closed: true, role: 'fixed', width: 3 },
      { k: 'body', pose: PZ(0, 0.4, 0), shape: [[-2.6, -1.2], [0.6, -1.2], [0.6, 1.2], [-2.6, 1.2]], role: 'given', opacity: 0.6 },
      { k: 'arrow', from: [1.3, 0], to: [3.2, 0], role: 'accent', width: 3.5, label: 'slides out' }, txt([-1.5, 2.1], 'a drawer', 18));
    if (kind === 'door') return scene2([-4.5, -2.6, 4.5, 2.6],
      { k: 'segment', a: [-4, -1.5], b: [-2, -1.5], role: 'fixed', width: 5 }, { k: 'segment', a: [1, -1.5], b: [4, -1.5], role: 'fixed', width: 5 },
      { k: 'body', pose: PZ(PI / 3, -2, -1.5), shape: [[0, -0.1], [3, -0.1], [3, 0.1], [0, 0.1]], role: 'given' },
      { k: 'body', pose: PZ(0, -2, -1.5), shape: [[0, -0.1], [3, -0.1], [3, 0.1], [0, 0.1]], role: 'fixed', opacity: 0.3 },
      ...pin([-2, -1.5], 1, 'accent'), ...turnArrow([-2, -1.5], 2.4, 0.15, PI / 3, 'accent'), txt([0, 2.1], 'a door, from above', 18));
    return scene2([-4.5, -2.6, 4.5, 2.6],
      { k: 'polyline', pts: [[-1.6, -0.55], [2.0, -0.55], [2.0, 0.55], [-1.6, 0.55]], closed: true, fill: true, role: 'fixed', opacity: 0.5 },
      { k: 'polyline', pts: Array.from({ length: 13 }, (_, i): V2 => [-1.6 + i * 0.3, i % 2 === 0 ? 0.55 : 0.75]), role: 'fixed', width: 1.5 },
      { k: 'polyline', pts: [[-2.4, -0.9], [-1.6, -0.9], [-1.6, 0.9], [-2.4, 0.9]], closed: true, fill: true, role: 'given' },
      ...turnArrow([-2.9, 0], 0.9, PI * 0.6, PI * 1.6, 'accent'), { k: 'arrow', from: [2.0, -1.3], to: [3.2, -1.3], role: 'accent', width: 3, label: 'advances' }, txt([0, 2.1], 'a bolt', 18));
  },
  widget: () => ({ k: 'choice', options: PITCH_TXT.map((s) => textCard(s, 30)) }),
  truth: ({ kind }) => ['door', 'bolt', 'drawer'].indexOf(kind),
  reveal: ({ kind }) => [truthText([0, -2.25], kind === 'door' ? 'turn only: h = 0' : kind === 'drawer' ? 'slide only: h = ∞' : 'both: finite h', 20)],
  hints: ({ kind }) => [
    [note([3.0, 2.1], 'turn? slide? both?', 15)],
    [note([3.0, 1.65], 'h = slide ÷ turn', 15)],
    [note([3.0, 1.2], kind === 'door' ? 'slide is 0' : kind === 'drawer' ? 'turn is 0' : 'neither is 0', 15)],
    [note([3.0, 0.75], kind === 'door' ? '0 ÷ θ' : kind === 'drawer' ? 'd ÷ 0' : 'd ÷ θ', 18)],
  ],
  misconceptions: [{ test: (k, { kind }) => kind === 'drawer' && k === 0, hint: () => [note([3.0, -2.2], 'no turn: h = ∞', 15)] }],
}));

// ═════════════ rigid.screw-transform ═════════════
const VST = cam(5.8, [0.2, 0.3, 0.9]);
const screwPt = (ax: SAx, q: V3, h: number, th: number, p: V3): V3 => cl3(applySE3(expTwist(screwTwist(AX[ax], q, h), th), p));
P.push(defineProbe<{ ax: SAx; q: V3; h: number; th: number; p: V3 }, V3>({
  id: 'rigid.screw-transform/point-lands', concept: 'rigid.screw-transform', pattern: 'place-point', prompt: 'Where does the screw send p?', difficulty: 3,
  generate: (r) => until(r, (r) => { const ax = r.pick(['z', 'x'] as SAx[]); return { ax, q: (ax === 'z' ? [r.int(-1, 0), r.int(0, 1), 0] : [0, r.int(-1, 0), 1]) as V3, h: r.pick([0.5, 0.25]), th: r.pick([90, -90, 180]), p: [r.int(0, 1), r.int(0, 1), r.pick([0.5, 1])] as V3 }; },
    ({ ax, q, p }) => { const off = sub(p, q), along = dot(off, AX[ax]); const rr = norm(sub(off, sc3(AX[ax], along))); return rr >= 0.9 && rr <= 1.8; }),
  scene: ({ ax, q, h, th, p }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    f3(I4, 'fixed', 'A', 0.5),
    { k: 'axis3', point: q, dir: AX[ax], length: 4.4, role: 'accent', dash: true }, ...drop(q),
    { k: 'point3', at: q, role: 'accent', size: 0.05, label: 'q' },
    { k: 'arrow3', from: ad3(q, sc3(AX[ax], 1.3)), to: ad3(q, sc3(AX[ax], 1.9)), role: 'accent', width: 3, label: 'ω' },
    { k: 'point3', at: p, role: 'given', size: 0.08, label: 'p' },
    hudT(VST, -0.9, 0.9, `θ = ${deg(th)}, h = ${n(h)}`, 'accent'), hudT(VST, -0.9, 0.78, `q = ${fv(q)}`),
  ], VST),
  widget: ({ p }) => ({ k: 'point3', start: p, snap: 0.05 }),
  truth: ({ ax, q, h, th, p }) => screwPt(ax, q, h, th * DEG, p),
  reveal: ({ ax, q, h, th, p }) => [{ k: 'path3', pts: Array.from({ length: 21 }, (_, i) => screwPt(ax, q, h, (th * DEG * i) / 20, p)), role: 'truth' }, { k: 'point3', at: screwPt(ax, q, h, th * DEG, p), role: 'truth', size: 0.08 }],
  hints: ({ ax, q, th, p }) => {
    const foot = ad3(q, sc3(AX[ax], dot(sub(p, q), AX[ax]))), rad = sub(p, foot) as unknown as V3;
    return [
      [ring3(foot, 0.15), note3(up(foot, 0.3), 'p − q from here')],
      [{ k: 'path3', pts: arc3(foot, AX[ax], rad, th * DEG * 0.5), role: 'hint' }],
      [hudT(VST, 0.35, 0.9, 'then rise hθ', 'hint')],
      [{ k: 'point3', at: ad3(foot, mulV(axisRot(ax, th * DEG), rad)), role: 'hint', size: 0.06, label: 'after turn' }],
    ];
  },
  misconceptions: [
    { test: (s, { ax, q, th, p }) => near3(s, screwPt(ax, q, 0, th * DEG, p), 0.25), hint: () => [hudT(VST, 0.35, 0.78, 'add slide hθ', 'hint')] },
    { test: (s, { ax, h, th, p }) => near3(s, screwPt(ax, [0, 0, 0], h, th * DEG, p), 0.25), hint: () => [hudT(VST, 0.35, 0.78, 'turn about q', 'hint')] },
  ],
}));

const ST_TILES = ['subtract q', 'turn by R', 'add q back', 'slide hθω'];
const stValid = (o: readonly number[]) => { const at = (k: number) => o.indexOf(k); return at(0) < at(1) && at(1) < at(2); };
P.push(defineProbe<{ shown: number[] }, number[]>({
  id: 'rigid.screw-transform/order', concept: 'rigid.screw-transform', pattern: 'order-steps', prompt: 'Order the steps of the screw.', difficulty: 2,
  generate: (r) => ({ shown: until(r, (r) => scramble(r, 4), (s) => !stValid(s)) }),
  scene: () => {
    const q: V2 = [-1.5, -0.8], p: V2 = [0.5, -0.4], Rp = rv(PI / 2, [p[0] - q[0], p[1] - q[1]]);
    return grid([-4.5, -2.6, 4.5, 2.6],
      ...pin(q, 1, 'accent'), { k: 'text', at: [q[0] - 0.35, q[1] - 0.55], text: 'axis at q', size: 14, role: 'accent' },
      { k: 'point', at: p, role: 'given', size: 7, label: 'p' },
      { k: 'point', at: [q[0] + Rp[0], q[1] + Rp[1]], role: 'fixed', size: 6, label: 'lands' },
      txt([0, 2.2], 'p ↦ q + R(p − q) + hθω', 24));
  },
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => ST_TILES[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  judge: (o, { shown }) => { const ok = stValid((o as number[]).map((i) => shown[i]!)); return { ok, err: ok ? 0 : 1 }; },
  reveal: () => [truthText([0, -2.2], 'slide fits anywhere', 18)],
  hints: () => [
    [box([0.1, 2.2], 3.6, 0.55)],
    [note([-3.4, 1.4], 'innermost first', 15)],
    [note([-3.4, 0.95], 'p − q is inside', 15)],
    [note([3, 1.4], 'slide commutes', 15)],
  ],
  misconceptions: [{ test: (o, { shown }) => { const m = (o as number[]).map((i) => shown[i]!); return m.indexOf(1) < m.indexOf(0); }, hint: () => [note([3, -2.2], 'R turns about 0', 15)] }],
}));

P.push(defineProbe<{ ax: SAx; q: V3; h: number; th: number; a: number }, V3>({
  id: 'rigid.screw-transform/on-axis', concept: 'rigid.screw-transform', pattern: 'place-point', prompt: 'Where does a point on the axis land?', difficulty: 2,
  generate: (r) => { const ax = r.pick(['z', 'x'] as SAx[]); return { ax, q: (ax === 'z' ? [r.int(-1, 1), r.int(0, 1), 0] : [0, r.int(-1, 1), 1]) as V3, h: r.pick([0.5, 1, -0.5]), th: r.pick([90, 180]), a: r.pick([0.5, 1]) }; },
  scene: ({ ax, q, h, th, a }) => {
    const p = ad3(q, sc3(AX[ax], ax === 'z' ? a : a - 0.5));
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      f3(I4, 'fixed', 'A', 0.5),
      { k: 'axis3', point: q, dir: AX[ax], length: 5, role: 'accent', dash: true }, ...drop(q),
      { k: 'arrow3', from: ad3(q, sc3(AX[ax], 1.8)), to: ad3(q, sc3(AX[ax], 2.3)), role: 'accent', width: 3, label: 'ω' },
      { k: 'point3', at: p, role: 'given', size: 0.09, label: 'p' },
      hudT(VST, -0.9, 0.9, `θ = ${deg(th)}, h = ${n(h)}`, 'accent'), hudT(VST, -0.9, 0.78, 'p on axis'),
    ], VST);
  },
  widget: ({ ax, q, a }) => ({ k: 'point3', start: ad3(q, sc3(AX[ax], ax === 'z' ? a : a - 0.5)), snap: 0.05 }),
  truth: ({ ax, q, h, th, a }) => screwPt(ax, q, h, th * DEG, ad3(q, sc3(AX[ax], ax === 'z' ? a : a - 0.5))),
  reveal: ({ ax, q, h, th, a }) => { const p = ad3(q, sc3(AX[ax], ax === 'z' ? a : a - 0.5)); return [{ k: 'arrow3', from: p, to: screwPt(ax, q, h, th * DEG, p), role: 'truth', width: 4, label: 'hθ ω' }]; },
  hints: ({ ax, q, a }) => {
    const p = ad3(q, sc3(AX[ax], ax === 'z' ? a : a - 0.5));
    return [
      [ring3(p, 0.18)],
      [hudT(VST, 0.35, 0.9, 'p − q ∥ ω', 'hint')],
      [hudT(VST, 0.35, 0.78, 'R leaves it alone', 'hint')],
      [hudT(VST, 0.35, 0.66, 'only slide remains', 'hint')],
    ];
  },
  misconceptions: [
    { test: (s, { ax, q, a }) => near3(s, ad3(q, sc3(AX[ax], ax === 'z' ? a : a - 0.5)), 0.2), hint: () => [hudT(VST, 0.35, 0.54, 'it still slides', 'hint')] },
    { test: (s, { ax, q, h, th, a }) => near3(s, ad3(q, sc3(AX[ax], (ax === 'z' ? a : a - 0.5) - h * th * DEG)), 0.2), hint: () => [hudT(VST, 0.35, 0.54, 'mind h’s sign', 'hint')] },
  ],
}));
