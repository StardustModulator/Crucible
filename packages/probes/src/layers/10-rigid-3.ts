// Rigid body motion, part 3: poses, SE(3), homogeneous transforms, twists, exponentials, logs and screws.
// Every probe is a picture of frames moving, points carried or axes turning; truths come from @crucible/math.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, shuffled, scramble, n, PI, DEG, v3,
  type El2, type El3, type V2, type V3, type Pose2, type Scene2, type Scene3, type Rng, type ProbeDef,
} from '../kit.ts';
import {
  rotX, rotY, rotZ, homog, mul, mulV, transpose, cross, dot, add, sub, scale, norm, hat, inv, identity, addM, subM,
  expTwist, revoluteTwist, screwTwist, logSE3, invSE3, applySE3, rotOf, transOf, rotationAngle, type Mat, type Twist,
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
  return [0, 1, 2].map((i) => v.target[i]! + r[i]! * sx * h * 2.0 + u[i]! * sy * h) as unknown as V3;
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

P.push(defineProbe<{ ax: Ax; d: number }, V3>({
  id: 'rigid.cayley/draw-vector', concept: 'rigid.cayley', pattern: 'place-point', prompt: 'Where is the tip of a?', difficulty: 3,
  generate: (r) => ({ ax: r.pick(AXES), d: r.pick(CAY_DEG) }),
  scene: ({ ax, d }) => {
    const o = sc3(AX[others(ax)[0]], 1.1), R = axisRot(ax, d * DEG);
    return scene3([
      { k: 'floor', size: 3, step: 0.5 },
      f3(I4, 'fixed', undefined, 1.1, true),
      f3(homog(R, [0, 0, 0]), 'given', undefined, 1.1),
      { k: 'axis3', point: [0, 0, 0], dir: AX[ax], length: 4.4, role: 'accent' },
      { k: 'path3', pts: arc3([0, 0, 0], AX[ax], o, d * DEG), role: 'accent' },
      t3(v3(mulV(rotAbout(AX[ax], (d * DEG) / 2), sc3(o, 1.25))), `θ = ${deg(d)}`, 'accent'),
      hudT(VC, -0.9, 0.9, 'R = (I − â)⁻¹(I + â)'),
      hudT(VC, -0.9, 0.78, 'dashed: before'),
    ], VC);
  },
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ ax, d }) => cayA(ax, d),
  reveal: ({ ax, d }) => { const a = cayA(ax, d); return [{ k: 'arrow3', from: [0, 0, 0], to: a, role: 'truth', width: 4, label: `a = ${fv(a.map((x) => Number(x.toFixed(2))))}` }]; },
  hints: ({ ax, d }) => [
    [ring3([0, 0, 0], 0.22), note3(sc3(AX[ax], 1.9), 'a lies here')],
    [nudge3([0, 0, 0], sc3(AX[ax], Math.sign(d) * 0.8), 'right-hand side')],
    tanTable(VC, 0.5, 0.9),
    [hudT(VC, -0.9, 0.6, `‖a‖ = tan ${Math.abs(d) / 2}°`, 'hint')],
  ],
  misconceptions: [
    { test: (p, { ax, d }) => near3(p, sc3(cayA(ax, d), -1), 0.2), hint: () => [hudT(VC, -0.9, 0.48, 'right-hand rule', 'hint')] },
    { test: (p, { ax, d }) => near3(p, sc3(AX[ax], d * DEG), 0.2), hint: () => [hudT(VC, -0.9, 0.48, 'length tan(θ/2), not θ', 'hint')] },
    { test: (p, { ax, d }) => Math.abs(d) !== 90 && near3(p, sc3(AX[ax], Math.sign(d)), 0.2), hint: () => [hudT(VC, -0.9, 0.48, 'not unit: tan(θ/2)', 'hint')] },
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
    { test: (g, { t }) => nearR(g, turnR(t)) && near3(transOf(g), [0, 0, 0], 0.3), hint: () => [hudT(VP, 0.4, 0.9, 'slide by p_ab too', 'hint')] },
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
  misconceptions: [{ test: (p) => p.includes(3), hint: () => [hudT(VS, 0.35, 0.66, 'the axes did not turn', 'hint')] }],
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
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'stretch' || kinds[i] === 'shrink'), hint: () => [hudT(VF, 0.3, 0.42, 'axes must be unit', 'hint')] },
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
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, -1.3], 'it stays on the table', 16)] },
    { test: (p, { order }) => order[p] === 0, hint: () => [note([0, -1.3], 'it can turn too', 16)] },
  ],
}));
