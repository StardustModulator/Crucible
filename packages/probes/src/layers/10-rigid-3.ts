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
P.push(defineProbe<{ L: string[]; shown: number[] }, number[]>({
  id: 'rigid.compose-transforms/order-chain', concept: 'rigid.compose-transforms', pattern: 'order-steps', prompt: 'Order the factors of the chain.', difficulty: 2,
  generate: (r) => ({ L: r.shuffle(['a', 'b', 'c', 'd', 'e']).slice(0, 4), shown: scramble(r, 3) }),
  scene: ({ L }) => scene2([-4.5, -2.8, 4.5, 2.8],
    ...CH_POS.map((g, i) => fr(g, i === 0 ? 'fixed' : 'given', L[i]!.toUpperCase(), 0.8)),
    ...[0, 1, 2].flatMap((i): El2[] => {
      const a = CH_POS[i]!, b = CH_POS[i + 1]!, m: V2 = [(a.x + b.x) / 2, (a.y + b.y) / 2];
      return [{ k: 'arrow', from: [a.x, a.y], to: [b.x - (b.x - a.x) * 0.12, b.y - (b.y - a.y) * 0.12], role: 'fixed', dash: true }, txt([m[0] - 0.3, m[1] + 0.35], `g_${L[i]}${L[i + 1]}`, 16)];
    }),
    txt([0, 2.35], `g_${L[0]}${L[3]} = ?`, 28)),
  widget: ({ L, shown }) => ({ k: 'order', tiles: shown.map((k) => `g_${L[k]}${L[k + 1]}`) }),
  truth: ({ shown }) => [0, 1, 2].map((k) => shown.indexOf(k)),
  reveal: ({ L }) => [truthText([0, -2.35], `g_${L[0]}${L[1]} g_${L[1]}${L[2]} g_${L[2]}${L[3]}`, 24)],
  hints: ({ L }) => [
    [box([0, 2.35], 2.8, 0.75)],
    [note([0, -1.7], `start from ${L[0]!.toUpperCase()}`, 16)],
    [note([0, -2.15], 'inner letters meet', 16)],
    [note([0, -2.55], `g_${L[0]}${L[1]} · …`, 18)],
  ],
  misconceptions: [{ test: (o, { shown }) => o.map((j) => shown[j]).join() === '2,1,0', hint: () => [note([2.8, -1.7], 'base end leftmost', 15)] }],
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
      [fr(PZ(st.t, o.x, o.y), 'hint', `then ${sdeg(Math.round(to.t / DEG))}`, 0.8)],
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
const BF: Record<'s' | 't' | 'o', Pose2> = { s: PZ(0, -3.2, -1.6), t: PZ(PI / 4, -0.4, 1.0), o: PZ(-PI / 3, 2.8, -0.6) };
P.push(defineProbe<{ u: 'so' | 'to' | 'st'; opts: string[]; answer: number; swap: number }, number>({
  id: 'rigid.base-tool-object/which-product', concept: 'rigid.base-tool-object', pattern: 'pick-picture', prompt: 'Which product gives the missing pose?', difficulty: 2,
  generate: (r) => { const u = r.pick(['so', 'to', 'st'] as const), [t, ...w] = BTO_ANS[u]; const { options, answer } = shuffled(r, t, w); return { u, opts: options, answer, swap: options.indexOf(w[0]!) }; },
  scene: ({ u }) => scene2([-4.5, -2.8, 4.5, 2.8],
    fr(BF.s, 'fixed', 'S', 0.8), fr(BF.t, 'given', 'T', 0.8), fr(BF.o, 'given', 'O', 0.8),
    ...(['st', 'to', 'so'] as const).flatMap((k): El2[] => {
      const a = BF[k[0] as 's']!, b = BF[k[1] as 's']!, m: V2 = [(a.x + b.x) / 2, (a.y + b.y) / 2 + (k === 'so' ? -0.35 : 0.35)];
      return [{ k: 'arrow', from: [a.x, a.y], to: [b.x - (b.x - a.x) * 0.1, b.y - (b.y - a.y) * 0.1], role: k === u ? 'accent' : 'given', dash: k === u, width: 2.5 }, txt(m, k === u ? `g_${k} = ?` : `g_${k}`, 17, k === u ? 'accent' : 'given')];
    })),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((s) => textCard(s, 24)) }),
  truth: ({ answer }) => answer,
  reveal: ({ u }) => [truthText([0, 2.4], `g_${u} = ${BTO_ANS[u][0]}`, 24)],
  hints: ({ u }) => [
    [ring([(BF[u[0] as 's'].x + BF[u[1] as 's'].x) / 2, (BF[u[0] as 's'].y + BF[u[1] as 's'].y) / 2], 0.6)],
    [note([0, 2.4], 'follow the arrows', 16)],
    [note([0, -2.0], 'inner letters meet', 16)],
    [note([0, -2.5], u === 'so' ? 'S → T → O' : u === 'to' ? 'T → S → O' : 'S → O → T', 18)],
  ],
  misconceptions: [{ test: (k, { swap }) => k === swap, hint: () => [note([2.8, 2.4], 'order matters', 15)] }],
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
  hints: ({ th }) => [
    [note([2.8, 2.25], 'undo the turn', 16)],
    [note([2.8, 1.8], `rotation: Rᵀ = R(${deg(-th)})`, 15)],
    [note([2.8, 1.35], 'shift: in B’s axes', 15)],
    [note([2.8, 0.9], 'check: g⁻¹ g = I', 15)],
  ],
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
    { test: (g, { l1, h, th }) => near3(transOf(g), mulV(rotZ(th * DEG), [0, l1, h]), 0.3), hint: () => [hudT(VL, 0.35, 0.78, 'the axis is offset', 'hint')] },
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
  misconceptions: [{ test: (k, { order }) => order[k] === 1, hint: () => [hudT(VL, 0.35, 0.54, 'turn about the line', 'hint')] }],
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
  misconceptions: [{ test: (p) => rmsTo(p, () => 0, 0, 2 * PI) < 0.3, hint: () => [note([3.2, -1.95], 'P is off the axis', 15)] }],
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
  const s = [1, 2, -1, 0][kind]!, t: V2 = [v[0] * s, v[1] * s];
  return scene2([-2.6, -1.6, 2.6, 1.6], { k: 'point', at: [0, 0], role: 'given', size: 6, label: 'p' },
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
  widget: ({ q0, p, order }) => { const v = cross([0, 0, 1], sub(p, q0)), L = Math.hypot(v[0]!, v[1]!); const v2d: V2 = [(v[0]! / L) * 0.7, (v[1]! / L) * 0.7]; return { k: 'choice', options: order.map((k) => velCard(v2d, k)) }; },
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
    { test: (k, { order }) => order[k] === 2, hint: () => [note([2.8, -2.4], 'axis is not at 0', 15)] },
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
  misconceptions: [{ test: (k, { kind }) => kind === 2 && k === 1, hint: () => [note([2.8, -1.8], 'axis is off origin', 15)] }],
}));
