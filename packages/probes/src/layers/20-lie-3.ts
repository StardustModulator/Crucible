// Lie groups, part 3: atlases by translation, second-kind coordinates, group actions and orbits,
// conjugation, Ad and Ad*, lifted actions, SE(3) acting on points and velocities, screw subgroups,
// exp onto / not one-to-one, velocities in the algebra (body = left, spatial = right), wrenches as
// covectors and their coadjoint change of frame, frame-invariant metrics on Rⁿ and metrics on manifolds.
// Pictures: planar poses as frames, turns as curls, twists as spin centres / axes, forces as arrows.
// Given rates / generators are violet (accent); the learner's guess is red.
import {
  defineProbe, scene2, scene3, ring, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, n, PI, DEG, scramble,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type ProbeDef, type Rng, type Pose2,
} from '../kit.ts';
import {
  cross, norm, mul, mulV, homog, rotX, rotY, rotZ, expSO3, expTwist, screwTwist, identity, logSO3,
  angleDiff, wrap, rotOf, transOf, rotationAngle, transpose, maxAbsDiff, type Mat,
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
const u2 = (t: number): V2 => [Math.cos(t), Math.sin(t)];
const dist2 = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const perp = (a: V2): V2 => [-a[1], a[0]];
/** Signed angle a − b, wrapped to (−π, π]. */
const angleDiffS = (a: number, b: number) => wrap(a - b);
const xs = (a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => a + ((b - a) * i) / (k - 1));
/** Rejection sampling with a cap: the last attempt is returned if nothing passes. */
function tryGen<T>(_r: Rng, make: () => T, ok: (x: T) => boolean, cap = 80): T {
  let x = make();
  for (let k = 0; k < cap && !ok(x); k++) x = make();
  return x;
}
const inBox = (p: V2, b: Box4, m = 0.5) => p[0] >= b[0] + m && p[0] <= b[2] - m && p[1] >= b[1] + m && p[1] <= b[3] - m;

const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, dash = false, closed = false, fill = false): El2 =>
  ({ k: 'polyline', pts, role, width, ...(dash ? { dash } : {}), ...(closed ? { closed } : {}), ...(fill ? { fill } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', width = 2, dash = false, fill = false): El2 => ({ k: 'circle', c, r, role, width, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcR = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', dash = false): El2 => ({ k: 'arc', c, r, a0, a1, role, ...(dash ? { dash } : {}) });
const rectP = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const grid = (labels = 1): El2 => ({ k: 'grid', step: 1, role: 'fixed', labels });
const fr = (p: Pose2, role: Role = 'given', label?: string, len = 0.9, dash = false): El2 => ({ k: 'frame', pose: p, role, len, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const card = (view: Box4, ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 22, role: Role = 'given'): Scene2 => card([-2.4, -1.1, 2.4, 1.1], txt([0, 0], s, size, role));
/** A curled arrow about c (counter-clockwise for s > 0). */
function spin(c: V2, s: number, role: Role = 'accent', r = 0.5, label?: string): El2[] {
  if (Math.abs(s) < 1e-9) return [];
  const a0 = 0.25 * PI, a1 = a0 + Math.sign(s) * 1.5 * PI, back = a1 - Math.sign(s) * 0.35;
  return [arcR(c, r, Math.min(a0, back), Math.max(a0, back), role), arr(c2(add2(c, mul2(u2(back), r))), c2(add2(c, mul2(u2(a1), r))), role, undefined, 2.5),
    ...(label ? [txt([c[0], c[1] + r + 0.35], label, 15, role)] : [])];
}
/** A matrix drawn as text in world units (so hint boxes can sit on rows, columns or entries). */
const tmPos = (at: V2, nr: number, nc: number, i: number, j: number, cw: number, ch: number): V2 =>
  [at[0] + (j - (nc - 1) / 2) * cw, at[1] - (i - (nr - 1) / 2) * ch];
function tmat(at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cw = 0.7, ch = 0.55, size = 17): El2[] {
  const nr = rows.length, nc = rows[0]!.length, w = (nc * cw) / 2 + 0.05, h = (nr * ch) / 2;
  const x0 = at[0] - w, x1 = at[0] + w, yt = at[1] + h, yb = at[1] - h;
  return [
    poly([[x0 + 0.14, yt], [x0, yt], [x0, yb], [x0 + 0.14, yb]], role, 1.8),
    poly([[x1 - 0.14, yt], [x1, yt], [x1, yb], [x1 - 0.14, yb]], role, 1.8),
    ...rows.flatMap((r, i) => r.map((v, j) => txt(tmPos(at, nr, nc, i, j, cw, ch), typeof v === 'number' ? n(v) : v, size, role))),
  ];
}
const ellipsePts = (c: V2, S: readonly (readonly number[])[], N = 48, k = 1): V2[] =>
  xs(0, 2 * PI, N).slice(0, N - 1).map((a) => { const u = u2(a), q = S[0]![0]! * u[0] * u[0] + 2 * S[0]![1]! * u[0] * u[1] + S[1]![1]! * u[1] * u[1]; return c2(add2(c, mul2(u, k / Math.sqrt(q)))); });
const deg = (d: number) => `${d < 0 ? '−' : ''}${Math.abs(d)}°`;
/** Multiples of π/2 as text. */
const piQ = (d: number) => ({ 0: '0', 90: 'π/2', [-90]: '−π/2', 180: 'π', [-180]: '−π', 45: 'π/4', [-45]: '−π/4', 270: '3π/2' } as Record<number, string>)[d] ?? `${d}°`;

// ── planar poses SE(2) ──
const pose = (tDeg: number, x: number, y: number): Pose2 => ({ t: wrap(tDeg * DEG), x, y });
const cmp = (a: Pose2, b: Pose2): Pose2 => { const q = rot2v([b.x, b.y], a.t); return { t: wrap(a.t + b.t), x: cl(a.x + q[0]), y: cl(a.y + q[1]) }; };
const inv2 = (a: Pose2): Pose2 => { const q = rot2v([-a.x, -a.y], -a.t); return { t: wrap(-a.t), x: cl(q[0]), y: cl(q[1]) }; };
const org = (a: Pose2): V2 => [a.x, a.y];
const act = (a: Pose2, q: V2): V2 => c2(add2(org(a), rot2v(q, a.t)));
const sameP = (a: Pose2, b: Pose2, tp = 0.25) => dist2(org(a), org(b)) < tp && angleDiff(a.t, b.t) < 10 * DEG;
const E2: Pose2 = { t: 0, x: 0, y: 0 };

// ── 3D ──
const I4: Mat = homog(identity(3), [0, 0, 0]);
type Ax = 'x' | 'y' | 'z';
const AXV: Record<Ax, V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const HAT: Record<Ax, string> = { x: 'x̂', y: 'ŷ', z: 'ẑ' };
const axisRot = (ax: Ax, a: number) => (ax === 'x' ? rotX(a) : ax === 'y' ? rotY(a) : rotZ(a));
const v3 = (x: readonly number[]): V3 => [cl(x[0]!), cl(x[1]!), cl(x[2]!)];
const sc3 = (a: readonly number[], k: number): V3 => [a[0]! * k, a[1]! * k, a[2]! * k];
const add3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sub3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!];
const d3 = (a: readonly number[], b: readonly number[]) => norm(sub3(a, b));
const up = (p: readonly number[], dz: number): V3 => [p[0]!, p[1]!, p[2]! + dz];
const F3 = (g: Mat, role: Role = 'given', label?: string, len = 1, opacity?: number): El3 => ({ k: 'frame3', g, len, role, ...(label ? { label } : {}), ...(opacity !== undefined ? { opacity } : {}) });
const A3 = (from: V3, to: V3, role: Role = 'accent', label?: string, width?: number): El3 => ({ k: 'arrow3', from, to, role, ...(label ? { label } : {}), ...(width ? { width } : {}) });
const floor = (size = 4): El3 => ({ k: 'floor', size, step: 0.5 });
const turnPath = (w: V3, p: V3, th: number, c: V3 = [0, 0, 0], N = 24): V3[] => xs(0, th, N).map((a) => v3(add3(c, mulV(expSO3(w, a), p))));
const nearR = (A: Mat, B: Mat, tol = 12 * DEG) => rotationAngle(mul(transpose(rotOf(A)), rotOf(B))) < tol;
const sameG = (A: Mat, B: Mat) => nearR(A, B) && d3(transOf(A), transOf(B)) < 0.25;
type View3 = { distance: number; target: V3; yaw: number; pitch: number };
const cam = (distance: number, target: V3, yaw = -0.9, pitch = 0.45): View3 => ({ distance, target, yaw, pitch });
/** A world point that lands at screen position (sx, sy) ∈ [−1, 1]² for this camera: keeps 3D labels inside the view. */
function hud(v: View3, sx: number, sy: number): V3 {
  const f = [-Math.cos(v.pitch) * Math.cos(v.yaw), -Math.cos(v.pitch) * Math.sin(v.yaw), -Math.sin(v.pitch)];
  const rr = cross(f, [0, 0, 1]), rn = norm(rr), r = [rr[0] / rn, rr[1] / rn, rr[2] / rn], u = cross(r, f);
  const h = Math.tan(20 * DEG) * v.distance;
  return [0, 1, 2].map((i) => v.target[i]! + r[i]! * sx * h * 2.0 + u[i]! * sy * h * 0.9) as unknown as V3;
}
const hudT = (v: View3, sx: number, sy: number, text: string, role: Role = 'given', size = 16): El3 => ({ k: 'text3', at: hud(v, sx, sy), text, role, size });
/** A small curl (3D) about the axis through c along unit w, at height lift along w. */
function curl3(c: V3, w: V3, s: number, role: Role = 'accent', r = 0.35, lift = 1): El3[] {
  const a = Math.abs(w[2]) > 0.9 ? [1, 0, 0] : [0, 0, 1], e1 = v3(sc3(cross(w, a), 1 / norm(cross(w, a)))), base = add3(c, sc3(w, lift));
  const pts = turnPath(w, sc3(e1, r), Math.sign(s) * 1.5 * PI, base, 20);
  return [{ k: 'path3', pts: pts.slice(0, -2), role, width: 2.5 }, A3(pts[pts.length - 3]!, pts[pts.length - 1]!, role)];
}

// ═════════════ lie.atlas-by-translation ═════════════
const VS: Box4 = [-9.2, -4.4, 9.2, 4.4];
const VSin: Box4 = [-5.8, -4.4, 5.8, 4.4];
const VA = VS;
interface AT { g: Pose2; d: Pose2 }
const atH = ({ g, d }: AT) => cmp(g, d);
P.push(defineProbe<AT, Pose2>({
  id: 'lie.atlas-by-translation/chart-at-g', concept: 'lie.atlas-by-translation', pattern: 'place-frame', prompt: 'Carry g to e: where does h land?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({
    g: pose(r.pick([90, -90, 180]), r.pick([-3, -2, 2, 3]), r.pick([-2, -1, 1, 2])),
    d: pose(r.pick([0, 45, -45, 90, -90]), r.pick([-1.5, -1, 1, 1.5, 0.5]), r.pick([-1.5, -1, 0, 1, 1.5])),
  }), (i) => { const h = atH(i); return inBox(org(h), VSin, 1) && len2(org(i.d)) >= 1 && dist2(org(h), org(i.d)) > 1.5 && dist2(org(i.g), org(i.d)) > 1.5 && dist2(sub2(org(h), org(i.g)), org(i.d)) > 0.8; }),
  scene: (i) => {
    const h = atH(i);
    return scene2(VA, grid(2),
      circ([0, 0], 2.1, 'fixed', 1.5, true), txt([0, -2.45], 'U', 15, 'fixed'),
      circ(org(i.g), 2.1, 'accent', 1.5, true), txt(add2(org(i.g), [0, -2.45]), 'L_g(U)', 15, 'accent'),
      fr(E2, 'fixed', 'e', 0.8), fr(i.g, 'accent', 'g'), fr(h, 'given', 'h'),
      txt([-7.2, 3.7], 'ψ_g(h) = σ(g⁻¹h)', 20));
  },
  widget: () => ({ k: 'frame', start: pose(0, 6.5, -3), snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ d }) => d,
  reveal: (i) => [{ k: 'frame', pose: i.d, role: 'truth', len: 1.25, label: 'g⁻¹h' }, truthArrow([0, 0], org(i.d)),
    arr(org(i.g), [0, 0], 'truth', 'move by g⁻¹', 2), arr(org(atH(i)), org(i.d), 'truth', undefined, 2)],
  hints: (i) => {
    const { g, d } = i, h = atH(i), ex = u2(g.t), ey = perp(ex), leg = add2(org(g), mul2(ex, d.x));
    return [
      [ring(org(g), 0.5), ring(org(h), 0.5)],
      [arr(org(g), [0, 0], 'hint', 'carry g to e')],
      [circ([0, 0], len2(org(d)), 'hint', 2, true)],
      [seg(org(g), c2(leg), 'hint', 3), seg(c2(leg), c2(add2(leg, mul2(ey, d.y))), 'hint', 3), note(add2(org(g), mul2(ex, -0.9)), 'in g’s axes', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(org(p), sub2(org(atH(i)), org(i.g))) < 0.3 && !sameP(p, i.d), hint: () => [note([7.2, 3.7], 'read h in g’s axes', 15)] },
    { test: (p, i) => dist2(org(p), org(atH(i))) < 0.3, hint: () => [note([7.2, 3.7], 'move both by g⁻¹', 15)] },
    { test: (p, i) => dist2(org(p), org(i.d)) < 0.3 && angleDiff(p.t, i.d.t) > 10 * DEG, hint: () => [note([7.2, 3.7], 'turn: h’s minus g’s', 15)] },
  ],
}));

// L_g(U): the patch around e carried onto g (turned with g).
const UP: V2[] = rectP(-0.6, -0.5, 1.7, 0.5);
type PK = 'ok' | 'shift' | 'turn0' | 'back';
const VP2: Box4 = [-5, -2.65, 5, 2.65];
const patchOf = (k: PK, g: Pose2): V2[] => UP.map((u) => c2(k === 'ok' ? act(g, u) : k === 'shift' ? add2(u, org(g)) : k === 'turn0' ? rot2v(u, g.t) : add2(org(g), rot2v(u, -g.t))));
const patchCard = (k: PK, g: Pose2): Scene2 => card(VP2, grid(0), fr(E2, 'fixed', undefined, 0.6), poly(patchOf(k, g), 'given', 2, false, true, true), fr(g, 'accent', 'g', 0.7));
P.push(defineProbe<{ g: Pose2; ord: PK[] }, number>({
  id: 'lie.atlas-by-translation/patch', concept: 'lie.atlas-by-translation', pattern: 'pick-picture', prompt: 'Which patch is L_g(U)?', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ g: pose(r.pick([90, -90, 45, 135, -135, -45]), r.pick([-2, -1.5, 1.5, 2]), r.pick([-0.5, 0.5])), ord: r.shuffle(['ok', 'shift', 'turn0', 'back'] as PK[]) }),
    ({ g }) => (['ok', 'shift', 'turn0', 'back'] as PK[]).every((k) => patchOf(k, g).every((p) => inBox(p, VP2, 0.15)))),
  scene: ({ g }) => scene2([-7.6, -2.7, 7.6, 2.7], grid(1), poly(UP, 'accent', 2, false, true, true), txt([0.55, 0.8], 'U', 16, 'accent'),
    fr(E2, 'fixed', 'e', 0.8), fr(g, 'given', 'g'), txt([-5.4, 2.1], 'L_g(U) = g·U', 20)),
  widget: ({ g, ord }) => ({ k: 'choice', options: ord.map((k) => patchCard(k, g)) }),
  truth: ({ ord }) => ord.indexOf('ok'),
  reveal: ({ g }) => [poly(patchOf('ok', g), 'truth', 2.5, false, true), truthText(add2(org(g), [0, -0.7]), 'g·U', 16)],
  hints: ({ g }) => [
    [ring(org(g), 0.6)],
    [note([5.4, 2.1], 'U rides on g', 15)],
    [arr([0, 0], org(g), 'hint', 'e → g')],
    [seg(c2(add2(org(g), mul2(u2(g.t), -0.6))), c2(add2(org(g), mul2(u2(g.t), 1.7))), 'hint', 3), note(c2(add2(add2(org(g), mul2(u2(g.t), 0.55)), mul2(perp(u2(g.t)), -0.8))), 'long side', 13)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 'shift', hint: () => [note([5.4, -2.1], 'U turns with g too', 15)] },
    { test: (p, { ord }) => ord[p] === 'back', hint: () => [note([5.4, -2.1], 'turn the same way as g', 15)] },
    { test: (p, { ord }) => ord[p] === 'turn0', hint: () => [note([5.4, -2.1], 'then move it to g', 15)] },
  ],
}));

// ═════════════ lie.canonical-second-kind ═════════════
const V_OT = cam(5, [-0.6, -0.5, 0.3]);
const angT = (d: number) => piQ(d);
const factorT = (ax: Ax, d: number) => `e^(${HAT[ax]}·${d < 0 ? `(${angT(d)})` : angT(d)})`;
interface OT { ax: Ax[]; ang: number[]; perm: number[] }
const otR = (ax: readonly Ax[], ang: readonly number[], ord: readonly number[]) => ord.reduce<Mat>((M, k) => mul(M, axisRot(ax[k]!, ang[k]! * DEG)), identity(3));
const PERMS = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
P.push(defineProbe<OT, number[]>({
  id: 'lie.canonical-second-kind/order-turns', concept: 'lie.canonical-second-kind', pattern: 'order-steps', prompt: 'Order the factors so their product is g.', difficulty: 3,
  generate: (r) => {
    const base = tryGen(r, () => ({ ax: r.shuffle(['x', 'y', 'z'] as Ax[]), ang: [r.pick([90, -90, 180]), r.pick([90, -90]), r.pick([90, -90, 180])] }),
      ({ ax, ang }) => { const R = otR(ax, ang, [0, 1, 2]); return PERMS.slice(1).every((o) => rotationAngle(mul(transpose(R), otR(ax, ang, o))) > 0.1); });
    return { ...base, perm: scramble(r, 3) };
  },
  scene: ({ ax, ang }) => scene3([
    floor(4), F3(homog(identity(3), [-1.7, -1.35, 0]), 'fixed', 'S', 0.7), F3(homog(otR(ax, ang, [0, 1, 2]), [0, 0, 0]), 'given', 'g', 1.3),
    hudT(V_OT, -0.62, 0.9, 'g = ? · ? · ?', 'given', 20),
  ], V_OT),
  widget: ({ ax, ang, perm }) => ({ k: 'order', tiles: perm.map((k) => factorT(ax[k]!, ang[k]!)) }),
  truth: ({ perm }) => [0, 1, 2].map((k) => perm.indexOf(k)),
  reveal: ({ ax, ang }) => [hudT(V_OT, -0.62, 0.72, `g = ${[0, 1, 2].map((k) => factorT(ax[k]!, ang[k]!)).join('')}`, 'truth', 18)],
  hints: ({ ax, ang }) => {
    const R = otR(ax, ang, [0, 1, 2]);
    return [
      [ring3(v3(sc3(mulV(R, [0, 0, 1]), 1.3)), 0.18), note3(up(sc3(mulV(R, [0, 0, 1]), 1.3), 0.3), 'z went here')],
      [hudT(V_OT, 0.55, 0.9, 'rightmost turns first', 'hint', 15), hudT(V_OT, 0.55, 0.78, 'about S’s axes', 'hint', 15)],
      [F3(homog(otR(ax, ang, [2]), [1.4, -1.6, 0]), 'hint', 'step 1', 0.8)],
      [F3(homog(otR(ax, ang, [1, 2]), [0, -1.6, 0]), 'hint', 'step 2', 0.8), nudge3([1.15, -1.6, 0.02], [0.3, -1.6, 0.02])],
    ];
  },
  misconceptions: [{ test: (p, { perm }) => p.map((t) => perm[t]).join() === '2,1,0', hint: () => [hudT(V_OT, 0.55, 0.62, 'reversed: another frame', 'hint', 15)] }],
}));

// θ = (θ₁, θ₂, θ₃) about z, y, z: place the frame.
interface ZYZ { a: number; b: number; c: number }
const zyzR = ({ a, b, c }: ZYZ) => mul(mul(rotZ(a * DEG), rotY(b * DEG)), rotZ(c * DEG));
const V_Z = cam(4.8, [0, 0, 0.35]);
P.push(defineProbe<ZYZ, Mat>({
  id: 'lie.canonical-second-kind/zyz-frame', concept: 'lie.canonical-second-kind', pattern: 'place-frame', prompt: 'Place the frame with these z-y-z coordinates.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ a: r.pick([0, 90, -90, 180]), b: r.pick([90, -90]), c: r.pick([0, 90, -90, 180]) }), (i) => i.a !== 0 || i.c !== 0),
  scene: (i) => scene3([
    floor(3), F3(I4, 'fixed', 'S', 1.1),
    hudT(V_Z, -0.55, 0.9, `θ = (${piQ(i.a)}, ${piQ(i.b)}, ${piQ(i.c)})`, 'accent', 19),
    hudT(V_Z, -0.55, 0.76, 'g = e^(ẑθ₁)e^(ŷθ₂)e^(ẑθ₃)', 'given', 16),
  ], V_Z),
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: (i) => homog(zyzR(i), [0, 0, 0]),
  reveal: (i) => [F3(homog(zyzR(i), [0, 0, 0]), 'truth', 'g', 1.2)],
  hints: (i) => {
    const Rab = mul(rotZ(i.a * DEG), rotY(i.b * DEG)), zEnd = v3(mulV(Rab, [0, 0, 1.2]));
    return [
      [ring3([0, 0, 1.1], 0.18), note3([0, 0, 1.45], 'start at S')],
      i.a !== 0 ? [{ k: 'path3', pts: turnPath([0, 0, 1], [1.1, 0, 0], i.a * DEG), role: 'hint', width: 3 }, note3(v3(mulV(rotZ(i.a * DEG / 2), [1.2, 0, 0.45])), 'θ₁ about z')]
        : [{ k: 'path3', pts: turnPath([0, 1, 0], [0, 0, 1.1], i.b * DEG), role: 'hint', width: 3 }, note3([0.3, 0, 1.4], 'θ₁ = 0: then y')],
      [A3([0, 0, 0], zEnd, 'hint', 'z ends here', 3)],
      [F3(homog(Rab, [0, 0, 0]), 'hint', 'then θ₃', 0.9)],
    ];
  },
  misconceptions: [
    { test: (p, i) => nearR(p, homog(mul(mul(rotZ(i.c * DEG), rotY(i.b * DEG)), rotZ(i.a * DEG)), [0, 0, 0])) && !nearR(p, homog(zyzR(i), [0, 0, 0])), hint: () => [hudT(V_Z, 0.5, 0.9, 'θ₁ is the outermost turn', 'hint', 15)] },
    { test: (p) => nearR(p, I4), hint: () => [hudT(V_Z, 0.5, 0.9, 'turn the frame', 'hint', 15)] },
  ],
}));

// Do second-kind coordinates (two turns) equal one first-kind turn with the angles added?
// Cards: a single turn (axis through 0, angle). Same axis: angles add. Different axes: a new axis and a new angle.
interface SK { same: boolean; a: number; b: number; ax2: Ax; ord: number[] }
const skR = ({ a, b, ax2 }: SK) => mul(rotZ(a * DEG), axisRot(ax2, b * DEG));
const skOpts = (i: SK): { w: V3; ang: number }[] => {
  const { a, b, ax2 } = i, z: V3 = [0, 0, 1];
  if (i.same) return [{ w: z, ang: a + b }, { w: z, ang: a }, { w: z, ang: Math.abs(a - b) }, { w: [1, 0, 0], ang: a + b }];
  const L = logSO3(skR(i)), w = v3(L.w);
  return [{ w, ang: Math.round(L.theta / DEG) }, { w, ang: a + b }, { w: z, ang: a + b }, { w: AXV[ax2], ang: a + b }];
};
/** Camera per instance: look across the single axis so its tilt shows (same camera for the scene and the cards). */
const skYaw = (i: SK) => { if (i.same) return -0.9; const w = logSO3(skR(i)).w; return Math.atan2(w[1]!, w[0]!) - PI / 2 + 0.35; };
const skCamC = (i: SK) => cam(4, [0, 0, 0.3], skYaw(i), 0.3);
const skCard = (i: SK, { w, ang }: { w: V3; ang: number }): ReturnType<typeof scene3> => scene3([
  floor(2), F3(I4, 'fixed', undefined, 0.7), { k: 'axis3', point: [0, 0, 0], dir: w, length: 2.2, role: 'given', solid: true, arrow: true, width: 3 },
  ...curl3([0, 0, 0], w, 1, 'accent', 0.25, 0.85), hudT(skCamC(i), 0.6, 0.6, `${ang}°`, 'accent', 20),
], skCamC(i));
const V_SK0 = (i: SK) => cam(5, [0, 0, 0.3], skYaw(i), 0.4);
P.push(defineProbe<SK, number>({
  id: 'lie.canonical-second-kind/one-turn', concept: 'lie.canonical-second-kind', pattern: 'pick-picture', prompt: 'Which single turn gives g?', difficulty: 3,
  generate: (r) => {
    const same = r.uniform(0, 1) < 0.45;
    const [a, b] = r.shuffle([30, 45, 60, 90]).slice(0, 2) as [number, number];
    return { same, a, b, ax2: same ? 'z' : r.pick(['x', 'y'] as Ax[]), ord: r.shuffle([0, 1, 2, 3]) };
  },
  scene: (i) => scene3([
    floor(4), F3(homog(identity(3), up(hud(V_SK0(i), -0.7, -0.3), -hud(V_SK0(i), -0.7, -0.3)[2])), 'fixed', 'S', 0.7), F3(I4, 'fixed', undefined, 1.25, 0.35), F3(homog(skR(i), [0, 0, 0]), 'given', 'g', 1.25),
    hudT(V_SK0(i), -0.55, 0.9, `g = e^(ẑ·${i.a}°)e^(${HAT[i.ax2]}·${i.b}°)`, 'given', 19),
  ], V_SK0(i)),
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => skCard(i, skOpts(i)[k]!)) }),
  truth: (i) => i.ord.indexOf(0),
  reveal: (i) => {
    const o = skOpts(i)[0]!;
    return [{ k: 'axis3', point: [0, 0, 0], dir: o.w, length: 3.4, role: 'truth', solid: true }, ...curl3([0, 0, 0], o.w, 1, 'truth', 0.3, 1.5),
      { k: 'path3', pts: turnPath(o.w, [1.25, 0, 0], o.ang * DEG), role: 'truth', width: 3 }, hudT(V_SK0(i), -0.55, 0.76, `one turn: ${o.ang}°`, 'truth', 17)];
  },
  hints: (i) => {
    const R = skR(i), zT = v3(sc3(mulV(R, [0, 0, 1]), 1.25)), aT = v3(sc3(mulV(R, AXV[i.ax2 === 'z' ? 'x' : i.ax2]), 1.25));
    if (i.same) return [
      [ring3([0, 0, 1.25], 0.16), note3([0.2, 0, 1.6], 'ẑ stays put')],
      [hudT(V_SK0(i), 0.55, 0.9, 'both about ẑ', 'hint', 15)],
      [{ k: 'path3', pts: turnPath([0, 0, 1], [1.25, 0, 0], i.a * DEG), role: 'hint', width: 3 }, note3(v3(mulV(rotZ(i.a * DEG / 2), [1.6, 0, 0.1])), `${i.a}°`)],
      [{ k: 'path3', pts: turnPath([0, 0, 1], v3(mulV(rotZ(i.a * DEG), [1.25, 0, 0])), i.b * DEG), role: 'hint', width: 3 }, note3(v3(mulV(rotZ((i.a + i.b / 2) * DEG), [1.6, 0, 0.1])), `then ${i.b}°`)],
    ];
    const L = logSO3(R);
    return [
      [ring3([0, 0, 1.25], 0.14), ring3(zT, 0.14), note3(up(zT, 0.3), 'ẑ moved')],
      [ring3(v3(sc3(AXV[i.ax2], 1.25)), 0.14), ring3(aT, 0.14), note3(up(aT, 0.3), `${HAT[i.ax2]} moved`)],
      [hudT(V_SK0(i), 0.55, 0.9, 'axis stays put', 'hint', 15)],
      [{ k: 'path3', pts: turnPath(v3(L.w), [1.25, 0, 0], L.theta), role: 'hint', width: 3 }, hudT(V_SK0(i), 0.55, 0.78, 'one arc', 'hint', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => !i.same && i.ord[p] === 1, hint: (i) => [hudT(V_SK0(i), 0.55, 0.66, 'angles add on one axis', 'hint', 15)] },
    { test: (p, i) => !i.same && (i.ord[p] === 2 || i.ord[p] === 3), hint: (i) => [hudT(V_SK0(i), 0.55, 0.66, 'that axis moved', 'hint', 15)] },
    { test: (p, i) => i.same && i.ord[p] !== 0, hint: (i) => [hudT(V_SK0(i), 0.55, 0.66, 'one axis: angles add', 'hint', 15)] },
  ],
}));

// ═════════════ lie.lie-group-action ═════════════
const VG = VS;
interface TS { g: Pose2; h: Pose2; x: V2; v: number }
P.push(defineProbe<TS, V2>({
  id: 'lie.lie-group-action/two-steps', concept: 'lie.lie-group-action', pattern: 'place-point', prompt: 'Act by h, then g: where is x?', difficulty: 2,
  promptFor: ({ v }) => (v ? 'Place (gh)·x, x moved by gh.' : 'Place g·(h·x): h first, then g.'),
  generate: (r) => tryGen(r, () => ({
    g: pose(r.pick([90, -90, 180]), r.int(-3, 3), r.int(-2, 2)), h: pose(r.pick([90, -90, 180]), r.int(-2, 2), r.int(-2, 2)),
    x: [r.pick([-2, -1, 1, 2]), r.pick([-1, 1, 2])] as V2, v: r.int(0, 1),
  }), ({ g, h, x }) => {
    const t = act(g, act(h, x)), w = act(h, act(g, x)), hx = act(h, x);
    return inBox(t, VSin, 0.8) && inBox(hx, VSin, 0.8) && inBox(org(g), VSin, 0.8) && dist2(t, w) > 1.2 && dist2(t, x) > 1.2 && dist2(t, act(g, x)) > 1 && dist2(t, hx) > 1
      && len2(org(g)) >= 1.5 && len2(org(h)) >= 1 && dist2(org(g), org(h)) > 1.2 && dist2(x, org(g)) > 0.9 && dist2(x, org(h)) > 0.9 && dist2(t, org(g)) > 0.7;
  }),
  scene: ({ g, h, x }) => scene2(VG, grid(2), fr(E2, 'fixed', 'e', 0.7), fr(g, 'accent', 'g'), fr(h, 'given', 'h'), pt(x, 'given', 'x', 7),
    txt([-7.2, 3.7], 'Φ(g, x) = g·x', 20)),
  widget: () => ({ k: 'point', start: [-7.5, -3.5], snap: 0.5 }),
  truth: ({ g, h, x }) => act(g, act(h, x)),
  live: (_i, p) => [txt(add2(p, [0, 0.45]), '?·x', 14, 'pred')],
  reveal: ({ g, h, x }) => [truthPoint(act(g, act(h, x)), 'g·(h·x)'), seg(x, act(h, x), 'truth', 1.5, true), seg(act(h, x), act(g, act(h, x)), 'truth', 1.5, true)],
  hints: ({ g, h, x }) => {
    const hx = act(h, x);
    return [
      [ring(x, 0.45), ring(org(h), 0.5)],
      [note(add2(org(h), [0, -0.75]), 'h acts first', 14)],
      [circ(org(g), len2(hx), 'hint', 2, true)],
      [mark(hx, 'h·x'), seg(x, hx, 'hint', 1.5, true)],
    ];
  },
  misconceptions: [
    { test: (p, { g, h, x }) => dist2(p, act(h, act(g, x))) < 0.3, hint: () => [note([7.2, 3.7], 'g acts last, on h·x', 15)] },
    { test: (p, { g, x }) => dist2(p, act(g, x)) < 0.3, hint: () => [note([7.2, 3.7], 'apply h first', 15)] },
  ],
}));

// Which rule fails for a candidate Φ?
type RK = 'gx' | 'ginv' | 'shift' | 'plusc' | 'gg' | 'const';
const RULE_TXT: Record<RK, string> = { gx: 'Φ(g, x) = g·x', ginv: 'Φ(g, x) = g⁻¹·x', shift: 'Φ(g, x) = x + p_g', plusc: 'Φ(g, x) = g·x + (2, 0)', gg: 'Φ(g, x) = g·g·x', const: 'Φ(g, x) = (2, 1)' };
const RULE_ANS: Record<RK, string> = { gx: 'both hold', ginv: 'composition fails', shift: 'composition fails', plusc: 'both fail', gg: 'composition fails', const: 'identity fails' };
const RULE_OPTS = ['identity fails', 'composition fails', 'both hold', 'both fail'];
const phi = (k: RK, g: Pose2, x: V2): V2 => k === 'gx' ? act(g, x) : k === 'ginv' ? act(inv2(g), x) : k === 'shift' ? c2(add2(x, org(g)))
  : k === 'plusc' ? c2(add2(act(g, x), [2, 0])) : k === 'const' ? [2, 1] : act(g, act(g, x));
interface WR { k: RK; g: Pose2; h: Pose2; x: V2; ord: string[] }
const VW: Box4 = [-8.4, -3.2, 8.4, 3.2];
const VWin: Box4 = [-3.8, -3.2, 3.8, 3.2];
const wrPts = ({ k, g, h, x }: WR) => ({ A: phi(k, g, phi(k, h, x)), B: phi(k, cmp(g, h), x), C: phi(k, E2, x) });
/** The three results, merged where they coincide so labels never overprint; an arrow shows e moving x. */
function wrMarks(i: WR, role: 'hint' | 'truth'): El2[] {
  const { A, B, C } = wrPts(i), AB = dist2(A, B) < 0.3, CA = dist2(C, A) < 0.3, Cx = dist2(C, i.x) < 0.3;
  const m = (at: V2, label: string): El2 => (role === 'hint' ? mark(at, label) : truthPoint(at, label));
  const els: El2[] = AB && CA ? [m(A, 'all land here')] : AB ? [m(A, 'both orders')] : [m(A, 'Φ(g, Φ(h, x))'), m(B, 'Φ(gh, x)')];
  if (!Cx && !(AB && CA)) els.push(m(C, 'Φ(e, x)'));
  els.push(Cx ? { k: 'text', at: c2(add2(i.x, [0, -0.55])), text: 'Φ(e, x) = x', size: 13, role } : arr(i.x, C, role, undefined, 1.5));
  return els;
}
P.push(defineProbe<WR, number>({
  id: 'lie.lie-group-action/which-rule', concept: 'lie.lie-group-action', pattern: 'pick-picture', prompt: 'Is this Φ an action? Which rule breaks?', difficulty: 3,
  generate: (r) => {
    // The rule is drawn first, so the rejection filter cannot skew which answer is right (each ≈ 1/4… 1/3).
    const k = r.pick(['gx', 'gx', 'const', 'const', 'plusc', 'plusc', 'ginv', 'shift', 'gg'] as RK[]);
    return tryGen(r, () => ({
      k, g: pose(r.pick([90, -90]), r.int(-2, 2), r.int(-2, 2)), h: pose(r.pick([90, -90, 180]), r.int(-2, 2), r.int(-1, 1)),
      x: [r.pick([-1, 1, 2]), r.pick([-1, 1])] as V2, ord: r.shuffle([...RULE_OPTS]),
    }), (i) => {
      const { A, B, C } = wrPts(i), ans = RULE_ANS[i.k], compFails = ans === 'composition fails' || ans === 'both fail', idFails = ans === 'identity fails' || ans === 'both fail';
      return [A, B, C, i.x, org(i.g), org(i.h)].every((p) => inBox(p, VWin, 0.5)) && len2(org(i.g)) >= 1 && len2(org(i.h)) >= 1 && dist2(org(i.g), org(i.h)) > 1
        && (!compFails || dist2(A, B) > 1.2) && (!idFails || dist2(C, i.x) > 0.8) && dist2(i.x, org(i.g)) > 1.2 && dist2(i.x, org(i.h)) > 1.2
        && dist2(A, i.x) > 0.6 && dist2(B, i.x) > 0.6 && (!idFails || i.k === 'const' || (dist2(C, A) > 0.6 && dist2(C, B) > 0.6));
    }, 200);
  },
  scene: ({ k, g, h, x }) => scene2(VW, grid(2), fr(E2, 'fixed', 'e', 0.7), fr(g, 'accent', 'g'), fr(h, 'given', 'h'), pt(x, 'given', 'x', 7),
    txt([-6, 2.2], RULE_TXT[k], 22)),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((s) => textCard(s, 20)) }),
  truth: ({ k, ord }) => ord.indexOf(RULE_ANS[k]),
  reveal: (i) => [truthText([-6, 1.4], RULE_ANS[i.k], 20), ...wrMarks(i, 'truth')],
  hints: (i) => [
    [box([-6, 2.2], 4.6, 0.75)],
    [note([-6, 0.6], 'first try g = e', 15)],
    [note([-6, -0.9], 'Φ(g, Φ(h, x)) = Φ(gh, x) ?', 15)],
    wrMarks(i, 'hint'),
  ],
  misconceptions: [
    { test: (p, { k, ord }) => k === 'ginv' && ord[p] === 'both hold', hint: () => [note([6, 2.2], 'g⁻¹h⁻¹ is (hg)⁻¹', 15)] },
    { test: (p, { k, ord }) => k === 'const' && ord[p] === 'both hold', hint: () => [note([6, 2.2], 'Φ(e, x) must be x', 15)] },
    { test: (p, { k, ord }) => k === 'plusc' && ord[p] === 'identity fails', hint: () => [note([6, 2.2], 'test gh too', 15)] },
    { test: (p, { k, ord }) => RULE_ANS[k] === 'both hold' && ord[p] !== 'both hold', hint: () => [note([6, 2.2], 'g·(h·x) = (gh)·x here', 15)] },
  ],
}));

// ═════════════ lie.orbit ═════════════
type OG = 'SO(2)' | 'GL(2)' | 'pos' | 'nz';
type OS = 'circle' | 'punct' | 'ray' | 'line';
const OG_ANS: Record<OG, OS> = { 'SO(2)': 'circle', 'GL(2)': 'punct', pos: 'ray', nz: 'line' };
const OG_NAME: Record<OG, string> = { 'SO(2)': 'G = SO(2)', 'GL(2)': 'G = GL(2)', pos: 'G = {λI : λ > 0}', nz: 'G = {λI : λ ≠ 0}' };
const OG_SUB: Record<OG, string> = { 'SO(2)': 'turns about 0', 'GL(2)': 'all invertible A', pos: 'stretch only', nz: 'stretch or flip' };
const VO: Box4 = [-3.6, -1.9, 3.6, 1.9];
const toBox = (d: V2, bx = 3.5, by = 1.8): V2 => c2(mul2(d, Math.min(bx / (Math.abs(d[0]) || 1e-9), by / (Math.abs(d[1]) || 1e-9))));
const WV: Box4 = [-8.4, -3, 8.4, 3];
const holeAt0 = (r = 0.14): V2[] => xs(0, 2 * PI, 25).slice(0, 24).map((a) => c2(mul2(u2(a), r)));
function orbitEls(k: OS, x: V2, role: Role = 'given'): El2[] {
  const d = unit2(x), far = toBox(d);
  switch (k) {
    case 'circle': return [circ([0, 0], len2(x), role, 3)];
    case 'punct': return [{ k: 'polyline', pts: rectP(-3.55, -1.85, 3.55, 1.85), closed: true, fill: true, role, width: 1, holes: [holeAt0(0.4)] }, circ([0, 0], 0.4, role, 2, true)];
    case 'ray': return [seg(c2(mul2(d, 0.16)), far, role, 3.5), circ([0, 0], 0.16, role, 2)];
    case 'line': return [seg(c2(mul2(d, 0.16)), far, role, 3.5), seg(c2(mul2(d, -0.16)), c2(mul2(far, -1)), role, 3.5), circ([0, 0], 0.16, role, 2)];
  }
}
const orbitCard = (k: OS, x: V2): Scene2 => card(VO, grid(0), ...orbitEls(k, x), pt(x, 'accent', 'x', 6));
function orbitSamples(G: OG, x: V2): V2[] {
  switch (G) {
    case 'SO(2)': return [70, 150, 220, 290, 120, 330].map((a) => c2(rot2v(x, a * DEG)));
    case 'GL(2)': return [[[0, -1], [1.5, 0.5]], [[-0.4, 0.3], [0.2, -0.9]], [[1.2, 0.8], [-0.5, 0.3]], [[0.3, 0], [0, 0.5]], [[-1, 0.6], [0.2, 0.2]], [[0.5, -1], [-0.6, -0.3]]]
      .map((A) => c2([A[0]![0]! * x[0] + A[0]![1]! * x[1], A[1]![0]! * x[0] + A[1]![1]! * x[1]]));
    case 'pos': return [0.3, 0.55, 1.3, 1.55, 0.8, 0.2].map((s) => c2(mul2(x, s)));
    case 'nz': return [0.4, -0.5, 1.3, -1.2, -0.25, 0.7].map((s) => c2(mul2(x, s)));
  }
}
interface OB { G: OG; x: V2; ord: OS[] }
P.push(defineProbe<OB, number>({
  id: 'lie.orbit/paint-orbit', concept: 'lie.orbit', pattern: 'pick-picture', prompt: 'Which picture is the orbit of x?', difficulty: 2,
  promptFor: ({ G }) => `Orbit of x under ${G === 'pos' || G === 'nz' ? 'these stretches' : G}?`,
  generate: (r) => ({ G: r.pick(['SO(2)', 'GL(2)', 'pos', 'nz'] as OG[]), x: c2(mul2(u2(r.pick([25, 40, 140, 155, 210, 330]) * DEG), r.pick([1.2, 1.4, 1.6]))), ord: r.shuffle(['circle', 'punct', 'ray', 'line'] as OS[]) }),
  scene: ({ G, x }) => scene2(WV, grid(1), pt([0, 0], 'fixed', '0', 5), pt(x, 'accent', 'x', 7),
    txt([-5.8, 2.2], OG_NAME[G], 20), txt([-5.8, 1.5], OG_SUB[G], 15, 'fixed')),
  widget: ({ x, ord }) => ({ k: 'choice', options: ord.map((k) => orbitCard(k, x)) }),
  truth: ({ G, ord }) => ord.indexOf(OG_ANS[G]),
  reveal: ({ G, x }) => orbitEls(OG_ANS[G], x, 'truth'),
  hints: ({ G, x }) => {
    const s = orbitSamples(G, x);
    return [
      [ring(x, 0.45)],
      [arr(x, s[0]!, 'hint'), arr(x, s[1]!, 'hint')],
      [...s.map((p) => mark(p))],
      [note([5.8, 1.5], G === 'SO(2)' ? '|g·x| = |x|' : G === 'GL(2)' ? 'A·x = 0 only if x = 0' : G === 'pos' ? 'λ > 0 keeps direction' : 'λ < 0 flips', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { G, ord }) => G === 'SO(2)' && ord[p] !== 'circle', hint: () => [note([5.8, 2.2], 'turns keep the length', 15)] },
    { test: (p, { G, ord }) => G === 'GL(2)' && ord[p] === 'circle', hint: () => [note([5.8, 2.2], 'A can stretch too', 15)] },
    { test: (p, { G, ord }) => G === 'nz' && ord[p] === 'ray', hint: () => [note([5.8, 2.2], 'λ may be negative', 15)] },
    { test: (p, { G, ord }) => G === 'pos' && ord[p] === 'line', hint: () => [note([5.8, 2.2], 'λ > 0 never flips', 15)] },
  ],
}));

type ZG = 'GL(2)' | 'SO(2)' | 'shifts' | 'SE(2)';
type ZS = 'dot' | 'plane' | 'punct' | 'circle';
/** Groups whose elements may add a shift v: they carry 0 anywhere. */
const zMoves = (G: ZG) => G === 'shifts' || G === 'SE(2)';
const zeroCard = (k: ZS): Scene2 => card(VO, grid(0),
  ...(k === 'dot' ? [pt([0, 0], 'given', undefined, 11), txt([0.5, 0.45], '0', 15, 'accent')]
    : k === 'plane' ? [poly(rectP(-3.55, -1.85, 3.55, 1.85), 'given', 1, false, true, true), pt([0, 0], 'accent', '0', 5)]
      : k === 'punct' ? [...orbitEls('punct', [1, 0]), txt([0.75, 0.6], '0', 15, 'accent')]
        : [circ([0, 0], 1.4, 'given', 3), pt([0, 0], 'accent', '0', 5)]));
P.push(defineProbe<{ G: ZG; ord: ZS[] }, number>({
  id: 'lie.orbit/orbit-of-zero', concept: 'lie.orbit', pattern: 'pick-picture', prompt: 'Which picture is the orbit of 0?', difficulty: 2,
  promptFor: ({ G }) => `Orbit of 0 under ${G === 'shifts' ? 'all shifts' : G}?`,
  generate: (r) => ({ G: r.pick(['GL(2)', 'SO(2)', 'shifts', 'SE(2)'] as ZG[]), ord: r.shuffle(['dot', 'plane', 'punct', 'circle'] as ZS[]) }),
  scene: ({ G }) => scene2(WV, grid(1), pt([0, 0], 'accent', '0', 8),
    txt([-5.8, 2.2], G === 'shifts' ? 'G = R² (shifts)' : G === 'SE(2)' ? 'G = SE(2)' : `G = ${G}`, 20),
    txt([-5.8, 1.4], G === 'shifts' ? 'x ↦ x + v' : G === 'SE(2)' ? 'x ↦ Rx + v' : 'x ↦ A·x', 17, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(zeroCard) }),
  truth: ({ G, ord }) => ord.indexOf(zMoves(G) ? 'plane' : 'dot'),
  reveal: ({ G }) => [zMoves(G) ? poly(rectP(-3.5, -2.8, 3.5, 2.8), 'truth', 2.5, false, true) : truthPoint([0, 0], 'orbit = {0}')],
  hints: ({ G }) => [
    [ring([0, 0], 0.45)],
    [note([5.8, 2.2], G === 'shifts' ? '0 + v = ?' : G === 'SE(2)' ? 'R·0 + v = ?' : 'A·0 = ?', 16)],
    zMoves(G) ? [arr([0, 0], [1.5, 1], 'hint'), arr([0, 0], [-2, 0.5], 'hint'), arr([0, 0], [0.5, -2], 'hint')] : [mark([0, 0]), note([5.8, 1.4], G === 'SO(2)' ? 'try a 90° turn' : 'try A = 2I', 15)],
    [note([5.8, 0.6], zMoves(G) ? 'every v is allowed' : 'linear maps fix 0', 15)],
  ],
  misconceptions: [
    { test: (p, { G, ord }) => !zMoves(G) && ord[p] !== 'dot', hint: () => [note([5.8, -1.4], 'A·0 = 0 for every A', 15)] },
    { test: (p, { G, ord }) => G === 'SE(2)' && ord[p] === 'dot', hint: () => [note([5.8, -1.4], 'the v part moves 0', 15)] },
    { test: (p, { G, ord }) => G === 'shifts' && ord[p] === 'dot', hint: () => [note([5.8, -1.4], 'shifts do move 0', 15)] },
    { test: (p, { G, ord }) => zMoves(G) && ord[p] === 'punct', hint: () => [note([5.8, -1.4], 'v = 0 is allowed', 15)] },
  ],
}));

// ═════════════ lie.conjugation ═════════════
// Tilts whose inverse sends ẑ to a different line (2·tilt ≥ 60° apart), so ghg⁻¹ and g⁻¹hg are told apart.
const CONJ_G: { ax: Ax; d: number }[] = [{ ax: 'x', d: 60 }, { ax: 'x', d: -60 }, { ax: 'y', d: 30 }, { ax: 'y', d: -60 }, { ax: 'x', d: 45 }, { ax: 'y', d: -45 }, { ax: 'x', d: -45 }];
const V_CJ = cam(5, [0, 0, 0.4], -0.9, 0.4);
interface CJ { gi: number; th: number }
const cjR = ({ gi }: CJ) => axisRot(CONJ_G[gi]!.ax, CONJ_G[gi]!.d * DEG);
const cjAxis = (i: CJ) => v3(mulV(cjR(i), [0, 0, 1]));
const angTo = (p: readonly number[], w: V3) => Math.acos(Math.min(1, Math.abs(p[0]! * w[0] + p[1]! * w[1] + p[2]! * w[2]) / (norm(p) || 1)));
P.push(defineProbe<CJ, V3>({
  id: 'lie.conjugation/moved-axis', concept: 'lie.conjugation', pattern: 'place-point', prompt: 'Aim the axis of ghg⁻¹.', difficulty: 3,
  generate: (r) => ({ gi: r.int(0, CONJ_G.length - 1), th: r.pick([60, 90, 120]) }),
  scene: (i) => scene3([
    floor(3),
    { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 3.4, role: 'accent' }, ...curl3([0, 0, 0], [0, 0, 1], 1, 'accent', 0.3, 1.3),
    { k: 'text3', at: [0.25, 0.1, 1.75], text: `h: ${i.th}° about z`, role: 'accent', size: 15 },
    F3(homog(cjR(i), [0, 0, 0]), 'given', 'g', 1.1),
    hudT(V_CJ, -0.6, 0.9, 'ghg⁻¹ = ?', 'given', 20),
    hudT(V_CJ, -0.6, 0.77, `g = ${deg(CONJ_G[i.gi]!.d)} about ${CONJ_G[i.gi]!.ax}`, 'given', 15),
  ], V_CJ),
  widget: () => ({ k: 'point3', start: [1, -1, 0.5] }),
  truth: (i) => v3(sc3(cjAxis(i), 1.5)),
  judge: (p, i) => { const e = angTo(p, cjAxis(i)); return { ok: norm(p) > 0.5 && e < 15 * DEG, err: e }; },
  live: (_i, p) => (norm(p) > 0.3 ? [{ k: 'axis3', point: [0, 0, 0], dir: v3(sc3(p, 1 / norm(p))), length: 3.4, role: 'pred' }] : []),
  reveal: (i) => [{ k: 'axis3', point: [0, 0, 0], dir: cjAxis(i), length: 3.4, role: 'truth', solid: true }, A3([0, 0, 0], v3(sc3(cjAxis(i), 1.5)), 'truth', `${i.th}° here`),
    ...curl3([0, 0, 0], cjAxis(i), 1, 'truth', 0.3, 1.3), { k: 'path3', pts: turnPath(AXV[CONJ_G[i.gi]!.ax], [0, 0, 1.5], CONJ_G[i.gi]!.d * DEG), role: 'truth', width: 2 }],
  hints: (i) => {
    const G = CONJ_G[i.gi]!, end = v3(sc3(cjAxis(i), 1.5));
    return [
      [ring3([0, 0, 1.5], 0.18), note3([0.2, 0, 1.9], 'h’s axis')],
      [hudT(V_CJ, 0.5, 0.9, 'g carries the axis', 'hint', 15)],
      [{ k: 'path3', pts: turnPath(AXV[G.ax], [0, 0, 1.5], G.d * DEG), role: 'hint', width: 3 }, note3(up(end, 0.3), 'ẑ rides g')],
      [ring3(v3(sc3(cjAxis(i), 1.1)), 0.18), ...curl3([0, 0, 0], cjAxis(i), 1, 'hint', 0.3, 1.3)],
    ];
  },
  misconceptions: [
    { test: (p) => norm(p) > 0.3 && angTo(p, [0, 0, 1]) < 15 * DEG, hint: () => [hudT(V_CJ, 0.5, 0.64, 'the axis moves with g', 'hint', 15)] },
    { test: (p, i) => norm(p) > 0.3 && angTo(p, v3(mulV(transpose(cjR(i)), [0, 0, 1]))) < 15 * DEG && angTo(p, cjAxis(i)) > 15 * DEG, hint: () => [hudT(V_CJ, 0.5, 0.64, 'that is g⁻¹hg', 'hint', 15)] },
  ],
}));

// Conjugating twice: g₁(g₂hg₂⁻¹)g₁⁻¹ = (g₁g₂)h(g₁g₂)⁻¹, so the axis is g₁g₂ẑ: the inner g₂ acts first.
interface CT { a1: Ax; d1: number; a2: Ax; d2: number; th: number }
const ctR = (ax: Ax, d: number) => axisRot(ax, d * DEG);
const ctAxis = (i: CT) => v3(mulV(mul(ctR(i.a1, i.d1), ctR(i.a2, i.d2)), [0, 0, 1]));
const ctWrong = (i: CT) => v3(mulV(mul(ctR(i.a2, i.d2), ctR(i.a1, i.d1)), [0, 0, 1]));
const CT_START: V3 = [1, -1, 0.5];
P.push(defineProbe<CT, V3>({
  id: 'lie.conjugation/twice', concept: 'lie.conjugation', pattern: 'place-point', prompt: 'Aim the axis after both conjugations.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const a1 = r.pick(['x', 'y'] as Ax[]), a2: Ax = a1 === 'x' ? 'y' : 'x';
    return { a1, d1: r.pick([90, -90, 60, -60, 45, -45]), a2, d2: r.pick([90, -90, 60, -60, 45, -45]), th: r.pick([60, 90, 120]) };
  }, (i) => {
    const t = ctAxis(i);
    return angTo(t, ctWrong(i)) > 30 * DEG && [[0, 0, 1], v3(mulV(ctR(i.a1, i.d1), [0, 0, 1])), v3(mulV(ctR(i.a2, i.d2), [0, 0, 1])), v3(sc3(CT_START, 1 / norm(CT_START)))].every((w) => angTo(t, w as V3) > 25 * DEG);
  }),
  scene: (i) => scene3([
    floor(3),
    { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 3.4, role: 'accent' }, ...curl3([0, 0, 0], [0, 0, 1], 1, 'accent', 0.3, 1.3),
    { k: 'text3', at: [0.25, 0.1, 1.75], text: `h: ${i.th}° about z`, role: 'accent', size: 15 },
    F3(homog(ctR(i.a1, i.d1), [1.3, 1.3, 0]), 'given', 'g₁', 0.7), F3(homog(ctR(i.a2, i.d2), [-0.7, 2.3, 0]), 'given', 'g₂', 0.7),
    hudT(V_CJ, -0.6, 0.9, 'g₁(g₂hg₂⁻¹)g₁⁻¹ = ?', 'given', 19),
    hudT(V_CJ, -0.6, 0.77, `g₁ = ${deg(i.d1)} about ${i.a1}`, 'given', 15), hudT(V_CJ, -0.6, 0.67, `g₂ = ${deg(i.d2)} about ${i.a2}`, 'given', 15),
  ], V_CJ),
  widget: () => ({ k: 'point3', start: CT_START }),
  truth: (i) => v3(sc3(ctAxis(i), 1.5)),
  judge: (p, i) => { const e = angTo(p, ctAxis(i)); return { ok: norm(p) > 0.5 && e < 15 * DEG, err: e }; },
  live: (_i, p) => (norm(p) > 0.3 ? [{ k: 'axis3', point: [0, 0, 0], dir: v3(sc3(p, 1 / norm(p))), length: 3.4, role: 'pred' }] : []),
  reveal: (i) => {
    const mid = v3(mulV(ctR(i.a2, i.d2), [0, 0, 1.5]));
    return [{ k: 'axis3', point: [0, 0, 0], dir: ctAxis(i), length: 3.4, role: 'truth', solid: true }, ...curl3([0, 0, 0], ctAxis(i), 1, 'truth', 0.3, 1.3),
      { k: 'path3', pts: turnPath(AXV[i.a2], [0, 0, 1.5], i.d2 * DEG), role: 'truth', width: 2 }, { k: 'path3', pts: turnPath(AXV[i.a1], mid, i.d1 * DEG), role: 'truth', width: 2 },
      A3([0, 0, 0], v3(sc3(ctAxis(i), 1.5)), 'truth', 'g₁g₂ẑ')];
  },
  hints: (i) => {
    const mid = v3(mulV(ctR(i.a2, i.d2), [0, 0, 1.5]));
    return [
      [ring3([0, 0, 1.5], 0.18), note3([0.2, 0, 1.9], 'h’s axis')],
      [hudT(V_CJ, 0.5, 0.9, 'inner g₂ first', 'hint', 15)],
      [{ k: 'path3', pts: turnPath(AXV[i.a2], [0, 0, 1.5], i.d2 * DEG), role: 'hint', width: 3 }, note3(up(mid, 0.3), 'g₂ẑ')],
      [{ k: 'path3', pts: turnPath(AXV[i.a1], mid, i.d1 * DEG), role: 'hint', width: 3 }, hudT(V_CJ, 0.5, 0.77, 'then g₁ carries it', 'hint', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => norm(p) > 0.3 && angTo(p, ctWrong(i)) < 15 * DEG, hint: () => [hudT(V_CJ, 0.5, 0.64, 'inner g acts first', 'hint', 15)] },
    { test: (p) => norm(p) > 0.3 && angTo(p, [0, 0, 1]) < 15 * DEG, hint: () => [hudT(V_CJ, 0.5, 0.64, 'the axis moves', 'hint', 15)] },
    { test: (p, i) => norm(p) > 0.3 && angTo(p, v3(mulV(ctR(i.a2, i.d2), [0, 0, 1]))) < 15 * DEG, hint: () => [hudT(V_CJ, 0.5, 0.64, 'g₁ acts too', 'hint', 15)] },
  ],
}));

// Which turns are conjugate (same similarity class) to the shown one? Same angle, any axis.
interface TC { ang: number; ax: string }
const AXN = ['x', 'y', 'z', '−z', '(1, 1, 0)'];
/** A turn wedge seen from the tip of its axis (⊙ at c): counter-clockwise for ang > 0. */
const wedge = (c: V2, r: number, ang: number, role: Role = 'given', dash = false): El2[] => [
  arcR(c, r, Math.min(0, ang * DEG), Math.max(0, ang * DEG), role, dash),
  seg(c, c2(add2(c, [r + 0.15, 0])), 'fixed', 1.5), seg(c, c2(add2(c, mul2(u2(ang * DEG), r + 0.15))), role, 2.5, dash),
  arr(c2(add2(c, mul2(u2((ang - Math.sign(ang) * 14) * DEG), r))), c2(add2(c, mul2(u2(ang * DEG), r))), role, undefined, 2.5),
];
const turnCard = ({ ang, ax }: TC): Scene2 => card([-3.2, -1.7, 3.2, 1.7],
  ...wedge([0.4, -0.3], 1.0, ang), pt([0.4, -0.3], 'given', undefined, 4), txt([0.4, ang > 0 ? -0.75 : 0.15], `${ax} ⊙`, 14),
  ...(ax === '−z' ? [...wedge([-2.0, -0.5], 0.6, -ang, 'fixed', true), txt([-2.0, ang > 0 ? -0.15 : -0.9], 'z ⊙', 13, 'fixed')] : []),
  txt([0, 1.35], `${deg(ang)} about ${ax}`, 17));
P.push(defineProbe<{ ref: number; cards: TC[] }, number[]>({
  id: 'lie.conjugation/similar-turns', concept: 'lie.conjugation', pattern: 'pick-picture', prompt: 'Pick every turn conjugate to h.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const ref = r.pick([90, 120, 60]);
    const angs = [ref, -ref, ref, 180, ref === 90 ? 45 : 90, ref === 120 ? 60 : 120, -ref / 2];
    const cards = r.shuffle(angs).slice(0, 4).map((ang) => ({ ang, ax: r.pick(AXN) }));
    return { ref, cards };
  }, ({ ref, cards }) => { const t = cards.filter((c) => Math.abs(c.ang) === ref).length; return t >= 1 && t <= 3 && cards.some((c) => c.ax !== 'z' && Math.abs(c.ang) === ref); }),
  scene: ({ ref }) => scene2(WV,
    arcR([0, -1.2], 1.8, 0, ref * DEG, 'accent'), seg([0, -1.2], [2.2, -1.2], 'fixed', 1.5), seg([0, -1.2], c2(add2([0, -1.2], mul2(u2(ref * DEG), 2.1))), 'accent', 3),
    pt([0, -1.2], 'accent', 'z ⊙', 5),
    txt([-5.8, 2.2], `h = ${ref}° about z`, 20, 'accent'),
    txt([5.8, 2.2], 'ghg⁻¹', 22), txt([5.8, 1.5], 'g: any turn', 15, 'fixed')),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map(turnCard) }),
  truth: ({ ref, cards }) => cards.map((c, j) => (Math.abs(c.ang) === ref ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ref, cards }) => [truthText([-5.8, -2.2], cards.map((c, j) => `${String.fromCharCode(65 + j)}${Math.abs(c.ang) === ref ? '✓' : '✗'}`).join('  '), 18),
    ...wedge([-6.6, -0.6], 0.8, ref, 'truth'), txt([-5.2, -0.6], `±${ref}°`, 16, 'truth')],
  hints: ({ ref }) => [
    [box([-5.8, 2.2], 4.4, 0.7)],
    [...wedge([4.6, -0.9], 0.9, ref, 'hint'), pt([4.6, -0.9], 'hint', 'gẑ ⊙', 4), arr([2.5, -1.1], [3.9, -1.1], 'hint', undefined, 2), note([5.8, 0.9], 'same arc, moved', 14)],
    [arcR([0, -1.2], 2.4, 0, ref * DEG, 'hint', true), note([5.8, 0.35], 'the angle stays', 15)],
    [...wedge([3.0, -1.9], 0.6, -ref, 'hint', true), txt([3.0, -1.5], '−ω ⊙', 13, 'hint'), note([5.0, -2.5], `−${ref}° about −ω`, 14)],
  ],
  misconceptions: [
    { test: (p, { ref, cards }) => cards.some((c, j) => c.ang === -ref && !p.includes(j)), hint: () => [note([-5.8, -1.5], 'flip the axis: −θ counts', 15)] },
    { test: (p, { ref, cards }) => p.some((j) => Math.abs(cards[j]!.ang) !== ref), hint: () => [note([-5.8, -1.5], 'the angles must match', 15)] },
    { test: (p, { ref, cards }) => cards.some((c, j) => c.ang === ref && c.ax !== 'z' && !p.includes(j)), hint: () => [note([-5.8, -1.5], 'any axis works', 15)] },
  ],
}));

// ═════════════ lie.adjoint-action ═════════════
const V_AD = cam(8.5, [0.3, 0.3, 0.2], -0.85, 0.62);
interface AA { a: number; p: V2; q: V2 }
const aaT = ({ a, p, q }: AA): V2 => act(pose(a, p[0], p[1]), q);
P.push(defineProbe<AA, V3>({
  id: 'lie.adjoint-action/moved-axis', concept: 'lie.adjoint-action', pattern: 'place-point', prompt: 'Where does the axis of Ad_g ξ stand?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ a: r.pick([90, -90, 180]), p: [r.int(-2, 2), r.int(-2, 2)] as V2, q: [r.pick([-1, 1, 2]), r.pick([-1, 0, 1])] as V2 }),
    (i) => { const t = aaT(i); return len2(i.p) >= 1.5 && Math.abs(t[0]) <= 3 && Math.abs(t[1]) <= 3 && dist2(t, i.q) > 1.2 && dist2(t, add2(i.q, i.p)) > 1 && dist2(t, i.p) > 0.8; }),
  scene: (i) => scene3([
    floor(7), F3(I4, 'fixed', 'S', 0.8),
    F3(homog(rotZ(i.a * DEG), [i.p[0], i.p[1], 0]), 'given', 'g', 0.9),
    { k: 'axis3', point: [i.q[0], i.q[1], 0], dir: [0, 0, 1], length: 3, role: 'accent', solid: true },
    ...curl3([i.q[0], i.q[1], 0], [0, 0, 1], 1, 'accent', 0.3, 1.2), { k: 'text3', at: [i.q[0], i.q[1], 1.75], text: 'ξ: spin', role: 'accent', size: 15 },
    hudT(V_AD, -0.6, 0.9, 'Ad_g ξ = g ξ̂ g⁻¹', 'given', 19),
  ], V_AD),
  widget: () => ({ k: 'point3', start: [3.5, -3.5, 0] }),
  truth: (i) => { const t = aaT(i); return [t[0], t[1], 0]; },
  // only the foot on the floor matters: the axis is vertical whatever height the point has
  judge: (p, i) => { const t = aaT(i), e = Math.hypot(p[0] - t[0], p[1] - t[1]); return { ok: e <= 0.3, err: e }; },
  live: (_i, p) => [{ k: 'axis3', point: [p[0], p[1], 0], dir: [0, 0, 1], length: 3, role: 'pred' }],
  reveal: (i) => {
    const t = aaT(i);
    return [{ k: 'axis3', point: [t[0], t[1], 0], dir: [0, 0, 1], length: 3, role: 'truth', solid: true }, { k: 'point3', at: [t[0], t[1], 0], role: 'truth', size: 0.1, label: 'g·q' },
      { k: 'segment3', a: [0, 0, 0.03], b: [i.q[0], i.q[1], 0.03], role: 'fixed', width: 2, dash: true },
      { k: 'segment3', a: [i.p[0], i.p[1], 0.03], b: [t[0], t[1], 0.03], role: 'truth', width: 2.5, dash: true, label: 'q rides g' },
      A3([i.q[0], i.q[1], 0.6], [t[0], t[1], 0.6], 'truth', undefined, 2)];
  },
  hints: (i) => {
    const R = rot2v(i.q, i.a * DEG);
    return [
      [ring3([i.q[0], i.q[1], 0], 0.3)],
      [nudge3([0, 0, 0.05], [i.p[0], i.p[1], 0.05], 'g moves S here')],
      [{ k: 'path3', pts: xs(0, 2 * PI, 40).map((t) => v3([i.p[0] + len2(i.q) * Math.cos(t), i.p[1] + len2(i.q) * Math.sin(t), 0.02])), role: 'hint', width: 2.5 }],
      [A3([i.p[0], i.p[1], 0.05], v3([i.p[0] + R[0] * 0.6, i.p[1] + R[1] * 0.6, 0.05]), 'hint', 'q, turned', 3)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.hypot(p[0] - i.q[0] - i.p[0], p[1] - i.q[1] - i.p[1]) < 0.3, hint: () => [hudT(V_AD, 0.5, 0.9, 'turn q by g too', 'hint', 15)] },
    { test: (p, i) => Math.hypot(p[0] - i.q[0], p[1] - i.q[1]) < 0.3, hint: () => [hudT(V_AD, 0.5, 0.9, 'the axis rides on g', 'hint', 15)] },
  ],
}));

// Ad_g as a derivative: the curve t ↦ g·e^(tξ)·g⁻¹ through e; for a slide ξ = v it is the slide by t·Rv.
interface CV { g: Pose2; v: V2 }
const cvT = ({ g, v }: CV): V2 => c2(rot2v(v, g.t));
const CV_START: V2 = [1.5, 1.5];
P.push(defineProbe<CV, V2>({
  id: 'lie.adjoint-action/conjugated-curve', concept: 'lie.adjoint-action', pattern: 'place-vector', prompt: 'Draw the velocity at e of the conjugated curve.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ g: pose(r.pick([90, -90, 180]), r.pick([-4, -3, 3, 4]), r.pick([-2, -1, 1, 2])), v: r.pick([[2, 0], [0, 2], [1, 2], [2, 1], [-2, 1]] as V2[]) }),
    (i) => inBox(add2(org(i.g), cvT(i)), VS, 1) && dist2(cvT(i), i.v) > 1),
  scene: (i) => scene2(VS, grid(2), fr(E2, 'fixed', 'e', 0.9), fr(i.g, 'given', 'g', 1),
    arr([0, 0], i.v, 'accent', 'ξ', 3), seg(i.v, c2(mul2(i.v, 1.8)), 'accent', 1.5, true),
    txt([-6.6, 3.7], 'h(t) = e^(tξ): a slide', 17, 'accent'), txt([-6.6, 2.9], 'g h(t) g⁻¹', 18), txt([6.6, 3.7], 'Ad_g ξ = ?', 20)),
  widget: () => ({ k: 'vector', from: [0, 0], start: CV_START, snap: 0.5 }),
  truth: cvT,
  reveal: (i) => [truthArrow([0, 0], cvT(i), 'Ad_g ξ'), fr({ t: 0, x: cvT(i)[0] * 0.5, y: cvT(i)[1] * 0.5 }, 'truth', undefined, 0.6, true), truthText([6.6, 2.9], 'R ξ: turned by g', 16)],
  hints: (i) => {
    const pg = org(i.g), hv = c2(mul2(i.v, 0.5)), gh = c2(add2(pg, rot2v(hv, i.g.t)));
    return [
      [ring(i.v, 0.4), ring(pg, 0.5)],
      [note([6.6, 2.9], 'slide carried by g', 15)],
      [fr({ t: 0, x: hv[0], y: hv[1] }, 'hint', 'h(½)', 0.6, true), fr({ ...i.g, x: gh[0], y: gh[1] }, 'hint', 'g h(½)', 0.7, true), arr(pg, gh, 'hint', undefined, 2)],
      [arr(pg, c2(add2(pg, cvT(i))), 'hint', 'seen from g', 2), note([6.6, 2.2], 'then g⁻¹: back to e', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, i.v) < 0.3, hint: () => [note([6.6, -3.7], 'g turns the slide', 15)] },
    { test: (p, i) => i.g.t !== wrap(PI) && dist2(p, c2(rot2v(i.v, -i.g.t))) < 0.3, hint: () => [note([6.6, -3.7], 'turn the way g turns', 15)] },
  ],
}));

// Ad_g in an abelian group does nothing; in SE(2) a turn turns a slide.
type AK = 'R2' | 'turn' | 'shift' | 'turnshift';
type AO = 'same' | 'rot' | 'neg' | 'back';
interface AB { kind: AK; th: number; v: V2; p: V2; ord: AO[] }
const abArrow = (o: AO, { v, th }: AB): V2 => c2(o === 'same' ? v : o === 'rot' ? rot2v(v, th * DEG) : o === 'neg' ? mul2(v, -1) : rot2v(v, -th * DEG));
const turnsAB = (k: AK) => k === 'turn' || k === 'turnshift';
const abAns = (k: AK): AO => (turnsAB(k) ? 'rot' : 'same');
P.push(defineProbe<AB, number>({
  id: 'lie.adjoint-action/abelian', concept: 'lie.adjoint-action', pattern: 'pick-picture', prompt: 'Which arrow is Ad_g ξ?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(['R2', 'shift', 'turn', 'turn', 'turnshift'] as AK[]), th: r.pick([90, -90]), v: r.pick([[1.5, 0], [0, 1.5], [1, 1], [-1.5, 0.5]] as V2[]), p: [r.pick([-2.5, 2.5]), r.pick([-1.5, 1.5])] as V2, ord: r.shuffle(['same', 'rot', 'neg', 'back'] as AO[]) }),
  scene: (i) => scene2(WV, grid(1),
    ...(i.kind === 'R2' ? [arr([0, 0], i.p, 'given', 'g', 2)]
      : i.kind === 'turn' ? [fr(pose(i.th, 0, 0), 'given', undefined, 1.5), arcR([0, 0], 0.45, Math.min(0, i.th * DEG), Math.max(0, i.th * DEG), 'given'), txt(c2(rot2v([1.5, 0.4], i.th * DEG)), 'g', 16)]
      : [fr(pose(i.kind === 'turnshift' ? i.th : 0, i.p[0], i.p[1]), 'given', 'g', 1)]),
    fr(E2, 'fixed', 'e', 0.6), arr([0, 0], i.v, 'accent', 'ξ', 3),
    txt([-5.8, 2.2], i.kind === 'R2' ? 'G = R² (+)' : 'G = SE(2)', 20),
    txt([-5.8, 1.5], i.kind === 'R2' ? 'ξ: a velocity' : 'ξ: a slide', 15, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.ord.map((o) => card([-3.6, -1.9, 3.6, 1.9], grid(0), fr(E2, 'fixed', undefined, 0.5), arr([0, 0], abArrow(o, i), 'given', undefined, 3))) }),
  truth: (i) => i.ord.indexOf(abAns(i.kind)),
  reveal: (i) => [truthArrow([0, 0], abArrow(abAns(i.kind), i), 'Ad_g ξ')],
  hints: (i) => [
    [box([-5.8, 2.2], 3.6, 0.7)],
    [note([5.8, 2.2], 'Ad_g ξ = gξg⁻¹', 15)],
    [note([5.8, 1.5], 'does g commute?', 15)],
    turnsAB(i.kind) ? [arr([0, 0], c2(mul2(unit2(rot2v(i.v, i.th * DEG / 3)), 1.2)), 'hint', 'turning…'), note([5.8, 0.8], i.kind === 'turnshift' ? 'only turns act' : 'g turns ξ', 15)]
      : [note([5.8, 0.8], i.kind === 'R2' ? 'a + b = b + a' : 'shifts commute', 15)],
  ],
  misconceptions: [
    { test: (p, i) => !turnsAB(i.kind) && i.ord[p] !== 'same', hint: () => [note([5.8, -2.0], 'commuting: gξg⁻¹ = ξ', 15)] },
    { test: (p, i) => turnsAB(i.kind) && i.ord[p] === 'same', hint: () => [note([5.8, -2.0], 'a turn turns slides', 15)] },
    { test: (p, i) => i.kind === 'turnshift' && i.ord[p] !== 'rot', hint: () => [note([5.8, -2.0], 'the shift does nothing', 15)] },
  ],
}));

// ═════════════ lie.coadjoint-action ═════════════
const adSE2 = (g: Pose2): number[][] => { const c = Math.round(Math.cos(g.t)), s = Math.round(Math.sin(g.t)); return [[c, -s, g.y], [s, c, -g.x], [0, 0, 1]].map((r) => r.map((x) => x + 0)); };
type CK = 'T' | 'A' | 'I' | 'IT';
const coMat = (k: CK, g: Pose2): number[][] => k === 'A' ? adSE2(g) : k === 'T' ? transpose(adSE2(g)) : k === 'I' ? adSE2(inv2(g)) : transpose(adSE2(inv2(g)));
interface CO { g: Pose2; ord: CK[] }
P.push(defineProbe<CO, number>({
  id: 'lie.coadjoint-action/transpose', concept: 'lie.coadjoint-action', pattern: 'pick-picture', prompt: 'Which matrix is Ad*_g?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ g: pose(r.pick([90, -90]), r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])), ord: r.shuffle(['T', 'A', 'I', 'IT'] as CK[]) }),
    ({ g }) => { const ks: CK[] = ['T', 'A', 'I', 'IT']; return ks.every((a, i) => ks.every((b, j) => i >= j || maxAbsDiff(coMat(a, g), coMat(b, g)) > 0.5)); }),
  scene: ({ g }) => scene2([-7, -2.5, 7, 2.5],
    txt([-4.6, 1.0], 'Ad_g =', 20), ...tmat([-2.4, 1.0], adSE2(g), 'accent', 0.75, 0.6, 18),
    txt([2.4, 1.0], 'Ad*_g = ?', 20),
    txt([0, -1.2], '⟨Ad*_g α, ξ⟩ = ⟨α, Ad_g ξ⟩', 18),
    txt([0, -1.95], 'ξ = (v_x, v_y, ω)', 14, 'fixed')),
  widget: ({ g, ord }) => ({ k: 'choice', options: ord.map((k) => card([-2.4, -1.25, 2.4, 1.25], ...tmat([0, 0], coMat(k, g), 'given', 0.8, 0.62, 17))) }),
  truth: ({ ord }) => ord.indexOf('T'),
  reveal: ({ g }) => {
    const col = tmPos([-2.4, 1.0], 3, 3, 1, 2, 0.75, 0.6), row = tmPos([5.2, 1.0], 3, 3, 2, 1, 0.7, 0.55);
    return [...tmat([5.2, 1.0], coMat('T', g), 'truth', 0.7, 0.55, 16),
      { ...box(col, 0.6, 1.9), role: 'truth' }, { ...box(row, 2.2, 0.48), role: 'truth' },
      arr([col[0], col[1] - 1.0], [row[0] - 1.15, row[1] - 0.1], 'truth', undefined, 2), truthText([1.4, -0.2], 'column → row', 14)];
  },
  hints: ({ g }) => {
    const A = adSE2(g);
    return [
      [box([-2.4, 1.0], 2.6, 2.0)],
      [note([2.4, 0.2], 'move Ad across ⟨ , ⟩', 15)],
      [box(tmPos([-2.4, 1.0], 3, 3, 1, 2, 0.75, 0.6), 0.6, 1.9), note([-0.6, 2.25], 'column → row', 14)],
      [note([2.4, -0.5], `row 3: (${A[0]![2]}, ${A[1]![2]}, 1)`.replace(/-/g, '−'), 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 'A', hint: () => [note([5.2, 2.0], 'A moves across ⟨ , ⟩', 15)] },
    { test: (p, { ord }) => ord[p] === 'I' || ord[p] === 'IT', hint: () => [note([5.2, 2.0], 'dual, not inverse', 15)] },
  ],
}));

// Ad*_(k⁻¹) carries a force (a covector) by the rigid motion k: two in a row = one move.
interface CC { g: Pose2; h: Pose2; a: V2; f: V2; hFirst: boolean; ord: string[] }
const VCC: Box4 = [-8.4, -3.2, 8.4, 3.2];
const VCCin: Box4 = [-4.4, -3.2, 4.4, 3.2];
const moveF = (k: Pose2, a: V2, f: V2): [V2, V2] => [act(k, a), c2(rot2v(f, k.t))];
const CC_OPTS = ['gh', 'hg', 'g⁻¹h⁻¹', 'h⁻¹g⁻¹'];
const ccEnd = (i: CC) => (i.hFirst ? cmp(i.g, i.h) : cmp(i.h, i.g));
P.push(defineProbe<CC, number>({
  id: 'lie.coadjoint-action/compose', concept: 'lie.coadjoint-action', pattern: 'pick-picture', prompt: 'Which single element moves F the same way?', difficulty: 3,
  promptFor: ({ hFirst }) => (hFirst ? 'h acts, then g: which single k?' : 'g acts, then h: which single k?'),
  generate: (r) => { const hFirst = r.int(0, 1) === 1; return tryGen(r, () => ({
    g: pose(r.pick([90, -90, 180]), r.int(-2, 2), r.int(-2, 2)), h: pose(r.pick([90, -90]), r.int(-2, 2), r.int(-1, 1)),
    a: [r.pick([-1, 1]), r.pick([-1, 1])] as V2, f: r.pick([[1.2, 0], [0, 1.2], [-1.2, 0]] as V2[]), hFirst, ord: r.shuffle([...CC_OPTS]),
  }), (i) => {
    const [e, ] = moveF(ccEnd(i), i.a, i.f), [w] = moveF(i.hFirst ? cmp(i.h, i.g) : cmp(i.g, i.h), i.a, i.f), [m] = moveF(i.hFirst ? i.h : i.g, i.a, i.f);
    return [e, m, i.a, org(i.g), org(i.h)].every((q) => inBox(q, VCCin, 1.3)) && dist2(e, w) > 1.2 && dist2(e, i.a) > 1.2 && [org(i.g), org(i.h), [0, 0] as V2].every((q) => dist2(q, i.a) > 1.3 && dist2(q, add2(i.a, i.f)) > 0.8 && dist2(q, e) > 1 && dist2(q, m) > 0.9) && len2(org(i.g)) >= 1 && len2(org(i.h)) >= 1 && dist2(org(i.g), org(i.h)) > 1;
  }, 4000); },
  scene: (i) => {
    const [e, fe] = moveF(ccEnd(i), i.a, i.f);
    return scene2(VCC, grid(2), fr(E2, 'fixed', 'e', 0.6), fr(i.g, 'given', 'g', 0.8), fr(i.h, 'given', 'h', 0.8),
      pt(i.a, 'accent', undefined, 5), arr(i.a, c2(add2(i.a, i.f)), 'accent', 'F', 3),
      pt(e, 'given', undefined, 5), arr(e, c2(add2(e, fe)), 'given', 'after both', 2.5),
      txt([-6.2, 2.4], 'Φ(k, F) = Ad*_(k⁻¹) F', 17));
  },
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((s) => textCard(s, 26)) }),
  truth: (i) => i.ord.indexOf(i.hFirst ? 'gh' : 'hg'),
  reveal: (i) => [truthText([-6.2, 1.6], `k = ${i.hFirst ? 'gh' : 'hg'}`, 20)],
  hints: (i) => {
    const [e] = moveF(ccEnd(i), i.a, i.f), [m, fm] = moveF(i.hFirst ? i.h : i.g, i.a, i.f);
    return [
      [ring(i.a, 0.5), ring(e, 0.5)],
      [arr(m, c2(add2(m, fm)), 'hint', i.hFirst ? 'after h' : 'after g', 3)],
      [note([6.2, 2.4], 'each step uses k⁻¹', 15)],
      [note([6.2, 1.6], '(ab)⁻¹ = b⁻¹a⁻¹', 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ord[p] === (i.hFirst ? 'hg' : 'gh'), hint: () => [note([6.2, -2.4], 'the later move goes left', 15)] },
    { test: (p, i) => i.ord[p]!.includes('⁻¹'), hint: () => [note([6.2, -2.4], 'k⁻¹ is built into Φ', 15)] },
  ],
}));

// Ad*_g on its own: Φ(k, F) = Ad*_(k⁻¹)F moves F by k, so Ad*_g = Φ(g⁻¹, ·) moves F by g⁻¹ (backwards).
type BK = 'inv' | 'fwd' | 'turn' | 'slide';
interface CBK { g: Pose2; a: V2; f: V2; ord: BK[] }
const bkMove = (k: BK, { g, a, f }: CBK): [V2, V2] => k === 'inv' ? moveF(inv2(g), a, f) : k === 'fwd' ? moveF(g, a, f) : k === 'turn' ? [a, c2(rot2v(f, g.t))] : [c2(add2(a, org(g))), f];
const VBK: Box4 = [-4.6, -3.2, 4.6, 3.2];
P.push(defineProbe<CBK, number>({
  id: 'lie.coadjoint-action/backwards', concept: 'lie.coadjoint-action', pattern: 'pick-picture', prompt: 'Which arrow is Ad*_g F?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ g: pose(r.pick([90, -90, 180]), r.int(-2, 2), r.int(-2, 2)), a: [r.pick([-1, 1, 2]), r.pick([-1, 1])] as V2, f: r.pick([[1.2, 0], [0, 1.2], [-1.2, 0], [0, -1.2]] as V2[]), ord: r.shuffle(['inv', 'fwd', 'turn', 'slide'] as BK[]) }),
    (i) => {
      const ks: BK[] = ['inv', 'fwd', 'turn', 'slide'], m = ks.map((k) => bkMove(k, i));
      return len2(org(i.g)) >= 1.5 && m.every(([q, v]) => inBox(q, VBK, 0.9) && inBox(add2(q, v), VBK, 0.4)) && inBox(org(i.g), VBK, 0.9)
        && m.every((x, j) => m.every((y, k) => k <= j || dist2(x[0], y[0]) > 0.9 || dist2(x[1], y[1]) > 0.9))
        && dist2(m[0]![0], i.a) > 0.9 && dist2(m[0]![0], org(i.g)) > 0.6 && dist2(i.a, org(i.g)) > 0.9;
    }, 400),
  scene: (i) => scene2(VCC, grid(2), fr(E2, 'fixed', 'e', 0.6), fr(i.g, 'given', 'g', 0.8),
    pt(i.a, 'accent', undefined, 5), arr(i.a, c2(add2(i.a, i.f)), 'accent', 'F', 3),
    txt([-6.2, 2.4], 'Φ(k, F) = Ad*_(k⁻¹) F', 17), txt([-6.2, 1.7], 'moves F by k', 15, 'fixed'), txt([6.2, 2.4], 'Ad*_g F = ?', 20)),
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => { const [q, v] = bkMove(k, i); return card(VBK, grid(0), fr(E2, 'fixed', undefined, 0.5), fr(i.g, 'fixed', undefined, 0.6),
    arr(i.a, c2(add2(i.a, i.f)), 'fixed', undefined, 1.5), pt(q, 'given', undefined, 5), arr(q, c2(add2(q, v)), 'given', undefined, 3)); }) }),
  truth: (i) => i.ord.indexOf('inv'),
  reveal: (i) => { const [q, v] = bkMove('inv', i); return [pt(q, 'truth', undefined, 6), truthArrow(q, c2(add2(q, v)), 'Ad*_g F'), truthText([6.2, 1.6], 'k = g⁻¹', 18)]; },
  hints: (i) => {
    const [q] = bkMove('inv', i);
    return [
      [ring(org(i.g), 0.55)],
      [note([6.2, 1.6], 'Ad*_g = Φ(g⁻¹, ·)', 15)],
      [arr(org(i.g), [0, 0], 'hint', 'k = g⁻¹', 2.5), note([6.2, 0.9], 'Ad* runs backwards', 15)],
      [ring(q, 0.35), note(add2(q, [0, -0.6]), 'g⁻¹·a', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ord[p] === 'fwd', hint: () => [note([6.2, -2.4], 'Ad*_g is Φ(g⁻¹)', 15)] },
    { test: (p, i) => i.ord[p] === 'turn', hint: () => [note([6.2, -2.4], 'it slides too', 15)] },
    { test: (p, i) => i.ord[p] === 'slide', hint: () => [note([6.2, -2.4], 'it turns too', 15)] },
  ],
}));

// ═════════════ lie.lifted-action ═════════════
const VL = VSin;
interface LT { th: number; c: V2; x: V2; v: V2 }
const ltX = ({ th, c, x }: LT): V2 => c2(add2(c, rot2v(sub2(x, c), th * DEG)));
P.push(defineProbe<LT, V2>({
  id: 'lie.lifted-action/turned-arrow', concept: 'lie.lifted-action', pattern: 'place-vector', prompt: 'Draw the arrow carried to Φ_g(x).', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ th: r.pick([90, -90, 180]), c: [r.int(-1, 1), r.int(-1, 1)] as V2, x: [r.int(-3, 3), r.int(-2, 2)] as V2, v: r.pick([[1.5, 0], [0, 1.5], [1, 1], [-1, 1], [1.5, 0.5], [0.5, -1.5]] as V2[]) }),
    (i) => { const X = ltX(i); return dist2(i.x, i.c) >= 2 && inBox(X, VL, 1.8) && inBox(i.x, VL, 1.8) && dist2(X, i.x) > 2 && inBox(add2(X, i.v), VL, 0.4); }),
  scene: (i) => {
    const X = ltX(i);
    return scene2(VS, grid(2), pt(i.c, 'accent', 'c', 6), ...spin(i.c, i.th, 'accent', 0.55, `g: ${deg(i.th)}`),
      poly(xs(0, i.th * DEG, 24).map((a) => c2(add2(i.c, rot2v(sub2(i.x, i.c), a)))), 'fixed', 1.5, true),
      pt(i.x, 'given', 'x'), arr(i.x, c2(add2(i.x, i.v)), 'given', 'v', 3), pt(X, 'given', 'Φ_g(x)', 7));
  },
  widget: (i) => { const X = ltX(i); return { k: 'vector', from: X, start: c2(add2(X, i.v)), snap: 0.5 }; },
  truth: (i) => c2(add2(ltX(i), rot2v(i.v, i.th * DEG))),
  reveal: (i) => [truthArrow(ltX(i), c2(add2(ltX(i), rot2v(i.v, i.th * DEG))), 'TΦ_g v')],
  hints: (i) => {
    const X = ltX(i);
    return [
      [ring(c2(add2(i.x, mul2(i.v, 0.5))), 0.6)],
      [note(add2(X, [0, -0.8]), 'arrows turn too', 14)],
      [circ(X, len2(i.v), 'hint', 2, true)],
      [arr(X, c2(add2(X, rot2v(i.v, i.th * DEG / 2))), 'hint', 'half way')],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, add2(ltX(i), i.v)) < 0.3, hint: () => [note([7.2, 3.7], 'TΦ_g turns the arrow', 15)] },
    { test: (p, i) => i.th !== 180 && dist2(p, add2(ltX(i), rot2v(i.v, -i.th * DEG))) < 0.3, hint: () => [note([7.2, 3.7], 'turn it the same way', 15)] },
  ],
}));

type LK = 'slide' | 'turn';
type LO = 'same' | 'rot' | 'neg' | 'double';
interface LS { kind: LK; th: number; v: V2; x: V2; s: V2; ord: LO[] }
const lsArrow = (o: LO, { v, th }: LS, k = 1): V2 => c2(mul2(o === 'same' ? v : o === 'rot' ? rot2v(v, th * DEG) : o === 'neg' ? mul2(v, -1) : mul2(v, 2), k));
const lsX = (i: LS): V2 => (i.kind === 'slide' ? c2(add2(i.x, i.s)) : c2(rot2v(i.x, i.th * DEG)));
/** The slide arrow's label: at its midpoint, pushed sideways away from the arrow v. */
const slideLbl = (i: LS): V2 => { const X = lsX(i), q = unit2(perp(sub2(X, i.x))), sg = dot2(q, i.v) > 0 ? -1 : 1; return c2(add2(mul2(add2(i.x, X), 0.5), mul2(q, 0.45 * sg))); };
P.push(defineProbe<LS, number>({
  id: 'lie.lifted-action/slide-or-turn', concept: 'lie.lifted-action', pattern: 'pick-picture', prompt: 'Which arrow sits at the moved point?', difficulty: 2,
  promptFor: ({ kind }) => (kind === 'slide' ? 'A slide moves x: which arrow?' : 'A turn moves x: which arrow?'),
  generate: (r) => tryGen(r, () => ({ kind: r.pick(['slide', 'slide', 'turn'] as LK[]), th: r.pick([90, -90]), v: r.pick([[1, 0], [0, 1], [-1, 0], [0.7, 0.7]] as V2[]), x: [r.pick([-2, -1, 1, 2]), r.pick([-1, 1])] as V2, s: [r.pick([-3, -2, 2, 3]), r.pick([-1, 1, 2])] as V2, ord: r.shuffle(['same', 'rot', 'neg', 'double'] as LO[]) }),
    (i) => inBox(lsX(i), [-4.4, -3, 4.4, 3], 1.2) && dist2(lsX(i), i.x) > 1.5),
  scene: (i) => {
    const X = lsX(i);
    return scene2(WV, grid(1), pt(i.x, 'given', 'x'), arr(i.x, c2(add2(i.x, i.v)), 'given', 'v', 3),
      ...(i.kind === 'slide' ? [arr(i.x, X, 'accent', undefined, 2), txt(slideLbl(i), 'g: slide', 15, 'accent')] : [pt([0, 0], 'accent', undefined, 5), ...spin([0, 0], i.th, 'accent', 0.5, `g: ${deg(i.th)}`)]),
      pt(X, 'given', 'Φ_g(x)', 7));
  },
  widget: (i) => ({ k: 'choice', options: i.ord.map((o) => card([-3.6, -1.9, 3.6, 1.9], grid(0), pt([0, 0], 'given', undefined, 6), arr([0, 0], lsArrow(o, i, 0.85), 'given', undefined, 3))) }),
  truth: (i) => i.ord.indexOf(i.kind === 'slide' ? 'same' : 'rot'),
  reveal: (i) => [truthArrow(lsX(i), c2(add2(lsX(i), lsArrow(i.kind === 'slide' ? 'same' : 'rot', i))), 'TΦ_g v')],
  hints: (i) => [
    [ring(c2(add2(i.x, mul2(i.v, 0.5))), 0.55)],
    [note([5.8, 2.2], 'TΦ_g v = R v', 15)],
    [note([5.8, 1.5], i.kind === 'slide' ? 'a slide: R = I' : `R turns ${deg(i.th)}`, 15)],
    [circ(lsX(i), len2(i.v), 'hint', 2, true)],
  ],
  misconceptions: [
    { test: (p, i) => i.kind === 'slide' && i.ord[p] === 'rot', hint: () => [note([5.8, -2.2], 'a slide turns nothing', 15)] },
    { test: (p, i) => i.kind === 'turn' && i.ord[p] === 'same', hint: () => [note([5.8, -2.2], 'arrows turn by R', 15)] },
    { test: (p, i) => i.ord[p] === 'double', hint: () => [note([5.8, -2.2], 'rigid: length is kept', 15)] },
  ],
}));


// ═════════════ lie.se3-acts-on-points ═════════════
const SE3R: { ax: Ax; d: number }[] = [{ ax: 'z', d: 90 }, { ax: 'z', d: -90 }, { ax: 'z', d: 180 }, { ax: 'x', d: 90 }, { ax: 'y', d: -90 }];
interface AP { ri: number; p: V3; q: V3 }
const apR = ({ ri }: AP) => axisRot(SE3R[ri]!.ax, SE3R[ri]!.d * DEG);
const apT = (i: AP): V3 => v3(add3(i.p, mulV(apR(i), i.q)));
const tup3 = (a: readonly number[]) => `(${a.map((x) => n(x)).join(', ')})`;
P.push(defineProbe<AP, V3>({
  id: 'lie.se3-acts-on-points/place-in-a', concept: 'lie.se3-acts-on-points', pattern: 'place-point', prompt: 'Place the point g_ab·q_b in frame A.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ ri: r.int(0, SE3R.length - 1), p: [r.int(-1, 2), r.int(-1, 2), r.pick([0, 0.5, 1])] as V3, q: [r.pick([-1, 0, 1]), r.pick([-1, 0, 1]), r.pick([0, 0, 1])] as V3 }),
    (i) => { const t = apT(i); return norm(i.q) >= 1 && norm(i.p) >= 1.4 && t[2] >= -0.2 && t[2] <= 2.2 && d3(t, add3(i.p, i.q)) > 0.6 && d3(t, i.p) > 0.6; }),
  scene: (i) => {
    const V = cam(7, [i.p[0] * 0.5, i.p[1] * 0.5, 0.5]);
    return scene3([
      floor(6), F3(I4, 'fixed', 'A', 1), F3(homog(apR(i), i.p), 'given', 'B', 1),
      hudT(V, -0.6, 0.9, `q_b = ${tup3(i.q)}`, 'accent', 19),
      hudT(V, -0.6, 0.77, 'q_a = p_ab + R_ab q_b', 'given', 15),
    ], V);
  },
  widget: (i) => ({ k: 'point3', start: [i.p[0], i.p[1], i.p[2] + 2.2] }),
  truth: apT,
  tolerance: 0.25,
  live: (i, q) => [{ k: 'segment3', a: i.p, b: q, role: 'pred', width: 1.5 }],
  reveal: (i) => [{ k: 'point3', at: apT(i), role: 'truth', size: 0.1, label: 'q_a' }, A3(i.p, apT(i), 'truth')],
  hints: (i) => {
    const R = apR(i), k = i.q.findIndex((x) => x !== 0), e = v3(sc3(mulV(R, AXV[(['x', 'y', 'z'] as Ax[])[k]!]), i.q[k]!));
    let at: V3 = i.p;
    const legs: El3[] = [];
    for (let j = 0; j < 3; j++) { if (!i.q[j]) continue; const nx = v3(add3(at, sc3(mulV(R, AXV[(['x', 'y', 'z'] as Ax[])[j]!]), i.q[j]!))); legs.push({ k: 'segment3', a: at, b: nx, role: 'hint', width: 3 }); at = nx; }
    return [
      [ring3(i.p, 0.25), note3(up(i.p, -0.4), 'start at B')],
      [nudge3(i.p, v3(add3(i.p, sc3(e, 0.8))), `along ${(['x', 'y', 'z'] as const)[k]}_b`)],
      [{ k: 'sphere3', c: i.p, r: norm(i.q), role: 'hint', opacity: 0.12 }],
      [...legs],
    ];
  },
  misconceptions: [
    { test: (p, i) => d3(p, add3(i.p, i.q)) < 0.25, hint: (i) => [hudT(cam(7, [i.p[0] * 0.5, i.p[1] * 0.5, 0.5]), 0.5, 0.9, 'walk along B’s axes', 'hint', 15)] },
    { test: (p, i) => d3(p, i.q) < 0.25, hint: (i) => [hudT(cam(7, [i.p[0] * 0.5, i.p[1] * 0.5, 0.5]), 0.5, 0.9, 'start from B’s origin', 'hint', 15)] },
  ],
}));

// Two actions in a row: q_c → q_b by g_bc, then → q_a by g_ab (planar slice of SE(3)).
interface CH { ab: Pose2; bc: Pose2; q: V2 }
const chT = (i: CH) => act(cmp(i.ab, i.bc), i.q);
P.push(defineProbe<CH, V2>({
  id: 'lie.se3-acts-on-points/chain', concept: 'lie.se3-acts-on-points', pattern: 'place-point', prompt: 'Apply g_bc, then g_ab: place q_a.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ ab: pose(r.pick([90, -90, 180]), r.int(-3, 3), r.int(-2, 2)), bc: pose(r.pick([90, -90, 0]), r.pick([1, 2, -1]), r.pick([0, 1, -1])), q: [r.pick([1, -1, 0]), r.pick([1, -1])] as V2 }),
    (i) => { const t = chT(i), c = cmp(i.ab, i.bc); return len2(org(i.ab)) >= 2 && [t, org(c), org(i.ab)].every((q) => inBox(q, VSin, 0.8)) && dist2(t, act(i.ab, i.q)) > 1 && dist2(t, org(i.ab)) > 0.7 && dist2(t, act(i.bc, act(i.ab, i.q))) > 0.8; }),
  scene: (i) => scene2(VS, grid(2), fr(E2, 'fixed', 'A', 0.9), fr(i.ab, 'given', 'B', 0.9),
    txt([-7.2, 3.7], 'q_a = g_ab g_bc q_c', 19),
    txt([-7.2, 2.9], `C in B: ${tup3([i.bc.x, i.bc.y])}, ${deg(Math.round(i.bc.t / DEG))}`, 15, 'accent'),
    txt([-7.2, 2.2], `q_c = ${tup3(i.q)}`, 16, 'accent')),
  widget: () => ({ k: 'point', start: [-7.5, -3.5], snap: 0.5 }),
  truth: chT,
  reveal: (i) => [truthPoint(chT(i), 'q_a'), fr(cmp(i.ab, i.bc), 'truth', 'C', 0.8)],
  hints: (i) => {
    const c = cmp(i.ab, i.bc);
    return [
      [ring(org(i.ab), 0.5)],
      [fr(c, 'hint', 'C', 0.8, true)],
      [circ(org(c), len2(i.q), 'hint', 2, true)],
      [seg(org(c), c2(add2(org(c), mul2(u2(c.t), i.q[0]))), 'hint', 3), note(c2(add2(org(c), [0, -0.7])), 'along C’s x', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, act(i.ab, i.q)) < 0.3, hint: () => [note([7.2, 3.7], 'first place C in B', 15)] },
    { test: (p, i) => dist2(p, act(i.bc, act(i.ab, i.q))) < 0.3, hint: () => [note([7.2, 3.7], 'g_bc acts first', 15)] },
  ],
}));

// ═════════════ lie.se3-acts-on-velocities ═════════════
interface VA2 { b: Pose2; qb: V2; v: V2 }
const vaQ = (i: VA2) => act(i.b, i.qb);
const vaT = (i: VA2) => c2(add2(vaQ(i), rot2v(i.v, i.b.t)));
P.push(defineProbe<VA2, V2>({
  id: 'lie.se3-acts-on-velocities/draw-in-a', concept: 'lie.se3-acts-on-velocities', pattern: 'place-vector', prompt: 'Draw the velocity of q in frame A.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ b: pose(r.pick([90, -90, 180]), r.int(-3, 3), r.int(-2, 2)), qb: [r.pick([1, 2]), r.pick([-1, 0, 1])] as V2, v: r.pick([[1, 0], [0, 1], [1.5, 0], [0, -1.5], [1, 1], [-1, 1], [2, 1]] as V2[]) }),
    (i) => { const q = vaQ(i), t = vaT(i); return len2(org(i.b)) >= 2 && inBox(q, VSin, 1.2) && inBox(t, VSin, 0.5) && dist2(q, org(i.b)) > 0.8 && dist2(t, add2(q, i.v)) > 0.8; }),
  scene: (i) => {
    const q = vaQ(i);
    return scene2(VS, grid(2), fr(E2, 'fixed', 'A', 0.9), fr(i.b, 'given', 'B', 1),
      { k: 'body', pose: i.b, shape: [[-0.5, -0.6], [2.6, -0.6], [2.6, 1.4], [-0.5, 1.4]].map((p) => [p[0]!, p[1]! - (i.qb[1] < 0 ? 1 : 0)] as V2), role: 'fixed', opacity: 0.35 },
      pt(q, 'given', 'q', 7),
      txt([-7.2, 3.7], `v_b = ${tup3(i.v)}`, 20, 'accent'), txt([-7.2, 2.9], 'in B’s axes', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'vector', from: vaQ(i), start: c2(add2(vaQ(i), i.v)), snap: 0.5 }),
  truth: vaT,
  reveal: (i) => [truthArrow(vaQ(i), vaT(i), 'v_a = R v_b')],
  hints: (i) => {
    const q = vaQ(i), ex = u2(i.b.t);
    return [
      [box([-7.2, 3.7], 3.6, 0.7)],
      [arr(q, c2(add2(q, mul2(ex, 1))), 'hint', 'x_b')],
      [circ(q, len2(i.v), 'hint', 2, true)],
      (() => { const ey = perp(ex), m = c2(add2(q, mul2(ex, i.v[0]))); return [
        ...(i.v[0] !== 0 ? [arr(q, m, 'hint', `${n(i.v[0])} x_b`)] : []),
        ...(i.v[1] !== 0 ? [arr(m, c2(add2(m, mul2(ey, i.v[1]))), 'hint', `${n(i.v[1])} y_b`)] : []),
      ]; })(),
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, add2(vaQ(i), i.v)) < 0.3, hint: () => [note([7.2, 3.7], 'turn it into A’s axes', 15)] },
    { test: (p, i) => dist2(p, add2(vaT(i), org(i.b))) < 0.3, hint: () => [note([7.2, 3.7], 'velocities do not shift', 15)] },
  ],
}));

type HO = 'q1' | 'q0' | 'v1' | 'v0';
interface HV { q: V3; v: V3; want: 'q' | 'v'; ord: HO[] }
const HV_B: V2 = [-2.6, -0.6], HV_U = 0.8;
/** q drawn at B + q_b on B's grid (unit HV_U); v drawn to the same scale, so its tip is the point q + v. */
const hvQ = (i: HV): V2 => c2(add2(HV_B, mul2([i.q[0], i.q[1]], HV_U)));
const hvTip = (i: HV): V2 => c2(add2(HV_B, mul2([i.q[0] + i.v[0], i.q[1] + i.v[1]], HV_U)));
const hoCol = (o: HO, { q, v }: HV) => (o[0] === 'q' ? [...q, Number(o[1])] : [...v, Number(o[1])]).map((x) => [x]);
P.push(defineProbe<HV, number>({
  id: 'lie.se3-acts-on-velocities/last-entry', concept: 'lie.se3-acts-on-velocities', pattern: 'pick-picture', prompt: 'Pick the homogeneous form.', difficulty: 2,
  promptFor: ({ want }) => (want === 'v' ? 'Pick the homogeneous form of v_b.' : 'Pick the homogeneous form of q_b.'),
  generate: (r) => tryGen(r, () => ({ q: [r.pick([1, 2]), r.pick([1, 2, -1]), 0] as V3, v: [r.pick([0, 1, -1]), r.pick([1, -1, 2]), 0] as V3, want: r.pick(['v', 'v', 'q'] as const), ord: r.shuffle(['q1', 'q0', 'v1', 'v0'] as HO[]) }),
    (i) => d3(i.q, i.v) > 1 && i.q[1] + i.v[1] <= 2.5 && i.q[1] + i.v[1] >= -1.5),
  scene: (i) => {
    const q = hvQ(i), tip = hvTip(i);
    return scene2([-8, -2.7, 8, 2.7],
      poly(rectP(HV_B[0] - 0.5, HV_B[1] - 1.2, HV_B[0] + 2.4, HV_B[1] + 2.0), 'fixed', 1.5, false, true, true),
      ...[-1, 1, 2].map((k) => seg([HV_B[0] - 0.5, HV_B[1] + k * HV_U], [HV_B[0] + 2.4, HV_B[1] + k * HV_U], 'fixed', 1)),
      ...[1, 2].map((k) => seg([HV_B[0] + k * HV_U, HV_B[1] - 1.2], [HV_B[0] + k * HV_U, HV_B[1] + 2.0], 'fixed', 1)),
      fr({ t: 0, x: HV_B[0], y: HV_B[1] }, 'given', 'B', 0.7),
      pt(q, 'accent', 'q', 7), arr(q, tip, 'accent', 'v', 3),
      txt([-5.8, 1.6], `q_b = ${tup3(i.q)}`, 18), txt([-5.8, 0.8], `v_b = ${tup3(i.v)}`, 18),
      txt([4.6, 1.9], 'g =', 18), ...tmat([5.9, 1.9], [['R', 'p'], ['0', '1']], 'given', 0.7, 0.55, 17));
  },
  widget: (i) => ({ k: 'choice', options: i.ord.map((o) => card([-2.6, -1.35, 2.6, 1.35], ...tmat([0, 0], hoCol(o, i), 'given', 0.8, 0.6, 17))) }),
  truth: (i) => i.ord.indexOf(i.want === 'v' ? 'v0' : 'q1'),
  reveal: (i) => [...tmat([-5.8, -1.4], hoCol(i.want === 'v' ? 'v0' : 'q1', i), 'truth', 0.7, 0.36, 14)],
  hints: (i) => {
    const q = hvQ(i), tip = hvTip(i), P: V2 = [2.0, 0], qp = c2(add2(q, P)), d = sub2(tip, q);
    // a pure shift p: the point q moves, the arrow v comes along unchanged
    const shift: El2[] = [fr({ t: 0, x: HV_B[0] + P[0], y: HV_B[1] + P[1] }, 'hint', undefined, 0.6, true), arr(q, qp, 'hint', 'shift p', 1.5),
      mark(qp), arr(qp, c2(add2(qp, d)), 'hint', 'v not shifted', 2.5)];
    const q1 = add3(i.q, i.v);
    return [
      [box([-5.8, i.want === 'v' ? 0.8 : 1.6], 3.8, 0.65)],
      [note([5.4, 0.7], 'g·(x, w) = (Rx + wp, w)', 14)],
      shift,
      i.want === 'v'
        ? [mark(q, 'q₂'), mark(tip, 'q₁'), note([2.4, -1.15], 'v = q₁ − q₂', 14),
          ...tmat([2.6, -1.9], [...q1, 1].map((x) => [x]), 'hint', 0.6, 0.2, 11), txt([3.25, -1.9], '−', 15, 'hint'),
          ...tmat([3.9, -1.9], [...i.q, 1].map((x) => [x]), 'hint', 0.6, 0.2, 11), txt([4.55, -1.9], '=', 15, 'hint'),
          ...tmat([5.2, -1.9], [...i.v, 0].map((x) => [x]), 'hint', 0.6, 0.2, 11)]
        : [note([5.4, -0.8], 'q = 0 + q', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.want === 'v' && i.ord[p] === 'v1', hint: () => [note([-1.0, 2.35], 'a 1 would add p', 15)] },
    { test: (p, i) => i.want === 'q' && i.ord[p] === 'q0', hint: () => [note([-1.0, 2.35], 'a 0 drops the shift p', 15)] },
    { test: (p, i) => (i.want === 'v' ? i.ord[p]![0] === 'q' : i.ord[p]![0] === 'v'), hint: () => [note([-1.0, 2.35], 'check the top entries', 15)] },
  ],
}));

// ═════════════ lie.screw-subgroup ═════════════
const HP: Record<number, string> = { 0: '0', 1: '1/π', 2: '2/π' };
interface SQ { q: V3; s: number; hk: number }
const sqXi = ({ q, s, hk }: SQ) => screwTwist([0, 0, s], q, hk / PI);
const sqG = (i: SQ, th: number) => expTwist(sqXi(i), th);
/** For ω = −z the frame sinks as it turns, so the whole start is lifted 1.2 above the floor. */
const sqG0 = (i: SQ): Mat => (i.s < 0 ? homog(identity(3), [0, 0, 1.2]) : I4);
/** The pose at angle θ: e^(ξ̂θ) applied to the start pose. */
const sqAt = (i: SQ, th: number): Mat => mul(sqG(i, th), sqG0(i));
const V_SQ = (i: SQ) => cam(6.5, [i.q[0] * 0.5, i.q[1] * 0.5, 0.6 + (i.s < 0 ? 0.6 : 0)]);
/** A dashed drop line from a frame's origin to the floor, so height reads in perspective. */
const drop = (g: Mat, role: Role = 'fixed'): El3[] => { const o = v3(transOf(g)); return Math.abs(o[2]) < 0.05 ? [] : [{ k: 'segment3', a: o, b: [o[0], o[1], 0], role, width: 1.5, dash: true }, { k: 'point3', at: [o[0], o[1], 0], role, size: 0.05 }]; };
P.push(defineProbe<SQ, Mat>({
  id: 'lie.screw-subgroup/quarter-turn', concept: 'lie.screw-subgroup', pattern: 'place-frame', prompt: 'Place the frame at θ = π/2.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ q: [r.pick([-1, 0, 1]), r.pick([-1, 0, 1]), 0] as V3, s: r.pick([1, 1, -1]), hk: r.pick([0, 1, 2]) }), (i) => norm(i.q) > 0.5),
  scene: (i) => {
    const V = V_SQ(i), g0 = sqG0(i), wb = i.s > 0 ? up(i.q, 1.4) : up(i.q, 2.6);
    return scene3([
      floor(5), F3(g0, 'given', 'θ = 0', 0.8), ...drop(g0),
      { k: 'axis3', point: i.q, dir: [0, 0, 1], length: 4, role: 'accent', solid: true },
      A3(wb, up(wb, 0.6 * i.s), 'accent', 'ω'), ...curl3(i.s > 0 ? i.q : up(i.q, 2.4), [0, 0, i.s], 1, 'accent', 0.3, 1.1),
      hudT(V, -0.6, 0.9, `h = ${HP[i.hk]}`, 'accent', 19), hudT(V, -0.6, 0.77, 'e^(ξ̂θ): turn + climb hθ', 'given', 15),
    ], V);
  },
  widget: (i) => ({ k: 'frame3', start: homog(identity(3), v3(add3(transOf(sqG0(i)), [-1.5, -1.5, 0]))) }),
  truth: (i) => sqAt(i, PI / 2),
  reveal: (i) => [F3(sqAt(i, PI / 2), 'truth', 'θ = π/2', 0.9), ...drop(sqAt(i, PI / 2), 'truth'), { k: 'path3', pts: xs(0, PI / 2, 16).map((t) => v3(transOf(sqAt(i, t)))), role: 'truth', width: 2.5 }],
  hints: (i) => {
    const V = V_SQ(i), z0 = transOf(sqG0(i))[2]!;
    return [
      [ring3(up(i.q, z0), 0.25), note3(up(i.q, z0 - 0.4), 'axis through q')],
      [hudT(V, 0.5, 0.9, 'spin about ξ’s axis', 'hint', 15)],
      [{ k: 'path3', pts: xs(0, 2 * PI, 40).map((t) => v3(up(transOf(expTwist(screwTwist([0, 0, 1], i.q, 0), t)), z0))), role: 'hint', width: 2 }],
      [F3(sqAt(i, PI / 4), 'hint', 'θ = π/4', 0.7), { k: 'path3', pts: xs(0, PI / 4, 10).map((t) => v3(transOf(sqAt(i, t)))), role: 'hint', width: 3 }],
    ];
  },
  misconceptions: [
    { test: (p, i) => d3(transOf(p), transOf(sqG0(i))) < 0.3 && !sameG(p, sqAt(i, PI / 2)), hint: (i) => [hudT(V_SQ(i), 0.5, 0.77, 'the axis passes through q', 'hint', 15)] },
    { test: (p, i) => i.hk > 0 && sameG(p, mul(expTwist(screwTwist([0, 0, i.s], i.q, 0), PI / 2), sqG0(i))), hint: (i) => [hudT(V_SQ(i), 0.5, 0.77, 'also climb h·θ along ω', 'hint', 15)] },
    { test: (p, i) => sameG(p, sqAt(i, -PI / 2)), hint: (i) => [hudT(V_SQ(i), 0.5, 0.77, 'right-hand turn about ω', 'hint', 15)] },
  ],
}));

interface SA { q: V3; hk: number; a: number; b: number }
const saXi = ({ q, hk }: SA) => screwTwist([0, 0, 1], q, hk / PI);
P.push(defineProbe<SA, Mat>({
  id: 'lie.screw-subgroup/add-angles', concept: 'lie.screw-subgroup', pattern: 'place-frame', prompt: 'Place the product e^(ξ̂θ₁)e^(ξ̂θ₂).', difficulty: 3,
  generate: (r) => {
    const [a, b] = r.shuffle([45, 60, 90]).slice(0, 2) as [number, number];
    return { q: [r.pick([-1, 1]), r.pick([-1, 0, 1]), 0] as V3, hk: r.pick([0, 1, 2]), a, b };
  },
  scene: (i) => {
    const V = cam(6.5, [i.q[0] * 0.5, i.q[1] * 0.5, 0.6]), xi = saXi(i);
    return scene3([
      floor(5), F3(I4, 'fixed', 'e', 0.6),
      { k: 'axis3', point: i.q, dir: [0, 0, 1], length: 4, role: 'accent', solid: true }, ...curl3(i.q, [0, 0, 1], 1, 'accent', 0.3, 1.3),
      F3(expTwist(xi, i.a * DEG), 'given', `θ₁ = ${i.a}°`, 0.7), F3(expTwist(xi, i.b * DEG), 'given', `θ₂ = ${i.b}°`, 0.7),
      ...drop(expTwist(xi, i.a * DEG)), ...drop(expTwist(xi, i.b * DEG)),
      hudT(V, -0.6, 0.9, `h = ${HP[i.hk]}`, 'accent', 19), hudT(V, -0.6, 0.77, 'same ξ for both', 'given', 15),
    ], V);
  },
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: (i) => expTwist(saXi(i), (i.a + i.b) * DEG),
  reveal: (i) => [F3(expTwist(saXi(i), (i.a + i.b) * DEG), 'truth', 'θ₁ + θ₂', 0.8), ...drop(expTwist(saXi(i), (i.a + i.b) * DEG), 'truth')],
  hints: (i) => {
    const V = cam(6.5, [i.q[0] * 0.5, i.q[1] * 0.5, 0.6]), xi = saXi(i);
    return [
      [ring3(i.q, 0.25)],
      [hudT(V, 0.5, 0.9, 'same ξ: angles add', 'hint', 15)],
      [{ k: 'path3', pts: xs(0, PI, 30).map((t) => v3(transOf(expTwist(xi, t)))), role: 'hint', width: 2.5 }],
      [ring3(v3(transOf(expTwist(xi, i.a * DEG))), 0.2), hudT(V, 0.5, 0.77, `then ${i.b}° more`, 'hint', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const g1 = expTwist(saXi(i), i.a * DEG), g2 = expTwist(saXi(i), i.b * DEG); return d3(transOf(p), add3(transOf(g1), transOf(g2))) < 0.3; }, hint: (i) => [hudT(cam(6.5, [i.q[0] * 0.5, i.q[1] * 0.5, 0.6]), 0.5, 0.64, 'positions do not add', 'hint', 15)] },
  ],
}));

// ═════════════ lie.se3-exp-onto ═════════════
interface FP { c: V2; th: number; a: Pose2 }
const fpB = ({ c, th, a }: FP): Pose2 => ({ t: wrap(a.t + th * DEG), x: cl(c[0] + rot2v(sub2(org(a), c), th * DEG)[0]), y: cl(c[1] + rot2v(sub2(org(a), c), th * DEG)[1]) });
const bis = (a: V2, b: V2, L = 5): El2 => { const m = mul2(add2(a, b), 0.5), d = unit2(perp(sub2(b, a))); return seg(c2(add2(m, mul2(d, -L))), c2(add2(m, mul2(d, L))), 'hint', 2, true); };
P.push(defineProbe<FP, V2>({
  id: 'lie.se3-exp-onto/find-pole', concept: 'lie.se3-exp-onto', pattern: 'place-point', prompt: 'Where does the screw axis pierce the page?', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const c: V2 = [r.int(-2, 2), r.int(-2, 1)], off: V2 = [r.pick([-3, -2, 2, 3]), r.pick([-2, -1, 1, 2])];
    return { c, th: r.pick([90, -90, 180, 90, -90]), a: pose(r.pick([0, 90, 180, -90]), c[0] + off[0], c[1] + off[1]) };
  }, (i) => { const b = fpB(i); return inBox(org(i.a), VSin, 1) && inBox(org(b), VSin, 1) && dist2(org(i.a), org(b)) > 2; }),
  scene: (i) => scene2(VS, grid(2), fr(i.a, 'given', 'g₀', 1), fr(fpB(i), 'given', 'g₁', 1),
    txt([-7.2, 3.7], 'g₁ = e^(ξ̂θ) g₀', 20), txt([-7.2, 2.9], 'axis ⟂ page', 15, 'fixed')),
  widget: () => ({ k: 'point', start: [-7.5, -3.5], snap: 0.5 }),
  truth: ({ c }) => c,
  live: (i, p) => [circ(p, dist2(p, org(i.a)), 'pred', 1, true)],
  reveal: (i) => [truthPoint(i.c, 'axis'), arcR(i.c, dist2(i.c, org(i.a)), Math.min(Math.atan2(i.a.y - i.c[1], i.a.x - i.c[0]), Math.atan2(i.a.y - i.c[1], i.a.x - i.c[0]) + i.th * DEG), Math.max(Math.atan2(i.a.y - i.c[1], i.a.x - i.c[0]), Math.atan2(i.a.y - i.c[1], i.a.x - i.c[0]) + i.th * DEG), 'truth')],
  hints: (i) => {
    const b = fpB(i), ta = add2(org(i.a), u2(i.a.t)), tb = add2(org(b), u2(b.t));
    return [
      [ring(org(i.a), 0.5), ring(org(b), 0.5)],
      [bis(org(i.a), org(b)), note([7.2, 2.9], 'equal distance', 15)],
      [note([7.2, 2.2], `turn by ${deg(i.th)}`, 15)],
      [bis(ta, tb), mark(c2(ta)), mark(c2(tb))],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.th !== 180 && dist2(p, mul2(add2(org(i.a), org(fpB(i))), 0.5)) < 0.3, hint: () => [note([7.2, 3.7], 'midpoint only for 180°', 15)] },
  ],
}));

// Which twist exponentiates to the shown displacement? (exp is onto: there is always one.)
type WK = 'slide' | 'turn' | 'screw';
const WT_OPTS = ['slide: ω = 0', 'turn: h = 0', 'screw: h ≠ 0', 'none works'];
const WT_ANS: Record<WK, string> = { slide: WT_OPTS[0]!, turn: WT_OPTS[1]!, screw: WT_OPTS[2]! };
interface WT { kind: WK; p: V3; q: V3; ord: string[] }
// A screw climbs h·θ = (2/π)·(π/2) = 1 in the quarter turn, so the climb is plain to see.
const wtG = ({ kind, p, q }: WT): Mat => kind === 'slide' ? homog(identity(3), p) : expTwist(screwTwist([0, 0, 1], q, kind === 'screw' ? 2 / PI : 0), PI / 2);
const V_WT = cam(6.5, [0.3, 0.3, 0.5]);
P.push(defineProbe<WT, number>({
  id: 'lie.se3-exp-onto/which-twist', concept: 'lie.se3-exp-onto', pattern: 'pick-picture', prompt: 'Which twist ξ has e^(ξ̂) = g?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(['slide', 'turn', 'screw'] as WK[]), p: [r.pick([1, 2, -1]), r.pick([1, -1, 2]), r.pick([0, 0.5])] as V3, q: [r.pick([1, -1]), r.pick([1, 0, -1]), 0] as V3, ord: r.shuffle([...WT_OPTS]) }),
  scene: (i) => scene3([
    floor(5), F3(I4, 'given', 'e', 0.9), F3(wtG(i), 'given', 'g', 0.9), ...drop(wtG(i)),
    hudT(V_WT, -0.6, 0.9, 'g = e^(ξ̂) ?', 'given', 19),
  ], V_WT),
  widget: (i) => ({ k: 'choice', options: i.ord.map((s) => textCard(s, 20)) }),
  truth: (i) => i.ord.indexOf(WT_ANS[i.kind]),
  reveal: (i) => [hudT(V_WT, -0.6, 0.77, WT_ANS[i.kind], 'truth', 17), i.kind === 'slide' ? A3([0, 0, 0], i.p, 'truth', 'v') : { k: 'axis3', point: i.q, dir: [0, 0, 1], length: 4, role: 'truth', solid: true }],
  hints: (i) => [
    [ring3([0, 0, 0], 0.25), ring3(v3(transOf(wtG(i))), 0.25)],
    [hudT(V_WT, 0.5, 0.9, 'axes turned?', 'hint', 15)],
    [...drop(wtG(i), 'hint'), (() => { const o = v3(transOf(wtG(i))); return note3([o[0] + 0.3, o[1], Math.max(o[2] / 2, 0.15)], Math.abs(o[2]) < 0.05 ? 'no climb' : 'climb'); })()],
    [i.kind === 'slide' ? A3([0, 0, 0.02], v3(up(i.p, 0.02)), 'hint', 'straight', 3) : { k: 'axis3', point: i.q, dir: [0, 0, 1], length: 4, role: 'hint', solid: true }],
  ],
  misconceptions: [
    { test: (p, i) => i.ord[p] === 'none works', hint: () => [hudT(V_WT, 0.5, 0.64, 'every motion is a screw', 'hint', 15)] },
    { test: (p, i) => i.kind === 'slide' && i.ord[p] !== WT_ANS.slide, hint: () => [hudT(V_WT, 0.5, 0.64, 'no turn: ω = 0', 'hint', 15)] },
  ],
}));

// ═════════════ lie.exp-not-coordinates ═════════════
P.push(defineProbe<{ th: number }, number>({
  id: 'lie.exp-not-coordinates/other-way', concept: 'lie.exp-not-coordinates', pattern: 'set-angle', prompt: 'Set the turn about −z giving this frame.', difficulty: 2,
  generate: (r) => ({ th: r.pick([30, 45, 60, 90, 120, 135, 150]) }),
  scene: ({ th }) => scene2([-8, -2.8, 8, 2.8],
    fr(E2, 'fixed', undefined, 1.8), fr({ t: th * DEG, x: 0, y: 0 }, 'given', undefined, 1.8),
    arcR([0, 0], 1.2, 0, th * DEG, 'accent'), txt(c2(mul2(u2(th * DEG / 2), 1.6)), `${th}°`, 17, 'accent'),
    pt([0, 0], 'fixed', 'z ⊙', 5),
    txt([-5.6, 2.1], `${th}° about z`, 20, 'accent'), txt([-5.6, 1.4], '= ? about −z', 20)),
  widget: () => ({ k: 'value', min: 0, max: 360, step: 5, start: 0, display: 'slider' }),
  truth: ({ th }) => 360 - th,
  // No live frame: a frame that follows the slider would let the answer be found by search.
  reveal: ({ th }) => [arcR([0, 0], 0.8, -(360 - th) * DEG, 0, 'truth'), { k: 'frame', pose: { t: -(360 - th) * DEG, x: 0, y: 0 }, role: 'truth', len: 1.9, dash: true },
    truthText([5.6, 2.1], `${360 - th}° about −z`, 20)],
  hints: ({ th }) => [
    [ring(c2(mul2(u2(th * DEG), 1.8)), 0.4)],
    // a short clockwise arrow: the sense of a turn about −z, not its size
    [arcR([0, 0], 0.55, -0.9, 0, 'hint'), arr(c2(mul2(u2(-0.75), 0.55)), c2(mul2(u2(-1.0), 0.55)), 'hint', undefined, 2.5), note([5.6, 2.1], '−z: clockwise', 16)],
    [note([5.6, 1.4], th < 180 ? 'more than 180°' : 'less than 180°', 15)],
    [{ k: 'circle', c: [0, 0], r: 0.8, role: 'hint', width: 1.5, dash: true }, note([5.6, 0.7], 'full turn = 360°', 15)],
  ],
  misconceptions: [
    { test: (p, { th }) => p === th, hint: () => [note([5.6, -1.4], 'about −z it is clockwise', 15)] },
    { test: (p, { th }) => p === 180 - th, hint: () => [note([5.6, -1.4], 'a full turn is 360°', 15)] },
  ],
}));

type NK = 'I' | 'z90' | 'z180' | 'x120';
const NK_R: Record<NK, Mat> = { I: identity(3), z90: rotZ(PI / 2), z180: rotZ(PI), x120: expSO3([1, 1, 1], 2 * PI / 3) };
const NK_LBL: Record<NK, string> = { I: 'g = I', z90: 'g: 90° about z', z180: 'g: 180° about z', x120: 'g: 120° about (1,1,1)' };
const HM_OPTS = ['1', '2', '∞', '0'];
const V_HM = cam(5, [-0.5, -0.4, 0.4]);
P.push(defineProbe<{ k: NK; ord: string[] }, number>({
  id: 'lie.exp-not-coordinates/how-many', concept: 'lie.exp-not-coordinates', pattern: 'pick-picture', prompt: 'How many (ω, θ) give this frame?', difficulty: 3,
  generate: (r) => ({ k: r.pick(['I', 'I', 'z90', 'z180', 'x120'] as NK[]), ord: r.shuffle([...HM_OPTS]) }),
  scene: ({ k }) => scene3([
    floor(4), F3(homog(identity(3), [-1.7, -1.35, 0]), 'fixed', 'S', 0.7), F3(homog(NK_R[k], [0, 0, 0]), 'given', 'g', 1.2),
    hudT(V_HM, -0.6, 0.9, NK_LBL[k], 'given', 18), hudT(V_HM, -0.6, 0.77, '‖ω‖ = 1, θ in (0, 2π]', 'fixed', 15),
  ], V_HM),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((s) => textCard(s, 30)) }),
  truth: ({ k, ord }) => ord.indexOf(k === 'I' ? '∞' : '2'),
  reveal: ({ k }) => [hudT(V_HM, -0.6, 0.64, k === 'I' ? 'any ω with θ = 2π' : '(ω, θ) and (−ω, 2π − θ)', 'truth', 16)],
  hints: ({ k }) => {
    if (k === 'I') return [
      [ring3([0, 0, 0], 0.3)],
      [hudT(V_HM, 0.5, 0.9, 'try ω and −ω', 'hint', 15)],
      [hudT(V_HM, 0.5, 0.77, 'θ = 2π: which ω?', 'hint', 15)],
      [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0.7, 0.7, 0], [-0.6, 0.3, 0.75]].map((w) => A3([0, 0, 0], v3(sc3(w, 1.4)), 'hint', undefined, 2)),
    ];
    const w: V3 = k === 'x120' ? v3(sc3([1, 1, 1], 1 / Math.sqrt(3))) : [0, 0, 1], th = k === 'z90' ? PI / 2 : k === 'z180' ? PI : 2 * PI / 3;
    const p1 = turnPath(w, [1.2, 0, 0], th), p2 = turnPath(v3(sc3(w, -1)), [1.2, 0, 0], 2 * PI - th);
    return [
      [ring3([0, 0, 0], 0.3)],
      [hudT(V_HM, 0.5, 0.9, 'try ω and −ω', 'hint', 15)],
      [A3([0, 0, 0], v3(sc3(w, 1.5)), 'hint', 'ω', 3), A3([0, 0, 0], v3(sc3(w, -1.5)), 'hint', '−ω', 3)],
      [{ k: 'path3', pts: p1, role: 'hint', width: 3 }, note3(v3(sc3(p1[12]!, 1.2)), 'θ'),
        { k: 'path3', pts: p2, role: 'hint', width: 2, dash: true }, note3(v3(sc3(p2[12]!, 1.25)), '2π − θ')],
    ];
  },
  misconceptions: [
    { test: (p, { k, ord }) => k !== 'I' && ord[p] === '1', hint: () => [hudT(V_HM, 0.5, 0.64, '−ω with 2π − θ works', 'hint', 15)] },
    { test: (p, { k, ord }) => k === 'I' && ord[p] !== '∞', hint: () => [hudT(V_HM, 0.5, 0.64, 'θ = 2π: any axis', 'hint', 15)] },
  ],
}));

// ═════════════ lie.velocity-in-algebra ═════════════
interface CB { g: Pose2; v: V2 }
const cbP = (i: CB) => c2(rot2v(i.v, i.g.t));
P.push(defineProbe<CB, V2>({
  id: 'lie.velocity-in-algebra/carry-back', concept: 'lie.velocity-in-algebra', pattern: 'place-vector', prompt: 'Carry ġ back to e: draw g⁻¹ġ.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ g: pose(r.pick([90, -90, 180]), r.pick([-4, -3, 3, 4]), r.pick([-2, 2, 1, -1])), v: r.pick([[1.5, 0], [0, 1.5], [1, 1], [1.5, -1], [-1, 1.5], [2, 0.5]] as V2[]) }),
    (i) => { const pd = cbP(i), p = org(i.g); return inBox(add2(p, pd), VSin, 0.6) && inBox(sub2(p, mul2(pd, 1.6)), VSin, 0.3) && dist2(p, [0, 0]) >= 3; }),
  scene: (i) => {
    const p = org(i.g), pd = cbP(i);
    return scene2(VS, grid(2), fr(E2, 'fixed', 'e', 0.9),
      seg(c2(sub2(p, mul2(pd, 1.6))), p, 'fixed', 1.5, true),
      fr({ ...i.g, x: cl(p[0] - pd[0] * 1.5), y: cl(p[1] - pd[1] * 1.5) }, 'fixed', undefined, 0.6, true),
      fr(i.g, 'given', 'g', 0.9), arr(p, c2(add2(p, pd)), 'accent', 'ġ', 3),
      txt([-7.2, 3.7], 'g⁻¹ġ at e = ?', 20), txt([-7.2, 2.9], 'a pure slide', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'vector', from: [0, 0], start: cbP(i), snap: 0.5 }),
  truth: (i) => i.v,
  reveal: (i) => [truthArrow([0, 0], i.v, 'g⁻¹ġ')],
  hints: (i) => {
    const pd = cbP(i);
    return [
      [ring(c2(add2(org(i.g), mul2(pd, 0.5))), 0.7)],
      [note([7.2, 2.9], `turn back by ${deg(-Math.round(i.g.t / DEG))}`, 15)],
      [circ([0, 0], len2(i.v), 'hint', 2, true)],
      [arr([0, 0], c2(rot2v(pd, -i.g.t / 2)), 'hint', 'half way')],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, cbP(i)) < 0.3, hint: () => [note([7.2, 3.7], 'carry it back by g⁻¹', 15)] },
    { test: (p, i) => Math.abs(Math.round(i.g.t / DEG)) !== 180 && dist2(p, rot2v(cbP(i), i.g.t)) < 0.3, hint: () => [note([7.2, 3.7], 'undo g’s turn', 15)] },
  ],
}));

interface SM { t0: number; v: V2; cards: { t: number; kind: 'ok' | 'world' | 'side' | 'back' }[] }
const smArrow = (c: SM['cards'][number], { t0, v }: SM): V2 => c2(mul2(c.kind === 'ok' ? rot2v(v, c.t * DEG) : c.kind === 'world' ? rot2v(v, t0 * DEG) : c.kind === 'side' ? rot2v(perp(v), c.t * DEG) : rot2v(mul2(v, -1), c.t * DEG), 1));
P.push(defineProbe<SM, number[]>({
  id: 'lie.velocity-in-algebra/same-motion', concept: 'lie.velocity-in-algebra', pattern: 'pick-picture', prompt: 'Pick every motion equal to g’s after carrying back.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const t0 = r.pick([0, 90, -90, 45, 135]), v = r.pick([[1.3, 0], [0, 1.3], [0.9, 0.9]] as V2[]);
    const kinds = r.shuffle(['ok', 'ok', 'world', 'side', 'back', 'ok', 'world'] as const).slice(0, 4);
    return { t0, v, cards: kinds.map((kind) => ({ kind, t: r.pick([0, 45, 90, 135, 180, -90, -45].filter((t) => kind !== 'world' || t !== t0)) })) };
  }, ({ cards }) => { const k = cards.filter((c) => c.kind === 'ok').length; return k >= 1 && k <= 3; }),
  scene: (i) => scene2(WV, grid(1), fr({ t: i.t0 * DEG, x: -1, y: -0.6 }, 'given', 'g', 1.1), arr([-1, -0.6], c2(add2([-1, -0.6], rot2v(i.v, i.t0 * DEG))), 'accent', 'ġ', 3),
    txt([-5.8, 2.2], 'same g⁻¹ġ ?', 20), txt([-5.8, 1.5], 'compare at e', 15, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.cards.map((c) => card([-3.6, -1.9, 3.6, 1.9], fr({ t: c.t * DEG, x: 0, y: 0 }, 'given', undefined, 1), arr([0, 0], smArrow(c, i), 'accent', undefined, 3))) }),
  truth: (i) => i.cards.map((c, j) => (c.kind === 'ok' ? j : -1)).filter((j) => j >= 0),
  reveal: (i) => [truthText([5.8, -2.2], i.cards.map((c, j) => `${String.fromCharCode(65 + j)}${c.kind === 'ok' ? '✓' : '✗'}`).join('  '), 18), truthArrow([4, -0.6], c2(add2([4, -0.6], i.v)), 'g⁻¹ġ')],
  hints: (i) => {
    const o: V2 = [-1, -0.6], ex = u2(i.t0 * DEG), ey = perp(ex), w = rot2v(i.v, i.t0 * DEG);
    return [
      [ring(c2(add2(o, mul2(w, 0.5))), 0.7)],
      [note([5.8, 2.2], 'in own axes', 15)],
      [seg(o, c2(add2(o, mul2(ex, i.v[0]))), 'hint', 3), seg(c2(add2(o, mul2(ex, i.v[0]))), c2(add2(o, w)), 'hint', 3), note([5.8, 1.5], `(${n(i.v[0])}, ${n(i.v[1])}) in g`, 15)],
      [fr({ t: 0, x: 4, y: -0.6 }, 'hint', 'e', 0.8), arr([4, -0.6], c2(add2([4, -0.6], i.v)), 'hint', 'g⁻¹ġ', 3)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.some((j) => i.cards[j]!.kind === 'world'), hint: () => [note([5.8, -1.4], 'same arrow, different axes', 15)] },
  ],
}));

// ═════════════ lie.matrix-tangent-map ═════════════
type M2 = number[][];
const mm2 = (A: M2, B: M2): M2 => [[A[0]![0]! * B[0]![0]! + A[0]![1]! * B[1]![0]!, A[0]![0]! * B[0]![1]! + A[0]![1]! * B[1]![1]!], [A[1]![0]! * B[0]![0]! + A[1]![1]! * B[1]![0]!, A[1]![0]! * B[0]![1]! + A[1]![1]! * B[1]![1]!]];
interface MT { h: M2; X: M2; i: number; j: number; right: boolean }
/** The tangent map of left translation sends X to h·X; of right translation, to X·h. */
const mtM = ({ h, X, right }: MT) => (right ? mm2(X, h) : mm2(h, X));
const mtT = (q: MT) => mtM(q)[q.i]![q.j]!;
const mtW = (q: MT) => (q.right ? mm2(q.h, q.X) : mm2(q.X, q.h))[q.i]![q.j]!;
const MCW = 0.85, MCH = 0.62, MT_H: V2 = [-5.4, 0], MT_X: V2 = [-1.4, 0], MT_R: V2 = [2.6, 0];
P.push(defineProbe<MT, number>({
  id: 'lie.matrix-tangent-map/entry', concept: 'lie.matrix-tangent-map', pattern: 'set-value', prompt: 'Set the boxed entry of T_gL_h X.', difficulty: 2,
  promptFor: () => 'Set the boxed entry of the tangent map.',
  generate: (r) => tryGen(r, () => {
    const e = () => r.pick([-2, -1, 0, 1, 1, 2]);
    return { h: [[e(), e()], [e(), e()]], X: [[e(), e()], [e(), e()]], i: r.int(0, 1), j: r.int(0, 1), right: r.uniform(0, 1) < 0.5 };
  }, (q) => { const t = mtT(q); return t !== 0 && t !== mtW(q) && t !== q.X[q.i]![q.j]! && Math.abs(t) <= 8 && q.h[0]![0]! * q.h[1]![1]! - q.h[0]![1]! * q.h[1]![0]! !== 0; }),
  scene: (q) => {
    const R = mtM(q).map((r, a) => r.map((_, b) => (a === q.i && b === q.j ? '?' : '·')));
    return scene2([-8, -2.6, 8, 2.6],
      txt([0, 2.1], q.right ? 'R_h(g) = g·h' : 'L_h(g) = h·g', 22),
      txt([MT_H[0] - 1.6, 0], 'h =', 18), ...tmat(MT_H, q.h, 'given', MCW, MCH),
      txt([MT_X[0] - 1.5, 0], 'X =', 18, 'accent'), ...tmat(MT_X, q.X, 'accent', MCW, MCH), txt([MT_X[0], -1.15], 'ġ(0) = X', 14, 'fixed'),
      txt([MT_R[0], 1.15], q.right ? 'T_{g}R_{h} X' : 'T_{g}L_{h} X', 17), ...tmat(MT_R, R, 'given', MCW, MCH),
      box(tmPos(MT_R, 2, 2, q.i, q.j, MCW, MCH), 0.6, 0.55));
  },
  widget: () => ({ k: 'value', min: -9, max: 9, step: 1, start: 0, display: 'slider' }),
  truth: mtT,
  reveal: (q) => [truthText([5.4, 0], `= ${n(mtT(q))}`, 22), truthText([5.4, -1.1], q.right ? 'X·h' : 'h·X', 18)],
  hints: (q) => {
    // Row i of the left factor times column j of the right factor.
    const [L, LP, Rr, RP] = q.right ? [q.X, MT_X, q.h, MT_H] as const : [q.h, MT_H, q.X, MT_X] as const;
    const ln = q.right ? 'X' : 'h', rn = q.right ? 'h' : 'X';
    return [
      [box([0, 2.1], 4.4, 0.7)],
      [note([5.6, 1.6], q.right ? 'd/dt (g(t)·h)' : 'd/dt (h·g(t))', 15)],
      [box(tmPos(LP, 2, 2, q.i, 0.5, MCW, MCH), 2 * MCW + 0.3, 0.55), box(tmPos(RP, 2, 2, 0.5, q.j, MCW, MCH), 0.6, 2 * MCH + 0.3), note([5.6, 0.9], 'row · column', 14)],
      [note([5.6, -1.9], `${ln}_{${q.i + 1}1}${rn}_{1${q.j + 1}} = ${n(L[q.i]![0]!)}·${n(Rr[0]![q.j]!)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, q) => p === mtW(q), hint: () => [note([-5.6, -1.9], 'h stays on its side', 15)] },
    { test: (p, q) => p === q.X[q.i]![q.j]!, hint: () => [note([-5.6, -1.9], 'multiply X by h', 15)] },
  ],
}));

const TM_OPTS = ['X·h', 'h·X', 'h⁻¹·X·h', 'X'];
const tmF = (s: number): V2 => [-4 + 2.4 * s, -0.6 + 1.2 * Math.sin(2.2 * s)];
const tmG = (s: number): V2 => [2 + 2.4 * s, -0.4 + 0.9 * Math.sin(2.2 * s + 0.6) + 0.4 * s];
P.push(defineProbe<{ right: boolean; ord: string[] }, number>({
  id: 'lie.matrix-tangent-map/right', concept: 'lie.matrix-tangent-map', pattern: 'pick-picture', prompt: 'Pick the tangent map of this translation.', difficulty: 2,
  promptFor: ({ right }) => (right ? 'Pick the tangent map of right translation.' : 'Pick the tangent map of left translation.'),
  generate: (r) => ({ right: r.uniform(0, 1) < 0.6, ord: r.shuffle([...TM_OPTS]) }),
  scene: ({ right }) => {
    const f = tmF, g = tmG;
    return scene2([-8, -2.6, 8, 2.6],
      txt([0, 2.1], right ? 'R_h(g) = g·h' : 'L_h(g) = h·g', 22),
      poly(xs(0, 1, 24).map((s) => c2(f(s))), 'given', 2.5), pt(c2(f(0.4)), 'given', 'g', 6), arr(c2(f(0.4)), c2(add2(f(0.4), mul2(unit2(sub2(f(0.45), f(0.4))), 1.1))), 'accent', 'X', 3),
      arr([-0.6, 1.0], [1.4, 1.0], 'fixed', right ? 'R_h' : 'L_h', 2),
      poly(xs(0, 1, 24).map((s) => c2(g(s))), 'given', 2.5), pt(c2(g(0.4)), 'given', right ? 'gh' : 'hg', 6), { ...arr(c2(g(0.4)), c2(add2(g(0.4), mul2(unit2(sub2(g(0.45), g(0.4))), 1.1))), 'ghost', '?', 3), dash: true } as El2,
      txt([-5.8, -2.0], 'g(t): g(0) = g, ġ(0) = X', 14, 'fixed'));
  },
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((s) => textCard(s, 26)) }),
  truth: ({ right, ord }) => ord.indexOf(right ? 'X·h' : 'h·X'),
  reveal: ({ right }) => [arr(c2(tmG(0.4)), c2(add2(tmG(0.4), mul2(unit2(sub2(tmG(0.45), tmG(0.4))), 1.1))), 'truth', right ? 'X·h' : 'h·X', 3)],
  hints: ({ right }) => [
    [box([0, 2.1], 4.4, 0.7)],
    [note([5.8, 1.6], right ? 'differentiate g(t)·h' : 'differentiate h·g(t)', 15)],
    [note([5.8, 0.9], 'h is constant', 15)],
    [note([5.8, 0.2], '(AB)′ = A′B + AB′', 15)],
  ],
  misconceptions: [
    { test: (p, { right, ord }) => ord[p] === (right ? 'h·X' : 'X·h'), hint: () => [note([-5.8, 1.6], 'h stays on its side', 15)] },
    { test: (p, { ord }) => ord[p] === 'X', hint: () => [note([-5.8, 1.6], 'the map moves X too', 15)] },
  ],
}));

// ═════════════ lie.body-velocity-left ═════════════
interface SP2 { c: V2; w: number; g: Pose2 }
const INSET: V2 = [6.5, -1]; // on the 0.5 grid, so every (integer) truth tip is reachable by the snapped widget
const spPd = ({ c, w, g }: SP2) => c2(mul2(perp(sub2(org(g), c)), w));
const spVb = (i: SP2) => c2(rot2v(spPd(i), -i.g.t));
P.push(defineProbe<SP2, V2>({
  id: 'lie.body-velocity-left/spin-about-point', concept: 'lie.body-velocity-left', pattern: 'place-vector', prompt: 'Draw the slide of V^b in body axes.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const c: V2 = [r.int(-4, -1), r.int(-2, 1)], off: V2 = r.pick([[2, 0], [0, 2], [-2, 0], [1, 1], [2, 1], [1, -1], [0, -2]] as V2[]);
    return { c, w: r.pick([1, -1]), g: pose(r.pick([90, -90, 180]), c[0] + off[0], c[1] + off[1]) };
  }, (i) => { const p = org(i.g), pd = spPd(i); return inBox(p, [-8.5, -4, 3.2, 4], 1) && inBox(add2(p, pd), [-8.5, -4, 3.6, 4], 0.4) && dist2(spVb(i), spPd(i)) > 0.8; }),
  scene: (i) => {
    const p = org(i.g);
    return scene2(VS, grid(0),
      { k: 'body', pose: i.g, shape: [[-0.6, -0.5], [1.4, -0.5], [1.4, 0.7], [-0.6, 0.7]], role: 'fixed', opacity: 0.35 },
      seg(i.c, p, 'fixed', 1.5, true), pt(i.c, 'accent', 'c', 6), ...spin(i.c, i.w, 'accent', 0.5, `ω = ${i.w}`),
      fr(i.g, 'given', 'g', 1),
      poly(rectP(INSET[0] - 2.4, INSET[1] - 2.6, INSET[0] + 2.4, INSET[1] + 2.6), 'fixed', 1.5, true, true),
      fr({ t: 0, x: INSET[0], y: INSET[1] }, 'given', undefined, 1), txt([INSET[0], INSET[1] + 3.0], 'body axes', 16),
      ...[-2, -1, 1, 2].flatMap((k) => [seg([INSET[0] + k, INSET[1] - 0.12], [INSET[0] + k, INSET[1] + 0.12], 'given', 1.5), seg([INSET[0] - 0.12, INSET[1] + k], [INSET[0] + 0.12, INSET[1] + k], 'given', 1.5)]),
      txt([INSET[0] + 1, INSET[1] - 0.4], '1', 12, 'fixed'), txt([INSET[0] + 0.3, INSET[1] + 1], '1', 12, 'fixed'),
      txt([INSET[0] + 1.35, INSET[1] - 0.3], 'x_b', 14, 'fixed'), txt([INSET[0] - 0.35, INSET[1] + 1.3], 'y_b', 14, 'fixed'),
      txt([-7.2, 3.7], 'V̂^b = g⁻¹ġ', 20), txt([-7.2, 2.9], 'spins about c', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'vector', from: INSET, start: c2(add2(INSET, spPd(i))), snap: 0.5 }),
  truth: (i) => c2(add2(INSET, spVb(i))),
  reveal: (i) => [truthArrow(INSET, c2(add2(INSET, spVb(i))), 'v^b'), arr(org(i.g), c2(add2(org(i.g), spPd(i))), 'truth', 'ṗ', 2)],
  hints: (i) => {
    const p = org(i.g);
    return [
      [ring(i.c, 0.45), ring(p, 0.45)],
      [arr(p, c2(add2(p, u2(i.g.t))), 'hint', 'x_b', 3), arr(INSET, [INSET[0] + 1, INSET[1]], 'hint', 'x_b', 3)],
      [circ(INSET, len2(spPd(i)), 'hint', 2, true)],
      [arr(p, c2(add2(p, spPd(i))), 'hint', 'ṗ', 3)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, add2(INSET, spPd(i))) < 0.3, hint: () => [note([-7.2, -3.7], 'read ṗ in g’s axes', 15)] },
    { test: (p, i) => Math.abs(cr2(unit2(sub2(p, INSET)), unit2(rot2v(sub2(org(i.g), i.c), -i.g.t)))) < 0.2 && len2(sub2(p, INSET)) > 0.3, hint: () => [note([-7.2, -3.7], 'velocity ⟂ radius', 15)] },
  ],
}));

// A pure slide ġ (no turn) carried back to e: on the left (g⁻¹ġ) it is read in g's own axes, on the right (ġg⁻¹) it stays as e sees it.
type BO = 'body' | 'world' | 'fwd' | 'neg';
interface BV { g: Pose2; v: V2; ask: 'b' | 's'; ord: BO[] }
const bvArrow = (o: BO, { g, v }: BV): V2 => c2(o === 'body' ? rot2v(v, -g.t) : o === 'world' ? v : o === 'fwd' ? rot2v(v, g.t) : mul2(v, -1));
const bvAns = (i: BV): BO => (i.ask === 'b' ? 'body' : 'world');
const bvProd = (i: BV) => (i.ask === 'b' ? 'g⁻¹ġ' : 'ġg⁻¹');
P.push(defineProbe<BV, number>({
  id: 'lie.body-velocity-left/which-side', concept: 'lie.body-velocity-left', pattern: 'pick-picture', prompt: 'Which slide does this product give at e?', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ g: pose(r.pick([90, -90, 60, -60, 120, -120, 45, -45]), r.pick([-3, -2, 2, 3]), r.pick([-1, 1])), v: r.pick([[1.5, 0], [0, 1.5], [1, 1], [-1, 1.2], [1.4, -0.6]] as V2[]),
    ask: r.pick(['b', 's'] as const), ord: r.shuffle(['body', 'world', 'fwd', 'neg'] as BO[]) }),
    (i) => (['body', 'world', 'fwd', 'neg'] as BO[]).every((a, x, all) => all.every((b, y) => y <= x || dist2(bvArrow(a, i), bvArrow(b, i)) > 0.8))
      && [0, 1, 2, 3].every((k) => Math.abs(angleDiffS(Math.atan2(i.v[1], i.v[0]), i.g.t + k * PI / 2)) > 20 * DEG)),
  scene: (i) => scene2(WV, grid(1), fr(E2, 'fixed', 'e', 0.8), fr(i.g, 'given', 'g', 1.1),
    arr(org(i.g), c2(add2(org(i.g), i.v)), 'accent', 'ġ', 3),
    txt([-5.8, 2.2], `${bvProd(i)} = ?`, 22), txt([-5.8, 1.5], 'ġ: slide, no turn', 15, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.ord.map((o) => card([-3.6, -1.9, 3.6, 1.9], grid(0), fr(E2, 'fixed', 'e', 0.6), arr([0, 0], bvArrow(o, i), 'given', undefined, 3))) }),
  truth: (i) => i.ord.indexOf(bvAns(i)),
  reveal: (i) => [truthArrow([0, 0], bvArrow(bvAns(i), i), bvProd(i)), truthText([-5.8, 0.6], i.ask === 'b' ? 'in g’s axes' : 'in e’s axes', 17)],
  hints: (i) => {
    const pg = org(i.g), a0 = i.g.t, a1 = Math.atan2(i.v[1], i.v[0]), rel = angleDiffS(a1, a0);
    return [
      [box([-5.8, 2.2], 3.2, 0.75)],
      [note([5.8, 2.2], i.ask === 'b' ? 'g⁻¹ left: g’s axes' : 'g⁻¹ right: e’s axes', 15)],
      i.ask === 'b'
        ? [arr(pg, c2(add2(pg, mul2(u2(a0), 1.6))), 'hint', 'x_g', 2), arcR(pg, 0.8, Math.min(a0, a0 + rel), Math.max(a0, a0 + rel), 'hint'), note([5.8, 1.5], `${Math.round(Math.abs(rel) / DEG)}° from x_g`, 15)]
        : [arr(pg, c2(add2(pg, [1.6, 0])), 'hint', 'x_e', 2), note([5.8, 1.5], 'nothing turns it', 15)],
      i.ask === 'b'
        ? [arcR([0, 0], 0.8, Math.min(0, rel), Math.max(0, rel), 'hint'), seg([0, 0], c2(mul2(u2(rel), 1.6)), 'hint', 2, true), note([5.8, 0.8], 'same angle from x_e', 14)]
        : [arr([0, 0], c2(mul2(i.v, 0.5)), 'hint', 'slid to e', 2)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ask === 'b' && i.ord[p] === 'world', hint: () => [note([5.8, -1.4], 'left: read it in g', 15)] },
    { test: (p, i) => i.ask === 's' && i.ord[p] === 'body', hint: () => [note([5.8, -1.4], 'that is g⁻¹ġ', 15)] },
    { test: (p, i) => i.ord[p] === 'fwd', hint: () => [note([5.8, -1.4], 'turned the wrong way', 15)] },
  ],
}));

// ═════════════ lie.spatial-velocity-right ═════════════
interface OP { c: V2; w: number; g: Pose2 }
const opVs = ({ c, w }: OP) => c2(mul2(perp(mul2(c, -1)), w));
const opPd = ({ c, w, g }: OP) => c2(mul2(perp(sub2(org(g), c)), w));
P.push(defineProbe<OP, V2>({
  id: 'lie.spatial-velocity-right/origin-point', concept: 'lie.spatial-velocity-right', pattern: 'place-vector', prompt: 'Draw v^s: the body point now at 0.', difficulty: 3,
  generate: (r) => tryGen(r, () => {
    const c: V2 = r.pick([[2, 0], [0, 2], [-2, 1], [1, -2], [2, 1], [-1, -2], [1, 2]] as V2[]);
    return { c, w: r.pick([1, -1]), g: pose(r.pick([0, 90, -90, 45]), c[0] + r.pick([-2, 2, 1]), c[1] + r.pick([-1, 1, 2])) };
  }, (i) => { const p = org(i.g); return inBox(p, VSin, 1) && len2(p) > 1.5 && dist2(p, i.c) > 1 && inBox(add2(p, opPd(i)), VSin, 0.4); }),
  scene: (i) => {
    const p = org(i.g), pts = [[0, 0] as V2, i.c, p], x0 = Math.min(...pts.map((q) => q[0])) - 1, x1 = Math.max(...pts.map((q) => q[0])) + 1, y0 = Math.min(...pts.map((q) => q[1])) - 1, y1 = Math.max(...pts.map((q) => q[1])) + 1;
    return scene2(VS, grid(2),
      poly(rectP(x0, y0, x1, y1), 'fixed', 1.5, false, true, true),
      pt(i.c, 'accent', 'c', 6), ...spin(i.c, i.w, 'accent', 0.5, `ω = ${i.w}`),
      fr(i.g, 'given', 'g', 0.9), arr(p, c2(add2(p, opPd(i))), 'fixed', 'ṗ', 2),
      pt([0, 0], 'given', '0', 6),
      txt([-7.2, 3.7], 'V̂^s = ġg⁻¹', 20), txt([-7.2, 2.9], 'plate spins about c', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'vector', from: [0, 0], start: opPd(i), snap: 0.5 }),
  truth: opVs,
  reveal: (i) => [truthArrow([0, 0], opVs(i), 'v^s')],
  hints: (i) => [
    [ring([0, 0], 0.45), note([0, -0.8], 'body point at 0', 14)],
    [circ(i.c, len2(i.c), 'hint', 2, true)],
    [seg(i.c, [0, 0], 'hint', 2.5), note(c2(mul2(i.c, 0.5)), 'radius', 13)],
    [seg(c2(mul2(perp(unit2(i.c)), -1.6)), c2(mul2(perp(unit2(i.c)), 1.6)), 'hint', 2, true)],
  ],
  misconceptions: [
    { test: (p, i) => dist2(p, opPd(i)) < 0.3, hint: () => [note([7.2, 3.7], 'use the point at 0', 15)] },
    { test: (p, i) => dist2(p, mul2(opVs(i), -1)) < 0.3, hint: () => [note([7.2, 3.7], 'check the spin direction', 15)] },
  ],
}));

interface OZ { ri: number; w: number; p: V3 }
const OZ_R: { ax: Ax; d: number }[] = [{ ax: 'x', d: 90 }, { ax: 'x', d: -90 }, { ax: 'y', d: 90 }, { ax: 'y', d: -90 }, { ax: 'x', d: 45 }, { ax: 'y', d: -45 }];
const ozR = ({ ri }: OZ) => axisRot(OZ_R[ri]!.ax, OZ_R[ri]!.d * DEG);
const ozT = (i: OZ): V3 => v3(sc3(mulV(ozR(i), [0, 0, 1]), i.w));
const V_OZ = cam(6.5, [0.6, 0.6, 0.6]);
P.push(defineProbe<OZ, V3>({
  id: 'lie.spatial-velocity-right/own-z', concept: 'lie.spatial-velocity-right', pattern: 'place-point', prompt: 'Place the tip of ω^s from S’s origin.', difficulty: 3,
  generate: (r) => ({ ri: r.int(0, OZ_R.length - 1), w: r.pick([1, 1.5]), p: [r.pick([1.5, 2]), r.pick([1, 1.5]), r.pick([0.6, 1])] as V3 }),
  scene: (i) => {
    const g = homog(ozR(i), i.p), z = v3(mulV(ozR(i), [0, 0, 1]));
    return scene3([
      floor(5), F3(I4, 'fixed', 'S', 1), F3(g, 'given', 'B', 0.8), { k: 'box3', g, half: [0.35, 0.25, 0.15], role: 'given', opacity: 0.2 },
      ...curl3(i.p, z, 1, 'accent', 0.3, 0.9),
      hudT(V_OZ, -0.6, 0.9, `B spins about z_b`, 'accent', 18), hudT(V_OZ, -0.6, 0.77, `rate ω = ${i.w}`, 'accent', 16),
    ], V_OZ);
  },
  widget: (i) => ({ k: 'point3', start: [0, 0, i.w] }),
  truth: ozT,
  tolerance: 0.25,
  live: (_i, q) => [A3([0, 0, 0], v3(q), 'pred')],
  reveal: (i) => [A3([0, 0, 0], ozT(i), 'truth', 'ω^s', 3)],
  hints: (i) => {
    const z = v3(mulV(ozR(i), [0, 0, 1]));
    return [
      [ring3(v3(add3(i.p, sc3(z, 0.8))), 0.18)],
      [hudT(V_OZ, 0.5, 0.9, 'ω^s: same axis, S coordinates', 'hint', 15)],
      [{ k: 'sphere3', c: [0, 0, 0], r: i.w, role: 'hint', opacity: 0.12 }],
      [A3(i.p, v3(add3(i.p, sc3(z, i.w))), 'hint', 'ω here', 3)],
    ];
  },
  misconceptions: [
    { test: (q, i) => d3(q, [0, 0, i.w]) < 0.3, hint: () => [hudT(V_OZ, 0.5, 0.77, 'the spin axis is z_b', 'hint', 15)] },
    { test: (q, i) => d3(q, add3(i.p, ozT(i))) < 0.3, hint: () => [hudT(V_OZ, 0.5, 0.77, 'draw it from S’s origin', 'hint', 15)] },
  ],
}));

// ═════════════ lie.velocity-as-point-map ═════════════
interface PM { v: V2; w: number; q: V2 }
const pmT = ({ v, w, q }: PM) => c2(add2(q, add2(v, mul2(perp(q), w))));
P.push(defineProbe<PM, V2>({
  id: 'lie.velocity-as-point-map/spatial', concept: 'lie.velocity-as-point-map', pattern: 'place-vector', prompt: 'Draw the velocity of the body point at q.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ v: r.pick([[1, 0], [0, 1], [-1, 0], [1, 1], [0, -1]] as V2[]), w: r.pick([1, -1, 0.5, -0.5]), q: [r.pick([-3, -2, 2, 3]), r.pick([-2, -1, 1, 2])] as V2 }),
    (i) => inBox(pmT(i), VSin, 0.5) && inBox(i.q, VSin, 1) && dist2(pmT(i), add2(i.q, i.v)) > 0.9),
  scene: (i) => scene2(VS, grid(2), fr(E2, 'fixed', 'S', 0.7),
    arr([0, 0], i.v, 'accent', 'v', 3), ...spin([0, 0], i.w, 'accent', 0.6, `ω = ${n(i.w)}`),
    pt(i.q, 'given', 'q', 7),
    txt([-7.2, 3.7], 'V^s = (v, ω)', 20, 'accent'), txt([-7.2, 2.9], 'v_q = V̂^s q', 17)),
  widget: (i) => ({ k: 'vector', from: i.q, start: c2(add2(i.q, i.v)), snap: 0.5 }),
  truth: pmT,
  reveal: (i) => [truthArrow(i.q, pmT(i), 'v + ω × q')],
  hints: (i) => {
    const vq = c2(add2(i.q, i.v));
    return [
      [ring(i.q, 0.45)],
      [arr(i.q, vq, 'hint', 'v part', 2.5)],
      [seg(c2(add2(i.q, mul2(unit2(perp(i.q)), -1.8))), c2(add2(i.q, mul2(unit2(perp(i.q)), 1.8))), 'hint', 1.5, true), note(c2(add2(i.q, mul2(unit2(i.q), 0.8))), '⟂ to q', 13)],
      [arr(vq, c2(add2(vq, mul2(perp(i.q), i.w))), 'hint', 'ω × q', 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, add2(i.q, i.v)) < 0.3, hint: () => [note([7.2, 3.7], 'add the spin part ω × q', 15)] },
    { test: (p, i) => dist2(p, add2(i.q, sub2(i.v, mul2(perp(i.q), i.w)))) < 0.3, hint: () => [note([7.2, 3.7], 'spin the other way', 15)] },
  ],
}));

interface PB3 { wa: Ax; ws: number; va: Ax; vs: number; q: V3 }
const pb3W = (i: PB3) => sc3(AXV[i.wa], i.ws), pb3V = (i: PB3) => sc3(AXV[i.va], i.vs);
const pb3Vel = (i: PB3): V3 => v3(add3(pb3V(i), cross(pb3W(i), i.q)));
const V_PB = cam(6, [0.3, 0.2, 0.4]);
P.push(defineProbe<PB3, V3>({
  id: 'lie.velocity-as-point-map/body-3d', concept: 'lie.velocity-as-point-map', pattern: 'place-point', prompt: 'Place the tip of the body point’s velocity.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ wa: r.pick(['z', 'z', 'x'] as Ax[]), ws: r.pick([1, -1]), va: r.pick(['x', 'y', 'z'] as Ax[]), vs: r.pick([0.5, 1, -0.5]), q: [r.pick([1, -1]), r.pick([0.5, -0.5]), r.pick([0.5, 0])] as V3 }),
    (i) => norm(cross(pb3W(i), i.q)) > 0.4 && norm(pb3Vel(i)) > 0.4 && norm(pb3Vel(i)) < 2.2),
  scene: (i) => scene3([
    floor(5), { k: 'box3', g: I4, half: [1, 0.5, 0.5], role: 'given', opacity: 0.15 }, F3(I4, 'given', 'B', 0.7),
    A3([0, 0, 0], v3(sc3(pb3W(i), 1.3)), 'accent', 'ω', 3), A3([0, 0, 0], v3(sc3(pb3V(i), 1)), 'accent', 'v', 3),
    { k: 'point3', at: i.q, role: 'given', size: 0.08, label: 'q_b' },
    hudT(V_PB, -0.6, 0.9, 'V^b = (v, ω)', 'accent', 19), hudT(V_PB, -0.6, 0.77, 'body axes', 'fixed', 15),
  ], V_PB),
  widget: (i) => ({ k: 'point3', start: v3(add3(i.q, pb3V(i))) }),
  truth: (i) => v3(add3(i.q, pb3Vel(i))),
  tolerance: 0.25,
  live: (i, p) => [A3(i.q, v3(p), 'pred')],
  reveal: (i) => [A3(i.q, v3(add3(i.q, pb3Vel(i))), 'truth', 'v_q', 3)],
  hints: (i) => {
    const a = v3(add3(i.q, pb3V(i)));
    return [
      [ring3(i.q, 0.2)],
      [A3(i.q, a, 'hint', 'v part', 3)],
      [hudT(V_PB, 0.5, 0.9, 'add ω × q_b', 'hint', 15)],
      [A3(a, v3(add3(a, cross(pb3W(i), i.q))), 'hint', 'ω × q', 3)],
    ];
  },
  misconceptions: [
    { test: (p, i) => d3(p, add3(i.q, pb3V(i))) < 0.25, hint: () => [hudT(V_PB, 0.5, 0.77, 'add the spin part ω × q', 'hint', 15)] },
    { test: (p, i) => d3(p, sub3(add3(i.q, pb3V(i)), cross(pb3W(i), i.q))) < 0.25, hint: () => [hudT(V_PB, 0.5, 0.77, 'ω × q, not q × ω', 'hint', 15)] },
  ],
}));

// ═════════════ lie.wrench-as-covector ═════════════
interface PW { v: V2; w: number; f: V2; t: number }
const pwP = ({ v, w, f, t }: PW) => v[0] * f[0] + v[1] * f[1] + w * t;
const VWIDE: Box4 = [-8, -2.8, 8, 2.8];
P.push(defineProbe<PW, number>({
  id: 'lie.wrench-as-covector/power', concept: 'lie.wrench-as-covector', pattern: 'set-value', prompt: 'Set the power F^b · V^b.', difficulty: 2,
  generate: (r) => tryGen(r, () => {
    const e = () => r.pick([-2, -1, 1, 2, 0]);
    return { v: [e(), e()] as V2, w: r.pick([-2, -1, 1, 2]), f: [e(), e()] as V2, t: r.pick([-2, -1, 1, 2]) };
  }, (i) => { const P0 = pwP(i), vf = i.v[0] * i.f[0] + i.v[1] * i.f[1]; return P0 !== 0 && Math.abs(P0) <= 9 && vf !== 0 && len2(i.v) > 0 && len2(i.f) > 0; }),
  scene: (i) => scene2(VWIDE,
    poly(rectP(-1.6, -1.2, 1.6, 1.2), 'fixed', 1.5, false, true, true), fr(E2, 'fixed', 'B', 0.7),
    arr([0, 0], c2(mul2(i.v, 0.7)), 'given', 'v', 3), ...spin([0, 0], i.w, 'given', 0.45),
    arr([0, 0], c2(mul2(i.f, 0.7)), 'accent', 'f', 3), ...spin([0, 0], i.t, 'accent', 0.85),
    txt([-5.4, 1.4], `V^b = (${n(i.v[0])}, ${n(i.v[1])}, ${n(i.w)})`, 19), txt([-5.4, 0.7], '(v_x, v_y, ω)', 14, 'fixed'),
    txt([5.4, 1.4], `F^b = (${n(i.f[0])}, ${n(i.f[1])}, ${n(i.t)})`, 19, 'accent'), txt([5.4, 0.7], '(f_x, f_y, τ)', 14, 'fixed')),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: pwP,
  reveal: (i) => [truthText([0, -2.1], `F·V = ${n(pwP(i))}`, 20)],
  hints: (i) => [
    [box([-5.4, 1.4], 4.4, 0.7), box([5.4, 1.4], 4.4, 0.7)],
    [note([-5.4, -0.4], 'slot by slot', 15)],
    [note([5.4, -0.4], 'v·f + ω τ', 16)],
    [note([0, -2.1], `v·f = ${n(i.v[0] * i.f[0] + i.v[1] * i.f[1])}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => p === i.v[0] * i.f[0] + i.v[1] * i.f[1], hint: () => [note([5.4, -1.4], 'add the ω τ part', 15)] },
    { test: (p, i) => p === -pwP(i), hint: () => [note([5.4, -1.4], 'check each sign', 15)] },
  ],
}));

const PR_OPTS = ['F^s', 'F^b', 'either one', 'neither'];
P.push(defineProbe<{ s: boolean; g: Pose2; ord: string[] }, number>({
  id: 'lie.wrench-as-covector/pairing', concept: 'lie.wrench-as-covector', pattern: 'pick-picture', prompt: 'Which wrench pairs with this twist?', difficulty: 2,
  promptFor: ({ s }) => `Pair V^${s ? 's' : 'b'} with which wrench?`,
  generate: (r) => ({ s: r.uniform(0, 1) < 0.5, g: pose(r.pick([30, 60, -45, 120]), r.pick([2, 2.5, -2]), r.pick([0.5, -0.5])), ord: r.shuffle([...PR_OPTS]) }),
  scene: ({ s, g }) => scene2(WV, grid(1), fr(E2, 'fixed', 'S', 0.9), fr(g, 'given', 'B', 0.9),
    { k: 'body', pose: g, shape: [[-0.6, -0.5], [1.2, -0.5], [1.2, 0.6], [-0.6, 0.6]], role: 'fixed', opacity: 0.35 },
    txt([-5.8, 2.2], `twist: V^${s ? 's' : 'b'}`, 20, 'accent'), txt([-5.8, 1.5], s ? 'in S’s frame' : 'in B’s frame', 15, 'fixed'),
    txt([5.8, 2.2], 'power = ⟨F, V⟩', 18)),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((x) => textCard(x, 24)) }),
  truth: ({ s, ord }) => ord.indexOf(s ? 'F^s' : 'F^b'),
  reveal: ({ s }) => [truthText([5.8, 1.4], `F^${s ? 's' : 'b'} · V^${s ? 's' : 'b'}`, 20)],
  hints: ({ s, g }) => [
    [box([-5.8, 2.2], 3.8, 0.75)],
    [note([5.8, 0.6], 'one shared frame', 15)],
    [ring(s ? [0, 0] : org(g), 0.6)],
    [note([5.8, -0.9], 'F^b·V^b = F^s·V^s', 15)],
  ],
  misconceptions: [
    { test: (p, { s, ord }) => ord[p] === (s ? 'F^b' : 'F^s'), hint: () => [note([5.8, -1.8], 'the frames must match', 15)] },
    { test: (p, { ord }) => ord[p] === 'either one', hint: () => [note([5.8, -1.8], 'mixed frames: no meaning', 15)] },
  ],
}));

// ═════════════ lie.new-fixed-frame ═════════════
interface NF { b: Pose2; cb: V2 }
P.push(defineProbe<NF, V2>({
  id: 'lie.new-fixed-frame/axis-in-a', concept: 'lie.new-fixed-frame', pattern: 'place-point', prompt: 'Place the spin axis of V^s_ac.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ b: pose(r.pick([90, -90, 180]), r.int(-3, 3), r.int(-2, 2)), cb: [r.pick([1, 2, -1]), r.pick([1, -1, 2, 0])] as V2 }),
    (i) => { const t = act(i.b, i.cb); return len2(org(i.b)) >= 2 && len2(i.cb) >= 1 && inBox(t, VSin, 0.8) && dist2(t, i.cb) > 1 && dist2(t, add2(org(i.b), i.cb)) > 1 && dist2(t, org(i.b)) > 0.8; }),
  scene: (i) => scene2(VS, grid(2), fr(E2, 'fixed', 'A', 1), fr(i.b, 'given', 'B', 1),
    txt([-7.2, 3.7], 'V^s_bc: a pure spin', 18, 'accent'), txt([-7.2, 2.9], `axis at ${tup3(i.cb)} in B`, 16, 'accent'),
    txt([-7.2, 2.1], 'V^s_ac = Ad_(g_ab) V^s_bc', 15)),
  widget: () => ({ k: 'point', start: [-7.5, -3.5], snap: 0.5 }),
  truth: (i) => act(i.b, i.cb),
  live: (_i, p) => spin(p, 1, 'pred', 0.4),
  reveal: (i) => [truthPoint(act(i.b, i.cb), 'axis'), ...spin(act(i.b, i.cb), 1, 'truth', 0.45)],
  hints: (i) => {
    const ex = u2(i.b.t), o = org(i.b), leg = c2(add2(o, mul2(ex, i.cb[0])));
    return [
      [ring(o, 0.5)],
      [arr(o, c2(add2(o, mul2(ex, 1.3))), 'hint', 'x_B', 3)],
      [circ(o, len2(i.cb), 'hint', 2, true)],
      [seg(o, leg, 'hint', 3), note(c2(add2(leg, [0, -0.6])), `${n(i.cb[0])} along x_B`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, i.cb) < 0.3, hint: () => [note([7.2, 3.7], 'the axis is given in B', 15)] },
    { test: (p, i) => dist2(p, add2(org(i.b), i.cb)) < 0.3, hint: () => [note([7.2, 3.7], 'use B’s turned axes', 15)] },
  ],
}));

const WS_OPTS = ['V^s', 'V^b', 'both', 'neither'];
const WS_C: Pose2[] = [pose(30, 0.2, -0.4), pose(-20, -0.5, 0.2), pose(60, 0.6, -0.6), pose(0, -0.3, -0.5), pose(120, 0.9, -0.2)];
const WS_A: Pose2[] = [pose(0, -3, -1.8), pose(0, -3.4, 1.0), pose(90, -3.2, -1.2)];
const WS_B: Pose2[] = [pose(90, 3, -1.8), pose(-90, 3.4, 1.0), pose(180, 3.0, -1.2), pose(45, 3.2, 1.4)];
const WS_D: Pose2[] = [pose(0, 1.5, 0.8), pose(90, 1.6, -0.6), pose(-45, 1.6, 1.0), pose(180, 1.8, 0.6)];
type WSA = 'stays' | 'changes';
interface WS { ci: number; ai: number; ni: number; ask: WSA; ord: string[] }
const wsGen = (r: Rng): WS => ({ ci: r.int(0, WS_C.length - 1), ai: r.int(0, WS_A.length - 1), ni: r.int(0, 3), ask: r.pick(['stays', 'changes'] as WSA[]), ord: r.shuffle([...WS_OPTS]) });
/** The new frame: B (a new fixed frame) or D (a new body frame, riding on the body). */
const wsNew = (i: WS, fixedChange: boolean): Pose2 => (fixedChange ? WS_B[i.ni]! : cmp(WS_C[i.ci]!, WS_D[i.ni]!));
function stayScene(fixedChange: boolean, i: WS): Scene2 {
  const c = WS_C[i.ci]!, A = WS_A[i.ai]!, nw = wsNew(i, fixedChange);
  return scene2(WV, grid(1),
    { k: 'body', pose: c, shape: [[-0.9, -0.9], [2.0, -0.9], [2.0, 1.3], [-0.9, 1.3]], role: 'fixed', opacity: 0.35 },
    fr(c, fixedChange ? 'given' : 'fixed', 'C', 0.8), ...(fixedChange ? [] : [fr(nw, 'accent', 'D', 0.8)]),
    arr(c2(add2(org(c), [-0.6, 1.8])), c2(add2(org(c), [0.4, 2.3])), 'fixed', 'moves', 2),
    fr(A, fixedChange ? 'fixed' : 'given', 'A', 0.8), ...(fixedChange ? [fr(nw, 'accent', 'B', 0.8)] : []),
    txt([-5.8, 2.2], fixedChange ? 'new fixed frame' : 'new body frame', 20), txt([-5.8, 1.5], fixedChange ? 'A → B' : 'C → D', 17, 'accent'));
}
/** V^s is read from the fixed frame, V^b from the body frame: the one whose frame did not change stays. */
const wsTruth = (fixedChange: boolean, ask: WSA) => (fixedChange === (ask === 'stays') ? 'V^b' : 'V^s');
P.push(defineProbe<WS, number>({
  id: 'lie.new-fixed-frame/what-stays', concept: 'lie.new-fixed-frame', pattern: 'pick-picture', prompt: 'Which velocity stays the same?', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'stays' ? 'Which velocity stays the same?' : 'Which velocity changes?'),
  generate: wsGen,
  scene: (i) => stayScene(true, i),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((x) => textCard(x, 24)) }),
  truth: ({ ask, ord }) => ord.indexOf(wsTruth(true, ask)),
  reveal: ({ ask }) => [truthText([5.8, 2.2], ask === 'stays' ? 'V^b unchanged' : 'V^s changes', 20)],
  hints: (i) => [
    [ring(org(wsNew(i, true)), 0.6), ring(org(WS_A[i.ai]!), 0.6)],
    [note([5.8, 2.2], 'whose viewpoint?', 15)],
    [note([5.8, 1.5], 'V^b: seen from C', 15), ring(org(WS_C[i.ci]!), 0.5)],
    [note([5.8, 0.8], 'V^s_ac = Ad V^s_bc', 15)],
  ],
  misconceptions: [
    { test: (p, { ask, ord }) => ask === 'stays' && (ord[p] === 'V^s' || ord[p] === 'both'), hint: () => [note([5.8, -1.4], 'V^s uses the fixed frame', 15)] },
    { test: (p, { ask, ord }) => ask === 'changes' && (ord[p] === 'V^b' || ord[p] === 'both'), hint: () => [note([5.8, -1.4], 'C did not change', 15)] },
    { test: (p, { ord }) => ord[p] === 'neither', hint: () => [note([5.8, -1.4], 'the fixed frame moved', 15)] },
  ],
}));

// ═════════════ lie.new-body-frame ═════════════
interface NB { c: Pose2; w: number; d: V2; tD: number }
const nbD = (i: NB) => act(i.c, i.d);
/** D's pose: C shifted by d, then turned by tD (both in C's axes). */
const nbPose = (i: NB): Pose2 => cmp(i.c, pose(i.tD, i.d[0], i.d[1]));
/** The world velocity of D's origin, ω × (D − C). */
const nbV = (i: NB) => c2(mul2(perp(sub2(nbD(i), org(i.c))), i.w));
/** The slide of the new V^b, read in D's own axes: the world velocity turned back by D's angle. */
const nbVb = (i: NB) => c2(rot2v(nbV(i), -nbPose(i).t));
const NBI: V2 = [6.5, -1];
P.push(defineProbe<NB, V2>({
  id: 'lie.new-body-frame/shifted-frame', concept: 'lie.new-body-frame', pattern: 'place-vector', prompt: 'Draw the slide of the new V^b at D.', difficulty: 3,
  promptFor: () => 'Draw the new V^b slide in D’s axes.',
  generate: (r) => tryGen(r, () => ({ c: pose(r.pick([0, 90, -90, 180]), r.int(-6, 0), r.int(-2, 1)), w: r.pick([1, -1, 2]), d: r.pick([[1, 0], [1.5, 0], [-1, 0], [0, 1], [0, -1.5]] as V2[]), tD: r.pick([0, 90, -90]) }),
    (i) => { const SB: Box4 = [-8.5, -4.2, 3.4, 4.2]; return inBox(org(i.c), SB, 1.4) && inBox(nbD(i), SB, 1.2) && inBox(add2(nbD(i), nbV(i)), SB, 0.4) && len2(nbV(i)) <= 2.01; }),
  scene: (i) => {
    const D = nbPose(i);
    return scene2(VS, grid(0),
      { k: 'body', pose: i.c, shape: [[-1, -0.9], [2, -0.9], [2, 0.9], [-1, 0.9]].map((p) => [p[0]! * (i.d[0] < 0 ? -1 : 1), p[1]! * (i.d[1] < 0 ? -1 : 1) + (i.d[1] ? Math.sign(i.d[1]) * 0.6 : 0)] as V2), role: 'fixed', opacity: 0.35 },
      fr(i.c, 'given', 'C', 0.9), ...spin(org(i.c), i.w, 'accent', 0.55),
      txt(c2(add2(org(i.c), mul2(rot2v(unit2(sub2(org(i.c), nbD(i))), 0.7), 1.25))), `ω = ${n(i.w)}`, 15, 'accent'),
      fr(D, 'given', 'D', 0.8, true),
      poly(rectP(NBI[0] - 2.4, NBI[1] - 2.6, NBI[0] + 2.4, NBI[1] + 2.6), 'fixed', 1.5, true, true),
      fr({ t: 0, x: NBI[0], y: NBI[1] }, 'given', undefined, 1), txt([NBI[0], NBI[1] + 3.0], 'D’s axes', 16),
      ...[-2, -1, 1, 2].flatMap((k) => [seg([NBI[0] + k, NBI[1] - 0.12], [NBI[0] + k, NBI[1] + 0.12], 'given', 1.5), seg([NBI[0] - 0.12, NBI[1] + k], [NBI[0] + 0.12, NBI[1] + k], 'given', 1.5)]),
      txt([NBI[0] + 1.35, NBI[1] - 0.3], 'x_D', 14, 'fixed'), txt([NBI[0] - 0.4, NBI[1] + 1.3], 'y_D', 14, 'fixed'),
      txt([-7.2, 3.7], `V^b_C = (0, 0, ${n(i.w)})`, 18, 'accent'), txt([-7.2, 2.9], `D: shift ${tup3(i.d)}`, 15), txt([-7.2, 2.2], `then turn ${deg(i.tD)}`, 15));
  },
  widget: () => ({ k: 'vector', from: NBI, start: c2(add2(NBI, [0.5, 0.5])), snap: 0.5 }),
  truth: (i) => c2(add2(NBI, nbVb(i))),
  reveal: (i) => [truthArrow(NBI, c2(add2(NBI, nbVb(i))), 'v^b_D'), arr(nbD(i), c2(add2(nbD(i), nbV(i))), 'truth', 'ṗ_D', 2)],
  hints: (i) => {
    const D = nbD(i), t = unit2(perp(sub2(D, org(i.c)))), xD = u2(nbPose(i).t);
    return [
      [ring(D, 0.45), ring(org(i.c), 0.45)],
      [circ(org(i.c), len2(i.d), 'hint', 2, true), note(c2(add2(D, [0, 1.0])), 'D circles C', 14)],
      [seg(c2(add2(D, mul2(t, -1.6))), c2(add2(D, mul2(t, 1.6))), 'hint', 2, true), arr(D, c2(add2(D, mul2(xD, 1.2))), 'hint', 'x_D', 3), arr(NBI, [NBI[0] + 1, NBI[1]], 'hint', 'x_D', 3)],
      [arr(D, c2(add2(D, nbV(i))), 'hint', 'ṗ_D', 3)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(nbPose(i).t, 0) > 1e-6 && dist2(p, add2(NBI, nbV(i))) < 0.3, hint: () => [note([-7.2, -3.7], 'write it in D’s axes', 15)] },
    { test: (p, i) => Math.abs(cr2(unit2(sub2(p, NBI)), unit2(rot2v(sub2(nbD(i), org(i.c)), -nbPose(i).t)))) < 0.2 && dist2(p, NBI) > 0.2, hint: () => [note([-7.2, -3.7], 'velocity ⟂ to CD', 15)] },
    { test: (p, i) => dist2(p, sub2(NBI, nbVb(i))) < 0.3, hint: () => [note([-7.2, -3.7], 'check the spin direction', 15)] },
  ],
}));

P.push(defineProbe<WS, number>({
  id: 'lie.new-body-frame/what-stays', concept: 'lie.new-body-frame', pattern: 'pick-picture', prompt: 'Which velocity stays the same?', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'stays' ? 'Which velocity stays the same?' : 'Which velocity changes?'),
  generate: wsGen,
  scene: (i) => stayScene(false, i),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((x) => textCard(x, 24)) }),
  truth: ({ ask, ord }) => ord.indexOf(wsTruth(false, ask)),
  reveal: ({ ask }) => [truthText([5.8, 2.2], ask === 'stays' ? 'V^s unchanged' : 'V^b changes', 20)],
  hints: (i) => [
    [ring(org(wsNew(i, false)), 0.6), ring(org(WS_C[i.ci]!), 0.6)],
    [note([5.8, 2.2], 'whose viewpoint?', 15)],
    [note([5.8, 1.5], 'V^s: seen from A', 15), ring(org(WS_A[i.ai]!), 0.5)],
    [note([5.8, 0.8], 'V^b_D = Ad V^b_C', 15)],
  ],
  misconceptions: [
    { test: (p, { ask, ord }) => ask === 'stays' && (ord[p] === 'V^b' || ord[p] === 'both'), hint: () => [note([5.8, -1.4], 'V^b uses the body frame', 15)] },
    { test: (p, { ask, ord }) => ask === 'changes' && (ord[p] === 'V^s' || ord[p] === 'both'), hint: () => [note([5.8, -1.4], 'A did not change', 15)] },
    { test: (p, { ord }) => ord[p] === 'neither', hint: () => [note([5.8, -1.4], 'the body frame moved', 15)] },
  ],
}));

// ═════════════ lie.wrench-coadjoint ═════════════
interface WM { f: V2; d: V2 }
const wmT = ({ f, d }: WM) => cr2(mul2(d, -1), f);
P.push(defineProbe<WM, number>({
  id: 'lie.wrench-coadjoint/new-moment', concept: 'lie.wrench-coadjoint', pattern: 'set-value', prompt: 'Set the moment τ about B’s origin.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ f: r.pick([[1, 0], [0, 1], [2, 0], [0, -2], [1, 1], [-1, 2], [2, -1]] as V2[]), d: [r.pick([-3, -2, 2, 3]), r.pick([-2, -1, 1, 2])] as V2 }),
    (i) => wmT(i) !== 0 && Math.abs(wmT(i)) <= 8),
  scene: (i) => scene2(VWIDE, grid(1), fr(E2, 'fixed', 'A', 0.9), fr(pose(0, i.d[0], i.d[1]), 'given', 'B', 0.9),
    arr([0, 0], c2(mul2(i.f, 0.9)), 'accent', 'f', 3.5),
    txt([-5.8, 2.2], `F_a = (${n(i.f[0])}, ${n(i.f[1])}, 0)`, 19, 'accent'), txt([-5.8, 1.5], 'force through A', 15, 'fixed'),
    txt([5.8, 2.2], 'τ_B = ?', 20)),
  widget: () => ({ k: 'value', min: -9, max: 9, step: 1, start: 0, display: 'slider' }),
  truth: wmT,
  reveal: (i) => [truthText([5.8, 1.4], `τ_B = ${n(wmT(i))}`, 20), ...spin(i.d, wmT(i), 'truth', 0.5)],
  hints: (i) => [
    [ring(i.d, 0.5)],
    [arr(i.d, [0, 0], 'hint', 'lever r', 2.5)],
    [note([5.8, 0.6], 'τ = r × f', 16)],
    [note([5.8, -0.9], `r = (${n(-i.d[0])}, ${n(-i.d[1])})`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => p === -wmT(i), hint: () => [note([5.8, -1.8], 'lever from B to the force', 15)] },
    { test: (p) => p === 0, hint: () => [note([5.8, -1.8], 'moments depend on the point', 15)] },
  ],
}));

const WC_OPTS = ['Ad_g', 'Adᵀ_(g⁻¹)', 'Ad_(g⁻¹)', 'Adᵀ_g'];
P.push(defineProbe<{ inv: boolean; ord: string[] }, number>({
  id: 'lie.wrench-coadjoint/which-matrix', concept: 'lie.wrench-coadjoint', pattern: 'pick-picture', prompt: 'Which matrix moves the wrenches?', difficulty: 3,
  generate: (r) => ({ inv: r.uniform(0, 1) < 0.35, ord: r.shuffle([...WC_OPTS]) }),
  scene: ({ inv }) => scene2(VWIDE,
    txt([-4, 1.4], `V′ = ${inv ? 'Ad_(g⁻¹)' : 'Ad_g'} V`, 24, 'accent'), txt([-4, 0.4], 'F′ = ? F', 24),
    txt([3.6, 1.4], 'F′ · V′ = F · V', 22), txt([3.6, 0.6], 'power is frame-free', 15, 'fixed'),
    arr([-1.2, -1.6], [1.2, -1.6], 'fixed', 'frame change', 2)),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((x) => textCard(x, 24)) }),
  truth: ({ inv, ord }) => ord.indexOf(inv ? 'Adᵀ_g' : 'Adᵀ_(g⁻¹)'),
  reveal: ({ inv }) => [truthText([-4, -0.5], `F′ = ${inv ? 'Adᵀ_g' : 'Adᵀ_(g⁻¹)'} F`, 20)],
  hints: ({ inv }) => [
    [box([-4, 1.4], 4.6, 0.8), box([3.6, 1.4], 4.4, 0.8)],
    [note([3.6, -0.4], `F′ᵀ ${inv ? 'Ad_(g⁻¹)' : 'Ad_g'} V = Fᵀ V`, 16)],
    [note([3.6, -1.1], 'for every V', 15)],
    [note([3.6, -1.8], inv ? '(Ad_(g⁻¹))⁻¹ = Ad_g' : '(Ad_g)⁻¹ = Ad_(g⁻¹)', 16)],
  ],
  misconceptions: [
    { test: (p, { inv, ord }) => ord[p] === (inv ? 'Ad_(g⁻¹)' : 'Ad_g'), hint: () => [note([-4, -1.6], 'wrenches pair, not copy', 15)] },
    { test: (p, { inv, ord }) => ord[p] === (inv ? 'Ad_g' : 'Ad_(g⁻¹)'), hint: () => [note([-4, -1.6], 'a transpose is needed', 15)] },
  ],
}));

// ═════════════ lie.ad-not-orthogonal ═════════════
interface AN { s: V2; p: V2 }
const anT = ({ s, p }: AN) => -s[0] * p[1] + s[1] * p[0];
P.push(defineProbe<AN, number>({
  id: 'lie.ad-not-orthogonal/new-dot', concept: 'lie.ad-not-orthogonal', pattern: 'set-value', prompt: 'Set ξ₁′ · ξ₂′ in frame B.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ s: r.pick([[1, 0], [0, 1], [2, 0], [1, 1], [0, -1], [-1, 2]] as V2[]), p: [r.pick([-3, -2, 2, 3]), r.pick([-2, -1, 1, 2])] as V2 }),
    (i) => anT(i) !== 0 && Math.abs(anT(i)) <= 8),
  scene: (i) => scene2(VWIDE, grid(1), fr(E2, 'fixed', 'A', 0.8), fr(pose(0, i.p[0], i.p[1]), 'given', 'B', 0.8),
    arr([0, 0], c2(mul2(unit2(i.s), 1.2)), 'given', 'ξ₁', 3), ...spin([0, 0], 1, 'accent', 0.55, 'ξ₂'),
    txt([-5.8, 2.2], `ξ₁ = (${n(i.s[0])}, ${n(i.s[1])}, 0)`, 18), txt([-5.8, 1.5], 'ξ₂ = (0, 0, 1)', 18, 'accent'), txt([-5.8, 0.8], 'ξ₁·ξ₂ = 0 in A', 15, 'fixed'),
    txt([5.8, 2.2], 'in B: ξ₁′·ξ₂′ = ?', 18)),
  widget: () => ({ k: 'value', min: -9, max: 9, step: 1, start: 0, display: 'slider' }),
  truth: anT,
  reveal: (i) => [truthText([5.8, 1.4], `= ${n(anT(i))}`, 22), arr(i.p, c2(add2(i.p, mul2(perp(i.p), 0.5))), 'truth', 'ξ₂′ slide')],
  hints: (i) => [
    [ring(i.p, 0.5)],
    [note([5.8, 0.6], 'ξ₁ stays a slide', 15)],
    [arr(i.p, c2(add2(i.p, mul2(perp(i.p), 0.5))), 'hint', 'point at B', 2.5), note([5.8, -0.8], 'ξ₂′ gains a slide', 15)],
    [note([5.8, -1.5], `ξ₂′ = (${n(-i.p[1])}, ${n(i.p[0])}, 1)`, 16)],
  ],
  misconceptions: [
    { test: (p) => p === 0, hint: () => [note([5.8, -2.2], 'the R⁶ dot is not frame-free', 15)] },
    { test: (p, i) => p === -anT(i), hint: () => [note([5.8, -2.2], 'ω × p: check the sign', 15)] },
  ],
}));

interface FC { t: number; p: V2 }
const fcCard = ({ t, p }: FC): Scene2 => {
  const turn = len2(p) === 0, B: V2 = [-1.4 + p[0], -0.9 + p[1]];
  return card([-3.6, -1.9, 3.6, 1.9], grid(0),
    turn ? fr({ t: 0, x: -1.4, y: -0.9 }, 'fixed', undefined, 0.8, true) : fr({ t: 0, x: -1.4, y: -0.9 }, 'fixed', 'A', 0.8), turn && txt([-1.4, -1.6], 'A', 15, 'fixed'),
    fr({ t: t * DEG, x: B[0], y: B[1] }, 'given', turn ? undefined : 'B', 0.8), turn && txt(c2(add2(B, mul2(u2(t * DEG), 1.15))), 'B', 15),
    ...(t ? [arcR(B, turn ? 0.7 : 0.45, Math.min(0, t * DEG), Math.max(0, t * DEG), 'accent')] : []),
    turn && txt(c2(add2(B, mul2(u2(t * DEG / 2), 1.1))), deg(t), 14, 'accent'));
};
P.push(defineProbe<{ cards: FC[] }, number[]>({
  id: 'lie.ad-not-orthogonal/which-change', concept: 'lie.ad-not-orthogonal', pattern: 'pick-picture', prompt: 'Pick every frame change that keeps ξ₁·ξ₂.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ cards: Array.from({ length: 4 }, () => { const k = r.pick(['rot', 'shift', 'both'] as const); return { t: k === 'shift' ? 0 : r.pick([45, 90, -90, 180, 135]), p: k === 'rot' ? [0, 0] as V2 : [r.pick([1.5, 2.5, 3]), r.pick([0, 1, 1.5])] as V2 }; }) }),
    ({ cards }) => { const k = cards.filter((c) => len2(c.p) === 0).length; return k >= 1 && k <= 3 && cards.some((c) => c.t === 0); }),
  scene: () => scene2(WV,
    txt([-5.4, 1.6], 'Ad_g =', 20), ...tmat([-2.9, 1.6], [['R', 'p̂R'], ['0', 'R']], 'given', 0.9, 0.6, 18),
    txt([3.8, 1.6], 'ξ₁·ξ₂ = (Ad ξ₁)·(Ad ξ₂) ?', 18), txt([3.8, 0.8], 'needs Ad_gᵀAd_g = I', 15, 'fixed')),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map(fcCard) }),
  truth: ({ cards }) => cards.map((c, j) => (len2(c.p) === 0 ? j : -1)).filter((j) => j >= 0),
  reveal: ({ cards }) => [truthText([0, -2.2], cards.map((c, j) => `${String.fromCharCode(65 + j)}${len2(c.p) === 0 ? '✓' : '✗'}`).join('  '), 18)],
  hints: () => [
    [box(tmPos([-2.9, 1.6], 2, 2, 0, 1, 0.9, 0.6), 0.75, 0.55)],
    [note([-4, -0.4], 'mixes ω into v', 14)],
    [note([3.8, -0.4], 'R alone is orthogonal', 15)],
    [note([3.8, -1.1], 'p̂R = 0 only if p = 0', 15)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((j) => len2(cards[j]!.p) > 0), hint: () => [note([0, -2.2], 'a shift mixes ω into v', 15)] },
    { test: (p, { cards }) => cards.some((c, j) => len2(c.p) === 0 && !p.includes(j)), hint: () => [note([0, -2.2], 'a pure turn keeps dots', 15)] },
  ],
}));

// ═════════════ lie.metric-rn ═════════════
type S2 = number[][];
const KS = 0.85;
const inv22 = (S: S2): S2 => { const d = S[0]![0]! * S[1]![1]! - S[0]![1]! * S[1]![0]!; return [[S[1]![1]! / d, -S[0]![1]! / d], [-S[1]![0]! / d, S[0]![0]! / d]]; };
const rot90S = (S: S2): S2 => [[S[1]![1]!, -S[0]![1]!], [-S[1]![0]!, S[0]![0]!]];
const MR_CASES: S2[] = [[[4, 1], [1, 1]].map((r, i) => r.map((x, j) => (i === j ? x : 0))), [[1, 0], [0, 4]], [[1, 0], [0, 0.25]], [[0.25, 0], [0, 1]], [[2, 1], [1, 2]], [[2, -1], [-1, 2]]];
type MK = 'ok' | 'inv' | 'swap' | 'circ';
const mkS = (k: MK, S: S2): S2 => (k === 'ok' ? S : k === 'inv' ? inv22(S) : k === 'swap' ? rot90S(S) : [[1, 0], [0, 1]]);
const axesTicks = (k = KS): El2[] => [seg([-3.4, 0], [3.4, 0], 'fixed', 1), seg([0, -1.85], [0, 1.85], 'fixed', 1),
  ...[-1, 1].flatMap((s) => [seg([s * k, -0.1], [s * k, 0.1], 'fixed', 2), seg([-0.1, s * k], [0.1, s * k], 'fixed', 2)])];
const curveCard = (S: S2, label?: string): Scene2 => card([-3.6, -1.9, 3.6, 1.9], ...axesTicks(), poly(ellipsePts([0, 0], S, 48, KS), 'given', 2.5, false, true), ...(label ? [txt([-2.3, 1.45], label, 15)] : []));
/** The curve vᵀΨv = 1 for Ψ = diag(a, b) in axes turned by phi, scaled by k, drawn at c (ellipse, two lines, a hyperbola, or nothing).
 *  Points beyond `clip` (half-width, half-height around c) are dropped, so open branches stay in their card. */
function unitSet(c: V2, a: number, b: number, k = 0.7, role: Role = 'hint', phi = 0, H = 0.9, clip: V2 = [3.3, 1.7], dash = false): El2[] {
  const place = (q: V2): V2 => c2(add2(c, rot2v(q, phi))), keep = (q: V2) => Math.abs(q[0] - c[0]) <= clip[0] && Math.abs(q[1] - c[1]) <= clip[1];
  if (a > 0 && b > 0) return [poly(xs(0, 2 * PI, 40).slice(0, 39).map((t) => place([k * Math.cos(t) / Math.sqrt(a), k * Math.sin(t) / Math.sqrt(b)])), role, 2, dash, true)];
  const out: El2[] = [];
  for (const sg of [1, -1]) {
    const pts = a > 0 ? xs(-3 * H, 3 * H, 61).map((w) => place([sg * k * Math.sqrt(Math.max(0, (1 - b * (w / k) ** 2) / a)), w]))
      : b > 0 ? xs(-3 * H, 3 * H, 61).map((u) => place([u, sg * k * Math.sqrt(Math.max(0, (1 - a * (u / k) ** 2) / b))])) : [];
    const kept = pts.filter(keep);
    if (kept.length > 1) out.push(poly(kept, role, 2, dash));
  }
  return out;
}
/** Eigen-split of a symmetric 2×2: angle of the first axis and the two eigenvalues. */
const eigS = (S: S2) => { const p = S[0]![0]!, q = S[0]![1]!, r = S[1]![1]!, m = (p + r) / 2, d = Math.hypot((p - r) / 2, q); return { phi: 0.5 * Math.atan2(2 * q, p - r), l1: m + d, l2: m - d }; };
/** vᵀΨv = +1 (solid) and −1 (dashed) for a symmetric Ψ. */
const levelSets = (c: V2, S: S2, k: number, role: Role = 'given', clip: V2 = [2.4, 1.25]): El2[] => {
  const { phi, l1, l2 } = eigS(S);
  return [...unitSet(c, l1, l2, k, role, phi, 0.9, clip), ...unitSet(c, -l1, -l2, k, role, phi, 0.9, clip, true)];
};
const psiTxt = (S: S2) => S[0]![1] === 0 ? `diag(${n(S[0]![0]!)}, ${n(S[1]![1]!)})` : `[${n(S[0]![0]!)}, ${n(S[0]![1]!)}; ${n(S[1]![0]!)}, ${n(S[1]![1]!)}]`;
P.push(defineProbe<{ ci: number; ord: MK[] }, number>({
  id: 'lie.metric-rn/unit-curve', concept: 'lie.metric-rn', pattern: 'pick-picture', prompt: 'Which curve is vᵀΨv = 1?', difficulty: 2,
  generate: (r) => ({ ci: r.int(0, MR_CASES.length - 1), ord: r.shuffle(['ok', 'inv', 'swap', 'circ'] as MK[]) }),
  scene: ({ ci }) => { const S = MR_CASES[ci]!; return scene2(WV, ...axesTicks(1.4), txt([1.4, -0.4], '1', 14, 'fixed'), txt([-0.3, 1.4], '1', 14, 'fixed'),
    txt([-6.4, 1.9], 'Ψ =', 20), ...tmat([-4.6, 1.9], S, 'accent', 0.8, 0.6, 18), txt([-5.4, 0.4], 'vᵀΨv = 1', 18)); },
  widget: ({ ci, ord }) => ({ k: 'choice', options: ord.map((k) => curveCard(mkS(k, MR_CASES[ci]!))) }),
  truth: ({ ord }) => ord.indexOf('ok'),
  reveal: ({ ci }) => [poly(ellipsePts([0, 0], MR_CASES[ci]!, 48, 1.4), 'truth', 2.5, false, true)],
  hints: ({ ci }) => {
    const S = MR_CASES[ci]!, rx = 1.4 / Math.sqrt(S[0]![0]!), ry = 1.4 / Math.sqrt(S[1]![1]!);
    if (S[0]![1] !== 0) {
      // Tilted: the axis intercepts are the same for both tilts, so test the two diagonals instead.
      const a = (S[0]![0]! + 2 * S[0]![1]! + S[1]![1]!) / 2, b = (S[0]![0]! - 2 * S[0]![1]! + S[1]![1]!) / 2, d = Math.SQRT1_2;
      const pa = c2([d * 1.4 / Math.sqrt(a), d * 1.4 / Math.sqrt(a)]), pb = c2([d * 1.4 / Math.sqrt(b), -d * 1.4 / Math.sqrt(b)]);
      return [
        [box([-4.6, 1.9], 2.2, 1.5)],
        [note([5.6, 1.9], 'try both diagonals', 15)],
        [mark(pa), mark(mul2(pa, -1)), note([5.6, 1.2], `along (1, 1): ${n(a)}`, 15)],
        [mark(pb), mark(mul2(pb, -1)), note([5.6, 0.5], `along (1, −1): ${n(b)}`, 15)],
      ];
    }
    return [
      [box([-4.6, 1.9], 2.2, 1.5)],
      [note([5.6, 1.9], 'on x: Ψ₁₁x² = 1', 15)],
      [mark([rx, 0]), mark([-rx, 0]), note([5.6, 1.2], `x = ±1/√${n(S[0]![0]!)}`, 15)],
      [mark([0, ry]), mark([0, -ry]), note([5.6, 0.5], `y = ±1/√${n(S[1]![1]!)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 'inv', hint: () => [note([5.6, -1.4], 'bigger Ψ: smaller curve', 15)] },
    { test: (p, { ord }) => ord[p] === 'circ', hint: () => [note([5.6, -1.4], 'Ψ is not I here', 15)] },
    { test: (p, { ord }) => ord[p] === 'swap', hint: () => [note([5.6, -1.4], 'check which axis is short', 15)] },
  ],
}));

type MT2 = 'pd' | 'ind' | 'nonsym' | 'sing';
const CL_POOL: { S: S2; k: MT2 }[] = [
  { S: [[2, 0], [0, 1]], k: 'pd' }, { S: [[2, 1], [1, 2]], k: 'pd' }, { S: [[3, 0], [0, 0.5]], k: 'pd' }, { S: [[4, 1], [1, 1]], k: 'pd' },
  { S: [[1, 0], [0, -1]], k: 'ind' }, { S: [[1, 2], [2, 1]], k: 'ind' }, { S: [[0, 1], [1, 0]], k: 'ind' },
  { S: [[1, 2], [0, 1]], k: 'nonsym' }, { S: [[2, -1], [1, 2]], k: 'nonsym' },
  { S: [[1, 1], [1, 1]], k: 'sing' }, { S: [[1, 0], [0, 0]], k: 'sing' },
];
type CLA = 'metric' | 'pseudo';
const clK = (ids: number[], a: number) => CL_POOL[ids[a]!]!.k;
/** 'metric': the positive definite cards. 'pseudo': symmetric and nondegenerate but not positive definite. */
const clWant = (ask: CLA): MT2 => (ask === 'metric' ? 'pd' : 'ind');
const CL_PIC: V2[] = [[-5.2, -2.0], [0, -2.0], [5.2, -2.0]];
P.push(defineProbe<{ ids: number[]; ask: CLA }, number[]>({
  id: 'lie.metric-rn/classify', concept: 'lie.metric-rn', pattern: 'pick-picture', prompt: 'Pick every matrix that is a metric.', difficulty: 2,
  promptFor: ({ ask }) => (ask === 'metric' ? 'Pick every matrix that is a metric.' : 'Pick every pseudo-metric (not a metric).'),
  generate: (r) => {
    const ask = r.pick(['metric', 'metric', 'pseudo'] as CLA[]);
    return tryGen(r, () => ({ ask, ids: r.shuffle(Array.from({ length: CL_POOL.length }, (_, k) => k)).slice(0, 4) }),
      ({ ids }) => {
        const ks = ids.map((j) => CL_POOL[j]!.k), k = ks.filter((x) => x === clWant(ask)).length;
        return k >= 1 && k <= 3 && new Set(ks).size >= 3 && (ask === 'metric' || (ks.includes('sing') && ks.includes('pd')));
      });
  },
  scene: () => scene2(WV,
    txt([-4, 1.6], 'metric:', 20), txt([-4, 0.7], 'Ψ = Ψᵀ', 20), txt([-4, -0.2], 'vᵀΨv > 0 for v ≠ 0', 18),
    txt([3.8, 1.6], 'pseudo-metric:', 17, 'fixed'), txt([3.8, 0.8], 'Ψ = Ψᵀ, det ≠ 0', 15, 'fixed')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => card([-2.6, -1.35, 2.6, 1.35], ...tmat([0, 0], CL_POOL[j]!.S, 'given', 0.9, 0.7, 19))) }),
  truth: ({ ids, ask }) => ids.map((_, a) => (clK(ids, a) === clWant(ask) ? a : -1)).filter((a) => a >= 0),
  reveal: ({ ids, ask }) => [truthText([0, 2.5], ids.map((_, a) => `${String.fromCharCode(65 + a)}${clK(ids, a) === clWant(ask) ? '✓' : '✗'}`).join('  '), 18)],
  hints: ({ ids, ask }) => {
    // Draw vᵀΨv = 1 (solid) and = −1 (dashed) for one card of each symmetric kind: a hyperbola, two lines, an ellipse.
    const first = (k: MT2) => ids.findIndex((j) => CL_POOL[j]!.k === k);
    const pic = (k: MT2, at: V2, what: string): El2[] => { const a = first(k); return a < 0 ? [] : [...levelSets(at, CL_POOL[ids[a]!]!.S, 0.55, 'hint', [1.6, 0.9]), note([at[0], at[1] + 1.15], `${String.fromCharCode(65 + a)}: ${what}`, 14)]; };
    return [
      [box([-4, 0.7], 2.6, 0.7), note([-6.6, 0.7], 'symmetric?', 14)],
      [...pic('ind', CL_PIC[0]!, 'some v < 0'), ...(first('ind') < 0 ? [note([3.8, -0.4], 'try v = (1, −1)', 15)] : [])],
      [...pic('sing', CL_PIC[1]!, 'some v → 0'), ...(first('sing') < 0 ? [note([3.8, -0.4], 'det = 0?', 15)] : [])],
      [...pic('pd', CL_PIC[2]!, 'ellipse'), note([3.8, -0.4], ask === 'metric' ? 'Ψ₁₁ > 0, det > 0' : 'symmetric, det < 0', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((a) => clK(ids, a) === 'nonsym'), hint: () => [note([0, 2.5], 'Ψ must equal Ψᵀ', 15)] },
    { test: (p, { ids, ask }) => ask === 'metric' && p.some((a) => clK(ids, a) === 'ind'), hint: () => [note([0, 2.5], 'some vᵀΨv is negative', 15)] },
    { test: (p, { ids }) => p.some((a) => clK(ids, a) === 'sing'), hint: () => [note([0, 2.5], 'some v ≠ 0 gives 0', 15)] },
    { test: (p, { ids, ask }) => ask === 'pseudo' && p.some((a) => clK(ids, a) === 'pd'), hint: () => [note([0, 2.5], 'that one is a metric', 15)] },
  ],
}));

// Sort symmetric forms by their level sets: a pseudo-metric only needs det ≠ 0, so metrics count too.
const PS_POOL: { S: S2; k: 'pd' | 'ind' | 'nd' | 'sing' }[] = [
  { S: [[2, 0], [0, 1]], k: 'pd' }, { S: [[2, 1], [1, 2]], k: 'pd' }, { S: [[1, 0], [0, 3]], k: 'pd' },
  { S: [[1, 0], [0, -1]], k: 'ind' }, { S: [[0, 1], [1, 0]], k: 'ind' }, { S: [[1, 2], [2, 1]], k: 'ind' }, { S: [[-1, 0], [0, 2]], k: 'ind' },
  { S: [[-1, 0], [0, -2]], k: 'nd' },
  { S: [[1, 0], [0, 0]], k: 'sing' }, { S: [[1, 1], [1, 1]], k: 'sing' }, { S: [[0, 0], [0, 2]], k: 'sing' },
];
const psDet = (S: S2) => S[0]![0]! * S[1]![1]! - S[0]![1]! * S[1]![0]!;
const psOk = (j: number) => Math.abs(psDet(PS_POOL[j]!.S)) > 1e-9;
/** A null direction of a degenerate Ψ (Ψn = 0). */
const psNull = (S: S2): V2 => (Math.abs(S[0]![0]!) + Math.abs(S[0]![1]!) > 1e-9 ? unit2([-S[0]![1]!, S[0]![0]!]) : [1, 0]);
const PSV: Box4 = [-2.6, -1.6, 2.6, 1.6];
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.metric-rn/pseudo', concept: 'lie.metric-rn', pattern: 'pick-picture', prompt: 'Pick every pseudo-metric.', difficulty: 3,
  generate: (r) => {
    // 1–3 degenerate cards, so the number of right cards (3, 2 or 1) varies.
    const nSing = r.pick([1, 1, 2, 2, 2, 3]), all = Array.from({ length: PS_POOL.length }, (_, k) => k);
    return tryGen(r, () => ({ ids: r.shuffle([...r.shuffle(all.filter((j) => !psOk(j))).slice(0, nSing), ...r.shuffle(all.filter(psOk)).slice(0, 4 - nSing)]) }),
      ({ ids }) => new Set(ids.map((j) => PS_POOL[j]!.k)).size >= Math.min(3, 5 - nSing));
  },
  scene: () => scene2(WV,
    txt([-4, 1.6], 'pseudo-metric:', 20), txt([-4, 0.8], 'Ψ = Ψᵀ', 18), txt([-4, 0.0], 'det Ψ ≠ 0', 18),
    seg([2.2, 1.6], [3.4, 1.6], 'given', 2), txt([5.2, 1.6], 'vᵀΨv = 1', 15), seg([2.2, 0.9], [3.4, 0.9], 'given', 2, true), txt([5.2, 0.9], 'vᵀΨv = −1', 15)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => card(PSV, seg([-2.5, 0], [2.5, 0], 'fixed', 1), seg([0, -1.5], [0, 1.5], 'fixed', 1),
    ...levelSets([0, 0], PS_POOL[j]!.S, 0.8, 'given', [2.45, 1.5]), txt([-1.55, 1.25], psiTxt(PS_POOL[j]!.S), 13, 'accent'))) }),
  truth: ({ ids }) => ids.map((j, a) => (psOk(j) ? a : -1)).filter((a) => a >= 0),
  reveal: ({ ids }) => [truthText([0, -2.5], ids.map((j, a) => `${String.fromCharCode(65 + a)}${psOk(j) ? '✓' : '✗'}`).join('  '), 18)],
  hints: ({ ids }) => {
    const a = ids.findIndex((j) => !psOk(j)), S = PS_POOL[ids[a]!]!.S, nn = psNull(S), c: V2 = [4.4, -1.6];
    return [
      [box([-4, 0.0], 2.8, 0.7)],
      [...levelSets(c, S, 0.55, 'hint', [1.6, 1.0]), arr(c, c2(add2(c, mul2(nn, 1.1))), 'hint', 'n', 2.5), note([4.4, -0.3], `${String.fromCharCode(65 + a)}: Ψn = 0`, 14)],
      [note([-4, -1.0], ids.map((j, b) => `${String.fromCharCode(65 + b)} ${n(psDet(PS_POOL[j]!.S))}`).join(' · '), 14), note([-6.8, -1.0], 'det:', 14)],
      [note([-4, -1.8], 'metric ⊂ pseudo-metric', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((a) => !psOk(ids[a]!)), hint: () => [note([0, 2.5], 'blind to n: degenerate', 15)] },
    { test: (p, { ids }) => ids.some((j, a) => PS_POOL[j]!.k === 'pd' && !p.includes(a)), hint: () => [note([0, 2.5], 'metrics count too', 15)] },
    { test: (p, { ids }) => ids.some((j, a) => PS_POOL[j]!.k === 'nd' && !p.includes(a)), hint: () => [note([0, 2.5], 'det ≠ 0 is enough', 15)] },
  ],
}));

// ═════════════ lie.frame-invariant-metric ═════════════
const FI_POOL: S2[] = [[[1, 0], [0, 1]], [[2, 0], [0, 2]], [[0.5, 0], [0, 0.5]], [[1, 0], [0, 4]], [[4, 0], [0, 1]], [[2, 1], [1, 2]], [[2, 0], [0, 1]], [[1.5, 0.5], [0.5, 1.5]]];
const isScalar = (S: S2) => S[0]![1] === 0 && S[0]![0] === S[1]![1];
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.frame-invariant-metric/every-turn', concept: 'lie.frame-invariant-metric', pattern: 'pick-picture', prompt: 'Pick every Ψ unchanged by every turn.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ ids: r.shuffle(Array.from({ length: FI_POOL.length }, (_, k) => k)).slice(0, 4) }),
    ({ ids }) => { const k = ids.filter((j) => isScalar(FI_POOL[j]!)).length; return k >= 1 && k <= 3; }),
  scene: () => scene2(WV, ...axesTicks(1.2),
    poly(ellipsePts([0, 0], [[4, 0], [0, 1]], 48, 1.2), 'given', 2.5, false, true),
    poly(ellipsePts([0, 0], [[2.5, 1.5], [1.5, 2.5]], 48, 1.2), 'given', 1.5, true, true),
    arcR([0, 0], 0.9, 0, PI / 4, 'accent'), txt([1.2, 0.75], 'R', 16, 'accent'),
    txt([-5.6, 1.9], 'Ψ(Rv, Rw) = Ψ(v, w)', 17), txt([-5.6, 1.2], 'for every turn R', 15, 'fixed')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => curveCard(FI_POOL[j]!, `Ψ = ${psiTxt(FI_POOL[j]!)}`)) }),
  truth: ({ ids }) => ids.map((j, a) => (isScalar(FI_POOL[j]!) ? a : -1)).filter((a) => a >= 0),
  reveal: ({ ids }) => [truthText([5.6, -2.2], ids.map((j, a) => `${String.fromCharCode(65 + a)}${isScalar(FI_POOL[j]!) ? '✓' : '✗'}`).join('  '), 18)],
  hints: () => [
    [box([-5.6, 1.9], 4.4, 0.7)],
    // the solid ellipse and its turned (dashed) copy part ways near the top
    [ring([0, 0.98], 0.32), note([5.6, 1.9], 'turn each curve', 15)],
    [circ([-5.6, -1.0], 0.75, 'hint', 2.5), arr([-5.6, -1.0], c2(add2([-5.6, -1.0], [0.75, 0])), 'hint', undefined, 1.5),
      arr([-5.6, -1.0], c2(add2([-5.6, -1.0], mul2(u2(PI / 4), 0.75))), 'hint', undefined, 1.5), note([-5.6, -2.1], 'circle: same', 14)],
    [note([5.6, 0.5], 'long axes move', 15)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((a) => !isScalar(FI_POOL[ids[a]!]!)), hint: () => [note([5.6, -1.4], 'a turn moves its long axis', 15)] },
    { test: (p, { ids }) => ids.some((j, a) => isScalar(FI_POOL[j]!) && !p.includes(a)), hint: () => [note([5.6, -1.4], 'any radius is fine', 15)] },
  ],
}));

interface TV { a: number; b: number; v: V2; R: number }
const tvRv = ({ v, R }: TV) => c2(rot2v(v, R * DEG));
const tvT = (i: TV) => { const w = tvRv(i); return i.a * w[0] * w[0] + i.b * w[1] * w[1]; };
const tvV = (i: TV) => i.a * i.v[0] ** 2 + i.b * i.v[1] ** 2;
P.push(defineProbe<TV, number>({
  id: 'lie.frame-invariant-metric/turned-value', concept: 'lie.frame-invariant-metric', pattern: 'set-value', prompt: 'Set Ψ(Rv, Rv) for this turn.', difficulty: 2,
  generate: (r) => {
    // About 30% of seeds use a round Ψ = aI: then Ψ(Rv, Rv) = Ψ(v, v), the invariant case.
    const round = r.uniform(0, 1) < 0.3;
    return tryGen(r, () => { const [a, b] = r.shuffle([1, 2, 3, 4]).slice(0, 2) as [number, number]; return { a, b: round ? a : b, v: r.pick([[1, 0], [0, 1], [2, 0], [0, 1.5]] as V2[]), R: r.pick([90, -90]) }; },
      (i) => tvT(i) <= 10 && tvT(i) === Math.round(tvT(i)) && (round || tvT(i) !== tvV(i)));
  },
  scene: (i) => { const w = tvRv(i), k = 1.3; return scene2(VWIDE, ...axesTicks(k),
    poly(ellipsePts([0, 0], [[i.a, 0], [0, i.b]], 48, k), 'fixed', 1.5, true, true),
    arr([0, 0], c2(mul2(i.v, k)), 'given', 'v', 3), arr([0, 0], c2(mul2(w, k)), 'accent', 'Rv', 3),
    txt([-5.6, 2.0], `Ψ = diag(${i.a}, ${i.b})`, 19), txt([-5.6, 1.3], `v = ${tup3(i.v)}`, 17), txt([-5.6, 0.6], `R: ${deg(i.R)}`, 17, 'accent'),
    txt([5.6, 2.0], 'Ψ(Rv, Rv) = ?', 19)); },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: tvT,
  reveal: (i) => [truthText([5.6, 1.3], `= ${n(tvT(i))}`, 20), truthText([-5.6, -0.3], `Ψ(v, v) = ${n(tvV(i))}`, 16), truthText([-5.6, -1.0], tvV(i) === tvT(i) ? 'same value' : 'not the same', 15)],
  hints: (i) => {
    const w = tvRv(i), k = 1.3;
    return [
      [ring(c2(mul2(w, k)), 0.35)],
      [arcR([0, 0], 0.8, Math.min(Math.atan2(i.v[1], i.v[0]), Math.atan2(i.v[1], i.v[0]) + i.R * DEG), Math.max(Math.atan2(i.v[1], i.v[0]), Math.atan2(i.v[1], i.v[0]) + i.R * DEG), 'hint'), note([5.6, 0.6], 'first turn v', 15)],
      [note([5.6, -0.1], `${i.a}x² + ${i.b}y²`, 16)],
      [note([5.6, -0.8], `Rv = ${tup3(w)}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === tvV(i) && p !== tvT(i), hint: () => [note([5.6, -1.6], 'Rv points elsewhere', 15)] },
  ],
}));

// ═════════════ lie.commute-with-rotations ═════════════
const eigArrows = (S: S2, k = KS): El2[] => {
  if (S[0]![1] === 0) return ([[1, 0], [0, 1]] as V2[]).map((e, j) => { const lam = S[j]![j]!, r = k / Math.sqrt(lam); return arr([0, 0], c2(mul2(e, r)), 'accent', `λ = ${n(lam)}`, 2); });
  const c = S[0]![1]!, d = S[0]![0]!; const ev: [V2, number][] = [[[1, 1], d + c], [[1, -1], d - c]]; return ev.map(([e, lam]) => arr([0, 0], c2(mul2(unit2(e), k / Math.sqrt(lam))), 'accent', `λ = ${n(lam)}`, 2));
};
P.push(defineProbe<{ R: number; ids: number[] }, number[]>({
  id: 'lie.commute-with-rotations/turn-match', concept: 'lie.commute-with-rotations', pattern: 'pick-picture', prompt: 'Pick every Ψ with ΨR = RΨ.', difficulty: 3,
  generate: (r) => tryGen(r, () => ({ R: r.pick([90, 45, 90, 180]), ids: r.shuffle(Array.from({ length: FI_POOL.length }, (_, k) => k)).slice(0, 4) }),
    ({ ids }) => { const k = ids.filter((j) => isScalar(FI_POOL[j]!)).length; return k >= 1 && k <= 3; }),
  scene: ({ R }) => scene2(WV, fr(E2, 'fixed', undefined, 1.6), fr({ t: R * DEG, x: 0, y: 0 }, 'accent', undefined, 1.6),
    arcR([0, 0], 1.0, 0, R * DEG, 'accent'), txt(c2(mul2(u2(R * DEG / 2), 1.4)), `${R}°`, 16, 'accent'),
    txt([-5.6, 1.9], `R = turn by ${R}°`, 19, 'accent'), txt([-5.6, 1.2], 'ΨR = RΨ ?', 18)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((j) => card([-3.6, -1.9, 3.6, 1.9], poly(ellipsePts([0, 0], FI_POOL[j]!, 48, KS), 'given', 2.5, false, true), ...eigArrows(FI_POOL[j]!))) }),
  truth: ({ R, ids }) => ids.map((j, a) => (R === 180 || isScalar(FI_POOL[j]!) ? a : -1)).filter((a) => a >= 0),
  reveal: ({ R, ids }) => [truthText([-5.6, -0.4], ids.map((j, a) => `${String.fromCharCode(65 + a)}${R === 180 || isScalar(FI_POOL[j]!) ? '✓' : '✗'}`).join('  '), 18)],
  hints: ({ R }) => {
    // a sample: Ψ = diag(1, 4) (an ellipse) and Ψ = 2I (a circle); arrows at scale TMK from each centre
    const C1: V2 = [3.4, -1.5], C2: V2 = [6.8, -1.5], TMK = 0.45, t = R * DEG;
    const Re: V2 = u2(t), PsiRe: V2 = [Re[0], 4 * Re[1]];
    const at = (c: V2, v: V2) => c2(add2(c, mul2(v, TMK)));
    return [
      [box([-5.6, 1.9], 4.2, 0.7)],
      [note(add2(C1, [0, -1.1]), 'Ψ = diag(1, 4)', 14), arr(C1, at(C1, [1, 0]), 'hint', 'e₁', 2),
        seg(C1, at(C1, Re), 'hint', 2.5, true), note([5.6, 1.9], 'turn the eigenvector', 14)],
      R === 180 ? [arr(C1, at(C1, PsiRe), 'hint', 'both', 2.5), note([5.6, 1.2], 'same arrow?', 15)]
        : [arr(C1, at(C1, PsiRe), 'hint', 'Ψ(Re₁)', 2.5), arr(c2(add2(C1, mul2(perp(Re), 0.3))), c2(add2(at(C1, Re), mul2(perp(Re), 0.3))), 'hint', 'R(Ψe₁)', 3.5), note([5.6, 1.2], 'same arrow?', 15)],
      [note(add2(C2, [0, -1.1]), 'Ψ = 2I', 14), arr(C2, at(C2, mul2(Re, 2)), 'hint', 'both', 2.5), note([5.6, 0.5], R === 180 ? 'R = −I here' : 'circle: λ₁ = λ₂', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { R, ids }) => R === 180 && p.length < ids.length, hint: () => [note([-5.6, -2.2], '180°: R = −I commutes', 15)] },
    { test: (p, { R, ids }) => R !== 180 && p.some((a) => !isScalar(FI_POOL[ids[a]!]!)), hint: () => [note([-5.6, -2.2], 'the long axis moves', 15)] },
  ],
}));

const AL_R = [2, Math.SQRT2, Math.SQRT1_2, 0.5];
const AL_RT = ['2', '√2', '1/√2', '1/2'];
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.commute-with-rotations/alpha', concept: 'lie.commute-with-rotations', pattern: 'set-value', prompt: 'Set α so αI gives this circle.', difficulty: 2,
  generate: (r) => ({ k: r.int(0, AL_R.length - 1) }),
  scene: ({ k }) => { const rr = AL_R[k]!; return scene2(VWIDE, grid(1), circ([0, 0], rr, 'given', 3), seg([0, 0], [rr, 0], 'accent', 2.5), txt([rr / 2, 0.3], `r = ${AL_RT[k]}`, 15, 'accent'),
    txt([-5.6, 2.0], 'Ψ = αI', 20), txt([-5.6, 1.3], 'α|v|² = 1', 18)); },
  widget: () => ({ k: 'value', min: 0, max: 5, step: 0.25, start: 1, display: 'slider' }),
  truth: ({ k }) => 1 / AL_R[k]! ** 2,
  reveal: ({ k }) => [truthText([5.6, 2.0], `α = ${n(1 / AL_R[k]! ** 2)}`, 20)],
  hints: ({ k }) => [
    [ring([AL_R[k]!, 0], 0.3)],
    [note([5.6, 2.0], `v = (${AL_RT[k]}, 0) is on it`, 15)],
    [note([5.6, 1.3], 'α·r² = 1', 16)],
    [note([5.6, 0.6], `r² = ${n(AL_R[k]! ** 2)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { k }) => Math.abs(p - AL_R[k]! ** 2) < 0.13, hint: () => [note([5.6, -1.4], 'bigger α, smaller circle', 15)] },
    { test: (p, { k }) => Math.abs(p - 1 / AL_R[k]!) < 0.13, hint: () => [note([5.6, -1.4], 'α multiplies |v|²', 15)] },
    // any other wrong α: show the circle that α would give
    { test: () => true, hint: (_i, p) => [circ([0, 0], 1 / Math.sqrt(Math.max(p ?? 1, 0.05)), 'hint', 2, true), note([5.6, -2.1], 'your α’s circle', 15)] },
  ],
}));

// Lemma step: if ΨR = RΨ and Ψe₁ = λe₁, then Ψ(Re₁) = RΨe₁ = λ·Re₁: the turned eigenvector keeps its λ.
interface TE { e: V2; lam: number; R: number }
const teT = ({ e, lam, R }: TE): V2 => c2(mul2(rot2v(e, R * DEG), lam));
const V_TE: Box4 = [-7, -3.6, 7, 3.6];
P.push(defineProbe<TE, V2>({
  id: 'lie.commute-with-rotations/turned-eigen', concept: 'lie.commute-with-rotations', pattern: 'place-point', prompt: 'Where does Ψ send the turned arrow?', difficulty: 3,
  generate: (r) => ({ e: r.pick([[0.6, 0.8], [0.8, 0.6], [-0.6, 0.8], [0.8, -0.6]] as V2[]), lam: r.pick([0.5, 1.5, 2, 3]), R: r.pick([90, 180, -90]) }),
  scene: (i) => {
    const Re = c2(rot2v(i.e, i.R * DEG)), a0 = Math.atan2(i.e[1], i.e[0]);
    return scene2(V_TE, grid(1),
      arr([0, 0], c2(mul2(i.e, i.lam)), 'accent', 'Ψe₁', 3), arr([0, 0], i.e, 'given', 'e₁', 2.5),
      seg([0, 0], Re, 'given', 2.5, true), txt(c2(add2(mul2(Re, 1.35), [0.1, 0.1])), 'Re₁', 15),
      arcR([0, 0], 0.55, Math.min(a0, a0 + i.R * DEG), Math.max(a0, a0 + i.R * DEG), 'fixed'),
      txt([-5.0, 3.0], 'ΨR = RΨ', 20), txt([-5.0, 2.3], `Ψe₁ = ${n(i.lam)}e₁`, 18, 'accent'), txt([-5.0, 1.6], `R: turn ${deg(i.R)}`, 16, 'fixed'),
      txt([5.0, 3.0], 'Ψ(Re₁) = ?', 20));
  },
  widget: () => ({ k: 'point', start: [-5, -2.5], snap: 0.1 }),
  truth: teT,
  reveal: (i) => [truthArrow([0, 0], teT(i), 'λRe₁'), truthText([5.0, 2.3], `= ${n(i.lam)}·Re₁`, 18), truthText([5.0, 1.6], 'same λ', 16)],
  hints: (i) => {
    const Re = c2(rot2v(i.e, i.R * DEG)), a0 = Math.atan2(i.e[1], i.e[0]);
    return [
      [ring(c2(mul2(i.e, i.lam)), 0.4), ring(Re, 0.35)],
      [note([5.0, 2.3], 'swap: RΨ(e₁)', 15)],
      [arcR([0, 0], i.lam, Math.min(a0, a0 + i.R * DEG), Math.max(a0, a0 + i.R * DEG), 'hint', true), note([5.0, 1.6], 'turn Ψe₁ by R', 15)],
      [seg([0, 0], c2(mul2(Re, 3.6)), 'hint', 2, true), note([5.0, 0.9], `length ${n(i.lam)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dist2(p, c2(rot2v(i.e, i.R * DEG))) < 0.3, hint: () => [note([5.0, -2.9], 'Ψ scales it by λ', 15)] },
    { test: (p, i) => dist2(p, c2(mul2(i.e, i.lam))) < 0.3, hint: () => [note([5.0, -2.9], 'turn it first', 15)] },
    { test: (p, i) => i.R !== 180 && dist2(p, c2(mul2(rot2v(i.e, -i.R * DEG), i.lam))) < 0.3, hint: () => [note([5.0, -2.9], 'turn the way R turns', 15)] },
  ],
}));

// ═════════════ lie.unique-metric-rn ═════════════
const ROD: { s: number; diag: boolean; t: string }[] = [{ s: 2, diag: false, t: '2 steps' }, { s: 0.5, diag: false, t: 'half a step' }, { s: Math.SQRT2, diag: true, t: 'one diagonal' }, { s: Math.SQRT1_2, diag: true, t: 'half a diagonal' }];
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.unique-metric-rn/new-unit', concept: 'lie.unique-metric-rn', pattern: 'set-value', prompt: 'Set α so Ψ = αI measures in rods.', difficulty: 3,
  generate: (r) => ({ k: r.int(0, ROD.length - 1) }),
  scene: ({ k }) => { const R = ROD[k]!, e: V2 = R.diag ? c2(mul2([1, 1], R.s / Math.SQRT2)) : [R.s, 0]; return scene2(VWIDE, grid(1),
    seg([0, 0], e, 'accent', 5), pt([0, 0], 'accent', undefined, 5), pt(e, 'accent', undefined, 5), txt(add2(mul2(e, 0.5), [0.35, -0.35]), '1 rod', 15, 'accent'),
    txt([-5.6, 2.0], `1 rod = ${R.t}`, 18, 'accent'), txt([-5.6, 1.3], 'Ψ = αI, in rods', 17)); },
  widget: () => ({ k: 'value', min: 0, max: 5, step: 0.25, start: 1, display: 'slider' }),
  truth: ({ k }) => 1 / ROD[k]!.s ** 2,
  live: (_i, p) => (p > 0.05 ? [circ([0, 0], 1 / Math.sqrt(p), 'pred', 2, true)] : []),
  reveal: ({ k }) => [truthText([5.6, 2.0], `α = ${n(1 / ROD[k]!.s ** 2)}`, 20), circ([0, 0], ROD[k]!.s, 'truth', 2)],
  hints: ({ k }) => {
    const R = ROD[k]!, e: V2 = R.diag ? c2(mul2([1, 1], R.s / Math.SQRT2)) : [R.s, 0];
    return [
      [ring(e, 0.3)],
      [note([5.6, 2.0], 'unit circle: 1 rod', 15)],
      [note([5.6, 1.3], 'radius = 1/√α', 16)],
      [circ([0, 0], R.s, 'hint', 2, true)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => Math.abs(p - ROD[k]!.s ** 2) < 0.13, hint: () => [note([5.6, -1.4], 'longer unit, smaller α', 15)] },
    { test: (p, { k }) => Math.abs(p - 1 / ROD[k]!.s) < 0.13, hint: () => [note([5.6, -1.4], 'α carries length²', 15)] },
  ],
}));

type UC = 'circle' | 'ell' | 'tilt' | 'tall';
const ucS = (k: UC, rr: number): S2 => { const a = 1 / (rr * rr); return k === 'circle' ? [[a, 0], [0, a]] : k === 'ell' ? [[a, 0], [0, 4 * a]] : k === 'tilt' ? [[2.5 * a, 1.5 * a], [1.5 * a, 2.5 * a]] : [[3 * a, 0], [0, a]]; };
P.push(defineProbe<{ rr: number; ord: UC[] }, number>({
  id: 'lie.unique-metric-rn/which-circle', concept: 'lie.unique-metric-rn', pattern: 'pick-picture', prompt: 'Which unit curve is frame-invariant?', difficulty: 2,
  generate: (r) => ({ rr: r.pick([0.7, 1, 1.3, 1.6]), ord: r.shuffle(['circle', 'ell', 'tilt', 'tall'] as UC[]) }),
  scene: () => scene2(WV, fr(E2, 'fixed', undefined, 1.4), fr({ t: 50 * DEG, x: 0, y: 0 }, 'accent', 'R', 1.4), arcR([0, 0], 0.8, 0, 50 * DEG, 'accent'),
    txt([-5.6, 1.9], 'Ψ(Rv, Rw) = Ψ(v, w)', 17), txt([-5.6, 1.2], 'for every turn R', 15, 'fixed')),
  widget: ({ rr, ord }) => ({ k: 'choice', options: ord.map((k) => curveCard(ucS(k, rr))) }),
  truth: ({ ord }) => ord.indexOf('circle'),
  reveal: ({ rr }) => [circ([0, 0], rr * 1.4, 'truth', 2.5), truthText([5.6, -2.0], 'Ψ = αI', 20)],
  hints: () => [
    [box([-5.6, 1.9], 4.4, 0.7)],
    [note([5.6, 1.9], 'turn each curve', 15)],
    [note([5.6, 1.2], 'eigenvalues must match', 15)],
    [note([5.6, 0.5], 'size: just units', 15)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] !== 'circle', hint: () => [note([5.6, -1.4], 'its long axis would turn', 15)] }],
}));

// ═════════════ lie.metric-on-manifold ═════════════
type MF = 'y' | 'x';
/** Shade x ≤ 0, where Ψ = diag(…, x²) is not positive definite: the metric lives on x > 0. */
const noMetricLeft = (x0: number, y0: number, y1: number, at: V2): El2[] =>
  [poly(rectP(x0, y0, 0, y1), 'fixed', 1, false, true, true), seg([0, y0], [0, y1], 'fixed', 1.5, true), txt(at, 'no metric here', 14, 'fixed')];
const mfSemi = (fam: MF, x: number): V2 => (fam === 'y' ? [0.5, 0.5 / x] : [0.5 / x, 0.5]);
type MO = 'ok' | 'inv' | 'swap' | 'const';
const MF_X = [1, 3];
const ellAt = (c: V2, s: V2, role: Role = 'given', width = 2.5): El2 => poly(xs(0, 2 * PI, 40).slice(0, 39).map((a) => c2([c[0] + s[0] * Math.cos(a), c[1] + s[1] * Math.sin(a)])), role, width, false, true);
const mfSemis = (k: MO, fam: MF): V2[] => MF_X.map((x) => (k === 'ok' ? mfSemi(fam, x) : k === 'inv' ? mfSemi(fam, 1 / Math.min(x, 2)) : k === 'swap' ? mfSemi(fam === 'y' ? 'x' : 'y', x) : mfSemi(fam, MF_X[0]!)));
const mfCard = (k: MO, fam: MF): Scene2 => card([0, -1.2, 4.6, 1.2], seg([0.1, 0], [4.5, 0], 'fixed', 1), ...MF_X.flatMap((x, j) => [pt([x, 0], 'given', undefined, 4), ellAt([x, 0], mfSemis(k, fam)[j]!)]));
P.push(defineProbe<{ fam: MF; ord: MO[] }, number>({
  id: 'lie.metric-on-manifold/varying-circles', concept: 'lie.metric-on-manifold', pattern: 'pick-picture', prompt: 'Which unit circles fit this metric?', difficulty: 3,
  generate: (r) => ({ fam: r.pick(['y', 'x'] as MF[]), ord: r.shuffle(['ok', 'inv', 'swap', 'const'] as MO[]) }),
  scene: ({ fam }) => scene2([-6.5, -2.2, 6.5, 2.2], grid(1), ...noMetricLeft(-6.5, -2.2, 2.2, [-1.6, -1.75]),
    pt([MF_X[0]!, 0], 'accent', 'P₁', 7), pt([MF_X[1]!, 0], 'accent', 'P₂', 7),
    txt([-3.8, 1.6], fam === 'y' ? 'Ψ(x, y) = diag(4, 4x²)' : 'Ψ(x, y) = diag(4x², 4)', 18), txt([-3.8, 0.9], 'per-point unit circles', 14, 'fixed')),
  widget: ({ fam, ord }) => ({ k: 'choice', options: ord.map((k) => mfCard(k, fam)) }),
  truth: ({ ord }) => ord.indexOf('ok'),
  reveal: ({ fam }) => MF_X.map((x) => ellAt([x, 0], mfSemi(fam, x), 'truth')),
  hints: ({ fam }) => {
    const [a, b] = MF_X.map((x) => mfSemi(fam, x)) as [V2, V2];
    return [
      [ring([MF_X[1]!, 0], 0.25)],
      [note([4.6, 1.6], fam === 'y' ? 'at P₂: diag(4, 36)' : 'at P₂: diag(36, 4)', 15)],
      [mark([MF_X[0]! + a[0], 0]), mark([MF_X[0]!, a[1]]), mark([MF_X[0]!, -a[1]])],
      [mark([MF_X[1]! + b[0], 0]), mark([MF_X[1]!, b[1]]), mark([MF_X[1]!, -b[1]])],
    ];
  },
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 'const', hint: () => [note([4.6, -1.6], 'Ψ changes point to point', 15)] },
    { test: (p, { ord }) => ord[p] === 'inv', hint: () => [note([4.6, -1.6], 'bigger Ψ: smaller circle', 15)] },
    { test: (p, { ord }) => ord[p] === 'swap', hint: () => [note([4.6, -1.6], 'which entry grows with x?', 15)] },
  ],
}));

const SPD: { x: number; v: V2 }[] = [{ x: 2, v: [3, 2] }, { x: 3, v: [2.5, 2] }, { x: 2, v: [0, 1.5] }, { x: 3, v: [0, 1] }, { x: 2, v: [1.5, 1] }, { x: 4, v: [1.5, 0.5] }, { x: 3, v: [0, 0.5] }];
const spdT = ({ x, v }: { x: number; v: V2 }) => Math.sqrt(v[0] ** 2 + x * x * v[1] ** 2);
const SPY = -1.6;
P.push(defineProbe<{ k: number }, number>({
  id: 'lie.metric-on-manifold/speed', concept: 'lie.metric-on-manifold', pattern: 'set-value', prompt: 'Set the speed of the arrow.', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ k: r.int(0, SPD.length - 1) }), ({ k }) => Math.abs(spdT(SPD[k]!) - len2(SPD[k]!.v)) > 0.3),
  scene: ({ k }) => { const { x, v } = SPD[k]!, p: V2 = [x, SPY]; return scene2([-7, -2.6, 9, 2.6], grid(1), ...noMetricLeft(-7, -2.6, 2.6, [-1.6, -2.25]),
    pt(p, 'given', 'p', 7), arr(p, c2(add2(p, v)), 'accent', 'v', 3),
    txt([-4.4, 2.1], 'Ψ(x, y) = diag(1, x²)', 18), txt([-4.4, 1.5], `p at x = ${x}`, 17), txt([-4.4, 0.9], `v = ${tup3(v)}`, 17, 'accent'), txt([-4.4, 0.4], 'speed = √(vᵀΨ(p)v)', 14, 'fixed')); },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ k }) => spdT(SPD[k]!),
  reveal: ({ k }) => [truthText([5.5, 2.1], `speed = ${n(spdT(SPD[k]!))}`, 19)],
  hints: ({ k }) => {
    const { x, v } = SPD[k]!, p: V2 = [x, SPY], q = c2(add2(p, [v[0], 0]));
    return [
      [ring(p, 0.45)],
      // the unit circle of Ψ(p): length 1 along x, only 1/x along y
      [poly(xs(0, 2 * PI, 40).slice(0, 39).map((a) => c2(add2(p, [Math.cos(a), Math.sin(a) / x]))), 'hint', 2, false, true), note([-4.4, -0.8], `Ψ(p) = diag(1, ${x * x})`, 15)],
      [...(v[0] !== 0 ? [arr(p, q, 'hint', `v_x = ${n(v[0])}`, 2)] : []), ...(v[1] !== 0 ? [arr(q, c2(add2(q, [0, v[1]])), 'hint', `×${x} counts`, 2)] : [])],
      [note([-4.4, -1.4], `v_x² + ${x * x}·v_y²`, 15), note([-4.4, -2.0], `= ${n(v[0] ** 2)} + ${n(x * x * v[1] ** 2)}`, 16)],
    ];
  },
  misconceptions: [{ test: (p, { k }) => Math.abs(p - len2(SPD[k]!.v)) < 0.3, hint: () => [note([5.5, 1.4], 'Ψ stretches y here', 15)] }],
}));

// Where is a varying form a metric? Read the sign of each diagonal entry along x.
interface WMF { a: (x: number) => number; b: (x: number) => number; at: string; bt: string }
const WM_FORMS: WMF[][] = [
  [{ a: () => 1, b: (x) => x, at: '1', bt: 'x' }, { a: (x) => x, b: () => 1, at: 'x', bt: '1' }],
  [{ a: () => 1, b: (x) => -x, at: '1', bt: '−x' }, { a: (x) => -x, b: () => 2, at: '−x', bt: '2' }],
  [{ a: (x) => x * x, b: () => 1, at: 'x²', bt: '1' }, { a: () => 1, b: (x) => x * x, at: '1', bt: 'x²' }],
  [{ a: () => 1, b: (x) => x * x + 1, at: '1', bt: 'x² + 1' }, { a: (x) => x * x + 1, b: () => 2, at: 'x² + 1', bt: '2' }],
];
type WR2 = 'pos' | 'neg' | 'nz' | 'all';
const WM_IN: Record<WR2, (x: number) => boolean> = { pos: (x) => x > 0, neg: (x) => x < 0, nz: (x) => x !== 0, all: () => true };
const WM_TXT: Record<WR2, string> = { pos: 'x > 0', neg: 'x < 0', nz: 'x ≠ 0', all: 'all x' };
const WM_XS = xs(-3, 3, 25);
/** The region where both diagonal entries are positive, matched against the four cards. */
const wmAns = (f: WMF): WR2 => (['pos', 'neg', 'nz', 'all'] as WR2[]).find((k) => WM_XS.every((x) => WM_IN[k](x) === (f.a(x) > 0 && f.b(x) > 0)))!;
const wmCard = (k: WR2): Scene2 => card([-3.6, -1.9, 3.6, 1.9], grid(0),
  ...(k === 'pos' || k === 'all' ? [poly(rectP(k === 'all' ? -3.55 : 0, -1.85, 3.55, 1.85), 'given', 1, false, true, true)] : []),
  ...(k === 'neg' ? [poly(rectP(-3.55, -1.85, 0, 1.85), 'given', 1, false, true, true)] : []),
  ...(k === 'nz' ? [poly(rectP(-3.55, -1.85, -0.25, 1.85), 'given', 1, false, true, true), poly(rectP(0.25, -1.85, 3.55, 1.85), 'given', 1, false, true, true)] : []),
  seg([0, -1.85], [0, 1.85], 'fixed', 1.5, true), txt([-2.4, 1.4], WM_TXT[k], 18, 'accent'));
const WM_P = [-2, 0, 2];
const wmSet = (x: number, f: WMF, role: Role = 'hint') => unitSet([x, 0], f.a(x), f.b(x), 0.7, role, 0, 0.9, [0.95, 1.3]);
P.push(defineProbe<{ g: number; v: number; ord: WR2[] }, number>({
  id: 'lie.metric-on-manifold/where-metric', concept: 'lie.metric-on-manifold', pattern: 'pick-picture', prompt: 'Where is this form a metric?', difficulty: 2,
  generate: (r) => ({ g: r.int(0, 3), v: r.int(0, 1), ord: r.shuffle(['pos', 'neg', 'nz', 'all'] as WR2[]) }),
  scene: ({ g, v }) => { const f = WM_FORMS[g]![v]!; return scene2([-6.5, -2.2, 6.5, 2.2], grid(1),
    seg([0, -2.2], [0, 2.2], 'fixed', 1.5), ...WM_P.map((x) => pt([x, 0], 'fixed', undefined, 5)),
    txt([-3.6, 1.7], `Ψ(x, y) = diag(${f.at}, ${f.bt})`, 18), txt([3.6, 1.7], 'metric: vᵀΨv > 0', 14, 'fixed')); },
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(wmCard) }),
  truth: ({ g, v, ord }) => ord.indexOf(wmAns(WM_FORMS[g]![v]!)),
  reveal: ({ g, v }) => { const f = WM_FORMS[g]![v]!; return [...WM_P.flatMap((x) => wmSet(x, f, 'truth')), truthText([3.6, -1.7], WM_TXT[wmAns(f)], 18)]; },
  hints: ({ g, v }) => {
    const f = WM_FORMS[g]![v]!, lab = (x: number) => note([x, -1.3], f.a(x) > 0 && f.b(x) > 0 ? 'closed' : 'not closed', 13);
    return [
      [box([-3.6, 1.7], 4.6, 0.7)],
      [...wmSet(2, f), lab(2), note([3.6, 1.0], 'vᵀΨv = 1 at p', 14)],
      [...wmSet(-2, f), lab(-2)],
      [...wmSet(0, f), lab(0)],
    ];
  },
  misconceptions: [
    { test: (p, { g, v, ord }) => wmAns(WM_FORMS[g]![v]!) !== 'all' && ord[p] === 'all', hint: () => [note([3.6, -1.7], 'check x = 0 and x < 0', 14)] },
    { test: (p, { g, v, ord }) => wmAns(WM_FORMS[g]![v]!) === 'pos' && ord[p] === 'nz', hint: () => [note([3.6, -1.7], 'x < 0: negative length', 14)] },
    { test: (p, { g, v, ord }) => wmAns(WM_FORMS[g]![v]!) === 'nz' && ord[p] === 'pos', hint: () => [note([3.6, -1.7], 'x² > 0 for x < 0', 14)] },
    { test: (p, { g, v, ord }) => wmAns(WM_FORMS[g]![v]!) === 'all' && ord[p] === 'nz', hint: () => [note([3.6, -1.7], 'x² + 1 > 0 at 0', 14)] },
  ],
}));

void [dot2, truthText, rotY, logSO3];
