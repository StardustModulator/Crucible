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
  widget: () => ({ k: 'frame', start: E2, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ d }) => d,
  reveal: ({ d }) => [truthFrame(d, 'g⁻¹h'), truthArrow([0, 0], org(d))],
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
const UP: V2[] = rectP(0, -0.5, 1.7, 0.5);
type PK = 'ok' | 'shift' | 'turn0' | 'back';
const VP2: Box4 = [-4.6, -2.5, 4.6, 2.5];
const patchOf = (k: PK, g: Pose2): V2[] => UP.map((u) => c2(k === 'ok' ? act(g, u) : k === 'shift' ? add2(u, org(g)) : k === 'turn0' ? rot2v(u, g.t) : add2(org(g), rot2v(u, -g.t))));
const patchCard = (k: PK, g: Pose2): Scene2 => card(VP2, grid(0), fr(E2, 'fixed', undefined, 0.6), poly(patchOf(k, g), 'given', 2, false, true, true), fr(g, 'accent', 'g', 0.7));
P.push(defineProbe<{ g: Pose2; ord: PK[] }, number>({
  id: 'lie.atlas-by-translation/patch', concept: 'lie.atlas-by-translation', pattern: 'pick-picture', prompt: 'Which patch is L_g(U)?', difficulty: 2,
  generate: (r) => tryGen(r, () => ({ g: pose(r.pick([90, -90, 45, 135, -135, -45]), r.pick([-2, -1.5, 1.5, 2]), r.pick([-1, 1])), ord: r.shuffle(['ok', 'shift', 'turn0', 'back'] as PK[]) }),
    ({ g }) => (['ok', 'shift', 'turn0', 'back'] as PK[]).every((k) => patchOf(k, g).every((p) => inBox(p, VP2, 0.15)))),
  scene: ({ g }) => scene2([-7.6, -2.7, 7.6, 2.7], grid(1), poly(UP, 'accent', 2, false, true, true), txt([0.85, 0.8], 'U', 16, 'accent'),
    fr(E2, 'fixed', 'e', 0.8), fr(g, 'given', 'g'), txt([-5.4, 2.1], 'L_g(U) = g·U', 20)),
  widget: ({ g, ord }) => ({ k: 'choice', options: ord.map((k) => patchCard(k, g)) }),
  truth: ({ ord }) => ord.indexOf('ok'),
  reveal: ({ g }) => [poly(patchOf('ok', g), 'truth', 2.5, false, true), truthText(add2(org(g), [0, -0.7]), 'g·U', 16)],
  hints: ({ g }) => [
    [ring(org(g), 0.6)],
    [note([5.4, 2.1], 'U rides on g', 15)],
    [arr([0, 0], org(g), 'hint', 'e → g')],
    [seg(org(g), c2(add2(org(g), mul2(u2(g.t), 2.2))), 'hint', 3), note(c2(add2(org(g), mul2(u2(g.t), 2.6))), 'long side', 13)],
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
const factorT = (ax: Ax, d: number) => `e^(${HAT[ax]}${angT(d)})`;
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
      [F3(homog(otR(ax, ang, [2]), [0, 0, 0]), 'hint', 'step 1', 0.9)],
      [F3(homog(otR(ax, ang, [1, 2]), [0, 0, 0]), 'hint', 'step 2', 1.05)],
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
interface SK { same: boolean; a: number; b: number; ax2: Ax; ord: number[] }
const skR = ({ a, b, ax2 }: SK) => mul(rotZ(a * DEG), axisRot(ax2, b * DEG));
const skOpts = ({ a, b, ax2 }: SK) => [`${a + b}° about z`, `${a}° about z`, `${b}° about ${ax2}`, 'new axis'];
const V_SK = cam(5, [-0.6, -0.5, 0.3]);
P.push(defineProbe<SK, number>({
  id: 'lie.canonical-second-kind/one-turn', concept: 'lie.canonical-second-kind', pattern: 'pick-picture', prompt: 'Which single turn equals both turns?', difficulty: 3,
  generate: (r) => {
    const same = r.uniform(0, 1) < 0.45;
    const [a, b] = r.shuffle([30, 45, 60, 90]).slice(0, 2) as [number, number];
    return { same, a, b, ax2: same ? 'z' : r.pick(['x', 'y'] as Ax[]), ord: r.shuffle([0, 1, 2, 3]) };
  },
  scene: (i) => scene3([
    floor(4), F3(homog(identity(3), [-1.7, -1.35, 0]), 'fixed', 'S', 0.7), F3(homog(skR(i), [0, 0, 0]), 'given', 'g', 1.25),
    hudT(V_SK, -0.55, 0.9, `g = e^(ẑ·${i.a}°)e^(${HAT[i.ax2]}·${i.b}°)`, 'given', 19),
  ], V_SK),
  widget: (i) => ({ k: 'choice', options: i.ord.map((k) => textCard(skOpts(i)[k]!, 22)) }),
  truth: (i) => i.ord.indexOf(i.same ? 0 : 3),
  reveal: (i) => { const L = logSO3(skR(i)); return [{ k: 'axis3', point: [0, 0, 0], dir: v3(L.w), length: 3.4, role: 'truth', solid: true }, hudT(V_SK, -0.55, 0.76, `one turn: ${Math.round(L.theta / DEG)}°`, 'truth', 17)]; },
  hints: (i) => {
    const L = logSO3(skR(i));
    return [
      [ring3([0, 0, 1], 0.16), ring3(v3(AXV[i.ax2]), 0.16)],
      [{ k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 3, role: 'hint' }, { k: 'axis3', point: [0, 0, 0], dir: AXV[i.ax2], length: 3, role: 'hint' }, hudT(V_SK, 0.55, 0.9, 'compare the axes', 'hint', 15)],
      [F3(homog(rotZ(i.a * DEG), [0, 0, 0]), 'hint', 'first turn', 0.95)],
      [{ k: 'axis3', point: [0, 0, 0], dir: v3(L.w), length: 3.4, role: 'hint', solid: true }, hudT(V_SK, 0.55, 0.78, 'its single axis', 'hint', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => !i.same && i.ord[p] === 0, hint: () => [hudT(V_SK, 0.55, 0.66, 'different axes: no adding', 'hint', 15)] },
    { test: (p, i) => i.same && i.ord[p] === 3, hint: () => [hudT(V_SK, 0.55, 0.66, 'one axis: angles add', 'hint', 15)] },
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
type RK = 'gx' | 'ginv' | 'shift' | 'plusc' | 'gg';
const RULE_TXT: Record<RK, string> = { gx: 'Φ(g, x) = g·x', ginv: 'Φ(g, x) = g⁻¹·x', shift: 'Φ(g, x) = x + p_g', plusc: 'Φ(g, x) = g·x + (1, 0)', gg: 'Φ(g, x) = g·g·x' };
const RULE_ANS: Record<RK, string> = { gx: 'both hold', ginv: 'composition fails', shift: 'composition fails', plusc: 'both fail', gg: 'composition fails' };
const RULE_OPTS = ['identity fails', 'composition fails', 'both hold', 'both fail'];
const phi = (k: RK, g: Pose2, x: V2): V2 => k === 'gx' ? act(g, x) : k === 'ginv' ? act(inv2(g), x) : k === 'shift' ? c2(add2(x, org(g))) : k === 'plusc' ? c2(add2(act(g, x), [1, 0])) : act(g, act(g, x));
interface WR { k: RK; g: Pose2; h: Pose2; x: V2; ord: string[] }
const VW: Box4 = [-8.4, -3.2, 8.4, 3.2];
const VWin: Box4 = [-3.8, -3.2, 3.8, 3.2];
P.push(defineProbe<WR, number>({
  id: 'lie.lie-group-action/which-rule', concept: 'lie.lie-group-action', pattern: 'pick-picture', prompt: 'Is this Φ an action? Which rule breaks?', difficulty: 3,
  generate: (r) => tryGen(r, () => ({
    k: r.pick(['ginv', 'ginv', 'gx', 'shift', 'plusc', 'gg'] as RK[]),
    g: pose(r.pick([90, -90]), r.int(-2, 2), r.int(-2, 2)), h: pose(r.pick([90, -90, 180]), r.int(-2, 2), r.int(-1, 1)),
    x: [r.pick([-1, 1, 2]), r.pick([-1, 1])] as V2, ord: r.shuffle([...RULE_OPTS]),
  }), ({ k, g, h, x }) => {
    const A = phi(k, g, phi(k, h, x)), B = phi(k, cmp(g, h), x), C = phi(k, E2, x);
    return [A, B, C, x, org(g), org(h)].every((p) => inBox(p, VWin, 0.5)) && len2(org(g)) >= 1 && len2(org(h)) >= 1 && (RULE_ANS[k] === 'both hold' || dist2(A, B) > 1.2) && dist2(org(g), org(h)) > 1;
  }),
  scene: ({ k, g, h, x }) => scene2(VW, grid(2), fr(E2, 'fixed', 'e', 0.7), fr(g, 'accent', 'g'), fr(h, 'given', 'h'), pt(x, 'given', 'x', 7),
    txt([-6, 2.2], RULE_TXT[k], 22)),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((s) => textCard(s, 20)) }),
  truth: ({ k, ord }) => ord.indexOf(RULE_ANS[k]),
  reveal: ({ k }) => [truthText([-6, 1.4], RULE_ANS[k], 20)],
  hints: ({ k, g, h, x }) => {
    const A = phi(k, g, phi(k, h, x)), B = phi(k, cmp(g, h), x), C = phi(k, E2, x);
    return [
      [box([-6, 2.2], 4.6, 0.75)],
      [note([-6, 0.6], 'first try g = e', 15)],
      [note([-6, -0.9], 'Φ(g, Φ(h, x)) = Φ(gh, x) ?', 15)],
      [mark(A, 'Φ(g, Φ(h, x))'), mark(B, 'Φ(gh, x)'), mark(C, 'Φ(e, x)')],
    ];
  },
  misconceptions: [
    { test: (p, { k, ord }) => k === 'ginv' && ord[p] === 'both hold', hint: () => [note([6, 2.2], 'g⁻¹h⁻¹ is (hg)⁻¹', 15)] },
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
const holeAt0 = (r = 0.14): V2[] => xs(0, 2 * PI, 14).slice(0, 13).map((a) => c2(mul2(u2(a), r)));
function orbitEls(k: OS, x: V2, role: Role = 'given'): El2[] {
  const d = unit2(x), far = toBox(d);
  switch (k) {
    case 'circle': return [circ([0, 0], len2(x), role, 3)];
    case 'punct': return [{ k: 'polyline', pts: rectP(-3.55, -1.85, 3.55, 1.85), closed: true, fill: true, role, width: 1, holes: [holeAt0(0.16)] }, circ([0, 0], 0.16, role, 2)];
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

type ZG = 'GL(2)' | 'SO(2)' | 'shifts';
type ZS = 'dot' | 'plane' | 'punct' | 'circle';
const zeroCard = (k: ZS): Scene2 => card(VO, grid(0),
  ...(k === 'dot' ? [pt([0, 0], 'given', undefined, 9)] : k === 'plane' ? [poly(rectP(-3.55, -1.85, 3.55, 1.85), 'given', 1, false, true, true)]
    : k === 'punct' ? orbitEls('punct', [1, 0]) : [circ([0, 0], 1.4, 'given', 3)]),
  pt([0, 0], 'accent', '0', 5));
P.push(defineProbe<{ G: ZG; ord: ZS[] }, number>({
  id: 'lie.orbit/orbit-of-zero', concept: 'lie.orbit', pattern: 'pick-picture', prompt: 'Which picture is the orbit of 0?', difficulty: 2,
  promptFor: ({ G }) => `Orbit of 0 under ${G === 'shifts' ? 'all shifts' : G}?`,
  generate: (r) => ({ G: r.pick(['GL(2)', 'GL(2)', 'SO(2)', 'shifts'] as ZG[]), ord: r.shuffle(['dot', 'plane', 'punct', 'circle'] as ZS[]) }),
  scene: ({ G }) => scene2(WV, grid(1), pt([0, 0], 'accent', '0', 8),
    txt([-5.8, 2.2], G === 'shifts' ? 'G = R² (shifts)' : `G = ${G}`, 20), txt([-5.8, 1.4], G === 'shifts' ? 'x ↦ x + v' : 'x ↦ A·x', 17, 'fixed')),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map(zeroCard) }),
  truth: ({ G, ord }) => ord.indexOf(G === 'shifts' ? 'plane' : 'dot'),
  reveal: ({ G }) => [G === 'shifts' ? poly(rectP(-3.5, -2.8, 3.5, 2.8), 'truth', 2.5, false, true) : truthPoint([0, 0], 'orbit = {0}')],
  hints: ({ G }) => [
    [ring([0, 0], 0.45)],
    [note([5.8, 2.2], G === 'shifts' ? '0 + v = ?' : 'A·0 = ?', 16)],
    G === 'shifts' ? [arr([0, 0], [1.5, 1], 'hint'), arr([0, 0], [-2, 0.5], 'hint'), arr([0, 0], [0.5, -2], 'hint')] : [mark([0, 0]), note([5.8, 1.4], G === 'SO(2)' ? 'try a 90° turn' : 'try A = 2I', 15)],
    [note([5.8, 0.6], G === 'shifts' ? 'every v is allowed' : 'linear maps fix 0', 15)],
  ],
  misconceptions: [
    { test: (p, { G, ord }) => G !== 'shifts' && ord[p] !== 'dot', hint: () => [note([5.8, -1.4], 'A·0 = 0 for every A', 15)] },
    { test: (p, { G, ord }) => G === 'shifts' && ord[p] === 'dot', hint: () => [note([5.8, -1.4], 'shifts do move 0', 15)] },
  ],
}));

// ═════════════ lie.conjugation ═════════════
const CONJ_G: { ax: Ax; d: number }[] = [{ ax: 'x', d: 90 }, { ax: 'x', d: -90 }, { ax: 'y', d: 90 }, { ax: 'y', d: -90 }, { ax: 'x', d: 45 }, { ax: 'y', d: -45 }, { ax: 'x', d: -45 }];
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
  widget: () => ({ k: 'point3', start: [0, 0, 1.5] }),
  truth: (i) => v3(sc3(cjAxis(i), 1.5)),
  judge: (p, i) => { const e = angTo(p, cjAxis(i)); return { ok: norm(p) > 0.5 && e < 15 * DEG, err: e }; },
  live: (_i, p) => (norm(p) > 0.3 ? [{ k: 'axis3', point: [0, 0, 0], dir: v3(sc3(p, 1 / norm(p))), length: 3.4, role: 'pred' }] : []),
  reveal: (i) => [{ k: 'axis3', point: [0, 0, 0], dir: cjAxis(i), length: 3.4, role: 'truth', solid: true }, A3([0, 0, 0], v3(sc3(cjAxis(i), 1.5)), 'truth', `${i.th}° here`)],
  hints: (i) => [
    [ring3([0, 0, 1.5], 0.18), note3([0.2, 0, 1.9], 'h’s axis')],
    [hudT(V_CJ, 0.5, 0.9, 'g carries the axis', 'hint', 15)],
    [hudT(V_CJ, 0.5, 0.77, 'ghg⁻¹ fixes g·ẑ', 'hint', 15)],
    [ring3(v3(sc3(cjAxis(i), 1.1)), 0.18)],
  ],
  misconceptions: [
    { test: (p) => norm(p) > 0.3 && angTo(p, [0, 0, 1]) < 15 * DEG, hint: () => [hudT(V_CJ, 0.5, 0.64, 'the axis moves with g', 'hint', 15)] },
    { test: (p, i) => norm(p) > 0.3 && angTo(p, v3(mulV(transpose(cjR(i)), [0, 0, 1]))) < 15 * DEG && angTo(p, cjAxis(i)) > 15 * DEG, hint: () => [hudT(V_CJ, 0.5, 0.64, 'that is g⁻¹hg', 'hint', 15)] },
  ],
}));

// Which turns are conjugate (same similarity class) to the shown one? Same angle, any axis.
interface TC { ang: number; ax: string }
const AXN = ['x', 'y', 'z', '−z', '(1, 1, 0)'];
const turnCard = ({ ang, ax }: TC): Scene2 => card([-3.2, -1.7, 3.2, 1.7],
  arcR([0, -0.3], 1.0, Math.min(0, ang * DEG), Math.max(0, ang * DEG), 'given'),
  seg([0, -0.3], [1.15, -0.3], 'fixed', 1.5), seg([0, -0.3], c2(add2([0, -0.3], mul2(u2(ang * DEG), 1.15))), 'given', 2.5),
  arr(c2(add2([0, -0.3], mul2(u2((ang - Math.sign(ang) * 12) * DEG), 1.0))), c2(add2([0, -0.3], mul2(u2(ang * DEG), 1.0))), 'given', undefined, 2.5),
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
  reveal: ({ ref, cards }) => [truthText([-5.8, -2.2], cards.map((c, j) => `${String.fromCharCode(65 + j)}${Math.abs(c.ang) === ref ? '✓' : '✗'}`).join('  '), 18)],
  hints: ({ ref }) => [
    [box([-5.8, 2.2], 4.4, 0.7)],
    [note([5.8, 0.6], 'g moves the axis', 15)],
    [note([5.8, -0.1], 'the angle stays', 15)],
    [note([5.8, -0.8], `−${ref}° about ω = ${ref}° about −ω`, 14)],
  ],
  misconceptions: [
    { test: (p, { ref, cards }) => cards.some((c, j) => c.ang === -ref && !p.includes(j)), hint: () => [note([5.8, -2.0], 'flip the axis: −θ counts', 15)] },
    { test: (p, { ref, cards }) => p.some((j) => Math.abs(cards[j]!.ang) !== ref), hint: () => [note([5.8, -2.0], 'the angles must match', 15)] },
    { test: (p, { ref, cards }) => cards.some((c, j) => c.ang === ref && c.ax !== 'z' && !p.includes(j)), hint: () => [note([5.8, -2.0], 'any axis works', 15)] },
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
  widget: (i) => ({ k: 'point3', start: [i.q[0], i.q[1], 0] }),
  truth: (i) => { const t = aaT(i); return [t[0], t[1], 0]; },
  tolerance: 0.3,
  live: (_i, p) => [{ k: 'axis3', point: [p[0], p[1], 0], dir: [0, 0, 1], length: 3, role: 'pred' }],
  reveal: (i) => { const t = aaT(i); return [{ k: 'axis3', point: [t[0], t[1], 0], dir: [0, 0, 1], length: 3, role: 'truth', solid: true }, { k: 'point3', at: [t[0], t[1], 0], role: 'truth', size: 0.1, label: 'g·q' }]; },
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

// Ad_g in an abelian group does nothing; in SE(2) a turn turns a slide.
type AK = 'R2' | 'turn' | 'shift';
type AO = 'same' | 'rot' | 'neg' | 'back';
interface AB { kind: AK; th: number; v: V2; p: V2; ord: AO[] }
const abArrow = (o: AO, { v, th }: AB): V2 => c2(o === 'same' ? v : o === 'rot' ? rot2v(v, th * DEG) : o === 'neg' ? mul2(v, -1) : rot2v(v, -th * DEG));
const abAns = (k: AK): AO => (k === 'turn' ? 'rot' : 'same');
P.push(defineProbe<AB, number>({
  id: 'lie.adjoint-action/abelian', concept: 'lie.adjoint-action', pattern: 'pick-picture', prompt: 'Which arrow is Ad_g ξ?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(['R2', 'R2', 'turn', 'shift'] as AK[]), th: r.pick([90, -90]), v: r.pick([[1.5, 0], [0, 1.5], [1, 1], [-1.5, 0.5]] as V2[]), p: [r.pick([-2.5, 2.5]), r.pick([-1.5, 1.5])] as V2, ord: r.shuffle(['same', 'rot', 'neg', 'back'] as AO[]) }),
  scene: (i) => scene2(WV, grid(1),
    i.kind === 'R2' ? arr([0, 0], i.p, 'given', 'g', 2) : fr(i.kind === 'turn' ? pose(i.th, 0, 0) : pose(0, i.p[0], i.p[1]), 'given', 'g', 1),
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
    i.kind === 'turn' ? [arr([0, 0], c2(rot2v(i.v, i.th * DEG / 2)), 'hint', 'turning…')] : [note([5.8, 0.8], i.kind === 'R2' ? 'a + b = b + a' : 'shifts commute', 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.kind !== 'turn' && i.ord[p] !== 'same', hint: () => [note([5.8, -2.0], 'commuting: gξg⁻¹ = ξ', 15)] },
    { test: (p, i) => i.kind === 'turn' && i.ord[p] === 'same', hint: () => [note([5.8, -2.0], 'a turn turns slides', 15)] },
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
  reveal: ({ g }) => tmat([5.2, 1.0], coMat('T', g), 'truth', 0.7, 0.55, 16),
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
  generate: (r) => tryGen(r, () => ({
    g: pose(r.pick([90, -90, 180]), r.int(-2, 2), r.int(-2, 2)), h: pose(r.pick([90, -90]), r.int(-2, 2), r.int(-1, 1)),
    a: [r.pick([-1, 1]), r.pick([-1, 1])] as V2, f: r.pick([[1.2, 0], [0, 1.2], [-1.2, 0]] as V2[]), hFirst: r.uniform(0, 1) < 0.6, ord: r.shuffle([...CC_OPTS]),
  }), (i) => {
    const [e, ] = moveF(ccEnd(i), i.a, i.f), [w] = moveF(i.hFirst ? cmp(i.h, i.g) : cmp(i.g, i.h), i.a, i.f), [m] = moveF(i.hFirst ? i.h : i.g, i.a, i.f);
    return [e, m, i.a, org(i.g), org(i.h)].every((q) => inBox(q, VCCin, 1.3)) && dist2(e, w) > 1.2 && dist2(e, i.a) > 1.2 && [org(i.g), org(i.h), [0, 0] as V2].every((q) => dist2(q, i.a) > 1.3 && dist2(q, add2(i.a, i.f)) > 0.8 && dist2(q, e) > 1 && dist2(q, m) > 0.9) && len2(org(i.g)) >= 1 && len2(org(i.h)) >= 1 && dist2(org(i.g), org(i.h)) > 1;
  }),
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
P.push(defineProbe<LS, number>({
  id: 'lie.lifted-action/slide-or-turn', concept: 'lie.lifted-action', pattern: 'pick-picture', prompt: 'Which arrow sits at the moved point?', difficulty: 2,
  promptFor: ({ kind }) => (kind === 'slide' ? 'A slide moves x: which arrow?' : 'A turn moves x: which arrow?'),
  generate: (r) => tryGen(r, () => ({ kind: r.pick(['slide', 'slide', 'turn'] as LK[]), th: r.pick([90, -90]), v: r.pick([[1, 0], [0, 1], [-1, 0], [0.7, 0.7]] as V2[]), x: [r.pick([-2, -1, 1, 2]), r.pick([-1, 1])] as V2, s: [r.pick([-3, -2, 2, 3]), r.pick([-1, 1, 2])] as V2, ord: r.shuffle(['same', 'rot', 'neg', 'double'] as LO[]) }),
    (i) => inBox(lsX(i), [-4.4, -3, 4.4, 3], 1.2) && dist2(lsX(i), i.x) > 1.5),
  scene: (i) => {
    const X = lsX(i);
    return scene2(WV, grid(1), pt(i.x, 'given', 'x'), arr(i.x, c2(add2(i.x, i.v)), 'given', 'v', 3),
      ...(i.kind === 'slide' ? [arr(i.x, X, 'accent', 'g: slide', 2)] : [pt([0, 0], 'accent', undefined, 5), ...spin([0, 0], i.th, 'accent', 0.5, `g: ${deg(i.th)}`)]),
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

