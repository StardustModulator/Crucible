// Chapter 5, part 2: how many fingers a grasp needs, two-finger (antipodal) grasps and their maps,
// then grasp kinematics: contact velocity constraints, finger Jacobians, the hand Jacobian J_h,
// the grasping constraint J_h θ̇ = Gᵀ V_po, manipulability, internal motions, joint torques from
// contact forces and their duality. Planar pictures: τ counter-clockwise positive,
// τ = p × f = p_x f_y − p_y f_x. Forces / given rates violet (accent), cones silver.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, shuffled, scramble, n, DEG, PI,
  type El, type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Rng,
} from '../kit.ts';
import { homog, rotZ, rotX, rotY, planarFK, planarJacobian, twoLinkIK, type Mat } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
const D = DEG;
const u = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const dst = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const perpP = (a: V2): V2 => [-a[1], a[0]];
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const cr2 = (a: V2, b: V2) => a[0] * b[1] - a[1] * b[0];
const dotP = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const lerpP = (a: V2, b: V2, t: number): V2 => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
const angOf = (v: V2) => Math.atan2(v[1], v[0]) / D;
const rotP = (v: V2, deg: number): V2 => { const c = Math.cos(deg * D), s = Math.sin(deg * D); return [c * v[0] - s * v[1], s * v[0] + c * v[1]]; };
const wrapD = (d: number) => { const x = ((((d + 180) % 360) + 360) % 360) - 180; return x === -180 ? 180 : x; };
/** Angle between two vectors in degrees, 0..180. */
const angBetween = (a: V2, b: V2) => Math.abs(wrapD(angOf(b) - angOf(a)));
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const vt = (p: V2) => `(${n(p[0])}, ${n(p[1])})`;
/** A number wrapped in brackets when negative (for products). */
const pn = (x: number, d = 2) => (x < 0 ? `(${n(x, d)})` : n(x, d));
/** ω ẑ × r in the plane. */
const wx = (w: number, r: V2): V2 => [-w * r[1], w * r[0]];

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 3): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', fill = false, dash = false): El2 => ({ k: 'circle', c, r, role, ...(fill ? { fill } : {}), ...(dash ? { dash } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', fill = true, width = 2, closed = true): El2 => ({ k: 'polyline', pts, closed, fill, role, width });
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 26): El2 => ({ k: 'matrix', at, rows, role, cell });
const grid = (step = 1, labels?: number): El2 => ({ k: 'grid', step, role: 'fixed', ...(labels ? { labels } : {}) });
const card = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 24, role: Role = 'given'): Scene2 => card([-2, -1, 2, 1], txt([0, 0], s, role, size));
const armEl = (pts: readonly V2[], role: Role = 'given', width = 12): El2 => ({ k: 'arm', pts, role, width });
/** A curved arrow from angle a0 to a1 (degrees) on a circle about c (head at a1). */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(16, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role), { k: 'arrow', from: addP(c, mulP(u(back), r)), to: addP(c, mulP(u(a1), r)), role, width: 2.5, ...(label ? { label } : {}) }];
};
/** A spin about c: counter-clockwise curl for w > 0, clockwise for w < 0. */
const spin = (c: V2, w: number, role: Role = 'accent', label?: string, r = 0.45, lab: V2 = [r + 0.55, r + 0.15]): El2[] =>
  Math.abs(w) < 1e-9 ? [] : [...(w > 0 ? curl(c, r, -60, 200, role) : curl(c, r, 240, -20, role)), ...(label ? [txt(addP(c, lab), label, role, 15)] : [])];
const rectPts = (w: number, h: number, c: V2 = [0, 0], t = 0): V2[] =>
  ([[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]] as V2[]).map((p) => addP(c, rotP(p, t)));
const oFrame = (at: V2 = [0, 0], label = 'O', len = 0.55, t = 0, role: Role = 'given'): El2 => ({ k: 'frame', pose: { t, x: at[0], y: at[1] }, len, role, ...(label ? { label } : {}) });
/** A fingertip touching `at`, pressing along the inward normal nIn (the finger sits outside). */
const finger = (at: V2, nIn: V2, role: Role = 'fixed', r = 0.17, len = 0.8): El2[] => {
  const c = subP(at, mulP(nIn, r));
  return [seg(c, subP(c, mulP(nIn, len)), role, 9), circ(c, r, role, true)];
};
/** A friction cone (filled wedge) at `at` around the inward normal, half-angle `half` degrees. */
const coneA = (at: V2, nIn: V2, half: number, L = 1.3, role: Role = 'fixed'): El2 => {
  const a = angOf(nIn);
  return poly([at, addP(at, mulP(u(a + half), L)), addP(at, mulP(u(a - half), L))], role, true, 1.5);
};
const coneMu = (at: V2, nIn: V2, mu: number, L = 1.3, role: Role = 'fixed') => coneA(at, nIn, Math.atan(mu) / D, L, role);
/** Inward unit normal of edge a→b of a counter-clockwise polygon. */
const inward = (a: V2, b: V2): V2 => perpP(unitP(subP(b, a)));
/** Antipodal margin (degrees): positive ⇔ the chord lies strictly inside both cones of half-angle `half`. */
const antiMargin = (p1: V2, n1: V2, p2: V2, n2: V2, half: number) => {
  const d = subP(p2, p1);
  return half - Math.max(angBetween(d, n1), angBetween(mulP(d, -1), n2));
};
/** Moment of force f at p about o (planar, counter-clockwise +). */
const tauOf = (p: V2, f: V2, o: V2 = [0, 0]) => cr2(subP(p, o), f);
/** Do these planar vectors positively span R²? Returns the largest angular gap (degrees). */
function maxGap(vs: readonly V2[]): number {
  const a = vs.map((v) => ((angOf(v) % 360) + 360) % 360).sort((x, y) => x - y);
  if (a.length === 0) return 360;
  let gap = 360 - a[a.length - 1]! + a[0]!;
  for (let i = 1; i < a.length; i++) gap = Math.max(gap, a[i]! - a[i - 1]!);
  return gap;
}
const spans2 = (vs: readonly V2[]) => vs.length >= 3 && maxGap(vs) < 180;
/** Fan of arrows from the origin. */
const fan = (angs: readonly number[], L = 1.3, role: Role = 'accent', labels = false, c: V2 = [0, 0]): El2[] =>
  angs.map((a, k) => arr(c, addP(c, mulP(u(a), L)), role, labels ? `v_${k + 1}` : undefined, 2.5));
/** A filled wedge of radius R from angle a0 to a1 (degrees, a1 > a0). */
const wedge = (c: V2, R: number, a0: number, a1: number, role: Role = 'accent'): El2 => {
  const k = Math.max(2, Math.ceil((a1 - a0) / 15));
  return poly([c, ...Array.from({ length: k + 1 }, (_, i) => addP(c, mulP(u(a0 + ((a1 - a0) * i) / k), R)))], role, true, 1.5);
};
/** Sketch axes. */
const axes2 = (x0: number, x1: number, y0: number, y1: number, xl: string, yl: string, ox = 0): El2[] => [
  { k: 'arrow', from: [x0, 0], to: [x1, 0], role: 'fixed', width: 1.5 },
  { k: 'arrow', from: [ox, y0], to: [ox, y1], role: 'fixed', width: 1.5 },
  { k: 'text', at: [x1 - 0.05 * (x1 - x0), -0.08 * (y1 - y0)], text: xl, size: 15, role: 'fixed' },
  { k: 'text', at: [ox - 0.06 * (x1 - x0), y1 - 0.03 * (y1 - y0)], text: yl, size: 15, role: 'fixed' },
];
const samples = (f: (x: number) => number, a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => cl(f(a + ((b - a) * i) / (k - 1))));
/** Oblique projection for drawing simple 3D shapes in 2D cards. */
const ob = (x: number, y: number, z: number): V2 => [x + 0.45 * y, z + 0.3 * y];
const boxOb = (w: number, d: number, h: number, c: V2 = [0, 0], role: Role = 'given'): El2[] => {
  const P3 = (x: number, y: number, z: number) => addP(c, ob(x, y, z));
  const [a, b, e] = [w / 2, d / 2, h / 2];
  return [
    poly([P3(-a, -b, -e), P3(a, -b, -e), P3(a, -b, e), P3(-a, -b, e)], role, true, 2),
    poly([P3(a, -b, -e), P3(a, b, -e), P3(a, b, e), P3(a, -b, e)], role, true, 2),
    poly([P3(-a, -b, e), P3(a, -b, e), P3(a, b, e), P3(-a, b, e)], role, true, 2),
  ];
};
/** Sutherland–Hodgman clip of a convex polygon by a·x + b·y + c ≥ 0. */
function clipHalf(pts: V2[], a: number, b: number, c: number): V2[] {
  const out: V2[] = [], f = (p: V2) => a * p[0] + b * p[1] + c;
  for (let i = 0; i < pts.length; i++) {
    const p = pts[i]!, q = pts[(i + 1) % pts.length]!, fp = f(p), fq = f(q);
    if (fp >= 0) out.push(p);
    if ((fp >= 0) !== (fq >= 0)) out.push(lerpP(p, q, fp / (fp - fq)));
  }
  return out;
}
const areaOf = (ps: readonly V2[]) => Math.abs(ps.reduce((s, p, i) => s + cr2(p, ps[(i + 1) % ps.length]!), 0)) / 2;
const centroid = (ps: readonly V2[]): V2 => ps.length ? mulP(ps.reduce((s, p) => addP(s, p), [0, 0] as V2), 1 / ps.length) : [0, 0];
/** Retry a generator until `ok` (deterministic in the rng). */
function until<T>(r: Rng, gen: (r: Rng) => T, ok: (x: T) => boolean, tries = 200): T {
  let x = gen(r);
  for (let k = 0; k < tries && !ok(x); k++) x = gen(r);
  return x;
}

// ═════════════ 1. exceptional surface ═════════════
const VX: [number, number, number, number] = [-5, -3.2, 5, 3.2];
const normalsMeet = defineProbe<{ c: V2; R: number; angs: number[] }, V2>({
  id: 'grasp.exceptional-surface/normals-meet', concept: 'grasp.exceptional-surface', pattern: 'place-point', prompt: 'Where do all the push lines meet?', difficulty: 1,
  generate: (r) => ({ c: [r.int(-2, 2) * 0.5, r.int(-1, 1) * 0.5], R: r.pick([1.6, 1.8, 2]), angs: r.shuffle(Array.from({ length: 12 }, (_, k) => k * 30)).slice(0, 5) }),
  scene: ({ c, R, angs }) => scene2(VX,
    circ(c, R, 'given', true),
    ...angs.flatMap((a) => { const p = addP(c, mulP(u(a), R)), nIn = mulP(u(a), -1); return [...finger(p, nIn, 'fixed', 0.14, 0.6), arr(p, addP(p, mulP(nIn, 0.75)), 'accent', undefined, 2.5)]; }),
    txt([-3.3, 2.7], 'frictionless pushes', 'given', 16)),
  widget: () => ({ k: 'point', start: [-4, -2.4], snap: 0.1 }),
  truth: ({ c }) => c,
  tolerance: 0.25,
  reveal: ({ c, R, angs }) => [...angs.map((a) => seg(addP(c, mulP(u(a), R)), c, 'truth', 1.5, true)), truthPoint(c, 'center')],
  hints: ({ c, R, angs }) => {
    const p0 = addP(c, mulP(u(angs[0]!), R)), n0 = mulP(u(angs[0]!), -1), p1 = addP(c, mulP(u(angs[1]!), R)), n1 = mulP(u(angs[1]!), -1);
    return [
      [ring(addP(p0, mulP(n0, 0.4)), 0.55)],
      [nudge(addP(p0, mulP(n0, 0.8)), addP(p0, mulP(n0, 1.5)), 'keep going')],
      [seg(p0, addP(p0, mulP(n0, 2 * R)), 'hint', 2, true)],
      [seg(p1, addP(p1, mulP(n1, 0.75 * R)), 'hint', 2, true), note([3.4, -2.6], 'lines cross here?', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { c, R, angs }) => angs.some((a) => dst(p, addP(c, mulP(u(a), R))) < 0.45), hint: () => [note([3.2, -2.6], 'follow arrows inward', 15)] },
    { test: (p, { c, R }) => Math.abs(dst(p, c) - R) < 0.35, hint: () => [note([3.2, -2.6], 'go inside the disk', 15)] },
  ],
});

// Shapes for the frictionless "can it be held?" pick. Round ones and turned (3D) bodies are exceptional: every push line
// meets the centre (disk, ball) or the axis (rod, egg), so no push makes a moment about it. Flat ellipses and polygons are not.
type ShapeK = 'disk' | 'ball' | 'rod' | 'egg' | 'ellipse' | 'oval' | 'rsquare' | 'square' | 'triangle' | 'hexagon';
const ROUND: ShapeK[] = ['disk', 'ball', 'rod', 'egg'];
const FLAT_K: ShapeK[] = ['ellipse', 'oval', 'rsquare', 'square', 'triangle', 'hexagon'];
const SHAPE_NAME: Record<ShapeK, string> = { disk: 'flat disk', ball: 'ball (3D)', rod: 'rod (3D)', egg: 'egg (3D)', ellipse: 'flat ellipse', oval: 'flat oval', rsquare: 'rounded square', square: 'square', triangle: 'triangle', hexagon: 'hexagon' };
const ellPt = (a: number, b: number, t: number): [V2, V2] => [[a * Math.cos(t * D), b * Math.sin(t * D)], mulP(unitP([Math.cos(t * D) / a, Math.sin(t * D) / b]), -1)];
const ngonPts = (m: number, r: number, a0: number) => Array.from({ length: m }, (_, i) => mulP(u(a0 + (360 * i) / m), r));
const onEdge = (ps: V2[], e: number, t: number): [V2, V2] => { const a = ps[e]!, b = ps[(e + 1) % ps.length]!; return [lerpP(a, b, t), inward(a, b)]; };
const rsqPts = (h: number, rc: number): V2[] => [[h, -h], [h, h], [-h, h], [-h, -h]].flatMap(([sx, sy], k) =>
  Array.from({ length: 5 }, (_, j) => { const a = -90 + 90 * k + 22.5 * j; return addP([sx! - Math.sign(sx!) * rc, sy! - Math.sign(sy!) * rc], mulP(u(a), rc)); }));
/** The outline (unit size), three frictionless push spots with inward normals, and where all push lines meet (point or axis). */
const shapeGeo = (k: ShapeK): { els: (role: Role) => El2[]; pushes: [V2, V2][]; meet: 'point' | 'axis' | null } => {
  const ell = (a: number, b: number, role: Role, m = 36) => poly(Array.from({ length: m }, (_, i) => [a * Math.cos((i * 2 * PI) / m), b * Math.sin((i * 2 * PI) / m)] as V2), role, true, 2);
  switch (k) {
    case 'disk': return { els: (role) => [circ([0, 0], 1.05, role, true)], pushes: [35, 160, 265].map((t) => ellPt(1.05, 1.05, t)), meet: 'point' };
    case 'ball': return { els: (role) => [circ([0, 0], 1.05, role, true), { k: 'param', f: (t: number) => [1.05 * Math.cos(t), 0.3 * Math.sin(t)] as V2, from: PI, to: 2 * PI, role: 'fixed', width: 1.5 }, { k: 'param', f: (t: number) => [1.05 * Math.cos(t), 0.3 * Math.sin(t)] as V2, from: 0, to: PI, role: 'fixed', width: 1, dash: true }], pushes: [50, 145, 250].map((t) => ellPt(1.05, 1.05, t)), meet: 'point' };
    case 'rod': return {
      els: (role) => [poly([[-1.05, -0.55], [1.05, -0.55], [1.05, 0.55], [-1.05, 0.55]], role, true, 2),
        { k: 'param', f: (t: number) => [-1.05 + 0.22 * Math.cos(t), 0.55 * Math.sin(t)] as V2, from: PI / 2, to: 1.5 * PI, role, width: 2 },
        { k: 'param', f: (t: number) => [1.05 + 0.22 * Math.cos(t), 0.55 * Math.sin(t)] as V2, from: 0, to: 2 * PI, role, width: 2 }],
      pushes: [[[-0.45, 0.55], [0, -1]], [[0.35, -0.55], [0, 1]], [[1.05, 0], [-1, 0]]], meet: 'axis' };
    case 'egg': return { els: (role) => [ell(1.25, 0.72, role), { k: 'param', f: (t: number) => [0.2 * Math.cos(t), 0.72 * Math.sin(t)] as V2, from: -PI / 2, to: PI / 2, role: 'fixed', width: 1.5 }, { k: 'param', f: (t: number) => [0.2 * Math.cos(t), 0.72 * Math.sin(t)] as V2, from: PI / 2, to: 1.5 * PI, role: 'fixed', width: 1, dash: true }],
      pushes: [60, 160, 290].map((t) => ellPt(1.25, 0.72, t)), meet: 'axis' };
    case 'ellipse': return { els: (role) => [ell(1.25, 0.72, role)], pushes: [60, 160, 290].map((t) => ellPt(1.25, 0.72, t)), meet: null };
    case 'oval': return { els: (role) => [ell(1.2, 0.98, role)], pushes: [50, 150, 280].map((t) => ellPt(1.2, 0.98, t)), meet: null };
    case 'rsquare': { const ps = rsqPts(0.95, 0.35); return { els: (role) => [poly(ps, role)], pushes: [[[-0.3, 0.95], [0, -1]], [[0.95, 0.25], [-1, 0]], [[0.2, -0.95], [0, 1]]], meet: null }; }
    case 'square': { const ps = ngonPts(4, 1.25, 45); return { els: (role) => [poly(ps, role)], pushes: [onEdge(ps, 0, 0.3), onEdge(ps, 1, 0.65), onEdge(ps, 3, 0.4)], meet: null }; }
    case 'triangle': { const ps = ngonPts(3, 1.25, 90); return { els: (role) => [poly(ps, role)], pushes: [onEdge(ps, 0, 0.35), onEdge(ps, 1, 0.6), onEdge(ps, 2, 0.3)], meet: null }; }
    case 'hexagon': { const ps = ngonPts(6, 1.1, 0); return { els: (role) => [poly(ps, role)], pushes: [onEdge(ps, 0, 0.3), onEdge(ps, 2, 0.6), onEdge(ps, 4, 0.35)], meet: null }; }
  }
};
const shapePics = (k: ShapeK, c: V2, s: number, role: Role = 'given'): El2[] => {
  const g = shapeGeo(k), S = (p: V2) => addP(c, mulP(p, s));
  const tr = (e: El2): El2 => e.k === 'polyline' ? { ...e, pts: e.pts.map(S) } : e.k === 'circle' ? { ...e, c: S(e.c), r: e.r * s } : e.k === 'param' ? { ...e, f: (t: number) => S(e.f(t)) } : e;
  return [...g.els(role).map(tr), ...g.pushes.map(([p, nn]) => arr(S(subP(p, mulP(nn, 0.5))), S(p), 'accent', undefined, 2.5))];
};
/** Push lines extended across a shape (drawn at c, scale s). */
const pushLines = (k: ShapeK, c: V2, s: number, role: Role): El2[] => shapeGeo(k).pushes.map(([p, nn]) => seg(addP(c, mulP(p, s)), addP(c, mulP(addP(p, mulP(nn, 2.3)), s)), role, 1.5, true));
const PR_X = [-5.1, -1.7, 1.7, 5.1], PR_Y = 0.35, PR_S = 1, PR_V: [number, number, number, number] = [-6.9, -3.2, 6.9, 3.2];
const pickRound = defineProbe<{ ks: ShapeK[] }, number[]>({
  id: 'grasp.exceptional-surface/pick-unholdable', concept: 'grasp.exceptional-surface', pattern: 'pick-picture', prompt: 'Which can frictionless fingers never hold?', difficulty: 2,
  generate: (r) => {
    const nT = r.int(1, 3), round = r.shuffle([...ROUND]).slice(0, nT);
    const near = r.pick(['ellipse', 'oval', 'rsquare'] as ShapeK[]), rest = r.shuffle(FLAT_K.filter((k) => k !== near)).slice(0, 3 - nT);
    return { ks: r.shuffle([...round, near, ...rest]) };
  },
  scene: ({ ks }) => scene2(PR_V,
    ...ks.flatMap((k, j) => [...shapePics(k, [PR_X[j]!, PR_Y], PR_S), txt([PR_X[j]!, -1.4], SHAPE_NAME[k], 'given', 14)]),
    txt([-3.4, 2.7], 'frictionless pushes', 'given', 16), txt([3.4, 2.7], 'can it spin?', 'accent', 16)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => card([-1.75, -1.7, 1.75, 1.45], ...shapePics(k, [0, 0.15], 1), txt([0, -1.45], SHAPE_NAME[k], 'given', 15))) }),
  truth: ({ ks }) => ks.map((k, i) => (ROUND.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => ks.flatMap((k, j): El2[] => {
    const c: V2 = [PR_X[j]!, PR_Y], m = shapeGeo(k).meet;
    if (!m) return [...pushLines(k, c, PR_S, 'fixed'), txt([c[0], -1.95], 'lines miss: held', 'given', 13)];
    return [...pushLines(k, c, PR_S, 'truth'), m === 'point' ? truthPoint(c) : seg(addP(c, [-1.55, 0]), addP(c, [1.55, 0]), 'truth', 2.5),
      truthText([c[0], -1.95], m === 'point' ? 'meet center: spins' : 'meet axis: spins', 13)];
  }),
  hints: ({ ks }) => [
    [ring([PR_X[0]!, PR_Y], 1.5), note([0, -2.3], 'extend each push', 15)],
    [...pushLines(ks[0]!, [PR_X[0]!, PR_Y], PR_S, 'hint'), note([PR_X[0]!, 2.1], 'a push along a line', 14)],
    ks.flatMap((k, j) => pushLines(k, [PR_X[j]!, PR_Y], PR_S, 'hint')),
    [note([-2.5, 2.2], 'meet: no moment', 14), note([2.5, 2.2], 'axis (3D): no spin', 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => ks[i] === 'ellipse' || ks[i] === 'oval'), hint: () => [note([0, -2.9], 'flat: its lines miss', 15)] },
    { test: (p, { ks }) => p.some((i) => !ROUND.includes(ks[i]!)), hint: () => [note([0, -2.9], 'its push lines miss', 15)] },
    { test: (p, { ks }) => ks.some((k, i) => (k === 'rod' || k === 'egg') && !p.includes(i)), hint: () => [note([0, -2.9], 'spins about its axis', 15)] },
    { test: (p, { ks }) => ks.some((k, i) => ROUND.includes(k) && !p.includes(i)), hint: () => [note([0, -2.9], 'round: lines meet center', 15)] },
  ],
});

interface PM { b: number; phi: number; F: number; s0: number }
const pmGeo = ({ b, phi, F }: { b: number; phi: number; F: number }) => {
  const a = 2.2, p: V2 = [a * Math.cos(phi * D), b * Math.sin(phi * D)], nIn = mulP(unitP([Math.cos(phi * D) / a, Math.sin(phi * D) / b]), -1);
  const f: V2 = [cl(Math.round(nIn[0] * F * 100) / 100), cl(Math.round(nIn[1] * F * 100) / 100)];
  return { a, p, nIn, f };
};
const tauPush = (i: { b: number; phi: number; F: number }) => {
  const { p, nIn, F } = { ...pmGeo(i), F: i.F };
  return cl(Math.round(tauOf(p, mulP(nIn, F)) / 0.05) * 0.05);
};
const pushMoment = defineProbe<PM, number>({
  id: 'grasp.exceptional-surface/push-moment', concept: 'grasp.exceptional-surface', pattern: 'set-value', prompt: 'What moment does the push make about O?', difficulty: 3,
  generate: (r) => {
    const i = { b: r.pick([2.2, 2.2, 1.3, 1.5]), phi: r.pick([35, 50, 130, 145, 215, 230, 310, 325]), F: r.pick([1, 2]) };
    const t = tauPush(i);
    return { ...i, s0: r.pick([-2.5, -2, -1.5, 1.5, 2, 2.5].filter((s) => Math.abs(s - t) > 0.8)) };
  },
  scene: (i) => {
    const { a, p, nIn, f } = pmGeo(i), round = i.b === a;
    return scene2(VX,
      round ? circ([0, 0], a, 'given', true) : poly(Array.from({ length: 36 }, (_, k) => [a * Math.cos((k * PI) / 18), i.b * Math.sin((k * PI) / 18)] as V2), 'given', true, 2),
      oFrame([0, 0], 'O', 0.6), ...finger(p, nIn, 'fixed', 0.16, 0.9), arr(p, addP(p, mulP(nIn, 1.2)), 'accent', round ? `${i.F} N` : 'f', 3),
      txt([-3.6, 2.7], round ? 'disk' : 'squashed disk', 'given', 16), txt([3.6, 2.7], '+ = counter-clockwise', 'fixed', 14),
      txt([3.6, -2.4], `p = ${vt(clP(p))}`, 'given', 15), !round && txt([3.6, -2.85], `f = ${vt(f)}`, 'accent', 15));
  },
  widget: (i) => ({ k: 'value', min: -3, max: 3, step: 0.05, start: i.s0, display: 'slider' }),
  truth: (i) => tauPush(i),
  tolerance: 0.11,
  reveal: (i) => {
    const { p, nIn } = pmGeo(i), t = tauOf(p, mulP(nIn, i.F)), foot = addP(p, mulP(nIn, dotP(subP([0, 0], p), nIn)));
    return [seg(subP(p, mulP(nIn, 1)), addP(p, mulP(nIn, 5)), 'truth', 1.5, true), ...(Math.abs(t) > 0.05 ? [seg([0, 0], foot, 'truth', 3), ...spin([0, 0], t, 'truth', undefined, 0.8)] : [truthPoint([0, 0])]),
      truthText([0, -2.7], `τ = ${n(t, 2)}`, 22)];
  },
  hints: (i) => {
    const { p, nIn, f } = pmGeo(i), foot = addP(p, mulP(nIn, dotP(subP([0, 0], p), nIn))), round = i.b === 2.2;
    return [
      [ring([0, 0], 0.5)],
      [seg(subP(p, mulP(nIn, 1)), addP(p, mulP(nIn, 5)), 'hint', 2, true)],
      [round ? note([-3.5, -2.2], 'does it hit O?', 15) : seg([0, 0], foot, 'hint', 3), !round && note([-3.5, -2.2], 'arm ⟂ push line', 15)].filter((e): e is El2 => !!e),
      [round ? note([-3.4, -2.7], 'line through O: arm 0', 15) : note([-3.4, -2.7], `${pn(p[0])}·${pn(f[1])} − ${pn(p[1])}·${pn(f[0])}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, i) => { const t = tauPush(i); return Math.abs(t) > 0.15 && Math.abs(v + t) < 0.1; }, hint: () => [note([0, 2.7], 'check the turn direction', 15)] },
    { test: (v, i) => Math.abs(tauPush(i)) > 0.15 && Math.abs(v) < 0.06, hint: () => [note([0, 2.7], 'push line misses O', 15)] },
    { test: (v, i) => Math.abs(tauPush(i)) < 0.06 && Math.abs(v) > 0.1, hint: () => [note([0, 2.7], 'round: line hits O', 15)] },
  ],
});

// The moment of a unit frictionless push as the contact runs once around the boundary: a flat zero line for a circle
// (every push line hits O, so the pushes never make a moment), a curve of both signs for an ellipse.
interface MA { a: number; b: number }
const MA_C: V2 = [-2.55, 0.1], MA_K = 3.5, MA_X = 90;
/** Contact at polar angle phi (degrees) on the ellipse with half-axes a, b; inward unit normal; moment about the centre. */
const maAt = ({ a, b }: MA, phi: number) => {
  const r = (a * b) / Math.hypot(b * Math.cos(phi * D), a * Math.sin(phi * D)), p: V2 = [r * Math.cos(phi * D), r * Math.sin(phi * D)];
  const nIn = mulP(unitP([p[0] / (a * a), p[1] / (b * b)]), -1);
  return { p, nIn, tau: cr2(p, nIn) };
};
const maY = (i: MA, x: number) => MA_K * maAt(i, x * MA_X).tau;
const momentAround = defineProbe<MA, number[]>({
  id: 'grasp.exceptional-surface/moment-around', concept: 'grasp.exceptional-surface', pattern: 'sketch-curve', prompt: 'Sketch the push’s moment as the contact circles.', difficulty: 3,
  generate: (r) => {
    const k = r.int(0, 2);
    if (k === 0) { const R = r.pick([1.1, 1.25, 1.4]); return { a: R, b: R }; }
    const [L, S] = r.pick([[1.5, 0.9], [1.5, 1.0], [1.4, 0.9], [1.5, 1.1]] as [number, number][]);
    return k === 1 ? { a: L, b: S } : { a: S, b: L };
  },
  scene: (i) => {
    const { p, nIn } = maAt(i, 0), S = (q: V2) => addP(MA_C, q);
    return scene2([-4.7, -2.6, 4.7, 2.7],
      poly(Array.from({ length: 48 }, (_, k) => S([i.a * Math.cos((k * PI) / 24), i.b * Math.sin((k * PI) / 24)])), 'given', true, 2), oFrame(MA_C, 'O', 0.45),
      arr(S(subP(p, mulP(nIn, 0.6))), S(p), 'accent', undefined, 2.5), ...curl(MA_C, Math.min(i.a, i.b) + 0.25, 5, 60, 'fixed'), txt(S(mulP(u(35), Math.min(i.a, i.b) + 0.55)), 'φ', 'fixed', 15),
      txt([-2.55, 2.4], 'unit frictionless push', 'given', 14),
      ...axes2(0, 4.4, -2.3, 2.4, 'φ', 'τ'),
      ...[1, 2, 3, 4].map((x) => txt([x, -0.25], `${x * 90}°`, 'fixed', 12)), ...[1, 2, 3, 4].map((x) => seg([x, -2.2], [x, 2.2], 'fixed', 0.5)),
      txt([-0.35, 1.75], '0.5', 'fixed', 12), txt([-0.4, -1.75], '−0.5', 'fixed', 12), seg([-0.08, 1.75], [0.08, 1.75], 'fixed', 1), seg([-0.08, -1.75], [0.08, -1.75], 'fixed', 1));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 4, samples: 33, yMin: -2.2, yMax: 2.2 }),
  truth: (i) => samples((x) => maY(i, x), 0, 4, 33),
  reveal: (i) => {
    const round = Math.abs(i.a - i.b) < 1e-9;
    return [{ k: 'curve', f: (x: number) => maY(i, x), from: 0, to: 4, role: 'truth', width: 3 },
      truthText([2.4, 2.35], round ? 'always 0: exceptional' : 'both signs: holdable', 15)];
  },
  hints: (i) => {
    const q = maAt(i, 45), S = (x: V2) => addP(MA_C, x), foot = mulP(q.nIn, dotP(mulP(q.p, -1), q.nIn)), lineEnd = addP(q.p, mulP(q.nIn, 2.6));
    return [
      [ring(S(maAt(i, 0).p), 0.4), note([2.2, 2.35], 'push line vs O?', 14)],
      [arr(S(subP(q.p, mulP(q.nIn, 0.6))), S(q.p), 'hint', undefined, 2.5), seg(S(q.p), S(lineEnd), 'hint', 1.5, true), note(S([0, -Math.max(i.a, i.b) - 0.35]), 'at φ = 45°', 13)],
      [...[0, 1, 2, 3, 4].map((x) => mark([x, 0])), note([2, -1.0], 'zero at 0°, 90°, …', 13)],
      [seg(S([0, 0]), S(addP(q.p, foot)), 'hint', 3), mark([0.5, maY(i, 0.5)], 'φ = 45°')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(i.a - i.b) > 1e-9 && p.every((y) => Math.abs(y) < 0.35), hint: () => [note([2.2, -2.0], 'push lines miss O', 14)] },
    { test: (p, i) => Math.abs(i.a - i.b) < 1e-9 && p.some((y) => Math.abs(y) > 0.6), hint: () => [note([2.2, -2.0], 'circle: lines hit O', 14)] },
    { test: (p, i) => { const t = samples((x) => maY(i, x), 0, 4, 33); return Math.abs(i.a - i.b) > 1e-9 && Math.sqrt(p.reduce((s, y, k) => s + (y + t[k]!) ** 2, 0) / p.length) < 0.5; }, hint: () => [note([2.2, -2.0], 'check the turn direction', 14)] },
  ],
});
P.push(normalsMeet, pickRound, pushMoment, momentAround);

// ═════════════ 2. at least p + 1 contacts ═════════════
type RegionK = 'wedge' | 'half' | 'all' | 'opp';
const REGION_NAME: Record<RegionK, string> = { wedge: 'between', half: 'half plane', all: 'everywhere', opp: 'opposite' };
const regionEl = (k: RegionK, a1: number, a2: number, R = 3, role: Role = 'accent'): El2 => {
  switch (k) {
    case 'wedge': return wedge([0, 0], R, a1, a2, role);
    case 'opp': return wedge([0, 0], R, a1 + 180, a2 + 180, role);
    case 'half': return wedge([0, 0], R, a1, a1 + 180, role);
    case 'all': return poly([[-R, -R], [R, -R], [R, R], [-R, R]], role, true, 1.5);
  }
};
const twoArrowReach = defineProbe<{ a1: number; gap: number; ks: RegionK[] }, number>({
  id: 'grasp.min-contacts-bound/two-arrows-reach', concept: 'grasp.min-contacts-bound', pattern: 'pick-picture', prompt: 'Where do positive mixes of v₁, v₂ reach?', difficulty: 2,
  generate: (r) => ({ a1: r.int(0, 11) * 30, gap: r.pick([60, 75, 90, 105, 120]), ks: r.shuffle(['wedge', 'half', 'all', 'opp'] as RegionK[]) }),
  scene: ({ a1, gap }) => {
    const v1 = mulP(u(a1), 1.8), v2 = mulP(u(a1 + gap), 1.8), m = mulP(addP(v1, v2), -0.6);
    return scene2([-4.5, -3, 4.5, 3], grid(1), arr([0, 0], v1, 'accent', 'v_1'), arr([0, 0], v2, 'accent', 'v_2'),
      seg([0, 0], m, 'given', 1.5, true), pt(m, 'given', '−(v_1 + v_2)', 6));
  },
  widget: ({ a1, gap, ks }) => ({ k: 'choice', options: ks.map((k) => card([-2, -2, 2, 2], regionEl(k, a1, a1 + gap, 2.8, 'given'), ...fan([a1, a1 + gap], 1.4, 'accent'), txt([0, -1.75], REGION_NAME[k], 'given', 14))) }),
  truth: ({ ks }) => ks.indexOf('wedge'),
  reveal: ({ a1, gap }) => [regionEl('wedge', a1, a1 + gap, 4, 'truth'), truthText([0, 2.6], 'only between', 18)],
  hints: ({ a1, gap }) => {
    const v1 = mulP(u(a1), 1.8), v2 = mulP(u(a1 + gap), 1.8);
    return [
      [ring([0, 0], 0.5)],
      [nudge([0, 0], mulP(u(a1), 3), 'a ≥ 0'), nudge([0, 0], mulP(u(a1 + gap), 3), 'b ≥ 0')],
      [arr([0, 0], addP(v1, v2), 'hint', 'v_1 + v_2', 2.5)],
      [{ k: 'dots', pts: [0.3, 0.7, 1.1].flatMap((a) => [0.3, 0.7, 1.1].map((b) => addP(mulP(v1, a), mulP(v2, b)))), role: 'hint', size: 4 }],
    ];
  },
  misconceptions: [
    { test: (p, { ks }) => ks[p] === 'all' || ks[p] === 'half', hint: ({ a1, gap }) => [note(mulP(u(a1 + gap / 2 + 180), 2.3), 'no negative amounts', 15)] },
    { test: (p, { ks }) => ks[p] === 'opp', hint: () => [note([0, -2.6], 'mixes stay near v₁, v₂', 15)] },
  ],
});

// fewest-arrows: the dimension p varies (2 drawn in the plane, 3 drawn in space, 4–6 as a wrench space);
// p arrows always leave a half (half-plane, half-space) that no positive mix reaches, so one more is needed.
const FA_WHAT: Record<number, string> = { 2: 'arrows in plane', 3: 'planar wrenches', 4: 'space ℝ⁴', 5: 'space ℝ⁵', 6: 'spatial wrenches' };
interface FA { p: number; a1: number; gap: number; vs: V3[] }
/** n with n·v_i = 1 for three independent arrows (rows of the inverse summed): n·x < 0 is never reached. */
const emptySide = (vs: V3[]): V3 => {
  const [a, b, c] = vs as [V3, V3, V3], det = dot3v(a, cross3v(b, c));
  return v3n(add3(add3(mul3(cross3v(b, c), 1 / det), mul3(cross3v(c, a), 1 / det)), mul3(cross3v(a, b), 1 / det)));
};
const FA_O: V2 = [-2.6, -0.6];
const faNote = (i: FA, text: string): El => (i.p === 3 ? note3([0, 0, -2.0], text) : note([0, -2.3], text, 15));
/** k arrows spread evenly round a circle at c, the largest gap shaded. */
const evenFan = (k: number, c: V2, R: number, role: Role): El2[] => {
  if (k < 1) return [];
  const angs = Array.from({ length: k }, (_, j) => 90 + (360 * j) / k), g = 360 / k;
  return [wedge(c, R * 0.8, 450 - g, 450, role), ...fan(angs, R, role, false, c), txt(addP(c, [0, -R - 0.35]), `gap ${n(g, 0)}°`, role, 14)];
};
const fewestArrows = defineProbe<FA, number>({
  id: 'grasp.min-contacts-bound/fewest-arrows', concept: 'grasp.min-contacts-bound', pattern: 'count', prompt: 'Fewest arrows that positively span this space?', difficulty: 2,
  generate: (r) => {
    const p = r.pick([2, 2, 3, 3, 4, 5, 6, 6]);
    const vs = until(r, (rr) => Array.from({ length: 3 }, () => v3n([rr.uniform(-1, 1), rr.uniform(-1, 1), rr.uniform(-0.2, 1)])),
      (q) => q.every((x, k) => q.every((y, j) => j <= k || Math.acos(Math.max(-1, Math.min(1, dot3v(x, y)))) / D > 55)) && Math.abs(dot3v(q[0]!, cross3v(q[1]!, q[2]!))) > 0.45);
    return { p, a1: r.int(0, 23) * 15, gap: r.pick([45, 60, 75, 90, 105, 120, 135]), vs };
  },
  scene: (i) => {
    if (i.p === 3) {
      const nn = emptySide(i.vs);
      return scene3([
        { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], length: 3.2, role: 'fixed', label: 'f_x' },
        { k: 'axis3', point: [0, 0, 0], dir: [0, 1, 0], length: 3.2, role: 'fixed', label: 'f_y' },
        { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 3.2, role: 'fixed', label: 'τ' },
        ...i.vs.map((v, k): El3 => ({ k: 'arrow3', from: [0, 0, 0], to: mul3(v, 1.4), role: 'accent', label: `v_${k + 1}` })),
        { k: 'plane3', point: [0, 0, 0], normal: nn, size: 2.6, role: 'fixed', opacity: 0.25 },
        { k: 'text3', at: [0, 0, 2.2], text: 'planar wrenches', size: 16 },
        { k: 'text3', at: [0, 0, 1.85], text: 'p = 3', size: 18, role: 'accent' },
      ], { distance: 6.5, target: [0, 0, 0.2], yaw: 0.6, pitch: 0.4 });
    }
    return scene2([-5, -3, 5, 3],
      txt([0, 2.5], FA_WHAT[i.p]!, 'given', 18), txt([-3.6, 1.6], `p = ${i.p}`, 'accent', 28),
      ...(i.p === 2 ? [circ(FA_O, 1.6, 'fixed'), ...fan([i.a1, i.a1 + i.gap], 1.6, 'accent', true, FA_O)] : []),
      ...(i.p === 6 ? [...boxOb(2, 1.4, 1.2, [-2.8, -1.2]), txt([-2.6, -2.5], '(f, τ) in 3D', 'given', 15)] : []),
      ...(i.p === 4 || i.p === 5 ? [txt([-2.6, -0.6], `${i.p} axes`, 'given', 18)] : []),
      txt([2.6, 1.6], 'your arrows', 'fixed', 14), circ([2.6, -0.6], 1.6, 'fixed'));
  },
  widget: () => ({ k: 'count', max: 14, start: 0 }),
  live: (i, k) => (i.p === 3 ? [] : evenFan(k, [2.6, -0.6], 1.6, 'pred')),
  truth: ({ p }) => p + 1,
  reveal: (i) => {
    if (i.p === 3) { const nn = emptySide(i.vs); return [{ k: 'arrow3', from: [0, 0, 0], to: mul3(nn, -1.6), role: 'truth', label: 'v_4' }, { k: 'text3', at: [0, 0, -1.2], text: '3 + 1 = 4', size: 20, role: 'truth' }]; }
    const out: El2[] = [truthText([0, -2.75], `${i.p} + 1 = ${i.p + 1}`, 22)];
    if (i.p === 2) out.push(truthArrow(FA_O, addP(FA_O, mulP(u(i.a1 + i.gap / 2 + 180), 1.6)), 'v_3'));
    return out;
  },
  hints: (i) => {
    const p = i.p;
    if (p === 3) {
      const nn = emptySide(i.vs);
      return [
        [ring3([0, 0, 0], 0.3)],
        [note3([0, 0, 2.6], '3 arrows: one side?')],
        [{ k: 'arrow3', from: [0, 0, 0], to: mul3(nn, -1.5), role: 'hint', label: 'never reached' }],
        [note3([0, 0, -1.6], 'add one there')],
      ];
    }
    const lead: El2[] = p === 2 ? [ring(FA_O, 0.5)] : [box([-3.6, 1.6], 1.8, 0.8)];
    // the 2D picture of the same fact: two arrows leave an empty half-plane
    const a1 = p === 2 ? i.a1 : 30, g = p === 2 ? i.gap : 90, O = p === 2 ? FA_O : [-2.6, -0.6] as V2;
    return [
      lead,
      [note([0, 2.0], `${p} arrows leave a side`, 15)],
      [...(p === 2 ? [] : fan([a1, a1 + g], 1.3, 'hint', false, O)), wedge(O, 1.5, a1 + g, a1 + 180, 'hint'), wedge(O, 1.5, a1 + 180, a1 + g + 180, 'hint'), note(addP(O, mulP(u(a1 + g / 2 + 180), 1.9)), 'empty half', 14)],
      [arr(O, addP(O, mulP(u(a1 + g / 2 + 180), 1.4)), 'hint', '+1', 2.5), note([0, -2.75], p === 2 ? 'one more fills' : `in ${p}-D too`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, { p }) => v === p, hint: (i) => [faNote(i, 'p arrows leave a half')] },
    { test: (v, { p }) => v === 2 * p, hint: (i) => [faNote(i, '2p is the ceiling')] },
    { test: (v, { p }) => v < p, hint: (i) => [faNote(i, 'not even p directions')] },
  ],
});

/** Random fans: spanning or clearly not (gap well away from 180°). */
const genFan = (r: Rng, span: boolean): number[] => until(r, (rr) => {
  const k = rr.int(3, 5);
  return Array.from({ length: k }, () => rr.int(0, 23) * 15);
}, (angs) => new Set(angs).size === angs.length && (span ? maxGap(angs.map((a) => u(a))) < 160 : maxGap(angs.map((a) => u(a))) > 200));
/** The largest gap of a fan (integer degrees): it starts at `from` and spans `size`. */
const gapOf = (angs: readonly number[]): { from: number; size: number } => {
  const a = angs.map((x) => ((x % 360) + 360) % 360).sort((x, y) => x - y);
  let best = { from: a[a.length - 1]!, size: 360 - a[a.length - 1]! + a[0]! };
  for (let k = 1; k < a.length; k++) if (a[k]! - a[k - 1]! > best.size) best = { from: a[k - 1]!, size: a[k]! - a[k - 1]! };
  return best;
};
const FS_O: V2 = [-2.6, -0.3], FS_SLOT: V2[] = [[1.3, 1.05], [3.7, 1.05], [1.3, -1.55], [3.7, -1.55]];
/** A fan with its largest gap shaded: truth when the gap is under 180°, amber otherwise. */
const gapFan = (angs: readonly number[], c: V2, R: number, label?: string): El2[] => {
  const g = gapOf(angs), ok = g.size < 180, role: Role = ok ? 'truth' : 'hint';
  return [wedge(c, R, g.from, g.from + g.size, role), ...fan(angs, R, 'accent', false, c),
    txt(addP(c, [0, -R - 0.3]), `${label ? label + ': ' : ''}${g.size}°`, role, 13)];
};
const fiveSpan = defineProbe<{ fans: number[][] }, number[]>({
  id: 'grasp.min-contacts-bound/fans-span', concept: 'grasp.min-contacts-bound', pattern: 'pick-picture', prompt: 'Pick every fan that positively spans the plane.', difficulty: 2,
  generate: (r) => {
    const yes = r.int(1, 3), kinds = r.shuffle([...Array(yes).fill(true), ...Array(4 - yes).fill(false)] as boolean[]);
    return { fans: kinds.map((s) => genFan(r, s)) };
  },
  scene: () => scene2([-5, -3, 5, 3], circ(FS_O, 1.8, 'fixed'), seg(addP(FS_O, [-2.1, 0]), addP(FS_O, [2.1, 0]), 'fixed', 1), seg(addP(FS_O, [0, -2.1]), addP(FS_O, [0, 2.1]), 'fixed', 1),
    txt([-2.6, 2.6], 'reach every direction?', 'given', 17), txt([2.6, 2.6], 'a_i ≥ 0', 'accent', 18)),
  widget: ({ fans }) => ({ k: 'pick', options: fans.map((angs) => card([-1.8, -1.8, 1.8, 1.8], circ([0, 0], 1.5, 'fixed'), ...fan(angs, 1.45, 'accent'))) }),
  truth: ({ fans }) => fans.map((a, i) => (spans2(a.map((x) => u(x))) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ fans }) => [...fans.flatMap((a, k) => gapFan(a, FS_SLOT[k]!, 0.85, 'ABCD'[k])), truthText([2.5, 2.0], 'gap < 180°: spans', 15)],
  hints: ({ fans }) => {
    const bad = fans.findIndex((a) => !spans2(a.map((x) => u(x)))), fb = fans[bad]!, g = gapOf(fb);
    return [
      [ring(FS_O, 1.9)],
      [note([2.6, 1.6], 'look for gaps', 16)],
      [...fan(fb, 1.75, 'hint', false, FS_O), wedge(FS_O, 1.7, g.from, g.from + g.size, 'hint'), note(addP(FS_O, mulP(u(g.from + g.size / 2), 2.25)), `${'ABCD'[bad]}: gap ${g.size}°`, 14)],
      [note([2.6, 0.9], 'gap ≥ 180°: fails', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { fans }) => p.some((i) => !spans2(fans[i]!.map((x) => u(x)))), hint: () => [note([2.6, -2.6], 'a half plane is empty', 15)] },
    { test: (p, { fans }) => fans.some((a, i) => spans2(a.map((x) => u(x))) && !p.includes(i)), hint: () => [note([2.6, -2.6], 'every gap under 180°', 15)] },
  ],
});
P.push(twoArrowReach, fewestArrows, fiveSpan);

// ═════════════ 3. at most 2p contacts ═════════════
const gapsOK = (angs: readonly number[]) => { const g = maxGap(angs.map((a) => u(a))); return g < 165 || g > 195; };
const subsets = (k: number, m: number): number[][] => {
  const out: number[][] = [], rec = (s: number, cur: number[]) => { if (cur.length === m) { out.push([...cur]); return; } for (let i = s; i < k; i++) rec(i + 1, [...cur, i]); };
  rec(0, []); return out;
};
const removable = (angs: readonly number[]) => angs.map((_, k) => k).filter((k) => spans2(angs.filter((_, j) => j !== k).map((a) => u(a))));
const spareArrow = defineProbe<{ angs: number[] }, number[]>({
  id: 'grasp.max-contacts-bound/spare-arrow', concept: 'grasp.max-contacts-bound', pattern: 'pick-picture', prompt: 'Which arrow can go, span kept?', difficulty: 2,
  generate: (r) => ({
    angs: until(r, (rr) => Array.from({ length: 4 }, () => rr.int(0, 23) * 15), (a) => new Set(a).size === 4 && maxGap(a.map((x) => u(x))) < 165
      && a.every((_, k) => gapsOK(a.filter((__, j) => j !== k))) && removable(a).length >= 1 && removable(a).length <= 3),
  }),
  scene: ({ angs }) => scene2([-5, -3, 5, 3], circ([0, 0], 2.2, 'fixed'), ...fan(angs, 2.2, 'accent', true), txt([-3.4, 2.6], 'spans the plane', 'given', 16)),
  widget: ({ angs }) => ({ k: 'pick', options: angs.map((_, k) => card([-1.8, -1.9, 1.8, 1.8], circ([0, 0], 1.4, 'fixed'),
    ...fan(angs.filter((__, j) => j !== k), 1.4, 'accent'), seg([0, 0], mulP(u(angs[k]!), 1.4), 'fixed', 1.5, true), txt([0, -1.65], `drop v_${k + 1}`, 'given', 14))) }),
  truth: ({ angs }) => removable(angs),
  reveal: ({ angs }) => removable(angs).flatMap((k, idx) => {
    // dropping v_k merges the two gaps beside it; it is spare when that merged gap stays under 180°
    const others = angs.filter((_, j) => j !== k).map((a) => ((a % 360) + 360) % 360), ak = ((angs[k]! % 360) + 360) % 360;
    const prev = Math.max(...others.map((a) => (a < ak ? a : a - 360))), next = Math.min(...others.map((a) => (a > ak ? a : a + 360)));
    const R = 0.8 + 0.35 * idx;
    return [arr([0, 0], mulP(u(angs[k]!), 2.2), 'truth', `v_${k + 1}`, 3), arcE([0, 0], R, prev, next, 'truth'),
      truthText(addP(mulP(u(ak), R + 0.3), mulP(u(ak + 90), 0.5)), `${next - prev}° < 180°`, 14)];
  }),
  hints: ({ angs }) => {
    const s = [...angs].sort((a, b) => a - b);
    return [
      [ring([0, 0], 0.5)],
      [note([3.4, 2.0], 'drop one, then', 15), note([3.4, 1.5], 'check the gaps', 15)],
      [note([3.4, 0.6], 'every gap < 180°', 16)],
      [...s.map((a, i) => { const b = i + 1 < s.length ? s[i + 1]! : s[0]! + 360; return note(mulP(u((a + b) / 2), 2.75), `${b - a}°`, 13); })],
    ];
  },
  misconceptions: [
    { test: (p, { angs }) => p.some((k) => !removable(angs).includes(k)), hint: () => [note([3.2, -2.4], 'that leaves a gap ≥ 180°', 15)] },
    { test: (p, { angs }) => removable(angs).some((k) => !p.includes(k)), hint: () => [note([3.2, -2.4], 'another one is spare too', 15)] },
  ],
});

/** Spans the plane (integer degrees): every gap strictly under 180°; an exact 180° gap does not span. */
const spansDeg = (angs: readonly number[]) => angs.length >= 3 && gapOf(angs).size < 180;
/** Fewest of these arrows that still span (3 or 4 in the plane), and one such set (indices). */
const keepSet = (angs: readonly number[]): number[] => {
  for (const m of [3, 4]) { const s = subsets(angs.length, m).find((q) => spansDeg(q.map((k) => angs[k]!))); if (s) return s; }
  return angs.map((_, k) => k);
};
/** Gap labels of a kept set: each gap between neighbours, written at its middle. */
const gapNotes = (angs: readonly number[], R: number, role: Role): El2[] => {
  const a = angs.map((x) => ((x % 360) + 360) % 360).sort((x, y) => x - y);
  return a.map((x, k) => { const y = k + 1 < a.length ? a[k + 1]! : a[0]! + 360; return txt(mulP(u((x + y) / 2), R), `${y - x}°`, role, 13); });
};
interface DC { angs: number[]; lens: number[]; cross: boolean }
const DC_FALL: DC = { angs: [0, 120, 240, 60, 180], lens: [1, 1, 1, 1, 1], cross: false };
const dcOK = (i: DC) => spansDeg(i.angs) && new Set(i.angs.map((a, k) => `${a}:${i.lens[k]}`)).size === i.angs.length
  && (i.cross ? keepSet(i.angs).length === 4 : keepSet(i.angs).length === 3 && subsets(i.angs.length, 3).every((q) => { const g = gapOf(q.map((k) => i.angs[k]!)).size; return g < 160 || g > 200; }));
const dropCount = defineProbe<DC, number>({
  id: 'grasp.max-contacts-bound/drop-count', concept: 'grasp.max-contacts-bound', pattern: 'count', prompt: 'How many arrows can go, span kept?', difficulty: 3,
  generate: (r) => {
    const cross = r.uniform(0, 1) < 0.2, nTot = cross ? r.pick([4, 5, 5, 6, 6, 7]) : r.int(4, 7);
    const gen = (rr: Rng): DC => {
      if (cross) {
        // two opposite pairs: every three of them leave an exact 180° gap; extras lie on the same axes, drawn shorter
        const a0 = rr.int(0, 5) * 15, axes = [0, 90, 180, 270].map((x) => x + a0);
        const extra = rr.shuffle([...axes]).slice(0, nTot - 4);
        return { angs: [...axes, ...extra], lens: [...axes.map(() => 1), ...extra.map(() => 0.55)], cross };
      }
      // a spanning triple with every gap under 160°, then extra arrows at least 30° from the others
      const a0 = rr.int(0, 23) * 15, g1 = rr.int(6, 10) * 15, g2 = rr.int(6, 10) * 15;
      const angs = [a0, a0 + g1, a0 + g1 + g2];
      for (let k = 0; k < 40 && angs.length < nTot; k++) {
        const x = rr.int(0, 23) * 15;
        if (angs.every((y) => Math.abs(wrapD(x - y)) >= 30)) angs.push(x);
      }
      return { angs: rr.shuffle(angs.map((x) => ((x % 360) + 360) % 360)), lens: angs.map(() => 1), cross };
    };
    const i = until(r, gen, (x) => x.angs.length === nTot && dcOK(x), 400);
    return dcOK(i) ? i : DC_FALL;
  },
  scene: ({ angs, lens }) => scene2([-5, -3, 5, 3], circ([0, 0], 2.2, 'fixed'), ...angs.map((a, k) => arr([0, 0], mulP(u(a), 2.2 * lens[k]!), 'accent', undefined, 2.5)),
    txt([-3.4, 2.6], `${angs.length} arrows span`, 'given', 16)),
  widget: () => ({ k: 'count', max: 7, start: 0 }),
  truth: ({ angs }) => angs.length - keepSet(angs).length,
  reveal: ({ angs, lens }) => {
    const keep = keepSet(angs), m = keep.length;
    return [...angs.map((a, k) => (keep.includes(k) ? arr([0, 0], mulP(u(a), 2.2 * lens[k]!), 'truth', undefined, 3.5) : seg([0, 0], mulP(u(a), 2.2 * lens[k]!), 'given', 1.5, true))),
      ...gapNotes(keep.map((k) => angs[k]!), 2.65, 'truth'), truthText([3.6, -2.4], `keep ${m}, drop ${angs.length - m}`, 17)];
  },
  hints: ({ angs, cross }) => {
    const keep = keepSet(angs);
    return [
      [ring([0, 0], 0.5)],
      [note([3.5, 2.0], 'keep as few', 15), note([3.5, 1.5], 'as still span', 15)],
      [note([3.5, 0.7], 'every gap < 180°', 15), ...(cross ? [note([3.5, 0.2], '180° fails too', 15)] : [])],
      [...keep.map((k) => seg([0, 0], mulP(u(angs[k]!), 2.6), 'hint', 3)), ...gapNotes(keep.map((k) => angs[k]!), 2.65, 'hint')],
    ];
  },
  misconceptions: [
    { test: (v, { angs }) => keepSet(angs).length === 3 && v === angs.length - 4, hint: () => [note([3.4, -1.6], 'try keeping just three', 15)] },
    { test: (v, { angs }) => keepSet(angs).length === 4 && v === angs.length - 3, hint: () => [note([3.4, -1.6], 'any three leave 180°', 15)] },
    { test: (v, { angs }) => v >= angs.length - 2, hint: () => [note([3.4, -1.6], 'two arrows never span', 15)] },
  ],
});

const maxNeeded = defineProbe<{ p: number }, number>({
  id: 'grasp.max-contacts-bound/most-needed', concept: 'grasp.max-contacts-bound', pattern: 'count', prompt: 'Most frictionless contacts ever needed here?', difficulty: 2,
  generate: (r) => ({ p: r.pick([3, 6]) }),
  scene: ({ p }) => scene2([-5, -3, 5, 3],
    txt([0, 2.5], p === 3 ? 'planar object' : 'object in space', 'given', 18),
    ...(p === 3 ? [poly([[-1.8, -1.6], [1.2, -1.8], [2, 0.2], [0.2, 1.4], [-1.6, 0.6]], 'given'), ...finger([1.6, -0.8], inward([1.2, -1.8], [2, 0.2]), 'fixed'), ...finger([-1.7, -0.5], inward([-1.6, 0.6], [-1.8, -1.6]), 'fixed')]
      : [...boxOb(2.6, 1.8, 1.6, [-0.4, -1]), ...finger([-1.7, -0.6], [1, 0], 'fixed'), ...finger([1.3, -1.6], [0, 1], 'fixed')]),
    txt([3.6, -2.6], `wrench space ${p}-D`, 'accent', 16), txt([-3.6, -2.6], 'no friction', 'fixed', 15)),
  widget: () => ({ k: 'count', max: 14, start: 0 }),
  truth: ({ p }) => 2 * p,
  reveal: ({ p }) => [truthText([3.6, 1.8], `2 × ${p} = ${2 * p}`, 24)],
  hints: ({ p }) => [
    [box([3.6, -2.6], 2.8, 0.55)],
    [note([3.6, 1.2], `fewest: ${p + 1}`, 16)],
    [note([3.6, 0.6], `more than ${p + 1}`, 16)],
    [note([3.6, 0.0], 'two per dimension', 15)],
  ],
  misconceptions: [
    { test: (v, { p }) => v === p + 1, hint: () => [note([0, -2.6], 'that is the fewest', 15)] },
    { test: (v, { p }) => v === p, hint: () => [note([0, -2.6], 'p never even spans', 15)] },
  ],
});
P.push(spareArrow, dropCount, maxNeeded);

// ═════════════ 4. fingers per contact type ═════════════
const TRI: V2[] = [[-1.65, -0.95], [1.65, -0.95], [0, 1.9]]; // ccw, equilateral
const triEdge = (e: number, t: number): [V2, V2] => { const a = TRI[e]!, b = TRI[(e + 1) % 3]!; return [lerpP(a, b, t), inward(a, b)]; };
type Grip = [number, number, number, number]; // e1, t1, e2, t2
const gripMargin = (g: Grip, half: number) => { const [p1, n1] = triEdge(g[0], g[1]), [p2, n2] = triEdge(g[2], g[3]); return antiMargin(p1, n1, p2, n2, half); };
const GRIP_POOL: Grip[] = [];
for (let e1 = 0; e1 < 3; e1++) for (let e2 = e1 + 1; e2 < 3; e2++) for (const t1 of [0.2, 0.35, 0.5, 0.65, 0.8]) for (const t2 of [0.2, 0.35, 0.5, 0.65, 0.8]) GRIP_POOL.push([e1, t1, e2, t2]);
const gripEls = (g: Grip, half: number, s = 1, L = 0.9, fl = 0.5): El2[] => {
  const [p1, n1] = triEdge(g[0], g[1]), [p2, n2] = triEdge(g[2], g[3]);
  const S = (p: V2) => mulP(p, s);
  return [poly(TRI.map(S), 'given'), coneA(S(p1), n1, half, L), coneA(S(p2), n2, half, L), seg(S(p1), S(p2), 'accent', 2, true),
    ...finger(S(p1), n1, 'fixed', 0.12, fl), ...finger(S(p2), n2, 'fixed', 0.12, fl)];
};
const TT_LEG: V2 = [3.6, -2.0];
const triangleTwo = defineProbe<{ half: number; grips: (Grip | null)[] }, number>({
  id: 'grasp.contacts-needed-table/triangle-two', concept: 'grasp.contacts-needed-table', pattern: 'pick-picture', prompt: 'Which two-finger grip is force-closure?', difficulty: 3,
  generate: (r) => {
    const half = r.pick([20, 25, 35, 40]), bad = r.shuffle(GRIP_POOL.filter((g) => gripMargin(g, half) < -6)).slice(0, 3);
    const good = r.shuffle(GRIP_POOL.filter((g) => gripMargin(g, half) > 3))[0]!;
    const grips: (Grip | null)[] = half > 30 ? [good, bad[0]!, bad[1]!, null] : [bad[0]!, bad[1]!, bad[2]!, null];
    return { half, grips: r.shuffle(grips) };
  },
  scene: ({ half }) => scene2([-5, -3, 5, 3], poly(TRI.map((q) => mulP(q, 1.2)), 'given'),
    poly([[2.7, -2.0], [4.5, -2.0], [4.5, -0.7], [2.7, -0.7]], 'fixed', true, 1), coneA(TT_LEG, [0, 1], half, 1.15), ...finger(TT_LEG, [0, 1], 'fixed', 0.14, 0.45),
    arcE(TT_LEG, 0.85, 90, 90 + half, 'accent', `${half}°`), txt([3.6, -0.4], 'each finger’s cone', 'fixed', 13),
    txt([-3.5, 2.5], `μ = ${n(Math.tan(half * D), 2)}`, 'accent', 22), txt([3.5, 2.5], 'equilateral', 'given', 16), txt([3.5, 2.0], 'two fingers', 'given', 16)),
  widget: ({ half, grips }) => ({ k: 'choice', options: grips.map((g) => (g ? card([-2.8, -1.45, 2.8, 2.0], ...gripEls(g, half, 1, 0.9, 0.35)) : textCard('impossible', 22))) }),
  truth: ({ half, grips }) => grips.findIndex((g) => (half > 30 ? g !== null && gripMargin(g, half) > 0 : g === null)),
  reveal: ({ half, grips }) => {
    const toT = (e: El2): El2 => (e.role === 'accent' ? { ...e, role: 'truth' as Role } : e);
    if (half > 30) { const g = grips.find((q) => q !== null && gripMargin(q, half) > 0)!; return [...gripEls(g, half, 1.2).map(toT), truthText([-3.5, -2.5], 'chord in both', 18)]; }
    const best = GRIP_POOL.reduce((a, q) => (gripMargin(q, half) > gripMargin(a, half) ? q : a));
    return [...gripEls(best, half, 1.2).map(toT), truthText([-3.5, -2.0], `${half}° < 30°`, 22), truthText([-3.5, -2.6], 'best still misses', 16)];
  },
  hints: ({ half }) => [
    [ring(addP(TT_LEG, [0, 0.6]), 0.7)],
    [note([-3.5, 1.6], 'chord inside', 16), note([-3.5, 1.1], 'both cones', 16)],
    [note([-3.5, 0.2], 'sides meet at 60°', 15)],
    [note([-3.5, -0.4], 'best: tilt 30°', 15), note([-3.5, -0.9], `cone: ${half}°`, 15)],
  ],
  misconceptions: [
    { test: (p, { grips }) => grips[p] !== null, hint: () => [note([0, -2.6], 'the chord leaves a cone', 15)] },
    { test: (p, { half, grips }) => grips[p] === null && half > 30, hint: ({ half }) => [note([0, -2.6], `${half}° beats 30°: possible`, 15)] },
  ],
});

// Table 5.3 counts are for holding EVERY shape of a kind, so the worst member decides: with narrow cones an equilateral
// triangle (half-angle < 30°) or a regular tetrahedron (< 19.5°) defeats one finger fewer.
const CT_CASES = [
  { space: false, type: 'frictionless', need: 4, p: 3 },
  { space: false, type: 'with friction', need: 3, p: 3 },
  { space: true, type: 'frictionless', need: 7, p: 6 },
  { space: true, type: 'soft finger', need: 4, p: 6 },
] as const;
type CtShape = 'tri' | 'pent' | 'quad' | 'tet' | 'box' | 'wedge';
const CT_NAME: Record<CtShape, string> = { tri: 'equilateral', pent: 'pentagon', quad: 'quadrilateral', tet: 'regular tetrahedron', box: 'box', wedge: 'wedge' };
const CT_TRI: V2[] = ngonPts(3, 1.5, 90).map((p) => addP(p, [0, 0.3]));
const CT_TET = (() => { const A = ob(-1, -0.577, 0), B = ob(1, -0.577, 0), C = ob(0, 1.155, 0), T = ob(0, 0, 1.633), o: V2 = [0.13, -0.75]; return [A, B, C, T].map((p) => addP(p, o)); })();
const ctShapeEls = (k: CtShape, c: V2): El2[] => {
  const S = (p: V2) => addP(c, p);
  switch (k) {
    case 'tri': return [poly(CT_TRI.map(S), 'given')];
    case 'pent': return [poly(([[-1.2, -0.8], [1.1, -1.0], [1.35, 0.4], [-0.2, 1.2], [-1.3, 0.3]] as V2[]).map((p) => S(mulP(p, 1.15))), 'given')];
    case 'quad': return [poly(([[-1.2, -0.9], [1.2, -0.7], [0.9, 1.0], [-1.0, 0.8]] as V2[]).map((p) => S(mulP(p, 1.15))), 'given')];
    case 'box': return boxOb(1.8, 1.2, 1.3, c);
    case 'wedge': { const P3 = (x: number, y: number, z: number) => S(ob(x, y, z)), [a, b, e] = [1.0, 0.6, 0.7];
      return [poly([P3(-a, -b, -e), P3(a, -b, -e), P3(-a, -b, e)], 'given'), poly([P3(-a, -b, e), P3(a, -b, -e), P3(a, b, -e), P3(-a, b, e)], 'given')]; }
    case 'tet': { const [A, B, C, T] = CT_TET.map(S) as [V2, V2, V2, V2];
      return [poly([A, B, T], 'given'), seg(A, C, 'fixed', 1.2, true), seg(B, C, 'fixed', 1.2, true), seg(C, T, 'fixed', 1.2, true)]; }
  }
};
const CT_X = [-3.3, 0, 3.3], CT_Y = 0.1;
interface CT { c: number; half: number; shapes: CtShape[] }
const ctWorst = (i: CT) => i.shapes.findIndex((k) => k === 'tri' || k === 'tet');
const contactsCount = defineProbe<CT, number>({
  id: 'grasp.contacts-needed-table/count-fingers', concept: 'grasp.contacts-needed-table', pattern: 'count', prompt: 'Fingers that hold every such shape?', difficulty: 2,
  generate: (r) => {
    const c = r.int(0, 3), C = CT_CASES[c]!;
    const half = C.type === 'frictionless' ? 0 : C.space ? r.pick([10, 12, 15]) : r.pick([15, 20, 25]);
    return { c, half, shapes: r.shuffle(C.space ? ['tet', 'box', 'wedge'] : ['tri', 'pent', 'quad'] as CtShape[]) };
  },
  scene: (i) => {
    const C = CT_CASES[i.c]!, fr = C.type !== 'frictionless', w = ctWorst(i), cw: V2 = [CT_X[w]!, CT_Y];
    // the sample finger: on the triangle's bottom edge (pushing up) or on the box's top face (pushing down)
    const bx = i.shapes.indexOf('box'), fp: V2 = C.space ? [CT_X[bx]!, CT_Y + 0.65] : addP(cw, lerpP(CT_TRI[1]!, CT_TRI[2]!, 0.5)), fnn: V2 = C.space ? [0, -1] : [0, 1];
    return scene2([-5, -3, 5, 3],
      txt([0, 2.6], C.space ? 'polyhedra in space' : 'polygons in a plane', 'given', 17),
      ...i.shapes.flatMap((k, j) => [...ctShapeEls(k, [CT_X[j]!, CT_Y]), txt([CT_X[j]!, -1.65], CT_NAME[k], 'fixed', 13)]),
      ...(fr ? [coneA(fp, fnn, i.half, 0.9)] : []), ...finger(fp, fnn, 'fixed', 0.13, 0.6),
      ...(C.type === 'soft finger' ? curl(subP(fp, mulP(fnn, 0.13)), 0.3, -40, 220, 'accent') : []),
      txt([-3.6, -2.55], C.type, 'accent', 16), fr && txt([3.6, -2.55], `cone ${i.half}°`, 'accent', 16));
  },
  widget: () => ({ k: 'count', max: 14, start: 0 }),
  truth: ({ c }) => CT_CASES[c]!.need,
  reveal: (i) => {
    const C = CT_CASES[i.c]!, w = ctWorst(i), cw: V2 = [CT_X[w]!, CT_Y];
    if (C.type === 'frictionless') return [truthText([0, -2.3], `${C.p} + 1 = ${C.need} fingers`, 20), truthText([0, 2.05], 'any shape alike', 15)];
    const grip = C.space ? [] : [0, 1, 2].map((e) => { const [p, nn] = onEdge(CT_TRI, e, 0.5); return truthArrow(addP(cw, subP(p, mulP(nn, 0.7))), addP(cw, p)); });
    return [...grip, circ(cw, 1.55, 'truth', false, true), truthText([0, -2.3], `${C.need} fingers`, 20), truthText(addP(cw, [0, 1.85]), 'worst shape', 15)];
  },
  hints: (i) => {
    const C = CT_CASES[i.c]!, w = ctWorst(i), cw: V2 = [CT_X[w]!, CT_Y];
    if (C.type === 'frictionless') return [
      [box([-3.6, -2.55], 2.4, 0.55)],
      [note([3.4, 2.6], `wrench space ${C.p}-D`, 15)],
      [note([0, -2.3], `at least ${C.p} + 1`, 15)],
      [note([3.4, -2.55], 'one push each', 15)],
    ];
    const [p1, n1] = onEdge(CT_TRI, 0, 0.5), [p2, n2] = onEdge(CT_TRI, 2, 0.5);
    return [
      [ring(cw, 1.55), note(addP(cw, [0, 1.85]), 'worst shape decides', 14)],
      [note([3.4, 2.6], `wrench space ${C.p}-D`, 15)],
      C.space ? [note([0, -2.3], `cone < 19.5°: three slip`, 15)]
        : [coneA(addP(cw, p1), n1, i.half, 0.8, 'hint'), coneA(addP(cw, p2), n2, i.half, 0.8, 'hint'), seg(addP(cw, p1), addP(cw, p2), 'hint', 2, true), note([0, -2.3], 'two: chord leaves', 15)],
      [note([0, -2.8], C.space ? 'one more than 3' : 'one more than 2', 14)],
    ];
  },
  misconceptions: [
    { test: (v, { c }) => CT_CASES[c]!.type !== 'frictionless' && v === 2, hint: ({ c }) => [note([-3.4, 2.6], CT_CASES[c]!.space ? 'fails on the tetrahedron' : 'fails on the triangle', 15)] },
    { test: (v, { c }) => CT_CASES[c]!.type !== 'frictionless' && v === CT_CASES[c]!.p + 1, hint: () => [note([-3.4, 2.6], 'friction lets fewer work', 15)] },
    { test: (v, { c }) => CT_CASES[c]!.type === 'frictionless' && v < CT_CASES[c]!.p + 1, hint: () => [note([-3.4, 2.6], 'one push each: p + 1', 15)] },
    { test: (v, { c }) => CT_CASES[c]!.type === 'frictionless' && CT_CASES[c]!.space && v === 12, hint: () => [note([-3.4, 2.6], 'polyhedra need fewer', 15)] },
  ],
});

const ORDER_SETS: [string, number][][] = [
  [['plane · friction', 3], ['plane · frictionless', 4], ['space · frictionless', 7]],
  [['plane · friction', 3], ['space · soft', 4], ['space · frictionless', 7]],
];
const orderFingers = defineProbe<{ s: number; shown: number[] }, number[]>({
  id: 'grasp.contacts-needed-table/order-types', concept: 'grasp.contacts-needed-table', pattern: 'order-steps', prompt: 'Order by fingers needed, fewest first.', difficulty: 2,
  generate: (r) => ({ s: r.int(0, 1), shown: scramble(r, 3) }),
  scene: () => scene2([-5, -3, 5, 3],
    poly([[-4.4, -0.8], [-2.6, -1.0], [-2.3, 0.4], [-3.9, 0.9]], 'given'), coneA([-3.5, -0.9], [0, 1], 25, 0.9), ...finger([-3.5, -0.9], [0, 1], 'fixed', 0.13, 0.5), txt([-3.4, -2.0], 'friction cone', 'fixed', 14),
    poly([[-0.9, -0.8], [0.9, -1.0], [1.2, 0.4], [-0.4, 0.9]], 'given'), ...finger([0, -0.9], [0, 1], 'fixed', 0.13, 0.5), txt([0, -2.0], 'bare push', 'fixed', 14),
    ...boxOb(1.6, 1.0, 1.0, [3.4, -0.2]), ...finger([3.0, -0.73], [0, 1], 'fixed', 0.13, 0.5), ...curl([3.0, -0.55], 0.3, -40, 220, 'accent'), txt([3.5, -2.0], 'soft pad', 'fixed', 14),
    txt([0, 2.4], 'fingers needed', 'given', 18)),
  widget: ({ s, shown }) => ({ k: 'order', tiles: shown.map((k) => ORDER_SETS[s]![k]![0]) }),
  truth: ({ s, shown }) => shown.map((_, j) => j).sort((a, b) => ORDER_SETS[s]![shown[a]!]![1] - ORDER_SETS[s]![shown[b]!]![1]),
  reveal: ({ s }) => ORDER_SETS[s]!.map(([t, v], k) => truthText([-3 + k * 3, 1.5], `${v}: ${t.split(' · ')[1]}`, 16)),
  hints: () => [
    [ring([-3.5, -0.4], 0.9)],
    [note([0, 1.6], 'friction: fewer', 16)],
    [note([0, 1.1], 'space: more', 16)],
    [note([0, 0.6], 'plane, no friction: 4', 15)],
  ],
  misconceptions: [
    { test: (p, { s, shown }) => ORDER_SETS[s]![shown[p[0]!]!]![1] === 7, hint: () => [note([0, -2.6], 'space without friction: most', 15)] },
  ],
});
// ═════════════ three fingers on the slanted faces of a pyramid: how wide must the cones be to lift it? ═════════════
// Right pyramid on a triangular base; each slanted face meets the base at dihedral δ. A face's inward normal points down
// at 90° − δ below level, so a friction cone lifts only when its half-angle passes 90° − δ (regular tetrahedron: 19.47°).
const TT_Z = 0.3, TT_IN = 0.75;
const pyrGeo = (delta: number) => {
  const h = TT_IN * Math.tan(delta * D), apex: V3 = [0, 0, TT_Z + h];
  const vs: V3[] = [90, 210, 330].map((a) => [2 * TT_IN * Math.cos(a * D), 2 * TT_IN * Math.sin(a * D), TT_Z] as V3);
  const faces = [0, 1, 2].map((k) => {
    const a = vs[k]!, b = vs[(k + 1) % 3]!, c = mul3(add3(add3(a, b), apex), 1 / 3), m = mul3(add3(a, b), 0.5);
    const out = v3n([m[0] * Math.sin(delta * D), m[1] * Math.sin(delta * D), Math.cos(delta * D) * lenP([m[0], m[1]])]);
    return { a, b, c, nIn: mul3(out, -1) };
  });
  return { apex, vs, faces };
};
/** cone of forces (half-angle `half`) at contact c around inward normal nIn, drawn on the finger side */
const cone3 = (c: V3, nIn: V3, half: number, role: Role, L = 0.9): El3[] => {
  const e1 = v3n(cross3v(nIn, Math.abs(nIn[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0])), e2 = cross3v(nIn, e1);
  const rim = Array.from({ length: 25 }, (_, k) => { const t = (2 * PI * k) / 24, d = add3(mul3(nIn, Math.cos(half * D)), add3(mul3(e1, Math.sin(half * D) * Math.cos(t)), mul3(e2, Math.sin(half * D) * Math.sin(t)))); return sub3(c, mul3(d, L)); });
  return [{ k: 'path3', pts: rim, role, width: 2 }, ...[0, 6, 12, 18].map((k): El3 => ({ k: 'segment3', a: c, b: rim[k]!, role, width: 1.5 }))];
};
const TT_DELTAS = [62, 66, 70.53, 74, 78];
const tetraThree = defineProbe<{ delta: number }, number>({
  id: 'grasp.contacts-needed-table/tetra-three', concept: 'grasp.contacts-needed-table', pattern: 'set-value', prompt: 'Set the narrowest cones that still lift it.', difficulty: 3,
  generate: (r) => ({ delta: r.pick(TT_DELTAS) }),
  scene: ({ delta }) => {
    const g = pyrGeo(delta), f0 = g.faces[0]!;
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      ...g.faces.map((f): El3 => ({ k: 'path3', pts: [f.a, f.b, g.apex], closed: true, role: 'given', width: 2.5 })),
      { k: 'path3', pts: g.vs, closed: true, role: 'given', width: 2.5 },
      ...g.faces.flatMap((f): El3[] => [{ k: 'point3', at: f.c, role: 'accent', size: 7 }, { k: 'segment3', a: f.c, b: sub3(f.c, mul3(f.nIn, 0.9)), role: 'fixed', width: 6 }]),
      { k: 'text3', at: add3(mul3(add3(f0.a, f0.b), 0.5), [0, 0.35, -0.2]), text: `δ = ${n(delta, 1)}°`, role: 'accent', size: 15 },
      { k: 'text3', at: [0, 0, TT_Z - 0.35], text: 'bottom: no finger', role: 'fixed', size: 13 },
    ], { distance: 6.4, target: [0, 0, 1.0], yaw: 0.55, pitch: 0.28 });
  },
  widget: () => ({ k: 'value', min: 0, max: 45, step: 0.5, start: 40, display: 'slider' }),
  truth: ({ delta }) => cl(90 - delta),
  tolerance: 1,
  live: ({ delta }, a) => a > 0.4 ? pyrGeo(delta).faces.flatMap((f) => cone3(f.c, f.nIn, a, 'pred')) : [],
  reveal: ({ delta }) => [...pyrGeo(delta).faces.flatMap((f) => cone3(f.c, f.nIn, 90 - delta, 'truth')),
    { k: 'text3', at: [0, 0, TT_Z + TT_IN * Math.tan(delta * D) + 0.45], text: `90° − δ = ${n(90 - delta, 1)}°`, role: 'truth', size: 16 }],
  hints: ({ delta }) => {
    const g = pyrGeo(delta), f = g.faces[0]!, lvl = v3n([f.nIn[0], f.nIn[1], 0]);
    return [
      [ring3([0, 0, TT_Z], 0.5), note3([0, 0, TT_Z - 0.2], 'nothing pushes up')],
      g.faces.map((q): El3 => nudge3(sub3(q.c, mul3(q.nIn, 0.9)), q.c)),
      [nudge3(sub3(f.c, mul3(lvl, 0.9)), f.c, 'level'), note3(add3(f.c, [0, 0, 0.6]), 'cone reaches level')],
      [note3(add3(f.c, [0, 0, 0.95]), 'angle = 90° − δ')],
    ];
  },
  misconceptions: [
    { test: (a) => a < 2, hint: () => [note3([0, 0, 3.2], 'bare tips only push down')] },
    { test: (a, { delta }) => a > 2 && a < 90 - delta - 1.5, hint: () => [note3([0, 0, 3.2], 'cone still points down')] },
  ],
});
P.push(triangleTwo, contactsCount, orderFingers, tetraThree);

// ═════════════ 5. antipodal grasp ═════════════
// A block whose bottom face lies on the number line y = 0 (0…10); finger 1 presses on the
// (possibly tilted) top face at x1; finger 2 goes somewhere on the bottom face.
interface Slab { x1: number; H: number; beta: number; half: number }
const slabTop = (s: Slab, x: number) => s.H + (x - s.x1) * Math.tan(s.beta * D);
const slabN1 = (s: Slab): V2 => [Math.sin(s.beta * D), -Math.cos(s.beta * D)];
const slabRange = (s: Slab): [number, number] => {
  const lo = Math.max(-s.half, s.beta - s.half), hi = Math.min(s.half, s.beta + s.half);
  return [s.x1 + s.H * Math.tan(lo * D), s.x1 + s.H * Math.tan(hi * D)];
};
const genSlab = (r: Rng): Slab => until(r, (rr) => ({ x1: rr.int(7, 13) * 0.5, H: rr.pick([2.5, 3]), beta: rr.pick([-10, -5, 0, 5, 10]), half: rr.pick([15, 20, 25]) }),
  (s) => Math.abs(s.beta) <= 2 * s.half - 15 && slabRange(s)[1] - slabRange(s)[0] > 0.6);
const slabScene = (s: Slab, cone2 = true) => {
  const p1: V2 = [s.x1, s.H], n1 = slabN1(s);
  return scene2([-0.8, -2.2, 10.8, 5.2],
    poly([[0, 0], [10, 0], [10, slabTop(s, 10)], [0, slabTop(s, 0)]], 'given'),
    { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' },
    coneA(p1, n1, s.half, 1.6), ...finger(p1, n1, 'fixed', 0.18, 1.0), pt(p1, 'accent', 'finger 1', 5),
    cone2 && coneA([9.2, 4.0], [0, 1], s.half, 0.8), cone2 && txt([9.2, 3.6], 'cone 2 shape', 'fixed', 13),
    txt([1.6, 4.7], `μ = ${n(Math.tan(s.half * D), 2)}`, 'accent', 20));
};
/** Where a chord from finger 1 lands on the bottom face when it sits at angle a (degrees) from straight down. */
const slabLand = (s: Slab, a: number) => s.x1 + s.H * Math.tan(a * D);
/** The two limits on finger 2's spot: cone 1 (around finger 1's tilted normal) and cone 2 (straight up at finger 2). */
const slabLimits = (s: Slab) => ({ c1: [slabLand(s, s.beta - s.half), slabLand(s, s.beta + s.half)] as [number, number], c2: [slabLand(s, -s.half), slabLand(s, s.half)] as [number, number] });
const slabHints = (s: Slab): [El2[], El2[], El2[], El2[]] => {
  const p1: V2 = [s.x1, s.H], { c1, c2 } = slabLimits(s);
  const lab = (x: number, t: string, dy: number) => note([Math.max(0.4, Math.min(9.6, x)), dy], t, 14);
  return [
    [ring(addP(p1, mulP(slabN1(s), 0.9)), 0.8)],
    [nudge(addP(p1, mulP(slabN1(s), 0.3)), addP(p1, mulP(slabN1(s), 2.0)), 'along cone 1'), note([6.6, 4.7], 'cone 2 opens up', 15)],
    [seg(p1, [c1[0], 0], 'hint', 2.5), seg(p1, [c1[1], 0], 'hint', 2.5), lab(c1[0], 'cone 1', -1.25), lab(c1[1], 'cone 1', -1.25)],
    [seg(p1, [c2[0], 0], 'hint', 2, true), seg(p1, [c2[1], 0], 'hint', 2, true), lab(c2[0], 'cone 2', -1.75), lab(c2[1], 'cone 2', -1.75), note([6.6, 4.2], 'keep both', 15)],
  ];
};
/** Finger 2's cone (opening up) at x on the bottom face, plus the chord to finger 1 (follows the learner's spot). */
const slabLive = (s: Slab, x: number): El2[] => [coneA([x, 0], [0, 1], s.half, 1.4, 'pred'), seg([s.x1, s.H], [x, 0], 'pred', 1.5, true)];
const slideFinger2 = defineProbe<Slab, number>({
  id: 'grasp.antipodal-grasp/slide-finger-2', concept: 'grasp.antipodal-grasp', pattern: 'place-point', prompt: 'Where can finger 2 close the grasp?', difficulty: 2,
  generate: genSlab,
  scene: (s) => slabScene(s),
  widget: (s) => ({ k: 'value', min: 0, max: 10, step: 0.1, start: s.x1 < 5 ? 9.5 : 0.5, display: 'numberline' }),
  truth: (s) => { const [lo, hi] = slabRange(s); return cl(Math.round(((lo + hi) / 2) * 10) / 10); },
  judge: (v, s) => { const [lo, hi] = slabRange(s); const e = v < lo ? lo - v : v > hi ? v - hi : 0; return { ok: v > lo + 0.02 && v < hi - 0.02, err: e }; },
  live: (s, v) => slabLive(s, v),
  reveal: (s) => { const [lo, hi] = slabRange(s), m = (lo + hi) / 2; return [{ k: 'interval', a: lo, b: hi, y: 0, role: 'truth' }, seg([s.x1, s.H], [m, 0], 'truth', 2, true), truthText([m, -1.6], 'both cones', 16)]; },
  hints: slabHints,
  misconceptions: [
    { test: (v, s) => s.beta !== 0 && Math.abs(v - s.x1) < 0.2 && !(v > slabRange(s)[0] && v < slabRange(s)[1]), hint: () => [note([5, 4.7], 'tilted face tilts cone 1', 15)] },
    { test: (v, s) => v < slabRange(s)[0] - 0.5 || v > slabRange(s)[1] + 0.5, hint: () => [note([5, 4.7], 'the chord leaves cone 1', 15)] },
  ],
});
const farEdge = defineProbe<Slab, [number, number]>({
  id: 'grasp.antipodal-grasp/far-edge-stretch', concept: 'grasp.antipodal-grasp', pattern: 'mark-interval', prompt: 'Mark every finger 2 spot that closes.', difficulty: 3,
  generate: genSlab,
  scene: (s) => slabScene(s),
  widget: () => ({ k: 'interval', min: 0, max: 10, step: 0.1 }),
  truth: (s) => { const [lo, hi] = slabRange(s); return [cl(Math.round(lo * 10) / 10), cl(Math.round(hi * 10) / 10)]; },
  tolerance: 0.3,
  live: (s, [a, b]) => [...slabLive(s, a), ...slabLive(s, b)],
  reveal: (s) => {
    const [lo, hi] = slabRange(s), who = (b: number) => (s.beta === 0 ? 'both cones' : b > 0 ? 'cone 1' : 'cone 2');
    return [{ k: 'interval', a: lo, b: hi, y: 0, role: 'truth' }, seg([s.x1, s.H], [lo, 0], 'truth', 1.5, true), seg([s.x1, s.H], [hi, 0], 'truth', 1.5, true),
      truthText([Math.max(0.6, lo - 0.3), -1.5], who(s.beta), 14), truthText([Math.min(9.4, hi + 0.3), -1.95], who(-s.beta), 14)];
  },
  hints: slabHints,
  misconceptions: [
    { test: ([a, b], s) => { const l = s.x1 + s.H * Math.tan((s.beta - s.half) * D), h = s.x1 + s.H * Math.tan((s.beta + s.half) * D); return s.beta !== 0 && Math.abs(a - l) < 0.3 && Math.abs(b - h) < 0.3; }, hint: () => [note([5, 4.7], 'cone 2 must hold too', 15)] },
  ],
});

interface Quad { x1: number; x2: number; beta: number }
const quadP = (q: Quad) => {
  const p1: V2 = [q.x1, 1.5 + q.x1 * Math.tan(q.beta * D)], n1: V2 = [Math.sin(q.beta * D), -Math.cos(q.beta * D)], p2: V2 = [q.x2, -1.5], n2: V2 = [0, 1];
  const d = subP(p2, p1);
  return { p1, n1, p2, n2, a1: angBetween(d, n1), a2: angBetween(mulP(d, -1), n2) };
};
const muStar = (q: Quad) => { const { a1, a2 } = quadP(q); return cl(Math.round(Math.tan(Math.max(a1, a2) * D) * 100) / 100); };
const narrowMu = defineProbe<Quad, number>({
  id: 'grasp.antipodal-grasp/narrow-mu', concept: 'grasp.antipodal-grasp', pattern: 'set-value', prompt: 'Smallest μ that keeps this pinch closed?', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ x1: rr.int(-4, 4) * 0.5, x2: rr.int(-4, 4) * 0.5, beta: rr.pick([-15, -10, -5, 0, 5, 10, 15]) }),
    (q) => { const { a1, a2 } = quadP(q); return Math.max(a1, a2) > 10 && Math.max(a1, a2) < 40 && Math.abs(a1 - a2) > 4; }),
  scene: (q) => {
    const { p1, n1, p2, n2 } = quadP(q), t = Math.tan(q.beta * D);
    return scene2([-4.6, -3, 4.6, 3.2],
      poly([[-3, -1.5], [3, -1.5], [3, 1.5 + 3 * t], [-3, 1.5 - 3 * t]], 'given'),
      seg(p1, addP(p1, mulP(n1, 2)), 'fixed', 1.5, true), seg(p2, addP(p2, mulP(n2, 2)), 'fixed', 1.5, true),
      seg(p1, p2, 'accent', 2.5, true), ...finger(p1, n1, 'fixed'), ...finger(p2, n2, 'fixed'),
      txt([3.7, -2.6], 'normals dashed', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 1.2, step: 0.01, start: 1.2, display: 'slider' }),
  truth: muStar,
  tolerance: 0.035,
  live: (q, m) => { const { p1, n1, p2, n2 } = quadP(q); return m > 0.005 ? [coneMu(p1, n1, m, 2.2, 'pred'), coneMu(p2, n2, m, 2.2, 'pred')] : []; },
  reveal: (q) => {
    const { p1, n1, p2, n2, a1, a2 } = quadP(q), m = muStar(q);
    return [coneMu(p1, n1, m, 2.2, 'truth'), coneMu(p2, n2, m, 2.2, 'truth'), truthText([-3.4, -2.6], `μ = tan ${Math.round(Math.max(a1, a2))}° = ${n(m, 2)}`, 20)];
  },
  hints: (q) => {
    const { p1, n1, p2, n2, a1, a2 } = quadP(q), d = subP(p2, p1);
    const big = a1 > a2 ? p1 : p2;
    const arcAt = (p: V2, nn: V2, dd: V2) => { const a = angOf(nn), b = angOf(dd), lo = Math.min(a, a + wrapD(b - a)), hi = Math.max(a, a + wrapD(b - a)); return arcE(p, 1.5, lo, hi, 'hint'); };
    const side = (p: V2, nn: V2, dd: V2): V2 => addP(p, mulP(unitP(addP(unitP(nn), unitP(dd))), 1.5));
    const labAt = (p: V2, nn: V2, dd: V2, a: number) => { const s = side(p, nn, dd), off = dd[0] * nn[1] - dd[1] * nn[0] > 0 ? 0.55 : -0.55; return note([s[0] + off, s[1]], `${Math.round(a)}°`, 15); };
    return [
      [ring(big, 0.6)],
      [arcAt(p1, n1, d), arcAt(p2, n2, mulP(d, -1)), note([-3.3, 2.7], 'chord vs normal', 15)],
      [labAt(p1, n1, d, a1), labAt(p2, n2, mulP(d, -1), a2), note([-3.3, 2.2], 'wider tilt wins', 15)],
      [note([0.4, 2.7], `μ = tan ${Math.round(Math.max(a1, a2))}°`, 16)],
    ];
  },
  misconceptions: [
    { test: (v, q) => { const { a1, a2 } = quadP(q); return Math.abs(v - Math.tan(Math.min(a1, a2) * D)) < 0.035; }, hint: () => [note([0, 2.7], 'the other cone fails', 15)] },
  ],
});

// A smooth blob whose outline is r(φ) about its centre; fingers sit at polar angles a and b (degrees, on the number line).
interface Blob { p2: number; p3: number; a: number; b: number }
const BL_C: V2 = [180, 125], BL_R = 62, BL_HALF = 5;
const blR = (i: { p2: number; p3: number }, f: number) => BL_R * (1 + 0.15 * Math.cos((2 * f + i.p2) * D) + 0.08 * Math.cos((3 * f + i.p3) * D));
const blRd = (i: { p2: number; p3: number }, f: number) => BL_R * (-0.3 * Math.sin((2 * f + i.p2) * D) - 0.24 * Math.sin((3 * f + i.p3) * D)); // dr/dφ (per radian)
const blP = (i: { p2: number; p3: number }, f: number): V2 => addP(BL_C, mulP(u(f), blR(i, f)));
/** Inward unit normal of the outline at φ. */
const blN = (i: { p2: number; p3: number }, f: number): V2 => { const r = blR(i, f), rd = blRd(i, f), c = Math.cos(f * D), s = Math.sin(f * D); return mulP(unitP([r * c + rd * s, r * s - rd * c]), -1); };
/** How far (degrees) the chord a→b leans off the worse of the two inward normals. */
const blTilt = (i: { p2: number; p3: number }, a: number, b: number) => { const d = subP(blP(i, b), blP(i, a)); return Math.max(angBetween(d, blN(i, a)), angBetween(mulP(d, -1), blN(i, b))); };
const genBlob1 = (r: Rng): Blob => {
  const p2 = r.int(0, 23) * 15, p3 = r.int(0, 23) * 15;
  let best = [0, 180], dmax = 0;
  for (let a = 0; a < 360; a++) for (let b = a + 90; b < Math.min(360, a + 271); b++) { const dd = dst(blP({ p2, p3 }, a), blP({ p2, p3 }, b)); if (dd > dmax) { dmax = dd; best = [a, b]; } }
  return { p2, p3, a: best[0]!, b: best[1]! };
};
// Every smooth body has a second double normal (its narrowest pair), also a valid answer; keep it well away from a quarter-turn shift of the farthest pair.
const genBlob = (r: Rng): Blob => until(r, genBlob1, (i) => (i.b + 90 <= 360 ? blTilt(i, i.a + 90, i.b + 90) : blTilt(i, i.a - 90, i.b - 90)) > 8, 20);
const farthestPair = defineProbe<Blob, [number, number]>({
  id: 'grasp.antipodal-grasp/farthest-pair', concept: 'grasp.antipodal-grasp', pattern: 'mark-interval', prompt: 'Place two fingers that close for any μ.', difficulty: 3,
  generate: genBlob,
  scene: (i) => scene2([-30, -70, 390, 230], { k: 'numberline', from: 0, to: 360, step: 30, role: 'fixed' },
    poly(Array.from({ length: 90 }, (_, k) => blP(i, k * 4)), 'given', true, 2), pt(BL_C, 'fixed', undefined, 3),
    ...[0, 90, 180, 270].map((a) => seg(addP(BL_C, mulP(u(a), 6)), addP(BL_C, mulP(u(a), 14)), 'fixed', 1)),
    ...[0, 90, 180, 270].map((a) => txt(addP(BL_C, mulP(u(a), 98)), `${a}°`, 'fixed', 13)),
    txt([20, 215], `μ = tan ${BL_HALF}°`, 'accent', 18), txt([335, 215], 'smooth body', 'given', 15), txt([180, -45], 'finger angles φ', 'fixed', 14)),
  widget: () => ({ k: 'interval', min: 0, max: 360, step: 1 }),
  truth: (i) => [i.a, i.b],
  judge: ([a, b], i) => { const t = Math.abs(b - a) < 20 ? 90 : blTilt(i, a, b); return { ok: t < BL_HALF, err: t }; },
  live: (i, [a, b]) => {
    if (Math.abs(b - a) < 2) return [pt(blP(i, a), 'pred', undefined, 6)];
    const pa = blP(i, a), pb = blP(i, b);
    return [seg(pa, pb, 'pred', 1.5, true), seg(pa, addP(pa, mulP(blN(i, a), 40)), 'pred', 2.5), seg(pb, addP(pb, mulP(blN(i, b), 40)), 'pred', 2.5),
      pt(pa, 'pred', undefined, 6), pt(pb, 'pred', undefined, 6)];
  },
  reveal: (i) => {
    const pa = blP(i, i.a), pb = blP(i, i.b);
    return [seg(pa, pb, 'truth', 3), seg(subP(pa, mulP(blN(i, i.a), 25)), pa, 'truth', 2, true), seg(subP(pb, mulP(blN(i, i.b), 25)), pb, 'truth', 2, true),
      { k: 'interval', a: i.a, b: i.b, y: 0, role: 'truth' }, truthText([335, 185], 'farthest pair', 16)];
  },
  hints: (i) => [
    [ring(BL_C, 30), note([335, 185], 'cones nearly lines', 14)],
    [nudge(BL_C, addP(BL_C, mulP(u(i.a), 55)), 'stretch apart'), nudge(BL_C, addP(BL_C, mulP(u(i.b), 55)))],
    [arcE(BL_C, 88, i.a - 15, i.a + 15, 'hint'), arcE(BL_C, 88, i.b - 15, i.b + 15, 'hint'), bracket(Math.max(0, i.a - 15), i.a + 15), bracket(i.b - 15, Math.min(360, i.b + 15))],
    [note([335, 160], 'farthest apart:', 14), note([335, 140], 'normals on chord', 14)],
  ],
  misconceptions: [
    { test: ([a, b], i) => Math.abs(b - a - 180) <= 4 && blTilt(i, a, b) >= BL_HALF, hint: () => [note([180, 212], 'centre line isn’t enough', 15)] },
    { test: ([a, b], i) => Math.abs(b - a) < 120 && blTilt(i, a, b) >= BL_HALF, hint: () => [note([180, 212], 'go to opposite sides', 15)] },
  ],
});
P.push(slideFinger2, farEdge, narrowMu, farthestPair);

// ═════════════ 6. antipodal test as inequalities ═════════════
interface Ineq { x1: number; x2: number; beta: number; half: number }
const ineqGeo = (q: Ineq) => {
  const { p1, n1, p2, n2 } = quadP(q), mu = Math.tan(q.half * D), d = subP(p2, p1), dn = unitP(d);
  const e1p = addP(n1, mulP(perpP(n1), mu)), e1m = subP(n1, mulP(perpP(n1), mu)), e2p = addP(n2, mulP(perpP(n2), mu)), e2m = subP(n2, mulP(perpP(n2), mu));
  const md = mulP(dn, -1);
  // the four signs: e1− × d, d × e1+, e2− × (−d), (−d) × e2+  (all > 0 ⇔ closed)
  const vals = [cr2(unitP(e1m), dn), cr2(dn, unitP(e1p)), cr2(unitP(e2m), md), cr2(md, unitP(e2p))];
  return { p1, n1, p2, n2, d, e1p, e1m, e2p, e2m, vals };
};
const INEQ_TXT = ['e_1^− × d', 'd × e_1^+', 'e_2^− × (−d)', '(−d) × e_2^+'];
/** A label spot beside the middle of segment a→b, `off` to its left. */
const midOff = (a: V2, b: V2, off: number): V2 => addP(lerpP(a, b, 0.5), mulP(perpP(unitP(subP(b, a))), off));
const ineqScene = (q: Ineq, cones = false) => {
  const g = ineqGeo(q), t = Math.tan(q.beta * D), L = 1.5;
  return scene2([-4.6, -3, 4.6, 3.2],
    poly([[-3, -1.5], [3, -1.5], [3, 1.5 + 3 * t], [-3, 1.5 - 3 * t]], 'given'),
    cones && coneA(g.p1, g.n1, q.half, 1.5), cones && coneA(g.p2, g.n2, q.half, 1.5),
    ...finger(g.p1, g.n1, 'fixed', 0.15, 0.7), ...finger(g.p2, g.n2, 'fixed', 0.15, 0.7),
    !cones && arr(g.p1, addP(g.p1, mulP(unitP(g.e1p), L)), 'fixed', 'e_1^+', 2), !cones && arr(g.p1, addP(g.p1, mulP(unitP(g.e1m), L)), 'fixed', 'e_1^−', 2),
    !cones && arr(g.p2, addP(g.p2, mulP(unitP(g.e2p), L)), 'fixed', 'e_2^+', 2), !cones && arr(g.p2, addP(g.p2, mulP(unitP(g.e2m), L)), 'fixed', 'e_2^−', 2),
    arr(g.p1, g.p2, 'accent', undefined, 2.5), txt(midOff(g.p1, g.p2, 0.32), 'd', 'accent', 16), pt(g.p1, 'given', 'p_1', 5), pt(g.p2, 'given', 'p_2', 5),
    txt([3.6, 2.8], `μ = ${n(Math.tan(q.half * D), 2)}`, 'accent', 18));
};
const INEQ_ALL: Ineq[] = [];
for (let x1 = -2.5; x1 <= 2.5; x1 += 0.5) for (let x2 = -2.5; x2 <= 2.5; x2 += 0.5) for (const beta of [-15, -10, -5, 0, 5, 10, 15]) for (const half of [15, 20, 25, 30]) INEQ_ALL.push({ x1, x2, beta, half });
const INEQ_OK = INEQ_ALL.filter((q) => ineqGeo(q).vals.every((x) => Math.abs(x) > 0.1));
const INEQ_CLOSED = INEQ_OK.filter((q) => ineqGeo(q).vals.every((x) => x > 0));
const INEQ_OPEN = INEQ_OK.filter((q) => ineqGeo(q).vals.some((x) => x < 0));
const INEQ_ONE = INEQ_OK.filter((q) => { const v = ineqGeo(q).vals; return v.filter((x) => x < 0).length === 1 && Math.min(...v) < -0.15; });
const crossSigns = defineProbe<{ q: Ineq; order: number[] }, number[]>({
  id: 'grasp.antipodal-inequalities/cross-signs', concept: 'grasp.antipodal-inequalities', pattern: 'pick-picture', prompt: 'Pick every cross product that is positive.', difficulty: 3,
  generate: (r) => ({ q: r.pick(r() < 0.35 ? INEQ_CLOSED : INEQ_OPEN), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ q }) => ineqScene(q),
  widget: ({ order }) => ({ k: 'pick', options: order.map((k) => textCard(INEQ_TXT[k]!, 22)) }),
  truth: ({ q, order }) => order.map((k, i) => (ineqGeo(q).vals[k]! > 0 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ q }) => {
    const g = ineqGeo(q), md = mulP(g.d, -1);
    // each product a × b drawn as the turn from a to b: counter-clockwise (+) or clockwise (−)
    const turns: [V2, V2, V2, number][] = [[g.p1, g.e1m, g.d, 0.75], [g.p1, g.d, g.e1p, 1.15], [g.p2, g.e2m, md, 0.75], [g.p2, md, g.e2p, 1.15]];
    return [
      truthText([-3.3, 2.8], g.vals.every((x) => x > 0) ? 'all +: closed' : 'some −: not closed', 18),
      truthArrow(g.p1, g.p2), arr(g.p2, subP(g.p2, mulP(unitP(g.d), 1.5)), 'truth', undefined, 2),
      ...turns.flatMap(([c, a, b, r], k): El2[] => {
        const a0 = angOf(a), a1 = a0 + wrapD(angOf(b) - a0);
        return [...curl(c, r, a0, a1, 'truth'), truthText(addP(c, mulP(u((a0 + a1) / 2), r + (k % 2 ? 0.75 : 0.55))), g.vals[k]! > 0 ? '+' : '−', 18)];
      }),
    ];
  },
  hints: ({ q }) => {
    const g = ineqGeo(q), m2 = subP(g.p2, mulP(unitP(g.d), 1.5));
    return [
      [ring(lerpP(g.p1, g.p2, 0.5), 0.5)],
      [note([-3.2, 2.8], 'a × b > 0:', 15), note([-3.2, 2.35], 'b turns ccw', 15)],
      [...curl(g.p1, 0.8, angOf(g.e1m), angOf(g.e1m) + 30, 'hint')],
      [arr(g.p2, m2, 'hint', undefined, 2.5), note(midOff(g.p2, m2, 0.32), '−d', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { q, order }) => p.some((i) => ineqGeo(q).vals[order[i]!]! < 0), hint: () => [note([0, -2.6], 'second arrow turns clockwise there', 15)] },
    { test: (p, { q, order }) => order.some((k, i) => ineqGeo(q).vals[k]! > 0 && !p.includes(i)), hint: () => [note([0, -2.6], 'another one turns ccw', 15)] },
  ],
});

const EDGE_NAMES = ['e_1^−', 'e_1^+', 'e_2^−', 'e_2^+'];
const whichEdge = defineProbe<{ q: Ineq; order: number[] }, number>({
  id: 'grasp.antipodal-inequalities/crossed-edge', concept: 'grasp.antipodal-inequalities', pattern: 'pick-picture', prompt: 'Which cone edge did the chord cross?', difficulty: 3,
  generate: (r) => ({ q: r.pick(INEQ_ONE), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ q }) => ineqScene(q, true),
  widget: ({ q, order }) => ({ k: 'choice', options: order.map((k) => {
    const g = ineqGeo(q), at = k < 2 ? g.p1 : g.p2, e = [g.e1m, g.e1p, g.e2m, g.e2p][k]!, t = Math.tan(q.beta * D), s = 0.55;
    const S = (p: V2) => mulP(p, s);
    return card([-2.3, -1.4, 2.3, 1.5], poly(([[-3, -1.5], [3, -1.5], [3, 1.5 + 3 * t], [-3, 1.5 - 3 * t]] as V2[]).map(S), 'given', true, 1.5),
      seg(S(g.p1), S(g.p2), 'fixed', 1.5, true), arr(S(at), S(addP(at, mulP(unitP(e), 1.6))), 'accent', EDGE_NAMES[k], 3));
  }) }),
  truth: ({ q, order }) => order.indexOf(ineqGeo(q).vals.findIndex((x) => x < 0)),
  reveal: ({ q }) => { const g = ineqGeo(q), k = g.vals.findIndex((x) => x < 0), at = k < 2 ? g.p1 : g.p2, e = [g.e1m, g.e1p, g.e2m, g.e2p][k]!; return [truthArrow(at, addP(at, mulP(unitP(e), 1.8)), EDGE_NAMES[k])]; },
  hints: ({ q }) => {
    const g = ineqGeo(q), k = g.vals.findIndex((x) => x < 0), at = k < 2 ? g.p1 : g.p2;
    return [
      [ring(g.p1, 0.7), ring(g.p2, 0.7)],
      [note([-3.3, 2.8], 'which cone misses?', 15)],
      [ring(at, 0.9), note([-3.3, 2.3], k < 2 ? 'finger 1 side' : 'finger 2 side', 15)],
      [arr(at, addP(at, mulP(unitP(k < 2 ? g.d : mulP(g.d, -1)), 1.6)), 'hint', k < 2 ? 'd' : '−d', 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, { q, order }) => { const k = ineqGeo(q).vals.findIndex((x) => x < 0); return (order[p]! < 2) !== (k < 2); }, hint: () => [note([0, -2.6], 'that cone holds the chord', 15)] },
    { test: (p, { q, order }) => { const k = ineqGeo(q).vals.findIndex((x) => x < 0); return (order[p]! < 2) === (k < 2) && order[p] !== k; }, hint: () => [note([0, -2.6], 'other side of that cone', 15)] },
  ],
});

const NP_L = 1.8;
const drawNperp = defineProbe<{ c: V2; a: number }, V2>({
  id: 'grasp.antipodal-inequalities/draw-n-perp', concept: 'grasp.antipodal-inequalities', pattern: 'place-vector', prompt: 'Draw n⊥, n turned a quarter turn.', difficulty: 1,
  generate: (r) => ({ c: [r.int(-1, 1), r.int(-1, 1)], a: r.int(0, 23) * 15 }),
  scene: ({ c, a }) => scene2([-4.5, -3.2, 4.5, 3.2], grid(1),
    seg(addP(c, mulP(u(a + 90), 2.6)), addP(c, mulP(u(a - 90), 2.6)), 'fixed', 2, true),
    arr(c, addP(c, mulP(u(a), NP_L)), 'accent', 'n', 3), pt(c, 'given', undefined, 6), txt([-3.4, 2.8], 'turn ccw', 'given', 16)),
  widget: ({ c, a }) => ({ k: 'vector', from: c, start: addP(c, mulP(u(a - 45), 1)), snap: 0.1 }),
  truth: ({ c, a }) => clP(addP(c, mulP(u(a + 90), NP_L))),
  tolerance: 0.3,
  reveal: ({ c, a }) => [truthArrow(c, addP(c, mulP(u(a + 90), NP_L)), 'n^⊥'), ...curl(c, 0.9, a, a + 90, 'truth')],
  hints: ({ c, a }) => [
    [ring(addP(c, mulP(u(a), NP_L)), 0.4)],
    [...curl(c, 1.1, a, a + 35, 'hint'), note([3.4, 2.8], 'ccw = left turn', 15)],
    [ring(addP(c, mulP(u(a + 90), NP_L)), 0.35), ring(addP(c, mulP(u(a - 90), NP_L)), 0.35), note([3.4, 2.3], 'one of these', 15)],
    [note([3.4, 1.8], 'same length', 15), note([3.4, 1.3], 'left of n', 15)],
  ],
  misconceptions: [
    { test: (p, { c, a }) => dst(p, addP(c, mulP(u(a - 90), NP_L))) < 0.4, hint: () => [note([0, -2.85], 'counter-clockwise, not clockwise', 15)] },
    { test: (p, { c, a }) => dst(p, addP(c, mulP(u(a + 90), 0.9))) < 0.3 || dst(p, addP(c, mulP(u(a + 90), 2.7))) < 0.3, hint: () => [note([0, -2.85], 'keep n’s length', 15)] },
  ],
});
P.push(crossSigns, whichEdge, drawNperp);

// ═════════════ 7. map of force-closure grasps ═════════════
type HP = [number, number, number]; // a·s1 + b·s2 + c ≥ 0
/** Half-planes in (s1, s2) ∈ [0,1]² for a two-finger grasp on edges A1→B1 and A2→B2 with given normals. */
const closureHPs = (A1: V2, B1: V2, n1: V2, A2: V2, B2: V2, n2: V2, half: number, which: 'both' | 'c1' | 'c2' = 'both'): HP[] => {
  const mu = Math.tan(half * D);
  const e1p = addP(n1, mulP(perpP(n1), mu)), e1m = subP(n1, mulP(perpP(n1), mu)), e2p = addP(n2, mulP(perpP(n2), mu)), e2m = subP(n2, mulP(perpP(n2), mu));
  const E1 = subP(B1, A1), E2 = subP(B2, A2), A = subP(A2, A1);
  // cr2(e, d) with d = A + s2 E2 − s1 E1
  const f = (e: V2, sg: number): HP => [-sg * cr2(e, E1), sg * cr2(e, E2), sg * cr2(e, A)];
  // −d = −A − s2 E2 + s1 E1
  const g = (e: V2, sg: number): HP => [sg * cr2(e, E1), -sg * cr2(e, E2), -sg * cr2(e, A)];
  const c1 = [f(e1m, 1), f(e1p, -1)], c2 = [g(e2m, 1), g(e2p, -1)];
  return which === 'c1' ? c1 : which === 'c2' ? c2 : [...c1, ...c2];
};
const regionPoly = (hps: HP[]): V2[] => hps.reduce<V2[]>((ps, [a, b, c]) => (ps.length ? clipHalf(ps, a, b, c) : ps), [[0, 0], [1, 0], [1, 1], [0, 1]]);
const inHPs = (hps: HP[], s: V2, m = 0) => hps.every(([a, b, c]) => a * s[0] + b * s[1] + c > m * (Math.abs(a) + Math.abs(b)));
const symDiff = (A: HP[], B: HP[]) => { let k = 0; for (let i = 0; i < 20; i++) for (let j = 0; j < 20; j++) { const s: V2 = [(i + 0.5) / 20, (j + 0.5) / 20]; if (inHPs(A, s) !== inHPs(B, s)) k++; } return k / 400; };
const TRI2: V2[] = TRI.map((p) => mulP(p, 1.15));
const triPair = (pair: number) => { const e1 = pair, e2 = (pair + 1) % 3; const A1 = TRI2[e1]!, B1 = TRI2[(e1 + 1) % 3]!, A2 = TRI2[e2]!, B2 = TRI2[(e2 + 1) % 3]!; return { A1, B1, n1: inward(A1, B1), A2, B2, n2: inward(A2, B2) }; };
const pairHPs = (pair: number, half: number, which: 'both' | 'c1' | 'c2' = 'both') => { const t = triPair(pair); return closureHPs(t.A1, t.B1, t.n1, t.A2, t.B2, t.n2, half, which); };
const mirrorHPs = (hps: HP[]): HP[] => hps.map(([a, b, c]) => [-a, b, c + a]);
/** The (s1, s2) map drawn as a square at `o` with side `S`. */
const mapEls = (o: V2, S: number, labels = true): El2[] => [
  poly([o, addP(o, [S, 0]), addP(o, [S, S]), addP(o, [0, S])], 'fixed', false, 1.5),
  ...(labels ? [txt(addP(o, [S / 2, -0.35]), 's_1 on E_1', 'fixed', 13), txt(addP(o, [-0.45, S / 2]), 's_2', 'fixed', 15), txt(addP(o, [0, -0.3]), '0', 'fixed', 12), txt(addP(o, [S, -0.3]), '1', 'fixed', 12), txt(addP(o, [-0.25, S]), '1', 'fixed', 12)] : []),
];
const toMap = (o: V2, S: number, s: V2): V2 => addP(o, mulP(s, S));
const regionEl2 = (o: V2, S: number, hps: HP[], role: Role = 'accent'): El2 | null => { const pg = regionPoly(hps); return pg.length >= 3 ? poly(pg.map((s) => toMap(o, S, s)), role, true, 1.5) : null; };
const triPairEls = (pair: number, half: number, s = 1, off: V2 = [0, 0]): El2[] => {
  const t = triPair(pair), S = (p: V2) => addP(off, mulP(p, s));
  return [poly(TRI2.map(S), 'given'), seg(S(t.A1), S(t.B1), 'accent', 4), seg(S(t.A2), S(t.B2), 'accent', 4),
    txt(S(addP(lerpP(t.A1, t.B1, 0.5), mulP(t.n1, -0.45))), 'E_1', 'accent', 15), txt(S(addP(lerpP(t.A2, t.B2, 0.5), mulP(t.n2, -0.45))), 'E_2', 'accent', 15),
    pt(S(t.A1), 'fixed', undefined, 4), pt(S(t.A2), 'fixed', undefined, 4),
    txt(S(addP(t.A1, mulP(t.n1, -0.35))), '0', 'fixed', 12), txt(S(addP(t.A2, mulP(t.n2, -0.35))), '0', 'fixed', 12)];
};
type MapK = 'both' | 'c1' | 'c2' | 'mirror' | 'narrow' | 'wide';
// Parts for the closure maps: an edge pair meeting at 60° (equilateral), 40° (narrow isosceles) or 90°, or two parallel sides.
type FcK = 'equi' | 'iso40' | 'right90' | 'rect';
const FC_PARTS: Record<FcK, { pts: V2[]; e1: number; e2: number }> = {
  equi: { pts: TRI2, e1: 0, e2: 1 },
  iso40: { pts: [[-1.2, -1.2], [1.2, -1.2], [0, 2.1]], e1: 1, e2: 2 },
  right90: { pts: [[-1.6, -1.0], [1.6, -1.0], [0, 0.6]], e1: 1, e2: 2 },
  rect: { pts: [[-1.8, -1.1], [1.8, -1.1], [1.8, 1.1], [-1.8, 1.1]], e1: 0, e2: 2 },
};
const fcPair = (k: FcK) => {
  const P0 = FC_PARTS[k], m = P0.pts.length, A1 = P0.pts[P0.e1]!, B1 = P0.pts[(P0.e1 + 1) % m]!, A2 = P0.pts[P0.e2]!, B2 = P0.pts[(P0.e2 + 1) % m]!;
  return { pts: P0.pts, A1, B1, n1: inward(A1, B1), A2, B2, n2: inward(A2, B2) };
};
const fcHPs = (k: FcK, half: number, which: 'both' | 'c1' | 'c2' = 'both') => { const t = fcPair(k); return closureHPs(t.A1, t.B1, t.n1, t.A2, t.B2, t.n2, half, which); };
const FC_OFF: V2 = [-2.4, -0.3];
const fcPartEls = (k: FcK, off: V2 = FC_OFF): El2[] => {
  const t = fcPair(k), S = (p: V2) => addP(off, p);
  return [poly(t.pts.map(S), 'given'), seg(S(t.A1), S(t.B1), 'accent', 4), seg(S(t.A2), S(t.B2), 'accent', 4),
    txt(S(addP(lerpP(t.A1, t.B1, 0.5), mulP(t.n1, -0.45))), 'E_1', 'accent', 15), txt(S(addP(lerpP(t.A2, t.B2, 0.5), mulP(t.n2, -0.45))), 'E_2', 'accent', 15),
    pt(S(t.A1), 'fixed', undefined, 4), pt(S(t.A2), 'fixed', undefined, 4),
    txt(S(addP(t.A1, mulP(t.n1, -0.35))), '0', 'fixed', 12), txt(S(addP(t.A2, mulP(t.n2, -0.35))), '0', 'fixed', 12)];
};
/** Zero line k (0: e₁⁻, 1: e₁⁺, 2: e₂⁻, 3: e₂⁺) drawn on the map at o with side S. */
const zeroLineEl = (hp: HP, o: V2, S: number, role: Role, label?: string, at = 0.5): El2[] => {
  const L = lineInSquare(hp);
  if (!L) return [];
  const a = toMap(o, S, L[0]), b = toMap(o, S, L[1]);
  return [seg(a, b, role, 2), ...(label ? [txt(addP(lerpP(a, b, at), mulP(perpP(unitP(subP(b, a))), 0.3)), label, role, 12)] : [])];
};
const ZL_ROLES: Role[] = ['y', 'accent', 'given', 'fixed'];
interface PR { kind: FcK; half: number; ks: MapK[] }
const prHPs = (i: PR, k: MapK) => (k === 'mirror' ? mirrorHPs(fcHPs(i.kind, i.half)) : k === 'narrow' ? fcHPs(i.kind, i.half / 2) : k === 'wide' ? fcHPs(i.kind, Math.min(80, i.half * 1.5)) : fcHPs(i.kind, i.half, k));
const paintRegion = defineProbe<PR, number>({
  id: 'grasp.force-closure-region/pick-region', concept: 'grasp.force-closure-region', pattern: 'pick-picture', prompt: 'Which shaded map shows the closing pairs?', difficulty: 3,
  generate: (r) => until(r, (rr) => {
    const kind = rr.pick(['equi', 'iso40', 'right90', 'rect'] as FcK[]);
    return { kind, half: kind === 'right90' ? rr.pick([50, 55, 60]) : rr.pick([35, 40, 45, 50, 55, 60]), ks: rr.shuffle((kind === 'rect' ? ['both', 'mirror', 'narrow', 'wide'] : ['both', 'c1', 'c2', 'mirror']) as MapK[]) };
  }, (i) => areaOf(regionPoly(fcHPs(i.kind, i.half))) > 0.03 && i.ks.every((k) => k === 'both' || symDiff(fcHPs(i.kind, i.half), prHPs(i, k)) > 0.05)),
  scene: (i) => {
    const t = fcPair(i.kind), p1 = addP(FC_OFF, lerpP(t.A1, t.B1, 0.3)), p2 = addP(FC_OFF, lerpP(t.A2, t.B2, 0.7));
    return scene2([-5, -3, 5, 3], ...fcPartEls(i.kind), coneA(p1, t.n1, i.half, 0.6), coneA(p2, t.n2, i.half, 0.6),
      txt([-2.4, 2.7], `μ = ${n(Math.tan(i.half * D), 2)}`, 'accent', 20), ...mapEls([1.3, -1.7], 3), txt([2.8, 2.0], 'closing (s_1, s_2)?', 'given', 15));
  },
  widget: (i) => ({ k: 'choice', options: i.ks.map((k) => card([-0.3, -0.35, 1.15, 1.1], regionEl2([0, 0], 1, prHPs(i, k), 'given'), ...mapEls([0, 0], 1, false), txt([0.5, -0.2], 's_1', 'fixed', 13), txt([-0.18, 0.5], 's_2', 'fixed', 13))) }),
  truth: ({ ks }) => ks.indexOf('both'),
  reveal: (i) => [regionEl2([1.3, -1.7], 3, fcHPs(i.kind, i.half), 'truth')!, ...fcHPs(i.kind, i.half).flatMap((hp, k) => zeroLineEl(hp, [1.3, -1.7], 3, ZL_ROLES[k]!, INEQ_TXT[k], [0.2, 0.8, 0.35, 0.65][k])),
    truthText([2.8, -2.55], 'inside all four', 15)],
  hints: (i) => {
    const good = centroid(regionPoly(fcHPs(i.kind, i.half))), o: V2 = [1.3, -1.7];
    return [
      [ring(toMap(o, 3, [0.5, 0.5]), 1.6)],
      [mark(toMap(o, 3, good), 'closes')],
      [note([-2.4, -2.6], 'both cones count', 15)],
      [regionEl2(o, 3, fcHPs(i.kind, i.half, 'c1'), 'hint') ?? note([2.8, -2.5], 'cone 1 only', 14), note([2.8, -2.5], 'cone 1 only', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ks }) => ks[p] === 'c1' || ks[p] === 'c2', hint: () => [note([0, 2.7], 'that checks one cone only', 15)] },
    { test: (p, { ks }) => ks[p] === 'mirror', hint: () => [note([0, 2.7], 's₁ runs from E₁’s 0 end', 15)] },
    { test: (p, { ks }) => ks[p] === 'narrow' || ks[p] === 'wide', hint: () => [note([0, 2.7], 'check the cone width', 15)] },
  ],
});

// Draw one zero line of the map: where the chord lies exactly along one cone edge. The anchor is where it enters the square.
interface ZL { kind: FcK; half: number; k: number }
const ZL_O: V2 = [1.3, -1.7], ZL_S = 3;
const zlGeo = (i: ZL) => {
  const hp = fcHPs(i.kind, i.half)[i.k]!, L = lineInSquare(hp)!, t = fcPair(i.kind), mu = Math.tan(i.half * D);
  const n0 = i.k < 2 ? t.n1 : t.n2, e = i.k % 2 === 0 ? subP(n0, mulP(perpP(n0), mu)) : addP(n0, mulP(perpP(n0), mu));
  return { hp, a: L[0], b: L[1], t, e: unitP(e) };
};
const zlS = (p: V2): V2 => [Math.max(0, Math.min(1, (p[0] - ZL_O[0]) / ZL_S)), Math.max(0, Math.min(1, (p[1] - ZL_O[1]) / ZL_S))];
const ZL_NAME = ['e_1^−', 'e_1^+', 'e_2^−', 'e_2^+'];
const zeroLine = defineProbe<ZL, V2>({
  id: 'grasp.force-closure-region/zero-line', concept: 'grasp.force-closure-region', pattern: 'place-point', prompt: 'Where does this zero line leave the map?', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ kind: rr.pick(['equi', 'iso40', 'rect'] as FcK[]), half: rr.pick([20, 25, 30, 35, 40]), k: rr.int(0, 3) }), (i) => {
    const L = lineInSquare(fcHPs(i.kind, i.half)[i.k]!);
    return !!L && dst(L[0], L[1]) > 0.5;
  }),
  scene: (i) => {
    const g = zlGeo(i), at = addP(FC_OFF, i.k < 2 ? lerpP(g.t.A1, g.t.B1, 0.5) : lerpP(g.t.A2, g.t.B2, 0.5)), nn = i.k < 2 ? g.t.n1 : g.t.n2;
    return scene2([-5, -3, 5, 3], ...fcPartEls(i.kind), coneA(at, nn, i.half, 0.9),
      arr(at, addP(at, mulP(g.e, 1.4)), 'accent', ZL_NAME[i.k], 2.5),
      txt([-2.4, 2.7], `μ = ${n(Math.tan(i.half * D), 2)}`, 'accent', 20), ...mapEls(ZL_O, ZL_S), pt(toMap(ZL_O, ZL_S, g.a), 'accent', undefined, 7),
      txt([2.8, 2.0], 'chord ∥ edge', 'given', 15));
  },
  widget: (i) => {
    const g = zlGeo(i), A = toMap(ZL_O, ZL_S, g.a), B = toMap(ZL_O, ZL_S, g.b), off = (q: V2) => Math.abs(cr2(unitP(subP(B, A)), subP(q, A)));
    const cands = ([[0.5, 0.5], [0.2, 0.8], [0.8, 0.2], [0.2, 0.2], [0.8, 0.8]] as V2[]).map((s) => toMap(ZL_O, ZL_S, s)).filter((q) => dst(q, A) > 0.8);
    return { k: 'point', start: clP(cands.reduce((a, q) => (off(q) > off(a) ? q : a))), snap: 0.05, through: A };
  },
  truth: (i) => { const g = zlGeo(i); return clP(toMap(ZL_O, ZL_S, g.b)); },
  tolerance: 0.25,
  live: (i, p) => {
    const g = zlGeo(i), s = zlS(p), p1 = addP(FC_OFF, lerpP(g.t.A1, g.t.B1, s[0])), p2 = addP(FC_OFF, lerpP(g.t.A2, g.t.B2, s[1]));
    const at = i.k < 2 ? p1 : p2, far = i.k < 2 ? p2 : p1;
    return [pt(p1, 'pred', undefined, 6), pt(p2, 'pred', undefined, 6), seg(at, addP(at, mulP(subP(far, at), 1.25)), 'pred', 1.5, true), seg(at, addP(at, mulP(g.e, 2.5)), 'pred', 1.5)];
  },
  reveal: (i) => {
    const g = zlGeo(i), mid = lerpP(g.a, g.b, 0.5), p1 = addP(FC_OFF, lerpP(g.t.A1, g.t.B1, mid[0])), p2 = addP(FC_OFF, lerpP(g.t.A2, g.t.B2, mid[1]));
    return [...zeroLineEl(g.hp, ZL_O, ZL_S, 'truth'), truthPoint(toMap(ZL_O, ZL_S, mid)), seg(p1, p2, 'truth', 2, true), pt(p1, 'truth', undefined, 6), pt(p2, 'truth', undefined, 6),
      truthText([2.8, -2.55], 'chord along edge', 15)];
  },
  hints: (i) => {
    const g = zlGeo(i), at = addP(FC_OFF, i.k < 2 ? lerpP(g.t.A1, g.t.B1, 0.5) : lerpP(g.t.A2, g.t.B2, 0.5));
    return [
      [ring(addP(at, mulP(g.e, 0.8)), 0.5)],
      [note([2.8, 2.5], 'cross product = 0', 14)],
      [ring(toMap(ZL_O, ZL_S, g.a), 0.3), note([-2.4, -2.6], 'watch dashed chord', 14)],
      [mark(toMap(ZL_O, ZL_S, lerpP(g.a, g.b, 0.5)))],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const o = fcHPs(i.kind, i.half)[i.k % 2 === 0 ? i.k + 1 : i.k - 1]!, L = lineInSquare(o); if (!L) return false; const A = toMap(ZL_O, ZL_S, L[0]), B = toMap(ZL_O, ZL_S, L[1]); return Math.abs(cr2(unitP(subP(B, A)), subP(p, A))) / ZL_S < 0.04; }, hint: () => [note([0, 2.7], 'the other cone edge', 15)] },
  ],
});

const circleBand = defineProbe<{ half: number }, [number, number]>({
  id: 'grasp.force-closure-region/circle-band', concept: 'grasp.force-closure-region', pattern: 'mark-interval', prompt: 'Which finger 2 angles close the pinch?', difficulty: 3,
  generate: (r) => ({ half: r.pick([10, 15, 20, 25, 30, 35]) }),
  scene: ({ half }) => {
    const c: V2 = [180, 125], R = 70, p1 = addP(c, [R, 0]);
    return scene2([-30, -70, 390, 230], { k: 'numberline', from: 0, to: 360, step: 30, role: 'fixed' },
      circ(c, R, 'given', true), coneA(p1, [-1, 0], half, 45), ...finger(p1, [-1, 0], 'fixed', 9, 40), pt(p1, 'accent', undefined, 5), txt(addP(c, [R + 45, 22]), 'finger 1', 'accent', 14),
      ...[90, 180, 270].map((a) => txt(addP(c, mulP(u(a), R + 16)), `${a}°`, 'fixed', 13)), txt(addP(c, [R + 14, -16]), '0°', 'fixed', 13),
      txt([20, 215], `μ = ${n(Math.tan(half * D), 2)}`, 'accent', 20), txt([330, 215], 'finger 2 at φ', 'given', 15), txt([180, -45], 'φ of finger 2', 'fixed', 14));
  },
  widget: () => ({ k: 'interval', min: 0, max: 360, step: 5 }),
  truth: ({ half }) => [180 - 2 * half, 180 + 2 * half],
  tolerance: 6,
  reveal: ({ half }) => {
    const c: V2 = [180, 125], R = 70;
    return [{ k: 'interval', a: 180 - 2 * half, b: 180 + 2 * half, y: 0, role: 'truth' }, arcE(c, R, 180 - 2 * half, 180 + 2 * half, 'truth'), seg(addP(c, [R, 0]), addP(c, mulP(u(180 - 2 * half), R)), 'truth', 1.5, true)];
  },
  hints: ({ half }) => {
    const c: V2 = [180, 125], R = 70;
    return [
      [ring(addP(c, [R, 0]), 22)],
      [nudge([30, 14], [120, 14], 'far side')],
      [bracket(180 - 2 * half - 25, 180 + 2 * half + 25)],
      [seg(addP(c, [R, 0]), addP(c, mulP(u(150), R)), 'hint', 2, true), note([300, 110], 'chord tilt =', 14), note([300, 92], '(180° − φ)/2', 14)],
    ];
  },
  misconceptions: [
    { test: ([a, b], { half }) => Math.abs(a - (180 - half)) < 6 && Math.abs(b - (180 + half)) < 6, hint: () => [note([300, 60], 'chord tilts half as much', 14)] },
  ],
});

const mapToFingers = defineProbe<{ pair: number; s: V2 }, V2>({
  id: 'grasp.force-closure-region/map-to-fingers', concept: 'grasp.force-closure-region', pattern: 'place-point', prompt: 'Place finger 2 for the marked map point.', difficulty: 2,
  generate: (r) => ({ pair: r.int(0, 2), s: [r.int(1, 9) / 10, r.pick([0.2, 0.3, 0.4, 0.6, 0.7, 0.8])] }),
  scene: ({ pair, s }) => {
    const t = triPair(pair), off: V2 = [-2.4, -0.3], k = 1.25, S = (p: V2) => addP(off, mulP(p, k)), o: V2 = [1.3, -1.7];
    const t2 = { ...t, B2: t.B2 };
    return scene2([-5, -3, 5, 3], ...triPairEls(pair, 45, k, off),
      arr(S(t2.A2), S(lerpP(t2.A2, t2.B2, 0.35)), 'fixed', undefined, 1.5),
      ...finger(S(lerpP(t.A1, t.B1, s[0])), t.n1, 'fixed', 0.14, 0.6), pt(S(lerpP(t.A1, t.B1, s[0])), 'accent', 'finger 1', 5),
      regionEl2(o, 3, pairHPs(pair, 45), 'fixed'), txt([2.8, 1.75], 'shaded: closes', 'fixed', 13), ...mapEls(o, 3), pt(toMap(o, 3, s), 'accent', undefined, 8),
      seg(toMap(o, 3, [s[0], 0]), toMap(o, 3, s), 'fixed', 1, true));
  },
  widget: () => ({ k: 'point', start: [-0.2, 2.4], snap: 0.05 }),
  truth: ({ pair, s }) => { const t = triPair(pair); return clP(addP([-2.4, -0.3], mulP(lerpP(t.A2, t.B2, s[1]), 1.25))); },
  tolerance: 0.25,
  reveal: ({ pair, s }) => {
    const t = triPair(pair), S = (p: V2) => addP([-2.4, -0.3], mulP(p, 1.25)), p1 = S(lerpP(t.A1, t.B1, s[0])), p2 = S(lerpP(t.A2, t.B2, s[1])), ok = inHPs(pairHPs(pair, 45), s);
    return [coneA(p1, t.n1, 45, 0.8), coneA(p2, t.n2, 45, 0.8), seg(p1, p2, 'truth', 2, true), truthPoint(p2, `s_2 = ${n(s[1])}`), truthText([-2.4, 2.7], ok ? 'inside: closes' : 'outside: slips', 16)];
  },
  hints: ({ pair, s }) => {
    const t = triPair(pair), S = (p: V2) => addP([-2.4, -0.3], mulP(p, 1.25)), o: V2 = [1.3, -1.7];
    return [
      [ring(toMap(o, 3, s), 0.35)],
      [nudge(toMap(o, 3, s), toMap(o, 3, [0, s[1]]), 'read s₂')],
      [seg(toMap(o, 3, [0, s[1]]), toMap(o, 3, s), 'hint', 2, true), note(addP(toMap(o, 3, [0, s[1]]), [-0.5, 0.3]), n(s[1]), 15)],
      [seg(S(lerpP(t.A2, t.B2, Math.max(0, s[1] - 0.15))), S(lerpP(t.A2, t.B2, Math.min(1, s[1] + 0.15))), 'hint', 5)],
    ];
  },
  misconceptions: [
    { test: (p, { pair, s }) => { const t = triPair(pair); return dst(p, addP([-2.4, -0.3], mulP(lerpP(t.A2, t.B2, 1 - s[1]), 1.25))) < 0.3 && Math.abs(s[1] - 0.5) > 0.1; }, hint: () => [note([0, 2.7], 'E₂ starts at its 0', 15)] },
    { test: (p, { pair, s }) => { const t = triPair(pair); return dst(p, addP([-2.4, -0.3], mulP(lerpP(t.A2, t.B2, s[0]), 1.25))) < 0.3 && Math.abs(s[0] - s[1]) > 0.1; }, hint: () => [note([0, 2.7], 'that is s₁; read s₂', 15)] },
  ],
});
P.push(paintRegion, circleBand, mapToFingers, zeroLine);

// ═════════════ 8. independent contact regions ═════════════
/** Largest half-side of an axis-aligned square centred at c inside the half-planes and the unit square. */
const maxHalf = (hps: HP[], c: V2) => Math.min(c[0], 1 - c[0], c[1], 1 - c[1], ...hps.map(([a, b, k]) => (a * c[0] + b * c[1] + k) / (Math.abs(a) + Math.abs(b))));
const bindingHP = (hps: HP[], c: V2): HP | null => {
  const h = maxHalf(hps, c), all: HP[] = [...hps, [1, 0, 0], [-1, 0, 1], [0, 1, 0], [0, -1, 1]];
  return all.find(([a, b, k]) => Math.abs((a * c[0] + b * c[1] + k) / (Math.abs(a) + Math.abs(b)) - h) < 1e-9) ?? null;
};
/** The part of the line a·s1 + b·s2 + c = 0 inside the unit square. */
const lineInSquare = ([a, b, c]: HP): [V2, V2] | null => {
  const pts: V2[] = [];
  if (Math.abs(b) > 1e-12) for (const x of [0, 1]) { const y = -(a * x + c) / b; if (y >= -1e-9 && y <= 1 + 1e-9) pts.push([x, y]); }
  if (Math.abs(a) > 1e-12) for (const y of [0, 1]) { const x = -(b * y + c) / a; if (x >= -1e-9 && x <= 1 + 1e-9) pts.push([x, y]); }
  return pts.length >= 2 ? [pts[0]!, pts[pts.length - 1]!] : null;
};
const sqPts = (c: V2, h: number): V2[] => [[c[0] - h, c[1] - h], [c[0] + h, c[1] - h], [c[0] + h, c[1] + h], [c[0] - h, c[1] + h]];
const regionCenter = (hps: HP[]): V2 => { const c = centroid(regionPoly(hps)); return [Math.round(c[0] * 20) / 20, Math.round(c[1] * 20) / 20]; };
const MO: V2 = [-0.6, -2.7], MS = 5;
const growSide = ({ pair, half }: { pair: number; half: number }) => { const h = pairHPs(pair, half); return cl(Math.round(2 * maxHalf(h, regionCenter(h)) * 100) / 100); };
const squareGrow = defineProbe<{ pair: number; half: number }, number>({
  id: 'grasp.independent-regions/grow-square', concept: 'grasp.independent-regions', pattern: 'set-value', prompt: 'How wide can the square grow?', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ pair: rr.int(0, 2), half: rr.pick([35, 40, 45]) }), ({ pair, half }) => { const h = pairHPs(pair, half), c = regionCenter(h); return inHPs(h, c, 0.05) && maxHalf(h, c) > 0.06 && maxHalf(h, c) < 0.45; }),
  scene: ({ pair, half }) => {
    const hps = pairHPs(pair, half), c = regionCenter(hps);
    return scene2([-5.2, -3.2, 5.2, 3],
      ...triPairEls(pair, half, 0.75, [-3.7, 0.2]), txt([-3.7, -2.0], `μ = ${n(Math.tan(half * D), 2)}`, 'accent', 18),
      ...Array.from({ length: 9 }, (_, k) => [seg(toMap(MO, MS, [(k + 1) / 10, 0]), toMap(MO, MS, [(k + 1) / 10, 1]), 'fixed', 0.6), seg(toMap(MO, MS, [0, (k + 1) / 10]), toMap(MO, MS, [1, (k + 1) / 10]), 'fixed', 0.6)]).flat(),
      regionEl2(MO, MS, hps, 'given'), ...mapEls(MO, MS),
      poly(sqPts(c, 0.03).map((s) => toMap(MO, MS, s)), 'accent', true, 2), pt(toMap(MO, MS, c), 'accent', undefined, 4),
      txt(toMap(MO, MS, [0.85, 1.06]), 'grid: 0.1', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.01, start: 0, display: 'slider' }),
  truth: (i) => growSide(i),
  tolerance: 0.035,
  reveal: ({ pair, half }) => { const h = pairHPs(pair, half), c = regionCenter(h), m = maxHalf(h, c); return [poly(sqPts(c, m).map((s) => toMap(MO, MS, s)), 'truth', false, 3), truthText([3.4, 2.7], `side ${n(2 * m, 2)}`, 18)]; },
  hints: ({ pair, half }) => {
    const h = pairHPs(pair, half), c = regionCenter(h), m = maxHalf(h, c), bh = bindingHP(h, c), edge = bh ? lineInSquare(bh) : null;
    return [
      [ring(toMap(MO, MS, c), 0.4)],
      [note([3.4, 2.7], 'a corner hits first', 15)],
      [poly(sqPts(c, m * 0.6).map((s) => toMap(MO, MS, s)), 'hint', false, 2), poly(sqPts(c, Math.min(m * 1.4, 0.5)).map((s) => toMap(MO, MS, s)), 'hint', false, 1.5)],
      [edge ? seg(toMap(MO, MS, edge[0]), toMap(MO, MS, edge[1]), 'hint', 5) : ring(toMap(MO, MS, c), 0.6), note(edge ? addP(toMap(MO, MS, lerpP(edge[0], edge[1], 0.5)), [0.9, 0.3]) : [-3.7, -2.6], 'this side stops', 14)],
    ];
  },
  misconceptions: [
    { test: (v, i) => Math.abs(v - growSide(i) / 2) < 0.03, hint: () => [note([0, 2.7], 'side is twice the reach', 15)] },
    { test: (v, i) => v > growSide(i) + 0.04, hint: () => [note([0, 2.7], 'a corner pokes outside', 15)] },
  ],
});

// Triangle A(0,0) B(6,0) C(3,5.2): E2 = A→B lies on the number line, E1 = C→A.
const TA: V2 = [0, 0], TB: V2 = [6, 0], TC: V2 = [3, 5.2];
const T6HPs = (half: number) => closureHPs(TC, TA, inward(TC, TA), TA, TB, inward(TA, TB), half);
const T6Square = (half: number) => { const h = T6HPs(half), c = regionCenter(h), m = Math.floor(maxHalf(h, c) * 0.85 * 60) / 60; return { c, m }; };
const MO6: V2 = [7.2, 0.2], MS6 = 4.8;
const squareToIntervals = defineProbe<{ half: number }, [number, number]>({
  id: 'grasp.independent-regions/square-to-edges', concept: 'grasp.independent-regions', pattern: 'mark-interval', prompt: 'Mark finger 2’s safe stretch on E₂.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ half: rr.pick([30, 35, 40, 45]) }), ({ half }) => T6Square(half).m > 0.04),
  scene: ({ half }) => {
    const { c, m } = T6Square(half), hps = T6HPs(half), M = (s: V2) => toMap(MO6, MS6, s);
    return scene2([-0.8, -2.2, 12.6, 6.4],
      poly([TA, TB, TC], 'given'), { k: 'numberline', from: 0, to: 6, step: 1, role: 'fixed' },
      seg(lerpP(TC, TA, c[0] - m), lerpP(TC, TA, c[0] + m), 'accent', 6), txt(addP(lerpP(TC, TA, 0.5), [-0.7, 0.2]), 'E_1', 'accent', 16), txt([3, -1.5], 'E_2 (finger 2)', 'given', 15),
      pt(TC, 'fixed', 's_1 = 0', 4),
      regionEl2(MO6, MS6, hps, 'given'), poly(sqPts(c, m).map(M), 'accent', true, 2.5),
      poly([M([0, 0]), M([1, 0]), M([1, 1]), M([0, 1])], 'fixed', false, 1.5),
      txt(M([0.5, -0.09]), 's_1', 'fixed', 14), txt(M([-0.1, 0.5]), 's_2', 'fixed', 14),
      ...[0, 3, 6].flatMap((v) => [txt(M([v / 6, -0.05]), String(v), 'fixed', 12), txt(M([-0.05, v / 6]), String(v), 'fixed', 12)]),
      txt([9.6, 5.9], 'closure map', 'given', 15));
  },
  widget: () => ({ k: 'interval', min: 0, max: 6, step: 0.1 }),
  truth: ({ half }) => { const { c, m } = T6Square(half); return [cl(Math.round((c[1] - m) * 60) / 10), cl(Math.round((c[1] + m) * 60) / 10)]; },
  tolerance: 0.2,
  reveal: ({ half }) => { const { c, m } = T6Square(half); return [{ k: 'interval', a: (c[1] - m) * 6, b: (c[1] + m) * 6, y: 0, role: 'truth' }, truthText([3, 1.0], 'any spot here', 15)]; },
  hints: ({ half }) => {
    const { c, m } = T6Square(half), M = (s: V2) => toMap(MO6, MS6, s);
    return [
      [ring(M(c), 0.25 + m * MS6)],
      [nudge(M([c[0] - m, c[1]]), M([0, c[1]]), 'read s₂')],
      [seg(M([0, c[1] - m]), M([c[0], c[1] - m]), 'hint', 1.5, true), seg(M([0, c[1] + m]), M([c[0], c[1] + m]), 'hint', 1.5, true)],
      [bracket(Math.max(0, (c[1] - m) * 6 - 0.6), Math.min(6, (c[1] + m) * 6 + 0.6))],
    ];
  },
  misconceptions: [
    { test: ([a, b], { half }) => { const { c, m } = T6Square(half); return Math.abs(a - (c[0] - m) * 6) < 0.2 && Math.abs(b - (c[0] + m) * 6) < 0.2 && Math.abs(c[0] - c[1]) > 0.05; }, hint: () => [note([3, 5.9], 'that is the s₁ range', 15)] },
  ],
});

type SqK = 'best' | 'big' | 'small' | 'shift';
const sqOf = (k: SqK, hps: HP[]): { c: V2; h: number } => {
  const c = regionCenter(hps), m = maxHalf(hps, c), bh = bindingHP(hps, c);
  if (k === 'best') return { c, h: m * 0.95 };
  if (k === 'big') return { c, h: Math.min(m * 1.6, 0.48) };
  if (k === 'small') return { c, h: m * 0.45 };
  const dir: V2 = bh ? [-Math.sign(bh[0]), -Math.sign(bh[1])] : [1, 0];
  return { c: addP(c, mulP(dir, m * 0.7)), h: m * 0.95 };
};
const whichSquare = defineProbe<{ pair: number; ks: SqK[] }, number>({
  id: 'grasp.independent-regions/most-tolerant', concept: 'grasp.independent-regions', pattern: 'pick-picture', prompt: 'Which square tolerates the most finger error?', difficulty: 2,
  generate: (r) => ({ ...until(r, (rr) => ({ pair: rr.int(0, 2) }), ({ pair }) => { const h = pairHPs(pair, 45), c = regionCenter(h); return maxHalf(h, c) > 0.08; }), ks: r.shuffle(['best', 'big', 'small', 'shift'] as SqK[]) }),
  scene: ({ pair }) => scene2([-5, -3, 5, 3], ...triPairEls(pair, 45, 1, [-2.6, -0.2]), txt([-2.6, 2.7], 'μ = 1', 'accent', 18),
    regionEl2([1.3, -1.7], 3, pairHPs(pair, 45), 'given'), ...mapEls([1.3, -1.7], 3), txt([2.8, 2.0], 'closure region', 'given', 15)),
  widget: ({ pair, ks }) => ({ k: 'choice', options: ks.map((k) => {
    const hps = pairHPs(pair, 45), { c, h } = sqOf(k, hps);
    return card([-0.15, -0.15, 1.15, 1.15], regionEl2([0, 0], 1, hps, 'given'), ...mapEls([0, 0], 1, false), poly(sqPts(c, h), 'accent', true, 2.5));
  }) }),
  truth: ({ ks }) => ks.indexOf('best'),
  reveal: ({ pair }) => { const { c, h } = sqOf('best', pairHPs(pair, 45)); return [poly(sqPts(c, h).map((s) => toMap([1.3, -1.7], 3, s)), 'truth', false, 3), truthText([2.8, -2.5], 'biggest inside', 16)]; },
  hints: ({ pair }) => [
    [ring(toMap([1.3, -1.7], 3, regionCenter(pairHPs(pair, 45))), 1.2)],
    [note([-2.6, -2.5], 'stay inside', 15)],
    [note([-2.6, -2.5], 'stay inside', 15), note([2.8, 2.5], 'bigger = more slack', 15)],
    [poly(sqPts(regionCenter(pairHPs(pair, 45)), maxHalf(pairHPs(pair, 45), regionCenter(pairHPs(pair, 45))) * 0.5).map((s) => toMap([1.3, -1.7], 3, s)), 'hint', false, 2)],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks[p] === 'big' || ks[p] === 'shift', hint: () => [note([0, 2.7], 'a corner leaves the region', 15)] },
    { test: (p, { ks }) => ks[p] === 'small', hint: () => [note([0, 2.7], 'a bigger one still fits', 15)] },
  ],
});
// ═════════════ circle: both finger angles on a glued square (a torus) ═════════════
// Fingers at θ1, θ2 on a circle close when the chord stays in both cones: |wrap(θ2 − θ1 − 180°)| < 2·half.
const CT_C: V2 = [-3.0, 0.1], CT_R = 1.4, CTM_O: V2 = [0.7, -2.5], CT_K = 0.01; // map: 100° per unit
const ctMap = (t1: number, t2: number): V2 => [CTM_O[0] + t1 * CT_K, CTM_O[1] + t2 * CT_K];
const ctAng = (p: V2): V2 => [(p[0] - CTM_O[0]) / CT_K, (p[1] - CTM_O[1]) / CT_K];
const ctOn = (t: number): V2 => addP(CT_C, mulP(u(t), CT_R));
const ctBands = (half: number): V2[][] => {
  const sq: V2[] = [[0, 0], [360, 0], [360, 360], [0, 360]];
  return [180, -180].map((m) => clipHalf(clipHalf(sq, -1, 1, -(m - 2 * half)), 1, -1, m + 2 * half)).filter((q) => q.length > 2).map((q) => q.map(([a, b]) => ctMap(a, b)));
};
const ctMapEls = (): El2[] => {
  const A = ctMap(0, 0), B = ctMap(360, 360);
  return [poly([A, [B[0], A[1]], B, [A[0], B[1]]], 'fixed', false, 1.5),
    ...[90, 180, 270].flatMap((t) => [seg(ctMap(t, 0), ctMap(t, 360), 'fixed', 0.5), seg(ctMap(0, t), ctMap(360, t), 'fixed', 0.5), txt(ctMap(t, -22), `${t}`, 'fixed', 11), txt(ctMap(-22, t), `${t}`, 'fixed', 11)]),
    txt(ctMap(330, -22), 'θ_1', 'fixed', 13), txt(ctMap(-24, 335), 'θ_2', 'fixed', 13),
    // glued edges: matching marks on opposite sides
    ...[ctMap(0, 180), ctMap(360, 180)].map((q) => txt(q, '›', 'accent', 18)), ...[ctMap(180, 0), ctMap(180, 360)].map((q) => txt(q, '»', 'accent', 18)),
    txt(ctMap(180, 385), 'edges glued', 'accent', 12)];
};
const ctFingers = (t1: number, t2: number, half: number, role: Role): El2[] => [
  seg(ctOn(t1), ctOn(t2), role, 1.5, true), ...[t1, t2].flatMap((t) => [coneA(ctOn(t), u(t + 180), half, 0.8, role), pt(ctOn(t), role, undefined, 6)])];
interface CTo { half: number; a: number }
const circleTorus = defineProbe<CTo, V2>({
  id: 'grasp.force-closure-region/circle-torus', concept: 'grasp.force-closure-region', pattern: 'place-point', prompt: 'On the dashed line, mark a closing grasp.', difficulty: 3,
  generate: (r) => ({ half: r.pick([10, 15, 20, 25, 30]), a: r.pick([30, 60, 120, 150, 210, 240, 300, 330]) }),
  scene: ({ half, a }) => scene2([-5, -3, 5, 3.2], circ(CT_C, CT_R, 'given', true), coneA(ctOn(a), u(a + 180), half, 0.8), pt(ctOn(a), 'accent', undefined, 6),
    txt(addP(CT_C, mulP(u(a), CT_R + 0.45)), 'θ_1', 'accent', 13), txt(addP(CT_C, [CT_R + 0.35, 0]), '0°', 'fixed', 12),
    txt([-3.0, 2.7], `μ = ${n(Math.tan(half * D), 2)}`, 'accent', 16), ...ctMapEls(), seg(ctMap(a, 0), ctMap(a, 360), 'accent', 1.5, true)),
  widget: ({ a }) => ({ k: 'point', start: ctMap(a < 180 ? a + 140 : a - 140, a < 180 ? 40 : 320), snap: 0.05 }),
  truth: ({ a }) => clP(ctMap(a, (a + 180) % 360)),
  judge: (p, { half, a }) => {
    const [t1, t2] = ctAng(p), off = Math.abs(t1 - a), gap = Math.abs(wrapD(t2 - t1 - 180)), inside = t2 >= -1 && t2 <= 361;
    return { ok: off <= 7.5 && inside && gap < 2 * half - 3, err: off / 7.5 + Math.max(0, gap - 2 * half + 3) / 10 };
  },
  live: ({ half }, p) => { const [t1, t2] = ctAng(p); return ctFingers(t1, t2, half, 'pred'); },
  reveal: ({ half, a }) => [...ctBands(half).map((q) => poly(q, 'truth', true, 1.5)), seg(ctMap(a, (a + 180 - 2 * half + 360) % 360), ctMap(a, (a + 180 + 2 * half) % 360 === 0 ? 360 : (a + 180 + 2 * half) % 360), 'truth', 4),
    truthText(ctMap(180, 440), `|θ_2 − θ_1 − 180°| < ${2 * half}°`, 14), ...ctFingers(a, (a + 180) % 360, half, 'truth')],
  hints: ({ half, a }) => [
    [ring(ctOn(a + 180), 0.45)],
    [note([-3.0, -2.2], 'opposite points close', 14)],
    [seg(ctMap(0, 180), ctMap(180, 360), 'hint', 2, true), seg(ctMap(180, 0), ctMap(360, 180), 'hint', 2, true), note(ctMap(300, 395), 'wraps around', 12)],
    [note([-3.0, -2.65], `width: 2 × ${half}°`, 14)],
  ],
  misconceptions: [
    { test: (p, { a }) => { const [t1, t2] = ctAng(p); return Math.abs(t1 - a) <= 7.5 && Math.abs(wrapD(t2 - t1)) < 20; }, hint: () => [note([-3.0, -2.65], 'fingers side by side', 14)] },
    { test: (p, { a }) => Math.abs(ctAng(p)[0] - a) > 7.5, hint: () => [note([-3.0, -2.65], 'θ_1 is fixed: dashed line', 14)] },
  ],
});

const circleArcs = defineProbe<{ half: number }, number>({
  id: 'grasp.independent-regions/circle-arcs', concept: 'grasp.independent-regions', pattern: 'set-value', prompt: 'Grow the largest square inside the band.', difficulty: 3,
  generate: (r) => ({ half: r.pick([10, 15, 20, 25, 30, 35]) }),
  scene: ({ half }) => scene2([-5, -3, 5, 3.2], circ(CT_C, CT_R, 'given', true), txt(addP(CT_C, [CT_R + 0.35, 0]), '0°', 'fixed', 12),
    txt([-3.0, 2.7], `μ = ${n(Math.tan(half * D), 2)}`, 'accent', 16), ...ctBands(half).map((q) => poly(q, 'accent', true, 1)), ...ctMapEls(), pt(ctMap(90, 270), 'accent', undefined, 5),
    txt([-3.0, -2.55], 'side in degrees', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 180, step: 5, start: 150, display: 'slider' }),
  truth: ({ half }) => 2 * half,
  tolerance: 3,
  live: (_i, s) => s < 1 ? [] : [poly([ctMap(90 - s / 2, 270 - s / 2), ctMap(90 + s / 2, 270 - s / 2), ctMap(90 + s / 2, 270 + s / 2), ctMap(90 - s / 2, 270 + s / 2)], 'pred', false, 2.5),
    arcE(CT_C, CT_R + 0.12, 90 - s / 2, 90 + s / 2, 'pred'), arcE(CT_C, CT_R + 0.12, 270 - s / 2, 270 + s / 2, 'pred')],
  reveal: ({ half }) => {
    const h = half;
    return [poly([ctMap(90 - h, 270 - h), ctMap(90 + h, 270 - h), ctMap(90 + h, 270 + h), ctMap(90 - h, 270 + h)], 'truth', false, 3),
      arcE(CT_C, CT_R + 0.2, 90 - h, 90 + h, 'truth', 'finger 1'), arcE(CT_C, CT_R + 0.2, 270 - h, 270 + h, 'truth', 'finger 2'), truthText(ctMap(180, 435), `side = 2 × ${half}° = ${2 * half}°`, 14)];
  },
  hints: ({ half }) => [
    [ring(ctMap(90, 270), 0.35)],
    [note([-3.0, 2.2], 'corners touch edges', 14)],
    [seg(ctMap(90 + half, 270 - half), ctMap(90 + 2 * half, 270), 'hint', 2), note([-3.0, -2.15], 'corner: θ_2 − θ_1 shifts', 13)],
    [note([-3.0, 2.2], `band edge: ±${2 * half}°`, 14)],
  ],
  misconceptions: [
    { test: (s, { half }) => Math.abs(s - 4 * half) <= 3, hint: () => [note([-3.0, -2.15], 'a corner leaves the band', 14)] },
    { test: (s, { half }) => Math.abs(s - half) <= 3, hint: () => [note([-3.0, -2.15], 'room to grow', 14)] },
  ],
});
// ═════════════ parallel edges: the closure region is a diagonal band |s1 − s2| < h·μ / length ═════════════
type PBk = 'band' | 'half' | 'mirror' | 'plane';
interface PBand { W: number; mu: number; order: PBk[] }
const pbHPs = (i: PBand, k: PBk): HP[] => {
  if (k === 'band') return closureHPs([0, 0], [i.W, 0], [0, 1], [0, 1], [i.W, 1], [0, -1], Math.atan(i.mu) / D);
  const w = i.mu / i.W;
  return k === 'half' ? [[-1, 1, w / 2], [1, -1, w / 2]] : k === 'mirror' ? [[-1, -1, 1 + w], [1, 1, -(1 - w)]] : [[-1, 1, 0]];
};
const pbCard = (i: PBand, k: PBk): Scene2 => {
  const S = (q: V2): V2 => mulP(q, 2.4);
  return card([-0.6, -0.7, 2.9, 2.8], poly(regionPoly(pbHPs(i, k)).map(S), 'accent', true, 1), poly([[0, 0], [2.4, 0], [2.4, 2.4], [0, 2.4]], 'fixed', false, 1.5),
    txt([2.2, -0.35], 's_1', 'fixed', 13), txt([-0.35, 2.2], 's_2', 'fixed', 13));
};
const parallelBand = defineProbe<PBand, number>({
  id: 'grasp.force-closure-region/parallel-band', concept: 'grasp.force-closure-region', pattern: 'pick-picture', prompt: 'Which map shows every closing grasp?', difficulty: 3,
  generate: (r) => ({ W: r.pick([2, 3]), mu: r.pick([0.5, 1]), order: r.shuffle(['band', 'half', 'mirror', 'plane'] as PBk[]) }),
  scene: (i) => {
    const k = 7 / (i.W + 0.6), o: V2 = [-(i.W * k) / 2, -0.5 * k - 0.2], S = (q: V2): V2 => addP(o, mulP(q, k));
    return scene2([-5, -3, 5, 3], poly([S([0, 0]), S([i.W, 0]), S([i.W, 1]), S([0, 1])], 'given'),
      arr(addP(S([0, 0]), [0, -0.35]), addP(S([i.W, 0]), [0, -0.35]), 'accent', 's_1: 0 → 1', 1.5), arr(addP(S([0, 1]), [0, 0.35]), addP(S([i.W, 1]), [0, 0.35]), 'accent', 's_2: 0 → 1', 1.5),
      txt(addP(S([i.W, 0.5]), [0.55, 0]), 'h', 'fixed', 15), seg(addP(S([i.W, 0]), [0.25, 0]), addP(S([i.W, 1]), [0.25, 0]), 'fixed', 1.5),
      txt([-3.6, 2.6], `μ = ${n(i.mu)}`, 'accent', 18), txt([3.2, 2.6], `length = ${i.W} h`, 'fixed', 15));
  },
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => pbCard(i, k)) }),
  truth: (i) => i.order.indexOf('band'),
  reveal: (i) => [truthText([0, 2.6], `|s_1 − s_2| < μ/${i.W} = ${n(i.mu / i.W, 2)}`, 16)],
  hints: (i) => {
    const k = 7 / (i.W + 0.6), o: V2 = [-(i.W * k) / 2, -0.5 * k - 0.2], S = (q: V2): V2 => addP(o, mulP(q, k)), x = i.W / 2 - 0.5 * i.mu;
    return [
      [ring(S([i.W / 2, 0]), 0.4), ring(S([i.W / 2, 1]), 0.4)],
      [seg(S([i.W / 2, 0]), S([i.W / 2, 1]), 'hint', 2.5), note([0, -2.6], 'straight across closes', 14)],
      [seg(S([x, 0]), S([x + i.mu, 1]), 'hint', 2.5, true), note([0, -2.6], 'parallel: shift ≤ h·μ', 14)],
      [note([0, 2.1], `shift ≤ ${n(i.mu / i.W, 2)} × length`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.order[p] === 'half', hint: () => [note([0, 2.1], 'shift reaches h·μ, not half', 14)] },
    { test: (p, i) => i.order[p] === 'mirror', hint: () => [note([0, 2.1], 'both s run the same way', 14)] },
    { test: (p, i) => i.order[p] === 'plane', hint: () => [note([0, 2.1], 'too far a shift slips', 14)] },
  ],
});
P.push(circleTorus, circleArcs, parallelBand);
P.push(squareGrow, squareToIntervals, whichSquare);

// ═════════════ 9. two soft fingers in 3D ═════════════
const I4: Mat = homog(rotZ(0), [0, 0, 0]);
const ringPts3 = (c: V3, ax: 'x' | 'y' | 'z', r: number, a0 = 0, a1 = 2 * PI, k = 24): V3[] => Array.from({ length: k + 1 }, (_, i) => {
  const t = a0 + ((a1 - a0) * i) / k, a = r * Math.cos(t), b = r * Math.sin(t);
  return ax === 'x' ? [c[0], c[1] + a, c[2] + b] : ax === 'y' ? [c[0] + b, c[1], c[2] + a] : [c[0] + a, c[1] + b, c[2]];
});
const twist3 = (c: V3, ax: 'x' | 'y' | 'z', r: number, role: Role = 'accent', label?: string): El3[] => {
  const pts = ringPts3(c, ax, r, 0.3, 1.75 * PI, 20);
  return [{ k: 'path3', pts: pts.slice(0, -1), role }, { k: 'arrow3', from: pts[pts.length - 2]!, to: pts[pts.length - 1]!, role, ...(label ? { label } : {}) }];
};
const pinchScene = (soft: boolean, extra: El3[] = []) => scene3([
  { k: 'floor', size: 4, step: 0.5 },
  { k: 'sphere3', c: [0, 0, 1], r: 0.8, role: 'given', opacity: 0.35 },
  { k: 'segment3', a: [-2, 0, 1], b: [-0.95, 0, 1], role: 'fixed', width: 7 }, { k: 'segment3', a: [2, 0, 1], b: [0.95, 0, 1], role: 'fixed', width: 7 },
  { k: 'sphere3', c: [-0.88, 0, 1], r: soft ? 0.14 : 0.08, role: 'fixed', opacity: soft ? 0.7 : 1 }, { k: 'sphere3', c: [0.88, 0, 1], r: soft ? 0.14 : 0.08, role: 'fixed', opacity: soft ? 0.7 : 1 },
  { k: 'text3', at: [-1.6, 0, 1.5], text: soft ? 'soft pads' : 'hard tips', size: 15 },
  ...extra,
], { distance: 5.2, target: [0, 0, 1], yaw: 1.25, pitch: 0.35 });
type BallMove = 'spinPinch' | 'up' | 'spinUp' | 'along';
const BALL_MOVES: BallMove[] = ['spinPinch', 'up', 'spinUp', 'along'];
const MOVE_NAME: Record<BallMove, string> = { spinPinch: 'spin about pinch', up: 'move up', spinUp: 'spin about up', along: 'shift along pinch' };
const ballCard = (m: BallMove): Scene2 => card([-2, -1.6, 2, 1.6],
  circ([0, 0.1], 0.8, 'given', true), seg([-1.9, 0.1], [-0.85, 0.1], 'fixed', 6), seg([1.9, 0.1], [0.85, 0.1], 'fixed', 6),
  ...(m === 'up' ? [arr([0, 0.1], [0, 1.4], 'accent', undefined, 3)] : []),
  ...(m === 'along' ? [arr([-0.5, 0.1], [0.7, 0.1], 'accent', undefined, 3)] : []),
  ...(m === 'spinPinch' ? [seg([-1.2, 0.1], [1.2, 0.1], 'accent', 1.5, true), { k: 'param', f: (t: number) => [0.25 * Math.cos(t), 0.1 + 0.6 * Math.sin(t)] as V2, from: 0.4, to: 5.6, role: 'accent', width: 2.5 } as El2, arr([0.25 * Math.cos(5.4), 0.1 + 0.6 * Math.sin(5.4)], [0.25 * Math.cos(5.65), 0.1 + 0.6 * Math.sin(5.65)], 'accent', undefined, 2.5)] : []),
  ...(m === 'spinUp' ? [seg([0, -0.9], [0, 1.4], 'accent', 1.5, true), { k: 'param', f: (t: number) => [0.6 * Math.cos(t), 1.05 + 0.18 * Math.sin(t)] as V2, from: 0.4, to: 5.6, role: 'accent', width: 2.5 } as El2, arr([0.6 * Math.cos(5.4), 1.05 + 0.18 * Math.sin(5.4)], [0.6 * Math.cos(5.65), 1.05 + 0.18 * Math.sin(5.65)], 'accent', undefined, 2.5)] : []),
  txt([0, -1.35], MOVE_NAME[m], 'given', 14));
const cannotResist = defineProbe<{ order: BallMove[] }, number>({
  id: 'grasp.spatial-antipodal/cannot-resist', concept: 'grasp.spatial-antipodal', pattern: 'pick-picture', prompt: 'Which motion can hard tips never stop?', difficulty: 2,
  generate: (r) => ({ order: r.shuffle([...BALL_MOVES]) }),
  scene: () => pinchScene(false),
  widget: ({ order }) => ({ k: 'choice', options: order.map(ballCard) }),
  truth: ({ order }) => order.indexOf('spinPinch'),
  reveal: () => [{ k: 'axis3', point: [0, 0, 1], dir: [1, 0, 0], length: 4, role: 'truth' }, ...twist3([0, 0, 1], 'x', 0.55, 'truth', 'free spin')],
  hints: () => [
    [ring3([-0.88, 0, 1], 0.2), ring3([0.88, 0, 1], 0.2)],
    [note3([0, 0, 2.2], 'pushes share a line')],
    [{ k: 'axis3', point: [0, 0, 1], dir: [1, 0, 0], length: 4, role: 'hint' }],
    [note3([0, 0, 0.0], 'no lever arm')],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'up' || order[p] === 'along', hint: () => [note3([0, 0, 2.4], 'friction stops sliding')] },
    { test: (p, { order }) => order[p] === 'spinUp', hint: () => [note3([0, 0, 2.4], 'tips push opposite ways there')] },
  ],
});

const softSpin = defineProbe<{ f: number; g: number }, number>({
  id: 'grasp.spatial-antipodal/soft-spin', concept: 'grasp.spatial-antipodal', pattern: 'set-value', prompt: 'Largest spin moment the soft pinch holds?', difficulty: 2,
  generate: (r) => ({ f: r.pick([4, 5, 6, 8, 10]), g: r.pick([0.05, 0.1, 0.2]) }),
  scene: ({ f, g }) => pinchScene(true, [
    { k: 'arrow3', from: [-2.2, 0, 1.35], to: [-1.2, 0, 1.35], role: 'accent', label: `${f} N` }, { k: 'arrow3', from: [2.2, 0, 1.35], to: [1.2, 0, 1.35], role: 'accent', label: `${f} N` },
    ...twist3([0, 0, 1], 'x', 1.05, 'accent', 'τ ?'),
    { k: 'text3', at: [0, 0, 2.5], text: `γ = ${n(g)} m`, size: 18, role: 'accent' },
  ]),
  widget: () => ({ k: 'value', min: 0, max: 5, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ f, g }) => cl(2 * f * g),
  tolerance: 0.03,
  reveal: ({ f, g }) => [{ k: 'text3', at: [0, 0, -0.1], text: `2 × ${n(g)} × ${f} = ${n(2 * f * g)} N·m`, role: 'truth', size: 18 }],
  hints: ({ f, g }) => [
    [ring3([-0.88, 0, 1], 0.25), ring3([0.88, 0, 1], 0.25)],
    [note3([0, 0, 0.0], '|τ| ≤ γ f_n per pad')],
    [note3([0, 0, -0.35], 'two pads add')],
    [note3([0, 0, -0.7], `one pad: ${n(g)} × ${f}`)],
  ],
  misconceptions: [
    { test: (v, { f, g }) => Math.abs(v - f * g) < 0.03, hint: () => [note3([0, 0, 2.9], 'both pads resist the spin')] },
    { test: (v, { f, g }) => Math.abs(v - g) < 0.03 || Math.abs(v - 2 * g) < 0.03, hint: () => [note3([0, 0, 2.9], 'scale by the squeeze')] },
  ],
});

const DIRS1: V3[] = [[-1, 0, 0], [0, -1, 0], [-0.7071, -0.7071, 0], [-0.7071, 0, 0.7071], [0, -0.7071, 0.7071]];
const ballC: V3 = [0, 0, 1.1];
const secondSpot = defineProbe<{ d: number; half: number }, V3>({
  id: 'grasp.spatial-antipodal/second-finger', concept: 'grasp.spatial-antipodal', pattern: 'place-point', prompt: 'Place finger 2 so the soft pinch closes.', difficulty: 3,
  generate: (r) => ({ d: r.int(0, DIRS1.length - 1), half: r.pick([15, 20, 25, 30]) }),
  scene: ({ d, half }) => {
    const u1 = DIRS1[d]!, p1: V3 = [ballC[0] + u1[0], ballC[1] + u1[1], ballC[2] + u1[2]];
    const ax = u1, perpA: V3 = Math.abs(ax[2]) < 0.9 ? [-ax[1], ax[0], 0] : [1, 0, 0], tn = Math.tan(half * D) * 0.9;
    const edge = (s: number): V3 => [p1[0] - ax[0] * 0.9 + perpA[0] * tn * s, p1[1] - ax[1] * 0.9 + perpA[1] * tn * s, p1[2] - ax[2] * 0.9 + perpA[2] * tn * s];
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'sphere3', c: ballC, r: 1, role: 'given', opacity: 0.3 },
      { k: 'segment3', a: [p1[0] + u1[0] * 1.1, p1[1] + u1[1] * 1.1, p1[2] + u1[2] * 1.1], b: [p1[0] + u1[0] * 0.12, p1[1] + u1[1] * 0.12, p1[2] + u1[2] * 0.12], role: 'fixed', width: 7 },
      { k: 'sphere3', c: p1, r: 0.12, role: 'accent', opacity: 0.8 },
      { k: 'segment3', a: p1, b: edge(1), role: 'fixed' }, { k: 'segment3', a: p1, b: edge(-1), role: 'fixed' },
      { k: 'text3', at: [p1[0] + u1[0] * 0.6, p1[1] + u1[1] * 0.6, p1[2] + 0.45], text: 'finger 1', size: 14 },
      { k: 'text3', at: [0, 0, 2.55], text: `μ = ${n(Math.tan(half * D), 2)}`, size: 17, role: 'accent' },
    ], { distance: 5.5, target: ballC, yaw: 0.6, pitch: 0.4 });
  },
  widget: ({ d }) => { const u1 = DIRS1[d]!; return { k: 'point3', start: [ballC[0] + u1[0] * 1.2, ballC[1] + u1[1] * 1.2 + 0.6, ballC[2] + 1.0] }; },
  truth: ({ d }) => { const u1 = DIRS1[d]!; return [cl(ballC[0] - u1[0]), cl(ballC[1] - u1[1]), cl(ballC[2] - u1[2])]; },
  judge: (p, { d, half }) => {
    const u1 = DIRS1[d]!, q: V3 = [p[0] - ballC[0], p[1] - ballC[1], p[2] - ballC[2]], r = Math.hypot(q[0], q[1], q[2]);
    const ang = Math.acos(Math.max(-1, Math.min(1, -(q[0] * u1[0] + q[1] * u1[1] + q[2] * u1[2]) / (r || 1)))) / D;
    return { ok: r > 0.75 && r < 1.3 && ang < 2 * half - 2, err: Math.abs(r - 1) + Math.max(0, ang - 2 * half) / 30 };
  },
  reveal: ({ d, half }) => {
    const u1 = DIRS1[d]!, a = 2 * half * D, base: V3 = [ballC[0] - u1[0] * Math.cos(a), ballC[1] - u1[1] * Math.cos(a), ballC[2] - u1[2] * Math.cos(a)];
    const e1: V3 = Math.abs(u1[2]) < 0.9 ? [-u1[1], u1[0], 0] : [1, 0, 0], e2: V3 = [u1[1] * e1[2] - u1[2] * e1[1], u1[2] * e1[0] - u1[0] * e1[2], u1[0] * e1[1] - u1[1] * e1[0]];
    const ne1 = Math.hypot(...e1), ne2 = Math.hypot(...e2), s = Math.sin(a);
    const pts: V3[] = Array.from({ length: 25 }, (_, i) => { const t = (i / 24) * 2 * PI; return [base[0] + s * (Math.cos(t) * e1[0] / ne1 + Math.sin(t) * e2[0] / ne2), base[1] + s * (Math.cos(t) * e1[1] / ne1 + Math.sin(t) * e2[1] / ne2), base[2] + s * (Math.cos(t) * e1[2] / ne1 + Math.sin(t) * e2[2] / ne2)]; });
    return [{ k: 'path3', pts, role: 'truth' }, { k: 'point3', at: [ballC[0] - u1[0], ballC[1] - u1[1], ballC[2] - u1[2]], role: 'truth', size: 0.08, label: `within ${2 * half}°` }];
  },
  hints: ({ d }) => {
    const u1 = DIRS1[d]!, p1: V3 = [ballC[0] + u1[0], ballC[1] + u1[1], ballC[2] + u1[2]];
    return [
      [ring3(p1, 0.25)],
      [nudge3(p1, [ballC[0] - u1[0] * 0.2, ballC[1] - u1[1] * 0.2, ballC[2] - u1[2] * 0.2], 'through center')],
      [{ k: 'axis3', point: ballC, dir: u1, length: 3, role: 'hint' }],
      [note3([0, 0, -0.1], 'cap: 2 × cone')],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => { const u1 = DIRS1[d]!; return Math.hypot(p[0] - ballC[0] - u1[0], p[1] - ballC[1] - u1[1], p[2] - ballC[2] - u1[2]) < 0.6; }, hint: () => [note3([0, 0, 2.9], 'go to the far side')] },
    { test: (p) => { const r = Math.hypot(p[0] - ballC[0], p[1] - ballC[1], p[2] - ballC[2]); return r < 0.75 || r > 1.3; }, hint: () => [note3([0, 0, 2.9], 'put it on the surface')] },
  ],
});
P.push(cannotResist, softSpin, secondSpot);

// ═════════════ 10. contacts constrain relative motion ═════════════
const allowedVel = defineProbe<{ beta: number }, V2>({
  id: 'grasp.velocity-constraint/keep-contact', concept: 'grasp.velocity-constraint', pattern: 'place-vector', prompt: 'Draw a fingertip velocity that keeps contact.', difficulty: 1,
  generate: (r) => ({ beta: r.pick([-10, -5, 0, 5, 10, 15, 20, 25, 30, 35, 40]) }),
  scene: ({ beta }) => {
    const nIn = rotP([0, -1], beta);
    return scene2([-4.5, -3, 4.5, 3],
      poly(([[-3.2, 0], [3.2, 0], [3.2, -2.4], [-3.2, -2.4]] as V2[]).map((p) => rotP(p, beta)), 'given'),
      ...finger([0, 0], nIn, 'fixed', 0.2, 1.3), pt([0, 0], 'accent', undefined, 5),
      txt([-3.2, 2.6], 'frictionless tip', 'given', 16), txt([3.2, 2.6], 'object held still', 'fixed', 14));
  },
  widget: ({ beta }) => ({ k: 'vector', from: [0, 0], start: mulP(u(beta + 90), 1.5), snap: 0.1 }),
  truth: ({ beta }) => clP(mulP(u(beta), 2)),
  judge: (p, { beta }) => { const L = lenP(p), a = Math.abs(wrapD(2 * (angOf(p) - beta))) / 2; return { ok: L >= 0.7 && a < 10, err: a / 10 + Math.max(0, 0.7 - L) }; },
  reveal: ({ beta }) => [truthArrow([0, 0], mulP(u(beta), 2), 'slide'), truthArrow([0, 0], mulP(u(beta + 180), 2))],
  hints: ({ beta }) => [
    [ring([0, 0], 0.5)],
    [nudge(mulP(u(beta - 90), 0.15), mulP(u(beta - 90), 1.5)), ...[45, -45].map((k) => seg(addP(mulP(u(beta - 90), 0.85), mulP(u(beta - 90 + k), 0.35)), subP(mulP(u(beta - 90), 0.85), mulP(u(beta - 90 + k), 0.35)), 'hint', 3)),
      note(addP(mulP(u(beta - 90), 0.85), mulP(u(beta), 1.6)), 'no pushing in', 15)],
    [seg(mulP(u(beta), -3), mulP(u(beta), 3), 'hint', 2, true)],
    [note(addP(mulP(u(beta), 2.4), [0, 0.6]), 'along the face', 15)],
  ],
  misconceptions: [
    { test: (p, { beta }) => dotP(p, u(beta - 90)) > 0.3 * lenP(p), hint: () => [note([0, 2.6], 'that pushes into the face', 15)] },
    { test: (p, { beta }) => dotP(p, u(beta + 90)) > 0.3 * lenP(p), hint: () => [note([0, 2.6], 'that lifts off: contact lost', 15)] },
  ],
});

type Rel = 'slide' | 'press' | 'twist' | 'rockF' | 'rockS';
const REL_NAME: Record<Rel, string> = { slide: 'slide', press: 'press in', twist: 'twist', rockF: 'rock forward', rockS: 'rock sideways' };
const CT3 = [
  { type: 'frictionless', ok: ['slide', 'twist', 'rockF', 'rockS'] as Rel[] },
  { type: 'hard, friction', ok: ['twist', 'rockF', 'rockS'] as Rel[] },
  { type: 'soft finger', ok: ['rockF', 'rockS'] as Rel[] },
];
const relCard = (m: Rel): Scene2 => card([-1.8, -1.5, 1.8, 1.7],
  poly([[-1.5, -0.95], [1.5, -0.95], [1.5, -0.15], [-1.5, -0.15]], 'given', true, 1.5), circ([0, 0.1], 0.25, 'fixed', true), seg([0, 0.35], [0, 1.1], 'fixed', 6),
  ...(m === 'slide' ? [arr([0.35, 0.1], [1.4, 0.1], 'accent', undefined, 3)] : []),
  ...(m === 'press' ? [arr([0.55, 1.2], [0.55, 0.2], 'accent', undefined, 3)] : []),
  ...(m === 'twist' ? [seg([0, -0.15], [0, 1.5], 'accent', 1.5, true), { k: 'param', f: (t: number) => [0.55 * Math.cos(t), 0.85 + 0.15 * Math.sin(t)] as V2, from: 0.5, to: 5.6, role: 'accent', width: 2.5 } as El2, arr([0.55 * Math.cos(5.4), 0.85 + 0.15 * Math.sin(5.4)], [0.55 * Math.cos(5.65), 0.85 + 0.15 * Math.sin(5.65)], 'accent', undefined, 2.5)] : []),
  ...(m === 'rockF' ? curl([0, -0.15], 0.85, 45, 135, 'accent') : []),
  ...(m === 'rockS' ? [seg([-1.5, -0.15], [1.5, -0.15], 'accent', 1.5, true), { k: 'param', f: (t: number) => [1.05 + 0.15 * Math.cos(t), -0.15 + 0.6 * Math.sin(t)] as V2, from: 0.3, to: 5.4, role: 'accent', width: 2.5 } as El2, arr([1.05 + 0.15 * Math.cos(5.2), -0.15 + 0.6 * Math.sin(5.2)], [1.05 + 0.15 * Math.cos(5.45), -0.15 + 0.6 * Math.sin(5.45)], 'accent', undefined, 2.5)] : []),
  txt([0, -1.35], REL_NAME[m], 'given', 14));
const contactPic = (type: string, at: V2 = [0, 0], s = 1): El2[] => [
  poly(([[-2.2, -0.05], [2.2, -0.05], [2.2, -1.6], [-2.2, -1.6]] as V2[]).map((p) => addP(at, mulP(p, s))), 'given'),
  ...(type !== 'frictionless' ? [coneA(addP(at, [0, -0.05]), [0, -1], 28, 1.2 * s)] : []),
  circ(addP(at, [0, 0.3 * s]), 0.33 * s, 'fixed', true), seg(addP(at, [0, 0.63 * s]), addP(at, [0, 1.8 * s]), 'fixed', 9),
  ...(type === 'soft finger' ? curl(addP(at, [0, 0.3 * s]), 0.6 * s, -40, 220, 'accent') : []),
];
const softAllows = defineProbe<{ c: number; ms: Rel[] }, number[]>({
  id: 'grasp.velocity-constraint/still-allowed', concept: 'grasp.velocity-constraint', pattern: 'pick-picture', prompt: 'Pick every motion this contact still allows.', difficulty: 2,
  generate: (r) => {
    const c = r.int(0, 2), ok = CT3[c]!.ok;
    const ms = until(r, (rr) => rr.shuffle(['slide', 'press', 'twist', 'rockF', 'rockS'] as Rel[]).slice(0, 4), (x) => x.some((m) => ok.includes(m)) && x.some((m) => !ok.includes(m)));
    return { c, ms };
  },
  scene: ({ c }) => scene2([-5, -3, 5, 3], ...contactPic(CT3[c]!.type, [0, -0.6], 1.2), txt([0, 2.6], CT3[c]!.type, 'accent', 20), txt([-3.6, -2.7], 'tip vs object', 'fixed', 14)),
  widget: ({ ms }) => ({ k: 'pick', options: ms.map(relCard) }),
  truth: ({ c, ms }) => ms.map((m, i) => (CT3[c]!.ok.includes(m) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ c }) => [truthText([3.4, 1.6], CT3[c]!.ok.length === 2 ? 'only rocking' : CT3[c]!.ok.length === 3 ? 'twist and rock' : 'all but press', 18)],
  hints: ({ c }) => [
    [ring([0, -0.3], 0.8)],
    [note([3.4, 1.9], 'blocked: what', 15), note([3.4, 1.45], 'it can push', 15)],
    [note([3.4, 0.8], c === 0 ? 'pushes: normal' : c === 1 ? 'pushes: any force' : 'force + twist', 15)],
    [note([3.4, 0.2], 'rocking never blocked', 15)],
  ],
  misconceptions: [
    { test: (p, { c, ms }) => p.some((i) => !CT3[c]!.ok.includes(ms[i]!)), hint: ({ c }) => [note([-3.3, 2.0], c === 2 ? 'soft pads resist twist' : c === 1 ? 'friction stops sliding' : 'pressing in is blocked', 15)] },
    { test: (p, { c, ms }) => ms.some((m, i) => CT3[c]!.ok.includes(m) && !p.includes(i)), hint: () => [note([-3.3, 2.0], 'nothing pushes against that', 15)] },
  ],
});

const FB_CASES = [
  { space: false, type: 'frictionless', k: 1 }, { space: false, type: 'with friction', k: 2 },
  { space: true, type: 'frictionless', k: 1 }, { space: true, type: 'with friction', k: 3 }, { space: true, type: 'soft finger', k: 4 },
] as const;
const forbidCount = defineProbe<{ c: number }, number>({
  id: 'grasp.velocity-constraint/blocked-count', concept: 'grasp.velocity-constraint', pattern: 'count', prompt: 'How many motion directions does it block?', difficulty: 2,
  generate: (r) => ({ c: r.int(0, 4) }),
  scene: ({ c }) => {
    const C = FB_CASES[c]!;
    return scene2([-5, -3, 5, 3], ...contactPic(C.type, [0, -0.6], 1.2), txt([0, 2.65], C.type, 'accent', 18), txt([0, 2.15], C.space ? 'in space' : 'in plane', 'given', 15),
      txt([-3.6, -2.7], C.space ? '6 motion dims' : '3 motion dims', 'fixed', 14));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ c }) => FB_CASES[c]!.k,
  reveal: ({ c }) => [truthText([3.4, 1.4], `${FB_CASES[c]!.k} blocked`, 22)],
  hints: ({ c }) => {
    const C = FB_CASES[c]!;
    return [
      [box([0, 2.45], 4.2, 1.0)],
      [note([3.4, 1.8], 'one per push', 15)],
      [note([3.4, 1.2], C.type === 'frictionless' ? 'pushes: normal' : C.type === 'soft finger' ? 'force + twist' : 'pushes: any force', 15)],
      [note([3.4, 0.6], C.type === 'frictionless' ? 'just one line' : `force: ${C.space ? 3 : 2} dims`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, { c }) => v === 6 - FB_CASES[c]!.k || (!FB_CASES[c]!.space && v === 3 - FB_CASES[c]!.k), hint: () => [note([-3.3, 1.8], 'count blocked, not free', 15)] },
  ],
});
P.push(allowedVel, softAllows, forbidCount);

// ═════════════ 11. fingers as arms on a palm ═════════════
const FK_BASE: V2 = [-1.6, -2.3];
const fingerPose = (L: number[], q: number[], base: V2 = FK_BASE) => planarFK(L, q.map((x) => x * D), base);
const palmEl = (): El2[] => [poly([[-4.6, -2.3], [4.6, -2.3], [4.6, -2.9], [-4.6, -2.9]], 'fixed', true, 1.5), txt([3.6, -2.6], 'palm', 'fixed', 13)];
const OBJ_C: V2 = [1.2, 0.2];
const whichFrame = defineProbe<{ mover: 'joint' | 'object'; order: number[] }, number>({
  id: 'grasp.finger-kinematics/which-frame', concept: 'grasp.finger-kinematics', pattern: 'pick-picture', prompt: 'Which contact frame moves along?', difficulty: 1,
  generate: (r) => ({ mover: r.pick(['joint', 'object'] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ mover }) => {
    const ik = twoLinkIK(1.8, 1.8, 0 - FK_BASE[0], 0.2 - FK_BASE[1], true)!, fk = planarFK([1.8, 1.8], ik, FK_BASE);
    return scene2([-5, -3, 5, 3.2], ...palmEl(),
      poly(rectPts(2.4, 2, OBJ_C), 'given'), armEl(fk.points, 'given', 11),
      oFrame([0, 0.2], '', 0.7, 135 * D, 'given'), oFrame([0, 0.2], '', 0.9, 0, 'fixed'), txt([-0.9, 1.0], 'F_i', 'given', 16), txt([0.75, -0.25], 'C_i', 'fixed', 16),
      ...(mover === 'joint' ? curl(FK_BASE, 0.6, 20, 150, 'accent', 'turns') : [arr([1.2, 1.5], [2.6, 1.5], 'accent', 'object moves', 3)]),
      txt(addP(FK_BASE, [-1.4, 0.4]), 'S_i: base', 'fixed', 14));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(['F_i', 'C_i', 'both', 'neither'][k]!, 26)) }),
  truth: ({ mover, order }) => order.indexOf(mover === 'joint' ? 0 : 1),
  reveal: ({ mover }) => {
    if (mover === 'object') return [oFrame([0.8, 0.2], '', 0.9, 0, 'truth'), arr([0.15, 0.2], [0.7, 0.2], 'truth', undefined, 2), truthText([2.6, -1.4], 'C rides object', 16)];
    const ik = twoLinkIK(1.8, 1.8, 0 - FK_BASE[0], 0.2 - FK_BASE[1], true)!, fk = planarFK([1.8, 1.8], [ik[0] + 0.25, ik[1]], FK_BASE);
    return [oFrame(fk.tip, 'F_i', 0.7, 135 * D + 0.25, 'truth'), truthText([-3.2, 0.6], 'F rides finger', 16)];
  },
  hints: ({ mover }) => [
    [mover === 'joint' ? ring(FK_BASE, 0.7) : ring([1.9, 1.5], 0.9)],
    [note([-3.4, 1.8], 'F_i: on fingertip', 15)],
    [note([-3.4, 1.3], 'C_i: on object', 15)],
    [mover === 'joint' ? note([-3.4, 0.7], 'who carries it?', 15) : poly(rectPts(2.4, 2, addP(OBJ_C, [0.8, 0])), 'hint', false, 2)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, 2.7], 'they only share a spot', 15)] },
    { test: (p, { mover, order }) => order[p] === (mover === 'joint' ? 1 : 0), hint: ({ mover }) => [note([0, 2.7], mover === 'joint' ? 'C_i is glued to object' : 'F_i is glued to finger', 15)] },
  ],
});

interface TV { q1: number; q2: number; w1: number; w2: number }
const tvGeo = ({ q1, q2, w1, w2 }: TV) => {
  const fk = fingerPose([1.8, 1.5], [q1, q2]), J = planarJacobian([1.8, 1.5], [q1 * D, q2 * D]);
  const v1: V2 = [J[0]![0]! * w1, J[1]![0]! * w1], v2: V2 = [J[0]![1]! * w2, J[1]![1]! * w2];
  return { pts: fk.points as V2[], tip: fk.tip as V2, v1, v2, v: addP(v1, v2) };
};
/** A spin-label offset for joint k that keeps clear of the arm, the tip and the hint arrows. */
const tvLab = (i: TV, k: number): V2 => {
  const g = tvGeo(i), c = g.pts[k]!, r = k === 0 ? 0.55 : 0.5;
  const avoid: V2[] = [];
  for (let s2 = 0; s2 < g.pts.length - 1; s2++) for (let t = 0; t <= 1; t += 0.1) avoid.push(lerpP(g.pts[s2]!, g.pts[s2 + 1]!, t));
  for (let t = 0; t <= 1; t += 0.1) avoid.push(addP(g.tip, mulP(g.v1, t)), addP(addP(g.tip, g.v1), mulP(g.v2, t)), addP(g.tip, mulP(g.v, t)));
  const cands = Array.from({ length: 12 }, (_, j) => mulP(u(j * 30), r + 0.75)).filter((o) => { const p = addP(c, o); return p[0] > -4.4 && p[0] < 4.4 && p[1] > -2.0 && p[1] < 2.9; });
  return cands.reduce((best, o) => { const sc = (q: V2) => Math.min(...avoid.map((a) => dst(addP(c, q), a))); return sc(o) > sc(best) ? o : best; }, cands[0] ?? [r + 0.55, r + 0.15]);
};
const tipVel = defineProbe<TV, V2>({
  id: 'grasp.finger-kinematics/tip-velocity', concept: 'grasp.finger-kinematics', pattern: 'place-vector', prompt: 'Draw the fingertip velocity.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ q1: rr.pick([50, 60, 70, 80, 90, 100]), q2: rr.pick([-70, -50, -30, 30, 50]), w1: rr.pick([-1, -0.5, 0.5, 1]), w2: rr.pick([-1, -0.5, 0.5, 1]) }),
    (i) => { const g = tvGeo(i), e = addP(g.tip, g.v); return lenP(g.v) > 0.6 && e[0] > -4.7 && e[0] < 4.7 && e[1] > -2 && e[1] < 2.9 && g.tip[1] < 2.2; }),
  scene: (i) => {
    const g = tvGeo(i);
    return scene2([-5, -3, 5, 3.2], ...palmEl(), armEl(g.pts, 'given', 12),
      ...spin(g.pts[0]!, i.w1, 'accent', `θ̇_1 = ${n(i.w1)}`, 0.55, tvLab(i, 0)), ...spin(g.pts[1]!, i.w2, 'accent', `θ̇_2 = ${n(i.w2)}`, 0.5, tvLab(i, 1)),
      txt([-3.6, 2.7], 'rad/s; links 1.8, 1.5', 'fixed', 13), txt([3.6, 2.7], 'ccw = +', 'fixed', 13));
  },
  widget: (i) => { const g = tvGeo(i); return { k: 'vector', from: g.tip, start: addP(g.tip, mulP(unitP(subP(g.tip, g.pts[1]!)), 1)), snap: 0.1 }; },
  truth: (i) => { const g = tvGeo(i); return clP(addP(g.tip, g.v)); },
  tolerance: 0.3,
  reveal: (i) => {
    const g = tvGeo(i), off = mulP(unitP(perpP(g.v)), 0.14), e = addP(g.tip, g.v);
    return [arr(g.tip, addP(g.tip, g.v1), 'truth', undefined, 2), arr(addP(g.tip, g.v1), e, 'truth', undefined, 2),
      { k: 'arrow', from: addP(g.tip, off), to: addP(e, off), role: 'truth', width: 3, dash: true, label: 'v_tip' }];
  },
  hints: (i) => {
    const g = tvGeo(i);
    return [
      [ring(g.pts[0]!, 0.6)],
      [nudge(g.tip, addP(g.tip, mulP(unitP(g.v1), 0.9)), 'joint 1 part')],
      [arr(g.tip, addP(g.tip, g.v1), 'hint', 'from θ̇_1', 2.5)],
      [arr(addP(g.tip, g.v1), addP(g.tip, g.v), 'hint', 'from θ̇_2', 2.5), seg(g.tip, addP(g.tip, g.v), 'hint', 1.5, true)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const g = tvGeo(i); return dst(p, addP(g.tip, g.v1)) < 0.3; }, hint: () => [note([0, 2.7], 'joint 2 adds its part', 15)] },
    { test: (p, i) => { const g = tvGeo(i); return dst(p, addP(g.tip, g.v2)) < 0.3; }, hint: () => [note([0, 2.7], 'joint 1 swings everything', 15)] },
    { test: (p, i) => { const g = tvGeo(i); return dst(p, subP(g.tip, g.v)) < 0.3; }, hint: () => [note([0, 2.7], 'check the spin direction', 15)] },
  ],
});

interface PB { k: number; d: number }
const PALM_BASES: V2[] = [[-2.6, -1.6], [0, -1.2], [2.6, -1.6]];
const pbPose = (k: number, d: number) => planarFK([1.3, 1.1], [(90 + (k - 1) * 22 + d) * D, -25 * D], PALM_BASES[k]!);
const placeBase = defineProbe<PB, V2>({
  id: 'grasp.finger-kinematics/place-base', concept: 'grasp.finger-kinematics', pattern: 'place-point', prompt: 'Place the base frame S of this finger.', difficulty: 1,
  generate: (r) => ({ k: r.int(0, 2), d: r.pick([-25, -20, 20, 25]) }),
  scene: ({ k, d }) => {
    const palm: V2[] = [[-3.6, -1.9], [-1.2, -1.4], [1.2, -1.4], [3.6, -1.9], [3.0, -2.9], [-3.0, -2.9]];
    const fingers = [0, 1, 2].map((j) => pbPose(j, 0)), moved = pbPose(k, d);
    const chain = (pts: readonly V2[], role: Role, dash = false): El2[] => [
      ...pts.slice(1).map((p, i) => seg(pts[i]!, p, role, dash ? 2 : 7, dash)), { k: 'dots', pts: pts.slice(1, -1), role, size: 5 } as El2, circ(pts[pts.length - 1]!, 0.12, role, true)];
    const lab = ['finger 1', 'finger 2', 'finger 3'];
    return scene2([-5, -3.2, 5, 3], poly(palm, 'given'), txt([0, -2.4], 'palm', 'fixed', 14),
      ...fingers.flatMap((f, j) => chain(f.points as V2[], j === k ? 'given' : 'fixed')), ...chain(moved.points as V2[], 'accent', true),
      ...fingers.map((f, j) => txt(addP(f.tip as V2, [0, 0.45]), j === k ? 'this finger' : lab[j]!, j === k ? 'accent' : 'fixed', 14)),
      txt([-3.8, 2.6], 'dashed: after a move', 'fixed', 13));
  },
  widget: () => ({ k: 'point', start: [3.8, 1.8], snap: 0.05 }),
  truth: ({ k }) => clP(PALM_BASES[k]!),
  tolerance: 0.25,
  reveal: ({ k }) => [oFrame(PALM_BASES[k]!, 'S', 0.6, PI / 2, 'truth'), truthPoint(PALM_BASES[k]!)],
  hints: ({ k }) => {
    const f = pbPose(k, 0);
    return [
      [ring(f.points[1] as V2, 1.2)],
      [note([3.4, 2.6], 'S stays with palm', 15)],
      [ring(PALM_BASES[k]!, 0.9)],
      [note([3.4, 2.1], 'which never moved?', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => dst(p, pbPose(k, 0).tip as V2) < 0.4 || dst(p, pbPose(k, 0).points[1] as V2) < 0.4, hint: () => [note([0, 2.6], 'that point moves with joints', 15)] },
    { test: (p, { k }) => PALM_BASES.some((b, j) => j !== k && dst(p, b) < 0.4), hint: () => [note([0, 2.6], 'base of another finger', 15)] },
  ],
});
P.push(whichFrame, tipVel, placeBase);

// ═════════════ 12. fingertip velocity seen from the object ═════════════
const CT12: V2 = [0.6, -0.4];
// `obj`: the object seen from the fingertip (v_o − v_f, the book's object-relative-to-finger term) instead of the fingertip seen from the object.
const relV = (obj: boolean, vo: V2, vf: V2): V2 => (obj ? subP(vo, vf) : subP(vf, vo));
const REL_PROMPT = ['Draw the fingertip’s velocity seen from the object.', 'Draw the object’s velocity seen from the fingertip.'];
const bothSlide = defineProbe<{ vo: V2; vf: V2; obj: boolean }, V2>({
  id: 'grasp.contact-relative-velocity/both-slide', concept: 'grasp.contact-relative-velocity', pattern: 'place-vector', prompt: REL_PROMPT[0]!, difficulty: 1,
  promptFor: ({ obj }) => REL_PROMPT[obj ? 1 : 0]!,
  generate: (r) => {
    const vo: V2 = [r.pick([-1, 1, 2]), r.pick([0, 0, 1, -1])];
    const vf: V2 = r() < 0.1 ? vo : until(r, (rr) => [rr.int(-2, 2), rr.int(-1, 2)] as V2, (v) => dst(v, vo) > 0.9 && lenP(v) > 0.5 && [subP(v, vo), subP(vo, v)].every((d) => Math.abs(CT12[1] + d[1]) < 2.8 && Math.abs(CT12[0] + d[0]) < 4.6));
    return { vo, vf, obj: r() < 0.5 };
  },
  scene: ({ vo, vf, obj }) => scene2([-5, -3, 5, 3.2], grid(1),
    poly(rectPts(4, 1.8, [-0.4, -1.3]), 'given'), arr([-1.6, -1.3], addP([-1.6, -1.3], vo), 'accent', 'v_o', 3),
    ...finger(CT12, [0, -1], 'fixed', 0.18, 1.0), arr(addP(CT12, [0, 0.36]), addP(addP(CT12, [0, 0.36]), vf), 'accent', 'v_f', 3),
    txt([-3.6, 2.7], 'cm/s', 'fixed', 14), txt([3.4, 2.7], obj ? 'watcher: fingertip' : 'watcher: object', 'fixed', 14)),
  widget: () => ({ k: 'vector', from: CT12, start: addP(CT12, [-1.5, 1.3]), snap: 0.1 }),
  truth: ({ vo, vf, obj }) => clP(addP(CT12, relV(obj, vo, vf))),
  tolerance: 0.25,
  reveal: ({ vo, vf, obj }) => lenP(subP(vf, vo)) < 1e-9 ? [truthPoint(CT12, 'zero'), truthText([2.6, 2.1], 'no relative motion', 16)]
    : [truthArrow(CT12, addP(CT12, relV(obj, vo, vf)), obj ? 'v_o − v_f' : 'v_f − v_o')],
  hints: ({ vo, vf, obj }) => {
    const A = obj ? vo : vf, B = obj ? vf : vo, mB = obj ? '−v_f' : '−v_o';
    return [
      [ring(addP(CT12, mulP(vf, 0.5)), 0.6), ring(addP([-1.6, -1.3], mulP(vo, 0.5)), 0.6), box([3.4, 2.7], 3.2, 0.55)],
      [arr(CT12, subP(CT12, B), 'hint', mB, 2.5)],
      [ring(addP(CT12, subP(A, B)), 1.0)],
      [seg(CT12, addP(CT12, A), 'hint', 1.5, true), arr(addP(CT12, A), addP(CT12, subP(A, B)), 'hint', mB, 2)],
    ];
  },
  misconceptions: [
    { test: (p, { vo, vf, obj }) => dst(vo, vf) > 0 && dst(p, addP(CT12, relV(!obj, vo, vf))) < 0.3, hint: () => [note([2.6, 2.1], 'opposite sign: swapped viewpoint', 15)] },
    { test: (p, { vo, vf }) => dst(p, addP(CT12, addP(vf, vo))) < 0.3 && lenP(vo) > 0 && lenP(vf) > 0, hint: ({ obj }) => [note([2.6, 2.1], obj ? 'subtract the fingertip’s velocity' : 'subtract the object’s velocity', 15)] },
    { test: (p, { vo, vf, obj }) => dst(p, addP(CT12, obj ? vo : vf)) < 0.3 && lenP(obj ? vf : vo) > 0, hint: () => [note([2.6, 2.1], 'the watcher moves too', 15)] },
  ],
});

interface TO { w: number; a: number; vf: V2; obj: boolean }
const TO_O: V2 = [-1.2, -0.8], TO_R = 1.8;
const toC = (a: number): V2 => addP(TO_O, mulP(u(a), TO_R));
const toRel = (i: TO): V2 => relV(i.obj, wx(i.w, subP(toC(i.a), TO_O)), i.vf);
const turningObject = defineProbe<TO, V2>({
  id: 'grasp.contact-relative-velocity/turning-object', concept: 'grasp.contact-relative-velocity', pattern: 'place-vector', prompt: 'Draw fingertip minus object velocity at contact.', difficulty: 3,
  promptFor: ({ obj }) => (obj ? 'Draw object minus fingertip velocity at contact.' : 'Draw fingertip minus object velocity at contact.'),
  generate: (r) => until(r, (rr) => ({ w: rr.pick([-1, -0.5, 0.5, 1]), a: rr.pick([0, 30, 45, 60, 90]), vf: [rr.int(-2, 2) * 0.5, rr.int(-2, 2) * 0.5] as V2, obj: rr() < 0.5 }), (i) => {
    const rel = toRel(i), e = addP(toC(i.a), rel);
    return lenP(rel) > 0.6 && e[0] > -4.7 && e[0] < 4.7 && e[1] > -2.9 && e[1] < 3 && lenP(i.vf) > 0.4;
  }),
  scene: ({ w, a, vf }) => {
    const c = toC(a), nOut = u(a);
    return scene2([-5, -3, 5, 3.2], circ(TO_O, TO_R, 'given', true), oFrame(TO_O, 'O', 0.5), ...spin(TO_O, w, 'accent', `ω = ${n(w)}`, 0.7, mulP(u(a + 180), 1.3)),
      ...finger(c, mulP(nOut, -1), 'fixed', 0.16, 0.9), arr(c, addP(c, vf), 'accent', 'v_f', 3), seg(TO_O, c, 'fixed', 1.5, true),
      txt(addP(lerpP(TO_O, c, 0.5), mulP(perpP(nOut), 0.3)), '1.8', 'fixed', 13), txt([3.6, 2.7], 'ccw = +', 'fixed', 13));
  },
  widget: ({ a }) => ({ k: 'vector', from: toC(a), start: addP(toC(a), mulP(u(a + 17), 1.33)), snap: 0.1 }),
  truth: (i) => clP(addP(toC(i.a), toRel(i))),
  tolerance: 0.3,
  reveal: (i) => { const c = toC(i.a), vo = wx(i.w, subP(c, TO_O)); return [arr(c, addP(c, vo), 'fixed', 'object point', 2), truthArrow(c, addP(c, toRel(i)), i.obj ? 'v_o − v_f' : 'v_f − v_o')]; },
  hints: (i) => {
    const c = toC(i.a), vo = wx(i.w, subP(c, TO_O)), A = i.obj ? vo : i.vf, B = i.obj ? i.vf : vo;
    return [
      [ring(c, 0.5), ring(TO_O, 0.5)],
      [nudge(c, addP(c, mulP(unitP(vo), 0.9)), 'object point')],
      [arr(c, addP(c, vo), 'hint', 'ω × r', 2.5)],
      [arr(addP(c, A), addP(c, subP(A, B)), 'hint', i.obj ? '−v_f' : '−ω × r', 2)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, addP(toC(i.a), relV(!i.obj, wx(i.w, subP(toC(i.a), TO_O)), i.vf))) < 0.3, hint: () => [note([-3.3, 2.7], 'opposite sign: swapped viewpoint', 15)] },
    { test: (p, { w, a, vf }) => { const c = toC(a); return dst(p, addP(c, addP(vf, wx(w, subP(c, TO_O))))) < 0.3; }, hint: () => [note([-3.3, 2.7], 'subtract, don’t add', 15)] },
    { test: (p, { a, vf, obj }) => !obj && dst(p, addP(toC(a), vf)) < 0.3, hint: () => [note([-3.3, 2.7], 'the contact point moves too', 15)] },
  ],
});

// Which relative velocity vanishes: C rides on the object (V_oc = 0) or S is bolted to the palm (V_ps = 0). The scene shows
// the attachment as a picture (the frame carried along on a dashed ghost), and the cards carry only the symbols.
const TERMS = ['V_{oc}', 'V_{ps}', 'V_{po}', 'V_{sf}', 'V_{pf}', 'V_{pc}'];
const VT_SHIFT: V2[] = [[0.9, 0.55], [1.5, 0]];
const whichTerm = defineProbe<{ q: 0 | 1; opts: number[] }, number>({
  id: 'grasp.contact-relative-velocity/vanishing-term', concept: 'grasp.contact-relative-velocity', pattern: 'pick-picture', prompt: 'Which velocity term is zero here?', difficulty: 2,
  generate: (r) => { const q = r.pick([0, 1] as const); return { q, opts: r.shuffle([q, ...r.shuffle([2, 3, 4, 5]).slice(0, 3)]) }; },
  scene: ({ q }) => {
    const ik = twoLinkIK(1.8, 1.8, 0 - FK_BASE[0], 0.2 - FK_BASE[1], true)!, fk = planarFK([1.8, 1.8], ik, FK_BASE), sh = VT_SHIFT[q]!;
    const ghost = (pts: V2[]): El2 => ({ k: 'polyline', pts: pts.map((p) => addP(p, sh)), closed: true, role: 'fixed', width: 1.5, dash: true });
    return scene2([-5, -3, 5, 3.2], ...palmEl(), oFrame([-4, -2.6], 'P', 0.6), poly(rectPts(2.4, 2, OBJ_C), 'given'), oFrame(OBJ_C, 'O', 0.6),
      armEl(fk.points, 'given', 11), oFrame(FK_BASE, 'S', 0.5, PI / 2, 'fixed'), oFrame([0, 0.2], 'C', 0.6, 0, 'fixed'),
      ...curl(fk.points[1] as V2, 0.45, 200, 320, 'accent'),
      ...(q === 0
        ? [ghost(rectPts(2.4, 2, OBJ_C)), oFrame(addP([0, 0.2], sh), 'C', 0.6, 0, 'accent'), arr(addP(OBJ_C, [0.6, 1.1]), addP(OBJ_C, addP([0.6, 1.1], sh)), 'accent', undefined, 2.5)]
        : [ghost([[-4.6, -2.3], [4.6, -2.3], [4.6, -2.9], [-4.6, -2.9]]), oFrame(addP(FK_BASE, sh), 'S', 0.5, PI / 2, 'accent'), arr([2.0, -2.05], addP([2.0, -2.05], sh), 'accent', undefined, 2.5)]),
      txt([0, 2.75], 'dashed: moved together', 'accent', 16));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((k) => textCard(TERMS[k]!, 28)) }),
  truth: ({ q, opts }) => opts.indexOf(q),
  reveal: ({ q }) => [q === 0 ? oFrame(addP([0, 0.2], VT_SHIFT[0]!), 'C', 0.7, 0, 'truth') : oFrame(addP(FK_BASE, VT_SHIFT[1]!), 'S', 0.6, PI / 2, 'truth'),
    truthText([3.4, 1.8], `${TERMS[q]!} = 0`, 22), truthText([3.4, 1.2], q === 0 ? 'C rides on O' : 'S rides on P', 15)],
  hints: ({ q }) => [
    [q === 0 ? ring(addP([0, 0.2], VT_SHIFT[0]!), 0.6) : ring(addP(FK_BASE, VT_SHIFT[1]!), 0.6)],
    [note([-3.4, 1.8], q === 0 ? 'C carried by O' : 'S carried by P', 15)],
    [note([-3.4, 1.2], 'V_{ab}: b seen from a', 15)],
    [note([-3.4, 0.6], q === 0 ? 'find: C in O' : 'find: S in P', 15)],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 2 || opts[p] === 5, hint: () => [note([0, -1.6], 'the object moves in P', 15)] },
    { test: (p, { opts }) => opts[p] === 3 || opts[p] === 4, hint: () => [note([0, -1.6], 'the joint turns: tip moves', 15)] },
  ],
});
P.push(bothSlide, turningObject, whichTerm);

// ═════════════ 13. one finger's grasp constraint ═════════════
interface FC { ox: number; rx: number; dx: number; h: number; w: number; v: V2 }
const fcC = (i: FC): V2 => [i.ox + i.rx, 0];
const fcS = (i: FC): V2 => [i.ox + i.rx - i.dx, i.h];
const FC_O = (i: FC): V2 => [i.ox, -1.2];
const fcScene = (i: FC, mode: 'turn' | 'slide') => {
  const c = fcC(i), S = fcS(i);
  return scene2([-5, -3, 5, 3],
    poly([[-3.8, 0], [3.8, 0], [3.8, -2.6], [-3.8, -2.6]], 'given'),
    ...(mode === 'turn' ? [oFrame(FC_O(i), 'O', 0.5), ...spin(FC_O(i), i.w, 'accent', `ω = ${n(i.w)}`, 0.6)] : [arr([-2.6, -1.3], addP([-2.6, -1.3], mulP(i.v, 1.4)), 'accent', `v = ${vt(i.v)}`, 3)]),
    armEl([S, addP(c, [0, 0.12])], 'given', 10), 
    seg([S[0], 0], [c[0], 0], 'fixed', 1, true), seg([S[0], 0], S, 'fixed', 1, true), txt([(S[0] + c[0]) / 2, 0.3], `${n(i.dx)}`, 'fixed', 13),
    txt([-3.6, 2.6], 'frictionless tip', 'given', 15), txt([3.4, 2.6], mode === 'turn' ? 'rad/s' : 'm/s', 'fixed', 13));
};
const fcHints = (i: FC, vo: V2): [El2[], El2[], El2[], El2[]] => {
  const c = fcC(i);
  return [
    [ring(c, 0.45)],
    [arr(c, addP(c, mulP(vo, 1.4)), 'hint', 'object point', 2.5)],
    [note([3.4, 2.0], 'match up/down only', 15)],
    [note([3.4, 1.45], `tip up = ${n(i.dx)}·θ̇`, 15), note([3.4, 0.9], `object up = ${n(vo[1], 2)}`, 15)],
  ];
};
const genFC = (r: Rng): FC => until(r, (rr) => ({ ox: rr.int(-4, 4) * 0.5, rx: rr.pick([-2, -1.5, -1, 1, 1.5, 2]), dx: rr.pick([1, 1.5, 2]), h: rr.pick([1.5, 2]), w: rr.pick([-0.4, -0.3, -0.2, 0.2, 0.3, 0.4]), v: [0, 0] as V2 }),
  (i) => Math.abs(fcC(i)[0]) <= 2.5 && fcS(i)[0] >= -4.3 && Math.abs(i.ox) <= 2.5);
const jointRate = defineProbe<FC, number>({
  id: 'grasp.finger-constraint/turning-object', concept: 'grasp.finger-constraint', pattern: 'set-value', prompt: 'Which joint rate keeps the tip in contact?', difficulty: 3,
  generate: genFC,
  scene: (i) => fcScene(i, 'turn'),
  widget: () => ({ k: 'value', min: -1, max: 1, step: 0.05, start: 1, display: 'slider' }),
  truth: (i) => cl((i.w * i.rx) / i.dx),
  tolerance: 0.035,
  reveal: (i) => { const t = (i.w * i.rx) / i.dx; return [...spin(fcS(i), t, 'truth', `θ̇ = ${n(t, 2)}`, 0.45)]; },
  hints: (i) => fcHints(i, wx(i.w, subP(fcC(i), FC_O(i)))),
  misconceptions: [
    { test: (v, i) => Math.abs(v + (i.w * i.rx) / i.dx) < 0.035, hint: () => [note([0, 2.6], 'tip moves the same way', 15)] },
    { test: (v, i) => Math.abs(v - i.w * i.rx) < 0.035 && i.dx !== 1, hint: () => [note([0, 2.6], 'divide by the lever', 15)] },
    { test: (v, i) => Math.abs(v - i.w) < 0.035, hint: () => [note([0, 2.6], 'the contact is off O', 15)] },
  ],
});

const slideRate = defineProbe<FC, number>({
  id: 'grasp.finger-constraint/sliding-object', concept: 'grasp.finger-constraint', pattern: 'set-value', prompt: 'Which joint rate keeps the tip in contact?', difficulty: 2,
  generate: (r) => { const g = genFC(r), tang = r() < 0.25; return { ...g, v: tang ? [r.pick([-1, -0.5, 0.5, 1]), 0] as V2 : [r.pick([-0.5, 0, 0.5]), r.pick([-1, -0.5, 0.5, 1])] as V2 }; },
  scene: (i) => fcScene(i, 'slide'),
  widget: () => ({ k: 'value', min: -1.5, max: 1.5, step: 0.05, start: 1.5, display: 'slider' }),
  truth: (i) => cl(i.v[1] / i.dx),
  tolerance: 0.035,
  reveal: (i) => { const t = i.v[1] / i.dx; return Math.abs(t) < 1e-9 ? [truthText([0, 1.8], 'θ̇ = 0: slides free', 18)] : [...spin(fcS(i), t, 'truth', `θ̇ = ${n(t, 2)}`, 0.45)]; },
  hints: (i) => fcHints(i, i.v),
  misconceptions: [
    { test: (v, i) => i.v[1] === 0 && Math.abs(v) > 0.03, hint: () => [note([0, 2.6], 'sliding along is allowed', 15)] },
    { test: (v, i) => i.v[1] !== 0 && Math.abs(v) < 0.03, hint: () => [note([0, 2.6], 'the face moves up/down', 15)] },
    { test: (v, i) => i.v[1] !== 0 && Math.abs(v + i.v[1] / i.dx) < 0.035, hint: () => [note([0, 2.6], 'tip moves the same way', 15)] },
  ],
});

/** Solve a·c1 + b·c2 = rhs (2×2, Cramer). */
const solve2 = (c1: V2, c2: V2, rhs: V2): [number, number] => { const d = cr2(c1, c2); return [cr2(rhs, c2) / d, cr2(c1, rhs) / d]; };
// A two-link finger touches the top face (y = 0) of a body turning about O; the contact may stick (friction) or slide (frictionless).
interface FT { ox: number; cx: number; w: number; fr: boolean; side: 1 | -1 }
const FT_L: [number, number] = [1.7, 1.5];
const ftGeo = (i: FT) => {
  const O: V2 = [i.ox, -1.2], c: V2 = [i.cx, 0], B: V2 = [i.cx - i.side * 2.1, 2.0];
  const q = twoLinkIK(FT_L[0], FT_L[1], c[0] - B[0], c[1] - B[1], i.side < 0)!, pts = planarFK(FT_L, q, B).points as V2[];
  const v = wx(i.w, subP(c, O)), j1 = perpP(subP(c, pts[0]!)), j2 = perpP(subP(c, pts[1]!)), [t1, t2] = solve2(j1, j2, v);
  return { O, c, B, pts, v, j1, j2, t1, t2 };
};
const ftOk = (i: FT, p: V2) => { const g = ftGeo(i), d = subP(p, g.c); return i.fr ? dst(d, g.v) <= 0.3 : Math.abs(d[1] - g.v[1]) <= 0.2; };
const frictionTip = defineProbe<FT, V2>({
  id: 'grasp.finger-constraint/friction-tip', concept: 'grasp.finger-constraint', pattern: 'place-vector', prompt: 'Draw a tip velocity that keeps this contact.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ ox: rr.int(-3, 3) * 0.5, cx: rr.int(-4, 4) * 0.5, w: rr.pick([-1, -0.75, -0.5, 0.5, 0.75, 1]), fr: rr() < 0.65, side: rr.pick([1, -1] as const) }), (i) => {
    const g = ftGeo(i), e = addP(g.c, g.v);
    return Math.abs(i.cx - i.ox) >= 0.5 && g.pts.every((p) => p[0] > -4.6 && p[0] < 4.6) && g.pts[1]![1] > 0.4 && Math.abs(cr2(g.j1, g.j2)) > 0.8
      && e[0] > -4.6 && e[0] < 4.6 && e[1] > -2.8 && e[1] < 2.9 && Math.abs(g.t1) <= 2 && Math.abs(g.t2) <= 2;
  }),
  scene: (i) => {
    const g = ftGeo(i);
    return scene2([-5, -3, 5, 3.2], grid(1), poly([[-4.2, 0], [4.2, 0], [4.2, -2.7], [-4.2, -2.7]], 'given'), oFrame(g.O, 'O', 0.45), ...spin(g.O, i.w, 'accent', `ω = ${n(i.w)}`, 0.55, [i.cx > i.ox ? -1.3 : 1.3, -0.75]),
      seg(g.O, g.c, 'fixed', 1.5, true), armEl(g.pts, 'given', 10), ...(i.fr ? [coneA(g.c, [0, -1], 30, 0.9)] : []), pt(g.c, 'accent', undefined, 5),
      txt([-3.4, 2.85], i.fr ? 'contact with friction' : 'frictionless tip', 'given', 15), txt([3.4, 2.85], 'm/s; grid 1 m', 'fixed', 13));
  },
  widget: (i) => { const g = ftGeo(i); return { k: 'vector', from: g.c, start: addP(g.c, [i.side * 0.6, -Math.sign(g.v[1]) * 1.1]), snap: 0.1 }; },
  truth: (i) => { const g = ftGeo(i); return clP(addP(g.c, g.v)); },
  judge: (p, i) => { const g = ftGeo(i), d = subP(p, g.c); return { ok: ftOk(i, p), err: i.fr ? dst(d, g.v) : Math.abs(d[1] - g.v[1]) }; },
  reveal: (i) => {
    const g = ftGeo(i), a1 = mulP(g.j1, g.t1), tip = addP(g.c, g.v);
    if (!i.fr) return [truthArrow(g.c, tip), seg([-4.4, tip[1]], [4.4, tip[1]], 'truth', 1.5, true), truthText([3.2, tip[1] + (tip[1] > 2 ? -0.35 : 0.35)], 'any tip here', 15)];
    return [truthArrow(g.c, tip, 'tip = object'), arr(g.c, addP(g.c, a1), 'truth', undefined, 1.5), arr(addP(g.c, a1), tip, 'truth', undefined, 1.5),
      truthText(addP(g.B, [0, 0.45]), `θ̇_1 = ${n(g.t1, 2)}`, 14), truthText(addP(g.pts[1]!, [i.side * 0.9, 0.3]), `θ̇_2 = ${n(g.t2, 2)}`, 14)];
  },
  hints: (i) => {
    const g = ftGeo(i);
    return [
      [ring(g.c, 0.45)],
      [note([-3.4, 2.35], i.fr ? 'stuck: no sliding' : 'sliding is free', 15), nudge(g.c, addP(g.c, mulP(unitP(g.v), 0.8)), 'object point')],
      [seg(g.O, g.c, 'hint', 3), note([3.4, 2.35], 'v = ω × r', 15)],
      i.fr ? [arr(g.c, addP(g.c, [g.v[0], 0]), 'hint', 'sideways', 2.5), arr(g.c, addP(g.c, [0, g.v[1]]), 'hint', 'up/down', 2.5)]
        : [arr(g.c, addP(g.c, [0, g.v[1]]), 'hint', 'match this', 2.5), note([3.4, 1.85], 'sideways: free', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const g = ftGeo(i), d = subP(p, g.c); return i.fr && Math.abs(d[1] - g.v[1]) <= 0.2 && Math.abs(d[0] - g.v[0]) > 0.3; }, hint: () => [note([0, 2.35], 'friction: match sideways too', 15)] },
    { test: (p, i) => { const g = ftGeo(i); return dst(subP(p, g.c), mulP(g.v, -1)) < 0.35; }, hint: () => [note([0, 2.35], 'check the turn direction', 15)] },
    { test: (p, i) => { const g = ftGeo(i); return lenP(subP(p, g.c)) < 0.3; }, hint: () => [note([0, 2.35], 'the contact point moves', 15)] },
  ],
});

const CHAINS = [
  { target: 'g_{s c}', tiles: ['g_{s p}', 'g_{p o}', 'g_{o c}'] },
  { target: 'g_{c s}', tiles: ['g_{c o}', 'g_{o p}', 'g_{p s}'] },
];
const orderTransforms = defineProbe<{ c: number; shown: number[] }, number[]>({
  id: 'grasp.finger-constraint/chain-transforms', concept: 'grasp.finger-constraint', pattern: 'order-steps', prompt: 'Order the transforms to build this one.', difficulty: 2,
  generate: (r) => ({ c: r.int(0, 1), shown: scramble(r, 3) }),
  scene: ({ c }) => {
    const ik = twoLinkIK(1.8, 1.8, 0 - FK_BASE[0], 0.2 - FK_BASE[1], true)!, fk = planarFK([1.8, 1.8], ik, FK_BASE);
    return scene2([-5, -3, 5, 3.2], ...palmEl(), oFrame([-4, -2.6], 'P', 0.6), poly(rectPts(2.4, 2, OBJ_C), 'given'), oFrame(OBJ_C, 'O', 0.6),
      armEl(fk.points, 'fixed', 9), oFrame(FK_BASE, 'S', 0.5, PI / 2), oFrame([0, 0.2], 'C', 0.6, 0),
      txt([-2.4, 2.6], `${CHAINS[c]!.target} = ? ? ?`, 'accent', 24));
  },
  widget: ({ c, shown }) => ({ k: 'order', tiles: shown.map((k) => CHAINS[c]!.tiles[k]!) }),
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!),
  reveal: ({ c }) => [truthText([2.4, 2.6], CHAINS[c]!.tiles.join(' '), 22)],
  hints: ({ c }) => [
    [box([-2.4, 2.6], 4.4, 0.7)],
    [note([2.6, 2.0], 'inner letters match', 14)],
    [note([2.6, 1.5], c === 0 ? 'start from S' : 'start from C', 15)],
    [note([2.6, 1.0], `first: ${CHAINS[c]!.tiles[0]}`, 15)],
  ],
  misconceptions: [
    { test: (p, { c, shown }) => CHAINS[c]!.tiles[shown[p[0]!]!] === CHAINS[c]!.tiles[2], hint: () => [note([0, -1.6], 'that one ends the chain', 15)] },
  ],
});
P.push(jointRate, orderTransforms, slideRate, frictionTip);

// ═════════════ 14. hand Jacobian J_h ═════════════
const HAND_ANG: Record<number, number[]> = { 2: [180, 0], 3: [210, 330, 90], 4: [200, 340, 60, 120] };
const HAND_O: V2 = [-1.8, -0.15], HAND_R = 1.0;
/** k fingers around a disk; finger i has nJ[i] joints. */
const handPic = (k: number, nJ: number[], o: V2 = HAND_O, s = 1, hi = -1, role: Role = 'fixed'): El2[] => {
  const els: El2[] = [circ(o, HAND_R * s, 'given', true)];
  HAND_ANG[k]!.forEach((a, i) => {
    const c = addP(o, mulP(u(a), HAND_R * s)), b = addP(o, mulP(u(a), 2.7 * s)), m = nJ[i]!;
    const pts: V2[] = Array.from({ length: m + 1 }, (_, j) => addP(lerpP(b, c, j / m), mulP(u(a + 90), (j % 2 === 1 ? 0.25 : 0) * s)));
    const rr: Role = i === hi ? 'accent' : role;
    els.push(...pts.slice(1).map((p, j) => seg(pts[j]!, p, rr, 6)), { k: 'dots', pts: pts.slice(0, m), role: rr, size: 5 } as El2, pt(c, 'given', undefined, 4),
      txt(addP(b, mulP(u(a + 90), 0.4 * s)), String(i + 1), rr, 14));
  });
  return els;
};
type BlockK = 'diag' | 'full' | 'lower' | 'anti';
const blockCard = (pat: BlockK, m: number[], nJ: number[]): Scene2 => {
  const R = m.reduce((a, b) => a + b, 0), C = nJ.reduce((a, b) => a + b, 0), cs = Math.min(3.4 / C, 1.7 / R), k = m.length;
  const x0 = (-C * cs) / 2, y0 = (R * cs) / 2;
  const els: El2[] = [];
  let yy = y0;
  m.forEach((mi, i) => {
    let xx = x0;
    nJ.forEach((nj, j) => {
      const on = pat === 'diag' ? i === j : pat === 'full' ? true : pat === 'lower' ? j <= i : j === k - 1 - i;
      els.push(poly([[xx, yy], [xx + nj * cs, yy], [xx + nj * cs, yy - mi * cs], [xx, yy - mi * cs]], on ? 'accent' : 'fixed', on, 1.2));
      if (!on) els.push(txt([xx + (nj * cs) / 2, yy - (mi * cs) / 2], '0', 'fixed', 13));
      xx += nj * cs;
    });
    yy -= mi * cs;
  });
  return card([-2, -1.1, 2, 1.1], ...els);
};
const zeroBlock = defineProbe<{ k: number; m: number; nJ: number[]; ks: BlockK[] }, number>({
  id: 'grasp.hand-jacobian/zero-blocks', concept: 'grasp.hand-jacobian', pattern: 'pick-picture', prompt: 'Which block pattern does J_h have?', difficulty: 2,
  generate: (r) => { const k = r.int(2, 3); return { k, m: r.pick([1, 3, 4]), nJ: Array.from({ length: k }, () => r.int(2, 4)), ks: r.shuffle(['diag', 'full', 'lower', 'anti'] as BlockK[]) }; },
  scene: ({ k, nJ, m }) => scene2([-5, -3, 5, 3], ...handPic(k, nJ),
    txt([2.6, 1.6], 'J_h: rows = contacts', 'given', 15), txt([2.6, 1.0], 'columns = fingers', 'given', 15), txt([2.6, -0.2], `${m} row${m > 1 ? 's' : ''} per contact`, 'fixed', 14)),
  widget: ({ k, m, nJ, ks }) => ({ k: 'choice', options: ks.map((p) => blockCard(p, Array(k).fill(m), nJ)) }),
  truth: ({ ks }) => ks.indexOf('diag'),
  reveal: () => [truthText([2.6, -1.2], 'block diagonal', 20)],
  hints: ({ k, nJ }) => [
    [...handPic(k, nJ, HAND_O, 1, 0, 'fixed').filter((e) => e.role === 'accent').map((e) => ({ ...e, role: 'hint' as Role }))],
    [note([2.6, -1.0], 'finger 1 moves tip 1', 15)],
    [note([2.6, -1.6], 'tip 2? unchanged', 15)],
    [note([2.6, -2.2], 'block (2, 1) = 0', 15)],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks[p] === 'full' || ks[p] === 'lower', hint: () => [note([0, 2.7], 'fingers don’t touch others’ tips', 15)] },
    { test: (p, { ks }) => ks[p] === 'anti', hint: () => [note([0, 2.7], 'finger i pairs contact i', 15)] },
  ],
});

const spinOne = defineProbe<{ k: number; j: number; nJ: number[] }, number[]>({
  id: 'grasp.hand-jacobian/spin-one-joint', concept: 'grasp.hand-jacobian', pattern: 'pick-picture', prompt: 'Which contacts’ rows of J_h θ̇ change?', difficulty: 2,
  generate: (r) => { const k = r.int(3, 4); return { k, j: r.int(0, k - 1), nJ: Array.from({ length: k }, () => r.int(2, 3)) }; },
  scene: ({ k, j, nJ }) => {
    const a = HAND_ANG[k]![j]!, base = addP(HAND_O, mulP(u(a), 2.7));
    return scene2([-5, -3, 5, 3], ...handPic(k, nJ, HAND_O, 1, j), ...curl(base, 0.45, a + 40, a + 160, 'accent'),
      txt([2.6, 1.6], `finger ${j + 1}: joint spins`, 'accent', 15), txt([2.6, 1.0], 'object held still', 'fixed', 14));
  },
  widget: ({ k, nJ }) => ({ k: 'pick', options: Array.from({ length: k }, (_, i) => card([-2.6, -2, 2.6, 2.2], ...handPic(k, nJ, [0, 0.1], 0.62, -1, 'fixed'), circ(addP([0, 0.1], mulP(u(HAND_ANG[k]![i]!), HAND_R * 0.62)), 0.25, 'accent', true), txt([0, -1.75], `contact ${i + 1}`, 'given', 14))) }),
  truth: ({ j }) => [j],
  reveal: ({ k, j }) => [truthPoint(addP(HAND_O, mulP(u(HAND_ANG[k]![j]!), HAND_R)), `contact ${j + 1}`)],
  hints: ({ k, j }) => {
    const a = HAND_ANG[k]![j]!;
    return [
      [ring(addP(HAND_O, mulP(u(a), 2.7)), 0.5)],
      [nudge(addP(HAND_O, mulP(u(a), 2.4)), addP(HAND_O, mulP(u(a), 1.3)), 'moves its tip')],
      [note([2.6, -0.6], 'other fingers still', 15)],
      [mark(addP(HAND_O, mulP(u(a), HAND_R)))],
    ];
  },
  misconceptions: [
    { test: (p, { j }) => p.some((i) => i !== j), hint: () => [note([2.6, -1.6], 'those fingers didn’t move', 15)] },
  ],
});

const CT_M = [{ type: 'frictionless', m: 1 }, { type: 'hard, friction', m: 3 }, { type: 'soft finger', m: 4 }];
const jhSize = defineProbe<{ k: number; nJ: number[]; c: number; ask: 'rows' | 'cols' }, number>({
  id: 'grasp.hand-jacobian/size', concept: 'grasp.hand-jacobian', pattern: 'count', prompt: 'How big is this side of J_h?', difficulty: 2,
  generate: (r) => { const k = r.int(2, 3); return { k, nJ: Array.from({ length: k }, () => r.int(2, 4)), c: r.int(0, 2), ask: r.pick(['rows', 'cols'] as const) }; },
  scene: ({ k, nJ, c, ask }) => scene2([-5, -3, 5, 3], ...handPic(k, nJ),
    txt([2.6, 2.2], 'fingers in 3D', 'fixed', 14), txt([2.6, 1.5], CT_M[c]!.type, 'accent', 18), txt([2.6, 0.9], 'contacts', 'fixed', 14),
    txt([2.6, -0.4], ask === 'rows' ? 'rows of J_h?' : 'columns of J_h?', 'given', 22), txt([2.6, -1.1], 'dots = joints', 'fixed', 13)),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ k, nJ, c, ask }) => (ask === 'rows' ? k * CT_M[c]!.m : nJ.reduce((a, b) => a + b, 0)),
  reveal: ({ k, nJ, c, ask }) => [truthText([2.6, -1.9], ask === 'rows' ? `${k} × ${CT_M[c]!.m} = ${k * CT_M[c]!.m}` : `${nJ.join(' + ')} = ${nJ.reduce((a, b) => a + b, 0)}`, 22)],
  hints: ({ k, nJ, c, ask }) => [
    [ask === 'rows' ? box([2.6, 1.2], 3.6, 1.1) : ring(addP(HAND_O, mulP(u(HAND_ANG[k]![0]!), 2.2)), 0.8)],
    [note([2.6, -1.7], ask === 'rows' ? 'one per block' : 'one per joint', 15)],
    [note([2.6, -2.2], ask === 'rows' ? `${CT_M[c]!.m} per contact` : `finger 1: ${nJ[0]}`, 15)],
    [note([2.6, -2.7], ask === 'rows' ? `${k} contacts` : `${k} fingers`, 15)],
  ],
  misconceptions: [
    { test: (v, { k, nJ, c, ask }) => (ask === 'rows' ? v === nJ.reduce((a, b) => a + b, 0) : v === k * CT_M[c]!.m) && nJ.reduce((a, b) => a + b, 0) !== k * CT_M[c]!.m, hint: ({ ask }) => [note([-1.8, 2.6], ask === 'rows' ? 'rows count contact directions' : 'columns count joints', 15)] },
  ],
});
// ═════════════ one entry of J_h: tip speed from one joint, read along one contact axis ═════════════
interface EC { a: number; psi: number; k: number; ax: 0 | 1 }
const EC_O: V2 = [1.4, 0.3], EC_R = 1.3, EC_B: V2 = [-3.2, -1.9], EC_L: [number, number, number] = [1.8, 1.6, 0.7];
const ecGeo = (i: EC) => {
  const c = addP(EC_O, mulP(u(i.a), EC_R)), nIn = unitP(subP(EC_O, c)), t = perpP(nIn), j3 = subP(c, mulP(u(angOf(nIn) + i.psi), EC_L[2]));
  const q = twoLinkIK(EC_L[0], EC_L[1], j3[0] - EC_B[0], j3[1] - EC_B[1], true), pts = q ? [...(planarFK([EC_L[0], EC_L[1]], q, EC_B).points as V2[]), c] : [EC_B, j3, j3, c];
  const col = perpP(subP(c, pts[i.k]!)), axis = i.ax === 0 ? t : nIn;
  return { c, nIn, t, q, pts, col, axis, val: dotP(col, axis) };
};
const entryAxes = defineProbe<EC, number>({
  id: 'grasp.hand-jacobian/entry-in-contact-axes', concept: 'grasp.hand-jacobian', pattern: 'set-value', prompt: 'Read this entry of the hand Jacobian.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ a: rr.pick([150, 160, 170, 180, 190, 200, 210]), psi: rr.pick([-25, -15, 0, 15, 25]), k: rr.int(0, 2), ax: rr.pick([0, 1] as const) }), (i) => {
    const g = ecGeo(i);
    return !!g.q && g.pts.every((p) => p[0] > -4.8 && p[1] > -2.8 && p[1] < 2.8) && Math.abs(g.val) > 0.15 && Math.abs(g.val) <= 2.9
      && Math.abs(Math.abs(g.val) - lenP(subP(g.c, g.pts[i.k]!))) > 0.15 && Math.abs(g.val - g.col[0]) > 0.15;
  }),
  scene: (i) => {
    const g = ecGeo(i), L = 0.9;
    return scene2([-5, -3, 5, 3], grid(1), circ(EC_O, EC_R, 'given', true), armEl(g.pts, 'fixed', 8),
      ...[0, 1, 2].map((k) => txt(addP(g.pts[k]!, [-0.15, 0.4]), `${k + 1}`, k === i.k ? 'accent' : 'fixed', 14)),
      ...spin(g.pts[i.k]!, 1, 'accent', undefined, 0.3),
      arr(g.c, addP(g.c, mulP(g.t, L)), i.ax === 0 ? 'accent' : 'given', 't', 2.5), arr(g.c, addP(g.c, mulP(g.nIn, L)), i.ax === 1 ? 'accent' : 'given', 'n', 2.5),
      txt([-3.2, 2.6], `θ̇_${i.k + 1} = 1, rest 0`, 'accent', 15), txt([2.6, 2.6], `entry: along ${i.ax === 0 ? 't' : 'n'}`, 'accent', 15), txt([3.6, -2.6], 'grid 1 m', 'fixed', 12));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => cl(ecGeo(i).val),
  tolerance: 0.06,
  reveal: (i) => {
    const g = ecGeo(i), tip = addP(g.c, g.col), foot = addP(g.c, mulP(g.axis, g.val));
    const side = mulP(unitP(perpP(g.axis)), dotP(perpP(g.axis), g.col) > 0 ? -0.5 : 0.5);
    return [seg(subP(g.c, mulP(g.axis, 3)), addP(g.c, mulP(g.axis, 3)), 'fixed', 1, true), truthArrow(g.c, tip, 'tip velocity'), seg(tip, foot, 'truth', 1.5, true),
      arr(g.c, foot, 'truth', undefined, 4), truthText(addP(lerpP(g.c, foot, 0.5), side), n(g.val, 2), 16), seg(g.pts[i.k]!, g.c, 'truth', 1.5, true)];
  },
  hints: (i) => {
    const g = ecGeo(i);
    return [
      [ring(g.pts[i.k]!, 0.4), ring(g.c, 0.35)],
      [seg(g.pts[i.k]!, g.c, 'hint', 2.5), note([-3.2, 2.1], 'lever: joint→tip', 14)],
      [arr(g.c, addP(g.c, g.col), 'hint', 'ω × r', 2.5)],
      [note([2.6, 2.1], `project onto ${i.ax === 0 ? 't' : 'n'}`, 14)],
    ];
  },
  misconceptions: [
    { test: (v, i) => Math.abs(v - ecGeo(i).col[0]) < 0.06, hint: () => [note([0, -2.6], 'use the contact axes', 15)] },
    { test: (v, i) => Math.abs(v + ecGeo(i).val) < 0.06, hint: () => [note([0, -2.6], 'check the sign', 15)] },
    { test: (v, i) => { const g = ecGeo(i); return Math.abs(Math.abs(v) - lenP(subP(g.c, g.pts[i.k]!))) < 0.06; }, hint: () => [note([0, -2.6], 'only one component', 15)] },
  ],
});
P.push(zeroBlock, spinOne, jhSize, entryAxes);

// ═════════════ 15. the grasping constraint ═════════════
interface GC { v: V2; w: number; y2: number }
const GC_O: V2 = [0, -0.3];
const gcC2 = (i: GC): V2 => [1.3, i.y2];
const tipMatch = defineProbe<GC, V2>({
  id: 'grasp.grasping-constraint/tip-velocity', concept: 'grasp.grasping-constraint', pattern: 'place-vector', prompt: 'Draw finger 2’s tip velocity.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ v: [rr.int(-2, 2) * 0.5, rr.int(-2, 2) * 0.5] as V2, w: rr.pick([0, -0.5, 0.5, 1, -1]), y2: rr.pick([-0.9, -0.3, 0.3]) }), (i) => {
    const t = addP(i.v, wx(i.w, subP(gcC2(i), GC_O))), e = addP(gcC2(i), t);
    return lenP(t) > 0.5 && e[0] < 4.7 && e[1] > -2.8 && e[1] < 2.9 && (lenP(i.v) > 0 || i.w !== 0) && dst(e, addP(gcC2(i), [1.13, -0.87])) > 0.8;
  }),
  scene: (i) => {
    const c2 = gcC2(i), c1: V2 = [-1.3, 0.1];
    return scene2([-5, -3, 5, 3.2], poly(rectPts(2.6, 1.8, GC_O), 'given'), oFrame(GC_O, 'O', 0.45),
      ...(lenP(i.v) > 0 ? [arr(GC_O, addP(GC_O, i.v), 'accent', 'v', 3)] : []), ...spin(GC_O, i.w, 'accent', `ω = ${n(i.w)}`, 0.7, [-2.1, 1.3]),
      ...finger(c1, [1, 0], 'fixed', 0.16, 1.4), ...finger(c2, [-1, 0], 'fixed', 0.16, 1.4), txt(addP(c2, [0.9, 0.45]), 'finger 2', 'fixed', 13),
      txt([-3.6, 2.7], 'contacts with friction', 'given', 14), txt([3.6, 2.7], 'ccw = +', 'fixed', 13));
  },
  widget: (i) => ({ k: 'vector', from: gcC2(i), start: addP(gcC2(i), [1.13, -0.87]), snap: 0.1 }),
  truth: (i) => clP(addP(gcC2(i), addP(i.v, wx(i.w, subP(gcC2(i), GC_O))))),
  tolerance: 0.3,
  reveal: (i) => {
    const c2 = gcC2(i), rw = wx(i.w, subP(c2, GC_O)), e = addP(c2, addP(i.v, rw));
    return [seg(GC_O, c2, 'truth', 1.2, true), ...(lenP(i.v) > 0 ? [arr(c2, addP(c2, i.v), 'truth', undefined, 2)] : []), ...(i.w !== 0 ? [arr(addP(c2, i.v), e, 'truth', undefined, 2)] : []),
      truthArrow(c2, e), truthText(addP(e, mulP(unitP(addP(i.v, rw)), 0.45)), 'v + ω×r', 15)];
  },
  hints: (i) => {
    const c2 = gcC2(i), rw = wx(i.w, subP(c2, GC_O));
    return [
      [ring(c2, 0.5)],
      [note([3.4, 2.2], 'tip moves with', 15), note([3.4, 1.75], 'the object point', 15)],
      [arr(c2, addP(c2, i.v), 'hint', undefined, 2.5), note(midOff(c2, addP(c2, i.v), 0.3), 'v part', 14)],
      [seg(GC_O, c2, 'hint', 1.2, true), arr(addP(c2, i.v), addP(c2, addP(i.v, rw)), 'hint', undefined, 2.5), note(midOff(addP(c2, i.v), addP(c2, addP(i.v, rw)), 0.5), 'ω × r part', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.w !== 0 && dst(p, addP(gcC2(i), i.v)) < 0.3, hint: () => [note([0, 2.7], 'the spin moves it too', 15)] },
    { test: (p, i) => dst(p, addP(gcC2(i), subP(i.v, wx(i.w, subP(gcC2(i), GC_O))))) < 0.3 && i.w !== 0, hint: () => [note([0, 2.7], 'check the spin direction', 15)] },
  ],
});

type LiftK = 'follow' | 'stay' | 'drop' | 'one';
const LIFT_B1: V2 = [-4.3, -1.9], LIFT_B2: V2 = [4.3, -1.9];
/** Fingertip spots after the box moves by dv (tips glued to the faces at (±1.2, 0) before). */
const liftTips = (k: LiftK, dv: V2): [V2, V2] => {
  const l: V2 = [-1.2, 0], r: V2 = [1.2, 0];
  if (k === 'follow') return [addP(l, dv), addP(r, dv)];
  if (k === 'stay') return [l, r];
  if (k === 'drop') return [subP(l, dv), subP(r, dv)];
  return [addP(l, dv), r];
};
const liftPose = (k: LiftK, dv: V2): [V2[], V2[]] => {
  const [t1, t2] = liftTips(k, dv);
  const q1 = twoLinkIK(2.3, 2.3, t1[0] - LIFT_B1[0], t1[1] - LIFT_B1[1], true)!, q2 = twoLinkIK(2.3, 2.3, t2[0] - LIFT_B2[0], t2[1] - LIFT_B2[1], false)!;
  return [planarFK([2.3, 2.3], q1, LIFT_B1).points as V2[], planarFK([2.3, 2.3], q2, LIFT_B2).points as V2[]];
};
const dashBox = (c: V2, s = 1): El2 => ({ k: 'polyline', pts: rectPts(2.4, 1.6, c).map((p) => mulP(p, s)), closed: true, role: 'fixed', width: 1.5, dash: true });
const blockRises = defineProbe<{ dv: V2; ks: LiftK[] }, number>({
  id: 'grasp.grasping-constraint/block-rises', concept: 'grasp.grasping-constraint', pattern: 'pick-picture', prompt: 'Which finger motion keeps both contacts?', difficulty: 2,
  generate: (r) => {
    const h = r.pick([0.6, 0.8, 1.0]), dv = r.pick([[0, h], [0, h], [h, 0], [-h, 0], [0.6 * h, 0.6 * h], [-0.6 * h, 0.6 * h]] as V2[]);
    return { dv: clP(dv), ks: r.shuffle(['follow', 'stay', 'drop', 'one'] as LiftK[]) };
  },
  scene: ({ dv }) => {
    const [f1, f2] = liftPose('stay', dv);
    return scene2([-5, -3, 5, 3], poly(rectPts(2.4, 1.6, dv), 'given', true, 2), dashBox([0, 0]), armEl(f1, 'fixed', 11), armEl(f2, 'fixed', 11),
      arr([0, 0], dv, 'accent', undefined, 3), txt([-3.6, 2.7], 'dashed: before', 'fixed', 14), txt([3.6, 2.7], 'tips glued on', 'given', 14),
      txt([0, -2.75], 'fingers: before pose', 'fixed', 13));
  },
  widget: ({ dv, ks }) => ({ k: 'choice', options: ks.map((k) => { const [f1, f2] = liftPose(k, dv), S = (p: V2) => mulP(p, 0.55), [t1, t2] = liftTips(k, dv);
    return card([-2.6, -1.4, 2.6, 1.4], dashBox([0, 0], 0.55), armEl(f1.map(S), 'given', 7), armEl(f2.map(S), 'given', 7), pt(S(t1), 'accent', undefined, 4), pt(S(t2), 'accent', undefined, 4)); }) }),
  truth: ({ ks }) => ks.indexOf('follow'),
  reveal: ({ dv }) => { const [f1, f2] = liftPose('follow', dv); return [poly(rectPts(2.4, 1.6, dv), 'truth', false, 2.5), armEl(f1, 'truth', 8), armEl(f2, 'truth', 8), truthText([0, 2.2], 'tips follow box', 15)]; },
  hints: ({ dv }) => [
    [ring([-1.2, 0], 0.45), ring([1.2, 0], 0.45)],
    [nudge([-1.2, 0], addP([-1.2, 0], dv)), nudge([1.2, 0], addP([1.2, 0], dv)), note([0, 2.2], 'glued spots move', 15)],
    [note([0, -2.25], 'both shift alike', 15)],
    [mark(addP([-1.2, 0], dv)), mark(addP([1.2, 0], dv))],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks[p] === 'stay', hint: () => [note([0, 2.2], 'the faces moved', 15)] },
    { test: (p, { ks }) => ks[p] === 'one', hint: () => [note([0, 2.2], 'both contacts move with it', 15)] },
    { test: (p, { ks }) => ks[p] === 'drop', hint: () => [note([0, 2.2], 'wrong way: follow the box', 15)] },
  ],
});

const SIDE_OPTS = ['θ̇', 'J_h', 'G^T', 'V_po'];
const whichSide = defineProbe<{ mover: 0 | 1; order: number[] }, number>({
  id: 'grasp.grasping-constraint/which-term', concept: 'grasp.grasping-constraint', pattern: 'pick-picture', prompt: 'Which factor holds the violet motion?', difficulty: 1,
  generate: (r) => ({ mover: r.pick([0, 1] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ mover }) => {
    const [f1, f2] = liftPose('stay', [0, 0]);
    return scene2([-5, -3, 5, 3], poly(rectPts(2.4, 1.6, [0, 0]), 'given'), armEl(f1, 'fixed', 10), armEl(f2, 'fixed', 10),
      ...(mover === 0 ? [...curl(LIFT_B1, 0.55, 20, 140, 'accent'), ...curl(LIFT_B2, 0.55, 40, 160, 'accent')] : [arr([0, 0.9], [0, 2.0], 'accent', undefined, 3), ...spin([0, 0], 1, 'accent', undefined, 0.5)]),
      txt([0, 2.6], 'J_h θ̇ = G^T V_po', 'given', 26), txt([-3.6, 1.6], mover === 0 ? 'joints turn' : 'object moves', 'accent', 16));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(SIDE_OPTS[k]!, 28)) }),
  truth: ({ mover, order }) => order.indexOf(mover === 0 ? 0 : 3),
  reveal: ({ mover }) => [truthText(mover === 0 ? [-0.9, 1.9] : [1.6, 1.9], mover === 0 ? 'θ̇' : 'V_po', 24)],
  hints: ({ mover }) => [
    [box([0, 2.6], 5.6, 0.8)],
    [note([3.6, 1.6], 'rates, not maps', 15)],
    [note([3.6, 1.1], mover === 0 ? 'left side' : 'right side', 15)],
    [box(mover === 0 ? [-1.05, 2.6] : [1.15, 2.6], 2.2, 0.7)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1 || order[p] === 2, hint: () => [note([0, -2.3], 'maps hold geometry, not speed', 15)] },
    { test: (p, { mover, order }) => order[p] === (mover === 0 ? 3 : 0), hint: ({ mover }) => [note([0, -2.3], mover === 0 ? 'V_po is the object’s' : 'θ̇ is the joints’', 15)] },
  ],
});
P.push(tipMatch, blockRises, whichSide);

// ═════════════ 16. manipulable grasp ═════════════
type FV = 'H' | 'V' | '2J';
type BoxMove = 'up' | 'down' | 'left' | 'right' | 'ccw' | 'cw';
const FOLLOW: Record<FV, BoxMove[]> = { H: ['up', 'down', 'ccw', 'cw'], V: ['left', 'right'], '2J': ['up', 'down', 'left', 'right', 'ccw', 'cw'] };
const fvChains = (v: FV): [V2[], V2[]] => {
  if (v === 'H') return [[[-3.3, 0], [-1.2, 0]], [[3.3, 0], [1.2, 0]]];
  if (v === 'V') return [[[-1.5, 2.4], [-1.2, 0]], [[1.5, 2.4], [1.2, 0]]];
  const q1 = twoLinkIK(1.9, 1.9, -1.2 + 3.3, 0 + 2.2, true)!, q2 = twoLinkIK(1.9, 1.9, 1.2 - 3.3, 0 + 2.2, false)!;
  return [planarFK([1.9, 1.9], q1, [-3.3, -2.2]).points as V2[], planarFK([1.9, 1.9], q2, [3.3, -2.2]).points as V2[]];
};
const fvEls = (v: FV, s = 1, w = 10): El2[] => { const [a, b] = fvChains(v); return [poly(rectPts(2.4, 1.6).map((p) => mulP(p, s)), 'given'), armEl(a.map((p) => mulP(p, s)), 'fixed', w), armEl(b.map((p) => mulP(p, s)), 'fixed', w)]; };
const moveEl = (m: BoxMove, s = 1): El2[] => {
  const d: Record<string, V2> = { up: [0, 1], down: [0, -1], left: [-1, 0], right: [1, 0] };
  if (m === 'ccw' || m === 'cw') return spin([0, 0], m === 'ccw' ? 1 : -1, 'accent', undefined, 0.5 * s);
  return [arr(mulP(d[m]!, -0.5 * s), mulP(d[m]!, 0.9 * s), 'accent', undefined, 3)];
};
const MOVE_TXT: Record<BoxMove, string> = { up: 'up', down: 'down', left: 'left', right: 'right', ccw: 'turn ccw', cw: 'turn cw' };
const followDirs = defineProbe<{ v: FV; ms: BoxMove[] }, number[]>({
  id: 'grasp.manipulable-grasp/follow-directions', concept: 'grasp.manipulable-grasp', pattern: 'pick-picture', prompt: 'Pick every box motion the fingers can follow.', difficulty: 3,
  generate: (r) => {
    const v = r.pick(['H', 'V', 'H', 'V', '2J'] as FV[]);
    const ms = until(r, (rr) => rr.shuffle(['up', 'down', 'left', 'right', 'ccw', 'cw'] as BoxMove[]).slice(0, 4), (x) => x.some((m) => FOLLOW[v].includes(m)) && (v === '2J' || x.some((m) => !FOLLOW[v].includes(m))));
    return { v, ms };
  },
  scene: ({ v }) => scene2([-5, -3, 5, 3], ...fvEls(v), pt([-1.2, 0], 'accent', undefined, 5), pt([1.2, 0], 'accent', undefined, 5),
    txt([-3.6, 2.7], 'hard contacts', 'given', 15), txt([3.6, 2.7], 'dots = joints', 'fixed', 13)),
  widget: ({ v, ms }) => ({ k: 'pick', options: ms.map((m) => card([-2.6, -1.9, 2.6, 2.0], ...fvEls(v, 0.55, 6), ...moveEl(m, 1), txt([0, -1.65], MOVE_TXT[m], 'given', 14))) }),
  truth: ({ v, ms }) => ms.map((m, i) => (FOLLOW[v].includes(m) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ v }) => [truthText([0, -2.6], v === 'H' ? 'tips: up/down only' : v === 'V' ? 'tips: sideways only' : 'tips: any way', 16)],
  hints: ({ v }) => {
    const [a, b] = fvChains(v), tipDirs = (ch: V2[]): V2[] => ch.slice(0, -1).map((j) => unitP(perpP(subP(ch[ch.length - 1]!, j))));
    const dbl = (p: V2, d: V2): El2[] => [arr(p, addP(p, mulP(d, 0.8)), 'hint', undefined, 2), arr(p, subP(p, mulP(d, 0.8)), 'hint', undefined, 2)];
    return [
      [ring([-1.2, 0], 0.4), ring([1.2, 0], 0.4)],
      [...tipDirs(a).flatMap((d) => dbl(a[a.length - 1]!, d)), ...tipDirs(b).flatMap((d) => dbl(b[b.length - 1]!, d))],
      [note([0, 2.2], 'contacts ride box', 15)],
      [note([0, 1.6], 'turn: sides vertical', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { v, ms }) => p.some((i) => !FOLLOW[v].includes(ms[i]!)), hint: () => [note([0, -2.6], 'a tip can’t move that way', 15)] },
    { test: (p, { v, ms }) => ms.some((m, i) => FOLLOW[v].includes(m) && !p.includes(i)), hint: () => [note([0, -2.6], 'both tips can do it', 15)] },
  ],
});

type RangeK = 'lineIn' | 'linePierce' | 'planes';
const RANGE_ANS: Record<RangeK, number> = { lineIn: 0, planes: 1, linePierce: 2 };
const RANGE_OPTS = ['all of it', 'a line', 'only 0'];
const NJ: V3[] = [[0, 0, 1], [0.3, 0, 0.954], [0, 0.34, 0.94], [-0.26, 0.26, 0.93]];
const rangeMeet = defineProbe<{ k: RangeK; nj: number; t: number; order: number[] }, number>({
  id: 'grasp.manipulable-grasp/ranges-meet', concept: 'grasp.manipulable-grasp', pattern: 'pick-picture', prompt: 'How much of R(Gᵀ) lies in R(J_h)?', difficulty: 3,
  generate: (r) => ({ k: r.pick(['lineIn', 'linePierce', 'planes'] as RangeK[]), nj: r.int(0, 3), t: r.int(0, 5) * 60, order: r.shuffle([0, 1, 2]) }),
  scene: ({ k, nj, t }) => {
    const nn = NJ[nj]!, a: V3 = v3n([Math.cos(t * D), Math.sin(t * D), 0]);
    const inPlane = v3n(sub3(a, mul3(nn, dot3v(a, nn))));
    const pierce = v3n(add3(mul3(inPlane, 0.5), mul3(nn, 1)));
    const n2 = v3n(add3(mul3(nn, 0.5), mul3(v3n(cross3v(nn, inPlane)), 1)));
    const O: V3 = [0, 0, 1];
    return scene3([
      { k: 'plane3', point: O, normal: nn, size: 3, role: 'fixed', opacity: 0.45 },
      ...(k === 'planes' ? [{ k: 'plane3', point: O, normal: n2, size: 2.6, role: 'accent', opacity: 0.35 } as El3]
        : [{ k: 'axis3', point: O, dir: k === 'lineIn' ? inPlane : pierce, length: 3.2, role: 'accent', solid: true, width: 3 } as El3]),
      { k: 'point3', at: O, role: 'given', size: 0.05 },
      { k: 'text3', at: [1.6, -1.2, 1], text: 'R(J_h): fingers', size: 15, role: 'fixed' },
      { k: 'text3', at: [-1.4, 1.2, 2.4], text: 'R(G^T): needed', size: 15, role: 'accent' },
    ], { distance: 5.6, target: O, yaw: 0.7, pitch: 0.45 });
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(RANGE_OPTS[k]!, 24)) }),
  truth: ({ k, order }) => order.indexOf(RANGE_ANS[k]),
  reveal: ({ k }) => [{ k: 'text3', at: [0, 0, 2.6], text: k === 'lineIn' ? 'all: manipulable' : 'not manipulable', role: 'truth', size: 18 }],
  hints: ({ k }) => [
    [ring3([0, 0, 1], 0.2)],
    [note3([0, 0, 2.7], 'violet inside silver?')],
    [note3([0, 0, 0.0], k === 'planes' ? 'two planes cross' : 'lies flat?')],
    [note3([0, 0, -0.35], k === 'planes' ? 'where they cross' : 'or poke through?')],
  ],
  misconceptions: [
    { test: (p, { k, order }) => k !== 'lineIn' && order[p] === 0, hint: () => [note3([0, 0, 2.9], 'part sticks out of silver')] },
    { test: (p, { k, order }) => k === 'lineIn' && order[p] !== 0, hint: () => [note3([0, 0, 2.9], 'the line lies inside')] },
  ],
});

const DESIGNS: [number, number][] = [[1, 1], [1, 2], [2, 2], [0, 3]];
const designEls = (d: [number, number], s = 1): El2[] => {
  const ch = (n: number, side: number): El2[] => {
    const tip: V2 = [side * 1.2, 0], base: V2 = [side * 3.2, -1.6];
    if (n === 0) return [seg(mulP(base, s), mulP(tip, s), 'fixed', 9), poly(([[side * 3.4, -1.8], [side * 3.0, -1.8], [side * 3.0, -1.4], [side * 3.4, -1.4]] as V2[]).map((p) => mulP(p, s)), 'fixed', true, 1)];
    const pts: V2[] = Array.from({ length: n + 1 }, (_, j) => addP(lerpP(base, tip, j / n), [0, j > 0 && j < n ? 0.6 : 0]));
    return [armEl(pts.map((p) => mulP(p, s)), 'fixed', 6 + 3 * s)];
  };
  return [poly(rectPts(2.4, 1.6).map((p) => mulP(p, s)), 'given'), ...ch(d[0], -1), ...ch(d[1], 1)];
};
const fingerDesign = defineProbe<{ order: number[] }, number>({
  id: 'grasp.manipulable-grasp/finger-design', concept: 'grasp.manipulable-grasp', pattern: 'pick-picture', prompt: 'Which design can follow every box motion?', difficulty: 2,
  generate: (r) => ({ order: r.shuffle([0, 1, 2, 3]) }),
  scene: () => scene2([-5, -3, 5, 3], poly(rectPts(2.4, 1.6), 'given'), pt([-1.2, 0], 'accent', undefined, 5), pt([1.2, 0], 'accent', undefined, 5),
    arr([0, 0.9], [0, 1.9], 'accent', undefined, 3), arr([1.3, 1.2], [2.3, 1.2], 'accent', undefined, 3), ...spin([0, 0], 1, 'accent', undefined, 0.45),
    txt([0, 2.6], 'any planar motion', 'given', 16), txt([-3.6, -2.6], 'hard contacts', 'fixed', 14)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => card([-3.6, -2.2, 3.6, 1.4], ...designEls(DESIGNS[k]!, 1), txt([0, -1.95], `${DESIGNS[k]![0]} + ${DESIGNS[k]![1]} joints`, 'given', 14))) }),
  truth: ({ order }) => order.indexOf(2),
  reveal: () => [...designEls([2, 2], 0.8).map((e) => (e.role === 'fixed' ? { ...e, role: 'truth' as Role } : e)), truthText([3.6, -2.6], '2 + 2', 20)],
  hints: () => [
    [ring([-1.2, 0], 0.4), ring([1.2, 0], 0.4)],
    [note([-3.5, 1.6], 'each tip moves', 15), note([-3.5, 1.1], 'in 2 directions', 15)],
    [note([-3.5, 0.3], '1 joint: 1 way', 15)],
    [note([-3.5, -0.5], 'a post can’t move', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1 || order[p] === 0, hint: () => [note([0, -2.6], 'a one-joint tip moves one way', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, -2.6], 'the post can’t follow', 15)] },
  ],
});
P.push(followDirs, rangeMeet, fingerDesign);

// ═════════════ 17. finger motions that move nothing ═════════════
interface SL { b: V2; psi: number; delta: number }
const slBox = (i: SL) => rectPts(2.4, 1.6, i.b, i.psi);
const slC = (i: SL): V2 => addP(i.b, rotP([-1.2, 0], i.psi));
const spinLast = defineProbe<SL, { t: number; x: number; y: number }>({
  id: 'grasp.hand-internal-motion/spin-last-joint', concept: 'grasp.hand-internal-motion', pattern: 'place-frame', prompt: 'Where is the box after the spin?', difficulty: 2,
  generate: (r) => ({ b: [r.int(-1, 2) * 0.5, r.int(-1, 1) * 0.5], psi: r.pick([-20, -10, 0, 10, 20]), delta: r.pick([-45, -35, 35, 45]) }),
  scene: (i) => {
    const c = slC(i), dirOut = rotP([-1, 0], i.psi), c2 = addP(i.b, rotP([1.2, 0], i.psi));
    const elbow = addP(c, mulP(rotP(dirOut, -i.delta * 0.0 + 0), 1.4)), elbowNew = addP(c, mulP(rotP(dirOut, i.delta), 1.4));
    return scene2([-5, -3, 5, 3],
      poly(slBox(i), 'given'), oFrame(i.b, 'B', 0.6, i.psi * D),
      seg(elbow, c, 'fixed', 2, true), armEl([addP(elbowNew, mulP(rotP(dirOut, i.delta + 30), 1.3)), elbowNew, c], 'fixed', 10), circ(c, 0.2, 'accent', true),
      ...curl(c, 0.75, angOf(dirOut), angOf(dirOut) + i.delta, 'accent'), txt(addP(c, mulP(rotP(dirOut, i.delta / 2), 1.2)), `${Math.abs(i.delta)}°`, 'accent', 14),
      armEl([addP(c2, rotP([2.6, 0.9], i.psi)), addP(c2, rotP([1.4, 0], i.psi)), c2], 'fixed', 10),
      txt([-3.6, 2.7], 'top view', 'fixed', 14), txt([0, 2.7], 'last joint spins', 'given', 15),
      txt([3.6, 2.7], 'soft tips', 'given', 14));
  },
  widget: (i) => ({ k: 'frame', start: { t: (i.psi + i.delta) * D, x: i.b[0] + 1.0, y: i.b[1] + 0.8 }, snap: { pos: 0.05, ang: 5 * D } }),
  truth: (i) => ({ t: i.psi * D, x: i.b[0], y: i.b[1] }),
  live: (_i, p) => [poly(rectPts(2.4, 1.6, [p.x, p.y], p.t / D), 'accent', false, 2)],
  reveal: (i) => [{ k: 'frame', pose: { t: i.psi * D, x: i.b[0], y: i.b[1] }, role: 'truth', label: 'no move' }, poly(slBox(i), 'truth', false, 3)],
  hints: (i) => [
    [ring(slC(i), 0.45)],
    [note([-3.4, -2.2], 'axis through contact', 15)],
    [note([-3.4, -2.7], 'contact stays put', 15)],
    [note([2.6, -2.5], 'box not pushed', 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(wrapD(p.t / D - i.psi - i.delta)) < 8, hint: () => [note([0, -2.6], 'the tip rocks in place', 15)] },
    { test: (p, i) => Math.hypot(p.x - i.b[0], p.y - i.b[1]) > 0.3, hint: () => [note([0, -2.6], 'nothing pushed the box', 15)] },
  ],
});

const v3n = (a: V3): V3 => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const add3 = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub3 = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul3 = (a: V3, s: number): V3 => [a[0] * s, a[1] * s, a[2] * s];
const dot3v = (a: V3, b: V3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross3v = (a: V3, b: V3): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

const NULL_AB: [number, number][] = [];
for (let a = -3; a <= 3; a++) for (let b = -3; b <= 3; b++) {
  if (a === 0 || b === 0) continue;
  const ang = ((Math.atan2(-a, b) / D) % 180 + 180) % 180;
  if (Math.abs(ang - 135) > 15) NULL_AB.push([a, b]);
}
const nullDir = ([a, b]: [number, number]): V2 => { const d = unitP([b, -a]); return d[1] < 0 || (d[1] === 0 && d[0] < 0) ? mulP(d, -1) : d; };
const nullLine = defineProbe<{ ab: [number, number] }, V2>({
  id: 'grasp.hand-internal-motion/null-line', concept: 'grasp.hand-internal-motion', pattern: 'place-point', prompt: 'Aim the line of rates that move nothing.', difficulty: 3,
  generate: (r) => ({ ab: r.pick(NULL_AB) }),
  scene: ({ ab }) => scene2([-4.5, -3, 4.5, 3], grid(1, 1), txt([4.1, -0.35], 'θ̇_1', 'fixed', 15), txt([0.4, 2.7], 'θ̇_2', 'fixed', 15),
    txt([-2.4, 2.55], `J_h = [${ab[0]}, ${ab[1]}]`, 'accent', 20), txt([-3.2, 1.9], 'contact speed', 'fixed', 13)),
  widget: ({ ab }) => ({ k: 'point', start: clP(mulP(unitP(rotP(nullDir(ab), 60)), 2)), snap: 0.1, through: [0, 0] }),
  truth: ({ ab }) => clP(mulP(nullDir(ab), 2.5)),
  judge: (p, { ab }) => { const L = lenP(p), d = Math.abs(wrapD(2 * (angOf(p) - angOf(nullDir(ab))))) / 2; return { ok: L >= 0.4 && d < 6, err: d / 6 + Math.max(0, 0.4 - L) }; },
  reveal: ({ ab }) => [seg(mulP(nullDir(ab), -4), mulP(nullDir(ab), 4), 'truth', 3), truthText(addP(mulP(nullDir(ab), 2.5), [0.6, 0.3]), `${ab[0]}θ̇_1 + ${pn(ab[1], 0)}θ̇_2 = 0`, 15)],
  hints: ({ ab }) => [
    [box([-2.3, 2.55], 2.4, 0.7)],
    [note([2.6, 2.6], 'J_h θ̇ = 0', 16)],
    [arr([0, 0], mulP(unitP([ab[0], ab[1]]), 1.8), 'hint', 'row', 2.5), note([2.6, 2.05], 'line ⟂ row', 15)],
    [note([2.6, 1.5], `θ̇_1 = 1: ${ab[0]} + ${pn(ab[1], 0)}θ̇_2 = 0`, 14)],
  ],
  misconceptions: [
    { test: (p, { ab }) => lenP(p) > 0.4 && Math.abs(wrapD(2 * (angOf(p) - angOf([ab[0], ab[1]])))) / 2 < 8, hint: () => [note([0, -2.6], 'that row direction moves', 15)] },
  ],
});

const IM_TYPES = [{ type: 'frictionless', m: 1 }, { type: 'hard point', m: 3 }, { type: 'soft finger', m: 4 }];
const IM_TIP: V2 = [0, -1.0]; // centre of the box's top face
/** An n-joint finger from the upper left down to the contact on the box top. */
const imPts = (n: number): V2[] => {
  const B: V2 = [-4.0, 2.1];
  return Array.from({ length: n + 1 }, (_, k) => { const t = k / n, p = lerpP(B, IM_TIP, t); return k === 0 || k === n ? p : addP(p, mulP([0.55, 0.75], Math.sin(t * PI) * (k % 2 ? 1 : 0.55))); });
};
const imBlocked = (k: number): El2[] => {
  const t = IM_TIP, dirs: V2[] = k === 0 ? [[0, -1]] : [[0, -1], [1, 0], unitP(ob(0, 1, 0))];
  return [...dirs.map((d) => arr(addP(t, mulP(d, 0.15)), addP(t, mulP(d, 0.95)), 'hint', undefined, 2.5)), ...(k === 2 ? curl(addP(t, [0, -0.1]), 0.55, -40, 220, 'hint') : [])];
};
const moreInternal = defineProbe<{ k: number; n: number }, number>({
  id: 'grasp.hand-internal-motion/contact-type', concept: 'grasp.hand-internal-motion', pattern: 'count', prompt: 'How many internal motions does this finger have?', difficulty: 2,
  generate: (r) => { const k = r.int(0, 2); return { k, n: r.int(IM_TYPES[k]!.m + 1, 7) }; },
  scene: ({ k, n: nj }) => {
    const pts = imPts(nj), T = IM_TYPES[k]!;
    return scene2([-5, -3, 5, 3], ...boxOb(2.4, 1.6, 1.2, [0, -1.6]),
      ...(k > 0 ? [coneA(IM_TIP, [0, -1], 26, 0.55)] : []), armEl(pts, 'fixed', 9), circ(IM_TIP, 0.16, 'accent', true),
      ...(k === 2 ? curl(addP(IM_TIP, [0, 0.05]), 0.4, -40, 220, 'accent') : []),
      txt([2.9, 2.4], `finger: ${nj} joints`, 'given', 16), txt([2.9, 1.7], T.type, 'accent', 20), txt([2.9, 1.1], 'in 3D', 'fixed', 14));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ k, n: nj }) => Math.max(0, nj - IM_TYPES[k]!.m),
  reveal: ({ k, n: nj }) => [...imBlocked(k).map((e) => ({ ...e, role: 'truth' as Role })), truthText([2.9, -0.4], `${nj} − ${IM_TYPES[k]!.m} = ${Math.max(0, nj - IM_TYPES[k]!.m)}`, 22)],
  hints: ({ k, n: nj }) => [
    [ring(IM_TIP, 0.45)],
    [note([2.9, 0.45], 'joints − blocked', 15)],
    [...imPts(nj).slice(0, nj).map((p) => mark(p)), note([2.9, -0.1], `${nj} joints`, 15)],
    [...imBlocked(k), note([2.9, -0.65], k === 2 ? 'arrows + twist' : 'count arrows', 15)],
  ],
  misconceptions: [
    { test: (v, { n: nj }) => v === nj, hint: () => [note([0, 2.6], 'the contact blocks some', 15)] },
    { test: (v, { k }) => v === IM_TYPES[k]!.m, hint: () => [note([0, 2.6], 'free ones, not blocked ones', 15)] },
    { test: (v, { k, n: nj }) => v !== nj - IM_TYPES[k]!.m && IM_TYPES.some((T) => v === nj - T.m), hint: ({ k }) => [note([0, 2.6], k === 2 ? 'soft also blocks twist' : k === 1 ? 'friction blocks sliding too' : 'no friction: only pressing', 15)] },
  ],
});
P.push(spinLast, nullLine, moreInternal);

// ═════════════ 18. joint torques from contact forces ═════════════
interface TT { d1: V2; d2: V2; f: V2 }
const TT_J1: V2 = [-4.2, -2], TT_O: V2 = [3, 0], TT_S = 0.5;
const ttGeo = (i: TT) => { const j2 = addP(TT_J1, i.d1), tip = addP(j2, i.d2); return { j2, tip, t1: cr2(subP(tip, TT_J1), i.f), t2: cr2(subP(tip, j2), i.f) }; };
const tPlane = (): El2[] => [
  ...[-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2].flatMap((k) => [seg(addP(TT_O, [k, -2.2]), addP(TT_O, [k, 2.2]), 'fixed', 0.6), seg(addP(TT_O, [-2.2, k]), addP(TT_O, [2.2, k]), 'fixed', 0.6)]),
  arr(addP(TT_O, [-2.3, 0]), addP(TT_O, [2.4, 0]), 'fixed', undefined, 1.5), arr(addP(TT_O, [0, -2.3]), addP(TT_O, [0, 2.4]), 'fixed', undefined, 1.5),
  txt(addP(TT_O, [2.3, -0.35]), 'τ_1', 'fixed', 15), txt(addP(TT_O, [0.4, 2.4]), 'τ_2', 'fixed', 15),
  ...[-2, 2].flatMap((k) => [txt(addP(TT_O, [k, -0.3]), String(k / TT_S), 'fixed', 12), txt(addP(TT_O, [-0.3, k]), String(k / TT_S), 'fixed', 12)]),
];
/** The 1 m world grid, kept left of the τ plane so the two grids never overlap. */
const ttWorldGrid = (): El2[] => [
  ...[-5, -4, -3, -2, -1, 0].map((x) => seg([x, -3], [x, 3], 'fixed', 0.6)),
  ...[-3, -2, -1, 0, 1, 2, 3].map((y) => seg([-5.5, y], [0.4, y], 'fixed', 0.6)),
];
const twoTorques = defineProbe<TT, V2>({
  id: 'grasp.contact-joint-torques/two-torques', concept: 'grasp.contact-joint-torques', pattern: 'place-point', prompt: 'Place (τ₁, τ₂) that makes this push.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ d1: rr.pick([[1, 2], [2, 2], [0, 2], [2, 1], [1, 3]] as V2[]), d2: rr.pick([[2, 0], [1, -1], [2, 1], [1, 1], [2, -1]] as V2[]), f: rr.pick([[1, 0], [-1, 0], [0, 1], [0, -1]] as V2[]) }),
    (i) => { const g = ttGeo(i); return g.t1 !== g.t2 && (g.t1 !== 0 || g.t2 !== 0) && Math.abs(g.t1) <= 4 && Math.abs(g.t2) <= 4 && g.tip[0] <= 0.2; }),
  scene: (i) => {
    const g = ttGeo(i), face = addP(g.tip, mulP(i.f, 0.12)), side = perpP(i.f);
    return scene2([-5.5, -3, 5.5, 3], ...ttWorldGrid(), armEl([TT_J1, g.j2, g.tip], 'given', 11),
      poly([addP(face, mulP(side, 0.7)), addP(face, mulP(side, -0.7)), addP(addP(face, mulP(side, -0.7)), mulP(i.f, 0.6)), addP(addP(face, mulP(side, 0.7)), mulP(i.f, 0.6))], 'fixed', true, 1.5),
      arr(subP(g.tip, mulP(i.f, 1.1)), subP(g.tip, mulP(i.f, 0.15)), 'accent', '1 N push', 3),
      txt(addP(TT_J1, [-0.5, -0.5]), '1', 'fixed', 13), txt(addP(g.j2, [-0.4, 0.3]), '2', 'fixed', 13),
      ...tPlane(), txt([-3.2, 2.7], 'grid 1 m', 'fixed', 13));
  },
  widget: () => ({ k: 'point', start: TT_O, snap: 0.25 }),
  truth: (i) => { const g = ttGeo(i); return clP(addP(TT_O, [g.t1 * TT_S, g.t2 * TT_S])); },
  tolerance: 0.2,
  reveal: (i) => {
    const g = ttGeo(i), foot = (p: V2) => addP(g.tip, mulP(i.f, dotP(subP(p, g.tip), i.f))), P = addP(TT_O, [g.t1 * TT_S, g.t2 * TT_S]);
    return [truthPoint(P, `(${g.t1}, ${g.t2})`), seg(TT_J1, foot(TT_J1), 'truth', 3), seg(g.j2, foot(g.j2), 'truth', 3),
      txt(addP(TT_J1, [0.5, 0.45]), `τ_1 = ${n(g.t1)}`, 'truth', 14), txt(addP(g.j2, [0.55, 0.45]), `τ_2 = ${n(g.t2)}`, 'truth', 14),
      seg([P[0], TT_O[1]], P, 'truth', 1.5, true), seg([TT_O[0], P[1]], P, 'truth', 1.5, true)];
  },
  hints: (i) => {
    const g = ttGeo(i), foot = (p: V2) => addP(g.tip, mulP(i.f, dotP(subP(p, g.tip), i.f)));
    return [
      [ring(TT_J1, 0.45), ring(g.j2, 0.45)],
      [seg(subP(g.tip, mulP(i.f, 6)), addP(g.tip, mulP(i.f, 6)), 'hint', 2, true)],
      [seg(TT_J1, foot(TT_J1), 'hint', 3), seg(g.j2, foot(g.j2), 'hint', 3), note([-3.2, 2.2], 'arm × push', 15)],
      [note([-3.2, 1.6], `τ_1 = ${n(g.t1)}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const g = ttGeo(i); return dst(p, addP(TT_O, [g.t2 * TT_S, g.t1 * TT_S])) < 0.2; }, hint: () => [note([0, -2.7], 'τ₁ belongs to joint 1', 15)] },
    { test: (p, i) => { const g = ttGeo(i); return dst(p, addP(TT_O, [-g.t1 * TT_S, -g.t2 * TT_S])) < 0.2; }, hint: () => [note([0, -2.7], 'ccw torque is positive', 15)] },
  ],
});

const DF_K = [-1, -0.75, -0.5, 0.5, 0.75, 1];
const doubleForce = defineProbe<{ k: number; j: number }, number[]>({
  id: 'grasp.contact-joint-torques/torque-vs-push', concept: 'grasp.contact-joint-torques', pattern: 'sketch-curve', prompt: 'Sketch this joint torque as the push grows.', difficulty: 2,
  generate: (r) => ({ k: r.pick(DF_K), j: r.int(1, 2) }),
  scene: ({ k, j }) => scene2([-3, -2.6, 4.6, 2.7],
    ...axes2(0, 4.3, -2.3, 2.4, 'push (N)', `τ_${j}`),
    ...[1, 2, 3, 4].map((x) => txt([x, -0.25], String(x), 'fixed', 12)), ...[-2, -1, 1, 2].map((y) => txt([-0.3, y], String(y * 2), 'fixed', 12)),
    ...[1, 2, 3, 4].map((x) => seg([x, -2.2], [x, 2.2], 'fixed', 0.5)),
    pt([1, 0.5 * k], 'accent', `at 1 N: ${n(k)}`, 7),
    txt([-1.6, 1.4], `joint ${j}`, 'accent', 16), txt([-1.6, 0.9], 'same push line', 'fixed', 13), txt([-1.6, 0.45], 'only size grows', 'fixed', 13)),
  widget: () => ({ k: 'sketch', from: 0, to: 4, samples: 21, yMin: -2.2, yMax: 2.2 }),
  truth: ({ k }) => samples((x) => 0.5 * k * x, 0, 4, 21),
  tolerance: 0.2,
  reveal: ({ k }) => [{ k: 'curve', f: (x: number) => 0.5 * k * x, from: 0, to: 4, role: 'truth', width: 3 }, truthText([2.5, k > 0 ? -1.4 : 1.4], 'τ = J^T f: linear', 15)],
  hints: ({ k }) => [
    [ring([1, 0.5 * k], 0.3)],
    [mark([0, 0], '0 N: 0'), note([2.5, k > 0 ? -1.4 : 1.4], 'zero push: zero', 14)],
    [ring([2, k], 0.35), note([2, k + (k > 0 ? 0.5 : -0.5)], 'double?', 14)],
    [seg([0, 0], [1.5, 0.75 * k], 'hint', 2, true)],
  ],
  misconceptions: [
    { test: (p, { k }) => p.every((y) => Math.abs(y - 0.5 * k) < 0.25), hint: () => [note([2.5, 2.3], 'torque grows with the push', 14)] },
  ],
});

interface NT { a: number[]; k: number; out: boolean }
const NT_B: V2 = [-3.6, -2.2], NT_L = [1.7, 1.5, 1.1];
const ntGeo = (i: NT) => {
  const fk = planarFK(NT_L, i.a.map((x) => x * D), NT_B), pts = fk.points as V2[], tip = fk.tip as V2;
  const dir = unitP(subP(pts[i.k]!, tip)), f = i.out ? mulP(dir, -1) : dir;
  const dists = pts.slice(0, 3).map((p) => Math.abs(cr2(subP(p, tip), dir)));
  return { pts, tip, f, dists };
};
const noTorqueJoint = defineProbe<NT, number>({
  id: 'grasp.contact-joint-torques/zero-torque-joint', concept: 'grasp.contact-joint-torques', pattern: 'pick-picture', prompt: 'Which joint needs no torque for this push?', difficulty: 2,
  generate: (r) => until(r, (rr) => ({ a: [rr.pick([50, 60, 70, 80]), rr.pick([-60, -40, -20, 20]), rr.pick([-60, -30, 30, 60])], k: rr.int(0, 2), out: rr() < 0.3 }),
    (i) => { const g = ntGeo(i); return g.dists.every((d, j) => j === i.k || d > 0.5) && g.tip[0] < 4 && g.tip[1] < 2.6 && g.tip[1] > -1.6; }),
  scene: (i) => {
    const g = ntGeo(i);
    return scene2([-5, -3, 5, 3], armEl(g.pts, 'given', 11), arr(subP(g.tip, mulP(g.f, 1.3)), g.tip, 'accent', 'push', 3),
      ...g.pts.slice(0, 3).map((p, j) => txt(addP(p, j === 0 ? [0.45, -0.3] : [-0.45, 0.35]), `${j + 1}`, 'fixed', 14)));
  },
  widget: () => ({ k: 'choice', options: [0, 1, 2].map((j) => textCard(`joint ${j + 1}`, 24)) }),
  truth: (i) => i.k,
  reveal: (i) => { const g = ntGeo(i); return [seg(subP(g.tip, mulP(g.f, 8)), addP(g.tip, mulP(g.f, 8)), 'truth', 2, true), truthPoint(g.pts[i.k]!, 'τ = 0')]; },
  hints: (i) => {
    const g = ntGeo(i);
    return [
      [ring(subP(g.tip, mulP(g.f, 0.6)), 0.7)],
      [note([3.2, 2.6], 'τ = arm × push', 15)],
      [seg(subP(g.tip, mulP(g.f, 3)), addP(g.tip, mulP(g.f, 3)), 'hint', 2, true)],
      [note([3.2, 2.0], 'arm ⟂ push line', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p !== i.k, hint: () => [note([0, -2.6], 'push line misses that joint', 15)] },
  ],
});
// ═════════════ motors set the tip force only when the tip can move two ways (Jᵀ one-to-one) ═════════════
type MFk = 'one' | 'line2' | 'bent2' | 'three' | 'line3';
const MF_SHAPES: Record<MFk, V2[]> = {
  one: [[-1.1, 1.3]], line2: [[-1.3, 1.9], [-0.65, 0.95]], bent2: [[-1.3, 0.5], [-0.6, 1.4]],
  three: [[-1.4, 0.3], [-1.1, 1.3], [-0.3, 1.5]], line3: [[-1.2, 2.1], [-0.8, 1.4], [-0.4, 0.7]],
};
const MF_X = [-3.6, -1.2, 1.2, 3.6];
const mfFinger = (k: MFk, j: number, flip: boolean) => {
  const c: V2 = [MF_X[j]!, -1.2], joints = MF_SHAPES[k].map((q): V2 => addP(c, mulP([flip ? -q[0] : q[0], q[1]], 0.8)));
  const cols = joints.map((q) => unitP(perpP(subP(c, q)))), two = cols.some((a, x) => cols.some((b, y) => y > x && Math.abs(cr2(a, b)) > 0.2));
  return { c, joints, cols, two };
};
interface MF { ks: MFk[]; flip: boolean[]; f: number }
const motorsSet = defineProbe<MF, number[]>({
  id: 'grasp.contact-joint-torques/motors-set-force', concept: 'grasp.contact-joint-torques', pattern: 'pick-picture', prompt: 'Whose motors alone set the tip force?', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ ks: rr.shuffle(['one', 'line2', 'bent2', 'three', 'line3'] as MFk[]).slice(0, 4), flip: [0, 1, 2, 3].map(() => rr() < 0.5), f: rr.pick([-20, -12, 12, 20]) }),
    (i) => { const t = i.ks.map((k, j) => mfFinger(k, j, i.flip[j]!).two); return t.some(Boolean) && t.some((x) => !x); }),
  scene: (i) => scene2([-5, -3, 5, 3], poly([[-4.6, -1.2], [4.6, -1.2], [4.6, -2.8], [-4.6, -2.8]], 'given'), txt([0, -2.4], 'box', 'fixed', 13),
    ...i.ks.flatMap((k, j) => {
      const g = mfFinger(k, j, i.flip[j]!);
      return [armEl([...g.joints, g.c], 'fixed', 8), arr(addP(g.c, mulP(u(-90 + i.f), -0.9)), g.c, 'accent', undefined, 2.5), txt(addP(g.c, [0, 2.15]), `finger ${j + 1}`, 'given', 14)];
    }), txt([3.4, 2.8], 'same push each', 'accent', 13)),
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3].map((j) => textCard(`finger ${j + 1}`, 22)) }),
  truth: (i) => i.ks.map((k, j) => (mfFinger(k, j, i.flip[j]!).two ? j : -1)).filter((j) => j >= 0),
  reveal: (i) => i.ks.flatMap((k, j) => {
    const g = mfFinger(k, j, i.flip[j]!);
    return g.two ? [circ(g.c, 0.3, 'truth'), truthText(addP(g.c, [0, -0.55]), 'sets it', 13)]
      : [seg(g.c, addP(g.c, mulP(unitP(subP(g.c, g.joints[0]!)), -0.9)), 'truth', 2, true), truthText(addP(g.c, [0, -0.55]), 'one way only', 13)];
  }),
  hints: (i) => [
    i.ks.map((_, j) => ring(mfFinger(i.ks[j]!, j, i.flip[j]!).c, 0.35)),
    i.ks.flatMap((k, j) => { const g = mfFinger(k, j, i.flip[j]!); return g.cols.map((d) => seg(subP(g.c, mulP(d, 0.55)), addP(g.c, mulP(d, 0.55)), 'hint', 2.5)); }),
    [note([-3.0, 2.8], 'two tip directions', 14)],
    [note([-3.0, 2.35], 'straight: one way', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.length === 4, hint: () => [note([0, -2.0], 'push along a straight link?', 14)] },
    { test: (p, i) => p.some((j) => i.ks[j] === 'line3'), hint: () => [note([0, -2.0], 'more joints, still one way', 14)] },
  ],
});
P.push(twoTorques, doubleForce, noTorqueJoint, motorsSet);

// ═════════════ 19. velocity and force maps mirror ═════════════
const MAPS = ['J_h', 'J_h^T', 'G', 'G^T'];
const PARTNER = [1, 0, 3, 2];
/** Each map's arrow: from column, to column, row (0 speeds, 1 forces). Columns: joints, contacts, object. */
const MAP_EDGE: [number, number, number][] = [[0, 1, 0], [1, 0, 1], [1, 2, 1], [2, 1, 0]];
const ROW_MATE = [3, 2, 1, 0]; // the other map in the same row
const DUAL_Q = [['θ̇', 'v_c', 'V_o'], ['τ', 'f_c', 'F_o']];
/** The two-row diagram. `mir` puts the object on the left; `rows` says which rows draw their arrows. */
const dualDiagram = (hide: number[], hl: number, s = 1, mir = false, rows: [boolean, boolean] = [true, true]): El2[] => {
  const X = (mir ? [3, 0, -3] : [-3, 0, 3]).map((x) => x * s), Y = [1.2 * s, -1.2 * s];
  return [
    ...DUAL_Q.flatMap((row, r) => row.map((t, c) => txt([X[c]!, Y[r]!], t, 'given', 24))),
    ...MAP_EDGE.flatMap(([a, b, r], q): El2[] => {
      const sg = Math.sign(X[b]! - X[a]!), mid = (X[a]! + X[b]!) / 2;
      return [...(rows[r] ? [arr([X[a]! + sg * 0.5, Y[r]!], [X[b]! - sg * 0.55, Y[r]!], 'fixed', undefined, 2)] : []),
        txt([mid, Y[r]! + (r === 0 ? 0.5 : -0.5)], hide.includes(q) ? '?' : MAPS[q]!, q === hl ? 'accent' : 'given', 18)];
    }),
  ];
};
const mapLabAt = (q: number, mir = false): V2 => { const [a, b, r] = MAP_EDGE[q]!, X = mir ? [3, 0, -3] : [-3, 0, 3]; return [(X[a]! + X[b]!) / 2, r === 0 ? 1.7 : -1.7]; };
const invTxt = (q: number) => (MAPS[q]!.includes('^T') ? MAPS[q]!.replace('^T', '^{-1}') : `${MAPS[q]}^{-1}`);
type PK = 'p' | 'inv' | 'self' | 'mate';
const matchPartner = defineProbe<{ q: number; mir: boolean; ks: PK[] }, number>({
  id: 'grasp.grasp-duality/force-partner', concept: 'grasp.grasp-duality', pattern: 'pick-picture', prompt: 'Which map is the highlighted map’s partner?', difficulty: 2,
  generate: (r) => ({ q: r.int(0, 3), mir: r() < 0.5, ks: r.shuffle(['p', 'inv', 'self', 'mate'] as PK[]) }),
  scene: ({ q, mir }) => scene2([-5, -3, 5, 3], ...dualDiagram([PARTNER[q]!, PARTNER[ROW_MATE[q]!]!], q, 1, mir), txt([-4.4, 1.2], 'speeds', 'fixed', 13), txt([-4.4, -1.2], 'forces', 'fixed', 13),
    txt([0, 2.6], mir ? 'object → contacts ← joints' : 'joints → contacts ← object', 'fixed', 14)),
  widget: ({ q, ks }) => ({ k: 'choice', options: ks.map((k) => textCard(k === 'p' ? MAPS[PARTNER[q]!]! : k === 'inv' ? invTxt(q) : k === 'self' ? MAPS[q]! : MAPS[PARTNER[ROW_MATE[q]!]!]!, 28)) }),
  truth: ({ ks }) => ks.indexOf('p'),
  reveal: ({ q, mir }) => [truthText(mapLabAt(PARTNER[q]!, mir), MAPS[PARTNER[q]!]!, 20), truthText([0, -2.6], `${MAPS[q]} ↔ ${MAPS[PARTNER[q]!]}`, 22)],
  hints: ({ q, mir }) => {
    const [a, b] = MAP_EDGE[q]!, X = mir ? [3, 0, -3] : [-3, 0, 3];
    return [
      [box(mapLabAt(q, mir), 1.4, 0.6)],
      [box([X[a]!, 0], 1.0, 3.2), box([X[b]!, 0], 1.0, 3.2), note([0, -2.6], 'same two columns', 15)],
      [note([0, 2.1], 'force map = transpose', 15)],
      [box(mapLabAt(PARTNER[q]!, mir), 1.4, 0.6)],
    ];
  },
  misconceptions: [
    { test: (p, { ks }) => ks[p] === 'inv', hint: () => [note([0, -2.2], 'transpose, not inverse', 15)] },
    { test: (p, { ks }) => ks[p] === 'self', hint: () => [note([0, -2.2], 'that is the map itself', 15)] },
    { test: (p, { ks }) => ks[p] === 'mate', hint: () => [note([0, -2.2], 'that links other spaces', 15)] },
  ],
});

// order one row of the diagram left to right: the arrows show which side each map reads from and writes to
const CHAIN2 = [
  { tiles: ['θ̇', 'J_h', 'v_c', 'G^T', 'V_o'], dirs: [1, -1], name: 'speeds' },
  { tiles: ['τ', 'J_h^T', 'f_c', 'G', 'F_o'], dirs: [-1, 1], name: 'forces' },
];
const OC_X = [-4, -2, 0, 2, 4];
const ocRow = (c: number, rev: boolean) => { const C = CHAIN2[c]!; return { tiles: rev ? [...C.tiles].reverse() : C.tiles, dirs: rev ? [-C.dirs[1]!, -C.dirs[0]!] : C.dirs }; };
const orderChain = defineProbe<{ c: number; rev: boolean; shown: number[] }, number[]>({
  id: 'grasp.grasp-duality/order-chain', concept: 'grasp.grasp-duality', pattern: 'order-steps', prompt: 'Order this row left to right.', difficulty: 2,
  generate: (r) => ({ c: r.int(0, 1), rev: r() < 0.5, shown: scramble(r, 5) }),
  scene: ({ c, rev }) => {
    const R = ocRow(c, rev);
    return scene2([-5, -3, 5, 3], txt([0, 2.4], CHAIN2[c]!.name, 'accent', 20),
      ...OC_X.flatMap((x, k): El2[] => [poly(rectPts(k % 2 ? 1.1 : 1.3, 0.8, [x, 0.4]), 'fixed', false, 1.5), txt([x, 0.4], '?', 'fixed', 18)]),
      ...[1, 3].map((k, j) => { const d = R.dirs[j]!; return arr([OC_X[k]! - d * 0.9, -0.4], [OC_X[k]! + d * 0.9, -0.4], 'given', undefined, 2.5); }),
      txt([0, -1.4], 'maps on arrows', 'fixed', 13), txt([0, -1.9], 'arrow: input → output', 'fixed', 13));
  },
  widget: ({ c, shown }) => ({ k: 'order', tiles: shown.map((k) => CHAIN2[c]!.tiles[k]!) }),
  truth: ({ rev, shown }) => shown.map((_, j) => j).sort((a, b) => (rev ? shown[b]! - shown[a]! : shown[a]! - shown[b]!)),
  reveal: ({ c, rev }) => ocRow(c, rev).tiles.map((t, k) => truthText([OC_X[k]!, 0.4], t, 20)),
  hints: ({ c, rev }) => {
    const R = ocRow(c, rev);
    return [
      [ring([OC_X[1]!, -0.4], 0.9), ring([OC_X[3]!, -0.4], 0.9)],
      [note([0, -2.5], 'maps: slots 2, 4', 14)],
      [note([OC_X[2]!, 1.2], R.tiles[2]!, 18), note([0, -2.95], 'middle: the contacts', 14)],
      [note([OC_X[0]!, 1.2], R.tiles[0]!, 18)],
    ];
  },
  misconceptions: [
    { test: (p, { rev, shown }) => { const first = shown[p[0]!]!; return rev ? first === 0 : first === 4; }, hint: () => [note([0, 1.4], 'arrows run the other way', 15)] },
    { test: (p, { shown }) => [1, 3].some((k) => shown[p[k]!]! % 2 === 0), hint: () => [note([0, 1.4], 'maps sit on the arrows', 15)] },
  ],
});

const arrowDirs = defineProbe<{ q: number; mir: boolean; flip: boolean }, number>({
  id: 'grasp.grasp-duality/arrow-directions', concept: 'grasp.grasp-duality', pattern: 'pick-picture', prompt: 'Which way does the highlighted map point?', difficulty: 3,
  generate: (r) => ({ q: r.int(0, 3), mir: r() < 0.5, flip: r() < 0.5 }),
  scene: ({ q, mir }) => {
    const r0 = MAP_EDGE[q]![2];
    return scene2([-5, -3, 5, 3], ...dualDiagram([], q, 1, mir, r0 === 0 ? [false, true] : [true, false]),
      txt([-4.4, 1.2], 'speeds', 'fixed', 13), txt([-4.4, -1.2], 'forces', 'fixed', 13), txt([0, 2.6], 'J_h θ̇ = G^T V_o', 'given', 18), txt([0, -2.6], 'τ = J_h^T f_c,  F_o = G f_c', 'given', 18));
  },
  widget: ({ q, mir, flip }) => {
    const [a, b, r0] = MAP_EDGE[q]!, X = mir ? [-1.6, 0, 1.6].reverse() : [-1.6, 0, 1.6], qs = DUAL_Q[r0]!;
    const cardFor = (fwd: boolean) => { const [f, t] = fwd ? [a, b] : [b, a], sg = Math.sign(X[t]! - X[f]!);
      return card([-2.3, -0.9, 2.3, 0.9], txt([X[a]!, -0.1], qs[a]!, 'given', 20), txt([X[b]!, -0.1], qs[b]!, 'given', 20),
        arr([X[f]! + sg * 0.35, -0.1], [X[t]! - sg * 0.4, -0.1], 'accent', undefined, 2.5), txt([(X[a]! + X[b]!) / 2, 0.45], MAPS[q]!, 'accent', 17)); };
    return { k: 'choice', options: flip ? [cardFor(false), cardFor(true)] : [cardFor(true), cardFor(false)] };
  },
  truth: ({ flip }) => (flip ? 1 : 0),
  reveal: ({ q, mir }) => dualDiagram([], q, 1, mir).filter((e) => e.k === 'arrow').map((e) => ({ ...e, role: 'truth' as Role })),
  hints: ({ q, mir }) => {
    const r0 = MAP_EDGE[q]![2], [a, b] = MAP_EDGE[PARTNER[q]!]!, X = mir ? [3, 0, -3] : [-3, 0, 3], y = r0 === 0 ? -1.2 : 1.2;
    return [
      [box(r0 === 0 ? [0, 2.6] : [0, -2.6], r0 === 0 ? 4.6 : 6.6, 0.7)],
      [note([3.6, r0 === 0 ? 2.0 : -2.0], 'map: input → output', 14)],
      [box(mapLabAt(PARTNER[q]!, mir), 1.4, 0.6), note([3.9, 0], 'partner runs back', 14)],
      [arr([X[a]! + Math.sign(X[b]! - X[a]!) * 0.5, -y * 0.55], [X[b]! - Math.sign(X[b]! - X[a]!) * 0.55, -y * 0.55], 'hint', 'partner’s way', 2), note([3.9, -0.5], 'now flip it', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { q, flip }) => p !== (flip ? 1 : 0) && MAP_EDGE[q]![2] === 0, hint: () => [note([0, 1.95], 'speeds flow into v_c', 14)] },
    { test: (p, { q, flip }) => p !== (flip ? 1 : 0) && MAP_EDGE[q]![2] === 1, hint: () => [note([0, -1.95], 'forces flow out of f_c', 14)] },
  ],
});
P.push(matchPartner, orderChain, arrowDirs);

// ═════════════ 20. contact forces the structure holds ═════════════
interface ST { phi: number; psi: number; F: number; j: number }
const ST_B: V2 = [-3.2, -1.8];
const stGeo = (i: ST) => { const d = u(i.phi), j2 = addP(ST_B, mulP(d, 1.8)), tip = addP(ST_B, mulP(d, 3)), f = mulP(u(i.phi + 180 + i.psi), i.F); return { d, j2, tip, f }; };
const straightTorque = defineProbe<ST, number>({
  id: 'grasp.structural-forces/straight-finger', concept: 'grasp.structural-forces', pattern: 'set-value', prompt: 'What torque does this joint need?', difficulty: 2,
  generate: (r) => ({ phi: r.pick([15, 25, 35]), psi: r.pick([0, 0, 0, 180, 30, -30, 90, -90]), F: r.pick([1, 1.5]), j: r.int(1, 2) }),
  scene: (i) => {
    const g = stGeo(i);
    return scene2([-5, -3, 5, 3], grid(1), armEl([ST_B, g.j2, g.tip], 'given', 11), arr(subP(g.tip, mulP(g.f, 1.2 / i.F)), g.tip, 'accent', `${n(i.F)} N`, 3),
      circ(i.j === 1 ? ST_B : g.j2, 0.32, 'accent'), txt(addP(i.j === 1 ? ST_B : g.j2, [0, -0.6]), `joint ${i.j}`, 'accent', 14),
      txt([3, -2.6], 'links 1.8 m, 1.2 m', 'fixed', 13), txt([3, 2.6], 'ccw = +', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.05, start: 4, display: 'slider' }),
  truth: (i) => { const g = stGeo(i); return cl(Math.round(cr2(subP(g.tip, i.j === 1 ? ST_B : g.j2), g.f) * 20) / 20); },
  tolerance: 0.06,
  reveal: (i) => { const g = stGeo(i), t = cr2(subP(g.tip, i.j === 1 ? ST_B : g.j2), g.f); return [seg(subP(g.tip, mulP(g.f, 6)), addP(g.tip, mulP(g.f, 3)), 'truth', 1.5, true), truthText([0, 2.6], `τ_${i.j} = ${n(t, 2)}`, 22)]; },
  hints: (i) => {
    const g = stGeo(i), J = i.j === 1 ? ST_B : g.j2, fu = unitP(g.f), foot = addP(g.tip, mulP(fu, dotP(subP(J, g.tip), fu)));
    return [
      [ring(J, 0.5)],
      [seg(subP(g.tip, mulP(fu, 6)), addP(g.tip, mulP(fu, 3)), 'hint', 2, true)],
      [note([-3.2, 2.6], 'arm ⟂ push line', 15)],
      [seg(J, foot, 'hint', 3), note([-3.2, 2.0], `τ = ± arm × ${n(i.F)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, i) => (i.psi === 0 || i.psi === 180) && Math.abs(v) > 0.05, hint: () => [note([0, -2.2], 'push line hits the joint', 15)] },
    { test: (v, i) => i.psi !== 0 && i.psi !== 180 && Math.abs(v + straightTorqueT(i)) < 0.06, hint: () => [note([0, -2.2], 'ccw torque is positive', 15)] },
  ],
});
function straightTorqueT(i: ST) { const g = stGeo(i); return cl(Math.round(cr2(subP(g.tip, i.j === 1 ? ST_B : g.j2), g.f) * 20) / 20); }

const pushesPick = defineProbe<{ phi: number; psis: number[] }, number[]>({
  id: 'grasp.structural-forces/no-torque-pushes', concept: 'grasp.structural-forces', pattern: 'pick-picture', prompt: 'Pick every push needing no joint torque.', difficulty: 2,
  generate: (r) => {
    const along = r.shuffle([0, 180]).slice(0, r.int(1, 2)), other = r.shuffle([90, -90, 45, -45, 135, -135]).slice(0, 4 - along.length);
    return { phi: r.pick([10, 20, 30]), psis: r.shuffle([...along, ...other]) };
  },
  scene: ({ phi }) => {
    const g = stGeo({ phi, psi: 0, F: 1, j: 1 });
    return scene2([-5, -3, 5, 3], armEl([ST_B, g.j2, g.tip], 'given', 12), txt([2.6, 2.4], 'straight finger', 'given', 16), txt([2.6, 1.8], 'push at tip', 'fixed', 14));
  },
  widget: ({ phi, psis }) => ({ k: 'pick', options: psis.map((psi) => {
    const g = stGeo({ phi, psi, F: 1, j: 1 }), S = (p: V2) => mulP(addP(p, [0.2, 0.6]), 0.62);
    return card([-2.3, -1.4, 2.3, 1.4], armEl([S(ST_B), S(g.j2), S(g.tip)], 'given', 7), arr(S(subP(g.tip, mulP(g.f, 1.3))), S(g.tip), 'accent', undefined, 3));
  }) }),
  truth: ({ psis }) => psis.map((p, i) => (p === 0 || p === 180 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ phi }) => { const g = stGeo({ phi, psi: 0, F: 1, j: 1 }); return [seg(subP(ST_B, mulP(g.d, 1.5)), addP(g.tip, mulP(g.d, 1.5)), 'truth', 2, true), truthText([2.6, -2.2], 'along the finger', 16)]; },
  hints: ({ phi }) => {
    const g = stGeo({ phi, psi: 0, F: 1, j: 1 });
    return [
      [ring(ST_B, 0.45), ring(g.j2, 0.45)],
      [note([2.6, 1.0], 'τ = arm × push', 15)],
      [seg(subP(ST_B, mulP(g.d, 1.5)), addP(g.tip, mulP(g.d, 1.5)), 'hint', 2, true)],
      [note([2.6, 0.4], 'both: zero arm', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { psis }) => p.some((i) => psis[i] !== 0 && psis[i] !== 180), hint: () => [note([0, -2.6], 'that push line misses joints', 15)] },
    { test: (p, { psis }) => psis.some((q, i) => (q === 0 || q === 180) && !p.includes(i)), hint: () => [note([0, -2.6], 'pulls along it count too', 15)] },
  ],
});

const bendSketch = defineProbe<{ F: number; L2: number }, number[]>({
  id: 'grasp.structural-forces/bend-sketch', concept: 'grasp.structural-forces', pattern: 'sketch-curve', prompt: 'Sketch the elbow torque as it bends.', difficulty: 3,
  generate: (r) => ({ F: r.pick([1, 1.5]), L2: r.pick([1, 1.5]) }),
  scene: ({ F, L2 }) => scene2([-2.1, -0.55, 2.15, 2.75],
    ...axes2(0, 2.05, -0.1, 2.55, 'β', 'τ'), ...([[PI / 4, '45°'], [PI / 2, '90°']] as [number, string][]).map(([x, s]) => txt([x, -0.22], s, 'fixed', 12)),
    ...[1, 2].map((y) => txt([-0.13, y], String(y), 'fixed', 12)), ...[1, 2].map((y) => seg([0, y], [PI / 2, y], 'fixed', 0.5)),
    seg([-1.95, 0.4], [-0.5, 0.4], 'fixed', 2, true), armEl([[-1.95, 0.4], [-1.25, 0.4], [-0.8, 0.85]], 'given', 6), arr([-0.35, 0.85], [-0.75, 0.85], 'accent', undefined, 2.5),
    txt([-1.2, 1.35], `${n(F)} N push`, 'accent', 13), txt([-1.2, 1.7], `forearm ${n(L2)} m`, 'fixed', 13), txt([-1.2, 2.05], 'push direction fixed', 'fixed', 12)),
  widget: () => ({ k: 'sketch', from: 0, to: PI / 2, samples: 19, yMin: 0, yMax: 2.5 }),
  truth: ({ F, L2 }) => samples((b) => F * L2 * Math.sin(b), 0, PI / 2, 19),
  reveal: ({ F, L2 }) => [{ k: 'curve', f: (b: number) => F * L2 * Math.sin(b), from: 0, to: PI / 2, role: 'truth', width: 3 }, truthText([0.9, 2.45], `${n(F * L2)} sin β`, 15)],
  hints: ({ F, L2 }) => [
    [ring([0, 0], 0.12)],
    [note([0.8, 0.25], 'straight: zero torque', 12)],
    [bracket(0, PI / 2, F * L2), note([0.8, F * L2 + 0.2], `max ${n(F * L2)}`, 12)],
    [mark([PI / 6, (F * L2) / 2], '30°: half')],
  ],
  misconceptions: [
    { test: (p) => p[0]! > 0.4, hint: () => [note([0.8, 2.3], 'straight finger needs none', 13)] },
  ],
});
P.push(straightTorque, pushesPick, bendSketch);

// ═════════════ 21. closure and manipulability differ ═════════════
interface CM { d: number; half: number; j: [number, number]; y0: number }
const CM_W = 1.6, CM_H = 1.3;
const CM_GEO: [number, number][] = [[15, 0], [25, 0], [25, 1], [15, 1.6], [15, -1.6], [15, 2.2], [25, 2.2], [25, -1], [25, -2.2]];
const cmAlpha = (i: CM) => Math.abs(Math.atan(i.d / (2 * CM_W)) / D);
const cmClosed = (i: CM) => cmAlpha(i) < i.half;
const cmManip = (i: CM) => i.j[0] >= 2 && i.j[1] >= 2;
const cmCat = (i: CM) => (cmClosed(i) ? (cmManip(i) ? 0 : 1) : cmManip(i) ? 2 : 3);
const CM_OPTS = ['both', 'closure only', 'manipulable only', 'neither'];
const genCM = (r: Rng, cat: number, stuck: [number, number][] = [[1, 1], [1, 2], [2, 1]]): CM => {
  const closed = cat <= 1, manip = cat % 2 === 0;
  return until(r, (rr) => { const [half, d] = rr.pick(CM_GEO); return { d, half, y0: rr.pick([-0.2, 0, 0.2]), j: manip ? [2, 2] : rr.pick(stuck) }; },
    (i) => cmClosed(i) === closed && cmManip(i) === manip && Math.abs(i.y0) + Math.abs(i.d) / 2 <= CM_H - 0.15);
};
const cmContacts = (i: CM): [V2, V2] => [[-CM_W, i.y0 - i.d / 2], [CM_W, i.y0 + i.d / 2]];
const chainTo = (p: V2, o: V2, j: number, s = 1): V2[] =>
  j >= 2 ? [addP(p, addP(mulP(o, 2.0 * s), [0, -1.1 * s])), addP(p, addP(mulP(o, 1.1 * s), [0, 0.45 * s])), p] : [addP(p, addP(mulP(o, 2.0 * s), [0, -0.5 * s])), p];
const cmEls = (i: CM, s = 1, labels = true): El2[] => {
  const [p1, p2] = cmContacts(i).map((p) => mulP(p, s)) as [V2, V2];
  return [
    poly(rectPts(2 * CM_W * s, 2 * CM_H * s), 'given'),
    coneA(p1, [1, 0], i.half, 1.2 * s), coneA(p2, [-1, 0], i.half, 1.2 * s),
    armEl(chainTo(p1, [-1, 0], i.j[0], s), 'fixed', 10 * s), armEl(chainTo(p2, [1, 0], i.j[1], s), 'fixed', 10 * s),
    ...(labels ? [txt(addP(p1, [-1.9 * s, -1.6 * s]), i.j[0] > 1 ? '2 joints' : '1 joint', 'fixed', 14), txt(addP(p2, [1.9 * s, -1.6 * s]), i.j[1] > 1 ? '2 joints' : '1 joint', 'fixed', 14)] : []),
  ];
};
const cmHints = (i: CM): [El2[], El2[], El2[], El2[]] => {
  const [p1, p2] = cmContacts(i);
  return [
    [ring(p1, 0.4), ring(p2, 0.4)],
    [note([0, 2.6], 'closure? manipulable?', 15)],
    [seg(p1, p2, 'hint', 2.5, true), note([0, -2.0], 'chord in cones?', 15)],
    [note([0, -2.5], `chord tilt ${Math.round(cmAlpha(i))}°`, 15), note([3.6, 2.6], 'joints per tip?', 14)],
  ];
};
/** Why the grasp has or lacks each property, in truth blue: the cones (whole when the chord fits, else the edge it crosses) and each one-joint tip's single direction. */
const cmWhy = (i: CM): El2[] => {
  const [p1, p2] = cmContacts(i), sg = Math.sign(i.d) || 1, out: El2[] = [seg(p1, p2, 'truth', 3, true)];
  if (cmClosed(i)) out.push(coneA(p1, [1, 0], i.half, 1.2, 'truth'), coneA(p2, [-1, 0], i.half, 1.2, 'truth'));
  else out.push(seg(p1, addP(p1, mulP(u(sg * i.half), 1.5)), 'truth', 3.5), seg(p2, addP(p2, mulP(u(180 + sg * i.half), 1.5)), 'truth', 3.5));
  ([[p1, [-1, 0], i.j[0]], [p2, [1, 0], i.j[1]]] as [V2, V2, number][]).forEach(([p, o, j]) => {
    if (j > 1) return;
    const ch = chainTo(p, o, 1), d = unitP(perpP(subP(ch[1]!, ch[0]!)));
    out.push(arr(p, addP(p, mulP(d, 0.8)), 'truth', undefined, 2.5), arr(p, subP(p, mulP(d, 0.8)), 'truth', undefined, 2.5));
  });
  return out;
};
const cmScene = (i: CM) => scene2([-5, -3, 5, 3], ...cmEls(i), txt([-3.8, 2.6], `cone ${i.half}°`, 'accent', 16), txt([0, 1.75], 'planar, hard tips', 'fixed', 13));
const bothOrNot = defineProbe<CM, number>({
  id: 'grasp.closure-vs-manipulable/which-properties', concept: 'grasp.closure-vs-manipulable', pattern: 'pick-picture', prompt: 'Which properties does this grasp have?', difficulty: 2,
  generate: (r) => genCM(r, r.int(0, 3)),
  scene: cmScene,
  widget: () => ({ k: 'choice', options: CM_OPTS.map((s) => textCard(s, 22)) }),
  truth: cmCat,
  reveal: (i) => [...cmWhy(i), truthText([0, -2.4], CM_OPTS[cmCat(i)]!, 22)],
  hints: cmHints,
  misconceptions: [
    { test: (p, i) => (p <= 1) !== cmClosed(i), hint: (i) => [note([0, -2.9], cmClosed(i) ? 'chord stays inside both' : 'the chord leaves the cones', 15)] },
    { test: (p, i) => (p % 2 === 0) !== cmManip(i), hint: (i) => [note([0, -2.9], cmManip(i) ? '2 joints: tip goes anywhere' : '1-joint tip: one direction', 15)] },
  ],
});

const FIXES = ['add a joint', 'raise μ', 'squeeze harder', 'longer links'];
const fixGrasp = defineProbe<{ g: CM; order: number[] }, number>({
  id: 'grasp.closure-vs-manipulable/fix-it', concept: 'grasp.closure-vs-manipulable', pattern: 'pick-picture', prompt: 'Which change gives this grasp both properties?', difficulty: 2,
  // a closed but stuck grasp has exactly one one-joint finger, so one added joint fixes it
  generate: (r) => ({ g: genCM(r, r.pick([1, 2]), [[1, 2], [2, 1]]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ g }) => cmScene(g),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(FIXES[k]!, 22)) }),
  truth: ({ g, order }) => order.indexOf(cmClosed(g) ? 0 : 1),
  reveal: ({ g }) => {
    const [p1, p2] = cmContacts(g);
    if (cmClosed(g)) {
      const left = g.j[0] < 2, p = left ? p1 : p2, o: V2 = left ? [-1, 0] : [1, 0];
      return [armEl(chainTo(p, o, 2), 'truth', 8), truthText(addP(p, [left ? -1.9 : 1.9, -1.6]), '+1 joint', 15), truthText([0, -2.4], 'stuck: add a joint', 20)];
    }
    const wide = Math.ceil(cmAlpha(g)) + 8;
    return [seg(p1, p2, 'truth', 3, true), coneA(p1, [1, 0], wide, 1.2, 'truth'), coneA(p2, [-1, 0], wide, 1.2, 'truth'), truthText([0, -2.4], `slips: cone to ${wide}°`, 20)];
  },
  hints: ({ g }) => cmHints(g),
  misconceptions: [
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, -2.9], 'squeezing leaves cones unchanged', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, -2.9], 'same joints, same directions', 15)] },
    { test: (p, { g, order }) => order[p] === (cmClosed(g) ? 1 : 0), hint: ({ g }) => [note([0, -2.9], cmClosed(g) ? 'it already resists everything' : 'it already follows motions', 15)] },
  ],
});

interface TG { g: Grip; j: [number, number] }
const tgOK = (t: TG, half: number) => gripMargin(t.g, half) > 0 && t.j[0] > 1 && t.j[1] > 1;
const tgCard = (t: TG, half: number): Scene2 => {
  const s = 0.9, [p1, n1] = triEdge(t.g[0], t.g[1]), [p2, n2] = triEdge(t.g[2], t.g[3]);
  const ch = (p: V2, nIn: V2, j: number): V2[] => { const o = mulP(nIn, -1), tt = perpP(nIn), P2 = mulP(p, s);
    return j > 1 ? [addP(P2, addP(mulP(o, 1.1), mulP(tt, 0.5))), addP(P2, addP(mulP(o, 0.6), mulP(tt, -0.28))), P2] : [addP(P2, addP(mulP(o, 1.1), mulP(tt, 0.28))), P2]; };
  return card([-3.7, -2.25, 3.7, 2.35], poly(TRI.map((p) => mulP(p, s)), 'given'), coneA(mulP(p1, s), n1, half, 1.2), coneA(mulP(p2, s), n2, half, 1.2),
    seg(mulP(p1, s), mulP(p2, s), 'accent', 2, true), armEl(ch(p1, n1, t.j[0]), 'fixed', 7), armEl(ch(p2, n2, t.j[1]), 'fixed', 7));
};
const triPick = defineProbe<{ half: number; ts: TG[] }, number[]>({
  id: 'grasp.closure-vs-manipulable/triangle-hands', concept: 'grasp.closure-vs-manipulable', pattern: 'pick-picture', prompt: 'Pick every grasp that is closed and manipulable.', difficulty: 3,
  generate: (r) => {
    // cones wide enough that every good chord sits ≥ 8° inside and every bad one ≥ 10° outside: judgeable by eye on a card
    const half = r.pick([40, 45]), good = r.shuffle(GRIP_POOL.filter((g) => gripMargin(g, half) > 8)), bad = r.shuffle(GRIP_POOL.filter((g) => gripMargin(g, half) < -10));
    const one = (): [number, number] => r.pick([[1, 1], [1, 2], [2, 1]] as [number, number][]);
    const cats = r.shuffle(['both', 'cl', 'ma', 'no']); if (r() < 0.4) cats[cats.indexOf('no')] = 'both';
    const ts = cats.map((c, k): TG => ({ g: c === 'both' || c === 'cl' ? good[k]! : bad[k]!, j: c === 'both' || c === 'ma' ? [2, 2] : one() }));
    return { half, ts: r.shuffle(ts) };
  },
  scene: ({ half }) => {
    const [p, nn] = triEdge(0, 0.5);
    return scene2([-5, -3, 5, 3], poly(TRI, 'given'), coneA(p, nn, half, 1.4), ...finger(p, nn, 'fixed'), arcE(p, 1.0, 90, 90 + half, 'accent', `${half}°`),
      txt([-3.5, 2.5], `μ = ${n(Math.tan(half * D), 2)}`, 'accent', 22), txt([3.5, 2.5], 'planar hands', 'given', 16), txt([3.5, 2.0], 'hard tips', 'given', 15));
  },
  widget: ({ half, ts }) => ({ k: 'pick', options: ts.map((t) => tgCard(t, half)) }),
  truth: ({ half, ts }) => ts.map((t, k) => (tgOK(t, half) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -2.5], 'chord inside, 2 joints', 18)],
  hints: ({ half }) => [
    [ring(addP(triEdge(0, 0.5)[0], [0, 0.7]), 0.6)],
    [note([3.5, 1.2], 'two tests each', 15)],
    [note([3.5, 0.6], 'chord in cones?', 15), note([3.5, 0.1], `cone ${half}°`, 14)],
    [note([3.5, -0.5], 'joints per tip?', 15)],
  ],
  misconceptions: [
    { test: (p, { half, ts }) => p.some((k) => gripMargin(ts[k]!.g, half) <= 0), hint: () => [note([0, -2.8], 'a chord leaves a cone', 15)] },
    { test: (p, { ts }) => p.some((k) => ts[k]!.j[0] < 2 || ts[k]!.j[1] < 2), hint: () => [note([0, -2.8], 'count each finger’s joints', 15)] },
    { test: (p, { half, ts }) => ts.some((t, k) => tgOK(t, half) && !p.includes(k)), hint: () => [note([0, -2.8], 'a good grasp missed', 15)] },
  ],
});
P.push(bothOrNot, fixGrasp, triPick);

// ═════════════ 22. two SCARA fingers on a box ═════════════
const SC_C: V3 = [0, 0, 0.6], SC_X = 0.78;
const scFinger = (s: 1 | -1): V3[] => [[-2.4 * s, -1.2 * s, 0], [-2.4 * s, -1.2 * s, 1.6], [-1.5 * s, -0.95 * s, 1.6], [-SC_X * s, 0, 1.6], [-SC_X * s, 0, 0.6]];
const scaraScene = (extra: El3[] = [], boxG: Mat = homog(rotZ(0), SC_C), view?: Parameters<typeof scene3>[1]) => scene3([
  { k: 'floor', size: 5, step: 0.5 },
  { k: 'box3', g: boxG, half: [0.7, 0.55, 0.45], role: 'given', opacity: 0.3 },
  ...([1, -1] as const).flatMap((s): El3[] => {
    const f = scFinger(s);
    return [{ k: 'arm3', joints: f, role: 'fixed', width: 0.06 }, { k: 'sphere3', c: [-0.74 * s, 0, 0.6], r: 0.08, role: 'fixed' },
      ...[0, 2, 3].map((j): El3 => ({ k: 'axis3', point: j === 0 ? [f[0]![0], f[0]![1], 0.8] : f[j]!, dir: [0, 0, 1], length: 1.1, role: 'fixed', solid: true, width: 2 }))];
  }),
  { k: 'text3', at: [-2.4, -1.75, 1.7], text: 'finger 1', size: 14 }, { k: 'text3', at: [2.4, 1.75, 1.7], text: 'finger 2', size: 14 },
  ...extra,
], view ?? { distance: 7, target: [0, 0, 0.7], yaw: 0.3, pitch: 0.35 });
type ScM = 'rise' | 'shift' | 'spin' | 'tilt';
const SC_NAME: Record<ScM, string> = { rise: 'rise', shift: 'shift along', spin: 'spin flat', tilt: 'tilt about pinch' };
const scCard = (m: ScM): Scene2 => {
  const P3 = (x: number, y: number, z: number) => ob(x, y, z);
  const loop = (f: (t: number) => V2): El2[] => [{ k: 'param', f, from: 0.5, to: 5.6, role: 'accent', width: 2.5 } as El2, arr(f(5.35), f(5.65), 'accent', undefined, 2.5)];
  return card([-2.3, -1.6, 2.5, 1.9], ...boxOb(1.6, 1.1, 1.0, [0, 0], 'given'), seg(P3(-1.7, 0, 0), P3(-0.8, 0, 0), 'fixed', 5), seg(P3(1.7, 0, 0), P3(0.8, 0, 0), 'fixed', 5),
    ...(m === 'rise' ? [arr(P3(0, 0, 0.6), P3(0, 0, 1.45), 'accent', undefined, 3)] : []),
    ...(m === 'shift' ? [arr(P3(-0.6, 0, 0.8), P3(0.8, 0, 0.8), 'accent', undefined, 3)] : []),
    ...(m === 'spin' ? loop((t) => P3(0.6 * Math.cos(t), 0.6 * Math.sin(t), 0.85)) : []),
    ...(m === 'tilt' ? [seg(P3(-2.1, 0, 0), P3(2.1, 0, 0), 'accent', 1.5, true), ...loop((t) => P3(1.25, 0.6 * Math.cos(t), 0.6 * Math.sin(t)))] : []),
    txt([0, -1.35], SC_NAME[m], 'given', 14));
};
const scaraCannot = defineProbe<{ ms: ScM[] }, number>({
  id: 'grasp.scara-fingers-box/cannot-produce', concept: 'grasp.scara-fingers-box', pattern: 'pick-picture', prompt: 'Which box motion can these fingers never make?', difficulty: 3,
  generate: (r) => ({ ms: r.shuffle(['rise', 'shift', 'spin', 'tilt'] as ScM[]) }),
  scene: () => scaraScene([{ k: 'axis3', point: SC_C, dir: [1, 0, 0], length: 3.2, role: 'accent' }, { k: 'text3', at: [0, 0, 1.45], text: 'pinch line', size: 14, role: 'accent' }, { k: 'text3', at: [0, -1.6, 0.2], text: 'soft tips', size: 14 }]),
  widget: ({ ms }) => ({ k: 'choice', options: ms.map(scCard) }),
  truth: ({ ms }) => ms.indexOf('tilt'),
  reveal: () => [{ k: 'axis3', point: SC_C, dir: [1, 0, 0], length: 3.4, role: 'truth', solid: true }, { k: 'text3', at: [0, 0, 1.75], text: 'no tilt here', size: 17, role: 'truth' }],
  hints: () => [
    [ring3([-0.74, 0, 0.6], 0.2), ring3([0.74, 0, 0.6], 0.2)],
    [note3([0, 0, 2.6], 'all hinges vertical')],
    [{ k: 'axis3', point: SC_C, dir: [1, 0, 0], length: 3.6, role: 'hint', solid: true }, note3([1.9, 0, 0.3], 'turn about this?')],
    [note3([0, 0, 2.05], 'needs tip twist')],
  ],
  misconceptions: [
    { test: (p, { ms }) => ms[p] === 'rise', hint: () => [note3([0, 0, 2.6], 'rods slide vertically')] },
    { test: (p, { ms }) => ms[p] === 'spin', hint: () => [note3([0, 0, 2.6], 'hinges swing tips around')] },
    { test: (p, { ms }) => ms[p] === 'shift', hint: () => [note3([0, 0, 2.6], 'one pushes, one follows')] },
  ],
});

const spinRod = defineProbe<{ delta: number }, V3>({
  id: 'grasp.scara-fingers-box/spin-last', concept: 'grasp.scara-fingers-box', pattern: 'place-point', prompt: 'Last joint spins. Place the box centre.', difficulty: 2,
  generate: (r) => ({ delta: r.pick([-60, -45, -30, 30, 45, 60]) }),
  scene: ({ delta }) => scaraScene([
    ...twist3([-SC_X, 0, 1.25], 'z', 0.3, 'accent'), { k: 'text3', at: [-SC_X, -0.6, 1.4], text: `${delta > 0 ? '+' : '−'}${Math.abs(delta)}°`, size: 16, role: 'accent' },
    { k: 'point3', at: SC_C, role: 'fixed', size: 0.05, label: 'centre now' },
  ]),
  widget: () => ({ k: 'point3', start: [1.2, -1.4, 1.6] }),
  truth: () => SC_C,
  reveal: () => [{ k: 'point3', at: SC_C, role: 'truth', size: 0.09, label: 'unchanged' }],
  hints: () => [
    [ring3([-0.74, 0, 0.6], 0.2)],
    [note3([-SC_X, 0, 2.2], 'axis through contact')],
    [note3([0, 0, -0.2], 'contact point fixed')],
    [note3([0, 0, 2.6], 'normal is horizontal')],
  ],
  misconceptions: [
    { test: (p, { delta }) => { const q: V3 = [-SC_X + SC_X * Math.cos(delta * D), SC_X * Math.sin(delta * D), SC_C[2]]; return Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) < 0.3; }, hint: () => [note3([0, 0, 2.9], 'the tip turns in place')] },
    { test: (p) => Math.hypot(p[0] - SC_C[0], p[1] - SC_C[1], p[2] - SC_C[2]) > 0.3, hint: () => [note3([0, 0, 2.9], 'nothing pushes the box')] },
  ],
});

const scSlide = defineProbe<{ vz: number; vy: number }, number>({
  id: 'grasp.scara-fingers-box/slide-rate', concept: 'grasp.scara-fingers-box', pattern: 'set-value', prompt: 'Set each finger’s slide rate (up +).', difficulty: 2,
  generate: (r) => ({ vz: r.pick([-0.5, -0.4, -0.3, 0.3, 0.4, 0.5]), vy: r.pick([-0.4, -0.3, 0.3, 0.4]) }),
  scene: ({ vz, vy }) => {
    const top: V3 = [0, 0, 1.05];
    return scaraScene([
      { k: 'arrow3', from: top, to: [0, 0, 1.05 + vz * 2.4], role: 'accent', width: 3 }, { k: 'text3', at: [0.25, 0, 1.15 + vz * 2.4], text: `${n(Math.abs(vz))} m/s ${vz > 0 ? 'up' : 'down'}`, size: 15, role: 'accent' },
      { k: 'arrow3', from: top, to: [0, vy * 3, 1.05], role: 'accent', width: 3 }, { k: 'text3', at: [0, vy * 3.6, 0.85], text: `${n(Math.abs(vy))} sideways`, size: 15, role: 'accent' },
    ]);
  },
  widget: () => ({ k: 'value', min: -1, max: 1, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ vz }) => vz,
  tolerance: 0.03,
  reveal: ({ vz }) => [{ k: 'text3', at: [0, 0, 2.5], text: `slide ${n(vz)} m/s`, size: 18, role: 'truth' }, ...([1, -1] as const).map((s): El3 => ({ k: 'arrow3', from: [-SC_X * s, 0, 1.6], to: [-SC_X * s, 0, 1.6 + vz * 2], role: 'truth', width: 3 }))],
  hints: () => [
    [ring3([-SC_X, 0, 1.1], 0.25), ring3([SC_X, 0, 1.1], 0.25)],
    [note3([0, 0, 2.4], 'slide is vertical')],
    [note3([0, 0, 2.1], 'tips ride box')],
    [note3([0, 0, -0.25], 'hinges: sideways part')],
  ],
  misconceptions: [
    { test: (v, { vz, vy }) => Math.abs(v - Math.sign(vz) * Math.hypot(vz, vy)) < 0.03, hint: () => [note3([0, 0, 2.8], 'only the vertical part')] },
    { test: (v, { vz }) => Math.abs(v + vz) < 0.03, hint: () => [note3([0, 0, 2.8], 'up counts as positive')] },
    { test: (v, { vz }) => Math.abs(v - vz / 2) < 0.03, hint: () => [note3([0, 0, 2.8], 'each rod: full rate')] },
  ],
});
// ── rate grid shared by offset-tip and joint-rates: one cell = rate 1, centre RG ──
const RG: V2 = [2.7, 0];
const rgEls = (): El2[] => [
  ...[-2, -1, 1, 2].flatMap((k) => [seg([RG[0] + k, -2.1], [RG[0] + k, 2.1], 'fixed', 0.6), seg([RG[0] - 2.1, k], [RG[0] + 2.1, k], 'fixed', 0.6)]),
  seg([RG[0] - 2.2, 0], [RG[0] + 2.2, 0], 'fixed', 1.6), seg([RG[0], -2.2], [RG[0], 2.2], 'fixed', 1.6),
  txt([RG[0] + 2.0, -0.3], 'θ̇_1', 'fixed', 14), txt([RG[0] + 0.4, 2.35], 'θ̇_2', 'fixed', 14),
  txt([RG[0] + 1.0, -0.3], '1', 'fixed', 11), txt([RG[0] - 0.25, 1.0], '1', 'fixed', 11), seg([0.35, -3], [0.35, 3], 'fixed', 1)];
const rgRates = (p: V2): V2 => subP(p, RG);
/** joint columns ẑ × (target − joint_k) for a planar chain */
const colsTo = (pts: readonly V2[], target: V2): V2[] => pts.slice(0, -1).map((q) => perpP(subP(target, q)));

// ═════════════ offset tip: spinning the last joint swings the tip, so joints 1, 2 must cancel it ═════════════
interface OT { q1: number; q2: number; q3: number; l3: number; by: number }
const OT_L = [1.6, 1.4];
const otGeo = (i: OT, d: V2 = [0, 0], d3 = 0) => {
  const f = planarFK([OT_L[0]!, OT_L[1]!, i.l3], [(i.q1 + d[0]) * D, (i.q2 + d[1]) * D, (i.q3 + d3) * D], [-4.5, i.by]);
  return { pts: f.points as V2[], tip: f.tip as V2 };
};
const otSolve = (i: OT) => { const g = otGeo(i), J = colsTo(g.pts, g.tip); return { g, J, r: solve2(J[0]!, J[1]!, mulP(J[2]!, -1)) }; };
const otGhost = (i: OT, r: V2, k = 0.3) => otGeo(i, mulP(r, k / D), k / D);
const offsetTip = defineProbe<OT, V2>({
  id: 'grasp.scara-fingers-box/offset-tip', concept: 'grasp.scara-fingers-box', pattern: 'place-point', prompt: 'Set rates so the tip stays put.', difficulty: 3,
  generate: (r) => until(r, (rr) => {
    const q1 = rr.int(3, 12) * 5, q2 = -rr.int(6, 16) * 5, abs3 = rr.int(-3, 3) * 5;
    return { q1, q2, q3: abs3 - q1 - q2, l3: rr.pick([0.3, 0.4, 0.5, 0.6, 0.7, 0.8]), by: rr.pick([-2.2, -1.8, -1.4]) };
  }, (i) => {
    const { g, J, r } = otSolve(i);
    return Math.abs(cr2(J[0]!, J[1]!)) > 0.3 && g.tip[0] > -1.6 && g.tip[0] < -0.7 && g.pts.every((p, k) => k === 3 || p[0] < g.tip[0] - 0.15) && g.pts.every((p) => Math.abs(p[1]) < 2.6)
      && Math.abs(r[0]) <= 1.9 && Math.abs(r[1]) <= 1.9 && lenP(r) > 0.3;
  }),
  scene: (i) => {
    const g = otGeo(i), t = g.tip;
    return scene2([-5, -3, 5, 3], poly([[t[0], -2.6], [0.1, -2.6], [0.1, 2.6], [t[0], 2.6]], 'given'), txt([(t[0] + 0.1) / 2, 2.2], 'box', 'fixed', 13),
      armEl(g.pts, 'given', 9), pt(g.pts[0]!, 'given', undefined, 6), txt(addP(g.pts[0]!, [0.1, -0.4]), 'joint 1', 'fixed', 12),
      ...spin(g.pts[2]!, 1, 'accent', undefined, 0.3), txt([-3.9, 2.2], 'θ̇_3 = 1', 'accent', 15), pt(t, 'accent', undefined, 5), txt([-3.4, 2.7], `top view; l_3 = ${n(i.l3, 1)}`, 'fixed', 13),
      ...rgEls());
  },
  widget: () => ({ k: 'point', start: addP(RG, [-1.55, 1.65]), snap: 0.05 }),
  truth: (i) => clP(addP(RG, otSolve(i).r)),
  tolerance: 0.15,
  live: (i, p) => {
    const { g, J } = otSolve(i), r = rgRates(p), v = addP(addP(mulP(J[0]!, r[0]), mulP(J[1]!, r[1])), J[2]!), h = otGhost(i, r);
    return [armEl(h.pts, 'pred', 4), ...(lenP(v) > 0.05 ? [arr(g.tip, addP(g.tip, mulP(v, 0.5)), 'pred', 'drift', 2.5)] : [])];
  },
  reveal: (i) => {
    const { g, r } = otSolve(i), h = otGhost(i, r);
    return [truthPoint(addP(RG, r)), armEl(h.pts, 'truth', 4), pt(g.tip, 'truth', undefined, 6), truthText([RG[0], -2.6], `(${n(r[0], 2)}, ${n(r[1], 2)})`, 15), truthText([-2.6, -2.75], 'all joints move', 14)];
  },
  hints: (i) => {
    const { g, J } = otSolve(i);
    return [
      [ring(g.tip, 0.35)],
      [circ(g.pts[2]!, i.l3, 'hint', false, true), note([-2.4, 1.7], `circle of radius ${n(i.l3, 1)}`, 14)],
      [arr(g.tip, addP(g.tip, mulP(J[2]!, 1.2)), 'hint', undefined, 2.5), note([-2.6, -2.25], 'joint 3 drags tip', 14)],
      [arr(g.tip, subP(g.tip, mulP(J[2]!, 1.2)), 'hint', undefined, 2.5), note([-2.6, -2.7], 'joints 1, 2 cancel it', 14)],
    ];
  },
  misconceptions: [
    { test: (p) => lenP(rgRates(p)) < 0.2, hint: () => [note([0, 2.7], 'tip is off the axis', 15)] },
    { test: (p, i) => dst(rgRates(p), mulP(otSolve(i).r, -1)) < 0.2, hint: () => [note([0, 2.7], 'that doubles the drift', 15)] },
  ],
});
P.push(scaraCannot, spinRod, scSlide, offsetTip);

// ═════════════ 23. constraint by differentiating positions ═════════════
interface HT { mode: 'rise' | 'turn'; y0: number; v: number; r: number }
const htY = (i: HT, t: number) => (i.mode === 'rise' ? i.y0 + i.v * t : i.r * Math.sin((PI / 4) * t));
const HT_O: V2 = [-3.2, 0];
const heightSketch = defineProbe<HT, number[]>({
  id: 'grasp.constraint-by-differentiation/tip-height', concept: 'grasp.constraint-by-differentiation', pattern: 'sketch-curve', prompt: 'Sketch the fingertip height against time.', difficulty: 2,
  generate: (r) => ({ mode: r() < 0.55 ? 'rise' : 'turn', y0: r.pick([-1.5, -1, -0.5]), v: r.pick([0.25, 0.5]), r: r.pick([1, 1.5, 2]) }),
  scene: (i) => {
    const c0: V2 = i.mode === 'rise' ? [-2.6, i.y0] : addP(HT_O, [i.r, 0]);
    const pic: El2[] = i.mode === 'rise'
      ? [poly(rectPts(2.2, 1.2, [-3.7, i.y0]), 'given'), arr([-3.7, i.y0 + 0.7], [-3.7, i.y0 + 0.7 + 4 * i.v * 0.5], 'accent', undefined, 3), txt([-4.5, i.y0 + 1.0], `${n(i.v)} m/s`, 'accent', 14)]
      : [circ(HT_O, i.r, 'given', true), seg(HT_O, c0, 'fixed', 1.5, true), pt(HT_O, 'given', 'O', 5), ...spin(HT_O, 1, 'accent', 'π/4 rad/s', 0.35, [0.1, 0.65])];
    return scene2([-5.2, -2.6, 4.6, 2.6], ...pic,
      ...axes2(0, 4.4, -2.4, 2.5, 't (s)', 'height'),
      ...[1, 2, 3, 4].flatMap((x) => [seg([x, -2.3], [x, 2.3], 'fixed', 0.5), txt([x, -0.25], String(x), 'fixed', 12)]),
      ...[-2, -1, 1, 2].map((y) => txt([-0.25, y], String(y), 'fixed', 12)),
      seg(c0, [0, c0[1]], 'fixed', 1, true), ...finger(c0, [-1, 0], 'fixed', 0.12, 0.7));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 4, samples: 17, yMin: -2.3, yMax: 2.3 }),
  truth: (i) => samples((t) => htY(i, t), 0, 4, 17),
  tolerance: 0.25,
  reveal: (i) => {
    // the slope of the height curve is the tip's vertical speed: d/dt of the position equality is the velocity constraint
    const t1 = 1, k = i.mode === 'rise' ? i.v : i.r * (PI / 4) * Math.cos(PI / 4), y1 = htY(i, t1), L = (t: number): V2 => [t, y1 + k * (t - t1)];
    return [{ k: 'curve', f: (t: number) => htY(i, t), from: 0, to: 4, role: 'truth', width: 3 }, truthText([2, 2.4], i.mode === 'rise' ? 'straight line' : 'sine arc', 15),
      seg(L(0.2), L(1.8), 'truth', 2, true), pt([t1, y1], 'truth', undefined, 6), truthText([2.6, -1.9], `slope = tip ẏ = ${n(k, 2)}`, 15)];
  },
  hints: (i) => {
    const c0: V2 = i.mode === 'rise' ? [-2.6, i.y0] : addP(HT_O, [i.r, 0]);
    return [
      [ring(c0, 0.35)],
      [note([2, 2.4], 'tip = contact', 15)],
      [mark([0, htY(i, 0)], 't = 0')],
      [mark([2, htY(i, 2)], 't = 2')],
    ];
  },
  misconceptions: [
    { test: (p, i) => p.every((y) => Math.abs(y - htY(i, 0)) < 0.3), hint: () => [note([2, -2.3], 'tip moves with object', 15)] },
    { test: (p, i) => i.mode === 'turn' && p.every((y, k) => Math.abs(y - (i.r * k) / 16) < 0.35), hint: () => [note([2, -2.3], 'it moves on a circle', 15)] },
  ],
});

interface TS { w: number; r: number }
const TS_O: V2 = [-1.6, -0.6];
const turnSpeed = defineProbe<TS, number>({
  id: 'grasp.constraint-by-differentiation/tip-speed', concept: 'grasp.constraint-by-differentiation', pattern: 'set-value', prompt: 'Set the fingertip speed (m/s).', difficulty: 1,
  generate: (r) => ({ w: r.pick([0.1, 0.2, 0.3, 0.4]), r: r.pick([1.5, 2, 2.5]) }),
  scene: ({ w, r }) => {
    const c: V2 = addP(TS_O, [r, 0]);
    return scene2([-5, -3, 5, 3], poly(rectPts(2 * r, 2, TS_O), 'given'), pt(TS_O, 'given', 'O', 5), ...spin(TS_O, 1, 'accent', `${n(w)} rad/s`, 0.4, [0.3, 0.75]),
      seg(TS_O, c, 'fixed', 1.5, true), txt(addP(TS_O, [r / 2, -0.3]), `${n(r)} m`, 'fixed', 14), ...finger(c, [-1, 0], 'fixed', 0.14, 0.9), txt(addP(c, [0.8, 0.5]), 'glued tip', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: 0, max: 1.2, step: 0.01, start: 0, display: 'slider' }),
  truth: ({ w, r }) => cl(Math.round(w * r * 100) / 100),
  tolerance: 0.015,
  reveal: ({ w, r }) => { const c = addP(TS_O, [r, 0]); return [truthArrow(c, addP(c, [0, w * r * 2.5]), `${n(w * r, 2)} m/s`)]; },
  hints: ({ w, r }) => {
    const c = addP(TS_O, [r, 0]);
    return [
      [ring(c, 0.4)],
      [nudge(c, addP(c, [0, 1.1]), 'tip moves')],
      [seg(TS_O, c, 'hint', 3), note(addP(TS_O, [r / 2, 0.35]), `r = ${n(r)}`, 15)],
      [note([3.2, 2.5], 'v = ω × r', 15)],
    ];
  },
  misconceptions: [
    { test: (v, { w }) => Math.abs(v - w) < 0.015, hint: () => [note([0, -2.6], 'multiply by the distance', 15)] },
    { test: (v, { r }) => Math.abs(v - r) < 0.015, hint: () => [note([0, -2.6], 'scale by the turn rate', 15)] },
    { test: (v, { w, r }) => Math.abs(v - w / r) < 0.015, hint: () => [note([0, -2.6], 'multiply, do not divide', 15)] },
  ],
});

// A body at O turned by φ; the fingertip sits on its contact point r along the body's x axis, so x_f = x_o + r cos φ
// (or y_f = y_o + r sin φ). Differentiating that loop equation in time gives the velocity constraint.
interface LE { r: number; y: boolean; phi: number; m: 0 | 1; order: number[] }
const dotOf = (y: boolean) => (y ? 'ẏ' : 'ẋ');
const leEqs = ({ r, y }: LE) => {
  const c = y ? 'y' : 'x', d = dotOf(y), R = n(r);
  return {
    pos: [`${c}_f = ${c}_o + ${R} ${y ? 'sin' : 'cos'} φ`, `${c}_f = ${c}_o + ${R} ${y ? 'cos' : 'sin'} φ`, `${c}_f = ${R} ${y ? 'sin' : 'cos'} φ`, `${c}_f = ${c}_o − ${R} ${y ? 'sin' : 'cos'} φ`],
    vel: [`${d}_f = ${d}_o ${y ? '+' : '−'} ${R} ${y ? 'cos' : 'sin'} φ φ̇`, `${d}_f = ${d}_o`, `${d}_f = ${d}_o ${y ? '−' : '+'} ${R} ${y ? 'cos' : 'sin'} φ φ̇`, `${d}_f = ${d}_o ${y ? '+' : '−'} ${R} ${y ? 'cos' : 'sin'} φ`],
  };
};
const LE_O: V2 = [1.0, -1.1];
const leGeo = (i: LE) => { const c = addP(LE_O, mulP(u(i.phi), i.r)); return { c, box: rectPts(2 * i.r, 1.3, LE_O, i.phi) }; };
const loopPic = (i: LE): El2[] => {
  const P0: V2 = [-4.2, -2.4], { c, box } = leGeo(i);
  return [
    poly(box, 'given'), oFrame(P0, 'P', 0.6), oFrame(LE_O, 'O', 0.55, i.phi * D),
    seg(LE_O, addP(LE_O, [1.0, 0]), 'fixed', 1, true), arcE(LE_O, 0.8, 0, i.phi, 'accent'), txt(addP(LE_O, mulP(u(i.phi / 2), 1.1)), 'φ', 'accent', 16),
    ...finger(c, mulP(u(i.phi), -1), 'fixed', 0.16, 0.9),
    arr(P0, c, 'accent', undefined, 2), txt(midOff(P0, c, 0.35), 'p_f', 'accent', 15),
    seg(LE_O, c, 'given', 2), txt(midOff(LE_O, c, -0.35), `r = ${n(i.r)}`, 'given', 14),
  ];
};
const whichLoop = defineProbe<LE, number>({
  id: 'grasp.constraint-by-differentiation/loop-equation', concept: 'grasp.constraint-by-differentiation', pattern: 'pick-picture', prompt: 'Differentiate this loop equation in time.', difficulty: 2,
  generate: (r) => ({ r: r.pick([1.5, 2, 2.5]), y: r() < 0.5, phi: r.pick([20, 30, 40, 50]), m: r.int(0, 1) as 0 | 1, order: r.shuffle([0, 1, 2, 3]) }),
  promptFor: ({ m }) => (m === 0 ? 'Which position equation differentiates into this?' : 'Differentiate this loop equation in time.'),
  scene: (i) => scene2([-5, -3, 5, 3], ...loopPic(i), txt([-1.9, 2.55], i.m === 0 ? leEqs(i).vel[0]! : leEqs(i).pos[0]!, 'given', 22), txt([-1.9, 1.95], 'tip glued on', 'fixed', 13)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => textCard(i.m === 0 ? leEqs(i).pos[k]! : leEqs(i).vel[k]!, 20)) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: (i) => [truthText([-1.9, 1.35], i.m === 0 ? leEqs(i).pos[0]! : leEqs(i).vel[0]!, 20), truthText([-1.9, 0.8], i.y ? 'd/dt sin φ = cos φ φ̇' : 'd/dt cos φ = −sin φ φ̇', 16)],
  hints: (i) => [
    [box([-1.9, 2.55], 4.6, 0.7)],
    [note([2.8, 2.7], 'd/dt both sides', 15)],
    [note([2.8, 2.2], 'chain rule: × φ̇', 15)],
    [note([2.8, 1.7], i.y ? 'sin φ → cos φ' : 'cos φ → −sin φ', 15)],
  ],
  misconceptions: [
    { test: (p, { m, order }) => m === 1 && order[p] === 1, hint: () => [note([0, -2.8], 'the body also turns', 15)] },
    { test: (p, { m, order }) => m === 1 && order[p] === 2, hint: ({ y }) => [note([0, -2.8], y ? 'sin φ turns into +cos φ' : 'cos φ turns into −sin φ', 15)] },
    { test: (p, { m, order }) => m === 1 && order[p] === 3, hint: () => [note([0, -2.8], 'chain rule: times φ̇', 15)] },
    { test: (p, { m, order }) => m === 0 && order[p] === 2, hint: () => [note([0, -2.8], 'the body moves too', 15)] },
    { test: (p, { m, order }) => m === 0 && (order[p] === 1 || order[p] === 3), hint: () => [note([0, -2.8], 'differentiate it and compare', 15)] },
  ],
});
P.push(heightSketch, turnSpeed, whichLoop);

// ═════════════ 24. two arms lifting one beam ═════════════
const CL_B1: V2 = [-3.8, -2.6], CL_B2: V2 = [3.8, -2.6], CL_L = 2.5, CL_G = 1.8;
const clArm = (b: V2, tip: V2, up: boolean): V2[] => {
  const q = twoLinkIK(CL_L, CL_L, tip[0] - b[0], tip[1] - b[1], up);
  return q ? (planarFK([CL_L, CL_L], q, b).points as V2[]) : [b, tip];
};
const beamEl = (c: V2, deg: number, role: Role = 'given', fill = true, s = 1): El2 => poly(rectPts(4.4 * s, 0.36 * s, mulP(c, s), deg), role, fill, 2);
const grips = (c: V2, deg: number): [V2, V2] => [addP(c, mulP(u(deg), -CL_G)), addP(c, mulP(u(deg), CL_G))];
const CL_C0: V2 = [0, 0.2];
// One grip (side `s`: 0 left, 1 right) is carried straight up by hA; the other arm lifts its grip to a new height hB
// and lets it slide sideways, so the rigid beam keeps its grips 3.6 apart. New pose: centre = midpoint, angle = atan2.
interface BP { s: 0 | 1; a0: number; hA: number; hB: number }
const bpGeo = (i: BP) => {
  const g0 = grips(CL_C0, i.a0), A0 = g0[i.s]!, B0 = g0[1 - i.s]!, A = addP(A0, [0, i.hA]), yB = B0[1] + i.hB, dy = yB - A[1];
  const dx = Math.sqrt(Math.max(0, (2 * CL_G) ** 2 - dy * dy)) * (i.s === 0 ? 1 : -1), B: V2 = [A[0] + dx, yB];
  const [L, R] = i.s === 0 ? [A, B] : [B, A], c = lerpP(L, R, 0.5), t = Math.atan2(R[1] - L[1], R[0] - L[0]);
  return { A0, B0, A, B, L, R, c, t };
};
const beamPose = defineProbe<BP, { t: number; x: number; y: number }>({
  id: 'grasp.coordinated-lifting/beam-pose', concept: 'grasp.coordinated-lifting', pattern: 'place-frame', prompt: 'Place the beam after both grips rise.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ s: rr.pick([0, 1] as const), a0: rr.pick([-10, 0, 0, 10]), hA: rr.pick([0, 0.4, 0.8]), hB: rr.pick([0.2, 0.6, 1, 1.4, 1.8]) }), (i) => {
    const g = bpGeo(i);
    return Math.abs(i.hB - i.hA) >= 0.4 && Math.abs(g.B[1] - g.A[1]) < 2.6 && Math.abs(g.t / D - i.a0) > 6 && g.L[1] < 2.6 && g.R[1] < 2.6;
  }),
  scene: (i) => {
    const g = bpGeo(i), [gl, gr] = grips(CL_C0, i.a0), sgB = i.s === 0 ? 1 : -1;
    return scene2([-5, -3, 5, 3], grid(1), beamEl(CL_C0, i.a0, 'fixed', true), oFrame(CL_C0, 'B', 0.6, i.a0 * D),
      armEl(clArm(CL_B1, gl, true), 'fixed', 10), armEl(clArm(CL_B2, gr, false), 'fixed', 10),
      i.hA > 0 ? arr(addP(g.A0, [-0.45 * sgB, 0]), addP(g.A0, [-0.45 * sgB, i.hA]), 'accent', `up ${n(i.hA)}`, 3) : pt(g.A0, 'accent', 'stays', 7),
      seg([g.B0[0] - 1.3, g.B[1]], [g.B0[0] + 1.3, g.B[1]], 'accent', 1.5, true), arr(addP(g.B0, [0.45 * sgB, 0]), addP(g.B0, [0.45 * sgB, i.hB]), 'accent', `up ${n(i.hB)}`, 3),
      txt(addP([g.B0[0], g.B[1]], [0.9 * sgB, 0.35]), 'slides here', 'accent', 13),
      txt([0, 2.7], 'grips 3.6 apart', 'fixed', 13), txt(addP(g.A0, [-1.1 * sgB, -0.55]), 'straight up', 'fixed', 13));
  },
  widget: (i) => ({ k: 'frame', start: { t: i.a0 * D, x: CL_C0[0], y: CL_C0[1] - 1.2 }, snap: { pos: 0.05, ang: 2 * D } }),
  truth: (i) => { const g = bpGeo(i); return { t: cl(g.t), x: cl(g.c[0]), y: cl(g.c[1]) }; },
  live: (_i, p) => [beamEl([p.x, p.y], p.t / D, 'accent', false)],
  reveal: (i) => { const g = bpGeo(i); return [truthFrame({ t: g.t, x: g.c[0], y: g.c[1] }, `${n(g.t / D, 0)}°`), beamEl(g.c, g.t / D, 'truth', false), truthPoint(g.A), truthPoint(g.B)]; },
  hints: (i) => {
    const g = bpGeo(i);
    return [
      [ring(g.A, 0.4)],
      [mark(g.A, 'held grip'), seg([g.B0[0] - 2, g.B[1]], [g.B0[0] + 2, g.B[1]], 'hint', 2, true)],
      [circ(g.A, 2 * CL_G, 'hint', false, true), note([0, -2.6], 'grip 2 on circle', 15)],
      [mark(g.B, 'other grip'), seg(g.A, g.B, 'hint', 2, true)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p.t - i.a0 * D) < 3 * D, hint: () => [note([0, -2.6], 'a rigid beam must tilt', 15)] },
    { test: (p, i) => { const g = bpGeo(i); return Math.sign(p.t - i.a0 * D) !== Math.sign(g.t - i.a0 * D) && Math.abs(p.t - i.a0 * D) > 3 * D; }, hint: () => [note([0, -2.6], 'the higher grip end rises', 15)] },
    { test: (p, i) => { const g = bpGeo(i), e = addP([p.x, p.y], mulP([Math.cos(p.t), Math.sin(p.t)], (i.s === 0 ? -1 : 1) * CL_G)); return dst(e, g.A) > 0.3; }, hint: () => [note([0, -2.6], 'held grip goes straight up', 15)] },
  ],
});

interface GV { a: number; v: V2; w: number }
const GV_C: V2 = [-1, -0.4];
const gvGeo = (i: GV) => { const [gl, gr] = grips(GV_C, i.a), r = subP(gr, GV_C), wr = wx(i.w, r); return { gl, gr, r, wr, tip: addP(gr, addP(i.v, wr)) }; };
const gripVel = defineProbe<GV, V2>({
  id: 'grasp.coordinated-lifting/grip-velocity', concept: 'grasp.coordinated-lifting', pattern: 'place-vector', prompt: 'Draw the right grip’s velocity.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ a: rr.pick([-10, 0, 10]), v: [rr.pick([-1, -0.5, 0, 0.5, 1]), rr.pick([0, 0.5, 1])] as V2, w: rr.pick([-0.5, -0.25, 0.25, 0.5]) }),
    (i) => { const g = gvGeo(i); return lenP(subP(g.tip, g.gr)) > 0.5 && dst(g.tip, addP(g.gr, [0, -1])) > 0.6 && g.tip[0] < 4.7 && g.tip[1] < 2.8 && g.tip[1] > -2.8 && lenP(i.v) > 0.4; }),
  scene: (i) => {
    const g = gvGeo(i);
    return scene2([-5, -3, 5, 3], grid(1), beamEl(GV_C, i.a), pt(GV_C, 'given', 'C', 5), pt(g.gr, 'given', undefined, 6),
      armEl(clArm(CL_B1, g.gl, true), 'fixed', 9), armEl(clArm(CL_B2, g.gr, false), 'fixed', 9),
      arr(GV_C, addP(GV_C, i.v), 'accent', 'v_C', 3), ...spin(GV_C, i.w, 'accent', `ω = ${n(i.w)}`, 0.5, [0, -0.95]),
      txt([-3.6, 2.7], 'cm/s; grid 1 cm', 'fixed', 13));
  },
  widget: (i) => { const g = gvGeo(i); return { k: 'vector', from: g.gr, start: addP(g.gr, [0, -1]), snap: 0.05 }; },
  truth: (i) => clP(gvGeo(i).tip),
  tolerance: 0.25,
  reveal: (i) => {
    const g = gvGeo(i), mid = addP(g.gr, i.v);
    return [seg(GV_C, g.gr, 'truth', 1.2, true), arr(g.gr, mid, 'truth', undefined, 2), arr(mid, g.tip, 'truth', undefined, 2), truthArrow(g.gr, g.tip),
      truthText(addP(g.tip, mulP(unitP(subP(g.tip, g.gr)), 0.45)), 'v + ω×r', 15)];
  },
  hints: (i) => {
    const g = gvGeo(i);
    return [
      [ring(g.gr, 0.4)],
      [arr(g.gr, addP(g.gr, i.v), 'hint', 'carry v', 2.5)],
      [seg(GV_C, g.gr, 'hint', 3), note(addP(GV_C, mulP(g.r, 0.5)), 'r', 16)],
      [arr(g.gr, addP(g.gr, g.wr), 'hint', 'ω × r', 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const g = gvGeo(i); return dst(p, addP(g.gr, i.v)) < 0.25; }, hint: () => [note([0, 2.7], 'add the spin part', 15)] },
    { test: (p, i) => { const g = gvGeo(i); return dst(p, addP(g.gr, g.wr)) < 0.25; }, hint: () => [note([0, 2.7], 'add the beam’s v', 15)] },
    { test: (p, i) => { const g = gvGeo(i); return dst(p, addP(g.gr, subP(i.v, g.wr))) < 0.25; }, hint: () => [note([0, 2.7], 'check the spin direction', 15)] },
  ],
});

type CLK = 'ok' | 'flat' | 'flip' | 'one';
const clTips = (k: CLK, h: number, phi: number): [V2, V2] => {
  const c: V2 = [0, h], [okL, okR] = grips(c, phi);
  if (k === 'ok') return [okL, okR];
  if (k === 'flat') return grips(c, 0);
  if (k === 'flip') return grips(c, -phi);
  return phi < 0 ? [[-CL_G, 0], okR] : [okL, [CL_G, 0]];
};
const clCard = (k: CLK, h: number, phi: number): Scene2 => {
  const s = 0.5, [tl, tr] = clTips(k, h, phi), S = (p: V2) => mulP(p, s);
  return card([-2.4, -1.5, 2.4, 1.35], beamEl([0, 0], 0, 'fixed', false, s),
    armEl(clArm(CL_B1, tl, true).map(S), 'given', 6), armEl(clArm(CL_B2, tr, false).map(S), 'given', 6), pt(S(tl), 'accent', undefined, 4), pt(S(tr), 'accent', undefined, 4));
};
const keepGrips = defineProbe<{ h: number; phi: number; ks: CLK[] }, number>({
  id: 'grasp.coordinated-lifting/keep-grips', concept: 'grasp.coordinated-lifting', pattern: 'pick-picture', prompt: 'Which arm poses keep both grips on?', difficulty: 2,
  generate: (r) => ({ h: r.pick([0.6, 0.9]), phi: r.pick([-24, -18, 18, 24]), ks: r.shuffle(['ok', 'flat', 'flip', 'one'] as CLK[]) }),
  scene: ({ h, phi }) => {
    const [gl, gr] = grips([0, 0], 0);
    return scene2([-5, -3, 5, 3], beamEl([0, 0], 0, 'fixed', false), beamEl([0, h], phi, 'given'),
      armEl(clArm(CL_B1, gl, true), 'fixed', 10), armEl(clArm(CL_B2, gr, false), 'fixed', 10),
      arr([0, 0], [0, h], 'accent', undefined, 2.5), ...curl([0, h], 0.7, phi > 0 ? -20 : 200, phi > 0 ? 20 + phi : 160 + phi, 'accent'),
      txt([-3.6, 2.7], 'outline: before', 'fixed', 13), txt([3.6, 2.7], `up ${n(h)}, turn ${Math.abs(phi)}°`, 'accent', 14));
  },
  widget: ({ h, phi, ks }) => ({ k: 'choice', options: ks.map((k) => clCard(k, h, phi)) }),
  truth: ({ ks }) => ks.indexOf('ok'),
  reveal: ({ h, phi }) => { const [tl, tr] = clTips('ok', h, phi); return [beamEl([0, h], phi, 'truth', false), armEl(clArm(CL_B1, tl, true), 'truth', 7), armEl(clArm(CL_B2, tr, false), 'truth', 7), truthPoint(tl), truthPoint(tr)]; },
  hints: ({ h, phi }) => {
    const [tl, tr] = clTips('ok', h, phi);
    return [
      [ring(tl, 0.4), ring(tr, 0.4)],
      [note([0, -2.3], 'grips ride beam', 15)],
      [seg(mulP(subP(tl, [0, h]), 1.3), mulP(subP(tr, [0, h]), 1.3), 'hint', 2, true), note([0, -2.8], 'beam tilts too', 15)],
      [mark(tl), mark(tr)],
    ];
  },
  misconceptions: [
    { test: (p, { ks }) => ks[p] === 'flat', hint: () => [note([0, 2.2], 'the beam also tilts', 15)] },
    { test: (p, { ks }) => ks[p] === 'flip', hint: () => [note([0, 2.2], 'tilt the other way', 15)] },
    { test: (p, { ks }) => ks[p] === 'one', hint: () => [note([0, 2.2], 'both grips must move', 15)] },
  ],
});
// ═════════════ coordinated lifting: grip velocity ω × r becomes the arm's joint rates ═════════════
interface JR { phi: number; w: number; bx: number; up: boolean }
const JR_C: V2 = [-2.4, 0.4], JR_R = 1.6, JR_L: [number, number] = [1.5, 1.4];
const jrGeo = (i: JR) => {
  const E = addP(JR_C, mulP(u(i.phi), JR_R)), B: V2 = [i.bx, -2.5], q = twoLinkIK(JR_L[0], JR_L[1], E[0] - B[0], E[1] - B[1], i.up);
  const pts = q ? (planarFK(JR_L, q, B).points as V2[]) : [B, B, E];
  const J = colsTo(pts, E), v = wx(i.w, subP(E, JR_C)), r = solve2(J[0]!, J[1]!, v);
  return { E, B, q, pts, J, v, r };
};
const jrBeam = (i: JR, k = 0.3): El2 => { const a = i.phi + (i.w * k) / D; return seg(subP(JR_C, mulP(u(a), JR_R)), addP(JR_C, mulP(u(a), JR_R)), 'fixed', 2, true); };
const jrStep = (i: JR, rt: V2, k = 0.3) => { const g = jrGeo(i); return planarFK(JR_L, [g.q![0] + rt[0] * k, g.q![1] + rt[1] * k], g.B).points as V2[]; };
const jointRates = defineProbe<JR, V2>({
  id: 'grasp.coordinated-lifting/joint-rates', concept: 'grasp.coordinated-lifting', pattern: 'place-point', prompt: 'Set the arm’s rates to follow the beam.', difficulty: 3,
  generate: (r) => until(r, (rr) => ({ phi: rr.pick([-60, -40, -20, 0, 20]), w: rr.pick([-1, -0.5, 0.5, 1]), bx: rr.pick([-1.6, -1.0, -0.6]), up: rr() < 0.5 }), (i) => {
    const g = jrGeo(i);
    return !!g.q && Math.abs(cr2(g.J[0]!, g.J[1]!)) > 0.4 && g.pts.every((p) => p[0] > -4.8 && p[0] < 0.1 && p[1] > -2.8 && p[1] < 2.8)
      && Math.abs(g.r[0]) <= 1.9 && Math.abs(g.r[1]) <= 1.9 && lenP(g.r) > 0.3;
  }),
  scene: (i) => {
    const g = jrGeo(i), A = subP(JR_C, mulP(u(i.phi), JR_R));
    return scene2([-5, -3, 5, 3], seg(A, g.E, 'given', 10), pt(JR_C, 'given', undefined, 5), ...spin(JR_C, i.w, 'accent', `ω = ${n(i.w)}`, 0.4, [0, 0.75]),
      armEl(g.pts, 'fixed', 7), pt(g.B, 'given', undefined, 6), txt(addP(g.B, [0, -0.35]), 'arm base', 'fixed', 12), circ(g.E, 0.16, 'accent', true),
      txt([-2.6, 2.7], 'beam also rises', 'fixed', 13), ...rgEls());
  },
  widget: () => ({ k: 'point', start: addP(RG, [1.55, -1.65]), snap: 0.05 }),
  truth: (i) => clP(addP(RG, jrGeo(i).r)),
  tolerance: 0.15,
  live: (i, p) => {
    const g = jrGeo(i), rt = rgRates(p), gap = subP(addP(mulP(g.J[0]!, rt[0]), mulP(g.J[1]!, rt[1])), g.v);
    return [jrBeam(i), armEl(jrStep(i, rt), 'pred', 4), ...(lenP(gap) > 0.05 ? [arr(g.E, addP(g.E, mulP(gap, 0.5)), 'pred', 'gap', 2.5)] : [])];
  },
  reveal: (i) => {
    const g = jrGeo(i), w3 = i.w - g.r[0] - g.r[1];
    return [jrBeam(i), truthPoint(addP(RG, g.r)), armEl(jrStep(i, g.r), 'truth', 4), truthArrow(g.E, addP(g.E, g.v)),
      truthText([RG[0], -2.6], `(${n(g.r[0], 2)}, ${n(g.r[1], 2)})`, 15), truthText([-2.6, -2.75], `wrist: θ̇_3 = ${n(w3, 2)}`, 14)];
  },
  hints: (i) => {
    const g = jrGeo(i);
    return [
      [ring(g.E, 0.35)],
      [arr(g.E, addP(g.E, g.v), 'hint', 'ω × r', 2.5), seg(JR_C, g.E, 'hint', 1.5, true)],
      [arr(g.E, addP(g.E, g.J[0]!), 'hint', 'joint 1', 2), arr(g.E, addP(g.E, g.J[1]!), 'hint', 'joint 2', 2)],
      [note([-2.6, 2.25], 'mix to make ω × r', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(rgRates(p), [i.w, 0]) < 0.2 || dst(rgRates(p), [i.w, i.w]) < 0.2, hint: () => [note([0, 2.7], 'match the grip, not ω', 15)] },
    { test: (p, i) => dst(rgRates(p), mulP(jrGeo(i).r, -1)) < 0.2, hint: () => [note([0, 2.7], 'check the spin direction', 15)] },
  ],
});
P.push(beamPose, gripVel, keepGrips, jointRates);
