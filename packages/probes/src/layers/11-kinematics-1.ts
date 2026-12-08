// Chapter 3, manipulator kinematics. Every probe is a robot arm: where the tool ends up, which
// joints move what, which joint angles reach a target, which way an elbow flips, what it can reach.
// Planar arms use angles in degrees (θ measured counter-clockwise; home = links along +x).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, shuffled, scramble, n, DEG,
  type El2, type El3, type V2, type V3, type Pose2, type Scene2, type Role, type ProbeDef,
} from '../kit.ts';
import {
  planarFK, twoLinkIK, rotX, rotY, rotZ, homog, mul, mulV, transpose, cross, norm, identity, eulerZYZ,
  poe, poePartials, revoluteTwist, applySE3, rotOf, transOf, rotationAngle, subproblem1, type Mat, type Twist,
} from '@crucible/math';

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
const cross2 = (a: V2, b: V2) => a[0] * b[1] - a[1] * b[0];
const rotP = (p: V2, deg: number, c: V2 = [0, 0]): V2 => {
  const t = deg * D, x = p[0] - c[0], y = p[1] - c[1];
  return [c[0] + x * Math.cos(t) - y * Math.sin(t), c[1] + x * Math.sin(t) + y * Math.cos(t)];
};
const angOf = (v: V2) => Math.atan2(v[1], v[0]) / D;
const wrapD = (d: number) => { const x = ((((d + 180) % 360) + 360) % 360) - 180; return x === -180 ? 180 : x; };
const adiff = (a: number, b: number) => Math.abs(wrapD(a - b));
const dg = (d: number) => `${n(d)}°`;
const sdg = (d: number) => `${d > 0 ? '+' : ''}${n(d)}°`;
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];

/** Planar serial chain from @crucible/math: joints (base…tip), tip and tool heading (deg). q are relative angles in degrees. */
function chain(L: readonly number[], q: readonly number[], base: V2 = [0, 0], t0 = 0) {
  const f = planarFK(L, q.map((x, i) => (x + (i === 0 ? t0 : 0)) * D), base);
  const pts = f.points.map((p) => clP([p[0], p[1]]));
  return { pts, tip: pts[pts.length - 1]!, head: f.heading / D };
}
const pose = (p: V2, headDeg: number): Pose2 => ({ t: headDeg * D, x: p[0], y: p[1] });
const poseAt = (c: { tip: V2; head: number }) => pose(c.tip, c.head);

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'given', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', dash = false, fill = false): El2 => ({ k: 'circle', c, r, role, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}) });
/** A curved arrow from angle a0 to a1 (degrees) on a circle about c (head at a1). */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(14, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role), arr(addP(c, mulP(u(back), r)), addP(c, mulP(u(a1), r)), role, label)];
};
const arm = (pts: readonly V2[], role: Role = 'given', extra: { opacity?: number; dash?: boolean; width?: number } = {}): El2 => ({ k: 'arm', pts, role, ...extra });
const ghostArm = (pts: readonly V2[], opacity = 0.3): El2 => ({ k: 'arm', pts, role: 'fixed', opacity });
const fr = (p: Pose2, role: Role = 'given', label?: string, len = 0.8, dash = false): El2 => ({ k: 'frame', pose: p, role, len, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const grid = (step = 1, labels?: number): El2 => ({ k: 'grid', step, role: 'fixed', ...(labels ? { labels } : {}) });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, width = 2): El2 =>
  ({ k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, fill, role, width });
const poly = (pts: readonly V2[], role: Role = 'accent', fill = true, width = 2): El2 => ({ k: 'polyline', pts, closed: true, fill, role, width });
const body = (p: Pose2, shape: readonly V2[], role: Role = 'given', opacity?: number): El2 => ({ k: 'body', pose: p, shape, role, ...(opacity !== undefined ? { opacity } : {}) });
const hseg = (a: V2, b: V2, width = 5): El2 => seg(a, b, 'hint', width);
/** Points of an arc (deg) for polygons. */
const arcPts = (c: V2, r: number, a0: number, a1: number, k = 20): V2[] => Array.from({ length: k + 1 }, (_, i) => addP(c, mulP(u(a0 + ((a1 - a0) * i) / k), r)));
/** A filled annular sector (no seam stroke) plus its outline. */
function sector(c: V2, r0: number, r1: number, a0: number, a1: number, role: Role = 'accent', k = 20): El2[] {
  const full = Math.abs(a1 - a0) >= 359.9;
  const outer = arcPts(c, r1, a0, a1, k), inner = r0 > 1e-6 ? arcPts(c, r0, a1, a0, k) : [c];
  const els: El2[] = [{ k: 'polyline', pts: [...outer, ...inner], closed: true, fill: true, role, width: 0 }];
  if (full) { els.push(circ(c, r1, role)); if (r0 > 1e-6) els.push(circ(c, r0, role)); }
  else els.push({ k: 'polyline', pts: [...outer, ...inner], closed: true, role, width: 2 });
  return els;
}
/** Small base marker (a ground triangle) for hand-drawn linkages. */
const ground = (p: V2, role: Role = 'fixed'): El2 => poly([[p[0] - 0.32, p[1] - 0.28], [p[0] + 0.32, p[1] - 0.28], [p[0], p[1]]], role, true, 1.5);
const card = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
/** The ⊙ symbol: an axis pointing out of the page (or ⊗ into it). */
const axisSym = (at: V2, out = true, role: Role = 'accent', size = 24): El2 => txt(at, out ? '⊙' : '⊗', role, size);

// ── 3D helpers ──
const ad3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (v: readonly number[], s: number): V3 => [v[0]! * s, v[1]! * s, v[2]! * s];
const cl3 = (v: readonly number[]): V3 => [cl(v[0]!), cl(v[1]!), cl(v[2]!)];
const d3 = (a: readonly number[], b: readonly number[]) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!);
const I4: Mat = homog(identity(3), [0, 0, 0]);
const t3 = (at: V3, text: string, role: El3['role'] = 'given'): El3 => ({ k: 'text3', at, text, role });
const f3 = (g: Mat, role: El3['role'], label?: string, len = 0.8, dash?: boolean): El3 => ({ k: 'frame3', g, role, len, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
type View3 = { distance: number; target: V3; yaw: number; pitch: number };
const cam = (distance: number, target: V3, yaw = -0.9, pitch = 0.45): View3 => ({ distance, target, yaw, pitch });
/** A world point that lands at screen position (sx, sy) ∈ [−1, 1]² for this camera: keeps 3D labels inside the view. */
function hud(v: View3, sx: number, sy: number): V3 {
  const f = [-Math.cos(v.pitch) * Math.cos(v.yaw), -Math.cos(v.pitch) * Math.sin(v.yaw), -Math.sin(v.pitch)];
  const rr = cross(f, [0, 0, 1]), rn = norm(rr), r = [rr[0] / rn, rr[1] / rn, rr[2] / rn], up = cross(r, f);
  const h = Math.tan(20 * D) * v.distance;
  return [0, 1, 2].map((i) => v.target[i]! + r[i]! * sx * h * 2.0 + up[i]! * sy * h * 0.9) as unknown as V3;
}
const hudT = (v: View3, sx: number, sy: number, text: string, role: El3['role'] = 'given'): El3 => ({ k: 'text3', at: hud(v, sx, sy), text, role });
/** A circle in 3D about axis w (unit) through c with radius vector v (perpendicular to w). */
const circle3 = (c: V3, w: V3, v: V3, a0 = 0, a1 = 360, k = 36): V3[] =>
  Array.from({ length: k + 1 }, (_, i) => ad3(c, mulV(rodrigues(w, (a0 + ((a1 - a0) * i) / k) * D), v)));
/** A curled arrow in 3D: an arc about axis w through c (radius vector v ⟂ w) in the + (right-hand) sense, with a head and a label. */
function spin3(c: V3, w: V3, v: V3, role: El3['role'] = 'accent', label?: string, a1 = 250): El3[] {
  const pts = circle3(c, w, v, 0, a1, 18).map(cl3), end = pts[pts.length - 1]!, prev = pts[pts.length - 3]!;
  return [{ k: 'path3', pts, role, width: 3 }, { k: 'arrow3', from: prev, to: end, role, ...(label ? { label } : {}) }];
}
function rodrigues(w: readonly number[], a: number): number[][] {
  const [x, y, z] = [w[0]!, w[1]!, w[2]!], c = Math.cos(a), s = Math.sin(a), C = 1 - c;
  return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s], [y * x * C + z * s, c + y * y * C, y * z * C - x * s], [z * x * C - y * s, z * y * C + x * s, c + z * z * C]];
}

/** The 3D elbow arm used across the chapter: base yaw about z, shoulder and elbow about −x (as in the book: θ₂ > 0 lowers the arm), home stretched along +y. */
function elbow3(l0: number, l1: number, l2: number, q: readonly number[]) {
  const tw: Twist[] = [revoluteTwist([0, 0, 1], [0, 0, 0]), revoluteTwist([-1, 0, 0], [0, 0, l0]), revoluteTwist([-1, 0, 0], [0, l1, l0])];
  const th = [q[0]! * D, q[1]! * D, q[2]! * D];
  const parts = poePartials(tw, th);
  const sh: V3 = [0, 0, l0];
  const el = cl3(applySE3(parts[1]!, [0, l1, l0]));
  const g = poe(tw, homog(identity(3), [0, l1 + l2, l0]), th);
  const wr = cl3(transOf(g));
  return { joints: [[0, 0, 0] as V3, sh, el, wr] as V3[], g, sh, el, wr };
}

// ═════════════ 1. lower pairs ═════════════
const lpHelical = defineProbe<{ p: number; turn: number }, number>({
  id: 'kinematics.lower-pairs/helical-slide', concept: 'kinematics.lower-pairs', pattern: 'set-value', prompt: 'Where does the nut slide to?', difficulty: 2,
  generate: (r) => {
    let p = 1, turn = 90;
    do { p = r.pick([1, 2, 3, 4]); turn = r.pick([90, 180, 270, 450, 540, 720]); } while ((p * turn) / 360 > 8 || (p * turn) / 360 < 0.5);
    return { p, turn };
  },
  scene: ({ p, turn }) => {
    const threads: El2[] = [];
    for (let x = -0.5; x < 8.4; x += p) threads.push(seg([x, -0.22], [x + p * 0.45, 0.22], 'fixed', 1.5));
    return scene2([-0.8, -2.4, 8.8, 2.8],
      { k: 'numberline', from: 0, to: 8, step: 1, role: 'fixed' },
      seg([-0.7, -0.22], [8.6, -0.22], 'fixed', 1.5), seg([-0.7, 0.22], [8.6, 0.22], 'fixed', 1.5), ...threads,
      rect(-0.3, -0.6, 0.3, 0.6, 'given'),
      ...curl([0, 0], 0.95, 20, 160, 'accent'),
      txt([0, 1.55], `turn ${turn}°`, 'accent', 20),
      txt([4.6, 2.25], `pitch ${p} per turn`, 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.25, start: 0, display: 'numberline' }),
  truth: ({ p, turn }) => (p * turn) / 360,
  reveal: ({ p, turn }) => { const d = (p * turn) / 360; return [rect(d - 0.3, -0.6, d + 0.3, 0.6, 'truth'), truthPoint([d, 0], n(d)), truthText([4.6, -1.8], `${n(turn / 360)} × ${p} = ${n(d)}`, 18)]; },
  hints: ({ p, turn }) => [
    [box([4.6, 2.25], 4.6, 0.6), ring([0, 0], 0.75)],
    [nudge([0.4, 1.0], [2.4, 1.0], 'slides along')],
    [bracket(0, p, -0.95), note([p / 2, -1.45], '1 turn', 14)],
    [note([4.6, -1.95], `${turn}° = ${n(turn / 360)} turns`)],
  ],
  misconceptions: [
    { test: (v, { p }) => v === p, hint: () => [note([6.4, 1.35], 'not one turn')] },
    { test: (v, { p, turn }) => v === (p * turn) / 180, hint: () => [note([6.4, 1.35], 'one turn = 360°')] },
    { test: (v, { p, turn }) => p !== 1 && v === turn / 360, hint: () => [note([6.4, 1.35], 'times the pitch')] },
  ],
});

const KINDS = ['revolute', 'prismatic', 'helical', 'cylindrical', 'spherical', 'planar'] as const;
const KDOF = [1, 1, 1, 2, 3, 3];
const ellipse = (c: V2, rx: number, ry: number, role: Role, width = 2): El2 => ({ k: 'polyline', closed: true, role, width, pts: Array.from({ length: 20 }, (_, i) => addP(c, [rx * Math.cos((i / 20) * 2 * Math.PI), ry * Math.sin((i / 20) * 2 * Math.PI)])) });
function jointPic(kind: number): El2[] {
  switch (kind) {
    case 0: return [rect(-2.4, -0.55, 0.2, 0.55, 'fixed'), rect(0, -0.3, 2.4, 0.3, 'given'), circ([0, 0], 0.22, 'given'), pt([0, 0], 'given', undefined, 4)];
    case 1: return [rect(-2.4, -0.6, 0.6, 0.6, 'fixed', false), rect(-1.6, -0.3, 2.4, 0.3, 'given')];
    case 2: {
      const th: El2[] = []; for (let x = -2.3; x < 2.3; x += 0.5) th.push(seg([x, -0.25], [x + 0.22, 0.25], 'fixed', 1.5));
      return [rect(-2.5, -0.25, 2.5, 0.25, 'fixed', false), ...th, rect(-0.4, -0.7, 0.4, 0.7, 'given')];
    }
    case 3: return [rect(-2.4, -0.6, 0.6, 0.6, 'fixed', false), ellipse([0.6, 0], 0.2, 0.6, 'fixed'), rect(-1.6, -0.3, 2.4, 0.3, 'given'), ellipse([2.4, 0], 0.1, 0.3, 'given')];
    case 4: return [rect(-0.25, -2.0, 0.25, -0.6, 'fixed'), arcE([0, 0], 0.78, 200, 340, 'fixed'), circ([0, 0], 0.55, 'given', false, true), rect(-0.15, 0.5, 0.15, 1.6, 'given')];
    default: return [rect(-2.6, -1.0, 2.6, -0.5, 'fixed'), rect(-0.9, -0.5, 0.9, 0.5, 'given')];
  }
}
/** A curved arrow along part of an ellipse about c (angles in degrees, head at a1): a turn seen edge-on. */
function ellArc(c: V2, rx: number, ry: number, a0: number, a1: number, role: Role, label?: string): El2[] {
  const P = (a: number): V2 => addP(c, [rx * Math.cos(a * D), ry * Math.sin(a * D)]);
  const back = a1 - Math.sign(a1 - a0) * 12;
  return [{ k: 'polyline', pts: Array.from({ length: 13 }, (_, i) => P(a0 + ((back - a0) * i) / 12)), role, width: 2.5 }, arr(P(back), P(a1), role, label)];
}
function jointMoves(kind: number, role: Role): El2[] {
  switch (kind) {
    case 0: return [...curl([0, 0], 0.75, 30, 150, role, 'turn')];
    case 1: return [arr([0.4, 0.95], [1.9, 0.95], role, 'slide')];
    case 2: return [...curl([0, 0], 1.0, 30, 150, role), arr([0.6, -1.05], [1.6, -1.05], role, 'linked')];
    case 3: return [...curl([2.4, 0], 0.65, -60, 70, role, 'turn'), arr([0.9, 0.95], [1.9, 0.95], role, 'slide')];
    // three turns about the ball's centre, no slide: swing in the page, tilt out of it, spin about the stem
    case 4: return [...curl([0, 0], 0.95, 100, 200, role, 'swing'), ...ellArc([0, 0.25], 1.25, 0.32, 200, 330, role, 'tilt'), ...ellArc([0, 1.3], 0.4, 0.13, 210, 330, role, 'spin')];
    default: return [arr([0.9, 0], [2.0, 0], role), arr([0, 0.55], [0, 1.6], role), ...curl([0, 0], 1.15, 100, 170, role, 'spin')];
  }
}
const lpDof = defineProbe<{ kind: number; showName: boolean }, number>({
  id: 'kinematics.lower-pairs/count-freedoms', concept: 'kinematics.lower-pairs', pattern: 'count', prompt: 'How many freedoms does this joint allow?', difficulty: 2,
  // on half the seeds the joint's name is hidden: read the mechanism from the drawing (hint 1 names it)
  generate: (r) => ({ kind: r.int(0, 5), showName: r() < 0.5 }),
  scene: ({ kind, showName }) => scene2([-3, -2.3, 3, 2.6], ...jointPic(kind), showName && txt([0, 2.25], KINDS[kind]!, 'accent', 22)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ kind }) => KDOF[kind]!,
  reveal: ({ kind }) => [...jointMoves(kind, 'truth'), truthText([-1.8, 1.6], `${KDOF[kind]} free`, 18)],
  hints: ({ kind, showName }) => [
    [ring(kind === 4 ? [0, 0] : kind === 5 ? [0, -0.5] : [0, 0], 0.9), ...(showName ? [] : [note([0, 2.25], KINDS[kind]!, 20)])],
    [note([-1.8, 1.6], 'turns? slides?')],
    [note([-1.8, -1.7], '1, 2 or 3')],
    [...jointMoves(kind, 'hint').slice(0, kind === 2 || kind === 0 || kind === 1 ? 1 : 2)],
  ],
  misconceptions: [
    { test: (v, { kind }) => kind === 2 && v === 2, hint: () => [note([1.8, -1.7], 'turn drives slide')] },
    { test: (v, { kind }) => kind === 3 && v === 1, hint: () => [note([1.8, -1.7], 'turns and slides')] },
    { test: (v, { kind }) => kind === 5 && v === 2, hint: () => [note([1.8, -1.7], 'spin allowed too')] },
    { test: (v, { kind }) => kind === 4 && v === 1, hint: () => [note([1.8, -1.7], 'turns every way')] },
  ],
});

const REV_LINK: V2[] = [[-0.3, -0.25], [2.2, -0.25], [2.2, 0.25], [-0.3, 0.25]];
const PRI_BLOCK: V2[] = [[-0.5, -0.3], [0.5, -0.3], [0.5, 0.3], [0.12, 0.3], [0.12, 1.2], [-0.12, 1.2], [-0.12, 0.3], [-0.5, 0.3]];
const CYL_ROD: V2[] = [[-1.6, -0.25], [2.4, -0.25], [2.4, 0.25], [-1.6, 0.25]];
const SPH_STEM: V2[] = [[-0.15, 0.5], [0.15, 0.5], [0.15, 1.7], [-0.15, 1.7]];
const PLN_BLOCK: V2[] = [[-0.9, 0], [0.9, 0], [0.9, 0.9], [-0.9, 0.9]];
/** One pose of the moving link: turn t (deg, in the page), place (x, y), spin m (deg, about the joint's own axis; shown by a marker stripe). */
type LpC = { t: number; x: number; y: number; m: number; ok: boolean };
/** Allowed-pose kinds: 0 revolute, 1 prismatic, 3 cylindrical, 4 spherical, 5 planar (side view). */
const LP_KINDS = [0, 1, 3, 4, 5];
const lpLocal = (c: LpC, p: V2): V2 => addP(rotP(p, c.t), [c.x, c.y]);
/** The fixed part of each joint. */
function lpFixed(kind: number): El2[] {
  switch (kind) {
    case 0: return [rect(-2.6, -0.5, 0.15, 0.5, 'fixed'), circ([0, 0], 0.22, 'fixed')];
    case 1: return [rect(-0.7, -0.35, 3.5, 0.35, 'fixed', false)];
    case 3: return [rect(-0.55, -0.42, 0.55, 0.42, 'fixed', false, 2.5), ellipse([0.55, 0], 0.12, 0.42, 'fixed')];
    case 4: return [rect(-0.25, -2.0, 0.25, -0.6, 'fixed'), arcE([0, 0], 0.78, 200, 340, 'fixed')];
    default: return [rect(-2.6, -0.5, 2.6, 0, 'fixed')];
  }
}
/** The moving link in pose c. */
function lpMoving(kind: number, c: LpC, role: Role, opacity?: number): El2[] {
  const o = opacity !== undefined ? { opacity } : {};
  switch (kind) {
    case 0: return [body(pose([c.x, c.y], c.t), REV_LINK, role, opacity), pt([c.x, c.y], role, undefined, 5)];
    case 1: return [body(pose([c.x, c.y], c.t), PRI_BLOCK, role, opacity)];
    case 3: { const ys = 0.2 * Math.cos(c.m * D); return [body(pose([c.x, c.y], c.t), CYL_ROD, role, opacity), { ...seg(lpLocal(c, [1.4, ys]), lpLocal(c, [2.3, ys]), role, 4), ...o }]; }
    case 4: return [{ ...circ([c.x, c.y], 0.55, role, false, true), ...o }, body(pose([c.x, c.y], c.t), SPH_STEM, role, opacity)];
    default: { const xs = 0.7 * Math.cos(c.m * D); return [body(pose([c.x, c.y], c.t), PLN_BLOCK, role, opacity), { ...seg(lpLocal(c, [xs, 0.1]), lpLocal(c, [xs, 0.8]), role, 4), ...o }]; }
  }
}
const LP_VIEW: Record<number, [number, number, number, number]> = { 0: [-2.8, -2.8, 2.8, 2.8], 1: [-1, -1.7, 3.8, 1.9], 3: [-2.2, -1.6, 3.4, 1.6], 4: [-2.2, -2.1, 2.2, 2.3], 5: [-2.8, -1.0, 2.8, 2.2] };
const LP_HOME: LpC = { t: 0, x: 0, y: 0, m: 0, ok: true };
const lpHome = (kind: number, t0: number): LpC => (kind === 1 ? { ...LP_HOME, x: 0.8 } : kind === 0 ? { ...LP_HOME, t: t0 } : LP_HOME);
const lpPoses = defineProbe<{ kind: number; t0: number; c: LpC[] }, number[]>({
  id: 'kinematics.lower-pairs/allowed-poses', concept: 'kinematics.lower-pairs', pattern: 'pick-picture', prompt: 'Pick every pose this joint allows.', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(LP_KINDS), t0 = kind === 0 ? r.pick([0, 30]) : 0;
    const nOk = r.int(1, 3);
    const P0 = (t: number, x: number, y: number, m = 0): Omit<LpC, 'ok'> => ({ t, x, y, m });
    let oks: Omit<LpC, 'ok'>[], bads: Omit<LpC, 'ok'>[];
    switch (kind) {
      case 0:
        oks = [45, -45, 90, 135, -90, 180].map((d) => P0(t0 + d, 0, 0));
        bads = [P0(t0, 0.9, 0), P0(t0, 0, 0.9), P0(t0 + 60, 0.7, -0.6), P0(t0 - 90, -0.8, 0.5), P0(t0 + 120, 0.6, 0.7)];
        break;
      case 1:
        oks = [0.3, 1.6, 2.4, 2.9].map((x) => P0(0, x, 0));
        bads = [P0(30, 1.4, 0), P0(-30, 2.2, 0), P0(0, 1.5, 0.7), P0(0, 2.4, -0.6), P0(90, 1.0, 0)];
        break;
      case 3: // slide along the rod and spin about it (stripe moves); never tilt or shift sideways
        oks = [P0(0, -0.8, 0, 180), P0(0, 0.7, 0, 90), P0(0, -0.4, 0, 0), P0(0, 0.9, 0, 135), P0(0, 0.3, 0, 180)];
        bads = [P0(15, 0.3, 0, 0), P0(-15, -0.5, 0, 90), P0(0, 0.4, 0.45, 0), P0(0, -0.6, -0.45, 180)];
        break;
      case 4: // any way about the ball's centre; the centre never moves
        oks = [-70, -40, 35, 60, 90, -100].map((d) => P0(d, 0, 0));
        bads = [P0(0, 0, 0.55), P0(30, 0.5, 0.3), P0(-45, -0.5, 0.35), P0(0, 0.6, 0)];
        break;
      default: // planar: slide on the plate and spin about its normal; never lift or tilt
        oks = [P0(0, -1.2, 0, 180), P0(0, 0.9, 0, 60), P0(0, -0.4, 0, 120), P0(0, 1.4, 0, 0), P0(0, 0.2, 0, 180)];
        bads = [P0(0, 0.3, 0.5, 0), P0(14, -0.6, 0.25, 0), P0(-14, 0.8, 0.25, 120), P0(0, -1.0, 0.6, 60)];
    }
    const c: LpC[] = [...r.shuffle(oks).slice(0, nOk).map((q) => ({ ...q, ok: true })), ...r.shuffle(bads).slice(0, 4 - nOk).map((q) => ({ ...q, ok: false }))];
    return { kind, t0, c: r.shuffle(c) };
  },
  scene: ({ kind, t0 }) => { const v = LP_VIEW[kind]!; return scene2([v[0] - 0.3, v[1] - 0.3, v[2] + 0.3, v[3] + 0.8], ...lpFixed(kind), ...lpMoving(kind, lpHome(kind, t0), 'given'), txt([(v[0] + v[2]) / 2, v[3] + 0.35], KINDS[kind]!, 'accent', 22)); },
  widget: ({ kind, t0, c }) => ({ k: 'pick', options: c.map((q) => card(LP_VIEW[kind]!, ...lpFixed(kind), ...lpMoving(kind, lpHome(kind, t0), 'fixed', 0.3), ...lpMoving(kind, q, 'accent'))) }),
  truth: ({ c }) => c.map((q, i) => (q.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kind, c }) => {
    const v = LP_VIEW[kind]!, at: V2 = [(v[0] + v[2]) / 2, v[1] + 0.1];
    const msg = ['pin stays put', 'slide only', '', 'slide and spin', 'centre stays put', 'stays on plate'][kind]!;
    return [...c.filter((q) => q.ok).flatMap((q) => lpMoving(kind, q, 'truth', 0.5)), truthText(at, msg, 16), ...(kind === 0 ? [circ([0, 0], 2.2, 'truth', true)] : [])];
  },
  hints: ({ kind }) => {
    const v = LP_VIEW[kind]!, mid = (v[0] + v[2]) / 2;
    switch (kind) {
      case 0: return [[ring([0, 0], 0.5)], [note([-1.5, 1.4], 'only turning')], [circ([0, 0], 2.2, 'hint', true)], [mark([0, 0], 'pin stays')]];
      case 1: return [[box([1.4, 0], 4.4, 0.9)], [note([1.4, 1.6], 'only sliding')], [seg([-0.7, 0], [3.5, 0], 'hint', 3, true)], [note([1.4, -1.0], 'never tilts')]];
      case 3: return [[box([0, 0], 1.3, 1.0)], [note([mid, 1.25], 'slides and spins')], [seg([-2.2, 0], [3.4, 0], 'hint', 3, true)], [note([mid, -1.25], 'axis never moves')]];
      case 4: return [[ring([0, 0], 0.7)], [note([1.2, 1.9], 'only turning')], [circ([0, 0], 0.55, 'hint', true)], [mark([0, 0], 'centre stays')]];
      default: return [[box([0, -0.25], 5.4, 0.6)], [note([mid, 1.9], 'slides on plate')], [seg([-2.8, 0], [2.8, 0], 'hint', 3, true)], [note([mid, -0.75], 'never lifts')]];
    }
  },
  misconceptions: [
    { test: (p, { kind, c }) => kind === 0 && p.some((i) => !c[i]!.ok), hint: () => [note([1.5, -2.2], 'pin cannot move')] },
    { test: (p, { kind, c }) => kind === 1 && p.some((i) => !c[i]!.ok && c[i]!.t !== 0), hint: () => [note([1.4, -1.6], 'no turning here')] },
    { test: (p, { kind, c }) => kind === 3 && p.some((i) => !c[i]!.ok), hint: () => [note([0.6, -1.45], 'rod stays on axis')] },
    { test: (p, { kind, c }) => kind === 4 && p.some((i) => !c[i]!.ok), hint: () => [note([0, -1.6], 'centre cannot move')] },
    { test: (p, { kind, c }) => kind === 5 && p.some((i) => !c[i]!.ok), hint: () => [note([0, -0.75], 'stays flat on plate')] },
  ],
});
/** Planar joint seen from above: two allowed moves in a row (g₂ is done in the block's own frame after g₁) give another allowed move. */
type LpG = { t: number; x: number; y: number };
const lpCmp = (a: LpG, b: LpG): LpG => { const p = addP([a.x, a.y], rotP([b.x, b.y], a.t)); return { t: a.t + b.t, x: cl(p[0]), y: cl(p[1]) }; };
const LPC_BLOCK: V2[] = [[-0.45, -0.45], [0.45, -0.45], [0.45, 0.45], [-0.45, 0.45]];
const lpgPose = (g: LpG) => pose([g.x, g.y], g.t);
const lpCompose = defineProbe<{ g1: LpG; g2: LpG }, Pose2>({
  id: 'kinematics.lower-pairs/closed-under-compose', concept: 'kinematics.lower-pairs', pattern: 'place-frame', prompt: 'Move g₁, then g₂: where does it end?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const g1: LpG = { t: r.pick([90, -90, 45, 180, -45]), x: r.int(-2, 2), y: r.int(-1, 1) };
      const g2: LpG = { t: r.pick([0, 90, -90]), x: r.pick([1, 1.5, 2]), y: r.pick([0, 0.5, 1, -1]) };
      const t = lpCmp(g1, g2), w = lpCmp(g2, g1);
      if (Math.abs(t.x) > 3.4 || Math.abs(t.y) > 2.3 || dst([t.x, t.y], [w.x, w.y]) < 0.8 || dst([t.x, t.y], [g1.x, g1.y]) < 0.8 || dst([t.x, t.y], [g2.x, g2.y]) < 0.8) continue;
      if (Math.hypot(g1.x, g1.y) < 1.8 || dst([g1.x, g1.y], [g2.x, g2.y]) < 1.2 || Math.hypot(t.x, t.y) < 1 || dst([t.x, t.y], [3.3, -2.4]) < 0.8) continue;
      return { g1, g2 };
    }
  },
  scene: ({ g1, g2 }) => scene2([-4.4, -3.3, 4.4, 3.4], rect(-4, -2.9, 4, 2.9, 'fixed', true, 1), grid(1),
    body(pose([0, 0], 0), LPC_BLOCK, 'fixed', 0.35), fr(pose([0, 0], 0), 'fixed', 'e', 0.6),
    body(lpgPose(g1), LPC_BLOCK, 'given', 0.25), fr(lpgPose(g1), 'given', 'g₁', 0.9), fr(lpgPose(g2), 'accent', 'g₂ from e', 0.9, true),
    txt([-2.6, 3.05], 'planar joint, top', 'accent', 16)),
  widget: () => ({ k: 'frame', start: pose([3.3, -2.4], 0) }),
  truth: ({ g1, g2 }) => lpgPose(lpCmp(g1, g2)),
  reveal: ({ g1, g2 }) => { const t = lpCmp(g1, g2); return [body(lpgPose(t), LPC_BLOCK, 'truth', 0.35), truthFrame(lpgPose(t), 'g₁g₂'), truthText([2.4, 3.05], 'still on plate', 16)]; },
  hints: ({ g1, g2 }) => {
    const d = rotP([g2.x, g2.y], g1.t), o: V2 = [g1.x, g1.y];
    return [
      [ring(o, 0.55)],
      [note([2.4, -3.05], 'g₂ in g₁’s axes', 15)],
      [seg(o, addP(o, mulP(u(g1.t), 3)), 'hint', 1.5, true), seg(o, addP(o, mulP(u(g1.t + 90), 2)), 'hint', 1.5, true)],
      [nudge(o, addP(o, d), 'g₂’s slide')],
    ];
  },
  misconceptions: [
    { test: (p, { g1, g2 }) => { const w = lpCmp(g2, g1); return Math.hypot(p.x - w.x, p.y - w.y) < 0.3; }, hint: () => [note([2.4, -2.5], 'g₂ acts in g₁’s frame', 15)] },
    { test: (p, { g1, g2 }) => Math.hypot(p.x - g1.x - g2.x, p.y - g1.y - g2.y) < 0.3 && g1.t % 360 !== 0, hint: () => [note([2.4, -2.5], 'slide along g₁’s heading', 15)] },
  ],
});
P.push(lpHelical, lpDof, lpPoses, lpCompose);

// ═════════════ 2. open chain ═════════════
/** A compact random serial arm: n links, angles that keep it readable. */
function compactArm(r: { int(a: number, b: number): number; pick<T>(x: readonly T[]): T }, n: number) {
  const L = Array.from({ length: n }, () => r.pick([1.4, 1.6, 1.8, 2.0]));
  const q = [r.int(3, 7) * 10];
  for (let i = 1; i < n; i++) q.push((i % 2 ? -1 : 1) * r.int(3, 6) * 10 * (r.int(0, 3) === 0 ? -1 : 1));
  return { L, q };
}
const viewOf = (pts: readonly V2[], pad = 1.2, minW = 6, minH = 4.5): [number, number, number, number] => {
  let x0 = Math.min(...pts.map((p) => p[0])) - pad, x1 = Math.max(...pts.map((p) => p[0])) + pad;
  let y0 = Math.min(...pts.map((p) => p[1])) - pad, y1 = Math.max(...pts.map((p) => p[1])) + pad;
  if (x1 - x0 < minW) { const c = (x0 + x1) / 2; x0 = c - minW / 2; x1 = c + minW / 2; }
  if (y1 - y0 < minH) { const c = (y0 + y1) / 2; y0 = c - minH / 2; y1 = c + minH / 2; }
  return [cl(x0), cl(y0), cl(x1), cl(y1)];
};
/** Link-number labels beside each link midpoint ("1" … "n") and "0" under the base. */
const linkNums = (pts: readonly V2[], role: Role = 'given'): El2[] => [
  txt([pts[0]![0] - 0.75, pts[0]![1] - 0.25], '0', role, 18),
  ...pts.slice(1).map((p, i) => { const a = pts[i]!, m = mulP(addP(a, p), 0.5), nrm = unitP(perpP(subP(p, a))); return txt(addP(m, mulP(nrm, 0.45)), String(i + 1), role, 18); }),
];
const linkMid = (pts: readonly V2[], i: number): V2 => { const a = pts[i - 1]!, b = pts[i]!, m = mulP(addP(a, b), 0.5); return addP(m, mulP(unitP(perpP(subP(b, a))), 0.45)); };

const ocJoint = defineProbe<{ L: number[]; q: number[]; k: number }, V2>({
  id: 'kinematics.open-chain/find-joint', concept: 'kinematics.open-chain', pattern: 'place-point', prompt: 'Put the dot on the named joint.', difficulty: 1,
  generate: (r) => { const n = r.int(3, 4), a = compactArm(r, n); return { ...a, k: r.int(2, n) }; },
  scene: ({ L, q, k }) => {
    const { pts } = chain(L, q), v = viewOf(pts, 1.3);
    return scene2(v, arm(pts), ...linkNums(pts), txt([v[0] + 1.3, v[3] - 0.5], `joint ${k}`, 'accent', 24));
  },
  widget: ({ L, q }) => ({ k: 'point', start: chain(L, q).tip, snap: 0.1 }),
  truth: ({ L, q, k }) => chain(L, q).pts[k - 1]!,
  tolerance: 0.35,
  reveal: ({ L, q, k }) => { const p = chain(L, q).pts[k - 1]!; return [truthPoint(p, `joint ${k}`)]; },
  hints: ({ L, q, k }) => {
    const { pts } = chain(L, q);
    return [
      [ring(k - 1 === 0 ? [pts[0]![0] - 0.75, pts[0]![1] - 0.25] : linkMid(pts, k - 1), 0.4), ring(linkMid(pts, k), 0.4)],
      [note([pts[0]![0] + 0.3, pts[0]![1] - 1.0], `links ${k - 1} and ${k}`)],
      [...(k - 1 > 0 ? [hseg(pts[k - 2]!, pts[k - 1]!)] : []), hseg(pts[k - 1]!, pts[k]!)].slice(0, 1),
      [mark(pts[0]!, 'joint 1')],
    ];
  },
  misconceptions: [{ test: (p, { L, q, k }) => dst(p, chain(L, q).pts[k]!) < 0.35, hint: ({ L, q }) => [note(addP(chain(L, q).pts[0]!, [0.3, -1.5]), 'joint i before link i')] }],
});

/** The arm after joint k turns a further 25° (hint 4 and the reveal draw it): the view must hold it too. */
const ocmGhost = (L: number[], q: number[], k: number) => chain(L, q.map((x, i) => (i === k - 1 ? x + 25 : x))).pts;
const ocmView = (L: number[], q: number[], k: number) => viewOf([...chain(L, q).pts, ...ocmGhost(L, q, k)], 1.3);
const ocMoves = defineProbe<{ L: number[]; q: number[]; k: number }, number[]>({
  id: 'kinematics.open-chain/links-that-move', concept: 'kinematics.open-chain', pattern: 'pick-picture', prompt: 'Joint turns: pick every link that moves.', difficulty: 2,
  generate: (r) => { const n = r.int(3, 4), a = compactArm(r, n); return { ...a, k: r.int(1, n) }; },
  scene: ({ L, q, k }) => {
    const { pts } = chain(L, q), v = ocmView(L, q, k);
    return scene2(v, arm(pts), ...linkNums(pts), ...curl(pts[k - 1]!, 0.6, 20, 160, 'accent', `joint ${k}`));
  },
  widget: ({ L, q, k }) => {
    const { pts } = chain(L, q), v = viewOf([...pts, ...ocmGhost(L, q, k)], 0.9);
    return {
      k: 'pick', options: Array.from({ length: L.length + 1 }, (_, i) => card(v, arm(pts, 'fixed', { opacity: 0.45 }),
        i === 0 ? rect(pts[0]![0] - 0.6, pts[0]![1] - 0.55, pts[0]![0] + 0.6, pts[0]![1] - 0.1, 'accent') : seg(pts[i - 1]!, pts[i]!, 'accent', 9),
        txt([v[0] + 1.1, v[3] - 0.45], `link ${i}`, 'accent', 22))),
    };
  },
  truth: ({ L, k }) => Array.from({ length: L.length - k + 1 }, (_, j) => k + j),
  reveal: ({ L, q, k }) => { const { pts } = chain(L, q); return [arm(chain(L, q.map((x, i) => (i === k - 1 ? x + 25 : x))).pts, 'truth', { opacity: 0.6 }), ...pts.slice(k).map((p, j) => seg(pts[k - 1 + j]!, p, 'truth', 6))]; },
  hints: ({ L, q, k }) => {
    const { pts } = chain(L, q), j = pts[k - 1]!, nx = pts[k]!;
    return [
      [ring(j, 0.55)],
      [nudge(j, addP(j, mulP(unitP(subP(nx, j)), 1.2)), 'carried along')],
      [note([ocmView(L, q, k)[2] - 1.8, ocmView(L, q, k)[3] - 0.5], `past joint ${k}`)],
      [arm(ocmGhost(L, q, k), 'hint', { opacity: 0.55 })],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p.some((i) => i < k), hint: ({ L, q, k }) => { const v = ocmView(L, q, k); return [note([v[2] - 1.8, v[1] + 0.4], 'inner links stay')]; } },
    { test: (p, { L, k }) => k < L.length && p.length === 1 && p[0] === k, hint: ({ L, q, k }) => { const v = ocmView(L, q, k); return [note([v[2] - 1.8, v[1] + 0.4], 'outer links ride')]; } },
  ],
});

/** Hand-drawn linkage: thick links, joint dots, ground marks. */
const linkage = (links: readonly (readonly [V2, V2])[], joints: readonly V2[], bases: readonly V2[]): El2[] => [
  ...bases.map((b) => ground(b)), ...links.map(([a, b]) => seg(a, b, 'given', 9)), ...joints.map((j) => pt(j, 'fixed', undefined, 6)),
];
type Mech = 'open' | 'fourbar' | 'fivebar' | 'loop';
function mechEls(m: Mech, j: number[]): El2[] {
  const J = (x: number, y: number, k: number): V2 => [x + (j[k] ?? 0) * 0.25, y + (j[(k + 1) % j.length] ?? 0) * 0.2];
  switch (m) {
    case 'open': { const c = chain([1.3, 1.1, 0.9], [60 + j[0]! * 10, -40 + j[1]! * 10, -30 + j[2]! * 10], [-0.6, 0]); const p = c.pts; return linkage([[p[0]!, p[1]!], [p[1]!, p[2]!], [p[2]!, p[3]!]], [p[0]!, p[1]!, p[2]!], [p[0]!]).concat([pt(p[3]!, 'accent', undefined, 5)]); }
    case 'fourbar': { const b1: V2 = [-1.2, 0], b2: V2 = [1.2, 0], a = J(-1.0, 1.8, 0), b = J(0.9, 2.2, 1); return linkage([[b1, a], [a, b], [b, b2]], [b1, a, b, b2], [b1, b2]); }
    case 'fivebar': { const b1: V2 = [-1.4, 0], b2: V2 = [1.4, 0], a = J(-1.8, 1.5, 0), c = J(0.1, 2.7, 1), b = J(1.7, 1.4, 2); return linkage([[b1, a], [a, c], [c, b], [b, b2]], [b1, a, c, b, b2], [b1, b2]); }
    default: { const b0: V2 = [0, 0], s = J(0.2, 1.3, 0), a = J(-1.0, 2.4, 1), b = J(1.0, 2.6, 2), t: V2 = [1.9, 3.1]; return linkage([[b0, s], [s, a], [a, b], [b, s], [b, t]], [b0, s, a, b], [b0]).concat([pt(t, 'accent', undefined, 5)]); }
  }
}
/** Small reference pictures beside the question: a closed four-bar (left) and, for hints, an open chain (right). */
const OW_FB: V2[] = [[-4.3, -1.2], [-4.0, 0.3], [-2.6, 0.6], [-2.3, -1.2]];
const OW_OC: V2[] = [[2.3, -1.2], [2.7, 0.1], [3.6, 0.6], [4.4, 0.1]];
const ocOpen = defineProbe<{ opts: Mech[]; j: number[]; answer: number }, number>({
  id: 'kinematics.open-chain/which-is-open', concept: 'kinematics.open-chain', pattern: 'pick-picture', prompt: 'Which mechanism is an open chain?', difficulty: 1,
  generate: (r) => { const s = shuffled<Mech>(r, 'open', ['fourbar', 'fivebar', 'loop']); return { opts: s.options, answer: s.answer, j: [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)] }; },
  scene: () => scene2([-5.4, -2.2, 5.4, 2.2], txt([0, 0.6], 'base → … → tool', 'given', 22), txt([0, -0.6], 'one path only?', 'fixed', 18),
    ...linkage([[OW_FB[0]!, OW_FB[1]!], [OW_FB[1]!, OW_FB[2]!], [OW_FB[2]!, OW_FB[3]!]], OW_FB, [OW_FB[0]!, OW_FB[3]!]), txt([-3.3, -1.75], 'closed chain', 'fixed', 14)),
  widget: ({ opts, j }) => ({ k: 'choice', options: opts.map((m) => card([-2.6, -0.8, 2.6, 3.4], ...mechEls(m, j))) }),
  truth: ({ answer }) => answer,
  reveal: () => [{ k: 'arm', pts: OW_OC, role: 'truth' }, ...linkNums(OW_OC, 'truth').map((e) => ({ ...e, size: 14 })), pt(OW_OC[3]!, 'truth', undefined, 7), truthText([3.4, -1.75], 'no closed loop', 16)],
  hints: () => [
    [box([0, 0.6], 4.6, 0.8)],
    [{ k: 'polyline', pts: [...OW_FB], closed: true, role: 'hint', width: 4 }, note([-3.3, 1.55], 'loop closes', 14)],
    [{ k: 'polyline', pts: [...OW_OC], role: 'hint', width: 4 }, circ(OW_OC[3]!, 0.16, 'hint'), note([3.4, 1.55], 'tip end free', 14)],
    [note([0, -1.5], 'count the paths', 15)],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'fourbar' || opts[p] === 'fivebar', hint: () => [note([0, 1.6], 'two bases: loop')] }],
});
/** The same small slip δ at each joint: the tip swings on a circle about that joint, so the miss grows with the joint-to-tip distance (not the link length). */
const OW_D = 15;
/** A spot beside joint i (0-based), away from both links that meet there. */
const owLabelAt = (pts: readonly V2[], i: number): V2 => {
  const p = pts[i]!, b = unitP(subP(pts[i + 1]!, p)), a = i > 0 ? unitP(subP(pts[i - 1]!, p)) : ([-0.7, -0.7] as V2), m = addP(a, b);
  return addP(p, mulP(lenP(m) < 0.2 ? perpP(b) : unitP(m), -0.5));
};
const owDist = (pts: readonly V2[]) => pts.slice(0, -1).map((p) => dst(p, pts[pts.length - 1]!));
const ocWorst = defineProbe<{ L: number[]; q: number[]; ans: number }, number>({
  id: 'kinematics.open-chain/worst-joint', concept: 'kinematics.open-chain', pattern: 'pick-picture', prompt: 'Which joint’s slip moves the tip most?', difficulty: 2,
  generate: (r) => {
    const wantMid = r() < 0.45;
    for (;;) {
      const n = r.int(3, 4), L = Array.from({ length: n }, () => r.pick([1.2, 1.4, 1.6, 1.8, 2.0]));
      const q = [r.int(0, 8) * 10, ...Array.from({ length: n - 1 }, () => r.sign() * r.int(3, 16) * 10)];
      const { pts } = chain(L, q), d = owDist(pts), ans = d.indexOf(Math.max(...d)) + 1;
      const sorted = [...d].sort((a, b) => b - a);
      if (sorted[0]! - sorted[1]! < 0.4 || (ans > 1) !== wantMid) continue;
      // readable: no two non-adjacent joints closer than 0.7, tip clear of the base
      if (pts.some((a, i) => pts.some((b, k) => k > i + 1 && dst(a, b) < 0.7))) continue;
      return { L, q, ans };
    }
  },
  scene: ({ L, q }) => {
    const { pts } = chain(L, q), v = viewOf(pts, 1.3, 6.5, 5);
    return scene2(v, arm(pts), ...pts.slice(0, -1).map((p, i) => txt(owLabelAt(pts, i), String(i + 1), 'accent', 18)), pt(pts[pts.length - 1]!, 'given', 'tip', 6),
      txt([v[0] + 1.6, v[3] - 0.5], `each slips ${OW_D}°`, 'accent', 18));
  },
  widget: ({ L, q }) => {
    const { pts } = chain(L, q), v = viewOf(pts, 0.9, 5, 4);
    return { k: 'choice', options: pts.slice(0, -1).map((p, i) => card(v, arm(pts, 'fixed', { opacity: 0.6 }), circ(p, 0.32, 'accent'), ...curl(p, 0.55, 30, 150, 'accent'), txt([v[0] + 1.1, v[3] - 0.45], `joint ${i + 1}`, 'accent', 22))) };
  },
  truth: ({ ans }) => ans - 1,
  reveal: ({ L, q, ans }) => {
    const { pts } = chain(L, q), tip = pts[pts.length - 1]!, moved = chain(L, q.map((x, i) => (i === ans - 1 ? x + OW_D : x))), J = pts[ans - 1]!, a = angOf(subP(tip, J));
    return [
      ...pts.slice(0, -1).map((p) => seg(p, tip, 'truth', 1.5, true)),
      ...pts.slice(0, -1).map((p) => txt(addP(addP(p, mulP(subP(tip, p), 0.3)), mulP(unitP(perpP(subP(tip, p))), 0.3)), n(dst(p, tip), 1), 'truth', 14)),
      arm(moved.pts, 'truth', { opacity: 0.6 }), arcE(J, dst(J, tip), a, a + OW_D, 'truth'),
    ];
  },
  hints: ({ L, q }) => {
    const { pts } = chain(L, q), tip = pts[pts.length - 1]!, v = viewOf(pts, 1.3, 6.5, 5), a = angOf(subP(tip, pts[0]!));
    return [
      [ring(tip, 0.4)],
      [arcE(pts[0]!, dst(pts[0]!, tip), a - 25, a + 25, 'hint', 'tip swings'), ...curl(pts[0]!, 0.7, 20, 20 + OW_D * 3, 'hint')],
      [note([v[0] + 2.2, v[1] + 0.5], 'longer radius wins')],
      pts.slice(0, -1).map((p) => seg(p, tip, 'hint', 2.5, true)),
    ];
  },
  misconceptions: [
    { test: (c, { L, q, ans }) => { const d = owDist(chain(L, q).pts); return c !== ans - 1 && L[c] === Math.max(...L) && d[c]! < d[ans - 1]! - 0.3; }, hint: ({ L, q }) => { const v = viewOf(chain(L, q).pts, 1.3, 6.5, 5); return [note([v[0] + 2.2, v[1] + 1.0], 'joint to tip counts')]; } },
    { test: (c, { L, ans }) => c === L.length - 1 && c !== ans - 1, hint: ({ L, q }) => { const v = viewOf(chain(L, q).pts, 1.3, 6.5, 5); return [note([v[0] + 2.2, v[1] + 1.0], 'short lever, small miss')]; } },
  ],
});
P.push(ocJoint, ocMoves, ocOpen, ocWorst);

// ═════════════ 3. spherical wrist ═════════════
type WCard = 'ok' | 'tip' | 'shoulder' | 'shift';
const swCenter = defineProbe<{ a: number; psi: number; beta: number; opts: WCard[]; answer: number }, number>({
  id: 'kinematics.spherical-wrist/center-stays', concept: 'kinematics.spherical-wrist', pattern: 'pick-picture', prompt: 'The wrist turns. Which picture follows?', difficulty: 2,
  generate: (r) => {
    const s = shuffled<WCard>(r, 'ok', ['tip', 'shoulder', 'shift']);
    return { a: r.pick([-20, -10, 10, 20]), psi: r.pick([-30, 0, 30]), beta: r.sign() * r.pick([50, 70, 90]), opts: s.options, answer: s.answer };
  },
  scene: ({ a, psi, beta }) => {
    const W: V2 = [0, 0], S = mulP(u(a + 180), 3.2), T = mulP(u(a + psi), 1.4);
    return scene2([-4, -2.6, 2.8, 2.6], seg(S, W, 'given', 12), pt(S, 'fixed', undefined, 7), seg(W, T, 'given', 7), fr(pose(T, a + psi), 'given', 'T', 0.6),
      seg(addP(W, mulP(u(a), -0.9)), addP(W, mulP(u(a), 0.9)), 'fixed', 1.5, true), seg(addP(W, mulP(u(a + 90), -0.9)), addP(W, mulP(u(a + 90), 0.9)), 'fixed', 1.5, true), axisSym([0.02, -0.03], true, 'fixed', 18),
      pt(W, 'accent', 'W', 6), ...curl(W, 0.6, a + psi + 10, a + psi + 10 + beta, 'accent'), txt([-1.8, 2.1], `wrist turns ${sdg(beta)}`, 'accent', 20));
  },
  widget: ({ a, psi, beta, opts }) => {
    const W: V2 = [0, 0], S = mulP(u(a + 180), 3.2), T = mulP(u(a + psi), 1.4);
    const draw = (m: WCard) => {
      let s = S, w = W, t = T, h = a + psi;
      if (m === 'ok') { t = rotP(T, beta, W); h += beta; }
      if (m === 'tip') { w = rotP(W, beta, T); h += beta; }
      if (m === 'shoulder') { const b = beta * 0.5; w = rotP(W, b, S); t = rotP(T, b, S); h += b; }
      if (m === 'shift') { const d = mulP(u(a + 90), 0.8); s = S; w = addP(W, d); t = addP(T, d); }
      return card([-3.9, -2.4, 2.4, 2.4], { ...seg(S, W, 'fixed', 10), opacity: 0.3 }, { ...seg(W, T, 'fixed', 5), opacity: 0.3 },
        seg(s, w, 'given', 10), seg(w, t, 'given', 6), fr(pose(t, h), 'given', undefined, 0.55), pt(w, 'accent', undefined, 6));
    };
    return { k: 'choice', options: opts.map(draw) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ a, psi, beta }) => { const T = mulP(u(a + psi), 1.4); return [truthPoint([0, 0], 'stays put'), seg([0, 0], rotP(T, beta), 'truth', 6), truthFrame(pose(rotP(T, beta), a + psi + beta))]; },
  hints: ({ a, psi, beta }) => [
    [ring([0, 0], 0.4)],
    [note([1.4, -1.7], 'axes meet at W')],
    [circ([0, 0], 1.4, 'hint', true)],
    [seg([0, 0], rotP(mulP(u(a + psi), 1.4), beta / 2), 'hint', 4)],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'tip' || opts[p] === 'shift', hint: () => [note([-1.8, -2.2], 'W never moves')] }],
});

const swZyz = defineProbe<{ a: number; b: number; c: number }, Mat>({
  id: 'kinematics.spherical-wrist/three-turns', concept: 'kinematics.spherical-wrist', pattern: 'place-frame', prompt: 'Where does the tool frame point?', difficulty: 4,
  generate: (r) => ({ a: r.pick([0, 90, -90, 180]), b: r.pick([90, -90]), c: r.pick([0, 90, -90]) }),
  scene: ({ a, b, c }) => {
    const C: V3 = [0, 0, 1], v = cam(5.6, [0, 0, 0.9]);
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'arm3', joints: [[-2, 0, 1], C], role: 'given', width: 0.1 },
      f3(homog(identity(3), C), 'fixed', 'home', 1.0),
      { k: 'axis3', point: C, dir: [0, 0, 1], length: 3, role: 'accent' },
      hudT(v, -0.8, 0.85, `θ₄ = ${dg(a)} about z`, 'accent'), hudT(v, -0.8, 0.7, `θ₅ = ${dg(b)} about y`, 'accent'), hudT(v, -0.8, 0.55, `θ₆ = ${dg(c)} about z`, 'accent'),
      hudT(v, 0.6, 0.85, 'R = Rz Ry Rz'),
    ], v);
  },
  widget: () => ({ k: 'frame3', start: homog(identity(3), [0, 0, 1]) }),
  truth: ({ a, b, c }) => homog(eulerZYZ(a * D, b * D, c * D), [0, 0, 1]),
  reveal: ({ a, b, c }) => [f3(homog(eulerZYZ(a * D, b * D, c * D), [0, 0, 1]), 'truth', 'tool', 1.0)],
  hints: ({ a, b }) => {
    const C: V3 = [0, 0, 1], z = cl3(mulV(mul(rotZ(a * D), rotY(b * D)), [0, 0, 1]));
    return [
      [ring3(C, 0.3)],
      [nudge3(C, ad3(C, z), 'tool z')],
      [{ k: 'path3', role: 'hint', pts: Array.from({ length: 9 }, (_, i) => ad3(C, mulV(mul(rotZ(a * D), rotY((b * D * i) / 8)), [0, 0, 1]))) }],
      [f3(homog(mul(rotZ(a * D), rotY(b * D)), C), 'hint', 'before θ₆', 0.7)],
    ];
  },
  misconceptions: [{
    test: (p, { a, b, c }) => a !== c && rotationAngle(mul(transpose(rotOf(p)), eulerZYZ(c * D, b * D, a * D))) < 12 * D,
    hint: () => [note3([0, 0, 2.4], 'θ₆ spins last')],
  }],
});

const wristCard = (beta: number, gamma: number, role: Role = 'given'): El2[] => {
  const a4 = 90 + gamma, a6 = 90 + gamma - beta;
  return [
    seg(mulP(u(a4), -2.0), mulP(u(a4), 2.0), 'fixed', 1.5, true), seg(mulP(u(a4), -2.0), mulP(u(a4), -0.35), role, 11),
    seg(mulP(u(a6), -1.0), mulP(u(a6), 2.0), 'accent', 1.5, true), seg([0, 0], mulP(u(a6), 1.5), role, 7),
    circ([0, 0], 0.3, role, false, true), axisSym([0.01, -0.03], true, role, 16),
  ];
};
const swSingular = defineProbe<{ gamma: number; betas: number[]; answer: number }, number>({
  id: 'kinematics.spherical-wrist/axes-line-up', concept: 'kinematics.spherical-wrist', pattern: 'pick-picture', prompt: 'In which pose do two axes line up?', difficulty: 3,
  generate: (r) => {
    const s = shuffled<number>(r, 0, r.shuffle([25, -25, 50, -50, 90, -90, 120, -120]).slice(0, 3));
    return { gamma: r.pick([-30, 0, 20, 45]), betas: s.options, answer: s.answer };
  },
  scene: () => scene2([-3.2, -2.4, 3.2, 2.4], ...wristCard(65, 0),
    txt([0.45, 2.1], 'axis 4', 'fixed', 15), txt(addP(mulP(u(25), 2.0), [0.35, 0.1]), 'axis 6', 'accent', 15), txt([0.8, -0.45], 'axis 5', 'given', 15)),
  widget: ({ gamma, betas }) => ({ k: 'choice', options: betas.map((b) => card([-2.3, -2.3, 2.3, 2.3], ...wristCard(b, gamma))) }),
  truth: ({ answer }) => answer,
  reveal: () => [...wristCard(0, 0, 'truth'), truthText([-1.8, -1.9], 'axis 4 = axis 6', 16)],
  hints: () => [
    [ring([0.45, 2.1], 0.5), ring(addP(mulP(u(25), 2.0), [0.35, 0.1]), 0.5)],
    [note([-1.9, 1.3], 'same line?')],
    [seg([0, -2.3], [0, 2.3], 'hint', 3)],
    [seg([0, 0], [0, 1.5], 'hint', 6), note([-1.6, 0.8], 'lined up')],
  ],
  misconceptions: [{ test: (p, { betas }) => Math.abs(betas[p]!) === 90, hint: () => [note([-1.9, -1.4], 'square is fine')] }],
});
P.push(swCenter, swZyz, swSingular);

// ═════════════ 4. joint space ═════════════
/** A joint-angle square: angles lo…hi on both axes mapped to a side-s square at (x0, y0); grid every 30°. */
function angSquare(x0: number, y0: number, s: number, lo: number, hi: number, ticks: readonly number[]): El2[] {
  const k = s / (hi - lo), els: El2[] = [];
  for (let a = lo + 30; a < hi; a += 30) {
    els.push({ ...seg([x0 + (a - lo) * k, y0], [x0 + (a - lo) * k, y0 + s], 'fixed', 1), opacity: 0.45 });
    els.push({ ...seg([x0, y0 + (a - lo) * k], [x0 + s, y0 + (a - lo) * k], 'fixed', 1), opacity: 0.45 });
  }
  els.push(rect(x0, y0, x0 + s, y0 + s, 'given', false, 2));
  for (const t of ticks) {
    els.push(txt([x0 + (t - lo) * k, y0 - 0.3], `${t}°`, 'fixed', 12));
    els.push(txt([x0 - 0.5, y0 + (t - lo) * k], `${t}°`, 'fixed', 12));
  }
  els.push(txt([x0 + s / 2, y0 - 0.75], 'θ₁', 'given', 18), txt([x0 - 1.25, y0 + s / 2], 'θ₂', 'given', 18));
  return els;
}
const JS_B: V2 = [-2.2, 0], JS_L = [1.6, 1.1];
const sq360 = (t1: number, t2: number): V2 => [2 + t1 / 60, -3 + t2 / 60];
/** The arm with its angle arcs drawn from the zero lines (base: +x; elbow: along link 1). */
function armWithArcs(L: readonly number[], q: readonly number[], base: V2, role: Role = 'given'): El2[] {
  const c = chain(L, q, base), [b, e] = [c.pts[0]!, c.pts[1]!];
  const a1 = q[0]!, a2 = q[1]!;
  return [
    seg(b, addP(b, [1.3, 0]), 'fixed', 1.5, true), seg(e, addP(e, mulP(u(a1), 0.9)), 'fixed', 1.5, true),
    arcE(b, 0.5, Math.min(0, a1), Math.max(0, a1), 'accent'), arcE(e, 0.38, Math.min(a1, a1 + a2), Math.max(a1, a1 + a2), 'accent'),
    txt(addP(b, mulP(u(a1 / 2), 0.85)), 'θ₁', 'accent', 14), txt(addP(e, mulP(u(a1 + a2 / 2), 0.7)), 'θ₂', 'accent', 14),
    arm(c.pts, role),
  ];
}
const jsSquare = defineProbe<{ t1: number; t2: number }, V2>({
  id: 'kinematics.joint-space/angle-square', concept: 'kinematics.joint-space', pattern: 'place-point', prompt: 'Place the arm’s dot in joint space.', difficulty: 2,
  generate: (r) => { let t1 = 0, t2 = 0; do { t1 = r.int(0, 11) * 30; t2 = r.int(1, 11) * 30; } while (t1 === 180 && t2 === 180); return { t1, t2 }; },
  scene: ({ t1, t2 }) => scene2([-5, -3.9, 8.6, 3.6], ...armWithArcs(JS_L, [t1, t2], JS_B), ...angSquare(2, -3, 6, 0, 360, [0, 90, 180, 270, 360])),
  widget: () => ({ k: 'point', start: [5, 0], snap: 0.1 }),
  truth: ({ t1, t2 }) => sq360(t1, t2),
  // θ₁ = 0° and θ₁ = 360° are the same configuration: both edges of the square are right.
  judge: (p, { t1, t2 }) => { const e = Math.min(dst(p, sq360(t1, t2)), t1 === 0 ? dst(p, sq360(360, t2)) : Infinity); return { ok: e <= 0.3, err: e }; },
  reveal: ({ t1, t2 }) => t1 === 0
    ? [truthPoint(sq360(0, t2), '(0°, ' + t2 + '°)'), truthPoint(sq360(360, t2)), seg(sq360(0, t2), sq360(360, t2), 'truth', 2, true), truthText([5, 3.3], '0° = 360°', 16)]
    : [truthPoint(sq360(t1, t2), `(${t1}°, ${t2}°)`)],
  hints: ({ t1, t2 }) => [
    [ring(JS_B, 0.7), ring(chain(JS_L, [t1, t2], JS_B).pts[1]!, 0.55)],
    [nudge([2.3, -3.6], [4.2, -3.6], 'θ₁ →'), nudge([8.3, -2.4], [8.3, -0.6], 'θ₂')],
    [{ k: 'interval', a: Math.max(2, sq360(t1 - 30, 0)[0]), b: Math.min(8, sq360(t1 + 30, 0)[0]), y: -3, role: 'hint' }],
    [seg(sq360(t1, 0), sq360(t1, 360), 'hint', 3), note([sq360(t1, 0)[0], 3.3], `θ₁ = ${t1}°`, 14)],
  ],
  misconceptions: [
    { test: (p, { t1, t2 }) => t1 !== t2 && dst(p, sq360(t2, t1)) < 0.3, hint: () => [note([5, 3.3], 'θ₁ goes across')] },
    { test: (p, { t1, t2 }) => t1 !== 0 && dst(p, sq360(t1, (t1 + t2) % 360)) < 0.3, hint: () => [note([5, 3.3], 'θ₂ from link 1')] },
  ],
});

const jsWrap = defineProbe<{ a0: number; S: number }, number[]>({
  id: 'kinematics.joint-space/wrap-around', concept: 'kinematics.joint-space', pattern: 'sketch-curve', prompt: 'Sketch θ₁’s reading as it keeps turning.', difficulty: 3,
  generate: (r) => ({ a0: r.pick([90, 180, 225, 270, 300]), S: r.pick([450, 540, 630]) }),
  scene: ({ a0, S }) => {
    const C: V2 = [-135, 180];
    return scene2([-235, -55, 500, 415],
      ...[0, 90, 180, 270, 360].flatMap((y): El2[] => [{ ...seg([0, y], [480, y], 'fixed', 1), opacity: 0.4 }, txt([-22, y], `${y}°`, 'fixed', 12)]),
      seg([0, 0], [480, 0], 'given', 2), seg([0, 0], [0, 380], 'given', 2), txt([440, -28], 'time →', 'fixed', 14), txt([30, 398], 'θ₁', 'given', 18),
      circ(C, 70, 'fixed'), seg(C, addP(C, mulP(u(a0), 62)), 'given', 7), pt(C, 'given', undefined, 6), seg(C, addP(C, [80, 0]), 'fixed', 1.5, true),
      ...curl(C, 86, a0, a0 + 70, 'accent'), txt([C[0], 60], `turns ${S}° total`, 'accent', 18),
      pt([0, a0], 'given', `${a0}°`, 7));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 480, samples: 33, yMin: 0, yMax: 360 }),
  truth: ({ a0, S }) => Array.from({ length: 33 }, (_, i) => (a0 + (S * i) / 32) % 360),
  // Readings are angles: 360° and 0° are the same reading, so each sample's miss is measured around the circle.
  judge: (p, { a0, S }) => {
    const t = Array.from({ length: 33 }, (_, i) => (a0 + (S * i) / 32) % 360);
    const e = Math.sqrt(t.reduce((s, y, k) => { const d = Math.abs((p[k] ?? 0) - y) % 360, m = Math.min(d, 360 - d); return s + m * m; }, 0) / t.length);
    return { ok: e <= 0.12 * 360, err: e };
  },
  reveal: ({ a0, S }) => {
    const out: El2[] = []; let cur: V2[] = [];
    for (let i = 0; i <= 96; i++) {
      const raw = a0 + (S * i) / 96, y = raw % 360, x = (480 * i) / 96;
      if (cur.length && y < cur[cur.length - 1]![1] - 100) { out.push({ k: 'polyline', pts: [...cur, [x, 360]], role: 'truth', width: 3 }); cur = [[x, 0]]; }
      cur.push([x, y]);
    }
    out.push({ k: 'polyline', pts: cur, role: 'truth', width: 3 });
    return [...out, truthText([300, 395], '360° = 0°', 16)];
  },
  hints: ({ a0, S }) => {
    const tw = ((360 - a0) / S) * 480;
    return [
      [circ([0, a0], 18, 'hint')],
      [nudge([20, a0 - 40], [80, a0 - 40 + (S / 480) * 60], 'rising')],
      [seg([0, 360], [480, 360], 'hint', 3), note([240, 385], 'after 360° comes 0°')],
      [seg([0, a0], [tw, 360], 'hint', 4)],
    ];
  },
  misconceptions: [{ test: (p, { a0, S }) => p.slice(22).every((y) => y > 300) && (a0 + S) % 360 < 250, hint: () => [note([240, 330], 'it wraps to 0°')] }],
});

const sup = (k: number) => String(k).split('').map((c) => '⁰¹²³⁴⁵⁶⁷⁸⁹'[Number(c)]).join('');
const fmtQ = (p: number, r: number) => [p ? (p === 1 ? 'S¹' : `T${sup(p)}`) : '', r ? `ℝ${r > 1 ? sup(r) : ''}` : ''].filter(Boolean).join(' × ');
function factorCard(p: number, r: number): Scene2 {
  const m = p + r, els: El2[] = [];
  for (let i = 0; i < m; i++) {
    const x = (i - (m - 1) / 2) * 1.3;
    if (i < p) els.push(circ([x, 0.35], 0.38, 'accent'));
    else els.push(seg([x - 0.48, 0.35], [x + 0.48, 0.35], 'accent', 4), seg([x - 0.48, 0.2], [x - 0.48, 0.5], 'accent', 2), seg([x + 0.48, 0.2], [x + 0.48, 0.5], 'accent', 2));
    if (i < m - 1) els.push(txt([x + 0.65, 0.35], '×', 'given', 18));
  }
  return card([-2.9, -1.4, 2.9, 1.4], ...els, txt([0, -0.85], fmtQ(p, r), 'given', 20));
}
const SLEEVE: V2[] = [[-0.1, -0.32], [0.95, -0.32], [0.95, 0.32], [-0.1, 0.32]];
type JsF = { types: ('h' | 's')[]; dirs: number[] };
const jsfPts = ({ dirs }: JsF) => { const pts: V2[] = [[-2.6, -1.2]]; dirs.forEach((d, i) => pts.push(addP(pts[i]!, mulP(u(d), 1.7)))); return pts; };
const jsfView = (i: JsF) => viewOf(jsfPts(i), 1.3, 7, 5.2);
/** Beside joint k: away from both links that meet there. */
const jsfSide = (i: JsF, k: number, d = 0.75): V2 => { const pts = jsfPts(i), P0 = pts[k]!; return addP(P0, mulP(unitP(perpP(u(i.dirs[k]!))), d)); };
/** The factor glyph of one joint: a small circle for a hinge, a short bar for a slide. */
const jsfGlyph = (t: 'h' | 's', c: V2, role: Role): El2[] => t === 'h'
  ? [circ(c, 0.22, role)]
  : [seg([c[0] - 0.3, c[1]], [c[0] + 0.3, c[1]], role, 3.5), seg([c[0] - 0.3, c[1] - 0.12], [c[0] - 0.3, c[1] + 0.12], role, 2), seg([c[0] + 0.3, c[1] - 0.12], [c[0] + 0.3, c[1] + 0.12], role, 2)];
/** The joints' glyphs in a row joined by ×, at the top-left of the view. */
const jsfRow = (i: JsF, role: Role, only?: 'h' | 's'): El2[] => {
  const v = jsfView(i), y = v[3] - 0.5, out: El2[] = [];
  i.types.forEach((t, k) => {
    const x = v[0] + 0.6 + k * 1.05;
    if (!only || only === t) out.push(...jsfGlyph(t, [x, y], role));
    if (!only && k < i.types.length - 1) out.push(txt([x + 0.52, y], '×', role, 16));
  });
  return out;
};
const jsFactors = defineProbe<{ types: ('h' | 's')[]; dirs: number[]; opts: [number, number][]; answer: number }, number>({
  id: 'kinematics.joint-space/shape-of-q', concept: 'kinematics.joint-space', pattern: 'pick-picture', prompt: 'Which shape is this arm’s joint space?', difficulty: 2,
  generate: (r) => {
    const m = r.int(2, 4), s = r.int(0, Math.min(2, m - 1)), p = m - s;
    const types = r.shuffle([...Array(p).fill('h'), ...Array(s).fill('s')]) as ('h' | 's')[];
    const dirs = types.map((_, i) => [55, 5, -35, 15][i]! + r.int(-1, 1) * 10);
    const cands: [number, number][] = [[s, p], [m, 0], [0, m], [p, s + 1], [p + 1, s], [p - 1, s + 1]];
    const seen = new Set([`${p},${s}`]), wrong: [number, number][] = [];
    for (const c of r.shuffle(cands)) { const key = `${c[0]},${c[1]}`; if (c[0] < 0 || c[1] < 0 || c[0] + c[1] === 0 || seen.has(key)) continue; seen.add(key); wrong.push(c); }
    const sh = shuffled<[number, number]>(r, [p, s], wrong.slice(0, 3));
    return { types, dirs, opts: sh.options, answer: sh.answer };
  },
  scene: (i) => {
    const { types, dirs } = i, pts = jsfPts(i);
    const els: El2[] = [ground(pts[0]!)];
    pts.slice(1).forEach((p, k) => els.push(seg(pts[k]!, p, 'given', 10)));
    types.forEach((t, k) => {
      const P0 = pts[k]!, lab = addP(P0, mulP(unitP(perpP(u(dirs[k]!))), -0.6));
      if (t === 'h') els.push(circ(P0, 0.2, 'given', false, true), txt(lab, 'hinge', 'accent', 13));
      else els.push(body(pose(P0, dirs[k]!), SLEEVE, 'fixed'), txt(lab, 'slide', 'accent', 13));
    });
    els.push(pt(pts[pts.length - 1]!, 'accent', undefined, 6));
    return scene2(jsfView(i), ...els);
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(([p, s]) => factorCard(p, s)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => {
    const p = i.types.filter((t) => t === 'h').length, v = jsfView(i);
    return [...i.types.flatMap((t, k) => jsfGlyph(t, jsfSide(i, k), 'truth')), ...jsfRow(i, 'truth'),
      truthText([v[0] + 0.6 + i.types.length * 1.05 + 0.9, v[3] - 0.5], `= ${fmtQ(p, i.types.length - p)}`, 20)];
  },
  hints: (i) => {
    const pts = jsfPts(i), v = jsfView(i);
    return [
      pts.slice(0, -1).map((q) => ring(q, 0.45)),
      i.types.flatMap((t, k) => (t === 'h' ? [...jsfGlyph('h', jsfSide(i, k), 'hint')] : [])).concat(note([(v[0] + v[2]) / 2, v[1] + 0.9], 'hinge → circle', 14)),
      i.types.flatMap((t, k) => (t === 's' ? [...jsfGlyph('s', jsfSide(i, k), 'hint')] : [])).concat(note([(v[0] + v[2]) / 2, v[1] + 0.5], 'slide → line', 14)),
      [note([(v[0] + v[2]) / 2 - 1.2, v[3] - 0.5], `${i.types.filter((t) => t === 'h').length} circles`, 16), note([(v[0] + v[2]) / 2 + 1.2, v[3] - 0.5], `${i.types.filter((t) => t === 's').length} lines`, 16)],
    ];
  },
  misconceptions: [{ test: (c, { opts, types }) => { const p = types.filter((t) => t === 'h').length; return opts[c]![0] === types.length - p && opts[c]![1] === p; },
    hint: (i) => { const v = jsfView(i); return [note([(v[0] + v[2]) / 2, v[1] + 1.3], 'hinges wrap around')]; } }],
});
P.push(jsSquare, jsWrap, jsFactors);

// ═════════════ 5. joint limits ═════════════
const JL_B: V2 = [-2.6, 0], JL_L = [1.4, 0.9];
const sqL = (t1: number, t2: number): V2 => [1 + (t1 + 180) / 60, -3 + (t2 + 180) / 60];
const jlClamp = defineProbe<{ lo: number[]; hi: number[]; q: number[]; j: number; dq: number }, V2>({
  id: 'kinematics.joint-limits/stops-at-limit', concept: 'kinematics.joint-limits', pattern: 'place-point', prompt: 'Where does the dot stop?', difficulty: 2,
  generate: (r) => {
    const lo = [r.pick([-150, -120, -90]), r.pick([-150, -120, -90])], hi = [r.pick([60, 90, 120, 150]), r.pick([60, 90, 120, 150])];
    const q = [0, 1].map((k) => r.int((lo[k]! + 30) / 30, (hi[k]! - 30) / 30) * 30);
    const wantClamp = r() < 0.75;
    let j = 1, dq = 60;
    for (let tries = 0; tries < 200; tries++) {
      j = r.int(1, 2); dq = r.sign() * r.pick([60, 90, 120, 150]);
      const f = q[j - 1]! + dq;
      if (f < -180 || f > 180) continue;
      if ((f < lo[j - 1]! || f > hi[j - 1]!) === wantClamp) break;
    }
    return { lo, hi, q, j, dq };
  },
  scene: ({ lo, hi, q, j, dq }) => scene2([-5, -3.9, 7.6, 3.9],
    ...angSquare(1, -3, 6, -180, 180, [-180, -90, 0, 90, 180]),
    poly([sqL(lo[0]!, lo[1]!), sqL(hi[0]!, lo[1]!), sqL(hi[0]!, hi[1]!), sqL(lo[0]!, hi[1]!)], 'accent'),
    pt(sqL(q[0]!, q[1]!), 'given', 'now', 7),
    ...armWithArcs(JL_L, q, JL_B),
    txt([4, 3.5], `joint ${j} turns ${sdg(dq)}`, 'accent', 18), txt([-2.6, -2.6], 'box = limits', 'accent', 14)),
  widget: ({ q }) => ({ k: 'point', start: addP(sqL(q[0]!, q[1]!), [0.5, -0.5]), snap: 0.1 }),
  truth: ({ lo, hi, q, j, dq }) => { const t = [...q]; t[j - 1] = Math.min(hi[j - 1]!, Math.max(lo[j - 1]!, q[j - 1]! + dq)); return sqL(t[0]!, t[1]!); },
  tolerance: 0.3,
  reveal: ({ lo, hi, q, j, dq }) => { const t = [...q]; t[j - 1] = Math.min(hi[j - 1]!, Math.max(lo[j - 1]!, q[j - 1]! + dq)); return [seg(sqL(q[0]!, q[1]!), sqL(t[0]!, t[1]!), 'truth', 3), truthPoint(sqL(t[0]!, t[1]!), `θ${j === 1 ? '₁' : '₂'} = ${t[j - 1]}°`)]; },
  hints: ({ lo, hi, q, j, dq }) => {
    const c = sqL(q[0]!, q[1]!), s = Math.sign(dq), dir: V2 = j === 1 ? [s, 0] : [0, s];
    const f = [...q]; f[j - 1] = q[j - 1]! + dq;
    const wall = j === 1
      ? seg(sqL(s > 0 ? hi[0]! : lo[0]!, lo[1]!), sqL(s > 0 ? hi[0]! : lo[0]!, hi[1]!), 'hint', 5)
      : seg(sqL(lo[0]!, s > 0 ? hi[1]! : lo[1]!), sqL(hi[0]!, s > 0 ? hi[1]! : lo[1]!), 'hint', 5);
    const inside = f[j - 1]! >= lo[j - 1]! && f[j - 1]! <= hi[j - 1]!;
    return [
      [ring(c, 0.4)],
      [nudge(addP(c, mulP(dir, 0.3)), addP(c, mulP(dir, 1.2)), `θ${j === 1 ? '₁' : '₂'} ${s > 0 ? 'grows' : 'shrinks'}`)],
      [wall],
      inside
        ? [seg(c, sqL(f[0]!, f[1]!), 'hint', 3, true), mark(sqL(f[0]!, f[1]!), 'inside the box')]
        : [seg(c, sqL(f[0]!, f[1]!), 'hint', 2, true), mark(sqL(f[0]!, f[1]!), 'without stops')],
    ];
  },
  misconceptions: [{
    test: (p, { lo, hi, q, j, dq }) => { const f = q[j - 1]! + dq; if (f >= lo[j - 1]! && f <= hi[j - 1]!) return false; const t = [...q]; t[j - 1] = f; return dst(p, sqL(t[0]!, t[1]!)) < 0.3; },
    hint: () => [note([4, -3.6], 'stop holds it')],
  }],
});

const JA_L = [2, 1.4];
/** The allowed half-plane of tip motions at the elbow stop: any turn of joint 1, elbow only back. */
function jaHalf(t1: number, hi: number) {
  const { pts, tip } = chain(JA_L, [t1, hi]), J1 = unitP(perpP(tip)), J2 = unitP(perpP(subP(tip, pts[1]!))), sJ = Math.sign(cross2(J1, J2));
  const nA = mulP(perpP(J1), sJ > 0 ? -1 : 1);
  return { a: addP(tip, mulP(J1, -1.6)), b: addP(tip, mulP(J1, 1.6)), nA };
}
const jaView = (t1: number, hi: number) => { const { pts } = chain(JA_L, [t1, hi]), { a, b, nA } = jaHalf(t1, hi); return viewOf([...pts, a, b, addP(a, mulP(nA, 1.6)), addP(b, mulP(nA, 1.6))], 1.0, 7, 5.5); };
const jlArrows = defineProbe<{ t1: number; hi: number; c: { v: V2; ok: boolean; tag: string }[] }, number[]>({
  id: 'kinematics.joint-limits/possible-velocities', concept: 'kinematics.joint-limits', pattern: 'pick-picture', prompt: 'Elbow at its stop: pick possible tip motions.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const t1 = r.pick([-30, 0, 30, 60, 90]), hi = r.pick([60, 90, 120]);
      const { pts, tip } = chain(JA_L, [t1, hi]), J1 = unitP(perpP(tip)), J2 = unitP(perpP(subP(tip, pts[1]!))), sJ = Math.sign(cross2(J1, J2));
      const all = [{ v: J1, tag: '+1' }, { v: mulP(J1, -1), tag: '-1' }, { v: J2, tag: '+2' }, { v: mulP(J2, -1), tag: '-2' }, { v: unitP(tip), tag: 'out' }, { v: mulP(unitP(tip), -1), tag: 'in' }]
        .filter((c) => c.tag === '+1' || c.tag === '-1' || Math.abs(cross2(J1, c.v)) > 0.3)
        .map((c) => ({ v: clP(c.v), tag: c.tag, ok: c.tag === '+1' || c.tag === '-1' || cross2(J1, c.v) * sJ < 0 }));
      const pickd = r.shuffle(all).slice(0, 4);
      const distinctDirs = pickd.every((a, i) => pickd.every((b, k) => k <= i || Math.abs(angOf(a.v) - angOf(b.v)) % 360 > 25 && Math.abs(angOf(a.v) - angOf(b.v)) % 360 < 335));
      if (pickd.length === 4 && pickd.some((c) => c.ok) && pickd.some((c) => !c.ok) && distinctDirs) return { t1, hi, c: pickd };
    }
  },
  scene: ({ t1, hi }) => {
    const { pts } = chain(JA_L, [t1, hi]), e = pts[1]!;
    const v = jaView(t1, hi);
    return scene2(v, seg(pts[0]!, addP(pts[0]!, [1.2, 0]), 'fixed', 1.5, true), arm(pts),
      pt(addP(e, mulP(u(t1 + hi + 20), 0.5)), 'accent', 'stop', 6),
      txt([v[0] + 1.6, v[1] + 0.5], `θ₂ = ${hi}° (max)`, 'accent', 18));
  },
  widget: ({ t1, hi, c }) => {
    const { pts, tip } = chain(JA_L, [t1, hi]), v = viewOf([...pts, ...c.map((q) => addP(tip, mulP(q.v, 1.3)))], 0.7, 5, 4);
    return { k: 'pick', options: c.map((q) => card(v, arm(pts, 'fixed', { opacity: 0.6 }), pt(addP(pts[1]!, mulP(u(t1 + hi + 20), 0.5)), 'accent', undefined, 5), arr(tip, addP(tip, mulP(q.v, 1.2)), 'accent', undefined, 3.5))) };
  },
  truth: ({ c }) => c.map((q, i) => (q.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ t1, hi, c }) => { const { tip } = chain(JA_L, [t1, hi]); return c.filter((q) => q.ok).map((q) => truthArrow(tip, addP(tip, mulP(q.v, 1.2)))); },
  hints: ({ t1, hi }) => {
    const { pts, tip } = chain(JA_L, [t1, hi]), e = pts[1]!, J1 = unitP(perpP(tip)), J2 = unitP(perpP(subP(tip, e)));
    const { a, b, nA } = jaHalf(t1, hi);
    return [
      [ring(addP(e, mulP(u(t1 + hi + 20), 0.5)), 0.35)],
      [...curl(e, 0.7, t1 + hi, t1 + hi - 55, 'hint', 'only back'), seg(e, tip, 'hint', 1.5, true), nudge(tip, addP(tip, mulP(J2, -1.2)), 'elbow back')],
      [nudge(tip, addP(tip, mulP(J1, 1.2))), nudge(tip, addP(tip, mulP(J1, -1.2)), 'joint 1')],
      [poly([a, b, addP(b, mulP(nA, 1.6)), addP(a, mulP(nA, 1.6))], 'hint'), seg(a, b, 'hint', 2.5, true)],
    ];
  },
  misconceptions: [{ test: (p, { c }) => p.some((i) => c[i]!.tag === '+2'), hint: ({ t1, hi }) => { const v = jaView(t1, hi); return [note([v[2] - 1.8, v[1] + 0.5], 'stop blocks this')]; } }],
});

type Sect = 'ok' | 'ring' | 'wedge' | 'other';
const sectEls = (m: Sect, lo: number, hi: number, r0: number, r1: number, role: Role = 'accent'): El2[] =>
  m === 'ok' ? sector([0, 0], r0, r1, lo, hi, role) : m === 'ring' ? sector([0, 0], r0, r1, 0, 360, role, 36) : m === 'wedge' ? sector([0, 0], 0, r1, lo, hi, role) : sector([0, 0], r0, r1, hi, lo + 360, role, 28);
const jlPolar = defineProbe<{ lo: number; span: number; r0: number; r1: number; opts: Sect[]; answer: number }, number>({
  id: 'kinematics.joint-limits/reach-region', concept: 'kinematics.joint-limits', pattern: 'pick-picture', prompt: 'With both limits, where can the tip go?', difficulty: 3,
  generate: (r) => { const s = shuffled<Sect>(r, 'ok', ['ring', 'wedge', 'other']); return { lo: r.pick([-60, -30, 0, 30]), span: r.pick([90, 120, 150]), r0: r.pick([1, 1.5]), r1: r.pick([2.5, 3]), opts: s.options, answer: s.answer }; },
  scene: ({ lo, span, r0, r1 }) => {
    const hi = lo + span, tc = lo + span / 2, rc = (r0 + r1) / 2;
    return scene2([-3.6, -3.6, 3.6, 3.6], grid(1, 1),
      seg([0, 0], mulP(u(lo), 3.4), 'accent', 2, true), seg([0, 0], mulP(u(hi), 3.4), 'accent', 2, true),
      txt(mulP(u(lo), 3.0), dg(lo), 'accent', 14), txt(mulP(u(hi), 3.0), dg(hi), 'accent', 14),
      seg([0, 0], mulP(u(tc), 0.9), 'fixed', 16), seg([0, 0], mulP(u(tc), rc), 'given', 8), pt(mulP(u(tc), rc), 'accent', undefined, 6), ground([0, 0]),
      txt([-2.2, 3.2], `slide r: ${r0} to ${r1}`, 'given', 16));
  },
  widget: ({ lo, span, r0, r1, opts }) => ({ k: 'choice', options: opts.map((m) => card([-3.4, -3.4, 3.4, 3.4], seg([-3.4, 0], [3.4, 0], 'fixed', 1), seg([0, -3.4], [0, 3.4], 'fixed', 1), ...sectEls(m, lo, lo + span, r0, r1), pt([0, 0], 'given', undefined, 5))) }),
  truth: ({ answer }) => answer,
  reveal: ({ lo, span, r0, r1 }) => sectEls('ok', lo, lo + span, r0, r1, 'truth'),
  hints: ({ lo, span, r0, r1 }) => [
    [ring([0, 0], 0.6)],
    [...curl([0, 0], 1.2, lo, lo + span, 'hint', 'turn range')],
    [circ([0, 0], r0, 'hint', true), circ([0, 0], r1, 'hint', true)],
    [seg([0, 0], mulP(u(lo), r1), 'hint', 3), seg([0, 0], mulP(u(lo + span), r1), 'hint', 3)],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'wedge', hint: () => [note([0, -3.1], 'slide has a minimum')] },
    { test: (p, { opts }) => opts[p] === 'ring', hint: () => [note([0, -3.1], 'hinge has stops')] },
  ],
});
/** A spare third hinge (same kind of limits) wins back targets the limited two-link part cannot reach. Truth: sampled from the joint box. */
const JSP_L = [2, 1.5];
type JsBox = { lo1: number; hi1: number; lo2: number; hi2: number; L3: number };
const jsRange = (lo: number, hi: number, st: number) => Array.from({ length: Math.round((hi - lo) / st) + 1 }, (_, k) => lo + k * st);
const jsReach2 = (b: JsBox, st = 2.5) => jsRange(b.lo1, b.hi1, st).flatMap((t1) => jsRange(b.lo2, b.hi2, st).map((t2) => ({ p: chain(JSP_L, [t1, t2]).tip, q: [t1, t2] })));
const jsCloud = (b: JsBox) => jsReach2(b, 5).map((s) => s.p);
function jsNear(b: JsBox, x: V2, s2 = jsReach2(b)) {
  let d3 = Infinity, q3: number[] = [0, 0, 0];
  for (const s of s2) {
    if (Math.abs(dst(s.p, x) - b.L3) > 0.3) continue;
    const h = s.q[0]! + s.q[1]!;
    for (let t3 = -75; t3 <= 75; t3 += 5) { // inside the ±90° stops, so a hit is reachable with room to spare
      const d = dst(addP(s.p, mulP(u(h + t3), b.L3)), x);
      if (d < d3) { d3 = d; q3 = [s.q[0]!, s.q[1]!, t3]; }
    }
  }
  return { d3, q3 };
}
type JsCand = { p: V2; ok: boolean; kind: 'in' | 'won' | 'no'; q: number[] };
const jlSpare = defineProbe<{ b: JsBox; c: JsCand[] }, number[]>({
  id: 'kinematics.joint-limits/spare-joint', concept: 'kinematics.joint-limits', pattern: 'pick-picture', prompt: 'Spare hinge: pick every dot it reaches.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const lo1 = r.pick([0, 15, 30]), lo2 = r.pick([20, 40, 60]);
      const b: JsBox = { lo1, hi1: lo1 + r.pick([45, 60, 75]), lo2, hi2: lo2 + r.pick([60, 75, 90]), L3: r.pick([0.8, 1]) };
      const want = r.shuffle(['won', 'no', r.pick(['in', 'won', 'no']), r.pick(['in', 'won'])] as JsCand['kind'][]);
      const c: JsCand[] = [], s2 = jsReach2(b);
      for (const k of want) {
        for (let tries = 0; tries < 300; tries++) {
          const p = clP(mulP(u(r.uniform(b.lo1 - 50, b.hi1 + 50)), r.uniform(0.6, 4.4)));
          if (p[1] < -1.6 || p[0] < -1.6 || p[1] > 3.6 || c.some((o) => dst(o.p, p) < 0.9)) continue;
          const d2 = Math.min(...s2.map((s) => dst(s.p, p)));
          const tent = d2 < 0.08 ? 'in' : d2 > 0.4 && d2 < b.L3 - 0.25 ? 'won' : d2 > b.L3 + 0.45 ? 'no' : null;
          if (tent !== k) continue;
          if (k === 'no') { c.push({ p, ok: false, kind: k, q: [0, 0, 0] }); break; }
          const { d3, q3 } = jsNear(b, p, s2);
          if (d3 < 0.08) { c.push({ p, ok: true, kind: k, q: q3 }); break; }
        }
      }
      if (c.length === 4) return { b, c };
    }
  },
  scene: ({ b }) => {
    const pose = chain([...JSP_L, b.L3], [(b.lo1 + b.hi1) / 2, (b.lo2 + b.hi2) / 2, 0]);
    return scene2([-2.4, -2.4, 5.4, 5.0], grid(1, 1), { k: 'dots', pts: jsCloud(b), role: 'fixed', size: 2.5 },
      seg([0, 0], mulP(u(b.lo1), 1.4), 'accent', 2, true), seg([0, 0], mulP(u(b.hi1), 1.4), 'accent', 2, true),
      arm(pose.pts.slice(0, 3)), seg(pose.pts[2]!, pose.pts[3]!, 'accent', 6), pt(pose.pts[2]!, 'given', undefined, 5),
      txt([3.4, -0.6], `θ₁: ${b.lo1}…${b.hi1}°, θ₂: ${b.lo2}…${b.hi2}°`, 'given', 15), txt([3.4, -1.1], `spare θ₃: ±90°, L₃ = ${b.L3}`, 'accent', 15),
      txt([3.4, -1.6], 'grey: joint 3 reach', 'fixed', 14));
  },
  widget: ({ b, c }) => ({ k: 'pick', tall: true, options: c.map((x) => card([-2.4, -2.4, 5.4, 5.0], seg([-2.4, 0], [5.4, 0], 'fixed', 1), seg([0, -2.4], [0, 5.0], 'fixed', 1), { k: 'dots', pts: jsCloud(b), role: 'fixed', size: 2.5 }, ground([0, 0]), pt(x.p, 'accent', undefined, 7))) }),
  truth: ({ c }) => c.map((x, i) => (x.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ b, c }) => c.flatMap((x): El2[] => x.ok ? [arm(chain([...JSP_L, b.L3], x.q).pts, 'truth', { opacity: 0.5 }), truthPoint(x.p)] : [pt(x.p, 'fixed', '✗', 7)]),
  hints: ({ b, c }) => {
    const pose = chain([...JSP_L, b.L3], [(b.lo1 + b.hi1) / 2, (b.lo2 + b.hi2) / 2, 0]), j3 = pose.pts[2]!;
    return [
      [ring(mulP(addP(j3, pose.pts[3]!), 0.5), 0.6)],
      [note([-0.8, -1.0], `tip = grey + ${b.L3}`)],
      [arcE(j3, b.L3, pose.head - 90, pose.head + 90, 'hint', 'tip swings'), ...curl(j3, 0.45, pose.head - 60, pose.head + 60, 'hint')],
      c.flatMap((x): El2[] => [mark(x.p), circ(x.p, b.L3, 'hint', true)]),
    ];
  },
  misconceptions: [
    { test: (p, { c }) => c.some((x, i) => x.kind === 'won' && !p.includes(i)), hint: () => [note([-0.6, -1.7], 'spare joint adds reach')] },
    { test: (p, { c }) => p.some((i) => c[i]!.kind === 'no'), hint: () => [note([-0.6, -1.7], 'too far, even then')] },
  ],
});
P.push(jlClamp, jlArrows, jlPolar, jlSpare);

// ═════════════ 6. forward kinematics ═════════════
const angleText = (at: V2, q: readonly number[], size = 20): El2[] => q.map((x, i) => txt([at[0], at[1] - i * 0.6], `θ${'₁₂₃₄₅₆'[i]} = ${dg(x)}`, 'accent', size));
const fkTip = defineProbe<{ L: number[]; q: number[] }, V2>({
  id: 'kinematics.forward-kinematics/place-tip', concept: 'kinematics.forward-kinematics', pattern: 'place-point', prompt: 'The joints move. Where is the tip?', difficulty: 2,
  generate: (r) => ({ L: [r.pick([2, 2.5, 3]), r.pick([1, 1.5, 2])], q: [r.pick([30, 45, 60, 90, 120, 135]), r.pick([-120, -90, -60, -45, 45, 60, 90])] }),
  scene: ({ L, q }) => {
    const R = L[0]! + L[1]!;
    return scene2([-R - 0.6, -2.4, R + 0.6, R + 0.6], grid(1, 1), ghostArm(chain(L, [0, 0]).pts, 0.35),
      ...angleText([-R + 0.9, R - 0.1], q), txt([R - 1.4, R - 0.1], `L₁ = ${L[0]}, L₂ = ${L[1]}`, 'given', 16));
  },
  widget: ({ L }) => ({ k: 'point', start: [L[0]! + L[1]!, 0], snap: 0.1 }),
  truth: ({ L, q }) => chain(L, q).tip,
  tolerance: 0.3,
  reveal: ({ L, q }) => [arm(chain(L, q).pts, 'truth'), truthPoint(chain(L, q).tip)],
  hints: ({ L, q }) => {
    const R = L[0]! + L[1]!, e = chain(L, q).pts[1]!;
    return [
      [ring([0, 0], 0.5), box([-R + 1.3, R - 0.4], 2.6, 1.3)],
      [nudge([0, 0], mulP(u(q[0]!), 1.3), 'θ₁ from x')],
      [arcE([0, 0], 0.8, Math.min(0, q[0]!), Math.max(0, q[0]!), 'hint'), circ([0, 0], L[0]!, 'hint', true)],
      [hseg([0, 0], e), seg(e, addP(e, mulP(u(q[0]!), 1.1)), 'hint', 2, true), note(addP(e, mulP(u(q[0]!), 1.4)), 'θ₂ from here', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { L, q }) => dst(p, addP(mulP(u(q[0]!), L[0]!), mulP(u(q[1]!), L[1]!))) < 0.3, hint: ({ L }) => [note([0, -1.8], 'θ₂ adds to θ₁')] },
    { test: (p, { L, q }) => dst(p, chain(L, [q[1]!, q[0]!]).tip) < 0.3, hint: ({ L }) => [note([0, -1.8], 'θ₁ is the base')] },
  ],
});

const FK_L = [2.5, 1.5];
const fkFrame = defineProbe<{ q: number[]; dq: number }, Pose2>({
  id: 'kinematics.forward-kinematics/joint2-turns', concept: 'kinematics.forward-kinematics', pattern: 'place-frame', prompt: 'Joint 2 turns. Where is the tool frame?', difficulty: 2,
  generate: (r) => ({ q: [r.pick([0, 30, 60, 90, 120]), r.pick([-90, -60, -30, 30, 60, 90])], dq: r.sign() * r.pick([30, 45, 60, 90]) }),
  scene: ({ q, dq }) => { const c = chain(FK_L, q); return scene2([-4.6, -2.6, 4.6, 4.6], grid(1, 1), arm(c.pts), fr(poseAt(c), 'given', 'T', 0.7), ...curl(c.pts[1]!, 0.55, q[0]! + q[1]! + 15, q[0]! + q[1]! + 15 + dq, 'accent', sdg(dq))); },
  widget: ({ q }) => ({ k: 'frame', start: poseAt(chain(FK_L, q)), snap: { pos: 0.1, ang: 5 * D } }),
  truth: ({ q, dq }) => poseAt(chain(FK_L, [q[0]!, q[1]! + dq])),
  tolerance: 0.3,
  reveal: ({ q, dq }) => { const c = chain(FK_L, [q[0]!, q[1]! + dq]); return [arm(c.pts, 'truth', { opacity: 0.6 }), truthFrame(poseAt(c), 'T')]; },
  hints: ({ q, dq }) => {
    const c = chain(FK_L, q), e = c.pts[1]!;
    return [
      [ring(e, 0.5)],
      [...curl(e, 0.9, q[0]! + q[1]!, q[0]! + q[1]! + dq, 'hint', dq > 0 ? 'counter-clockwise' : 'clockwise')],
      [circ(e, FK_L[1]!, 'hint', true)],
      [fr(poseAt(chain(FK_L, [q[0]!, q[1]! + dq / 2])), 'hint', 'halfway', 0.6)],
    ];
  },
  misconceptions: [
    { test: (p, { q }) => { const c = chain(FK_L, q); return Math.hypot(p.x - c.tip[0], p.y - c.tip[1]) < 0.3; }, hint: ({ q }) => [note(addP(chain(FK_L, q).tip, [0, -0.9]), 'tip moves too')] },
    { test: (p, { q, dq }) => { const c = chain(FK_L, [q[0]! + dq, q[1]!]); return Math.hypot(p.x - c.tip[0], p.y - c.tip[1]) < 0.3; }, hint: () => [note([0, -2.0], 'turn about joint 2')] },
  ],
});

const FM_L = [2, 1.4];
const fkMatch = defineProbe<{ a: number; b: number; opts: number[][]; answer: number }, number>({
  id: 'kinematics.forward-kinematics/match-angles', concept: 'kinematics.forward-kinematics', pattern: 'pick-picture', prompt: 'Which arm has these joint angles?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.pick([30, 60, 90, 120]), b = r.pick([-90, -60, -45, 45, 60, 90]);
      const wrong = [[b, a], [a, b - a], [a, -b]];
      const all = [[a, b], ...wrong];
      const tips = all.map((q) => chain(FM_L, q).tip);
      if (tips.every((t, i) => tips.every((s, k) => k <= i || dst(t, s) > 0.6))) { const s = shuffled(r, [a, b], wrong); return { a, b, opts: s.options, answer: s.answer }; }
    }
  },
  scene: ({ a, b }) => scene2([-3.6, -2.6, 3.6, 3.6], seg([0, 0], [3.4, 0], 'fixed', 1.5, true), ghostArm(chain(FM_L, [0, 0]).pts, 0.35), txt([0, 2.6], `θ = (${dg(a)}, ${dg(b)})`, 'accent', 28), txt([2.4, -0.45], 'home', 'fixed', 14)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((q) => card([-3.5, -3.5, 3.5, 3.5], seg([-3.4, 0], [3.4, 0], 'fixed', 1), seg([0, -3.4], [0, 3.4], 'fixed', 1), arm(chain(FM_L, q).pts))) }),
  truth: ({ answer }) => answer,
  reveal: ({ a, b }) => [arm(chain(FM_L, [a, b]).pts, 'truth')],
  hints: ({ a, b }) => {
    const e = chain(FM_L, [a, b]).pts[1]!;
    return [
      [box([0, 2.6], 5.6, 0.9)],
      [nudge([0, 0], mulP(u(a), 1.2), 'θ₁ first')],
      [hseg([0, 0], e)],
      [seg(e, addP(e, mulP(u(a), 1.0)), 'hint', 2, true), note(addP(e, mulP(u(a + b / 2), 1.1)), `then ${sdg(b)}`, 14)],
    ];
  },
  misconceptions: [{ test: (p, { a, b, opts }) => opts[p]![0] === a && opts[p]![1] === b - a, hint: () => [note([0, -1.8], 'θ₂ from link 1')] }],
});
P.push(fkTip, fkFrame, fkMatch);

// ═════════════ 7. link transform chain ═════════════
const SUBS = '₁₂₃';
const ltcOrder = defineProbe<{ m: number; shown: number[] }, number[]>({
  id: 'kinematics.link-transform-chain/order-factors', concept: 'kinematics.link-transform-chain', pattern: 'order-steps', prompt: 'Order the factors so they give g_st.', difficulty: 2,
  generate: (r) => { const m = r.int(2, 3); return { m, shown: scramble(r, m + 1) }; },
  scene: ({ m }) => {
    const L = m === 2 ? [2.2, 1.6] : [2, 1.6, 1.2], q = m === 2 ? [50, -60] : [40, -50, 40], c = chain(L, q);
    const head = (i: number) => q.slice(0, i).reduce((s, x) => s + x, 0);
    return scene2(viewOf(c.pts, 1.6, 7, 5), arm(c.pts, 'fixed', { opacity: 0.7 }), fr(pose(c.pts[0]!, 0), 'given', 'S', 0.7),
      ...c.pts.slice(0, m).map((p, i) => fr(pose(p, head(i + 1)), 'given', `L${SUBS[i]}`, 0.55)).slice(1),
      fr(pose(c.pts[0]!, head(1)), 'given', undefined, 0.55), txt(addP(c.pts[0]!, [0.55, 0.75]), 'L₁', 'given', 14),
      fr(poseAt(c), 'given', 'T', 0.7), txt(addP(c.pts[0]!, [1.2, -0.9]), `g_st = ${Array(m + 1).fill('?').join(' · ')}`, 'accent', 20));
  },
  widget: ({ m, shown }) => {
    const tiles = [...Array.from({ length: m }, (_, i) => (i === 0 ? 'g_sl₁(θ₁)' : `g_l${SUBS[i - 1]}l${SUBS[i]}(θ${SUBS[i]})`)), `g_l${SUBS[m - 1]}t`];
    return { k: 'order', tiles: shown.map((k) => tiles[k]!) };
  },
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!),
  reveal: ({ m }) => { const c = chain(m === 2 ? [2.2, 1.6] : [2, 1.6, 1.2], m === 2 ? [50, -60] : [40, -50, 40]); return [...c.pts.slice(0, -1).map((p, i) => truthArrow(i === 0 ? addP(p, [0.2, -0.3]) : c.pts[i - 1]!, p)).slice(1), truthArrow(c.pts[m - 1]!, c.tip), truthText(addP(c.pts[0]!, [1.2, -1.5]), 'S → L₁ → … → T', 16)]; },
  hints: ({ m }) => {
    const c = chain(m === 2 ? [2.2, 1.6] : [2, 1.6, 1.2], m === 2 ? [50, -60] : [40, -50, 40]);
    return [[ring(c.pts[0]!, 0.6)], [nudge(c.pts[0]!, mulP(addP(c.pts[0]!, c.pts[1]!), 0.5), 'start at S')], [note(addP(c.pts[0]!, [1.2, -1.5]), 'names chain up')], [note(addP(c.pts[0]!, [1.2, -1.9]), 'g_sl₁(θ₁) first')]];
  },
  misconceptions: [{ test: (p, { shown }) => p.map((j) => shown[j]!).every((x, k, a) => k === 0 || a[k - 1]! > x), hint: () => [note([0, 2.6], 'begin at S')] }],
});

const LF_L = [2, 1.6, 1.2];
/** View for the frames probe: the arm, the arm after the hint/reveal turn, and room for the curl. */
const lfView = (q: number[], k: number) => viewOf([...chain(LF_L, q).pts, ...chain(LF_L, q.map((x, i) => (i === k - 1 ? x + 25 : x))).pts], 0.9, 6, 3.4);
const ltcFrames = defineProbe<{ q: number[]; k: number }, number[]>({
  id: 'kinematics.link-transform-chain/frames-that-change', concept: 'kinematics.link-transform-chain', pattern: 'pick-picture', prompt: 'One joint turns: pick every frame that moves.', difficulty: 2,
  generate: (r) => ({ q: [r.int(3, 6) * 10, -r.int(3, 6) * 10, r.int(2, 5) * 10], k: r.int(1, 3) }),
  scene: ({ q, k }) => {
    const c = chain(LF_L, q), hd = (i: number) => q.slice(0, i).reduce((s, x) => s + x, 0);
    // L frames short, their names set off below each frame's x-axis so L₁ does not hide under S; the curl sits outside the frames
    const lab = (i: number) => addP(addP(c.pts[i - 1]!, mulP(u(hd(i) - 90), 0.38)), mulP(u(hd(i)), 0.3));
    return scene2(lfView(q, k), arm(c.pts, 'given'), fr(pose(c.pts[0]!, 0), 'fixed', 'S', 0.45),
      ...[1, 2, 3].flatMap((i) => [fr(pose(c.pts[i - 1]!, hd(i)), 'fixed', undefined, 0.35), txt(lab(i), `L${SUBS[i - 1]}`, 'fixed', 13)]), fr(poseAt(c), 'fixed', 'T', 0.45),
      ...curl(c.pts[k - 1]!, 1.0, hd(k) + 100, hd(k) + 190, 'accent', `joint ${k}`));
  },
  widget: ({ q }) => {
    const c = chain(LF_L, q), hd = (i: number) => q.slice(0, i).reduce((s, x) => s + x, 0), v = viewOf(c.pts, 1.0, 5, 4);
    const frs: [Pose2, string][] = [[pose(c.pts[0]!, 0), 'S'], ...[1, 2, 3].map((i): [Pose2, string] => [pose(c.pts[i - 1]!, hd(i)), `L${SUBS[i - 1]}`]), [poseAt(c), 'T']];
    return { k: 'pick', options: frs.map(([p, l]) => card(v, arm(c.pts, 'fixed', { opacity: 0.45 }), fr(p, 'accent', undefined, 0.8), txt([v[0] + 0.8, v[3] - 0.5], l, 'accent', 24))) };
  },
  truth: ({ k }) => Array.from({ length: 5 - k }, (_, j) => k + j),
  reveal: ({ q, k }) => { const q2 = q.map((x, i) => (i === k - 1 ? x + 25 : x)), c = chain(LF_L, q2), hd = (i: number) => q2.slice(0, i).reduce((s, x) => s + x, 0); return [arm(c.pts, 'truth', { opacity: 0.5 }), ...[1, 2, 3].filter((i) => i >= k).map((i) => fr(pose(c.pts[i - 1]!, hd(i)), 'truth', undefined, 0.35)), fr(poseAt(c), 'truth', 'T', 0.45)]; },
  hints: ({ q, k }) => {
    const c = chain(LF_L, q);
    return [
      [ring(c.pts[k - 1]!, 0.55)],
      [nudge(c.pts[k - 1]!, addP(c.pts[k - 1]!, mulP(unitP(subP(c.pts[k]!, c.pts[k - 1]!)), 1.3)), 'carried along')],
      c.pts.slice(k).map((p, j) => hseg(c.pts[k - 1 + j]!, p)),
      [arm(chain(LF_L, q.map((x, i) => (i === k - 1 ? x + 25 : x))).pts, 'hint', { opacity: 0.5 })],
    ];
  },
  misconceptions: [
    { test: (p) => p.includes(0), hint: ({ q, k }) => { const v = lfView(q, k); return [note([v[2] - 1.6, v[1] + 0.35], 'S is the ground')]; } },
    { test: (p) => !p.includes(4), hint: ({ q, k }) => { const v = lfView(q, k); return [note([v[2] - 1.6, v[1] + 0.75], 'T rides link 3')]; } },
  ],
});

const LT_L = [2.2, 1.6];
const ltcL2 = defineProbe<{ q: number[]; dq: number }, Pose2>({
  id: 'kinematics.link-transform-chain/carry-l2', concept: 'kinematics.link-transform-chain', pattern: 'place-frame', prompt: 'Joint 1 turns. Where does L₂ go?', difficulty: 2,
  generate: (r) => ({ q: [r.pick([0, 30, 60]), r.pick([-90, -60, -30, 30, 60, 90])], dq: r.sign() * r.pick([30, 45, 60, 90]) }),
  scene: ({ q, dq }) => {
    const c = chain(LT_L, q);
    return scene2([-4.2, -3.2, 4.2, 4.2], grid(1, 1), arm(c.pts), fr(pose(c.pts[0]!, q[0]!), 'given', 'L₁', 0.6), fr(pose(c.pts[1]!, q[0]! + q[1]!), 'given', 'L₂', 0.6),
      ...curl(c.pts[0]!, 0.9, q[0]! + 10, q[0]! + 10 + dq, 'accent', `joint 1 ${sdg(dq)}`));
  },
  widget: ({ q }) => { const c = chain(LT_L, q); return { k: 'frame', start: pose(c.pts[1]!, q[0]! + q[1]!), snap: { pos: 0.1, ang: 5 * D } }; },
  truth: ({ q, dq }) => { const c = chain(LT_L, [q[0]! + dq, q[1]!]); return pose(c.pts[1]!, q[0]! + dq + q[1]!); },
  tolerance: 0.3,
  reveal: ({ q, dq }) => { const c = chain(LT_L, [q[0]! + dq, q[1]!]); return [arm(c.pts, 'truth', { opacity: 0.5 }), truthFrame(pose(c.pts[1]!, q[0]! + dq + q[1]!), 'L₂')]; },
  hints: ({ q, dq }) => {
    const e = chain(LT_L, q).pts[1]!, eh = chain(LT_L, [q[0]! + dq / 2, q[1]!]).pts[1]!;
    return [
      [ring([0, 0], 0.5)],
      [...curl([0, 0], 1.3, q[0]!, q[0]! + dq, 'hint', 'all turn')],
      [circ([0, 0], lenP(e), 'hint', true)],
      [fr(pose(eh, q[0]! + q[1]! + dq / 2), 'hint', 'halfway', 0.5)],
    ];
  },
  misconceptions: [{ test: (p, { q, dq }) => { const t = chain(LT_L, [q[0]! + dq, q[1]!]).pts[1]!; return Math.hypot(p.x - t[0], p.y - t[1]) < 0.3 && adiff(p.t / D, q[0]! + q[1]!) < 10; }, hint: () => [note([0, -2.6], 'L₂ turns as well')] }],
});
P.push(ltcOrder, ltcFrames, ltcL2);

// ═════════════ 8. reference configuration ═════════════
const rcHome = defineProbe<{ L: number[]; q: number[]; z0: number }, Pose2>({
  id: 'kinematics.reference-configuration/home-tool', concept: 'kinematics.reference-configuration', pattern: 'place-frame', prompt: 'Where is the tool frame at home?', difficulty: 2,
  generate: (r) => {
    const m = r.int(2, 3), L = m === 2 ? [r.pick([2, 2.5]), r.pick([1.5, 2])] : [r.pick([1.5, 2]), r.pick([1, 1.5]), 1];
    return { L, q: L.map((_, i) => (i === 0 ? r.pick([40, 60, 120, 140]) : r.sign() * r.int(3, 8) * 10)), z0: r.pick([0, 90]) };
  },
  scene: ({ L, q, z0 }) => {
    const R = L.reduce((s, x) => s + x, 0), c = chain(L, q, [0, 0], z0);
    return scene2([-R - 0.6, -R - 0.6, R + 0.6, R + 0.6], grid(1, 1), seg([0, 0], mulP(u(z0), R + 0.4), 'accent', 2, true), txt(addP(mulP(u(z0), R - 0.5), z0 === 0 ? [0, 0.4] : [0.8, 0]), 'θ = 0 line', 'accent', 15),
      arm(c.pts), fr(poseAt(c), 'given', 'T', 0.6));
  },
  widget: ({ L, q, z0 }) => ({ k: 'frame', start: poseAt(chain(L, q, [0, 0], z0)), snap: { pos: 0.1, ang: 5 * D } }),
  truth: ({ L, z0 }) => pose(mulP(u(z0), L.reduce((s, x) => s + x, 0)), z0),
  tolerance: 0.3,
  reveal: ({ L, z0 }) => { const c = chain(L, L.map(() => 0), [0, 0], z0); return [arm(c.pts, 'truth', { opacity: 0.5 }), truthFrame(poseAt(c), 'g_st(0)')]; },
  hints: ({ L, z0 }) => {
    const R = L.reduce((s, x) => s + x, 0);
    return [
      [ring(mulP(u(z0), R - 0.5), 0.6)],
      [note(z0 === 0 ? [0, -1.2] : [-1.4, 0.4], 'every θ = 0')],
      [circ([0, 0], R, 'hint', true)],
      [hseg([0, 0], mulP(u(z0), L[0]!)), note(mulP(u(z0), L[0]! / 2), 'link 1 home', 14)],
    ];
  },
  misconceptions: [{ test: (p, { L, z0 }) => { const t = mulP(u(z0), L.reduce((s, x) => s + x, 0)); return Math.hypot(p.x - t[0], p.y - t[1]) < 0.3 && adiff(p.t / D, z0) > 10; }, hint: ({ L }) => [note([0, -L.reduce((s, x) => s + x, 0) + 0.2], 'its heading resets')] }],
});

const RC_L = [1.8, 1.4];
const rcPick = defineProbe<{ z0: number; opts: number[][]; answer: number }, number>({
  id: 'kinematics.reference-configuration/pick-home', concept: 'kinematics.reference-configuration', pattern: 'pick-picture', prompt: 'Which arm has every joint at zero?', difficulty: 1,
  generate: (r) => {
    const z0 = r.pick([0, 90]), b = r.sign() * r.pick([45, 60, 90]), a = r.sign() * r.pick([30, 45, 60]);
    const s = shuffled(r, [0, 0], [[r.pick([45, 90, -45]), 0], [0, b], [a, -a]]);
    return { z0, opts: s.options, answer: s.answer };
  },
  scene: ({ z0 }) => {
    const ex = chain(RC_L, [40, -70], [0, 0], z0), e = ex.pts[1]!;
    return scene2([-3.6, -3.6, 3.6, 3.6], ground([0, 0]), seg([0, 0], mulP(u(z0), 3.4), 'accent', 2, true), txt(addP(mulP(u(z0), 2.8), z0 === 0 ? [0, -0.4] : [0.7, 0]), 'θ₁ = 0', 'accent', 15),
      arm(ex.pts, 'given', { opacity: 0.8 }), seg(e, addP(e, mulP(u(z0 + 40), 1.5)), 'accent', 2, true), txt(addP(e, mulP(u(z0 + 40), 1.9)), 'θ₂ = 0', 'accent', 15));
  },
  widget: ({ z0, opts }) => ({ k: 'choice', options: opts.map((q) => card([-3.5, -3.5, 3.5, 3.5], seg([0, 0], mulP(u(z0), 3.4), 'accent', 1.5, true), arm(chain(RC_L, q, [0, 0], z0).pts))) }),
  truth: ({ answer }) => answer,
  reveal: ({ z0 }) => [arm(chain(RC_L, [0, 0], [0, 0], z0).pts, 'truth')],
  hints: ({ z0 }) => [
    [ring(addP(mulP(u(z0), 2.8), z0 === 0 ? [0, -0.4] : [0.7, 0]), 0.6)],
    [note([-2, -2.6], 'joint 1 at 0')],
    [note([-2, -3.1], 'joint 2 at 0 too')],
    [hseg([0, 0], mulP(u(z0), 1.5))],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p]![0] !== 0 && opts[p]![1] === -opts[p]![0]!, hint: () => [note([2, -2.6], 'θ₂ from link 1')] }],
});

const rcHome3 = defineProbe<{ l: number[]; q: number[] }, V3>({
  id: 'kinematics.reference-configuration/home-tip-3d', concept: 'kinematics.reference-configuration', pattern: 'place-point', prompt: 'Where is the tip at θ = 0?', difficulty: 3,
  generate: (r) => ({ l: [r.pick([1, 1.5]), r.pick([1, 1.5]), r.pick([1, 1.5])], q: [r.pick([-90, -45, 45, 90]), r.pick([-30, -45, -60]), r.pick([30, 60, 90])] }),
  scene: ({ l, q }) => {
    const A = elbow3(l[0]!, l[1]!, l[2]!, q), v = cam(7, [0, 0.8, 0.8], -0.35, 0.4);
    return scene3([
      { k: 'floor', size: 6, step: 0.5 }, f3(I4, 'fixed', 'S', 0.6),
      { k: 'arm3', joints: A.joints, role: 'given', width: 0.07 },
      { k: 'axis3', point: ad3(A.sh, [0, 1.5, 0]), dir: [0, 1, 0], length: 3, role: 'accent' },
      t3(ad3(A.sh, [0, 3.1, 0.15]), 'θ = 0 along y', 'accent'),
      hudT(v, -0.75, 0.85, `l₀ = ${l[0]}, l₁ = ${l[1]}, l₂ = ${l[2]}`),
    ], v);
  },
  widget: ({ l, q }) => ({ k: 'point3', start: elbow3(l[0]!, l[1]!, l[2]!, q).wr }),
  truth: ({ l }) => [0, l[1]! + l[2]!, l[0]!],
  tolerance: 0.25,
  reveal: ({ l }) => [{ k: 'arm3', joints: elbow3(l[0]!, l[1]!, l[2]!, [0, 0, 0]).joints, role: 'truth', width: 0.06 }, { k: 'point3', at: [0, l[1]! + l[2]!, l[0]!], role: 'truth', size: 0.1, label: 'home tip' }],
  hints: ({ l }) => [
    [ring3([0, 0, l[0]!], 0.25)],
    [nudge3([0, 0, l[0]!], [0, 1, l[0]!], 'stretch along y')],
    [{ k: 'path3', role: 'hint', pts: circle3([0, 0, l[0]!], [0, 0, 1], [l[1]! + l[2]!, 0, 0]) }],
    [{ k: 'point3', at: [0, l[1]!, l[0]!], role: 'hint', size: 0.08, label: 'elbow home' }],
  ],
  misconceptions: [{ test: (p, { l }) => d3(p, [0, l[1]! + l[2]!, 0]) < 0.25, hint: ({ l }) => [note3([0, 0, l[0]! + 1], 'shoulder height')] }],
});
P.push(rcHome, rcPick, rcHome3);

// ═════════════ 9. joint twists ═════════════
const jtV = defineProbe<{ q: V2; w: number }, V2>({
  id: 'kinematics.joint-twists/hinge-v', concept: 'kinematics.joint-twists', pattern: 'place-vector', prompt: 'Draw v of this hinge’s twist.', difficulty: 3,
  generate: (r) => { let q: V2 = [0, 0]; do q = [r.int(-3, 3), r.int(-3, 3)]; while (lenP(q) < 1.5); return { q, w: r.sign() }; },
  scene: ({ q, w }) => scene2([-4.5, -4.5, 4.5, 4.5], grid(1, 1), fr(pose([0, 0], 0), 'fixed', 'S', 0.8),
    circ(q, 0.28, 'accent'), axisSym(q, w > 0, 'accent', 22), txt(addP(q, [0.1, -0.65]), 'q', 'accent', 18), ...curl(q, 0.7, 30, w > 0 ? 160 : -100, 'accent'),
    txt([-2.6, 4.0], `ω = ${w > 0 ? '+z' : '−z'}`, 'accent', 20), txt([2.6, 4.0], 'v = −ω × q', 'given', 18)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [1, 0.5], snap: 0.5 }),
  truth: ({ q, w }) => [w * q[1] + 0, -w * q[0] + 0],
  tolerance: 0.3,
  reveal: ({ q, w }) => [truthArrow([0, 0], [w * q[1], -w * q[0]], 'v'), circ(q, lenP(q), 'truth', true)],
  hints: ({ q, w }) => {
    const t = unitP([w * q[1], -w * q[0]]);
    return [
      [ring([0, 0], 0.5)],
      [hseg(q, [0, 0], 3), note(mulP(q, 0.5), 'radius', 14)],
      [circ(q, lenP(q), 'hint', true)],
      [nudge([0, 0], mulP(t, 0.9), 'S moves')],
    ];
  },
  misconceptions: [
    { test: (p, { q, w }) => dst(p, [-w * q[1], w * q[0]]) < 0.3, hint: () => [note([2.6, -4.0], 'mind the minus')] },
    { test: (p, { q }) => dst(p, q) < 0.3, hint: () => [note([2.6, -4.0], 'v ⊥ q')] },
  ],
});

const jtSlide = defineProbe<{ a1: number; phi: number }, V2>({
  id: 'kinematics.joint-twists/slide-v', concept: 'kinematics.joint-twists', pattern: 'place-vector', prompt: 'Draw v of the slide’s twist.', difficulty: 2,
  generate: (r) => { const a1 = r.pick([30, 60, 120, 150]); return { a1, phi: a1 + r.pick([-90, -45, 0, 45, 90]) }; },
  scene: ({ a1, phi }) => {
    const e = mulP(u(a1), 2), t = addP(e, mulP(u(phi), 1.3));
    return scene2([-3.6, -3.6, 3.6, 3.6], grid(0.5), { ...grid(1, 2), opacity: 0.6 }, fr(pose([0, 0], 0), 'fixed', 'S', 0.8),
      seg([0, 0], e, 'given', 10), ground([0, 0]), circ([0, 0], 0.18, 'given', false, true), body(pose(e, phi), SLEEVE, 'fixed'), seg(e, t, 'given', 6), pt(t, 'accent', undefined, 5),
      txt([a1 < 90 ? -2.2 : 2.2, -0.8], 'home: θ = 0', 'accent', 16),
      arr(addP(e, addP(mulP(u(phi + 90), 0.55), mulP(u(phi), 0.1))), addP(e, addP(mulP(u(phi + 90), 0.55), mulP(u(phi), 0.9))), 'accent', 'slides', 2));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.5, -1.5], snap: 0.1 }),
  truth: ({ phi }) => clP(u(phi)),
  tolerance: 0.15,
  reveal: ({ phi }) => [truthArrow([0, 0], u(phi), 'v'), truthText([-2, -3], 'ξ = (v, 0)', 18)],
  hints: ({ a1, phi }) => {
    const e = mulP(u(a1), 2);
    return [
      [ring(e, 0.6)],
      [nudge(addP(e, mulP(u(phi + 90), -0.5)), addP(e, addP(mulP(u(phi + 90), -0.5), mulP(u(phi), 1))), 'this way')],
      [note([-2, -2.6], 'place is irrelevant')],
      [circ([0, 0], 1, 'hint', true), note([0.9, -1.2], 'length 1', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { a1 }) => dst(p, mulP(u(a1), 2)) < 0.4, hint: () => [note([-2, -3.2], 'direction, not place')] },
    { test: (p, { phi }) => dst(p, mulP(u(phi), -1)) < 0.2, hint: () => [note([-2, -3.2], 'along the slide')] },
  ],
});

type SameCase = 'same' | 'shift' | 'flip';
const SAME_TXT: Record<SameCase, string> = { same: 'same twist', shift: 'only v changes', flip: 'ω and v change' };
const jtSame = defineProbe<{ ax: number; q1: V3; s: number; kase: SameCase; opts: SameCase[]; answer: number }, number>({
  id: 'kinematics.joint-twists/other-axis-point', concept: 'kinematics.joint-twists', pattern: 'pick-picture', prompt: 'Using q₂ instead of q₁: the twist?', difficulty: 3,
  generate: (r) => {
    const kase = r.pick<SameCase>(['same', 'same', 'shift', 'flip']);
    const s = shuffled<SameCase>(r, kase, (['same', 'shift', 'flip'] as SameCase[]).filter((c) => c !== kase));
    // ω × q₁ must not vanish: a z-axis through S's origin has v = 0 for both ω and −ω.
    let ax = 0, q1: V3 = [0, 0, 0.5];
    do { ax = r.int(0, 2); q1 = [r.pick([-1, 0, 1]), r.pick([-1, 0, 1]), r.pick([0.5, 1])]; } while (ax === 2 && q1[0] === 0 && q1[1] === 0);
    return { ax, q1, s: r.pick([1.2, -1.2]), kase, opts: s.options, answer: s.answer };
  },
  scene: ({ ax, q1, s, kase }) => {
    const w: V3 = [ax === 0 ? 1 : 0, ax === 1 ? 1 : 0, ax === 2 ? 1 : 0], off: V3 = ax === 2 ? [0.9, 0, 0] : [0, 0, 0.9];
    const q2 = ad3(ad3(q1, sc3(w, s)), kase === 'shift' ? off : [0, 0, 0]), w2 = kase === 'flip' ? sc3(w, -1) : w, v = cam(7, ad3(q1, [0, 0, 0.3]), -0.7, 0.4);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, f3(I4, 'fixed', 'S', 0.6),
      { k: 'axis3', point: q1, dir: w, length: 5, role: 'accent' },
      { k: 'point3', at: q1, role: 'given', size: 0.08, label: 'q₁' }, { k: 'arrow3', from: q1, to: ad3(q1, sc3(w, 0.8)), role: 'given', label: 'ω' },
      kase === 'shift' && { k: 'axis3', point: q2, dir: w, length: 5, role: 'fixed' },
      { k: 'point3', at: q2, role: 'accent', size: 0.08, label: 'q₂' }, { k: 'arrow3', from: q2, to: ad3(q2, sc3(w2, 0.8)), role: 'accent', label: 'ω′' },
      hudT(v, -0.7, 0.85, 'ξ = (−ω × q, ω)'),
    ], v);
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((c) => card([-2.2, -1, 2.2, 1], txt([0, 0], SAME_TXT[c], 'given', 22))) }),
  truth: ({ answer }) => answer,
  reveal: ({ q1, kase }) => [t3(ad3(q1, [0, 0, 1.4]), SAME_TXT[kase], 'truth')],
  hints: ({ ax, q1, s, kase }) => {
    const w: V3 = [ax === 0 ? 1 : 0, ax === 1 ? 1 : 0, ax === 2 ? 1 : 0], off: V3 = ax === 2 ? [0.9, 0, 0] : [0, 0, 0.9];
    const q2 = ad3(ad3(q1, sc3(w, s)), kase === 'shift' ? off : [0, 0, 0]);
    return [
      [ring3(q2, 0.22)],
      [note3(ad3(q2, [0, 0, 0.6]), 'same line?')],
      [{ k: 'segment3', a: q1, b: q2, role: 'hint', width: 3 }],
      [note3(ad3(q1, [0, 0, -0.5]), 'same ω arrow?')],
    ];
  },
  misconceptions: [{ test: (p, { opts, kase }) => kase === 'same' && opts[p] === 'shift', hint: ({ q1 }) => [note3(ad3(q1, [0, 0, 1.0]), 'any axis point')] }],
});
/** The arm is bent now, but a twist is read with every joint at 0: use joint 2's HOME place (ghost), not where it is now. */
const jtHomeQ = ({ L1, h }: { L1: number; h: number }): V2 => clP(mulP(u(h), L1));
const jtHome = defineProbe<{ L1: number; h: number; a: number; w: number }, V2>({
  id: 'kinematics.joint-twists/read-at-home', concept: 'kinematics.joint-twists', pattern: 'place-vector', prompt: 'Draw v of joint 2’s twist.', difficulty: 3,
  generate: (r) => ({ L1: r.pick([1.5, 2, 2.5, 3]), h: r.pick([0, 90, 180]), a: r.sign() * r.pick([45, 60, 90]), w: r.sign() }),
  scene: ({ L1, h, a, w }) => {
    const home = chain([L1, 1.2], [h, 0]), now = chain([L1, 1.2], [h + a, -a / 2]), e = now.pts[1]!;
    const hl = addP(home.pts[2]!, mulP(u(h + 90), 0.45));
    return scene2([-4.5, -4.5, 4.5, 4.5], grid(1, 1), fr(pose([0, 0], 0), 'fixed', 'S', 0.8),
      ghostArm(home.pts, 0.35), txt(hl, 'home', 'fixed', 14),
      arm(now.pts), axisSym(e, w > 0, 'accent', 22), ...curl(e, 0.7, 30, w > 0 ? 160 : -100, 'accent'), txt(addP(e, mulP(u(h + a - 90), 0.75)), 'joint 2', 'accent', 14),
      txt([-2.6, 4.0], `ω₂ = ${w > 0 ? '+z' : '−z'}`, 'accent', 20), txt([2.6, 4.0], 'v = −ω × q', 'given', 18));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [1, 0.5], snap: 0.5 }),
  truth: (i) => { const q = jtHomeQ(i); return [cl(i.w * q[1]), cl(-i.w * q[0])]; },
  tolerance: 0.3,
  reveal: (i) => { const q = jtHomeQ(i), v: V2 = [i.w * q[1], -i.w * q[0]]; return [truthArrow([0, 0], v, 'v'), truthPoint(q, 'q at home'), circ(q, lenP(q), 'truth', true)]; },
  hints: (i) => {
    const q = jtHomeQ(i), t = unitP([i.w * q[1], -i.w * q[0]]);
    return [
      [ring(q, 0.45)],
      [hseg(q, [0, 0], 3), note(addP(mulP(q, 0.5), mulP(u(i.h + 90), 0.4)), 'home radius', 14)],
      [circ(q, lenP(q), 'hint', true)],
      [nudge([0, 0], mulP(t, 0.9), 'S moves')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const e = chain([i.L1, 1.2], [i.h + i.a, 0]).pts[1]!; return dst(p, [i.w * e[1], -i.w * e[0]]) < 0.45; }, hint: () => [note([2.4, -4.0], 'read at home')] },
    { test: (p, i) => { const q = jtHomeQ(i); return dst(p, [-i.w * q[1], i.w * q[0]]) < 0.3; }, hint: () => [note([2.4, -4.0], 'mind the minus')] },
  ],
});

/** The elbow arm at home (book Example 3.2): joint k's axis direction and a point on it; v = −ω × q. sgn flips the drawn positive sense. */
const ET_W: Record<number, V3> = { 2: [-1, 0, 0], 3: [-1, 0, 0], 4: [0, 0, 1], 5: [-1, 0, 0], 6: [0, 1, 0] };
type ETw = { l: number[]; k: number; sgn: number };
const etQ = ({ l, k }: ETw): V3 => (k === 2 ? [0, 0, l[0]!] : k === 3 ? [0, l[1]!, l[0]!] : [0, l[1]! + l[2]!, l[0]!]);
const etW = ({ k, sgn }: ETw): V3 => sc3(ET_W[k]!, sgn);
const etV = (i: ETw): V3 => cl3(sc3(cross(etW(i), etQ(i)), -1));
const etCam = (l: number[]) => cam(8, [0, (l[1]! + l[2]!) / 2, l[0]! / 2], -0.55, 0.42);
/** Radius vector ⟂ w for drawing a curl about w. */
const etPerp = (w: V3): V3 => (Math.abs(w[2]) > 0.5 ? [0.35, 0, 0] : [0, 0, 0.35]);
function etArm(i: ETw, role: El3['role'] = 'given'): El3[] {
  const { l, k } = i, q = etQ(i), w = etW(i);
  return [
    { k: 'arm3', joints: [[0, 0, 0], [0, 0, l[0]!], [0, l[1]!, l[0]!], [0, l[1]! + l[2]!, l[0]!]], role, width: 0.07 },
    { k: 'axis3', point: q, dir: w, length: 3, role: 'accent' },
    { k: 'point3', at: q, role: 'accent', size: 0.08, label: `joint ${k}` },
    ...spin3(ad3(q, sc3(w, 0.45)), w, etPerp(w), 'accent'),
  ];
}
const jtElbow3 = defineProbe<ETw, V3>({
  id: 'kinematics.joint-twists/elbow-twist-3d', concept: 'kinematics.joint-twists', pattern: 'place-point', prompt: 'Place the tip of v for this joint.', difficulty: 4,
  generate: (r) => ({ l: [r.pick([1, 1.5]), r.pick([1, 1.5]), r.pick([1, 1.5])], k: r.int(2, 6), sgn: r.sign() }),
  scene: (i) => { const v = etCam(i.l); return scene3([
    { k: 'floor', size: 6, step: 0.5 }, f3(I4, 'fixed', 'S', 0.6), ...etArm(i),
    hudT(v, -0.7, 0.85, 'v = −ω × q'), hudT(v, 0.55, 0.85, `l₀ = ${i.l[0]}, l₁ = ${i.l[1]}, l₂ = ${i.l[2]}`),
  ], v); },
  widget: () => ({ k: 'point3', start: [0.4, -0.4, 0.4] }),
  live: (_i, p) => (Math.hypot(...p) > 0.1 ? [{ k: 'arrow3', from: [0, 0, 0], to: p, role: 'pred', width: 3 }] : []),
  truth: (i) => etV(i),
  tolerance: 0.25,
  reveal: (i) => { const q = etQ(i), w = etW(i), f = ad3(q, sc3(w, -(q[0] * w[0] + q[1] * w[1] + q[2] * w[2]))); return [
    { k: 'arrow3', from: [0, 0, 0], to: etV(i), role: 'truth', label: 'v', width: 3 },
    { k: 'arrow3', from: q, to: ad3(q, w), role: 'truth', label: 'ω' },
    { k: 'path3', role: 'truth', pts: circle3(f, w, sc3(f, -1)) },
  ]; },
  hints: (i) => {
    const q = etQ(i), w = etW(i), f = ad3(q, sc3(w, -(q[0] * w[0] + q[1] * w[1] + q[2] * w[2]))), v = etV(i), nv = Math.hypot(...v) || 1;
    return [
      [ring3(q, 0.25), nudge3(q, ad3(q, sc3(w, 0.9)), 'ω (right hand)')],
      [{ k: 'segment3', a: f, b: [0, 0, 0], role: 'hint', width: 3 }, note3(sc3(f, 0.5), 'S to axis')],
      [{ k: 'path3', role: 'hint', pts: circle3(f, w, sc3(f, -1)) }],
      [nudge3([0, 0, 0], sc3(v, 0.8 / nv), 'S moves')],
    ];
  },
  misconceptions: [
    { test: (p, i) => d3(p, sc3(etV(i), -1)) < 0.25, hint: (i) => [hudT(etCam(i.l), 0, -0.8, 'mind the minus', 'hint')] },
    { test: (p, i) => d3(p, etQ(i)) < 0.25, hint: (i) => [hudT(etCam(i.l), 0, -0.8, 'v ⊥ ω and q', 'hint')] },
  ],
});

/** Read ω off the curl: which arrow is the joint's ω? Distractors: the opposite sense and a wrong axis. */
const AX3: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const jtOmega3 = defineProbe<ETw & { opts: V3[]; answer: number }, number>({
  id: 'kinematics.joint-twists/axis-omega-3d', concept: 'kinematics.joint-twists', pattern: 'pick-picture', prompt: 'Which arrow is this joint’s ω?', difficulty: 3,
  generate: (r) => {
    const l = [r.pick([1, 1.5]), r.pick([1, 1.5]), r.pick([1, 1.5])], k = r.int(2, 6), sgn = r.sign();
    const w = sc3(ET_W[k]!, sgn), other = r.pick(AX3.filter((a) => Math.abs(a[0] * w[0] + a[1] * w[1] + a[2] * w[2]) < 0.5));
    const sh = shuffled<V3>(r, w, [sc3(w, -1), other, sc3(other, -1)]);
    return { l, k, sgn, opts: sh.options.map(cl3), answer: sh.answer };
  },
  scene: (i) => { const v = etCam(i.l); return scene3([{ k: 'floor', size: 6, step: 0.5 }, f3(I4, 'fixed', 'S', 0.6), ...etArm(i), hudT(v, -0.7, 0.85, 'positive turn shown')], v); },
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => scene3([
    { k: 'floor', size: 6, step: 0.5 }, f3(I4, 'fixed', 'S', 0.6),
    { k: 'arm3', joints: [[0, 0, 0], [0, 0, i.l[0]!], [0, i.l[1]!, i.l[0]!], [0, i.l[1]! + i.l[2]!, i.l[0]!]], role: 'fixed', width: 0.07 },
    { k: 'arrow3', from: etQ(i), to: ad3(etQ(i), sc3(o, 1.1)), role: 'accent', label: 'ω' },
  ], etCam(i.l))) }),
  truth: (i) => i.answer,
  reveal: (i) => [{ k: 'arrow3', from: etQ(i), to: ad3(etQ(i), sc3(etW(i), 1.1)), role: 'truth', label: 'ω' }],
  hints: (i) => {
    const q = etQ(i), w = etW(i);
    return [
      [ring3(q, 0.3)],
      [note3(ad3(q, [0, 0, 0.9]), 'curl your fingers')],
      [{ k: 'segment3', a: ad3(q, sc3(w, -1.2)), b: ad3(q, sc3(w, 1.2)), role: 'hint', width: 4 }],
      [note3(ad3(q, sc3(w, 1.5)), 'thumb side')],
    ];
  },
  misconceptions: [{ test: (p, i) => d3(i.opts[p]!, sc3(etW(i), -1)) < 1e-6, hint: (i) => [note3(ad3(etQ(i), [0, 0, 1.3]), 'right-hand rule')] }],
});
P.push(jtV, jtSlide, jtSame, jtHome, jtElbow3, jtOmega3);

// ═════════════ 10. single joint motion ═════════════
const SJ_L = [2, 1.5, 1];
const sjmLast = defineProbe<{ q: number[]; dq: number }, Pose2>({
  id: 'kinematics.single-joint-motion/last-joint', concept: 'kinematics.single-joint-motion', pattern: 'place-frame', prompt: 'Only the last joint turns. Tool frame?', difficulty: 2,
  generate: (r) => ({ q: [r.int(2, 7) * 10, -r.int(3, 6) * 10, r.sign() * r.int(2, 5) * 10], dq: r.sign() * r.pick([45, 90]) }),
  scene: ({ q, dq }) => {
    const c = chain(SJ_L, q), c2 = chain(SJ_L, [q[0]!, q[1]!, q[2]! + dq]);
    return scene2(viewOf([...c.pts, c2.tip], 1.6, 8, 6), grid(1, 1), arm(c.pts), fr(poseAt(c), 'given', 'T', 0.6),
      ...curl(c.pts[2]!, 0.5, c.head - 60, c.head - 60 + dq, 'accent', sdg(dq)));
  },
  widget: ({ q }) => ({ k: 'frame', start: poseAt(chain(SJ_L, q)), snap: { pos: 0.1, ang: 5 * D } }),
  truth: ({ q, dq }) => poseAt(chain(SJ_L, [q[0]!, q[1]!, q[2]! + dq])),
  tolerance: 0.3,
  reveal: ({ q, dq }) => { const c = chain(SJ_L, [q[0]!, q[1]!, q[2]! + dq]); return [arm(c.pts, 'truth', { opacity: 0.5 }), truthFrame(poseAt(c), 'T')]; },
  hints: ({ q, dq }) => {
    const c = chain(SJ_L, q), j = c.pts[2]!;
    return [
      [ring(j, 0.45)],
      [...curl(j, 1.3, c.head, c.head + dq, 'hint', 'tip swings')],
      [circ(j, SJ_L[2]!, 'hint', true)],
      [fr(poseAt(chain(SJ_L, [q[0]!, q[1]!, q[2]! + dq / 2])), 'hint', 'halfway', 0.5)],
    ];
  },
  misconceptions: [
    { test: (p, { q, dq }) => { const t = chain(SJ_L, [q[0]! + dq, q[1]!, q[2]!]).tip; return Math.hypot(p.x - t[0], p.y - t[1]) < 0.3; }, hint: ({ q }) => [note(addP(chain(SJ_L, q).pts[0]!, [0, -0.9]), 'not joint 1')] },
    { test: (p, { q }) => { const t = chain(SJ_L, q).tip; return Math.hypot(p.x - t[0], p.y - t[1]) < 0.3; }, hint: ({ q }) => [note(addP(chain(SJ_L, q).tip, [0, 0.9]), 'the tip moves')] },
  ],
});

type PathCard = 'base' | 'elbow' | 'line' | 'full';
const SP_L = [2, 1.5];
const pathEls = (m: PathCard, q: readonly number[], dq: number, role: Role = 'accent'): El2[] => {
  const c = chain(SP_L, q), tip = c.tip, e = c.pts[1]!, R = lenP(tip), a = angOf(tip);
  const P = (pts: V2[]): El2[] => [{ k: 'polyline', pts, role, width: 3 }, pt(pts[pts.length - 1]!, role, undefined, 6)];
  if (m === 'base') return P(arcPts([0, 0], R, a, a + dq, 16));
  if (m === 'elbow') { const ae = angOf(subP(tip, e)); return P(arcPts(e, SP_L[1]!, ae, ae + dq, 16)); }
  if (m === 'line') return P([tip, rotP(tip, dq)]);
  return P(arcPts([0, 0], SP_L[0]! + SP_L[1]!, a, a + dq, 16));
};
const sjmPath = defineProbe<{ q: number[]; dq: number; opts: PathCard[]; answer: number }, number>({
  id: 'kinematics.single-joint-motion/joint1-path', concept: 'kinematics.single-joint-motion', pattern: 'pick-picture', prompt: 'Only joint 1 turns. Which tip path?', difficulty: 2,
  generate: (r) => { const s = shuffled<PathCard>(r, 'base', ['elbow', 'line', 'full']); return { q: [r.pick([0, 20, 40]), r.sign() * r.pick([70, 90, 110])], dq: r.sign() * r.pick([60, 90, 120]), opts: s.options, answer: s.answer }; },
  scene: ({ q, dq }) => { const c = chain(SP_L, q); return scene2([-4, -4, 4, 4], grid(1, 1), arm(c.pts), ...curl([0, 0], 0.8, q[0]! + 10, q[0]! + 10 + dq, 'accent', `joint 1 ${sdg(dq)}`), pt(c.tip, 'accent', 'tip', 6)); },
  widget: ({ q, dq, opts }) => ({ k: 'choice', options: opts.map((m) => card([-4, -4, 4, 4], arm(chain(SP_L, q).pts, 'fixed', { opacity: 0.6 }), ...pathEls(m, q, dq))) }),
  truth: ({ answer }) => answer,
  reveal: ({ q, dq }) => [...pathEls('base', q, dq, 'truth'), arm(chain(SP_L, [q[0]! + dq, q[1]!]).pts, 'truth', { opacity: 0.5 })],
  hints: ({ q, dq }) => { const t = chain(SP_L, q).tip; return [[ring([0, 0], 0.5)], [note([-2.5, -3.3], 'whole arm rigid')], [seg([0, 0], t, 'hint', 2.5, true), note(mulP(t, 0.5), 'radius stays', 14)], [{ k: 'polyline', pts: arcPts([0, 0], lenP(t), angOf(t), angOf(t) + Math.sign(dq) * 15, 4), role: 'hint', width: 3 }]]; },
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'elbow', hint: () => [note([2.2, -3.3], 'about joint 1')] }],
});

const sjmChord = defineProbe<{ R: number; phi: number; a: number }, number>({
  id: 'kinematics.single-joint-motion/tip-distance', concept: 'kinematics.single-joint-motion', pattern: 'set-value', prompt: 'How far does the tip move, straight?', difficulty: 3,
  generate: (r) => ({ R: r.pick([2, 2.5, 3]), phi: r.pick([60, 90, 120, 180]), a: r.pick([-60, -30, 0]) }),
  scene: ({ R, phi, a }) => {
    const J: V2 = [0, 0], tip = mulP(u(a), R);
    return scene2([-4.2, -4, 4.2, 4], grid(1, 1), arm([[-2.8, -2.2], J, tip]), axisSym([0.02, -0.03], true, 'accent', 16),
      txt(addP(mulP(tip, 0.5), mulP(u(a - 90), 0.4)), `R = ${R}`, 'given', 18), ...curl(J, 0.8, a + 10, a + 10 + phi, 'accent', `turns ${phi}°`));
  },
  widget: () => ({ k: 'value', min: 0, max: 6.5, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ R, phi }) => 2 * R * Math.sin((phi * D) / 2),
  tolerance: 0.1,
  reveal: ({ R, phi, a }) => { const t0 = mulP(u(a), R), t1 = mulP(u(a + phi), R); return [seg(t0, t1, 'truth', 3), pt(t1, 'truth', undefined, 7), truthText(addP(mulP(addP(t0, t1), 0.5), mulP(unitP(addP(t0, t1)), 0.6)), n(2 * R * Math.sin((phi * D) / 2)), 18)]; },
  hints: ({ R, phi, a }) => {
    const t0 = mulP(u(a), R), t1 = mulP(u(a + phi), R), m = mulP(addP(t0, t1), 0.5);
    return [
      [ring(t0, 0.4)],
      [{ k: 'polyline', pts: arcPts([0, 0], R, a, a + phi, 16), role: 'hint', width: 3 }, note(mulP(u(a + phi / 2), R + 0.45), 'tip path', 14)],
      [note([-2.6, 3.4], `arc = ${n((R * phi * Math.PI) / 180, 1)}, chord less`)],
      [hseg([0, 0], m, 3), note(mulP(m, 0.5), 'φ/2', 14), seg(t0, m, 'hint', 2, true)],
    ];
  },
  misconceptions: [
    { test: (v, { R, phi }) => Math.abs(v - (R * phi * Math.PI) / 180) < 0.1, hint: () => [note([2.4, -3.5], 'straight, not arc')] },
    { test: (v, { R, phi }) => phi !== 60 && Math.abs(v - R) < 0.1, hint: () => [note([2.4, -3.5], 'only at 60°')] },
  ],
});
P.push(sjmLast, sjmPath, sjmChord);

// ═════════════ 11. moved joint axis ═════════════
const mjaAxis = defineProbe<{ l0: number; dq: number }, V3>({
  id: 'kinematics.moved-joint-axis/axis-tip-3d', concept: 'kinematics.moved-joint-axis', pattern: 'place-point', prompt: 'Joint 1 turns. Where is ω₂’s tip now?', difficulty: 3,
  generate: (r) => ({ l0: r.pick([1, 1.2]), dq: r.pick([90, -90, 180, 45, -45, 135]) }),
  scene: ({ l0, dq }) => {
    const sh: V3 = [0, 0, l0], v = cam(6, [0, 0.3, 0.6], -0.5, 0.5);
    const arcp = circle3([0, 0, 0.15], [0, 0, 1], [0.7, 0, 0], 0, dq * 0.85, 12);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, { k: 'axis3', point: [0, 0, 0.5], dir: [0, 0, 1], length: 3, role: 'fixed' },
      { k: 'arm3', joints: [[0, 0, 0], sh, [0, 1.4, l0], [0, 2.4, l0]], role: 'given', width: 0.07 },
      { k: 'arrow3', from: sh, to: ad3(sh, [1, 0, 0]), role: 'accent', label: 'ω₂' },
      { k: 'path3', pts: arcp, role: 'accent' }, { k: 'arrow3', from: arcp[arcp.length - 2]!, to: circle3([0, 0, 0.15], [0, 0, 1], [0.7, 0, 0], dq, dq, 1)[0]!, role: 'accent' },
      hudT(v, -0.7, 0.85, `joint 1 turns ${sdg(dq)}`, 'accent'), t3([0, 0, 2.1], 'joint 1 axis', 'fixed'),
    ], v);
  },
  widget: ({ l0 }) => ({ k: 'point3', start: [1, 0, l0] }),
  truth: ({ l0, dq }) => cl3([Math.cos(dq * D), Math.sin(dq * D), l0]),
  tolerance: 0.25,
  reveal: ({ l0, dq }) => [{ k: 'arrow3', from: [0, 0, l0], to: cl3([Math.cos(dq * D), Math.sin(dq * D), l0]), role: 'truth', label: 'ω₂′' }, { k: 'arm3', joints: [[0, 0, 0], [0, 0, l0], cl3([-1.4 * Math.sin(dq * D), 1.4 * Math.cos(dq * D), l0])], role: 'truth', width: 0.05 }],
  hints: ({ l0, dq }) => [
    [ring3([1, 0, l0], 0.2)],
    [nudge3([1, 0, l0], [1, Math.sign(Math.sin(dq * D)) || 1, l0].map((x, i) => (i === 1 ? x * 0.7 : x)) as unknown as V3, dq > 0 ? 'counter-clockwise' : 'clockwise')],
    [{ k: 'path3', role: 'hint', pts: circle3([0, 0, l0], [0, 0, 1], [1, 0, 0]) }],
    [{ k: 'path3', role: 'hint', pts: circle3([0, 0, l0], [0, 0, 1], [1, 0, 0], 0, dq / 2, 8) }, note3(cl3([Math.cos((dq / 2) * D), Math.sin((dq / 2) * D), l0 + 0.3]), 'halfway')],
  ],
  misconceptions: [
    { test: (p, { l0 }) => d3(p, [1, 0, l0]) < 0.25, hint: ({ l0 }) => [note3([0, 0, l0 + 1.2], 'joint 1 carries it')] },
    { test: (p, { l0, dq }) => Math.abs(dq) !== 180 && d3(p, [Math.cos(dq * D), -Math.sin(dq * D), l0]) < 0.25, hint: ({ l0 }) => [note3([0, 0, l0 + 1.2], 'other turn direction')] },
  ],
});

const MJ_L = [1.6, 1.4, 1.2, 1.0];
const qText = (q: readonly number[]) => `θ = (${q.map((x) => (x === 0 ? '0' : dg(x))).join(', ')})`;
const mjaWhich = defineProbe<{ q: number[]; k: number }, number[]>({
  id: 'kinematics.moved-joint-axis/who-moved-it', concept: 'kinematics.moved-joint-axis', pattern: 'pick-picture', prompt: 'Pick every joint that moved this axis.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const k = r.int(3, 4), q = MJ_L.map(() => (r() < 0.45 ? 0 : r.sign() * r.int(3, 6) * 10));
      if (q[0] === 0 && q.slice(1).every((x) => x === 0)) continue;
      if (q.slice(0, k - 1).some((x) => x !== 0) && q.slice(0, k - 1).some((x) => x === 0) === (r() < 0.7)) return { q, k };
    }
  },
  scene: ({ q, k }) => {
    const c = chain(MJ_L, q), v = viewOf([...c.pts, ...chain(MJ_L, [0, 0, 0, 0]).pts], 1.3, 8, 6);
    return scene2(v, ghostArm(chain(MJ_L, [0, 0, 0, 0]).pts, 0.25), arm(c.pts), circ(c.pts[k - 1]!, 0.35, 'accent'), txt(addP(c.pts[k - 1]!, [0.2, 0.75]), `axis ${k}`, 'accent', 16),
      txt([v[0] + 2.8, v[3] - 0.5], qText(q), 'accent', 18), txt([v[2] - 1.0, v[1] + 0.5], 'home', 'fixed', 14));
  },
  widget: ({ q }) => {
    const c = chain(MJ_L, q), v = viewOf(c.pts, 1.0, 5, 4);
    return { k: 'pick', options: [1, 2, 3, 4].map((i) => card(v, arm(c.pts, 'fixed', { opacity: 0.5 }), circ(c.pts[i - 1]!, 0.35, 'accent'), txt([v[0] + 1.1, v[3] - 0.45], `joint ${i}`, 'accent', 20))) };
  },
  truth: ({ q, k }) => q.slice(0, k - 1).map((x, i) => (x !== 0 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ q, k }) => { const c = chain(MJ_L, q); return q.slice(0, k - 1).map((x, i) => (x !== 0 ? circ(c.pts[i]!, 0.45, 'truth') : null)).filter((e): e is El2 => !!e); },
  hints: ({ q, k }) => {
    const c = chain(MJ_L, q), v = viewOf([...c.pts, ...chain(MJ_L, [0, 0, 0, 0]).pts], 1.3, 8, 6);
    return [
      [ring(c.pts[k - 1]!, 0.55)],
      [note([v[0] + 2.0, v[1] + 0.9], 'only inner joints')],
      c.pts.slice(0, k - 1).map((p) => ring(p, 0.4)),
      [note([v[0] + 2.0, v[1] + 0.4], 'θ = 0: no motion')],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p.includes(k - 1) || p.some((i) => i >= k), hint: ({ q }) => { const v = viewOf(chain(MJ_L, q).pts, 1.3, 8, 6); return [note([v[2] - 2.0, v[1] + 0.9], 'outer joints ride')]; } },
    { test: (p, { q }) => p.some((i) => q[i] === 0), hint: ({ q }) => { const v = viewOf(chain(MJ_L, q).pts, 1.3, 8, 6); return [note([v[2] - 2.0, v[1] + 0.4], 'θ = 0 moved nothing')]; } },
  ],
});

/** Turning joint k about its MOVED axis = undo the joints that moved it, turn k about its home axis, redo them (right-most factor acts first). */
const MO_L = [2, 1.6, 1.2];
type MoI = { moved: number[]; k: number; shown: number[] };
const moQ = (moved: number[]) => [moved.includes(1) ? 50 : 0, moved.includes(2) ? -40 : 0, 0];
const moTiles = ({ moved, k }: MoI) => [...moved.map((j) => `undo joint ${j}`), `turn joint ${k}`, ...[...moved].reverse().map((j) => `redo joint ${j}`)];
const moFactors = ({ moved, k }: MoI) => {
  const f = (j: number, s = '') => `e^(${s}ξ̂${SUBS[j - 1]}θ${SUBS[j - 1]})`;
  return [...moved.map((j) => f(j)), f(k), ...[...moved].reverse().map((j) => f(j, '−'))];
};
const MO_FX = 2.1, MO_FW = 1.0;
const mjaOrder = defineProbe<MoI, number[]>({
  id: 'kinematics.moved-joint-axis/conjugation-steps', concept: 'kinematics.moved-joint-axis', pattern: 'order-steps', prompt: 'Order the steps that turn the moved axis.', difficulty: 3,
  generate: (r) => { const moved = r.pick([[1], [1], [2], [1, 2], [1, 2]]), k = moved.includes(2) ? 3 : r.pick(moved[0] === 1 ? [2, 3] : [3]); return { moved, k, shown: scramble(r, moved.length * 2 + 1) }; },
  scene: (i) => {
    const c = chain(MO_L, moQ(i.moved)), h = chain(MO_L, [0, 0, 0]), f = moFactors(i);
    return scene2([-1.2, -2.9, 5.4, 4.2], ghostArm(h.pts, 0.3), arm(c.pts), circ(h.pts[i.k - 1]!, 0.3, 'fixed'), circ(c.pts[i.k - 1]!, 0.3, 'accent'), txt(addP(c.pts[i.k - 1]!, [0.7, -0.55]), `axis ${i.k} moved`, 'accent', 15),
      ...i.moved.flatMap((j) => curl(c.pts[j - 1]!, 0.6, 5 + moQ(i.moved).slice(0, j - 1).reduce((a, b) => a + b, 0), 45 + moQ(i.moved).slice(0, j - 1).reduce((a, b) => a + b, 0), 'given', `joint ${j}`)),
      ...f.map((t, m) => txt([MO_FX + (m - (f.length - 1) / 2) * MO_FW, -1.6], t, 'given', 18)));
  },
  widget: (i) => { const tiles = moTiles(i); return { k: 'order', tiles: i.shown.map((x) => tiles[x]!) }; },
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!),
  reveal: (i) => {
    const q = moQ(i.moved), turned = [0, 0, 0], after = [...q];
    turned[i.k - 1] = 30; after[i.k - 1] = q[i.k - 1]! + 30;
    return [arm(chain(MO_L, turned).pts, 'fixed', { opacity: 0.45 }), txt(addP(chain(MO_L, turned).tip, [0.2, -0.45]), 'turned at home', 'fixed', 13),
      arm(chain(MO_L, after).pts, 'truth', { opacity: 0.7 }), truthText([2.1, 3.7], 'undo → turn → redo', 18)];
  },
  hints: (i) => {
    const n2 = moFactors(i).length, right = MO_FX + ((n2 - 1) / 2) * MO_FW;
    return [[box([MO_FX, -1.6], n2 * MO_FW + 0.4, 0.75)], [note([MO_FX, -2.2], 'rightmost acts first', 15)], [ring([right, -1.6], 0.42)], [note([MO_FX, -2.65], 'first: undo', 15)]];
  },
  misconceptions: [{ test: (p, { shown, moved }) => shown[p[0]!]! >= moved.length, hint: () => [note([2.1, 3.1], 'axis homes first')] }],
});
P.push(mjaAxis, mjaWhich, mjaOrder);

// ═════════════ 12. product of exponentials ═════════════
const PO_L = [2.2, 1.6];
/** Tool pose after turning about fixed points in the given order (space-fixed composition). */
const turnPose = (p: Pose2, steps: readonly [V2, number][]): Pose2 => steps.reduce((acc, [c, a]) => { const q = rotP([acc.x, acc.y], a, c); return { t: acc.t + a * D, x: q[0], y: q[1] }; }, p);
const poePlace = defineProbe<{ q: number[] }, Pose2>({
  id: 'kinematics.poe-formula/place-tool', concept: 'kinematics.poe-formula', pattern: 'place-frame', prompt: 'Both joints turn. Where is g_st(θ)?', difficulty: 3,
  generate: (r) => ({ q: [r.pick([30, 60, 90, 120]), r.pick([-90, -60, -45, 45, 60, 90])] }),
  scene: ({ q }) => scene2([-4.4, -2.8, 4.4, 4.4], grid(1, 1), ghostArm(chain(PO_L, [0, 0]).pts, 0.4), fr(pose([3.8, 0], 0), 'given', 'g_st(0)', 0.6),
    axisSym([0.02, -0.03], true, 'accent', 18), axisSym([2.22, -0.03], true, 'accent', 18), txt([0, -0.7], 'ξ₁', 'accent', 16), txt([2.2, -0.7], 'ξ₂', 'accent', 16),
    ...angleText([-2.9, 3.8], q)),
  widget: () => ({ k: 'frame', start: pose([3.8, 0], 0), snap: { pos: 0.1, ang: 5 * D } }),
  truth: ({ q }) => poseAt(chain(PO_L, q)),
  tolerance: 0.3,
  reveal: ({ q }) => [arm(chain(PO_L, q).pts, 'truth', { opacity: 0.5 }), truthFrame(poseAt(chain(PO_L, q)), 'g_st(θ)')],
  hints: ({ q }) => {
    const mid = turnPose(pose([3.8, 0], 0), [[[2.2, 0], q[1]!]]);
    return [
      [ring([3.8, 0], 0.5)],
      [note([0.5, -1.6], 'rightmost first: ξ₂')],
      [fr(mid, 'hint', 'after ξ₂', 0.6)],
      [...curl([0, 0], Math.hypot(mid.x, mid.y), angOf([mid.x, mid.y]), angOf([mid.x, mid.y]) + q[0]! * 0.6, 'hint', 'then ξ₁')],
    ];
  },
  misconceptions: [{
    test: (p, { q }) => { const w = turnPose(pose([3.8, 0], 0), [[[0, 0], q[0]!], [[2.2, 0], q[1]!]]), t = poseAt(chain(PO_L, q)); return Math.hypot(w.x - t.x, w.y - t.y) > 0.4 && Math.hypot(p.x - w.x, p.y - w.y) < 0.3; },
    hint: () => [note([0.5, -2.2], 'ξ₂ before ξ₁ acts')],
  }],
});

const poeOrder = defineProbe<{ m: number; shown: number[] }, number[]>({
  id: 'kinematics.poe-formula/order-factors', concept: 'kinematics.poe-formula', pattern: 'order-steps', prompt: 'Order the factors of g_st(θ).', difficulty: 2,
  generate: (r) => { const m = r.int(2, 3); return { m, shown: scramble(r, m + 1) }; },
  scene: ({ m }) => {
    const L = m === 2 ? [2.2, 1.6] : [1.8, 1.4, 1.0], c = chain(L, L.map(() => 0));
    return scene2([-1.2, -2.2, 5.6, 2.6], arm(c.pts), fr(poseAt(c), 'given', 'g_st(0)', 0.6),
      ...c.pts.slice(0, m).map((p, i) => txt(addP(p, [0, 0.65]), `ξ${SUBS[i]}`, 'accent', 18)), txt([2.2, -1.4], `g_st(θ) = ${Array(m + 1).fill('?').join(' · ')}`, 'accent', 22), txt([-0.6, -0.65], 'base', 'fixed', 14));
  },
  widget: ({ m, shown }) => { const tiles = [...Array.from({ length: m }, (_, i) => `e^(ξ̂${SUBS[i]}θ${SUBS[i]})`), 'g_st(0)']; return { k: 'order', tiles: shown.map((x) => tiles[x]!) }; },
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!),
  reveal: ({ m }) => [truthText([2.2, 2.1], m === 2 ? 'e^(ξ̂₁θ₁) e^(ξ̂₂θ₂) g_st(0)' : 'e^(ξ̂₁θ₁) e^(ξ̂₂θ₂) e^(ξ̂₃θ₃) g_st(0)', 20)],
  hints: () => [[ring([0, 0], 0.5)], [nudge([0, 1.3], [2.5, 1.3], 'base → tip')], [note([4.2, -1.9], 'g_st(0) last')], [note([0.6, -1.9], 'e^(ξ̂₁θ₁) first')]],
  misconceptions: [{ test: (p, { shown, m }) => shown[p[0]!] === m, hint: () => [note([2.2, 2.1], 'home pose last')] }],
});

/** Only θ₂ turns: e^(ξ̂₂θ₂) swings links 2 and 3 about q₂ = (L₁, 0), not about the base. */
const poeX = defineProbe<{ L: number[]; phi: number }, number>({
  id: 'kinematics.poe-formula/tool-x', concept: 'kinematics.poe-formula', pattern: 'set-value', prompt: 'Only θ₂ turns. Where is the tool’s x?', difficulty: 3,
  generate: (r) => { let L: number[]; do L = [r.pick([1.5, 2, 2.5]), r.pick([1, 1.5, 2]), r.pick([0.5, 1])]; while (L.reduce((s, x) => s + x, 0) > 5.5); return { L, phi: r.pick([30, 45, 60, 90, 120, 135, 150]) }; },
  scene: ({ L, phi }) => {
    const c = chain(L, [0, 0, 0]), R = L.reduce((s, x) => s + x, 0), q2: V2 = [L[0]!, 0];
    return scene2([-6.8, -2.2, 6.8, 6.3], { k: 'numberline', from: -6, to: 6, step: 1, role: 'fixed' }, arm(c.pts, 'given', { opacity: 0.5 }), fr(pose([R, 0], 0), 'given', 'g_st(0)', 0.6),
      txt(addP(q2, [0, -0.75]), 'q₂', 'accent', 16),
      txt([-3.6, 5.5], `θ = (0, ${phi}°, 0)`, 'accent', 22), txt([-3.6, 4.7], `L = ${L.join(', ')}`, 'given', 16), ...curl(q2, 0.8, 10, phi, 'accent', `${phi}°`));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.1, start: -5, display: 'numberline' }),
  truth: ({ L, phi }) => cl(chain(L, [0, phi, 0]).tip[0]),
  tolerance: 0.15,
  reveal: ({ L, phi }) => { const c = chain(L, [0, phi, 0]); return [arm(c.pts, 'truth'), seg(c.tip, [c.tip[0], 0], 'truth', 2, true), truthPoint([c.tip[0], 0], n(c.tip[0])), circ([L[0]!, 0], L[1]! + L[2]!, 'truth', true)]; },
  hints: ({ L, phi }) => {
    const q2: V2 = [L[0]!, 0], r2 = L[1]! + L[2]!;
    return [
      [ring(q2, 0.5)],
      [...curl(q2, 1.4, 0, phi, 'hint', 'links 2, 3 swing')],
      [circ(q2, r2, 'hint', true)],
      [seg(q2, addP(q2, mulP(u(phi), r2)), 'hint', 2.5, true), note(addP(q2, mulP(u(phi), r2 + 0.45)), 'tool here', 14)],
    ];
  },
  misconceptions: [
    { test: (v, { L, phi }) => Math.abs(v - L.reduce((s, x) => s + x, 0) * Math.cos(phi * D)) < 0.15, hint: () => [note([3.6, 5.5], 'turns about joint 2')] },
    { test: (v, { L, phi }) => Math.abs(v - L[0]! - (L[1]! + L[2]!) * Math.sin(phi * D)) < 0.15 && Math.abs(Math.sin(phi * D) - Math.cos(phi * D)) > 0.1, hint: () => [note([3.6, 5.5], 'x uses cos')] },
  ],
});
P.push(poePlace, poeOrder, poeX);

// ═════════════ 13. PoE order independence ═════════════
const OI_L = [2.2, 1.6];
/** A two-step movie: one joint already turned, the other turns next. first = 2: joint 1 then turns everything about the base;
 *  first = 1: joint 2 then turns about its CARRIED axis (the elbow where it is now). Either way the end is e^(ξ̂₁θ₁)e^(ξ̂₂θ₂)g_st(0). */
const oiMid = (a: number, b: number, first: number) => chain(OI_L, first === 2 ? [0, b] : [a, 0]);
const poiMovie = defineProbe<{ a: number; b: number; first: number }, Pose2>({
  id: 'kinematics.poe-order-independence/movie-b', concept: 'kinematics.poe-order-independence', pattern: 'place-frame', prompt: 'Joint 2 moved first. Now joint 1: tool?', difficulty: 3,
  promptFor: ({ first }) => (first === 2 ? 'Joint 2 moved first. Now joint 1: tool?' : 'Joint 1 moved first. Now joint 2: tool?'),
  generate: (r) => ({ a: r.pick([-45, 30, 60, 90, 120]), b: r.pick([-90, -60, -45, 45, 60, 90]), first: r.pick([1, 2]) }),
  scene: ({ a, b, first }) => {
    const mid = oiMid(a, b, first), e = mid.pts[1]!;
    return scene2([-4.6, -4.4, 4.6, 4.9], grid(1, 1), ghostArm(chain(OI_L, [0, 0]).pts, 0.2), arm(mid.pts), fr(poseAt(mid), 'given', 'T', 0.6),
      txt([-2.4, 3.9], first === 2 ? `done: θ₂ = ${dg(b)}` : `done: θ₁ = ${dg(a)}`, 'given', 18), txt([-2.4, 3.3], first === 2 ? `next: θ₁ = ${dg(a)}` : `next: θ₂ = ${dg(b)}`, 'accent', 18),
      ...(first === 2 ? curl([0, 0], 0.8, 10, 10 + a, 'accent') : curl(e, 0.7, a + 10, a + 10 + b, 'accent')));
  },
  widget: () => ({ k: 'frame', start: pose([-3.2, -3.4], 0), snap: { pos: 0.1, ang: 5 * D } }),
  truth: ({ a, b }) => poseAt(chain(OI_L, [a, b])),
  tolerance: 0.3,
  reveal: ({ a, b, first }) => [arm(oiMid(a, b, 3 - first).pts, 'fixed', { opacity: 0.35 }), arm(chain(OI_L, [a, b]).pts, 'truth', { opacity: 0.5 }), truthFrame(poseAt(chain(OI_L, [a, b])), 'T'),
    truthText([2.4, -3.9], first === 2 ? 'same as 1 then 2' : 'same as 2 then 1', 16)],
  hints: ({ a, b, first }) => {
    const mid = oiMid(a, b, first), e = mid.pts[1]!;
    return first === 2 ? [
      [ring([0, 0], 0.5)],
      [...curl([0, 0], 1.4, 0, a, 'hint', 'all turn')],
      [circ([0, 0], lenP(mid.tip), 'hint', true)],
      [fr(poseAt(chain(OI_L, [a / 2, b])), 'hint', 'halfway', 0.5)],
    ] : [
      [ring(e, 0.45)],
      [...curl(e, 1.0, a, a + b, 'hint', 'link 2 turns')],
      [circ(e, OI_L[1]!, 'hint', true)],
      [fr(poseAt(chain(OI_L, [a, b / 2])), 'hint', 'halfway', 0.5)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, first }) => { const t = poseAt(chain(OI_L, [a, b])); return first === 2 && Math.hypot(p.x - t.x, p.y - t.y) < 0.3 && adiff(p.t / D, b) < 10 && adiff(a + b, b) > 10; }, hint: () => [note([2.4, -3.4], 'frame turns too')] },
    { test: (p, { a, b, first }) => { if (first !== 1) return false; const w = turnPose(poseAt(chain(OI_L, [a, 0])), [[[OI_L[0]!, 0], b]]); return Math.hypot(p.x - w.x, p.y - w.y) < 0.3; }, hint: () => [note([2.4, -3.4], 'axis 2 was carried')] },
  ],
});

type OrdCard = 'ok' | 'space' | 'swap' | 'flip';
const OT_L = [2, 1.5];
const ordPose = (m: OrdCard, a: number, b: number): Pose2 => {
  if (m === 'ok') return poseAt(chain(OT_L, [a, b]));
  if (m === 'space') return turnPose(pose([3.5, 0], 0), [[[0, 0], a], [[2, 0], b]]);
  if (m === 'swap') return poseAt(chain(OT_L, [b, a]));
  return poseAt(chain(OT_L, [a, -b]));
};
const poiTogether = defineProbe<{ a: number; b: number; opts: OrdCard[]; answer: number }, number>({
  id: 'kinematics.poe-order-independence/any-order', concept: 'kinematics.poe-order-independence', pattern: 'pick-picture', prompt: 'Joint 2 first, then joint 1. Final tool?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.pick([-60, -30, 30, 45, 60, 90, 120, 150]), b = r.pick([-120, -90, -60, 60, 90, 120]);
      const ps = (['ok', 'space', 'swap', 'flip'] as OrdCard[]).map((m) => ordPose(m, a, b));
      if (Math.hypot(ps[1]!.x, ps[1]!.y) > 3.3) continue; // the 'turned about home axes' card must stay within the arm's reach
      if (ps.every((p, i) => ps.every((q, k) => k <= i || Math.hypot(p.x - q.x, p.y - q.y) > 0.7))) { const s = shuffled<OrdCard>(r, 'ok', ['space', 'swap', 'flip']); return { a, b, opts: s.options, answer: s.answer }; }
    }
  },
  scene: ({ a, b }) => scene2([-4, -4, 4, 4], grid(1, 1), arm(chain(OT_L, [0, 0]).pts), fr(pose([3.5, 0], 0), 'given', 'T', 0.6),
    ...curl([2, 0], 0.55, 20, 20 + b, 'accent', `① θ₂ = ${dg(b)}`), ...curl([0, 0], 0.85, 15, 15 + a, 'accent', `② θ₁ = ${dg(a)}`)),
  widget: ({ a, b, opts }) => ({ k: 'choice', options: opts.map((m) => card([-4, -4, 4, 4], grid(1), ghostArm(chain(OT_L, [0, 0]).pts, 0.3), fr(ordPose(m, a, b), 'accent', undefined, 0.8))) }),
  truth: ({ answer }) => answer,
  reveal: ({ a, b }) => [arm(chain(OT_L, [a, b]).pts, 'truth', { opacity: 0.6 }), truthFrame(ordPose('ok', a, b), 'T')],
  hints: ({ b }) => [
    [ring([2, 0], 0.5)],
    [note([-2, -3.3], 'axis 2 rides along')],
    [note([-2, -3.7], 'same as together')],
    [arm(chain(OT_L, [0, b]).pts, 'hint', { opacity: 0.6 })],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'space', hint: () => [note([2, -3.3], 'joint 2 moved too')] }],
});

const OP_L = [1.8, 1.4, 1.0];
const poiTip = defineProbe<{ q: number[]; ord: number[] }, V2>({
  id: 'kinematics.poe-order-independence/tip-any-order', concept: 'kinematics.poe-order-independence', pattern: 'place-point', prompt: 'Joints move in this order. Where’s the tip?', difficulty: 3,
  generate: (r) => {
    let ord: number[]; do ord = r.shuffle([1, 2, 3]); while (ord[0] === 1 && ord[1] === 2);
    return { q: [r.pick([30, 60, 90, 120]), r.sign() * r.pick([45, 60, 90]), r.sign() * r.pick([45, 90])], ord };
  },
  scene: ({ q, ord }) => {
    const h = chain(OP_L, [0, 0, 0]);
    return scene2([-4.4, -2.6, 4.4, 4.6], grid(1, 1), arm(h.pts, 'given', { opacity: 0.6 }),
      ...ord.flatMap((j, s) => curl(h.pts[j - 1]!, 0.45 + s * 0.12, 15, 15 + q[j - 1]!, 'accent')),
      txt([-2.3, 4.1], `order: ${ord.join(', ')}`, 'accent', 20), ...q.map((x, i) => txt([-2.3, 3.4 - i * 0.55], `θ${SUBS[i]} = ${dg(x)}`, 'given', 16)));
  },
  widget: () => ({ k: 'point', start: [4.2, 0], snap: 0.1 }),
  truth: ({ q }) => chain(OP_L, q).tip,
  tolerance: 0.3,
  reveal: ({ q }) => [arm(chain(OP_L, q).pts, 'truth'), truthPoint(chain(OP_L, q).tip, 'tip')],
  hints: ({ q }) => {
    const c = chain(OP_L, q);
    return [
      [box([-2.3, 3.4 - 0.55], 2.6, 2.0)],
      [note([2.2, 4.1], 'order cannot matter')],
      [hseg([0, 0], c.pts[1]!)],
      [hseg(c.pts[1]!, c.pts[2]!)],
    ];
  },
  misconceptions: [{ test: (p, { q }) => dst(p, addP(addP(mulP(u(q[0]!), OP_L[0]!), mulP(u(q[1]!), OP_L[1]!)), mulP(u(q[2]!), OP_L[2]!))) < 0.3, hint: () => [note([2.2, -2.1], 'angles stack up')] }],
});
P.push(poiMovie, poiTogether, poiTip);

// ═════════════ 14. twist parameterization ═════════════
type TwCase = 'same' | 'joint' | 'tool';
const TW_TXT: Record<TwCase, string> = { same: 'always together', joint: 'only at home', tool: 'never together' };
const tpSame = defineProbe<{ kase: TwCase; dj: V2; dt: number[]; opts: TwCase[]; answer: number }, number>({
  id: 'kinematics.twist-parameterization/same-tools', concept: 'kinematics.twist-parameterization', pattern: 'pick-picture', prompt: 'Do the two tools always coincide?', difficulty: 3,
  generate: (r) => {
    const kase = r.pick<TwCase>(['same', 'same', 'joint', 'tool']);
    const dj: V2 = kase === 'joint' ? r.pick<V2>([[0.6, 0], [0, 0.6], [-0.5, 0]]) : [0, 0];
    const dt = kase === 'tool' ? r.pick([[0, 0, 45], [0, 0.6, 0], [0, 0, -45]]) : [0, 0, 0];
    const s = shuffled<TwCase>(r, kase, (['same', 'joint', 'tool'] as TwCase[]).filter((c) => c !== kase));
    return { kase, dj, dt, opts: s.options, answer: s.answer };
  },
  scene: ({ dj, dt }) => {
    const A: V2 = [-5.2, -1], B: V2 = [0.8, -1], jA = addP(A, [2, 0]), tA = addP(A, [3.5, 0]);
    const jB = addP(addP(B, [2, 0]), dj), tB = addP(addP(B, [3.5, 0]), [dt[0]!, dt[1]!]);
    const thick = (pts: V2[]): El2 => ({ k: 'polyline', pts, role: 'given', width: 9 });
    return scene2([-6, -3.2, 6, 3.2], grid(1), ground(A), ground(B),
      thick([A, jA]), thick([jA, tA]), circ(A, 0.18, 'accent', false, true), circ(jA, 0.18, 'accent', false, true), fr(pose(tA, 0), 'given', undefined, 0.6),
      thick([B, addP(B, [0.9, 1.3]), jB]), thick([jB, addP(jB, [0.6, -1.0]), tB]), circ(B, 0.18, 'accent', false, true), circ(jB, 0.18, 'accent', false, true), fr(pose(tB, dt[2]!), 'given', undefined, 0.6),
      txt([-4.2, 2.4], 'arm A', 'given', 20), txt([1.8, 2.4], 'arm B', 'given', 20), txt([0, -2.6], 'dots = joint axes', 'accent', 15));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((c) => card([-2.2, -1, 2.2, 1], txt([0, 0], TW_TXT[c], 'given', 22))) }),
  truth: ({ answer }) => answer,
  reveal: ({ kase }) => [truthText([0, 2.9], TW_TXT[kase], 22)],
  hints: ({ dj }) => [
    [ring([-3.2, -1], 0.4), ring(addP([2.8, -1], dj), 0.4)],
    [note([0, 1.6], 'compare the axes')],
    [note([0, 1.1], 'compare home frames')],
    [note([0, 0.6], 'twists + g_st(0)')],
  ],
  misconceptions: [{ test: (p, { opts, kase }) => kase === 'same' && opts[p] !== 'same', hint: () => [note([0, -2.0], 'shape is irrelevant')] }],
});

const tpCenter = defineProbe<{ c: V2; R: number; b0: number; h0: number; al: number }, V2>({
  id: 'kinematics.twist-parameterization/find-hinge', concept: 'kinematics.twist-parameterization', pattern: 'place-point', prompt: 'Which hinge makes this tool motion? Place it.', difficulty: 3,
  generate: (r) => ({ c: [r.int(-2, 2), r.int(-2, 1)], R: r.pick([2, 2.5]), b0: r.pick([-20, 0, 20, 160, 180, 200]), h0: r.pick([0, 45, 90, -45]), al: r.sign() * r.pick([40, 60]) }),
  scene: ({ c, R, b0, h0, al }) => scene2([-5.2, -5.2, 5.2, 5.2], grid(1, 1),
    ...[0, 1, 2].map((k) => fr(pose(addP(c, mulP(u(b0 + k * al), R)), h0 + k * al), k === 0 ? 'given' : 'fixed', k === 0 ? 'T' : undefined, 0.7)),
    txt([-3, 4.6], 'one hinge turns', 'given', 15)),
  widget: ({ c, R, b0 }) => ({ k: 'point', start: addP(c, mulP(u(b0), R)), snap: 0.1 }),
  truth: ({ c }) => c,
  tolerance: 0.3,
  reveal: ({ c, R, b0, al }) => [truthPoint(c, 'hinge'), { k: 'polyline', pts: arcPts(c, R, b0, b0 + 2 * al, 16), role: 'truth', width: 2 }],
  hints: ({ c, R, b0, al }) => {
    const p0 = addP(c, mulP(u(b0), R)), p1 = addP(c, mulP(u(b0 + al), R)), p2 = addP(c, mulP(u(b0 + 2 * al), R));
    const m1 = mulP(addP(p0, p1), 0.5), d1 = unitP(perpP(subP(p1, p0))), m2 = mulP(addP(p1, p2), 0.5), d2 = unitP(perpP(subP(p2, p1)));
    return [
      [ring(p0, 0.4), ring(p1, 0.4)],
      [hseg(p0, p1, 3)],
      [seg(addP(m1, mulP(d1, -4)), addP(m1, mulP(d1, 4)), 'hint', 2, true), note(addP(m1, mulP(d1, 0.6)), 'equal distance', 14)],
      [hseg(p1, p2, 3), seg(addP(m2, mulP(d2, -4)), addP(m2, mulP(d2, 4)), 'hint', 2, true)],
    ];
  },
  misconceptions: [{ test: (p, { c, R, b0, al }) => [0, 1, 2].some((k) => dst(p, addP(c, mulP(u(b0 + k * al), R))) < 0.4), hint: () => [note([3, -4.6], 'centre, not path')] }],
});

type DotCard = 'home' | 'bent' | 'swap' | 'ends';
const tpDots = (m: DotCard, L: readonly number[], q: readonly number[]): V2[] => {
  if (m === 'home') return chain(L, L.map(() => 0)).pts.slice(0, -1);
  if (m === 'bent') return chain(L, q).pts.slice(0, -1);
  if (m === 'swap') return chain([...L].reverse(), L.map(() => 0)).pts.slice(0, -1);
  return chain(L, L.map(() => 0)).pts.slice(1);
};
const tpMatch = defineProbe<{ L: number[]; q: number[]; opts: DotCard[]; answer: number }, number>({
  id: 'kinematics.twist-parameterization/match-axis-points', concept: 'kinematics.twist-parameterization', pattern: 'pick-picture', prompt: 'Which dots are this arm’s twist axis points?', difficulty: 3,
  generate: (r) => {
    const m = r.int(2, 3), L = m === 2 ? [2, 1] : [1.5, 1, 1.5];
    const s = shuffled<DotCard>(r, 'home', ['bent', 'swap', 'ends']);
    return { L, q: L.map((_, i) => (i === 0 ? r.pick([60, 90, 120]) : r.sign() * r.pick([45, 60, 90]))), opts: s.options, answer: s.answer };
  },
  scene: ({ L, q }) => scene2([-3.6, -3.6, 4.6, 3.6], grid(1, 1), arm(chain(L, q).pts), txt([2.2, 3.1], qText(q), 'accent', 18), txt([2.2, 2.5], `L = ${L.join(', ')}`, 'given', 16), seg([0, 0], [4.2, 0], 'fixed', 1.5, true), txt([3.6, -0.4], 'home line', 'fixed', 13)),
  widget: ({ L, q, opts }) => ({ k: 'choice', options: opts.map((m) => card([-3.6, -3.6, 4.6, 3.6], grid(1), ...tpDots(m, L, q).map((p, i) => pt(p, 'accent', `q${SUBS[i]}`, 7)))) }),
  truth: ({ answer }) => answer,
  reveal: ({ L }) => tpDots('home', L, []).map((p, i) => truthPoint(p, `q${SUBS[i]}`)),
  hints: ({ L }) => [
    [box([2.2, 3.1], 4.4, 0.6)],
    [note([1, -2.4], 'read at θ = 0')],
    [seg([0, 0], [L.reduce((s, x) => s + x, 0), 0], 'hint', 3)],
    [ghostArm(chain(L, L.map(() => 0)).pts, 0.5), mark([0, 0], 'q₁')],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'bent', hint: () => [note([1, -3.0], 'twists use home')] }],
});
P.push(tpSame, tpCenter, tpMatch);

// ═════════════ 15. SCARA forward kinematics ═════════════
const SC_L = [2.2, 1.6];
const scaraFrame = defineProbe<{ q: number[]; d: number }, Pose2>({
  id: 'kinematics.scara-fk/top-view-tool', concept: 'kinematics.scara-fk', pattern: 'place-frame', prompt: 'Top view: where is the SCARA tool frame?', difficulty: 3,
  generate: (r) => ({ q: [r.pick([30, 60, 90, 120]), r.pick([-90, -60, -45, 45, 60, 90]), r.pick([-90, -45, -30, 30, 45, 90])], d: r.pick([0.2, 0.4, 0.6]) }),
  scene: ({ q, d }) => scene2([-4.4, -2.8, 4.4, 4.4], grid(1, 1), ghostArm(chain(SC_L, [0, 0]).pts, 0.35), fr(pose([3.8, 0], 0), 'fixed', undefined, 0.5),
    ...angleText([-2.9, 3.9], q, 18), txt([-2.9, 2.1], `θ₄ = ${d} (slide)`, 'given', 16), txt([3.1, 3.9], 'top view', 'fixed', 16)),
  widget: () => ({ k: 'frame', start: pose([3.8, 0], 0), snap: { pos: 0.1, ang: 5 * D } }),
  truth: ({ q }) => pose(chain(SC_L, [q[0]!, q[1]!]).tip, q[0]! + q[1]! + q[2]!),
  tolerance: 0.3,
  reveal: ({ q }) => [arm(chain(SC_L, [q[0]!, q[1]!]).pts, 'truth', { opacity: 0.5 }), truthFrame(pose(chain(SC_L, [q[0]!, q[1]!]).tip, q[0]! + q[1]! + q[2]!), 'tool')],
  hints: ({ q }) => {
    const e = chain(SC_L, q).pts[1]!;
    return [
      [box([-2.9, 3.3], 2.6, 2.0)],
      [note([2.4, -1.6], 'θ₄ only lifts')],
      [circ([0, 0], SC_L[0]!, 'hint', true)],
      [hseg([0, 0], e), note(addP(e, [0, 0.5]), 'heading = θ₁+θ₂+θ₃', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { q }) => { const t = chain(SC_L, q).tip; return Math.hypot(p.x - t[0], p.y - t[1]) < 0.3 && adiff(p.t / D, q[0]! + q[1]!) < 10; }, hint: () => [note([2.4, -2.2], 'θ₃ turns the tool')] },
    { test: (p, { q }) => { const t = chain(SC_L, q).tip; return Math.hypot(p.x - t[0], p.y - t[1]) < 0.3 && adiff(p.t / D, q[2]!) < 10 && adiff(q[2]!, q[0]! + q[1]! + q[2]!) > 10; }, hint: () => [note([2.4, -2.2], 'angles add up')] },
  ],
});

type ScCh = 'head' | 'all' | 'height' | 'none';
const SC_TXT: Record<ScCh, string> = { head: 'heading only', all: 'x, y and heading', height: 'height only', none: 'nothing' };
function scara3(q: readonly number[], d: number) {
  const h = 1.3, e = chain(SC_L, [q[0]!, q[1]!]).pts;
  const E: V3 = [e[1]![0], e[1]![1], h], W: V3 = [e[2]![0], e[2]![1], h], T: V3 = [e[2]![0], e[2]![1], h - 0.5 - d];
  return { joints: [[0, 0, 0], [0, 0, h], E, W, T] as V3[], E, W, T, h };
}
const scaraWhat = defineProbe<{ j: number; q: number[]; opts: ScCh[]; answer: number }, number>({
  id: 'kinematics.scara-fk/what-changes', concept: 'kinematics.scara-fk', pattern: 'pick-picture', prompt: 'This joint moves. What changes for the tool?', difficulty: 2,
  generate: (r) => {
    const j = r.int(1, 4), right: ScCh = j <= 2 ? 'all' : j === 3 ? 'head' : 'height';
    const s = shuffled<ScCh>(r, right, (['head', 'all', 'height', 'none'] as ScCh[]).filter((c) => c !== right));
    return { j, q: [r.pick([20, 40]), r.pick([60, 80])], opts: s.options, answer: s.answer };
  },
  scene: ({ j, q }) => {
    const S = scara3(q, 0.2), v = cam(6.5, [1, 1, 0.8], -0.9, 0.42);
    const ax = [[0, 0, 0], S.E, S.W] as V3[];
    const g = homog(rotZ((q[0]! + q[1]!) * D), S.T);
    return scene3([
      { k: 'floor', size: 6, step: 0.5 },
      { k: 'arm3', joints: S.joints, role: 'given', width: 0.08 }, f3(g, 'given', 'tool', 0.5),
      ...ax.map((p, i): El3 => ({ k: 'axis3', point: [p[0], p[1], S.h], dir: [0, 0, 1], length: 2.6, role: i + 1 === j ? 'accent' : 'fixed' })),
      j === 4 ? { k: 'arrow3', from: ad3(S.W, [0.25, 0, 0]), to: ad3(S.W, [0.25, 0, -0.7]), role: 'accent', label: 'slide' } : t3(ad3(ax[j - 1]!, [0, 0, S.h + 1.5]), `joint ${j}`, 'accent'),
      hudT(v, -0.75, 0.85, `joint ${j} moves`, 'accent'),
    ], v);
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((c) => card([-2.4, -1, 2.4, 1], txt([0, 0], SC_TXT[c], 'given', 22))) }),
  truth: ({ answer }) => answer,
  reveal: ({ j, q }) => { const S = scara3(q, 0.2); return [t3(ad3(S.T, [0, 0, -0.5]), SC_TXT[j <= 2 ? 'all' : j === 3 ? 'head' : 'height'], 'truth')]; },
  hints: ({ j, q }) => {
    const S = scara3(q, 0.2), J: V3 = j === 1 ? [0, 0, S.h] : j === 2 ? S.E : S.W;
    return [
      [ring3(J, 0.25)],
      [ring3(S.T, 0.2), note3(ad3(S.T, [0, 0, -0.35]), 'tool point')],
      [j <= 2 ? { k: 'segment3', a: [J[0], J[1], S.T[2]], b: S.T, role: 'hint', width: 4 } : note3(ad3(S.W, [0, 0, 0.6]), j === 3 ? 'axis hits tool' : 'motion along z')],
      [note3(ad3(J, [0, 0, 0.9]), j === 4 ? 'no turning' : 'off-axis points swing')],
    ];
  },
  misconceptions: [{ test: (p, { j, opts }) => j === 3 && opts[p] === 'all', hint: ({ q }) => [note3(ad3(scara3(q, 0.2).W, [0, 0, 1.2]), 'tool on axis 3')] }],
});

const scaraHead = defineProbe<{ q: number[]; d: number }, number>({
  id: 'kinematics.scara-fk/tool-heading', concept: 'kinematics.scara-fk', pattern: 'set-value', prompt: 'What heading does the tool have?', difficulty: 2,
  generate: (r) => { let q: number[]; do q = [r.int(2, 6) * 10, r.sign() * r.pick([30, 45, 60]), r.sign() * r.int(1, 5) * 10]; while (Math.abs(wrapD(q[0]! + q[1]! + q[2]!)) < 5 || q[0]! + q[1]! === 0); return { q, d: r.pick([0.2, 0.5]) }; },
  scene: ({ q, d }) => scene2([-4.4, -2.6, 4.4, 4.2], grid(1), ghostArm(chain(SC_L, [0, 0]).pts, 0.4), fr(pose([3.8, 0], 0), 'fixed', 'home', 0.6),
    txt([-1.5, 3.4], `θ = (${q.map(dg).join(', ')}, ${d})`, 'accent', 24), txt([2.8, 2.4], 'top view', 'fixed', 15), ...curl([3.8, 0], 0.9, 0, 60, 'fixed', '+ heading')),
  widget: () => ({ k: 'value', min: -180, max: 180, step: 5, start: 0, display: 'slider' }),
  truth: ({ q }) => wrapD(q[0]! + q[1]! + q[2]!),
  tolerance: 2.6,
  reveal: ({ q }) => { const c = chain(SC_L, [q[0]!, q[1]!]); return [arm(c.pts, 'truth', { opacity: 0.6 }), truthFrame(pose(c.tip, q[0]! + q[1]! + q[2]!)), truthText([-1.5, -2], `${dg(q[0]!)} + ${dg(q[1]!)} + ${dg(q[2]!)}`, 18)]; },
  hints: ({ q }) => [
    [box([-1.5, 3.4], 7, 0.8)],
    [note([-1.5, 2.6], 'hinges add up')],
    [note([-1.5, -1.5], 'θ₄ is a slide')],
    [note([-1.5, -2.1], `${dg(q[0]!)} + ${dg(q[1]!)} = ${dg(q[0]! + q[1]!)}`)],
  ],
  misconceptions: [
    { test: (v, { q }) => Math.abs(v - q[2]!) < 2.6, hint: () => [note([2.2, -2.1], 'all three hinges')] },
    { test: (v, { q }) => Math.abs(v - wrapD(q[0]! + q[1]!)) < 2.6, hint: () => [note([2.2, -2.1], 'θ₃ counts too')] },
  ],
});
/** Selective compliance: springy vertical hinges give way to sideways pushes and twists about z, never to vertical pushes or tilts. */
type ScLoad = { k: 'push' | 'up' | 'down' | 'twist' | 'tilt'; a: number };
const SY_Q = [30, 70];
const scYields = (l: ScLoad) => l.k === 'push' || l.k === 'twist';
const coil = (c: V3, role: El3['role'] = 'fixed'): El3 => ({ k: 'path3', role, width: 2, pts: Array.from({ length: 49 }, (_, i) => cl3(ad3(c, [0.14 * Math.cos(i * Math.PI / 8), 0.14 * Math.sin(i * Math.PI / 8), -0.3 + (0.6 * i) / 48]))) });
function scaraLoad(l: ScLoad, T: V3, role: El3['role'] = 'accent'): El3[] {
  const d: V3 = [Math.cos(l.a * D), Math.sin(l.a * D), 0];
  switch (l.k) {
    case 'push': return [{ k: 'arrow3', from: cl3(ad3(T, sc3(d, -1.1))), to: cl3(ad3(T, sc3(d, -0.12))), role, label: 'push' }];
    case 'up': return [{ k: 'arrow3', from: ad3(T, [0.15, 0, -1.1]), to: ad3(T, [0.15, 0, -0.1]), role, label: 'push' }];
    case 'down': return [{ k: 'arrow3', from: ad3(T, [0.25, 0.2, 0.9]), to: ad3(T, [0.1, 0.05, 0.05]), role, label: 'push' }];
    case 'twist': return spin3(ad3(T, [0, 0, -0.1]), [0, 0, 1], [0.4, 0, 0], role, 'twist', 270);
    default: return spin3(T, d, cl3(cross(d, [0, 0, 1]).map((x) => x * 0.4)), role, 'tilt', 270);
  }
}
function scaraSpringScene(q: readonly number[]): El3[] {
  const S = scara3(q, 0.2), ax = [[0, 0, S.h], [S.E[0], S.E[1], S.h], [S.W[0], S.W[1], S.h]] as V3[];
  return [
    { k: 'floor', size: 6, step: 0.5 }, { k: 'arm3', joints: S.joints, role: 'given', width: 0.08 }, f3(homog(rotZ((q[0]! + q[1]!) * D), S.T), 'given', undefined, 0.4),
    ...ax.map((p): El3 => ({ k: 'axis3', point: p, dir: [0, 0, 1], length: 2.4, role: 'fixed' })), ...ax.map((p) => coil(ad3(p, [0, 0, 0.45]), 'accent')),
  ];
}
const scaraYield = defineProbe<{ loads: ScLoad[] }, number[]>({
  id: 'kinematics.scara-fk/which-way-yields', concept: 'kinematics.scara-fk', pattern: 'pick-picture', prompt: 'Springy hinges: which loads move the tool?', difficulty: 3,
  generate: (r) => {
    const el = angOf(chain(SC_L, SY_Q).pts[1]!);
    const dirs = r.shuffle([0, 45, 90, 135, 180, 225, 270, 315].filter((a) => adiff(a, el) > 25 && adiff(a, el + 180) > 25));
    for (;;) {
      const pool: ScLoad[] = [{ k: 'push', a: dirs[0]! }, { k: 'push', a: dirs[1]! }, { k: 'up', a: 0 }, { k: 'down', a: 0 }, { k: 'twist', a: 0 }, { k: 'tilt', a: r.pick([0, 90]) }];
      const loads = r.shuffle(pool).slice(0, 4);
      if (loads.some((l) => l.k === 'push') && loads.some((l) => l.k === 'up' || l.k === 'down') && loads.some((l) => !scYields(l))) return { loads };
    }
  },
  scene: () => { const v = cam(6.5, [1, 1, 0.8], -0.9, 0.42); return scene3([...scaraSpringScene(SY_Q), hudT(v, -0.7, 0.85, 'hinges have springs', 'accent'), hudT(v, -0.7, 0.72, 'slide is locked', 'given')], v); },
  widget: ({ loads }) => ({ k: 'pick', options: loads.map((l) => scene3([...scaraSpringScene(SY_Q), ...scaraLoad(l, scara3(SY_Q, 0.2).T)], cam(6.5, [1, 1, 0.8], -0.9, 0.42))) }),
  truth: ({ loads }) => loads.map((l, i) => (scYields(l) ? i : -1)).filter((i) => i >= 0),
  reveal: () => {
    const S = scara3(SY_Q, 0.2), G = scara3([SY_Q[0]! + 8, SY_Q[1]! - 12], 0.2);
    return [{ k: 'plane3', point: S.T, normal: [0, 0, 1], size: 2.2, role: 'truth' }, { k: 'arm3', joints: G.joints, role: 'truth', width: 0.06, opacity: 0.6 }, t3(ad3(S.T, [0, 0, -0.45]), 'gives sideways', 'truth'), t3([0, 0, 2.6], 'stiff along z', 'truth')];
  },
  hints: () => {
    const S = scara3(SY_Q, 0.2), ax = [[0, 0, S.h], [S.E[0], S.E[1], S.h], [S.W[0], S.W[1], S.h]] as V3[];
    return [
      ax.map((p) => ring3(ad3(p, [0, 0, 0.45]), 0.25)),
      [...ax.map((p): El3 => ({ k: 'axis3', point: p, dir: [0, 0, 1], length: 2.8, role: 'hint', solid: true })), note3([0, 0, 2.6], 'all axes vertical')],
      [{ k: 'path3', role: 'hint', width: 3, pts: circle3([0, 0, S.T[2]], [0, 0, 1], [S.T[0], S.T[1], 0], -30, 30, 10) }, note3(ad3(S.T, [0, 0, -0.5]), 'hinges allow this')],
      [note3(ad3(S.W, [0.3, 0, 0.9]), 'vertical: no turn')],
    ];
  },
  misconceptions: [
    { test: (p, { loads }) => p.some((i) => loads[i]!.k === 'up' || loads[i]!.k === 'down'), hint: () => [note3([0, 0, 3.0], 'axis parallel: no turn')] },
    { test: (p, { loads }) => loads.some((l, i) => l.k === 'push' && !p.includes(i)), hint: () => [note3([0, 0, 3.0], 'sideways swings the hinges')] },
    { test: (p, { loads }) => p.some((i) => loads[i]!.k === 'tilt'), hint: () => [note3([0, 0, 3.0], 'no hinge tilts')] },
  ],
});
P.push(scaraFrame, scaraWhat, scaraHead, scaraYield);

// ═════════════ 16. elbow manipulator ═════════════
const efkSide = defineProbe<{ l: number[]; a: number; b: number }, V2>({
  id: 'kinematics.elbow-fk/side-view-wrist', concept: 'kinematics.elbow-fk', pattern: 'place-point', prompt: 'Side view: place the wrist center.', difficulty: 2,
  generate: (r) => ({ l: [r.pick([1.5, 2]), r.pick([1.5, 2])], a: r.pick([15, 30, 45, 60]), b: r.pick([0, 0, -30, -60, -90]) }),
  scene: ({ l, a, b }) => {
    const sh: V2 = [0, 1];
    return scene2([-1.4, -0.8, 5.2, 5.2], grid(1, 1), rect(-0.25, 0, 0.25, 1, 'fixed'), ghostArm(chain(l, [0, 0], sh).pts, 0.35), circ(sh, 0.18, 'given', false, true),
      ...curl([l[0]!, 1], 0.5, 15, 105, 'fixed', '+ elbow'), ...curl(sh, 0.55, 15, 105, 'fixed', '+ lift'),
      txt([2.8, 4.7], `lift ${a}°, elbow ${b === 0 ? '0' : dg(b)}`, 'accent', 20), txt([4.4, 0.6], 'side view', 'fixed', 14), txt([1.9, 4.15], `l₁ = ${l[0]}, l₂ = ${l[1]}`, 'given', 16));
  },
  widget: ({ l }) => ({ k: 'point', start: [l[0]! + l[1]!, 1], snap: 0.1 }),
  truth: ({ l, a, b }) => chain(l, [a, b], [0, 1]).tip,
  tolerance: 0.3,
  reveal: ({ l, a, b }) => [arm(chain(l, [a, b], [0, 1]).pts, 'truth'), truthPoint(chain(l, [a, b], [0, 1]).tip, 'W')],
  hints: ({ l, a }) => {
    const sh: V2 = [0, 1], e = addP(sh, mulP(u(a), l[0]!));
    return [
      [ring(sh, 0.45)],
      [nudge(sh, addP(sh, mulP(u(a), 1.2)), 'lift')],
      [circ(sh, l[0]!, 'hint', true)],
      [hseg(sh, e), seg(e, addP(e, mulP(u(a), 1)), 'hint', 2, true)],
    ];
  },
  misconceptions: [{ test: (p, { l, a, b }) => b !== 0 && dst(p, addP(addP([0, 1], mulP(u(a), l[0]!)), mulP(u(b), l[1]!))) < 0.3, hint: () => [note([2.8, 0.3], 'elbow adds lift')] }],
});

type EfTarget = 'center' | 'tip' | 'heading' | 'elbow' | 'forearm';
const EF = { B: [0, 0] as V2, S: [0, 1] as V2, E: [1.6, 1.9] as V2, W: [3.1, 1.3] as V2, T: [3.9, 1.0] as V2 };
function elbowSchematic(hi: number, role: Role = 'given'): El2[] {
  const ext = (a: V2, b: V2, s: number): V2 => addP(b, mulP(unitP(subP(b, a)), s));
  const line = (a: V2, b: V2, k: number): El2 => seg(a, b, hi === k ? 'accent' : 'fixed', hi === k ? 3 : 1.5, true);
  const dot = (p: V2, k: number): El2 => circ(p, hi === k ? 0.24 : 0.16, hi === k ? 'accent' : role, false, true);
  return [
    ground(EF.B), seg(EF.B, EF.S, role, 9), seg(EF.S, EF.E, role, 9), seg(EF.E, EF.W, role, 7), seg(EF.W, EF.T, role, 5),
    line([0, -0.4], [0, 2.4], 1), dot(EF.S, 2), dot(EF.E, 3), line(EF.E, ext(EF.E, EF.W, 0.6), 4), dot(EF.W, 5), line(EF.W, ext(EF.W, EF.T, 0.6), 6),
  ];
}
const EF_FA: V2 = [2.35, 1.6];
const EF_ANS: Record<EfTarget, number[]> = { elbow: [0, 1], forearm: [0, 1, 2], center: [0, 1, 2], tip: [0, 1, 2, 3, 4], heading: [0, 1, 2, 3, 4, 5] };
const EF_PT: Record<EfTarget, V2> = { elbow: EF.E, forearm: EF_FA, center: EF.W, tip: EF.T, heading: EF.T };
const EF_NAME: Record<EfTarget, string> = { elbow: 'elbow point', forearm: 'forearm point', center: 'wrist center', tip: 'tool tip', heading: 'tool heading' };
const efkWhich = defineProbe<{ tgt: EfTarget }, number[]>({
  id: 'kinematics.elbow-fk/joints-that-move-it', concept: 'kinematics.elbow-fk', pattern: 'pick-picture', prompt: 'Pick every joint that changes the marked thing.', difficulty: 3,
  generate: (r) => ({ tgt: r.pick<EfTarget>(['center', 'tip', 'heading', 'elbow', 'forearm']) }),
  scene: ({ tgt }) => scene2([-1.0, -1.0, 5.0, 3.4], ...elbowSchematic(0),
    ...(tgt === 'heading' ? [fr(pose(EF.T, -20), 'accent', undefined, 0.6)] : [circ(EF_PT[tgt], 0.3, 'accent'), pt(EF_PT[tgt], 'accent', undefined, 5)]),
    txt([3.6, 3.05], EF_NAME[tgt], 'accent', 20), seg([3.6, 2.8], EF_PT[tgt], 'accent', 1.5, true),
    txt([0.7, -0.7], 'joints 1–6: hinges & rolls', 'fixed', 13)),
  widget: () => ({ k: 'pick', options: [1, 2, 3, 4, 5, 6].map((k) => card([-0.8, -0.8, 4.8, 3.0], ...elbowSchematic(k), txt([0.4, 2.6], `joint ${k}`, 'accent', 20))) }),
  truth: ({ tgt }) => EF_ANS[tgt],
  reveal: ({ tgt }) => [truthText([2, -0.4], `joints ${EF_ANS[tgt].map((i) => i + 1).join(', ')}`, 18)],
  hints: ({ tgt }) => [
    [ring(EF_PT[tgt], 0.5)],
    [note([1.0, 2.9], 'axis through it?')],
    [note([3.6, -0.2], tgt === 'elbow' || tgt === 'forearm' ? 'later joints idle' : 'axes 4–6 meet at W')],
    [note([1.0, 2.45], tgt === 'heading' ? 'every turn counts' : 'on-axis point stays')],
  ],
  misconceptions: [
    { test: (p, { tgt }) => tgt === 'center' && p.some((i) => i >= 3), hint: () => [note([3.1, 0.4], 'they meet at W')] },
    { test: (p, { tgt }) => tgt === 'heading' && p.length < 6, hint: () => [note([3.1, 0.4], 'every joint turns')] },
    { test: (p, { tgt }) => tgt === 'elbow' && p.includes(2), hint: () => [note([3.1, 0.4], 'axis 3 runs through it')] },
    { test: (p, { tgt }) => (tgt === 'elbow' || tgt === 'forearm') && p.some((i) => i >= 3), hint: () => [note([3.1, 0.4], 'joints 4–6 come later')] },
  ],
});

/** Joint axes of the 3D elbow arm at home with their + sense: yaw about z, shoulder and elbow about −x. */
function elbowAxes(l: readonly number[], role: El3['role'] = 'accent'): El3[] {
  const S: V3 = [0, 0, l[0]!], E: V3 = [0, l[1]!, l[0]!];
  return [
    { k: 'axis3', point: [0, 0, 0.6], dir: [0, 0, 1], length: 1.6, role, arrow: true, label: 'ω₁' },
    ...spin3([0, 0, 0.35], [0, 0, 1], [0.3, 0, 0], role, '+'),
    ...([S, E] as V3[]).flatMap((c, i): El3[] => [
      { k: 'axis3', point: c, dir: [-1, 0, 0], length: 1.4, role, arrow: true, label: i === 0 ? 'ω₂' : 'ω₃' },
      ...spin3(ad3(c, [-0.55, 0, 0]), [-1, 0, 0], [0, 0, 0.3], role, '+'),
    ]),
  ];
}
/** Tool orientation of the elbow arm: the first three joints, then the wrist turns about z, −x and y (home axes). */
const elbowTool = (l: readonly number[], q: readonly number[], w: readonly number[]): Mat => {
  const A = elbow3(l[0]!, l[1]!, l[2]!, q);
  const Rw = mul(mul(rotZ(w[0]! * D), rotX(-w[1]! * D)), rotY(w[2]! * D));
  return homog(mul(rotOf(A.g), Rw), A.wr);
};
const efk3d = defineProbe<{ l: number[]; q: number[]; w: number[] }, V3>({
  id: 'kinematics.elbow-fk/wrist-center-3d', concept: 'kinematics.elbow-fk', pattern: 'place-point', prompt: 'Where is the wrist center now?', difficulty: 4,
  generate: (r) => ({ l: [1, r.pick([1, 1.5]), r.pick([1, 1.5])], q: [r.pick([-90, -45, 45, 90]), r.pick([-30, -45, -60]), r.pick([0, 45, 90])], w: [r.pick([30, 60, 90]), r.pick([-45, 45]), r.pick([90, 180])] }),
  scene: ({ l, q, w }) => {
    const H = elbow3(l[0]!, l[1]!, l[2]!, [0, 0, 0]), v = cam(7.5, [0, 0.6, 0.9], -0.35, 0.42);
    return scene3([
      { k: 'floor', size: 6, step: 0.5 }, f3(I4, 'fixed', 'S', 0.6),
      { k: 'arm3', joints: [...H.joints, ad3(H.wr, [0, 0.5, 0])], role: 'fixed', width: 0.06 },
      ...elbowAxes(l),
      hudT(v, -0.75, 0.88, `θ₁ = ${dg(q[0]!)}, θ₂ = ${dg(q[1]!)}, θ₃ = ${dg(q[2]!)}`, 'accent'),
      hudT(v, -0.75, 0.74, `θ₄₋₆ = ${w.map(dg).join(', ')}`, 'given'),
      t3(ad3(H.wr, [0, 0, 0.3]), 'home W', 'fixed'),
    ], v);
  },
  widget: ({ l }) => ({ k: 'point3', start: [0, 0, l[0]! + 0.6] }),
  truth: ({ l, q }) => elbow3(l[0]!, l[1]!, l[2]!, q).wr,
  tolerance: 0.25,
  reveal: ({ l, q, w }) => { const A = elbow3(l[0]!, l[1]!, l[2]!, q); return [{ k: 'arm3', joints: A.joints, role: 'truth', width: 0.06 }, { k: 'point3', at: A.wr, role: 'truth', size: 0.1, label: 'W' }, f3(elbowTool(l, q, w), 'truth', 'tool', 0.5)]; },
  hints: ({ l, q }) => {
    const A = elbow3(l[0]!, l[1]!, l[2]!, q), yaw = cl3(mulV(rotZ(q[0]! * D), [0, 1, 0]));
    return [
      [ring3(A.sh, 0.25), note3(ad3(A.sh, [0, 0, 1.0]), 'wrist angles irrelevant'), ...elbowAxes(l, 'hint')],
      [nudge3(A.sh, ad3(A.sh, yaw), 'arm faces here')],
      [{ k: 'path3', role: 'hint', pts: circle3(A.sh, cl3(mulV(rotZ(q[0]! * D), [1, 0, 0])), sc3(yaw, l[1]!), -90, 90, 18) }],
      [{ k: 'point3', at: A.el, role: 'hint', size: 0.08, label: 'elbow' }],
    ];
  },
  misconceptions: [
    { test: (p, { l, q }) => d3(p, elbow3(l[0]!, l[1]!, l[2]!, [0, q[1]!, q[2]!]).wr) < 0.25, hint: ({ l }) => [note3([0, 0, l[0]! + 1.4], 'θ₁ yaws it')] },
    { test: (p, { l, q }) => d3(p, elbow3(l[0]!, l[1]!, l[2]!, [q[0]!, -q[1]!, -q[2]!]).wr) < 0.25, hint: ({ l }) => [note3([0, 0, l[0]! + 1.4], 'check turn direction')] },
  ],
});
P.push(efkSide, efkWhich, efk3d);

// ═════════════ 17. base frame at the tool ═════════════
/** Home pose (θ = 0) of the base-at-tool arm: straight along +x, or with link 2 turned up (an L). Base placed so the tool's home is the origin. */
const batHome = (L: readonly number[], bent: boolean) => { const h = L.map((_, i) => (bent && i === 1 ? 90 : 0)), t = chain(L, h).tip; return { h, B: clP(mulP(t, -1)) }; };
const batAxis = defineProbe<{ L: number[]; bent: boolean; q: number[]; k: number }, V2>({
  id: 'kinematics.base-at-tool/axis-in-new-base', concept: 'kinematics.base-at-tool', pattern: 'place-point', prompt: 'Base moved to tool home. Axis point?', difficulty: 3,
  generate: (r) => {
    const m = r.int(2, 3), L = [r.pick([1.5, 2, 2.5]), r.pick([1, 1.5, 2]), r.pick([0.5, 1, 1.5])].slice(0, m);
    return { L, bent: r() < 0.5, q: L.map((_, i) => (i === 0 ? r.pick([30, 45, 60, -30]) : r.sign() * r.pick([30, 60]))), k: r.int(1, m) };
  },
  scene: ({ L, bent, q, k }) => {
    const { h, B } = batHome(L, bent), c = chain(L, h.map((x, i) => x + q[i]!), B), H = chain(L, h, B), v = viewOf([...c.pts, ...H.pts, [1.2, 0], [0, -1.2]], 1.2, 7, 6);
    return scene2(v, grid(1, 1), arm(H.pts, 'fixed', { opacity: 0.45 }), txt(addP(mulP(addP(H.pts[0]!, H.pts[1]!), 0.5), [0, -0.4]), 'θ = 0', 'fixed', 14),
      arm(c.pts), fr(pose(B, 0), 'fixed', undefined, 0.7), txt(addP(B, [-0.6, 0.5]), 'old S', 'fixed', 14), fr(pose([0, 0], 0), 'accent', 'new S', 0.9),
      circ(c.pts[k - 1]!, 0.3, 'accent'), txt(addP(c.pts[k - 1]!, [0.3, 0.6]), `joint ${k}`, 'accent', 16), txt([v[0] + 2.4, v[3] - 0.5], 'S at tool home', 'accent', 16));
  },
  widget: ({ L, bent }) => { const { h, B } = batHome(L, bent), H = chain(L, h, B), v = viewOf([...H.pts, [1.2, 0], [0, -1.2]], 1.2, 7, 6); return { k: 'point', start: [cl(Math.max(v[2] - 1, 1.5)), cl(Math.min(v[1] + 1.4, -1))], snap: 0.5 }; },
  truth: ({ L, bent, k }) => { const { h, B } = batHome(L, bent); return chain(L, h, B).pts[k - 1]!; },
  tolerance: 0.3,
  reveal: ({ L, bent, k }) => { const { h, B } = batHome(L, bent), H = chain(L, h, B), p = H.pts[k - 1]!; return [arm(H.pts, 'truth', { opacity: 0.5 }), truthPoint(p, `q${SUBS[k - 1]} = (${n(p[0])}, ${n(p[1])})`)]; },
  hints: ({ L, bent }) => {
    const { h, B } = batHome(L, bent), H = chain(L, h, B);
    return [
      [ring([0, 0], 0.5)],
      [note(addP(B, [0.6, -1.2]), 'twists use θ = 0')],
      [seg(H.pts[H.pts.length - 2]!, [0, 0], 'hint', 3, true), note(addP(mulP(H.pts[H.pts.length - 2]!, 0.5), mulP(perpP(unitP(mulP(H.pts[H.pts.length - 2]!, -1))), 0.45)), 'back from S', 14)],
      H.pts.slice(0, -1).map((p) => mark(p)),
    ];
  },
  misconceptions: [{
    test: (p, { L, bent, q, k }) => { const { h, B } = batHome(L, bent), now = chain(L, h.map((x, i) => x + q[i]!), B).pts[k - 1]!; return dst(now, chain(L, h, B).pts[k - 1]!) > 0.4 && dst(p, now) < 0.4; },
    hint: ({ L, bent }) => [note(addP(batHome(L, bent).B, [0.6, -1.8]), 'read it at θ = 0')],
  }],
});

type BLoc = 'tool' | 'j2' | 'base' | 'back';
const BLOC_X: Record<BLoc, number> = { tool: 3.5, j2: 2, base: 0, back: -1 };
type GstOpt = { r: number; x: number };
const gstRows = (o: GstOpt) => { const c = Math.round(Math.cos(o.r * D)), s = Math.round(Math.sin(o.r * D)); return [[c, -s, o.x], [s, c, 0], [0, 0, 1]].map((row) => row.map((x) => x + 0)); };
const batGst0 = defineProbe<{ loc: BLoc; rot: number; opts: GstOpt[]; answer: number }, number>({
  id: 'kinematics.base-at-tool/home-transform', concept: 'kinematics.base-at-tool', pattern: 'pick-picture', prompt: 'For this base frame, which is g_st(0)?', difficulty: 2,
  generate: (r) => {
    const loc = r.pick<BLoc>(['tool', 'tool', 'j2', 'base', 'back']), rot = r.pick([0, 0, 90]), x = 3.5 - BLOC_X[loc];
    const right: GstOpt = { r: rot, x };
    const pool: GstOpt[] = [{ r: 90 - rot, x }, { r: rot, x: -x }, { r: 90 - rot, x: -x }, { r: rot === 90 ? -90 : rot, x: x === 0 ? 1.5 : 0 }, ...[0, 1.5, 2, 3.5, 4.5].map((w) => ({ r: rot, x: w }))];
    const key = (o: GstOpt) => `${o.r}|${o.x}`, seen = new Set([key(right)]);
    const wrong = r.shuffle(pool).filter((o) => { const k = key(o); if (seen.has(k)) return false; seen.add(k); return true; }).slice(0, 3);
    const s = shuffled(r, right, wrong);
    return { loc, rot, opts: s.options, answer: s.answer };
  },
  scene: ({ loc, rot }) => scene2([-2, -2.2, 5, 2.4], grid(1, 1), arm([[0, 0], [2, 0], [3.5, 0]], 'given', { opacity: 0.8 }), fr(pose([3.5, 0], rot), 'given', undefined, 0.7), txt([3.95, -0.45], 'T', 'given', 18),
    fr(pose([BLOC_X[loc], 0], 0), 'accent', 'S', 0.9), txt([1.5, 1.9], 'g_st(0) = ?', 'accent', 22)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => card([-2, -1.5, 2, 1.5], { k: 'matrix', at: [-1.1, 0.85], rows: gstRows(o), cell: 30, role: 'given' })) }),
  truth: ({ answer }) => answer,
  reveal: ({ loc, rot }) => [
    ...(loc !== 'tool' ? [truthArrow([BLOC_X[loc], -0.9], [3.5, -0.9], n(3.5 - BLOC_X[loc]))] : []),
    ...(rot !== 0 ? [arcE([3.5, 0], 0.5, 0, rot, 'truth', `${rot}°`)] : []),
    truthText([1.5, -1.6], loc === 'tool' && rot === 0 ? 'g_st(0) = I' : `x = ${n(3.5 - BLOC_X[loc])}, turn ${rot}°`, 18),
  ],
  hints: ({ loc, rot }) => [
    [ring([BLOC_X[loc], 0], 0.5), ring([3.5, 0], 0.5)],
    [nudge([BLOC_X[loc], 1.0], [BLOC_X[loc] + 1, 1.0], 'from S to T')],
    [note([1.5, -1.3], rot === 0 ? 'axes line up' : 'T is turned')],
    [{ k: 'interval', a: Math.min(BLOC_X[loc], 3.5), b: Math.max(BLOC_X[loc], 3.5), y: -0.8, role: 'hint' }],
  ],
  misconceptions: [
    { test: (p, { loc, opts }) => loc !== 'base' && opts[p]!.x === 3.5, hint: () => [note([1.5, -1.8], 'measure from S')] },
    { test: (p, { loc, opts }) => loc !== 'tool' && opts[p]!.x === -(3.5 - BLOC_X[loc]), hint: () => [note([1.5, -1.8], 'that is g_ts')] },
    { test: (p, { rot, opts }) => opts[p]!.r !== rot, hint: () => [note([1.5, -1.8], 'check T’s turn')] },
  ],
});

type BtCard = 'ok' | 'oldS' | 'norot' | 'sign';
/** g_st(θ₁) with S at the tool's home: the base B = (−R, 0) swings the origin by φ. */
function btPose(m: BtCard, R: number, phi: number): { r: number; x: number; y: number } {
  const c = Math.cos(phi * D), s = Math.sin(phi * D);
  return m === 'ok' ? { r: phi, x: -R + R * c, y: R * s } : m === 'oldS' ? { r: phi, x: R * c, y: R * s } : m === 'norot' ? { r: 0, x: -R + R * c, y: R * s } : { r: -phi, x: -R + R * c, y: -R * s };
}
const btRows = (o: { r: number; x: number; y: number }) => { const c = Math.cos(o.r * D), s = Math.sin(o.r * D), f = (v: number) => n(cl(v) + 0); return [[f(c), f(-s), f(o.x)], [f(s), f(c), f(o.y)], [0, 0, 1]]; };
const batTurn = defineProbe<{ L: number[]; phi: number; opts: BtCard[]; answer: number }, number>({
  id: 'kinematics.base-at-tool/joint1-in-new-base', concept: 'kinematics.base-at-tool', pattern: 'pick-picture', prompt: 'Joint 1 turns. Which matrix is g_st now?', difficulty: 3,
  generate: (r) => { const s = shuffled<BtCard>(r, 'ok', ['oldS', 'norot', 'sign']); return { L: r.pick([[2, 1.5], [1.5, 1.5], [2, 1], [2, 2]]), phi: r.sign() * r.pick([60, 90, 120]), opts: s.options, answer: s.answer }; },
  scene: ({ L, phi }) => {
    const R = L[0]! + L[1]!, B: V2 = [-R, 0], t = rotP([0, 0], phi, B), v = viewOf([B, [0, 0], t, [1, 1], [1, -1]], 1.3, 7, 6);
    return scene2(v, grid(1, 1), arm(chain(L, [0, 0], B).pts), fr(pose([0, 0], 0), 'accent', 'S = T(0)', 0.9), fr(pose(B, 0), 'fixed', undefined, 0.5),
      ...curl(B, 0.8, 5, 5 + phi, 'accent', `θ₁ = ${dg(phi)}`), txt([v[0] + 1.8, v[3] - 0.5], 'g_st(θ₁) = ?', 'accent', 20));
  },
  widget: ({ L, phi, opts }) => ({ k: 'choice', options: opts.map((m) => card([-2.4, -1.5, 2.4, 1.5], { k: 'matrix', at: [-2.1, 0.9], rows: btRows(btPose(m, L[0]! + L[1]!, phi)), cell: 32, role: 'given' })) }),
  truth: ({ answer }) => answer,
  reveal: ({ L, phi }) => {
    const R = L[0]! + L[1]!, c = chain(L, [phi, 0], [-R, 0]), o = btPose('ok', R, phi);
    return [arm(c.pts, 'truth', { opacity: 0.5 }), truthFrame(poseAt(c), 'T'), seg([0, 0], [o.x, 0], 'truth', 2, true), seg([o.x, 0], [o.x, o.y], 'truth', 2, true), truthText(addP([o.x, o.y], [o.x < -R ? -1.5 : 1.5, o.y >= 0 ? 0.3 : -0.3]), `(${n(o.x)}, ${n(o.y)})`, 16)];
  },
  hints: ({ L, phi }) => {
    const R = L[0]! + L[1]!, B: V2 = [-R, 0];
    return [
      [ring(B, 0.5)],
      [...curl(B, 1.5, 0, phi, 'hint', 'whole arm')],
      [circ(B, R, 'hint', true), note(addP(B, [0, -0.6]), `radius ${n(R)}`, 14)],
      [fr(pose(rotP([0, 0], phi / 2, B), phi / 2), 'hint', 'halfway', 0.5), note([0, -1.3], 'frame turns too', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'oldS', hint: () => [note([0, -1.9], 'measure from new S')] },
    { test: (p, { opts }) => opts[p] === 'norot', hint: () => [note([0, -1.9], 'the tool turns too')] },
    { test: (p, { opts }) => opts[p] === 'sign', hint: () => [note([0, -1.9], 'check the turn sign')] },
  ],
});
P.push(batAxis, batGst0, batTurn);

// ═════════════ 18. reference offset ═════════════
const roReading = defineProbe<{ a: number; s: number; t: number }, number>({
  id: 'kinematics.reference-offset/new-reading', concept: 'kinematics.reference-offset', pattern: 'set-value', prompt: 'Zero moved. What does joint 2 read now?', difficulty: 2,
  generate: (r) => { let s = 30, t = 60; do { s = r.pick([30, 45, 60, 90, -30, -45]); t = r.int(-6, 8) * 15; } while (t === s || Math.abs(t - s) > 165 || t === 0); return { a: r.pick([10, 20, 30]), s, t }; },
  scene: ({ a, s, t }) => {
    const B = mulP(u(a + 180), 2.6), E: V2 = [0, 0], T = mulP(u(a + t), 2.2);
    return scene2([-3.4, -3.2, 3.6, 3.4], ground(B), arm([B, E, T]),
      seg(E, mulP(u(a), 3.0), 'fixed', 2, true), txt(mulP(u(a), 3.25), 'old 0', 'fixed', 14),
      seg(E, mulP(u(a + s), 3.0), 'accent', 2, true), txt(mulP(u(a + s), 3.25), 'new 0', 'accent', 14),
      arcE(E, 0.9, Math.min(a, a + t), Math.max(a, a + t), 'given', `old θ₂ = ${dg(t)}`), txt([-1.6, 2.9], `zero shifted ${sdg(s)}`, 'accent', 18));
  },
  widget: () => ({ k: 'value', min: -180, max: 180, step: 5, start: 0, display: 'slider' }),
  truth: ({ s, t }) => t - s,
  tolerance: 2.6,
  reveal: ({ a, s, t }) => [arcE([0, 0], 1.4, Math.min(a + s, a + t), Math.max(a + s, a + t), 'truth', `new θ₂ = ${dg(t - s)}`)],
  hints: ({ a, s, t }) => [
    [ring(mulP(u(a + s), 3.0), 0.45)],
    [note([1.6, -2.7], 'measure from new 0')],
    [arcE([0, 0], 1.4, Math.min(a + s, a + t), Math.max(a + s, a + t), 'hint')],
    [note([1.6, -2.2], 'old − shift')],
  ],
  misconceptions: [
    { test: (v, { s, t }) => Math.abs(v - (t + s)) < 2.6, hint: () => [note([-1.6, -2.7], 'shift goes opposite')] },
    { test: (v, { t }) => Math.abs(v - t) < 2.6, hint: () => [note([-1.6, -2.7], 'the zero moved')] },
  ],
});

const RO_L = [1.6, 1.4, 1.2];
const roPick = defineProbe<{ opts: number[][]; answer: number }, number>({
  id: 'kinematics.reference-offset/simple-home', concept: 'kinematics.reference-offset', pattern: 'pick-picture', prompt: 'Which home puts every joint on an axis?', difficulty: 2,
  generate: (r) => {
    const good = r.pick([[0, 0, 0], [90, 0, 0]]);
    const s = shuffled(r, good, r.shuffle([[0, 90, 0], [45, 0, 0], [30, -60, 60], [90, -90, 0], [0, -90, 90]]).slice(0, 3));
    return { opts: s.options, answer: s.answer };
  },
  scene: () => scene2([-3.4, -2.6, 3.4, 2.6], seg([-3, 0], [3, 0], 'x', 2), seg([0, -2.2], [0, 2.2], 'y', 2), txt([3.1, 0.35], 'x', 'x', 16), txt([0.3, 2.3], 'y', 'y', 16),
    txt([-1.7, 1.6], 'axis point = joint', 'given', 15), pt([0, 0], 'accent', 'q₁', 7)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((q) => { const c = chain(RO_L, q); return card([-2.4, -2.4, 4.6, 4.6], seg([-2.4, 0], [4.6, 0], 'x', 1.5), seg([0, -2.4], [0, 4.6], 'y', 1.5), arm(c.pts, 'given', { opacity: 0.7 }), ...c.pts.slice(0, 3).map((p) => pt(p, 'accent', undefined, 7))); }) }),
  truth: ({ answer }) => answer,
  reveal: ({ opts, answer }) => { const c = chain(RO_L, opts[answer]!); return [truthText([1.6, -1.9], 'all on axes', 16), ...c.pts.slice(0, 3).map((p) => pt(mulP(p, 0.5), 'truth', undefined, 5))]; },
  hints: () => [[ring([0, 0], 0.5)], [note([1.7, -1.6], 'x = 0 or y = 0')], [note([1.7, -2.1], 'check every dot')], [hseg([0, 0], [2.6, 0], 4)]],
  misconceptions: [{ test: (p, { opts }) => opts[p]![1] === 90 || opts[p]![1] === -90, hint: () => [note([-1.7, -2.1], 'a bend lifts joint 3')] }],
});

const RD_L = [2, 1.5, 1];
const roRedef = defineProbe<{ g: number; b: number }, V2>({
  id: 'kinematics.reference-offset/new-home-axis', concept: 'kinematics.reference-offset', pattern: 'place-point', prompt: 'New home pose: where is joint 3’s axis?', difficulty: 2,
  generate: (r) => ({ g: r.pick([0, 0, 90]), b: r.pick([90, -90]) }),
  scene: ({ g, b }) => {
    const c = chain(RD_L, [0, 0, 0]);
    return scene2([-3.2, -3.4, 4.8, 3.8], grid(1, 1), arm(c.pts, 'given', { opacity: 0.6 }), txt([3.6, -0.5], 'old home', 'fixed', 14),
      ...c.pts.slice(0, 3).map((p, i) => txt(addP(p, [0, 0.5]), `q${SUBS[i]}`, 'given', 14)),
      txt([-1.4, 3.3], g ? `new home: θ₁ = 90°, θ₂ = ${sdg(b)}` : `new home: θ₂ = ${sdg(b)}`, 'accent', 18));
  },
  widget: () => ({ k: 'point', start: [3.5, 0], snap: 0.5 }),
  truth: ({ g, b }) => chain(RD_L, [g, b, 0]).pts[2]!,
  tolerance: 0.3,
  reveal: ({ g, b }) => { const c = chain(RD_L, [g, b, 0]); return [arm(c.pts, 'truth', { opacity: 0.6 }), truthPoint(c.pts[2]!, 'new q₃')]; },
  hints: ({ g, b }) => {
    const c = chain(RD_L, [g, 0, 0]), j2 = c.pts[1]!;
    return [
      [ring(j2, 0.45)],
      [...curl(j2, 0.7, g, g + b, 'hint', `bend ${sdg(b)}`)],
      [circ(j2, RD_L[1]!, 'hint', true)],
      [nudge(j2, addP(j2, mulP(u(g + b), 0.9)), 'link 2')],
    ];
  },
  misconceptions: [
    { test: (p, { g, b }) => dst(p, chain(RD_L, [g, -b, 0]).pts[2]!) < 0.3, hint: () => [note([1.6, -3.0], '+ is counter-clockwise')] },
    { test: (p) => dst(p, [3.5, 0]) < 0.3 || dst(p, [2, 0]) < 0.3, hint: () => [note([1.6, -3.0], 'joint 3, bent home')] },
  ],
});
P.push(roReading, roPick, roRedef);

// ═════════════ 19. Denavit–Hartenberg ═════════════
/** DH link transform Rz(φ) · Tz(d) · Tx(a) · Rx(α) (angles in degrees), placed on top of frame g. */
const dhT = (al: number, a: number, d: number, ph: number): Mat => homog(mul(rotZ(ph * D), rotX(al * D)), mulV(rotZ(ph * D), [a, 0, d]));
const LIFT: Mat = homog(identity(3), [0, 0, 0.6]);
/** Axis-name labels just past the x, y, z tips of frame g (skip y with xzOnly). */
const dhTips = (g: Mat, role: El3['role'], sub: string, len: number, xzOnly = false): El3[] => ([0, 1, 2] as const).filter((j) => !xzOnly || j !== 1).map((j) =>
  t3(cl3(ad3(transOf(g) as V3, sc3([g[0]![j]!, g[1]![j]!, g[2]![j]!], len + 0.22))), `${'xyz'[j]}${sub}`, role));
const dhWhich = defineProbe<{ rev: boolean; al: number; a: number; d: number; ph: number; opts: string[]; answer: number }, number>({
  id: 'kinematics.denavit-hartenberg/which-number-moves', concept: 'kinematics.denavit-hartenberg', pattern: 'pick-picture', prompt: 'The joint moves. Which DH number changes?', difficulty: 2,
  generate: (r) => {
    const rev = r() < 0.6, s = shuffled(r, rev ? 'φ' : 'd', ['α', 'a', 'd', 'φ'].filter((x) => x !== (rev ? 'φ' : 'd')));
    return { rev, al: r.pick([90, -90]), a: r.pick([1, 1.5]), d: r.pick([0.6, 1]), ph: r.pick([30, 45]), opts: s.options, answer: s.answer };
  },
  scene: ({ rev, al, a, d, ph }) => {
    const G = mul(LIFT, dhT(al, a, d, ph)), O: V3 = [0, 0, 0.6], F = cl3(ad3(O, [0, 0, d])), v = cam(6.2, [0.5, 0.3, 1.0], -0.9, 0.35);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, f3(LIFT, 'given', 'L₁', 0.6), f3(G, 'given', 'L₂', 0.6),
      { k: 'axis3', point: O, dir: [0, 0, 1], length: 3.4, role: 'accent' },
      { k: 'segment3', a: O, b: F, role: 'fixed', width: 3 }, { k: 'segment3', a: F, b: transOf(G) as V3, role: 'fixed', width: 3 },
      t3(ad3(O, [0.15, 0, d / 2]), 'd'), t3(cl3(ad3(F, sc3(ad3(transOf(G), sc3(F, -1)), 0.5))), 'a'), t3(ad3(transOf(G) as V3, [0, 0, 0.55]), 'α'), t3(ad3(O, [0.45, 0.25, -0.15]), 'φ'),
      rev ? { k: 'path3', role: 'accent', pts: circle3(ad3(O, [0, 0, -0.3]), [0, 0, 1], [0.35, 0, 0], 0, 300, 18) } : { k: 'arrow3', from: ad3(O, [-0.25, 0, -0.4]), to: ad3(O, [-0.25, 0, 0.6]), role: 'accent' },
      hudT(v, -0.7, 0.85, rev ? 'joint 1: hinge' : 'joint 1: slide', 'accent'),
    ], v);
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((s) => card([-1, -1, 1, 1], txt([0, 0], s, 'given', 34))) }),
  truth: ({ answer }) => answer,
  reveal: ({ rev }) => [t3([0, 0, 2.2], rev ? 'φ is the joint' : 'd is the joint', 'truth')],
  hints: ({ rev }) => [
    [ring3([0, 0, 0.6], 0.3)],
    [note3([-1.2, 0, 2.4], rev ? 'turns about z₁' : 'slides along z₁')],
    [note3([-1.2, 0, 1.9], 'd, φ: along/about z₁')],
    [note3([1.4, 0, 2.6], 'a, α: link shape')],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'a' || opts[p] === 'α', hint: () => [note3([1.4, 0, 3.0], 'shape is fixed')] }],
});

const dhPlace = defineProbe<{ al: number; a: number; d: number; ph: number }, Mat>({
  id: 'kinematics.denavit-hartenberg/place-next-frame', concept: 'kinematics.denavit-hartenberg', pattern: 'place-frame', prompt: 'Place frame L₂ from the four numbers.', difficulty: 4,
  generate: (r) => { for (;;) { const p = { al: r.pick([0, 90, -90]), a: r.pick([0, 1, 1]), d: r.pick([0, 0.5, 1]), ph: r.pick([0, 90, -90]) }; if (p.al !== 0 || p.ph !== 0) return p; } },
  scene: ({ al, a, d, ph }) => {
    const v = cam(6, [0.3, 0.3, 1.0], -0.9, 0.4);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, f3(LIFT, 'given', 'L₁', 0.9), { k: 'axis3', point: [0, 0, 0.6], dir: [0, 0, 1], length: 3, role: 'fixed' },
      hudT(v, -0.8, 0.88, `α = ${dg(al)}`, 'accent'), hudT(v, -0.8, 0.76, `a = ${a}`, 'accent'), hudT(v, -0.8, 0.64, `d = ${d}`, 'accent'), hudT(v, -0.8, 0.52, `φ = ${dg(ph)}`, 'accent'),
      hudT(v, 0.45, 0.88, 'order: φ, d, then a, α'),
    ], v);
  },
  widget: () => ({ k: 'frame3', start: LIFT }),
  truth: ({ al, a, d, ph }) => mul(LIFT, dhT(al, a, d, ph)),
  reveal: ({ al, a, d, ph }) => {
    const G = mul(LIFT, dhT(al, a, d, ph)), A1 = mul(LIFT, homog(rotZ(ph * D), [0, 0, d])), A2 = mul(LIFT, homog(rotZ(ph * D), mulV(rotZ(ph * D), [a, 0, d])));
    return [f3(A1, 'fixed', 'after φ, d', 0.6, true), ...(a !== 0 ? [f3(A2, 'fixed', 'after a', 0.6, true)] : []), f3(G, 'truth', undefined, 0.9), ...dhTips(G, 'truth', '₂', 0.9)];
  },
  hints: ({ a, d, ph }) => {
    const A1 = mul(LIFT, homog(rotZ(ph * D), [0, 0, d])), A2 = mul(LIFT, homog(rotZ(ph * D), mulV(rotZ(ph * D), [a, 0, d])));
    return [
      [ring3([0, 0, 0.6], 0.3)],
      [nudge3([0, 0, 0.6], [0, 0, 0.6 + Math.max(d, 0.6)]), note3([-0.9, 0, 1.3], 'φ, d: about/along z')],
      [f3(A1, 'hint', 'after φ, d', 0.7), ...dhTips(A1, 'hint', '', 0.7, true)],
      [a !== 0 ? f3(A2, 'hint', 'after a', 0.7) : note3([0.9, 0, 0.6 + d - 0.5], 'a = 0: no shift'), ...(a !== 0 ? dhTips(A2, 'hint', '', 0.7, true) : []), note3(ad3(transOf(A2) as V3, [0, 0, 0.9]), 'then α about x')],
    ];
  },
  misconceptions: [{
    test: (p, { al, a, d, ph }) => al !== 0 && ph !== 0 && rotationAngle(mul(transpose(rotOf(p)), mul(rotX(al * D), rotZ(ph * D)))) < 12 * D && rotationAngle(mul(transpose(rotOf(p)), mul(rotZ(ph * D), rotX(al * D)))) > 12 * D && d3(transOf(p), transOf(mul(LIFT, dhT(al, a, d, ph)))) < 0.3,
    hint: () => [note3([0, 0, 2.4], 'α about the new x')],
  }],
});

type DhAsk = 'a' | 'd' | 'α';
const dhRead = defineProbe<{ ask: DhAsk; al: number; a: number; d: number; ph: number }, number>({
  id: 'kinematics.denavit-hartenberg/read-a-number', concept: 'kinematics.denavit-hartenberg', pattern: 'set-value', prompt: 'Read the asked DH number off the frames.', difficulty: 3,
  generate: (r) => ({ ask: r.pick<DhAsk>(['a', 'd', 'α']), al: r.pick([90, -90, 45, -45]), a: r.pick([0.5, 1, 1.5, 2]), d: r.pick([0.5, 1, 1.5]), ph: r.pick([0, 30, 60]) }),
  scene: ({ ask, al, a, d, ph }) => {
    const G = mul(LIFT, dhT(al, a, d, ph)), O: V3 = [0, 0, 0.6], F = cl3(ad3(O, [0, 0, d])), v = cam(6.4, [0.4, 0.3, 1.2], -0.9, 0.3);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, f3(LIFT, 'given', 'L₁', 0.6), f3(G, 'given', 'L₂', 0.6),
      { k: 'axis3', point: O, dir: [0, 0, 1], length: 4, role: 'fixed' }, { k: 'axis3', point: transOf(G) as V3, dir: cl3([G[0]![2]!, G[1]![2]!, G[2]![2]!]), length: 2.4, role: 'fixed' },
      { k: 'segment3', a: O, b: F, role: 'fixed', width: 2 }, { k: 'segment3', a: F, b: transOf(G) as V3, role: 'fixed', width: 2 },
      ...Array.from({ length: Math.round(d / 0.5) + 1 }, (_, i): El3 => ({ k: 'point3', at: ad3(O, [-0.13, -0.13, i * 0.5]), role: 'fixed', size: 0.03 })),
      ...Array.from({ length: Math.round(a / 0.5) + 1 }, (_, i): El3 => ({ k: 'point3', at: ad3(F, sc3([Math.cos(ph * D), Math.sin(ph * D), 0], i * 0.5)), role: 'fixed', size: 0.03 })),
      hudT(v, -0.75, 0.86, `find ${ask}`, 'accent'), hudT(v, -0.75, 0.72, 'dots every 0.5', 'fixed'),
    ], v);
  },
  widget: ({ ask }) => (ask === 'α' ? { k: 'value', min: -180, max: 180, step: 15, start: 0, display: 'slider' } : { k: 'value', min: 0, max: 2.5, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ ask, al, a, d }) => (ask === 'a' ? a : ask === 'd' ? d : al),
  reveal: ({ ask, al, a, d, ph }) => { const G = mul(LIFT, dhT(al, a, d, ph)), F: V3 = [0, 0, 0.6 + d]; return [ask === 'd' ? { k: 'segment3', a: [0, 0, 0.6], b: F, role: 'truth', width: 5 } : ask === 'a' ? { k: 'segment3', a: F, b: transOf(G) as V3, role: 'truth', width: 5 } : { k: 'path3', role: 'truth', pts: circle3(transOf(G) as V3, cl3([G[0]![0]!, G[1]![0]!, G[2]![0]!]), [0, 0, 0.6], 0, al, 10) }, t3(ad3(transOf(G) as V3, [0, 0, 0.9]), `${ask} = ${ask === 'α' ? dg(al) : n(ask === 'a' ? a : d)}`, 'truth')]; },
  hints: ({ ask, al, a, d, ph }) => {
    const G = mul(LIFT, dhT(al, a, d, ph)), O: V3 = [0, 0, 0.6], F: V3 = [0, 0, 0.6 + d], P = transOf(G) as V3;
    const mid = ask === 'd' ? ad3(O, [0, 0, d / 2]) : ask === 'a' ? cl3(sc3(ad3(F, P), 0.5)) : P;
    return [
      [ring3(mid, 0.25)],
      [note3(ad3(mid, [0, 0, 0.45]), ask === 'd' ? 'along z₁' : ask === 'a' ? 'along x₂' : 'about x₂')],
      [ask === 'α' ? { k: 'path3', role: 'hint', pts: [ad3(P, [0, 0, 0.6]), P, ad3(P, sc3([G[0]![2]!, G[1]![2]!, G[2]![2]!], 0.6))] } : { k: 'segment3', a: ask === 'd' ? O : F, b: ask === 'd' ? F : P, role: 'hint', width: 4 }],
      [note3(ad3(mid, [0, 0, -0.4]), ask === 'α' ? 'z₁ to z₂' : 'count the dots')],
    ];
  },
  misconceptions: [{ test: (v, { ask, al }) => ask === 'α' && v === -al, hint: () => [note3([0, 0, 2.6], 'right-hand about x₂')] }],
});
/** The DH rule itself: L₂'s origin at the foot of the common normal on z₂, x along that normal, z along z₂ — which is why 4 numbers suffice. */
const dhNormal = defineProbe<{ al: number; a: number; d: number; ph: number }, Mat>({
  id: 'kinematics.denavit-hartenberg/common-normal', concept: 'kinematics.denavit-hartenberg', pattern: 'place-frame', prompt: 'Place L₂ by the DH rules.', difficulty: 4,
  generate: (r) => ({ al: r.pick([45, 60, 90, -45, -60, -90]), a: r.pick([1, 1.5]), d: r.pick([0.5, 1, 1.5]), ph: r.pick([0, 30, 60, 90, -30, -60]) }),
  scene: ({ al, a, d, ph }) => {
    const G = mul(LIFT, dhT(al, a, d, ph)), P = transOf(G) as V3, z2 = cl3([G[0]![2]!, G[1]![2]!, G[2]![2]!]), v = cam(6.6, [0.4, 0.3, 1.2], -0.9, 0.32);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, f3(LIFT, 'given', 'L₁', 0.6),
      { k: 'axis3', point: [0, 0, 1.6], dir: [0, 0, 1], length: 3.6, role: 'accent', arrow: true, label: 'z₁' },
      { k: 'axis3', point: P, dir: z2, length: 4.4, role: 'accent', arrow: true, label: 'z₂' },
      hudT(v, -0.75, 0.86, 'origin, x, z?', 'accent'), hudT(v, -0.75, 0.72, 'DH rules', 'given'),
    ], v);
  },
  widget: () => ({ k: 'frame3', start: LIFT }),
  truth: ({ al, a, d, ph }) => mul(LIFT, dhT(al, a, d, ph)),
  reveal: ({ al, a, d, ph }) => {
    const G = mul(LIFT, dhT(al, a, d, ph)), P = transOf(G) as V3, F: V3 = [0, 0, 0.6 + d];
    return [f3(G, 'truth', undefined, 0.8), ...dhTips(G, 'truth', '₂', 0.8),
      { k: 'segment3', a: F, b: P, role: 'truth', width: 4 }, t3(cl3(ad3(sc3(ad3(F, P), 0.5), [0, 0, 0.2])), `a = ${a}`, 'truth'),
      { k: 'segment3', a: [0, 0, 0.6], b: F, role: 'truth', width: 4 }, t3([-0.35, 0, 0.6 + d / 2], `d = ${d}`, 'truth'),
      t3(ad3(P, [0, 0, -0.45]), `φ = ${dg(ph)}, α = ${dg(al)}`, 'truth'), t3([0, 0, 3.4], 'no y moves', 'truth')];
  },
  hints: ({ al, a, d, ph }) => {
    const G = mul(LIFT, dhT(al, a, d, ph)), P = transOf(G) as V3, z2: V3 = cl3([G[0]![2]!, G[1]![2]!, G[2]![2]!]), F: V3 = [0, 0, 0.6 + d];
    return [
      [ring3([0, 0, 2.6], 0.22), ring3(cl3(ad3(P, sc3(z2, 1.3))), 0.22)],
      [note3([-1.0, 0, 3.0], 'x₂ ⟂ z₁ and z₂')],
      [{ k: 'segment3', a: F, b: P, role: 'hint', width: 4 }, note3(cl3(ad3(sc3(ad3(F, P), 0.5), [0, 0, 0.3])), 'shortest link')],
      [{ k: 'arrow3', from: P, to: cl3(ad3(P, sc3(z2, 0.8))), role: 'hint', label: 'z₂ here' }, { k: 'arrow3', from: P, to: cl3(ad3(P, sc3(ad3(P, sc3(F, -1)), 0.8 / a))), role: 'hint', label: 'x₂' }],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => d3(transOf(p), [0, 0, 0.6 + d]) < 0.3, hint: () => [note3([0, 0, 3.8], 'origin sits on z₂')] },
    { test: (p, { al, a, d, ph }) => { const G = mul(LIFT, dhT(al, a, d, ph)); return d3(transOf(p), transOf(G)) < 0.3 && p[0]![0]! * G[0]![0]! + p[1]![0]! * G[1]![0]! + p[2]![0]! * G[2]![0]! < -0.7; }, hint: () => [note3([0, 0, 3.8], 'x points from z₁ to z₂')] },
  ],
});
P.push(dhWhich, dhPlace, dhRead, dhNormal);

// ═════════════ 20. DH to twists ═════════════
const d2tAxis = defineProbe<{ o: V2; be: number; q: V2 }, V2>({
  id: 'kinematics.dh-to-twists/axis-to-base', concept: 'kinematics.dh-to-twists', pattern: 'place-point', prompt: 'Place the L₂ axis point in base coordinates.', difficulty: 3,
  generate: (r) => { let o: V2; do o = [r.int(-2, 2), r.int(-2, 2)]; while (lenP(o) < 1); return { o, be: r.pick([0, 90, 180, -90]), q: [r.pick([1, 2]), r.pick([-1, 0, 1])] }; },
  scene: ({ o, be, q }) => scene2([-4.6, -4.6, 4.6, 4.6], grid(1, 1), fr(pose([0, 0], 0), 'fixed', 'S', 0.8), fr(pose(o, be), 'given', 'L₂', 1.0),
    txt([-2.6, 4.1], `q = (${q[0]}, ${q[1]}) in L₂`, 'accent', 20), txt([2.6, 4.1], 'at θ = 0', 'fixed', 16)),
  widget: ({ o }) => ({ k: 'point', start: o, snap: 0.5 }),
  truth: ({ o, be, q }) => clP(addP(o, rotP(q, be))),
  tolerance: 0.3,
  reveal: ({ o, be, q }) => { const p = clP(addP(o, rotP(q, be))); return [truthArrow(o, addP(o, rotP([q[0], 0], be))), truthArrow(addP(o, rotP([q[0], 0], be)), p), truthPoint(p, 'q in S')]; },
  hints: ({ o, be, q }) => [
    [ring(o, 0.5)],
    [nudge(o, addP(o, mulP(u(be), 1.2)), 'L₂’s x')],
    [arr(o, addP(o, rotP([q[0], 0], be)), 'hint', `${q[0]} along x`)],
    [nudge(addP(o, rotP([q[0], 0], be)), addP(o, rotP([q[0], q[1] === 0 ? 0.01 : 0.6 * Math.sign(q[1])], be)), q[1] === 0 ? 'then 0' : 'then along y')],
  ],
  misconceptions: [{ test: (p, { o, be, q }) => dst(p, q) < 0.3 && dst(q, addP(o, rotP(q, be))) > 0.5, hint: () => [note([2.6, -4.1], 'use L₂’s axes')] }],
});

const d2tCount = defineProbe<{ m: number; ask: 'link' | 'twist'; q: number[] }, number>({
  id: 'kinematics.dh-to-twists/how-many-frames', concept: 'kinematics.dh-to-twists', pattern: 'count', prompt: 'How many frames does this method need?', difficulty: 2,
  generate: (r) => { const m = r.int(2, 5); return { m, ask: r() < 0.6 ? 'link' : 'twist', q: Array.from({ length: m }, (_, i) => (i === 0 ? 60 : (i % 2 ? -1 : 1) * r.int(3, 5) * 10)) }; },
  scene: ({ m, ask, q }) => {
    const L = Array.from({ length: m }, () => 4.6 / m + 0.3), c = chain(L, q), v = viewOf(c.pts, 1.4, 8, 6);
    return scene2(v, arm(c.pts), txt([v[0] + 2.4, v[3] - 0.6], ask === 'link' ? 'link frames?' : 'frames for twists?', 'accent', 22), txt([v[0] + 2.4, v[3] - 1.2], `${m} joints`, 'given', 16));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ m, ask }) => (ask === 'link' ? m + 1 : 2),
  reveal: ({ m, ask, q }) => {
    const L = Array.from({ length: m }, () => 4.6 / m + 0.3), c = chain(L, q), hd = (i: number) => q.slice(0, i).reduce((s, x) => s + x, 0);
    return ask === 'link' ? [fr(pose(c.pts[0]!, 0), 'truth', 'S', 0.5), ...c.pts.slice(1, -1).map((p, i) => fr(pose(p, hd(i + 2)), 'truth', undefined, 0.4)), truthFrame(poseAt(c), 'T')]
      : [fr(pose(c.pts[0]!, 0), 'truth', 'S', 0.6), truthFrame(poseAt(c), 'T')];
  },
  hints: ({ m, ask, q }) => {
    const L = Array.from({ length: m }, () => 4.6 / m + 0.3), c = chain(L, q), v = viewOf(c.pts, 1.4, 8, 6);
    return ask === 'link'
      ? [c.pts.slice(1).map((p, i) => ring(mulP(addP(p, c.pts[i]!), 0.5), 0.35)), [note([v[2] - 2, v[1] + 1.0], 'one per link')], [note([v[2] - 2, v[1] + 0.5], 'base link counts')], [txt(addP(c.pts[0]!, [-0.6, -0.4]), '0', 'hint', 16), ...c.pts.slice(1).map((p, i) => txt(addP(mulP(addP(p, c.pts[i]!), 0.5), [0, 0.45]), String(i + 1), 'hint', 16))]]
      : [[ring(c.pts[0]!, 0.5), ring(c.tip, 0.5)], [note([v[2] - 2, v[1] + 1.0], 'twists live in S')], [note([v[2] - 2, v[1] + 0.5], 'plus the tool')], [fr(pose(c.pts[0]!, 0), 'hint', undefined, 0.5)]];
  },
  misconceptions: [
    { test: (v, { m, ask }) => ask === 'link' && v === m, hint: ({ m, q }) => { const v = viewOf(chain(Array.from({ length: m }, () => 4.6 / m + 0.3), q).pts, 1.4, 8, 6); return [note([v[0] + 2.4, v[1] + 0.5], 'link 0 counts too')]; } },
    { test: (v, { m, ask }) => ask === 'twist' && v >= m, hint: ({ m, q }) => { const v = viewOf(chain(Array.from({ length: m }, () => 4.6 / m + 0.3), q).pts, 1.4, 8, 6); return [note([v[0] + 2.4, v[1] + 0.5], 'only S and T')]; } },
  ],
});

type SlCard = 'ok' | 'local' | 'back' | 'perp';
const slideDir = (m: SlCard, be: number, ax: number): V2 => {
  const dl: V2 = ax === 0 ? [1, 0] : [0, 1];
  return m === 'ok' ? rotP(dl, be) : m === 'local' ? dl : m === 'back' ? rotP(dl, -be) : rotP(perpP(dl), be);
};
const d2tSlide = defineProbe<{ be: number; ax: number; opts: SlCard[]; answer: number }, number>({
  id: 'kinematics.dh-to-twists/slide-in-base', concept: 'kinematics.dh-to-twists', pattern: 'pick-picture', prompt: 'Which arrow is the slide’s twist in S?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const be = r.pick([30, 45, 60, 120, 135, -45, -60]), ax = r.int(0, 1);
      const ms: SlCard[] = ['ok', 'local', 'back', 'perp'], ds = ms.map((m) => angOf(slideDir(m, be, ax)));
      if (ds.every((a, i) => ds.every((b, k) => k <= i || adiff(a, b) > 25))) { const s = shuffled<SlCard>(r, 'ok', ['local', 'back', 'perp']); return { be, ax, opts: s.options, answer: s.answer }; }
    }
  },
  scene: ({ be, ax }) => {
    const P: V2 = [2.0, 1.2];
    return scene2([-2.6, -2.4, 4.6, 3.4], grid(1), fr(pose([0, 0], 0), 'fixed', 'S', 1.0), fr(pose(P, be), 'given', 'L', 1.0),
      txt(addP(P, rotP([1.25, 0.2], be)), 'x_L', 'given', 15), txt(addP(P, rotP([-0.2, 1.25], be)), 'y_L', 'given', 15),
      txt([1.0, 2.9], `slide v = ${ax === 0 ? '(1, 0)' : '(0, 1)'} in L`, 'accent', 20));
  },
  widget: ({ be, ax, opts }) => ({ k: 'choice', options: opts.map((m) => card([-1.7, -1.7, 1.7, 1.7], seg([-1.6, 0], [1.6, 0], 'fixed', 1), seg([0, -1.6], [0, 1.6], 'fixed', 1), arr([0, 0], mulP(slideDir(m, be, ax), 1.3), 'accent', undefined, 4))) }),
  truth: ({ answer }) => answer,
  reveal: ({ be, ax }) => { const P: V2 = [2.0, 1.2], dl = slideDir('ok', be, ax); return [truthArrow(addP(P, mulP(dl, 0.2)), addP(P, mulP(dl, 1.6)), 'slide'), truthArrow([0, 0], mulP(dl, 1.5), 'v in S'), arcE([0, 0], 1.0, Math.min(0, be), Math.max(0, be), 'truth', dg(be))]; },
  hints: ({ be, ax }) => { const P: V2 = [2.0, 1.2], dl = slideDir('ok', be, ax); return [
    [ring([2.0, 1.2], 0.5)],
    [note([1.0, -1.6], 'turn by L’s angle')],
    [arcE([0, 0], 1.3, Math.min(0, be), Math.max(0, be), 'hint', dg(be)), note([1.0, -2.1], 'v_S = R v_L')],
    [arr(addP(P, mulP(dl, 0.2)), addP(P, mulP(dl, 1.6)), 'hint', `along ${ax === 0 ? 'x_L' : 'y_L'}`, 3)],
  ]; },
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'local', hint: () => [note([3.4, -1.6], 'L is turned')] }],
});
/** Each link transform is a joint turn written in the previous link frame, then that link's home offset: g = e^(ξ̂θ) g(0), alternating along the chain. */
const ALT_TILES = [
  ['e^(ξ̂₀₁θ₁)', 'g_{l₀l₁}(0)', 'e^(ξ̂₁₂θ₂)', 'g_{l₁l₂}(0)', 'g_{l₂t}'],
  ['g_{sl₁}(θ₁)', 'e^(ξ̂₁₂θ₂)', 'g_{l₁l₂}(0)', 'e^(ξ̂₂₃θ₃)', 'g_{l₂l₃}(0)'],
];
const d2tAlt = defineProbe<{ v: number; shown: number[] }, number[]>({
  id: 'kinematics.dh-to-twists/alternating-order', concept: 'kinematics.dh-to-twists', pattern: 'order-steps', prompt: 'Order the factors of the link chain.', difficulty: 3,
  generate: (r) => ({ v: r.int(0, 1), shown: scramble(r, 5) }),
  scene: ({ v }) => {
    const L = v === 0 ? [2.2, 1.6] : [1.8, 1.4, 1.1], c = chain(L, L.map(() => 0)), lab = v === 0 ? ['S = L₀', 'L₁', 'L₂'] : ['S', 'L₁', 'L₂', 'L₃'];
    return scene2([-1.2, -2.4, 5.6, 2.6], arm(c.pts), ...c.pts.map((p, i) => fr(pose(p, 0), i === 0 ? 'fixed' : 'given', undefined, 0.45)),
      ...c.pts.map((p, i) => txt(addP(p, [0.05, -0.55]), lab[i]!, 'given', 14)),
      ...c.pts.slice(v === 0 ? 0 : 1, -1).map((p, i) => txt(addP(p, [0, 0.75]), `ξ${['₁', '₂', '₃'][i + v]}`, 'accent', 18)),
      txt([2.2, -1.6], v === 0 ? 'g_st(θ) = ? ? ? ? ?' : 'g_{sl₃}(θ) = ? ? ? ? ?', 'accent', 20), txt([2.2, 2.2], 'ξ in previous frame', 'fixed', 13));
  },
  widget: ({ v, shown }) => ({ k: 'order', tiles: shown.map((x) => ALT_TILES[v]![x]!) }),
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!),
  reveal: ({ v }) => [truthText([2.2, -2.1], ALT_TILES[v]!.join(' '), 17)],
  hints: ({ v }) => {
    const L = v === 0 ? [2.2, 1.6] : [1.8, 1.4, 1.1], c = chain(L, L.map(() => 0));
    return [
      [ring([0, 0], 0.5)],
      [nudge([0, 1.3], [2.5, 1.3], 'base → tip')],
      [note([2.2, 1.7], 'turn, then offset')],
      [note([2.2, -2.1], `${ALT_TILES[v]![0]} ${ALT_TILES[v]![1]} …`), ...c.pts.slice(1, 3).map((p) => ring(p, 0.35))],
    ];
  },
  misconceptions: [{
    test: (p, { v, shown }) => { const pos = (t: number) => p.findIndex((j) => shown[j] === t); return v === 0 ? pos(1) < pos(0) || pos(3) < pos(2) : pos(2) < pos(1) || pos(4) < pos(3); },
    hint: () => [note([2.2, 1.2], 'joint turn, then offset')],
  }],
});
P.push(d2tAxis, d2tCount, d2tSlide, d2tAlt);

// ═════════════ 21. planar chain FK ═════════════
const pcTip = defineProbe<{ L: number[]; q: number[] }, V2>({
  id: 'kinematics.planar-chain-fk/three-link-tip', concept: 'kinematics.planar-chain-fk', pattern: 'place-point', prompt: 'Add the link arrows. Where is the tip?', difficulty: 3,
  generate: (r) => { let L: number[]; do L = [r.pick([1.5, 2]), r.pick([1, 1.5]), r.pick([0.5, 1])]; while (L.reduce((s, x) => s + x, 0) > 4.5); return { L, q: [r.pick([0, 30, 45, 60, 90]), r.sign() * r.pick([30, 45, 60, 90]), r.sign() * r.pick([30, 45, 90])] }; },
  scene: ({ L, q }) => scene2([-4.8, -4.8, 4.8, 4.8], grid(1, 1), ghostArm(chain(L, [0, 0, 0]).pts, 0.3), ...angleText([-3.2, 4.2], q, 18), txt([2.6, 4.2], `L = ${L.join(', ')}`, 'given', 16)),
  widget: ({ L }) => ({ k: 'point', start: [L.reduce((s, x) => s + x, 0), 0], snap: 0.1 }),
  truth: ({ L, q }) => chain(L, q).tip,
  tolerance: 0.3,
  reveal: ({ L, q }) => { const c = chain(L, q); return [...c.pts.slice(1).map((p, i) => truthArrow(c.pts[i]!, p)), truthPoint(c.tip, 'tip')]; },
  hints: ({ L, q }) => {
    const c = chain(L, q);
    return [
      [box([-3.2, 3.6], 2.6, 1.9)],
      [nudge([0, 0], mulP(u(q[0]!), 1.0), 'θ₁')],
      [arr([0, 0], c.pts[1]!, 'hint', undefined, 3), arr(c.pts[1]!, c.pts[2]!, 'hint', `at ${dg(q[0]! + q[1]!)}`, 3)],
      [seg(c.pts[2]!, addP(c.pts[2]!, mulP(u(q[0]! + q[1]! + q[2]!), 0.5)), 'hint', 2, true), note(addP(c.pts[2]!, mulP(u(q[0]! + q[1]! + q[2]!), 0.9)), `at ${dg(q[0]! + q[1]! + q[2]!)}`, 14)],
    ];
  },
  misconceptions: [{ test: (p, { L, q }) => dst(p, L.reduce<V2>((acc, l, i) => addP(acc, mulP(u(q[i]!), l)), [0, 0])) < 0.3, hint: () => [note([0, -4.2], 'angles add up')] }],
});

const PJ_L = [2, 1.5, 1];
const pcJoint1 = defineProbe<{ q: number[]; dq: number }, Pose2>({
  id: 'kinematics.planar-chain-fk/joint1-swing', concept: 'kinematics.planar-chain-fk', pattern: 'place-frame', prompt: 'Joint 1 turns, others hold. Tool frame?', difficulty: 2,
  generate: (r) => ({ q: [r.pick([0, 20, 40, 60]), -r.int(3, 6) * 10, r.sign() * r.int(3, 6) * 10], dq: r.sign() * r.pick([30, 45, 60, 90]) }),
  scene: ({ q, dq }) => { const c = chain(PJ_L, q); return scene2([-4.6, -4.6, 4.6, 4.6], grid(1, 1), arm(c.pts), fr(poseAt(c), 'given', 'T', 0.6), ...curl([0, 0], 0.7, q[0]! + 10, q[0]! + 10 + dq, 'accent', `joint 1 ${sdg(dq)}`)); },
  widget: ({ q }) => ({ k: 'frame', start: poseAt(chain(PJ_L, q)), snap: { pos: 0.1, ang: 5 * D } }),
  truth: ({ q, dq }) => poseAt(chain(PJ_L, [q[0]! + dq, q[1]!, q[2]!])),
  tolerance: 0.3,
  reveal: ({ q, dq }) => { const c = chain(PJ_L, [q[0]! + dq, q[1]!, q[2]!]); return [arm(c.pts, 'truth', { opacity: 0.5 }), truthFrame(poseAt(c), 'T')]; },
  hints: ({ q, dq }) => {
    const t = chain(PJ_L, q).tip;
    return [
      [ring([0, 0], 0.5)],
      [...curl([0, 0], 1.3, q[0]!, q[0]! + dq, 'hint', 'whole arm turns')],
      [circ([0, 0], lenP(t), 'hint', true)],
      [fr(poseAt(chain(PJ_L, [q[0]! + dq / 2, q[1]!, q[2]!])), 'hint', 'halfway', 0.5)],
    ];
  },
  misconceptions: [{ test: (p, { q, dq }) => { const t = chain(PJ_L, [q[0]! + dq, q[1]!, q[2]!]); return Math.hypot(p.x - t.tip[0], p.y - t.tip[1]) < 0.3 && adiff(p.t / D, t.head) > 10; }, hint: () => [note([0, -4.1], 'heading turns too')] }],
});

const pcHeading = defineProbe<{ q: number[] }, number>({
  id: 'kinematics.planar-chain-fk/tool-heading', concept: 'kinematics.planar-chain-fk', pattern: 'set-angle', prompt: 'Point the tool’s x-axis: which heading?', difficulty: 2,
  generate: (r) => { let q: number[]; do q = [r.pick([15, 30, 45, 60, 90]), r.sign() * r.pick([15, 30, 45, 60]), r.sign() * r.pick([10, 20, 30, 45])]; while (adiff(q[0]! + q[1]! + q[2]!, 180) < 20 || adiff(q[2]!, q[0]! + q[1]! + q[2]!) < 15); return { q }; },
  scene: ({ q }) => {
    const C: V2 = [3.2, 1.6];
    return scene2([-1.2, -2.2, 5.4, 3.6], ghostArm(chain([1.6, 1.2, 0.8], [0, 0, 0]).pts, 0.35), txt([1.6, -0.6], 'home', 'fixed', 14),
      txt([1.0, 3.1], `θ = (${q.map(dg).join(', ')})`, 'accent', 22), circ(C, 1.2, 'fixed'), seg(C, addP(C, [1.5, 0]), 'fixed', 1.5, true), txt([4.75, 0.7], 'tool x?', 'given', 15), pt(C, 'given', undefined, 4));
  },
  widget: () => ({ k: 'angle', center: [3.2, 1.6], start: Math.PI, radius: 1.2, snap: 5 * D }),
  truth: ({ q }) => wrapD(q[0]! + q[1]! + q[2]!) * D,
  reveal: ({ q }) => [truthArrow([3.2, 1.6], addP([3.2, 1.6], mulP(u(q[0]! + q[1]! + q[2]!), 1.3)), dg(wrapD(q[0]! + q[1]! + q[2]!)))],
  hints: ({ q }) => [
    [box([1.0, 3.1], 5.8, 0.8)],
    [note([1.0, 2.4], 'angles add up')],
    [arcE([3.2, 1.6], 0.6, Math.min(0, q[0]! + q[1]!), Math.max(0, q[0]! + q[1]!), 'hint', dg(q[0]! + q[1]!))],
    [note([1.0, -1.6], `${dg(q[0]!)} + ${dg(q[1]!)} = ${dg(q[0]! + q[1]!)}`)],
  ],
  misconceptions: [{ test: (p, { q }) => adiff(p / D, q[2]!) < 8, hint: () => [note([1.0, -1.1], 'all joints count')] }],
});
P.push(pcTip, pcJoint1, pcHeading);

// ═════════════ 22. workspace ═════════════
type HingeCard = 'ok' | 'same' | 'inward' | 'disk';
const hingeFrames = (m: HingeCard, L: number, tau: number, role: Role = 'accent'): El2[] =>
  Array.from({ length: 8 }, (_, k) => {
    const a = k * 45, rr = m === 'disk' ? [L, L * 0.45, L * 0.75][k % 3]! : L;
    const h = m === 'same' ? tau : m === 'inward' ? a + tau + 180 : a + tau;
    return fr(pose(mulP(u(a), rr), h), role, undefined, 0.55);
  });
const wsHinge = defineProbe<{ L: number; tau: number; opts: HingeCard[]; answer: number }, number>({
  id: 'kinematics.workspace/one-hinge-poses', concept: 'kinematics.workspace', pattern: 'pick-picture', prompt: 'Which picture shows all its tool poses?', difficulty: 2,
  generate: (r) => { const s = shuffled<HingeCard>(r, 'ok', ['same', 'inward', 'disk']); return { L: r.pick([2, 2.5]), tau: r.pick([0, 90, -90]), opts: s.options, answer: s.answer }; },
  scene: ({ L, tau }) => scene2([-3.6, -3.6, 3.6, 3.6], grid(1), arm([[0, 0], mulP(u(30), L)]), fr(pose(mulP(u(30), L), 30 + tau), 'given', 'T', 0.7), ...curl([0, 0], 0.7, 40, 320, 'accent', 'turns fully')),
  widget: ({ L, tau, opts }) => ({ k: 'choice', options: opts.map((m) => card([-3.4, -3.4, 3.4, 3.4], pt([0, 0], 'given', undefined, 5), ...hingeFrames(m, L, tau))) }),
  truth: ({ answer }) => answer,
  reveal: ({ L, tau }) => hingeFrames('ok', L, tau, 'truth'),
  hints: ({ L, tau }) => [
    [ring(mulP(u(30), L), 0.6)],
    [note([0, -2.6], 'frame rides along')],
    [arm([[0, 0], mulP(u(120), L)], 'hint', { opacity: 0.6 }), fr(pose(mulP(u(120), L), 120 + tau), 'hint', undefined, 0.6)],
    [note([0, -3.1], tau === 0 ? 'x along the link' : 'fixed to link')],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'same', hint: () => [note([0, 3.1], 'the frame turns')] }],
});

const WT_L = [2, 1.5];
const wsTargets = defineProbe<{ c: { x: number; y: number; h: number; ok: boolean }[] }, number[]>({
  id: 'kinematics.workspace/reachable-frames', concept: 'kinematics.workspace', pattern: 'pick-picture', prompt: 'Pick every tool frame the arm can reach.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const c = Array.from({ length: 4 }, () => {
        const kind = r.pick(['ok', 'ok', 'head', 'far']);
        const t = poseAt(chain(WT_L, [r.int(0, 11) * 30, r.sign() * r.pick([45, 60, 90, 120])]));
        if (kind === 'ok') return { x: cl(t.x), y: cl(t.y), h: cl(t.t / D), ok: true };
        if (kind === 'head') return { x: cl(t.x), y: cl(t.y), h: cl(t.t / D + r.pick([-90, 90, 180, 120])), ok: false };
        const a = r.int(0, 11) * 30 + 15, R = r.pick([3.9, 4.1]); return { x: cl(R * Math.cos(a * D)), y: cl(R * Math.sin(a * D)), h: r.int(0, 7) * 45, ok: false };
      });
      const valid = c.every((q) => { const e = Math.abs(dst([q.x, q.y], mulP(u(q.h), WT_L[1]!)) - WT_L[0]!); return q.ok ? e < 1e-6 : e > 0.4; });
      if (valid && c.some((q) => q.ok) && c.some((q) => !q.ok)) return { c };
    }
  },
  scene: () => { const c = chain(WT_L, [50, -80]); return scene2([-4.4, -3, 4.4, 4.4], grid(1), arm(c.pts), fr(poseAt(c), 'given', 'T', 0.7), txt([-2.4, 3.9], `L₁ = ${WT_L[0]}, L₂ = ${WT_L[1]}`, 'given', 16), txt([2.4, 3.9], 'tool x = link 2', 'accent', 16)); },
  widget: ({ c }) => ({ k: 'pick', options: c.map((q) => card([-4.4, -4.4, 4.4, 4.4], grid(1), ground([0, 0]), fr(pose([q.x, q.y], q.h), 'accent', undefined, 0.9))) }),
  truth: ({ c }) => c.map((q, i) => (q.ok ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -2.5], 'elbow circle test', 18), circ([0, 0], WT_L[0]!, 'truth', true)],
  hints: () => {
    const c = chain(WT_L, [50, -80]);
    return [
      [ring(c.tip, 0.6)],
      [note([-3.4, 1.2], 'x points along link 2')],
      [circ([0, 0], WT_L[0]!, 'hint', true), note([-2.4, -1.9], 'elbow circle', 14)],
      [arr(c.tip, c.pts[1]!, 'hint', 'back by L₂')],
    ];
  },
  misconceptions: [{ test: (p, { c }) => p.some((i) => !c[i]!.ok && Math.hypot(c[i]!.x, c[i]!.y) < 3.6), hint: () => [note([0, -2.6], 'heading must fit')] }],
});

const wsHeading = defineProbe<{ p: V2; h1: number; h2: number; s: number }, number>({
  id: 'kinematics.workspace/heading-that-fits', concept: 'kinematics.workspace', pattern: 'set-angle', prompt: 'Aim the tool so the arm reaches it.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const t1 = r.int(0, 11) * 30, t2 = r.sign() * r.pick([60, 90, 120]), p = chain(WT_L, [t1, t2]).tip;
      const a = twoLinkIK(WT_L[0]!, WT_L[1]!, p[0], p[1], true)!, b = twoLinkIK(WT_L[0]!, WT_L[1]!, p[0], p[1], false)!;
      const h1 = cl(wrapD((a[0] + a[1]) / D)), h2 = cl(wrapD((b[0] + b[1]) / D)), s = r.pick([0, 90, 180, -90]);
      if (Math.abs(p[0]) > 3.4 || Math.abs(p[1]) > 3.2) continue;
      if (adiff(h1 + 60, h2) < 14 || adiff(s, h1) < 30 || adiff(s, h2) < 30) continue;
      return { p: clP(p), h1, h2, s };
    }
  },
  scene: ({ p }) => scene2([-4.2, -4.2, 4.2, 4.2], grid(1, 1), ground([0, 0]), circ([0, 0], 0.15, 'given', false, true), pt(p, 'accent', 'target', 7),
    txt([-2.4, 3.8], `L₁ = ${WT_L[0]}, L₂ = ${WT_L[1]}`, 'given', 16), txt([2.4, 3.8], 'tool x = link 2', 'given', 15)),
  widget: ({ p, s }) => ({ k: 'angle', center: p, start: s * D, radius: 1.0, snap: 5 * D }),
  truth: ({ h1 }) => h1 * D,
  judge: (a, { h1, h2 }) => { const e = Math.min(adiff(a / D, h1), adiff(a / D, h2)) * D; return { ok: e <= 8 * D, err: e }; },
  reveal: ({ p, h1, h2 }) => {
    const a = twoLinkIK(WT_L[0]!, WT_L[1]!, p[0], p[1], true)!, b = twoLinkIK(WT_L[0]!, WT_L[1]!, p[0], p[1], false)!;
    return [arm(chain(WT_L, [a[0] / D, a[1] / D]).pts, 'truth', { opacity: 0.6 }), arm(chain(WT_L, [b[0] / D, b[1] / D]).pts, 'truth', { opacity: 0.4 }), truthArrow(p, addP(p, mulP(u(h1), 1.0)), dg(h1)), truthArrow(p, addP(p, mulP(u(h2), 1.0)), dg(h2))];
  },
  hints: ({ p }) => {
    const a = twoLinkIK(WT_L[0]!, WT_L[1]!, p[0], p[1], true)!, e = chain(WT_L, [a[0] / D, a[1] / D]).pts[1]!;
    return [
      [ring(p, 0.45)],
      [circ([0, 0], WT_L[0]!, 'hint', true), note([0, -WT_L[0]! - 0.35], 'elbow on this', 14)],
      [circ(p, WT_L[1]!, 'hint', true)],
      [mark(e, 'elbow')],
    ];
  },
  misconceptions: [{ test: (a, { p }) => adiff(a / D, angOf(p)) < 8, hint: () => [note([0, -3.8], 'not straight out')] }],
});
P.push(wsHinge, wsTargets, wsHeading);

// ═════════════ 23. reachable workspace ═════════════
const rwRadii = defineProbe<{ L: number[]; q: number[] }, [number, number]>({
  id: 'kinematics.reachable-workspace/inner-outer', concept: 'kinematics.reachable-workspace', pattern: 'mark-interval', prompt: 'Mark the tip’s reachable distances from the base.', difficulty: 2,
  generate: (r) => { let L: number[]; do L = [r.pick([2, 2.5, 3, 3.5]), r.pick([0.5, 1, 1.5, 2])]; while (Math.abs(L[0]! - L[1]!) < 0.5 || L[0]! + L[1]! > 5.5); return { L, q: [r.pick([60, 75, 90, 105]), r.sign() * r.pick([60, 90])] }; },
  scene: ({ L, q }) => scene2([-0.8, -2.2, 6.6, 5.4], { k: 'numberline', from: 0, to: 6, step: 0.5, role: 'fixed' }, arm(chain(L, q).pts),
    txt([4.4, 4.8], `L₁ = ${L[0]}, L₂ = ${L[1]}`, 'given', 18), txt([4.6, -1.4], 'distance from base', 'fixed', 14)),
  widget: () => ({ k: 'interval', min: 0, max: 6, step: 0.5 }),
  truth: ({ L }) => [Math.abs(L[0]! - L[1]!), L[0]! + L[1]!],
  reveal: ({ L }) => [{ k: 'interval', a: Math.abs(L[0]! - L[1]!), b: L[0]! + L[1]!, y: 0.6, role: 'truth' }, arm(chain(L, [0, 0]).pts, 'truth', { opacity: 0.4 }), arm(chain(L, [0, 180]).pts, 'truth', { opacity: 0.4 })],
  hints: ({ L, q }) => [
    [ring(chain(L, q).pts[1]!, 0.45)],
    [nudge([0.4, 3.2], [2.4, 3.2], 'stretch & fold')],
    [note([4.4, 4.2], 'outer: straight')],
    [arm(chain(L, [0, 180]).pts, 'hint', { opacity: 0.6 }), note([L[0]!, 0.9], 'folded', 14)],
  ],
  misconceptions: [{ test: (v, { L }) => v[0] < 0.25 && L[0] !== L[1], hint: () => [note([2.6, 1.8], 'folding leaves a hole')] }],
});

type ReachCls = 'in' | 'far' | 'close';
const RC_TXT: Record<ReachCls, string> = { in: 'reachable', far: 'too far', close: 'too close' };
const rwCan = defineProbe<{ L: number[]; cls: ReachCls; p: V2; q: number[]; opts: ReachCls[]; answer: number }, number>({
  id: 'kinematics.reachable-workspace/can-it-reach', concept: 'kinematics.reachable-workspace', pattern: 'pick-picture', prompt: 'Can the tip reach the target?', difficulty: 2,
  generate: (r) => {
    const L = [r.pick([2.5, 3]), r.pick([1, 1.5])], lo = L[0]! - L[1]!, hi = L[0]! + L[1]!;
    const cls = r.pick<ReachCls>(['in', 'far', 'close']);
    const R = cls === 'in' ? r.uniform(lo + 0.4, hi - 0.4) : cls === 'far' ? r.uniform(hi + 0.4, Math.min(5.3, hi + 1.0)) : r.uniform(0.3, lo - 0.4);
    const a = r.int(0, 15) * 22.5;
    const s = shuffled<ReachCls>(r, cls, (['in', 'far', 'close'] as ReachCls[]).filter((c) => c !== cls));
    return { L, cls, p: clP(mulP(u(a), cl(Number(R.toFixed(2))))), q: [a + 150, r.sign() * 60], opts: s.options, answer: s.answer };
  },
  scene: ({ L, p, q }) => scene2([-5.6, -5.6, 5.6, 5.6], grid(1, 1), arm(chain(L, q).pts), pt(p, 'accent', 'target', 8), txt([-3.6, 5.1], `L₁ = ${L[0]}, L₂ = ${L[1]}`, 'given', 18)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((c) => card([-2, -1, 2, 1], txt([0, 0], RC_TXT[c], 'given', 24))) }),
  truth: ({ answer }) => answer,
  reveal: ({ L }) => [circ([0, 0], L[0]! + L[1]!, 'truth', true), circ([0, 0], L[0]! - L[1]!, 'truth', true)],
  hints: ({ L, p }) => [
    [ring(p, 0.5)],
    [seg([0, 0], p, 'hint', 2.5, true), note(mulP(p, 0.5), 'distance', 14)],
    [note([3.6, -5.0], `max ${L[0]! + L[1]!}`)],
    [note([3.6, -4.4], `min ${L[0]! - L[1]!}`)],
  ],
  misconceptions: [{ test: (c, { cls, opts }) => cls === 'close' && opts[c] === 'in', hint: () => [note([-3.6, -5.0], 'folded is far')] }],
});

type RegCard = 'ok' | 'disk' | 'rim' | 'thin';
const regEls = (m: RegCard, L: readonly number[], role: Role = 'accent'): El2[] => {
  const lo = L[0]! - L[1]!, hi = L[0]! + L[1]!;
  return m === 'ok' ? sector([0, 0], lo, hi, 0, 360, role, 36) : m === 'disk' ? sector([0, 0], 0, hi, 0, 360, role, 36) : m === 'rim' ? [circ([0, 0], hi, role)] : sector([0, 0], L[0]!, hi, 0, 360, role, 36);
};
const rwRegion = defineProbe<{ L: number[]; opts: RegCard[]; answer: number }, number>({
  id: 'kinematics.reachable-workspace/region', concept: 'kinematics.reachable-workspace', pattern: 'pick-picture', prompt: 'Which region can the tip reach?', difficulty: 2,
  generate: (r) => { const s = shuffled<RegCard>(r, 'ok', ['disk', 'rim', 'thin']); return { L: [r.pick([2.5, 3]), r.pick([1, 1.5])], opts: s.options, answer: s.answer }; },
  scene: ({ L }) => scene2([-4.8, -4.8, 4.8, 4.8], grid(1, 1), arm(chain(L, [60, -110]).pts), txt([-2.8, 4.3], `L₁ = ${L[0]}, L₂ = ${L[1]}`, 'given', 18)),
  widget: ({ L, opts }) => ({ k: 'choice', options: opts.map((m) => card([-4.7, -4.7, 4.7, 4.7], seg([-4.6, 0], [4.6, 0], 'fixed', 1), seg([0, -4.6], [0, 4.6], 'fixed', 1), ...regEls(m, L), pt([0, 0], 'given', undefined, 5))) }),
  truth: ({ answer }) => answer,
  reveal: ({ L }) => regEls('ok', L, 'truth'),
  hints: ({ L }) => [
    [ring(chain(L, [60, -110]).pts[1]!, 0.5)],
    [note([2.6, -4.3], 'stretch & fold')],
    [arm(chain(L, [0, 0]).pts, 'hint', { opacity: 0.6 })],
    [arm(chain(L, [180, 180]).pts, 'hint', { opacity: 0.6 }), note([-(L[0]! - L[1]!), -0.6], 'folded', 14)],
  ],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'disk', hint: () => [note([-2.6, -4.3], 'base is unreachable')] }],
});
P.push(rwRadii, rwCan, rwRegion);

// ═════════════ 24. dextrous workspace ═════════════
type DxCmp = 'larger' | 'same' | 'smaller';
const DX_TXT: Record<DxCmp, string> = { larger: 'B larger', same: 'same size', smaller: 'B smaller' };
/** Arm A: tool frame on the wrist (free to point any way there). Arm B: same arm, tool offset t past the wrist. */
const DXO_L = [3, 1.5], DXO_A: V2 = [-5.2, -1.2], DXO_B: V2 = [0.2, -1.2], DXO_S = 0.55;
const dxRing = (ask: 'dex' | 'reach', t: number): [number, number] => {
  const wi = DXO_L[0]! - DXO_L[1]!, wo = DXO_L[0]! + DXO_L[1]!;
  return ask === 'dex' ? [wi + t, wo - t] : [Math.max(0, wi - t), wo + t];
};
/** A radius bar: the ring [r0, r1] drawn to scale (DXO_S per unit) from x0. */
const dxBar = (x0: number, y: number, r: [number, number], role: Role, tag: string): El2[] => [
  seg([x0, y], [x0 + 5 * DXO_S, y], 'fixed', 1), seg([x0 + r[0] * DXO_S, y], [x0 + r[1] * DXO_S, y], role, 9),
  txt([x0 + r[0] * DXO_S, y - 0.45], n(r[0]), role, 13), txt([x0 + r[1] * DXO_S, y - 0.45], n(r[1]), role, 13), txt([x0 - 0.4, y], tag, role, 15),
];
const dxOffset = defineProbe<{ ask: 'dex' | 'reach'; t: number; opts: DxCmp[]; answer: number }, number>({
  id: 'kinematics.dextrous-workspace/tool-offset', concept: 'kinematics.dextrous-workspace', pattern: 'pick-picture', prompt: 'Tool off the wrist: region bigger or smaller?', difficulty: 3,
  generate: (r) => {
    const ask = r() < 0.55 ? 'dex' : 'reach', t = r.pick([0, 0.5, 0.5, 1, 1]), right: DxCmp = t === 0 ? 'same' : ask === 'dex' ? 'smaller' : 'larger';
    const s = shuffled<DxCmp>(r, right, (['larger', 'same', 'smaller'] as DxCmp[]).filter((c) => c !== right));
    return { ask, t, opts: s.options, answer: s.answer };
  },
  scene: ({ ask, t }) => {
    const A = chain(DXO_L, [50, -70], DXO_A), B = chain(t > 0 ? [...DXO_L, t] : DXO_L, t > 0 ? [50, -70, 40] : [50, -70], DXO_B);
    return scene2([-5.8, -3.6, 5.8, 3.8], arm(A.pts), fr(poseAt(A), 'given', undefined, 0.6), circ(A.tip, 0.22, 'accent'), pt(A.tip, 'accent', undefined, 3),
      arm(B.pts), fr(poseAt(B), 'given', undefined, 0.6), circ(B.pts[2]!, 0.22, 'accent'), pt(B.pts[2]!, 'accent', undefined, 3),
      txt([-3.4, 3.3], 'A: tool at wrist', 'given', 16), txt([2.4, 3.3], t > 0 ? `B: offset ${t}` : 'B: offset 0', 'given', 16), txt([-2.5, 2.7], `L = ${DXO_L.join(', ')}`, 'fixed', 13),
      txt([0, -1.95], ask === 'dex' ? 'compare: dextrous region' : 'compare: reachable region', 'accent', 18));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((c) => card([-2, -1, 2, 1], txt([0, 0], DX_TXT[c], 'given', 24))) }),
  truth: ({ answer }) => answer,
  reveal: ({ ask, t }) => [...dxBar(-4.4, -2.85, dxRing(ask, 0), 'truth', 'A'), ...dxBar(1.4, -2.85, dxRing(ask, t), 'truth', 'B')],
  hints: ({ ask, t }) => {
    const B = chain(t > 0 ? [...DXO_L, t] : DXO_L, t > 0 ? [50, -70, 40] : [50, -70], DXO_B), w = B.pts[2]!;
    return [
      [ring(B.tip, 0.5), ring(w, 0.4)],
      [circ(w, Math.max(t, 0.3), 'hint', true), note(addP(w, [0, -Math.max(t, 0.3) - 0.35]), t > 0 ? 'tool circle' : 'no circle', 14)],
      [note([0, 1.7], ask === 'dex' ? 'every heading?' : 'some heading?')],
      [...dxBar(-4.4, -2.85, dxRing(ask, 0), 'hint', 'A'), note([0, 2.3], ask === 'dex' ? 'whole circle fits?' : 'any circle point')],
    ];
  },
  misconceptions: [
    { test: (p, { t, opts }) => t > 0 && opts[p] === 'same', hint: () => [note([0, 1.1], 'the offset matters')] },
    { test: (p, { ask, t, opts }) => t > 0 && opts[p] === (ask === 'dex' ? 'larger' : 'smaller'), hint: ({ ask }) => [note([0, 1.1], ask === 'dex' ? 'every heading is harder' : 'one heading is enough')] },
  ],
});

const DF = { k: 30, B: [70, 230] as V2, L: [2, 1.5], L3: 1 };
const failArc = (rho: number, psi: number) => { const R = DF.L[0]! + DF.L[1]!, c = (rho * rho + DF.L3 * DF.L3 - R * R) / (2 * rho * DF.L3); const h = 180 - Math.acos(Math.max(-1, Math.min(1, c))) / D; const c0 = wrapD(psi + 180); return [cl(c0 - h), cl(c0 + h)] as [number, number]; };
const dxFail = defineProbe<{ rho: number; psi: number }, [number, number]>({
  id: 'kinematics.dextrous-workspace/failing-headings', concept: 'kinematics.dextrous-workspace', pattern: 'mark-interval', prompt: 'Mark the tool headings that cannot be reached.', difficulty: 5,
  generate: (r) => { for (;;) { const rho = r.pick([2.9, 3.1, 3.3]), psi = r.pick([150, 165, 180, 195, 210]), [a, b] = failArc(rho, psi); if (Math.max(Math.abs(a + 72), Math.abs(b - 36)) > 14) return { rho, psi }; } },
  scene: ({ rho, psi }) => {
    const { k, B, L, L3 } = DF, P = addP(B, mulP(u(psi), rho * k)), wv = subP(P, mulP(u(psi), L3 * k)), w = mulP(subP(wv, B), 1 / k);
    const ik = twoLinkIK(L[0]!, L[1]!, w[0], w[1], true)!, e = addP(B, mulP(u(ik[0] / D), L[0]! * k));
    return scene2([-200, -60, 205, 385], { k: 'numberline', from: -180, to: 180, step: 30, role: 'fixed' }, txt([0, -42], 'tool heading (°)', 'fixed', 14),
      circ(B, (L[0]! + L[1]!) * k, 'fixed', true), txt(addP(B, [0, (L[0]! + L[1]!) * k + 12]), 'wrist reach', 'fixed', 13),
      arm([B, e, wv, P]), fr(pose(P, psi), 'given', undefined, 22), pt(P, 'accent', undefined, 6), txt(addP(P, [-6, 42]), 'tool point', 'accent', 13), circ(P, L3 * k, 'fixed', true),
      txt([-120, 370], 'L = 2, 1.5, tool 1', 'given', 15));
  },
  widget: () => ({ k: 'interval', min: -180, max: 180, step: 5 }),
  truth: ({ rho, psi }) => { const [a, b] = failArc(rho, psi); return [Math.round(a / 5) * 5, Math.round(b / 5) * 5]; },
  judge: (v, { rho, psi }) => { const [a, b] = failArc(rho, psi), e = Math.max(Math.abs(v[0] - a), Math.abs(v[1] - b)); return { ok: e <= 10, err: e }; },
  reveal: ({ rho, psi }) => {
    const [a, b] = failArc(rho, psi), P = addP(DF.B, mulP(u(psi), rho * DF.k));
    return [{ k: 'interval', a, b, y: 0, role: 'truth' }, { k: 'polyline', pts: Array.from({ length: 13 }, (_, i) => subP(P, mulP(u(a + ((b - a) * i) / 12), DF.L3 * DF.k))), role: 'truth', width: 4 }, truthText([wrapD(psi + 180), 22], 'points inward', 14)];
  },
  hints: ({ rho, psi }) => {
    const P = addP(DF.B, mulP(u(psi), rho * DF.k)), R = (DF.L[0]! + DF.L[1]!) * DF.k, c0 = wrapD(psi + 180);
    const outside = Array.from({ length: 37 }, (_, i) => subP(P, mulP(u(i * 10), DF.L3 * DF.k))).filter((w) => dst(w, DF.B) > R);
    return [
      [circ(P, 14, 'hint')],
      [circ(P, DF.L3 * DF.k, 'hint', true), note(addP(P, [0, -44]), 'wrist = tool − x', 13)],
      [...outside.map((w): El2 => pt(w, 'hint', undefined, 4)), note([110, 320], 'wrist too far', 13)],
      [{ k: 'interval', a: c0 - 5, b: c0 + 5, y: 0, role: 'hint' }, note([c0, 24], 'worst heading', 13)],
    ];
  },
  misconceptions: [{ test: (v, { psi }) => { const c = (v[0] + v[1]) / 2; return adiff(c, psi) < 45; }, hint: () => [note([0, 60], 'pointing inward fails')] }],
});

const dxEdge = (L: readonly number[], ask: 'out' | 'in') => (ask === 'out' ? L[0]! + L[1]! - L[2]! : L[0]! - L[1]! + L[2]!);
const dxOuter = defineProbe<{ L: number[]; ask: 'out' | 'in' }, number>({
  id: 'kinematics.dextrous-workspace/outer-edge', concept: 'kinematics.dextrous-workspace', pattern: 'set-value', prompt: 'How far out can it point every way?', difficulty: 3,
  promptFor: ({ ask }) => (ask === 'out' ? 'How far out can it point every way?' : 'How close in can it point every way?'),
  generate: (r) => {
    const ask = r() < 0.5 ? 'out' : 'in';
    for (;;) {
      const L = [r.pick([2, 2.5, 3]), r.pick([1, 1.5, 2]), r.pick([0.5, 1])], wi = L[0]! - L[1]!;
      // inner edge only where the wrist hole is wider than the tool (no extra dextrous disc round the base)
      if (L[0]! + L[1]! + L[2]! > 5.5 || dxEdge(L, 'out') - (wi + L[2]!) < 0.5 || wi < L[2]! || (ask === 'in' && wi - L[2]! < 0.5)) continue;
      return { L, ask };
    }
  },
  scene: ({ L, ask }) => { const c = chain(L, [70, -50, -60]); return scene2([-0.8, -2.2, 6.6, 5.4], { k: 'numberline', from: 0, to: 6, step: 0.5, role: 'fixed' }, arm(c.pts), fr(poseAt(c), 'given', 'tool', 0.5), circ(c.pts[2]!, 0.2, 'accent'), txt([4.6, 4.9], `L = ${L.join(', ')}`, 'given', 18), txt([4.6, 4.3], 'last = tool offset', 'fixed', 14), txt([4.6, 3.7], ask === 'out' ? 'outer edge' : 'inner edge', 'accent', 16), txt([4.6, -1.4], 'distance from base', 'fixed', 14)); },
  widget: ({ ask }) => ({ k: 'value', min: 0, max: 6, step: 0.5, start: ask === 'out' ? 6 : 0, display: 'numberline' }),
  truth: ({ L, ask }) => dxEdge(L, ask),
  reveal: ({ L, ask }) => { const R = dxEdge(L, ask); return [truthPoint([R, 0], n(R)), arm(chain(L, ask === 'out' ? [0, 0, 180] : [0, 180, 180]).pts, 'truth', { opacity: 0.5 }), { k: 'interval', a: L[0]! - L[1]! + L[2]!, b: L[0]! + L[1]! - L[2]!, y: 0.5, role: 'truth' }]; },
  hints: ({ L, ask }) => {
    const c = chain(L, [70, -50, -60]), wi = L[0]! - L[1]!, wo = L[0]! + L[1]!;
    return [[ring(c.tip, 0.4)], [note([4.6, 3.1], 'every heading')], [circ(c.pts[2]!, L[2]!, 'hint', true)],
      [ask === 'out' ? note([2.6, 1.0], `wrist max ${wo}`) : note([2.6, 1.0], `wrist min ${wi}`), { k: 'interval', a: wi, b: wo, y: 0.5, role: 'hint' }]];
  },
  misconceptions: [
    { test: (v, { L, ask }) => ask === 'out' && v === L[0]! + L[1]!, hint: () => [note([2.6, 1.6], 'pointing inward too')] },
    { test: (v, { L, ask }) => ask === 'out' && v === L[0]! + L[1]! + L[2]!, hint: () => [note([2.6, 1.6], 'that is reachable')] },
    { test: (v, { L, ask }) => ask === 'in' && v === L[0]! - L[1]!, hint: () => [note([2.6, 1.6], 'pointing outward too')] },
    { test: (v, { L, ask }) => ask === 'in' && v === Math.max(0, L[0]! - L[1]! - L[2]!), hint: () => [note([2.6, 1.6], 'that is reachable')] },
  ],
});
/** Tool frame at the spherical wrist's center: any orientation at every reachable point, so only the distance from the shoulder decides. */
type WcCard = { kind: 'inOdd' | 'inNice' | 'out' | 'hole'; p: V3; R: number[]; d: number };
const wcShell = (l: readonly number[]) => [Math.abs(l[1]! - l[2]!), l[1]! + l[2]!] as const;
const wcView = (l: readonly number[]) => cam(9.5, [0, 0, l[0]! + 0.4], -0.75, 0.35);
const wcBase = (l: readonly number[]): El3[] => {
  const [ri, ro] = wcShell(l), sh: V3 = [0, 0, l[0]!];
  return [{ k: 'floor', size: 8, step: 1 }, { k: 'sphere3', c: sh, r: ro, role: 'fixed', opacity: 0.1 }, { k: 'sphere3', c: sh, r: ri, role: 'fixed', opacity: 0.25 }, { k: 'point3', at: sh, role: 'given', size: 0.08 }];
};
const dxWrist = defineProbe<{ l: number[]; q: number[]; c: WcCard[] }, number[]>({
  id: 'kinematics.dextrous-workspace/wrist-center-any-frame', concept: 'kinematics.dextrous-workspace', pattern: 'pick-picture', prompt: 'Pick every tool frame this arm can reach.', difficulty: 3,
  generate: (r) => {
    const l = [1.5, ...r.pick([[1.5, 1], [2, 1], [2, 1.5]])], [ri, ro] = wcShell(l);
    for (;;) {
      const kinds = r.shuffle(['inOdd', 'out', r.pick(['inOdd', 'inNice']), r.pick(['out', 'inNice', ri >= 0.9 ? 'hole' : 'out'])] as WcCard['kind'][]);
      const c = kinds.map((kind): WcCard => {
        const d = Number((kind === 'out' ? ro + r.uniform(0.5, 1.0) : kind === 'hole' ? r.uniform(0.15, ri - 0.35) : r.uniform(ri + 0.4, ro - 0.4)).toFixed(1));
        const az = r.int(0, 11) * 30, el = r.pick([-15, 0, 20, 40]);
        const p = cl3(ad3([0, 0, l[0]!], sc3([Math.cos(el * D) * Math.cos(az * D), Math.cos(el * D) * Math.sin(az * D), Math.sin(el * D)], d)));
        const R = kind === 'inOdd' || (kind === 'hole' && r() < 0.5) ? mul(mul(rotZ(r.pick([45, 90, 135, 180]) * D), rotX(r.pick([60, 90, 120, -90]) * D)), rotY(r.pick([0, 45, 90]) * D)) : identity(3);
        return { kind, p, R: R.flat().map(cl), d };
      });
      if (c.every((x) => x.p[2] > 0.25)) return { l, q: [r.pick([30, 120, -60]), -r.pick([20, 40]), r.pick([60, 90])], c };
    }
  },
  scene: ({ l, q }) => {
    const A = elbow3(l[0]!, l[1]!, l[2]!, q), v = wcView(l), [ri, ro] = wcShell(l);
    return scene3([...wcBase(l), { k: 'arm3', joints: A.joints, role: 'given', width: 0.07 }, f3(A.g, 'accent', 'tool', 0.5), { k: 'sphere3', c: A.wr, r: 0.14, role: 'accent', opacity: 0.6 },
      hudT(v, -0.7, 0.86, `l = ${l.join(', ')}`, 'given'), hudT(v, -0.7, 0.72, `shell ${ri} to ${ro}`, 'fixed'), hudT(v, 0.45, 0.86, 'tool at wrist', 'accent')], v);
  },
  widget: ({ l, c }) => ({ k: 'pick', options: c.map((x) => {
    const g = homog([[x.R[0]!, x.R[1]!, x.R[2]!], [x.R[3]!, x.R[4]!, x.R[5]!], [x.R[6]!, x.R[7]!, x.R[8]!]], x.p);
    return scene3([...wcBase(l), { k: 'segment3', a: [0, 0, l[0]!], b: x.p, role: 'fixed', width: 2 }, t3(cl3(ad3(sc3(ad3([0, 0, l[0]!], x.p), 0.5), [0, 0, 0.25])), n(x.d), 'given'), f3(g, 'accent', undefined, 0.6)], wcView(l));
  }) }),
  truth: ({ c }) => c.map((x, i) => (x.kind === 'inOdd' || x.kind === 'inNice' ? i : -1)).filter((i) => i >= 0),
  reveal: ({ l }) => { const [, ro] = wcShell(l); return [{ k: 'sphere3', c: [0, 0, l[0]!], r: ro, role: 'truth', opacity: 0.12 }, t3([0, 0, l[0]! + ro + 0.5], 'shell × all turns', 'truth')]; },
  hints: ({ l, q }) => {
    const A = elbow3(l[0]!, l[1]!, l[2]!, q), v = wcView(l), [ri, ro] = wcShell(l);
    return [
      [ring3(A.wr, 0.3)],
      [note3(ad3(A.wr, [0, 0, 0.6]), 'wrist turns freely'), f3(homog(mul(rotOf(A.g), rotZ(60 * D)), A.wr), 'hint', undefined, 0.5)],
      [note3([0, 0, l[0]! + ro + 0.3], 'only distance matters')],
      [{ k: 'text3', at: hud(v, -0.7, 0.58), text: `${ri} ≤ r ≤ ${ro}`, role: 'hint' }],
    ];
  },
  misconceptions: [
    { test: (p, { c }) => c.some((x, i) => x.kind === 'inOdd' && !p.includes(i)), hint: ({ l }) => [note3([0, 0, l[0]! - 0.6], 'the wrist sets heading')] },
    { test: (p, { c }) => p.some((i) => c[i]!.kind === 'out' || c[i]!.kind === 'hole'), hint: ({ l }) => [note3([0, 0, l[0]! - 0.6], 'check the distance')] },
  ],
});
P.push(dxOffset, dxFail, dxOuter, dxWrist);

// ═════════════ 25. planar 3-link workspace ═════════════
type SweepCard = 'ok' | 'base' | 'j2' | 'big';
const P3_L = [2, 1.5, 1];
const sweepEl = (m: SweepCard, q: readonly number[], role: Role = 'accent'): El2 => {
  const c = chain(P3_L, q), j2 = c.pts[1]!, j3 = c.pts[2]!;
  return m === 'ok' ? circ(j3, P3_L[2]!, role) : m === 'base' ? circ([0, 0], lenP(c.tip), role) : m === 'j2' ? circ(j2, dst(c.tip, j2), role) : circ(j3, P3_L[1]! + P3_L[2]!, role);
};
const p3Sweep = defineProbe<{ q: number[]; opts: SweepCard[]; answer: number }, number>({
  id: 'kinematics.planar-3link-workspace/theta3-sweep', concept: 'kinematics.planar-3link-workspace', pattern: 'pick-picture', prompt: 'Only θ₃ sweeps. Which curve does tip trace?', difficulty: 2,
  generate: (r) => { const s = shuffled<SweepCard>(r, 'ok', ['base', 'j2', 'big']); return { q: [r.pick([20, 40, 60]), -r.pick([40, 60, 80]), r.pick([-30, 30])], opts: s.options, answer: s.answer }; },
  scene: ({ q }) => { const c = chain(P3_L, q); return scene2([-4.8, -4.8, 4.8, 4.8], grid(1), arm(c.pts), ...curl(c.pts[2]!, 0.5, c.head - 40, c.head + 60, 'accent', 'θ₃ sweeps')); },
  widget: ({ q, opts }) => ({ k: 'choice', options: opts.map((m) => card([-4.8, -4.8, 4.8, 4.8], arm(chain(P3_L, q).pts, 'fixed', { opacity: 0.6 }), sweepEl(m, q))) }),
  truth: ({ answer }) => answer,
  reveal: ({ q }) => [sweepEl('ok', q, 'truth')],
  hints: ({ q }) => { const c = chain(P3_L, q); return [[ring(c.pts[2]!, 0.45)], [note([0, -4.2], 'only link 3 moves')], [seg(c.pts[2]!, c.tip, 'hint', 4), note(addP(mulP(addP(c.pts[2]!, c.tip), 0.5), [0, 0.45]), 'radius L₃', 14)], [{ k: 'polyline', pts: arcPts(c.pts[2]!, P3_L[2]!, c.head, c.head + 40, 6), role: 'hint', width: 3 }]]; },
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'base', hint: () => [note([0, 4.2], 'joint 1 holds still')] }],
});

/** Middle stage of the sweep: θ₂ and θ₃ together (θ₁ held) fill a ring about joint 2 with radii L₂ − L₃ and L₂ + L₃. */
const T23_L = [3, 1.6, 0.8];
/** View around joint 2's ring (radius up to L₂ + L₃) and the base. */
const t23View = (q: readonly number[]) => { const j2 = chain(T23_L, q).pts[1]!, R = T23_L[1]! + T23_L[2]! + 0.3; return viewOf([[R, R], [-R, -R], addP(j2, [R, R]), addP(j2, [-R, -R])], 0.2, 6, 6); };
type Sweep23 = 'ok' | 'disk' | 'base' | 'j3';
const sweep23El = (m: Sweep23, q: readonly number[], role: Role = 'accent'): El2[] => {
  const c = chain(T23_L, q), j2 = c.pts[1]!, r0 = T23_L[1]! - T23_L[2]!, r1 = T23_L[1]! + T23_L[2]!;
  return m === 'ok' ? sector(j2, r0, r1, 0, 360, role, 36) : m === 'disk' ? sector(j2, 0, r1, 0, 360, role, 36) : m === 'base' ? sector([0, 0], r0, r1, 0, 360, role, 36) : [circ(c.pts[2]!, T23_L[2]!, role)];
};
const p3Sweep23 = defineProbe<{ q: number[]; opts: Sweep23[]; answer: number }, number>({
  id: 'kinematics.planar-3link-workspace/theta23-sweep', concept: 'kinematics.planar-3link-workspace', pattern: 'pick-picture', prompt: 'θ₂ and θ₃ sweep. Which region?', difficulty: 3,
  generate: (r) => { const s = shuffled<Sweep23>(r, 'ok', ['disk', 'base', 'j3']); return { q: [r.pick([20, 40, 60, 90, 120]), -r.pick([40, 60, 80]), r.pick([-30, 30])], opts: s.options, answer: s.answer }; },
  scene: ({ q }) => { const c = chain(T23_L, q), v = t23View(q); return scene2(v, grid(1), arm(c.pts), ...curl(c.pts[1]!, 0.5, c.head - 60, c.head + 40, 'accent', 'θ₂'), ...curl(c.pts[2]!, 0.45, c.head - 40, c.head + 60, 'accent', 'θ₃'), txt([v[0] + 1.4, v[3] - 0.4], `L = ${T23_L.join(', ')}`, 'given', 16)); },
  widget: ({ q, opts }) => ({ k: 'choice', options: opts.map((m) => card(t23View(q), ...sweep23El(m, q), arm(chain(T23_L, q).pts, 'fixed', { opacity: 0.6 }))) }),
  truth: ({ answer }) => answer,
  reveal: ({ q }) => { const j2 = chain(T23_L, q).pts[1]!; const v = t23View(q); return [...sweep23El('ok', q, 'truth'), truthText([v[2] - 1.4, v[1] + 0.4], `${T23_L[1]! - T23_L[2]!} ≤ r ≤ ${T23_L[1]! + T23_L[2]!}`, 16), pt(j2, 'truth', undefined, 6)]; },
  hints: ({ q }) => {
    const c = chain(T23_L, q), j2 = c.pts[1]!, h1 = q[0]!, v = t23View(q);
    return [
      [ring(j2, 0.45)],
      [arm(chain([T23_L[1]!, T23_L[2]!], [h1, 0], j2).pts, 'hint', { opacity: 0.55 }), note([v[0] + 1.6, v[1] + 0.9], 'stretched: farthest', 14)],
      [arm(chain([T23_L[1]!, T23_L[2]!], [h1 + 120, 180], j2).pts, 'hint', { opacity: 0.55 }), note([v[0] + 1.6, v[1] + 0.4], 'folded: nearest', 14)],
      [circ(j2, T23_L[1]! + T23_L[2]!, 'hint', true), circ(j2, T23_L[1]! - T23_L[2]!, 'hint', true)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'disk', hint: ({ q }) => { const v = t23View(q); return [note([v[2] - 1.6, v[3] - 0.4], 'link 3 cannot shrink')]; } },
    { test: (p, { opts }) => opts[p] === 'base', hint: ({ q }) => { const v = t23View(q); return [note([v[2] - 1.6, v[3] - 0.4], 'joint 1 holds still')]; } },
  ],
});
const p3Annulus = defineProbe<{ L: number[] }, [number, number]>({
  id: 'kinematics.planar-3link-workspace/annulus-radii', concept: 'kinematics.planar-3link-workspace', pattern: 'mark-interval', prompt: 'Mark the tip’s reachable distances from the base.', difficulty: 3,
  generate: (r) => { let L: number[]; do L = [r.pick([2.5, 3, 3.5, 4]), r.pick([1, 1.5, 2]), r.pick([0.5, 1])]; while (L[0]! + L[1]! + L[2]! > 6.5); return { L }; },
  scene: ({ L }) => scene2([-0.8, -2.2, 7.6, 5.6], { k: 'numberline', from: 0, to: 7, step: 0.5, role: 'fixed' }, arm(chain(L, [70, -60, -50]).pts),
    txt([5.0, 5.0], `L = ${L.join(', ')}`, 'given', 18), txt([5.4, -1.4], 'distance from base', 'fixed', 14)),
  widget: () => ({ k: 'interval', min: 0, max: 7, step: 0.5 }),
  truth: ({ L }) => [Math.max(0, L[0]! - L[1]! - L[2]!), L[0]! + L[1]! + L[2]!],
  reveal: ({ L }) => [{ k: 'interval', a: Math.max(0, L[0]! - L[1]! - L[2]!), b: L[0]! + L[1]! + L[2]!, y: 0.6, role: 'truth' }, arm(chain(L, [0, 0, 0]).pts, 'truth', { opacity: 0.4 }), arm(chain(L, [0, 180, 0]).pts, 'truth', { opacity: 0.4 })],
  hints: ({ L }) => [
    [ring([0, 0], 0.45)],
    [nudge([0.4, 3.6], [2.4, 3.6], 'stretch & fold')],
    [note([5.0, 4.4], 'outer: all straight')],
    [arm(chain(L, [0, 180, 0]).pts, 'hint', { opacity: 0.6 }), note([Math.max(0.6, L[0]! - L[1]! - L[2]!), 1.0], 'folded back', 14)],
  ],
  misconceptions: [
    { test: (v, { L }) => Math.abs(v[0] - (L[0]! - L[1]!)) < 0.25 && L[2]! > 0.25, hint: () => [note([3, 2.2], 'fold link 3 too')] },
    { test: (v, { L }) => v[0] < 0.25 && L[0]! - L[1]! - L[2]! >= 0.5, hint: () => [note([3, 2.2], 'link 1 is long')] },
  ],
});

type RingCard = 'dex' | 'reach' | 'low' | 'high';
/** Rings by radius. dex: the wrist's ring [L₁−L₂, L₁+L₂] shrunk by L₃ on BOTH sides. low/high: the same width, shrunk on one side only (so "thinnest" never wins). */
const ringOf = (m: RingCard, L: readonly number[]): [number, number] => {
  const wi = L[0]! - L[1]!, wo = L[0]! + L[1]!, t = L[2]!;
  return m === 'dex' ? [wi + t, wo - t] : m === 'reach' ? [Math.max(0, wi - t), wo + t] : m === 'low' ? [wi, wo - 2 * t] : [wi + 2 * t, wo];
};
const P3R_LS: number[][] = [];
for (const a of [2.5, 3, 3.5]) for (const b of [1, 1.5, 2]) for (const c of [0.5, 1]) if (a - b > c && b > c && a + b + c <= 6) P3R_LS.push([a, b, c]);
/** Radius ticks on a card's +x axis, every 1 unit. */
const radTicks = (R: number): El2[] => Array.from({ length: Math.floor(R) + 1 }, (_, k): El2[] => [seg([k, -0.2], [k, 0.2], 'fixed', 1.5), ...(k > 0 && k % 2 === 0 ? [txt([k, -0.65], String(k), 'fixed', 12)] : [])]).flat();
const p3Ring = defineProbe<{ L: number[]; opts: RingCard[]; answer: number }, number>({
  id: 'kinematics.planar-3link-workspace/dextrous-ring', concept: 'kinematics.planar-3link-workspace', pattern: 'pick-picture', prompt: 'Where can the tip point every way?', difficulty: 4,
  generate: (r) => { const s = shuffled<RingCard>(r, 'dex', ['reach', 'low', 'high']); return { L: r.pick(P3R_LS), opts: s.options, answer: s.answer }; },
  scene: ({ L }) => { const c = chain(L, [60, -70, 50]); return scene2([-6, -6, 6, 6], grid(1, 2), arm(c.pts), fr(poseAt(c), 'given', 'tool', 0.6), txt([-3.8, 5.4], `L = ${L.join(', ')}`, 'given', 18), txt([3.4, 5.4], 'every heading?', 'accent', 18)); },
  widget: ({ L, opts }) => ({ k: 'choice', options: opts.map((m) => { const [a, b] = ringOf(m, L); return card([-6.2, -6.2, 6.2, 6.2], seg([-6, 0], [6, 0], 'fixed', 1), seg([0, -6], [0, 6], 'fixed', 1), ...sector([0, 0], a, b, 0, 360, 'accent', 36), ...radTicks(6), pt([0, 0], 'given', undefined, 5)); }) }),
  truth: ({ answer }) => answer,
  reveal: ({ L }) => { const [a, b] = ringOf('dex', L); return [...sector([0, 0], a, b, 0, 360, 'truth', 36), truthText([0, -5.4], `${n(a)} ≤ r ≤ ${n(b)}`, 18)]; },
  hints: ({ L }) => {
    const c = chain(L, [60, -70, 50]);
    return [
      [ring(c.tip, 0.5)],
      [circ(c.pts[2]!, L[2]!, 'hint', true), note(addP(c.pts[2]!, [0, -L[2]! - 0.4]), 'tool circle', 14)],
      [circ([0, 0], L[0]! + L[1]!, 'hint', true), circ([0, 0], L[0]! - L[1]!, 'hint', true), note([-4.4, -5.4], 'wrist ring', 14)],
      [note([3.6, -5.4], `each edge ${L[2]} inward`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'reach', hint: () => [note([0, 5.4], 'only some heading')] },
    { test: (p, { opts }) => opts[p] === 'low' || opts[p] === 'high', hint: () => [note([0, 5.4], 'both edges shrink')] },
  ],
});
P.push(p3Sweep, p3Sweep23, p3Annulus, p3Ring);

// ═════════════ 26. inverse kinematics ═════════════
type IkCase = 'zero' | 'one' | 'two' | 'inf';
const IK_TXT: Record<IkCase, string> = { zero: '0', one: '1', two: '2', inf: '∞' };
const IK_L = [2.5, 1.5];
const ikCount = defineProbe<{ kase: IkCase; p: V2; opts: IkCase[]; answer: number }, number>({
  id: 'kinematics.inverse-kinematics/how-many-solutions', concept: 'kinematics.inverse-kinematics', pattern: 'pick-picture', prompt: 'How many joint solutions reach the target?', difficulty: 3,
  generate: (r) => {
    const kase = r.pick<IkCase>(['zero', 'one', 'two', 'two', 'inf']), a = r.int(0, 7) * 45;
    const R = kase === 'zero' ? r.pick([4.6, 5]) : kase === 'one' ? 4 : r.pick([2, 2.5, 3, 3.5]);
    const p: V2 = kase === 'one' ? clP(mulP(u(r.int(0, 3) * 90), 4)) : clP(mulP(u(a), R));
    const s = shuffled<IkCase>(r, kase, (['zero', 'one', 'two', 'inf'] as IkCase[]).filter((c) => c !== kase));
    return { kase, p, opts: s.options, answer: s.answer };
  },
  scene: ({ kase, p }) => {
    const L = kase === 'inf' ? [2, 1.2, 0.8] : IK_L;
    return scene2([-5.4, -5.4, 5.4, 5.4], grid(1, 1), arm(chain(L, kase === 'inf' ? [200, -60, -40] : [200, -70]).pts), pt(p, 'accent', 'target', 8),
      txt([-3.4, 4.9], `L = ${L.join(', ')}`, 'given', 18), txt([3.0, 4.9], kase === 'inf' ? 'any tool heading' : 'tip position', 'fixed', 15));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((c) => card([-1, -1, 1, 1], txt([0, 0], IK_TXT[c], 'given', 36))) }),
  truth: ({ answer }) => answer,
  reveal: ({ kase, p }) => {
    if (kase === 'zero') return [circ([0, 0], 4, 'truth', true), truthText([0, -4.6], 'out of reach', 16)];
    if (kase === 'inf') return [truthText([0, -4.6], 'a spare joint', 16)];
    const a = twoLinkIK(IK_L[0]!, IK_L[1]!, p[0], p[1], true)!, b = twoLinkIK(IK_L[0]!, IK_L[1]!, p[0], p[1], false)!;
    return [arm(chain(IK_L, [a[0] / D, a[1] / D]).pts, 'truth', { opacity: 0.6 }), arm(chain(IK_L, [b[0] / D, b[1] / D]).pts, 'truth', { opacity: 0.6 })];
  },
  hints: ({ kase, p }) => [
    [ring(p, 0.5)],
    [seg([0, 0], p, 'hint', 2.5, true), note(addP(mulP(p, 0.5), [0, 0.4]), 'distance', 14)],
    [note([0, -4.6], kase === 'inf' ? 'joints outnumber targets' : 'reach is 1 to 4')],
    [note([0, -5.1], kase === 'inf' ? 'joints to spare?' : 'count elbow flips')],
  ],
  misconceptions: [
    { test: (c, { kase, opts }) => kase === 'one' && opts[c] === 'two', hint: () => [note([0, 4.3], 'straight: one way')] },
    { test: (c, { kase, opts }) => kase === 'inf' && opts[c] === 'two', hint: () => [note([0, 4.3], 'link 3 adds freedom')] },
  ],
});

const IN = { r0: 1.5, r1: 3.5 };
const polarArm = (th: number, r: number, role: Role = 'given'): El2[] => [seg([0, 0], mulP(u(th), 1.0), 'fixed', 16), seg([0, 0], mulP(u(th), r), role, 8), pt(mulP(u(th), r), 'accent', undefined, 5), ground([0, 0])];
const ikNone = defineProbe<{ lo: number; hi: number; t: { p: V2; ok: boolean }[] }, number[]>({
  id: 'kinematics.inverse-kinematics/no-solution', concept: 'kinematics.inverse-kinematics', pattern: 'pick-picture', prompt: 'Pick every target with no joint solution.', difficulty: 3,
  generate: (r) => {
    const lo = r.pick([0, 15, 30]), hi = lo + r.pick([120, 135]);
    for (;;) {
      const t = Array.from({ length: 4 }, () => {
        const k = r.pick(['ok', 'ok', 'far', 'near', 'side']);
        const a = k === 'side' ? r.pick([lo - 40, hi + 40, lo - 70]) : r.uniform(lo + 15, hi - 15);
        const R = k === 'far' ? r.uniform(IN.r1 + 0.5, 4.3) : k === 'near' ? r.uniform(0.4, IN.r0 - 0.4) : r.uniform(IN.r0 + 0.3, IN.r1 - 0.3);
        return { p: clP(mulP(u(Math.round(a)), Number(R.toFixed(2)))), ok: k === 'ok' };
      });
      if (t.some((x) => x.ok) && t.some((x) => !x.ok)) return { lo, hi, t };
    }
  },
  scene: ({ lo, hi }) => scene2([-4.6, -4.6, 4.6, 4.6], grid(1, 1), ...polarArm((lo + hi) / 2, 2.5),
    seg([0, 0], mulP(u(lo), 4.4), 'accent', 2, true), seg([0, 0], mulP(u(hi), 4.4), 'accent', 2, true), txt(mulP(u(lo), 4.0), 'stop', 'accent', 14), txt(mulP(u(hi), 4.0), 'stop', 'accent', 14),
    txt([-2.6, -4.0], `slide r: ${IN.r0} to ${IN.r1}`, 'given', 18)),
  widget: ({ lo, hi, t }) => ({ k: 'pick', options: t.map((x) => card([-4.6, -4.6, 4.6, 4.6], grid(1), ...polarArm((lo + hi) / 2, 2.5, 'fixed'), seg([0, 0], mulP(u(lo), 4.4), 'accent', 1.5, true), seg([0, 0], mulP(u(hi), 4.4), 'accent', 1.5, true),
    { ...arcE([0, 0], IN.r0, lo, hi, 'fixed'), dash: true }, { ...arcE([0, 0], IN.r1, lo, hi, 'fixed'), dash: true }, pt(x.p, 'accent', undefined, 9))) }),
  truth: ({ t }) => t.map((x, i) => (x.ok ? -1 : i)).filter((i) => i >= 0),
  reveal: ({ lo, hi }) => sector([0, 0], IN.r0, IN.r1, lo, hi, 'truth'),
  hints: ({ lo, hi }) => [
    [box([-2.6, -4.0], 4.4, 0.7)],
    [note([2.4, -3.6], 'near or far?')],
    [circ([0, 0], IN.r0, 'hint', true), circ([0, 0], IN.r1, 'hint', true)],
    [...curl([0, 0], 1.3, lo, hi, 'hint', 'turn range')],
  ],
  misconceptions: [{ test: (p, { t }) => p.some((i) => t[i]!.ok), hint: () => [note([2.4, -4.2], 'that one fits')] }],
});

const ikAim = defineProbe<{ p: V2; s: number }, number>({
  id: 'kinematics.inverse-kinematics/aim-the-hinge', concept: 'kinematics.inverse-kinematics', pattern: 'set-angle', prompt: 'Set the hinge angle that reaches the target.', difficulty: 1,
  generate: (r) => { for (;;) { const p: V2 = [r.int(-3, 3), r.int(-3, 3)], s = r.int(0, 7) * 45; if (lenP(p) >= 1.5 && lenP(p) <= 3.6 && adiff(s, angOf(p)) > 40) return { p, s }; } },
  scene: ({ p, s }) => scene2([-4.4, -4.4, 4.4, 4.4], grid(1, 1), ...polarArm(s, 1.8), pt(p, 'accent', 'target', 8), txt([-2.6, 4.0], 'hinge + slide', 'given', 16)),
  widget: ({ s }) => ({ k: 'angle', center: [0, 0], start: s * D, radius: 1.4, snap: 1 * D }),
  truth: ({ p }) => Math.atan2(p[1], p[0]),
  reveal: ({ p }) => [...polarArm(angOf(p), lenP(p), 'truth'), truthText([2.6, -4.0], `θ = ${dg(Math.round(angOf(p)))}`, 18)],
  hints: ({ p }) => [
    [ring(p, 0.5)],
    [seg([0, 0], p, 'hint', 2.5, true)],
    [note([2.6, -3.6], 'slide fixes length')],
    [note([2.6, -4.1], `atan2(${p[1]}, ${p[0]})`)],
  ],
  misconceptions: [{ test: (a, { p }) => adiff(a / D, angOf(p) + 180) < 10, hint: () => [note([-2.6, -4.0], 'other side')] }],
});
P.push(ikCount, ikNone, ikAim);

// ═════════════ 27. planar two-link IK ═════════════
const ik2Elbow = defineProbe<{ L: number[]; r: number; a: number }, number>({
  id: 'kinematics.planar-two-link-ik/elbow-bend', concept: 'kinematics.planar-two-link-ik', pattern: 'set-value', prompt: 'How much must the elbow bend?', difficulty: 3,
  generate: (r) => { for (;;) { const L = [r.pick([2, 2.5]), r.pick([1, 1.5])], R = r.pick([1.5, 2, 2.5, 3, 3.5]); if (R > Math.abs(L[0]! - L[1]!) + 0.3 && R < L[0]! + L[1]! - 0.2) return { L, r: R, a: r.pick([0, 20, 30, 45]) }; } },
  scene: ({ L, r, a }) => { const p = mulP(u(a), r); return scene2([-1.6, -2.6, 5.0, 3.8], grid(1), ground([0, 0]), circ([0, 0], 0.15, 'given', false, true), pt(p, 'accent', 'target', 8), seg([0, 0], p, 'fixed', 2, true), txt(addP(mulP(p, 0.5), mulP(u(a - 90), 0.4)), `r = ${r}`, 'given', 18), txt([1.8, 3.3], `L₁ = ${L[0]}, L₂ = ${L[1]}`, 'given', 18), txt([1.8, -2.2], 'bend = |θ₂|', 'fixed', 15)); },
  widget: () => ({ k: 'value', min: 0, max: 180, step: 1, start: 0, display: 'slider' }),
  // the arm follows the slider: shoulder aimed at the target, elbow bent by the slider; the dashed circle is where that bend puts the tip
  live: ({ L, r, a }, v) => {
    const p = mulP(u(a), r), sg = Math.sign(twoLinkIK(L[0]!, L[1]!, p[0], p[1], true)![1]) || 1, t2 = sg * v;
    const t1 = a - Math.atan2(L[1]! * Math.sin(t2 * D), L[0]! + L[1]! * Math.cos(t2 * D)) / D;
    return [arm(chain(L, [t1, t2]).pts, 'pred', { opacity: 0.8 }), circ([0, 0], Math.sqrt(Math.max(0, L[0]! ** 2 + L[1]! ** 2 + 2 * L[0]! * L[1]! * Math.cos(t2 * D))), 'pred', true)];
  },
  truth: ({ L, r }) => Math.acos((r * r - L[0]! ** 2 - L[1]! ** 2) / (2 * L[0]! * L[1]!)) / D,
  tolerance: 5,
  reveal: ({ L, r, a }) => { const p = mulP(u(a), r), s = twoLinkIK(L[0]!, L[1]!, p[0], p[1], true)!; return [arm(chain(L, [s[0] / D, s[1] / D]).pts, 'truth'), truthText([1.8, -1.6], `θ₂ = ${n(s[1] / D, 0)}°`, 18)]; },
  hints: ({ L, r, a }) => {
    const p = mulP(u(a), r), s = twoLinkIK(L[0]!, L[1]!, p[0], p[1], true)!, e = chain(L, [s[0] / D, s[1] / D]).pts[1]!;
    return [
      [ring(p, 0.45)],
      [circ([0, 0], L[0]!, 'hint', true), note(mulP(u(a + 100), L[0]! + 0.3), 'elbow on this', 14)],
      [circ(p, L[1]!, 'hint', true)],
      [hseg([0, 0], e, 3), hseg(e, p, 3), note(addP(e, [0, 0.45]), 'bend = 180° − α', 14)],
    ];
  },
  misconceptions: [{ test: (v, { L, r }) => Math.abs(v - (180 - Math.acos((r * r - L[0]! ** 2 - L[1]! ** 2) / (2 * L[0]! * L[1]!)) / D)) < 5, hint: () => [note([1.8, -1.6], 'bend, not inside')] }],
});

const SH_L = [2, 1.5];
const ik2Shoulder = defineProbe<{ t1: number; t2: number }, number>({
  id: 'kinematics.planar-two-link-ik/shoulder-swing', concept: 'kinematics.planar-two-link-ik', pattern: 'set-angle', prompt: 'Elbow is set. Swing link 1 onto target.', difficulty: 3,
  generate: (r) => ({ t1: r.pick([-120, -60, 45, 75, 105, 150]), t2: r.sign() * r.pick([60, 90, 120]) }),
  scene: ({ t1, t2 }) => { const g = chain(SH_L, [0, t2]), p = chain(SH_L, [t1, t2]).tip; return scene2([-4, -4, 4, 4], grid(1), arm(g.pts, 'given', { opacity: 0.55 }), pt(p, 'accent', 'target', 8), txt([-2.2, 3.6], `elbow fixed at ${dg(t2)}`, 'given', 16)); },
  widget: () => ({ k: 'angle', center: [0, 0], start: 0, radius: SH_L[0]!, snap: 1 * D }),
  truth: ({ t1 }) => t1 * D,
  reveal: ({ t1, t2 }) => [arm(chain(SH_L, [t1, t2]).pts, 'truth'), truthText([2.4, -3.6], `θ₁ = ${dg(t1)}`, 18)],
  hints: ({ t1, t2 }) => {
    const g = chain(SH_L, [0, t2]).tip, p = chain(SH_L, [t1, t2]).tip, b = angOf(g);
    return [
      [ring(p, 0.45)],
      [seg([0, 0], p, 'hint', 2.5, true), note(mulP(p, 0.55), 'aim line', 14)],
      [seg([0, 0], g, 'hint', 2, true), arcE([0, 0], 0.9, Math.min(0, b), Math.max(0, b), 'hint', 'β')],
      [note([2.4, -3.6], 'θ₁ = aim − β')],
    ];
  },
  misconceptions: [{ test: (a, { t1, t2 }) => adiff(a / D, angOf(chain(SH_L, [t1, t2]).tip)) < 8, hint: () => [note([-2.4, -3.6], 'subtract β')] }],
});

const FL_L = [2.2, 1.6];
const ik2Flip = defineProbe<{ t1: number; t2: number }, V2>({
  id: 'kinematics.planar-two-link-ik/flip-the-elbow', concept: 'kinematics.planar-two-link-ik', pattern: 'place-point', prompt: 'Same target: where is the flipped elbow?', difficulty: 3,
  generate: (r) => ({ t1: r.pick([0, 20, 40, 60, 120, 150]), t2: r.sign() * r.pick([60, 90, 120]) }),
  scene: ({ t1, t2 }) => { const c = chain(FL_L, [t1, t2]); return scene2([-4.2, -4.2, 4.2, 4.2], grid(1, 1), arm(c.pts), pt(c.tip, 'accent', 'target', 8), txt([-2.4, 3.8], 'elbow-flip twin?', 'given', 16)); },
  widget: ({ t1, t2 }) => ({ k: 'point', start: chain(FL_L, [t1, t2]).pts[1]!, snap: 0.1 }),
  truth: ({ t1, t2 }) => { const p = chain(FL_L, [t1, t2]).tip, s = twoLinkIK(FL_L[0]!, FL_L[1]!, p[0], p[1], t2 < 0)!; return chain(FL_L, [s[0] / D, s[1] / D]).pts[1]!; },
  tolerance: 0.3,
  reveal: ({ t1, t2 }) => { const p = chain(FL_L, [t1, t2]).tip, s = twoLinkIK(FL_L[0]!, FL_L[1]!, p[0], p[1], t2 < 0)!, c = chain(FL_L, [s[0] / D, s[1] / D]); return [arm(c.pts, 'truth'), truthPoint(c.pts[1]!, 'elbow')]; },
  hints: ({ t1, t2 }) => {
    const c = chain(FL_L, [t1, t2]), e = c.pts[1]!, d = unitP(c.tip), foot = mulP(d, e[0] * d[0] + e[1] * d[1]);
    return [
      [ring(e, 0.45)],
      [seg(mulP(d, -0.5), mulP(d, lenP(c.tip) + 0.5), 'hint', 2.5, true), note(addP(mulP(c.tip, 0.5), mulP(perpP(d), -0.4)), 'mirror line', 14)],
      [circ([0, 0], FL_L[0]!, 'hint', true)],
      [seg(e, foot, 'hint', 2.5), note(foot, 'flip across', 14)],
    ];
  },
  misconceptions: [{ test: (p, { t1, t2 }) => dst(p, mulP(chain(FL_L, [t1, t2]).pts[1]!, -1)) < 0.3, hint: () => [note([2.4, -3.8], 'mirror across line')] }],
});
P.push(ik2Elbow, ik2Shoulder, ik2Flip);

// ═════════════ 28. IK solution count ═════════════
type CountCase = 'out' | 'edge' | 'in' | 'inner' | 'hole';
const iscCount = defineProbe<{ L: number[]; kase: CountCase; a: number; p: V2 }, number>({
  id: 'kinematics.ik-solution-count/count-at-target', concept: 'kinematics.ik-solution-count', pattern: 'count', prompt: 'How many elbow poses reach the target?', difficulty: 3,
  generate: (r) => {
    const L = [r.pick([2.5, 3]), r.pick([1, 1.5])], lo = L[0]! - L[1]!, hi = L[0]! + L[1]!;
    const x = r(), kase: CountCase = x < 0.15 ? 'out' : x < 0.3 ? 'hole' : x < 0.5 ? 'edge' : x < 0.7 ? 'inner' : 'in';
    const a = r.int(0, 11) * 30 + r.pick([0, 15]);
    const R = kase === 'edge' ? hi : kase === 'inner' ? lo : kase === 'out' ? hi + r.pick([0.5, 0.8]) : kase === 'hole' ? lo * r.pick([0.4, 0.6]) : r.uniform(lo + 0.4, hi - 0.4);
    return { L, kase, a, p: clP(mulP(u(a), Number(R.toFixed(2)))) };
  },
  scene: ({ L, p }) => scene2([-5.4, -5.4, 5.4, 5.4], grid(1, 1), ghostArm(chain(L, [200, -70]).pts, 0.45), pt(p, 'accent', 'target', 8), txt([-3.4, 4.9], `L₁ = ${L[0]}, L₂ = ${L[1]}`, 'given', 18)),
  widget: () => ({ k: 'count', max: 4, start: 3 }),
  truth: ({ kase }) => (kase === 'in' ? 2 : kase === 'edge' || kase === 'inner' ? 1 : 0),
  reveal: ({ L, p, kase, a: ang }) => {
    if (kase === 'out') return [arm(chain(L, [ang, 0]).pts, 'truth', { opacity: 0.6 }), truthText([-2.6, -4.4], 'too far: 0', 18)];
    if (kase === 'hole') return [arm(chain(L, [ang, 180]).pts, 'truth', { opacity: 0.6 }), truthText([-2.6, -4.4], 'too close: 0', 18)];
    if (kase === 'edge') return [arm(chain(L, [ang, 0]).pts, 'truth', { opacity: 0.7 }), truthText([-2.6, -4.4], 'straight: 1', 18)];
    if (kase === 'inner') return [arm(chain(L, [ang, 180]).pts, 'truth', { opacity: 0.7 }), truthText([-2.6, -4.4], 'folded: 1', 18)];
    const a = twoLinkIK(L[0]!, L[1]!, p[0], p[1], true)!, b = twoLinkIK(L[0]!, L[1]!, p[0], p[1], false)!;
    return [arm(chain(L, [a[0] / D, a[1] / D]).pts, 'truth', { opacity: 0.7 }), arm(chain(L, [b[0] / D, b[1] / D]).pts, 'truth', { opacity: 0.5 }), truthText([-2.6, -4.4], 'two elbows: 2', 18)];
  },
  hints: ({ L, p }) => [
    [ring(p, 0.5)],
    [circ([0, 0], L[0]!, 'hint', true), note([0, L[0]! + 0.3], 'elbow here', 14)],
    [circ(p, L[1]!, 'hint', true)],
    [note([0, -4.7], 'count crossings')],
  ],
  misconceptions: [
    { test: (v, { kase }) => (kase === 'edge' || kase === 'inner') && v === 2, hint: () => [note([0, 4.4], 'circles just touch')] },
    { test: (v, { kase }) => kase === 'hole' && v > 0, hint: () => [note([0, 4.4], 'folded arm still too far')] },
    { test: (v, { kase }) => kase === 'in' && v === 1, hint: () => [note([0, 4.4], 'flip the elbow too')] },
  ],
});

const iscTh = (L: readonly number[], rr: number) => Math.acos(Math.max(-1, Math.min(1, (rr * rr - L[0]! ** 2 - L[1]! ** 2) / (2 * L[0]! * L[1]!)))) / D;
const iscSketch = defineProbe<{ L: number[] }, number[]>({
  id: 'kinematics.ik-solution-count/elbows-merge', concept: 'kinematics.ik-solution-count', pattern: 'sketch-curve', prompt: 'Sketch θ₂ > 0 as target moves out.', difficulty: 4,
  generate: (r) => ({ L: r.pick([[2, 1], [2.5, 1.5], [2, 1.5], [2.5, 1], [3, 1.5]]) }),
  scene: ({ L }) => {
    const lo = L[0]! - L[1]!, hi = L[0]! + L[1]!;
    const ticks = Array.from({ length: Math.round((hi - lo) / 0.5) + 1 }, (_, i) => lo + i * 0.5);
    return scene2([100 * lo - 90, -215, 100 * hi + 40, 225],
      ...[-180, -90, 0, 90, 180].flatMap((y): El2[] => [{ ...seg([100 * lo, y], [100 * hi, y], 'fixed', 1), opacity: y === 0 ? 0.9 : 0.35 }, txt([100 * lo - 30, y], `${y}°`, 'fixed', 12)]),
      seg([100 * lo, -190], [100 * lo, 195], 'given', 1.5),
      ...ticks.filter((_, i) => i % 2 === 0).map((t) => txt([100 * t, -200], n(t), 'fixed', 12)), txt([100 * hi - 20, -180], 'target r', 'fixed', 13),
      txt([100 * (lo + hi) / 2, 205], `L = ${L[0]}, ${L[1]}`, 'given', 14));
  },
  widget: ({ L }) => ({ k: 'sketch', from: 100 * (L[0]! - L[1]!), to: 100 * (L[0]! + L[1]!), samples: 25, yMin: -180, yMax: 180 }),
  truth: ({ L }) => Array.from({ length: 25 }, (_, i) => iscTh(L, L[0]! - L[1]! + (2 * L[1]! * i) / 24)),
  // the two branches must meet: folded (θ₂ = 180°) at the inner edge, straight (θ₂ = 0) at the outer edge
  judge: (p, { L }) => {
    const t = Array.from({ length: 25 }, (_, i) => iscTh(L, L[0]! - L[1]! + (2 * L[1]! * i) / 24));
    const rms = Math.sqrt(p.reduce((s, y, k) => s + (y - t[k]!) ** 2, 0) / p.length);
    return { ok: Math.abs(p[0]! - 180) <= 15 && Math.abs(p[24]!) <= 15 && rms <= 0.08 * 360, err: rms };
  },
  reveal: ({ L }) => {
    const lo = L[0]! - L[1]!, hi = L[0]! + L[1]!;
    return [{ k: 'param', f: (s) => [100 * s, iscTh(L, s)], from: lo, to: hi, role: 'truth', width: 3 }, { k: 'param', f: (s) => [100 * s, -iscTh(L, s)], from: lo, to: hi, role: 'truth', width: 1.5, dash: true },
      truthPoint([100 * hi, 0]), truthText([100 * hi - 40, 30], 'both meet', 14), truthPoint([100 * lo, 180]), truthPoint([100 * lo, -180]), truthText([100 * lo + 55, 150], 'same pose', 14)];
  },
  hints: ({ L }) => {
    const lo = L[0]! - L[1]!, hi = L[0]! + L[1]!, r90 = Math.sqrt(L[0]! ** 2 + L[1]! ** 2);
    return [
      [box([100 * (lo + hi) / 2, 205], 110, 26)],
      [{ k: 'param', f: (s) => [100 * s, -iscTh(L, s)], from: lo, to: hi, role: 'hint', width: 2 }, txt([100 * (lo + hi) / 2, -150], 'θ₂ < 0', 'hint', 14), nudge([100 * (lo + hi) / 2, -60], [100 * (lo + hi) / 2, 40], 'mirror image')],
      [mark([100 * lo, 180], 'folded'), mark([100 * hi, 0], 'straight')],
      [mark([100 * r90, 90], '90°')],
    ];
  },
  misconceptions: [
    { test: (p) => p.slice(3, 22).every((y) => y < 0), hint: ({ L }) => [note([100 * (L[0]! + L[1]!) - 60, 140], 'the other flip')] },
    { test: (p) => Math.abs(p[24]!) > 15, hint: ({ L }) => [note([100 * (L[0]! + L[1]!) - 60, 120], 'straight arm: θ₂ = 0')] },
    { test: (p) => Math.abs(p[0]! - 180) > 15 && p[0]! > 0, hint: ({ L }) => [note([100 * (L[0]! - L[1]!) + 70, 120], 'folded: θ₂ = 180°')] },
  ],
});

type Zone = 'outside' | 'inside' | 'hole' | 'edges';
const zoneEls = (z: Zone, L: readonly number[], role: Role = 'accent'): El2[] => {
  const lo = L[0]! - L[1]!, hi = L[0]! + L[1]!;
  const outline: El2[] = [circ([0, 0], hi, 'fixed'), circ([0, 0], lo, 'fixed')];
  if (z === 'outside') return [...outline, ...sector([0, 0], hi, hi + 0.9, 0, 360, role, 36)];
  if (z === 'inside') return [...outline, ...sector([0, 0], lo, hi, 0, 360, role, 36)];
  if (z === 'hole') return [...outline, ...sector([0, 0], 0, lo, 0, 360, role, 30)];
  return [{ ...circ([0, 0], hi, role), dash: false }, circ([0, 0], lo, role), { ...circ([0, 0], hi - 0.04, role) }, circ([0, 0], lo + 0.04, role)];
};
const ZONES: Zone[] = ['outside', 'inside', 'hole', 'edges'];
const iscRegions = defineProbe<{ L: number[]; N: number }, number[]>({
  id: 'kinematics.ik-solution-count/solution-zones', concept: 'kinematics.ik-solution-count', pattern: 'pick-picture', prompt: 'Pick every zone with exactly this many solutions.', difficulty: 3,
  generate: (r) => ({ L: [3, r.pick([1, 1.5])], N: r.pick([0, 1, 2, 2]) }),
  scene: ({ L, N }) => scene2([-5.4, -5.4, 5.4, 5.4], grid(1), arm(chain(L, [40, -100]).pts), txt([-3.0, 4.9], `${N} solution${N === 1 ? '' : 's'}`, 'accent', 26), txt([3.0, 4.9], `L = ${L.join(', ')}`, 'given', 16)),
  widget: ({ L }) => ({ k: 'pick', options: ZONES.map((z) => card([-5.6, -5.6, 5.6, 5.6], ...zoneEls(z, L), pt([0, 0], 'given', undefined, 5))) }),
  truth: ({ N }) => (N === 0 ? [0, 2] : N === 1 ? [3] : [1]),
  reveal: ({ L, N }) => (N === 0 ? [...zoneEls('outside', L, 'truth'), ...zoneEls('hole', L, 'truth')] : N === 1 ? zoneEls('edges', L, 'truth') : zoneEls('inside', L, 'truth')),
  hints: ({ L, N }) => {
    const lo = L[0]! - L[1]!, hi = L[0]! + L[1]!;
    // one demonstration per solution count; the asked count comes last
    const one: El2[] = [arm(chain(L, [150, 0]).pts, 'hint', { opacity: 0.8 }), arm(chain(L, [210, 180]).pts, 'hint', { opacity: 0.8 }), note(mulP(u(150), hi + 0.45), 'one pose', 14)];
    const pIn = mulP(u(-50), (lo + hi) / 2), a = twoLinkIK(L[0]!, L[1]!, pIn[0], pIn[1], true)!, b = twoLinkIK(L[0]!, L[1]!, pIn[0], pIn[1], false)!;
    const two: El2[] = [arm(chain(L, [a[0] / D, a[1] / D]).pts, 'hint', { opacity: 0.8 }), arm(chain(L, [b[0] / D, b[1] / D]).pts, 'hint', { opacity: 0.8 }), mark(pIn), note(addP(pIn, [0.4, -0.55]), 'two poses', 14)];
    const pOut = mulP(u(100), hi + 0.6), pHole = mulP(u(255), lo * 0.45);
    const none: El2[] = [arm(chain(L, [100, 0]).pts, 'hint', { opacity: 0.8 }), mark(pOut), arm(chain(L, [255, 180]).pts, 'hint', { opacity: 0.8 }), mark(pHole), note([-1.8, -4.4], 'none: misses', 14)];
    const order = N === 0 ? [two, one, none] : N === 1 ? [none, two, one] : [none, one, two];
    return [[box([-3.0, 4.9], 4.2, 0.8)], order[0]!, order[1]!, order[2]!];
  },
  misconceptions: [{ test: (p, { N }) => N === 0 && !p.includes(2), hint: () => [note([0, 4.2], 'the hole too')] }],
});
P.push(iscCount, iscSketch, iscRegions);

// ═════════════ 29. subproblem 1 ═════════════
const sp1Angle = defineProbe<{ a0: number; th: number; rho: number; h: number }, number>({
  id: 'kinematics.subproblem-1/turn-p-onto-q', concept: 'kinematics.subproblem-1', pattern: 'set-value', prompt: 'What turn about the axis takes p→q?', difficulty: 3,
  generate: (r) => ({ a0: r.pick([-30, 0, 30, 60]), th: r.pick([45, 90, 135, -45, -90, -135, 180]), rho: r.pick([1.2, 1.5]), h: r.pick([0.8, 1.2]) }),
  scene: ({ a0, th, rho, h }) => {
    const c: V3 = [0, 0, h], p = ad3(c, [rho * Math.cos(a0 * D), rho * Math.sin(a0 * D), 0]), q = ad3(c, [rho * Math.cos((a0 + th) * D), rho * Math.sin((a0 + th) * D), 0]), v = cam(5.6, [0, 0, 0.75], -1.1, 0.95);
    return scene3([
      { k: 'floor', size: 4, step: 0.5 }, { k: 'axis3', point: [0, 0, 1], dir: [0, 0, 1], length: 3.2, role: 'accent' }, { k: 'arrow3', from: [0, 0, 2.1], to: [0, 0, 2.5], role: 'accent', label: 'ω' },
      { k: 'path3', pts: circle3(c, [0, 0, 1], [rho, 0, 0]), role: 'fixed' },
      { k: 'segment3', a: c, b: p, role: 'fixed' }, { k: 'segment3', a: c, b: q, role: 'fixed' },
      { k: 'point3', at: p, role: 'given', size: 0.08, label: 'p' }, { k: 'point3', at: q, role: 'accent', size: 0.08, label: 'q' },
      hudT(v, -0.75, 0.85, '+ = counter-clockwise from tip', 'given'),
    ], v);
  },
  widget: () => ({ k: 'value', min: -180, max: 180, step: 15, start: 0, display: 'slider' }),
  truth: ({ th }) => th,
  judge: (x, { th }) => { const e = adiff(x, th); return { ok: e < 7.6, err: e }; },
  reveal: ({ a0, th, rho, h }) => [{ k: 'path3', pts: circle3([0, 0, h], [0, 0, 1], [rho, 0, 0], a0, a0 + th, 16), role: 'truth' }, t3([0, 0, h + 0.5], `θ = ${dg(th)}`, 'truth')],
  hints: ({ a0, th, rho, h }) => [
    [ring3(ad3([0, 0, h], [rho * Math.cos(a0 * D), rho * Math.sin(a0 * D), 0]), 0.2), ring3(ad3([0, 0, h], [rho * Math.cos((a0 + th) * D), rho * Math.sin((a0 + th) * D), 0]), 0.2)],
    [{ k: 'path3', pts: circle3([0, 0, h], [0, 0, 1], [rho * 0.5, 0, 0], a0, a0 + 60, 8), role: 'hint' }, note3(ad3([0, 0, h], sc3([Math.cos((a0 + 60) * D), Math.sin((a0 + 60) * D), 0], 0.7)), '+ way')],
    [{ k: 'path3', pts: circle3([0, 0, 0.02], [0, 0, 1], [rho, 0, 0], a0, a0 + th, 16), role: 'hint' }, note3([0, 0, 0.15], 'shadow on floor')],
    Array.from({ length: 8 }, (_, k): El3 => ({ k: 'segment3', a: [0, 0, h], b: ad3([0, 0, h], [rho * Math.cos((a0 + k * 45) * D), rho * Math.sin((a0 + k * 45) * D), 0]), role: 'hint', width: 1 })),
  ],
  misconceptions: [{ test: (x, { th }) => Math.abs(th) !== 180 && adiff(x, -th) < 7.6, hint: () => [note3([0, 0, 2.4], 'mind the sign')] }],
});

type SpCand = { a: number; r: number; h: number; ok: boolean };
const sp1Card = (pr: number, pa: number, ph: number, q: SpCand | null, role: Role = 'accent'): El2[] => [
  circ([0, 0], pr, 'fixed', true), axisSym([0.01, -0.03], true, 'given', 16), pt(mulP(u(pa), pr), 'given', 'p', 6),
  seg([2.4, -1.4], [2.4, 1.4], 'fixed', 2), seg([2.2, ph], [2.6, ph], 'given', 3), txt([2.4, 1.65], 'height', 'fixed', 12),
  ...(q ? [pt(mulP(u(q.a), q.r), role, 'q', 7), seg([2.25, q.h], [2.55, q.h], role, 5)] : []),
];
const sp1Pick = defineProbe<{ pr: number; pa: number; ph: number; c: SpCand[] }, number[]>({
  id: 'kinematics.subproblem-1/which-q-reachable', concept: 'kinematics.subproblem-1', pattern: 'pick-picture', prompt: 'Pick every q that turning p reaches.', difficulty: 3,
  generate: (r) => {
    const pr = r.pick([1, 1.2]), pa = r.pick([0, 30, 200]), ph = r.pick([-0.4, 0, 0.5]);
    for (;;) {
      const c: SpCand[] = Array.from({ length: 4 }, () => {
        const k = r.pick(['ok', 'ok', 'r', 'h']), a = r.int(0, 7) * 45 + 10;
        return k === 'ok' ? { a, r: pr, h: ph, ok: true } : k === 'r' ? { a, r: r.pick([pr - 0.5, pr + 0.4]), h: ph, ok: false } : { a, r: pr, h: ph + r.pick([-0.6, 0.6]), ok: false };
      });
      if (c.some((q) => q.ok) && c.some((q) => !q.ok)) return { pr, pa, ph, c };
    }
  },
  scene: ({ pr, pa, ph }) => scene2([-2.2, -2.2, 3.2, 2.4], ...sp1Card(pr, pa, ph, null), txt([0, 2.0], 'top view', 'fixed', 14), txt([-1.5, -1.9], 'axis ⊙', 'given', 14)),
  widget: ({ pr, pa, ph, c }) => ({ k: 'pick', options: c.map((q) => card([-2.0, -2.0, 3.0, 2.0], ...sp1Card(pr, pa, ph, q))) }),
  truth: ({ c }) => c.map((q, i) => (q.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ pr }) => [circ([0, 0], pr, 'truth'), truthText([0, -1.9], 'same circle, height', 15)],
  hints: ({ pr, ph }) => [[ring([2.4, ph], 0.35)], [note([0.3, 1.6], 'same height?')], [circ([0, 0], pr, 'hint')], [note([0.3, -1.6], 'both must match')]],
  misconceptions: [{ test: (p, { c }) => p.some((i) => !c[i]!.ok && c[i]!.r === c[0]!.r && c[i]!.h !== c.find((q) => q.ok)?.h), hint: () => [note([0.3, 2.2], 'turning keeps height')] }],
});

const sp1Sign = defineProbe<{ ctr: V2; out: boolean; a0: number; th: number; rho: number }, number>({
  id: 'kinematics.subproblem-1/signed-angle', concept: 'kinematics.subproblem-1', pattern: 'set-value', prompt: 'Signed angle about this axis, p to q?', difficulty: 3,
  generate: (r) => ({ ctr: [r.int(-1, 1), r.int(-1, 0)], out: r() < 0.5, a0: r.int(0, 11) * 30, th: r.sign() * r.pick([30, 60, 90, 120, 150]), rho: r.pick([1.5, 2]) }),
  scene: ({ ctr, out, a0, th, rho }) => {
    const p = addP(ctr, mulP(u(a0), rho)), q = addP(ctr, mulP(u(a0 + th), rho));
    return scene2([-3.8, -3.8, 3.8, 3.4], grid(1), circ(ctr, rho, 'fixed', true), axisSym(ctr, out, 'accent', 26), seg(ctr, p, 'fixed', 1.5), seg(ctr, q, 'fixed', 1.5),
      pt(p, 'given', 'p', 7), pt(q, 'accent', 'q', 7), txt([-2.2, 3.0], out ? 'axis ⊙: outward' : 'axis ⊗: inward', 'accent', 16));
  },
  widget: () => ({ k: 'value', min: -180, max: 180, step: 15, start: 0, display: 'slider' }),
  truth: ({ out, th }) => (out ? th : -th),
  reveal: ({ ctr, a0, th, rho, out }) => [{ k: 'polyline', pts: arcPts(ctr, rho, a0, a0 + th, 16), role: 'truth', width: 4 }, truthText(addP(ctr, mulP(u(a0 + th / 2), rho * 0.5)), `θ = ${dg(out ? th : -th)}`, 18)],
  hints: ({ ctr, out, a0, th, rho }) => [
    [ring(ctr, 0.45)],
    [...curl(ctr, 0.8, 20, out ? 140 : -100, 'hint', '+ turn')],
    [{ k: 'polyline', pts: arcPts(ctr, rho, a0, a0 + th, 16), role: 'hint', width: 3 }],
    Array.from({ length: 12 }, (_, k) => seg(ctr, addP(ctr, mulP(u(k * 30), rho)), 'hint', 1)),
  ],
  misconceptions: [{ test: (x, { out, th }) => x === (out ? -th : th), hint: () => [note([2.2, -3.4], 'right-hand rule')] }],
});
P.push(sp1Angle, sp1Pick, sp1Sign);

// ═════════════ 30. subproblem 2 ═════════════
const sp2Place = defineProbe<{ c: V3; a: number; b: number }, V3>({
  id: 'kinematics.subproblem-2/place-c', concept: 'kinematics.subproblem-2', pattern: 'place-point', prompt: 'Place a point c where the circles meet.', difficulty: 4,
  generate: (r) => ({ c: [r.pick([0.5, 1]), r.pick([-1, 1, 1.5]), r.pick([0.5, 1])], a: r.pick([90, -90, 180]), b: r.pick([90, -90, 180]) }),
  scene: ({ c, a, b }) => {
    const p = cl3(mulV(rotZ(a * D), c)), q = cl3(mulV(rotX(b * D), c)), v = cam(6.5, [0.2, 0, 0.5], -0.6, 0.45);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 4.4, role: 'z' }, { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], length: 4.4, role: 'x' },
      t3([0, 0, 2.3], 'axis 2', 'z'), t3([2.3, 0, 0.15], 'axis 1', 'x'),
      { k: 'path3', pts: circle3([0, 0, c[2]], [0, 0, 1], [Math.hypot(c[0], c[1]), 0, 0]), role: 'fixed' },
      { k: 'path3', pts: circle3([c[0], 0, 0], [1, 0, 0], [0, Math.hypot(c[1], c[2]), 0]), role: 'fixed' },
      { k: 'point3', at: p, role: 'given', size: 0.08, label: 'p' }, { k: 'point3', at: q, role: 'accent', size: 0.08, label: 'q' },
      hudT(v, -0.7, 0.86, 'p about 2, then 1 → q', 'given'),
    ], v);
  },
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ c }) => c,
  judge: (x, { c }) => { const e = Math.min(d3(x, c), d3(x, [c[0], -c[1], c[2]])); return { ok: e <= 0.25, err: e }; },
  reveal: ({ c }) => [{ k: 'point3', at: c, role: 'truth', size: 0.1, label: 'c' }, { k: 'point3', at: [c[0], -c[1], c[2]], role: 'truth', size: 0.1, label: 'c′' }],
  hints: ({ c, a, b }) => [
    [ring3(cl3(mulV(rotZ(a * D), c)), 0.2), ring3(cl3(mulV(rotX(b * D), c)), 0.2)],
    [note3([0, 0, 2.7], 'c on both circles')],
    [{ k: 'path3', pts: circle3([0, 0, c[2]], [0, 0, 1], [Math.hypot(c[0], c[1]), 0, 0]), role: 'hint' }, note3([-0.9, 0, c[2] + 0.35], `height ${c[2]}`)],
    [{ k: 'path3', pts: circle3([c[0], 0, 0], [1, 0, 0], [0, Math.hypot(c[1], c[2]), 0]), role: 'hint' }, note3([c[0], 0, -0.3], `x = ${c[0]}`)],
  ],
  misconceptions: [{ test: (x, { c, a }) => d3(x, cl3(mulV(rotZ(a * D), c))) < 0.25, hint: () => [note3([0, 0, 3.0], 'p itself is not c')] }],
});

type CirCase = 0 | 1 | 2;
const sp2Count = defineProbe<{ k: CirCase; a1: V2; a2: V2; r1: number; r2: number; pa: number; qa: number }, number>({
  id: 'kinematics.subproblem-2/how-many-c', concept: 'kinematics.subproblem-2', pattern: 'count', prompt: 'How many in-between points c exist?', difficulty: 2,
  generate: (r) => {
    const k = r.pick<CirCase>([0, 1, 1, 2, 2, 2]), r1 = r.pick([1.5, 2]), r2 = r.pick([1, 1.5]);
    const d = k === 2 ? r.pick([r1 + r2 - 0.8, Math.abs(r1 - r2) + 1.0]) : k === 1 ? r1 + r2 : r1 + r2 + r.pick([0.8, 1.2]);
    const a1: V2 = [-d / 2, 0], a2: V2 = [d / 2, 0];
    return { k, a1, a2, r1, r2, pa: r.pick([30, 60, -45]), qa: r.pick([120, 150, 210]) };
  },
  scene: ({ a1, a2, r1, r2, pa, qa }) => scene2([-4.8, -3.2, 4.8, 3.4], circ(a1, r1, 'fixed', true), circ(a2, r2, 'fixed', true), axisSym(a1, true, 'accent', 20), axisSym(a2, true, 'accent', 20),
    txt(addP(a1, [0, -0.5]), 'axis 1', 'accent', 13), txt(addP(a2, [0, -0.5]), 'axis 2', 'accent', 13),
    pt(addP(a2, mulP(u(pa), r2)), 'given', 'p', 7), pt(addP(a1, mulP(u(qa), r1)), 'accent', 'q', 7), txt([0, 3.0], 'c: on p’s and q’s circles', 'given', 16)),
  widget: () => ({ k: 'count', max: 4, start: 3 }),
  truth: ({ k }) => k,
  reveal: ({ a1, a2, r1, r2 }) => {
    const d = dst(a1, a2); if (d > r1 + r2 + 1e-6) return [truthText([0, -2.8], 'circles never meet', 16)];
    const x = (d * d + r1 * r1 - r2 * r2) / (2 * d), y = Math.sqrt(Math.max(0, r1 * r1 - x * x));
    return [truthPoint([a1[0] + x, y], 'c'), ...(y > 1e-6 ? [truthPoint([a1[0] + x, -y], 'c′')] : [])];
  },
  hints: ({ a1, a2, r1, r2 }) => [
    [ring(a1, 0.4), ring(a2, 0.4)],
    [note([0, -2.6], 'count crossings')],
    [seg(a1, a2, 'hint', 2.5), note(mulP(addP(a1, a2), 0.5), `d = ${n(dst(a1, a2))}`, 14)],
    [note([0, -3.0], `r₁ + r₂ = ${n(r1 + r2)}`)],
  ],
  misconceptions: [{ test: (v, { k }) => k === 1 && v === 2, hint: () => [note([0, 2.5], 'they just touch')] }],
});

const sp2Turn = defineProbe<{ which: 1 | 2; c: V2; t1: number; t2: number }, number>({
  id: 'kinematics.subproblem-2/turn-through-c', concept: 'kinematics.subproblem-2', pattern: 'set-value', prompt: 'Set the asked turn through c.', difficulty: 3,
  generate: (r) => ({ which: r.pick([1, 2] as const), c: [r.pick([-0.3, 0, 0.3]), r.pick([1.2, 1.5])], t1: r.sign() * r.pick([30, 60, 90, 120]), t2: r.sign() * r.pick([30, 60, 90, 120]) }),
  scene: ({ which, c, t1, t2 }) => {
    const A1: V2 = [1.4, 0], A2: V2 = [-1.4, 0], p = rotP(c, -t2, A2), q = rotP(c, t1, A1);
    return scene2([-4.6, -3.6, 4.6, 3.8], circ(A2, dst(c, A2), 'fixed', true), circ(A1, dst(c, A1), 'fixed', true), axisSym(A1, true, 'accent', 20), axisSym(A2, true, 'accent', 20),
      txt(addP(A1, [0, -0.5]), 'axis 1', 'accent', 13), txt(addP(A2, [0, -0.5]), 'axis 2', 'accent', 13),
      pt(p, 'given', 'p', 7), pt(c, 'given', 'c', 7), pt(q, 'accent', 'q', 7),
      txt([0, 3.4], which === 2 ? 'θ₂: p → c about axis 2' : 'θ₁: c → q about axis 1', 'accent', 18));
  },
  widget: () => ({ k: 'value', min: -180, max: 180, step: 15, start: 0, display: 'slider' }),
  truth: ({ which, t1, t2 }) => (which === 1 ? t1 : t2),
  reveal: ({ which, c, t1, t2 }) => { const A: V2 = which === 1 ? [1.4, 0] : [-1.4, 0], s = which === 1 ? c : rotP(c, -t2, A), t = which === 1 ? t1 : t2; return [{ k: 'polyline', pts: arcPts(A, dst(c, A), angOf(subP(s, A)), angOf(subP(s, A)) + t, 16), role: 'truth', width: 4 }, truthText([0, -3.2], `θ${which === 1 ? '₁' : '₂'} = ${dg(t)}`, 18)]; },
  hints: ({ which, c, t1, t2 }) => {
    const A: V2 = which === 1 ? [1.4, 0] : [-1.4, 0], s = which === 1 ? c : rotP(c, -t2, A), e = which === 1 ? rotP(c, t1, A) : c, t = which === 1 ? t1 : t2;
    return [
      [ring(A, 0.45)],
      [seg(A, s, 'hint', 2), seg(A, e, 'hint', 2), ...curl(A, 0.6, 20, 120, 'hint', '+ turn')],
      [{ k: 'polyline', pts: arcPts(A, dst(c, A), angOf(subP(s, A)), angOf(subP(s, A)) + t, 16), role: 'hint', width: 3 }],
      Array.from({ length: 12 }, (_, k) => seg(A, addP(A, mulP(u(k * 30), dst(c, A))), 'hint', 1)),
    ];
  },
  misconceptions: [
    { test: (x, { which, t1, t2 }) => x === -(which === 1 ? t1 : t2), hint: () => [note([0, -3.3], 'counter-clockwise is +')] },
    { test: (x, { which, t1, t2 }) => t1 !== t2 && x === (which === 1 ? t2 : t1), hint: () => [note([0, -3.3], 'the other axis')] },
  ],
});
/** Rotate a 3D point about a unit axis through the origin by deg (right-hand). */
const rotAbout = (w: V3, deg: number, x: V3): V3 => cl3(mulV(rodrigues(w, deg * D), x));
// Face-on view of the plane of the two crossing axes (r at the origin): p's circle about axis 2 is seen edge-on as a
// segment ⟂ axis 2 through p's shadow, q's circle about axis 1 as a segment ⟂ axis 1 through q's shadow; c's shadow
// (the foot α ω₁ + β ω₂) is where they cross.
type FootI = { phi: number; f: V2; g: number; t1: number; t2: number };
const footPQ = ({ phi, f, g, t1, t2 }: FootI) => {
  const w2: V3 = [Math.cos(phi * D), Math.sin(phi * D), 0], c: V3 = [f[0], f[1], g];
  const p = rotAbout(w2, -t2, c), q = rotAbout([1, 0, 0], t1, c);
  return { w2, c, p, q, pp: [p[0], p[1]] as V2, qq: [q[0], q[1]] as V2, rho: Math.hypot(f[0], f[1], g) };
};
/** The foot from the two height conditions: ω₁·z = ω₁·q and ω₂·z = ω₂·p. */
const footSolve = (phi: number, h1: number, h2: number): V2 => { const cs = Math.cos(phi * D), sn = Math.sin(phi * D); return clP([h1, (h2 - cs * h1) / sn]); };
const dot2 = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const sp2Foot = defineProbe<FootI, V2>({
  id: 'kinematics.subproblem-2/foot-of-c', concept: 'kinematics.subproblem-2', pattern: 'place-point', prompt: 'Face-on view: where is c’s shadow?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const i: FootI = { phi: r.pick([60, 75, 90, 105, 120]), f: [r.int(-3, 3) * 0.5, r.int(-3, 3) * 0.5], g: r.pick([0.8, 1.1, 1.4]), t1: r.sign() * r.pick([60, 90, 120, 150]), t2: r.sign() * r.pick([60, 90, 120, 150]) };
      const L = lenP(i.f); if (L < 0.6 || L > 1.8) continue;
      const { pp, qq } = footPQ(i);
      if (dst(pp, i.f) < 0.7 || dst(qq, i.f) < 0.7 || dst(pp, qq) < 0.7 || [pp, qq].some((x) => Math.abs(x[0]) > 2.7 || Math.abs(x[1]) > 2.5)) continue;
      return i;
    }
  },
  scene: (i) => {
    const { w2, pp, qq } = footPQ(i), a2: V2 = [w2[0], w2[1]];
    return scene2([-3.2, -3.0, 3.2, 3.2], seg([-3.1, 0], [3.1, 0], 'accent', 2, true), seg(mulP(a2, -3.0), mulP(a2, 3.0), 'accent', 2, true),
      txt([2.6, -0.3], 'axis 1', 'accent', 14), txt(addP(mulP(a2, 2.75), [0.45, 0]), 'axis 2', 'accent', 14), pt([0, 0], 'fixed', 'r', 5),
      pt(pp, 'given', 'p', 7), pt(qq, 'accent', 'q', 7), txt([-1.9, 2.9], 'p →(2) c →(1) q', 'given', 16), txt([1.9, 2.9], 'face-on view', 'fixed', 14));
  },
  widget: () => ({ k: 'point', start: [-2.6, -2.5], snap: 0.1 }),
  truth: (i) => { const { w2, pp, qq } = footPQ(i); return footSolve(i.phi, qq[0], dot2(pp, [w2[0], w2[1]])); },
  tolerance: 0.25,
  reveal: (i) => {
    const { w2, pp, qq } = footPQ(i), a2: V2 = [w2[0], w2[1]], f = footSolve(i.phi, qq[0], dot2(pp, a2));
    return [seg(addP(pp, mulP(perpP(a2), -3)), addP(pp, mulP(perpP(a2), 3)), 'truth', 1.5, true), seg([qq[0], -3], [qq[0], 3], 'truth', 1.5, true), truthPoint(f, 'c’s foot')];
  },
  hints: (i) => {
    const { w2, pp, qq, rho } = footPQ(i), a2: V2 = [w2[0], w2[1]], h2 = dot2(pp, a2), h1 = qq[0], r2 = Math.sqrt(Math.max(0, rho * rho - h2 * h2)), r1 = Math.sqrt(Math.max(0, rho * rho - h1 * h1));
    const c2 = mulP(a2, h2), n2 = perpP(a2);
    return [
      [ring(pp, 0.35), ring(qq, 0.35)],
      [seg(pp, c2, 'hint', 2.5, true), mark(c2, 'p’s height'), note([-1.9, 2.4], 'circles seen edge-on', 14)],
      [hseg(addP(c2, mulP(n2, -r2)), addP(c2, mulP(n2, r2)), 4), note(addP(c2, mulP(n2, r2 + 0.3)), 'p’s circle', 14)],
      [hseg([h1, -r1], [h1, r1], 4), note([h1, r1 + 0.3], 'q’s circle', 14)],
    ];
  },
  misconceptions: [
    { test: (x, i) => { const { w2, pp, qq } = footPQ(i), s = footSolve(i.phi, pp[0], dot2(qq, [w2[0], w2[1]])); return dst(x, s) < 0.25; }, hint: () => [note([0, -2.7], 'p turns about axis 2')] },
    { test: (x, i) => dst(x, footPQ(i).pp) < 0.25, hint: () => [note([0, -2.7], 'c is not p')] },
  ],
});

/** How far c sits off the axes' plane: it keeps p's distance from r, so (lift)² = |p − r|² − |foot|². */
const sp2Lift = defineProbe<{ rho: number; d: number; pa: number }, number>({
  id: 'kinematics.subproblem-2/lift-off', concept: 'kinematics.subproblem-2', pattern: 'set-value', prompt: 'How far above the plane is c?', difficulty: 3,
  generate: (r) => { for (;;) { const rho = r.pick([2, 2.5, 3]), d = r.pick([0.6, 1, 1.4, 1.8, 2.2]); if (d <= rho - 0.4) return { rho, d, pa: r.pick([125, 140, 155]) }; } },
  scene: ({ rho, d, pa }) => {
    const p = mulP(u(pa), rho);
    return scene2([-3.6, -3.2, 3.8, 3.6], seg([-3.5, 0], [3.7, 0], 'fixed', 3), txt([-2.6, -0.4], 'axes plane', 'fixed', 13), pt([0, 0], 'given', 'r', 6),
      seg([0, 0], p, 'given', 2), pt(p, 'given', 'p', 7), txt(addP(mulP(p, 0.5), mulP(u(pa + 90), 0.45)), `|p − r| = ${rho}`, 'given', 15),
      seg([d, 0], [d, 3.4], 'fixed', 1.5, true), pt([d, 0], 'accent', undefined, 6), { k: 'interval', a: 0, b: d, y: -0.75, role: 'accent' }, txt([d / 2, -1.2], `foot ${d}`, 'accent', 14),
      txt([2.6, 3.3], 'side view', 'fixed', 13));
  },
  live: ({ d }, v) => [pt([d, v], 'accent', 'c', 7)],
  widget: () => ({ k: 'value', min: 0, max: 3.4, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ rho, d }) => Math.sqrt(rho * rho - d * d),
  tolerance: 0.1,
  reveal: ({ rho, d }) => { const h = Math.sqrt(rho * rho - d * d); return [seg([0, 0], [d, h], 'truth', 2.5), seg([d, 0], [d, h], 'truth', 3), truthPoint([d, h], 'c'), truthPoint([d, -h], 'c′'), truthText([2.4, 2.7], `√(${rho}² − ${d}²) = ${n(h)}`, 15)]; },
  hints: ({ rho, d }) => [
    [ring([d, 0], 0.35)],
    [note([-1.6, 3.2], '|c − r| = |p − r|')],
    [circ([0, 0], rho, 'hint', true)],
    [hseg([0, 0], [d, 0], 4), note([d + 0.9, 0.45], 'right angle', 14)],
  ],
  misconceptions: [
    { test: (v, { rho, d }) => Math.abs(v - (rho - d)) < 0.1, hint: () => [note([1.2, 1.4], 'right triangle, not difference')] },
    { test: (v, { rho }) => Math.abs(v - rho) < 0.1, hint: () => [note([1.2, 1.4], 'c sits above the foot')] },
  ],
});

/** Which q make Subproblem 2 solvable: q must sit on p's sphere about r, and q's circle must still meet p's circle. Axes: 1 along x, 2 along z, crossing at r. */
const SW_R: V3 = [0, 0, 1.7];
type SwCand = { q: V3; kind: 'ok' | 'radius' | 'miss' };
const swCircles = (p: V3, q: V3): El3[][] => {
  const pz = p[2] - SW_R[2], qx = q[0];
  return [
    [{ k: 'path3', pts: circle3(ad3(SW_R, [0, 0, pz]), [0, 0, 1], [Math.hypot(p[0], p[1]), 0, 0]), role: 'fixed' }],
    [{ k: 'path3', pts: circle3(ad3(SW_R, [qx, 0, 0]), [1, 0, 0], [0, Math.hypot(q[1], q[2] - SW_R[2]), 0]), role: 'accent' }],
  ];
};
const swAxes = (): El3[] => [
  { k: 'floor', size: 5, step: 0.5 },
  { k: 'axis3', point: SW_R, dir: [1, 0, 0], length: 4.4, role: 'x', label: 'axis 1' }, { k: 'axis3', point: SW_R, dir: [0, 0, 1], length: 4.0, role: 'z', label: 'axis 2' },
  { k: 'point3', at: SW_R, role: 'fixed', size: 0.06, label: 'r' },
];
const SW_V = cam(7, [0.2, 0, 1.6], -0.6, 0.4);
const sp2Which = defineProbe<{ rho: number; p: V3; c: SwCand[] }, number[]>({
  id: 'kinematics.subproblem-2/which-q-works', concept: 'kinematics.subproblem-2', pattern: 'pick-picture', prompt: 'Pick every q the two turns can reach.', difficulty: 4,
  generate: (r) => {
    const rho = r.pick([1.4, 1.6]), e = r.pick([40, 50]), az = r.pick([60, 120, 210, 300]);
    const p = cl3(ad3(SW_R, [rho * Math.cos(e * D) * Math.cos(az * D), rho * Math.cos(e * D) * Math.sin(az * D), rho * Math.sin(e * D)]));
    const pz = p[2] - SW_R[2];
    for (;;) {
    const kinds = r.shuffle(['ok', 'miss', r.pick(['ok', 'radius']), r.pick(['radius', 'ok', 'miss'])] as SwCand['kind'][]);
    const c: SwCand[] = [];
    for (const kind of kinds) {
      for (let tries = 0; tries < 500; tries++) {
        const R = kind === 'radius' ? rho + r.pick([-0.5, 0.5]) : rho, a = r.int(0, 23) * 15, b = r.int(-3, 5) * 15;
        const q = cl3(ad3(SW_R, [R * Math.cos(b * D) * Math.cos(a * D), R * Math.cos(b * D) * Math.sin(a * D), R * Math.sin(b * D)]));
        const qx = q[0], gap = rho * rho - qx * qx - pz * pz;
        const ok = kind === 'ok' ? gap > 0.35 : kind === 'miss' ? gap < -0.35 : true;
        if (ok && d3(q, p) > 0.5 && c.every((o) => d3(o.q, q) > 0.5)) { c.push({ q, kind }); break; }
      }
    }
    if (c.length === 4) return { rho, p, c };
    }
  },
  scene: ({ rho, p }) => scene3([...swAxes(), ...swCircles(p, p)[0]!, { k: 'point3', at: p, role: 'given', size: 0.08, label: 'p' }, hudT(SW_V, -0.7, 0.86, `|p − r| = ${rho}`, 'given'), hudT(SW_V, -0.7, 0.72, 'p →(2) c →(1) q', 'fixed')], SW_V),
  widget: ({ p, c }) => ({ k: 'pick', options: c.map((x) => scene3([...swAxes(), ...swCircles(p, x.q).flat(), { k: 'point3', at: p, role: 'given', size: 0.07, label: 'p' }, { k: 'point3', at: x.q, role: 'accent', size: 0.09, label: 'q' },
    hudT(SW_V, -0.6, 0.82, `|q − r| = ${n(d3(x.q, SW_R), 1)}`, 'accent')], SW_V)) }),
  truth: ({ c }) => c.map((x, i) => (x.kind === 'ok' ? i : -1)).filter((i) => i >= 0),
  reveal: ({ rho, p }) => [{ k: 'sphere3', c: SW_R, r: rho, role: 'truth', opacity: 0.15 }, { k: 'plane3', point: [SW_R[0], SW_R[1], p[2]], normal: [0, 0, 1], size: 2 * rho, role: 'truth' }, t3(ad3(SW_R, [0, 0, rho + 0.5]), 'sphere + circles cross', 'truth')],
  hints: ({ rho, p }) => [
    [ring3(p, 0.2)],
    [note3(ad3(SW_R, [0, 0, rho + 0.6]), 'c on both circles')],
    [{ k: 'sphere3', c: SW_R, r: rho, role: 'hint', opacity: 0.15 }, note3(ad3(SW_R, [-rho - 0.3, 0, 0]), 'same sphere')],
    [{ k: 'plane3', point: [SW_R[0], SW_R[1], p[2]], normal: [0, 0, 1], size: 2 * rho, role: 'hint' }, note3(ad3(p, [0, 0, 0.35]), 'c at p’s height')],
  ],
  misconceptions: [
    { test: (s, { c }) => s.some((i) => c[i]!.kind === 'radius'), hint: ({ rho }) => [note3(ad3(SW_R, [0, 0, -rho - 0.2]), 'q is off p’s sphere')] },
    { test: (s, { c }) => s.some((i) => c[i]!.kind === 'miss'), hint: ({ rho }) => [note3(ad3(SW_R, [0, 0, -rho - 0.2]), 'those circles never meet')] },
  ],
});

/** Coincident axes: Subproblem 2 collapses to Subproblem 1, and any split θ₁ + θ₂ = θ works. */
const sp2Same = defineProbe<{ a0: number; th: number; t1: number; rho: number }, number>({
  id: 'kinematics.subproblem-2/same-axis', concept: 'kinematics.subproblem-2', pattern: 'set-value', prompt: 'Same axis: which θ₂ finishes the job?', difficulty: 3,
  generate: (r) => { for (;;) { const th = r.sign() * r.pick([60, 90, 120, 150]), t1 = r.sign() * r.pick([30, 60, 90, 120]); if (t1 !== th && Math.abs(wrapD(th - t1)) !== Math.abs(th)) return { a0: r.int(0, 11) * 30, th, t1, rho: r.pick([1.8, 2.2]) }; } },
  scene: ({ a0, th, t1, rho }) => {
    const p = mulP(u(a0), rho), q = mulP(u(a0 + th), rho);
    return scene2([-3.6, -3.6, 3.6, 3.4], grid(1), circ([0, 0], rho, 'fixed', true), axisSym([0, 0], true, 'accent', 26), seg([0, 0], p, 'fixed', 1.5), seg([0, 0], q, 'fixed', 1.5),
      pt(p, 'given', 'p', 7), pt(q, 'accent', 'q', 7), txt([-2.2, 3.0], 'axis 1 = axis 2', 'accent', 16), txt([2.0, 3.0], `θ₁ = ${dg(t1)}`, 'accent', 18),
      txt([0, -3.2], 'p →(θ₂) c →(θ₁) q', 'given', 15));
  },
  widget: () => ({ k: 'value', min: -180, max: 180, step: 15, start: 0, display: 'slider' }),
  truth: ({ th, t1 }) => wrapD(th - t1),
  judge: (x, { th, t1 }) => { const e = adiff(x, th - t1); return { ok: e < 7.6, err: e }; },
  reveal: ({ a0, th, t1, rho }) => {
    const t2 = wrapD(th - t1), c = mulP(u(a0 + t2), rho);
    return [{ k: 'polyline', pts: arcPts([0, 0], rho, a0, a0 + t2, 16), role: 'truth', width: 4 }, { k: 'polyline', pts: arcPts([0, 0], rho * 0.8, a0 + t2, a0 + t2 + t1, 16), role: 'truth', width: 2 },
      truthPoint(c, 'c'), truthText([0, 0.6], `θ₂ = ${dg(t2)}`, 16), truthText([0, -0.6], 'θ₁ + θ₂ = θ', 16)];
  },
  hints: ({ a0, th, rho }) => [
    [ring(mulP(u(a0), rho), 0.35), ring(mulP(u(a0 + th), rho), 0.35)],
    [...curl([0, 0], 0.8, 20, 140, 'hint', '+ turn')],
    [{ k: 'polyline', pts: arcPts([0, 0], rho, a0, a0 + th, 16), role: 'hint', width: 3 }, note(mulP(u(a0 + th / 2), rho + 0.45), `θ = ${dg(th)}`, 14)],
    [note([0, 0.7], 'θ₁ + θ₂ = θ')],
  ],
  misconceptions: [
    { test: (x, { th }) => adiff(x, th) < 7.6, hint: () => [note([0, -2.6], 'θ₁ already does part')] },
    { test: (x, { th, t1 }) => adiff(x, th + t1) < 7.6, hint: () => [note([0, -2.6], 'subtract θ₁, not add')] },
    { test: (x, { th, t1 }) => adiff(x, t1 - th) < 7.6, hint: () => [note([0, -2.6], 'mind the sign')] },
  ],
});
P.push(sp2Place, sp2Count, sp2Turn, sp2Foot, sp2Lift, sp2Which, sp2Same);
