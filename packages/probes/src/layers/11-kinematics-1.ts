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
function rodrigues(w: readonly number[], a: number): number[][] {
  const [x, y, z] = [w[0]!, w[1]!, w[2]!], c = Math.cos(a), s = Math.sin(a), C = 1 - c;
  return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s], [y * x * C + z * s, c + y * y * C, y * z * C - x * s], [z * x * C - y * s, z * y * C + x * s, c + z * z * C]];
}

/** The 3D elbow arm used across the chapter: base yaw about z, shoulder and elbow about x, home stretched along +y. */
function elbow3(l0: number, l1: number, l2: number, q: readonly number[]) {
  const tw: Twist[] = [revoluteTwist([0, 0, 1], [0, 0, 0]), revoluteTwist([1, 0, 0], [0, 0, l0]), revoluteTwist([1, 0, 0], [0, l1, l0])];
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
function jointMoves(kind: number, role: Role): El2[] {
  switch (kind) {
    case 0: return [...curl([0, 0], 0.75, 30, 150, role, 'turn')];
    case 1: return [arr([0.4, 0.95], [1.9, 0.95], role, 'slide')];
    case 2: return [...curl([0, 0], 1.0, 30, 150, role), arr([0.6, -1.05], [1.6, -1.05], role, 'linked')];
    case 3: return [...curl([2.4, 0], 0.65, -60, 70, role, 'turn'), arr([0.9, 0.95], [1.9, 0.95], role, 'slide')];
    case 4: return [...curl([0, 0], 0.95, 100, 200, role), arr([0.35, 1.5], [1.2, 1.5], role), arr([0.3, 1.75], [0.85, 2.05], role, 'any way')];
    default: return [arr([0.9, 0], [2.0, 0], role), arr([0, 0.55], [0, 1.6], role), ...curl([0, 0], 1.15, 100, 170, role, 'spin')];
  }
}
const lpDof = defineProbe<{ kind: number }, number>({
  id: 'kinematics.lower-pairs/count-freedoms', concept: 'kinematics.lower-pairs', pattern: 'count', prompt: 'How many freedoms does this joint allow?', difficulty: 2,
  generate: (r) => ({ kind: r.int(0, 5) }),
  scene: ({ kind }) => scene2([-3, -2.3, 3, 2.6], ...jointPic(kind), txt([0, 2.25], KINDS[kind]!, 'accent', 22)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ kind }) => KDOF[kind]!,
  reveal: ({ kind }) => [...jointMoves(kind, 'truth'), truthText([-1.8, 1.6], `${KDOF[kind]} free`, 18)],
  hints: ({ kind }) => [
    [ring(kind === 4 ? [0, 0] : kind === 5 ? [0, -0.5] : [0, 0], 0.9)],
    [note([-1.8, 1.6], 'turns? slides?')],
    [note([-1.8, -1.7], '1, 2 or 3')],
    [...jointMoves(kind, 'hint').slice(0, kind === 2 || kind === 0 || kind === 1 ? 1 : 2)],
  ],
  misconceptions: [
    { test: (v, { kind }) => kind === 2 && v === 2, hint: () => [note([1.8, -1.7], 'turn drives slide')] },
    { test: (v, { kind }) => kind === 3 && v === 1, hint: () => [note([1.8, -1.7], 'turns and slides')] },
    { test: (v, { kind }) => kind === 5 && v === 2, hint: () => [note([1.8, -1.7], 'it can spin too')] },
    { test: (v, { kind }) => kind === 4 && v === 1, hint: () => [note([1.8, -1.7], 'turns every way')] },
  ],
});

const REV_LINK: V2[] = [[-0.3, -0.25], [2.2, -0.25], [2.2, 0.25], [-0.3, 0.25]];
const PRI_BLOCK: V2[] = [[-0.5, -0.3], [0.5, -0.3], [0.5, 0.3], [0.12, 0.3], [0.12, 1.2], [-0.12, 1.2], [-0.12, 0.3], [-0.5, 0.3]];
const lpPoses = defineProbe<{ rev: boolean; t0: number; c: { t: number; x: number; y: number; ok: boolean }[] }, number[]>({
  id: 'kinematics.lower-pairs/allowed-poses', concept: 'kinematics.lower-pairs', pattern: 'pick-picture', prompt: 'Pick every pose this joint allows.', difficulty: 2,
  generate: (r) => {
    const rev = r() < 0.5, t0 = rev ? r.pick([0, 30]) : 0;
    const nOk = r.int(1, 3);
    const c: { t: number; x: number; y: number; ok: boolean }[] = [];
    if (rev) {
      const oks = r.shuffle([45, -45, 90, 135, -90, 180]).slice(0, nOk);
      oks.forEach((d) => c.push({ t: t0 + d, x: 0, y: 0, ok: true }));
      const bads = r.shuffle([{ t: t0, x: 0.9, y: 0 }, { t: t0, x: 0, y: 0.9 }, { t: t0 + 60, x: 0.7, y: -0.6 }, { t: t0 - 90, x: -0.8, y: 0.5 }, { t: t0 + 120, x: 0.6, y: 0.7 }]);
      bads.slice(0, 4 - nOk).forEach((b) => c.push({ ...b, ok: false }));
    } else {
      const oks = r.shuffle([0.3, 1.6, 2.4, 2.9]).slice(0, nOk);
      oks.forEach((x) => c.push({ t: 0, x, y: 0, ok: true }));
      const bads = r.shuffle([{ t: 30, x: 1.4, y: 0 }, { t: -30, x: 2.2, y: 0 }, { t: 0, x: 1.5, y: 0.7 }, { t: 0, x: 2.4, y: -0.6 }, { t: 90, x: 1.0, y: 0 }]);
      bads.slice(0, 4 - nOk).forEach((b) => c.push({ ...b, ok: false }));
    }
    return { rev, t0, c: r.shuffle(c) };
  },
  scene: ({ rev, t0 }) => rev
    ? scene2([-3.2, -2.8, 3.2, 3.0], rect(-2.6, -0.5, 0.15, 0.5, 'fixed'), circ([0, 0], 0.22, 'fixed'), body(pose([0, 0], t0), REV_LINK, 'given'), pt([0, 0], 'given', undefined, 5), txt([0, 2.5], 'revolute', 'accent', 22))
    : scene2([-1.2, -2.0, 3.8, 2.6], rect(-0.7, -0.35, 3.5, 0.35, 'fixed', false), body(pose([0.8, 0], 0), PRI_BLOCK, 'given'), txt([1.4, 2.2], 'prismatic', 'accent', 22)),
  widget: ({ rev, t0, c }) => ({
    k: 'pick', options: c.map((q) => rev
      ? card([-2.8, -2.8, 2.8, 2.8], rect(-2.6, -0.5, 0.15, 0.5, 'fixed'), circ([0, 0], 0.22, 'fixed'), body(pose([0, 0], t0), REV_LINK, 'fixed', 0.3), body(pose([q.x, q.y], q.t), REV_LINK, 'accent'), pt([q.x, q.y], 'accent', undefined, 5))
      : card([-1, -1.7, 3.8, 1.9], rect(-0.7, -0.35, 3.5, 0.35, 'fixed', false), body(pose([0.8, 0], 0), PRI_BLOCK, 'fixed', 0.3), body(pose([q.x, q.y], q.t), PRI_BLOCK, 'accent'))),
  }),
  truth: ({ c }) => c.map((q, i) => (q.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ rev, c }) => rev
    ? [...c.filter((q) => q.ok).map((q) => body(pose([0, 0], q.t), REV_LINK, 'truth', 0.5)), truthText([-1.6, -1.8], 'pin stays put', 16), circ([0, 0], 2.2, 'truth', true)]
    : [...c.filter((q) => q.ok).map((q) => body(pose([q.x, 0], 0), PRI_BLOCK, 'truth', 0.5)), truthText([1.4, -1.4], 'slide only', 16)],
  hints: ({ rev }) => rev
    ? [[ring([0, 0], 0.5)], [note([-1.5, 1.4], 'only turning')], [circ([0, 0], 2.2, 'hint', true)], [mark([0, 0], 'pin stays')]]
    : [[box([1.4, 0], 4.4, 0.9)], [note([1.4, 1.6], 'only sliding')], [seg([-0.7, 0], [3.5, 0], 'hint', 3, true)], [note([1.4, -1.0], 'never tilts')]],
  misconceptions: [
    { test: (p, { rev, c }) => rev && p.some((i) => !c[i]!.ok), hint: () => [note([1.5, -2.2], 'pin cannot move')] },
    { test: (p, { rev, c }) => !rev && p.some((i) => !c[i]!.ok && c[i]!.t !== 0), hint: () => [note([1.4, -1.6], 'no turning here')] },
  ],
});
P.push(lpHelical, lpDof, lpPoses);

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

const ocMoves = defineProbe<{ L: number[]; q: number[]; k: number }, number[]>({
  id: 'kinematics.open-chain/links-that-move', concept: 'kinematics.open-chain', pattern: 'pick-picture', prompt: 'Joint turns: pick every link that moves.', difficulty: 2,
  generate: (r) => { const n = r.int(3, 4), a = compactArm(r, n); return { ...a, k: r.int(1, n) }; },
  scene: ({ L, q, k }) => {
    const { pts } = chain(L, q), v = viewOf(pts, 1.3);
    return scene2(v, arm(pts), ...linkNums(pts), ...curl(pts[k - 1]!, 0.6, 20, 160, 'accent', `joint ${k}`));
  },
  widget: ({ L, q }) => {
    const { pts } = chain(L, q), v = viewOf(pts, 0.9);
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
      [note(addP(pts[0]!, [0.2, -1.0]), `past joint ${k}`)],
      [arm(chain(L, q.map((x, i) => (i === k - 1 ? x + 25 : x))).pts, 'hint', { opacity: 0.55 })],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p.some((i) => i < k), hint: ({ L, q }) => [note(addP(chain(L, q).pts[0]!, [0.2, -1.6]), 'inner links stay')] },
    { test: (p, { L, k }) => k < L.length && p.length === 1 && p[0] === k, hint: ({ L, q }) => [note(addP(chain(L, q).pts[0]!, [0.2, -1.6]), 'outer links ride')] },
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
const ocOpen = defineProbe<{ opts: Mech[]; j: number[]; answer: number }, number>({
  id: 'kinematics.open-chain/which-is-open', concept: 'kinematics.open-chain', pattern: 'pick-picture', prompt: 'Which mechanism is an open chain?', difficulty: 1,
  generate: (r) => { const s = shuffled<Mech>(r, 'open', ['fourbar', 'fivebar', 'loop']); return { opts: s.options, answer: s.answer, j: [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)] }; },
  scene: () => scene2([-3, -2, 3, 2], txt([0, 0.6], 'base → … → tool', 'given', 26), txt([0, -0.6], 'one path only?', 'fixed', 18)),
  widget: ({ opts, j }) => ({ k: 'choice', options: opts.map((m) => card([-2.6, -0.8, 2.6, 3.4], ...mechEls(m, j))) }),
  truth: ({ answer }) => answer,
  reveal: () => [truthText([0, -1.5], 'no closed loop', 20)],
  hints: () => [[box([0, 0.6], 5.4, 0.9)], [note([0, -1.3], 'trace from base')], [note([0, -1.7], 'a loop closes')], [note([0, 1.5], 'tool end free')]],
  misconceptions: [{ test: (p, { opts }) => opts[p] === 'fourbar' || opts[p] === 'fivebar', hint: () => [note([0, 1.5], 'two bases: loop')] }],
});
P.push(ocJoint, ocMoves, ocOpen);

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
  tolerance: 0.3,
  reveal: ({ t1, t2 }) => [truthPoint(sq360(t1, t2), `(${t1}°, ${t2}°)`)],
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
  scene: ({ types, dirs }) => {
    const L = types.map(() => 1.7), pts: V2[] = [[-2.6, -1.2]];
    dirs.forEach((d, i) => pts.push(addP(pts[i]!, mulP(u(d), L[i]!))));
    const els: El2[] = [ground(pts[0]!)];
    pts.slice(1).forEach((p, i) => els.push(seg(pts[i]!, p, 'given', 10)));
    types.forEach((t, i) => {
      const P0 = pts[i]!, lab = addP(P0, mulP(unitP(perpP(u(dirs[i]!))), -0.6));
      if (t === 'h') els.push(circ(P0, 0.2, 'given', false, true), txt(lab, 'hinge', 'accent', 13));
      else els.push(body(pose(P0, dirs[i]!), SLEEVE, 'fixed'), txt(lab, 'slide', 'accent', 13));
    });
    els.push(pt(pts[pts.length - 1]!, 'accent', undefined, 6));
    return scene2(viewOf(pts, 1.3, 7, 4.5), ...els);
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(([p, s]) => factorCard(p, s)) }),
  truth: ({ answer }) => answer,
  reveal: ({ types }) => { const p = types.filter((t) => t === 'h').length; return [truthText([0, 2.4], `Q = ${fmtQ(p, types.length - p)}`, 22)]; },
  hints: ({ types, dirs }) => {
    const pts: V2[] = [[-2.6, -1.2]]; dirs.forEach((d, i) => pts.push(addP(pts[i]!, mulP(u(d), 1.7))));
    const p = types.filter((t) => t === 'h').length;
    return [
      pts.slice(0, -1).map((q) => ring(q, 0.45)),
      [note([0, 2.6], 'hinge → circle')],
      [note([0, 2.2], 'slide → line')],
      [note([0, 1.8], `${p} hinge${p > 1 ? 's' : ''}`)],
    ];
  },
  misconceptions: [{ test: (c, { opts, types }) => { const p = types.filter((t) => t === 'h').length; return opts[c]![0] === types.length - p && opts[c]![1] === p; }, hint: () => [note([0, -2.6], 'hinges wrap around')] }],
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
  widget: ({ q }) => ({ k: 'point', start: sqL(q[0]!, q[1]!), snap: 0.1 }),
  truth: ({ lo, hi, q, j, dq }) => { const t = [...q]; t[j - 1] = Math.min(hi[j - 1]!, Math.max(lo[j - 1]!, q[j - 1]! + dq)); return sqL(t[0]!, t[1]!); },
  tolerance: 0.3,
  reveal: ({ lo, hi, q, j, dq }) => { const t = [...q]; t[j - 1] = Math.min(hi[j - 1]!, Math.max(lo[j - 1]!, q[j - 1]! + dq)); return [seg(sqL(q[0]!, q[1]!), sqL(t[0]!, t[1]!), 'truth', 3), truthPoint(sqL(t[0]!, t[1]!), `θ${j === 1 ? '₁' : '₂'} = ${t[j - 1]}°`)]; },
  hints: ({ lo, hi, q, j, dq }) => {
    const c = sqL(q[0]!, q[1]!), s = Math.sign(dq), dir: V2 = j === 1 ? [s, 0] : [0, s];
    const f = [...q]; f[j - 1] = q[j - 1]! + dq;
    const wall = j === 1
      ? seg(sqL(s > 0 ? hi[0]! : lo[0]!, lo[1]!), sqL(s > 0 ? hi[0]! : lo[0]!, hi[1]!), 'hint', 5)
      : seg(sqL(lo[0]!, s > 0 ? hi[1]! : lo[1]!), sqL(hi[0]!, s > 0 ? hi[1]! : lo[1]!), 'hint', 5);
    return [
      [ring(c, 0.4)],
      [nudge(addP(c, mulP(dir, 0.3)), addP(c, mulP(dir, 1.2)), `θ${j === 1 ? '₁' : '₂'} ${s > 0 ? 'grows' : 'shrinks'}`)],
      [wall],
      [mark(sqL(f[0]!, f[1]!), 'no stop')],
    ];
  },
  misconceptions: [{
    test: (p, { lo, hi, q, j, dq }) => { const f = q[j - 1]! + dq; if (f >= lo[j - 1]! && f <= hi[j - 1]!) return false; const t = [...q]; t[j - 1] = f; return dst(p, sqL(t[0]!, t[1]!)) < 0.3; },
    hint: () => [note([4, -3.6], 'the stop holds it')],
  }],
});

const JA_L = [2, 1.4];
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
    const v = viewOf(pts, 1.8, 7, 5.5);
    return scene2(v, seg(pts[0]!, addP(pts[0]!, [1.2, 0]), 'fixed', 1.5, true), arm(pts),
      pt(addP(e, mulP(u(t1 + hi + 20), 0.5)), 'accent', 'stop', 6),
      txt([v[0] + 1.6, v[3] - 0.5], `θ₂ = ${hi}° (max)`, 'accent', 18));
  },
  widget: ({ t1, hi, c }) => {
    const { pts, tip } = chain(JA_L, [t1, hi]), v = viewOf([...pts, ...c.map((q) => addP(tip, mulP(q.v, 1.3)))], 0.7, 5, 4);
    return { k: 'pick', options: c.map((q) => card(v, arm(pts, 'fixed', { opacity: 0.6 }), pt(addP(pts[1]!, mulP(u(t1 + hi + 20), 0.5)), 'accent', undefined, 5), arr(tip, addP(tip, mulP(q.v, 1.2)), 'accent', undefined, 3.5))) };
  },
  truth: ({ c }) => c.map((q, i) => (q.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ t1, hi, c }) => { const { tip } = chain(JA_L, [t1, hi]); return c.filter((q) => q.ok).map((q) => truthArrow(tip, addP(tip, mulP(q.v, 1.2)))); },
  hints: ({ t1, hi }) => {
    const { pts, tip } = chain(JA_L, [t1, hi]), e = pts[1]!, J1 = unitP(perpP(tip)), J2 = unitP(perpP(subP(tip, e))), sJ = Math.sign(cross2(J1, J2));
    const nA = mulP(perpP(J1), sJ > 0 ? -1 : 1);
    const a = addP(tip, mulP(J1, -2.4)), b = addP(tip, mulP(J1, 2.4));
    return [
      [ring(addP(e, mulP(u(t1 + hi + 20), 0.5)), 0.35)],
      [...curl(e, 0.7, t1 + hi, t1 + hi - 55, 'hint', 'only back')],
      [seg(a, b, 'hint', 2.5, true), note(addP(b, mulP(J1, 0.3)), 'joint 1 line', 14)],
      [poly([a, b, addP(b, mulP(nA, 1.6)), addP(a, mulP(nA, 1.6))], 'hint')],
    ];
  },
  misconceptions: [{ test: (p, { c }) => p.some((i) => c[i]!.tag === '+2'), hint: ({ t1, hi }) => { const v = viewOf(chain(JA_L, [t1, hi]).pts, 1.8, 7, 5.5); return [note([v[0] + 1.6, v[1] + 0.5], 'stop blocks this')]; } }],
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
P.push(jlClamp, jlArrows, jlPolar);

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
    { test: (p, { q }) => { const c = chain(FK_L, q); return Math.hypot(p.x - c.tip[0], p.y - c.tip[1]) < 0.3; }, hint: ({ q }) => [note(addP(chain(FK_L, q).tip, [0, -0.9]), 'the tip moves too')] },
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
      fr(poseAt(c), 'given', 'T', 0.7), txt(addP(c.pts[0]!, [1.2, -0.9]), 'g_st = ? · ? · ?', 'accent', 20));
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
const ltcFrames = defineProbe<{ q: number[]; k: number }, number[]>({
  id: 'kinematics.link-transform-chain/frames-that-change', concept: 'kinematics.link-transform-chain', pattern: 'pick-picture', prompt: 'One joint turns: pick every frame that moves.', difficulty: 2,
  generate: (r) => ({ q: [r.int(3, 6) * 10, -r.int(3, 6) * 10, r.int(2, 5) * 10], k: r.int(1, 3) }),
  scene: ({ q, k }) => {
    const c = chain(LF_L, q), hd = (i: number) => q.slice(0, i).reduce((s, x) => s + x, 0);
    return scene2(viewOf(c.pts, 1.4, 7, 5), arm(c.pts, 'given'), fr(pose(c.pts[0]!, 0), 'fixed', 'S', 0.6),
      ...[1, 2, 3].map((i) => fr(pose(c.pts[i - 1]!, hd(i)), 'fixed', i === 1 ? undefined : `L${SUBS[i - 1]}`, 0.45)), fr(poseAt(c), 'fixed', 'T', 0.6),
      ...curl(c.pts[k - 1]!, 0.7, hd(k) + 20, hd(k) + 150, 'accent', `joint ${k}`));
  },
  widget: ({ q }) => {
    const c = chain(LF_L, q), hd = (i: number) => q.slice(0, i).reduce((s, x) => s + x, 0), v = viewOf(c.pts, 1.0, 5, 4);
    const frs: [Pose2, string][] = [[pose(c.pts[0]!, 0), 'S'], ...[1, 2, 3].map((i): [Pose2, string] => [pose(c.pts[i - 1]!, hd(i)), `L${SUBS[i - 1]}`]), [poseAt(c), 'T']];
    return { k: 'pick', options: frs.map(([p, l]) => card(v, arm(c.pts, 'fixed', { opacity: 0.45 }), fr(p, 'accent', undefined, 0.8), txt([v[0] + 0.8, v[3] - 0.5], l, 'accent', 24))) };
  },
  truth: ({ k }) => Array.from({ length: 5 - k }, (_, j) => k + j),
  reveal: ({ q, k }) => { const q2 = q.map((x, i) => (i === k - 1 ? x + 25 : x)), c = chain(LF_L, q2), hd = (i: number) => q2.slice(0, i).reduce((s, x) => s + x, 0); return [arm(c.pts, 'truth', { opacity: 0.5 }), ...[1, 2, 3].filter((i) => i >= k).map((i) => fr(pose(c.pts[i - 1]!, hd(i)), 'truth', undefined, 0.45)), truthFrame(poseAt(c), 'T')]; },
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
    { test: (p) => p.includes(0), hint: ({ q }) => [note(addP(chain(LF_L, q).pts[0]!, [0, -0.9]), 'S is the ground')] },
    { test: (p) => !p.includes(4), hint: ({ q }) => [note(addP(chain(LF_L, q).tip, [0, -0.8]), 'T rides link 3')] },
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
  generate: (r) => ({ l: [r.pick([1, 1.5]), r.pick([1, 1.5]), r.pick([1, 1.5])], q: [r.pick([-90, -45, 45, 90]), r.pick([30, 45, 60]), r.pick([-90, -60, -30])] }),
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
    { test: (p, { phi }) => dst(p, mulP(u(phi), -1)) < 0.2, hint: () => [note([-2, -3.2], 'the way it slides')] },
  ],
});

type SameCase = 'same' | 'shift' | 'flip';
const SAME_TXT: Record<SameCase, string> = { same: 'same twist', shift: 'only v changes', flip: 'ω and v change' };
const jtSame = defineProbe<{ ax: number; q1: V3; s: number; kase: SameCase; opts: SameCase[]; answer: number }, number>({
  id: 'kinematics.joint-twists/other-axis-point', concept: 'kinematics.joint-twists', pattern: 'pick-picture', prompt: 'Using q₂ instead of q₁: the twist?', difficulty: 3,
  generate: (r) => {
    const kase = r.pick<SameCase>(['same', 'same', 'shift', 'flip']);
    const s = shuffled<SameCase>(r, kase, (['same', 'shift', 'flip'] as SameCase[]).filter((c) => c !== kase));
    return { ax: r.int(0, 2), q1: [r.pick([-1, 0, 1]), r.pick([-1, 0, 1]), r.pick([0.5, 1])], s: r.pick([1.2, -1.2]), kase, opts: s.options, answer: s.answer };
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
  misconceptions: [{ test: (p, { opts, kase }) => kase === 'same' && opts[p] === 'shift', hint: ({ q1 }) => [note3(ad3(q1, [0, 0, 1.0]), 'any axis point works')] }],
});
P.push(jtV, jtSlide, jtSame);
