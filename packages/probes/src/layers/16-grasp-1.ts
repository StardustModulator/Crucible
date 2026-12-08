// Chapter 5, part 1: multifingered hands and grasp statics. Contacts and their frames, wrench
// bases, friction cones, contact models, the grasp map G, force-closure, internal (squeeze)
// forces, the positive-span / convex-hull / one-sided-plane tests, faceted cones and grasp
// planning. Planar pictures: wrench = (f_x, f_y, τ), τ counter-clockwise positive, τ = p × f
// = p_x f_y − p_y f_x about the object frame O. Forces are violet (accent), cones silver.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, v3, DEG, PI,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Rng,
} from '../kit.ts';
import { homog, rotX, rotY, rotZ, mul, mulV, rank, angleDiff, type Mat } from '@crucible/math';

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
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const sgn = (x: number) => (x > 0 ? '+' : x < 0 ? '−' : '');
const dg = (d: number) => `${n(d)}°`;
const vt = (p: V2) => `(${n(p[0])}, ${n(p[1])})`;
const vt3 = (p: readonly number[]) => `(${n(p[0]!)}, ${n(p[1]!)}, ${n(p[2]!)})`;
const par = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
const sq = (x: number) => (x < 0 ? `(${n(x)})²` : `${n(x)}²`);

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
const textCard = (s: string, size = 26, role: Role = 'given'): Scene2 => card([-2, -1, 2, 1], txt([0, 0], s, role, size));
/** A curved arrow from angle a0 to a1 (degrees) on a circle about c (head at a1). */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(16, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role), { k: 'arrow', from: addP(c, mulP(u(back), r)), to: addP(c, mulP(u(a1), r)), role, width: 2.5, ...(label ? { label } : {}) }];
};
/** A moment about c: counter-clockwise curl for tau > 0, clockwise for tau < 0. */
const moment = (c: V2, tau: number, role: Role = 'accent', label?: string, r = 0.45): El2[] =>
  Math.abs(tau) < 1e-9 ? [] : tau > 0 ? curl(c, r, -60, 200, role, label) : curl(c, r, 240, -20, role, label);
/** Regular k-gon of circumradius r, first vertex at angle rot (degrees). */
const ngon = (k: number, rot: number, r = 1, c: V2 = [0, 0]) => Array.from({ length: k }, (_, i): V2 => addP(c, mulP(u(rot + (i * 360) / k), r)));
const rectPts = (w: number, h: number, c: V2 = [0, 0]): V2[] => [[c[0] - w / 2, c[1] - h / 2], [c[0] + w / 2, c[1] - h / 2], [c[0] + w / 2, c[1] + h / 2], [c[0] - w / 2, c[1] + h / 2]];
const oFrame = (at: V2 = [0, 0], label = 'O', len = 0.55, t = 0): El2 => ({ k: 'frame', pose: { t, x: at[0], y: at[1] }, len, role: 'given', label });
/** A fingertip touching `at`, pressing along the inward normal nIn (the finger sits outside). */
const finger = (at: V2, nIn: V2, role: Role = 'fixed', r = 0.17, len = 0.8): El2[] => {
  const c = subP(at, mulP(nIn, r));
  return [seg(c, subP(c, mulP(nIn, len)), role, 9), circ(c, r, role, true)];
};
/** A friction cone (filled wedge) at `at` around the inward normal, half-angle atan μ. */
const coneEl = (at: V2, nIn: V2, mu: number, L = 1.3, role: Role = 'fixed'): El2 => {
  const a = angOf(nIn), h = Math.atan(mu) / D;
  return poly([at, addP(at, mulP(u(a + h), L)), addP(at, mulP(u(a - h), L))], role, true, 1.5);
};
const coneEdges = (nIn: V2, mu: number): [V2, V2] => { const h = Math.atan(mu) / D; return [rotP(nIn, h), rotP(nIn, -h)]; };
/** Moment of force f at p about o (planar, counter-clockwise +). */
const tauOf = (p: V2, f: V2, o: V2 = [0, 0]) => cr2(subP(p, o), f);
const ccwPts = (ps: V2[]) => { let s = 0; ps.forEach((p, i) => { s += cr2(p, ps[(i + 1) % ps.length]!); }); return s > 0 ? ps : [...ps].reverse(); };
/** Inward unit normal of edge a→b of a counter-clockwise polygon. */
const inward = (a: V2, b: V2): V2 => perpP(unitP(subP(b, a)));
/** Sketch helpers. */
const samples = (f: (x: number) => number, a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => cl(f(a + ((b - a) * i) / (k - 1))));
const axes2 = (x0: number, x1: number, y0: number, y1: number, xl: string, yl: string): El2[] => [
  { k: 'arrow', from: [x0, 0], to: [x1, 0], role: 'fixed', width: 1.5 },
  { k: 'arrow', from: [0, y0], to: [0, y1], role: 'fixed', width: 1.5 },
  { k: 'text', at: [x1 - 0.05, -0.35], text: xl, size: 15, role: 'fixed' },
  { k: 'text', at: [-0.45, y1 - 0.05], text: yl, size: 15, role: 'fixed' },
];
const ticks = (xs: readonly [number, string][], y = 0): El2[] => xs.flatMap(([x, s]) => [
  { k: 'segment', a: [x, y - 0.06], b: [x, y + 0.06], role: 'fixed', width: 1.5 } as El2,
  { k: 'text', at: [x, y - 0.3], text: s, size: 13, role: 'fixed' } as El2]);
const yticks = (ys: readonly [number, string][], x = 0): El2[] => ys.flatMap(([y, s]) => [
  { k: 'segment', a: [x - 0.06, y], b: [x + 0.06, y], role: 'fixed', width: 1.5 } as El2,
  { k: 'text', at: [x - 0.35, y], text: s, size: 13, role: 'fixed' } as El2]);

// ── wrench-space tests ──
type W3 = [number, number, number];
const cross3 = (a: W3, b: W3): W3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot3 = (a: W3, b: W3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const nrm3 = (a: W3) => Math.hypot(a[0], a[1], a[2]);
/** Do these wrench columns positively span R³? (rank 3 and no plane with all on one side.) */
function posSpan3(cols: readonly W3[], eps = 1e-6): boolean {
  if (cols.length < 4 || rank(cols as unknown as Mat, 1e-7) < 3) return false;
  for (let i = 0; i < cols.length; i++) for (let j = i + 1; j < cols.length; j++) {
    const v = cross3(cols[i]!, cols[j]!), nv = nrm3(v);
    if (nv < eps) continue;
    let pos = false, neg = false;
    for (const c of cols) { const d = dot3(v, c) / nv / (nrm3(c) || 1); if (d > eps) pos = true; if (d < -eps) neg = true; }
    if (!pos || !neg) return false;
  }
  return true;
}
/** Do these planar vectors positively span R²? (every angular gap < 180°.) */
function posSpan2(vs: readonly V2[], marginDeg = 0.5): boolean {
  const a = vs.filter((v) => lenP(v) > 1e-9).map((v) => ((angOf(v) % 360) + 360) % 360).sort((x, y) => x - y);
  if (a.length < 3) return false;
  let gap = 360 - a[a.length - 1]! + a[0]!;
  for (let i = 1; i < a.length; i++) gap = Math.max(gap, a[i]! - a[i - 1]!);
  return gap < 180 - marginDeg;
}
/** Is w a nonnegative mix of these columns? (Carathéodory: some 1, 2 or 3 of them suffice.) */
function inCone3(w: W3, cols: readonly W3[], eps = 1e-7): boolean {
  if (nrm3(w) < eps) return true;
  const tol = 1e-6 * (1 + nrm3(w)), res = (x: W3) => nrm3(x) < tol;
  for (const c of cols) { const cc = dot3(c, c); if (cc < eps) continue; const t = dot3(w, c) / cc; if (t > -eps && res([w[0] - t * c[0], w[1] - t * c[1], w[2] - t * c[2]])) return true; }
  for (let i = 0; i < cols.length; i++) for (let j = i + 1; j < cols.length; j++) {
    const a = cols[i]!, b = cols[j]!, aa = dot3(a, a), bb = dot3(b, b), ab = dot3(a, b), det = aa * bb - ab * ab;
    if (det < eps) continue;
    const x = (dot3(w, a) * bb - dot3(w, b) * ab) / det, y = (dot3(w, b) * aa - dot3(w, a) * ab) / det;
    if (x > -eps && y > -eps && res([w[0] - x * a[0] - y * b[0], w[1] - x * a[1] - y * b[1], w[2] - x * a[2] - y * b[2]])) return true;
  }
  for (let i = 0; i < cols.length; i++) for (let j = i + 1; j < cols.length; j++) for (let k = j + 1; k < cols.length; k++) {
    const a = cols[i]!, b = cols[j]!, c = cols[k]!, det = dot3(a, cross3(b, c));
    if (Math.abs(det) < eps) continue;
    if (dot3(w, cross3(b, c)) / det > -eps && dot3(a, cross3(w, c)) / det > -eps && dot3(a, cross3(b, w)) / det > -eps) return true;
  }
  return false;
}
/** Planar wrench column of a push f at p about O. */
const col3 = (p: V2, f: V2): W3 => [f[0], f[1], tauOf(p, f)];
/** Edge wrenches of a planar friction contact. */
const edgeCols = (p: V2, nIn: V2, mu: number): W3[] => coneEdges(nIn, mu).map((e) => col3(p, e));

// ═════════════ 1. multifingered hand ═════════════
const VH: [number, number, number, number] = [-5.2, -2.6, 5.2, 3.0];
const tipErr = defineProbe<{ E: number; l: number }, number>({
  id: 'grasp.multifingered-hand/tip-error', concept: 'grasp.multifingered-hand', pattern: 'set-value', prompt: 'How big is the fingertip’s error?', difficulty: 2,
  generate: (r) => ({ E: r.pick([2, 3, 4]), l: r.pick([10, 20, 25, 50]) }),
  scene: ({ E, l }) => {
    const a0: V2 = [-4.8, -1.6], A = 5, ang = 18, tipA = addP(a0, mulP(u(ang), A)), tipA2 = addP(a0, mulP(u(ang + 6), A));
    const f0: V2 = [2.4, -1.6], Lf = (l / 100) * A, tipF = addP(f0, mulP(u(70), Lf)), tipF2 = addP(f0, mulP(u(76), Lf));
    return scene2(VH,
      seg(a0, tipA, 'given', 9), seg(a0, tipA2, 'fixed', 2, true), pt(a0, 'given', undefined, 7), circ(tipA, 0.55, 'accent'),
      txt([-2.4, -2.2], '1 m arm', 'given', 16), txt(addP(tipA, [0.2, 0.9]), `${E} mm`, 'accent', 18),
      seg(f0, tipF, 'given', 9), seg(f0, tipF2, 'fixed', 2, true), pt(f0, 'given', undefined, 7),
      txt([2.4, -2.2], `${l} cm finger`, 'given', 16), txt(addP(tipF, [0.9, 0.5]), '? mm', 'accent', 18),
      txt([0, 2.6], 'same joint error', 'given', 18));
  },
  widget: ({ E }) => ({ k: 'value', min: 0, max: E, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ E, l }) => cl((E * l) / 100),
  tolerance: 0.026,
  reveal: ({ E, l }) => {
    const f0: V2 = [2.4, -1.6], Lf = (l / 100) * 5, tipF = addP(f0, mulP(u(70), Lf)), tipF2 = addP(f0, mulP(u(76), Lf));
    return [circ(tipF, Math.max(0.08, 0.55 * l / 100), 'truth'), seg(tipF, tipF2, 'truth', 3), truthText(addP(tipF, [1.0, -0.2]), `${n((E * l) / 100)} mm`, 20)];
  },
  hints: ({ E, l }) => {
    const f0: V2 = [2.4, -1.6], tipF = addP(f0, mulP(u(70), (l / 100) * 5));
    return [
      [ring(tipF, 0.45)],
      [note([-3.0, 2.0], 'error ∝ length', 16)],
      [note([-3.0, 1.45], `${l} cm = ${n(l / 100)} m`, 16)],
      [note([-3.0, 0.9], `${n(E)} mm per m`, 16), box([-3.0, 0.9], 2.6, 0.5)],
    ];
  },
  misconceptions: [
    { test: (p, { E }) => Math.abs(p - E) < 0.03, hint: () => [note([-3.0, 0.35], 'shorter lever, smaller error', 15)] },
  ],
});

/** Tetrahedron side view with contacts. */
const TET: V2[] = [[-1.3, -0.9], [1.3, -0.9], [0.15, 1.3]];
const tetGrip = (kind: number, role: Role = 'given'): El2[] => {
  const tet: El2[] = [poly(TET, role, true, 2.5), seg([-1.3, -0.9], [0.5, -0.2], role, 1.5, true), seg([1.3, -0.9], [0.5, -0.2], role, 1.5, true), seg([0.15, 1.3], [0.5, -0.2], role, 1.5, true)];
  const onEdge = (a: V2, b: V2, t: number): [V2, V2] => { const p = lerpP(a, b, t); return [p, inward(a, b)]; };
  const cs: [V2, V2][] = kind < 0 ? [] : kind === 0 ? [onEdge(TET[2]!, TET[0]!, 0.5), onEdge(TET[1]!, TET[2]!, 0.5)]
    : kind === 1 ? [onEdge(TET[2]!, TET[0]!, 0.45), onEdge(TET[1]!, TET[2]!, 0.55), onEdge(TET[0]!, TET[1]!, 0.5)]
      : [onEdge(TET[1]!, TET[2]!, 0.5)];
  return [...tet, ...cs.flatMap(([p, nn]) => [...finger(p, nn, 'fixed', 0.15, 0.7), pt(p, 'accent', undefined, 5)])];
};
const GRIP_NAMES = ['two fingertips', 'three fingertips', 'one fingertip'];
const TS_C: V2 = [0.075, 0.2], TS_SPIN: V2 = [TS_C[0] + 1.5, TS_C[1]];
const tetChoice = defineProbe<{ order: number[] }, number>({
  id: 'grasp.multifingered-hand/stop-twist', concept: 'grasp.multifingered-hand', pattern: 'pick-picture', prompt: 'Which grip stops the part twisting?', difficulty: 2,
  generate: (r) => ({ order: r.shuffle([0, 1, 2]) }),
  // the twist shown is the one two contacts cannot stop: a spin about the line through them (y = 0.2)
  scene: () => scene2([-4, -2, 4, 2.4], ...tetGrip(-1), ...axisSpin(true, TS_C, 2.0), txt([-2.9, 1.8], 'hard fingertips', 'given', 16), txt([2.8, 1.8], 'no twisting', 'accent', 16)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => card([-2.2, -2.4, 2.2, 2.0], ...tetGrip(k), txt([0, -2.12], GRIP_NAMES[k]!, 'given', 15))) }),
  truth: ({ order }) => order.indexOf(1),
  reveal: () => [truthPoint(lerpP(TET[2]!, TET[0]!, 0.45)), truthPoint(lerpP(TET[1]!, TET[2]!, 0.55)), truthPoint(lerpP(TET[0]!, TET[1]!, 0.5)), truthText([0, -1.6], 'three points', 18),
    seg(addP(TS_SPIN, [-0.45, -0.45]), addP(TS_SPIN, [0.45, 0.45]), 'truth', 3), seg(addP(TS_SPIN, [-0.45, 0.45]), addP(TS_SPIN, [0.45, -0.45]), 'truth', 3)],
  hints: () => {
    const a = lerpP(TET[2]!, TET[0]!, 0.5), b = lerpP(TET[1]!, TET[2]!, 0.5);
    return [
      [ring(TS_SPIN, 0.6)],
      [note([-2.9, 0.9], 'a spin axis?', 16)],
      [seg(subP(a, mulP(unitP(subP(b, a)), 1)), addP(b, mulP(unitP(subP(b, a)), 1)), 'hint', 2, true), mark(a), mark(b)],
      [note([2.9, 0.3], 'turns about line', 15), note([2.9, -0.2], 'through two points', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 0, hint: () => [note([-2.8, -1.5], 'two points leave an axis', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([-2.8, -1.5], 'one point: it spins', 15)] },
  ],
});

const jointCount = defineProbe<{ nArm: number; f: number; j: number }, number>({
  id: 'grasp.multifingered-hand/count-joints', concept: 'grasp.multifingered-hand', pattern: 'count', prompt: 'How many joints in total?', difficulty: 1,
  generate: (r) => { const f = r.int(2, 4); return { nArm: r.pick([5, 6, 7]), f, j: r.int(2, f === 4 ? 3 : 4) }; },
  scene: ({ nArm, f, j }) => {
    const base: V2 = [-4.6, -2.2], palm: V2 = [0.6, 0.6];
    const armPts: V2[] = Array.from({ length: nArm }, (_, k) => { const t = k / (nArm - 0.5); return [base[0] + (palm[0] - base[0]) * t + Math.sin(t * PI) * -0.6, base[1] + (palm[1] - base[1]) * t + Math.sin(t * PI) * 0.9]; });
    const fingers: El2[] = Array.from({ length: f }, (_, i) => {
      const a = f === 1 ? 20 : -35 + (i * 90) / (f - 1);
      const pts: V2[] = [addP(palm, mulP(u(a), 0.5))];
      for (let k = 0; k < j; k++) pts.push(addP(pts[pts.length - 1]!, mulP(u(a + k * 12), 0.75)));
      // only the first finger shows its joints: the others are alike, so the learner has to multiply
      return [{ k: 'polyline', pts, role: 'given', width: 5 } as El2, ...(i === 0 ? [{ k: 'dots', pts: pts.slice(0, j), role: 'accent', size: 6 } as El2] : [])];
    }).flat();
    return scene2([-5.2, -2.8, 5.2, 3.2],
      { k: 'polyline', pts: [...armPts, palm], role: 'given', width: 8 }, { k: 'dots', pts: armPts, role: 'accent', size: 7 },
      poly([[-5, -2.6], [-4.2, -2.6], [-4.6, -2.2]], 'fixed', true, 1.5),
      circ(palm, 0.5, 'given', true), ...fingers, txt([-3.2, 2.5], 'dot = joint', 'accent', 16), txt([-3.2, 1.95], 'fingers alike', 'given', 16));
  },
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ nArm, f, j }) => nArm + f * j,
  reveal: ({ nArm, f, j }) => [truthText([3, -1.8], `${nArm} + ${f}×${j} = ${nArm + f * j}`, 22)],
  hints: ({ nArm, f, j }) => [
    [ring([0.6, 0.6], 0.8)],
    [note([3, -0.6], 'arm + fingers', 16)],
    [note([-2.4, -2.3], `arm: ${nArm}`, 16)],
    [note([3, -1.2], `each finger: ${j}`, 16)],
  ],
  misconceptions: [
    { test: (p, { f, j }) => p === f * j, hint: () => [note([3, -2.4], 'count the arm too', 15)] },
    { test: (p, { nArm, j }) => p === nArm + j, hint: () => [note([3, -2.4], 'every finger has joints', 15)] },
    { test: (p, { nArm }) => p === nArm, hint: () => [note([3, -2.4], 'fingers have joints too', 15)] },
  ],
});
// one motor, two spring-linked fingers: each finger keeps closing until its own links touch the blob
const OM_B: V2[] = [[-1.9, -1.5], [1.9, -1.5]], OM_L1 = 1.4, OM_L2 = 1.2;
const segHit = (a: V2, b: V2, c: V2, d: V2) => { const o = (p: V2, q: V2, r: V2) => cr2(subP(q, p), subP(r, p)); return o(a, b, c) * o(a, b, d) < 0 && o(c, d, a) * o(c, d, b) < 0; };
const inPoly = (p: V2, P: readonly V2[]) => { let c = false; for (let i = 0, j = P.length - 1; i < P.length; j = i++) { const a = P[i]!, b = P[j]!; if ((a[1] > p[1]) !== (b[1] > p[1]) && p[0] < ((b[0] - a[0]) * (p[1] - a[1])) / (b[1] - a[1]) + a[0]) c = !c; } return c; };
const segMeets = (a: V2, b: V2, P: readonly V2[]) => inPoly(a, P) || inPoly(b, P) || P.some((q, i) => segHit(a, b, q, P[(i + 1) % P.length]!));
/** Finger i's joints for closing angle th and curl q (degrees): base, knuckle, tip. */
const omPose = (i: number, th: number, q: number): [V2, V2, V2] => {
  const sg = i === 0 ? -1 : 1, b = OM_B[i]!, k = addP(b, mulP(u(90 + sg * th), OM_L1));
  return [b, k, addP(k, mulP(u(90 + sg * (th + q)), OM_L2))];
};
/** Close until a link touches; if the first link touched, curl the second until it touches too. */
const omWrap = (i: number, P: readonly V2[]): { th: number; q: number } | null => {
  for (let th = 0; th <= 85; th += 0.5) {
    const [b, k, t] = omPose(i, th, 0), h1 = segMeets(b, k, P), h2 = segMeets(k, t, P);
    if (!h1 && !h2) continue;
    if (h2 && !h1) return { th: th - 0.5, q: 0 };
    for (let q = 0; q <= 120; q += 0.5) { const [, k2, t2] = omPose(i, th - 0.5, q); if (segMeets(k2, t2, P)) return { th: th - 0.5, q: q - 0.5 }; }
    return null;
  }
  return null;
};
const omBlob = (cx: number, cy: number, rs: readonly number[], rot: number): V2[] => rs.map((r, j) => addP([cx, cy], mulP(u(rot + (j * 360) / rs.length), r)));
/** Card 2's common closing angle: a little past the later contact, so both straight fingers cut into the blob. */
const omThru = (w: { th: number }[]) => Math.max(w[0]!.th, w[1]!.th) + 8;
type OMI = { cx: number; cy: number; rs: number[]; rot: number; order: number[] };
const omPoses = (I: OMI): [number, number][][] => {
  const P = omBlob(I.cx, I.cy, I.rs, I.rot), w = [0, 1].map((i) => omWrap(i, P)!), first = w[0]!.th <= w[1]!.th ? 0 : 1, th0 = w[first]!.th;
  return [
    w.map((x) => [x.th, x.q]),                                  // 0 wrapped: each stops on its own
    w.map((x, i) => (i === first ? [x.th, x.q] : [th0, 0])),    // 1 all stop when the first touches
    [0, 1].map(() => [omThru(w), 0]),                          // 2 close on as if the blob were not there
  ];
};
const omDraw = (I: OMI, pose: [number, number][] | null, role: Role, palm = true): El2[] => {
  const P = omBlob(I.cx, I.cy, I.rs, I.rot), els: El2[] = [poly(P, 'given', true, 2)];
  if (palm) els.push(poly(rectPts(5, 0.7, [0, -1.85]), 'fixed', true, 2), poly(rectPts(1.0, 0.45, [0, -1.85]), 'accent', true, 2),
    ...OM_B.map((b): El2 => ({ k: 'polyline', pts: Array.from({ length: 9 }, (_, j): V2 => [lerpP([0, -1.85], b, j / 8)[0], -1.85 + (j % 2 ? 0.12 : -0.12) * (j > 0 && j < 8 ? 1 : 0)]), closed: false, fill: false, role: 'fixed', width: 1.5 })));
  if (pose) pose.forEach(([th, q], i) => { const [b, k, t] = omPose(i, th, q); els.push({ k: 'polyline', pts: [b, k, t], closed: false, fill: false, role, width: 7 }, { k: 'dots', pts: [b, k], role: 'fixed', size: 4 } as El2); });
  return els;
};
const oneMotor = defineProbe<OMI, number>({
  id: 'grasp.multifingered-hand/one-motor-wrap', concept: 'grasp.multifingered-hand', pattern: 'pick-picture', prompt: 'One motor pulls. Where do the fingers stop?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const I: OMI = { cx: r.pick([-0.45, -0.25, 0.25, 0.45]), cy: r.pick([-0.1, 0.1]), rs: Array.from({ length: 7 }, () => r.pick([0.75, 0.9, 1.05, 1.2])), rot: r.int(0, 50), order: r.shuffle([0, 1, 2]) };
      const P = omBlob(I.cx, I.cy, I.rs, I.rot);
      if (inPoly(OM_B[0]!, P) || inPoly(OM_B[1]!, P) || P.some((p) => p[1] < -1.2)) continue;
      const w = [0, 1].map((i) => omWrap(i, P));
      if (!w[0] || !w[1] || Math.abs(w[0].th - w[1].th) < 12 || w.some((x) => x!.th < 8)) continue;
      const th2 = omThru(w as { th: number }[]);
      if (![0, 1].every((i) => { const [b, k, t] = omPose(i, th2, 0); return segMeets(b, k, P) || segMeets(k, t, P); })) continue;
      return I;
    }
  },
  scene: (I) => scene2([-5, -2.5, 5, 2.6], ...omDraw(I, [[0, 0], [0, 0]], 'given'), txt([0, -2.4], 'one motor', 'accent', 14), txt([-3.9, 2.2], 'springs, no locks', 'given', 15)),
  widget: (I) => ({ k: 'choice', options: I.order.map((k) => card([-2.7, -2.3, 2.7, 1.8], ...omDraw(I, omPoses(I)[k]!, 'accent'))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: (I) => [...omPoses(I)[0]!.flatMap(([th, q], i) => { const [b, k, t] = omPose(i, th, q); return [{ k: 'polyline', pts: [b, k, t], closed: false, fill: false, role: 'truth', width: 5 } as El2]; }), truthText([3.9, 2.2], 'each wraps', 18)],
  hints: (I) => {
    const P = omBlob(I.cx, I.cy, I.rs, I.rot), w = [0, 1].map((i) => omWrap(i, P)!), first = w[0]!.th <= w[1]!.th ? 0 : 1, other = 1 - first;
    const ghost = (i: number, th: number, q: number): El2 => ({ k: 'polyline', pts: omPose(i, th, q), closed: false, fill: false, role: 'hint', width: 3, dash: true } as El2);
    return [
      [ring([0, -1.85], 0.7)],
      [note([3.9, 2.2], 'each stops alone', 15)],
      [ghost(first, w[first]!.th, 0), note([3.9, 1.65], 'first one touches', 15)],
      [ghost(other, w[first]!.th, 0), note([3.9, 1.1], 'others keep closing', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([-3.9, 1.6], 'springs let others go on', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([-3.9, 1.6], 'fingers cannot pass solids', 15)] },
  ],
});
// a rigid jaw gripper holding a bar: turning the bar about its centre c swings the whole wrist about c
type THP = { gA: number; phi: number };
const TH_C: V2 = [1.0, 0.1], TH_R = 1.7;
/** Gripper and bar for a wrist at w with the bar pointing along g (unit): palm, two jaws, then the bar centred at w + 1.7 g. */
const gripperEls = (w: V2, g: V2, role: Role, bar = true, fill = true): El2[] => {
  const q = perpP(g), jaw = (s: number): El2 => seg(addP(w, mulP(q, s * 0.3)), addP(addP(w, mulP(q, s * 0.3)), mulP(g, 0.75)), role, 5);
  const barPts: V2[] = [addP(addP(w, mulP(g, 0.45)), mulP(q, -0.17)), addP(addP(w, mulP(g, 2.95)), mulP(q, -0.17)), addP(addP(w, mulP(g, 2.95)), mulP(q, 0.17)), addP(addP(w, mulP(g, 0.45)), mulP(q, 0.17))];
  return [...(bar ? [poly(barPts, role, fill, 2)] : []), seg(addP(w, mulP(q, -0.34)), addP(w, mulP(q, 0.34)), role, 6), jaw(-1), jaw(1)];
};
const thW = (i: THP): V2 => subP(TH_C, mulP(u(i.gA), TH_R));
const thTruth = (i: THP): V2 => addP(TH_C, rotP(subP(thW(i), TH_C), i.phi));
const TH_START: V2 = [-3.6, 1.6];
const turnHeld = defineProbe<THP, V2>({
  id: 'grasp.multifingered-hand/turn-held-part', concept: 'grasp.multifingered-hand', pattern: 'place-point', prompt: 'The bar turns. Where must the wrist go?', difficulty: 2,
  generate: (r) => { for (;;) { const i: THP = { gA: r.pick([-30, -15, 0, 15, 30]), phi: r.sign() * r.pick([30, 45, 60]) }; const t = thTruth(i); if (dst(t, TH_START) > 1 && t[1] < 2.2 && t[1] > -2.3) return i; } },
  scene: (i) => {
    const w = thW(i), g = u(i.gA), base: V2 = [-4.6, -2.2], el = addP(lerpP(base, w, 0.5), mulP(perpP(unitP(subP(w, base))), 0.9));
    return scene2([-5.4, -2.6, 5.4, 2.6],
      { k: 'arm', pts: [base, el, w], role: 'given', width: 7 } as El2,
      ...gripperEls(addP(TH_C, rotP(subP(w, TH_C), i.phi)), rotP(g, i.phi), 'accent', true, false).slice(0, 1).map((e) => ({ ...e, dash: true } as El2)),
      ...gripperEls(w, g, 'given'), pt(TH_C, 'given', 'c', 5), pt(w, 'given', 'wrist', 6),
      txt([3.9, 2.2], `turn ${Math.abs(i.phi)}° ${i.phi > 0 ? 'CCW' : 'CW'}`, 'accent', 16), txt([3.9, 1.7], 'dashed: goal', 'accent', 14), txt([-3.6, 2.2], 'rigid jaws', 'given', 15));
  },
  widget: () => ({ k: 'point', start: TH_START, snap: 0.05 }),
  truth: (i) => clP(thTruth(i)),
  tolerance: 0.3,
  reveal: (i) => {
    const w = thW(i), a0 = angOf(subP(w, TH_C)), t = thTruth(i);
    return [arcE(TH_C, TH_R, Math.min(a0, a0 + i.phi), Math.max(a0, a0 + i.phi), 'truth'), ...gripperEls(t, rotP(u(i.gA), i.phi), 'truth', false), truthPoint(t, 'new wrist')];
  },
  hints: (i) => {
    const w = thW(i);
    return [
      [ring(TH_C, 0.35)],
      [seg(TH_C, w, 'hint', 3), note(addP(lerpP(TH_C, w, 0.5), mulP(perpP(u(i.gA)), 0.4)), 'rigid', 14)],
      [{ k: 'circle', c: TH_C, r: TH_R, role: 'hint', dash: true } as El2, note([3.9, 1.1], 'wrist circles c', 14)],
      [...gripperEls(thTruth(i), rotP(u(i.gA), i.phi), 'hint', false, false)],
    ];
  },
  misconceptions: [
    { test: (q, i) => dst(q, thW(i)) < 0.3, hint: () => [note([3.9, -2.2], 'gripper turns with part', 15)] },
    { test: (q, i) => dst(q, addP(TH_C, rotP(subP(thW(i), TH_C), -i.phi))) < 0.3, hint: () => [note([3.9, -2.2], 'turn the same way', 15)] },
  ],
});

// which parts can a two-jaw gripper hold stably? Only those with a pair of parallel faces against the jaws.
const JAW_PARTS: V2[][] = [
  rectPts(1.6, 1.6), rectPts(1.2, 2.0), ngon(6, 90, 1.0), ngon(8, 22.5, 1.0),         // flats against both jaws
  ngon(6, 0, 1.0), ngon(3, 90, 1.1), ngon(4, 0, 1.05), ngon(5, 90, 1.0),            // a vertex touches a jaw
];
/** Stable when the leftmost and the rightmost extents are both faces (two vertices each), i.e. flat against both jaws. */
const jawStable = (P: readonly V2[]) => { const xs = P.map((p) => p[0]), lo = Math.min(...xs), hi = Math.max(...xs); return xs.filter((x) => x < lo + 1e-6).length >= 2 && xs.filter((x) => x > hi - 1e-6).length >= 2; };
const jawPic = (P: readonly V2[], role: Role = 'given'): El2[] => {
  const xs = P.map((p) => p[0]), lo = Math.min(...xs), hi = Math.max(...xs);
  return [poly(P, role, true, 2), poly(rectPts(0.3, 2.2, [lo - 0.15, 0]), 'fixed', true, 1.5), poly(rectPts(0.3, 2.2, [hi + 0.15, 0]), 'fixed', true, 1.5),
    arr([lo - 0.95, 0], [lo - 0.35, 0], 'accent', undefined, 2.5), arr([hi + 0.95, 0], [hi + 0.35, 0], 'accent', undefined, 2.5)];
};
const jawOrHand = defineProbe<{ parts: number[] }, number[]>({
  id: 'grasp.multifingered-hand/jaw-or-hand', concept: 'grasp.multifingered-hand', pattern: 'pick-picture', prompt: 'Pick every part a jaw grips stably.', difficulty: 1,
  generate: (r) => { for (;;) { const parts = r.shuffle(JAW_PARTS.map((_, i) => i)).slice(0, 4), k = parts.filter((i) => jawStable(JAW_PARTS[i]!)).length; if (k >= 1 && k <= 3) return { parts }; } },
  scene: () => scene2([-5, -1.9, 5, 1.9], ...jawPic(ngon(3, 90, 1.1), 'fixed').slice(1), txt([-3.7, 1.5], 'two flat jaws', 'given', 16), txt([-3.7, 1.0], 'top view', 'given', 14), txt([3.7, 1.5], 'part held still?', 'given', 15)),
  widget: ({ parts }) => ({ k: 'pick', options: parts.map((i) => card([-2.2, -1.4, 2.2, 1.4], ...jawPic(JAW_PARTS[i]!))) }),
  truth: ({ parts }) => parts.map((i, k) => (jawStable(JAW_PARTS[i]!) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [...jawPic(rectPts(1.6, 1.6), 'truth').slice(0, 1), truthText([3.7, -1.5], 'parallel faces grip', 15)],
  hints: () => {
    // the triangle touches each jaw at one corner: it can spin about the line through those two corners
    const T = ngon(3, 90, 1.1), lo = Math.min(...T.map((p) => p[0])), v = T.find((p) => p[0] < lo + 1e-6)!, w = T.find((p) => p[0] > -lo - 1e-6)!;
    return [
      [ring([lo - 0.15, 0], 0.5), ring([-lo + 0.15, 0], 0.5)],
      [seg([lo, -1.6], [lo, 1.6], 'hint', 1.5, true), seg([-lo, -1.6], [-lo, 1.6], 'hint', 1.5, true), note([3.7, 1.0], 'jaw faces parallel', 14)],
      [poly(T, 'hint', false, 2), mark(v), mark(w), ...axisSpin(true, [0, v[1]], 2.3, 'hint')],
      [note([3.7, 0.4], 'needs parallel faces', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { parts }) => (p as number[]).some((k) => !jawStable(JAW_PARTS[parts[k]!]!)), hint: () => [note([3.7, -0.6], 'it spins about two corners', 15)] },
    { test: (p, { parts }) => parts.some((i, k) => jawStable(JAW_PARTS[i]!) && !(p as number[]).includes(k)), hint: () => [note([3.7, -0.6], 'flat against both jaws', 15)] },
  ],
});
P.push(tipErr, tetChoice, jointCount, oneMotor, turnHeld, jawOrHand);

// ═════════════ 2. contact frames ═════════════
const SHAPES: V2[][] = [
  [[-2, -1.2], [1.8, -1.4], [2.4, 0.6], [0.2, 1.6], [-1.9, 0.9]],
  [[-2.3, -1.1], [2.2, -1.4], [0.5, 1.7]],
  [[-2, -1.3], [2.1, -0.8], [1.4, 1.5], [-1.6, 1.1]],
  [[-1.6, -1.5], [1.6, -1.2], [2.2, 0.9], [-0.4, 1.6], [-2.2, 0.2]],
];
const VCF: [number, number, number, number] = [-5.4, -2.6, 5.4, 2.6];
const contactZ = defineProbe<{ s: number; e: number; t: number }, V2>({
  id: 'grasp.contact-frame/z-inward', concept: 'grasp.contact-frame', pattern: 'place-vector', prompt: 'Draw the contact frame’s z-axis.', difficulty: 1,
  generate: (r) => { const s = r.int(0, SHAPES.length - 1); return { s, e: r.int(0, SHAPES[s]!.length - 1), t: r.pick([0.35, 0.5, 0.65]) }; },
  scene: ({ s, e, t }) => {
    const S = SHAPES[s]!, a = S[e]!, b = S[(e + 1) % S.length]!, p = clP(lerpP(a, b, t));
    return scene2(VCF, poly(S, 'given', true, 2.5), oFrame([0, 0]), ...finger(p, inward(a, b), 'fixed'), pt(p, 'accent', 'C', 7),
      txt([-4, 2.1], 'z_c: 1 unit', 'given', 16));
  },
  widget: ({ s, e, t }) => { const S = SHAPES[s]!, a = S[e]!, b = S[(e + 1) % S.length]!, p = clP(lerpP(a, b, t)); return { k: 'vector', from: p, start: clP(addP(p, mulP(unitP(subP(b, a)), 1))), snap: 0.05 }; },
  truth: ({ s, e, t }) => { const S = SHAPES[s]!, a = S[e]!, b = S[(e + 1) % S.length]!, p = lerpP(a, b, t); return clP(addP(p, inward(a, b))); },
  judge: (q, { s, e, t }) => {
    const S = SHAPES[s]!, a = S[e]!, b = S[(e + 1) % S.length]!, p = clP(lerpP(a, b, t)), v = subP(q, p);
    const ang = Math.abs(wrapD(angOf(v) - angOf(inward(a, b)))), L = lenP(v);
    return { ok: ang <= 12 && L >= 0.6 && L <= 1.4, err: ang / 12 + Math.abs(L - 1) };
  },
  reveal: ({ s, e, t }) => { const S = SHAPES[s]!, a = S[e]!, b = S[(e + 1) % S.length]!, p = lerpP(a, b, t); return [truthArrow(p, addP(p, inward(a, b)), 'z_c')]; },
  hints: ({ s, e, t }) => {
    const S = SHAPES[s]!, a = S[e]!, b = S[(e + 1) % S.length]!, p = lerpP(a, b, t), tg = unitP(subP(b, a)), nn = inward(a, b);
    return [
      [ring(p, 0.4)],
      [nudge(addP(p, mulP(nn, -1.2)), addP(p, mulP(nn, -0.5)), 'into the body')],
      [seg(addP(p, mulP(tg, -1.6)), addP(p, mulP(tg, 1.6)), 'hint', 2, true), note(addP(p, mulP(tg, 2.1)), 'surface', 14)],
      [poly([addP(p, mulP(tg, 0.3)), addP(addP(p, mulP(tg, 0.3)), mulP(nn, 0.3)), addP(p, mulP(nn, 0.3))], 'hint', false, 2, false), note(addP(addP(p, mulP(nn, 0.6)), mulP(tg, 1.1)), '90° to it', 14)],
    ];
  },
  misconceptions: [
    { test: (q, { s, e, t }) => { const S = SHAPES[s]!, a = S[e]!, b = S[(e + 1) % S.length]!, p = lerpP(a, b, t); return Math.abs(wrapD(angOf(subP(q, p)) - angOf(inward(a, b)) - 180)) < 25; }, hint: () => [note([3.8, -2.1], 'z points into the object', 15)] },
    { test: (q, { s, e, t }) => { const S = SHAPES[s]!, a = S[e]!, b = S[(e + 1) % S.length]!, p = lerpP(a, b, t); const d = Math.abs(wrapD(angOf(subP(q, p)) - angOf(subP(b, a)))); return d < 25 || d > 155; }, hint: () => [note([3.8, -2.1], 'normal, not along surface', 15)] },
  ],
});

/** Planar contact frames on a W×H box: the frame's y-axis is the inward normal (z_c in 3D). */
const FACES = [
  { name: 'right', pos: (W: number, _H: number, s: number): V2 => [W / 2, s], th: 90 },
  { name: 'top', pos: (_W: number, H: number, s: number): V2 => [s, H / 2], th: 180 },
  { name: 'left', pos: (W: number, _H: number, s: number): V2 => [-W / 2, s], th: -90 },
  { name: 'bottom', pos: (_W: number, H: number, s: number): V2 => [s, -H / 2], th: 0 },
];
const BW = 2, BH = 1.4;
const VPC: [number, number, number, number] = [-1.6, -1.4, 8.6, 4.4];
const poseIn = (o: V2, th: number, q: V2): V2 => addP(o, rotP(q, th));
const palmContact = defineProbe<{ o: V2; th: number; f: number; s: number }, { t: number; x: number; y: number }>({
  id: 'grasp.contact-frame/palm-view', concept: 'grasp.contact-frame', pattern: 'place-frame', prompt: 'Place the contact frame C in the palm.', difficulty: 3,
  generate: (r) => {
    const f = r.int(0, 3), s = f % 2 === 0 ? r.pick([-0.4, 0, 0.4]) : r.pick([-0.6, 0, 0.6]);
    return { o: [r.pick([3, 3.5, 4]), r.pick([1.5, 2]) ] as V2, th: r.pick([0, 30, 45, 60, 90, 120, 150, 180, -90]), f, s };
  },
  scene: ({ o, th, f, s }) => {
    const F = FACES[f]!, q = F.pos(BW, BH, s);
    return scene2(VPC, grid(1), { k: 'frame', pose: { t: 0, x: 0, y: 0 }, len: 0.8, role: 'fixed', label: 'P' },
      { k: 'body', pose: { t: th * D, x: o[0], y: o[1] }, shape: rectPts(BW, BH), role: 'given' }, oFrame(o, 'O', 0.6, th * D),
      txt([7.2, 3.9], `C in O: ${vt(q)}`, 'accent', 17), txt([7.2, 3.35], `turned ${dg(F.th)}`, 'accent', 17),
      );
  },
  widget: () => ({ k: 'frame', start: { t: 0, x: 1, y: -0.6 }, snap: { pos: 0.05, ang: 5 * D } }),
  truth: ({ o, th, f, s }) => { const F = FACES[f]!, p = poseIn(o, th, F.pos(BW, BH, s)); return { t: wrapD(th + F.th) * D, x: cl(p[0]), y: cl(p[1]) }; },
  reveal: ({ o, th, f, s }) => { const F = FACES[f]!, p = poseIn(o, th, F.pos(BW, BH, s)); return [{ k: 'frame', pose: { t: (th + F.th) * D, x: p[0], y: p[1] }, len: 0.7, role: 'truth', label: 'C' }]; },
  hints: ({ o, th, f, s }) => {
    const F = FACES[f]!, q = F.pos(BW, BH, s), ex = u(th), ey = u(th + 90);
    return [
      [ring(o, 0.5)],
      [nudge(o, addP(o, mulP(ex, 1.4)), 'O’s x'), nudge(o, addP(o, mulP(ey, 1.2)), 'O’s y')],
      [seg(addP(o, mulP(ex, -2)), addP(o, mulP(ex, 2)), 'hint', 1.5, true), seg(addP(o, mulP(ey, -1.6)), addP(o, mulP(ey, 1.6)), 'hint', 1.5, true)],
      [arr(o, addP(o, mulP(ex, q[0])), 'hint', `${n(q[0])} along x`, 2.5), note([7.2, 2.2], `turn: ${dg(th)} + ${dg(F.th)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { f, s }) => { const q = FACES[f]!.pos(BW, BH, s); return Math.hypot(p.x - q[0], p.y - q[1]) < 0.3; }, hint: () => [note([2, 4.0], 'start at O, use O’s axes', 15)] },
    { test: (p, { o, th, f, s }) => { const F = FACES[f]!, q = poseIn(o, th, F.pos(BW, BH, s)); return th !== 0 && Math.hypot(p.x - q[0], p.y - q[1]) < 0.25 && angleDiff(p.t, F.th * D) < 10 * D; }, hint: () => [note([2, 4.0], 'add O’s turn too', 15)] },
  ],
});

// 3D: the object turns in the palm; where does the contact frame go?
const I4: Mat = homog(rotZ(0), [0, 0, 0]);
const FACE3: { p: V3; R: Mat }[] = [
  { p: [0.5, 0, 0], R: rotY(-PI / 2) }, { p: [-0.5, 0, 0], R: rotY(PI / 2) },
  { p: [0, 0.35, 0], R: rotX(PI / 2) }, { p: [0, -0.35, 0], R: rotX(-PI / 2) },
];
const PO: V3 = [1.2, 0.6, 0.35];
const gPO = (a: number) => homog(rotZ(a * D), PO);
const g3 = (A: Mat, B: Mat) => mul(A, B);
const v3of = (g: Mat): V3 => [g[0]![3]!, g[1]![3]!, g[2]![3]!];
const zOf = (g: Mat): V3 => [g[0]![2]!, g[1]![2]!, g[2]![2]!];
const turnContact = defineProbe<{ f: number; a: number }, Mat>({
  id: 'grasp.contact-frame/object-turns', concept: 'grasp.contact-frame', pattern: 'place-frame', prompt: 'The box turns. Where is C now?', difficulty: 3,
  generate: (r) => ({ f: r.int(0, 3), a: r.pick([90, -90, 180]) }),
  cause: 1.5,
  scene: ({ f, a }, t) => {
    const F = FACE3[f]!, g = gPO(a * t), c0 = g3(gPO(0), homog(F.R, F.p));
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.7, role: 'fixed', label: 'P' },
      { k: 'box3', g, half: [0.5, 0.35, 0.3], role: 'given', opacity: 0.3 },
      { k: 'frame3', g, len: 0.35, role: 'given', label: 'O' },
      { k: 'axis3', point: PO, dir: [0, 0, 1], length: 2, role: 'accent' },
      { k: 'frame3', g: c0, len: 0.45, role: 'fixed', label: 'C before', dash: true },
      { k: 'text3', at: [PO[0], PO[1], PO[2] + 1.1], text: `box turns ${a > 0 ? '+' : ''}${a}° about z`, role: 'accent' },
    ], { distance: 5, target: [PO[0], PO[1], 0.3] });
  },
  widget: ({ f }) => { const F = FACE3[f]!; return { k: 'frame3', start: g3(gPO(0), homog(F.R, F.p)) }; },
  truth: ({ f, a }) => { const F = FACE3[f]!; return g3(gPO(a), homog(F.R, F.p)); },
  reveal: ({ f, a }) => { const F = FACE3[f]!; return [{ k: 'frame3', g: g3(gPO(a), homog(F.R, F.p)), len: 0.5, role: 'truth', label: 'C' }]; },
  hints: ({ f, a }) => {
    const F = FACE3[f]!, p0 = v3of(g3(gPO(0), homog(F.R, F.p))), p1 = v3of(g3(gPO(a), homog(F.R, F.p))), z1 = zOf(g3(gPO(a), homog(F.R, F.p)));
    const arc: V3[] = Array.from({ length: 13 }, (_, k) => v3of(g3(gPO((a * k) / 12), homog(F.R, F.p))));
    return [
      [ring3(PO, 0.3), note3([PO[0], PO[1], PO[2] + 0.6], 'C rides along')],
      [{ k: 'path3', pts: arc.slice(0, 5), role: 'hint' }, nudge3(arc[4]!, arc[5]!)],
      [{ k: 'path3', pts: arc, role: 'hint' }, ring3(p1, 0.2)],
      [nudge3([p1[0] - z1[0] * 0.6, p1[1] - z1[1] * 0.6, p1[2] - z1[2] * 0.6], p1, 'z_c into box'), { k: 'point3', at: p0, role: 'hint', size: 0.05 }],
    ];
  },
  misconceptions: [
    { test: (g, { f }) => { const F = FACE3[f]!, c0 = g3(gPO(0), homog(F.R, F.p)); return Math.hypot(...(v3of(g).map((x, i) => x - v3of(c0)[i]!) as [number, number, number])) < 0.2; }, hint: () => [note3([PO[0], PO[1], PO[2] + 1.5], 'C is glued to the box')] },
  ],
});
P.push(contactZ, palmContact, turnContact);

// ═════════════ 3. wrench basis ═════════════
const VWB: [number, number, number, number] = [-5.6, -2.7, 5.6, 2.7];
const wbGeom = (phi: number) => { const p: V2 = [-0.6, 0], nn = u(phi), tg = u(phi + 90); return { p, nn, tg, body: [addP(p, mulP(tg, -2.2)), addP(addP(p, mulP(tg, -2.2)), mulP(nn, 3.6)), addP(addP(p, mulP(tg, 2.2)), mulP(nn, 3.6)), addP(p, mulP(tg, 2.2))] as V2[] }; };
const basisForce = defineProbe<{ phi: number; swap: boolean; f: [number, number] }, V2>({
  id: 'grasp.wrench-basis/draw-force', concept: 'grasp.wrench-basis', pattern: 'place-vector', prompt: 'Draw the force B f at C.', difficulty: 2,
  generate: (r) => ({ phi: r.pick([-20, 0, 20]), swap: r() < 0.5, f: [r.pick([1, 1.5, 2]), r.pick([-1, -0.5, 0.5, 1])] }),
  scene: ({ phi, swap, f }) => {
    const { p, nn, tg, body } = wbGeom(phi);
    const B = swap ? [[1, 0], [0, 1]] : [[0, 1], [1, 0]];
    return scene2(VWB, poly(body, 'given', true, 2.5), ...finger(p, nn, 'fixed'), pt(p, 'given', 'C', 6),
      arr(p, addP(p, mulP(tg, 0.8)), 'x', 'x_c', 2.5), arr(p, addP(p, mulP(nn, 0.8)), 'z', 'z_c', 2.5),
      txt([-4.2, 2.25], 'B (rows x_c, z_c)', 'given', 15), mat([-4.8, 1.95], B, 'given', 28),
      txt([-3.9, 0.6], `f = ${vt(f)}`, 'accent', 20), txt([-3.9, -2.2], '1 unit = 1 N', 'given', 14));
  },
  widget: ({ phi }) => { const { p, nn } = wbGeom(phi); return { k: 'vector', from: p, start: clP(addP(p, rotP(nn, -50))), snap: 0.05 }; },
  truth: ({ phi, swap, f }) => { const { p, nn, tg } = wbGeom(phi); const [fx, fz] = swap ? f : [f[1], f[0]]; return clP(addP(p, addP(mulP(tg, fx), mulP(nn, fz)))); },
  tolerance: 0.25,
  reveal: ({ phi, swap, f }) => { const { p, nn, tg } = wbGeom(phi); const [fx, fz] = swap ? f : [f[1], f[0]]; return [truthArrow(p, addP(p, addP(mulP(tg, fx), mulP(nn, fz))), 'B f')]; },
  hints: ({ phi, swap, f }) => {
    const { p, nn, tg } = wbGeom(phi), c1 = swap ? tg : nn;
    return [
      [box([-4.2, 1.45], 1.9, 1.9)],
      [note([-3.9, -0.1], 'f₁ × column 1', 15), note([-3.9, -0.6], '+ f₂ × column 2', 15)],
      [circ(p, Math.hypot(f[0], f[1]), 'hint', false, true)],
      [arr(p, addP(p, mulP(c1, f[0])), 'hint', `${n(f[0])} along ${swap ? 'x_c' : 'z_c'}`, 2.5)],
    ];
  },
  misconceptions: [
    { test: (q, { phi, swap, f }) => { const { p, nn, tg } = wbGeom(phi); const [fx, fz] = swap ? [f[1], f[0]] : f; return dst(q, addP(p, addP(mulP(tg, fx), mulP(nn, fz)))) < 0.25; }, hint: () => [note([-3.9, -1.5], 'each number scales its column', 15)] },
  ],
});

// oblique sketch of a contact frame: x toward the viewer, y right, z up
const OX: V2 = [-0.55, -0.42], OY: V2 = [1, 0], OZ: V2 = [0, 1];
const ob = (x: number, y: number, z: number, c: V2 = [0, 0]): V2 => addP(c, addP(addP(mulP(OX, x), mulP(OY, y)), mulP(OZ, z)));
type W6 = [number, number, number, number, number, number];
const e6 = (k: number): W6 => { const v: W6 = [0, 0, 0, 0, 0, 0]; v[k] = 1; return v; };
/** A contact drawn obliquely with its allowed wrench directions (accent). */
const contact3Pic = (dirs: readonly W6[], c: V2 = [0, 0], s = 1, role: Role = 'accent'): El2[] => {
  const surf: V2[] = [ob(-1.2, -1.6, 0, c), ob(-1.2, 1.6, 0, c), ob(1.2, 1.6, 0, c), ob(1.2, -1.6, 0, c)].map((q) => addP(c, mulP(subP(q, c), s)));
  const out: El2[] = [poly(surf, 'fixed', true, 1.5),
    arr(c, addP(c, mulP(OX, 0.9 * s)), 'x', 'x', 2), arr(c, addP(c, mulP(OY, 0.9 * s)), 'y', 'y', 2), arr(c, addP(c, mulP(OZ, 0.9 * s)), 'z', 'z', 2)];
  const ax = [OX, OY, OZ];
  for (const d of dirs) {
    const fk = d.slice(0, 3).findIndex((x) => x !== 0), mk = d.slice(3).findIndex((x) => x !== 0);
    if (fk >= 0) { const sgnF = d[fk]!; out.push(arr(addP(c, mulP(ax[fk]!, 0.15 * s)), addP(c, mulP(ax[fk]!, 1.55 * s * sgnF)), role, undefined, 3.5)); }
    if (mk >= 0) {
      const a = ax[mk]!, cc = addP(c, mulP(a, 1.15 * s)), pp = unitP(perpP(a));
      const pts: V2[] = Array.from({ length: 15 }, (_, i) => { const th = (i / 14) * 1.6 * PI; return addP(cc, addP(mulP(pp, 0.38 * s * Math.cos(th)), mulP(a, 0.15 * s * Math.sin(th)))); });
      out.push({ k: 'polyline', pts: pts.slice(0, -1), role, width: 3 }, { k: 'arrow', from: pts[pts.length - 2]!, to: pts[pts.length - 1]!, role, width: 3 });
    }
  }
  return out;
};
const BASIS_SETS: { dirs: W6[]; wrong: W6[][] }[] = [
  { dirs: [e6(2)], wrong: [[e6(0)], [e6(5)], [e6(2), e6(5)]] },
  { dirs: [e6(2), e6(5)], wrong: [[e6(2)], [e6(2), e6(3)], [e6(0), e6(1), e6(2)]] },
  { dirs: [e6(0), e6(1), e6(2)], wrong: [[e6(3), e6(4), e6(5)], [e6(2)], [e6(0), e6(1), e6(2), e6(5)]] },
];
const ROWS6 = ['f_x', 'f_y', 'f_z', 'm_x', 'm_y', 'm_z'];
const basisCard = (cols: readonly W6[]): Scene2 => card([-1.8, -1.75, 1.8, 1.75],
  mat([-(cols.length * 30 + 16) / 2 / 52, 1.6], ROWS6.map((_, i) => cols.map((c) => c[i]!)), 'given', 21));
const basisPick = defineProbe<{ v: number; order: number[] }, number>({
  id: 'grasp.wrench-basis/pick-basis', concept: 'grasp.wrench-basis', pattern: 'pick-picture', prompt: 'Which basis B fits this contact?', difficulty: 2,
  generate: (r) => ({ v: r.int(0, 2), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ v }) => scene2([-4.2, -1.9, 4.2, 2.3], ...contact3Pic(BASIS_SETS[v]!.dirs), txt([-3, 1.8], 'violet: allowed', 'accent', 16),
    txt([-3, 1.2], 'B rows:', 'given', 15), txt([-3, 0.75], 'f_x f_y f_z', 'given', 15), txt([-3, 0.3], 'm_x m_y m_z', 'given', 15)),
  widget: ({ v, order }) => { const S = BASIS_SETS[v]!, all = [S.dirs, ...S.wrong]; return { k: 'choice', options: order.map((k) => basisCard(all[k]!)) }; },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ v }) => [truthText([2.9, 1.8], `${BASIS_SETS[v]!.dirs.length} column${BASIS_SETS[v]!.dirs.length > 1 ? 's' : ''}`, 20)],
  hints: ({ v }) => {
    const d = BASIS_SETS[v]!.dirs;
    return [
      [ring([0, 0], 0.7)],
      [note([2.9, 1.2], 'one column each', 16)],
      [note([2.9, 0.6], `${d.length} arrow${d.length > 1 ? 's' : ''} → ${d.length} col.`, 16)],
      [note([2.9, 0.0], d.some((w) => w[5] !== 0) ? 'twist z: row m_z' : 'push z: row f_z', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { v, order }) => BASIS_SETS[v]!.wrong[order[p]! - 1]?.length !== BASIS_SETS[v]!.dirs.length, hint: () => [note([2.9, -0.7], 'count the allowed directions', 15)] },
    { test: (p, { v, order }) => BASIS_SETS[v]!.wrong[order[p]! - 1]?.length === BASIS_SETS[v]!.dirs.length, hint: () => [note([2.9, -0.7], 'forces: top rows', 15)] },
  ],
});

// 3D count: arrows show the directions the contact can transmit; a slanted arrow is a mix
const CT_SETS: { f: V3[]; twist: boolean; rank: number; mix?: V3 }[] = [
  { f: [[0, 0, 1]], twist: false, rank: 1 },
  { f: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], twist: false, rank: 3 },
  { f: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], twist: true, rank: 4 },
  { f: [[0, 0, 1]], twist: true, rank: 2 },
  { f: [[1, 0, 0], [0, 0, 1], [0.7, 0, 0.7]], twist: false, rank: 2, mix: [0.9, 0, 0.9] },
  { f: [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0.7, 0.7, 0]], twist: false, rank: 3, mix: [0.9, 0.9, 0.1] },
];
const twist3 = (role: Role): El3[] => {
  const pts: V3[] = Array.from({ length: 16 }, (_, i) => { const th = (i / 15) * 1.6 * PI; return [0.32 * Math.cos(th), 0.32 * Math.sin(th), 0.95]; });
  return [{ k: 'path3', pts: pts.slice(0, -1), role }, { k: 'arrow3', from: pts[pts.length - 2]!, to: pts[pts.length - 1]!, role }];
};
const basisCount = defineProbe<{ s: number }, number>({
  id: 'grasp.wrench-basis/count-columns', concept: 'grasp.wrench-basis', pattern: 'count', prompt: 'How many columns does B need?', difficulty: 2,
  generate: (r) => ({ s: r.int(0, CT_SETS.length - 1) }),
  scene: ({ s }) => {
    const S = CT_SETS[s]!;
    return scene3([
      { k: 'box3', g: homog(rotZ(0), [0, 0, -0.35]), half: [1, 0.8, 0.35], role: 'given', opacity: 0.25 },
      { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'C' },
      ...S.f.map((d): El3 => ({ k: 'arrow3', from: [0, 0, 0], to: [d[0] * 1.3, d[1] * 1.3, d[2] * 1.3], role: 'accent' })),
      ...(S.twist ? twist3('accent') : []),
      { k: 'text3', at: [0, 0, 1.75], text: 'violet: transmitted', role: 'accent' },
    ], { distance: 4.4, target: [0, 0, 0.4] });
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ s }) => CT_SETS[s]!.rank,
  reveal: ({ s }) => [{ k: 'text3', at: [1.3, 1.2, 1.4], text: `${CT_SETS[s]!.rank} columns`, role: 'truth' }, { k: 'point3', at: [0, 0, 0], role: 'truth', size: 0.06 }],
  hints: ({ s }) => {
    const S = CT_SETS[s]!;
    return [
      [ring3([0, 0, 0], 0.25)],
      [note3([1.3, -1.2, 1.2], 'one per direction')],
      [note3([1.3, -1.2, 0.9], S.twist ? 'a twist counts too' : 'mixes don’t count')],
      [S.mix ? note3(S.mix, 'slanted = a mix') : note3([0, 0, 1.6], `${S.f.length} force arrow${S.f.length > 1 ? 's' : ''}`)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => p === CT_SETS[s]!.f.length + (CT_SETS[s]!.twist ? 1 : 0) && p !== CT_SETS[s]!.rank, hint: () => [note3([0, 0, 1.9], 'a mix adds no column')] },
    { test: (p, { s }) => CT_SETS[s]!.twist && p === CT_SETS[s]!.f.length, hint: () => [note3([0, 0, 1.9], 'the twist is a column')] },
  ],
});
P.push(basisForce, basisPick, basisCount);

// ═════════════ 4. frictionless point contact ═════════════
/** A block face through p with the body on the nIn side. */
const slab = (p: V2, nIn: V2, w = 2.2, d = 2): V2[] => { const tg = perpP(nIn); return [addP(p, mulP(tg, -w)), addP(p, mulP(tg, w)), addP(addP(p, mulP(tg, w)), mulP(nIn, d)), addP(addP(p, mulP(tg, -w)), mulP(nIn, d))]; };
const FL_KINDS = [
  { ang: 0, L: 1.6, ok: true }, { ang: 0, L: 0.8, ok: true }, { ang: 180, L: 1.2, ok: false },
  { ang: 35, L: 1.3, ok: false }, { ang: -35, L: 1.3, ok: false }, { ang: 90, L: 1.1, ok: false },
];
const flPic = (a: number, kind: number | null, s = 1, role: Role = 'accent'): El2[] => {
  const nn = u(a), p: V2 = [0, 0], K = kind === null ? null : FL_KINDS[kind]!;
  return [poly(slab(p, nn, 2.2 * s, 1.9 * s), 'given', true, 2), ...finger(p, nn, 'fixed', 0.17 * s, 0.9 * s), pt(p, 'given', undefined, 5),
    ...(K ? [arr(p, mulP(rotP(nn, K.ang), K.L * s), role, undefined, 3.5)] : [])];
};
const flPick = defineProbe<{ a: number; kinds: number[] }, number[]>({
  id: 'grasp.frictionless-point-contact/allowed-forces', concept: 'grasp.frictionless-point-contact', pattern: 'pick-picture', prompt: 'Pick every force this finger can apply.', difficulty: 1,
  generate: (r) => {
    const a = r.pick([60, 90, 120, 45, 135]), first = r.pick([0, 1]);
    const rest = r.shuffle([0, 1, 2, 3, 4, 5].filter((k) => k !== first)).slice(0, 3);
    return { a, kinds: r.shuffle([first, ...rest]) };
  },
  scene: ({ a }) => scene2([-4.6, -1.6, 4.6, 2.2].map((x, i) => x + (i % 2 ? u(a)[1] * 0.6 : u(a)[0] * 0.6)) as unknown as [number, number, number, number],
    ...flPic(a, null, 1), txt(addP(mulP(u(a), 0.6), [-3.4, 1.2]), 'no friction', 'given', 18)),
  widget: ({ a, kinds }) => ({ k: 'pick', options: kinds.map((k) => card([-2.3, -1.25, 2.3, 1.25].map((x, i) => x + (i % 2 ? u(a)[1] * 0.6 : u(a)[0] * 0.6)) as unknown as [number, number, number, number], ...flPic(a, k, 0.75))) }),
  truth: ({ kinds }) => kinds.map((k, i) => (FL_KINDS[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ a }) => [truthArrow([0, 0], mulP(u(a), 1.6), 'f n, f ≥ 0')],
  hints: ({ a }) => {
    const nn = u(a);
    return [
      [ring([0, 0], 0.45)],
      [note(addP(mulP(nn, 0.6), [3.2, 1.2]), 'no sideways part', 16)],
      [seg(mulP(nn, -1.5), mulP(nn, 2.2), 'hint', 2, true), note(addP(mulP(nn, 2.2), [0.5, 0.2]), 'normal', 14)],
      [nudge([0, 0], mulP(nn, 1.0), 'push only'), note(addP(mulP(nn, 0.6), [3.2, 0.6]), 'any size', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 2), hint: ({ a }) => [note(addP(mulP(u(a), 0.6), [3.2, 0]), 'a finger cannot pull', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i]! >= 3), hint: ({ a }) => [note(addP(mulP(u(a), 0.6), [3.2, 0]), 'no friction: nothing sideways', 15)] },
    { test: (p, { kinds }) => kinds.filter((k) => k < 2).length === 2 && p.filter((i) => kinds[i]! < 2).length === 1, hint: ({ a }) => [note(addP(mulP(u(a), 0.6), [3.2, 0]), 'any size along n', 15)] },
  ],
});

// the finger pulls, pushes or rubs sideways on a smooth block: kinds of outcome
// 0 finger lifts off · 1 block follows · 2 block pushed away · 3 block slides · 4 finger slips past
const PULL_OUT = ['finger lifts off', 'block follows', 'block pushed away', 'block slides', 'finger slips past'];
const PULL_ASK = ['pull', 'push', 'sideways'] as const;
const PULL_TRUTH = [0, 2, 4];
const pullTg = (side: number): V2 => { const tg0 = perpP(u(side)); return tg0[1] < -1e-9 ? mulP(tg0, -1) : tg0; };
const pullPic = (side: number, kind: number | null, ask = 0): El2[] => {
  const nn = u(side), tg = pullTg(side), body = rectPts(2, 1.6, mulP(nn, 1.0));
  const shift = kind === 1 ? mulP(nn, -0.7) : kind === 2 ? mulP(nn, 0.7) : kind === 3 ? mulP(tg, 0.7) : [0, 0] as V2;
  const fShift = kind === 0 || kind === 1 ? mulP(nn, -0.7) : kind === 2 ? mulP(nn, 0.7) : kind === 3 || kind === 4 ? mulP(tg, 0.7) : [0, 0] as V2;
  const reqArrow = (): El2 => ask === 0 ? arr(addP(mulP(nn, -1.05), mulP(tg, 0.3)), addP(mulP(nn, -2.2), mulP(tg, 0.3)), 'accent', 'pull', 3)
    : ask === 1 ? arr(addP(mulP(nn, -2.2), mulP(tg, 0.3)), addP(mulP(nn, -1.05), mulP(tg, 0.3)), 'accent', 'push', 3)
      : arr(addP(mulP(nn, -0.75), mulP(tg, 0.3)), addP(mulP(nn, -0.75), mulP(tg, 1.5)), 'accent', 'sideways', 3);
  return [
    ...(kind !== null && kind !== 0 && kind !== 4 ? [poly(body, 'fixed', false, 1.5)] : []),
    ...(kind === 4 || kind === 0 ? [{ k: 'circle', c: subP([0, 0], mulP(nn, 0.17)), r: 0.17, role: 'fixed', dash: true } as El2] : []),
    poly(body.map((q) => addP(q, shift)), 'given', true, 2.5),
    ...finger(fShift, nn, 'fixed', 0.17, 1.0),
    ...(kind === null ? [reqArrow()] : []),
  ];
};
const pullView = (side: number, v: [number, number, number, number]) => v.map((x, i) => x + (i % 2 ? u(side)[1] * 0.5 : u(side)[0] * 0.5)) as unknown as [number, number, number, number];
const flPull = defineProbe<{ side: number; ask: number; order: number[] }, number>({
  id: 'grasp.frictionless-point-contact/pull', concept: 'grasp.frictionless-point-contact', pattern: 'pick-picture', prompt: 'The finger pulls. What happens?', difficulty: 1,
  promptFor: ({ ask }) => ['The finger pulls. What happens?', 'The finger pushes. What happens?', 'The finger rubs sideways. What happens?'][ask]!,
  generate: (r) => {
    const ask = r.int(0, 2), t = PULL_TRUTH[ask]!;
    const pool = ask === 0 ? [1, 2, 3, 4] : ask === 1 ? [0, 1, 3, 4] : [3, 0, 2, 1];
    // the sideways case always offers "block slides", the friction habit it targets
    const wrong = ask === 2 ? [3, ...r.shuffle([0, 1, 2]).slice(0, 2)] : r.shuffle(pool).slice(0, 3);
    return { side: r.pick([0, 180, -90]), ask, order: r.shuffle([t, ...wrong]) };
  },
  scene: ({ side, ask }) => scene2(pullView(side, [-4.4, -2.2, 4.4, 2.2]),
    ...pullPic(side, null, ask), txt(addP(mulP(u(side), 0.5), [2.9, 1.7]), 'no friction', 'given', 16)),
  widget: ({ side, order }) => ({ k: 'choice', options: order.map((k) => card(pullView(side, [-2.6, -2.0, 2.6, 2.0]),
    ...pullPic(side, k), txt(addP(mulP(u(side), 0.5), [0, -1.65]), PULL_OUT[k]!, 'given', 15))) }),
  truth: ({ ask, order }) => order.indexOf(PULL_TRUTH[ask]!),
  reveal: ({ side, ask }) => {
    const nn = u(side), tg = pullTg(side), c = mulP(u(side), 0.5);
    return ask === 0 ? [truthText(addP(c, [0, -1.8]), 'contact breaks', 20), truthArrow(mulP(nn, -0.5), mulP(nn, -1.3))]
      : ask === 1 ? [truthText(addP(c, [0, -1.8]), 'normal push acts', 20), truthArrow(mulP(nn, 0.2), mulP(nn, 1.2))]
        : [truthText(addP(c, [0, -1.8]), 'no grip: slips', 20), truthArrow(addP(mulP(nn, -0.35), mulP(tg, 0.2)), addP(mulP(nn, -0.35), mulP(tg, 1.2)))];
  },
  hints: ({ side, ask }) => {
    const nn = u(side), c = addP(mulP(nn, 0.5), [-2.9, 0]);
    return [
      [ring([0, 0], 0.45)],
      [note(addP(c, [0, 1.7]), 'only pushes', 16)],
      [note(addP(c, [0, 1.2]), ask === 0 ? 'pull: f < 0 ✗' : ask === 1 ? 'push: f > 0 ✓' : 'sideways part: 0', 16)],
      [note(addP(c, [0, 0.7]), ask === 2 ? 'force only along n' : 'f ≥ 0 always', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { ask, order }) => ask === 0 && order[p] === 1, hint: ({ side }) => [note(addP(mulP(u(side), 0.5), [-2.9, 0.1]), 'no glue at the contact', 15)] },
    { test: (p, { ask, order }) => ask === 2 && order[p] === 3, hint: ({ side }) => [note(addP(mulP(u(side), 0.5), [-2.9, 0.1]), 'no friction: no grip', 15)] },
    { test: (p, { ask, order }) => ask === 1 && order[p] === 0, hint: ({ side }) => [note(addP(mulP(u(side), 0.5), [-2.9, 0.1]), 'a push keeps contact', 15)] },
  ],
});

const flPart = defineProbe<{ a: number; phi: number; M: number }, number>({
  id: 'grasp.frictionless-point-contact/deliverable-part', concept: 'grasp.frictionless-point-contact', pattern: 'set-value', prompt: 'How much of the asked force gets through?', difficulty: 2,
  generate: (r) => ({ a: r.pick([90, 70, 110]), phi: r.sign() * r.pick([30, 45, 60, 90, 135]), M: r.pick([1, 2, 3]) }),
  scene: ({ a, phi, M }) => {
    const nn = u(a), p: V2 = [0, -1.6], s = 1.1, req = addP(p, mulP(rotP(nn, phi), M * s));
    return scene2([-5.4, -2.6, 5.4, 2.6], poly(slab(p, nn, 3.2, 3.8), 'given', true, 2), ...finger(p, nn, 'fixed'),
      seg(addP(p, mulP(nn, -0.8)), addP(p, mulP(nn, 3.6)), 'fixed', 1.5, true),
      ...Array.from({ length: 7 }, (_, k): El2 => seg(addP(addP(p, mulP(nn, (k + 1) * 0.5 * s)), mulP(perpP(nn), -0.08)), addP(addP(p, mulP(nn, (k + 1) * 0.5 * s)), mulP(perpP(nn), 0.08)), 'fixed', 1.5)),
      arr(p, req, 'accent', `asked ${M} N`, 3), txt([-3.9, 2.1], 'no friction', 'given', 16), txt([-3.9, 1.6], 'tick = 0.5 N', 'given', 14));
  },
  widget: ({ M }) => ({ k: 'value', min: 0, max: M, step: 0.05, start: M, display: 'slider' }),
  truth: ({ phi, M }) => cl(Math.max(0, M * Math.cos(phi * D))),
  tolerance: 0.08,
  reveal: ({ a, phi, M }) => {
    const nn = u(a), p: V2 = [0, -1.6], v = Math.max(0, M * Math.cos(phi * D)), tip = addP(p, mulP(nn, v * 1.1)), req = addP(p, mulP(rotP(nn, phi), M * 1.1));
    return [...(v > 0 ? [truthArrow(p, tip)] : [truthPoint(p)]), { k: 'arrow', from: tip, to: req, role: 'fixed', width: 2, dash: true } as El2, txt(addP(lerpP(tip, req, 0.5), mulP(nn, -0.35)), 'lost', 'fixed', 14), truthText([3.6, 2.1], `${n(v)} N`, 22)];
  },
  hints: ({ a, phi, M }) => {
    const nn = u(a), p: V2 = [0, -1.6], req = addP(p, mulP(rotP(nn, phi), M * 1.1)), foot = addP(p, mulP(nn, M * 1.1 * Math.cos(phi * D)));
    return [
      [ring(req, 0.4)],
      [nudge(addP(p, mulP(perpP(nn), 0.7)), addP(addP(p, mulP(perpP(nn), 0.7)), mulP(nn, 1)), 'only along n')],
      [seg(req, foot, 'hint', 2, true), mark(foot)],
      [note([3.6, 1.0], Math.cos(phi * D) < -1e-9 ? 'behind: a pull' : `${M} × cos ${Math.abs(phi)}°`, 16)],
    ];
  },
  misconceptions: [
    { test: (v, { M }) => Math.abs(v - M) < 0.08, hint: () => [note([3.6, 0.3], 'only the normal part', 15)] },
    { test: (v, { phi, M }) => Math.cos(phi * D) < -0.1 && Math.abs(v - Math.abs(M * Math.cos(phi * D))) < 0.08, hint: () => [note([3.6, 0.3], 'it would pull: zero', 15)] },
    { test: (v, { phi, M }) => Math.abs(Math.abs(phi) - 45) > 1 && Math.abs(phi) < 90 && Math.abs(v - M * Math.abs(Math.sin(phi * D))) < 0.08, hint: () => [note([3.6, 0.3], 'normal part, not sideways', 15)] },
  ],
});
// friction unknown (maybe zero): only a grip whose normal pushes alone carry the weight surely holds.
// grips: 0 side pinch ✗ · 1 under O plus two side fingers ✓ · 2 two under, either side of O ✓ · 3 one under, off-centre ✗ · 4 two under, same side ✗
type UMGrip = { k: number; a: number; b: number };
const UM_W = 3, UM_H = 1.8;
const umPushes = (g: UMGrip): Push[] => {
  const bot = (x: number): Push => ({ p: [x, -UM_H / 2], nn: [0, 1] }), L = (y: number): Push => ({ p: [-UM_W / 2, y], nn: [1, 0] }), R = (y: number): Push => ({ p: [UM_W / 2, y], nn: [-1, 0] });
  return g.k === 0 ? [L(g.a), R(g.a)] : g.k === 1 ? [bot(0), L(g.a), R(g.a)] : g.k === 2 ? [bot(-g.a), bot(g.b)] : g.k === 3 ? [bot(g.a)] : [bot(g.a), bot(g.b)];
};
/** Holds without friction: some pushes ≥ 0 along the normals give exactly the upward wrench (0, 1, 0) about O. */
const umHolds = (g: UMGrip) => inCone3([0, 1, 0], pcols(umPushes(g)));
const umPic = (g: UMGrip | null, role: Role = 'accent'): El2[] => [poly(rectPts(UM_W, UM_H), 'given', true, 2.5), pt([0, 0], 'given', 'O', 5), arr([0, 0], [0, -0.72], role, 'W', 3),
  ...(g ? umPushes(g).flatMap((q) => finger(q.p, q.nn, 'fixed', 0.15, 0.6)) : [])];
const unknownMu = defineProbe<{ grips: UMGrip[] }, number>({
  id: 'grasp.frictionless-point-contact/unknown-mu', concept: 'grasp.frictionless-point-contact', pattern: 'pick-picture', prompt: 'Friction unknown. Which grip surely holds?', difficulty: 2,
  generate: (r) => {
    const mk = (k: number): UMGrip => {
      const side = r.pick([-1, 1]);
      if (k === 0 || k === 1) return { k, a: r.pick([-0.4, 0, 0.4]), b: 0 };
      if (k === 2) return { k, a: r.pick([0.4, 0.8, 1.1]), b: r.pick([0.4, 0.8, 1.1]) };
      if (k === 3) return { k, a: side * r.pick([0.6, 0.9, 1.2]), b: 0 };
      const x = r.pick([0.3, 0.6]); return { k, a: side * x, b: side * (x + r.pick([0.5, 0.7])) };
    };
    return { grips: r.shuffle([mk(r.pick([1, 2])), mk(0), mk(r.pick([3, 4]))]) };
  },
  scene: () => scene2([-5, -2.2, 5, 1.9], ...umPic(null), txt([-3.7, 1.5], 'μ = ?', 'accent', 22), txt([-3.7, 0.9], 'maybe zero', 'given', 15), txt([3.7, 1.5], 'carry W', 'given', 16), txt([3.7, 1.0], 'without friction?', 'given', 15)),
  widget: ({ grips }) => ({ k: 'choice', options: grips.map((g) => card([-2.3, -1.8, 2.3, 1.2], ...umPic(g))) }),
  truth: ({ grips }) => grips.findIndex(umHolds),
  reveal: () => [truthArrow([0, -0.1], [0, 1.1], 'normals lift'), truthText([3.7, -1.6], 'no friction used', 15)],
  hints: () => [
    [ring([0, -0.6], 0.6)],
    [note([-3.7, 0.3], 'normals only', 15), seg([0, -2.0], [0, 1.6], 'hint', 1.5, true)],
    [note([-3.7, -0.3], 'some push up?', 15)],
    [note([-3.7, -0.9], 'no twist about O', 15)],
  ],
  misconceptions: [
    { test: (p, { grips }) => grips[p]!.k === 0, hint: () => [note([3.7, -1.0], 'that needs friction', 15)] },
    { test: (p, { grips }) => grips[p]!.k >= 3, hint: () => [note([3.7, -1.0], 'off-centre: it tips', 15)] },
  ],
});
P.push(flPick, flPull, flPart, unknownMu);

// ═════════════ 5. friction cone ═════════════
// most pairs have μ < 1 (cones under 45°); rubber on solids reaches 1–4 (cones over 45°)
const MUS = [0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1, 1.5, 2];
const coneAngle = defineProbe<{ a: number; mu: number }, number>({
  id: 'grasp.friction-cone/half-angle', concept: 'grasp.friction-cone', pattern: 'set-angle', prompt: 'Drag the cone edge to its place.', difficulty: 2,
  generate: (r) => ({ a: r.pick([90, 75, 105]), mu: r.pick(MUS) }),
  scene: ({ a, mu }) => {
    const nn = u(a), p: V2 = [0, -1.7];
    return scene2([-5.4, -2.6, 5.4, 2.7], poly(slab(p, nn, 3.4, 4.2), 'given', true, 2), ...finger(p, nn, 'fixed'),
      seg(p, addP(p, mulP(nn, 3.8)), 'fixed', 1.5, true), txt(addP(p, mulP(nn, 4.1)), 'normal', 'fixed', 14),
      txt([-4, 2.1], `μ = ${n(mu)}`, 'accent', 26));
  },
  widget: ({ a }) => ({ k: 'angle', center: [0, -1.7], radius: 3, start: a * D, snap: D }),
  truth: ({ a, mu }) => (a + Math.atan(mu) / D) * D,
  judge: (p, { a, mu }) => { const h = Math.atan(mu); const e = Math.min(angleDiff(p, a * D + h), angleDiff(p, a * D - h)); return { ok: e <= 3 * D, err: e }; },
  reveal: ({ a, mu }) => {
    const nn = u(a), p: V2 = [0, -1.7], tg = perpP(nn), L = mu > 1 ? 1.3 : 2.2, q = addP(p, mulP(nn, L)), e = addP(q, mulP(tg, L * mu));
    return [coneEl(p, nn, mu, 3.2, 'truth'), seg(p, q, 'truth', 2.5), seg(q, e, 'truth', 2.5), truthText(addP(addP(p, mulP(nn, L / 2)), mulP(tg, -0.3)), '1', 16),
      truthText(addP(addP(q, mulP(tg, (L / 2) * mu)), mulP(nn, 0.3)), 'μ', 16), truthText([3.8, 2.1], `atan ${n(mu)} = ${n(Math.atan(mu) / D, 1)}°`, 18)];
  },
  hints: ({ a, mu }) => {
    const nn = u(a), p: V2 = [0, -1.7], tg = perpP(nn);
    return [
      [ring(p, 0.45)],
      [note([3.8, 2.1], 'tan(half) = μ', 18)],
      [arcE(p, 1.1, a - 45, a + 45, 'hint', mu < 1 ? 'under 45°' : mu > 1 ? 'over 45°' : '45°')],
      // a right triangle: normal leg 2 (or 1 for wide cones, so it stays in view), side leg μ times as long
      mu > 1 ? [seg(p, addP(p, mulP(nn, 1.3)), 'hint', 2.5), seg(addP(p, mulP(nn, 1.3)), addP(addP(p, mulP(nn, 1.3)), mulP(tg, -1.3 * mu)), 'hint', 2.5),
        note(addP(addP(p, mulP(nn, 0.75)), mulP(tg, 0.35)), '1', 15), note(addP(addP(p, mulP(nn, 1.65)), mulP(tg, -0.65 * mu)), `μ = ${n(mu)}`, 15)]
        : [seg(p, addP(p, mulP(nn, 2.6)), 'hint', 2.5), seg(addP(p, mulP(nn, 2.6)), addP(addP(p, mulP(nn, 2.6)), mulP(tg, -2.6 * mu)), 'hint', 2.5),
          note(addP(addP(p, mulP(nn, 1.9)), mulP(tg, 0.35)), '2', 15), note(addP(addP(p, mulP(nn, 2.95)), mulP(tg, -1.3 * mu)), `2μ = ${n(2 * mu)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { a, mu }) => Math.min(angleDiff(p, (a * D) + 2 * Math.atan(mu)), angleDiff(p, (a * D) - 2 * Math.atan(mu))) < 4 * D, hint: () => [note([3.8, 1.5], 'half-angle, from the normal', 15)] },
    { test: (p, { a, mu }) => Math.min(angleDiff(p, (a + 90) * D - Math.atan(mu)), angleDiff(p, (a - 90) * D + Math.atan(mu))) < 4 * D, hint: () => [note([3.8, 1.5], 'measure from the normal', 15)] },
  ],
});

const holdPic = (a: number, mu: number, f: { th: number; L: number } | null, cone: boolean, s = 1): El2[] => {
  const nn = u(a), p: V2 = [0, 0];
  return [poly(slab(p, nn, 2.4 * s, 2 * s), 'given', true, 2), ...finger(p, nn, 'fixed', 0.16 * s, 0.9 * s),
    ...(cone ? [coneEl(p, nn, mu, 2.1 * s)] : [seg(p, mulP(nn, 1.9 * s), 'fixed', 1.5, true)]),
    ...(f ? [arr(p, mulP(rotP(nn, f.th), f.L * s), 'accent', undefined, 3.5)] : [])];
};
const coneHold = defineProbe<{ a: number; mu: number; fs: { th: number; L: number }[] }, number[]>({
  id: 'grasp.friction-cone/holds-or-slips', concept: 'grasp.friction-cone', pattern: 'pick-picture', prompt: 'Pick every push that will not slip.', difficulty: 2,
  generate: (r) => {
    const a = r.pick([90, 70, 110]), mu = r.pick([0.3, 0.5, 0.7, 1, 1.5]), h = Math.atan(mu) / D;
    const ins = r.shuffle([0.35 * h, -0.45 * h, 0.6 * h * r.sign(), 0]).slice(0, r.int(1, 2));
    const outs = r.shuffle([h + 14, -(h + 16), h + 30, -(h + 28), 180]).slice(0, 4 - ins.length);
    return { a, mu, fs: r.shuffle([...ins, ...outs]).map((th) => ({ th: cl(th), L: r.pick([1.2, 1.5, 1.7]) })) };
  },
  scene: ({ a, mu }) => scene2([-5, -1.4, 5, 2.6], ...holdPic(a, mu, null, true, 1.1), txt([-3.6, 2.0], `μ = ${n(mu)}`, 'accent', 24)),
  widget: ({ a, mu, fs }) => ({ k: 'pick', options: fs.map((f) => card([-2.4, -1.0, 2.4, 2.2], ...holdPic(a, mu, f, false, 0.95))) }),
  truth: ({ mu, fs }) => fs.map((f, i) => (Math.abs(f.th) < Math.atan(mu) / D ? i : -1)).filter((i) => i >= 0),
  reveal: ({ a, mu }) => [coneEl([0, 0], u(a), mu, 2.3, 'truth'), truthText([3.6, 2.0], 'inside = holds', 18)],
  hints: ({ a, mu }) => [
    [{ ...coneEl([0, 0], u(a), mu, 2.3, 'hint'), fill: false }],
    [note([3.6, 2.0], 'compare with cone', 16)],
    [note([3.6, 1.4], `half-angle ${n(Math.atan(mu) / D, 0)}°`, 16)],
    [note([3.6, 0.8], 'pull = slips off', 16)],
  ],
  misconceptions: [
    { test: (p, { fs }) => p.some((i) => fs[i]!.th === 180), hint: () => [note([3.6, 0.2], 'a finger cannot pull', 15)] },
    { test: (p, { mu, fs }) => p.some((i) => Math.abs(fs[i]!.th) > Math.atan(mu) / D && fs[i]!.th !== 180), hint: () => [note([3.6, 0.2], 'outside the cone slips', 15)] },
  ],
});

// μ values with the material pair they come from (most below 1; rubber on solids is the wide one)
const CONE_MU = [0.1, 0.35, 0.58, 1, 1.5];
const CONE_MAT = ['', 'wood on wood', 'steel on steel', '', 'rubber on solids'];
const CM_C: V2 = [-2.0, -0.9];
const conePic = (mu: number, role: Role = 'accent'): Scene2 => card([-2.2, -0.5, 2.2, 2.1],
  { k: 'segment', a: [-2, 0], b: [2, 0], role: 'given', width: 3 }, coneEl([0, 0], [0, 1], mu, 1.9, role), seg([0, 0], [0, 1.9], 'fixed', 1.5, true));
const coneMatch = defineProbe<{ k: number; cards: number[] }, number>({
  id: 'grasp.friction-cone/which-cone', concept: 'grasp.friction-cone', pattern: 'pick-picture', prompt: 'Which cone belongs to this μ?', difficulty: 1,
  generate: (r) => { const k = r.int(0, CONE_MU.length - 1); return { k, cards: r.shuffle([k, ...r.shuffle(CONE_MU.map((_, i) => i).filter((i) => i !== k)).slice(0, 3)]) }; },
  scene: ({ k }) => scene2([-4.4, -1.8, 4.4, 1.9], txt([2.0, 1.3], `μ = ${n(CONE_MU[k]!)}`, 'accent', 30), ...(CONE_MAT[k] ? [txt([2.0, 0.7], CONE_MAT[k]!, 'given', 15)] : []),
    txt([2.0, 0.1], '|f_t| ≤ μ f_n', 'given', 18),
    poly([[-3.6, -0.9], [-0.4, -0.9], [-0.4, 0.7], [-3.6, 0.7]], 'given', true, 2), ...finger(CM_C, [0, 1], 'fixed', 0.14, 0.5),
    { k: 'arc', c: CM_C, r: 0.9, a0: 0.35 * PI, a1: 0.65 * PI, role: 'fixed', dash: true, label: '?' }),
  widget: ({ cards }) => ({ k: 'choice', options: cards.map((j) => conePic(CONE_MU[j]!)) }),
  truth: ({ k, cards }) => cards.indexOf(k),
  reveal: ({ k }) => [coneEl(CM_C, [0, 1], CONE_MU[k]!, 1.5, 'truth'), truthText([2.0, -1.55], `tan ${n(Math.atan(CONE_MU[k]!) / D, 0)}° = ${n(CONE_MU[k]!)}`, 18)],
  hints: ({ k }) => {
    const mu = CONE_MU[k]!, top: V2 = addP(CM_C, [0, 1]), side: V2 = addP(top, [mu, 0]);
    return [
      [box([2.0, 1.3], 2.6, 0.75)],
      [note([2.0, -0.5], 'bigger μ: wider', 16)],
      // the cone edge as the slope of a right triangle: 1 along the normal, μ sideways
      [seg(CM_C, top, 'hint', 2.5), seg(top, side, 'hint', 2.5), seg(CM_C, side, 'hint', 2.5, true), note(addP(CM_C, [-0.25, 0.5]), '1', 15), note(addP(top, [mu / 2, 0.25]), 'μ', 15)],
      [note([2.0, -1.05], `half ≈ ${n(Math.atan(mu) / D, 0)}°`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { k, cards }) => cards[p]! > k, hint: () => [note([-2.0, 1.4], 'too wide for this μ', 15)] },
    { test: (p, { k, cards }) => cards[p]! < k, hint: () => [note([-2.0, 1.4], 'too narrow for this μ', 15)] },
  ],
});
P.push(coneAngle, coneHold, coneMatch);

// ═════════════ 6. point contact with friction ═════════════
const PC_OPTS = ['inside', 'on the edge', 'outside'];
const pcIcon = (k: number): Scene2 => card([-2, -1.3, 2, 1.3], circ([0, 0.1], 0.85, 'fixed', true),
  pt(k === 0 ? [0.3, 0.3] : k === 1 ? [0.6, 0.7] : [1.2, 0.95], 'accent', undefined, 7), txt([0, -1.05], PC_OPTS[k]!, 'given', 16));
const pcInside = defineProbe<{ mu: number; f3: number; k: number; f12: V2 }, number>({
  id: 'grasp.point-contact-with-friction/inside-cone', concept: 'grasp.point-contact-with-friction', pattern: 'pick-picture', prompt: 'Is this contact force inside the cone?', difficulty: 2,
  generate: (r) => {
    const [mu, f3] = r.pick([[0.5, 1], [0.25, 2], [0.5, 2], [0.4, 2.5]] as [number, number][]), k = r.int(0, 2);
    const T = mu * f3 * [0.6, 1, 1.5][k]!, sw = r() < 0.5;
    const a = cl(T * 0.6 * r.sign()), b = cl(T * 0.8 * r.sign());
    return { mu, f3, k, f12: sw ? [b, a] : [a, b] };
  },
  scene: ({ mu, f3, f12 }) => {
    const c: V2 = [-3.4, -1.9];
    return scene2([-5.6, -2.4, 5.6, 2.6],
      seg([-5.2, -1.9], [-1.6, -1.9], 'given', 3), coneEl(c, [0, 1], mu, 2.9), arr(c, [c[0], c[1] + 0.9 * f3], 'fixed', 'f_3', 2),
      { k: 'segment', a: [1.0, 0], b: [5.0, 0], role: 'fixed', width: 1.2 }, { k: 'segment', a: [3, -2], b: [3, 2], role: 'fixed', width: 1.2 },
      txt([5.0, -0.3], 'f_1', 'fixed', 14), txt([3.3, 2.1], 'f_2', 'fixed', 14), txt([3, -1.95], 'top view', 'given', 14),
      txt([-3.4, 2.2], `μ = ${n(mu)}`, 'accent', 22), txt([-3.4, 1.6], `f = (${n(f12[0])}, ${n(f12[1])}, ${n(f3)})`, 'accent', 20));
  },
  widget: () => ({ k: 'choice', options: [0, 1, 2].map(pcIcon) }),
  truth: ({ k }) => k,
  reveal: ({ mu, f3, f12 }) => [circ([3, 0], mu * f3 * 1.5, 'truth'), truthPoint([3 + f12[0] * 1.5, f12[1] * 1.5]), truthText([3, 2.1], `|f_t| = ${n(Math.hypot(f12[0], f12[1]))}`, 16)],
  hints: ({ mu, f3, f12 }) => [
    [box([-3.4, 1.6], 3.6, 0.6)],
    [note([-0.4, 0.9], '|f_t| vs μ f_3', 16)],
    [circ([3, 0], mu * f3 * 1.5, 'hint', false, true), note([3 + mu * f3 * 1.1, -mu * f3 * 1.25], `μ f_3 = ${n(mu * f3)}`, 14)],
    [mark([3 + f12[0] * 1.5, f12[1] * 1.5]), note([-0.4, 0.3], `√(${sq(f12[0])} + ${sq(f12[1])})`, 15)],
  ],
  misconceptions: [
    { test: (p, { k }) => p !== k, hint: () => [note([-0.4, -0.3], 'tangent size vs μ f_3', 15)] },
  ],
});

const pcDisk = defineProbe<{ fn: number; mu: number; al: number }, V2>({
  id: 'grasp.point-contact-with-friction/sideways-limit', concept: 'grasp.point-contact-with-friction', pattern: 'place-point', prompt: 'Drag to the largest sideways force this way.', difficulty: 2,
  generate: (r) => { const [fn, mu] = r.pick([[2, 0.25], [2, 0.5], [2, 0.75], [3, 0.5], [4, 0.25], [4, 0.5], [3, 0.25]] as [number, number][]); return { fn, mu, al: r.pick([0, 45, 90, 135, 180, 225, 270, 315]) }; },
  scene: ({ fn, mu, al }) => scene2([-4.6, -2.4, 4.6, 2.4], { k: 'grid', step: 0.5, role: 'fixed', labels: 2 },
    arr([0, 0], mulP(u(al), 2.3), 'fixed', 'this way', 1.5), pt([0, 0], 'given', undefined, 7),
    txt([-3.6, 2.0], 'top view', 'given', 16), txt([3.6, 2.0], `f_n = ${fn} N`, 'accent', 20), txt([3.6, 1.4], `μ = ${n(mu)}`, 'accent', 20)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  truth: ({ fn, mu, al }) => clP(mulP(u(al), fn * mu)),
  reveal: ({ fn, mu, al }) => [circ([0, 0], fn * mu, 'truth'), truthPoint(mulP(u(al), fn * mu), `${n(fn * mu)} N`)],
  hints: ({ fn, mu, al }) => [
    [ring([0, 0], 0.35)],
    [nudge(mulP(u(al), 0.3), mulP(u(al), 1.1), 'out this way')],
    [note([3.6, 0.6], '|f_t| ≤ μ f_n', 17)],
    [circ([0, 0], fn * mu, 'hint', false, true), note([3.6, 0.0], 'the disk edge', 15)],
  ],
  misconceptions: [
    { test: (q, { fn, mu }) => Math.abs(lenP(q) - fn) < 0.2 && Math.abs(fn - fn * mu) > 0.3, hint: () => [note([-3.4, -1.9], 'multiply f_n by μ', 15)] },
    { test: (q, { fn, mu }) => Math.abs(lenP(q) - mu) < 0.15 && Math.abs(mu - fn * mu) > 0.3, hint: () => [note([-3.4, -1.9], 'scale μ by f_n', 15)] },
  ],
});

// what a hard fingertip can do: oblique pictures (x toward viewer, y right, z = normal up)
const HF_KINDS = [
  { cap: 'push', ok: true }, { cap: 'slanted push', ok: true }, { cap: 'twist', ok: false },
  { cap: 'pull', ok: false }, { cap: 'tip over', ok: false }, { cap: 'scrape', ok: false },
];
const hfPic = (k: number | null, c: V2 = [0, 0], s = 1): El2[] => {
  const surf: V2[] = [ob(-1.1, -1.7, 0, c), ob(-1.1, 1.7, 0, c), ob(1.1, 1.7, 0, c), ob(1.1, -1.7, 0, c)].map((q) => addP(c, mulP(subP(q, c), s)));
  const cone: V2[] = [c, addP(c, mulP([-0.55, 1.4], s)), addP(c, mulP([0.55, 1.4], s))];
  const up = (q: V2): V2 => addP(q, [0, 1.75 * s]);
  const els: El2[] = [poly(surf, 'given', true, 1.5), poly(surf.map(up), 'given', false, 1.2), ...surf.map((q) => seg(q, up(q), 'given', 1.2)),
    poly(cone, 'fixed', true, 1), seg(addP(c, [0, -0.2 * s]), addP(c, [0, -1.0 * s]), 'fixed', 8), circ(addP(c, [0, -0.14 * s]), 0.14 * s, 'fixed', true), pt(c, 'given', undefined, 5)];
  const A = (to: V2, from: V2 = [0, 0]) => arr(addP(c, mulP(from, s)), addP(c, mulP(to, s)), 'accent', undefined, 3.5);
  const ring2 = (cc: V2, rx: number, ry: number, rot = 0): El2[] => {
    const pts: V2[] = Array.from({ length: 15 }, (_, i) => { const th = (i / 14) * 1.6 * PI; return addP(c, mulP(addP(cc, rotP([rx * Math.cos(th), ry * Math.sin(th)], rot)), s)); });
    return [{ k: 'polyline', pts: pts.slice(0, -1), role: 'accent', width: 3 }, { k: 'arrow', from: pts[pts.length - 2]!, to: pts[pts.length - 1]!, role: 'accent', width: 3 }];
  };
  if (k === 0) els.push(A([0, 1.5]));
  if (k === 1) els.push(A([0.35, 1.3]));
  if (k === 2) els.push(seg(c, addP(c, mulP([0, 1.3], s)), 'fixed', 1.5, true), ...ring2([0, 0.9], 0.45, 0.15));
  if (k === 3) els.push(A([0, -1.2]));
  if (k === 4) els.push(seg(addP(c, mulP([-1, 0], s)), addP(c, mulP([1, 0], s)), 'fixed', 1.5, true), ...ring2([0.85, 0], 0.15, 0.45));
  if (k === 5) els.push(A([1.6, 0.1]));
  return els;
};
const hfPick = defineProbe<{ kinds: number[] }, number[]>({
  id: 'grasp.point-contact-with-friction/what-it-gives', concept: 'grasp.point-contact-with-friction', pattern: 'pick-picture', prompt: 'Pick everything a hard fingertip can give.', difficulty: 2,
  generate: (r) => { const first = r.pick([0, 1]); return { kinds: r.shuffle([first, ...r.shuffle([0, 1, 2, 3, 4, 5].filter((k) => k !== first)).slice(0, 3)]) }; },
  scene: () => scene2([-4.4, -1.6, 4.4, 2.3], ...hfPic(null, [0, -0.5], 1.0),
    txt([-3.2, 1.8], 'hard fingertip', 'given', 17), txt([-3.2, 1.25], 'friction cone', 'fixed', 15)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map((k) => card([-2.2, -2.0, 2.2, 2.0], ...hfPic(k, [0, -0.6], 0.8), txt([0, -1.75], HF_KINDS[k]!.cap, 'given', 15))) }),
  truth: ({ kinds }) => kinds.map((k, i) => (HF_KINDS[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([3.2, 1.8], 'forces in cone', 18), truthText([3.2, 1.25], 'no moments', 18)],
  hints: () => [
    [ring([0, -0.5], 0.4)],
    [note([3.2, 1.8], 'a single point', 16)],
    [note([3.2, 1.25], 'force: 3 numbers', 16)],
    [note([3.2, 0.7], 'moment: needs area', 16)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 2 || kinds[i] === 4), hint: () => [note([3.2, 0.1], 'a point gives no moment', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 3 || kinds[i] === 5), hint: () => [note([3.2, 0.1], 'stay inside the cone', 15)] },
  ],
});
P.push(pcInside, pcDisk, hfPick);

// ═════════════ 7. soft-finger contact ═════════════
const softPic = (c: V2, s = 1, role: Role = 'fixed'): El2[] => [
  seg(addP(c, [0, 0.45 * s]), addP(c, [0, 1.6 * s]), role, 12),
  poly(Array.from({ length: 17 }, (_, i): V2 => { const th = PI + (i / 16) * PI; return addP(c, [0.45 * s * Math.cos(th), Math.max(0.03 * s, 0.5 * s + 0.5 * s * Math.sin(th))]); }), role, true, 2),
  { k: 'polyline', pts: Array.from({ length: 25 }, (_, i): V2 => addP(c, [0.32 * s * Math.cos((i / 24) * 2 * PI), 0.08 * s * Math.sin((i / 24) * 2 * PI)])), closed: true, fill: true, role: 'accent', width: 1.5 },
];
/** A spin about a vertical axis: a flat ellipse arc with an arrowhead, centred at c. */
const spinEl = (c: V2, rx: number, ry: number, role: Role = 'accent', label?: string): El2[] => {
  const pts: V2[] = Array.from({ length: 22 }, (_, i): V2 => { const th = -0.35 * PI + (i / 21) * 1.6 * PI; return addP(c, [rx * Math.cos(th), ry * Math.sin(th)]); });
  return [{ k: 'polyline', pts: pts.slice(0, -1), role, width: 2.5 }, { k: 'arrow', from: pts[pts.length - 2]!, to: pts[pts.length - 1]!, role, width: 2.5, ...(label ? { label } : {}) }];
};
const softTwist = defineProbe<{ fn: number; g: number }, number>({
  id: 'grasp.soft-finger-contact/twist-limit', concept: 'grasp.soft-finger-contact', pattern: 'set-value', prompt: 'Largest twist before the pad spins?', difficulty: 2,
  generate: (r) => ({ fn: r.int(2, 6), g: r.pick([0.05, 0.1, 0.2]) }),
  scene: ({ fn, g }) => scene2([-5, -2.3, 5, 2.7],
    poly([[-3.5, -2.0], [3.5, -2.0], [3.5, -0.4], [-3.5, -0.4]], 'given', true, 2), ...softPic([0, -0.4], 1.3),
    arr([0.9, 1.8], [0.9, 0.2], 'accent', `${fn} N`, 3),
    seg([0, -0.4], [0, 2.4], 'fixed', 1.5, true), ...spinEl([0, 1.45], 0.75, 0.22, 'accent', 'τ ?'),
    txt([-3.6, 2.2], `γ = ${n(g)}`, 'accent', 24), txt([-3.6, 1.6], 'soft pad', 'given', 16)),
  widget: () => ({ k: 'value', min: 0, max: 1.5, step: 0.05, start: 1.5, display: 'slider' }),
  truth: ({ fn, g }) => cl(fn * g),
  tolerance: 0.026,
  reveal: ({ fn, g }) => [truthText([3.6, 2.2], `${n(g)} × ${fn} = ${n(fn * g)}`, 20)],
  hints: ({ fn }) => [
    [ring([0, -0.4], 0.6)],
    [note([3.6, 2.2], 'press ↑, twist ↑', 15)],
    // the limit γ f_n for presses 1..6 N: bars grow in equal steps of γ; this press is the amber bar
    [note([3.6, 1.6], '|τ| ≤ γ f_n', 18), ...Array.from({ length: 6 }, (_, i): El2 => seg([-4.55 + 0.45 * i, 0], [-4.55 + 0.45 * i, 0.18 * (i + 1)], i + 1 === fn ? 'hint' : 'fixed', i + 1 === fn ? 9 : 6)),
      seg([-4.8, 0], [-2.0, 0], 'fixed', 1.2), note([-3.3, -0.25], 'f_n: 1 … 6', 13)],
    [note([3.6, 1.0], `f_n = ${fn}`, 16)],
  ],
  misconceptions: [
    { test: (v, { g }) => Math.abs(v - g) < 0.03, hint: () => [note([3.6, 0.4], 'scale γ by the press', 15)] },
    { test: (v) => v < 0.03, hint: () => [note([3.6, 0.4], 'a soft pad can twist', 15)] },
  ],
});

const SF_KINDS = ['hard point', 'soft pad', 'no friction'];
const sfCard = (k: number): Scene2 => card([-2, -1.4, 2, 1.9],
  poly([[-1.8, -1.0], [1.8, -1.0], [1.8, -0.2], [-1.8, -0.2]], 'given', true, 2),
  ...(k === 1 ? softPic([0, -0.2], 1) : [seg([0, 0.15], [0, 1.6], 'fixed', 12), poly(k === 0 ? [[-0.3, 0.25], [0.3, 0.25], [0, -0.2]] : [[-0.3, 0.25], [0.3, 0.25], [0.12, -0.12], [0, -0.2], [-0.12, -0.12]], 'fixed', true, 2)]),
  ...(k === 2 ? [txt([1.1, 0.7], 'smooth', 'fixed', 13)] : []),
  txt([0, -1.25], SF_KINDS[k]!, 'given', 15));
// the coin is asked to spin about the pressing normal (a soft pad resists) or to roll about a tangent
// axis through the contact (no fingertip model resists that: a pad only adds the twist about its normal)
const SF_NONE = 3;
const softCoin = defineProbe<{ roll: boolean; order: number[] }, number>({
  id: 'grasp.soft-finger-contact/stop-spin', concept: 'grasp.soft-finger-contact', pattern: 'pick-picture', prompt: 'Which fingertip stops the coin turning this way?', difficulty: 1,
  generate: (r) => ({ roll: r() < 0.4, order: r.shuffle([0, 1, 2, SF_NONE]) }),
  scene: ({ roll }) => scene2([-4.5, -1.6, 4.5, 2.2],
    { k: 'polyline', pts: Array.from({ length: 33 }, (_, i): V2 => [2.2 * Math.cos((i / 32) * 2 * PI), -0.4 + 0.7 * Math.sin((i / 32) * 2 * PI)]), closed: true, fill: true, role: 'given', width: 2.5 },
    pt([0, -0.4], 'given', undefined, 6), seg([0, -0.4], [0, 2.0], 'fixed', 1.5, true),
    ...(roll ? axisSpin(true, [0, -0.4], 2.6) : spinEl([0, 1.2], 1.1, 0.3, 'accent', 'spin')), txt([-3.2, 1.7], 'press from above', 'given', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => (k === SF_NONE ? textCard('none of them', 22) : sfCard(k))) }),
  truth: ({ roll, order }) => order.indexOf(roll ? SF_NONE : 1),
  reveal: ({ roll }) => (roll ? [truthText([3.1, 1.7], 'pad: normal only', 17), ...axisSpin(true, [0, -0.4], 2.6, 'truth')] : [truthText([3.1, 1.7], 'patch resists twist', 17), ...spinEl([0, 1.2], 1.1, 0.3, 'truth')]),
  hints: ({ roll }) => [
    [ring(roll ? [1.95, -0.4] : [0, 1.2], 0.8)],
    [note([3.1, 1.7], roll ? 'axis lies flat' : 'twist about normal', 16)],
    [note([3.1, 1.1], 'a point: no lever', 16)],
    [note([3.1, 0.5], roll ? 'pad: normal twist' : 'needs a contact area', 16)],
  ],
  misconceptions: [
    { test: (p, { roll, order }) => !roll && order[p] === 0, hint: () => [note([3.1, -0.2], 'a point cannot resist twist', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([3.1, -0.2], 'no friction: nothing sideways', 15)] },
    { test: (p, { roll, order }) => roll && order[p] === 1, hint: () => [note([3.1, -0.2], 'pad resists normal twist only', 15)] },
    { test: (p, { roll, order }) => !roll && order[p] === SF_NONE, hint: () => [note([3.1, -0.2], 'a soft pad can twist', 15)] },
  ],
});

const softSketch = defineProbe<{ g: number }, number[]>({
  id: 'grasp.soft-finger-contact/limit-vs-press', concept: 'grasp.soft-finger-contact', pattern: 'sketch-curve', prompt: 'Sketch the twist limit as pressing grows.', difficulty: 2,
  generate: (r) => ({ g: r.pick([0.1, 0.2, 0.3, 0.4]) }),
  scene: ({ g }) => scene2([-1.0, -0.7, 6.8, 2.5], ...axes2(0, 5.6, 0, 2.3, 'f_n (N)', 'τ max'),
    ...ticks([[1, '1'], [2, '2'], [3, '3'], [4, '4'], [5, '5']]), ...yticks([[0.5, '0.5'], [1, '1'], [1.5, '1.5'], [2, '2']]),
    txt([4.6, 2.2], `γ = ${n(g)}`, 'accent', 22)),
  widget: () => ({ k: 'sketch', from: 0, to: 5, samples: 26, yMin: 0, yMax: 2.2 }),
  truth: ({ g }) => samples((x) => g * x, 0, 5, 26),
  reveal: ({ g }) => [{ k: 'curve', f: (x) => g * x, from: 0, to: 5, role: 'truth', width: 3 }, truthText([4.6, 1.6], `τ = ${n(g)} f_n`, 18)],
  hints: ({ g }) => [
    [ring([0, 0], 0.25), note([0.6, -0.58], 'no press: 0', 13)],
    [note([4.6, 1.6], 'grows steadily', 15)],
    [note([2.5, 2.1], 'τ max = γ f_n', 16)],
    [mark([1, g], `(1, ${n(g)})`)],
  ],
  misconceptions: [
    { test: (p) => p[0]! > 0.3, hint: () => [note([2.5, 1.5], 'zero press, zero twist', 15)] },
    { test: (p) => Math.abs(p[p.length - 1]! - p[0]!) < 0.15, hint: () => [note([2.5, 1.5], 'harder press, bigger limit', 15)] },
  ],
});
P.push(softTwist, softCoin, softSketch);

// ═════════════ 8. contact model ═════════════
// FC candidates: 0 wedge at 0 ✓ · 1 ray ✗ · 2 disk ✗ · 3 wedge off 0 ✗ · 4 quadrant ✓ · 5 line off 0 ✗ · 6 two wedges at 0 ✗ (f + g leaves)
const FC_KINDS = [
  { ok: true }, { ok: false }, { ok: false }, { ok: false }, { ok: true }, { ok: false }, { ok: false },
];
/** A wedge at the origin between angles a0 and a1 (degrees), drawn far past the card edge so it reads as endless. */
const wedgeAt0 = (a0: number, a1: number, L = 4): V2[] => [[0, 0], mulP(u(a0), L), mulP(u((a0 + a1) / 2), L / Math.cos(((a1 - a0) / 2) * D)), mulP(u(a1), L)];
const fcCard = (k: number, dw: number): Scene2 => {
  const V: [number, number, number, number] = [-2, -0.6, 2, 2.2];
  const ax: El2[] = [{ k: 'arrow', from: [-1.8, 0], to: [1.8, 0], role: 'fixed', width: 1.2 }, { k: 'arrow', from: [0, -0.5], to: [0, 2.0], role: 'fixed', width: 1.2 }, pt([0, 0], 'given', undefined, 4)];
  const R: El2[] = k === 0 ? [poly([[0, 0], [-1.6, 3.2], [1.6, 3.2]], 'accent', true, 2)]
    : k === 1 ? [seg([0, 0], [1.12, 3.2], 'accent', 3.5)]
      : k === 2 ? [circ([0.6, 1.3], 0.45, 'accent', true)]
        : k === 3 ? [poly([[0.2, 0.7], [-1.34, 3.2], [1.74, 3.2]], 'accent', true, 2)]
          : k === 4 ? [poly([[0, 0], [4, 0], [4, 4], [0, 4]], 'accent', true, 2)]
            : k === 5 ? [seg([-2.6, -1.1], [2.2, 2.6], 'accent', 3.5)]
              : [poly(wedgeAt0(dw, dw + 30), 'accent', true, 2), poly(wedgeAt0(dw + 60, dw + 90), 'accent', true, 2)];
  return card(V, ...ax, ...R);
};
const fcPick = defineProbe<{ kinds: number[]; dw: number }, number[]>({
  id: 'grasp.contact-model/valid-fc', concept: 'grasp.contact-model', pattern: 'pick-picture', prompt: 'Pick every set that can be an FC.', difficulty: 3,
  generate: (r) => {
    const good = r.shuffle([0, 4]).slice(0, r.int(1, 2));
    const bad = r() < 0.6 ? [6, ...r.shuffle([1, 2, 3, 5]).slice(0, 3 - good.length)] : r.shuffle([1, 2, 3, 5, 6]).slice(0, 4 - good.length);
    return { kinds: r.shuffle([...good, ...bad]), dw: r.pick([30, 40, 50]) };
  },
  scene: () => scene2([-4.6, -0.6, 4.6, 2.4], { k: 'arrow', from: [-1.6, 0], to: [1.6, 0], role: 'fixed', width: 1.5 }, { k: 'arrow', from: [0, -0.4], to: [0, 2.1], role: 'fixed', width: 1.5 },
    txt([1.75, -0.3], 'f_1', 'fixed', 14), txt([0.35, 2.1], 'f_2', 'fixed', 14), pt([0, 0], 'given', '0', 5),
    txt([-3.2, 1.9], 'FC must be:', 'given', 16), txt([-3.2, 1.35], 'closed', 'given', 15), txt([-3.2, 0.9], 'with interior', 'given', 15), txt([-3.2, 0.45], 'convex cone at 0', 'given', 15)),
  widget: ({ kinds, dw }) => ({ k: 'pick', options: kinds.map((k) => fcCard(k, dw)) }),
  truth: ({ kinds }) => kinds.map((k, i) => (FC_KINDS[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: () => [poly([[0, 0], [-1.2, 2.4], [1.2, 2.4]], 'truth', true, 2), truthText([3.2, 1.9], 'wedges at 0', 18)],
  hints: () => {
    const f = mulP(u(60), 0.95), g = mulP(u(120), 0.95), fg = addP(f, g);
    return [
      [ring([0, 0], 0.3)],
      [note([3.2, 1.9], 'αf ∈ FC for α ≥ 0', 15)],
      [note([3.2, 1.35], 'line: no interior', 15)],
      [note([3.2, 0.8], 'f + g stays in', 15), poly(wedgeAt0(45, 75, 1.9), 'hint', false, 1.5), poly(wedgeAt0(105, 135, 1.9), 'hint', false, 1.5),
        arr([0, 0], f, 'hint', 'f', 2.5), arr([0, 0], g, 'hint', 'g', 2.5), { k: 'arrow', from: f, to: fg, role: 'hint', width: 2, dash: true }, ring(fg, 0.2), note([1.3, 1.75], 'f + g: gap', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 2 || kinds[i] === 3), hint: () => [note([3.2, 0.2], 'shrink it: does it leave?', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 1 || kinds[i] === 5), hint: () => [note([3.2, 0.2], 'a line has no interior', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 6), hint: () => [note([3.2, 0.2], 'f + g falls outside', 15)] },
  ],
});

// basis columns per contact model; the pictures sit in the scrambled tile order, so position gives nothing away
const CT_TILES = ['no friction', 'hard finger', 'soft finger', 'line contact', 'face contact'];
const CT_COLS = [1, 3, 4, 5, 6];
const CT_XS = [-4.5, -1.5, 1.5, 4.5];
const ctPic = (k: number, x: number): El2[] =>
  k === 0 ? [seg([x, -0.3], [x, 1.3], 'fixed', 10), circ([x, -0.1], 0.2, 'fixed', true), txt([x + 0.8, 0.9], 'smooth', 'fixed', 13)]
    : k === 1 ? [seg([x, -0.3], [x, 1.3], 'fixed', 10), poly([[x - 0.22, -0.05], [x + 0.22, -0.05], [x, -0.3]], 'fixed', true, 2)]
      : k === 2 ? softPic([x, -0.3], 0.8)
        : k === 3 ? [poly([[x - 0.8, -0.3], [x + 0.8, -0.3], [x + 0.8, 0.6], [x - 0.8, 0.6]], 'fixed', true, 0),
          ...[-0.8, 0.8].map((dx): El2 => poly(Array.from({ length: 24 }, (_, i): V2 => [x + dx + 0.16 * Math.cos((i * PI) / 12), 0.15 + 0.45 * Math.sin((i * PI) / 12)]), 'fixed', dx > 0, 1.5)),
          seg([x - 0.8, 0.6], [x + 0.8, 0.6], 'fixed', 1.5), seg([x - 0.8, -0.3], [x + 0.8, -0.3], 'given', 4)]
          : [poly([[x - 0.9, -0.3], [x + 0.9, -0.3], [x + 0.9, 0.6], [x - 0.9, 0.6]], 'fixed', true, 2)];
const ctOrder = defineProbe<{ shown: number[] }, number[]>({
  id: 'grasp.contact-model/column-order', concept: 'grasp.contact-model', pattern: 'order-steps', prompt: 'Order by basis columns, fewest first.', difficulty: 2,
  generate: (r) => { const set = r.pick([[0, 1, 2, 4], [0, 1, 2, 4], [0, 1, 3, 4]]); return { shown: scramble(r, 4).map((i) => set[i]!) }; },
  scene: ({ shown }) => scene2([-6.2, -1.6, 6.2, 2.25], poly([[-6, -1.2], [6, -1.2], [6, -0.3], [-6, -0.3]], 'given', true, 2),
    ...shown.flatMap((k, j) => [...ctPic(k, CT_XS[j]!), txt([CT_XS[j]!, 1.65], CT_TILES[k]!, 'given', 15)])),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => CT_TILES[k]!) }),
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => CT_COLS[shown[a]!]! - CT_COLS[shown[b]!]!),
  reveal: ({ shown }) => shown.map((k, j) => truthText([CT_XS[j]!, -0.8], String(CT_COLS[k]), 22)),
  hints: ({ shown }) => {
    const X = (k: number) => CT_XS[shown.indexOf(k)]!, has = (k: number) => shown.includes(k);
    return [
      [ring([X(0), -0.2], 0.5)],
      [note([X(0), -0.8], 'push: 1', 16)],
      [note([X(1), -0.8], 'f_x f_y f_z', 15)],
      [...(has(2) ? [note([X(2), -0.8], '+ twist', 16)] : [note([X(3), -0.8], '3 + 2', 16), ...moment([X(3), 0.32], 1, 'hint', undefined, 0.28)]),
        note([X(4), -0.8], '3 + 3', 16), ...moment([X(4) - 0.4, 0.15], 1, 'hint', undefined, 0.25), ...moment([X(4) + 0.4, 0.15], -1, 'hint', undefined, 0.25)],
    ];
  },
  misconceptions: [
    { test: (p, { shown }) => shown[p[p.length - 1]!] !== 4, hint: () => [note([0, -1.45], 'a face resists everything', 15)] },
    { test: (p, { shown }) => shown.includes(3) && p.findIndex((j) => shown[j] === 3) < p.findIndex((j) => shown[j] === 1), hint: () => [note([0, -1.45], 'a line is more than a point', 15)] },
    { test: (p, { shown }) => shown.includes(2) && p.findIndex((j) => shown[j] === 2) < p.findIndex((j) => shown[j] === 1), hint: () => [note([0, -1.45], 'soft adds a twist', 15)] },
  ],
});

const fcCombo = defineProbe<{ f1: V2; f2: V2; c: [number, number] }, V2>({
  id: 'grasp.contact-model/positive-combo', concept: 'grasp.contact-model', pattern: 'place-point', prompt: 'Where does the combination land?', difficulty: 2,
  generate: (r) => {
    const f1: V2 = [r.pick([-0.5, 0]), r.pick([0.5, 1])], f2: V2 = [r.pick([0, 0.5]), r.pick([0.5, 1])];
    const c = r.pick([[2, 2], [2, 3], [3, 2]] as [number, number][]);
    return { f1, f2, c: c[0] * f1[1] + c[1] * f2[1] > 4.6 ? [2, 2] : c };
  },
  // FC drawn with half-angle 55°, so every f₁, f₂ (at most 45° off the axis) sits well inside; a dashed disk holds them too
  scene: ({ f1, f2, c }) => scene2([-6.4, -0.6, 6.4, 5.0], { k: 'grid', step: 0.5, role: 'fixed', labels: 2 },
    poly([[0, 0], [-6.9, 4.8], [6.9, 4.8]], 'fixed', true, 1.5), txt([4.4, 4.6], 'FC', 'fixed', 16),
    circ([0, 0.75], 0.62, 'fixed', false, true), txt([2.4, 0.5], 'disk: not a cone', 'fixed', 14),
    arr([0, 0], f1, 'accent', 'f_1', 3), arr([0, 0], f2, 'accent', 'f_2', 3),
    txt([-4.4, 3.9], `${c[0]} f_1 + ${c[1]} f_2`, 'accent', 22)),
  widget: () => ({ k: 'point', start: [-4.4, 1.0], snap: 0.05 }),
  truth: ({ f1, f2, c }) => clP(addP(mulP(f1, c[0]), mulP(f2, c[1]))),
  reveal: ({ f1, f2, c }) => {
    const q = addP(mulP(f1, c[0]), mulP(f2, c[1]));
    return [truthPoint(q), truthText(addP(q, [1.6, 0.1]), 'cone: stays', 16), { k: 'circle', c: [0, 0.75], r: 0.62, role: 'truth', dash: true }, truthText([2.4, 1.0], 'disk: leaves', 14)];
  },
  hints: ({ f1, f2, c }) => [
    [ring(f1, 0.3), ring(f2, 0.3)],
    [nudge([0, 0], mulP(f1, Math.min(c[0], 2)), `${c[0]} × f_1`)],
    [arr([0, 0], mulP(f1, c[0]), 'hint', undefined, 2.5), mark(mulP(f1, c[0]))],
    [arr(mulP(f1, c[0]), addP(mulP(f1, c[0]), f2), 'hint', `then ${c[1]} × f_2`, 2.5)],
  ],
  misconceptions: [
    { test: (q, { f1, f2 }) => dst(q, addP(f1, f2)) < 0.15, hint: () => [note([4.4, 0.4], 'use the weights', 15)] },
    { test: (q, { f1, f2, c }) => dst(q, addP(mulP(f1, c[1]), mulP(f2, c[0]))) < 0.15, hint: () => [note([4.4, 0.4], 'weights swapped', 15)] },
  ],
});
P.push(fcPick, ctOrder, fcCombo);

// ═════════════ 9. line and face contacts ═════════════
// Face-on view of the contact patch: a line contact is a thick segment; an axis is a dashed line with a spin.
const axisSpin = (horiz: boolean, c: V2 = [0, 0], L = 1.7, role: Role = 'accent'): El2[] => {
  const d: V2 = horiz ? [1, 0] : [0, 1];
  const pts: V2[] = Array.from({ length: 18 }, (_, i): V2 => { const th = -0.3 * PI + (i / 17) * 1.6 * PI; const a = 0.16 * Math.cos(th), b = 0.5 * Math.sin(th); return addP(addP(c, mulP(d, L * 0.75)), horiz ? [a, b] : [b, a]); });
  return [seg(addP(c, mulP(d, -L)), addP(c, mulP(d, L)), role, 1.8, true), { k: 'polyline', pts: pts.slice(0, -1), role, width: 2.5 }, { k: 'arrow', from: pts[pts.length - 2]!, to: pts[pts.length - 1]!, role, width: 2.5 }];
};
const patchEl = (kind: 'point' | 'lineH' | 'lineV' | 'face', c: V2 = [0, 0], s = 1): El2 =>
  kind === 'point' ? pt(c, 'given', undefined, 7)
    : kind === 'lineH' ? seg(addP(c, [-1.1 * s, 0]), addP(c, [1.1 * s, 0]), 'given', 6)
      : kind === 'lineV' ? seg(addP(c, [0, -1.1 * s]), addP(c, [0, 1.1 * s]), 'given', 6)
        : poly(rectPts(2 * s, 2 * s, c), 'given', true, 2.5);
/** axisSpin for an axis at any angle (degrees) in the face-on view. */
const axisSpinAt = (ang: number, c: V2 = [0, 0], L = 1.7, role: Role = 'accent'): El2[] => {
  const d = u(ang), q = perpP(d);
  const pts: V2[] = Array.from({ length: 18 }, (_, i): V2 => { const th = -0.3 * PI + (i / 17) * 1.6 * PI; return addP(addP(c, mulP(d, L * 0.75 + 0.16 * Math.cos(th))), mulP(q, 0.5 * Math.sin(th))); });
  return [seg(addP(c, mulP(d, -L)), addP(c, mulP(d, L)), role, 1.8, true), { k: 'polyline', pts: pts.slice(0, -1), role, width: 2.5 }, { k: 'arrow', from: pts[pts.length - 2]!, to: pts[pts.length - 1]!, role, width: 2.5 }];
};
const lineAt = (ang: number, c: V2, half: number): El2 => seg(addP(c, mulP(u(ang), -half)), addP(c, mulP(u(ang), half)), 'given', 6);
// cards: 0 axis across the line (an end lifts: resisted) · 1 axis along the line (it rolls) · 2 both axes
const lineAxes = defineProbe<{ ang: number; order: number[] }, number>({
  id: 'grasp.line-plane-contact/which-tip', concept: 'grasp.line-plane-contact', pattern: 'pick-picture', prompt: 'Which tipping does the line contact resist?', difficulty: 2,
  generate: (r) => ({ ang: r.pick([0, 30, 60, 90, 135]), order: r.shuffle([0, 1, 2]) }),
  scene: ({ ang }) => scene2([-4.6, -1.9, 4.6, 1.9], poly(rectPts(3.4, 3.4), 'fixed', true, 1.5), lineAt(ang, [0, 0], 1.3),
    txt([-3.3, 1.5], 'wall, face-on', 'given', 15), txt([3.2, 1.5], 'edge pressed', 'given', 15), txt([3.2, 1.0], 'along a line', 'given', 15)),
  widget: ({ ang, order }) => ({ k: 'choice', options: order.map((k) => card([-2.2, -1.75, 2.2, 1.75], poly(rectPts(2.8, 2.8), 'fixed', true, 1.2), lineAt(ang, [0, 0], 1.05),
    ...(k === 0 ? axisSpinAt(ang + 90, [0, 0], 1.6) : k === 1 ? axisSpinAt(ang, [0, 0], 1.6) : [...axisSpinAt(ang + 90, [0, 0], 1.6), ...axisSpinAt(ang, [0, 0], 1.6)]))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ ang }) => [...axisSpinAt(ang + 90, [0, 0], 1.6, 'truth'), truthText([-3.2, -1.3], 'an end lifts', 15)],
  hints: ({ ang }) => [
    [ring(mulP(u(ang), 1.3), 0.35), ring(mulP(u(ang), -1.3), 0.35)],
    [note([-3.2, 1.0], 'an end lifts?', 15)],
    [...axisSpinAt(ang, [0, 0], 1.9, 'hint'), note([-3.2, 0.4], 'along: it rolls', 15)],
    [note([-3.2, -0.2], 'across: ends press', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([3.2, -0.6], 'it rolls on the line', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([3.2, -0.6], 'along the line it rolls', 15)] },
  ],
});

const faceTip = defineProbe<{ w: number; N: number }, number>({
  id: 'grasp.line-plane-contact/face-tipping', concept: 'grasp.line-plane-contact', pattern: 'set-value', prompt: 'Largest tipping moment before an edge lifts?', difficulty: 2,
  generate: (r) => ({ w: r.pick([1, 2, 3]), N: r.pick([2, 4, 6]) }),
  scene: ({ w, N }) => {
    const h = 1.4, x0 = -w / 2;
    return scene2([-5, -1.3, 5, 3.6], seg([-4.5, 0], [4.5, 0], 'given', 3),
      poly([[x0, 0], [x0 + w, 0], [x0 + w, h], [x0, h]], 'given', true, 2.5), arr([0, h + 1.5], [0, h + 0.05], 'accent', `${N} N`, 3),
      ...curl([0, h / 2], 0.45, 200, -20, 'accent', 'τ ?'),
      seg([x0, -0.5], [x0 + w, -0.5], 'fixed', 1.5), txt([0, -0.85], `width ${w}`, 'fixed', 15), txt([-3.6, 3.1], 'face on face', 'given', 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 10, display: 'slider' }),
  truth: ({ w, N }) => (N * w) / 2,
  tolerance: 0.26,
  reveal: ({ w, N }) => [truthText([3.4, 3.1], `${N} × ${n(w / 2)} = ${n((N * w) / 2)}`, 20), truthPoint([w / 2, 0])],
  hints: ({ w, N }) => [
    [ring([w / 2, 0], 0.3)],
    [note([3.4, 3.1], 'pivots on edge', 15)],
    [seg([0, 0.15], [w / 2, 0.15], 'hint', 3), note([3.4, 2.5], 'lever: half width', 15)],
    [note([3.4, 2.0], 'τ = force × lever', 16)],
  ],
  misconceptions: [
    { test: (v, { w, N }) => Math.abs(v - N * w) < 0.26 && w > 0, hint: () => [note([3.4, 1.4], 'lever is half the width', 15)] },
    { test: (v, { w, N }) => Math.abs(v - N) < 0.26 && w !== 2, hint: () => [note([3.4, 1.4], 'times the lever arm', 15)] },
  ],
});

const PATCHES: ('point' | 'lineH' | 'lineV' | 'face')[] = ['point', 'lineH', 'lineV', 'face'];
const PATCH_CAP = ['point', 'line', 'line', 'face'];
const patchPick = defineProbe<{ horiz: boolean; order: number[] }, number[]>({
  id: 'grasp.line-plane-contact/resist-tipping', concept: 'grasp.line-plane-contact', pattern: 'pick-picture', prompt: 'Pick every contact that resists this tipping.', difficulty: 2,
  generate: (r) => ({ horiz: r() < 0.5, order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ horiz }) => scene2([-4.6, -1.9, 4.6, 1.9], poly(rectPts(3.4, 3.4), 'fixed', true, 1.5), ...axisSpin(horiz, [0, 0], 1.9),
    txt([-3.3, 1.5], 'contact patch', 'given', 15), txt([3.3, 1.5], 'tipping axis', 'accent', 15)),
  widget: ({ order }) => ({ k: 'pick', options: order.map((k) => card([-2, -1.7, 2, 1.6], poly(rectPts(2.4, 2.4, [0, 0.2]), 'fixed', true, 1.2), patchEl(PATCHES[k]!, [0, 0.2], 0.7), txt([0, -1.45], PATCH_CAP[k]!, 'given', 14))) }),
  truth: ({ horiz, order }) => order.map((k, i) => (k === 3 || (horiz ? k === 2 : k === 1) ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([3.3, -1.3], 'extent across axis', 16)],
  hints: ({ horiz }) => [
    [ring([0, 0], 0.4)],
    [note([3.3, 1.0], 'one side lifts?', 15)],
    [note([3.3, 0.5], 'needs width across', 15)],
    [...(horiz ? [seg([0, -1.5], [0, 1.5], 'hint', 3)] : [seg([-1.5, 0], [1.5, 0], 'hint', 3)]), note([3.3, 0.0], 'like this', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => p.some((i) => order[i] === 0), hint: () => [note([-3.3, -1.3], 'a point gives no moment', 15)] },
    { test: (p, { horiz, order }) => p.some((i) => order[i] === (horiz ? 1 : 2)), hint: () => [note([-3.3, -1.3], 'that line is the axis', 15)] },
  ],
});
// how many wrenches does a point, line or face contact (all with friction) pass? point 3 · line 5 · face 6
const LC_KIND = ['point', 'line', 'face'];
const LC_COLS = [3, 5, 6];
/** A curl in 3D about the axis direction (0 x, 1 y, 2 z) through c, counter-clockwise seen from the axis tip. */
const curl3 = (c: V3, axis: number, r: number, role: Role): El3[] => {
  const pts: V3[] = Array.from({ length: 16 }, (_, i): V3 => {
    const th = (i / 15) * 1.6 * PI, a = r * Math.cos(th), b = r * Math.sin(th);
    return axis === 2 ? [c[0] + a, c[1] + b, c[2]] : axis === 1 ? [c[0] + b, c[1], c[2] + a] : [c[0], c[1] + a, c[2] + b];
  });
  return [{ k: 'path3', pts: pts.slice(0, -1), role, width: 2.5 }, { k: 'arrow3', from: pts[14]!, to: pts[15]!, role }];
};
const lcBody = (kind: number, yaw: number): El3[] => {
  const R = rotZ(yaw * D), a = 0.42;
  if (kind === 0) return [{ k: 'sphere3', c: [0, 0, 0.55], r: 0.55, role: 'given', opacity: 0.35 }, { k: 'point3', at: [0, 0, 0], role: 'accent', size: 0.07 }];
  if (kind === 1) {
    const e: V3 = v3(mulV(R, [1, 0, 0]));
    return [{ k: 'box3', g: homog(mul(R, rotX(PI / 4)), [0, 0, a * Math.SQRT2]), half: [0.95, a, a], role: 'given', opacity: 0.3 },
      { k: 'segment3', a: [-0.95 * e[0], -0.95 * e[1], 0.01], b: [0.95 * e[0], 0.95 * e[1], 0.01], role: 'accent', width: 6 }];
  }
  return [{ k: 'box3', g: homog(R, [0, 0, 0.35]), half: [0.95, 0.6, 0.35], role: 'given', opacity: 0.3 },
    { k: 'plane3', point: [0, 0, 0.01], normal: [0, 0, 1], size: 1.1, role: 'accent', opacity: 0.45 }];
};
const lineCols = defineProbe<{ kind: number; yaw: number }, number>({
  id: 'grasp.line-plane-contact/line-columns', concept: 'grasp.line-plane-contact', pattern: 'count', prompt: 'How many basis columns does this contact need?', difficulty: 2,
  generate: (r) => ({ kind: r.pick([0, 1, 1, 2]), yaw: r.pick([-90, -10, 90, 170]) }),
  scene: ({ kind, yaw }) => scene3([
    { k: 'floor', size: 3.2, step: 0.4 },
    ...lcBody(kind, yaw),
    { k: 'arrow3', from: [0, 0, 2.1], to: [0, 0, kind === 1 ? 1.35 : 1.25], role: 'accent', label: 'pressed' },
    { k: 'text3', at: [-1.3, -1.3, 1.6], text: `${LC_KIND[kind]} contact`, role: 'given' },
    { k: 'text3', at: [-1.3, -1.3, 1.25], text: 'with friction', role: 'given' },
  ], { distance: 5.2, target: [0, 0, 0.45], pitch: 0.4 }),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ kind }) => LC_COLS[kind]!,
  reveal: ({ kind, yaw }) => {
    const e: V3 = v3(mulV(rotZ(yaw * D), [1, 0, 0])), ac: V3 = v3(mulV(rotZ(yaw * D), [0, 1, 0]));
    const ax = (d: V3) => (Math.abs(d[0]) > 0.7 ? 0 : 1);
    return [
      { k: 'arrow3', from: [0, 0, 0], to: [0.9, 0, 0], role: 'truth' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 0.9, 0], role: 'truth' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 0, 0.9], role: 'truth' },
      ...(kind >= 1 ? curl3([0, 0, 0], 2, 0.35, 'truth') : []),
      ...(kind === 1 ? [...curl3([0, 0, 0], ax(ac), 0.55, 'truth'), { k: 'axis3', point: [0, 0, 0], dir: e, length: 2.6, role: 'accent' } as El3, { k: 'text3', at: [1.3 * e[0], 1.3 * e[1], 0.25], text: 'free roll', role: 'accent' } as El3] : []),
      ...(kind === 2 ? [...curl3([0, 0, 0], 0, 0.55, 'truth'), ...curl3([0, 0, 0], 1, 0.55, 'truth')] : []),
      { k: 'text3', at: [1.3, 1.3, 1.5], text: `${LC_COLS[kind]} columns`, role: 'truth' },
    ];
  },
  hints: ({ kind, yaw }) => {
    const e: V3 = v3(mulV(rotZ(yaw * D), [1, 0, 0]));
    return [
      [ring3([0, 0, 0], 0.3)],
      [note3([1.4, -1.4, 1.2], 'friction: 3 forces'), { k: 'arrow3', from: [0, 0, 0], to: [0.8, 0, 0], role: 'hint' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 0.8, 0], role: 'hint' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 0, 0.8], role: 'hint' }],
      [note3([1.4, -1.4, 0.85], kind === 0 ? 'point: no tipping' : kind === 1 ? 'tips across: held' : 'both tips held')],
      kind === 0 ? [note3([1.4, -1.4, 0.5], 'spin slips free')]
        : kind === 1 ? [{ k: 'axis3', point: [0, 0, 0], dir: e, length: 2.4, role: 'hint' }, note3([1.4, -1.4, 0.5], 'roll along: free'), ...curl3([0, 0, 0], 2, 0.35, 'hint')]
          : [note3([1.4, -1.4, 0.5], 'spin: rubs'), ...curl3([0, 0, 0], 2, 0.35, 'hint')],
    ];
  },
  misconceptions: [
    { test: (v, { kind }) => kind === 1 && v === 6, hint: () => [note3([0, 0, 2.4], 'it rolls about the line')] },
    { test: (v, { kind }) => kind === 1 && v === 4, hint: () => [note3([0, 0, 2.4], 'the line resists spin too')] },
    { test: (v, { kind }) => kind === 2 && v === 5, hint: () => [note3([0, 0, 2.4], 'a face holds both tippings')] },
    { test: (v, { kind }) => kind === 0 && v === 4, hint: () => [note3([0, 0, 2.4], 'hard point: no spin grip')] },
    { test: (v, { kind }) => v === 1, hint: () => [note3([0, 0, 2.4], 'friction adds sideways forces')] },
  ],
});

// a line contact acts like two friction points at its ends (any force along it splits between the ends)
const TE_CAP = ['ends, friction', 'middle, friction', 'across, friction', 'ends, smooth', 'inner, friction'];
const teDots = (k: number, horiz: boolean, L: number, s = 1): El2[] => {
  const d: V2 = horiz ? [1, 0] : [0, 1], pp: V2 = horiz ? [0, 1] : [1, 0];
  const ps: V2[] = k === 0 || k === 3 ? [mulP(d, -L * s), mulP(d, L * s)] : k === 1 ? [[0, 0]] : k === 2 ? [mulP(pp, -L * s), mulP(pp, L * s)] : [mulP(d, -L * s / 2), mulP(d, L * s / 2)];
  return ps.flatMap((q) => [...(k === 3 ? [] : [circ(q, 0.24 * s, 'accent', false)]), pt(q, 'accent', undefined, 6)]);
};
const twoEnds = defineProbe<{ horiz: boolean; L: number; opts: number[] }, number>({
  id: 'grasp.line-plane-contact/two-ends', concept: 'grasp.line-plane-contact', pattern: 'pick-picture', prompt: 'Which point contacts act like this line?', difficulty: 2,
  generate: (r) => ({ horiz: r() < 0.5, L: r.pick([0.9, 1.1, 1.3]), opts: r.shuffle([0, ...r.shuffle([1, 2, 3, 4]).slice(0, 3)]) }),
  scene: ({ horiz, L }) => scene2([-4.6, -1.9, 4.6, 1.9], poly(rectPts(3.4, 3.4), 'fixed', true, 1.5), seg(horiz ? [-L, 0] : [0, -L], horiz ? [L, 0] : [0, L], 'given', 6),
    txt([-3.3, 1.5], 'wall, face-on', 'given', 15), txt([3.2, 1.5], 'line contact', 'given', 15), txt([3.2, 1.0], 'with friction', 'given', 15), txt([3.2, -1.0], 'ring = cone', 'accent', 14)),
  widget: ({ horiz, L, opts }) => ({ k: 'choice', options: opts.map((k) => card([-2.2, -1.75, 2.2, 1.75], poly(rectPts(2.8, 2.8), 'fixed', true, 1.2),
    seg(horiz ? [-L * 0.82, 0] : [0, -L * 0.82], horiz ? [L * 0.82, 0] : [0, L * 0.82], 'fixed', 1.5, true), ...teDots(k, horiz, L, 0.82), txt([0, -1.6], TE_CAP[k]!, 'given', 14))) }),
  truth: ({ opts }) => opts.indexOf(0),
  reveal: ({ horiz, L }) => teDots(0, horiz, L).map((e) => ({ ...e, role: 'truth' } as El2)).concat([truthText([-3.2, -1.3], 'two end cones', 15)]),
  hints: ({ horiz, L }) => [
    [ring(horiz ? [L, 0] : [0, L], 0.35), ring(horiz ? [-L, 0] : [0, -L], 0.35)],
    [note([-3.2, 1.0], 'mix the ends', 14)],
    [note([-3.2, 0.4], 'half-length lever', 14), seg([0, 0], horiz ? [L, 0] : [0, L], 'hint', 3)],
    [note([-3.2, -0.2], 'rubbing needs friction', 14)],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 1, hint: () => [note([3.2, -1.5], 'one point: no tipping', 15)] },
    { test: (p, { opts }) => opts[p] === 2, hint: () => [note([3.2, -1.5], 'that resists the other tipping', 15)] },
    { test: (p, { opts }) => opts[p] === 3, hint: () => [note([3.2, -1.5], 'no friction: no rubbing', 15)] },
    { test: (p, { opts }) => opts[p] === 4, hint: () => [note([3.2, -1.5], 'shorter lever: less moment', 15)] },
  ],
});
P.push(lineAxes, faceTip, patchPick, lineCols, twoEnds);

// ═════════════ 10. contact map ═════════════
const BOXW = 4, BOXH = 2.4;
/** Contact on a face of the W×H box (centre at the origin): face 0 top, 1 right, 2 bottom, 3 left, position s along it. */
const facePt = (f: number, s: number, W = BOXW, H = BOXH): { p: V2; nn: V2 } =>
  f === 0 ? { p: [s, H / 2], nn: [0, -1] } : f === 1 ? { p: [W / 2, s], nn: [-1, 0] } : f === 2 ? { p: [s, -H / 2], nn: [0, 1] } : { p: [-W / 2, s], nn: [1, 0] };
const VCM: [number, number, number, number] = [-5.6, -2.6, 5.6, 2.6];
const pushMoment = defineProbe<{ o: V2; f: number; s: number; F: number }, number>({
  id: 'grasp.contact-map/push-moment', concept: 'grasp.contact-map', pattern: 'set-value', prompt: 'Set the moment this push makes about O.', difficulty: 2,
  generate: (r) => {
    const o: V2 = [r.pick([-0.5, 0, 0.5]), r.pick([-0.5, 0])], f = r.int(0, 3);
    let s = 0; do s = r.pick(f % 2 === 0 ? [-1.5, -1, -0.5, 0.5, 1, 1.5] : [-1, -0.5, 0.5, 1]); while (Math.abs(tauOf(facePt(f, s).p, facePt(f, s).nn, o)) < 0.4);
    return { o, f, s, F: r.pick([1, 2]) };
  },
  scene: ({ o, f, s, F }) => { const { p, nn } = facePt(f, s); return scene2(VCM, grid(0.5), poly(rectPts(BOXW, BOXH), 'given', true, 2.5), oFrame(o), ...finger(p, nn, 'fixed'), arr(p, addP(p, mulP(nn, F * 0.9)), 'accent', `${F} N`, 3.5), txt([-4.6, 2.2], 'grid: 0.5', 'fixed', 14)); },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ o, f, s, F }) => { const { p, nn } = facePt(f, s); return cl(tauOf(p, mulP(nn, F), o)); },
  tolerance: 0.13,
  reveal: ({ o, f, s, F }) => {
    const { p, nn } = facePt(f, s), t = tauOf(p, mulP(nn, F), o), foot = addP(p, mulP(nn, dotP(subP(o, p), nn))), d = dst(o, foot);
    return [seg(addP(p, mulP(nn, -0.9)), addP(foot, mulP(nn, 0.8)), 'truth', 1.5, true), seg(o, foot, 'truth', 3), truthText(addP(lerpP(o, foot, 0.5), mulP(nn, 0.35)), `lever ${n(d)}`, 15),
      ...moment(o, t, 'truth', undefined, 0.6), truthText([4.4, 2.1], `${n(d)} × ${F} = ${n(Math.abs(t))}`, 20), truthText([4.4, 1.5], `τ = ${n(t)}`, 20)];
  },
  hints: ({ o, f, s, F }) => {
    const { p, nn } = facePt(f, s), t = tauOf(p, mulP(nn, F), o), foot = addP(p, mulP(nn, dotP(subP(o, p), nn)));
    return [
      [ring(o, 0.4)],
      [seg(addP(p, mulP(nn, -1)), addP(p, mulP(nn, BOXW)), 'hint', 1.5, true), ...moment(o, t, 'hint', t > 0 ? '+' : '−', 0.6)],
      [seg(o, foot, 'hint', 3), note(lerpP(o, foot, 0.5), `lever ${n(dst(o, foot))}`, 14)],
      [note([4.4, 2.1], `${n(dst(o, foot))} × ${F}`, 18)],
    ];
  },
  misconceptions: [
    { test: (v, { o, f, s, F }) => { const { p, nn } = facePt(f, s); return Math.abs(v + tauOf(p, mulP(nn, F), o)) < 0.13; }, hint: () => [note([4.4, 1.5], 'counter-clockwise is +', 15)] },
    { test: (v, { o, f, s, F }) => { const { p } = facePt(f, s); return Math.abs(Math.abs(v) - F * dst(p, o)) < 0.13 && Math.abs(F * dst(p, o) - Math.abs(tauOf(p, mulP(facePt(f, s).nn, F), o))) > 0.2; }, hint: () => [note([4.4, 1.5], 'perpendicular distance only', 15)] },
  ],
});

/** Box picture for the slide sketch, drawn at offset c and scale k. */
const slideBox = (c: V2, k: number, f: number, F: number, s: number | null): El2[] => {
  const { p, nn } = facePt(f, s ?? 0), P2 = (q: V2): V2 => addP(c, mulP(q, k));
  const face: [V2, V2] = f % 2 === 0 ? [[-BOXW / 2, p[1]], [BOXW / 2, p[1]]] : [[p[0], -BOXH / 2], [p[0], BOXH / 2]];
  return [poly(rectPts(BOXW, BOXH).map(P2), 'given', true, 2), { k: 'frame', pose: { t: 0, x: c[0], y: c[1] }, len: 0.4, role: 'given', label: 'O' }, seg(P2(face[0]), P2(face[1]), 'accent', 4),
    ...(s === null ? [] : [arr(P2(subP(p, mulP(nn, F * 0.7))), P2(p), 'accent', undefined, 3)]),
    { k: 'arrow', from: P2(addP(lerpP(face[0], face[1], 0.5), mulP(nn, -0.45))), to: P2(addP(face[1], mulP(nn, -0.45))), role: 'fixed', width: 1.5 },
    txt(P2(addP(face[1], mulP(nn, -0.85))), '+s', 'fixed', 14)];
};
/** Half-length of the face the push slides on: top and bottom are BOXW wide, the sides only BOXH tall. */
const faceHalf = (f: number) => (f % 2 === 0 ? BOXW / 2 : BOXH / 2);
const slideSketch = defineProbe<{ f: number; F: number }, number[]>({
  id: 'grasp.contact-map/moment-vs-offset', concept: 'grasp.contact-map', pattern: 'sketch-curve', prompt: 'Sketch the moment as the push slides.', difficulty: 3,
  generate: (r) => ({ f: r.int(0, 3), F: r.pick([1, 1.5]) }),
  scene: ({ f, F }) => {
    const L = faceHalf(f);
    return scene2([-9.6, -3.4, 3.2, 3.4], ...slideBox([-6.6, 0], 0.85, f, F, 0.6 * (f % 2 === 0 ? 1.5 : 1)),
      ...axes2(-L - 0.3, L + 0.5, -3.2, 3.2, 's', 'τ'), ...ticks([[-L, n(-L)], [-L / 2, n(-L / 2)], [L / 2, n(L / 2)], [L, n(L)]]), ...yticks([[-3, '−3'], [-2, '−2'], [-1, '−1'], [1, '1'], [2, '2'], [3, '3']]),
      txt([-6.6, 2.7], `push ${F} N`, 'accent', 16), txt([-6.6, -2.7], `face: s = ±${n(L)}`, 'fixed', 14));
  },
  widget: ({ f }) => ({ k: 'sketch', from: -faceHalf(f), to: faceHalf(f), samples: 25, yMin: -3.2, yMax: 3.2 }),
  truth: ({ f, F }) => samples((x) => tauOf(facePt(f, x).p, mulP(facePt(f, x).nn, F)), -faceHalf(f), faceHalf(f), 25),
  reveal: ({ f, F }) => [{ k: 'curve', f: (x) => tauOf(facePt(f, x).p, mulP(facePt(f, x).nn, F)), from: -faceHalf(f), to: faceHalf(f), role: 'truth', width: 3 }],
  hints: ({ f, F }) => {
    const t1 = tauOf(facePt(f, 1).p, mulP(facePt(f, 1).nn, F));
    return [
      [ring([0, 0], 0.3), note([0.9, -0.45], 'through O: 0', 13)],
      [note([-6.6, -2.2], 'straight line', 15)],
      [note([1.3, t1 > 0 ? -2.6 : 2.6], t1 > 0 ? 's > 0: CCW (+)' : 's > 0: CW (−)', 14)],
      [mark([1, t1], `(1, ${n(t1)})`)],
    ];
  },
  misconceptions: [
    { test: (p, { f, F }) => { const t = tauOf(facePt(f, faceHalf(f)).p, mulP(facePt(f, faceHalf(f)).nn, F)); return Math.sign(p[p.length - 1]!) === -Math.sign(t) && Math.abs(p[p.length - 1]!) > 0.5; }, hint: () => [note([-6.6, -1.7], 'check the turning sense', 15)] },
  ],
});

const zeroPush = defineProbe<{ o: V2; pushes: { f: number; s: number }[]; answer: number }, number>({
  id: 'grasp.contact-map/zero-moment-push', concept: 'grasp.contact-map', pattern: 'pick-picture', prompt: 'Which push makes no moment about O?', difficulty: 2,
  generate: (r) => {
    const o: V2 = [r.pick([-0.5, 0.5, 1]), r.pick([-0.4, 0.4])];
    const goodF = r.int(0, 3), good = { f: goodF, s: goodF % 2 === 0 ? o[0] : o[1] };
    const bad: { f: number; s: number }[] = [];
    for (const f of r.shuffle([0, 1, 2, 3, 0, 1, 2, 3])) {
      if (bad.length === 3) break;
      const s = f % 2 === 0 ? r.pick([-1.5, -0.5, 0, 0.5, 1.5]) : r.pick([-0.8, 0, 0.8]);
      if (Math.abs(tauOf(facePt(f, s).p, facePt(f, s).nn, o)) < 0.35 || bad.some((b) => b.f === f && b.s === s)) continue;
      bad.push({ f, s });
    }
    const sh = shuffled(r, good, bad);
    return { o, pushes: sh.options, answer: sh.answer };
  },
  scene: ({ o }) => scene2([-5, -1.8, 5, 1.8], poly(rectPts(BOXW, BOXH * 0.0 + 2.4), 'given', true, 2.5), oFrame(o, 'O'), pt(o, 'accent', undefined, 6), txt([3.9, 1.4], 'O: mass centre', 'given', 14)),
  widget: ({ o, pushes }) => ({ k: 'choice', options: pushes.map(({ f, s }) => { const { p, nn } = facePt(f, s); return card([-3, -1.9, 3, 1.9], poly(rectPts(BOXW, BOXH), 'given', true, 2), pt(o, 'given', 'O', 5), ...finger(p, nn, 'fixed', 0.14, 0.6), arr(p, addP(p, mulP(nn, 1.1)), 'accent', undefined, 3)); }) }),
  truth: ({ answer }) => answer,
  reveal: ({ o, pushes, answer }) => { const { p, nn } = facePt(pushes[answer]!.f, pushes[answer]!.s); return [seg(p, addP(p, mulP(nn, dotP(subP(o, p), nn) + 0.6)), 'truth', 3), truthArrow(p, addP(p, mulP(nn, 0.8)))]; },
  hints: ({ o }) => [
    [ring(o, 0.35)],
    [note([-3.9, 1.4], 'extend each push', 15)],
    [note([-3.9, 0.9], 'line through O?', 15)],
    [seg([o[0], -1.2], [o[0], 1.2], 'hint', 1.5, true), seg([-2, o[1]], [2, o[1]], 'hint', 1.5, true)],
  ],
  misconceptions: [
    { test: (p, { pushes }) => Math.abs(pushes[p]!.s) < 1e-9, hint: () => [note([-3.9, -1.3], 'O is off-centre', 15)] },
  ],
});
// A box with one corner cut off by a slanted face. O sits at the origin with screen axes; the contact frame C on the
// slanted face has x_c along it (a 3-4-5 direction) and z_c along the inward normal, so R_oc = [x_c z_c].
// C = −h z_c + s x_c, which makes p × x_c = h and p × z_c = s: clean numbers in O's axes.
const TILT_T: V2[] = [[0.6, 0.8], [0.8, 0.6], [-0.6, 0.8], [-0.8, 0.6], [0.6, -0.8], [0.8, -0.6], [-0.6, -0.8], [-0.8, -0.6]];
const TBX = 2.6, TBY = 1.8;
type TiltI = { ti: number; h: number; s: number };
const tiltGeom = ({ ti, h, s }: TiltI) => {
  const tg = TILT_T[ti]!, nn = perpP(tg), p = clP(addP(mulP(nn, -h), mulP(tg, s))), box = rectPts(2 * TBX, 2 * TBY), body: V2[] = [];
  box.forEach((a, i) => {
    const b = box[(i + 1) % 4]!, da = dotP(a, nn) + h, db = dotP(b, nn) + h;
    if (da >= 0) body.push(a);
    if (da * db < 0) body.push(lerpP(a, b, da / (da - db)));
  });
  return { tg, nn, p, body };
};
/** Pick a slanted face and a contact on it, at least 0.35 from the face's ends. */
const tiltPick = (r: Rng): TiltI => {
  for (;;) {
    const ti = r.int(0, TILT_T.length - 1), h = r.pick([1, 1.5]), s = r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), tg = TILT_T[ti]!, e0 = mulP(perpP(tg), -h);
    let lo = -9, hi = 9;
    [TBX, TBY].forEach((B, k) => { const a = (-B - e0[k]!) / tg[k]!, b = (B - e0[k]!) / tg[k]!; lo = Math.max(lo, Math.min(a, b)); hi = Math.min(hi, Math.max(a, b)); });
    if (hi - lo >= 1.8 && s >= lo + 0.35 && s <= hi - 0.35) return { ti, h, s };
  }
};
const tiltScene = (g: ReturnType<typeof tiltGeom>, extra: El2[]) => scene2([-6, -2.7, 6, 2.7], grid(0.5), poly(g.body, 'given', true, 2.5), oFrame([0, 0], 'O', 0.55),
  ...finger(g.p, g.nn, 'fixed', 0.15, 0.7), arr(g.p, addP(g.p, mulP(g.tg, 0.75)), 'x', 'x_c', 2.5), arr(g.p, addP(g.p, mulP(g.nn, 0.75)), 'z', 'z_c', 2.5), pt(g.p, 'given', undefined, 5),
  txt([-4.6, 2.3], `C at ${vt(g.p)}`, 'given', 15), txt([-4.6, 1.8], `x_c = ${vt(g.tg)}`, 'given', 15), txt([-4.6, 1.3], `z_c = ${vt(g.nn)}`, 'given', 15), ...extra);
/** Spot for the right-hand notes: away from the cut corner. */
const tiltNoteX = (g: ReturnType<typeof tiltGeom>) => (g.p[0] > 0 ? -4.6 : 4.6);
const tiltMoment = defineProbe<TiltI & { ft: number; fn: number }, number>({
  id: 'grasp.contact-map/tilted-moment', concept: 'grasp.contact-map', pattern: 'set-value', prompt: 'Set the moment f_c makes about O.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const t = tiltPick(r), ft = r.pick([-1, -0.5, 0.5, 1]), fn = r.pick([1, 1.5, 2]);
      if (Math.abs(t.h * ft + t.s * fn) >= 0.5) return { ...t, ft, fn };
    }
  },
  scene: (i) => { const g = tiltGeom(i); return tiltScene(g, [txt([-4.6, 0.6], `f_c = (${n(i.ft)}, ${n(i.fn)})`, 'accent', 18), txt([-4.6, 0.1], 'in C: (x_c, z_c)', 'accent', 13)]); },
  widget: () => ({ k: 'value', min: -5, max: 5, step: 0.25, start: 0, display: 'slider' }),
  truth: (i) => { const g = tiltGeom(i); return cl(tauOf(g.p, addP(mulP(g.tg, i.ft), mulP(g.nn, i.fn)))); },
  tolerance: 0.13,
  reveal: (i) => {
    const g = tiltGeom(i), f = addP(mulP(g.tg, i.ft), mulP(g.nn, i.fn)), t = tauOf(g.p, f), fu = unitP(f), foot = addP(g.p, mulP(fu, dotP(subP([0, 0], g.p), fu)));
    return [truthArrow(g.p, addP(g.p, f), 'f'), seg(subP(g.p, mulP(fu, 1.5)), addP(foot, mulP(fu, 0.8)), 'truth', 1.5, true), seg([0, 0], foot, 'truth', 2.5),
      ...moment([0, 0], t, 'truth', undefined, 0.6), truthText([tiltNoteX(g), -1.8], `f = ${vt(clP(f))}`, 16), truthText([tiltNoteX(g), -2.3], `τ = ${n(t)}`, 18)];
  },
  hints: (i) => {
    const g = tiltGeom(i), a = mulP(g.tg, i.ft), f = addP(a, mulP(g.nn, i.fn)), fu = unitP(f), foot = addP(g.p, mulP(fu, dotP(subP([0, 0], g.p), fu)));
    return [
      [ring(g.p, 0.55)],
      [arr(g.p, addP(g.p, a), 'hint', `${n(i.ft)} x_c`, 2.5), arr(addP(g.p, a), addP(g.p, f), 'hint', `${n(i.fn)} z_c`, 2.5)],
      [arr(g.p, addP(g.p, f), 'hint', 'f', 3), seg(subP(g.p, mulP(fu, 1.5)), addP(foot, mulP(fu, 0.8)), 'hint', 1.5, true)],
      [seg([0, 0], foot, 'hint', 3), mark(foot), note([tiltNoteX(g), -1.8], 'τ = p_x f_y − p_y f_x', 14)],
    ];
  },
  misconceptions: [
    { test: (v, i) => { const g = tiltGeom(i), w = tauOf(g.p, [i.ft, i.fn]), t = tauOf(g.p, addP(mulP(g.tg, i.ft), mulP(g.nn, i.fn))); return Math.abs(v - w) < 0.13 && Math.abs(w - t) > 0.3; }, hint: (i) => [note([tiltNoteX(tiltGeom(i)), -1.3], 'turn by C’s tilt first', 15)] },
    { test: (v, i) => { const g = tiltGeom(i), w = tauOf(g.p, mulP(g.nn, i.fn)); return Math.abs(v - w) < 0.13; }, hint: (i) => [note([tiltNoteX(tiltGeom(i)), -1.3], 'the friction part counts too', 15)] },
    { test: (v, i) => { const g = tiltGeom(i), t = tauOf(g.p, addP(mulP(g.tg, i.ft), mulP(g.nn, i.fn))); return Math.abs(v + t) < 0.13; }, hint: (i) => [note([tiltNoteX(tiltGeom(i)), -1.3], 'counter-clockwise is +', 15)] },
  ],
});

// one column of G_i for a slanted contact: the unit push along x_c (friction) or z_c (normal), in O's axes, with its moment
const TC_ROW: El2 = txt([0, 1.45], 'f_x, f_y, τ', 'fixed', 12);
const tiltCol = defineProbe<TiltI & { q: number; order: number[] }, number>({
  id: 'grasp.contact-map/tilted-column', concept: 'grasp.contact-map', pattern: 'pick-picture', prompt: 'Which G_i column is this unit push?', difficulty: 3,
  promptFor: ({ q }) => `Which G_i column is the ${q ? 'z_c' : 'x_c'} push?`,
  generate: (r) => ({ ...tiltPick(r), q: r() < 0.6 ? 0 : 1, order: r.shuffle([0, 1, 2, 3]) }),
  scene: (i) => {
    const g = tiltGeom(i), d = i.q ? g.nn : g.tg;
    return tiltScene(g, [arr(subP(g.p, d), g.p, 'accent', 'unit push', 4), txt([-4.6, 0.6], 'rows: f_x, f_y, τ', 'given', 14), txt([-4.6, 0.1], 'in O’s axes', 'given', 14)]);
  },
  widget: (i) => {
    const g = tiltGeom(i), d = i.q ? g.nn : g.tg, e = i.q ? g.tg : g.nn, d0: V2 = i.q ? [0, 1] : [1, 0];
    const cols: W3[] = [col3(g.p, d), col3(g.p, d0), [d[0], d[1], -tauOf(g.p, d)], col3(g.p, e)];
    return { k: 'choice', options: i.order.map((k) => card([-1.6, -1.3, 1.6, 1.6], TC_ROW, mat([-0.42, 1.15], cols[k]!.map((x) => [cl(x)]), 'given', 26))) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: (i) => {
    const g = tiltGeom(i), d = i.q ? g.nn : g.tg, t = tauOf(g.p, d), foot = addP(g.p, mulP(d, dotP(subP([0, 0], g.p), d)));
    return [truthArrow([0, 0], d, `(${n(d[0])}, ${n(d[1])})`), seg(subP(g.p, mulP(d, 1.2)), addP(foot, mulP(d, 0.8)), 'truth', 1.5, true), seg([0, 0], foot, 'truth', 2.5),
      ...moment([0, 0], t, 'truth', undefined, 0.75), truthText([tiltNoteX(g), -2.3], `τ = ${n(t)}`, 18)];
  },
  hints: (i) => {
    const g = tiltGeom(i), d = i.q ? g.nn : g.tg, foot = addP(g.p, mulP(d, dotP(subP([0, 0], g.p), d)));
    return [
      [ring(g.p, 0.55)],
      [arr([0, 0], d, 'hint', i.q ? 'z_c' : 'x_c', 2.5), seg([0, 0], [d[0], 0], 'hint', 1.5, true), seg([d[0], 0], d, 'hint', 1.5, true)],
      [seg(subP(g.p, mulP(d, 1.2)), addP(foot, mulP(d, 0.8)), 'hint', 1.5, true), seg([0, 0], foot, 'hint', 3), mark(foot)],
      [note([tiltNoteX(g), -1.8], `τ = p × ${i.q ? 'z_c' : 'x_c'}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: (i) => [note([tiltNoteX(tiltGeom(i)), -1.3], 'turn by C’s tilt', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: (i) => [note([tiltNoteX(tiltGeom(i)), -1.3], 'counter-clockwise is +', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: (i) => [note([tiltNoteX(tiltGeom(i)), -1.3], `that is the ${i.q ? 'x_c' : 'z_c'} column`, 15)] },
  ],
});
P.push(pushMoment, slideSketch, zeroPush, tiltMoment, tiltCol);

// ═════════════ 11. grasp map ═════════════
const VGM: [number, number, number, number] = [-5.8, -2.7, 5.8, 2.7];
const twoPush = (r: Rng) => {
  const fs = r.shuffle([0, 1, 2, 3]).slice(0, 2);
  return fs.map((f) => { const s = f % 2 === 0 ? r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]) : r.pick([-1, -0.5, 0.5, 1]); const { p, nn } = facePt(f, s); const t = r.pick([-1, -0.5, 0, 0.5, 1]); return { p, f: clP(addP(nn, mulP(perpP(nn), t))) }; });
};
const netMoment = defineProbe<{ c: { p: V2; f: V2 }[] }, number>({
  id: 'grasp.grasp-map/net-moment', concept: 'grasp.grasp-map', pattern: 'set-value', prompt: 'Set the net moment about O.', difficulty: 3,
  generate: (r) => { let c = twoPush(r); while (Math.abs(c.reduce((a, x) => a + tauOf(x.p, x.f), 0)) < 0.2) c = twoPush(r); return { c }; },
  scene: ({ c }) => scene2(VGM, grid(0.5), poly(rectPts(BOXW, BOXH), 'given', true, 2.5), oFrame([0, 0]),
    ...c.flatMap((x, i) => [...finger(x.p, unitP(x.f), 'fixed', 0.14, 0.6), arr(x.p, addP(x.p, x.f), 'accent', `f_${i + 1}`, 3.5)]),
    ...c.map((x, i) => txt([-4.3, 2.2 - i * 0.5], `f_${i + 1} = ${vt(x.f)} at ${vt(x.p)}`, 'accent', 14))),
  widget: () => ({ k: 'value', min: -7, max: 7, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ c }) => cl(c.reduce((a, x) => a + tauOf(x.p, x.f), 0)),
  tolerance: 0.13,
  reveal: ({ c }) => { const t = c.reduce((a, x) => a + tauOf(x.p, x.f), 0); return [...moment([0, 0], t, 'truth', undefined, 0.7), truthText([4.5, 2.2], `τ = ${n(t)}`, 22)]; },
  hints: ({ c }) => [
    [ring([0, 0], 0.4)],
    [note([4.5, 2.2], 'add both moments', 15)],
    [...c.flatMap((x) => moment(x.p, tauOf(x.p, x.f), 'hint', undefined, 0.35)), note([4.5, 1.6], 'τ = p_x f_y − p_y f_x', 14)],
    [note([4.5, 1.0], `τ_1 = ${n(tauOf(c[0]!.p, c[0]!.f))}`, 16)],
  ],
  misconceptions: [
    { test: (v, { c }) => c.some((x) => Math.abs(v - tauOf(x.p, x.f)) < 0.13), hint: () => [note([4.5, 0.4], 'add the other finger', 15)] },
    { test: (v, { c }) => Math.abs(v + c.reduce((a, x) => a + tauOf(x.p, x.f), 0)) < 0.13, hint: () => [note([4.5, 0.4], 'counter-clockwise is +', 15)] },
  ],
});

const GTYPES = [{ name: 'smooth', m: 1 }, { name: 'hard', m: 3 }, { name: 'soft', m: 4 }];
const gCols = defineProbe<{ types: number[] }, number>({
  id: 'grasp.grasp-map/count-columns', concept: 'grasp.grasp-map', pattern: 'count', prompt: 'How many columns does G have?', difficulty: 2,
  generate: (r) => { const k = r.int(2, 4); let t: number[]; do t = Array.from({ length: k }, () => r.int(0, 2)); while (t.every((x) => x === t[0]) && r() < 0.6); return { types: t }; },
  scene: ({ types }) => {
    const k = types.length, c: V2 = [0, -0.1], R = 1.5;
    return scene2([-5.6, -2.9, 5.6, 2.9], circ(c, R, 'given', true), { k: 'frame', pose: { t: 0, x: c[0], y: c[1] }, len: 0.5, role: 'given', label: 'O' },
      ...types.flatMap((t, i) => {
        const a = 90 + (360 * i) / k + 20, p = addP(c, mulP(u(a), R)), nn = mulP(u(a), -1);
        const tip: El2[] = t === 2 ? [circ(subP(p, mulP(nn, 0.22)), 0.24, 'accent', true)] : t === 1 ? [poly([p, addP(subP(p, mulP(nn, 0.35)), mulP(perpP(nn), 0.18)), subP(subP(p, mulP(nn, 0.35)), mulP(perpP(nn), 0.18))], 'accent', true, 2)] : [circ(subP(p, mulP(nn, 0.17)), 0.17, 'fixed', true)];
        return [seg(subP(p, mulP(nn, 0.3)), subP(p, mulP(nn, 1.0)), 'fixed', 9), ...tip, txt(subP(p, mulP(nn, 1.3)), GTYPES[t]!.name, 'given', 15)];
      }),
      txt([-4.2, 2.1], 'smooth: no friction', 'fixed', 13), txt([-4.2, 1.65], 'hard: point + friction', 'fixed', 13), txt([-4.2, 1.2], 'soft: + twist', 'fixed', 13));
  },
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ types }) => types.reduce((a, t) => a + GTYPES[t]!.m, 0),
  reveal: ({ types }) => [truthText([3.8, -1.9], `${types.map((t) => GTYPES[t]!.m).join(' + ')} = ${types.reduce((a, t) => a + GTYPES[t]!.m, 0)}`, 20)],
  hints: ({ types }) => [
    [ring([0, -0.1], 1.9)],
    [note([3.8, 2.1], 'G = [G_1 … G_k]', 16)],
    [note([3.8, 1.5], 'smooth 1 · hard 3 · soft 4', 14)],
    [note([3.8, 0.9], `first: ${GTYPES[types[0]!]!.m}`, 16)],
  ],
  misconceptions: [
    { test: (v, { types }) => v === types.length, hint: () => [note([3.8, 0.3], 'columns per finger: m_i', 15)] },
    { test: (v) => v === 6, hint: () => [note([3.8, 0.3], '6 is the row count', 15)] },
  ],
});

type DF = { y1: number; y2: number; a1: number; a2: number; t1: number; t2: number };
const dfF = (i: DF): [V2, V2] => [[i.a1, i.t1], [-i.a2, i.t2]];
const doubleF1 = defineProbe<DF, V2>({
  id: 'grasp.grasp-map/double-one', concept: 'grasp.grasp-map', pattern: 'place-vector', prompt: 'Double f_1 only. Draw the new net force.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: DF = { y1: r.pick([-0.5, 0, 0.5]), y2: r.pick([-0.5, 0, 0.5]), a1: r.pick([0.5, 1, 1.5]), a2: r.pick([0.5, 1, 1.5]), t1: r.pick([-1, -0.5, 0.5, 1]), t2: r.pick([-1, -0.5, 0, 0.5, 1]) };
      const [f1, f2] = dfF(i), T = addP(mulP(f1, 2), f2);
      if (Math.abs(T[0]) <= 3 && Math.abs(T[1]) <= 2.8 && dst(T, [-1.2, -1.6]) > 0.6) return i;
    }
  },
  scene: (i) => {
    const [f1, f2] = dfF(i), p1: V2 = [-BOXW / 2, i.y1], p2: V2 = [BOXW / 2, i.y2], F = addP(f1, f2);
    return scene2([-5.8, -3.2, 5.8, 3.2], grid(0.5), poly(rectPts(BOXW, BOXH), 'given', true, 2), oFrame([0, 0], 'O', 0.4),
      ...finger(p1, [1, 0], 'fixed', 0.14, 0.7), ...finger(p2, [-1, 0], 'fixed', 0.14, 0.7),
      arr(p1, addP(p1, f1), 'accent', 'f_1', 3.5), arr(p2, addP(p2, f2), 'accent', 'f_2', 3.5),
      ...(lenP(F) > 0.05 ? [{ k: 'arrow', from: [0, 0], to: F, role: 'fixed', width: 2.5, dash: true, label: 'old net' } as El2] : [txt([0.6, -0.4], 'old net = 0', 'fixed', 13)]),
      txt([-4.4, 2.7], 'f_1 → 2 f_1', 'accent', 20));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [-1.2, -1.6], snap: 0.05 }),
  truth: (i) => { const [f1, f2] = dfF(i); return clP(addP(mulP(f1, 2), f2)); },
  tolerance: 0.2,
  reveal: (i) => { const [f1, f2] = dfF(i), F = addP(f1, f2); return [truthArrow([0, 0], addP(mulP(f1, 2), f2), 'new net'), { k: 'arrow', from: F, to: addP(F, f1), role: 'truth', width: 2, dash: true } as El2]; },
  hints: (i) => {
    const [f1, f2] = dfF(i), F = addP(f1, f2);
    return [
      [ring([-BOXW / 2 + i.a1 / 2, i.y1 + i.t1 / 2], 0.55)],
      [note([4.4, 2.7], 'only f_1 changes', 15)],
      [note([4.4, 2.1], 'new = old + f_1', 16)],
      [{ k: 'arrow', from: F, to: addP(F, f1), role: 'hint', width: 2.5, dash: true }],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const [f1, f2] = dfF(i); return dst(q, mulP(addP(f1, f2), 2)) < 0.2; }, hint: () => [note([4.4, 1.5], 'f_2 stays the same', 15)] },
    { test: (q, i) => { const [f1, f2] = dfF(i); return dst(q, addP(f1, f2)) < 0.2; }, hint: () => [note([4.4, 1.5], 'f_1 is now bigger', 15)] },
    { test: (q, i) => { const [f1, f2] = dfF(i); return dst(q, addP(f1, mulP(f2, 2))) < 0.2 && dst(addP(f1, mulP(f2, 2)), addP(mulP(f1, 2), f2)) > 0.3; }, hint: () => [note([4.4, 1.5], 'double f_1, not f_2', 15)] },
  ],
});
// f_c ∈ FC means every finger's force sits in its own cone (FC = FC_1 × FC_2 × FC_3)
type AFinger = { face: number; s: number; mu: number; ft: number };
const AF_FN = 0.8, AF_L = 1.4;
const afGeom = (x: AFinger) => { const { p, nn } = facePt(x.face, x.s), tg = perpP(nn); return { p, nn, tg, f: addP(mulP(nn, AF_FN), mulP(tg, x.ft)) }; };
const afSlips = (x: AFinger) => Math.abs(x.ft) > x.mu * AF_FN + 1e-9;
const afLabelAt = (x: AFinger): V2 => { const { p, nn } = afGeom(x); return x.face % 2 ? addP(p, [-nn[0] * 1.45, 0.7]) : addP(p, [1.4, -nn[1] * 0.65]); };
const allowedFc = defineProbe<{ fs: AFinger[] }, number[]>({
  id: 'grasp.grasp-map/allowed-fc', concept: 'grasp.grasp-map', pattern: 'pick-picture', prompt: 'Pick every finger whose force slips.', difficulty: 2,
  generate: (r) => {
    const faces = r.shuffle([3, 1, r.pick([0, 2])]), mus = r.shuffle([0.3, 0.5, 0.8, 1.0]).slice(0, 3);
    const nSlip = r.pick([0, 1, 1, 1, 2, 2]), slipSet = new Set(r.shuffle([0, 1, 2]).slice(0, nSlip));
    const fs = faces.map((face, i): AFinger => {
      const mu = mus[i]!, ratio = slipSet.has(i) ? mu + r.pick([0.35, 0.5, 0.7]) : Math.max(0, mu - r.pick([0.3, 0.45]));
      return { face, s: face % 2 ? r.pick([-0.5, 0, 0.5]) : r.pick([-1, 0, 1]), mu, ft: cl(Math.round(ratio * AF_FN * 20) / 20 * (r() < 0.5 ? -1 : 1)) };
    });
    return { fs };
  },
  scene: ({ fs }) => scene2(VGM, poly(rectPts(BOXW, BOXH), 'given', true, 2.5),
    ...fs.flatMap((x, i) => {
      const { p, nn, f } = afGeom(x), lab = afLabelAt(x);
      return [coneEl(p, nn, x.mu, AF_L), ...finger(p, nn, 'fixed', 0.14, 0.7), arr(p, addP(p, f), 'accent', undefined, 3.5),
        txt(lab, `${i + 1}: μ = ${n(x.mu)}`, 'given', 15)];
    }),
    txt([-4.4, 2.45], 'f_c = (f_1, f_2, f_3)', 'accent', 15)),
  widget: () => ({ k: 'pick', options: ['finger 1', 'finger 2', 'finger 3', 'none slips'].map((t) => textCard(t, 24)) }),
  truth: ({ fs }) => { const t = fs.map((x, i) => (afSlips(x) ? i : -1)).filter((i) => i >= 0); return t.length ? t : [3]; },
  reveal: ({ fs }) => [
    ...fs.flatMap((x) => { const { p, nn, f } = afGeom(x); return afSlips(x) ? [truthPoint(addP(p, f))] : [poly([p, addP(p, mulP(rotP(nn, Math.atan(x.mu) / D), AF_L)), addP(p, mulP(rotP(nn, -Math.atan(x.mu) / D), AF_L))], 'truth', false, 2)]; }),
    truthText([4.4, 2.45], fs.some(afSlips) ? 'f_c ∉ FC' : 'f_c ∈ FC', 20),
  ],
  hints: ({ fs }) => [
    fs.map((x) => { const { p, nn } = afGeom(x); return ring(addP(p, mulP(nn, 0.75)), 0.85); }),
    [note([4.4, 2.45], 'one cone each', 15)],
    [note([4.4, 1.9], '|f_t| ≤ μ f_n', 15), ...fs.flatMap((x) => { const { p, nn } = afGeom(x); return coneEdges(nn, x.mu).map((e) => seg(p, addP(p, mulP(e, AF_L + 0.5)), 'hint', 2, true)); })],
    fs.some(afSlips) ? fs.filter(afSlips).map((x) => { const { p, f } = afGeom(x); return ring(addP(p, f), 0.3); }) : [note([4.4, 1.35], 'all tips inside', 15)],
  ],
  misconceptions: [
    { test: (p, { fs }) => p.some((i) => i < 3 && !afSlips(fs[i]!) && Math.abs(fs[i]!.ft) > Math.min(...fs.map((x) => x.mu)) * AF_FN), hint: () => [note([4.4, -2.3], 'each finger: its own μ', 15)] },
    { test: (p, { fs }) => p.includes(3) && fs.some(afSlips), hint: () => [note([4.4, -2.3], 'check every cone', 15)] },
    { test: (p, { fs }) => p.some((i) => i < 3 && !afSlips(fs[i]!)) && !fs.some(afSlips), hint: () => [note([4.4, -2.3], 'inside the cone: holds', 15)] },
  ],
});
P.push(netMoment, gCols, doubleF1, allowedFc);

// ═════════════ 12. frictionless grasp map: columns (n, p × n) ═════════════
const FW = 3, FH = 2;
const colTau = defineProbe<{ f: number; s: number }, number>({
  id: 'grasp.frictionless-grasp-map/moment-entry', concept: 'grasp.frictionless-grasp-map', pattern: 'set-value', prompt: 'Set the moment entry of this column.', difficulty: 2,
  generate: (r) => { const f = r.int(0, 3); return { f, s: f % 2 === 0 ? r.pick([-1, -0.5, 0.5, 1]) : r.pick([-0.5, 0.5]) }; },
  scene: ({ f, s }) => {
    const { p, nn } = facePt(f, s, FW, FH);
    return scene2([-5.4, -2.2, 5.4, 2.2], grid(0.5, 2), poly(rectPts(FW, FH), 'given', true, 2.5), oFrame([0, 0], 'O', 0.45),
      ...finger(p, nn, 'fixed', 0.13, 0.6), arr(p, addP(p, nn), 'accent', 'n', 3.5), pt(p, 'given', undefined, 5),
      txt([-4.1, 1.8], 'rows: n_x, n_y, τ', 'given', 14), mat([-4.5, 1.45], [[nn[0]], [nn[1]], ['?']], 'accent', 30),
      txt([3.9, 1.8], `at ${vt(p)}`, 'given', 16));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ f, s }) => { const { p, nn } = facePt(f, s, FW, FH); return cl(tauOf(p, nn)); },
  tolerance: 0.13,
  reveal: ({ f, s }) => { const { p, nn } = facePt(f, s, FW, FH), t = tauOf(p, nn); return [...moment([0, 0], t, 'truth', undefined, 0.55), truthText([3.9, 1.2], `p × n = ${n(t)}`, 18)]; },
  hints: ({ f, s }) => {
    const { p, nn } = facePt(f, s, FW, FH);
    return [
      [ring(p, 0.35)],
      [note([3.9, 1.2], 'p × n', 18)],
      [note([3.9, 0.6], 'p_x n_y − p_y n_x', 15)],
      [note([3.9, 0.0], `${par(p[0])}·${par(nn[1])} − ${par(p[1])}·${par(nn[0])}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, { f, s }) => { const { p, nn } = facePt(f, s, FW, FH); return Math.abs(v + tauOf(p, nn)) < 0.13; }, hint: () => [note([3.9, -0.6], 'p × n, not n × p', 15)] },
  ],
});

const SLANT: { pts: V2[]; e: number }[] = [
  { pts: [[-2.5, -1.5], [2.5, -1.5], [1.4, 1.6], [-2.5, 1.0]], e: 1 },
  { pts: [[-2.5, -1.5], [2.5, -1.5], [1.4, 1.6], [-2.5, 1.0]], e: 2 },
  { pts: [[-2.2, -1.6], [1.6, -1.2], [2.4, 1.4], [-2.6, 1.4]], e: 0 },
  { pts: [[-2.2, -1.6], [1.6, -1.2], [2.4, 1.4], [-2.6, 1.4]], e: 1 },
  { pts: [[-1.8, -1.6], [2.4, -1.6], [2.4, 1.2], [-2.6, 1.5]], e: 3 },
];
// O sits so that on every layout the zero-moment spot is well away from the edge's middle and from both start points
const SO: V2 = [0.3, 0];
const slantGeom = (k: number) => {
  const S = SLANT[k]!, a = S.pts[S.e]!, b = S.pts[(S.e + 1) % S.pts.length]!, tg = unitP(subP(b, a));
  const foot = addP(a, mulP(tg, dotP(subP(SO, a), tg)));
  return { S, a, b, tg, nn: inward(a, b), foot };
};
const zeroPushEdge = defineProbe<{ k: number; t0: number }, V2>({
  id: 'grasp.frictionless-grasp-map/zero-moment-spot', concept: 'grasp.frictionless-grasp-map', pattern: 'place-point', prompt: 'Where on the edge is the moment zero?', difficulty: 3,
  generate: (r) => ({ k: r.int(0, SLANT.length - 1), t0: r.pick([0.1, 0.9]) }),
  scene: ({ k }) => {
    const { S, a, b } = slantGeom(k);
    return scene2([-5.4, -2.3, 5.4, 2.3], poly(S.pts, 'given', true, 2.5), seg(a, b, 'accent', 4), oFrame(SO, 'O', 0.45), pt(SO, 'given', undefined, 5),
      txt([-4.2, 1.9], 'no friction', 'given', 15), txt([-4.2, 1.4], 'slide the push', 'accent', 15));
  },
  // the push follows the learner's point (projected onto the edge); no line of action, so the spot is not given away
  live: ({ k }, q) => {
    const { a, b, tg, nn } = slantGeom(k), L = dst(a, b), t = Math.max(0, Math.min(L, dotP(subP(q as V2, a), tg))), c = addP(a, mulP(tg, t));
    return [arr(subP(c, mulP(nn, 0.9)), c, 'fixed', 'push ⟂ edge', 2.5)];
  },
  widget: ({ k, t0 }) => { const { a, b } = slantGeom(k); return { k: 'point', start: clP(lerpP(a, b, t0)), snap: 0.05 }; },
  truth: ({ k }) => clP(slantGeom(k).foot),
  judge: (q, { k }) => { const e = dst(q, slantGeom(k).foot); return { ok: e <= 0.2, err: e }; },
  reveal: ({ k }) => { const { foot, nn } = slantGeom(k); return [seg(subP(foot, mulP(nn, 0.8)), SO, 'truth', 2.5), truthPoint(foot, 'τ = 0')]; },
  hints: ({ k }) => {
    const { a, b, nn, foot } = slantGeom(k);
    return [
      [ring(SO, 0.35)],
      [note([-4.2, 0.8], 'aim at O', 15)],
      [seg(SO, addP(SO, mulP(nn, -3.5)), 'hint', 2, true)],
      [{ k: 'segment', a: lerpP(a, b, Math.max(0, dotP(subP(foot, a), unitP(subP(b, a))) / dst(a, b) - 0.15)), b: lerpP(a, b, Math.min(1, dotP(subP(foot, a), unitP(subP(b, a))) / dst(a, b) + 0.15)), role: 'hint', width: 7 }],
    ];
  },
  misconceptions: [
    { test: (q, { k }) => { const { a, b } = slantGeom(k); return dst(q, lerpP(a, b, 0.5)) < 0.2 && dst(lerpP(a, b, 0.5), slantGeom(k).foot) > 0.4; }, hint: () => [note([-4.2, -1.9], 'not the middle: aim at O', 15)] },
  ],
});

// the violet push and two grey pushes share a face (same n), so only the τ entry tells their columns apart
const MC_S = [[-1.2, -0.6, 0.6, 1.2], [-0.8, -0.4, 0.4, 0.8]];
const PUSHES4 = (r: Rng) => {
  for (;;) {
    const f = r.int(0, 3), S = MC_S[f % 2]!, s = r.pick(S), s2 = r.pick([0, ...S].filter((x) => Math.abs(Math.abs(x) - Math.abs(s)) > 1e-9));
    const g = (f + 2) % 4, s3 = r.pick([0, ...MC_S[g % 2]!]);
    const ps = ([[f, s], [f, -s], [f, s2], [g, s3]] as [number, number][]).map(([ff, ss]) => { const { p, nn } = facePt(ff, ss, FW, FH); return { p, nn, c: [nn[0], nn[1], cl(tauOf(p, nn))] as W3 }; });
    if (new Set(ps.map((q) => q.c.join())).size === 4) return ps;
  }
};
const matchCol = defineProbe<{ ps: { p: V2; nn: V2; c: W3 }[]; order: number[] }, number>({
  id: 'grasp.frictionless-grasp-map/match-column', concept: 'grasp.frictionless-grasp-map', pattern: 'pick-picture', prompt: 'Which column belongs to the violet push?', difficulty: 2,
  // ps[0] is the violet push; ps[1] mirrors it on the same face, ps[2] sits elsewhere on that face, ps[3] is on the opposite face
  generate: (r) => ({ ps: PUSHES4(r), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ ps }) => scene2([-4.6, -1.9, 4.6, 1.9], poly(rectPts(FW, FH), 'given', true, 2.5), oFrame([0, 0], 'O', 0.4),
    ...ps.flatMap((q, i) => [arr(subP(q.p, mulP(q.nn, 0.9)), q.p, i === 0 ? 'accent' : 'fixed', undefined, i === 0 ? 4 : 2)]),
    txt([-3.6, 1.5], 'rows: n_x, n_y, τ', 'given', 14)),
  widget: ({ ps, order }) => ({ k: 'choice', options: order.map((i) => card([-1.6, -1.2, 1.6, 1.2], mat([-0.45, 0.95], ps[i]!.c.map((x) => [x]), 'given', 26))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ ps }) => { const q = ps[0]!, foot = mulP(q.nn, dotP(q.p, q.nn)); return [truthArrow(subP(q.p, mulP(q.nn, 0.9)), q.p), seg([0, 0], subP(q.p, foot), 'truth', 2.5), ...moment([0, 0], q.c[2], 'truth', `τ = ${n(q.c[2])}`, 0.5)]; },
  hints: ({ ps }) => {
    const q = ps[0]!, lev = subP(q.p, mulP(q.nn, dotP(q.p, q.nn)));  // foot of the perpendicular from O to the line of action
    return [
      [ring(q.p, 0.35)],
      [seg(subP(q.p, mulP(q.nn, 1.5)), addP(q.p, mulP(q.nn, 3)), 'hint', 1.5, true), note([3.6, 1.5], 'three share n', 15)],
      [seg([0, 0], lev, 'hint', 3), mark(lev), note([3.6, 0.9], `lever ${n(lenP(lev))}`, 15)],
      [...(q.c[2] === 0 ? [note([3.6, 0.3], 'through O: τ = 0', 15)] : [...moment([0, 0], q.c[2], 'hint', undefined, 0.5), note([3.6, 0.3], q.c[2] > 0 ? 'turns CCW: +' : 'turns CW: −', 15)])],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([3.6, -0.4], 'check the turning sense', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([3.6, -0.4], 'same n, check τ size', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([3.6, -0.4], 'n points the other way', 15)] },
  ],
});
// in space the moment entry of a smooth push is the vector p × n (three numbers), not one signed number
const M3_HALF: W3 = [1.5, 1, 0.75];
type M3I = { face: number; a: number; b: number };
/** Contact on face (0 +x, 1 −x, 2 +y, 3 −y, 4 +z, 5 −z) at in-face coordinates (a, b); n is the inward normal. */
const m3Geom = ({ face, a, b }: M3I): { p: W3; nn: W3 } => {
  const ax = face >> 1, sg = face % 2 ? -1 : 1, p: W3 = [0, 0, 0], nn: W3 = [0, 0, 0], [i, j] = ax === 0 ? [1, 2] : ax === 1 ? [0, 2] : [0, 1];
  p[ax] = sg * M3_HALF[ax]!; p[i!] = a; p[j!] = b; nn[ax] = -sg;
  return { p, nn };
};
const moment3d = defineProbe<M3I, V3>({
  id: 'grasp.frictionless-grasp-map/moment-3d', concept: 'grasp.frictionless-grasp-map', pattern: 'place-point', prompt: 'Place the tip of the moment p × n.', difficulty: 3,
  generate: (r) => { for (;;) { const i: M3I = { face: r.int(0, 5), a: r.pick([-1, -0.5, 0.5, 1]), b: r.pick([-0.5, 0.5]) }; const { p } = m3Geom(i), ax = i.face >> 1, [ii, jj] = ax === 0 ? [1, 2] : ax === 1 ? [0, 2] : [0, 1]; if (Math.abs(p[ii!]!) < M3_HALF[ii!]! && Math.abs(p[jj!]!) < M3_HALF[jj!]!) return i; } },
  scene: (i) => {
    const { p, nn } = m3Geom(i), tail: W3 = [p[0] - nn[0] * 1.1, p[1] - nn[1] * 1.1, p[2] - nn[2] * 1.1];
    return scene3([
      { k: 'box3', g: homog(rotZ(0), [0, 0, 0]), half: M3_HALF, role: 'given', opacity: 0.18 },
      { k: 'arrow3', from: [0, 0, 0], to: [2.4, 0, 0], role: 'x', label: 'x' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 2.2, 0], role: 'y', label: 'y' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 0, 2.0], role: 'z', label: 'z' },
      { k: 'point3', at: [0, 0, 0], role: 'given', size: 0.06, label: 'O' },
      { k: 'arrow3', from: tail, to: p, role: 'accent', width: 4, label: `n ${vt3(nn)}` }, { k: 'point3', at: p, role: 'accent', size: 0.07 },
      { k: 'text3', at: [p[0] + 0.25, p[1] + 0.25, p[2] + 0.35], text: `p = ${vt3(p)}`, role: 'given' },
    ], { distance: 9, target: [0, 0, 0.2] });
  },
  widget: () => ({ k: 'point3', start: [0, 0, 1.6], snap: 0.25 }),
  truth: (i) => { const { p, nn } = m3Geom(i); return v3(cross3(p, nn).map(cl)); },
  tolerance: 0.25,
  reveal: (i) => { const { p, nn } = m3Geom(i), m = cross3(p, nn); return [{ k: 'arrow3', from: [0, 0, 0], to: m, role: 'truth', width: 4, label: `p × n ${vt3(m)}` }, { k: 'arrow3', from: [0, 0, 0], to: p, role: 'fixed', width: 2 }]; },
  hints: (i) => {
    const { p, nn } = m3Geom(i), m = cross3(p, nn), k = [0, 1, 2].find((j) => Math.abs(m[j]!) > 1e-9)!;
    return [
      [ring3(p, 0.3)],
      [{ k: 'arrow3', from: [0, 0, 0], to: p, role: 'hint', width: 3 }, { k: 'text3', at: [p[0] * 0.5, p[1] * 0.5, p[2] * 0.5 - 0.3], text: 'O to p', role: 'hint' }],
      [note3([0, 0, -1.6], '⟂ to p and n')],
      [note3([0, 0, -2.1], `${'xyz'[k]} part: ${n(m[k]!)}`)],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const { p, nn } = m3Geom(i), m = cross3(p, nn); return Math.hypot(q[0] + m[0], q[1] + m[1], q[2] + m[2]) < 0.25; }, hint: () => [note3([0, 0, -1.6], 'p × n, not n × p')] },
  ],
});
P.push(colTau, zeroPushEdge, matchCol, moment3d);

// ═════════════ 13. pinching a box with soft fingers ═════════════
// front view: y right, z up, x out of the screen; fingers at y = ±r squeeze along y
const pinchFront = defineProbe<{ r: number; a: number; b: number }, number>({
  id: 'grasp.soft-finger-box/net-moment', concept: 'grasp.soft-finger-box', pattern: 'set-value', prompt: 'Set the net moment about x.', difficulty: 3,
  generate: (r) => { const a = r.pick([-1, -0.5, 0.5, 1, 1.5]); let b = 0; do b = r.pick([-1, -0.5, 0.5, 1, 1.5]); while (b === a); return { r: r.pick([1, 1.5]), a, b }; },
  scene: ({ r, a, b }) => scene2([-5.4, -2.6, 5.4, 2.6], poly(rectPts(2 * r, 2.4), 'given', true, 2.5),
    { k: 'arrow', from: [0, 0], to: [0.8, 0], role: 'y', width: 2.5, label: 'y' }, { k: 'arrow', from: [0, 0], to: [0, 0.8], role: 'z', width: 2.5, label: 'z' }, txt([-0.3, -0.3], 'x ⊙', 'given', 14),
    ...finger([r, 0], [-1, 0], 'fixed', 0.2, 1.0), ...finger([-r, 0], [1, 0], 'fixed', 0.2, 1.0),
    arr([r + 0.25, 0], [r + 0.25, a], 'accent', `${n(a)}`, 3.5), arr([-r - 0.25, 0], [-r - 0.25, b], 'accent', `${n(b)}`, 3.5),
    txt([r + 0.6, -1.4], 'finger 1', 'given', 14), txt([-r - 0.6, -1.4], 'finger 2', 'given', 14), txt([-4.2, 2.2], 'plus a squeeze', 'fixed', 14), txt([4.2, 2.2], `r = ${n(r)}`, 'given', 18)),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ r, a, b }) => cl(r * (a - b)),
  tolerance: 0.13,
  reveal: ({ r, a, b }) => [...moment([0, 0], r * (a - b), 'truth', undefined, 0.6), truthText([4.2, 1.5], `τ_x = ${n(r * (a - b))}`, 20)],
  hints: ({ r, a, b }) => [
    [ring([0, 0], 0.4)],
    [note([-4.2, 1.6], 'squeeze: no moment', 15)],
    [...moment([r, 0], r * a, 'hint', undefined, 0.35), ...moment([-r, 0], -r * b, 'hint', undefined, 0.35)],
    [note([4.2, 0.9], `finger 1: ${n(r * a)}`, 15)],
  ],
  misconceptions: [
    { test: (v, { r, a, b }) => Math.abs(v - r * (a + b)) < 0.13 && Math.abs(r * (a + b) - r * (a - b)) > 0.2, hint: () => [note([4.2, 0.3], 'opposite sides, opposite signs', 15)] },
    { test: (v, { r, a, b }) => Math.abs(v - (a + b)) < 0.13 && Math.abs(a + b - r * (a - b)) > 0.2, hint: () => [note([4.2, 0.3], 'moment = lever × force', 15)] },
  ],
});

/** Oblique cuboid wireframe (x toward the viewer). */
const cuboid = (hx: number, hy: number, hz: number, c: V2 = [0, 0], s = 1): El2[] => {
  const P3 = (x: number, y: number, z: number) => ob(x * s, y * s, z * s, c);
  const corners = (x: number) => [P3(x, -hy, -hz), P3(x, hy, -hz), P3(x, hy, hz), P3(x, -hy, hz)];
  const back = corners(-hx), front = corners(hx);
  return [poly(back, 'given', false, 1), ...back.map((q, i) => seg(q, front[i]!, 'given', 1.2)), poly(front, 'given', true, 2)];
};
const pinchPic = (kind: number | null, c: V2 = [0, 0], s = 1, hy = 1.2): El2[] => {
  const P3 = (x: number, y: number, z: number) => ob(x * s, y * s, z * s, c);
  const els: El2[] = [...cuboid(0.8, hy, 0.8, c, s)];
  for (const sy of [1, -1]) els.push(seg(P3(0, sy * (hy + 0.2), 0), P3(0, sy * (hy + 1.0), 0), 'fixed', 9), circ(P3(0, sy * (hy + 0.12), 0), 0.13 * s, 'fixed', true));
  const twist = (yc: number, sig: number): El2[] => {
    const pts = Array.from({ length: 18 }, (_, i): V2 => { const th = 0.6 - sig * (i / 17) * 1.6 * PI; return P3(0.55 * Math.cos(th), yc, 0.55 * Math.sin(th)); });
    return [{ k: 'polyline', pts: pts.slice(0, -1), role: 'accent', width: 2.5 }, { k: 'arrow', from: pts[pts.length - 2]!, to: pts[pts.length - 1]!, role: 'accent', width: 2.5 }];
  };
  const up = (yc: number, d: number): El2 => arr(P3(0, yc, 0.15 * d), P3(0, yc, 1.2 * d), 'accent', undefined, 3);
  if (kind === 0) els.push(...twist(hy + 0.1, 1), ...twist(-hy - 0.1, 1));
  if (kind === 1) els.push(...twist(hy + 0.1, 1), ...twist(-hy - 0.1, -1));
  if (kind === 2) els.push(up(hy + 0.1, 1), up(-hy - 0.1, 1));
  if (kind === 3) els.push(up(hy + 0.1, 1), up(-hy - 0.1, -1));
  return els;
};
const PINCH_CAP = ['twist, same way', 'twist, opposite', 'both push up', 'up and down'];
const pinchPure = defineProbe<{ order: number[] }, number>({
  id: 'grasp.soft-finger-box/pure-twist', concept: 'grasp.soft-finger-box', pattern: 'pick-picture', prompt: 'Which gives a pure twist here?', difficulty: 3,
  generate: (r) => ({ order: r.shuffle([0, 1, 2, 3]) }),
  scene: () => scene2([-5, -1.9, 5, 1.9], ...pinchPic(null), seg(ob(0, -3.2, 0), ob(0, 3.2, 0), 'accent', 1.8, true), txt(addP(ob(0, 3.2, 0), [0.2, 0.35]), 'pinch line', 'accent', 14),
    txt([-3.6, 1.5], 'soft fingers', 'given', 16), txt([3.7, 1.5], 'goal: pure moment', 'given', 15), txt([3.7, 1.05], 'no net force', 'given', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => card([-3.4, -1.9, 3.4, 1.9], ...pinchPic(k, [0, 0.1], 0.85), txt([0, -1.7], PINCH_CAP[k]!, 'given', 14))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: () => [...pinchPic(0).slice(-4).map((e) => ({ ...e, role: 'truth' as Role })), truthText([0, -1.6], 'twists add up', 18)],
  hints: () => [
    [ring(ob(0, 1.3, 0), 0.4), ring(ob(0, -1.3, 0), 0.4)],
    [note([-3.6, 1.0], 'pushes make force', 15)],
    [note([-3.6, 0.5], 'pads can twist', 15)],
    [note([-3.6, 0.0], 'twists must add', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([3.7, -1.4], 'opposite twists cancel out', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([3.7, -1.4], 'that turns about x', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([3.7, -1.4], 'that lifts the box', 15)] },
  ],
});

// top view: x right, y up; fingers at (0, ±r) squeeze along y and push along x
const TOP_CAP = ['turns CCW', 'turns CW', 'slides', 'stays still'];
const topCard = (k: number, dir: number): Scene2 => card([-2, -1.4, 2, 1.6], poly(rectPts(2, 1.6, [0, 0.2]), 'given', true, 2),
  ...(k === 0 ? curl([0, 0.2], 0.5, -60, 200, 'accent') : k === 1 ? curl([0, 0.2], 0.5, 240, -20, 'accent') : k === 2 ? [arr([-0.7 * dir, 0.2], [0.9 * dir, 0.2], 'accent', undefined, 3.5)] : [pt([0, 0.2], 'accent', undefined, 7)]),
  txt([0, -1.2], TOP_CAP[k]!, 'given', 14));
const pinchTop = defineProbe<{ s1: number; s2: number; order: number[] }, number>({
  id: 'grasp.soft-finger-box/push-pair', concept: 'grasp.soft-finger-box', pattern: 'pick-picture', prompt: 'What does the box tend to do?', difficulty: 2,
  generate: (r) => { const s1 = r.sign(), s2 = r() < 0.7 ? -s1 : s1; return { s1, s2, order: r.shuffle([0, 1, 2, 3]) }; },
  scene: ({ s1, s2 }) => scene2([-4.8, -2.3, 4.8, 2.3], poly(rectPts(2.6, 2.2), 'given', true, 2.5), oFrame([0, 0], 'O', 0.4),
    ...finger([0, 1.1], [0, -1], 'fixed', 0.16, 0.8), ...finger([0, -1.1], [0, 1], 'fixed', 0.16, 0.8),
    arr([0.08 * s1, 0.85], [1.2 * s1, 0.85], 'accent', 'f_1', 3.5), arr([0.08 * s2, -0.85], [1.2 * s2, -0.85], 'accent', 'f_2', 3.5),
    txt([-3.6, 1.9], 'top view', 'given', 15), txt([-3.6, 1.4], 'plus a squeeze', 'fixed', 14)),
  widget: ({ s1, order }) => ({ k: 'choice', options: order.map((k) => topCard(k, s1)) }),
  truth: ({ s1, s2, order }) => order.indexOf(s1 === s2 ? 2 : s1 > 0 ? 1 : 0),
  reveal: ({ s1, s2 }) => (s1 === s2 ? [truthArrow([-0.9 * s1, 0], [1.2 * s1, 0], 'slides')] : [...moment([0, 0], -s1, 'truth', s1 > 0 ? 'CW' : 'CCW', 0.6)]),
  hints: ({ s1, s2 }) => [
    [ring([0.6 * s1, 0.85], 0.45), ring([0.6 * s2, -0.85], 0.45)],
    [note([3.6, 1.9], 'squeeze cancels', 15)],
    [note([3.6, 1.4], s1 === s2 ? 'same way: add' : 'opposite: a couple', 15)],
    [note([3.6, 0.9], `top push: ${s1 > 0 ? 'CW' : 'CCW'}`, 15)],
  ],
  misconceptions: [
    { test: (p, { s1, s2, order }) => s1 !== s2 && order[p] === 3, hint: () => [note([3.6, -1.6], 'forces cancel, moments don’t', 15)] },
    { test: (p, { s1, s2, order }) => s1 !== s2 && order[p] === (s1 > 0 ? 0 : 1), hint: () => [note([3.6, -1.6], 'check the turning sense', 15)] },
  ],
});
P.push(pinchFront, pinchPure, pinchTop);

// ═════════════ 14. planar grasp map ═════════════
const planarTau = defineProbe<{ p: V2; f: V2 }, number>({
  id: 'grasp.planar-grasp-map/moment', concept: 'grasp.planar-grasp-map', pattern: 'set-value', prompt: 'Set the moment τ about O.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const fc = r.int(0, 3), s = fc % 2 === 0 ? r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]) : r.pick([-1, -0.5, 0.5, 1]);
      const { p, nn } = facePt(fc, s, 4, 2);
      const f: V2 = clP(addP(mulP(nn, r.pick([1, 2])), mulP(perpP(nn), r.pick([-1, 0, 1]))));
      if (Math.abs(tauOf(p, f)) > 0.4) return { p, f };
    }
  },
  scene: ({ p, f }) => scene2([-5.6, -2.6, 5.6, 2.6], grid(0.5, 2), poly(rectPts(4, 2), 'given', true, 2.5), oFrame([0, 0], 'O', 0.45),
    arr(subP(p, f), p, 'accent', 'f', 3.5), pt(p, 'given', undefined, 5),
    txt([-4.3, 2.2], `f = ${vt(f)}`, 'accent', 18), txt([-4.3, 1.7], `at ${vt(p)}`, 'accent', 18)),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ p, f }) => cl(tauOf(p, f)),
  tolerance: 0.25,
  reveal: ({ p, f }) => [...moment([0, 0], tauOf(p, f), 'truth', undefined, 0.6), truthText([4.3, 2.2], `τ = ${n(tauOf(p, f))}`, 22)],
  hints: ({ p, f }) => [
    [box([-4.3, 1.95], 2.6, 1.1)],
    [note([4.3, 2.2], 'τ = p_x f_y − p_y f_x', 15)],
    [seg(subP(p, mulP(f, 2)), addP(p, mulP(f, 2)), 'hint', 1.5, true), note([4.3, 1.6], 'line of action', 15)],
    [note([4.3, 1.0], `p_x f_y = ${n(p[0] * f[1])}`, 15)],
  ],
  misconceptions: [
    { test: (v, { p, f }) => Math.abs(v + tauOf(p, f)) < 0.25, hint: () => [note([4.3, 0.4], 'sign: p × f', 15)] },
    { test: (v, { p, f }) => Math.abs(v - p[0] * f[1]) < 0.25 && Math.abs(p[1] * f[0]) > 0.3, hint: () => [note([4.3, 0.4], 'subtract p_y f_x', 15)] },
  ],
});

const cornerCol = defineProbe<{ W: number; H: number; cx: number; cy: number; order: number[] }, number>({
  id: 'grasp.planar-grasp-map/corner-column', concept: 'grasp.planar-grasp-map', pattern: 'pick-picture', prompt: 'Which column is this corner push?', difficulty: 2,
  generate: (r) => ({ W: r.pick([3, 4]), H: r.pick([2, 2.4]), cx: r.sign(), cy: r.sign(), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ W, H, cx, cy }) => {
    const p: V2 = [(cx * W) / 2, (cy * H) / 2], fx = -cx;
    return scene2([-4.8, -1.9, 4.8, 1.9], grid(0.5, 2), poly(rectPts(W, H), 'given', true, 2.5), oFrame([0, 0], 'O', 0.4),
      ...finger(p, [fx, 0], 'fixed', 0.14, 0.7), arr([p[0] - fx * 1.1, p[1] + cy * 0.35], [p[0] - fx * 0.1, p[1] + cy * 0.35], 'accent', `push ${fx > 0 ? '+x' : '−x'}`, 3.5), txt([-3.7, 1.5], 'rows: f_x, f_y, τ', 'given', 14));
  },
  widget: ({ W, H, cx, cy, order }) => {
    const fx = -cx, px = (cx * W) / 2, py = (cy * H) / 2;
    const cols: number[][] = [[fx, 0, -py * fx], [fx, 0, py * fx], [fx, 0, px * fx], [0, fx, px * fx]];
    return { k: 'choice', options: order.map((k) => card([-1.6, -1.2, 1.6, 1.2], mat([-0.45, 0.95], cols[k]!.map((x) => [cl(x)]), 'given', 26))) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ cx, cy, W, H }) => [...moment([0, 0], -((cy * H) / 2) * -cx, 'truth', undefined, 0.5), truthText([3.7, 1.5], `τ = ${n(-((cy * H) / 2) * -cx)}`, 18)],
  hints: ({ W, H, cx, cy }) => {
    const p: V2 = [(cx * W) / 2, (cy * H) / 2];
    return [
      [ring(p, 0.35)],
      [note([3.7, 1.5], `p = ${vt(p)}`, 15)],
      [seg([-2.6, p[1]], [2.6, p[1]], 'hint', 1.5, true), note([3.7, 0.9], 'lever: |p_y|', 15)],
      [note([3.7, 0.3], 'τ = −p_y f_x', 15)],
    ];
  },
  misconceptions: [
    { test: (k, { order }) => order[k] === 1, hint: () => [note([3.7, -0.4], 'flip the τ sign', 15)] },
    { test: (k, { order }) => order[k] === 2, hint: () => [note([3.7, -0.4], 'a push along x: lever p_y', 15)] },
  ],
});

const sideSketch = defineProbe<{ fx: number; fy: number; side: number }, number[]>({
  id: 'grasp.planar-grasp-map/moment-along-side', concept: 'grasp.planar-grasp-map', pattern: 'sketch-curve', prompt: 'Sketch τ as the contact slides.', difficulty: 3,
  generate: (r) => ({ fx: r.pick([1, 1.5]), fy: r.pick([-1, -0.5, 0.5, 1]), side: r.sign() }),
  scene: ({ fx, fy, side }) => {
    const a = 2 * side, f: V2 = [-side * fx, fy], c: V2 = [-6.6, 0], k = 0.8, P2 = (q: V2): V2 => addP(c, mulP(q, k)), mid: V2 = [a, 0];
    return scene2([-9.6, -3.4, 3.4, 3.4],
      poly(rectPts(4, 2.4).map(P2), 'given', true, 2), { k: 'frame', pose: { t: 0, x: c[0], y: c[1] }, len: 0.4, role: 'given', label: 'O' },
      seg(P2([a, -1.2]), P2([a, 1.2]), 'accent', 4), arr(P2(subP(mid, mulP(f, 0.9))), P2(mid), 'accent', 'f', 3),
      { k: 'arrow', from: P2([a - side * 0.4, -0.6]), to: P2([a - side * 0.4, 0.9]), role: 'fixed', width: 1.5 }, txt(P2([a - side * 0.75, 0.9]), '+s', 'fixed', 14),
      txt([-6.6, 2.2], `f = ${vt(f)}`, 'accent', 18),
      ...axes2(-2.6, 2.8, -3.2, 3.2, 's', 'τ'), ...ticks([[-2.4, '−1.2'], [-1.2, '−0.6'], [1.2, '0.6'], [2.4, '1.2']]), ...yticks([[-3, '−3'], [-2, '−2'], [-1, '−1'], [1, '1'], [2, '2'], [3, '3']]),
      txt([-6.6, 2.8], `side x = ${a}`, 'given', 15));
  },
  widget: () => ({ k: 'sketch', from: -2.4, to: 2.4, samples: 25, yMin: -3.2, yMax: 3.2 }),
  truth: ({ fx, fy, side }) => samples((x) => tauOf([2 * side, x / 2], [-side * fx, fy]), -2.4, 2.4, 25),
  reveal: ({ fx, fy, side }) => [{ k: 'curve', f: (x) => tauOf([2 * side, x / 2], [-side * fx, fy]), from: -2.4, to: 2.4, role: 'truth', width: 3 }],
  hints: ({ fx, fy, side }) => {
    const t0 = tauOf([2 * side, 0], [-side * fx, fy]);
    return [
      [ring([0, t0], 0.3)],
      [note([-6.6, -2.6], 'τ = p_x f_y − s f_x', 15)],
      [mark([0, t0], `s = 0: ${n(t0)}`)],
      [note([-6.6, -3.0], `slope = −f_x = ${n(side * fx)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { fx, fy, side }) => Math.abs(p[12]!) < 0.3 && Math.abs(tauOf([2 * side, 0], [-side * fx, fy])) > 0.8, hint: () => [note([-6.6, -2.1], 'at s = 0: p_x f_y', 15)] },
  ],
});
P.push(planarTau, cornerCol, sideSketch);

// ═════════════ 15. force-closure ═════════════
// A W×H block held by one or two fingers on the side faces (left at height y1, right at y2), friction μ (0 = smooth).
// Each finger gives its normal push (smooth) or its two cone-edge pushes; a disturbance is cancelled when −w is a
// nonnegative mix of those columns.
type Pinch = { two: boolean; left: boolean; mu: number; y1: number; y2: number };
const QW = 3.2, QH = 2;
const pinchContacts = (g: Pinch): { p: V2; nn: V2 }[] => [
  ...(g.two || g.left ? [{ p: [-QW / 2, g.y1] as V2, nn: [1, 0] as V2 }] : []),
  ...(g.two || !g.left ? [{ p: [QW / 2, g.y2] as V2, nn: [-1, 0] as V2 }] : []),
];
const pinchDirs = (g: Pinch, nn: V2): V2[] => (g.mu === 0 ? [nn] : [addP(nn, mulP(perpP(nn), g.mu)), subP(nn, mulP(perpP(nn), g.mu))]);
const pinchCols = (g: Pinch): W3[] => pinchContacts(g).flatMap((c) => pinchDirs(g, c.nn).map((d) => col3(c.p, d)));
const DISTS = ['push left', 'push right', 'push up', 'CCW twist', 'CW twist'];
const DIST_W: W3[] = [[-1, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, -1]];
const canResist = (g: Pinch, d: number) => { const w = DIST_W[d]!; return inCone3([-w[0], -w[1], -w[2]], pinchCols(g)); };
const pinchBlock = (g: Pinch, c: V2 = [0, 0], s = 1): El2[] => {
  const els: El2[] = [poly(rectPts(QW * s, QH * s, c), 'given', true, 2.5)];
  for (const q of pinchContacts(g)) {
    const at = addP(c, mulP(q.p, s));
    if (g.mu > 0) els.push(coneEl(at, q.nn, g.mu, 1.0 * s));
    els.push(...finger(at, q.nn, 'fixed', 0.17 * s, 0.9 * s));
  }
  return els;
};
const distCard = (d: number): Scene2 => card([-2, -1.5, 2, 1.4], poly(rectPts(2, 1.4, [0, 0.1]), 'fixed', true, 1.2), pt([0, 0.1], 'given', undefined, 4),
  ...(d === 0 ? [arr([0.6, 0.1], [-0.7, 0.1], 'accent', undefined, 3.5)] : d === 1 ? [arr([-0.6, 0.1], [0.7, 0.1], 'accent', undefined, 3.5)] : d === 2 ? [arr([0, -0.4], [0, 0.75], 'accent', undefined, 3.5)]
    : moment([0, 0.1], d === 3 ? 1 : -1, 'accent', undefined, 0.45)),
  txt([0, -1.25], DISTS[d]!, 'given', 14));
const fcDisturb = defineProbe<Pinch, number[]>({
  id: 'grasp.force-closure/which-disturbances', concept: 'grasp.force-closure', pattern: 'pick-picture', prompt: 'Which disturbances can this grasp cancel?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const two = r() < 0.75, mu = r.pick([0, 0, 0.2, 0.6]), Y = [-0.5, 0, 0.5];
      const g: Pinch = two ? { two, left: true, mu, y1: r.pick(Y), y2: r.pick(Y) } : { two, left: r() < 0.5, mu, y1: 0, y2: 0 };
      const k = [0, 1, 2, 3, 4].filter((d) => canResist(g, d)).length;
      if (k >= 1 && (k < 5 || r() < 0.35)) return g;
    }
  },
  scene: (g) => scene2([-5, -2.1, 5, 2.1], ...pinchBlock(g), oFrame([0, 0], 'O', 0.4), txt([-3.9, 1.7], g.mu === 0 ? 'no friction' : 'with friction', 'given', 18), txt([3.9, 1.7], `μ = ${n(g.mu)}`, 'given', 18)),
  widget: () => ({ k: 'pick', options: [0, 1, 2, 3, 4].map(distCard) }),
  truth: (g) => [0, 1, 2, 3, 4].filter((d) => canResist(g, d)),
  reveal: (g) => {
    const cs = pinchContacts(g), all = [0, 1, 2, 3, 4].every((d) => canResist(g, d));
    return [...cs.flatMap((c) => pinchDirs(g, c.nn).map((d) => truthArrow(c.p, addP(c.p, mulP(unitP(d), 1.1))))),
      ...(cs.length === 2 ? [seg(cs[0]!.p, cs[1]!.p, 'truth', 1.5, true)] : []), truthText([0, -1.75], all ? 'force-closure' : 'not force-closure', 16)];
  },
  hints: (g) => {
    const cs = pinchContacts(g);
    return [
      cs.map((c) => ring(c.p, 0.45)),
      [note([-3.9, 1.1], 'allowed forces?', 15), ...cs.flatMap((c) => pinchDirs(g, c.nn).map((d) => arr(c.p, addP(c.p, mulP(unitP(d), 0.9)), 'hint', undefined, 2.5)))],
      g.mu > 0 && g.two ? [seg(cs[0]!.p, cs[1]!.p, 'hint', 1.5, true), note([-3.9, 0.5], 'join the contacts', 15)]
        : [note([-3.9, 0.5], g.two ? 'normals only' : 'it can’t pull', 15)],
      [note([-3.9, -0.1], g.mu > 0 && g.two ? 'line inside cones?' : !g.two ? 'only pushes away' : g.y1 === g.y2 ? (g.y1 === 0 ? 'one line through O' : 'line misses O') : 'offset pair twists', 15)],
    ];
  },
  misconceptions: [
    { test: (p, g) => g.mu === 0 && p.includes(2), hint: () => [note([3.9, -1.4], 'smooth: no sideways force', 15)] },
    { test: (p, g) => !g.two && p.includes(g.left ? 1 : 0), hint: () => [note([3.9, -1.4], 'a finger can’t pull', 15)] },
    { test: (p, g) => g.mu === 0 && g.two && g.y1 === g.y2 && g.y1 === 0 && (p.includes(3) || p.includes(4)), hint: () => [note([3.9, -1.4], 'pushes through O: no twist', 15)] },
    { test: (p, g) => g.two && (p.includes(0) || p.includes(1)) && !canResist(g, 0) && !canResist(g, 1), hint: () => [note([3.9, -1.4], 'any squeeze also twists it', 15)] },
    { test: (p, g) => [0, 1, 2, 3, 4].every((d) => canResist(g, d)) && p.length < 5, hint: () => [note([3.9, -1.4], 'friction adds sideways force', 15)] },
  ],
});

// three smooth fingers on a disk: place finger 3 so every push (force) is resisted
const R_D = 1.8;
const diskFinger = (th: number, role: Role = 'fixed'): El2[] => finger(mulP(u(th), R_D), mulP(u(th), -1), role, 0.18, 0.7);
const third = defineProbe<{ a1: number; a2: number }, number>({
  id: 'grasp.force-closure/third-finger', concept: 'grasp.force-closure', pattern: 'set-angle', prompt: 'Place finger 3 so every force is resisted.', difficulty: 3,
  generate: (r) => { const a1 = r.int(0, 23) * 15, sep = r.pick([60, 75, 90]); return { a1, a2: a1 + r.sign() * sep }; },
  scene: ({ a1, a2 }) => scene2([-6.2, -3.1, 6.2, 3.1], circ([0, 0], R_D, 'given', true), pt([0, 0], 'given', 'O', 5), ...diskFinger(a1), ...diskFinger(a2),
    arr(mulP(u(a1), R_D + 0.05), mulP(u(a1), R_D - 0.75), 'accent', undefined, 3), arr(mulP(u(a2), R_D + 0.05), mulP(u(a2), R_D - 0.75), 'accent', undefined, 3),
    txt([-4.8, 2.6], 'smooth fingers', 'given', 16), txt([4.8, 2.6], 'pushes only', 'given', 16)),
  widget: ({ a1, a2 }) => ({ k: 'angle', center: [0, 0], radius: R_D, start: ((a1 + a2) / 2) * D, snap: D }),
  truth: ({ a1, a2 }) => (((a1 + a2) / 2 + 180) * D),
  live: (_i, p) => (typeof p === 'number' ? [...diskFinger(p / D, 'fixed'), arr(mulP(u(p / D), R_D + 0.05), mulP(u(p / D), R_D - 0.75), 'accent', 'finger 3', 3)] : []),
  judge: (p, { a1, a2 }) => {
    const th = (p as number) / D, ok = posSpan2([u(a1 + 180), u(a2 + 180), u(th + 180)], 4);
    return { ok, err: angleDiff(p as number, ((a1 + a2) / 2 + 180) * D) };
  },
  // every push still passes through O, so a pure twist escapes: this grasp resists all forces but is not force-closure
  reveal: ({ a1, a2 }) => [{ k: 'arc', c: [0, 0], r: R_D + 0.35, a0: Math.min(a1, a2) * D + PI, a1: Math.max(a1, a2) * D + PI, role: 'truth', label: 'any here' }, truthPoint(mulP(u((a1 + a2) / 2 + 180), R_D)),
    ...moment([0, 0], 1, 'truth', undefined, 0.75), truthText([4.6, -2.0], 'twist: still free', 16), truthText([4.6, -2.55], 'not force-closure', 14)],
  hints: ({ a1, a2 }) => [
    [ring(mulP(u(a1), R_D - 0.5), 0.4), ring(mulP(u(a2), R_D - 0.5), 0.4)],
    [note([-4.8, 2.0], 'pushes must surround', 15)],
    [seg(mulP(u(a1), R_D), mulP(u(a1 + 180), R_D), 'hint', 1.5, true), seg(mulP(u(a2), R_D), mulP(u(a2 + 180), R_D), 'hint', 1.5, true)],
    [note([-4.8, 1.4], 'opposite both fingers', 15)],
  ],
  misconceptions: [
    { test: (p, { a1, a2 }) => angleDiff(p as number, ((a1 + a2) / 2) * D) < 50 * D, hint: () => [note([4.8, -2.6], 'that side is covered', 15)] },
  ],
});

// which net forces have zero moment? kinds: 0 wedge (two adjacent smooth pushes), 1 line (opposite smooth), 2 half plane (three smooth), 3 whole plane (friction pinch)
const ZM_CAP = ['a wedge', 'a line', 'half plane', 'whole plane'];
const zmFaces = (k: number, rot: number) => (k === 0 ? [rot, (rot + 1) % 4] : k === 2 ? [rot, (rot + 1) % 4, (rot + 2) % 4] : [rot % 2 ? 1 : 0, rot % 2 ? 3 : 2]);
/** The zero-moment force set of each kind, drawn for this instance's push directions (radius S about c). */
const zmRegion = (k: number, rot: number, S: number, c: V2 = [0, 0], role: Role = 'accent'): El2[] => {
  const P2 = (q: V2): V2 => addP(c, mulP(q, S)), nA = facePt(rot, 0).nn, nB = facePt((rot + 1) % 4, 0).nn, ax: V2 = rot % 2 ? [1, 0] : [0, 1], t = perpP(nB);
  if (k === 0) return [poly(([[0, 0], nA, addP(nA, nB), nB] as V2[]).map(P2), role, true, 0), seg(P2([0, 0]), P2(nA), role, 3), seg(P2([0, 0]), P2(nB), role, 3)];
  if (k === 1) return [seg(P2(mulP(ax, -1)), P2(ax), role, 3.5)];
  if (k === 2) return [poly([t, addP(t, nB), subP(nB, t), mulP(t, -1)].map(P2), role, true, 0), seg(P2(t), P2(mulP(t, -1)), role, 3)];
  return [poly(([[-1, -1], [1, -1], [1, 1], [-1, 1]] as V2[]).map(P2), role, true, 0)];
};
const zmCard = (k: number, rot: number): Scene2 => card([-2, -1.65, 2, 1.3], seg([-1.3, 0], [1.3, 0], 'fixed', 1), seg([0, -1.2], [0, 1.2], 'fixed', 1),
  txt([1.62, 0.18], 'f_x', 'fixed', 11), txt([0.32, 1.17], 'f_y', 'fixed', 11), ...zmRegion(k, rot, 1.1), txt([0, -1.45], ZM_CAP[k]!, 'given', 14));
const zeroMoment = defineProbe<{ k: number; rot: number }, number>({
  id: 'grasp.force-closure/zero-moment-forces', concept: 'grasp.force-closure', pattern: 'pick-picture', prompt: 'Which net forces come with zero moment?', difficulty: 3,
  generate: (r) => ({ k: r.int(0, 3), rot: r.int(0, 3) }),
  scene: ({ k, rot }) => {
    const W = 3.2, H = 2;
    const els: El2[] = [poly(rectPts(W, H), 'given', true, 2.5), oFrame([0, 0], 'O', 0.4)];
    for (const f of zmFaces(k, rot)) { const { p, nn } = facePt(f, 0, W, H); if (k === 3) els.push(coneEl(p, nn, 0.6, 0.9)); els.push(...finger(p, nn, 'fixed', 0.16, 0.8)); }
    return scene2([-5, -2.1, 5, 2.1], ...els, txt([-3.9, 1.7], k === 3 ? 'with friction' : 'smooth fingers', 'given', 17), txt([3.9, 1.7], 'net force?', 'given', 17), txt([3.9, 1.2], 'with τ = 0', 'given', 17));
  },
  widget: ({ rot }) => ({ k: 'choice', options: [0, 1, 2, 3].map((k) => zmCard(k, rot)) }),
  truth: ({ k }) => k,
  reveal: ({ k, rot }) => [...zmRegion(k, rot, 0.8, [0, 0], 'truth'), truthText([-3.9, -1.0], ZM_CAP[k]!, 20)],
  hints: ({ k, rot }) => [
    [ring([0, 0], 0.5)],
    [note([-3.9, 1.1], k === 3 ? 'squeeze is free' : 'all through O', 15)],
    [note([-3.9, 0.5], k === 3 ? 'equal rubs cancel' : 'any weights ≥ 0', 15), ...(k === 3 ? [] : zmFaces(k, rot).map((f) => arr([0, 0], mulP(facePt(f, 0).nn, 0.9), 'hint', undefined, 2.5)))],
    [note([-3.9, -0.1], k === 3 ? 'any rub balanced' : `${k === 2 ? 3 : 2} push directions`, 15)],
  ],
  misconceptions: [
    { test: (p, { k }) => k === 1 && p === 0, hint: () => [note([3.9, -1.4], 'opposite pushes: one line', 15)] },
    { test: (p, { k }) => k === 2 && p === 3, hint: () => [note([3.9, -1.4], 'no push from that side', 15)] },
    { test: (p, { k }) => k === 3 && p !== 3, hint: () => [note([3.9, -1.4], 'friction pinch: any force', 15)] },
  ],
});
P.push(fcDisturb, third, zeroMoment);

// ═════════════ 16. internal forces ═════════════
const IW = 4, IH = 2.4;
const squeezeFinger = defineProbe<{ y1: number; y2: number; k: number }, V2>({
  id: 'grasp.internal-force/cancel-finger-1', concept: 'grasp.internal-force', pattern: 'place-vector', prompt: 'Draw f₂ so the block feels nothing.', difficulty: 2,
  generate: (r) => { const y1 = r.pick([-0.6, -0.3, 0, 0.3, 0.6]); let y2 = 0; do y2 = r.pick([-0.6, -0.3, 0, 0.3, 0.6]); while (Math.abs(y2 - y1) > 0.65); return { y1, y2, k: r.pick([1.2, 1.5]) }; },
  scene: ({ y1, y2, k }) => {
    const p1: V2 = [-IW / 2, y1], p2: V2 = [IW / 2, y2], f1 = mulP(unitP(subP(p2, p1)), k);
    return scene2([-5.4, -2.6, 5.4, 2.6], poly(rectPts(IW, IH), 'given', true, 2.5), coneEl(p1, [1, 0], 0.5, 1.0), coneEl(p2, [-1, 0], 0.5, 1.0),
      ...finger(p1, [1, 0], 'fixed', 0.17, 1.0), ...finger(p2, [-1, 0], 'fixed', 0.17, 1.0), arr(p1, addP(p1, f1), 'accent', 'f₁', 3.5),
      txt([-4.3, 2.2], 'finger 1', 'given', 15), txt([4.3, 2.2], 'finger 2', 'given', 15), txt([0, -1.95], 'net wrench: zero', 'given', 15));
  },
  widget: ({ y2 }) => ({ k: 'vector', from: [IW / 2, y2], start: [IW / 2 - 0.4, y2 + 1.0], snap: 0.05 }),
  truth: ({ y1, y2, k }) => { const p1: V2 = [-IW / 2, y1], p2: V2 = [IW / 2, y2]; return clP(subP(p2, mulP(unitP(subP(p2, p1)), k))); },
  tolerance: 0.2,
  reveal: ({ y1, y2, k }) => { const p1: V2 = [-IW / 2, y1], p2: V2 = [IW / 2, y2]; return [truthArrow(p2, subP(p2, mulP(unitP(subP(p2, p1)), k)), 'f₂ = −f₁'), seg(p1, p2, 'truth', 1.5, true)]; },
  hints: ({ y1, y2 }) => [
    [ring([IW / 2, y2], 0.45)],
    [note([4.3, 1.6], 'forces cancel', 15)],
    [seg([-IW / 2, y1], [IW / 2, y2], 'hint', 1.5, true), note([4.3, 1.0], 'moments cancel too', 15)],
    [note([4.3, 0.4], 'f₂ = −f₁', 16)],
  ],
  misconceptions: [
    { test: (q, { y1, y2, k }) => { const p1: V2 = [-IW / 2, y1], p2: V2 = [IW / 2, y2]; return dst(q, addP(p2, mulP(unitP(subP(p2, p1)), k))) < 0.3; }, hint: () => [note([4.3, -1.4], 'that one pulls outward', 15)] },
    { test: (q, { y1, y2, k }) => Math.abs(y1 - y2) > 0.1 && dst(q, [IW / 2 - k, y2]) < 0.3, hint: () => [note([4.3, -1.4], 'stay on the shared line', 15)] },
  ],
});

// pairs of finger forces on a block, fingers on the left and right faces, one μ per instance; each card has its own
// contact heights and size. kinds: 0 equal-opposite on one line ✓ · 1 equal-opposite offset ✗ · 2 unequal ✗ ·
// 3 pulling ✗ · 4 slanted squeeze inside the cones ✓ · 5 slanted squeeze outside the cones ✗
type IPCard = { k: number; yl: number; yr: number; F: number; g: number };
const IP_W = 2.4, IP_H = 1.8;
const ipForces = (c: IPCard): { pl: V2; pr: V2; fl: V2; fr: V2 } => {
  const pl: V2 = [-IP_W / 2, c.yl], pr: V2 = [IP_W / 2, c.yr], dir = c.k >= 4 ? unitP(subP(pr, pl)) : ([1, 0] as V2);
  return { pl, pr, fl: mulP(dir, c.k === 3 ? -c.F : c.F), fr: mulP(dir, c.k === 3 ? c.F : c.k === 2 ? -c.g * c.F : -c.F) };
};
/** Internal: zero net force, zero net moment, and each force inside its own cone. */
const ipOk = (c: IPCard, mu: number) => {
  const { pl, pr, fl, fr } = ipForces(c), net = addP(fl, fr), tau = cr2(pl, fl) + cr2(pr, fr);
  return lenP(net) < 1e-9 && Math.abs(tau) < 1e-9 && fl[0] > 0 && Math.abs(fl[1]) <= mu * fl[0] + 1e-9 && -fr[0] > 0 && Math.abs(fr[1]) <= mu * -fr[0] + 1e-9;
};
const ipCard = (r: Rng, k: number, mu: number): IPCard | null => {
  const Y = [-0.6, -0.3, 0, 0.3, 0.6], F = r.pick([0.8, 1, 1.2]), y = r.pick(Y), sg = r.sign();
  if (k <= 3 && k !== 1) return { k, yl: y, yr: y, F, g: r.pick([0.4, 0.6]) };
  if (k === 1) { const d = r.pick([0.6, 0.9, 1.2]); const c = r.pick([-0.3, 0, 0.3]); return { k, yl: cl(c - (sg * d) / 2), yr: cl(c + (sg * d) / 2), F, g: 1 }; }
  // slanted: the line's slope is dy / IP_W; inside the cone needs slope < μ, outside needs slope > μ (kept 0.1 away)
  const ds = [0.3, 0.6, 0.9, 1.2, 1.5].filter((d) => (k === 4 ? d / IP_W <= mu - 0.1 : d / IP_W >= mu + 0.1));
  if (!ds.length) return null;
  const d = r.pick(ds), c = r.pick([-0.75 + d / 2, 0, 0.75 - d / 2].filter((x) => Math.abs(x) + d / 2 <= 0.75 + 1e-9));
  return { k, yl: cl(c - (sg * d) / 2), yr: cl(c + (sg * d) / 2), F, g: 1 };
};
const pairPic = (c: IPCard, mu: number, s = 1): El2[] => {
  const { pl, pr, fl, fr } = ipForces(c), S = (p: V2) => mulP(p, s);
  return [poly(rectPts(IP_W * s, IP_H * s), 'given', true, 2), coneEl(S(pl), [1, 0], mu, 0.8 * s), coneEl(S(pr), [-1, 0], mu, 0.8 * s),
    arr(S(pl), S(addP(pl, fl)), 'accent', undefined, 3), arr(S(pr), S(addP(pr, fr)), 'accent', undefined, 3)];
};
const pickInternal = defineProbe<{ mu: number; cards: IPCard[] }, number[]>({
  id: 'grasp.internal-force/pick-pairs', concept: 'grasp.internal-force', pattern: 'pick-picture', prompt: 'Which force pairs are internal forces?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const mu = r.pick([0.3, 0.5, 0.8]), kinds = r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, 4), cards = kinds.map((k) => ipCard(r, k, mu));
      if (cards.some((c) => !c)) continue;
      const t = (cards as IPCard[]).filter((c) => ipOk(c, mu)).length;
      if (t >= 1 && t <= 2) return { mu, cards: cards as IPCard[] };
    }
  },
  scene: ({ mu }) => scene2([-5, -1.9, 5, 1.9], ...pairPic({ k: 0, yl: 0, yr: 0, F: 1, g: 1 }, mu, 1.3).slice(0, 3), txt([-3.9, 1.5], `μ = ${n(mu)}`, 'given', 18), txt([3.6, 1.5], 'internal means:', 'given', 16), txt([3.6, 1.0], 'zero net wrench', 'given', 16), txt([3.6, 0.5], 'inside the cones', 'given', 16)),
  widget: ({ mu, cards }) => ({ k: 'pick', options: cards.map((c) => card([-2.0, -1.3, 2.0, 1.3], ...pairPic(c, mu, 1.05))) }),
  truth: ({ mu, cards }) => cards.map((c, i) => (ipOk(c, mu) ? i : -1)).filter((i) => i >= 0),
  // on the scene's block: the allowed squeeze lines through the left contact (blue wedge = both cones agree)
  reveal: ({ mu }) => [coneEl([-IP_W / 2 * 1.3, 0], [1, 0], mu, 3.0, 'truth'), truthText([0, -1.6], 'pushing, in cones', 15)],
  hints: ({ mu }) => [
    [box([3.6, 1.0], 3.2, 1.45)],
    [note([-3.9, 0.9], 'sum to zero?', 15)],
    [note([-3.9, 0.3], 'same line?', 15)],
    [note([-3.9, -0.3], 'line in cones?', 15), ...coneEdges([1, 0], mu).map((e) => seg([-IP_W / 2 * 1.3, 0], addP([-IP_W / 2 * 1.3, 0], mulP(e, 3.2)), 'hint', 1.5, true))],
  ],
  misconceptions: [
    { test: (p, { cards }) => (p as number[]).some((i) => cards[i]!.k === 1), hint: () => [note([3.6, -1.4], 'offset pair makes a twist', 15)] },
    { test: (p, { cards }) => (p as number[]).some((i) => cards[i]!.k === 3), hint: () => [note([3.6, -1.4], 'fingers can’t pull', 15)] },
    { test: (p, { cards }) => (p as number[]).some((i) => cards[i]!.k === 2), hint: () => [note([3.6, -1.4], 'unequal: net force left', 15)] },
    { test: (p, { cards }) => (p as number[]).some((i) => cards[i]!.k === 5), hint: () => [note([3.6, -1.4], 'line leaves the cones', 15)] },
    { test: (p, { cards }) => cards.some((c, i) => c.k === 4 && !(p as number[]).includes(i)), hint: () => [note([3.6, -1.4], 'slanted line is fine', 15)] },
  ],
});

// is the squeeze strictly internal? squeeze line between the contacts vs the cone half-angle
const STRICT = ['strictly internal', 'on the edge', 'not internal'];
const strictTest = defineProbe<{ dy: number; mu: number; kind: number }, number>({
  id: 'grasp.internal-force/strictly-internal', concept: 'grasp.internal-force', pattern: 'pick-picture', prompt: 'Is this squeeze strictly internal?', difficulty: 3,
  generate: (r) => { const dy = r.pick([1, 2]), kind = r.int(0, 2), t = dy / IW; return { dy, kind, mu: cl(kind === 0 ? t + 0.3 : kind === 1 ? t : t - 0.15) }; },
  scene: ({ dy, mu }) => {
    const p1: V2 = [-IW / 2, -dy / 2], p2: V2 = [IW / 2, dy / 2], d = unitP(subP(p2, p1));
    return scene2([-5.4, -2.6, 5.4, 2.6], poly(rectPts(IW, IH), 'given', true, 2.5), coneEl(p1, [1, 0], mu, 1.6), coneEl(p2, [-1, 0], mu, 1.6),
      ...finger(p1, [1, 0], 'fixed', 0.17, 1.0), ...finger(p2, [-1, 0], 'fixed', 0.17, 1.0), seg(p1, p2, 'accent', 1.5, true),
      arr(p1, addP(p1, mulP(d, 1.2)), 'accent', undefined, 3.5), arr(p2, subP(p2, mulP(d, 1.2)), 'accent', undefined, 3.5),
      txt([-4.2, 2.2], `μ = ${n(mu)}`, 'given', 20), txt([4.2, 2.2], `rise ${dy} over ${IW}`, 'given', 16));
  },
  widget: () => ({ k: 'choice', options: STRICT.map((s) => textCard(s, 22)) }),
  truth: ({ kind }) => kind,
  reveal: ({ dy, mu, kind }) => [truthText([0, -1.95], `${n(dy / IW)} ${kind === 0 ? '<' : kind === 1 ? '=' : '>'} μ`, 22)],
  hints: ({ dy }) => [
    [ring([-IW / 2, -dy / 2], 0.5), ring([IW / 2, dy / 2], 0.5)],
    [note([-4.2, 1.6], 'line vs edge', 15)],
    [note([-4.2, 1.0], 'compare slopes', 15)],
    [note([4.2, 1.6], `slope = ${n(dy / IW)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { kind }) => kind === 1 && p === 0, hint: () => [note([4.2, -1.95], 'on the edge: not strict', 15)] },
    { test: (p, { kind }) => kind === 2 && p !== 2, hint: () => [note([4.2, -1.95], 'line leaves the cones', 15)] },
  ],
});
P.push(squeezeFinger, pickInternal, strictTest);

// ═════════════ 17. the squeeze test ═════════════
const C0: V2 = [0, -1.9];
const coneUp = (mu: number, L = 3.6, c: V2 = C0): El2[] => [coneEl(c, [0, 1], mu, L), poly(rectPts(7, 0.5, addP(c, [0, -0.25])), 'given', true, 1.5), pt(c, 'given', undefined, 5)];
const leastSqueeze = defineProbe<{ mu: number; t: number; n0: number }, number>({
  id: 'grasp.squeeze-test/least-squeeze', concept: 'grasp.squeeze-test', pattern: 'set-value', prompt: 'Set the least squeeze s that fixes it.', difficulty: 3,
  generate: (r) => { for (;;) { const mu = r.pick([0.5, 1]), t = r.sign() * r.pick([1, 1.5, 2]), n0 = r.pick([0.5, 1]), s = Math.abs(t) / mu - n0; if (s >= 0.5 && s <= 3.5) return { mu, t, n0 }; } },
  scene: ({ mu, t, n0 }) => scene2([-5.6, -2.5, 5.6, 2.6], ...coneUp(mu), arr(C0, addP(C0, [t, n0]), 'accent', 'f', 3.5),
    { k: 'arrow', from: addP(C0, [-0.35 * Math.sign(t), 0]), to: addP(C0, [-0.35 * Math.sign(t), 1.0]), role: 'fixed', width: 2, label: '+s' },
    txt([-4.4, 2.1], `μ = ${n(mu)}`, 'given', 20), txt([4.4, 2.1], `rub t = ${n(Math.abs(t))}`, 'accent', 18), txt([4.4, 1.55], `press n = ${n(n0)}`, 'accent', 18), txt([-4.4, 1.5], 'f pokes out', 'given', 15)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ mu, t, n0 }) => cl(Math.abs(t) / mu - n0),
  live: ({ t, n0 }, s) => (typeof s === 'number' && s > 0 ? [arr(C0, addP(C0, [t, n0 + s]), 'accent', 'f + s', 2)] : []),
  tolerance: 0.13,
  reveal: ({ mu, t, n0 }) => { const s = Math.abs(t) / mu - n0; return [truthArrow(C0, addP(C0, [t, n0 + s]), 'on the edge'), truthText([4.4, 0.6], `s = ${n(s)}`, 22)]; },
  hints: ({ mu, t, n0 }) => [
    [ring(addP(C0, [t, n0]), 0.4)],
    [nudge(addP(C0, [t, n0]), addP(C0, [t, n0 + 1]), 'press more')],
    [note([-4.4, 0.9], '|t| ≤ μ(n + s)', 15)],
    [note([-4.4, 0.3], `|t|/μ = ${n(Math.abs(t) / mu)}`, 15)],
  ],
  misconceptions: [
    { test: (v, { mu, t }) => Math.abs(v - Math.abs(t) / mu) < 0.13, hint: () => [note([4.4, -0.2], 'subtract the press n', 15)] },
    { test: (v, { mu, t, n0 }) => Math.abs(v - (Math.abs(t) * mu - n0)) < 0.13 && mu !== 1, hint: () => [note([4.4, -0.2], 'divide by μ', 15)] },
  ],
});

const tiltSketch = defineProbe<{ t: number; n0: number; mu: number }, number[]>({
  id: 'grasp.squeeze-test/tilt-vs-squeeze', concept: 'grasp.squeeze-test', pattern: 'sketch-curve', prompt: 'Sketch the force’s tilt as s grows.', difficulty: 3,
  generate: (r) => ({ t: r.pick([1, 1.5, 2]), n0: r.pick([0.5, 1]), mu: r.pick([0.5, 0.7]) }),
  scene: ({ t, n0, mu }) => {
    const c: V2 = [-4.2, 0.4], th0 = Math.atan(t / n0), edge = Math.atan(mu) / D / 20;
    return scene2([-6.6, -0.9, 5.2, 5.0], ...coneUp(mu, 2.6, c).slice(0, 1), seg(addP(c, [-1.2, 0]), addP(c, [1.2, 0]), 'given', 3), arr(c, addP(c, mulP([t, n0], 0.9)), 'accent', 'f', 3.5),
      arcE(c, 0.7, Math.min(90, 90 - th0 / D), 90, 'accent', 'θ'), { k: 'arrow', from: addP(c, [-0.4, 0]), to: addP(c, [-0.4, 1.1]), role: 'fixed', width: 2, label: '+s' },
      txt([-4.2, -0.4], `t = ${n(t)}, n = ${n(n0)}`, 'accent', 16), txt([-4.2, 4.4], `μ = ${n(mu)}`, 'given', 18),
      ...axes2(-0.2, 4.6, -0.2, 4.7, 's', 'θ'), ...ticks([[1, '1'], [2, '2'], [3, '3'], [4, '4']]), ...yticks([[1, '20°'], [2, '40°'], [3, '60°'], [4, '80°']]),
      seg([0, edge], [4.3, edge], 'fixed', 1.5, true), txt([4.0, edge + 0.3], 'cone edge', 'fixed', 13));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 4, samples: 25, yMin: 0, yMax: 4.5 }),
  truth: ({ t, n0 }) => samples((s) => Math.atan(t / (n0 + s)) / D / 20, 0, 4, 25),
  reveal: ({ t, n0 }) => [{ k: 'curve', f: (s) => Math.atan(t / (n0 + s)) / D / 20, from: 0, to: 4, role: 'truth', width: 3 }],
  hints: ({ t, n0 }) => {
    const y0 = Math.atan(t / n0) / D / 20;
    return [
      [ring([0, y0], 0.3)],
      [note([2.4, 4.5], 'tilt shrinks', 15)],
      [mark([0, y0], `${Math.round(y0 * 20)}°`)],
      [note([2.4, 3.9], 'tan θ = t/(n + s)', 15)],
    ];
  },
  misconceptions: [
    { test: (p) => p[24]! > p[0]! + 0.3, hint: () => [note([-4.2, 3.6], 'squeeze adds normal push', 15)] },
    { test: (p, { t, n0 }) => Math.abs(p[0]! - Math.atan(t / n0) / D / 20) > 1, hint: () => [note([-4.2, 3.6], 'start at atan(t/n)', 15)] },
  ],
});

// which two-finger grasp is closed? kinds: 0 strict squeeze, 1 squeeze on cone edges, 2 line outside cones, 3 frictionless
const gCard = (k: number, d: number, mu: number): Scene2 => {
  const W = 3, H = 1.8, p1: V2 = [-W / 2, -d / 2], p2: V2 = [W / 2, d / 2];
  return card([-2.6, -1.6, 2.6, 1.45], poly(rectPts(W, H), 'given', true, 2), ...(k !== 3 ? [coneEl(p1, [1, 0], mu, 0.9), coneEl(p2, [-1, 0], mu, 0.9)] : []),
    ...finger(p1, [1, 0], 'fixed', 0.13, 0.6), ...finger(p2, [-1, 0], 'fixed', 0.13, 0.6), seg(p1, p2, 'accent', 1.5, true), txt([0, -1.35], `μ = ${n(mu)}`, 'given', 14));
};
const G_GEOM = (k: number, r: Rng) => (k === 0 ? (() => { const d = r.pick([0, 0.6]); return { d, mu: cl(d / 3 + 0.4) }; })() : k === 1 ? { d: 1.2, mu: 0.4 } : k === 2 ? { d: 1.8, mu: 0.3 } : { d: 0, mu: 0 });
const whichClosed = defineProbe<{ order: number[]; geo: { d: number; mu: number }[] }, number>({
  id: 'grasp.squeeze-test/which-closed', concept: 'grasp.squeeze-test', pattern: 'pick-picture', prompt: 'Which grasp is force-closure?', difficulty: 3,
  generate: (r) => { const order = r.shuffle([0, 1, 2, 3]); return { order, geo: order.map((k) => G_GEOM(k, r)) }; },
  scene: () => scene2([-5, -1.9, 5, 1.9], txt([0, 1.2], 'closure needs:', 'given', 22), txt([0, 0.3], 'G reaches all', 'given', 20), txt([0, -0.6], 'strict squeeze', 'given', 20), txt([0, -1.4], 'dashed: squeeze line', 'accent', 15)),
  widget: ({ order, geo }) => ({ k: 'choice', options: order.map((k, i) => gCard(k, geo[i]!.d, geo[i]!.mu)) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: () => [truthText([3.6, 1.2], 'line inside cones', 18)],
  hints: () => [
    [box([0, -0.6], 3.4, 0.7)],
    [note([-3.6, 1.2], 'line vs cones', 15)],
    [note([-3.6, 0.6], 'edge: not strict', 15)],
    [note([-3.6, 0.0], 'smooth: G not onto', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([3.6, -1.4], 'on the edge: no margin', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([3.6, -1.4], 'no friction: no sideways force', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([3.6, -1.4], 'line is outside the cones', 15)] },
  ],
});
P.push(leastSqueeze, tiltSketch, whichClosed);

// ═════════════ 18. prehensile grasps ═════════════
const PW = 4, PH = 2.4, PMU = 0.5;
const pullInside = defineProbe<{ y1: number; y2: number; sgn: number; k: number; s: number }, V2>({
  id: 'grasp.prehensile/squeeze-inside', concept: 'grasp.prehensile', pattern: 'place-vector', prompt: 'Draw f₁ after adding the squeeze.', difficulty: 3,
  generate: (r) => { const y1 = r.pick([-0.6, 0, 0.6]); return { y1, y2: r.pick([-0.6, 0, 0.6].filter((y) => y !== y1 || r() < 0.5)), sgn: r.sign(), k: r.pick([1.2, 1.4]), s: r.pick([1, 1.5]) }; },
  scene: ({ y1, y2, sgn, k, s }) => {
    const p1: V2 = [-PW / 2, y1], p2: V2 = [PW / 2, y2], f1 = mulP(rotP([1, 0], sgn * Math.atan(PMU) / D), k);
    return scene2([-5.6, -2.6, 5.6, 2.6], poly(rectPts(PW, PH), 'given', true, 2.5), coneEl(p1, [1, 0], PMU, 2.6), coneEl(p2, [-1, 0], PMU, 1.2),
      ...finger(p1, [1, 0], 'fixed', 0.17, 1.0), ...finger(p2, [-1, 0], 'fixed', 0.17, 1.0), seg(p1, p2, 'accent', 1.5, true), arr(p1, addP(p1, f1), 'accent', 'f₁', 3.5),
      txt([-4.4, 2.2], 'f₁ on the edge', 'given', 15), txt([4.4, 2.2], `squeeze s = ${n(s)}`, 'accent', 18), txt([4.4, 1.7], 'along dashed line', 'accent', 14));
  },
  widget: ({ y1 }) => ({ k: 'vector', from: [-PW / 2, y1], start: [-PW / 2 + 0.9, y1 - 0.9], snap: 0.05 }),
  truth: ({ y1, y2, sgn, k, s }) => { const p1: V2 = [-PW / 2, y1], d = unitP(subP([PW / 2, y2], p1)); return clP(addP(addP(p1, mulP(rotP([1, 0], sgn * Math.atan(PMU) / D), k)), mulP(d, s))); },
  tolerance: 0.2,
  reveal: ({ y1, y2, sgn, k, s }) => {
    const p1: V2 = [-PW / 2, y1], d = unitP(subP([PW / 2, y2], p1)), a = addP(p1, mulP(rotP([1, 0], sgn * Math.atan(PMU) / D), k));
    return [truthArrow(p1, addP(a, mulP(d, s)), 'now inside'), seg(a, addP(a, mulP(d, s)), 'truth', 2, true), truthText([0, -1.85], 'net wrench unchanged', 16)];
  },
  hints: ({ y1, y2, sgn, k, s }) => {
    const p1: V2 = [-PW / 2, y1], d = unitP(subP([PW / 2, y2], p1)), a = addP(p1, mulP(rotP([1, 0], sgn * Math.atan(PMU) / D), k));
    return [
      [ring(a, 0.35)],
      [nudge(a, addP(a, mulP(d, 0.8)), 'squeeze')],
      [seg(a, addP(a, mulP(d, 2.4)), 'hint', 1.5, true), note([4.4, 1.0], 'tip slides along', 15)],
      [note([4.4, 0.4], `slide by ${n(s)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (q, { y1, y2, sgn, k, s }) => { const p1: V2 = [-PW / 2, y1], d = unitP(subP([PW / 2, y2], p1)), a = addP(p1, mulP(rotP([1, 0], sgn * Math.atan(PMU) / D), k)); return dst(q, subP(a, mulP(d, s))) < 0.3; }, hint: () => [note([4.4, -1.4], 'squeeze pushes inward', 15)] },
    { test: (q, { y1, y2, sgn, k, s }) => { if (y1 === y2) return false; const p1: V2 = [-PW / 2, y1], a = addP(p1, mulP(rotP([1, 0], sgn * Math.atan(PMU) / D), k)); return dst(q, addP(a, [s, 0])) < 0.25; }, hint: () => [note([4.4, -1.4], 'follow the squeeze line', 15)] },
  ],
});

const C1: V2 = [0, -1.9], PM2 = 0.6, H2D = Math.atan(PM2) / D;
const sumInside = defineProbe<{ la: number; da: number; lb: number; sb: number }, V2>({
  id: 'grasp.prehensile/interior-plus-edge', concept: 'grasp.prehensile', pattern: 'place-point', prompt: 'Place the tip of f_a + f_b.', difficulty: 2,
  generate: (r) => ({ la: r.pick([1, 1.2]), da: r.pick([-15, -10, 0, 10, 15]), lb: r.pick([0.8, 1, 1.2]), sb: r.sign() }),
  scene: ({ la, da, lb, sb }) => {
    const fa = mulP(u(90 + da), la), fb = mulP(u(90 + sb * H2D), lb);
    return scene2([-5.6, -2.5, 5.6, 2.6], ...coneUp(PM2, 4.3, C1), arr(C1, addP(C1, fa), 'accent', 'f_a', 3.5), arr(C1, addP(C1, fb), 'accent', 'f_b', 3.5),
      txt([-4.4, 2.1], 'f_a: inside', 'given', 16), txt([-4.4, 1.6], 'f_b: on edge', 'given', 16), txt([4.4, 2.1], `μ = ${PM2}`, 'given', 18));
  },
  widget: () => ({ k: 'point', start: [-3.6, -0.6], snap: 0.05 }),
  truth: ({ la, da, lb, sb }) => clP(addP(C1, addP(mulP(u(90 + da), la), mulP(u(90 + sb * H2D), lb)))),
  tolerance: 0.2,
  reveal: ({ la, da, lb, sb }) => { const t = addP(C1, addP(mulP(u(90 + da), la), mulP(u(90 + sb * H2D), lb))); return [truthArrow(C1, t, 'sum'), truthText([4.4, 1.0], 'strictly inside', 18)]; },
  hints: ({ la, da, lb, sb }) => {
    const a = addP(C1, mulP(u(90 + da), la)), fb = mulP(u(90 + sb * H2D), lb);
    return [
      [ring(a, 0.3), ring(addP(C1, fb), 0.3)],
      [note([4.4, 1.5], 'tip to tail', 15)],
      [seg(a, addP(a, mulP(fb, 1.8)), 'hint', 1.5, true)],
      [nudge(a, addP(a, mulP(fb, 0.5)), 'f_b from here')],
    ];
  },
  misconceptions: [
    { test: (q, { la, da, lb, sb }) => dst(q, addP(C1, mulP(addP(mulP(u(90 + da), la), mulP(u(90 + sb * H2D), lb)), 0.5))) < 0.25, hint: () => [note([4.4, -0.2], 'sum, not average', 15)] },
  ],
});

// which scaled / shifted versions of an interior force stay strictly inside?
const SC_CAP = ['0.2 f', '3 f', 'f + n', '−f', '0 f', 'f + 2t'];
const SC_OK = [true, true, true, false, false, false];
const scaleInside = defineProbe<{ t0: number; kinds: number[] }, number[]>({
  id: 'grasp.prehensile/scaled-force', concept: 'grasp.prehensile', pattern: 'pick-picture', prompt: 'Which stay strictly inside the cone?', difficulty: 2,
  generate: (r) => { for (;;) { const kinds = r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, 4).sort((a, b) => a - b); const t = kinds.filter((k) => SC_OK[k]).length; if (t >= 1 && t <= 3) return { t0: r.pick([-0.3, -0.2, 0.2, 0.3]), kinds: r.shuffle(kinds) }; } },
  scene: ({ t0 }) => scene2([-5.6, -2.5, 5.6, 2.6], ...coneUp(PM2, 4.3, C1), arr(C1, addP(C1, [t0, 1]), 'accent', 'f', 3.5),
    { k: 'arrow', from: [2.6, -1.9], to: [3.4, -1.9], role: 'fixed', width: 2, label: 't' }, { k: 'arrow', from: [2.6, -1.9], to: [2.6, -1.1], role: 'fixed', width: 2, label: 'n' },
    txt([-4.4, 2.1], `μ = ${PM2}`, 'given', 18), txt([4.4, 2.1], `f = (${n(t0)}, 1)`, 'accent', 18), txt([4.4, 1.6], '(t, n) parts', 'given', 14)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map((k) => textCard(SC_CAP[k]!, 26)) }),
  truth: ({ kinds }) => kinds.map((k, i) => (SC_OK[k] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ t0 }) => [seg(C1, addP(C1, mulP([t0, 1], 3.5)), 'truth', 2, true), truthText([4.4, 0.8], 'same ray: inside', 16)],
  hints: ({ t0 }) => [
    [ring(addP(C1, [t0, 1]), 0.35)],
    [note([-4.4, 1.5], 'angle decides', 15)],
    [seg(addP(C1, mulP([t0, 1], -1.2)), addP(C1, mulP([t0, 1], 3.5)), 'hint', 1.5, true)],
    [note([-4.4, 0.9], 'apex: not inside', 15)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => (p as number[]).some((i) => kinds[i] === 4), hint: () => [note([4.4, -0.3], 'zero sits on the apex', 15)] },
    { test: (p, { kinds }) => (p as number[]).some((i) => kinds[i] === 3), hint: () => [note([4.4, -0.3], '−f points out of the cone', 15)] },
    { test: (p, { kinds }) => (p as number[]).some((i) => kinds[i] === 5), hint: () => [note([4.4, -0.3], 'too much rub', 15)] },
    { test: (p, { kinds }) => kinds.includes(1) && !(p as number[]).includes(kinds.indexOf(1)), hint: () => [note([4.4, -0.3], 'scaling keeps the angle', 15)] },
  ],
});
P.push(pullInside, sumInside, scaleInside);

// ═════════════ 19. frictionless grasps: positive span ═════════════
type Push = { p: V2; nn: V2 };
const pushArr = (q: Push, role: Role = 'accent', L = 0.9, w = 3): El2 => arr(subP(q.p, mulP(q.nn, L)), q.p, role, undefined, w);
const BLOCK_PUSHES: Push[] = [
  ...[-1.4, -0.7, 0, 0.7, 1.4].flatMap((s) => [facePt(0, s, 4, 2.4), facePt(2, s, 4, 2.4)]),
  ...[-0.7, 0, 0.7].flatMap((s) => [facePt(1, s, 4, 2.4), facePt(3, s, 4, 2.4)]),
];
const pcols = (ps: readonly Push[]) => ps.map((q) => col3(q.p, q.nn));
/** Opposing pairs on the block: the left/right pair and the top/bottom pair. `full` is the net τ of the pair whose
 *  two sides are both pushed (sides 1, 3 or 0, 2); `other` is the net τ of the remaining pushes. A four-push grasp holds
 *  exactly when every side is pushed and the two pair twists have strictly opposite signs. */
const fpPairs = (idx: readonly number[]) => {
  const ps = idx.map((i) => BLOCK_PUSHES[i]!), side = (q: Push) => (q.nn[1] < -0.5 ? 0 : q.nn[0] < -0.5 ? 1 : q.nn[1] > 0.5 ? 2 : 3);
  const has = (f: number) => ps.some((q) => side(q) === f), lr = has(1) && has(3), sum = (fs: number[]) => ps.filter((q) => fs.includes(side(q))).reduce((a, q) => a + tauOf(q.p, q.nn), 0);
  return lr ? { full: cl(sum([1, 3])), other: cl(sum([0, 2])), fullName: 'L+R' } : { full: cl(sum([0, 2])), other: cl(sum([1, 3])), fullName: 'T+B' };
};
const fourthPush = defineProbe<{ base: number[]; cands: number[] }, number>({
  id: 'grasp.frictionless-positive-span/fourth-push', concept: 'grasp.frictionless-positive-span', pattern: 'pick-picture', prompt: 'Which fourth push makes the grasp hold?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const idx = r.shuffle(BLOCK_PUSHES.map((_, i) => i)), base = idx.slice(0, 3), cands = idx.slice(3, 7);
      const ok = cands.filter((c) => posSpan3(pcols([...base, c].map((i) => BLOCK_PUSHES[i]!))));
      if (ok.length === 1) return { base, cands };
    }
  },
  scene: ({ base }) => scene2([-5.4, -2.5, 5.4, 2.5], poly(rectPts(4, 2.4), 'given', true, 2.5), oFrame([0, 0], 'O', 0.4), ...base.map((i) => pushArr(BLOCK_PUSHES[i]!, 'accent', 1.0, 3.5)),
    txt([-4.3, 2.0], 'smooth pushes', 'given', 16), txt([4.3, 2.0], 'add one more', 'given', 16)),
  widget: ({ base, cands }) => ({ k: 'choice', options: cands.map((c) => card([-3, -2, 3, 2], poly(rectPts(4, 2.4), 'fixed', true, 1.5), ...base.map((i) => pushArr(BLOCK_PUSHES[i]!, 'fixed', 0.8, 2.5)), pushArr(BLOCK_PUSHES[c]!, 'accent', 0.9, 3.5))) }),
  truth: ({ base, cands }) => cands.findIndex((c) => posSpan3(pcols([...base, c].map((i) => BLOCK_PUSHES[i]!)))),
  reveal: ({ base, cands }) => {
    const c = cands.find((k) => posSpan3(pcols([...base, k].map((i) => BLOCK_PUSHES[i]!))))!, pr = fpPairs([...base, c]);
    return [{ ...pushArr(BLOCK_PUSHES[c]!, 'truth', 1.0, 3.5) }, ...moment([-1.15, 0.1], pr.full, 'truth', undefined, 0.4), truthText([-1.15, -0.6], `${pr.fullName}: ${n(pr.full)}`, 14), ...moment([1.15, 0.1], pr.other, 'truth', undefined, 0.4), truthText([1.15, -0.6], `${pr.fullName === 'L+R' ? 'T+B' : 'L+R'}: ${n(pr.other)}`, 14), truthText([0, -1.85], 'pairs twist opposite', 16)];
  },
  hints: ({ base }) => {
    const pr = fpPairs(base);
    return [
      [...base.map((i) => ring(BLOCK_PUSHES[i]!.p, 0.35))],
      [note([-4.1, 1.2], 'a push each side', 15)],
      // each base push's τ about O next to its arrow; the complete opposing pair's net twist as a curl
      [...base.map((i) => { const q = BLOCK_PUSHES[i]!, t = tauOf(q.p, q.nn); return note(addP(subP(q.p, mulP(q.nn, 0.55)), mulP(perpP(q.nn), 0.5)), `τ ${n(t)}`, 13); }),
        ...moment([-1.15, 0.1], pr.full, 'hint', undefined, 0.4), note([-1.15, -0.6], `${pr.fullName}: ${n(pr.full)}`, 14)],
      [note([-4.1, 0.6], 'pairs twist opposite', 15), ...moment([1.15, 0.1], -pr.full, 'hint', undefined, 0.4), note([1.15, -0.6], `${pr.fullName === 'L+R' ? 'T+B' : 'L+R'}: ?`, 14)],
    ];
  },
  misconceptions: [
    { test: (k, { base, cands }) => !posSpan2([...base, cands[k]!].map((i) => BLOCK_PUSHES[i]!.nn), 1), hint: () => [note([4.1, -1.4], 'some push escapes', 15)] },
    { test: (k, { base, cands }) => posSpan2([...base, cands[k]!].map((i) => BLOCK_PUSHES[i]!.nn), 1), hint: () => [note([4.1, -1.4], 'pair twists add: one escapes', 15)] },
  ],
});

// triangle with four smooth pushers
const TRI: V2[] = [[-1.6, -0.95], [1.6, -0.95], [0, 1.65]];
const triPush = (e: number, t: number): Push => { const a = TRI[e]!, b = TRI[(e + 1) % 3]!; return { p: lerpP(a, b, t), nn: inward(a, b) }; };
const triLayout = (L: readonly [number, number][]) => L.map(([e, t]) => triPush(e, t));
const triHolds = (L: readonly [number, number][]) => posSpan3(pcols(triLayout(L)));
/** The exact test for four smooth pushes on a triangle (checked equal to posSpan3 on all 126 layouts): every side is
 *  pushed, and the two pushes on the doubled side lie strictly on opposite sides of the foot of X, where X is the
 *  crossing of the two single pushes' lines of action. About X the single pushes make no moment, so the pair alone
 *  must twist both ways. */
const triGeom = (L: readonly [number, number][]) => {
  const ps = triLayout(L), cnt = [0, 1, 2].map((e) => L.filter(([f]) => f === e).length);
  if (cnt.some((c) => c === 0) || cnt.some((c) => c > 2)) return { ps, cnt, full: false as const };
  const d = cnt.indexOf(2), sg = ps.filter((_, i) => L[i]![0] !== d), pair = L.filter(([f]) => f === d).map(([, t]) => t);
  const [A, B] = sg as [Push, Push], X = addP(A.p, mulP(A.nn, cr2(subP(B.p, A.p), B.nn) / cr2(A.nn, B.nn)));
  const a = TRI[d]!, b = TRI[(d + 1) % 3]!, tx = dotP(subP(X, a), subP(b, a)) / dotP(subP(b, a), subP(b, a));
  return { ps, cnt, full: true as const, d, sg: [A, B] as [Push, Push], X, tx, foot: lerpP(a, b, tx), pair };
};
const TL_S = 0.55, TL_C = [-4.2, -1.4, 1.4, 4.2];
const tlAt = (i: number, q: V2): V2 => addP([TL_C[i]!, 0.15], mulP(q, TL_S));
const triPick = defineProbe<{ lays: [number, number][][] }, number[]>({
  id: 'grasp.frictionless-positive-span/triangle-layouts', concept: 'grasp.frictionless-positive-span', pattern: 'pick-picture', prompt: 'Which pusher layouts hold the triangle?', difficulty: 3,
  generate: (r) => {
    const T = [0.25, 0.5, 0.75];
    for (;;) {
      const lays = Array.from({ length: 4 }, () => Array.from({ length: 4 }, (): [number, number] => [r.int(0, 2), r.pick(T)]));
      const distinct = lays.every((L) => new Set(L.map(([e, t]) => `${e}${t}`)).size === 4);
      if (!distinct) continue;
      const gs = lays.map(triGeom);
      // keep the straddle readable: no doubled-side push within 0.1 (of the side) of X's foot
      if (gs.some((g) => g.full && g.pair.some((t) => Math.abs(t - g.tx) < 0.1))) continue;
      const k = lays.filter(triHolds).length, trap = lays.some((L, i) => gs[i]!.full && !triHolds(L));
      if (k >= 1 && k <= 2 && trap) return { lays };
    }
  },
  scene: ({ lays }) => scene2([-5.8, -1.45, 5.8, 2.75], txt([0, 2.45], 'four smooth pushes', 'given', 15),
    ...lays.flatMap((L, i) => [poly(TRI.map((p) => tlAt(i, p)), 'given', true, 2), ...triLayout(L).map((q) => arr(tlAt(i, subP(q.p, mulP(q.nn, 0.8))), tlAt(i, q.p), 'accent', undefined, 2.5)),
      txt([TL_C[i]!, -1.15], String(i + 1), 'given', 18)])),
  widget: ({ lays }) => ({ k: 'pick', options: lays.map((_, i) => textCard(`layout ${i + 1}`, 22)) }),
  truth: ({ lays }) => lays.map((L, i) => (triHolds(L) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ lays }) => [...lays.flatMap((L, i) => {
    const g = triGeom(L);
    if (triHolds(L)) return [poly(TRI.map((p) => tlAt(i, p)), 'truth', false, 3)];
    return g.full ? [{ k: 'circle', c: tlAt(i, g.X), r: 0.07, role: 'accent', fill: true } as El2, ...curl(tlAt(i, g.X), 0.3, -60, 200, 'accent')] : [];
  }), truthText([0, 2.0], 'pair straddles X', 15)],
  hints: ({ lays }) => {
    const gs = lays.map(triGeom), side = (i: number, e: number, role: Role, w: number) => seg(tlAt(i, TRI[e]!), tlAt(i, TRI[(e + 1) % 3]!), role, w);
    return [
      gs.flatMap((g, i) => g.cnt.map((c, e) => (c >= 2 ? ring(tlAt(i, lerpP(TRI[e]!, TRI[(e + 1) % 3]!, 0.5)), 0.22) : null)).filter((x): x is El2 => !!x)),
      [note([-3.4, 2.0], 'every side pushed?', 15), ...gs.flatMap((g, i) => g.cnt.map((c, e) => (c === 0 ? side(i, e, 'hint', 5) : null)).filter((x): x is El2 => !!x))],
      // the two single pushes' lines of action cross at X: neither twists the body about X
      gs.flatMap((g, i) => (g.full ? [...g.sg.map((q) => seg(tlAt(i, subP(q.p, mulP(q.nn, 0.6))), tlAt(i, addP(q.p, mulP(q.nn, dst(q.p, g.X) + 0.4))), 'hint', 1.5, true)), mark(tlAt(i, g.X), 'X')] : [])),
      [note([3.4, 2.0], 'pair straddles X?', 15), ...gs.flatMap((g, i) => (g.full ? [seg(tlAt(i, g.X), tlAt(i, g.foot), 'hint', 2), mark(tlAt(i, g.foot))] : []))],
    ];
  },
  misconceptions: [
    { test: (p, { lays }) => (p as number[]).some((i) => !triGeom(lays[i]!).full), hint: () => [note([0, -1.3], 'a side lacks a push', 15)] },
    { test: (p, { lays }) => (p as number[]).some((i) => triGeom(lays[i]!).full && !triHolds(lays[i]!)), hint: () => [note([0, -1.3], 'pair on one side of X', 15)] },
  ],
});

// which wrenches are positive mixes of two columns?
const MIXES: [number, number][] = [[2, 1], [1, 2], [1, 0], [1, 1], [1, -1], [-1, 0], [-1, 1], [0, -1]];
/** A card is a mix x G₁ + y G₂ with its τ entry shifted by dt (dt ≠ 0: the forces match a mix but τ does not). */
type PMCard = { x: number; y: number; dt: number };
const pmCol = (a: Push, b: Push, c: PMCard): W3 => { const ca = col3(a.p, a.nn), cb = col3(b.p, b.nn); return [cl(c.x * ca[0] + c.y * cb[0]), cl(c.x * ca[1] + c.y * cb[1]), cl(c.x * ca[2] + c.y * cb[2] + c.dt)]; };
/** Truth from the shown numbers: solve the force rows for the weights, then require both ≥ 0 and the τ row to match. */
const pmMakes = (a: Push, b: Push, c: PMCard) => {
  const w = pmCol(a, b, c), ca = col3(a.p, a.nn), cb = col3(b.p, b.nn), det = ca[0] * cb[1] - ca[1] * cb[0];
  const x = (w[0] * cb[1] - w[1] * cb[0]) / det, y = (ca[0] * w[1] - ca[1] * w[0]) / det;
  return x > -1e-9 && y > -1e-9 && Math.abs(x * ca[2] + y * cb[2] - w[2]) < 1e-9;
};
const posMix = defineProbe<{ a: Push; b: Push; cards: PMCard[] }, number[]>({
  id: 'grasp.frictionless-positive-span/positive-mixes', concept: 'grasp.frictionless-positive-span', pattern: 'pick-picture', prompt: 'Which wrenches can these two pushes make?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.pick(BLOCK_PUSHES), b = r.pick(BLOCK_PUSHES);
      if (Math.abs(cr2(a.nn, b.nn)) < 0.5) continue;
      const mix = r.shuffle(MIXES.map((_, i) => i)).slice(0, 3).map((i): PMCard => ({ x: MIXES[i]![0], y: MIXES[i]![1], dt: 0 }));
      const [x, y] = r.pick(MIXES.filter(([p, q]) => p >= 0 && q >= 0)), cards = r.shuffle([...mix, { x, y, dt: r.pick([-1, 1]) }]);
      const k = cards.filter((c) => pmMakes(a, b, c)).length, keys = new Set(cards.map((c) => pmCol(a, b, c).join()));
      if (k >= 1 && k <= 3 && keys.size === 4) return { a, b, cards };
    }
  },
  scene: ({ a, b }) => {
    const ca = col3(a.p, a.nn).map(cl), cb = col3(b.p, b.nn).map(cl);
    return scene2([-5.6, -2.6, 5.6, 2.6], poly(rectPts(4, 2.4), 'given', true, 2.5), oFrame([0, 0], 'O', 0.4), arr(subP(a.p, a.nn), a.p, 'accent', 'G₁', 3.5), arr(subP(b.p, b.nn), b.p, 'accent', 'G₂', 3.5),
      txt([-4.6, 2.0], 'G₁', 'accent', 16), mat([-5.0, 1.7], ca.map((x) => [x]), 'accent', 24), txt([4.6, 2.0], 'G₂', 'accent', 16), mat([4.2, 1.7], cb.map((x) => [x]), 'accent', 24),
      txt([-4.6, -2.0], 'rows: f_x, f_y, τ', 'given', 13));
  },
  widget: ({ a, b, cards }) => ({ k: 'pick', options: cards.map((c) => card([-1.6, -1.1, 1.6, 1.1], mat([-0.45, 0.85], pmCol(a, b, c).map((v) => [v]), 'given', 24))) }),
  truth: ({ a, b, cards }) => cards.map((c, k) => (pmMakes(a, b, c) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([4.6, -0.3], 'a G₁ + b G₂', 18), truthText([4.6, -0.9], 'a, b ≥ 0', 16), truthText([4.6, -1.5], 'τ must match', 16)],
  hints: ({ a, b }) => [
    [ring(a.p, 0.4), ring(b.p, 0.4)],
    [note([-4.6, 0.1], 'pushes can’t pull', 15)],
    [note([-4.6, -0.5], 'weights a, b ≥ 0', 15)],
    [note([-4.6, -1.1], 'forces, then τ', 15)],
  ],
  misconceptions: [
    { test: (p, { cards }) => (p as number[]).some((k) => cards[k]!.dt === 0 && (cards[k]!.x < 0 || cards[k]!.y < 0)), hint: () => [note([4.6, -2.1], 'that needs a pull', 15)] },
    { test: (p, { cards }) => (p as number[]).some((k) => cards[k]!.dt !== 0), hint: () => [note([4.6, -2.1], 'check the τ row', 15)] },
  ],
});
P.push(fourthPush, triPick, posMix);

// ═════════════ 20. hull contains the origin ═════════════
// kinds: 0 strictly inside, 1 origin outside, 2 origin on an edge, 3 flat (all on a line through 0)
const HULL_OK = [true, false, false, false];
const hullPts = (k: number, r: Rng): V2[] => {
  const a = r.int(0, 11) * 30, R = () => r.pick([0.8, 1, 1.2]);
  if (k === 0) return [mulP(u(a), R()), mulP(u(a + 120 + r.pick([-15, 0, 15])), R()), mulP(u(a + 240 + r.pick([-15, 0, 15])), R())];
  if (k === 1) { const sh = mulP(u(a), 0.75); return [addP(sh, mulP(u(a), 0.75)), addP(sh, mulP(u(a + 100), 0.6)), addP(sh, mulP(u(a - 100), 0.6))]; }
  if (k === 2) return [mulP(u(a), R()), mulP(u(a + 180), R()), mulP(u(a + 90 + r.pick([-20, 0, 20])), R())];
  return [mulP(u(a), R()), mulP(u(a + 180), R()), mulP(u(a), 0.4)];
};
const hullCard = (ps: V2[]): Scene2 => card([-1.9, -1.6, 1.9, 1.6], seg([-1.6, 0], [1.6, 0], 'fixed', 1), seg([0, -1.5], [0, 1.5], 'fixed', 1),
  poly(ccwPts(ps.map((p) => p)), 'accent', true, 1.5), ...ps.map((p) => pt(p, 'accent', undefined, 6)), circ([0, 0], 0.09, 'given', true));
const hullPick = defineProbe<{ sets: V2[][]; kinds: number[] }, number[]>({
  id: 'grasp.hull-contains-origin/wraps-origin', concept: 'grasp.hull-contains-origin', pattern: 'pick-picture', prompt: 'Which hulls hold the origin strictly inside?', difficulty: 2,
  generate: (r) => { for (;;) { const kinds = Array.from({ length: 4 }, () => r.pick([0, 0, 1, 2, 3])); const t = kinds.filter((k) => HULL_OK[k]).length; if (t >= 1 && t <= 3 && new Set(kinds).size >= 3) return { kinds, sets: kinds.map((k) => hullPts(k, r).map(clP)) }; } },
  scene: () => scene2([-5, -1.9, 5, 1.9], seg([-1.8, 0], [1.8, 0], 'fixed', 1.2), seg([0, -1.6], [0, 1.6], 'fixed', 1.2), txt([1.9, -0.3], 'f_x', 'fixed', 14), txt([0.35, 1.6], 'f_y', 'fixed', 14),
    circ([0, 0], 0.1, 'given', true), txt([-0.4, -0.35], '0', 'given', 15), txt([-3.8, 1.5], 'dots: columns', 'accent', 16), txt([3.8, 1.5], 'wrench space R²', 'given', 15), txt([3.8, 1.0], 'disk around 0?', 'given', 15)),
  widget: ({ sets }) => ({ k: 'pick', options: sets.map(hullCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (HULL_OK[k] ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -1.6], 'room all around', 16)],
  hints: () => [
    [ring([0, 0], 0.35)],
    [note([-3.8, 0.9], 'look at 0', 15)],
    [note([-3.8, 0.3], 'edge: fails', 15)],
    [note([-3.8, -0.3], 'flat: fails', 15)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => (p as number[]).some((i) => kinds[i] === 2), hint: () => [note([3.8, -1.4], 'on the edge: no disk', 15)] },
    { test: (p, { kinds }) => (p as number[]).some((i) => kinds[i] === 3), hint: () => [note([3.8, -1.4], 'a line has no inside', 15)] },
    { test: (p, { kinds }) => (p as number[]).some((i) => kinds[i] === 1), hint: () => [note([3.8, -1.4], '0 lies outside one', 15)] },
  ],
});

// flat hull in 3D: four columns share one coordinate plane; which wrench escapes?
const FLAT_CAP = ['pure twist', 'push along x', 'push along y', 'none escapes'];
const flatHull = defineProbe<{ plane: number; a: number; order: number[] }, number>({
  id: 'grasp.hull-contains-origin/flat-hull', concept: 'grasp.hull-contains-origin', pattern: 'pick-picture', prompt: 'Which wrench does this flat hull miss?', difficulty: 3,
  generate: (r) => ({ plane: r.int(0, 2), a: r.int(0, 5) * 15, order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ plane, a }) => {
    // plane 0: τ = 0 (points in f_x,f_y) · 1: f_x = 0 (points in f_y,τ) · 2: f_y = 0 (points in f_x,τ)
    const ang = [a, a + 90, a + 180, a + 270].map((d) => u(d + 10 * Math.sin(d)));
    const at = (q: V2): V3 => (plane === 0 ? [q[0] * 1.2, q[1] * 1.2, 0] : plane === 1 ? [0, q[0] * 1.2, q[1] * 1.2] : [q[0] * 1.2, 0, q[1] * 1.2]);
    const P3s = ang.map(at), nrm: V3 = plane === 0 ? [0, 0, 1] : plane === 1 ? [1, 0, 0] : [0, 1, 0];
    return scene3([
      { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], length: 3.6, role: 'fixed', solid: true }, { k: 'axis3', point: [0, 0, 0], dir: [0, 1, 0], length: 3.6, role: 'fixed', solid: true }, { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 3.6, role: 'fixed', solid: true },
      { k: 'text3', at: [1.9, 0, 0], text: 'f_x', role: 'fixed' }, { k: 'text3', at: [0, 1.9, 0], text: 'f_y', role: 'fixed' }, { k: 'text3', at: [0, 0, 1.85], text: 'τ', role: 'fixed' },
      { k: 'plane3', point: [0, 0, 0], normal: nrm, size: 3, role: 'fixed', opacity: 0.15 },
      { k: 'path3', pts: P3s, closed: true, role: 'accent', width: 2.5 }, ...P3s.map((p): El3 => ({ k: 'point3', at: p, role: 'accent', size: 0.07 })),
      { k: 'point3', at: [0, 0, 0], role: 'given', size: 0.05 },
    ], { distance: 7.5, target: [0, 0, 0.1] });
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(FLAT_CAP[k]!, 22)) }),
  truth: ({ plane, order }) => order.indexOf(plane === 0 ? 0 : plane === 1 ? 1 : 2),
  reveal: ({ plane }) => [{ k: 'arrow3', from: [0, 0, 0], to: plane === 0 ? [0, 0, 1.6] : plane === 1 ? [1.6, 0, 0] : [0, 1.6, 0], role: 'truth', width: 4 }, { k: 'text3', at: plane === 0 ? [0.3, 0, 1.7] : plane === 1 ? [1.7, 0, 0.3] : [0, 1.7, 0.3], text: 'escapes', role: 'truth' }],
  hints: ({ plane }) => [
    [ring3([0, 0, 0], 0.3)],
    [note3([-1.4, 1.4, 1.5], 'hull is flat')],
    [{ k: 'arrow3', from: [0, 0, 0], to: plane === 0 ? [0, 0, 1.3] : plane === 1 ? [1.3, 0, 0] : [0, 1.3, 0], role: 'hint' }],
    [note3([1.6, -1.6, 0.9], 'off the plane')],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 3, hint: () => [note3([1.6, -1.6, -1.0], 'flat: nothing off it')] },
  ],
});

// place a third column so the hull wraps the origin
const thirdCol = defineProbe<{ a: number; b: number; ra: number; rb: number }, V2>({
  id: 'grasp.hull-contains-origin/third-column', concept: 'grasp.hull-contains-origin', pattern: 'place-point', prompt: 'Place column 3 so the hull wraps 0.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.int(0, 23) * 15, b = a + r.sign() * r.pick([60, 75, 90]), ra = r.pick([1.2, 1.6]), rb = r.pick([1.2, 1.6]);
      const t = mulP(unitP(addP(u(a), u(b))), -1.6), w = addP(t, [1.5, -1.5]);
      if (!posSpan2([u(a), u(b), w], 6) && Math.abs(t[0]) < 3.5 && Math.abs(t[1]) < 1.8) return { a, b, ra, rb };
    }
  },
  scene: ({ a, b, ra, rb }) => scene2([-5.4, -2.5, 5.4, 2.5], grid(0.5, 2), pt(mulP(u(a), ra), 'accent', 'G₁', 8), pt(mulP(u(b), rb), 'accent', 'G₂', 8),
    seg(mulP(u(a), ra), mulP(u(b), rb), 'accent', 1.5, true), circ([0, 0], 0.1, 'given', true), txt([-4.2, 2.1], 'columns as dots', 'given', 15), txt([4.2, 2.1], 'f_x, f_y plane', 'given', 15)),
  widget: ({ a, b }) => ({ k: 'point', start: clP(mulP(unitP(addP(u(a), u(b))), 2.2)), snap: 0.05 }),
  truth: ({ a, b }) => clP(mulP(unitP(addP(u(a), u(b))), -1.6)),
  judge: (q, { a, b }) => { const ok = lenP(q as V2) > 0.3 && posSpan2([u(a), u(b), q as V2], 6); return { ok, err: ok ? 0 : 1 }; },
  reveal: ({ a, b, ra, rb }) => { const t = mulP(unitP(addP(u(a), u(b))), -1.6); return [poly([mulP(u(a), ra), mulP(u(b), rb), t], 'truth', false, 2), truthPoint(t, 'G₃')]; },
  hints: ({ a, b }) => [
    [ring([0, 0], 0.35)],
    [nudge([0, 0], mulP(unitP(addP(u(a), u(b))), -1.2), 'this way')],
    [seg([0, 0], mulP(u(a + 180), 3), 'hint', 1.5, true), seg([0, 0], mulP(u(b + 180), 3), 'hint', 1.5, true)],
    [note([-4.2, 1.5], 'between the dashes', 15)],
  ],
  misconceptions: [
    { test: (q, { a, b }) => posSpan2([u(a), u(b), q as V2], 0) && !posSpan2([u(a), u(b), q as V2], 6), hint: () => [note([4.2, -2.0], 'too close to an edge', 15)] },
    { test: (q, { a, b }) => dotP(q as V2, addP(u(a), u(b))) > 0, hint: () => [note([4.2, -2.0], 'same side as G₁, G₂', 15)] },
  ],
});
P.push(hullPick, flatHull, thirdCol);

// ═════════════ 21. the one-sided plane test ═════════════
const modPi = (x: number) => ((x % PI) + PI) % PI;
const lineErr = (a: number, b: number) => { const d = modPi(a - b); return Math.min(d, PI - d); };
const turnLine = defineProbe<{ a: number; sp: number; offs: number[] }, number>({
  id: 'grasp.one-sided-plane-test/turn-line', concept: 'grasp.one-sided-plane-test', pattern: 'set-angle', prompt: 'Turn the line: all arrows one side.', difficulty: 2,
  generate: (r) => ({ a: r.int(0, 23) * 15, sp: r.pick([120, 135, 150]), offs: [0, r.pick([0.3, 0.45]), r.pick([0.55, 0.7]), 1] }),
  scene: ({ a, sp, offs }) => scene2([-5.4, -2.6, 5.4, 2.6], circ([0, 0], 0.08, 'given', true),
    ...offs.map((o, i) => arr([0, 0], mulP(u(a + o * sp), 1.9), 'accent', `G_${i + 1}`, 3)),
    txt([-4.3, 2.2], 'column arrows', 'accent', 16), txt([4.3, 2.2], 'line through 0', 'given', 16)),
  widget: ({ a, sp }) => ({ k: 'angle', center: [0, 0], radius: 2.3, start: (a + sp / 2) * D, snap: D }),
  truth: ({ a, sp }) => (a + sp / 2 + 90) * D,
  live: (_i, p) => (typeof p === 'number' ? [seg(mulP(u(p / D), 2.5), mulP(u(p / D + 180), 2.5), 'given', 2, true)] : []),
  judge: (p, { a, sp }) => { const e = lineErr(p as number, (a + sp / 2 + 90) * D); return { ok: e <= ((180 - sp) / 2 - 3) * D, err: e }; },
  reveal: ({ a, sp }) => [seg(mulP(u(a + sp / 2 + 90), 2.5), mulP(u(a + sp / 2 - 90), 2.5), 'truth', 3), truthText([4.3, 1.5], 'all one side', 16)],
  hints: ({ a, sp }) => [
    [ring(mulP(u(a), 1.9), 0.35), ring(mulP(u(a + sp), 1.9), 0.35)],
    [note([-4.3, 1.6], 'outer arrows matter', 15)],
    [arcE([0, 0], 1.1, a + sp - 180, a, 'hint', 'line here')],
    [seg([0, 0], mulP(u(a + sp / 2), 2.4), 'hint', 1.5, true), note(mulP(u(a + sp / 2), 2.4), 'line ⟂ this', 15)],
  ],
  misconceptions: [
    { test: (p, { a, sp }) => lineErr(p as number, (a + sp / 2) * D) < 25 * D, hint: () => [note([4.3, -2.2], 'that cuts the arrows', 15)] },
  ],
});

const dotSigns = defineProbe<{ v: number; gs: number[] }, number[]>({
  id: 'grasp.one-sided-plane-test/dot-signs', concept: 'grasp.one-sided-plane-test', pattern: 'pick-picture', prompt: 'For which columns is v·G positive?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const v = r.int(0, 23) * 15, gs = Array.from({ length: 4 }, () => r.int(0, 23) * 15);
      const okAng = gs.every((g) => Math.abs(Math.abs(wrapD(g - v)) - 90) > 20) && new Set(gs).size === 4 && gs.every((g, i) => gs.every((h, j) => i === j || Math.abs(wrapD(g - h)) > 25));
      const k = gs.filter((g) => Math.cos((g - v) * D) > 0).length;
      if (okAng && k >= 1 && k <= 3) return { v, gs };
    }
  },
  scene: ({ v, gs }) => scene2([-5.4, -2.6, 5.4, 2.6], seg(mulP(u(v + 90), 2.4), mulP(u(v - 90), 2.4), 'fixed', 1.5, true),
    arr([0, 0], mulP(u(v), 1.3), 'given', 'v', 4), ...gs.map((g, i) => arr([0, 0], mulP(u(g), 2.0), 'accent', `G_${i + 1}`, 3)), txt([-4.3, 2.2], 'dashed: v·G = 0', 'given', 15)),
  widget: ({ gs }) => ({ k: 'pick', options: gs.map((_, i) => textCard(`G_${i + 1}`, 30, 'accent')) }),
  truth: ({ v, gs }) => gs.map((g, i) => (Math.cos((g - v) * D) > 0 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ v }) => [poly([mulP(u(v + 90), 2.4), mulP(u(v - 90), 2.4), addP(mulP(u(v - 90), 2.4), mulP(u(v), 2.4)), addP(mulP(u(v + 90), 2.4), mulP(u(v), 2.4))], 'truth', true, 0), truthText([4.3, 2.2], 'v’s side: +', 18)],
  hints: ({ v }) => [
    [ring(mulP(u(v), 1.3), 0.35)],
    [note([-4.3, 1.6], 'same side as v', 15)],
    [nudge(mulP(u(v), 1.4), mulP(u(v), 2.3), 'positive side')],
    [note([-4.3, 1.0], 'angle < 90°', 15)],
  ],
  misconceptions: [
    { test: (p, { v, gs }) => (p as number[]).some((i) => Math.cos((gs[i]! - v) * D) < 0), hint: () => [note([4.3, -2.2], 'that one is behind v', 15)] },
  ],
});

const binom = (n0: number, k: number) => { let c = 1; for (let i = 0; i < k; i++) c = (c * (n0 - i)) / (i + 1); return Math.round(c); };
const pcTip = (k: number, i: number): V2 => addP([-2.6, -0.2], mulP(u(20 + (i * 320) / k), 1.4));
/** Every chord between two column tips: one candidate v per pair. */
const pcChords = (k: number, role: Role, dash: boolean): El2[] =>
  Array.from({ length: k }, (_, i) => Array.from({ length: i }, (_, j) => seg(pcTip(k, j), pcTip(k, i), role, 1.5, dash))).flat();
const planeCount = defineProbe<{ k: number; p: number }, number>({
  id: 'grasp.one-sided-plane-test/count-planes', concept: 'grasp.one-sided-plane-test', pattern: 'count', prompt: 'How many candidate v must be tried?', difficulty: 2,
  generate: (r) => { const p = r.pick([2, 3, 3]); return { p, k: p === 3 ? r.pick([4, 5, 6]) : r.pick([3, 4, 5]) }; },
  scene: ({ k, p }) => scene2([-5, -2.2, 5, 2.2], ...Array.from({ length: k }, (_, i) => arr([-2.6, -0.2], addP([-2.6, -0.2], mulP(u(20 + (i * 320) / k), 1.4)), 'accent', `G_${i + 1}`, 3)),
    txt([1.9, 1.2], `${k} columns`, 'accent', 24), txt([1.9, 0.3], `wrench space R^${p}`, 'given', 22), txt([1.9, -0.6], 'v ⟂ p − 1 columns', 'given', 16)),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ k, p }) => binom(k, p - 1),
  reveal: ({ k, p }) => p === 3
    ? [...pcChords(k, 'truth', false), truthText([1.9, -1.5], `${k}·${k - 1}/2 = ${binom(k, 2)}`, 22)]
    : [truthText([1.9, -1.5], `one per column: ${k}`, 22)],
  hints: ({ k, p }) => [
    [box([1.9, -0.6], 4.0, 0.6)],
    [note([1.9, -1.4], `pick ${p - 1} column${p > 2 ? 's' : ''}`, 15)],
    p === 3 ? [seg(pcTip(k, 0), pcTip(k, 1), 'hint', 2.5), note(addP(mulP(addP(pcTip(k, 0), pcTip(k, 1)), 0.5), [0.6, 0.1]), 'one v', 14)] : [note([1.9, -1.9], 'order doesn’t matter', 15)],
    p === 3 ? pcChords(k, 'hint', true) : [note([-2.6, 1.8], `${k} columns`, 18)],
  ],
  misconceptions: [
    { test: (v, { k, p }) => v === binom(k, p) && binom(k, p) !== binom(k, p - 1), hint: () => [note([-2.6, -1.9], 'choose p − 1, not p', 15)] },
    { test: (v, { k, p }) => p === 3 && v === k * (k - 1), hint: () => [note([-2.6, -1.9], 'pairs, not ordered picks', 15)] },
  ],
});
P.push(turnLine, dotSigns, planeCount);

// ═════════════ 22. four pushes on a rectangle ═════════════
// rectangle x ∈ [−3, 3], y ∈ [−2.4, 0]; centre c = (0, −1.2). Left push +x at height dl above c, right push −x at dr, bottom push +y at x3, top push −y at x4.
const RC: V2 = [0, -1.2];
const rectPushes = (dl: number, dr: number, x3: number, x4: number | null, role: Role = 'accent', L = 1.0): El2[] => [
  arr([-3 - L, RC[1] + dl], [-3, RC[1] + dl], role, undefined, 3.5), arr([3 + L, RC[1] + dr], [3, RC[1] + dr], role, undefined, 3.5),
  arr([x3, -2.4 - L], [x3, -2.4], role, undefined, 3.5), ...(x4 === null ? [] : [arr([x4, L], [x4, 0], role, undefined, 3.5)]),
];
const offsetInterval = defineProbe<{ dl: number; dr: number; x3: number }, [number, number]>({
  id: 'grasp.four-push-rectangle/top-push-range', concept: 'grasp.four-push-rectangle', pattern: 'mark-interval', prompt: 'Mark where push 4 makes it hold.', difficulty: 3,
  generate: (r) => { for (;;) { const dl = r.pick([-0.8, -0.4, 0, 0.4, 0.8]), dr = r.pick([-0.8, -0.4, 0, 0.4, 0.8]), x3 = r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]); if (dl !== dr) return { dl, dr, x3 }; } },
  scene: ({ dl, dr, x3 }) => scene2([-6, -3.7, 6, 1.6], poly([[-3, -2.4], [3, -2.4], [3, 0], [-3, 0]], 'given', true, 2.5), pt(RC, 'given', 'c', 5), ...rectPushes(dl, dr, x3, null),
    seg([-3, 0], [3, 0], 'given', 3), txt([-4.8, 1.2], 'smooth pushes', 'given', 15), txt([4.8, 1.2], 'push 4: top', 'accent', 15), txt([4.8, 0.7], 'pressing down', 'accent', 14)),
  widget: () => ({ k: 'interval', min: -3, max: 3, step: 0.25 }),
  truth: ({ dl, dr, x3 }) => (dr - dl > 0 ? [x3, 3] : [-3, x3]),
  judge: (p, { dl, dr, x3 }) => { const [a, b] = p as [number, number], [c, d] = dr - dl > 0 ? [x3, 3] : [-3, x3]; const e = Math.max(Math.abs(a - c), Math.abs(b - d)); return { ok: e <= 0.3, err: e }; },
  reveal: ({ dl, dr, x3 }) => [{ k: 'interval', a: dr - dl > 0 ? x3 : -3, b: dr - dl > 0 ? 3 : x3, y: 0.35, role: 'truth', openA: dr - dl > 0, openB: dr - dl < 0 }, truthText([0, 1.2], 'twists both ways', 16)],
  hints: ({ dl, dr, x3 }) => [
    [ring([-3, RC[1] + dl], 0.4), ring([3, RC[1] + dr], 0.4)],
    [note([-4.8, 0.6], `sides: ${dr - dl > 0 ? 'CCW' : 'CW'}`, 15)],
    [note([-4.8, 0.0], 'other pair: opposite', 15)],
    [seg([x3, -2.4], [x3, 0.3], 'hint', 1.5, true), mark([x3, 0], 'above push 3')],
  ],
  misconceptions: [
    { test: (p, { dl, dr, x3 }) => { const [a, b] = p as [number, number], [c, d] = dr - dl > 0 ? [-3, x3] : [x3, 3]; return Math.max(Math.abs(a - c), Math.abs(b - d)) <= 0.3; }, hint: () => [note([4.8, -3.3], 'that adds the same twist', 15)] },
  ],
});

// which disturbance escapes? kind 0: all through c · 1: all four moments one sense s · 2: the pairs twist opposite ways
// (force-closure) · 3: single moments mixed, but both pairs net the same sense s. Columns about c: (n, p × n).
type EscCard = { t: 'twist'; s: number } | { t: 'push'; f: number; o: number } | { t: 'none' };
type EscI = { kind: number; s: number; tup: [number, number, number, number]; cards: EscCard[]; order: number[] };
/** Push on face f of the rectangle (0 top, 1 right, 2 bottom, 3 left) at offset o from the face's middle; p relative to c. */
const RFACE = (f: number, o: number): { p: V2; nn: V2 } => (f === 0 ? { p: [o, 1.2], nn: [0, -1] } : f === 1 ? { p: [3, o], nn: [-1, 0] } : f === 2 ? { p: [o, -1.2], nn: [0, 1] } : { p: [-3, o], nn: [1, 0] });
const rectCols = ([dl, dr, x3, x4]: readonly number[]): W3[] => [[1, 0, -dl!], [-1, 0, dr!], [0, 1, x3!], [0, -1, -x4!]];
const rectTaus = (t: readonly number[]) => rectCols(t).map((c) => c[2]);
const escW = (c: EscCard): W3 | null => (c.t === 'twist' ? [0, 0, c.s] : c.t === 'push' ? col3(RFACE(c.f, c.o).p, RFACE(c.f, c.o).nn) : null);
/** Does this disturbance escape? (the pushes cannot make −w.) */
const escapes = (c: EscCard, tup: readonly number[]) => { const w = escW(c); return w !== null && !inCone3([-w[0], -w[1], -w[2]], rectCols(tup)); };
/** The one right card: the only escaping disturbance, or 'nothing escapes'. −1 if not unique. */
const escAnswer = (cards: readonly EscCard[], tup: readonly number[]) => {
  const e = cards.map((c, i) => (escapes(c, tup) ? i : -1)).filter((i) => i >= 0);
  return e.length === 1 ? e[0]! : e.length === 0 ? cards.findIndex((c) => c.t === 'none') : -1;
};
const ESC_K = 0.4, EC0: V2 = [0, 0.15];
const escCard = (c: EscCard, kind: number): Scene2 => {
  const P2 = (q: V2): V2 => addP(EC0, mulP(q, ESC_K));
  if (c.t === 'none') return textCard('nothing escapes', 20);
  const els: El2[] = [poly(rectPts(6 * ESC_K, 2.4 * ESC_K, EC0), 'fixed', true, 1.2), pt(EC0, 'given', undefined, 4)];
  if (c.t === 'twist') els.push(...moment(EC0, c.s, 'accent', undefined, 0.38), txt([0, -1.25], kind === 0 ? 'twist' : c.s > 0 ? 'CCW twist' : 'CW twist', 'given', 14));
  else {
    const { p, nn } = RFACE(c.f, c.o), q = P2(p);
    els.push(seg(subP(q, mulP(nn, 0.6)), addP(q, mulP(nn, c.f % 2 ? 2.9 : 1.2)), 'fixed', 1, true), arr(subP(q, mulP(nn, 0.65)), q, 'accent', undefined, 3), pt(q, 'accent', undefined, 4),
      txt([0, -1.25], 'push', 'given', 14));
  }
  return card([-2, -1.5, 2, 1.4], ...els);
};
/** Small curls at the four push points: each push's own turning sense about c. */
const pushCurls = (tup: readonly number[], role: Role): El2[] => {
  const [dl, dr, x3, x4] = tup, ts = rectTaus(tup), at: V2[] = [[-3.55, RC[1] + dl! - 0.45], [3.55, RC[1] + dr! - 0.45], [x3! + 0.45, -2.95], [x4! + 0.45, 0.55]];
  return at.flatMap((q, i) => moment(q, ts[i]!, role, undefined, 0.28));
};
/** The net twist of each opposite pair (sides, top + bottom), drawn beside c. */
const pairCurls = (lr: number, bt: number, role: Role): El2[] => [
  ...moment(addP(RC, [-1.6, 0.1]), lr, role, undefined, 0.42), { k: 'text', at: addP(RC, [-1.6, -0.6]), text: 'sides', role, size: 13 },
  ...moment(addP(RC, [1.6, 0.1]), bt, role, undefined, 0.42), { k: 'text', at: addP(RC, [1.6, -0.6]), text: 'top + bottom', role, size: 13 },
];
const escapeChoice = defineProbe<EscI, number>({
  id: 'grasp.four-push-rectangle/what-escapes', concept: 'grasp.four-push-rectangle', pattern: 'pick-picture', prompt: 'Which disturbance does this grasp not resist?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick([0, 1, 1, 2, 2, 3, 3]), s = r.sign(), M = (xs: number[]) => r.sign() * r.pick(xs);
    for (;;) {
      let tup: [number, number, number, number];
      if (kind === 0) tup = [0, 0, 0, 0];
      else if (kind === 1) tup = [-s * r.pick([0.4, 0.6, 0.8]), s * r.pick([0.4, 0.6, 0.8]), s * r.pick([0.8, 1.2, 1.6]), -s * r.pick([0.8, 1.2, 1.6])];
      else tup = [M([0.4, 0.6, 0.8]), M([0.4, 0.6, 0.8]), M([0.8, 1.2, 1.6, 2.0]), M([0.8, 1.2, 1.6, 2.0])];
      const lr = tup[1] - tup[0], bt = tup[2] - tup[3], ts = rectTaus(tup);
      if (kind >= 2 && (Math.abs(lr) < 0.39 || Math.abs(bt) < 0.39)) continue;
      if (kind === 2 && !(lr * bt < 0 && posSpan3(rectCols(tup)))) continue;
      if (kind === 3 && !(Math.sign(lr) === s && Math.sign(bt) === s && ts.some((t) => t * s < 0))) continue;
      let cards: EscCard[];
      if (kind === 0) { const fs = r.shuffle([0, 1, 2, 3]); cards = [{ t: 'twist', s: r.sign() }, { t: 'push', f: fs[0]!, o: 0 }, { t: 'push', f: fs[1]!, o: 0 }, { t: 'none' }]; }
      else {
        const f = kind === 2 ? r.int(0, 3) : r.pick([1, 3]), m = r.pick([0.6, 0.8]);
        const o = kind === 2 ? r.pick([0, f % 2 ? 0.6 : 0.8, f % 2 ? -0.6 : -0.8]) : f === 1 ? -s * m : s * m;
        cards = [{ t: 'twist', s: 1 }, { t: 'twist', s: -1 }, { t: 'push', f, o }, { t: 'none' }];
      }
      if (escAnswer(cards, tup) < 0) continue;
      return { kind, s, tup, cards, order: r.shuffle([0, 1, 2, 3]) };
    }
  },
  scene: ({ kind, tup }) => scene2([-6, -3.7, 6, 1.6], poly([[-3, -2.4], [3, -2.4], [3, 0], [-3, 0]], 'given', true, 2.5), pt(RC, 'given', 'c', 5), ...rectPushes(...tup),
    ...(kind === 0 ? [seg([-3, RC[1]], [3, RC[1]], 'fixed', 1, true), seg([0, -2.4], [0, 0], 'fixed', 1, true)] : []), txt([-4.8, 1.2], 'smooth pushes', 'given', 15)),
  widget: ({ kind, cards, order }) => ({ k: 'choice', options: order.map((k) => escCard(cards[k]!, kind)) }),
  truth: ({ cards, tup, order }) => order.indexOf(escAnswer(cards, tup)),
  reveal: ({ kind, s, tup }) => {
    const lr = tup[1] - tup[0], bt = tup[2] - tup[3];
    if (kind === 2) return [...pairCurls(lr, bt, 'truth'), truthText([0, 1.15], 'force-closure', 18)];
    return [...moment(RC, s, 'truth', 'escapes', 0.6), ...(kind === 3 ? pairCurls(lr, bt, 'truth') : []), truthText([0, 1.15], kind === 0 ? 'no lever' : `pushes twist ${s > 0 ? 'CCW' : 'CW'}`, 16)];
  },
  hints: ({ kind, s, tup }) => {
    const lr = tup[1] - tup[0], bt = tup[2] - tup[3];
    return [
      [ring(RC, 0.5)],
      [note([4.8, 1.2], 'moments about c', 15), ...(kind === 0 ? [] : pushCurls(tup, 'hint'))],
      kind === 0 ? [note([4.8, 0.6], 'all zero', 15)]
        : kind === 1 ? [note([4.8, 0.6], `all ${s > 0 ? 'CCW' : 'CW'}`, 15)]
          : [note([4.8, 0.6], kind === 2 ? 'pairs twist opposite' : `both pairs ${s > 0 ? 'CCW' : 'CW'}`, 15), ...pairCurls(lr, bt, 'hint')],
      [note([4.8, 0.0], 'which twist unbalanced?', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { kind, cards, order }) => kind !== 2 && cards[order[p]!]!.t === 'none', hint: ({ kind }) => [note([4.8, -3.3], kind === 3 ? 'both pairs turn same way' : 'check the turning sense', 15)] },
    { test: (p, { kind, s, cards, order }) => (kind === 1 || kind === 3) && cards[order[p]!]!.t === 'twist' && (cards[order[p]!] as { s: number }).s === -s, hint: () => [note([4.8, -3.3], 'contacts can cancel that', 15)] },
    { test: (p, { kind, cards, order }) => kind !== 2 && cards[order[p]!]!.t === 'push', hint: ({ kind }) => [note([4.8, -3.3], kind === 0 ? 'forces are covered' : 'contacts balance that push', 15)] },
    { test: (p, { kind, cards, order }) => kind === 2 && cards[order[p]!]!.t !== 'none', hint: () => [note([4.8, -3.3], 'pairs twist opposite ways', 15)] },
  ],
});

// moment entry of push 1 (offset a from the centre line)
const FACE_NAME = ['top', 'right', 'bottom', 'left'];
const pushOneMoment = defineProbe<{ face: number; a: number }, number>({
  id: 'grasp.four-push-rectangle/moment-entry', concept: 'grasp.four-push-rectangle', pattern: 'set-value', prompt: 'Set the moment entry of push 1.', difficulty: 2,
  generate: (r) => { const face = r.int(0, 3); return { face, a: face % 2 ? r.pick([-0.8, -0.6, -0.4, 0.4, 0.6, 0.8]) : r.pick([-1.6, -1.2, -0.8, 0.8, 1.2, 1.6]) }; },
  scene: ({ face, a }) => {
    const { p, nn } = facePt(face, a, 4.4, 2.2), along: V2 = face % 2 ? [0, 1] : [1, 0], foot = mulP(along, 0);
    return scene2([-5.6, -2.6, 5.6, 2.6], poly(rectPts(4.4, 2.2), 'given', true, 2.5), oFrame([0, 0], 'c', 0.4), seg(mulP(along, -2.6), mulP(along, 2.6), 'fixed', 1, true),
      arr(subP(p, mulP(nn, 1.1)), p, 'accent', 'push 1', 3.5), seg(addP(foot, mulP(nn, -0.0)), mulP(along, a), 'accent', 2), txt(addP(mulP(along, a / 2), mulP(perpP(along), face % 2 ? 0.3 : -0.3)), `a = ${n(Math.abs(a))}`, 'accent', 15),
      txt([-4.5, 2.2], `push on ${FACE_NAME[face]}`, 'given', 15), txt([4.5, 2.2], 'unit push', 'given', 15), txt([4.5, 1.7], 'τ CCW +', 'given', 14));
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ face, a }) => { const { p, nn } = facePt(face, a, 4.4, 2.2); return cl(tauOf(p, nn)); },
  tolerance: 0.06,
  reveal: ({ face, a }) => { const { p, nn } = facePt(face, a, 4.4, 2.2), t = tauOf(p, nn); return [...moment([0, 0], t, 'truth', undefined, 0.6), truthText([4.5, 1.0], `τ = ${n(t)}`, 22)]; },
  hints: ({ face, a }) => {
    const { p, nn } = facePt(face, a, 4.4, 2.2);
    return [
      [ring(p, 0.4)],
      [seg(subP(p, mulP(nn, 3)), addP(p, mulP(nn, 3)), 'hint', 1.5, true), note([-4.5, 1.6], 'line of action', 15)],
      [note([-4.5, 1.0], `lever = ${n(Math.abs(a))}`, 15)],
      [note([-4.5, 0.4], 'τ = p_x f_y − p_y f_x', 15)],
    ];
  },
  misconceptions: [
    { test: (v, { face, a }) => { const { p, nn } = facePt(face, a, 4.4, 2.2); return Math.abs(v + tauOf(p, nn)) < 0.06; }, hint: () => [note([4.5, -2.2], 'flip the sign', 15)] },
    { test: (v, { face }) => Math.abs(Math.abs(v) - (face % 2 ? 2.2 : 1.1)) < 0.06, hint: () => [note([4.5, -2.2], 'lever is the offset', 15)] },
  ],
});
P.push(offsetInterval, escapeChoice, pushOneMoment);

// ═════════════ 23. friction cone = two edge pushes ═════════════
const C2: V2 = [0, -2.0];
const edgeWeight = defineProbe<{ mu: number; w1: number; w2: number }, number>({
  id: 'grasp.friction-cone-edges/edge-weight', concept: 'grasp.friction-cone-edges', pattern: 'set-value', prompt: 'Set the weight w₁ on edge e₁.', difficulty: 3,
  generate: (r) => { for (;;) { const mu = r.pick([0.5, 1]), w1 = r.pick([0.5, 1, 1.5, 2]), w2 = r.pick([0.5, 1, 1.5, 2]); if (w1 !== w2 && w1 + w2 <= 3) return { mu, w1, w2 }; } },
  scene: ({ mu, w1, w2 }) => {
    const e1: V2 = [-mu, 1], e2: V2 = [mu, 1], f = addP(mulP(e1, w1), mulP(e2, w2));
    return scene2([-5.6, -2.5, 5.6, 2.6], coneEl(C2, [0, 1], mu, 4.4), poly(rectPts(7, 0.4, addP(C2, [0, -0.2])), 'given', true, 1.5),
      arr(C2, addP(C2, e1), 'given', 'e₁', 3), arr(C2, addP(C2, e2), 'given', 'e₂', 3), arr(C2, addP(C2, f), 'accent', 'f', 3.5),
      txt([-4.4, 2.1], `μ = ${n(mu)}`, 'given', 20), txt([4.4, 2.1], `f = ${vt(f)}`, 'accent', 20), txt([-4.4, 1.5], `e₁ = (−${n(mu)}, 1)`, 'given', 15), txt([-4.4, 1.0], `e₂ = (${n(mu)}, 1)`, 'given', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ w1 }) => w1,
  tolerance: 0.13,
  reveal: ({ mu, w1, w2 }) => { const e1: V2 = [-mu, 1], a = addP(C2, mulP(e1, w1)); return [truthArrow(C2, a, `${n(w1)} e₁`), seg(a, addP(a, mulP([mu, 1], w2)), 'truth', 2, true)]; },
  hints: ({ mu, w1, w2 }) => {
    const f = addP(mulP([-mu, 1], w1), mulP([mu, 1], w2));
    return [
      [ring(addP(C2, f), 0.35)],
      [seg(addP(C2, f), addP(addP(C2, f), mulP([mu, 1], -2.5)), 'hint', 1.5, true), note([4.4, 1.4], 'back along e₂', 15)],
      [note([4.4, 0.8], `w₁ + w₂ = ${n(f[1])}`, 15)],
      [note([4.4, 0.2], `w₂ − w₁ = ${n(f[0] / mu)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, { w1, w2 }) => Math.abs(v - w2) < 0.13, hint: () => [note([4.4, -0.5], 'that is w₂', 15)] },
    { test: (v, { mu, w1, w2 }) => Math.abs(v - (w1 + w2)) < 0.13, hint: () => [note([4.4, -0.5], 'split between two edges', 15)] },
  ],
});

// two fingers with μ = 0.5 on a block; which grasps hold (edge pushes positively span)?
const EMU = 0.5;
const grasp2Holds = (a: Push, b: Push, mu = EMU) => posSpan3([...edgeCols(a.p, a.nn, mu), ...edgeCols(b.p, b.nn, mu)]);
const g2Card = (a: Push, b: Push, mu = EMU, W = 4, H = 2.4): Scene2 => card([-3, -2, 3, 2], poly(rectPts(W, H), 'given', true, 2),
  ...[a, b].flatMap((q) => [coneEl(q.p, q.nn, mu, 1.0), ...coneEdges(q.nn, mu).map((e) => arr(q.p, addP(q.p, mulP(e, 0.9)), 'accent', undefined, 2.5)), ...finger(q.p, q.nn, 'fixed', 0.14, 0.6)]));
// The scene works one example pair with the edge-push picture: about contact 1 its own edge pushes make no moment,
// so finger 2's two edge pushes must twist both ways about it (contact 1 lies between their lines); and the reverse.
const g2Lines = (q: Push, role: Role): El2[] => coneEdges(q.nn, EMU).map((e) => seg(subP(q.p, mulP(e, 0.4)), addP(q.p, mulP(e, 6)), role, 1.5, true));
const pairsHold = defineProbe<{ pairs: [number, number][]; ex: [number, number] }, number[]>({
  id: 'grasp.friction-cone-edges/which-hold', concept: 'grasp.friction-cone-edges', pattern: 'pick-picture', prompt: 'Which two-finger grasps hold the block?', difficulty: 3,
  generate: (r) => {
    const opp = (i: number, j: number) => dotP(BLOCK_PUSHES[i]!.nn, BLOCK_PUSHES[j]!.nn) < -0.5;
    for (;;) {
      const pairs = Array.from({ length: 4 }, (): [number, number] => { const i = r.int(0, BLOCK_PUSHES.length - 1); let j = i; while (j === i || dst(BLOCK_PUSHES[i]!.p, BLOCK_PUSHES[j]!.p) < 1.5) j = r.int(0, BLOCK_PUSHES.length - 1); return [i, j]; });
      const k = pairs.filter(([i, j]) => grasp2Holds(BLOCK_PUSHES[i]!, BLOCK_PUSHES[j]!)).length;
      if (k < 1 || k > 2) continue;
      const left = BLOCK_PUSHES.map((_, i) => i).filter((i) => BLOCK_PUSHES[i]!.nn[0] > 0.5 || BLOCK_PUSHES[i]!.nn[1] > 0.5);
      const i = r.pick(left), js = BLOCK_PUSHES.map((_, j) => j).filter((j) => opp(i, j) && !pairs.some(([a, b]) => (a === i && b === j) || (a === j && b === i)));
      return { pairs, ex: [i, r.pick(js)] };
    }
  },
  scene: ({ ex }) => {
    const [a, b] = ex.map((i) => BLOCK_PUSHES[i]!) as [Push, Push];
    return scene2([-5.4, -2.75, 5.4, 2.75], poly(rectPts(4, 2.4), 'given', true, 2),
      ...[a, b].flatMap((q, k) => [coneEl(q.p, q.nn, EMU, 1.0), ...coneEdges(q.nn, EMU).map((e) => arr(q.p, addP(q.p, mulP(e, 0.9)), 'accent', undefined, 2.5)), ...finger(q.p, q.nn, 'fixed', 0.14, 0.55), txt(addP(q.p, addP(mulP(q.nn, -0.3), mulP(perpP(q.nn), 0.62))), String(k + 1), 'given', 15)]),
      txt([-4.3, 1.9], `μ = ${EMU}`, 'given', 18), txt([4.3, 1.9], 'cone = 2 pushes', 'accent', 15), txt([4.3, 1.45], 'need positive span', 'given', 13));
  },
  widget: ({ pairs }) => ({ k: 'pick', options: pairs.map(([i, j]) => g2Card(BLOCK_PUSHES[i]!, BLOCK_PUSHES[j]!)) }),
  truth: ({ pairs }) => pairs.map(([i, j], k) => (grasp2Holds(BLOCK_PUSHES[i]!, BLOCK_PUSHES[j]!) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ ex }) => {
    const [a, b] = ex.map((i) => BLOCK_PUSHES[i]!) as [Push, Push];
    return [...g2Lines(a, 'truth'), ...g2Lines(b, 'truth'), truthText([0, -1.85], grasp2Holds(a, b) ? 'example holds' : 'example slips', 15), truthText([4.3, -1.85], 'edge pushes span', 14)];
  },
  hints: ({ ex }) => {
    const [a, b] = ex.map((i) => BLOCK_PUSHES[i]!) as [Push, Push];
    // moments of finger 2's edge pushes about contact 1 (contact 1's own edges make none there)
    // drawn side by side behind finger 1 so they do not cover the contact
    const curls = coneEdges(b.nn, EMU).flatMap((e, k) => moment(addP(subP(a.p, mulP(a.nn, 1.15)), mulP(perpP(a.nn), k ? -0.55 : 0.55)), cr2(subP(b.p, a.p), e), 'hint', undefined, 0.26));
    return [
      [ring(a.p, 0.4), ring(b.p, 0.4)],
      [...g2Lines(b, 'hint'), note([4.3, 0.8], 'edge lines of 2', 14)],
      [...curls, note([4.3, 0.25], 'both turns at 1?', 14)],
      [...g2Lines(a, 'hint'), note([4.3, -0.3], 'same at 2', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { pairs }) => (p as number[]).some((k) => { const [i, j] = pairs[k]!; return Math.abs(cr2(BLOCK_PUSHES[i]!.nn, BLOCK_PUSHES[j]!.nn)) > 0.5; }), hint: () => [note([4.3, -1.3], 'adjacent faces can’t squeeze', 15)] },
    { test: (p, { pairs }) => (p as number[]).some((k) => { const [i, j] = pairs[k]!; return !grasp2Holds(BLOCK_PUSHES[i]!, BLOCK_PUSHES[j]!); }), hint: () => [note([4.3, -1.3], 'a contact outside the lines', 15)] },
  ],
});

// one contact with friction = two smooth pushes along the cone edges; pick their wrench columns
const EC_CAP = ['edge', 'edge', 'normal only', 'τ sign flipped', 'pull, not push', 'μ on normal'];
const ecCols = (f: number, s: number, mu: number): W3[] => {
  const { p, nn } = facePt(f, s), tg = perpP(nn), e1 = addP(nn, mulP(tg, mu)), e2 = subP(nn, mulP(tg, mu)), w = addP(mulP(nn, mu), tg);
  const c = (v: V2, t = tauOf(p, v)): W3 => [cl(v[0]), cl(v[1]), cl(t)];
  return [c(e1), c(e2), c(nn), c(e1, -tauOf(p, e1)), c(mulP(e1, -1)), c(w)];
};
const edgeCols2 = defineProbe<{ f: number; s: number; mu: number; kinds: number[] }, number[]>({
  id: 'grasp.friction-cone-edges/edge-columns', concept: 'grasp.friction-cone-edges', pattern: 'pick-picture', prompt: 'Pick the two edge-push columns.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const f = r.int(0, 3), s = f % 2 === 0 ? r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]) : r.pick([-1, -0.5, 0.5, 1]), mu = r.pick([0.5, 1]);
      const cols = ecCols(f, s, mu);
      if (Math.abs(cols[0]![2]) < 0.25 || Math.abs(cols[1]![2]) < 0.25) continue;
      const kinds = r.shuffle([0, 1, ...r.shuffle([2, 3, 4, 5]).slice(0, 2)]);
      const key = kinds.map((k) => cols[k]!.join(','));
      if (new Set(key).size === kinds.length) return { f, s, mu, kinds };
    }
  },
  scene: ({ f, s, mu }) => {
    const { p, nn } = facePt(f, s);
    return scene2([-5.2, -2.6, 5.2, 2.6], grid(0.5), poly(rectPts(BOXW, BOXH), 'given', true, 2.5), oFrame([0, 0], 'O', 0.35), coneEl(p, nn, mu, 1.3), ...finger(p, nn, 'fixed', 0.15, 0.7), pt(p, 'given', undefined, 5),
      txt([-4.0, 2.2], `μ = ${n(mu)}`, 'given', 18), txt([-4.0, 1.65], `p = ${vt(p)}`, 'given', 16), txt([4.0, 2.2], 'column:', 'given', 15), txt([4.0, 1.7], '(f_x, f_y, τ)', 'given', 15));
  },
  widget: ({ f, s, mu, kinds }) => { const cols = ecCols(f, s, mu); return { k: 'pick', options: kinds.map((k) => card([-1.6, -1.3, 1.6, 1.6], mat([-0.42, 1.15], cols[k]!.map((x) => [x]), 'given', 26))) }; },
  truth: ({ kinds }) => kinds.map((k, i) => (k < 2 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ f, s, mu }) => {
    const { p, nn } = facePt(f, s), tg = perpP(nn), c = ecCols(f, s, mu);
    return [0, 1].flatMap((i) => { const e = i ? subP(nn, mulP(tg, mu)) : addP(nn, mulP(tg, mu)); return [truthArrow(p, addP(p, mulP(unitP(e), 1.0)), `e${i ? '₂' : '₁'}`), truthText([4.0, -1.2 - 0.5 * i], `e${i ? '₂' : '₁'}: (${c[i]!.map(n).join(', ')})`, 14)]; });
  },
  hints: ({ f, s, mu }) => {
    const { p, nn } = facePt(f, s), tg = perpP(nn), es = [addP(nn, mulP(tg, mu)), subP(nn, mulP(tg, mu))];
    return [
      [ring(addP(p, mulP(nn, 0.7)), 0.8)],
      [note([4.0, 1.1], 'cone = 2 pushes', 15), ...es.map((e, i) => arr(p, addP(p, mulP(unitP(e), 1.0)), 'hint', `e${i ? '₂' : '₁'}`, 2.5))],
      [note([4.0, 0.55], 'f = n ± μ t', 15), ...es.map((e) => seg(subP(p, mulP(unitP(e), 2.6)), addP(p, mulP(unitP(e), 2.6)), 'hint', 1.5, true))],
      [note([4.0, 0.0], 'τ = p_x f_y − p_y f_x', 14), ...es.map((e, i) => note([4.0, -0.55 - 0.5 * i], `e${i ? '₂' : '₁'} = ${vt(e)}`, 14))],
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 3), hint: () => [note([-4.0, -2.2], 'counter-clockwise is +', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 2), hint: () => [note([-4.0, -2.2], 'normal is not an edge', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 4), hint: () => [note([-4.0, -2.2], 'fingers only push', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 5), hint: () => [note([-4.0, -2.2], 'μ scales the sideways part', 15)] },
  ],
});

// three fingers with narrow cones on a triangle: which layouts reach force-closure?
const TT_MU = [10, 15, 30];
type TLay = [number, number, number];
const ttPushes = (L: TLay) => L.map((t, e) => triPush(e, t));
const ttHolds = (L: TLay, mu: number) => posSpan3(ttPushes(L).flatMap((q) => edgeCols(q.p, q.nn, mu)));
const ttPin = (L: TLay) => L.every((t) => t === L[0] && t !== 0.5);
const ttCard = (L: TLay, mu: number): Scene2 => card([-2.1, -1.45, 2.1, 2.05], poly(TRI, 'given', true, 2),
  ...ttPushes(L).flatMap((q) => [seg(q.p, addP(q.p, mulP(q.nn, 2.6)), 'fixed', 1.2, true), coneEl(q.p, q.nn, mu, 0.8), ...coneEdges(q.nn, mu).map((e) => arr(q.p, addP(q.p, mulP(e, 0.7)), 'accent', undefined, 2)), ...finger(q.p, q.nn, 'fixed', 0.1, 0.3)]));
const threeTri = defineProbe<{ deg: number; lays: TLay[] }, number[]>({
  id: 'grasp.friction-cone-edges/three-on-triangle', concept: 'grasp.friction-cone-edges', pattern: 'pick-picture', prompt: 'Which three-finger grasps hold the triangle?', difficulty: 4,
  generate: (r) => {
    const T = [0.25, 0.5, 0.75];
    for (;;) {
      const deg = r.pick(TT_MU), mu = Math.tan(deg * D), lays: TLay[] = [];
      if (r() < 0.7) { const t = r.pick([0.25, 0.75]); lays.push([t, t, t]); }
      while (lays.length < 4) { const L: TLay = [r.pick(T), r.pick(T), r.pick(T)]; if (!lays.some((x) => x.join() === L.join())) lays.push(L); }
      const robust = lays.every((L) => ttHolds(L, mu) === ttHolds(L, mu * 0.75) && ttHolds(L, mu) === ttHolds(L, mu * 1.3));
      const k = lays.filter((L) => ttHolds(L, mu)).length;
      if (robust && k >= 1 && k <= 2) return { deg, lays: r.shuffle(lays) };
    }
  },
  scene: ({ deg }) => {
    const mu = Math.tan(deg * D), q = triPush(0, 0.5);
    return scene2([-5.4, -1.6, 5.4, 2.4], poly(TRI, 'given', true, 2.5), coneEl(q.p, q.nn, mu, 1.6), ...coneEdges(q.nn, mu).map((e) => arr(q.p, addP(q.p, mulP(e, 1.4)), 'accent', undefined, 3)), ...finger(q.p, q.nn, 'fixed', 0.14, 0.6),
      txt([-4.0, 2.0], `μ = tan ${deg}°`, 'given', 18), txt([-4.0, 1.45], 'one per side', 'given', 15), txt([4.0, 2.0], 'cone = 2 pushes', 'accent', 15));
  },
  widget: ({ deg, lays }) => ({ k: 'pick', options: lays.map((L) => ttCard(L, Math.tan(deg * D))) }),
  truth: ({ deg, lays }) => lays.map((L, i) => (ttHolds(L, Math.tan(deg * D)) ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([4.0, -1.1], 'six pushes span all', 15)],
  hints: () => [
    [ring([0, -0.95], 0.6)],
    [note([4.0, 1.45], 'six edge pushes', 15)],
    [note([4.0, 0.9], 'need ± twist', 15), ...curl([3.4, 0.0], 0.35, -60, 200, 'hint'), ...curl([4.6, 0.0], 0.35, 240, -20, 'hint')],
    [note([4.0, -0.6], 'pinwheel: one twist', 15)],
  ],
  misconceptions: [
    { test: (p, { deg, lays }) => p.some((i) => ttPin(lays[i]!) && !ttHolds(lays[i]!, Math.tan(deg * D))), hint: () => [note([-4.0, -1.1], 'pinwheel leaves a twist', 15)] },
    { test: (p, { deg, lays }) => p.some((i) => !ttHolds(lays[i]!, Math.tan(deg * D))), hint: () => [note([-4.0, -1.1], 'one twist escapes', 15)] },
  ],
});
// two fingers pinch a block of half-width r; each cone becomes two edge pushes, i.e. four wrench columns in (f_x, f_y, τ).
// cards draw four column arrows in an oblique wrench-space sketch; kinds: 0 right · 1 τ signs swapped · 2 τ all 0 · 3 finger 2 not flipped
type EWI = { r: number; mu: number; order: number[] };
const ewCols = (r: number, mu: number, kind: number): W3[] => {
  const p1: V2 = [-r, 0], p2: V2 = [r, 0], e1: V2[] = [[1, mu], [1, -mu]], e2: V2[] = kind === 3 ? [[1, mu], [1, -mu]] : [[-1, mu], [-1, -mu]];
  const cs = [...e1.map((e) => col3(p1, e)), ...e2.map((e) => col3(p2, e))];
  return cs.map((c): W3 => [c[0], c[1], cl(kind === 1 ? -c[2] : kind === 2 ? 0 : c[2])]);
};
/** Wrench space seen along f_x: f_y to the right, τ up; the f_x entry (+1 or −1) is the colour (violet +1, black −1). */
const EW_SY = 1.3, EW_ST = 0.75;
const ewP = (c: W3, o: V2 = [0, 0]): V2 => addP(o, [c[1] * EW_SY, c[2] * EW_ST]);
const ewAxes = (o: V2): El2[] => [
  { k: 'arrow', from: addP(o, [-1.5, 0]), to: addP(o, [1.6, 0]), role: 'fixed', width: 1.3 }, { k: 'arrow', from: addP(o, [0, -1.45]), to: addP(o, [0, 1.55]), role: 'fixed', width: 1.3 },
  txt(addP(o, [1.6, -0.28]), 'f_y', 'fixed', 13), txt(addP(o, [0.3, 1.5]), 'τ', 'fixed', 14)];
const ewArrows = (cs: W3[], o: V2, role?: Role): El2[] => cs.map((c) => arr(o, ewP(c, o), role ?? (c[0] > 0 ? 'accent' : 'given'), undefined, 3));
const EW_O: V2 = [2.9, -0.3], EW_B: V2 = [-2.7, -0.1], EW_HW = 1.6;
const edgeWrenches = defineProbe<EWI, number>({
  id: 'grasp.friction-cone-edges/edge-wrenches', concept: 'grasp.friction-cone-edges', pattern: 'pick-picture', prompt: 'Which sketch shows the four edge columns?', difficulty: 3,
  generate: (r) => ({ r: r.pick([1, 1.5, 2]), mu: r.pick([0.3, 0.5, 0.8]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ r, mu }) => {
    const at = (x: number): V2 => addP(EW_B, [x, 0]);
    return scene2([-5.6, -2.6, 5.6, 2.6], poly(rectPts(2 * EW_HW, 1.6, EW_B), 'given', true, 2.5), pt(EW_B, 'given', 'O', 5),
      ...[-1, 1].flatMap((sd) => [coneEl(at(sd * EW_HW), [-sd, 0], mu, 0.95), ...finger(at(sd * EW_HW), [-sd, 0], 'fixed', 0.13, 0.5),
        ...[1, -1].map((t) => arr(at(sd * EW_HW), addP(at(sd * EW_HW), mulP(unitP([-sd, t * mu]), 0.85)), sd < 0 ? 'accent' : 'given', undefined, 2.5)),
        txt(addP(at(sd * EW_HW), [sd * 0.55, 0.55]), sd < 0 ? '1' : '2', sd < 0 ? 'accent' : 'given', 15)]),
      seg(addP(EW_B, [0, -1.05]), addP(at(EW_HW), [0, -1.05]), 'fixed', 1.2), txt(addP(EW_B, [EW_HW / 2, -1.35]), `r = ${n(r)}`, 'given', 15),
      txt([-2.7, 2.1], `μ = ${n(mu)}`, 'given', 18), ...ewAxes(EW_O), txt([2.9, 2.2], 'view along f_x', 'given', 14),
      txt([4.6, -1.5], 'f_x = 1', 'accent', 13), txt([4.6, -1.95], 'f_x = −1', 'given', 13));
  },
  widget: ({ r, mu, order }) => ({ k: 'choice', options: order.map((k) => card([-1.9, -1.6, 1.9, 1.7], ...ewAxes([0, 0]), ...ewArrows(ewCols(r, mu, k), [0, 0]))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ r, mu }) => {
    const cs = ewCols(r, mu, 0);
    return [...ewArrows(cs, EW_O, 'truth'), ...cs.map((c) => txt(addP(ewP(c, EW_O), [0.35 * Math.sign(c[1]), 0.25 * Math.sign(c[2])]), c[0] > 0 ? '1' : '2', 'truth', 13)), truthText([-2.7, -1.95], 'here τ = p_x f_y', 14)];
  },
  hints: ({ r, mu }) => {
    const p1 = addP(EW_B, [-EW_HW, 0]);
    return [
      [ring(addP(p1, [0.45, 0]), 0.55)],
      [note([-2.7, 1.55], 'τ = p_x f_y − p_y f_x', 13)],
      [...[1, -1].flatMap((t) => moment(EW_B, -r * t * mu, 'hint', undefined, 0.3 + (t > 0 ? 0 : 0.22))), note([-2.7, -1.95], 'edges twist apart', 13)],
      [note([2.9, 1.95], `upper edge 1: (1, ${n(mu)}, ${n(-mu * r)})`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([2.9, -2.2], 'counter-clockwise is +', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([2.9, -2.2], 'slanted pushes make τ', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([2.9, -2.2], 'finger 2 pushes back', 15)] },
  ],
});
P.push(edgeWeight, pairsHold, edgeCols2, threeTri, edgeWrenches);

// ═════════════ 24. faceted (pyramid) cones ═════════════
/** Oblique cone + inscribed k-edge pyramid; apex at `c`, height h, top radius R. */
const pyrPic = (c: V2, k: number, rot: number, pyramid = true, h = 2.6, R = 1.3, sq = 0.32): El2[] => {
  const top = (a: number): V2 => addP(c, [R * Math.cos(a * D), h + R * sq * Math.sin(a * D)]);
  const ring0 = Array.from({ length: 40 }, (_, i) => top((i * 360) / 40)), verts = Array.from({ length: k }, (_, i) => top(rot + (i * 360) / k));
  const at = Math.asin(-Math.min(0.99, (R * sq) / h)) / D; // apex-to-ellipse tangent angles: R²·sq + h·R·sin a = 0
  return [poly(ring0, 'fixed', true, 1.5), seg(c, top(180 - at), 'fixed', 1.5), seg(c, top(at), 'fixed', 1.5),
    ...(pyramid ? [poly(verts, 'accent', false, 2), ...verts.map((v) => seg(c, v, 'accent', 2))] : []), pt(c, 'given', undefined, 5)];
};
// dot kinds: 0 sliver (missed) ✓ · 1 inside pyramid ✗ · 2 outside the cone ✗ · 3 another sliver ✓
const FC_DOT_OK = [true, false, false, true];
/** The k circular slivers between a circle of radius r and its inscribed k-gon. */
const sliverEls = (k: number, rot: number, r: number, c: V2, role: Role): El2[] => Array.from({ length: k }, (_, i) =>
  poly(Array.from({ length: 13 }, (_, j) => addP(c, mulP(u(rot + ((i + j / 12) * 360) / k), r))), role, true, 1));
const MC_R = 1.3;
const dotAt = (k: number, rot: number, kind: number, j: number): V2 => {
  const ph = rot + ((j + 0.5) * 360) / k, cs = Math.cos(PI / k);
  return mulP(u(kind === 0 || kind === 3 ? ph : ph + 40), MC_R * (kind === 0 || kind === 3 ? (cs + 1) / 2 : kind === 1 ? 0.45 * cs : 1.22));
};
const missedPick = defineProbe<{ k: number; rot: number; kinds: number[]; js: number[] }, number[]>({
  id: 'grasp.faceted-cone/missed-forces', concept: 'grasp.faceted-cone', pattern: 'pick-picture', prompt: 'Which forces does the pyramid miss?', difficulty: 2,
  generate: (r) => { for (;;) { const kinds = Array.from({ length: 4 }, () => r.int(0, 3)), t = kinds.filter((k) => FC_DOT_OK[k]).length; if (t >= 1 && t <= 3) return { k: r.pick([3, 3, 4]), rot: r.pick([0, 15, 30, 45]), kinds, js: kinds.map(() => r.int(0, 2)) }; } },
  scene: ({ k, rot }) => scene2([-5.4, -1.2, 5.4, 3.6], ...pyrPic([-2.6, -0.6], k, rot), circ([2.4, 1.2], 1.4, 'fixed', true), poly(ngon(k, rot, 1.4, [2.4, 1.2]), 'accent', false, 2),
    txt([2.4, 3.1], 'cut across', 'given', 15), txt([-2.6, 3.4], 'round cone', 'fixed', 15), txt([-4.6, 1.0], 'pyramid', 'accent', 15)),
  widget: ({ k, rot, kinds, js }) => ({ k: 'pick', options: kinds.map((kd, i) => card([-1.85, -1.75, 1.85, 1.75], circ([0, 0], MC_R, 'fixed', true), poly(ngon(k, rot, MC_R), 'accent', false, 2), pt(dotAt(k, rot, kd, js[i]!), 'given', 'f', 5))) }),
  truth: ({ kinds }) => kinds.map((kd, i) => (FC_DOT_OK[kd] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ k, rot }) => [...sliverEls(k, rot, 1.4, [2.4, 1.2], 'truth'), poly([...ngon(k, rot, 1.4, [2.4, 1.2])], 'truth', false, 2.5), truthText([2.4, -0.6], 'slivers: missed', 16)],
  hints: ({ k, rot }) => [
    [ring([2.4, 1.2], 1.5)],
    [note([4.5, 3.1], 'in circle?', 15)],
    [note([4.5, 2.5], 'then: in polygon?', 15)],
    [poly(ngon(k, rot, 1.4, [2.4, 1.2]), 'hint', true, 2)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => (p as number[]).some((i) => kinds[i] === 2), hint: () => [note([-2.6, -1.0], 'outside the cone: not allowed', 15)] },
    { test: (p, { kinds }) => (p as number[]).some((i) => kinds[i] === 1), hint: () => [note([-2.6, -1.0], 'the pyramid has that one', 15)] },
  ],
});

const coverRatio = (k: number) => (k / (2 * PI)) * Math.sin((2 * PI) / k);
const coverSketch = defineProbe<{ show: number }, number[]>({
  id: 'grasp.faceted-cone/coverage', concept: 'grasp.faceted-cone', pattern: 'sketch-curve', prompt: 'Sketch the share covered versus edges k.', difficulty: 2,
  generate: (r) => ({ show: r.pick([4, 6]) }),
  scene: ({ show }) => scene2([-6.4, -0.9, 5.4, 5.0], circ([-4.4, 2.6], 1.1, 'fixed', true), poly(ngon(show, 90, 1.1, [-4.4, 2.6]), 'accent', true, 2), txt([-4.4, 1.1], `k = ${show}`, 'accent', 16),
    ...axes2(-0.2, 5.1, -0.2, 4.7, 'k', 'share'), ...ticks([[1.2, '3'], [2.4, '6'], [3.6, '9'], [4.8, '12']]), ...yticks([[1, '¼'], [2, '½'], [3, '¾'], [4, '1']]),
    seg([0, 4], [5, 4], 'fixed', 1.2, true), txt([-4.4, 4.4], 'area share', 'given', 15)),
  widget: () => ({ k: 'sketch', from: 1.2, to: 4.8, samples: 10, yMin: 0, yMax: 4.5 }),
  truth: () => samples((x) => 4 * coverRatio(x / 0.4), 1.2, 4.8, 10),
  reveal: () => [{ k: 'curve', f: (x) => 4 * coverRatio(x / 0.4), from: 1.2, to: 4.8, role: 'truth', width: 3 }],
  hints: ({ show }) => [
    [ring([0.4 * show, 4 * coverRatio(show)], 0.3)],
    [note([2.6, 4.6], 'more edges: closer', 15)],
    [mark([1.2, 4 * coverRatio(3)], 'k = 3: 41%')],
    [note([-4.4, 0.4], `k = ${show}: ${Math.round(100 * coverRatio(show))}%`, 15)],
  ],
  misconceptions: [
    { test: (p) => p[9]! < p[0]!, hint: () => [note([2.6, 0.6], 'more edges fill more', 15)] },
    { test: (p) => p[9]! > 4.3, hint: () => [note([2.6, 0.6], 'never quite all', 15)] },
  ],
});

const VERD = ['closure holds', 'can’t tell', 'closure fails'];
const verdict = defineProbe<{ kind: number; k: number; order: number[] }, number>({
  id: 'grasp.faceted-cone/verdict', concept: 'grasp.faceted-cone', pattern: 'pick-picture', prompt: 'What does this test tell us?', difficulty: 3,
  generate: (r) => ({ kind: r.pick([0, 1, 1, 2]), k: r.pick([3, 4]), order: r.shuffle([0, 1, 2]) }),
  scene: ({ kind, k }) => scene2([-5, -1.3, 5, 3.6], ...pyrPic([-1.6, -0.6], k, 20, kind !== 2), txt([2.4, 2.6], kind === 2 ? 'round cones' : `${k}-edge pyramids`, kind === 2 ? 'fixed' : 'accent', 18),
    txt([2.4, 1.6], 'test result:', 'given', 18), txt([2.4, 0.8], kind === 0 ? 'positive span ✓' : 'no positive span', 'given', 20)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((i) => textCard(VERD[i]!, 22)) }),
  truth: ({ kind, order }) => order.indexOf(kind),
  reveal: ({ kind }) => [truthText([2.4, -0.2], VERD[kind]!, 22)],
  hints: ({ kind }) => [
    [box([2.4, 2.6], 4.2, 0.7)],
    [note([-4, 3.0], kind === 2 ? 'real cones' : 'pyramid ⊂ cone', 15)],
    [note([-4, 2.4], kind === 0 ? 'fewer forces suffice' : kind === 1 ? 'missed forces exist' : 'exact model', 15)],
    [note([-4, 1.8], kind === 1 ? 'slivers might help' : 'so it’s certain', 15)],
  ],
  misconceptions: [
    { test: (p, { kind, order }) => kind === 1 && order[p] === 2, hint: () => [note([2.4, -1.0], 'the slivers might help', 15)] },
    { test: (p, { kind, order }) => kind === 0 && order[p] === 1, hint: () => [note([2.4, -1.0], 'pyramid forces are real', 15)] },
  ],
});
P.push(missedPick, coverSketch, verdict);

// ═════════════ 25. grasp planning ═════════════
const PENT: V2[] = ngon(5, 90, 1.7, [0, -0.1]);
const pentPush = (e: number, t: number): Push => { const a = PENT[e]!, b = PENT[(e + 1) % 5]!; return { p: lerpP(a, b, t), nn: inward(a, b) }; };
const PMU3 = 0.5;
const pentCard = (a: Push, b: Push, s = 1): Scene2 => card([-2.6, -2, 2.6, 1.9], poly(PENT.map((q) => mulP(q, s)), 'given', true, 2),
  seg(mulP(a.p, s), mulP(b.p, s), 'accent', 1.5, true), ...[a, b].flatMap((q) => [coneEl(mulP(q.p, s), q.nn, PMU3, 0.9), ...finger(mulP(q.p, s), q.nn, 'fixed', 0.13, 0.5)]));
const placePick = defineProbe<{ pl: [number, number, number, number][] }, number>({
  id: 'grasp.grasp-planning/pick-placement', concept: 'grasp.grasp-planning', pattern: 'pick-picture', prompt: 'Which placement resists every push and twist?', difficulty: 3,
  generate: (r) => {
    const T = [0.3, 0.5, 0.7];
    for (;;) {
      const pl = Array.from({ length: 4 }, (): [number, number, number, number] => { const e1 = r.int(0, 4); let e2 = e1; while (e2 === e1) e2 = r.int(0, 4); return [e1, r.pick(T), e2, r.pick(T)]; });
      const ok = pl.filter(([e1, t1, e2, t2]) => grasp2Holds(pentPush(e1, t1), pentPush(e2, t2), PMU3)).length;
      if (ok === 1) return { pl };
    }
  },
  scene: () => scene2([-5, -2, 5, 2], poly(PENT.map((q) => mulP(q, 0.9)), 'given', true, 2), txt([-3.8, 1.6], `μ = ${PMU3}`, 'given', 18), txt([3.8, 1.6], 'two fingers', 'given', 16), txt([3.8, 1.1], 'friction cones', 'fixed', 15)),
  widget: ({ pl }) => ({ k: 'choice', options: pl.map(([e1, t1, e2, t2]) => pentCard(pentPush(e1, t1), pentPush(e2, t2), 0.95)) }),
  truth: ({ pl }) => pl.findIndex(([e1, t1, e2, t2]) => grasp2Holds(pentPush(e1, t1), pentPush(e2, t2), PMU3)),
  reveal: () => [truthText([0, -1.75], 'line inside cones', 16)],
  hints: () => [
    [ring([0, -0.1], 0.6)],
    [note([-3.8, 1.0], 'join the contacts', 15)],
    [note([-3.8, 0.4], 'line in cones?', 15)],
    [note([-3.8, -0.2], 'both ends', 15)],
  ],
  misconceptions: [
    { test: (k, { pl }) => { const [e1, t1, e2, t2] = pl[k]!; return !grasp2Holds(pentPush(e1, t1), pentPush(e2, t2), PMU3); }, hint: () => [note([3.8, -1.4], 'line leaves a cone', 15)] },
  ],
});

const marginPick = defineProbe<{ gs: { dy: number; mu: number }[] }, number>({
  id: 'grasp.grasp-planning/largest-margin', concept: 'grasp.grasp-planning', pattern: 'pick-picture', prompt: 'Which grasp survives the most misplacement?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const gs = Array.from({ length: 3 }, () => ({ dy: r.pick([0, 0.5, 1, 1.5]), mu: r.pick([0.4, 0.6, 0.8]) }));
      const sl = gs.map((g) => (Math.atan(g.mu) - Math.atan(g.dy / 4)) / D), srt = [...sl].sort((a, b) => b - a);
      if (sl.every((x) => x > 4) && srt[0]! - srt[1]! > 4) return { gs };
    }
  },
  scene: () => scene2([-5, -1.9, 5, 1.9], txt([0, 1.2], 'all three hold', 'given', 20), txt([0, 0.3], 'fingers may land', 'given', 18), txt([0, -0.4], 'a bit off', 'given', 18), txt([0, -1.3], 'slack = cone − tilt', 'accent', 16)),
  widget: ({ gs }) => ({ k: 'choice', options: gs.map(({ dy, mu }) => card([-3, -1.9, 3, 1.6], poly(rectPts(4, 2.2), 'given', true, 2), coneEl([-2, -dy / 2], [1, 0], mu, 1.1), coneEl([2, dy / 2], [-1, 0], mu, 1.1),
    ...finger([-2, -dy / 2], [1, 0], 'fixed', 0.13, 0.5), ...finger([2, dy / 2], [-1, 0], 'fixed', 0.13, 0.5), seg([-2, -dy / 2], [2, dy / 2], 'accent', 1.5, true), txt([0, -1.6], `μ = ${n(mu)}`, 'given', 14))) }),
  truth: ({ gs }) => { const sl = gs.map((g) => Math.atan(g.mu) - Math.atan(g.dy / 4)); return sl.indexOf(Math.max(...sl)); },
  reveal: ({ gs }) => { const sl = gs.map((g) => Math.round((Math.atan(g.mu) - Math.atan(g.dy / 4)) / D)); return [truthText([3.6, 1.2], `slack: ${sl.join('°, ')}°`, 16)]; },
  hints: () => [
    [box([0, -1.3], 4.4, 0.6)],
    [note([-3.6, 1.2], 'cone half-angle', 15)],
    [note([-3.6, 0.6], 'minus line tilt', 15)],
    [note([-3.6, 0.0], 'tilt = atan(rise/4)', 15)],
  ],
  misconceptions: [
    { test: (p, { gs }) => gs[p]!.mu === Math.max(...gs.map((g) => g.mu)) && gs[p]!.dy > 0, hint: () => [note([3.6, -1.4], 'tilt eats the cone', 15)] },
    { test: (p, { gs }) => gs[p]!.dy === Math.min(...gs.map((g) => g.dy)), hint: () => [note([3.6, -1.4], 'a wider cone helps', 15)] },
  ],
});

const slideFinger = defineProbe<{ x1: number; mu: number }, [number, number]>({
  id: 'grasp.grasp-planning/closed-range', concept: 'grasp.grasp-planning', pattern: 'mark-interval', prompt: 'Mark where finger 2 keeps it closed.', difficulty: 3,
  generate: (r) => { for (;;) { const x1 = r.pick([-1.5, -1, -0.5, 0, 0.5, 1, 1.5]), mu = r.pick([0.5, 0.75, 1]), a = x1 - 2 * mu, b = x1 + 2 * mu; if (Math.max(Math.abs(a + 1.6), Math.abs(b - 0.8)) > 0.5) return { x1, mu }; } },
  scene: ({ x1, mu }) => scene2([-6, -3.6, 6, 1.6], poly([[-4, -2], [4, -2], [4, 0], [-4, 0]], 'given', true, 2.5), seg([-4, 0], [4, 0], 'given', 3), coneEl([x1, -2], [0, 1], mu, 0.9), ...finger([x1, -2], [0, 1], 'fixed', 0.17, 0.9),
    txt([-5, 1.2], `μ = ${n(mu)}`, 'given', 20), txt([5, 1.2], 'finger 2: top', 'accent', 15), txt([x1 + 0.9, -2.7], 'finger 1', 'given', 14), txt([5, -1.0], 'height 2', 'given', 14)),
  widget: () => ({ k: 'interval', min: -4, max: 4, step: 0.25 }),
  truth: ({ x1, mu }) => [x1 - 2 * mu, x1 + 2 * mu],
  tolerance: 0.2,
  reveal: ({ x1, mu }) => [{ k: 'interval', a: x1 - 2 * mu, b: x1 + 2 * mu, y: 0.35, role: 'truth', openA: true, openB: true }, seg([x1, -2], [x1 - 2 * mu, 0], 'truth', 1.5, true), seg([x1, -2], [x1 + 2 * mu, 0], 'truth', 1.5, true)],
  hints: ({ x1, mu }) => [
    [ring([x1, -2], 0.45)],
    [nudge([x1, -2], [x1, -0.4], 'squeeze line')],
    [seg([x1, -2], addP([x1, -2], mulP(u(90 + Math.atan(mu) / D), 1.1)), 'hint', 1.5, true), seg([x1, -2], addP([x1, -2], mulP(u(90 - Math.atan(mu) / D), 1.1)), 'hint', 1.5, true)],
    [note([-5, 0.6], `reach = μ × 2`, 15)],
  ],
  misconceptions: [
    { test: (p, { x1, mu }) => { const [a, b] = p as [number, number]; return Math.abs(a - (x1 - mu)) < 0.2 && Math.abs(b - (x1 + mu)) < 0.2; }, hint: () => [note([5, -3.2], 'scale by the height', 15)] },
  ],
});
P.push(placePick, marginPick, slideFinger);
