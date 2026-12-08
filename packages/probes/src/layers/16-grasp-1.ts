// Chapter 5, part 1: multifingered hands and grasp statics. Contacts and their frames, wrench
// bases, friction cones, contact models, the grasp map G, force-closure, internal (squeeze)
// forces, the positive-span / convex-hull / one-sided-plane tests, faceted cones and grasp
// planning. Planar pictures: wrench = (f_x, f_y, τ), τ counter-clockwise positive, τ = p × f
// = p_x f_y − p_y f_x about the object frame O. Forces are violet (accent), cones silver.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, DEG, PI,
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
  widget: ({ E }) => ({ k: 'value', min: 0, max: E, step: 0.05, start: E, display: 'slider' }),
  truth: ({ E, l }) => cl((E * l) / 100),
  tolerance: 0.026,
  reveal: ({ E, l }) => {
    const f0: V2 = [2.4, -1.6], tipF = addP(f0, mulP(u(70), (l / 100) * 5));
    return [circ(tipF, Math.max(0.08, 0.55 * l / 100), 'truth'), truthText([3.9, 1.4], `${n((E * l) / 100)} mm`, 20)];
  },
  hints: ({ E, l }) => {
    const f0: V2 = [2.4, -1.6], tipF = addP(f0, mulP(u(70), (l / 100) * 5));
    return [
      [ring(tipF, 0.45)],
      [note([0, 1.9], 'error ∝ length', 16)],
      [note([0, 1.35], `${l} cm = ${n(l / 100)} m`, 16)],
      [note([0, 0.8], `${n(E)} mm per m`, 16), box([0, 0.8], 2.6, 0.5)],
    ];
  },
  misconceptions: [
    { test: (p, { E }) => Math.abs(p - E) < 0.03, hint: () => [note([0, 0.2], 'shorter lever, smaller error', 15)] },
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
const tetChoice = defineProbe<{ order: number[] }, number>({
  id: 'grasp.multifingered-hand/stop-twist', concept: 'grasp.multifingered-hand', pattern: 'pick-picture', prompt: 'Which grip stops the part twisting?', difficulty: 2,
  generate: (r) => ({ order: r.shuffle([0, 1, 2]) }),
  scene: () => scene2([-4, -2, 4, 2.4], ...tetGrip(-1), ...curl([0.15, 1.55], 0.4, -40, 220, 'accent'), txt([-2.9, 1.8], 'hard fingertips', 'given', 16), txt([2.8, 1.8], 'no twisting', 'accent', 16)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => card([-2.2, -1.9, 2.2, 2.0], ...tetGrip(k), txt([0, -1.6], GRIP_NAMES[k]!, 'given', 15))) }),
  truth: ({ order }) => order.indexOf(1),
  reveal: () => [truthPoint(lerpP(TET[2]!, TET[0]!, 0.45)), truthPoint(lerpP(TET[1]!, TET[2]!, 0.55)), truthPoint(lerpP(TET[0]!, TET[1]!, 0.5)), truthText([0, -1.6], 'three points', 18)],
  hints: () => {
    const a = lerpP(TET[2]!, TET[0]!, 0.5), b = lerpP(TET[1]!, TET[2]!, 0.5);
    return [
      [ring([0.15, 1.55], 0.6)],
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
      return [{ k: 'polyline', pts, role: 'given', width: 5 } as El2, { k: 'dots', pts: pts.slice(0, j), role: 'accent', size: 6 } as El2];
    }).flat();
    return scene2([-5.2, -2.8, 5.2, 3.2],
      { k: 'polyline', pts: [...armPts, palm], role: 'given', width: 8 }, { k: 'dots', pts: armPts, role: 'accent', size: 7 },
      poly([[-5, -2.6], [-4.2, -2.6], [-4.6, -2.2]], 'fixed', true, 1.5),
      circ(palm, 0.5, 'given', true), ...fingers, txt([-3.2, 2.5], 'dot = joint', 'accent', 16));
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
P.push(tipErr, tetChoice, jointCount);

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

const PULL_OUT = ['finger lifts off', 'block follows', 'block pushed away', 'block slides'];
const pullPic = (side: number, kind: number | null): El2[] => {
  const nn = u(side), tg0 = perpP(nn), tg: V2 = tg0[1] < -1e-9 ? mulP(tg0, -1) : tg0, body = rectPts(2, 1.6, mulP(nn, 1.0));
  const shift = kind === 1 ? mulP(nn, -0.7) : kind === 2 ? mulP(nn, 0.7) : kind === 3 ? mulP(tg, 0.7) : [0, 0] as V2;
  const fShift = kind === 0 ? mulP(nn, -0.7) : kind === 1 ? mulP(nn, -0.7) : kind === 2 ? mulP(nn, 0.7) : kind === 3 ? mulP(tg, 0.7) : [0, 0] as V2;
  return [
    ...(kind !== null && kind !== 0 ? [poly(body, 'fixed', false, 1.5)] : []),
    poly(body.map((q) => addP(q, shift)), 'given', true, 2.5),
    ...finger(fShift, nn, 'fixed', 0.17, 1.0),
    ...(kind === null ? [arr(addP(mulP(nn, -1.05), mulP(tg, 0.3)), addP(mulP(nn, -2.2), mulP(tg, 0.3)), 'accent', 'pull', 3)] : []),
  ];
};
const flPull = defineProbe<{ side: number; order: number[] }, number>({
  id: 'grasp.frictionless-point-contact/pull', concept: 'grasp.frictionless-point-contact', pattern: 'pick-picture', prompt: 'The finger pulls. What happens?', difficulty: 1,
  generate: (r) => ({ side: r.pick([0, 180, -90]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ side }) => scene2([-4.4, -2.2, 4.4, 2.2].map((x, i) => x + (i % 2 ? u(side)[1] * 0.5 : u(side)[0] * 0.5)) as unknown as [number, number, number, number],
    ...pullPic(side, null), txt(addP(mulP(u(side), 0.5), [2.9, 1.7]), 'no friction', 'given', 16)),
  widget: ({ side, order }) => ({ k: 'choice', options: order.map((k) => card([-2.6, -2.0, 2.6, 2.0].map((x, i) => x + (i % 2 ? u(side)[1] * 0.5 : u(side)[0] * 0.5)) as unknown as [number, number, number, number],
    ...pullPic(side, k), txt(addP(mulP(u(side), 0.5), [0, -1.65]), PULL_OUT[k]!, 'given', 15))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ side }) => [truthText(addP(mulP(u(side), 0.5), [0, -1.8]), 'contact breaks', 20), truthArrow(mulP(u(side), -0.5), mulP(u(side), -1.3))],
  hints: ({ side }) => {
    const nn = u(side);
    return [
      [ring([0, 0], 0.45)],
      [note(addP(mulP(nn, 0.5), [-2.9, 1.7]), 'only pushes', 16)],
      [note(addP(mulP(nn, 0.5), [-2.9, 1.2]), 'pull: f < 0 ✗', 16)],
      [note(addP(mulP(nn, 0.5), [-2.9, 0.7]), 'f ≥ 0 always', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: ({ side }) => [note(addP(mulP(u(side), 0.5), [-2.9, 0.1]), 'no glue at the contact', 15)] },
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
  reveal: ({ a, phi, M }) => { const nn = u(a), p: V2 = [0, -1.6], v = Math.max(0, M * Math.cos(phi * D)); return [...(v > 0 ? [truthArrow(p, addP(p, mulP(nn, v * 1.1)))] : [truthPoint(p)]), truthText([3.6, 2.1], `${n(v)} N`, 22)]; },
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
P.push(flPick, flPull, flPart);

// ═════════════ 5. friction cone ═════════════
const MUS = [0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1];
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
  reveal: ({ a, mu }) => [coneEl([0, -1.7], u(a), mu, 3.2, 'truth'), truthText([3.8, 2.1], `atan ${n(mu)} = ${n(Math.atan(mu) / D, 1)}°`, 18)],
  hints: ({ a, mu }) => {
    const nn = u(a), p: V2 = [0, -1.7], tg = perpP(nn);
    return [
      [ring(p, 0.45)],
      [note([3.8, 2.1], 'tan(half) = μ', 18)],
      [arcE(p, 1.1, a - 45, a + 45, 'hint', mu < 1 ? 'under 45°' : '45°')],
      [seg(p, addP(p, mulP(nn, 2.6)), 'hint', 2.5), seg(addP(p, mulP(nn, 2.6)), addP(addP(p, mulP(nn, 2.6)), mulP(tg, -2.6 * mu)), 'hint', 2.5),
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
    const a = r.pick([90, 70, 110]), mu = r.pick([0.3, 0.5, 0.7, 1]), h = Math.atan(mu) / D;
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

const CONE_MU = [0.1, 0.3, 0.6, 1];
const conePic = (mu: number, role: Role = 'accent'): Scene2 => card([-2.2, -0.5, 2.2, 2.1],
  { k: 'segment', a: [-2, 0], b: [2, 0], role: 'given', width: 3 }, coneEl([0, 0], [0, 1], mu, 1.9, role), seg([0, 0], [0, 1.9], 'fixed', 1.5, true));
const coneMatch = defineProbe<{ k: number; order: number[] }, number>({
  id: 'grasp.friction-cone/which-cone', concept: 'grasp.friction-cone', pattern: 'pick-picture', prompt: 'Which cone belongs to this μ?', difficulty: 1,
  generate: (r) => ({ k: r.int(0, 3), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ k }) => scene2([-4, -1.2, 4, 1.6], txt([0, 0.6], `μ = ${n(CONE_MU[k]!)}`, 'accent', 34), txt([0, -0.5], '|f_t| ≤ μ f_n', 'given', 20),
    poly([[-3.6, -0.6], [-1.8, -0.6], [-1.8, 0.6], [-3.6, 0.6]], 'given', true, 2), ...finger([-2.7, -0.6], [0, 1], 'fixed', 0.14, 0.5),
    { k: 'arc', c: [-2.7, -0.6], r: 0.9, a0: 0.35 * PI, a1: 0.65 * PI, role: 'fixed', dash: true, label: '?' }),
  widget: ({ order }) => ({ k: 'choice', options: order.map((j) => conePic(CONE_MU[j]!)) }),
  truth: ({ k, order }) => order.indexOf(k),
  reveal: ({ k }) => [truthText([0, -1.0], `half-angle ${n(Math.atan(CONE_MU[k]!) / D, 0)}°`, 20)],
  hints: ({ k }) => [
    [box([0, 0.6], 2.6, 0.8)],
    [note([2.9, 0.6], 'bigger μ: wider', 16)],
    [note([2.9, 0.1], 'tan(half) = μ', 16)],
    [note([2.9, -0.4], CONE_MU[k]! < 0.5 ? 'μ = 1 → 45°' : 'μ = 0.1 → 6°', 16)],
  ],
  misconceptions: [
    { test: (p, { k, order }) => order[p]! > k, hint: () => [note([-2.9, -0.4], 'too wide for this μ', 15)] },
    { test: (p, { k, order }) => order[p]! < k, hint: () => [note([-2.9, -0.4], 'too narrow for this μ', 15)] },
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
    [note([3.6, 1.6], '|τ| ≤ γ f_n', 18)],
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
const softCoin = defineProbe<{ order: number[] }, number>({
  id: 'grasp.soft-finger-contact/stop-spin', concept: 'grasp.soft-finger-contact', pattern: 'pick-picture', prompt: 'Which fingertip stops the coin spinning?', difficulty: 1,
  generate: (r) => ({ order: r.shuffle([0, 1, 2]) }),
  scene: () => scene2([-4.5, -1.6, 4.5, 2.2],
    { k: 'polyline', pts: Array.from({ length: 33 }, (_, i): V2 => [2.2 * Math.cos((i / 32) * 2 * PI), -0.4 + 0.7 * Math.sin((i / 32) * 2 * PI)]), closed: true, fill: true, role: 'given', width: 2.5 },
    seg([0, -0.4], [0, 2.0], 'fixed', 1.5, true), ...spinEl([0, 1.2], 1.1, 0.3, 'accent', 'spin'), txt([-3.2, 1.7], 'press from above', 'given', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(sfCard) }),
  truth: ({ order }) => order.indexOf(1),
  reveal: () => [truthText([3.1, 1.7], 'patch resists twist', 17)],
  hints: () => [
    [ring([0, 1.2], 0.8)],
    [note([3.1, 1.7], 'twist about normal', 16)],
    [note([3.1, 1.1], 'a point: no lever', 16)],
    [note([3.1, 0.5], 'needs a contact area', 16)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 0, hint: () => [note([3.1, -0.2], 'a point cannot resist twist', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([3.1, -0.2], 'no friction: nothing sideways', 15)] },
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
const FC_KINDS = [
  { ok: true }, { ok: false }, { ok: false }, { ok: false }, { ok: true }, { ok: false },
];
const fcCard = (k: number): Scene2 => {
  const V: [number, number, number, number] = [-2, -0.6, 2, 2.2];
  const ax: El2[] = [{ k: 'arrow', from: [-1.8, 0], to: [1.8, 0], role: 'fixed', width: 1.2 }, { k: 'arrow', from: [0, -0.5], to: [0, 2.0], role: 'fixed', width: 1.2 }, pt([0, 0], 'given', undefined, 4)];
  const R: El2 = k === 0 ? poly([[0, 0], [-1.0, 2.0], [1.0, 2.0]], 'accent', true, 2)
    : k === 1 ? seg([0, 0], [0.7, 2.0], 'accent', 3.5)
      : k === 2 ? circ([0.6, 1.3], 0.45, 'accent', true)
        : k === 3 ? poly([[0.2, 0.7], [-0.6, 2.0], [1.0, 2.0]], 'accent', true, 2)
          : k === 4 ? poly([[0, 0], [1.8, 0], [1.8, 2.0], [0, 2.0]], 'accent', true, 2)
            : seg([-1.8, -0.5], [1.4, 2.0], 'accent', 3.5);
  return card(V, ...ax, R);
};
const fcPick = defineProbe<{ kinds: number[] }, number[]>({
  id: 'grasp.contact-model/valid-fc', concept: 'grasp.contact-model', pattern: 'pick-picture', prompt: 'Pick every set that can be an FC.', difficulty: 3,
  generate: (r) => {
    const good = r.shuffle([0, 4]).slice(0, r.int(1, 2)), bad = r.shuffle([1, 2, 3, 5]).slice(0, 4 - good.length);
    return { kinds: r.shuffle([...good, ...bad]) };
  },
  scene: () => scene2([-4.6, -0.6, 4.6, 2.4], { k: 'arrow', from: [-1.6, 0], to: [1.6, 0], role: 'fixed', width: 1.5 }, { k: 'arrow', from: [0, -0.4], to: [0, 2.1], role: 'fixed', width: 1.5 },
    txt([1.75, -0.3], 'f_1', 'fixed', 14), txt([0.35, 2.1], 'f_2', 'fixed', 14), pt([0, 0], 'given', '0', 5),
    txt([-3.2, 1.9], 'FC must be:', 'given', 16), txt([-3.2, 1.35], 'closed', 'given', 15), txt([-3.2, 0.9], 'with interior', 'given', 15), txt([-3.2, 0.45], 'a cone at 0', 'given', 15)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(fcCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (FC_KINDS[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([3.2, 1.9], 'wedges at 0', 18)],
  hints: () => [
    [ring([0, 0], 0.3)],
    [note([3.2, 1.9], 'f ∈ FC ⇒ 2f ∈ FC', 15)],
    [note([3.2, 1.35], 'line: no interior', 15)],
    [note([3.2, 0.8], 'f + g stays in', 15)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 2 || kinds[i] === 3), hint: () => [note([3.2, 0.2], 'scale it: does it leave?', 15)] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 1 || kinds[i] === 5), hint: () => [note([3.2, 0.2], 'a line has no interior', 15)] },
  ],
});

const CT_TILES = ['no friction', 'hard finger', 'soft finger', 'face contact'];
const ctOrder = defineProbe<{ shown: number[] }, number[]>({
  id: 'grasp.contact-model/column-order', concept: 'grasp.contact-model', pattern: 'order-steps', prompt: 'Order by basis columns, fewest first.', difficulty: 2,
  generate: (r) => ({ shown: scramble(r, 4) }),
  scene: () => {
    const xs = [-4.5, -1.5, 1.5, 4.5];
    const pics: El2[][] = [
      [seg([xs[0]!, -0.3], [xs[0]!, 1.3], 'fixed', 10), circ([xs[0]!, -0.1], 0.2, 'fixed', true), txt([xs[0]! + 0.8, 0.9], 'smooth', 'fixed', 13)],
      [seg([xs[1]!, -0.3], [xs[1]!, 1.3], 'fixed', 10), poly([[xs[1]! - 0.22, -0.05], [xs[1]! + 0.22, -0.05], [xs[1]!, -0.3]], 'fixed', true, 2)],
      softPic([xs[2]!, -0.3], 0.8),
      [poly([[xs[3]! - 0.9, -0.3], [xs[3]! + 0.9, -0.3], [xs[3]! + 0.9, 0.6], [xs[3]! - 0.9, 0.6]], 'fixed', true, 2)],
    ];
    return scene2([-6.2, -1.6, 6.2, 1.9], poly([[-6, -1.2], [6, -1.2], [6, -0.3], [-6, -0.3]], 'given', true, 2),
      ...pics.flat(), ...xs.map((x, i) => txt([x, 1.65], CT_TILES[i]!, 'given', 15)));
  },
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => CT_TILES[k]!) }),
  truth: ({ shown }) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!),
  reveal: () => [-4.5, -1.5, 1.5, 4.5].map((x, i) => truthText([x, -0.8], ['1', '3', '4', '6'][i]!, 22)),
  hints: () => [
    [ring([-4.5, -0.2], 0.5)],
    [note([-4.5, -0.8], 'push: 1', 16)],
    [note([-1.5, -0.8], 'f_x f_y f_z', 15)],
    [note([1.5, -0.8], '+ twist', 16)],
  ],
  misconceptions: [
    { test: (p, { shown }) => shown[p[p.length - 1]!] === 2, hint: () => [note([0, -1.45], 'a face resists everything', 15)] },
  ],
});

const fcCombo = defineProbe<{ f1: V2; f2: V2; c: [number, number] }, V2>({
  id: 'grasp.contact-model/positive-combo', concept: 'grasp.contact-model', pattern: 'place-point', prompt: 'Where does the combination land?', difficulty: 2,
  generate: (r) => {
    const f1: V2 = [r.pick([-0.5, 0]), r.pick([0.5, 1])], f2: V2 = [r.pick([0, 0.5]), r.pick([0.5, 1])];
    const c = r.pick([[2, 2], [2, 3], [3, 2]] as [number, number][]);
    return { f1, f2, c: c[0] * f1[1] + c[1] * f2[1] > 4.6 ? [2, 2] : c };
  },
  scene: ({ f1, f2, c }) => scene2([-6.4, -0.6, 6.4, 5.0], { k: 'grid', step: 0.5, role: 'fixed', labels: 2 },
    poly([[0, 0], [-4.8 * 0.8, 4.8], [4.8 * 0.8, 4.8]], 'fixed', true, 1.5), txt([4.4, 4.6], 'FC', 'fixed', 16),
    arr([0, 0], f1, 'accent', 'f_1', 3), arr([0, 0], f2, 'accent', 'f_2', 3),
    txt([-4.4, 3.9], `${c[0]} f_1 + ${c[1]} f_2`, 'accent', 22)),
  widget: () => ({ k: 'point', start: [-4.4, 1.0], snap: 0.05 }),
  truth: ({ f1, f2, c }) => clP(addP(mulP(f1, c[0]), mulP(f2, c[1]))),
  reveal: ({ f1, f2, c }) => { const q = addP(mulP(f1, c[0]), mulP(f2, c[1])); return [truthPoint(q), truthText([4.4, 1.0], 'still in FC', 18)]; },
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
const LP_CAP = ['across the line', 'along the line', 'neither'];
const lineAxes = defineProbe<{ horiz: boolean; order: number[] }, number>({
  id: 'grasp.line-plane-contact/which-tip', concept: 'grasp.line-plane-contact', pattern: 'pick-picture', prompt: 'Which tipping does the line contact resist?', difficulty: 2,
  generate: (r) => ({ horiz: r() < 0.5, order: r.shuffle([0, 1, 2]) }),
  scene: ({ horiz }) => scene2([-4.6, -1.9, 4.6, 1.9], poly(rectPts(3.4, 3.4), 'fixed', true, 1.5), patchEl(horiz ? 'lineH' : 'lineV', [0, 0], 1.2),
    txt([-3.3, 1.5], 'wall, face-on', 'given', 15), txt([3.2, 1.5], 'edge pressed', 'given', 15), txt([3.2, 1.0], 'along a line', 'given', 15)),
  widget: ({ horiz, order }) => ({ k: 'choice', options: order.map((k) => card([-2.2, -1.75, 2.2, 1.75], poly(rectPts(2.8, 2.8), 'fixed', true, 1.2), patchEl(horiz ? 'lineH' : 'lineV', [0, 0], 0.95),
    ...(k === 2 ? [] : axisSpin(k === 0 ? !horiz : horiz, [0, 0], 1.6)), txt([0, -1.6], LP_CAP[k]!, 'given', 14))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ horiz }) => [...axisSpin(!horiz, [0, 0], 1.6, 'truth'), truthText([-3.2, -1.3], 'an end lifts', 15)],
  hints: ({ horiz }) => [
    [ring(horiz ? [1.3, 0] : [0, 1.3], 0.35), ring(horiz ? [-1.3, 0] : [0, -1.3], 0.35)],
    [note([-3.2, 1.0], 'an end lifts?', 15)],
    [...axisSpin(horiz, [0, 0], 1.9, 'hint'), note([-3.2, 0.4], 'along: it rolls', 15)],
    [note([-3.2, -0.2], 'across: ends press', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([3.2, -0.6], 'it rolls on the line', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([3.2, -0.6], 'a line has length', 15)] },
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
P.push(lineAxes, faceTip, patchPick);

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
  reveal: ({ o, f, s, F }) => { const { p, nn } = facePt(f, s), t = tauOf(p, mulP(nn, F), o); return [...moment(o, t, 'truth', undefined, 0.6), truthText([4.4, 2.1], `τ = ${n(t)}`, 22)]; },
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
const slideSketch = defineProbe<{ f: number; F: number }, number[]>({
  id: 'grasp.contact-map/moment-vs-offset', concept: 'grasp.contact-map', pattern: 'sketch-curve', prompt: 'Sketch the moment as the push slides.', difficulty: 3,
  generate: (r) => ({ f: r.int(0, 3), F: r.pick([1, 1.5]) }),
  scene: ({ f, F }) => scene2([-9.6, -3.4, 3.2, 3.4], ...slideBox([-6.6, 0], 0.85, f, F, 0.6 * (f % 2 === 0 ? 1.5 : 1)),
    ...axes2(-2.3, 2.5, -3.2, 3.2, 's', 'τ'), ...ticks([[-2, '−2'], [-1, '−1'], [1, '1'], [2, '2']]), ...yticks([[-3, '−3'], [-2, '−2'], [-1, '−1'], [1, '1'], [2, '2'], [3, '3']]),
    txt([-6.6, 2.7], `push ${F} N`, 'accent', 16)),
  widget: () => ({ k: 'sketch', from: -2, to: 2, samples: 25, yMin: -3.2, yMax: 3.2 }),
  truth: ({ f, F }) => samples((x) => tauOf(facePt(f, x).p, mulP(facePt(f, x).nn, F)), -2, 2, 25),
  reveal: ({ f, F }) => [{ k: 'curve', f: (x) => tauOf(facePt(f, x).p, mulP(facePt(f, x).nn, F)), from: -2, to: 2, role: 'truth', width: 3 }],
  hints: ({ f, F }) => {
    const t1 = tauOf(facePt(f, 1).p, mulP(facePt(f, 1).nn, F));
    return [
      [ring([0, 0], 0.3), note([0.9, -0.45], 'through O: 0', 13)],
      [note([-6.6, -2.7], 'straight line', 15)],
      [note([1.3, t1 > 0 ? -2.6 : 2.6], t1 > 0 ? 's > 0: CCW (+)' : 's > 0: CW (−)', 14)],
      [mark([1, t1], `(1, ${n(t1)})`)],
    ];
  },
  misconceptions: [
    { test: (p, { f, F }) => { const t = tauOf(facePt(f, 2).p, mulP(facePt(f, 2).nn, F)); return Math.sign(p[p.length - 1]!) === -Math.sign(t) && Math.abs(p[p.length - 1]!) > 0.5; }, hint: () => [note([-6.6, -2.2], 'check the turning sense', 15)] },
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
P.push(pushMoment, slideSketch, zeroPush);
