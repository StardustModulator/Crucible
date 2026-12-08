// Chapter 5, part 2: contacts that roll and slide. Surface charts c(u, v), regularity, tangent
// planes, orthogonal charts, the first fundamental form and metric M, the Gauss map and frame,
// curvature K and torsion T, the ball's parameters, contact coordinates η, relative curvature,
// rolling / sliding / spinning parts, the contact (Montana) equations, rolling on planes and in
// the plane, steering the contact, level-set surfaces and rolling grasps.
// Pictures: 3D shapes are drawn as 2D projections (z up) so the learner can drag on them;
// hidden parts are dashed. Given rates / forces are violet (accent).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, shuffled, n, DEG, PI,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Rng,
} from '../kit.ts';
import { homog, mul, rotY, rotZ, angleDiff, wrap, type Mat } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
const D = DEG;
const u2 = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const dst = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const perpP = (a: V2): V2 => [-a[1], a[0]];
const dotP = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const lerpP = (a: V2, b: V2, t: number): V2 => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
const angOf = (v: V2) => Math.atan2(v[1], v[0]) / D;
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const dg = (d: number) => `${n(d)}°`;
const add3 = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul3 = (a: V3, s: number): V3 => [a[0] * s, a[1] * s, a[2] * s];
const dot3 = (a: V3, b: V3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 3): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: Role = 'given', fill = false, dash = false): El2 => ({ k: 'circle', c, r, role, ...(fill ? { fill } : {}), ...(dash ? { dash } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', fill = false, width = 2, closed = false, dash = false): El2 => ({ k: 'polyline', pts, closed, fill, role, width, ...(dash ? { dash } : {}) });
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 28): El2 => ({ k: 'matrix', at, rows, role, cell });
const frm = (x: number, y: number, t: number, role: Role = 'given', label?: string, len = 0.8): El2 => ({ k: 'frame', pose: { t, x, y }, role, len, ...(label ? { label } : {}) });
const card = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 26, role: Role = 'given'): Scene2 => card([-2, -1, 2, 1], txt([0, 0], s, role, size));
/** A curved arrow on a circle about c from a0 to a1 (degrees), head at a1. */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(16, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role),
    { k: 'arrow', from: addP(c, mulP(u2(back), r)), to: addP(c, mulP(u2(a1), r)), role, width: 2.5, ...(label ? { label } : {}) }];
};
/** Spin about c: counter-clockwise for w > 0. */
const spin = (c: V2, w: number, role: Role = 'accent', label?: string, r = 0.45): El2[] =>
  Math.abs(w) < 1e-9 ? [] : w > 0 ? curl(c, r, -50, 210, role, label) : curl(c, r, 230, -30, role, label);
const rectPts = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true): El2 => poly(rectPts(x0, y0, x1, y1), role, fill, 2, true);
const ground = (x0: number, x1: number, y = 0): El2[] => [seg([x0, y], [x1, y], 'given', 2.5),
  ...Array.from({ length: Math.floor((x1 - x0) / 0.5) }, (_, k) => seg([x0 + 0.25 + k * 0.5, y], [x0 + k * 0.5, y - 0.25], 'fixed', 1.2))];
const ruler = (x0: number, x1: number, y: number, step = 1, labels = true, role: Role = 'fixed'): El2[] => {
  const out: El2[] = [];
  for (let x = x0, k = 0; x <= x1 + 1e-9; x += step, k++) {
    out.push(seg([x, y - 0.1], [x, y + 0.1], role, 1.5));
    if (labels) out.push(txt([x, y - 0.38], n(cl(x - x0)), role, 13));
  }
  return out;
};
/** Sample a function into sketch truth. */
const samples = (f: (x: number) => number, a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => cl(f(a + ((b - a) * i) / (k - 1))));
/** Plot axes for a sketch: x from x0 to x1, y from y0 to y1 (world units), labels and ticks. */
const plotAxes = (x0: number, x1: number, y0: number, y1: number, xl: string, yl: string, xt: readonly [number, string][] = [], yt: readonly [number, string][] = [], yAxisAt = x0): El2[] => [
  { k: 'arrow', from: [x0, Math.max(y0, Math.min(0, y1))], to: [x1 + 0.25, Math.max(y0, Math.min(0, y1))], role: 'fixed', width: 1.5 },
  { k: 'arrow', from: [yAxisAt, y0], to: [yAxisAt, y1 + 0.25], role: 'fixed', width: 1.5 },
  txt([x1 + 0.2, Math.max(y0, Math.min(0, y1)) - 0.38], xl, 'fixed', 14),
  txt([yAxisAt, y1 + 0.55], yl, 'fixed', 14),
  ...xt.flatMap(([x, s]): El2[] => [seg([x, -0.07 + Math.max(y0, Math.min(0, y1))], [x, 0.07 + Math.max(y0, Math.min(0, y1))], 'fixed', 1.5), txt([x, Math.max(y0, Math.min(0, y1)) - 0.32], s, 'fixed', 13)]),
  ...yt.flatMap(([y, s]): El2[] => [seg([yAxisAt - 0.07, y], [yAxisAt + 0.07, y], 'fixed', 1.5), txt([yAxisAt - 0.35, y], s, 'fixed', 13)]),
];
const graph = (f: (x: number) => number, a: number, b: number, role: Role = 'hint', k = 40, dash = false, width = 2.5): El2 =>
  poly(Array.from({ length: k }, (_, i) => { const x = a + ((b - a) * i) / (k - 1); return [x, f(x)] as V2; }), role, false, width, false, dash);

// ── 3D shapes drawn as 2D projections (z up) ──
interface Cam { az: number; el: number }
const CAM: Cam = { az: 25, el: 20 };
const camB = (c: Cam = CAM) => {
  const a = c.az * D, e = c.el * D;
  return { d: [Math.cos(e) * Math.cos(a), Math.cos(e) * Math.sin(a), Math.sin(e)] as V3, e1: [-Math.sin(a), Math.cos(a), 0] as V3, e2: [-Math.sin(e) * Math.cos(a), -Math.sin(e) * Math.sin(a), Math.cos(e)] as V3 };
};
/** Project a 3D point to the page: origin o, scale s. */
const prj = (p: V3, o: V2 = [0, 0], s = 1, c: Cam = CAM): V2 => { const B = camB(c); return [o[0] + s * dot3(p, B.e1), o[1] + s * dot3(p, B.e2)]; };
interface Pj { o: V2; s: number; cam: Cam }
const PJ = (o: V2 = [0, 0], s = 1, cam: Cam = CAM): Pj => ({ o, s, cam });
const pp = (j: Pj, p: V3): V2 => prj(p, j.o, j.s, j.cam);
/** A 3D curve: visible runs solid, hidden runs dashed and faint. `front(p)` says whether p faces the viewer. */
function curve3(j: Pj, f: (t: number) => V3, a: number, b: number, k: number, role: Role, front?: (p: V3) => boolean, width = 2, closed = false): El2[] {
  const out: El2[] = [];
  let run: V2[] = [], vis: boolean | null = null;
  const flush = () => { if (run.length > 1) out.push({ ...poly(run, role, false, vis ? width : 1.3, false, !vis), ...(vis ? {} : { opacity: 0.45 }) }); };
  for (let i = 0; i <= k; i++) {
    const p = f(a + ((b - a) * i) / k), v = front ? front(p) : true, q = pp(j, p);
    if (vis !== null && v !== vis) { run.push(q); flush(); run = [run[run.length - 1]!]; }
    run.push(q); vis = v;
  }
  flush();
  void closed;
  return out;
}
const ballFront = (j: Pj, c: V3 = [0, 0, 0]) => (p: V3) => dot3([p[0] - c[0], p[1] - c[1], p[2] - c[2]], camB(j.cam).d) >= -1e-9;
/** Ball chart point (latitude u, longitude v, degrees), z up. */
const ballPt = (R: number, u: number, v: number, c: V3 = [0, 0, 0]): V3 => [c[0] + R * Math.cos(u * D) * Math.cos(v * D), c[1] + R * Math.cos(u * D) * Math.sin(v * D), c[2] + R * Math.sin(u * D)];
/** A globe: outline, latitude and longitude lines. */
function globe(j: Pj, R: number, lats: number[] = [-60, -30, 0, 30, 60], lons: number[] = [0, 30, 60, 90, 120, 150], role: Role = 'fixed', k = 48, outline: Role = 'given'): El2[] {
  const fr = ballFront(j);
  return [
    circ(j.o, R * j.s, outline),
    ...lats.flatMap((la) => curve3(j, (t) => ballPt(R, la, t), 0, 360, k, role, fr, 1.3)),
    ...lons.flatMap((lo) => curve3(j, (t) => ballPt(R, t, lo), -90, 270, k, role, fr, 1.3)),
  ];
}
/** A vertical cylinder of radius R from z0 to z1 about the z axis. */
function cylinder(j: Pj, R: number, z0: number, z1: number, role: Role = 'given', grid: { us?: number[]; vs?: number[] } = {}, gridRole: Role = 'fixed', k = 40): El2[] {
  const d = camB(j.cam).d, fr = (p: V3) => p[0] * d[0] + p[1] * d[1] >= -1e-9, sil = Math.atan2(d[1], d[0]) / D;
  const ring3c = (z: number, r: Role, w: number, onlyFront = false) => curve3(j, (t) => [R * Math.cos(t * D), R * Math.sin(t * D), z], 0, 360, k, r, onlyFront ? fr : (z === z1 ? undefined : fr), w);
  return [
    ...ring3c(z1, role, 2), ...ring3c(z0, role, 2, true),
    seg(pp(j, [R * Math.cos((sil + 90) * D), R * Math.sin((sil + 90) * D), z0]), pp(j, [R * Math.cos((sil + 90) * D), R * Math.sin((sil + 90) * D), z1]), role, 2),
    seg(pp(j, [R * Math.cos((sil - 90) * D), R * Math.sin((sil - 90) * D), z0]), pp(j, [R * Math.cos((sil - 90) * D), R * Math.sin((sil - 90) * D), z1]), role, 2),
    ...(grid.us ?? []).flatMap((uu) => curve3(j, (t) => [R * Math.cos(uu * D), R * Math.sin(uu * D), t], z0, z1, 2, gridRole, fr, 1.3)),
    ...(grid.vs ?? []).flatMap((vv) => curve3(j, (t) => [R * Math.cos(t * D), R * Math.sin(t * D), vv], 0, 360, k, gridRole, fr, 1.3)),
  ];
}
/** A unit-sphere outline for Gauss images. */
const unitSphere = (j: Pj, role: Role = 'fixed'): El2[] => [circ(j.o, j.s, role), ...curve3(j, (t) => ballPt(1, 0, t), 0, 360, 36, role, ballFront(j), 1.2)];

// 3D (three.js) helpers
const I4: Mat = homog(rotZ(0), [0, 0, 0]);
const ballFrame = (R: number, u: number, v: number): Mat => {
  // Gauss frame on the ball chart c = ρ(cos u cos v, −cos u sin v, sin u): x north, y along c_v, z outward
  const c = ballPt(R, u, -v);
  const Rm = mul(mul(rotZ(-v * D), rotY((90 - u) * D)), rotZ(PI));
  return homog(Rm, c);
};
void ballFrame; void I4; void scene3; void ring3; void nudge3; void note3; void v3Safe;
function v3Safe(a: readonly number[]): V3 { return [a[0]!, a[1]!, a[2]!]; }
type _E3 = El3; type _R = Rng; void (0 as unknown as _E3 | _R);

// ═════════════ 1. contacts that roll and slide ═════════════
const disk = (c: V2, R: number, role: Role = 'given', spoke = 0): El2[] => [circ(c, R, role, true), seg(c, addP(c, mulP(u2(spoke), R)), role, 1.5), pt(c, role, undefined, 3)];
P.push(defineProbe<{ R: number; phi: number; x0: number }, number>({
  id: 'contact.moving-contacts/rock-contact', concept: 'contact.moving-contacts', pattern: 'place-point', prompt: 'Where does the contact land on the block?', difficulty: 2,
  generate: (r) => {
    const [R, phi] = r.pick([[0.5, 2], [1, 1], [1, 1.5], [1, 2], [1.5, 1], [2, 1], [2, 1.5], [1, 3], [0.5, 4]] as const);
    return { R, phi, x0: r.pick([0, 0.5, 1]) };
  },
  scene: ({ R, phi, x0 }) => scene2([-2.6, -2.0, 10.4, 4.6],
    rect(-0.4, -1.2, 8.4, 0, 'fixed'), ...ruler(0, 8, -0.05, 1, true, 'given'),
    ...disk([x0, R], R, 'given', -90), pt([x0, 0], 'accent', undefined, 6),
    ...curl([x0, R], R + 0.35, 150, 40, 'accent'), arr([x0 + R + 0.5, R], [x0 + R + 1.6, R], 'accent'),
    txt([x0 + R + 1.9, R + 1.0], `rolls φ = ${n(phi)}`, 'accent', 18), txt([x0 + R + 1.9, R + 0.45], `R = ${n(R)}`, 'given', 16),
    txt([4, 4.1], 'no slipping', 'given', 18)),
  widget: ({ x0 }) => ({ k: 'value', min: 0, max: 8, step: 0.25, start: x0, display: 'numberline' }),
  truth: ({ R, phi, x0 }) => cl(x0 + R * phi),
  reveal: ({ R, phi, x0 }) => [{ k: 'interval', a: x0, b: x0 + R * phi, y: -0.6, role: 'truth' }, ...disk([x0 + R * phi, R], R, 'truth', -90 - phi / D), truthPoint([x0 + R * phi, 0], n(cl(x0 + R * phi)))],
  hints: ({ R, phi, x0 }) => [
    [ring([x0, 0], 0.4)],
    [nudge([x0, -1.55], [x0 + 1.4, -1.55], 'rolls right')],
    [bracket(Math.max(0, x0 + R * phi - 1), Math.min(8, x0 + R * phi + 1), -0.6)],
    [arcE([x0, R], R, -90, -90 + Math.min(phi / D, 330), 'hint'), note([x0 - 0.2, 2 * R + 0.5], `arc = ${n(R)}·${n(phi)}`)],
  ],
  misconceptions: [
    { test: (p, { phi, x0, R }) => R !== 1 && Math.abs(p - (x0 + phi)) < 0.13, hint: ({ x0, R }) => [note([x0 + 3, 2 * R + 1.2], 'scale the angle by R')] },
    { test: (p, { x0 }) => Math.abs(p - x0) < 0.13, hint: ({ x0, R }) => [note([x0 + 3, 2 * R + 1.2], 'the touch point travels')] },
  ],
}));

type MoveKind = 'ball' | 'point' | 'pad' | 'rock' | 'egg' | 'peg';
const MOVE_NAME: Record<MoveKind, string> = { ball: 'ball rolls', point: 'point pushes', pad: 'glued pad', rock: 'disk rocks', egg: 'egg tilts', peg: 'stiff peg' };
const MOVES_ROLL: MoveKind[] = ['ball', 'rock', 'egg'], MOVES_FIX: MoveKind[] = ['point', 'pad', 'peg'];
function moveCard(kind: MoveKind): Scene2 {
  const base: El2[] = [...ground(-2, 2, -0.9)];
  const lbl = txt([0, -1.45], MOVE_NAME[kind], 'given', 15);
  switch (kind) {
    case 'ball': return card([-2.2, -1.8, 2.2, 1.8], ...base, ...disk([-0.4, -0.2], 0.7, 'given', 40), ...curl([-0.4, -0.2], 0.95, 140, 50), arr([0.5, -0.2], [1.5, -0.2]), lbl);
    case 'rock': return card([-2.2, -1.8, 2.2, 1.8], rect(-1.8, -0.9, 1.8, -0.4, 'fixed'), arcE([0, 0.6], 1, 225, 315, 'given'), seg([0, 0.6], [-0.7, -0.1]), seg([0, 0.6], [0.7, -0.1]), seg([0, 0.6], [0, 1.6], 'given', 6), ...curl([0, 0.6], 0.5, 200, 340), lbl);
    case 'egg': return card([-2.2, -1.8, 2.2, 1.8], ...base, poly(Array.from({ length: 33 }, (_, i): V2 => { const a = (i * PI) / 16, x = 0.55 * Math.cos(a), y = 0.8 * Math.sin(a) * (1 + 0.12 * Math.sin(a)); return [x * Math.cos(0.3) - y * Math.sin(0.3), -0.1 + x * Math.sin(0.3) + y * Math.cos(0.3)]; }), 'given', true, 2, true), ...curl([0, -0.1], 1.05, 140, 60), lbl);
    case 'point': return card([-2.2, -1.8, 2.2, 1.8], ...base, rect(-0.2, -0.9, 1.6, 0.3, 'fixed'), poly([[-1.6, 0.0], [-0.2, -0.3], [-1.6, -0.6]], 'given', true, 2, true), arr([-1.9, -0.3], [-0.9, -0.3]), arr([1.7, -0.3], [2.1, -0.3], 'given'), lbl);
    case 'pad': return card([-2.2, -1.8, 2.2, 1.8], ...base, rect(-1, -0.9, 1, -0.2, 'fixed'), rect(-0.6, -0.2, 0.6, 0.1, 'given'), seg([0, 0.1], [0, 1.2], 'given', 6), arr([0.9, 0.6], [1.8, 0.6]), lbl);
    case 'peg': return card([-2.2, -1.8, 2.2, 1.8], ...base, rect(-1.2, -0.9, 1.2, 0.0, 'fixed'), seg([0.2, 1.4], [0.2, 0.0], 'given', 7), arr([-1.4, 0.4], [-1.4, 1.2]), arr([1.4, 0.4], [1.4, 1.2]), lbl);
  }
}
P.push(defineProbe<{ kinds: MoveKind[] }, number[]>({
  id: 'contact.moving-contacts/fixed-or-moving', concept: 'contact.moving-contacts', pattern: 'pick-picture', prompt: 'Pick every contact that travels.', difficulty: 2,
  generate: (r) => {
    const a = r.int(1, 3), roll = r.shuffle([...MOVES_ROLL]).slice(0, a), fix = r.shuffle([...MOVES_FIX]).slice(0, 4 - a);
    return { kinds: r.shuffle([...roll, ...fix]) };
  },
  scene: () => scene2([-4, -2.2, 4, 2.6],
    rect(-3.5, -1.4, 3.5, -0.4, 'fixed'), ...disk([-1.2, 0.4], 0.8, 'given', -90), pt([-1.2, -0.4], 'accent', undefined, 6),
    ...disk([1.8, 0.4], 0.8, 'fixed', -90 - 172), pt([1.8, -0.4], 'accent', undefined, 6), arr([-0.2, 0.4], [0.8, 0.4], 'fixed'),
    txt([0, 2.1], 'moving contact?', 'given', 22), txt([-1.2, -1.85], 'now', 'given', 15), txt([1.8, -1.85], 'later', 'given', 15)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(moveCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (MOVES_ROLL.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => kinds.map((k, i): El2 => txt([-3 + i * 2, 1.45], MOVES_ROLL.includes(k) ? `${i + 1}: travels` : `${i + 1}: stuck`, MOVES_ROLL.includes(k) ? 'truth' : 'fixed', 15)),
  hints: () => [
    [ring([-1.2, -0.4], 0.35), ring([1.8, -0.4], 0.35)],
    [note([0, -0.9], 'curved bodies roll', 15)],
    [note([-2.6, 1.3], 'sharp, glued: stuck', 14)],
    [arcE([1.8, 0.4], 0.8, -262, -90, 'hint'), note([0.9, 1.5], 'touched arc', 14)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => MOVES_FIX.includes(kinds[i]!)), hint: () => [note([0, 1.4], 'stiff or glued: same point', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; A: number; x0: number }, number[]>({
  id: 'contact.moving-contacts/moment-arm-rock', concept: 'contact.moving-contacts', pattern: 'sketch-curve', prompt: 'Sketch the push’s moment arm about O.', difficulty: 3,
  generate: (r) => ({ R: r.pick([1, 2]), A: r.pick([0.5, 1]), x0: r.pick([-1, -0.5, 0.5, 1]) }),
  scene: ({ R, A, x0 }) => {
    const o: V2 = [-3.4, -1.95], s = 0.55, c: V2 = [o[0] + x0 * 0.8, -1.3 + R * s];
    return scene2([-6.4, -3.0, 6.4, 3.4],
      rect(-6.0, -2.6, -0.8, -1.3, 'fixed'), pt(o, 'given', 'O', 5), seg([o[0], -2.9], [o[0], 1.4], 'fixed', 1, true),
      ...disk(c, R * s, 'given', -90), arr(addP(c, [0, R * s + 1.0]), addP(c, [0, R * s + 0.1]), 'accent'),
      ...curl(c, R * s + 0.3, 95, 20, 'accent'), ...curl(c, R * s + 0.3, 85, 160, 'accent'),
      txt([-5.3, 2.4], `R = ${R}`, 'given', 16), txt([-5.3, 1.85], `φ = ${n(A)} sin(πt)`, 'accent', 16),
      seg([o[0], -2.85], [c[0], -2.85], 'given', 1.5), txt([(o[0] + c[0]) / 2, -2.6], `x = ${n(x0)}`, 'given', 13),
      ...plotAxes(0.5, 5.5, -2.6, 2.6, 't', 'arm', [[0.5, '0'], [1.75, '0.5'], [3, '1'], [4.25, '1.5'], [5.5, '2']], [[-2, '−2'], [-1, '−1'], [1, '1'], [2, '2']]));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 25, yMin: -2.6, yMax: 2.6 }),
  truth: ({ R, A, x0 }) => samples((x) => x0 + R * A * Math.sin(PI * (x - 0.5) / 2.5), 0.5, 5.5, 25),
  reveal: ({ R, A, x0 }) => [graph((x) => x0 + R * A * Math.sin(PI * (x - 0.5) / 2.5), 0.5, 5.5, 'truth', 40, false, 3), truthText([3, 2.9], `arm = ${n(x0)} + ${n(R * A)} sin(πt)`, 15)],
  hints: ({ R, A, x0 }) => [
    [ring([0.5, x0], 0.3)],
    [note([1.6, -2.2], 'right, then back', 14)],
    [seg([0.5, x0 + R * A], [5.5, x0 + R * A], 'hint', 1.5, true), seg([0.5, x0 - R * A], [5.5, x0 - R * A], 'hint', 1.5, true)],
    [mark([1.75, x0 + R * A], 'peak'), note([3.4, x0 + R * A + 0.4], `shift R·φ = ${n(R * A)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { x0 }) => p.every((y) => Math.abs(y - x0) < 0.3), hint: () => [note([3, -2.3], 'the contact moves too')] },
  ],
}));

// ═════════════ 2. surface charts ═════════════
/** The chart rectangle u ∈ [0, uMax] (radians, drawn su per unit) × v ∈ [0, vMax], lower-left at o. */
const chartBox = (o: V2, su: number, sv: number, uMax: number, vMax: number, uTicks: [number, string][], vTicks: [number, string][], open = false, names: [string, string] = ['u', 'v']): El2[] => [
  poly(rectPts(o[0], o[1], o[0] + uMax * su, o[1] + vMax * sv), 'fixed', true, 1.5, true, open),
  ...uTicks.flatMap(([x, s]): El2[] => [seg([o[0] + x * su, o[1]], [o[0] + x * su, o[1] + vMax * sv], 'fixed', 1), txt([o[0] + x * su, o[1] - 0.3], s, 'given', 13)]),
  ...vTicks.flatMap(([y, s]): El2[] => [seg([o[0], o[1] + y * sv], [o[0] + uMax * su, o[1] + y * sv], 'fixed', 1), txt([o[0] - 0.3, o[1] + y * sv], s, 'given', 13)]),
  txt([o[0] + uMax * su + 0.3, o[1]], names[0], 'given', 16), txt([o[0], o[1] + vMax * sv + 0.35], names[1], 'given', 16),
];
/** A 3D arc with an arrowhead at its end (circle about the z axis through c at radius r and height z, from a0 to a1 degrees). */
const arc3 = (j: Pj, c: V3, r: number, a0: number, a1: number, role: Role, label?: string): El2[] => {
  const f = (t: number): V3 => [c[0] + r * Math.cos(t * D), c[1] + r * Math.sin(t * D), c[2]];
  const back = a1 - Math.sign(a1 - a0) * 6;
  return [...curve3(j, f, a0, back, 16, role, undefined, 2.2), { k: 'arrow', from: pp(j, f(back)), to: pp(j, f(a1)), role, width: 2.2, ...(label ? { label } : {}) }];
};
const U_TICKS: [number, string][] = [[0, '0'], [PI / 2, 'π/2'], [PI, 'π'], [1.5 * PI, '3π/2'], [2 * PI, '2π']];
const PI_LBL: Record<string, string> = { '0': '0', '45': 'π/4', '90': 'π/2', '-45': '−π/4', '135': '3π/4', '315': '7π/4', '-90': '−π/2' };
const CYL_J = PJ([3.0, -1.7], 1.5);
const cylChart = (uDeg: number, v: number): V3 => [Math.cos(uDeg * D), Math.sin(uDeg * D), v];
P.push(defineProbe<{ ud: number; v: number }, V2>({
  id: 'contact.surface-chart/cylinder-point', concept: 'contact.surface-chart', pattern: 'place-point', prompt: 'Where does (u, v) land on the cylinder?', difficulty: 2,
  generate: (r) => ({ ud: r.pick([0, 45, 90, 315]), v: r.pick([0.5, 1, 1.5]) }),
  scene: ({ ud, v }) => {
    const o: V2 = [-6.6, -1.9], su = 0.62, sv = 1.4, uu = ((ud % 360) + 360) % 360;
    return scene2([-7.4, -2.9, 6.4, 3.6],
      ...chartBox(o, su, sv, 2 * PI, 2, U_TICKS, [[1, '1'], [2, '2']]),
      pt([o[0] + (uu * D) * su, o[1] + v * sv], 'accent', `(${PI_LBL[String(ud)] === undefined ? n(ud) : PI_LBL[String(uu)] ?? PI_LBL[String(ud)]}, ${n(v)})`, 8),
      arr([-2.2, 0.2], [-0.8, 0.2], 'fixed', 'c'),
      ...cylinder(CYL_J, 1, 0, 2, 'given', { us: [0, 90, 180, 270] }),
      ...[0, 90, 180, 270].filter((a) => Math.cos((a - CAM.az) * D) > -0.2).map((a) => txt(addP(pp(CYL_J, [Math.cos(a * D) * 1.25, Math.sin(a * D) * 1.25, 2.05]), [0, 0.3]), a === 0 ? 'u = 0' : a === 90 ? 'π/2' : a === 180 ? 'π' : '3π/2', 'given', 13)),
      ...[0.5, 1, 1.5, 2].map((z) => seg(pp(CYL_J, [1, 0, z]), addP(pp(CYL_J, [1, 0, z]), [0.15, 0]), 'given', 1.5)),
      txt(addP(pp(CYL_J, [1, 0, 1]), [0.55, 0]), 'v ↑', 'given', 13),
      txt([3.0, 3.2], 'c = (cos u, sin u, v)', 'given', 16));
  },
  widget: () => ({ k: 'point', start: [5.2, 2.4], snap: 0.05 }),
  truth: ({ ud, v }) => clP(pp(CYL_J, cylChart(ud, v))),
  tolerance: 0.25,
  reveal: ({ ud, v }) => [...curve3(CYL_J, (t) => cylChart(ud, t), 0, 2, 2, 'truth', undefined, 2), truthPoint(clP(pp(CYL_J, cylChart(ud, v))), 'c(u, v)')],
  hints: ({ ud, v }) => [
    [ring(pp(CYL_J, [1, 0, 0]), 0.35), note(addP(pp(CYL_J, [1, 0, 0]), [0, -0.5]), 'u = 0 here', 14)],
    [...arc3(CYL_J, [0, 0, 0], 1, -10, 60, 'hint', 'u grows')],
    [...curve3(CYL_J, (t) => cylChart(t, v), 0, 360, 40, 'hint', (p) => Math.cos(Math.atan2(p[1], p[0]) - CAM.az * D) >= 0, 2.5)],
    [mark(pp(CYL_J, cylChart(ud, 0)), `u = ${PI_LBL[String(ud)] ?? n(ud)}`)],
  ],
  misconceptions: [
    { test: (p, { ud, v }) => dst(p, pp(CYL_J, cylChart(-ud, v))) < 0.25 && ud % 180 !== 0, hint: () => [note([3, -2.6], 'u turns counter-clockwise', 15)] },
  ],
}));

type LineKind = 'u' | 'v' | 'h';
const LINE_TXT: Record<LineKind, string> = { u: 'u = π/2', v: 'v = 1', h: 'v = u/π' };
const CYLC_J = PJ([0, -1.25], 0.95);
function cylCurve(j: Pj, kind: LineKind | 'e', role: Role): El2[] {
  const fr = (p: V3) => Math.cos(Math.atan2(p[1], p[0]) - CAM.az * D) >= 0;
  if (kind === 'u') return curve3(j, (t) => cylChart(90, t), 0, 2, 2, role, undefined, 3);
  if (kind === 'v') return curve3(j, (t) => cylChart(t, 1), 0, 360, 36, role, fr, 3);
  if (kind === 'h') return curve3(j, (t) => cylChart(t * 180, t), 0, 2, 40, role, fr, 3);
  return curve3(j, (t) => [Math.cos(t * D), Math.sin(t * D), 1 + 0.6 * Math.cos(t * D)], 0, 360, 36, role, fr, 3);
}
P.push(defineProbe<{ kind: LineKind; opts: (LineKind | 'e')[] }, number>({
  id: 'contact.surface-chart/grid-line-image', concept: 'contact.surface-chart', pattern: 'pick-picture', prompt: 'Which curve is this chart line’s image?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(['u', 'v', 'h'] as const), opts: r.shuffle(['u', 'v', 'h', 'e'] as (LineKind | 'e')[]) }),
  scene: ({ kind }) => {
    const o: V2 = [-6.0, -1.6], su = 0.62, sv = 1.2;
    const line: El2 = kind === 'u' ? seg([o[0] + (PI / 2) * su, o[1]], [o[0] + (PI / 2) * su, o[1] + 2 * sv], 'accent', 3.5)
      : kind === 'v' ? seg([o[0], o[1] + sv], [o[0] + 2 * PI * su, o[1] + sv], 'accent', 3.5) : seg([o[0], o[1]], [o[0] + 2 * PI * su, o[1] + 2 * sv], 'accent', 3.5);
    return scene2([-7, -2.6, 6.4, 3.4], ...chartBox(o, su, sv, 2 * PI, 2, U_TICKS, [[1, '1'], [2, '2']]), line,
      txt([o[0] + PI * su, 2.4], LINE_TXT[kind], 'accent', 22), arr([-1.3, 0], [0.4, 0], 'fixed', 'c'),
      ...cylinder(PJ([3.4, -1.6], 1.3), 1, 0, 2, 'given'), txt([3.4, 0.4], '?', 'accent', 30), txt([3.4, 2.9], 'c = (cos u, sin u, v)', 'given', 15));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((k) => card([-1.6, -1.7, 1.6, 1.4], ...cylinder(CYLC_J, 1, 0, 2, 'fixed', {}, 'fixed', 28), ...cylCurve(CYLC_J, k, 'accent'))) }),
  truth: ({ kind, opts }) => opts.indexOf(kind),
  reveal: ({ kind }) => [...cylCurve(PJ([3.4, -1.6], 1.3), kind, 'truth')],
  hints: ({ kind }) => {
    const o: V2 = [-6.0, -1.6], su = 0.62, sv = 1.2;
    return [
      [box([o[0] + PI * su, 2.4], 2.4, 0.7)],
      [note([o[0] + PI * su, -2.3], kind === 'u' ? 'only v changes' : kind === 'v' ? 'only u changes' : 'both change', 15)],
      [note([3.4, -2.3], kind === 'u' ? 'u fixes the angle' : kind === 'v' ? 'v fixes the height' : 'both grow', 15)],
      [...curve3(PJ([3.4, -1.6], 1.3), (t) => cylChart(kind === 'u' ? 90 : t * 180, kind === 'v' ? 1 : kind === 'u' ? t : t), 0, kind === 'u' ? 1 : 0.4, 8, 'hint', undefined, 3)],
    ];
  },
  misconceptions: [
    { test: (p, { kind, opts }) => (kind === 'u' && opts[p] === 'v') || (kind === 'v' && opts[p] === 'u'), hint: () => [note([0, 3.0], 'which coordinate stays fixed?', 15)] },
  ],
}));

type Spot = 'np' | 'sp' | 'seam' | 'eq' | 'dot' | 'lat';
const SPOT_NAME: Record<Spot, string> = { np: 'north pole', sp: 'south pole', seam: 'seam line', eq: 'equator arc', dot: 'a point', lat: 'latitude arc' };
const SPOT_MISS: Spot[] = ['np', 'sp', 'seam'], SPOT_OK: Spot[] = ['eq', 'dot', 'lat'];
const SEAM_CAM: Cam = { az: 160, el: 22 };
function spotEls(j: Pj, R: number, s: Spot, role: Role): El2[] {
  const fr = ballFront(j);
  switch (s) {
    case 'np': return [pt(pp(j, [0, 0, R]), role, undefined, 7)];
    case 'sp': return [pt(pp(j, [0, 0, -R]), role, undefined, 7)];
    case 'seam': return curve3(j, (t) => ballPt(R, t, 180), -90, 90, 24, role, fr, 3.5);
    case 'eq': return curve3(j, (t) => ballPt(R, 0, t), 120, 170, 10, role, fr, 3.5);
    case 'dot': return [pt(pp(j, ballPt(R, 30, 140)), role, undefined, 7)];
    case 'lat': return curve3(j, (t) => ballPt(R, 45, t), 110, 175, 10, role, fr, 3.5);
  }
}
P.push(defineProbe<{ spots: Spot[] }, number[]>({
  id: 'contact.surface-chart/ball-cover', concept: 'contact.surface-chart', pattern: 'pick-picture', prompt: 'Pick every spot this chart misses.', difficulty: 3,
  generate: (r) => {
    const a = r.int(1, 3);
    return { spots: r.shuffle([...r.shuffle([...SPOT_MISS]).slice(0, a), ...r.shuffle([...SPOT_OK]).slice(0, 4 - a)]) };
  },
  scene: () => {
    const o: V2 = [-6.2, -1.7], su = 0.5, sv = 1.0, j = PJ([3.2, 0.1], 2.1, SEAM_CAM);
    return scene2([-7.2, -2.8, 6.2, 3.6],
      ...chartBox(o, su, sv, 2 * PI, PI, [[0, '−180°'], [PI, '0°'], [2 * PI, '180°']], [[0, '−90°'], [PI / 2, '0°'], [PI, '90°']], true, ['v', 'u']),
      txt([o[0] + PI * su, 2.15], 'open: < not ≤', 'given', 15),
      txt([o[0] + PI * su, -2.45], 'v: longitude', 'given', 14), txt([o[0] - 0.9, 3.1], 'u: latitude', 'given', 14),
      arr([-2.2, 0], [-0.6, 0], 'fixed', 'c'),
      ...globe(j, 1, [-45, 0, 45], [0, 60, 120], 'fixed', 40), txt([3.2, 3.1], 'c(u, v) on a ball', 'given', 16));
  },
  widget: ({ spots }) => ({ k: 'pick', options: spots.map((s) => { const j = PJ([0, 0.05], 1.25, SEAM_CAM); return card([-1.8, -1.75, 1.8, 1.65], ...globe(j, 1, [0], [0, 90], 'fixed', 24), ...spotEls(j, 1, s, 'accent'), txt([0, -1.5], SPOT_NAME[s], 'given', 14)); }) }),
  truth: ({ spots }) => spots.map((s, i) => (SPOT_MISS.includes(s) ? i : -1)).filter((i) => i >= 0),
  reveal: () => { const j = PJ([3.2, 0.1], 2.1, SEAM_CAM); return [...spotEls(j, 1, 'np', 'truth'), ...spotEls(j, 1, 'seam', 'truth'), ...spotEls(j, 1, 'sp', 'truth'), truthText([3.2, -2.5], 'poles and seam', 16)]; },
  hints: () => {
    const o: V2 = [-6.2, -1.7], su = 0.5, sv = 1.0;
    return [
      [box([o[0] + PI * su, o[1] + (PI / 2) * sv], 2 * PI * su + 0.3, PI * sv + 0.3)],
      [note([o[0] + PI * su, 2.7], 'edges left out', 15)],
      [seg([o[0], o[1] + PI * sv], [o[0] + 2 * PI * su, o[1] + PI * sv], 'hint', 3), note([o[0] + 2 * PI * su + 0.2, o[1] + PI * sv + 0.35], 'u = 90°', 13)],
      [seg([o[0] + 2 * PI * su, o[1]], [o[0] + 2 * PI * su, o[1] + PI * sv], 'hint', 3), note([o[0] + 2 * PI * su + 0.75, o[1] + 0.6], 'v = ±180°', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { spots }) => p.some((i) => SPOT_OK.includes(spots[i]!)), hint: () => [note([0, 3.0], 'inside points are covered', 15)] },
    { test: (p, { spots }) => spots.some((s, i) => SPOT_MISS.includes(s) && !p.includes(i)), hint: () => [note([0, 3.0], 'check the edges: poles, seam', 15)] },
  ],
}));

// ═════════════ 3. regular surfaces ═════════════
type Shape = 'ball' | 'plane' | 'coneSide' | 'cubeFace' | 'coneTip' | 'cubeEdge';
const SHAPE_NAME: Record<Shape, string> = { ball: 'ball', plane: 'plane', coneSide: 'cone side', cubeFace: 'cube face', coneTip: 'cone tip', cubeEdge: 'cube edge' };
const SH_REG: Shape[] = ['ball', 'plane', 'coneSide', 'cubeFace'], SH_BAD: Shape[] = ['coneTip', 'cubeEdge'];
function shapeEls(kind: Shape, j: Pj, role: Role = 'given', dotRole: Role = 'accent'): El2[] {
  const P3 = (p: V3) => pp(j, p);
  const cone = (): El2[] => {
    const d = camB(j.cam).d, sil = Math.atan2(d[1], d[0]) / D, apex: V3 = [0, 0, 0.9], r = 0.85, z0 = -0.7;
    const fr = (p: V3) => Math.cos(Math.atan2(p[1], p[0]) - sil * D) >= -0.35;
    const side = (a: number): El2 => seg(P3(apex), P3([r * Math.cos(a * D), r * Math.sin(a * D), z0]), role, 2);
    return [...curve3(j, (t) => [r * Math.cos(t * D), r * Math.sin(t * D), z0], 0, 360, 30, role, fr, 2), side(sil + 78), side(sil - 78)];
  };
  const cube = (): El2[] => {
    const h = 0.7, V = (x: number, y: number, z: number) => P3([x * h, y * h, z * h]);
    const E: [V2, V2][] = [[V(1, -1, 1), V(1, 1, 1)], [V(1, 1, 1), V(-1, 1, 1)], [V(-1, 1, 1), V(-1, -1, 1)], [V(-1, -1, 1), V(1, -1, 1)],
      [V(1, -1, -1), V(1, 1, -1)], [V(1, -1, -1), V(1, -1, 1)], [V(1, 1, -1), V(1, 1, 1)], [V(-1, 1, -1), V(-1, 1, 1)], [V(1, 1, -1), V(-1, 1, -1)]];
    return [poly([V(1, -1, -1), V(1, 1, -1), V(1, 1, 1), V(1, -1, 1)], role, true, 2, true), poly([V(1, 1, -1), V(-1, 1, -1), V(-1, 1, 1), V(1, 1, 1)], role, true, 2, true), ...E.map(([a, b]) => seg(a, b, role, 2))];
  };
  switch (kind) {
    case 'ball': return [...globe(j, 1, [0, 45], [0, 90], 'fixed', 24, role), pt(P3(ballPt(1, 30, 15)), dotRole, undefined, 7)];
    case 'plane': return [poly([P3([-1.1, -1.1, 0]), P3([1.1, -1.1, 0]), P3([1.1, 1.1, 0]), P3([-1.1, 1.1, 0])], role, true, 2, true), pt(P3([0.2, 0.1, 0]), dotRole, undefined, 7)];
    case 'coneSide': return [...cone(), pt(P3([0.42 * Math.cos(CAM.az * D), 0.42 * Math.sin(CAM.az * D), 0.1]), dotRole, undefined, 7)];
    case 'coneTip': return [...cone(), pt(P3([0, 0, 0.9]), dotRole, undefined, 7)];
    case 'cubeFace': return [...cube(), pt(P3([0.7, 0.05, 0.05]), dotRole, undefined, 7)];
    case 'cubeEdge': return [...cube(), pt(P3([0.7, 0.7, 0.05]), dotRole, undefined, 7)];
  }
}
P.push(defineProbe<{ shapes: Shape[] }, number[]>({
  id: 'contact.regular-surface/pick-regular', concept: 'contact.regular-surface', pattern: 'pick-picture', prompt: 'Pick every surface regular at the dot.', difficulty: 2,
  generate: (r) => { const a = r.int(1, 2); return { shapes: r.shuffle([...r.shuffle([...SH_BAD]).slice(0, a), ...r.shuffle([...SH_REG]).slice(0, 4 - a)]) }; },
  scene: () => {
    const j = PJ([2.6, -0.2], 1.6), p = pp(j, ballPt(1, 25, 10)), cu = subP(pp(j, ballPt(1, 55, 10)), p), cv = subP(pp(j, ballPt(1, 25, 45)), p);
    return scene2([-6.4, -2.8, 6.4, 3.4],
      chartBoxMini([-5.6, -1.4], 2.6), pt([-4.3, -0.1], 'accent', undefined, 7), arr([-4.3, -0.1], [-3.3, -0.1], 'given', 'u'), arr([-4.3, -0.1], [-4.3, 0.9], 'given', 'v'),
      arr([-2.2, -0.1], [-0.6, -0.1], 'fixed', 'c'),
      ...globe(j, 1, [-30, 0, 30, 60], [0, 30, 60, 90], 'fixed', 36), pt(p, 'accent', undefined, 7),
      arr(p, addP(p, mulP(unitP(cu), 1.1)), 'given', 'c_u'), arr(p, addP(p, mulP(unitP(cv), 1.1)), 'given', 'c_v'),
      txt([0, 2.9], 'smooth · one-to-one · c_u, c_v independent', 'given', 17));
  },
  widget: ({ shapes }) => ({ k: 'pick', options: shapes.map((s) => card([-1.8, -1.75, 1.8, 1.6], ...shapeEls(s, PJ([0, 0.05], 1.0)), txt([0, -1.5], SHAPE_NAME[s], 'given', 14))) }),
  truth: ({ shapes }) => shapes.map((s, i) => (SH_REG.includes(s) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ shapes }) => shapes.map((s, i): El2 => txt([-4.8 + i * 3.2, -2.45], `${i + 1}: ${SH_REG.includes(s) ? 'regular' : 'not'}`, SH_REG.includes(s) ? 'truth' : 'fixed', 15)),
  hints: () => [
    [box([0, 2.9], 9.6, 0.65)],
    [note([2.6, -2.35], 'no tips, creases', 15)],
    [note([-4.3, 2.2], 'flat faces: fine', 15)],
    [note([-4.3, -2.35], 'edges, tips: c_u jumps', 15)],
  ],
  misconceptions: [
    { test: (p, { shapes }) => p.some((i) => shapes[i] === 'coneTip'), hint: () => [note([0, 2.3], 'at the tip c_u, c_v collapse', 15)] },
    { test: (p, { shapes }) => p.some((i) => shapes[i] === 'cubeEdge'), hint: () => [note([0, 2.3], 'an edge is a crease', 15)] },
    { test: (p, { shapes }) => shapes.some((s, i) => (s === 'plane' || s === 'cubeFace') && !p.includes(i)), hint: () => [note([0, 2.3], 'flat is smooth too', 15)] },
  ],
}));
function chartBoxMini(o: V2, w: number): El2 { return poly(rectPts(o[0], o[1], o[0] + w, o[1] + w), 'fixed', true, 1.5, true); }

P.push(defineProbe<{ R: number; u: number; v: number }, V2>({
  id: 'contact.regular-surface/draw-cv', concept: 'contact.regular-surface', pattern: 'place-vector', prompt: 'Draw c_v at the dot (top view).', difficulty: 3,
  generate: (r) => ({ R: r.pick([2, 2.5]), u: r.pick([0, 30, 60, 60, 90]), v: r.pick([0, 45, 90, 135, 180, 225, 270, 315]) }),
  scene: ({ R, u, v }) => {
    const rr = R * Math.cos(u * D), p = mulP(u2(v), rr);
    return scene2([-7.6, -3.9, 7.6, 3.9],
      circ([0, 0], R, 'given', true), u > 0 && u < 90 && circ([0, 0], rr, 'fixed'), seg([0, 0], mulP(u2(v), R), 'fixed', 1, true),
      ...curl([0, 0], R + 0.35, -30, 30, 'fixed', 'v grows'), pt(p, 'accent', undefined, 7),
      txt([-5.6, 2.6], `ρ = ${n(R)}`, 'given', 18), txt([-5.6, 2.0], `latitude u = ${u}°`, 'accent', 16), txt([-5.6, -2.6], 'top view', 'given', 15),
      txt([5.6, 2.6], 'c_v = ∂c/∂v', 'given', 18));
  },
  widget: ({ R, u, v }) => { const p = mulP(u2(v), R * Math.cos(u * D)); return { k: 'vector', from: clP(p), start: clP(addP(p, mulP(u2(v), 1.2))), snap: 0.1 }; },
  truth: ({ R, u, v }) => { const rr = R * Math.cos(u * D); return clP(addP(mulP(u2(v), rr), mulP(u2(v + 90), rr))); },
  tolerance: 0.25,
  reveal: ({ R, u, v }) => { const rr = R * Math.cos(u * D), p = mulP(u2(v), rr); return u >= 89 ? [truthPoint(clP(p), 'c_v = 0')] : [truthArrow(clP(p), clP(addP(p, mulP(u2(v + 90), rr))), 'c_v')]; },
  hints: ({ R, u, v }) => {
    const rr = R * Math.cos(u * D), p = mulP(u2(v), rr);
    return [
      [ring(p, 0.35)],
      [nudge(addP(p, mulP(u2(v), 0.5)), addP(addP(p, mulP(u2(v), 0.5)), mulP(u2(v + 90), 0.9)), 'along the circle')],
      [note([5.6, -2.0], '|c_v| = ρ cos u', 16)],
      [seg(addP(p, mulP(u2(v + 90), -2)), addP(p, mulP(u2(v + 90), 2)), 'hint', 1.5, true), note([5.6, -2.6], `circle radius ${n(cl(rr))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (q, { R, u, v }) => u > 10 && dst(q, addP(mulP(u2(v), R * Math.cos(u * D)), mulP(u2(v + 90), R))) < 0.3, hint: () => [note([-5.6, -3.3], 'shorter near the poles', 15)] },
    { test: (q, { R, u, v }) => u < 89 && dst(q, addP(mulP(u2(v), R * Math.cos(u * D)), mulP(u2(v - 90), R * Math.cos(u * D)))) < 0.3, hint: () => [note([-5.6, -3.3], 'v grows counter-clockwise', 15)] },
  ],
}));

type Defect = 'fold' | 'crease' | 'pinch';
const RULES = ['one-to-one', 'smooth', 'c_u, c_v independent', 'covers everything'];
const DEFECT_RULE: Record<Defect, number> = { fold: 0, crease: 1, pinch: 2 };
function defectEls(kind: Defect): El2[] {
  const ext: V2 = [0.9, 0.7];
  const sheet = (f: (t: number) => V2, a: number, b: number): El2[] => {
    const pts = Array.from({ length: 41 }, (_, i) => f(a + ((b - a) * i) / 40));
    return [poly(pts, 'given', false, 2.5), poly(pts.map((q) => addP(q, ext)), 'fixed', false, 1.5),
      ...[0, 10, 20, 30, 40].map((i) => seg(pts[i]!, addP(pts[i]!, ext), 'fixed', 1))];
  };
  const box0: El2[] = [chartBoxMini([-6.0, -1.3], 2.6), arr([-2.9, 0], [-1.3, 0], 'fixed', 'c')];
  if (kind === 'fold') {
    const f = (t: number): V2 => [2.0 + 1.3 * (t * t - 1), 0.9 * t * (t * t - 1) - 0.2];
    return [...box0, pt([-5.3, 0], 'accent', 'A', 7), pt([-3.9, 0], 'accent', 'B', 7), ...sheet(f, -1.45, 1.45), pt(f(1), 'accent', 'A = B', 8)];
  }
  if (kind === 'crease') {
    const f = (t: number): V2 => [2.4 + 1.6 * t, 1.4 * Math.abs(t) - 0.9];
    return [...box0, seg([-4.7, -1.3], [-4.7, 1.3], 'accent', 3), ...sheet(f, -1.2, 1.2), pt(f(0), 'accent', undefined, 7)];
  }
  const tip: V2 = [2.6, -0.2];
  return [...box0, seg([-6.0, -1.3], [-3.4, -1.3], 'accent', 4),
    ...[0.6, 1.2, 1.8].map((rr) => circ(tip, rr, 'fixed')), ...[0, 60, 120, 180, 240, 300].map((a) => seg(tip, addP(tip, mulP(u2(a), 1.9)), 'fixed', 1)),
    pt(tip, 'accent', 'whole edge', 8)];
}
P.push(defineProbe<{ kind: Defect; order: number[] }, number>({
  id: 'contact.regular-surface/broken-rule', concept: 'contact.regular-surface', pattern: 'pick-picture', prompt: 'Which rule does this chart break?', difficulty: 3,
  generate: (r) => ({ kind: r.pick(['fold', 'crease', 'pinch'] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ kind }) => scene2([-6.6, -2.6, 6.0, 3.0], ...defectEls(kind),
    txt([2.4, 2.5], kind === 'fold' ? 'two → one' : kind === 'crease' ? 'a sharp fold' : 'edge → a point', 'given', 18)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(RULES[k]!, 20)) }),
  truth: ({ kind, order }) => order.indexOf(DEFECT_RULE[kind]),
  reveal: ({ kind }) => [truthText([2.4, -2.2], RULES[DEFECT_RULE[kind]]!, 20)],
  hints: ({ kind }) => [
    [kind === 'fold' ? ring([2.0, -0.2], 0.4) : kind === 'crease' ? ring([2.4, -0.9], 0.4) : ring([2.6, -0.2], 0.4)],
    [note([-4.7, 2.0], kind === 'fold' ? 'count the preimages' : kind === 'crease' ? 'look for corners' : 'look at c_v', 15)],
    [note([-4.7, -2.1], kind === 'pinch' ? 'no fold, corner' : 'not about c_u, c_v', 14)],
    [note([2.4, 1.8], kind === 'fold' ? 'A ≠ B, same image' : kind === 'crease' ? 'slope jumps here' : 'c_v = 0 on edge', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, -2.3], 'a chart may cover a patch', 15)] },
  ],
}));

// ═════════════ 4. tangent plane ═════════════
P.push(defineProbe<{ R: number; u: number; left: boolean }, V2>({
  id: 'contact.tangent-plane/draw-cu', concept: 'contact.tangent-plane', pattern: 'place-vector', prompt: 'Draw c_u at the dot.', difficulty: 2,
  generate: (r) => ({ R: r.pick([1.5, 2]), u: r.pick([-60, -30, 0, 30, 60]), left: r() < 0.3 }),
  scene: ({ R, u, left }) => {
    const sx = left ? -1 : 1, p: V2 = [sx * R * Math.cos(u * D), R * Math.sin(u * D)];
    return scene2([-7, -3.6, 7, 3.6], circ([0, 0], R, 'given', true), seg([0, 0], p, 'fixed', 1, true), pt([0, 0], 'given', undefined, 3),
      arcE([0, 0], 0.5, left ? 180 - Math.max(u, 0) : Math.min(u, 0), left ? 180 - Math.min(u, 0) : Math.max(u, 0), 'fixed', u !== 0 ? `u = ${u}°` : undefined),
      pt(p, 'accent', undefined, 7), txt([-5.2, 2.8], `ρ = ${n(R)}`, 'given', 18), txt([-5.2, 2.2], 'meridian cut', 'given', 15),
      txt([5.0, 2.8], 'c_u = ∂c/∂u', 'given', 18), txt([5.0, 2.2], 'u: latitude', 'given', 15));
  },
  widget: ({ R, u, left }) => { const p: V2 = [(left ? -1 : 1) * R * Math.cos(u * D), R * Math.sin(u * D)]; return { k: 'vector', from: clP(p), start: clP(addP(p, mulP(unitP(p), 1.0))), snap: 0.1 }; },
  truth: ({ R, u, left }) => { const sx = left ? -1 : 1; return clP([sx * R * Math.cos(u * D) - sx * R * Math.sin(u * D), R * Math.sin(u * D) + R * Math.cos(u * D)]); },
  tolerance: 0.25,
  reveal: ({ R, u, left }) => { const sx = left ? -1 : 1, p: V2 = [sx * R * Math.cos(u * D), R * Math.sin(u * D)]; return [truthArrow(clP(p), clP(addP(p, [-sx * R * Math.sin(u * D), R * Math.cos(u * D)])), 'c_u')]; },
  hints: ({ R, u, left }) => {
    const sx = left ? -1 : 1, p: V2 = [sx * R * Math.cos(u * D), R * Math.sin(u * D)], t: V2 = [-sx * Math.sin(u * D), Math.cos(u * D)];
    return [
      [ring(p, 0.35)],
      [...curl([0, 0], R + 0.35, left ? 180 - u + 25 : u - 25, left ? 180 - u - 5 : u + 5, 'hint'), note(addP(p, mulP(unitP(p), 1.3)), 'u grows', 14)],
      [seg(addP(p, mulP(t, -2.2)), addP(p, mulP(t, 2.2)), 'hint', 1.5, true)],
      [note([5.0, -2.6], `|c_u| = ρ = ${n(R)}`, 16)],
    ];
  },
  misconceptions: [
    { test: (q, { R, u, left }) => { const p: V2 = [(left ? -1 : 1) * R * Math.cos(u * D), R * Math.sin(u * D)]; return Math.abs(dotP(unitP(subP(q, p)), unitP(p))) > 0.9; }, hint: () => [note([0, -3.1], 'tangent, not along the radius', 15)] },
    { test: (q, { R, u, left }) => { const sx = left ? -1 : 1, p: V2 = [sx * R * Math.cos(u * D), R * Math.sin(u * D)]; return dst(q, addP(p, [sx * R * Math.sin(u * D), -R * Math.cos(u * D)])) < 0.3; }, hint: () => [note([0, -3.1], 'u grows toward the north', 15)] },
    { test: (q, { R, u, left }) => { const sx = left ? -1 : 1, p: V2 = [sx * R * Math.cos(u * D), R * Math.sin(u * D)]; return R !== 1 && dst(q, addP(p, [-sx * Math.sin(u * D), Math.cos(u * D)])) < 0.25; }, hint: () => [note([0, -3.1], 'length ρ, not 1', 15)] },
  ],
}));

const eggPt = (a: number, b: number, t: number): V2 => [a * Math.cos(t * D), b * Math.sin(t * D)];
const eggTan = (a: number, b: number, t: number): V2 => unitP([-a * Math.sin(t * D), b * Math.cos(t * D)]);
const eggNrm = (a: number, b: number, t: number): V2 => unitP([b * Math.cos(t * D), a * Math.sin(t * D)]);
const eggEl = (a: number, b: number, role: Role = 'given'): El2 => poly(Array.from({ length: 64 }, (_, i) => eggPt(a, b, (i * 360) / 64)), role, true, 2, true);
P.push(defineProbe<{ a: number; b: number; t: number }, V2>({
  id: 'contact.tangent-plane/touch-plane', concept: 'contact.tangent-plane', pattern: 'place-point', prompt: 'Tilt the plane to touch at the dot.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [a, b] = r.pick([[2, 2], [2.6, 1.6], [1.6, 2.4], [2.8, 1.4]] as const), t = r.pick([30, 60, 120, 150, 210, 240, 300, 330]);
      if (Math.abs(dotP(eggTan(a, b, t), unitP([1, -1]))) < 0.9) return { a, b, t };
    }
  },
  scene: ({ a, b, t }) => scene2([-7, -3.6, 7, 3.6], eggEl(a, b), pt([0, 0], 'given', undefined, 3), pt(eggPt(a, b, t), 'accent', undefined, 8),
    txt([-5.4, 2.9], 'side view', 'given', 16), txt([5.0, 2.9], 'plane = line here', 'given', 15)),
  widget: ({ a, b, t }) => { const p = eggPt(a, b, t); return { k: 'point', through: clP(p), start: clP(addP(p, mulP(unitP(p), 1.4))), snap: 0.05 }; },
  truth: ({ a, b, t }) => clP(addP(eggPt(a, b, t), mulP(eggTan(a, b, t), 1.4))),
  judge: (q, { a, b, t }) => {
    const d = subP(q, eggPt(a, b, t)); if (lenP(d) < 0.3) return { ok: false, err: 1 };
    const e = Math.asin(Math.min(1, Math.abs(dotP(unitP(d), eggNrm(a, b, t))))) / D;
    return { ok: e <= 5, err: e };
  },
  reveal: ({ a, b, t }) => { const p = eggPt(a, b, t), tt = eggTan(a, b, t); return [seg(addP(p, mulP(tt, -3)), addP(p, mulP(tt, 3)), 'truth', 3), truthPoint(p)]; },
  hints: ({ a, b, t }) => {
    const p = eggPt(a, b, t), tt = eggTan(a, b, t), nn = eggNrm(a, b, t);
    return [
      [ring(p, 0.4)],
      [nudge(p, addP(p, mulP(nn, 1.2)), 'normal')],
      [note([5.0, -2.6], 'plane ⟂ normal', 16)],
      [{ k: 'param', f: (s) => eggPt(a, b, t + s), from: -14, to: 14, role: 'hint', width: 5 }, seg(addP(p, mulP(tt, -0.6)), addP(p, mulP(tt, 0.6)), 'hint', 2)],
    ];
  },
  misconceptions: [
    { test: (q, { a, b, t }) => { const d = unitP(subP(q, eggPt(a, b, t))); return a !== b && Math.abs(dotP(d, unitP(eggPt(a, b, t)))) < 0.06; }, hint: () => [note([0, -3.2], 'egg: normal ≠ radius', 15)] },
    { test: (q, { a, b, t }) => { const d = unitP(subP(q, eggPt(a, b, t))); return Math.abs(dotP(d, eggNrm(a, b, t))) > 0.9; }, hint: () => [note([0, -3.2], 'touch, do not cut in', 15)] },
  ],
}));

const TAN_IN = ['c_u + 2c_v', '3c_v', 'c_u − c_v', '−c_u', '2c_u + c_v'];
const TAN_OUT = ['n', 'c_u + n', 'c_u × c_v', 'radius r'];
const TP_J = PJ([0.6, -0.3], 2.4);
P.push(defineProbe<{ cards: string[] }, number[]>({
  id: 'contact.tangent-plane/in-plane', concept: 'contact.tangent-plane', pattern: 'pick-picture', prompt: 'Pick every arrow lying in the tangent plane.', difficulty: 2,
  generate: (r) => { const a = r.int(1, 3); return { cards: r.shuffle([...r.shuffle([...TAN_IN]).slice(0, a), ...r.shuffle([...TAN_OUT]).slice(0, 4 - a)]) }; },
  scene: () => {
    const c = ballPt(1, 30, 15), p = pp(TP_J, c), N = ballPt(1, 30, 15), cu = ballPt(1, 30 + 90, 15), cv: V3 = [-Math.sin(15 * D), Math.cos(15 * D), 0];
    const q = (v: V3, s = 0.75) => pp(TP_J, add3(c, mul3(v, s))), pl = (x: number, y: number) => pp(TP_J, add3(c, add3(mul3(cu, x), mul3(cv, y))));
    const cuv = sub3(ballPt(1, 30 + 90, 15), [0, 0, 0]);
    void cuv;
    return scene2([-7, -3.4, 7, 3.6], ...globe(TP_J, 1, [-30, 0, 30, 60], [15, 60, 105, 150], 'fixed', 40),
      poly([pl(-0.8, -0.8), pl(0.8, -0.8), pl(0.8, 0.8), pl(-0.8, 0.8)], 'accent', true, 1.5, true),
      arr(p, q(cu), 'given', 'c_u'), arr(p, q(cv), 'given', 'c_v'), arr(p, q(N, 0.8), 'given', 'n'), seg(pp(TP_J, [0, 0, 0]), p, 'fixed', 1, true), pt(p, 'given', undefined, 5),
      txt([5.2, 2.6], 'tangent plane', 'accent', 18), txt([-5.4, 2.6], 'r: from centre', 'given', 15));
  },
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((s) => textCard(s, 26)) }),
  truth: ({ cards }) => cards.map((s, i) => (TAN_IN.includes(s) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ cards }) => cards.map((s, i): El2 => txt([-5 + i * 3.3, -2.9], `${s}: ${TAN_IN.includes(s) ? 'in' : 'out'}`, TAN_IN.includes(s) ? 'truth' : 'fixed', 15)),
  hints: () => {
    const c = ballPt(1, 30, 15), p = pp(TP_J, c);
    return [
      [ring(p, 0.5)],
      [note([5.2, 1.9], 'mixes of c_u, c_v', 15)],
      [note([5.2, 1.3], 'n sticks out', 15)],
      [note([5.2, 0.7], 'r ∥ n on a ball', 15)],
    ];
  },
  misconceptions: [
    { test: (pk, { cards }) => pk.some((i) => TAN_OUT.includes(cards[i]!)), hint: () => [note([0, 3.2], 'n and r leave the plane', 15)] },
  ],
}));
function sub3(a: V3, b: V3): V3 { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }

// ═════════════ 5. orthogonal charts ═════════════
type GridKind = 'globe' | 'polar' | 'cyl' | 'square' | 'shear' | 'helix';
const GRID_NAME: Record<GridKind, string> = { globe: 'globe lines', polar: 'polar grid', cyl: 'cylinder grid', square: 'square grid', shear: 'sheared grid', helix: 'twisted grid' };
const GR_OK: GridKind[] = ['globe', 'polar', 'cyl', 'square'], GR_BAD: GridKind[] = ['shear', 'helix'];
function gridEls(kind: GridKind): El2[] {
  const j = PJ([0, 0.1], 1.1);
  switch (kind) {
    case 'globe': return globe(j, 1, [-45, 0, 45], [0, 45, 90, 135], 'given', 28);
    case 'polar': return [...[0.4, 0.8, 1.2].map((r) => circ([0, 0.1], r, 'given')), ...[0, 45, 90, 135].map((a) => seg(addP([0, 0.1], mulP(u2(a), -1.3)), addP([0, 0.1], mulP(u2(a), 1.3)), 'given', 1.5))];
    case 'square': return [...[-1, -0.5, 0, 0.5, 1].map((x) => seg([x, -1.0], [x, 1.2], 'given', 1.5)), ...[-1, -0.45, 0.1, 0.65, 1.2].map((y) => seg([-1, y], [1, y], 'given', 1.5))];
    case 'shear': return [...[-1, -0.5, 0, 0.5, 1].map((x) => seg([x - 0.5, -1.0], [x + 0.5, 1.2], 'given', 1.5)), ...[-1, -0.45, 0.1, 0.65, 1.2].map((y) => seg([-1.5 + (y + 1) * 0.4545, y], [0.5 + (y + 1) * 0.4545, y], 'given', 1.5))];
    case 'cyl': return cylinder(PJ([0, -0.9], 0.85), 1, 0, 2, 'given', { us: [0, 60, 120, 180, 240, 300], vs: [0.7, 1.4] }, 'given', 28);
    case 'helix': {
      const jj = PJ([0, -0.9], 0.85), d = camB(jj.cam).d, fr = (p: V3) => p[0] * d[0] + p[1] * d[1] >= 0;
      return [...cylinder(jj, 1, 0, 2, 'given', { vs: [0.7, 1.4] }, 'given', 28), ...[0, 60, 120, 180, 240, 300].flatMap((a) => curve3(jj, (t) => [Math.cos((a + 60 * t) * D), Math.sin((a + 60 * t) * D), t], 0, 2, 12, 'given', fr, 1.3))];
    }
  }
}
P.push(defineProbe<{ kinds: GridKind[] }, number[]>({
  id: 'contact.orthogonal-chart/pick-orthogonal', concept: 'contact.orthogonal-chart', pattern: 'pick-picture', prompt: 'Pick every grid that crosses at right angles.', difficulty: 2,
  generate: (r) => { const a = r.int(1, 2); return { kinds: r.shuffle([...r.shuffle([...GR_BAD]).slice(0, a), ...r.shuffle([...GR_OK]).slice(0, 4 - a)]) }; },
  scene: () => scene2([-6.4, -2.6, 6.4, 3.0],
    ...[-2, -1, 0, 1, 2].map((x) => seg([x - 3.4, -1.8], [x - 3.4, 1.8], 'fixed', 1.5)), ...[-1.5, -0.5, 0.5, 1.5].map((y) => seg([-5.6, y], [-1.2, y], 'fixed', 1.5)),
    arr([-3.4, -0.5], [-2.4, -0.5], 'given', 'c_u'), arr([-3.4, -0.5], [-3.4, 0.5], 'given', 'c_v'), { k: 'arc', c: [-3.4, -0.5], r: 0.3, a0: 0, a1: PI / 2, role: 'accent', label: '90°' },
    txt([-3.4, 2.4], 'c_u · c_v = 0', 'accent', 22), txt([3.4, 0.2], 'lines cross square?', 'given', 18)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map((k) => card([-1.7, -1.75, 1.7, 1.55], ...gridEls(k), txt([0, -1.5], GRID_NAME[k], 'given', 14))) }),
  truth: ({ kinds }) => kinds.map((k, i) => (GR_OK.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => kinds.map((k, i): El2 => txt([1.2 + (i % 2) * 2.8, -0.9 - Math.floor(i / 2) * 0.6], `${i + 1}: ${GR_OK.includes(k) ? 'right angles' : 'skewed'}`, GR_OK.includes(k) ? 'truth' : 'fixed', 15)),
  hints: () => [
    [box([-3.4, 2.4], 3.6, 0.7)],
    [note([3.4, 1.4], 'check every crossing', 15)],
    [note([3.4, 2.1], 'circles ⟂ spokes', 15)],
    [note([3.4, -1.9], 'slanted lines: skewed', 15)],
  ],
  misconceptions: [
    { test: (pk, { kinds }) => kinds.some((k, i) => (k === 'globe' || k === 'polar' || k === 'cyl') && !pk.includes(i)), hint: () => [note([0, -2.3], 'curves can cross square', 15)] },
  ],
}));

P.push(defineProbe<{ a: number; s: number; b: number }, number>({
  id: 'contact.orthogonal-chart/shear-dot', concept: 'contact.orthogonal-chart', pattern: 'set-value', prompt: 'What is c_u · c_v for this chart?', difficulty: 2,
  generate: (r) => ({ a: r.pick([1, 2]), s: r.pick([-1, -0.5, 0.5, 1, 1.5]), b: r.pick([1, 1.5]) }),
  scene: ({ a, s, b }) => scene2([-5.6, -3.2, 5.6, 3.2],
    { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    ...[-3, -2, -1, 0, 1, 2, 3].map((k): El2 => seg([k * a - (2.9 / b) * s, -2.9], [k * a + (2.9 / b) * s, 2.9], 'given', 1)),
    ...[-2, -1, 1, 2].filter((k) => Math.abs(k * b) < 3).map((k): El2 => seg([-5.4, k * b], [5.4, k * b], 'given', 1)),
    arr([0, 0], [a, 0], 'accent', 'c_u', 3.5), arr([0, 0], [s, b], 'accent', 'c_v', 3.5),
    txt([-3.8, 2.6], `c = (${a === 1 ? '' : a}u ${s < 0 ? '−' : '+'} ${Math.abs(s) === 1 ? '' : n(Math.abs(s))}v, ${b === 1 ? '' : n(b)}v)`, 'given', 18)),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ a, s }) => cl(a * s),
  reveal: ({ a, s }) => [truthText([3.6, 2.6], `c_u · c_v = ${n(a * s)}`, 20), seg([s, 0], [s, 0.0001 + 0], 'truth', 1)],
  hints: ({ a, s, b }) => [
    [ring([0, 0], 0.5)],
    [note([3.6, 2.6], 'x·x + y·y', 18)],
    [note([3.6, 2.0], `c_u = (${a}, 0)`, 16), note([3.6, 1.45], `c_v = (${n(s)}, ${n(b)})`, 16)],
    [seg([s, 0], [s, b], 'hint', 1.5, true), mark([s, 0], `x = ${n(s)}`)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(p) < 0.01, hint: () => [note([0, -2.8], 'the lines are slanted', 15)] },
    { test: (p, { a, s }) => Math.abs(p + a * s) < 0.01, hint: () => [note([0, -2.8], 'check the lean’s sign', 15)] },
  ],
}));

P.push(defineProbe<{ ang: number }, V2>({
  id: 'contact.orthogonal-chart/aim-cv', concept: 'contact.orthogonal-chart', pattern: 'place-point', prompt: 'Aim c_v so the grid is orthogonal.', difficulty: 2,
  generate: (r) => ({ ang: r.pick([-30, -20, 15, 20, 30, 40]) }),
  scene: ({ ang }) => {
    const cu = u2(ang);
    return scene2([-5.6, -3.2, 5.6, 3.2], { k: 'grid', step: 1, role: 'fixed' },
      ...[-2, -1, 0, 1, 2].map((k): El2 => seg(addP(mulP(perpP(cu), k * 1.2), mulP(cu, -5)), addP(mulP(perpP(cu), k * 1.2), mulP(cu, 5)), 'fixed', 1.5, true)),
      arr([0, 0], mulP(cu, 2), 'accent', 'c_u', 3.5), pt([0, 0], 'given', undefined, 6),
      txt([-3.9, 2.7], 'u-lines run along c_u', 'given', 15), txt([3.9, -2.7], 'v-lines: you aim', 'given', 15));
  },
  widget: ({ ang }) => ({ k: 'point', through: [0, 0], start: clP(mulP(u2(ang + 45), 2)), snap: 0.05 }),
  truth: ({ ang }) => clP(mulP(u2(ang + 90), 2)),
  judge: (q, { ang }) => {
    if (lenP(q) < 0.3) return { ok: false, err: 1 };
    const e = Math.asin(Math.min(1, Math.abs(dotP(unitP(q), u2(ang))))) / D;
    return { ok: e <= 5, err: e };
  },
  reveal: ({ ang }) => [truthArrow([0, 0], clP(mulP(u2(ang + 90), 2)), 'c_v'), { k: 'arc', c: [0, 0], r: 0.45, a0: ang * D, a1: (ang + 90) * D, role: 'truth', label: '90°' }],
  hints: ({ ang }) => [
    [ring([0, 0], 0.45)],
    [note([3.9, 2.7], 'c_u · c_v = 0', 18)],
    [{ k: 'arc', c: [0, 0], r: 1.0, a0: (ang + 60) * D, a1: (ang + 120) * D, role: 'hint' }],
    [{ k: 'arc', c: [0, 0], r: 0.6, a0: ang * D, a1: (ang + 90) * D, role: 'hint', label: 'quarter turn' }],
  ],
  misconceptions: [
    { test: (q) => lenP(q) > 0.3 && Math.abs(unitP(q)[0]) < 0.05, hint: () => [note([0, -2.9], 'square to c_u, not the page', 15)] },
  ],
}));

// ═════════════ 6. first fundamental form ═════════════
const GJ = PJ([1.8, -0.2], 2.6);
P.push(defineProbe<{ R: number; u: number; dir: 'du' | 'dv'; d: number }, number>({
  id: 'contact.first-fundamental-form/step-length', concept: 'contact.first-fundamental-form', pattern: 'set-value', prompt: 'How long is this step on the ball?', difficulty: 2,
  generate: (r) => ({ R: r.pick([1, 2, 3]), u: r.pick([0, 60, 60]), dir: r.pick(['du', 'dv'] as const), d: r.pick([0.5, 1]) }),
  scene: ({ R, u, dir, d }) => {
    const f = dir === 'du' ? (t: number) => ballPt(1, u + (t * d) / D, 20) : (t: number) => ballPt(1, u, 20 + (t * d) / D);
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [0, 20, 60, 100, 140], 'fixed', 40),
      ...curve3(GJ, f, 0, 1, 16, 'accent', undefined, 4), pt(pp(GJ, f(0)), 'accent', undefined, 6),
      txt([-5, 2.6], `ρ = ${R}`, 'given', 20), txt([-5, 1.9], `at u = ${u}°`, 'given', 17), txt([-5, 1.2], `${dir} = ${n(d)}`, 'accent', 20),
      matrixEl([-5.9, 0.4], [['cᵤ·cᵤ', 'cᵤ·cᵥ'], ['cᵥ·cᵤ', 'cᵥ·cᵥ']]), txt([-6.3, -0.3], 'I =', 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, u, dir, d }) => cl(dir === 'du' ? R * d : R * Math.cos(u * D) * d),
  tolerance: 0.03,
  reveal: ({ R, u, dir, d }) => [truthText([-5, -2.4], `length = ${n(dir === 'du' ? R * d : R * Math.cos(u * D) * d)}`, 20)],
  hints: ({ dir }) => [
    [box([-5, 1.2], 2.2, 0.6)],
    [note([-5, -1.6], dir === 'du' ? 'along a meridian' : 'along a latitude', 15)],
    [note([-5, -2.2], dir === 'du' ? '|c_u| = ρ' : '|c_v| = ρ cos u', 16)],
    [note([-5, -2.8], dir === 'du' ? 'length = |c_u| du' : 'length = |c_v| dv', 16)],
  ],
  misconceptions: [
    { test: (p, { dir, d, R }) => R !== 1 && Math.abs(p - d) < 0.03, hint: () => [note([2, -2.9], 'scale by the stretch |c|', 15)] },
    { test: (p, { dir, d, R, u }) => dir === 'dv' && u > 0 && Math.abs(p - R * d) < 0.03, hint: () => [note([2, -2.9], 'latitude circles are smaller', 15)] },
  ],
}));
function matrixEl(at: V2, rows: readonly (readonly string[])[], role: Role = 'given'): El2 { return mat(at, rows, role, 30); }

const cylFF = (R: number, k: number): (string | number)[][] => {
  switch (k) { case 0: return [[R * R, 0], [0, 1]]; case 1: return [[R, 0], [0, 1]]; case 2: return [[1, 0], [0, R * R]]; default: return [[R * R, R], [R, 1]]; }
};
P.push(defineProbe<{ R: number; order: number[] }, number>({
  id: 'contact.first-fundamental-form/cylinder-matrix', concept: 'contact.first-fundamental-form', pattern: 'pick-picture', prompt: 'Which matrix is I for this cylinder?', difficulty: 2,
  generate: (r) => ({ R: r.pick([2, 3, 4]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ R }) => {
    const j = PJ([3.2, -2.1], 1.2), c: V3 = [Math.cos(25 * D), Math.sin(25 * D), 1.4], p = pp(j, c);
    return scene2([-7, -2.8, 7, 3.4], ...cylinder(j, 1, 0, 3, 'given', { us: [25, 85, 145, 205, 265, 325], vs: [1.4] }),
      arr(p, pp(j, add3(c, [-Math.sin(25 * D) * 0.9, Math.cos(25 * D) * 0.9, 0])), 'accent', 'c_u'), arr(p, pp(j, add3(c, [0, 0, 0.8])), 'accent', 'c_v'),
      txt([-3.6, 2.6], `c = (${R} cos u, ${R} sin u, v)`, 'given', 20),
      txt([-5.6, 0.7], 'I =', 'given', 18), matrixEl([-5.1, 1.4], [['cᵤ·cᵤ', 'cᵤ·cᵥ'], ['cᵥ·cᵤ', 'cᵥ·cᵥ']]));
  },
  widget: ({ R, order }) => ({ k: 'choice', options: order.map((k) => card([-1.6, -1.1, 1.6, 1.1], mat([-0.85, 0.65], cylFF(R, k), 'given', 34))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ R }) => [mat([-5.2, -0.6], cylFF(R, 0), 'truth', 34)],
  hints: ({ R }) => [
    [box([-3.6, 2.6], 6.6, 0.7)],
    [note([-3.6, -0.6], 'dot products of c_u, c_v', 15)],
    [note([-3.6, -1.3], `c_u = (−${R} sin u, ${R} cos u, 0)`, 15)],
    [note([-3.6, -2.0], 'c_v = (0, 0, 1)', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([0, -2.5], 'square the length: c_u·c_u', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, -2.5], 'c_u ⟂ c_v here', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, -2.5], 'u goes around: first entry', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; u: number; du: number; dv: number }, number>({
  id: 'contact.first-fundamental-form/patch-area', concept: 'contact.first-fundamental-form', pattern: 'set-value', prompt: 'About how big is the image patch?', difficulty: 3,
  generate: (r) => ({ R: r.pick([1, 2]), u: r.pick([0, 60]), du: r.pick([0.1, 0.2]), dv: r.pick([0.2, 0.5]) }),
  scene: ({ R, u, du, dv }) => {
    const v0 = 30, q = (uu: number, vv: number) => pp(GJ, ballPt(1, uu, vv)), a = u - (du / D) / 2, b = u + (du / D) / 2;
    const patch: V2[] = [...Array.from({ length: 9 }, (_, i) => q(a, v0 + ((dv / D) * i) / 8)), ...Array.from({ length: 9 }, (_, i) => q(b, v0 + ((dv / D) * (8 - i)) / 8))];
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [0, 30, 60, 90, 120, 150], 'fixed', 40), poly(patch, 'accent', true, 2.5, true),
      chartBoxMini([-6.4, -1.8], 2.4), rect(-5.5, -0.9, -5.5 + dv * 2.2, -0.9 + du * 2.2, 'accent'), txt([-5.2, 0.95], `du = ${n(du)}, dv = ${n(dv)}`, 'accent', 15),
      txt([-5.2, 2.7], `ρ = ${R}, u = ${u}°`, 'given', 18), txt([-5.2, -2.4], 'chart patch', 'given', 14), arr([-3.7, -0.6], [-1.6, -0.6], 'fixed', 'c'));
  },
  widget: () => ({ k: 'value', min: 0, max: 0.6, step: 0.005, start: 0.6, display: 'slider' }),
  truth: ({ R, u, du, dv }) => cl(R * R * Math.cos(u * D) * du * dv),
  tolerance: 0.008,
  reveal: ({ R, u, du, dv }) => [truthText([4.4, -2.6], `area ≈ ${n(R * R * Math.cos(u * D) * du * dv, 3)}`, 20)],
  hints: ({ u }) => [
    [box([-5.2, 0.95], 3.6, 0.55)],
    [note([4.4, 2.8], 'sides: |c_u| du, |c_v| dv', 15)],
    [note([4.4, 2.2], 'area = √(det I)·du·dv', 15)],
    [note([4.4, 1.6], `√det I = ρ² cos ${u}°`, 15)],
  ],
  misconceptions: [
    { test: (p, { du, dv }) => Math.abs(p - du * dv) < 0.006, hint: () => [note([4.4, -1.8], 'the ball stretches the patch', 15)] },
    { test: (p, { R, du, dv, u }) => u > 0 && Math.abs(p - R * R * du * dv) < 0.006, hint: () => [note([4.4, -1.8], 'longitude steps shrink: cos u', 15)] },
  ],
}));

// ═════════════ 7. metric tensor M ═════════════
P.push(defineProbe<{ R: number; u: number; w: number }, number>({
  id: 'contact.metric-tensor/latitude-speed', concept: 'contact.metric-tensor', pattern: 'set-value', prompt: 'How fast does the point really move?', difficulty: 2,
  generate: (r) => ({ R: r.pick([1, 2]), u: r.pick([0, 30, 60, 60]), w: r.pick([1, 2]) }),
  scene: ({ R, u, w }) => {
    const p = pp(GJ, ballPt(1, u, 20)), t = subP(pp(GJ, ballPt(1, u, 32)), p);
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 40),
      ...curve3(GJ, (tt) => ballPt(1, u, tt), 0, 360, 48, 'accent', ballFront(GJ), 2.5), pt(p, 'accent', undefined, 7),
      arr(p, addP(p, mulP(unitP(t), 1.0)), 'accent', 'v̇'),
      txt([-5, 2.6], `ρ = ${R}`, 'given', 20), txt([-5, 1.9], `latitude ${u}°`, 'given', 17), txt([-5, 1.2], `v̇ = ${w} rad/s`, 'accent', 18), txt([-5, 0.5], 'u̇ = 0', 'given', 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, u, w }) => cl(R * Math.cos(u * D) * w),
  tolerance: 0.03,
  reveal: ({ R, u, w }) => [truthText([-5, -2.4], `speed = ${n(R * Math.cos(u * D) * w)}`, 20)],
  hints: ({ R, u }) => [
    [box([-5, 1.2], 2.8, 0.6)],
    [note([-5, -0.5], 'speed = |c_v| v̇', 16)],
    [note([-5, -1.1], 'M = diag(ρ, ρ cos u)', 15)],
    [note([-5, -1.7], `circle radius ${n(cl(R * Math.cos(u * D)))}`, 15), ...curve3(GJ, (tt) => [0, 0, 0], 0, 1, 1, 'hint'), seg(pp(GJ, [0, 0, Math.sin(u * D)]), pp(GJ, ballPt(1, u, 20)), 'hint', 2)],
  ],
  misconceptions: [
    { test: (p, { w }) => Math.abs(p - w) < 0.03, hint: () => [note([2, -2.9], 'rate × stretch = speed', 15)] },
    { test: (p, { R, w, u }) => u > 0 && Math.abs(p - R * w) < 0.03, hint: () => [note([2, -2.9], 'latitude circles are smaller', 15)] },
  ],
}));

P.push(defineProbe<{ R: number }, number[]>({
  id: 'contact.metric-tensor/cv-length-sketch', concept: 'contact.metric-tensor', pattern: 'sketch-curve', prompt: 'Sketch |c_v| from equator to pole.', difficulty: 2,
  generate: (r) => ({ R: r.pick([1, 1.5, 2]) }),
  scene: ({ R }) => scene2([-6.4, -0.9, 6.4, 3.4],
    circ([-3.6, 1.1], 1.6, 'given', true), ...[0, 30, 60].map((a) => seg([-3.6 - 1.6 * Math.cos(a * D), 1.1 + 1.6 * Math.sin(a * D)], [-3.6 + 1.6 * Math.cos(a * D), 1.1 + 1.6 * Math.sin(a * D)], 'fixed', 1.5)),
    seg([-3.6, 1.1], [-2.0, 1.1], 'accent', 3), txt([-2.8, 0.85], `ρ = ${n(R)}`, 'accent', 14), txt([-3.6, -0.7], 'latitude circles', 'given', 14),
    ...plotAxes(0.5, 5.5, 0, 2.4, 'u', '|c_v|', [[0.5, '0°'], [2.17, '30°'], [3.83, '60°'], [5.5, '90°']], [[1, '1'], [2, '2']])),
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 25, yMin: 0, yMax: 2.4 }),
  truth: ({ R }) => samples((x) => R * Math.cos(((x - 0.5) / 5) * PI / 2), 0.5, 5.5, 25),
  reveal: ({ R }) => [graph((x) => R * Math.cos(((x - 0.5) / 5) * PI / 2), 0.5, 5.5, 'truth', 40, false, 3), truthText([4.2, 2.6], '|c_v| = ρ cos u', 16)],
  hints: ({ R }) => [
    [ring([0.5, R], 0.3)],
    [note([3, 2.9], 'shrinks poleward', 15)],
    [mark([5.5, 0], 'pole: 0'), mark([0.5, R], `ρ = ${n(R)}`)],
    [mark([3.83, R / 2], 'cos 60° = ½')],
  ],
  misconceptions: [
    { test: (p) => p[24]! > 0.4, hint: () => [note([3, 1.6], 'pole: circle is a point', 15)] },
    { test: (p, { R }) => p.every((y) => Math.abs(y - R) < 0.3), hint: () => [note([3, 1.6], 'only |c_u| stays ρ', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; ud: number; vd: number }, V2>({
  id: 'contact.metric-tensor/cylinder-velocity', concept: 'contact.metric-tensor', pattern: 'place-vector', prompt: 'Draw the point’s real velocity.', difficulty: 2,
  generate: (r) => { for (;;) { const R = r.pick([2, 3]), ud = r.pick([0.5, 1]), vd = r.pick([-1, 1, 2]); if (R * ud <= 3) return { R, ud, vd }; } },
  scene: ({ R, ud, vd }) => {
    const j = PJ([-4.6, -2.3], 0.9);
    return scene2([-7.4, -3.2, 5.4, 3.4], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
      ...cylinder(j, 1, 0, 3, 'given', { us: [25], vs: [1.5] }), pt(pp(j, [Math.cos(25 * D), Math.sin(25 * D), 1.5]), 'accent', undefined, 6),
      txt([-4.6, 2.9], `radius ${R}`, 'given', 16), txt([-4.6, 2.3], `u̇ = ${n(ud)}, v̇ = ${n(vd)}`, 'accent', 16),
      txt([3.9, -0.4], 'around', 'given', 14), txt([0.6, 3.0], 'along', 'given', 14), pt([0, 0], 'given', undefined, 5));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [1, 1], snap: 0.1 }),
  truth: ({ R, ud, vd }) => clP([R * ud, vd]),
  tolerance: 0.2,
  reveal: ({ R, ud, vd }) => [truthArrow([0, 0], clP([R * ud, vd]), 'M α̇')],
  hints: ({ R, ud }) => [
    [ring([0, 0], 0.4)],
    [nudge([0, -0.6], [1.5, -0.6], 'around: stretched')],
    [note([3.0, 2.3], 'M = diag(R, 1)', 16)],
    [seg([0, -0.15], [R * ud, -0.15], 'hint', 3), note([R * ud, -0.6], `${R}·${n(ud)}`, 14)],
  ],
  misconceptions: [
    { test: (q, { ud, vd }) => dst(q, [ud, vd]) < 0.2, hint: () => [note([2.5, -2.6], 'u̇ is a turn rate: ×R', 15)] },
    { test: (q, { R, ud, vd }) => dst(q, [ud, R * vd]) < 0.2, hint: () => [note([2.5, -2.6], 'stretch the around part', 15)] },
  ],
}));

// ═════════════ 8. Gauss map ═════════════
const SPH_C: V2 = [3.4, 0];
P.push(defineProbe<{ R: number; th: number; cap: boolean }, V2>({
  id: 'contact.gauss-map/cylinder-normal', concept: 'contact.gauss-map', pattern: 'place-point', prompt: 'Where is this normal on the unit sphere?', difficulty: 2,
  generate: (r) => ({ R: r.pick([1.5, 2]), th: r.pick([0, 45, 120, 160, 210, 270, 315]), cap: r() < 0.2 }),
  scene: ({ R, th, cap }) => {
    const c: V2 = [-3.4, 0], p = cap ? addP(c, mulP(u2(th), R * 0.45)) : addP(c, mulP(u2(th), R));
    return scene2([-7, -3.2, 7, 3.2], circ(c, R, 'given', true), pt(c, 'given', undefined, 3), pt(p, 'accent', undefined, 8),
      circ(SPH_C, 1.8, 'fixed'), seg([SPH_C[0] - 1.8, 0], [SPH_C[0] + 1.8, 0], 'fixed', 1, true), seg([SPH_C[0], -1.8], [SPH_C[0], 1.8], 'fixed', 1, true), pt(SPH_C, 'fixed', undefined, 3),
      txt([-3.4, 2.75], cap ? 'dot on lid' : 'top view: cylinder', 'given', 15), txt([3.4, 2.75], 'unit sphere (top)', 'given', 15), txt([5.6, -1.9], '1 = this radius', 'fixed', 13));
  },
  widget: () => ({ k: 'point', start: [SPH_C[0] + 0.6, -2.4], snap: 0.05 }),
  truth: ({ th, cap }) => clP(cap ? SPH_C : addP(SPH_C, mulP(u2(th), 1.8))),
  tolerance: 0.25,
  reveal: ({ th, cap }) => [truthPoint(clP(cap ? SPH_C : addP(SPH_C, mulP(u2(th), 1.8))), 'n'), ...(cap ? [] : [truthArrow(SPH_C, clP(addP(SPH_C, mulP(u2(th), 1.8))))])],
  hints: ({ R, th, cap }) => {
    const c: V2 = [-3.4, 0], p = cap ? addP(c, mulP(u2(th), R * 0.45)) : addP(c, mulP(u2(th), R));
    return [
      [ring(p, 0.35)],
      [cap ? note(addP(p, [0, 0.6]), 'normal: straight up', 14) : nudge(p, addP(p, mulP(u2(th), 1.0)), 'outward')],
      [note([3.4, -2.6], cap ? 'up = the pole' : 'horizontal: equator', 15)],
      [cap ? mark(SPH_C, 'top') : nudge(SPH_C, addP(SPH_C, mulP(u2(th), 0.8)), 'same direction')],
    ];
  },
  misconceptions: [
    { test: (q, { th, cap }) => !cap && dst(q, addP(SPH_C, mulP(u2(th + 180), 1.8))) < 0.3, hint: () => [note([0, -2.9], 'outward, not inward', 15)] },
    { test: (q, { th, R, cap }) => !cap && dst(q, addP(SPH_C, mulP(u2(th), R))) < 0.3 && R !== 1.8, hint: () => [note([0, -2.9], 'unit length: on the sphere', 15)] },
  ],
}));

type GShape = 'plane' | 'cyl' | 'cone' | 'ball';
const GS_NAME: Record<GShape, string> = { plane: 'a plane', cyl: 'a cylinder', cone: 'a cone', ball: 'a ball' };
function gaussImage(kind: GShape, j: Pj, role: Role): El2[] {
  const fr = ballFront(j);
  switch (kind) {
    case 'plane': return [pt(pp(j, [0, 0, 1]), role, undefined, 7)];
    case 'cyl': return curve3(j, (t) => ballPt(1, 0, t), 0, 360, 36, role, fr, 3.5);
    case 'cone': return curve3(j, (t) => ballPt(1, 30, t), 0, 360, 36, role, fr, 3.5);
    case 'ball': return [circ(j.o, j.s, role, true)];
  }
}
P.push(defineProbe<{ kind: GShape; order: GShape[] }, number>({
  id: 'contact.gauss-map/shape-image', concept: 'contact.gauss-map', pattern: 'pick-picture', prompt: 'Which picture is its Gauss image?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(['plane', 'cyl', 'cone', 'ball'] as const), order: r.shuffle(['plane', 'cyl', 'cone', 'ball'] as GShape[]) }),
  scene: ({ kind }) => {
    const j = PJ([-2.6, 0], 1.5);
    const body: El2[] = kind === 'plane' ? [poly([pp(j, [-1.2, -1.2, 0]), pp(j, [1.2, -1.2, 0]), pp(j, [1.2, 1.2, 0]), pp(j, [-1.2, 1.2, 0])], 'given', true, 2, true), ...[-0.6, 0, 0.6].map((x) => arr(pp(j, [x, 0, 0]), pp(j, [x, 0, 0.8]), 'accent'))]
      : kind === 'cyl' ? [...cylinder(PJ([-2.6, -1.4], 1.1), 1, 0, 2.4, 'given'), ...[-30, 25, 80].map((a) => arr(pp(PJ([-2.6, -1.4], 1.1), [Math.cos(a * D), Math.sin(a * D), 1.2]), pp(PJ([-2.6, -1.4], 1.1), [1.7 * Math.cos(a * D), 1.7 * Math.sin(a * D), 1.2]), 'accent'))]
        : kind === 'cone' ? [...shapeEls('coneSide', j, 'given', 'given').slice(0, -1), ...[-30, 25, 80].map((a) => { const p: V3 = [0.42 * Math.cos(a * D), 0.42 * Math.sin(a * D), 0.1], nn: V3 = [Math.cos(a * D) * 0.85, Math.sin(a * D) * 0.85, 0.52]; return arr(pp(j, p), pp(j, add3(p, mul3(nn, 0.8))), 'accent'); })]
          : [...globe(j, 1, [0, 45], [0, 90], 'fixed', 30), ...[[30, 10], [-20, 40], [60, 80]].map(([a, b]) => arr(pp(j, ballPt(1, a!, b!)), pp(j, ballPt(1.6, a!, b!)), 'accent'))];
    return scene2([-7, -3.0, 7, 3.0], ...body, txt([-2.6, 2.6], GS_NAME[kind], 'given', 20), arr([0.6, 0], [2.2, 0], 'fixed', 'Gauss map'), ...unitSphere(PJ([4.4, 0], 1.5)), txt([4.4, 2.6], '?', 'accent', 28));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => { const j = PJ([0, 0], 1.1); return card([-1.7, -1.4, 1.7, 1.4], ...unitSphere(j), ...gaussImage(k, j, 'accent')); }) }),
  truth: ({ kind, order }) => order.indexOf(kind),
  reveal: ({ kind }) => gaussImage(kind, PJ([4.4, 0], 1.5), 'truth'),
  hints: ({ kind }) => [
    [ring([-2.6, 0], 1.6)],
    [note([-2.6, -2.5], 'collect every normal', 15)],
    [note([4.4, -2.4], kind === 'plane' ? 'all normals equal?' : kind === 'ball' ? 'every direction?' : 'normals tilt how?', 15)],
    [note([4.4, -1.8], kind === 'plane' ? 'one direction only' : kind === 'cyl' ? 'all horizontal' : kind === 'cone' ? 'all tilted equally' : 'all directions occur', 14)],
  ],
  misconceptions: [
    { test: (p, { kind, order }) => kind === 'cone' && order[p] === 'cyl', hint: () => [note([0, -2.7], 'cone normals tilt upward', 15)] },
    { test: (p, { kind, order }) => kind === 'cyl' && order[p] === 'ball', hint: () => [note([0, -2.7], 'no normal points up', 15)] },
  ],
}));

P.push(defineProbe<{ a: number; b: number; t: number }, V2>({
  id: 'contact.gauss-map/egg-normal', concept: 'contact.gauss-map', pattern: 'place-vector', prompt: 'Draw the outward unit normal at the dot.', difficulty: 2,
  generate: (r) => { const [a, b] = r.pick([[2.6, 1.6], [1.6, 2.4], [2.8, 1.4], [2, 2]] as const); return { a, b, t: r.pick([20, 45, 70, 110, 135, 200, 250, 300, 330]) }; },
  scene: ({ a, b, t }) => scene2([-7, -3.6, 7, 3.6], { k: 'grid', step: 1, role: 'fixed' }, eggEl(a, b), pt([0, 0], 'given', undefined, 3), pt(eggPt(a, b, t), 'accent', undefined, 7),
    txt([-5.4, 3.0], 'egg, side view', 'given', 16), txt([5.2, 3.0], 'grid step 1', 'fixed', 14)),
  widget: ({ a, b, t }) => ({ k: 'vector', from: clP(eggPt(a, b, t)), start: clP(addP(eggPt(a, b, t), mulP(eggTan(a, b, t), 1))), snap: 0.05 }),
  truth: ({ a, b, t }) => clP(addP(eggPt(a, b, t), eggNrm(a, b, t))),
  tolerance: 0.2,
  reveal: ({ a, b, t }) => [truthArrow(clP(eggPt(a, b, t)), clP(addP(eggPt(a, b, t), eggNrm(a, b, t))), 'n')],
  hints: ({ a, b, t }) => {
    const p = eggPt(a, b, t), tt = eggTan(a, b, t);
    return [
      [ring(p, 0.35)],
      [seg(addP(p, mulP(tt, -1.5)), addP(p, mulP(tt, 1.5)), 'hint', 1.5, true), note(addP(p, mulP(tt, 1.9)), 'tangent', 14)],
      [note([5.2, -2.9], 'n ⟂ tangent, outward', 15)],
      [circ(p, 1, 'hint', false, true), note([-5.4, -2.9], 'length 1', 15)],
    ];
  },
  misconceptions: [
    { test: (q, { a, b, t }) => a !== b && dst(q, addP(eggPt(a, b, t), unitP(eggPt(a, b, t)))) < 0.2 && dst(q, addP(eggPt(a, b, t), eggNrm(a, b, t))) > 0.2, hint: () => [note([0, -3.2], 'normal ⟂ surface, not radius', 15)] },
    { test: (q, { a, b, t }) => dst(q, subP(eggPt(a, b, t), eggNrm(a, b, t))) < 0.25, hint: () => [note([0, -3.2], 'outward, not inward', 15)] },
  ],
}));

// ═════════════ 9. second fundamental form ═════════════
P.push(defineProbe<{ R: number }, number[]>({
  id: 'contact.second-fundamental-form/cylinder-bend-sketch', concept: 'contact.second-fundamental-form', pattern: 'sketch-curve', prompt: 'Sketch the bending against direction angle.', difficulty: 3,
  generate: (r) => ({ R: r.pick([0.5, 1, 2]) }),
  scene: ({ R }) => {
    const j = PJ([-3.6, -1.4], 1.1), c: V3 = [Math.cos(25 * D), Math.sin(25 * D), 1.2], p = pp(j, c), ax = pp(j, add3(c, [0, 0, 1])), ar = pp(j, add3(c, [-Math.sin(25 * D), Math.cos(25 * D), 0]));
    const dir = addP(p, mulP(unitP(addP(subP(ax, p), subP(ar, p))), 1.1));
    return scene2([-6.6, -1.9, 6.6, 3.6], ...cylinder(j, 1, 0, 2.4, 'given'), arr(p, ax, 'fixed', 'axis'), arr(p, ar, 'fixed', 'around'), arr(p, dir, 'accent', 'φ'),
      txt([-3.6, 3.1], `radius ${n(R)}`, 'given', 17),
      ...plotAxes(0.5, 5.5, 0, 2.4, 'φ', 'bend', [[0.5, '0°'], [1.75, '45°'], [3, '90°'], [4.25, '135°'], [5.5, '180°']], [[0.5, '0.5'], [1, '1'], [2, '2']]));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 25, yMin: 0, yMax: 2.4 }),
  truth: ({ R }) => samples((x) => Math.sin(((x - 0.5) / 5) * PI) ** 2 / R, 0.5, 5.5, 25),
  reveal: ({ R }) => [graph((x) => Math.sin(((x - 0.5) / 5) * PI) ** 2 / R, 0.5, 5.5, 'truth', 40, false, 3), truthText([3, 2.9], 'sin²φ / R', 18)],
  hints: ({ R }) => [
    [ring([0.5, 0], 0.3), note([1.3, 0.35], 'along axis', 13)],
    [note([3, 2.9], 'straight along, round', 14)],
    [mark([0.5, 0], '0'), mark([3, 1 / R], `1/R = ${n(1 / R)}`), mark([5.5, 0], '0')],
    [mark([1.75, 0.5 / R], 'half way')],
  ],
  misconceptions: [
    { test: (p, { R }) => p.every((y) => Math.abs(y - 1 / R) < 0.25), hint: () => [note([3, 2.3], 'along the axis: straight', 15)] },
  ],
}));

P.push(defineProbe<{ angs: number[] }, number[]>({
  id: 'contact.second-fundamental-form/saddle-up', concept: 'contact.second-fundamental-form', pattern: 'pick-picture', prompt: 'Pick every direction that bends up.', difficulty: 3,
  generate: (r) => {
    const up = [0, 20, 30, 150, 160], dn = [60, 70, 90, 110, 120], a = r.int(1, 3);
    return { angs: r.shuffle([...r.shuffle(up).slice(0, a), ...r.shuffle(dn).slice(0, 4 - a)]) };
  },
  scene: () => {
    const j = PJ([0, -0.3], 1.25, { az: 35, el: 28 }), z = (x: number, y: number) => 0.55 * (x * x - y * y);
    const lines: El2[] = [...[-1, -0.5, 0, 0.5, 1].map((x) => poly(Array.from({ length: 13 }, (_, i) => { const y = -1 + i / 6; return pp(j, [x, y, z(x, y)]); }), 'fixed', false, 1.3)),
      ...[-1, -0.5, 0, 0.5, 1].map((y) => poly(Array.from({ length: 13 }, (_, i) => { const x = -1 + i / 6; return pp(j, [x, y, z(x, y)]); }), 'fixed', false, 1.3))];
    return scene2([-7, -2.6, 7, 3.0], ...lines, poly(Array.from({ length: 13 }, (_, i) => { const x = -1 + i / 6; return pp(j, [x, 0, z(x, 0)]); }), 'accent', false, 3),
      poly(Array.from({ length: 13 }, (_, i) => { const y = -1 + i / 6; return pp(j, [0, y, z(0, y)]); }), 'given', false, 3),
      txt([0, 2.6], 'saddle z = x² − y²', 'given', 18),
      poly(Array.from({ length: 21 }, (_, i) => { const x = -1 + i / 10; return [-5 + 1.2 * x, -0.6 + 0.9 * x * x] as V2; }), 'accent', false, 3), txt([-5, -1.4], 'along x', 'accent', 15),
      poly(Array.from({ length: 21 }, (_, i) => { const x = -1 + i / 10; return [5 + 1.2 * x, 0.3 - 0.9 * x * x] as V2; }), 'given', false, 3), txt([5, -1.4], 'along y', 'given', 15),
      txt([-5, 1.6], 'top view: x →, y ↑', 'given', 14));
  },
  widget: ({ angs }) => ({ k: 'pick', options: angs.map((a) => card([-1.6, -1.3, 1.6, 1.3], seg([-1.2, 0], [1.2, 0], 'fixed', 1), seg([0, -1.1], [0, 1.1], 'fixed', 1), txt([1.35, -0.2], 'x', 'fixed', 13), txt([0.2, 1.15], 'y', 'fixed', 13),
    seg(mulP(u2(a), -1.1), mulP(u2(a), 1.1), 'accent', 4), txt([-0.9, 1.0], dg(a), 'given', 14))) }),
  truth: ({ angs }) => angs.map((a, i) => (Math.cos(2 * a * D) > 0 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ angs }) => angs.map((a, i): El2 => txt([-4.5 + i * 3, -2.2], `${dg(a)}: ${Math.cos(2 * a * D) > 0 ? 'up' : 'down'}`, Math.cos(2 * a * D) > 0 ? 'truth' : 'fixed', 15)),
  hints: () => [
    [ring([-5, -0.6], 0.6), ring([5, 0.3], 0.6)],
    [note([-5, 0.6], 'near x: up', 15)],
    [note([5, 1.2], 'switch at 45°', 15)],
    [note([0, -2.2], 'bend ∝ cos 2φ', 16)],
  ],
  misconceptions: [
    { test: (p, { angs }) => p.some((i) => Math.cos(2 * angs[i]! * D) < 0), hint: () => [note([0, -2.2], 'near y it bends down', 15)] },
  ],
}));

type BendCase = 'plane' | 'ball' | 'around' | 'along';
P.push(defineProbe<{ kind: BendCase; R: number }, number>({
  id: 'contact.second-fundamental-form/bend-value', concept: 'contact.second-fundamental-form', pattern: 'set-value', prompt: 'How sharply does it bend this way?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(['plane', 'plane', 'ball', 'around', 'along'] as const), R: r.pick([0.5, 1, 2, 4]) }),
  scene: ({ kind, R }) => {
    const j = PJ([0, -0.6], 1.5);
    let body: El2[] = [], c: V3 = [0, 0, 0], d: V3 = [1, 0, 0];
    if (kind === 'plane') { body = [poly([pp(j, [-1.8, -1.8, 0]), pp(j, [1.8, -1.8, 0]), pp(j, [1.8, 1.8, 0]), pp(j, [-1.8, 1.8, 0])], 'given', true, 2, true)]; c = [0, 0, 0]; d = [-0.6, 0.8, 0]; }
    else if (kind === 'ball') { body = globe(PJ([0, 0], 1.6), 1, [-30, 0, 30, 60], [0, 45, 90, 135], 'fixed', 36); c = ballPt(1, 20, 25); d = [-Math.sin(25 * D), Math.cos(25 * D), 0]; }
    else { body = cylinder(PJ([0, -1.6], 1.3), 1, 0, 2.4, 'given'); c = [Math.cos(25 * D), Math.sin(25 * D), 1.2]; d = kind === 'along' ? [0, 0, 1] : [-Math.sin(25 * D), Math.cos(25 * D), 0]; }
    const jj = kind === 'plane' ? j : kind === 'ball' ? PJ([0, 0], 1.6) : PJ([0, -1.6], 1.3);
    const p = pp(jj, c), q = pp(jj, add3(c, mul3(d, 0.9)));
    return scene2([-7, -3.0, 7, 3.2], ...body, pt(p, 'accent', undefined, 6), arr(p, q, 'accent', 'direction'),
      txt([-4.8, 2.6], kind === 'plane' ? 'a flat plane' : kind === 'ball' ? `ball radius ${n(R)}` : `cylinder radius ${n(R)}`, 'given', 18),
      kind === 'along' || kind === 'around' ? txt([-4.8, 1.9], kind === 'along' ? 'along the axis' : 'around the axis', 'accent', 16) : null,
      txt([4.6, 2.6], 'unit-speed walk', 'given', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 2.2, step: 0.05, start: 1.2, display: 'slider' }),
  truth: ({ kind, R }) => cl(kind === 'plane' || kind === 'along' ? 0 : 1 / R),
  tolerance: 0.03,
  reveal: ({ kind, R }) => [truthText([4.6, -2.4], `bend = ${n(kind === 'plane' || kind === 'along' ? 0 : 1 / R)}`, 20)],
  hints: ({ kind }) => [
    [box([-4.8, 2.6], 4.4, 0.6)],
    [note([4.6, 1.9], 'does n tilt?', 16)],
    [note([4.6, 1.3], kind === 'plane' || kind === 'along' ? 'path stays straight?' : 'path is a circle', 15)],
    [note([4.6, 0.7], 'bend = 1 / radius', 15)],
  ],
  misconceptions: [
    { test: (p, { kind }) => (kind === 'plane' || kind === 'along') && p > 0.1, hint: () => [note([0, -2.7], 'straight path: no bending', 15)] },
    { test: (p, { kind, R }) => (kind === 'ball' || kind === 'around') && R !== 1 && Math.abs(p - R) < 0.03, hint: () => [note([0, -2.7], 'bigger radius bends less', 15)] },
  ],
}));

// ═════════════ 10. Gauss frame ═════════════
const sphereLines = (R: number, lats: number[], lons: number[]): El3[] => [
  ...lats.map((la): El3 => ({ k: 'path3', pts: Array.from({ length: 49 }, (_, i) => ballPt(R, la, (i * 360) / 48)), role: 'fixed', width: 1.2 })),
  ...lons.map((lo): El3 => ({ k: 'path3', pts: Array.from({ length: 49 }, (_, i) => ballPt(R, -90 + (i * 180) / 48, lo)), role: 'fixed', width: 1.2 })),
];
P.push(defineProbe<{ u: number; v: number }, Mat>({
  id: 'contact.gauss-frame/ball-frame', concept: 'contact.gauss-frame', pattern: 'place-frame', prompt: 'Turn the frame into the Gauss frame.', difficulty: 3,
  generate: (r) => ({ u: r.pick([0, 30, 45]), v: r.pick([0, 30, 60]) }),
  scene: ({ u, v }) => {
    const R = 1.2, c = ballPt(R, u, -v), up = ballPt(R, u + 20, -v), vv = ballPt(R, u, -v - 22);
    return scene3([
      { k: 'sphere3', c: [0, 0, 0], r: R, role: 'fixed', opacity: 0.25 }, ...sphereLines(R, [0, 30, 60], [0, -30, -60, -90]),
      { k: 'path3', pts: Array.from({ length: 9 }, (_, i) => ballPt(R, u + (i * 20) / 8, -v)), role: 'accent', width: 3 }, { k: 'arrow3', from: ballPt(R, u + 16, -v), to: up, role: 'accent', label: 'u ↑' },
      { k: 'path3', pts: Array.from({ length: 9 }, (_, i) => ballPt(R, u, -v - (i * 22) / 8)), role: 'accent', width: 3 }, { k: 'arrow3', from: ballPt(R, u, -v - 18), to: vv, role: 'accent', label: 'v ↑' },
      { k: 'point3', at: c, role: 'accent', size: 0.05 },
    ], { distance: 4.6, target: [0, -0.3, 0.35], yaw: -0.5, pitch: 0.35 });
  },
  widget: ({ u, v }) => ({ k: 'frame3', start: homog(rotZ(0), ballPt(1.2, u, -v)) }),
  truth: ({ u, v }) => ballFrame(1.2, u, v),
  reveal: ({ u, v }) => [{ k: 'frame3', g: ballFrame(1.2, u, v), len: 0.8, role: 'truth', label: 'Gauss' }],
  hints: ({ u, v }) => {
    const c = ballPt(1.2, u, -v), nn = ballPt(1, u, -v);
    return [
      [ring3(c, 0.18)],
      [nudge3(c, add3(c, mul3(nn, 0.7)), 'z: outward')],
      [nudge3(c, ballPt(1.2, u + 28, -v), 'x: along u')],
      [nudge3(c, ballPt(1.2, u, -v - 30), 'y: along v')],
    ];
  },
  misconceptions: [
    { test: (g, { u, v }) => { const nn = ballPt(1, u, -v); return g[0]![2]! * nn[0] + g[1]![2]! * nn[1] + g[2]![2]! * nn[2] < -0.8; }, hint: ({ u, v }) => [note3(add3(ballPt(1.2, u, -v), [0, 0, 0.6]), 'z points outward')] },
  ],
}));

P.push(defineProbe<{ R: number; u: number; ax: 'x' | 'z' }, number>({
  id: 'contact.gauss-frame/meridian-walk', concept: 'contact.gauss-frame', pattern: 'set-angle', prompt: 'Aim the frame’s axis at the new point.', difficulty: 2,
  generate: (r) => ({ R: r.pick([1.8, 2.2]), u: r.pick([-60, -30, 30, 45, 60, 75]), ax: r.pick(['x', 'z'] as const) }),
  scene: ({ R, u, ax }) => {
    const e: V2 = [R, 0], p: V2 = [R * Math.cos(u * D), R * Math.sin(u * D)];
    return scene2([-6.8, -3.5, 6.8, 3.5], circ([0, 0], R, 'given', true), pt([0, 0], 'given', undefined, 3),
      arr(e, addP(e, [0.9, 0]), 'given', 'z'), arr(e, addP(e, [0, 0.9]), 'given', 'x'), pt(e, 'given', undefined, 5),
      ...curl([0, 0], R + 0.3, u > 0 ? 5 : -5, u > 0 ? u - 5 : u + 5, 'fixed'), pt(p, 'accent', undefined, 7),
      txt([-5, 2.9], 'walk a meridian', 'given', 16), txt([-5, 2.3], 'x: along u (north)', 'given', 14), txt([-5, 1.8], 'z: outward', 'given', 14),
      txt([5, 2.9], `aim ${ax}`, 'accent', 22), txt([5, 2.2], `latitude ${u}°`, 'given', 15));
  },
  widget: ({ R, u }) => ({ k: 'angle', center: clP([R * Math.cos(u * D), R * Math.sin(u * D)]), start: 0.25 * PI + (u > 0 ? PI : 0), radius: 1.1 }),
  truth: ({ u, ax }) => wrap((ax === 'z' ? u : u + 90) * D),
  tolerance: 8 * D,
  reveal: ({ R, u, ax }) => { const p: V2 = [R * Math.cos(u * D), R * Math.sin(u * D)]; return [truthArrow(clP(p), clP(addP(p, mulP(u2(ax === 'z' ? u : u + 90), 1.1))), ax)]; },
  hints: ({ R, u, ax }) => {
    const p: V2 = [R * Math.cos(u * D), R * Math.sin(u * D)];
    return [
      [ring(p, 0.35)],
      [note([5, 1.4], ax === 'z' ? 'away from centre' : 'tangent, northward', 15)],
      [ax === 'z' ? seg([0, 0], addP(p, mulP(u2(u), 1.6)), 'hint', 1.5, true) : seg(addP(p, mulP(u2(u + 90), -1.6)), addP(p, mulP(u2(u + 90), 1.6)), 'hint', 1.5, true)],
      [note([5, 0.8], `tilted ${Math.abs(u)}° from start`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { u, ax }) => angleDiff(p, (ax === 'z' ? u + 180 : u - 90) * D) < 10 * D, hint: () => [note([0, -3.1], 'flip it: outward / north', 15)] },
    { test: (p, { u, ax }) => angleDiff(p, (ax === 'z' ? 0 : 90) * D) < 8 * D && u !== 0, hint: () => [note([0, -3.1], 'the frame tips while walking', 15)] },
  ],
}));

type GZ = 'obj' | 'fing' | 'grasp';
const GZ_NAME: Record<GZ, string> = { obj: 'object’s Gauss z', fing: 'finger’s Gauss z', grasp: 'grasp contact z' };
const gzCard = (dir: number): Scene2 => card([-1.6, -1.4, 1.6, 1.5], rect(-1.4, -1.2, 1.4, -0.2, 'fixed'), circ([0, 0.5], 0.7, 'fixed', true), pt([0, -0.2], 'given', undefined, 4), arr([0, -0.2], addP([0, -0.2], mulP(u2(dir), 0.9)), 'accent', undefined, 3.5));
P.push(defineProbe<{ kind: GZ; dirs: number[] }, number>({
  id: 'contact.gauss-frame/which-z', concept: 'contact.gauss-frame', pattern: 'pick-picture', prompt: 'Which way does this z point?', difficulty: 2,
  generate: (r) => ({ kind: r.pick(['obj', 'fing', 'grasp'] as const), dirs: r.shuffle([90, -90, 0, 180]) }),
  scene: ({ kind }) => scene2([-6.6, -3.0, 6.6, 3.2], rect(-4, -2.6, 4, -0.4, 'given'), txt([0, -1.5], 'object', 'given', 18),
    circ([0, 1.0], 1.4, 'fixed', true), seg([0, 2.4], [0, 3.2], 'fixed', 8), txt([0, 1.2], 'finger', 'given', 16), pt([0, -0.4], 'accent', undefined, 7),
    txt([-4.6, 2.6], GZ_NAME[kind], 'accent', 20), txt([4.6, 2.6], 'z = ?', 'accent', 22)),
  widget: ({ dirs }) => ({ k: 'choice', options: dirs.map(gzCard) }),
  truth: ({ kind, dirs }) => dirs.indexOf(kind === 'obj' ? 90 : -90),
  reveal: ({ kind }) => [truthArrow([0, -0.4], [0, kind === 'obj' ? 1.0 : -1.8], 'z')],
  hints: ({ kind }) => [
    [ring([0, -0.4], 0.45)],
    [note([-4.6, 1.9], kind === 'grasp' ? 'grasp: inward' : kind === 'obj' ? 'Gauss: leaves object' : 'Gauss: leaves finger', 15)],
    [note([4.6, 1.9], 'normal, not tangent', 15)],
    [nudge(kind === 'obj' ? [-2.5, -0.4] : [-2.5, 0.6], kind === 'obj' ? [-2.5, 0.6] : [-2.5, -0.4], kind === 'fing' ? 'leaves finger' : kind === 'obj' ? 'leaves object' : 'into object')],
  ],
  misconceptions: [
    { test: (p, { kind, dirs }) => kind !== 'obj' && dirs[p] === 90, hint: () => [note([0, -2.9], 'whose surface is it?', 15)] },
    { test: (p, { kind, dirs }) => kind === 'obj' && dirs[p] === -90, hint: () => [note([0, -2.9], 'Gauss z leaves its own body', 15)] },
  ],
}));

// ═════════════ 11. curvature form K ═════════════
P.push(defineProbe<{ R: number; dir: 'around' | 'along' }, number>({
  id: 'contact.curvature-form/cylinder-k', concept: 'contact.curvature-form', pattern: 'set-value', prompt: 'Set this entry of the cylinder’s K.', difficulty: 2,
  generate: (r) => ({ R: r.pick([0.5, 1, 2, 4]), dir: r.pick(['around', 'around', 'along'] as const) }),
  scene: ({ R, dir }) => {
    const j = PJ([2.6, -1.8], 1.4), c: V3 = [Math.cos(25 * D), Math.sin(25 * D), 1.2], p = pp(j, c);
    return scene2([-7, -2.8, 7, 3.4], ...cylinder(j, 1, 0, 2.4, 'given'), arr(p, pp(j, add3(c, [0, 0, 0.9])), dir === 'along' ? 'accent' : 'fixed', 'along'),
      arr(p, pp(j, add3(c, [-Math.sin(25 * D) * 0.9, Math.cos(25 * D) * 0.9, 0])), dir === 'around' ? 'accent' : 'fixed', 'around'),
      txt([-4.4, 2.7], `radius ${n(R)}`, 'given', 20), txt([-4.4, 1.6], 'K = diag(K_along, K_around)', 'given', 15), txt([-4.4, 0.6], `K_${dir} = ?`, 'accent', 22));
  },
  widget: () => ({ k: 'value', min: 0, max: 2.2, step: 0.05, start: 1.0, display: 'slider' }),
  truth: ({ R, dir }) => cl(dir === 'along' ? 0 : 1 / R),
  tolerance: 0.03,
  reveal: ({ R, dir }) => [truthText([-4.4, -0.6], `K_${dir} = ${n(dir === 'along' ? 0 : 1 / R)}`, 22)],
  hints: ({ dir }) => [
    [box([-4.4, 0.6], 3.2, 0.7)],
    [note([-4.4, -1.0], 'n tilt per step', 14)],
    [note([-4.4, -1.6], dir === 'along' ? 'along: a straight line' : 'around: a circle', 15)],
    [note([-4.4, -2.2], 'circle: 1 / radius', 15)],
  ],
  misconceptions: [
    { test: (p, { R, dir }) => dir === 'around' && R !== 1 && Math.abs(p - R) < 0.03, hint: () => [note([2, -2.5], 'K is 1/R, not R', 15)] },
    { test: (p, { dir }) => dir === 'along' && p > 0.1, hint: () => [note([2, -2.5], 'n does not tilt along', 15)] },
  ],
}));

P.push(defineProbe<{ radii: number[]; big: boolean }, number>({
  id: 'contact.curvature-form/compare-balls', concept: 'contact.curvature-form', pattern: 'pick-picture', prompt: 'Which ball has this K?', difficulty: 1,
  generate: (r) => ({ radii: r.shuffle([0.5, 1, 2, 4]), big: r() < 0.6 }),
  scene: ({ big }) => scene2([-6, -2.4, 6, 2.6], txt([0, 1.2], big ? 'largest K' : 'smallest K', 'accent', 30), txt([0, -0.2], 'K = I / ρ', 'given', 22), txt([0, -1.3], 'drawn to scale', 'given', 15)),
  widget: ({ radii }) => ({ k: 'choice', options: radii.map((rr) => card([-2.2, -1.6, 2.2, 1.8], circ([0, -1.4 + rr * 0.4], rr * 0.4, 'given', true), seg([-2, -1.4], [2, -1.4], 'fixed', 1.5), txt([0, 1.4], `ρ = ${n(rr)}`, 'given', 16))) }),
  truth: ({ radii, big }) => radii.indexOf(big ? 0.5 : 4),
  reveal: ({ big }) => [truthText([0, -2.0], big ? 'smallest ball: ρ = 0.5' : 'biggest ball: ρ = 4', 18)],
  hints: ({ big }) => [
    [box([0, -0.2], 3.2, 0.7)],
    [note([4.2, -0.2], 'K grows as ρ shrinks', 15)],
    [note([-4.2, -0.2], big ? 'tightest curve' : 'flattest curve', 15)],
    [note([0, 2.2], `1/0.5 = 2, 1/4 = 0.25`, 15)],
  ],
  misconceptions: [
    { test: (p, { radii, big }) => radii[p] === (big ? 4 : 0.5), hint: () => [note([0, -2.0], 'K is 1/ρ: inverse', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; s: number }, number>({
  id: 'contact.curvature-form/normal-tilt', concept: 'contact.curvature-form', pattern: 'set-value', prompt: 'How far does the normal tilt (radians)?', difficulty: 2,
  generate: (r) => { for (;;) { const R = r.pick([1, 2, 4]), s = r.pick([0.5, 1, 2]); if (s / R <= 2 && s / R >= 0.12) return { R, s }; } },
  scene: ({ R, s }) => {
    const k = 2.6 / R, c: V2 = [-1, -2.6 + 0], top: V2 = [c[0], c[1] + R * k], a1 = 90 - (s / R) / D, p1 = addP(c, mulP(u2(a1), R * k));
    return scene2([-7, -3.2, 7, 3.4], arcE(c, R * k, 20, 160, 'given'), pt(c, 'fixed', undefined, 3),
      arcE(c, R * k, a1, 90, 'accent', `s = ${n(s)}`), pt(top, 'given', undefined, 6), arr(top, addP(top, [0, 0.9]), 'given', 'n'),
      pt(p1, 'accent', undefined, 6), txt([-5, 2.8], `ball ρ = ${R}`, 'given', 18), txt([4.6, 2.8], 'K = 1/ρ', 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 2.2, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, s }) => cl(s / R),
  tolerance: 0.03,
  reveal: ({ R, s }) => { const k = 2.6 / R, c: V2 = [-1, -2.6], p1 = addP(c, mulP(u2(90 - (s / R) / D), R * k)); return [truthArrow(p1, addP(p1, mulP(u2(90 - (s / R) / D), 0.9)), 'n'), truthText([4.6, -2.4], `${n(s / R)} rad`, 20)]; },
  hints: ({ R, s }) => {
    const k = 2.6 / R, c: V2 = [-1, -2.6], p1 = addP(c, mulP(u2(90 - (s / R) / D), R * k));
    return [
      [ring(p1, 0.35)],
      [seg(c, p1, 'hint', 1.5, true), seg(c, [c[0], c[1] + R * k], 'hint', 1.5, true)],
      [note([4.6, 2.1], 'tilt = K · distance', 15)],
      [note([4.6, 1.4], `${n(s)} × 1/${R}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { R, s }) => R !== 1 && Math.abs(p - s) < 0.03, hint: () => [note([0, -2.9], 'divide by the radius', 15)] },
    { test: (p, { R, s }) => Math.abs(p - s * R) < 0.03 && R !== 1, hint: () => [note([0, -2.9], 'big balls tilt slowly', 15)] },
  ],
}));

// ═════════════ 12. torsion form T ═════════════
/** Unit north tangent on the ball at (u, v). */
const northAt = (u: number, v: number): V3 => [-Math.sin(u * D) * Math.cos(v * D), -Math.sin(u * D) * Math.sin(v * D), Math.cos(u * D)];
P.push(defineProbe<{ R: number; u: number }, number>({
  id: 'contact.torsion-form/latitude-swing', concept: 'contact.torsion-form', pattern: 'set-value', prompt: 'How fast does the frame swing per distance?', difficulty: 3,
  generate: (r) => ({ R: r.pick([1, 2]), u: r.pick([0, 30, 45, 45, 60]) }),
  scene: ({ R, u }) => {
    const vs = [-10, 20, 50];
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 40),
      ...curve3(GJ, (t) => ballPt(1, u, t), 0, 360, 48, 'accent', ballFront(GJ), 2.5),
      ...vs.flatMap((v) => { const c = ballPt(1, u, v), p = pp(GJ, c); return [pt(p, 'given', undefined, 4), arr(p, pp(GJ, add3(c, mul3(northAt(u, v), 0.35))), 'given')]; }),
      ...arc3(GJ, [0, 0, Math.sin(u * D)], Math.cos(u * D) * 1.12, 55, 85, 'accent', 'east'),
      txt([-5, 2.6], `ρ = ${R}`, 'given', 20), txt([-5, 1.9], `latitude ${u}°`, 'accent', 17), txt([-5, 1.2], 'arrows: frame x', 'given', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 2, step: 0.05, start: 1, display: 'slider' }),
  truth: ({ R, u }) => cl(Math.tan(u * D) / R),
  tolerance: 0.04,
  reveal: ({ R, u }) => [truthText([-5, -2.4], `|T| = ${n(Math.tan(u * D) / R)}`, 20)],
  hints: ({ u }) => [
    [box([-5, 1.9], 2.8, 0.6)],
    [note([-5, 0.4], u === 0 ? 'equator: a great circle' : 'north arrows swing', 15)],
    [note([-5, -0.3], 'rate = tan u / ρ', 16)],
    [note([-5, -1.0], `tan ${u}° = ${n(Math.tan(u * D))}`, 16)],
  ],
  misconceptions: [
    { test: (p, { u }) => u > 0 && p < 0.03, hint: () => [note([2, -2.9], 'off the equator it swings', 15)] },
    { test: (p, { R, u }) => u === 0 && Math.abs(p - 1 / R) < 0.04, hint: () => [note([2, -2.9], 'equator: no swing', 15)] },
  ],
}));

type Walk = 'eq' | 'mer' | 'l45' | 'l60' | 'lm30';
const WALK_NAME: Record<Walk, string> = { eq: 'equator', mer: 'meridian', l45: 'latitude 45°', l60: 'latitude 60°', lm30: 'latitude −30°' };
const WALK_OK: Walk[] = ['eq', 'mer'], WALK_BAD: Walk[] = ['l45', 'l60', 'lm30'];
const walkEls = (j: Pj, w: Walk, role: Role): El2[] => {
  const fr = ballFront(j);
  if (w === 'mer') return [...curve3(j, (t) => ballPt(1, t, 20), -50, 50, 16, role, fr, 3.5), arr(pp(j, ballPt(1, 45, 20)), pp(j, ballPt(1, 55, 20)), role)];
  const la = w === 'eq' ? 0 : w === 'l45' ? 45 : w === 'l60' ? 60 : -30;
  return [...curve3(j, (t) => ballPt(1, la, t), -40, 70, 18, role, fr, 3.5), arr(pp(j, ballPt(1, la, 62)), pp(j, ballPt(1, la, 72)), role)];
};
P.push(defineProbe<{ walks: Walk[] }, number[]>({
  id: 'contact.torsion-form/where-zero', concept: 'contact.torsion-form', pattern: 'pick-picture', prompt: 'Pick every walk where the frame never swings.', difficulty: 3,
  generate: (r) => { const a = r.int(1, 2); return { walks: r.shuffle([...r.shuffle([...WALK_OK]).slice(0, a), ...r.shuffle([...WALK_BAD]).slice(0, 4 - a)]) }; },
  scene: () => scene2([-7, -3.0, 7, 3.2], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 40),
    ...[0, 45].flatMap((la) => [10, 40].flatMap((v) => { const c = ballPt(1, la, v), p = pp(GJ, c); return [pt(p, 'given', undefined, 4), arr(p, pp(GJ, add3(c, mul3(northAt(la, v), 0.35))), 'given')]; })),
    txt([-5, 2.6], 'frame x: north', 'given', 16), txt([-5, 1.9], 'swing about n?', 'accent', 18)),
  widget: ({ walks }) => ({ k: 'pick', options: walks.map((w) => { const j = PJ([0, 0.1], 1.2); return card([-1.8, -1.75, 1.8, 1.6], ...globe(j, 1, [0], [20, 110], 'fixed', 24), ...walkEls(j, w, 'accent'), txt([0, -1.5], WALK_NAME[w], 'given', 14)); }) }),
  truth: ({ walks }) => walks.map((w, i) => (WALK_OK.includes(w) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ walks }) => walks.map((w, i): El2 => txt([-4.8 + i * 3.2, -2.6], `${i + 1}: ${WALK_OK.includes(w) ? 'no swing' : 'swings'}`, WALK_OK.includes(w) ? 'truth' : 'fixed', 15)),
  hints: () => [
    [ring(pp(GJ, ballPt(1, 45, 10)), 0.35), ring(pp(GJ, ballPt(1, 45, 40)), 0.35)],
    [note([5, 2.6], 'T = (0, −tan u / ρ)', 15)],
    [note([5, 1.9], 'east steps swing', 15)],
    [note([5, 1.2], 'tan 0 = 0', 16)],
  ],
  misconceptions: [
    { test: (p, { walks }) => walks.some((w, i) => w === 'mer' && !p.includes(i)), hint: () => [note([0, -2.6], 'north steps never swing', 15)] },
    { test: (p, { walks }) => p.some((i) => WALK_BAD.includes(walks[i]!)), hint: () => [note([0, -2.6], 'small circles do swing', 15)] },
  ],
}));

type HeadCase = 'cart' | 'radial' | 'circle';
P.push(defineProbe<{ kind: HeadCase; r0: number; h0: number }, number[]>({
  id: 'contact.torsion-form/plane-heading', concept: 'contact.torsion-form', pattern: 'sketch-curve', prompt: 'Sketch the frame’s heading as you walk.', difficulty: 3,
  generate: (r) => ({ kind: r.pick(['cart', 'cart', 'radial', 'circle', 'circle'] as const), r0: r.pick([1.5, 2, 3]), h0: r.pick([0.5, 1]) }),
  scene: ({ kind, r0, h0 }) => {
    const o: V2 = [-4.2, 0.4], k = 0.55;
    const gridEl: El2[] = kind === 'cart'
      ? [...[-2, -1, 0, 1, 2].map((x) => seg([o[0] + x * k * 1.2, o[1] - 2.2], [o[0] + x * k * 1.2, o[1] + 2.2], 'fixed', 1)), ...[-2, -1, 0, 1, 2].map((y) => seg([o[0] - 2.2, o[1] + y * k * 1.2], [o[0] + 2.2, o[1] + y * k * 1.2], 'fixed', 1))]
      : [...[1, 2, 3].map((rr) => circ(o, rr * k * 1.2, 'fixed')), ...[0, 45, 90, 135].map((a) => seg(addP(o, mulP(u2(a), -2.2)), addP(o, mulP(u2(a), 2.2)), 'fixed', 1))];
    const start: V2 = kind === 'circle' ? addP(o, [r0 * k, 0]) : kind === 'radial' ? addP(o, mulP(u2(h0 / D), 0.4)) : addP(o, [-1.2, -1.0]);
    const path: El2 = kind === 'circle' ? arcE(o, r0 * k, 0, 120, 'accent') : kind === 'radial' ? arr(start, addP(o, mulP(u2(h0 / D), 2.1)), 'accent') : arr(start, addP(start, mulP(u2(30), 2.4)), 'accent');
    const head = kind === 'circle' ? 0 : kind === 'radial' ? h0 / D : h0 / D;
    return scene2([-7, -2.4, 6.6, 3.4], ...gridEl, path, arr(start, addP(start, mulP(u2(head), 0.8)), 'given', 'x'),
      txt([-4.2, 3.0], kind === 'cart' ? 'square chart' : kind === 'radial' ? 'polar chart, outward' : `polar chart, r = ${n(r0)}`, 'given', 15),
      ...plotAxes(0.5, 5.5, 0, 2.6, 's', 'heading', [[0.5, '0'], [2.17, '1'], [3.83, '2'], [5.5, '3']], [[1, '1'], [2, '2']]));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 25, yMin: 0, yMax: 2.6 }),
  truth: ({ kind, r0, h0 }) => samples((x) => (kind === 'circle' ? Math.min(2.6, ((x - 0.5) / 5) * 3 / r0) : h0), 0.5, 5.5, 25),
  reveal: ({ kind, r0, h0 }) => [graph((x) => (kind === 'circle' ? ((x - 0.5) / 5) * 3 / r0 : h0), 0.5, 5.5, 'truth', 30, false, 3), truthText([3.2, 3.0], kind === 'circle' ? `slope 1/${n(r0)}` : 'constant', 16)],
  hints: ({ kind, r0, h0 }) => [
    [ring([0.5, kind === 'circle' ? 0 : h0], 0.3)],
    [note([3.2, 3.0], kind === 'circle' ? 'x follows the radius' : 'grid lines straight', 14)],
    [note([3.2, 2.4], kind === 'circle' ? 'turns going round' : 'x never turns', 14)],
    [kind === 'circle' ? mark([0.5 + (5 / 3) * r0 * 0.5, 0.5], `s = ${n(r0 * 0.5)}: 0.5`) : mark([3, h0], `start ${n(h0)}`)],
  ],
  misconceptions: [
    { test: (p, { kind }) => kind !== 'circle' && p[24]! - p[0]! > 0.4, hint: () => [note([3.2, 1.6], 'straight grid: no turning', 15)] },
    { test: (p, { kind }) => kind === 'circle' && Math.abs(p[24]! - p[0]!) < 0.3, hint: () => [note([3.2, 1.6], 'polar x follows radius', 15)] },
  ],
}));

// ═════════════ 13. the ball's parameters ═════════════
P.push(defineProbe<{ R: number; u: number; which: 1 | 2 }, number>({
  id: 'contact.sphere-parameters/metric-entries', concept: 'contact.sphere-parameters', pattern: 'set-value', prompt: 'Set this entry of the ball’s M.', difficulty: 2,
  generate: (r) => ({ R: r.pick([1, 2, 3]), u: r.pick([0, 60, 60]), which: r.pick([1, 2, 2] as const) }),
  scene: ({ R, u, which }) => {
    const c = ballPt(1, u, 20), p = pp(GJ, c);
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 40), pt(p, 'accent', undefined, 7),
      arr(p, pp(GJ, add3(c, mul3(northAt(u, 20), 0.45))), which === 1 ? 'accent' : 'given', 'u'), arr(p, pp(GJ, add3(c, mul3([-Math.sin(20 * D), Math.cos(20 * D), 0], 0.45))), which === 2 ? 'accent' : 'given', 'v'),
      txt([-5, 2.6], `ρ = ${R}`, 'given', 20), txt([-5, 1.9], `latitude ${u}°`, 'given', 17),
      mat([-6.2, 1.1], [['M₁₁', '0'], ['0', 'M₂₂']], 'given', 30), txt([-5, -0.6], `M${which === 1 ? '₁₁' : '₂₂'} = ?`, 'accent', 22));
  },
  widget: () => ({ k: 'value', min: 0, max: 3.5, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, u, which }) => cl(which === 1 ? R : R * Math.cos(u * D)),
  tolerance: 0.03,
  reveal: ({ R, u }) => [mat([-6.2, -1.3], [[R, 0], [0, cl(R * Math.cos(u * D))]], 'truth', 30)],
  hints: ({ which }) => [
    [box([-5, -0.6], 2.6, 0.7)],
    [note([4.8, 2.6], which === 1 ? 'north step stretch' : 'east step stretch', 15)],
    [note([4.8, 1.9], 'M = diag(ρ, ρ cos u)', 15)],
    [note([4.8, 1.2], which === 1 ? 'meridians: full radius' : 'latitude circle radius', 14)],
  ],
  misconceptions: [
    { test: (p, { R, u, which }) => which === 2 && u > 0 && Math.abs(p - R) < 0.03, hint: () => [note([2, -2.9], 'east steps shrink: cos u', 15)] },
    { test: (p, { R, which }) => which === 1 && R !== 1 && Math.abs(p - 1 / R) < 0.03, hint: () => [note([2, -2.9], 'M stretches: ρ, not 1/ρ', 15)] },
  ],
}));

P.push(defineProbe<{ R: number }, number[]>({
  id: 'contact.sphere-parameters/torsion-sketch', concept: 'contact.sphere-parameters', pattern: 'sketch-curve', prompt: 'Sketch the torsion entry against latitude.', difficulty: 3,
  generate: (r) => ({ R: r.pick([1, 2]) }),
  scene: ({ R }) => scene2([-6.4, -4.4, 6.4, 1.6],
    circ([-3.6, -1.4], 1.7, 'given', true), ...[0, 30, 60].map((a) => seg([-3.6 - 1.7 * Math.cos(a * D), -1.4 + 1.7 * Math.sin(a * D)], [-3.6 + 1.7 * Math.cos(a * D), -1.4 + 1.7 * Math.sin(a * D)], 'fixed', 1.5)),
    txt([-3.6, 0.9], `ball ρ = ${R}`, 'given', 17), txt([-3.6, -3.7], 'T = (0, T₂)', 'accent', 17),
    ...plotAxes(0.5, 5.5, -4.0, 0.6, 'u', 'T₂', [[0.5, '0°'], [2.5, '30°'], [3.83, '50°'], [5.5, '75°']], [[-1, '−1'], [-2, '−2'], [-3, '−3'], [-4, '−4']])),
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 25, yMin: -4.0, yMax: 0.6 }),
  truth: ({ R }) => samples((x) => -Math.tan(((x - 0.5) / 5) * 75 * D) / R, 0.5, 5.5, 25),
  reveal: ({ R }) => [graph((x) => -Math.tan(((x - 0.5) / 5) * 75 * D) / R, 0.5, 5.5, 'truth', 40, false, 3), truthText([3.4, 1.2], '−tan u / ρ', 18)],
  hints: ({ R }) => [
    [ring([0.5, 0], 0.3)],
    [note([3.4, 1.2], 'negative, growing', 15)],
    [mark([2.5, -Math.tan(30 * D) / R], `${n(-Math.tan(30 * D) / R)}`), mark([5.5, -Math.tan(75 * D) / R], `${n(-Math.tan(75 * D) / R)}`)],
    [mark([3.83, -Math.tan(50 * D) / R], 'tan 50° ≈ 1.19')],
  ],
  misconceptions: [
    { test: (p) => p[24]! > -0.5, hint: () => [note([3, -3.4], 'it blows up poleward', 15)] },
  ],
}));

const ballK = (R: number, k: number): number[][] => {
  const a = cl(1 / R);
  switch (k) { case 0: return [[a, 0], [0, a]]; case 1: return [[R, 0], [0, R]]; case 2: return [[a, 0], [0, 0]]; default: return [[cl(1 / (R * R)), 0], [0, cl(1 / (R * R))]]; }
};
P.push(defineProbe<{ R: number; order: number[] }, number>({
  id: 'contact.sphere-parameters/ball-k', concept: 'contact.sphere-parameters', pattern: 'pick-picture', prompt: 'Which matrix is K for this ball?', difficulty: 2,
  generate: (r) => ({ R: r.pick([0.5, 2, 4]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ R }) => scene2([-6.4, -2.6, 6.4, 3.0], ...globe(PJ([2.4, 0.1], 2.0), 1, [-30, 0, 30, 60], [0, 45, 90, 135], 'fixed', 36),
    seg([2.4, 0.1], [4.4, 0.1], 'accent', 3), txt([3.4, 0.45], `ρ = ${n(R)}`, 'accent', 18), txt([-3.6, 1.6], 'bends equally', 'given', 18), txt([-3.6, 0.9], 'every way', 'given', 18), txt([-3.6, -0.6], 'K = ?', 'accent', 26)),
  widget: ({ R, order }) => ({ k: 'choice', options: order.map((k) => card([-1.6, -1.1, 1.6, 1.1], mat([-0.95, 0.65], ballK(R, k), 'given', 34))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ R }) => [mat([-5, -1.2], ballK(R, 0), 'truth', 34)],
  hints: ({ R }) => [
    [box([-3.6, 1.25], 3.4, 1.4)],
    [note([-3.6, -1.6], 'both entries equal', 15)],
    [note([-3.6, -2.2], 'K = 1 / radius', 15)],
    [note([2.4, -2.3], `1 / ${n(R)} = ${n(1 / R)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([0, 2.6], 'small balls bend more', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, 2.6], 'a ball bends both ways', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, 2.6], '1/ρ, not squared', 15)] },
  ],
}));

// ═════════════ 14. curvature of other shapes ═════════════
P.push(defineProbe<{ a: number; b: number; vert: boolean }, V2>({
  id: 'contact.other-shape-parameters/ellipse-bend', concept: 'contact.other-shape-parameters', pattern: 'place-point', prompt: 'Mark where the ellipse bends most.', difficulty: 2,
  generate: (r) => ({ a: r.pick([2.5, 3]), b: r.pick([1, 1.3]), vert: r() < 0.35 }),
  scene: ({ a, b, vert }) => scene2([-7, -3.6, 7, 3.6], vert ? eggEl(b, a) : eggEl(a, b), pt([0, 0], 'given', undefined, 3),
    vert ? seg([0, -a], [0, a], 'fixed', 1, true) : seg([-a, 0], [a, 0], 'fixed', 1, true), txt([-5.4, 3.0], `axes ${n(a)} and ${n(b)}`, 'given', 16)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  truth: ({ a, vert }) => (vert ? [0, a] : [a, 0]),
  judge: (q, { a, vert }) => { const e = Math.min(dst(q, vert ? [0, a] : [a, 0]), dst(q, vert ? [0, -a] : [-a, 0])); return { ok: e <= 0.35, err: e }; },
  reveal: ({ a, vert }) => [truthPoint(vert ? [0, a] : [a, 0], 'tightest'), truthPoint(vert ? [0, -a] : [-a, 0])],
  hints: ({ a, b, vert }) => [
    [ring([0, 0], 0.5)],
    [note([5, 2.9], 'tightest turn', 16)],
    [note([5, 2.3], 'axis ends', 15)],
    [circ(vert ? [0, a - (b * b) / a] : [a - (b * b) / a, 0], (b * b) / a, 'hint'), circ(vert ? [(a * a) / b - b, 0] : [0, b - (a * a) / b], (a * a) / b, 'hint', false, true)],
  ],
  misconceptions: [
    { test: (q, { b, vert }) => dst(q, vert ? [b, 0] : [0, b]) < 0.4 || dst(q, vert ? [-b, 0] : [0, -b]) < 0.4, hint: () => [note([0, -3.2], 'the flat sides bend least', 15)] },
  ],
}));

const torusPt = (Rm: number, r: number, th: number, ph: number): V3 => [(Rm + r * Math.cos(th * D)) * Math.cos(ph * D), (Rm + r * Math.cos(th * D)) * Math.sin(ph * D), r * Math.sin(th * D)];
function torusEls(j: Pj, role: Role = 'given', k = 36): El2[] {
  const Rm = 1.2, r = 0.5;
  const d = camB(j.cam).d;
  const fr = (p: V3) => { const ph = Math.atan2(p[1], p[0]), c: V3 = [Rm * Math.cos(ph), Rm * Math.sin(ph), 0]; return dot3(sub3(p, c), d) >= 0; };
  return [...[0, 60, 120, 180, 240, 300].flatMap((ph) => curve3(j, (t) => torusPt(Rm, r, t, ph), 0, 360, 24, 'fixed', fr, 1.2)),
    ...[0, 90, 180, 270].flatMap((th) => curve3(j, (t) => torusPt(Rm, r, th, t), 0, 360, k, th === 0 || th === 90 ? role : 'fixed', fr, th === 0 ? 2 : 1.3))];
}
P.push(defineProbe<{ ths: number[]; dome: boolean }, number[]>({
  id: 'contact.other-shape-parameters/torus-points', concept: 'contact.other-shape-parameters', pattern: 'pick-picture', prompt: 'Pick every torus point of this kind.', difficulty: 3,
  generate: (r) => {
    const out = [0, 30, -30, 45], inn = [180, 150, 210, 135], a = r.int(1, 3);
    return { ths: r.shuffle([...r.shuffle(out).slice(0, a), ...r.shuffle(inn).slice(0, 4 - a)]), dome: r() < 0.5 };
  },
  scene: ({ dome }) => {
    const j = PJ([2.6, 0.2], 1.7, { az: 25, el: 35 });
    return scene2([-7, -2.8, 7, 3.2], ...torusEls(j), txt([-4.6, 2.6], dome ? 'dome-like' : 'saddle-like', 'accent', 24),
      circ([-4.6, 0.2], 0.9, 'given'), circ([-2.2, 0.2], 0.9, 'given'), seg([-3.4, -1.0], [-3.4, 1.4], 'fixed', 1, true), txt([-3.4, -1.6], 'cut through axis', 'given', 14),
      txt([-5.9, 0.2], 'outer', 'given', 13), txt([-3.0, 0.2], 'inner', 'given', 13));
  },
  widget: ({ ths }) => ({ k: 'pick', options: ths.map((th) => card([-1.9, -1.3, 1.9, 1.3], circ([-1, 0], 0.7, 'given'), circ([1, 0], 0.7, 'given'), seg([0, -1.2], [0, 1.2], 'fixed', 1, true), pt(addP([1, 0], mulP(u2(th), 0.7)), 'accent', undefined, 8))) }),
  truth: ({ ths, dome }) => ths.map((th, i) => ((Math.cos(th * D) > 0) === dome ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ths, dome }) => ths.map((th, i): El2 => txt([-5.4 + i * 1.8, -2.4], `${i + 1}: ${(Math.cos(th * D) > 0) === dome ? 'yes' : 'no'}`, (Math.cos(th * D) > 0) === dome ? 'truth' : 'fixed', 15)),
  hints: ({ dome }) => [
    [ring([-1.5, 0.2], 0.4), ring([-5.5, 0.2], 0.4)],
    [note([-3.4, 1.9], 'compare both bends', 15)],
    [note([2.6, -2.4], 'outer: both away', 14)],
    [note([2.6, -1.8], dome ? 'inner: they disagree' : 'inner: they disagree', 14)],
  ],
  misconceptions: [
    { test: (p, { ths, dome }) => p.some((i) => (Math.cos(ths[i]! * D) > 0) !== dome), hint: () => [note([0, 2.9], 'inner rim: saddle', 15)] },
  ],
}));

P.push(defineProbe<{ k: number }, number[]>({
  id: 'contact.other-shape-parameters/paraboloid-sketch', concept: 'contact.other-shape-parameters', pattern: 'sketch-curve', prompt: 'Sketch the curvature walking out from the tip.', difficulty: 3,
  generate: (r) => ({ k: r.pick([0.5, 1]) }),
  scene: ({ k }) => scene2([-6.4, -0.9, 6.4, 3.6],
    poly(Array.from({ length: 31 }, (_, i) => { const x = -1.6 + (i * 3.2) / 30; return [-3.4 + x, -0.3 + Math.min(3.2, k * x * x * (k === 1 ? 1 : 1.4))] as V2; }), 'given', false, 3),
    pt([-3.4, -0.3], 'accent', 'tip', 7), arr([-3.3, -0.55], [-2.0, -0.55], 'accent', 'r'), txt([-3.4, 3.2], `z = ${k === 1 ? '' : n(k)}r²`, 'given', 18),
    ...plotAxes(0.5, 5.5, 0, 2.4, 'r', 'κ', [[0.5, '0'], [1.75, '0.5'], [3, '1'], [4.25, '1.5'], [5.5, '2']], [[1, '1'], [2, '2']])),
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 25, yMin: 0, yMax: 2.4 }),
  truth: ({ k }) => samples((x) => { const r = ((x - 0.5) / 5) * 2; return (2 * k) / (1 + 4 * k * k * r * r) ** 1.5; }, 0.5, 5.5, 25),
  reveal: ({ k }) => [graph((x) => { const r = ((x - 0.5) / 5) * 2; return (2 * k) / (1 + 4 * k * k * r * r) ** 1.5; }, 0.5, 5.5, 'truth', 40, false, 3)],
  hints: ({ k }) => [
    [ring([0.5, 2 * k], 0.3)],
    [note([3, 3.0], 'tip is sharpest', 15)],
    [mark([0.5, 2 * k], `κ(0) = ${2 * k}`), mark([5.5, (2 * k) / (1 + 16 * k * k) ** 1.5], 'flattens')],
    [mark([0.5 + 1.25 / k, (2 * k) / 2 ** 1.5], `${n(1 / Math.SQRT2 ** 3 * 2 * k)} at r = ${n(0.5 / k)}`)],
  ],
  misconceptions: [
    { test: (p) => p[24]! > p[0]!, hint: () => [note([3, 1.8], 'it gets flatter outward', 15)] },
  ],
}));

// ═════════════ 15. Gauss frame moving on a surface ═════════════
P.push(defineProbe<{ R: number; s: number }, number>({
  id: 'contact.frame-velocity-on-surface/tip-rate', concept: 'contact.frame-velocity-on-surface', pattern: 'set-value', prompt: 'How fast does the frame tip over?', difficulty: 2,
  generate: (r) => { for (;;) { const R = r.pick([0.5, 1, 2, 4]), s = r.pick([1, 2]); if (s / R <= 4) return { R, s }; } },
  scene: ({ R, s }) => {
    const c: V2 = [0, -2.4], rr = 2.6, a0 = 110, a1 = 75;
    const fr = (a: number): El2[] => { const p = addP(c, mulP(u2(a), rr)); return [arr(p, addP(p, mulP(u2(a), 0.8)), 'given', 'z'), arr(p, addP(p, mulP(u2(a - 90), 0.8)), 'given', 'x')]; };
    return scene2([-7, -3.0, 7, 3.4], arcE(c, rr, 30, 150, 'given'), pt(c, 'fixed', undefined, 3), ...fr(a0), ...fr(a1), arcE(c, rr + 0.25, a1 + 5, a0 - 5, 'accent', `speed ${s}`),
      txt([-5, 2.8], `ball ρ = ${n(R)}`, 'given', 18), txt([5, 2.8], 'tip rate = ?', 'accent', 18), txt([5, 2.1], 'rad per second', 'given', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 4.2, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, s }) => cl(s / R),
  tolerance: 0.03,
  reveal: ({ R, s }) => [truthText([5, -2.4], `${n(s / R)} rad/s`, 20)],
  hints: ({ R, s }) => [
    [box([5, 2.8], 3.0, 0.6)],
    [note([5, 1.4], 'K M α̇ = K·speed', 15)],
    [note([5, 0.8], `K = 1/${n(R)}`, 16)],
    [note([5, 0.2], `${s} × ${n(1 / R)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { R, s }) => R !== 1 && Math.abs(p - s * R) < 0.03, hint: () => [note([0, -2.7], 'tight balls tip fast', 15)] },
    { test: (p, { s, R }) => R !== 1 && Math.abs(p - s) < 0.03, hint: () => [note([0, -2.7], 'scale the speed by K', 15)] },
  ],
}));

type MoveCase = 'plane' | 'cylAlong' | 'eq' | 'cylAround' | 'lat45';
const MOVE_ANS: Record<MoveCase, number> = { plane: 0, cylAlong: 0, eq: 1, cylAround: 1, lat45: 3 };
const TURN_TXT = ['no turning', 'tips only', 'spins only', 'tips and spins'];
P.push(defineProbe<{ kind: MoveCase; order: number[] }, number>({
  id: 'contact.frame-velocity-on-surface/how-it-turns', concept: 'contact.frame-velocity-on-surface', pattern: 'pick-picture', prompt: 'How does the frame turn on this walk?', difficulty: 3,
  generate: (r) => ({ kind: r.pick(['plane', 'cylAlong', 'eq', 'cylAround', 'lat45'] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ kind }) => {
    let els: El2[] = [];
    if (kind === 'plane') { const j = PJ([0, -0.2], 1.6); els = [poly([pp(j, [-1.6, -1.6, 0]), pp(j, [1.6, -1.6, 0]), pp(j, [1.6, 1.6, 0]), pp(j, [-1.6, 1.6, 0])], 'given', true, 2, true), arr(pp(j, [-1, -0.5, 0]), pp(j, [1, 0.8, 0]), 'accent', 'walk')]; }
    else if (kind === 'cylAlong' || kind === 'cylAround') { const j = PJ([0, -2.0], 1.3); els = [...cylinder(j, 1, 0, 3, 'given'), ...(kind === 'cylAlong' ? [arr(pp(j, [Math.cos(25 * D), Math.sin(25 * D), 0.5]), pp(j, [Math.cos(25 * D), Math.sin(25 * D), 2.5]), 'accent', 'walk')] : arc3(j, [0, 0, 1.5], 1, -20, 80, 'accent', 'walk'))]; }
    else { const j = PJ([0, 0], 2.0), la = kind === 'eq' ? 0 : 45; els = [...globe(j, 1, [-45, 0, 45], [0, 45, 90, 135], 'fixed', 36), ...curve3(j, (t) => ballPt(1, la, t), -30, 70, 16, 'accent', undefined, 3.5), arr(pp(j, ballPt(1, la, 62)), pp(j, ballPt(1, la, 72)), 'accent', 'walk')]; }
    const name: Record<MoveCase, string> = { plane: 'plane, straight', cylAlong: 'along a cylinder', eq: 'ball equator', cylAround: 'around a cylinder', lat45: 'ball, latitude 45°' };
    return scene2([-7, -2.8, 7, 3.2], ...els, txt([-4.8, 2.6], name[kind], 'given', 17));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(TURN_TXT[k]!, 20)) }),
  truth: ({ kind, order }) => order.indexOf(MOVE_ANS[kind]),
  reveal: ({ kind }) => [truthText([4.6, -2.3], TURN_TXT[MOVE_ANS[kind]]!, 20)],
  hints: ({ kind }) => [
    [box([-4.8, 2.6], 4.4, 0.6)],
    [note([4.6, 2.6], 'tip: K ≠ 0 that way', 15)],
    [note([4.6, 2.0], 'spin: T ≠ 0', 15)],
    [note([4.6, 1.4], kind === 'plane' || kind === 'cylAlong' ? 'path stays straight' : kind === 'lat45' ? 'small circle' : 'great circle', 15)],
  ],
  misconceptions: [
    { test: (p, { kind, order }) => kind === 'lat45' && order[p] === 1, hint: () => [note([0, -2.5], 'off the equator: spins', 15)] },
    { test: (p, { kind, order }) => (kind === 'eq' || kind === 'cylAround') && order[p] === 3, hint: () => [note([0, -2.5], 'great circles: no spin', 15)] },
  ],
}));

P.push(defineProbe<{ R: number }, number[]>({
  id: 'contact.frame-velocity-on-surface/cylinder-phases', concept: 'contact.frame-velocity-on-surface', pattern: 'sketch-curve', prompt: 'Sketch the tipping rate in both phases.', difficulty: 3,
  generate: (r) => ({ R: r.pick([0.5, 1, 2]) }),
  scene: ({ R }) => {
    const j = PJ([-3.6, -0.6], 1.0), c0: V3 = [Math.cos(25 * D), Math.sin(25 * D), 0.2], c1: V3 = [Math.cos(25 * D), Math.sin(25 * D), 2.0];
    return scene2([-6.6, -1.0, 6.6, 3.6], ...cylinder(j, 1, 0, 2.6, 'given'), arr(pp(j, c0), pp(j, c1), 'accent', '1'), ...arc3(j, [0, 0, 2.0], 1, 25, 110, 'accent', '2'),
      txt([-3.6, -0.8], `radius ${n(R)}, speed 1`, 'given', 14),
      ...plotAxes(0.5, 5.5, 0, 2.4, 't', 'tip rate', [[0.5, '0'], [3, '1'], [5.5, '2']], [[0.5, '0.5'], [1, '1'], [2, '2']]),
      seg([3, 0], [3, 2.4], 'fixed', 1, true), txt([1.75, 2.6], 'along', 'given', 13), txt([4.25, 2.6], 'around', 'given', 13));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 21, yMin: 0, yMax: 2.4 }),
  truth: ({ R }) => samples((x) => (x < 3 - 1e-9 ? 0 : 1 / R), 0.5, 5.5, 21),
  reveal: ({ R }) => [poly([[0.5, 0], [3, 0], [3, 1 / R], [5.5, 1 / R]], 'truth', false, 3)],
  hints: ({ R }) => [
    [ring([1.75, 0], 0.4)],
    [note([1.75, 1.6], 'along: straight line', 14)],
    [note([4.25, 1.6], 'around: a circle', 14)],
    [mark([4.25, 1 / R], `1/${n(R)}`)],
  ],
  misconceptions: [
    { test: (p) => p[2]! > 0.3, hint: () => [note([3, 3.1], 'straight lines: no tip', 15)] },
  ],
}));
