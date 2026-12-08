// Chapter 5, part 2: contacts that roll and slide. Surface charts c(u, v), regularity, tangent
// planes, orthogonal charts, the first fundamental form and metric M, the Gauss map and frame,
// curvature K and torsion T, the ball's parameters, contact coordinates η, relative curvature,
// rolling / sliding / spinning parts, the contact (Montana) equations, rolling on planes and in
// the plane, steering the contact, level-set surfaces and rolling grasps.
// Pictures: 3D shapes are drawn as 2D projections (z up) so the learner can drag on them;
// hidden parts are dashed. Given rates / forces are violet (accent).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, n, DEG, PI,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef,
} from '../kit.ts';
import { homog, mul, rotY, rotZ, angleDiff, wrap, cross, planarFK, twoLinkIK, type Mat } from '@crucible/math';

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

// The same roll seen on the disk: rolling right turns it clockwise by φ, so the rim point that
// touches next is the one φ ahead of the old touch point (counter-clockwise from the bottom).
const RIM_C: V2 = [-2.4, 0.2], RIM_R = 1.6;
P.push(defineProbe<{ R: number; phi: number }, number>({
  id: 'contact.moving-contacts/rim-point', concept: 'contact.moving-contacts', pattern: 'set-angle', prompt: 'Aim at the rim point that touches then.', difficulty: 2,
  generate: (r) => ({ R: r.pick([0.5, 1, 2]), phi: r.pick([0.5, 1, 2, 2.5, 3]) }),
  scene: ({ R, phi }) => {
    const y0 = RIM_C[1] - RIM_R;
    return scene2([-6.6, -2.6, 6.6, 3.6],
      rect(-6.2, y0 - 0.9, 6.2, y0, 'fixed'), circ(RIM_C, RIM_R, 'given', true), pt(RIM_C, 'given', undefined, 3),
      seg(RIM_C, [RIM_C[0], y0], 'fixed', 1.2, true), pt([RIM_C[0], y0], 'accent', undefined, 7), txt([RIM_C[0] - 1.2, y0 + 0.3], 'touch now', 'accent', 14),
      ...curl(RIM_C, RIM_R + 0.35, 150, 40, 'accent'), arr([RIM_C[0] + RIM_R + 0.5, RIM_C[1]], [RIM_C[0] + RIM_R + 1.6, RIM_C[1]], 'accent', 'rolls right'),
      txt([3.4, 3.0], `rolls φ = ${n(phi)} rad`, 'accent', 18), txt([3.4, 2.3], `R = ${n(R)}`, 'given', 16), txt([3.4, 1.7], 'no slipping', 'given', 15));
  },
  widget: () => ({ k: 'angle', center: RIM_C, start: PI, radius: RIM_R }),
  truth: ({ phi }) => wrap(-PI / 2 + phi),
  tolerance: 8 * D,
  reveal: ({ R, phi }) => {
    const y0 = RIM_C[1] - RIM_R, tip = addP(RIM_C, mulP(u2(-90 + phi / D), RIM_R));
    return [{ k: 'arc', c: RIM_C, r: RIM_R, a0: -PI / 2, a1: -PI / 2 + phi, role: 'truth', width: 4 }, seg(RIM_C, tip, 'truth', 2), truthPoint(clP(tip), `arc ${n(R * phi)}`),
      { k: 'interval', a: RIM_C[0], b: RIM_C[0] + RIM_R * phi, y: y0 - 0.45, role: 'truth' }, truthText([RIM_C[0] + (RIM_R * phi) / 2, y0 - 0.75 - 0.3], `block ${n(R * phi)}`, 15)];
  },
  hints: ({ phi }) => [
    [ring([RIM_C[0], RIM_C[1] - RIM_R], 0.35)],
    [...curl(RIM_C, RIM_R * 0.55, 140, 40, 'hint'), note([RIM_C[0], RIM_C[1] + 0.35], 'turns clockwise', 14)],
    [note([3.4, 0.4], 'ahead, not behind', 15), arcE(RIM_C, RIM_R + 0.15, -90, 90, 'hint')],
    [note([3.4, -0.2], `${n(phi)} rad ≈ ${Math.round(phi / D)}°`, 15), note([3.4, -0.8], 'from the bottom', 14)],
  ],
  misconceptions: [
    { test: (p, { phi }) => angleDiff(p, -PI / 2 - phi) < 10 * D, hint: () => [note([3.4, -1.6], 'the front side comes down', 15)] },
    { test: (p) => angleDiff(p, -PI / 2) < 8 * D, hint: () => [note([3.4, -1.6], 'that point lifted off', 15)] },
  ],
}));

// Each card: the bodies now (solid) and a moment later (dashed). A contact travels when the touch
// point moves across EITHER body: the reveal marks where the old touching body points are later
// (dots) and the new contact (ring); they coincide only for a stuck contact.
type MoveKind = 'ball' | 'slide' | 'rock' | 'plank' | 'point' | 'pad' | 'peg' | 'pivot';
const MOVE_NAME: Record<MoveKind, string> = { ball: 'ball', slide: 'ball', rock: 'rocker', plank: 'plank', point: 'finger', pad: 'pad', peg: 'peg', pivot: 'block' };
const MOVES_ROLL: MoveKind[] = ['ball', 'slide', 'rock', 'plank'], MOVES_FIX: MoveKind[] = ['point', 'pad', 'peg', 'pivot'];
/** Rotate p about c by a (radians). */
const rotAbout = (p: V2, c: V2, a: number): V2 => { const d = subP(p, c); return addP(c, [d[0] * Math.cos(a) - d[1] * Math.sin(a), d[0] * Math.sin(a) + d[1] * Math.cos(a)]); };
const ghostOf = (e: El2): El2 => ({ ...e, role: 'fixed', dash: true, ...(e.k === 'polyline' || e.k === 'circle' ? { fill: false } : {}) } as El2);
/** A rocker (arc of radius 1 about c, two spokes, a mast) turned by a (radians). */
const rockerEls = (c: V2, a: number, role: Role): El2[] => [
  poly(Array.from({ length: 13 }, (_, i) => addP(c, mulP(u2(225 + (i * 90) / 12 + a / D), 1))), role, false, 2.5),
  seg(c, addP(c, mulP(u2(225 + a / D), 1)), role, 2), seg(c, addP(c, mulP(u2(315 + a / D), 1)), role, 2), seg(c, addP(c, mulP(u2(90 + a / D), 0.9)), role, 5),
];
interface MoveCardData { els: El2[]; c1: V2; mats: V2[] }
function moveData(kind: MoveKind): MoveCardData {
  const gnd = ground(-2, 2, -0.9), R = 0.6, c0: V2 = [-1.0, -0.3], c1: V2 = [0.5, -0.3];
  switch (kind) {
    case 'ball': case 'slide': {
      const turn = kind === 'ball' ? -1.5 / R : 0, sp1 = -PI / 2 + turn;
      return { els: [...gnd, circ(c0, R, 'given', true), seg(c0, addP(c0, [0, -R]), 'given', 1.5), circ(c1, R, 'fixed', false, true), seg(c1, addP(c1, mulP([Math.cos(sp1), Math.sin(sp1)], R)), 'fixed', 1.5, true),
        ...(kind === 'ball' ? curl(c0, R + 0.25, 140, 50) : []), arr([-1.0, 0.9], [0.4, 0.9])],
        c1: [0.5, -0.9], mats: [addP(c1, mulP([Math.cos(sp1), Math.sin(sp1)], R)), [-1.0, -0.9]] };
    }
    case 'rock': {
      const a = -0.5, q0: V2 = [-0.3, 0.6], q1: V2 = [0.2, 0.6];
      return { els: [rect(-1.9, -0.9, 1.9, -0.4, 'fixed'), ...rockerEls(q0, 0, 'given'), ...rockerEls(q1, a, 'given').map(ghostOf), ...curl(q0, 0.55, 150, 40)],
        c1: [0.2, -0.4], mats: [addP(q1, u2(-90 + a / D)), [-0.3, -0.4]] };
    }
    case 'plank': {
      const bc: V2 = [0, -0.4], top: V2 = [0, -0.4 + 0.7];
      return { els: [circ(bc, 0.7, 'fixed', true), pt(bc, 'fixed', undefined, 3), rect(-1.5, top[1], 0.5, top[1] + 0.25, 'given'), ghostOf(rect(-0.6, top[1], 1.4, top[1] + 0.25, 'given')), arr([-1.3, 0.95], [-0.4, 0.95])],
        c1: top, mats: [top, [0.9, top[1]]] };
    }
    case 'point': {
      const fing = (dx: number): V2[] => [[-1.7 + dx, 0.0], [-0.4 + dx, -0.3], [-1.7 + dx, -0.6]];
      return { els: [rect(-0.4, -0.9, 0.9, 0.3, 'given'), poly(fing(0), 'given', true, 2, true), ghostOf(rect(0.3, -0.9, 1.6, 0.3, 'given')), ghostOf(poly(fing(0.7), 'given', true, 2, true)), arr([-1.9, 0.75], [-1.0, 0.75])],
        c1: [0.3, -0.3], mats: [[0.3, -0.3], [0.3, -0.3]] };
    }
    case 'pad': {
      const body = (dx: number, role: Role): El2[] => [seg([-0.5 + dx, 1.4], [-0.5 + dx, 0.5], role, 6), rect(-1.0 + dx, 0.3, 0.0 + dx, 0.5, role), rect(-1.2 + dx, -0.8, 0.2 + dx, 0.3, role)];
      return { els: [...body(0, 'given'), ...body(0.9, 'given').map(ghostOf), arr([0.6, 1.2], [1.6, 1.2])], c1: [0.4, 0.3], mats: [[0.4, 0.3], [0.4, 0.3]] };
    }
    case 'peg': {
      const body = (dy: number, role: Role): El2[] => [rect(-1.2, -1.0 + dy, 0.6, -0.1 + dy, role), seg([-0.3, 1.0 + dy], [-0.3, -0.4 + dy], role, 7)];
      return { els: [...body(0, 'given'), ...body(0.5, 'given').map(ghostOf), arr([1.2, -0.4], [1.2, 0.6])], c1: [-0.3, 0.1], mats: [[-0.3, 0.1], [-0.3, 0.1]] };
    }
    case 'pivot': {
      const cnr: V2 = [0.6, -0.9], a = -0.45, blk: V2[] = rectPts(-0.8, -0.9, 0.6, 0.2);
      return { els: [...gnd, poly(blk, 'given', true, 2, true), ghostOf(poly(blk.map((q) => rotAbout(q, cnr, a)), 'given', true, 2, true)), ...curl(cnr, 1.15, 150, 110)],
        c1: cnr, mats: [cnr, cnr] };
    }
  }
}
const moveCard = (kind: MoveKind): Scene2 => card([-2.2, -1.8, 2.2, 1.8], ...moveData(kind).els, txt([0, -1.45], MOVE_NAME[kind], 'given', 15));
/** Move and scale 2D elements (for small copies of cards in the main scene). */
function xf(els: readonly El2[], o: V2, s: number): El2[] {
  const T = (p: V2): V2 => addP(o, mulP(p, s));
  return els.map((e): El2 => {
    switch (e.k) {
      case 'circle': return { ...e, c: T(e.c), r: e.r * s };
      case 'arc': return { ...e, c: T(e.c), r: e.r * s };
      case 'segment': return { ...e, a: T(e.a), b: T(e.b) };
      case 'arrow': return { ...e, from: T(e.from), to: T(e.to) };
      case 'polyline': return { ...e, pts: e.pts.map(T) };
      case 'point': return { ...e, at: T(e.at) };
      case 'text': return { ...e, at: T(e.at), size: Math.max(11, (e.size ?? 16) * 0.75) };
      default: return e;
    }
  });
}
const MV_S = 0.4, mvAt = (i: number): V2 => [-3 + i * 2, 2.75];
P.push(defineProbe<{ kinds: MoveKind[] }, number[]>({
  id: 'contact.moving-contacts/fixed-or-moving', concept: 'contact.moving-contacts', pattern: 'pick-picture', prompt: 'Pick every contact that travels.', difficulty: 2,
  generate: (r) => {
    const a = r.int(1, 3), roll = r.shuffle([...MOVES_ROLL]).slice(0, a), fix = r.shuffle([...MOVES_FIX]).slice(0, 4 - a);
    return { kinds: r.shuffle([...roll, ...fix]) };
  },
  scene: () => scene2([-4, -2.2, 4, 4.4],
    rect(-3.5, -1.4, 3.5, -0.4, 'fixed'), ...disk([-1.2, 0.4], 0.8, 'given', -90), pt([-1.2, -0.4], 'accent', undefined, 6),
    circ([1.8, 0.4], 0.8, 'fixed', false, true), seg([1.8, 0.4], addP([1.8, 0.4], mulP(u2(-90 - 215), 0.8)), 'fixed', 1.5, true), pt([1.8, -0.4], 'accent', undefined, 6), arr([-0.2, 0.4], [0.8, 0.4], 'fixed'),
    txt([0, 4.0], 'moving contact?', 'given', 22), txt([-1.2, -1.85], 'now', 'given', 15), txt([1.8, -1.85], 'dashed: later', 'given', 15)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(moveCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (MOVES_ROLL.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => kinds.flatMap((k, i): El2[] => {
    const d = moveData(k), o = mvAt(i), go = MOVES_ROLL.includes(k);
    return [...xf(d.els, o, MV_S), ...xf([...d.mats.map((m) => pt(m, 'truth', undefined, 5)), circ(d.c1, 0.22, 'truth')], o, MV_S),
      txt([o[0], 1.75], `${i + 1}: ${go ? 'travels' : 'stuck'}`, go ? 'truth' : 'fixed', 14)];
  }),
  hints: () => [
    [ring([-1.2, -0.4], 0.35), ring([1.8, -0.4], 0.35)],
    [note([0, -0.9], 'follow the touch', 15)],
    [note([0, 1.75], 'on either body', 15)],
    [arcE([1.8, 0.4], 0.8, -305, -90, 'hint'), note([0, 2.4], 'new rim point', 14)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => MOVES_FIX.includes(kinds[i]!)), hint: () => [note([0, 3.4], 'same points keep touching', 15)] },
    { test: (p, { kinds }) => kinds.some((k, i) => (k === 'slide' || k === 'plank') && !p.includes(i)), hint: () => [note([0, 3.4], 'travel on one body counts', 15)] },
  ],
}));

// The push acts at the contact, so its moment arm about O is the contact's x: x0 + R φ (φ > 0 rolls right).
const MA_O: V2 = [-3.4, -1.95], MA_S = 0.55, MA_X = 0.8;
const maC = (R: number, x: number): V2 => [MA_O[0] + x * MA_X, -1.3 + R * MA_S];
const maArm = (R: number, A: number, x0: number) => (x: number) => x0 + R * A * Math.sin(PI * (x - 0.5) / 2.5);
P.push(defineProbe<{ R: number; A: number; x0: number }, number[]>({
  id: 'contact.moving-contacts/moment-arm-rock', concept: 'contact.moving-contacts', pattern: 'sketch-curve', prompt: 'Sketch the push’s moment arm about O.', difficulty: 3,
  generate: (r) => {
    const [R, A] = r.pick([[1, 1], [2, 0.5], [2, 1]] as const);
    return { R, A, x0: r.pick([-1, -0.5, 0.5, 1].filter((x) => Math.abs(x) + R * A <= 2.5)) };
  },
  scene: ({ R, A, x0 }) => {
    const c = maC(R, x0);
    return scene2([-6.4, -3.0, 6.4, 3.4],
      rect(-6.0, -2.6, -0.8, -1.3, 'fixed'), pt(MA_O, 'given', 'O', 5), seg([MA_O[0], -2.9], [MA_O[0], 1.4], 'fixed', 1, true),
      ...disk(c, R * MA_S, 'given', -90), arr(addP(c, [0, R * MA_S + 1.0]), addP(c, [0, R * MA_S + 0.1]), 'accent'),
      ...curl(c, R * MA_S + 0.3, 150, 40, 'accent', 'φ > 0'), arr([-2.3, 1.95], [-1.2, 1.95], 'accent', 'rolls right'),
      txt([-5.3, 2.4], `R = ${R}`, 'given', 16), txt([-5.3, 1.85], `φ = ${n(A)} sin(πt)`, 'accent', 16),
      seg([MA_O[0], -2.85], [c[0], -2.85], 'given', 1.5), txt([(MA_O[0] + c[0]) / 2, -2.6], `x = ${n(x0)}`, 'given', 13),
      ...plotAxes(0.5, 5.5, -2.6, 2.6, 't', 'arm', [[0.5, '0'], [1.75, '0.5'], [3, '1'], [4.25, '1.5'], [5.5, '2']], [[-2, '−2'], [-1, '−1'], [1, '1'], [2, '2']]));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 25, yMin: -2.6, yMax: 2.6 }),
  truth: ({ R, A, x0 }) => samples(maArm(R, A, x0), 0.5, 5.5, 25),
  // R·A ≥ 1, so a flat line (rms ≥ 0.71) and the mirrored swing (rms ≥ 1.41) both fail.
  tolerance: 0.35,
  reveal: ({ R, A, x0 }) => [graph(maArm(R, A, x0), 0.5, 5.5, 'truth', 40, false, 3), truthText([3, 2.95], `arm = ${n(x0)} + ${n(R * A)} sin(πt)`, 15),
    ...[x0 + R * A, x0 - R * A].flatMap((x, k): El2[] => { const c = maC(R, x), tx = k === 0 ? 1.75 : 4.25; return [circ(c, R * MA_S, 'truth'), pt([c[0], -1.3], 'truth', undefined, 6), txt([c[0], c[1] + R * MA_S + 0.3], `t = ${k === 0 ? '0.5' : '1.5'}`, 'truth', 13), pt([tx, x], 'truth', undefined, 6), seg([tx, 0], [tx, x], 'truth', 1.2, true)]; })],
  hints: ({ R, A, x0 }) => [
    [ring([0.5, x0], 0.3)],
    [note([1.6, -2.2], 'right, then left', 14)],
    [seg([0.5, x0 + R * A], [5.5, x0 + R * A], 'hint', 1.5, true), seg([0.5, x0 - R * A], [5.5, x0 - R * A], 'hint', 1.5, true)],
    [mark([1.75, x0 + R * A], 'peak'), note([-3.0, 2.95], `shift R·φ = ${n(R * A)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { x0 }) => p.every((y) => Math.abs(y - x0) < 0.3), hint: () => [note([3, -2.3], 'the contact moves too')] },
    { test: (p, { R, A, x0 }) => Math.sqrt(p.reduce((s, y, k) => s + (y - (2 * x0 - maArm(R, A, x0)(0.5 + (5 * k) / 24))) ** 2, 0) / p.length) < 0.35, hint: () => [note([3, -2.3], 'φ > 0 rolls right')] },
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
    const o: V2 = [-6.0, -1.6], su = 0.62;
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

// The ball chart used across this layer: c = ρ(cos u cos v, −cos u sin v, sin u), so (north, c_v, outward)
// is right-handed and v grows clockwise seen from above. The dot sits at longitude v.
const dcPos = (R: number, u: number, v: number): V2 => mulP(u2(-v), R * Math.cos(u * D));
const dcCv = (R: number, u: number, v: number): V2 => mulP(u2(-v - 90), R * Math.cos(u * D));
P.push(defineProbe<{ R: number; u: number; v: number }, V2>({
  id: 'contact.regular-surface/draw-cv', concept: 'contact.regular-surface', pattern: 'place-vector', prompt: 'Draw c_v at the dot (top view).', difficulty: 3,
  generate: (r) => ({ R: r.pick([2, 2.5]), u: r() < 0.3 ? 90 : r.pick([0, 30, 60, 60]), v: r.pick([0, 45, 90, 135, 180, 225, 270, 315]) }),
  scene: ({ R, u, v }) => {
    const rr = R * Math.cos(u * D), p = dcPos(R, u, v);
    return scene2([-7.6, -3.9, 7.6, 3.9],
      circ([0, 0], R, 'given', true), u > 0 && u < 90 && circ([0, 0], rr, 'fixed'), seg([0, 0], mulP(u2(-v), R), 'fixed', 1, true),
      ...curl([0, 0], R + 0.35, 30, -30, 'fixed', 'v grows'), pt(p, 'accent', undefined, 7),
      txt([-5.6, 2.6], `ρ = ${n(R)}`, 'given', 18), txt([-5.6, 2.0], `latitude u = ${u}°`, 'accent', 16), txt([-5.6, -2.6], 'top view', 'given', 15),
      txt([5.2, 3.3], 'c = ρ(cos u cos v,', 'given', 14), txt([5.6, 2.8], '−cos u sin v, sin u)', 'given', 14), txt([5.6, 2.1], 'c_v = ∂c/∂v', 'given', 18));
  },
  widget: ({ R, u, v }) => { const p = mulP(u2(-v), R * Math.cos(u * D)); return { k: 'vector', from: clP(p), start: clP(addP(p, mulP(u2(-v), 1.2))), snap: 0.1 }; },
  truth: ({ R, u, v }) => clP(addP(dcPos(R, u, v), dcCv(R, u, v))),
  tolerance: 0.25,
  reveal: ({ R, u, v }) => {
    const p = dcPos(R, u, v);
    return u >= 89 ? [truthPoint(clP(p), 'c_v = 0'), truthArrow(clP(p), clP(mulP(u2(180 - v), R)), 'c_u'), truthText([5.6, -3.3], 'dependent here', 16)]
      : [truthArrow(clP(p), clP(addP(p, dcCv(R, u, v))), 'c_v')];
  },
  hints: ({ R, u, v }) => {
    const rr = R * Math.cos(u * D), p = dcPos(R, u, v), t = u2(-v - 90);
    return [
      [ring(p, 0.35)],
      [nudge(addP(p, mulP(u2(-v), 0.5)), addP(addP(p, mulP(u2(-v), 0.5)), mulP(t, 0.9)), 'along the circle')],
      [note([5.6, -2.0], '|c_v| = ρ cos u', 16)],
      [seg(addP(p, mulP(t, -2)), addP(p, mulP(t, 2)), 'hint', 1.5, true), note([5.6, -2.6], u >= 89 ? 'pole: radius 0' : `circle radius ${n(cl(rr))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (q, { R, u, v }) => u > 10 && u < 89 && dst(q, addP(dcPos(R, u, v), mulP(u2(-v - 90), R))) < 0.3, hint: () => [note([-5.6, -3.3], 'shorter near the poles', 15)] },
    { test: (q, { R, u, v }) => u < 89 && dst(q, subP(dcPos(R, u, v), dcCv(R, u, v))) < 0.3, hint: () => [note([-5.6, -3.3], 'v grows clockwise here', 15)] },
    { test: (q, { R, u, v }) => u >= 89 && dst(q, dcPos(R, u, v)) > 0.6, hint: () => [note([-5.6, -3.3], 'the pole circle is a point', 15)] },
  ],
}));

// Four ways a chart can fail to be regular, each with two looks. The chart box (u across, v up)
// maps by c onto a sheet drawn as its cross-section (along u) swept back (along v).
type Defect = 'fold' | 'crease' | 'squeeze' | 'touch';
const RULES = ['one-to-one', 'smooth', 'c_u, c_v independent', 'continuous inverse', 'covers everything'];
const DEFECT_RULE: Record<Defect, number> = { fold: 0, crease: 1, squeeze: 2, touch: 3 };
const BR_BOX: V2 = [-6.0, -1.3], BR_W = 2.6;
/** Chart-box point for (u, v) in [0, 1]². */
const brUV = (u: number, v: number): V2 => [BR_BOX[0] + u * BR_W, BR_BOX[1] + v * BR_W];
const BR_EXT: V2 = [0.9, 0.7];
const brSheet = (pts: V2[]): El2[] => [poly(pts, 'given', false, 2.5), poly(pts.map((q) => addP(q, BR_EXT)), 'fixed', false, 1.5),
  ...[0, 0.25, 0.5, 0.75, 1].map((f) => { const q = pts[Math.round(f * (pts.length - 1))]!; return seg(q, addP(q, BR_EXT), 'fixed', 1); })];
/** The touch case: a stem, a loop, and a tail that comes back to touch the stem (an open strip, so it never crosses). */
const touchPts = (flip: boolean): V2[] => {
  const sx = flip ? -1 : 1, X = (x: number) => 2.0 + sx * (x - 2.0), out: V2[] = [];
  for (let i = 0; i <= 12; i++) out.push([X(1.4), 1.8 - (2.4 * i) / 12]);
  for (let i = 1; i <= 27; i++) { const a = (180 + (270 * i) / 27) * D; out.push([X(2.2 + 0.8 * Math.cos(a)), -0.6 + 0.8 * Math.sin(a)]); }
  for (let i = 1; i <= 8; i++) out.push([X(2.2 - (0.8 * i) / 8), 0.2 + (0.2 * i) / 8]);
  return out;
};
interface DefectPic { els: El2[]; key: V2; chartKey: V2[] }
function defectPic(kind: Defect, alt: boolean): DefectPic {
  const box: El2[] = [chartBoxMini(BR_BOX, BR_W), txt([BR_BOX[0] + BR_W + 0.3, BR_BOX[1]], 'u', 'given', 15), txt([BR_BOX[0], BR_BOX[1] + BR_W + 0.35], 'v', 'given', 15), arr([-2.9, 0], [-1.3, 0], 'fixed', 'c')];
  if (kind === 'fold') {
    const sx = alt ? -1 : 1, f = (t: number): V2 => [2.2 + sx * 1.3 * (t * t - 1), 0.9 * t * (t * t - 1) - 0.2];
    const A = alt ? brUV(0.2, 0.25) : brUV(0.25, 0.5), B = alt ? brUV(0.75, 0.7) : brUV(0.8, 0.5);
    return { els: [...box, pt(A, 'accent', 'A', 7), pt(B, 'accent', 'B', 7), ...brSheet(Array.from({ length: 41 }, (_, i) => f(-1.45 + (2.9 * i) / 40))), pt(f(1), 'accent', undefined, 8)], key: f(1), chartKey: [A, B] };
  }
  if (kind === 'crease') {
    const at = alt ? 0.3 : 0.5, sgn = alt ? -1 : 1, f = (t: number): V2 => [2.4 + 1.6 * t, sgn * (1.4 * Math.abs(t - (at - 0.5) * 2) - 0.9) - (alt ? 0.6 : 0)];
    const pts = Array.from({ length: 41 }, (_, i) => f(-1.2 + (2.4 * i) / 40)), k = f((at - 0.5) * 2), uc = ((at - 0.5) * 2 + 1.2) / 2.4;
    return { els: [...box, seg(brUV(uc, 0), brUV(uc, 1), 'accent', 3), ...brSheet(pts), pt(k, 'accent', undefined, 7)], key: k, chartKey: [brUV(uc, 0.5)] };
  }
  if (kind === 'squeeze') {
    // c(u, v) = (u³, v) (or (u, v³)): the image is a flat square, but the grid lines bunch up at 0, where c_u = 0.
    const ctr: V2 = [2.6, 0.1], h = 1.3, ks = [-1, -0.75, -0.5, -0.25, 0, 0.25, 0.5, 0.75, 1];
    const sq = poly(rectPts(ctr[0] - h, ctr[1] - h, ctr[0] + h, ctr[1] + h), 'given', true, 2, true);
    const lines = ks.map((k): El2 => alt ? seg([ctr[0] - h, ctr[1] + h * k ** 3], [ctr[0] + h, ctr[1] + h * k ** 3], 'fixed', 1.2) : seg([ctr[0] + h * k ** 3, ctr[1] - h], [ctr[0] + h * k ** 3, ctr[1] + h], 'fixed', 1.2));
    const boxLines = ks.map((k): El2 => alt ? seg(brUV(0, (k + 1) / 2), brUV(1, (k + 1) / 2), 'fixed', 1) : seg(brUV((k + 1) / 2, 0), brUV((k + 1) / 2, 1), 'fixed', 1));
    const mid = alt ? seg(brUV(0, 0.5), brUV(1, 0.5), 'accent', 3) : seg(brUV(0.5, 0), brUV(0.5, 1), 'accent', 3);
    // c_u (or c_v) along the image: length 3h k² per chart unit (drawn ×0.25), a bare dot at 0.
    const cus = [-0.8, -0.5, 0, 0.5, 0.8].map((k): El2 => {
      const at: V2 = alt ? [ctr[0] - h * 0.6, ctr[1] + h * k ** 3] : [ctr[0] + h * k ** 3, ctr[1] - h * 0.6], L = 0.25 * 3 * h * k * k;
      return L < 0.05 ? pt(at, 'accent', undefined, 6) : arr(at, addP(at, alt ? [0, L] : [L, 0]), 'accent', undefined, 2.5);
    });
    return { els: [...box, ...boxLines, mid, sq, ...lines, alt ? seg([ctr[0] - h, ctr[1]], [ctr[0] + h, ctr[1]], 'accent', 3) : seg([ctr[0], ctr[1] - h], [ctr[0], ctr[1] + h], 'accent', 3), ...cus,
      txt(alt ? [ctr[0] - h - 0.45, ctr[1] + 0.9] : [ctr[0] + 0.9, ctr[1] - h - 0.35], alt ? 'c_v' : 'c_u', 'accent', 15)], key: ctr, chartKey: [brUV(0.5, 0.5)] };
  }
  const pts = touchPts(alt), end = pts[pts.length - 1]!;
  return { els: [...box, ...brSheet(pts), pt(end, 'accent', undefined, 7)], key: end, chartKey: [brUV(0.2, 0.5), brUV(0.97, 0.5)] };
}
P.push(defineProbe<{ kind: Defect; alt: boolean; opts: number[] }, number>({
  id: 'contact.regular-surface/broken-rule', concept: 'contact.regular-surface', pattern: 'pick-picture', prompt: 'Which rule does this chart break?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick(['fold', 'crease', 'squeeze', 'touch'] as const), right = DEFECT_RULE[kind];
    return { kind, alt: r() < 0.5, opts: r.shuffle([right, ...r.shuffle([0, 1, 2, 3, 4].filter((k) => k !== right)).slice(0, 3)]) };
  },
  scene: ({ kind, alt }) => scene2([-6.6, -2.6, 6.0, 3.0], ...defectPic(kind, alt).els),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((k) => textCard(RULES[k]!, 20)) }),
  truth: ({ kind, opts }) => opts.indexOf(DEFECT_RULE[kind]),
  reveal: ({ kind, alt }) => [circ(defectPic(kind, alt).key, 0.4, 'truth'), truthText([2.4, -2.2], RULES[DEFECT_RULE[kind]]!, 20)],
  hints: ({ kind, alt }) => {
    const d = defectPic(kind, alt);
    return [
      [ring(d.key, 0.4)],
      [note([-4.7, 2.6], kind === 'fold' ? 'count the preimages' : kind === 'crease' ? 'look for corners' : kind === 'squeeze' ? 'watch line spacing' : 'where it touches', 15)],
      [note([-4.7, 2.0], kind === 'fold' || kind === 'touch' ? 'no corner anywhere' : kind === 'crease' ? 'no two-to-one' : 'no fold, corner', 14)],
      [...d.chartKey.map((q) => mark(q)), note([-4.7, -2.1], kind === 'fold' ? 'A ≠ B, same image' : kind === 'crease' ? 'slope jumps here' : kind === 'squeeze' ? (alt ? 'c_v = 0 at v = 0' : 'c_u = 0 at u = 0') : 'far in chart', 15), kind === 'touch' && note(addP(d.key, [alt ? 1.6 : -1.1, 0]), 'close here', 14)].filter(Boolean) as El2[],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 4, hint: () => [note([0, -2.3], 'a chart may cover a patch', 15)] },
    { test: (p, { kind, opts }) => kind === 'touch' && opts[p] === 0, hint: () => [note([0, -2.3], 'it touches, never crosses', 15)] },
    { test: (p, { kind, opts }) => kind === 'squeeze' && opts[p] === 0, hint: () => [note([0, -2.3], 'each line has one image', 15)] },
    { test: (p, { kind, opts }) => kind === 'squeeze' && opts[p] === 1, hint: () => [note([0, -2.3], 'u³ is smooth', 15)] },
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
    [note([3.6, 2.2], `c_u = (${a}, 0)`, 16), note([3.6, 1.72], `c_v = (${n(s)}, ${n(b)})`, 16)],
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
    const f = dir === 'du' ? (t: number) => ballPt(1, u + (t * d) / D, 20) : (t: number) => ballPt(1, u, 20 - (t * d) / D);
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [0, 20, 60, 100, 140], 'fixed', 40),
      ...curve3(GJ, f, 0, 1, 16, 'accent', undefined, 4), pt(pp(GJ, f(0)), 'accent', undefined, 6),
      txt([-5, 2.6], `ρ = ${R}`, 'given', 20), txt([-5, 1.9], `at u = ${u}°`, 'given', 17), txt([-5, 1.2], `${dir} = ${n(d)}`, 'accent', 20),
      matrixEl([-5.9, 0.4], [['cᵤ·cᵤ', 'cᵤ·cᵥ'], ['cᵥ·cᵤ', 'cᵥ·cᵥ']]), txt([-6.3, -0.3], 'I =', 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, u, dir, d }) => cl(dir === 'du' ? R * d : R * Math.cos(u * D) * d),
  tolerance: 0.03,
  reveal: ({ R, u, dir, d }) => {
    const f = dir === 'du' ? (t: number) => ballPt(1, u + (t * d) / D, 20) : (t: number) => ballPt(1, u, 20 - (t * d) / D);
    const r = dir === 'du' ? R : R * Math.cos(u * D);
    return [...curve3(GJ, f, 0, 1, 16, 'truth', undefined, 4), ...stepRadius(u, dir, 'truth', `radius ${n(cl(r))}`),
      truthText([-5, -2.4], `${n(cl(r))} × ${n(d)} = ${n(cl(r * d))}`, 20)];
  },
  hints: ({ u, dir }) => [
    [box([-5, 1.2], 2.2, 0.6)],
    [note([-5, -1.6], dir === 'du' ? 'along a meridian' : 'along a latitude', 15)],
    [...stepRadius(u, dir, 'hint', dir === 'du' ? 'radius ρ' : 'radius ρ cos u'), note([-5, -2.2], dir === 'du' ? '|c_u| = ρ' : '|c_v| = ρ cos u', 16)],
    [note([-5, -2.8], dir === 'du' ? 'length = |c_u| du' : 'length = |c_v| dv', 16)],
  ],
  misconceptions: [
    { test: (p, { dir, d, R }) => R !== 1 && Math.abs(p - d) < 0.03, hint: () => [note([2, -2.9], 'scale by the stretch |c|', 15)] },
    { test: (p, { dir, d, R, u }) => dir === 'dv' && u > 0 && Math.abs(p - R * d) < 0.03, hint: () => [note([2, -2.9], 'latitude circles are smaller', 15)] },
  ],
}));
function matrixEl(at: V2, rows: readonly (readonly string[])[], role: Role = 'given'): El2 { return mat(at, rows, role, 40); }
/** The radius of the circle a ball step runs on (GJ globe, start at latitude u, longitude 20°): from the centre for a meridian step, from the axis for a latitude step. */
function stepRadius(u: number, dir: 'du' | 'dv', role: Role, label: string): El2[] {
  const a = pp(GJ, dir === 'du' ? [0, 0, 0] : [0, 0, Math.sin(u * D)]), b = pp(GJ, ballPt(1, u, 20));
  const mid = mulP(addP(a, b), 0.5), off = mulP(unitP(perpP(subP(b, a))), 0.38);
  return [pt(a, role, undefined, 4), seg(a, b, role, 2.5), txt(addP(mid, off), label, role, 14)];
}
/** Two sides of the patch-area patch (GJ globe, longitude from 30°): its meridian side (du) and its upper latitude side (dv), each labelled off the patch. */
function patchSides(u: number, du: number, dv: number, role: Role, lu: string, lv: string): El2[] {
  const v0 = 30, a = u - (du / D) / 2, b = u + (du / D) / 2, q = (uu: number, vv: number) => pp(GJ, ballPt(1, uu, vv));
  const ctr = q(u, v0 + (dv / D) / 2);
  const side = (pts: V2[], lbl: string): El2[] => {
    const mid = pts[Math.floor(pts.length / 2)]!, out = unitP(subP(mid, ctr));
    return [poly(pts, role, false, 4), txt(addP(mid, mulP(out, 0.55)), lbl, role, 14)];
  };
  return [...side(Array.from({ length: 9 }, (_, i) => q(a + ((b - a) * i) / 8, v0)), lu), ...side(Array.from({ length: 9 }, (_, i) => q(b, v0 + ((dv / D) * i) / 8)), lv)];
}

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
  reveal: ({ R, u, du, dv }) => [...patchSides(u, du, dv, 'truth', `${n(cl(R * du), 3)}`, `${n(cl(R * Math.cos(u * D) * dv), 3)}`),
    truthText([4.4, -2.6], `${n(cl(R * du), 3)} × ${n(cl(R * Math.cos(u * D) * dv), 3)} ≈ ${n(R * R * Math.cos(u * D) * du * dv, 3)}`, 18)],
  hints: ({ u, du, dv }) => [
    [box([-5.2, 0.95], 3.6, 0.55)],
    [note([4.4, 2.8], 'sides: |c_u| du, |c_v| dv', 15)],
    [...patchSides(u, du, dv, 'hint', 'ρ du', 'ρ cos u dv'), note([4.4, 2.2], 'area = √(det I)·du·dv', 15)],
    [note([4.4, 1.6], `√det I = ρ² cos ${u}°`, 15)],
  ],
  misconceptions: [
    { test: (p, { du, dv }) => Math.abs(p - du * dv) < 0.006, hint: () => [note([4.4, -1.8], 'the ball stretches the patch', 15)] },
    { test: (p, { R, du, dv, u }) => u > 0 && Math.abs(p - R * R * du * dv) < 0.006, hint: () => [note([4.4, -1.8], 'longitude steps shrink: cos u', 15)] },
  ],
}));

// A diagonal chart step on a cylinder: length² = [du dv] I [du dv]ᵀ = R² du² + dv².
const MS_O: V2 = [-6.4, -2.2], MS_S = 1.2, MS_J = PJ([3.9, -2.5], 1.0), MS_U0 = -10, MS_V0 = 0.3, MS_T: V2 = [-3.0, -2.2], MS_K = 0.9;
const msLen = (R: number, du: number, dv: number) => Math.hypot(R * du, dv);
const msHelix = (R: number, du: number, dv: number) => (t: number): V3 => [R * Math.cos(MS_U0 * D + t * du), R * Math.sin(MS_U0 * D + t * du), MS_V0 + t * dv];
/** The unrolled cylinder sheet: legs R du (around) and dv (along) from MS_T. */
const msTri = (R: number, du: number, dv: number, role: Role, legs: boolean, hyp: string | false): El2[] => {
  const a = MS_T, b: V2 = [MS_T[0] + R * du * MS_K, MS_T[1]], c: V2 = [b[0], MS_T[1] + dv * MS_K];
  return [
    ...(legs ? [seg(a, b, role, 3), seg(b, c, role, 3), txt([(a[0] + b[0]) / 2, a[1] - 0.35], `R du = ${n(R * du)}`, role, 13), txt([b[0] + 0.25, (b[1] + c[1]) / 2], `${n(dv)}`, role, 13)] : []),
    ...(hyp !== false ? [arr(a, c, role === 'hint' ? 'hint' : 'truth', undefined, 3), txt(addP(mulP(addP(a, c), 0.5), [-0.45, 0.25]), hyp, role === 'hint' ? 'hint' : 'truth', 14)] : []),
  ];
};
P.push(defineProbe<{ R: number; du: number; dv: number }, number>({
  id: 'contact.first-fundamental-form/mixed-step', concept: 'contact.first-fundamental-form', pattern: 'set-value', prompt: 'How long is this diagonal step really?', difficulty: 3,
  generate: (r) => { for (;;) { const R = r.pick([1, 1.5, 2]), du = r.pick([0.5, 1]), dv = r.pick([0.5, 1, 1.5, 2]); if (R * du <= 2 && R * du !== dv) return { R, du, dv }; } },
  scene: ({ R, du, dv }) => {
    const h = msHelix(R, du, dv);
    return scene2([-7, -3.2, 7, 3.6],
      ...chartBox(MS_O, MS_S, MS_S, 1.5, 2.5, [[0.5, '0.5'], [1, '1'], [1.5, '1.5']], [[1, '1'], [2, '2']]),
      arr(MS_O, [MS_O[0] + du * MS_S, MS_O[1] + dv * MS_S], 'accent', undefined, 3.5), txt([-4.9, 2.4], `(du, dv) = (${n(du)}, ${n(dv)})`, 'accent', 16),
      arr([-4.3, 0.2], [-1.6, 0.6], 'fixed', 'c'),
      ...cylinder(MS_J, R, 0, 2.6, 'given', { us: [MS_U0] }), ...curve3(MS_J, h, 0, 1, 24, 'accent', (p) => Math.cos(Math.atan2(p[1], p[0]) - CAM.az * D) >= 0, 3.5), pt(pp(MS_J, h(0)), 'accent', undefined, 6),
      txt([3.9, 3.2], `c = (R cos u, R sin u, v)`, 'given', 15), txt([3.9, 2.6], `R = ${n(R)}`, 'given', 17));
  },
  widget: () => ({ k: 'value', min: 0, max: 3.5, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, du, dv }) => cl(msLen(R, du, dv)),
  tolerance: 0.03,
  reveal: ({ R, du, dv }) => [...curve3(MS_J, msHelix(R, du, dv), 0, 1, 24, 'truth', undefined, 3.5), ...msTri(R, du, dv, 'fixed', true, `${n(cl(msLen(R, du, dv)))}`)],
  hints: ({ R, du, dv }) => [
    [box([-4.9, 2.4], 3.4, 0.6)],
    [note([-1.2, 2.4], 'unroll the cylinder', 15)],
    [...msTri(R, du, dv, 'hint', true, false), note([-1.2, 1.8], 'legs meet square', 15)],
    [...msTri(R, du, dv, 'hint', false, 'length?'), note([-1.2, 1.2], `${n(R * du)}² + ${n(dv)}²`, 16)],
  ],
  misconceptions: [
    { test: (p, { R, du, dv }) => R !== 1 && Math.abs(p - Math.hypot(du, dv)) < 0.03, hint: () => [note([0, -2.9], 'around steps stretch by R', 15)] },
    { test: (p, { R, du, dv }) => Math.abs(p - (R * du + dv)) < 0.03, hint: () => [note([0, -2.9], 'legs at right angles: Pythagoras', 15)] },
  ],
}));

// A coordinate step on a sheared chart of the plane: the cross term of I matters.
P.push(defineProbe<{ a: number; s: number; b: number; du: number; dv: number }, number>({
  id: 'contact.first-fundamental-form/sheared-step', concept: 'contact.first-fundamental-form', pattern: 'set-value', prompt: 'How long is this chart step really?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.pick([1, 2]), s = r.pick([-1, -0.5, 0.5, 1]), b = r.pick([1, 1.5]), [du, dv] = r.pick([[1, 1], [1, -1], [2, 1], [1, 2], [-1, 1]] as const);
      const tip: V2 = [a * du + s * dv, b * dv], noX = Math.sqrt(a * a * du * du + (s * s + b * b) * dv * dv);
      if (Math.abs(tip[0]) <= 4.6 && Math.abs(tip[1]) <= 2.8 && Math.abs(noX - lenP(tip)) >= 0.15 && lenP(tip) >= 0.8) return { a, s, b, du, dv };
    }
  },
  scene: ({ a, s, b, du, dv }) => scene2([-5.6, -3.2, 5.6, 3.2],
    { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    ...[-3, -2, -1, 0, 1, 2, 3].map((k): El2 => seg([k * a - (2.9 / b) * s, -2.9], [k * a + (2.9 / b) * s, 2.9], 'given', 1)),
    ...[-2, -1, 1, 2].filter((k) => Math.abs(k * b) < 3).map((k): El2 => seg([-5.4, k * b], [5.4, k * b], 'given', 1)),
    arr([0, 0], [a, 0], 'accent', 'c_u', 3.5), arr([0, 0], [s, b], 'accent', 'c_v', 3.5), pt([0, 0], 'given', undefined, 5),
    txt([-3.8, 2.65], `c = (${a === 1 ? '' : a}u ${s < 0 ? '−' : '+'} ${Math.abs(s) === 1 ? '' : n(Math.abs(s))}v, ${b === 1 ? '' : n(b)}v)`, 'given', 17),
    txt([3.6, 2.65], `step (${n(du)}, ${n(dv)})`, 'accent', 18)),
  widget: () => ({ k: 'value', min: 0, max: 5, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ a, s, b, du, dv }) => cl(Math.hypot(a * du + s * dv, b * dv)),
  tolerance: 0.03,
  reveal: ({ a, s, b, du, dv }) => {
    const tip: V2 = [a * du + s * dv, b * dv];
    return [arr([0, 0], mulP([a, 0], du), 'fixed', undefined, 2), arr(mulP([a, 0], du), tip, 'fixed', undefined, 2), truthArrow([0, 0], clP(tip), `${n(cl(lenP(tip)))}`)];
  },
  hints: ({ a, s, b, du, dv }) => [
    [box([3.6, 2.65], 3.0, 0.6)],
    [note([3.6, 2.0], 'du c_u + dv c_v', 16)],
    [arr([0, 0], mulP([a, 0], du), 'hint', `${n(du)} c_u`, 2.5), arr(mulP([a, 0], du), [a * du + s * dv, b * dv], 'hint', `${n(dv)} c_v`, 2.5)],
    [note([3.6, -1.7], 'length² = dᵀ I d', 15), mat([2.4, -2.1], [[a * a, cl(a * s)], [cl(a * s), cl(s * s + b * b)]], 'hint', 30), txt([1.8, -2.4], 'I =', 'hint', 16)],
  ],
  misconceptions: [
    { test: (p, { a, s, b, du, dv }) => Math.abs(p - Math.sqrt(a * a * du * du + (s * s + b * b) * dv * dv)) < 0.03, hint: () => [note([0, -2.9], 'keep the cross term', 15)] },
    { test: (p, { du, dv }) => Math.abs(p - Math.hypot(du, dv)) < 0.03, hint: () => [note([0, -2.9], 'chart steps are stretched', 15)] },
  ],
}));

// ═════════════ 7. metric tensor M ═════════════
P.push(defineProbe<{ R: number; u: number; w: number }, number>({
  id: 'contact.metric-tensor/latitude-speed', concept: 'contact.metric-tensor', pattern: 'set-value', prompt: 'How fast does the point really move?', difficulty: 2,
  generate: (r) => ({ R: r.pick([1, 2]), u: r.pick([0, 30, 60, 60]), w: r.pick([1, 2]) }),
  scene: ({ R, u, w }) => {
    const p = pp(GJ, ballPt(1, u, 20)), t = subP(pp(GJ, ballPt(1, u, 8)), p);
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 40),
      ...curve3(GJ, (tt) => ballPt(1, u, tt), 0, 360, 48, 'accent', ballFront(GJ), 2.5), pt(p, 'accent', undefined, 7),
      arr(p, addP(p, mulP(unitP(t), 1.0)), 'accent', 'v̇'),
      txt([-5, 2.6], `ρ = ${R}`, 'given', 20), txt([-5, 1.9], `latitude ${u}°`, 'given', 17), txt([-5, 1.2], `v̇ = ${w} rad/s`, 'accent', 18), txt([-5, 0.5], 'u̇ = 0', 'given', 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, u, w }) => cl(R * Math.cos(u * D) * w),
  tolerance: 0.03,
  reveal: ({ R, u, w }) => [...stepRadius(u, 'dv', 'truth', `radius ${n(cl(R * Math.cos(u * D)))}`), truthText([-5, -2.4], `${n(cl(R * Math.cos(u * D)))} × ${n(w)} = ${n(cl(R * Math.cos(u * D) * w))}`, 20)],
  hints: ({ R, u }) => [
    [box([-5, 1.2], 2.8, 0.6)],
    [note([-5, -0.5], 'speed = |c_v| v̇', 16)],
    [note([-5, -1.1], 'M = diag(ρ, ρ cos u)', 15)],
    [note([-5, -1.7], `circle radius ${n(cl(R * Math.cos(u * D)))}`, 15), ...stepRadius(u, 'dv', 'hint', 'ρ cos u')],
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
    [seg([0, -0.15], [R * ud, -0.15], 'hint', 3), note([R * ud, -1.0], `${R}·${n(ud)}`, 14)],
  ],
  misconceptions: [
    { test: (q, { ud, vd }) => dst(q, [ud, vd]) < 0.2, hint: () => [note([2.5, -2.6], 'u̇ is a turn rate: ×R', 15)] },
    { test: (q, { R, ud, vd }) => dst(q, [ud, R * vd]) < 0.2, hint: () => [note([2.5, -2.6], 'stretch the around part', 15)] },
  ],
}));

// I = MᵀM with M = diag(|c_u|, |c_v|) for an orthogonal chart: M is the entrywise square root of a diagonal I.
const MI_CASES: [number, number][] = [[4, 1], [9, 1], [16, 1], [16, 4], [9, 2.25]];
const miM = (a: number, b: number, k: number): string[][] => {
  const sa = Math.sqrt(a), sb = Math.sqrt(b);
  const m = k === 0 ? [[sa, 0], [0, sb]] : k === 1 ? [[a, 0], [0, b]] : k === 2 ? [[1 / sa, 0], [0, 1 / sb]] : [[sb, 0], [0, sa]];
  return m.map((row) => row.map((x) => n(x)));
};
const MI_O: V2 = [0.6, -2.2], MI_K = 0.9;
const miRect = (a: number, b: number, role: Role, labels: boolean): El2[] => {
  const w = Math.sqrt(a) * MI_K, h = Math.sqrt(b) * MI_K;
  return [arr(MI_O, [MI_O[0] + w, MI_O[1]], role, 'c_u', 3), arr(MI_O, [MI_O[0], MI_O[1] + h], role, 'c_v', 3),
    ...(labels ? [txt([MI_O[0] + w / 2, MI_O[1] - 0.4], n(Math.sqrt(a)), role, 15), txt([MI_O[0] - 0.45, MI_O[1] + h / 2], n(Math.sqrt(b)), role, 15)] : [])];
};
P.push(defineProbe<{ c: number; order: number[] }, number>({
  id: 'contact.metric-tensor/m-from-i', concept: 'contact.metric-tensor', pattern: 'pick-picture', prompt: 'Which M gives this I?', difficulty: 2,
  generate: (r) => ({ c: r.int(0, MI_CASES.length - 1), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ c }) => {
    const [a, b] = MI_CASES[c]!, w = Math.sqrt(a) * MI_K, h = Math.sqrt(b) * MI_K;
    return scene2([-6.6, -3.0, 6.6, 3.2],
      txt([-5.0, 1.5], 'I =', 'given', 20), mat([-4.3, 2.0], [[a, 0], [0, b]], 'given', 40), txt([-4.6, -0.3], 'I = MᵀM', 'given', 17), txt([-4.6, -0.9], 'M diagonal', 'given', 15),
      chartBoxMini([-2.6, -2.2], MI_K), txt([-2.15, -2.55], 'unit square', 'given', 13), arr([-1.4, -1.6], [0.2, -1.6], 'fixed', 'c'),
      poly(rectPts(MI_O[0], MI_O[1], MI_O[0] + w, MI_O[1] + h), 'fixed', true, 1.5, true), ...miRect(a, b, 'given', false));
  },
  widget: ({ c, order }) => { const [a, b] = MI_CASES[c]!; return { k: 'choice', options: order.map((k) => card([-1.6, -1.1, 1.6, 1.1], mat([-1.05, 0.65], miM(a, b, k), 'given', 34))) }; },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ c }) => { const [a, b] = MI_CASES[c]!; return [...miRect(a, b, 'truth', true), mat([2.2, 2.6], miM(a, b, 0), 'truth', 36), txt([1.5, 2.0], 'M =', 'truth', 18)]; },
  hints: ({ c }) => {
    const [a, b] = MI_CASES[c]!;
    return [
      [box([-4.4, 1.6], 2.8, 1.6)],
      [note([4.6, 2.6], 'I₁₁ = |c_u|²', 15)],
      [note([4.6, 2.0], 'M₁₁ = |c_u|', 15)],
      [note([4.6, 1.4], `√${n(a)}, √${n(b)}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([3.4, -2.7], 'M is the square root', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([3.4, -2.7], 'M stretches, not shrinks', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([3.4, -2.7], 'first entry goes with u', 15)] },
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

// n = c_u × c_v / |c_u × c_v|: the chart's order decides whether n points out of the ball or into it.
type TDir = 'N' | 'S' | 'E' | 'W';
const CN_PAIRS: [TDir, TDir][] = [['N', 'W'], ['N', 'E'], ['E', 'N'], ['W', 'N'], ['S', 'E'], ['E', 'S']];
const CN_R = 1.3, CN_VIEW = { distance: 5.4, target: [0, -0.3, 0.2] as V3, yaw: -0.5, pitch: 0.35 };
const tanDir = (u: number, lon: number, d: TDir): V3 => {
  const N = northAt(u, lon), E: V3 = [-Math.sin(lon * D), Math.cos(lon * D), 0];
  return d === 'N' ? N : d === 'S' ? mul3(N, -1) : d === 'E' ? E : mul3(E, -1);
};
const unit3 = (a: V3): V3 => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const cnParts = ({ u, lon, k }: { u: number; lon: number; k: number }) => {
  const c = ballPt(CN_R, u, lon), cu = tanDir(u, lon, CN_PAIRS[k]![0]), cv = tanDir(u, lon, CN_PAIRS[k]![1]), nn = unit3(cross(cu, cv));
  return { c, cu, cv, nn, out: dot3(nn, ballPt(1, u, lon)) > 0 };
};
/** A quarter-turn curl at c from c_u to c_v (they are perpendicular), with its arrowhead. */
const cnCurl = (c: V3, cu: V3, cv: V3, role: Role, label?: string): El3[] => {
  const at = (t: number) => add3(c, add3(mul3(cu, 0.42 * Math.cos(t * D)), mul3(cv, 0.42 * Math.sin(t * D))));
  return [{ k: 'path3', pts: Array.from({ length: 13 }, (_, i) => at((i * 78) / 12)), role, width: 3 }, { k: 'arrow3', from: at(74), to: at(90), role, ...(label ? { label } : {}) }];
};
P.push(defineProbe<{ u: number; lon: number; k: number }, V3>({
  id: 'contact.gauss-map/cross-normal', concept: 'contact.gauss-map', pattern: 'place-point', prompt: 'Place the tip of the unit normal n.', difficulty: 3,
  generate: (r) => ({ u: r.pick([0, 20, 35]), lon: r.pick([-10, -30, -50]), k: r.int(0, CN_PAIRS.length - 1) }),
  scene: (i) => {
    const { c, cu, cv } = cnParts(i);
    return scene3([
      { k: 'sphere3', c: [0, 0, 0], r: CN_R, role: 'fixed', opacity: 0.22 }, ...sphereLines(CN_R, [0, 30, 60], [0, -30, -60, -90]),
      { k: 'point3', at: c, role: 'accent', size: 0.05 },
      { k: 'arrow3', from: c, to: add3(c, mul3(cu, 0.75)), role: 'accent', label: 'c_u' }, { k: 'arrow3', from: c, to: add3(c, mul3(cv, 0.75)), role: 'given', label: 'c_v' },
      { k: 'text3', at: [0, 0, 2.3], text: 'n = c_u × c_v', role: 'given', size: 16 }, { k: 'text3', at: [0, 0, 1.95], text: 'scaled to length 1', role: 'given', size: 13 },
    ], CN_VIEW);
  },
  widget: () => ({ k: 'point3', start: [0, 0, -2.1], snap: 0.05 }),
  truth: (i) => { const { c, nn } = cnParts(i); const t = add3(c, nn); return [cl(t[0]), cl(t[1]), cl(t[2])]; },
  tolerance: 0.3,
  reveal: (i) => { const { c, cu, cv, nn, out } = cnParts(i); return [...cnCurl(c, cu, cv, 'truth'), { k: 'arrow3', from: c, to: add3(c, nn), role: 'truth', label: out ? 'n: outward' : 'n: inward' }]; },
  hints: (i) => {
    const { c, cu, cv, nn } = cnParts(i);
    return [
      [ring3(c, 0.2)],
      [{ k: 'axis3', point: c, dir: nn, length: 3.2, role: 'hint' }, note3(add3(c, [0, 0, 0.55]), '⟂ to both')],
      [...cnCurl(c, cu, cv, 'hint', 'curl c_u → c_v')],
      [nudge3(c, add3(c, mul3(nn, 0.5)), 'thumb')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const { c, nn } = cnParts(i); return Math.hypot(...(sub3(p, sub3(c, nn)) as [number, number, number])) < 0.3; }, hint: (i) => [note3(add3(cnParts(i).c, [0, 0, 0.7]), 'order matters: c_u then c_v')] },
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
      { k: 'path3', pts: Array.from({ length: 9 }, (_, i) => ballPt(R, u, -v - (i * 22) / 8)), role: 'accent', width: 3 }, { k: 'arrow3', from: ballPt(R, u, -v - 18), to: vv, role: 'accent', label: 'v grows west' },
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
  id: 'contact.gauss-frame/meridian-walk', concept: 'contact.gauss-frame', pattern: 'set-angle', prompt: 'Aim the frame’s axis at the new point.', promptFor: ({ ax }) => `Aim the frame’s ${ax} at the new point.`, difficulty: 2,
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

// Handedness: the Gauss frame is (c_u/|c_u|, c_v/|c_v|, outward n). It is a right-handed frame only when
// c_u × c_v points outward, so the chart's v must run the right way round.
const HD_U = 20, HD_LON = 25; // the dot faces the viewer: n points out of the page
const HD_PAIRS: [TDir, TDir][] = [['N', 'W'], ['N', 'E'], ['S', 'E'], ['S', 'W']];
const hdOk = (k: number) => { const [a, b] = HD_PAIRS[k]!; return dot3(cross(tanDir(HD_U, HD_LON, a), tanDir(HD_U, HD_LON, b)), ballPt(1, HD_U, HD_LON)) > 0; };
const hdEls = (j: Pj, k: number | null, role: Role, L = 0.5): El2[] => {
  const c = ballPt(1, HD_U, HD_LON), p = pp(j, c);
  const out: El2[] = [circ(p, 0.16, 'z'), pt(p, 'z', undefined, 5), txt(addP(p, [-0.32, -0.32]), 'n', 'z', 15)];
  if (k !== null) { const [a, b] = HD_PAIRS[k]!; out.push(arr(p, pp(j, add3(c, mul3(tanDir(HD_U, HD_LON, a), L))), role, 'c_u', 2.5), arr(p, pp(j, add3(c, mul3(tanDir(HD_U, HD_LON, b), L))), role, 'c_v', 2.5)); }
  return out;
};
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'contact.gauss-frame/handedness', concept: 'contact.gauss-frame', pattern: 'pick-picture', prompt: 'Pick every chart giving a right-handed Gauss frame.', difficulty: 3,
  generate: (r) => { const ok = r.shuffle([0, 2]), bad = r.shuffle([1, 3]), a = r.int(1, 2); return { ks: r.shuffle([...ok.slice(0, a), ...bad.slice(0, a === 2 ? 1 : 2)]) }; },
  scene: () => {
    const j = PJ([2.6, -0.3], 2.2), c = ballPt(1, HD_U, HD_LON), p = pp(j, c);
    return scene2([-6.6, -3.0, 6.6, 3.2], ...globe(j, 1, [-30, 0, 30, 60], [5, 35, 65, 95, 125], 'fixed', 40), ...hdEls(j, null, 'given', 0.45),
      ...(['N', 'E'] as TDir[]).map((d) => arr(p, pp(j, add3(c, mul3(tanDir(HD_U, HD_LON, d), 0.35))), 'fixed', d === 'N' ? 'north' : 'east', 1.8)),
      txt([-4.2, 2.6], 'x = c_u / |c_u|', 'given', 16), txt([-4.2, 2.0], 'y = c_v / |c_v|', 'given', 16), txt([-4.2, 1.4], 'z = n, outward', 'given', 16), txt([5.4, 2.7], '⊙ n: toward you', 'z', 14),
      txt([-4.2, 0.4], 'right-handed?', 'accent', 20));
  },
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => { const j = PJ([0, 0.0], 1.25); return card([-1.8, -1.6, 1.8, 1.6], ...globe(j, 1, [0], [35, 125], 'fixed', 24), ...hdEls(j, k, 'accent', 0.55)); }) }),
  truth: ({ ks }) => ks.map((k, i) => (hdOk(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => {
    const j = PJ([2.6, -0.3], 2.2), c = ballPt(1, HD_U, HD_LON), p = pp(j, c);
    return [arr(p, pp(j, add3(c, mul3(tanDir(HD_U, HD_LON, 'N'), 0.6))), 'truth', 'x', 3), arr(p, pp(j, add3(c, mul3(tanDir(HD_U, HD_LON, 'W'), 0.6))), 'truth', 'y', 3),
      ...ks.map((k, i): El2 => txt([-5.4 + i * 1.6, -2.5], `${i + 1}: ${hdOk(k) ? 'yes' : 'no'}`, hdOk(k) ? 'truth' : 'fixed', 15))];
  },
  hints: () => {
    const j = PJ([2.6, -0.3], 2.2), c = ballPt(1, HD_U, HD_LON), p = pp(j, c);
    return [
      [ring(p, 0.4)],
      [note([-4.2, -0.4], 'need x × y = z', 15)],
      [note([-4.2, -1.0], 'curl x into y', 15)],
      [arr(p, pp(j, add3(c, mul3(tanDir(HD_U, HD_LON, 'N'), 0.6))), 'hint', 'x', 2.5), note([-4.2, -1.6], 'north: y west', 15)],
    ];
  },
  misconceptions: [
    { test: (pk, { ks }) => pk.some((i) => !hdOk(ks[i]!)), hint: () => [note([0, 2.9], 'that thumb points inward', 15)] },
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
// K = M⁻ᵀ II M⁻¹: the normal's turn per unit DISTANCE, not per chart step. A ball gives 1/ρ at every latitude.
type PdKind = 'lat' | 'mer' | 'around' | 'along';
const PD_CYL = PJ([2.2, -2.0], 1.15);
const pdTurn = (kind: PdKind, u: number, d: number) => (kind === 'lat' ? Math.cos(u * D) * d : kind === 'along' ? 0 : d);
const pdDist = (kind: PdKind, R: number, u: number, d: number) => (kind === 'lat' ? R * Math.cos(u * D) * d : R * d);
/** The step (start → end, 3D in the picture's own units) and the projection for each case. */
function pdStep(kind: PdKind, u: number, d: number): { j: Pj; f: (t: number) => V3; n: (p: V3) => V3; axis: V3 } {
  if (kind === 'lat') return { j: GJ, f: (t) => ballPt(1, u, 20 - (t * d) / D), n: (p) => p, axis: [0, 0, Math.sin(u * D)] };
  if (kind === 'mer') return { j: GJ, f: (t) => ballPt(1, u + (t * d) / D, 20), n: (p) => p, axis: [0, 0, 0] };
  const z0 = 1.0, a0 = 0;
  if (kind === 'around') return { j: PD_CYL, f: (t) => [Math.cos(a0 + t * d), Math.sin(a0 + t * d), z0], n: (p) => [p[0], p[1], 0], axis: [0, 0, z0] };
  return { j: PD_CYL, f: (t) => [Math.cos(a0), Math.sin(a0), z0 + t * d], n: (p) => [p[0], p[1], 0], axis: [0, 0, z0] };
}
P.push(defineProbe<{ kind: PdKind; R: number; u: number; d: number }, number>({
  id: 'contact.curvature-form/per-distance', concept: 'contact.curvature-form', pattern: 'set-value', prompt: 'Set this entry of K.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const kind = r.pick(['lat', 'lat', 'mer', 'around', 'along'] as const), R = r.pick([0.5, 1, 2, 4]), u = kind === 'lat' ? r.pick([0, 45, 60]) : kind === 'mer' ? r.pick([0, 30]) : 0, d = r.pick([0.4, 0.5, 0.8]);
      const perStep = pdTurn(kind, u, d) / d;
      if (kind !== 'along' && Math.abs(perStep - 1 / R) < 0.1) continue; // per step and per distance must differ
      return { kind, R, u, d };
    }
  },
  scene: ({ kind, R, u, d }) => {
    const { j, f, n: nrm } = pdStep(kind, u, d), ball = kind === 'lat' || kind === 'mer', p0 = f(0), p1 = f(1), L = ball ? 0.32 : 0.55;
    const sv = kind === 'lat' || kind === 'along' ? 'v' : 'u', ent = sv === 'u' ? '₁₁' : '₂₂';
    return scene2([-7, -3.2, 7, 3.4],
      ...(ball ? globe(GJ, 1, [-60, -30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 40) : cylinder(PD_CYL, 1, 0, 2.8, 'given', { us: [0], vs: [1.0] })),
      ...curve3(j, f, 0, 1, 16, 'accent', undefined, 4), pt(pp(j, p0), 'accent', undefined, 6), pt(pp(j, p1), 'accent', undefined, 6),
      arr(pp(j, p0), pp(j, add3(p0, mul3(nrm(p0), L))), 'given', 'n'), arr(pp(j, p1), pp(j, add3(p1, mul3(nrm(p1), L))), 'given', 'n'),
      txt([-5, 2.7], ball ? `ball ρ = ${n(R)}` : `cylinder R = ${n(R)}`, 'given', 18),
      txt([-5, 2.05], kind === 'lat' ? `latitude ${u}°, west` : kind === 'mer' ? `from ${u}°, north` : kind === 'around' ? 'u: around' : 'v: along', 'given', 15),
      txt([-5, 1.4], `step d${sv} = ${n(d)}`, 'accent', 18), txt([-5, 0.75], `n turns ${n(cl(pdTurn(kind, u, d)))} rad`, 'accent', 16),
      txt([-5, -0.2], `K${ent} = ?`, 'accent', 22));
  },
  widget: () => ({ k: 'value', min: 0, max: 2.2, step: 0.05, start: 1.5, display: 'slider' }),
  truth: ({ kind, R }) => cl(kind === 'along' ? 0 : 1 / R),
  tolerance: 0.03,
  reveal: ({ kind, R, u, d }) => {
    const { j, axis, f } = pdStep(kind, u, d), dist = cl(pdDist(kind, R, u, d)), turn = cl(pdTurn(kind, u, d));
    return [...(kind === 'along' ? [] : [seg(pp(j, axis), pp(j, f(0)), 'truth', 2.5)]),
      truthText([-5, -1.0], kind === 'along' ? 'turn 0: K = 0' : `${n(turn)} ÷ ${n(dist)} = ${n(cl(turn / dist))}`, 19)];
  },
  hints: ({ kind, R, u, d }) => {
    const { j, axis, f } = pdStep(kind, u, d), ball = kind === 'lat' || kind === 'mer';
    const lbl = kind === 'lat' ? 'radius ρ cos u' : ball ? 'radius ρ' : 'radius R';
    const a = pp(j, axis), b = pp(j, f(0)), mid = mulP(addP(a, b), 0.5);
    return [
      [box([-5, 0.75], 3.8, 0.55)],
      [note([-5, -1.0], 'K: turn per distance', 15)],
      [kind === 'along' ? note([-5, -1.6], 'straight: n never turns', 14) : seg(a, b, 'hint', 2.5), ...(kind === 'along' ? [] : [note(addP(mid, [0, 0.38]), lbl, 13)])],
      [note([-5, -2.2], `distance = ${n(cl(pdDist(kind, R, u, d)))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { kind, u, d, R }) => kind !== 'along' && Math.abs(p - pdTurn(kind, u, d) / d) < 0.03 && Math.abs(pdTurn(kind, u, d) / d - 1 / R) > 0.05, hint: () => [note([2, -2.9], 'per distance, not per step', 15)] },
    { test: (p, { kind, R }) => kind !== 'along' && R !== 1 && Math.abs(p - R) < 0.03, hint: () => [note([2, -2.9], 'K is 1/R, not R', 15)] },
    { test: (p, { kind }) => kind === 'along' && p > 0.1, hint: () => [note([2, -2.9], 'n does not tilt along', 15)] },
  ],
}));

const CB_POOL = [0.25, 0.5, 0.8, 1.25, 2, 4, 5];
type CbAsk = 'big' | 'small' | 'val';
P.push(defineProbe<{ radii: number[]; ask: CbAsk; k: number }, number>({
  id: 'contact.curvature-form/compare-balls', concept: 'contact.curvature-form', pattern: 'pick-picture', prompt: 'Which ball has this K?', difficulty: 1,
  generate: (r) => {
    const ask = r.pick(['big', 'small', 'val', 'val'] as const);
    if (ask !== 'val') return { radii: r.shuffle([...CB_POOL]).slice(0, 4), ask, k: 0 };
    const rt = r.pick([0.25, 0.5, 0.8, 1.25, 2, 4]), trap = cl(1 / rt), rest = r.shuffle(CB_POOL.filter((x) => x !== rt && x !== trap)).slice(0, 2);
    return { radii: r.shuffle([rt, trap, ...rest]), ask, k: trap };
  },
  scene: ({ ask, k }) => scene2([-6, -2.4, 6, 2.6], txt([0, 1.2], ask === 'big' ? 'largest K' : ask === 'small' ? 'smallest K' : `K = ${n(k)} I`, 'accent', 30),
    txt([0, -0.2], 'K = I / ρ', 'given', 22), txt([0, -1.3], 'drawn to scale', 'given', 15)),
  widget: ({ radii }) => {
    const s = 1.25 / Math.max(...radii);
    return { k: 'choice', options: radii.map((rr) => card([-2.2, -1.6, 2.2, 1.8], circ([0, -1.4 + rr * s], rr * s, 'given', true), seg([-2, -1.4], [2, -1.4], 'fixed', 1.5), txt([0, 1.45], `ρ = ${n(rr)}`, 'given', 16))) };
  },
  truth: ({ radii, ask, k }) => radii.indexOf(ask === 'big' ? Math.min(...radii) : ask === 'small' ? Math.max(...radii) : cl(1 / k)),
  reveal: ({ radii, ask, k }) => { const rt = ask === 'big' ? Math.min(...radii) : ask === 'small' ? Math.max(...radii) : cl(1 / k); return [truthText([0, -2.0], `ρ = ${n(rt)}: K = ${n(cl(1 / rt))} I`, 18)]; },
  hints: ({ radii, ask, k }) => [
    [box([0, 1.2], 4.2, 0.9)],
    [note([4.2, -0.2], 'K grows as ρ shrinks', 15)],
    [note([-4.2, -0.2], ask === 'big' ? 'tightest curve' : ask === 'small' ? 'flattest curve' : 'ρ = 1 / K', 15)],
    [note([0, 2.2], ask === 'val' ? `1 / ${n(k)} = ${n(cl(1 / k))}` : (() => { const a = Math.min(...radii), b = Math.max(...radii); return `1/${n(a)} = ${n(cl(1 / a))}, 1/${n(b)} = ${n(cl(1 / b))}`; })(), 15)],
  ],
  misconceptions: [
    { test: (p, { radii, ask }) => ask !== 'val' && radii[p] === (ask === 'big' ? Math.max(...radii) : Math.min(...radii)), hint: () => [note([0, -2.0], 'K is 1/ρ: inverse', 15)] },
    { test: (p, { radii, ask, k }) => ask === 'val' && radii[p] === k, hint: () => [note([0, -2.0], 'K = 1/ρ, not ρ', 15)] },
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
      ...arc3(GJ, [0, 0, Math.sin(u * D)], Math.cos(u * D) * 1.12, 85, 55, 'accent', 'v grows'),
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
    [note([5, 1.9], 'v steps swing', 15)],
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
      arr(p, pp(GJ, add3(c, mul3(northAt(u, 20), 0.45))), which === 1 ? 'accent' : 'given', 'u'), arr(p, pp(GJ, add3(c, mul3([Math.sin(20 * D), -Math.cos(20 * D), 0], 0.45))), which === 2 ? 'accent' : 'given', 'v'),
      txt([-5, 2.6], `ρ = ${R}`, 'given', 20), txt([-5, 1.9], `latitude ${u}°`, 'given', 17),
      mat([-6.2, 1.1], [['M₁₁', '0'], ['0', 'M₂₂']], 'given', 30), txt([-5, -0.6], `M${which === 1 ? '₁₁' : '₂₂'} = ?`, 'accent', 22));
  },
  widget: () => ({ k: 'value', min: 0, max: 3.5, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, u, which }) => cl(which === 1 ? R : R * Math.cos(u * D)),
  tolerance: 0.03,
  reveal: ({ R, u }) => [mat([-6.2, -1.3], [[R, 0], [0, cl(R * Math.cos(u * D))]], 'truth', 30)],
  hints: ({ which }) => [
    [box([-5, -0.6], 2.6, 0.7)],
    [note([4.8, 2.6], which === 1 ? 'north step stretch' : 'v step stretch', 15)],
    [note([4.8, 1.9], 'M = diag(ρ, ρ cos u)', 15)],
    [note([4.8, 1.2], which === 1 ? 'meridians: full radius' : 'latitude circle radius', 14)],
  ],
  misconceptions: [
    { test: (p, { R, u, which }) => which === 2 && u > 0 && Math.abs(p - R) < 0.03, hint: () => [note([2, -2.9], 'v steps shrink: cos u', 15)] },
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
function torusEls(j: Pj, role: Role = 'given', k = 36, Rm = 1.2, r = 0.5): El2[] {
  const d = camB(j.cam).d;
  const fr = (p: V3) => { const ph = Math.atan2(p[1], p[0]), c: V3 = [Rm * Math.cos(ph), Rm * Math.sin(ph), 0]; return dot3(sub3(p, c), d) >= 0; };
  return [...[0, 60, 120, 180, 240, 300].flatMap((ph) => curve3(j, (t) => torusPt(Rm, r, t, ph), 0, 360, 24, 'fixed', fr, 1.2)),
    ...[0, 90, 180, 270].flatMap((th) => curve3(j, (t) => torusPt(Rm, r, th, t), 0, 360, k, th === 0 || th === 90 ? role : 'fixed', fr, th === 0 ? 2 : 1.3))];
}
// The two bends at a torus point: round the tube (towards the tube's centre) and round the axis (towards
// the axis). Same side: dome-like; opposite sides: saddle-like. Drawn on the cut's right tube and as
// the circle about the axis on the 3D torus.
const TP_C: V2 = [-2.2, 0.2], TP_R = 0.9, TQ_J = PJ([2.6, 0.2], 1.7, { az: 25, el: 35 });
const tpBends = (th: number, role: Role): El2[] => {
  const d = addP(TP_C, mulP(u2(th), TP_R)), up: V2 = [0, 0.14];
  return [pt(d, role, undefined, 6), arr(addP(d, up), addP(addP(d, up), mulP(u2(th), -0.5)), role, 'tube', 2.5), arr(subP(d, up), subP(d, addP(up, [0.5, 0])), role, 'axis', 2.5)];
};
const tpLon = (th: number, role: Role): El2[] => curve3(TQ_J, (t) => torusPt(1.2, 0.5, th, t), 0, 360, 48, role, undefined, 3);
P.push(defineProbe<{ ths: number[]; dome: boolean }, number[]>({
  id: 'contact.other-shape-parameters/torus-points', concept: 'contact.other-shape-parameters', pattern: 'pick-picture', prompt: 'Pick every torus point of this kind.', difficulty: 3,
  generate: (r) => {
    const out = [0, 30, -30, 45], inn = [180, 150, 210, 135], a = r.int(1, 3);
    return { ths: r.shuffle([...r.shuffle(out).slice(0, a), ...r.shuffle(inn).slice(0, 4 - a)]), dome: r() < 0.5 };
  },
  scene: ({ dome }) => scene2([-7, -2.8, 7, 3.2], ...torusEls(TQ_J), txt([-4.6, 2.6], dome ? 'dome-like' : 'saddle-like', 'accent', 24),
    circ([-4.6, 0.2], 0.9, 'given'), circ(TP_C, TP_R, 'given'), seg([-3.4, -1.0], [-3.4, 1.4], 'fixed', 1, true), txt([-3.4, -1.6], 'cut through axis', 'given', 14),
    txt([-3.1, 1.45], 'inner', 'given', 13), txt([-1.2, 1.45], 'outer', 'given', 13)),
  widget: ({ ths }) => ({ k: 'pick', options: ths.map((th) => card([-1.9, -1.3, 1.9, 1.3], circ([-1, 0], 0.7, 'given'), circ([1, 0], 0.7, 'given'), seg([0, -1.2], [0, 1.2], 'fixed', 1, true), pt(addP([1, 0], mulP(u2(th), 0.7)), 'accent', undefined, 8))) }),
  truth: ({ ths, dome }) => ths.map((th, i) => ((Math.cos(th * D) > 0) === dome ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ths, dome }) => [...tpBends(0, 'truth'), ...tpBends(180, 'truth'), ...tpLon(0, 'truth'), ...tpLon(180, 'truth'),
    ...ths.map((th, i): El2 => txt([-5.4 + i * 1.8, -2.4], `${i + 1}: ${(Math.cos(th * D) > 0) === dome ? 'yes' : 'no'}`, (Math.cos(th * D) > 0) === dome ? 'truth' : 'fixed', 15))],
  hints: () => [
    [ring([-1.3, 0.2], 0.35), ring([-3.1, 0.2], 0.35)],
    [note([-4.6, 1.9], 'compare both bends', 15)],
    [...tpBends(0, 'hint'), ...tpLon(0, 'hint'), note([5.4, 2.7], 'outer: same side', 14)],
    [...tpBends(180, 'hint'), ...tpLon(180, 'hint'), note([5.4, 2.2], 'inner: opposite sides', 14)],
  ],
  misconceptions: [
    { test: (p, { ths, dome }) => p.some((i) => (Math.cos(ths[i]! * D) > 0) !== dome), hint: ({ dome }) => [note([0, 2.9], dome ? 'inner rim: saddle' : 'outer rim: dome', 15)] },
  ],
}));

P.push(defineProbe<{ k: number }, number[]>({
  id: 'contact.other-shape-parameters/paraboloid-sketch', concept: 'contact.other-shape-parameters', pattern: 'sketch-curve', prompt: 'Sketch the curvature walking out from the tip.', difficulty: 3,
  generate: (r) => ({ k: r.pick([0.5, 1]) }),
  scene: ({ k }) => scene2([-6.4, -0.9, 6.4, 3.6],
    poly(Array.from({ length: 31 }, (_, i) => { const x = -1.6 + (i * 3.2) / 30; return [-3.4 + x, -0.3 + k * x * x] as V2; }), 'given', false, 3),
    pt([-3.4, -0.3], 'accent', 'tip', 7), arr([-3.3, -0.55], [-2.0, -0.55], 'accent', 'r'), txt([-3.4, 3.2], `z = ${k === 1 ? '' : n(k)}r²`, 'given', 18),
    ...plotAxes(0.5, 5.5, 0, 2.4, 'r', 'κ along r', [[0.5, '0'], [1.75, '0.5'], [3, '1'], [4.25, '1.5'], [5.5, '2']], [[1, '1'], [2, '2']])),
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

// ── the torus in its (θ, φ) chart: θ around the tube (0 = outer rim, 90° = top), φ around the axis.
// M = diag(r, R + r cos θ), K = diag(1/r, cos θ / (R + r cos θ)), T = (0, −sin θ / (R + r cos θ)).
const TC_AX = -3.6, TC_Y = -0.4, TC_K = 0.85;
/** Cut through the axis: the two tube circles, the axis, R and r, and the dot at θ on the right tube. */
function torusCut(R: number, r: number, th: number | null, labels = true): El2[] {
  const cR: V2 = [TC_AX + R * TC_K, TC_Y], cL: V2 = [TC_AX - R * TC_K, TC_Y], dot = addP(cR, mulP(u2(th ?? 0), r * TC_K));
  return [
    seg([TC_AX, TC_Y - 2.2], [TC_AX, TC_Y + 2.4], 'fixed', 1.2, true), txt([TC_AX, TC_Y + 2.7], 'axis', 'fixed', 13),
    circ(cL, r * TC_K, 'given', true), circ(cR, r * TC_K, 'given', true), pt(cR, 'given', undefined, 3),
    ...(labels ? [seg([TC_AX, TC_Y - 1.5], [cR[0], TC_Y - 1.5], 'given', 1.2), txt([(TC_AX + cR[0]) / 2, TC_Y - 1.8], `R = ${n(R)}`, 'given', 14),
      seg(cR, addP(cR, mulP(u2(-60), r * TC_K)), 'given', 1.2), txt(addP(cR, mulP(u2(-60), r * TC_K + 0.35)), `r = ${n(r)}`, 'given', 14),
      ...(th === null ? [] : [arcE(cR, 0.3, Math.min(0, th), Math.max(0, th), 'accent'), seg(cR, dot, 'accent', 1.2, true)])] : []),
    ...(th === null ? [] : [pt(dot, 'accent', undefined, 7), txt(addP(dot, mulP(u2(th), 0.5)), `θ = ${n(th)}°`, 'accent', 14)]),
  ];
}
const tcDot = (R: number, r: number, th: number): V2 => addP([TC_AX + R * TC_K, TC_Y], mulP(u2(th), r * TC_K));
const TOR_PH = 25;
const torJ = (R: number, r: number) => PJ([3.6, 0.0], 2.4 / (R + r), { az: 25, el: 30 });
/** The 3D torus with the dot at θ (φ = 25°, facing the viewer). */
const torus3 = (R: number, r: number, th: number): El2[] => { const j = torJ(R, r); return [...torusEls(j, 'given', 36, R, r), pt(pp(j, torusPt(R, r, th, TOR_PH)), 'accent', undefined, 7)]; };
const torFront = (R: number, r: number) => { const j = torJ(R, r), d = camB(j.cam).d; return (p: V3) => { const ph = Math.atan2(p[1], p[0]), c: V3 = [R * Math.cos(ph), R * Math.sin(ph), 0]; return dot3(sub3(p, c), d) >= 0 || Math.cos(ph - TOR_PH * D) > 0.3; }; };
/** A horizontal circle of radius rad about the axis at the dot's height (the longitude circle when rad = R + r cos θ). */
const torLon = (R: number, r: number, th: number, rad: number, role: Role, width = 2.5): El2[] =>
  curve3(torJ(R, r), (t) => [rad * Math.cos(t * D), rad * Math.sin(t * D), r * Math.sin(th * D)], 0, 360, 48, role, torFront(R, r), width);
const TOR_THS = [0, 60, 90, 120, 180, -60, -120];
P.push(defineProbe<{ R: number; r: number; th: number }, number>({
  id: 'contact.other-shape-parameters/torus-metric', concept: 'contact.other-shape-parameters', pattern: 'set-value', prompt: 'Set the longitude stretch at the dot.', difficulty: 2,
  generate: (r) => ({ R: r.pick([1.5, 2]), r: r.pick([0.5, 1]), th: r.pick(TOR_THS) }),
  scene: ({ R, r, th }) => scene2([-7, -3.0, 7, 3.4], ...torusCut(R, r, th), ...torus3(R, r, th),
    txt([3.6, 3.0], 'M = diag(r, M₂₂)', 'given', 16), txt([3.6, -2.5], 'M₂₂ = ?', 'accent', 20), txt([-3.6, -2.75], 'cut through axis', 'given', 13)),
  widget: () => ({ k: 'value', min: 0, max: 3.5, step: 0.05, start: 0, display: 'slider' }),
  live: ({ R, r, th }, p) => (p < 0.05 ? [] : torLon(R, r, th, p, 'pred', 2)),
  truth: ({ R, r, th }) => cl(R + r * Math.cos(th * D)),
  tolerance: 0.03,
  reveal: ({ R, r, th }) => { const y = tcDot(R, r, th)[1]; return [...torLon(R, r, th, R + r * Math.cos(th * D), 'truth', 3), seg([TC_AX, y], tcDot(R, r, th), 'truth', 3), truthText([TC_AX + 1.2, y + 0.45 * (th < 0 ? -1 : 1) + (th === 0 || th === 180 ? 0.3 : 0)], `${n(cl(R + r * Math.cos(th * D)))}`, 18)]; },
  hints: ({ R, r, th }) => {
    const d = tcDot(R, r, th), c: V2 = [TC_AX + R * TC_K, TC_Y];
    return [
      [ring(d, 0.35)],
      [note([-3.6, 3.05], 'φ circles the axis', 15)],
      [seg([TC_AX, d[1]], d, 'hint', 2.5, true), note([0.4, 2.4], 'radius = M₂₂', 15)],
      [seg(c, [d[0], c[1]], 'hint', 3), note([0.4, 1.8], `${n(R)} + ${n(r)} cos ${n(th)}°`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { R, th }) => Math.abs(Math.cos(th * D)) > 0.1 && Math.abs(p - R) < 0.03, hint: () => [note([0.4, -2.75], 'add r cos θ', 15)] },
    { test: (p, { R, r, th }) => th !== 0 && Math.abs(p - (R + r)) < 0.03, hint: () => [note([0.4, -2.75], 'cos θ shrinks it', 15)] },
    { test: (p, { r }) => Math.abs(p - r) < 0.03, hint: () => [note([0.4, -2.75], 'φ goes round the axis', 15)] },
  ],
}));

const torK = (R: number, r: number, th: number, k: number): number[][] => {
  const a = cl(1 / r), b = cl(Math.cos(th * D) / (R + r * Math.cos(th * D)));
  switch (k) { case 0: return [[a, 0], [0, b]]; case 1: return [[b, 0], [0, a]]; case 2: return [[a, 0], [0, cl(-b)]]; default: return [[r, 0], [0, cl(R + r * Math.cos(th * D))]]; }
};
P.push(defineProbe<{ R: number; r: number; th: number; order: number[] }, number>({
  id: 'contact.other-shape-parameters/torus-k', concept: 'contact.other-shape-parameters', pattern: 'pick-picture', prompt: 'Which matrix is K at the dot?', difficulty: 3,
  generate: (r) => ({ R: r.pick([1.5, 2, 3]), r: r.pick([0.5, 1]), th: r.pick([0, 60, 120, 180, -60, -120]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ R, r, th }) => scene2([-7, -3.0, 7, 3.4], ...torusCut(R, r, th), ...torus3(R, r, th),
    txt([3.6, 3.0], 'K = ? (n outward)', 'accent', 17), txt([-3.6, -2.75], 'cut through axis', 'given', 13)),
  widget: ({ R, r, th, order }) => ({ k: 'choice', options: order.map((k) => card([-1.6, -1.1, 1.6, 1.1], mat([-1.05, 0.65], torK(R, r, th, k), 'given', 34))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ R, r, th }) => [mat([2.1, -1.4], torK(R, r, th, 0), 'truth', 32), ...torLon(R, r, th, R + r * Math.cos(th * D), 'truth', 2.5)],
  hints: ({ R, r, th }) => {
    const d = tcDot(R, r, th);
    return [
      [ring(d, 0.35)],
      [circ([TC_AX + R * TC_K, TC_Y], r * TC_K, 'hint'), note([0.4, 2.4], 'round the tube: 1/r', 15)],
      [seg([TC_AX, d[1]], d, 'hint', 2.5, true), note([0.4, 1.8], 'φ step: n turns cos θ', 14)],
      [note([0.4, 1.2], `÷ (${n(R)} + ${n(r)} cos θ)`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([0.4, -2.75], 'first entry: round the tube', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: ({ th }) => [note([0.4, -2.75], Math.cos(th * D) > 0 ? 'outer side: dome, positive' : 'inner side: saddle, negative', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0.4, -2.75], 'that is M, not K', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; r: number }, number[]>({
  id: 'contact.other-shape-parameters/torus-torsion', concept: 'contact.other-shape-parameters', pattern: 'sketch-curve', prompt: 'Sketch the torsion entry around the tube.', difficulty: 4,
  generate: (r) => { for (;;) { const R = r.pick([1, 1.5, 2]), rr = r.pick([0.5, 1]); if (rr < R) return { R, r: rr }; } },
  scene: ({ R, r }) => scene2([-7, -3.0, 7, 3.4], ...torusCut(R, r, null), ...curl([TC_AX + R * TC_K, TC_Y], r * TC_K + 0.25, -60, 80, 'accent', 'θ'),
    txt([-3.6, -2.75], 'T = (0, T₂)', 'accent', 16), txt([-3.6, 2.95], 'x: θ grows', 'given', 14),
    ...plotAxes(0.5, 5.5, -2.4, 2.4, 'θ', 'T₂', [[0.5, '−90°'], [3, '0°'], [5.5, '90°']], [[-2, '−1'], [-1, '−0.5'], [1, '0.5'], [2, '1']], 3)),
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 25, yMin: -2.4, yMax: 2.4 }),
  truth: ({ R, r }) => samples((x) => { const th = ((x - 3) / 2.5) * 90 * D; return 2 * (-Math.sin(th) / (R + r * Math.cos(th))); }, 0.5, 5.5, 25),
  reveal: ({ R, r }) => [graph((x) => { const th = ((x - 3) / 2.5) * 90 * D; return 2 * (-Math.sin(th) / (R + r * Math.cos(th))); }, 0.5, 5.5, 'truth', 40, false, 3), truthText([4.6, 2.9], '−sin θ / (R + r cos θ)', 14)],
  hints: ({ R }) => [
    [ring([3, 0], 0.3), note([3.9, -0.5], 'outer rim', 13)],
    [note([4.6, 2.9], 'like the ball', 15)],
    [mark([5.5, -2 / R], `top: −1/${n(R)}`), mark([0.5, 2 / R], `bottom: 1/${n(R)}`)],
    [note([4.6, 2.3], '−sin θ ÷ axis distance', 14)],
  ],
  misconceptions: [
    { test: (p) => p[24]! > p[0]!, hint: () => [note([3, -2.75], 'north half: T₂ < 0', 15)] },
    { test: (p) => Math.abs(p[12]!) > 0.6, hint: () => [note([3, -2.75], 'outer rim: no swing', 15)] },
  ],
}));

// ── an ellipsoid with semi-axes a (along the normal), b (along x), c (along y), touching at the tip of a.
/** One cut through the tip: an ellipse with half-width w (b or c) and half-height a, tip at `tip`, scale k. */
const ellCut = (tip: V2, w: number, a: number, k: number, role: Role = 'given'): El2 =>
  poly(Array.from({ length: 64 }, (_, i) => addP(tip, [w * k * Math.cos((i * 2 * PI) / 64), a * k + a * k * Math.sin((i * 2 * PI) / 64)])), role, true, 2, true);
const ellK = (a: number, b: number, c: number, k: number): number[][] => {
  switch (k) { case 0: return [[cl(a / (b * b)), 0], [0, cl(a / (c * c))]]; case 1: return [[cl((b * b) / a), 0], [0, cl((c * c) / a)]]; case 2: return [[cl(a / (c * c)), 0], [0, cl(a / (b * b))]]; default: return [[cl(1 / b), 0], [0, cl(1 / c)]]; }
};
const EK_XT: V2 = [-4.4, -2.0], EK_YT: V2 = [0.2, -2.0], EK_K = 0.7;
P.push(defineProbe<{ a: number; b: number; c: number; order: number[] }, number>({
  id: 'contact.other-shape-parameters/ellipsoid-tip-k', concept: 'contact.other-shape-parameters', pattern: 'pick-picture', prompt: 'Which matrix is K at the tip?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.pick([1, 2]), b = r.pick([1, 1.5, 2]), c = r.pick([1, 1.5, 2]);
      const ms = [0, 1, 2, 3].map((k) => JSON.stringify(ellK(a, b, c, k)));
      if (b !== c && new Set(ms).size === 4) return { a, b, c, order: r.shuffle([0, 1, 2, 3]) };
    }
  },
  scene: ({ a, b, c }) => scene2([-7, -2.8, 7, 3.4],
    seg([EK_XT[0] - 2.2, EK_XT[1]], [EK_XT[0] + 2.2, EK_XT[1]], 'fixed', 2), ellCut(EK_XT, b, a, EK_K), pt(EK_XT, 'accent', undefined, 7), txt([EK_XT[0], EK_XT[1] - 0.45], 'x–z cut', 'given', 14),
    seg(EK_XT, [EK_XT[0] + b * EK_K, EK_XT[1] + a * EK_K], 'fixed', 1, true), seg([EK_XT[0], EK_XT[1] + a * EK_K], [EK_XT[0] + b * EK_K, EK_XT[1] + a * EK_K], 'given', 1.5), txt([EK_XT[0] + (b * EK_K) / 2, EK_XT[1] + a * EK_K + 0.3], `b = ${n(b)}`, 'given', 14),
    seg([EK_YT[0] - 2.2, EK_YT[1]], [EK_YT[0] + 2.2, EK_YT[1]], 'fixed', 2), ellCut(EK_YT, c, a, EK_K), pt(EK_YT, 'accent', undefined, 7), txt([EK_YT[0], EK_YT[1] - 0.45], 'y–z cut', 'given', 14),
    seg([EK_YT[0] + c * EK_K, EK_YT[1] + a * EK_K], [EK_YT[0], EK_YT[1] + a * EK_K], 'given', 1.5), txt([EK_YT[0] + (c * EK_K) / 2, EK_YT[1] + a * EK_K + 0.3], `c = ${n(c)}`, 'given', 14),
    seg([EK_YT[0], EK_YT[1]], [EK_YT[0], EK_YT[1] + a * EK_K], 'given', 1.5), txt([EK_YT[0] - 0.55, EK_YT[1] + (a * EK_K) / 2], `a = ${n(a)}`, 'given', 14),
    txt([4.8, 2.6], 'touches at tip', 'given', 15), txt([4.8, 1.9], 'K = ?', 'accent', 22)),
  widget: ({ a, b, c, order }) => ({ k: 'choice', options: order.map((k) => card([-1.6, -1.1, 1.6, 1.1], mat([-1.05, 0.65], ellK(a, b, c, k), 'given', 34))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ a, b, c }) => [circ([EK_XT[0], EK_XT[1] + ((b * b) / a) * EK_K], ((b * b) / a) * EK_K, 'truth'), circ([EK_YT[0], EK_YT[1] + ((c * c) / a) * EK_K], ((c * c) / a) * EK_K, 'truth'), mat([3.6, 0.9], ellK(a, b, c, 0), 'truth', 32)],
  hints: ({ a, b, c }) => [
    [ring(EK_XT, 0.35), ring(EK_YT, 0.35)],
    [note([4.8, 1.2], 'K = 1 / radius', 15)],
    [circ([EK_XT[0], EK_XT[1] + ((b * b) / a) * EK_K], ((b * b) / a) * EK_K, 'hint', false, true), circ([EK_YT[0], EK_YT[1] + ((c * c) / a) * EK_K], ((c * c) / a) * EK_K, 'hint', false, true)],
    [note([4.8, 0.5], 'tip radius b²/a', 15), note([4.8, -0.1], `${n(b)}²/${n(a)} = ${n(cl((b * b) / a))}`, 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([4.8, -1.0], 'K is 1/radius', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([4.8, -1.0], 'x goes with b', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([4.8, -1.0], 'tip radius is b²/a', 15)] },
  ],
}));

// The paraboloid z = a x² + b y² at its tip: each cut is a parabola whose bend there is z'' = 2a (or 2b), so K = diag(2a, 2b).
const pbK = (a: number, b: number, k: number): string[][] => {
  const m = k === 0 ? [[2 * a, 0], [0, 2 * b]] : k === 1 ? [[a, 0], [0, b]] : k === 2 ? [[2 * b, 0], [0, 2 * a]] : [[1 / (2 * a), 0], [0, 1 / (2 * b)]];
  return m.map((row) => row.map((x) => n(x)));
};
const pbCut = (tip: V2, a: number, role: Role = 'given'): El2 => {
  const w = Math.min(2.2, Math.sqrt((4.4 * EK_K) / a));
  return poly(Array.from({ length: 41 }, (_, i) => { const x = -w + (2 * w * i) / 40; return addP(tip, [x, (a * x * x) / EK_K]); }), role, false, 2.5);
};
P.push(defineProbe<{ a: number; b: number; order: number[] }, number>({
  id: 'contact.other-shape-parameters/paraboloid-tip-k', concept: 'contact.other-shape-parameters', pattern: 'pick-picture', prompt: 'Which matrix is K at the tip?', difficulty: 3,
  generate: (r) => { const [a, b] = r.shuffle([0.25, 0.5, 1, 1.5]).slice(0, 2) as [number, number]; return { a, b, order: r.shuffle([0, 1, 2, 3]) }; },
  scene: ({ a, b }) => scene2([-7, -2.8, 7, 3.4],
    pbCut(EK_XT, a), pt(EK_XT, 'accent', undefined, 7), txt([EK_XT[0], EK_XT[1] - 0.45], 'x–z cut', 'given', 14), seg([EK_XT[0] - 2.2, EK_XT[1]], [EK_XT[0] + 2.2, EK_XT[1]], 'fixed', 1),
    pbCut(EK_YT, b), pt(EK_YT, 'accent', undefined, 7), txt([EK_YT[0], EK_YT[1] - 0.45], 'y–z cut', 'given', 14), seg([EK_YT[0] - 2.2, EK_YT[1]], [EK_YT[0] + 2.2, EK_YT[1]], 'fixed', 1),
    txt([4.8, 2.9], `z = ${n(a)}x² + ${n(b)}y²`, 'given', 16), txt([4.8, 2.2], 'n up at tip', 'given', 14), txt([4.8, 1.5], 'K = ?', 'accent', 22)),
  widget: ({ a, b, order }) => ({ k: 'choice', options: order.map((k) => card([-1.6, -1.1, 1.6, 1.1], mat([-1.05, 0.65], pbK(a, b, k), 'given', 34))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ a, b }) => [circ([EK_XT[0], EK_XT[1] + EK_K / (2 * a)], EK_K / (2 * a), 'truth'), circ([EK_YT[0], EK_YT[1] + EK_K / (2 * b)], EK_K / (2 * b), 'truth'), mat([3.6, 0.6], pbK(a, b, 0), 'truth', 32)],
  hints: ({ a, b }) => [
    [ring(EK_XT, 0.35), ring(EK_YT, 0.35)],
    [note([4.8, 0.8], 'K = 1 / radius', 15)],
    [circ([EK_XT[0], EK_XT[1] + EK_K / (2 * a)], EK_K / (2 * a), 'hint', false, true), circ([EK_YT[0], EK_YT[1] + EK_K / (2 * b)], EK_K / (2 * b), 'hint', false, true)],
    [note([4.8, 0.2], 'bend of ax²: 2a', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([4.8, -0.6], 'the bend of ax² is 2a', 15)] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([4.8, -0.6], 'x goes with a', 15)] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([4.8, -0.6], 'K is 1/radius', 15)] },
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

type MoveCase = 'plane' | 'polar' | 'cylAlong' | 'eq' | 'cylAround' | 'lat45';
const MOVE_ANS: Record<MoveCase, number> = { plane: 0, polar: 2, cylAlong: 0, eq: 1, cylAround: 1, lat45: 3 };
const TURN_TXT = ['no turning', 'tips only', 'spins only', 'tips and spins'];
/** Projection, walk curve (t in 0..1, world point) and the chart's frame (x along the first chart line, z the normal) for each walk. */
const moveJ = (kind: MoveCase): Pj => (kind === 'plane' || kind === 'polar' ? PJ([0, -0.2], 1.6) : kind === 'cylAlong' || kind === 'cylAround' ? PJ([0, -2.0], 1.3) : PJ([0, 0], 2.0));
const moveAt = (kind: MoveCase, t: number): { p: V3; x: V3; z: V3 } => {
  const a = (d: number): V3 => [Math.cos(d * D), Math.sin(d * D), 0];
  switch (kind) {
    case 'plane': return { p: [-1 + 2 * t, -0.5 + 1.3 * t, 0], x: [1, 0, 0], z: [0, 0, 1] };
    case 'polar': { const d = -40 + 140 * t; return { p: mul3(a(d), 1.1), x: a(d), z: [0, 0, 1] }; }
    case 'cylAlong': return { p: [Math.cos(25 * D), Math.sin(25 * D), 0.5 + 2 * t], x: [-Math.sin(25 * D), Math.cos(25 * D), 0], z: a(25) };
    case 'cylAround': { const d = -20 + 100 * t; return { p: add3(a(d), [0, 0, 1.5]), x: [0, 0, 1], z: a(d) }; }
    default: { const la = kind === 'eq' ? 0 : 45, lo = -10 + 100 * t; return { p: ballPt(1, la, lo), x: [-Math.sin(lo * D), Math.cos(lo * D), 0], z: ballPt(1, la, lo) }; }
  }
};
const moveFrame = (kind: MoveCase, t: number, role: Role, labels = true): El2[] => {
  const j = moveJ(kind), { p, x, z } = moveAt(kind, t), L = kind === 'eq' || kind === 'lat45' ? 0.32 : 0.5;
  return [arr(pp(j, p), pp(j, add3(p, mul3(x, L))), role, labels ? 'x' : undefined, 2.4), arr(pp(j, p), pp(j, add3(p, mul3(z, L))), role, labels ? 'z' : undefined, 2.4)];
};
P.push(defineProbe<{ kind: MoveCase; order: number[] }, number>({
  id: 'contact.frame-velocity-on-surface/how-it-turns', concept: 'contact.frame-velocity-on-surface', pattern: 'pick-picture', prompt: 'How does the frame turn on this walk?', difficulty: 3,
  generate: (r) => ({ kind: r.pick(['plane', 'polar', 'cylAlong', 'eq', 'cylAround', 'lat45'] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ kind }) => {
    const j = moveJ(kind);
    let els: El2[] = [];
    if (kind === 'plane') els = [poly([pp(j, [-1.6, -1.6, 0]), pp(j, [1.6, -1.6, 0]), pp(j, [1.6, 1.6, 0]), pp(j, [-1.6, 1.6, 0])], 'given', true, 2, true),
      ...[-0.8, 0, 0.8].flatMap((k) => [seg(pp(j, [k, -1.6, 0]), pp(j, [k, 1.6, 0]), 'fixed', 1), seg(pp(j, [-1.6, k, 0]), pp(j, [1.6, k, 0]), 'fixed', 1)]),
      arr(pp(j, [-1, -0.5, 0]), pp(j, [1, 0.8, 0]), 'accent', 'walk')];
    else if (kind === 'polar') els = [poly([pp(j, [-1.8, -1.8, 0]), pp(j, [1.8, -1.8, 0]), pp(j, [1.8, 1.8, 0]), pp(j, [-1.8, 1.8, 0])], 'given', true, 2, true),
      ...[0.55, 1.65].flatMap((rr) => curve3(j, (t) => [rr * Math.cos(t * D), rr * Math.sin(t * D), 0], 0, 360, 36, 'fixed', undefined, 1)),
      ...[0, 45, 90, 135, 180, 225, 270, 315].map((d) => seg(pp(j, [0, 0, 0]), pp(j, [1.75 * Math.cos(d * D), 1.75 * Math.sin(d * D), 0]), 'fixed', 1)),
      ...arc3(j, [0, 0, 0], 1.1, -40, 100, 'accent', 'walk')];
    else if (kind === 'cylAlong' || kind === 'cylAround') els = [...cylinder(j, 1, 0, 3, 'given'), ...(kind === 'cylAlong' ? [arr(pp(j, moveAt(kind, 0).p), pp(j, moveAt(kind, 1).p), 'accent', 'walk')] : arc3(j, [0, 0, 1.5], 1, -20, 80, 'accent', 'walk'))];
    else { const la = kind === 'eq' ? 0 : 45; els = [...globe(j, 1, [-45, 0, 45], [0, 45, 90, 135], 'fixed', 36), ...curve3(j, (t) => ballPt(1, la, t), -10, 90, 16, 'accent', undefined, 3.5), arr(pp(j, ballPt(1, la, 82)), pp(j, ballPt(1, la, 92)), 'accent', 'walk')]; }
    const name: Record<MoveCase, string> = { plane: 'plane, square chart', polar: 'plane, polar chart', cylAlong: 'along a cylinder', eq: 'ball equator', cylAround: 'around a cylinder', lat45: 'ball, latitude 45°' };
    return scene2([-7, -2.8, 7, 3.2], ...els, ...moveFrame(kind, 0, 'given'), txt([-4.8, 2.6], name[kind], 'given', 17), txt([-4.8, 2.0], 'frame at start', 'given', 14));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(TURN_TXT[k]!, 20)) }),
  truth: ({ kind, order }) => order.indexOf(MOVE_ANS[kind]),
  reveal: ({ kind }) => [...[0.5, 1].flatMap((t) => moveFrame(kind, t, 'truth', t === 1)), truthText([4.6, -2.3], TURN_TXT[MOVE_ANS[kind]]!, 20)],
  hints: ({ kind }) => [
    [box([-4.8, 2.6], 4.4, 0.6)],
    [note([4.6, 2.6], 'tip: z leans over', 15)],
    [note([4.6, 2.0], 'spin: x turns about z', 15)],
    [...moveFrame(kind, 1, 'hint', false), note([4.6, 1.4], kind === 'plane' || kind === 'cylAlong' ? 'path stays straight' : kind === 'polar' ? 'x follows the ray' : kind === 'lat45' ? 'small circle' : kind === 'eq' ? 'great circle' : 'circle round axis', 15)],
  ],
  misconceptions: [
    { test: (p, { kind, order }) => kind === 'lat45' && order[p] === 1, hint: () => [note([0, -2.5], 'off the equator: spins', 15)] },
    { test: (p, { kind, order }) => kind === 'eq' && order[p] === 3, hint: () => [note([0, -2.5], 'great circles: no spin', 15)] },
    { test: (p, { kind, order }) => kind === 'cylAround' && order[p] === 3, hint: () => [note([0, -2.5], 'x stays axial', 15)] },
    { test: (p, { kind, order }) => kind === 'polar' && order[p] === 0, hint: () => [note([0, -2.5], 'chart lines curve', 15)] },
  ],
}));

P.push(defineProbe<{ R: number }, number[]>({
  id: 'contact.frame-velocity-on-surface/cylinder-phases', concept: 'contact.frame-velocity-on-surface', pattern: 'sketch-curve', prompt: 'Sketch the tipping rate in both phases.', difficulty: 3,
  generate: (r) => ({ R: r.pick([0.5, 1, 2]) }),
  scene: ({ R }) => {
    const j = PJ([-3.6, -0.6], 1.0), c0: V3 = [Math.cos(25 * D), Math.sin(25 * D), 0.2], c1: V3 = [Math.cos(25 * D), Math.sin(25 * D), 2.0];
    return scene2([-6.6, -1.0, 6.6, 3.6], ...cylinder(j, 1, 0, 2.6, 'given'), arr(pp(j, c0), pp(j, c1), 'accent', '1'), ...arc3(j, [0, 0, 2.0], 1, 25, 110, 'accent', '2'),
      txt([-3.6, 3.2], `radius ${n(R)}, speed 1`, 'given', 14),
      ...plotAxes(0.5, 5.5, 0, 2.4, 't', 'tip rate', [[0.5, '0'], [3, '1'], [5.5, '2']], [[0.5, '0.5'], [1, '1'], [2, '2']]),
      seg([3, 0], [3, 2.4], 'fixed', 1, true), txt([1.75, 2.6], 'along', 'given', 13), txt([4.25, 2.6], 'around', 'given', 13));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 21, yMin: 0, yMax: 2.4 }),
  truth: ({ R }) => samples((x) => (x < 3 - 1e-9 ? 0 : 1 / R), 0.5, 5.5, 21),
  // The jump sample (x = 3) is free; each phase must sit at its own level (a step one sample late still passes).
  judge: (p, { R }) => {
    const t = samples((x) => (x < 3 - 1e-9 ? 0 : 1 / R), 0.5, 5.5, 21), mean = (a: number[]) => a.reduce((s, v) => s + v, 0) / a.length;
    const idx = t.map((_, i) => i).filter((i) => i !== 10), rms = Math.sqrt(mean(idx.map((i) => (p[i]! - t[i]!) ** 2)));
    const a = mean(p.slice(0, 10)), b = mean(p.slice(11));
    return { ok: a < 0.15 && Math.abs(b - 1 / R) < 0.2 && rms <= 0.25 * Math.max(1, 1 / R), err: rms };
  },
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

// Spin about the normal: ω_z = T M α̇. Walking a latitude at coordinate rate v̇: speed ρ cos u v̇, times tan u / ρ, gives sin u · v̇.
P.push(defineProbe<{ R: number; u: number; w: number }, number>({
  id: 'contact.frame-velocity-on-surface/spin-rate', concept: 'contact.frame-velocity-on-surface', pattern: 'set-value', prompt: 'How fast does the frame spin about n?', difficulty: 3,
  generate: (r) => ({ R: r.pick([1, 2, 3]), u: r.pick([30, 45, 60]), w: r.pick([0.5, 1, 2]) }),
  scene: ({ R, u, w }) => {
    const vs = [-10, 20], p = pp(GJ, ballPt(1, u, 20)), t = subP(pp(GJ, ballPt(1, u, 8)), p);
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 40),
      ...curve3(GJ, (tt) => ballPt(1, u, tt), 0, 360, 48, 'accent', ballFront(GJ), 2.5),
      ...vs.map((v) => { const c = ballPt(1, u, v); return arr(pp(GJ, c), pp(GJ, add3(c, mul3(northAt(u, v), 0.35))), 'given'); }),
      pt(p, 'accent', undefined, 7), arr(p, addP(p, mulP(unitP(t), 0.9)), 'accent', 'v̇'),
      txt([-5, 2.6], `ρ = ${R}`, 'given', 20), txt([-5, 1.9], `latitude ${u}°`, 'given', 17), txt([-5, 1.2], `v̇ = ${n(w)} rad/s`, 'accent', 18), txt([-5, 0.5], 'arrows: frame x', 'given', 14),
      txt([5, 2.6], 'ω_z = ?', 'accent', 22), txt([5, 1.9], 'rad per second', 'given', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 2.5, step: 0.05, start: 2.5, display: 'slider' }),
  truth: ({ u, w }) => cl(Math.sin(u * D) * w),
  tolerance: 0.03,
  reveal: ({ R, u, w }) => {
    const sp = R * Math.cos(u * D) * w;
    return [...stepRadius(u, 'dv', 'truth', `ρ cos u = ${n(R * Math.cos(u * D))}`), truthText([4.6, -1.7], `speed ${n(sp)}`, 17), truthText([4.6, -2.4], `${n(sp)} × ${n(Math.tan(u * D) / R)} = ${n(Math.sin(u * D) * w)}`, 18)];
  },
  hints: ({ R, u, w }) => [
    [box([-5, 1.2], 3.0, 0.6)],
    [note([5, 1.2], 'ω_z = T M α̇', 16)],
    [...stepRadius(u, 'dv', 'hint', 'ρ cos u'), note([5, 0.5], 'speed = ρ cos u · v̇', 14)],
    [note([5, -0.2], `|T| = tan ${u}° / ${R}`, 15), note([5, -0.8], `speed ${n(R * Math.cos(u * D) * w)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { u, w }) => Math.abs(p - Math.tan(u * D) * w) < 0.03, hint: () => [note([1.6, -2.9], 'turn v̇ into a speed', 15)] },
    { test: (p, { R, u, w }) => Math.abs(p - Math.tan(u * D) / R) < 0.03 && Math.abs(Math.tan(u * D) / R - Math.sin(u * D) * w) > 0.05, hint: () => [note([1.6, -2.9], 'that is per distance', 15)] },
    { test: (p, { u, w }) => Math.abs(p - w) < 0.03, hint: () => [note([1.6, -2.9], 'only part of v̇ spins', 15)] },
  ],
}));

// Tipping axis: the normal leans toward the motion at K M α̇ = (k₁, k₂), so the frame turns about
// ω = (−k₂, k₁): sideways to the motion (ω × z = ż).
type TipBody = 'ball' | 'cyl';
const TA_O: V2 = [2.6, -0.4];
const taK = (body: TipBody, R: number, s: V2): V2 => (body === 'ball' ? [s[0] / R, s[1] / R] : [s[0] / R, 0]);
const taW = (body: TipBody, R: number, s: V2): V2 => { const k = taK(body, R, s); return [-k[1], k[0]]; };
P.push(defineProbe<{ body: TipBody; R: number; s: V2 }, V2>({
  id: 'contact.frame-velocity-on-surface/tip-axis', concept: 'contact.frame-velocity-on-surface', pattern: 'place-vector', prompt: 'Draw the frame’s tipping rate (ω_x, ω_y).', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const body = r.pick(['ball', 'ball', 'cyl'] as const), R = r.pick([1, 2]), s: V2 = r.pick([[2, 0], [1, 0], [-2, 0], [0, 2], [0, -1], [0, -2], [1, 1], [-1, 2], [2, -1]] as V2[]);
      const w = taW(body, R, s);
      if (lenP(w) > 0.4 && dst(w, [-1.5, 1.5]) > 0.5) return { body, R, s };
    }
  },
  scene: ({ body, R, s }) => {
    const j = body === 'ball' ? PJ([-4.4, -0.4], 1.7) : PJ([-4.4, -2.3], 1.1), c3: V3 = body === 'ball' ? ballPt(1, 30, 20) : [Math.cos(20 * D), Math.sin(20 * D), 1.4];
    const ex: V3 = body === 'ball' ? northAt(30, 20) : [-Math.sin(20 * D), Math.cos(20 * D), 0], ey: V3 = body === 'ball' ? [Math.sin(20 * D), -Math.cos(20 * D), 0] : [0, 0, 1];
    const ez: V3 = body === 'ball' ? ballPt(1, 30, 20) : [Math.cos(20 * D), Math.sin(20 * D), 0], P0 = pp(j, c3), L = 0.45;
    return scene2([-7, -3.2, 7, 3.4],
      ...(body === 'ball' ? globe(j, 1, [-30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 36) : cylinder(j, 1, 0, 2.8, 'given', { us: [20], vs: [1.4] })),
      arr(P0, pp(j, add3(c3, mul3(ex, L))), 'x', 'x'), arr(P0, pp(j, add3(c3, mul3(ey, L))), 'y', 'y'), arr(P0, pp(j, add3(c3, mul3(ez, L))), 'z', 'z'), pt(P0, 'accent', undefined, 6),
      txt([-4.4, 2.9], body === 'ball' ? `ball ρ = ${R}` : `cylinder R = ${R}`, 'given', 17), txt([-4.4, 2.3], body === 'ball' ? 'x north, y = c_v' : 'x around, y along', 'given', 14),
      ...[-3, -2, -1, 1, 2, 3, 4].map((k) => seg([TA_O[0] + k, -3.0], [TA_O[0] + k, 3.2], 'fixed', 0.8)), ...[-2, -1, 1, 2, 3].map((k) => seg([-0.5, TA_O[1] + k], [6.7, TA_O[1] + k], 'fixed', 0.8)),
      seg([-0.5, TA_O[1]], [6.7, TA_O[1]], 'x', 1.5), seg([TA_O[0], -3.0], [TA_O[0], 3.2], 'y', 1.5), txt([6.5, TA_O[1] - 0.35], 'x', 'x', 16), txt([TA_O[0] + 0.35, 3.0], 'y', 'y', 16), pt(TA_O, 'z', 'z: out', 6),
      arr(TA_O, addP(TA_O, s), 'accent', 'M α̇', 3.5), txt([4.8, -2.7], 'tangent plane, top', 'given', 14));
  },
  widget: ({ s }) => ({ k: 'vector', from: TA_O, start: addP(TA_O, s[0] === 0 ? [0.1, s[1] > 0 ? -1.2 : 1.2] : [-1.2, 0.1]), snap: 0.1 }),
  truth: ({ body, R, s }) => clP(addP(TA_O, taW(body, R, s))),
  tolerance: 0.25,
  reveal: ({ body, R, s }) => {
    const k = taK(body, R, s), w = taW(body, R, s);
    return [arr(TA_O, addP(TA_O, k), 'fixed', 'ż', 2), truthArrow(TA_O, clP(addP(TA_O, w)), 'ω')];
  },
  hints: ({ body, R, s }) => {
    const k = taK(body, R, s), w = taW(body, R, s);
    return [
      [ring(TA_O, 0.4)],
      [nudge(TA_O, addP(TA_O, lenP(k) > 0.05 ? k : [0.01, 0]), 'z leans'), note([4.8, 2.9], body === 'cyl' ? 'along: no bend' : 'K = 1/ρ', 14)],
      [seg(addP(TA_O, mulP(unitP(w), -3)), addP(TA_O, mulP(unitP(w), 3)), 'hint', 1.5, true), note([4.8, 2.3], 'axis ⟂ the lean', 14)],
      [note([4.8, 1.7], 'ω × z = ż', 15), note([4.8, 1.1], `ż = (${n(k[0])}, ${n(k[1])})`, 14)],
    ];
  },
  misconceptions: [
    { test: (q, { body, R, s }) => dst(subP(q, TA_O), taK(body, R, s)) < 0.25, hint: () => [note([4.8, -2.0], 'tips about the side axis', 15)] },
    { test: (q, { body, R, s }) => dst(subP(q, TA_O), mulP(taW(body, R, s), -1)) < 0.25, hint: () => [note([4.8, -2.0], 'right-hand rule: flip it', 15)] },
    { test: (q, { body, R, s }) => body === 'cyl' && s[1] !== 0 && dst(subP(q, TA_O), [-s[1] / R, s[0] / R]) < 0.25, hint: () => [note([4.8, -2.0], 'along the axis: straight', 15)] },
  ],
}));

// ═════════════ 16. contact coordinates η ═════════════
P.push(defineProbe<{ ao: number; psi: number }, number>({
  id: 'contact.contact-coordinates/set-psi', concept: 'contact.contact-coordinates', pattern: 'set-angle', prompt: 'What is ψ, from u_o to u_f?', difficulty: 2,
  generate: (r) => ({ ao: r.pick([0, 15, 30, -20]), psi: r.pick([-135, -90, -45, 45, 90, 135, 180]) }),
  scene: ({ ao, psi }) => {
    const af = ao + psi, o: V2 = [0, 0];
    return scene2([-6.6, -3.2, 6.6, 3.2],
      ...[-2, -1, 0, 1, 2].map((k) => seg(addP(mulP(u2(ao + 90), k * 0.9), mulP(u2(ao), -3)), addP(mulP(u2(ao + 90), k * 0.9), mulP(u2(ao), 3)), 'fixed', 1.2)),
      ...[-2, -1, 0, 1, 2].map((k) => seg(addP(mulP(u2(af + 90), k * 0.9), mulP(u2(af), -2.6)), addP(mulP(u2(af + 90), k * 0.9), mulP(u2(af), 2.6)), 'given', 1, true)),
      arr(o, mulP(u2(ao), 2.2), 'fixed', 'u_o', 4), arr(o, mulP(u2(af), 2.2), 'accent', 'u_f', 4), pt(o, 'given', undefined, 7),
      txt([-5, 2.7], 'top view, contact', 'given', 15), txt([-5, 2.1], 'grey: object grid', 'fixed', 14), txt([-5, 1.6], 'dashed: finger grid', 'given', 14),
      txt([5, 2.7], 'ψ > 0: ⟲', 'given', 18));
  },
  widget: () => ({ k: 'value', min: -180, max: 180, step: 15, start: 0, display: 'slider' }),
  truth: ({ psi }) => psi,
  judge: (p, { psi }) => { const e = Math.abs(wrap((p - psi) * D)) / D; return { ok: e <= 7.6, err: e }; },
  reveal: ({ ao, psi }) => [{ k: 'arc', c: [0, 0], r: 1.0, a0: Math.min(ao, ao + psi) * D, a1: Math.max(ao, ao + psi) * D, role: 'truth', label: `ψ = ${psi}°` }],
  hints: ({ ao, psi }) => [
    [ring([0, 0], 0.5)],
    [note([5, 2.0], psi > 0 && psi < 180 ? 'turn ⟲ from u_o' : psi === 180 ? 'opposite' : 'turn ⟳ from u_o', 15)],
    [note([5, 1.4], Math.abs(psi) <= 90 ? 'within a right angle' : 'past a right angle', 14)],
    [{ k: 'arc', c: [0, 0], r: 1.4, a0: Math.min(ao, ao + Math.sign(psi) * 45) * D, a1: Math.max(ao, ao + Math.sign(psi) * 45) * D, role: 'hint', label: '45°' }],
  ],
  misconceptions: [
    { test: (p, { psi }) => psi !== 180 && Math.abs(p + psi) < 1, hint: () => [note([0, -2.9], 'from u_o to u_f: ⟲ +', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; s: number; th0: number }, V2>({
  id: 'contact.contact-coordinates/place-alpha', concept: 'contact.contact-coordinates', pattern: 'place-point', prompt: 'Place the touch point for this α_f.', difficulty: 2,
  generate: (r) => ({ R: r.pick([1.5, 2]), s: r.pick([1, 1.5, 2, 3, 4]), th0: r.pick([-90, -135, 180]) }),
  scene: ({ R, s, th0 }) => {
    const c: V2 = [0, 0], ticks = Math.floor((2 * PI * R) - 0.2);
    return scene2([-6.6, -3.2, 6.6, 3.2], circ(c, R, 'given', true), pt(c, 'given', undefined, 3),
      ...Array.from({ length: ticks + 1 }, (_, k) => { const a = th0 + (k / R) / D; return seg(addP(c, mulP(u2(a), R - 0.12)), addP(c, mulP(u2(a), R + 0.12)), 'given', k === 0 ? 3 : 1.5); }),
      txt(addP(c, mulP(u2(th0), R + 0.5)), 's = 0', 'given', 14), ...curl(c, R + 0.55, th0 + 15, th0 + 50, 'fixed', 's grows'),
      txt([-5, 2.6], `α_f = ${n(s)}`, 'accent', 24), txt([-5, 1.8], `radius ${n(R)}`, 'given', 16), txt([-5, 1.2], 'ticks: 1 apart', 'given', 14), txt([5, 2.6], 'finger chart', 'given', 16));
  },
  widget: () => ({ k: 'point', start: [4.6, -1.5], snap: 0.05 }),
  truth: ({ R, s, th0 }) => clP(mulP(u2(th0 + (s / R) / D), R)),
  tolerance: 0.25,
  reveal: ({ R, s, th0 }) => [arcE([0, 0], R, th0, th0 + (s / R) / D, 'truth'), truthPoint(clP(mulP(u2(th0 + (s / R) / D), R)), 'touch')],
  hints: ({ R, s, th0 }) => [
    [ring(mulP(u2(th0), R), 0.35)],
    [note([5, 1.8], 'walk the rim', 15)],
    [note([5, 1.2], `arc length ${n(s)}`, 15)],
    [arcE([0, 0], R + 0.25, th0, th0 + (1 / R) / D, 'hint', '1')],
  ],
  misconceptions: [
    { test: (q, { R, s, th0 }) => dst(q, mulP(u2(th0 - (s / R) / D), R)) < 0.25, hint: () => [note([0, -2.9], 'follow the s arrow', 15)] },
    { test: (q, { R, s, th0 }) => R !== 1 && dst(q, mulP(u2(th0 + s / D), R)) < 0.25, hint: () => [note([0, -2.9], 'here α_f is a length', 15)] },
  ],
}));

const CE_C: V2 = [0, -0.6], CE_R = 1.1, CE_DIRS = [90, 150, 30];
P.push(defineProbe<{ N: number; planar: boolean }, number>({
  id: 'contact.contact-coordinates/count-eta', concept: 'contact.contact-coordinates', pattern: 'count', prompt: 'How many numbers describe these contacts?', difficulty: 2,
  generate: (r) => ({ N: r.pick([1, 2, 3]), planar: r() < 0.3 }),
  scene: ({ N, planar }) => {
    // Each fingertip touches the ball's outline: tip centre at distance R + r along its direction, dot at the touch point.
    const tips = CE_DIRS.slice(0, N).flatMap((a): El2[] => {
      const t = addP(CE_C, mulP(u2(a), CE_R + 0.45));
      return [seg(addP(t, mulP(u2(a), 0.4)), addP(t, mulP(u2(a), 1.3)), 'fixed', 6), circ(t, 0.45, 'fixed', true), pt(addP(CE_C, mulP(u2(a), CE_R)), 'accent', undefined, 6)];
    });
    return scene2([-6.6, -3.0, 6.6, 3.2], ...(planar ? [rect(-1.8, -1.2, 1.8, 0.4, 'given'), circ([0, 1.0], 0.6, 'fixed', true), pt([0, 0.4], 'accent', undefined, 6)]
      : [...globe(PJ(CE_C, CE_R), 1, [0], [0, 90], 'fixed', 24), ...tips]),
      txt([-4.8, 2.6], planar ? 'disk on block' : `${N} round fingertip${N > 1 ? 's' : ''}`, 'given', 16),
      txt([4.8, 2.6], 'η = (α_f, α_o, ψ)', 'accent', 18), txt([4.8, 1.9], planar ? 'in the plane' : 'on a ball', 'given', 15));
  },
  widget: () => ({ k: 'count', max: 16, start: 0 }),
  truth: ({ N, planar }) => (planar ? 2 : 5 * N),
  reveal: ({ N, planar }) => [...(planar ? [] : CE_DIRS.slice(0, N).map((a) => txt(addP(CE_C, mulP(u2(a + 22), CE_R + 0.45)), '5', 'truth', 18))),
    truthText([4.8, -2.3], planar ? '1 + 1 = 2' : `${N} × 5 = ${5 * N}`, 22)],
  hints: ({ planar }) => [
    [box([4.8, 2.6], 3.4, 0.6)],
    [note([4.8, 1.2], planar ? 'arc lengths only' : 'α: a chart point', 15)],
    [note([4.8, 0.6], planar ? 'ψ is fixed flat' : 'each α = (u, v)', 15)],
    [note([4.8, 0.0], planar ? 's_f, s_o' : '2 + 2 + 1', 16)],
  ],
  misconceptions: [
    { test: (p, { planar, N }) => !planar && p === 3 * N, hint: () => [note([0, -2.7], 'each α has two numbers', 15)] },
    { test: (p, { planar, N }) => !planar && p === 5 && N > 1, hint: () => [note([0, -2.7], 'count every contact', 15)] },
  ],
}));

// ═════════════ 17. relative curvature ═════════════
type ObjKind = 'ball' | 'plane' | 'cup';
P.push(defineProbe<{ rf: number; kind: ObjKind; ro: number }, number>({
  id: 'contact.relative-curvature/ball-on-ball', concept: 'contact.relative-curvature', pattern: 'set-value', prompt: 'What is the relative curvature here?', difficulty: 2,
  generate: (r) => { for (;;) { const rf = r.pick([0.5, 1, 2]), kind = r.pick(['ball', 'ball', 'plane', 'cup'] as const), ro = r.pick([1, 2, 4]); if (kind !== 'cup' || ro > rf) return { rf, kind, ro }; } },
  scene: ({ rf, kind, ro }) => {
    const k = 0.75, cF: V2 = [0, 0.3 + rf * k];
    const obj: El2[] = kind === 'plane' ? [rect(-4, -2.4, 4, 0.3, 'fixed')]
      : kind === 'ball' ? [circ([0, 0.3 - ro * k], ro * k, 'fixed', true)]
        : [arcE([0, 0.3 + ro * k], ro * k, 200, 340, 'given'), poly(Array.from({ length: 31 }, (_, i) => addP([0, 0.3 + ro * k], mulP(u2(200 + (i * 140) / 30), ro * k))), 'fixed', true, 2)];
    return scene2([-6.6, -3.2, 6.6, 3.6], ...obj, circ(cF, rf * k, 'given', true), pt([0, 0.3], 'accent', undefined, 6),
      txt([-5, 2.9], `finger ρ = ${n(rf)}`, 'given', 17), txt([-5, 2.2], kind === 'plane' ? 'object: flat' : kind === 'ball' ? `object ball ${n(ro)}` : `cup radius ${n(ro)}`, 'given', 17),
      txt([5, 2.9], 'K_f + K̃_o = ?', 'accent', 20));
  },
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.05, start: 3, display: 'slider' }),
  truth: ({ rf, kind, ro }) => cl(1 / rf + (kind === 'plane' ? 0 : kind === 'ball' ? 1 / ro : -1 / ro)),
  tolerance: 0.03,
  reveal: ({ rf, kind, ro }) => {
    const k = 0.75, F = rf * k, O = ro * k, w = Math.min(1.6, 0.85 * Math.min(F, kind === 'plane' ? 9 : O));
    const yf = (x: number) => 0.3 + F - Math.sqrt(F * F - x * x), yo = (x: number) => (kind === 'plane' ? 0.3 : kind === 'ball' ? 0.3 - O + Math.sqrt(O * O - x * x) : 0.3 + O - Math.sqrt(O * O - x * x));
    const xs = Array.from({ length: 25 }, (_, i) => -w + (2 * w * i) / 24), val = 1 / rf + (kind === 'plane' ? 0 : kind === 'ball' ? 1 / ro : -1 / ro);
    return [poly([...xs.map((x): V2 => [x, yf(x)]), ...[...xs].reverse().map((x): V2 => [x, yo(x)])], 'truth', true, 2, true),
      truthText([5, -1.7], kind === 'plane' ? `1/${n(rf)} + 0` : `1/${n(rf)} ${kind === 'ball' ? '+' : '−'} 1/${n(ro)}`, 18), truthText([5, -2.4], `= ${n(val)}`, 24), txt([5, -1.1], 'gap opens', 'truth', 14)];
  },
  hints: ({ rf, kind, ro }) => [
    [ring([0, 0.3], 0.4)],
    [note([5, 2.2], kind === 'cup' ? 'a cup bends back' : 'both bulge out', 15)],
    [note([5, 1.5], kind === 'cup' ? '1/ρ_f − 1/ρ_cup' : '1/ρ_f + 1/ρ_o', 16)],
    [note([5, 0.8], `1/${n(rf)} = ${n(1 / rf)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { rf, kind, ro }) => kind === 'cup' && Math.abs(p - (1 / rf + 1 / ro)) < 0.03, hint: () => [note([0, -2.9], 'a cup subtracts', 15)] },
    { test: (p, { rf, ro }) => Math.abs(p - (rf + ro)) < 0.03, hint: () => [note([0, -2.9], 'add curvatures, not radii', 15)] },
  ],
}));

P.push(defineProbe<{ rf: number }, number>({
  id: 'contact.relative-curvature/cup-singular', concept: 'contact.relative-curvature', pattern: 'place-point', prompt: 'Which cup radius makes it singular?', difficulty: 2,
  generate: (r) => ({ rf: r.pick([1, 1.5, 2, 2.5, 3]) }),
  scene: ({ rf }) => {
    const k = 0.45, R = 5;
    return scene2([-6.6, -2.2, 6.6, 4.2], { k: 'numberline', from: 0, to: 6, step: 0.5, role: 'fixed' },
      poly(Array.from({ length: 31 }, (_, i) => addP([2.8, 1.0 + R * k], mulP(u2(215 + (i * 110) / 30), R * k))), 'given', false, 3),
      circ([2.8, 1.0 + rf * k], rf * k, 'fixed', true), txt([2.8, 3.7], `ball ρ_f = ${n(rf)}`, 'given', 17),
      txt([-3.2, 3.6], '1/ρ_f − 1/ρ_cup', 'accent', 20), txt([-3.2, 2.9], 'cup radius:', 'given', 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 6, display: 'numberline' }),
  truth: ({ rf }) => rf,
  reveal: ({ rf }) => [truthPoint([rf, 0], `ρ_cup = ${n(rf)}`), truthText([-3.2, 2.2], 'K = 0: singular', 16)],
  hints: ({ rf }) => [
    [box([-3.2, 3.6], 3.8, 0.7)],
    [note([-3.2, 1.4], 'singular: it is 0', 15)],
    [bracket(Math.max(0, rf - 1), Math.min(6, rf + 1))],
    [note([-3.2, 0.8], 'cup must match', 15)],
  ],
  misconceptions: [
    { test: (p, { rf }) => Math.abs(p - 2 * rf) < 0.2 || p < 0.3, hint: () => [note([0, -1.6], 'set 1/ρ_cup = 1/ρ_f', 15)] },
  ],
}));

const relK = (a: number, b: number, k: number): number[][] => {
  switch (k) { case 0: return [[0, 0], [0, cl(a + b)]]; case 1: return [[cl(b), 0], [0, cl(a)]]; case 2: return [[cl(a), 0], [0, cl(b)]]; default: return [[cl(a + b), 0], [0, 0]]; }
};
P.push(defineProbe<{ r1: number; r2: number; psi: 0 | 90; order: number[] }, number>({
  id: 'contact.relative-curvature/crossed-cylinders', concept: 'contact.relative-curvature', pattern: 'pick-picture', prompt: 'Which matrix is K_f + K̃_o now?', difficulty: 4,
  generate: (r) => ({ r1: r.pick([1, 2]), r2: r.pick([0.5, 4]), psi: r.pick([0, 90] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ r1, r2, psi }) => {
    const cyl = (ang: number, w: number, role: Role): El2 => poly([addP(mulP(u2(ang), -2.6), mulP(u2(ang + 90), w)), addP(mulP(u2(ang), 2.6), mulP(u2(ang + 90), w)), addP(mulP(u2(ang), 2.6), mulP(u2(ang + 90), -w)), addP(mulP(u2(ang), -2.6), mulP(u2(ang + 90), -w))], role, true, 2, true);
    return scene2([-6.6, -3.2, 6.6, 3.2], cyl(0, 0.9, 'fixed'), cyl(psi, 0.6, 'given'), arr([0, 0], [1.6, 0], 'x', 'x', 3), arr([0, 0], [0, 1.6], 'y', 'y', 3),
      txt([-5, 2.7], 'top view', 'given', 15), txt([-5, 2.1], `finger ρ = ${r1}`, 'given', 15), txt([-5, 1.5], `object ρ = ${n(r2)}`, 'fixed', 15),
      txt([5, 2.7], `ψ = ${psi}°`, 'accent', 22), txt([5, 1.9], 'finger axis: x', 'given', 14));
  },
  widget: ({ r1, r2, order }) => ({ k: 'choice', options: order.map((k) => card([-1.6, -1.1, 1.6, 1.1], mat([-0.95, 0.65], relK(1 / r1, 1 / r2, k), 'given', 34))) }),
  truth: ({ psi, order }) => order.indexOf(psi === 0 ? 3 : 2),
  reveal: ({ r1, r2, psi }) => [mat([3.6, -0.4], relK(1 / r1, 1 / r2, psi === 0 ? 3 : 2), 'truth', 34)],
  hints: ({ r1, r2, psi }) => [
    [ring([0, 0], 0.6)],
    [note([5, 1.2], 'straight along axis', 14)],
    [note([5, 0.6], `finger: diag(0, ${n(1 / r1)})`, 14)],
    [note([5, 0.0], psi === 0 ? 'object axis: y too' : 'object axis: x', 14), note([5, -0.6], `bends ${n(1 / r2)} across`, 14)],
  ],
  misconceptions: [
    { test: (p, { psi, order }) => order[p] === (psi === 0 ? 2 : 3), hint: () => [note([0, -2.9], 'turn the object by ψ first', 15)] },
  ],
}));

// Contact travel on the finger per radian rolled is 1/(K_f + K̃_o): a cup (K̃_o = −1/ρ_o) close to the finger's size sends it up without bound.
const NM_X = (m: number) => 0.5 + ((m - 1.2) / 3.8) * 5;           // object radius ρ_o = m ρ_f → page x
const nmTravel = (rf: number, cup: boolean) => (m: number) => 1 / (1 / rf + (cup ? -1 : 1) / (m * rf));
const nmPage = (rf: number, cup: boolean) => (x: number) => (nmTravel(rf, cup)(1.2 + ((x - 0.5) / 5) * 3.8) * 0.65) / rf;
P.push(defineProbe<{ rf: number; cup: boolean }, number[]>({
  id: 'contact.relative-curvature/near-match-sketch', concept: 'contact.relative-curvature', pattern: 'sketch-curve', prompt: 'Sketch the contact travel per radian rolled.', difficulty: 3,
  generate: (r) => ({ rf: r.pick([0.5, 1]), cup: r() < 0.7 }),
  scene: ({ rf, cup }) => {
    const c: V2 = [-4.4, 1.0], ro = 1.5, rF = 0.75;
    return scene2([-6.6, -1.3, 6.6, 4.8],
      ...(cup ? [arcE([c[0], c[1] + ro], ro, 200, 340, 'fixed'), circ([c[0], c[1] + rF], rF, 'given', true)] : [circ([c[0], c[1] - ro], ro, 'fixed', true), circ([c[0], c[1] + rF], rF, 'given', true)]),
      pt(c, 'accent', undefined, 5), txt([-4.4, 3.4], `finger ρ_f = ${n(rf)}`, 'given', 15), txt([-4.4, 4.1], cup ? 'inside a cup' : 'on a ball', 'accent', 18),
      ...plotAxes(0.5, 5.5, 0, 4.2, '', 'travel', [1.2, 2, 3, 4, 5].map((m): [number, string] => [NM_X(m), n(m * rf)]), [1, 2, 4, 6].map((k): [number, string] => [k * 0.65, n(k * rf)])),
      txt([3, -0.8], 'object radius ρ_o', 'fixed', 14), txt([3, 4.6], 'per radian rolled', 'given', 14));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 21, yMin: 0, yMax: 4.2 }),
  truth: ({ rf, cup }) => samples(nmPage(rf, cup), 0.5, 5.5, 21),
  // The ball curve is nearly flat and low, so it needs a tighter band than the steep cup curve.
  judge: (p, { rf, cup }) => { const t = samples(nmPage(rf, cup), 0.5, 5.5, 21), rms = Math.sqrt(t.reduce((s2, v, i) => s2 + (p[i]! - v) ** 2, 0) / t.length); return { ok: rms <= (cup ? 0.45 : 0.12), err: rms }; },
  reveal: ({ rf, cup }) => [graph(nmPage(rf, cup), 0.5, 5.5, 'truth', 40, false, 3), truthText([3.6, 3.4], cup ? 'blows up near ρ_f' : 'stays below ρ_f', 16)],
  hints: ({ rf, cup }) => [
    [mark([NM_X(2), nmPage(rf, cup)(NM_X(2))], n(nmTravel(rf, cup)(2)))],
    [mark([NM_X(4), nmPage(rf, cup)(NM_X(4))], n(nmTravel(rf, cup)(4)))],
    [...(cup ? [seg([NM_X(1), 0], [NM_X(1), 4.2], 'hint', 1.5, true), note([1.4, 3.0], 'cup matches ball', 14)] : [note([2.2, 2.4], 'curvatures add', 14)])],
    [note([4.0, 2.4], cup ? 'K → 0: travel blows up' : 'K > 1/ρ_f: travel < ρ_f', 14)],
  ],
  misconceptions: [
    { test: (p, { cup }) => cup && p[0]! < 2.5, hint: () => [note([3, 3.9], 'smaller K, more travel', 15)] },
    { test: (p, { cup }) => !cup && p[0]! > 1.3, hint: () => [note([3, 3.9], 'a ball adds curvature', 15)] },
  ],
}));

// ═════════════ 18. five numbers fix a touching pose ═════════════
P.push(defineProbe<{ planar: boolean; kind: number }, number>({
  id: 'contact.touching-poses/count-freedoms', concept: 'contact.touching-poses', pattern: 'count', prompt: 'How many numbers fix the touching pose?', difficulty: 2,
  generate: (r) => ({ planar: r() < 0.35, kind: r.int(0, 1) }),
  scene: ({ planar, kind }) => {
    const j = PJ([0, -0.4], 1.6);
    const body: El2[] = planar
      ? [...ground(-3, 3, -1.0), kind === 0 ? circ([0, 0], 1.0, 'given', true) : poly([[-1.2, -1.0], [1.0, -1.0], [1.4, 0.6], [-0.6, 1.0]], 'given', true, 2, true)]
      : [poly([pp(j, [-1.6, -1.6, -0.6]), pp(j, [1.6, -1.6, -0.6]), pp(j, [1.6, 1.6, -0.6]), pp(j, [-1.6, 1.6, -0.6])], 'fixed', true, 2, true),
        ...(kind === 0 ? globe(PJ(pp(j, [0, 0, 0.1]), 1.1), 1, [0], [0, 90], 'fixed', 30, 'given') : shapeEls('cubeFace', PJ(pp(j, [0, 0, 0.3]), 1.0), 'given', 'given').slice(0, -1))];
    return scene2([-6.6, -2.8, 6.6, 3.2], ...body, txt([-4.8, 2.6], planar ? 'in the plane' : 'in space', 'given', 18),
      txt([-4.8, 1.9], planar ? 'free: 3 numbers' : 'free: 6 numbers', 'given', 15), txt([4.8, 2.6], 'must keep touching', 'accent', 16));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ planar }) => (planar ? 2 : 5),
  reveal: ({ planar }) => [truthText([4.8, -2.2], planar ? '3 − 1 = 2' : '6 − 1 = 5', 24)],
  hints: ({ planar }) => [
    [box([4.8, 2.6], 3.6, 0.6)],
    [note([4.8, 1.8], 'touching removes some', 15)],
    [note([4.8, 1.1], 'one gap closed', 15)],
    [note([4.8, 0.4], planar ? 'start from 3' : 'start from 6', 15)],
  ],
  misconceptions: [
    { test: (p, { planar }) => p === (planar ? 3 : 6), hint: () => [note([0, -2.5], 'touching costs one freedom', 15)] },
    { test: (p, { planar }) => !planar && p === 4, hint: () => [note([0, -2.5], 'only the gap is fixed', 15)] },
  ],
}));

type Pair = 'plane' | 'ball' | 'bigcup' | 'match';
const PAIR_NAME: Record<Pair, string> = { plane: 'on a plane', ball: 'on a ball', bigcup: 'in a big cup', match: 'in a matching cup' };
function pairCard(kind: Pair): Scene2 {
  const r = 0.6, k: V2 = [0, -0.3 + r];
  const obj: El2[] = kind === 'plane' ? [rect(-1.6, -1.0, 1.6, -0.3, 'fixed')] : kind === 'ball' ? [circ([0, -0.3 - 0.7], 0.7, 'fixed', true)]
    : [poly(Array.from({ length: 25 }, (_, i) => addP([0, -0.3 + (kind === 'match' ? r : 1.3)], mulP(u2(200 + (i * 140) / 24), kind === 'match' ? r + 0.04 : 1.3))), 'given', false, 3)];
  return card([-1.8, -1.6, 1.8, 1.5], ...obj, circ(k, r, 'given', true), txt([0, -1.4], PAIR_NAME[kind], 'given', 14));
}
P.push(defineProbe<{ order: Pair[] }, number>({
  id: 'contact.touching-poses/eta-fails', concept: 'contact.touching-poses', pattern: 'pick-picture', prompt: 'Where does η fail to pin the pose?', difficulty: 3,
  generate: (r) => ({ order: r.shuffle(['plane', 'ball', 'bigcup', 'match'] as Pair[]) }),
  scene: () => scene2([-6.6, -2.6, 6.6, 3.0], txt([0, 2.3], 'needs K_f + K̃_o invertible', 'given', 20),
    circ([-3.4, 0.4], 1.0, 'given', true), rect(-5.4, -1.6, -1.4, -0.6, 'fixed'), pt([-3.4, -0.6], 'accent', undefined, 6), txt([-3.4, -2.1], 'η fixes it', 'given', 15),
    poly(Array.from({ length: 25 }, (_, i) => addP([3.4, 0.2], mulP(u2(200 + (i * 140) / 24), 1.05))), 'given', false, 3), circ([3.4, 0.2], 1.0, 'given', true), txt([3.4, -1.6], '?', 'accent', 26)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(pairCard) }),
  truth: ({ order }) => order.indexOf('match'),
  reveal: () => [truthText([3.4, -2.2], 'curvatures cancel', 18)],
  hints: () => [
    [box([0, 2.3], 7.6, 0.7)],
    [note([0, 1.5], 'when is it 0?', 15)],
    [note([0, 0.9], 'a cup subtracts', 15)],
    [note([0, 0.3], '1/ρ − 1/ρ = 0', 16)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'plane', hint: () => [note([0, -2.3], 'the ball still bends: 1/ρ', 15)] },
    { test: (p, { order }) => order[p] === 'bigcup', hint: () => [note([0, -2.3], 'a bigger cup bends less', 15)] },
  ],
}));

type EtaStep = 'so' | 'sf' | 'both';
P.push(defineProbe<{ R: number; d: number; kind: EtaStep; x0: number }, { t: number; x: number; y: number }>({
  id: 'contact.touching-poses/step-eta', concept: 'contact.touching-poses', pattern: 'place-frame', prompt: 'Place the finger’s new pose.', difficulty: 3,
  generate: (r) => ({ R: r.pick([1, 1.5]), d: r.pick([1, 1.5, 2]), kind: r.pick(['so', 'sf', 'both'] as const), x0: r.pick([-3, -2.5]) }),
  scene: ({ R, d, kind, x0 }) => scene2([-6.6, -1.6, 6.6, 4.6], ...ground(-6.4, 6.4, 0), ...ruler(-6, 6, -0.05, 1, false),
    circ([x0, R], R, 'fixed', true), frm(x0, R, PI / 2, 'given', 'F', 0.8), pt([x0, 0], 'accent', undefined, 6),
    txt([2.8, 4.0], kind === 'so' ? `Δs_o = +${n(d)}` : kind === 'sf' ? `Δs_f = +${n(d)}` : `Δs_o = Δs_f = +${n(d)}`, 'accent', 22),
    txt([2.8, 3.3], kind === 'so' ? 's_f unchanged' : kind === 'sf' ? 's_o unchanged' : 'both together', 'given', 16),
    txt([2.8, 2.6], `radius ${n(R)}, s grows ⟲ / →`, 'given', 14)),
  widget: ({ R, x0 }) => ({ k: 'frame', start: { t: PI / 2, x: x0, y: R }, snap: { pos: 0.05, ang: 5 * D } }),
  truth: ({ R, d, kind, x0 }) => ({ t: cl(wrap(PI / 2 - (kind === 'so' ? 0 : d / R))), x: cl(x0 + (kind === 'sf' ? 0 : d)), y: R }),
  reveal: ({ R, d, kind, x0 }) => [circ([x0 + (kind === 'sf' ? 0 : d), R], R, 'truth'), truthFrame({ t: PI / 2 - (kind === 'so' ? 0 : d / R), x: x0 + (kind === 'sf' ? 0 : d), y: R }, 'F')],
  hints: ({ R, d, kind, x0 }) => [
    [ring([x0, 0], 0.4)],
    [note([2.8, 1.8], kind === 'so' ? 'slides on ground' : kind === 'sf' ? 'new disk point' : 'like rolling', 14)],
    [note([2.8, 1.2], kind === 'so' ? 'no turning' : `turn ${n(cl(d / R))} rad`, 15)],
    [kind === 'sf' ? note([2.8, 0.6], 'centre stays put', 15) : nudge([x0, -0.9], [x0 + d, -0.9], `+${n(d)}`)],
  ],
  misconceptions: [
    { test: (p, { d, kind, x0 }) => kind === 'sf' && Math.abs(p.x - (x0 + d)) < 0.25, hint: () => [note([0, 4.0], 's_o fixed: centre stays', 15)] },
    { test: (p, { R, d, kind }) => kind !== 'so' && angleDiff(p.t, PI / 2 + d / R) < 10 * D, hint: () => [note([0, 4.0], 'turn the other way', 15)] },
  ],
}));

// ═════════════ 19. frames frozen at the contact ═════════════
P.push(defineProbe<{ R: number; phi: number; x0: number }, V2>({
  id: 'contact.local-frames/marked-point', concept: 'contact.local-frames', pattern: 'place-point', prompt: 'Where is the marked ball point now?', difficulty: 2,
  generate: (r) => ({ R: r.pick([1, 1.5]), phi: r.pick([90, 90, 180, -90]), x0: r.pick([-3, -2]) }),
  scene: ({ R, phi, x0 }) => {
    const x1 = x0 + R * phi * D;
    return scene2([-7.4, -1.6, 7.4, 4.4], ...ground(-7.2, 7.2, 0), circ([x0, R], R, 'given', true), pt([x0, 0.08], 'accent', 'mark', 8), circ([x1, R], R, 'fixed', false, true), pt([x1, R], 'fixed', undefined, 3),
      arr([x0, 2 * R + 0.4], [x1, 2 * R + 0.4], 'accent'), txt([(x0 + x1) / 2, 2 * R + 0.9], `rolls ${Math.abs(phi) === 90 ? 'a quarter' : 'a half'} turn`, 'accent', 17),
      txt([-5.6, 3.9], 'no slipping', 'given', 15));
  },
  widget: ({ R, phi, x0 }) => ({ k: 'point', start: clP([x0 + R * phi * D, -0.9]), snap: 0.05 }),
  truth: ({ R, phi, x0 }) => clP([x0 + R * phi * D - R * Math.sin(phi * D), R - R * Math.cos(phi * D)]),
  tolerance: 0.25,
  reveal: ({ R, phi, x0 }) => [truthPoint(clP([x0 + R * phi * D - R * Math.sin(phi * D), R - R * Math.cos(phi * D)]), 'mark'), arcE([x0 + R * phi * D, R], R, -90 - phi, -90, 'truth')],
  hints: ({ R, phi, x0 }) => {
    const x1 = x0 + R * phi * D;
    return [
      [ring([x1, 0], 0.4), note([x1, -0.9], 'new contact', 14)],
      [...spin([x1, R], -phi, 'hint', undefined, 0.5), note([x1, R + 0.9], phi > 0 ? 'turns ⟳' : 'turns ⟲', 14)],
      [note([-5.6, 3.2], `turned ${Math.abs(phi)}°`, 15)],
      [seg([x1, R], [x1, 0], 'hint', 1.5, true), arcE([x1, R], R * 0.6, Math.min(-90, -90 - phi), Math.max(-90, -90 - phi), 'hint')],
    ];
  },
  misconceptions: [
    { test: (q, { R, phi, x0 }) => dst(q, [x0 + R * phi * D, 0]) < 0.3, hint: () => [note([0, -1.1], 'the point left the ground', 15)] },
    { test: (q, { R, phi, x0 }) => dst(q, [x0 + R * phi * D + R * Math.sin(phi * D), R - R * Math.cos(phi * D)]) < 0.3, hint: () => [note([0, -1.1], 'it trails behind the roll', 15)] },
  ],
}));

type LFrame = 'Lf' | 'Cf' | 'Lo' | 'ctr';
const LF_NAME: Record<'Lf' | 'Cf' | 'Lo', string> = { Lf: 'L_f: glued to ball', Cf: 'C_f: follows contact', Lo: 'L_o: glued to ground' };
function lfCard(kind: LFrame): Scene2 {
  const R = 0.7, x1 = 0.5, c: V2 = [x1, R];
  // Before the roll every frame sat at the contact with x up (towards the centre). A clockwise quarter
  // turn carries the ball-glued L_f to the left of the centre with x pointing at the centre.
  const fr: El2 = kind === 'Lf' ? frm(x1 - R, R, 0, 'accent', undefined, 0.6) : kind === 'Cf' ? frm(x1, 0, PI / 2, 'accent', undefined, 0.6) : kind === 'Lo' ? frm(x1 - R * PI / 2, 0, PI / 2, 'accent', undefined, 0.6) : frm(x1, 0, -PI / 2, 'accent', undefined, 0.6);
  return card([-1.9, -0.6, 2.1, 1.9], ...ground(-1.8, 2.0, 0), circ(c, R, 'given', true), fr);
}
P.push(defineProbe<{ ask: 'Lf' | 'Cf' | 'Lo'; order: LFrame[] }, number>({
  id: 'contact.local-frames/which-frame', concept: 'contact.local-frames', pattern: 'pick-picture', prompt: 'Which frame is this, after a quarter turn?', difficulty: 3,
  generate: (r) => ({ ask: r.pick(['Lf', 'Cf', 'Lo'] as const), order: r.shuffle(['Lf', 'Cf', 'Lo', 'ctr'] as LFrame[]) }),
  scene: ({ ask }) => {
    const R = 1.2, x0 = -2.6;
    return scene2([-6.6, -1.4, 6.6, 3.8], ...ground(-6.4, 6.4, 0), circ([x0, R], R, 'given', true), frm(x0, 0, PI / 2, 'accent', undefined, 0.7), pt([x0, 0], 'accent', undefined, 5),
      circ([x0 + R * PI / 2, R], R, 'fixed', false, true), arr([x0, 2 * R + 0.3], [x0 + R * PI / 2, 2 * R + 0.3], 'accent', '¼ turn'),
      txt([3.8, 3.1], LF_NAME[ask], 'accent', 18), txt([3.8, 2.4], 'all four started', 'given', 14), txt([3.8, 1.9], 'at the contact', 'given', 14));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(lfCard) }),
  truth: ({ ask, order }) => order.indexOf(ask),
  reveal: ({ ask }) => {
    const R = 1.2, x0 = -2.6, x1 = x0 + R * PI / 2;
    const f = ask === 'Lf' ? frm(x1 - R, R, 0, 'truth', ask === 'Lf' ? 'L_f' : undefined, 0.7) : ask === 'Cf' ? frm(x1, 0, PI / 2, 'truth', 'C_f', 0.7) : frm(x0, 0, PI / 2, 'truth', 'L_o', 0.7);
    return [f, ...(ask === 'Lf' ? [arcE([x1, R], R, 180, 270, 'truth')] : ask === 'Cf' ? [{ k: 'interval', a: x0, b: x1, y: -0.45, role: 'truth' } as El2] : []),
      truthText([3.8, -0.8], ask === 'Lf' ? 'rides the ball' : ask === 'Cf' ? 'at new contact' : 'stays on ground', 16)];
  },
  hints: ({ ask }) => [
    [box([3.8, 3.1], 4.6, 0.6)],
    [note([3.8, 1.2], ask === 'Cf' ? 'follows the touch' : 'glued: moves along', 14)],
    [note([3.8, 0.6], ask === 'Lo' ? 'ground stays still' : ask === 'Lf' ? 'the ball turned ¼' : 'contact: lowest point', 14)],
    [note([3.8, 0.0], ask === 'Lf' ? 'old bottom point' : ask === 'Lo' ? 'old ground point' : 'under the centre', 14)],
  ],
  misconceptions: [
    { test: (p, { ask, order }) => ask === 'Lf' && order[p] === 'Cf', hint: () => [note([0, -1.0], 'L_f stays with the material', 15)] },
    { test: (p, { ask, order }) => ask === 'Cf' && order[p] === 'Lf', hint: () => [note([0, -1.0], 'C_f moves with the touch', 15)] },
  ],
}));

// L_f rides the ball while C_f stays at the bottom: after rolling φ they are a chord apart, 2R sin(φ/2).
// R ≥ 1 keeps the bend visible: a straight line (rms ≥ 0.3) and the arc Rφ (rms ≥ 0.46) both fail at tolerance 0.18.
const SEP_C: V2 = [-3.6, 1.3];
P.push(defineProbe<{ R: number }, number[]>({
  id: 'contact.local-frames/separation-sketch', concept: 'contact.local-frames', pattern: 'sketch-curve', prompt: 'Sketch the distance from L_f to C_f.', difficulty: 3,
  generate: (r) => ({ R: r.pick([1, 1.1]) }),
  scene: ({ R }) => {
    const rs = 1.2 * R, c: V2 = [SEP_C[0], rs], lf = addP(c, mulP(u2(-90 - 57.3), rs));
    return scene2([-6.6, -0.9, 6.6, 3.6], ...ground(-6.2, -1.0, 0), circ(c, rs, 'given', true), frm(lf[0], lf[1], PI / 2 - 1, 'accent', 'L_f', 0.5), frm(c[0], 0, PI / 2, 'given', 'C_f', 0.5),
      seg(lf, [c[0], 0], 'accent', 1.5, true), ...curl(c, rs + 0.3, 150, 40, 'accent', 'φ'), txt([-5.6, 3.2], `radius ${n(R)}`, 'given', 16),
      ...plotAxes(0.5, 5.5, 0, 2.4, 'φ', 'gap', [[0.5, '0'], [3, 'π/2'], [5.5, 'π']], [[1, '1'], [2, '2']]));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 25, yMin: 0, yMax: 2.4 }),
  truth: ({ R }) => samples((x) => 2 * R * Math.sin(((x - 0.5) / 5) * PI / 2), 0.5, 5.5, 25),
  tolerance: 0.18,
  reveal: ({ R }) => {
    const rs = 1.2 * R, c: V2 = [SEP_C[0], rs], b: V2 = [c[0], 0];
    return [graph((x) => 2 * R * Math.sin(((x - 0.5) / 5) * PI / 2), 0.5, 5.5, 'truth', 40, false, 3), truthText([3, 2.95], '2R sin(φ/2)', 16),
      seg(b, addP(c, [-rs, 0]), 'truth', 2.5), txt(addP(c, [-rs - 0.55, -0.45]), n(R * Math.SQRT2), 'truth', 14), seg(b, addP(c, [0, rs]), 'truth', 2.5), txt(addP(c, [0.35, rs * 0.55]), n(2 * R), 'truth', 14),
      pt([3, R * Math.SQRT2], 'truth', undefined, 6), pt([5.5, 2 * R], 'truth', undefined, 6)];
  },
  hints: ({ R }) => [
    [ring([0.5, 0], 0.3)],
    [note([3, 2.95], 'starts together', 15)],
    [mark([5.5, 2 * R], `half turn: ${n(2 * R)}`)],
    [mark([3, 2 * R * Math.sin(PI / 4)], `${n(2 * R * Math.sin(PI / 4))}`), note([3, 0.6], 'a chord, not arc', 14)],
  ],
  misconceptions: [
    { test: (p) => p[0]! > 0.3, hint: () => [note([3, 1.6], 'at the start they coincide', 15)] },
    { test: (p, { R }) => p[24]! > 2 * R + 0.5, hint: () => [note([3, 1.6], 'a chord, not the arc', 15)] },
  ],
}));

// ═════════════ 20. rolling, sliding, spinning parts ═════════════
const COMP = ['v_x', 'v_y', 'v_z', 'ω_x', 'ω_y', 'ω_z'];
P.push(defineProbe<{ vx: number; vy: number; w: number; c: number }, number>({
  id: 'contact.contact-velocity-parts/puck', concept: 'contact.contact-velocity-parts', pattern: 'set-value', prompt: 'Set this part of the puck’s velocity.', difficulty: 2,
  generate: (r) => ({ vx: r.pick([-2, -1, 1, 2]), vy: r.pick([-1, 1, 2]), w: r.pick([-1.5, 1, 2]), c: r.pick([0, 1, 2, 3, 4, 5, 5]) }),
  scene: ({ vx, vy, w, c }) => scene2([-6.6, -3.2, 6.6, 3.2], { k: 'grid', step: 1, role: 'fixed' }, circ([0, 0], 1.0, 'given', true),
    arr([0, 0], [1.6, 0], 'x', 'x', 2.5), arr([0, 0], [0, 1.6], 'y', 'y', 2.5), txt([-0.35, -0.35], 'z ⊙', 'z', 14),
    arr([0, 0], [vx, vy], 'accent', 'v', 3.5), ...spin([0, 0], w, 'accent', `|ω| = ${n(Math.abs(w))}`, 1.3),
    txt([-4.8, 2.6], 'top view, puck', 'given', 16), txt([-4.8, 2.0], 'z: up, out', 'given', 14), txt([4.8, 2.6], `${COMP[c]} = ?`, 'accent', 24)),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: 3, display: 'slider' }),
  truth: ({ vx, vy, w, c }) => [vx, vy, 0, 0, 0, w][c]!,
  reveal: ({ vx, vy, w }) => [vx, vy, 0, 0, 0, w].flatMap((v, i): El2[] => {
    const x0 = -6.3 + i * 2.1, role: Role = v === 0 ? 'fixed' : 'truth';
    return [rect(x0, -3.0, x0 + 1.9, -2.2, role, false), txt([x0 + 0.95, -2.6], `${COMP[i]} = ${n(v)}`, role, 15)];
  }),
  hints: ({ c }) => [
    [box([4.8, 2.6], 2.6, 0.7)],
    [note([4.8, 1.8], c < 3 ? 'a sliding part' : 'a turning part', 15)],
    [note([4.8, 1.2], c === 2 ? 'stays on table' : c === 3 || c === 4 ? 'does it tip?' : c === 5 ? 'spin about z' : 'read the arrow', 14)],
    [note([4.8, 0.6], c === 5 ? '⟲ is +' : c < 2 ? 'grid step 1' : 'no lift, tip', 14)],
  ],
  misconceptions: [
    { test: (p, { vx, vy, c }) => (c === 0 && p === vy) || (c === 1 && p === vx), hint: () => [note([0, -2.8], 'x and y swapped', 15)] },
    { test: (p, { w, c }) => c === 5 && p === -w, hint: () => [note([0, -2.8], 'counter-clockwise is +', 15)] },
    { test: (p, { w, c }) => (c === 3 || c === 4) && p === w, hint: () => [note([0, -2.8], 'flat spin: about z', 15)] },
    { test: (p, { vx, vy, c }) => c === 2 && p !== 0 && (p === vx || p === vy), hint: () => [note([0, -2.8], 'v_z: off the table', 15)] },
  ],
}));

type Motion = 'roll' | 'slide' | 'spin' | 'lift';
const MOTION_CARD: Record<Motion, string> = { roll: 'ω_x, ω_y', slide: 'v_x, v_y', spin: 'ω_z', lift: 'v_z' };
const MOTION_NAME: Record<Motion, string> = { roll: 'rolls along', slide: 'skids, no turning', spin: 'spins in place', lift: 'lifts off' };
P.push(defineProbe<{ m: Motion; order: Motion[] }, number>({
  id: 'contact.contact-velocity-parts/match-motion', concept: 'contact.contact-velocity-parts', pattern: 'pick-picture', prompt: 'Which parts are nonzero for this motion?', difficulty: 2,
  generate: (r) => ({ m: r.pick(['roll', 'slide', 'spin', 'lift'] as const), order: r.shuffle(['roll', 'slide', 'spin', 'lift'] as Motion[]) }),
  scene: ({ m }) => {
    const c: V2 = [0, 1.2];
    const motion: El2[] = m === 'roll' ? [...curl(c, 1.55, 150, 40), arr([1.6, 1.2], [2.8, 1.2])] : m === 'slide' ? [arr([1.6, 1.2], [3.0, 1.2]), arr([1.6, 0.6], [3.0, 0.6])]
      : m === 'spin' ? [{ k: 'arc', c: [0, 2.7], r: 0.6, a0: 200 * D, a1: 340 * D, role: 'accent' }, arr(addP([0, 2.7], mulP(u2(330), 0.6)), addP([0, 2.7], mulP(u2(345), 0.6)), 'accent'), seg([0, 2.4], [0, 3.2], 'fixed', 1.5, true)]
        : [arr([0, 2.6], [0, 3.5])];
    return scene2([-6.6, -1.4, 6.6, 3.8], rect(-5, -1.0, 5, 0, 'fixed'), circ(m === 'lift' ? [0, 1.5] : c, 1.2, 'given', true), ...motion,
      frm(-4.2, 0, 0, 'given', undefined, 0.8), txt([-3.2, 0.25], 'x', 'given', 13), txt([-4.4, 1.0], 'z', 'given', 13), txt([-4.4, 3.2], MOTION_NAME[m], 'accent', 18));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(MOTION_CARD[k], 26)) }),
  truth: ({ m, order }) => order.indexOf(m),
  reveal: ({ m }) => [truthText([4.4, 3.2], MOTION_CARD[m], 22)],
  hints: ({ m }) => [
    [box([-4.4, 3.2], 3.8, 0.6)],
    [note([4.4, 3.2], m === 'roll' || m === 'spin' ? 'it turns: ω' : 'no turning: v', 15)],
    [note([4.4, 2.6], m === 'spin' || m === 'lift' ? 'about / along z' : 'in table plane', 14)],
    [note([4.4, 2.0], 'z: table normal', 14)],
  ],
  misconceptions: [
    { test: (p, { m, order }) => m === 'roll' && order[p] === 'slide', hint: () => [note([0, -0.6], 'rolling turns about x, y', 15)] },
    { test: (p, { m, order }) => m === 'spin' && order[p] === 'roll', hint: () => [note([0, -0.6], 'spin is about the normal', 15)] },
  ],
}));

/** The bottom point's two velocity parts: +v carried by the centre, −ωR from the turning. */
const slipParts = (V: number, wR: number, role: Role): El2[] => [arr([-1, 0.3], [-1 + V * 0.8, 0.3], role, 'v', 2.5), ...(wR > 0 ? [arr([-1, 0.6], [-1 - wR * 0.8, 0.6], role, '−ωR', 2.5)] : [])];
P.push(defineProbe<{ V: number; R: number; w: number }, number>({
  id: 'contact.contact-velocity-parts/slip-speed', concept: 'contact.contact-velocity-parts', pattern: 'set-value', prompt: 'How fast does the touch point slide?', difficulty: 3,
  generate: (r) => { for (;;) { const V = r.pick([1, 2, 3]), R = r.pick([0.5, 1]), w = r.pick([0, 1, 2, 4]); if (Math.abs(V - w * R) <= 3 && V - w * R !== 0) return { V, R, w }; } },
  scene: ({ V, R, w }) => {
    const k = 1.6 / R, c: V2 = [-1, R * k * 0 + 1.6];
    return scene2([-6.6, -1.4, 6.6, 4.0], ...ground(-6.4, 6.4, 0), circ(c, 1.6, 'given', true), pt([-1, 0], 'accent', undefined, 6),
      arr(c, addP(c, [V * 0.8, 0]), 'accent', `v = ${V}`), ...(w > 0 ? curl(c, 1.95, 150, 40, 'accent', `ω = ${w} ⟳`) : []),
      txt([-5, 3.4], `radius ${n(R)}`, 'given', 17), txt([4.8, 3.4], 'slide = ?', 'accent', 20), txt([4.8, 2.7], '+ to the right', 'given', 14));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ V, R, w }) => cl(V - w * R),
  reveal: ({ V, R, w }) => [...slipParts(V, w * R, 'truth'), truthArrow([-1, 1.05], [-1 + (V - w * R) * 0.8, 1.05], `slide ${n(V - w * R)}`)],
  hints: ({ V, R, w }) => [
    [ring([-1, 0], 0.4)],
    [slipParts(V, w * R, 'hint')[0]!, note([4.8, 2.0], 'centre carries it', 15)],
    [...slipParts(V, w * R, 'hint').slice(1), note([4.8, 1.4], w > 0 ? 'spin drags bottom' : 'no spin here', 14)],
    [...(w > 0 ? [nudge([-1 + V * 0.8, 0.75], [-1 + (V - w * R) * 0.8, 0.75], 'tip to tail')] : []), note([4.8, 0.8], `${V} − ${n(w * R)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { V }) => p === V, hint: () => [note([0, -0.9], 'the turning drags it back', 15)] },
    { test: (p, { V, R, w }) => p === cl(V + w * R), hint: () => [note([0, -0.9], 'bottom moves against the spin', 15)] },
  ],
}));

// The same ω splits differently at different contacts: along the contact normal it is spin, across it is rolling.
const SS_C: V2 = [-1.0, 0.6], SS_R = 1.4, SS_CARD = ['spin ω_z', 'rolling ω_x, ω_y', 'both'];
const ssParts = (wa: number, ca: number) => { const along = Math.cos((wa - ca) * D); return { along, ans: Math.abs(along) < 1e-6 ? 1 : Math.abs(Math.abs(along) - 1) < 1e-6 ? 0 : 2 }; };
P.push(defineProbe<{ wa: number; ca: number; order: number[] }, number>({
  id: 'contact.contact-velocity-parts/same-spin-two-contacts', concept: 'contact.contact-velocity-parts', pattern: 'pick-picture', prompt: 'What does this spin do at the contact?', difficulty: 3,
  generate: (r) => ({ wa: r.pick([90, 0]), ca: r.pick([270, 0, 180, 315, 225]), order: r.shuffle([0, 1, 2]) }),
  scene: ({ wa, ca }) => {
    const k = addP(SS_C, mulP(u2(ca), SS_R)), t = u2(ca + 90), nn = u2(ca);
    return scene2([-6.6, -1.8, 6.6, 3.8], seg(addP(k, mulP(t, -2.2)), addP(k, mulP(t, 2.2)), 'fixed', 3),
      ...[-1.6, -0.8, 0, 0.8, 1.6].map((d) => seg(addP(k, mulP(t, d)), addP(addP(k, mulP(t, d - 0.25)), mulP(nn, 0.3)), 'fixed', 1.2)),
      circ(SS_C, SS_R, 'given', true), arr(addP(SS_C, mulP(u2(wa), -0.6)), addP(SS_C, mulP(u2(wa), 1.1)), 'accent', 'ω', 3.5), pt(k, 'accent', 'contact', 6),
      txt([4.4, 3.2], 'side view', 'given', 15), txt([4.4, 2.6], 'ω fixed in space', 'given', 14));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(SS_CARD[k]!, 22)) }),
  truth: ({ wa, ca, order }) => order.indexOf(ssParts(wa, ca).ans),
  reveal: ({ wa, ca }) => {
    const { along } = ssParts(wa, ca), nn = u2(ca + 180), w = u2(wa), ac = subP(w, mulP(nn, dotP(w, nn)));
    return [...(Math.abs(along) > 1e-6 ? [arr(SS_C, addP(SS_C, mulP(nn, 1.1 * dotP(w, nn))), 'truth', 'spin part', 2.5)] : []),
      ...(Math.hypot(ac[0], ac[1]) > 1e-6 ? [arr(SS_C, addP(SS_C, mulP(ac, 1.1)), 'truth', 'rolling part', 2.5)] : []),
      truthText([4.4, -1.2], SS_CARD[ssParts(wa, ca).ans]!, 18)];
  },
  hints: ({ ca }) => [
    [ring(addP(SS_C, mulP(u2(ca), SS_R)), 0.4)],
    [arr(addP(SS_C, mulP(u2(ca), SS_R)), addP(SS_C, mulP(u2(ca), SS_R - 1.0)), 'hint', 'n'), note([4.4, 1.6], 'contact normal n', 14)],
    [note([4.4, 1.0], 'split ω: along, across n', 14)],
    [note([4.4, 0.4], 'along n: spin', 14), note([4.4, -0.2], 'across n: rolling', 14)],
  ],
  misconceptions: [
    { test: (p, { wa, ca, order }) => order[p] === 0 && ssParts(wa, ca).ans !== 0 && wa === 90, hint: () => [note([0, 3.3], 'spin is about the normal', 15)] },
    { test: (p, { wa, ca, order }) => order[p] !== 2 && ssParts(wa, ca).ans === 2, hint: () => [note([0, 3.3], 'tilted normal: two parts', 15)] },
  ],
}));

// Slip at a wall contact: the ball's touching point moves with the centre plus ω × p, along the wall.
const WS_C: V2 = [-1.5, 0], WS_R = 1.5, WS_S = 0.8;
const WS_K: V2 = [WS_C[0] + WS_R, 0];
const wsParts = (V: number, wR: number, role: Role): El2[] => [
  ...(V !== 0 ? [arr(addP(WS_K, [0.35, 0]), addP(WS_K, [0.35, V * WS_S]), role, 'v', 2.5)] : []),
  arr(addP(WS_K, [0.35 + (V !== 0 ? 0.5 : 0), 0]), addP(WS_K, [0.35 + (V !== 0 ? 0.5 : 0), wR * WS_S]), role, 'ω × p', 2.5)];
P.push(defineProbe<{ V: number; w: number; R: number }, V2>({
  id: 'contact.contact-velocity-parts/wall-slip', concept: 'contact.contact-velocity-parts', pattern: 'place-vector', prompt: 'Draw the slip of the touching point.', difficulty: 3,
  generate: (r) => { for (;;) { const V = r.pick([-1, 0, 1, 1.5]), w = r.pick([-2, -1, 1, 2]), R = r.pick([0.5, 1]); const sl = V + w * R; if (sl !== 0 && Math.abs(sl) <= 3 && (V !== 0 || r() < 0.5)) return { V, w, R }; } },
  scene: ({ V, w, R }) => scene2([-6.6, -3.2, 6.6, 3.2], seg([WS_K[0], -3], [WS_K[0], 3], 'fixed', 3),
    ...[-2.4, -1.6, -0.8, 0, 0.8, 1.6, 2.4].map((y) => seg([WS_K[0], y], [WS_K[0] + 0.3, y - 0.25], 'fixed', 1.2)),
    circ(WS_C, WS_R, 'given', true), pt(WS_C, 'given', undefined, 3), pt(WS_K, 'accent', undefined, 6),
    ...(V !== 0 ? [arr(WS_C, addP(WS_C, [0, V * WS_S]), 'accent', `centre v = ${n(V)}`)] : [txt(addP(WS_C, [0, -0.45]), 'centre still', 'accent', 14)]),
    ...spin(WS_C, w, 'accent', `|ω| = ${n(Math.abs(w))}`, 0.7),
    txt([-5.2, 2.7], 'top view', 'given', 16), txt([-5.2, 2.1], `radius ${n(R)}`, 'given', 15), txt([4.6, 2.7], 'wall', 'fixed', 16), seg([4.2, -2.6], [4.2 + WS_S, -2.6], 'given', 3), txt([4.2 + WS_S / 2, -2.25], 'speed 1', 'given', 13)),
  widget: () => ({ k: 'vector', from: WS_K, start: addP(WS_K, [1.2, -0.9]), snap: 0.05 }),
  truth: ({ V, w, R }) => clP(addP(WS_K, [0, (V + w * R) * WS_S])),
  tolerance: 0.2,
  reveal: ({ V, w, R }) => [...wsParts(V, w * R, 'truth'), truthArrow(WS_K, addP(WS_K, [0, (V + w * R) * WS_S]), `slip ${n(V + w * R)}`)],
  hints: ({ V, w, R }) => [
    [ring(WS_K, 0.4)],
    [...wsParts(V, w * R, 'hint').slice(0, V !== 0 ? 1 : 0), note([4.6, 1.2], V !== 0 ? 'centre carries it' : 'centre stays put', 14)],
    [...wsParts(V, w * R, 'hint').slice(V !== 0 ? 1 : 0), note([4.6, 0.6], w > 0 ? '⟲ moves p up' : '⟳ moves p down', 14)],
    [note([4.6, 0.0], `${n(V)} + ${n(w * R)}`, 16), note([4.6, -0.6], 'along the wall', 14)],
  ],
  misconceptions: [
    { test: (q, { V }) => V !== 0 && dst(q, addP(WS_K, [0, V * WS_S])) < 0.2, hint: () => [note([0, -2.8], 'the spin moves p too', 15)] },
    { test: (q, { V, w, R }) => dst(q, addP(WS_K, [0, (V - w * R) * WS_S])) < 0.2, hint: () => [note([0, -2.8], 'check the spin direction', 15)] },
    { test: (q) => Math.abs(q[1]) < 0.2 && Math.abs(q[0] - WS_K[0]) > 0.4, hint: () => [note([0, -2.8], 'slip lies along the wall', 15)] },
  ],
}));
// ═════════════ 21. pure rolling and pure sliding ═════════════
const ROLL_CASES: [number, number][] = [[2, 2], [1, 1], [1.5, 1.5], [2, 0], [0, 2], [2, 1], [1, 2]];
P.push(defineProbe<{ cases: number[] }, number[]>({
  id: 'contact.rolling-contact/pick-pure-rolling', concept: 'contact.rolling-contact', pattern: 'pick-picture', prompt: 'Pick every clip that is pure rolling.', difficulty: 2,
  generate: (r) => { const a = r.int(1, 3); return { cases: r.shuffle([...r.shuffle([0, 1, 2]).slice(0, a), ...r.shuffle([3, 4, 5, 6]).slice(0, 4 - a)]) }; },
  scene: () => scene2([-6.6, -1.6, 6.6, 3.4], ...ground(-6.4, 6.4, 0), circ([0, 1.2], 1.2, 'given', true), seg([0, 1.2], [1.2, 1.2], 'given', 2), txt([0.6, 1.5], 'R = 1', 'given', 15),
    txt([-4.6, 2.8], 'v: centre speed', 'given', 15), txt([-4.6, 2.2], 'ω: turn rate ⟳', 'given', 15), txt([4.6, 2.8], 'no slip, spin', 'accent', 16)),
  widget: ({ cases }) => ({ k: 'pick', options: cases.map((k) => { const [v, w] = ROLL_CASES[k]!; return card([-1.9, -0.8, 2.1, 2.0], ...ground(-1.8, 2.0, -0.4), circ([0, 0.4], 0.8, 'given', true), v > 0 ? arr([0, 0.4], [0.5 * v + 0.2, 0.4], 'accent') : pt([0, 0.4], 'given', undefined, 3), ...(w > 0 ? curl([0, 0.4], 1.0, 150, 40, 'accent') : []), txt([-1.0, 1.7], `v = ${n(v)}`, 'given', 14), txt([1.0, 1.7], `ω = ${n(w)}`, 'given', 14)); }) }),
  truth: ({ cases }) => cases.map((k, i) => (k <= 2 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ cases }) => cases.map((k, i): El2 => txt([-4.6 + i * 3.1, -1.1], `${i + 1}: ${k <= 2 ? 'rolls' : 'slips'}`, k <= 2 ? 'truth' : 'fixed', 15)),
  hints: () => [
    [ring([0, 0], 0.4)],
    [note([4.6, 2.2], 'bottom stays still', 15)],
    [note([4.6, 1.6], 'v − ωR = 0', 16)],
    [note([4.6, 1.0], 'R = 1: v = ω', 15)],
  ],
  misconceptions: [
    { test: (p, { cases }) => p.some((i) => cases[i] === 3), hint: () => [note([0, 3.0], 'no turning: it skids', 15)] },
    { test: (p, { cases }) => p.some((i) => cases[i] === 4), hint: () => [note([0, 3.0], 'turning in place: it slips', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; w: number }, number>({
  id: 'contact.rolling-contact/centre-speed', concept: 'contact.rolling-contact', pattern: 'set-value', prompt: 'How fast does the centre move?', difficulty: 1,
  generate: (r) => ({ R: r.pick([0.5, 1, 1.5, 2]), w: r.pick([1, 2, 0.5]) }),
  scene: ({ R, w }) => scene2([-6.6, -1.4, 6.6, 4.0], ...ground(-6.4, 6.4, 0), circ([-1, 1.6], 1.6, 'given', true), seg([-1, 1.6], [0.6, 1.6], 'given', 2), txt([-0.2, 1.95], `R = ${n(R)}`, 'given', 16),
    ...curl([-1, 1.6], 1.95, 150, 40, 'accent', `ω = ${n(w)} rad/s`), arr([0.8, 1.6], [2.2, 1.6], 'accent', 'v = ?'), txt([4.6, 3.4], 'pure rolling', 'given', 18)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ R, w }) => cl(R * w),
  tolerance: 0.03,
  reveal: ({ R, w }) => [truthText([4.6, 2.4], `v = ${n(R * w)}`, 22)],
  hints: ({ R, w }) => [
    [ring([-1, 0], 0.4)],
    [note([4.6, 2.6], 'bottom stays still', 15)],
    [note([4.6, 2.0], 'v = ω R', 18)],
    [note([4.6, 1.4], `${n(w)} × ${n(R)}`, 18)],
  ],
  misconceptions: [
    { test: (p, { R, w }) => R !== 1 && Math.abs(p - w) < 0.03, hint: () => [note([0, 3.4], 'multiply by the radius', 15)] },
    { test: (p, { R, w }) => R !== 1 && Math.abs(p - w / R) < 0.03, hint: () => [note([0, 3.4], 'bigger wheels go faster', 15)] },
  ],
}));

P.push(defineProbe<{ mode: 'slide' | 'roll'; comps: number[] }, number[]>({
  id: 'contact.rolling-contact/must-be-zero', concept: 'contact.rolling-contact', pattern: 'pick-picture', prompt: 'Pick every part that must be zero.', difficulty: 2,
  generate: (r) => {
    const mode = r.pick(['slide', 'roll'] as const), zero = mode === 'slide' ? [2, 3, 4, 5] : [0, 1, 2, 5], free = [0, 1, 2, 3, 4, 5].filter((c) => !zero.includes(c));
    const a = r.int(2, 3);
    return { mode, comps: r.shuffle([...r.shuffle(zero).slice(0, a), ...r.shuffle(free).slice(0, 4 - a)]) };
  },
  scene: ({ mode }) => scene2([-6.6, -1.4, 6.6, 3.6], rect(-5, -1.0, 5, 0, 'fixed'), circ([0, 1.2], 1.2, 'given', true),
    ...(mode === 'slide' ? [arr([1.4, 1.2], [3.0, 1.2]), arr([1.4, 0.5], [3.0, 0.5])] : [...curl([0, 1.2], 1.55, 150, 40), arr([1.6, 1.2], [2.8, 1.2], 'accent', 'centre'), pt([0, 0], 'accent', 'contact', 6)]),
    txt([-4.2, 3.0], mode === 'slide' ? 'pure sliding' : 'pure rolling', 'accent', 22), txt([4.2, 3.0], '(v_x, v_y, v_z, ω_x, ω_y, ω_z)', 'given', 15)),
  widget: ({ comps }) => ({ k: 'pick', options: comps.map((c) => textCard(COMP[c]!, 30)) }),
  truth: ({ mode, comps }) => comps.map((c, i) => ((mode === 'slide' ? [2, 3, 4, 5] : [0, 1, 2, 5]).includes(c) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ mode }) => [truthText([0, -0.6], mode === 'slide' ? 'v_z = ω = 0' : 'v = 0, ω_z = 0', 20)],
  hints: ({ mode }) => [
    [box([-4.2, 3.0], 3.6, 0.7)],
    [note([4.2, 2.3], 'v_z = 0 always', 15)],
    [note([4.2, 1.7], mode === 'slide' ? 'no turning' : 'contact point: v = 0', 14)],
    [note([4.2, 1.1], mode === 'slide' ? 'every ω is zero' : 'only ω_x, ω_y free', 14)],
  ],
  misconceptions: [
    { test: (p, { comps }) => comps.some((c, i) => c === 2 && !p.includes(i)), hint: () => [note([0, 3.3], 'v_z = 0 keeps it touching', 15)] },
  ],
}));

// ═════════════ 22. equations of contact motion ═════════════
P.push(defineProbe<{ V: number; w: number; R: number; on: 'block' | 'finger' }, number>({
  id: 'contact.contact-equations/slide-or-roll', concept: 'contact.contact-equations', pattern: 'set-value', prompt: 'How far does the contact move?',
  promptFor: ({ on }) => `How far does it move on the ${on}?`, difficulty: 3,
  generate: (r) => { for (;;) { const V = r.pick([0, 1, 1.5, 2]), w = r.pick([0, 1, 2]), R = r.pick([0.5, 1]); if (V + w > 0) return { V, w, R, on: r.pick(['block', 'finger'] as const) }; } },
  scene: ({ V, w, R, on }) => {
    const c: V2 = [-1.5, 1.5];
    return scene2([-6.6, -1.6, 6.6, 4.0], rect(-6.2, -1.2, 6.2, 0, 'fixed'), circ(c, 1.5, 'given', true), pt([-1.5, 0], 'accent', undefined, 6),
      V > 0 ? arr(c, addP(c, [V * 0.9 + 0.3, 0]), 'accent', `centre v = ${n(V)}`) : txt(addP(c, [0.8, 0.3]), 'centre v = 0', 'accent', 15),
      ...(w > 0 ? curl(c, 1.85, 150, 40, 'accent', `ω = ${w} ⟳`) : []), txt([-1.5, 3.7], w === 0 ? 'ω = 0' : '', 'accent', 15),
      txt([4.4, 3.4], `finger radius ${n(R)}`, 'given', 15), txt([4.4, 2.8], 'for 2 seconds', 'given', 15), txt([4.4, 2.0], `on the ${on}?`, 'accent', 20));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 6, display: 'slider' }),
  truth: ({ V, w, R, on }) => cl(on === 'block' ? 2 * V : 2 * w * R),
  reveal: ({ V, w, R, on }) => [truthText([4.4, 0.6], `${n(on === 'block' ? 2 * V : 2 * w * R)}`, 24)],
  hints: ({ on }) => [
    [box([4.4, 2.0], 3.0, 0.6)],
    [note([4.4, 1.3], on === 'block' ? 'stays under centre' : 'rolling: new points', 14)],
    [note([4.4, 0.7], on === 'block' ? 'only v matters' : 'only ω matters', 15)],
    [note([4.4, 0.1], on === 'block' ? 'distance = v t' : 'arc = ω R t', 16)],
  ],
  misconceptions: [
    { test: (p, { V, w, R, on }) => on === 'finger' && w * R !== V && Math.abs(p - 2 * V) < 0.13, hint: () => [note([0, -0.6], 'flat block: finger point stays', 15)] },
    { test: (p, { V, w, R, on }) => on === 'block' && w * R !== V && Math.abs(p - 2 * w * R) < 0.13, hint: () => [note([0, -0.6], 'block: follow the centre', 15)] },
  ],
}));

// Contact travel = angle rolled / (K_f + K̃_o); page height = travel × DC_SY.
const DC_SY = 0.65, DC_F: [number, string][] = [[3, '× 3'], [2, '× 2'], [1.5, '× 1.5'], [0.5, '× 1/2'], [1 / 3, '× 1/3']];
const dcTravel = (f: number) => (x: number) => (((x - 0.5) / 5) * 2 * DC_SY) / f;
P.push(defineProbe<{ f: number; fl: string }, number[]>({
  id: 'contact.contact-equations/double-curvature', concept: 'contact.contact-equations', pattern: 'sketch-curve', prompt: 'Sketch the contact travel for the new curvature.', difficulty: 3,
  generate: (r) => { const [f, fl] = r.pick(DC_F); return { f, fl }; },
  scene: ({ f, fl }) => {
    const rn = 0.7 / f;
    return scene2([-6.6, -1.3, 6.6, 4.6],
      circ([-5.7, 1.6], 0.7, 'fixed', true), circ([-2.5, 1.6], rn, 'given', true), txt([-5.7, 0.5], 'before', 'fixed', 14), txt([-2.5, 1.6 - rn - 0.35], 'now', 'given', 14),
      txt([-3.6, 4.2], `K_f + K̃_o ${fl}`, 'accent', 18),
      ...plotAxes(0.5, 5.5, 0, 4.2, '', 'travel', [[0.5, '0'], [3, '1'], [5.5, '2']], [[DC_SY, '1'], [2 * DC_SY, '2'], [4 * DC_SY, '4'], [6 * DC_SY, '6']]),
      txt([3, -0.8], 'angle rolled (rad)', 'fixed', 14),
      graph(dcTravel(1), 0.5, 5.5, 'fixed', 12, true, 2), txt([4.6, 2 * DC_SY + 0.1], 'before', 'fixed', 13));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 21, yMin: 0, yMax: 4.2 }),
  truth: ({ f }) => samples(dcTravel(f), 0.5, 5.5, 21),
  // A straight line through 0 with the right end height; a flat line or the old line fails even when the new one is low.
  judge: (p, { f }) => {
    const t = samples(dcTravel(f), 0.5, 5.5, 21), rms = Math.sqrt(t.reduce((s2, v, i) => s2 + (p[i]! - v) ** 2, 0) / t.length), end = t[20]!;
    return { ok: rms <= 0.2 && Math.abs(p[20]! - end) <= 0.3 * end + 0.1, err: rms };
  },
  reveal: ({ f }) => [graph(dcTravel(f), 0.5, 5.5, 'truth', 12, false, 3), truthText([3, 4.4], f > 1 ? 'less travel' : 'more travel', 16), truthText([5.5, dcTravel(f)(5.5) + 0.35], n(2 / f), 16)],
  hints: ({ f }) => [
    [ring([5.5, 2 * DC_SY], 0.3)],
    [note([3, 4.4], 'travel = angle / K', 15)],
    [note([3, 3.8], f > 1 ? 'stiffer bend: less' : 'flatter: more', 15)],
    [mark([5.5, dcTravel(f)(5.5)], `${n(2 / f)}`)],
  ],
  misconceptions: [
    { test: (p, { f }) => Math.abs(p[20]! - 2 * f * DC_SY) < 0.3, hint: () => [note([3, 3.2], 'more curvature: less travel', 15)] },
  ],
}));

// Sliding without turning around a curved object: the contact stays on the line of centres, so it moves on the finger too (arc ρ_f θ).
const SO_O: V2 = [-0.6, -1.6], SO_K = 1.2;
const soPose = ({ ro, rf, th, s, flat }: { ro: number; rf: number; th: number; s: number; flat: boolean }) => {
  if (flat) { const y = -1.6 + rf * SO_K, c0: V2 = [-3.0, y], c1: V2 = [-3.0 + th / 20, y]; return { c0, c1, k0: addP(c0, [0, -rf * SO_K]), k1: addP(c1, [0, -rf * SO_K]), old1: addP(c1, [0, -rf * SO_K]) }; }
  const L = (ro + rf) * SO_K, a1 = 90 - s * th, c0 = addP(SO_O, mulP(u2(90), L)), c1 = addP(SO_O, mulP(u2(a1), L));
  return { c0, c1, k0: addP(SO_O, mulP(u2(90), ro * SO_K)), k1: addP(SO_O, mulP(u2(a1), ro * SO_K)), old1: addP(c1, [0, -rf * SO_K]) };
};
P.push(defineProbe<{ ro: number; rf: number; th: number; s: number; flat: boolean }, V2>({
  id: 'contact.contact-equations/slide-over-ball', concept: 'contact.contact-equations', pattern: 'place-point', prompt: 'Mark the new contact on the finger.', difficulty: 3,
  generate: (r) => ({ ro: r.pick([1, 1.5]), rf: r.pick([0.6, 0.9]), th: r.pick([30, 45, 60]), s: r.pick([1, -1]), flat: r() < 0.25 }),
  scene: (i) => {
    const { c0, c1, k0 } = soPose(i), R = i.rf * SO_K, mark0 = addP(c0, mulP(u2(135), R)), mark1 = addP(c1, mulP(u2(135), R));
    return scene2([-6.6, -3.5, 6.6, 3.6],
      ...(i.flat ? [rect(-6.2, -2.8, 4.4, -1.6, 'fixed')] : [circ(SO_O, i.ro * SO_K, 'fixed', true), pt(SO_O, 'fixed', undefined, 3)]),
      circ(c0, R, 'given', false, true), seg(c0, mark0, 'given', 1.5, true), pt(k0, 'fixed', 'old contact', 5),
      circ(c1, R, 'given', true), seg(c1, mark1, 'accent', 3), pt(c1, 'given', undefined, 3),
      txt([4.6, 3.0], 'slides, no turning', 'accent', 17), txt([4.6, 2.4], 'mark keeps direction', 'given', 14),
      txt([-4.8, 3.0], i.flat ? 'flat object' : `object ρ_o = ${n(i.ro)}`, 'fixed', 15), txt([-4.8, 2.4], `finger ρ_f = ${n(i.rf)}`, 'given', 15));
  },
  widget: () => ({ k: 'point', start: [4.8, -2.6], snap: 0.05 }),
  truth: (i) => clP(soPose(i).k1),
  tolerance: 0.2,
  reveal: (i) => {
    const { c1, k1, old1 } = soPose(i), a0 = -90, a1 = Math.atan2(k1[1] - c1[1], k1[0] - c1[0]) / D;
    return [truthPoint(clP(k1), 'contact'), ...(i.flat ? [truthText([4.6, -2.2], 'same finger point', 16)]
      : [arcE(c1, i.rf * SO_K + 0.2, Math.min(a0, a1), Math.max(a0, a1), 'truth', `ρ_f θ = ${n((i.rf * i.th * PI) / 180)}`), seg(old1, addP(old1, [0, -0.15]), 'truth', 2)])];
  },
  hints: (i) => {
    const { c1, old1 } = soPose(i), O = i.flat ? addP(c1, [0, -i.rf * SO_K - 0.6]) : SO_O;
    return [
      [ring(c1, i.rf * SO_K + 0.3)],
      [seg(O, c1, 'hint', 1.5, true), note([4.6, 1.6], 'line of centres', 14)],
      [note([4.6, 1.0], 'contact lies here', 14)],
      [mark(old1, 'old finger point'), note([4.6, 0.4], i.flat ? 'flat: point stays' : 'curved: point moves', 14)],
    ];
  },
  misconceptions: [
    { test: (q, i) => !i.flat && dst(q, soPose(i).old1) < 0.2, hint: () => [note([0, 3.1], 'the line of centres turned', 15)] },
  ],
}));

type PsiQ = 'psi' | 'stay' | 'break' | 'both';
const PSIQ_ANS: Record<PsiQ, number> = { psi: 3, stay: 0, break: 2, both: 1 };
const PSIQ_TXT: Record<PsiQ, string> = { psi: 'ψ changes', stay: 'finger point stays', break: 'contact breaks', both: 'moves on both' };
const VEL_TILES = ['v_x', 'ω_y', 'v_z', 'ω_z'];
P.push(defineProbe<{ q: PsiQ; order: number[] }, number>({
  id: 'contact.contact-equations/which-input', concept: 'contact.contact-equations', pattern: 'pick-picture', prompt: 'Which input causes this, by itself?', difficulty: 3,
  generate: (r) => ({ q: r.pick(['psi', 'stay', 'break', 'both'] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ q }) => {
    const c: V2 = [0, 1.4];
    const eff: El2[] = q === 'psi' ? [{ k: 'arc', c: [0, 0], r: 0.7, a0: 200 * D, a1: 340 * D, role: 'accent' }, txt([0, -0.6], 'u_f turns about n', 'accent', 14)]
      : q === 'stay' ? [pt([-1.5, 0], 'fixed', undefined, 5), arr([-1.4, -0.4], [-0.1, -0.4], 'accent'), pt([0, 0], 'accent', undefined, 6)]
        : q === 'break' ? [arr([0, 3.0], [0, 3.9], 'accent'), seg([-0.4, 0.1], [0.4, 0.1], 'accent', 2, true)]
          : [pt([-1.0, 0], 'fixed', undefined, 5), arr([-0.9, -0.4], [0.2, -0.4], 'accent'), arcE(c, 1.4, -120, -90, 'accent')];
    return scene2([-6.6, -1.4, 6.6, 4.2], rect(-5, -1.0, 5, 0, 'fixed'), circ(c, 1.4, 'given', true), ...eff, txt([-4.2, 3.6], PSIQ_TXT[q], 'accent', 20),
      txt([4.2, 3.6], 'ball tip, block', 'given', 14),
      arr([-5.8, 1.2], [-4.9, 1.2], 'fixed', 'x', 2), arr([-5.8, 1.2], [-5.8, 2.1], 'fixed', 'z', 2), txt([-6.15, 0.85], 'y ⊗', 'fixed', 14));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(VEL_TILES[k]!, 30)) }),
  truth: ({ q, order }) => order.indexOf(PSIQ_ANS[q]),
  reveal: ({ q }) => [truthText([4.2, 2.6], VEL_TILES[PSIQ_ANS[q]]!, 26)],
  hints: ({ q }) => [
    [box([-4.2, 3.6], 4.0, 0.6)],
    [note([4.2, 2.9], q === 'psi' ? 'a turn about n' : q === 'break' ? 'along the normal' : q === 'stay' ? 'no turning' : 'a rolling turn', 14)],
    [note([4.2, 2.3], q === 'psi' || q === 'both' ? 'it is an ω' : 'it is a v', 15)],
    [note([4.2, 1.7], q === 'psi' || q === 'break' ? 'z: the normal' : q === 'both' ? 'y: into the page' : 'x: in the table', 14)],
  ],
  misconceptions: [
    { test: (p, { q, order }) => q === 'psi' && order[p] === 1, hint: () => [note([0, 3.9], 'rolling tips; spin turns ψ', 15)] },
    { test: (p, { q, order }) => q === 'stay' && order[p] === 1, hint: () => [note([0, 3.9], 'rolling moves the finger point', 15)] },
  ],
}));

// ═════════════ 23. rolling contact equations ═════════════
P.push(defineProbe<{ r1: number; r2: number }, number>({
  id: 'contact.rolling-equations/two-balls', concept: 'contact.rolling-equations', pattern: 'set-value', prompt: 'How far does the contact move per radian?', difficulty: 3,
  generate: (r) => { const r1 = r.pick([1, 2, 3]); return { r1, r2: r() < 0.5 ? r1 : r.pick([1, 2, 3, 6]) }; },
  scene: ({ r1, r2 }) => {
    const k = 0.55;
    return scene2([-6.6, -3.6, 6.6, 3.8], circ([0, -r2 * k + 0.2], r2 * k, 'fixed', true), circ([0, r1 * k + 0.2], r1 * k, 'given', true), pt([0, 0.2], 'accent', undefined, 6),
      ...curl([0, r1 * k + 0.2], r1 * k + 0.35, 150, 40, 'accent', '1 rad'),
      txt([-4.8, 3.0], `finger ρ = ${r1}`, 'given', 17), txt([-4.8, -2.6], `object ρ = ${r2}`, 'fixed', 17), txt([4.8, 3.0], 'pure rolling', 'given', 16), txt([4.8, 2.3], 'on each body', 'given', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.05, start: 3, display: 'slider' }),
  truth: ({ r1, r2 }) => cl((r1 * r2) / (r1 + r2)),
  tolerance: 0.03,
  reveal: ({ r1, r2 }) => {
    const k = 0.55, sv = (r1 * r2) / (r1 + r2), co: V2 = [0, -r2 * k + 0.2], ao = 90 - (sv / r2) / D, cf = addP(co, mulP(u2(ao), (r1 + r2) * k));
    return [arcE(co, r2 * k, ao, 90, 'truth'), circ(cf, r1 * k, 'truth'), arcE(cf, r1 * k, 270 - 1 / D, ao + 180, 'truth'), pt(addP(co, mulP(u2(ao), r2 * k)), 'truth', undefined, 6),
      truthText([4.8, -2.4], `${n(sv)} on each`, 20)];
  },
  hints: ({ r1, r2 }) => [
    [ring([0, 0.2], 0.4)],
    [note([4.8, 1.5], '(K_f + K̃_o)⁻¹ ω', 16)],
    [note([4.8, 0.9], `1/${r1} + 1/${r2} = ${n(1 / r1 + 1 / r2)}`, 15)],
    [note([4.8, 0.3], 'then invert it', 15)],
  ],
  misconceptions: [
    { test: (p, { r1, r2 }) => Math.abs(p - r1) < 0.03 && r1 !== (r1 * r2) / (r1 + r2), hint: () => [note([0, -3.2], 'the object bends too', 15)] },
    { test: (p, { r1, r2 }) => Math.abs(p - (1 / r1 + 1 / r2)) < 0.03, hint: () => [note([0, -3.2], 'invert the sum', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; w0: number }, number[]>({
  id: 'contact.rolling-equations/double-rate', concept: 'contact.rolling-equations', pattern: 'sketch-curve', prompt: 'Sketch the contact speed on the finger.', difficulty: 2,
  generate: (r) => ({ R: r.pick([0.5, 1]), w0: r.pick([1, 1.5]) }),
  scene: ({ R, w0 }) => scene2([-6.6, -0.9, 6.6, 4.0], rect(-6.2, -0.6, -1.0, 0, 'fixed'), circ([-3.6, 1.2], 1.2, 'given', true), ...curl([-3.6, 1.2], 1.55, 150, 40, 'accent'),
    txt([-3.6, 3.4], `radius ${n(R)}, flat block`, 'given', 15), txt([-3.6, 2.85], `ω = ${n(w0)}, then ${n(2 * w0)}`, 'accent', 15),
    ...plotAxes(0.5, 5.5, 0, 3.4, 't', 'speed', [[0.5, '0'], [3, '1'], [5.5, '2']], [[1, '1'], [2, '2'], [3, '3']]), seg([3, 0], [3, 3.4], 'fixed', 1, true)),
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 21, yMin: 0, yMax: 3.4 }),
  truth: ({ R, w0 }) => samples((x) => (x < 3 - 1e-9 ? R * w0 : 2 * R * w0), 0.5, 5.5, 21),
  reveal: ({ R, w0 }) => [poly([[0.5, R * w0], [3, R * w0], [3, 2 * R * w0], [5.5, 2 * R * w0]], 'truth', false, 3)],
  hints: ({ R, w0 }) => [
    [ring([3, 0], 0.4)],
    [note([1.75, 3.0], 'speed ∝ ω', 15)],
    [mark([1.75, R * w0], `${n(R * w0)}`)],
    [note([4.25, 3.0], 'twice as fast', 15)],
  ],
  misconceptions: [
    { test: (p, { R, w0 }) => Math.abs(p[20]! - R * w0) < 0.25, hint: () => [note([3, 3.7], 'faster rolling, faster contact', 15)] },
  ],
}));

P.push(defineProbe<{ r1: number; r2: number; w: number }, V2>({
  id: 'contact.rolling-equations/contact-direction', concept: 'contact.rolling-equations', pattern: 'place-vector', prompt: 'Draw the contact’s velocity on the object.', difficulty: 3,
  generate: (r) => ({ r1: r.pick([1, 2]), r2: r.pick([1, 2, 4]), w: r.pick([-2, -1, 1, 2]) }),
  scene: ({ r1, r2, w }) => {
    const k = 0.6;
    return scene2([-6.6, -3.6, 6.6, 3.8], circ([0, -r2 * k], r2 * k, 'fixed', true), circ([0, r1 * k], r1 * k, 'given', true), pt([0, 0], 'accent', undefined, 6),
      ...spin([0, r1 * k], -w, 'accent', `ω = ${Math.abs(w)} ${w > 0 ? '⟳' : '⟲'}`, r1 * k + 0.35),
      txt([-4.8, 3.0], `finger ρ = ${r1}`, 'given', 16), txt([-4.8, -3.0], `object ρ = ${r2}`, 'fixed', 16), txt([4.8, 3.0], 'object held still', 'given', 14));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [0, -1.2], snap: 0.05 }),
  truth: ({ r1, r2, w }) => [cl((w * r1 * r2) / (r1 + r2)), 0],
  tolerance: 0.2,
  reveal: ({ r1, r2, w }) => [truthArrow([0, 0], [cl((w * r1 * r2) / (r1 + r2)), 0], `${n(Math.abs((w * r1 * r2) / (r1 + r2)))}`)],
  hints: ({ r1, r2, w }) => [
    [ring([0, 0], 0.4)],
    [nudge([0, -0.5], [w > 0 ? 1 : -1, -0.5], w > 0 ? 'rolls right' : 'rolls left')],
    [note([4.8, 1.6], 'speed = ω / (1/ρ_f + 1/ρ_o)', 13)],
    [note([4.8, 1.0], `1/${r1} + 1/${r2} = ${n(1 / r1 + 1 / r2)}`, 14)],
  ],
  misconceptions: [
    { test: (q, { r1, r2, w }) => dst(q, [-(w * r1 * r2) / (r1 + r2), 0]) < 0.25, hint: () => [note([0, 3.4], 'a ⟳ wheel moves right', 15)] },
    { test: (q, { r1, w }) => dst(q, [w * r1, 0]) < 0.2 && w * r1 !== 0, hint: () => [note([0, 3.4], 'the object bends too', 15)] },
  ],
}));

// The book's finger frame L_f has z into the object, so its y is the world y flipped; ω's components follow.
const LF_O: V2 = [3.0, 0], LF_S = 0.8;
P.push(defineProbe<{ wx: number; wy: number }, V2>({
  id: 'contact.rolling-equations/finger-frame-omega', concept: 'contact.rolling-equations', pattern: 'place-point', prompt: 'Place ω in the finger’s contact frame.', difficulty: 3,
  generate: (r) => ({ wx: r.pick([-2, -1, 1, 2]), wy: r.pick([-2, -1, 1, 2]) }),
  scene: ({ wx, wy }) => {
    const B: V2 = [-3.6, -0.2];
    return scene2([-6.8, -3.2, 6.8, 3.4], circ(B, 1.6, 'given', true), pt(B, 'accent', 'contact', 6),
      arr(addP(B, [-2.9, -2.4]), addP(B, [-2.0, -2.4]), 'fixed', 'x', 2), arr(addP(B, [-2.9, -2.4]), addP(B, [-2.9, -1.5]), 'fixed', 'y', 2), txt(addP(B, [-3.2, -2.75]), 'z ⊙', 'fixed', 13), txt(addP(B, [-2.4, -1.2]), 'world', 'fixed', 13),
      arr(B, addP(B, [1.0, 0]), 'given', 'x', 2.5), arr(B, addP(B, [0, -1.0]), 'given', 'y', 2.5), txt(addP(B, [-0.45, 0.35]), 'z ⊗', 'given', 14), txt(addP(B, [1.2, -0.9]), 'L_f', 'given', 16),
      txt([-3.6, 2.8], 'top view', 'given', 14), txt([-3.6, 2.2], `world ω = (${wx}, ${wy})`, 'accent', 18),
      ...[-2, -1, 1, 2].flatMap((k): El2[] => [seg([LF_O[0] + k * LF_S, -2.4], [LF_O[0] + k * LF_S, 2.4], 'fixed', 1), seg([LF_O[0] - 2.4, k * LF_S], [LF_O[0] + 2.4, k * LF_S], 'fixed', 1)]),
      arr([LF_O[0] - 2.5, 0], [LF_O[0] + 2.7, 0], 'fixed', 'ω_x in L_f', 1.5), arr([LF_O[0], -2.5], [LF_O[0], 2.7], 'fixed', 'ω_y in L_f', 1.5),
      txt([LF_O[0] + LF_S, -0.3], '1', 'fixed', 12), txt([LF_O[0] - 0.25, LF_S], '1', 'fixed', 12));
  },
  widget: () => ({ k: 'point', start: [6.2, -2.8], snap: 0.05 }),
  truth: ({ wx, wy }) => clP([LF_O[0] + wx * LF_S, -wy * LF_S]),
  tolerance: 0.25,
  reveal: ({ wx, wy }) => [truthPoint(clP([LF_O[0] + wx * LF_S, -wy * LF_S]), `(${wx}, ${-wy})`),
    truthArrow([-3.6, -0.2], [-3.6 + wy * 0.5, -0.2 - wx * 0.5], 'contact moves'), truthText([3.0, -2.9], 'book: ρ(−ω_y, ω_x) in L_f', 14)],
  hints: ({ wx, wy }) => [
    [box([-3.6, 2.2], 3.4, 0.6)],
    [note([3.0, 3.0], 'x axes agree', 14)],
    [note([3.0, 2.5], 'y axes opposite', 14)],
    [note([-0.4, -2.9], `ω_y: ${wy} → ${-wy}`, 15)],
  ],
  misconceptions: [
    { test: (q, { wx, wy }) => dst(q, [LF_O[0] + wx * LF_S, wy * LF_S]) < 0.25, hint: () => [note([0, 3.0], 'L_f y points down', 15)] },
    { test: (q, { wx, wy }) => dst(q, [LF_O[0] - wx * LF_S, wy * LF_S]) < 0.25, hint: () => [note([0, 3.0], 'x does not flip', 15)] },
    { test: (q, { wx, wy }) => wx !== wy && dst(q, [LF_O[0] + wy * LF_S, wx * LF_S]) < 0.25, hint: () => [note([0, 3.0], 'components keep their axes', 15)] },
  ],
}));

// ═════════════ 24. a ball rolling on a plane ═════════════
P.push(defineProbe<{ R: number; th: number; ax: number }, V2>({
  id: 'contact.sphere-on-plane/new-contact', concept: 'contact.sphere-on-plane', pattern: 'place-point', prompt: 'Where is the new contact on the table?', difficulty: 3,
  generate: (r) => ({ R: r.pick([1, 2]), th: r.pick([0.5, 1, 1.5]), ax: r.pick([0, 90, 180, 270]) }),
  scene: ({ R, th, ax }) => scene2([-6.6, -3.4, 6.6, 3.4], { k: 'grid', step: 1, role: 'fixed', labels: 1 }, circ([0, 0], R, 'given', true), pt([0, 0], 'accent', 'contact', 7),
    arr(mulP(u2(ax), -0.4), mulP(u2(ax), 1.6), 'accent', 'ω axis', 3.5), txt([-4.8, 2.9], 'top view, z up', 'given', 15), txt([-4.8, 2.3], `ρ = ${R}`, 'given', 17),
    txt([4.8, 2.9], `rolls ${n(th)} rad`, 'accent', 17), txt([4.8, 2.3], 'right-hand rule', 'given', 14)),
  widget: () => ({ k: 'point', start: [-0.6, 0.6], snap: 0.05 }),
  truth: ({ R, th, ax }) => clP(mulP(u2(ax - 90), R * th)),
  tolerance: 0.2,
  reveal: ({ R, th, ax }) => [truthArrow([0, 0], clP(mulP(u2(ax - 90), R * th))), truthPoint(clP(mulP(u2(ax - 90), R * th)), 'new')],
  hints: ({ R, th, ax }) => [
    [ring([0, 0], 0.4)],
    [nudge([0, 0], mulP(u2(ax - 90), 1.0), 'ω × z')],
    [note([4.8, 1.6], `distance ρθ = ${n(R * th)}`, 14)],
    [seg(mulP(u2(ax - 90), -3), mulP(u2(ax - 90), 3), 'hint', 1.5, true)],
  ],
  misconceptions: [
    { test: (q, { R, th, ax }) => dst(q, mulP(u2(ax + 90), R * th)) < 0.25, hint: () => [note([0, -3.0], 'curl fingers along ω', 15)] },
    { test: (q, { R, th, ax }) => dst(q, mulP(u2(ax), R * th)) < 0.25, hint: () => [note([0, -3.0], 'it rolls across the axis', 15)] },
  ],
}));

const LOOP_TXT = ['back the same', 'turned about vertical', 'flipped upside down'];
P.push(defineProbe<{ L: number; order: number[] }, number>({
  id: 'contact.sphere-on-plane/square-loop', concept: 'contact.sphere-on-plane', pattern: 'pick-picture', prompt: 'After the loop, how is the ball turned?', difficulty: 4,
  generate: (r) => ({ L: r.pick([0.5, 0.6]), order: r.shuffle([0, 1, 2]) }),
  scene: ({ L }) => {
    const s = 3.2;
    return scene2([-6.6, -3.0, 6.6, 3.2], poly(rectPts(-s / 2, -s / 2 - 0.4, s / 2, s / 2 - 0.4), 'accent', false, 3, true),
      ...[[0, -1], [1, 0], [0, 1], [-1, 0]].map(([a, b], i) => arr([(a! * s) / 2 - (b! * 0.3) * 0 , (b! * s) / 2 - 0.4], [(a! * s) / 2 + [1, 0, -1, 0][i]! * 0.6, (b! * s) / 2 - 0.4 + [0, 1, 0, -1][i]! * 0.6], 'accent')),
      circ([-s / 2, -s / 2 - 0.4], 0.45, 'given', true), arr([-s / 2, -s / 2 - 0.4], [-s / 2, -s / 2 - 0.4 + 0.45], 'given', 'mark'),
      txt([-4.8, 2.6], 'top view', 'given', 15), txt([-4.8, 2.0], `side = ${L} ρ`, 'given', 15), txt([4.8, 2.6], 'rolls, no slip', 'given', 15), txt([4.8, 2.0], 'back to start', 'given', 15));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(LOOP_TXT[k]!, 18)) }),
  truth: ({ order }) => order.indexOf(1),
  reveal: ({ L }) => [truthText([4.8, -1.4], 'turned about vertical', 18), truthText([4.8, -2.1], `by ≈ ${L === 0.5 ? 14 : 20}°`, 16)],
  hints: () => [
    [ring([-1.6, -2.0], 0.6)],
    [note([4.8, 1.2], 'rolls don’t commute', 15)],
    [note([4.8, 0.6], 'small loop: small', 14)],
    [note([4.8, 0.0], 'ψ drifts each side', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 0, hint: () => [note([0, -2.7], 'four rolls leave a twist', 15)] },
  ],
}));

P.push(defineProbe<{ u: number; w: number }, number>({
  id: 'contact.sphere-on-plane/psi-drift', concept: 'contact.sphere-on-plane', pattern: 'set-value', prompt: 'Set ψ̇ for this rolling rate.', difficulty: 3,
  generate: (r) => ({ u: r.pick([-45, -30, 0, 30, 45, 60]), w: r.pick([1, 2, -1]) }),
  scene: ({ u, w }) => {
    const c = ballPt(1, u, 20), p = pp(GJ, c);
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 40), pt(p, 'accent', 'contact', 7),
      txt([-5, 2.6], `contact at u = ${u}°`, 'given', 16), txt([-5, 1.9], `ω_x = ${w}`, 'accent', 20), txt([-5, 1.2], 'ω_y = 0', 'given', 16), txt([-5, -2.6], 'ball on a table', 'given', 14));
  },
  widget: () => ({ k: 'value', min: -3.5, max: 3.5, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ u, w }) => cl(-Math.tan(u * D) * w),
  tolerance: 0.05,
  reveal: ({ u, w }) => [truthText([-5, -1.6], `ψ̇ = ${n(-Math.tan(u * D) * w)}`, 20)],
  hints: ({ u }) => [
    [box([-5, 2.6], 3.4, 0.6)],
    [note([-5, 0.4], 'ψ̇ = −tan u · ω_x', 15)],
    [note([-5, -0.2], u === 0 ? 'equator: tan 0 = 0' : `tan ${u}° = ${n(Math.tan(u * D))}`, 15)],
    [note([-5, -0.8], 'mind the minus', 15)],
  ],
  misconceptions: [
    { test: (p, { u, w }) => u !== 0 && Math.abs(p - Math.tan(u * D) * w) < 0.05, hint: () => [note([2, -2.9], 'sign: −tan u', 15)] },
    { test: (p, { u }) => u !== 0 && Math.abs(p) < 0.05, hint: () => [note([2, -2.9], 'off the equator ψ drifts', 15)] },
  ],
}));

// The contact's longitude on the finger ball: arc speed ρ ω_x on a latitude circle of radius ρ cos u_f, so v̇_f = ω_x / cos u_f.
P.push(defineProbe<{ rho: number; u: number; w: number }, number>({
  id: 'contact.sphere-on-plane/ball-longitude', concept: 'contact.sphere-on-plane', pattern: 'set-value', prompt: 'How fast does the contact longitude change?', difficulty: 3,
  generate: (r) => ({ rho: r.pick([1, 2]), u: r.pick([0, 30, 45, 60]), w: r.pick([1, 2]) }),
  scene: ({ rho, u, w }) => {
    const c = ballPt(1, u, 20), p = pp(GJ, c);
    return scene2([-7, -3.2, 7, 3.4], ...globe(GJ, 1, [-60, -30, 0, 30, 60], [20, 60, 100, 140], 'fixed', 40),
      ...curve3(GJ, (t) => ballPt(1, u, t), -60, 100, 40, 'accent', ballFront(GJ), 3), arr(p, pp(GJ, ballPt(1, u, 40)), 'accent', 'v'), pt(p, 'accent', 'contact', 7),
      txt([-5, 2.6], `finger ball ρ = ${n(rho)}`, 'given', 16), txt([-5, 1.9], `contact u_f = ${u}°`, 'given', 16), txt([-5, 1.2], `ω_x = ${w}, ω_y = 0`, 'accent', 18),
      txt([-5, -2.6], 'ball on a table', 'given', 14), txt([5, 2.6], 'v̇_f = ?', 'accent', 20), txt([5, 1.9], 'rad per second', 'given', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 4.5, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ u, w }) => cl(w / Math.cos(u * D)),
  tolerance: 0.05,
  reveal: ({ u, w }) => [...stepRadius(u, 'dv', 'truth', 'radius ρ cos u_f'), truthText([5, -2.4], `${w} / cos ${u}° = ${n(w / Math.cos(u * D))}`, 18)],
  hints: ({ rho, u, w }) => [
    [ring(pp(GJ, ballPt(1, u, 20)), 0.35)],
    [note([5, 1.2], `contact speed ρ ω_x = ${n(rho * w)}`, 14)],
    [...stepRadius(u, 'dv', 'hint', 'radius ρ cos u_f'), note([5, 0.6], 'angle = speed / radius', 14)],
    [note([5, 0.0], `ω_x / cos ${u}°`, 16)],
  ],
  misconceptions: [
    { test: (p, { u, w }) => u !== 0 && Math.abs(p - w) < 0.05, hint: () => [note([2, -2.9], 'small circle: angle grows faster', 15)] },
    { test: (p, { u, w }) => u !== 0 && Math.abs(p - w * Math.cos(u * D)) < 0.05, hint: () => [note([2, -2.9], 'divide by cos u_f', 15)] },
    { test: (p, { rho, u, w }) => rho !== 1 && Math.abs(p - (rho * w) / Math.cos(u * D)) < 0.05, hint: () => [note([2, -2.9], 'ρ cancels out', 15)] },
  ],
}));

// ═════════════ 25. rolling in the plane ═════════════
P.push(defineProbe<{ R: number; th: number; on: 'disk' | 'line' }, number>({
  id: 'contact.planar-rolling/arc-lengths', concept: 'contact.planar-rolling', pattern: 'set-value', prompt: 'How far does the contact travel?', promptFor: ({ on }) => `Contact travel on the ${on}?`, difficulty: 2,
  generate: (r) => ({ R: r.pick([1, 1.5, 2]), th: r.pick([0.5, 1, 1.5]), on: r.pick(['disk', 'line'] as const) }),
  scene: ({ R, th, on }) => scene2([-6.6, -1.4, 6.6, 4.0], ...ground(-6.4, 6.4, 0), circ([-2, 1.6], 1.6, 'given', true), pt([-2, 0], 'accent', 's = 0', 6),
    ...curl([-2, 1.6], 1.95, 150, 40, 'accent', `${n(th)} rad`), txt([-2, 1.9], `R = ${n(R)}`, 'given', 16), txt([3.6, 3.2], `s_${on === 'disk' ? 'f' : 'o'} = ?`, 'accent', 24), txt([3.6, 2.4], 'unit-speed charts', 'given', 14)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 4, display: 'slider' }),
  truth: ({ R, th }) => cl(R * th),
  tolerance: 0.03,
  reveal: ({ R, th }) => [truthText([3.6, 1.4], `${n(R * th)} on both`, 20)],
  hints: ({ R, th }) => [
    [box([3.6, 3.2], 2.4, 0.7)],
    [note([3.6, 1.6], 'no slip: equal', 15)],
    [note([3.6, 1.0], 'line: K = 0', 15)],
    [note([3.6, 0.4], `${n(th)} × ${n(R)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { R, th }) => R !== 1 && Math.abs(p - th) < 0.03, hint: () => [note([0, 3.5], 'arc = angle × radius', 15)] },
  ],
}));

const rocEll = (a: number, b: number, phiDeg: number) => { const t = (-90 + phiDeg) * D; return (a * a * b * b) / (a * a * Math.cos(t) ** 2 + b * b * Math.sin(t) ** 2) ** 1.5; };
P.push(defineProbe<{ a: number; b: number }, number[]>({
  id: 'contact.planar-rolling/ellipse-speed', concept: 'contact.planar-rolling', pattern: 'sketch-curve', prompt: 'Sketch the contact speed over one turn.', difficulty: 4,
  generate: (r) => { const [a, b] = r.pick([[2, 1], [1.6, 1], [1.8, 1.2]] as const); return { a, b }; },
  scene: ({ a, b }) => scene2([-6.6, -0.9, 6.6, 4.8], ...ground(-6.4, -1.2, 0), poly(Array.from({ length: 48 }, (_, i) => addP([-3.8, b * 0.7], [a * 0.7 * Math.cos(i * PI / 24), b * 0.7 * Math.sin(i * PI / 24)])), 'given', true, 2, true),
    ...curl([-3.8, b * 0.7], b * 0.7 + 0.3, 150, 40, 'accent', 'ω = 1'), txt([-3.8, 3.8], `axes ${n(a)}, ${n(b)}`, 'given', 15), txt([-3.8, 3.2], 'flat side down', 'given', 13),
    ...plotAxes(0.5, 5.5, 0, 4.4, 'turn', 'speed', [[0.5, '0'], [1.75, '¼'], [3, '½'], [4.25, '¾'], [5.5, '1']], [[1, '1'], [2, '2'], [4, '4']])),
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 33, yMin: 0, yMax: 4.4 }),
  truth: ({ a, b }) => samples((x) => rocEll(a, b, ((x - 0.5) / 5) * 360), 0.5, 5.5, 33),
  reveal: ({ a, b }) => [graph((x) => rocEll(a, b, ((x - 0.5) / 5) * 360), 0.5, 5.5, 'truth', 60, false, 3), truthText([3, 4.6], 'speed = ω / K_f', 15)],
  hints: ({ a, b }) => [
    [ring([0.5, (a * a) / b], 0.3)],
    [note([3, 4.6], 'flat part: fast', 15)],
    [mark([0.5, (a * a) / b], `a²/b = ${n((a * a) / b)}`), mark([1.75, (b * b) / a], `b²/a = ${n((b * b) / a)}`)],
    [note([3, 4.0], 'two bumps', 15)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => p[8]! > (a * a) / b * 0.7, hint: () => [note([3, 3.4], 'pointy ends: slow contact', 15)] },
  ],
}));

// A finger disk rolls (relative turn φ) on an object disk or inside a cup: the contact moves the same arc s
// on both, with s (1/ρ_f ± 1/ρ_o) = φ (the cup's curvature counts negative).
const tdS = (r1: number, r2: number, cup: boolean, phi: number) => phi / (1 / r1 + (cup ? -1 : 1) / r2);
const TD_K = 0.65;
const tdGeo = (r1: number, r2: number, cup: boolean, phi: number) => {
  const sv = tdS(r1, r2, cup, phi), y0 = cup ? -2.2 : -0.6;
  const co: V2 = cup ? [0, y0 + r2 * TD_K] : [0, y0 - r2 * TD_K], cf0: V2 = [0, y0 + r1 * TD_K];
  const a1 = cup ? -90 + (sv / r2) / D : 90 - (sv / r2) / D;           // new contact, seen from the object's centre
  const c1 = addP(co, mulP(u2(a1), r2 * TD_K)), cf1 = cup ? addP(co, mulP(u2(a1), (r2 - r1) * TD_K)) : addP(co, mulP(u2(a1), (r1 + r2) * TD_K));
  const fNew = cup ? a1 : a1 - 180, fOld = -90 - phi / D;                  // on the moved finger: new contact and the old touching point
  return { sv, y0, co, cf0, a1, c1, cf1, fNew, fOld };
};
P.push(defineProbe<{ r1: number; r2: number; cup: boolean; phi: number }, number>({
  id: 'contact.planar-rolling/two-disks', concept: 'contact.planar-rolling', pattern: 'set-value', prompt: 'How far does the contact move on each?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const cup = r() < 0.4, [r1, r2] = cup ? r.pick([[1, 3], [1, 2], [2, 3], [1.5, 3]] as const) : r.pick([[1, 3], [3, 1], [1, 2], [2, 1], [1, 1], [2, 2]] as const), phi = r.pick([0.5, 1]);
      const sv = tdS(r1, r2, cup, phi);
      if (sv <= 3.5 && Math.abs(sv - phi * r1) > 0.1) return { r1, r2, cup, phi };
    }
  },
  scene: ({ r1, r2, cup, phi }) => {
    const g = tdGeo(r1, r2, cup, phi), cf = g.cf0, y0 = g.y0;
    const obj: El2[] = cup ? [poly(Array.from({ length: 41 }, (_, i) => addP(g.co, mulP(u2(195 + (i * 150) / 40), r2 * TD_K))), 'given', false, 3)] : [circ(g.co, r2 * TD_K, 'fixed', true)];
    return scene2([-6.6, -3.6, 6.6, 3.8], ...obj, circ(cf, r1 * TD_K, 'given', true), seg(cf, [0, y0], 'given', 1.2, true), pt([0, y0], 'accent', undefined, 6),
      ...curl(cf, r1 * TD_K + 0.3, 150, 40, 'accent', `φ = ${n(phi)} rad`),
      txt([-4.8, 3.0], `finger ρ = ${n(r1)}`, 'given', 16), txt([-4.8, 2.3], cup ? `cup ρ = ${n(r2)}` : `object ρ = ${n(r2)}`, 'fixed', 16),
      txt([4.8, 3.0], 'pure rolling', 'given', 16), txt([4.8, 2.3], 's = ?', 'accent', 22));
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 4, display: 'slider' }),
  truth: ({ r1, r2, cup, phi }) => cl(tdS(r1, r2, cup, phi)),
  tolerance: 0.03,
  reveal: ({ r1, r2, cup, phi }) => {
    const g = tdGeo(r1, r2, cup, phi), base = cup ? -90 : 90;
    return [arcE(g.co, r2 * TD_K, Math.min(base, g.a1), Math.max(base, g.a1), 'truth'), circ(g.cf1, r1 * TD_K, 'truth'),
      arcE(g.cf1, r1 * TD_K, Math.min(g.fOld, g.fNew), Math.max(g.fOld, g.fNew), 'truth'), pt(g.c1, 'truth', undefined, 6),
      truthText([4.8, -2.4], `s = ${n(g.sv)} on each`, 19)];
  },
  hints: ({ r1, r2, cup, phi }) => [
    [ring([0, tdGeo(r1, r2, cup, phi).y0], 0.4)],
    [note([4.8, 1.5], 'equal arcs', 15)],
    [note([4.8, 0.9], cup ? '1/ρ_f − 1/ρ_cup' : '1/ρ_f + 1/ρ_o', 16)],
    [note([4.8, 0.3], `s × ${n(1 / r1 + (cup ? -1 : 1) / r2)} = ${n(phi)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { r1, phi }) => Math.abs(p - phi * r1) < 0.03, hint: ({ cup }) => [note([0, 3.4], cup ? 'the cup bends back' : 'the object bends too', 15)] },
    { test: (p, { r1, r2, cup, phi }) => cup && Math.abs(p - tdS(r1, r2, false, phi)) < 0.03, hint: () => [note([0, 3.4], 'a cup subtracts', 15)] },
    { test: (p, { r1, r2, cup, phi }) => Math.abs(p - phi * (cup ? r2 - r1 : r1 + r2)) < 0.03, hint: () => [note([0, 3.4], 'add curvatures, not radii', 15)] },
  ],
}));

// ═════════════ 26. rolling to steer the contact ═════════════
// Semi-axes (a along the normal, b along x, c along y) give the tip radii ρ_x = b²/a, ρ_y = c²/a.
const SR_AXES: [number, number, number][] = [[2, 2, 1], [2, 1, 2], [1, 1, 1.5], [1, 1.5, 1], [0.5, 1, 0.5], [0.5, 0.5, 1]];
P.push(defineProbe<{ rx: number; ry: number; s: number; dir: number; ax: [number, number, number] | null }, V2>({
  id: 'contact.steer-contact/steer-rates', concept: 'contact.steer-contact', pattern: 'place-vector', prompt: 'Draw the rolling rates that steer the contact.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const ax = r() < 0.5 ? r.pick(SR_AXES) : null, rx = ax ? cl((ax[1] * ax[1]) / ax[0]) : r.pick([0.5, 1, 2]), ry = ax ? cl((ax[2] * ax[2]) / ax[0]) : r.pick([0.5, 1, 2]), s = r.pick([1, 2]), dir = r.pick([0, 90, 180, 270]);
      if (s / (dir % 180 === 0 ? rx : ry) <= 2.5 && rx !== ry) return { rx, ry, s, dir, ax };
    }
  },
  scene: ({ rx, ry, s, dir, ax }) => {
    const B: V2 = [-3.6, 0], O: V2 = [3.2, 0];
    return scene2([-6.8, -3.2, 6.8, 3.4], rect(-6.2, -2.4, -1.0, 2.4, 'fixed'), poly(Array.from({ length: 40 }, (_, i) => addP(B, [rx * 0.45 * Math.cos(i * PI / 20), ry * 0.45 * Math.sin(i * PI / 20)])), 'given', true, 2, true),
      pt(B, 'accent', undefined, 6), arr(B, addP(B, mulP(u2(dir), 1.6)), 'accent', `speed ${s}`),
      txt([-3.6, 2.9], ax ? `a = ${n(ax[0])}, b = ${n(ax[1])}, c = ${n(ax[2])}` : `ρ_x = ${n(rx)}, ρ_y = ${n(ry)}`, 'given', 15), ...(ax ? [txt([-3.6, -2.75], 'semi-axes: a normal, b x, c y', 'given', 12)] : []),
      txt([-5.4, 2.0], 'top view, z up', 'given', 13), arr([-5.9, 1.2], [-5.1, 1.2], 'fixed', 'x', 2), arr([-5.9, 1.2], [-5.9, 2.0 - 0.3], 'fixed', 'y', 2),
      ...[-2, -1, 1, 2].flatMap((k): El2[] => [seg([O[0] + k, -2.6], [O[0] + k, 2.6], 'fixed', 1), seg([O[0] - 2.6, k], [O[0] + 2.6, k], 'fixed', 1)]),
      arr([O[0] - 2.6, 0], [O[0] + 2.8, 0], 'fixed', 'ω_x', 1.5), arr([O[0], -2.6], [O[0], 2.8], 'fixed', 'ω_y', 1.5), txt([O[0], 3.1], 'rolling rates', 'given', 15));
  },
  widget: () => ({ k: 'vector', from: [3.2, 0], start: [4.2, 1.0], snap: 0.05 }),
  truth: ({ rx, ry, s, dir }) => { const t = u2(dir); return clP([3.2 + (-s * t[1]) / ry, (s * t[0]) / rx]); },
  tolerance: 0.2,
  reveal: ({ rx, ry, s, dir }) => { const t = u2(dir); return [truthArrow([3.2, 0], clP([3.2 + (-s * t[1]) / ry, (s * t[0]) / rx]), 'ω')]; },
  hints: ({ rx, ry, s, dir, ax }) => [
    [ring([-3.6, 0], 0.5)],
    [note([3.2, -2.9], dir % 180 === 0 ? 'along x: use ω_y' : 'along y: use ω_x', 14)],
    [note([-3.6, -2.9], 'v = (ρ_x ω_y, −ρ_y ω_x)', 14)],
    [note([-3.6, -2.3], dir % 180 === 0 ? `ω_y = ${n(s)}/${n(rx)}` : `|ω_x| = ${n(s)}/${n(ry)}`, 14), ...(ax ? [note([-3.6, -1.7], `ρ_x = b²/a = ${n(rx)}, ρ_y = c²/a = ${n(ry)}`, 13)] : [])],
  ],
  misconceptions: [
    { test: (q, { rx, ry, s, dir }) => { const t = u2(dir); return dst(q, [3.2 + (s * t[1]) / ry, (-s * t[0]) / rx]) < 0.2; }, hint: () => [note([0, 3.1], 'right-hand rule: flip it', 15)] },
    { test: (q, { s, dir }) => { const t = u2(dir); return dst(q, [3.2 + s * t[0], s * t[1]]) < 0.2; }, hint: () => [note([0, 3.1], 'roll across, not along', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; v: number }, number>({
  id: 'contact.steer-contact/rate-for-speed', concept: 'contact.steer-contact', pattern: 'set-value', prompt: 'What rolling rate gives this contact speed?', difficulty: 2,
  generate: (r) => { for (;;) { const R = r.pick([0.5, 1, 2]), v = r.pick([1, 2, 3]); if (v / R <= 6) return { R, v }; } },
  scene: ({ R, v }) => scene2([-6.6, -1.4, 6.6, 4.0], rect(-6.2, -1.0, 6.2, 0, 'fixed'), circ([-2, 1.6], 1.6, 'given', true), txt([-2, 1.9], `ρ = ${n(R)}`, 'given', 16), pt([-2, 0], 'accent', undefined, 6),
    arr([-2, -0.5], [-2 + 1.2, -0.5], 'accent', `${v} on block`), ...curl([-2, 1.6], 1.95, 150, 40, 'fixed', 'ω = ?'), txt([3.6, 3.2], 'ball fingertip', 'given', 16), txt([3.6, 2.5], 'pure rolling', 'given', 15)),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ R, v }) => cl(v / R),
  reveal: ({ R, v }) => [truthText([3.6, 1.4], `ω = ${n(v / R)} rad/s`, 20)],
  hints: ({ R, v }) => [
    [ring([-2, 0], 0.4)],
    [note([3.6, 1.6], 'speed = ρ ω', 16)],
    [note([3.6, 1.0], 'solve for ω', 15)],
    [note([3.6, 0.4], `${v} / ${n(R)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { R, v }) => R !== 1 && Math.abs(p - v * R) < 0.13, hint: () => [note([0, 3.5], 'divide by ρ', 15)] },
  ],
}));

type SteerQ = 'x' | 'y' | 'psi';
const STEER_TXT: Record<SteerQ, string> = { x: 'contact moves along x', y: 'contact moves along y', psi: 'only ψ turns' };
const STEER_ANS: Record<SteerQ, number> = { x: 1, y: 0, psi: 2 };
const STEER_TILES = ['ω_x', 'ω_y', 'ω_z', 'v_z'];
P.push(defineProbe<{ q: SteerQ; order: number[] }, number>({
  id: 'contact.steer-contact/which-axis', concept: 'contact.steer-contact', pattern: 'pick-picture', prompt: 'Which rolling input does this?', difficulty: 2,
  generate: (r) => ({ q: r.pick(['x', 'y', 'psi'] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ q }) => scene2([-6.6, -3.0, 6.6, 3.4], { k: 'grid', step: 1, role: 'fixed' }, circ([0, 0], 1.4, 'given', true), arr([0, 0], [2.2, 0], 'x', 'x', 2.5), arr([0, 0], [0, 2.2], 'y', 'y', 2.5),
    q === 'psi' ? spin([0, 0], 1, 'accent', 'ψ', 0.7)[0]! : arr([0, 0], q === 'x' ? [1.6, 0.0] : [0.0, 1.6], 'accent', undefined, 5), q === 'psi' ? spin([0, 0], 1, 'accent', undefined, 0.7)[1]! : pt([0, 0], 'accent', undefined, 6),
    txt([-4.4, 2.8], 'top view, z up', 'given', 15), txt([4.4, 2.8], STEER_TXT[q], 'accent', 16)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(STEER_TILES[k]!, 30)) }),
  truth: ({ q, order }) => order.indexOf(STEER_ANS[q]),
  reveal: ({ q }) => [truthText([4.4, -2.4], STEER_TILES[STEER_ANS[q]]!, 26)],
  hints: ({ q }) => [
    [box([4.4, 2.8], 4.4, 0.6)],
    [note([4.4, 2.1], q === 'psi' ? 'turn about z' : 'roll across it', 15)],
    [note([4.4, 1.5], q === 'psi' ? 'no rolling' : 'axis ⟂ the motion', 15)],
    [note([4.4, 0.9], 'ω × z gives motion', 15)],
  ],
  misconceptions: [
    { test: (p, { q, order }) => (q === 'x' && order[p] === 0) || (q === 'y' && order[p] === 1), hint: () => [note([0, -2.6], 'roll about the other axis', 15)] },
  ],
}));

// An ellipsoid fingertip touching at the tip of semi-axis a: in a cut with the other semi-axis w, the tip's radius is w²/a.
const ER_T: V2 = [-2.0, -2.6], ER_K = 0.8;
P.push(defineProbe<{ a: number; w: number; cut: 'x' | 'y' }, number>({
  id: 'contact.steer-contact/ellipsoid-radii', concept: 'contact.steer-contact', pattern: 'set-value', prompt: 'Set the tip radius in this cut.', difficulty: 3,
  generate: (r) => { for (;;) { const a = r.pick([1, 1.5, 2]), w = r.pick([1, 1.5, 2]); if (w !== a && (w * w) / a <= 3) return { a, w, cut: r.pick(['x', 'y'] as const) }; } },
  scene: ({ a, w, cut }) => scene2([-6.8, -3.2, 6.8, 3.6], seg([ER_T[0] - 3, ER_T[1]], [ER_T[0] + 3, ER_T[1]], 'fixed', 2.5), ellCut(ER_T, w, a, ER_K), pt(ER_T, 'accent', 'tip', 7),
    seg([ER_T[0], ER_T[1] + a * ER_K], [ER_T[0] + w * ER_K, ER_T[1] + a * ER_K], 'given', 1.5), txt([ER_T[0] + (w * ER_K) / 2, ER_T[1] + a * ER_K + 0.3], `${cut === 'x' ? 'b' : 'c'} = ${n(w)}`, 'given', 15),
    seg(ER_T, [ER_T[0], ER_T[1] + a * ER_K], 'given', 1.5), txt([ER_T[0] - 0.6, ER_T[1] + (a * ER_K) / 2], `a = ${n(a)}`, 'given', 15),
    txt([4.4, 2.9], cut === 'x' ? 'x–z cut' : 'y–z cut', 'given', 17), txt([4.4, 2.2], `ρ_${cut} = ?`, 'accent', 22), txt([4.4, 1.5], 'fingertip on a table', 'given', 14)),
  widget: () => ({ k: 'value', min: 0.2, max: 3.2, step: 0.05, start: 0.2, display: 'slider' }),
  truth: ({ a, w }) => cl((w * w) / a),
  tolerance: 0.05,
  live: (_, p) => [circ([ER_T[0], ER_T[1] + p * ER_K], p * ER_K, 'pred', false, true)],
  reveal: ({ a, w, cut }) => [circ([ER_T[0], ER_T[1] + ((w * w) / a) * ER_K], ((w * w) / a) * ER_K, 'truth'), truthText([4.4, -1.6], `ρ = ${cut === 'x' ? 'b' : 'c'}²/a = ${n((w * w) / a)}`, 18)],
  hints: ({ a, w, cut }) => [
    [ring(ER_T, 0.4)],
    [note([4.4, 0.8], 'hug the tip', 15)],
    [note([4.4, 0.2], `tip radius ${cut === 'x' ? 'b' : 'c'}²/a`, 15)],
    [note([4.4, -0.4], `${n(w)}² / ${n(a)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { w }) => Math.abs(p - w) < 0.05, hint: () => [note([0, 3.2], 'the cut is not a circle', 15)] },
    { test: (p, { a, w }) => Math.abs(p - (a * a) / w) < 0.05, hint: () => [note([0, 3.2], 'square the side axis', 15)] },
  ],
}));

// ═════════════ 27. surfaces as level sets ═════════════
// Points on the ellipse x²/a² + y²/b² = 1 at parameter t: ∇h = (2x/a², 2y/b²) is ⟂ to the curve, and off the
// axes it is NOT along the radius.
const dgP = (a: number, b: number, t: number): V2 => [cl(a * Math.cos(t * D)), cl(b * Math.sin(t * D))];
const dgG = (a: number, b: number, t: number): V2 => { const p = dgP(a, b, t); return [(2 * p[0]) / (a * a), (2 * p[1]) / (b * b)]; };
const dgTan = (a: number, b: number, t: number): V2 => unitP([-a * Math.sin(t * D), b * Math.cos(t * D)]);
const dgRadial = (q: V2, p: V2) => lenP(subP(q, p)) > 0.3 && Math.acos(Math.min(1, Math.abs(dotP(unitP(subP(q, p)), unitP(p))))) < 8 * D;
P.push(defineProbe<{ a: number; b: number; t: number }, V2>({
  id: 'contact.level-set-surfaces/draw-gradient', concept: 'contact.level-set-surfaces', pattern: 'place-vector', prompt: 'Draw ∇h at the dot.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.pick([2, 1.5, 2.5]), b = r.pick([1, 1.5]), t = r() < 0.3 ? r.pick([0, 90, 180, 270]) : r.pick([30, 45, 135, 300, 210, 120]);
      if (t % 90 === 0 || Math.abs(a - b) > 0.4) return { a, b, t };
    }
  },
  scene: ({ a, b, t }) => {
    const p = dgP(a, b, t);
    return scene2([-6.6, -3.4, 6.6, 3.4], { k: 'grid', step: 1, role: 'fixed', labels: 1 }, eggEl(a, b), pt(p, 'accent', undefined, 7), pt([0, 0], 'given', undefined, 3),
      txt([-4.6, 2.9], `h = x²/${n(a * a)} + y²/${n(b * b)} − 1`, 'given', 16), txt([-4.6, 2.3], 'surface: h = 0', 'given', 14));
  },
  widget: ({ a, b, t }) => { const p = dgP(a, b, t); return { k: 'vector', from: p, start: clP(addP(p, mulP(dgTan(a, b, t), 0.8))), snap: 0.05 }; },
  truth: ({ a, b, t }) => clP(addP(dgP(a, b, t), dgG(a, b, t))),
  tolerance: 0.2,
  reveal: ({ a, b, t }) => {
    const p = dgP(a, b, t), tg = dgTan(a, b, t), nn = unitP(dgG(a, b, t)), q = 0.28;
    return [seg(addP(p, mulP(tg, -2.2)), addP(p, mulP(tg, 2.2)), 'truth', 1.5, true), poly([addP(p, mulP(tg, q)), addP(addP(p, mulP(tg, q)), mulP(nn, q)), addP(p, mulP(nn, q))], 'truth', false, 1.5),
      truthArrow(p, clP(addP(p, dgG(a, b, t))), '∇h')];
  },
  hints: ({ a, b, t }) => {
    const p = dgP(a, b, t);
    return [
      [ring(p, 0.35)],
      [seg([0, 0], addP(p, mulP(unitP(p), 1.6)), 'hint', 1.5, true), note([4.6, 1.7], '⟂ to the curve', 15)],
      [note([4.6, 2.9], `∇h = (2x/${n(a * a)}, 2y/${n(b * b)})`, 15)],
      [note([4.6, 2.3], `at (${n(p[0])}, ${n(p[1])})`, 15)],
    ];
  },
  misconceptions: [
    { test: (q, { a, b, t }) => { const p = dgP(a, b, t); return dgRadial(q, p) && Math.acos(Math.min(1, Math.abs(dotP(unitP(dgG(a, b, t)), unitP(p))))) > 8 * D; }, hint: () => [note([0, -3.0], 'not along the radius', 15)] },
    { test: (q, { a, b, t }) => { const p = dgP(a, b, t), g = dgG(a, b, t); return dst(q, addP(p, unitP(g))) < 0.2 && Math.abs(lenP(g) - 1) > 0.2; }, hint: () => [note([0, -3.0], '∇h is not unit length', 15)] },
  ],
}));

P.push(defineProbe<{ ang: number; inward: boolean; order: number[] }, number>({
  id: 'contact.level-set-surfaces/gradient-on-ball', concept: 'contact.level-set-surfaces', pattern: 'pick-picture', prompt: 'Which way does ∇h point here?', difficulty: 1,
  generate: (r) => ({ ang: r.pick([90, 45, 0, 135, -30]), inward: r() < 0.4, order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ ang, inward }) => scene2([-6.6, -3.0, 6.6, 3.2], circ([0, 0], 2.0, 'given', true), pt([0, 0], 'given', undefined, 3), pt(mulP(u2(ang), 2), 'accent', undefined, 8),
    txt([-4.6, 2.6], inward ? 'h = ρ² − |p|²' : 'h = |p|² − ρ²', 'accent', 17), txt([4.6, 2.6], 'side view', 'given', 15)),
  widget: ({ ang, order }) => ({ k: 'choice', options: order.map((k) => { const p = mulP(u2(ang), 0.9), d = [0, 180, 90, -90][k]!; return card([-1.8, -1.6, 1.8, 1.6], circ([0, 0], 0.9, 'given', true), arr(p, addP(p, mulP(u2(ang + d), 0.6)), 'accent', undefined, 3.5)); }) }),
  truth: ({ inward, order }) => order.indexOf(inward ? 1 : 0),
  reveal: ({ ang, inward }) => [truthArrow(mulP(u2(ang), 2), mulP(u2(ang), inward ? 1.0 : 3.0), inward ? '∇h = −2p' : '∇h = 2p')],
  hints: ({ ang, inward }) => [
    [ring(mulP(u2(ang), 2), 0.4)],
    [note([4.6, 1.9], '∇h: towards bigger h', 15)],
    [note([4.6, 1.3], inward ? 'centre: h = ρ²' : 'far away: h large', 15)],
    [seg([0, 0], mulP(u2(ang), 2), 'hint', 1.5, true), note([4.6, 0.7], inward ? 'h grows inside' : 'h grows outside', 15)],
  ],
  misconceptions: [
    { test: (p, { inward, order }) => order[p] === (inward ? 0 : 1), hint: () => [note([0, -2.7], 'check the sign of h', 15)] },
    { test: (p, { order }) => order[p] === 2 || order[p] === 3, hint: () => [note([0, -2.7], 'gradient ⟂ the surface', 15)] },
  ],
}));

P.push(defineProbe<{ c: number; ask: 'unit' | 'grad'; order: number[] }, number>({
  id: 'contact.level-set-surfaces/scale-h', concept: 'contact.level-set-surfaces', pattern: 'pick-picture', prompt: 'Scale h; what does this vector become?', difficulty: 2,
  generate: (r) => ({ c: r.pick([3, 2, -3, -2]), ask: r.pick(['unit', 'grad'] as const), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ c, ask }) => scene2([-6.6, -3.0, 6.6, 3.2], circ([-1.6, -0.4], 1.6, 'given', true), arr([-1.6, 1.2], [-1.6, 1.9], 'fixed', ask === 'unit' ? 'n' : '∇h'),
    txt([3.6, 2.6], `h → ${n(c)}h`, 'accent', 26), txt([3.6, 1.6], ask === 'unit' ? 'unit normal?' : 'gradient?', 'given', 18)),
  widget: ({ c, order }) => ({ k: 'choice', options: order.map((k) => { const m = k === 0 ? 1 : k === 1 ? Math.abs(c) : k === 2 ? -1 : -Math.abs(c); return card([-1.6, -1.6, 1.6, 1.6], arcE([0, -1.0], 1.0, 50, 130, 'given'), arr([0, 0], [0, 0.5 * m], 'accent', undefined, 4), arr([0, 0], [0, 0.5], 'fixed', undefined, 1.5)); }) }),
  truth: ({ c, ask, order }) => order.indexOf(ask === 'unit' ? (c > 0 ? 0 : 2) : c > 0 ? 1 : 3),
  reveal: ({ c, ask }) => [truthText([3.6, -1.4], ask === 'unit' ? (c > 0 ? 'unchanged' : 'flipped') : `${n(c)} × as long`, 20)],
  hints: ({ ask }) => [
    [box([3.6, 2.6], 2.6, 0.8)],
    [note([3.6, 0.8], '∇(ch) = c ∇h', 16)],
    [note([3.6, 0.2], ask === 'unit' ? 'n = ∇h / |∇h|' : 'length scales by |c|', 15)],
    [note([3.6, -0.4], 'a minus flips it', 15)],
  ],
  misconceptions: [
    { test: (p, { ask, order }) => ask === 'unit' && (order[p] === 1 || order[p] === 3), hint: () => [note([0, -2.7], 'unit length stays 1', 15)] },
    { test: (p, { c, ask, order }) => c < 0 && (order[p] === 0 || order[p] === 1), hint: () => [note([0, -2.7], 'negative c flips it', 15)] },
  ],
}));

// ═════════════ 28. grasp kinematics with rolling ═════════════
P.push(defineProbe<{ x0: number; v: number }, number[]>({
  id: 'contact.rolling-grasp-kinematics/moment-arm', concept: 'contact.rolling-grasp-kinematics', pattern: 'sketch-curve', prompt: 'Sketch the push’s moment arm as it rolls.', difficulty: 3,
  generate: (r) => ({ x0: r.pick([-1.5, -1, 0.5]), v: r.pick([0.5, 1, 1.5]) }),
  scene: ({ x0, v }) => {
    const o: V2 = [-3.6, 2.2], cx = o[0] + x0 * 0.8;
    return scene2([-6.6, -1.6, 6.6, 3.6], rect(-6.2, 1.4, -1.0, 3.0, 'fixed'), pt(o, 'given', 'O', 5), seg([o[0], -1.4], [o[0], 3.3], 'fixed', 1, true),
      circ([cx, 0.6], 0.8, 'given', true), seg([cx, 0.6], [cx, -1.4], 'given', 6), arr([cx, 0.2], [cx, 1.1], 'accent'), ...curl([cx, 0.6], 1.05, 150, 40, 'accent'),
      arr([cx + 0.2, -0.6], [cx + 1.2, -0.6], 'accent', `${n(v)} per s`), txt([(o[0] + cx) / 2, 1.1], `x = ${n(x0)}`, 'given', 13),
      ...plotAxes(0.5, 5.5, -1.6, 2.6, 't', 'arm', [[0.5, '0'], [3, '1'], [5.5, '2']], [[-1, '−1'], [1, '1'], [2, '2']]));
  },
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 21, yMin: -1.6, yMax: 2.6 }),
  truth: ({ x0, v }) => samples((x) => x0 + v * ((x - 0.5) / 2.5), 0.5, 5.5, 21),
  reveal: ({ x0, v }) => [graph((x) => x0 + v * ((x - 0.5) / 2.5), 0.5, 5.5, 'truth', 12, false, 3), truthText([3, 3.1], `arm = ${n(x0)} + ${n(v)}t`, 16)],
  hints: ({ x0, v }) => [
    [ring([0.5, x0], 0.3)],
    [note([3, 3.1], 'contact rolls right', 15)],
    [note([3, -1.2], 'a straight line', 15)],
    [mark([3, x0 + v], `t = 1: ${n(x0 + v)}`)],
  ],
  misconceptions: [
    { test: (p, { x0 }) => p.every((y) => Math.abs(y - x0) < 0.3), hint: () => [note([3, 2.4], 'G changes as it rolls', 15)] },
  ],
}));

const GK_CH = ['G', 'J_h', 'η'], GK_FIX = ['μ', 'object mass', 'finger radius'];
P.push(defineProbe<{ cards: string[] }, number[]>({
  id: 'contact.rolling-grasp-kinematics/what-changes', concept: 'contact.rolling-grasp-kinematics', pattern: 'pick-picture', prompt: 'Pick everything that changes while it rolls.', difficulty: 2,
  generate: (r) => { const a = r.int(1, 3); return { cards: r.shuffle([...r.shuffle([...GK_CH]).slice(0, a), ...r.shuffle([...GK_FIX]).slice(0, 4 - a)]) }; },
  scene: () => scene2([-6.6, -1.6, 6.6, 3.6], rect(-3, 1.4, 3, 3.0, 'fixed'), pt([0, 2.2], 'given', 'O', 5),
    circ([-1.2, 0.6], 0.8, 'given', true), seg([-1.2, 0.6], [-1.2, -1.4], 'given', 6), circ([1.0, 0.6], 0.8, 'fixed', false, true), arr([-0.2, -0.6], [0.8, -0.6], 'accent', 'rolls'),
    pt([-1.2, 1.4], 'accent', undefined, 6), pt([1.0, 1.4], 'accent', undefined, 6), txt([-5, 3.0], 'J_h θ̇ = Gᵀ V', 'given', 18), txt([5, 3.0], 'ball fingertip', 'given', 15)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((s) => textCard(s, s.length > 4 ? 20 : 30)) }),
  truth: ({ cards }) => cards.map((s, i) => (GK_CH.includes(s) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ cards }) => cards.map((s, i): El2 => txt([-4.6 + i * 3.1, -1.2], `${s}: ${GK_CH.includes(s) ? 'changes' : 'fixed'}`, GK_CH.includes(s) ? 'truth' : 'fixed', 15)),
  hints: () => [
    [ring([-1.2, 1.4], 0.35), ring([1.0, 1.4], 0.35)],
    [note([5, 2.3], 'contact moves', 15)],
    [note([5, 1.7], 'what uses position?', 14)],
    [note([5, 1.1], 'material, size: fixed', 14)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((i) => GK_FIX.includes(cards[i]!)), hint: () => [note([0, -1.0], 'materials and sizes stay', 15)] },
    { test: (p, { cards }) => cards.some((s, i) => (s === 'G' || s === 'J_h') && !p.includes(i)), hint: () => [note([0, -1.0], 'G, J_h use the contact place', 15)] },
  ],
}));

P.push(defineProbe<{ R: number; th: number }, V2>({
  id: 'contact.rolling-grasp-kinematics/contact-on-block', concept: 'contact.rolling-grasp-kinematics', pattern: 'place-point', prompt: 'Where is the contact on the moved block?', difficulty: 3,
  generate: (r) => ({ R: r.pick([1, 1.5]), th: r.pick([0.4, 0.8, 1.2]) }),
  scene: ({ R, th }) => {
    const c: V2 = [0, 0.4 - R], sh = -R * th, top = c[1] + R;
    return scene2([-6.6, -2.4, 6.6, 3.4], circ(c, R, 'given', true), pt(c, 'given', undefined, 4), seg(c, [0, -2.4], 'given', 6),
      ...spin(c, 1, 'accent', `⟲ ${n(th)} rad`, R * 0.6),
      rect(-3.6, top, 3.6, top + 1.4, 'fixed'), rect(-3.6 + sh, top, 3.6 + sh, top + 1.4, 'given'), pt([sh, top], 'fixed', 'old', 5),
      ...ruler(-3 + sh, 3 + sh, top + 0.05, 1, false, 'given'), txt([4.8, 2.9], 'finger centre fixed', 'given', 14), txt([4.8, 2.3], `radius ${n(R)}`, 'given', 15), txt([-4.8, 2.9], 'block moved', 'given', 15));
  },
  widget: ({ R }) => ({ k: 'point', start: [2.4, 0.4 + 0.7 + 0 * R], snap: 0.05 }),
  truth: () => [0, 0.4],
  judge: (q) => { const e = Math.hypot(q[0], (q[1] - 0.4) * 0.5); return { ok: e <= 0.2, err: e }; },
  reveal: ({ R, th }) => [truthPoint([0, 0.4], 'contact'), { k: 'interval', a: -R * th, b: 0, y: 0.2, role: 'truth' }],
  hints: ({ R, th }) => [
    [ring([0, 0.4], 0.6)],
    [note([4.8, 1.6], 'finger top', 14)],
    [note([4.8, 1.0], 'centre stays put', 14)],
    [seg([0, 0.4 - R], [0, 0.4 + 0.6], 'hint', 1.5, true)],
  ],
  misconceptions: [
    { test: (q, { R, th }) => Math.abs(q[0] + R * th) < 0.2, hint: () => [note([0, -2.0], 'that block point moved away', 15)] },
    { test: (q, { R, th }) => Math.abs(q[0] - R * th) < 0.2, hint: () => [note([0, -2.0], 'the touch stays on top', 15)] },
  ],
}));

// ═════════════ 29. contact frame from the chart ═════════════
P.push(defineProbe<{ u: number; v: number }, Mat>({
  id: 'contact.contact-frame-from-chart/place-frame', concept: 'contact.contact-frame-from-chart', pattern: 'place-frame', prompt: 'Place the contact frame g_oc on the ball.', difficulty: 4,
  generate: (r) => ({ u: r.pick([0, 30, 45]), v: r.pick([0, 30, 60]) }),
  scene: ({ u, v }) => {
    const R = 1.2, c = ballPt(R, u, -v);
    return scene3([
      { k: 'sphere3', c: [0, 0, 0], r: R, role: 'fixed', opacity: 0.25 }, ...sphereLines(R, [0, 30, 60], [0, -30, -60, -90]),
      { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'O' }, { k: 'point3', at: c, role: 'accent', size: 0.06 },
      { k: 'text3', at: add3(c, [0, 0, 0.35]), text: `α = (${u}°, ${v}°)`, role: 'accent', size: 15 },
      { k: 'path3', pts: Array.from({ length: 9 }, (_, i) => ballPt(R, u + (i * 20) / 8, -v)), role: 'accent', width: 3 }, { k: 'arrow3', from: ballPt(R, u + 16, -v), to: ballPt(R, u + 20, -v), role: 'accent', label: 'u' },
      { k: 'path3', pts: Array.from({ length: 9 }, (_, i) => ballPt(R, u, -v - (i * 22) / 8)), role: 'accent', width: 3 }, { k: 'arrow3', from: ballPt(R, u, -v - 18), to: ballPt(R, u, -v - 22), role: 'accent', label: 'v' },
    ], { distance: 4.8, target: [0, -0.3, 0.35], yaw: -0.5, pitch: 0.35 });
  },
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ u, v }) => ballFrame(1.2, u, v),
  reveal: ({ u, v }) => [{ k: 'frame3', g: ballFrame(1.2, u, v), len: 0.8, role: 'truth', label: 'C' }],
  hints: ({ u, v }) => {
    const c = ballPt(1.2, u, -v);
    return [
      [ring3(c, 0.18)],
      [nudge3([0, 0, 0], c, 'p = c(α)')],
      [nudge3(c, add3(c, mul3(ballPt(1, u, -v), 0.7)), 'z: n outward')],
      [nudge3(c, ballPt(1.2, u + 28, -v), 'x: c_u/|c_u|')],
    ];
  },
  misconceptions: [
    { test: (g, { u, v }) => Math.hypot(g[0]![3]!, g[1]![3]!, g[2]![3]!) < 0.3, hint: ({ u, v }) => [note3(add3(ballPt(1.2, u, -v), [0, 0, 0.6]), 'move it to c(α)')] },
  ],
}));

P.push(defineProbe<{ b: number; m: number }, number[]>({
  id: 'contact.contact-frame-from-chart/drift-sketch', concept: 'contact.contact-frame-from-chart', pattern: 'sketch-curve', prompt: 'Sketch the integrated estimate’s error over time.', difficulty: 2,
  generate: (r) => ({ b: r.pick([0.3, 0.5, 0.7]), m: r.pick([0.3, 0.5]) }),
  scene: ({ b, m }) => scene2([-6.6, -0.9, 6.6, 4.4],
    txt([-3.6, 3.4], 'integrate η̇ from rates', 'given', 15), txt([-3.6, 2.7], `rate bias ${n(b)} per s`, 'accent', 15), txt([-3.6, 1.6], 'sensor reads η', 'fixed', 15), txt([-3.6, 0.9], `noise ±${n(m)}`, 'fixed', 15),
    ...plotAxes(0.5, 5.5, 0, 3.8, 't (s)', 'error', [[0.5, '0'], [1.5, '1'], [2.5, '2'], [3.5, '3'], [4.5, '4'], [5.5, '5']], [[1, '1'], [2, '2'], [3, '3']]),
    seg([0.5, m], [5.5, m], 'fixed', 2, true), txt([5.9, m], 'sensor', 'fixed', 13)),
  widget: () => ({ k: 'sketch', from: 0.5, to: 5.5, samples: 21, yMin: 0, yMax: 3.8 }),
  truth: ({ b }) => samples((x) => b * (x - 0.5), 0.5, 5.5, 21),
  reveal: ({ b }) => [graph((x) => b * (x - 0.5), 0.5, 5.5, 'truth', 12, false, 3), truthText([3, 4.1], 'grows without bound', 15)],
  hints: ({ b }) => [
    [ring([0.5, 0], 0.3)],
    [note([3, 4.1], 'errors pile up', 15)],
    [note([3, 3.5], 'bias × time', 15)],
    [mark([1.5, b], `1 s: ${n(b)}`)],
  ],
  misconceptions: [
    { test: (p, { m }) => p.every((y) => Math.abs(y - m) < 0.4), hint: () => [note([3, 2.8], 'integration drifts, sensors do not', 15)] },
  ],
}));

type ChainMove = 'held' | 'carried' | 'both';
const WR_TXT: Record<ChainMove, string> = { held: 'held; tip rolls', carried: 'carried, no rolling', both: 'carried while rolling' };
const WR_ANS: Record<ChainMove, number[]> = { held: [2], carried: [1], both: [1, 2] };
const WR_LINKS = ['g_sp', 'g_po', 'g_oc'];
const WR_P: V2 = [-5.0, -2.4], WR_S: V2 = [-3.6, -1.9], WR_RO = 1.2, WR_RT = 0.35;
/** One pose of the chain: object centre O and the contact angle on the object (degrees, from O). */
const wrPose = (m: ChainMove, after: boolean): { O: V2; a: number } => {
  const O: V2 = after && m !== 'held' ? [1.3, 0.9] : [0.6, 0.0];
  return { O, a: after && m !== 'carried' ? 140 : 175 };
};
const wrChain = (m: ChainMove, after: boolean, labels: boolean): El2[] => {
  const { O, a } = wrPose(m, after), role: Role = after ? 'given' : 'fixed', C = addP(O, mulP(u2(a), WR_RO)), T = addP(O, mulP(u2(a), WR_RO + WR_RT));
  const elbow = addP(mulP(addP(WR_S, T), 0.5), mulP(u2(Math.atan2(T[1] - WR_S[1], T[0] - WR_S[0]) / D + 90), 0.7));
  return [circ(O, WR_RO, role, after, !after), poly([WR_S, elbow, T], role, false, after ? 4 : 2, false, !after), circ(T, WR_RT, role, after, !after),
    ...(labels ? [frm(O[0], O[1], 0, 'given', 'O', 0.45), frm(C[0], C[1], (a + 180) * D, 'accent', 'C', 0.35)] : [])];
};
P.push(defineProbe<{ m: ChainMove; order: number[] }, number[]>({
  id: 'contact.contact-frame-from-chart/what-to-recompute', concept: 'contact.contact-frame-from-chart', pattern: 'pick-picture', prompt: 'Which links change in this motion?', difficulty: 3,
  generate: (r) => ({ m: r.pick(['held', 'carried', 'both'] as const), order: r.shuffle([0, 1, 2]) }),
  scene: ({ m }) => scene2([-6.8, -3.2, 6.8, 3.4], rect(-6.4, -3.0, -2.8, -1.9, 'fixed'), frm(WR_P[0], WR_P[1], 0, 'given', 'P', 0.6), frm(WR_S[0], WR_S[1], 0, 'given', 'S', 0.5),
    ...wrChain(m, false, false), ...wrChain(m, true, true),
    txt([4.6, 2.9], WR_TXT[m], 'accent', 18), txt([4.6, 2.3], 'dashed: before', 'fixed', 14), txt([4.6, 1.7], 'chain S → P → O → C', 'given', 14)),
  widget: ({ order }) => ({ k: 'pick', options: order.map((k) => textCard(WR_LINKS[k]!, 30)) }),
  truth: ({ m, order }) => order.map((k, i) => (WR_ANS[m].includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ m }) => {
    const { O, a } = wrPose(m, true), C = addP(O, mulP(u2(a), WR_RO));
    return [...(WR_ANS[m].includes(1) ? [seg(WR_P, O, 'truth', 2.5)] : []), ...(WR_ANS[m].includes(2) ? [seg(O, C, 'truth', 2.5)] : []),
      truthText([4.6, -2.4], WR_ANS[m].map((k) => WR_LINKS[k]).join(', '), 22)];
  },
  hints: ({ m }) => [
    [box([4.6, 2.9], 4.2, 0.6)],
    [note([4.6, 1.0], 'S bolted to palm', 14)],
    [note([4.6, 0.4], m === 'held' ? 'O did not move' : 'O moved with palm?', 14)],
    [note([4.6, -0.2], m === 'held' ? 'only C moved on O' : m === 'carried' ? 'O moved, C stayed' : 'O and C moved', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => p.some((i) => order[i] === 0), hint: () => [note([0, 3.0], 'S is bolted to P', 15)] },
    { test: (p, { m, order }) => m === 'carried' && p.some((i) => order[i] === 2), hint: () => [note([0, 3.0], 'same touching point on O', 15)] },
    { test: (p, { m, order }) => m === 'held' && p.some((i) => order[i] === 1), hint: () => [note([0, 3.0], 'the object stayed put', 15)] },
  ],
}));
