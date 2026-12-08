// Chapter 6, part 1: constrained systems. Holonomic constraints and the surfaces they cut out,
// Pfaffian constraints A(q)q̇ = 0 drawn as allowed-velocity directions, integrability, constraint
// forces Aᵀλ and d'Alembert, Lagrange with multipliers, the multiplier formula and the Cartesian
// pendulum, virtual displacements and work, Lagrange–d'Alembert and the reduced equations, the
// rolling disk, and why constraints must not be substituted into L.
// Pictures: given things black, the fixed world silver, given forces / rates violet (accent),
// allowed-velocity directions as short dashes or lines.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, v3, DEG, PI,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef,
} from '../kit.ts';
import { rank, angleDiff } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
const D = DEG;
const u2 = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const perpP = (a: V2): V2 => [-a[1], a[0]];
const dotP = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const angOf = (v: V2) => Math.atan2(v[1], v[0]) / D;

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 3): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: Role = 'given', fill = false, dash = false): El2 => ({ k: 'circle', c, r, role, ...(fill ? { fill } : {}), ...(dash ? { dash } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string, wedge = false): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}), ...(wedge ? { wedge } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', fill = false, width = 2, closed = false, dash = false): El2 => ({ k: 'polyline', pts, closed, fill, role, width, ...(dash ? { dash } : {}) });
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 30): El2 => ({ k: 'matrix', at, rows, role, cell });
const card = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 24, role: Role = 'given'): Scene2 => card([-2, -1, 2, 1], txt([0, 0], s, role, size));
const rectPts = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true): El2 => poly(rectPts(x0, y0, x1, y1), role, fill, 2, true);
const ground = (x0: number, x1: number, y = 0): El2[] => [seg([x0, y], [x1, y], 'given', 2.5),
  ...Array.from({ length: Math.floor((x1 - x0) / 0.5) }, (_, k) => seg([x0 + 0.25 + k * 0.5, y], [x0 + k * 0.5, y - 0.25], 'fixed', 1.2))];
/** A curved arrow on a circle about c from a0 to a1 (degrees), head at a1. */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(16, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role),
    { k: 'arrow', from: addP(c, mulP(u2(back), r)), to: addP(c, mulP(u2(a1), r)), role, width: 2.5, ...(label ? { label } : {}) }];
};
/** Two amber sectors (half-angle h degrees) around the line through c at angle a (degrees). */
const lineWedges = (c: V2, a: number, h = 15, r = 2): El2[] => [arcE(c, r, a - h, a + h, 'hint', undefined, true), arcE(c, r, a + 180 - h, a + 180 + h, 'hint', undefined, true)];
/** A small right-angle mark at c between unit directions a and b. */
const rightMark = (c: V2, a: V2, b: V2, s = 0.3, role: Role = 'hint'): El2 => poly([addP(c, mulP(unitP(a), s)), addP(addP(c, mulP(unitP(a), s)), mulP(unitP(b), s)), addP(c, mulP(unitP(b), s))], role, false, 2);
/** Thin grid lines inside a box (for pictures that share the stage with other things). */
const miniGrid = (x0: number, y0: number, x1: number, y1: number, step = 1): El2[] => {
  const out: El2[] = [];
  for (let x = Math.ceil(x0 / step) * step; x <= x1 + 1e-9; x += step) out.push(seg([x, y0], [x, y1], 'fixed', 0.8));
  for (let y = Math.ceil(y0 / step) * step; y <= y1 + 1e-9; y += step) out.push(seg([x0, y], [x1, y], 'fixed', 0.8));
  return out;
};
/** Angle (radians, 0…π/2) between the line anchor→p and direction dir; π/2 if p sits on the anchor. */
const aimErr = (anchor: V2, dir: V2, p: V2) => {
  const d = subP(p, anchor), L = lenP(d);
  if (L < 0.3) return PI / 2;
  return Math.acos(Math.min(1, Math.abs(dotP(d, dir)) / (L * (lenP(dir) || 1))));
};
const aimJudge = (e: number, tolDeg = 8) => ({ ok: e <= tolDeg * D, err: e });
/** Unsigned line angle error (mod π) for the angle widget. */
const lineAngErr = (p: number, t: number) => Math.min(angleDiff(p, t), angleDiff(p, t + PI));
/** Is direction d (degrees) safely away from the line of (1, −1)? (keeps the test's "clearly wrong" answer off the line) */
const offDiag = (deg: number) => lineAngErr(deg * D, -45 * D) > 15 * D;

// ── little systems (cards and scenes) ──
/** Skate blade at c heading θ (degrees). */
const blade = (c: V2, th: number, L = 1.8, role: Role = 'given'): El2 => ({ k: 'body', pose: { t: th * D, x: c[0], y: c[1] }, role,
  shape: [[-L / 2, -0.08], [L / 2 - 0.1, -0.08], [L / 2 + 0.12, 0.05], [L / 2 - 0.1, 0.14], [-L / 2, 0.14]] });
/** A disk seen from above (a thin bar) with its heading arrow. */
const diskTop = (c: V2, th: number, rho: number, role: Role = 'given', head = true): El2[] => {
  const u = u2(th), w = mulP(perpP(u), 0.13);
  return [poly([addP(addP(c, mulP(u, -rho)), w), addP(addP(c, mulP(u, rho)), w), subP(addP(c, mulP(u, rho)), w), subP(addP(c, mulP(u, -rho)), w)], role, true, 2, true),
    pt(c, role, undefined, 4), ...(head ? [arr(addP(c, mulP(u, rho + 0.05)), addP(c, mulP(u, rho + 0.75)), role === 'given' ? 'given' : role, undefined, 2.5)] : [])];
};
/** A wheel seen from the side resting on y = 0. */
const wheel = (cx: number, R: number, role: Role = 'given', spoke = 60): El2[] => [circ([cx, R], R, role, true), seg([cx, R], addP([cx, R], mulP(u2(spoke), R)), role, 1.5), pt([cx, R], role, undefined, 3)];

type Sys = 'coin' | 'skate' | 'ballroll' | 'pend' | 'rod' | 'hoop' | 'arm' | 'cartwheel' | 'rail';
const SYS_NAME: Record<Sys, string> = { coin: 'rolling coin', skate: 'ice skate', ballroll: 'rolling ball', pend: 'pendulum', rod: 'rod-linked pair', hoop: 'bead on hoop', arm: 'robot arm', cartwheel: 'rolling cart', rail: 'wheel on rail' };
/** A curved floor track seen from above, ending at (0.6, 0.3) heading TRACK_END degrees: rolling things that can steer. */
const trackPt = (s: number): V2 => [-1.8 + 2.4 * s, -1.0 + 1.3 * s * s];
const TRACK_END = angOf([2.4, 2.6]);
const floorTrack = (): El2 => ({ k: 'param', f: trackPt, from: 0, to: 1, role: 'fixed', dash: true, width: 2 });
/** A cart from above at c heading th: body plus two fixed wheels on each side. */
const cartTop = (c: V2, th: number): El2[] => [
  { k: 'body', pose: { t: th * D, x: c[0], y: c[1] }, role: 'given', shape: rectPts(-0.55, -0.32, 0.55, 0.32) },
  ...([[-0.35, 0.42], [0.35, 0.42], [-0.35, -0.42], [0.35, -0.42]] as V2[]).map((w): El2 => ({ k: 'body', pose: { t: th * D, x: c[0], y: c[1] }, role: 'given', shape: rectPts(w[0] - 0.2, w[1] - 0.07, w[0] + 0.2, w[1] + 0.07) })),
  arr(addP(c, mulP(u2(th), 0.65)), addP(c, mulP(u2(th), 1.25)), 'given', undefined, 2.5),
];
function sysCard(s: Sys): Scene2 {
  const V = [-2.2, -1.9, 2.2, 1.9] as const, lbl = txt([0, -1.55], SYS_NAME[s], 'given', 15), top = txt([-1.3, 1.6], 'from above', 'fixed', 12), end: V2 = [0.6, 0.3];
  switch (s) {
    // the rolling systems that are nonholonomic are drawn from above, on a curving track: they roll AND steer
    case 'coin': return card(V, floorTrack(), ...diskTop(end, TRACK_END, 0.45), top, lbl);
    case 'skate': return card(V, rect(-2, -1.1, 2, -0.6, 'fixed'), blade([0, -0.4], 15, 2.6), arr([1.3, 0.2], [2, 0.39]), lbl);
    case 'ballroll': return card(V, floorTrack(), circ(end, 0.42, 'given', true), seg(subP(end, [0.42, 0]), addP(end, [0.42, 0]), 'fixed', 1.2), arr(addP(end, mulP(u2(TRACK_END), 0.5)), addP(end, mulP(u2(TRACK_END), 1.1)), 'given', undefined, 2.5), top, lbl);
    case 'pend': return card(V, seg([-0.8, 1.5], [0.8, 1.5], 'fixed', 3), seg([0, 1.5], [0.8, -0.3], 'given', 2.5), circ([0.8, -0.3], 0.28, 'given', true), lbl);
    case 'rod': return card(V, circ([-1.1, -0.2], 0.25, 'given', true), circ([1.1, 0.5], 0.25, 'given', true), seg([-1.1, -0.2], [1.1, 0.5], 'given', 4), lbl);
    case 'hoop': return card(V, circ([0, 0.1], 1.1), circ(addP([0, 0.1], mulP(u2(40), 1.1)), 0.2, 'given', true), lbl);
    case 'arm': return card(V, { k: 'arm', pts: [[-1, -1.0], [0, 0.3], [1.2, 0.8]], role: 'given', width: 10 }, lbl);
    case 'cartwheel': return card(V, floorTrack(), ...cartTop(end, TRACK_END), top, lbl);
    // rolling along one straight rail: x = ρφ, a fixed relation between places, so holonomic
    case 'rail': return card(V, seg([-2, -0.9], [2, -0.9], 'given', 3), seg([-2, -1.0], [2, -1.0], 'fixed', 1.5), circ([-0.3, 0], 0.9, 'given', true), seg([-0.3, 0], [0.3, 0.6], 'given', 1.5), ...curl([-0.3, 0], 1.15, 150, 40), txt([1.3, 1.4], 'x = ρφ', 'accent', 15), lbl);
  }
}

// ═════════════ 1. robots coupled by constraints ═════════════
/** Finger joint points from base b to tip t (j links, bent outwards). */
const fingerPts = (b: V2, t: V2, j: number, bend: number): V2[] => Array.from({ length: j + 1 }, (_, k) => {
  const s = k / j, q = addP(b, mulP(subP(t, b), s));
  return addP(q, mulP(unitP(perpP(subP(t, b))), bend * Math.sin(PI * s)));
});
const BALL_C: V2 = [0, 0.7], BALL_R = 1.1;
const graspFingers = (f: number, j: number): V2[][] => [
  fingerPts([-4, -2.6], addP(BALL_C, mulP(u2(200), BALL_R)), j, -0.9),
  ...(f === 2 ? [fingerPts([4, -2.6], addP(BALL_C, mulP(u2(-20), BALL_R)), j, 0.9)] : []),
];
/** Where to write joint k's number: beside its link, on the upper side (off the drawn link). */
const jointLabelAt = (pts: V2[], k: number, d = 0.5): V2 => {
  const nn = unitP(perpP(subP(pts[k + 1]!, pts[k]!)));
  return addP(pts[k]!, mulP(nn[1] >= 0 ? nn : mulP(nn, -1), d));
};
/** The tie on finger 1: turning its first joint moves the fingertip, so the ball must move along. */
const graspTie = (j: number): { base: V2; dir: V2 } => {
  const pts = graspFingers(1, j)[0]!, base = pts[0]!, tip = pts[j]!;
  return { base, dir: unitP(perpP(subP(tip, base))) };
};
P.push(defineProbe<{ f: number; j: number }, number>({
  id: 'constraints.coupled-robot-systems/count-grasp', concept: 'constraints.coupled-robot-systems', pattern: 'count', prompt: 'How many numbers list the whole grasp?', difficulty: 2,
  generate: (r) => ({ f: r.pick([1, 2]), j: r.pick([2, 3]) }),
  scene: ({ f, j }) => scene2([-5, -3.3, 5, 3.3],
    rect(-5, -3.3, 5, -2.6, 'fixed'),
    circ(BALL_C, BALL_R, 'given', true), { k: 'frame', pose: { t: 0.3, x: BALL_C[0], y: BALL_C[1] }, role: 'given', len: 0.7 },
    ...graspFingers(f, j).map((pts): El2 => ({ k: 'arm', pts, role: 'given', width: 12 })),
    txt([0, 2.75], 'planar grasp', 'given', 20)),
  widget: () => ({ k: 'count', max: 15, start: 0 }),
  truth: ({ f, j }) => f * j + 3,
  reveal: ({ f, j }) => {
    const { base, dir } = graspTie(j);
    return [
      ...graspFingers(f, j).flatMap((pts, a) => pts.slice(0, j).map((p, k) => truthText(jointLabelAt(pts, k), `θ_${a * j + k + 1}`, 14))),
      truthText([BALL_C[0], BALL_C[1] - 1.5], 'x, y, φ', 16), truthText([3.4, 2.75], `${f * j} + 3 = ${f * j + 3}`, 20),
      // the numbers are not free: turning θ₁ drags the ball along
      ...curl(base, 0.75, 25, 95, 'truth'), truthArrow(BALL_C, addP(BALL_C, mulP(dir, 1.0))), truthText(addP(BALL_C, addP(mulP(dir, 1.25), [0, 0.3])), 'tied', 16)];
  },
  hints: ({ f, j }) => {
    const fs = graspFingers(f, j);
    return [
      [...fs.flatMap((pts) => pts.slice(0, j).map((p) => ring(p, 0.32))), ring(BALL_C, 1.3)],
      [note([-3.2, 2.0], 'angles + pose')],
      [note([3.2, 2.0], `${f * j} to ${f * j + 6}`)],
      [...fs.flatMap((pts, a) => pts.slice(0, j).map((p, k) => note(jointLabelAt(pts, k), String(a * j + k + 1), 15))), note([BALL_C[0], BALL_C[1] - 1.5], 'ball: x, y, φ', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { f, j }) => p === f * j, hint: () => [note([0, -1.9], 'the ball pose counts too')] },
    { test: (p, { f, j }) => p === f * j + 2, hint: () => [note([0, -1.9], 'the ball can turn too')] },
    { test: (p, { f, j }) => p === f * j + 6, hint: () => [note([0, -1.9], 'planar pose: x, y, φ')] },
  ],
}));

type Coords = 'arm' | 'puck' | 'cartpole' | 'grasp' | 'bob' | 'coin' | 'train';
const COORD_TAG: Record<Coords, string> = { arm: 'two-link arm', puck: 'free puck', cartpole: 'cart-pole', grasp: 'finger + ball', bob: 'rod pendulum', coin: 'rolling coin', train: 'linked carts' };
function coordCard(c: Coords): Scene2 {
  const V = [-2.3, -2.0, 2.3, 2.0] as const, tag = txt([0, -1.7], COORD_TAG[c], 'given', 15);
  switch (c) {
    case 'arm': return card(V, { k: 'arm', pts: [[-1.3, -1.0], [-0.2, 0.3], [1.3, 0.6]], role: 'given', width: 10 }, txt([-0.9, -0.2], 'θ_1', 'accent', 16), txt([0.1, 0.9], 'θ_2', 'accent', 16), tag);
    case 'puck': return card(V, { k: 'body', pose: { t: 0.35, x: 0, y: 0.1 }, role: 'given', shape: rectPts(-0.7, -0.45, 0.7, 0.45) }, { k: 'frame', pose: { t: 0.35, x: 0, y: 0.1 }, role: 'given', len: 0.6 }, txt([0, 1.2], '(x, y, θ)', 'accent', 17), tag);
    case 'cartpole': return card(V, seg([-2, -1.1], [2, -1.1], 'fixed', 2), rect(-0.7, -1.0, 0.7, -0.4), seg([0, -0.4], [0.7, 0.9], 'given', 3), circ([0.7, 0.9], 0.15, 'given', true), txt([-1.3, -0.3], 'x', 'accent', 17), txt([0.75, 0.0], 'θ', 'accent', 17), tag);
    case 'grasp': return card(V, circ([0.6, 0.2], 0.8, 'given', true), { k: 'arm', pts: [[-1.9, -1.2], [-1.2, 0.3], [-0.2, 0.2]], role: 'given', width: 9 }, txt([-1.6, 0.6], 'θ', 'accent', 17), txt([0.7, 0.2], 'x', 'accent', 17), tag);
    case 'bob': return card(V, seg([-0.8, 1.5], [0.8, 1.5], 'fixed', 3), seg([0, 1.5], [0.9, -0.4], 'given', 2.5), circ([0.9, -0.4], 0.25, 'given', true), txt([1.5, 0.1], '(x, y)', 'accent', 17), tag);
    // side view (roll angle φ, contact point (x, y)) beside a top view (heading θ)
    case 'coin': return card(V, ...ground(-2.2, 0.1, -1.05), circ([-1.05, -0.2], 0.85, 'given', true), seg([-1.05, -0.2], [-0.5, 0.35], 'given', 1.5), ...curl([-1.05, -0.2], 1.05, 150, 60, 'accent', 'φ'),
      pt([-1.05, -1.05], 'accent', undefined, 5), txt([-1.95, -0.75], '(x, y)', 'accent', 14),
      seg([0.6, -0.3], [2.1, -0.3], 'fixed', 1, true), ...diskTop([0.8, -0.3], 40, 0.55), arcE([0.8, -0.3], 0.9, 0, 40, 'accent', 'θ'), txt([1.35, 1.3], 'from above', 'fixed', 13), tag);
    case 'train': return card(V, seg([-2.2, -0.8], [2.2, -0.8], 'fixed', 2), rect(-1.9, -0.7, -0.5, 0.1), rect(0.5, -0.7, 1.9, 0.1), seg([-0.5, -0.3], [0.5, -0.3], 'given', 4), txt([-1.2, 0.6], 'x_1', 'accent', 17), txt([1.2, 0.6], 'x_2', 'accent', 17), tag);
  }
}
const TIE_NOTE: Partial<Record<Coords, string>> = { grasp: 'contact ties θ to x', bob: 'the rod ties x, y', coin: 'rolling ties the speeds', train: 'the bar ties x₁, x₂' };
/** A small picture of one tie, drawn on the stage at c: move one coordinate (black) and another must follow (amber). */
function tieEls(k: Coords, c: V2): El2[] {
  const at = (p: V2): V2 => addP(c, p);
  switch (k) {
    case 'bob': {
      const pv = at([-0.3, 0.75]), b = at([0.45, -0.55]), L = lenP(subP(b, pv)), a0 = angOf(subP(b, pv));
      return [seg(at([-0.8, 0.75]), at([0.2, 0.75]), 'fixed', 3), arcE(pv, L, a0 - 25, a0 + 20, 'fixed', undefined), seg(pv, b, 'fixed', 2.5), circ(b, 0.17, 'fixed', true),
        arr(addP(b, [0.2, 0]), addP(b, [0.85, 0]), 'given', 'x', 2.5), arr(addP(b, [0, 0.2]), addP(b, [0, 0.75]), 'hint', 'y too', 2.5)];
    }
    case 'train': return [seg(at([-1.3, -0.5]), at([1.3, -0.5]), 'fixed', 1.5), rect(c[0] - 1.2, c[1] - 0.45, c[0] - 0.35, c[1] + 0.05, 'fixed'), rect(c[0] + 0.35, c[1] - 0.45, c[0] + 1.2, c[1] + 0.05, 'fixed'),
      seg(at([-0.35, -0.2]), at([0.35, -0.2]), 'fixed', 3), arr(at([-1.0, 0.35]), at([-0.4, 0.35]), 'given', 'x₁', 2.5), arr(at([0.55, 0.35]), at([1.15, 0.35]), 'hint', 'x₂ too', 2.5)];
    case 'grasp': return [circ(at([0.6, 0]), 0.5, 'fixed', true), { k: 'arm', pts: [at([-1.2, -0.7]), at([-0.6, 0.1]), at([0.1, 0])], role: 'fixed', width: 7 },
      ...curl(at([-1.2, -0.7]), 0.45, 20, 100, 'given', 'θ'), arr(at([0.6, 0.6]), at([0.6, 1.15]), 'hint', 'x too', 2.5)];
    case 'coin': return [seg(at([-1.2, -0.75]), at([0.9, -0.75]), 'fixed', 2), circ(at([-0.3, -0.15]), 0.6, 'fixed', true), ...curl(at([-0.3, -0.15]), 0.8, 150, 60, 'given', 'φ'),
      arr(at([0.4, -0.15]), at([1.1, -0.15]), 'hint', 'x, y too', 2.5)];
    default: return [];
  }
}
const TIE_SLOTS: V2[] = [[-3.4, -1.0], [0, -1.0], [3.4, -1.0]];
P.push(defineProbe<{ options: Coords[]; answer: number }, number>({
  id: 'constraints.coupled-robot-systems/free-coords', concept: 'constraints.coupled-robot-systems', pattern: 'pick-picture', prompt: 'Which coordinates can all change freely?', difficulty: 2,
  generate: (r) => {
    const free = r.pick(['arm', 'puck', 'cartpole'] as Coords[]), tied = r.shuffle(['grasp', 'bob', 'coin', 'train'] as Coords[]).slice(0, 3);
    return shuffled(r, free, tied);
  },
  scene: () => scene2([-5, -2.2, 5, 2.2],
    txt([0, 1.85], 'plain Lagrange', 'given', 18),
    txt([0, 0.95], 'd/dt ∂L/∂q̇ − ∂L/∂q = τ', 'given', 26)),
  widget: ({ options }) => ({ k: 'choice', options: options.map(coordCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ options, answer }) => [truthText([0, 0.1], `${COORD_TAG[options[answer]!]} ✓`, 20), truthText([0, -0.6], 'no ties', 16)],
  // H2–H4 each act out one tie from the cards: nudge one coordinate and another one has to move with it.
  hints: ({ options, answer }) => {
    const tied = options.filter((_, i) => i !== answer);
    return [
      [box([0, 0.95], 7.2, 0.9)],
      [...tieEls(tied[0]!, TIE_SLOTS[0]!), note([0, 0.1], 'free = no ties', 15)],
      tieEls(tied[1]!, TIE_SLOTS[1]!),
      tieEls(tied[2]!, TIE_SLOTS[2]!),
    ];
  },
  misconceptions: [{ test: (p, { options, answer }) => p !== answer && !!TIE_NOTE[options[p]!], hint: ({ options }, p) => [note([0, 1.9], TIE_NOTE[options[p as number]!] ?? 'look for a tie')] }],
}));

// ═════════════ 2. independent holonomic constraints ═════════════
const chainPts = (N: number): V2[] => (N === 2 ? [[-1.6, -0.3], [1.6, 0.5]] : [[-2.4, -0.6], [0, 0.9], [2.4, -0.4]]);
P.push(defineProbe<{ d: number; N: number }, number>({
  id: 'constraints.independent-constraints/rod-dimension', concept: 'constraints.independent-constraints', pattern: 'count', prompt: 'How many numbers can still vary?', difficulty: 2,
  generate: (r) => ({ d: r.pick([2, 3]), N: r.pick([2, 3]) }),
  scene: ({ d, N }) => {
    const ps = chainPts(N);
    return scene2([-5, -3, 5, 3],
      d === 2 ? poly([[-4, -2], [3.4, -2], [4.4, 1.8], [-3, 1.8]], 'fixed', true, 1.5, true) : null,
      ...(d === 3 ? [arr([-4.3, -2.4], [-3.3, -2.4], 'x'), arr([-4.3, -2.4], [-4.3, -1.4], 'z'), arr([-4.3, -2.4], [-3.65, -1.85], 'y')] : []),
      txt([3.2, 2.5], d === 2 ? 'in a plane' : 'in space', 'given', 18),
      ...ps.slice(1).map((p, k) => seg(ps[k]!, p, 'given', 4)),
      ...ps.map((p) => circ(p, 0.25, 'given', true)),
      txt([-2.6, 2.5], `${N} points, ${N - 1} ${N === 2 ? 'rod' : 'rods'}`, 'given', 18));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ d, N }) => d * N - (N - 1),
  reveal: ({ d, N }) => [truthText([0, -2.5], `${d}·${N} − ${N - 1} = ${d * N - N + 1}`, 22)],
  hints: ({ d, N }) => {
    const ps = chainPts(N);
    return [
      ps.slice(1).map((p, k) => ring(mulP(addP(p, ps[k]!), 0.5), 0.4)),
      [note([0, -1.6], 'each rod: −1')],
      [note([0, -2.3], `less than ${d * N}`)],
      ps.map((p) => note(addP(p, [0, 0.6]), d === 2 ? '(x, y)' : '(x, y, z)', 14)),
    ];
  },
  misconceptions: [
    { test: (p, { d, N }) => p === d * N, hint: () => [note([0, 1.9], 'each rod removes one number')] },
    { test: (p, { d, N }) => d === 3 && p === 2 * N - (N - 1), hint: () => [note([0, 1.9], 'space: x, y, z each')] },
    { test: (p, { N }) => p === N - 1, hint: () => [note([0, 1.9], 'count what is left over')] },
  ],
}));

const RANK_ANG = [0, 15, 30, 60, 75, 90, 105, 165, 180, 195, 210, 240, 255, 270, 285, 345];
P.push(defineProbe<{ a: number }, V2>({
  id: 'constraints.independent-constraints/rank-drop', concept: 'constraints.independent-constraints', pattern: 'place-point', prompt: 'Aim ∇h₂ so the rank drops.', difficulty: 3,
  generate: (r) => ({ a: r.pick(RANK_ANG) }),
  scene: ({ a }) => scene2([-4, -3, 4, 3], { k: 'grid', step: 1, role: 'fixed' },
    arr([0, 0], mulP(u2(a), 2), 'accent', '∇h₁'),
    txt([-2.4, 2.5], 'rank [∇h₁; ∇h₂]', 'given', 18)),
  widget: ({ a }) => ({ k: 'point', start: clP(mulP(u2(a + 90), 2)), snap: 0.1, through: [0, 0] }),
  truth: ({ a }) => clP(mulP(u2(a), 2.5)),
  judge: (p, { a }) => aimJudge(aimErr([0, 0], u2(a), p)),
  reveal: ({ a }) => [seg(mulP(u2(a), -3), mulP(u2(a), 3), 'truth', 3), truthText(addP(mulP(u2(a + 90), 1.1), mulP(u2(a), -1.5)), 'rank 1', 18)],
  hints: ({ a }) => {
    const b = a + 50, g2 = mulP(u2(b), 1.6), g1 = mulP(u2(a), 2);
    return [
      [ring(mulP(u2(a), 2), 0.4), box([-2.4, 2.5], 3.0, 0.6)],
      [note([2.4, -2.5], 'rank 1: rows ∥')],
      lineWedges([0, 0], a, 12, 2.6),
      [arr([0, 0], g2, 'hint', '∇h₂?'), poly([[0, 0], g1, addP(g1, g2), g2], 'hint', true, 1.5, true), note(mulP(addP(g1, g2), 0.5), 'area ≠ 0', 14)],
    ];
  },
  misconceptions: [{ test: (p, { a }) => aimErr([0, 0], u2(a), p) > 75 * D, hint: () => [note([2.2, 2.5], '⊥ rows keep rank 2')] }],
}));

// The same rank test on a picture of the two constraint sets: the line x = c and a circle. Where they cross,
// ∇h₁ (radial) and ∇h₂ = (1, 0) differ; where the line only touches, they are parallel and the rank drops.
const TL_B = 3.4;
P.push(defineProbe<{ a: number; R: number }, number>({
  id: 'constraints.independent-constraints/touch-line', concept: 'constraints.independent-constraints', pattern: 'place-point', prompt: 'Slide the line until the rank drops.', difficulty: 3,
  generate: (r) => ({ a: r.pick([-1.5, -1, -0.5, 0, 0.5, 1, 1.5]), R: r.pick([1.5, 2, 2.5]) }),
  scene: ({ a, R }) => scene2([-5.8, -1.4, 5.8, 6.6], { k: 'numberline', from: -5, to: 5, step: 1, role: 'fixed' },
    circ([a, TL_B], R, 'given'), pt([a, TL_B], 'fixed', undefined, 3),
    txt([-4.0, 6.2], 'h₁: circle', 'given', 16), txt([4.0, 6.2], 'h₂: x = c', 'accent', 16), txt([4.0, 5.5], 'rank [∇h₁; ∇h₂]', 'given', 15)),
  widget: ({ a }) => ({ k: 'value', min: -5, max: 5, step: 0.5, start: a, display: 'numberline' }),
  truth: ({ a, R }) => a + R,
  judge: (p, { a, R }) => { const e = Math.min(Math.abs(p - a - R), Math.abs(p - a + R)); return { ok: e <= 0.26, err: e }; },
  live: ({ a, R }, c) => {
    const d = c - a, h2 = R * R - d * d;
    const out: El2[] = [seg([c, 0.25], [c, 6.4], 'pred', 2.5)];
    if (h2 > 1e-6) { const s = Math.sqrt(h2); for (const y of [TL_B + s, TL_B - s]) out.push(pt([c, y], 'pred', undefined, 6)); }
    return out;
  },
  reveal: ({ a, R }) => [...[a + R, a - R].flatMap((c): El2[] => [seg([c, 0.25], [c, 6.4], 'truth', 2.5, true), pt([c, TL_B], 'truth', undefined, 6),
    arr([c, TL_B + 0.3], [c + Math.sign(c - a) * 1.1, TL_B + 0.3], 'truth', '∇h₁', 2.5), arr([c, TL_B - 0.3], [c + 1.0, TL_B - 0.3], 'accent', '∇h₂', 2)]),
    truthText([a, TL_B + R + 0.45], 'touch: rank 1', 17)],
  hints: ({ a, R }) => {
    const c0 = a, ys = [TL_B + R, TL_B - R];
    return [
      [box([4.0, 5.5], 3.6, 0.6)],
      [note([-4.0, 5.5], 'rank 1: ∇h₁ ∥ ∇h₂', 15), arr([-4.6, 4.6], [-3.6, 4.6], 'hint', '∇h₂', 2.5)],
      // at the start line the two crossings: ∇h₁ points up / down, ∇h₂ sideways, so the rows are independent
      ys.flatMap((y): El2[] => [arr([c0, y], [c0, y + Math.sign(y - TL_B) * 0.9], 'hint', '∇h₁', 2.5), arr([c0, y], [c0 + 0.9, y], 'hint', undefined, 2)]),
      [0, 45, 135, 180, 225, 315].map((g) => arr(addP([a, TL_B], mulP(u2(g), R)), addP([a, TL_B], mulP(u2(g), R + 0.7)), 'hint', undefined, 2)),
    ];
  },
  misconceptions: [
    { test: (p, { a, R }) => Math.abs(p - a) < R - 0.3, hint: () => [note([0, 0.9], 'two crossings: rank 2')] },
    { test: (p, { a, R }) => Math.abs(p - a) > R + 0.3, hint: () => [note([0, 0.9], 'no common point at all')] },
  ],
}));

type Rheo = 'spin' | 'hoop' | 'pull' | 'rod' | 'lift' | 'slope';
const RHEO: Rheo[] = ['spin', 'pull', 'lift'], SCLER: Rheo[] = ['hoop', 'rod', 'slope'];
// Moving constraints carry violet arrows on the wire / string / floor itself; the fixed ones get a black
// velocity arrow on the bead only (the bead moves, the shape does not). Half the cards show no formula.
function rheoCard(k: Rheo, showEq: boolean): Scene2 {
  const V = [-2.2, -2.1, 2.2, 2.1] as const;
  const eq = (s: string) => (showEq ? txt([0, -1.75], s, 'given', 16) : null);
  switch (k) {
    case 'spin': return card(V, seg(mulP(u2(25), -1.6), mulP(u2(25), 1.6), 'given', 2.5), circ(mulP(u2(25), 0.9), 0.17, 'given', true), ...curl([0, 0], 1.25, 60, 140), pt([0, 0], 'given', undefined, 4), eq('y = x tan ωt'));
    case 'hoop': { const b = addP([0, 0.2], mulP(u2(130), 1.2)); return card(V, circ([0, 0.2], 1.2), circ(b, 0.17, 'given', true), arr(addP(b, mulP(u2(220), 0.25)), addP(b, mulP(u2(220), 0.9)), 'given', 'v', 2), eq('x² + y² = 1')); }
    case 'pull': return card(V, seg([-1.2, 1.4], [1.2, 1.4], 'fixed', 3), seg([0, 1.4], [0.7, -0.5], 'given', 1.8), circ([0.7, -0.5], 0.2, 'given', true), seg([0, 1.4], [0, 1.9], 'given', 1.8), arr([0.3, 1.5], [0.3, 2.0], 'accent'), eq('x² + y² = l(t)²'));
    case 'rod': return card(V, circ([-1, -0.3], 0.2, 'given', true), circ([1, 0.6], 0.2, 'given', true), seg([-1, -0.3], [1, 0.6], 'given', 4), arr([1.15, 0.85], [1.55, 1.5], 'given', 'v', 2), eq('|p₁ − p₂| = L'));
    case 'lift': return card(V, rect(-1.6, -0.6, 1.6, -0.3, 'given'), circ([0, -0.1], 0.2, 'given', true), arr([-1.3, 0.1], [-1.3, 0.9], 'accent'), arr([1.3, 0.1], [1.3, 0.9], 'accent'), eq('y = h(t)'));
    case 'slope': { const d = unitP([-1.6, -1]); return card(V, poly([[-1.6, -1.1], [1.6, -1.1], [1.6, 0.9]], 'fixed', true, 2, true), circ([0.3, 0.1], 0.2, 'given', true), arr(addP([0.15, 0.32], mulP(d, 0.1)), addP([0.15, 0.32], mulP(d, 0.85)), 'given', 'v', 2), eq('y = x tan α')); }
  }
}
P.push(defineProbe<{ kinds: Rheo[]; eqs: boolean[] }, number[]>({
  id: 'constraints.independent-constraints/time-varying', concept: 'constraints.independent-constraints', pattern: 'pick-picture', prompt: 'Pick every constraint that changes with time.', difficulty: 2,
  generate: (r) => {
    const a = r.int(1, 3);
    return { kinds: r.shuffle([...r.shuffle([...RHEO]).slice(0, a), ...r.shuffle([...SCLER]).slice(0, 4 - a)]), eqs: r.shuffle([true, true, false, false]) };
  },
  scene: () => scene2([-5, -2.2, 5, 2.2], txt([0, 0.6], 'h(q, t) = 0', 'given', 30), txt([0, -0.7], 'fixed or moving?', 'given', 18)),
  widget: ({ kinds, eqs }) => ({ k: 'pick', options: kinds.map((k, i) => rheoCard(k, eqs[i]!)) }),
  truth: ({ kinds }) => kinds.map((k, i) => (RHEO.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([0, -1.7], `${kinds.filter((k) => RHEO.includes(k)).length} depend on t`, 20)],
  hints: () => [
    [box([0.06, 0.6], 0.24, 0.7)],
    [note([-3, -1.6], 'shape moving?')],
    [note([3, -1.6], 'moving shape ⇒ t')],
    [note([0, 1.7], 'bead moving ≠ t')],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => SCLER.includes(kinds[i]!)), hint: () => [note([0, -2.0], 'a fixed shape has no t')] },
    { test: (p, { kinds }) => kinds.some((k, i) => RHEO.includes(k) && !p.includes(i)), hint: () => [note([0, -2.0], 'a moving shape brings t')] },
  ],
}));

// ═════════════ 3. coordinates on the constraint surface ═════════════
// The curve changes per instance, so the one good coordinate does too: the angle on a circle, x on y = x² or
// a level line, y on x = y² or an upright line. The traps: a coordinate two spots share (or that never
// changes), both x and y (two numbers), and the distance r (stuck on the circle, shared by mirror spots elsewhere).
// The polar angle is never offered off the circle: on those curves it would also fix the bead.
type OneCo = 'angle' | 'x' | 'y' | 'xy' | 'r';
type OneCurve = 'circle' | 'parab' | 'side' | 'vline' | 'hline';
const ONE_TAG: Record<OneCo, string> = { angle: 'angle θ', x: 'just x', y: 'just y', xy: 'both x, y', r: 'radius r' };
const ONE_OK: Record<OneCurve, OneCo> = { circle: 'angle', parab: 'x', side: 'y', vline: 'y', hline: 'x' };
const oneEq = (k: OneCurve, c: number) => ({ circle: `x² + y² = ${c * c}`, parab: 'y = x²', side: 'x = y²', vline: `x = ${n(c)}`, hline: `y = ${n(c)}` })[k];
/** The curve in drawn units, scaled by s (the circle is drawn with radius 2 whatever R is). */
const oneCurveEl = (k: OneCurve, c: number, s: number, role: Role = 'given'): El2 => {
  const f: Record<OneCurve, [(t: number) => V2, number, number]> = {
    circle: [(t) => [2 * s * Math.cos(t), 2 * s * Math.sin(t)], 0, 2 * PI], parab: [(t) => [s * t, s * t * t], -1.6, 1.6], side: [(t) => [s * t * t, s * t], -1.6, 1.6],
    vline: [(t) => [s * c, s * t], -2.4, 2.4], hline: [(t) => [s * t, s * c], -2.4, 2.4],
  };
  const [g, a, b] = f[k];
  return { k: 'param', f: g, from: a, to: b, role, width: 2.5 };
};
/** A coordinate drawn for the bead at b (already scaled): angle arc, projections, or the radius. */
const oneCoEls = (k: OneCo, b: V2, role: Role, size = 15): El2[] => {
  const ang = ((angOf(b) % 360) + 360) % 360;
  switch (k) {
    case 'angle': return [seg([0, 0], b, 'fixed', 1, true), arcE([0, 0], 0.45 + 0.4 * (size > 15 ? 1 : 0), 0, ang, role, 'θ')];
    case 'x': return [seg(b, [b[0], 0], 'fixed', 1, true), arr([0, 0], [b[0], 0], role, 'x', 2.5)];
    case 'y': return [seg(b, [0, b[1]], 'fixed', 1, true), arr([0, 0], [0, b[1]], role, 'y', 2.5)];
    case 'xy': return [seg(b, [b[0], 0], role, 1.5, true), seg(b, [0, b[1]], role, 1.5, true), txt(addP(b, mulP(unitP(b), 0.45)), '(x, y)', role, size)];
    case 'r': return [arr([0, 0], b, role, 'r', 2.5)];
  }
};
function oneCard(k: OneCo, cv: OneCurve, c: number, b: V2): Scene2 {
  const s = 0.6, bb = mulP(b, s);
  return card([-2, -2.1, 2, 1.8], seg([-1.7, 0], [1.7, 0], 'fixed', 1), seg([0, -1.5], [0, 1.5], 'fixed', 1), oneCurveEl(cv, c, s), circ(bb, 0.15, 'given', true),
    ...oneCoEls(k, bb, 'accent'), txt([0, -1.85], ONE_TAG[k], 'given', 15));
}
/** The single coordinate that fails here, and the mirror spot on the curve that shares it. */
const oneTrap = (cv: OneCurve, wrong: OneCo, b: V2): V2 => (wrong === 'x' ? [b[0], -b[1]] : [-b[0], b[1]]);
const oneNote = (cv: OneCurve, k: OneCo) => (k === 'xy' ? 'that is two numbers' : k === 'r' ? (cv === 'circle' ? 'r is stuck at R' : 'two spots share this r')
  : (cv === 'vline' && k === 'x') || (cv === 'hline' && k === 'y') ? `${k} never changes` : `two spots share this ${k}`);
P.push(defineProbe<{ cv: OneCurve; c: number; b: V2; trap: OneCo; options: OneCo[]; answer: number }, number>({
  id: 'constraints.eliminate-holonomic/one-coordinate', concept: 'constraints.eliminate-holonomic', pattern: 'pick-picture', prompt: 'Which single number fixes the bead?', difficulty: 2,
  generate: (r) => {
    const cv = r.pick(['circle', 'parab', 'side', 'vline', 'hline'] as OneCurve[]), t = r.sign() * r.pick([0.8, 1.2, 1.4]), u = r.sign() * r.pick([0.8, 1.4, 1.9]);
    const c = cv === 'circle' ? r.pick([2, 3]) : r.sign() * r.pick([1, 1.5]);
    const b: V2 = cv === 'circle' ? clP(mulP(u2(r.pick([30, 50, 120, 140, 210, 230, 310, 330])), 2)) : cv === 'parab' ? [t, cl(t * t)] : cv === 'side' ? [cl(t * t), t] : cv === 'vline' ? [c, u] : [u, c];
    const trap: OneCo = cv === 'circle' ? r.pick(['x', 'y'] as OneCo[]) : ONE_OK[cv] === 'x' ? 'y' : 'x';
    return { cv, c, b, trap, ...shuffled(r, ONE_OK[cv], [trap, 'xy', 'r'] as OneCo[]) };
  },
  scene: ({ cv, c, b }) => scene2([-5, -2.8, 5, 2.8], seg([-2.6, 0], [2.6, 0], 'fixed', 1), seg([0, -2.6], [0, 2.6], 'fixed', 1), oneCurveEl(cv, c, 1), circ(b, 0.2, 'given', true),
    txt([3.6, 1.6], oneEq(cv, c), 'given', 20), txt([3.6, 0.8], 'one number?', 'given', 16)),
  widget: ({ options, cv, c, b }) => ({ k: 'choice', options: options.map((k) => oneCard(k, cv, c, b)) }),
  truth: ({ answer }) => answer,
  reveal: ({ cv, b }) => [...oneCoEls(ONE_OK[cv], b, 'truth', 18), truthText([3.6, -1.2], `${ONE_OK[cv] === 'angle' ? 'θ' : ONE_OK[cv]} alone`, 20)],
  hints: ({ cv, b, trap }) => {
    const m = oneTrap(cv, trap, b), side = m[0] >= 0 ? 1 : -1;
    return [
      [ring(b, 0.45)],
      [note([3.6, -0.3], 'one number only', 15)],
      [circ(m, 0.2, 'hint', false, true), seg(b, m, 'hint', 1.5, true), note(addP(m, [side * 0.95, m[1] > 0 ? 0.35 : -0.35]), `same ${trap}`, 14)],
      [cv === 'circle' ? note([-3.6, -2.2], 'r never changes', 15) : note(addP(m, [side * 0.95, m[1] > 0 ? -0.25 : 0.25]), 'same r too', 14)],
    ];
  },
  misconceptions: [{ test: (p, { answer }) => p !== answer, hint: ({ options, cv }, p) => [note([-3.4, 2.3], oneNote(cv, options[p as number]!))] }],
}));

type Rig = 'tri2' | 'quad2' | 'tri3' | 'tet3';
const RIG: Record<Rig, { d: number; pts: V2[]; bars: [number, number][] }> = {
  tri2: { d: 2, pts: [[-1.8, -1.2], [1.8, -0.8], [0.2, 1.6]], bars: [[0, 1], [1, 2], [2, 0]] },
  quad2: { d: 2, pts: [[-1.6, -1.4], [1.6, -1.4], [1.6, 1.4], [-1.6, 1.4]], bars: [[0, 1], [1, 2], [2, 3], [3, 0], [0, 2]] },
  tri3: { d: 3, pts: [[-1.8, -1.0], [1.6, -1.3], [0.6, 1.5]], bars: [[0, 1], [1, 2], [2, 0]] },
  tet3: { d: 3, pts: [[-1.8, -1.2], [1.6, -1.4], [0.5, -0.5], [0, 1.6]], bars: [[0, 1], [1, 2], [2, 0], [0, 3], [1, 3], [2, 3]] },
};
P.push(defineProbe<{ s: Rig }, number>({
  id: 'constraints.eliminate-holonomic/rigid-count', concept: 'constraints.eliminate-holonomic', pattern: 'count', prompt: 'How many numbers place this rigid body?', difficulty: 2,
  generate: (r) => ({ s: r.pick(['tri2', 'quad2', 'tri3', 'tet3'] as Rig[]) }),
  scene: ({ s }) => {
    const g = RIG[s];
    return scene2([-5, -2.6, 5, 2.6],
      ...(g.d === 3 ? [arr([-4.3, -2.2], [-3.3, -2.2], 'x'), arr([-4.3, -2.2], [-4.3, -1.2], 'z'), arr([-4.3, -2.2], [-3.65, -1.65], 'y')] : [poly([[-3.4, -2.2], [3.0, -2.2], [3.6, 2.2], [-2.8, 2.2]], 'fixed', true, 1.2, true)]),
      ...g.bars.map(([a, b]) => seg(g.pts[a]!, g.pts[b]!, 'given', 3.5, s === 'tet3' && (a === 2 || b === 2) && a + b !== 2)),
      ...g.pts.map((p) => circ(p, 0.18, 'given', true)),
      txt([3.6, 2.0], g.d === 2 ? 'in a plane' : 'in space', 'given', 18),
      txt([3.6, 1.3], 'lengths fixed', 'given', 16));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ s }) => (RIG[s].d === 2 ? 3 : 6),
  reveal: ({ s }) => { const g = RIG[s]; return [truthText([3.6, -1.6], `${g.d}·${g.pts.length} − ${g.bars.length} = ${g.d === 2 ? 3 : 6}`, 20)]; },
  hints: ({ s }) => {
    const g = RIG[s], v0 = g.pts[0]!;
    return [
      [ring(v0, 0.4)],
      [note([3.6, 0.5], `${g.d} each, −1 per bar`, 14)],
      [note([3.6, -0.3], 'like one frame', 15)],
      g.d === 2 ? [{ k: 'frame', pose: { t: 0.2, x: v0[0], y: v0[1] }, role: 'hint', len: 0.8 }, note(addP(v0, [0.2, -0.7]), 'x, y, θ', 14)]
        : [note(addP(v0, [0.6, -0.75]), '3 moves, 3 turns', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => p === RIG[s].d * RIG[s].pts.length, hint: () => [note([-1, 2.3], 'each bar fixes a length')] },
    { test: (p, { s }) => RIG[s].d === 3 && p === 3, hint: () => [note([-1, 2.3], 'space adds z and turns')] },
  ],
}));

// ═════════════ 4. holonomic constraint forces do no work ═════════════
// Half the instances are the workless case (fixed smooth hoop: N ⊥ v, P = 0). The contrasts show when a hoop
// force does work: friction along the wire (P = −f v), or a hoop that grows (the bead also moves outward at ṙ,
// along N, so P = ±N ṙ). The power is always the hoop force dotted with the bead's whole velocity.
type HoopK = 'smooth' | 'rough' | 'grow';
const hoopTruth = ({ kind, nOut, N, v, f, c }: { kind: HoopK; nOut: number; N: number; v: number; f: number; c: number }) => (kind === 'smooth' ? 0 : kind === 'rough' ? -f * v : nOut * N * c);
P.push(defineProbe<{ kind: HoopK; al: number; sv: number; nOut: number; N: number; v: number; f: number; c: number }, number>({
  id: 'constraints.holonomic-forces-workless/hoop-power', concept: 'constraints.holonomic-forces-workless', pattern: 'set-value', prompt: 'How much power does the hoop force deliver?', difficulty: 2,
  generate: (r) => ({ kind: r() < 0.5 ? 'smooth' : r.pick(['rough', 'grow'] as HoopK[]), al: r.pick([20, 60, 110, 150, 200, 250, 290, 330]), sv: r.sign(), nOut: r.sign(), N: r.int(2, 5), v: r.int(1, 3), f: r.int(1, 3), c: r.int(1, 2) }),
  scene: ({ kind, al, sv, nOut, N, v, f, c }) => {
    const b = mulP(u2(al), 2), t = mulP(u2(al + 90), sv), rr = mulP(u2(al), nOut);
    return scene2([-4.6, -3, 4.6, 3], circ([0, 0], 2, 'given'), pt([0, 0], 'fixed', undefined, 3),
      kind === 'grow' ? circ([0, 0], 2.6, 'fixed', false, true) : null,
      ...(kind === 'grow' ? [al + 120, al + 240].map((g) => arr(mulP(u2(g), 2.05), mulP(u2(g), 2.55), 'fixed', undefined, 2)) : []),
      circ(b, 0.18, 'given', true),
      arr(addP(b, mulP(t, 0.2)), addP(b, mulP(t, 0.6 + 0.35 * v)), 'given', `v = ${v}`), arr(b, addP(b, mulP(rr, 0.35 + 0.25 * N)), 'accent', `N = ${N}`),
      kind === 'rough' ? arr(addP(b, mulP(t, -0.2)), addP(b, mulP(t, -0.4 - 0.3 * f)), 'accent', `f = ${f}`) : null,
      // the bead rides out with the hoop: its velocity also has an outward part ṙ (drawn beside N, not on it)
      kind === 'grow' ? arr(addP(b, mulP(t, -0.4)), addP(addP(b, mulP(t, -0.4)), mulP(u2(al), 0.3 + 0.35 * c)), 'given', `ṙ = ${c}`) : null,
      txt([-3.4, 2.5], kind === 'smooth' ? 'no friction' : kind === 'rough' ? 'rough hoop' : 'hoop grows', 'given', 16),
      kind === 'grow' ? txt([-3.4, 1.9], 'no friction', 'given', 14) : null);
  },
  widget: () => ({ k: 'value', min: -15, max: 15, step: 1, start: -15, display: 'slider' }),
  truth: (i) => hoopTruth(i),
  reveal: (i) => {
    const { kind, al, sv, N, v, f, c, nOut } = i, b = mulP(u2(al), 2), P0 = hoopTruth(i);
    if (kind === 'smooth') return [rightMark(b, u2(al), mulP(u2(al + 90), sv), 0.35, 'truth'), truthText([3.3, -2.4], 'P = 0', 22)];
    if (kind === 'rough') return [rightMark(b, u2(al), mulP(u2(al + 90), sv), 0.35, 'truth'), truthText([3.3, -1.8], 'f against v', 17), truthText([3.3, -2.5], `−${f}·${v} = ${n(P0)}`, 20)];
    return [seg(addP(b, mulP(u2(al), -1.3)), addP(b, mulP(u2(al), 1.3)), 'truth', 2, true), truthText([3.3, -1.8], nOut > 0 ? 'N with ṙ' : 'N against ṙ', 17), truthText([3.3, -2.5], `${nOut > 0 ? '' : '−'}${N}·${c} = ${n(P0)}`, 20)];
  },
  hints: ({ kind, al, sv, N, v, f, c }) => {
    const b = mulP(u2(al), 2);
    return [
      [ring(b, 0.55)],
      [note([3.3, 2.5], 'P = force · v')],
      kind === 'grow' ? [rightMark(b, u2(al), mulP(u2(al + 90), sv), 0.4), ring(addP(addP(b, mulP(u2(al + 90), -0.4 * sv)), mulP(u2(al), 0.25 + 0.17 * c)), 0.45), note([3.3, 1.9], 'ṙ is along N', 15)]
        : [rightMark(b, u2(al), mulP(u2(al + 90), sv), 0.4), note([3.3, 1.9], 'N ⊥ v', 15)],
      [note([3.3, -1.6], kind === 'smooth' ? 'N has no v part' : kind === 'rough' ? `f·v = ${f}·${v}` : `|N·ṙ| = ${N}·${c}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p !== hoopTruth(i) && Math.abs(p) === i.N * i.v, hint: () => [note([0, -2.6], 'only force along v counts')] },
    { test: (p, i) => i.kind === 'rough' && p === i.f * i.v, hint: () => [note([0, -2.6], 'friction opposes v: minus')] },
    { test: (p, i) => i.kind !== 'smooth' && p === 0, hint: ({ kind }) => [note([0, -2.6], kind === 'rough' ? 'friction runs along v' : 'the hoop itself moves')] },
    { test: (p, i) => i.kind === 'grow' && p === -hoopTruth(i), hint: () => [note([0, -2.6], 'is N along ṙ?')] },
  ],
}));

// A bead on a smooth curved wire (no rod to aim along): the only direction whose power is zero for the
// bead's velocity is the one at right angles to the wire, so the zero-power rule is what finds the force.
const WIRES: { f: (x: number) => number; d: (x: number) => number }[] = [
  { f: (x) => 0.3 * x * x - 1.2, d: (x) => 0.6 * x },
  { f: (x) => 0.9 * Math.sin(0.9 * x), d: (x) => 0.81 * Math.cos(0.9 * x) },
  { f: (x) => 1.2 - 0.25 * x * x, d: (x) => -0.5 * x },
  { f: (x) => 0.5 * x + 0.6 * Math.sin(1.3 * x), d: (x) => 0.5 + 0.78 * Math.cos(1.3 * x) },
];
const wireAt = (w: number, x: number) => { const W = WIRES[w]!, b: V2 = [x, W.f(x)], t = unitP([1, W.d(x)]); return { b, t, nrm: perpP(t) }; };
P.push(defineProbe<{ w: number; x: number; s: number }, number>({
  id: 'constraints.holonomic-forces-workless/rod-force-angle', concept: 'constraints.holonomic-forces-workless', pattern: 'set-angle', prompt: 'Aim the wire’s force on the bead.', difficulty: 2,
  generate: (r) => {
    let w = 0, x = 1;
    for (let k = 0; k < 40; k++) {
      w = r.int(0, WIRES.length - 1); x = r.pick([-2.2, -1.6, -1, 1, 1.6, 2.2]);
      const { t } = wireAt(w, x);
      if (Math.abs(t[1]) > 0.25 && Math.abs(t[1]) < 0.9) break; // a visible tilt, so "straight up" is wrong
    }
    return { w, x, s: r.sign() };
  },
  scene: ({ w, x, s }) => {
    const { b, t } = wireAt(w, x), v = mulP(t, s);
    return scene2([-4.6, -2.6, 4.6, 2.6], { k: 'curve', f: WIRES[w]!.f, from: -3.4, to: 3.4, role: 'given', width: 3 }, circ(b, 0.2, 'given', true),
      arr(addP(b, mulP(v, 0.25)), addP(b, mulP(v, 1.4)), 'given', 'v'), txt([-3.4, 2.2], 'smooth wire', 'given', 16));
  },
  widget: ({ w, x, s }) => { const { b, t } = wireAt(w, x); return { k: 'angle', center: clP(b), start: cl(angOf(rotP(mulP(t, -s), 40)) * D), radius: 1.2 }; },
  truth: ({ w, x }) => cl(angOf(wireAt(w, x).nrm) * D),
  judge: (p, { w, x }) => { const e = lineAngErr(p, angOf(wireAt(w, x).nrm) * D); return { ok: e <= 10 * D, err: e }; },
  reveal: ({ w, x, s }) => { const { b, t, nrm } = wireAt(w, x); return [truthArrow(b, addP(b, mulP(nrm, 1.3)), 'wire force'), rightMark(b, nrm, mulP(t, s), 0.35, 'truth'), truthText([3.2, -2.2], 'Γ · v = 0', 20)]; },
  hints: ({ w, x }) => {
    const { b, t, nrm } = wireAt(w, x);
    return [
      [ring(b, 0.45)],
      [note([3.2, 2.2], 'power Γ · v = 0')],
      lineWedges(b, angOf(nrm), 25, 1.3),
      [seg(subP(b, mulP(t, 1.6)), addP(b, mulP(t, 1.6)), 'hint', 2, true), note(addP(b, mulP(t, 1.9)), 'tangent', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { w, x }) => lineAngErr(p, angOf(wireAt(w, x).t) * D) < 20 * D, hint: () => [note([0, -2.2], 'along v adds energy')] },
    { test: (p, { w, x }) => lineAngErr(p, 90 * D) < 6 * D && lineAngErr(p, angOf(wireAt(w, x).nrm) * D) > 10 * D, hint: () => [note([0, -2.2], 'not up: across the wire')] },
  ],
}));

// ═════════════ 5. Pfaffian constraint A(q)q̇ = 0 ═════════════
P.push(defineProbe<{ deg: number; vecs: [number, number, number][]; ok: boolean[] }, number[]>({
  id: 'constraints.pfaffian-constraint/allowed-qdot', concept: 'constraints.pfaffian-constraint', pattern: 'pick-picture', prompt: 'Pick every q̇ the constraint allows.', difficulty: 2,
  generate: (r) => {
    const deg = r.pick([0, 60, 90, 180]), c = cl(Math.cos(deg * D)), na = r.int(1, 3);
    const ok = r.shuffle([...Array(4)].map((_, k) => k < na));
    const vecs: [number, number, number][] = [], seen = new Set<string>();
    ok.forEach((good) => {
      for (let t = 0; t < 40; t++) {
        const th = c === 0.5 ? r.pick([-2, 2]) : r.pick([-2, -1, 1, 2]), y = r.int(-2, 2);
        const x = cl(c * th + (good ? 0 : r.pick([-2, -1, 1, 2])));
        const key = `${x},${y},${th}`;
        if (!seen.has(key) || t === 39) { seen.add(key); vecs.push([x, y, th]); break; }
      }
    });
    return { deg, vecs, ok };
  },
  scene: ({ deg }) => scene2([-5, -2.4, 5, 2.4],
    txt([0, 1.5], 'A(q) = [1, 0, −cos θ]', 'given', 24), txt([0, 0.4], `θ = ${deg}°`, 'accent', 22),
    txt([-2.6, -1.0], 'A q̇ = 0', 'given', 20), txt([2.4, -1.0], 'q̇ = (ẋ, ẏ, θ̇)', 'given', 18)),
  widget: ({ vecs }) => ({ k: 'pick', options: vecs.map((v) => card([-1.6, -1.8, 1.6, 1.8], mat([-0.55, 1.15], v.map((x) => [n(x)]), 'given', 30))) }),
  truth: ({ ok }) => ok.map((g, i) => (g ? i : -1)).filter((i) => i >= 0),
  reveal: ({ deg }) => [truthText([0, -1.9], `ẋ = ${n(cl(Math.cos(deg * D)))} θ̇`, 22)],
  hints: ({ deg }) => [
    [box([0, 1.5], 6.4, 0.8)],
    [note([0, -1.9], 'row · q̇ = 0')],
    [note([3.6, 0.4], `[1, 0, ${n(cl(-Math.cos(deg * D)))}]`, 17)],
    [note([-3.6, 0.4], cl(Math.cos(deg * D)) >= 0 ? `ẋ − ${n(cl(Math.cos(deg * D)))} θ̇ = 0` : `ẋ + ${n(cl(-Math.cos(deg * D)))} θ̇ = 0`, 17)],
  ],
  misconceptions: [
    { test: (p, { ok, vecs }) => ok.some((g, i) => g && !p.includes(i) && vecs[i]![1] !== 0), hint: () => [note([0, 2.2], 'ẏ is free here')] },
    { test: (p, { ok }) => p.some((i) => !ok[i]), hint: () => [note([0, 2.2], 'check ẋ against θ̇')] },
  ],
}));

const HEADS = [0, 30, 60, 90, 120, 150, 180, 210, 240, 270];
// Three row families: the allowed (ẋ, ẏ) is along θ, across θ, or along −θ, so the θ arc alone never gives it away.
const TD_FAM: { lbl: string; row: (th: number) => V2; allowed: (th: number) => number }[] = [
  { lbl: 'A = [sin θ, −cos θ, 0]', row: (th) => [Math.sin(th * D), -Math.cos(th * D)], allowed: (th) => th },
  { lbl: 'A = [cos θ, sin θ, 0]', row: (th) => [Math.cos(th * D), Math.sin(th * D)], allowed: (th) => th + 90 },
  { lbl: 'A = [sin θ, cos θ, 0]', row: (th) => [Math.sin(th * D), Math.cos(th * D)], allowed: (th) => -th },
];
P.push(defineProbe<{ th: number; f: number }, V2>({
  id: 'constraints.pfaffian-constraint/turning-direction', concept: 'constraints.pfaffian-constraint', pattern: 'place-vector', prompt: 'Draw an allowed (ẋ, ẏ) at this θ.', difficulty: 3,
  generate: (r) => ({ th: r.pick(HEADS), f: r.int(0, 2) }),
  scene: ({ th, f }) => scene2([-4, -3, 4, 3], { k: 'grid', step: 1, role: 'fixed' },
    seg([0, 0], [1.1, 0], 'fixed', 1.5, true), seg([0, 0], mulP(u2(th), 1.1), 'fixed', 1.5, true), arcE([0, 0], 0.7, 0, th === 0 ? 0.01 : th, 'accent', 'θ'), pt([0, 0], 'given', undefined, 6),
    txt([-1.7, 2.55], TD_FAM[f]!.lbl, 'given', 18), txt([2.7, 2.55], `θ = ${th}°`, 'accent', 18)),
  // start along the row itself: the one blocked direction
  widget: ({ th, f }) => ({ k: 'vector', from: [0, 0], start: clP(mulP(unitP(TD_FAM[f]!.row(th)), 1.5)), snap: 0.5 }),
  // either sense of the allowed line is right; the listed one points away from (1, −1)
  truth: ({ th, f }) => { const u = u2(TD_FAM[f]!.allowed(th)); return clP(mulP(u, dotP(u, [1, -1]) > 0 ? -2 : 2)); },
  judge: (p, { th, f }) => { if (lenP(p) < 0.5) return { ok: false, err: 9 }; return aimJudge(aimErr([0, 0], u2(TD_FAM[f]!.allowed(th)), p), 10); },
  reveal: ({ th, f }) => {
    const al = TD_FAM[f]!.allowed(th), row = mulP(unitP(TD_FAM[f]!.row(th)), 1.3);
    return [arr([0, 0], row, 'accent', 'row', 2.5), truthArrow([0, 0], mulP(u2(al), 2), 'allowed'), seg([0, 0], mulP(u2(al), -2), 'truth', 2, true), rightMark([0, 0], u2(al), row, 0.35, 'truth')];
  },
  hints: ({ th, f }) => {
    const rw = TD_FAM[f]!.row(th), row = mulP(unitP(rw), 1.5);
    return [
      [box([-1.7, 2.55], 4.4, 0.6)],
      [arr([0, 0], row, 'hint', 'row')],
      [note([2.4, -2.5], `(${n(cl(rw[0]))}, ${n(cl(rw[1]))}) · v = 0`, 16)],
      lineWedges([0, 0], TD_FAM[f]!.allowed(th), 15, 2.2),
    ];
  },
  misconceptions: [
    { test: (p, { th, f }) => lenP(p) > 0.3 && aimErr([0, 0], TD_FAM[f]!.row(th), p) < 15 * D, hint: () => [note([0, -2.5], 'that is the blocked way')] },
    { test: (p, { th, f }) => f !== 0 && lenP(p) > 0.3 && lineAngErr(angOf(p) * D, th * D) < 12 * D && lineAngErr(TD_FAM[f]!.allowed(th) * D, th * D) > 20 * D, hint: () => [note([0, -2.5], 'read this row, not θ')] },
  ],
}));

// ═════════════ 6. allowed velocities = null space of A ═════════════
P.push(defineProbe<{ n: number; k: number; A: number[][] }, number>({
  id: 'constraints.allowed-velocities/null-dimension', concept: 'constraints.allowed-velocities', pattern: 'count', prompt: 'How many independent allowed velocities?', difficulty: 2,
  generate: (r) => {
    const N = r.int(2, 6), k = r.int(1, N - 1);
    let A: number[][] = [];
    for (let t = 0; t < 40; t++) {
      A = Array.from({ length: k }, () => Array.from({ length: N }, () => r.int(-2, 2)));
      if (rank(A) === k) break;
      if (t === 39) A = Array.from({ length: k }, (_, i) => Array.from({ length: N }, (_, j) => (i === j ? 1 : 0)));
    }
    return { n: N, k, A };
  },
  scene: ({ n: N, A }) => scene2([-5, -3, 5, 3],
    txt([-3.6, 1.0], 'A =', 'given', 22), mat([-3.0, 1.5], A.map((row) => row.map((x) => n(x))), 'given', 32),
    txt([0, 2.5], 'A q̇ = 0', 'given', 22), txt([0, -2.4], `q̇ ∈ ℝ^${N}`, 'given', 20)),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ n: N, k }) => N - k,
  reveal: ({ n: N, k }) => [truthText([3.2, -2.4], `${N} − ${k} = ${N - k}`, 22)],
  hints: ({ n: N, k }) => [
    [box([-1.2, 1.5 - k * 0.3], 3.9, 0.5 + k * 0.45)],
    [note([3.0, 2.5], 'each row: −1')],
    [note([3.0, -1.6], `fewer than ${N}`)],
    [note([-3.0, -1.6], `rows = ${k}`)],
  ],
  misconceptions: [
    { test: (p, { k, n: N }) => p === k && k !== N - k, hint: () => [note([0, -1.0], 'rows block, not allow')] },
    { test: (p, { n: N }) => p === N, hint: () => [note([0, -1.0], 'each row removes one')] },
  ],
}));

const FIELD_FAM: { lbl: string; row: (q: V2) => V2 }[] = [
  { lbl: 'A(q) = [1, x]', row: ([x]) => [1, x] },
  { lbl: 'A(q) = [y, 1]', row: ([, y]) => [y, 1] },
  { lbl: 'A(q) = [x, 1]', row: ([x]) => [x, 1] },
  { lbl: 'A(q) = [1, −y]', row: ([, y]) => [1, -y] },
];
const allowedDir = (row: V2): V2 => unitP([-row[1], row[0]]);
P.push(defineProbe<{ f: number; Q: V2 }, V2>({
  id: 'constraints.allowed-velocities/direction-field', concept: 'constraints.allowed-velocities', pattern: 'place-point', prompt: 'Aim the allowed velocity line at Q.', difficulty: 3,
  generate: (r) => {
    const f = r.int(0, 3);
    let Q: V2 = [1, 1];
    for (let t = 0; t < 40; t++) {
      Q = [r.int(-2, 2), r.int(-1, 1)];
      if (offDiag(angOf(allowedDir(FIELD_FAM[f]!.row(Q))))) break;
    }
    return { f, Q };
  },
  scene: ({ f, Q }) => {
    const fam = FIELD_FAM[f]!, segs: El2[] = [];
    for (let x = -3; x <= 3; x++) for (let y = -2; y <= 2; y++) {
      // no dashes in Q's row or column: rows like [1, x] or [y, 1] repeat along them, so a neighbour would give the answer away
      if (x === Q[0] || y === Q[1]) continue;
      const d = mulP(allowedDir(fam.row([x, y])), 0.32);
      segs.push(seg(subP([x, y], d), addP([x, y], d), 'given', 2));
    }
    return scene2([-3.8, -2.9, 3.8, 2.9], { k: 'grid', step: 1, role: 'fixed' }, ...segs, pt(Q, 'accent', 'Q', 7),
      txt([-2.2, 2.55], fam.lbl, 'given', 18));
  },
  widget: ({ f, Q }) => ({ k: 'point', start: clP(addP(Q, mulP(perpP(allowedDir(FIELD_FAM[f]!.row(Q))), 1.2))), snap: 0.1, through: Q }),
  truth: ({ f, Q }) => clP(addP(Q, mulP(allowedDir(FIELD_FAM[f]!.row(Q)), 1.2))),
  judge: (p, { f, Q }) => aimJudge(aimErr(Q, allowedDir(FIELD_FAM[f]!.row(Q)), p)),
  reveal: ({ f, Q }) => {
    const fam = FIELD_FAM[f]!, d = allowedDir(fam.row(Q)), cross: El2[] = [];
    for (let x = -3; x <= 3; x++) for (let y = -2; y <= 2; y++) {
      if ((x === Q[0]) === (y === Q[1])) continue; // Q's row and column, without Q itself
      const e = mulP(allowedDir(fam.row([x, y])), 0.32);
      cross.push(seg(subP([x, y], e), addP([x, y], e), 'truth', 1.5));
    }
    return [...cross, seg(subP(Q, mulP(d, 0.9)), addP(Q, mulP(d, 0.9)), 'truth', 4)];
  },
  hints: ({ f, Q }) => {
    const row = FIELD_FAM[f]!.row(Q), d = allowedDir(row);
    return [
      [ring(Q, 0.4)],
      [arr(Q, addP(Q, mulP(unitP(row), 1)), 'hint', 'A(Q)')],
      lineWedges(Q, angOf(d), 15, 1.1),
      [note([2.4, -2.55], `A(Q) = [${n(row[0])}, ${n(row[1])}]`, 16)],
    ];
  },
  misconceptions: [{ test: (p, { f, Q }) => aimErr(Q, FIELD_FAM[f]!.row(Q), p) < 15 * D, hint: () => [note([0, -2.55], 'that is A’s row: blocked')] }],
}));

// ═════════════ 7. grasp constraint as A(q)q̇ = 0 ═════════════
const CELL = 0.5;
/** An outlined block of rows × cols cells, top-left at (x0, yTop). */
const cells = (x0: number, yTop: number, rows: number, cols: number, role: Role = 'given', dash = false): El2[] => {
  const out: El2[] = [poly(rectPts(x0, yTop - rows * CELL, x0 + cols * CELL, yTop), role, !dash, 2, true, dash)];
  for (let i = 1; i < rows; i++) out.push(seg([x0, yTop - i * CELL], [x0 + cols * CELL, yTop - i * CELL], role === 'given' ? 'fixed' : role, 1, dash));
  for (let j = 1; j < cols; j++) out.push(seg([x0 + j * CELL, yTop], [x0 + j * CELL, yTop - rows * CELL], role === 'given' ? 'fixed' : role, 1, dash));
  return out;
};
P.push(defineProbe<{ m: number; p: number; r: number }, V2>({
  id: 'constraints.grasp-as-pfaffian/block-size', concept: 'constraints.grasp-as-pfaffian', pattern: 'place-point', prompt: 'Drag A’s bottom-right corner into place.', difficulty: 2,
  generate: (r) => ({ m: r.int(2, 6), p: r.pick([3, 6]), r: r.int(2, 6) }),
  scene: ({ m, p, r }) => {
    const gx = m * CELL + 1.2;
    return scene2([-1.4, -3.6, 9.4, 4.7],
      txt([m * CELL / 2, 4.3], 'J_h', 'given', 18), ...cells(0, 3.9, r, m), txt([m * CELL / 2, 3.65 - r * CELL], `${m} joints`, 'given', 13),
      txt([gx + p * CELL / 2, 4.3], 'Gᵀ', 'given', 18), ...cells(gx, 3.9, r, p), txt([gx + p * CELL / 2, 3.65 - r * CELL], `${p} coords`, 'given', 13),
      ...cells(0, 0, 6, 12, 'fixed', true), txt([-0.7, -0.25], 'A', 'given', 22), txt([7.9, -0.6], 'A = [J_h, −Gᵀ]', 'given', 16));
  },
  widget: () => ({ k: 'point', start: [0.5, -0.5], snap: 0.5 }),
  truth: ({ m, p, r }) => [(m + p) * CELL, -r * CELL],
  tolerance: 0.2,
  live: (_, q) => (q[0] > 0.1 && q[1] < -0.1 ? [poly(rectPts(0, q[1], q[0], 0), 'pred', false, 2, true)] : [mark([0, 0])].map((e) => ({ ...e, role: 'pred' as Role }))),
  reveal: ({ m, p, r }) => [poly(rectPts(0, -r * CELL, (m + p) * CELL, 0), 'truth', false, 3, true), seg([m * CELL, 0], [m * CELL, -r * CELL], 'truth', 2), truthText([(m + p) * CELL / 2, -r * CELL - 0.35], `${r} × ${m + p}`, 18)],
  hints: ({ m, p, r }) => [
    [box([m * CELL / 2, 3.9 - r * CELL / 2], m * CELL + 0.3, r * CELL + 0.3), box([m * CELL + 1.2 + p * CELL / 2, 3.9 - r * CELL / 2], p * CELL + 0.3, r * CELL + 0.3)],
    [nudge([0.2, 0.35], [2.4, 0.35], 'side by side')],
    [seg([0, -r * CELL], [6, -r * CELL], 'hint', 2, true), note([6.8, -r * CELL], 'same rows', 14)],
    [mark([m * CELL, 0], 'J_h ends')],
  ],
  misconceptions: [
    { test: (q, { m, p, r }) => Math.abs(q[0] - Math.max(m, p) * CELL) < 0.2 && Math.abs(q[1] + 2 * r * CELL) < 0.2, hint: () => [note([4.5, 2.2], 'side by side, not stacked')] },
    { test: (q, { m, r }) => Math.abs(q[0] - m * CELL) < 0.2 && Math.abs(q[1] + r * CELL) < 0.2, hint: () => [note([4.5, 2.2], 'Gᵀ adds columns too')] },
  ],
}));

const GT_LIST: number[][][] = [[[1, 0], [0, 1]], [[0, 1], [1, 0]], [[1, 1], [0, 1]], [[1, 0], [1, 1]], [[1, -1], [0, 1]]];
const mv2 = (M: number[][], v: number[]): V2 => [M[0]![0]! * v[0]! + M[0]![1]! * v[1]!, M[1]![0]! * v[0]! + M[1]![1]! * v[1]!];
const inv2i = (M: number[][]): number[][] => { const d = M[0]![0]! * M[1]![1]! - M[0]![1]! * M[1]![0]!; return [[M[1]![1]! / d, -M[0]![1]! / d], [-M[1]![0]! / d, M[0]![0]! / d]]; };
P.push(defineProbe<{ J: number[][]; th: number[]; GT: number[][]; xd: number[] }, V2>({
  id: 'constraints.grasp-as-pfaffian/residual', concept: 'constraints.grasp-as-pfaffian', pattern: 'place-vector', prompt: 'Draw A q̇ for this motion.', difficulty: 3,
  generate: (r) => {
    let J: number[][] = [[1, 0], [0, 1]], th = [1, 0], GT = GT_LIST[0]!, xd = [1, 0];
    for (let t = 0; t < 60; t++) {
      J = [[r.int(-1, 2), r.int(-1, 2)], [r.int(-1, 2), r.int(-1, 2)]]; th = [r.int(-1, 1), r.int(-1, 1)]; GT = r.pick(GT_LIST);
      const jt = mv2(J, th);
      if (lenP(jt) < 0.5 || Math.max(Math.abs(jt[0]), Math.abs(jt[1])) > 3) continue;
      const x0 = mv2(inv2i(GT), [jt[0], jt[1]]).map(cl);
      xd = r() < 0.2 ? x0 : r.pick([[1, 0], [-1, 0], [0, 1], [0, -1]]).map((e, k) => x0[k]! + e);
      const res = subP(jt, mv2(GT, xd));
      if (xd.every((x) => Math.abs(x) <= 3) && Math.max(Math.abs(res[0]), Math.abs(res[1])) <= 3) break;
    }
    return { J, th, GT, xd };
  },
  scene: ({ J, th, GT, xd }) => scene2([-9.6, -4, 4, 4],
    ...miniGrid(-3.5, -3.5, 3.5, 3.5), arr([-3.5, 0], [3.7, 0], 'fixed', undefined, 1.5), arr([0, -3.5], [0, 3.7], 'fixed', undefined, 1.5),
    circ([0, 0], 0.3, 'fixed', false, true), txt([0.75, -0.4], '0', 'fixed', 14),
    txt([-6.4, 3.4], 'A q̇ = J_h θ̇ − Gᵀ ẋ', 'given', 20),
    txt([-9.0, 1.4], 'J_h', 'given', 18), mat([-8.6, 2.1], J, 'given', 30), txt([-6.0, 1.4], 'θ̇', 'given', 18), mat([-5.6, 2.1], th.map((x) => [x]), 'given', 30),
    txt([-9.0, -1.4], 'Gᵀ', 'given', 18), mat([-8.6, -0.7], GT, 'given', 30), txt([-6.0, -1.4], 'ẋ', 'given', 18), mat([-5.6, -0.7], xd.map((x) => [x]), 'given', 30)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [2.5, 2.5], snap: 0.5 }),
  truth: ({ J, th, GT, xd }) => clP(subP(mv2(J, th), mv2(GT, xd))),
  tolerance: 0.3,
  reveal: ({ J, th, GT, xd }) => {
    const res = clP(subP(mv2(J, th), mv2(GT, xd)));
    return [lenP(res) > 0.1 ? truthArrow([0, 0], res, 'A q̇') : truthPoint([0, 0], 'A q̇ = 0'), truthText([-6.4, -3.3], lenP(res) > 0.1 ? 'violated' : 'allowed', 20)];
  },
  hints: ({ J, th, GT, xd }) => {
    const jt = mv2(J, th), res = subP(jt, mv2(GT, xd));
    // H3: a disc that holds the answer off-centre (shifted towards the origin side, so it stays on the grid)
    const off: V2 = [res[0] > 0 ? -0.6 : 0.6, res[1] > 0 ? -0.5 : 0.5];
    return [
      [box([-6.4, 3.4], 5.6, 0.7)],
      [note([-6.4, -2.6], 'finger − object')],
      [circ(addP(res, off), 1.5, 'hint', false, true)],
      // H4: J_h θ̇, then −Gᵀẋ laid head to tail from its tip
      [arr([0, 0], jt, 'hint', 'J_h θ̇'), ...(lenP(mv2(GT, xd)) > 0.1 ? [arr(jt, res, 'hint', '−Gᵀ ẋ')] : [])],
    ];
  },
  misconceptions: [
    { test: (q, { J, th, GT, xd }) => lenP(mv2(GT, xd)) > 0.4 && lenP(subP(q, addP(mv2(J, th), mv2(GT, xd)))) < 0.3, hint: () => [note([-6.4, -3.6], 'subtract the object part')] },
    { test: (q, { J, th, GT, xd }) => lenP(mv2(GT, xd)) > 0.4 && lenP(subP(q, mv2(J, th))) < 0.3, hint: () => [note([-6.4, -3.6], 'subtract Gᵀ ẋ too')] },
  ],
}));

// ═════════════ 8. differentiating a holonomic constraint ═════════════
P.push(defineProbe<{ R: number; al: number }, V2>({
  id: 'constraints.holonomic-to-pfaffian/circle-tangent', concept: 'constraints.holonomic-to-pfaffian', pattern: 'place-point', prompt: 'Aim the allowed velocity at the dot.', difficulty: 2,
  generate: (r) => ({ R: r.pick([2, 3]), al: 30 * r.int(0, 11) }),
  scene: ({ R, al }) => scene2([-4.6, -3.7, 4.6, 3.7], { k: 'grid', step: 1, role: 'fixed' }, circ([0, 0], R), pt(mulP(u2(al), R), 'accent', undefined, 7),
    txt([-3.3, 3.3], `x² + y² = ${R * R}`, 'given', 18)),
  widget: ({ R, al }) => ({ k: 'point', start: clP(mulP(u2(al), R - 1.4)), snap: 0.1, through: clP(mulP(u2(al), R)) }),
  truth: ({ R, al }) => clP(addP(mulP(u2(al), R), mulP(u2(al + 90), 1.4))),
  judge: (p, { R, al }) => aimJudge(aimErr(clP(mulP(u2(al), R)), u2(al + 90), p)),
  reveal: ({ R, al }) => { const b = mulP(u2(al), R); return [seg(subP(b, mulP(u2(al + 90), 1.6)), addP(b, mulP(u2(al + 90), 1.6)), 'truth', 3), truthText([3.0, -3.3], 'x ẋ + y ẏ = 0', 18)]; },
  hints: ({ R, al }) => {
    const b = mulP(u2(al), R);
    return [
      [box([-3.3, 3.3], 2.6, 0.6)],
      [note([3.0, -3.3], '2x ẋ + 2y ẏ = 0', 16)],
      [arr(b, addP(b, mulP(u2(al), 1)), 'hint', '∇h')],
      [note([3.0, 3.3], 'v ⊥ ∇h')],
    ];
  },
  misconceptions: [{ test: (p, { R, al }) => aimErr(clP(mulP(u2(al), R)), u2(al), p) < 15 * D, hint: () => [note([0, -3.3], 'radial leaves the circle')] }],
}));

interface RowFam { h: string; row: string; dy: string; wrong: [string, string][]; curve: (s: number) => V2; s0: number; s1: number; curve2?: (s: number) => V2; grad: (p: V2) => V2; sm: number }
const ROW_FAMS: RowFam[] = [
  { h: 'y − x²', row: '[−2x, 1]', dy: '1', wrong: [['[2x, 1]', 'keep the minus sign'], ['[−x², 1]', 'differentiate, don’t copy'], ['[−2x, 0]', '∂h/∂y is 1 here']], curve: (s) => [s, s * s], s0: -1.6, s1: 1.6, grad: ([x]) => [-2 * x, 1], sm: 1 },
  { h: 'y − x³', row: '[−3x², 1]', dy: '1', wrong: [['[3x², 1]', 'keep the minus sign'], ['[−x³, 1]', 'differentiate, don’t copy'], ['[−3x, 1]', 'power rule: 3x²']], curve: (s) => [s, s * s * s], s0: -1.35, s1: 1.35, grad: ([x]) => [-3 * x * x, 1], sm: 0.9 },
  { h: 'x² + y² − 4', row: '[2x, 2y]', dy: '2y', wrong: [['[x², y²]', 'differentiate, don’t copy'], ['[2y, 2x]', 'x slot: ∂h/∂x'], ['[2x, −2y]', 'no minus sign here']], curve: (s) => [2 * Math.cos(s), 2 * Math.sin(s)], s0: 0, s1: 2 * PI, grad: ([x, y]) => [2 * x, 2 * y], sm: 2.3 },
  { h: 'xy − 1', row: '[y, x]', dy: 'x', wrong: [['[x, y]', 'x slot: ∂h/∂x'], ['[−y, x]', 'no minus sign here'], ['[xy, 0]', 'differentiate each slot']], curve: (s) => [s, 1 / s], s0: 0.4, s1: 2.6, curve2: (s) => [-s, -1 / s], grad: ([x, y]) => [y, x], sm: 1.6 },
  { h: 'x − sin y', row: '[1, −cos y]', dy: '−cos y', wrong: [['[1, cos y]', 'keep the minus sign'], ['[0, −cos y]', '∂h/∂x is 1 here'], ['[x, −sin y]', 'differentiate, don’t copy']], curve: (s) => [Math.sin(s), s], s0: -2.6, s1: 2.6, grad: ([, y]) => [1, -Math.cos(y)], sm: 0.8 },
];
P.push(defineProbe<{ f: number; options: string[]; answer: number }, number>({
  id: 'constraints.holonomic-to-pfaffian/pick-row', concept: 'constraints.holonomic-to-pfaffian', pattern: 'pick-picture', prompt: 'Which Pfaffian row comes from h = 0?', difficulty: 2,
  generate: (r) => { const f = r.int(0, ROW_FAMS.length - 1), F = ROW_FAMS[f]!; return { f, ...shuffled(r, F.row, F.wrong.map((w) => w[0])) }; },
  scene: ({ f }) => {
    const F = ROW_FAMS[f]!, c: V2 = [-2.2, 0];
    const tr = (g: (s: number) => V2) => (s: number): V2 => addP(c, g(s));
    return scene2([-5.4, -3, 5, 3],
      seg([-5, 0], [0.6, 0], 'fixed', 1), seg([c[0], -2.8], [c[0], 2.8], 'fixed', 1),
      { k: 'param', f: tr(F.curve), from: F.s0, to: F.s1, role: 'given', width: 3 },
      F.curve2 ? { k: 'param', f: tr(F.curve2), from: F.s0, to: F.s1, role: 'given', width: 3 } : null,
      txt([2.9, 1.4], `h = ${F.h}`, 'given', 22), txt([2.9, 0.2], 'h(q) = 0', 'given', 18), txt([2.9, -1.0], 'row = ?', 'accent', 20));
  },
  widget: ({ options }) => ({ k: 'choice', options: options.map((s) => textCard(s, 26)) }),
  truth: ({ answer }) => answer,
  reveal: ({ f }) => [truthText([2.9, -2.1], `(∂h/∂q) q̇: ${ROW_FAMS[f]!.row}`, 18)],
  hints: ({ f }) => {
    // H3: at one marked point the row is an arrow at right angles to the curve (a gradient), beside a tangent dash
    const F = ROW_FAMS[f]!, q = F.curve(F.sm), at = addP([-2.2, 0], q), g = unitP(F.grad(q)), tg = perpP(g);
    return [
      [box([2.9, 1.4], 3.6, 0.7)],
      [note([2.9, -2.1], 'row = ∂h/∂q')],
      [mark(at), arr(at, addP(at, g), 'hint', '∇h', 2.5), seg(subP(at, mulP(tg, 0.6)), addP(at, mulP(tg, 0.6)), 'hint', 2, true), note([2.9, 2.4], '[∂h/∂x, ∂h/∂y]', 16)],
      [note([-4.2, -2.6], `∂h/∂y = ${F.dy}`, 16)],
    ];
  },
  misconceptions: [{ test: (p, { answer }) => p !== answer, hint: ({ f, options }, p) => [note([2.9, 2.4], ROW_FAMS[f]!.wrong.find((w) => w[0] === options[p as number])?.[1] ?? 'differentiate each slot', 16)] }],
}));

// ═════════════ 9. integrable Pfaffian constraints ═════════════
type Lev = 'circles' | 'rays' | 'lines' | 'hyper' | 'parab';
const LEV: Record<Lev, { lbl: string; row: (q: V2) => V2; one: V2[] }> = {
  circles: { lbl: 'A = [2x, 2y]', row: ([x, y]) => [2 * x, 2 * y], one: Array.from({ length: 25 }, (_, k) => mulP(u2(k * 15), 1.5)) },
  rays: { lbl: 'A = [−y, x]', row: ([x, y]) => [-y, x], one: [mulP(u2(30), 0.3), mulP(u2(30), 2.3)] },
  lines: { lbl: 'A = [1, 2]', row: () => [1, 2], one: [[-2.2, 1.6], [2.6, -0.8]] },
  hyper: { lbl: 'A = [y, x]', row: ([x, y]) => [y, x], one: Array.from({ length: 13 }, (_, k): V2 => { const x = 0.45 + k * 0.17; return [x, 1 / x]; }) },
  parab: { lbl: 'A = [−2x, 1]', row: ([x]) => [-2 * x, 1], one: Array.from({ length: 13 }, (_, k): V2 => { const x = -1.8 + k * 0.3; return [x, x * x - 1.2]; }) },
};
const levCurves = (l: Lev): V2[][] => {
  const S = (f: (s: number) => V2, a: number, b: number, k = 24) => Array.from({ length: k + 1 }, (_, i) => f(a + ((b - a) * i) / k));
  switch (l) {
    case 'circles': return [0.5, 1, 1.5].map((r) => S((t) => mulP(u2(t), r), 0, 360, 28));
    case 'rays': return [0, 60, 120, 180, 240, 300].map((a) => [mulP(u2(a), 0.15), mulP(u2(a), 1.7)]);
    case 'lines': return [-2, -1, 0, 1, 2].map((c): V2[] => { const x0 = Math.max(-1.8, c - 3.2), x1 = Math.min(1.8, c + 3.2); return [[x0, (c - x0) / 2], [x1, (c - x1) / 2]]; });
    case 'hyper': return [0.4, 1.2, -0.4, -1.2].flatMap((c) => [S((x) => [x, c / x], Math.abs(c) / 1.7, 1.8), S((x) => [-x, -c / x], Math.abs(c) / 1.7, 1.8)]);
    case 'parab': return [-1.4, -0.6, 0.2].map((c) => { const w = Math.min(1.7, Math.sqrt(1.6 - c)); return S((x) => [x, x * x + c], -w, w, 20); });
  }
};
const levCard = (l: Lev): Scene2 => card([-2, -1.8, 2, 1.8], poly(rectPts(-1.9, -1.7, 1.9, 1.7), 'fixed', false, 1, true), ...levCurves(l).map((ps) => poly(ps, 'given', false, 2.5)));
const LEV_C: V2 = [-1.6, 0];
P.push(defineProbe<{ fam: Lev; options: Lev[]; answer: number }, number>({
  id: 'constraints.integrable-constraint/level-sets', concept: 'constraints.integrable-constraint', pattern: 'pick-picture', prompt: 'Which curves does A(q) keep you on?', difficulty: 3,
  generate: (r) => {
    const all: Lev[] = ['circles', 'rays', 'lines', 'hyper', 'parab'], fam = r.pick(all);
    return { fam, ...shuffled(r, fam, r.shuffle(all.filter((x) => x !== fam)).slice(0, 3)) };
  },
  scene: ({ fam }) => scene2([-5, -2.8, 5, 2.8],
    { k: 'field', f: (p) => { const rw = LEV[fam].row(subP(p, LEV_C)); return [-rw[1], rw[0]]; }, step: 0.6, ticks: true, role: 'given', region: [-4.6, -2.5, 1.4, 2.5] },
    pt(LEV_C, 'fixed', undefined, 3),
    txt([3.4, 1.3], LEV[fam].lbl, 'given', 20), txt([3.4, 0.3], 'A q̇ = 0', 'given', 18)),
  widget: ({ options }) => ({ k: 'choice', options: options.map(levCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ fam }) => [...levCurves(fam).map((ps) => poly(ps.map((q) => addP(LEV_C, mulP(q, 1.35))), 'truth', false, 2.5)), truthText([3.4, -1.0], 'level sets of h', 18)],
  hints: ({ fam }) => {
    const one = LEV[fam].one.map((q) => addP(LEV_C, q));
    return [
      [box([3.4, 1.3], 3.0, 0.7)],
      [note([3.4, -1.0], 'follow the dashes', 16)],
      [0.2, 0.5, 0.8].map((s) => ring(one[Math.round(s * (one.length - 1))]!, 0.3)),
      [poly(one.slice(0, Math.max(2, Math.ceil(one.length * 0.55))), 'hint', false, 3)],
    ];
  },
  misconceptions: [{ test: (p, { answer }) => p !== answer, hint: () => [note([3.4, -2.2], 'curves follow the dashes')] }],
}));

const saTail = (a: V2): V2 => addP([-1, 0], mulP(unitP(addP(unitP(a), allowedDir(a))), 0.45));
const SCALES: { lbl: string; s: number }[] = [{ lbl: 's = −2', s: -2 }, { lbl: 's = 3', s: 3 }, { lbl: 's = x² + 1', s: 2 }, { lbl: 's = −(1 + y²)', s: -1 }];
P.push(defineProbe<{ a: V2; k: number }, V2>({
  id: 'constraints.integrable-constraint/scaled-row', concept: 'constraints.integrable-constraint', pattern: 'place-point', prompt: 'Aim the allowed line for the scaled row.', difficulty: 2,
  generate: (r) => {
    let a: V2 = [1, 2];
    for (let t = 0; t < 40; t++) { a = [r.int(-2, 2), r.int(-2, 2)]; if (lenP(a) > 0 && a[0] !== a[1]) break; }
    return { a, k: r.int(0, SCALES.length - 1) };
  },
  scene: ({ a, k }) => {
    // s·a is drawn from a point beside Q, so it runs parallel to a instead of covering it (the offset is diagonal,
    // half along a and half across, so the step from Q to its tail does not point along the answer line)
    const Q: V2 = [-1, 0], s = SCALES[k]!.s, ah = unitP(a), Q2 = saTail(a);
    return scene2([-4.2, -3, 4.2, 3], { k: 'grid', step: 1, role: 'fixed' }, pt(Q, 'given', undefined, 7),
      arr(Q, addP(Q, mulP(ah, 1.1)), 'given', 'a', 2), arr(Q2, addP(Q2, mulP(ah, 0.8 * s)), 'accent', 's·a', 3),
      txt([2.2, 2.55], `a = [${n(a[0])}, ${n(a[1])}]`, 'given', 18), txt([2.2, 1.9], SCALES[k]!.lbl, 'accent', 18), txt([2.2, -2.5], 'A = s(q)·a', 'given', 18));
  },
  widget: ({ a }) => ({ k: 'point', start: clP(addP([-1, 0], mulP(rotP(unitP(a), 45), 1.4))), snap: 0.1, through: [-1, 0] }),
  truth: ({ a }) => clP(addP([-1, 0], mulP(allowedDir(a), 1.4))),
  judge: (p, { a }) => aimJudge(aimErr([-1, 0], allowedDir(a), p)),
  reveal: ({ a }) => { const d = allowedDir(a); return [seg(addP([-1, 0], mulP(d, -2.2)), addP([-1, 0], mulP(d, 2.2)), 'truth', 3), truthText([2.2, -1.8], 'unchanged', 18)]; },
  hints: ({ a, k }) => [
    [ring(addP(saTail(a), mulP(unitP(a), 0.8 * SCALES[k]!.s)), 0.35)],
    [note([2.2, 1.2], 's ≠ 0: only scales', 15)],
    lineWedges([-1, 0], angOf(allowedDir(a)), 15, 1.6),
    [note([2.2, 0.5], 's(a·v) = 0 ⇔ a·v = 0', 15)],
  ],
  misconceptions: [{ test: (p, { a }) => aimErr([-1, 0], a, p) < 15 * D, hint: () => [note([0, -2.5], 'that is the row: blocked')] }],
}));

// ═════════════ 10. nonholonomic constraints ═════════════
type Side = 'turnroll' | 'semi' | 'slide' | 'none' | 'crab' | 'zig';
const rotP = (p: V2, deg: number): V2 => { const c = Math.cos(deg * D), s = Math.sin(deg * D); return [c * p[0] - s * p[1], s * p[0] + c * p[1]]; };
/** The S-curve of the parallel-parking move (coin frame): forward from (0, 0) heading +x to (1.6, sd) heading +x. */
const zigAt = (sd: number, s: number): { p: V2; d: V2 } => ({ p: [1.6 * s, sd * (3 * s * s - 2 * s * s * s)], d: [1.6, sd * (6 * s - 6 * s * s)] });
/** Path picture in the coin's frame (heading +x, flag at (0, sd)), rotated by th0. */
function sideEls(k: Side, sd: number, th0: number, role: Role = 'accent'): El2[] {
  const R = (p: V2) => rotP(p, th0), sg = Math.sign(sd);
  const head = (at: V2, dir: V2): El2 => arr(R(at), R(addP(at, mulP(unitP(dir), 0.45))), 'given', undefined, 2);
  switch (k) {
    case 'slide': return [poly([R([0, 0]), R([0, sd])], role, false, 3), ...[0.25, 0.5, 0.75].map((s) => head([0, sd * s], [1, 0]))];
    case 'crab': return [poly([R([0, 0]), R([1.1, sd / 2]), R([0, sd])], role, false, 3), ...[0.25, 0.75].map((s) => head([s < 0.5 ? 0.55 : 0.55, sd * s], [1, 0]))];
    case 'turnroll': return [poly([R([0, 0]), R([0, sd])], role, false, 3), ...curl(R([0, 0]), 0.35, sg > 0 ? -30 + th0 : 30 + th0, sg > 0 ? 80 + th0 : -80 + th0, 'given'), ...[0.3, 0.6].map((s) => head([0, sd * s], [0, sg]))];
    case 'semi': {
      const c: V2 = [0, sd / 2], r0 = Math.abs(sd) / 2;
      const pts = Array.from({ length: 19 }, (_, i) => R(addP(c, [r0 * Math.sin((i * PI) / 18), -sg * r0 * Math.cos((i * PI) / 18)])));
      const tan = (t: number): V2 => [Math.cos(t), sg * Math.sin(t)];
      return [poly(pts, role, false, 3), ...[0.25, 0.5, 0.75].map((f) => head(addP(c, [r0 * Math.sin(f * PI), -sg * r0 * Math.cos(f * PI)]), tan(f * PI)))];
    }
    case 'zig': {
      // forward along an S to beside the flag, then roll straight back (heading still +x) onto it
      const pts = Array.from({ length: 17 }, (_, i) => R(zigAt(sd, i / 16).p));
      return [poly(pts, role, false, 3), arr(R([1.6, sd]), R([0.2, sd]), role, undefined, 3), ...[0.3, 0.7].map((s) => head(zigAt(sd, s).p, zigAt(sd, s).d)), head([0.9, sd + 0.3 * sg], [1, 0])];
    }
    case 'none': return [];
  }
}
/** Ghost coins (position, heading in degrees) along a path in the coin's frame, rotated by th0. */
function sidePoses(k: Side, sd: number, th0: number): [V2, number][] {
  const sg = Math.sign(sd), out: [V2, number][] = [];
  if (k === 'turnroll') [0, 0.5, 1].forEach((s) => out.push([[0, sd * s], 90 * sg]));
  if (k === 'semi') { const r0 = Math.abs(sd) / 2; [0.25, 0.5, 0.75, 1].forEach((f) => out.push([[r0 * Math.sin(f * PI), sd / 2 - sg * r0 * Math.cos(f * PI)], sg * f * 180])); }
  if (k === 'zig') { [0.33, 0.67, 1].forEach((s) => { const z = zigAt(sd, s); out.push([z.p, angOf(z.d)]); }); out.push([[0, sd], 0]); }
  return out.map(([p, h]) => [rotP(p, th0), h + th0]);
}
const flag = (at: V2): El2[] => [seg(at, addP(at, [0, 0.8]), 'given', 2), poly([addP(at, [0, 0.8]), addP(at, [0.5, 0.65]), addP(at, [0, 0.5])], 'accent', true, 1.5, true), pt(at, 'given', undefined, 5)];
/** In the parking variant the flag also carries the heading the coin must end with. */
const flagHead = (at: V2, th0: number): El2[] => diskTop(at, th0, 0.35, 'fixed', true);
const SIDE_NOTE: Record<Side, string> = { turnroll: '', semi: '', zig: '', slide: 'no sideways rolling', crab: 'motion must follow heading', none: 'turn first, then roll' };
P.push(defineProbe<{ th0: number; sd: number; park: boolean; options: Side[]; answer: number }, number>({
  id: 'constraints.nonholonomic-constraint/sidestep', concept: 'constraints.nonholonomic-constraint', pattern: 'pick-picture', prompt: 'How can the coin reach the flag?', difficulty: 3,
  generate: (r) => {
    const th0 = r.pick([0, 90]), sd = r.sign() * r.pick([2, 2.5]), park = r() < 0.4;
    if (park) return { th0, sd, park, ...shuffled(r, 'zig' as Side, [r.pick(['turnroll', 'semi'] as Side[]), ...r.shuffle(['slide', 'none', 'crab'] as Side[]).slice(0, 2)]) };
    return { th0, sd, park, ...shuffled(r, r.pick(['turnroll', 'semi'] as Side[]), ['slide', 'none', 'crab'] as Side[]) };
  },
  promptFor: ({ park }) => (park ? 'Reach the flag facing its way.' : 'How can the coin reach the flag?'),
  scene: ({ th0, sd, park }) => scene2([-4.2, -3.3, 4.2, 3.3], { k: 'grid', step: 1, role: 'fixed' }, ...diskTop([0, 0], th0, 0.6), ...flag(rotP([0, sd], th0)),
    ...(park ? flagHead(rotP([0, sd], th0), th0) : []),
    txt([-2.6, 2.9], 'rolls, never slides', 'given', 16)),
  widget: ({ th0, sd, park, options }) => ({ k: 'choice', options: options.map((k) => {
    const mid = rotP([0.4, sd / 2], th0);
    return card([mid[0] - 2.1, mid[1] - 2.1, mid[0] + 2.1, mid[1] + 2.1], ...diskTop([0, 0], th0, 0.4, 'fixed', false), ...(park ? flagHead(rotP([0, sd], th0), th0) : []), ...flag(rotP([0, sd], th0)),
      ...(k === 'none' ? [txt(th0 === 90 ? addP(mid, [0, 1.3]) : addP(mid, [1.0, 0]), 'can’t reach', 'accent', 20)] : sideEls(k, sd, th0)));
  }) }),
  truth: ({ answer }) => answer,
  // ghost coins along the right path: the heading always lies along the path, and it is the heading that turns
  reveal: ({ th0, sd, options, answer }) => [...sideEls(options[answer]!, sd, th0, 'truth'),
    ...sidePoses(options[answer]!, sd, th0).flatMap(([p, h]) => diskTop(p, h, 0.3, 'truth', false))],
  hints: ({ th0, sd, park }) => [
    [ring(rotP([0.95, 0], th0), 0.45)],
    [note([2.4, -2.9], 'roll along heading', 15)],
    [note([-2.4, -2.9], 'heading can turn', 15), ...(park ? [ring(addP(rotP([0, sd], th0), mulP(u2(th0), 0.5)), 0.5)] : [])],
    park ? diskTop(rotP([0, sd], th0), th0, 0.6, 'hint', false) : diskTop([0, 0], th0 + 90 * Math.sign(sd), 0.6, 'hint'),
  ],
  misconceptions: [{ test: (p, { answer }) => p !== answer, hint: ({ options, park }, p) => {
    const k = options[p as number]!;
    return [note([0, 2.3], park && (k === 'turnroll' || k === 'semi') ? 'end heading must match' : SIDE_NOTE[k] || 'roll along heading', 16)];
  } }],
}));

const NH: Sys[] = ['coin', 'skate', 'ballroll', 'cartwheel'], HOL: Sys[] = ['pend', 'rod', 'hoop', 'arm', 'rail'];
P.push(defineProbe<{ kinds: Sys[] }, number[]>({
  id: 'constraints.nonholonomic-constraint/pick-systems', concept: 'constraints.nonholonomic-constraint', pattern: 'pick-picture', prompt: 'Pick every nonholonomic system.', difficulty: 2,
  generate: (r) => {
    const a = r.int(1, 3), hol = r.shuffle([...HOL]).slice(0, 4 - a);
    // the rail wheel (rolls but holonomic) shows up often, so "it rolls" is never enough
    if (!hol.includes('rail') && r() < 0.5) hol[0] = 'rail';
    return { kinds: r.shuffle([...r.shuffle([...NH]).slice(0, a), ...hol]) };
  },
  scene: () => scene2([-5, -2.2, 5, 2.2], txt([0, 0.8], 'speeds tied', 'given', 26), txt([0, -0.4], 'places still free', 'given', 20)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(sysCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (NH.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([0, -1.6], kinds.filter((k) => NH.includes(k)).map((k) => SYS_NAME[k].split(' ').pop()).join(', '), 18)],
  hints: () => [
    [note([-3.2, 1.8], 'speed rule only?', 15)],
    [note([3.2, 1.8], 'can it steer?', 15)],
    [note([-3.2, -1.8], 'rail: x = ρφ', 15)],
    [note([3.2, -1.8], 'fixed shape: holonomic', 15)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'rail'), hint: () => [note([0, 2.0], 'one rail: x = ρφ')] },
    { test: (p, { kinds }) => p.some((i) => HOL.includes(kinds[i]!) && kinds[i] !== 'rail'), hint: () => [note([0, 2.0], 'a fixed shape is holonomic')] },
    { test: (p, { kinds }) => kinds.some((k, i) => NH.includes(k) && !p.includes(i)), hint: () => [note([0, 2.0], 'rolling + steering: places free')] },
  ],
}));

// ═════════════ 11. constraint forces Γ = Aᵀλ ═════════════
P.push(defineProbe<{ th: number }, number>({
  id: 'constraints.pfaffian-constraint-forces/skate-force', concept: 'constraints.pfaffian-constraint-forces', pattern: 'set-angle', prompt: 'Aim the ice’s force on the blade.', difficulty: 2,
  generate: (r) => ({ th: 15 * r.int(0, 23) }),
  scene: ({ th }) => scene2([-4.2, -3, 4.2, 3], blade([0, 0], th, 2.4), arr(mulP(u2(th), 1.4), mulP(u2(th), 2.4), 'given', 'v'),
    txt([-2.0, 2.55], 'A = [sin θ, −cos θ, 0]', 'given', 17)),
  widget: ({ th }) => ({ k: 'angle', center: [0, 0], start: cl(((th + 45) % 360) * D), radius: 1.7 }),
  truth: ({ th }) => cl(((th + 90) % 360) * D),
  judge: (p, { th }) => { const e = lineAngErr(p, (th + 90) * D); return { ok: e <= 10 * D, err: e }; },
  reveal: ({ th }) => [truthArrow([0, 0], mulP(u2(th + 90), 1.6), 'Aᵀλ'), seg([0, 0], mulP(u2(th - 90), 1.6), 'truth', 2, true)],
  hints: ({ th }) => [
    [ring([0, 0], 1.35)],
    [note([2.6, -2.55], 'Γ = Aᵀλ')],
    lineWedges([0, 0], th + 90, 15, 1.8),
    [note([-2.0, -2.55], `A = [${n(cl(Math.sin(th * D)))}, ${n(cl(-Math.cos(th * D)))}, 0]`, 16)],
  ],
  misconceptions: [{ test: (p, { th }) => lineAngErr(p, th * D) < 20 * D, hint: () => [note([2.0, 2.0], 'along v it would push')] }],
}));

// One row (Γ = λ a) or two rows (Γ = λ₁a₁ + λ₂a₂): the force is the rows mixed by the multipliers. The rows are drawn as
// violet arrows; the givens sit low in front of the camera so they stay on the stage.
const QS_TXT: V3[] = [[1.6, -2.6, 2.0], [1.6, -2.6, 1.55], [1.6, -2.6, 1.1]];
const QS_NOTE: V3 = [-1.6, 2.2, -1.4];
const qsGamma = (rows: number[][], lam: number[]): V3 => v3([0, 1, 2].map((j) => rows.reduce((s, a, i) => s + a[j]! * lam[i]!, 0) + 0));
const v3s = (a: readonly number[]) => `[${a.map(n).join(', ')}]`;
P.push(defineProbe<{ rows: number[][]; lam: number[] }, V3>({
  id: 'constraints.pfaffian-constraint-forces/q-space-force', concept: 'constraints.pfaffian-constraint-forces', pattern: 'place-point', prompt: 'Place the tip of Γ = Aᵀλ.', difficulty: 3,
  generate: (r) => {
    if (r() < 0.5) {
      const lam = r.pick([1, 2, -1]);
      let A = [1, 0, -1];
      for (let t = 0; t < 40; t++) {
        A = [0, 1, 2].map(() => (Math.abs(lam) === 2 ? r.int(-1, 1) : r.int(-2, 2)));
        if (A.filter((x) => x !== 0).length >= 2) break;
      }
      return { rows: [A], lam: [lam] };
    }
    let rows = [[1, 0, 0], [0, 1, 1]], lam = [1, 2];
    for (let t = 0; t < 80; t++) {
      const a1 = [0, 1, 2].map(() => r.int(-1, 1)), a2 = [0, 1, 2].map(() => r.int(-1, 1)), l = [r.pick([-1, 1, 2]), r.pick([-1, 1, 2])];
      const cr = [a1[1]! * a2[2]! - a1[2]! * a2[1]!, a1[2]! * a2[0]! - a1[0]! * a2[2]!, a1[0]! * a2[1]! - a1[1]! * a2[0]!];
      const g = qsGamma([a1, a2], l);
      // independent rows, each with two entries, Γ on the floor grid and far from either row's share alone
      if (cr.every((c) => c === 0) || a1.filter((x) => x).length < 2 || a2.filter((x) => x).length < 2) continue;
      if (g.some((c) => Math.abs(c) > 2.5) || Math.hypot(...g) < 0.9) continue;
      rows = [a1, a2]; lam = l; break;
    }
    return { rows, lam };
  },
  scene: ({ rows, lam }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'arrow3', from: [0, 0, 0], to: [2.7, 0, 0], role: 'x', label: 'q₁' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 2.7, 0], role: 'y', label: 'q₂' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 0, 2.7], role: 'z', label: 'q₃' },
    { k: 'segment3', a: [-2.5, 0, 0], b: [0, 0, 0], role: 'fixed', width: 1 }, { k: 'segment3', a: [0, -2.5, 0], b: [0, 0, 0], role: 'fixed', width: 1 }, { k: 'segment3', a: [0, 0, -2.5], b: [0, 0, 0], role: 'fixed', width: 1 },
    ...rows.map((a, i): El3 => ({ k: 'arrow3', from: [0, 0, 0], to: v3(a), role: 'accent', width: 2.5, label: rows.length === 1 ? 'row a' : `a${i === 0 ? '₁' : '₂'}` })),
    ...(rows.length === 1
      ? [{ k: 'text3', at: QS_TXT[0]!, text: `A = ${v3s(rows[0]!)}`, size: 18 } as El3, { k: 'text3', at: QS_TXT[1]!, text: `λ = ${n(lam[0]!)}`, role: 'accent', size: 18 } as El3]
      : [{ k: 'text3', at: QS_TXT[0]!, text: `a₁ = ${v3s(rows[0]!)}`, size: 17 } as El3, { k: 'text3', at: QS_TXT[1]!, text: `a₂ = ${v3s(rows[1]!)}`, size: 17 } as El3,
        { k: 'text3', at: QS_TXT[2]!, text: `λ = (${n(lam[0]!)}, ${n(lam[1]!)})`, role: 'accent', size: 17 } as El3]),
  ], { distance: 8, target: [0, 0, 0.3], yaw: 0.6, pitch: 0.45 }),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ rows, lam }) => qsGamma(rows, lam),
  tolerance: 0.25,
  reveal: ({ rows, lam }) => {
    const g = qsGamma(rows, lam), parts: El3[] = [];
    if (rows.length === 2) {
      const p1 = v3(rows[0]!.map((x) => x * lam[0]!));
      const cr = [rows[0]![1]! * rows[1]![2]! - rows[0]![2]! * rows[1]![1]!, rows[0]![2]! * rows[1]![0]! - rows[0]![0]! * rows[1]![2]!, rows[0]![0]! * rows[1]![1]! - rows[0]![1]! * rows[1]![0]!];
      parts.push({ k: 'arrow3', from: [0, 0, 0], to: p1, role: 'truth', width: 2, label: 'λ₁a₁' }, { k: 'arrow3', from: p1, to: g, role: 'truth', width: 2, label: 'λ₂a₂' },
        { k: 'axis3', point: [0, 0, 0], dir: v3(cr), length: 4, role: 'truth', label: 'allowed q̇' });
    }
    return [{ k: 'arrow3', from: [0, 0, 0], to: g, role: 'truth', width: 3, label: 'Γ' } as El3, { k: 'path3', pts: [[g[0], 0, 0], [g[0], g[1], 0], g], role: 'truth', width: 1.5 } as El3, ...parts];
  },
  hints: ({ rows, lam }) => {
    if (rows.length === 2) {
      const p1 = v3(rows[0]!.map((x) => x * lam[0]!)), g = qsGamma(rows, lam);
      return [
        [ring3([0, 0, 0], 0.3)],
        [note3([-1.6, 2.2, 2.4], 'Γ = λ₁a₁ + λ₂a₂')],
        [nudge3([0, 0, 0], p1, 'λ₁a₁')],
        [nudge3([0, 0, 0], p1, 'λ₁a₁'), nudge3(p1, g, 'λ₂a₂')],
      ];
    }
    const A = rows[0]!, l = lam[0]!;
    return [
      [ring3([0, 0, 0], 0.3)],
      [note3([-1.6, 2.2, 2.4], 'Γ = Aᵀλ')],
      [nudge3([0, 0, 0], [A[0]! * l || 0.001, 0, 0], `q₁: ${n(A[0]! * l)}`)],
      [{ k: 'path3', pts: [[A[0]! * l, 0, 0], [A[0]! * l, A[1]! * l, 0]], role: 'hint', width: 3 }, note3([A[0]! * l, A[1]! * l, -0.4], `q₂: ${n(A[1]! * l)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { rows, lam }) => { const g = qsGamma(rows, lam); return Math.hypot(p[0] + g[0], p[1] + g[1], p[2] + g[2]) < 0.25; }, hint: () => [note3(QS_NOTE, 'mind the sign of λ')] },
    { test: (p, { rows, lam }) => rows.length === 1 && lam[0] !== 1 && Math.hypot(p[0] - rows[0]![0]!, p[1] - rows[0]![1]!, p[2] - rows[0]![2]!) < 0.25, hint: () => [note3(QS_NOTE, 'scale the row by λ')] },
    { test: (p, { rows, lam }) => rows.length === 2 && rows.some((a, i) => Math.hypot(p[0] - a[0]! * lam[i]!, p[1] - a[1]! * lam[i]!, p[2] - a[2]! * lam[i]!) < 0.25), hint: () => [note3(QS_NOTE, 'add every row’s share')] },
  ],
}));

// ═════════════ 12. d'Alembert: constraints do no work ═════════════
// Two wheels, each rolling, locked and skidding, or spinning out on the spot. The contact force does work
// exactly where the contact point slides: P = f · v_contact, and a rolling contact point is still.
type WheelS = 'roll' | 'skid' | 'spin';
const RS_OPTS = ['left only', 'right only', 'both', 'neither'];
const RS_X = [-2.6, 2.6];
const rsAnswer = (L: WheelS, R: WheelS) => RS_OPTS[L !== 'roll' && R !== 'roll' ? 2 : L !== 'roll' ? 0 : R !== 'roll' ? 1 : 3]!;
/** One wheel at x: rolling (turns and moves), locked (moves, no turn) or spinning out (turns, stays put); friction f opposes the slip. */
const rsWheel = (x: number, s: WheelS): El2[] => [
  ...wheel(x, 1, 'given', s === 'skid' ? 90 : 60),
  ...(s !== 'skid' ? curl([x, 1], 1.3, 120, 30) : [txt([x - 1.35, 1.9], 'locked', 'given', 14)]),
  ...(s !== 'spin' ? [arr([x + 0.2, 1], [x + 1.4, 1], 'given', 'v')] : [txt([x, 2.7], 'v = 0', 'given', 15)]),
  s === 'spin' ? arr([x - 0.5, 0.12], [x + 0.5, 0.12], 'accent', 'f', 2.5) : arr([x + 0.5, 0.12], [x - 0.5, 0.12], 'accent', 'f', 2.5),
  txt([x, -0.9], s === 'roll' ? 'rolling' : s === 'skid' ? 'skidding' : 'spinning out', 'given', 17),
];
P.push(defineProbe<{ L: WheelS; R: WheelS; options: string[]; answer: number }, number>({
  id: 'constraints.dalembert-principle/roll-vs-skid', concept: 'constraints.dalembert-principle', pattern: 'pick-picture', prompt: 'Where does the ground’s contact force work?', difficulty: 2,
  generate: (r) => {
    const st = (): WheelS => (r() < 0.5 ? 'roll' : r.pick(['skid', 'spin'] as WheelS[])), L = st(), R = st(), o = r.shuffle([...RS_OPTS]);
    return { L, R, options: o, answer: o.indexOf(rsAnswer(L, R)) };
  },
  scene: ({ L, R }) => scene2([-5.4, -1.7, 5.4, 3.2], ...ground(-5.2, 5.2, 0), ...rsWheel(RS_X[0]!, L), ...rsWheel(RS_X[1]!, R),
    txt([-4.6, 2.8], 'left', 'fixed', 15), txt([4.6, 2.8], 'right', 'fixed', 15)),
  widget: ({ options }) => ({ k: 'choice', options: options.map((s) => textCard(s, 20)) }),
  truth: ({ answer }) => answer,
  reveal: ({ L, R }) => [L, R].map((s, k) => truthText([RS_X[k]!, -1.4], s === 'roll' ? 'no work' : 'does work', 18)),
  hints: ({ L, R }) => [
    RS_X.map((x) => ring([x, 0], 0.4)),
    [note([0, 2.8], 'P = f · v_c', 16)],
    [note([0, 2.1], 'rolling: contact still', 15)],
    // H4: each contact point's own velocity (zero when rolling; sliding forwards when locked, backwards when spinning)
    [L, R].map((s, k): El2 => (s === 'roll' ? mark([RS_X[k]!, 0], 'v_c = 0') : arr([RS_X[k]! - 0.6 * (s === 'skid' ? 1 : -1), -0.4], [RS_X[k]! + 0.6 * (s === 'skid' ? 1 : -1), -0.4], 'hint', 'v_c', 2.5))),
  ],
  misconceptions: [
    { test: (p, { L, R, options }) => (L === 'roll' && (options[p] === 'left only' || options[p] === 'both')) || (R === 'roll' && (options[p] === 'right only' || options[p] === 'both')), hint: () => [note([0, 1.4], 'a rolling contact is still')] },
    { test: (p, { L, R, options }) => (L !== 'roll' && (options[p] === 'right only' || options[p] === 'neither')) || (R !== 'roll' && (options[p] === 'left only' || options[p] === 'neither')), hint: () => [note([0, 1.4], 'a slipping contact slides')] },
  ],
}));

type Wk = 'ballroll' | 'wire' | 'slope' | 'pend' | 'rough' | 'skid' | 'brake';
const WK_OK: Wk[] = ['ballroll', 'wire', 'slope', 'pend'], WK_NO: Wk[] = ['rough', 'skid', 'brake'];
const WK_NAME: Record<Wk, string> = { ballroll: 'rolling ball', wire: 'smooth wire', slope: 'smooth slope', pend: 'rod pendulum', rough: 'rough sliding', skid: 'skidding tire', brake: 'brake pad' };
function wkCard(k: Wk): Scene2 {
  const V = [-2.2, -1.9, 2.2, 1.9] as const, lbl = txt([0, -1.6], WK_NAME[k], 'given', 15);
  switch (k) {
    case 'ballroll': return card(V, ...ground(-2, 2, -0.9), circ([-0.3, 0], 0.9, 'given', true), seg([-0.3, 0.9], [-0.3, -0.9], 'fixed', 1.2), seg([-1.2, 0], [0.6, 0], 'fixed', 1.2), arr([0.8, 0.2], [1.8, 0.2]), lbl);
    case 'pend': return card(V, seg([-0.8, 1.5], [0.8, 1.5], 'fixed', 3), seg([0, 1.5], [0.8, -0.3], 'given', 2.5), circ([0.8, -0.3], 0.28, 'given', true), lbl);
    case 'wire': return card(V, { k: 'param', f: (s) => [s, 0.35 * Math.sin(2 * s)], from: -1.9, to: 1.9, role: 'given', width: 2.5 }, circ([0.4, 0.35 * Math.sin(0.8)], 0.2, 'given', true), lbl);
    case 'slope': return card(V, poly([[-1.8, -1.2], [1.8, -1.2], [-1.8, 1.0]], 'fixed', true, 2, true), { k: 'body', pose: { t: Math.atan2(-2.2, 3.6), x: -0.3, y: 0.24 }, role: 'given', shape: rectPts(-0.35, 0, 0.35, 0.45) }, lbl);
    case 'rough': return card(V, ...ground(-2, 2, -0.9), rect(-0.7, -0.9, 0.7, 0.1), arr([0.8, -0.4], [1.8, -0.4], 'given'), arr([0.3, -1.05], [-0.7, -1.05], 'accent'), lbl);
    case 'skid': return card(V, ...ground(-2, 2, -1.1), circ([0, -0.2], 0.9, 'given', true), seg([0, -0.2], [0, 0.7], 'given', 1.5), arr([1.0, -0.2], [1.9, -0.2], 'given'), txt([0, 1.2], 'locked', 'given', 14), lbl);
    case 'brake': return card(V, circ([-0.4, 0.1], 1.0, 'given', true), ...curl([-0.4, 0.1], 1.25, 200, 110), rect(0.65, -0.4, 1.1, 0.6, 'accent'), lbl);
  }
}
P.push(defineProbe<{ kinds: Wk[] }, number[]>({
  id: 'constraints.dalembert-principle/pick-workless', concept: 'constraints.dalembert-principle', pattern: 'pick-picture', prompt: 'Pick every workless constraint force.', difficulty: 2,
  generate: (r) => { const a = r.int(1, 3); return { kinds: r.shuffle([...r.shuffle([...WK_OK]).slice(0, a), ...r.shuffle([...WK_NO]).slice(0, 4 - a)]) }; },
  scene: () => scene2([-5, -2.2, 5, 2.2], txt([0, 0.5], 'Γ · q̇ = 0 ?', 'given', 30)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(wkCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (WK_OK.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([0, -1.3], `${kinds.filter((k) => WK_OK.includes(k)).length} workless`, 20)],
  hints: () => [
    [note([-3.2, 1.7], 'rubbing loses energy', 15)],
    [note([3.2, 1.7], 'rolling contact: still', 15)],
    [note([-3.2, -1.7], 'smooth: force ⊥ motion', 15)],
    [note([3.2, -1.7], 'skids rub', 15)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => WK_NO.includes(kinds[i]!)), hint: () => [note([0, -2.0], 'sliding friction does work')] },
    { test: (p, { kinds }) => kinds.some((k, i) => WK_OK.includes(k) && !p.includes(i)), hint: () => [note([0, -2.0], 'smooth or rolling: no work')] },
  ],
}));

// ═════════════ 13. Lagrange equations with multipliers ═════════════
P.push(defineProbe<{ n: number; k: number }, number>({
  id: 'constraints.constrained-lagrange/unknowns', concept: 'constraints.constrained-lagrange', pattern: 'count', prompt: 'How many unknown functions must we solve for?', difficulty: 2,
  generate: (r) => { const N = r.int(2, 6); return { n: N, k: r.int(1, N - 1) }; },
  scene: ({ n: N, k }) => scene2([-5, -3.4, 5, 3.4],
    txt([-3.6, 2.9], 'q(t)', 'given', 18), ...cells(-3.85, 2.4, N, 1),
    txt([0.6, 2.9], 'A', 'given', 18), ...cells(0.6 - N * CELL / 2, 2.4, k, N),
    txt([0.6, 2.2 - k * CELL - 0.5], 'A q̇ = 0', 'given', 18),
    txt([3.6, -2.6], 'L(q, q̇) given', 'given', 16)),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ n: N, k }) => N + k,
  reveal: ({ n: N, k }) => [...cells(-2.6, 2.4, k, 1, 'truth'), truthText([-2.35, 2.9], 'λ(t)', 18), truthText([3.4, 1.0], `${N} + ${k} = ${N + k}`, 22)],
  hints: ({ n: N, k }) => [
    [box([0.6, 2.4 - k * CELL / 2], N * CELL + 0.4, k * CELL + 0.3)],
    [note([3.4, 1.6], 'one λ per row', 16)],
    [note([3.4, 0.6], `more than ${N}`, 16)],
    [...cells(-2.6, 2.4, k, 1, 'hint'), note([-2.35, 2.9], 'λ?', 16)],
  ],
  misconceptions: [
    { test: (p, { n: N }) => p === N, hint: () => [note([0, -1.6], 'λ(t) is unknown too')] },
    { test: (p, { n: N, k }) => p === N - k, hint: () => [note([0, -1.6], 'count unknowns, not freedoms')] },
  ],
}));

P.push(defineProbe<{ w: number; F: V2 }, number>({
  id: 'constraints.constrained-lagrange/push-harder', concept: 'constraints.constrained-lagrange', pattern: 'set-value', prompt: 'How hard must the wire push up?', difficulty: 2,
  generate: (r) => {
    let F: V2 = [1, -2];
    for (let t = 0; t < 30; t++) { F = [r.int(-3, 3), r.int(-3, 3)]; if (F[1] !== 0 && lenP(F) >= 1) break; }
    return { w: r.int(2, 4), F };
  },
  // every force at the same scale as the grid (1 unit = 1), so the wire's push can be read against mg and F
  scene: ({ w, F }) => scene2([-6, -4.2, 6, 7.8], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    seg([-6, 0], [6, 0], 'given', 4), circ([0, 0], 0.22, 'given', true),
    arr([0, 0], [0, -w], 'given'), txt([F[0] > 0 ? -1.3 : 1.3, -w / 2], `mg = ${w}`, 'given', 15), arr([0, 0], F, 'accent', 'F'),
    txt([-3.6, 7.3], 'wire: y = 0', 'given', 16), txt([3.6, 7.3], 'wire push ↑ ?', 'given', 16)),
  widget: () => ({ k: 'value', min: -4, max: 10, step: 1, start: -4, display: 'slider' }),
  truth: ({ w, F }) => w - F[1],
  // the reveal stacks the three vertical pushes head to tail beside the bead: up by N, down by mg, then F_y, back to 0
  reveal: ({ w, F }) => {
    const N = w - F[1], x0 = 2.4;
    return [
      N !== 0 ? truthArrow([N > 0 ? 0 : 0.3, 0], [N > 0 ? 0 : 0.3, N], n(N)) : truthPoint([0, 0], '0'),
      ...(N !== 0 ? [truthArrow([x0, 0], [x0, N], 'N')] : []),
      seg([x0, N], [x0 + 0.5, N], 'fixed', 1.2, true), arr([x0 + 0.5, N], [x0 + 0.5, N - w], 'given', 'mg', 2.5),
      seg([x0 + 0.5, N - w], [x0 + 1.0, N - w], 'fixed', 1.2, true), arr([x0 + 1.0, N - w], [x0 + 1.0, 0], 'accent', 'F_y', 2.5),
      truthText([x0 + 2.4, 0.4], 'sum = 0', 16),
      truthText([3.6, -3.6], N === 0 ? 'F_y holds weight' : `${w} − (${n(F[1])}) = ${n(N)}`, 18)];
  },
  hints: ({ F }) => [
    [ring(F, 0.4)],
    [note([3.6, 6.5], 'wire cancels up-down', 15)],
    [note([-3.6, 6.5], 'only F_y matters', 15)],
    [arr([F[0], 0], F, 'hint', `F_y = ${n(F[1])}`)],
  ],
  misconceptions: [
    { test: (p, { w }) => p === w, hint: () => [note([-3.6, -3.6], 'the push changes it too')] },
    { test: (p, { w, F }) => p === w + F[1], hint: () => [note([-3.6, -3.6], 'pushing down loads the wire')] },
  ],
}));

// ═════════════ 14. constrained M, C, N equations ═════════════
// Which term of M q̈ + C q̇ + N + Aᵀλ = F carries each force on a bead on a wire. Sliding friction ('rub') is not
// workless, so it is not part of Aᵀλ: it is added as a force, either inside N(q, q̇) or as part of F (both accepted).
type Term = 'grav' | 'push' | 'wire' | 'rub';
const TERMS = ['N(q, q̇)', 'F', 'Aᵀλ', 'M q̈'];
const TERM_OF: Record<Term, string> = { grav: 'N(q, q̇)', push: 'F', wire: 'Aᵀλ', rub: 'N(q, q̇)' };
const termArrows = (al: number): Record<Term, [V2, string]> => ({ grav: [[0, -1.7], 'weight'], push: [mulP(u2(al + 160), 1.6), 'hand'], wire: [mulP(u2(al + 90), 1.5), 'wire'], rub: [mulP(u2(al), 1.5), 'rub'] });
const termOk = (p: number, { which, options, answer }: { which: Term; options: string[]; answer: number }) => p === answer || (which === 'rub' && (options[p] === 'F' || options[p] === TERM_OF.rub));
P.push(defineProbe<{ which: Term; al: number; options: string[]; answer: number }, number>({
  id: 'constraints.constrained-manipulator-form/which-term', concept: 'constraints.constrained-manipulator-form', pattern: 'pick-picture', prompt: 'Which term is the violet force?', difficulty: 2,
  generate: (r) => {
    const which = r.pick(['grav', 'push', 'wire', 'rub'] as Term[]), o = r.shuffle([...TERMS]);
    let answer = o.indexOf(TERM_OF[which]);
    // for friction F is right too; keep the listed answer so that the next card is never the other right one
    if (which === 'rub' && o.indexOf('F') === (answer + 1) % o.length) answer = o.indexOf('F');
    return { which, al: r.pick([15, 25, -20, -30]), options: o, answer };
  },
  scene: ({ which, al }) => {
    const A = termArrows(al), shown = (Object.keys(A) as Term[]).filter((t) => t !== 'rub' || which === 'rub');
    return scene2([-5, -2.8, 5, 3.2], seg(mulP(u2(al), -4), mulP(u2(al), 4), 'given', 3), circ([0, 0], 0.22, 'given', true),
      ...shown.map((t) => arr([0, 0], A[t][0], t === which ? 'accent' : 'fixed', t === which ? `${A[t][1]} ?` : A[t][1], t === which ? 3.5 : 2.5)),
      // the rubbing case: the bead slides (v along the wire, drawn just below it) and friction points the other way
      ...(which === 'rub' ? [arr(mulP(u2(al - 90), 0.45), addP(mulP(u2(al - 90), 0.45), mulP(u2(al + 180), 1.3)), 'given', 'v', 2.5), txt([-3.4, -2.3], 'rough wire', 'given', 15)] : []),
      txt([0, 2.7], 'M q̈ + C q̇ + N + Aᵀλ = F', 'given', 22));
  },
  widget: ({ options }) => ({ k: 'choice', options: options.map((s) => textCard(s, 28)) }),
  truth: ({ answer }) => answer,
  judge: (p, i) => { const ok = termOk(p, i); return { ok, err: ok ? 0 : 1 }; },
  reveal: ({ which, al }) => {
    const at = addP(termArrows(al)[which][0], [0.9, -0.3]);
    if (which === 'rub') return [truthText(at, 'N or F', 22), truthText([0, 2.05], 'does work: not Aᵀλ', 16)];
    return [truthText(at, TERM_OF[which], 22), ...(which === 'grav' ? [truthText([0, 2.05], 'weight = −∂V/∂q', 16)] : [])];
  },
  hints: ({ which, al }) => [
    [box([0, 2.7], 7.6, 0.75)],
    [ring(termArrows(al)[which][0], 0.4)],
    [note([3.3, -2.3], which === 'grav' ? 'from a potential' : which === 'push' ? 'applied by you' : which === 'rub' ? 'not workless' : 'keeps A q̇ = 0', 16)],
    [note([which === 'rub' ? 3.3 : -3.3, which === 'rub' ? -1.7 : -2.3], which === 'grav' ? 'N holds ∂V/∂q' : which === 'push' ? 'right-hand side' : which === 'rub' ? 'add as a force' : 'along A’s rows', 16)],
  ],
  misconceptions: [
    { test: (p, { options }) => options[p] === 'M q̈', hint: () => [note([0, -1.6], 'M q̈ is not a force')] },
    { test: (p, { which, options }) => which === 'rub' && options[p] === 'Aᵀλ', hint: () => [note([0, -1.6], 'sliding friction does work')] },
  ],
}));

P.push(defineProbe<{ al: number; side: number; t: number }, V2>({
  id: 'constraints.constrained-manipulator-form/lambda-zero', concept: 'constraints.constrained-manipulator-form', pattern: 'place-point', prompt: 'With λ = 0, where is the bead?', difficulty: 3,
  generate: (r) => ({ al: r.pick([30, 45, 60]), side: r.sign(), t: r.pick([1, 1.5, 2]) }),
  scene: ({ al, side, t }) => {
    const P0: V2 = [-side * 1.5, 2], dv: V2 = [side * Math.cos(al * D), -Math.sin(al * D)], dist = t * t * Math.sin(al * D), Pc = addP(P0, mulP(dv, dist));
    return scene2([-5, -4.6, 5, 3.2], { k: 'grid', step: 1, role: 'fixed' },
      seg(addP(P0, mulP(dv, -1)), addP(P0, mulP(dv, 6)), 'given', 3), circ(P0, 0.2, 'given', true),
      circ(Pc, 0.2, 'fixed', true, true), txt(addP(Pc, [side * 0.9, 0.35]), 'λ on', 'fixed', 14),
      txt([side * 3.2, 2.7], `g = 2, t = ${t}`, 'accent', 17), txt([side * 3.2, 2.1], 'from rest', 'given', 15));
  },
  widget: ({ side }) => ({ k: 'point', start: [-side * 1.5, 2], snap: 0.25 }),
  truth: ({ side, t }) => [-side * 1.5, cl(2 - t * t)],
  tolerance: 0.3,
  reveal: ({ side, t }) => [seg([-side * 1.5, 2], [-side * 1.5, 2 - t * t], 'truth', 2, true), truthPoint([-side * 1.5, cl(2 - t * t)], 'λ = 0')],
  hints: ({ side, t }) => [
    [ring([-side * 1.5, 2], 0.4)],
    [nudge([-side * 2.6, 2], [-side * 2.6, 0.8], 'gravity only')],
    [seg([-side * 1.5, 2], [-side * 1.5, -4.4], 'hint', 2, true)],
    [note([side * 3.2, 1.4], `drop = ½·2·${t}²`, 15)],
  ],
  misconceptions: [
    { test: (p, { al, side, t }) => lenP(subP(p, addP([-side * 1.5, 2], mulP([side * Math.cos(al * D), -Math.sin(al * D)], t * t * Math.sin(al * D))))) < 0.35, hint: () => [note([0, -4.2], 'λ = 0: no wire at all')] },
    { test: (p, { al, side, t }) => lenP(subP(p, addP([-side * 1.5, 2], mulP([side * Math.cos(al * D), -Math.sin(al * D)], t * t)))) < 0.35, hint: () => [note([0, -4.2], 'it falls straight down')] },
  ],
}));

// ═════════════ 15. differentiated constraint A q̈ + Ȧ q̇ = 0 ═════════════
// (r, v) pairs with v ≠ r, so the arrow v²/r never ends exactly at the centre (lengths ½, 4/3, 4, 1, ⅓, 4½)
const RV: [number, number][] = [[2, 1], [3, 2], [1, 2], [4, 2], [3, 1], [2, 3]];
P.push(defineProbe<{ r: number; v: number; al: number; s: number }, V2>({
  id: 'constraints.acceleration-constraint/centripetal', concept: 'constraints.acceleration-constraint', pattern: 'place-vector', prompt: 'Draw the acceleration the circle demands.', difficulty: 2,
  generate: (r) => { const [R, v] = r.pick(RV); return { r: R, v, al: 45 * r.int(0, 7), s: r.sign() }; },
  scene: ({ r: R, v, al, s }) => {
    const P0 = mulP(u2(al), R), t = mulP(u2(al + 90), s);
    return scene2([-4.6, -4.6, 4.6, 4.6], { k: 'grid', step: 1, role: 'fixed', labels: 2 }, circ([0, 0], R), pt([0, 0], 'fixed', undefined, 4), circ(P0, 0.16, 'given', true),
      arr(P0, addP(P0, mulP(t, 0.6 + 0.3 * v)), 'accent', `v = ${v}`), txt([-3.3, 4.1], `r = ${R}, steady`, 'given', 17));
  },
  widget: ({ r: R, al, s }) => { const P0 = clP(mulP(u2(al), R)); return { k: 'vector', from: P0, start: clP(addP(P0, mulP(u2(al + 90), -s * 1.2))), snap: 0.25 }; },
  truth: ({ r: R, v, al }) => clP(mulP(u2(al), R - (v * v) / R)),
  tolerance: 0.3,
  reveal: ({ r: R, v, al }) => [truthArrow(mulP(u2(al), R), mulP(u2(al), R - (v * v) / R), `v²/r = ${n((v * v) / R)}`)],
  hints: ({ r: R, al }) => [
    [ring([0, 0], 0.35)],
    [nudge(mulP(u2(al), R + 0.9), mulP(u2(al), R + 0.2), 'inward')],
    [seg(mulP(u2(al), R + 0.6), mulP(u2(al), -4.2), 'hint', 1.5, true)],
    [note([3.0, -4.1], 'a = v²/r', 17)],
  ],
  misconceptions: [
    { test: (p, { r: R, al }) => dotP(subP(p, mulP(u2(al), R)), u2(al)) > 0.2, hint: () => [note([0, -3.4], 'the turn pulls inward')] },
    { test: (p, { r: R, v, al }) => v / R !== (v * v) / R && Math.abs(lenP(subP(p, mulP(u2(al), R))) - v / R) < 0.2, hint: () => [note([0, -3.4], 'a = v²/r, not v/r')] },
    { test: (p, { r: R, al }) => Math.abs(dotP(subP(p, mulP(u2(al), R)), u2(al))) < 0.2, hint: () => [note([0, -3.4], 'steady speed: none along v')] },
  ],
}));

P.push(defineProbe<{ r: number; v: number; al: number }, number>({
  id: 'constraints.acceleration-constraint/sign-value', concept: 'constraints.acceleration-constraint', pattern: 'place-point', prompt: 'Place xẍ + yÿ on the line.', difficulty: 3,
  generate: (r) => ({ r: r.int(1, 3), v: r.int(1, 3), al: 30 * r.int(0, 11) }),
  scene: ({ r: R, v, al }) => {
    const c: V2 = [0, 4.4], b = addP(c, mulP(u2(al), 1.8));
    return scene2([-10.8, -2.2, 10.8, 7.4], { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' },
      circ(c, 1.8), pt(c, 'fixed', undefined, 3), circ(b, 0.15, 'given', true), arr(b, addP(b, mulP(u2(al + 90), 1.1)), 'accent', `speed ${v}`),
      txt([-6.5, 5.6], `x² + y² = ${R * R}`, 'given', 20), txt([-6.5, 4.4], 'x ẋ + y ẏ = 0', 'given', 18), txt([6.5, 4.6], 'x ẍ + y ÿ = ?', 'accent', 22));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'numberline' }),
  truth: ({ v }) => -v * v,
  // the reveal draws why it is negative: q points out from the centre, q̈ points back in, so q · q̈ < 0
  reveal: ({ v, al }) => {
    const c: V2 = [0, 4.4], b = addP(c, mulP(u2(al), 1.8));
    return [truthPoint([-v * v, 0], n(-v * v)), truthText([6.5, 2.4], `−(ẋ² + ẏ²) = ${n(-v * v)}`, 18),
      truthArrow(c, b, 'q'), arr(b, addP(b, mulP(u2(al), -1.0)), 'truth', 'q̈', 2.5), truthText([6.5, 1.6], 'q · q̈ = −v²', 16)];
  },
  hints: ({ v }) => [
    [box([-6.5, 4.4], 4.4, 0.8)],
    [nudge([0, 1.3], [-3, 1.3], 'negative')],
    // an off-centre bracket around −v²
    [bracket(Math.max(-10, -v * v - 3), Math.min(0, -v * v + 2))],
    [note([6.5, 3.2], 'd/dt: + ẋ² + ẏ² = 0', 16)],
  ],
  misconceptions: [
    { test: (p, { v }) => p === v * v, hint: () => [note([0, 6.9], 'inward: the sign is minus')] },
    { test: (p, { r: R, v }) => R !== 1 && Math.abs(p + (v * v) / R) < 0.5, hint: () => [note([0, 6.9], 'no r here: just speed²')] },
    { test: (p, { v }) => v !== 1 && p === -v, hint: () => [note([0, 6.9], 'square the speed')] },
  ],
}));

// A bead on y = x², driven along x. Differentiating the constraint twice: ẏ = 2x ẋ, then ÿ = 2ẋ² + 2x ẍ, so the
// curve demands an upward ÿ even when ẍ = 0. Draw q̈ = (ẍ, ÿ) on its own grid.
const PB_O: V2 = [-3.4, -1.6], PB_A: V2 = [2.9, 0];
const pbTruth = ({ x0, u, a }: { x0: number; u: number; a: number }): V2 => [a, 2 * u * u + 2 * x0 * a];
P.push(defineProbe<{ x0: number; u: number; a: number }, V2>({
  id: 'constraints.acceleration-constraint/parabola-bead', concept: 'constraints.acceleration-constraint', pattern: 'place-vector', prompt: 'Draw the acceleration the parabola demands.', difficulty: 3,
  generate: (r) => {
    let c = { x0: 1, u: 1, a: 0 };
    for (let k = 0; k < 40; k++) {
      c = { x0: r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), u: r.sign() * r.pick([0.5, 1]), a: r.pick([-1, 0, 1]) };
      const t = pbTruth(c);
      if (t[1] >= -2 && t[1] <= 4) break;
    }
    return c;
  },
  scene: ({ x0, u, a }) => {
    const b = addP(PB_O, [x0, x0 * x0]), tg = mulP(unitP([1, 2 * x0]), Math.sign(u));
    return scene2([-6.2, -3, 6.2, 5],
      seg([PB_O[0] - 2, PB_O[1]], [PB_O[0] + 2, PB_O[1]], 'fixed', 1), seg([PB_O[0], PB_O[1] - 0.4], [PB_O[0], PB_O[1] + 3.2], 'fixed', 1),
      { k: 'param', f: (s) => addP(PB_O, [s, s * s]), from: -1.75, to: 1.75, role: 'given', width: 3 }, circ(b, 0.17, 'given', true),
      arr(addP(b, mulP(tg, 0.25)), addP(b, mulP(tg, 1.1)), 'accent', 'v', 2.5),
      txt([-3.4, 4.3], 'y = x²', 'given', 20), txt([-3.4, 3.6], `x = ${n(x0)}`, 'given', 17), txt([-3.4, 2.95], `ẋ = ${n(u)}, ẍ = ${n(a)}`, 'accent', 17),
      ...miniGrid(PB_A[0] - 2.5, -2.5, PB_A[0] + 2.5, 4.5), arr([PB_A[0] - 2.5, 0], [PB_A[0] + 2.8, 0], 'fixed', undefined, 1.5), arr([PB_A[0], -2.5], [PB_A[0], 4.8], 'fixed', undefined, 1.5),
      ...[-2, -1, 1, 2].map((k) => txt([PB_A[0] + k, -0.35], String(k).replace('-', '−'), 'fixed', 12)), ...[-2, -1, 1, 2, 3, 4].map((k) => txt([PB_A[0] - 0.35, k], String(k).replace('-', '−'), 'fixed', 12)),
      txt([PB_A[0] + 3.1, 0.3], 'ẍ', 'given', 17), txt([PB_A[0] + 0.4, 4.75], 'ÿ', 'given', 17));
  },
  widget: () => ({ k: 'vector', from: PB_A, start: addP(PB_A, [-1.5, -1.5]), snap: 0.5 }),
  truth: (i) => addP(PB_A, pbTruth(i)),
  tolerance: 0.3,
  reveal: (i) => {
    const t = pbTruth(i), b = addP(PB_O, [i.x0, i.x0 * i.x0]);
    return [lenP(t) > 0.1 ? truthArrow(PB_A, addP(PB_A, t), 'q̈') : truthPoint(PB_A, 'q̈ = 0'), arr(b, addP(b, mulP(t, 0.4)), 'truth', undefined, 2.5),
      truthText([-3.4, -2.5], `ÿ = 2ẋ² + 2x ẍ = ${n(t[1])}`, 16)];
  },
  hints: ({ x0, u, a }) => [
    [box([-3.4, 4.3], 2.0, 0.7)],
    [note([-3.4, 2.3], 'ẏ = 2x ẋ', 16)],
    [a !== 0 ? arr(PB_A, addP(PB_A, [a, 0]), 'hint', 'ẍ', 2.5) : mark(PB_A, 'ẍ = 0'), note([-3.4, 1.7], 'd/dt: product rule', 15)],
    [note([-3.4, -2.5], `ÿ = 2·(${n(u)})² + 2·(${n(x0)})·(${n(a)})`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => lenP(subP(p, addP(PB_A, [i.a, 2 * i.x0 * i.a]))) < 0.3, hint: () => [note([2.9, 4.6], 'ẋ changes ẏ too: 2ẋ²')] },
    { test: (p, i) => i.a === 0 && lenP(subP(p, PB_A)) < 0.3, hint: () => [note([2.9, 4.6], 'ẍ = 0, yet ÿ ≠ 0')] },
    { test: (p, i) => Math.abs(p[0] - PB_A[0] - i.a) > 0.3, hint: () => [note([2.9, 4.6], 'ẍ is given: read it')] },
  ],
}));

// ═════════════ 16. solving for the multipliers ═════════════
const AROWS: V2[] = [[0, 1], [1, 0], [0, 2], [2, 0], [1, 1], [1, -1]];
/** Shrink a vector from the origin so its tip stays inside |x| ≤ hx, |y| ≤ hy (live arrows for far slider values). */
const clampV = (p: V2, hx = 4.7, hy = 3.3): V2 => { const k = Math.min(1, hx / (Math.abs(p[0]) || 1e-9), hy / (Math.abs(p[1]) || 1e-9)); return [p[0] * k, p[1] * k]; };
// With M = m·I the multiplier makes Aᵀλ exactly the part of the total force (F, or F − N with gravity) along the row a:
// what is left, F − N − Aᵀλ, lies along the wire. The live arrow shows Aᵀλ and the dashed rest for the slider's λ.
type BL = { a: V2; m: number; F: V2; grav: boolean };
const blTot = ({ m, F, grav }: BL): V2 => (grav ? [F[0], F[1] - m] : F);
const blLam = (i: BL) => dotP(i.a, blTot(i)) / dotP(i.a, i.a);
P.push(defineProbe<BL, number>({
  id: 'constraints.multiplier-formula/bead-lambda', concept: 'constraints.multiplier-formula', pattern: 'set-value', prompt: 'How big is the multiplier λ?', difficulty: 3,
  generate: (r) => {
    const grav = r() < 0.4, m = r.int(1, 3);
    let c: BL = { a: [0, 1], m, F: [1, 2], grav };
    for (let t = 0; t < 80; t++) {
      c = { a: r.pick(grav ? AROWS.filter((x) => x[1] !== 0) : AROWS), m, F: [r.int(-3, 3), r.int(-3, 3)], grav };
      const lam = blLam(c), tot = blTot(c);
      if (lam !== 0 && Math.abs(lam) <= 5.5 && Number.isInteger(lam * 2) && Math.abs(tot[1]) <= 3.2 && (!grav || lenP(c.F) > 0)) break;
    }
    return c;
  },
  scene: (i) => {
    const { a, m, F, grav } = i, d = allowedDir(a);
    return scene2([-7, -3.6, 7, 3.6], { k: 'grid', step: 1, role: 'fixed' }, seg(mulP(d, -7), mulP(d, 7), 'given', 3), circ([0, 0], 0.2, 'given', true),
      arr([0, 0], a, 'accent', 'Aᵀ', 2), lenP(F) > 0 && arr([0, 0], F, 'accent', 'F'), grav && arr([0, 0], [0, -m], 'given', 'mg', 2.5),
      txt([-5.4, 3.15], `A = [${n(a[0])}, ${n(a[1])}]`, 'given', 18), txt([-5.4, 2.5], `M = ${m}·I`, 'given', 18),
      txt([5.4, 3.15], grav ? 'N = (0, mg)' : 'C = N = 0', 'given', 15), txt([5.4, 2.5], grav ? 'g = 1, C = 0' : 'Ȧ q̇ = 0', 'given', 15),
      txt([-4.6, -3.15], grav ? 'λ = (AM⁻¹Aᵀ)⁻¹AM⁻¹(F − N)' : 'λ = (AM⁻¹Aᵀ)⁻¹AM⁻¹F', 'given', 17));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: -6, display: 'slider' }),
  truth: (i) => cl(blLam(i)),
  live: (i, p) => { const tip = clampV(mulP(i.a, p), 6.7); return [arr([0, 0], tip, 'pred', 'Aᵀλ', 2.5), seg(tip, blTot(i), 'pred', 1.5, true)]; },
  reveal: (i) => {
    const lam = blLam(i), foot = mulP(i.a, lam), tot = blTot(i);
    return [truthArrow([0, 0], clP(foot), 'Aᵀλ'), seg(foot, tot, 'truth', 2, true), rightMark(foot, mulP(foot, -1), subP(tot, foot), 0.25, 'truth'), truthText([5.4, -2.4], `λ = ${n(cl(lam))}`, 20)];
  },
  hints: (i) => {
    const tot = blTot(i), foot = mulP(i.a, blLam(i));
    return [
      [box([-4.6, -3.15], i.grav ? 5.4 : 4.2, 0.7)],
      [note([-5.4, 1.85], 'M⁻¹ cancels', 15), ...(i.grav ? [arr([0, 0], tot, 'hint', 'F − N', 2.5)] : [])],
      [seg(tot, foot, 'hint', 2, true), rightMark(foot, mulP(foot, -1), subP(tot, foot), 0.25)],
      [note([5.4, 1.85], `A ${i.grav ? '(F − N)' : 'F'} = ${n(dotP(i.a, tot))}`, 16), note([5.4, 1.25], `A Aᵀ = ${n(dotP(i.a, i.a))}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.m !== 1 && Math.abs(p - blLam(i) / i.m) < 0.26, hint: () => [note([0, -2.4], 'M⁻¹ appears twice: cancels')] },
    { test: (p, i) => dotP(i.a, i.a) !== 1 && Math.abs(p - dotP(i.a, blTot(i))) < 0.26, hint: () => [note([0, -2.4], 'divide by A Aᵀ')] },
    { test: (p, i) => Math.abs(p + blLam(i)) < 0.26, hint: () => [note([0, -2.4], 'Aᵀλ matches F’s part')] },
    { test: (p, i) => i.grav && Math.abs(p - dotP(i.a, [i.F[0], i.F[1] + i.m]) / dotP(i.a, i.a)) < 0.26, hint: () => [note([0, -2.4], 'N enters with a minus')] },
    { test: (p, i) => i.grav && Math.abs(p - dotP(i.a, i.F) / dotP(i.a, i.a)) < 0.26, hint: () => [note([0, -2.4], 'gravity counts too')] },
  ],
}));

// A bead on a circular wire: A = [x, y] changes as the bead moves, so Ȧq̇ = ẋ² + ẏ² = v² enters the multiplier.
// λ = (AM⁻¹Aᵀ)⁻¹(AM⁻¹F + Ȧq̇) = (A·F + m v²)/l². The bead sits on an axis so every number is exact.
type CW = { l: number; m: number; b: V2; s: number; v: number; F: V2 };
const CW_SC = 0.5; // drawn length per unit of λ
const cwLam = ({ l, m, b, v, F }: CW) => (dotP(b, F) + m * v * v) / (l * l);
P.push(defineProbe<CW, number>({
  id: 'constraints.multiplier-formula/curved-wire-lambda', concept: 'constraints.multiplier-formula', pattern: 'set-value', prompt: 'How big is the multiplier λ?', difficulty: 3,
  generate: (r) => {
    let c: CW = { l: 1, m: 1, b: [1, 0], s: 1, v: 1, F: [1, 0] };
    for (let t = 0; t < 120; t++) {
      const l = r.pick([1, 2]), m = r.pick([1, 2]), b = mulP(r.pick([[1, 0], [-1, 0], [0, 1], [0, -1]] as V2[]), l);
      c = { l, m, b, s: r.sign(), v: r.pick([0, 1, 1, 2, 2, 2]), F: [r.int(-3, 3), r.int(-3, 3)] };
      c.b = b;
      const lam = cwLam(c);
      if (lam !== 0 && Math.abs(lam) <= 5.5 && Number.isInteger(lam * 2) && lenP(c.F) > 0 && (c.v === 0 || Math.abs(dotP(b, c.F) / (l * l) - lam) >= 0.5)) break;
    }
    return c;
  },
  scene: ({ l, m, b, s, v, F }) => {
    const t = mulP(perpP(unitP(b)), s);
    return scene2([-5.5, -4, 5.5, 4], { k: 'grid', step: 1, role: 'fixed' }, circ([0, 0], l, 'given'), pt([0, 0], 'fixed', undefined, 4), circ(b, 0.18, 'given', true),
      arr(b, addP(b, F), 'accent', 'F'), v > 0 ? arr(addP(b, mulP(t, 0.25)), addP(b, mulP(t, 0.6 + 0.4 * v)), 'given', `v = ${v}`, 2.5) : txt(addP(b, mulP(unitP(b), -0.55)), 'v = 0', 'given', 14),
      txt([-3.6, 3.55], `x² + y² = ${l * l}`, 'given', 17), txt([-3.6, 2.95], 'A = [x, y]', 'given', 17), txt([3.7, 3.55], `M = ${m}·I`, 'given', 17), txt([3.7, 2.95], 'C = N = 0', 'given', 15),
      txt([0, -3.55], 'λ = (AM⁻¹Aᵀ)⁻¹(AM⁻¹F + Ȧq̇)', 'given', 17));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: -6, display: 'slider' }),
  truth: (i) => cl(cwLam(i)),
  // the wire's push on the bead is −Aᵀλ: inward when λ > 0
  live: ({ b }, p) => (Math.abs(p) < 0.01 ? [] : [arr(b, addP(b, mulP(unitP(b), -Math.sign(p) * Math.min(p < 0 ? 1.6 : 2.8, Math.abs(p) * CW_SC))), 'pred', '−Aᵀλ', 2.5)]),
  reveal: (i) => {
    // the wire's push −Aᵀλ, drawn inward at the live arrow's scale, split into the F part and the speed part
    const { l, m, b, v, F } = i, fp = dotP(b, F) / (l * l), sp = (m * v * v) / (l * l), u = mulP(unitP(b), -1), sc = CW_SC;
    const e1 = addP(b, mulP(u, fp * sc)), e2 = addP(e1, mulP(u, sp * sc));
    return [fp !== 0 && truthArrow(b, e1, 'F part'), sp !== 0 && truthArrow(e1, e2, 'speed part'), truthText([3.6, -2.9], `λ = ${n(cl(cwLam(i)))}`, 20),
      truthText([-3.6, -2.9], `(${n(dotP(b, F))} + ${n(m * v * v)})/${l * l}`, 17)].filter(Boolean) as El2[];
  },
  hints: ({ l, m, b, v, F }) => [
    [box([0, -3.55], 6.0, 0.7), note([3.7, 2.3], 'Ȧq̇ = ẋ² + ẏ²', 15)],
    [note([3.7, 1.7], `AM⁻¹Aᵀ = ${l * l}/${m}`, 15)],
    [note([-3.6, 2.3], `A·F = ${n(dotP(b, F))}`, 15)],
    [note([-3.6, 1.7], `Ȧq̇ = v² = ${v * v}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.v > 0 && Math.abs(p - dotP(i.b, i.F) / (i.l * i.l)) < 0.26, hint: () => [note([0, 2.3], 'curving adds Ȧq̇')] },
    { test: (p, i) => i.l !== 1 && Math.abs(p - (dotP(i.b, i.F) + i.m * i.v * i.v)) < 0.26, hint: () => [note([0, 2.3], 'divide by AM⁻¹Aᵀ')] },
    { test: (p, i) => i.m !== 1 && i.v > 0 && Math.abs(p - (dotP(i.b, i.F) + i.v * i.v) / (i.l * i.l)) < 0.26, hint: () => [note([0, 2.3], 'the m in l²/m multiplies v²')] },
    { test: (p, i) => Math.abs(p + cwLam(i)) < 0.26, hint: () => [note([0, 2.3], 'mind the sign of λ')] },
  ],
}));

/** A number in a product, negative ones in brackets. */
const pn = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
// det(A M⁻¹ Aᵀ) = (a₁ × a₂)² / (m₁ m₂): the squared area of the rows' parallelogram, shrunk by the masses. Parallel rows
// (area 0) make it singular. The cross product is chosen first so 0 is only one answer among six.
P.push(defineProbe<{ a1: V2; a2: V2; m1: number; m2: number }, number>({
  id: 'constraints.multiplier-formula/dependent-rows', concept: 'constraints.multiplier-formula', pattern: 'set-value', prompt: 'How big is det(A M⁻¹ Aᵀ)?', difficulty: 3,
  generate: (r) => {
    const c = r.pick([0, 1, 2, 3, 4, 5]), m1 = r.pick([1, 1, 2]), m2 = r.pick([1, 2]);
    let a1: V2 = [1, 1], a2: V2 = [2, 2];
    for (let t = 0; t < 400; t++) {
      const p: V2 = [r.int(-2, 2), r.int(-2, 2)], q: V2 = [r.int(-2, 2), r.int(-2, 2)];
      if (lenP(p) === 0 || lenP(q) === 0 || Math.abs(p[0] * q[1] - p[1] * q[0]) !== c || (c === 0 && p[0] === q[0] && p[1] === q[1])) continue;
      a1 = p; a2 = q; break;
    }
    return { a1, a2, m1, m2 };
  },
  scene: ({ a1, a2, m1, m2 }) => scene2([-4.6, -4, 4.6, 4], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    arr([0, 0], a1, 'accent', 'a₁'), arr([0, 0], a2, 'accent', 'a₂'),
    txt([-3.2, 3.5], 'A = [a₁; a₂]', 'given', 18), txt([3.0, 3.5], m1 === 1 && m2 === 1 ? 'M = I' : `M = diag(${m1}, ${m2})`, 'given', 17)),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 0.25, start: 30, display: 'slider' }),
  truth: ({ a1, a2, m1, m2 }) => cl((a1[0] * a2[1] - a1[1] * a2[0]) ** 2 / (m1 * m2)),
  reveal: ({ a1, a2, m1, m2 }) => {
    const c = a1[0] * a2[1] - a1[1] * a2[0], d = cl(c ** 2 / (m1 * m2));
    if (c === 0) { const u = unitP(lenP(a1) >= lenP(a2) ? a1 : a2); return [seg(mulP(u, -3.6), mulP(u, 3.6), 'truth', 3), truthText([0, -3.5], 'area 0: det = 0', 20)]; }
    return [poly([[0, 0], a1, addP(a1, a2), a2], 'truth', true, 1.5, true), truthText([0, -3.5], m1 * m2 === 1 ? `det = ${c * c}` : `det = ${c * c}/${m1 * m2} = ${n(d)}`, 20)];
  },
  hints: ({ a1, a2, m1, m2 }) => [
    [ring(a1, 0.35), ring(a2, 0.35)],
    [note([3.0, -3.5], m1 * m2 === 1 ? 'det = area²' : 'det = area²/(m₁m₂)', 17)],
    [poly([[0, 0], a1, addP(a1, a2), a2], 'hint', true, 1.5, true)],
    [note([-3.0, -3.5], `area = |${pn(a1[0])}·${pn(a2[1])} − ${pn(a1[1])}·${pn(a2[0])}|`, 15)],
  ],
  misconceptions: [
    { test: (p, { a1, a2 }) => { const c = Math.abs(a1[0] * a2[1] - a1[1] * a2[0]); return c > 1 && p === c; }, hint: () => [note([0, 2.8], 'square the area')] },
    { test: (p, { a1, a2, m1, m2 }) => { const c = a1[0] * a2[1] - a1[1] * a2[0]; return m1 * m2 !== 1 && c !== 0 && p === c * c; }, hint: () => [note([0, 2.8], 'M⁻¹ divides it')] },
    { test: (p, { a1, a2 }) => a1[0] * a2[1] - a1[1] * a2[0] === 0 && p > 0, hint: () => [note([0, 2.8], 'parallel rows: zero area')] },
  ],
}));

// ═════════════ 17. pendulum in x, y with a multiplier ═════════════
P.push(defineProbe<{ phi: number }, V2>({
  id: 'constraints.pendulum-cartesian/row-direction', concept: 'constraints.pendulum-cartesian', pattern: 'place-vector', prompt: 'Draw the row A = [x, y].', difficulty: 2,
  generate: (r) => ({ phi: r.pick([-120, -90, -60, -30, 30, 60, 90, 120]) }),
  scene: ({ phi }) => {
    const b = mulP(u2(phi - 90), 2);
    return scene2([-5, -4.6, 5, 3.4], { k: 'grid', step: 1, role: 'fixed', labels: 2 }, rect(-0.5, 0, 0.5, 0.2, 'fixed'), seg([0, 0], b, 'given', 3), circ(b, 0.22, 'given', true),
      txt([-3.2, 2.9], 'x² + y² = 4', 'given', 18), txt([3.2, 2.9], 'A = [x, y]', 'given', 18));
  },
  widget: ({ phi }) => { const b = clP(mulP(u2(phi - 90), 2)); return { k: 'vector', from: b, start: clP(addP(b, mulP(u2(phi), 1.2))), snap: 0.25 }; },
  truth: ({ phi }) => clP(mulP(u2(phi - 90), 4)),
  tolerance: 0.3,
  // below or level with the pivot the rod always pulls; above it, a slow bob is pushed out, so only the line is certain
  reveal: ({ phi }) => {
    const b = mulP(u2(phi - 90), 2);
    return [truthArrow(b, mulP(b, 2), 'A'), ...(Math.abs(phi) <= 90 ? [truthArrow(b, mulP(b, 0.45), 'rod force')]
      : [truthArrow(mulP(b, 0.75), mulP(b, 0.45)), truthArrow(mulP(b, 0.75), mulP(b, 0.95)), truthText(addP(mulP(b, 0.6), mulP(perpP(unitP(b)), 0.7)), 'pull or push', 14)])];
  },
  hints: ({ phi }) => {
    const b = mulP(u2(phi - 90), 2);
    return [
      [ring(mulP(b, 0.5), 0.45)],
      [nudge(addP(b, mulP(u2(phi), 0.5)), addP(addP(b, mulP(u2(phi), 0.5)), mulP(unitP(b), 0.9)), 'away from pivot')],
      [seg([0, 0], [b[0], 0], 'hint', 3), seg([b[0], 0], b, 'hint', 3)],
      [note([0, -4.1], `(x, y) = (${n(cl(b[0]))}, ${n(cl(b[1]))})`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { phi }) => { const b = mulP(u2(phi - 90), 2); return dotP(subP(p, b), b) < -1; }, hint: () => [note([0, 3.0], 'A = +(x, y): outward')] },
    { test: (p, { phi }) => { const b = mulP(u2(phi - 90), 2); return Math.abs(dotP(unitP(subP(p, b)), unitP(b))) < 0.3; }, hint: () => [note([0, 3.0], 'A is ⊥ to the motion')] },
  ],
}));

type PendM = 'planar' | 'spherical' | 'double';
const PEND: Record<PendM, { u: number; f: number; coords: number; un: string }> = {
  planar: { u: 3, f: 1, coords: 2, un: 'x, y, λ' }, spherical: { u: 4, f: 2, coords: 3, un: 'x, y, z, λ' }, double: { u: 6, f: 2, coords: 4, un: 'x₁…y₂, λ₁, λ₂' },
};
const pendPic = (k: PendM): El2[] => {
  const pv: V2 = [-4, 3.6];
  switch (k) {
    case 'planar': return [seg([-4.8, 3.6], [-3.2, 3.6], 'fixed', 4), seg(pv, [-3, 1.3], 'given', 3), circ([-3, 1.3], 0.22, 'given', true), txt([-2.4, 0.7], '(x, y)', 'accent', 16)];
    case 'spherical': return [seg([-4.8, 3.6], [-3.2, 3.6], 'fixed', 4), { k: 'param', f: (s) => [-4 + 1.2 * Math.cos(s), 1.2 + 0.35 * Math.sin(s)], from: 0, to: 2 * PI, role: 'fixed', dash: true, width: 1.5 }, seg(pv, [-2.9, 1.0], 'given', 3), circ([-2.9, 1.0], 0.22, 'given', true), txt([-2.3, 0.4], '(x, y, z)', 'accent', 16)];
    case 'double': return [seg([-4.8, 3.6], [-3.2, 3.6], 'fixed', 4), seg(pv, [-3.2, 2.0], 'given', 3), circ([-3.2, 2.0], 0.2, 'given', true), seg([-3.2, 2.0], [-4.2, 0.6], 'given', 3), circ([-4.2, 0.6], 0.2, 'given', true),
      txt([-2.3, 2.2], '(x₁, y₁)', 'accent', 15), txt([-4.4, 0.0], '(x₂, y₂)', 'accent', 15)];
  }
};
P.push(defineProbe<{ k: PendM }, V2>({
  id: 'constraints.pendulum-cartesian/count', concept: 'constraints.pendulum-cartesian', pattern: 'place-point', prompt: 'Plot (unknowns, freedoms) for this model.', difficulty: 2,
  generate: (r) => ({ k: r.pick(['planar', 'spherical', 'double'] as PendM[]) }),
  scene: ({ k }) => scene2([-6, -1.4, 8, 4.6],
    ...pendPic(k), txt([-4, 4.25], 'Cartesian model', 'given', 16),
    ...miniGrid(0, 0, 7, 4), arr([0, 0], [7.4, 0], 'fixed', undefined, 1.5), arr([0, 0], [0, 4.4], 'fixed', undefined, 1.5),
    ...[1, 2, 3, 4, 5, 6, 7].map((x) => txt([x, -0.35], String(x), 'fixed', 13)), ...[1, 2, 3, 4].map((y) => txt([-0.3, y], String(y), 'fixed', 13)),
    txt([3.5, -0.95], 'unknown functions', 'given', 15), txt([1.2, 4.35], 'freedoms', 'given', 15)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 1 }),
  truth: ({ k }) => [PEND[k].u, PEND[k].f],
  tolerance: 0.3,
  live: (_, p) => [seg([p[0], 0], p, 'pred', 1.2, true), seg([0, p[1]], p, 'pred', 1.2, true)],
  reveal: ({ k }) => [truthPoint([PEND[k].u, PEND[k].f], `(${PEND[k].u}, ${PEND[k].f})`), truthText([-3.4, -0.9], PEND[k].un, 16)],
  hints: ({ k }) => [
    k === 'double' ? [ring([-3.6, 2.8], 0.5), ring([-3.7, 1.3], 0.5)] : [ring([-3.5, 2.4], 0.55)],
    [note([5.2, 3.5], 'one λ per rod', 15)],
    [seg([0, PEND[k].f], [7, PEND[k].f], 'hint', 2, true)],
    [note([-3.4, -0.9], PEND[k].un, 15)],
  ],
  misconceptions: [
    { test: (p, { k }) => Math.abs(p[0] - PEND[k].coords) < 0.3 && Math.abs(p[1] - PEND[k].f) < 0.3, hint: () => [note([3.5, 2.6], 'λ is unknown too')] },
    { test: (p, { k }) => Math.abs(p[1] - PEND[k].coords) < 0.3 || (Math.abs(p[1] - p[0]) < 0.3 && p[0] > 0.5), hint: () => [note([3.5, 2.6], 'rods remove freedoms')] },
  ],
}));

// The assembled model m q̈ + (0, mg) + (x, y)λ = 0 with λ = m(v² − g y)/l² (y up, m = g = 1) predicts the bob's
// acceleration: gravity plus the rod's pull −λ(x, y). That is g sin φ along the swing plus v²/l towards the pivot.
type BA = { l: number; phi: number; v: number; s: number };
const baBob = ({ l, phi }: BA): V2 => clP([l * Math.sin(phi * D), -l * Math.cos(phi * D)]);
const baLam = (i: BA) => (i.v * i.v - baBob(i)[1]) / (i.l * i.l);
const baAcc = (i: BA): V2 => { const b = baBob(i), lam = baLam(i); return clP([-lam * b[0], -1 - lam * b[1]]); };
P.push(defineProbe<BA, V2>({
  id: 'constraints.pendulum-cartesian/bob-acceleration', concept: 'constraints.pendulum-cartesian', pattern: 'place-vector', prompt: 'Draw the bob’s acceleration q̈.', difficulty: 3,
  generate: (r) => {
    const phi = r.pick([-30, 30, -60, 60, -90, 90, 180]);
    // v²/l ≤ 2 keeps every arrow inside a stage drawn large
    const l = r.pick([1, 2]), vs = l === 1 ? [0, 1] : [0, 1, 2];
    return { l, phi, v: phi === 180 ? r.pick(vs.slice(1)) : r.pick(vs), s: r.sign() };
  },
  scene: (i) => {
    const b = baBob(i), t = mulP(u2(i.phi), i.s), u = unitP(b);
    return scene2([-5, -3.3, 5, 3.3], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
      rect(-0.45, 0, 0.45, 0.18, 'fixed'), seg([0, 0], b, 'given', 3), circ(b, 0.2, 'given', true),
      i.v > 0 ? arr(addP(b, mulP(t, 0.3)), addP(b, mulP(t, 0.7 + 0.35 * i.v)), 'accent', `v = ${i.v}`, 2.5) : txt(addP(b, mulP(u, 0.6)), 'v = 0', 'accent', 15),
      txt(addP(mulP(b, 0.5), mulP(perpP(u), -0.45)), `l = ${i.l}`, 'given', 15),
      txt([-3.4, 2.95], 'm q̈ + (0, mg) + (x, y)λ = 0', 'given', 16), txt([3.6, 2.95], 'm = 1, g = 1', 'given', 15),
      txt([-3.4, -2.95], 'λ = (v² − g y)/l²', 'given', 16));
  },
  // starts pointing straight out along the rod: never the answer (q̈ never points away from the pivot)
  widget: (i) => { const b = baBob(i); return { k: 'vector', from: b, start: clP(addP(b, mulP(unitP(b), 1.25))), snap: 0.25 }; },
  truth: (i) => clP(addP(baBob(i), baAcc(i))),
  tolerance: 0.3,
  reveal: (i) => {
    const b = baBob(i), g = addP(b, [0, -1]), tip = addP(b, baAcc(i)), lam = baLam(i);
    return [arr(b, g, 'truth', 'g', 2), Math.abs(lam) > 1e-6 && arr(g, tip, 'truth', 'rod', 2), truthArrow(b, tip, 'q̈'), truthText([3.6, -2.95], `λ = ${n(cl(lam))}`, 17)].filter(Boolean) as El2[];
  },
  hints: (i) => {
    const b = baBob(i), lam = baLam(i), g = addP(b, [0, -1]), rod = mulP(b, -lam);
    return [
      [ring(b, 0.45)],
      [arr(b, g, 'hint', 'g', 2.5)],
      [note([3.6, -2.95], `λ = ${n(cl(lam))}`, 16), ...(Math.abs(lam) > 1e-6 ? [arr(b, addP(b, rod), 'hint', '−λ(x, y)', 2.5)] : [])],
      Math.abs(lam) > 1e-6 ? [seg(g, addP(g, rod), 'hint', 2, true), seg(addP(b, rod), addP(g, rod), 'hint', 2, true)] : [note([3.6, -2.4], 'λ = 0: no pull', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const b = baBob(i); return Math.abs(baLam(i)) * i.l > 0.4 && lenP(subP(p, addP(b, [0, -1]))) < 0.3; }, hint: () => [note([3.6, 2.35], 'the rod pulls too')] },
    { test: (p, i) => { const b = baBob(i), u = unitP(b), gt = subP([0, -1], mulP(u, -u[1])); return i.v > 0 && lenP(subP(p, addP(b, gt))) < 0.3; }, hint: () => [note([3.6, 2.35], 'turning needs an inward pull')] },
    { test: (p, i) => { const b = baBob(i), lam = baLam(i); return Math.abs(lam) * i.l > 0.4 && lenP(subP(p, addP(b, [lam * b[0], -1 + lam * b[1]]))) < 0.3; }, hint: () => [note([3.6, 2.35], 'λ > 0 pulls inward')] },
  ],
}));

// Exercise: a spherical pendulum as a free point (x, y, z) with x² + y² + z² = l². At rest, the allowed δq are the
// sphere's tangent plane; the rod's λ takes the radial part of gravity and the bob accelerates with the rest.
type ST = { th: number; ph: number };
const ST_P: V3 = [0, 0, 2.6], ST_L = 2, ST_G = 2;
const stHat = ({ th, ph }: ST): V3 => [Math.sin(th * D) * Math.cos(ph * D), Math.sin(th * D) * Math.sin(ph * D), -Math.cos(th * D)];
const add3 = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul3 = (a: V3, k: number): V3 => [a[0] * k, a[1] * k, a[2] * k];
const cl3 = (a: V3): V3 => [cl(a[0]), cl(a[1]), cl(a[2])];
const stBob = (i: ST): V3 => add3(ST_P, mul3(stHat(i), ST_L));
/** Gravity's radial part (what λ cancels) and tangential part (the acceleration). */
const stParts = (i: ST): { rad: V3; tan: V3 } => { const u = stHat(i), rad = mul3(u, -ST_G * u[2]); return { rad, tan: add3([0, 0, -ST_G], mul3(rad, -1)) }; };
P.push(defineProbe<ST, V3>({
  id: 'constraints.pendulum-cartesian/sphere-tangent', concept: 'constraints.pendulum-cartesian', pattern: 'place-point', prompt: 'Place the tip of the bob’s acceleration.', difficulty: 3,
  generate: (r) => ({ th: r.pick([30, 45, 60]), ph: r.pick([0, 90, 210]) }),
  scene: (i) => {
    const q = stBob(i);
    return scene3([
      { k: 'floor', size: 6, step: 1 },
      { k: 'sphere3', c: ST_P, r: ST_L, role: 'fixed', opacity: 0.1 },
      { k: 'point3', at: ST_P, role: 'fixed', size: 0.08 },
      { k: 'segment3', a: ST_P, b: q, role: 'given', width: 3 },
      { k: 'sphere3', c: q, r: 0.14, role: 'given', opacity: 1 },
      { k: 'arrow3', from: add3(ST_P, [2.6, 0, 0.9]), to: add3(ST_P, [2.6, 0, 0.9 - ST_G * 0.5]), role: 'accent', label: `g = ${ST_G}` },
      { k: 'text3', at: add3(ST_P, [-2.2, -1.2, 1.0]), text: 'x² + y² + z² = l²', size: 16 },
      { k: 'text3', at: add3(ST_P, [-2.2, -1.2, 0.55]), text: 'at rest', size: 15 },
    ], { distance: 9, target: [0, 0, 1.4], yaw: 0.6, pitch: 0.35 });
  },
  widget: (i) => ({ k: 'point3', start: cl3(add3(stBob(i), mul3(stHat(i), 0.6))) }),
  truth: (i) => cl3(add3(stBob(i), stParts(i).tan)),
  tolerance: 0.3,
  live: (i, p) => {
    const q = stBob(i), d: V3 = [p[0] - q[0], p[1] - q[1], p[2] - q[2]], u = stHat(i), k = d[0] * u[0] + d[1] * u[1] + d[2] * u[2];
    return Math.hypot(...d) < 0.05 ? [] : [{ k: 'arrow3', from: q, to: v3(p), role: 'pred', width: 2.5 } as El3, ...(Math.abs(k) > 0.05 ? [{ k: 'segment3', a: q, b: add3(q, mul3(u, k)), role: 'pred', width: 1.5, dash: true, label: 'off the sphere' } as El3] : [])];
  },
  reveal: (i) => {
    const q = stBob(i), { rad, tan } = stParts(i);
    return [{ k: 'arrow3', from: q, to: add3(q, [0, 0, -ST_G]), role: 'fixed', width: 2, label: 'g' } as El3,
      { k: 'arrow3', from: q, to: add3(q, rad), role: 'truth', width: 2, dash: true, label: 'λ takes it' } as El3,
      { k: 'arrow3', from: q, to: add3(q, tan), role: 'truth', width: 3, label: 'q̈' } as El3,
      { k: 'plane3', point: q, normal: stHat(i), size: 2.2, role: 'truth', opacity: 0.15 } as El3];
  },
  hints: (i) => {
    const q = stBob(i), { rad } = stParts(i);
    return [
      [{ k: 'segment3', a: ST_P, b: q, role: 'hint', width: 6 } as El3],
      [{ k: 'plane3', point: q, normal: stHat(i), size: 2.2, role: 'hint', opacity: 0.25 } as El3],
      [{ k: 'arrow3', from: q, to: add3(q, [0, 0, -ST_G]), role: 'hint', width: 2.5, label: 'g' } as El3],
      [{ k: 'arrow3', from: q, to: add3(q, rad), role: 'hint', width: 2.5, label: 'radial part' } as El3],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const q = stBob(i); return Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2] + ST_G) < 0.3; }, hint: () => [note3(add3(ST_P, [-2.2, -1.2, 0.1]), 'the rod takes a part')] },
    { test: (p, i) => { const q = stBob(i), t = stParts(i).tan; return Math.hypot(p[0] - q[0] + t[0], p[1] - q[1] + t[1], p[2] - q[2] + t[2]) < 0.3; }, hint: () => [note3(add3(ST_P, [-2.2, -1.2, 0.1]), 'gravity pulls it down')] },
  ],
}));

// ═════════════ 18. rod tension from λ ═════════════
const LV: [number, number][] = [[1, 1], [1, 2], [1, 3], [2, 2], [2, 4], [0.5, 1], [0.5, 2]];
P.push(defineProbe<{ l: number; v: number; s: number }, number>({
  id: 'constraints.rod-tension/bottom-tension', concept: 'constraints.rod-tension', pattern: 'set-value', prompt: 'How big is the rod tension here?', difficulty: 2,
  generate: (r) => { const [l, v] = r.pick(LV); return { l, v, s: r.sign() }; },
  scene: ({ l, v, s }) => scene2([-4.4, -2.6, 4.4, 3.6],
    seg([-1, 3.2], [1, 3.2], 'fixed', 4), seg([0, 3.2], [0, 0.5], 'given', 3), circ([0, 0.5], 0.25, 'given', true),
    { k: 'arc', c: [0, 3.2], r: 2.7, a0: -115 * D, a1: -65 * D, role: 'fixed', dash: true },
    arr([s * 0.3, 0.5], [s * 1.6, 0.5], 'accent'), txt([s * 1.0, 0.85], `v = ${v}`, 'accent', 15),
    arr([0, 0.2], [0, -1.2], 'given'), txt([0.9, -0.8], 'mg = 10', 'given', 15),
    txt([1.2, 2.0], `l = ${l}`, 'given', 17), txt([-3.0, 3.2], 'm = 1, g = 10', 'given', 15), txt([3.0, -2.2], 'T = ?', 'accent', 20)),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, start: 0, display: 'slider' }),
  truth: ({ l, v }) => 10 + (v * v) / l,
  // same scale as the mg arrow (0.14 per unit), beside the rod: T is visibly mg plus the extra m v²/l
  reveal: ({ l, v }) => [truthArrow([-0.4, 0.5], [-0.4, 0.5 + 0.14 * (10 + (v * v) / l)], 'T'), seg([-0.65, 1.9], [-0.15, 1.9], 'truth', 2), truthText([-1.05, 1.9], 'mg', 14),
    truthText([-2.6, -1.6], `10 + ${n((v * v) / l)} = ${n(10 + (v * v) / l)}`, 18)],
  hints: () => [
    [ring([0, 0.5], 0.5)],
    [nudge([-0.6, 0.6], [-0.6, 1.9], 'more than mg')],
    [note([-2.6, 1.2], 'T = 10 + ?', 16)],
    [note([-2.6, -0.4], 'extra = m v²/l', 16)],
  ],
  misconceptions: [
    { test: (p) => p === 10, hint: () => [note([0, -2.3], 'turning needs extra pull')] },
    { test: (p, { l, v }) => p === 10 - (v * v) / l, hint: () => [note([0, -2.3], 'the center is up: add')] },
    { test: (p, { l, v }) => p === (v * v) / l, hint: () => [note([0, -2.3], 'gravity pulls down too')] },
  ],
}));

const tensionAt = (x: number, th0: number) => 3 * Math.cos((x / 3) * th0 * D) - 2 * Math.cos(th0 * D);
P.push(defineProbe<{ th0: number }, number[]>({
  id: 'constraints.rod-tension/sketch-swing', concept: 'constraints.rod-tension', pattern: 'sketch-curve', prompt: 'Sketch rod tension across one swing.', difficulty: 3,
  generate: (r) => ({ th0: r.pick([60, 75, 90]) }),
  scene: ({ th0 }) => scene2([-8.2, -0.9, 4.2, 4.4],
    seg([-6.4, 3.8], [-4.8, 3.8], 'fixed', 4), { k: 'arc', c: [-5.6, 3.8], r: 2.2, a0: (-90 - th0) * D, a1: (-90 + th0) * D, role: 'fixed', dash: true },
    seg([-5.6, 3.8], addP([-5.6, 3.8], mulP(u2(-90 - th0), 2.2)), 'given', 2.5), circ(addP([-5.6, 3.8], mulP(u2(-90 - th0), 2.2)), 0.18, 'given', true),
    txt([-5.6, 0.9], `from rest at ${th0}°`, 'given', 14),
    arr([-3, 0], [3.4, 0], 'fixed', undefined, 1.5), arr([0, 0], [0, 3.9], 'fixed', undefined, 1.5),
    ...[[-3, '−θ₀'], [0, '0'], [3, 'θ₀']].map(([x, s]) => txt([x as number, -0.4], s as string, 'fixed', 14)),
    ...[1, 2, 3].flatMap((y) => [seg([-0.08, y], [0.08, y], 'fixed', 1.5), txt([-0.55, y], `${y} mg`, 'fixed', 13)]),
    txt([0.9, 4.05], 'T', 'given', 16), txt([3.5, -0.4], 'θ', 'given', 16)),
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: 25, yMin: 0, yMax: 3.5 }),
  truth: ({ th0 }) => Array.from({ length: 25 }, (_, i) => cl(tensionAt(-3 + (6 * i) / 24, th0))),
  reveal: ({ th0 }) => [poly(Array.from({ length: 25 }, (_, i): V2 => { const x = -3 + (6 * i) / 24; return [x, tensionAt(x, th0)]; }), 'truth', false, 3),
    truthText([2.2, 3.6], `${n(cl(3 - 2 * Math.cos(th0 * D)))} mg`, 16)],
  hints: ({ th0 }) => [
    [ring([0, 0], 0.4)],
    [nudge([1.2, 1.0], [1.2, 2.2], 'peak at bottom')],
    [...[-3, -1.5, 0, 1.5, 3].map((x): El2 => ({ k: 'bar', x, h: 2 * (Math.cos((x / 3) * th0 * D) - Math.cos(th0 * D)), w: 0.5, role: 'hint' })),
      note([-1.9, 3.3], 'v² = 2gl(cos θ − cos θ₀)', 14)],
    [mark([0, cl(3 - 2 * Math.cos(th0 * D))], `${n(cl(3 - 2 * Math.cos(th0 * D)))} mg`)],
  ],
  misconceptions: [
    { test: (p, { th0 }) => (p[12] ?? 0) < (p[0] ?? 0) && tensionAt(0, th0) > tensionAt(3, th0), hint: () => [note([-2.4, 3.7], 'fastest at the bottom')] },
    { test: (p) => Math.max(...p) - Math.min(...p) < 0.4, hint: () => [note([-2.4, 3.7], 'speed adds tension')] },
  ],
}));

const LOOP_L = [0.4, 0.9, 1.6, 2.5];
P.push(defineProbe<{ l: number }, number>({
  id: 'constraints.rod-tension/loop-top', concept: 'constraints.rod-tension', pattern: 'set-value', prompt: 'Set the top speed where tension hits zero.', difficulty: 3,
  generate: (r) => ({ l: r.pick(LOOP_L) }),
  scene: ({ l }) => scene2([-4.4, -2.8, 4.4, 3.4],
    circ([0, 0], 2.2, 'fixed', false, true), pt([0, 0], 'fixed', undefined, 5), seg([0, 0], [0, 2.2], 'given', 3), circ([0, 2.2], 0.22, 'given', true),
    arr([0.3, 2.2], [1.6, 2.2], 'accent', 'v = ?'), arr([0.35, 1.9], [0.35, 0.9], 'given', 'mg'),
    txt([-1.0, 0.5], `l = ${l}`, 'given', 17), txt([-3.0, -2.4], 'g = 10', 'given', 16), txt([3.0, -2.4], 'T = 0', 'given', 16)),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, start: 8, display: 'slider' }),
  truth: ({ l }) => cl(Math.sqrt(10 * l)),
  // the pull needed to turn at that speed (m v²/l, inward) is exactly the weight: gravity alone supplies it
  reveal: ({ l }) => [truthArrow([-0.6, 1.9], [-0.6, 0.9]), truthText([-1.7, 1.55], 'needed = mg', 14), truthText([0, -1.2], `v = √(g l) = ${n(cl(Math.sqrt(10 * l)))}`, 20)],
  hints: ({ l }) => {
    const v = Math.sqrt(10 * l);
    return [
      [ring([0, 2.2], 0.5)],
      [note([2.6, 1.0], 'only gravity pulls', 15)],
      [note([2.6, 0.3], `${n(cl(v - 1))} to ${n(cl(v + 1))}`, 16)],
      [note([2.6, -0.4], 'm v²/l = m g', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { l }) => Math.abs(p - 10 * l) < 0.3, hint: () => [note([0, 3.0], 'take the square root')] },
    { test: (p, { l }) => Math.abs(p - Math.sqrt(20 * l)) < 0.3, hint: () => [note([0, 3.0], 'only m v²/l = m g')] },
  ],
}));

// The tension read off the multiplier at any point of the swing: with y up, l λ = m(v² − g y)/l. Above the pivot
// (y > 0) a slow bob gives T < 0: the rod pushes. The live arrow is the rod's force −λ(x, y) on the bob.
const LAT_VMAX: Record<number, number> = { 0: 3, 60: 4, 90: 5, 120: 6, 180: 6 };
const latBob = (phi: number): V2 => clP([2 * Math.sin(phi * D), -2 * Math.cos(phi * D)]);
const latT = (phi: number, v: number) => (v * v - 10 * latBob(phi)[1]) / 2;
/** The rod's force on the bob for tension T: towards the pivot when T > 0, away from it when T < 0. */
const latForce = (phi: number, T: number, role: Role, label?: string): El2 => {
  const b = latBob(phi), u = unitP(mulP(b, -1));
  return arr(addP(b, mulP(u, Math.sign(T) * 0.25)), addP(b, mulP(u, Math.sign(T) * (0.25 + 0.11 * Math.abs(T)))), role, label, 3);
};
P.push(defineProbe<{ phi: number; v: number; sv: number }, number>({
  id: 'constraints.rod-tension/lambda-at-angle', concept: 'constraints.rod-tension', pattern: 'set-value', prompt: 'Set the rod tension at this moment.', difficulty: 3,
  generate: (r) => { const phi = r.pick([0, 60, -60, 90, -90, 120, -120, 180]); return { phi, v: r.int(1, LAT_VMAX[Math.abs(phi)]!), sv: r.sign() }; },
  scene: ({ phi, v, sv }) => {
    const b = latBob(phi), t = mulP(u2(phi), sv);
    return scene2([-5.5, -3.4, 5.5, 3.6], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
      circ([0, 0], 2, 'fixed', false, true), seg([0, 0], b, 'given', 3), pt([0, 0], 'given', undefined, 6), circ(b, 0.22, 'given', true),
      arr(addP(b, mulP(t, 0.3)), addP(b, mulP(t, 0.75 + 0.2 * v)), 'accent', `v = ${v}`),
      txt([-3.9, 3.15], 'm = 1, l = 2', 'given', 16), txt([-3.9, 2.55], 'g = 10, y up', 'given', 15), txt([3.9, 3.15], 'T = l λ = ?', 'accent', 18));
  },
  widget: () => ({ k: 'value', min: -10, max: 15, step: 0.5, start: 15, display: 'slider' }),
  truth: ({ phi, v }) => latT(phi, v),
  live: ({ phi }, T) => (Math.abs(T) < 0.01 ? [] : [latForce(phi, T, 'pred'), txt([3.9, -2.9], T > 0 ? 'rod pulls' : 'rod pushes', 'pred', 16)]),
  reveal: ({ phi, v }) => {
    const T = latT(phi, v), y = latBob(phi)[1];
    return [latForce(phi, T, 'truth', `T = ${n(T)}`), seg(latBob(phi), [0, y], 'truth', 1.5, true),
      truthText([3.9, 2.4], `(${v}² − 10·(${n(y)}))/2`, 16), truthText([3.9, 1.8], `= ${n(T)}`, 18)];
  },
  hints: ({ phi, v }) => {
    const b = latBob(phi), y = b[1], T = latT(phi, v), lo = T - (v % 2 ? 2 : 3), hi = T + (v % 2 ? 3 : 2);
    return [
      [seg(b, [0, y], 'hint', 2, true), ring([0, y], 0.3)],
      [note([3.9, 2.4], 'v² − g y', 17)],
      [note([3.9, 1.7], `${n(Math.max(-10, lo))} to ${n(Math.min(15, hi))}`, 16)],
      [note([3.9, 1.0], `(${v}² − 10·(${n(y)}))/2`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { phi, v }) => latBob(phi)[1] !== 0 && Math.abs(p - (v * v + 10 * latBob(phi)[1]) / 2) < 0.26, hint: () => [note([-3.9, -2.9], 'y is up: minus g y')] },
    { test: (p, { phi, v }) => Math.abs(p - 2 * latT(phi, v)) < 0.26, hint: () => [note([-3.9, -2.9], 'divide by l = 2')] },
    { test: (p, { phi, v }) => latBob(phi)[1] !== 0 && Math.abs(p - (v * v) / 2) < 0.26, hint: () => [note([-3.9, -2.9], 'gravity adds −g y')] },
    { test: (p, { phi, v }) => latT(phi, v) < 0 && Math.abs(p + latT(phi, v)) < 0.26, hint: () => [note([-3.9, -2.9], 'below zero: the rod pushes')] },
  ],
}));

// ═════════════ 19. virtual displacements ═════════════
const TILTS = [20, 30, 35, 55, 60, 70, 110, 120, 145, 160];
type Dq = 'fwd' | 'back' | 'long' | 'perp' | 'perpm' | 'vert' | 'horiz';
const DQ_OK: Dq[] = ['fwd', 'back', 'long'], DQ_NO: Dq[] = ['perp', 'perpm', 'vert', 'horiz'];
const dqVec = (k: Dq, al: number): V2 => ({ fwd: mulP(u2(al), 1.3), back: mulP(u2(al), -0.9), long: mulP(u2(al), 1.8), perp: mulP(u2(al + 90), 1.2), perpm: mulP(u2(al - 90), 0.9), vert: [0, 1.3], horiz: [-1.3, 0] } as Record<Dq, V2>)[k];
const wireEls = (al: number, L = 2): El2[] => [seg(mulP(u2(al), -L), mulP(u2(al), L), 'given', 3), circ([0, 0], 0.17, 'given', true)];
P.push(defineProbe<{ al: number; kinds: Dq[] }, number[]>({
  id: 'constraints.virtual-displacement/pick-arrows', concept: 'constraints.virtual-displacement', pattern: 'pick-picture', prompt: 'Pick every valid virtual displacement δq.', difficulty: 2,
  generate: (r) => { const a = r.int(1, 3); return { al: r.pick(TILTS), kinds: r.shuffle([...r.shuffle([...DQ_OK]).slice(0, a), ...r.shuffle([...DQ_NO]).slice(0, 4 - a)]) }; },
  scene: ({ al }) => scene2([-5, -2.6, 5, 2.6], ...wireEls(al, 3), txt([3.4, 2.1], 'A δq = 0', 'given', 20), txt([-3.4, 2.1], 'bead on wire', 'given', 16)),
  widget: ({ al, kinds }) => ({ k: 'pick', options: kinds.map((k) => card([-2, -2, 2, 2], ...wireEls(al), arr([0, 0], dqVec(k, al), 'accent', 'δq'))) }),
  truth: ({ kinds }) => kinds.map((k, i) => (DQ_OK.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ al }) => [seg(mulP(u2(al), -3), mulP(u2(al), 3), 'truth', 4), truthText([3.4, -2.1], 'along the wire', 18)],
  hints: ({ al }) => [
    [ring([0, 0], 0.45)],
    [note([3.4, -1.4], 'stay on wire', 16)],
    [seg(mulP(u2(al), -3.2), mulP(u2(al), 3.2), 'hint', 2, true)],
    [note([-3.4, -1.4], 'reversed or longer', 15)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => kinds.some((k, i) => DQ_OK.includes(k) && !p.includes(i)), hint: () => [note([0, -2.3], 'either way along the wire')] },
    { test: (p, { kinds }) => p.some((i) => DQ_NO.includes(kinds[i]!)), hint: () => [note([0, -2.3], 'it must follow the wire')] },
  ],
}));

const PEND_PIV: V2 = [0, 2.2];
const bobAt = (phi: number): V2 => addP(PEND_PIV, mulP(u2(phi - 90), 2.6));
P.push(defineProbe<{ phi: number; s: number }, V2>({
  id: 'constraints.virtual-displacement/against-motion', concept: 'constraints.virtual-displacement', pattern: 'place-vector', prompt: 'Draw a valid δq against the motion.', difficulty: 2,
  generate: (r) => {
    let phi = 30, s = 1;
    for (let t = 0; t < 40; t++) { phi = r.pick([-60, -30, -15, 15, 30, 60]); s = r.sign(); if (angleDiff((phi + (s > 0 ? 180 : 0)) * D, -45 * D) > 25 * D) break; }
    return { phi, s };
  },
  scene: ({ phi, s }) => {
    const b = bobAt(phi);
    return scene2([-4.6, -2.4, 4.6, 3], seg([-1, 2.2], [1, 2.2], 'fixed', 4), seg(PEND_PIV, b, 'given', 3), circ(b, 0.22, 'given', true),
      arr(addP(b, mulP(u2(phi), 0.25 * s)), addP(b, mulP(u2(phi), 1.3 * s)), 'accent', 'q̇'), txt([-3.3, 2.5], 'rigid rod', 'given', 16));
  },
  widget: ({ phi }) => { const b = clP(bobAt(phi)); return { k: 'vector', from: b, start: clP(addP(b, mulP(u2(phi - 90), 1.0))), snap: 0.25 }; },
  truth: ({ phi, s }) => clP(addP(bobAt(phi), mulP(u2(phi), -1.5 * s))),
  judge: (p, { phi, s }) => {
    const d = subP(p, bobAt(phi)), L = lenP(d);
    if (L < 0.4) return { ok: false, err: 9 };
    const e = Math.acos(Math.max(-1, Math.min(1, dotP(d, mulP(u2(phi), -s)) / L)));
    return { ok: e <= 10 * D, err: e };
  },
  // every multiple of the tangent is allowed (either way, any length): the whole dashed line, with the asked arrow on it
  reveal: ({ phi, s }) => { const b = bobAt(phi); return [seg(addP(b, mulP(u2(phi), -2)), addP(b, mulP(u2(phi), 2)), 'truth', 2, true), truthArrow(b, addP(b, mulP(u2(phi), -1.5 * s)), 'δq'), truthText([3.2, -1.9], 'whole line allowed', 18)]; },
  hints: ({ phi }) => {
    const b = bobAt(phi);
    return [
      [ring(mulP(addP(PEND_PIV, b), 0.5), 0.45)],
      [note([3.2, 2.5], 'δq: any allowed', 16)],
      [seg(addP(b, mulP(u2(phi), -2)), addP(b, mulP(u2(phi), 2)), 'hint', 2, true)],
      [note([3.2, -1.9], 'only A δq = 0', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { phi, s }) => dotP(subP(p, bobAt(phi)), mulP(u2(phi), s)) > 0.4, hint: () => [note([0, -1.9], 'that copies q̇: go against')] },
    { test: (p, { phi }) => { const d = subP(p, bobAt(phi)); return lenP(d) > 0.3 && Math.abs(dotP(unitP(d), u2(phi))) < 0.4; }, hint: () => [note([0, -1.9], 'δq keeps the rod length')] },
  ],
}));

// ═════════════ 20. virtual work ═════════════
type Fk = 'normal' | 'normal2' | 'grav' | 'along' | 'horiz' | 'slant';
const FK_OK: Fk[] = ['normal', 'normal2'], FK_NO: Fk[] = ['grav', 'along', 'horiz', 'slant'];
const fkVec = (k: Fk, al: number): V2 => ({ normal: mulP(u2(al + 90), 1.3), normal2: mulP(u2(al - 90), 1.0), grav: [0, -1.4], along: mulP(u2(al + 180), 1.2), horiz: [1.3, 0], slant: mulP(u2(al + 135), 1.3) } as Record<Fk, V2>)[k];
P.push(defineProbe<{ al: number; flip: number; kinds: Fk[] }, number[]>({
  id: 'constraints.virtual-work/pick-zero', concept: 'constraints.virtual-work', pattern: 'pick-picture', prompt: 'Pick every force with zero virtual work.', difficulty: 2,
  generate: (r) => {
    const a = r.int(1, 2), al = r.pick(TILTS), flip = r.sign();
    // a wrong card must be clearly off the normal: gravity only on a clear slope, the horizontal push only on a gentle one
    const no = FK_NO.filter((k) => !(k === 'grav' && Math.abs(Math.sin(al * D)) < 0.5) && !(k === 'horiz' && Math.abs(Math.cos(al * D)) < 0.5));
    return { al, flip, kinds: r.shuffle([...r.shuffle([...FK_OK]).slice(0, a), ...r.shuffle(no).slice(0, 4 - a)]) };
  },
  scene: ({ al, flip }) => scene2([-5, -2.6, 5, 2.6], ...wireEls(al, 3), arr([0, 0], mulP(u2(al), 1.4 * flip), 'given', 'δq'), txt([3.4, 2.1], 'δW = F · δq', 'given', 20)),
  widget: ({ al, flip, kinds }) => ({ k: 'pick', options: kinds.map((k) => card([-2, -2, 2, 2], ...wireEls(al), arr([0, 0], mulP(u2(al), 0.9 * flip), 'given', 'δq', 2), arr([0, 0], fkVec(k, al), 'accent', 'F'))) }),
  truth: ({ kinds }) => kinds.map((k, i) => (FK_OK.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ al }) => [seg(mulP(u2(al + 90), -2), mulP(u2(al + 90), 2), 'truth', 3), truthText([3.4, -2.1], 'only ⊥ forces', 18)],
  hints: ({ al, flip }) => [
    [ring(mulP(u2(al), 1.4 * flip), 0.4)],
    [note([-3.4, 2.1], 'F ⊥ δq ⇒ 0', 16)],
    [seg(mulP(u2(al + 90), -2.2), mulP(u2(al + 90), 2.2), 'hint', 2, true)],
    [note([-3.4, -2.1], 'wire force ⊥ wire', 16)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => kinds.some((k, i) => FK_OK.includes(k) && !p.includes(i)), hint: () => [note([0, -2.4], 'any ⊥ force does none')] },
    { test: (p, { kinds }) => p.some((i) => FK_NO.includes(kinds[i]!)), hint: () => [note([0, -2.4], 'it has a part along δq')] },
  ],
}));

const SLOPES: V2[] = [[2, 1], [1, 1], [3, 1], [1, 2], [3, 2]];
/** gravity-uphill: δq goes up the slope (up = 1) or down it (up = −1); B is the bead, d the drawn δq. */
type GU = { dq: V2; s: number; up: number; w: number };
const guB = ({ s, up }: GU): V2 => [-s * up * 1.2, 4.8];
const guD = ({ dq, s, up }: GU): V2 => [up * s * dq[0], up * dq[1]];
const guW = (i: GU) => -i.w * guD(i)[1];
P.push(defineProbe<GU, number>({
  id: 'constraints.virtual-work/gravity-uphill', concept: 'constraints.virtual-work', pattern: 'place-point', prompt: 'Place gravity’s virtual work on the line.', difficulty: 2,
  generate: (r) => ({ dq: r.pick(SLOPES), s: r.sign(), up: r.sign(), w: r.int(1, 3) }),
  scene: (i) => {
    const B = guB(i), d = guD(i), u = unitP(d), ext = Math.min(4.2, 3.3 / Math.abs(u[1]));
    return scene2([-10.8, -2.2, 10.8, 8.4], { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' },
      ...miniGrid(-5, 1.6, 5, 8.0), seg(addP(B, mulP(u, -ext)), addP(B, mulP(u, ext)), 'given', 3), circ(B, 0.2, 'given', true),
      arr(B, addP(B, d), 'given', 'δq'), arr(B, addP(B, [0, -i.w]), 'accent', `mg = ${i.w}`),
      txt([7.6, 6.8], 'gravity’s δW', 'given', 18), txt([7.6, 6.0], i.up > 0 ? 'uphill δq' : 'downhill δq', 'given', 16));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'numberline' }),
  truth: (i) => guW(i),
  reveal: (i) => [truthPoint([guW(i), 0], n(guW(i))), truthText([7.6, 4.6], `(−${i.w})(${n(guD(i)[1])}) = ${n(guW(i))}`, 17)],
  hints: (i) => {
    const B = guB(i), d = guD(i), W = guW(i);
    return [
      [ring(addP(B, d), 0.4)],
      [i.up > 0 ? nudge([0, 1.1], [-3, 1.1], 'uphill: negative') : nudge([0, 1.1], [3, 1.1], 'downhill: positive')],
      [W < 0 ? bracket(W - 2, Math.min(0, W + 2)) : bracket(Math.max(0, W - 2), W + 2)],
      [note([7.6, 4.6], `(0)(${n(d[0])}) + (−${i.w})(${n(d[1])})`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === -guW(i), hint: (i) => [note([-7.6, 6.8], i.up > 0 ? 'gravity resists going up' : 'gravity helps going down')] },
    { test: (p, i) => i.dq[0] !== i.dq[1] && p === -i.w * guD(i)[0], hint: () => [note([-7.6, 6.8], 'only the rise counts')] },
  ],
}));

// ═════════════ 21. Lagrange–d'Alembert equations ═════════════
const LDA: { A: V2; eq: string; dq: V2; blocked: string }[] = [
  { A: [0, 1], eq: 'E_x = 0', dq: [1, 0], blocked: 'E_y = 0' },
  { A: [1, 0], eq: 'E_y = 0', dq: [0, 1], blocked: 'E_x = 0' },
  { A: [1, -1], eq: 'E_x + E_y = 0', dq: [1, 1], blocked: 'E_x − E_y = 0' },
  { A: [1, 1], eq: 'E_x − E_y = 0', dq: [1, -1], blocked: 'E_x + E_y = 0' },
];
const LDA_OPTS = ['E_x = 0', 'E_y = 0', 'E_x + E_y = 0', 'E_x − E_y = 0'];
P.push(defineProbe<{ k: number; options: string[]; answer: number }, number>({
  id: 'constraints.lagrange-dalembert/which-vanish', concept: 'constraints.lagrange-dalembert', pattern: 'pick-picture', prompt: 'Which equation must the motion obey?', difficulty: 3,
  generate: (r) => { const k = r.int(0, 3), o = r.shuffle([...LDA_OPTS]); return { k, options: o, answer: o.indexOf(LDA[k]!.eq) }; },
  scene: ({ k }) => scene2([-5, -3, 5, 3], ...miniGrid(-4.5, -2.5, 0.5, 2.5), arr([-4.5, 0], [0.7, 0], 'fixed', undefined, 1.5), arr([-2, -2.5], [-2, 2.7], 'fixed', undefined, 1.5),
    txt([0.9, -0.35], 'δx', 'fixed', 14), txt([-1.6, 2.8], 'δy', 'fixed', 14),
    arr([-2, 0], [-2 + LDA[k]!.A[0], LDA[k]!.A[1]], 'accent', 'A', 3),
    txt([2.9, 1.8], `A = [${n(LDA[k]!.A[0])}, ${n(LDA[k]!.A[1])}]`, 'given', 20), txt([2.7, 0.6], 'E = d/dt ∂L/∂q̇ − ∂L/∂q − Υ', 'given', 15), txt([2.9, -0.4], 'E · δq = 0', 'given', 18)),
  widget: ({ options }) => ({ k: 'choice', options: options.map((s) => textCard(s, 24)) }),
  truth: ({ answer }) => answer,
  reveal: ({ k }) => { const d = unitP(LDA[k]!.dq); return [seg(addP([-2, 0], mulP(d, -2.4)), addP([-2, 0], mulP(d, 2.4)), 'truth', 3), truthText([2.9, -1.6], LDA[k]!.eq, 20)]; },
  hints: ({ k }) => { const d = unitP(LDA[k]!.dq); return [
    [box([2.9, 1.8], 2.8, 0.7)],
    [note([2.9, -1.4], 'first: A δq = 0', 15)],
    [seg(addP([-2, 0], mulP(d, -2.4)), addP([-2, 0], mulP(d, 2.4)), 'hint', 2.5, true)],
    [note([2.9, -2.3], `δq = (${n(LDA[k]!.dq[0])}, ${n(LDA[k]!.dq[1])})`, 16)],
  ]; },
  misconceptions: [
    { test: (p, { k, options }) => options[p] === LDA[k]!.blocked && k < 2, hint: () => [note([-2, -2.8], 'blocked slot: λ takes it')] },
    { test: (p, { answer }) => p !== answer, hint: () => [note([-2, -2.8], 'dot E with allowed δq')] },
  ],
}));

// Pick every equation E must obey. With no wire δq is free, so every component of E vanishes (all four cards hold:
// Lagrange's equations again). With a wire (row A) only δq along the wire is allowed and exactly one card holds.
P.push(defineProbe<{ k: number; options: string[] }, number[]>({
  id: 'constraints.lagrange-dalembert/no-constraints', concept: 'constraints.lagrange-dalembert', pattern: 'pick-picture', prompt: 'Pick every equation the motion must obey.', difficulty: 2,
  generate: (r) => ({ k: r() < 0.5 ? -1 : r.int(0, 3), options: r.shuffle([...LDA_OPTS]) }),
  scene: ({ k }) => {
    const L = k >= 0 ? LDA[k]! : null, d = L ? unitP(L.dq) : ([1, 0.5] as V2);
    return scene2([-5, -3, 5, 3], ...miniGrid(-4.5, -2.5, 0.5, 2.5), arr([-4.5, 0], [0.7, 0], 'fixed', undefined, 1.5), arr([-2, -2.5], [-2, 2.7], 'fixed', undefined, 1.5),
      txt([0.9, -0.35], 'δx', 'fixed', 14), txt([-1.6, 2.8], 'δy', 'fixed', 14),
      L ? seg(addP([-2, 0], mulP(d, -2.3)), addP([-2, 0], mulP(d, 2.3)), 'given', 3) : seg(addP([-2, 0], mulP(unitP(d), -2.0)), addP([-2, 0], mulP(unitP(d), 2.0)), 'fixed', 3, true),
      L ? arr([-2, 0], [-2 + L.A[0], L.A[1]], 'accent', 'A', 3) : txt([-1.0, 1.0], '✗', 'accent', 30),
      circ([-2, 0], 0.2, 'given', true),
      txt([2.9, 1.8], L ? `A = [${n(L.A[0])}, ${n(L.A[1])}]` : 'no constraints', 'given', 20), txt([2.7, 0.6], 'E = d/dt ∂L/∂q̇ − ∂L/∂q − Υ', 'given', 15), txt([2.9, -0.4], 'E · δq = 0', 'given', 18));
  },
  widget: ({ options }) => ({ k: 'pick', options: options.map((s) => textCard(s, 24)) }),
  truth: ({ k, options }) => (k < 0 ? options.map((_, i) => i) : [options.indexOf(LDA[k]!.eq)]),
  reveal: ({ k }) => {
    if (k < 0) return [poly(rectPts(-4.5, -2.5, 0.5, 2.5), 'truth', true, 1.5, true), truthText([2.9, -1.6], 'all four hold', 18)];
    const d = unitP(LDA[k]!.dq);
    return [seg(addP([-2, 0], mulP(d, -2.4)), addP([-2, 0], mulP(d, 2.4)), 'truth', 3), truthText([2.9, -1.6], LDA[k]!.eq, 20)];
  },
  hints: ({ k }) => {
    if (k < 0) return [
      [box([2.9, 1.8], 3.6, 0.7)],
      [note([2.9, -1.4], 'δq now free', 16)],
      [0, 60, 120, 180, 240, 300].map((a) => arr([-2, 0], addP([-2, 0], mulP(u2(a), 1.6)), 'hint', undefined, 2)),
      [note([2.9, -2.3], 'every δq ⇒ each E_i', 15)],
    ];
    const d = unitP(LDA[k]!.dq);
    return [
      [box([2.9, 1.8], 2.8, 0.7)],
      [note([2.9, -1.4], 'first: A δq = 0', 15)],
      [seg(addP([-2, 0], mulP(d, -2.4)), addP([-2, 0], mulP(d, 2.4)), 'hint', 2.5, true)],
      [note([2.9, -2.3], `δq = (${n(LDA[k]!.dq[0])}, ${n(LDA[k]!.dq[1])})`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => k < 0 && p.length < 4, hint: () => [note([-2, -2.8], 'δq free: every component')] },
    { test: (p, { k }) => k >= 0 && p.length > 1, hint: () => [note([-2, -2.8], 'only δq along the wire')] },
    { test: (p, { k, options }) => k >= 0 && k < 2 && p.length === 1 && options[p[0]!] === LDA[k]!.blocked, hint: () => [note([-2, -2.8], 'blocked slot: λ takes it')] },
  ],
}));

// ═════════════ 22. splitting free and dependent velocities ═════════════
P.push(defineProbe<{ a1: number; a2: number; c: number }, V2>({
  id: 'constraints.split-dependent-velocities/dependent-point', concept: 'constraints.split-dependent-velocities', pattern: 'place-point', prompt: 'Place the allowed δq at this δq₁.', difficulty: 3,
  generate: (r) => {
    let a1 = 2, a2 = 1, c = 1;
    for (let t = 0; t < 60; t++) {
      a1 = r.sign() * r.int(1, 3); a2 = r.sign() * r.int(1, 2); c = r.pick([-2, -1, 1, 2]);
      const y = (-a1 * c) / a2;
      if (Number.isInteger(y * 2) && Math.abs(y) <= 3.5) break;
    }
    return { a1, a2, c };
  },
  scene: ({ a1, a2, c }) => scene2([-4.4, -4.2, 4.4, 4.2], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    arr([0, 0], [a1, a2], 'accent', 'A'), seg([c, -4.2], [c, 4.2], 'given', 2, true), txt([c + (c > 0 ? 0.9 : -0.9), 3.8], `δq₁ = ${c}`, 'given', 15),
    txt([-3.0, -3.8], `A = [${n(a1)}, ${n(a2)}]`, 'given', 17), txt([3.6, -0.35], 'δq₁', 'fixed', 14), txt([0.45, 4.0], 'δq₂', 'fixed', 14)),
  widget: ({ c }) => ({ k: 'point', start: [c, 0], snap: 0.5 }),
  truth: ({ a1, a2, c }) => [c, cl((-a1 * c) / a2)],
  tolerance: 0.2,
  reveal: ({ a1, a2, c }) => { const d = allowedDir([a1, a2]); return [seg(mulP(d, -6), mulP(d, 6), 'truth', 2), truthPoint([c, cl((-a1 * c) / a2)], `δq₂ = ${n(cl((-a1 * c) / a2))}`)]; },
  hints: ({ a1, a2, c }) => [
    [box([-3.0, -3.8], 2.6, 0.6)],
    [note([2.8, -3.8], 'A δq = 0: ⊥ A', 15)],
    [seg([c, 0], [c, Math.sign((-a1 * c) / a2) * 4], 'hint', 5)],
    [note([-2.6, 3.8], 'δq₂ = −A₂⁻¹A₁ δq₁', 15)],
  ],
  misconceptions: [
    { test: (p, { a1, a2, c }) => Math.abs(p[0] - c) < 0.2 && Math.abs(p[1] - (a1 * c) / a2) < 0.2, hint: () => [note([0, 3.2], 'keep the minus sign')] },
    { test: (p, { a1, a2, c }) => a1 !== a2 && Math.abs(p[0] - c) < 0.2 && Math.abs(p[1] + (a2 * c) / a1) < 0.2, hint: () => [note([0, 3.2], 'divide by A₂, not A₁')] },
  ],
}));

const PAIRS: [number, number][] = [[0, 1], [0, 2], [1, 2]];
const PAIR_LBL = ['q₁, q₂', 'q₁, q₃', 'q₂, q₃'];
const SPL_C: V2 = [2.2, -0.2];
P.push(defineProbe<{ cols: V2[]; pair: number }, number>({
  id: 'constraints.split-dependent-velocities/singular-split', concept: 'constraints.split-dependent-velocities', pattern: 'pick-picture', prompt: 'Which dependent pair makes A₂ singular?', difficulty: 3,
  generate: (r) => {
    let cols: V2[] = [[1, 0], [2, 0], [0, 1]], pair = 0;
    for (let t = 0; t < 60; t++) {
      pair = r.int(0, 2);
      const v: V2 = [r.int(-1, 1), r.int(-1, 1)], k = r.pick([2, -1, -2]), w: V2 = [r.int(-2, 2), r.int(-2, 2)];
      // the odd column must sit clearly off the parallel pair's line (at least 35°), so "parallel" is unmistakable
      if (lenP(v) === 0 || lenP(w) === 0 || Math.abs(v[0] * w[1] - v[1] * w[0]) / (lenP(v) * lenP(w)) < Math.sin(35 * D)) continue;
      const [i, j] = PAIRS[pair]!, o = 3 - i - j;
      cols = [[0, 0], [0, 0], [0, 0]]; cols[i] = v; cols[j] = [v[0] * k, v[1] * k]; cols[o] = w;
      break;
    }
    return { cols, pair };
  },
  scene: ({ cols }) => scene2([-5, -2.8, 5, 2.8],
    txt([-3.9, 0.4], 'A =', 'given', 20), mat([-3.4, 0.95], [[cols[0]![0], cols[1]![0], cols[2]![0]], [cols[0]![1], cols[1]![1], cols[2]![1]]], 'given', 32),
    txt([-2.6, -1.4], 'q = (q₁, q₂, q₃)', 'given', 15),
    ...miniGrid(SPL_C[0] - 2.3, SPL_C[1] - 2.3, SPL_C[0] + 2.3, SPL_C[1] + 2.3),
    ...cols.map((c, k) => arr(SPL_C, addP(SPL_C, c), 'accent', `col ${k + 1}`, 2.5))),
  widget: () => ({ k: 'choice', options: PAIR_LBL.map((s) => textCard(s, 26)) }),
  truth: ({ pair }) => pair,
  reveal: ({ cols, pair }) => {
    const [i, j] = PAIRS[pair]!, u = unitP(cols[i]!);
    return [seg(addP(SPL_C, mulP(u, -2.3)), addP(SPL_C, mulP(u, 2.3)), 'truth', 2, true),
      truthArrow(SPL_C, addP(SPL_C, cols[i]!)), truthArrow(SPL_C, addP(SPL_C, cols[j]!)),
      truthText([2.2, 2.5], 'parallel: det 0', 16), truthText([-2.6, -2.3], `det = 0 for ${PAIR_LBL[pair]}`, 17)];
  },
  hints: ({ cols, pair }) => {
    const [i, j] = PAIRS[(pair + 1) % 3]!, a = cols[i]!, b = cols[j]!;
    return [
      [box([-2.3, 0.4], 3.6, 1.6)],
      [note([-2.6, 2.3], 'A₂: two columns', 15)],
      [note([2.2, 2.5], 'singular ⇔ parallel', 15)],
      [poly([SPL_C, addP(SPL_C, a), addP(addP(SPL_C, a), b), addP(SPL_C, b)], 'hint', true, 1.5, true), note([-2.6, -2.3], `${PAIR_LBL[(pair + 1) % 3]}: area ≠ 0`, 14)],
    ];
  },
  misconceptions: [{ test: (p, { pair }) => p !== pair, hint: () => [note([2.2, -2.6], 'that pair has det ≠ 0')] }],
}));

// ═════════════ 23. reduced equations of motion ═════════════
type RedSys = 'disk' | 'skate' | 'pend' | 'pair' | 'hand';
const RED: Record<RedSys, { n: number; k: number; q: string; eqs: string[]; pic: El2[] }> = {
  disk: { n: 4, k: 2, q: 'q = (x, y, θ, φ)', eqs: ['ẋ = ρ cos θ φ̇', 'ẏ = ρ sin θ φ̇'], pic: [...ground(-4.8, -1.2, -1.6), circ([-3, -0.6], 1.0, 'given', true), seg([-3, -0.6], [-2.4, 0.2], 'given', 1.5), ...curl([-3, -0.6], 1.3, 150, 40)] },
  skate: { n: 3, k: 1, q: 'q = (x, y, θ)', eqs: ['ẋ sin θ = ẏ cos θ'], pic: [rect(-4.8, -1.6, -1.2, -1.0, 'fixed'), blade([-3, -0.8], 20, 2.8), arr([-1.7, -0.32], [-1.0, -0.07], 'given')] },
  pend: { n: 2, k: 1, q: 'q = (x, y)', eqs: ['x ẋ + y ẏ = 0'], pic: [seg([-3.8, 1.2], [-2.2, 1.2], 'fixed', 4), seg([-3, 1.2], [-2.2, -1.0], 'given', 3), circ([-2.2, -1.0], 0.22, 'given', true)] },
  pair: { n: 4, k: 1, q: 'q = (x₁, y₁, x₂, y₂)', eqs: ['Δp · Δṗ = 0'], pic: [circ([-4, -0.8], 0.22, 'given', true), circ([-2, 0.6], 0.22, 'given', true), seg([-4, -0.8], [-2, 0.6], 'given', 4)] },
  // two 2-joint fingers holding a planar block: q = (θ, x) with θ ∈ ℝ⁴, x ∈ ℝ³; the grasp gives 4 contact rows (J_h square)
  hand: { n: 7, k: 4, q: 'q = (θ₁…θ₄, x, y, φ)', eqs: ['J_h θ̇ = Gᵀ ẋ', '(4 rows)'], pic: [rect(-4.9, -2.2, -1.1, -1.9, 'fixed'), rect(-3.55, -0.75, -2.45, 0.35, 'given'),
    { k: 'arm', pts: [[-4.5, -1.9], [-4.7, -0.7], [-3.55, -0.2]], role: 'given', width: 8 }, { k: 'arm', pts: [[-1.5, -1.9], [-1.3, -0.7], [-2.45, -0.2]], role: 'given', width: 8 }] },
};
P.push(defineProbe<{ s: RedSys }, number>({
  id: 'constraints.reduced-equations/count-systems', concept: 'constraints.reduced-equations', pattern: 'count', prompt: 'How many second-order equations remain?', difficulty: 2,
  generate: (r) => ({ s: r.pick(['disk', 'skate', 'pend', 'pair', 'hand'] as RedSys[]) }),
  scene: ({ s }) => { const S = RED[s]; return scene2([-5, -2.6, 5, 2.6], ...S.pic, txt([2.4, 1.6], S.q, 'given', 18), ...S.eqs.map((e, k) => txt([2.4, 0.5 - k * 0.7], e, 'accent', 17))); },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ s }) => RED[s].n - RED[s].k,
  reveal: ({ s }) => [truthText([2.4, -2.1], `${RED[s].n} − ${RED[s].k} = ${RED[s].n - RED[s].k}`, 20)],
  hints: ({ s }) => [
    [box([2.4, 1.6], 4.4, 0.6)],
    [note([-3, 2.2], 'one per freedom', 15)],
    [note([2.4, -1.4], `n = ${RED[s].n}`, 16)],
    [note([4.2, -1.4], `k = ${RED[s].k}`, 16)],
  ],
  misconceptions: [
    { test: (p, { s }) => p === RED[s].n, hint: () => [note([0, -2.2], 'constraints remove equations')] },
    { test: (p, { s }) => p === RED[s].n + RED[s].k, hint: () => [note([0, -2.2], 'no λ left to solve')] },
    { test: (p, { s }) => s === 'hand' && p === RED[s].k, hint: () => [note([0, -2.2], 'the fingers follow the object')] },
  ],
}));

/** One reduced equation E_i + c E_j = 0, with the coefficient written without a double sign. */
const eqTxt = (i: string, c: number, j: string) => `E${i} ${c < 0 ? '−' : '+'} ${Math.abs(c) === 1 ? '' : n(Math.abs(c))}E${j} = 0`;
const SUBS = ['₁', '₂', '₃'];
type CmOpt = { lines: string[]; kind: 'truth' | 'sign' | 'inv' | 'both' | 'one' };
/** n = 2: E₁ − (a₁/a₂)E₂ = 0. n = 3 (q₃ dependent): one equation per free δq, E_i − (a_i/a₃)E₃ = 0 for i = 1, 2. */
const cmLines = (A: number[], f: (ai: number, an: number) => number) => A.slice(0, -1).map((ai, k) => eqTxt(SUBS[k]!, cl(f(ai, A[A.length - 1]!)), SUBS[A.length - 1]!));
P.push(defineProbe<{ A: number[]; options: CmOpt[]; answer: number }, number>({
  id: 'constraints.reduced-equations/carry-matrix', concept: 'constraints.reduced-equations', pattern: 'pick-picture', prompt: 'Pick the reduced equation for this A.', difficulty: 3,
  generate: (r) => {
    const V = [1, 2, 4], three = r() < 0.5;
    let A = [2, 1];
    for (let t = 0; t < 60; t++) {
      A = (three ? [0, 1, 2] : [0, 1]).map(() => r.sign() * r.pick(V));
      const an = Math.abs(A[A.length - 1]!);
      // every free entry differs in size from the dependent one, so a ratio and its inverse never coincide
      if (A.slice(0, -1).every((x) => Math.abs(x) !== an)) break;
    }
    const opt = (kind: CmOpt['kind'], f: (ai: number, an: number) => number): CmOpt => ({ kind, lines: cmLines(A, f) });
    const truth = opt('truth', (ai, an) => -ai / an), sign = opt('sign', (ai, an) => ai / an), inv = opt('inv', (ai, an) => -an / ai);
    const wrong = three ? [sign, inv, { kind: 'one', lines: truth.lines.slice(0, 1) } as CmOpt] : [sign, inv, opt('both', (ai, an) => an / ai)];
    return { A, ...shuffled(r, truth, wrong) };
  },
  scene: ({ A }) => {
    if (A.length === 3) return scene2([-5, -2.6, 5, 2.6],
      txt([0, 1.9], `A = [${A.map(n).join(', ')}]`, 'given', 24), txt([-2.6, 0.8], 'q = (q₁, q₂, q₃)', 'given', 17), txt([2.6, 0.8], 'E = (E₁, E₂, E₃)', 'given', 17),
      txt([0, -0.2], `δq₃ = −(a₁δq₁ + a₂δq₂)/a₃`, 'given', 17), txt([0, -1.05], 'E · δq = 0', 'given', 18));
    // n = 2: a small picture of the allowed δq line (direction (a₂, −a₁)) beside the text
    const d = mulP(unitP([A[1]!, -A[0]!]), 1.6), C: V2 = [3.0, 0];
    return scene2([-5, -2.6, 5, 2.6],
      txt([-2.0, 1.9], `A = [${n(A[0]!)}, ${n(A[1]!)}]`, 'given', 24), txt([-2.0, 0.8], 'q = (q₁, q₂)', 'given', 17),
      txt([-2.0, -0.4], 'δq₂ = −A₂⁻¹A₁ δq₁', 'given', 18), txt([-2.0, -1.5], 'E · δq = 0', 'given', 18),
      ...miniGrid(1.2, -1.8, 4.8, 1.8), arr(addP(C, [-1.8, 0]), addP(C, [1.95, 0]), 'fixed', undefined, 1.2), arr(addP(C, [0, -1.8]), addP(C, [0, 1.95]), 'fixed', undefined, 1.2),
      txt(addP(C, [1.95, -0.3]), '1', 'fixed', 13), txt(addP(C, [-0.3, 1.95]), '2', 'fixed', 13),
      seg(subP(C, d), addP(C, d), 'given', 2, true), arr(C, addP(C, mulP(d, 0.8)), 'accent', 'δq', 2.5));
  },
  widget: ({ options }) => ({ k: 'choice', options: options.map((o) => card([-2, -1, 2, 1], ...o.lines.map((l, k) => txt([0, o.lines.length === 1 ? 0 : 0.4 - 0.8 * k], l, 'given', 21)))) }),
  truth: ({ answer }) => answer,
  reveal: ({ A, options, answer }) => {
    const out: El2[] = options[answer]!.lines.map((l, k) => truthText(A.length === 3 ? [0, -1.7 - 0.55 * k] : [-2.0, -2.25], l, 18));
    if (A.length === 2) { const u = mulP(unitP([A[0]!, A[1]!]), 1.75), C: V2 = [3.0, 0]; out.push(seg(subP(C, u), addP(C, u), 'truth', 3), rightMark(C, u, [A[1]!, -A[0]!], 0.3, 'truth'), truthText(addP(C, addP(u, [0, 0.3])), 'E ∥ A', 14)); }
    return out;
  },
  hints: ({ A }) => A.length === 3 ? [
    [box([0, 1.9], 4.6, 0.7)],
    [note([-3.6, -2.2], 'δq₁ = 1, δq₂ = 0', 15)],
    [note([3.4, -2.2], `δq₃ = ${n(cl(-A[0]! / A[2]!))}`, 16)],
    [note([0, 2.45], 'δq₁, δq₂ free', 15)],
  ] : [
    [box([-2.0, 1.9], 3.6, 0.7)],
    [note([-2.0, 2.45], 'take δq₁ = 1', 15)],
    [note([3.0, 2.25], `δq₂ = ${n(cl(-A[0]! / A[1]!))}`, 16)],
    [note([-2.0, -2.25], 'E₁·1 + E₂·δq₂ = 0', 16)],
  ],
  misconceptions: [
    { test: (p, { options }) => options[p]!.kind === 'sign', hint: () => [note([0, 2.45], 'keep the minus sign')] },
    { test: (p, { options }) => options[p]!.kind === 'inv' || options[p]!.kind === 'both', hint: () => [note([0, 2.45], 'the dependent entry goes underneath')] },
    { test: (p, { options }) => options[p]!.kind === 'one', hint: () => [note([0, 2.45], 'one equation per free δq')] },
  ],
}));

// The reduced equation for one row A = [a₁, a₂]: the leftover generalized force E must do no work on any allowed δq,
// so E is ⊥ to the allowed line, i.e. along A (a pure constraint force). Aim E on the grid.
P.push(defineProbe<{ A: V2 }, V2>({
  id: 'constraints.reduced-equations/balance-e', concept: 'constraints.reduced-equations', pattern: 'place-point', prompt: 'Aim a balancing E.', difficulty: 3,
  generate: (r) => {
    let A: V2 = [2, 1];
    for (let t = 0; t < 40; t++) { A = [r.sign() * r.pick([1, 2, 3]), r.sign() * r.pick([1, 2])]; if (Math.abs(A[0]) !== Math.abs(A[1]) && offDiag(angOf(A))) break; }
    return { A };
  },
  scene: ({ A }) => {
    const d = mulP(unitP([A[1], -A[0]]), 6);
    return scene2([-4.6, -3.6, 4.6, 3.6], { k: 'grid', step: 1, role: 'fixed', labels: 2 }, seg(mulP(d, -1), d, 'given', 2, true), txt(addP(mulP(unitP(d), 2.6), mulP(perpP(unitP(d)), 0.4)), 'allowed δq', 'given', 14),
      txt([-3.0, 3.2], `A = [${n(A[0])}, ${n(A[1])}]`, 'given', 18), txt([3.0, 3.2], 'E · δq = 0', 'given', 18), txt([4.3, -0.3], 'E₁', 'fixed', 14), txt([0.35, 3.3], 'E₂', 'fixed', 14));
  },
  // starts on the allowed line itself: the one direction E can never take
  widget: ({ A }) => ({ k: 'point', start: clP(mulP(unitP([A[1], -A[0]]), 2)), snap: 0.5 }),
  truth: ({ A }) => A,
  judge: (p, { A }) => (lenP(p) < 0.5 ? { ok: false, err: 9 } : aimJudge(aimErr([0, 0], A, p))),
  live: ({ A }, p) => {
    if (lenP(p) < 0.3) return [];
    const w = dotP(p, unitP([A[1], -A[0]]));
    return [arr([0, 0], p, 'pred', 'E', 2.5), seg([-4.0, -3.0], [-4.0, -3.0 + Math.max(-0.5, Math.min(2.5, w * 0.5))], 'pred', 6), txt([-3.2, -3.3], `E·δq = ${n(cl(w), 1)}`, 'pred', 13)];
  },
  reveal: ({ A }) => { const u = mulP(unitP(A), 3.2); return [seg(mulP(u, -1), u, 'truth', 3), truthPoint(A, 'E ∥ A'), rightMark([0, 0], u, [A[1], -A[0]], 0.35, 'truth')]; },
  hints: ({ A }) => [
    [seg(mulP(unitP([A[1], -A[0]]), -4), mulP(unitP([A[1], -A[0]]), 4), 'hint', 3)],
    [note([3.0, 2.55], 'zero work: E⊥δq', 15)],
    lineWedges([0, 0], angOf(A), 15, 2.6),
    [note([3.0, -3.2], eqTxt('₁', cl(-A[0] / A[1]), '₂'), 15)],
  ],
  misconceptions: [{ test: (p, { A }) => lenP(p) >= 0.5 && aimErr([0, 0], [A[1], -A[0]], p) < 15 * D, hint: () => [note([0, -3.2], 'E must be ⊥ δq')] }],
}));

// ═════════════ 24. rolling disk constraints ═════════════
const ROLLS: { rho: number; turns: number; lbl: string }[] = [{ rho: 1, turns: 0.25, lbl: '¼' }, { rho: 1, turns: 0.5, lbl: '½' }, { rho: 2, turns: 0.25, lbl: '¼' }, { rho: 0.5, turns: 1, lbl: '1' }, { rho: 1.5, turns: 0.25, lbl: '¼' }];
const snapH = (x: number) => Math.round(x * 2) / 2;
P.push(defineProbe<{ th: number; k: number; P0: V2 }, V2>({
  id: 'constraints.rolling-disk-constraints/roll-land', concept: 'constraints.rolling-disk-constraints', pattern: 'place-point', prompt: 'Where does the disk’s center land?', difficulty: 2,
  generate: (r) => {
    const th = 30 * r.int(0, 11), k = r.int(0, ROLLS.length - 1), d = ROLLS[k]!.rho * ROLLS[k]!.turns * 2 * PI;
    const h = mulP(u2(th), -d / 2);
    return { th, k, P0: [snapH(h[0]), snapH(h[1])] };
  },
  scene: ({ th, k, P0 }) => {
    const R = ROLLS[k]!;
    return scene2([-5, -4, 5, 4], { k: 'grid', step: 1, role: 'fixed', labels: 2 }, ...diskTop(P0, th, R.rho),
      txt([-3.4, 3.5], `ρ = ${n(R.rho)}`, 'given', 18), txt([3.0, 3.5], `rolls ${R.lbl} turn`, 'accent', 18), txt([3.0, -3.5], 'top view', 'fixed', 14));
  },
  widget: ({ P0 }) => ({ k: 'point', start: P0, snap: 0.1 }),
  truth: ({ th, k, P0 }) => clP(addP(P0, mulP(u2(th), ROLLS[k]!.rho * ROLLS[k]!.turns * 2 * PI))),
  tolerance: 0.3,
  live: ({ th, k }, p) => diskTop(p, th, ROLLS[k]!.rho, 'pred', false),
  reveal: ({ th, k, P0 }) => { const d = ROLLS[k]!.rho * ROLLS[k]!.turns * 2 * PI, e = addP(P0, mulP(u2(th), d)); return [seg(P0, e, 'truth', 2, true), truthPoint(e, `ρφ = ${n(cl(d))}`)]; },
  hints: ({ th, k, P0 }) => {
    const R = ROLLS[k]!, d = R.rho * R.turns * 2 * PI;
    return [
      [ring(addP(P0, mulP(u2(th), R.rho + 0.75)), 0.4)],
      [nudge(addP(P0, mulP(u2(th + 90), 0.7)), addP(addP(P0, mulP(u2(th + 90), 0.7)), mulP(u2(th), 1.4)), 'along heading')],
      [note([-3.0, -3.5], `distance = ρ φ`, 16)],
      [circ(P0, d, 'hint', false, true)],
    ];
  },
  misconceptions: [
    { test: (p, { th, k, P0 }) => ROLLS[k]!.rho !== 1 && lenP(subP(p, addP(P0, mulP(u2(th), ROLLS[k]!.turns * 2 * PI)))) < 0.3, hint: () => [note([0, -3.0], 'multiply the angle by ρ')] },
    { test: (p, { th, P0 }) => lenP(subP(p, P0)) > 0.5 && Math.abs(dotP(unitP(subP(p, P0)), u2(th))) < 0.5, hint: () => [note([0, -3.0], 'it rolls along its heading')] },
  ],
}));

/** Where the disk starts so its whole roll fits on the stage (centred on the origin), and how far it rolls. */
const sdDist = (spin: boolean, k: number) => (spin ? 0 : ROLLS[k]!.rho * ROLLS[k]!.turns * 2 * PI);
const sdStart = (spin: boolean, k: number, th: number): V2 => mulP(u2(th), -sdDist(spin, k) / 2);
P.push(defineProbe<{ spin: boolean; dth: number; k: number; th: number }, number>({
  id: 'constraints.rolling-disk-constraints/spin-distance', concept: 'constraints.rolling-disk-constraints', pattern: 'set-value', prompt: 'How far does the center travel?', difficulty: 2,
  generate: (r) => ({ spin: r() < 0.5, dth: r.pick([90, 180, 270]), k: r.pick([0, 1, 2, 4]), th: 30 * r.int(0, 11) }),
  scene: ({ spin, dth, k, th }) => {
    const R = ROLLS[k]!, P0 = sdStart(spin, k, th);
    return scene2([-5, -4, 5, 4], { k: 'grid', step: 1, role: 'fixed' }, ...diskTop(P0, th, R.rho),
      ...(spin ? curl(P0, R.rho + 0.4, th + 20, th + 20 + Math.min(dth, 300)) : []),
      txt([-3.5, 3.6], `ρ = ${n(R.rho)}`, 'given', 18),
      txt([3.3, 3.6], spin ? `θ turns ${dth}°` : `rolls ${R.lbl} turn`, 'accent', 18), txt([3.3, 3.0], spin ? 'φ̇ = 0' : 'θ̇ = 0', 'accent', 16),
      txt([-3.5, -3.0], 'ẋ = ρ cos θ φ̇', 'given', 15), txt([-3.5, -3.6], 'ẏ = ρ sin θ φ̇', 'given', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.25, start: 8, display: 'slider' }),
  truth: ({ spin, k }) => cl(sdDist(spin, k)),
  tolerance: 0.15,
  // a ghost disk slides along the heading by the slider's distance
  live: ({ spin, k, th }, p) => diskTop(addP(sdStart(spin, k, th), mulP(u2(th), Math.min(p, 5))), th, ROLLS[k]!.rho, 'pred', false),
  reveal: ({ spin, k, th }) => {
    const d = sdDist(spin, k), P0 = sdStart(spin, k, th);
    return d === 0 ? [truthPoint(P0, 'stays put')] : [truthArrow(P0, addP(P0, mulP(u2(th), d)), `${n(cl(d))}`), ...diskTop(addP(P0, mulP(u2(th), d)), th, ROLLS[k]!.rho, 'truth', false)];
  },
  hints: ({ spin, k }) => [
    [box([-3.5, -3.3], 3.0, 1.2)],
    [note([3.3, -3.0], 'travel needs φ̇', 15)],
    [note([3.3, -3.6], 'distance = ρ |Δφ|', 15)],
    [note([3.3, 2.4], spin ? 'Δφ = 0' : `Δφ = ${ROLLS[k]!.lbl}·2π`, 16)],
  ],
  misconceptions: [
    { test: (p, { spin }) => spin && p > 0.2, hint: () => [note([0, 2.4], 'spinning alone: no travel')] },
    { test: (p, { spin, k }) => !spin && ROLLS[k]!.rho !== 1 && Math.abs(p - ROLLS[k]!.turns * 2 * PI) < 0.2, hint: () => [note([0, 2.4], 'multiply by ρ')] },
  ],
}));

// ═════════════ 25. rolling disk equations of motion ═════════════
P.push(defineProbe<{ I: number; m: number; rho: number; tau: number }, number>({
  id: 'constraints.rolling-disk-dynamics/spin-up', concept: 'constraints.rolling-disk-dynamics', pattern: 'set-value', prompt: 'How fast does the rolling wheel spin up?', difficulty: 3,
  generate: (r) => {
    let I = 1, m = 1, rho = 1, tau = 2;
    for (let t = 0; t < 60; t++) {
      I = r.pick([1, 2]); rho = r.pick([1, 2]); m = rho === 2 ? 1 : r.int(1, 3);
      const Ie = I + m * rho * rho; tau = Ie * r.pick([0.5, 1, 1.5, 2]);
      // a wheel of radius ρ has all its mass within ρ, so its axle inertia is at most mρ²
      if (Number.isInteger(tau) && tau <= 12 && tau / I <= 12 && I <= m * rho * rho) break;
    }
    return { I, m, rho, tau };
  },
  scene: ({ I, m, rho, tau }) => {
    const ff = tau / I;
    return scene2([-5.6, -2.2, 5.6, 3.6], ...ground(0.4, 5.4, 0),
      seg([-3.6, -0.4], [-3.6, 0.9], 'fixed', 4), rect(-4.4, -0.6, -2.8, -0.4, 'fixed'), circ([-3.6, 0.9], 0.85, 'given', true), ...curl([-3.6, 0.9], 1.1, 200, 80), txt([-3.6, -1.1], 'free on axle', 'given', 15),
      circ([2.9, 0.85], 0.85, 'given', true), ...curl([2.9, 0.85], 1.1, 200, 80), txt([2.9, -0.6], 'rolling', 'given', 15),
      { k: 'bar', x: -1.6, h: ff * 0.2, w: 0.5, role: 'fixed', label: `φ̈ = ${n(ff)}` },
      txt([0, 3.25], `τ = ${n(tau)}, I = ${I}`, 'accent', 17), txt([0, 2.65], `m = ${m}, ρ = ${rho}`, 'given', 17));
  },
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 12, display: 'slider' }),
  truth: ({ I, m, rho, tau }) => cl(tau / (I + m * rho * rho)),
  reveal: ({ I, m, rho, tau }) => { const a = tau / (I + m * rho * rho); return [{ k: 'bar', x: 4.6, h: a * 0.2, w: 0.5, role: 'truth', label: `φ̈ = ${n(cl(a))}` }, truthText([2.9, -1.4], `${n(tau)}/${I + m * rho * rho}`, 18)]; },
  hints: ({ I, m, rho }) => [
    [ring([2.9, 0], 0.4)],
    [note([2.9, 2.2], 'drags m along', 15)],
    [note([0, -1.5], 'I + m ρ²', 16)],
    [note([0, -2.0], `I + m ρ² = ${I + m * rho * rho}`, 15)],
  ],
  misconceptions: [
    { test: (p, { I, tau }) => Math.abs(p - tau / I) < 0.26, hint: () => [note([0, 1.7], 'rolling also moves m')] },
    { test: (p, { m, rho, tau }) => Math.abs(p - tau / (m * rho * rho)) < 0.26, hint: () => [note([0, 1.7], 'keep the axle inertia')] },
  ],
}));

// I_eff = I + mρ² with I = ½mρ² (disk) or mρ² (ring). One change at a time: radius ×2, ×3 or ×½ (same m), mass ×2
// (same ρ), or the disk swapped for a ring (same m, ρ). The old bar has no number: I_eff must be computed.
type DrCh = 'r2' | 'r3' | 'rh' | 'm2' | 'ring';
const DR: Record<DrCh, { prompt: string; f: number; lbl: string; lin: number }> = {
  r2: { prompt: 'Radius doubles. How big is I_eff now?', f: 2, lbl: '2ρ', lin: 2 },
  r3: { prompt: 'Radius triples. How big is I_eff now?', f: 3, lbl: '3ρ', lin: 3 },
  rh: { prompt: 'Radius halves. How big is I_eff now?', f: 0.5, lbl: 'ρ/2', lin: 0.5 },
  m2: { prompt: 'Mass doubles. How big is I_eff now?', f: 1, lbl: 'same ρ', lin: 2 },
  ring: { prompt: 'Disk becomes a ring. How big is I_eff?', f: 1, lbl: 'same ρ', lin: 1 },
};
type DRI = { ringS: boolean; m: number; rho: number; ch: DrCh };
const drOld = ({ ringS, m, rho }: DRI) => ((ringS ? 1 : 0.5) + 1) * m * rho * rho;
const drNew = (i: DRI) => {
  const k = i.ch === 'ring' ? 1 : i.ringS ? 1 : 0.5, m = i.ch === 'm2' ? 2 * i.m : i.m, rho = i.rho * DR[i.ch].f;
  return (k + 1) * m * rho * rho;
};
P.push(defineProbe<DRI, number>({
  id: 'constraints.rolling-disk-dynamics/double-radius', concept: 'constraints.rolling-disk-dynamics', pattern: 'set-value', prompt: 'Radius doubles. How big is I_eff now?', difficulty: 3,
  generate: (r) => {
    let c: DRI = { ringS: false, m: 1, rho: 1, ch: 'r2' };
    for (let t = 0; t < 80; t++) {
      const ch = r.pick(['r2', 'r3', 'rh', 'm2', 'ring'] as DrCh[]);
      c = { ringS: ch === 'ring' ? false : r() < 0.5, m: r.pick([1, 2]), rho: r.pick([0.5, 1, 2]), ch };
      const v = drNew(c);
      if (v <= 40 && Number.isInteger(v * 4) && Math.abs(v - drOld(c)) > 0.2 && drOld(c) <= 16) break;
    }
    return c;
  },
  promptFor: ({ ch }) => DR[ch].prompt,
  scene: (i) => {
    const { ringS, m, rho, ch } = i, old = drOld(i), nw = drNew(i), sc = 3.6 / Math.max(old, nw), R0 = 0.6, R1 = R0 * DR[ch].f;
    const newRing = ch === 'ring' || ringS, cN: V2 = [-0.4, -1.6 + R1];
    return scene2([-5.4, -2.4, 5.4, 3.6], ...ground(-5.2, 1.8, -1.6),
      circ([-4.0, -1.6 + R0], R0, 'given', !ringS), ...(ringS ? [circ([-4.0, -1.6 + R0], R0 * 0.85, 'given')] : []), arr([-4.0, -1.6 + R0], [-4.0 + R0, -1.6 + R0], 'given', `ρ = ${n(rho)}`, 2),
      txt([-4.0, 0.0 + R0], `m = ${m}`, 'given', 15),
      circ(cN, R1, 'given', false, true), ...(newRing ? [circ(cN, R1 * 0.85, 'fixed', false, true)] : []), arr(cN, addP(cN, [R1, 0]), 'accent', DR[ch].lbl, 2),
      txt([cN[0], -1.6 + 2 * R1 + 0.35], ch === 'm2' ? 'mass 2m' : ch === 'ring' ? 'ring, same m' : 'same m', 'accent', 15),
      txt([-4.0, -2.1], ringS ? 'thin ring' : 'solid disk', 'given', 14),
      { k: 'bar', x: 2.9, h: old * sc, w: 0.6, y0: -1.6, role: 'fixed' },
      txt([3.6, 3.2], 'I_eff = I + mρ²', 'given', 18), txt([3.6, 2.6], 'disk: I = ½mρ²', 'given', 14), txt([3.6, 2.1], 'ring: I = mρ²', 'given', 14), txt([2.9, -2.1], 'old', 'fixed', 14), txt([4.3, -2.1], 'new', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 40, step: 0.25, start: 40, display: 'slider' }),
  truth: (i) => cl(drNew(i)),
  reveal: (i) => {
    const old = drOld(i), nw = drNew(i), sc = 3.6 / Math.max(old, nw);
    return [{ k: 'bar', x: 4.3, h: nw * sc, w: 0.6, y0: -1.6, role: 'truth', label: n(cl(nw)) }, truthText([2.9, -1.6 + old * sc + 0.3], n(cl(old)), 15), truthText([0.9, 3.1], `× ${n(cl(nw / old))}`, 20)];
  },
  hints: (i) => {
    const old = drOld(i), ch = i.ch;
    return [
      [ch === 'm2' || ch === 'ring' ? ring([-0.4, -1.6 + 1.2 * DR[ch].f + 0.35], 0.55) : ring(addP([-0.4, -1.6 + 0.6 * DR[ch].f], [0.6 * DR[ch].f, 0]), 0.45)],
      [note([0.9, 3.1], ch === 'm2' ? 'both terms ∝ m' : ch === 'ring' ? 'only I changes' : 'both terms ∝ ρ²', 15)],
      [note([0.9, 2.5], `old I_eff = ${n(cl(old))}`, 15)],
      [note([0.9, 1.9], ch === 'm2' ? '(2m)ρ² = 2·mρ²' : ch === 'ring' ? '½mρ² → mρ²' : `(${DR[ch].lbl})² = ${n(DR[ch].f * DR[ch].f)}ρ²`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - drOld(i)) < 0.13, hint: () => [note([0, 1.3], 'I_eff changes too')] },
    { test: (p, i) => ['r2', 'r3', 'rh'].includes(i.ch) && Math.abs(p - drOld(i) * DR[i.ch].lin) < 0.13, hint: () => [note([0, 1.3], 'ρ appears squared')] },
    { test: (p, i) => ['r2', 'r3', 'rh'].includes(i.ch) && Math.abs(p - drOld(i) * DR[i.ch].lin ** 3) < 0.13, hint: () => [note([0, 1.3], 'squared, not cubed')] },
    { test: (p, i) => i.ch === 'ring' && Math.abs(p - 2 * drOld(i)) < 0.13, hint: () => [note([0, 1.3], 'mρ² stays the same')] },
  ],
}));

// The two reduced equations decouple: steering I_v θ̈ = τ_s uses the vertical-axis inertia alone (turning in place
// drags no mass along), rolling (I_a + mρ²) φ̈ = τ_r adds mρ². Plot the pair (θ̈, φ̈); τ_s = 0 means θ̈ = 0 whatever τ_r is.
const TT_O: V2 = [0, 0];
P.push(defineProbe<{ Iv: number; Ia: number; m: number; ts: number; tr: number }, V2>({
  id: 'constraints.rolling-disk-dynamics/two-torques', concept: 'constraints.rolling-disk-dynamics', pattern: 'place-point', prompt: 'Plot the two accelerations these torques cause.', difficulty: 3,
  generate: (r) => {
    let c = { Iv: 1, Ia: 1, m: 1, ts: 2, tr: 6 };
    for (let k = 0; k < 60; k++) {
      const Iv = r.pick([1, 2]), Ia = r.pick([1, 2]), m = r.pick([1, 2]), Ie = Ia + m;
      const th = r() < 0.25 ? 0 : r.pick([1, 2, 3, 4]), ph = r.pick([1, 1.5, 2, 3]);
      c = { Iv, Ia, m, ts: th * Iv, tr: ph * Ie };
      // keep the traps apart from the truth: m added to steering, the torques swapped, mρ² dropped from rolling
      const sw: V2 = [c.tr / Iv, c.ts / Ie];
      if (c.tr <= 12 && Number.isInteger(c.tr * 2) && (th === 0 || Math.abs(c.ts / (Iv + m) - th) >= 0.5) && Math.hypot(sw[0] - th, sw[1] - ph) > 0.6) break;
    }
    return c;
  },
  scene: ({ Iv, Ia, m, ts, tr }) => scene2([-7.4, -1.2, 7.2, 6.9],
    // top view: steering torque about the vertical axis
    ...diskTop([-5.2, 4.3], 20, 0.9, 'given', false), ...(ts > 0 ? curl([-5.2, 4.3], 1.2, 200, 330, 'accent', `τ_s = ${ts}`) : [txt([-5.2, 5.7], 'τ_s = 0', 'accent', 16)]),
    txt([-5.2, 2.7], 'from above', 'fixed', 13),
    // side view: rolling torque about the axle
    ...ground(-6.6, -3.8, 0.4), circ([-5.2, 1.25], 0.85, 'given', true), seg([-5.2, 1.25], [-4.6, 1.85], 'given', 1.5), ...curl([-5.2, 1.25], 1.1, 150, 40, 'accent', `τ_r = ${tr}`),
    txt([-5.2, -0.3], 'from the side', 'fixed', 13),
    txt([-2.2, 5.9], `I_v = ${Iv}`, 'given', 17), txt([-2.2, 5.2], `I_a = ${Ia}`, 'given', 17), txt([-2.2, 4.5], `m = ${m}, ρ = 1`, 'given', 17),
    ...miniGrid(0, 0, 6, 6), arr([0, 0], [6.6, 0], 'fixed', undefined, 1.5), arr([0, 0], [0, 6.6], 'fixed', undefined, 1.5),
    ...[1, 2, 3, 4, 5, 6].flatMap((k) => [txt([k, -0.35], String(k), 'fixed', 13), txt([-0.3, k], String(k), 'fixed', 13)]),
    txt([6.85, 0.3], 'θ̈', 'given', 18), txt([0.35, 6.75], 'φ̈', 'given', 18)),
  widget: () => ({ k: 'point', start: [5, 5.5], snap: 0.5 }),
  truth: ({ Iv, Ia, m, ts, tr }) => [ts / Iv, tr / (Ia + m)],
  tolerance: 0.3,
  live: (_, p) => [seg([p[0], 0], p, 'pred', 1.2, true), seg([0, p[1]], p, 'pred', 1.2, true)],
  reveal: ({ Iv, Ia, m, ts, tr }) => {
    const t: V2 = [ts / Iv, tr / (Ia + m)];
    return [truthPoint(t, `(${n(t[0])}, ${n(t[1])})`), seg([t[0], 0], t, 'truth', 1.5, true), seg([0, t[1]], t, 'truth', 1.5, true),
      truthText([-2.2, 3.4], `θ̈ = ${ts}/${Iv}`, 17), truthText([-2.2, 2.7], `φ̈ = ${tr}/${Ia + m}`, 17)];
  },
  hints: ({ Iv, Ia, m, ts }) => [
    [ring([-5.2, 4.3], 1.35), ring([-5.2, 1.25], 1.35)],
    [note([-2.2, 3.6], 'τ_s → θ̈, τ_r → φ̈', 15)],
    [note([-2.2, 2.9], 'steering: I_v only', 15), note([-2.2, 2.2], 'rolling: I_a + mρ²', 15)],
    [seg([ts / Iv, 0], [ts / Iv, 6], 'hint', 2, true), note([-2.2, 1.5], `I_a + mρ² = ${Ia + m}`, 15)],
  ],
  misconceptions: [
    { test: (p, { Iv, Ia, m, ts, tr }) => ts > 0 && Math.abs(p[0] - ts / (Iv + m)) < 0.3 && Math.abs(p[0] - ts / Iv) >= 0.3, hint: () => [note([3, 6.5], 'steering drags no mass')] },
    { test: (p, { Iv, Ia, m, ts, tr }) => Math.hypot(p[0] - tr / Iv, p[1] - ts / (Ia + m)) < 0.3, hint: () => [note([3, 6.5], 'τ_s turns, τ_r rolls')] },
    { test: (p, { Ia, m, tr }) => Math.abs(p[1] - tr / Ia) < 0.3 && Math.abs(p[1] - tr / (Ia + m)) >= 0.3, hint: () => [note([3, 6.5], 'rolling drags m along')] },
  ],
}));

// ═════════════ 26. second-order plus first-order split ═════════════
type Run = 'straight' | 'arc' | 'corner' | 'back';
/** Heading change θ(t) − θ₀ for a run that turns `amt` degrees in all (arc: steadily; corner: while φ waits). */
const runTh = (k: Run, t: number, sg: number, amt: number) => (k === 'arc' ? sg * amt * D * t : k === 'corner' ? sg * amt * D * Math.min(1, Math.max(0, (t - 0.4) / 0.2)) : 0);
const runPhi = (k: Run, t: number) => (k === 'back' ? (t < 0.5 ? 5 * t : 5 - 5 * t) : k === 'corner' ? (t < 0.4 ? 5 * t : t < 0.6 ? 2 : 2 + 5 * (t - 0.6)) : 4 * t);
/** Floor path for a run: Euler steps of ẋ = ρ cos θ φ̇, ẏ = ρ sin θ φ̇ (ρ = 1), heading θ0 + θ(t). */
const runPath = (k: Run, th0: number, sg: number, amt: number): V2[] => {
  const N = 40, pts: V2[] = [[0, 0]];
  for (let i = 0; i < N; i++) {
    const t = i / N, dphi = runPhi(k, (i + 1) / N) - runPhi(k, t), th = th0 * D + runTh(k, t + 0.5 / N, sg, amt);
    const p = pts[pts.length - 1]!; pts.push([p[0] + Math.cos(th) * dphi, p[1] + Math.sin(th) * dphi]);
  }
  return pts;
};
type RunO = { k: Run; amt: number; sg: number };
function runCard(o: RunO, th0: number, role: Role = 'accent'): Scene2 {
  const ps = runPath(o.k, th0, o.sg, o.amt), xs = ps.map((p) => p[0]), ys = ps.map((p) => p[1]);
  const cx = (Math.min(...xs) + Math.max(...xs)) / 2, cy = (Math.min(...ys) + Math.max(...ys)) / 2, sc = 3.0 / Math.max(2.4, Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys));
  const q = ps.map((p): V2 => [(p[0] - cx) * sc, (p[1] - cy) * sc]);
  const end = q[q.length - 1]!, pre = q[q.length - 4]!;
  const extra: El2[] = [];
  if (o.k === 'back') {
    const mid = q[10]!, mid2 = q[30]!, d = unitP(subP(q[20]!, q[0]!)), off = mulP(perpP(d), 0.2);
    extra.push(arr(addP(mid, off), addP(addP(mid, off), mulP(d, 0.5)), role, undefined, 2), arr(subP(mid2, off), subP(subP(mid2, off), mulP(d, 0.5)), role, undefined, 2));
  } else extra.push(arr(pre, end, role, undefined, 2.5));
  return card([-2, -2, 2, 2], poly(q, role, false, 3), pt(q[0]!, 'given', undefined, 6), ...extra);
}
const RUN_NOTE: Record<Run, string> = { straight: 'heading never turns', arc: 'heading turns steadily', corner: 'turns while φ waits', back: 'φ runs backwards' };
const RUN_FEAT: Record<Run, [V2, V2]> = { straight: [[0, 1.6], [0, -1.8]], arc: [[0, 1.6], [0, -1.8]], corner: [[-0.4, 1.6], [-0.4, -1.8]], back: [[0, 1.6], [2.0, -1.6]] };
const RUN_AMT: Record<Run, number[]> = { straight: [0], back: [0], arc: [90, 180, 270], corner: [60, 90, 135] };
const runName = (o: RunO) => (o.k === 'straight' ? 'straight line' : o.k === 'back' ? 'out and back' : o.k === 'arc' ? `${o.amt}° arc` : `${o.amt}° corner`);
const TH_SC = 0.55; // plot height per radian of heading change
P.push(defineProbe<{ kind: Run; amt: number; th0: number; sg: number; options: RunO[]; answer: number }, number>({
  id: 'constraints.second-plus-first-order/plots-to-path', concept: 'constraints.second-plus-first-order', pattern: 'pick-picture', prompt: 'Which floor path do these plots give?', difficulty: 3,
  generate: (r) => {
    const all: Run[] = ['straight', 'arc', 'corner', 'back'], kind = r.pick(all), amt = r.pick(RUN_AMT[kind]), sg = r.sign(), th0 = r.pick([0, 90]);
    const truth: RunO = { k: kind, amt, sg };
    const others = r.shuffle(all.filter((k) => k !== kind)).map((k): RunO => ({ k, amt: r.pick(RUN_AMT[k]), sg }));
    let wrong: RunO[] = others;
    if (kind === 'arc' || kind === 'corner') {
      // a twin card: same shape, but the wrong turn size or the wrong side
      const twin: RunO = r() < 0.5 ? { k: kind, amt: r.pick(RUN_AMT[kind].filter((x) => x !== amt)), sg } : { k: kind, amt, sg: -sg };
      wrong = [twin, ...others.slice(0, 2)];
    }
    return { kind, amt, th0, sg, ...shuffled(r, truth, wrong) };
  },
  scene: ({ kind, sg, amt }) => {
    // the θ plot's zero line sits low for left turns and high for right turns, so a 270° turn still fits
    const base = sg > 0 ? 0.4 : 2.9, T = (t: number) => -4 + 8 * t;
    const thY = (t: number) => base + TH_SC * runTh(kind, t, sg, amt), phY = (t: number) => -2.7 + 0.42 * runPhi(kind, t);
    const S = (f: (t: number) => number) => Array.from({ length: 41 }, (_, i): V2 => [T(i / 40), f(i / 40)]);
    const ticks = [90, 180, 270].map((a) => ({ a, y: base + sg * TH_SC * a * D }));
    return scene2([-5.2, -3.3, 5.2, 3.3],
      arr([-4, base], [4.4, base], 'fixed', undefined, 1.5), seg([-4, 0.1], [-4, 3.2], 'fixed', 1.5), txt([-4.65, 1.65], 'θ', 'given', 18), txt([-4.6, base], 'θ₀', 'fixed', 13), txt([4.6, base - 0.3], 't', 'fixed', 14),
      ...ticks.flatMap(({ a, y }) => [seg([-4.1, y], [4.2, y], 'fixed', 0.6, true), txt([4.75, y], `${sg > 0 ? '+' : '−'}${a}°`, 'fixed', 12)]),
      arr([-4, -2.7], [4.4, -2.7], 'fixed', undefined, 1.5), arr([-4, -2.7], [-4, -0.4], 'fixed', undefined, 1.5), txt([-4.6, -0.6], 'φ', 'given', 18), txt([4.6, -3.0], 't', 'fixed', 14),
      poly(S(thY), 'accent', false, 3), poly(S(phY), 'accent', false, 3));
  },
  widget: ({ options, th0 }) => ({ k: 'choice', options: options.map((o) => runCard(o, th0)) }),
  truth: ({ answer }) => answer,
  reveal: ({ options, answer }) => [truthText([2.2, -0.15], runName(options[answer]!), 18)],
  hints: ({ kind, amt, sg }) => [
    [box([0, 1.65], 8.8, 3.2)],
    [note([2.2, -0.15], 'θ: heading, φ: roll', 15)],
    RUN_FEAT[kind].map((p) => ring(p, 0.6)),
    [note([-2.2, -0.15], kind === 'arc' || kind === 'corner' ? `turns ${amt}° ${sg > 0 ? 'left' : 'right'}` : RUN_NOTE[kind], 15)],
  ],
  misconceptions: [
    { test: (p, { kind, amt, options }) => options[p]!.k === kind && options[p]!.amt !== amt, hint: () => [note([0, -0.3], 'read the turn size')] },
    { test: (p, { kind, sg, options }) => options[p]!.k === kind && options[p]!.sg !== sg, hint: () => [note([0, -0.3], 'rising θ turns left')] },
    { test: (p, { kind, options }) => options[p]!.k !== kind, hint: () => [note([0, -0.3], 'match heading and rolling')] },
  ],
}));

const TRACK: [number, number][] = [[1, 1], [2, 1], [1, 0.5], [2, 2], [3, 1], [1.5, 1]];
P.push(defineProbe<{ s: number; w: number; th0: number; C: V2 }, V2>({
  id: 'constraints.second-plus-first-order/track-center', concept: 'constraints.second-plus-first-order', pattern: 'place-point', prompt: 'Where is the center of the disk’s track?', difficulty: 3,
  generate: (r) => { const [s, aw] = r.pick(TRACK); return { s, w: r.sign() * aw, th0: 45 * r.int(0, 7), C: [r.pick([-1, -0.5, 0, 0.5, 1]), r.pick([-1, -0.5, 0, 0.5])] }; },
  scene: ({ s, w, th0, C }) => {
    const R = s / Math.abs(w), P0 = subP(C, mulP(u2(th0 + (w > 0 ? 90 : -90)), R));
    return scene2([-5, -4, 5, 4], { k: 'grid', step: 1, role: 'fixed', labels: 2 }, ...diskTop(P0, th0, 0.5), ...curl(P0, 0.85, w > 0 ? th0 + 100 : th0 + 260, w > 0 ? th0 + 200 : th0 + 160),
      txt([-3.2, 3.5], `φ̇ = ${n(s)}, ρ = 1`, 'given', 17), txt([3.2, 3.5], `θ̇ = ${n(w)}`, 'accent', 17));
  },
  widget: ({ s, w, th0, C }) => { const R = s / Math.abs(w), P0 = clP(subP(C, mulP(u2(th0 + (w > 0 ? 90 : -90)), R))); return { k: 'point', start: clP(addP(P0, mulP(u2(th0), 1))), snap: 0.25 }; },
  truth: ({ C }) => C,
  tolerance: 0.3,
  live: ({ s, w, th0, C }, p) => { const R = s / Math.abs(w), P0 = subP(C, mulP(u2(th0 + (w > 0 ? 90 : -90)), R)), rr = lenP(subP(p, P0)); return rr > 0.1 ? [circ(p, rr, 'pred', false, true)] : [pt(p, 'pred')]; },
  reveal: ({ s, w, C }) => [circ(C, s / Math.abs(w), 'truth', false, true), truthPoint(C, `R = ${n(cl(s / Math.abs(w)))}`)],
  hints: ({ s, w, th0, C }) => {
    const R = s / Math.abs(w), nn = u2(th0 + (w > 0 ? 90 : -90)), P0 = subP(C, mulP(nn, R));
    return [
      [ring(P0, 0.9)],
      [nudge(P0, addP(P0, mulP(nn, 1.0)), w > 0 ? 'turns left' : 'turns right')],
      [seg(subP(P0, mulP(nn, 4)), addP(P0, mulP(nn, 4)), 'hint', 2, true)],
      [note([0, -3.5], 'R = ρ φ̇ / |θ̇|', 17)],
    ];
  },
  misconceptions: [
    { test: (p, { s, w, th0, C }) => { const R = s / Math.abs(w), nn = u2(th0 + (w > 0 ? 90 : -90)), P0 = subP(C, mulP(nn, R)); return dotP(subP(p, P0), nn) < -0.3; }, hint: ({ w }) => [note([0, -2.8], w > 0 ? 'θ̇ > 0 turns left' : 'θ̇ < 0 turns right')] },
    { test: (p, { s, w, th0, C }) => { const R = s / Math.abs(w), nn = u2(th0 + (w > 0 ? 90 : -90)), P0 = subP(C, mulP(nn, R)); return R !== Math.abs(w) / s && Math.abs(lenP(subP(p, P0)) - Math.abs(w) / s) < 0.25; }, hint: () => [note([0, -2.8], 'R = speed / turn rate')] },
  ],
}));

// ═════════════ 27. don't substitute constraints into L ═════════════
/** Top view of the skate at c heading th (degrees) with its velocity arrow v along the blade. */
const skatePic = (c: V2, th: number, L = 2.4, label = 'v'): El2[] => [blade(c, th, L), arr(addP(c, mulP(u2(th), L / 2 + 0.2)), addP(c, mulP(u2(th), L / 2 + 0.9)), 'given', label, 2.5)];
type Bend = 'straight' | 'ccw' | 'cw';
/** The heading angle θ: an arc from the x direction (0) to th, labelled with its value. */
const headArc = (c: V2, th: number, r: number): El2[] => [arcE(c, r, Math.min(0, th), Math.max(0, th), 'given', `${th}°`)];
/** A spin about c whose direction follows sgn(tq) (counter-clockwise when tq > 0) and whose sweep grows with |tq|; it starts just off the blade. */
const fakeCurl = (c: V2, th: number, tq: number, r: number, role: Role, label?: string): El2[] => {
  const sw = Math.min(150, 40 + 22 * Math.abs(tq)), a0 = th + (tq > 0 ? 20 : -20);
  return curl(c, r, a0, a0 + Math.sign(tq) * sw, role, label);
};
const PR_C: V2 = [-2.6, 0];
const FL_C: V2 = [-2.2, 0], FL_SC = 0.6;
const flLc = ({ th, xd, m }: { th: number; xd: number; m: number }) => (0.5 * m * xd * xd) / Math.cos(th * D) ** 2;
const FT_C: V2 = [0, 0.1];
const ftT = ({ th, v, m }: { th: number; v: number; m: number }) => m * v * v * Math.tan(th * D);
/** The L_c model bends the glide the way tan θ points (θ̈ ∝ tan θ); the real skate goes straight. */
const lpBend = (th: number): Bend => (Math.tan(th * D) > 0 ? 'ccw' : 'cw');
const LP_LEN = 2.6;
/**
 * A glide path from the origin at heading th: 'straight', or the L_c model (m/I = ½, speed 1, θ̇ = 0 at the start; the x
 * momentum ẋ sec²θ = p is conserved, θ̈ = ½p² sin θ cos θ) integrated by RK4 until the heading has turned 45°, then scaled
 * to arc length LP_LEN. The other bend is that path mirrored in the heading line.
 */
const lpPath = (th: number, k: Bend): V2[] => {
  const u = u2(th);
  if (k === 'straight') return Array.from({ length: 21 }, (_, i) => clP(mulP(u, (LP_LEN * i) / 20)));
  const p = 1 / Math.cos(th * D), f = (s: number[]) => { const c = Math.cos(s[2]!), sn = Math.sin(s[2]!); return [p * c * c, p * sn * c, s[3]!, 0.5 * p * p * sn * c]; };
  let s = [0, 0, th * D, 0], L = 0;
  const pts: V2[] = [[0, 0]], dt = 0.02;
  for (let i = 0; i < 1500 && Math.abs(s[2]! - th * D) < 45 * D; i++) {
    const k1 = f(s), k2 = f(s.map((a, j) => a + (dt / 2) * k1[j]!)), k3 = f(s.map((a, j) => a + (dt / 2) * k2[j]!)), k4 = f(s.map((a, j) => a + dt * k3[j]!));
    const nx = s.map((a, j) => a + (dt / 6) * (k1[j]! + 2 * k2[j]! + 2 * k3[j]! + k4[j]!));
    L += Math.hypot(nx[0]! - s[0]!, nx[1]! - s[1]!); s = nx;
    if (i % 4 === 3) pts.push([s[0]!, s[1]!]);
  }
  pts.push([s[0]!, s[1]!]);
  const scaled = pts.map((q) => mulP(q, LP_LEN / (L || 1)));
  return (k === lpBend(th) ? scaled : scaled.map((q) => subP(mulP(u, 2 * dotP(q, u)), q))).map(clP);
};
/** One card's path with an arrowhead at its end. */
const lpEls = (th: number, k: Bend, role: Role): El2[] => {
  const ps = lpPath(th, k), e = ps[ps.length - 1]!, d = subP(e, ps[ps.length - 3]!);
  return [poly(ps, role, false, 3), arr(subP(e, mulP(unitP(d), 0.35)), e, role, undefined, 3)];
};
/** A square view holding all three paths. */
const lpView = (th: number): [number, number, number, number] => {
  const all = (['straight', 'ccw', 'cw'] as Bend[]).flatMap((k) => lpPath(th, k));
  const xs = all.map((q) => q[0]), ys = all.map((q) => q[1]);
  const cx = (Math.min(...xs) + Math.max(...xs)) / 2, cy = (Math.min(...ys) + Math.max(...ys)) / 2, h = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys)) / 2 + 0.7;
  return [cl(cx - h), cl(cy - h), cl(cx + h), cl(cy + h)];
};
const SAFE_TILES = ['L, no constraints', 'project on δq', 'add constraints', 'solve for q(t)'];
P.push(defineProbe<{ shown: number[] }, number[]>({
  id: 'constraints.substitution-mistake/safe-order', concept: 'constraints.substitution-mistake', pattern: 'order-steps', prompt: 'Put the safe derivation in order.', difficulty: 2,
  generate: (r) => ({ shown: scramble(r, 4) }),
  scene: () => scene2([-5, -2.4, 5, 2.4], ...skatePic([-3, -0.4], 25, 2.6),
    txt([2.2, 1.2], 'ice skate', 'given', 18), txt([2.2, 0.2], 'L = T − V', 'given', 20), txt([2.2, -0.8], 'safe order?', 'accent', 18)),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => SAFE_TILES[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  reveal: () => [truthText([2.2, -1.8], 'L → LdA → constraints', 16)],
  hints: () => [
    [box([2.2, 0.2], 2.6, 0.7)],
    [note([2.2, 2.0], 'constraints come late', 15)],
    [note([-3, 1.6], 'first: full L', 15)],
    [note([2.2, -1.8], 'then Lagrange–d’Alembert', 15)],
  ],
  misconceptions: [{ test: (p, { shown }) => shown[p[0]!] === 2, hint: () => [note([0, -2.1], 'substituting first breaks it')] }],
}));

type Rec = 'lda' | 'mult' | 'subst' | 'plain' | 'lcsim';
const REC: Record<Rec, string[]> = { lda: ['full L', 'E · δq = 0', 'add constraints'], mult: ['full L', 'add Aᵀλ', 'add constraints'], subst: ['put ṡ into L', 'L_c', 'plain Lagrange'], plain: ['full L', 'plain Lagrange', 'add constraints'], lcsim: ['L_c from L', 'plain Lagrange', 'simulate'] };
const REC_OK: Rec[] = ['lda', 'mult'], REC_NO: Rec[] = ['subst', 'plain', 'lcsim'];
const recCard = (k: Rec): Scene2 => card([-2.2, -1.9, 2.2, 1.9], ...REC[k].flatMap((s, i): El2[] => {
  const y = 1.25 - i * 1.25;
  return [poly(rectPts(-1.9, y - 0.36, 1.9, y + 0.36), 'fixed', false, 1.5, true), txt([0, y], s, 'given', 15), ...(i < 2 ? [arr([0, y - 0.38], [0, y - 0.86], 'fixed', undefined, 1.5)] : [])];
}));
P.push(defineProbe<{ th: number; kinds: Rec[] }, number[]>({
  id: 'constraints.substitution-mistake/pick-recipes', concept: 'constraints.substitution-mistake', pattern: 'pick-picture', prompt: 'Pick every safe recipe for the skate.', difficulty: 3,
  generate: (r) => { const a = r.int(1, 2); return { th: r.pick([25, 35, -25, -35, 145, 155, -145, -155]), kinds: r.shuffle([...r.shuffle([...REC_OK]).slice(0, a), ...r.shuffle([...REC_NO]).slice(0, 4 - a)]) }; },
  scene: ({ th }) => scene2([-5, -2.2, 5, 2.2], ...skatePic(PR_C, th, 2.4), txt([2.4, 0.6], 'ice skate', 'given', 22), txt([2.4, -0.3], 'ẏ = ẋ tan θ', 'accent', 20)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(recCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (REC_OK.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([2.4, 1.5], 'constraints last', 18)],
  hints: ({ th }) => [
    [note([-2.6, 1.85], 'substitution adds terms', 14)],
    // the torque L_c invents, m v² tan θ (m = v = 1 here): it spins the blade the way tan θ points
    fakeCurl(PR_C, th, Math.tan(th * D), 0.95, 'hint', 'fake spin'),
    [arr(PR_C, addP(PR_C, mulP(u2(th + 90), 1.1)), 'hint', 'Aᵀλ', 2.5)],
    [note([2.4, -1.2], 'plain Lagrange ignores Γ', 14)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'subst' || kinds[i] === 'lcsim'), hint: () => [note([0, -1.9], 'L_c adds fake torque')] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'plain'), hint: () => [note([0, -1.9], 'plain Lagrange ignores Γ')] },
    { test: (p, { kinds }) => kinds.some((k, i) => REC_OK.includes(k) && !p.includes(i)), hint: () => [note([0, -1.9], 'multipliers are safe too')] },
  ],
}));

// The ice skate q = (x, y, θ), L = ½m(ẋ² + ẏ²) + ½Iθ̇², constraint ẏ = ẋ tan θ (free r = (x, θ), dependent s = y).
// Substituting gives L_c = ½m ẋ² sec²θ + ½Iθ̇², whose θ equation reads Iθ̈ = τ + m ẋ² sec²θ tan θ = τ + m v² tan θ
// (v = ẋ sec θ the speed along the blade). Lagrange–d'Alembert gives Iθ̈ = τ: the row (sin θ, −cos θ, 0) has no θ part.
P.push(defineProbe<{ th: number; xd: number; m: number }, number>({
  id: 'constraints.substitution-mistake/form-lc', concept: 'constraints.substitution-mistake', pattern: 'set-value', prompt: 'Set the value of the substituted Lagrangian.', difficulty: 2,
  generate: (r) => {
    let c = { th: 45, xd: 1, m: 1 };
    for (let t = 0; t < 60; t++) {
      c = { th: r.pick([45, 60, 120, 135, -45, -60, -120, -135]), xd: r.pick([1, 1.5, 2]), m: r.pick([1, 2]) };
      if (flLc(c) <= 9) break;
    }
    return c;
  },
  scene: (i) => {
    const { th, xd, m } = i, sc = FL_SC;
    return scene2([-5, -3, 5, 3], seg(addP(FL_C, mulP(u2(th), -2.4)), addP(FL_C, mulP(u2(th), 2.4)), 'fixed', 1.5, true), blade(FL_C, th, 2.0),
      ...headArc(FL_C, th, 1.2), arr(FL_C, addP(FL_C, [xd * sc, 0]), 'accent', `ẋ = ${n(xd)}`),
      txt([2.6, 2.3], 'L = ½m(ẋ² + ẏ²) + ½Iθ̇²', 'given', 15), txt([2.6, 1.5], 'ẏ = ẋ tan θ', 'accent', 17),
      txt([2.6, 0.7], `m = ${m}`, 'given', 17), txt([2.6, -0.1], 'θ̇ = 0', 'given', 17), txt([2.6, -2.3], 'L_c = ?', 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 10, display: 'slider' }),
  truth: (i) => cl(flLc(i)),
  reveal: (i) => {
    const { th, xd, m } = i, sc = FL_SC, yd = xd * Math.tan(th * D), tip = addP(FL_C, [xd * sc, 0]);
    return [truthArrow(tip, addP(tip, [0, yd * sc]), `ẏ = ${n(cl(yd))}`), truthArrow(FL_C, addP(FL_C, [xd * sc, yd * sc]), 'v'),
      truthText([2.6, -1.0], `ẏ² = ${n(cl(yd * yd))}`, 17), truthText([2.6, -1.7], `½·${m}·${n(cl(xd * xd + yd * yd))} = ${n(cl(flLc(i)))}`, 17)];
  },
  hints: (i) => {
    const { th, xd } = i, sc = FL_SC, yd = xd * Math.tan(th * D), tip = addP(FL_C, [xd * sc, 0]);
    return [
      [box([2.6, 2.3], 4.2, 0.6)],
      [arr(tip, addP(tip, [0, Math.sign(yd) * 0.8]), 'hint', 'ẏ ≠ 0', 2.5)],
      [note([-2.6, -2.5], `tan θ = ${n(cl(Math.tan(th * D)))}`, 16)],
      [note([-2.6, 2.5], `ẋ² + ẏ² = ${n(cl(xd * xd + yd * yd))}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { xd, m }) => Math.abs(p - 0.5 * m * xd * xd) < 0.13, hint: () => [note([0, -2.6], 'ẏ is not zero')] },
    { test: (p, i) => Math.abs(p - 2 * flLc(i)) < 0.13, hint: () => [note([0, -2.6], 'keep the ½')] },
    { test: (p, { th, xd, m }) => Math.abs(Math.abs(Math.tan(th * D)) - 1) > 1e-6 && Math.abs(p - 0.5 * m * xd * xd * (1 + Math.abs(Math.tan(th * D)))) < 0.13, hint: () => [note([0, -2.6], 'square ẏ = ẋ tan θ')] },
  ],
}));

P.push(defineProbe<{ th: number; v: number; m: number }, number>({
  id: 'constraints.substitution-mistake/skate-fake-torque', concept: 'constraints.substitution-mistake', pattern: 'set-value', prompt: 'Set the torque substitution wrongly adds.', difficulty: 3,
  generate: (r) => {
    let c = { th: 45, v: 1, m: 1 };
    for (let t = 0; t < 60; t++) {
      c = { th: r.pick([30, 45, 60, 120, 135, 150, -30, -45, -60, -120, -135, -150]), v: r.pick([1, 2]), m: r.pick([1, 2]) };
      if (Math.abs(ftT(c)) <= 7.5) break;
    }
    return c;
  },
  scene: ({ th, v, m }) => scene2([-4.6, -3, 4.6, 3], seg(addP(FT_C, [-2.2, 0]), addP(FT_C, [2.2, 0]), 'fixed', 1.2, true), ...skatePic(FT_C, th, 2.4, `v = ${v}`),
    ...headArc(FT_C, th, 0.7), txt([-3.3, 2.5], `m = ${m}`, 'given', 18), txt([3.3, 2.5], 'ẏ = ẋ tan θ', 'accent', 17),
    txt([0, -2.6], 'L_c → Iθ̈ = τ + ?', 'given', 17)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.1, start: -8, display: 'slider' }),
  tolerance: 0.12,
  truth: (i) => cl(ftT(i)),
  live: ({ th }, p) => (Math.abs(p) < 0.05 ? [] : fakeCurl(FT_C, th, p, 1.5, 'pred')),
  reveal: (i) => [...fakeCurl(FT_C, i.th, ftT(i), 1.5, 'truth', n(cl(ftT(i)))), truthText([-3.1, -1.6], 'true torque: 0', 16),
    truthText([3.1, -1.6], `${i.m} · ${i.v * i.v} · (${n(cl(Math.tan(i.th * D)))})`, 16)],
  hints: (i) => [
    [ring(FT_C, 0.6)],
    [note([-3.1, -1.6], 'L_c = ½m ẋ² sec²θ', 15)],
    [note([3.1, -1.6], '∂L_c/∂θ = m v² tan θ', 15)],
    [note([3.3, 1.8], `tan θ = ${n(cl(Math.tan(i.th * D)))}`, 15), note([-3.3, 1.8], `m v² = ${i.m * i.v * i.v}`, 15)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(p) < 0.15, hint: () => [note([0, 2.0], 'L_c keeps a fake term')] },
    { test: (p, i) => Math.abs(p + ftT(i)) < 0.15, hint: () => [note([0, 2.0], 'sign follows tan θ')] },
    { test: (p, i) => Math.abs(Math.abs(Math.tan(i.th * D)) - 1) > 1e-6 && Math.abs(Math.abs(p) - i.m * i.v * i.v) < 0.15, hint: () => [note([0, 2.0], 'times tan θ')] },
    { test: (p, i) => Math.abs(p - ftT(i) * Math.cos(i.th * D) ** 2) < 0.15, hint: () => [note([0, 2.0], 'ẋ sec θ = v')] },
  ],
}));

P.push(defineProbe<{ th: number; lc: boolean; options: Bend[]; answer: number }, number>({
  id: 'constraints.substitution-mistake/lc-path', concept: 'constraints.substitution-mistake', pattern: 'pick-picture', prompt: 'Which path does the skate glide?', difficulty: 3,
  generate: (r) => {
    const th = r.pick([20, 30, 40, -20, -30, -40, 140, 150, 160, -140, -150, -160]), lc = r() < 0.5, b = lpBend(th);
    const all: Bend[] = ['straight', 'ccw', 'cw'], ans: Bend = lc ? b : 'straight';
    return { th, lc, ...shuffled(r, ans, all.filter((k) => k !== ans)) };
  },
  promptFor: ({ lc }) => (lc ? 'Which path does the substituted model give?' : 'Which path does the real skate glide?'),
  scene: ({ th, lc }) => {
    const side = Math.cos(th * D) > 0 ? -3.0 : 3.0;
    return scene2([-5, -3.2, 5, 3.2], seg([-2.2, 0], [2.2, 0], 'fixed', 1.2, true), ...skatePic([0, 0], th, 1.2, 'v'), ...headArc([0, 0], th, 0.5),
      txt([side, 2.3], 'θ̇ = 0 now', 'given', 16), txt([side, 1.5], 'no push', 'given', 16), txt([side, -1.5], 'ẏ = ẋ tan θ', 'accent', 17),
      txt([side, -2.3], lc ? 'model: L_c' : 'real skate', 'accent', 18));
  },
  widget: ({ th, options }) => ({ k: 'choice', tall: true, options: options.map((k) => card(lpView(th), blade([0, 0], th, 0.9, 'fixed'), ...lpEls(th, k, 'accent'))) }),
  truth: ({ answer }) => answer,
  reveal: ({ th, lc }) => {
    const b = lpBend(th), ans: Bend = lc ? b : 'straight', other: Bend = lc ? 'straight' : b;
    const pa = lpPath(th, ans), po = lpPath(th, other);
    const out = (q: V2) => addP(q, mulP(unitP(q), 0.55));
    return [poly(po, 'fixed', false, 2, false, true), txt(out(po[po.length - 1]!), lc ? 'true glide' : 'spurious turn', 'fixed', 14),
      poly(pa, 'truth', false, 3), truthText(out(pa[pa.length - 1]!), lc ? 'L_c model' : 'true glide', 16)];
  },
  hints: ({ th, lc }) => [
    [ring([0, 0], 0.6)],
    [note([0, 2.8], lc ? 'L_c adds torque' : 'ice pushes sideways', 15)],
    lc ? [arcE([0, 0], 0.6, Math.min(0, th), Math.max(0, th), 'hint'), note([0, -2.8], 'Iθ̈ = m v² tan θ', 15)]
      : [arr([0, 0], mulP(u2(th + 90), 1.2), 'hint', 'Aᵀλ', 2.5), rightMark([0, 0], u2(th), u2(th + 90), 0.25)],
    lc ? fakeCurl([0, 0], th, Math.tan(th * D), 1.1, 'hint', 'fake spin') : [note([0, -2.8], 'no torque: Iθ̈ = 0', 15)],
  ],
  misconceptions: [{ test: (p, { answer }) => p !== answer, hint: ({ th, lc, options }, p) => {
    const k = options[p as number]!;
    return [note([0, 2.2], lc ? (k === 'straight' ? 'L_c keeps a fake term' : 'sign follows tan θ') : (k === lpBend(th) ? 'that is the L_c model' : 'nothing turns the blade'), 16)];
  } }],
}));

// ═════════════ 28. the spurious terms of substitution ═════════════
const lin = (a: number, b: number) => {
  const t: string[] = [];
  if (a) t.push(`${a === 1 ? '' : a === -1 ? '−' : n(a)}r₁`);
  if (b) t.push(`${t.length ? (b < 0 ? '− ' : '+ ') : b < 0 ? '−' : ''}${Math.abs(b) === 1 ? '' : n(Math.abs(b))}r₂`);
  return t.length ? t.join(' ') : '0';
};
const CURL_C: V2 = [0, 4.6];
P.push(defineProbe<{ p: number; q: number; s: number; t: number }, number>({
  id: 'constraints.spurious-terms/curl-value', concept: 'constraints.spurious-terms', pattern: 'place-point', prompt: 'Place ∂a₁/∂r₂ − ∂a₂/∂r₁ on the line.', difficulty: 3,
  generate: (r) => {
    let c = { p: 0, q: 1, s: 0, t: 0 };
    for (let k = 0; k < 40; k++) {
      c = { p: r.int(-2, 2), q: r.int(-2, 2), s: r.int(-2, 2), t: r.int(-2, 2) };
      if (r() < 0.3) c.s = c.q;
      if (lin(c.p, c.q) !== '0' && lin(c.s, c.t) !== '0') break;
    }
    return c;
  },
  scene: ({ p, q, s, t }) => scene2([-5.8, -2.2, 5.8, 8.6], { k: 'numberline', from: -5, to: 5, step: 1, role: 'fixed' },
    { k: 'field', f: (z) => { const r1 = z[0] - CURL_C[0], r2 = z[1] - CURL_C[1]; return [p * r1 + q * r2, s * r1 + t * r2]; }, step: 0.8, region: [-4.6, 2.2, 4.6, 7.0], role: 'given' },
    pt(CURL_C, 'fixed', undefined, 3),
    txt([0, 8.0], `a(r) = (${lin(p, q)}, ${lin(s, t)})`, 'accent', 20)),
  widget: () => ({ k: 'value', min: -5, max: 5, step: 1, start: 5, display: 'numberline' }),
  truth: ({ q, s }) => q - s,
  reveal: ({ q, s }) => [truthPoint([q - s, 0], n(q - s)), truthText([0, 1.3], q === s ? 'no spurious term' : 'spurious term ≠ 0', 18)],
  hints: ({ q, s }) => [
    [box([0, 8.0], 7.6, 0.75)],
    [note([-3.6, 1.4], 'read coefficients', 15)],
    [note([3.0, 1.4], `∂a₁/∂r₂ = ${n(q)}`, 16)],
    [note([3.0, 0.8], `∂a₂/∂r₁ = ${n(s)}`, 16)],
  ],
  misconceptions: [
    { test: (v, { q, s }) => q !== s && v === s - q, hint: () => [note([0, 7.3], '∂a₁/∂r₂ comes first')] },
    { test: (v, { p, q, s, t }) => p - t !== q - s && v === p - t, hint: () => [note([0, 7.3], 'use the cross terms')] },
  ],
}));

// The error axis has a fixed scale (ticks every 2 from −6 to 6, drawn at EVP_SC scene units per error unit), so the
// height of the line at ∂L/∂ṡ = ±2 must be worked out from curl·ṙ₂, not read off a tick placed at the answer.
const EVP_SC = 2.5 / 6.5;
P.push(defineProbe<{ c: number; rd: number }, number[]>({
  id: 'constraints.spurious-terms/error-vs-p', concept: 'constraints.spurious-terms', pattern: 'sketch-curve', prompt: 'Sketch the error as ∂L/∂ṡ slides.', difficulty: 3,
  generate: (r) => {
    let c = 1, rd = 1;
    for (let t = 0; t < 40; t++) { c = r.pick([-3, -2, -1, 1, 2, 3]); rd = r.pick([-1, 1, 2]); if (Math.abs(c * rd) <= 3) break; }
    return { c, rd };
  },
  scene: ({ c, rd }) => scene2([-6, -3.2, 6, 3.4],
    ...[-6, -4, -2, 2, 4, 6].map((y) => seg([-2, y * EVP_SC], [2, y * EVP_SC], 'fixed', 0.7)),
    arr([-2.2, 0], [2.5, 0], 'fixed', undefined, 1.5), arr([0, -2.7], [0, 2.9], 'fixed', undefined, 1.5),
    ...[-2, -1, 1, 2].flatMap((x) => [seg([x, -0.07], [x, 0.07], 'fixed', 1.5), txt([x, -0.35], String(x), 'fixed', 13)]),
    ...[-6, -4, -2, 2, 4, 6].flatMap((y) => [seg([-0.07, y * EVP_SC], [0.07, y * EVP_SC], 'fixed', 1.5), txt([-0.45, y * EVP_SC], n(y), 'fixed', 13)]),
    txt([2.9, -0.4], '∂L/∂ṡ', 'given', 15), txt([0.7, 3.1], 'error', 'given', 15),
    txt([-4.3, 2.4], `curl = ${n(c)}`, 'accent', 17), txt([-4.3, 1.7], `ṙ₂ = ${n(rd)}`, 'accent', 17), txt([4.3, 2.4], 'error =', 'given', 15), txt([4.3, 1.8], '(∂L/∂ṡ)·curl·ṙ₂', 'given', 14)),
  widget: () => ({ k: 'sketch', from: -2, to: 2, samples: 25, yMin: -2.5, yMax: 2.5 }),
  // RMS 0.6 error units: a hand-drawn correct line passes, a slope off by one (RMS ≈ 1.15) does not
  tolerance: 0.6 * EVP_SC,
  truth: ({ c, rd }) => Array.from({ length: 25 }, (_, i) => cl(EVP_SC * c * rd * (-2 + (4 * i) / 24))),
  reveal: ({ c, rd }) => { const k = c * rd; return [seg([-2, -2 * EVP_SC * k], [2, 2 * EVP_SC * k], 'truth', 3), truthText([4.3, -1.6], `slope ${n(k)}`, 17)]; },
  hints: ({ c, rd }) => { const k = c * rd; return [
    [ring([0, 0], 0.35)],
    [note([4.3, 0.9], 'error ∝ ∂L/∂ṡ', 15)],
    [mark([0, 0], 'zero at 0')],
    [mark([1, EVP_SC * k], `(1, ${n(k)})`)],
  ]; },
  misconceptions: [
    { test: (v, { c, rd }) => (v[24]! - v[0]!) * c * rd < -0.5 * EVP_SC, hint: () => [note([-4.3, -1.6], 'check the sign of curl·ṙ₂')] },
    { test: (v) => Math.max(...v) - Math.min(...v) < 0.4, hint: () => [note([-4.3, -1.6], 'it scales with ∂L/∂ṡ')] },
    { test: (v, { c, rd }) => { const s = (v[24]! - v[0]!) / (4 * EVP_SC); return Math.abs(c * rd) > 1 && Math.abs(Math.abs(s) - Math.abs(c)) < 0.4 && Math.abs(c) !== Math.abs(c * rd); }, hint: () => [note([-4.3, -1.6], 'times ṙ₂ too')] },
  ],
}));

// The upright rolling disk, q = (x, y, θ, φ), ẋ = ρ cos θ φ̇, ẏ = ρ sin θ φ̇, so a_x = (0, −ρ cos θ), a_y = (0, −ρ sin θ) over
// r = (θ, φ). In the θ equation the x part of the spurious term is mẋ·(∂a_θ/∂φ − ∂a_φ/∂θ)·φ̇ = mẋ(−ρ sin θ)φ̇ = −mρ² sin θ cos θ φ̇²,
// the y part mẏ(ρ cos θ)φ̇ = +mρ² sin θ cos θ φ̇²: they cancel, so for this disk L_c happens to give the right equations.
type DC = { th: number; pd: number; ask: 'x' | 'y' | 'tot' };
const DC_C: V2 = [-2.4, 3.6], DC_SC = 1.0;
const dcParts = ({ th, pd }: DC): V2 => { const k = Math.sin(th * D) * Math.cos(th * D) * pd * pd; return [cl(-k), cl(k)]; };
const dcTruth = (i: DC) => { const [xp, yp] = dcParts(i); return i.ask === 'x' ? xp : i.ask === 'y' ? yp : cl(xp + yp); };
P.push(defineProbe<DC, number>({
  id: 'constraints.spurious-terms/disk-cancels', concept: 'constraints.spurious-terms', pattern: 'place-point', prompt: 'Place the fake torque substitution adds.', difficulty: 3,
  generate: (r) => ({ th: r.pick([30, 45, 60, 120, 135, 150]), pd: r.pick([1, 2]), ask: r.pick(['x', 'y', 'tot'] as DC['ask'][]) }),
  promptFor: ({ ask }) => (ask === 'tot' ? 'Place the total fake torque on θ.' : `Place the fake torque from ${ask} alone.`),
  scene: ({ th, pd, ask }) => {
    const c = Math.cos(th * D) * pd * DC_SC, sn = Math.sin(th * D) * pd * DC_SC;
    return scene2([-5.5, -1.4, 5.5, 6.6], { k: 'numberline', from: -4, to: 4, step: 1, role: 'fixed' },
      ...diskTop(DC_C, th, 1.0), seg(addP(DC_C, [-1.6, 0]), addP(DC_C, [1.6, 0]), 'fixed', 1.2, true), arcE(DC_C, 0.55, 0, th, 'given', `${th}°`),
      arr(DC_C, addP(DC_C, [c, 0]), 'accent', 'ẋ', 2.5), arr(DC_C, addP(DC_C, [0, sn]), 'accent', 'ẏ', 2.5),
      txt([2.6, 5.8], 'ẋ = ρ cos θ φ̇', 'accent', 17), txt([2.6, 5.1], 'ẏ = ρ sin θ φ̇', 'accent', 17),
      txt([2.6, 4.3], `φ̇ = ${pd}`, 'given', 17), txt([2.6, 3.6], 'm = ρ = 1', 'given', 17),
      txt([2.6, 2.7], ask === 'tot' ? 'x part + y part' : `${ask} part only`, 'given', 16), txt([2.6, 1.9], 'L_c: θ equation', 'given', 15));
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.05, start: 3.5, display: 'numberline' }),
  tolerance: 0.12,
  truth: (i) => dcTruth(i),
  reveal: (i) => {
    const [xp, yp] = dcParts(i);
    return [truthArrow([0, 0.55], [xp, 0.55], 'x part'), truthArrow([xp, 1.05], [cl(xp + yp), 1.05], 'y part'), truthPoint([dcTruth(i), 0], n(dcTruth(i))),
      truthText([-3.6, 1.3], 'they cancel', 16), truthText([-3.6, 0.7], 'disk: L_c works', 15)];
  },
  hints: (i) => {
    const { th, pd, ask } = i, xp = dcParts(i)[0], c = cl(Math.cos(th * D)), sn = cl(Math.sin(th * D));
    const factors = [note([-4.2, 6.1], `x: ${n(cl(c * pd))} · (${n(-sn)}) · ${pd}`, 14), note([-4.2, 5.5], `y: ${n(cl(sn * pd))} · ${n(c)} · ${pd}`, 14)];
    return [
      [ring(DC_C, 1.2)],
      // each dependent coordinate s adds (∂L/∂ṡ)·curl·φ̇ with ∂L/∂ṡ = mṡ
      [note([-2.4, 1.6], 'part = mṡ · curl · φ̇', 15)],
      ask === 'tot' ? factors : [bracket(cl(dcTruth(i) - 0.5), cl(dcTruth(i) + 0.5))],
      ask === 'tot' ? [arr([0, 0.55], [xp, 0.55], 'hint', 'x part', 2.5), note([3.6, 1.0], 'now add y', 14)] : factors,
    ];
  },
  misconceptions: [
    { test: (p, i) => i.ask !== 'tot' && Math.abs(p + dcTruth(i)) < 0.15, hint: () => [note([0, -1.0], 'mind the curl sign')] },
    { test: (p, i) => i.ask !== 'tot' && Math.abs(p) < 0.15, hint: () => [note([0, -1.0], 'one part alone ≠ 0')] },
    { test: (p, i) => i.ask === 'tot' && Math.abs(Math.abs(p) - Math.abs(dcParts(i)[0])) < 0.15, hint: () => [note([0, -1.0], 'the other part cancels it')] },
  ],
}));

// ═════════════ 29. is a constraint row a gradient? ═════════════
// k = (k₁, k₂). For a gradient the cross partials ∂k₁/∂y and ∂k₂/∂x agree and h is found by undoing ∂h/∂x = k₁,
// ∂h/∂y = k₂. About a third of the instances use a row that is not a gradient (h null): there they differ.
const GRADS: { k: string; h: string | null; f: (p: V2) => V2; k1: string; k2: string; c1: string; c2: string }[] = [
  { k: '(y, x)', h: 'xy', f: ([x, y]) => [y, x], k1: 'y', k2: 'x', c1: '1', c2: '1' },
  { k: '(2x, 2y)', h: 'x² + y²', f: ([x, y]) => [2 * x, 2 * y], k1: '2x', k2: '2y', c1: '0', c2: '0' },
  { k: '(2x, 1)', h: 'x² + y', f: ([x]) => [2 * x, 1], k1: '2x', k2: '1', c1: '0', c2: '0' },
  { k: '(1, 2y)', h: 'x + y²', f: ([, y]) => [1, 2 * y], k1: '1', k2: '2y', c1: '0', c2: '0' },
  { k: '(y², 2xy)', h: 'xy²', f: ([x, y]) => [y * y, 2 * x * y], k1: 'y²', k2: '2xy', c1: '2y', c2: '2y' },
  { k: '(2xy, x²)', h: 'x²y', f: ([x, y]) => [2 * x * y, x * x], k1: '2xy', k2: 'x²', c1: '2x', c2: '2x' },
  { k: '(−y, x)', h: null, f: ([x, y]) => [-y, x], k1: '−y', k2: 'x', c1: '−1', c2: '1' },
  { k: '(y, 0)', h: null, f: ([, y]) => [y, 0], k1: 'y', k2: '0', c1: '1', c2: '0' },
  { k: '(2y, x)', h: null, f: ([x, y]) => [2 * y, x], k1: '2y', k2: 'x', c1: '2', c2: '1' },
  { k: '(x², xy)', h: null, f: ([x, y]) => [x * x, x * y], k1: 'x²', k2: 'xy', c1: '0', c2: 'y' },
];
const GR_YES = GRADS.map((g, i) => (g.h ? i : -1)).filter((i) => i >= 0), GR_NO = GRADS.map((g, i) => (g.h ? -1 : i)).filter((i) => i >= 0);
const GR_C: V2 = [-1.8, 0];
P.push(defineProbe<{ g: number; options: string[]; answer: number }, number>({
  id: 'constraints.gradient-row-test/guess-h', concept: 'constraints.gradient-row-test', pattern: 'pick-picture', prompt: 'Which h has gradient k?', difficulty: 2,
  generate: (r) => {
    const g = r() < 0.32 ? r.pick(GR_NO) : r.pick(GR_YES), G = GRADS[g]!;
    const hs = r.shuffle(GR_YES.filter((i) => i !== g).map((i) => GRADS[i]!.h!));
    return { g, ...(G.h ? shuffled(r, G.h, [...hs.slice(0, 2), 'no h exists']) : shuffled(r, 'no h exists', hs.slice(0, 3))) };
  },
  scene: ({ g }) => scene2([-5, -2.8, 5, 2.8],
    { k: 'field', f: (p) => GRADS[g]!.f(subP(p, GR_C)), step: 0.7, region: [-4.6, -2.5, 1.0, 2.5], role: 'given' }, pt(GR_C, 'fixed', undefined, 3),
    txt([3.2, 1.3], `k = ${GRADS[g]!.k}`, 'accent', 24), txt([3.2, 0.2], 'k = ∇h ?', 'given', 18)),
  widget: ({ options }) => ({ k: 'choice', options: options.map((s) => textCard(s === 'no h exists' ? s : `h = ${s}`, s === 'no h exists' ? 20 : 24)) }),
  truth: ({ answer }) => answer,
  reveal: ({ g }) => { const G = GRADS[g]!; return [truthText([3.2, -1.0], G.h ? `h = ${G.h}` : 'no h exists', 22), truthText([3.2, -1.8], `${G.c1} ${G.h ? '=' : '≠'} ${G.c2}`, 18)]; },
  hints: ({ g }) => {
    const G = GRADS[g]!;
    return [
      [box([3.2, 1.3], 3.4, 0.75)],
      [note([3.2, -0.6], 'cross partials first', 15)],
      [note([3.2, -1.3], `∂k₁/∂y = ${G.c1}, ∂k₂/∂x = ${G.c2}`, 15)],
      [G.h ? note([3.2, -2.1], `∂h/∂x = ${G.k1}, ∂h/∂y = ${G.k2}`, 15) : note([3.2, -2.1], `${G.c1} ≠ ${G.c2}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { g, options }) => !!GRADS[g]!.h && options[p] === 'no h exists', hint: () => [note([-1.8, 2.4], 'cross partials agree here')] },
    { test: (p, { g, options }) => !GRADS[g]!.h && options[p] !== 'no h exists', hint: () => [note([-1.8, 2.4], 'partials differ: no h')] },
    { test: (p, { g, answer, options }) => !!GRADS[g]!.h && p !== answer && options[p] !== 'no h exists', hint: () => [note([-1.8, 2.4], 'check both partials')] },
  ],
}));

const KF: { s: string; f: (p: V2) => V2; ok: boolean; c: string }[] = [
  { s: '(y, x)', f: ([x, y]) => [y, x], ok: true, c: '1 = 1' }, { s: '(x, y)', f: ([x, y]) => [x, y], ok: true, c: '0 = 0' }, { s: '(2x, 1)', f: ([x]) => [2 * x, 1], ok: true, c: '0 = 0' }, { s: '(1, 1)', f: () => [1, 1], ok: true, c: '0 = 0' },
  { s: '(−y, x)', f: ([x, y]) => [-y, x], ok: false, c: '−1 ≠ 1' }, { s: '(y, −x)', f: ([x, y]) => [y, -x], ok: false, c: '1 ≠ −1' }, { s: '(y, 0)', f: ([, y]) => [y, 0], ok: false, c: '1 ≠ 0' }, { s: '(0, x)', f: ([x]) => [0, x], ok: false, c: '0 ≠ 1' },
];
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'constraints.gradient-row-test/pick-gradients', concept: 'constraints.gradient-row-test', pattern: 'pick-picture', prompt: 'Pick every k that is a gradient.', difficulty: 3,
  generate: (r) => {
    const a = r.int(1, 3), okI = KF.map((k, i) => (k.ok ? i : -1)).filter((i) => i >= 0), noI = KF.map((k, i) => (!k.ok ? i : -1)).filter((i) => i >= 0);
    return { ks: r.shuffle([...r.shuffle(okI).slice(0, a), ...r.shuffle(noI).slice(0, 4 - a)]) };
  },
  scene: () => scene2([-5, -2.2, 5, 2.2], txt([0, 0.6], '∂k₁/∂y = ∂k₂/∂x ?', 'given', 28), txt([0, -0.6], 'k = ∇h?', 'given', 18)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((i) => card([-2.1, -2.5, 2.1, 1.9], { k: 'field', f: KF[i]!.f, step: 0.8, region: [-1.7, -1.3, 1.7, 1.7], role: 'given' }, txt([0, -2.15], `k = ${KF[i]!.s}`, 'accent', 16))) }),
  truth: ({ ks }) => ks.map((k, i) => (KF[k]!.ok ? i : -1)).filter((i) => i >= 0),
  // one line per card, in card order: k, then ∂k₁/∂y against ∂k₂/∂x
  reveal: ({ ks }) => ks.map((k, i) => truthText([-3.75 + 2.5 * i, -1.6], `${KF[k]!.s}: ${KF[k]!.c}`, 14)),
  hints: () => [
    [box([0, 0.6], 6.4, 0.9)],
    [note([-3.4, -1.6], 'equal ⇒ gradient', 15)],
    [note([3.4, -1.6], 'partials differ ⇒ no h', 15)],
    [note([0, 1.8], '(−y, x): −1 ≠ 1', 16)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => !KF[ks[i]!]!.ok), hint: () => [note([0, -2.0], 'partials differ ⇒ no h')] },
    { test: (p, { ks }) => ks.some((k, i) => KF[k]!.ok && !p.includes(i)), hint: () => [note([0, -2.0], 'partials agree: a gradient')] },
  ],
}));

