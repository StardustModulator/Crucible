// Chapter 6, part 1: constrained systems. Holonomic constraints and the surfaces they cut out,
// Pfaffian constraints A(q)q̇ = 0 drawn as allowed-velocity directions, integrability, constraint
// forces Aᵀλ and d'Alembert, Lagrange with multipliers, the multiplier formula and the Cartesian
// pendulum, virtual displacements and work, Lagrange–d'Alembert and the reduced equations, the
// rolling disk, and why constraints must not be substituted into L.
// Pictures: given things black, the fixed world silver, given forces / rates violet (accent),
// allowed-velocity directions as short dashes or lines.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, DEG, PI,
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
const sgn = (x: number) => (x < 0 ? '−' : '+');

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

type Sys = 'coin' | 'skate' | 'ballroll' | 'pend' | 'rod' | 'hoop' | 'arm' | 'cartwheel';
const SYS_NAME: Record<Sys, string> = { coin: 'rolling coin', skate: 'ice skate', ballroll: 'rolling ball', pend: 'pendulum', rod: 'rod-linked pair', hoop: 'bead on hoop', arm: 'robot arm', cartwheel: 'rolling cart' };
function sysCard(s: Sys): Scene2 {
  const V = [-2.2, -1.9, 2.2, 1.9] as const, lbl = txt([0, -1.55], SYS_NAME[s], 'given', 15);
  switch (s) {
    case 'coin': return card(V, ...ground(-2, 2, -0.9), circ([0, 0], 0.9, 'given', true), seg([0, 0], [0.6, 0.6], 'given', 1.5), ...curl([0, 0], 1.15, 150, 40), lbl);
    case 'skate': return card(V, rect(-2, -1.1, 2, -0.6, 'fixed'), blade([0, -0.4], 15, 2.6), arr([1.3, 0.2], [2, 0.39]), lbl);
    case 'ballroll': return card(V, ...ground(-2, 2, -0.9), circ([-0.3, 0], 0.9, 'given', true), seg([-0.3, 0.9], [-0.3, -0.9], 'fixed', 1.2), seg([-1.2, 0], [0.6, 0], 'fixed', 1.2), arr([0.8, 0.2], [1.8, 0.2]), lbl);
    case 'pend': return card(V, seg([-0.8, 1.5], [0.8, 1.5], 'fixed', 3), seg([0, 1.5], [0.8, -0.3], 'given', 2.5), circ([0.8, -0.3], 0.28, 'given', true), lbl);
    case 'rod': return card(V, circ([-1.1, -0.2], 0.25, 'given', true), circ([1.1, 0.5], 0.25, 'given', true), seg([-1.1, -0.2], [1.1, 0.5], 'given', 4), lbl);
    case 'hoop': return card(V, circ([0, 0.1], 1.1), circ(addP([0, 0.1], mulP(u2(40), 1.1)), 0.2, 'given', true), lbl);
    case 'arm': return card(V, { k: 'arm', pts: [[-1, -1.0], [0, 0.3], [1.2, 0.8]], role: 'given', width: 10 }, lbl);
    case 'cartwheel': return card(V, ...ground(-2, 2, -0.9), rect(-1.2, -0.3, 1.2, 0.4, 'given'), circ([-0.7, -0.6], 0.3, 'given', true), circ([0.7, -0.6], 0.3, 'given', true), arr([1.3, 0.05], [2, 0.05]), lbl);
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
  reveal: ({ f, j }) => [
    ...graspFingers(f, j).flatMap((pts, a) => pts.slice(0, j).map((p, k) => truthText(addP(p, [0.45, 0.1]), `θ_${a * j + k + 1}`, 14))),
    truthText([BALL_C[0], BALL_C[1] - 1.5], 'x, y, φ', 16), truthText([3.4, 2.75], `${f * j} + 3 = ${f * j + 3}`, 20)],
  hints: ({ f, j }) => {
    const fs = graspFingers(f, j);
    return [
      [...fs.flatMap((pts) => pts.slice(0, j).map((p) => ring(p, 0.32))), ring(BALL_C, 1.3)],
      [note([-3.2, 2.0], 'angles + pose')],
      [note([3.2, 2.0], `${f * j} to ${f * j + 6}`)],
      [...fs.flatMap((pts, a) => pts.slice(0, j).map((p, k) => note(addP(p, [0.45, 0.15]), String(a * j + k + 1), 14))), note([BALL_C[0], BALL_C[1] - 1.5], 'ball: x, y, φ', 15)],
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
    case 'coin': return card(V, ...ground(-2, 2, -1.1), circ([0, -0.1], 1.0, 'given', true), seg([0, -0.1], [0.7, 0.6], 'given', 1.5), txt([0, 1.3], 'x, y, θ, φ', 'accent', 17), tag);
    case 'train': return card(V, seg([-2.2, -0.8], [2.2, -0.8], 'fixed', 2), rect(-1.9, -0.7, -0.5, 0.1), rect(0.5, -0.7, 1.9, 0.1), seg([-0.5, -0.3], [0.5, -0.3], 'given', 4), txt([-1.2, 0.6], 'x_1', 'accent', 17), txt([1.2, 0.6], 'x_2', 'accent', 17), tag);
  }
}
const TIE_NOTE: Partial<Record<Coords, string>> = { grasp: 'contact ties θ to x', bob: 'the rod ties x, y', coin: 'rolling ties the speeds', train: 'the bar ties x₁, x₂' };
P.push(defineProbe<{ options: Coords[]; answer: number }, number>({
  id: 'constraints.coupled-robot-systems/free-coords', concept: 'constraints.coupled-robot-systems', pattern: 'pick-picture', prompt: 'Which coordinates can all change freely?', difficulty: 2,
  generate: (r) => {
    const free = r.pick(['arm', 'puck', 'cartpole'] as Coords[]), tied = r.shuffle(['grasp', 'bob', 'coin', 'train'] as Coords[]).slice(0, 3);
    return shuffled(r, free, tied);
  },
  scene: () => scene2([-5, -2.2, 5, 2.2],
    txt([0, 1.2], 'plain Lagrange', 'given', 18),
    txt([0, 0.1], 'd/dt ∂L/∂q̇ − ∂L/∂q = τ', 'given', 26)),
  widget: ({ options }) => ({ k: 'choice', options: options.map(coordCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ options, answer }) => [truthText([0, -1.3], `${COORD_TAG[options[answer]!]} ✓`, 20)],
  hints: () => [
    [box([0, 0.1], 7.2, 0.9)],
    [note([0, -0.9], 'free = no ties')],
    [note([-3, -1.6], 'rods, contacts tie')],
    [note([3, -1.6], 'rolling ties speeds')],
  ],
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

type Rheo = 'spin' | 'hoop' | 'pull' | 'rod' | 'lift' | 'slope';
const RHEO: Rheo[] = ['spin', 'pull', 'lift'], SCLER: Rheo[] = ['hoop', 'rod', 'slope'];
function rheoCard(k: Rheo): Scene2 {
  const V = [-2.2, -2.1, 2.2, 2.1] as const;
  const eq = (s: string) => txt([0, -1.75], s, 'given', 16);
  switch (k) {
    case 'spin': return card(V, seg(mulP(u2(25), -1.6), mulP(u2(25), 1.6), 'given', 2.5), circ(mulP(u2(25), 0.9), 0.17, 'given', true), ...curl([0, 0], 1.25, 60, 140), pt([0, 0], 'given', undefined, 4), eq('y = x tan ωt'));
    case 'hoop': return card(V, circ([0, 0.2], 1.2), circ(addP([0, 0.2], mulP(u2(130), 1.2)), 0.17, 'given', true), eq('x² + y² = 1'));
    case 'pull': return card(V, seg([-1.2, 1.4], [1.2, 1.4], 'fixed', 3), seg([0, 1.4], [0.7, -0.5], 'given', 1.8), circ([0.7, -0.5], 0.2, 'given', true), seg([0, 1.4], [0, 1.9], 'given', 1.8), arr([0.3, 1.5], [0.3, 2.0], 'accent'), eq('x² + y² = l(t)²'));
    case 'rod': return card(V, circ([-1, -0.3], 0.2, 'given', true), circ([1, 0.6], 0.2, 'given', true), seg([-1, -0.3], [1, 0.6], 'given', 4), eq('|p₁ − p₂| = L'));
    case 'lift': return card(V, rect(-1.6, -0.6, 1.6, -0.3, 'given'), circ([0, -0.1], 0.2, 'given', true), arr([-1.3, 0.1], [-1.3, 0.9], 'accent'), arr([1.3, 0.1], [1.3, 0.9], 'accent'), eq('y = h(t)'));
    case 'slope': return card(V, poly([[-1.6, -1.1], [1.6, -1.1], [1.6, 0.9]], 'fixed', true, 2, true), circ([0.3, 0.1], 0.2, 'given', true), eq('y = x tan α'));
  }
}
P.push(defineProbe<{ kinds: Rheo[] }, number[]>({
  id: 'constraints.independent-constraints/time-varying', concept: 'constraints.independent-constraints', pattern: 'pick-picture', prompt: 'Pick every constraint that changes with time.', difficulty: 2,
  generate: (r) => {
    const a = r.int(1, 3);
    return { kinds: r.shuffle([...r.shuffle([...RHEO]).slice(0, a), ...r.shuffle([...SCLER]).slice(0, 4 - a)]) };
  },
  scene: () => scene2([-5, -2.2, 5, 2.2], txt([0, 0.6], 'h(q, t) = 0', 'given', 30), txt([0, -0.7], 'fixed or moving?', 'given', 18)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(rheoCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (RHEO.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([0, -1.7], `${kinds.filter((k) => RHEO.includes(k)).length} depend on t`, 20)],
  hints: () => [
    [box([0.75, 0.6], 0.6, 0.8)],
    [note([-3, -1.6], 't inside h?')],
    [note([3, -1.6], 'moving shape ⇒ t')],
    [note([0, 1.7], 'fixed shape: no t')],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => SCLER.includes(kinds[i]!)), hint: () => [note([0, -2.0], 'a fixed shape has no t')] },
    { test: (p, { kinds }) => kinds.some((k, i) => RHEO.includes(k) && !p.includes(i)), hint: () => [note([0, -2.0], 'a moving shape brings t')] },
  ],
}));

// ═════════════ 3. coordinates on the constraint surface ═════════════
type OneCo = 'angle' | 'x' | 'xy' | 'r';
const ONE_TAG: Record<OneCo, string> = { angle: 'angle θ', x: 'just x', xy: 'both x, y', r: 'radius r' };
function oneCard(k: OneCo, al: number): Scene2 {
  const R = 1.2, b = mulP(u2(al), R);
  const base: El2[] = [seg([-1.7, 0], [1.7, 0], 'fixed', 1), seg([0, -1.5], [0, 1.5], 'fixed', 1), circ([0, 0], R), circ(b, 0.15, 'given', true), txt([0, -1.85], ONE_TAG[k], 'given', 15)];
  switch (k) {
    case 'angle': return card([-2, -2.1, 2, 1.8], ...base, arcE([0, 0], 0.5, 0, al, 'accent', 'θ'));
    case 'x': return card([-2, -2.1, 2, 1.8], ...base, seg([b[0], b[1]], [b[0], 0], 'fixed', 1, true), arr([0, 0], [b[0], 0], 'accent', 'x', 2.5));
    case 'xy': return card([-2, -2.1, 2, 1.8], ...base, seg([b[0], b[1]], [b[0], 0], 'accent', 1.5, true), seg([b[0], b[1]], [0, b[1]], 'accent', 1.5, true), txt(addP(b, mulP(u2(al), 0.45)), '(x, y)', 'accent', 15));
    case 'r': return card([-2, -2.1, 2, 1.8], ...base, arr([0, 0], b, 'accent', 'r', 2.5));
  }
}
const ONE_NOTE: Record<OneCo, string> = { angle: '', x: 'two spots share this x', xy: 'x, y still need the rule', r: 'r is stuck at R' };
P.push(defineProbe<{ R: number; al: number; options: OneCo[]; answer: number }, number>({
  id: 'constraints.eliminate-holonomic/one-coordinate', concept: 'constraints.eliminate-holonomic', pattern: 'pick-picture', prompt: 'Which single number fixes the bead?', difficulty: 2,
  generate: (r) => ({ R: r.pick([2, 3]), al: r.pick([30, 50, 120, 140, 210, 230, 310, 330]), ...shuffled(r, 'angle' as OneCo, ['x', 'xy', 'r'] as OneCo[]) }),
  scene: ({ R, al }) => {
    const b = mulP(u2(al), 2);
    return scene2([-5, -2.8, 5, 2.8], seg([-2.6, 0], [2.6, 0], 'fixed', 1), seg([0, -2.6], [0, 2.6], 'fixed', 1), circ([0, 0], 2), circ(b, 0.2, 'given', true),
      txt([3.6, 1.6], `x² + y² = ${R * R}`, 'given', 20), txt([3.6, 0.8], 'one number?', 'given', 16));
  },
  widget: ({ options, al }) => ({ k: 'choice', options: options.map((k) => oneCard(k, al)) }),
  truth: ({ answer }) => answer,
  reveal: ({ al }) => [arcE([0, 0], 0.8, 0, al, 'truth', 'θ'), truthText([3.6, -1.2], 'θ alone', 20)],
  hints: ({ al }) => {
    const b = mulP(u2(al), 2), m: V2 = [b[0], -b[1]];
    return [
      [ring(b, 0.45)],
      [note([3.6, -0.3], 'one number only', 15)],
      [circ(m, 0.2, 'hint', false, true), seg(b, m, 'hint', 1.5, true), note(addP(m, [0.9, b[1] > 0 ? -0.3 : 0.3]), 'same x', 14)],
      [note([-3.6, -2.2], 'r never changes', 15)],
    ];
  },
  misconceptions: [{ test: (p, { answer }) => p !== answer, hint: ({ options }, p) => [note([-3.4, 2.3], ONE_NOTE[options[p as number]!] || 'one number, no rule')] }],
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
P.push(defineProbe<{ al: number; sv: number; sN: number; N: number; v: number }, number>({
  id: 'constraints.holonomic-forces-workless/hoop-power', concept: 'constraints.holonomic-forces-workless', pattern: 'set-value', prompt: 'How much power does the hoop force deliver?', difficulty: 2,
  generate: (r) => ({ al: r.pick([20, 60, 110, 150, 200, 250, 290, 330]), sv: r.sign(), sN: r.sign(), N: r.int(2, 5), v: r.int(1, 3) }),
  scene: ({ al, sv, sN, N, v }) => {
    const b = mulP(u2(al), 2), t = mulP(u2(al + 90), sv), rr = mulP(u2(al), -sN);
    return scene2([-4.6, -3, 4.6, 3], circ([0, 0], 2, 'given'), pt([0, 0], 'fixed', undefined, 3), circ(b, 0.18, 'given', true),
      arr(b, addP(b, mulP(t, 0.5 + 0.35 * v)), 'given', `v = ${v}`), arr(b, addP(b, mulP(rr, 0.3 * N)), 'accent', `N = ${N}`),
      txt([-3.4, 2.5], 'no friction', 'given', 16));
  },
  widget: () => ({ k: 'value', min: -15, max: 15, step: 1, start: -15, display: 'slider' }),
  truth: () => 0,
  reveal: ({ al, sv }) => [rightMark(mulP(u2(al), 2), u2(al), mulP(u2(al + 90), sv), 0.35, 'truth'), truthText([3.3, -2.4], 'P = 0', 22)],
  hints: ({ al, sv }) => {
    const b = mulP(u2(al), 2);
    return [
      [ring(b, 0.55)],
      [note([3.3, 2.5], 'P = N · v')],
      [rightMark(b, u2(al), mulP(u2(al + 90), sv), 0.4)],
      [note([3.3, -2.4], 'N has no v part', 15)],
    ];
  },
  misconceptions: [{ test: (p, { N, v }) => Math.abs(p) === N * v, hint: () => [note([0, -2.6], 'only N along v counts')] }],
}));

P.push(defineProbe<{ phi: number; s: number }, number>({
  id: 'constraints.holonomic-forces-workless/rod-force-angle', concept: 'constraints.holonomic-forces-workless', pattern: 'set-angle', prompt: 'Aim the rod’s force on the bob.', difficulty: 2,
  generate: (r) => ({ phi: r.pick([-50, -35, -20, 20, 35, 50]), s: r.sign() }),
  scene: ({ phi, s }) => {
    const pv: V2 = [0, 2.2], b = addP(pv, mulP(u2(phi - 90), 2.6)), v = mulP(u2(phi), s);
    return scene2([-4.6, -1.8, 4.6, 3], seg([-1, 2.2], [1, 2.2], 'fixed', 4), seg(pv, b, 'given', 3), circ(b, 0.22, 'given', true),
      arr(addP(b, mulP(v, 0.25)), addP(b, mulP(v, 1.4)), 'given', 'v'), txt([-3.4, 2.5], 'rigid rod', 'given', 16));
  },
  widget: ({ phi, s }) => { const b = addP([0, 2.2], mulP(u2(phi - 90), 2.6)); return { k: 'angle', center: b, start: cl(angOf(mulP(u2(phi), -s)) * D), radius: 1.2 }; },
  truth: ({ phi }) => cl((phi + 90) * D),
  judge: (p, { phi }) => { const e = lineAngErr(p, (phi + 90) * D); return { ok: e <= 10 * D, err: e }; },
  reveal: ({ phi, s }) => { const b = addP([0, 2.2], mulP(u2(phi - 90), 2.6)); return [truthArrow(b, addP(b, mulP(u2(phi + 90), 1.3)), 'rod force'), rightMark(b, u2(phi + 90), mulP(u2(phi), s), 0.35, 'truth')]; },
  hints: ({ phi }) => {
    const pv: V2 = [0, 2.2], b = addP(pv, mulP(u2(phi - 90), 2.6));
    return [
      [ring(addP(pv, mulP(u2(phi - 90), 1.3)), 0.45)],
      [note([3.3, 2.5], 'power = 0')],
      lineWedges(b, phi + 90, 25, 1.3),
      [seg(b, addP(b, mulP(u2(phi - 90), 1.4)), 'hint', 2, true)],
    ];
  },
  misconceptions: [{ test: (p, { phi }) => lineAngErr(p, phi * D) < 20 * D, hint: () => [note([3.0, -1.3], 'along v adds energy')] }],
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
    [note([-3.6, 0.4], `ẋ − ${n(cl(Math.cos(deg * D)))} θ̇ = 0`, 17)],
  ],
  misconceptions: [
    { test: (p, { ok, vecs }) => ok.some((g, i) => g && !p.includes(i) && vecs[i]![1] !== 0), hint: () => [note([0, 2.2], 'ẏ is free here')] },
    { test: (p, { ok }) => p.some((i) => !ok[i]), hint: () => [note([0, 2.2], 'check ẋ against θ̇')] },
  ],
}));

const HEADS = [0, 30, 60, 90, 120, 150, 180, 210, 240, 270];
P.push(defineProbe<{ th: number }, V2>({
  id: 'constraints.pfaffian-constraint/turning-direction', concept: 'constraints.pfaffian-constraint', pattern: 'place-vector', prompt: 'Draw an allowed (ẋ, ẏ) at this θ.', difficulty: 3,
  generate: (r) => ({ th: r.pick(HEADS) }),
  scene: ({ th }) => scene2([-4, -3, 4, 3], { k: 'grid', step: 1, role: 'fixed' },
    seg([0, 0], [1.4, 0], 'fixed', 1.5, true), seg([0, 0], mulP(u2(th), 1.4), 'fixed', 1.5, true), arcE([0, 0], 0.7, 0, th === 0 ? 0.01 : th, 'accent', 'θ'), pt([0, 0], 'given', undefined, 6),
    txt([-1.7, 2.55], 'A = [sin θ, −cos θ, 0]', 'given', 18), txt([2.7, 2.55], `θ = ${th}°`, 'accent', 18)),
  widget: ({ th }) => ({ k: 'vector', from: [0, 0], start: clP(mulP(u2(th + 90), 1.5)), snap: 0.5 }),
  truth: ({ th }) => clP(mulP(u2(th), 2)),
  judge: (p, { th }) => { if (lenP(p) < 0.5) return { ok: false, err: 9 }; return aimJudge(aimErr([0, 0], u2(th), p), 10); },
  reveal: ({ th }) => [truthArrow([0, 0], mulP(u2(th), 2), 'allowed'), seg([0, 0], mulP(u2(th), -2), 'truth', 2, true)],
  hints: ({ th }) => {
    const row = mulP(u2(th - 90), 1.5);
    return [
      [box([-1.7, 2.55], 4.4, 0.6)],
      [arr([0, 0], row, 'hint', 'row')],
      lineWedges([0, 0], th, 15, 2.2),
      [note([2.6, -2.5], 'row · v = 0')],
    ];
  },
  misconceptions: [{ test: (p, { th }) => lenP(p) > 0.3 && aimErr([0, 0], u2(th + 90), p) < 15 * D, hint: () => [note([0, -2.5], 'that is the blocked way')] }],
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
      if (x === Q[0] && y === Q[1]) continue;
      const d = mulP(allowedDir(fam.row([x, y])), 0.32);
      segs.push(seg(subP([x, y], d), addP([x, y], d), 'given', 2));
    }
    return scene2([-3.8, -2.9, 3.8, 2.9], { k: 'grid', step: 1, role: 'fixed' }, ...segs, pt(Q, 'accent', 'Q', 7),
      txt([-2.2, 2.55], fam.lbl, 'given', 18));
  },
  widget: ({ f, Q }) => ({ k: 'point', start: clP(addP(Q, mulP(perpP(allowedDir(FIELD_FAM[f]!.row(Q))), 1.2))), snap: 0.1, through: Q }),
  truth: ({ f, Q }) => clP(addP(Q, mulP(allowedDir(FIELD_FAM[f]!.row(Q)), 1.2))),
  judge: (p, { f, Q }) => aimJudge(aimErr(Q, allowedDir(FIELD_FAM[f]!.row(Q)), p)),
  reveal: ({ f, Q }) => { const d = allowedDir(FIELD_FAM[f]!.row(Q)); return [seg(subP(Q, mulP(d, 0.9)), addP(Q, mulP(d, 0.9)), 'truth', 4)]; },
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

// @@END@@
void scene3; void ring3; void nudge3; void note3; void mark; void bracket; void nudge; void scramble; void sgn;
export type { El3, V3 };
