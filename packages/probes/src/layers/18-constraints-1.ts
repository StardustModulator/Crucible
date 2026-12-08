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
      xd = r() < 0.4 ? x0 : r.pick([[1, 0], [-1, 0], [0, 1], [0, -1]]).map((e, k) => x0[k]! + e);
      const res = subP(jt, mv2(GT, xd));
      if (xd.every((x) => Math.abs(x) <= 3) && Math.max(Math.abs(res[0]), Math.abs(res[1])) <= 3) break;
    }
    return { J, th, GT, xd };
  },
  scene: ({ J, th, GT, xd }) => scene2([-9.6, -4, 4, 4],
    ...miniGrid(-3.5, -3.5, 3.5, 3.5), arr([-3.5, 0], [3.7, 0], 'fixed', undefined, 1.5), arr([0, -3.5], [0, 3.7], 'fixed', undefined, 1.5),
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
    return [
      [box([-6.4, 3.4], 5.6, 0.7)],
      [note([-6.4, -2.6], 'finger − object')],
      [circ(res, 1.4, 'hint', false, true)],
      [arr([0, 0], jt, 'hint', 'J_h θ̇')],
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

interface RowFam { h: string; row: string; dy: string; wrong: [string, string][]; curve: (s: number) => V2; s0: number; s1: number; curve2?: (s: number) => V2 }
const ROW_FAMS: RowFam[] = [
  { h: 'y − x²', row: '[−2x, 1]', dy: '1', wrong: [['[2x, 1]', 'keep the minus sign'], ['[−x², 1]', 'differentiate, don’t copy'], ['[−2x, 0]', '∂h/∂y is 1 here']], curve: (s) => [s, s * s], s0: -1.6, s1: 1.6 },
  { h: 'y − x³', row: '[−3x², 1]', dy: '1', wrong: [['[3x², 1]', 'keep the minus sign'], ['[−x³, 1]', 'differentiate, don’t copy'], ['[−3x, 1]', 'power rule: 3x²']], curve: (s) => [s, s * s * s], s0: -1.35, s1: 1.35 },
  { h: 'x² + y² − 4', row: '[2x, 2y]', dy: '2y', wrong: [['[x², y²]', 'differentiate, don’t copy'], ['[2y, 2x]', 'x slot: ∂h/∂x'], ['[2x, −2y]', 'no minus sign here']], curve: (s) => [2 * Math.cos(s), 2 * Math.sin(s)], s0: 0, s1: 2 * PI },
  { h: 'xy − 1', row: '[y, x]', dy: 'x', wrong: [['[x, y]', 'x slot: ∂h/∂x'], ['[−y, x]', 'no minus sign here'], ['[xy, 0]', 'differentiate each slot']], curve: (s) => [s, 1 / s], s0: 0.4, s1: 2.6, curve2: (s) => [-s, -1 / s] },
  { h: 'x − sin y', row: '[1, −cos y]', dy: '−cos y', wrong: [['[1, cos y]', 'keep the minus sign'], ['[0, −cos y]', '∂h/∂x is 1 here'], ['[x, −sin y]', 'differentiate, don’t copy']], curve: (s) => [Math.sin(s), s], s0: -2.6, s1: 2.6 },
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
  hints: ({ f }) => [
    [box([2.9, 1.4], 3.6, 0.7)],
    [note([2.9, -2.1], 'row = ∂h/∂q')],
    [note([2.9, 2.4], '[∂h/∂x, ∂h/∂y]', 16)],
    [note([-2.2, -2.6], `∂h/∂y = ${ROW_FAMS[f]!.dy}`, 16)],
  ],
  misconceptions: [{ test: (p, { answer }) => p !== answer, hint: ({ f, options }, p) => [note([-2.2, 2.5], ROW_FAMS[f]!.wrong.find((w) => w[0] === options[p as number])?.[1] ?? 'differentiate each slot', 16)] }],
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

const SCALES: { lbl: string; s: number }[] = [{ lbl: 's = −2', s: -2 }, { lbl: 's = 3', s: 3 }, { lbl: 's = x² + 1', s: 2 }, { lbl: 's = −(1 + y²)', s: -1 }];
P.push(defineProbe<{ a: V2; k: number }, V2>({
  id: 'constraints.integrable-constraint/scaled-row', concept: 'constraints.integrable-constraint', pattern: 'place-point', prompt: 'Aim the allowed line for the scaled row.', difficulty: 2,
  generate: (r) => {
    let a: V2 = [1, 2];
    for (let t = 0; t < 40; t++) { a = [r.int(-2, 2), r.int(-2, 2)]; if (lenP(a) > 0 && a[0] !== a[1]) break; }
    return { a, k: r.int(0, SCALES.length - 1) };
  },
  scene: ({ a, k }) => {
    const Q: V2 = [-1, 0], s = SCALES[k]!.s, ah = unitP(a);
    return scene2([-4.2, -3, 4.2, 3], { k: 'grid', step: 1, role: 'fixed' }, pt(Q, 'given', undefined, 7),
      arr(Q, addP(Q, mulP(ah, 1.1)), 'fixed', 'a', 2.5), arr(Q, addP(Q, mulP(ah, 0.8 * s)), 'accent', 's·a', 3),
      txt([2.2, 2.55], `a = [${n(a[0])}, ${n(a[1])}]`, 'given', 18), txt([2.2, 1.9], SCALES[k]!.lbl, 'accent', 18), txt([2.2, -2.5], 'A = s(q)·a', 'given', 18));
  },
  widget: ({ a }) => ({ k: 'point', start: clP(addP([-1, 0], mulP(rotP(unitP(a), 45), 1.4))), snap: 0.1, through: [-1, 0] }),
  truth: ({ a }) => clP(addP([-1, 0], mulP(allowedDir(a), 1.4))),
  judge: (p, { a }) => aimJudge(aimErr([-1, 0], allowedDir(a), p)),
  reveal: ({ a }) => { const d = allowedDir(a); return [seg(addP([-1, 0], mulP(d, -2.2)), addP([-1, 0], mulP(d, 2.2)), 'truth', 3), truthText([2.2, -1.8], 'unchanged', 18)]; },
  hints: ({ a, k }) => [
    [ring(addP([-1, 0], mulP(unitP(a), 0.8 * SCALES[k]!.s)), 0.35)],
    [note([2.2, 1.2], 's ≠ 0: only scales', 15)],
    lineWedges([-1, 0], angOf(allowedDir(a)), 15, 1.6),
    [note([2.2, 0.5], 's(a·v) = 0 ⇔ a·v = 0', 15)],
  ],
  misconceptions: [{ test: (p, { a }) => aimErr([-1, 0], a, p) < 15 * D, hint: () => [note([0, -2.5], 'that is the row: blocked')] }],
}));

// ═════════════ 10. nonholonomic constraints ═════════════
type Side = 'turnroll' | 'semi' | 'slide' | 'none' | 'crab';
const rotP = (p: V2, deg: number): V2 => { const c = Math.cos(deg * D), s = Math.sin(deg * D); return [c * p[0] - s * p[1], s * p[0] + c * p[1]]; };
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
    case 'none': return [];
  }
}
const flag = (at: V2): El2[] => [seg(at, addP(at, [0, 0.8]), 'given', 2), poly([addP(at, [0, 0.8]), addP(at, [0.5, 0.65]), addP(at, [0, 0.5])], 'accent', true, 1.5, true), pt(at, 'given', undefined, 5)];
const SIDE_NOTE: Record<Side, string> = { turnroll: '', semi: '', slide: 'no sideways rolling', crab: 'motion must follow heading', none: 'turn first, then roll' };
P.push(defineProbe<{ th0: number; sd: number; options: Side[]; answer: number }, number>({
  id: 'constraints.nonholonomic-constraint/sidestep', concept: 'constraints.nonholonomic-constraint', pattern: 'pick-picture', prompt: 'How can the coin reach the flag?', difficulty: 3,
  generate: (r) => ({ th0: r.pick([0, 90]), sd: r.sign() * r.pick([2, 2.5]), ...shuffled(r, r.pick(['turnroll', 'semi'] as Side[]), ['slide', 'none', 'crab'] as Side[]) }),
  scene: ({ th0, sd }) => scene2([-4.2, -3.3, 4.2, 3.3], { k: 'grid', step: 1, role: 'fixed' }, ...diskTop([0, 0], th0, 0.6), ...flag(rotP([0, sd], th0)),
    txt([-2.6, 2.9], 'rolls, never slides', 'given', 16)),
  widget: ({ th0, sd, options }) => ({ k: 'choice', options: options.map((k) => {
    const mid = rotP([0.4, sd / 2], th0);
    return card([mid[0] - 2.1, mid[1] - 2.1, mid[0] + 2.1, mid[1] + 2.1], ...diskTop([0, 0], th0, 0.4, 'fixed', false), ...flag(rotP([0, sd], th0)),
      ...(k === 'none' ? [txt(th0 === 90 ? addP(mid, [0, 1.3]) : addP(mid, [1.0, 0]), 'can’t reach', 'accent', 20)] : sideEls(k, sd, th0)));
  }) }),
  truth: ({ answer }) => answer,
  reveal: ({ th0, sd, options, answer }) => sideEls(options[answer]!, sd, th0, 'truth'),
  hints: ({ th0, sd }) => [
    [ring(rotP([0.95, 0], th0), 0.45)],
    [note([2.4, -2.9], 'roll along heading', 15)],
    [note([-2.4, -2.9], 'heading can turn', 15)],
    diskTop([0, 0], th0 + 90 * Math.sign(sd), 0.6, 'hint'),
  ],
  misconceptions: [{ test: (p, { answer }) => p !== answer, hint: ({ options }, p) => [note([0, 2.3], SIDE_NOTE[options[p as number]!] || 'roll along heading', 16)] }],
}));

const NH: Sys[] = ['coin', 'skate', 'ballroll', 'cartwheel'], HOL: Sys[] = ['pend', 'rod', 'hoop', 'arm'];
P.push(defineProbe<{ kinds: Sys[] }, number[]>({
  id: 'constraints.nonholonomic-constraint/pick-systems', concept: 'constraints.nonholonomic-constraint', pattern: 'pick-picture', prompt: 'Pick every nonholonomic system.', difficulty: 2,
  generate: (r) => { const a = r.int(1, 3); return { kinds: r.shuffle([...r.shuffle([...NH]).slice(0, a), ...r.shuffle([...HOL]).slice(0, 4 - a)]) }; },
  scene: () => scene2([-5, -2.2, 5, 2.2], txt([0, 0.8], 'speeds tied', 'given', 26), txt([0, -0.4], 'places still free', 'given', 20)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(sysCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (NH.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([0, -1.6], kinds.filter((k) => NH.includes(k)).map((k) => SYS_NAME[k].split(' ').pop()).join(', '), 18)],
  hints: () => [
    [note([-3.2, 1.8], 'rolling or blade?', 15)],
    [note([3.2, 1.8], 'speed rule only', 15)],
    [note([-3.2, -1.8], 'rod: fixed distance', 15)],
    [note([3.2, -1.8], 'hoop: fixed shape', 15)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => HOL.includes(kinds[i]!)), hint: () => [note([0, 2.0], 'a fixed shape is holonomic')] },
    { test: (p, { kinds }) => kinds.some((k, i) => NH.includes(k) && !p.includes(i)), hint: () => [note([0, 2.0], 'rolling ties only the speeds')] },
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

P.push(defineProbe<{ A: number[]; lam: number }, V3>({
  id: 'constraints.pfaffian-constraint-forces/q-space-force', concept: 'constraints.pfaffian-constraint-forces', pattern: 'place-point', prompt: 'Place the tip of Γ = Aᵀλ.', difficulty: 3,
  generate: (r) => {
    const lam = r.pick([1, 2, -1]);
    let A = [1, 0, -1];
    for (let t = 0; t < 40; t++) {
      A = [0, 1, 2].map(() => (Math.abs(lam) === 2 ? r.int(-1, 1) : r.int(-2, 2)));
      if (A.filter((x) => x !== 0).length >= 2) break;
    }
    return { A, lam };
  },
  scene: ({ A, lam }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'arrow3', from: [0, 0, 0], to: [2.7, 0, 0], role: 'x', label: 'q₁' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 2.7, 0], role: 'y', label: 'q₂' }, { k: 'arrow3', from: [0, 0, 0], to: [0, 0, 2.7], role: 'z', label: 'q₃' },
    { k: 'segment3', a: [-2.5, 0, 0], b: [0, 0, 0], role: 'fixed', width: 1 }, { k: 'segment3', a: [0, -2.5, 0], b: [0, 0, 0], role: 'fixed', width: 1 }, { k: 'segment3', a: [0, 0, -2.5], b: [0, 0, 0], role: 'fixed', width: 1 },
    { k: 'text3', at: [-1.5, -1.5, 2.9], text: `A = [${A.map(n).join(', ')}]`, size: 18 },
    { k: 'text3', at: [-1.5, -1.5, 2.4], text: `λ = ${n(lam)}`, role: 'accent', size: 18 },
  ], { distance: 8, target: [0, 0, 0.3], yaw: 35, pitch: 25 }),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ A, lam }) => [A[0]! * lam, A[1]! * lam, A[2]! * lam],
  tolerance: 0.25,
  reveal: ({ A, lam }) => {
    const g: V3 = [A[0]! * lam, A[1]! * lam, A[2]! * lam];
    return [{ k: 'arrow3', from: [0, 0, 0], to: g, role: 'truth', width: 3, label: 'Γ' } as El3, { k: 'path3', pts: [[g[0], 0, 0], [g[0], g[1], 0], g], role: 'truth', width: 1.5 } as El3];
  },
  hints: ({ A, lam }) => [
    [ring3([0, 0, 0], 0.3)],
    [note3([1.5, -1.5, 2.0], 'Γ = Aᵀλ')],
    [nudge3([0, 0, 0], [A[0]! * lam || 0.001, 0, 0], `q₁: ${n(A[0]! * lam)}`)],
    [{ k: 'path3', pts: [[A[0]! * lam, 0, 0], [A[0]! * lam, A[1]! * lam, 0]], role: 'hint', width: 3 }, note3([A[0]! * lam, A[1]! * lam, -0.4], `q₂: ${n(A[1]! * lam)}`)],
  ],
  misconceptions: [
    { test: (p, { A, lam }) => Math.hypot(p[0] + A[0]! * lam, p[1] + A[1]! * lam, p[2] + A[2]! * lam) < 0.25, hint: () => [note3([0, 0, 3.4], 'mind the sign of λ')] },
    { test: (p, { A, lam }) => lam !== 1 && Math.hypot(p[0] - A[0]!, p[1] - A[1]!, p[2] - A[2]!) < 0.25, hint: () => [note3([0, 0, 3.4], 'scale the row by λ')] },
  ],
}));

// ═════════════ 12. d'Alembert: constraints do no work ═════════════
const RS_OPTS = ['rolling only', 'skidding only', 'both', 'neither'];
P.push(defineProbe<{ rollLeft: boolean; spin: boolean; options: string[]; answer: number }, number>({
  id: 'constraints.dalembert-principle/roll-vs-skid', concept: 'constraints.dalembert-principle', pattern: 'pick-picture', prompt: 'Where does the ground’s contact force work?', difficulty: 2,
  generate: (r) => ({ rollLeft: r() < 0.5, spin: r() < 0.4, ...shuffled(r, RS_OPTS[1]!, [RS_OPTS[0]!, RS_OPTS[2]!, RS_OPTS[3]!]) }),
  scene: ({ rollLeft, spin }) => {
    const xr = rollLeft ? -2.6 : 2.6, xs = -xr;
    return scene2([-5.4, -1.7, 5.4, 3.2], ...ground(-5.2, 5.2, 0),
      ...wheel(xr, 1), ...curl([xr, 1], 1.3, 120, 30), arr([xr + 0.2, 1], [xr + 1.4, 1], 'given', 'v'), arr([xr + 0.6, 0.12], [xr - 0.3, 0.12], 'accent', 'f', 2.5), txt([xr, -0.9], 'rolling', 'given', 17),
      ...wheel(xs, 1, 'given', 90), ...(spin ? curl([xs, 1], 1.3, 120, 30) : []), ...(spin ? [txt([xs, 2.7], 'v = 0', 'given', 15)] : [arr([xs + 0.2, 1], [xs + 1.4, 1], 'given', 'v')]),
      arr(spin ? [xs - 0.5, 0.12] : [xs + 0.5, 0.12], spin ? [xs + 0.5, 0.12] : [xs - 0.5, 0.12], 'accent', 'f', 2.5), txt([xs, -0.9], spin ? 'spinning out' : 'locked, skidding', 'given', 17));
  },
  widget: ({ options }) => ({ k: 'choice', options: options.map((s) => textCard(s, 20)) }),
  truth: ({ answer }) => answer,
  reveal: ({ rollLeft }) => [truthText([rollLeft ? 2.6 : -2.6, -1.4], 'does work', 18), truthText([rollLeft ? -2.6 : 2.6, -1.4], 'no work', 18)],
  hints: ({ rollLeft, spin }) => {
    const xr = rollLeft ? -2.6 : 2.6, xs = -xr;
    return [
      [ring([xr, 0], 0.4), ring([xs, 0], 0.4)],
      [note([0, 2.8], 'P = f · v_{contact}', 16)],
      [mark([xr, 0.0], 'v = 0')],
      [arr([xs - 0.4, -0.35], [xs + (spin ? -1.2 : 1.2) * 0.8 - 0.4, -0.35], 'hint', 'slips', 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, { options }) => options[p] === 'rolling only' || options[p] === 'both', hint: () => [note([0, 2.3], 'a rolling contact is still')] },
    { test: (p, { options }) => options[p] === 'neither', hint: () => [note([0, 2.3], 'the skid contact slides')] },
  ],
}));

type Wk = 'ballroll' | 'wire' | 'slope' | 'pend' | 'rough' | 'skid' | 'brake';
const WK_OK: Wk[] = ['ballroll', 'wire', 'slope', 'pend'], WK_NO: Wk[] = ['rough', 'skid', 'brake'];
const WK_NAME: Record<Wk, string> = { ballroll: 'rolling ball', wire: 'smooth wire', slope: 'smooth slope', pend: 'rod pendulum', rough: 'rough sliding', skid: 'skidding tire', brake: 'brake pad' };
function wkCard(k: Wk): Scene2 {
  const V = [-2.2, -1.9, 2.2, 1.9] as const, lbl = txt([0, -1.6], WK_NAME[k], 'given', 15);
  switch (k) {
    case 'ballroll': return sysCard('ballroll');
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
    for (let t = 0; t < 30; t++) { F = [r.int(-3, 3), r.int(-4, 3)]; if (F[1] !== 0 && lenP(F) >= 1) break; }
    return { w: r.int(2, 4), F };
  },
  scene: ({ w, F }) => scene2([-5, -4.6, 5, 4.6], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    seg([-5, 0], [5, 0], 'given', 4), circ([0, 0], 0.22, 'given', true),
    arr([0, 0], [0, -w], 'given', `mg = ${w}`), arr([0, 0], F, 'accent', 'F'),
    txt([-3.2, 4.1], 'wire: y = 0', 'given', 16), txt([3.0, 4.1], 'wire push ↑ ?', 'given', 16)),
  widget: () => ({ k: 'value', min: -4, max: 10, step: 1, start: -4, display: 'slider' }),
  truth: ({ w, F }) => w - F[1],
  reveal: ({ w, F }) => [truthArrow([0.15, 0], [0.15, (w - F[1]) * 0.5], `${n(w - F[1])}`), truthText([3.0, -4.1], `${w} − (${n(F[1])}) = ${n(w - F[1])}`, 18)],
  hints: ({ F }) => [
    [ring(F, 0.4)],
    [note([3.0, 3.3], 'wire cancels up-down', 15)],
    [note([-3.2, 3.3], 'only F_y matters', 15)],
    [arr([F[0], 0], F, 'hint', `F_y = ${n(F[1])}`)],
  ],
  misconceptions: [
    { test: (p, { w }) => p === w, hint: () => [note([0, -4.1], 'the push changes it too')] },
    { test: (p, { w, F }) => p === w + F[1], hint: () => [note([0, -4.1], 'pushing down loads the wire')] },
  ],
}));

// ═════════════ 14. constrained M, C, N equations ═════════════
type Term = 'grav' | 'push' | 'wire';
const TERMS = ['N(q)', 'F', 'Aᵀλ', 'M q̈'];
const TERM_OF: Record<Term, string> = { grav: 'N(q)', push: 'F', wire: 'Aᵀλ' };
const termArrows = (al: number): Record<Term, [V2, string]> => ({ grav: [[0, -1.7], 'weight'], push: [mulP(u2(al + 160), 1.6), 'hand'], wire: [mulP(u2(al + 90), 1.5), 'wire'] });
P.push(defineProbe<{ which: Term; al: number; options: string[]; answer: number }, number>({
  id: 'constraints.constrained-manipulator-form/which-term', concept: 'constraints.constrained-manipulator-form', pattern: 'pick-picture', prompt: 'Which term is the violet force?', difficulty: 2,
  generate: (r) => {
    const which = r.pick(['grav', 'push', 'wire'] as Term[]), o = r.shuffle([...TERMS]);
    return { which, al: r.pick([15, 25, -20, -30]), options: o, answer: o.indexOf(TERM_OF[which]) };
  },
  scene: ({ which, al }) => {
    const A = termArrows(al);
    return scene2([-5, -2.8, 5, 3.2], seg(mulP(u2(al), -4), mulP(u2(al), 4), 'given', 3), circ([0, 0], 0.22, 'given', true),
      ...(Object.keys(A) as Term[]).map((t) => arr([0, 0], A[t][0], t === which ? 'accent' : 'fixed', t === which ? `${A[t][1]} ?` : A[t][1], t === which ? 3.5 : 2.5)),
      txt([0, 2.7], 'M q̈ + C q̇ + N + Aᵀλ = F', 'given', 22));
  },
  widget: ({ options }) => ({ k: 'choice', options: options.map((s) => textCard(s, 28)) }),
  truth: ({ answer }) => answer,
  reveal: ({ which, al }) => [truthText(addP(termArrows(al)[which][0], [0.9, -0.3]), TERM_OF[which], 22)],
  hints: ({ which, al }) => [
    [box([0, 2.7], 7.6, 0.75)],
    [ring(termArrows(al)[which][0], 0.4)],
    [note([3.3, -2.3], which === 'grav' ? 'from a potential' : which === 'push' ? 'applied by you' : 'keeps A q̇ = 0', 16)],
    [note([-3.3, -2.3], which === 'grav' ? 'N holds ∂V/∂q' : which === 'push' ? 'right-hand side' : 'along A’s rows', 16)],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 'M q̈', hint: () => [note([0, -1.6], 'M q̈ is not a force')] }],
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
const RV: [number, number][] = [[1, 1], [1, 2], [2, 1], [2, 2], [3, 3]];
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
  reveal: ({ v }) => [truthPoint([-v * v, 0], n(-v * v)), truthText([6.5, 2.4], `−(ẋ² + ẏ²) = ${n(-v * v)}`, 18)],
  hints: ({ v }) => [
    [box([-6.5, 4.4], 4.4, 0.8)],
    [nudge([0, 1.3], [-3, 1.3], 'negative')],
    [bracket(Math.max(-10, -2 * v * v), 0)],
    [note([6.5, 3.2], 'd/dt: + ẋ² + ẏ² = 0', 16)],
  ],
  misconceptions: [
    { test: (p, { v }) => p === v * v, hint: () => [note([0, 6.9], 'inward: the sign is minus')] },
    { test: (p, { r: R, v }) => R !== 1 && Math.abs(p + (v * v) / R) < 0.5, hint: () => [note([0, 6.9], 'no r here: just speed²')] },
    { test: (p, { v }) => v !== 1 && p === -v, hint: () => [note([0, 6.9], 'square the speed')] },
  ],
}));

// ═════════════ 16. solving for the multipliers ═════════════
const AROWS: V2[] = [[0, 1], [1, 0], [0, 2], [2, 0], [1, 1], [1, -1]];
P.push(defineProbe<{ a: V2; m: number; F: V2 }, number>({
  id: 'constraints.multiplier-formula/bead-lambda', concept: 'constraints.multiplier-formula', pattern: 'set-value', prompt: 'How big is the multiplier λ?', difficulty: 3,
  generate: (r) => {
    let a: V2 = [0, 1], F: V2 = [1, 2];
    for (let t = 0; t < 60; t++) {
      a = r.pick(AROWS); F = [r.int(-3, 3), r.int(-3, 3)];
      const lam = dotP(a, F) / dotP(a, a);
      if (lam !== 0 && Math.abs(lam) <= 5.5 && Number.isInteger(lam * 2)) break;
    }
    return { a, m: r.int(1, 3), F };
  },
  scene: ({ a, m, F }) => {
    const d = allowedDir(a);
    return scene2([-5, -3.6, 5, 3.6], { k: 'grid', step: 1, role: 'fixed' }, seg(mulP(d, -5), mulP(d, 5), 'given', 3), circ([0, 0], 0.2, 'given', true),
      arr([0, 0], F, 'accent', 'F'),
      txt([-3.3, 3.15], `A = [${n(a[0])}, ${n(a[1])}]`, 'given', 18), txt([-3.3, 2.5], `M = ${m}·I`, 'given', 18),
      txt([3.2, 3.15], 'C = N = 0', 'given', 15), txt([3.2, 2.5], 'Ȧ q̇ = 0', 'given', 15),
      txt([-3.0, -3.15], 'λ = (AM⁻¹Aᵀ)⁻¹AM⁻¹F', 'given', 17));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: -6, display: 'slider' }),
  truth: ({ a, F }) => cl(dotP(a, F) / dotP(a, a)),
  reveal: ({ a, F }) => { const lam = dotP(a, F) / dotP(a, a); return [truthArrow([0, 0], clP(mulP(a, lam)), 'Aᵀλ'), truthText([3.2, -2.4], `λ = ${n(cl(lam))}`, 20)]; },
  hints: ({ a, F }) => [
    [box([-3.0, -3.15], 3.6, 0.7)],
    [note([-3.3, 1.8], 'the m cancels', 15)],
    [note([3.2, 1.8], `A F = ${n(dotP(a, F))}`, 16)],
    [note([3.2, 1.2], `A Aᵀ = ${n(dotP(a, a))}`, 16)],
  ],
  misconceptions: [
    { test: (p, { a, m, F }) => m !== 1 && Math.abs(p - dotP(a, F) / dotP(a, a) / m) < 0.26, hint: () => [note([0, -2.4], 'M⁻¹ appears twice: cancels')] },
    { test: (p, { a, F }) => dotP(a, a) !== 1 && Math.abs(p - dotP(a, F)) < 0.26, hint: () => [note([0, -2.4], 'divide by A Aᵀ')] },
    { test: (p, { a, F }) => Math.abs(p + dotP(a, F) / dotP(a, a)) < 0.26, hint: () => [note([0, -2.4], 'Aᵀλ matches F’s part')] },
  ],
}));

P.push(defineProbe<{ a1: V2; a2: V2 }, number>({
  id: 'constraints.multiplier-formula/dependent-rows', concept: 'constraints.multiplier-formula', pattern: 'set-value', prompt: 'How big is det(A M⁻¹ Aᵀ)?', difficulty: 3,
  generate: (r) => {
    let a1: V2 = [1, 1], a2: V2 = [2, 2];
    for (let t = 0; t < 60; t++) {
      a1 = [r.int(-2, 2), r.int(-2, 2)];
      if (lenP(a1) === 0) continue;
      if (r() < 0.5) { const c = r.pick([-1, 2, -2]); a2 = [a1[0] * c, a1[1] * c]; }
      else a2 = [r.int(-2, 2), r.int(-2, 2)];
      const cr = Math.abs(a1[0] * a2[1] - a1[1] * a2[0]);
      if (lenP(a2) > 0 && Math.max(...a2.map(Math.abs)) <= 3 && cr <= 5) break;
    }
    return { a1, a2 };
  },
  scene: ({ a1, a2 }) => scene2([-4.6, -4, 4.6, 4], { k: 'grid', step: 1, role: 'fixed' },
    arr([0, 0], a1, 'accent', 'a₁'), arr([0, 0], a2, 'accent', 'a₂'),
    txt([-3.2, 3.5], 'A = [a₁; a₂]', 'given', 18), txt([3.4, 3.5], 'M = I', 'given', 18)),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, start: 30, display: 'slider' }),
  truth: ({ a1, a2 }) => (a1[0] * a2[1] - a1[1] * a2[0]) ** 2,
  reveal: ({ a1, a2 }) => { const d = (a1[0] * a2[1] - a1[1] * a2[0]) ** 2; return [truthText([0, -3.5], d === 0 ? 'det = 0: no inverse' : `det = ${d}`, 20)]; },
  hints: ({ a1, a2 }) => [
    [ring(a1, 0.35), ring(a2, 0.35)],
    [note([3.0, -3.5], 'det = area²', 17)],
    [poly([[0, 0], a1, addP(a1, a2), a2], 'hint', true, 1.5, true)],
    [note([-3.0, -3.5], `area = |${n(a1[0])}·${n(a2[1])} − ${n(a1[1])}·${n(a2[0])}|`, 15)],
  ],
  misconceptions: [
    { test: (p, { a1, a2 }) => { const c = Math.abs(a1[0] * a2[1] - a1[1] * a2[0]); return c > 1 && p === c; }, hint: () => [note([0, 2.8], 'square the area')] },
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
  reveal: ({ phi }) => { const b = mulP(u2(phi - 90), 2); return [truthArrow(b, mulP(b, 2), 'A'), truthArrow(b, mulP(b, 0.45), 'rod force')]; },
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

// ═════════════ 18. rod tension from λ ═════════════
const LV: [number, number][] = [[1, 1], [1, 2], [1, 3], [2, 2], [2, 4], [0.5, 1], [0.5, 2]];
P.push(defineProbe<{ l: number; v: number; s: number }, number>({
  id: 'constraints.rod-tension/bottom-tension', concept: 'constraints.rod-tension', pattern: 'set-value', prompt: 'How big is the rod tension here?', difficulty: 2,
  generate: (r) => { const [l, v] = r.pick(LV); return { l, v, s: r.sign() }; },
  scene: ({ l, v, s }) => scene2([-4.4, -2.6, 4.4, 3.6],
    seg([-1, 3.2], [1, 3.2], 'fixed', 4), seg([0, 3.2], [0, 0.5], 'given', 3), circ([0, 0.5], 0.25, 'given', true),
    { k: 'arc', c: [0, 3.2], r: 2.7, a0: -115 * D, a1: -65 * D, role: 'fixed', dash: true },
    arr([s * 0.3, 0.5], [s * 1.6, 0.5], 'accent', `v = ${v}`), arr([0, 0.2], [0, -1.2], 'given', 'mg = 10'),
    txt([1.2, 2.0], `l = ${l}`, 'given', 17), txt([-3.0, 3.2], 'm = 1, g = 10', 'given', 15), txt([3.0, -2.2], 'T = ?', 'accent', 20)),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, start: 0, display: 'slider' }),
  truth: ({ l, v }) => 10 + (v * v) / l,
  reveal: ({ l, v }) => [truthArrow([0, 0.75], [0, 0.75 + (10 + (v * v) / l) / 12], 'T'), truthText([-2.6, -1.6], `10 + ${n((v * v) / l)} = ${n(10 + (v * v) / l)}`, 18)],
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
    [mark([-3, cl(Math.cos(th0 * D))]), mark([3, cl(Math.cos(th0 * D))]), note([2.2, 0.5 + Math.cos(th0 * D)], 'ends: v = 0', 14)],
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
    arr([0.3, 2.2], [1.6, 2.2], 'accent', 'v = ?'), arr([0, 1.9], [0, 0.9], 'given', 'mg'),
    txt([-1.0, 1.1], `l = ${l}`, 'given', 17), txt([-3.0, -2.4], 'g = 10', 'given', 16), txt([3.0, -2.4], 'T = 0', 'given', 16)),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, start: 8, display: 'slider' }),
  truth: ({ l }) => cl(Math.sqrt(10 * l)),
  reveal: ({ l }) => [truthText([0, -1.2], `v = √(g l) = ${n(cl(Math.sqrt(10 * l)))}`, 20)],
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
  reveal: ({ phi, s }) => { const b = bobAt(phi); return [truthArrow(b, addP(b, mulP(u2(phi), -1.5 * s)), 'δq'), truthText([3.2, -1.9], 'also allowed', 18)]; },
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
P.push(defineProbe<{ al: number; kinds: Fk[] }, number[]>({
  id: 'constraints.virtual-work/pick-zero', concept: 'constraints.virtual-work', pattern: 'pick-picture', prompt: 'Pick every force with zero virtual work.', difficulty: 2,
  generate: (r) => { const a = r.int(1, 2); return { al: r.pick(TILTS), kinds: r.shuffle([...r.shuffle([...FK_OK]).slice(0, a), ...r.shuffle([...FK_NO]).slice(0, 4 - a)]) }; },
  scene: ({ al }) => scene2([-5, -2.6, 5, 2.6], ...wireEls(al, 3), arr([0, 0], mulP(u2(al), 1.4), 'given', 'δq'), txt([3.4, 2.1], 'δW = F · δq', 'given', 20)),
  widget: ({ al, kinds }) => ({ k: 'pick', options: kinds.map((k) => card([-2, -2, 2, 2], ...wireEls(al), arr([0, 0], mulP(u2(al), 0.9), 'given', 'δq', 2), arr([0, 0], fkVec(k, al), 'accent', 'F'))) }),
  truth: ({ kinds }) => kinds.map((k, i) => (FK_OK.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ al }) => [seg(mulP(u2(al + 90), -2), mulP(u2(al + 90), 2), 'truth', 3), truthText([3.4, -2.1], 'only ⊥ forces', 18)],
  hints: ({ al }) => [
    [ring(mulP(u2(al), 1.4), 0.4)],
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
P.push(defineProbe<{ dq: V2; s: number; w: number }, number>({
  id: 'constraints.virtual-work/gravity-uphill', concept: 'constraints.virtual-work', pattern: 'place-point', prompt: 'Place gravity’s virtual work on the line.', difficulty: 2,
  generate: (r) => ({ dq: r.pick(SLOPES), s: r.sign(), w: r.int(1, 3) }),
  scene: ({ dq, s, w }) => {
    const B: V2 = [-s * 1.2, 4.8], d: V2 = [s * dq[0], dq[1]], u = unitP(d);
    return scene2([-10.8, -2.2, 10.8, 8.4], { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' },
      ...miniGrid(-5, 1.6, 5, 8.0), seg(addP(B, mulP(u, -3.5)), addP(B, mulP(u, 4.2)), 'given', 3), circ(B, 0.2, 'given', true),
      arr(B, addP(B, d), 'given', 'δq'), arr(B, addP(B, [0, -w]), 'accent', `mg = ${w}`),
      txt([7.6, 6.8], 'gravity’s δW', 'given', 18), txt([7.6, 6.0], 'uphill δq', 'given', 16));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'numberline' }),
  truth: ({ dq, w }) => -w * dq[1],
  reveal: ({ dq, w }) => [truthPoint([-w * dq[1], 0], n(-w * dq[1])), truthText([7.6, 4.6], `(−${w})(${dq[1]}) = ${n(-w * dq[1])}`, 17)],
  hints: ({ dq, s, w }) => {
    const B: V2 = [-s * 1.2, 4.8];
    return [
      [ring(addP(B, [s * dq[0], dq[1]]), 0.4)],
      [nudge([0, 1.1], [-3, 1.1], 'uphill: negative')],
      [bracket(-w * dq[1] - 2, Math.min(0, -w * dq[1] + 2))],
      [note([7.6, 4.6], `(0)(${n(s * dq[0])}) + (−${w})(${dq[1]})`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { dq, w }) => p === w * dq[1], hint: () => [note([-7.6, 6.8], 'gravity resists going up')] },
    { test: (p, { dq, w }) => dq[0] !== dq[1] && p === -w * dq[0], hint: () => [note([-7.6, 6.8], 'only the rise counts')] },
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
    txt([2.9, 1.8], `A = [${n(LDA[k]!.A[0])}, ${n(LDA[k]!.A[1])}]`, 'given', 20), txt([2.9, 0.6], 'E = d/dt ∂L/∂q̇ − ∂L/∂q − Υ', 'given', 13), txt([2.9, -0.4], 'E · δq = 0', 'given', 18)),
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

P.push(defineProbe<{ blk: string; options: string[]; answer: number }, number>({
  id: 'constraints.lagrange-dalembert/no-constraints', concept: 'constraints.lagrange-dalembert', pattern: 'pick-picture', prompt: 'Remove the wire. What do the equations become?', difficulty: 2,
  generate: (r) => { const blk = r.pick(['E_x = 0 only', 'E_y = 0 only']); return { blk, ...shuffled(r, 'E = 0', ['E · q̇ = 0', blk, 'E = Aᵀλ']) }; },
  scene: () => scene2([-5, -2.6, 5, 2.6], seg([-3.5, -1.2], [1.5, 1.2], 'fixed', 3, true), txt([-1, 0.9], '✗', 'accent', 30), circ([-1, 0], 0.22, 'given', true),
    txt([3.3, 1.2], 'E · δq = 0', 'given', 22), txt([3.3, 0.1], 'no constraints', 'given', 16)),
  widget: ({ options }) => ({ k: 'choice', options: options.map((s) => textCard(s, 24)) }),
  truth: ({ answer }) => answer,
  reveal: () => [truthText([3.3, -1.2], 'Lagrange again', 18)],
  hints: () => [
    [ring([-1, 0], 1.4)],
    [note([3.3, -1.0], 'δq now free', 16)],
    [0, 60, 120, 180, 240, 300].map((a) => arr([-1, 0], addP([-1, 0], mulP(u2(a), 1.1)), 'hint', undefined, 2)),
    [note([3.3, -1.9], 'every δq ⇒ each E_i', 15)],
  ],
  misconceptions: [
    { test: (p, { options }) => options[p] === 'E · q̇ = 0', hint: () => [note([0, 2.2], 'every δq, not just q̇')] },
    { test: (p, { options }) => options[p] === 'E = Aᵀλ', hint: () => [note([0, 2.2], 'no rows of A left')] },
    { test: (p, { options, blk }) => options[p] === blk, hint: () => [note([0, 2.2], 'the other slot is free')] },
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
      if (lenP(v) === 0 || Math.abs(v[0] * w[1] - v[1] * w[0]) < 1) continue;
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
  reveal: ({ pair }) => [truthText([-2.6, -2.3], `det = 0 for ${PAIR_LBL[pair]}`, 17)],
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
type RedSys = 'disk' | 'skate' | 'pend' | 'pair';
const RED: Record<RedSys, { n: number; k: number; q: string; eqs: string[]; pic: El2[] }> = {
  disk: { n: 4, k: 2, q: 'q = (x, y, θ, φ)', eqs: ['ẋ = ρ cos θ φ̇', 'ẏ = ρ sin θ φ̇'], pic: [...ground(-4.8, -1.2, -1.6), circ([-3, -0.6], 1.0, 'given', true), seg([-3, -0.6], [-2.4, 0.2], 'given', 1.5), ...curl([-3, -0.6], 1.3, 150, 40)] },
  skate: { n: 3, k: 1, q: 'q = (x, y, θ)', eqs: ['ẋ sin θ = ẏ cos θ'], pic: [rect(-4.8, -1.6, -1.2, -1.0, 'fixed'), blade([-3, -0.8], 20, 2.8), arr([-1.7, -0.32], [-1.0, -0.07], 'given')] },
  pend: { n: 2, k: 1, q: 'q = (x, y)', eqs: ['x ẋ + y ẏ = 0'], pic: [seg([-3.8, 1.2], [-2.2, 1.2], 'fixed', 4), seg([-3, 1.2], [-2.2, -1.0], 'given', 3), circ([-2.2, -1.0], 0.22, 'given', true)] },
  pair: { n: 4, k: 1, q: 'q = (x₁, y₁, x₂, y₂)', eqs: ['Δp · Δṗ = 0'], pic: [circ([-4, -0.8], 0.22, 'given', true), circ([-2, 0.6], 0.22, 'given', true), seg([-4, -0.8], [-2, 0.6], 'given', 4)] },
};
P.push(defineProbe<{ s: RedSys }, number>({
  id: 'constraints.reduced-equations/count-systems', concept: 'constraints.reduced-equations', pattern: 'count', prompt: 'How many second-order equations remain?', difficulty: 2,
  generate: (r) => ({ s: r.pick(['disk', 'skate', 'pend', 'pair'] as RedSys[]) }),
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
  ],
}));

const coefTxt = (c: number) => `E₁ ${c < 0 ? '−' : '+'} ${Math.abs(c) === 1 ? '' : n(Math.abs(c))}E₂ = 0`;
P.push(defineProbe<{ a1: number; a2: number; options: number[]; answer: number }, number>({
  id: 'constraints.reduced-equations/carry-matrix', concept: 'constraints.reduced-equations', pattern: 'pick-picture', prompt: 'Pick the reduced equation for this A.', difficulty: 3,
  generate: (r) => {
    let a1 = 2, a2 = 1, cs: number[] = [];
    for (let t = 0; t < 60; t++) {
      a1 = r.sign() * r.int(1, 3); a2 = r.sign() * r.pick([1, 2, 4]);
      cs = [-a1 / a2, a1 / a2, -a2 / a1, -a1 * a2].map(cl);
      if (new Set(cs).size === 4 && cs.every((c) => Math.abs(c) <= 8 && Number.isInteger(c * 4))) break;
    }
    return { a1, a2, ...shuffled(r, cs[0]!, cs.slice(1)) };
  },
  scene: ({ a1, a2 }) => scene2([-5, -2.6, 5, 2.6],
    txt([0, 1.9], `A = [${n(a1)}, ${n(a2)}]`, 'given', 24), txt([-2.4, 0.8], 'q = (q₁, q₂)', 'given', 17), txt([2.4, 0.8], 'E = (E₁, E₂)', 'given', 17),
    txt([0, -0.4], 'δq₂ = −A₂⁻¹A₁ δq₁', 'given', 18), txt([0, -1.5], 'E · δq = 0', 'given', 18)),
  widget: ({ options }) => ({ k: 'choice', options: options.map((c) => textCard(coefTxt(c), 22)) }),
  truth: ({ answer }) => answer,
  reveal: ({ options, answer }) => [truthText([0, -2.3], coefTxt(options[answer]!), 20)],
  hints: ({ a1, a2 }) => [
    [box([0, 1.9], 3.6, 0.7)],
    [note([-3.4, -1.5], 'take δq₁ = 1', 15)],
    [note([3.4, -1.5], `δq₂ = ${n(cl(-a1 / a2))}`, 16)],
    [note([0, -2.3], 'E₁·1 + E₂·δq₂ = 0', 16)],
  ],
  misconceptions: [
    { test: (p, { a1, a2, options }) => options[p] === cl(a1 / a2), hint: () => [note([0, 2.5], 'keep the minus sign')] },
    { test: (p, { a1, a2, options }) => options[p] === cl(-a2 / a1), hint: () => [note([0, 2.5], 'A₂ goes underneath')] },
  ],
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

P.push(defineProbe<{ spin: boolean; dth: number; k: number; th: number }, number>({
  id: 'constraints.rolling-disk-constraints/spin-distance', concept: 'constraints.rolling-disk-constraints', pattern: 'set-value', prompt: 'How far does the center travel?', difficulty: 2,
  generate: (r) => ({ spin: r() < 0.5, dth: r.pick([90, 180, 270]), k: r.pick([0, 1, 2, 4]), th: 30 * r.int(0, 11) }),
  scene: ({ spin, dth, k, th }) => {
    const R = ROLLS[k]!;
    return scene2([-4.6, -3, 4.6, 3], { k: 'grid', step: 1, role: 'fixed' }, ...diskTop([0, 0], th, R.rho),
      ...(spin ? curl([0, 0], R.rho + 0.4, th + 20, th + 20 + Math.min(dth, 300)) : []),
      txt([-3.0, 2.6], `ρ = ${n(R.rho)}`, 'given', 18),
      txt([3.0, 2.6], spin ? `θ turns ${dth}°` : `rolls ${R.lbl} turn`, 'accent', 18), txt([3.0, 2.0], spin ? 'φ̇ = 0' : 'θ̇ = 0', 'accent', 16),
      txt([-3.0, -2.0], 'ẋ = ρ cos θ φ̇', 'given', 15), txt([-3.0, -2.6], 'ẏ = ρ sin θ φ̇', 'given', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.25, start: 8, display: 'slider' }),
  truth: ({ spin, k }) => (spin ? 0 : cl(ROLLS[k]!.rho * ROLLS[k]!.turns * 2 * PI)),
  tolerance: 0.15,
  reveal: ({ spin, k, th }) => { const d = spin ? 0 : ROLLS[k]!.rho * ROLLS[k]!.turns * 2 * PI; return d === 0 ? [truthPoint([0, 0], 'stays put')] : [truthArrow([0, 0], mulP(u2(th), Math.min(d, 2.8)), `${n(cl(d))}`)]; },
  hints: ({ spin, k }) => [
    [box([-3.0, -2.3], 3.0, 1.2)],
    [note([3.0, -2.0], 'travel needs φ̇', 15)],
    [note([3.0, -2.6], 'distance = ρ |Δφ|', 15)],
    [note([0, -1.3], spin ? 'Δφ = 0' : `Δφ = ${ROLLS[k]!.lbl}·2π`, 16)],
  ],
  misconceptions: [
    { test: (p, { spin }) => spin && p > 0.2, hint: () => [note([0, 1.4], 'spinning alone: no travel')] },
    { test: (p, { spin, k }) => !spin && ROLLS[k]!.rho !== 1 && Math.abs(p - ROLLS[k]!.turns * 2 * PI) < 0.2, hint: () => [note([0, 1.4], 'multiply by ρ')] },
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
      if (Number.isInteger(tau) && tau <= 12 && tau / I <= 12) break;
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

P.push(defineProbe<{ ringS: boolean; m: number; rho: number }, number>({
  id: 'constraints.rolling-disk-dynamics/double-radius', concept: 'constraints.rolling-disk-dynamics', pattern: 'set-value', prompt: 'Radius doubles. How big is I_eff now?', difficulty: 3,
  generate: (r) => ({ ringS: r() < 0.5, m: r.pick([1, 2]), rho: r.pick([0.5, 1]) }),
  scene: ({ ringS, m, rho }) => {
    const Ie = ((ringS ? 1 : 0.5) + 1) * m * rho * rho;
    return scene2([-5.4, -2.4, 5.4, 3.6], ...ground(-5.2, 1.6, -1.6),
      circ([-3.6, -1.6 + 0.8], 0.8, 'given', !ringS), ...(ringS ? [circ([-3.6, -0.8], 0.7, 'given')] : []), arr([-3.6, -0.8], [-2.8, -0.8], 'given', `ρ = ${n(rho)}`, 2),
      circ([-0.6, 0.0], 1.6, 'given', false, true), arr([-0.6, 0.0], [1.0, 0.0], 'accent', '2ρ', 2),
      { k: 'bar', x: 3.0, h: Ie * 0.2, w: 0.6, y0: -1.6, role: 'fixed', label: `${n(Ie)}` },
      txt([3.0, 3.2], 'I_eff = I + mρ²', 'given', 18), txt([3.0, 2.5], ringS ? 'thin ring: I = mρ²' : 'disk: I = ½mρ²', 'given', 15), txt([3.0, 1.9], `m = ${m}`, 'given', 15), txt([3.0, -2.1], 'old I_eff', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 24, step: 0.5, start: 24, display: 'slider' }),
  truth: ({ ringS, m, rho }) => cl(4 * ((ringS ? 1 : 0.5) + 1) * m * rho * rho),
  reveal: ({ ringS, m, rho }) => { const Ie = 4 * ((ringS ? 1 : 0.5) + 1) * m * rho * rho; return [{ k: 'bar', x: 4.4, h: Ie * 0.2, w: 0.6, y0: -1.6, role: 'truth', label: n(cl(Ie)) }, truthText([0, -2.1], '× 4', 20)]; },
  hints: ({ ringS, m, rho }) => {
    const Ie = ((ringS ? 1 : 0.5) + 1) * m * rho * rho;
    return [
      [ring([-2.8, -0.8], 0.45)],
      [note([-1.6, 2.6], 'both terms ∝ ρ²', 15)],
      [note([-1.6, 3.2], `between ${n(2 * Ie)} and ${n(8 * Ie)}`, 15)],
      [note([-0.6, -0.8], '(2ρ)² = 4ρ²', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { ringS, m, rho }) => Math.abs(p - 2 * ((ringS ? 1 : 0.5) + 1) * m * rho * rho) < 0.26, hint: () => [note([0, 1.4], 'ρ appears squared')] },
    { test: (p, { ringS, m, rho }) => Math.abs(p - 8 * ((ringS ? 1 : 0.5) + 1) * m * rho * rho) < 0.26, hint: () => [note([0, 1.4], 'squared, not cubed')] },
  ],
}));

// ═════════════ 26. second-order plus first-order split ═════════════
type Run = 'straight' | 'arc' | 'corner' | 'back';
const runTh = (k: Run, t: number, sg: number) => (k === 'arc' ? sg * PI * t : k === 'corner' ? sg * (PI / 2) * Math.min(1, Math.max(0, (t - 0.4) / 0.2)) : 0);
const runPhi = (k: Run, t: number) => (k === 'back' ? (t < 0.5 ? 5 * t : 5 - 5 * t) : k === 'corner' ? (t < 0.4 ? 5 * t : t < 0.6 ? 2 : 2 + 5 * (t - 0.6)) : 4 * t);
/** Floor path for a run: Euler steps of ẋ = ρ cos θ φ̇, ẏ = ρ sin θ φ̇ (ρ = 1), heading θ0 + θ(t). */
const runPath = (k: Run, th0: number, sg: number): V2[] => {
  const N = 40, pts: V2[] = [[0, 0]];
  for (let i = 0; i < N; i++) {
    const t = i / N, dphi = runPhi(k, (i + 1) / N) - runPhi(k, t), th = th0 * D + runTh(k, t + 0.5 / N, sg);
    const p = pts[pts.length - 1]!; pts.push([p[0] + Math.cos(th) * dphi, p[1] + Math.sin(th) * dphi]);
  }
  return pts;
};
function runCard(k: Run, th0: number, sg: number, role: Role = 'accent'): Scene2 {
  const ps = runPath(k, th0, sg), xs = ps.map((p) => p[0]), ys = ps.map((p) => p[1]);
  const cx = (Math.min(...xs) + Math.max(...xs)) / 2, cy = (Math.min(...ys) + Math.max(...ys)) / 2, sc = 3.0 / Math.max(2.4, Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys));
  const q = ps.map((p): V2 => [(p[0] - cx) * sc, (p[1] - cy) * sc]);
  const end = q[q.length - 1]!, pre = q[q.length - 4]!;
  const extra: El2[] = [];
  if (k === 'back') {
    const mid = q[10]!, mid2 = q[30]!, d = unitP(subP(q[20]!, q[0]!)), o = mulP(perpP(d), 0.2);
    extra.push(arr(addP(mid, o), addP(addP(mid, o), mulP(d, 0.5)), role, undefined, 2), arr(subP(mid2, o), subP(subP(mid2, o), mulP(d, 0.5)), role, undefined, 2));
  } else extra.push(arr(pre, end, role, undefined, 2.5));
  return card([-2, -2, 2, 2], poly(q, role, false, 3), pt(q[0]!, 'given', undefined, 6), ...extra);
}
const RUN_NOTE: Record<Run, string> = { straight: 'heading never turns', arc: 'heading turns steadily', corner: 'turns while φ waits', back: 'φ runs backwards' };
const RUN_FEAT: Record<Run, [V2, V2]> = { straight: [[0, 1.6], [0, -1.8]], arc: [[0, 1.6], [0, -1.8]], corner: [[-0.4, 1.6], [-0.4, -1.8]], back: [[0, 1.6], [2.0, -1.6]] };
P.push(defineProbe<{ kind: Run; th0: number; sg: number; options: Run[]; answer: number }, number>({
  id: 'constraints.second-plus-first-order/plots-to-path', concept: 'constraints.second-plus-first-order', pattern: 'pick-picture', prompt: 'Which floor path do these plots give?', difficulty: 3,
  generate: (r) => { const all: Run[] = ['straight', 'arc', 'corner', 'back'], kind = r.pick(all), o = r.shuffle([...all]); return { kind, th0: r.pick([0, 90]), sg: r.sign(), options: o, answer: o.indexOf(kind) }; },
  scene: ({ kind, sg }) => {
    const T = (t: number) => -4 + 8 * t;
    const thY = (t: number) => 1.6 + 0.35 * runTh(kind, t, sg), phY = (t: number) => -2.7 + 0.42 * runPhi(kind, t);
    const S = (f: (t: number) => number) => Array.from({ length: 41 }, (_, i): V2 => [T(i / 40), f(i / 40)]);
    return scene2([-5.2, -3.2, 5.2, 3.2],
      arr([-4, 1.6], [4.4, 1.6], 'fixed', undefined, 1.5), arr([-4, 0.3], [-4, 2.9], 'fixed', undefined, 1.5), txt([-4.6, 2.7], 'θ', 'given', 18), txt([-4.6, 1.6], 'θ₀', 'fixed', 13), txt([4.6, 1.3], 't', 'fixed', 14),
      arr([-4, -2.7], [4.4, -2.7], 'fixed', undefined, 1.5), arr([-4, -2.7], [-4, -0.4], 'fixed', undefined, 1.5), txt([-4.6, -0.6], 'φ', 'given', 18), txt([4.6, -3.0], 't', 'fixed', 14),
      poly(S(thY), 'accent', false, 3), poly(S(phY), 'accent', false, 3));
  },
  widget: ({ options, th0, sg }) => ({ k: 'choice', options: options.map((k) => runCard(k, th0, sg)) }),
  truth: ({ answer }) => answer,
  reveal: ({ kind }) => [truthText([2.2, 0.3], kind === 'straight' ? 'straight line' : kind === 'arc' ? 'half circle' : kind === 'corner' ? 'right-angle corner' : 'out and back', 18)],
  hints: ({ kind }) => [
    [box([0, 1.6], 8.8, 2.4)],
    [note([2.2, 0.3], 'θ: heading, φ: roll', 15)],
    RUN_FEAT[kind].map((p) => ring(p, 0.6)),
    [note([-2.2, 0.3], RUN_NOTE[kind], 15)],
  ],
  misconceptions: [{ test: (p, { answer }) => p !== answer, hint: () => [note([0, -0.3], 'match heading and rolling')] }],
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
const SAFE_TILES = ['L, no constraints', 'project on δq', 'add constraints', 'solve for q(t)'];
P.push(defineProbe<{ shown: number[] }, number[]>({
  id: 'constraints.substitution-mistake/safe-order', concept: 'constraints.substitution-mistake', pattern: 'order-steps', prompt: 'Put the safe derivation in order.', difficulty: 2,
  generate: (r) => ({ shown: scramble(r, 4) }),
  scene: () => scene2([-5, -2.4, 5, 2.4], ...ground(-4.6, -1.4, -1.4), circ([-3, -0.4], 1.0, 'given', true), seg([-3, -0.4], [-2.3, 0.3], 'given', 1.5), ...curl([-3, -0.4], 1.3, 150, 40),
    txt([2.2, 1.2], 'rolling coin', 'given', 18), txt([2.2, 0.2], 'L = T − V', 'given', 20), txt([2.2, -0.8], 'safe order?', 'accent', 18)),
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
P.push(defineProbe<{ kinds: Rec[] }, number[]>({
  id: 'constraints.substitution-mistake/pick-recipes', concept: 'constraints.substitution-mistake', pattern: 'pick-picture', prompt: 'Pick every safe recipe for the coin.', difficulty: 3,
  generate: (r) => { const a = r.int(1, 2); return { kinds: r.shuffle([...r.shuffle([...REC_OK]).slice(0, a), ...r.shuffle([...REC_NO]).slice(0, 4 - a)]) }; },
  scene: () => scene2([-5, -2.2, 5, 2.2], txt([0, 0.9], 'rolling coin', 'given', 22), txt([0, -0.3], 'ṡ = −aᵀ(r) ṙ', 'accent', 20), txt([0, -1.3], 'safe recipes?', 'given', 16)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(recCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (REC_OK.includes(k) ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([0, -1.9], 'constraints last', 18)],
  hints: () => [
    [note([-3.3, 1.7], 'substitution drops terms', 14)],
    [note([3.3, 1.7], 'Γ must appear', 15)],
    [note([-3.3, -1.7], 'δq or Aᵀλ', 15)],
    [note([3.3, -1.7], 'plain Lagrange ignores Γ', 14)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'subst' || kinds[i] === 'lcsim'), hint: () => [note([0, 1.9], 'L_c drops real terms')] },
    { test: (p, { kinds }) => p.some((i) => kinds[i] === 'plain'), hint: () => [note([0, 1.9], 'plain Lagrange ignores Γ')] },
    { test: (p, { kinds }) => kinds.some((k, i) => REC_OK.includes(k) && !p.includes(i)), hint: () => [note([0, 1.9], 'multipliers are safe too')] },
  ],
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

P.push(defineProbe<{ c: number; rd: number }, number[]>({
  id: 'constraints.spurious-terms/error-vs-p', concept: 'constraints.spurious-terms', pattern: 'sketch-curve', prompt: 'Sketch the error as ∂L/∂ṡ slides.', difficulty: 3,
  generate: (r) => {
    let c = 1, rd = 1;
    for (let t = 0; t < 40; t++) { c = r.pick([-3, -2, -1, 1, 2, 3]); rd = r.pick([-1, 1, 2]); if (Math.abs(c * rd) <= 3) break; }
    return { c, rd };
  },
  scene: ({ c, rd }) => {
    const k = c * rd, sc = 2.5 / (2 * Math.abs(k) + 1);
    return scene2([-6, -3.2, 6, 3.4],
      arr([-2.2, 0], [2.5, 0], 'fixed', undefined, 1.5), arr([0, -2.7], [0, 2.9], 'fixed', undefined, 1.5),
      ...[-2, -1, 1, 2].flatMap((x) => [seg([x, -0.07], [x, 0.07], 'fixed', 1.5), txt([x, -0.35], String(x), 'fixed', 13)]),
      ...[-2, 2].flatMap((y) => [seg([-0.07, y * sc * Math.abs(k)], [0.07, y * sc * Math.abs(k)], 'fixed', 1.5), txt([-0.45, y * sc * Math.abs(k)], n(y * Math.abs(k)), 'fixed', 13)]),
      txt([2.9, -0.4], '∂L/∂ṡ', 'given', 15), txt([0.7, 3.1], 'error', 'given', 15),
      txt([-4.3, 2.4], `curl = ${n(c)}`, 'accent', 17), txt([-4.3, 1.7], `ṙ₂ = ${n(rd)}`, 'accent', 17), txt([4.3, 2.4], 'error =', 'given', 15), txt([4.3, 1.8], '(∂L/∂ṡ)·curl·ṙ₂', 'given', 14));
  },
  widget: () => ({ k: 'sketch', from: -2, to: 2, samples: 25, yMin: -2.5, yMax: 2.5 }),
  truth: ({ c, rd }) => { const k = c * rd, sc = 2.5 / (2 * Math.abs(k) + 1); return Array.from({ length: 25 }, (_, i) => cl(sc * k * (-2 + (4 * i) / 24))); },
  reveal: ({ c, rd }) => { const k = c * rd, sc = 2.5 / (2 * Math.abs(k) + 1); return [seg([-2, -2 * sc * k], [2, 2 * sc * k], 'truth', 3), truthText([4.3, -1.6], `slope ${n(k)}`, 17)]; },
  hints: ({ c, rd }) => { const k = c * rd, sc = 2.5 / (2 * Math.abs(k) + 1); return [
    [ring([0, 0], 0.35)],
    [note([4.3, 0.9], 'error ∝ ∂L/∂ṡ', 15)],
    [mark([0, 0], 'zero at 0')],
    [mark([1, sc * k], `(1, ${n(k)})`)],
  ]; },
  misconceptions: [
    { test: (v, { c, rd }) => (v[24]! - v[0]!) * c * rd < -0.5, hint: () => [note([-4.3, -1.6], 'check the sign of curl·ṙ₂')] },
    { test: (v) => Math.max(...v) - Math.min(...v) < 0.4, hint: () => [note([-4.3, -1.6], 'it scales with ∂L/∂ṡ')] },
  ],
}));

// ═════════════ 29. is a constraint row a gradient? ═════════════
const GRADS: { k: string; h: string; f: (p: V2) => V2; k1: string; k2: string }[] = [
  { k: '(y, x)', h: 'xy', f: ([x, y]) => [y, x], k1: 'y', k2: 'x' },
  { k: '(2x, 2y)', h: 'x² + y²', f: ([x, y]) => [2 * x, 2 * y], k1: '2x', k2: '2y' },
  { k: '(2x, 1)', h: 'x² + y', f: ([x]) => [2 * x, 1], k1: '2x', k2: '1' },
  { k: '(1, 2y)', h: 'x + y²', f: ([, y]) => [1, 2 * y], k1: '1', k2: '2y' },
  { k: '(y², 2xy)', h: 'xy²', f: ([x, y]) => [y * y, 2 * x * y], k1: 'y²', k2: '2xy' },
  { k: '(2xy, x²)', h: 'x²y', f: ([x, y]) => [2 * x * y, x * x], k1: '2xy', k2: 'x²' },
];
const GR_C: V2 = [-1.8, 0];
P.push(defineProbe<{ g: number; options: string[]; answer: number }, number>({
  id: 'constraints.gradient-row-test/guess-h', concept: 'constraints.gradient-row-test', pattern: 'pick-picture', prompt: 'Which h has gradient k?', difficulty: 2,
  generate: (r) => { const g = r.int(0, GRADS.length - 1), others = r.shuffle(GRADS.filter((_, i) => i !== g).map((x) => x.h)).slice(0, 2); return { g, ...shuffled(r, GRADS[g]!.h, [...others, 'no h exists']) }; },
  scene: ({ g }) => scene2([-5, -2.8, 5, 2.8],
    { k: 'field', f: (p) => GRADS[g]!.f(subP(p, GR_C)), step: 0.7, region: [-4.6, -2.5, 1.0, 2.5], role: 'given' }, pt(GR_C, 'fixed', undefined, 3),
    txt([3.2, 1.3], `k = ${GRADS[g]!.k}`, 'accent', 24), txt([3.2, 0.2], 'k = ∇h ?', 'given', 18)),
  widget: ({ options }) => ({ k: 'choice', options: options.map((s) => textCard(s === 'no h exists' ? s : `h = ${s}`, s === 'no h exists' ? 20 : 24)) }),
  truth: ({ answer }) => answer,
  reveal: ({ g }) => [truthText([3.2, -1.0], `h = ${GRADS[g]!.h}`, 22)],
  hints: ({ g }) => [
    [box([3.2, 1.3], 3.4, 0.75)],
    [note([3.2, -0.8], '∂h/∂x = k₁', 16)],
    [note([3.2, -1.5], `∂h/∂x = ${GRADS[g]!.k1}`, 16)],
    [note([3.2, -2.2], `∂h/∂y = ${GRADS[g]!.k2}`, 16)],
  ],
  misconceptions: [
    { test: (p, { options }) => options[p] === 'no h exists', hint: () => [note([-1.8, 2.4], 'cross partials agree here')] },
    { test: (p, { answer, options }) => p !== answer && options[p] !== 'no h exists', hint: () => [note([-1.8, 2.4], 'check both partials')] },
  ],
}));

const KF: { s: string; f: (p: V2) => V2; ok: boolean }[] = [
  { s: '(y, x)', f: ([x, y]) => [y, x], ok: true }, { s: '(x, y)', f: ([x, y]) => [x, y], ok: true }, { s: '(2x, 1)', f: ([x]) => [2 * x, 1], ok: true }, { s: '(1, 1)', f: () => [1, 1], ok: true },
  { s: '(−y, x)', f: ([x, y]) => [-y, x], ok: false }, { s: '(y, −x)', f: ([x, y]) => [y, -x], ok: false }, { s: '(y, 0)', f: ([, y]) => [y, 0], ok: false }, { s: '(0, x)', f: ([x]) => [0, x], ok: false },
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
  reveal: ({ ks }) => [truthText([0, -1.5], `${ks.filter((k) => KF[k]!.ok).length} gradients`, 20)],
  hints: () => [
    [box([0, 0.6], 6.4, 0.9)],
    [note([-3.4, -1.6], 'equal ⇒ gradient', 15)],
    [note([3.4, -1.6], 'swirl ⇒ no h', 15)],
    [note([0, 1.8], '(−y, x): −1 ≠ 1', 16)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => !KF[ks[i]!]!.ok), hint: () => [note([0, -2.0], 'a swirl has no h')] },
    { test: (p, { ks }) => ks.some((k, i) => KF[k]!.ok && !p.includes(i)), hint: () => [note([0, -2.0], 'partials agree: a gradient')] },
  ],
}));

