// Ladder rungs, part 1: foundations that the rest of the course leans on and that were missing.
//   linalg.rotation-2d          — the turning matrix: its columns are where e₁ and e₂ land; turns add
//   algebra.exp-series          — eˣ as 1 + x + x²/2! + …, for positive and negative x
//   physics.static-equilibrium  — at rest: pushes add to zero and turning effects cancel
//   physics.action-reaction     — push and push back; the normal force out of a surface
// Every probe is a picture: the learner turns an arrow, drags a point, sets a height or sketches a curve.
import {
  defineProbe, scene2, ring, nudge, bracket, note, mark, truthPoint, truthArrow, truthText, snapTo, n, PI, DEG, v2,
  type El2, type V2, type Role, type Rng,
} from '../kit.ts';
import { rot2, mulV, add, sub, scale, norm, normalize, cross2, angleDiff, wrap } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type P2 = readonly number[];
const P = (t: number, r = 1, c: P2 = [0, 0]): V2 => [c[0]! + r * Math.cos(t), c[1]! + r * Math.sin(t)];
const vv = (a: P2): V2 => [a[0]!, a[1]!];
const fx = (x: number) => n(Math.abs(x) < 5e-3 ? 0 : x);
const dg = (d: number) => `${d}°`.replace('-', '−');
const txt = (at: P2, text: string, role: Role = 'given', size = 18): El2 => ({ k: 'text', at: vv(at), text, role, size });
const seg = (a: P2, b: P2, role: Role = 'given', width = 2, dash = false, opacity?: number): El2 =>
  ({ k: 'segment', a: vv(a), b: vv(b), role, width, ...(dash ? { dash } : {}), ...(opacity !== undefined ? { opacity } : {}) });
const arr = (from: P2, to: P2, role: Role = 'given', width = 2.5, label?: string, dash = false): El2 =>
  ({ k: 'arrow', from: vv(from), to: vv(to), role, width, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const pt = (at: P2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at: vv(at), role, size, ...(label ? { label } : {}) });
const circ = (c: P2, r: number, role: Role = 'fixed', dash = false, fill = false): El2 => ({ k: 'circle', c: vv(c), r, role, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcEl = (c: P2, r: number, a0: number, a1: number, role: Role = 'given', label?: string, wedge = false, width = 2): El2 =>
  ({ k: 'arc', c: vv(c), r, a0, a1, role, width, ...(wedge ? { wedge } : {}), ...(label ? { label } : {}) });
const poly = (pts: readonly P2[], role: Role = 'given', width = 2, closed = false, fill = false, dash = false): El2 =>
  ({ k: 'polyline', pts: pts.map(vv), role, width, closed, fill, ...(dash ? { dash } : {}) });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, width = 2): El2 =>
  poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role, width, true, fill);
const near = (a: P2, b: P2, tol: number) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!) <= tol;
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const fact = (k: number): number => (k <= 1 ? 1 : k * fact(k - 1));
/** Ground line with hatching below it. */
function ground(x0: number, x1: number, y = 0, role: Role = 'fixed'): El2[] {
  const out: El2[] = [seg([x0, y], [x1, y], role, 2)];
  for (let x = x0 + 0.3; x < x1; x += 0.6) out.push(seg([x, y], [x - 0.3, y - 0.3], role, 1));
  return out;
}
/** A small right-angle mark at `at` between directions u and w. */
const rightMark = (at: P2, u: P2, w: P2, s = 0.3, role: Role = 'hint'): El2 => {
  const a = add(at, scale(normalize(u), s)), b = add(a, scale(normalize(w), s)), c = add(at, scale(normalize(w), s));
  return poly([a, b, c], role, 2);
};

// ───────────── matrices drawn in world units (so hints can box a column) ─────────────
const CW = 1.2, CH = 0.72;
const cellC = (at: P2, i: number, j: number): V2 => [at[0]! + (j + 0.5) * CW, at[1]! - (i + 0.5) * CH];
function mx(M: readonly (readonly number[])[], at: P2, role: Role = 'given'): El2[] {
  const [x0, y0] = [at[0]!, at[1]!], x1 = x0 + M[0]!.length * CW, y1 = y0 - M.length * CH, t = 0.14;
  return [
    poly([[x0 + t, y0], [x0, y0], [x0, y1], [x0 + t, y1]], role, 2),
    poly([[x1 - t, y0], [x1, y0], [x1, y1], [x1 - t, y1]], role, 2),
    ...M.flatMap((row, i) => row.map((v, j) => txt(cellC(at, i, j), fx(v), role, 20))),
  ];
}
/** A box around column j of a 2×2 world-unit matrix. */
const colBox = (at: P2, j: number, role: Role = 'hint'): El2 =>
  rect(at[0]! + j * CW + 0.08, at[1]! - 2 * CH - 0.04, at[0]! + (j + 1) * CW - 0.08, at[1]! + 0.04, role, false, 2.5);
const R2 = (deg: number) => rot2(deg * DEG);
const turn = (deg: number, p: P2): V2 => vv(mulV(R2(deg), p));

// ═════════════════════════ linalg.rotation-2d ═════════════════════════
// The unit circle is drawn with radius U so it sits at the same scale as the panel text.
const U = 3;
const UC_VIEW = [-4.3, -3.75, 11.3, 3.75] as const;
const ucBase = (): El2[] => [
  circ([0, 0], U, 'fixed'),
  seg([-U - 0.5, 0], [U + 0.5, 0], 'fixed', 1.4), seg([0, -U - 0.5], [0, U + 0.5], 'fixed', 1.4),
  ...[-1, -0.5, 0.5, 1].flatMap((s) => [seg([s * U, -0.1], [s * U, 0.1], 'fixed', 1.4), seg([-0.1, s * U], [0.1, s * U], 'fixed', 1.4)]),
  txt([U + 0.25, -0.3], '1', 'fixed', 13), txt([-0.25, U + 0.25], '1', 'fixed', 13),
];
const ANGLES15 = Array.from({ length: 24 }, (_, k) => -165 + 15 * k).filter((d) => d !== 0);
/** Feet of a point on the circle dropped onto both axes, labelled with cos and sin. */
const feet = (t: number, role: Role, label = true): El2[] => {
  const q = P(t, U), c = Math.cos(t), s = Math.sin(t);
  return [
    seg(q, [q[0], 0], role, 1.6, true), seg(q, [0, q[1]], role, 1.6, true),
    ...(label ? [
      txt([q[0], s >= 0 ? -0.38 : 0.38], fx(c), role, 14),
      txt([c >= 0 ? -0.55 : 0.55, q[1]], fx(s), role, 14),
    ] : []),
  ];
};

// 1. Where does e₁ go? Read column 1 of R and turn the arrow there.
const RE1_M: V2 = [6.2, 1.75];
const rotE1 = defineProbe<{ d: number }, number>({
  id: 'linalg.rotation-2d/where-e1-lands', concept: 'linalg.rotation-2d', pattern: 'set-angle', prompt: 'Turn e₁ to where R sends it.', difficulty: 2,
  generate: (r) => ({ d: r.pick(ANGLES15) }),
  scene: ({ d }) => scene2(UC_VIEW, ...ucBase(),
    arr([0, 0], [U, 0], 'x', 3, 'e₁'), arr([0, 0], [0, U], 'y', 3, 'e₂'),
    txt([RE1_M[0] - 0.65, RE1_M[1] - CH], 'R =', 'given', 22), ...mx(R2(d), RE1_M),
    txt([RE1_M[0] + CW, -0.9], 'R e₁ = ?', 'accent', 20)),
  widget: () => ({ k: 'angle', center: [0, 0], radius: U, start: 0, snap: 15 * DEG }),
  truth: ({ d }) => d * DEG,
  live: (_i, p) => (typeof p === 'number' ? feet(p, 'pred') : []),
  reveal: ({ d }) => [
    arcEl([0, 0], 0.8, 0, d * DEG, 'truth', dg(d), true), truthArrow([0, 0], P(d * DEG, U), 'R e₁'), ...feet(d * DEG, 'truth', false),
    colBox(RE1_M, 0, 'truth'), truthText([RE1_M[0] + CW, -1.7], 'column 1', 17),
  ],
  hints: ({ d }) => {
    const s = Math.sin(d * DEG), lo = 90 * Math.floor((d - 1) / 90);
    return [
      [colBox(RE1_M, 0), note([RE1_M[0] + 0.65, RE1_M[1] + 0.45], 'e₁ lands here', 15)],
      [Math.abs(s) < 1e-9
        ? note([1.6, 0.6], 'x < 0: left', 15)
        : arr(P(0.1 * Math.sign(s), U + 0.35), P(0.45 * Math.sign(s), U + 0.35), 'hint', 2.5, s > 0 ? 'y > 0: up' : 'y < 0: down')],
      [arcEl([0, 0], U, lo * DEG, (lo + 90) * DEG, 'hint', undefined, true)],
      [pt([U * Math.cos(d * DEG), 0], 'hint', 7, `x = ${fx(Math.cos(d * DEG))}`), seg([U * Math.cos(d * DEG), -U], [U * Math.cos(d * DEG), U], 'hint', 1.6, true)],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => Math.abs(d) !== 180 && angleDiff(p, -d * DEG) < 8 * DEG, hint: () => [note([RE1_M[0] + CW, -2.4], 'column, not row', 15)] },
    { test: (p, { d }) => angleDiff(p, (d + 90) * DEG) < 8 * DEG, hint: () => [note([RE1_M[0] + CW, -2.4], 'that column is e₂’s', 15)] },
    { test: (p, { d }) => angleDiff(p, (90 - d) * DEG) < 8 * DEG, hint: () => [note([RE1_M[0] + CW, -2.4], 'top entry is x', 15)] },
  ],
});

// 2. A point p and a drawn turn θ: place R(θ) p.
const TP_VIEW = [-4.4, -4.3, 11.2, 4.3] as const;
const TP_M: V2 = [6.4, 3.3];
const TP_ANG = [30, 45, 60, 90, 120, 135, 150, 180, -30, -45, -60, -90, -120, -135, -150];
const turnPoint = defineProbe<{ d: number; p: V2 }, V2>({
  id: 'linalg.rotation-2d/turn-a-point', concept: 'linalg.rotation-2d', pattern: 'place-point', prompt: 'Where does R send the point p?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const d = r.pick(TP_ANG), p: V2 = [r.int(-3, 3), r.int(-3, 3)], L = norm(p), q = turn(d, p);
      if (L < 1.4 || L > 3.6 || p[0] === 0 || p[1] === 0) continue;
      if (near(q, turn(-d, p), 0.8) && Math.abs(d) !== 180) continue;
      if (near(q, P(d * DEG, L), 0.6)) continue; // "turned from the x-axis" must look different
      return { d, p };
    }
  },
  scene: ({ d, p }) => scene2(TP_VIEW, { k: 'grid', step: 1, role: 'fixed' },
    arcEl([0, 0], 0.75, 0, d * DEG, 'accent', `θ = ${dg(d)}`, true),
    arr([0, 0], p, 'given', 2), pt(p, 'accent', 8, 'p'),
    txt([TP_M[0] - 0.65, TP_M[1] - CH], 'R =', 'given', 22), ...mx(R2(d), TP_M),
    txt([TP_M[0] + CW, 0.85], `p = (${fx(p[0])}, ${fx(p[1])})`, 'given', 18),
    txt([TP_M[0] + CW, -0.05], 'R p = ?', 'accent', 20)),
  widget: ({ p }) => ({ k: 'point', start: p, snap: 0.1 }),
  tolerance: 0.25,
  truth: ({ d, p }) => turn(d, p),
  live: (_i, q) => (Array.isArray(q) ? [seg([0, 0], q, 'pred', 1.6, true)] : []),
  reveal: ({ d, p }) => {
    const q = turn(d, p), a = Math.atan2(p[1], p[0]);
    return [arcEl([0, 0], norm(p), a, a + d * DEG, 'truth', undefined, false, 2.5), arr([0, 0], q, 'truth', 2.5), truthPoint(q, 'R p'),
      truthText([TP_M[0] + CW, -3.2], 'same length', 16), truthText([TP_M[0] + CW, -3.85], `turned ${dg(d)}`, 16)];
  },
  hints: ({ d, p }) => {
    const a = Math.atan2(p[1], p[0]), L = norm(p), s = Math.sign(d), t = a + d * DEG;
    return [
      [ring(vv(p), 0.4), ring([0, 0], 0.4), note([TP_M[0] + CW, -1.0], 'turn about 0', 15)],
      [circ([0, 0], L, 'hint', true), arcEl([0, 0], L + 0.35, a, a + s * 0.35, 'hint'), arr(P(a + s * 0.35, L + 0.35), P(a + s * 0.5, L + 0.35), 'hint', 2.5, s > 0 ? '↺' : '↻')],
      [arcEl([0, 0], L, t - 0.3, t + 0.2, 'hint', undefined, true)],
      p[0] !== 0
        ? [arr([0, 0], scale(P(d * DEG), p[0]), 'hint', 2.5, `${fx(p[0])}·col 1`), note([TP_M[0] + CW, -1.7], `+ ${fx(p[1])}·col 2`.replace('+ −', '− '), 15)]
        : [arr([0, 0], scale(P(d * DEG + PI / 2), p[1]), 'hint', 2.5, `${fx(p[1])}·col 2`), note([TP_M[0] + CW, -1.7], '0·col 1', 15)],
    ];
  },
  misconceptions: [
    { test: (q, { d, p }) => Math.abs(d) !== 180 && near(q, turn(-d, p), 0.3), hint: () => [note([TP_M[0] + CW, -2.5], 'θ > 0 turns ↺', 15)] },
    { test: (q, { p }) => near(q, p, 0.3), hint: () => [note([TP_M[0] + CW, -2.5], 'p must move', 15)] },
    { test: (q, { d, p }) => near(q, P(d * DEG, norm(p)), 0.3), hint: () => [note([TP_M[0] + CW, -2.5], 'start from p’s direction', 15)] },
  ],
});

// 3. R₁ then R₂: one turn does both, by the sum of the angles.
const FSH: V2[] = [[0.3, 0.2], [0.65, 0.2], [0.65, 0.9], [1.1, 0.9], [1.1, 1.22], [0.65, 1.22], [0.65, 1.62], [1.3, 1.62], [1.3, 1.95], [0.3, 1.95]];
const fShape = (deg: number, role: Role, dash = false): El2 => poly(FSH.map((q) => turn(deg, scale(q, 0.8))), role, 2, true, !dash, dash);
const COMP_ANG = [30, 45, 60, 90, 120, 135, 150, -30, -45, -60, -90, -120, -135, -150];
const C1: V2 = [5.1, 2.0], C2: V2 = [8.2, 2.0];
const oneTurn = defineProbe<{ a: number; b: number }, number>({
  id: 'linalg.rotation-2d/two-turns-one-matrix', concept: 'linalg.rotation-2d', pattern: 'set-angle', prompt: 'Set the one turn doing both.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.pick(COMP_ANG), b = r.pick(COMP_ANG), s = wrap((a + b) * DEG);
      if (angleDiff(s, 0) < 20 * DEG || angleDiff(s, (a - b) * DEG) < 20 * DEG || angleDiff(s, (b - a) * DEG) < 20 * DEG) continue;
      if (angleDiff(s, a * DEG) < 20 * DEG || angleDiff(s, b * DEG) < 20 * DEG) continue;
      return { a, b };
    }
  },
  scene: ({ a, b }) => scene2(UC_VIEW, ...ucBase(), arr([0, 0], [U, 0], 'x', 3, 'e₁'), fShape(0, 'given'),
    txt([C1[0] + CW, C1[1] + 0.5], 'first R₁', 'given', 17), ...mx(R2(a), C1),
    txt([C2[0] + CW, C2[1] + 0.5], 'then R₂', 'given', 17), ...mx(R2(b), C2),
    txt([C2[0] - 0.2, -0.6], 'R₂R₁ e₁ = ?', 'accent', 20)),
  widget: () => ({ k: 'angle', center: [0, 0], radius: U, start: 0, snap: 15 * DEG }),
  truth: ({ a, b }) => wrap((a + b) * DEG),
  live: (_i, p) => (typeof p === 'number' ? [fShape(p / DEG, 'pred', true)] : []),
  reveal: ({ a, b }) => [
    arcEl([0, 0], 0.9, 0, a * DEG, 'truth', dg(a)), arcEl([0, 0], 2.0, a * DEG, (a + b) * DEG, 'truth', dg(b)),
    truthArrow([0, 0], P((a + b) * DEG, U)), fShape(a + b, 'truth'), truthText([C2[0] - 0.2, -2.2], `R(${dg(a)} + ${dg(b)})`.replace('+ −', '− '), 18),
  ],
  hints: ({ a, b }) => [
    [colBox(C1, 0), colBox(C2, 0)],
    [note([C2[0] - 0.2, -1.4], 'angles add', 16)],
    [arcEl([0, 0], 0.9, 0, a * DEG, 'hint', `R₁: ${dg(a)}`, true)],
    [arcEl([0, 0], 2.2, 0, b * DEG, 'hint', `R₂: ${dg(b)}`)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => angleDiff(p, (a - b) * DEG) < 8 * DEG || angleDiff(p, (b - a) * DEG) < 8 * DEG, hint: () => [note([C2[0] - 0.2, -2.9], 'turns add up', 15)] },
    { test: (p, { a, b }) => angleDiff(p, a * DEG) < 8 * DEG || angleDiff(p, b * DEG) < 8 * DEG, hint: () => [note([C2[0] - 0.2, -2.9], 'do both turns', 15)] },
  ],
});

// ═════════════════════════ algebra.exp-series ═════════════════════════
const term = (x: number, k: number) => x ** k / fact(k);
const partial = (x: number, N: number) => Array.from({ length: N }, (_, k) => term(x, k)).reduce((s, t) => s + t, 0);
const xs1 = (x: number) => (x < 0 ? `(${fx(x)})` : fx(x));
const seriesText = (x: number) => `1 + ${xs1(x)} + ${xs1(x)}²/2! + …`;

// 1. Bars 1, x, x²/2!, … stack up: set the height they approach.
interface StackI { x: number; K: number }
const stackSc = (x: number) => 7 / Math.ceil(Math.exp(x));
const stackTol = (x: number) => Math.max(0.05, 0.02 * Math.exp(x));
const expStack = defineProbe<StackI, number>({
  id: 'algebra.exp-series/stack-height', concept: 'algebra.exp-series', pattern: 'set-value', prompt: 'What height do the pieces approach?', difficulty: 2,
  generate: (r) => ({ x: r.pick([0.5, 1, 1.25, 1.5, 1.75, 2]), K: r.pick([4, 5]) }),
  scene: ({ x, K }) => {
    const sc = stackSc(x), top = Math.ceil(Math.exp(x)), stepT = top <= 3 ? 0.5 : 1, els: El2[] = [];
    let y = 0;
    for (let k = 0; k < K; k++) { const h = term(x, k); els.push({ k: 'bar', x: 1, y0: y * sc, h: h * sc, w: 1.2, role: k % 2 ? 'accent' : 'given' }); y += h; }
    const ticks = Array.from({ length: Math.round(top / stepT) + 1 }, (_, j) => j * stepT);
    const terms = Array.from({ length: K }, (_, k): El2 => ({ k: 'bar', x: 4 + k, h: term(x, k) * sc, w: 0.6, role: k % 2 ? 'accent' : 'given', label: fx(term(x, k)) }));
    return scene2([-2.4, -1.1, 10.4, 8.6], seg([-0.6, 0], [9.6, 0], 'fixed', 1.5),
      seg([-0.3, 0], [-0.3, top * sc], 'fixed', 1.5),
      ...ticks.map((v): El2 => seg([-0.45, v * sc], [-0.15, v * sc], 'fixed', 1.5)),
      ...ticks.map((v): El2 => txt([-1.1, v * sc], fx(v), 'fixed', 14)),
      ...els, ...terms, txt([4 + K, 0.4], '…', 'given', 22),
      ...Array.from({ length: K }, (_, k): El2 => txt([4 + k, -0.55], k === 0 ? '1' : k === 1 ? 'x' : `xᵏ/k!`.replace('ᵏ', ['²', '³', '⁴'][k - 2]!).replace('k!', `${k}!`), 'fixed', 13)),
      txt([6.4, 8.0], seriesText(x), 'given', 20), txt([6.4, 7.1], `x = ${fx(x)}`, 'accent', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.05, display: 'slider', start: 0 }),
  judge: (p, { x }) => { const e = Math.abs(p - Math.exp(x)); return { ok: e <= stackTol(x), err: e }; },
  truth: ({ x }) => snapTo(Math.exp(x), 0.05),
  live: ({ x }, p) => (typeof p === 'number' ? [seg([-0.3, p * stackSc(x)], [2.3, p * stackSc(x)], 'pred', 2.5, true), txt([3.0, p * stackSc(x)], fx(p), 'pred', 14)] : []),
  reveal: ({ x }) => { const sc = stackSc(x), E = Math.exp(x); return [seg([0.1, E * sc], [1.9, E * sc], 'truth', 3), truthText([1, E * sc + 0.45], `e^(${fx(x)}) ≈ ${n(E)}`, 17)]; },
  hints: ({ x, K }) => {
    const sc = stackSc(x), S = partial(x, K), nxt = term(x, K), tail = Math.exp(x) - S;
    return [
      [ring([1, S * sc], 0.8)],
      [note([6.4, 5.9], `next: × ${fx(x)}/${K}`, 16)],
      [seg([2.0, S * sc], [2.0, (S + 1.6 * tail + 0.03) * sc], 'hint', 5), note([2.6, S * sc - 0.45], `above ${n(S)}`, 14)],
      [{ k: 'bar', x: 1, y0: S * sc, h: nxt * sc, w: 1.2, role: 'hint', label: fx(nxt) }, { k: 'bar', x: 4 + K, h: nxt * sc, w: 0.6, role: 'hint' }],
    ];
  },
  misconceptions: [
    { test: (p, { x, K }) => Math.abs(p - partial(x, K)) < stackTol(x) && Math.abs(partial(x, K) - Math.exp(x)) > stackTol(x), hint: () => [note([6.4, 4.8], 'more pieces still come', 15)] },
    { test: (p, { x }) => x !== 1 && Math.abs(p - Math.E) < 0.06, hint: ({ x }) => [note([6.4, 4.8], `this is e^(${fx(x)}), not e`, 15)] },
    { test: (p, { x }) => Math.abs(p - (1 + x)) < 0.06, hint: () => [note([6.4, 4.8], 'add every piece', 15)] },
  ],
});

// 2. Partial sums P₀ … Pₘ are drawn beside eˣ: sketch the next one.
interface NextI { m: number; s: 1 | -1 }
const SX = 1.3, SY = 0.6, YMIN = -4, YMAX = 8;
const nsDom = ({ s }: NextI): [number, number] => (s === 1 ? [-3.5, 2] : [-2, 3.5]);
const Pm = (m: number, s: number, X: number) => partial(s * X, m + 1);
const nsXs = (i: NextI) => xsOf(nsDom(i)[0] * SX, nsDom(i)[1] * SX, 31);
const nsTruth = (i: NextI) => nsXs(i).map((wx) => Pm(i.m + 1, i.s, wx / SX) * SY);
const nsExp = (i: NextI) => nsXs(i).map((wx) => Math.max(YMIN, Math.min(YMAX, Math.exp(i.s * wx / SX))) * SY);
/** Tight enough that copying Pₘ or drawing eˣ itself is judged wrong. */
const nsTol = (i: NextI) => Math.min(0.12 * (YMAX - YMIN) * SY, 0.5 * rms(nsTruth(i), nsXs(i).map((wx) => Pm(i.m, i.s, wx / SX) * SY)), 0.6 * rms(nsTruth(i), nsExp(i)));
const SUB = ['₀', '₁', '₂', '₃', '₄'];
const plotX = (i: NextI, f: (X: number) => number, role: Role, width = 2.5, dash = false, label?: string): El2 => {
  const [a, b] = nsDom(i);
  return { k: 'param', f: (t) => [t * SX, Math.max(YMIN, Math.min(YMAX, f(t))) * SY], from: a, to: b, role, width, ...(dash ? { dash } : {}), ...(label ? { label } : {}) };
};
const termBody = (k: number) => (k === 0 ? '1' : `x${['', '', '²', '³', '⁴'][k]}${k >= 2 ? `/${k}!` : ''}`);
const termSign = (k: number, s: number) => (s < 0 && k % 2 ? '−' : '+');
const termText = (k: number, s: number) => (k === 0 ? '1' : `${termSign(k, s)} ${termBody(k)}`);
const nextSum = defineProbe<NextI, number[]>({
  id: 'algebra.exp-series/next-partial-sum', concept: 'algebra.exp-series', pattern: 'sketch-curve', prompt: 'Sketch the next partial sum.', difficulty: 3,
  generate: (r) => ({ m: r.pick([0, 1, 2]), s: r.sign() }),
  scene: (i) => {
    const [a, b] = nsDom(i), els: El2[] = [];
    for (let X = Math.ceil(a); X <= b; X++) els.push(seg([X * SX, YMIN * SY], [X * SX, YMAX * SY], 'fixed', 1, false, X === 0 ? 0.8 : 0.25), ...(X !== 0 ? [txt([X * SX, -0.35], String(X).replace('-', '−'), 'fixed', 12)] : []));
    for (let Y = -2; Y <= 8; Y += 2) els.push(seg([a * SX, Y * SY], [b * SX, Y * SY], 'fixed', 1, false, Y === 0 ? 0.8 : 0.25), ...(Y !== 0 ? [txt([a * SX - 0.35, Y * SY], String(Y).replace('-', '−'), 'fixed', 12)] : []));
    const fn = i.s === 1 ? 'eˣ' : 'e^(−x)';
    const series = [0, 1, 2, 3].map((k) => termText(k, i.s)).join(' ') + ' …';
    const tx = b * SX + 2.4;
    return scene2([a * SX - 0.9, YMIN * SY - 0.4, b * SX + 4.6, YMAX * SY + 0.5], ...els,
      plotX(i, (X) => Math.exp(i.s * X), 'accent', 3, false), txt([i.s === 1 ? b * SX - 0.3 : a * SX + 0.3, Math.exp(2) * SY + 0.35], fn, 'accent', 18),
      ...Array.from({ length: i.m + 1 }, (_, k) => plotX(i, (X) => Pm(k, i.s, X), 'given', k === i.m ? 2.5 : 1.6, k !== i.m, `P${SUB[k]}`)),
      txt([tx, YMAX * SY - 0.2], `${fn} =`, 'accent', 18), txt([tx, YMAX * SY - 0.95], series.split(' ').slice(0, 5).join(' '), 'given', 15),
      txt([tx, YMAX * SY - 1.55], series.split(' ').slice(5).join(' '), 'given', 15),
      txt([tx, 1.6], `drawn: P${SUB[0]}…P${SUB[i.m]}`, 'given', 15), txt([tx, 0.9], `next: P${SUB[i.m + 1]}`, 'accent', 17));
  },
  widget: (i) => ({ k: 'sketch', from: nsDom(i)[0] * SX, to: nsDom(i)[1] * SX, samples: 31, yMin: YMIN * SY, yMax: YMAX * SY }),
  truth: nsTruth,
  judge: (p, i) => { const e = rms(p, nsTruth(i)); return { ok: e <= nsTol(i), err: e }; },
  reveal: (i) => [plotX(i, (X) => Pm(i.m + 1, i.s, X), 'truth', 3.5), truthText([nsDom(i)[1] * SX + 2.4, -0.2], `P${SUB[i.m + 1]} = P${SUB[i.m]} ${termText(i.m + 1, i.s)}`, 15)],
  hints: (i) => {
    const [a, b] = nsDom(i), k = i.m + 1, tx = b * SX + 2.4;
    const d = (X: number) => Pm(k, i.s, X) - Pm(i.m, i.s, X);
    const ends = [a, b].filter((X) => Math.abs(d(X)) > 0.3);
    return [
      [{ ...plotX(i, (X) => Pm(i.m, i.s, X), 'hint', 4), opacity: 0.5 }, note([tx, -0.2], `start from P${SUB[i.m]}`, 15)],
      [note([tx, -0.9], `add ${termSign(k, i.s) === '−' ? '−' : ''}${termBody(k)}`, 16)],
      [...ends.map((X) => arr([X * SX, Pm(i.m, i.s, X) * SY], [X * SX, (Pm(i.m, i.s, X) + 0.8 * d(X)) * SY], 'hint', 2.5)), mark([0, SY], 'all at 1')],
      [{ k: 'dots', pts: [-3, -2, -1, 0, 1, 2, 3].filter((X) => X >= a && X <= b).filter((X) => Pm(k, i.s, X) <= YMAX && Pm(k, i.s, X) >= YMIN).map((X): V2 => [X * SX, Pm(k, i.s, X) * SY]), role: 'hint', size: 6 }],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, nsExp(i)) < nsTol(i), hint: () => [note([0, YMIN * SY + 0.4], 'only one more term', 15)] },
    { test: (p, i) => rms(p, nsXs(i).map((wx) => Pm(i.m, i.s, wx / SX) * SY)) < nsTol(i), hint: () => [note([0, YMIN * SY + 0.4], 'add the next term', 15)] },
    { test: (p, i) => i.m >= 1 && rms(p, nsXs(i).map((wx) => (Pm(i.m, i.s, wx / SX) + (i.s * wx / SX) ** (i.m + 1)) * SY)) < nsTol(i), hint: (i) => [note([0, YMIN * SY + 0.4], `divide by ${i.m + 1}!`, 15)] },
  ],
});

// 3. x < 0: the running sums swing left and right and settle on eˣ, a small positive number.
// Each term is one row of the staircase (top row first); the rows end on the number line.
const NEG_X = [-0.5, -0.75, -1, -1.25, -1.5, -1.75, -2];
const HOPS = 5, NS = 5;                              // NS: world units per unit of value
const rowY = (k: number) => 0.75 + 0.6 * (HOPS - 1 - k);
const negSums = (x: number) => Array.from({ length: HOPS + 1 }, (_, k) => partial(x, k));
const negSettle = defineProbe<{ x: number }, number>({
  id: 'algebra.exp-series/negative-x-settles', concept: 'algebra.exp-series', pattern: 'place-point', prompt: 'Negative x: where do the sums settle?', difficulty: 3,
  generate: (r) => ({ x: r.pick(NEG_X) }),
  scene: ({ x }) => {
    const S = negSums(x);
    return scene2([-6.3, -1.9, 7.3, 4.4], { k: 'numberline', from: -5, to: 6, step: 0.5, role: 'fixed', labels: false },
      ...[-1, -0.5, 0, 0.5, 1].map((v): El2 => txt([v * NS, -0.45], fx(v), 'fixed', 13)),
      ...Array.from({ length: HOPS }, (_, k): El2[] => [
        arr([S[k]! * NS, rowY(k)], [S[k + 1]! * NS, rowY(k)], k % 2 ? 'accent' : 'given', 3),
        seg([S[k + 1]! * NS, rowY(k)], [S[k + 1]! * NS, k < HOPS - 1 ? rowY(k + 1) : 0.1], 'fixed', 1.4, true),
      ]).flat(),
      ...Array.from({ length: HOPS }, (_, k) => k).filter((k) => Math.abs(term(x, k)) * NS > 0.9)
        .map((k): El2 => txt([(S[k]! + S[k + 1]!) * NS / 2, rowY(k) + 0.24], term(x, k) > 0 ? `+${fx(term(x, k))}` : fx(term(x, k)), k % 2 ? 'accent' : 'given', 13)),
      txt([1.2, 4.05], seriesText(x), 'given', 18), txt([-4.4, 4.05], `x = ${fx(x)}`, 'accent', 18));
  },
  widget: () => ({ k: 'value', min: -5, max: 6, step: 0.05, start: 0, display: 'numberline' }),
  tolerance: 0.04 * NS,
  truth: ({ x }) => snapTo(Math.exp(x) * NS, 0.05),
  reveal: ({ x }) => [truthPoint([Math.exp(x) * NS, 0]), truthText([Math.exp(x) * NS, -1.35], `e^(${fx(x)}) ≈ ${n(Math.exp(x))}`, 16)],
  hints: ({ x }) => {
    const S = negSums(x), t = Math.exp(x), lo = Math.floor((t - 0.04) * 10) / 10;
    return [
      [ring([S[HOPS - 1]! * NS, rowY(HOPS - 2)], 0.35), ring([S[HOPS]! * NS, rowY(HOPS - 1)], 0.35)],
      [note([-3.8, -1.0], 'swings shrink fast', 15)],
      [bracket(lo * NS, (lo + 0.2) * NS, -0.85)],
      [note([5.0, -1.0], `e^(${fx(x)}) = 1 ÷ e^(${fx(-x)})`, 15), note([5.0, -1.55], `e^(${fx(-x)}) ≈ ${n(Math.exp(-x))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p) => p < 0, hint: () => [note([-3.8, -1.55], 'eˣ is never negative', 15)] },
    { test: (p, { x }) => Math.abs(p - partial(x, HOPS) * NS) < 0.2 && Math.abs(partial(x, HOPS) - Math.exp(x)) > 0.04, hint: () => [note([-3.8, -1.55], 'more terms still come', 15)] },
    { test: (p, { x }) => Math.abs(p - (1 + x) * NS) < 0.2, hint: () => [note([-3.8, -1.55], 'add every term', 15)] },
  ],
});

// ═════════════════════════ physics.static-equilibrium ═════════════════════════
// 1. Two weights on a seesaw: place the third so the board stays level.
interface SawI { m: [number, number]; x: [number, number]; m3: number }
const sawT = ({ m, x }: SawI) => m[0] * x[0] + m[1] * x[1];
const sawX3 = (i: SawI) => -sawT(i) / i.m3;
const blockH = (m: number) => 0.35 + 0.4 * m;
const weightBlock = (x: number, m: number, role: Role, label = true): El2[] => [
  rect(x - 0.4, 0.06, x + 0.4, 0.06 + blockH(m), role, true, 2),
  ...(label ? [txt([x, blockH(m) + 0.42], `${m} kg`, role, 14)] : []),
];
const seesaw = defineProbe<SawI, number>({
  id: 'physics.static-equilibrium/seesaw-third-weight', concept: 'physics.static-equilibrium', pattern: 'place-point', prompt: 'Place the weight so the board balances.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const m: [number, number] = [r.int(1, 4), r.int(1, 4)], x: [number, number] = [r.sign() * r.int(1, 6), r.sign() * r.int(1, 6)], m3 = r.int(1, 4);
      const i = { m, x, m3 }, x3 = sawX3(i);
      if (x[0] === x[1] || Math.abs(x[0] - x[1]) < 2 || sawT(i) === 0) continue;
      if (Math.abs(x3) > 6 || Math.abs(x3) < 1 || Math.abs(x3 * 2 - Math.round(x3 * 2)) > 1e-9) continue;
      if (Math.abs(x3 - x[0]) < 1 || Math.abs(x3 - x[1]) < 1) continue;
      return i;
    }
  },
  scene: (i) => scene2([-7.2, -2.6, 7.2, 4.4],
    poly([[0, -0.08], [-0.55, -1.0], [0.55, -1.0]], 'fixed', 2, true, true), seg([-1.4, -1.0], [1.4, -1.0], 'fixed', 2),
    seg([-6.2, 0], [6.2, 0], 'given', 7),
    ...[-6, -5, -4, -3, -2, -1, 1, 2, 3, 4, 5, 6].flatMap((x) => [seg([x, -0.15], [x, 0.15], 'fixed', 1.4), txt([x, -0.45], String(Math.abs(x)), 'fixed', 13)]),
    ...weightBlock(i.x[0], i.m[0], 'given'), ...weightBlock(i.x[1], i.m[1], 'given'),
    txt([-5.2, 3.8], `third: ${i.m3} kg`, 'accent', 18), txt([4.6, 3.8], 'marks: 1 m', 'fixed', 14)),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: 0, display: 'numberline' }),
  truth: sawX3,
  live: (i, p) => (typeof p === 'number' ? [...weightBlock(p, i.m3, 'pred', false), txt([p, blockH(i.m3) + 0.95], `${i.m3}·${fx(Math.abs(p))} = ${fx(i.m3 * Math.abs(p))}`, 'pred', 14)] : []),
  reveal: (i) => {
    const x3 = sawX3(i), all = [[i.m[0], i.x[0]], [i.m[1], i.x[1]], [i.m3, x3]] as const;
    const L = all.filter(([, x]) => x < 0).reduce((s, [m, x]) => s - m * x, 0), Rt = all.filter(([, x]) => x > 0).reduce((s, [m, x]) => s + m * x, 0);
    return [...weightBlock(x3, i.m3, 'truth'), truthText([0, 2.9], `${fx(L)} ↺ = ${fx(Rt)} ↻`, 18)];
  },
  hints: (i) => {
    const T = sawT(i), x3 = sawX3(i), lo = x3 > 0 ? x3 - 1.5 : x3 - 0.5;
    return [
      [ring([0, 0], 0.5), note([-4.3, 3.1], 'turns about 0', 15)],
      [arcEl([0, 0], 2.6, T > 0 ? PI / 2 + 0.25 : PI / 2 - 0.25, T > 0 ? PI / 2 - 0.3 : PI / 2 + 0.3, 'hint', undefined, false, 3),
        arr(P(T > 0 ? PI / 2 - 0.3 : PI / 2 + 0.3, 2.6), P(T > 0 ? PI / 2 - 0.42 : PI / 2 + 0.42, 2.6), 'hint', 3),
        note([4.3, 3.1], T > 0 ? 'tips right now' : 'tips left now', 15)],
      [bracket(Math.max(-6, lo), Math.min(6, lo + 2), -1.45)],
      [note([0, 3.1], `need ${i.m3}·d = ${fx(Math.abs(T))}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p + sawX3(i)) < 0.25, hint: () => [note([0, -2.2], 'it must turn back', 14)] },
    { test: (p, i) => i.m3 !== 1 && Math.abs(p + sawT(i)) < 0.25, hint: (i) => [note([0, -2.2], `divide by ${i.m3} kg`, 14)] },
    { test: (p, i) => Math.abs(p + (i.m[0] * i.x[0]) / i.m3) < 0.25 || Math.abs(p + (i.m[1] * i.x[1]) / i.m3) < 0.25, hint: () => [note([0, -2.2], 'count both weights', 14)] },
  ],
});

// 2. A ring held still by three ropes: two pulls are drawn, draw the third.
interface RopeI { F1: V2; F2: V2 }
const ropeF3 = ({ F1, F2 }: RopeI): V2 => [-(F1[0] + F2[0]), -(F1[1] + F2[1])];
const ropeLine = (F: P2, role: Role = 'given'): El2[] => {
  const u = normalize(F), end = scale(u, 6.6);
  return [seg(scale(u, 0.3), end, role, 1.6), pt(end, 'fixed', 5)];
};
/** Corners for text, best first: the ones farthest (in angle) from all three ropes. */
const ropeCorners = (i: RopeI): V2[] => {
  const dirs = [i.F1, i.F2, ropeF3(i)].map((F) => Math.atan2(F[1], F[0]));
  const cs: V2[] = [[-4.9, 3.95], [4.9, 3.95], [-4.9, -3.95], [4.9, -3.95]];
  const clear = (c: V2) => Math.min(...dirs.map((d) => angleDiff(d, Math.atan2(c[1], c[0]))));
  return [...cs].sort((a, b) => clear(b) - clear(a));
};
/** Line k of a text column in corner c (stacking toward the middle). */
const ropeLine2 = (c: V2, k: number): V2 => [c[0], c[1] - Math.sign(c[1]) * 0.7 * k];
const ropes = defineProbe<RopeI, V2>({
  id: 'physics.static-equilibrium/ring-third-rope', concept: 'physics.static-equilibrium', pattern: 'place-vector', prompt: 'Draw the third rope’s pull.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const F1: V2 = [r.int(-4, 4), r.int(-3, 3)], F2: V2 = [r.int(-4, 4), r.int(-3, 3)], i = { F1, F2 }, F3 = ropeF3(i);
      if (norm(F1) < 2 || norm(F2) < 2 || norm(F3) < 2 || Math.abs(F3[0]) > 5 || Math.abs(F3[1]) > 3.5) continue;
      const fs = [F1, F2, F3], ok = fs.every((a, k) => fs.every((b, j) => j <= k || angleDiff(Math.atan2(a[1], a[0]), Math.atan2(b[1], b[0])) > 40 * DEG));
      if (!ok || Math.abs(cross2(F1, F2)) < 1e-9) continue;
      return i;
    }
  },
  scene: ({ F1, F2 }) => scene2([-6.8, -4.4, 6.8, 4.4], { k: 'grid', step: 1, role: 'fixed' },
    ...ropeLine(F1), ...ropeLine(F2), circ([0, 0], 0.3, 'given', false),
    arr([0, 0], F1, 'accent', 3, 'F₁'), arr([0, 0], F2, 'accent', 3, 'F₂'),
    txt(ropeCorners({ F1, F2 })[0]!, 'ring at rest', 'given', 17), txt(ropeCorners({ F1, F2 })[1]!, 'square: 1 N', 'fixed', 14)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ropeF3,
  reveal: (i) => {
    const S = add(i.F1, i.F2);
    return [arr(i.F1, S, 'truth', 2, undefined, true), arr(S, [0, 0], 'truth', 2, undefined, true), truthArrow([0, 0], ropeF3(i), 'F₃'), ...ropeLine(ropeF3(i), 'truth'),
      truthText(ropeLine2(ropeCorners(i)[1]!, 1), 'F₁ + F₂ + F₃ = 0', 16)];
  },
  hints: (i) => {
    const S = vv(add(i.F1, i.F2));
    return [
      [ring([0, 0], 0.55), note(ropeLine2(ropeCorners(i)[0]!, 1), 'no net pull', 15)],
      [note(ropeLine2(ropeCorners(i)[0]!, 2), 'pulls add to 0', 15)],
      [arr(i.F1, S, 'hint', 2.5, 'F₂'), mark(S, 'F₁ + F₂')],
      [arr(S, [0, 0], 'hint', 2.5, undefined, true), note(ropeLine2(ropeCorners(i)[0]!, 3), 'close the loop', 15)],
    ];
  },
  misconceptions: [
    { test: (q, i) => near(q, add(i.F1, i.F2), 0.3), hint: (i) => [note(ropeLine2(ropeCorners(i)[1]!, 2), 'cancel the sum', 15)] },
    { test: (q, i) => near(q, scale(i.F1, -1), 0.3) || near(q, scale(i.F2, -1), 0.3), hint: (i) => [note(ropeLine2(ropeCorners(i)[1]!, 2), 'both pulls count', 15)] },
  ],
});

// 3. A plank on two supports with a load: how hard does the marked support push up?
interface PlankI { L: number; d: number; W: number; Pw: number; ask: 0 | 1 }
const PK = 10;                                      // plank drawn 10 units long, whatever its length in m
const AS = 0.028;                                   // arrow length per newton
const plankSup = ({ L, d, W, Pw, ask }: PlankI) => {
  const dOther = ask === 0 ? L - d : d;            // the load's distance from the OTHER support
  return (W * dOther) / L + Pw / 2;
};
const supX = (k: 0 | 1) => (k === 0 ? 0 : PK);
const supArrow = (k: 0 | 1, F: number, role: Role, label?: string, dash = false): El2[] => [
  arr([supX(k), -0.8 - Math.max(0.05, F * AS)], [supX(k), -0.8], role, 3, undefined, dash),
  ...(label ? [txt([supX(k), -1.15 - Math.max(0.05, F * AS)], label, role, 14)] : []),
];
const plank = defineProbe<PlankI, number>({
  id: 'physics.static-equilibrium/plank-support-push', concept: 'physics.static-equilibrium', pattern: 'set-value', prompt: 'How hard does the marked support push?', difficulty: 3,
  promptFor: ({ ask }) => `How hard does support ${ask === 0 ? 'A' : 'B'} push up?`,
  generate: (r) => {
    for (;;) {
      const L = r.pick([4, 5, 6, 8, 10]), d = r.int(1, L - 1), W = r.pick([20, 30, 40, 50, 60, 80]), Pw = r.pick([0, 0, 20, 40]), ask = r.pick([0, 1] as const);
      const i = { L, d, W, Pw, ask }, t = plankSup(i);
      if (2 * d === L || Math.abs(t - Math.round(t / 5) * 5) > 1e-9 || t <= 0) continue;
      return i;
    }
  },
  scene: (i) => {
    const s = PK / i.L, lx = i.d * s;
    return scene2([-1.6, -4.8, 11.6, 4.5],
      rect(-0.3, 0, PK + 0.3, 0.3, 'given', true, 2),
      ...([0, 1] as const).flatMap((k) => [poly([[supX(k), -0.02], [supX(k) - 0.4, -0.75], [supX(k) + 0.4, -0.75]], 'fixed', 2, true, true), txt([supX(k) + (k ? 0.75 : -0.75), -0.45], k ? 'B' : 'A', k === i.ask ? 'accent' : 'given', 20)]),
      ...Array.from({ length: i.L + 1 }, (_, k) => seg([k * s, 0.3], [k * s, 0.45], 'fixed', 1.2)),
      txt([PK / 2, -1.2], `${i.L} m long`, 'fixed', 14), txt([lx / 2, 0.75], `${i.d} m`, 'fixed', 13),
      rect(lx - 0.5, 0.32, lx + 0.5, 1.2, 'given', true, 2), arr([lx, 1.25 + i.W * AS], [lx, 1.25], 'accent', 3), txt([lx, 1.55 + i.W * AS], `${i.W} N`, 'accent', 15),
      ...(i.Pw ? [arr([PK / 2, 0.15], [PK / 2, 0.15 - i.Pw * AS], 'accent', 2.5, `plank ${i.Pw} N`)] : []),
      txt([supX(i.ask) + (i.ask ? 0.6 : -0.6), -1.6], '?', 'accent', 26));
  },
  widget: (i) => ({ k: 'value', min: 0, max: Math.ceil((i.W + i.Pw) / 10) * 10, step: 5, display: 'slider', start: 0 }),
  truth: plankSup,
  live: (i, p) => {
    if (typeof p !== 'number') return [];
    const other = (1 - i.ask) as 0 | 1, rest = i.W + i.Pw - p;
    return [...supArrow(i.ask, p, 'pred', `${fx(p)} N`), ...(rest > 0 ? supArrow(other, rest, 'pred', `${fx(rest)} N`, true) : [])];
  },
  reveal: (i) => {
    const t = plankSup(i), other = (1 - i.ask) as 0 | 1;
    return [...supArrow(i.ask, t, 'truth', `${fx(t)} N`), ...supArrow(other, i.W + i.Pw - t, 'truth', `${fx(i.W + i.Pw - t)} N`), truthText([PK / 2, -2.5], 'turning cancels too', 16)];
  },
  hints: (i) => {
    const s = PK / i.L, lx = i.d * s, t = plankSup(i), other = (1 - i.ask) as 0 | 1, dOther = i.ask === 0 ? i.L - i.d : i.d;
    const nearAsk = Math.abs(lx - supX(i.ask)) < PK / 2, lo = Math.max(0, Math.floor(t / 10) * 10 - 10), nx = lx < PK / 2 ? 7.8 : 2.2;
    return [
      [ring([lx, 0.75], 0.75), ring([supX(i.ask), -0.4], 0.6)],
      [note([nx, 3.2], nearAsk ? 'load near: more' : 'load far: less', 16)],
      [note([nx, 2.5], `${lo} to ${lo + 20} N`, 16)],
      [ring([supX(other), -0.4], 0.6), note([supX(other) + (other ? -1.4 : 1.4), -1.6], 'pivot here', 14),
        note([PK / 2, -3.4], `? · ${i.L} = ${i.W}·${dOther}${i.Pw ? ` + ${i.Pw}·${n(i.L / 2)}` : ''}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - (i.W + i.Pw) / 2) < 2.5, hint: () => [note([PK / 2, -1.9], 'the load is off-centre', 14)] },
    { test: (p, i) => Math.abs(p - (i.W + i.Pw - plankSup(i))) < 2.5, hint: () => [note([PK / 2, -1.9], 'nearer support pushes more', 14)] },
    { test: (p, i) => Math.abs(p - (i.W + i.Pw)) < 2.5, hint: () => [note([PK / 2, -1.9], 'two supports share it', 14)] },
  ],
});

// ═════════════════════════ physics.action-reaction ═════════════════════════
// 1. A finger presses a block: draw the block's push on the finger (same size, opposite, same line).
type Face = 'left' | 'top' | 'right';
interface FingerI { face: Face; F: V2; m: number }
const blockOf = (face: Face): [number, number, number, number] =>
  face === 'left' ? [0, -2.4, 4.6, 2.4] : face === 'right' ? [-4.6, -2.4, 0, 2.4] : [-2.4, -4.2, 2.4, 0];
/** x of the text column: on the side away from the block. */
const fingerNX = (face: Face) => (face === 'left' ? -4.6 : 4.6);
const finger = defineProbe<FingerI, V2>({
  id: 'physics.action-reaction/finger-push-back', concept: 'physics.action-reaction', pattern: 'place-vector', prompt: 'Draw the block’s push on the finger.', difficulty: 2,
  generate: (r) => {
    const face = r.pick<Face>(['left', 'top', 'right']), m = r.pick([1, 5, 20]);
    for (;;) {
      const a = r.int(2, 4), b = r.int(-2, 2);
      const F: V2 = face === 'left' ? [a, b] : face === 'right' ? [-a, b] : [b, -a];
      if (norm(F) > 4.3) continue;
      return { face, F, m };
    }
  },
  scene: ({ face, F, m }) => {
    const [x0, y0, x1, y1] = blockOf(face), u = normalize(F);
    return scene2([-6.8, -4.7, 6.8, 4.5], { k: 'grid', step: 1, role: 'fixed' },
      ...ground(x0 - 1.2, x1 + 1.2, y0), rect(x0, y0, x1, y1, 'given', true, 2), txt([(x0 + x1) / 2, (y0 + y1) / 2 - 0.55], `${m} kg`, 'given', 16),
      seg(scale(u, -0.3), scale(u, -3.6), 'fixed', 18), txt(add(scale(u, -2.2), scale([-u[1]!, u[0]!], 0.75)), 'finger', 'fixed', 15),
      arr([0, 0], F, 'accent', 3.5, 'on block'), txt([-fingerNX(face), 4.05], 'square: 1 N', 'fixed', 14));
  },
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ F }) => [-F[0], -F[1]],
  live: (_i, q) => (Array.isArray(q) && norm(q) > 0.3 ? [txt(add(q, [0, 0.45]), `${n(norm(q), 1)} N`, 'pred', 14)] : []),
  reveal: ({ F, face }) => [truthArrow([0, 0], [-F[0], -F[1]], 'on finger'), truthText([fingerNX(face), -3.4], `both ${n(norm(F), 1)} N`, 16)],
  hints: ({ F, face }) => {
    const u = normalize(F), X = fingerNX(face);
    return [
      [ring([0, 0], 0.55), note([X, 4.05], 'they touch here', 15)],
      [note([X, 3.35], 'block pushes back', 15)],
      [seg(scale(u, -6), scale(u, 6), 'hint', 1.6, true), note([X, 2.65], 'same line', 15)],
      [circ([0, 0], norm(F), 'hint', true), note([X, 1.95], 'same size', 15)],
    ];
  },
  misconceptions: [
    { test: (q, { F }) => near(q, F, 0.4), hint: ({ face }) => [note([fingerNX(face), -2.7], 'opposite way: at finger', 14)] },
    { test: (q, { F }) => { const u = normalize(scale(F, -1)), c = (q[0] * u[0]! + q[1] * u[1]!); return c > 0.5 && Math.abs(cross2(u, q)) < 0.4 && Math.abs(c - norm(F)) > 0.4; },
      hint: ({ m, face }) => [note([fingerNX(face), -2.7], `same size, even ${m} kg`, 14)] },
    { test: (q, { F, face }) => { const nrm: V2 = face === 'left' ? [-1, 0] : face === 'right' ? [1, 0] : [0, 1]; return Math.abs(cross2(F, nrm)) > 0.5 && Math.abs(cross2(nrm, q)) < 0.3 && q[0] * nrm[0] + q[1] * nrm[1] > 0.5; },
      hint: ({ face }) => [note([fingerNX(face), -2.7], 'along the push line', 14)] },
  ],
});

// 2. A block rests on a table (maybe pressed down or held by a rope): draw the table's push on it.
interface TableI { m: number; kind: 'none' | 'press' | 'rope'; E: number }
const TS = 0.1;                                     // world units per newton (1 square = 10 N)
const tableN = ({ m, kind, E }: TableI) => 10 * m + (kind === 'press' ? E : kind === 'rope' ? -E : 0);
const BH = 1.6;
const table = defineProbe<TableI, V2>({
  id: 'physics.action-reaction/table-normal-force', concept: 'physics.action-reaction', pattern: 'place-vector', prompt: 'Draw the table’s push on the block.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const m = r.int(1, 4), kind = r.pick(['none', 'press', 'press', 'rope', 'rope'] as const), E = r.pick([10, 20, 30]);
      if (kind === 'rope' && E >= 10 * m) continue;
      if (kind === 'press' && 10 * m + E > 60) continue;
      return { m, kind, E: kind === 'none' ? 0 : E };
    }
  },
  scene: ({ m, kind, E }) => scene2([-7, -4.1, 7, 6.6], { k: 'grid', step: 1, role: 'fixed' },
    rect(-6, -0.5, 6, 0, 'fixed', true, 2), seg([-5.4, -0.5], [-5.4, -4.0], 'fixed', 5), seg([5.4, -0.5], [5.4, -4.0], 'fixed', 5),
    rect(-1.7, 0, 1.7, BH, 'given', true, 2), txt([0.85, BH / 2], `${m} kg`, 'given', 16),
    arr([-0.9, BH / 2], [-0.9, BH / 2 - 10 * m * TS], 'accent', 3), txt([-2.2, BH / 2 - 10 * m * TS + 0.2], `weight ${10 * m} N`, 'accent', 15),
    ...(kind === 'press' ? [seg([1.0, BH + E * TS + 0.1], [1.0, BH + E * TS + 1.4], 'fixed', 14), arr([1.0, BH + E * TS], [1.0, BH], 'accent', 3), txt([2.3, BH + 0.5 * E * TS], `hand ${E} N`, 'accent', 15)] : []),
    ...(kind === 'rope' ? [seg([1.0, BH], [1.0, 6.6], 'given', 1.6), arr([1.0, BH], [1.0, BH + E * TS], 'accent', 3), txt([2.3, BH + 0.5 * E * TS], `rope ${E} N`, 'accent', 15)] : []),
    txt([-4.8, 6.0], 'at rest', 'given', 17), txt([4.8, 6.0], 'square: 10 N', 'fixed', 14)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: (i) => [0, tableN(i) * TS],
  live: (_i, q) => (Array.isArray(q) && norm(q) > 0.3 ? [txt(add(q, [-0.9, 0]), `${n(norm(q) / TS)} N`, 'pred', 14)] : []),
  reveal: (i) => [truthArrow([0, 0], [0, tableN(i) * TS]), truthText([0, tableN(i) * TS + 0.45], `N = ${tableN(i)} N`, 16), truthText([-4.5, 1.2], 'up = down', 16)],
  hints: (i) => {
    const down = 10 * i.m + (i.kind === 'press' ? i.E : 0), up = i.kind === 'rope' ? i.E : 0;
    return [
      [ring([0, 0], 0.55), note([-4.8, 5.3], 'they touch here', 15)],
      [arr([-3.2, 2.2], [-3.2, 3.4], 'hint', 2.5), note([-4.8, 4.6], 'table pushes up', 15)],
      [note([-4.8, 3.9], 'at rest: ΣF = 0', 15)],
      [arr([3.4, 4.0], [3.4, 4.0 - down * TS], 'hint', 2.5, `down ${down} N`), ...(up ? [arr([4.4, 4.0 - down * TS], [4.4, 4.0 - down * TS + up * TS], 'hint', 2.5, `up ${up} N`)] : [])],
    ];
  },
  misconceptions: [
    { test: (q) => q[1] < -0.2, hint: () => [note([-3.0, -2.2], 'the table pushes up', 14)] },
    { test: (q, i) => i.kind === 'press' && near(q, [0, 10 * i.m * TS], 0.3), hint: () => [note([-3.0, -2.2], 'the hand presses too', 14)] },
    { test: (q, i) => i.kind === 'rope' && near(q, [0, 10 * i.m * TS], 0.3), hint: () => [note([-3.0, -2.2], 'the rope holds some', 14)] },
    { test: (q, i) => i.kind === 'rope' && near(q, [0, (10 * i.m + i.E) * TS], 0.3), hint: () => [note([-3.0, -2.2], 'rope lifts: table eases', 14)] },
  ],
});

// 3. A block rests on a slope: aim the slope's push on it (straight out of the surface).
interface SlopeI { a: number; dir: 1 | -1 }
const surfAng = ({ a, dir }: SlopeI) => dir * a * DEG;
const slope = defineProbe<SlopeI, number>({
  id: 'physics.action-reaction/slope-normal-direction', concept: 'physics.action-reaction', pattern: 'set-angle', prompt: 'Aim the slope’s push on the block.', difficulty: 2,
  generate: (r) => ({ a: r.pick([15, 20, 25, 30, 35, 40]), dir: r.sign() }),
  scene: (i) => {
    const t = surfAng(i), lo = P(t, -4.6 * i.dir), hi = P(t, 3.4 * i.dir);
    const base = Math.min(lo[1], hi[1]), corner: V2 = [hi[0], base];   // right angle under the high end
    const cBlock = P(t + PI / 2, 0.6);
    return scene2([-5.2, -3.4, 5.2, 3.6],
      poly([lo, hi, corner], 'fixed', 2, true, true), ...ground(-5.2, 5.2, base),
      { k: 'body', pose: { t, x: 0, y: 0 }, shape: [[-0.9, 0], [0.9, 0], [0.9, 1.2], [-0.9, 1.2]], role: 'given' },
      arr(cBlock, [cBlock[0], cBlock[1] - 1.6], 'accent', 3, 'weight'), arcEl(lo, 0.9, i.dir === 1 ? 0 : PI - i.a * DEG, i.dir === 1 ? i.a * DEG : PI, 'given', `${i.a}°`),
      txt([-3.6 * i.dir, 3.2], 'block at rest', 'given', 16));
  },
  widget: () => ({ k: 'angle', center: [0, 0], radius: 2.2, start: 0, snap: 5 * DEG }),
  truth: (i) => surfAng(i) + PI / 2,
  live: (_i, p) => (typeof p === 'number' ? [arr([0, 0], P(p, 2.0), 'pred', 3)] : []),
  reveal: (i) => {
    const t = surfAng(i);
    return [truthArrow([0, 0], P(t + PI / 2, 2.2), 'N'), rightMark([0, 0], P(t), P(t + PI / 2), 0.35, 'truth'), truthText([-3.6 * i.dir, 1.1], '⊥ surface', 18)];
  },
  hints: (i) => {
    const t = surfAng(i);
    return [
      [seg(P(t, -1.4), P(t, 1.4), 'hint', 5), note([-3.6 * i.dir, 2.5], 'the touching surface', 15)],
      [note([-3.6 * i.dir, 1.8], 'out of surface', 15)],
      [arcEl([0, 0], 1.3, t, t + PI, 'hint', undefined, true)],
      [seg(P(t + PI / 2, -2.6), P(t + PI / 2, 2.6), 'hint', 1.6, true), rightMark([0, 0], P(t), P(t + PI / 2), 0.35)],
    ];
  },
  misconceptions: [
    { test: (p) => angleDiff(p, PI / 2) < 6 * DEG, hint: (i) => [note([-3.6 * i.dir, 0.4], '⊥ surface, not straight up', 14)] },
    { test: (p, i) => angleDiff(p, surfAng(i) - PI / 2) < 10 * DEG, hint: (i) => [note([-3.6 * i.dir, 0.4], 'it pushes out, not in', 14)] },
    { test: (p, i) => angleDiff(p, surfAng(i)) < 10 * DEG || angleDiff(p, surfAng(i) + PI) < 10 * DEG, hint: (i) => [note([-3.6 * i.dir, 0.4], 'along is friction’s job', 14)] },
  ],
});

export const probes = [rotE1, turnPoint, oneTurn, expStack, nextSum, negSettle, seesaw, ropes, plank, finger, table, slope];
