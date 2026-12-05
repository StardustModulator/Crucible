// Geometry I: from Pythagoras to curves and surfaces. Every probe is a picture you predict on.
import {
  defineProbe, scene2, scene3, lineScene, gridScene, hop, hops, ring, nudge, bracket, note, mark, ring3, nudge3, note3,
  truthPoint, truthText, shuffled, snapTo, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Rng, type Role, type Scene2, type Scene3,
} from '../kit.ts';
import { dist, norm, sub, add, scale, dot, cross, normalize, homog, rotX, rotY, rotZ, mulV, rotOf, transOf, angleDiff, type Mat } from '@crucible/math';

// ───────────── small 2D helpers ─────────────
const seg = (a: V2, b: V2, role: Role = 'given', width = 2.5, label?: string, dash?: boolean): El2 =>
  ({ k: 'segment', a, b, role, width, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', fill = false, width = 2.5, dash = false): El2 =>
  ({ k: 'polyline', pts, closed: true, fill, role, width, ...(dash ? { dash } : {}) });
const open = (pts: readonly V2[], role: Role = 'given', width = 2.5, dash = false): El2 =>
  ({ k: 'polyline', pts, role, width, ...(dash ? { dash } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const dot2 = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const wedge = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 =>
  ({ k: 'arc', c, r, a0, a1, wedge: true, role, ...(label ? { label } : {}) });
const arc = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', dash = false): El2 =>
  ({ k: 'arc', c, r, a0, a1, role, ...(dash ? { dash } : {}) });
const circ = (c: V2, r: number, role: Role = 'given', fill = false, dash = false): El2 =>
  ({ k: 'circle', c, r, role, fill, ...(dash ? { dash } : {}) });
const arrow = (from: V2, to: V2, role: Role = 'given', width = 2.5, label?: string): El2 =>
  ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const pl = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const mi = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const sc = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const mid = (a: V2, b: V2): V2 => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
const len2 = (a: V2) => Math.hypot(a[0], a[1]);
const unit2 = (a: V2): V2 => { const l = len2(a) || 1; return [a[0] / l, a[1] / l]; };
const pol = (r: number, t: number, c: V2 = [0, 0]): V2 => [c[0] + r * Math.cos(t), c[1] + r * Math.sin(t)];
const rot2 = (p: V2, t: number): V2 => [p[0] * Math.cos(t) - p[1] * Math.sin(t), p[0] * Math.sin(t) + p[1] * Math.cos(t)];
const perpL = (a: V2): V2 => [-a[1], a[0]];
const d2 = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const onGrid = (x: number, s: number) => Math.abs(x / s - Math.round(x / s)) < 1e-9;
const deg = (x: number) => `${Math.round(x)}°`;
const f1 = (x: number) => n(Math.round(x * 10) / 10);
/** Right-angle mark at corner c between unit directions u and v. */
const rightMark = (c: V2, u: V2, v: V2, s = 0.35, role: Role = 'given'): El2 =>
  open([pl(c, sc(u, s)), pl(c, pl(sc(u, s), sc(v, s))), pl(c, sc(v, s))], role, 1.5);
const circlePts = (c: V2, r: number, k = 48, a0 = 0, a1 = 2 * PI): V2[] =>
  Array.from({ length: k + 1 }, (_, i) => pol(r, a0 + ((a1 - a0) * i) / k, c));
/** A filled ring (annulus): outer loop then inner loop backwards, so the hole stays empty. */
const ringFill = (c: V2, r0: number, r1: number, role: Role): El2[] => [
  { k: 'polyline', pts: [...circlePts(c, r1, 64), ...circlePts(c, r0, 64).reverse()], closed: true, fill: true, role, width: 0 },
  circ(c, r1, role), ...(r0 > 0.01 ? [circ(c, r0, role)] : []),
];
/** Point-in-polygon (even–odd). */
function inPoly(p: V2, ps: readonly V2[]): boolean {
  let c = false;
  for (let i = 0, j = ps.length - 1; i < ps.length; j = i++) {
    const [xi, yi] = ps[i]!, [xj, yj] = ps[j]!;
    if ((yi > p[1]) !== (yj > p[1]) && p[0] < ((xj - xi) * (p[1] - yi)) / (yj - yi) + xi) c = !c;
  }
  return c;
}
const segDist = (p: V2, a: V2, b: V2) => {
  const ab = mi(b, a), t = Math.max(0, Math.min(1, ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / (ab[0] ** 2 + ab[1] ** 2 || 1)));
  return d2(p, pl(a, sc(ab, t)));
};
const polyDist = (p: V2, ps: readonly V2[]) => Math.min(...ps.map((a, i) => segDist(p, a, ps[(i + 1) % ps.length]!)));
const grid1: El2 = { k: 'grid', step: 1, role: 'fixed' };
const range = (k: number) => Array.from({ length: k }, (_, i) => i);
/** Try a seeded generator until `ok`; the last try is returned even if it fails (keeps generate total). */
function until<T>(r: Rng, make: (r: Rng) => T, ok: (x: T) => boolean, tries = 400): T {
  let x = make(r);
  for (let k = 0; k < tries && !ok(x); k++) x = make(r);
  return x;
}

// ───────────── small 3D helpers ─────────────
type P3 = [number, number, number];
const p3 = (x: readonly number[]): P3 => [x[0]!, x[1]!, x[2]!];
const circle3 = (c: V3, r: number, u: V3, v: V3, k = 64, a0 = 0, a1 = 2 * PI): P3[] =>
  Array.from({ length: k + 1 }, (_, i) => { const t = a0 + ((a1 - a0) * i) / k; return p3(add(c, add(scale(u, r * Math.cos(t)), scale(v, r * Math.sin(t))))); });
const axes3 = (L = 3.2, labels = true): El3[] => (['x', 'y', 'z'] as const).map((ax, i) => ({
  k: 'arrow3', from: [0, 0, 0], to: [i === 0 ? L : 0, i === 1 ? L : 0, i === 2 ? L : 0], role: ax, width: 2, ...(labels ? { label: ax } : {}),
}));
const t3 = (at: V3, text: string, role: Role = 'given'): El3 => ({ k: 'text3', at, text, role });
const pt3 = (at: V3, role: Role = 'given', label?: string, size = 0.08): El3 => ({ k: 'point3', at, role, size, ...(label ? { label } : {}) });
const s3 = (a: V3, b: V3, role: Role = 'given', dash = false, label?: string, width = 2.5): El3 =>
  ({ k: 'segment3', a, b, role, width, ...(dash ? { dash } : {}), ...(label ? { label } : {}) });
const torusPt = (R: number, r: number, a: number, b: number, c: V3 = [0, 0, 0]): P3 =>
  [c[0] + (R + r * Math.cos(b)) * Math.cos(a), c[1] + (R + r * Math.cos(b)) * Math.sin(a), c[2] + r * Math.sin(b)];
const torusWire = (R: number, r: number, c: V3 = [0, 0, 0], role: Role = 'fixed'): El3[] => [
  ...range(12).map((k): El3 => ({ k: 'path3', role, opacity: 0.6, pts: range(33).map((j) => torusPt(R, r, (k * PI) / 6, (j * 2 * PI) / 32, c)) })),
  ...range(6).map((k): El3 => ({ k: 'path3', role, opacity: 0.6, pts: range(65).map((j) => torusPt(R, r, (j * 2 * PI) / 64, (k * PI) / 3, c)) })),
];

// ═════════════════════════ Pythagoras ═════════════════════════
/** Legs a and b: how long is the hypotenuse? */
const pyHyp = defineProbe<{ a: number; b: number }, number>({
  id: 'geometry.pythagoras/hypotenuse', concept: 'geometry.pythagoras', pattern: 'set-value', prompt: 'How long is the slanted side?', difficulty: 2,
  generate: (r) => {
    if (r() < 0.5) { const [a, b] = r.pick([[3, 4], [4, 3], [6, 8], [8, 6]] as const); return { a, b }; }
    return { a: r.int(2, 7), b: r.int(2, 7) };
  },
  scene: ({ a, b }) => scene2([-1.6, -1.6, 10.4, 9.2], grid1,
    poly([[0, 0], [a, 0], [0, b]], 'given', true),
    rightMark([0, 0], [1, 0], [0, 1], 0.45),
    txt([a / 2, -0.75], String(a), 'given', 20), txt([-0.75, b / 2], String(b), 'given', 20),
    txt(pl(mid([a, 0], [0, b]), sc(unit2([b, a]), 0.8)), 'c = ?', 'accent', 20)),
  widget: () => ({ k: 'value', min: 0, max: 15, step: 0.1, display: 'slider', start: 0 }),
  truth: ({ a, b }) => snapTo(Math.hypot(a, b), 0.1),
  tolerance: 0.15,
  reveal: ({ a, b }) => [seg([a, 0], [0, b], 'truth', 4), txt(pl(mid([a, 0], [0, b]), sc(unit2([b, a]), 1.6)), `c ≈ ${f1(Math.hypot(a, b))}`, 'truth', 20)],
  hints: ({ a, b }) => {
    const c = Math.hypot(a, b), lo = Math.floor(c - 1e-9), m = mid([a, 0], [0, b]), out = unit2([b, a]);
    return [
      [ring(m, 0.9), seg([a, 0], [0, b], 'hint', 4)],
      [note(pl(m, sc(out, 1.6)), `longer than ${Math.max(a, b)}`)],
      [note(pl(m, sc(out, 2.4)), `${lo} ≤ c ≤ ${lo + 1}`)],
      [note([a / 2 + 1.5, b + 0.9], `c² = ${a * a} + ${b * b}`)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => Math.abs(p - (a + b)) < 0.25, hint: ({ a, b }) => [note([a / 2 + 1.5, b + 0.9], 'shortcut is shorter')] },
    { test: (p, { a, b }) => Math.abs(p - Math.max(a, b)) < 0.15, hint: ({ a, b }) => [note([a / 2 + 1.5, b + 0.9], 'longer than both legs')] },
  ],
});

/** Squares on the three sides: the big one holds the other two. */
const pySquares = defineProbe<{ a: number; b: number }, number>({
  id: 'geometry.pythagoras/squares', concept: 'geometry.pythagoras', pattern: 'set-value', prompt: 'How big is the biggest square?', difficulty: 1,
  generate: (r) => ({ a: r.int(1, 4), b: r.int(2, 4) }),
  scene: ({ a, b }) => {
    const big: V2[] = [[a, 0], [a + b, a], [b, a + b], [0, b]];
    return scene2([-b - 1, -a - 1, a + b + 1, a + b + 1], grid1,
      poly([[0, 0], [a, 0], [a, -a], [0, -a]], 'given', true), txt([a / 2, -a / 2], String(a * a), 'given', 20),
      poly([[0, 0], [0, b], [-b, b], [-b, 0]], 'given', true), txt([-b / 2, b / 2], String(b * b), 'given', 20),
      poly([[0, 0], [a, 0], [0, b]], 'accent', true),
      poly(big, 'given', false, 2.5, true), txt([(a + b) / 2, (a + b) / 2 + 0.2], '?', 'accent', 26));
  },
  widget: ({ a, b }) => ({ k: 'value', min: 0, max: Math.max(40, (a + b) ** 2 + 4), step: 1, display: 'slider', start: 0 }),
  truth: ({ a, b }) => a * a + b * b,
  reveal: ({ a, b }) => [poly([[a, 0], [a + b, a], [b, a + b], [0, b]], 'truth', true, 3), truthText([(a + b) / 2, (a + b) / 2 + 0.2], `${a * a} + ${b * b} = ${a * a + b * b}`, 20)],
  hints: ({ a, b }) => [
    [ring([(a + b) / 2, (a + b) / 2], Math.max(1, (a + b) / 3))],
    [note([(a + b) / 2, a + b + 0.5], 'big = small + small')],
    [note([(a + b) / 2, (a + b) / 2 - 0.7], `more than ${Math.max(a * a, b * b)}`)],
    [ring([a / 2, -a / 2], Math.max(0.6, a * 0.7)), ring([-b / 2, b / 2], Math.max(0.6, b * 0.7)), note([(a + b) / 2, (a + b) / 2 - 0.7], `${a * a} + ${b * b}`)],
  ],
  misconceptions: [{ test: (p, { a, b }) => p === (a + b) ** 2, hint: ({ a, b }) => [note([(a + b) / 2, a + b + 0.5], 'add the areas')] }],
});

// ═════════════════════════ Points and lines ═════════════════════════
const exitBox = (A: V2, d: V2, L: number): V2 => {
  let t = Infinity;
  for (const i of [0, 1] as const) if (d[i] !== 0) t = Math.min(t, ((Math.sign(d[i]) * L) - A[i]) / d[i]);
  return [snapTo(A[0] + t * d[0], 1e-6), snapTo(A[1] + t * d[1], 1e-6)];
};
const DIRS: V2[] = [[1, 0], [0, 1], [1, 1], [1, 2], [2, 1], [1, 3], [3, 1]];

/** A ray from A through B: where does it leave the box? */
const rayExit = defineProbe<{ A: V2; B: V2; E: V2 }, V2>({
  id: 'geometry.points-lines/ray-exit', concept: 'geometry.points-lines', pattern: 'place-point', prompt: 'Where does the ray leave the box?', difficulty: 1,
  generate: (r) => until(r, (r) => {
    const A: V2 = [r.int(-4, 4), r.int(-4, 4)], [dx, dy] = r.pick(DIRS), d: V2 = [dx * r.sign(), dy * r.sign()];
    const B: V2 = [A[0] + d[0], A[1] + d[1]];
    return { A, B, E: exitBox(A, d, 5) };
  }, ({ B, E }) => Math.abs(B[0]) <= 4 && Math.abs(B[1]) <= 4 && onGrid(E[0], 0.5) && onGrid(E[1], 0.5) && d2(B, E) >= 2.5),
  scene: ({ A, B }) => gridScene(6,
    poly([[-5, -5], [5, -5], [5, 5], [-5, 5]], 'given', false, 2.5),
    arrow(A, B, 'accent', 3), dot2(A, 'given', 'A', 7), dot2(B, 'given', 'B', 7)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ E }) => E,
  reveal: ({ A, E }) => [seg(A, E, 'truth', 3), truthPoint(E, 'exit')],
  hints: ({ A, B, E }) => {
    const d = mi(B, A), steps: El2[] = [];
    for (let k = 1; k <= 8; k++) { const p = pl(B, sc(d, k)); if (Math.abs(p[0]) > 5.01 || Math.abs(p[1]) > 5.01) break; steps.push(arrow(pl(B, sc(d, k - 1)), p, 'hint', 2)); }
    const along: V2 = Math.abs(Math.abs(E[0]) - 5) < 1e-9 ? [0, 1] : [1, 0];
    return [
      [ring(A), ring(B)],
      [nudge(B, pl(B, sc(unit2(d), 1.6)), 'keep going')],
      [seg(pl(E, sc(along, -1.2)), pl(E, sc(along, 1.2)), 'hint', 7)],
      steps.length ? steps.slice(0, 2) : [nudge(B, pl(B, d))],
    ];
  },
  misconceptions: [{ test: (p, { A, B }) => d2(p, exitBox(A, mi(A, B), 5)) < 0.3, hint: ({ A, B }) => [note(pl(A, [0, -0.8]), 'a ray goes A → B'), nudge(A, pl(A, sc(unit2(mi(B, A)), 1.5)))] }],
});

/** The line through A and B: where does it cross the x-axis? */
const crossAxis = defineProbe<{ A: V2; B: V2; x0: number }, number>({
  id: 'geometry.points-lines/cross-axis', concept: 'geometry.points-lines', pattern: 'place-point', prompt: 'Where does the line cross the axis?', difficulty: 2,
  generate: (r) => until(r, (r) => {
    const s = r.sign(), A: V2 = [r.int(-5, 5), s * r.int(2, 5)], [dx, dy] = r.pick([[1, 1], [2, 1], [1, 2], [3, 1], [1, 3], [3, 2], [2, 3]] as const);
    const d: V2 = [dx * r.sign(), dy * (r.sign())], B: V2 = [A[0] + d[0], A[1] + d[1]];
    return { A, B, x0: A[0] - (A[1] * d[0]) / d[1] };
  }, ({ A, B, x0 }) => Math.sign(A[1]) === Math.sign(B[1]) && B[1] !== 0 && Math.abs(B[0]) <= 6 && Math.abs(B[1]) <= 6
    && onGrid(x0, 0.5) && Math.abs(x0) <= 7 && Math.abs(x0) >= 0.5 && Math.abs(x0 - A[0]) >= 1 && Math.abs(x0 - B[0]) >= 1),
  scene: ({ A, B }) => gridScene(8,
    seg(pl(A, sc(mi(A, B), 0.6)), pl(B, sc(mi(B, A), 0.6)), 'given', 2.5),
    dot2(A, 'given', 'A', 7), dot2(B, 'given', 'B', 7), txt([0.9, 7.2], 'x-axis ↓', 'fixed', 13)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.5, display: 'numberline', start: 0 }),
  truth: ({ x0 }) => x0,
  tolerance: 0.2,
  reveal: ({ A, B, x0 }) => { const far = Math.abs(A[1]) > Math.abs(B[1]) ? A : B; return [seg(far, [x0, 0], 'truth', 3), truthPoint([x0, 0], n(x0))]; },
  hints: ({ A, B, x0 }) => {
    const [near, far] = Math.abs(A[1]) < Math.abs(B[1]) ? [A, B] : [B, A];
    const step = mi(near, far);
    return [
      [ring(A), ring(B)],
      [nudge(near, pl(near, sc(unit2(step), 1.4)), 'toward axis')],
      [bracket(x0 - 1, x0 + 1)],
      [arrow(near, pl(near, step), 'hint', 2), ...(Math.abs(near[1] + step[1]) > 0.01 && Math.sign(near[1] + step[1]) === Math.sign(near[1]) ? [arrow(pl(near, step), pl(near, sc(step, 2)), 'hint', 2)] : [])],
    ];
  },
  misconceptions: [{ test: (p, { A, B }) => p === A[0] || p === B[0], hint: ({ A, B }) => [note([0, Math.sign(A[1]) * 7], 'follow the slant'), nudge(A, B)] }],
});

// ═════════════════════════ Distance ═════════════════════════
/** Two grid points: how far apart? */
const gridDist = defineProbe<{ A: V2; B: V2 }, number>({
  id: 'geometry.distance/grid-points', concept: 'geometry.distance', pattern: 'set-value', prompt: 'How far apart are the points?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ A: [r.int(-5, 5), r.int(-5, 5)] as V2, B: [r.int(-5, 5), r.int(-5, 5)] as V2 }),
    ({ A, B }) => A[0] !== B[0] && A[1] !== B[1] && Math.abs(A[0] - B[0]) <= 7 && Math.abs(A[1] - B[1]) <= 7),
  scene: ({ A, B }) => gridScene(6, seg(A, B, 'given', 2.5), dot2(A, 'given', 'A', 7), dot2(B, 'given', 'B', 7)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.1, display: 'slider', start: 0 }),
  truth: ({ A, B }) => snapTo(dist(A, B), 0.1),
  tolerance: 0.15,
  reveal: ({ A, B }) => [seg(A, B, 'truth', 4), truthText(pl(mid(A, B), sc(unit2(perpL(mi(B, A))), 0.8)), `≈ ${f1(dist(A, B))}`)],
  hints: ({ A, B }) => {
    const K: V2 = [B[0], A[1]], dx = Math.abs(B[0] - A[0]), dy = Math.abs(B[1] - A[1]), d = Math.hypot(dx, dy), lo = Math.floor(d - 1e-9);
    return [
      [ring(A), ring(B)],
      [seg(A, K, 'hint', 2.5, undefined, true), seg(K, B, 'hint', 2.5, undefined, true), rightMark(K, unit2(mi(A, K)), unit2(mi(B, K)), 0.35, 'hint')],
      [note([0, 5.4], `${lo} ≤ d ≤ ${lo + 1}`)],
      [note(pl(mid(A, K), [0, -0.5 * Math.sign(B[1] - A[1] || 1)]), String(dx)), note(pl(mid(K, B), [0.5 * Math.sign(B[0] - A[0] || 1), 0]), String(dy)), note([0, -5.4], `d² = ${dx * dx} + ${dy * dy}`)],
    ];
  },
  misconceptions: [{ test: (p, { A, B }) => p === Math.abs(A[0] - B[0]) + Math.abs(A[1] - B[1]), hint: () => [note([0, -5.4], 'straight, not along grid')] }],
});

/** Swing P about C down onto the axis: where does it land? */
const swing = defineProbe<{ c: number; o: V2 }, number>({
  id: 'geometry.distance/swing-down', concept: 'geometry.distance', pattern: 'place-point', prompt: 'Swing P down: where does it land?', difficulty: 2,
  generate: (r) => ({ c: r.int(-6, -3), o: r.pick([[3, 4], [4, 3], [0, 4], [0, 5], [-3, 4], [2, 2], [1, 3], [3, 3], [2, 5], [-2, 3], [-4, 3], [3, 1]] as const) as V2 }),
  scene: ({ c, o }) => {
    const C: V2 = [c, 0], P = pl(C, o), R = len2(o), th = Math.atan2(o[1], o[0]), te = th * 0.45;
    return scene2([-8.5, -1.6, 9.5, 6.6], grid1, { k: 'numberline', from: -8, to: 9, step: 1, role: 'fixed' },
      seg(C, P, 'given', 2.5), dot2(C, 'given', 'C', 7), dot2(P, 'accent', 'P', 8),
      arc(C, R, th, te, 'accent', true), arrow(pol(R, te + 0.06, C), pol(R, te, C), 'accent', 2.5, 'swing'));
  },
  widget: ({ c }) => ({ k: 'value', min: -8, max: 9, step: 0.1, display: 'numberline', start: c }),
  truth: ({ c, o }) => snapTo(c + len2(o), 0.1),
  tolerance: 0.2,
  reveal: ({ c, o }) => [arc([c, 0], len2(o), Math.atan2(o[1], o[0]), 0, 'truth'), truthPoint([c + len2(o), 0], f1(c + len2(o)))],
  hints: ({ c, o }) => {
    const C: V2 = [c, 0], P = pl(C, o), d = len2(o), lo = Math.floor(d - 1e-9), K: V2 = [P[0], 0];
    return [
      [ring(C), ring(P)],
      [nudge([c, -0.9], [c + 2, -0.9], 'same length')],
      [bracket(c + lo, c + lo + 1)],
      [seg(C, K, 'hint', 2.5, undefined, true), seg(K, P, 'hint', 2.5, undefined, true), note([P[0] + 1.6, P[1] + 0.3], `${o[0] * o[0]} + ${o[1] * o[1]} = d²`)],
    ];
  },
  misconceptions: [
    { test: (p, { c, o }) => Math.abs(p - (c + o[0])) < 0.2 && o[0] !== len2(o), hint: ({ c, o }) => [note([c + o[0], 6], 'swing, don’t drop')] },
    { test: (p, { c, o }) => Math.abs(p - (c + Math.abs(o[0]) + o[1])) < 0.2, hint: ({ c }) => [note([c + 3, 6], 'straight-line length')] },
  ],
});

// ═════════════════════════ Angles ═════════════════════════
const TURN_LABEL: Record<number, string> = { 90: '¼ turn ↺', [-90]: '¼ turn ↻', 180: '½ turn ↺', 45: '⅛ turn ↺', [-45]: '⅛ turn ↻', 270: '¾ turn ↺' };

/** A ray turns by a fraction of a turn: where does it point now? */
const quarterTurn = defineProbe<{ t0: number; turn: number }, number>({
  id: 'geometry.angles/quarter-turn', concept: 'geometry.angles', pattern: 'set-angle', prompt: 'Where does the ray point now?', difficulty: 1,
  generate: (r) => ({ t0: r.int(0, 23) * 15, turn: r.pick([90, -90, 90, -90, 180, 45, -45, 270]) }),
  scene: ({ t0, turn }) => {
    const a = t0 * DEG, s = Math.sign(turn), e = a + s * 0.7;
    return scene2([-3.4, -3, 3.4, 3], circ([0, 0], 2.2, 'fixed', false, true),
      arrow([0, 0], pol(2.2, a), 'given', 3, 'start'), dot2([0, 0], 'given', undefined, 5),
      arc([0, 0], 0.9, a + s * 0.12, e, 'accent'), arrow(pol(0.9, e - s * 0.08), pol(0.9, e), 'accent', 2.5),
      txt(pol(1.6, a + s * 0.45), TURN_LABEL[turn]!, 'accent', 15));
  },
  widget: ({ t0 }) => ({ k: 'angle', center: [0, 0], radius: 2.2, start: t0 * DEG, snap: 15 * DEG }),
  truth: ({ t0, turn }) => ((t0 + turn + 720) % 360) * DEG,
  reveal: ({ t0, turn }) => [arrow([0, 0], pol(2.2, (t0 + turn) * DEG), 'truth', 3.5), arc([0, 0], 1.3, t0 * DEG, (t0 + turn) * DEG, 'truth')],
  hints: ({ t0, turn }) => {
    const a = t0 * DEG, b = (t0 + turn) * DEG, s = Math.sign(turn);
    return [
      [ring(pol(2.2, a), 0.4)],
      [{ k: 'param', role: 'hint', width: 2.5, from: 0, to: 1, f: (u) => pol(2.7, a + s * 0.9 * u) }, note(pol(3.0, a + s * 0.5), s > 0 ? 'counter-clockwise' : 'clockwise', 14)],
      [wedge([0, 0], 2.2, b - 22 * DEG, b + 22 * DEG, 'hint')],
      [seg([0, 0], pol(2.2, a + (b - a) / 2), 'hint', 2.5, 'halfway', true)],
    ];
  },
  misconceptions: [{ test: (p, { t0, turn }) => turn !== 180 && angleDiff(p, (t0 - turn) * DEG) < 8 * DEG, hint: ({ t0, turn }) => [note(pol(1.6, (t0 - turn / 2) * DEG), 'other way round')] }],
});

/** How wide is the angle between two rays? */
const measure = defineProbe<{ phi: number; a: number }, number>({
  id: 'geometry.angles/measure', concept: 'geometry.angles', pattern: 'set-value', prompt: 'How many degrees is the angle?', difficulty: 2,
  generate: (r) => ({ phi: r.int(0, 11) * 30, a: r.pick([30, 45, 60, 90, 120, 135, 150]) }),
  scene: ({ phi, a }) => scene2([-3.4, -3, 3.4, 3],
    arrow([0, 0], pol(2.6, phi * DEG), 'given', 3), arrow([0, 0], pol(2.6, (phi + a) * DEG), 'given', 3),
    wedge([0, 0], 0.8, phi * DEG, (phi + a) * DEG, 'accent'), txt(pol(1.25, (phi + a / 2) * DEG), '?', 'accent', 20)),
  widget: () => ({ k: 'value', min: 0, max: 180, step: 15, display: 'slider', start: 0 }),
  truth: ({ a }) => a,
  reveal: ({ phi, a }) => [wedge([0, 0], 1.0, phi * DEG, (phi + a) * DEG, 'truth'), truthText(pol(1.6, (phi + a / 2) * DEG), `${a}°`)],
  hints: ({ phi, a }) => [
    [ring(pol(0.8, (phi + a / 2) * DEG), 0.5)],
    [seg([0, 0], pol(2.4, (phi + 90) * DEG), 'hint', 2, undefined, true), rightMark([0, 0], pol(1, phi * DEG), pol(1, (phi + 90) * DEG), 0.3, 'hint'), note(pol(2.75, (phi + 90) * DEG), '90°')],
    [note([0, -2.6], a < 90 ? 'between 0° and 90°' : a === 90 ? 'a square corner' : 'between 90° and 180°')],
    [...range(a / 15 + 1).map((k) => seg([0, 0], pol(1.9, (phi + 15 * k) * DEG), 'hint', 1)), note(pol(2.3, (phi + a / 2) * DEG), '15° each', 13)],
  ],
  misconceptions: [{ test: (p, { a }) => a !== 90 && p === 180 - a, hint: ({ phi, a }) => [note(pol(2.4, (phi + a / 2) * DEG), 'the inner opening')] }],
});

// ═════════════════════════ Triangles ═════════════════════════
/** Triangle with base angles α, β: corners A=(0,0), B=(L,0), apex C (scaled to fit). */
function tri(al: number, be: number): { A: V2; B: V2; C: V2 } {
  const ga = 180 - al - be, L = 7, AC = (L * Math.sin(be * DEG)) / Math.sin(ga * DEG);
  let C = pol(AC, al * DEG);
  const s = Math.min(1, 4.6 / C[1]);
  C = sc(C, s);
  return { A: [0, 0], B: [L * s, 0], C };
}

const thirdAngle = defineProbe<{ al: number; be: number }, number>({
  id: 'geometry.triangles/third-angle', concept: 'geometry.triangles', pattern: 'set-value', prompt: 'How big is the third angle?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ al: r.int(6, 16) * 5, be: r.int(6, 16) * 5 }), ({ al, be }) => 180 - al - be >= 40),
  scene: ({ al, be }) => {
    const { A, B, C } = tri(al, be), cb = Math.atan2(B[1] - C[1], B[0] - C[0]), ca = Math.atan2(A[1] - C[1], A[0] - C[0]);
    return scene2([-1.2, -4.6, 8.2, 5.6], poly([A, B, C], 'given', true),
      wedge(A, 0.8, 0, al * DEG, 'given'), txt(pol(1.35, (al / 2) * DEG, A), `${al}°`, 'given', 15),
      wedge(B, 0.8, PI - be * DEG, PI, 'given'), txt(pol(1.35, PI - (be / 2) * DEG, B), `${be}°`, 'given', 15),
      wedge(C, 0.7, cb, ca, 'accent'), txt(pol(1.25, (cb + ca) / 2, C), '?', 'accent', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 180, step: 5, display: 'slider', start: 0 }),
  truth: ({ al, be }) => 180 - al - be,
  reveal: ({ al, be }) => { const { A, B, C } = tri(al, be), cb = Math.atan2(B[1] - C[1], B[0] - C[0]), ca = Math.atan2(A[1] - C[1], A[0] - C[0]); return [wedge(C, 0.8, cb, ca, 'truth'), truthText(pol(1.4, (cb + ca) / 2, C), `${180 - al - be}°`, 17)]; },
  hints: ({ al, be }) => {
    const { C } = tri(al, be), O: V2 = [3.5, -3.8];
    return [
      [ring(C, 0.7)],
      [note([3.5, -1.4], 'all three = 180°')],
      [arc(O, 1.6, 0, PI, 'hint'), seg([O[0] - 2, O[1]], [O[0] + 2, O[1]], 'hint', 2), wedge(O, 1.4, PI - al * DEG, PI, 'hint'), wedge(O, 1.4, 0, be * DEG, 'hint'), note([O[0] + 2.8, O[1] + 0.4], 'half turn', 13)],
      [note([3.5, -1.4], `${al} + ${be} = ${al + be}`)],
    ];
  },
  misconceptions: [
    { test: (p, { al, be }) => p === al + be, hint: () => [note([3.5, -1.4], 'what is left of 180°')] },
    { test: (p, { al, be }) => p === 360 - al - be, hint: () => [note([3.5, -1.4], 'half turn, not full')] },
  ],
});

/** Two corners of a triangle are given as wedges: open the third. */
const thirdWedge = defineProbe<{ al: number; be: number }, number>({
  id: 'geometry.triangles/third-wedge', concept: 'geometry.triangles', pattern: 'set-angle', prompt: 'Open the third corner of the triangle.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ al: r.int(5, 16) * 5, be: r.int(5, 16) * 5 }), ({ al, be }) => 180 - al - be >= 30),
  scene: ({ al, be }) => {
    const A: V2 = [0, 0], B: V2 = [3.6, 0], O: V2 = [8, 0];
    const corner = (c: V2, a: number, lab: string): El2[] => [seg(c, pl(c, [2, 0]), 'given', 3), seg(c, pol(2, a * DEG, c), 'given', 3), wedge(c, 0.75, 0, a * DEG, 'given'), txt(pl(c, [1, -0.55]), `${lab} ${a}°`, 'given', 15)];
    return scene2([-0.8, -1.8, 11, 3.2], ...corner(A, al, '1:'), ...corner(B, be, '2:'),
      seg(O, pl(O, [2.4, 0]), 'given', 3), dot2(O, 'given'), txt(pl(O, [1, -0.55]), '3: ?', 'accent', 15));
  },
  widget: () => ({ k: 'angle', center: [8, 0], radius: 2.2, start: PI, snap: 5 * DEG }),
  truth: ({ al, be }) => (180 - al - be) * DEG,
  reveal: ({ al, be }) => [wedge([8, 0], 1.0, 0, (180 - al - be) * DEG, 'truth'), truthText([9.2, 2.6], `${180 - al - be}°`)],
  hints: ({ al, be }) => [
    [ring(pol(0.6, (al / 2) * DEG), 0.6), ring(pol(0.6, (be / 2) * DEG, [3.6, 0]), 0.6)],
    [note([5.6, 2.7], 'sum = half turn')],
    [arc([8, 0], 1.6, 0, PI, 'hint'), seg([5.8, 0], [8, 0], 'hint', 2)],
    [wedge([8, 0], 1.3, PI - al * DEG, PI, 'hint'), note(pol(1.9, PI - (al / 2) * DEG, [8, 0]), `${al}°`, 13)],
  ],
  misconceptions: [{ test: (p, { al, be }) => angleDiff(p, (al + be) * DEG) < 8 * DEG, hint: () => [note([5.6, 2.7], 'the part left over')] }],
});

// ═════════════════════════ Similar triangles ═════════════════════════
const scaleCorner = defineProbe<{ A: V2; u: V2; v: V2; k: number }, V2>({
  id: 'geometry.similar-triangles/scale-corner', concept: 'geometry.similar-triangles', pattern: 'place-point', prompt: 'Where does the scaled corner land?', difficulty: 2,
  generate: (r) => until(r, (r) => {
    const k = r.pick([2, 2, 3]);
    return { A: [r.int(0, 1), r.int(0, 1)] as V2, u: [r.int(2, k === 3 ? 3 : 4), r.int(-1, 1)] as V2, v: [r.int(-1, 2), r.int(2, k === 3 ? 3 : 4)] as V2, k };
  }, ({ A, u, v, k }) => A[0] + k * Math.max(u[0], v[0]) <= 11 && A[1] + k * v[1] <= 10 && A[1] + k * u[1] >= -2 && A[0] + k * v[0] >= -2),
  scene: ({ A, u, v, k }) => {
    const B = pl(A, u), C = pl(A, v), B2 = pl(A, sc(u, k));
    return scene2([-2.5, -2.5, 12.5, 11], grid1, poly([A, B, C], 'given', true),
      dot2(A, 'given', 'A', 6), dot2(B, 'given', 'B', 6), dot2(C, 'accent', 'C', 7),
      seg(A, B2, 'given', 2.5, undefined, true), dot2(B2, 'given', 'B′', 6), txt(pl(mid(B, B2), [0, -0.6]), `× ${k}`, 'accent', 18));
  },
  widget: ({ A, v }) => ({ k: 'point', start: pl(A, v), snap: 0.5 }),
  truth: ({ A, v, k }) => pl(A, sc(v, k)),
  reveal: ({ A, u, v, k }) => [poly([A, pl(A, sc(u, k)), pl(A, sc(v, k))], 'truth', false, 3), truthPoint(pl(A, sc(v, k)), 'C′')],
  hints: ({ A, v, k }) => {
    const C = pl(A, v);
    return [
      [ring(C)],
      [nudge(C, pl(C, sc(unit2(v), 1.4)), 'same direction')],
      [seg(A, pl(A, sc(v, k + 0.6)), 'hint', 2, undefined, true)],
      [arrow(A, C, 'hint', 2.5), arrow(C, pl(C, v), 'hint', 2.5), note(pl(pl(C, sc(v, 0.5)), [0.9, 0]), `${k} × AC`)],
    ];
  },
  misconceptions: [{ test: (p, { A, u, v, k }) => d2(p, pl(pl(A, v), sc(u, k - 1))) < 0.3, hint: ({ A, v }) => [note(pl(pl(A, v), [0, 1.1]), 'stretch from A')] }],
});

const missingSide = defineProbe<{ a: number; b: number; k: number }, number>({
  id: 'geometry.similar-triangles/missing-side', concept: 'geometry.similar-triangles', pattern: 'set-value', prompt: 'How tall is the big triangle?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ a: r.int(1, 4), b: r.int(1, 4), k: r.pick([1.5, 2, 2.5, 3]) }), ({ a, b, k }) => onGrid(a * k, 0.5) && onGrid(b * k, 0.5) && b * k <= 8 && a * k <= 9 && a !== b),
  scene: ({ a, b, k }) => {
    const x0 = a + 1.5;
    return scene2([-1, -1.6, x0 + a * k + 1.5, b * k + 1.4], grid1,
      poly([[0, 0], [a, 0], [0, b]], 'given', true), rightMark([0, 0], [1, 0], [0, 1], 0.3),
      txt([a / 2, -0.6], String(a), 'given', 17), txt([-0.5, b / 2], String(b), 'given', 17),
      poly([[x0, 0], [x0 + a * k, 0], [x0, b * k]], 'given', true), rightMark([x0, 0], [1, 0], [0, 1], 0.3),
      txt([x0 + (a * k) / 2, -0.6], n(a * k), 'given', 17), txt([x0 - 0.5, (b * k) / 2], '?', 'accent', 20));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ b, k }) => b * k,
  reveal: ({ a, b, k }) => [seg([a + 1.5, 0], [a + 1.5, b * k], 'truth', 4), truthText([a + 0.6, (b * k) / 2], n(b * k))],
  hints: ({ a, b, k }) => {
    const x0 = a + 1.5;
    return [
      [ring([a / 2, 0], Math.max(0.6, a / 2 + 0.2)), ring([x0 + (a * k) / 2, 0], (a * k) / 2 + 0.2)],
      [nudge([a / 2, -1.2], [x0 + (a * k) / 2, -1.2], 'scale by ?')],
      [note([x0 + (a * k) / 2 + 0.5, (b * k) / 2 + 0.5], `${n(a * k)} ÷ ${a}`)],
      [note([x0 + (a * k) / 2 + 0.5, (b * k) / 2 + 0.5], `every side × ${n(k)}`)],
    ];
  },
  misconceptions: [{ test: (p, { a, b, k }) => p === b + a * k - a, hint: ({ a, b, k }) => [note([a + 1.5 + (a * k) / 2 + 0.5, (b * k) / 2 - 0.5], 'times, not plus')] }],
});

export const probes = [
  pyHyp, pySquares, rayExit, crossAxis, gridDist, swing, quarterTurn, measure, thirdAngle, thirdWedge, scaleCorner, missingSide,
];
void [hop, hops, mark, ring3, nudge3, note3, lineScene, shuffled, norm, sub, dot, cross, normalize, homog, rotX, rotY, rotZ, mulV, rotOf, transOf, inPoly, polyDist, ringFill, circlePts, circle3, axes3, t3, pt3, s3, torusWire];
export type { Mat, Scene2, Scene3 };
