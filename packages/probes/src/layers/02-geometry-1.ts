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
const gridNA: El2 = { k: 'grid', step: 1, role: 'fixed', axes: false };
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
      [seg([a, 0], [0, b], 'hint', 5), ring(m, 0.5)],
      [note([8.4, 8.2], `longer than ${Math.max(a, b)}`), nudge(pl(m, sc(out, 1.3)), pl(m, sc(out, 0.5)))],
      [note([8.4, 7.3], `${lo} ≤ c ≤ ${lo + 1}`)],
      [note([8.4, 6.4], `c² = ${a * a} + ${b * b}`)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => Math.abs(p - (a + b)) < 0.25, hint: () => [note([8.4, 5.5], 'shortcut is shorter')] },
    { test: (p, { a, b }) => Math.abs(p - Math.max(a, b)) < 0.15, hint: () => [note([8.4, 5.5], 'longer than legs')] },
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
    [note([(a + b) / 2, (a + b) / 2 - 0.45], `more than ${Math.max(a * a, b * b)}`, 14)],
    [nudge([a / 2 + 0.3, -a / 2], [(a + b) / 2 + 0.2, (a + b) / 2 - 0.9], '+'), nudge([-b / 2, b / 2 + 0.3], [(a + b) / 2 - 0.4, (a + b) / 2 + 0.3], '+')],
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
    dot2(A, 'given', 'A', 7), dot2(B, 'given', 'B', 7), txt([7.6, 0.45], 'x', 'fixed', 15)),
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
    return scene2([-3.6, -3.3, 3.6, 3.3], circ([0, 0], 2.2, 'fixed', false, true),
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
      [{ k: 'param', role: 'hint', width: 2.5, from: 0, to: 0.97, f: (u) => pol(2.6, a + s * 0.9 * u) }, arrow(pol(2.6, a + s * 0.85), pol(2.6, a + s * 0.9), 'hint'), note(pol(3.05, a + s * 0.45), s > 0 ? 'counter-clockwise' : 'clockwise', 14)],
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
  scene: ({ phi, a }) => scene2([-4, -3.3, 4, 3.3],
    arrow([0, 0], pol(2.9, phi * DEG), 'given', 3), arrow([0, 0], pol(2.9, (phi + a) * DEG), 'given', 3), dot2([0, 0], 'given', undefined, 5),
    wedge([0, 0], 0.9, phi * DEG, (phi + a) * DEG, 'accent'), txt(pol(1.35, (phi + a / 2) * DEG), '?', 'accent', 20)),
  widget: () => ({ k: 'value', min: 0, max: 180, step: 15, display: 'slider', start: 0 }),
  truth: ({ a }) => a,
  reveal: ({ phi, a }) => [wedge([0, 0], 1.1, phi * DEG, (phi + a) * DEG, 'truth'), truthText(pol(1.75, (phi + a / 2) * DEG), `${a}°`)],
  hints: ({ phi, a }) => {
    const back = (phi + a / 2 + 180) * DEG, at = (k: number): V2 => pl(pol(2.3, back), [0, -0.45 * k]);
    return [
      [arc([0, 0], 1.15, phi * DEG, (phi + a) * DEG, 'hint')],
      [seg([0, 0], pol(2.5, (phi + 90) * DEG), 'hint', 2, undefined, true), rightMark([0, 0], pol(1, phi * DEG), pol(1, (phi + 90) * DEG), 0.3, 'hint'), note(pol(2.85, (phi + 90) * DEG), '90°', 14)],
      [note(at(0), a < 90 ? 'less than 90°' : a === 90 ? 'a square corner' : 'more than 90°')],
      [...range(a / 15 + 1).map((k) => seg([0, 0], pol(2.1, (phi + 15 * k) * DEG), 'hint', 1)), note(at(1), '15° each', 14)],
    ];
  },
  misconceptions: [{ test: (p, { a }) => a !== 90 && p === 180 - a, hint: ({ phi, a }) => [note(pl(pol(2.3, (phi + a / 2 + 180) * DEG), [0, -0.9]), 'the inner opening')] }],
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
    const { C } = tri(al, be), O: V2 = [2.4, -4.1];
    return [
      [ring(C, 0.7)],
      [note([3.5, -1.2], 'all three = 180°')],
      [arc(O, 1.6, 0, PI, 'hint'), seg([O[0] - 2, O[1]], [O[0] + 2, O[1]], 'hint', 2), wedge(O, 1.4, PI - al * DEG, PI, 'hint'), wedge(O, 1.4, 0, be * DEG, 'hint'), note([O[0] - 2.9, O[1] + 0.3], 'half turn', 13)],
      [note([6.6, -3.2], `${al} + ${be} = ${al + be}`)],
    ];
  },
  misconceptions: [
    { test: (p, { al, be }) => p === al + be, hint: () => [note([6.6, -2.4], 'what is left?')] },
    { test: (p, { al, be }) => p === 360 - al - be, hint: () => [note([6.6, -2.4], 'half turn, not full')] },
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
      [nudge(pl(A, sc(unit2(perpL(v)), 0.5)), pl(pl(A, sc(unit2(perpL(v)), 0.5)), sc(unit2(v), 1.6)), 'same direction')],
      [seg(A, pl(A, sc(v, k + 0.6)), 'hint', 2, undefined, true)],
      [arrow(A, C, 'hint', 2.5), arrow(C, pl(C, v), 'hint', 2.5), note(pl(pl(C, sc(v, 0.5)), sc(unit2(perpL(v)), -1.1)), `${k} × AC`)],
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
      [seg([0, 0], [a, 0], 'hint', 6), seg([x0, 0], [x0 + a * k, 0], 'hint', 6)],
      [nudge([a / 2, -1.2], [x0 + (a * k) / 2, -1.2], 'scale by ?')],
      [note([x0 + (a * k) * 0.62, (b * k) * 0.75], `${n(a * k)} ÷ ${a}`)],
      [note([x0 + (a * k) * 0.62, (b * k) * 0.75 - 0.6], `every side × ${n(k)}`)],
    ];
  },
  misconceptions: [{ test: (p, { a, b, k }) => p === b + a * k - a, hint: ({ a, b, k }) => [note([a + 1.5 + (a * k) * 0.62, (b * k) * 0.75 + 0.6], 'times, not plus')] }],
});

// ═════════════════════════ Circles ═════════════════════════
const AXDIR: V2[] = [[1, 0], [0, 1], [-1, 0], [0, -1]];
const C_OFFS: V2[] = [[3, 4], [4, 3], [-3, 4], [-4, 3], [3, -4], [4, -3], [-3, -4], [-4, -3], [0, 3], [0, -4], [3, 0], [-4, 0], [0, 5], [5, 0]];

/** Centre C and one point P: where does the circle cross the ray? */
const circleRay = defineProbe<{ C: V2; o: V2; dir: number }, V2>({
  id: 'geometry.circles/ray-cross', concept: 'geometry.circles', pattern: 'place-point', prompt: 'Where does the circle cross the ray?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ C: [r.int(-1, 1), r.int(-1, 1)] as V2, o: r.pick(C_OFFS), dir: r.int(0, 3) }), ({ o, dir }) => {
    const u = AXDIR[dir]!; return !(Math.abs(o[0] * u[1] - o[1] * u[0]) < 1e-9 && o[0] * u[0] + o[1] * u[1] > 0);
  }),
  scene: ({ C, o, dir }) => {
    const P = pl(C, o), u = AXDIR[dir]!;
    return gridScene(7, seg(C, P, 'given', 2, undefined, true), arrow(C, pl(C, sc(u, 6.6)), 'accent', 3, 'ray'),
      dot2(C, 'given', 'C', 7), dot2(P, 'given', 'P', 7), txt(pl(mid(C, P), sc(unit2(perpL(o)), 0.6)), 'r', 'given', 16));
  },
  widget: ({ C }) => ({ k: 'point', start: C, snap: 0.5 }),
  truth: ({ C, o, dir }) => pl(C, sc(AXDIR[dir]!, len2(o))),
  reveal: ({ C, o, dir }) => [circ(C, len2(o), 'truth'), truthPoint(pl(C, sc(AXDIR[dir]!, len2(o))))],
  hints: ({ C, o, dir }) => {
    const u = AXDIR[dir]!, R = len2(o), K: V2 = [C[0] + o[0], C[1]];
    return [
      [ring(pl(C, o))],
      [note(pl(pl(C, sc(u, 3.2)), sc(perpL(u), 0.7)), 'same distance as P')],
      [seg(pl(C, sc(u, R - 1)), pl(C, sc(u, R + 1)), 'hint', 7)],
      [seg(C, K, 'hint', 2, undefined, true), seg(K, pl(C, o), 'hint', 2, undefined, true), note(pl(pl(C, sc(u, 3.2)), sc(perpL(u), -0.7)), `r² = ${o[0] ** 2} + ${o[1] ** 2}`)],
    ];
  },
  misconceptions: [{ test: (p, { C, o, dir }) => d2(p, pl(C, sc(AXDIR[dir]!, Math.abs(o[0]) + Math.abs(o[1])))) < 0.3 && o[0] !== 0 && o[1] !== 0, hint: ({ C, dir }) => [note(pl(C, sc(perpL(AXDIR[dir]!), 1)), 'straight-line distance')] }],
});

/** Centre and one point given: sketch the circle's top half. */
const topHalf = defineProbe<{ o: V2 }, number[]>({
  id: 'geometry.circles/top-half', concept: 'geometry.circles', pattern: 'sketch-curve', prompt: 'Sketch the top half of the circle.', difficulty: 2,
  generate: (r) => ({ o: r.pick([[3, 4], [4, 3], [-3, 4], [-4, 3], [0, 3], [0, 4], [0, 5], [-2, 2], [2, 2]] as V2[]) }),
  scene: ({ o }) => { const R = len2(o); return scene2([-R - 1.2, -1.5, R + 1.2, R + 1.2], grid1, dot2([0, 0], 'given', 'C', 7), seg([0, 0], o, 'given', 2, undefined, true), dot2(o, 'accent', 'P', 8)); },
  widget: ({ o }) => { const R = len2(o); return { k: 'sketch', from: -R, to: R, samples: 25, yMin: -1, yMax: R + 1 }; },
  truth: ({ o }) => { const R = len2(o); return range(25).map((i) => { const x = -R + (2 * R * i) / 24; return Math.sqrt(Math.max(0, R * R - x * x)); }); },
  reveal: ({ o }) => [arc([0, 0], len2(o), 0, PI, 'truth')],
  hints: ({ o }) => {
    const R = len2(o);
    return [
      [ring([0, 0]), ring(o)],
      [note([0, R + 0.7], 'same distance everywhere')],
      [mark([-R, 0]), mark([R, 0]), seg([0, 0], [R, 0], 'hint', 2, undefined, true), seg([0, 0], [-R, 0], 'hint', 2, undefined, true)],
      [mark([0, R], 'top'), seg([0, 0], [0, R], 'hint', 2, undefined, true), ...[45, 135].map((a) => mark(pol(R, a * DEG)))],
    ];
  },
});

// ═════════════════════════ π and arc length ═════════════════════════
const ROLLS = [[1, 1], [0.5, 1], [1.5, 1], [0.5, 2], [1, 0.5], [1.5, 0.5], [0.5, 3]] as const;
const TURNS: Record<number, string> = { 0.5: '½ turn', 1: '1 turn', 2: '2 turns', 3: '3 turns' };

/** A wheel rolls: where does the marked point touch down? */
const roll = defineProbe<{ r: number; t: number }, number>({
  id: 'geometry.pi/roll', concept: 'geometry.pi', pattern: 'place-point', prompt: 'How far does the wheel roll?', difficulty: 2,
  generate: (r) => { const [rad, t] = r.pick(ROLLS); return { r: rad, t }; },
  scene: ({ r, t }) => scene2([-1.6, -1.8, 11, 4.2], { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' },
    circ([0, r], r, 'given', true), seg([0, r], [0, 0], 'given', 2), dot2([0, 0], 'accent', undefined, 7), dot2([0, r], 'given', undefined, 4),
    txt([-0.85, r], `r = ${n(r)}`, 'given', 15),
    arc([0, r], r + 0.3, 0.72 * PI, 0.25 * PI, 'accent'), arrow(pol(r + 0.3, 0.3 * PI, [0, r]), pol(r + 0.3, 0.22 * PI, [0, r]), 'accent', 2.5),
    txt([0, 2 * r + 0.75], TURNS[t]!, 'accent', 17)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.05, display: 'numberline', start: 0 }),
  truth: ({ r, t }) => 2 * PI * r * t,
  tolerance: 0.2,
  reveal: ({ r, t }) => [circ([2 * PI * r * t, r], r, 'truth'), { k: 'interval', a: 0, b: 2 * PI * r * t, y: -0.9, role: 'truth' }, truthPoint([2 * PI * r * t, 0], `≈ ${n(2 * PI * r * t)}`)],
  hints: ({ r, t }) => {
    const T = 2 * PI * r * t;
    return [
      [ring([0, 0], 0.35)],
      [nudge([0.4, -1.1], [2.4, -1.1], 'rolls right')],
      [bracket(Math.floor(T), Math.ceil(T))],
      [...hops(0, 2 * r, Math.floor(PI * t), 'hint'), note([6, 3.4], 'each turn ≈ 3.14 widths', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { r, t }) => Math.abs(p - 2 * r * t) < 0.2, hint: ({ r, t }) => [note([2 * r * t + 0.3, 3.4], 'around, not across', 14)] },
    { test: (p, { r, t }) => Math.abs(p - PI * r * t) < 0.2, hint: () => [note([5, 3.4], 'one turn = 2πr', 14)] },
  ],
});

const ARCS = [90, 180, 60, 120, 270, 45] as const;
/** An arc is a share of the circumference: how long is it? */
const arcLength = defineProbe<{ r: number; a: number; phi: number }, number>({
  id: 'geometry.pi/arc-share', concept: 'geometry.pi', pattern: 'set-value', prompt: 'How long is the highlighted arc?', difficulty: 2,
  generate: (r) => ({ r: r.pick([1, 2, 3]), a: r.pick(ARCS), phi: r.int(0, 7) * 45 }),
  scene: ({ r, a, phi }) => scene2([-r * 1.5, -r * 1.3, r * 3.2, r * 1.3],
    circ([0, 0], r, 'fixed'), wedge([0, 0], r, phi * DEG, (phi + a) * DEG, 'fixed'),
    { k: 'param', f: (u) => pol(r, (phi + a * u) * DEG), from: 0, to: 1, role: 'accent', width: 6 },
    txt(pol(r * 0.42, (phi + a / 2) * DEG), `${a}°`, 'given', 16),
    seg([0, 0], pol(r, phi * DEG), 'given', 2.5), txt(pl(pol(r * 0.55, phi * DEG), pol(r * 0.16, (phi - 90) * DEG)), `r = ${r}`, 'given', 15)),
  widget: () => ({ k: 'value', min: 0, max: 15, step: 0.1, display: 'slider', start: 0 }),
  truth: ({ r, a }) => snapTo(r * a * DEG, 0.1),
  tolerance: 0.15,
  reveal: ({ r, a, phi }) => [arc([0, 0], r * 1.06, phi * DEG, (phi + a) * DEG, 'truth'), truthText(pol(r * 1.3, (phi + a / 2) * DEG), `≈ ${f1(r * a * DEG)}`, 18)],
  hints: ({ r, a, phi }) => {
    const at = (k: number): V2 => [r * 2.3, r * (0.6 - 0.32 * k)];
    const frac: Record<number, string> = { 90: '¼', 180: '½', 60: '⅙', 120: '⅓', 270: '¾', 45: '⅛' };
    return [
      [ring(pol(r, (phi + a / 2) * DEG), 0.22 * r)],
      [note(at(0), `${frac[a]} of the circle`, 14)],
      [note(at(1), `whole ≈ ${f1(2 * PI * r)}`, 14)],
      [note(at(2), `${f1(2 * PI * r)} × ${frac[a]}`, 14)],
    ];
  },
  misconceptions: [{ test: (p, { r }) => Math.abs(p - 2 * PI * r) < 0.2, hint: ({ r }) => [note([r * 2.3, -r * 0.5], 'only a share', 14)] }],
});

// ═════════════════════════ Area ═════════════════════════
/** A rectangle is sheared into a parallelogram: what is its area? */
const shearArea = defineProbe<{ b: number; h: number; s: number }, number>({
  id: 'geometry.area/sheared', concept: 'geometry.area', pattern: 'set-value', prompt: 'What is the parallelogram’s area?', difficulty: 2,
  generate: (r) => (r() < 0.4 ? { b: r.int(3, 6), h: 4, s: 3 } : { b: r.int(3, 6), h: r.int(2, 4), s: r.int(1, 3) }),
  scene: ({ b, h, s }) => {
    const side = Math.hypot(s, h);
    return scene2([-1.2, -1.6, 10.6, 6.2], grid1,
      poly([[0, 0], [b, 0], [b, h], [0, h]], 'fixed', false, 1.5, true),
      poly([[0, 0], [b, 0], [b + s, h], [s, h]], 'given', true),
      arrow([b * 0.3, h + 0.45], [b * 0.3 + s, h + 0.45], 'fixed', 2, 'shear'),
      seg([s, h], [s, 0], 'given', 1.5, undefined, true), rightMark([s, 0], [1, 0], [0, 1], 0.25),
      txt([b / 2, -0.6], String(b), 'given', 18), txt([s + 0.45, h / 2], String(h), 'given', 18),
      txt([b + s / 2 + 0.6, h / 2], f1(side), 'given', 16));
  },
  widget: () => ({ k: 'value', min: 0, max: 40, step: 1, display: 'slider', start: 0 }),
  truth: ({ b, h }) => b * h,
  reveal: ({ b, h, s }) => [poly([[s, 0], [b + s, 0], [b + s, h], [s, h]], 'truth', false, 2.5), truthText([(b + 2 * s) / 2, h / 2 + 0.6], `${b} × ${h} = ${b * h}`)],
  hints: ({ b, h, s }) => [
    [seg([s, h], [s, 0], 'hint', 5)],
    [nudge([(2 * s) / 3, h / 3], [b + (2 * s) / 3, h / 3], 'cut & slide')],
    [poly([[0, 0], [s, 0], [s, h]], 'hint', true, 2), poly([[b, 0], [b + s, 0], [b + s, h]], 'hint', false, 2, true)],
    [note([(b + s) / 2 + 1, h + 1.1], 'base × height')],
  ],
  misconceptions: [
    { test: (p, { b, h, s }) => Math.abs(p - b * Math.hypot(s, h)) < 0.6 && p !== b * h, hint: ({ b, h, s }) => [note([(b + s) / 2 + 1, h + 1.7], 'height, not slant')] },
    { test: (p, { b, h }) => p === (b * h) / 2, hint: ({ b, h, s }) => [note([(b + s) / 2 + 1, h + 1.7], 'not a triangle')] },
  ],
});

/** A triangle on the grid: what is its area? */
const triArea = defineProbe<{ b: number; h: number; x: number }, number>({
  id: 'geometry.area/triangle', concept: 'geometry.area', pattern: 'set-value', prompt: 'What is the triangle’s area?', difficulty: 2,
  generate: (r) => { const b = r.int(2, 8); return { b, h: r.int(2, 6), x: r.int(0, b) }; },
  scene: ({ b, h, x }) => scene2([-1.5, -1.6, 9.5, 7.2], grid1, poly([[0, 0], [b, 0], [x, h]], 'given', true),
    txt([b / 2, -0.6], String(b), 'given', 18), seg([x, h], [x, 0], 'given', 1.5, undefined, true), txt([x + (x < b / 2 ? 0.45 : -0.45), h / 2], String(h), 'given', 18)),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ b, h }) => (b * h) / 2,
  reveal: ({ b, h }) => [truthText([b / 2, h + 0.7], `${b} × ${h} ÷ 2 = ${n((b * h) / 2)}`)],
  hints: ({ b, h, x }) => [
    [seg([0, 0], [b, 0], 'hint', 5), seg([x, h], [x, 0], 'hint', 3)],
    [note([b / 2, h + 1.3], 'half a rectangle')],
    [poly([[0, 0], [b, 0], [b, h], [0, h]], 'hint', false, 2, true)],
    [note([b / 2, h + 0.6], `rectangle ${b} × ${h} = ${b * h}`)],
  ],
  misconceptions: [{ test: (p, { b, h }) => p === b * h, hint: ({ b, h }) => [note([b / 2, h + 1.9], 'only half of that')] }],
});

// ═════════════════════════ Volume ═════════════════════════
const boxEdges = (a: number, b: number, h: number, s: number, role: Role = 'given'): El3[] => {
  const bot: P3[] = [[0, 0, 0], [a, 0, 0], [a, b, 0], [0, b, 0]], top = bot.map((p): P3 => [p[0] + s, p[1], h]);
  return [{ k: 'path3', pts: bot, closed: true, role }, { k: 'path3', pts: top, closed: true, role }, ...bot.map((p, i) => s3(p, top[i]!, role))];
};
/** A slanted box: how much space does it fill? */
const slantBox = defineProbe<{ a: number; b: number; h: number; s: number }, number>({
  id: 'geometry.volume/slanted-box', concept: 'geometry.volume', pattern: 'set-value', prompt: 'How much space does the box fill?', difficulty: 2,
  generate: (r) => ({ a: r.int(1, 3), b: r.int(1, 3), h: r.int(2, 3), s: r.pick([1, 1.5, 2]) }),
  scene: ({ a, b, h, s }) => scene3([
    { k: 'floor', size: 8, step: 0.5 },
    { k: 'box3', g: [[1, 0, s / h, a / 2 + s / 2], [0, 1, 0, b / 2], [0, 0, 1, h / 2], [0, 0, 0, 1]], half: [a / 2, b / 2, h / 2], role: 'given', opacity: 0.18 },
    ...boxEdges(a, b, h, s),
    s3([s, 0, h], [s, 0, 0], 'accent', true), t3([s + 0.15, -0.25, h / 2], `height ${h}`, 'accent'),
    t3([a / 2, -0.35, 0], `${a}`), t3([a + 0.35, b / 2, 0], `${b}`), t3([s / 2 - 0.25, -0.2, h * 0.55], `edge ${f1(Math.hypot(s, h))}`),
  ], { distance: 9, target: [a / 2 + s / 2, b / 2, h / 2], yaw: -1.25, pitch: 0.35 }),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, display: 'slider', start: 0 }),
  truth: ({ a, b, h }) => a * b * h,
  reveal: ({ a, b, h, s }) => [...boxEdges(a, b, h, s, 'truth'), t3([a + s + 0.3, b, h + 0.3], `${a} × ${b} × ${h} = ${a * b * h}`, 'truth')],
  hints: ({ a, b, h, s }) => [
    [ring3([s, 0, h / 2], 0.35)],
    [note3([a + s + 0.4, b, h + 0.4], 'slide layers back'), nudge3([a + s, b / 2, h], [a, b / 2, h])],
    [{ k: 'path3', pts: [[0, 0, 0], [a, 0, 0], [a, b, 0], [0, b, 0]], closed: true, role: 'hint' }, note3([a / 2, b / 2, 0.1], `base ${a} × ${b}`)],
    [{ k: 'box3', g: homog(rotZ(0), [a / 2, b / 2, h / 2]), half: [a / 2, b / 2, h / 2], role: 'hint', opacity: 0.2 }, ...boxEdges(a, b, h, 0, 'hint')],
  ],
  misconceptions: [{ test: (p, { a, b, h, s }) => Math.abs(p - a * b * Math.hypot(s, h)) < 0.6 && p !== a * b * h, hint: ({ a, b, h, s }) => [note3([a + s + 0.4, b, h + 0.9], 'height, not edge')] }],
});

type Stack = { L: number; w: number; shape: 'straight' | 'slant' | 'wave' };
const stackEls = (st: Stack, x0: number, role: Role): El2[] => range(st.L).map((k) => {
  const off = st.shape === 'straight' ? 0 : st.shape === 'slant' ? k * 0.35 : 0.6 * Math.sin(k * 0.9);
  return poly([[x0 + off, k * 0.45], [x0 + off + st.w, k * 0.45], [x0 + off + st.w, k * 0.45 + 0.4], [x0 + off, k * 0.45 + 0.4]], role, true, 1.5);
});
const barsOpt = (hl: number, hr: number): Scene2 => scene2([-0.5, -1, 5.5, 3.4],
  { k: 'bar', x: 1.5, h: hl, w: 1.2, role: 'given' }, { k: 'bar', x: 3.5, h: hr, w: 1.2, role: 'given' },
  txt([1.5, -0.5], 'left', 'given', 14), txt([3.5, -0.5], 'right', 'given', 14),
  txt([2.5, 3.0], hl === hr ? 'same' : hl > hr ? 'left more' : 'right more', 'accent', 15));
/** Two stacks of slabs: which holds more? */
const stacks = defineProbe<{ A: Stack; B: Stack; options: number[]; answer: number }, number>({
  id: 'geometry.volume/stacks', concept: 'geometry.volume', pattern: 'pick-picture', prompt: 'Which stack holds more?', difficulty: 2,
  generate: (r) => {
    const w = r.int(2, 3), L = r.int(5, 8), kind = r.pick(['same', 'same', 'left', 'right'] as const);
    const A: Stack = { L, w, shape: 'straight' };
    const B: Stack = { L: kind === 'same' ? L : kind === 'left' ? L - r.int(1, 2) : L + r.int(1, 2), w, shape: r.pick(['slant', 'wave'] as const) };
    if (r() < 0.5 && kind !== 'same') { A.shape = B.shape; B.shape = 'straight'; }
    const truthIdx = kind === 'same' ? 0 : kind === 'left' ? 1 : 2;
    const { options, answer } = shuffled(r, truthIdx, [0, 1, 2].filter((k) => k !== truthIdx));
    return { A, B, options, answer };
  },
  scene: ({ A, B }) => scene2([-1, -1.2, 13, 5.2], ...stackEls(A, 1, 'given'), ...stackEls(B, 7.5, 'given'),
    seg([-0.5, 0], [12.5, 0], 'fixed', 1.5), txt([1 + A.w / 2, -0.6], 'left', 'given', 15), txt([7.5 + B.w / 2, -0.6], 'right', 'given', 15)),
  widget: ({ options }) => ({ k: 'choice', options: options.map((k) => (k === 0 ? barsOpt(2.4, 2.4) : k === 1 ? barsOpt(2.6, 1.6) : barsOpt(1.6, 2.6))) }),
  truth: ({ answer }) => answer,
  reveal: ({ A, B }) => [...stackEls(A, 1, 'truth').slice(-1), ...stackEls(B, 7.5, 'truth').slice(-1), truthText([6, 4.7], A.L === B.L ? 'same volume' : A.L > B.L ? 'left holds more' : 'right holds more')],
  hints: ({ A, B }) => [
    [ring([1 + A.w / 2, A.L * 0.22], 1.9), ring([8 + B.w / 2, B.L * 0.22], 1.9)],
    [note([6, 4.7], 'sliding keeps volume')],
    [note([6, 4.1], 'count the slabs')],
    [...range(A.L).map((k) => note([0.3, k * 0.45 + 0.2], String(k + 1), 11)), ...range(B.L).map((k) => note([12.3, k * 0.45 + 0.2], String(k + 1), 11))],
  ],
});

// ═════════════════════════ 3D coordinates ═════════════════════════
const ticks3 = (): El3[] => [1, 2, 3].flatMap((k) => [t3([k, -0.25, 0], String(k), 'fixed'), t3([-0.25, k, 0], String(k), 'fixed'), t3([-0.2, -0.2, k], String(k), 'fixed')]);
/** Place the point (x, y, z). */
const place3 = defineProbe<{ p: V3 }, V3>({
  id: 'geometry.space/place-point', concept: 'geometry.space', pattern: 'place-point', prompt: 'Place the point in space.', difficulty: 1,
  generate: (r) => ({ p: [r.int(0, 3), r.int(0, 3), r.int(1, 3)] as V3 }),
  scene: ({ p }) => scene3([{ k: 'floor', size: 8, step: 0.5 }, ...axes3(4), ...ticks3(), t3([3.2, 3.2, 3.4], `(${p[0]}, ${p[1]}, ${p[2]})`, 'accent')],
    { distance: 10, target: [1.2, 1.2, 1.2], yaw: -1.1, pitch: 0.42 }),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ p }) => p,
  tolerance: 0.25,
  reveal: ({ p }) => [pt3(p, 'truth', `(${p[0]}, ${p[1]}, ${p[2]})`, 0.1), s3(p, [p[0], p[1], 0], 'truth', true), s3([p[0], 0, 0], [p[0], p[1], 0], 'truth', true)],
  hints: ({ p }) => [
    [ring3([0, 0, 0], 0.3)],
    [nudge3([0, 0, 0.05], [p[0] || 0.6, 0, 0.05], p[0] ? `x: ${p[0]}` : 'x: 0')],
    [ring3([p[0], p[1], 0], 0.3), note3([p[0], p[1], -0.4], 'right above here')],
    [{ k: 'path3', pts: [[0, 0, 0.02], [p[0], 0, 0.02], [p[0], p[1], 0.02]], role: 'hint' }, { k: 'axis3', point: [p[0], p[1], 2], dir: [0, 0, 1], length: 5, role: 'hint' }],
  ],
  misconceptions: [
    { test: (q, { p }) => p[0] !== p[1] && dist(q, [p[1], p[0], p[2]]) < 0.25, hint: ({ p }) => [note3([p[1], p[0], p[2] + 0.4], 'x first, then y')] },
    { test: (q, { p }) => dist(q, [p[0], p[1], 0]) < 0.25, hint: ({ p }) => [note3([p[0], p[1], 0.5], `now up ${p[2]}`)] },
  ],
});

/** P moves by a given step: where is it now? */
const step3 = defineProbe<{ P: V3; m: V3 }, V3>({
  id: 'geometry.space/step-move', concept: 'geometry.space', pattern: 'place-point', prompt: 'Where is P after the move?', difficulty: 2,
  generate: (r) => until(r, (r) => {
    const P: V3 = [r.int(0, 2), r.int(0, 2), r.int(1, 2)], axes = r.shuffle([0, 1, 2]).slice(0, 2), m = [0, 0, 0];
    for (const a of axes) m[a] = r.pick([-2, -1, 1, 2]);
    return { P, m: m as unknown as V3 };
  }, ({ P, m }) => P.every((x, i) => x + m[i]! >= (i === 2 ? 0 : -1) && x + m[i]! <= 3)),
  scene: ({ P, m }) => scene3([{ k: 'floor', size: 8, step: 0.5 }, ...axes3(4), ...ticks3(),
    pt3(P, 'given', `P (${P.join(', ')})`, 0.09), s3(P, [P[0], P[1], 0], 'fixed', true),
    t3([3.2, 3.2, 3.4], `move (${m.map((x) => n(x)).join(', ')})`, 'accent')],
  { distance: 10, target: [1.2, 1.2, 1.2], yaw: -1.1, pitch: 0.42 }),
  widget: ({ P }) => ({ k: 'point3', start: P }),
  truth: ({ P, m }) => p3(add(P, m)),
  tolerance: 0.25,
  reveal: ({ P, m }) => [{ k: 'arrow3', from: P, to: p3(add(P, m)), role: 'truth' }, pt3(p3(add(P, m)), 'truth', 'P′', 0.1)],
  hints: ({ P, m }) => {
    const parts = [0, 1, 2].filter((i) => m[i] !== 0), E = (i: number): P3 => [i === 0 ? 1 : 0, i === 1 ? 1 : 0, i === 2 ? 1 : 0];
    const first = parts[0]!, mid3 = p3(add(P, scale(E(first), m[first]!)));
    return [
      [ring3(P, 0.3)],
      parts.map((i) => nudge3(P, p3(add(P, scale(E(i), 0.6 * Math.sign(m[i]!)))), `${m[i]! > 0 ? '+' : '−'}${'xyz'[i]}`)),
      parts.map((i): El3 => ({ k: 'axis3', point: P, dir: E(i), length: 6, role: 'hint' })),
      [{ k: 'arrow3', from: P, to: mid3, role: 'hint' }, pt3(mid3, 'hint', undefined, 0.07)],
    ];
  },
  misconceptions: [{ test: (q, { P, m }) => dist(q, sub(P, m)) < 0.25, hint: ({ P }) => [note3([P[0], P[1], P[2] + 0.6], 'mind the signs')] }],
});

// ═════════════════════════ Planes ═════════════════════════
/** A normal arrow is given: turn the frame so its x–y sheet is that plane. */
const tiltSheet = defineProbe<{ ax: 'x' | 'y'; a: number }, Mat>({
  id: 'geometry.planes/tilt-sheet', concept: 'geometry.planes', pattern: 'place-frame', prompt: 'Tilt the sheet to match the normal.', difficulty: 3,
  generate: (r) => ({ ax: r.pick(['x', 'y'] as const), a: r.pick([30, 45, 60, -30, -45, -60, 90]) }),
  scene: ({ ax, a }) => {
    const R = ax === 'x' ? rotX(a * DEG) : rotY(a * DEG), nrm = p3(mulV(R, [0, 0, 1])), O: V3 = [0, 0, 1];
    return scene3([{ k: 'floor', size: 3, step: 0.5 },
      { k: 'plane3', point: O, normal: [0, 0, 1], size: 2.2, role: 'fixed', opacity: 0.12 },
      { k: 'arrow3', from: O, to: p3(add(O, scale(nrm, 1.6))), role: 'accent', width: 3.5, label: 'normal' },
      t3([1.1, -1.1, 0.9], 'sheet = frame’s x–y', 'fixed')], { distance: 5.5, target: [0, 0, 1.1], yaw: -1.0, pitch: 0.35 });
  },
  widget: () => ({ k: 'frame3', start: homog(rotZ(0), [0, 0, 1]) }),
  truth: ({ ax, a }) => homog(ax === 'x' ? rotX(a * DEG) : rotY(a * DEG), [0, 0, 1]),
  judge: (P, { ax, a }) => {
    const nrm = mulV(ax === 'x' ? rotX(a * DEG) : rotY(a * DEG), [0, 0, 1]), z = [P[0]![2]!, P[1]![2]!, P[2]![2]!];
    const ang = Math.acos(Math.min(1, Math.abs(dot(z, nrm)))), ep = dist(transOf(P), [0, 0, 1]);
    return { ok: ang <= 12 * DEG && ep <= 0.3, err: ang / (12 * DEG) + ep / 0.3 };
  },
  reveal: ({ ax, a }) => { const R = ax === 'x' ? rotX(a * DEG) : rotY(a * DEG); return [{ k: 'plane3', point: [0, 0, 1], normal: p3(mulV(R, [0, 0, 1])), size: 2.4, role: 'truth', opacity: 0.3 }, { k: 'frame3', g: homog(R, [0, 0, 1]), len: 0.9, role: 'truth' }]; },
  hints: ({ ax, a }) => {
    const R = ax === 'x' ? rotX(a * DEG) : rotY(a * DEG), nrm = p3(mulV(R, [0, 0, 1])), O: V3 = [0, 0, 1];
    const tip = p3(add(O, scale(nrm, 1.6))), axis: V3 = ax === 'x' ? [1, 0, 0] : [0, 1, 0];
    return [
      [ring3(tip, 0.25)],
      [nudge3([0, 0, 2.6], p3(add(O, scale(nrm, 1.6 * 0.98))), 'tip z this way')],
      [{ k: 'axis3', point: O, dir: axis, length: 3.4, role: 'hint' }, note3(p3(add(O, scale(axis, 1.8))), `turn about ${ax}`)],
      [{ k: 'path3', role: 'hint', pts: range(13).map((k) => p3(add(O, scale(mulV(ax === 'x' ? rotX((a * DEG * k) / 12) : rotY((a * DEG * k) / 12), [0, 0, 1]), 1.25)))) }, note3([0, 0, 2.9], `${Math.abs(a)}° = ${Math.abs(a) / 15} clicks`)],
    ];
  },
});

const fracTxt = (c: number, v: string) => (c === 0 ? '' : `${c < 0 ? ' − ' : ' + '}${Math.abs(c) === 1 ? '' : Math.abs(c) === 0.5 ? '½' : String(Math.abs(c))}${v}`);
/** A tilted plane and a vertical line: where do they meet? */
const linePlane = defineProbe<{ h0: number; sx: number; sy: number; x: number; y: number }, V3>({
  id: 'geometry.planes/line-meets-sheet', concept: 'geometry.planes', pattern: 'place-point', prompt: 'Where does the line pierce the sheet?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ h0: r.pick([1, 1.5, 2]), sx: r.pick([0, 0.5, -0.5, 1, -1]), sy: r.pick([0, 0.5, -0.5]), x: r.int(-2, 2), y: r.int(-2, 2) }),
    ({ h0, sx, sy, x, y }) => { const z = h0 + sx * x + sy * y; return sx * x + sy * y !== 0 && z >= 0.5 && z <= 3.5; }),
  scene: ({ h0, sx, sy, x, y }) => scene3([{ k: 'floor', size: 6, step: 0.5 }, ...axes3(3.2),
    { k: 'plane3', point: [0, 0, h0], normal: p3(normalize([-sx, -sy, 1])), size: 7, role: 'fixed', opacity: 0.3 },
    { k: 'axis3', point: [x, y, 2], dir: [0, 0, 1], length: 6, role: 'accent' }, pt3([x, y, 0], 'accent', `(${x}, ${y})`, 0.07),
    t3([-2.5, 2.5, 3.8], `z = ${n(h0)}${fracTxt(sx, 'x')}${fracTxt(sy, 'y')}`, 'given')],
  { distance: 10, target: [0, 0, 1.2], yaw: -1.15, pitch: 0.35 }),
  widget: ({ x, y }) => ({ k: 'point3', start: [x, y, 0] }),
  truth: ({ h0, sx, sy, x, y }) => [x, y, h0 + sx * x + sy * y],
  tolerance: 0.25,
  reveal: ({ h0, sx, sy, x, y }) => [pt3([x, y, h0 + sx * x + sy * y], 'truth', `z = ${n(h0 + sx * x + sy * y)}`, 0.1)],
  hints: ({ h0, sx, sy, x, y }) => {
    const z = h0 + sx * x + sy * y;
    return [
      [ring3([x, y, 0], 0.3)],
      [nudge3([x, y, 0.1], [x, y, 1], 'straight up')],
      [s3([x, y, z - 0.5], [x, y, z + 0.5], 'hint', false, undefined, 6)],
      [note3([x, y, -0.5], `z = ${n(h0)}${sx * x ? ` ${sx * x > 0 ? '+' : '−'} ${n(Math.abs(sx * x))}` : ''}${sy * y ? ` ${sy * y > 0 ? '+' : '−'} ${n(Math.abs(sy * y))}` : ''}`)],
    ];
  },
  misconceptions: [{ test: (q, { h0, x, y }) => dist(q, [x, y, h0]) < 0.25, hint: ({ x, y, h0 }) => [note3([x, y, h0 + 0.5], 'the sheet tilts')] }],
});

// ═════════════════════════ Spheres ═════════════════════════
/** A sphere and a line: how many shared points? */
const sphereLine = defineProbe<{ R: number; d: number; phi: number }, number>({
  id: 'geometry.spheres/line-count', concept: 'geometry.spheres', pattern: 'count', prompt: 'How many points do they share?', difficulty: 2,
  generate: (r) => { const R = r.pick([1.5, 2]), k = r.int(0, 2); return { R, d: k === 2 ? r.pick([0, 0.5, 1]) : k === 1 ? R : R + r.pick([0.5, 1]), phi: r.int(0, 5) * 30 }; },
  scene: ({ R, d, phi }) => {
    const u: V3 = [Math.cos(phi * DEG), Math.sin(phi * DEG), 0], w: V3 = [-u[1], u[0], 0], foot: V3 = [0, 0, d];
    return scene3([{ k: 'sphere3', c: [0, 0, 0], r: R, role: 'given', opacity: 0.18 }, pt3([0, 0, 0], 'given', undefined, 0.06),
      { k: 'axis3', point: foot, dir: u, length: 8, role: 'accent' },
      s3([0, 0, 0], d > 0 ? foot : [0, 0, 0.001], 'accent', true, `d = ${n(d)}`),
      s3([0, 0, 0], p3(scale(w, R)), 'given', false, `R = ${n(R)}`)], { distance: 8.5, target: [0, 0, 0.3], yaw: phi * DEG - 1.2, pitch: 0.25 });
  },
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: ({ R, d }) => (d < R ? 2 : d === R ? 1 : 0),
  reveal: ({ R, d, phi }) => {
    const u: V3 = [Math.cos(phi * DEG), Math.sin(phi * DEG), 0], k = d < R ? Math.sqrt(R * R - d * d) : 0;
    const pts: V3[] = d < R ? [p3(add([0, 0, d], scale(u, k))), p3(add([0, 0, d], scale(u, -k)))] : d === R ? [[0, 0, d]] : [];
    return [...pts.map((p) => pt3(p, 'truth', undefined, 0.11)), t3([0, 0, R + 1.1], `${pts.length} shared`, 'truth')];
  },
  hints: ({ R, d, phi }) => {
    const u: V3 = [Math.cos(phi * DEG), Math.sin(phi * DEG), 0];
    return [
      [ring3([0, 0, d], 0.3)],
      [note3([0, 0, -R - 0.5], 'compare d with R')],
      [{ k: 'path3', role: 'hint', pts: circle3([0, 0, 0], R, u, [0, 0, 1]) }],
      [note3(p3(scale([-Math.sin(phi * DEG), Math.cos(phi * DEG), 0], -R - 0.8)), `d = ${n(d)} vs R = ${n(R)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { R, d }) => d < R && p === 1, hint: ({ R }) => [note3([0, 0, -R - 1], 'in and out')] },
    { test: (p, { R, d }) => d === R && p !== 1, hint: ({ R }) => [note3([0, 0, -R - 1], 'it just touches')] },
  ],
});

const S_OFFS: V3[] = [[1, 2, 2], [2, 1, 2], [2, 2, 1], [-1, 2, 2], [2, -1, 2], [-2, 2, 1], [1, -2, 2], [-2, -1, 2], [2, -2, 1], [-1, -2, 2]];
const SDIRS: V3[] = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1]];
/** Centre and one point of a sphere: where does it cross the ray? */
const sphereRay = defineProbe<{ o: V3; dir: number }, V3>({
  id: 'geometry.spheres/ray-cross', concept: 'geometry.spheres', pattern: 'place-point', prompt: 'Where does the sphere cross the ray?', difficulty: 3,
  generate: (r) => ({ o: r.pick(S_OFFS), dir: r.int(0, 4) }),
  scene: ({ o, dir }) => scene3([{ k: 'floor', size: 8, step: 0.5 }, ...axes3(1.2, false), pt3([0, 0, 0], 'given', 'C', 0.08), pt3(o, 'given', 'P', 0.09), s3([0, 0, 0], o, 'given', true),
    s3(o, [o[0], o[1], 0], 'fixed', true),
    { k: 'arrow3', from: [0, 0, 0], to: p3(scale(SDIRS[dir]!, 4.2)), role: 'accent', width: 3, label: 'ray' },
    t3(p3(add(o, [0, 0, 0.45])), `C + (${o.map((x) => n(x)).join(', ')})`, 'given')], { distance: 9.5, target: [0, 0, 0.8], yaw: -1.0, pitch: 0.42 }),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ dir }) => p3(scale(SDIRS[dir]!, 3)),
  tolerance: 0.25,
  reveal: ({ dir }) => [{ k: 'sphere3', c: [0, 0, 0], r: 3, role: 'truth', opacity: 0.12 }, pt3(p3(scale(SDIRS[dir]!, 3)), 'truth', 'R = 3', 0.11)],
  hints: ({ o, dir }) => {
    const u = SDIRS[dir]!;
    return [
      [ring3(o, 0.3)],
      [note3(p3(add(scale(u, 2), [0, 0, 0.5])), 'same distance as P')],
      [s3(p3(scale(u, 2.5)), p3(scale(u, 3.5)), 'hint', false, undefined, 6)],
      [{ k: 'path3', role: 'hint', pts: [[0, 0, 0], [o[0], 0, 0], [o[0], o[1], 0], o] }, note3([0, 0, -0.7], `${o[0] ** 2} + ${o[1] ** 2} + ${o[2] ** 2} = R²`)],
    ];
  },
  misconceptions: [{ test: (q, { dir }) => dist(q, scale(SDIRS[dir]!, 5)) < 0.3, hint: () => [note3([0, 0, -1.2], 'straight-line distance')] }],
});

// ═════════════════════════ Reflections ═════════════════════════
const F_SHAPE: V2[] = [[0, 0], [0.5, 0], [0.5, 1], [1.5, 1], [1.5, 1.5], [0.5, 1.5], [0.5, 2], [2, 2], [2, 2.5], [0, 2.5]];
type Mirror = 'v' | 'h' | 'd';
const reflect = (m: Mirror, c: number, p: V2): V2 => (m === 'v' ? [2 * c - p[0], p[1]] : m === 'h' ? [p[0], 2 * c - p[1]] : [p[1], p[0]]);
const sideDist = (m: Mirror, c: number, p: V2) => (m === 'v' ? c - p[0] : m === 'h' ? c - p[1] : (p[0] - p[1]) / Math.SQRT2);
const mirrorLine = (m: Mirror, c: number, role: Role = 'accent'): El2 =>
  m === 'v' ? seg([c, -9], [c, 9], role, 3) : m === 'h' ? seg([-9, c], [9, c], role, 3) : seg([-9, -9], [9, 9], role, 3);

const mirrorCorner = defineProbe<{ m: Mirror; c: number; o: V2; q: number }, V2>({
  id: 'geometry.reflections/mirror-corner', concept: 'geometry.reflections', pattern: 'place-point', prompt: 'Where does the marked corner’s image land?', difficulty: 2,
  generate: (r) => until(r, (r) => {
    const m = r.pick(['v', 'h', 'd'] as const), c = m === 'd' ? 0 : r.int(-1, 1);
    const o: V2 = m === 'v' ? [c - r.int(3, 5), r.int(-3, 1)] : m === 'h' ? [r.int(-4, 2), c - r.int(3, 5)] : [r.int(1, 3), r.int(-5, -3)];
    return { m, c, o, q: r.pick([0, 3, 7, 9, 4]) };
  }, ({ m, c, o }) => F_SHAPE.every((p) => { const P = pl(o, p), Q = reflect(m, c, P); return sideDist(m, c, P) >= 0.5 && Math.abs(P[0]) <= 5.5 && Math.abs(P[1]) <= 5.5 && Math.abs(Q[0]) <= 5.5 && Math.abs(Q[1]) <= 5.5; })),
  scene: ({ m, c, o, q }) => gridScene(6, mirrorLine(m, c), poly(F_SHAPE.map((p) => pl(o, p)), 'given', true), dot2(pl(o, F_SHAPE[q]!), 'accent', 'Q', 8)),
  widget: ({ o, q }) => ({ k: 'point', start: pl(o, F_SHAPE[q]!), snap: 0.5 }),
  truth: ({ m, c, o, q }) => reflect(m, c, pl(o, F_SHAPE[q]!)),
  reveal: ({ m, c, o, q }) => [poly(F_SHAPE.map((p) => reflect(m, c, pl(o, p))), 'truth', false, 2.5), truthPoint(reflect(m, c, pl(o, F_SHAPE[q]!)), 'Q′')],
  hints: ({ m, c, o, q }) => {
    const Q = pl(o, F_SHAPE[q]!), T = reflect(m, c, Q), F = mid(Q, T), u = unit2(mi(T, Q));
    return [
      [ring(Q)],
      [nudge(Q, pl(Q, sc(u, 1.2)), 'straight at mirror')],
      [seg(F, pl(T, sc(u, 1.2)), 'hint', 2, undefined, true), rightMark(F, sc(u, -1), unit2(perpL(u)), 0.3, 'hint')],
      [seg(Q, F, 'hint', 5), note(pl(mid(Q, F), sc(unit2(perpL(u)), 0.8)), 'this far again', 14)],
    ];
  },
  misconceptions: [{ test: (p, { m, c }) => Math.abs(sideDist(m, c, p)) < 0.2, hint: ({ m, c, o, q }) => { const Q = pl(o, F_SHAPE[q]!); return [note(pl(mid(Q, reflect(m, c, Q)), [0, 0.8]), 'as far beyond')]; } }],
});

const SHAPES_R: V2[][] = [F_SHAPE, [[0, 0], [0.4, 0], [0.4, 1.6], [1.8, 2.1], [0.4, 2.6], [0, 2.6]], [[0, 0], [2, 0], [2, 0.6], [0.6, 0.6], [0.6, 2.5], [0, 2.5]]];
/** Which picture is the mirror image? */
const handed = defineProbe<{ s: number; options: number[]; answer: number }, number>({
  id: 'geometry.reflections/which-image', concept: 'geometry.reflections', pattern: 'pick-picture', prompt: 'Which picture shows the mirror image?', difficulty: 2,
  generate: (r) => { const s = r.int(0, 2), { options, answer } = shuffled(r, 0, [1, 2, 3]); return { s, options, answer }; },
  scene: ({ s }) => { const P = SHAPES_R[s]!.map((p) => pl(p, [-3, 0])); return scene2([-4, -0.8, 4, 3.4], seg([0, -0.6], [0, 3.2], 'accent', 3), poly(P, 'given', true), txt([2, 1.3], '?', 'ghost', 30)); },
  widget: ({ s, options }) => {
    const P = SHAPES_R[s]!.map((p) => pl(p, [-3, 0])), cx = -2, ys = P.map((p) => p[1]), cy = (Math.min(...ys) + Math.max(...ys)) / 2;
    const img = (k: number): V2[] => P.map((p) => k === 0 ? [-p[0], p[1]] : k === 1 ? [-p[0], 2 * cy - p[1]] : k === 2 ? [p[0] - 2 * cx, p[1]] : [p[0] - 2 * cx, 2 * cy - p[1]]);
    return { k: 'choice', options: options.map((k) => scene2([-3.8, -0.7, 3.8, 3.2], seg([0, -0.6], [0, 3.1], 'accent', 2.5), poly(P, 'fixed', true, 1.5), poly(img(k), 'given', true))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ s }) => [poly(SHAPES_R[s]!.map((p) => [3 - p[0], p[1]] as V2), 'truth', false, 2.5)],
  hints: ({ s }) => {
    const P = SHAPES_R[s]!.map((p) => pl(p, [-3, 0])), top = P.reduce((a, b) => (b[1] > a[1] || (b[1] === a[1] && b[0] > a[0]) ? b : a));
    return [
      [ring(top, 0.5)],
      [note([2, 2.9], 'flips left ↔ right', 14)],
      [mark([-top[0], top[1]]), seg(top, [-top[0], top[1]], 'hint', 1.5, undefined, true)],
      [mark([-P[0]![0], P[0]![1]]), mark([-P[1]![0], P[1]![1]]), seg(P[0]!, [-P[0]![0], P[0]![1]], 'hint', 1.5, undefined, true), note([2, -0.4], 'up stays up', 14)],
    ];
  },
});

// ═════════════════════════ Rigid shapes ═════════════════════════
const C_SHAPES: V2[][] = [[[0, 0], [3, 0], [2, 2], [0, 1]], [[0, 0], [2, 0], [3, 2], [0, 2]], [[0, 0], [3, 0], [3, 1], [1, 2]]];
const placeIn = (ps: V2[], W = 9.5, H = 5): V2[] => {
  const xs = ps.map((p) => p[0]), ys = ps.map((p) => p[1]), x0 = Math.min(...xs), y0 = Math.min(...ys), w = Math.max(...xs) - x0, h = Math.max(...ys) - y0;
  const dx = Math.round(W / 2 - w / 2) - x0, dy = Math.round(H / 2 - h / 2) - y0;
  return ps.map((p) => [p[0] + dx, p[1] + dy]);
};
const rot90 = (ps: V2[], k: number): V2[] => ps.map((p) => { let q = p; for (let i = 0; i < k; i++) q = [-q[1], q[0]]; return q; });
/** A shape was moved: which picture is still the same shape? */
const sameShape = defineProbe<{ s: number; rots: number[]; mv: number; options: number[]; answer: number }, number>({
  id: 'geometry.congruence/same-shape', concept: 'geometry.congruence', pattern: 'pick-picture', prompt: 'Which one is the same shape?', difficulty: 2,
  generate: (r) => { const s = r.int(0, 2), rots = [r.int(1, 3), r.int(0, 3), r.int(0, 3), r.int(0, 3)], { options, answer } = shuffled(r, 0, [1, 2, 3]); return { s, rots, mv: r.int(0, 3), options, answer }; },
  scene: ({ s }) => scene2([0, -0.5, 9.5, 5.5], gridNA, poly(placeIn(C_SHAPES[s]!), 'given', true)),
  widget: ({ s, rots, mv, options }) => {
    const S = C_SHAPES[s]!;
    const cand = (k: number): V2[] => {
      const base: V2[] = k === 0 ? S : k === 1 ? S.map((p) => [p[0] * 1.5, p[1]]) : k === 2 ? S.map((p, i) => (i === mv ? [p[0] + (i === 0 ? -1 : 1), p[1]] : p)) : S.map((p) => [p[0] * 1.5, p[1] * 1.5]);
      return placeIn(rot90(base, rots[k]!));
    };
    return { k: 'choice', options: options.map((k) => scene2([0, -0.5, 9.5, 5.5], gridNA, poly(cand(k), 'given', true))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ s }) => [poly(placeIn(C_SHAPES[s]!), 'truth', false, 3)],
  hints: ({ s }) => {
    const P = placeIn(C_SHAPES[s]!), lens = P.map((p, i) => d2(p, P[(i + 1) % P.length]!)), L = lens.indexOf(Math.max(...lens));
    return [
      [seg(P[L]!, P[(L + 1) % P.length]!, 'hint', 6)],
      [note([4.75, 5.1], 'turning is allowed')],
      [note([4.75, -0.1], 'lengths must match')],
      P.map((p, i) => note(pl(mid(p, P[(i + 1) % P.length]!), sc(unit2(perpL(mi(P[(i + 1) % P.length]!, p))), -0.4)), f1(lens[i]!), 13)),
    ];
  },
});

/** A triangle is moved: A and B land at A′, B′. Where does C land? */
const moveKeep = defineProbe<{ A: V2; u: V2; v: V2; k: number; t: V2 }, V2>({
  id: 'geometry.congruence/move-corner', concept: 'geometry.congruence', pattern: 'place-point', prompt: 'Where does C land after the move?', difficulty: 3,
  generate: (r) => until(r, (r) => ({ A: [r.int(-5, -2), r.int(-4, 0)] as V2, u: [r.int(2, 3), r.int(-1, 1)] as V2, v: [r.int(0, 2), r.int(2, 3)] as V2, k: r.int(1, 3), t: [r.int(-1, 5), r.int(-3, 3)] as V2 }),
    ({ A, u, v, k, t }) => {
      const all = [A, pl(A, u), pl(A, v)].flatMap((p) => [p, pl(rot90([p], k)[0]!, t)]);
      return all.every((p) => Math.abs(p[0]) <= 6 && Math.abs(p[1]) <= 6) && d2(pl(rot90([A], k)[0]!, t), A) > 2.5 && Math.abs(u[0] * v[1] - u[1] * v[0]) >= 3;
    }),
  scene: ({ A, u, v, k, t }) => {
    const B = pl(A, u), C = pl(A, v), M = (p: V2) => pl(rot90([p], k)[0]!, t);
    return gridScene(7, poly([A, B, C], 'given', true), dot2(A, 'given', 'A', 6), dot2(B, 'given', 'B', 6), dot2(C, 'accent', 'C', 7),
      seg(M(A), M(B), 'given', 3), dot2(M(A), 'given', 'A′', 6), dot2(M(B), 'given', 'B′', 6));
  },
  widget: ({ A, v }) => ({ k: 'point', start: pl(A, v), snap: 0.5 }),
  truth: ({ A, v, k, t }) => pl(rot90([pl(A, v)], k)[0]!, t),
  reveal: ({ A, u, v, k, t }) => { const M = (p: V2) => pl(rot90([p], k)[0]!, t); return [poly([M(A), M(pl(A, u)), M(pl(A, v))], 'truth', false, 3), truthPoint(M(pl(A, v)), 'C′')]; },
  hints: ({ A, u, v, k, t }) => {
    const M = (p: V2) => pl(rot90([p], k)[0]!, t), A2 = M(A), B2 = M(pl(A, u));
    return [
      [ring(pl(A, v))],
      [seg(A, pl(A, v), 'hint', 4), note(pl(A, [-0.2, -0.8]), 'same lengths', 14)],
      [circ(A2, len2(v), 'hint', false, true)],
      [circ(B2, d2(pl(A, u), pl(A, v)), 'hint', false, true), note(pl(A2, [0, -0.8]), 'no flipping', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { A, v, k, t }) => d2(p, pl(pl(A, v), mi(pl(rot90([A], k)[0]!, t), A))) < 0.3, hint: ({ A, k, t }) => [note(pl(pl(rot90([A], k)[0]!, t), [0, 0.8]), 'it turned too', 14)] },
    { test: (p, { A, u, v, k, t }) => { const M = (q: V2) => pl(rot90([q], k)[0]!, t), A2 = M(A), B2 = M(pl(A, u)), T = M(pl(A, v)), e = unit2(mi(B2, A2)), w = mi(T, A2), proj = sc(e, w[0] * e[0] + w[1] * e[1]); return d2(p, pl(A2, mi(sc(proj, 2), w))) < 0.3; }, hint: ({ A, k, t }) => [note(pl(pl(rot90([A], k)[0]!, t), [0, -1.4]), 'no mirror flips', 14)] },
  ],
});

// ═════════════════════════ Circle meets circle ═════════════════════════
type CC = { r1: number; r2: number; d: number; phi: number };
const ccPoints = ({ r1, r2, d, phi }: CC): V2[] => {
  const u = pol(1, phi), w = perpL(u), x = (d * d + r1 * r1 - r2 * r2) / (2 * d), h2 = r1 * r1 - x * x;
  if (h2 < -1e-9) return [];
  if (Math.abs(h2) < 1e-9) return [sc(u, x)];
  const h = Math.sqrt(h2); return [pl(sc(u, x), sc(w, h)), pl(sc(u, x), sc(w, -h))];
};
const ccCount = defineProbe<CC, number>({
  id: 'geometry.circle-intersections/count', concept: 'geometry.circle-intersections', pattern: 'count', prompt: 'How many points do the circles share?', difficulty: 2,
  generate: (r) => {
    const r1 = r.pick([2, 3]), r2 = r.pick([1, 2]), kind = r.int(0, 4), phi = r.int(0, 5) * 30 * DEG;
    const d = kind === 0 ? r1 + r2 - r.pick([0.8, 1.2]) : kind === 1 ? r1 + r2 : kind === 2 ? r1 + r2 + r.pick([0.8, 1.5])
      : kind === 3 ? (r1 > r2 ? r1 - r2 : r1 + r2 - 1.5) : (r1 - r2 >= 2 ? 1 : r1 + r2 + 1);
    return { r1, r2, d, phi };
  },
  scene: (cc) => {
    const { r1, r2, d, phi } = cc, C2 = pol(d, phi), M = sc(C2, 0.5), W = Math.max(d / 2 + Math.max(r1, r2) + 0.8, r1 + 0.8);
    return scene2([M[0] - W * 1.3, M[1] - W, M[0] + W * 1.3, M[1] + W], circ([0, 0], r1, 'given'), circ(C2, r2, 'given'),
      dot2([0, 0], 'given', `r = ${r1}`, 5), dot2(C2, 'given', `r = ${r2}`, 5), seg([0, 0], C2, 'fixed', 1.5, undefined, true),
      txt(pl(M, sc(perpL(pol(1, phi)), -0.45)), `d = ${n(d)}`, 'fixed', 14));
  },
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: (cc) => ccPoints(cc).length,
  reveal: (cc) => [...ccPoints(cc).map((p) => truthPoint(p)), truthText(pl(sc(pol(cc.d, cc.phi), 0.5), [0, Math.max(cc.r1, cc.r2) + 0.4]), `${ccPoints(cc).length} shared`, 16)],
  hints: ({ r1, r2, d, phi }) => {
    const u = pol(1, phi), M = sc(u, d / 2), top = Math.max(r1, r2) + 0.4;
    return [
      [ring(sc(u, (r1 + d - r2) / 2), 0.5)],
      [note(pl(M, [0, -top]), 'compare d with radii', 14)],
      [note(pl(M, [0, -top - 0.55]), `${r1} + ${r2} = ${r1 + r2}, ${r1} − ${r2} = ${r1 - r2}`, 14)],
      [mark(sc(u, r1)), mark(sc(u, d - r2)), seg(sc(u, Math.min(r1, d - r2)), sc(u, Math.max(r1, d - r2)), 'hint', 5)],
    ];
  },
  misconceptions: [{ test: (p, cc) => ccPoints(cc).length === 1 && p === 2, hint: (cc) => [note(pl(sc(pol(cc.d, cc.phi), 0.5), [0, Math.max(cc.r1, cc.r2) + 0.4]), 'they just touch', 14)] }],
});

const R5: V2[] = [[3, 4], [4, 3], [-3, 4], [-4, 3], [3, -4], [4, -3], [-3, -4], [-4, -3], [5, 0], [0, 5], [-5, 0], [0, -5]];
const OFF5: V2[] = [[3, 4], [4, 3], [0, 5], [5, 0], [0, 3], [3, 0], [0, 4], [4, 0]];
const ccPlace = defineProbe<{ M: V2; C2: V2; r2: number; M2: V2 }, V2>({
  id: 'geometry.circle-intersections/upper-point', concept: 'geometry.circle-intersections', pattern: 'place-point', prompt: 'Place the upper point the circles share.', difficulty: 3,
  generate: (r) => until(r, (r) => {
    const M = r.pick(R5), [ox, oy] = r.pick(OFF5), o: V2 = [ox * r.sign(), oy * r.sign()], C2 = pl(M, o), cc = C2[0] ** 2 + C2[1] ** 2;
    const proj = sc(C2, (M[0] * C2[0] + M[1] * C2[1]) / (cc || 1)), M2 = mi(sc(proj, 2), M);
    return { M, C2, r2: len2(o), M2 };
  }, ({ M, C2, M2 }) => Math.abs(C2[0]) <= 7 && Math.abs(C2[1]) <= 6 && len2(C2) >= 2 && M[1] > M2[1] + 1),
  scene: ({ C2, r2 }) => {
    const away = unit2(C2), tip = pl(C2, sc(away, r2)), a = Math.atan2(away[1], away[0]);
    return gridScene(8, circ([0, 0], 5, 'given'), dot2([0, 0], 'given', 'r = 5', 6),
      dot2(C2, 'accent', `r = ${r2}`, 7), seg(C2, tip, 'accent', 2.5), arc(C2, r2, a - 0.35, a + 0.35, 'accent'));
  },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ M }) => M,
  reveal: ({ M, C2, r2 }) => [circ(C2, r2, 'truth'), truthPoint(M)],
  hints: ({ M, C2, r2 }) => {
    const a = Math.atan2(M[1], M[0]);
    return [
      [ring(C2)],
      [note([0, 5.8], 'on both circles', 14)],
      [arc([0, 0], 5, a - 0.5, a + 0.5, 'hint'), arc([0, 0], 5.12, a - 0.5, a + 0.5, 'hint')],
      [circ(C2, r2, 'hint', false, true)],
    ];
  },
  misconceptions: [{ test: (p, { M2 }) => d2(p, M2) < 0.4, hint: () => [note([0, 6.6], 'the upper one', 14)] }],
});

export const probes = [
  pyHyp, pySquares, rayExit, crossAxis, gridDist, swing, quarterTurn, measure, thirdAngle, thirdWedge, scaleCorner, missingSide,
  circleRay, topHalf, roll, arcLength, shearArea, triArea, slantBox, stacks, place3, step3, tiltSheet, linePlane,
  sphereLine, sphereRay, mirrorCorner, handed, sameShape, moveKeep, ccCount, ccPlace,
];
void [hop, hops, mark, ring3, nudge3, note3, lineScene, shuffled, norm, sub, dot, cross, normalize, homog, rotX, rotY, rotZ, mulV, rotOf, transOf, inPoly, polyDist, ringFill, circlePts, circle3, axes3, t3, pt3, s3, torusWire];
export type { Mat, Scene2, Scene3 };
