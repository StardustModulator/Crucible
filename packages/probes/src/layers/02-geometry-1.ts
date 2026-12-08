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
const pyView = (a: number, b: number): [number, number, number, number] => { const M = Math.max(a, b); return [-M - 1, -M - 1, 2 * M + 1, 2 * M + 1]; };
/** Note slots in the empty top-left corner (left of the y-axis, above the b-square). */
const pyNote = (a: number, b: number) => (k: number): V2 => { const M = Math.max(a, b); return [(-M - 1) / 2, 2 * M + 0.4 - k * (3 * M + 2) * 0.05]; };
/** Legs a and b: how long is the hypotenuse? */
const pyHyp = defineProbe<{ a: number; b: number }, number>({
  id: 'geometry.pythagoras/hypotenuse', concept: 'geometry.pythagoras', pattern: 'set-value', prompt: 'How long is the slanted side?', difficulty: 2,
  generate: (r) => {
    if (r() < 0.25) { const [a, b] = r.pick([[3, 4], [4, 3], [6, 8], [8, 6]] as const); return { a, b }; }
    return { a: r.int(2, 7), b: r.int(2, 7) };
  },
  // The view leaves room for the three squares the reveal draws on the sides.
  scene: ({ a, b }) => scene2(pyView(a, b), grid1,
    poly([[0, 0], [a, 0], [0, b]], 'given', true),
    rightMark([0, 0], [1, 0], [0, 1], 0.45),
    txt([a / 2, -0.75], String(a), 'given', 20), txt([-0.75, b / 2], String(b), 'given', 20),
    txt(pl(mid([a, 0], [0, b]), sc(unit2([b, a]), 0.8)), 'c = ?', 'accent', 20)),
  widget: () => ({ k: 'value', min: 0, max: 15, step: 0.1, display: 'slider', start: 0 }),
  truth: ({ a, b }) => snapTo(Math.hypot(a, b), 0.1),
  tolerance: 0.15,
  reveal: ({ a, b }) => {
    const c = Math.hypot(a, b), m = mid([a, 0], [0, b]), out = unit2([b, a]);
    return [
      poly([[0, 0], [a, 0], [a, -a], [0, -a]], 'truth', false, 2), txt([a + 1.3, -a / 2], `${a}² = ${a * a}`, 'truth', 16),
      poly([[0, 0], [0, b], [-b, b], [-b, 0]], 'truth', false, 2), txt([-b / 2, b + 0.5], `${b}² = ${b * b}`, 'truth', 16),
      poly([[a, 0], [a + b, a], [b, a + b], [0, b]], 'truth', false, 2.5), seg([a, 0], [0, b], 'truth', 4),
      txt(pl(m, sc(out, Math.max(c / 2, 2.2))), `c² = ${a * a} + ${b * b}`, 'truth', 16),
      txt(pl(pl(m, sc(out, Math.max(c / 2, 2.2))), [0, -0.9]), `c ≈ ${f1(c)}`, 'truth', 18),
    ];
  },
  hints: ({ a, b }) => {
    const c = Math.hypot(a, b), lo = Math.floor(c - 1e-9), m = mid([a, 0], [0, b]), out = unit2([b, a]), at = pyNote(a, b);
    return [
      [seg([a, 0], [0, b], 'hint', 5), ring(m, 0.5)],
      [note(at(0), `longer than ${Math.max(a, b)}`), nudge(pl(m, sc(out, 2.0)), pl(m, sc(out, 1.1)))],
      [note(at(1), `${lo} ≤ c ≤ ${lo + 1}`)],
      [note(at(2), `c² = ${a * a} + ${b * b}`)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => Math.abs(p - (a + b)) < 0.25, hint: ({ a, b }) => [note(pyNote(a, b)(3), 'shortcut is shorter')] },
    { test: (p, { a, b }) => Math.abs(p - Math.max(a, b)) < 0.15, hint: ({ a, b }) => [note(pyNote(a, b)(3), 'longer than legs')] },
  ],
});

/** Squares on the three sides: the big one holds the other two. */
const pySquares = defineProbe<{ a: number; b: number }, number>({
  id: 'geometry.pythagoras/squares', concept: 'geometry.pythagoras', pattern: 'set-value', prompt: 'How big is the biggest square?', difficulty: 1,
  generate: (r) => ({ a: r.int(1, 4), b: r.int(2, 4) }),
  scene: ({ a, b }) => {
    const big: V2[] = [[a, 0], [a + b, a], [b, a + b], [0, b]];
    return scene2([-b - 1, -a - 1, a + b + 1, a + b + 2.4], grid1,
      poly([[0, 0], [a, 0], [a, -a], [0, -a]], 'given', true), txt([a / 2, -a / 2], String(a * a), 'given', 20),
      poly([[0, 0], [0, b], [-b, b], [-b, 0]], 'given', true), txt([-b / 2, b / 2], String(b * b), 'given', 20),
      poly([[0, 0], [a, 0], [0, b]], 'accent', true),
      poly(big, 'given', false, 2.5, true), txt([(a + b) / 2, (a + b) / 2 + 0.2], '?', 'accent', 26));
  },
  widget: ({ a, b }) => ({ k: 'value', min: 0, max: Math.max(40, (a + b) ** 2 + 4), step: 1, display: 'slider', start: 0 }),
  truth: ({ a, b }) => a * a + b * b,
  reveal: ({ a, b }) => {
    const s = a + b, corners: V2[][] = [[[0, 0], [a, 0], [0, b]], [[a, 0], [s, 0], [s, a]], [[s, a], [s, s], [b, s]], [[b, s], [0, s], [0, b]]];
    return [
      poly([[0, 0], [s, 0], [s, s], [0, s]], 'truth', false, 1.5, true), ...corners.map((t) => poly(t, 'fixed', true, 1)),
      poly([[a, 0], [s, a], [b, s], [0, b]], 'truth', true, 3),
      truthText([s / 2, s / 2 - 0.55], `${a * a} + ${b * b} = ${a * a + b * b}`, 18),
    ];
  },
  hints: ({ a, b }) => {
    const s = a + b, tris: V2[][] = [[[0, 0], [a, 0], [0, b]], [[a, 0], [s, 0], [s, a]], [[s, a], [s, s], [b, s]], [[b, s], [0, s], [0, b]]];
    return [
      [ring([s / 2, s / 2], Math.max(1, s / 3))],
      [note([s / 2, s + 1.9], `more than ${Math.max(a * a, b * b)}`, 14), note([s / 2, s + 1.35], `less than ${s * s}`, 14)],
      [poly([[0, 0], [s, 0], [s, s], [0, s]], 'hint', false, 2, true), ...tris.map((t) => poly(t, 'hint', true, 1.5))],
      [note([s / 2, s + 0.8], `${s * s} − 4 × ${n((a * b) / 2)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => p === (a + b) ** 2, hint: ({ a, b }) => [note([-b / 2, b + 0.7], 'add the areas', 14)] },
    { test: (p, { a, b }) => p === Math.round(Math.hypot(a, b)) && p !== a * a && p !== b * b, hint: ({ a, b }) => [note([-b / 2, b + 0.7], 'area, not side', 14)] },
  ],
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
    // No grid: the big height must come from the side ratio, not from counting squares.
    return scene2([-1, -1.6, x0 + a * k + 1.5, b * k + 1.4],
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
  misconceptions: [
    { test: (p, { a, b, k }) => p === b + a * k - a, hint: ({ a, b, k }) => [note([a + 1.5 + (a * k) * 0.62, (b * k) * 0.75 + 0.6], 'times, not plus')] },
    { test: (p, { a, k }) => p === a * k, hint: ({ a, b, k }) => [note([a + 1.5 + (a * k) * 0.62, (b * k) * 0.75 + 0.6], 'height, not base')] },
  ],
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
    return gridScene(8, seg(C, P, 'given', 2, undefined, true), arrow(C, pl(C, sc(u, 6.6)), 'accent', 3, 'ray'),
      dot2(C, 'given', 'C', 7), dot2(P, 'given', 'P', 7), txt(pl(mid(C, P), sc(unit2(perpL(o)), 0.6)), 'r', 'given', 16));
  },
  widget: ({ C, dir }) => ({ k: 'point', start: pl(C, sc(AXDIR[dir]!, -1.5)), snap: 0.5 }),
  truth: ({ C, o, dir }) => pl(C, sc(AXDIR[dir]!, len2(o))),
  reveal: ({ C, o, dir }) => [circ(C, len2(o), 'truth'), truthPoint(pl(C, sc(AXDIR[dir]!, len2(o))))],
  hints: ({ C, o, dir }) => {
    const u = AXDIR[dir]!, R = len2(o), K: V2 = [C[0] + o[0], C[1]];
    // Notes go on the side of the ray away from P, spread along it; a vertical ray needs a wider gap for flat text.
    const side = -(Math.sign(u[0] * o[1] - u[1] * o[0]) || 1), gap = Math.abs(u[1]) > 0.5 ? 2.7 : 0.7;
    const at = (t: number): V2 => pl(pl(C, sc(u, t)), sc(perpL(u), side * gap));
    return [
      [ring(pl(C, o))],
      [note(at(2.2), 'same distance as P')],
      [seg(pl(C, sc(u, R - 1)), pl(C, sc(u, R + 1)), 'hint', 7)],
      [seg(C, K, 'hint', 2, undefined, true), seg(K, pl(C, o), 'hint', 2, undefined, true), note(at(Math.abs(u[1]) > 0.5 ? 4.4 : 5.6), `r² = ${o[0] ** 2} + ${o[1] ** 2}`)],
    ];
  },
  misconceptions: [{ test: (p, { C, o, dir }) => d2(p, pl(C, sc(AXDIR[dir]!, Math.abs(o[0]) + Math.abs(o[1])))) < 0.3 && o[0] !== 0 && o[1] !== 0, hint: ({ C, dir }) => [note(pl(C, sc(perpL(AXDIR[dir]!), 1)), 'straight-line distance')] }],
});

const topHalfTruth = (R: number) => range(25).map((i) => { const x = -R + (2 * R * i) / 24; return Math.sqrt(Math.max(0, R * R - x * x)); });
/** Centre and one point given: sketch the circle's top half. */
const topHalf = defineProbe<{ o: V2 }, number[]>({
  id: 'geometry.circles/top-half', concept: 'geometry.circles', pattern: 'sketch-curve', prompt: 'Sketch the top half of the circle.', difficulty: 2,
  generate: (r) => ({ o: r.pick([[3, 4], [4, 3], [-3, 4], [-4, 3], [0, 3], [0, 4], [0, 5], [-2, 2], [2, 2]] as V2[]) }),
  scene: ({ o }) => { const R = len2(o); return scene2([-R - 1.2, -1.5, R + 1.2, R + 1.2], grid1, dot2([0, 0], 'given', 'C', 7), seg([0, 0], o, 'given', 2, undefined, true), dot2(o, 'accent', 'P', 8)); },
  widget: ({ o }) => { const R = len2(o); return { k: 'sketch', from: -R, to: R, samples: 25, yMin: -1, yMax: R + 1 }; },
  truth: ({ o }) => topHalfTruth(len2(o)),
  // A parabola or a flatter/smaller dome has the right ends and top but misses near the steep sides.
  judge: (p, { o }) => {
    const R = len2(o), t = topHalfTruth(R), rms = Math.sqrt(p.reduce((s, y, k) => s + (y - t[k]!) ** 2, 0) / p.length);
    const side = Math.max(0, ...t.map((_, k) => { const x = Math.abs(-R + (2 * R * k) / 24); return x >= 0.7 * R - 1e-9 && x <= 0.86 * R + 1e-9 ? Math.abs(p[k]! - t[k]!) : 0; }));
    return { ok: rms <= 0.1 * R && side <= 0.18 * R, err: rms };
  },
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
/** Every radius × turns pair whose roll lands on the 0–10 line (well away from both ends). */
const ROLLS: [number, number][] = [0.5, 0.75, 1, 1.25, 1.5].flatMap((rad) => [0.25, 0.5, 0.75, 1, 1.5, 2, 3]
  .filter((t) => 2 * PI * rad * t >= 1.2 && 2 * PI * rad * t <= 9.8).map((t): [number, number] => [rad, t]));
const TURNS: Record<number, string> = { 0.25: '¼ turn', 0.5: '½ turn', 0.75: '¾ turn', 1: '1 turn', 1.5: '1½ turns', 2: '2 turns', 3: '3 turns' };

/** A wheel rolls: where does the marked point touch down? */
const roll = defineProbe<{ r: number; t: number }, number>({
  id: 'geometry.pi/roll', concept: 'geometry.pi', pattern: 'place-point', prompt: 'How far does the wheel roll?', difficulty: 2,
  generate: (r) => { const [rad, t] = r.pick(ROLLS); return { r: rad, t }; },
  scene: ({ r, t }) => scene2([-2.8, -1.8, 11, 4.2], { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' },
    circ([0, r], r, 'given', true), seg([0, r], [0, 0], 'given', 2), dot2([0, 0], 'accent', undefined, 7), dot2([0, r], 'given', undefined, 4),
    txt([-r - 0.75, r], `r = ${n(r)}`, 'given', 15),
    arc([0, r], r + 0.3, 0.72 * PI, 0.25 * PI, 'accent'), arrow(pol(r + 0.3, 0.3 * PI, [0, r]), pol(r + 0.3, 0.22 * PI, [0, r]), 'accent', 2.5),
    txt([0, 2 * r + 0.75], TURNS[t]!, 'accent', 17)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.05, display: 'numberline', start: 0 }),
  truth: ({ r, t }) => 2 * PI * r * t,
  tolerance: 0.2,
  // The rim that touched the ground is laid flat along it (a tick per full turn); the marked point rides round.
  reveal: ({ r, t }) => {
    const T = 2 * PI * r * t, C: V2 = [T, r], full = Math.floor(t + 1e-9);
    return [
      circ(C, r, 'truth'), seg([0, 0], [T, 0], 'truth', 6),
      ...range(full).map((k) => seg([2 * PI * r * (k + 1), -0.3], [2 * PI * r * (k + 1), 0.3], 'truth', 2)),
      t >= 1 ? circ(C, r * 0.86, 'truth', false, true) : arc(C, r * 0.86, -PI / 2 - 2 * PI * t, -PI / 2, 'truth', true),
      { k: 'point', at: pol(r, -PI / 2 - 2 * PI * t, C), role: 'truth', size: 7 },
      truthPoint([T, 0], `≈ ${n(T)}`),
    ];
  },
  hints: ({ r, t }) => {
    const T = 2 * PI * r * t;
    return [
      [ring([0, 0], 0.35)],
      [nudge([0.4, -1.1], [2.4, -1.1], 'rolls right')],
      [bracket(Math.floor(T), Math.ceil(T))],
      [...hops(0, 2 * r, Math.max(1, Math.floor(PI * t)), 'hint'), note([6, 3.4], 'each turn ≈ 3.14 widths', 14)],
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
  // The apex may sit past either end of the base: then the height falls outside the triangle.
  generate: (r) => { const b = r.int(2, 7); return { b, h: r.int(2, 6), x: r.int(-2, Math.min(b + 2, 9)) }; },
  scene: ({ b, h, x }) => {
    const out = x < 0 || x > b, end = x < 0 ? 0 : b;
    return scene2([-3, -1.6, 10, 9.2], grid1, poly([[0, 0], [b, 0], [x, h]], 'given', true),
      out ? seg([x, 0], [end, 0], 'given', 1.5, undefined, true) : null,
      txt([b / 2, -0.6], String(b), 'given', 18), seg([x, h], [x, 0], 'given', 1.5, undefined, true), txt([x + (x < 0 ? -0.45 : x > b ? 0.45 : x < b / 2 ? 0.45 : -0.45), h / 2], String(h), 'given', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 30, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ b, h }) => (b * h) / 2,
  // Inside foot: the b × h rectangle, whose two outer pieces copy the two halves. Outside foot: a turned copy makes a parallelogram.
  reveal: ({ b, h, x }) => [
    ...(x >= 0 && x <= b
      ? [poly([[0, 0], [b, 0], [b, h], [0, h]], 'truth', false, 2.5), poly([[0, 0], [x, h], [0, h]], 'truth', true, 1), poly([[b, 0], [b, h], [x, h]], 'truth', true, 1)]
      : [poly([[0, 0], [b, 0], [x + b, h], [x, h]], 'truth', false, 2.5), poly([[b, 0], [x + b, h], [x, h]], 'truth', true, 1)]),
    truthText([(b + x) / 2, h + 2.5], `${b} × ${h} ÷ 2 = ${n((b * h) / 2)}`),
  ],
  hints: ({ b, h, x }) => {
    const out = x < 0 || x > b;
    return [
      [seg([0, 0], [b, 0], 'hint', 5), seg([x, h], [x, 0], 'hint', 3)],
      [note([(b + x) / 2, h + 1.3], out ? 'half a parallelogram' : 'half a rectangle')],
      [out ? poly([[0, 0], [b, 0], [x + b, h], [x, h]], 'hint', false, 2, true) : poly([[0, 0], [b, 0], [b, h], [0, h]], 'hint', false, 2, true)],
      [note([(b + x) / 2, h + 0.6], `${out ? 'whole' : 'rectangle'} ${b} × ${h} = ${b * h}`)],
    ];
  },
  misconceptions: [
    { test: (p, { b, h }) => p === b * h, hint: ({ b, h, x }) => [note([(b + x) / 2, h + 1.9], 'only half of that')] },
    { test: (p, { b, h, x }) => (x < 0 || x > b) && p === ((x < 0 ? b - x : x) * h) / 2, hint: ({ b, h, x }) => [note([(b + x) / 2, h + 1.9], 'base ends at corner')] },
  ],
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
  scene: ({ p }) => scene3([{ k: 'floor', size: 8, step: 1 }, ...axes3(4), ...ticks3(), t3([3.2, 3.2, 3.4], `(${p[0]}, ${p[1]}, ${p[2]})`, 'accent')],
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
  scene: ({ P, m }) => scene3([{ k: 'floor', size: 8, step: 1 }, ...axes3(4), ...ticks3(),
    pt3(P, 'given', `P (${P.join(', ')})`, 0.09), s3(P, [P[0], P[1], 0], 'fixed', true),
    t3([3.2, 3.2, 3.4], `move (${m.map((x) => n(x)).join(', ')})`, 'accent')],
  { distance: 10, target: [1.2, 1.2, 1.2], yaw: -1.1, pitch: 0.42 }),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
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
      { k: 'arrow3', from: O, to: p3(add(O, scale(nrm, 1.6))), role: 'accent', width: 3.5, label: 'normal' }], { distance: 5.5, target: [0, 0, 1.1], yaw: -1.0, pitch: 0.35 });
  },
  widget: () => ({ k: 'frame3', start: homog(rotZ(0), [0, 0, 1]) }),
  // The learner turns a real sheet: it lies in the frame's x–y and its own normal (the frame's z) sticks out of it.
  live: (_, P) => {
    const o = p3(transOf(P)), z: V3 = [P[0]![2]!, P[1]![2]!, P[2]![2]!];
    return [{ k: 'plane3', point: o, normal: z, size: 2.2, role: 'pred', opacity: 0.35 }, { k: 'arrow3', from: o, to: p3(add(o, scale(z, 1.2))), role: 'pred', width: 2.5 }];
  },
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
      [nudge3([0, 0, 2.2], p3(add(O, scale(nrm, 1.2))), 'tip this way')],
      [{ k: 'axis3', point: O, dir: axis, length: 3.4, role: 'hint' }, note3(p3(add(O, scale(axis, 1.8))), `turn about ${ax}`)],
      [{ k: 'path3', role: 'hint', pts: range(13).map((k) => p3(add(O, scale(mulV(ax === 'x' ? rotX((a * DEG * k) / 12) : rotY((a * DEG * k) / 12), [0, 0, 1]), 1.25)))) }, note3([1.2, -1.2, 2.2], `${Math.abs(a)}° = ${Math.abs(a) / 15} clicks`)],
    ];
  },
});

const fracTxt = (c: number, v: string) => (c === 0 ? '' : `${c < 0 ? ' − ' : ' + '}${Math.abs(c) === 1 ? '' : Math.abs(c) === 0.5 ? '½' : String(Math.abs(c))}${v}`);
/** The sheet z = h0 + sx·x + sy·y over x, y ∈ [−L, L]: its outline and corner posts down to the floor, so the tilt reads. */
const sheetFrame = (h0: number, sx: number, sy: number, L = 2.2): El3[] => {
  const zAt = (x: number, y: number) => h0 + sx * x + sy * y, cs: P3[] = [[-L, -L, zAt(-L, -L)], [L, -L, zAt(L, -L)], [L, L, zAt(L, L)], [-L, L, zAt(-L, L)]];
  return [{ k: 'path3', pts: cs, closed: true, role: 'given', width: 2 }, ...cs.map((c) => s3(c, [c[0], c[1], 0], 'fixed', true, undefined, 1.2))];
};
const signed = (x: number) => `${x < 0 ? '−' : '+'}${n(Math.abs(x))}`;
/** Stairs on the sheet: one step along x rises sx, one step along y rises sy. */
const sheetStairs = (h0: number, sx: number, sy: number, kx = 1, ky = 1, role: Role = 'accent', labels = true): El3[] => {
  const els: El3[] = []; let p: P3 = [0, 0, h0];
  const step = (dx: number, dy: number, rise: number, lab?: string) => {
    const q: P3 = [p[0] + dx, p[1] + dy, p[2]], r: P3 = [q[0], q[1], q[2] + rise];
    els.push({ k: 'arrow3', from: p, to: q, role, width: 2 });
    if (Math.abs(rise) > 1e-9) els.push({ k: 'arrow3', from: q, to: r, role, width: 2, ...(lab ? { label: lab } : {}) });
    else if (lab) els.push(t3([q[0], q[1], q[2] + 0.3], lab, role));
    p = r;
  };
  for (let k = 0; k < Math.abs(kx); k++) step(Math.sign(kx), 0, sx * Math.sign(kx), labels && k === 0 ? `x: ${signed(sx)}` : undefined);
  for (let k = 0; k < Math.abs(ky); k++) step(0, Math.sign(ky), sy * Math.sign(ky), labels && k === 0 ? `y: ${signed(sy)}` : undefined);
  return els;
};
/** A tilted plane and a vertical line: where do they meet? */
const linePlane = defineProbe<{ h0: number; sx: number; sy: number; x: number; y: number }, V3>({
  id: 'geometry.planes/line-meets-sheet', concept: 'geometry.planes', pattern: 'place-point', prompt: 'Where does the line pierce the sheet?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ h0: r.pick([1, 1.5, 2]), sx: r.pick([0, 0.5, -0.5, 1, -1]), sy: r.pick([0, 0.5, -0.5]), x: r.int(-2, 2), y: r.int(-2, 2) }),
    ({ h0, sx, sy, x, y }) => { const z = h0 + sx * x + sy * y; return sx * x + sy * y !== 0 && z >= 0.5 && z <= 3.5; }),
  scene: ({ h0, sx, sy, x, y }) => scene3([{ k: 'floor', size: 6, step: 1 }, ...axes3(3.2),
    { k: 'plane3', point: [0, 0, h0], normal: p3(normalize([-sx, -sy, 1])), size: 4.4, role: 'fixed', opacity: 0.2 },
    ...sheetFrame(h0, sx, sy), pt3([0, 0, h0], 'given', `height ${n(h0)}`, 0.07), ...sheetStairs(h0, sx, sy),
    { k: 'axis3', point: [x, y, 2], dir: [0, 0, 1], length: 6, role: 'accent' }, pt3([x, y, 0], 'accent', `(${x}, ${y})`, 0.07),
    t3([-2.5, 2.5, 3.8], `z = ${n(h0)}${fracTxt(sx, 'x')}${fracTxt(sy, 'y')}`, 'given')],
  { distance: 10, target: [0, 0, 1.2], yaw: -1.15, pitch: 0.35 }),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ h0, sx, sy, x, y }) => [x, y, h0 + sx * x + sy * y],
  tolerance: 0.25,
  reveal: ({ h0, sx, sy, x, y }) => [...sheetStairs(h0, sx, sy, x, y, 'truth', false), pt3([x, y, h0 + sx * x + sy * y], 'truth', `z = ${n(h0 + sx * x + sy * y)}`, 0.1)],
  hints: ({ h0, sx, sy, x, y }) => {
    const z = h0 + sx * x + sy * y;
    return [
      [ring3([x, y, 0], 0.3)],
      [nudge3([x, y, 0.1], [x, y, 1], 'straight up')],
      [s3([x, y, z - 0.5], [x, y, z + 0.5], 'hint', false, undefined, 6)],
      [...sheetStairs(h0, sx, sy, x, 0, 'hint', false), note3([x, y, -0.5], `z = ${n(h0)}${sx * x ? ` ${sx * x > 0 ? '+' : '−'} ${n(Math.abs(sx * x))}` : ''}${sy * y ? ` ${sy * y > 0 ? '+' : '−'} ${n(Math.abs(sy * y))}` : ''}`)],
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
  // Start beside Q (not on it), one step along the mirror toward the middle of the grid.
  widget: ({ m, o, q }) => { const Q = pl(o, F_SHAPE[q]!), along: V2 = m === 'v' ? [0, 1] : m === 'h' ? [1, 0] : [1, 1], s = (Q[0] * along[0] + Q[1] * along[1]) > 0 ? -1 : 1; return { k: 'point', start: pl(Q, sc(along, s)), snap: 0.5 }; },
  truth: ({ m, c, o, q }) => reflect(m, c, pl(o, F_SHAPE[q]!)),
  // Why: QQ′ meets the mirror square-on, and the mirror cuts it into two equal halves.
  reveal: ({ m, c, o, q }) => {
    const Q = pl(o, F_SHAPE[q]!), T = reflect(m, c, Q), F = mid(Q, T), u = unit2(mi(T, Q)), w = unit2(perpL(u));
    const tick = (at: V2): El2 => seg(pl(at, sc(w, -0.22)), pl(at, sc(w, 0.22)), 'truth', 2);
    return [poly(F_SHAPE.map((p) => reflect(m, c, pl(o, p))), 'truth', false, 2.5), seg(Q, T, 'truth', 2, undefined, true),
      rightMark(F, sc(u, -1), w, 0.3, 'truth'), tick(mid(Q, F)), tick(mid(F, T)), truthPoint(T, 'Q′')];
  },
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
  // Pick the answer first (0, 1 or 2 shared points equally often), then a side-by-side or one-inside-the-other layout for it.
  generate: (r) => {
    const r1 = r.pick([2, 3]), r2 = r.pick([1, 2]), want = r.int(0, 2), inside = r1 > r2 && r() < 0.45, phi = r.int(0, 5) * 30 * DEG;
    const d = want === 2 ? (inside ? r.pick([r1, r1 - 0.5]) : r1 + r2 - r.pick([0.8, 1.2]))
      : want === 1 ? (inside ? r1 - r2 : r1 + r2)
        : (inside ? r.pick([0.5, Math.max(0.5, r1 - r2 - 1)]) : r1 + r2 + r.pick([0.8, 1.5]));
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
    // Small centre inside the big circle: compare the small circle's far side (d + r₂) with the big rim (r₁).
    // Side by side: compare the small circle's near side (d − r₂) with the big rim.
    const inn = d < r1, e = inn ? d + r2 : d - r2;
    return [
      [ring(sc(u, (r1 + e) / 2), 0.5)],
      [note(pl(M, [0, -top]), 'compare d with radii', 14)],
      [note(pl(M, [0, -top - 0.55]), inn ? `${n(d)} + ${r2} vs ${r1}` : `${r1} + ${r2} = ${r1 + r2}, ${r1} − ${r2} = ${r1 - r2}`, 14)],
      [mark(sc(u, r1)), mark(sc(u, e)), seg(sc(u, Math.min(r1, e)), sc(u, Math.max(r1, e)), 'hint', 5)],
    ];
  },
  misconceptions: [
    { test: (p, cc) => ccPoints(cc).length === 1 && p === 2, hint: (cc) => [note(pl(sc(pol(cc.d, cc.phi), 0.5), [0, Math.max(cc.r1, cc.r2) + 0.4]), 'they just touch', 14)] },
    { test: (p, cc) => cc.d + cc.r2 < cc.r1 && p > 0, hint: (cc) => [note(pl(sc(pol(cc.d, cc.phi), 0.5), [0, Math.max(cc.r1, cc.r2) + 0.4]), 'small one inside', 14)] },
  ],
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

// ═════════════════════════ Perpendicular ═════════════════════════
const PERP_D: V2[] = [[1, 1], [1, -1], [2, 1], [1, 2], [-1, 2], [2, -1], [1, 0], [0, 1]];
const dropFoot = defineProbe<{ F: V2; d: V2; m: number }, V2>({
  id: 'geometry.perpendicular/drop-foot', concept: 'geometry.perpendicular', pattern: 'place-point', prompt: 'Where is the line closest to P?', difficulty: 2,
  generate: (r) => until(r, (r) => ({ F: [r.int(-2, 2), r.int(-2, 2)] as V2, d: r.pick(PERP_D), m: r.sign() * r.pick([1, 2, 3]) }), ({ F, d, m }) => {
    const P = pl(F, sc(perpL(d), m)), off = len2(sc(perpL(d), m));
    return off >= 2 && off <= 4.5 && Math.abs(P[0]) <= 5 && Math.abs(P[1]) <= 5;
  }),
  scene: ({ F, d, m }) => {
    const P = pl(F, sc(perpL(d), m)), u = unit2(d);
    return gridScene(6, seg(pl(F, sc(u, -12)), pl(F, sc(u, 12)), 'given', 3), dot2(P, 'accent', 'P', 8));
  },
  widget: ({ F, d, m }) => ({ k: 'point', start: pl(F, sc(perpL(d), m)), snap: 0.5 }),
  truth: ({ F }) => F,
  reveal: ({ F, d, m }) => { const P = pl(F, sc(perpL(d), m)); return [seg(P, F, 'truth', 3), rightMark(F, unit2(d), unit2(mi(P, F)), 0.4, 'truth'), truthPoint(F, 'foot')]; },
  hints: ({ F, d, m }) => {
    const P = pl(F, sc(perpL(d), m)), u = unit2(d), n0 = unit2(mi(P, F)), E = pl(F, sc(u, F[0] + 3 * u[0] > 5 || F[1] + 3 * u[1] > 5 ? -3 : 3));
    return [
      [ring(P)],
      [rightMark(E, u, n0, 0.4, 'hint'), arrow(E, pl(E, sc(n0, 1.6)), 'hint', 2.5, 'square corner')],
      [seg(pl(F, sc(u, -1.3)), pl(F, sc(u, 1.3)), 'hint', 8)],
      [arrow(P, pl(P, sc(n0, -len2(mi(P, F)) / 2)), 'hint', 2.5, 'square to line')],
    ];
  },
  misconceptions: [
    { test: (p, { F, d, m }) => { const P = pl(F, sc(perpL(d), m)); if (d[0] === 0 || d[1] === 0) return false; const t = (P[0] - F[0]) / d[0], V = pl(F, sc(d, t)); return d2(p, V) < 0.3; },
      hint: () => [note([0, 5.4], 'meet line at 90°', 15)] },
  ],
});

const SLOPES = [2, -2, 0.5, -0.5, 1, -1, 4, -4, 0.25, -0.25];
const stair = (at: V2, run: number, rise: number, role: Role): El2[] => [arrow(at, pl(at, [run, 0]), role, 2.5), arrow(pl(at, [run, 0]), pl(at, [run, rise]), role, 2.5)];
const slopeFlip = defineProbe<{ m: number }, number>({
  id: 'geometry.perpendicular/slope-flip', concept: 'geometry.perpendicular', pattern: 'set-value', prompt: 'Slope of the line at right angles?', difficulty: 3,
  generate: (r) => ({ m: r.pick(SLOPES) }),
  scene: ({ m }) => {
    const run = Math.abs(m) > 1 ? 1 : 1 / Math.abs(m) > 4 ? 4 : 1 / Math.abs(m), rise = m * run, L = 5.5 / Math.max(1, Math.abs(m));
    return gridScene(5, seg([-L, -m * L], [L, m * L], 'given', 3), ...stair([0, 0], run, rise, 'fixed'),
      txt([run / 2, rise > 0 ? -0.45 : 0.45], `${n(run)}`, 'given', 15), txt([run + 0.45, rise / 2], `${n(rise)}`, 'given', 15), txt([-3.4, 4.4], `slope ${n(m)}`, 'given', 18));
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ m }) => -1 / m,
  reveal: ({ m }) => { const p = -1 / m, L = 5.5 / Math.max(1, Math.abs(p)); return [seg([-L, -p * L], [L, p * L], 'truth', 3), rightMark([0, 0], unit2([1, m]), unit2([-m, 1]), 0.45, 'truth'), truthText([3.2, -4.4], `slope ${n(p)}`, 18)]; },
  hints: ({ m }) => {
    const run = Math.abs(m) > 1 ? 1 : 1 / Math.abs(m), rise = m * run;
    return [
      [ring([run, rise / 2], 0.6)],
      [note([3.2, -4.4], 'turn a quarter', 15)],
      [note([-3.2, -4.4], m > 0 ? 'downhill: negative' : 'uphill: positive', 15)],
      [...stair([0, 0], -rise, run, 'hint'), note([-rise / 2, run > 0 ? -0.5 : 0.5], 'turned stair', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => Math.abs(p - -m) < 0.13 && Math.abs(m) !== 1, hint: () => [note([0, -3.6], 'swap run, rise', 15)] },
    { test: (p, { m }) => Math.abs(p - 1 / m) < 0.13 && Math.abs(m) !== 1, hint: () => [note([0, -3.6], 'and flip sign', 15)] },
    { test: (p, { m }) => Math.abs(m) === 1 && Math.abs(p - m) < 0.13, hint: () => [note([0, -3.6], 'flip the sign', 15)] },
  ],
});

// ═════════════════════════ Torus of two angles ═════════════════════════
/** The angle square 0..4 (quarter turns) with glued edges. */
const angleSquare = (): El2[] => [
  ...[1, 2, 3].flatMap((k) => [seg([k, 0], [k, 4], 'fixed', 1), seg([0, k], [4, k], 'fixed', 1)]),
  poly([[0, 0], [4, 0], [4, 4], [0, 4]], 'given', false, 2.5),
  arrow([0, 1.7], [0, 2.35], 'x', 3.5), arrow([4, 1.7], [4, 2.35], 'x', 3.5),
  arrow([1.7, 0], [2.35, 0], 'y', 3.5), arrow([1.7, 4], [2.35, 4], 'y', 3.5),
  ...[0, 2, 4].map((k) => txt([k, -0.3], `${k * 90}°`, 'fixed', 12)), ...[0, 2, 4].map((k) => txt([-0.45, k], `${k * 90}°`, 'fixed', 12)),
  txt([2, -0.75], 'θ₁', 'given', 17), txt([-1.0, 2], 'θ₂', 'given', 17),
];
const wrap4 = (x: number) => ((x % 4) + 4) % 4;
/** Where the straight move from S along D first meets the square's edge (t ∈ (0, 1]). */
const edgeHit = (S: V2, D: V2): { t: number; E: V2; E2: V2 } => {
  let t = 1;
  for (const i of [0, 1] as const) if (D[i] !== 0) { const lim = D[i] > 0 ? (4 - S[i]) / D[i] : -S[i] / D[i]; if (lim < t) t = lim; }
  const E = pl(S, sc(D, t)), E2: V2 = [E[0] >= 4 - 1e-9 ? 0 : E[0] <= 1e-9 ? 4 : E[0], E[1] >= 4 - 1e-9 ? 0 : E[1] <= 1e-9 ? 4 : E[1]];
  return { t, E, E2 };
};

const wrapEdge = defineProbe<{ S: V2; D: V2 }, V2>({
  id: 'geometry.torus/wrap-edge', concept: 'geometry.torus', pattern: 'place-point', prompt: 'The dot runs off: where does it reappear?', difficulty: 2,
  generate: (r) => until(r, (r) => {
    let S: V2 = [r.pick([3, 3.5]), r.int(1, 7) * 0.5], D: V2 = [r.pick([1, 1.5]), r.pick([0, 0, 0.5, -0.5])];
    if (r() < 0.5) { S = [4 - S[0], S[1]]; D = [-D[0], D[1]]; }
    if (r() < 0.4) { S = [S[1], S[0]]; D = [D[1], D[0]]; }
    return { S, D };
  }, ({ S, D }) => { const T: V2 = [S[0] + D[0], S[1] + D[1]]; return [0, 1].every((i) => { const w = wrap4(T[i]!); return w >= 0.4 && w <= 3.6; }) && (T[0] < 0 || T[0] > 4 || T[1] < 0 || T[1] > 4); }),
  scene: ({ S, D }) => scene2([-1.6, -1.3, 5.6, 4.9], ...angleSquare(), arrow(S, pl(S, D), 'accent', 3), dot2(S, 'given', undefined, 8)),
  widget: ({ S }) => ({ k: 'point', start: S, snap: 0.25 }),
  truth: ({ S, D }) => [wrap4(S[0] + D[0]), wrap4(S[1] + D[1])],
  reveal: ({ S, D }) => { const { E, E2 } = edgeHit(S, D), T: V2 = [wrap4(S[0] + D[0]), wrap4(S[1] + D[1])]; return [arrow(S, E, 'truth', 2.5), arrow(E2, T, 'truth', 2.5), truthPoint(T)]; },
  hints: ({ S, D }) => {
    const { t, E, E2 } = edgeHit(S, D), rest = sc(D, 1 - t), into = unit2(rest), along: V2 = Math.abs(E2[0]) < 1e-9 || Math.abs(E2[0] - 4) < 1e-9 ? [0, 1] : [1, 0];
    return [
      [ring(E, 0.35)],
      [nudge(E2, pl(E2, sc(into, 0.7))), note(pl(E2, along[0] === 0 ? [E2[0] < 2 ? -1.3 : 1.3, -0.45] : [0.9, E2[1] < 2 ? -0.75 : 0.45]), 'comes back here', 13)],
      [seg(pl(E2, sc(along, -0.6)), pl(E2, sc(along, 0.6)), 'hint', 7)],
      [arrow(S, E, 'hint', 2.5), arrow(E2, pl(E2, sc(rest, 0.5)), 'hint', 2.5)],
    ];
  },
  misconceptions: [{ test: (p, { S, D }) => d2(p, pl(S, D)) < 0.3, hint: ({ S, D }) => [note(pl(pl(S, D), [0, 0.5]), 'no outside: wraps')] }],
});

const diagPath = defineProbe<{ y0: number; k: number }, number[]>({
  id: 'geometry.torus/diagonal-path', concept: 'geometry.torus', pattern: 'sketch-curve', prompt: 'Sketch the dot’s path on the square.', difficulty: 3,
  generate: (r) => { const k = r.pick([1, 1, 0.5]); return { k, y0: k === 1 ? r.int(1, 7) * 0.5 : r.pick([2.5, 3, 3.5]) }; },
  scene: ({ y0, k }) => scene2([-1.6, -1.3, 5.6, 4.9], ...angleSquare(), dot2([0, y0], 'accent', 'start', 8),
    txt([2, 4.5], k === 1 ? 'θ₁, θ₂ same rate' : 'θ₂ half as fast', 'accent', 15)),
  widget: () => ({ k: 'sketch', from: 0, to: 4, samples: 33, yMin: 0, yMax: 4 }),
  truth: ({ y0, k }) => range(33).map((i) => wrap4(y0 + (k * 4 * i) / 32)),
  judge: (p, { y0, k }) => {
    const t = range(33).map((i) => wrap4(y0 + (k * 4 * i) / 32));
    const rms = Math.sqrt(p.reduce((s, y, i) => { const e = Math.abs(y - t[i]!) % 4; return s + Math.min(e, 4 - e) ** 2; }, 0) / p.length);
    return { ok: rms <= 0.45, err: rms };
  },
  reveal: ({ y0, k }) => { const xe = (4 - y0) / k; return [seg([0, y0], [Math.min(4, xe), Math.min(4, y0 + 4 * k)], 'truth', 3.5), ...(xe < 4 ? [seg([xe, 0], [4, k * (4 - xe)], 'truth', 3.5)] : [])]; },
  hints: ({ y0, k }) => {
    const xe = (4 - y0) / k;
    return [
      [ring([0, y0], 0.35)],
      [nudge([0, y0], pl([0, y0], sc(unit2([1, k]), 1.2)), k === 1 ? 'up 1, right 1' : 'up 1, right 2')],
      [mark([xe, 4], 'top edge')],
      [seg([0, y0], [xe, 4], 'hint', 2.5, undefined, true), mark([xe, 0], 'back in')],
    ];
  },
});

type LoopT = 'around' | 'tube' | 'diag' | 'blob';
const LOOPS: LoopT[] = ['around', 'tube', 'diag', 'blob'];
const tproj = (a: number, b: number): V2 => { const [x, y, z] = torusPt(2, 0.75, a, b); return [x, 0.42 * y + 0.85 * z]; };
const donut = (t: LoopT): Scene2 => {
  const loop = (s: number): V2 => t === 'around' ? tproj(s, PI / 2) : t === 'tube' ? tproj(-PI / 3, s) : t === 'diag' ? tproj(s, s) : tproj(-PI / 2 + 0.35 * Math.cos(s), PI / 2 + 0.5 * Math.sin(s));
  return scene2([-3, -1.9, 3, 1.9],
    { k: 'param', f: (s) => tproj(s, 0), from: 0, to: 2 * PI, role: 'given', width: 1.5 },
    { k: 'param', f: (s) => tproj(s, PI), from: 0, to: 2 * PI, role: 'fixed', width: 1.2 },
    { k: 'param', f: (s) => tproj(s, -PI / 2), from: 0, to: 2 * PI, role: 'fixed', width: 1, opacity: 0.5 },
    ...range(8).map((k): El2 => ({ k: 'param', f: (s) => tproj((k * PI) / 4, s), from: 0, to: 2 * PI, role: 'fixed', width: 1, opacity: 0.45 })),
    { k: 'param', f: loop, from: 0, to: 2 * PI, role: 'accent', width: 3.5 });
};
const squareLoop = (t: LoopT, c: number, role: Role): El2[] =>
  t === 'around' ? [seg([0, c], [4, c], role, 3.5)] : t === 'tube' ? [seg([c, 0], [c, 4], role, 3.5)]
    : t === 'diag' ? [seg([0, c], [4 - c, 4], role, 3.5), seg([4 - c, 0], [4, c], role, 3.5)] : [circ([c, 1.2], 0.45, role)];

const donutLoop = defineProbe<{ t: LoopT; c: number; options: number[]; answer: number }, number>({
  id: 'geometry.torus/donut-loop', concept: 'geometry.torus', pattern: 'pick-picture', prompt: 'Which donut shows the same loop?', difficulty: 3,
  generate: (r) => {
    const ti = r.int(0, 3), { options, answer } = shuffled(r, ti, [0, 1, 2, 3].filter((k) => k !== ti));
    return { t: LOOPS[ti]!, c: r.pick([1, 1.5, 2.5, 3]), options, answer };
  },
  scene: ({ t, c }) => scene2([-1.6, -1.3, 7.6, 4.6], ...angleSquare(), ...squareLoop(t, c, 'accent'),
    txt([6, 3], 'θ₁: around hole', 'given', 14), txt([6, 2.4], 'θ₂: around tube', 'given', 14)),
  widget: ({ options }) => ({ k: 'choice', options: options.map((k) => donut(LOOPS[k]!)) }),
  truth: ({ answer }) => answer,
  reveal: ({ t, c }) => [...squareLoop(t, c, 'truth'), truthText([6, 1.4], t === 'around' ? 'around the hole' : t === 'tube' ? 'around the tube' : t === 'diag' ? 'around both' : 'no wrapping', 15)],
  hints: ({ t, c }) => {
    const edges: El2[] = t === 'around' ? [seg([0, 0], [0, 4], 'hint', 6), seg([4, 0], [4, 4], 'hint', 6)] : t === 'tube' ? [seg([0, 0], [4, 0], 'hint', 6), seg([0, 4], [4, 4], 'hint', 6)]
      : t === 'diag' ? [seg([0, 0], [0, 4], 'hint', 6), seg([4, 0], [4, 4], 'hint', 6), seg([0, 0], [4, 0], 'hint', 6), seg([0, 4], [4, 4], 'hint', 6)] : [note([2, 4.35], 'no edge crossed', 14)];
    return [
      [t === 'around' ? ring([2, c], 0.5) : t === 'tube' ? ring([c, 2], 0.5) : t === 'diag' ? ring([2 - c / 2, 2 + c / 2], 0.5) : ring([c, 1.2], 0.7)],
      [note([6, 1.4], t === 'around' ? 'only θ₁ changes' : t === 'tube' ? 'only θ₂ changes' : t === 'diag' ? 'both change' : 'nothing wraps', 14)],
      edges,
      [note([6, 0.8], t === 'around' ? 'once round hole' : t === 'tube' ? 'once round tube' : t === 'diag' ? 'once round each' : 'a small patch', 14)],
    ];
  },
});

// ═════════════════════════ Where spheres meet ═════════════════════════
type SS = { R1: number; R2: number; d: number; kind: number };
const SS_ICON = ['a circle', 'one point', 'two points', 'nothing'];
const ssIcon = (k: number): Scene2 => scene2([-2, -1.3, 2, 1.3],
  ...(k === 0 ? [{ k: 'param', f: (s: number) => [1.1 * Math.cos(s), 0.45 * Math.sin(s) + 0.15] as V2, from: 0, to: 2 * PI, role: 'accent', width: 3.5 } as El2]
    : k === 1 ? [dot2([0, 0.15], 'accent', undefined, 9)] : k === 2 ? [dot2([-0.7, 0.15], 'accent', undefined, 9), dot2([0.7, 0.15], 'accent', undefined, 9)] : [txt([0, 0.2], '∅', 'accent', 34)]),
  txt([0, -0.95], SS_ICON[k]!, 'given', 15));
const twoSpheres = defineProbe<SS & { options: number[]; answer: number }, number>({
  id: 'geometry.sphere-intersections/two-spheres', concept: 'geometry.sphere-intersections', pattern: 'pick-picture', prompt: 'Where do the two surfaces meet?', difficulty: 3,
  generate: (r) => {
    const kind = r.int(0, 3);
    const ss: SS = kind === 0 ? { R1: 2, R2: 1.5, d: r.pick([2, 2.5]), kind } : kind === 1 ? { R1: 2, R2: r.pick([1, 1.5]), d: 0, kind } : kind === 2 ? { R1: 1.5, R2: r.pick([1, 1.5]), d: 0, kind } : { R1: 2.2, R2: 0.8, d: 0.6, kind };
    if (kind === 1) ss.d = ss.R1 + ss.R2;
    if (kind === 2) ss.d = ss.R1 + ss.R2 + r.pick([0.8, 1.2]);
    const ti = kind === 0 ? 0 : kind === 1 ? 1 : 3, { options, answer } = shuffled(r, ti, [0, 1, 2, 3].filter((k) => k !== ti));
    return { ...ss, options, answer };
  },
  scene: ({ R1, R2, d }) => scene3([
    { k: 'sphere3', c: [0, 0, 0], r: R1, role: 'given', opacity: 0.16 }, { k: 'sphere3', c: [d, 0, 0], r: R2, role: 'accent', opacity: 0.16 },
    pt3([0, 0, 0], 'given', undefined, 0.06), pt3([d, 0, 0], 'accent', undefined, 0.06),
    s3([0, 0, 0], [Math.max(d, 0.001), 0, 0], 'fixed', true, `d = ${n(d)}`),
    s3([0, 0, 0], [0, 0, R1], 'given', false, `R₁ = ${n(R1)}`), s3([d, 0, 0], [d, -R2 * 0.7071, -R2 * 0.7071], 'accent', false, `R₂ = ${n(R2)}`),
  ], { distance: 3 * Math.max(R1, R2) + d + 3, target: [d / 2, 0, 0], yaw: -1.35, pitch: 0.35 }),
  widget: ({ options }) => ({ k: 'choice', options: options.map(ssIcon) }),
  truth: ({ answer }) => answer,
  reveal: ({ R1, R2, d, kind }) => {
    if (kind === 0) { const x = (d * d + R1 * R1 - R2 * R2) / (2 * d), rho = Math.sqrt(R1 * R1 - x * x); return [{ k: 'path3', role: 'truth', pts: circle3([x, 0, 0], rho, [0, 1, 0], [0, 0, 1]) }, t3([x, 0, rho + 0.4], 'a circle', 'truth')]; }
    if (kind === 1) return [pt3([R1, 0, 0], 'truth', 'one point', 0.12)];
    return [t3([d / 2, 0, Math.max(R1, R2) + 0.5], 'they never meet', 'truth')];
  },
  hints: ({ R1, R2, d }) => [
    [ring3([d / 2, 0, 0], 0.35)],
    [note3([d / 2, 0, -Math.max(R1, R2) - 0.5], 'compare d with R₁ + R₂')],
    [note3([d / 2, 0, -Math.max(R1, R2) - 1.1], `R₁ + R₂ = ${n(R1 + R2)}, R₁ − R₂ = ${n(R1 - R2)}`)],
    [{ k: 'path3', role: 'hint', pts: circle3([0, 0, 0], R1, [1, 0, 0], [0, 0, 1]) }, { k: 'path3', role: 'hint', pts: circle3([d, 0, 0], R2, [1, 0, 0], [0, 0, 1]) }, note3([d / 2, 0, Math.max(R1, R2) + 0.6], 'spin around axis')],
  ],
  misconceptions: [{ test: (p, { options, kind }) => kind === 0 && options[p] === 2, hint: ({ R1, R2, d }) => [note3([d / 2, 0, Math.max(R1, R2) + 1.1], 'spin the slice')] }],
});

const CS_P: V2[] = [[1.5, 2], [2, 1.5], [-1.5, 2], [-2, 1.5], [0, 2.5]];
const circleSphere = defineProbe<{ P: V2; c: V3 }, V3>({
  id: 'geometry.sphere-intersections/circle-and-sphere', concept: 'geometry.sphere-intersections', pattern: 'place-point', prompt: 'Place the shared point on the +y side.', difficulty: 3,
  generate: (r) => ({ P: r.pick(CS_P), c: [r.pick([-2, -1, 1, 2]), 0, r.pick([0, 0.5, 1])] as V3 }),
  scene: ({ P, c }) => {
    const R = dist([P[0], P[1], 0], c);
    return scene3([...axes3(3.4), { k: 'path3', role: 'given', pts: circle3([0, 0, 0], 2.5, [1, 0, 0], [0, 1, 0]) },
      { k: 'sphere3', c, r: R, role: 'accent', opacity: 0.14 }, pt3(c, 'accent', `R = ${f1(R)}`, 0.07), pt3([0, 0, 0], 'given', undefined, 0.05),
      t3([0, -2.5, 0.3], 'circle r = 2.5')], { distance: 11, target: [0, 0, 0.6], yaw: -1.2, pitch: 0.85 });
  },
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  truth: ({ P }) => [P[0], P[1], 0],
  tolerance: 0.3,
  reveal: ({ P }) => [pt3([P[0], P[1], 0], 'truth', 'shared', 0.11), pt3([P[0], -P[1], 0], 'truth', 'and its twin', 0.08)],
  hints: ({ P, c }) => {
    const R = dist([P[0], P[1], 0], c), t = Math.atan2(P[1], P[0]), rr = Math.sqrt(Math.max(0, R * R - c[2] * c[2]));
    return [
      [ring3(c, 0.3)],
      [nudge3([0, 0, 0.05], [0, 1.4, 0.05], '+y side')],
      [{ k: 'path3', role: 'hint', width: 6, pts: circle3([0, 0, 0.03], 2.5, [1, 0, 0], [0, 1, 0], 24, t - 0.5, t + 0.5) }],
      [{ k: 'path3', role: 'hint', pts: circle3([c[0], 0, 0], rr, [1, 0, 0], [0, 1, 0]) }, note3([c[0], -rr, 0], 'sphere’s slice')],
    ];
  },
  misconceptions: [{ test: (q, { P }) => dist(q, [P[0], -P[1], 0]) < 0.3, hint: () => [note3([0, 2.8, 0.4], 'the +y one')] }],
});

type TS = { C: V3[]; R: number[] };
const tsCircle = ({ C, R }: TS) => {
  const D = dist(C[0]!, C[1]!), e = scale(sub(C[1]!, C[0]!), 1 / D), x = (D * D + R[0]! ** 2 - R[1]! ** 2) / (2 * D);
  const Q = add(C[0]!, scale(e, x)), rho = Math.sqrt(Math.max(0, R[0]! ** 2 - x * x)), w: V3 = [-e[1]!, e[0]!, 0];
  const a = dot(w, sub(C[2]!, Q)), base = dot(sub(Q, C[2]!), sub(Q, C[2]!)) + rho * rho;
  return { Q: p3(Q), rho, w, a, dmin: Math.sqrt(base - 2 * rho * Math.abs(a)), dmax: Math.sqrt(base + 2 * rho * Math.abs(a)) };
};
const tsCount = (ts: TS) => {
  const { dmin, dmax } = tsCircle(ts), R3 = ts.R[2]!;
  if (Math.abs(R3 - dmin) < 1e-6 || Math.abs(R3 - dmax) < 1e-6) return 1;
  return R3 > dmin && R3 < dmax ? 2 : 0;
};
const tsPoints = (ts: TS): P3[] => {
  const { Q, rho, w, a } = tsCircle(ts), R3 = ts.R[2]!, C3 = ts.C[2]!, k = tsCount(ts);
  if (!k) return [];
  const cos = Math.max(-1, Math.min(1, (dot(sub(Q, C3), sub(Q, C3)) + rho * rho - R3 * R3) / (2 * rho * a))), sin = Math.sqrt(1 - cos * cos);
  const pts = [p3(add(Q, add(scale(w, rho * cos), [0, 0, rho * sin])))];
  if (k === 2) pts.push(p3(add(Q, add(scale(w, rho * cos), [0, 0, -rho * sin]))));
  return pts;
};
const threeSpheres = defineProbe<TS, number>({
  id: 'geometry.sphere-intersections/three-spheres', concept: 'geometry.sphere-intersections', pattern: 'count', prompt: 'How many points lie on all three?', difficulty: 4,
  generate: (r) => {
    const j = () => r.int(-2, 2) * 0.1, kind = r.int(0, 2);
    const C: V3[] = [[-1.3 + j(), -0.9 + j(), 0], [1.4 + j(), -0.7 + j(), 0], [0.1 + j(), 1.4 + j(), 0]];
    const P: V3 = [r.int(-3, 3) * 0.1, r.int(-2, 3) * 0.1, kind === 1 ? 0 : 1.1];
    const R = C.map((c) => dist(c, P));
    if (kind === 0) { const { dmin, dmax } = tsCircle({ C, R }); R[2] = dmin - 0.45 > 0.4 && r() < 0.5 ? dmin - 0.45 : dmax + 0.45; }
    return { C, R };
  },
  scene: ({ C, R }) => scene3([
    ...C.map((c, i): El3 => ({ k: 'sphere3', c, r: R[i]!, role: (['given', 'fixed', 'accent'] as const)[i]!, opacity: 0.13 })),
    ...C.map((c, i) => pt3(c, (['given', 'fixed', 'accent'] as const)[i]!, String(i + 1), 0.06)),
  ], { distance: 10.5, target: [0, 0, 0], yaw: -1.1, pitch: 0.5 }),
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: (ts) => tsCount(ts),
  reveal: (ts) => [...tsPoints(ts).map((p) => pt3(p, 'truth', undefined, 0.12)), t3([0, 0, 3.2], `${tsCount(ts)} on all three`, 'truth')],
  hints: (ts) => {
    const { Q, rho, w, dmin, dmax } = tsCircle(ts), sgn = Math.sign(dot(w, sub(ts.C[2]!, Q))) || 1;
    return [
      [ring3(p3(scale(add(ts.C[0]!, ts.C[1]!), 0.5)), 0.35)],
      [note3([0, -2.6, -1.4], 'two meet: circle')],
      [{ k: 'path3', role: 'hint', pts: circle3(Q, rho, w, [0, 0, 1]) }],
      [pt3(p3(add(Q, scale(w, rho * sgn))), 'hint', `near ${f1(dmin)}`, 0.07), pt3(p3(add(Q, scale(w, -rho * sgn))), 'hint', `far ${f1(dmax)}`, 0.07), note3(p3(add(ts.C[2]!, [0, 0, 0.5])), `R₃ = ${f1(ts.R[2]!)}`)],
    ];
  },
});

// ═════════════════════════ Triangle inequality ═════════════════════════
const reachRange = defineProbe<{ a: number; b: number }, [number, number]>({
  id: 'geometry.triangle-inequality/reach-range', concept: 'geometry.triangle-inequality', pattern: 'mark-interval', prompt: 'Mark every distance the free end can reach.', difficulty: 2,
  generate: (r) => until(r, (r) => ({ a: r.int(3, 6), b: r.int(1, 4) }), ({ a, b }) => b < a && a + b <= 9),
  scene: ({ a, b }) => {
    const H = pol(a, 35 * DEG), T = pl(H, pol(b, -40 * DEG));
    return scene2([-0.8, -2, 10.8, 4.4], { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' },
      { k: 'arm', pts: [[0, 0], H, T], width: 10, role: 'given' }, txt(pl(sc(H, 0.5), [-0.35, 0.4]), `${a}`, 'given', 18), txt(pl(mid(H, T), [0.35, 0.35]), `${b}`, 'given', 18),
      txt([0, -1.5], 'pin', 'fixed', 14));
  },
  widget: () => ({ k: 'interval', min: 0, max: 10, step: 0.5 }),
  truth: ({ a, b }) => [a - b, a + b],
  reveal: ({ a, b }) => [{ k: 'interval', a: a - b, b: a + b, y: 0, role: 'truth' }, truthText([(2 * a) / 2, -1.5], `${a - b} to ${a + b}`, 16)],
  hints: ({ a, b }) => {
    const H = pol(a, 35 * DEG);
    return [
      [ring(H, 0.4)],
      [note([7.5, 3.9], 'longest: straight out', 14), note([7.5, 3.3], 'shortest: folded back', 14)],
      [mark([a, 0], `${a}`), nudge([a, -1.2], [a + 1.2, -1.2]), nudge([a, -1.2], [a - 1.2, -1.2])],
      [seg([0, 0.35], [a, 0.35], 'hint', 5), seg([a, 0.35], [a + b, 0.35], 'hint', 3), note([a + b + 0.5, 0.75], 'straight out', 13)],
    ];
  },
  misconceptions: [
    { test: (p) => p[0] === 0, hint: ({ a, b }) => [note([5, -1.7], `can’t fold to 0: ${a} > ${b}`, 14)] },
    { test: (p, { a, b }) => p[0] === a && p[1] === a + b, hint: () => [note([5, -1.7], 'it can fold back', 14)] },
  ],
});

const ringIcon = (r0: number, r1: number, R: number, kind: 'ring' | 'disk' | 'circle'): Scene2 => scene2([-R - 0.4, -R - 0.4, R + 0.4, R + 0.4],
  ...(kind === 'circle' ? [circ([0, 0], r1, 'accent')] : kind === 'disk' ? [circ([0, 0], r1, 'accent', true)] : ringFill([0, 0], r0, r1, 'accent')), dot2([0, 0], 'given', undefined, 5));
const reachRing = defineProbe<{ a: number; b: number; th: number; options: number[]; answer: number }, number>({
  id: 'geometry.triangle-inequality/reach-region', concept: 'geometry.triangle-inequality', pattern: 'pick-picture', prompt: 'Where can the free end reach?', difficulty: 3,
  generate: (r) => { const a = r.int(2, 4), b = r.int(1, a - 1), { options, answer } = shuffled(r, 0, [1, 2, 3]); return { a, b, th: r.int(0, 7) * 45, options, answer }; },
  scene: ({ a, b, th }) => {
    const R = a + b, H = pol(a, th * DEG), T = pl(H, pol(b, (th + 70) * DEG));
    return scene2([-R - 0.6, -R - 0.6, R + 0.6, R + 0.6], { k: 'grid', step: 1, role: 'fixed' }, { k: 'arm', pts: [[0, 0], H, T], width: 10, role: 'given' },
      txt(pl(sc(H, 0.5), pol(0.45, (th + 90) * DEG)), `${a}`, 'given', 17), txt(pl(mid(H, T), pol(0.45, (th - 20) * DEG)), `${b}`, 'given', 17), txt([0, -0.55], 'pin', 'fixed', 13));
  },
  widget: ({ a, b, options }) => ({ k: 'choice', options: options.map((k) => k === 0 ? ringIcon(a - b, a + b, a + b, 'ring') : k === 1 ? ringIcon(0, a + b, a + b, 'disk') : k === 2 ? ringIcon(0, a + b, a + b, 'circle') : ringIcon(a, a + b, a + b, 'ring')) }),
  truth: ({ answer }) => answer,
  reveal: ({ a, b }) => [circ([0, 0], a + b, 'truth'), circ([0, 0], a - b, 'truth')],
  hints: ({ a, b, th }) => {
    const H = pol(a, th * DEG), T = pl(H, pol(b, (th + 70) * DEG));
    return [
      [ring(T, 0.4)],
      [note([0, a + b + 0.25], 'spin both rods', 14)],
      [circ([0, 0], a + b, 'hint', false, true), note(pol(a + b - 0.4, -0.5), `${a + b}`, 13)],
      [circ([0, 0], a - b, 'hint', false, true), note([0, a - b - 0.35], `${a - b}`, 13)],
    ];
  },
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: ({ a, b }) => [note([0, -a - b + 0.2], `can’t get closer than ${a - b}`, 13)] }],
});

const tripleRow = (t: number[], y: number, role: Role = 'given'): El2[] => {
  let x = 0.6; const out: El2[] = [];
  for (const L of t) { out.push(seg([x, y], [x + L, y], role, 7), txt([x + L / 2, y + 0.38], String(L), role, 14)); x += L + 0.7; }
  return out;
};
const whichTriple = defineProbe<{ ts: number[][]; answer: number }, number>({
  id: 'geometry.triangle-inequality/which-triple', concept: 'geometry.triangle-inequality', pattern: 'pick-picture', prompt: 'Which three rods can make a triangle?', difficulty: 2,
  generate: (r) => {
    const sorted = (ok: boolean): number[] => until(r, (r) => [r.int(1, 6), r.int(1, 6), r.int(2, 7)], (t) => { const [x, y, z] = [...t].sort((p, q) => p - q) as [number, number, number]; return ok ? z <= x + y - 1 : z >= x + y + 1; });
    const answer = r.int(0, 3);
    const ts = range(4).map((k) => r.shuffle([...sorted(k === answer)]));
    return { ts, answer };
  },
  scene: ({ ts }) => scene2([-1, -1.3, 22, 6.3], ...ts.flatMap((t, k) => [txt([-0.4, 5.3 - k * 1.6], 'ABCD'[k]!, 'given', 16), ...tripleRow(t, 5.3 - k * 1.6)])),
  widget: ({ ts }) => ({ k: 'choice', options: ts.map((t) => scene2([-0.3, -0.4, 8.6, 3.5], ...t.flatMap((L, i) => [seg([0.3, 2.7 - i * 1.15], [0.3 + L, 2.7 - i * 1.15], 'given', 7), txt([0.3 + L + 0.5, 2.7 - i * 1.15], String(L), 'given', 15)]))) }),
  truth: ({ answer }) => answer,
  reveal: ({ ts, answer }) => [txt([-0.4, 5.3 - answer * 1.6], 'ABCD'[answer]!, 'truth', 20), ...tripleRow(ts[answer]!, 5.3 - answer * 1.6, 'truth')],
  hints: ({ ts }) => {
    const longest = (t: number[]) => { let x = 0.6, best = 0, at = 0; for (const L of t) { if (L > best) { best = L; at = x; } x += L + 0.7; } return { at, L: best }; };
    const worst = ts.map((t) => { const s = [...t].sort((p, q) => p - q); return s[2]! - s[0]! - s[1]!; }), wk = worst.indexOf(Math.max(...worst));
    return [
      ts.map((t, k) => { const { at, L } = longest(t); return seg([at, 5.3 - k * 1.6], [at + L, 5.3 - k * 1.6], 'hint', 9); }),
      [note([10.5, -0.85], 'short + short > long', 14)],
      [note([longest(ts[wk]!).at + longest(ts[wk]!).L / 2, 5.3 - wk * 1.6 + 0.85], 'too long', 13)],
      ts.flatMap((t, k) => { const s = [...t].sort((p, q) => p - q), { at } = longest(t), y = 5.3 - k * 1.6 - 0.45; return [seg([at, y], [at + s[0]!, y], 'hint', 5), seg([at + s[0]!, y], [at + s[0]! + s[1]!, y], 'hint', 3)]; }),
    ];
  },
});

// ═════════════════════════ Unknowns minus equations ═════════════════════════
/** A solution-set picture, drawn flat (two unknowns: x right, y up) or in a slanted 3D view (three unknowns). */
type SetShape = { t: 'plane'; p: V3; n: V3; h?: number } | { t: 'sphere'; r: number } | { t: 'circle'; c: V3; r: number }
  | { t: 'line'; p: V3; d: V3; h?: number } | { t: 'pts'; ps: V3[] };
const PIC_C: V2 = [3.4, -0.2];
const projP = (flat: boolean, s = flat ? 0.6 : 0.7) => (q: readonly number[]): V2 => flat
  ? [PIC_C[0] + s * q[0]!, PIC_C[1] + s * q[1]!]
  : [PIC_C[0] + s * (0.95 * q[1]! - 0.55 * q[0]!), PIC_C[1] + s * (0.95 * q[2]! - 0.38 * q[0]!)];
const picAxes = (flat: boolean): El2[] => {
  const P = projP(flat), L = flat ? 3.6 : 2.6;
  return (flat ? [[1, 0, 0], [0, 1, 0]] : [[1, 0, 0], [0, 1, 0], [0, 0, 1]]).map((e, i): El2 =>
    arrow(P([-e[0]! * L * 0.6, -e[1]! * L * 0.6, -e[2]! * L * 0.6]), P([e[0]! * L, e[1]! * L, e[2]! * L]), (['x', 'y', 'z'] as const)[i]!, 1.5, 'xyz'[i]));
};
const drawSet = (flat: boolean, sh: SetShape, role: Role): El2[] => {
  const P = projP(flat), s = flat ? 0.6 : 0.7, w = role === 'truth' ? 3.5 : 1.5;
  switch (sh.t) {
    case 'plane': {
      const nn = normalize(sh.n), a: V3 = Math.abs(nn[2]!) < 0.9 ? [0, 0, 1] : [1, 0, 0], e1 = normalize(cross(nn, a)), e2 = cross(nn, e1), h = sh.h ?? 1.7;
      return [poly([[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([u, v]) => P(add(sh.p, add(scale(e1, h * u!), scale(e2, h * v!))))), role, true, w * 0.6)];
    }
    case 'sphere': return [circ(P([0, 0, 0]), sh.r * 0.95 * s, role, role === 'truth', false), open(range(49).map((k) => P([sh.r * Math.cos((k * PI) / 24), sh.r * Math.sin((k * PI) / 24), 0])), role, 1, true)];
    case 'circle': return [open(range(65).map((k) => P([sh.c[0]! + sh.r * Math.cos((k * PI) / 32), sh.c[1]! + sh.r * Math.sin((k * PI) / 32), sh.c[2]!])), role, w)];
    case 'line': { const h = sh.h ?? 2.6, d = normalize(sh.d); return [seg(P(add(sh.p, scale(d, -h))), P(add(sh.p, scale(d, h))), role, w)]; }
    // In the slanted view a point gets dashed drop lines (down to the floor, then back to the x-axis) so its place reads.
    case 'pts': return sh.ps.flatMap((q) => [...(flat || Math.abs(q[2]!) < 1e-9 ? [] : [seg(P(q), P([q[0]!, q[1]!, 0]), role, 1, undefined, true), seg(P([q[0]!, q[1]!, 0]), P([q[0]!, 0, 0]), role, 1, undefined, true)]),
      dot2(P(q), role, undefined, role === 'truth' ? 8 : 5)]);
  }
};
type EqSet = { eqs: string[]; given: SetShape[]; set: SetShape[] };
const PLZ = (z: number): SetShape => ({ t: 'plane', p: [0, 0, z], n: [0, 0, 1] });
const EQS: Record<string, EqSet[]> = {
  '3-1': [
    { eqs: ['x + y + z = 3'], given: [], set: [{ t: 'plane', p: [1, 1, 1], n: [1, 1, 1] }] },
    { eqs: ['x² + y² + z² = 4'], given: [], set: [{ t: 'sphere', r: 2 }] },
    { eqs: ['z = 1'], given: [], set: [PLZ(1)] }],
  '3-2': [
    { eqs: ['x² + y² + z² = 4', 'z = 1'], given: [{ t: 'sphere', r: 2 }, PLZ(1)], set: [{ t: 'circle', c: [0, 0, 1], r: Math.sqrt(3) }] },
    { eqs: ['x + y = 2', 'z = 1'], given: [{ t: 'plane', p: [1, 1, 0], n: [1, 1, 0] }, PLZ(1)], set: [{ t: 'line', p: [1, 1, 1], d: [1, -1, 0] }] },
    { eqs: ['x = y', 'y = z'], given: [{ t: 'plane', p: [0, 0, 0], n: [1, -1, 0] }, { t: 'plane', p: [0, 0, 0], n: [0, 1, -1] }], set: [{ t: 'line', p: [0, 0, 0], d: [1, 1, 1] }] },
    { eqs: ['x² + y² = 1', 'z = 2'], given: [PLZ(2)], set: [{ t: 'circle', c: [0, 0, 2], r: 1 }] }],
  '3-3': [
    { eqs: ['x = 1', 'y = 2', 'z = 3'], given: [], set: [{ t: 'pts', ps: [[1, 2, 3]] }] },
    { eqs: ['x + y = 2', 'x = y', 'z = 1'], given: [PLZ(1)], set: [{ t: 'pts', ps: [[1, 1, 1]] }] },
    { eqs: ['x² + y² + z² = 9', 'x = 0', 'y = 0'], given: [{ t: 'sphere', r: 3 }, { t: 'line', p: [0, 0, 0], d: [0, 0, 1], h: 3.6 }], set: [{ t: 'pts', ps: [[0, 0, 3], [0, 0, -3]] }] }],
  '2-1': [
    { eqs: ['x² + y² = 4'], given: [], set: [{ t: 'circle', c: [0, 0, 0], r: 2 }] },
    { eqs: ['y = 2x'], given: [], set: [{ t: 'line', p: [0, 0, 0], d: [1, 2, 0], h: 3.3 }] }],
  '2-2': [
    { eqs: ['x² + y² = 4', 'y = 0'], given: [{ t: 'circle', c: [0, 0, 0], r: 2 }, { t: 'line', p: [0, 0, 0], d: [1, 0, 0], h: 3.3 }], set: [{ t: 'pts', ps: [[2, 0, 0], [-2, 0, 0]] }] },
    { eqs: ['x + y = 3', 'x − y = 1'], given: [{ t: 'line', p: [1.5, 1.5, 0], d: [1, -1, 0], h: 2.6 }, { t: 'line', p: [0.5, -0.5, 0], d: [1, 1, 0], h: 3 }], set: [{ t: 'pts', ps: [[2, 1, 0]] }] }],
};
const DIM_ICON = ['a surface', 'a curve', 'point(s)'];
const dimIcon = (k: number): Scene2 => scene2([-2.2, -1.4, 2.2, 1.4],
  ...(k === 0 ? [poly([[-1.5, -0.6], [0.7, -0.6], [1.5, 0.7], [-0.7, 0.7]], 'accent', true, 2)] : k === 1 ? [{ k: 'curve', f: (x: number) => 0.45 * Math.sin(2.2 * x) + 0.05, from: -1.6, to: 1.6, role: 'accent', width: 3.5 } as El2] : [dot2([-0.6, 0.2], 'accent', undefined, 8), dot2([0.7, -0.1], 'accent', undefined, 8)]),
  txt([0, -1.05], DIM_ICON[k]!, 'given', 14));
const EQ_X = -3.2;
/** Equations on the left, a picture area (axes only until the reveal) on the right. */
const eqScene = (nU: number, lines: string[], size = 22): Scene2 => scene2([-6.5, -3.2, 6.5, 3.2],
  txt([EQ_X, 2.3], nU === 3 ? 'unknowns: x, y, z' : 'unknowns: x, y', 'given', 18),
  ...lines.map((e, i) => txt([EQ_X, 1.1 - i * 0.9], e, 'given', size)), ...picAxes(nU === 2));
const whatShape = defineProbe<{ nU: number; key: string; e: number; options: number[]; answer: number }, number>({
  id: 'geometry.freedom-count/what-shape', concept: 'geometry.freedom-count', pattern: 'pick-picture', prompt: 'What shape do the solutions form?', difficulty: 2,
  generate: (r) => {
    const key = r.pick(['3-1', '3-2', '3-2', '3-3', '2-1', '2-2']), [nU, m] = key.split('-').map(Number) as [number, number], e = r.int(0, EQS[key]!.length - 1);
    const ti = nU - m >= 2 ? 0 : nU - m === 1 ? 1 : 2, { options, answer } = shuffled(r, ti, [0, 1, 2].filter((k) => k !== ti));
    return { nU, key, e, options, answer };
  },
  scene: ({ nU, key, e }) => eqScene(nU, EQS[key]![e]!.eqs),
  widget: ({ options }) => ({ k: 'choice', options: options.map(dimIcon) }),
  truth: ({ answer }) => answer,
  // The solution set itself, drawn in the picture area, on top of the shapes each equation makes alone.
  reveal: ({ nU, key, e }) => {
    const E = EQS[key]![e]!, flat = nU === 2;
    return [...E.given.flatMap((g) => drawSet(flat, g, 'fixed')), ...E.set.flatMap((g) => drawSet(flat, g, 'truth')),
      truthText([PIC_C[0], -2.85], `${nU} − ${E.eqs.length} = ${nU - E.eqs.length} free`, 18)];
  },
  hints: ({ nU, key, e }) => {
    const eqs = EQS[key]![e]!.eqs;
    return [
      [seg([EQ_X - 2, 1.85], [EQ_X + 2, 1.85], 'hint', 3), ...eqs.map((_, i) => seg([EQ_X - 2, 0.75 - i * 0.9], [EQ_X + 2, 0.75 - i * 0.9], 'hint', 3))],
      [note([EQ_X, -1.75], 'each equation: −1', 14)],
      [...eqs.map((_, i) => note([-6.1, 1.1 - i * 0.9], `−1`, 16)), note([-6.1, 2.3], `${nU}`, 16)],
      [note([EQ_X, -2.4], `${nU} − ${eqs.length} = ?`, 18)],
    ];
  },
});

/** Two shapes in space: what do the points on both form? (Kinds: 0 ball ∩ flat sheet, 1 two sheets, 2 sheet touching the ball,
 *  3 ball ∩ a line through it, 4 one sheet written twice.) */
type Meet = { kind: number; R: number; h: number; v: number; options: number[]; answer: number };
const meetDim = ({ kind, R, h }: Meet) => kind === 0 || kind === 2 ? (Math.abs(h) < R - 1e-9 ? 1 : Math.abs(h - R) < 1e-9 || Math.abs(h + R) < 1e-9 ? 0 : -1)
  : kind === 1 ? 1 : kind === 3 ? 0 : 2;
/** The second sheet of kind 1 (v picks x = a, y = a or x + z = a) and the repeated sheet of kind 4 (v picks z = h or x + y = h). */
const meetEqs = ({ kind, R, h, v }: Meet): string[] => {
  const ball = `x² + y² + z² = ${n(R * R)}`;
  if (kind === 0 || kind === 2) return [ball, `z = ${n(h)}`];
  if (kind === 1) return [`z = ${n(h)}`, v === 0 ? 'x = 1' : v === 1 ? 'y = −1' : `x + z = ${n(h + 1)}`];
  if (kind === 3) return [ball, 'x = 0', 'y = 0'];
  return v === 0 ? [`z = ${n(h)}`, `2z = ${n(2 * h)}`] : [`x + y = ${n(h)}`, `2x + 2y = ${n(2 * h)}`];
};
const meetSheet2 = ({ h, v }: Meet): { p: P3; n: P3 } => v === 0 ? { p: [1, 0, h], n: [1, 0, 0] } : v === 1 ? { p: [0, -1, h], n: [0, 1, 0] } : { p: [1, 0, h], n: [1, 0, 1] };
/** Where the shared set is, and which way a short piece of it runs (for hints and the reveal). */
const meetSet = (m: Meet): { at: P3; els: (role: Role, part: boolean) => El3[]; name: string } => {
  const { kind, R, h } = m;
  if (kind === 0) { const rho = Math.sqrt(R * R - h * h); return { at: [rho, 0, h], name: 'a circle', els: (role, part) => [{ k: 'path3', role, width: 4, pts: circle3([0, 0, h], rho, [1, 0, 0], [0, 1, 0], 64, part ? -0.6 : 0, part ? 0.6 : 2 * PI) }] }; }
  if (kind === 2) return { at: [0, 0, h], name: 'one point', els: (role) => [pt3([0, 0, h], role, undefined, 0.11)] };
  if (kind === 3) return { at: [0, 0, R], name: 'two points', els: (role) => [pt3([0, 0, R], role, undefined, 0.11), pt3([0, 0, -R], role, undefined, 0.11)] };
  if (kind === 1) {
    const s2 = meetSheet2(m), d = p3(normalize(cross([0, 0, 1], s2.n))), p: P3 = m.v === 0 ? [1, 0, h] : m.v === 1 ? [0, -1, h] : [1, 0, h];
    return { at: p, name: 'a line', els: (role, part) => [s3(p3(add(p, scale(d, part ? -0.7 : -2.6))), p3(add(p, scale(d, part ? 0.7 : 2.6))), role, false, undefined, 4)] };
  }
  const nn: P3 = m.v === 0 ? [0, 0, 1] : [1, 1, 0], p: P3 = m.v === 0 ? [0, 0, h] : [h / 2, h / 2, 0.8];
  return { at: p, name: 'one sheet', els: (role, part) => [{ k: 'plane3', point: p, normal: p3(normalize(nn)), size: part ? 1.2 : 3.4, role, opacity: 0.35 }] };
};
const whereMeet = defineProbe<Meet, number>({
  id: 'geometry.freedom-count/where-they-meet', concept: 'geometry.freedom-count', pattern: 'pick-picture', prompt: 'What shape do the shared points form?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick([0, 0, 1, 2, 3, 4, 4]), R = r.pick([1.5, 2, 2.5]);
    const h = kind === 0 ? r.pick([-0.5, 0, 0.5, 1]) * (R >= 2 ? 1 : 0.8) : kind === 2 ? R * r.sign() : kind === 1 ? r.pick([0.5, 1, 1.5]) : kind === 4 ? r.pick([1, 1.5, 2]) : 0;
    const v = kind === 1 ? r.int(0, 2) : kind === 4 ? r.int(0, 1) : 0, m = { kind, R, h, v, options: [], answer: 0 };
    const ti = 2 - meetDim(m), { options, answer } = shuffled(r, ti, [0, 1, 2].filter((k) => k !== ti));
    return { ...m, options, answer };
  },
  scene: (m) => {
    const { kind, R, h, v } = m, eqs = meetEqs(m), ball = kind === 0 || kind === 2 || kind === 3;
    const els: El3[] = [...axes3(ball ? R + 0.9 : 2.6)];
    if (ball) els.push({ k: 'sphere3', c: [0, 0, 0], r: R, role: 'given', opacity: 0.15 });
    if (kind === 0 || kind === 2 || kind === 1 || (kind === 4 && v === 0)) els.push({ k: 'plane3', point: [0, 0, h], normal: [0, 0, 1], size: ball ? 2 * R + 1.6 : 4.4, role: 'accent', opacity: 0.2 });
    if (kind === 1) { const s2 = meetSheet2(m); els.push({ k: 'plane3', point: s2.p, normal: p3(normalize(s2.n)), size: 4.4, role: 'fixed', opacity: 0.3 }); }
    if (kind === 4 && v === 1) els.push({ k: 'plane3', point: [h / 2, h / 2, 0.8], normal: p3(normalize([1, 1, 0])), size: 4, role: 'accent', opacity: 0.2 });
    if (kind === 3) els.push({ k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 2 * R + 2.4, role: 'accent', solid: true });
    return scene3([...els, ...eqs.map((e, i) => t3([-2.2, 3.2, 3.4 - i * 0.55], e, i === 0 && ball ? 'given' : 'accent'))],
      { distance: ball ? 4 * R + 3 : 10, target: [0, 0, 0.4], yaw: -0.95, pitch: 0.4 });
  },
  widget: ({ options }) => ({ k: 'choice', options: options.map(dimIcon) }),
  truth: ({ answer }) => answer,
  reveal: (m) => { const S = meetSet(m); return [...S.els('truth', false), t3(p3(add(S.at, [0, 0, 0.45])), S.name, 'truth')]; },
  hints: (m) => {
    const S = meetSet(m), k = meetEqs(m).length;
    return [
      [ring3(S.at, 0.3)],
      [note3([-2.2, 3.2, 3.4 - k * 0.55 - 0.1], 'on both shapes')],
      [note3([-2.2, 3.2, 3.4 - k * 0.55 - 0.65], m.kind === 2 ? 'sheet only touches' : m.kind === 4 ? 'second just repeats' : `3 − ${k} = ?`)],
      S.els('hint', true),
    ];
  },
  misconceptions: [
    { test: (p, m) => m.kind === 2 && m.options[p] === 1, hint: (m) => [note3([0, 0, m.h + 0.9 * Math.sign(m.h)], 'it only touches')] },
    { test: (p, m) => m.kind === 4 && m.options[p] === 1, hint: () => [note3([0, 0, 3.2], 'same sheet twice')] },
    { test: (p, m) => m.kind === 3 && m.options[p] === 1, hint: (m) => [note3([0, 0, m.R + 0.7], 'line pokes through')] },
    { test: (p, m) => (m.kind === 0 || m.kind === 1) && m.options[p] === 0, hint: () => [note3([0, 0, 3.2], 'must be on both')] },
  ],
});

/** The plane (or line) of one linear equation c · (x, y[, z]) = d, for the reveal picture. */
const linShape = (c: number[], d: number): SetShape => {
  const cc: V3 = [c[0]!, c[1]!, c[2] ?? 0], k = d / dot(cc, cc), p = p3(scale(cc, k));
  return c.length === 3 ? { t: 'plane', p, n: cc, h: 1.5 } : { t: 'line', p, d: [-cc[1]!, cc[0]!, 0], h: 3.2 };
};
/** Where two independent equations meet: a line (3 unknowns: closest point and direction) or a point (2 unknowns). */
const linMeet = (c1: number[], d1: number, c2: number[], d2: number): SetShape => {
  if (c1.length === 2) { const det = c1[0]! * c2[1]! - c1[1]! * c2[0]!; return { t: 'pts', ps: [[(d1 * c2[1]! - d2 * c1[1]!) / det, (c1[0]! * d2 - c2[0]! * d1) / det, 0]] }; }
  const a = p3(c1), b = p3(c2), w = cross(a, b), ww = dot(w, w);
  return { t: 'line', p: p3(scale(add(scale(cross(b, w), d1), scale(cross(w, a), d2)), 1 / ww)), d: p3(w), h: 2.4 };
};
const linTxt = (cs: number[], rhs: number) => cs.map((c, i) => {
  const v = 'xyz'[i]!, a = Math.abs(c), body = `${a === 1 ? '' : a}${v}`;
  return i === 0 ? `${c < 0 ? '−' : ''}${body}` : `${c < 0 ? '−' : '+'} ${body}`;
}).join(' ') + ` = ${n(rhs)}`;
const repeatEq = defineProbe<{ c1: number[]; d1: number; c2: number[]; d2: number; rep: boolean }, number>({
  id: 'geometry.freedom-count/repeated-equation', concept: 'geometry.freedom-count', pattern: 'count', prompt: 'How many dimensions does the solution set have?', difficulty: 3,
  generate: (r) => {
    const nU = r.pick([2, 3, 3]), coef = () => range(nU).map(() => r.int(1, 3) * r.sign()), c1 = coef(), d1 = r.int(-3, 4), rep = r() < 0.5;
    if (rep) { const k = r.pick([2, 3, -1, -2]); return { c1, d1, c2: c1.map((c) => c * k), d2: d1 * k, rep }; }
    // A second, independent equation whose meeting set stays inside the picture.
    const { c2, d2 } = until(r, (r) => ({ c2: coef(), d2: r.int(-3, 4) }), ({ c2, d2 }) => {
      if (!c2.some((x, i) => c2.some((y, j) => i < j && x * c1[j]! - y * c1[i]! !== 0))) return false;
      const M = linMeet(c1, d1, c2, d2), q = M.t === 'pts' ? M.ps[0]! : M.t === 'line' ? M.p : [0, 0, 0];
      return Math.hypot(q[0]!, q[1]!, q[2]!) <= 2.5;
    });
    return { c1, d1, c2, d2, rep };
  },
  scene: ({ c1, d1, c2, d2 }) => eqScene(c1.length, [linTxt(c1, d1), linTxt(c2, d2)], 24),
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: ({ c1, rep }) => c1.length - (rep ? 1 : 2),
  // Repeat: one plane (or line) drawn twice. Independent: two sheets crossing in a line (or two lines crossing in a point).
  reveal: ({ c1, d1, c2, d2, rep }) => {
    const flat = c1.length === 2, M = linMeet(c1, d1, c2, d2), q = p3(M.t === 'pts' ? M.ps[0]! : M.t === 'line' ? M.p : [0, 0, 0]);
    // Independent: both sheets (or lines) drawn around the place where they meet, so the crossing shows.
    const at = (sh: SetShape): SetShape => (sh.t === 'plane' || sh.t === 'line' ? { ...sh, p: q } : sh);
    return [...(rep ? drawSet(flat, linShape(c1, d1), 'truth') : [...drawSet(flat, at(linShape(c1, d1)), 'fixed'), ...drawSet(flat, at(linShape(c2, d2)), 'fixed'), ...drawSet(flat, M, 'truth')]),
      truthText([PIC_C[0], -2.85], `${c1.length} − ${rep ? 1 : 2} = ${c1.length - (rep ? 1 : 2)}`, 20)];
  },
  hints: ({ c1, d1, c2, d2, rep }) => {
    const what = c1.length === 3 ? 'plane' : 'line';
    return [
      [seg([EQ_X - 2.4, 0.2], [EQ_X + 2.4, 0.2], 'hint', 3)],
      [note([EQ_X, -0.6], 'new information?', 15)],
      [note([EQ_X, -1.3], `ratios ${[...c2.map((c, i) => c / c1[i]!), d1 ? d2 / d1 : NaN].filter((x) => Number.isFinite(x)).map((x) => n(Math.round(x * 100) / 100)).join(', ')}`, 15)],
      [note([EQ_X, -2.0], rep ? `same ${what} twice` : `two different ${what}s`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { c1, rep }) => rep && p === c1.length - 2, hint: () => [note([EQ_X, 2.85], 'second line repeats', 15)] },
    { test: (p, { c1, rep }) => !rep && p === c1.length - 1, hint: () => [note([EQ_X, 2.85], 'both cut', 15)] },
  ],
});

// ═════════════════════════ Interior and boundary ═════════════════════════
type Region = 'square' | 'disk';
const regionEls = (rg: Region, role: Role = 'given', S = 3): El2[] => rg === 'square' ? [poly([[-S, -S], [S, -S], [S, S], [-S, S]], role, true, 2.5)] : [circ([0, 0], S, role, true)];
const PTS_IN: Record<Region, V2[]> = { square: [[0, 0], [1, 1], [-2, 1], [2, -2], [-1, -2], [1, -1], [-2, -2], [2, 2]], disk: [[0, 0], [1, 1], [-2, 0], [1, -1], [0, 2], [-1, -1], [1.5, 0]] };
const PTS_BD: Record<Region, V2[]> = { square: [[3, 0], [-3, 1], [1, 3], [-2, -3], [3, -2], [3, 3]], disk: [[3, 0], [0, -3], [-1.8, 2.4], [2.4, 1.8], [-2.4, -1.8], [1.8, -2.4]] };
const PTS_OUT: Record<Region, V2[]> = { square: [[4, 1], [-4, -1], [0, 4], [2, -4], [-4, 3]], disk: [[3, 3], [-4, 0], [0, 4], [3, -3], [-3, -3]] };
const interiorCount = defineProbe<{ rg: Region; pts: V2[]; kinds: number[] }, number>({
  id: 'geometry.interior-boundary/count-interior', concept: 'geometry.interior-boundary', pattern: 'count', prompt: 'How many marked points are interior?', difficulty: 2,
  generate: (r) => until(r, (r) => {
    const rg = r.pick(['square', 'disk'] as const), nI = r.int(1, 3), nB = r.int(1, 2), nO = Math.max(0, 5 - nI - nB);
    const sel = [...r.shuffle([...PTS_IN[rg]]).slice(0, nI).map((p) => [p, 0] as const), ...r.shuffle([...PTS_BD[rg]]).slice(0, nB).map((p) => [p, 1] as const), ...r.shuffle([...PTS_OUT[rg]]).slice(0, nO).map((p) => [p, 2] as const)];
    const order = r.shuffle(sel.map((_, i) => i));
    return { rg, pts: order.map((i) => sel[i]![0]), kinds: order.map((i) => sel[i]![1]) };
  }, ({ pts }) => pts.every((p, i) => pts.every((q, j) => i >= j || d2(p, q) >= 1.2))),
  scene: ({ rg, pts }) => scene2([-5, -5, 5, 5], ...regionEls(rg), ...pts.map((p, i) => dot2(p, 'accent', 'ABCDE'[i], 7))),
  widget: () => ({ k: 'count', max: 5, start: 0 }),
  truth: ({ kinds }) => kinds.filter((k) => k === 0).length,
  reveal: ({ pts, kinds }) => pts.map((p, i) => kinds[i] === 0 ? truthPoint(p, 'interior') : dot2(p, 'fixed')).concat([truthText([0, -4.4], `${kinds.filter((k) => k === 0).length} interior`, 18)]),
  hints: ({ pts, kinds }) => [
    pts.map((p) => ring(p, 0.45)),
    [note([-3.6, 4.5], 'tiny disk test', 15)],
    pts.map((p) => circ(p, 0.35, 'hint', true)),
    pts.flatMap((p, i) => kinds[i] === 1 ? [note(pl(p, [0, -0.6]), 'edge', 13)] : []),
  ],
  misconceptions: [{ test: (p, { kinds }) => p === kinds.filter((k) => k !== 2).length && kinds.includes(1), hint: () => [note([0, -4.4], 'edge points fail', 15)] }],
});

type Shape2 = 'square' | 'disk' | 'triangle';
const regionPts = (s: Shape2): V2[] => s === 'square' ? [[-3, -1.5], [0, -1.5], [0, 1.5], [-3, 1.5]] : s === 'triangle' ? [[-3.2, -1.5], [0, -1.5], [-1.6, 1.6]] : circlePts([-1.5, 0], 1.6, 48);
const regionShape = (s: Shape2, role: Role, fill: boolean, dash: boolean, shrink = 1): El2 => {
  const P = regionPts(s), c: V2 = s === 'triangle' ? [-1.6, -0.45] : [-1.5, 0];
  return { k: 'polyline', pts: P.map((q) => pl(c, sc(mi(q, c), shrink))), closed: true, fill, role, width: 2.5, ...(dash ? { dash } : {}) };
};
const curveEl = (c: 'segment' | 'arc', role: Role, dash: boolean, w = 3): El2 => c === 'segment'
  ? { k: 'segment', a: [1.2, -1.2], b: [3.4, 1.2], role, width: w, ...(dash ? { dash } : {}) }
  : { k: 'param', f: (s) => [1.3 + 2 * s, 0.9 * Math.sin(s * PI) - 0.6], from: 0, to: 1, role, width: w, ...(dash ? { dash } : {}) };
const intPic = (s: Shape2, c: 'segment' | 'arc', k: number): Scene2 => scene2([-3.8, -2, 4, 2],
  ...(k === 0 ? [regionShape(s, 'accent', true, true), curveEl(c, 'fixed', true, 1.5)]
    : k === 1 ? [regionShape(s, 'accent', true, false), curveEl(c, 'accent', false)]
      : k === 2 ? [regionShape(s, 'accent', true, true), curveEl(c, 'accent', false)]
        : [regionShape(s, 'accent', false, false), curveEl(c, 'fixed', true, 1.5)]));
const interiorPick = defineProbe<{ s: Shape2; c: 'segment' | 'arc'; options: number[]; answer: number }, number>({
  id: 'geometry.interior-boundary/interior-of-each', concept: 'geometry.interior-boundary', pattern: 'pick-picture', prompt: 'Which picture shows only the interior points?', difficulty: 3,
  generate: (r) => { const { options, answer } = shuffled(r, 0, [1, 2, 3]); return { s: r.pick(['square', 'disk', 'triangle'] as const), c: r.pick(['segment', 'arc'] as const), options, answer }; },
  scene: ({ s, c }) => scene2([-3.8, -2.6, 4, 2.6], regionShape(s, 'given', true, false), curveEl(c, 'given', false), txt([-2.6, 2.25], 'solid: in set', 'fixed', 13), txt([2.4, 2.25], 'dashed: left out', 'fixed', 13)),
  widget: ({ s, c, options }) => ({ k: 'choice', options: options.map((k) => intPic(s, c, k)) }),
  truth: ({ answer }) => answer,
  // The interior drawn a little inside the black edge, so the edge is visibly not part of it.
  reveal: ({ s, c }) => [regionShape(s, 'truth', true, true, 0.88), curveEl(c, 'fixed', true, 1.5), truthText([0.4, -2.3], 'edge left out', 15)],
  hints: ({ s, c }) => {
    const onCurve: V2 = c === 'segment' ? [2.3, 0] : [2.3, 0.3], onEdge: V2 = s === 'disk' ? [0.1, 0] : s === 'square' ? [0, 0] : [-0.8, 0.05];
    return [
      [ring(onCurve, 0.5)],
      [note([0.4, -2.3], 'tiny disk test', 14)],
      [circ(onCurve, 0.35, 'hint'), note(pl(onCurve, [0.9, -0.6]), 'pokes out', 13)],
      [circ(onEdge, 0.35, 'hint'), note(pl(onEdge, [0, 0.65]), 'edge fails too', 13)],
    ];
  },
});

const shrinkIcon = (fits: boolean): Scene2 => scene2([-2.4, -1.4, 2.4, 1.6], poly([[-1.6, -1], [1.6, -1], [1.6, 1], [-1.6, 1]], 'given', true, 2),
  circ(fits ? [0, 0] : [1.6, 0], 0.45, 'accent'), dot2(fits ? [0, 0] : [1.6, 0], 'accent', undefined, 4), txt([0, 1.35], fits ? 'fits inside' : 'always pokes out', 'given', 14));
const shrinkDisk = defineProbe<{ rg: Region; Q: V2; kind: number; options: number[]; answer: number }, number>({
  id: 'geometry.interior-boundary/shrink-disk', concept: 'geometry.interior-boundary', pattern: 'pick-picture', prompt: 'Can a small enough disk fit inside?', difficulty: 2,
  generate: (r) => {
    const rg = r.pick(['square', 'disk'] as const), kind = r.pick([1, 1, 0, 0, 2]), t = r.pick([-0.6, 0, 0.5]);
    const off = kind === 1 ? 0 : kind === 0 ? -r.pick([0.6, 0.8]) : r.pick([0.5, 0.7]);
    const Q: V2 = rg === 'square' ? [3 + off, t] : pol(3 + off, t);
    const ti = kind === 0 ? 0 : 1, { options, answer } = shuffled(r, ti, [1 - ti]);
    return { rg, Q, kind, options, answer };
  },
  // Q's name sits outside the biggest circle, below-right, with a short leader, clear of the circle strokes.
  scene: ({ rg, Q }) => {
    const out = rot2(rg === 'square' ? [1, 0] : unit2(Q), -0.6);
    return scene2([-4.5, -4.6, 6.5, 4.6], ...regionEls(rg), ...[1.3, 0.9, 0.55, 0.3].map((rr, i) => circ(Q, rr, 'fixed', false, i > 0)), dot2(Q, 'accent', undefined, 7),
      seg(pl(Q, sc(out, 0.2)), pl(Q, sc(out, 1.35)), 'given', 1), txt(pl(Q, sc(out, 1.6)), 'Q', 'accent', 17),
      arrow(pl(Q, [1.9, 1.4]), pl(Q, [0.95, 0.7]), 'given', 2, 'shrink'));
  },
  widget: ({ options }) => ({ k: 'choice', options: options.map((k) => shrinkIcon(k === 0)) }),
  truth: ({ answer }) => answer,
  reveal: ({ Q, kind }) => [kind === 0 ? circ(Q, 0.25, 'truth', true) : circ(Q, 0.25, 'truth'), truthText([0, -4.2], kind === 0 ? 'Q is interior' : kind === 1 ? 'Q on edge' : 'Q is outside', 16)],
  hints: ({ rg, Q, kind }) => {
    const nrm: V2 = rg === 'square' ? [1, 0] : unit2(Q), E = sc(nrm, 3), foot: V2 = rg === 'square' ? [3, Q[1]] : E;
    return [
      [ring(Q, 0.4)],
      [note([-2, 4.2], 'smaller and smaller', 15)],
      [circ(Q, 0.15, 'hint', true)],
      kind === 1 ? [seg(pl(Q, sc(perpL(nrm), -1.5)), pl(Q, sc(perpL(nrm), 1.5)), 'hint', 2), note([3, 4.2], 'half always outside', 14)]
        : [seg(Q, foot, 'hint', 4), note([3, 4.2], kind === 0 ? `gap ${f1(d2(Q, foot))}` : 'already outside', 14)],
    ];
  },
});

/** A point on a flat sheet or in a solid box in space: can some tiny ball around it stay inside? (A flat patch has no inside.) */
type BallIn = { solid: 'sheet' | 'box'; P: P3; options: number[]; answer: number };
const BOX_H: V3 = [1.6, 1.2, 0.9];
/** How far P is from leaving the set: 0 on a sheet (no thickness) or on a box face. */
const ballRoom = ({ solid, P }: { solid: 'sheet' | 'box'; P: P3 }) => solid === 'sheet' ? 0 : Math.max(0, Math.min(...BOX_H.map((h, i) => h - Math.abs(P[i]!))));
const ballSpace = defineProbe<BallIn, number>({
  id: 'geometry.interior-boundary/ball-in-space', concept: 'geometry.interior-boundary', pattern: 'pick-picture', prompt: 'Can a tiny ball around P stay inside?', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(['sheet', 'sheet', 'box-in', 'box-in', 'box-face'] as const), solid = kind === 'sheet' ? 'sheet' as const : 'box' as const;
    const P: P3 = kind === 'sheet' ? [r.pick([-0.6, 0, 0.5]), r.pick([-0.4, 0, 0.5]), 0]
      : kind === 'box-in' ? [r.pick([-0.6, 0, 0.6]), r.pick([-0.4, 0, 0.4]), r.pick([-0.3, 0, 0.3])]
        : r.pick([[BOX_H[0]!, 0.2, 0], [0.3, 0, BOX_H[2]!], [-0.4, -BOX_H[1]!, 0.2]] as P3[]);
    const ti = ballRoom({ solid, P }) > 0 ? 0 : 1, { options, answer } = shuffled(r, ti, [1 - ti]);
    return { solid, P, options, answer };
  },
  scene: ({ solid, P }) => scene3([
    solid === 'sheet' ? { k: 'plane3', point: [0, 0, 0], normal: [0, 0, 1], size: 3.4, role: 'given', opacity: 0.35 }
      : { k: 'box3', g: homog(rotZ(0), [0, 0, 0]), half: BOX_H, role: 'given', opacity: 0.22 },
    { k: 'sphere3', c: P, r: 0.35, role: 'accent', opacity: 0.3 }, pt3(P, 'accent', 'P', 0.07),
    t3([0, 0, -1.7], solid === 'sheet' ? 'a flat sheet' : 'a solid box', 'fixed')], { distance: 6.5, target: [0, 0, 0], yaw: -1.05, pitch: 0.3 }),
  widget: ({ options }) => ({ k: 'choice', options: options.map((k) => shrinkIcon(k === 0)) }),
  truth: ({ answer }) => answer,
  reveal: ({ solid, P }) => {
    const room = ballRoom({ solid, P });
    if (room > 0) return [{ k: 'sphere3', c: P, r: Math.min(0.3, room * 0.8), role: 'truth', opacity: 0.45 }, t3(p3(add(P, [0, 0, 0.7])), 'fits inside', 'truth')];
    const up: P3 = solid === 'sheet' ? [0, 0, 1] : p3(BOX_H.map((h, i) => (Math.abs(Math.abs(P[i]!) - h) < 1e-9 ? Math.sign(P[i]!) : 0)));
    return [{ k: 'sphere3', c: P, r: 0.15, role: 'truth', opacity: 0.45 }, { k: 'arrow3', from: P, to: p3(add(P, scale(up, 0.7))), role: 'truth' },
      ...(solid === 'sheet' ? [{ k: 'arrow3', from: P, to: p3(add(P, scale(up, -0.7))), role: 'truth' } as El3] : []),
      t3(p3(add(P, scale(up, 0.95))), solid === 'sheet' ? 'out both sides' : 'pokes out', 'truth')];
  },
  hints: ({ solid, P }) => {
    const room = ballRoom({ solid, P }), near = BOX_H.map((h, i) => h - Math.abs(P[i]!)), i0 = near.indexOf(Math.min(...near));
    const face = p3(P.map((x, i) => (i === i0 ? Math.sign(x || 1) * BOX_H[i]! : x)));
    return [
      [ring3(P, 0.45)],
      [note3([0, 0, 1.9], 'shrink the ball')],
      [{ k: 'sphere3', c: P, r: 0.12, role: 'hint', opacity: 0.4 }, ...(solid === 'sheet' ? [nudge3(P, p3(add(P, [0, 0, 0.8])), 'above'), nudge3(P, p3(add(P, [0, 0, -0.8])), 'below')] : [])],
      solid === 'sheet' ? [note3([0, 0, 1.4], 'no thickness')] : room > 0 ? [s3(P, face, 'hint', false, undefined, 4), note3([0, 0, 1.4], `gap ${f1(room)}`)] : [note3([0, 0, 1.4], 'P on face')],
    ];
  },
  misconceptions: [{ test: (p, i) => i.solid === 'sheet' && i.options[p] === 0, hint: () => [note3([0, 0, 2.4], 'half above, half below')] }],
});

// ═════════════════════════ Convex sets ═════════════════════════
type CShape = { pts: V2[]; hole?: number; convex: boolean; fail?: [V2, V2] };
const crescent = (): V2[] => [...range(29).map((i) => pol(1, (40 + (280 * i) / 28) * DEG)), ...range(21).map((i) => pol(0.716, (296.2 - (232.4 * i) / 20) * DEG, [0.45, 0]))];
const starPts = (R = 1, r0 = 0.42, rot = 90): V2[] => range(10).map((i) => pol(i % 2 ? r0 : R, (rot + i * 36) * DEG));
const SHAPES_C: Record<string, CShape> = {
  disk: { pts: circlePts([0, 0], 1, 40).slice(0, 40), convex: true },
  triangle: { pts: [[-1, -0.85], [1, -0.85], [0.1, 1]], convex: true },
  square: { pts: [[-0.85, -0.85], [0.85, -0.85], [0.85, 0.85], [-0.85, 0.85]], convex: true },
  hexagon: { pts: range(6).map((i) => pol(1, (i * 60) * DEG)), convex: true },
  halfdisk: { pts: circlePts([0, -0.4], 1.1, 24, 0, PI), convex: true },
  star: { pts: starPts(), convex: false, fail: [pol(0.85, 90 * DEG), pol(0.85, 162 * DEG)] },
  crescent: { pts: crescent(), convex: false, fail: [[0.35, 0.8], [0.35, -0.8]] },
  ring: { pts: circlePts([0, 0], 1, 40).slice(0, 40), hole: 0.5, convex: false, fail: [[-0.75, 0], [0.75, 0]] },
  lshape: { pts: [[-1, -1], [1, -1], [1, -0.3], [-0.3, -0.3], [-0.3, 1], [-1, 1]], convex: false, fail: [[0.8, -0.65], [-0.65, 0.8]] },
  pacman: { pts: [[0, 0], ...circlePts([0, 0], 1, 30, 35 * DEG, 325 * DEG)], convex: false, fail: [pol(0.85, 50 * DEG), pol(0.85, -50 * DEG)] },
};
const shapeEls = (name: string, at: V2, role: Role = 'given'): El2[] => {
  const s = SHAPES_C[name]!, P = s.pts.map((p) => pl(p, at));
  return s.hole ? ringFill(at, s.hole, 1, role) : [poly(P, role, true, 2)];
};
const convexCount = defineProbe<{ names: string[] }, number>({
  id: 'geometry.convex-set/count-convex', concept: 'geometry.convex-set', pattern: 'count', prompt: 'How many of these shapes are convex?', difficulty: 2,
  generate: (r) => ({ names: until(r, (r) => r.shuffle(Object.keys(SHAPES_C)).slice(0, 5), (ns) => ns.some((k) => SHAPES_C[k]!.convex) && ns.some((k) => !SHAPES_C[k]!.convex)) }),
  scene: ({ names }) => scene2([-0.4, -1.9, 13.4, 1.9], ...names.flatMap((k, i) => [...shapeEls(k, [1.3 + 2.6 * i, 0.1]), txt([1.3 + 2.6 * i, -1.45], 'ABCDE'[i]!, 'given', 15)])),
  widget: () => ({ k: 'count', max: 5, start: 0 }),
  truth: ({ names }) => names.filter((k) => SHAPES_C[k]!.convex).length,
  reveal: ({ names }) => names.flatMap((k, i) => SHAPES_C[k]!.convex ? [txt([1.3 + 2.6 * i, 1.5], 'convex', 'truth', 14)] : []),
  hints: ({ names }) => {
    const fails = names.flatMap((k, i) => { const f = SHAPES_C[k]!.fail; return f ? [seg(pl(f[0], [1.3 + 2.6 * i, 0.1]), pl(f[1], [1.3 + 2.6 * i, 0.1]), 'hint', 3)] : []; });
    const i0 = names.findIndex((k) => SHAPES_C[k]!.fail);   // the shape that owns fails[0]
    return [
      names.map((_, i) => ring([1.3 + 2.6 * i, 0.1], 1.2)),
      [note([6.5, 1.6], 'segment stays inside?', 14)],
      [fails[0]!, note([1.3 + 2.6 * i0, -1.75], 'this one leaves', 13)],
      fails,
    ];
  },
  misconceptions: [{ test: (p, { names }) => p === names.length, hint: ({ names }) => [note([1.3 + 2.6 * names.findIndex((k) => SHAPES_C[k]!.fail), 1.6], 'look for dents', 13)] }],
});

const starLeak = defineProbe<{ rot: number; i: number; j: number }, V2>({
  id: 'geometry.convex-set/star-leak', concept: 'geometry.convex-set', pattern: 'place-point', prompt: 'Place Q so segment PQ leaves the star.', difficulty: 2,
  generate: (r) => {
    const rot = r.int(0, 7) * 9, tips = range(5).map((k) => rot + 90 + 72 * k);
    const j = tips.reduce((best, t, k) => (angleDiff(t * DEG, -45 * DEG) < angleDiff(tips[best]! * DEG, -45 * DEG) ? k : best), 0);
    return { rot, j, i: (j + r.pick([1, 4])) % 5 };
  },
  scene: ({ rot, i }) => { const S = starPts(3, 1.25, rot + 90); return scene2([-4.5, -4, 4.5, 4], poly(S, 'given', true, 2.5), dot2(pol(2.4, (rot + 90 + 72 * i) * DEG), 'accent', 'P', 8)); },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.25 }),
  truth: ({ rot, j }) => { const p = pol(2.4, (rot + 90 + 72 * j) * DEG); return [snapTo(p[0], 0.25), snapTo(p[1], 0.25)]; },
  judge: (q, { rot, i }) => {
    const S = starPts(3, 1.25, rot + 90), P = pol(2.4, (rot + 90 + 72 * i) * DEG);
    const inside = inPoly(q, S);
    const leaves = range(41).some((k) => { const x = pl(P, sc(mi(q, P), k / 40)); return !inPoly(x, S) && polyDist(x, S) > 0.05; });
    return { ok: inside && leaves, err: (inside ? 0 : 1) + (leaves ? 0 : 1) };
  },
  reveal: ({ rot, i, j }) => { const P = pol(2.4, (rot + 90 + 72 * i) * DEG), Q = pol(2.4, (rot + 90 + 72 * j) * DEG); return [seg(P, Q, 'truth', 3), truthPoint(Q, 'Q'), truthText([0, -3.6], 'PQ leaves star', 15)]; },
  hints: ({ rot, i }) => {
    const P = pol(2.4, (rot + 90 + 72 * i) * DEG), n1 = pol(1.25, (rot + 90 + 72 * i + 36) * DEG), n2 = pol(1.25, (rot + 90 + 72 * i - 36) * DEG);
    return [
      [ring(P)],
      [note([0, 3.6], 'jump over a dent', 15)],
      [ring(n1, 0.35), ring(n2, 0.35)],
      [seg(P, pl(n1, sc(mi(n1, P), 0.6)), 'hint', 2, undefined, true), note([0, -3.6], 'Q must be inside', 14)],
    ];
  },
});

/** Overlap scenes: shape a is fixed, shape b gets a seeded nudge and size. Whether the overlap is convex is computed by testing segments. */
type OvShape = { t: 'disk'; c: V2; r: number } | { t: 'poly'; pts: V2[] } | { t: 'ring'; c: V2; r0: number; r1: number };
const OVS: [OvShape, OvShape][] = [
  [{ t: 'disk', c: [-0.8, 0], r: 1.8 }, { t: 'disk', c: [0.9, 0.2], r: 1.6 }],
  [{ t: 'poly', pts: [[-2.5, -1.5], [1.5, -1.5], [-0.5, 2]] }, { t: 'disk', c: [0.8, 0], r: 1.5 }],
  [{ t: 'poly', pts: [[-2, -1.5], [1, -1.5], [1, 1.5], [-2, 1.5]] }, { t: 'disk', c: [1, 0.3], r: 1.6 }],
  [{ t: 'ring', c: [0, 0], r0: 1, r1: 2 }, { t: 'poly', pts: [[-2.6, -2.6], [0.4, -2.6], [0.4, 2.6], [-2.6, 2.6]] }],
  [{ t: 'poly', pts: crescent().map((p) => sc(p, 2.2)) }, { t: 'disk', c: [0.6, 0], r: 2 }],
  [{ t: 'poly', pts: SHAPES_C.lshape!.pts.map((p) => sc(p, 2)) }, { t: 'poly', pts: [[-2.4, -2.4], [1.2, -2.4], [1.2, 1.2], [-2.4, 1.2]] }],
  // A dented shape can still meet a blob in a convex patch: the overlap is what counts.
  [{ t: 'poly', pts: SHAPES_C.lshape!.pts.map((p) => sc(p, 2)) }, { t: 'disk', c: [-1.1, 1.1], r: 0.9 }],
  [{ t: 'ring', c: [0, 0], r0: 1, r1: 2 }, { t: 'disk', c: [1.75, 0.4], r: 0.65 }],
];
const ovMove = (sh: OvShape, off: V2, k: number): OvShape => {
  const c0: V2 = sh.t === 'poly' ? sc(sh.pts.reduce((a, q) => pl(a, q), [0, 0] as V2), 1 / sh.pts.length) : sh.c;
  const f = (q: V2) => pl(pl(c0, sc(mi(q, c0), k)), off);
  return sh.t === 'disk' ? { t: 'disk', c: f(sh.c), r: sh.r * k } : sh.t === 'ring' ? { t: 'ring', c: f(sh.c), r0: sh.r0 * k, r1: sh.r1 * k } : { t: 'poly', pts: sh.pts.map(f) };
};
/** Signed depth: positive inside (distance to the edge), negative outside. */
const ovDepth = (sh: OvShape, q: V2) => sh.t === 'disk' ? sh.r - d2(q, sh.c) : sh.t === 'ring' ? Math.min(sh.r1 - d2(q, sh.c), d2(q, sh.c) - sh.r0)
  : (inPoly(q, sh.pts) ? 1 : -1) * polyDist(q, sh.pts);
/** Disks and convex polygons (every turn the same way). */
const ovConvex = (sh: OvShape) => sh.t === 'disk' || (sh.t === 'poly' && new Set(sh.pts.map((p, i) => {
  const q = sh.pts[(i + 1) % sh.pts.length]!, w = sh.pts[(i + 2) % sh.pts.length]!; return Math.sign((q[0] - p[0]) * (w[1] - q[1]) - (q[1] - p[1]) * (w[0] - q[0]));
}).filter((x) => x !== 0)).size === 1);
/** Membership only (cheaper than depth: no edge distance for polygons). */
const ovIn = (sh: OvShape, q: V2) => sh.t === 'disk' ? d2(q, sh.c) <= sh.r : sh.t === 'ring' ? d2(q, sh.c) <= sh.r1 && d2(q, sh.c) >= sh.r0 : inPoly(q, sh.pts);
const ovEls = (sh: OvShape, role: Role): El2[] => sh.t === 'disk' ? [circ(sh.c, sh.r, role, true)] : sh.t === 'ring' ? ringFill(sh.c, sh.r0, sh.r1, role) : [poly(sh.pts, role, true)];
/** Test the overlap: the segment between two well-inside points whose middle leaves it for longest (leak 0 = convex as far as we can see).
 *  Membership is rasterised once on a 0.05 grid and segments sampled every 0.1; endpoints sit at least 0.15 inside, so a convex overlap never shows a false leak. */
function ovTest(a: OvShape, b: OvShape): { test: [V2, V2]; leak: number; c: V2 } {
  const depth = (q: V2) => Math.min(ovDepth(a, q), ovDepth(b, q)), H = 0.05, NX = 137, NY = 113;
  const [u, v] = a.t === 'poly' ? [b, a] : [a, b], grid = new Int8Array(NX * NY);   // cells filled on demand; cheap shape tested first
  const inside = (q: V2) => {
    const ix = Math.round((q[0] + 3.4) / H), iy = Math.round((q[1] + 2.8) / H);
    if (ix < 0 || iy < 0 || ix >= NX || iy >= NY) return false;
    const k = iy * NX + ix;
    if (!grid[k]) { const g: V2 = [-3.4 + H * ix, -2.8 + H * iy]; grid[k] = ovIn(u, g) && ovIn(v, g) ? 1 : 2; }
    return grid[k] === 1;
  };
  const pts: V2[] = [];
  for (let x = -3.2; x <= 3.3; x += 0.4) for (let y = -2.6; y <= 2.7; y += 0.4) if (depth([x, y]) >= 0.15) pts.push([x, y]);
  if (pts.length < 2) return { test: [[0, 0], [0, 0]], leak: -1, c: [0, 0] };
  const c = sc(pts.reduce((s, q) => pl(s, q), [0, 0] as V2), 1 / pts.length);
  if (ovConvex(a) && ovConvex(b)) {   // two convex shapes: no leak possible, show the longest segment
    let far = { test: [pts[0]!, pts[1]!] as [V2, V2], len: 0 };
    for (let i = 0; i < pts.length; i++) for (let j = i + 1; j < pts.length; j++) { const L = d2(pts[i]!, pts[j]!); if (L > far.len) far = { test: [pts[i]!, pts[j]!], len: L }; }
    return { test: far.test, leak: 0, c };
  }
  let best = { test: [pts[0]!, pts[pts.length - 1]!] as [V2, V2], leak: 0, len: 0 };
  for (let i = 0; i < pts.length; i++) for (let j = i + 1; j < pts.length; j++) {
    const P = pts[i]!, Q = pts[j]!, L = d2(P, Q), k = Math.ceil(L / (2 * H));
    let run = 0, worst = 0;
    for (let t = 1; t < k; t++) { if (!inside(pl(P, sc(mi(Q, P), t / k)))) { run++; worst = Math.max(worst, run); } else run = 0; }
    const leak = (worst * L) / k;
    if (leak > best.leak + 1e-9 || (leak === 0 && best.leak === 0 && L > best.len)) best = { test: [P, Q], leak, len: L };
  }
  return { test: best.test, leak: best.leak, c };
}
/** Horizontal hatching of the overlap (the reveal's shading). */
function ovHatch(a: OvShape, b: OvShape, role: Role): El2[] {
  const out: El2[] = [], [u, v] = a.t === 'poly' ? [b, a] : [a, b];
  for (let y = -2.7; y <= 2.7; y += 0.16) {
    let x0: number | null = null;
    for (let x = -3.4; x <= 3.43; x += 0.03) {
      const inside = x <= 3.4 && ovIn(u, [x, y]) && ovIn(v, [x, y]);
      if (inside && x0 === null) x0 = x; else if (!inside && x0 !== null) { if (x - x0 > 0.05) out.push(seg([x0, y], [x - 0.03, y], role, 2)); x0 = null; }
    }
  }
  return out;
}
type Ovl = { k: number; off: V2; s: number; test: [V2, V2]; convex: boolean; c: V2; options: number[]; answer: number };
const ovShapes = ({ k, off, s }: { k: number; off: V2; s: number }): [OvShape, OvShape] => [OVS[k]![0], ovMove(OVS[k]![1], off, s)];
const cvxIcon = (yes: boolean): Scene2 => scene2([-2.2, -1.5, 2.2, 1.5],
  ...(yes ? [circ([0, 0.1], 0.95, 'given', true), seg([-0.5, -0.3], [0.55, 0.5], 'accent', 3)] : [poly(crescent().map((p) => sc(p, 0.95)).map((p) => pl(p, [0, 0.1])), 'given', true, 2), seg([0.33, 0.86], [0.33, -0.66], 'accent', 3)]),
  txt([0, -1.2], yes ? 'convex' : 'not convex', 'given', 14));
const overlapConvex = defineProbe<Ovl, number>({
  id: 'geometry.convex-set/overlap', concept: 'geometry.convex-set', pattern: 'pick-picture', prompt: 'Is the overlap of the two convex?', difficulty: 3,
  generate: (r) => {
    const g = until(r, (r) => {
      const k = r.int(0, OVS.length - 1), off: V2 = [snapTo(r.uniform(-0.4, 0.4), 0.05), snapTo(r.uniform(-0.4, 0.4), 0.05)], s = snapTo(r.uniform(0.9, 1.1), 0.01);
      return { k, off, s, ...ovTest(...ovShapes({ k, off, s })) };
    }, ({ leak }) => leak === 0 || leak >= 0.4);   // no borderline dents
    const convex = g.leak === 0, ti = convex ? 0 : 1, { options, answer } = shuffled(r, ti, [1 - ti]);
    return { k: g.k, off: g.off, s: g.s, test: g.test, convex, c: g.c, options, answer };
  },
  scene: (o) => { const [a, b] = ovShapes(o); return scene2([-3.4, -2.8, 3.4, 2.8], ...ovEls(a, 'given'), ...ovEls(b, 'accent')); },
  widget: ({ options }) => ({ k: 'choice', options: options.map((o) => cvxIcon(o === 0)) }),
  truth: ({ answer }) => answer,
  reveal: (o) => [...ovHatch(...ovShapes(o), 'truth'), seg(o.test[0], o.test[1], 'truth', 3.5), truthPoint(o.test[0]), truthPoint(o.test[1]),
    truthText([0, -2.5], o.convex ? 'overlap is convex' : 'overlap not convex', 15)],
  hints: (o) => [
    [ring(o.c, 0.6)],
    [note([0, 2.5], 'judge the overlap', 14)],
    [...ovHatch(...ovShapes(o), 'hint').filter((_, i) => i % 2 === 0)],
    [seg(o.test[0], o.test[1], 'hint', 3), mark(o.test[0]), mark(o.test[1])],
  ],
  misconceptions: [
    { test: (p, o) => !o.convex && o.options[p] === 0, hint: () => [note([0, -2.5], 'find a leaking segment', 14)] },
    { test: (p, o) => o.convex && o.options[p] === 1, hint: () => [note([0, -2.5], 'test the overlap only', 14)] },
  ],
});

// ═════════════════════════ Curves and surfaces ═════════════════════════
type Obj = 'circle' | 'helix' | 'segment' | 'sphere' | 'torus' | 'plane' | 'dots';
const OBJ_DIM: Record<Obj, number> = { circle: 1, helix: 1, segment: 1, sphere: 2, torus: 2, plane: 2, dots: 0 };
const helixPt = (s: number): P3 => [1.2 * Math.cos(s), 1.2 * Math.sin(s), 0.12 * s];
/** The object, the ant's spot and the free directions there. */
function objInfo(o: Obj): { els: El3[]; ant: P3; dirs: P3[] } {
  switch (o) {
    case 'circle': return { els: [{ k: 'path3', role: 'given', pts: circle3([0, 0, 1], 1.6, [1, 0, 0], [0, 1, 0]) }], ant: [0, -1.6, 1], dirs: [[1, 0, 0]] };
    case 'helix': return { els: [{ k: 'path3', role: 'given', pts: range(121).map((i) => helixPt((i * 4 * PI) / 120)) }], ant: helixPt(2.5 * PI), dirs: [p3(normalize([-1.2 * Math.sin(2.5 * PI), 1.2 * Math.cos(2.5 * PI), 0.12]))] };
    case 'segment': return { els: [s3([-1.5, -1, 0.3], [1.5, 1, 1.8], 'given', false, undefined, 3)], ant: [0, 0, 1.05], dirs: [p3(normalize([3, 2, 1.5]))] };
    case 'sphere': return { els: [{ k: 'sphere3', c: [0, 0, 1], r: 1.4, role: 'given', opacity: 0.3 }], ant: p3(add([0, 0, 1], scale(normalize([0.3, -0.7, 0.65]), 1.4))), dirs: [p3(normalize(cross([0.3, -0.7, 0.65], [0, 0, 1]))), p3(normalize(cross([0.3, -0.7, 0.65], cross([0.3, -0.7, 0.65], [0, 0, 1]))))] };
    case 'torus': return { els: torusWire(1.5, 0.55, [0, 0, 0.8], 'given'), ant: torusPt(1.5, 0.55, -PI / 2, PI / 2, [0, 0, 0.8]), dirs: [[1, 0, 0], [0, 1, 0]] };
    case 'plane': return { els: [{ k: 'plane3', point: [0, 0, 1], normal: p3(normalize([0.3, -0.4, 1])), size: 3, role: 'given', opacity: 0.3 }], ant: [0, 0, 1], dirs: [p3(normalize(cross([0.3, -0.4, 1], [0, 0, 1]))), p3(normalize(cross([0.3, -0.4, 1], cross([0.3, -0.4, 1], [0, 0, 1]))))] };
    case 'dots': return { els: [pt3([-1, -0.5, 0.8], 'given', undefined, 0.1), pt3([0.8, 0.6, 1.4], 'given', undefined, 0.1)], ant: [0.2, -0.8, 1.1], dirs: [] };
  }
}
const objScene = (o: Obj) => { const { els, ant } = objInfo(o); return scene3([{ k: 'floor', size: 5, step: 0.5 }, ...els, ...(o === 'dots' ? [pt3(ant, 'given', undefined, 0.1)] : []), pt3(ant, 'accent', 'ant', 0.09)], { distance: 7, target: [0, 0, 1], yaw: -1.1, pitch: 0.45 }); };
/** One double-headed arrow per free direction (forward and back along it count once), numbered 1, 2. */
const dirArrows = (ant: P3, dirs: P3[], role: Role = 'hint'): El3[] => dirs.flatMap((d, i) => {
  const a = p3(add(ant, scale(d, -0.8))), b = p3(add(ant, scale(d, 0.8)));
  return [{ k: 'arrow3', from: a, to: b, role, label: String(i + 1) } as El3, { k: 'arrow3', from: b, to: a, role } as El3];
});

const dimCount = defineProbe<{ o: Obj }, number>({
  id: 'geometry.curves-and-surfaces/dimension', concept: 'geometry.curves-and-surfaces', pattern: 'count', prompt: 'How many free directions does the ant have?', difficulty: 2,
  generate: (r) => ({ o: r.pick(['circle', 'helix', 'segment', 'sphere', 'torus', 'plane', 'circle', 'sphere', 'torus', 'dots'] as Obj[]) }),
  scene: ({ o }) => objScene(o),
  widget: () => ({ k: 'count', max: 4, start: 4 }),
  truth: ({ o }) => OBJ_DIM[o],
  reveal: ({ o }) => { const { ant, dirs } = objInfo(o); return [...dirArrows(ant, dirs, 'truth'), t3(p3(add(ant, [0, 0, 0.6])), `dimension ${OBJ_DIM[o]}`, 'truth')]; },
  hints: ({ o }) => {
    const { ant, dirs } = objInfo(o);
    return [
      [ring3(ant, 0.25)],
      [dirs[0] ? nudge3(ant, p3(add(ant, scale(dirs[0], 0.8))), 'walk') : note3(p3(add(ant, [0, 0, 0.5])), 'stuck?')],
      [note3([1.8, -1.8, 0.1], 'stay on shape')],
      dirs.length ? dirArrows(ant, dirs) : [note3(p3(add(ant, [0, 0, -0.5])), 'cannot move')],
    ];
  },
  misconceptions: [
    { test: (p, { o }) => OBJ_DIM[o] > 0 && p === 2 * OBJ_DIM[o], hint: () => [note3([0, 0, 2.6], 'back = same line')] },
    { test: (p, { o }) => OBJ_DIM[o] === 2 && p === 3, hint: () => [note3([0, 0, 2.6], 'just the skin')] },
    { test: (p, { o }) => OBJ_DIM[o] === 1 && p === 3, hint: () => [note3([0, 0, 2.6], 'just the line')] },
  ],
});

const ANT_ICON = ['one line', 'a flat sheet', 'all of space', 'one way'];
const antIcon = (k: number): Scene2 => scene2([-2.2, -1.5, 2.2, 1.5],
  ...(k === 0 ? [arrow([0, 0.1], [1.4, 0.55], 'accent', 3), arrow([0, 0.1], [-1.4, -0.35], 'accent', 3)]
    : k === 1 ? [{ k: 'param', f: (s: number) => [1.5 * Math.cos(s), 0.55 * Math.sin(s) + 0.1] as V2, from: 0, to: 2 * PI, role: 'fixed', width: 1.5 } as El2, ...range(6).map((i) => arrow([0, 0.1], [1.3 * Math.cos(i * PI / 3), 0.47 * Math.sin(i * PI / 3) + 0.1], 'accent', 2.5))]
      : k === 2 ? [circ([0, 0.1], 1.1, 'fixed', false, true), ...range(8).map((i) => arrow([0, 0.1], pol(1, (i * PI) / 4, [0, 0.1]), 'accent', 2.5))]
        : [arrow([0, 0.1], [1.4, 0.55], 'accent', 3)]),
  dot2([0, 0.1], 'given', undefined, 5), txt([0, -1.25], ANT_ICON[k]!, 'given', 14));
const antDirs = defineProbe<{ o: Obj; options: number[]; answer: number }, number>({
  id: 'geometry.curves-and-surfaces/ant-directions', concept: 'geometry.curves-and-surfaces', pattern: 'pick-picture', prompt: 'Which directions can the ant walk?', difficulty: 2,
  generate: (r) => { const o = r.pick(['sphere', 'torus', 'plane', 'circle', 'helix'] as Obj[]), ti = OBJ_DIM[o] === 2 ? 1 : 0, { options, answer } = shuffled(r, ti, [0, 1, 2, 3].filter((k) => k !== ti)); return { o, options, answer }; },
  scene: ({ o }) => objScene(o),
  widget: ({ options }) => ({ k: 'choice', options: options.map(antIcon) }),
  truth: ({ answer }) => answer,
  reveal: ({ o }) => { const { ant, dirs } = objInfo(o); return dirArrows(ant, dirs, 'truth'); },
  hints: ({ o }) => {
    const { ant, dirs } = objInfo(o), nrm = dirs.length === 2 ? p3(normalize(cross(dirs[0]!, dirs[1]!))) : null;
    return [
      [ring3(ant, 0.25)],
      [note3(p3(add(ant, [0, 0, 0.55])), 'never leave it')],
      [nudge3(ant, p3(add(ant, scale(dirs[0]!, 0.9))), 'one way')],
      nrm ? [{ k: 'plane3', point: ant, normal: nrm, size: 1.4, role: 'hint', opacity: 0.35 }] : [{ k: 'axis3', point: ant, dir: dirs[0]!, length: 2.2, role: 'hint' }],
    ];
  },
});

type Pic = 'circle' | 'disk' | 'square' | 'segment' | 'outline' | 'wave' | 'lollipop' | 'flag' | 'kite';
const picEls = (p: Pic, at: V2, role: Role = 'given'): El2[] => {
  const P = (x: number, y: number): V2 => [at[0] + x, at[1] + y];
  switch (p) {
    case 'circle': return [circ(at, 0.9, role)];
    case 'disk': return [circ(at, 0.9, role, true)];
    case 'square': return [poly([P(-0.8, -0.8), P(0.8, -0.8), P(0.8, 0.8), P(-0.8, 0.8)], role, true)];
    case 'segment': return [seg(P(-1, -0.6), P(1, 0.7), role, 3)];
    case 'outline': return [poly([P(-0.8, -0.8), P(0.8, -0.8), P(0.8, 0.8), P(-0.8, 0.8)], role, false, 3)];
    case 'wave': return [{ k: 'param', f: (s) => P(-1 + 2 * s, 0.5 * Math.sin(s * 2 * PI)), from: 0, to: 1, role, width: 3 }];
    case 'lollipop': return [circ(P(0, 0.35), 0.6, role, true), seg(P(0, -0.25), P(0, -1.1), role, 3)];
    case 'flag': return [poly([P(-0.2, 0), P(0.9, 0), P(0.9, 0.9), P(-0.2, 0.9)], role, true), seg(P(-0.2, 0), P(-1, -0.9), role, 3)];
    case 'kite': return [poly([P(0, 1), P(0.6, 0.3), P(0, -0.2), P(-0.6, 0.3)], role, true), { k: 'param', f: (s) => P(0.25 * Math.sin(s * 3 * PI), -0.2 - s), from: 0, to: 0.95, role, width: 3 }];
  }
};
const PURE: Pic[] = ['circle', 'disk', 'square', 'segment', 'outline', 'wave'], MIXED: Pic[] = ['lollipop', 'flag', 'kite'];
const oddDim = defineProbe<{ pics: Pic[]; answer: number }, number>({
  id: 'geometry.curves-and-surfaces/odd-one-out', concept: 'geometry.curves-and-surfaces', pattern: 'pick-picture', prompt: 'Which shape mixes two dimensions?', difficulty: 3,
  generate: (r) => { const answer = r.int(0, 3), pure = r.shuffle([...PURE]).slice(0, 3), pics = [...pure]; pics.splice(answer, 0, r.pick(MIXED)); return { pics, answer }; },
  scene: ({ pics }) => scene2([-0.3, -1.9, 11.3, 1.7], ...pics.flatMap((p, i) => [...picEls(p, [1.4 + 2.85 * i, 0.15]), txt([1.4 + 2.85 * i, -1.55], 'ABCD'[i]!, 'given', 15)])),
  widget: ({ pics }) => ({ k: 'choice', options: pics.map((p) => scene2([-2.2, -1.4, 2.2, 1.4], ...picEls(p, [0, 0]))) }),
  truth: ({ answer }) => answer,
  reveal: ({ pics, answer }) => [...picEls(pics[answer]!, [1.4 + 2.85 * answer, 0.15], 'truth'), truthText([1.4 + 2.85 * answer, 1.5], 'parts 2D and 1D', 13)],
  hints: ({ pics }) => {
    const spots = (p: Pic, at: V2): V2[] => {
      const P = (x: number, y: number): V2 => [at[0] + x, at[1] + y];
      return p === 'circle' ? [P(0.9, 0), P(0, -0.9)] : p === 'disk' || p === 'square' ? [P(0, 0), P(0.3, -0.3)] : p === 'segment' ? [P(0, 0.05), P(-0.6, -0.33)]
        : p === 'outline' ? [P(0.8, 0), P(0, -0.8)] : p === 'wave' ? [P(-0.5, 0.5), P(0.5, -0.5)] : p === 'lollipop' ? [P(0, 0.35), P(0, -0.8)] : p === 'flag' ? [P(0.35, 0.45), P(-0.6, -0.45)] : [P(0, 0.4), P(0.2, -0.8)];
    };
    const dims = (p: Pic): string[] => p === 'disk' || p === 'square' ? ['2', '2'] : MIXED.includes(p) ? ['2', '1'] : ['1', '1'];
    return [
      pics.map((_, i) => ring([1.4 + 2.85 * i, 0.15], 1.25)),
      [note([5.5, 1.45], 'zoom into parts', 14)],
      pics.flatMap((p, i) => spots(p, [1.4 + 2.85 * i, 0.15]).map((s) => circ(s, 0.2, 'hint', true))),
      // Worked examples on two of the pure pictures (one flat-filled, one thin if possible), never on the mixed one.
      (() => {
        const pure = pics.map((p, i) => i).filter((i) => !MIXED.includes(pics[i]!));
        const two = pure.find((i) => dims(pics[i]!)[0] === '2'), one = pure.find((i) => dims(pics[i]!)[0] === '1');
        const show = two !== undefined && one !== undefined ? [two, one] : pure.slice(0, 2);
        return show.flatMap((i) => spots(pics[i]!, [1.4 + 2.85 * i, 0.15]).map((s, k) => note(pl(s, [0.35, 0.3]), `${dims(pics[i]!)[k]}D`, 14)));
      })(),
    ];
  },
});

export const probes = [
  pyHyp, pySquares, rayExit, crossAxis, gridDist, swing, quarterTurn, measure, thirdAngle, thirdWedge, scaleCorner, missingSide,
  circleRay, topHalf, roll, arcLength, shearArea, triArea, slantBox, stacks, place3, step3, tiltSheet, linePlane,
  sphereLine, sphereRay, mirrorCorner, handed, sameShape, moveKeep, ccCount, ccPlace,
  dropFoot, slopeFlip, wrapEdge, diagPath, donutLoop, twoSpheres, circleSphere, threeSpheres,
  reachRange, reachRing, whichTriple, whatShape, whereMeet, repeatEq, interiorCount, interiorPick, shrinkDisk, ballSpace,
  convexCount, starLeak, overlapConvex, dimCount, antDirs, oddDim,
];
void [hop, hops, mark, ring3, nudge3, note3, lineScene, shuffled, norm, sub, dot, cross, normalize, homog, rotX, rotY, rotZ, mulV, rotOf, transOf, inPoly, polyDist, ringFill, circlePts, circle3, axes3, t3, pt3, s3, torusWire];
export type { Mat, Scene2, Scene3 };

