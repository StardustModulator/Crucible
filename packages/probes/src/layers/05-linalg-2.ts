// Linear algebra II: products of maps, projections, SVD pictures, forms and functionals.
// Every matrix is shown as what it DOES: squares to parallelograms, circles to ellipses,
// grids to slanted grids, planes and lines in space.
import {
  defineProbe, scene2, scene3, ring, nudge, bracket, note, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, v2, v3, DEG, PI,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type Scene3, type Pose2,
} from '../kit.ts';
import {
  mul, mulV, det, inv, transpose, svd, symEig, dot, normalize, cross, rot2, se2, apply2, angleDiff, wrap, chain, scaleM, type Mat,
} from '@crucible/math';

// ───────────── small helpers (2D) ─────────────
type Mx = number[][];
type P2 = readonly number[];
const ap = (A: Mat, p: P2): V2 => v2(mulV(A, p));
const add2 = (a: P2, b: P2): V2 => [a[0]! + b[0]!, a[1]! + b[1]!];
const sub2 = (a: P2, b: P2): V2 => [a[0]! - b[0]!, a[1]! - b[1]!];
const sc2 = (a: P2, s: number): V2 => [a[0]! * s, a[1]! * s];
const len2 = (a: P2) => Math.hypot(a[0]!, a[1]!);
const dir2 = (a: P2): V2 => sc2(a, 1 / (len2(a) || 1));
const perp = (a: P2): V2 => [-a[1]!, a[0]!];
const unit = (t: number): V2 => [Math.cos(t), Math.sin(t)];
const ang = (a: P2) => Math.atan2(a[1]!, a[0]!);
const R = (deg: number): Mx => rot2(deg * DEG);
const D2 = (a: number, b: number): Mx => [[a, 0], [0, b]];
const outer = (a: P2, b: P2): Mx => a.map((x) => b.map((y) => x * y));
const I2: Mx = [[1, 0], [0, 1]];
const I3: Mx = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
/** Angle between two LINES (directions mod π). */
const lineDiff = (a: number, b: number) => angleDiff(2 * a, 2 * b) / 2;
const near = (p: P2, q: P2, tol: number) => Math.hypot(p[0]! - q[0]!, p[1]! - q[1]!) <= tol;
const fx = (x: number) => n(Math.abs(x) < 1e-9 ? 0 : x);
const fp = (n: number): string => (n < -1e-9 ? `(${fx(n)})` : fx(n));
const rows = (A: Mat) => A.map((r) => r.map(fx));
const SQ: V2[] = [[0, 0], [1, 0], [1, 1], [0, 1]];
/** The letter F: an asymmetric shape, so turns and flips are visible. */
const FSH: V2[] = [[0.3, 0.2], [0.65, 0.2], [0.65, 0.9], [1.1, 0.9], [1.1, 1.22], [0.65, 1.22], [0.65, 1.62], [1.3, 1.62], [1.3, 1.95], [0.3, 1.95]];
const img = (A: Mat, pts: readonly P2[], at: P2 = [0, 0], s = 1): V2[] => pts.map((p) => add2(at, sc2(ap(A, p), s)));
const shape = (A: Mat, pts: readonly P2[], role: Role = 'given', at: P2 = [0, 0], fill = true, s = 1, dash = false): El2 =>
  ({ k: 'polyline', pts: img(A, pts, at, s), closed: true, fill, role, width: 2, dash });
/** Image of the unit square, with its two edges coloured x (red) and y (green) to show orientation. */
const square = (A: Mat, at: P2 = [0, 0], role: Role = 'given', s = 1): El2[] => [
  shape(A, SQ, role, at, true, s),
  { k: 'arrow', from: v2(at), to: add2(at, sc2(ap(A, [1, 0]), s)), role: role === 'given' ? 'x' : role, width: 3 },
  { k: 'arrow', from: v2(at), to: add2(at, sc2(ap(A, [0, 1]), s)), role: role === 'given' ? 'y' : role, width: 3 },
];
const unitSq = (at: P2 = [0, 0], s = 1): El2 => ({ k: 'polyline', pts: SQ.map((p) => add2(at, sc2(p, s))), closed: true, role: 'fixed', dash: true, width: 1.5 });
const ell = (A: Mat, role: Role = 'given', at: P2 = [0, 0], s = 1, dash = false, label?: string): El2 =>
  ({ k: 'param', f: (t) => add2(at, sc2(ap(A, [Math.cos(t), Math.sin(t)]), s)), from: 0, to: 2 * PI, role, dash, width: 2.5, label });
const circ = (c: P2, r: number, role: Role = 'fixed', dash = false): El2 => ({ k: 'circle', c: v2(c), r, role, dash });
const seg = (a: P2, b: P2, role: Role = 'given', width = 2, dash = false, label?: string): El2 => ({ k: 'segment', a: v2(a), b: v2(b), role, width, dash, label });
const arr = (from: P2, to: P2, role: Role = 'given', label?: string, width = 3): El2 => ({ k: 'arrow', from: v2(from), to: v2(to), role, width, label });
const txt = (at: P2, text: string, role: Role = 'given', size = 18): El2 => ({ k: 'text', at: v2(at), text, role, size });
const dot2 = (at: P2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at: v2(at), role, size, label });
/** A dashed line through `at` along d. */
const lineThru = (d: P2, role: Role = 'fixed', L = 14, at: P2 = [0, 0], dash = true, width = 1.6): El2 => { const u = dir2(d); return seg(add2(at, sc2(u, -L)), add2(at, sc2(u, L)), role, width, dash); };
const mat = (at: P2, A: readonly (readonly (number | string)[])[], role: Role = 'given', cell?: number): El2 =>
  ({ k: 'matrix', at: v2(at), rows: A.map((r) => r.map((x) => (typeof x === 'number' ? fx(x) : x))), role, ...(cell ? { cell } : {}) });
const rightMark = (at: P2, d: P2, s = 0.28, role: Role = 'hint'): El2 => {
  const u = dir2(d), p = perp(u);
  return { k: 'polyline', pts: [add2(at, sc2(u, s)), add2(add2(at, sc2(u, s)), sc2(p, s)), add2(at, sc2(p, s))], role, width: 2 };
};
/** A faint square grid of half-width r around c (for side-by-side panels). */
function panelGrid(c: P2, r: number, step = 1): El2[] {
  const out: El2[] = [];
  for (let k = -Math.floor(r / step); k <= Math.floor(r / step); k++) {
    const role: Role = 'fixed', op = k === 0 ? 0.7 : 0.22;
    out.push({ ...seg([c[0]! + k * step, c[1]! - r], [c[0]! + k * step, c[1]! + r], role, 1), opacity: op });
    out.push({ ...seg([c[0]! - r, c[1]! + k * step], [c[0]! + r, c[1]! + k * step], role, 1), opacity: op });
  }
  return out;
}
const grid = (r: number, ...els: (El2 | false | null | undefined)[]) => scene2([-r, -r, r, r], { k: 'grid', step: 1, role: 'fixed' }, ...els);
/** A wedge (filled sector) from the origin between angles a0 and a1. */
const wedge = (a0: number, a1: number, r: number, role: Role = 'hint', c: P2 = [0, 0]): El2 => ({ k: 'arc', c: v2(c), r, a0, a1, wedge: true, role });
/** Reflection across the line through 0 at angle t. */
const mirror = (t: number): Mx => [[Math.cos(2 * t), Math.sin(2 * t)], [Math.sin(2 * t), -Math.cos(2 * t)]];
/** Order-widget truth: tiles show canon[shown[j]]; answer lists tile indices in canonical order. */
const orderTruth = (shown: readonly number[]) => shown.map((_, j) => j).sort((a, b) => shown[a]! - shown[b]!);
/** A 2D arrow-headed turn mark around c from angle a0 to a1. */
function turnMark(c: P2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2[] {
  const end = add2(c, sc2(unit(a1), r)), back = add2(c, sc2(unit(a1 - Math.sign(a1 - a0) * 0.18), r));
  return [{ k: 'arc', c: v2(c), r, a0, a1, role, ...(label ? { label } : {}) }, arr(back, end, role, undefined, 2.5)];
}
/** Symmetric 2×2 from eigen-angle (deg) and eigenvalues. */
const symFrom = (phiDeg: number, l1: number, l2: number): Mx => chain(R(phiDeg), D2(l1, l2), transpose(R(phiDeg)));

// ───────────── small helpers (3D) ─────────────
const add3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (a: readonly number[], s: number): V3 => [a[0]! * s, a[1]! * s, a[2]! * s];
const arr3 = (from: V3, to: V3, role: Role = 'given', label?: string): El3 => ({ k: 'arrow3', from, to, role, ...(label ? { label } : {}) });
const t3 = (at: V3, text: string, role: Role = 'given'): El3 => ({ k: 'text3', at, text, role });
const O3: V3 = [0, 0, 0];
/** amber underline under a text label (rings get clipped at the stage edge). */
const under = (at: P2, w: number, dy = 0.45): El2 => seg([at[0]! - w, at[1]! - dy], [at[0]! + w, at[1]! - dy], 'hint', 3);
/** The 12 edges of the parallelepiped spanned by a, b, c. */
function box3(a: V3, b: V3, c: V3, role: Role = 'given'): El3[] {
  const corners = [O3, a, b, c, add3(a, b), add3(a, c), add3(b, c), add3(add3(a, b), c)];
  const E: [number, number][] = [[0, 1], [0, 2], [0, 3], [1, 4], [1, 5], [2, 4], [2, 6], [3, 5], [3, 6], [4, 7], [5, 7], [6, 7]];
  return E.map(([i, j]) => ({ k: 'segment3', a: corners[i]!, b: corners[j]!, role, width: 1.5 }) as El3);
}
/** A wireframe surface z = f(x, y) over [-r, r]² (lines along two directions u and w). */
function surf(f: (x: number, y: number) => number, r: number, role: Role = 'given', u: V2 = [1, 0], lines = 9): El3[] {
  const w = perp(u), out: El3[] = [];
  for (let i = 0; i < lines; i++) {
    const s = -r + (2 * r * i) / (lines - 1);
    for (const [a, b] of [[u, w], [w, u]] as const) {
      const pts: V3[] = [];
      for (let j = 0; j <= 24; j++) {
        const t = -r + (2 * r * j) / 24, x = a[0] * s + b[0] * t, y = a[1] * s + b[1] * t;
        pts.push([x, y, f(x, y)]);
      }
      out.push({ k: 'path3', pts, role, opacity: 0.8 });
    }
  }
  return out;
}

// ═════════════ linalg.det-product ═════════════
/** A map with a given determinant, drawn by what it does to the unit square. */
function mapWithDet(r: import('../kit.ts').Rng, d: number): Mx {
  const s = r.pick([0, 0.5, 1]);
  return r.pick([0, 1]) === 0 ? [[d, s], [0, 1]] : [[1, 0], [s, d]];
}
const detPanels = defineProbe<{ a: number; b: number; A: Mx; B: Mx }, number>({
  id: 'linalg.det-product/signed-area', concept: 'linalg.det-product', pattern: 'set-value', prompt: 'Signed area after B, then A?', difficulty: 2,
  generate: (r) => { const a = r.pick([-3, -2, 2, 3]), b = r.pick([-3, -2, 2, 3]); return { a, b, A: mapWithDet(r, a), B: mapWithDet(r, b) }; },
  scene: ({ a, b, A, B }) => scene2([-2.5, -4.2, 14.5, 4.6],
    ...panelGrid([1.5, 0], 3.5), ...panelGrid([10.5, 0], 3.5),
    unitSq([1.5, 0]), ...square(B, [1.5, 0]), txt([1.5, 3.9], `B: det = ${fx(b)}`),
    unitSq([10.5, 0]), ...square(A, [10.5, 0]), txt([10.5, 3.9], `A: det = ${fx(a)}`),
    txt([6, 0.4], 'B, then A', 'accent', 20), arr([5, -0.3], [7, -0.3], 'accent')),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, display: 'slider', start: 0 }),
  truth: ({ A, B }) => Math.round(det(mul(A, B))),
  reveal: ({ a, b }) => [txt([6, -2.4], `${fx(b)} × ${fx(a)} = ${fx(a * b)}`, 'truth', 22)],
  hints: ({ a, b }) => [
    [ring([1.5, 0.6], 2), ring([10.5, 0.6], 2)],
    [note([6, 1.6], a * b > 0 ? (a < 0 ? 'two flips: +' : 'no flip: +') : 'one flip: −')],
    [note([6, -1.2], `|area| > ${Math.max(Math.abs(a), Math.abs(b))}`)],
    [note([6, -2.4], `${fx(b)} × ${fx(a)}`)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => p === a + b, hint: () => [note([6, 2.4], 'scales multiply')] },
    { test: (p, { a, b }) => p === -a * b, hint: () => [note([6, 2.4], 'count the flips')] },
  ],
});

const twoMirrors = defineProbe<{ t1: number; t2: number; options: number[]; answer: number }, number>({
  id: 'linalg.det-product/two-mirrors', concept: 'linalg.det-product', pattern: 'pick-picture', prompt: 'Where is F after both mirrors?', difficulty: 2,
  generate: (r) => {
    const [t1, t2] = r.shuffle([0, 30, 45, 60, 90, 120, 135, 150]).slice(0, 2) as [number, number];
    const { options, answer } = shuffled(r, 0, [1, 2, 3]);
    return { t1, t2, options, answer };
  },
  scene: ({ t1, t2 }) => grid(2.8,
    shape(I2, FSH, 'given'),
    lineThru(unit(t1 * DEG), 'accent', 2.7), txt(sc2(unit(t1 * DEG), 2.35), '1st', 'accent'),
    lineThru(unit(t2 * DEG), 'given', 2.7), txt(sc2(unit(t2 * DEG), -2.35), '2nd')),
  widget: ({ t1, t2, options }) => {
    const M1 = mirror(t1 * DEG), M2 = mirror(t2 * DEG);
    const rot = mul(M2, M1), far = (X: Mat) => [M1, M2].every((Y) => Math.max(...X.flatMap((r, a) => r.map((x, b) => Math.abs(x - Y[a]![b]!)))) > 0.2);
    const cands: Mx[] = [rot, M1, M2, [mul(D2(1, -1), rot), mul(D2(-1, 1), rot), mirror((t1 + 45) * DEG), mirror((t2 + 45) * DEG)].find(far)!];
    return { k: 'choice', options: options.map((k) => grid(2.8, shape(I2, FSH, 'fixed', [0, 0], false, 1, true), shape(cands[k]!, FSH, 'accent'))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ t1, t2 }) => [shape(mul(mirror(t2 * DEG), mirror(t1 * DEG)), FSH, 'truth'), txt([0, -2.4], 'det = +1', 'truth')],
  hints: ({ t1 }) => [
    [ring([0.8, 1.1], 1.1)],
    [note([0, -2.0], 'each flip: −1')],
    [note([0, -2.5], '(−1)(−1) = ?')],
    [shape(mirror(t1 * DEG), FSH, 'hint', [0, 0], false)],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 1 || options[p] === 2, hint: () => [note([0, 2.4], 'two flips here')] }],
});

const KINDS = [
  { M: [[1, 1], [0, 1]], d: 1 }, { M: [[1, 0], [1, 1]], d: 1 }, { M: R(90), d: 1 }, { M: R(45), d: 1 },
  { M: [[-1, 0], [0, 1]], d: -1 }, { M: [[0, 1], [1, 0]], d: -1 }, { M: [[2, 0], [0, 1]], d: 2 }, { M: [[1, 0], [0, 2]], d: 2 }, { M: [[-2, 0], [0, 1]], d: -2 },
] as const;
const chainDet = defineProbe<{ ks: number[] }, number>({
  id: 'linalg.det-product/chain', concept: 'linalg.det-product', pattern: 'set-value', prompt: 'What is det of the whole chain?', difficulty: 3,
  generate: (r) => { let ks: number[]; do ks = [r.int(0, 8), r.int(0, 8), r.int(0, 8)]; while (ks.filter((k) => Math.abs(KINDS[k]!.d) === 2).length > 2 || ks.every((k) => KINDS[k]!.d === 1)); return { ks }; },
  scene: ({ ks }) => scene2([-3, -3.6, 15, 3.8],
    ...ks.flatMap((k, j) => [...panelGrid([j * 6, 0], 2.6), unitSq([j * 6, 0]), ...square(KINDS[k]!.M, [j * 6, 0]), txt([j * 6, 3.2], ['1st', '2nd', '3rd'][j]!)]),
    arr([2.6, 0], [3.4, 0], 'accent'), arr([8.6, 0], [9.4, 0], 'accent')),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, display: 'slider', start: 0 }),
  truth: ({ ks }) => Math.round(det(chain(...ks.map((k) => KINDS[k]!.M).reverse()))),
  reveal: ({ ks }) => [txt([6, -3.1], ks.map((k) => `(${fx(KINDS[k]!.d)})`).join(' · ') + ` = ${fx(ks.reduce((s, k) => s * KINDS[k]!.d, 1))}`, 'truth', 22)],
  hints: ({ ks }) => [
    ks.map((_, j) => ring([j * 6 + 0.4, 0.6], 1.6)),
    ks.flatMap((k, j) => (KINDS[k]!.d < 0 ? [note([j * 6, -2.3], 'flipped')] : [])).concat([note([6, -3.1], `flips: ${ks.filter((k) => KINDS[k]!.d < 0).length}`)]),
    ks.flatMap((k, j) => (Math.abs(KINDS[k]!.d) === 2 ? [note([j * 6, -2.8], 'area ×2')] : [note([j * 6, -2.8], 'same area')])),
    ks.map((k, j) => note([j * 6 + 1.6, 2.4], `det ${fx(KINDS[k]!.d)}`)),
  ],
  misconceptions: [{ test: (p, { ks }) => p === ks.reduce((s, k) => s + KINDS[k]!.d, 0), hint: () => [note([6, 3.4], 'multiply, not add')] }],
});

// ═════════════ linalg.outer-product ═════════════
const AVECS: V2[] = [[1, 0], [0, 1], [1, 0.5], [0.5, 1], [-0.5, 1], [1, -0.5]];
const aatx = defineProbe<{ a: V2; x: V2 }, V2>({
  id: 'linalg.outer-product/place-aatx', concept: 'linalg.outer-product', pattern: 'place-point', prompt: 'Where does aaᵀx land?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.pick(AVECS), x: V2 = [r.int(-2, 2), r.int(-2, 2)];
      const s = dot(a, x), t = sc2(a, s);
      if (Math.abs(s) < 0.9 || Math.abs(a[0] * x[1] - a[1] * x[0]) < 0.9 || len2(t) > 4 || near(t, x, 0.8)) continue;
      return { a, x };
    }
  },
  scene: ({ a, x }) => grid(4.5, arr([0, 0], a, 'accent', 'a', 3.5), arr([0, 0], x, 'given', 'x'), txt([-3.2, 4], 'aaᵀx = ?')),
  widget: () => ({ k: 'point', start: [0, -4], snap: 0.25 }),
  truth: ({ a, x }) => ap(outer(a, a), x),
  reveal: ({ a, x }) => [truthPoint(ap(outer(a, a), x), 'aaᵀx'), truthArrow([0, 0], ap(outer(a, a), x)), txt([-3.2, 3.3], `a·x = ${fx(dot(a, x))}`, 'truth')],
  hints: ({ a, x }) => {
    const s = dot(a, x);
    return [
      [ring(a, 0.4)],
      [lineThru(a, 'hint', 6), note(sc2(a, -2.6), 'on a’s line')],
      [seg(sc2(a, s - 0.6), sc2(a, s + 0.6), 'hint', 8)],
      [note([-3.2, 3.3], `a·x = ${fx(s)}`), seg(x, sc2(a, dot(a, x) / dot(a, a)), 'hint', 1.5, true)],
    ];
  },
  misconceptions: [
    { test: (p, { x }) => near(p, x, 0.3), hint: () => [note([-3, -3.5], 'not x: on a’s line')] },
    { test: (p, { a, x }) => near(p, sc2(a, -dot(a, x)), 0.3), hint: () => [note([-3, -3.5], 'sign of a·x')] },
    { test: (p, { a, x }) => Math.abs(dot(a, a) - 1) > 0.1 && near(p, sc2(a, dot(a, x) / dot(a, a)), 0.2), hint: () => [note([-3, -3.5], 'a times (a·x)')] },
  ],
});

const reach = defineProbe<{ a: V2; xs: V2[]; options: number[]; answer: number }, number>({
  id: 'linalg.outer-product/reach', concept: 'linalg.outer-product', pattern: 'pick-picture', prompt: 'Which set can aaᵀ reach?', difficulty: 2,
  generate: (r) => {
    const a = r.pick<V2>([[1, 1], [1, -1], [1, 2], [2, 1], [-1, 2], [2, -1]]);
    const xs: V2[] = Array.from({ length: 6 }, () => [r.int(-2, 2) + 0.3, r.int(-2, 2) - 0.2] as V2);
    const { options, answer } = shuffled(r, 0, [1, 2, 3]);
    return { a, xs, options, answer };
  },
  scene: ({ a, xs }) => grid(3.2, arr([0, 0], dir2(a), 'accent', 'a', 3.5), { k: 'dots', pts: xs, role: 'given', size: 5 }, txt([-1.8, 2.8], 'inputs x')),
  widget: ({ a, options }) => {
    const u = dir2(a), big: V2[] = [[-3, -3], [3, -3], [3, 3], [-3, 3]];
    const cand: El2[][] = [
      [lineThru(u, 'accent', 5, [0, 0], false, 4)],
      [lineThru(perp(u), 'accent', 5, [0, 0], false, 4)],
      [{ k: 'polyline', pts: big, closed: true, fill: true, role: 'accent' }],
      [seg([0, 0], sc2(u, 5), 'accent', 4)],
    ];
    return { k: 'choice', options: options.map((k) => grid(3.2, ...cand[k]!, arr([0, 0], u, 'given', 'a'))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ a }) => [lineThru(a, 'truth', 5, [0, 0], false, 4), txt([-1.8, -2.8], '(a·x) a', 'truth')],
  hints: ({ a, xs }) => {
    const u = dir2(a), im = xs.map((x) => sc2(u, dot(u, x)));
    return [
      [ring(dir2(a), 0.4)],
      [note([-1.8, -2.8], 'a × number')],
      [{ k: 'dots', pts: im.slice(0, 2), role: 'hint', size: 6 }, seg(xs[0]!, im[0]!, 'hint', 1.5, true), seg(xs[1]!, im[1]!, 'hint', 1.5, true)],
      [{ k: 'dots', pts: im, role: 'hint', size: 6 }, note([1.8, -2.8], 'both ways')],
    ];
  },
  misconceptions: [{ test: (p, { options }) => options[p] === 3, hint: () => [note([1.6, 2.8], 'a·x can be < 0')] }],
});

const zeroX = defineProbe<{ ta: number }, number>({
  id: 'linalg.outer-product/zero-x', concept: 'linalg.outer-product', pattern: 'set-angle', prompt: 'Turn x until aaᵀx is zero.', difficulty: 2,
  generate: (r) => ({ ta: r.pick([0, 15, 30, 45, 60, 120, 135, 150, 200, 225, 300]) * DEG }),
  scene: ({ ta }) => grid(3, arr([0, 0], sc2(unit(ta), 1.6), 'accent', 'a', 3.5), circ([0, 0], 2, 'fixed', true)),
  widget: ({ ta }) => ({ k: 'angle', center: [0, 0], start: ta + 0.35, radius: 2 }),
  truth: ({ ta }) => wrap(ta + PI / 2),
  judge: (p, { ta }) => { const e = lineDiff(p, ta + PI / 2); return { ok: e <= 8 * DEG, err: e }; },
  reveal: ({ ta }) => [lineThru(unit(ta + PI / 2), 'truth', 2.6, [0, 0], false, 3), rightMark([0, 0], unit(ta), 0.35, 'truth'), txt([-1.8, -2.6], 'a·x = 0', 'truth')],
  hints: ({ ta }) => [
    [ring(sc2(unit(ta), 1.6), 0.4)],
    [note([-1.6, 2.6], 'need a·x = 0')],
    [wedge(ta + PI / 2 - 0.4, ta + PI / 2 + 0.4, 2.2), wedge(ta - PI / 2 - 0.4, ta - PI / 2 + 0.4, 2.2)],
    [rightMark([0, 0], unit(ta), 0.4)],
  ],
  misconceptions: [{ test: (p, { ta }) => lineDiff(p, ta) < 20 * DEG, hint: () => [note([-1.6, -2.6], 'along a: biggest')] }],
});

// ═════════════ linalg.projection-matrix ═════════════
const perpPart = defineProbe<{ tw: number; x: V2 }, V2>({
  id: 'linalg.projection-matrix/perp-part', concept: 'linalg.projection-matrix', pattern: 'place-point', prompt: 'Where does (I − ωωᵀ)x land?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const tw = r.pick([0, 30, 45, 60, 90, 120, 135, 150]) * DEG, x: V2 = [r.int(-3, 3), r.int(-3, 3)], w = unit(tw);
      if (Math.abs(dot(w, x)) < 0.6 || Math.abs(dot(perp(w), x)) < 0.8) continue;
      return { tw, x };
    }
  },
  scene: ({ tw, x }) => grid(4, lineThru(unit(tw), 'fixed', 6), arr([0, 0], unit(tw), 'accent', 'ω', 3.5), arr([0, 0], x, 'given', 'x')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  tolerance: 0.2,
  truth: ({ tw, x }) => { const w = unit(tw); return ap([[1 - w[0] * w[0], -w[0] * w[1]], [-w[0] * w[1], 1 - w[1] * w[1]]], x); },
  reveal: ({ tw, x }) => { const w = unit(tw), t = sub2(x, sc2(w, dot(w, x))); return [truthArrow([0, 0], t, 'x⊥'), seg(x, t, 'truth', 1.5, true)]; },
  hints: ({ tw, x }) => {
    const w = unit(tw), p = perp(w), t = sub2(x, sc2(w, dot(w, x)));
    return [
      [ring(w, 0.4)],
      [lineThru(p, 'hint', 6), note(sc2(p, 3.3), 'lands here')],
      [seg(sub2(t, sc2(p, 0.6)), add2(t, sc2(p, 0.6)), 'hint', 8)],
      [arr([0, 0], sc2(w, dot(w, x)), 'hint', 'ωωᵀx'), note(sc2(w, -2.8), 'x minus this')],
    ];
  },
  misconceptions: [
    { test: (p, { tw, x }) => near(p, sc2(unit(tw), dot(unit(tw), x)), 0.3), hint: () => [note([-2.4, -3.5], 'that is ωωᵀx')] },
    { test: (p, { x }) => near(p, x, 0.3), hint: () => [note([-2.4, -3.5], 'drop the ω part')] },
  ],
});

const projTwice = defineProbe<{ tilt: number; x: V3 }, V3>({
  id: 'linalg.projection-matrix/project-twice', concept: 'linalg.projection-matrix', pattern: 'place-point', prompt: 'Project Px again: where does it land?', difficulty: 1,
  generate: (r) => ({ tilt: r.pick([0, 20, -20, 30]) * DEG, x: [r.pick([-1, -0.5, 0.5, 1]), r.pick([-1, -0.5, 0.5, 1]), r.pick([1, 1.4])] }),
  scene: ({ tilt, x }) => {
    const w: V3 = [0, -Math.sin(tilt), Math.cos(tilt)], Px = add3(x, sc3(w, -dot(w, x)));
    return scene3([
      { k: 'plane3', point: O3, normal: w, size: 3.4, role: 'fixed' },
      arr3(O3, w, 'accent', 'ω'),
      { k: 'point3', at: x, role: 'given', label: 'x' }, { k: 'segment3', a: x, b: Px, role: 'given', dash: true },
      { k: 'point3', at: Px, role: 'accent', label: 'Px' },
    ], { distance: 5.6, target: [0, 0, 0.4] });
  },
  widget: ({ x }) => ({ k: 'point3', start: x }),
  tolerance: 0.2,
  truth: ({ tilt, x }) => { const w: V3 = [0, -Math.sin(tilt), Math.cos(tilt)]; return add3(x, sc3(w, -dot(w, x))); },
  reveal: ({ tilt, x }) => { const w: V3 = [0, -Math.sin(tilt), Math.cos(tilt)]; return [{ k: 'point3', at: add3(x, sc3(w, -dot(w, x))), role: 'truth', size: 0.11, label: 'P²x = Px' }]; },
  hints: ({ tilt, x }) => {
    const w: V3 = [0, -Math.sin(tilt), Math.cos(tilt)], Px = add3(x, sc3(w, -dot(w, x)));
    return [[ring3(Px, 0.22)], [note3(add3(Px, [0, 0, -0.45]), 'already on plane')], [{ k: 'segment3', a: x, b: Px, role: 'hint' }], [nudge3(add3(Px, sc3(w, 0.8)), add3(Px, sc3(w, 0.15)), 'drop = 0')]];
  },
  misconceptions: [
    { test: (p, { x }) => Math.hypot(p[0] - x[0], p[1] - x[1], p[2] - x[2]) < 0.25, hint: ({ x }) => [note3(add3(x, [0, 0, 0.4]), 'P never lifts')] },
    { test: (p, { tilt, x }) => { const w: V3 = [0, -Math.sin(tilt), Math.cos(tilt)], q = add3(x, sc3(w, -2 * dot(w, x))); return Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]) < 0.25; }, hint: () => [note3([0, 0, 1.6], 'no second drop')] },
  ],
});

const W3S: V3[] = [[0, 0, 1], [1, 0, 0], [0, 1, 0], v3(normalize([1, 1, 0])), v3(normalize([1, 0, 1])), v3(normalize([0, 1, 1])), v3(normalize([1, -1, 1]))];
const projKernel = defineProbe<{ w: V3; options: number[]; answer: number }, number>({
  id: 'linalg.projection-matrix/kernel', concept: 'linalg.projection-matrix', pattern: 'pick-picture', prompt: 'Which vectors does ωωᵀ send to 0?', difficulty: 2,
  generate: (r) => { const { options, answer } = shuffled(r, 0, [1, 2, 3]); return { w: r.pick(W3S), options, answer }; },
  scene: ({ w }) => scene3([{ k: 'floor', size: 3, step: 0.5 }, arr3(O3, sc3(w, 1.3), 'accent', 'ω'), t3([0, 0, 2.1], 'ωωᵀx = 0 ?')], { distance: 6, target: [0, 0, 0.3] }),
  widget: ({ w, options }) => {
    const side = v3(normalize(cross(w, Math.abs(w[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0])));
    const cand: El3[][] = [
      [{ k: 'plane3', point: O3, normal: w, size: 2.6, role: 'accent', opacity: 0.35 }],
      [{ k: 'axis3', point: O3, dir: w, length: 3.2, role: 'accent' }],
      [{ k: 'plane3', point: O3, normal: side, size: 2.6, role: 'accent', opacity: 0.35 }],
      [{ k: 'point3', at: O3, role: 'accent', size: 0.12 }],
    ];
    return { k: 'choice', options: options.map((k) => scene3([arr3(O3, sc3(w, 1.2), 'given'), ...cand[k]!], { distance: 5.2, target: [0, 0, 0.2] })) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ w }) => [{ k: 'plane3', point: O3, normal: w, size: 2.6, role: 'truth', opacity: 0.3 }, t3([0, 0, -0.5], 'plane ⟂ ω', 'truth')],
  hints: ({ w }) => {
    const a = v3(normalize(cross(w, Math.abs(w[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]))), b = v3(cross(w, a));
    return [[ring3(sc3(w, 1.3), 0.2)], [note3(sc3(w, 1.7), 'need ω·x = 0')], [arr3(O3, sc3(a, 1.2), 'hint', 'ω·x = 0')], [arr3(O3, sc3(a, 1.2), 'hint'), arr3(O3, sc3(b, 1.2), 'hint'), arr3(O3, sc3(add3(a, b), 0.9), 'hint')]];
  },
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: ({ w }) => [note3(sc3(w, -1), 'ω itself survives')] }],
});

// ═════════════ linalg.rank-nullity ═════════════
const squashNull = defineProbe<{ rk: number; yaw: number }, number>({
  id: 'linalg.rank-nullity/squash', concept: 'linalg.rank-nullity', pattern: 'count', prompt: 'How many dimensions get crushed to 0?', difficulty: 1,
  generate: (r) => ({ rk: r.pick([1, 2, 2, 3]), yaw: r.pick([20, 35, -25, -40]) }),
  scene: ({ rk, yaw }) => {
    const g = (p: V3) => [[Math.cos(yaw * DEG), -Math.sin(yaw * DEG), 0, p[0]], [Math.sin(yaw * DEG), Math.cos(yaw * DEG), 0, p[1]], [0, 0, 1, p[2]], [0, 0, 0, 1]];
    const half: V3 = rk === 3 ? [0.75, 0.4, 0.3] : rk === 2 ? [0.8, 0.55, 0.01] : [0.95, 0.025, 0.025];
    return scene3([
      { k: 'floor', size: 6, step: 0.5 },
      { k: 'box3', g: [[1, 0, 0, 0], [0, 1, 0, -1.6], [0, 0, 1, 0.5], [0, 0, 0, 1]], half: [0.5, 0.5, 0.5], role: 'fixed', opacity: 0.35 },
      t3([0, -1.6, 1.35], '3D space'),
      arr3([0, -0.7, 0.5], [0, 0.4, 0.5], 'accent', 'map'),
      { k: 'box3', g: g([0, 1.6, 0.6]), half, role: 'given', opacity: 0.55 },
      t3([0, 1.6, 1.45], 'image'),
    ], { distance: 7.5, target: [0, 0, 0.5], yaw: 0.1, pitch: 0.35 });
  },
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: ({ rk }) => 3 - rk,
  reveal: ({ rk }) => [t3([0, 0, -0.4], `3 − ${rk} = ${3 - rk}`, 'truth'), { k: 'point3', at: [0, 1.6, 0.6], role: 'truth', size: 0.06 }],
  hints: ({ rk }) => [
    [ring3([0, 1.6, 0.6], 0.6)],
    [note3([0, 0, 1.9], 'lost = 3 − kept')],
    [note3([0, 1.6, -0.2], rk === 3 ? 'still solid?' : rk === 2 ? 'flat sheet?' : 'thin rod?')],
    [note3([0, 1.6, 1.8], `image: ${rk}D`)],
  ],
  misconceptions: [{ test: (p, { rk }) => p === rk, hint: () => [note3([0, 0, 2.2], 'that survives')] }],
});

const slots = (x: number, k: number, filled: number, role: Role, fillRole: Role): El2[] =>
  Array.from({ length: k }, (_, i): El2 => ({ k: 'polyline', pts: [[x - 0.4, 3.2 - i * 0.9], [x + 0.4, 3.2 - i * 0.9], [x + 0.4, 2.5 - i * 0.9], [x - 0.4, 2.5 - i * 0.9]], closed: true, fill: i < filled, role: i < filled ? fillRole : role, width: 2 }));
const SUP = ['⁰', '¹', '²', '³', '⁴', '⁵', '⁶', '⁷', '⁸', '⁹'];
const fromN = defineProbe<{ nn: number; m: number; rk: number }, number>({
  id: 'linalg.rank-nullity/from-n', concept: 'linalg.rank-nullity', pattern: 'count', prompt: 'How many dimensions are sent to 0?', difficulty: 2,
  generate: (r) => { const nn = r.int(3, 7), rk = r.int(1, nn - 1); let m = r.int(rk, 7); if (m === nn) m = m > rk ? m - 1 : Math.min(7, m + 1); return { nn, m, rk }; },
  scene: ({ nn, m, rk }) => scene2([-3, -4.2, 9, 4.6],
    ...slots(0, nn, 0, 'given', 'given'), txt([0, 4.1], `ℝ${SUP[nn]}`, 'given', 22),
    ...slots(6, m, 0, 'fixed', 'fixed'), txt([6, 4.1], `ℝ${SUP[m]}`, 'given', 22),
    arr([1.2, 2.8], [4.8, 2.8], 'accent'), txt([3, 3.4], `rank ${rk}`, 'accent', 20)),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ nn, rk }) => nn - rk,
  reveal: ({ nn, rk }) => [...slots(0, nn, rk, 'truth', 'given').slice(rk), txt([3, -3.6], `${nn} − ${rk} = ${nn - rk}`, 'truth', 22)],
  hints: ({ nn, rk }) => [
    [ring([0, 2.85 - ((nn - 1) * 0.9) / 2], 0.6 + nn * 0.45)],
    [note([3, -2.6], 'kept + lost = in')],
    [note([3, -3.4], `fewer than ${nn}`)],
    slots(0, nn, rk, 'fixed', 'hint').slice(0, rk).concat([note([-1.9, 2.85], 'kept')]),
  ],
  misconceptions: [
    { test: (p, { m, rk }) => p === m - rk && m !== rk, hint: () => [note([6, -2.6], 'count inputs')] },
    { test: (p, { rk }) => p === rk, hint: () => [note([3, -1.8], 'rank survives')] },
  ],
});

const nullSketch = defineProbe<{ nn: number }, number[]>({
  id: 'linalg.rank-nullity/sketch', concept: 'linalg.rank-nullity', pattern: 'sketch-curve', prompt: 'Sketch nullity against rank.', difficulty: 2,
  generate: (r) => ({ nn: r.pick([4, 5, 6]) }),
  scene: ({ nn }) => scene2([-1.6, -1.4, nn + 1.4, nn + 1.2],
    { k: 'grid', step: 1, role: 'fixed' },
    txt([nn + 0.6, -0.8], 'rank'), txt([-0.2, nn + 0.75], 'nullity'),
    ...Array.from({ length: nn + 1 }, (_, k) => txt([k, -0.45], String(k), 'fixed', 14)),
    ...Array.from({ length: nn }, (_, k) => txt([-0.45, k + 1], String(k + 1), 'fixed', 14)),
    txt([nn / 2 + 0.6, nn + 0.75], `maps out of ℝ${SUP[nn]}`, 'accent')),
  widget: ({ nn }) => ({ k: 'sketch', from: 0, to: nn, samples: nn * 4 + 1, yMin: 0, yMax: nn }),
  truth: ({ nn }) => Array.from({ length: nn * 4 + 1 }, (_, i) => nn - i / 4),
  reveal: ({ nn }) => [seg([0, nn], [nn, 0], 'truth', 3), txt([nn / 2 + 0.9, nn / 2 + 0.6], `rank + nullity = ${nn}`, 'truth')],
  hints: ({ nn }) => [
    [ring([0, 0], 0.5), note([1.4, 0.5], 'rank 0?')],
    [nudge([nn / 2 - 1, nn / 2 + 1.5], [nn / 2 + 1, nn / 2 - 0.5], 'rank ↑, nullity ↓')],
    [mark([0, nn], `rank 0`), mark([nn, 0], `rank ${nn}`)],
    [mark([2, nn - 2], `${2} + ${nn - 2}`)],
  ],
  misconceptions: [{ test: (p, { nn }) => p[p.length - 1]! > p[0]! - nn / 2, hint: ({ nn }) => [note([nn / 2, nn - 0.4], 'it must fall')] }],
});

// ═════════════ linalg.similarity ═════════════
const turnedStretch = defineProbe<{ th: number; k: number; v: V2 }, V2>({
  id: 'linalg.similarity/turned-stretch', concept: 'linalg.similarity', pattern: 'place-point', prompt: 'Where does PAP⁻¹ send v?', difficulty: 3,
  generate: (r) => ({ th: r.pick([30, 45, 60, 120, 135, 150]), k: r.pick([2, 3]), v: r.pick<V2>([[1, 0], [0, 1]]) }),
  scene: ({ th, k, v }) => grid(3.5,
    { k: 'frame', pose: { t: th * DEG, x: 0, y: 0 }, len: 1.2, role: 'fixed', dash: true },
    lineThru(unit(th * DEG), 'fixed', 5),
    dot2(v, 'given', 'v', 8),
    txt([-2.1, 3.1], `A: x × ${k}`), txt([-2.1, 2.5], `P: turn ${th}°`),
    txt(sc2(unit(th * DEG), 1.6), 'u', 'fixed')),
  widget: () => ({ k: 'point', start: [-2.5, -2.5], snap: 0.1 }),
  tolerance: 0.2,
  truth: ({ th, k, v }) => ap(chain(R(th), D2(k, 1), R(-th)), v),
  reveal: ({ th, k, v }) => [truthPoint(ap(chain(R(th), D2(k, 1), R(-th)), v), 'PAP⁻¹'), ell(chain(R(th), D2(k, 1), R(-th)), 'truth', [0, 0], 1, true)],
  hints: ({ th, k, v }) => {
    const u = unit(th * DEG), a = dot(u, v);
    return [
      [ring(sc2(u, 1.2), 0.4)],
      [nudge(v, add2(v, sc2(u, Math.sign(a) * 0.9)), `× ${k} along u`)],
      [ell(chain(R(th), D2(k, 1), R(-th)), 'hint', [0, 0], 1, true), circ([0, 0], 1, 'hint', true)],
      [arr([0, 0], sc2(u, a), 'hint', 'u part'), arr(sc2(u, a), v, 'hint', 'stays')],
    ];
  },
  misconceptions: [
    { test: (p, { k, v }) => near(p, ap(D2(k, 1), v), 0.25), hint: () => [note([-2, -3], 'stretch along u')] },
    { test: (p, { th, k, v }) => near(p, ap(chain(R(-th), D2(k, 1), R(th)), v), 0.25), hint: () => [note([-2, -3], 'turn other way')] },
  ],
});

const simOrder = defineProbe<{ th: number; k: number; shown: number[] }, number[]>({
  id: 'linalg.similarity/order', concept: 'linalg.similarity', pattern: 'order-steps', prompt: 'Order the product, left to right.', difficulty: 2,
  generate: (r) => ({ th: r.pick([30, 45, 60, 120, 135]), k: r.pick([2, 3]), shown: scramble(r, 3) }),
  scene: ({ th, k }) => scene2([-4.4, -3, 8.4, 3.4],
    ...panelGrid([0, 0], 2.6),
    circ([0, 0], 1, 'fixed', true), ell(chain(R(th), D2(k, 1), R(-th)), 'accent'),
    lineThru(unit(th * DEG), 'fixed', 2.6), txt(sc2(unit(th * DEG), 2.2), 'u', 'fixed'),
    txt([0, 3], `goal: × ${k} along u`, 'accent'),
    txt([5.4, 2], `P: turn ${th}°`), txt([5.4, 0.8], `A: x × ${k}`), txt([5.4, -0.4], `P⁻¹: turn −${th}°`)),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((j) => ['P', 'A', 'P⁻¹'][j]!) }),
  truth: ({ shown }) => orderTruth(shown),
  reveal: () => [txt([5.4, -2], 'P · A · P⁻¹', 'truth', 26)],
  hints: ({ th }) => [
    [ring([0, 0], 2.2)],
    [note([5.4, -1.6], 'rightmost acts first')],
    [note([5.4, -2.4], 'first: u → x')],
    [arr([0, 0], unit(th * DEG), 'hint'), arr([0, 0], [1, 0], 'hint', 'P⁻¹u')],
  ],
  misconceptions: [{ test: (p, { shown }) => p.map((j) => shown[j]).join() === '2,1,0', hint: () => [note([5.4, -2.8], 'right acts first')] }],
});

const simPick = defineProbe<{ th: number; k: number; options: number[]; answer: number }, number>({
  id: 'linalg.similarity/same-action', concept: 'linalg.similarity', pattern: 'pick-picture', prompt: 'Which picture shows PAP⁻¹?', difficulty: 2,
  generate: (r) => { const { options, answer } = shuffled(r, 0, [1, 2, 3]); return { th: r.pick([30, 45, 60, 120, 135, 150]), k: r.pick([2, 2.5]), options, answer }; },
  scene: ({ th, k }) => grid(3,
    circ([0, 0], 1, 'fixed', true), ell(D2(k, 1), 'given', [0, 0], 1, false, 'A'),
    { k: 'frame', pose: { t: th * DEG, x: 0, y: 0 }, len: 1.3, role: 'fixed', dash: true }, ...turnMark([0, 0], 1.7, 0, th * DEG, 'accent', `P: ${th}°`)),
  widget: ({ th, k, options }) => {
    const cand: Mx[] = [chain(R(th), D2(k, 1), R(-th)), chain(R(-th), D2(k, 1), R(th)), D2(k, 1), chain(R(th), D2(k * 1.5, 1.5), R(-th))];
    return { k: 'choice', options: options.map((j) => grid(3, circ([0, 0], 1, 'fixed', true), ell(cand[j]!, 'accent'))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ th, k }) => [ell(chain(R(th), D2(k, 1), R(-th)), 'truth'), txt([0, -2.6], 'A, turned by P', 'truth')],
  hints: ({ th, k }) => [
    [ring([k, 0], 0.4)],
    [note([0, -2.2], 'same shape, turned')],
    [lineThru(unit(th * DEG), 'hint', 3)],
    [arr([k, 0], ap(R(th), [k, 0]), 'hint', 'P')],
  ],
  misconceptions: [
    { test: (p, { options }) => options[p] === 2, hint: () => [note([0, 2.6], 'axes turn with P')] },
    { test: (p, { options }) => options[p] === 3, hint: () => [note([0, 2.6], 'same stretch sizes')] },
  ],
});

// ═════════════ linalg.exp-similarity ═════════════
const turnAbout = (th: number, c: V2, p: V2) => apply2(chain(se2(0, c[0], c[1]), se2(th * DEG, 0, 0), se2(0, -c[0], -c[1])), p);
const shiftedTurn = defineProbe<{ th: number; c: V2; p: V2 }, V2>({
  id: 'linalg.exp-similarity/shifted-turn', concept: 'linalg.exp-similarity', pattern: 'place-point', prompt: 'Where does e^(PAP⁻¹) send v?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const th = r.pick([90, -90, 180]), c: V2 = [r.int(-2, 2), r.int(-2, 2)], p: V2 = [c[0] + r.int(-2, 2), c[1] + r.int(-2, 2)];
      const q = turnAbout(th, c, p);
      if (len2(c) < 1 || near(p, c, 0.9) || Math.max(...q.map(Math.abs), ...p.map(Math.abs)) > 4 || near(q, ap(R(th), p), 0.9)) continue;
      return { th, c, p };
    }
  },
  scene: ({ th, c, p }) => grid(4.5,
    ...turnMark([0, 0], 0.7, 0, th * DEG, 'fixed', `e^A: ${th}°`),
    arr([0, 0], c, 'accent', 'P: 0 → c'), dot2(c, 'accent', undefined, 5),
    dot2(p, 'given', 'v', 8)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ th, c, p }) => turnAbout(th, c, p),
  reveal: ({ th, c, p }) => [truthPoint(turnAbout(th, c, p)), ...turnMark(c, len2(sub2(p, c)), ang(sub2(p, c)), ang(sub2(p, c)) + th * DEG, 'truth')],
  hints: ({ th, c, p }) => [
    [ring(c, 0.45)],
    [note(add2(c, [0, -0.7]), 'turn about c'), ...turnMark(c, len2(sub2(p, c)), ang(sub2(p, c)), ang(sub2(p, c)) + Math.sign(th) * 0.5, 'hint')],
    [circ(c, len2(sub2(p, c)), 'hint', true)],
    [arr(c, p, 'hint', 'p − c')],
  ],
  misconceptions: [
    { test: (q, { th, p }) => near(q, ap(R(th), p), 0.3), hint: ({ c }) => [note(add2(c, [0, 0.7]), 'centre moved to c')] },
    { test: (q, { th, c, p }) => th !== 180 && near(q, turnAbout(-th, c, p), 0.3), hint: ({ c }) => [note(add2(c, [0, 0.7]), 'turn direction')] },
  ],
});

const CUBE = ['P A³ P⁻¹', 'P³ A³ P⁻³', 'A³', '3 PAP⁻¹'];
const cubePick = defineProbe<{ options: number[]; answer: number }, number>({
  id: 'linalg.exp-similarity/cube', concept: 'linalg.exp-similarity', pattern: 'pick-picture', prompt: 'Which equals (PAP⁻¹)³?', difficulty: 2,
  generate: (r) => shuffled(r, 0, [1, 2, 3]),
  scene: () => {
    const tiles = ['P', 'A', 'P⁻¹', 'P', 'A', 'P⁻¹', 'P', 'A', 'P⁻¹'];
    return scene2([-0.6, -2.2, 9.6, 3],
      txt([4.5, 2.3], '(PAP⁻¹)³', 'given', 26),
      ...tiles.flatMap((t, i): El2[] => [{ k: 'polyline', pts: [[i + 0.08, 0], [i + 0.92, 0], [i + 0.92, 0.9], [i + 0.08, 0.9]], closed: true, role: 'fixed', width: 1.5 }, txt([i + 0.5, 0.45], t)]));
  },
  widget: ({ options }) => ({ k: 'choice', options: options.map((j) => scene2([-2, -1, 2, 1], txt([0, 0], CUBE[j]!, 'accent', 24))) }),
  truth: ({ answer }) => answer,
  reveal: () => [txt([4.5, -1.5], '= P A³ P⁻¹', 'truth', 24)],
  hints: () => [
    [ring([3, 0.45], 0.75), ring([6, 0.45], 0.75)],
    [note([4.5, -0.6], 'P⁻¹P = I')],
    [seg([2.1, 0], [3.9, 0.9], 'hint', 3), seg([2.1, 0.9], [3.9, 0], 'hint', 3)],
    [seg([5.1, 0], [6.9, 0.9], 'hint', 3), seg([5.1, 0.9], [6.9, 0], 'hint', 3), note([4.5, -1.5], 'A A A left')],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: () => [note([4.5, -1.5], 'inner P’s cancel')] }],
});

const EXPSTEPS = ['P⁻¹: c → 0', 'e^A: turn', 'P: 0 → c'];
const expOrder = defineProbe<{ th: number; c: V2; shown: number[] }, number[]>({
  id: 'linalg.exp-similarity/order', concept: 'linalg.exp-similarity', pattern: 'order-steps', prompt: 'Order the steps as they act.', difficulty: 2,
  generate: (r) => ({ th: r.pick([90, -90, 60, -60]), c: r.pick<V2>([[2, 1], [-2, 1], [2, -1], [1, 2], [-1, -2]]), shown: scramble(r, 3) }),
  scene: ({ th, c }) => grid(3.5,
    ...turnMark([0, 0], 0.6, 0, th * DEG, 'fixed', 'e^A'),
    dot2(c, 'accent', 'c', 7), ...turnMark(c, 1.2, 0, th * DEG, 'accent', 'goal'),
    txt([-1.5, -3], 'e^(PAP⁻¹)', 'accent', 22)),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((j) => EXPSTEPS[j]!) }),
  truth: ({ shown }) => orderTruth(shown),
  reveal: () => [txt([1.5, -3], 'P e^A P⁻¹', 'truth', 22)],
  hints: ({ c }) => [
    [ring(c, 0.5)],
    [note([0, 0.9], 'e^A turns about 0')],
    [note(add2(c, [0, 0.8]), 'c to 0 first')],
    [arr(c, [0, 0], 'hint', 'first')],
  ],
  misconceptions: [{ test: (p, { shown }) => p.map((j) => shown[j]).join() === '2,1,0', hint: () => [note([-1.5, 3], 'P⁻¹ acts first')] }],
});

// ═════════════ linalg.affine-maps ═════════════
const LINS = [{ M: R(90), t: 'turn 90°' }, { M: R(-90), t: 'turn −90°' }, { M: R(180), t: 'turn 180°' }, { M: D2(1, -1), t: 'flip y' }, { M: D2(-1, 1), t: 'flip x' }];
const turnShift = defineProbe<{ li: number; b: V2; p: V2 }, V2>({
  id: 'linalg.affine-maps/turn-shift', concept: 'linalg.affine-maps', pattern: 'place-point', prompt: 'Where does p land under Ax + b?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const li = r.int(0, 4), b: V2 = [r.int(-3, 3), r.int(-3, 3)], p: V2 = [r.int(-2, 2), r.int(-2, 2)];
      const M = LINS[li]!.M, q = add2(ap(M, p), b);
      if (len2(b) < 1 || len2(p) < 1 || Math.max(Math.abs(q[0]), Math.abs(q[1])) > 4.5 || near(q, ap(M, add2(p, b)), 0.5) || near(q, add2(p, b), 0.5)) continue;
      return { li, b, p };
    }
  },
  scene: ({ li, b, p }) => grid(5, dot2(p, 'given', 'p', 8), arr([0, 0], b, 'accent', 'b'), txt([-3, 4.4], `A: ${LINS[li]!.t}`)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ li, b, p }) => add2(ap(LINS[li]!.M, p), b),
  reveal: ({ li, b, p }) => [truthPoint(add2(ap(LINS[li]!.M, p), b), 'Ap + b'), arr(ap(LINS[li]!.M, p), add2(ap(LINS[li]!.M, p), b), 'truth', undefined, 2)],
  hints: ({ li, b, p }) => {
    const q = add2(ap(LINS[li]!.M, p), b);
    return [
      [ring(p, 0.45)],
      [note([-3, 3.7], 'A first, then + b')],
      (() => { const c: V2 = [Math.max(-3.5, Math.min(3.5, q[0] + 0.5)), Math.max(-3.5, Math.min(3.5, q[1] - 0.5))]; return [{ k: 'polyline' as const, pts: [[c[0] - 1.3, c[1] - 1.3], [c[0] + 1.3, c[1] - 1.3], [c[0] + 1.3, c[1] + 1.3], [c[0] - 1.3, c[1] + 1.3]] as V2[], closed: true, role: 'hint' as const, width: 2 }]; })(),
      [mark(ap(LINS[li]!.M, p), 'Ap'), nudge(ap(LINS[li]!.M, p), add2(ap(LINS[li]!.M, p), sc2(b, 0.5)), '+ b')],
    ];
  },
  misconceptions: [
    { test: (q, { li, b, p }) => near(q, ap(LINS[li]!.M, add2(p, b)), 0.3), hint: () => [note([-3, 3.0], 'turn, then shift')] },
    { test: (q, { li, p }) => near(q, ap(LINS[li]!.M, p), 0.3), hint: () => [note([-3, 3.0], 'add b too')] },
    { test: (q, { b, p }) => near(q, add2(p, b), 0.3), hint: () => [note([-3, 3.0], 'apply A too')] },
  ],
});

const LSH: V2[] = [[0, 0], [2, 0], [2, 0.6], [0.6, 0.6], [0.6, 1.4], [0, 1.4]];
const AFFS: Mx[] = [R(90), R(-90), R(180), [[1, 1], [0, 1]], D2(-1, 1), [[0, 1], [1, 0]]];
const originMoves = defineProbe<{ ai: number; b: V2 }, V2>({
  id: 'linalg.affine-maps/origin', concept: 'linalg.affine-maps', pattern: 'place-point', prompt: 'Where does the origin land?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const ai = r.int(0, 5), b: V2 = [r.int(-3, 3), r.int(-3, 3)];
      const pts = img(AFFS[ai]!, LSH, b);
      if (len2(b) < 1.5 || pts.some((q) => Math.abs(q[0]) > 4.6 || Math.abs(q[1]) > 4.6)) continue;
      return { ai, b };
    }
  },
  scene: ({ ai, b }) => grid(5, shape(I2, LSH, 'given'), txt([1.2, -0.6], 'L'), shape(AFFS[ai]!, LSH, 'accent', b)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ b }) => b,
  reveal: ({ b }) => [truthPoint(b, 'b'), truthArrow([0, 0], b)],
  hints: ({ ai, b }) => [
    [ring([0, 0], 0.4)],
    [note([-3, 4.3], 'match the corner')],
    [ring(b, 1.6)],
    [shape(AFFS[ai]!, LSH, 'hint', [0, 0], false), note([-3, 3.6], 'A·L, then shift')],
  ],
  misconceptions: [{ test: (q) => near(q, [0, 0], 0.3), hint: () => [note([-3, -4.3], 'b moves the origin')] }],
});

const midpoint = defineProbe<{ p: V2; q: V2; M: Mx; b: V2; options: number[]; answer: number }, number>({
  id: 'linalg.affine-maps/midpoint', concept: 'linalg.affine-maps', pattern: 'pick-picture', prompt: 'Where does the midpoint go?', difficulty: 2,
  generate: (r) => {
    const M = r.pick<Mx>([[[1, 0.5], [0, 1]], [[0.5, -1], [1, 0.5]], [[1, 0], [0.5, 1]], [[-0.5, 1], [1, 0.5]]]);
    const p: V2 = [r.int(-3, -1), r.int(-2, 0)], q: V2 = [r.int(1, 3), r.int(0, 2)], b: V2 = [r.pick([-1, 1]), r.pick([-1, 1])];
    return { p, q, M, b, ...shuffled(r, 0, [1, 2]) };
  },
  scene: ({ p, q, M, b }) => {
    const P = add2(ap(M, p), b), Q = add2(ap(M, q), b);
    return grid(5.6, seg(p, q, 'fixed', 2), dot2(p, 'given', 'p'), dot2(q, 'given', 'q'), dot2(sc2(add2(p, q), 0.5), 'given', 'm', 7),
      seg(P, Q, 'accent', 2, true), dot2(P, 'accent', 'p′'), dot2(Q, 'accent', 'q′'), txt([-3.4, 5], 'x ↦ Ax + b', 'accent'));
  },
  widget: ({ p, q, M, b, options }) => {
    const P = add2(ap(M, p), b), Q = add2(ap(M, q), b), mid = sc2(add2(P, Q), 0.5);
    const cand: V2[] = [mid, add2(P, sc2(sub2(Q, P), 0.25)), add2(mid, sc2(perp(dir2(sub2(Q, P))), 1))];
    return { k: 'choice', options: options.map((j) => grid(5.6, seg(P, Q, 'given', 2), dot2(P, 'given', 'p′'), dot2(Q, 'given', 'q′'), dot2(cand[j]!, 'accent', 'm′', 9))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ p, q, M, b }) => [truthPoint(sc2(add2(add2(ap(M, p), b), add2(ap(M, q), b)), 0.5), 'm′')],
  hints: ({ p, q }) => [
    [ring(sc2(add2(p, q), 0.5), 0.45)],
    [note([-3, -5], 'lines stay lines')],
    [note([-3, -4.4], 'even steps stay')],
    [seg(p, sc2(add2(p, q), 0.5), 'hint', 4), note(sc2(add2(p, q), 0.5), 'half way')],
  ],
});

// ═════════════ linalg.matrix-norm ═════════════
const usv = (phi: number, s1: number, s2: number, psi: number): Mx => chain(R(phi), D2(s1, s2), transpose(R(psi)));
const normStretch = defineProbe<{ A: Mx }, number>({
  id: 'linalg.matrix-norm/largest-stretch', concept: 'linalg.matrix-norm', pattern: 'set-value', prompt: 'How large is ‖A‖, the biggest stretch?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const s1 = r.pick([1.5, 2, 2.5, 3]), s2 = r.pick([0.5, 1]);
      const A = usv(r.int(0, 11) * 15, s1, s2, r.int(1, 11) * 15 + 7);
      if (Math.max(len2([A[0]![0]!, A[1]![0]!]), len2([A[0]![1]!, A[1]![1]!])) > s1 - 0.3) continue;
      return { A };
    }
  },
  scene: ({ A }) => grid(3.6, circ([0, 0], 1, 'fixed', true), ell(A, 'given'), arr([0, 0], ap(A, [1, 0]), 'x', 'Ae₁'), arr([0, 0], ap(A, [0, 1]), 'y', 'Ae₂'), txt([-2.4, 3.2], 'unit circle → ?')),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.1, display: 'slider', start: 0 }),
  tolerance: 0.15,
  truth: ({ A }) => Number(svd(A).S[0]!.toFixed(1)),
  reveal: ({ A }) => { const { U, S } = svd(A); const t = sc2([U[0]![0]!, U[1]![0]!], S[0]!); return [truthArrow([0, 0], t, `‖A‖ = ${fx(Number(S[0]!.toFixed(1)))}`), circ([0, 0], S[0]!, 'truth', true)]; },
  hints: ({ A }) => {
    const { U, S } = svd(A), u: V2 = [U[0]![0]!, U[1]![0]!], s = S[0]!;
    return [
      [ring(sc2(u, s), 0.4)],
      [nudge([0, 0], sc2(u, s * 0.7)), note([2.2, 3.2], 'farthest point')],
      [circ([0, 0], Math.max(0.2, s - 0.5), 'hint', true), circ([0, 0], s + 0.5, 'hint', true)],
      [circ([0, 0], 1, 'hint'), circ([0, 0], 2, 'hint'), circ([0, 0], 3, 'hint'), note([0.3, -3.3], 'rings 1, 2, 3')],
    ];
  },
  misconceptions: [
    { test: (p, { A }) => Math.abs(p - Math.max(len2([A[0]![0]!, A[1]![0]!]), len2([A[0]![1]!, A[1]![1]!]))) < 0.15, hint: () => [note([2, -3.2], 'columns aren’t longest')] },
    { test: (p, { A }) => Math.abs(p - svd(A).S[1]!) < 0.15, hint: () => [note([2, -3.2], 'largest, not smallest')] },
  ],
});

const fact = (k: number): number => (k <= 1 ? 1 : k * fact(k - 1));
const seriesBound = defineProbe<{ c: number }, number[]>({
  id: 'linalg.matrix-norm/series-bound', concept: 'linalg.matrix-norm', pattern: 'sketch-curve', prompt: 'Sketch the bound cᵏ/k! as k grows.', difficulty: 3,
  generate: (r) => ({ c: r.pick([2, 3]) }),
  scene: ({ c }) => {
    const ys = c === 3 ? 0.8 : 1.6;
    return scene2([-1.2, -1.1, 9.2, 4.6],
      { k: 'grid', step: 0.8, role: 'fixed' },
      ...Array.from({ length: 6 }, (_, j) => txt([j * 1.6, -0.45], String(j * 2), 'fixed', 14)),
      txt([8.6, -0.45], 'k'), txt([-0.5, 1 * ys], '1', 'fixed', 14),
      dot2([0, ys], 'given', 'k = 0'), dot2([0.8, c * ys], 'given', 'k = 1'),
      txt([5.6, 4.1], `‖A‖ = ${c}: ${c}ᵏ/k!`, 'accent'));
  },
  widget: ({ c }) => ({ k: 'sketch', from: 0, to: 8, samples: 11, yMin: 0, yMax: 4.2 }),
  truth: ({ c }) => Array.from({ length: 11 }, (_, k) => (c ** k / fact(k)) * (c === 3 ? 0.8 : 1.6)),
  reveal: ({ c }) => { const ys = c === 3 ? 0.8 : 1.6; return [{ k: 'polyline', pts: Array.from({ length: 11 }, (_, k): V2 => [k * 0.8, (c ** k / fact(k)) * ys]), role: 'truth', width: 3 }, txt([5.6, 3.4], 'k! wins', 'truth')]; },
  hints: ({ c }) => {
    const ys = c === 3 ? 0.8 : 1.6;
    return [
      [ring([0.4, (1 + c) * ys / 2], 0.9)],
      [note([5, 3.0], 'rises, then falls')],
      [bracket((c - 1) * 0.8, c * 0.8, 0.15), note([c * 0.8, 0.6], 'peak here')],
      [mark([1.6, (c * c / 2) * ys], `k = 2: ${fx(c * c / 2)}`)],
    ];
  },
  misconceptions: [{ test: (p) => p[10]! > p[5]! + 0.3, hint: () => [note([5, 2.2], 'k! grows faster')] }],
});

const productBound = defineProbe<{ a: number; b: number; A: Mx; B: Mx }, number>({
  id: 'linalg.matrix-norm/product-bound', concept: 'linalg.matrix-norm', pattern: 'set-value', prompt: 'Largest possible ‖AB‖?', difficulty: 2,
  generate: (r) => { const a = r.pick([1.5, 2, 2.5, 3]), b = r.pick([1.5, 2, 2.5, 3]); return { a, b, A: usv(r.int(0, 11) * 15, a, 0.6, 30), B: usv(r.int(0, 11) * 15, b, 0.8, 60) }; },
  scene: ({ a, b, A, B }) => scene2([-8, -4, 8, 4.2],
    ...panelGrid([-4, 0], 3.4), circ([-4, 0], 1, 'fixed', true), ell(B, 'given', [-4, 0]), txt([-4, 3.8], `‖B‖ = ${fx(b)}`),
    ...panelGrid([4, 0], 3.4), circ([4, 0], 1, 'fixed', true), ell(A, 'given', [4, 0]), txt([4, 3.8], `‖A‖ = ${fx(a)}`),
    txt([0, 0.4], 'B, then A', 'accent'), arr([-0.6, -0.2], [0.6, -0.2], 'accent')),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, display: 'slider', start: 0 }),
  truth: ({ a, b }) => a * b,
  reveal: ({ a, b }) => [txt([0, -3.4], `${fx(b)} × ${fx(a)} = ${fx(a * b)}`, 'truth', 22)],
  hints: ({ a, b, A, B }) => {
    const ub = svd(B).U, ua = svd(A).U;
    return [
      [ring(add2([-4, 0], sc2([ub[0]![0]!, ub[1]![0]!], b)), 0.4), ring(add2([4, 0], sc2([ua[0]![0]!, ua[1]![0]!], a)), 0.4)],
      [note([0, -1.2], 'stretch, then stretch')],
      [note([0, -2.0], `more than ${fx(Math.max(a, b))}`)],
      [note([0, -2.8], `× ${fx(b)}, then × ${fx(a)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => Math.abs(p - (a + b)) < 0.13, hint: () => [note([0, 1.4], 'stretches multiply')] },
    { test: (p, { a, b }) => Math.abs(p - Math.max(a, b)) < 0.13, hint: () => [note([0, 1.4], 'both stretch it')] },
  ],
});

// ═════════════ linalg.det-transpose ═════════════
function intMat(r: import('../kit.ts').Rng, lo: number, hi: number, ok: (A: Mx) => boolean): Mx {
  for (;;) { const A = [[r.int(lo, hi), r.int(lo, hi)], [r.int(lo, hi), r.int(lo, hi)]]; if (ok(A)) return A; }
}
const transArea = defineProbe<{ A: Mx }, number>({
  id: 'linalg.det-transpose/transpose-area', concept: 'linalg.det-transpose', pattern: 'set-value', prompt: 'Signed area for Aᵀ?', difficulty: 2,
  generate: (r) => ({ A: intMat(r, -2, 2, (A) => Math.abs(det(A)) >= 1 && Math.abs(det(A)) <= 5 && A[0]![1] !== A[1]![0] && !(A[0]![1] === 0 && A[1]![0] === 0)) }),
  scene: ({ A }) => scene2([-9.5, -4.8, 9.5, 4.8],
    ...panelGrid([-4.8, 0], 4.2), ...square(A, [-4.8, 0]), txt([-4.8, 4.4], `A: area ${fx(det(A))}`),
    ...panelGrid([4.8, 0], 4.2), ...square(transpose(A), [4.8, 0]), txt([4.8, 4.4], 'Aᵀ: area ?', 'accent'),
    mat([-9.2, -2.6], A, 'given', 26), mat([0.6, -2.6], transpose(A), 'accent', 26)),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, display: 'slider', start: 0 }),
  truth: ({ A }) => Math.round(det(transpose(A))),
  reveal: ({ A }) => [txt([4.8, -4.3], `det Aᵀ = ${fx(det(A))}`, 'truth', 22)],
  hints: ({ A }) => {
    const T = transpose(A);
    return [
      [under([-4.8, 4.4], 1.4), ring([4.8, 0.5], 2.2)],
      [note([0, 3.4], 'rows ↔ columns')],
      [note([4.8, -4.3], `|area| near ${Math.abs(Math.round(det(A)))}?`)],
      [note([0, -4.3], `${fp(T[0]![0]!)}·${fp(T[1]![1]!)} − ${fp(T[0]![1]!)}·${fp(T[1]![0]!)}`)],
    ];
  },
  misconceptions: [{ test: (p, { A }) => p === -Math.round(det(A)), hint: () => [note([0, 4.4], 'sign stays too')] }],
});

const sameDet = defineProbe<{ A: Mx; options: number[]; answer: number }, number>({
  id: 'linalg.det-transpose/same-det', concept: 'linalg.det-transpose', pattern: 'pick-picture', prompt: 'Which always has the same det as A?', difficulty: 2,
  generate: (r) => ({ A: intMat(r, -1, 2, (A) => Math.abs(det(A)) >= 1 && A[0]![1] !== A[1]![0]), ...shuffled(r, 0, [1, 2]) }),
  scene: ({ A }) => grid(4.5, ...square(A), txt([-2.4, 4], `det A = ${fx(det(A))}`), txt([-2.4, 3.3], 'red → green turn', 'fixed')),
  widget: ({ A, options }) => {
    const cand: { M: Mx; t: string }[] = [{ M: transpose(A), t: 'Aᵀ' }, { M: scaleM(A, 2), t: '2A' }, { M: [[A[0]![1]!, A[0]![0]!], [A[1]![1]!, A[1]![0]!]], t: 'swap cols' }];
    return { k: 'choice', options: options.map((j) => scene2([-8.5, -8.5, 8.5, 8.5], { k: 'grid', step: 2, role: 'fixed' }, ...square(cand[j]!.M), txt([-5, 7.2], cand[j]!.t, 'accent', 26))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ A }) => [...square(transpose(A), [0, 0], 'truth'), txt([2.2, -4], 'det Aᵀ = det A', 'truth')],
  hints: () => [
    [ring([0.6, 0.6], 1.6)],
    [note([2.2, -3.3], 'size and turn')],
    [note([2.2, -4.0], '2A: area × 4')],
    [note([-2.2, -4.0], 'swap: flips turn')],
  ],
  misconceptions: [
    { test: (p, { options }) => options[p] === 1, hint: () => [note([0, 4.2], 'both edges double')] },
    { test: (p, { options }) => options[p] === 2, hint: () => [note([0, 4.2], 'swap flips sign')] },
  ],
});

const NL = (pts: number[], seg2?: [number, number]): Scene2 => scene2([-2.6, -1.2, 2.6, 1.2],
  { k: 'numberline', from: -2, to: 2, step: 1, role: 'fixed' },
  ...(seg2 ? [{ k: 'interval', a: seg2[0], b: seg2[1], y: 0, role: 'accent' } as El2] : []),
  ...pts.map((x) => dot2([x, 0], 'accent', undefined, 9)));
const orthoDets = defineProbe<{ th: number; options: number[]; answer: number }, number>({
  id: 'linalg.det-transpose/orthogonal-dets', concept: 'linalg.det-transpose', pattern: 'pick-picture', prompt: 'Which values can det Q take?', difficulty: 3,
  generate: (r) => ({ th: r.pick([30, 45, 60, 120, 150]), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: ({ th }) => grid(2.6, unitSq(), ...square(R(th)), txt([-1.2, 2.2], 'QᵀQ = I', 'accent', 24), txt([1.3, -1.9], 'one such Q', 'fixed')),
  widget: ({ options }) => {
    const cand: Scene2[] = [NL([-1, 1]), NL([1]), NL([], [-1, 1]), NL([0, 1])];
    return { k: 'choice', options: options.map((j) => cand[j]!) };
  },
  truth: ({ answer }) => answer,
  reveal: () => [txt([-1.3, -1.6], '(det Q)² = 1', 'truth'), txt([-1.3, -2.2], 'det Q = ±1', 'truth')],
  hints: () => [
    [under([-1.2, 2.2], 0.9, 0.35)],
    [note([1.3, 1.6], 'det Qᵀ = det Q')],
    [note([1.3, 1.0], '(det Q)² = 1')],
    [...square(D2(-1, 1), [0, 0], 'hint'), note([-1.6, -1.2], 'mirror: QᵀQ = I')],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: () => [note([1.3, 2.2], 'mirrors count too')] }],
});

// ═════════════ linalg.transpose-dot ═════════════
const hopAcross = defineProbe<{ A: Mx; x: V2; y: V2 }, number>({
  id: 'linalg.transpose-dot/hop-across', concept: 'linalg.transpose-dot', pattern: 'set-value', prompt: 'What is x·(Aᵀy)?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const A = intMat(r, -2, 2, (M) => Math.abs(det(M)) >= 1), x: V2 = [r.int(-2, 2), r.int(-2, 2)], y: V2 = [r.int(-2, 2), r.int(-2, 2)];
      const Ax = ap(A, x), v = dot(Ax, y);
      if (len2(x) < 1 || len2(y) < 1 || Math.max(Math.abs(Ax[0]), Math.abs(Ax[1])) > 4 || v === 0 || v === dot(x, y)) continue;
      return { A, x, y };
    }
  },
  scene: ({ A, x, y }) => grid(4.5, arr([0, 0], x, 'given', 'x'), arr([0, 0], ap(A, x), 'accent', 'Ax'), arr([0, 0], y, 'given', 'y'), mat([-4.3, 4.3], A, 'given', 26), txt([2.6, 4], 'x·(Aᵀy) = ?', 'accent')),
  widget: () => ({ k: 'value', min: -16, max: 16, step: 1, display: 'slider', start: 0 }),
  truth: ({ A, x, y }) => dot(x, mulV(transpose(A), y)),
  reveal: ({ A, x, y }) => [txt([2.6, -4], `(Ax)·y = ${fx(dot(ap(A, x), y))}`, 'truth', 22)],
  hints: ({ A, x, y }) => {
    const Ax = ap(A, x);
    return [
      [ring(Ax, 0.45), ring(y, 0.45)],
      [note([2.6, 3.3], 'same as (Ax)·y')],
      [note([2.6, -3.3], dot(Ax, y) > 0 ? 'angle < 90°: > 0' : 'angle > 90°: < 0')],
      [note([2.6, -4], `${fp(Ax[0])}·${fp(y[0])} + ${fp(Ax[1])}·${fp(y[1])}`)],
    ];
  },
  misconceptions: [
    { test: (p, { x, y }) => p === dot(x, y), hint: () => [note([-2.6, -4], 'A hops, not vanishes')] },
    { test: (p, { A, x, y }) => p === dot(x, ap(A, y)) && p !== dot(ap(A, x), y), hint: () => [note([-2.6, -4], 'Aᵀ, not A')] },
  ],
});

const perpSet = defineProbe<{ A: Mx; y: V2 }, number>({
  id: 'linalg.transpose-dot/zero-line', concept: 'linalg.transpose-dot', pattern: 'set-angle', prompt: 'Aim x so that (Ax)·y = 0.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const A = intMat(r, -1, 2, (M) => Math.abs(det(M)) >= 1 && !(M[0]![1] === 0 && M[1]![0] === 0)), y: V2 = [r.int(-1, 2), r.int(-1, 2)];
      const w = mulV(transpose(A), y);
      if (len2(y) < 1 || len2(w) < 0.5 || lineDiff(ang(w), ang(y)) < 15 * DEG) continue;
      return { A, y };
    }
  },
  scene: ({ A, y }) => grid(3.2, arr([0, 0], ap(A, [1, 0]), 'x', 'Ae₁'), arr([0, 0], ap(A, [0, 1]), 'y', 'Ae₂'), arr([0, 0], y, 'accent', 'y'), mat([-3.1, 3.1], A, 'given', 24)),
  widget: ({ A, y }) => ({ k: 'angle', center: [0, 0], radius: 2.2, start: ang(mulV(transpose(A), y)) }),
  truth: ({ A, y }) => wrap(ang(mulV(transpose(A), y)) + PI / 2),
  judge: (p, { A, y }) => { const e = lineDiff(p, ang(mulV(transpose(A), y)) + PI / 2); return { ok: e <= 8 * DEG, err: e }; },
  reveal: ({ A, y }) => { const w = mulV(transpose(A), y); return [lineThru(perp(w), 'truth', 3, [0, 0], false, 3), arr([0, 0], dir2(w), 'truth', 'Aᵀy')]; },
  hints: ({ A, y }) => {
    const w = mulV(transpose(A), y);
    return [
      [ring(y, 0.4)],
      [note([1.6, -2.8], 'Ax ⟂ y')],
      [lineThru(perp(y), 'hint', 3), note(sc2(dir2(perp(y)), 2.4), 'Ax goes here')],
      [arr([0, 0], dir2(w), 'hint', 'Aᵀy'), rightMark([0, 0], w, 0.35)],
    ];
  },
  misconceptions: [{ test: (p, { y }) => lineDiff(p, ang(y) + PI / 2) < 8 * DEG, hint: () => [note([-1.6, -2.8], 'that’s Ax, not x')] }],
});

const matchU = defineProbe<{ A: Mx; y: V2 }, V2>({
  id: 'linalg.transpose-dot/match-u', concept: 'linalg.transpose-dot', pattern: 'place-vector', prompt: 'Drag u so x·u = (Ax)·y always.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const A = intMat(r, -1, 2, (M) => Math.abs(det(M)) >= 1 && M[0]![1] !== M[1]![0]), y: V2 = [r.int(-1, 2), r.int(-1, 2)];
      const u = ap(transpose(A), y);
      if (len2(y) < 1 || len2(u) < 1 || Math.max(Math.abs(u[0]), Math.abs(u[1])) > 3.5 || near(u, ap(A, y), 0.5)) continue;
      return { A, y };
    }
  },
  scene: ({ A, y }) => grid(4, arr([0, 0], ap(A, [1, 0]), 'x', 'c₁'), arr([0, 0], ap(A, [0, 1]), 'y', 'c₂'), arr([0, 0], y, 'accent', 'y'), mat([-3.9, 3.9], A, 'given', 24)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [-1, -2.5], snap: 0.5 }),
  tolerance: 0.2,
  truth: ({ A, y }) => ap(transpose(A), y),
  reveal: ({ A, y }) => [truthArrow([0, 0], ap(transpose(A), y), 'u = Aᵀy')],
  hints: ({ A, y }) => {
    const u = ap(transpose(A), y);
    return [
      [ring(ap(A, [1, 0]), 0.4), ring(ap(A, [0, 1]), 0.4)],
      [note([2.2, -3.2], 'try x = e₁')],
      [{ k: 'polyline', pts: [[u[0] - 1, u[1] - 1], [u[0] + 1, u[1] - 1], [u[0] + 1, u[1] + 1], [u[0] - 1, u[1] + 1]], closed: true, role: 'hint' }],
      [note([2.2, -3.8], `u₁ = c₁·y = ${fx(u[0])}`)],
    ];
  },
  misconceptions: [{ test: (p, { A, y }) => near(p, ap(A, y), 0.3), hint: () => [note([-2.2, -3.8], 'Aᵀy, not Ay')] }],
});

// ═════════════ linalg.inverse-product ═════════════
const STEPMAPS: { M: Mx; t: string }[] = [
  { M: [[1, 1], [0, 1]], t: 'shear' }, { M: R(90), t: 'turn 90°' }, { M: D2(2, 1), t: 'x × 2' }, { M: D2(-1, 1), t: 'mirror' }, { M: D2(1, 0.5), t: 'y × ½' },
];
const NAMES = ['C', 'B', 'A'];
const undoOrder = defineProbe<{ ks: number[]; shown: number[] }, number[]>({
  id: 'linalg.inverse-product/undo-order', concept: 'linalg.inverse-product', pattern: 'order-steps', prompt: 'Order the undo steps, first to last.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const ks = r.shuffle([0, 1, 2, 3, 4]).slice(0, 3);
      let M: Mx = I2, ok = true;
      for (const k of ks) { M = mul(STEPMAPS[k]!.M, M); if (img(M, SQ).some((p) => Math.abs(p[0]) > 2.6 || Math.abs(p[1]) > 2.6)) ok = false; }
      if (ok) return { ks, shown: scramble(r, 3) };
    }
  },
  scene: ({ ks }) => {
    let M: Mx = I2; const els: El2[] = [];
    els.push(...panelGrid([0, 0], 2), unitSq([0, 0], 0.75), ...square(I2, [0, 0], 'given', 0.75));
    ks.forEach((k, j) => {
      M = mul(STEPMAPS[k]!.M, M);
      const c: V2 = [(j + 1) * 5, 0];
      els.push(...panelGrid(c, 2), unitSq(c, 0.75), ...square(M, c, 'given', 0.75), arr([c[0] - 3.1, 0], [c[0] - 1.9, 0], 'accent'), txt([c[0] - 2.5, 0.6], NAMES[j]!, 'accent', 22), txt([c[0] - 2.5, -0.6], STEPMAPS[k]!.t, 'fixed', 14));
    });
    return scene2([-2.4, -2.6, 17.4, 2.6], ...els);
  },
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((j) => ['A⁻¹', 'B⁻¹', 'C⁻¹'][j]!) }),
  truth: ({ shown }) => orderTruth(shown),
  reveal: () => [txt([7.5, -2.2], 'A⁻¹, then B⁻¹, then C⁻¹', 'truth', 20)],
  hints: () => [
    [ring([15, 0.4], 2)],
    [note([7.5, 2.2], 'undo last first')],
    [note([15, -2.2], 'start: A⁻¹')],
    [ring([10, 0.4], 2), note([10, -2.2], 'then back here')],
  ],
  misconceptions: [{ test: (p, { shown }) => p.map((j) => shown[j]).join() === '2,1,0', hint: () => [note([7.5, -2.2], 'C⁻¹ comes last')] }],
});

const placeInverse = defineProbe<{ s: number; d: number; ax: 0 | 1; p: V2 }, V2>({
  id: 'linalg.inverse-product/place-inverse', concept: 'linalg.inverse-product', pattern: 'place-point', prompt: 'Where does (AB)⁻¹ send p?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const s = r.pick([90, -90]), d = r.pick([2, 0.5]), ax = r.pick([0, 1] as const), p = r.pick<V2>([[0, 2], [2, 0], [-2, 0], [0, -2], [1, 2], [2, 1], [-2, 1]]);
      const B = ax === 0 ? D2(d, 1) : D2(1, d), A = R(s), t = ap(inv(mul(A, B))!, p);
      if (Math.max(Math.abs(t[0]), Math.abs(t[1])) > 3.6 || near(t, ap(inv(mul(B, A))!, p), 0.4)) continue;
      return { s, d, ax, p };
    }
  },
  scene: ({ s, d, ax, p }) => grid(4, dot2(p, 'given', 'p', 8), txt([-2.4, 3.5], `A: turn ${s}°`), txt([-2.4, 2.9], `B: ${ax === 0 ? 'x' : 'y'} × ${fx(d)}`), txt([2.4, 3.5], 'AB = B, then A', 'fixed', 15)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.25 }),
  truth: ({ s, d, ax, p }) => ap(inv(mul(R(s), ax === 0 ? D2(d, 1) : D2(1, d)))!, p),
  reveal: ({ s, d, ax, p }) => { const t = ap(inv(mul(R(s), ax === 0 ? D2(d, 1) : D2(1, d)))!, p); return [truthPoint(t, '(AB)⁻¹p'), arr(ap(R(-s), p), t, 'truth', undefined, 2)]; },
  hints: ({ s, p }) => {
    const q = ap(R(-s), p);
    return [
      [ring(p, 0.45)],
      [note([2.4, -3.4], 'undo A first')],
      [...turnMark([0, 0], len2(p), ang(p), ang(q), 'hint')],
      [mark(q, 'A⁻¹p'), note(add2(q, [0, -0.6]), 'now undo B')],
    ];
  },
  misconceptions: [
    { test: (t, { s, d, ax, p }) => near(t, ap(inv(mul(ax === 0 ? D2(d, 1) : D2(1, d), R(s)))!, p), 0.3), hint: () => [note([-2.4, -3.4], 'undo A first')] },
    { test: (t, { s, d, ax, p }) => near(t, ap(mul(R(s), ax === 0 ? D2(d, 1) : D2(1, d)), p), 0.3), hint: () => [note([-2.4, -3.4], 'undo, not redo')] },
  ],
});

const PAIRS: { A: Mx; B: Mx; tA: string; tB: string }[] = [
  { A: R(90), B: D2(2, 1), tA: 'turn 90°', tB: 'x × 2' }, { A: [[1, 1], [0, 1]], B: R(90), tA: 'shear', tB: 'turn 90°' },
  { A: D2(1, 2), B: [[1, 1], [0, 1]], tA: 'y × 2', tB: 'shear' },
  { A: R(90), B: R(45), tA: 'turn 90°', tB: 'turn 45°' }, { A: D2(2, 1), B: D2(1, 2), tA: 'x × 2', tB: 'y × 2' },
];
const pickUndo = defineProbe<{ pi: number; options: number[]; answer: number }, number>({
  id: 'linalg.inverse-product/pick-undo', concept: 'linalg.inverse-product', pattern: 'pick-picture', prompt: 'After AB, then A⁻¹B⁻¹: where is F?', difficulty: 3,
  generate: (r) => { const pi = r.int(0, 4); return { pi, ...shuffled(r, 0, [1, 2]) }; },
  scene: ({ pi }) => grid(2.6, shape(I2, FSH, 'given'), txt([-1.3, 2.2], `A: ${PAIRS[pi]!.tA}`), txt([-1.3, 1.6], `B: ${PAIRS[pi]!.tB}`), txt([1.2, -1.9], 'AB, then A⁻¹B⁻¹', 'accent', 15)),
  widget: ({ pi, options }) => {
    const { A, B } = PAIRS[pi]!, res = chain(inv(A)!, inv(B)!, A, B), commute = pi >= 3;
    const home = I2, moved = commute ? mul(A, inv(B)!) : res, other = D2(-1, 1);
    const cand: Mx[] = commute ? [home, moved, other] : [moved, home, other];
    return { k: 'choice', options: options.map((j) => scene2([-3, -3, 3, 3], { k: 'grid', step: 1, role: 'fixed' }, shape(I2, FSH, 'fixed', [0, 0], false, 1, true), shape(cand[j]!, FSH, 'accent'))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ pi }) => { const { A, B } = PAIRS[pi]!; return [shape(chain(inv(A)!, inv(B)!, A, B), FSH, 'truth'), txt([1.2, -2.3], pi >= 3 ? 'back home' : 'not home', 'truth')]; },
  hints: ({ pi }) => {
    const { A, B } = PAIRS[pi]!;
    return [
      [ring([0.8, 1.1], 1.1)],
      [note([1.2, 2.3], 'undo A first?')],
      [note([1.2, -2.3], pi >= 3 ? 'AB = BA here' : 'AB ≠ BA here')],
      [shape(mul(A, B), FSH, 'hint', [0, 0], false), shape(mul(inv(B)!, mul(A, B)), FSH, 'hint', [0, 0], false, 1, true)],
    ];
  },
});

// ═════════════ linalg.exp-inverse-transpose ═════════════
const expSpiral = (a: number, w: number, t = 1): Mx => scaleM(R((w * t) / DEG), Math.exp(a * t));
const runBack = defineProbe<{ a: number; w: number; p: V2 }, V2>({
  id: 'linalg.exp-inverse-transpose/run-backward', concept: 'linalg.exp-inverse-transpose', pattern: 'place-point', prompt: 'Where does e^(−A) send p?', difficulty: 3,
  generate: (r) => ({ a: r.pick([0, 0.2, -0.2, 0.3]), w: r.sign() * r.pick([PI / 4, PI / 3, PI / 2]), p: sc2(unit(r.int(0, 11) * 30 * DEG), r.pick([1.5, 2])) }),
  scene: ({ a, w, p }) => grid(3.5,
    { k: 'param', f: (t) => ap(expSpiral(a, w, t), p), from: 0, to: 1, role: 'given', width: 2.5 },
    arr(ap(expSpiral(a, w, 0.9), p), ap(expSpiral(a, w, 1), p), 'given'),
    dot2(p, 'given', 'p', 7), dot2(ap(expSpiral(a, w), p), 'accent', 'q = e^A p', 7)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  tolerance: 0.25,
  truth: ({ a, w, p }) => ap(expSpiral(a, w, -1), p),
  reveal: ({ a, w, p }) => [{ k: 'param', f: (t) => ap(expSpiral(a, w, -t), p), from: 0, to: 1, role: 'truth', width: 2.5, dash: true }, truthPoint(ap(expSpiral(a, w, -1), p), 'e^(−A)p')],
  hints: ({ a, w, p }) => [
    [ring(p, 0.4)],
    [nudge(p, ap(expSpiral(a, w, -0.25), p), 'backward')],
    [circ([0, 0], len2(p) * Math.exp(-a), 'hint', true)],
    [{ k: 'param', f: (t) => ap(expSpiral(a, w, -t), p), from: 0, to: 0.5, role: 'hint', width: 3 }],
  ],
  misconceptions: [
    { test: (q, { a, w, p }) => near(q, ap(expSpiral(a, w), p), 0.3), hint: () => [note([-2, -3], 'that’s forward')] },
    { test: (q, { a, w, p }) => a !== 0 && near(q, ap(expSpiral(0, w, -1), p), 0.25), hint: () => [note([-2, -3], 'size reverses too')] },
  ],
});

const skewT = defineProbe<{ th: number; options: number[]; answer: number }, number>({
  id: 'linalg.exp-inverse-transpose/skew-transpose', concept: 'linalg.exp-inverse-transpose', pattern: 'pick-picture', prompt: 'Which shows (e^A)ᵀ acting on F?', difficulty: 3,
  generate: (r) => ({ th: r.sign() * r.pick([45, 60, 120]), ...shuffled(r, 0, [1, 2]) }),
  scene: ({ th }) => grid(2.8, shape(I2, FSH, 'fixed', [0, 0], false, 1, true), shape(R(th), FSH, 'given'), ...turnMark([0, 0], 2.3, 75 * DEG, (75 + th) * DEG, 'accent', 'e^A'), txt([-1.6, -2.4], 'A skew: Aᵀ = −A', 'accent', 15)),
  widget: ({ th, options }) => {
    const cand: Mx[] = [R(-th), R(th), R(th + 180)];
    return { k: 'choice', options: options.map((j) => grid(2.8, shape(I2, FSH, 'fixed', [0, 0], false, 1, true), shape(cand[j]!, FSH, 'accent'))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ th }) => [shape(R(-th), FSH, 'truth'), txt([1.5, -2.4], 'e^(Aᵀ) = e^(−A)', 'truth', 15)],
  hints: () => [
    [under([-1.6, -2.4], 1.4, 0.3)],
    [note([1.5, 2.4], '(e^A)ᵀ = e^(Aᵀ)')],
    [note([1.5, 1.8], 'e^(Aᵀ) = e^(−A)')],
    [note([1.5, 1.2], 'run it backward')],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 2, hint: () => [note([-1.5, 2.4], 'not −e^A')] }],
});

const pathSketch = defineProbe<{ w: number; phi: number }, number[]>({
  id: 'linalg.exp-inverse-transpose/path-sketch', concept: 'linalg.exp-inverse-transpose', pattern: 'sketch-curve', prompt: 'Sketch p’s height over t.', difficulty: 3,
  generate: (r) => ({ w: r.sign() * r.pick([PI / 2, PI / 3, (2 * PI) / 3]), phi: r.pick([0, 30, 150, 180, 210, 330]) * DEG }),
  scene: ({ w, phi }) => {
    const c: V2 = [-2.7, 0], p = add2(c, sc2(unit(phi), 1.6));
    return scene2([-4.7, -2.6, 5.4, 2.6],
      circ(c, 1.6, 'fixed', true), dot2(c, 'fixed', undefined, 3), dot2(p, 'given', 'p', 7),
      ...turnMark(c, 1.95, phi, phi + Math.sign(w) * 0.9, 'accent', 'e^(At)'),
      seg([0.4, 0], [5, 0], 'fixed', 1.5), seg([2.7, -2], [2.7, 2], 'fixed', 1),
      txt([0.4, -2.3], 't = −1', 'fixed', 14), txt([2.7, -2.3], '0', 'fixed', 14), txt([5, -2.3], '1', 'fixed', 14),
      seg(p, [2.7, p[1]], 'fixed', 1, true), dot2([2.7, p[1]], 'given', 't = 0', 6),
      txt([0.9, 2.3], 'height', 'fixed', 15));
  },
  widget: () => ({ k: 'sketch', from: 0.4, to: 5, samples: 25, yMin: -2, yMax: 2 }),
  truth: ({ w, phi }) => Array.from({ length: 25 }, (_, i) => 1.6 * Math.sin(phi + w * (-1 + i / 12))),
  reveal: ({ w, phi }) => [{ k: 'curve', f: (x) => 1.6 * Math.sin(phi + w * ((x - 2.7) / 2.3)), from: 0.4, to: 5, role: 'truth', width: 3 }],
  hints: ({ w, phi }) => {
    const c: V2 = [-2.7, 0], P = (t: number) => add2(c, sc2(unit(phi + w * t), 1.6));
    return [
      [ring([2.7, 1.6 * Math.sin(phi)], 0.35)],
      [nudge([2.7, 1.6 * Math.sin(phi)], [3.6, 1.6 * Math.sin(phi) + Math.sign(Math.cos(phi) * w || 1) * 0.8], 't > 0')],
      [mark(P(1), 't = 1'), mark(P(-1), 't = −1')],
      [mark([5, P(1)[1]], 't = 1'), mark([0.4, P(-1)[1]], 't = −1'), seg(P(1), [5, P(1)[1]], 'hint', 1, true), seg(P(-1), [0.4, P(-1)[1]], 'hint', 1, true)],
    ];
  },
});

// ═════════════ linalg.singular-matrix ═════════════
const collapse = defineProbe<{ c1: V2; h: number; sx: number }, V2>({
  id: 'linalg.singular-matrix/collapse', concept: 'linalg.singular-matrix', pattern: 'place-vector', prompt: 'Slide c₂ along the rail until it collapses.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const c1: V2 = [r.int(-3, 3), r.pick([-2, -1, 1, 2])], h = r.pick([-3, -2, -1, 1, 2, 3]);
      const t = sc2(c1, h / c1[1]);
      if (Math.abs(t[0]) > 4.5 || len2(t) < 1) continue;
      const sx = t[0] + (t[0] > 0 ? -2.5 : 2.5);
      return { c1, h, sx };
    }
  },
  scene: ({ c1, h, sx }) => grid(5,
    seg([-5, h], [5, h], 'fixed', 2, true), txt([-4.2, h + 0.4], 'rail', 'fixed', 14),
    arr([0, 0], c1, 'x', 'c₁', 3.5),
    { k: 'polyline', pts: [[0, 0], c1, add2(c1, [sx, h]), [sx, h]], closed: true, fill: true, role: 'fixed' },
    txt([-3.3, 4.4], 'det [c₁ c₂] = 0?', 'accent')),
  widget: ({ h, sx }) => ({ k: 'vector', from: [0, 0], start: [sx, h], snap: 0.25 }),
  tolerance: 0.25,
  truth: ({ c1, h }) => sc2(c1, h / c1[1]),
  reveal: ({ c1, h }) => [truthArrow([0, 0], sc2(c1, h / c1[1]), 'c₂'), lineThru(c1, 'truth', 7, [0, 0], true, 2), txt([3, -4.4], 'area 0', 'truth')],
  hints: ({ c1, h }) => {
    const t = sc2(c1, h / c1[1]);
    return [
      [ring(c1, 0.45)],
      [note([3, -4.4], 'shrink the area')],
      [bracket(t[0] - 1, t[0] + 1, h)],
      [seg(sc2(c1, -0.4), sc2(c1, 1.4), 'hint', 2, true), note(sc2(c1, 1.4), 'c₁’s line')],
    ];
  },
  misconceptions: [{ test: (p, { c1 }) => Math.abs(dot(p, c1)) < 0.3 * len2(c1) * len2(p), hint: () => [note([-3, -4.4], 'square = biggest area')] }],
});

const setK = defineProbe<{ a: number; b: number; c: number }, number>({
  id: 'linalg.singular-matrix/set-k', concept: 'linalg.singular-matrix', pattern: 'set-value', prompt: 'Which k makes the matrix singular?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.pick([1, 2, -1]), b = r.pick([-3, -2, -1, 1, 2, 3]), c = r.pick([-3, -2, -1, 1, 2, 3]);
      const k = (b * c) / a;
      if (Math.abs(k) > 6 || k === b * c && a !== 1 || Math.abs(c) > 3) continue;
      return { a, b, c };
    }
  },
  scene: ({ a, b, c }) => grid(6.5,
    arr([0, 0], [a, c], 'x', 'c₁', 3.5),
    seg([b, -6.5], [b, 6.5], 'fixed', 2, true), txt([b + 0.9, 5.8], 'c₂ = (b, k)', 'fixed', 15),
    mat([-6.3, 6.2], [[a, b], [c, 'k']], 'given', 30)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ a, b, c }) => (b * c) / a,
  reveal: ({ a, b, c }) => [truthArrow([0, 0], [b, (b * c) / a], `k = ${fx((b * c) / a)}`), lineThru([a, c], 'truth', 8)],
  hints: ({ a, b, c }) => [
    [ring([a, c], 0.45)],
    [note([3.5, -5.8], 'c₂ ∥ c₁')],
    [note([3.5, -5.0], `${fp(a)}·k − ${fp(b)}·${fp(c)} = 0`)],
    [lineThru([a, c], 'hint', 8)],
  ],
  misconceptions: [
    { test: (p, { a, b, c }) => a !== 1 && p === b * c, hint: ({ a }) => [note([-3.5, -5.8], `divide by ${fx(a)}`)] },
    { test: (p, { a, b, c }) => p === -(b * c) / a, hint: () => [note([-3.5, -5.8], 'check the sign')] },
  ],
});

const crusher = defineProbe<{ c1s: V2[]; t: number; rots: number[]; options: number[]; answer: number }, number>({
  id: 'linalg.singular-matrix/pick-crusher', concept: 'linalg.singular-matrix', pattern: 'pick-picture', prompt: 'Which matrix sends some arrow to 0?', difficulty: 1,
  generate: (r) => {
    const c1s = r.shuffle<V2>([[2, 1], [1, 2], [2, -1], [1, -2], [2, 0], [0, 2], [-2, 1]]).slice(0, 4);
    return { c1s, t: r.pick([-1, 0.5, -0.5, 1.5]), rots: [r.sign() * 14, r.sign() * 75, r.sign() * 110], ...shuffled(r, 0, [1, 2, 3]) };
  },
  scene: () => scene2([-3, -2, 3, 2], txt([0, 1.2], 'A x = 0', 'accent', 26), txt([0, 0.3], 'for some x ≠ 0', 'given'), dot2([0, -0.9], 'accent', undefined, 7)),
  widget: ({ c1s, t, rots, options }) => {
    const pair = (j: number): [V2, V2] => j === 0 ? [c1s[0]!, sc2(c1s[0]!, t)] : [c1s[j]!, sc2(ap(R(rots[j - 1]!), c1s[j]!), 0.8)];
    return { k: 'choice', options: options.map((j) => { const [a, b] = pair(j); return grid(2.8, { k: 'polyline', pts: [[0, 0], a, add2(a, b), b], closed: true, fill: true, role: 'fixed' }, arr([0, 0], a, 'x'), arr([0, 0], b, 'y')); }) };
  },
  truth: ({ answer }) => answer,
  reveal: () => [txt([0, -1.6], 'columns in line', 'truth')],
  hints: () => [
    [note([-1.8, -1.6], 'look at columns')],
    [note([1.8, -1.6], 'area 0?')],
    [note([0, -1.6], 'same line')],
    [note([0, 1.8], 'x₁c₁ + x₂c₂ = 0')],
  ],
});

// ═════════════ linalg.column-operations ═════════════
const colsBeforeAfter = defineProbe<{ c1: V2; c2: V2 }, number>({
  id: 'linalg.column-operations/before-after', concept: 'linalg.column-operations', pattern: 'count', prompt: 'What is the rank after c₂ − c₁?', difficulty: 1,
  generate: (r) => {
    const c1 = r.pick<V2>([[1, 1], [2, 1], [1, 2], [-1, 2], [2, -1]]);
    const dep = r.pick([true, false]);
    const c2: V2 = dep ? sc2(c1, r.pick([1, 2, -1])) : r.pick(([[2, 0], [0, 2], [-1, 1], [1, -1], [2, 2]] as V2[]).filter((v) => Math.abs(v[0] * c1[1] - v[1] * c1[0]) > 0.5));
    return { c1, c2 };
  },
  scene: ({ c1, c2 }) => scene2([-4.8, -4.6, 13.2, 4.2],
    ...panelGrid([0, 0], 3), arr([0, 0], c1, 'x', 'c₁'), arr([0, 0], c2, 'y', 'c₂'), txt([0, 3.6], 'before'),
    ...panelGrid([8.4, 0], 3), arr([8.4, 0], add2([8.4, 0], c1), 'x', 'c₁'), arr([8.4, 0], add2([8.4, 0], sub2(c2, c1)), 'accent', 'c₂ − c₁'), dot2([8.4, 0], 'given', undefined, 4), txt([8.4, 3.6], 'after'),
    arr([3.6, 0], [4.8, 0], 'accent')),
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ c1, c2 }) => (Math.abs(c1[0] * c2[1] - c1[1] * c2[0]) > 1e-9 ? 2 : 1),
  reveal: ({ c1, c2 }) => [txt([4.2, -3], `rank ${Math.abs(c1[0] * c2[1] - c1[1] * c2[0]) > 1e-9 ? 2 : 1} both`, 'truth', 22)],
  hints: ({ c1, c2 }) => {
    const dep = Math.abs(c1[0] * c2[1] - c1[1] * c2[0]) < 1e-9;
    const spanEl = (c: V2): El2 => dep ? lineThru(c1, 'hint', 3, c, false, 5) : { k: 'polyline', pts: [[c[0] - 3, c[1] - 3], [c[0] + 3, c[1] - 3], [c[0] + 3, c[1] + 3], [c[0] - 3, c[1] + 3]], closed: true, fill: true, role: 'hint' };
    return [
      [ring(add2([8.4, 0], sub2(c2, c1)), 0.5)],
      [note([4.2, 2.2], 'same span?')],
      [spanEl([0, 0]), note([0, -3.1], dep ? 'one line' : 'whole plane')],
      [spanEl([8.4, 0])],
    ];
  },
  misconceptions: [{ test: (p, { c1, c2 }) => p === 2 && Math.abs(c1[0] * c2[1] - c1[1] * c2[0]) < 1e-9, hint: () => [note([4.2, -2.4], 'one line still')] }],
});

const EDITS_OK = [{ t: 'swap', f: (a: V2, b: V2): [V2, V2] => [b, a] }, { t: 'c₂ + 2c₁', f: (a: V2, b: V2): [V2, V2] => [a, add2(b, sc2(a, 2))] }, { t: 'turn both', f: (a: V2, b: V2): [V2, V2] => [ap(R(90), a), ap(R(90), b)] }, { t: '3 × c₁', f: (a: V2, b: V2): [V2, V2] => [sc2(a, 3), b] }];
const EDITS_BAD = [{ t: 'c₂ × 0', f: (a: V2, _b: V2): [V2, V2] => [a, [0, 0]] }, { t: 'c₂ := c₁', f: (a: V2, _b: V2): [V2, V2] => [a, a] }, { t: 'flatten to x', f: (a: V2, b: V2): [V2, V2] => [[a[0], 0], [b[0], 0]] }];
const whichChanges = defineProbe<{ bad: number; oks: number[]; options: number[]; answer: number }, number>({
  id: 'linalg.column-operations/which-changes', concept: 'linalg.column-operations', pattern: 'pick-picture', prompt: 'Which edit can change the rank?', difficulty: 2,
  generate: (r) => ({ bad: r.int(0, 2), oks: r.shuffle([0, 1, 2, 3]).slice(0, 2), ...shuffled(r, 0, [1, 2]) }),
  scene: () => grid(2.6, arr([0, 0], [1, 0.5], 'x', 'c₁'), arr([0, 0], [-0.5, 1], 'y', 'c₂'), txt([-1.2, 2.2], 'rank 2', 'given')),
  widget: ({ bad, oks, options }) => {
    const c1: V2 = [1, 0.5], c2: V2 = [-0.5, 1];
    const cand = [EDITS_BAD[bad]!, EDITS_OK[oks[0]!]!, EDITS_OK[oks[1]!]!];
    return { k: 'choice', options: options.map((j) => { const e = cand[j]!, [a, b] = e.f(c1, c2); return scene2([-3.4, -2.6, 3.4, 3.2], { k: 'grid', step: 1, role: 'fixed' }, arr([0, 0], c1, 'fixed'), arr([0, 0], c2, 'fixed'), len2(a) > 1e-9 ? arr([0, 0], a, 'x') : dot2([0, 0], 'x'), len2(b) > 1e-9 ? arr([0, 0], b, 'y') : dot2([0, 0], 'y', undefined, 8), txt([0, 2.7], e.t, 'accent', 22)); }) };
  },
  truth: ({ answer }) => answer,
  reveal: () => [txt([0, -2.2], 'crushes: rank drops', 'truth', 16)],
  hints: () => [
    [ring([0.25, 0.75], 1.4)],
    [note([1.2, -1.6], 'undoable?')],
    [note([1.2, -2.2], 'undoable keeps rank')],
    [note([-1.2, -2.2], 'look for crushing')],
  ],
});

type ZCase = { cs: [V3, V3, V3]; rk: number; combo: [number, number, number] | null };
const zeroArrow = defineProbe<{ z: ZCase }, number>({
  id: 'linalg.column-operations/zero-arrow', concept: 'linalg.column-operations', pattern: 'count', prompt: 'What is the rank of [c₁ c₂ c₃]?', difficulty: 3,
  generate: (r) => {
    const c1 = r.pick<V3>([[1, 0, 0.5], [1, 0.5, 0], [0.5, 1, 0]]), c2 = r.pick<V3>([[0, 1, 0.5], [-0.5, 0, 1], [0, 0.5, 1]]);
    const kind = r.int(0, 4);
    const z: ZCase =
      kind === 0 ? { cs: [c1, c2, [0, 0, 0]], rk: 3, combo: null } :
      kind === 1 ? { cs: [c1, c2, add3(c1, c2)], rk: 2, combo: [1, 1, -1] } :
      kind === 2 ? { cs: [c1, c2, add3(c1, sc3(c2, -1))], rk: 2, combo: [1, -1, -1] } :
      kind === 3 ? { cs: [c1, c2, sc3(c1, 1.5)], rk: 2, combo: [1.5, 0, -1] } :
                   { cs: [c1, sc3(c1, -1), sc3(c1, 1.5)], rk: 1, combo: [1, 1, 0] };
    if (kind === 0) z.cs[2] = v3(add3(cross(c1, c2), sc3(c1, 0.3)));
    return { z };
  },
  scene: ({ z }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    arr3(O3, z.cs[0], 'x', 'c₁'), arr3(O3, z.cs[1], 'y', 'c₂'), arr3(O3, z.cs[2], 'z', 'c₃'),
  ], { distance: 6, target: [0, 0, 0.7], yaw: -0.7, pitch: 0.4 }),
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ z }) => z.rk,
  reveal: ({ z }) => [t3([0, 0, 1.9], `rank ${z.rk}`, 'truth')],
  hints: ({ z }) => {
    const [a, b] = z.cs;
    return [
      [ring3(z.cs[2], 0.18)],
      [note3([0, 0, 1.9], 'find a zero combo')],
      [arr3(O3, a, 'hint'), arr3(a, add3(a, b), 'hint', 'c₁ + c₂')],
      z.combo ? [note3([0, 0, 1.65], `${fx(z.combo[0])}c₁ ${z.combo[1] < 0 ? '−' : '+'} ${fx(Math.abs(z.combo[1]))}c₂ ${z.combo[2] < 0 ? '−' : '+'} ${fx(Math.abs(z.combo[2]))}c₃ = 0`), arr3(O3, sc3(a, z.combo[0]), 'hint'), arr3(sc3(a, z.combo[0]), add3(sc3(a, z.combo[0]), sc3(b, z.combo[1])), 'hint')] : [note3([0, 0, 1.65], 'no zero combo')],
    ];
  },
  misconceptions: [{ test: (p, { z }) => p === 3 && z.rk < 3, hint: () => [note3([0, 0, 2.1], 'one is a combo')] }],
});

// ═════════════ linalg.condition-number ═════════════
const condRatio = defineProbe<{ s1: number; s2: number; phi: number }, number>({
  id: 'linalg.condition-number/ellipse-ratio', concept: 'linalg.condition-number', pattern: 'set-value', prompt: 'What is the condition number?', difficulty: 2,
  generate: (r) => ({ s1: r.pick([2, 3, 4]), s2: r.pick([0.5, 1]), phi: r.int(0, 11) * 15 }),
  scene: ({ s1, s2, phi }) => grid(4.5, circ([0, 0], 1, 'fixed', true), ell(usv(phi, s1, s2, 20), 'given'), txt([-3, 4], 'κ = σmax / σmin', 'accent')),
  widget: () => ({ k: 'value', min: 1, max: 10, step: 0.5, display: 'slider', start: 1 }),
  truth: ({ s1, s2, phi }) => { const S = svd(usv(phi, s1, s2, 20)).S; return Math.round((S[0]! / S[1]!) * 2) / 2; },
  reveal: ({ s1, s2, phi }) => [seg([0, 0], sc2(unit(phi * DEG), s1), 'truth', 3, false, fx(s1)), seg([0, 0], sc2(unit(phi * DEG + PI / 2), s2), 'truth', 3, false, fx(s2)), txt([3, -4], `${fx(s1)} ÷ ${fx(s2)} = ${fx(s1 / s2)}`, 'truth', 22)],
  hints: ({ s1, s2, phi }) => [
    [ring(sc2(unit(phi * DEG), s1), 0.4), ring(sc2(unit(phi * DEG + PI / 2), s2), 0.35)],
    [note([3, -3.3], 'long ÷ short')],
    [seg([0, 0], sc2(unit(phi * DEG), s1), 'hint', 3), seg([0, 0], sc2(unit(phi * DEG + PI / 2), s2), 'hint', 3)],
    [note(add2(sc2(unit(phi * DEG), s1 / 2), [0, 0.4]), `long ${fx(s1)}`)],
  ],
  misconceptions: [
    { test: (p, { s1, s2 }) => Math.abs(p - (s1 - s2)) < 0.2, hint: () => [note([-3, -4], 'ratio, not gap')] },
    { test: (p, { s1 }) => p === s1, hint: () => [note([-3, -4], 'divide by short')] },
  ],
});

const makeCircle = defineProbe<{ c1: V2; start: V2 }, V2>({
  id: 'linalg.condition-number/make-circle', concept: 'linalg.condition-number', pattern: 'place-vector', prompt: 'Drag Ae₂ so the circle stays round.', difficulty: 2,
  generate: (r) => { const c1 = r.pick<V2>([[2, 1], [1, 2], [2, 0], [0, 2], [2, -1], [-1, 2], [1.5, 1.5]]); return { c1, start: sc2(ap(R(r.pick([35, -35, 145])), c1), 0.6) }; },
  scene: ({ c1 }) => grid(3.4, circ([0, 0], 1, 'fixed', true), arr([0, 0], c1, 'x', 'Ae₁'), txt([-2, 3], 'want κ = 1', 'accent')),
  widget: ({ start }) => ({ k: 'vector', from: [0, 0], start: [Math.round(start[0] * 2) / 2, Math.round(start[1] * 2) / 2], snap: 0.5 }),
  tolerance: 0.2,
  truth: ({ c1 }) => perp(c1),
  judge: (p, { c1 }) => { const e = Math.min(Math.hypot(p[0] - perp(c1)[0], p[1] - perp(c1)[1]), Math.hypot(p[0] + perp(c1)[0], p[1] + perp(c1)[1])); return { ok: e <= 0.2, err: e }; },
  reveal: ({ c1 }) => [truthArrow([0, 0], perp(c1), 'Ae₂'), circ([0, 0], len2(c1), 'truth'), txt([2, -3], 'κ = 1', 'truth')],
  hints: ({ c1 }) => [
    [ring(c1, 0.4)],
    [note([2, -2.4], 'same length, square')],
    [circ([0, 0], len2(c1), 'hint', true)],
    [rightMark([0, 0], c1, 0.35), lineThru(perp(c1), 'hint', 3.4)],
  ],
  misconceptions: [{ test: (p, { c1 }) => Math.abs(p[0] * c1[1] - p[1] * c1[0]) < 0.4, hint: () => [note([-2, -3], 'parallel flattens it')] }],
});

const sensitive = defineProbe<{ ks: number[]; sizes: number[]; phis: number[]; options: number[]; answer: number }, number>({
  id: 'linalg.condition-number/most-sensitive', concept: 'linalg.condition-number', pattern: 'pick-picture', prompt: 'Whose solutions are most sensitive?', difficulty: 2,
  generate: (r) => ({ ks: [r.pick([8, 10]), 1, r.pick([2, 3]), r.pick([2, 1.5])], sizes: [r.pick([1.6, 2]), r.pick([0.6, 2.8]), r.pick([2.8, 3]), 1.2], phis: [0, 1, 2, 3].map(() => r.int(0, 11) * 15), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: () => scene2([-3, -2, 3, 2], txt([0, 1], 'small error in b', 'given'), txt([0, 0.1], '→ how big in x?', 'accent'), txt([0, -1], 'Ax = b', 'fixed')),
  widget: ({ ks, sizes, phis, options }) => ({ k: 'choice', options: options.map((j) => grid(3.4, circ([0, 0], 1, 'fixed', true), ell(usv(phis[j]!, sizes[j]!, sizes[j]! / ks[j]!, 0), 'accent'))) }),
  truth: ({ answer }) => answer,
  reveal: ({ ks }) => [txt([0, -1.7], `κ = ${ks[0]}`, 'truth')],
  hints: () => [
    [note([-1.8, -1.7], 'compare shapes')],
    [note([1.8, -1.7], 'not size: ratio')],
    [note([0, 1.7], 'long ÷ short')],
    [note([0, -1.7], 'thinnest one')],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 2, hint: () => [note([0, 1.7], 'big ≠ uneven')] }],
});

// ═════════════ linalg.svd-ellipsoid ═════════════
const longTip = defineProbe<{ A: Mx }, V2>({
  id: 'linalg.svd-ellipsoid/long-tip', concept: 'linalg.svd-ellipsoid', pattern: 'place-point', prompt: 'Where is the tip of the long axis?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const A = usv(r.int(0, 11) * 15, r.pick([2, 2.5, 3]), r.pick([0.5, 1]), r.int(0, 11) * 15 + 20);
      const s = svd(A).S[0]!, cols = [ap(A, [1, 0]), ap(A, [0, 1])];
      if (Math.max(...cols.map(len2)) > s - 0.35) continue;
      return { A };
    }
  },
  scene: ({ A }) => grid(3.6, circ([0, 0], 1, 'fixed', true),
    { k: 'dots', pts: Array.from({ length: 8 }, (_, k) => unit((k * PI) / 4)), role: 'fixed', size: 4 },
    { k: 'dots', pts: Array.from({ length: 8 }, (_, k) => ap(A, unit((k * PI) / 4))), role: 'given', size: 6 },
    arr([0, 0], ap(A, [1, 0]), 'x', 'Ae₁'), arr([0, 0], ap(A, [0, 1]), 'y', 'Ae₂'), txt([-2.2, 3.2], 'circle → ellipse')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  tolerance: 0.25,
  truth: ({ A }) => { const { U, S } = svd(A); return sc2([U[0]![0]!, U[1]![0]!], S[0]!); },
  judge: (p, { A }) => { const { U, S } = svd(A), t = sc2([U[0]![0]!, U[1]![0]!], S[0]!); const e = Math.min(len2(sub2(p, t)), len2(add2(p, t))); return { ok: e <= 0.25, err: e }; },
  reveal: ({ A }) => { const { U, S } = svd(A); return [ell(A, 'truth'), truthArrow([0, 0], sc2([U[0]![0]!, U[1]![0]!], S[0]!), 'σ₁u₁')]; },
  hints: ({ A }) => {
    const pts = Array.from({ length: 8 }, (_, k) => ap(A, unit((k * PI) / 4))), far = pts.reduce((m, p) => (len2(p) > len2(m) ? p : m));
    const { U } = svd(A);
    return [[ring(far, 0.45)], [note([-2.2, -3.2], 'ellipse through dots')], [ell(A, 'hint', [0, 0], 1, true)], [lineThru([U[0]![0]!, U[1]![0]!], 'hint', 4)]];
  },
  misconceptions: [{ test: (p, { A }) => near(p, ap(A, [1, 0]), 0.25) || near(p, ap(A, [0, 1]), 0.25), hint: () => [note([2.2, -3.2], 'columns aren’t axes')] }],
});

const shortAxis = defineProbe<{ s1: number; s2: number; phi: number; sg: number }, number>({
  id: 'linalg.svd-ellipsoid/short-axis', concept: 'linalg.svd-ellipsoid', pattern: 'set-value', prompt: 'How long is the short semi-axis?', difficulty: 2,
  generate: (r) => ({ s1: r.pick([2, 2.5, 3]), s2: r.pick([0.5, 1, 1.5]), phi: r.pick([15, 30, 45, 60, 120, 135]), sg: r.sign() }),
  scene: ({ s1, s2, phi, sg }) => {
    const a = sc2(unit(phi * DEG), s1), b = sc2(unit(phi * DEG + (sg * PI) / 2), s2);
    return grid(3.4, circ([0, 0], 1, 'fixed', true), arr([0, 0], a, 'x', 'Ae₁'), arr([0, 0], b, 'y', 'Ae₂'), rightMark([0, 0], a, 0.3, 'given'), txt([-2, 3], 'columns ⟂', 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, display: 'slider', start: 0 }),
  truth: ({ s1, s2, phi, sg }) => Math.round(svd(fromColsV(sc2(unit(phi * DEG), s1), sc2(unit(phi * DEG + (sg * PI) / 2), s2))).S[1]! * 4) / 4,
  reveal: ({ s1, s2, phi, sg }) => [ell(fromColsV(sc2(unit(phi * DEG), s1), sc2(unit(phi * DEG + (sg * PI) / 2), s2)), 'truth'), txt([2, -3], `short = ${fx(s2)}`, 'truth')],
  hints: ({ s1, s2, phi, sg }) => {
    const b = sc2(unit(phi * DEG + (sg * PI) / 2), s2);
    return [
      [ring(b, 0.35)],
      [note([2, -2.4], '⟂ columns = axes')],
      [ell(fromColsV(sc2(unit(phi * DEG), s1), b), 'hint', [0, 0], 1, true)],
      Array.from({ length: Math.round(s2 / 0.5) + 1 }, (_, k) => mark(sc2(dir2(b), k * 0.5))),
    ];
  },
  misconceptions: [{ test: (p, { s1 }) => p === s1, hint: () => [note([-2, -3], 'the short one')] }],
});
function fromColsV(a: V2, b: V2): Mx { return [[a[0], b[0]], [a[1], b[1]]]; }

const rankOneImg = defineProbe<{ u: V2; k: number; options: number[]; answer: number }, number>({
  id: 'linalg.svd-ellipsoid/rank-one', concept: 'linalg.svd-ellipsoid', pattern: 'pick-picture', prompt: 'What does the disc become?', difficulty: 2,
  generate: (r) => ({ u: r.pick<V2>([[1, 1], [1, -1], [1, 0.5], [0.5, 1], [-1, 0.5]]), k: r.pick([0.5, -1, 1, -0.5]), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: ({ u, k }) => grid(3, { k: 'circle', c: [0, 0], r: 1, role: 'fixed', fill: true }, arr([0, 0], u, 'x', 'Ae₁'), arr([0, 0], sc2(u, k), 'y', 'Ae₂')),
  widget: ({ u, k, options }) => {
    const A = fromColsV(u, sc2(u, k)), s = svd(A).S[0]!, d = dir2(u);
    const cand: El2[] = [seg(sc2(d, -s), sc2(d, s), 'accent', 5), seg(sc2(perp(d), -s), sc2(perp(d), s), 'accent', 5), ell(fromColsV(sc2(d, s), sc2(perp(d), 0.35)), 'accent'), { k: 'circle', c: [0, 0], r: s, role: 'accent', fill: true }];
    return { k: 'choice', options: options.map((j) => grid(3, circ([0, 0], 1, 'fixed', true), cand[j]!)) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ u, k }) => { const s = svd(fromColsV(u, sc2(u, k))).S[0]!, d = dir2(u); return [seg(sc2(d, -s), sc2(d, s), 'truth', 5), txt([1.6, -2.5], 'σ₂ = 0: flat', 'truth')]; },
  hints: ({ u, k }) => [
    [ring(u, 0.35), ring(sc2(u, k), 0.35)],
    [note([1.6, -2.5], 'columns in line')],
    [lineThru(u, 'hint', 3)],
    [note([-1.6, 2.5], 'σ₂ = 0')],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 2, hint: () => [note([-1.6, -2.5], 'zero width')] }],
});

// ═════════════ linalg.svd-subspaces ═════════════
const nullDir = defineProbe<{ c1: V2; k: number }, number>({
  id: 'linalg.svd-subspaces/null-direction', concept: 'linalg.svd-subspaces', pattern: 'set-angle', prompt: 'Aim the input that A sends to 0.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const c1 = r.pick<V2>([[1, 1], [2, 1], [1, -1], [-1, 2], [2, 0], [1, 2]]), k = r.pick([-2, -1, -0.5, 0.5, 1, 2]);
      if (lineDiff(ang([k, -1]), ang(c1)) < 15 * DEG || Math.max(...sc2(c1, k).map(Math.abs)) > 2.6) continue;
      return { c1, k };
    }
  },
  scene: ({ c1, k }) => grid(3.2, lineThru(c1, 'fixed', 5), txt(sc2(dir2(c1), -2.4), 'image line', 'fixed', 14), arr([0, 0], c1, 'x', 'Ae₁'), arr([0, 0], sc2(c1, k), 'y', 'Ae₂')),
  widget: ({ c1 }) => ({ k: 'angle', center: [0, 0], radius: 2.2, start: ang(c1) }),
  truth: ({ k }) => wrap(ang([k, -1])),
  judge: (p, { k }) => { const e = lineDiff(p, ang([k, -1])); return { ok: e <= 8 * DEG, err: e }; },
  reveal: ({ k }) => [lineThru([k, -1], 'truth', 2.8, [0, 0], false, 3), txt([1.8, -2.8], `x = (${fx(k)}, −1)`, 'truth')],
  hints: ({ c1, k }) => [
    [ring(c1, 0.35), ring(sc2(c1, k), 0.35)],
    [note([1.6, -2.8], 'x₁Ae₁ + x₂Ae₂ = 0')],
    [note([-1.6, -2.8], `Ae₂ = ${fx(k)}·Ae₁`)],
    [arr([0, 0], sc2(c1, k), 'hint', `${fx(k)}Ae₁`), arr(sc2(c1, k), [0, 0], 'hint', '− Ae₂')],
  ],
  misconceptions: [{ test: (p, { c1 }) => lineDiff(p, ang(c1)) < 10 * DEG, hint: () => [note([-1.6, 2.8], 'that’s the output')] }],
});

const SUBS = ['column space', 'left null', 'row space', 'null space'];
const matchSubs = defineProbe<{ th: number; ph: number; shown: number[] }, number[]>({
  id: 'linalg.svd-subspaces/match', concept: 'linalg.svd-subspaces', pattern: 'order-steps', prompt: 'Match u₁, u₂, v₁, v₂ to subspaces.', difficulty: 3,
  generate: (r) => ({ th: r.int(0, 11) * 15, ph: r.int(0, 11) * 15, shown: scramble(r, 4) }),
  scene: ({ th, ph }) => {
    const v1 = unit(th * DEG), v2_ = perp(v1), u1 = unit(ph * DEG), u2 = perp(u1), L: V2 = [-4.5, 0], Rr: V2 = [4.5, 0];
    return scene2([-8.4, -3.6, 8.4, 4],
      ...panelGrid(L, 3), arr(L, add2(L, sc2(v1, 2)), 'given', 'v₁'), arr(L, add2(L, sc2(v2_, 2)), 'given', 'v₂'), txt([-4.5, 3.5], 'input'),
      ...panelGrid(Rr, 3), lineThru(u1, 'accent', 3, Rr, false, 4), arr(Rr, add2(Rr, sc2(u1, 2)), 'given', 'u₁'), arr(Rr, add2(Rr, sc2(u2, 2)), 'given', 'u₂'), txt([4.5, 3.5], 'output'),
      txt([6.6, -3.2], 'image of A', 'accent', 14), txt([-4.5, -3.2], 'A v₂ = 0', 'accent', 15),
      arr([-1.1, 0], [1.1, 0], 'accent'), txt([0, 0.5], 'A', 'accent', 22),
      txt([0, -1.6], '1 u₁ · 2 u₂', 'fixed', 15), txt([0, -2.3], '3 v₁ · 4 v₂', 'fixed', 15));
  },
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((j) => SUBS[j]!) }),
  truth: ({ shown }) => orderTruth(shown),
  reveal: () => [txt([0, 3.4], 'u₁ col · u₂ left-null', 'truth', 15), txt([0, 2.7], 'v₁ row · v₂ null', 'truth', 15)],
  hints: ({ th, ph }) => [
    [ring(add2([-4.5, 0], sc2(perp(unit(th * DEG)), 2)), 0.4)],
    [note([-4.5, -2.5], 'v₂ ↦ 0: null')],
    [ring(add2([4.5, 0], sc2(unit(ph * DEG), 2)), 0.4), note([4.5, -2.5], 'u₁ on the image')],
    [note([4.5, -1.9], 'u₂ ⟂ image')],
  ],
});

const countNull = defineProbe<{ m: number; nn: number; rk: number }, number>({
  id: 'linalg.svd-subspaces/count-null', concept: 'linalg.svd-subspaces', pattern: 'count', prompt: 'How many V columns span the null space?', difficulty: 2,
  generate: (r) => { const m = r.int(2, 5), nn = r.int(2, 5); const rk = r.int(1, Math.min(m, nn - 1)); return { m, nn, rk }; },
  scene: ({ m, nn, rk }) => {
    const els: El2[] = [];
    for (let i = 0; i < m; i++) for (let j = 0; j < nn; j++) {
      const x = j * 0.9, y = -i * 0.9;
      els.push({ k: 'polyline', pts: [[x, y], [x + 0.85, y], [x + 0.85, y - 0.85], [x, y - 0.85]], closed: true, role: 'fixed', width: 1 });
      els.push(txt([x + 0.42, y - 0.42], i === j && i < rk ? `σ${'₁₂₃₄₅'[i]}` : '0', i === j && i < rk ? 'given' : 'fixed', 15));
    }
    for (let j = 0; j < nn; j++) els.push(txt([j * 0.9 + 0.42, 0.5], `v${'₁₂₃₄₅'[j]}`, 'accent', 15));
    return scene2([-2.6, -5.2, 9.4, 1.8], ...els, txt([-1.4, -1.8], 'Σ', 'given', 30), txt([7.2, 0.4], `${m}×${nn}, rank ${rk}`, 'given', 18));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ nn, rk }) => nn - rk,
  reveal: ({ m, nn, rk }) => Array.from({ length: nn - rk }, (_, k): El2 => ({ k: 'polyline', pts: [[(rk + k) * 0.9, 0.85], [(rk + k) * 0.9 + 0.85, 0.85], [(rk + k) * 0.9 + 0.85, -m * 0.9], [(rk + k) * 0.9, -m * 0.9]], closed: true, role: 'truth', width: 3 })).concat([txt([7.2, -3.2], `${nn} − ${rk} = ${nn - rk}`, 'truth', 22)]),
  hints: ({ m, nn, rk }) => [
    [ring([(rk - 0.5) * 0.9, -(rk - 0.5) * 0.9], 0.6)],
    [note([7.2, -1.0], 'σ = 0 → crushed')],
    [note([7.2, -1.8], `${nn} v’s in all`)],
    Array.from({ length: rk }, (_, k): El2 => ({ k: 'polyline', pts: [[k * 0.9, 0.85], [k * 0.9 + 0.85, 0.85], [k * 0.9 + 0.85, -m * 0.9], [k * 0.9, -m * 0.9]], closed: true, role: 'hint', width: 2 })),
  ],
  misconceptions: [
    { test: (p, { m, rk, nn }) => p === m - rk && m !== nn, hint: () => [note([7.2, -4.4], 'V: input side')] },
    { test: (p, { rk }) => p === rk, hint: () => [note([7.2, -4.4], 'those survive')] },
  ],
});

// ═════════════ linalg.subspace-intersection ═════════════
const NORMALS: V3[] = [[0, 0, 1], [1, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 1], [0, 1, 1], [1, -1, 0], [0, 1, -1]];
const distToLine = (p: readonly number[], d: V3) => { const u = normalize(d), t = dot(p, u); return Math.hypot(p[0]! - u[0]! * t, p[1]! - u[1]! * t, p[2]! - u[2]! * t); };
const commonLine = defineProbe<{ n1: V3; n2: V3 }, V3>({
  id: 'linalg.subspace-intersection/common-line', concept: 'linalg.subspace-intersection', pattern: 'place-point', prompt: 'Place a point on both planes (not 0).', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [a, b] = r.shuffle([...NORMALS]).slice(0, 2) as [V3, V3];
      const d = cross(a, b);
      if (Math.hypot(...d) < 0.5 || distToLine([1.2, -1.2, 1.2], d) < 0.5) continue;
      return { n1: v3(normalize(a)), n2: v3(normalize(b)) };
    }
  },
  scene: ({ n1, n2 }) => scene3([
    { k: 'plane3', point: O3, normal: n1, size: 3, role: 'given', opacity: 0.22 },
    { k: 'plane3', point: O3, normal: n2, size: 3, role: 'accent', opacity: 0.22 },
    { k: 'point3', at: O3, role: 'fixed', size: 0.05 },
  ], { distance: 6, target: [0, 0, 0], pitch: 0.5 }),
  widget: ({ n1, n2 }) => { const d = cross(n1, n2); const cands: V3[] = [[1.2, 1.2, 1.4], [-1.2, 1.2, 1.4], [1.2, -1.2, -1.4]]; return { k: 'point3', start: cands.find((c) => distToLine(c, v3(d)) > 0.8) ?? [0, 0, 1.5] }; },
  truth: ({ n1, n2 }) => { const d = normalize(cross(n1, n2)); const s = d[2]! < -1e-9 || (Math.abs(d[2]!) < 1e-9 && d[0]! + d[1]! < 0) ? -1.2 : 1.2; return v3(sc3(d, s)); },
  judge: (p, { n1, n2 }) => { const e = distToLine(p, v3(cross(n1, n2))); return { ok: e <= 0.25 && Math.hypot(...p) >= 0.5, err: e + (Math.hypot(...p) < 0.5 ? 1 : 0) }; },
  reveal: ({ n1, n2 }) => [{ k: 'axis3', point: O3, dir: v3(cross(n1, n2)), length: 4, role: 'truth' }, t3(v3(sc3(normalize(cross(n1, n2)), 1.7)), 'shared line', 'truth')],
  hints: ({ n1, n2 }) => {
    const d = v3(normalize(cross(n1, n2)));
    return [
      [ring3(O3, 0.2)],
      [note3([0, 0, 1.9], 'on both sheets')],
      [arr3(O3, n1, 'hint', 'n₁'), arr3(O3, n2, 'hint', 'n₂'), note3([0, 0, 1.6], '⟂ to both n')],
      [{ k: 'segment3', a: O3, b: sc3(d, 0.5), role: 'hint', width: 4 }],
    ];
  },
});

type ICase = { kind: 'pp' | 'same' | 'lin' | 'lout'; n: V3; d: V3 };
const interDim = defineProbe<{ c: ICase }, number>({
  id: 'linalg.subspace-intersection/dimension', concept: 'linalg.subspace-intersection', pattern: 'count', prompt: 'What is the dimension of the intersection?', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(['pp', 'pp', 'same', 'lin', 'lout'] as const), n = v3(normalize(r.pick(NORMALS)));
    const inPlane = v3(normalize(cross(n, Math.abs(n[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0])));
    const other = v3(normalize(r.pick(NORMALS.filter((m) => Math.hypot(...cross(m, n)) > 0.5))));
    return { c: { kind, n, d: kind === 'pp' ? other : kind === 'lin' ? inPlane : kind === 'lout' ? v3(normalize(add3(n, sc3(inPlane, 0.7)))) : n } };
  },
  scene: ({ c }) => scene3([
    { k: 'plane3', point: O3, normal: c.n, size: 3, role: 'given', opacity: 0.2 },
    c.kind === 'pp' ? { k: 'plane3', point: O3, normal: c.d, size: 3, role: 'accent', opacity: 0.2 } :
      c.kind === 'same' ? { k: 'plane3', point: O3, normal: c.n, size: 2.2, role: 'accent', opacity: 0.35 } :
        { k: 'axis3', point: O3, dir: c.d, length: 3.6, role: 'accent' },
    c.kind === 'lin' || c.kind === 'lout' ? { k: 'segment3', a: sc3(c.d, -1.8), b: sc3(c.d, 1.8), role: 'accent', width: 3 } : null,
    { k: 'point3', at: O3, role: 'fixed', size: 0.05 },
    t3([0, 0, 2], c.kind === 'pp' || c.kind === 'same' ? 'plane ∩ plane' : 'plane ∩ line'),
  ].filter(Boolean) as El3[], { distance: 6, target: [0, 0, 0], pitch: 0.45 }),
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: ({ c }) => ({ pp: 1, same: 2, lin: 1, lout: 0 })[c.kind],
  reveal: ({ c }) => [c.kind === 'pp' ? { k: 'axis3', point: O3, dir: v3(cross(c.n, c.d)), length: 4, role: 'truth' } : c.kind === 'same' ? { k: 'plane3', point: O3, normal: c.n, size: 3.2, role: 'truth', opacity: 0.25 } : c.kind === 'lin' ? { k: 'axis3', point: O3, dir: c.d, length: 4, role: 'truth' } : { k: 'point3', at: O3, role: 'truth', size: 0.1 },
    t3([0, 0, -0.6], `dim ${({ pp: 1, same: 2, lin: 1, lout: 0 })[c.kind]}`, 'truth')],
  hints: ({ c }) => [
    [ring3(O3, 0.25)],
    [note3([0, 0, 1.6], 'shared directions?')],
    [note3([0, 0, 1.25], c.kind === 'pp' || c.kind === 'same' ? 'at most 2' : 'at most 1')],
    c.kind === 'lout' ? [note3([0, 0, -0.5], 'line pokes through')] : c.kind === 'same' ? [note3([0, 0, -0.5], 'same plane?')] : [arr3(O3, v3(sc3(normalize(c.kind === 'pp' ? cross(c.n, c.d) : c.d), 1.2)), 'hint', 'shared')],
  ],
});

const tiltPlane = defineProbe<{ al: number; be: number }, number>({
  id: 'linalg.subspace-intersection/tilt', concept: 'linalg.subspace-intersection', pattern: 'set-angle', prompt: 'Tilt plane 2 until they share a plane.', difficulty: 1,
  generate: (r) => { const al = r.pick([25, 40, 55, 70, 110, 125, 140, 155]); let be = r.pick([0, 90, 170]); if (Math.abs(be - al) < 30) be = (be + 90) % 180; return { al, be }; },
  scene: ({ al }) => scene2([-3.4, -2.6, 3.4, 2.8],
    seg(sc2(unit(al * DEG), -3), sc2(unit(al * DEG), 3), 'given', 5), txt(sc2(unit(al * DEG), 2.4), 'plane 1', 'given', 15),
    arr([0, 0], sc2(unit(al * DEG + PI / 2), 1.2), 'given', 'n₁'),
    circ([0, 0], 0.16, 'accent'), dot2([0, 0], 'accent', undefined, 3), txt([0.9, -0.45], 'shared line', 'accent', 14),
    txt([-1.5, 2.5], 'edge-on view', 'fixed', 14)),
  widget: ({ be }) => ({ k: 'angle', center: [0, 0], radius: 2.4, start: be * DEG }),
  truth: ({ al }) => al * DEG,
  judge: (p, { al }) => { const e = lineDiff(p, al * DEG); return { ok: e <= 6 * DEG, err: e }; },
  reveal: ({ al }) => [seg(sc2(unit(al * DEG), -2.6), sc2(unit(al * DEG), 2.6), 'truth', 3), txt([1.6, 2.3], 'intersection: plane', 'truth', 15)],
  hints: ({ al }) => [
    [ring(sc2(unit(al * DEG + PI / 2), 1.2), 0.35)],
    [note([1.6, 2.3], 'n₂ must match n₁')],
    [wedge(al * DEG - 0.35, al * DEG + 0.35, 2.4), wedge(al * DEG + PI - 0.35, al * DEG + PI + 0.35, 2.4)],
    [rightMark([0, 0], unit(al * DEG + PI / 2), 0.35)],
  ],
});

// ═════════════ linalg.block-triangular-det ═════════════
/** A matrix drawn cell by cell in world units (top-left corner at `at`), so blocks can be outlined. */
function cells(at: P2, M: readonly (readonly (number | string)[])[], cw = 1, role: (i: number, j: number) => Role = () => 'given'): El2[] {
  const out: El2[] = [];
  M.forEach((row, i) => row.forEach((x, j) => out.push(txt([at[0]! + (j + 0.5) * cw, at[1]! - (i + 0.5) * cw], typeof x === 'number' ? fx(x) : x, role(i, j), 20))));
  const h = M.length * cw, w = (M[0]?.length ?? 1) * cw;
  out.push({ k: 'polyline', pts: [[at[0]! + 0.15, at[1]!], [at[0]!, at[1]!], [at[0]!, at[1]! - h], [at[0]! + 0.15, at[1]! - h]], role: 'given', width: 2 });
  out.push({ k: 'polyline', pts: [[at[0]! + w - 0.15, at[1]!], [at[0]! + w, at[1]!], [at[0]! + w, at[1]! - h], [at[0]! + w - 0.15, at[1]! - h]], role: 'given', width: 2 });
  return out;
}
const box = (x0: number, y0: number, x1: number, y1: number, role: Role = 'fixed', fill = false, width = 1.5, dash = false): El2 => ({ k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, role, fill, width, dash });
const smallDetMat = (r: import('../kit.ts').Rng) => intMat(r, -2, 2, (A) => [1, 2, 3].includes(Math.abs(det(A))));
const blockDet = defineProbe<{ B1: Mx; B2: Mx; X: Mx }, number>({
  id: 'linalg.block-triangular-det/blocks', concept: 'linalg.block-triangular-det', pattern: 'set-value', prompt: 'What is the determinant of the whole matrix?', difficulty: 2,
  generate: (r) => ({ B1: smallDetMat(r), B2: smallDetMat(r), X: [[r.int(-3, 3), r.int(-3, 3)], [r.int(-3, 3), r.int(-3, 3)]] }),
  scene: ({ B1, B2, X }) => {
    const M = [[...B1[0]!, ...X[0]!], [...B1[1]!, ...X[1]!], [0, 0, ...B2[0]!], [0, 0, ...B2[1]!]];
    return scene2([-1, -5, 9.5, 1.2],
      box(0, 0, 2, -2, 'accent', true), box(2, -2, 4, -4, 'accent', true), box(0, -2, 2, -4, 'fixed', false, 1.5, true), box(2, 0, 4, -2, 'fixed', false, 1.5, true),
      ...cells([0, 0], M, 1, (i, j) => (i >= 2 && j < 2 ? 'fixed' : (i < 2) === (j < 2) ? 'given' : 'fixed')),
      txt([1, 0.6], 'B₁', 'accent'), txt([3, -4.5], 'B₂', 'accent'), txt([3, 0.6], 'X', 'fixed'), txt([6.8, -0.6], 'det = ?', 'accent', 24));
  },
  widget: () => ({ k: 'value', min: -9, max: 9, step: 1, display: 'slider', start: 0 }),
  truth: ({ B1, B2, X }) => Math.round(det([[...B1[0]!, ...X[0]!], [...B1[1]!, ...X[1]!], [0, 0, ...B2[0]!], [0, 0, ...B2[1]!]])),
  reveal: ({ B1, B2 }) => [txt([6.8, -2], `${fx(det(B1))} × ${fx(det(B2))} = ${fx(det(B1) * det(B2))}`, 'truth', 22)],
  hints: ({ B1 }) => [
    [ring([1, -3], 1.1)],
    [note([6.8, -1.4], 'X doesn’t matter')],
    [note([6.8, -2.6], 'multiply block dets')],
    [note([6.8, -3.4], `det B₁ = ${fx(det(B1))}`)],
  ],
  misconceptions: [{ test: (p, { B1, B2 }) => p === Math.round(det(B1) + det(B2)) && det(B1) * det(B2) !== det(B1) + det(B2), hint: () => [note([6.8, -4.3], 'multiply, not add')] }],
});

const shearSame = defineProbe<{ a: number; d: number; x1: number; x2: number; options: number[]; answer: number }, number>({
  id: 'linalg.block-triangular-det/upper-right', concept: 'linalg.block-triangular-det', pattern: 'pick-picture', prompt: 'Which is the image for the new x?', difficulty: 2,
  generate: (r) => ({ a: r.pick([1, 1.5, 2]), d: r.pick([1, 1.5]), x1: r.pick([0, 0.5]), x2: r.pick([1.5, 2, -1]), ...shuffled(r, 0, [1, 2]) }),
  scene: ({ a, d, x1, x2 }) => scene2([-2.6, -1, 7.4, 4],
    { k: 'grid', step: 0.5, role: 'fixed', axes: true },
    unitSq(), ...square([[a, x1], [0, d]]),
    ...cells([4, 3.6], [[a, `x = ${fx(x1)}`], [0, d]], 1.3, (i, j) => (i === 0 && j === 1 ? 'accent' : i === 1 && j === 0 ? 'fixed' : 'given')),
    txt([5.3, 0.4], `now x = ${fx(x2)}`, 'accent', 22)),
  widget: ({ a, d, x2, options }) => {
    const cand: Mx[] = [[[a, x2], [0, d]], [[a, x2], [0, d + 1]], [[a + 1, x2], [0, d]]];
    return { k: 'choice', options: options.map((j) => scene2([-1.6, -0.6, 5.4, 3.2], { k: 'grid', step: 0.5, role: 'fixed' }, unitSq(), ...square(cand[j]!))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ a, d, x2 }) => [...square([[a, x2], [0, d]], [0, 0], 'truth'), txt([5.3, -0.4], `area ${fx(a * d)} still`, 'truth')],
  hints: ({ a, d, x1, x2 }) => [
    [ring([5.95, 2.95], 0.6)],
    [note([-1.3, 3.5], 'x slides the top')],
    [note([-1.3, 2.9], 'base, height same')],
    [nudge([x1 + 0.5 * a, d + 0.3], [x2 + 0.5 * a, d + 0.3], 'slide')],
  ],
});

type BT = 0 | 1 | 2;
const BTD = [1, -1, 4];
function blockIcon(c: V2, t: BT, th: number): El2[] {
  const L = t === 2 ? 0.85 : 0.5, x = sc2(unit(th), L), y = sc2(unit(th + (t === 1 ? -PI / 2 : PI / 2)), L);
  return [arr(c, add2(c, x), 'x', undefined, 3), arr(c, add2(c, y), 'y', undefined, 3), dot2(c, 'given', undefined, 3)];
}
const rotRot = defineProbe<{ t1: BT; t2: BT; a1: number; a2: number }, number>({
  id: 'linalg.block-triangular-det/rot-rot', concept: 'linalg.block-triangular-det', pattern: 'set-value', prompt: 'Determinant of [B₁ X; 0 B₂]?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const t1 = r.pick([0, 0, 1, 2] as const), t2 = r.pick([0, 1, 1, 2] as const);
      if (t1 === 0 && t2 === 0) continue;
      return { t1, t2, a1: r.int(1, 7) * 45 * DEG - 0.4, a2: r.int(1, 7) * 45 * DEG + 0.3 };
    }
  },
  scene: ({ t1, t2, a1, a2 }) => scene2([-1, -5.2, 10, 1.4],
    box(0, 0, 2.4, -2.4, 'accent', true), box(2.4, -2.4, 4.8, -4.8, 'accent', true), box(2.4, 0, 4.8, -2.4), box(0, -2.4, 2.4, -4.8),
    ...blockIcon([1.2, -1.2], t1, a1), ...blockIcon([3.6, -3.6], t2, a2),
    txt([3.6, -1.2], 'X', 'fixed', 30), txt([1.2, -3.6], '0', 'fixed', 30),
    txt([1.2, 0.6], 'B₁', 'accent'), txt([3.6, -5.0], 'B₂', 'accent'),
    txt([7.6, 0.6], 'red → green:', 'fixed', 15), txt([7.6, 0.0], 'CCW = turn', 'fixed', 15), txt([7.6, -0.6], 'CW = mirror', 'fixed', 15)),
  widget: () => ({ k: 'value', min: -16, max: 16, step: 1, display: 'slider', start: 0 }),
  truth: ({ t1, t2 }) => BTD[t1]! * BTD[t2]!,
  reveal: ({ t1, t2 }) => [txt([7.4, -3.2], `${fx(BTD[t1]!)} × ${fx(BTD[t2]!)} = ${fx(BTD[t1]! * BTD[t2]!)}`, 'truth', 22)],
  hints: ({ t1, t2 }) => [
    [ring([1.2, -3.6], 1)],
    [note([7.4, -1.6], 'X ignored')],
    [note([7.4, -2.3], 'turn: det 1')],
    [note([1.2, -2.0], `det ${fx(BTD[t1]!)}`), note([3.6, -4.4], `det ${fx(BTD[t2]!)}`)],
  ],
  misconceptions: [{ test: (p, { t1, t2 }) => p === -BTD[t1]! * BTD[t2]!, hint: () => [note([7.4, -4.2], 'count the mirrors')] }],
});

// ═════════════ linalg.positive-semidefinite ═════════════
const zeroValley = defineProbe<{ phi: number }, V3>({
  id: 'linalg.positive-semidefinite/zero-valley', concept: 'linalg.positive-semidefinite', pattern: 'place-point', prompt: 'Mark a nonzero point where q = 0.', difficulty: 2,
  generate: (r) => ({ phi: r.int(0, 11) * 30 * DEG + 15 * DEG }),
  scene: ({ phi }) => { const a = unit(phi); return scene3([{ k: 'floor', size: 4, step: 0.5 }, ...surf((x, y) => 0.6 * (a[0] * x + a[1] * y) ** 2, 1.5, 'given', a), t3([0, 0, 1.9], 'q = (a·x)²')], { distance: 6, target: [0, 0, 0.4], pitch: 0.55 }); },
  widget: () => ({ k: 'point3', start: [0, 0, 1.4] }),
  truth: ({ phi }) => { const w = perp(unit(phi)); return [w[0] * 1.2, w[1] * 1.2, 0]; },
  judge: (p, { phi }) => { const a = unit(phi), off = Math.abs(a[0] * p[0] + a[1] * p[1]), e = Math.max(off, Math.abs(p[2])); return { ok: e <= 0.2 && Math.hypot(p[0], p[1]) >= 0.5, err: e + (Math.hypot(p[0], p[1]) < 0.5 ? 1 : 0) }; },
  reveal: ({ phi }) => { const w = perp(unit(phi)); return [{ k: 'segment3', a: [-w[0] * 1.6, -w[1] * 1.6, 0], b: [w[0] * 1.6, w[1] * 1.6, 0], role: 'truth', width: 5 }, t3([w[0] * 1.9, w[1] * 1.9, 0.2], 'q = 0 line', 'truth')]; },
  hints: ({ phi }) => {
    const a = unit(phi), w = perp(a), cross1 = (t: number): V3[] => Array.from({ length: 21 }, (_, j) => { const s = -1.5 + (3 * j) / 20; return [a[0] * s + w[0] * t, a[1] * s + w[1] * t, 0.6 * s * s]; });
    return [
      [ring3(O3, 0.2), note3([0, 0, -0.3], 'q(0) = 0')],
      [note3([0, 0, 2.3], 'the valley floor')],
      [{ k: 'path3', pts: cross1(0), role: 'hint' }],
      [{ k: 'path3', pts: cross1(1), role: 'hint' }, { k: 'point3', at: [w[0], w[1], 0], role: 'hint', size: 0.06 }],
    ];
  },
  misconceptions: [{ test: (p) => Math.abs(p[2]) > 0.2, hint: () => [note3([0, 0, 2.3], 'q = 0: on the floor')] }],
});

const SURF = [
  { f: (x: number, y: number) => 0.45 * (x * x + y * y) },
  { f: (x: number, y: number) => 0.9 * x * x },
  { f: (x: number, y: number) => 0.45 * (x * x - y * y) },
  { f: (x: number, y: number) => -0.9 * x * x },
];
const pickSemi = defineProbe<{ options: number[]; answer: number }, number>({
  id: 'linalg.positive-semidefinite/pick-trough', concept: 'linalg.positive-semidefinite', pattern: 'pick-picture', prompt: 'Which is semi-definite but not definite?', difficulty: 2,
  generate: (r) => shuffled(r, 1, [0, 2, 3]),
  scene: () => scene2([-3, -2, 3, 2], txt([0, 1.1], 'q(x) ≥ 0 always', 'given', 22), txt([0, 0], 'q = 0 for some x ≠ 0', 'accent', 22), txt([0, -1.1], 'q = xᵀAx', 'fixed')),
  widget: ({ options }) => ({ k: 'choice', options: options.map((j) => scene3([{ k: 'floor', size: 3, step: 0.5 }, ...surf(SURF[j]!.f, 1.3, 'accent', [1, 0], 7)], { distance: 5, target: [0, 0, 0], pitch: 0.45 })) }),
  truth: ({ answer }) => answer,
  reveal: () => [txt([0, -1.7], 'trough: λ ≥ 0, one λ = 0', 'truth', 16)],
  hints: () => [
    [note([-1.9, 1.7], 'never below floor')],
    [note([1.9, 1.7], 'saddles dip under')],
    [note([-1.9, -1.7], 'bowls touch once')],
    [note([1.9, -1.7], 'a flat valley')],
  ],
  misconceptions: [
    { test: (p, { options }) => options[p] === 0, hint: () => [note([0, -1.7], 'bowl: only at 0')] },
    { test: (p, { options }) => options[p] === 3, hint: () => [note([0, -1.7], 'that one is ≤ 0')] },
  ],
});

const eigShift = defineProbe<{ l1: number; l2: number; sg: number }, number>({
  id: 'linalg.positive-semidefinite/shift-to-trough', concept: 'linalg.positive-semidefinite', pattern: 'set-value', prompt: 'Which s makes A − sI a trough?', difficulty: 3,
  generate: (r) => ({ l1: r.pick([3, 4, 5]), l2: r.pick([1, 1.5, 2]), sg: r.sign() }),
  scene: ({ l1, l2, sg }) => {
    const A = symFrom(sg * 45, l1, l2), Mh = symFrom(sg * 45, 1 / Math.sqrt(l1), 1 / Math.sqrt(l2));
    return scene2([-2.2, -1.6, 2.6, 1.6], { k: 'grid', step: 0.5, role: 'fixed' }, ell(Mh, 'given', [0, 0], 1, false, 'q = 1'), txt([1.0, 1.28], 'A =', 'given', 15), mat([1.25, 1.5], A, 'given', 24));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ l2 }) => l2,
  reveal: ({ l1, l2, sg }) => [txt([0.9, -1.25], `s = λmin = ${fx(l2)}`, 'truth', 18), lineThru(unit((sg * 45 + 90) * DEG), 'truth', 1.6, [0, 0], false, 3)],
  hints: ({ l1, l2, sg }) => {
    const u = unit((sg * 45 + 90) * DEG), Au = ap(symFrom(sg * 45, l1, l2), sc2(u, 0.4));
    return [
      [ring(sc2(u, 1 / Math.sqrt(l2)), 0.2)],
      [note([0.9, -1.25], 'long axis: small λ')],
      [note([-1.2, 1.3], `s < ${fx(l1)}`)],
      [arr([0, 0], sc2(u, 0.4), 'hint', 'u'), arr([0, 0], Au, 'hint', 'Au')],
    ];
  },
  misconceptions: [{ test: (p, { l1 }) => p === l1, hint: () => [note([-1.2, -1.25], 'opens downward')] }],
});

// ═════════════ linalg.small-coupling-pd ═════════════
const COUP: [number, number, number][] = [[1, 1, 1], [4, 1, 1], [1, 4, 2], [4, 4, 2], [9, 1, 2], [1, 9, 2], [2, 2, 1], [1, 1, 2], [4, 1, 2], [9, 1, 1]];
const levelOf = (M: Mat): ((t: number) => V2) => { const { values, vectors } = symEig(M); return (t) => add2(sc2([vectors[0]![0]!, vectors[1]![0]!], Math.cos(t) / Math.sqrt(values[0]!)), sc2([vectors[0]![1]!, vectors[1]![1]!], Math.sin(t) / Math.sqrt(Math.max(values[1]!, 1e-6)))); };
const largestEps = defineProbe<{ ci: number }, number>({
  id: 'linalg.small-coupling-pd/largest-eps', concept: 'linalg.small-coupling-pd', pattern: 'set-value', prompt: 'Largest ε that keeps ellipses closed?', difficulty: 3,
  generate: (r) => ({ ci: r.int(0, COUP.length - 1) }),
  scene: ({ ci }) => {
    const [a, c, b] = COUP[ci]!, crit = Math.sqrt(a * c) / b;
    const Mx_ = (e: number): Mx => [[a, e * b], [e * b, c]];
    return scene2([-3.6, -2.8, 4.6, 2.8], { k: 'grid', step: 0.5, role: 'fixed' },
      { k: 'param', f: levelOf(Mx_(0)), from: 0, to: 2 * PI, role: 'fixed', width: 2, label: 'ε = 0' },
      { k: 'param', f: levelOf(Mx_(crit * 0.6)), from: 0, to: 2 * PI, role: 'given', width: 2 },
      { k: 'param', f: levelOf(Mx_(crit * 0.85)), from: 0, to: 2 * PI, role: 'accent', width: 2.5 },
      mat([2.3, 2.6], [[a, `${fx(b)}ε`], [`${fx(b)}ε`, c]], 'given', 26),
      txt([3.4, 0.6], 'q = 1 curves', 'fixed', 15), txt([3.4, 0], 'ε grows →', 'accent', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, display: 'slider', start: 0 }),
  truth: ({ ci }) => { const [a, c, b] = COUP[ci]!; return Math.sqrt(a * c) / b; },
  reveal: ({ ci }) => { const [a, c, b] = COUP[ci]!; return [txt([3.4, -1.6], `ε = √${a * c} / ${b}`, 'truth', 18), lineThru(symEig([[a, Math.sqrt(a * c)], [Math.sqrt(a * c), c]]).vectors.map((r) => r[1]!), 'truth', 4)]; },
  hints: ({ ci }) => {
    const [a, c, b] = COUP[ci]!;
    return [
      [ring(levelOf([[a, b * 0.85 * Math.sqrt(a * c) / b], [b * 0.85 * Math.sqrt(a * c) / b, c]])(PI / 2), 0.4)],
      [note([3.4, -0.7], 'opens when det = 0')],
      [note([3.4, -1.3], `det = ${a * c} − ${fx(b * b)}ε²`)],
      [note([3.4, -1.9], `${fx(b * b)}ε² = ${a * c}`)],
    ];
  },
  misconceptions: [{ test: (p, { ci }) => { const [a, c, b] = COUP[ci]!; return Math.abs(p - (a * c) / b) < 0.13 && a * c !== b; }, hint: () => [note([3.4, -2.5], 'take the root')] }],
});

const COUP2: [number, number, number][] = [[1, 1, 1], [2, 1, 1], [1, 3, 1], [2, 2, 1], [3, 1, 1.5], [2, 3, 1.5], [3, 3, 1.5], [1, 2, 1]];
const lamMin = (a: number, c: number, b: number, e: number) => (a + c) / 2 - Math.sqrt(((a - c) / 2) ** 2 + (e * b) ** 2);
const eigSketch = defineProbe<{ ci: number }, number[]>({
  id: 'linalg.small-coupling-pd/smallest-eig', concept: 'linalg.small-coupling-pd', pattern: 'sketch-curve', prompt: 'Sketch the smaller eigenvalue as ε grows.', difficulty: 3,
  generate: (r) => ({ ci: r.int(0, COUP2.length - 1) }),
  scene: ({ ci }) => {
    const [a, c, b] = COUP2[ci]!;
    return scene2([-1.2, -2.8, 5.8, 3.4], { k: 'grid', step: 0.5, role: 'fixed' },
      ...[0, 0.5, 1, 1.5, 2].map((e) => txt([e * 2.5, -0.35], String(e), 'fixed', 13)), txt([5.4, -0.35], 'ε'),
      ...[-2, -1, 1, 2, 3].map((y) => txt([-0.45, y], String(y), 'fixed', 13)), txt([0.9, 3.1], 'λmin'),
      dot2([0, Math.min(a, c)], 'given', 'ε = 0'),
      mat([2.9, 3.25], [[a, `${fx(b)}ε`], [`${fx(b)}ε`, c]], 'given', 34));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 5, samples: 21, yMin: -2.5, yMax: 3 }),
  truth: ({ ci }) => { const [a, c, b] = COUP2[ci]!; return Array.from({ length: 21 }, (_, i) => symEig([[a, (i / 10) * b], [(i / 10) * b, c]]).values[1]!); },
  reveal: ({ ci }) => { const [a, c, b] = COUP2[ci]!; return [{ k: 'curve', f: (x) => lamMin(a, c, b, x / 2.5), from: 0, to: 5, role: 'truth', width: 3 }, truthPoint([2.5 * Math.sqrt(a * c) / b, 0], 'PD ends')]; },
  hints: ({ ci }) => {
    const [a, c, b] = COUP2[ci]!, z = Math.sqrt(a * c) / b;
    return [
      [ring([0, Math.min(a, c)], 0.35)],
      [nudge([0.3, Math.min(a, c) + 0.3], [1.3, Math.min(a, c) - 0.5], 'coupling pulls down')],
      [bracket(2.5 * z - 0.4, 2.5 * z + 0.4, 0), note([2.5 * z, 0.4], 'hits 0 here')],
      [mark([2.5, lamMin(a, c, b, 1)], 'ε = 1')],
    ];
  },
  misconceptions: [{ test: (p) => p[20]! > p[0]!, hint: () => [note([2.5, 2.6], 'it falls')] }],
});

// ═════════════ linalg.spectral-theorem ═════════════
const eigenFrame = defineProbe<{ phi: number; l1: number; l2: number }, Pose2>({
  id: 'linalg.spectral-theorem/eigen-frame', concept: 'linalg.spectral-theorem', pattern: 'place-frame', prompt: 'Turn the frame onto the eigen-axes.', difficulty: 2,
  generate: (r) => ({ phi: r.pick([20, 30, 40, 50, 60, 70, 110, 120, 135, 150, 160]), l1: r.pick([2, 2.5, 3]), l2: r.pick([0.5, 1]) }),
  scene: ({ phi, l1, l2 }) => { const A = symFrom(phi, l1, l2); return grid(3.4, circ([0, 0], 1, 'fixed', true), ell(A, 'given'), arr([0, 0], ap(A, [1, 0]), 'x', 'Ae₁'), arr([0, 0], ap(A, [0, 1]), 'y', 'Ae₂'), txt([-2, 3], 'A symmetric', 'accent')); },
  widget: () => ({ k: 'frame', start: { t: 0, x: 0, y: 0 }, snap: { pos: 0.5, ang: 5 * DEG } }),
  truth: ({ phi }) => ({ t: phi * DEG, x: 0, y: 0 }),
  judge: (p, { phi }) => { const ea = angleDiff(4 * p.t, 4 * phi * DEG) / 4, ep = Math.hypot(p.x, p.y); return { ok: ea <= 10 * DEG && ep <= 0.3, err: ea / (10 * DEG) + ep / 0.3 }; },
  reveal: ({ phi }) => [{ k: 'frame', pose: { t: phi * DEG, x: 0, y: 0 }, len: 1.4, role: 'truth' }, lineThru(unit(phi * DEG), 'truth', 3.2), lineThru(unit(phi * DEG + PI / 2), 'truth', 3.2)],
  hints: ({ phi, l1 }) => [
    [ring(sc2(unit(phi * DEG), l1), 0.4)],
    [note([2, -3], 'axes don’t turn')],
    [wedge(phi * DEG - 0.3, phi * DEG + 0.3, 3), wedge(phi * DEG + PI - 0.3, phi * DEG + PI + 0.3, 3)],
    [arr([0, 0], unit(phi * DEG), 'hint', 'u'), arr([0, 0], sc2(unit(phi * DEG), l1), 'hint', 'Au ∥ u')],
  ],
  misconceptions: [{ test: (p, { phi, l1, l2 }) => { const c = ap(symFrom(phi, l1, l2), [1, 0]); return angleDiff(4 * p.t, 4 * ang(c)) / 4 < 6 * DEG && angleDiff(4 * ang(c), 4 * phi * DEG) / 4 > 10 * DEG; }, hint: () => [note([-2, -3], 'columns turn')] }],
});

const SYMS: Mx[] = [[[2, 1], [1, 2]], [[3, 1], [1, 1]], [[1, 2], [2, 1]], [[2, -1], [-1, 3]], [[1, -2], [-2, 2]], [[3, 2], [2, 0]], [[0, 1], [1, 2]]];
const whichPerp = defineProbe<{ A: Mx; options: number[]; answer: number; skew: number }, number>({
  id: 'linalg.spectral-theorem/eigen-lines', concept: 'linalg.spectral-theorem', pattern: 'pick-picture', prompt: 'Which picture shows A’s eigen-lines?', difficulty: 3,
  generate: (r) => ({ A: r.pick(SYMS), skew: r.sign() * 35 * DEG, ...shuffled(r, 0, [1, 2]) }),
  scene: ({ A }) => grid(3.4, arr([0, 0], ap(A, [1, 0]), 'x', 'Ae₁'), arr([0, 0], ap(A, [0, 1]), 'y', 'Ae₂'), mat([-3.3, 3.3], A, 'given', 24), txt([2, -3], 'A = Aᵀ', 'accent')),
  widget: ({ A, skew, options }) => {
    const V = symEig(A).vectors, t1 = ang([V[0]![0]!, V[1]![0]!]), t2 = ang([V[0]![1]!, V[1]![1]!]);
    const cand: [number, number][] = [[t1, t2], [t1, t2 + skew], [t1 + PI / 6, t2 + PI / 6]];
    return { k: 'choice', options: options.map((j) => grid(2.6, lineThru(unit(cand[j]![0]), 'accent', 2.4, [0, 0], false, 3), lineThru(unit(cand[j]![1]), 'accent', 2.4, [0, 0], false, 3))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ A }) => { const V = symEig(A).vectors; return [lineThru([V[0]![0]!, V[1]![0]!], 'truth', 2.4, [0, 0], false, 3), lineThru([V[0]![1]!, V[1]![1]!], 'truth', 2.4, [0, 0], false, 3), rightMark([0, 0], [V[0]![0]!, V[1]![0]!], 0.3, 'truth')]; },
  hints: ({ A }) => {
    const V = symEig(A).vectors, u: V2 = [V[0]![0]!, V[1]![0]!];
    return [
      [under([2, -3], 1, 0.35)],
      [note([-1.8, -3], 'symmetric: ⟂ axes')],
      [note([-1.8, -2.4], 'check Av ∥ v')],
      [arr([0, 0], sc2(u, 0.6), 'hint', 'v'), arr([0, 0], ap(A, sc2(u, 0.6)), 'hint', 'Av')],
    ];
  },
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: () => [note([1.8, 3], 'not perpendicular')] }],
});

const spectralImage = defineProbe<{ phi: number; l1: number; l2: number; v: V2 }, V2>({
  id: 'linalg.spectral-theorem/place-image', concept: 'linalg.spectral-theorem', pattern: 'place-point', prompt: 'Where does A send v?', difficulty: 3,
  generate: (r) => { const [l1, l2] = r.shuffle([-1, 0.5, 2, 3]).slice(0, 2) as [number, number]; return { phi: r.pick([30, 45, 60, 120, 135, 150]), l1, l2, v: r.pick<V2>([[1, 0], [0, 1]]) }; },
  scene: ({ phi, l1, l2, v }) => grid(3.4,
    lineThru(unit(phi * DEG), 'accent', 5, [0, 0], true, 2), txt(sc2(unit(phi * DEG), 2.6), `× ${fx(l1)}`, 'accent'),
    lineThru(unit(phi * DEG + PI / 2), 'given', 5, [0, 0], true, 2), txt(sc2(unit(phi * DEG + PI / 2), 2.6), `× ${fx(l2)}`),
    dot2(v, 'given', 'v', 8)),
  widget: () => ({ k: 'point', start: [-2.8, -2.8], snap: 0.1 }),
  tolerance: 0.2,
  truth: ({ phi, l1, l2, v }) => ap(symFrom(phi, l1, l2), v),
  reveal: ({ phi, l1, l2, v }) => [truthPoint(ap(symFrom(phi, l1, l2), v), 'Av'), truthArrow([0, 0], ap(symFrom(phi, l1, l2), v))],
  hints: ({ phi, l1, l2, v }) => {
    const u1 = unit(phi * DEG), u2 = perp(u1), a = dot(u1, v), b = dot(u2, v), t = ap(symFrom(phi, l1, l2), v);
    return [
      [ring(v, 0.4)],
      [note([-2, 3], 'split along axes')],
      [circ(t, 0.8, 'hint', true)],
      [arr([0, 0], sc2(u1, a), 'hint', 'part 1'), arr([0, 0], sc2(u2, b), 'hint', 'part 2')],
    ];
  },
  misconceptions: [{ test: (p, { l1, v }) => near(p, sc2(v, l1), 0.25), hint: () => [note([-2, -3], 'split it first')] }],
});

// ═════════════ linalg.matrix-square-root ═════════════
/** View height for a diag(a, b) picture. */
const drL = (a: number, b: number) => Math.max(a, b, 4) + 1.2;
const diagRoot = defineProbe<{ a: number; b: number }, V2>({
  id: 'linalg.matrix-square-root/diag-root', concept: 'linalg.matrix-square-root', pattern: 'place-point', prompt: 'Where does M send (1, 1)?', difficulty: 2,
  generate: (r) => { const [a, b] = r.shuffle([1, 4, 9]).slice(0, 2) as [number, number]; return { a, b }; },
  scene: ({ a, b }) => scene2([-1, -1.2, 2 * drL(a, b), drL(a, b)], { k: 'grid', step: 1, role: 'fixed' },
    { k: 'polyline', pts: [[0, 0], [a, 0], [a, b], [0, b]], closed: true, fill: true, role: 'given', width: 2 }, txt([a / 2, b + 0.5], `A = diag(${a}, ${b})`),
    { k: 'polyline', pts: [[0, 0], [1, 0], [1, 1], [0, 1]], closed: true, fill: true, role: 'accent', width: 2 },
    txt([drL(a, b) * 1.4, drL(a, b) * 0.92], 'M·M = A', 'accent', 22), txt([drL(a, b) * 1.4, drL(a, b) * 0.84], 'M diagonal, > 0', 'fixed', 15)),
  widget: () => ({ k: 'point', start: [1, 1], snap: 0.5 }),
  truth: ({ a, b }) => [Math.sqrt(a), Math.sqrt(b)],
  reveal: ({ a, b }) => [{ k: 'polyline', pts: [[0, 0], [Math.sqrt(a), 0], [Math.sqrt(a), Math.sqrt(b)], [0, Math.sqrt(b)]], closed: true, role: 'truth', width: 3 }, truthPoint([Math.sqrt(a), Math.sqrt(b)], `(${Math.sqrt(a)}, ${Math.sqrt(b)})`)],
  hints: ({ a, b }) => [
    [ring([a, b], 0.5)],
    [note([drL(a, b) * 1.4, drL(a, b) * 0.76], 'M twice = A')],
    [{ k: 'polyline', pts: [[0, 0], [a / 2, 0], [a / 2, b / 2], [0, b / 2]], closed: true, role: 'hint', width: 2, dash: true }, note([drL(a, b) * 1.4, drL(a, b) * 0.68], 'inside this')],
    [mark([Math.sqrt(a), 0], `x: √${a}`)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => near(p, [a / 2, b / 2], 0.3), hint: ({ a, b }) => [note([drL(a, b) * 1.4, drL(a, b) * 0.6], 'root, not half')] },
    { test: (p, { a, b }) => near(p, [a, b], 0.3), hint: ({ a, b }) => [note([drL(a, b) * 1.4, drL(a, b) * 0.6], 'that is A')] },
  ],
});

/** Side (+1 right, −1 left) of the lower half that the tilted axis leaves free. */
const erS = (phi: number) => (phi < 90 ? 1 : -1);
const ellipseRoot = defineProbe<{ phi: number; l1: number; l2: number }, V2>({
  id: 'linalg.matrix-square-root/ellipse-root', concept: 'linalg.matrix-square-root', pattern: 'place-point', prompt: 'Place the long tip of M’s ellipse.', difficulty: 3,
  generate: (r) => ({ phi: r.int(0, 11) * 15, l1: r.pick([2.25, 6.25]), l2: r.pick([0.25, 1]) }),
  scene: ({ phi, l1, l2 }) => grid(l1 + 0.9, circ([0, 0], 1, 'fixed', true), ell(symFrom(phi, l1, l2), 'given', [0, 0], 1, false, 'A'), txt([-erS(phi) * (l1 + 0.9) * 0.55, (l1 + 0.9) * 0.85], `axes ${fx(l1)} and ${fx(l2)}`), txt([-erS(phi) * (l1 + 0.9) * 0.55, (l1 + 0.9) * 0.7], 'M·M = A', 'accent')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  tolerance: 0.25,
  truth: ({ phi, l1 }) => sc2(unit(phi * DEG), Math.sqrt(l1)),
  judge: (p, { phi, l1 }) => { const t = sc2(unit(phi * DEG), Math.sqrt(l1)), e = Math.min(len2(sub2(p, t)), len2(add2(p, t))); return { ok: e <= 0.25, err: e }; },
  reveal: ({ phi, l1, l2 }) => [ell(symFrom(phi, Math.sqrt(l1), Math.sqrt(l2)), 'truth', [0, 0], 1, false, 'M'), truthPoint(sc2(unit(phi * DEG), Math.sqrt(l1)), `√${fx(l1)}`)],
  hints: ({ phi, l1 }) => [
    [ring(sc2(unit(phi * DEG), l1), 0.5)],
    [lineThru(unit(phi * DEG), 'hint', 7), note([erS(phi) * (l1 + 0.9) * 0.55, -(l1 + 0.9) * 0.85], 'same axis')],
    [seg(sc2(unit(phi * DEG), Math.sqrt(l1) - 0.6), sc2(unit(phi * DEG), Math.sqrt(l1) + 0.6), 'hint', 8)],
    [1, 2, 3].map((k) => mark(sc2(unit(phi * DEG), k), String(k))),
  ],
  misconceptions: [{ test: (p, { phi, l1 }) => near(p, sc2(unit(phi * DEG), l1 / 2), 0.3) || near(p, sc2(unit(phi * DEG), -l1 / 2), 0.3), hint: ({ phi, l1 }) => [note([erS(phi) * (l1 + 0.9) * 0.55, -(l1 + 0.9) * 0.7], 'root, not half')] }],
});

/** View size for a diag(p², q²) picture. */
const sqL = (p: number, q: number) => Math.max(p * p, q * q, 4) + 1;
const whichSquares = defineProbe<{ p: number; q: number; options: number[]; answer: number }, number>({
  id: 'linalg.matrix-square-root/which-squares', concept: 'linalg.matrix-square-root', pattern: 'pick-picture', prompt: 'Which M has M·M = A?', difficulty: 2,
  generate: (r) => { const [p, q] = r.shuffle([1, 2, 3]).slice(0, 2) as [number, number]; return { p, q, ...shuffled(r, 0, [1, 2]) }; },
  scene: ({ p, q }) => { const L = sqL(p, q); return scene2([-1, -1, 2 * L, L], { k: 'grid', step: 1, role: 'fixed' }, { k: 'polyline', pts: [[0, 0], [p * p, 0], [p * p, q * q], [0, q * q]], closed: true, fill: true, role: 'given', width: 2 }, txt([L * 1.4, L * 0.93], `A = diag(${p * p}, ${q * q})`, 'given', 22), unitSq()); },
  widget: ({ p, q, options }) => {
    const cand: [number, number][] = [[p, q], [p * p / 2, q * q / 2], [p * p, q]];
    if (cand[2]![1] === q && p * p === p) cand[2] = [p, q * q];
    return { k: 'choice', options: options.map((j) => { const [x, y] = cand[j]!; const L = sqL(p, q); return scene2([-1, -1.6, L, L], { k: 'grid', step: 1, role: 'fixed' }, { k: 'polyline', pts: [[0, 0], [x, 0], [x, y], [0, y]], closed: true, fill: true, role: 'accent', width: 2 }, txt([L / 2, -0.9], `diag(${fx(x)}, ${fx(y)})`, 'accent', 15)); }) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ p, q }) => [{ k: 'polyline', pts: [[0, 0], [p, 0], [p, q], [0, q]], closed: true, role: 'truth', width: 3 }, txt([sqL(p, q) * 1.4, sqL(p, q) * 0.8], `M = diag(${p}, ${q})`, 'truth', 20)],
  hints: ({ p, q }) => [
    [ring([p * p, q * q], 0.5)],
    [note([sqL(p, q) * 1.4, sqL(p, q) * 0.67], 'apply M twice')],
    [note([sqL(p, q) * 1.4, sqL(p, q) * 0.54], 'each side: √')],
    [mark([p, 0], `√${p * p}`)],
  ],
  misconceptions: [{ test: (pp, { options }) => options[pp] === 1, hint: ({ p, q }) => [note([sqL(p, q) * 1.4, sqL(p, q) * 0.41], 'root, not half')] }],
});

// ═════════════ linalg.linear-functionals ═════════════
const FAS: V2[] = [[1, 0.5], [0.5, 1], [1, -0.5], [-0.5, 1], [1, 0], [0, 1], [0.5, -1]];
/** Level lines a·v = k for k in [-K, K]; labels on 0 and 1 only. */
function levels(a: V2, K: number, r: number, role: Role = 'fixed', labels = true): El2[] {
  const out: El2[] = [], d = perp(a), aa = dot(a, a);
  for (let k = -K; k <= K; k++) {
    const p = sc2(a, k / aa);
    out.push({ ...seg(add2(p, sc2(dir2(d), -2 * r)), add2(p, sc2(dir2(d), 2 * r)), role, k === 0 ? 2 : 1.3), opacity: k === 0 ? 0.9 : 0.55 });
    if (labels && (k === 0 || k === 1)) out.push(txt(add2(p, sc2(dir2(d), r * 0.62)), String(k), 'given', 16));
  }
  return out;
}
const readsTarget = defineProbe<{ a: V2; c: number }, V2>({
  id: 'linalg.linear-functionals/reads-target', concept: 'linalg.linear-functionals', pattern: 'place-vector', prompt: 'Drag the tip to read the target.', difficulty: 2,
  generate: (r) => ({ a: r.pick(FAS), c: r.pick([2, -1, 3, -2]) }),
  scene: ({ a, c }) => grid(4, ...levels(a, 5, 4), arr([0, 0], dir2(a), 'accent', 'a'), txt([-2.6, 3.5], `target: ${c}`, 'accent', 22)),
  widget: ({ a }) => ({ k: 'vector', from: [0, 0], start: sc2(dir2(perp(a)), 1.5), snap: 0.1 }),
  truth: ({ a, c }) => sc2(a, c / dot(a, a)),
  judge: (p, { a, c }) => { const e = Math.abs(dot(a, p) - c) / Math.hypot(...a); return { ok: e <= 0.15, err: e }; },
  reveal: ({ a, c }) => { const p = sc2(a, c / dot(a, a)); return [lineThru(perp(a), 'truth', 6, p, false, 3), txt(add2(p, sc2(dir2(a), 0.45)), `reads ${c}`, 'truth')]; },
  hints: ({ a, c }) => {
    const p1 = sc2(a, 1 / dot(a, a));
    return [
      [ring(add2(p1, sc2(dir2(perp(a)), 2.5)), 0.4)],
      [nudge([0, 0], sc2(p1, Math.sign(c) * 1), Math.sign(c) > 0 ? '+1 per line' : '−1 per line')],
      [lineThru(perp(a), 'hint', 6, sc2(a, (c - Math.sign(c)) / dot(a, a)), true, 2), note(add2(sc2(a, (c - Math.sign(c)) / dot(a, a)), sc2(dir2(perp(a)), -2.5)), String(c - Math.sign(c)))],
      [lineThru(perp(a), 'hint', 6, sc2(a, c / dot(a, a)), true, 3)],
    ];
  },
  misconceptions: [{ test: (p, { a, c }) => Math.abs(dot(a, p) + c) / Math.hypot(...a) < 0.2, hint: () => [note([2.6, -3.5], 'other side of 0')] }],
});

const sumReading = defineProbe<{ a: V2; u: V2; v: V2 }, number>({
  id: 'linalg.linear-functionals/sum-reading', concept: 'linalg.linear-functionals', pattern: 'set-value', prompt: 'What does f read on u + v?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.pick<V2>([[1, 0], [0, 1], [1, 1], [1, -1], [2, 1], [1, 2]]), u: V2 = [r.int(-2, 2), r.int(-2, 2)], v: V2 = [r.int(-2, 2), r.int(-2, 2)];
      const s = add2(u, v), fu = dot(a, u), fv = dot(a, v);
      if (len2(u) < 1 || len2(v) < 1 || fu === 0 || fv === 0 || fu + fv === 0 || Math.max(Math.abs(s[0]), Math.abs(s[1])) > 3.5 || fu * fv === fu + fv) continue;
      return { a, u, v };
    }
  },
  scene: ({ a, u, v }) => grid(4, ...levels(a, 8, 4, 'fixed', false),
    arr([0, 0], u, 'given', `f = ${fx(dot(a, u))}`), arr([0, 0], v, 'given', `f = ${fx(dot(a, v))}`),
    arr(u, add2(u, v), 'fixed', undefined, 1.5), arr([0, 0], add2(u, v), 'accent', 'u + v'), txt([-2.6, 3.5], 'f linear', 'accent')),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, display: 'slider', start: 0 }),
  truth: ({ a, u, v }) => dot(a, add2(u, v)),
  reveal: ({ a, u, v }) => [txt([2.4, -3.5], `${fx(dot(a, u))} + ${fp(dot(a, v))} = ${fx(dot(a, add2(u, v)))}`, 'truth', 22)],
  hints: ({ u, v }) => [
    [ring(u, 0.4), ring(v, 0.4)],
    [note([2.4, -2.8], 'readings add')],
    [nudge([0, 0], u), nudge(u, add2(u, v))],
    [note([2.4, -3.5], 'f(u) + f(v)')],
  ],
  misconceptions: [{ test: (p, { a, u, v }) => p === dot(a, u) * dot(a, v), hint: () => [note([-2.4, -3.5], 'add, not multiply')] }],
});

// ═════════════ linalg.dual-basis ═════════════
const SKEWB: [V2, V2][] = [[[1, 0], [0.6, 1]], [[1, 0.4], [0, 1]], [[1, 0], [-0.7, 1]], [[1, -0.5], [0.3, 1]], [[1.2, 0.3], [0.4, 1]]];
const dualLine = defineProbe<{ bi: number; options: number[]; answer: number }, number>({
  id: 'linalg.dual-basis/level-line', concept: 'linalg.dual-basis', pattern: 'pick-picture', prompt: 'Where does e¹ read exactly 1?', difficulty: 3,
  generate: (r) => ({ bi: r.int(0, SKEWB.length - 1), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: ({ bi }) => { const [e1, e2] = SKEWB[bi]!; return grid(2.8, arr([0, 0], e1, 'x', 'e₁', 3.5), arr([0, 0], e2, 'y', 'e₂', 3.5), txt([-1.4, 2.4], 'e¹(e₁) = 1', 'accent'), txt([-1.4, -2.4], 'e¹(e₂) = 0', 'accent')); },
  widget: ({ bi, options }) => {
    const [e1, e2] = SKEWB[bi]!;
    const cand: El2[] = [lineThru(e2, 'accent', 4, e1, false, 3), lineThru(perp(e1), 'accent', 4, e1, false, 3), lineThru(e1, 'accent', 4, e2, false, 3), lineThru(e2, 'accent', 4, sc2(e1, -1), false, 3)];
    return { k: 'choice', options: options.map((j) => grid(2.8, arr([0, 0], e1, 'x', 'e₁'), arr([0, 0], e2, 'y', 'e₂'), cand[j]!)) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ bi }) => { const [e1, e2] = SKEWB[bi]!; return [lineThru(e2, 'truth', 4, e1, false, 3), lineThru(e2, 'truth', 4, [0, 0], true, 2), txt([1.6, -2.4], 'e¹ = 1 line', 'truth')]; },
  hints: ({ bi }) => {
    const [e1, e2] = SKEWB[bi]!;
    return [
      [ring(e1, 0.35)],
      [note([1.5, 2.4], 'e₂ reads 0')],
      [lineThru(e2, 'hint', 4, [0, 0], true, 2), note(sc2(e2, 1.8), 'e¹ = 0 line')],
      [nudge(e1, add2(e1, sc2(e2, 0.9)), 'add e₂: still 1')],
    ];
  },
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: () => [note([1.5, -2.4], 'not ⟂: follow e₂')] }],
});

const dualCoords = defineProbe<{ bi: number; c: V2 }, V2>({
  id: 'linalg.dual-basis/coords', concept: 'linalg.dual-basis', pattern: 'place-point', prompt: 'Place (e¹(v), e²(v)) on the right.', difficulty: 3,
  generate: (r) => { for (;;) { const c: V2 = [r.int(-2, 2), r.int(-2, 2)]; if (c[0] === 0 && c[1] === 0) continue; return { bi: r.int(0, SKEWB.length - 1), c }; } },
  scene: ({ bi, c }) => {
    const [e1, e2] = SKEWB[bi]!, L: V2 = [-4.4, 0], Rr: V2 = [4.4, 0], els: El2[] = [];
    for (let k = -3; k <= 3; k++) {
      els.push({ ...seg(add2(L, add2(sc2(e1, k), sc2(e2, -3))), add2(L, add2(sc2(e1, k), sc2(e2, 3))), 'fixed', 1), opacity: k === 0 ? 0.8 : 0.35 });
      els.push({ ...seg(add2(L, add2(sc2(e2, k), sc2(e1, -3))), add2(L, add2(sc2(e2, k), sc2(e1, 3))), 'fixed', 1), opacity: k === 0 ? 0.8 : 0.35 });
    }
    return scene2([-8.2, -3.5, 7.4, 3.5], ...els,
      arr(L, add2(L, e1), 'x', 'e₁', 3.5), arr(L, add2(L, e2), 'y', 'e₂', 3.5), arr(L, add2(L, add2(sc2(e1, c[0]), sc2(e2, c[1]))), 'accent', 'v'),
      ...panelGrid(Rr, 2.6), txt([7.2, -0.3], 'e¹', 'x'), txt([4.7, 2.95], 'e²', 'y'), txt([-4.4, 3.2], 'skewed basis', 'fixed', 15), txt([4.4, -3.2], 'readings', 'fixed', 15));
  },
  widget: () => ({ k: 'point', start: [4.4, 0], snap: 0.5 }),
  truth: ({ c }) => [4.4 + c[0], c[1]],
  reveal: ({ c }) => [truthPoint([4.4 + c[0], c[1]], `(${c[0]}, ${c[1]})`)],
  hints: ({ bi, c }) => {
    const [e1, e2] = SKEWB[bi]!, L: V2 = [-4.4, 0], v = add2(L, add2(sc2(e1, c[0]), sc2(e2, c[1])));
    return [
      [ring(v, 0.4)],
      [note([-4.4, -3.2], 'follow slanted grid')],
      [{ k: 'polyline', pts: [[4.4 + c[0] - 0.75, c[1] - 0.75], [4.4 + c[0] + 0.75, c[1] - 0.75], [4.4 + c[0] + 0.75, c[1] + 0.75], [4.4 + c[0] - 0.75, c[1] + 0.75]], closed: true, role: 'hint', width: 2 }],
      [arr(L, add2(L, sc2(e1, c[0])), 'hint', `${c[0]}e₁`), arr(add2(L, sc2(e1, c[0])), v, 'hint')],
    ];
  },
  misconceptions: [{ test: (p, { bi, c }) => { const [e1, e2] = SKEWB[bi]!, v = add2(sc2(e1, c[0]), sc2(e2, c[1])); return near(p, [4.4 + v[0], v[1]], 0.3) && !near(v, c, 0.3); }, hint: () => [note([4.4, 3.2], 'skewed, not square')] }],
});

// ═════════════ linalg.annihilator ═════════════
const LDIRS: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1], v3(normalize([1, 1, 0])), v3(normalize([1, 0, 1])), v3(normalize([0, 1, 1]))];
const stack = (nrm: V3, role: Role, op = 0.16): El3[] => [-0.8, 0, 0.8].map((s) => ({ k: 'plane3', point: sc3(nrm, s), normal: nrm, size: 2.2, role, opacity: op }) as El3);
const annPlanes = defineProbe<{ d: V3; options: number[]; answer: number }, number>({
  id: 'linalg.annihilator/level-planes', concept: 'linalg.annihilator', pattern: 'pick-picture', prompt: 'Which level planes read 0 along L?', difficulty: 3,
  generate: (r) => ({ d: r.pick(LDIRS), ...shuffled(r, 0, [1, 2]) }),
  scene: ({ d }) => scene3([{ k: 'floor', size: 3, step: 0.5 }, { k: 'axis3', point: O3, dir: d, length: 3.6, role: 'accent' }, { k: 'segment3', a: sc3(d, -1.6), b: sc3(d, 1.6), role: 'accent', width: 3 }, t3(sc3(d, 1.85), 'L'), t3([0, 0, 2.1], 'f = 0 on L')], { distance: 6, target: [0, 0, 0.2] }),
  widget: ({ d, options }) => {
    const side = v3(normalize(cross(d, Math.abs(d[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0])));
    const cand: V3[] = [side, d, v3(normalize(add3(d, side)))];
    return { k: 'choice', options: options.map((j) => scene3([{ k: 'segment3', a: sc3(d, -1.6), b: sc3(d, 1.6), role: 'given', width: 4 }, ...stack(cand[j]!, 'accent')], { distance: 5.5, target: [0, 0, 0] })) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ d }) => { const side = v3(normalize(cross(d, Math.abs(d[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]))); return [...stack(side, 'truth', 0.2), t3([0, 0, -0.6], 'L inside f = 0', 'truth')]; },
  hints: ({ d }) => [
    [ring3(sc3(d, 1.2), 0.2)],
    [note3([0, 0, 1.7], 'L lies in f = 0')],
    [nudge3(sc3(d, -0.8), sc3(d, 0.8), 'one level')],
    [{ k: 'plane3', point: O3, normal: v3(normalize(cross(d, [0.3, 0.5, 0.8]))), size: 2.2, role: 'hint', opacity: 0.18 }],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: () => [note3([0, 0, -0.6], 'L crosses those')] }],
});

const annDim = defineProbe<{ k: number; d: V3 }, number>({
  id: 'linalg.annihilator/dimension', concept: 'linalg.annihilator', pattern: 'count', prompt: 'How many independent functionals read 0 here?', difficulty: 2,
  generate: (r) => ({ k: r.pick([1, 1, 2, 2, 0]), d: r.pick(LDIRS) }),
  scene: ({ k, d }) => scene3([
    { k: 'floor', size: 3, step: 0.5 },
    k === 2 ? { k: 'plane3', point: O3, normal: d, size: 2.6, role: 'accent', opacity: 0.35 } : k === 1 ? { k: 'segment3', a: sc3(d, -1.6), b: sc3(d, 1.6), role: 'accent', width: 4 } : { k: 'point3', at: O3, role: 'accent', size: 0.1 },
    t3([0, 0, 2.1], k === 2 ? 'plane in ℝ³' : k === 1 ? 'line in ℝ³' : 'just 0 in ℝ³'),
  ], { distance: 6, target: [0, 0, 0.2] }),
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ k }) => 3 - k,
  reveal: ({ k }) => [t3([0, 0, -0.6], `3 − ${k} = ${3 - k}`, 'truth')],
  hints: ({ k, d }) => {
    const a = v3(normalize(cross(d, Math.abs(d[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]))), b = v3(cross(d, a));
    return [
      [ring3(O3, 0.3)],
      [note3([0, 0, 1.7], 'count blocked directions')],
      [note3([0, 0, 1.35], `3 − ${k}`)],
      k === 2 ? [arr3(O3, d, 'hint', 'blocked')] : k === 1 ? [arr3(O3, a, 'hint', 'blocked'), arr3(O3, b, 'hint')] : [arr3(O3, [1, 0, 0], 'hint', 'blocked'), arr3(O3, [0, 1, 0], 'hint')],
    ];
  },
  misconceptions: [{ test: (p, { k }) => p === k, hint: () => [note3([0, 0, 2.4], 'count what’s blocked')] }],
});

// ═════════════ linalg.bilinear-forms ═════════════
function formInst(r: import('../kit.ts').Rng, lim: number) {
  for (;;) {
    const P = [[r.int(-1, 2), r.int(-1, 2)], [r.int(-1, 2), r.int(-1, 2)]], v: V2 = [r.int(-2, 2), r.int(-2, 2)], w: V2 = [r.int(-2, 2), r.int(-2, 2)];
    const Pw = ap(P, w), val = dot(v, Pw);
    if ((P[0]![0] === 1 && P[1]![1] === 1 && P[0]![1] === 0 && P[1]![0] === 0) || len2(v) < 1 || len2(w) < 1 || val === 0 || Math.abs(val) > lim || val === dot(v, w) || Math.max(Math.abs(Pw[0]), Math.abs(Pw[1])) > 4) continue;
    return { P, v, w };
  }
}
const formDial = defineProbe<{ P: Mx; v: V2; w: V2 }, number>({
  id: 'linalg.bilinear-forms/dial', concept: 'linalg.bilinear-forms', pattern: 'set-value', prompt: 'What is Ψ(v, w) = vᵀΨw?', difficulty: 2,
  generate: (r) => formInst(r, 12),
  scene: ({ P, v, w }) => grid(4.5, arr([0, 0], v, 'given', 'v'), arr([0, 0], w, 'accent', 'w'), mat([-4.4, 4.4], P, 'given', 26), txt([2.4, 4], 'Ψ(v, w) = ?', 'accent')),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, display: 'slider', start: 0 }),
  truth: ({ P, v, w }) => dot(v, ap(P, w)),
  reveal: ({ P, v, w }) => [truthArrow([0, 0], ap(P, w), 'Ψw'), txt([2.4, -4], `v·Ψw = ${fx(dot(v, ap(P, w)))}`, 'truth', 22)],
  hints: ({ P, v, w }) => [
    [ring(w, 0.4)],
    [note([2.4, 3.3], 'Ψ acts on w first')],
    [note([2.4, -3.3], dot(v, ap(P, w)) > 0 ? 'positive' : 'negative')],
    [arr([0, 0], ap(P, w), 'hint', 'Ψw'), note([2.4, -4], 'then dot with v')],
  ],
  misconceptions: [
    { test: (p, { v, w }) => p === dot(v, w), hint: () => [note([-2.4, -4], 'Ψ is not I')] },
    { test: (p, { P, v, w }) => p === dot(w, ap(P, v)) && p !== dot(v, ap(P, w)), hint: () => [note([-2.4, -4], 'v on the left')] },
  ],
});

const formDouble = defineProbe<{ P: Mx; v: V2; w: V2; which: 0 | 1 }, number>({
  id: 'linalg.bilinear-forms/double', concept: 'linalg.bilinear-forms', pattern: 'set-value', prompt: 'One arrow doubles: what is Ψ now?', difficulty: 1,
  generate: (r) => ({ ...formInst(r, 8), which: r.pick([0, 1] as const) }),
  scene: ({ P, v, w, which }) => {
    const val = dot(v, ap(P, w)), V = which === 0 ? sc2(v, 2) : v, W = which === 1 ? sc2(w, 2) : w;
    return scene2([-5, -5, 5, 5], { k: 'grid', step: 1, role: 'fixed' },
      arr([0, 0], v, 'fixed', which === 0 ? undefined : 'v'), arr([0, 0], w, 'fixed', which === 1 ? undefined : 'w'),
      arr([0, 0], which === 0 ? V : W, 'accent', which === 0 ? '2v' : '2w'),
      txt([-2.4, 4.4], `Ψ(v, w) = ${fx(val)}`), txt([2.4, -4.4], which === 0 ? 'Ψ(2v, w) = ?' : 'Ψ(v, 2w) = ?', 'accent'));
  },
  widget: () => ({ k: 'value', min: -16, max: 16, step: 1, display: 'slider', start: 0 }),
  truth: ({ P, v, w }) => 2 * dot(v, ap(P, w)),
  reveal: ({ P, v, w }) => [txt([2.4, -3.6], `2 × ${fx(dot(v, ap(P, w)))} = ${fx(2 * dot(v, ap(P, w)))}`, 'truth', 22)],
  hints: ({ P, v, w }) => [
    [under([-2.4, 4.4], 1.6)],
    [note([-2.4, 3.7], 'linear per slot')],
    [note([-2.4, 3.0], dot(v, ap(P, w)) > 0 ? 'bigger, same sign' : 'more negative')],
    [note([-2.4, 2.3], `${fx(dot(v, ap(P, w)))} + ${fp(dot(v, ap(P, w)))}`)],
  ],
  misconceptions: [
    { test: (p, { P, v, w }) => p === 4 * dot(v, ap(P, w)), hint: () => [note([2.4, 3.7], 'only one slot doubled')] },
    { test: (p, { P, v, w }) => p === dot(v, ap(P, w)) + 2, hint: () => [note([2.4, 3.7], 'times 2, not + 2')] },
  ],
});

const FORMS: { M: Mx; curve: El2[] }[] = [
  { M: [[1, 0], [0, 1]], curve: [circ([0, 0], 1, 'accent')] },
  { M: [[2, 0], [0, 1]], curve: [ell(D2(Math.SQRT1_2, 1), 'accent')] },
  { M: [[0, 1], [1, 0]], curve: [{ k: 'param', f: (s) => [Math.exp(s) / Math.SQRT2, Math.exp(-s) / Math.SQRT2], from: -1.4, to: 1.4, role: 'accent', width: 2.5 }, { k: 'param', f: (s) => [-Math.exp(s) / Math.SQRT2, -Math.exp(-s) / Math.SQRT2], from: -1.4, to: 1.4, role: 'accent', width: 2.5 }] },
  { M: [[1, 1], [1, 1]], curve: [seg([-1.2, 2.2], [2.2, -1.2], 'accent', 2.5), seg([-2.2, 1.2], [1.2, -2.2], 'accent', 2.5)] },
];
const dotForm = defineProbe<{ options: number[]; answer: number }, number>({
  id: 'linalg.bilinear-forms/dot-matrix', concept: 'linalg.bilinear-forms', pattern: 'pick-picture', prompt: 'Which Ψ makes Ψ(v, w) = v·w?', difficulty: 1,
  generate: (r) => shuffled(r, 0, [1, 2, 3]),
  scene: () => grid(2.6, arr([0, 0], [2, 0.5], 'given', 'v'), arr([0, 0], [0.5, 1.8], 'accent', 'w'), txt([-1.2, 2.2], 'v·w = v₁w₁ + v₂w₂', 'given', 16)),
  widget: ({ options }) => ({ k: 'choice', options: options.map((j) => scene2([-2.4, -2.4, 2.4, 2.4], { k: 'grid', step: 1, role: 'fixed' }, ...FORMS[j]!.curve, mat([-2.3, 2.3], FORMS[j]!.M, 'given', 20))) }),
  truth: ({ answer }) => answer,
  reveal: () => [txt([1.2, -2.2], 'Ψ = I: circle', 'truth')],
  hints: () => [
    [under([-1.2, 2.2], 1.3, 0.3)],
    [note([-1.2, -1.4], 'Ψ(eᵢ, eⱼ) = entry')],
    [note([-1.2, -2.0], 'e₁·e₂ = 0')],
    [note([1.4, -1.4], 'e₁·e₁ = 1')],
  ],
});

// ═════════════ linalg.indefinite-forms ═════════════
const negRegion = defineProbe<{ m: number; sg: number; options: number[]; answer: number }, number>({
  id: 'linalg.indefinite-forms/negative-region', concept: 'linalg.indefinite-forms', pattern: 'pick-picture', prompt: 'Where is the “length” negative?', difficulty: 2,
  generate: (r) => ({ m: r.pick([1, 2, 0.5]), sg: r.sign(), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: ({ m, sg }) => {
    const a = m * m, lbl = `q = ${sg > 0 ? '' : '−'}${a === 1 ? '' : fx(a)}x² ${sg > 0 ? '−' : '+'} y²`;
    const hyp = (s: number): V2 => sg > 0 ? [Math.cosh(s) / m, Math.sinh(s)] : [Math.sinh(s) / m, Math.cosh(s)];
    return grid(2.8, { k: 'param', f: hyp, from: -1.6, to: 1.6, role: 'given', width: 2.5 }, { k: 'param', f: (s) => sc2(hyp(s), -1), from: -1.6, to: 1.6, role: 'given', width: 2.5 }, txt([-1.2, 2.4], lbl, 'accent', 20), txt(sg > 0 ? [1.6, 0.35] : [0.4, 1.7], 'q = 1', 'given', 14));
  },
  widget: ({ m, sg, options }) => {
    const t = Math.atan(m), wedges = (around: number, half: number): El2[] => [wedge(around - half, around + half, 3.6, 'accent'), wedge(around + PI - half, around + PI + half, 3.6, 'accent')];
    const negAround = sg > 0 ? PI / 2 : 0, posAround = sg > 0 ? 0 : PI / 2, halfNeg = sg > 0 ? PI / 2 - t : t, halfPos = PI / 2 - halfNeg;
    const wrongT = m === 1 ? Math.atan(2) : PI / 4, wrongHalf = sg > 0 ? PI / 2 - wrongT : wrongT;
    const cand: El2[][] = [wedges(negAround, halfNeg), wedges(posAround, halfPos), wedges(negAround, wrongHalf), [{ k: 'circle', c: [0, 0], r: 1, role: 'accent', fill: true }]];
    return { k: 'choice', options: options.map((j) => grid(2.8, ...cand[j]!)) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ m, sg }) => { const t = Math.atan(m), half = sg > 0 ? PI / 2 - t : t, c = sg > 0 ? PI / 2 : 0; return [wedge(c - half, c + half, 2.6, 'truth'), wedge(c + PI - half, c + PI + half, 2.6, 'truth'), txt([1.2, -2.4], 'q < 0', 'truth')]; },
  hints: ({ m, sg }) => [
    [ring(sg > 0 ? [0, 1] : [1, 0], 0.3)],
    [note([1.2, -2.4], sg > 0 ? 'q(0, 1) = −1' : 'q(1, 0) = −1')],
    [lineThru([1, m], 'hint', 3), lineThru([1, -m], 'hint', 3), note([-1.4, -2.4], 'q = 0 lines')],
    [wedge((sg > 0 ? PI / 2 : 0) - 0.25, (sg > 0 ? PI / 2 : 0) + 0.25, 2.2)],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: () => [note([-1.2, 2.0], 'that is q > 0')] }],
});

const DEGEN: { t: string; n: V2 }[] = [{ t: 'x²', n: [0, 1] }, { t: 'y²', n: [1, 0] }, { t: '(x + y)²', n: [1, -1] }, { t: '(x − y)²', n: [1, 1] }];
const formCard = (kind: number, di: number): Scene2 => {
  const els: El2[] = [];
  if (kind === 0) { const nn = dir2(DEGEN[di]!.n), a = perp(nn), s = 1 / len2(perp(DEGEN[di]!.n)); els.push(lineThru(nn, 'accent', 3, sc2(dir2(a), s), false, 2.5), lineThru(nn, 'accent', 3, sc2(dir2(a), -s), false, 2.5)); }
  if (kind === 1) els.push({ k: 'param', f: (s) => [Math.cosh(s), Math.sinh(s)], from: -1.5, to: 1.5, role: 'accent', width: 2.5 }, { k: 'param', f: (s) => [-Math.cosh(s), Math.sinh(s)], from: -1.5, to: 1.5, role: 'accent', width: 2.5 });
  if (kind === 2) els.push(circ([0, 0], 1, 'accent'));
  if (kind === 3) els.push({ k: 'param', f: (s) => [Math.exp(s) / Math.SQRT2, Math.exp(-s) / Math.SQRT2], from: -1.3, to: 1.3, role: 'accent', width: 2.5 }, { k: 'param', f: (s) => [-Math.exp(s) / Math.SQRT2, -Math.exp(-s) / Math.SQRT2], from: -1.3, to: 1.3, role: 'accent', width: 2.5 });
  const t = kind === 0 ? DEGEN[di]!.t : ['', 'x² − y²', 'x² + y²', '2xy'][kind]!;
  return scene2([-2.4, -2.4, 2.4, 2.4], { k: 'grid', step: 1, role: 'fixed' }, ...els, txt([-1.2, 2.0], `q = ${t}`, 'given', 20));
};
const degenerate = defineProbe<{ di: number; options: number[]; answer: number }, number>({
  id: 'linalg.indefinite-forms/degenerate', concept: 'linalg.indefinite-forms', pattern: 'pick-picture', prompt: 'Which form ignores some nonzero vector?', difficulty: 2,
  generate: (r) => ({ di: r.int(0, 3), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: () => scene2([-3, -2, 3, 2], txt([0, 1], 'Ψ(n, w) = 0', 'accent', 26), txt([0, 0], 'for every w', 'given', 20), txt([0, -1], 'curves: q = 1', 'fixed', 16)),
  widget: ({ di, options }) => ({ k: 'choice', options: options.map((j) => formCard(j, di)) }),
  truth: ({ answer }) => answer,
  reveal: ({ di }) => [txt([0, -1.7], `n ∥ (${DEGEN[di]!.n.map(fx).join(', ')})`, 'truth', 20)],
  hints: () => [
    [note([-1.9, 1.7], 'look for lines')],
    [note([1.9, 1.7], 'q blind to n')],
    [note([-1.9, -1.7], 'never closes up')],
    [note([1.9, -1.7], 'one letter missing')],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: () => [note([0, -1.7], 'indefinite, not blind')] }],
});

// ═════════════ linalg.vector-space-isomorphism ═════════════

/** The rows of ŵ as three stacked 3D labels. */
const skewRows = (w: V3, role: Role): El3[] => [[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]]
  .map((r, i) => t3([-1.1, 1.6, 2.3 - i * 0.4], `[ ${r.map(fx).map((x) => x.padStart(2, ' ')).join('  ')} ]`, role));const skewArrow = defineProbe<{ w: V3 }, V3>({
  id: 'linalg.vector-space-isomorphism/skew-arrow', concept: 'linalg.vector-space-isomorphism', pattern: 'place-point', prompt: 'Place the arrow tip matching W.', difficulty: 3,
  generate: (r) => { for (;;) { const w: V3 = [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)]; if (w.filter((x) => x !== 0).length >= 2) return { w }; } },
  scene: ({ w }) => scene3([{ k: 'floor', size: 3, step: 0.5 }, { k: 'frame3', g: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], len: 1, role: 'fixed' },
    t3([-2.1, 1.6, 1.9], 'W ='), ...skewRows(w, 'given'), t3([1.6, -1.2, -0.3], 'W = ŵ')], { distance: 7, target: [0, 0, 0.6] }),
  widget: () => ({ k: 'point3', start: [0, 0, 0] }),
  tolerance: 0.2,
  truth: ({ w }) => w,
  reveal: ({ w }) => [arr3(O3, w, 'truth', 'w')],
  hints: ({ w }) => [
    skewRows(w, 'hint'),
    [note3([1.4, -1.2, 1.7], 'w₁ = W₃₂')],
    [arr3(O3, [w[0], 0, 0], 'hint', `w₁ = ${fx(w[0])}`)],
    [arr3(O3, [w[0], 0, 0], 'hint'), arr3([w[0], 0, 0], [w[0], w[1], 0], 'hint', `w₂ = ${fx(w[1])}`)],
  ],
  misconceptions: [{ test: (p, { w }) => Math.hypot(p[0] + w[0], p[1] + w[1], p[2] + w[2]) < 0.2, hint: () => [note3([1.4, -1.2, 2.1], 'read above diagonal?')] }],
});

type Sp = { t: string; kind: 'full' | 'skew' | 'sym' | 'diag' | 'vec'; k: number; dim: number };
const SPACES: Record<string, Sp> = {
  m22: { t: '2×2', kind: 'full', k: 2, dim: 4 }, sk3: { t: 'skew 3×3', kind: 'skew', k: 3, dim: 3 }, sy2: { t: 'sym 2×2', kind: 'sym', k: 2, dim: 3 },
  dg3: { t: 'diag 3×3', kind: 'diag', k: 3, dim: 3 }, r2: { t: 'ℝ²', kind: 'vec', k: 2, dim: 2 }, r3: { t: 'ℝ³', kind: 'vec', k: 3, dim: 3 }, r4: { t: 'ℝ⁴', kind: 'vec', k: 4, dim: 4 }, r9: { t: 'ℝ⁹', kind: 'vec', k: 9, dim: 9 },
};
const GOOD: [string, string][] = [['m22', 'r4'], ['sk3', 'r3'], ['sy2', 'r3'], ['dg3', 'r3']];
const BAD: [string, string][] = [['r2', 'r3'], ['m22', 'r3'], ['sk3', 'r9'], ['sy2', 'r4']];
function spaceIcon(s: Sp, at: V2, cw = 0.42): El2[] {
  const out: El2[] = [];
  if (s.kind === 'vec') for (let i = 0; i < s.k; i++) { const c = Math.floor(i / 5), rr = i % 5; out.push(box(at[0] + c * cw, at[1] - rr * cw, at[0] + c * cw + cw * 0.9, at[1] - rr * cw - cw * 0.9, 'accent', true, 1.2)); }
  else for (let i = 0; i < s.k; i++) for (let j = 0; j < s.k; j++) {
    const free = s.kind === 'full' || (s.kind === 'diag' && i === j) || (s.kind === 'sym' && j >= i) || (s.kind === 'skew' && j > i);
    out.push(box(at[0] + j * cw, at[1] - i * cw, at[0] + j * cw + cw * 0.9, at[1] - i * cw - cw * 0.9, free ? 'accent' : 'fixed', free, 1.2, !free));
  }
  return out;
}
const cannotMatch = defineProbe<{ pairs: [string, string][]; options: number[]; answer: number }, number>({
  id: 'linalg.vector-space-isomorphism/cannot-match', concept: 'linalg.vector-space-isomorphism', pattern: 'pick-picture', prompt: 'Which pair can never be matched?', difficulty: 2,
  generate: (r) => { const g = r.shuffle([...GOOD]).slice(0, 2); return { pairs: [r.pick(BAD), g[0]!, g[1]!], ...shuffled(r, 0, [1, 2]) }; },
  scene: () => scene2([-3, -2, 3, 2], txt([0, 1], 'invertible linear match?', 'given', 22), txt([0, 0], 'filled = free number', 'accent', 18), txt([0, -1], 'dashed = forced', 'fixed', 16)),
  widget: ({ pairs, options }) => ({ k: 'choice', options: options.map((j) => {
    const [a, b] = pairs[j]!, A = SPACES[a]!, B = SPACES[b]!;
    return scene2([-2.6, -2.9, 2.6, 2.4], ...spaceIcon(A, [-2.2, 1.3]), txt([-1.5, 1.9], A.t, 'given', 15), txt([0, 0.2], '↔', 'given', 26), ...spaceIcon(B, [1.2, 1.3]), txt([1.6, -1.2], B.t, 'given', 15));
  }) }),
  truth: ({ answer }) => answer,
  reveal: ({ pairs }) => { const [a, b] = pairs[0]!; return [txt([0, -1.7], `${SPACES[a]!.dim} ≠ ${SPACES[b]!.dim} free`, 'truth', 20)]; },
  hints: () => [
    [note([-1.9, 1.7], 'count free numbers')],
    [note([1.9, 1.7], 'match needs equal')],
    [note([-1.9, -1.7], 'dashed: not free')],
    [note([1.9, -1.7], 'skew 3×3: 3')],
  ],
  misconceptions: [{ test: (p, { pairs, options }) => SPACES[pairs[options[p]!]![0]]!.kind === 'skew', hint: () => [note([0, -1.7], 'skew has only 3')] }],
});

// ═════════════ linalg.det-multilinear ═════════════
const stretchSketch = defineProbe<{ v1: V2; v2: V2 }, number[]>({
  id: 'linalg.det-multilinear/stretch-sketch', concept: 'linalg.det-multilinear', pattern: 'sketch-curve', prompt: 'Sketch the signed area against the stretch s.', difficulty: 2,
  generate: (r) => { for (;;) { const v1: V2 = [r.int(-1, 2), r.int(-1, 1)], v2: V2 = [r.int(-1, 1), r.int(1, 2)], d = v1[0] * v2[1] - v1[1] * v2[0]; if (d !== 0 && Math.abs(d) <= 3 && len2(v1) >= 1) return { v1, v2 }; } },
  scene: ({ v1, v2 }) => {
    const c: V2 = [-4.6, -0.6], d = v1[0] * v2[1] - v1[1] * v2[0];
    return scene2([-7.6, -3.8, 7.8, 3.8],
      ...panelGrid(c, 2.8), { k: 'polyline', pts: [c, add2(c, v1), add2(add2(c, v1), v2), add2(c, v2)], closed: true, fill: true, role: 'given' },
      arr(c, add2(c, v1), 'accent', 's·v₁'), arr(c, add2(c, v2), 'y', 'v₂'), txt([-4.6, 3.1], `area at s = 1: ${d}`),
      seg([1, 0], [7, 0], 'fixed', 1.5), seg([4, -3.4], [4, 3.4], 'fixed', 1),
      ...[-2, -1, 0, 1, 2].map((s) => txt([4 + 1.5 * s, -0.35], String(s), 'fixed', 13)), txt([7.4, 0.4], 's'),
      ...[-6, -4, -2, 2, 4, 6].map((y) => txt([3.55, y * 0.5], String(y), 'fixed', 12)), txt([4.9, 3.5], 'area'),
      dot2([5.5, d * 0.5], 'given', 's = 1'));
  },
  widget: () => ({ k: 'sketch', from: 1, to: 7, samples: 25, yMin: -3.4, yMax: 3.4 }),
  truth: ({ v1, v2 }) => { const d = v1[0] * v2[1] - v1[1] * v2[0]; return Array.from({ length: 25 }, (_, i) => 0.5 * d * (-2 + i / 6)); },
  reveal: ({ v1, v2 }) => { const d = v1[0] * v2[1] - v1[1] * v2[0]; return [seg([1, -d], [7, d], 'truth', 3), txt([5.8, -2.8], 'straight line', 'truth')]; },
  hints: ({ v1, v2 }) => {
    const d = v1[0] * v2[1] - v1[1] * v2[0];
    return [
      [ring([5.5, d * 0.5], 0.35)],
      [note([5.8, -2.8], 's = 0: flat')],
      [mark([4, 0], 's = 0'), mark([7, d], 's = 2')],
      [mark([2.5, -d * 0.5], 's = −1: flipped')],
    ];
  },
  misconceptions: [{ test: (p, { v1, v2 }) => { const d = v1[0] * v2[1] - v1[1] * v2[0]; return p[0]! * d > 0; }, hint: () => [note([2.5, 2.8], 'negative s flips')] }],
});

const SWAPS = [[0, 1], [1, 2], [0, 2]] as const;
const swapsVol = defineProbe<{ vs: [V3, V3, V3]; sw: number[] }, number>({
  id: 'linalg.det-multilinear/swaps', concept: 'linalg.det-multilinear', pattern: 'set-value', prompt: 'Signed volume after the swaps?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const vs: [V3, V3, V3] = [[r.int(1, 2), 0, r.int(0, 1)], [r.int(-1, 0), r.int(1, 2), 0], [0, r.int(-1, 1), r.int(1, 2)]];
      const V = det([[vs[0][0], vs[1][0], vs[2][0]], [vs[0][1], vs[1][1], vs[2][1]], [vs[0][2], vs[1][2], vs[2][2]]]);
      if (Math.abs(V) < 1 || Math.abs(V) > 8) continue;
      return { vs, sw: Array.from({ length: r.pick([1, 1, 2]) }, () => r.int(0, 2)) };
    }
  },
  scene: ({ vs, sw }) => {
    const V = Math.round(det([[vs[0][0], vs[1][0], vs[2][0]], [vs[0][1], vs[1][1], vs[2][1]], [vs[0][2], vs[1][2], vs[2][2]]]));
    const nm = ['v₁', 'v₂', 'v₃'];
    return scene3([{ k: 'floor', size: 4, step: 0.5 }, ...box3(vs[0], vs[1], vs[2], 'fixed'), arr3(O3, vs[0], 'x', 'v₁'), arr3(O3, vs[1], 'y', 'v₂'), arr3(O3, vs[2], 'z', 'v₃'),
      t3([-1.6, 1.4, 3.0], `det[v₁ v₂ v₃] = ${fx(V)}`), ...sw.map((k, j) => t3([-1.6, 1.4, 2.6 - j * 0.35], `swap ${nm[SWAPS[k]![0]]}, ${nm[SWAPS[k]![1]]}`, 'accent'))], { distance: 7.5, target: [0.6, 0.6, 1] });
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, display: 'slider', start: 0 }),
  truth: ({ vs, sw }) => Math.round(det([[vs[0][0], vs[1][0], vs[2][0]], [vs[0][1], vs[1][1], vs[2][1]], [vs[0][2], vs[1][2], vs[2][2]]])) * (sw.length % 2 ? -1 : 1),
  reveal: ({ vs, sw }) => { const V = Math.round(det([[vs[0][0], vs[1][0], vs[2][0]], [vs[0][1], vs[1][1], vs[2][1]], [vs[0][2], vs[1][2], vs[2][2]]])); return [t3([1.5, -1.2, -0.3], `${fx(V)} × (−1)^${sw.length} = ${fx(V * (sw.length % 2 ? -1 : 1))}`, 'truth')]; },
  hints: ({ sw }) => [
    [ring3([0.5, 0.5, 0.5], 0.5)],
    [note3([2.6, 1.6, 3.1], 'same box, reordered')],
    [note3([2.6, 1.6, 2.75], 'each swap: × (−1)')],
    [note3([2.6, 1.6, 2.4], `${sw.length} swap${sw.length > 1 ? 's' : ''}`)],
  ],
  misconceptions: [{ test: (p, { vs, sw }) => p === -Math.round(det([[vs[0][0], vs[1][0], vs[2][0]], [vs[0][1], vs[1][1], vs[2][1]], [vs[0][2], vs[1][2], vs[2][2]]])) * (sw.length % 2 ? -1 : 1), hint: ({ sw }) => [note3([0, 0, 2.6], sw.length % 2 ? 'a swap flips' : 'two flips cancel')] }],
});

export const probes = [
  detPanels, twoMirrors, chainDet,
  aatx, reach, zeroX,
  perpPart, projTwice, projKernel,
  squashNull, fromN, nullSketch,
  turnedStretch, simOrder, simPick,
  shiftedTurn, cubePick, expOrder,
  turnShift, originMoves, midpoint,
  normStretch, seriesBound, productBound,
  transArea, sameDet, orthoDets,
  hopAcross, perpSet, matchU,
  undoOrder, placeInverse, pickUndo,
  runBack, skewT, pathSketch,
  collapse, setK, crusher,
  colsBeforeAfter, whichChanges, zeroArrow,
  condRatio, makeCircle, sensitive,
  longTip, shortAxis, rankOneImg,
  nullDir, matchSubs, countNull,
  commonLine, interDim, tiltPlane,
  blockDet, shearSame, rotRot,
  zeroValley, pickSemi, eigShift,
  largestEps, eigSketch,
  eigenFrame, whichPerp, spectralImage,
  diagRoot, ellipseRoot, whichSquares,
  readsTarget, sumReading,
  dualLine, dualCoords,
  annPlanes, annDim,
  formDial, formDouble, dotForm,
  negRegion, degenerate,
  skewArrow, cannotMatch,
  stretchSketch, swapsVol,
];
