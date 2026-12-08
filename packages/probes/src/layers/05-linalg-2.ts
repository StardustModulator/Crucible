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
/** A wedge (filled sector, both straight edges drawn) from c between angles a0 and a1. */
const wedge = (a0: number, a1: number, r: number, role: Role = 'hint', c: P2 = [0, 0]): El2 =>
  ({ k: 'polyline', pts: [v2(c), ...Array.from({ length: 33 }, (_, i) => add2(c, sc2(unit(a0 + ((a1 - a0) * i) / 32), r))), v2(c)], closed: true, fill: true, role, width: 2 });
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
const sub3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!];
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
/** A map with determinant d that stretches one axis (0: x, 1: y) with a little shear, drawn by what it does to the unit square. */
function mapWithDet(r: import('../kit.ts').Rng, d: number, axis: 0 | 1): Mx {
  const s = r.pick([0, 0.5, 1]);
  return axis === 0 ? [[d, s], [0, 1]] : [[1, 0], [s, d]];
}
/** Panel centres for B, A and AB; the AB panel is zoomed out (grid step k) so the product always fits. */
const DPX = [0, 8.8, 17.6] as const;
const abZoom = (A: Mx, B: Mx) => { const m = Math.max(...img(mul(A, B), SQ).flatMap((p) => p.map(Math.abs))); return m <= 3.1 ? 1 : m <= 6.2 ? 0.5 : 1 / 3; };
const detPanels = defineProbe<{ a: number; b: number; A: Mx; B: Mx; show: boolean }, number>({
  id: 'linalg.det-product/signed-area', concept: 'linalg.det-product', pattern: 'set-value', prompt: 'Signed area after B, then A?', difficulty: 2,
  generate: (r) => {
    const a = r.pick([-3, -2, 2, 3]), b = r.pick([-3, -2, 2, 3]), ax = r.pick([0, 1] as const);
    return { a, b, A: mapWithDet(r, a, ax), B: mapWithDet(r, b, ax === 0 ? 1 : 0), show: r.pick([true, false]) };
  },
  scene: ({ a, b, A, B, show }) => {
    const k = abZoom(A, B);
    return scene2([-3.6, -4.7, 21.2, 4.6],
      ...panelGrid([DPX[0], 0], 3.4), unitSq([DPX[0], 0]), ...square(B, [DPX[0], 0]), txt([DPX[0], 4.0], show ? `B: det = ${fx(b)}` : 'B: det ?'),
      ...panelGrid([DPX[1], 0], 3.4), unitSq([DPX[1], 0]), ...square(A, [DPX[1], 0]), txt([DPX[1], 4.0], show ? `A: det = ${fx(a)}` : 'A: det ?'),
      ...panelGrid([DPX[2], 0], 3.4, k), unitSq([DPX[2], 0], k), txt([DPX[2], 4.0], 'B, then A: ?', 'accent'),
      arr([3.75, 0], [5.05, 0], 'accent'), txt([4.4, 0.45], 'then', 'accent', 15),
      arr([12.55, 0], [13.85, 0], 'accent'), txt([13.2, 0.45], 'both', 'accent', 15),
      k < 1 && txt([DPX[2] + 2.2, -3.0], `cell = 1`, 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, display: 'slider', start: 0 }),
  truth: ({ A, B }) => Math.round(det(mul(A, B))),
  reveal: ({ a, b, A, B }) => {
    const k = abZoom(A, B), AB = mul(A, B), c: V2 = [DPX[2], 0];
    return [shape(AB, SQ, 'truth', c, true, k), arr(c, add2(c, sc2(ap(AB, [1, 0]), k)), 'x', undefined, 3), arr(c, add2(c, sc2(ap(AB, [0, 1]), k)), 'y', undefined, 3),
      txt([DPX[2], -4.15], `${fx(b)} × ${fx(a)} = ${fx(a * b)}`, 'truth', 22)];
  },
  hints: ({ a, b }) => [
    [ring([DPX[0], 0.6], 2), ring([DPX[1], 0.6], 2)],
    [note([DPX[2], 2.6], a * b > 0 ? (a < 0 ? 'two flips: +' : 'no flip: +') : 'one flip: −')],
    [note([DPX[2], -2.2], `|area| > ${Math.max(Math.abs(a), Math.abs(b))}`)],
    [note([DPX[0], -4.15], `det ${fx(b)}`), note([DPX[1], -4.15], `det ${fx(a)}`)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => a + b !== a * b && p === a + b, hint: () => [note([DPX[2], 1.6], 'scales multiply')] },
    { test: (p, { a, b }) => p === -a * b, hint: () => [note([DPX[2], 1.6], 'count the flips')] },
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
      Math.abs(dot(a, a) - 1) < 1e-9
        ? [note([-3.2, 3.3], `a·x = ${fx(s)}`), seg(x, sc2(a, s), 'hint', 1.5, true)]
        : [note([-3.2, 3.3], `a·x = ${fx(s)}`), ...Array.from({ length: Math.ceil(Math.abs(s) - 1e-9) }, (_, k) =>
          arr(sc2(a, Math.sign(s) * k), sc2(a, Math.sign(s) * Math.min(k + 1, Math.abs(s))), 'hint', k === Math.ceil(Math.abs(s) - 1e-9) - 1 ? `${fx(s)}·a` : undefined, 2.5))],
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
  scene: ({ a, xs }) => grid(3.2, arr([0, 0], sc2(dir2(a), 1.6), 'accent', 'a', 3.5), { k: 'dots', pts: xs, role: 'given', size: 5 }, txt([-1.8, 2.8], 'inputs x')),
  widget: ({ a, options }) => {
    const u = dir2(a), big: V2[] = [[-3, -3], [3, -3], [3, 3], [-3, 3]];
    const cand: El2[][] = [
      [lineThru(u, 'accent', 5, [0, 0], false, 4)],
      [lineThru(perp(u), 'accent', 5, [0, 0], false, 4)],
      [{ k: 'polyline', pts: big, closed: true, fill: true, role: 'accent' }],
      [seg([0, 0], sc2(u, 5), 'accent', 4)],
    ];
    return { k: 'choice', options: options.map((k) => grid(3.2, ...cand[k]!, arr([0, 0], sc2(u, 1.6), 'given', 'a'))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ a }) => [lineThru(a, 'truth', 5, [0, 0], false, 4), txt([-1.8, -2.8], '(a·x) a', 'truth')],
  hints: ({ a, xs }) => {
    const u = dir2(a), im = xs.map((x) => sc2(u, dot(u, x)));
    return [
      [ring(sc2(dir2(a), 1.6), 0.4)],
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

/** project-twice variants: 0 P(Px) → Px; 1 (I − P)(Px) → 0; 2 P(x − Px) → 0. */
const PT_ASK = ['Where does P(Px) land?', 'Where does (I − P)(Px) land?', 'Where does P(x − Px) land?'];
const ptW = (tilt: number): V3 => [0, -Math.sin(tilt), Math.cos(tilt)];
const ptPx = (tilt: number, x: V3): V3 => { const w = ptW(tilt); return add3(x, sc3(w, -dot(w, x))); };
const dist3 = (p: readonly number[], q: readonly number[]) => Math.hypot(p[0]! - q[0]!, p[1]! - q[1]!, p[2]! - q[2]!);
const projTwice = defineProbe<{ tilt: number; x: V3; v: number }, V3>({
  id: 'linalg.projection-matrix/project-twice', concept: 'linalg.projection-matrix', pattern: 'place-point', prompt: 'Project Px again: where does it land?', difficulty: 2,
  promptFor: ({ v }) => PT_ASK[v]!,
  generate: (r) => ({ tilt: r.pick([0, 20, -20, 30]) * DEG, x: [r.pick([-1, -0.5, 0.5, 1]), r.pick([-1, -0.5, 0.5, 1]), r.pick([1, 1.4])], v: r.int(0, 2) }),
  scene: ({ tilt, x }) => scene3([
    { k: 'plane3', point: O3, normal: ptW(tilt), size: 3.4, role: 'fixed' },
    arr3(O3, ptW(tilt), 'accent', 'ω'),
    { k: 'point3', at: O3, role: 'fixed', size: 0.05 },
    { k: 'point3', at: x, role: 'given', label: 'x' },
    t3([-1.4, 1.4, 1.9], 'P = I − ωωᵀ'),
  ], { distance: 5.6, target: [0, 0, 0.4] }),
  widget: ({ x }) => ({ k: 'point3', start: add3(x, [0.6, 0, 0.5]) }),
  tolerance: 0.2,
  truth: ({ tilt, x, v }) => (v === 0 ? ptPx(tilt, x) : O3),
  reveal: ({ tilt, x, v }) => {
    const Px = ptPx(tilt, x), d = sub3(x, Px);
    return v === 0
      ? [{ k: 'segment3', a: x, b: Px, role: 'truth', dash: true }, { k: 'point3', at: Px, role: 'truth', size: 0.11, label: 'P(Px) = Px' }]
      : v === 1
        ? [{ k: 'point3', at: Px, role: 'given', label: 'Px' }, { k: 'point3', at: O3, role: 'truth', size: 0.11, label: 'no ω part' }]
        : [arr3(O3, d, 'truth', 'x − Px'), { k: 'point3', at: O3, role: 'truth', size: 0.11, label: 'dropped to 0' }];
  },
  hints: ({ tilt, x, v }) => {
    const w = ptW(tilt), Px = ptPx(tilt, x), d = sub3(x, Px);
    return [
      [ring3(x, 0.22)],
      [nudge3(add3(x, sc3(w, 0.15)), add3(x, sc3(w, -0.6)), 'P drops along ω')],
      [{ k: 'segment3', a: x, b: Px, role: 'hint' }, { k: 'point3', at: Px, role: 'hint', label: 'Px' }],
      v === 0 ? [ring3(Px, 0.22), note3(add3(Px, [0, 0, -0.45]), 'already on plane')]
        : v === 1 ? [ring3(Px, 0.22), note3(add3(Px, [0, 0, -0.45]), 'ω part of Px?')]
          : [arr3(O3, d, 'hint', 'x − Px'), note3(add3(d, [0, 0, 0.35]), 'along ω')],
    ];
  },
  misconceptions: [
    { test: (p, { x }) => dist3(p, x) < 0.25, hint: ({ x }) => [note3(add3(x, [0, 0, 0.4]), 'P never lifts')] },
    { test: (p, { tilt, x, v }) => v === 0 && dist3(p, add3(x, sc3(ptW(tilt), -2 * dot(ptW(tilt), x)))) < 0.25, hint: () => [note3([0, 0, 1.6], 'no second drop')] },
    { test: (p, { tilt, x, v }) => v === 1 && dist3(p, ptPx(tilt, x)) < 0.25, hint: () => [note3([0, 0, 1.6], 'keep only the ω part')] },
    { test: (p, { tilt, x, v }) => v === 2 && dist3(p, sub3(x, ptPx(tilt, x))) < 0.25, hint: () => [note3([0, 0, 1.6], 'P removes the ω part')] },
    { test: (p, { tilt, x, v }) => v !== 0 && dist3(p, ptPx(tilt, x)) >= 0.25 && dist3(p, sub3(x, ptPx(tilt, x))) >= 0.25 && dist3(p, O3) > 0.2 && Math.abs(dot(ptW(tilt), p)) < 0.15, hint: () => [note3([0, 0, 1.6], 'nothing is left')] },
  ],
});

const W3S: V3[] = [[0, 0, 1], [1, 0, 0], [0, 1, 0], v3(normalize([1, 1, 0])), v3(normalize([1, 0, 1])), v3(normalize([0, 1, 1])), v3(normalize([-1, 1, 1]))];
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
  reveal: ({ rk }) => [
    t3([0, 0, -0.4], `3 − ${rk} = ${3 - rk}`, 'truth'), { k: 'point3', at: [0, 1.6, 0.6], role: 'truth', size: 0.06 },
    ...(rk === 2 ? [{ k: 'segment3', a: [0, -1.6, -0.1], b: [0, -1.6, 1.1], role: 'truth', width: 4 } as El3, t3([0.35, -1.6, -0.25], 'to 0', 'truth')]
      : rk === 1 ? [{ k: 'plane3', point: [0, -1.6, 0.5], normal: [1, 0, 0], size: 1.15, role: 'truth', opacity: 0.45 } as El3, t3([0.35, -1.6, -0.25], 'to 0', 'truth')]
        : [{ k: 'point3', at: [0, -1.6, 0.5], role: 'truth', size: 0.08, label: 'only 0' } as El3]),
    { k: 'segment3', a: [0, -1.6, 0.5], b: [0, 1.6, 0.6], role: 'truth', dash: true },
  ],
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
    [seg([0, 0], [0, nn], 'hint', 4), note([0.9, 0.6], 'rank 0?')],
    [nudge([nn / 2 - 1, nn / 2 + 1.5], [nn / 2 + 1, nn / 2 - 0.5], 'rank ↑, nullity ↓')],
    [mark([0, nn], `rank 0`), mark([nn, 0], `rank ${nn}`)],
    [mark([2, nn - 2]), note([1.1, nn - 2.55], `2 + ${nn - 2} = ${nn}`)],
  ],
  misconceptions: [{ test: (p, { nn }) => p[p.length - 1]! > p[0]! - nn / 2, hint: ({ nn }) => [note([nn / 2, nn - 0.4], 'it must fall')] }],
});

// ═════════════ linalg.similarity ═════════════
const tsM = (th: number, k: number) => chain(R(th), D2(k, 1), R(-th));
const turnedStretch = defineProbe<{ th: number; k: number; v: V2 }, V2>({
  id: 'linalg.similarity/turned-stretch', concept: 'linalg.similarity', pattern: 'place-point', prompt: 'Where does PAP⁻¹ send v?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const th = r.pick([30, 45, 60, 120, 135, 150]), k = r.pick([2, 3]), v = r.pick<V2>([[1.5, 0], [0, 1.5]]);
      const t = ap(tsM(th, k), v);
      if (Math.max(Math.abs(t[0]), Math.abs(t[1])) <= 3.2) return { th, k, v };
    }
  },
  scene: ({ th, k, v }) => grid(3.6,
    { k: 'frame', pose: { t: th * DEG, x: 0, y: 0 }, len: 0.9, role: 'fixed', dash: true },
    lineThru(unit(th * DEG), 'fixed', 5),
    dot2(v, 'given', 'v', 8),
    txt([-2.4, -2.6], `A: x × ${k}`), txt([-2.4, -3.2], `P: turn ${th}°`),
    txt(sc2(unit(th * DEG), 2.2), 'u', 'fixed')),
  widget: () => ({ k: 'point', start: [1, -3], snap: 0.1 }),
  tolerance: 0.2,
  truth: ({ th, k, v }) => ap(tsM(th, k), v),
  reveal: ({ th, k, v }) => [truthPoint(ap(tsM(th, k), v), 'PAP⁻¹v'), ell(tsM(th, k), 'truth', [0, 0], 1.5, true)],
  hints: ({ th, k, v }) => {
    const u = unit(th * DEG), a = dot(u, v);
    return [
      [ring(sc2(u, 2.2), 0.4)],
      [nudge(v, add2(v, sc2(u, Math.sign(a) * 0.9)), `× ${k} along u`)],
      [ell(tsM(th, k), 'hint', [0, 0], 1.5, true), circ([0, 0], 1.5, 'hint', true)],
      [arr([0, 0], sc2(u, a), 'hint', 'u part'), arr(sc2(u, a), v, 'hint', 'stays')],
    ];
  },
  misconceptions: [
    { test: (p, { k, v }) => near(p, ap(D2(k, 1), v), 0.25), hint: () => [note([-2.2, -2], 'stretch along u')] },
    { test: (p, { th, k, v }) => near(p, ap(chain(R(-th), D2(k, 1), R(th)), v), 0.25), hint: () => [note([-2.2, -2], 'turn other way')] },
  ],
});

const simTiles = (g: number, k: number) => [`turn ${fx(g)}°`, `x × ${k}`, `turn ${fx(-g)}°`];
const simOrder = defineProbe<{ th: number; k: number; shown: number[] }, number[]>({
  id: 'linalg.similarity/order', concept: 'linalg.similarity', pattern: 'order-steps', prompt: 'Order the product, left to right.', difficulty: 2,
  generate: (r) => ({ th: r.pick([30, 45, 60, 120, 135]) * r.sign(), k: r.pick([2, 3]), shown: scramble(r, 3) }),
  scene: ({ th, k }) => scene2([-4.4, -3, 8.4, 3.4],
    ...panelGrid([0, 0], 2.6),
    circ([0, 0], 1, 'fixed', true), ell(tsM(th, k), 'accent'),
    lineThru(unit(th * DEG), 'fixed', 2.6), txt(sc2(unit(th * DEG), 2.2), 'u', 'fixed'),
    txt([0, 3], `goal: × ${k} along u`, 'accent')),
  widget: ({ th, k, shown }) => ({ k: 'order', tiles: shown.map((j) => simTiles(th, k)[j]!) }),
  truth: ({ shown }) => orderTruth(shown),
  reveal: ({ th }) => [txt([5.4, 1.4], 'P · A · P⁻¹', 'truth', 26), txt([5.4, 0.5], `P = turn ${fx(th)}°`, 'truth', 18), arr([0, 0], [2, 0], 'truth', 'P⁻¹u'), arr([0, 0], sc2(unit(th * DEG), 2), 'truth')],
  hints: ({ th }) => [
    [ring([0, 0], 2.2)],
    [note([5.4, -0.8], 'rightmost acts first')],
    [note([5.4, -1.6], 'first: u → x')],
    [arr([0, 0], sc2(unit(th * DEG), 1.6), 'hint'), arr([0, 0], [1.6, 0], 'hint', 'turned u'), ...turnMark([0, 0], 1.1, th * DEG, 0, 'hint')],
  ],
  misconceptions: [{ test: (p, { shown }) => p.map((j) => shown[j]).join() === '2,1,0', hint: () => [note([5.4, -2.5], 'right factor turns u first')] }],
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
/** Linear changes of basis P (a matrix always fixes 0, so P stretches or shears, never shifts). */
const PMAPS: { M: Mx; t: string; ti: string }[] = [
  { M: D2(2, 1), t: 'x × 2', ti: 'x ÷ 2' }, { M: D2(1, 2), t: 'y × 2', ti: 'y ÷ 2' },
  { M: [[1, 1], [0, 1]], t: 'shear right', ti: 'shear left' }, { M: [[1, 0], [1, 1]], t: 'shear up', ti: 'shear down' },
];
/** e^(PAP⁻¹) when e^A turns by θ: P R(θ) P⁻¹. */
const conjTurn = (th: number, P: Mx): Mx => chain(P, R(th), inv(P)!);
const stretchedTurn = defineProbe<{ th: number; pi: number; v: V2 }, V2>({
  id: 'linalg.exp-similarity/stretched-turn', concept: 'linalg.exp-similarity', pattern: 'place-point', prompt: 'Where does e^(PAP⁻¹) send v?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const th = r.pick([90, -90]), pi = r.int(0, 3), v: V2 = [r.int(-2, 2), r.int(-2, 2)], P = PMAPS[pi]!.M;
      const q = ap(conjTurn(th, P), v);
      if (len2(v) < 1 || Math.max(...q.map(Math.abs)) > 3.6 || near(q, ap(R(th), v), 0.9) || near(q, ap(chain(inv(P)!, R(th), P), v), 0.6)
        || near(q, ap(conjTurn(-th, P), v), 0.9) || near(q, [-3.5, -3.5], 1)) continue;
      return { th, pi, v };
    }
  },
  scene: ({ th, pi, v }) => grid(4,
    circ([0, 0], 1, 'fixed', true), ell(PMAPS[pi]!.M, 'fixed', [0, 0], 1, false, 'P(circle)'),
    ...turnMark([0, 0], 0.55, 0, th * DEG, 'accent'),
    txt([-2.5, 3.5], `e^A: turn ${th}°`, 'accent'), txt([-2.5, 2.9], `P: ${PMAPS[pi]!.t}`),
    dot2(v, 'given', 'v', 8)),
  widget: () => ({ k: 'point', start: [-3.5, -3.5], snap: 0.25 }),
  truth: ({ th, pi, v }) => ap(conjTurn(th, PMAPS[pi]!.M), v),
  reveal: ({ th, pi, v }) => {
    const P = PMAPS[pi]!.M;
    return [{ k: 'param', f: (t) => ap(conjTurn(th * t, P), v), from: 0, to: 1, role: 'truth', width: 2.5, dash: true }, truthPoint(ap(conjTurn(th, P), v), 'e^(PAP⁻¹)v'),
      txt([2.4, -3.5], '= P e^A P⁻¹', 'truth')];
  },
  hints: ({ th, pi, v }) => {
    const P = PMAPS[pi]!.M, u = ap(inv(P)!, v), ru = ap(R(th), u);
    return [
      [ring(v, 0.45)],
      [note([2.4, -3.5], '= P e^A P⁻¹')],
      [{ k: 'param', f: (t) => ap(conjTurn(t * 360, P), v), from: 0, to: 1, role: 'hint', width: 2, dash: true }, note(add2(ap(P, [0, -len2(u)]), [0, -0.45]), 'stays on this')],
      [mark(u, 'P⁻¹v'), ...turnMark([0, 0], len2(u), ang(u), ang(u) + th * DEG, 'hint'), mark(ru, 'turned')],
    ];
  },
  misconceptions: [
    { test: (q, { th, v }) => near(q, ap(R(th), v), 0.3), hint: () => [note([-2.4, -3.5], 'P bends the path')] },
    { test: (q, { th, pi, v }) => { const P = PMAPS[pi]!.M; return near(q, ap(chain(inv(P)!, R(th), P), v), 0.3); }, hint: () => [note([-2.4, -3.5], 'P⁻¹ acts first')] },
    { test: (q, { th, pi, v }) => near(q, ap(conjTurn(-th, PMAPS[pi]!.M), v), 0.3), hint: () => [note([-2.4, -3.5], 'turn the other way')] },
  ],
});

/** Card texts for (PAP⁻¹)ᵏ: the truth, then four tempting wrong forms. */
const powCards = (k: number) => { const s = SUP[k]!; return [`P A${s} P⁻¹`, `P${s} A${s} P⁻${s}`, `A${s}`, `${k} PAP⁻¹`, `P A${s} P`]; };
const cubePick = defineProbe<{ k: number; options: number[]; answer: number }, number>({
  id: 'linalg.exp-similarity/cube', concept: 'linalg.exp-similarity', pattern: 'pick-picture', prompt: 'Which equals the power of PAP⁻¹?', difficulty: 2,
  promptFor: ({ k }) => `Which equals (PAP⁻¹)${SUP[k]}?`,
  generate: (r) => { const k = r.pick([2, 3, 4]); return { k, ...shuffled(r, 0, r.shuffle([1, 2, 3, 4]).slice(0, 3)) }; },
  scene: ({ k }) => {
    const W = 3 * k, tiles = Array.from({ length: W }, (_, i) => ['P', 'A', 'P⁻¹'][i % 3]!);
    return scene2([-0.6, -2.2, W + 0.6, 3],
      txt([W / 2, 2.3], `(PAP⁻¹)${SUP[k]}`, 'given', 26),
      ...tiles.flatMap((t, i): El2[] => [{ k: 'polyline', pts: [[i + 0.08, 0], [i + 0.92, 0], [i + 0.92, 0.9], [i + 0.08, 0.9]], closed: true, role: 'fixed', width: 1.5 }, txt([i + 0.5, 0.45], t)]));
  },
  widget: ({ k, options }) => ({ k: 'choice', options: options.map((j) => scene2([-2, -1, 2, 1], txt([0, 0], powCards(k)[j]!, 'accent', 24))) }),
  truth: ({ answer }) => answer,
  reveal: ({ k }) => [txt([1.5 * k, -1.5], `= P A${SUP[k]} P⁻¹`, 'truth', 24)],
  hints: ({ k }) => {
    const seams = Array.from({ length: k - 1 }, (_, j) => 3 * (j + 1));
    const cross = (x: number): El2[] => [seg([x - 0.9, 0], [x + 0.9, 0.9], 'hint', 3), seg([x - 0.9, 0.9], [x + 0.9, 0], 'hint', 3)];
    return [
      seams.map((x) => ring([x, 0.45], 0.75)),
      [note([1.5 * k, -0.6], 'P⁻¹P = I')],
      cross(seams[0]!),
      [...seams.flatMap(cross), note([1.5 * k, -1.5], `${'A '.repeat(k)}left`)],
    ];
  },
  misconceptions: [
    { test: (p, { options }) => options[p] === 1, hint: ({ k }) => [note([1.5 * k, 1.45], 'inner P’s cancel')] },
    { test: (p, { options }) => options[p] === 3, hint: ({ k }) => [note([1.5 * k, 1.45], 'a power, not k times')] },
    { test: (p, { options }) => options[p] === 4, hint: ({ k }) => [note([1.5 * k, 1.45], 'last factor is P⁻¹')] },
    { test: (p, { options }) => options[p] === 2, hint: ({ k }) => [note([1.5 * k, 1.45], 'outer P, P⁻¹ stay')] },
  ],
});

/** Order-widget truth for an arbitrary target sequence of canonical tile ids. */
const seqTruth = (shown: readonly number[], seq: readonly number[]) => seq.map((c) => shown.indexOf(c));
/** Canonical order for the order probe: tiles 0 P, 1 e^A, 2 P⁻¹; flip means the target is e^(P⁻¹AP). */
const expSeq = (flip: boolean, written: boolean) => (written !== flip ? [0, 1, 2] : [2, 1, 0]);
const expOrder = defineProbe<{ th: number; pi: number; flip: boolean; written: boolean; shown: number[] }, number[]>({
  id: 'linalg.exp-similarity/order', concept: 'linalg.exp-similarity', pattern: 'order-steps', prompt: 'Order the steps as they act.', difficulty: 2,
  promptFor: ({ written }) => (written ? 'Order the factors as written, left to right.' : 'Order the steps as they act.'),
  generate: (r) => {
    const th = r.pick([90, -90]), pi = r.int(0, 3), flip = r.pick([false, true]), written = r.pick([false, true]), seq = expSeq(flip, written);
    let shown: number[];
    do shown = r.shuffle([0, 1, 2]); while (shown.every((x, j) => x === seq[j]));
    return { th, pi, flip, written, shown };
  },
  scene: ({ th, pi, flip }) => {
    const P = PMAPS[pi]!.M, G = flip ? inv(P)! : P, tip = ap(G, unit(PI / 4));
    return grid(3.5,
      circ([0, 0], 1, 'fixed', true), ...turnMark([0, 0], 0.5, 0, th * DEG, 'fixed'),
      ell(G, 'accent', [0, 0], 1, false), arr(tip, ap(G, unit(PI / 4 + Math.sign(th) * 0.25)), 'accent'), txt(add2(sc2(tip, 1.25), [0, 0.25]), 'goal', 'accent', 15),
      txt([-2.1, 3.0], flip ? 'e^(P⁻¹AP)' : 'e^(PAP⁻¹)', 'accent', 26),
      txt([2.0, 3.1], `e^A: turn ${th}°`, 'given', 15), txt([2.0, 2.55], `P: ${PMAPS[pi]!.t}`, 'given', 15));
  },
  widget: ({ pi, shown }) => ({ k: 'order', tiles: shown.map((j) => [`P: ${PMAPS[pi]!.t}`, 'e^A: turn', `P⁻¹: ${PMAPS[pi]!.ti}`][j]!) }),
  truth: ({ flip, written, shown }) => seqTruth(shown, expSeq(flip, written)),
  reveal: ({ flip }) => {
    const toks = flip ? ['P⁻¹', 'e^A', 'P'] : ['P', 'e^A', 'P⁻¹'];
    return [...toks.map((t, j) => txt([-1.3 + 1.3 * j, -2.9], t, 'truth', 24)), ...['3', '2', '1'].map((s, j) => txt([-1.3 + 1.3 * j, -2.25], s, 'truth', 14)),
      arr([1.5, -3.4], [-1.5, -3.4], 'truth', undefined, 2)];
  },
  hints: ({ flip, written, pi }) => {
    const wr = flip ? '= P⁻¹ e^A P' : '= P e^A P⁻¹', first = written ? (flip ? 'P⁻¹' : 'P') : (flip ? 'P' : 'P⁻¹');
    return written ? [
      [under([-2.1, 3.0], 1.3)],
      [note([2.0, -2.0], flip ? '(P⁻¹AP)ᵏ = P⁻¹AᵏP' : '(PAP⁻¹)ᵏ = PAᵏP⁻¹')],
      [note([2.0, -2.6], 'e^X: sum of powers')],
      [note([2.0, -3.2], `${first} comes first`)],
    ] : [
      [under([-2.1, 3.0], 1.3)],
      [note([2.0, -2.0], wr)],
      [note([2.0, -2.6], 'rightmost acts first')],
      [note([2.0, -3.2], `first: ${first === 'P' ? `P: ${PMAPS[pi]!.t}` : `P⁻¹: ${PMAPS[pi]!.ti}`}`)],
    ];
  },
  misconceptions: [{ test: (p, { flip, written, shown }) => p.map((j) => shown[j]).join() === [...expSeq(flip, written)].reverse().join(),
    hint: ({ written }) => [note([-1.6, -2.0], written ? 'as written, not acting' : 'rightmost factor acts first')] }],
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

/** Linear parts with entries in {0, ±½, ±1}: they stretch unevenly, so lengths change but step ratios do not. */
const RATIO_M: Mx[] = [[[1, 0.5], [0, 1]], [[0.5, -1], [1, 0.5]], [[1, 0], [0.5, 1]], [[-0.5, 1], [1, 0.5]], [[1, -0.5], [0.5, 0.5]], [[0, -1], [1, 0.5]], [[-1, 0], [0.5, -1]]];
const RATIO_STEP: V2[] = [[1, 0], [0, 1], [1, 1], [1, -1], [-1, 0], [0, -1], [-1, 1], [-1, -1]];
type RatioI = { p: V2; s: V2; k: number; M: Mx; b: V2 };
const rq = ({ p, s }: RatioI): V2 => add2(p, sc2(s, 4));
const rr = ({ p, s, k }: RatioI): V2 => add2(p, sc2(s, k));
const raff = ({ M, b }: RatioI, x: P2): V2 => add2(ap(M, x), b);
/** Four tick marks splitting a → b into equal steps (ends included). */
const ticks4 = (a: P2, b: P2, role: Role, h = 0.18): El2[] => {
  const d = sc2(sub2(b, a), 0.25), n = sc2(perp(dir2(d)), h);
  return [0, 1, 2, 3, 4].map((j) => { const c = add2(a, sc2(d, j)); return seg(sub2(c, n), add2(c, n), role, 2); });
};
const ratioPoint = defineProbe<RatioI, V2>({
  id: 'linalg.affine-maps/ratio-point', concept: 'linalg.affine-maps', pattern: 'place-point', prompt: 'Where does r land under the map?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i: RatioI = { p: [r.int(-4, 4), r.int(-4, 4)], s: r.pick(RATIO_STEP), k: r.pick([1, 2, 3, 1, 3]), M: r.pick(RATIO_M), b: [r.int(-3, 3), r.int(-3, 3)] };
      const q = rq(i), P = raff(i, i.p), Q = raff(i, q), T = raff(i, rr(i)), all = [i.p, q, P, Q];
      if (all.some((x) => Math.max(Math.abs(x[0]), Math.abs(x[1])) > 4.6)) continue;
      if (near(T, rr(i), 1.2) || near(T, [-5, -5], 1.2) || len2(sub2(Q, P)) < 2.5) continue;
      // keep the source segment and the image apart, so the two pictures do not overlap
      const mid = sc2(add2(i.p, q), 0.5), mid2 = sc2(add2(P, Q), 0.5);
      if (near(mid, mid2, 2.2) || near(i.p, P, 1) || near(q, Q, 1) || near(i.p, Q, 1) || near(q, P, 1)) continue;
      return i;
    }
  },
  scene: (i) => {
    const q = rq(i), P = raff(i, i.p), Q = raff(i, q);
    return grid(5.6, seg(i.p, q, 'fixed', 2), ...ticks4(i.p, q, 'fixed'), dot2(i.p, 'given', 'p'), dot2(q, 'given', 'q'), dot2(rr(i), 'given', 'r', 8),
      dot2(P, 'accent', 'p′', 7), dot2(Q, 'accent', 'q′', 7), txt([-3.6, 5.0], 'x ↦ Ax + b', 'accent'));
  },
  widget: () => ({ k: 'point', start: [-5, -5], snap: 0.25 }),
  truth: (i) => raff(i, rr(i)),
  reveal: (i) => {
    const P = raff(i, i.p), Q = raff(i, rq(i));
    return [seg(P, Q, 'truth', 1.5, true), ...ticks4(P, Q, 'truth'), truthPoint(raff(i, rr(i)), 'r′'), txt([3.4, -5.0], `${i.k} of 4 steps`, 'truth')];
  },
  hints: (i) => {
    const q = rq(i), P = raff(i, i.p), Q = raff(i, q);
    return [
      [ring(rr(i), 0.45), ...ticks4(i.p, q, 'hint', 0.26)],
      [note([3.4, -5.0], 'steps stay equal')],
      [seg(P, Q, 'hint', 1.5, true), ...ticks4(P, Q, 'hint')],
      [mark(add2(P, sc2(sub2(Q, P), 0.25)), '1 step'), note(add2(rr(i), sc2(perp(i.s), 0.75 / len2(i.s))), `step ${i.k}`)],
    ];
  },
  misconceptions: [
    { test: (t, i) => near(t, rr(i), 0.3), hint: () => [note([-3.4, -5.0], 'the map moves r')] },
    { test: (t, i) => i.k !== 2 && near(t, raff(i, sc2(add2(i.p, rq(i)), 0.5)), 0.3), hint: () => [note([-3.4, -5.0], 'count the steps')] },
    { test: (t, i) => i.k !== 2 && near(t, raff(i, add2(i.p, sc2(i.s, 4 - i.k))), 0.3), hint: () => [note([-3.4, -5.0], 'start from p′')] },
  ],
});

// ═════════════ linalg.matrix-norm ═════════════
const usv = (phi: number, s1: number, s2: number, psi: number): Mx => chain(R(phi), D2(s1, s2), transpose(R(psi)));
const normStretch = defineProbe<{ A: Mx }, number>({
  id: 'linalg.matrix-norm/largest-stretch', concept: 'linalg.matrix-norm', pattern: 'set-value', prompt: 'How large is ‖A‖, the biggest stretch?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const s1 = r.pick([1.5, 1.8, 2.2, 2.5, 2.8, 3.2]), s2 = r.pick([0.4, 0.7]);
      const A = usv(r.int(0, 11) * 15, s1, s2, r.int(1, 11) * 15 + 7);
      if (Math.max(len2([A[0]![0]!, A[1]![0]!]), len2([A[0]![1]!, A[1]![1]!])) > s1 - 0.2) continue;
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
const sbScale = (c: number) => 3.6 / Math.max(...Array.from({ length: 11 }, (_, k) => c ** k / fact(k)));
const sbPeak = (c: number): [number, number] => (Number.isInteger(c) ? [c - 1, c] : [Math.floor(c) - 0.5, Math.floor(c) + 0.5]);
const seriesBound = defineProbe<{ c: number }, number[]>({
  id: 'linalg.matrix-norm/series-bound', concept: 'linalg.matrix-norm', pattern: 'sketch-curve', prompt: 'Sketch the bound cᵏ/k! as k grows.', difficulty: 3,
  generate: (r) => ({ c: r.pick([1.5, 2, 2.5, 3, 4]) }),
  scene: ({ c }) => {
    const ys = sbScale(c);
    return scene2([-1.2, -1.1, 9.2, 4.6],
      { k: 'grid', step: 0.8, role: 'fixed' },
      ...Array.from({ length: 6 }, (_, j) => txt([j * 1.6, -0.45], String(j * 2), 'fixed', 14)),
      txt([8.6, -0.45], 'k'), txt([-0.5, ys], '1', 'fixed', 14),
      dot2([0, ys], 'given', 'k = 0'), dot2([0.8, c * ys], 'given', 'k = 1'),
      txt([5.6, 4.1], `‖A‖ = ${fx(c)}: ${fx(c)}ᵏ/k!`, 'accent'));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 8, samples: 11, yMin: 0, yMax: 4.2 }),
  truth: ({ c }) => Array.from({ length: 11 }, (_, k) => (c ** k / fact(k)) * sbScale(c)),
  reveal: ({ c }) => {
    const ys = sbScale(c), y = (k: number) => (c ** k / fact(k)) * ys;
    return [
      { k: 'polyline', pts: Array.from({ length: 11 }, (_, k): V2 => [k * 0.8, y(k)]), role: 'truth', width: 3 },
      ...Array.from({ length: 6 }, (_, j) => txt([(j + 0.5) * 0.8, Math.max(y(j), y(j + 1)) + 0.35], `×${n(c / (j + 1))}`, 'truth', 11)),
      txt([6.4, 3.4], 'k! wins', 'truth'),
    ];
  },
  hints: ({ c }) => {
    const ys = sbScale(c), [lo, hi] = sbPeak(c);
    return [
      [ring([0.4, (1 + c) * ys / 2], 0.9)],
      [note([6.4, 3.0], 'rises, then falls')],
      [bracket(lo * 0.8, hi * 0.8, 0.15), note([(lo + hi) * 0.4, 0.6], 'peak here')],
      [mark([1.6, (c * c / 2) * ys], `k = 2: ${fx(c * c / 2)}`), note([6.4, 2.4], 'next = × c/k')],
    ];
  },
  misconceptions: [{ test: (p) => p[10]! > p[5]! + 0.3, hint: () => [note([5, 2.2], 'k! grows faster')] }],
});

const pbB = (b: number, psi: number) => usv(30, b, 0.8, psi);
const productBound = defineProbe<{ a: number; b: number; A: Mx; B: Mx; psi: number }, number>({
  id: 'linalg.matrix-norm/product-bound', concept: 'linalg.matrix-norm', pattern: 'set-value', prompt: 'Largest possible ‖AB‖?', difficulty: 2,
  generate: (r) => {
    const a = r.pick([1.5, 2, 2.5, 3]), b = r.pick([1.5, 2, 2.5, 3]), psi = r.int(0, 11) * 15;
    return { a, b, psi, A: usv(r.int(0, 11) * 15, a, 0.6, 30), B: pbB(b, psi) };
  },
  scene: ({ a, b, A, B }) => scene2([-8, -4, 8, 4.2],
    ...panelGrid([-4, 0], 3.4), circ([-4, 0], 1, 'fixed', true), ell(B, 'given', [-4, 0]), txt([-4, 3.8], `‖B‖ = ${fx(b)}`),
    ...panelGrid([4, 0], 3.4), circ([4, 0], 1, 'fixed', true), ell(A, 'given', [4, 0]), txt([4, 3.8], `‖A‖ = ${fx(a)}`),
    txt([0, 0.4], 'B, then A', 'accent'), arr([-0.6, -0.2], [0.6, -0.2], 'accent')),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, display: 'slider', start: 0 }),
  truth: ({ a, b }) => a * b,
  reveal: ({ a, b, A, psi }) => {
    const u30 = unit(30 * DEG), ghost = usv(90, b, 0.8, psi), gn = svd(mul(A, ghost)).S[0]!;
    return [
      truthArrow([-4, 0], add2([-4, 0], unit(psi * DEG)), 'u'), truthArrow([-4, 0], add2([-4, 0], sc2(u30, b)), 'Bu'),
      ell(ghost, 'fixed', [-4, 0], 1, true), txt([-4, -3.5], `turned B: ${n(gn, 1)}`, 'fixed', 14),
      { ...seg(add2([4, 0], u30), [4, 0], 'truth', 2, true) }, truthArrow([4, 0], add2([4, 0], ap(A, u30)), `× ${fx(a)}`),
      txt([0, -2.6], `${fx(b)} × ${fx(a)} = ${fx(a * b)}`, 'truth', 22),
    ];
  },
  hints: ({ a, b, A, B }) => {
    const ub = svd(B).U, ua = svd(A).U, u30 = unit(30 * DEG);
    return [
      [ring(add2([-4, 0], sc2([ub[0]![0]!, ub[1]![0]!], b)), 0.4), ring(add2([4, 0], sc2([ua[0]![0]!, ua[1]![0]!], a)), 0.4)],
      [note([0, -1.2], 'stretch, then stretch')],
      [lineThru(u30, 'hint', 3.2, [-4, 0]), lineThru(u30, 'hint', 3.2, [4, 0]), note([4, -3.5], 'A’s best input')],
      [note([0, -2.0], `× ${fx(b)}, then × ${fx(a)}`)],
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

/** same-det cards: 0 Aᵀ, 1 2A, 2 columns swapped, 3 −A. Aᵀ and −A keep det A for every 2×2 A. */
const SD_KEEP = [0, 3];
const sdCards = (A: Mx): { M: Mx; t: string }[] => [
  { M: transpose(A), t: 'Aᵀ' }, { M: scaleM(A, 2), t: '2A' }, { M: [[A[0]![1]!, A[0]![0]!], [A[1]![1]!, A[1]![0]!]], t: 'swap cols' }, { M: scaleM(A, -1), t: '−A' },
];
const sameDet = defineProbe<{ A: Mx; options: number[] }, number[]>({
  id: 'linalg.det-transpose/same-det', concept: 'linalg.det-transpose', pattern: 'pick-picture', prompt: 'Which always have the same det as A?', difficulty: 2,
  generate: (r) => ({
    A: intMat(r, -1, 1, (A) => Math.abs(det(A)) >= 1 && A[0]![1] !== A[1]![0] && !(A[0]![0] === -A[1]![1]! && A[0]![1] === -A[1]![0]!)),
    options: r.shuffle([0, 1, 2, 3]),
  }),
  scene: ({ A }) => grid(2.6, unitSq(), ...square(A), txt([-1.5, 2.3], `det A = ${fx(det(A))}`), txt([-1.5, 1.9], 'red → green turn', 'fixed')),
  widget: ({ A, options }) => {
    // one view for all four cards, just big enough for the largest parallelogram (2A)
    const m = Math.max(2.2, ...sdCards(A).flatMap((c) => [ap(c.M, [1, 0]), ap(c.M, [0, 1]), ap(c.M, [1, 1])]).flat().map(Math.abs)) + 0.4;
    return { k: 'pick', tall: true, options: options.map((j) => { const c = sdCards(A)[j]!; return scene2([-m, -m, m, m + 0.8], { k: 'grid', step: 1, role: 'fixed' }, shape(A, SQ, 'fixed', [0, 0], false, 1, true), ...square(c.M), txt([-m * 0.6, m + 0.35], c.t, 'accent', 26)); }) };
  },
  truth: ({ options }) => options.map((j, k) => (SD_KEEP.includes(j) ? k : -1)).filter((k) => k >= 0),
  reveal: ({ A }) => {
    const d = Math.round(det(A));
    return [...square(scaleM(A, -1), [0, 0], 'truth'), txt([2.4, -1.2], `Aᵀ: det ${fx(d)}`, 'truth', 17), txt([2.4, -1.55], `−A: det ${fx(d)}`, 'truth', 17),
      txt([2.4, -1.9], `2A: det ${fx(4 * d)}`, 'fixed', 17), txt([2.4, -2.25], `swap: det ${fx(-d)}`, 'fixed', 17)];
  },
  hints: ({ A }) => [
    [ring(sc2(add2(ap(A, [1, 0]), ap(A, [0, 1])), 0.5), 0.85)],
    [note([-1.6, -1.55], 'size and turn')],
    [shape(scaleM(A, -1), SQ, 'hint', [0, 0], false, 1, true), note([1.6, 1.9], '−A: turned 180°')],
    [note([-1.6, -1.9], '2A: area × 4'), note([-1.6, -2.25], 'swap: turn flips')],
  ],
  misconceptions: [
    { test: (p, { options }) => p.some((k) => options[k] === 1), hint: () => [note([1.4, 2.3], '2A: both edges double')] },
    { test: (p, { options }) => p.some((k) => options[k] === 2), hint: () => [note([1.4, 2.3], 'a swap flips the sign')] },
    { test: (p, { options }) => !p.some((k) => options[k] === 3), hint: () => [note([1.4, 2.3], '−A: two flips cancel')] },
    { test: (p, { options }) => !p.some((k) => options[k] === 0), hint: () => [note([1.4, 2.3], 'transpose keeps det')] },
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
const NAME_POOLS = [['A', 'B', 'C'], ['P', 'Q', 'R'], ['F', 'G', 'H']];
/** Undo tiles in canonical (correct) order: the last step's inverse first. */
const undoTiles = (names: string[]) => [...names].reverse().map((x) => `${x}⁻¹`);
const undoOrder = defineProbe<{ ks: number[]; shown: number[]; names: string[] }, number[]>({
  id: 'linalg.inverse-product/undo-order', concept: 'linalg.inverse-product', pattern: 'order-steps', prompt: 'Order the undo steps, first to last.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const ks = r.shuffle([0, 1, 2, 3, 4]).slice(0, 3);
      let M: Mx = I2, ok = true;
      for (const k of ks) { M = mul(STEPMAPS[k]!.M, M); if (img(M, SQ).some((p) => Math.abs(p[0]) > 2.6 || Math.abs(p[1]) > 2.6)) ok = false; }
      if (ok) return { ks, shown: scramble(r, 3), names: r.shuffle([...r.pick(NAME_POOLS)]) };
    }
  },
  scene: ({ ks, names }) => {
    let M: Mx = I2; const els: El2[] = [];
    els.push(...panelGrid([0, 0], 2), unitSq([0, 0], 0.75), ...square(I2, [0, 0], 'given', 0.75), txt([0, 2.25], 'start', 'fixed', 14));
    ks.forEach((k, j) => {
      M = mul(STEPMAPS[k]!.M, M);
      const c: V2 = [(j + 1) * 5, 0];
      els.push(...panelGrid(c, 2), unitSq(c, 0.75), ...square(M, c, 'given', 0.75), arr([c[0] - 3.1, 0], [c[0] - 1.9, 0], 'accent'), txt([c[0] - 2.5, 0.6], names[j]!, 'accent', 22), txt([c[0] - 2.5, -0.6], STEPMAPS[k]!.t, 'fixed', 14));
    });
    return scene2([-2.4, -2.6, 17.4, 2.6], ...els);
  },
  widget: ({ shown, names }) => ({ k: 'order', tiles: shown.map((j) => undoTiles(names)[j]!) }),
  truth: ({ shown }) => orderTruth(shown),
  reveal: ({ names }) => [
    ...[2, 1, 0].map((j) => arr([(j + 1) * 5 - 1.9, -1.35], [(j + 1) * 5 - 3.1, -1.35], 'truth', `${names[j]}⁻¹`, 3)),
    txt([7.5, -2.25], undoTiles(names).join(', then '), 'truth', 18),
  ],
  hints: ({ names }) => [
    [ring([15, 0.4], 2)],
    [note([7.5, 2.2], 'undo last first')],
    [nudge([14, -1.4], [11.2, -1.4], `start: ${names[2]}⁻¹`)],
    [ring([10, 0.4], 2), note([10, -2.2], 'then back here')],
  ],
  misconceptions: [{ test: (p, { shown }) => p.map((j) => shown[j]).join() === '2,1,0', hint: ({ names }) => [note([7.5, -2.2], `${names[0]}⁻¹ comes last`)] }],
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
  reveal: ({ s, d, ax, p }) => {
    const t = ap(inv(mul(R(s), ax === 0 ? D2(d, 1) : D2(1, d)))!, p), q = ap(R(-s), p);
    return [...turnMark([0, 0], len2(p), ang(p), ang(p) - s * DEG, 'truth', 'A⁻¹'), dot2(q, 'truth', undefined, 5), arr(q, t, 'truth', undefined, 2), truthPoint(t, '(AB)⁻¹p')];
  },
  hints: ({ s, p }) => {
    const q = ap(R(-s), p);
    return [
      [ring(p, 0.45)],
      [note([2.4, -3.4], 'undo A first')],
      [...turnMark([0, 0], len2(p), ang(p), ang(p) - s * DEG, 'hint', `turn ${fx(-s)}°`)],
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
/** Bounding box of F under each map, padded. */
const fBox = (Ms: readonly Mat[], pad = 0.45): [number, number, number, number] => {
  const ps = Ms.flatMap((M) => img(M, FSH));
  return [Math.min(...ps.map((p) => p[0])) - pad, Math.min(...ps.map((p) => p[1])) - pad, Math.max(...ps.map((p) => p[0])) + pad, Math.max(...ps.map((p) => p[1])) + pad];
};
/** Cards: the truth A⁻¹B⁻¹AB first, then results with a step skipped (or home, when AB ≠ BA). */
const undoCands = (pi: number): Mx[] => {
  const { A, B } = PAIRS[pi]!, skip = chain(inv(B)!, A, B);
  return pi >= 3 ? [chain(inv(A)!, inv(B)!, A, B), skip, B] : [chain(inv(A)!, inv(B)!, A, B), I2, skip];
};
/** A square card view around everything the cards draw. */
const undoView = (pi: number): [number, number, number, number] => {
  const [x0, y0, x1, y1] = fBox([I2, ...undoCands(pi)]), h = Math.max(x1 - x0, y1 - y0, 3.6) / 2, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  return [cx - h, cy - h, cx + h, cy + h];
};
/** The main view: F, AB·F and B⁻¹AB·F (hint 4) all fit, with room for the labels on top. */
const undoMain = (pi: number): [number, number, number, number] => {
  const { A, B } = PAIRS[pi]!, [x0, y0, x1, y1] = fBox([I2, mul(A, B), chain(inv(B)!, A, B)]);
  return [Math.min(x0, -2.8), Math.min(y0, -2.6), Math.max(x1, 2.8), Math.max(y1, 2.0) + 1.0];
};
const pickUndo = defineProbe<{ pi: number; options: number[]; answer: number }, number>({
  id: 'linalg.inverse-product/pick-undo', concept: 'linalg.inverse-product', pattern: 'pick-picture', prompt: 'After AB, then A⁻¹B⁻¹: where is F?', difficulty: 3,
  generate: (r) => { const pi = r.int(0, 4); return { pi, ...shuffled(r, 0, [1, 2]) }; },
  scene: ({ pi }) => {
    const V = undoMain(pi);
    return scene2(V, { k: 'grid', step: 1, role: 'fixed' }, shape(I2, FSH, 'given'),
      txt([V[0] + 1.5, V[3] - 0.4], `A: ${PAIRS[pi]!.tA}`), txt([V[0] + 1.5, V[3] - 1.0], `B: ${PAIRS[pi]!.tB}`), txt([V[2] - 1.8, V[1] + 0.4], 'AB, then A⁻¹B⁻¹', 'accent', 15));
  },
  widget: ({ pi, options }) => {
    const cand = undoCands(pi), V = undoView(pi);
    return { k: 'choice', tall: true, options: options.map((j) => scene2(V, { k: 'grid', step: 1, role: 'fixed' }, shape(I2, FSH, 'fixed', [0, 0], false, 1, true), shape(cand[j]!, FSH, 'accent'))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ pi }) => { const V = undoMain(pi); return [shape(undoCands(pi)[0]!, FSH, 'truth'), txt([V[2] - 1.8, V[1] + 1.0], pi >= 3 ? 'back home' : 'not home', 'truth')]; },
  hints: ({ pi }) => {
    const { A, B } = PAIRS[pi]!, V = undoMain(pi);
    return [
      [ring([0.8, 1.1], 1.1)],
      [note([V[2] - 1.5, V[3] - 0.4], 'undo A first?')],
      [note([V[2] - 1.5, V[3] - 1.0], pi >= 3 ? 'AB = BA here' : 'AB ≠ BA here')],
      [shape(mul(A, B), FSH, 'hint', [0, 0], false), shape(chain(inv(B)!, A, B), FSH, 'hint', [0, 0], false, 1, true)],
    ];
  },
  misconceptions: [
    { test: (p, { pi, options }) => pi < 3 && options[p] === 1, hint: ({ pi }) => { const V = undoMain(pi); return [note([V[0] + 1.6, V[1] + 0.4], 'B⁻¹A⁻¹ would undo it')]; } },
    { test: (p, { pi, options }) => options[p] === (pi < 3 ? 2 : 1), hint: ({ pi }) => { const V = undoMain(pi); return [note([V[0] + 1.6, V[1] + 0.4], 'A⁻¹ acts too')]; } },
    { test: (p, { pi, options }) => pi >= 3 && options[p] === 2, hint: ({ pi }) => { const V = undoMain(pi); return [note([V[0] + 1.6, V[1] + 0.4], 'B⁻¹ acts too')]; } },
  ],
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
  scene: ({ th }) => grid(3.2, shape(I2, FSH, 'fixed', [0, 0], false, 1, true), shape(R(th), FSH, 'given'), ...turnMark([0, 0], 2.3, 75 * DEG, (75 + th) * DEG, 'accent', 'e^A'), txt([-1.8, -2.8], 'A skew: Aᵀ = −A', 'accent', 15)),
  widget: ({ th, options }) => {
    const cand: Mx[] = [R(-th), R(th), R(th + 180)];
    return { k: 'choice', options: options.map((j) => grid(2.8, shape(I2, FSH, 'fixed', [0, 0], false, 1, true), shape(cand[j]!, FSH, 'accent'))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ th }) => [shape(R(-th), FSH, 'truth'), txt([1.9, -2.8], 'e^(Aᵀ) = e^(−A)', 'truth', 15)],
  hints: () => [
    [under([-1.8, -2.8], 1.4, 0.3)],
    [note([-2.0, 2.9], '(e^A)ᵀ = e^(Aᵀ)')],
    [note([-2.0, 2.35], 'e^(Aᵀ) = e^(−A)')],
    [note([-2.0, 1.8], 'run it backward')],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 2, hint: () => [note([1.9, -2.3], 'not −e^A')] }],
});

const pathSketch = defineProbe<{ w: number; phi: number }, number[]>({
  id: 'linalg.exp-inverse-transpose/path-sketch', concept: 'linalg.exp-inverse-transpose', pattern: 'sketch-curve', prompt: 'Sketch p’s height over t.', difficulty: 3,
  generate: (r) => ({ w: r.sign() * r.pick([PI / 2, PI / 3, (2 * PI) / 3]), phi: r.pick([0, 30, 150, 180, 210, 330]) * DEG }),
  scene: ({ w, phi }) => {
    const c: V2 = [-2.7, 0], p = add2(c, sc2(unit(phi), 1.6));
    return scene2([-4.7, -2.6, 5.4, 2.6],
      circ(c, 1.6, 'fixed', true), dot2(c, 'fixed', undefined, 3), dot2(p, 'given', 'p', 7),
      ...turnMark(c, 1.95, phi, phi + w, 'accent', 't: 0 → 1'), { k: 'circle', c: v2(add2(c, sc2(unit(phi + w), 1.6))), r: 0.13, role: 'given', width: 2 },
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
  scene: ({ c1, h }) => grid(5,
    seg([-5, h], [5, h], 'fixed', 2, true), txt([-4.2, h + 0.4], 'rail', 'fixed', 14),
    arr([0, 0], c1, 'given', 'c₁', 3.5),
    txt([-3.3, 4.4], 'det [c₁ c₂] = 0?', 'accent')),
  live: ({ c1 }, p) => [
    { k: 'polyline', pts: [[0, 0], c1, add2(c1, p), v2(p)], closed: true, fill: true, role: 'pred', width: 1.5 },
    txt([-3.3, 3.7], `area ${n(Math.abs(c1[0] * p[1] - c1[1] * p[0]), 1)}`, 'pred', 16),
  ],
  widget: ({ h, sx }) => ({ k: 'vector', from: [0, 0], start: [sx, h], snap: 0.25 }),
  tolerance: 0.25,
  truth: ({ c1, h }) => sc2(c1, h / c1[1]),
  reveal: ({ c1, h }) => {
    const t = sc2(c1, h / c1[1]), u = dir2(c1), ss = [0, len2(c1), dot(t, u), dot(add2(c1, t), u)];
    return [
      seg(sc2(u, Math.min(...ss)), sc2(u, Math.max(...ss)), 'truth', 7),
      truthArrow([0, 0], t, 'c₂'), lineThru(c1, 'truth', 7, [0, 0], true, 2), txt([3, -4.4], 'flat: area 0', 'truth'),
    ];
  },
  hints: ({ c1, h }) => {
    const t = sc2(c1, h / c1[1]);
    return [
      [ring(c1, 0.45)],
      [note([3, -4.4], 'shrink the area')],
      [bracket(t[0] - 1, t[0] + 1, h)],
      [seg(sc2(c1, -0.4), sc2(c1, 1.4), 'hint', 2, true), note(sc2(c1, 1.4), 'c₁’s line')],
    ];
  },
  misconceptions: [
    { test: (p, { c1, h }) => Math.abs(p[1] - h) > 0.2 && Math.abs(c1[0] * p[1] - c1[1] * p[0]) < 0.3 * len2(c1), hint: () => [note([-3, -4.4], 'flat, but stay on rail')] },
    { test: (p, { c1 }) => Math.abs(dot(p, c1)) < 0.3 * len2(c1) * len2(p), hint: () => [note([-3, -4.4], 'square = biggest area')] },
  ],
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
    arr([0, 0], [a, c], 'given', 'c₁', 3.5),
    seg([b, -6.5], [b, 6.5], 'fixed', 2, true), txt([b + 0.9, 5.8], 'c₂ = (b, k)', 'fixed', 15),
    mat([-6.3, 6.2], [[a, b], [c, 'k']], 'given', 30)),
  live: ({ a, b, c }, k) => [
    { k: 'polyline', pts: [[0, 0], [a, c], [a + b, c + k], [b, k]], closed: true, fill: true, role: 'pred', width: 1.5 },
    arr([0, 0], [b, k], 'pred', 'c₂', 3),
  ],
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

const CR_AT: V2[] = [[-10.5, 0], [-3.5, 0], [3.5, 0], [10.5, 0]];
const crPair = ({ c1s, t, rots }: { c1s: V2[]; t: number; rots: number[] }, j: number): [V2, V2] =>
  j === 0 ? [c1s[0]!, sc2(c1s[0]!, t)] : [c1s[j]!, sc2(ap(R(rots[j - 1]!), c1s[j]!), 0.8)];
const crusher = defineProbe<{ c1s: V2[]; t: number; rots: number[]; options: number[]; answer: number }, number>({
  id: 'linalg.singular-matrix/pick-crusher', concept: 'linalg.singular-matrix', pattern: 'pick-picture', prompt: 'Which matrix sends some arrow to 0?', difficulty: 1,
  generate: (r) => {
    const c1s = r.shuffle<V2>([[2, 1], [1, 2], [2, -1], [1, -2], [2, 0], [0, 2], [-2, 1]]).slice(0, 4);
    return { c1s, t: r.pick([-1, 0.5, -0.5, 1.5]), rots: [r.sign() * 14, r.sign() * 75, r.sign() * 110], ...shuffled(r, 0, [1, 2, 3]) };
  },
  scene: (i) => scene2([-14, -4.4, 14, 4.6],
    txt([0, 4.1], 'A x = 0, x ≠ 0', 'accent', 20),
    ...i.options.flatMap((j, q) => {
      const [a, b] = crPair(i, j), c = CR_AT[q]!;
      return [...panelGrid(c, 3.2), { k: 'polyline', pts: [c, add2(c, a), add2(c, add2(a, b)), add2(c, b)], closed: true, fill: true, role: 'fixed' } as El2,
        arr(c, add2(c, a), 'x', 'c₁'), arr(c, add2(c, b), 'y', 'c₂'), txt([c[0] - 2.6, c[1] + 2.6], 'ABCD'[q]!, 'given', 20)];
    })),
  widget: (i) => ({ k: 'choice', options: i.options.map((j) => { const [a, b] = crPair(i, j); return grid(2.8, { k: 'polyline', pts: [[0, 0], a, add2(a, b), b], closed: true, fill: true, role: 'fixed' }, arr([0, 0], a, 'x'), arr([0, 0], b, 'y')); }) }),
  truth: ({ answer }) => answer,
  reveal: (i) => {
    const c = CR_AT[i.answer]!, a = i.c1s[0]!, b = sc2(a, i.t);
    return [arr(c, add2(c, b), 'truth', `${fx(i.t)}·c₁`, 3), arr(add2(c, b), c, 'truth', '−c₂', 3), dot2(c, 'truth', undefined, 8),
      txt([c[0], c[1] - 2.5], `x = (${fx(i.t)}, −1)`, 'truth', 16)];
  },
  hints: (i) => {
    const wrong = i.options.findIndex((j) => j !== 0);
    const c = CR_AT[i.answer]!, a = i.c1s[0]!, b = sc2(a, i.t);
    const [wa, wb] = crPair(i, i.options[wrong]!), wc = CR_AT[wrong]!;
    return [
      [...i.options.map((j, q) => ring(add2(CR_AT[q]!, crPair(i, j)[0]), 0.4)), note([0, -3.9], 'look at columns')],
      i.options.map((j, q) => lineThru(crPair(i, j)[0], 'hint', 3, CR_AT[q]!, true, 1.6)),
      [lineThru(wa, 'hint', 2.9, wc, true, 1.6), ring(add2(wc, wb), 0.4), note(add2(wc, add2(wb, [0, -0.7])), 'off the line')],
      [arr(c, add2(c, b), 'hint', `${fx(i.t)}·c₁`, 2.5), arr(add2(c, b), c, 'hint', '−c₂', 2.5)],
    ];
  },
});

// ═════════════ linalg.column-operations ═════════════
/** Undoable column edits: label, the edit, and the edit that undoes it. */
const COLOPS: { t: string; undo: string; f: (a: V2, b: V2) => [V2, V2] }[] = [
  { t: 'c₂ ← c₂ − c₁', undo: 'c₂ ← c₂ + c₁', f: (a, b) => [a, sub2(b, a)] },
  { t: 'c₂ ← c₂ + c₁', undo: 'c₂ ← c₂ − c₁', f: (a, b) => [a, add2(b, a)] },
  { t: 'c₁ ← c₁ − c₂', undo: 'c₁ ← c₁ + c₂', f: (a, b) => [sub2(a, b), b] },
];
const rk2 = (a: P2, b: P2) => (Math.abs(a[0]! * b[1]! - a[1]! * b[0]!) > 1e-9 ? 2 : len2(a) + len2(b) > 1e-9 ? 1 : 0);
type BA = { c1: V2; c2: V2; op: number };
/** Panel half-width: the longest column (before or after) plus room. */
const baR = ({ c1, c2, op }: BA) => Math.max(2.5, ...[c1, c2, ...COLOPS[op]!.f(c1, c2)].flatMap((v) => v.map(Math.abs))) + 0.6;
/** Two columns as arrows at c; a column that lands on the other one is drawn dashed and nudged sideways. */
function colPair(c: P2, a: V2, b: V2, roleA: Role, roleB: Role, la: string, lb: string): El2[] {
  const same = len2(a) > 1e-9 && near(a, b, 1e-9), off = same ? sc2(perp(dir2(a)), 0.12) : [0, 0] as V2;
  return [
    len2(a) > 1e-9 ? arr(c, add2(c, a), roleA, la) : dot2(c, roleA, `${la} = 0`, 6),
    len2(b) > 1e-9 ? { ...arr(add2(c, off), add2(add2(c, b), off), roleB, lb), dash: same } : dot2(add2(c, [0.25, -0.3]), roleB, `${lb} = 0`, 6),
  ];
}
const colsBeforeAfter = defineProbe<BA, number>({
  id: 'linalg.column-operations/before-after', concept: 'linalg.column-operations', pattern: 'count', prompt: 'What is the rank after this edit?', difficulty: 1,
  generate: (r) => {
    const c1 = r.pick<V2>([[1, 1], [2, 1], [1, 2], [-1, 2], [2, -1], [1, -1]]);
    const dep = r.pick([true, false]);
    const c2: V2 = dep ? sc2(c1, r.pick([1, 2, -1])) : r.pick(([[2, 0], [0, 2], [-1, 1], [1, -1], [2, 2], [-2, 1]] as V2[]).filter((v) => Math.abs(v[0] * c1[1] - v[1] * c1[0]) > 0.5));
    return { c1, c2, op: r.int(0, 2) };
  },
  scene: (i) => {
    const R0 = baR(i), cx = 2 * R0 + 2.4;
    return scene2([-R0 - 0.3, -R0 - 1.3, cx + R0 + 0.3, R0 + 0.9],
      ...panelGrid([0, 0], R0), ...colPair([0, 0], i.c1, i.c2, 'x', 'y', 'c₁', 'c₂'), txt([0, R0 + 0.45], 'before'),
      ...panelGrid([cx, 0], R0), txt([cx, R0 + 0.45], 'after: rank ?', 'accent'),
      arr([R0 + 0.3, 0], [R0 + 2.1, 0], 'accent'), txt([R0 + 1.2, 0.55], COLOPS[i.op]!.t, 'accent', 16));
  },
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ c1, c2 }) => rk2(c1, c2),
  reveal: (i) => {
    const R0 = baR(i), cx = 2 * R0 + 2.4, [a, b] = COLOPS[i.op]!.f(i.c1, i.c2), k = rk2(i.c1, i.c2);
    const span = (c: V2): El2 => k === 1 ? lineThru(len2(a) > 1e-9 ? a : b, 'truth', R0, c, false, 5) : { ...box(c[0] - R0, c[1] - R0, c[0] + R0, c[1] + R0, 'truth', true, 1), opacity: 0.35 };
    return [span([0, 0]), span([cx, 0]), ...colPair([cx, 0], a, b, 'x', 'y', 'c₁', 'c₂'), txt([R0 + 1.2, -R0 - 0.75], `rank ${k} both`, 'truth', 20)];
  },
  hints: (i) => {
    const R0 = baR(i), cx = 2 * R0 + 2.4, [a, b] = COLOPS[i.op]!.f(i.c1, i.c2), k = rk2(i.c1, i.c2);
    return [
      [under([R0 + 1.2, 0.55], 1.2, 0.3)],
      [note([R0 + 1.2, -0.7], `undo: ${COLOPS[i.op]!.undo}`, 14)],
      [k === 1 ? lineThru(i.c1, 'hint', R0, [0, 0], false, 5) : { ...box(-R0, -R0, R0, R0, 'hint', true, 1), opacity: 0.3 }, note([0, -R0 - 0.7], k === 1 ? 'one line' : 'whole plane')],
      colPair([cx, 0], a, b, 'hint', 'hint', 'c₁', 'c₂'),
    ];
  },
  misconceptions: [
    { test: (p, { c1, c2 }) => p === rk2(c1, c2) - 1, hint: (i) => [note([baR(i) + 1.2, -1.4], 'undoable: rank kept')] },
    { test: (p, { c1, c2 }) => p === 2 && rk2(c1, c2) === 1, hint: (i) => [note([baR(i) + 1.2, -1.4], 'still one line')] },
  ],
});

/** Edits that never change the rank (undoable), including some that look drastic. */
const EDITS_OK: { t: string; f: (a: V2, b: V2) => [V2, V2] }[] = [
  { t: 'swap c₁, c₂', f: (a, b) => [b, a] }, { t: 'c₂ ← c₂ + 2c₁', f: (a, b) => [a, add2(b, sc2(a, 2))] }, { t: 'turn both 90°', f: (a, b) => [ap(R(90), a), ap(R(90), b)] },
  { t: 'c₁ ← 3c₁', f: (a, b) => [sc2(a, 3), b] }, { t: 'c₁ ← c₁ − 3c₂', f: (a, b) => [sub2(a, sc2(b, 3)), b] }, { t: 'turn both 135°', f: (a, b) => [ap(R(135), a), ap(R(135), b)] },
  { t: 'c₁ ← −c₁', f: (a, b) => [sc2(a, -1), b] },
];
/** Edits that can crush the plane to a line, including some that look harmless. */
const EDITS_BAD: { t: string; f: (a: V2, b: V2) => [V2, V2] }[] = [
  { t: 'c₂ ← 0', f: (a) => [a, [0, 0]] }, { t: 'c₂ ← c₁', f: (a) => [a, a] }, { t: 'flatten to x', f: (a, b) => [[a[0], 0], [b[0], 0]] },
  { t: 'c₂ ← 2c₁', f: (a) => [a, sc2(a, 2)] }, { t: 'project onto c₁', f: (a, b) => [a, sc2(a, dot(a, b) / dot(a, a))] },
];
const WC_COLS: [V2, V2][] = [[[1, 0.5], [-0.5, 1]], [[1.2, 0], [0.4, 1]], [[1, -0.5], [0.5, 1]], [[0.5, 1], [-1, 0.5]], [[1, 0.3], [0.6, 1.1]], [[-0.4, 1], [1, 0.4]]];
const whichChanges = defineProbe<{ ci: number; bad: number; oks: number[]; options: number[]; answer: number }, number>({
  id: 'linalg.column-operations/which-changes', concept: 'linalg.column-operations', pattern: 'pick-picture', prompt: 'Which edit can change the rank?', difficulty: 2,
  generate: (r) => ({ ci: r.int(0, WC_COLS.length - 1), bad: r.int(0, EDITS_BAD.length - 1), oks: r.shuffle(Array.from({ length: EDITS_OK.length }, (_, k) => k)).slice(0, 2), ...shuffled(r, 0, [1, 2]) }),
  scene: ({ ci }) => { const [c1, c2] = WC_COLS[ci]!; return grid(2.2, arr([0, 0], c1, 'x', 'c₁'), arr([0, 0], c2, 'y', 'c₂'), txt([-1.2, 1.85], 'rank 2', 'given')); },
  widget: ({ ci, bad, oks, options }) => {
    const [c1, c2] = WC_COLS[ci]!, cand = [EDITS_BAD[bad]!, EDITS_OK[oks[0]!]!, EDITS_OK[oks[1]!]!];
    return { k: 'choice', tall: true, options: options.map((j) => {
      const e = cand[j]!, [a, b] = e.f(c1, c2), m = Math.max(1.1, ...[c1, c2, a, b].flatMap((v) => v.map(Math.abs))) + 0.3;
      return scene2([-m, -m, m, m + 0.75], { k: 'grid', step: 1, role: 'fixed' }, { ...arr([0, 0], c1, 'fixed'), opacity: 0.6 }, { ...arr([0, 0], c2, 'fixed'), opacity: 0.6 },
        len2(a) > 1e-9 ? arr([0, 0], a, 'x', undefined, 3.5) : dot2([0, 0], 'x', undefined, 7),
        len2(b) > 1e-9 ? { ...arr(near(a, b, 1e-9) ? sc2(perp(dir2(a)), 0.12) : [0, 0], add2(b, near(a, b, 1e-9) ? sc2(perp(dir2(a)), 0.12) : [0, 0]), 'y', undefined, 3.5), dash: near(a, b, 1e-9) } : dot2([0, 0], 'y', undefined, 9),
        txt([0, m + 0.4], e.t, 'accent', 22));
    }) };
  },
  truth: ({ answer }) => answer,
  reveal: () => [txt([0, -1.8], 'crushes: rank drops', 'truth', 16)],
  hints: () => [
    [ring([0.25, 0.75], 1.3)],
    [note([1.1, -1.3], 'undoable?')],
    [note([1.1, -1.8], 'undoable keeps rank')],
    [note([-1.1, -1.3], 'look for crushing')],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] !== 0, hint: () => [note([1.5, 1.85], 'that one can be undone')] }],
});

type ZCase = { cs: [V3, V3, V3]; rk: number; kind: number };
const ZC1: V3[] = [[1, 0, 1], [1, 0.4, 0.9], [0.8, -0.3, 1]], ZC2: V3[] = [[0, 1, 0.45], [-0.4, 1, 0.5], [0.2, 0.9, 0.4]];
/** For each kind: the dependency, written as the column edit that turns c₃ (or c₂) into 0. */
const zeroArrow = defineProbe<{ z: ZCase }, number>({
  id: 'linalg.column-operations/zero-arrow', concept: 'linalg.column-operations', pattern: 'count', prompt: 'What is the rank of [c₁ c₂ c₃]?', difficulty: 3,
  generate: (r) => {
    const c1 = r.pick(ZC1), c2 = r.pick(ZC2), kind = r.int(0, 4);
    const cs: [V3, V3, V3] =
      kind === 0 ? [c1, c2, add3(sc3(normalize(cross(c1, c2)), 1.1), sc3(c1, 0.3))] :
      kind === 1 ? [c1, c2, add3(c1, c2)] :
      kind === 2 ? [c1, c2, add3(c1, sc3(c2, -1))] :
      kind === 3 ? [c1, c2, sc3(c1, 1.5)] :
                   [c1, sc3(c1, -1), sc3(c1, 1.5)];
    return { z: { cs, rk: kind === 0 ? 3 : kind === 4 ? 1 : 2, kind } };
  },
  scene: ({ z }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    arr3(O3, z.cs[0], 'x', 'c₁'), arr3(O3, z.cs[1], 'y', 'c₂'), arr3(O3, z.cs[2], 'accent', 'c₃'),
  ], { distance: 4.4, target: [0.3, 0.2, 0.6], yaw: -0.7, pitch: 0.35 }),
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ z }) => z.rk,
  reveal: ({ z }) => {
    const [a, b, c] = z.cs;
    return [
      z.kind === 0 ? { k: 'plane3', point: O3, normal: v3(normalize(cross(a, b))), size: 2.6, role: 'truth', opacity: 0.18 } : z.kind === 4 ? { k: 'axis3', point: O3, dir: a, length: 4, role: 'truth' } : { k: 'plane3', point: O3, normal: v3(normalize(cross(a, b))), size: 2.6, role: 'truth', opacity: 0.25 },
      z.kind === 0 ? arr3(O3, c, 'truth', 'off the plane') : { k: 'point3', at: O3, role: 'truth', size: 0.09, label: z.kind === 4 ? 'c₂, c₃ → 0' : 'c₃ → 0' },
      t3([0, 0, 2.0], `rank ${z.rk}`, 'truth'),
    ];
  },
  hints: ({ z }) => {
    const [a, b, c] = z.cs;
    const h3: El3[] =
      z.kind === 0 ? [{ k: 'plane3', point: O3, normal: v3(normalize(cross(a, b))), size: 2.6, role: 'hint', opacity: 0.2 }, note3(add3(c, [0, 0, 0.3]), 'off c₁c₂ plane?')] :
      z.kind === 1 ? [arr3(O3, a, 'hint'), arr3(a, add3(a, b), 'hint', 'c₁ + c₂')] :
      z.kind === 2 ? [arr3(O3, a, 'hint'), arr3(a, add3(a, sc3(b, -1)), 'hint', 'c₁ − c₂')] :
      z.kind === 3 ? [arr3(O3, sc3(a, 1.5), 'hint', '1.5c₁')] :
      [{ k: 'axis3', point: O3, dir: a, length: 4, role: 'hint' }, note3(sc3(a, -1.25), 'c₂ = −c₁')];
    const h4: El3[] =
      z.kind === 0 ? [{ k: 'segment3', a: c, b: add3(c, sc3(normalize(cross(a, b)), -dot(c, normalize(cross(a, b))))), role: 'hint', width: 3 }, note3([0, 0, 1.75], 'no edit gives 0')] :
      z.kind === 4 ? [{ k: 'point3', at: O3, role: 'hint', size: 0.08 }, note3([0, 0, 1.75], 'c₂ ← c₂ + c₁'), note3([0, 0, 1.5], 'c₃ ← c₃ − 1.5c₁')] :
      [{ k: 'point3', at: O3, role: 'hint', size: 0.08, label: 'new c₃' }, note3([0, 0, 1.75], z.kind === 1 ? 'c₃ ← c₃ − c₁ − c₂' : z.kind === 2 ? 'c₃ ← c₃ − c₁ + c₂' : 'c₃ ← c₃ − 1.5c₁'), note3([0, 0, 1.5], 'same rank')];
    return [
      [ring3(c, 0.18)],
      [note3([0, 0, 2.0], 'make a zero arrow?')],
      h3,
      h4,
    ];
  },
  misconceptions: [
    { test: (p, { z }) => p === 3 && z.rk < 3, hint: () => [note3([0, 0, 2.25], 'one is a combo')] },
    { test: (p, { z }) => p === 2 && z.rk === 1, hint: () => [note3([0, 0, 2.25], 'all on one line')] },
  ],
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
  live: ({ c1 }, p) => {
    const A = fromColsV(c1, v2(p)), S = svd(A).S, k = S[1]! < 1e-6 ? '∞' : fx(Number((S[0]! / S[1]!).toFixed(1)));
    return [ell(A, 'pred', [0, 0], 1, false), txt([2, 3], `κ = ${k}`, 'pred')];
  },
  reveal: ({ c1 }) => [truthArrow([0, 0], perp(c1), 'Ae₂'), circ([0, 0], len2(c1), 'truth'), txt([2, -3], 'κ = 1', 'truth')],
  hints: ({ c1 }) => [
    [ring(c1, 0.4)],
    [note([2, -2.4], 'same length, square')],
    [circ([0, 0], len2(c1), 'hint', true)],
    [rightMark([0, 0], c1, 0.35), lineThru(perp(c1), 'hint', 3.4)],
  ],
  misconceptions: [{ test: (p, { c1 }) => Math.abs(p[0] * c1[1] - p[1] * c1[0]) < 0.4, hint: () => [note([-2, -3], 'parallel flattens it')] }],
});

/** Panels for most-sensitive: input x (unit circle, drawn ×1.3) and output b = Ax (image drawn with long semi-axis 1.9). */
const SX: V2 = [-3.6, -0.3], SB: V2 = [3.6, -0.3];
/**
 * What a small error does, for a map with condition number k (long axis at angle phi): take x = e₁, so b = Ax is the long tip;
 * a disc of relative size ε around b pulls back to an ellipse around x with semi-axes ε and εk (a needle when k is big).
 */
function sensPic(k: number, phi: number, role: Role, eps = 0.13): El2[] {
  const b = add2(SB, sc2(unit(phi * DEG), 1.9)), x = add2(SX, [1.3, 0]);
  return [ell(chain(R(phi), D2(1, 1 / k)), role, SB, 1.9), { k: 'circle', c: b, r: 1.9 * eps, role, fill: true },
    { k: 'param', f: (t) => add2(x, [1.3 * eps * Math.cos(t), 1.3 * eps * k * Math.sin(t)]), from: 0, to: 2 * PI, role, width: 3 }, dot2(x, role, undefined, 4), seg(x, b, role, 1, true)];
}
const sensitive = defineProbe<{ ks: number[]; sizes: number[]; phis: number[]; options: number[]; answer: number }, number>({
  id: 'linalg.condition-number/most-sensitive', concept: 'linalg.condition-number', pattern: 'pick-picture', prompt: 'Whose solutions are most sensitive?', difficulty: 2,
  generate: (r) => ({ ks: [r.pick([8, 10]), 1, r.pick([2, 3]), r.pick([2, 1.5])], sizes: [r.pick([1.6, 2]), r.pick([0.6, 2.8]), r.pick([2.8, 3]), 1.2], phis: [0, 1, 2, 3].map(() => r.int(0, 11) * 15), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: () => scene2([-6.6, -4.0, 6.6, 3.2],
    circ(SX, 1.3, 'fixed', true), dot2(SX, 'fixed', undefined, 3), txt([SX[0], 2.3], 'x', 'given'), dot2(SB, 'fixed', undefined, 3), txt([SB[0], 2.3], 'b = Ax', 'given'),
    arr([-1.0, -0.3], [1.0, -0.3], 'accent'), txt([0, 0.2], 'A', 'accent', 22),
    txt([0, 2.75], 'error in b → in x?', 'accent')),
  widget: ({ ks, sizes, phis, options }) => ({ k: 'choice', options: options.map((j) => grid(3.4, circ([0, 0], 1, 'fixed', true), ell(usv(phis[j]!, sizes[j]!, sizes[j]! / ks[j]!, 0), 'accent'))) }),
  truth: ({ answer }) => answer,
  reveal: ({ ks, phis }) => [...sensPic(ks[0]!, phis[0]!, 'truth'), txt([SX[0], -3.0], `error × ${ks[0]}`, 'truth'), txt([SB[0], -3.0], `κ = ${ks[0]}`, 'truth')],
  hints: () => [
    [note([SX[0], -3.0], 'compare shapes')],
    [note([SB[0], -3.0], 'not size: ratio')],
    [...sensPic(4, 20, 'hint'), note([SB[0], -3.6], 'κ = 4: error × 4')],
    [note([SX[0], -3.6], 'thinnest card wins')],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 2, hint: () => [note([0, 1.6], 'big ≠ uneven')] }],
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
  generate: (r) => ({ a: r.pick([1, 1.5, 2]), d: r.pick([1, 1.5]), x1: r.pick([0, 0.5]), x2: r.pick([1.5, 2, -1]), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: ({ a, d, x1, x2 }) => scene2([-2.6, -1, 7.4, 4],
    { k: 'grid', step: 0.5, role: 'fixed', axes: true },
    unitSq(), ...square([[a, x1], [0, d]]),
    ...cells([4, 3.6], [[a, `x = ${fx(x1)}`], [0, d]], 1.3, (i, j) => (i === 0 && j === 1 ? 'accent' : i === 1 && j === 0 ? 'fixed' : 'given')),
    txt([5.3, 0.4], `now x = ${fx(x2)}`, 'accent', 22)),
  widget: ({ a, d, x2, options }) => {
    const cand: Mx[] = [[[a, x2], [0, d]], [[a, x2], [0, d + 1]], [[a + 1, x2], [0, d]], [[a / 2, x2], [0, 2 * d]]];
    return { k: 'choice', options: options.map((j) => scene2([-1.6, -0.6, 5.4, 3.2], { k: 'grid', step: 0.5, role: 'fixed' }, unitSq(), ...square(cand[j]!))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ a, d, x1, x2 }) => {
    const hx = Math.max(a, a + x1, a + x2) + 0.35;
    return [shape([[a, x1], [0, d]], SQ, 'fixed', [0, 0], false, 1, true), ...square([[a, x2], [0, d]], [0, 0], 'truth'),
      arr([0, -0.3], [a, -0.3], 'truth', `base ${fx(a)}`, 2), arr([hx, 0], [hx, d], 'truth', `height ${fx(d)}`, 2),
      txt([5.3, -0.4], `area ${fx(a * d)} both`, 'truth')];
  },
  hints: ({ a, d, x1, x2 }) => [
    [ring([5.95, 2.95], 0.6)],
    [note([-1.3, 3.5], 'x slides the top')],
    [note([-1.3, 2.9], 'base, height same')],
    [nudge([x1 + 0.5 * a, d + 0.3], [x2 + 0.5 * a, d + 0.3], 'slide')],
  ],
  misconceptions: [
    { test: (p, { options }) => options[p] === 3, hint: () => [note([5.3, 1.2], 'same area, new base')] },
    { test: (p, { options }) => options[p] === 1 || options[p] === 2, hint: () => [note([5.3, 1.2], 'x moves only the top')] },
  ],
});

type BT = 0 | 1 | 2;
/** Block kinds: 0 turn (det 1), 1 mirror (det −1), 2 turn with both axes × 2 (det 4). */
const BTD = [1, -1, 4];
const BT_KIND = ['turn: same area', 'mirror: flips', '×2 both ways'];
/** A block drawn as the frame it makes from e₁ (red) and e₂ (green); the dashed circle marks length 1 (drawn 0.5). */
function blockIcon(c: V2, t: BT, th: number): El2[] {
  const L = t === 2 ? 1.0 : 0.5, x = sc2(unit(th), L), y = sc2(unit(th + (t === 1 ? -PI / 2 : PI / 2)), L);
  return [circ(c, 0.5, 'fixed', true), arr(c, add2(c, x), 'x', undefined, 3), arr(c, add2(c, y), 'y', undefined, 3), dot2(c, 'given', undefined, 3)];
}
const B1C: V2 = [1.2, -1.2], B2C: V2 = [3.6, -3.6];
const rotRot = defineProbe<{ t1: BT; t2: BT; a1: number; a2: number }, number>({
  id: 'linalg.block-triangular-det/rot-rot', concept: 'linalg.block-triangular-det', pattern: 'set-value', prompt: 'Determinant of [B₁ X; 0 B₂]?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const t1 = r.pick([0, 0, 1, 2] as const), t2 = r.pick([0, 1, 1, 2] as const);
      if (t1 === 0 && t2 === 0) continue;
      return { t1, t2, a1: r.int(1, 7) * 45 * DEG - 0.4, a2: r.int(1, 7) * 45 * DEG + 0.3 };
    }
  },
  scene: ({ t1, t2, a1, a2 }) => scene2([-2.8, -5.6, 10.2, 1.3],
    box(0, 0, 2.4, -2.4, 'accent', true), box(2.4, -2.4, 4.8, -4.8, 'accent', true), box(2.4, 0, 4.8, -2.4), box(0, -2.4, 2.4, -4.8),
    ...blockIcon(B1C, t1, a1), ...blockIcon(B2C, t2, a2),
    txt([3.6, -1.2], 'X', 'fixed', 30), txt([1.2, -3.6], '0', 'fixed', 30),
    txt([1.2, 0.6], 'B₁', 'accent'), txt([3.6, -5.2], 'B₂', 'accent'),
    txt([7.8, 0.7], 'red → green:', 'fixed', 15), txt([7.8, 0.15], 'CCW = turn', 'fixed', 15), txt([7.8, -0.4], 'CW = mirror', 'fixed', 15),
    txt([7.8, -0.95], 'dashed: length 1', 'fixed', 15)),
  widget: () => ({ k: 'value', min: -16, max: 16, step: 1, display: 'slider', start: 0 }),
  truth: ({ t1, t2 }) => BTD[t1]! * BTD[t2]!,
  reveal: ({ t1, t2 }) => [txt([7.8, -3.0], `${fx(BTD[t1]!)} × ${fx(BTD[t2]!)} = ${fx(BTD[t1]! * BTD[t2]!)}`, 'truth', 22),
    txt([-1.4, -1.2], `det ${fx(BTD[t1]!)}`, 'truth', 16), txt([6.2, -3.6], `det ${fx(BTD[t2]!)}`, 'truth', 16)],
  hints: ({ t1, t2 }) => [
    [ring([1.2, -3.6], 1)],
    [note([7.8, -1.7], 'X ignored')],
    [note([-1.4, -0.6], BT_KIND[t1]!), note([6.2, -3.0], BT_KIND[t2]!)],
    [note([-1.4, -1.2], `det ${fx(BTD[t1]!)}`), note([6.2, -3.6], `det ${fx(BTD[t2]!)}`)],
  ],
  misconceptions: [
    { test: (p, { t1, t2 }) => p === -BTD[t1]! * BTD[t2]!, hint: () => [note([7.8, -4.3], 'count the mirrors')] },
    { test: (p, { t1, t2 }) => (t1 === 2 || t2 === 2) && p === (BTD[t1]! * BTD[t2]!) / 2, hint: () => [note([7.8, -4.3], '×2 both ways: area ×4')] },
    { test: (p, { t1, t2 }) => (t1 === 2 || t2 === 2) && p === Math.sign(BTD[t1]! * BTD[t2]!), hint: () => [note([7.8, -4.3], 'longer arrows: bigger area')] },
  ],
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

/** pick-trough cards in (u, w) coordinates along the card's own turned axes: 0 trough, 1 near-miss bowl, 2 saddle, 3 round bowl, 4 upside-down trough. */
const ptSurf = (j: number, lt: number) => (s: number, t: number) =>
  [lt * s * s, lt * s * s + 0.3 * t * t, 0.45 * (s * s - t * t), 0.45 * (s * s + t * t), -lt * s * s][j]! * 0.7;
const pickSemi = defineProbe<{ lt: number; kinds: number[]; rots: number[]; options: number[]; answer: number }, number>({
  id: 'linalg.positive-semidefinite/pick-trough', concept: 'linalg.positive-semidefinite', pattern: 'pick-picture', prompt: 'Which is semi-definite but not definite?', difficulty: 2,
  generate: (r) => ({ lt: r.pick([0.5, 0.9]), kinds: [0, 1, 2, r.pick([3, 4])], rots: [0, 1, 2, 3].map(() => r.int(0, 11) * 15), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: () => scene2([-3, -2, 3, 2], txt([0, 1.1], 'q(x) ≥ 0 always', 'given', 22), txt([0, 0], 'q = 0 for some x ≠ 0', 'accent', 22), txt([0, -1.1], 'q = xᵀAx', 'fixed')),
  widget: ({ lt, kinds, rots, options }) => ({
    k: 'choice', options: options.map((j) => {
      const u = unit(rots[j]! * DEG), w = perp(u), f = ptSurf(kinds[j]!, lt);
      return scene3([{ k: 'floor', size: 3, step: 0.5 }, ...surf((x, y) => f(x * u[0] + y * u[1], x * w[0] + y * w[1]), 1.3, 'accent', u, 7)], { distance: 6, target: [0, 0, 0], pitch: 0.45 });
    }),
  }),
  truth: ({ answer }) => answer,
  reveal: () => [txt([0, -1.7], 'trough: λ ≥ 0, one λ = 0', 'truth', 16)],
  hints: () => [
    [note([-1.9, 1.7], 'never below floor')],
    [note([1.9, 1.7], 'saddles dip under')],
    [note([-1.9, -1.7], 'bowls touch once')],
    [note([1.9, -1.7], 'a flat valley')],
  ],
  misconceptions: [
    { test: (p, { kinds, options }) => kinds[options[p]!] === 1, hint: () => [note([0, -1.7], 'rises every way: definite')] },
    { test: (p, { kinds, options }) => kinds[options[p]!] === 3, hint: () => [note([0, -1.7], 'bowl: only at 0')] },
    { test: (p, { kinds, options }) => kinds[options[p]!] === 4, hint: () => [note([0, -1.7], 'that one is ≤ 0')] },
    { test: (p, { kinds, options }) => kinds[options[p]!] === 2, hint: () => [note([0, -1.7], 'saddles dip under')] },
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
/** Book-shape couplings [[εa, εb], [εb, c + εd]] as (a, b, c, d), with b² > ad so a largest ε exists. */
const COUPB: [number, number, number, number][] = [[1, 2, 2, 0], [2, 2, 1, 1], [1, 2, 3, 1], [1, 2, 1, 2], [1, 1, 1, 0], [2, 2, 3, 1], [3, 2, 1, 0], [1, 3, 2, 1]];
type LE = { ci: number; book: boolean };
const leM = ({ ci, book }: LE, e: number): Mx => {
  if (!book) { const [a, c, b] = COUP[ci]!; return [[a, e * b], [e * b, c]]; }
  const [a, b, c, d] = COUPB[ci]!; return [[e * a, e * b], [e * b, c + e * d]];
};
const leCrit = ({ ci, book }: LE) => { if (!book) { const [a, c, b] = COUP[ci]!; return Math.sqrt(a * c) / b; } const [a, b, c, d] = COUPB[ci]!; return (a * c) / (b * b - a * d); };
const epsTxt = (k: number) => (k === 1 ? 'ε' : `${fx(k)}ε`);
/** The level set q = 1 of a symmetric 2×2: an ellipse, two lines, or a hyperbola. */
function qCurve(M: Mat, role: Role, width = 2, label?: string): El2[] {
  const { values: [l1, l2], vectors: V } = symEig(M), e1: V2 = [V[0]![0]!, V[1]![0]!], e2: V2 = [V[0]![1]!, V[1]![1]!];
  if (l1! <= 1e-6) return [];
  const p1 = 1 / Math.sqrt(l1!);
  if (l2! > 1e-6) return [{ k: 'param', f: (t) => add2(sc2(e1, Math.cos(t) * p1), sc2(e2, Math.sin(t) / Math.sqrt(l2!))), from: 0, to: 2 * PI, role, width, label }];
  if (l2! > -1e-6) return [-1, 1].map((sg) => seg(add2(sc2(e1, sg * p1), sc2(e2, -9)), add2(sc2(e1, sg * p1), sc2(e2, 9)), role, width));
  const p2 = 1 / Math.sqrt(-l2!);
  return [-1, 1].map((sg): El2 => ({ k: 'param', f: (t) => add2(sc2(e1, sg * Math.cosh(t) * p1), sc2(e2, Math.sinh(t) * p2)), from: -3, to: 3, role, width }));
}
const largestEps = defineProbe<LE, number>({
  id: 'linalg.small-coupling-pd/largest-eps', concept: 'linalg.small-coupling-pd', pattern: 'set-value', prompt: 'Largest ε that keeps ellipses closed?', difficulty: 3,
  generate: (r) => (r.int(0, 1) ? { book: true, ci: r.int(0, COUPB.length - 1) } : { book: false, ci: r.int(0, COUP.length - 1) }),
  scene: (i) => {
    const crit = leCrit(i);
    let shown: (string | number)[][];
    if (!i.book) { const [a, c, b] = COUP[i.ci]!; shown = [[a, epsTxt(b)], [epsTxt(b), c]]; }
    else { const [a, b, c, d] = COUPB[i.ci]!; shown = [[epsTxt(a), epsTxt(b)], [epsTxt(b), d ? `${c}+${epsTxt(d)}` : c]]; }
    return scene2([-3.6, -2.8, 4.6, 2.8], { k: 'grid', step: 0.5, role: 'fixed' },
      ...(i.book ? [] : qCurve(leM(i, 0), 'fixed', 2, 'ε = 0')),
      ...qCurve(leM(i, crit * (i.book ? 0.4 : 0.6)), 'given', 2),
      ...qCurve(leM(i, crit * (i.book ? 0.8 : 0.85)), 'accent', 2.5),
      mat([2.3, 2.6], shown, 'given', 26),
      txt([3.4, 0.6], 'q = 1 curves', 'fixed', 15), txt([3.4, 0], 'ε grows →', 'accent', 15));
  },
  live: (i, e) => (e > 0 ? qCurve(leM(i, e), 'pred', 2) : []),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.25, display: 'slider', start: 0 }),
  truth: (i) => leCrit(i),
  reveal: (i) => {
    const { vectors: V } = symEig(leM(i, leCrit(i))), z: V2 = [V[0]![1]!, V[1]![1]!];
    let t: string;
    if (!i.book) { const [a, c, b] = COUP[i.ci]!; t = `ε = √${a * c} / ${b}`; }
    else { const [a, b, c, d] = COUPB[i.ci]!; t = `ε = ${a * c} / ${b * b - a * d}`; }
    return [txt([3.4, -1.6], t, 'truth', 18), lineThru(z, 'truth', 4)];
  },
  hints: (i) => {
    const M85 = leM(i, leCrit(i) * 0.85), { vectors: V, values } = symEig(M85), z: V2 = [V[0]![1]!, V[1]![1]!];
    const tip = sc2(z, Math.min(3, 1 / Math.sqrt(values[1]!)));
    if (!i.book) {
      const [a, c, b] = COUP[i.ci]!;
      return [
        [ring(tip, 0.4)],
        [note([3.4, -0.7], 'opens when det = 0')],
        [note([3.4, -1.3], `det = ${a * c} − ${fx(b * b)}ε²`)],
        [note([3.4, -1.9], `${fx(b * b)}ε² = ${a * c}`)],
      ];
    }
    const [a, b, c, d] = COUPB[i.ci]!, k = b * b - a * d;
    return [
      [ring(tip, 0.4)],
      [note([3.4, -0.7], 'opens when det = 0')],
      [note([3.4, -1.3], `det = ε(${a * c} − ${fx(k)}·ε)`)],
      [note([3.4, -1.9], 'ε > 0, so'), note([3.4, -2.3], `${a * c} − ${fx(k)}·ε = 0`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { if (i.book) return false; const [a, c, b] = COUP[i.ci]!; return Math.abs(p - (a * c) / b) < 0.13 && a * c !== b; }, hint: () => [note([3.4, -2.5], 'take the root')] },
    { test: (p, i) => { if (!i.book) return false; const [a, b, c, d] = COUPB[i.ci]!; return d !== 0 && Math.abs(p - (a * c) / (b * b)) < 0.13 && Math.abs(p - leCrit(i)) > 0.13; }, hint: () => [note([3.4, -2.5], 'εd adds to det')] },
    { test: (p, i) => { if (!i.book) return false; const [a, b, c] = COUPB[i.ci]!; return Math.abs(p - Math.sqrt(a * c) / b) < 0.13 && Math.abs(p - leCrit(i)) > 0.13; }, hint: () => [note([3.4, -2.5], 'corner shrinks too')] },
  ],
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
      mat([2.9, 3.25], [[a, epsTxt(b)], [epsTxt(b), c]], 'given', 34));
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
/** Non-symmetric contrasts: real, distinct eigenvalues, eigen-lines NOT perpendicular. */
const NONSYM: Mx[] = [[[2, 1], [0, 1]], [[1, 0], [1, 2]], [[2, 0], [1, 1]], [[3, 1], [0, 1]], [[1, -1], [0, 2]]];
/** Eigen-directions (angles) of a 2×2 with real distinct eigenvalues. */
function eigAngles(A: Mx): [number, number] {
  const [[a, b], [c, d]] = A as [[number, number], [number, number]], tr = a + d, dt = a * d - b * c, q = Math.sqrt(tr * tr / 4 - dt);
  const v = (l: number): V2 => (Math.abs(b) > 1e-9 ? [b, l - a] : Math.abs(c) > 1e-9 ? [l - d, c] : Math.abs(l - a) < 1e-9 ? [1, 0] : [0, 1]);
  return [ang(v(tr / 2 + q)), ang(v(tr / 2 - q))];
}
const whichPerp = defineProbe<{ A: Mx; sym: boolean; options: number[]; answer: number; skew: number }, number>({
  id: 'linalg.spectral-theorem/eigen-lines', concept: 'linalg.spectral-theorem', pattern: 'pick-picture', prompt: 'Which picture shows A’s eigen-lines?', difficulty: 3,
  generate: (r) => { const sym = r.int(0, 2) > 0; return { A: sym ? r.pick(SYMS) : r.pick(NONSYM), sym, skew: r.sign() * 35 * DEG, ...shuffled(r, 0, [1, 2]) }; },
  scene: ({ A, sym }) => grid(3.4, arr([0, 0], ap(A, [1, 0]), 'x', 'Ae₁'), arr([0, 0], ap(A, [0, 1]), 'y', 'Ae₂'), mat([-3.3, 3.3], A, 'given', 24), txt([2, -3], sym ? 'A = Aᵀ' : 'A ≠ Aᵀ', 'accent')),
  widget: ({ A, sym, skew, options }) => {
    const [t1, t2] = eigAngles(A);
    const cand: [number, number][] = sym ? [[t1, t2], [t1, t2 + skew], [t1 + PI / 6, t2 + PI / 6]] : [[t1, t2], [t1, t1 + PI / 2], [t1 + PI / 6, t2 + PI / 6]];
    return { k: 'choice', options: options.map((j) => grid(2.6, lineThru(unit(cand[j]![0]), 'accent', 2.4, [0, 0], false, 3), lineThru(unit(cand[j]![1]), 'accent', 2.4, [0, 0], false, 3))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ A, sym }) => {
    const [t1, t2] = eigAngles(A);
    return [lineThru(unit(t1), 'truth', 2.4, [0, 0], false, 3), lineThru(unit(t2), 'truth', 2.4, [0, 0], false, 3),
      sym ? rightMark([0, 0], unit(t1), 0.3, 'truth') : txt([-1.8, -2.4], `${Math.round(Math.abs(lineDiff(t1, t2)) / DEG)}°, not 90°`, 'truth', 16)];
  },
  hints: ({ A, sym }) => {
    const u = unit(eigAngles(A)[sym ? 0 : 1]);
    return [
      [under([2, -3], 1, 0.35)],
      [note([-1.8, -3], sym ? 'symmetric: ⟂ axes' : 'not symmetric')],
      [note([-1.8, -2.4], 'check Av ∥ v')],
      [arr([0, 0], sc2(u, 0.6), 'hint', 'v'), arr([0, 0], ap(A, sc2(u, 0.6)), 'hint', 'Av')],
    ];
  },
  misconceptions: [
    { test: (p, { sym, options }) => sym && options[p] === 1, hint: () => [note([1.8, 3], 'not perpendicular')] },
    { test: (p, { sym, options }) => !sym && options[p] === 1, hint: () => [note([1.4, 3], 'only A = Aᵀ gives ⟂')] },
  ],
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
/** Text column x and top y for a diag(a, b) picture fitted to the rectangle. */
const drX = (a: number) => Math.max(a, 2) + 3;
const drY = (b: number) => Math.max(b, 2) + 1.5;
const diagRoot = defineProbe<{ a: number; b: number }, V2>({
  id: 'linalg.matrix-square-root/diag-root', concept: 'linalg.matrix-square-root', pattern: 'place-point', prompt: 'Where does M send (1, 1)?', difficulty: 2,
  generate: (r) => { const [a, b] = r.shuffle([1, 4, 9]).slice(0, 2) as [number, number]; return { a, b }; },
  scene: ({ a, b }) => scene2([-1, -1.2, drX(a) + 2.6, drY(b)], { k: 'grid', step: 1, role: 'fixed' },
    { k: 'polyline', pts: [[0, 0], [a, 0], [a, b], [0, b]], closed: true, fill: true, role: 'given', width: 2 }, txt([a / 2, b + 0.5], `A = diag(${a}, ${b})`),
    { k: 'polyline', pts: [[0, 0], [1, 0], [1, 1], [0, 1]], closed: true, fill: true, role: 'accent', width: 2 }, dot2([1, 1], 'accent', '(1, 1)'),
    txt([drX(a), drY(b) - 0.5], 'M·M = A', 'accent', 22), txt([drX(a), drY(b) - 1.1], 'M diagonal, > 0', 'fixed', 15)),
  widget: () => ({ k: 'point', start: [-0.5, -0.5], snap: 0.5 }),
  truth: ({ a, b }) => [Math.sqrt(a), Math.sqrt(b)],
  reveal: ({ a, b }) => {
    const ra = Math.sqrt(a), rb = Math.sqrt(b);
    return [
      { k: 'polyline', pts: [[0, 0], [1, 0], [1, 1], [0, 1]], closed: true, role: 'truth', width: 2, dash: true },
      { k: 'polyline', pts: [[0, 0], [ra, 0], [ra, rb], [0, rb]], closed: true, role: 'truth', width: 3 },
      { k: 'polyline', pts: [[0, 0], [a, 0], [a, b], [0, b]], closed: true, role: 'truth', width: 2, dash: true },
      arr([1, 1], [ra, rb], 'truth', 'M', 2.5), arr([ra, rb], [a, b], 'truth', 'M again', 2.5),
      truthPoint([ra, rb], `(${ra}, ${rb})`),
    ];
  },
  hints: ({ a, b }) => [
    [ring([a, b], 0.5)],
    [note([drX(a), drY(b) - 1.7], 'M twice = A')],
    [{ k: 'polyline', pts: [[0, 0], [a / 2, 0], [a / 2, b / 2], [0, b / 2]], closed: true, role: 'hint', width: 2, dash: true }, note([drX(a), drY(b) - 2.3], 'inside this')],
    [mark([Math.sqrt(a), 0], `x: √${a}`)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => near(p, [a / 2, b / 2], 0.3), hint: ({ a, b }) => [note([drX(a), drY(b) - 2.9], 'root, not half')] },
    { test: (p, { a, b }) => near(p, [a, b], 0.3), hint: ({ a, b }) => [note([drX(a), drY(b) - 2.9], 'that is A')] },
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
  id: 'linalg.matrix-square-root/which-squares', concept: 'linalg.matrix-square-root', pattern: 'pick-picture', prompt: 'Which positive M has M·M = A?', difficulty: 2,
  generate: (r) => { const [p, q] = r.shuffle([1, 2, 3]).slice(0, 2) as [number, number]; return { p, q, ...shuffled(r, 0, [1, 2, 3]) }; },
  scene: ({ p, q }) => { const L = sqL(p, q); return scene2([-1, -1, 2 * L, L], { k: 'grid', step: 1, role: 'fixed' }, { k: 'polyline', pts: [[0, 0], [p * p, 0], [p * p, q * q], [0, q * q]], closed: true, fill: true, role: 'given', width: 2 }, txt([L * 1.4, L * 0.93], `A = diag(${p * p}, ${q * q})`, 'given', 22), unitSq()); },
  widget: ({ p, q, options }) => {
    const cand: [number, number][] = [[p, q], [p * p / 2, q * q / 2], [p * p, q], [-p, q]];
    if (cand[2]![1] === q && p * p === p) cand[2] = [p, q * q];
    return { k: 'choice', options: options.map((j) => { const [x, y] = cand[j]!; const L = sqL(p, q); return scene2([-p - 1, -1.6, L, L], { k: 'grid', step: 1, role: 'fixed' }, { k: 'polyline', pts: [[0, 0], [x, 0], [x, y], [0, y]], closed: true, fill: true, role: 'accent', width: 2 }, txt([L / 2, -0.9], `diag(${fx(x)}, ${fx(y)})`, 'accent', 15)); }) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ p, q }) => [{ k: 'polyline', pts: [[0, 0], [p, 0], [p, q], [0, q]], closed: true, role: 'truth', width: 3 }, txt([sqL(p, q) * 1.4, sqL(p, q) * 0.8], `M = diag(${p}, ${q})`, 'truth', 20)],
  hints: ({ p, q }) => [
    [ring([p * p, q * q], 0.5)],
    [note([sqL(p, q) * 1.4, sqL(p, q) * 0.67], 'apply M twice')],
    [note([sqL(p, q) * 1.4, sqL(p, q) * 0.54], 'each side: √')],
    [mark([p, 0], `√${p * p}`)],
  ],
  misconceptions: [
    { test: (pp, { options }) => options[pp] === 1, hint: ({ p, q }) => [note([sqL(p, q) * 1.4, sqL(p, q) * 0.41], 'root, not half')] },
    { test: (pp, { options }) => options[pp] === 3, hint: ({ p, q }) => [note([sqL(p, q) * 1.4, sqL(p, q) * 0.41], 'squares right, but negative')] },
  ],
});

// ═════════════ linalg.linear-functionals ═════════════
const FAS: V2[] = [[1, 0.5], [0.5, 1], [1, -0.5], [-0.5, 1], [1, 0], [-1, 1], [0.5, -1]];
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
  scene: ({ a, c }) => grid(4, ...levels(a, 5, 4), arr([0, 0], a, 'accent', 'a'), txt([-2.6, 3.5], `target: ${c}`, 'accent', 22)),
  widget: ({ a }) => ({ k: 'vector', from: [0, 0], start: sc2(dir2(perp(a)), 1.5), snap: 0.1 }),
  truth: ({ a, c }) => sc2(a, c / dot(a, a)),
  judge: (p, { a, c }) => { const e = Math.abs(dot(a, p) - c) / Math.hypot(...a); return { ok: e <= 0.15, err: e }; },
  reveal: ({ a, c }) => { const p = sc2(a, c / dot(a, a)); return [lineThru(perp(a), 'truth', 6, p, false, 3), txt(add2(p, sc2(dir2(a), 0.45)), `reads ${c}`, 'truth')]; },
  hints: ({ a, c }) => {
    const p1 = sc2(a, 1 / dot(a, a));
    return [
      [ring(add2(p1, sc2(dir2(perp(a)), 2.5)), 0.4)],
      [nudge([0, 0], sc2(p1, Math.sign(c) * 1), Math.sign(c) > 0 ? '+1 per line' : '−1 per line')],
      Math.abs(c) === 1
        ? [lineThru(perp(a), 'hint', 6, sc2(a, c / dot(a, a)), true, 2), note(add2(sc2(a, c / dot(a, a)), sc2(dir2(perp(a)), -2.5)), 'this line?')]
        : [lineThru(perp(a), 'hint', 6, sc2(a, (c - Math.sign(c)) / dot(a, a)), true, 2), note(add2(sc2(a, (c - Math.sign(c)) / dot(a, a)), sc2(dir2(perp(a)), -2.5)), String(c - Math.sign(c)))],
      Math.abs(c) === 1
        ? [arr([0, 0], sc2(a, c / dot(a, a)), 'hint', undefined, 2.5), lineThru(perp(a), 'hint', 6, sc2(a, c / dot(a, a)), true, 3)]
        : [lineThru(perp(a), 'hint', 6, sc2(a, c / dot(a, a)), true, 3)],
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
      if (len2(u) < 1 || len2(v) < 1 || fu === 0 || fv === 0 || fu + fv === 0 || Math.abs(fu + fv) > 8 || Math.max(Math.abs(s[0]), Math.abs(s[1])) > 3.5 || fu * fv === fu + fv) continue;
      return { a, u, v };
    }
  },
  scene: ({ a, u, v }) => grid(4,
    arr([0, 0], u, 'given', `f = ${fx(dot(a, u))}`), arr([0, 0], v, 'given', `f = ${fx(dot(a, v))}`),
    arr(u, add2(u, v), 'fixed', undefined, 1.5), arr([0, 0], add2(u, v), 'accent', 'u + v'), txt([-2.6, 3.5], 'f linear', 'accent')),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, display: 'slider', start: 0 }),
  truth: ({ a, u, v }) => dot(a, add2(u, v)),
  reveal: ({ a, u, v }) => [...levels(a, 8, 4, 'fixed', false), lineThru(perp(a), 'truth', 6, add2(u, v), false, 2.5),
    txt([2.4, -3.5], `${fx(dot(a, u))} + ${fp(dot(a, v))} = ${fx(dot(a, add2(u, v)))}`, 'truth', 22)],
  hints: ({ a, u, v }) => [
    [ring(u, 0.4), ring(v, 0.4)],
    [note([2.4, -2.8], 'readings add')],
    [nudge([0, 0], u), nudge(u, add2(u, v)), ...levels(a, 8, 4, 'hint', false).map((e) => ({ ...e, opacity: 0.35 }) as El2)],
    [note([2.4, -3.5], 'f(u) + f(v)')],
  ],
  misconceptions: [{ test: (p, { a, u, v }) => p === dot(a, u) * dot(a, v), hint: () => [note([-2.4, -3.5], 'add, not multiply')] }],
});

// ═════════════ linalg.dual-basis ═════════════
/** Skewed bases; in each, e₂ sits at least 25° away from the perpendicular to e₁, so the e¹ = 1 line is visibly not ⟂ e₁. */
const SKEWB: [V2, V2][] = [[[1, 0], [0.6, 1]], [[1, 0.5], [0, 1]], [[1, 0], [-0.7, 1]], [[1, -0.5], [-0.2, 1]], [[1.2, 0.3], [0.4, 1]]];
const dualLine = defineProbe<{ bi: number; options: number[]; answer: number }, number>({
  id: 'linalg.dual-basis/level-line', concept: 'linalg.dual-basis', pattern: 'pick-picture', prompt: 'Where does e¹ read exactly 1?', difficulty: 3,
  generate: (r) => ({ bi: r.int(0, SKEWB.length - 1), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: ({ bi }) => { const [e1, e2] = SKEWB[bi]!; return grid(2.8, arr([0, 0], e1, 'x', 'e₁', 3.5), arr([0, 0], e2, 'y', 'e₂', 3.5), txt([-1.4, 2.4], 'e¹(e₁) = 1', 'accent'), txt([-1.4, -2.4], 'e¹(e₂) = 0', 'accent')); },
  widget: ({ bi, options }) => {
    const [e1, e2] = SKEWB[bi]!;
    const cand: El2[] = [lineThru(e2, 'accent', 4, e1, false, 3), lineThru(perp(e1), 'accent', 4, e1, false, 3), lineThru(e1, 'accent', 4, e2, false, 3), lineThru(e2, 'accent', 4, sc2(e1, -1), false, 3)];
    return { k: 'choice', options: options.map((j) => grid(2.8, arr([0, 0], e1, 'x', 'e₁', 3.5), arr([0, 0], e2, 'y', 'e₂', 3.5), cand[j]!)) };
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
/** A unit vector ⟂ d (the normal of one plane that contains the line along d). */
const sideOf = (d: V3): V3 => v3(normalize(cross(d, Math.abs(d[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0])));
/** Turn v about the unit axis k by angle t (right-hand rule). */
const rotAbout = (v: V3, k: V3, t: number): V3 => add3(add3(sc3(v, Math.cos(t)), sc3(v3(cross(k, v)), Math.sin(t))), sc3(k, dot(k, v) * (1 - Math.cos(t))));
const annPlanes = defineProbe<{ d: V3; options: number[]; answer: number }, number>({
  id: 'linalg.annihilator/level-planes', concept: 'linalg.annihilator', pattern: 'pick-picture', prompt: 'Which level planes read 0 along L?', difficulty: 3,
  generate: (r) => ({ d: r.pick(LDIRS), ...shuffled(r, 0, [1, 2]) }),
  scene: ({ d }) => scene3([{ k: 'floor', size: 3, step: 0.5 }, { k: 'axis3', point: O3, dir: d, length: 3.6, role: 'accent' }, { k: 'segment3', a: sc3(d, -1.6), b: sc3(d, 1.6), role: 'accent', width: 3 }, t3(sc3(d, 1.85), 'L'), t3([0, 0, 1.8], 'f = 0 on L')], { distance: 6, target: [0, 0, 0.2] }),
  widget: ({ d, options }) => {
    const side = sideOf(d);
    const cand: V3[] = [side, d, v3(normalize(add3(d, side)))];
    return { k: 'choice', options: options.map((j) => scene3([{ k: 'segment3', a: sc3(d, -1.6), b: sc3(d, 1.6), role: 'given', width: 4 }, ...stack(cand[j]!, 'accent')], { distance: 5.5, target: [0, 0, 0] })) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ d }) => [...stack(sideOf(d), 'truth', 0.2), t3([0, 0, -0.6], 'L inside f = 0', 'truth')],
  hints: ({ d }) => [
    [ring3(sc3(d, 1.2), 0.2)],
    [note3([0, 0, 1.45], 'L lies in f = 0')],
    [nudge3(sc3(d, -0.8), sc3(d, 0.8), 'one level')],
    [{ k: 'plane3', point: O3, normal: sideOf(d), size: 2.2, role: 'hint', opacity: 0.18 }],
  ],
  misconceptions: [{ test: (p, { options }) => options[p] === 1, hint: () => [note3([0, 0, -0.6], 'L crosses those')] }],
});

/** Arrows ⟂ the subspace (each is a functional a·x that reads 0 on it), by the subspace's dimension k. */
const annArrows = (k: number, d: V3): V3[] => {
  const a = sideOf(d), b = v3(cross(d, a));
  return k === 0 ? [[1, 0, 0], [0, 1, 0], [0, 0, 1]] : k === 1 ? [a, b] : k === 2 ? [d] : [];
};
const annDim = defineProbe<{ k: number; d: V3; start: number }, number>({
  id: 'linalg.annihilator/dimension', concept: 'linalg.annihilator', pattern: 'count', prompt: 'How many independent functionals read 0 here?', difficulty: 2,
  generate: (r) => { const k = r.pick([1, 1, 2, 2, 0, 3]); return { k, d: r.pick(LDIRS), start: r.pick([0, 1, 2, 3].filter((x) => x !== 3 - k)) }; },
  scene: ({ k, d }) => scene3([
    { k: 'floor', size: 3, step: 0.5 },
    k === 3 ? { k: 'sphere3', c: O3, r: 1.3, role: 'accent', opacity: 0.12 } : k === 2 ? { k: 'plane3', point: O3, normal: d, size: 2.6, role: 'accent', opacity: 0.35 } : k === 1 ? { k: 'segment3', a: sc3(d, -1.6), b: sc3(d, 1.6), role: 'accent', width: 4 } : { k: 'point3', at: O3, role: 'accent', size: 0.1 },
    t3([0, 0, 1.8], ['just 0 in ℝ³', 'line in ℝ³', 'plane in ℝ³', 'all of ℝ³'][k]!),
  ], { distance: 6, target: [0, 0, 0.2] }),
  widget: ({ start }) => ({ k: 'count', max: 3, start }),
  truth: ({ k }) => 3 - k,
  reveal: ({ k, d }) => [
    ...annArrows(k, d).map((a, j) => arr3(O3, sc3(a, 1.2), 'truth', `a${'₁₂₃'[j]}`)),
    k === 3 ? { k: 'point3', at: O3, role: 'truth', size: 0.08, label: 'only a = 0' } : null,
    t3([0, 0, -0.6], `3 − ${k} = ${3 - k}`, 'truth'),
  ].filter(Boolean) as El3[],
  hints: ({ k, d }) => {
    const ar = annArrows(k, d), inS: V3[] = k === 3 ? [[1, 0, 0], [0, 1, 0], [0, 0, 1]] : k === 2 ? [sideOf(d), v3(cross(d, sideOf(d)))] : [];
    return [
      [ring3(O3, 0.3)],
      [note3([0, 0, 1.45], 'f = a·x: a ⟂ it')],
      k === 0 ? [arr3(O3, ar[0]!, 'hint', 'a₁'), arr3(O3, ar[1]!, 'hint', 'a₂')]
        : k === 1 ? [{ k: 'plane3', point: O3, normal: ar[0]!, size: 2.2, role: 'hint', opacity: 0.15 }, arr3(O3, ar[0]!, 'hint', 'a₁')]
          : [...inS.map((u) => arr3(O3, sc3(u, 1.1), 'hint')), note3(sc3(inS[0]!, 1.35), 'a ⟂ all these')],
      k === 0 ? [arr3(O3, ar[2]!, 'hint', 'a₃?')]
        : k === 1 ? [{ k: 'plane3', point: O3, normal: ar[1]!, size: 2.2, role: 'hint', opacity: 0.15 }, arr3(O3, ar[1]!, 'hint', 'a₂?')]
          : k === 2 ? [arr3(O3, sc3(d, 1.2), 'hint', 'only ⟂ way?')] : [note3([0, 0, 1.15], 'nothing ⟂ to all')],
    ];
  },
  misconceptions: [{ test: (p, { k }) => p === k && k !== 3 - k, hint: () => [note3([0, 0, 2.1], 'count arrows ⟂ to it')] }],
});

const annSecond = defineProbe<{ d: V3; n1: V3; n2: V3; options: number[]; answer: number }, number>({
  id: 'linalg.annihilator/second-functional', concept: 'linalg.annihilator', pattern: 'pick-picture', prompt: 'Which new functional also reads 0 on L?', difficulty: 3,
  generate: (r) => {
    const d = r.pick(LDIRS), n1 = rotAbout(sideOf(d), d, r.int(0, 5) * 30 * DEG), n2 = v3(normalize(rotAbout(n1, d, r.pick([70, 90, 110]) * DEG)));
    return { d, n1: v3(normalize(n1)), n2, ...shuffled(r, 0, [1, 2, 3]) };
  },
  scene: ({ d, n1 }) => scene3([
    { k: 'axis3', point: O3, dir: d, length: 3.6, role: 'accent' }, { k: 'segment3', a: sc3(d, -1.6), b: sc3(d, 1.6), role: 'accent', width: 3 }, t3(sc3(d, 1.85), 'L', 'accent'),
    { k: 'plane3', point: O3, normal: n1, size: 2.4, role: 'given', opacity: 0.22 }, t3(add3(sc3(v3(cross(n1, d)), 1.35), [0, 0, 0.1]), 'f = 0'),
    { k: 'point3', at: O3, role: 'fixed', size: 0.05 },
  ], { distance: 6, target: [0, 0, 0] }),
  widget: ({ d, n1, n2, options }) => {
    const tilt = v3(normalize(add3(sc3(n2, Math.cos(50 * DEG)), sc3(d, Math.sin(50 * DEG)))));
    const cand: El3[] = [
      { k: 'plane3', point: O3, normal: n2, size: 2.4, role: 'accent', opacity: 0.35 },
      { k: 'plane3', point: O3, normal: n1, size: 2.4, role: 'accent', opacity: 0.35 },
      { k: 'plane3', point: O3, normal: tilt, size: 2.4, role: 'accent', opacity: 0.35 },
      { k: 'plane3', point: sc3(n2, 0.8), normal: n2, size: 2.4, role: 'accent', opacity: 0.35 },
    ];
    return { k: 'choice', options: options.map((j) => scene3([
      { k: 'plane3', point: O3, normal: n1, size: 2.4, role: 'fixed', opacity: 0.12 },
      { k: 'segment3', a: sc3(d, -1.7), b: sc3(d, 1.7), role: 'given', width: 4 }, cand[j]!, { k: 'point3', at: O3, role: 'given', size: 0.06 },
    ], { distance: 5.5, target: [0, 0, 0] })) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ n2 }) => [{ k: 'plane3', point: O3, normal: n2, size: 2.4, role: 'truth', opacity: 0.3 }, t3([0, 0, -1.5], 'two: f and g', 'truth')],
  hints: ({ d, n1, n2 }) => {
    const w1 = v3(cross(n1, d)), w2 = v3(cross(n2, d)), ang12 = Math.acos(Math.max(-1, Math.min(1, dot(w1, w2))));
    const arc: V3[] = Array.from({ length: 17 }, (_, i) => sc3(rotAbout(w1, d, (ang12 * i) / 16), 1.25));
    return [
      [ring3(sc3(d, 1.3), 0.2)],
      [note3([0, 0, 1.75], 'must contain L')],
      [note3([0, 0, 1.45], 'through 0, not f')],
      [{ k: 'path3', pts: arc.slice(0, 16), role: 'hint', width: 3 }, nudge3(arc[15]!, arc[16]!), note3(sc3(arc[16]!, 1.2), 'swing about L')],
    ];
  },
  misconceptions: [
    { test: (p, { options }) => options[p] === 1, hint: () => [note3([0, 0, 2.05], 'that is f again')] },
    { test: (p, { options }) => options[p] === 2, hint: () => [note3([0, 0, 2.05], 'L pokes through it')] },
    { test: (p, { options }) => options[p] === 3, hint: () => [note3([0, 0, 2.05], 'misses 0: reads ≠ 0')] },
  ],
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

/** Slot factors for the rescale probe: never both 1, so at least one slot changes. */
const SCALES: [number, number][] = [[2, 1], [1, 2], [3, 1], [1, 3], [-1, 1], [1, -1], [2, 3], [3, 2], [-1, 2], [2, -1], [-1, -1], [3, -1], [2, 2]];
const sx = (a: number, s: string) => (a === 1 ? s : a === -1 ? `−${s}` : `${a}${s}`);
const formScale = defineProbe<{ P: Mx; v: V2; w: V2; a: number; b: number }, number>({
  id: 'linalg.bilinear-forms/rescale', concept: 'linalg.bilinear-forms', pattern: 'set-value', prompt: 'Arrows rescaled: what is Ψ now?', difficulty: 2,
  generate: (r) => { const [a, b] = r.pick(SCALES); return { ...formInst(r, Math.min(6, Math.floor(18 / Math.abs(a * b)))), a, b }; },
  scene: ({ P, v, w, a, b }) => {
    const val = dot(v, ap(P, w)), m = Math.max(4, ...[v, w, sc2(v, a), sc2(w, b)].flatMap((x) => x.map(Math.abs))) + 0.9;
    return scene2([-m, -m, m, m], { k: 'grid', step: 1, role: 'fixed' },
      a !== 1 && arr([0, 0], sc2(v, a), 'accent', sx(a, 'v'), 4), b !== 1 && arr([0, 0], sc2(w, b), 'accent', sx(b, 'w'), 4),
      arr([0, 0], v, 'given', 'v', 2.5), arr([0, 0], w, 'given', 'w', 2.5),
      txt([-m * 0.55, m * 0.88], `Ψ(v, w) = ${fx(val)}`), txt([m * 0.5, -m * 0.88], `Ψ(${sx(a, 'v')}, ${sx(b, 'w')}) = ?`, 'accent'));
  },
  widget: () => ({ k: 'value', min: -18, max: 18, step: 1, display: 'slider', start: 0 }),
  truth: ({ P, v, w, a, b }) => a * b * dot(v, ap(P, w)),
  reveal: ({ P, v, w, a, b }) => {
    const val = dot(v, ap(P, w)), m = Math.max(4, ...[v, w, sc2(v, a), sc2(w, b)].flatMap((x) => x.map(Math.abs))) + 0.9;
    return [txt([m * 0.5, -m * 0.72], `${fp(a)} · ${fp(b)} · ${fp(val)} = ${fx(a * b * val)}`, 'truth', 22)];
  },
  hints: ({ P, v, w, a, b }) => {
    const val = dot(v, ap(P, w)), m = Math.max(4, ...[v, w, sc2(v, a), sc2(w, b)].flatMap((x) => x.map(Math.abs))) + 0.9;
    return [
      [under([-m * 0.55, m * 0.88], m * 0.3, m * 0.07)],
      [note([-m * 0.55, m * 0.74], 'linear per slot')],
      [note([-m * 0.55, m * 0.6], `slot 1: × ${fp(a)}`), note([-m * 0.55, m * 0.47], `slot 2: × ${fp(b)}`)],
      [note([m * 0.5, -m * 0.72], `${fp(a)} · ${fp(b)} · ${fp(val)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { P, v, w, a, b }) => a + b !== a * b && p === (a + b) * dot(v, ap(P, w)), hint: ({ a, b }) => [note([0, -0.9], `× ${fp(a)}, then × ${fp(b)}`)] },
    { test: (p, { P, v, w, a, b }) => a !== 1 && b !== 1 && (p === a * dot(v, ap(P, w)) || p === b * dot(v, ap(P, w))), hint: () => [note([0, -0.9], 'both slots scale it')] },
    { test: (p, { P, v, w, a, b }) => p === -a * b * dot(v, ap(P, w)), hint: () => [note([0, -0.9], 'check the sign')] },
  ],
});

/** Forms given by their four basis readings: Ψ(eᵢ, eⱼ) is the entry in row i, column j. */
const mxKey = (M: Mx) => JSON.stringify(M.map((r) => r.map((x) => x + 0)));
const entryCands = (P: Mx, pick: (xs: Mx[]) => Mx[]): Mx[] => {
  const T = transpose(P), rs: Mx = [P[1]!, P[0]!], cs: Mx = P.map((r) => [r[1]!, r[0]!]);
  const seen = new Set([mxKey(P)]), out: Mx[] = [];
  const add = (M: Mx) => { if (!seen.has(mxKey(M))) { seen.add(mxKey(M)); out.push(M); } };
  add(T);
  for (const M of pick([rs, cs, I2, [[0, 1], [1, 0]], [[1, 1], [1, 1]], [[2, 0], [0, 1]]])) add(M);
  return [P, ...out.slice(0, 3)];
};
const entryBasis = defineProbe<{ P: Mx; order: number[]; cands: Mx[]; options: number[]; answer: number }, number>({
  id: 'linalg.bilinear-forms/entry-from-basis', concept: 'linalg.bilinear-forms', pattern: 'pick-picture', prompt: 'Which matrix is Ψ?', difficulty: 2,
  generate: (r) => {
    const dotp = r.int(0, 4) === 0;
    let P: Mx = I2;
    if (!dotp) do P = [[r.int(-2, 2), r.int(-2, 2)], [r.int(-2, 2), r.int(-2, 2)]]; while (P[0]![1] === P[1]![0] || P.flat().filter((x) => x !== 0).length < 3);
    return { P, order: r.shuffle([0, 1, 2, 3]), cands: entryCands(P, (xs) => r.shuffle(xs)), ...shuffled(r, 0, [1, 2, 3]) };
  },
  scene: ({ P, order }) => {
    const isDot = mxKey(P) === mxKey(I2);
    return scene2([-2.2, -2.6, 6.6, 3.0], { k: 'grid', step: 1, role: 'fixed' },
      arr([0, 0], [1.5, 0], 'x', 'e₁', 3.5), arr([0, 0], [0, 1.5], 'y', 'e₂', 3.5),
      ...order.map((q, j) => { const i = q >> 1, jj = q & 1; return txt([4.2, 2.0 - j * 0.85], `Ψ(e${'₁₂'[i]}, e${'₁₂'[jj]}) = ${fx(P[i]![jj]!)}`, 'given', 20); }),
      isDot && txt([4.2, -1.6], 'Ψ(v, w) = v·w', 'accent', 18));
  },
  widget: ({ cands, options }) => ({ k: 'choice', options: options.map((j) => scene2([-2, -1.4, 2, 1.4], mat([-1.15, 1.0], cands[j]!, 'accent', 40))) }),
  truth: ({ answer }) => answer,
  reveal: ({ P }) => [mat([-1.9, -0.5], P, 'truth', 34), txt([0.3, -2.25], 'entry ij = Ψ(eᵢ, eⱼ)', 'truth', 16)],
  hints: ({ P, order }) => {
    const j12 = order.indexOf(1);
    return [
      [under([4.2, 2.0 - j12 * 0.85], 1.5, 0.32)],
      [note([0.4, -1.0], 'Ψ(eᵢ, eⱼ) = eᵢᵀΨeⱼ')],
      [note([0.4, -1.6], 'row i, column j')],
      [mat([-2.1, -0.9], [[fx(P[0]![0]!), fx(P[0]![1]!)], ['?', '?']], 'hint', 30)],
    ];
  },
  misconceptions: [
    { test: (p, { P, cands, options }) => options[p] !== 0 && mxKey(cands[options[p]!]!) === mxKey(transpose(P)), hint: () => [note([4.2, -2.2], 'Ψ(e₁, e₂): row 1')] },
    { test: (p, { cands, options }) => options[p] !== 0 && mxKey(cands[options[p]!]!) === mxKey(I2), hint: () => [note([4.2, -2.2], 'not the dot product')] },
  ],
});

// ═════════════ linalg.indefinite-forms ═════════════
const negRegion = defineProbe<{ m: number; sg: number; options: number[]; answer: number }, number>({
  id: 'linalg.indefinite-forms/negative-region', concept: 'linalg.indefinite-forms', pattern: 'pick-picture', prompt: 'Where is the “length” negative?', difficulty: 2,
  generate: (r) => ({ m: r.pick([1, 2, 0.5]), sg: r.sign(), ...shuffled(r, 0, [1, 2, 3]) }),
  scene: ({ m, sg }) => {
    const a = m * m, lbl = `q = ${sg > 0 ? '' : '−'}${a === 1 ? '' : fx(a)}x² ${sg > 0 ? '−' : '+'} y²`;
    const hyp = (s: number): V2 => sg > 0 ? [Math.cosh(s) / m, Math.sinh(s)] : [Math.sinh(s) / m, Math.cosh(s)];
    return grid(2.8, { k: 'param', f: hyp, from: -1.6, to: 1.6, role: 'given', width: 2.5 }, { k: 'param', f: (s) => sc2(hyp(s), -1), from: -1.6, to: 1.6, role: 'given', width: 2.5 }, txt([-2.05, 2.55], lbl, 'accent', 20), txt(sg > 0 ? [1.6, 0.35] : [0.4, 1.7], 'q = 1', 'given', 14));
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
/** The two lines q = 1 of the degenerate form DEGEN[di]: both run along its blind direction n. */
const degenLines = (di: number, role: Role, L = 3): El2[] => {
  const nn = dir2(DEGEN[di]!.n), s = 1 / len2(perp(DEGEN[di]!.n));
  return [lineThru(nn, role, L, sc2(perp(nn), s), false, 2.5), lineThru(nn, role, L, sc2(perp(nn), -s), false, 2.5)];
};
/** Nondegenerate forms for the distractor cards: q = 1 curves (1, 3, 6 indefinite; the rest definite). */
const hypB = (f: (s: number) => V2): El2[] => [{ k: 'param', f, from: -1.5, to: 1.5, role: 'accent', width: 2.5 }, { k: 'param', f: (s) => sc2(f(s), -1), from: -1.5, to: 1.5, role: 'accent', width: 2.5 }];
const ellB = (a: number, b: number): El2[] => [{ k: 'param', f: (t) => [a * Math.cos(t), b * Math.sin(t)], from: 0, to: 2 * PI, role: 'accent', width: 2.5 }];
const NONDEG: Record<number, { t: string; els: () => El2[]; indef: boolean }> = {
  1: { t: 'x² − y²', els: () => hypB((s) => [Math.cosh(s), Math.sinh(s)]), indef: true },
  2: { t: 'x² + y²', els: () => ellB(1, 1), indef: false },
  3: { t: '2xy', els: () => hypB((s) => [Math.exp(s) / Math.SQRT2, Math.exp(-s) / Math.SQRT2]), indef: true },
  4: { t: '2x² + y²', els: () => ellB(Math.SQRT1_2, 1), indef: false },
  5: { t: 'x² + ¼y²', els: () => ellB(1, 2), indef: false },
  6: { t: 'y² − x²', els: () => hypB((s) => [Math.sinh(s), Math.cosh(s)]), indef: true },
  7: { t: '¼x² + y²', els: () => ellB(2, 1), indef: false },
};
const formCard = (kind: number, di: number): Scene2 => {
  const els = kind === 0 ? degenLines(di, 'accent') : NONDEG[kind]!.els();
  const t = kind === 0 ? DEGEN[di]!.t : NONDEG[kind]!.t;
  return scene2([-2.4, -2.4, 2.4, 2.4], { k: 'grid', step: 1, role: 'fixed' }, ...els, txt([-1.2, 2.0], `q = ${t}`, 'given', 20));
};
const degenerate = defineProbe<{ di: number; options: number[]; answer: number }, number>({
  id: 'linalg.indefinite-forms/degenerate', concept: 'linalg.indefinite-forms', pattern: 'pick-picture', prompt: 'Which form ignores some nonzero vector?', difficulty: 2,
  generate: (r) => ({ di: r.int(0, 3), ...shuffled(r, 0, r.shuffle([1, 2, 3, 4, 5, 6, 7]).slice(0, 3)) }),
  scene: () => scene2([-3.4, -2.6, 3.4, 2.7], { k: 'grid', step: 1, role: 'fixed' },
    txt([-1.7, 2.25], 'Ψ(n, w) = 0', 'accent', 24), txt([1.7, 2.25], 'for every w', 'given', 18), txt([2.2, -2.25], 'cards: q = 1', 'fixed', 15)),
  widget: ({ di, options }) => ({ k: 'choice', options: options.map((j) => formCard(j, di)) }),
  truth: ({ answer }) => answer,
  reveal: ({ di }) => {
    const nn = dir2(DEGEN[di]!.n);
    return [...degenLines(di, 'truth', 2.4), arr(sc2(perp(nn), 1 / len2(perp(DEGEN[di]!.n))), add2(sc2(perp(nn), 1 / len2(perp(DEGEN[di]!.n))), sc2(nn, 1.3)), 'truth', 'n'),
      txt([-2.0, -2.25], `q = ${DEGEN[di]!.t}`, 'truth', 18)];
  },
  hints: ({ di }) => {
    const nn = dir2(DEGEN[di]!.n), ws: V2[] = [unit(0.3), unit(2.0), unit(4.1)].map((u) => sc2(u, 1.6));
    return [
      [under([-1.7, 2.25], 1.2, 0.35)],
      [note([-2.0, -1.35], 'q constant along n')],
      [note([-2.0, -1.85], 'q = 1: straight lines')],
      [arr([0, 0], sc2(nn, 1.3), 'hint', 'n'), ...ws.map((w) => ({ ...arr([0, 0], w, 'hint', undefined, 1.5), dash: true })), note([1.9, -1.35], 'Ψ(n, w) = 0 each')],
    ];
  },
  misconceptions: [
    { test: (p, { options }) => options[p] !== 0 && NONDEG[options[p]!]!.indef, hint: () => [note([0, 1.6], 'indefinite, not blind')] },
    { test: (p, { options }) => options[p] !== 0 && !NONDEG[options[p]!]!.indef, hint: () => [note([0, 1.6], 'closed curve: none ignored')] },
  ],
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
  reveal: ({ v1, v2 }) => {
    const c: V2 = [-4.6, -0.6], d = v1[0] * v2[1] - v1[1] * v2[0];
    const par = (k: number, role: Role, fill: boolean): El2 => ({ k: 'polyline', pts: [c, add2(c, sc2(v1, k)), add2(add2(c, sc2(v1, k)), v2), add2(c, v2)], closed: true, fill, role, width: 2, dash: true });
    const tip = (k: number, role: Role): El2[] => [dot2(add2(c, sc2(v1, k)), role, `s = ${fx(k)}`, 5), dot2([4 + 1.5 * k, 0.5 * d * k], role, undefined, 5)];
    return [seg([1, -d], [7, d], 'truth', 3), txt([5.8, -2.8], 'straight line', 'truth'),
      par(2, 'truth', false), ...tip(2, 'truth'),
      seg(c, add2(c, v2), 'truth', 5), ...tip(0, 'truth'),
      par(-1, 'x', true), ...tip(-1, 'x')];
  },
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
const detCols = (vs: readonly V3[]) => Math.round(det([[vs[0]![0], vs[1]![0], vs[2]![0]], [vs[0]![1], vs[1]![1], vs[2]![1]], [vs[0]![2], vs[1]![2], vs[2]![2]]]));
/** Column order after the swaps (each swap exchanges the places of the two named vectors). */
const swapOrder = (sw: readonly number[]) => {
  const o = [0, 1, 2];
  for (const k of sw) { const [a, b] = SWAPS[k]!, ia = o.indexOf(a), ib = o.indexOf(b); [o[ia], o[ib]] = [o[ib]!, o[ia]!]; }
  return o;
};
/** The right-hand curl from a toward b, and the side it points to (a × b, dashed). */
function curl3(a: V3, b: V3, role: Role, label?: string, r = 0.55): El3[] {
  const u = v3(normalize(a)), w = v3(normalize(add3(b, sc3(u, -dot(b, u))))), th = Math.acos(Math.max(-1, Math.min(1, dot(u, normalize(b)))));
  const pts = Array.from({ length: 17 }, (_, i) => sc3(add3(sc3(u, Math.cos((th * i) / 16)), sc3(w, Math.sin((th * i) / 16))), r));
  return [{ k: 'path3', pts: pts.slice(0, 16), role, width: 3 }, arr3(pts[14]!, pts[16]!, role), { ...arr3(O3, sc3(v3(normalize(cross(a, b))), 1.1), role, label), dash: true }];
}
const swapsVol = defineProbe<{ vs: [V3, V3, V3]; sw: number[] }, number>({
  id: 'linalg.det-multilinear/swaps', concept: 'linalg.det-multilinear', pattern: 'set-value', prompt: 'Signed volume after the swaps?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const vs: [V3, V3, V3] = [[r.int(1, 2), 0, r.int(0, 1)], [r.int(-1, 0), r.int(1, 2), 0], [0, r.int(-1, 1), r.int(1, 2)]];
      const V = detCols(vs);
      if (Math.abs(V) < 1 || Math.abs(V) > 8) continue;
      return { vs, sw: Array.from({ length: r.pick([1, 1, 2]) }, () => r.int(0, 2)) };
    }
  },
  scene: ({ vs, sw }) => {
    const nm = ['v₁', 'v₂', 'v₃'];
    return scene3([{ k: 'floor', size: 4, step: 0.5 }, ...box3(vs[0], vs[1], vs[2], 'fixed'), arr3(O3, vs[0], 'x', 'v₁'), arr3(O3, vs[1], 'y', 'v₂'), arr3(O3, vs[2], 'accent', 'v₃'),
      ...curl3(vs[0], vs[1], 'given', 'v₁ × v₂'),
      t3([-1.6, 1.4, 3.0], `det[v₁ v₂ v₃] = ${fx(detCols(vs))}`), ...sw.map((k, j) => t3([-1.6, 1.4, 2.6 - j * 0.35], `swap ${nm[SWAPS[k]![0]]}, ${nm[SWAPS[k]![1]]}`, 'accent'))], { distance: 7.5, target: [0.6, 0.6, 1] });
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, display: 'slider', start: 0 }),
  truth: ({ vs, sw }) => detCols(vs) * (sw.length % 2 ? -1 : 1),
  reveal: ({ vs, sw }) => {
    const V = detCols(vs), o = swapOrder(sw), nm = ['v₁', 'v₂', 'v₃'];
    return [...curl3(vs[o[0]!]!, vs[o[1]!]!, 'truth', `${nm[o[0]!]} × ${nm[o[1]!]}`, 0.8),
      t3([1.5, -1.2, -0.3], `${fx(V)} × (−1)^${sw.length} = ${fx(V * (sw.length % 2 ? -1 : 1))}`, 'truth')];
  },
  hints: ({ vs, sw }) => {
    const o = swapOrder(sw), nm = ['v₁', 'v₂', 'v₃'];
    return [
      [ring3([0.5, 0.5, 0.5], 0.5)],
      [note3([2.6, 1.6, 3.1], 'same box, reordered')],
      [note3([2.6, 1.6, 2.75], 'each swap: × (−1)')],
      [...curl3(vs[o[0]!]!, vs[o[1]!]!, 'hint', `new: ${nm[o[0]!]} × ${nm[o[1]!]}`, 0.8), note3([2.6, 1.6, 2.4], `${sw.length} swap${sw.length > 1 ? 's' : ''}`)],
    ];
  },
  misconceptions: [{ test: (p, { vs, sw }) => p === -detCols(vs) * (sw.length % 2 ? -1 : 1), hint: ({ sw }) => [note3([0, 0, 2.6], sw.length % 2 ? 'a swap flips' : 'two flips cancel')] }],
});

export const probes = [
  detPanels, twoMirrors, chainDet,
  aatx, reach, zeroX,
  perpPart, projTwice, projKernel,
  squashNull, fromN, nullSketch,
  turnedStretch, simOrder, simPick,
  stretchedTurn, cubePick, expOrder,
  turnShift, originMoves, ratioPoint,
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
  annPlanes, annDim, annSecond,
  formDial, formScale, entryBasis,
  negRegion, degenerate,
  skewArrow, cannotMatch,
  stretchSketch, swapsVol,
];
