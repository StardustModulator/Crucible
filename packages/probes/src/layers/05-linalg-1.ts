// Linear algebra I: matrices as pictures of maps. Columns are arrows, grids warp but stay
// straight, areas scale, some directions never turn. Every number on stage has a picture.
import {
  defineProbe, scene2, scene3, ring, nudge, note, mark, bracket, truthPoint, truthArrow, truthText, truthFrame,
  ring3, nudge3, note3, n, v3, DEG, PI, type El2, type El3, type V2, type V3, type Rng, type Role,
} from '../kit.ts';
import {
  mulV, mul, transpose, inv, det, trace, rank, symEig, svd, pinv, rot2, cross, add, scale, fromCols, identity,
  maxAbsDiff, angleDiff, polar, perp2, cross2, angle2, homog, rotX, rotY, rotZ, type Mat,
} from '@crucible/math';

// ───────────── small helpers ─────────────
type M2 = number[][];
const e = (A: Mat, i: number, j: number) => A[i]![j]!;
const ap = (A: Mat, p: readonly number[]): V2 => [e(A, 0, 0) * p[0]! + e(A, 0, 1) * p[1]!, e(A, 1, 0) * p[0]! + e(A, 1, 1) * p[1]!];
const colv = (A: Mat, j: number): V2 => [e(A, 0, j), e(A, 1, j)];
const rowv = (A: Mat, i: number): V2 => [e(A, i, 0), e(A, i, 1)];
const d2 = (a: readonly number[], b: readonly number[]) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!);
const d2v = d2;   // the distance, for probes whose own variables are called d1, d2
const len = (a: readonly number[]) => Math.hypot(a[0]!, a[1]!);
const sc = (a: readonly number[], s: number): V2 => [a[0]! * s, a[1]! * s];
const plus = (a: readonly number[], b: readonly number[]): V2 => [a[0]! + b[0]!, a[1]! + b[1]!];
const minus = (a: readonly number[], b: readonly number[]): V2 => [a[0]! - b[0]!, a[1]! - b[1]!];
const unit = (a: readonly number[]): V2 => sc(a, 1 / (len(a) || 1));
const ang = (a: readonly number[]) => Math.atan2(a[1]!, a[0]!);
const nz = (a: readonly number[]) => a[0] !== 0 || a[1] !== 0;
const inView = (p: readonly number[], xm = 4.5, ym = 3.4) => Math.abs(p[0]!) <= xm && Math.abs(p[1]!) <= ym;
const randM = (r: Rng, lo: number, hi: number): M2 => [[r.int(lo, hi), r.int(lo, hi)], [r.int(lo, hi), r.int(lo, hi)]];
const I2: M2 = [[1, 0], [0, 1]];
const lerpM = (A: Mat, t: number): M2 => [0, 1].map((i) => [0, 1].map((j) => (1 - t) * e(I2, i, j) + t * e(A, i, j)));
const commutes = (A: Mat, B: Mat) => maxAbsDiff(mul(A, B), mul(B, A)) < 1e-9;
/** Rejection sampling with a guaranteed-valid fallback (keeps generate total and deterministic). */
function until<T>(make: () => T, ok: (t: T) => boolean, fallback: T): T {
  for (let k = 0; k < 400; k++) { const t = make(); if (ok(t)) return t; }
  return fallback;
}
/** Angle difference between two undirected lines. */
const lineDiff = (a: number, b: number) => Math.min(angleDiff(a, b), angleDiff(a, b + PI));
const deg = (d: number) => `${n(d)}°`;
/** c·s as a label: ±1 drop the 1 ("a₁", "−a₂"), other weights in front ("2a₁", "−0.5a₂"). */
const cf = (c: number, s: string) => `${c < 0 ? '−' : ''}${Math.abs(c) === 1 ? '' : n(Math.abs(c))}${s}`;

// ───────────── stage layout: plane on the left, numbers on the right ─────────────
const VIEW = [-5.5, -4, 10.5, 4] as const;
const BOX = [-5.4, -3.95, 5.3, 3.95] as const;
const GRID: El2 = { k: 'grid', step: 1, role: 'fixed' };
const mapScene = (...els: (El2 | false | null | undefined)[]) => scene2(VIEW, GRID, ...els);
const P0: V2 = [6.4, 2.95];                // top-left of the first panel matrix (clear of the stage's legend)
const P1: V2 = [8.8, 2.95];                // top-left of the second panel matrix
const PT = (dy: number): V2 => [8.0, P0[1] - dy];   // a panel text line
const ptext = (dy: number, text: string, role: Role = 'given'): El2 => ({ k: 'text', at: PT(dy), text, role, size: 20 });
const pnote = (dy: number, text: string) => note(PT(dy), text);

// ───────────── matrices drawn in world units (so hints can point at cells) ─────────────
const CW = 0.8, CH = 0.62;
interface MxO { name?: string; w?: number; h?: number; role?: Role; colRoles?: readonly Role[]; cell?: (i: number, j: number) => Role | undefined }
const cellC = (at: V2, i: number, j: number, w = CW, h = CH): V2 => [at[0] + (j + 0.5) * w, at[1] - (i + 0.5) * h];
function mx(M: readonly (readonly (number | string)[])[], at: V2, o: MxO = {}): El2[] {
  const w = o.w ?? CW, h = o.h ?? CH, R = M.length, C = M[0]!.length, role = o.role ?? 'given';
  const [x0, y0] = at, x1 = x0 + C * w, y1 = y0 - R * h, t = 0.13;
  const els: El2[] = [
    { k: 'polyline', pts: [[x0 + t, y0], [x0, y0], [x0, y1], [x0 + t, y1]], role, width: 2 },
    { k: 'polyline', pts: [[x1 - t, y0], [x1, y0], [x1, y1], [x1 - t, y1]], role, width: 2 },
  ];
  M.forEach((row, i) => row.forEach((v, j) => els.push({ k: 'text', at: cellC(at, i, j, w, h), text: typeof v === 'number' ? n(v) : v, role: o.cell?.(i, j) ?? o.colRoles?.[j] ?? role, size: 20 })));
  if (o.name) els.push({ k: 'text', at: [(x0 + x1) / 2, y0 + 0.38], text: o.name, role, size: 18 });
  return els;
}
const rect = (a: V2, b: V2, role: Role = 'hint', fill = false): El2 => ({ k: 'polyline', pts: [a, [b[0], a[1]], b, [a[0], b[1]]], closed: true, role, fill, width: 2 });
const cellBox = (at: V2, i0: number, j0: number, i1: number, j1: number, role: Role = 'hint', w = CW, h = CH): El2 =>
  rect([at[0] + j0 * w + 0.05, at[1] - i0 * h - 0.03], [at[0] + (j1 + 1) * w - 0.05, at[1] - (i1 + 1) * h + 0.03], role);
const colMx = (v: readonly (number | string)[]) => v.map((x) => [x]);

// ───────────── plane pictures ─────────────
function clipSeg(a: V2, b: V2, bx: readonly number[] = BOX): [V2, V2] | null {
  let t0 = 0, t1 = 1;
  const dx = b[0] - a[0], dy = b[1] - a[1];
  const p = [-dx, dx, -dy, dy], q = [a[0] - bx[0]!, bx[2]! - a[0], a[1] - bx[1]!, bx[3]! - a[1]];
  for (let i = 0; i < 4; i++) {
    const pi = p[i]!, qi = q[i]!;
    if (Math.abs(pi) < 1e-12) { if (qi < 0) return null; continue; }
    const t = qi / pi;
    if (pi < 0) { if (t > t1) return null; if (t > t0) t0 = t; } else { if (t < t0) return null; if (t < t1) t1 = t; }
  }
  return [[a[0] + t0 * dx, a[1] + t0 * dy], [a[0] + t1 * dx, a[1] + t1 * dy]];
}
interface SegO { width?: number; dash?: boolean; opacity?: number }
const seg = (a: V2, b: V2, role: Role, o: SegO = {}, bx: readonly number[] = BOX): El2[] => {
  const c = clipSeg(a, b, bx); return c ? [{ k: 'segment', a: c[0], b: c[1], role, ...o }] : [];
};
/** The integer grid after the map A (clipped to the plane area). */
function warp(A: Mat, role: Role = 'given', opacity = 0.3, r = 9): El2[] {
  const out: El2[] = [];
  for (let i = -r; i <= r; i++) out.push(...seg(ap(A, [i, -r]), ap(A, [i, r]), role, { width: 1.2, opacity }), ...seg(ap(A, [-r, i]), ap(A, [r, i]), role, { width: 1.2, opacity }));
  return out;
}
const lineThru = (p: V2, d: readonly number[], role: Role, o: SegO = {}, bx: readonly number[] = BOX) => seg(plus(p, sc(unit(d), -40)), plus(p, sc(unit(d), 40)), role, o, bx);
/** The column arrows of A. The longer one is drawn first, so when the columns point the same way the shorter one (and its label) stays on top. */
const arrowsOf = (A: Mat, labels: readonly [string, string] = ['a₁', 'a₂'], roles: readonly [Role, Role] = ['x', 'y']): El2[] =>
  (len(colv(A, 1)) > len(colv(A, 0)) ? [1, 0] : [0, 1]).flatMap((j): El2[] => { const c = colv(A, j); return len(c) < 1e-9 ? [] : [{ k: 'arrow', from: [0, 0], to: c, role: roles[j]!, width: 3, label: labels[j]! }]; });
const quad = (A: Mat, role: Role, fill = true, dash = false): El2 => ({ k: 'polyline', pts: [[0, 0], colv(A, 0), plus(colv(A, 0), colv(A, 1)), colv(A, 1)], closed: true, fill, role, dash, width: 2 });
const UNIT_SQ: El2 = { k: 'polyline', pts: [[0, 0], [1, 0], [1, 1], [0, 1]], closed: true, fill: true, role: 'fixed' };
/** H3 bracket: a soft disc that holds the answer (not centred on it). */
const zone = (t: V2, r = 1.1): El2 => ({ k: 'circle', c: [t[0] + 0.35 * r, t[1] - 0.25 * r], r, role: 'hint', fill: true });
/** H3 bracket: the quadrant (or axis strip) the arrow tip lives in. */
function signRegion(t: V2): El2 {
  const xs: [number, number] = t[0] === 0 ? [-0.5, 0.5] : t[0] > 0 ? [0, 5] : [-5, 0];
  const ys: [number, number] = t[1] === 0 ? [-0.5, 0.5] : t[1] > 0 ? [0, 3.9] : [-3.9, 0];
  return rect([xs[0], ys[0]], [xs[1], ys[1]], 'hint', true);
}
/** A point beside the line through `d`, offset by `off` on the side away from `away` (for labels that must not sit on an arrow). */
const sideOf = (at: V2, d: readonly number[], away: readonly number[], off: number): V2 => {
  const nn: V2 = unit([-d[1]!, d[0]!]), s = (nn[0] * away[0]! + nn[1] * away[1]!) > 0 ? -1 : 1;
  return plus(at, sc(nn, s * off));
};
const dotP = (at: V2, role: Role, label?: string, size = 7): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const arrow = (from: V2, to: V2, role: Role, label?: string, o: { width?: number; dash?: boolean } = {}): El2 => ({ k: 'arrow', from, to, role, width: o.width ?? 3, ...(o.dash ? { dash: true } : {}), ...(label ? { label } : {}) });

/** An "L" flag with a long x-arm and a short y-arm: no mirror symmetry, so turns and flips are visible. */
const LSH: V2[] = [[0, 0], [1.3, 0], [1.3, 0.35], [0.35, 0.35], [0.35, 0.8], [0, 0.8]];
const lsh = (M: Mat, c: V2, s: number, role: Role, fill = true): El2 => ({ k: 'polyline', pts: LSH.map((p) => plus(c, sc(ap(M, p), s))), closed: true, fill, role, width: 2 });
const axesAt = (c: V2, r: number): El2[] => [{ k: 'segment', a: [c[0] - r, c[1]], b: [c[0] + r, c[1]], role: 'fixed', width: 1 }, { k: 'segment', a: [c[0], c[1] - r], b: [c[0], c[1] + r], role: 'fixed', width: 1 }];

interface Named { name: string; M: M2 }
const MAPS: Named[] = [
  { name: 'turn 90°', M: [[0, -1], [1, 0]] },
  { name: 'turn −90°', M: [[0, 1], [-1, 0]] },
  { name: 'shear', M: [[1, 1], [0, 1]] },
  { name: 'stretch x', M: [[2, 0], [0, 1]] },
  { name: 'stretch y', M: [[1, 0], [0, 2]] },
  { name: 'mirror', M: [[1, 0], [0, -1]] },
];
const mp = (k: number) => MAPS[k]!;
const PTS: V2[] = [[1, 0], [0, 1], [1, 1], [2, 1], [1, 2]];
const WS: V2[] = [[1, 1], [1, -1], [1, 2], [2, 1], [1, 0], [0, 1], [1, -2], [2, -1]];
const US: V2[] = [[1, 1], [1, -1], [1, 2], [2, 1], [1, -2], [2, -1]];
const outer = (u: V2, w: V2): M2 => [[u[0] * w[0], u[0] * w[1]], [u[1] * w[0], u[1] * w[1]]];
/** Why a rank-1 A has a line of outputs: a zero column, or two parallel ones. */
const parNote = (A: Mat) => (!nz(colv(A, 0)) ? 'a₁ is 0' : !nz(colv(A, 1)) ? 'a₂ is 0' : 'columns are parallel');

/** A quadratic surface z = q(x, y) as a wireframe in a fixed oblique view. */
/** The screen point of (x, y, q(x, y)) in the wireframe view: the grid turned 30° and seen from above at a slant,
 *  so neither grid axis runs straight into the screen (heights scaled so the largest on [−1, 1]² is 0.7·s). */
function wireProj(q: (x: number, y: number) => number, c: V2, s: number): (x: number, y: number) => V2 {
  let M = 1e-9;
  for (let a = -1; a <= 1.001; a += 0.25) for (let b = -1; b <= 1.001; b += 0.25) M = Math.max(M, Math.abs(q(a, b)));
  const cg = Math.cos(PI / 6), sg = Math.sin(PI / 6);
  return (x, y) => [c[0] + (x * cg - y * sg) * 0.98 * s, c[1] + ((x * sg + y * cg) * 0.55 + (q(x, y) / M) * 0.7) * s];
}
function wire(q: (x: number, y: number) => number, c: V2, s: number, role: Role): El2[] {
  const P = wireProj(q, c, s);
  const out: El2[] = [];
  for (let k = -3; k <= 3; k++) {
    const u = k / 3;
    const ts = Array.from({ length: 21 }, (_, j) => -1 + j / 10);
    out.push({ k: 'polyline', pts: ts.map((v) => P(u, v)), role, width: 1.6 }, { k: 'polyline', pts: ts.map((v) => P(v, u)), role, width: 1.6 });
  }
  return out;
}
const qOf = (A: Mat) => (x: number, y: number) => e(A, 0, 0) * x * x + 2 * e(A, 0, 1) * x * y + e(A, 1, 1) * y * y;

// ═════════════ linalg.matrices ═════════════
const notSym = (A: Mat) => e(A, 0, 1) !== e(A, 1, 0);
const goodCols = (A: Mat) => nz(colv(A, 0)) && nz(colv(A, 1)) && notSym(A) && d2(colv(A, 0), colv(A, 1)) > 0.5;

const matColumn = defineProbe<{ A: M2; k: number }, V2>({
  id: 'linalg.matrices/column-arrow', concept: 'linalg.matrices', pattern: 'place-vector', prompt: 'Draw the boxed column as an arrow.', difficulty: 1,
  generate: (r) => ({ A: until(() => randM(r, -3, 3), goodCols, [[2, -1], [1, 3]]), k: r.int(0, 1) }),
  scene: ({ A, k }) => mapScene(
    arrow([0, 0], colv(A, 1 - k), k ? 'x' : 'y', `col ${2 - k}`),
    ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }),
    cellBox(P0, 0, k, 1, k, 'accent')),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ A, k }) => colv(A, k),
  reveal: ({ A, k }) => [truthArrow([0, 0], colv(A, k), `col ${k + 1}`)],
  hints: ({ A, k }) => {
    const c = colv(A, k);
    return [
      [cellBox(P0, 0, k, 1, k)],
      [note([P0[0] + 2.4, P0[1] - CH * 0.5], 'x-step'), note([P0[0] + 2.4, P0[1] - CH * 1.5], 'y-step')],
      [signRegion(c)],
      [c[0] !== 0 ? arrow([0, 0], [c[0], 0], 'hint', n(c[0])) : note([0.9, -0.5], 'no x-step')],
    ];
  },
  misconceptions: [
    { test: (p, { A, k }) => d2(p, colv(A, 1 - k)) < 0.3, hint: ({ k }) => [cellBox(P0, 0, k, 1, k), pnote(2.0, 'boxed column only')] },
    { test: (p, { A, k }) => d2(p, rowv(A, k)) < 0.3, hint: () => [pnote(2.0, 'read downward')] },
    { test: (p, { A, k }) => { const c = colv(A, k); return c[0] !== c[1] && d2(p, [c[1], c[0]]) < 0.3; }, hint: () => [pnote(2.0, 'top number = x')] },
  ],
});

const matRead = defineProbe<{ A: M2; i: number; j: number }, number>({
  id: 'linalg.matrices/read-entry', concept: 'linalg.matrices', pattern: 'set-value', prompt: 'Which number belongs at the ?', difficulty: 1,
  generate: (r) => {
    const A = until(() => randM(r, -3, 3), goodCols, [[2, -1], [1, 3]]);
    const cells = ([[0, 0], [0, 1], [1, 0], [1, 1]] as const).filter(([i, j]) => e(A, i, j) !== 0);
    const [i, j] = r.pick(cells);
    return { A, i, j };
  },
  scene: ({ A, i, j }) => mapScene(...arrowsOf(A),
    ...mx(A.map((row, a) => row.map((v, b) => (a === i && b === j ? '?' : v))), P0, { name: 'A', colRoles: ['x', 'y'], cell: (a, b) => (a === i && b === j ? 'accent' : undefined) })),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 1, display: 'slider', start: 0 }),
  truth: ({ A, i, j }) => e(A, i, j),
  reveal: ({ A, i, j }) => {
    const c = colv(A, j), foot: V2 = i === 0 ? [c[0], 0] : [0, c[1]];
    return [truthText(cellC(P0, i, j), n(e(A, i, j))), { k: 'segment', a: [0, 0], b: foot, role: 'truth', width: 5 }, { k: 'segment', a: c, b: foot, role: 'truth', dash: true }];
  },
  hints: ({ A, i, j }) => {
    const c = colv(A, j), foot: V2 = i === 0 ? [c[0], 0] : [0, c[1]], v = e(A, i, j);
    return [
      [ring(c, 0.4)],
      [note([P0[0] + 2.5, P0[1] - CH * (i + 0.5)], i === 0 ? 'top = x' : 'bottom = y')],
      [i === 0 ? rect([v > 0 ? 0 : -5, -3.9], [v > 0 ? 5 : 0, 3.9], 'hint', true) : rect([-5, v > 0 ? 0 : -3.9], [5, v > 0 ? 3.9 : 0], 'hint', true)],
      [{ k: 'segment', a: c, b: foot, role: 'hint', dash: true, width: 2 }, { k: 'segment', a: [0, 0], b: foot, role: 'hint', width: 4 }],
    ];
  },
  misconceptions: [
    { test: (p, { A, i, j }) => p === e(A, 1 - i, j) && p !== e(A, i, j), hint: () => [pnote(2.0, 'top x, bottom y')] },
    { test: (p, { A, i, j }) => p === -e(A, i, j), hint: () => [pnote(2.0, 'check the sign')] },
  ],
});

// ═════════════ linalg.matrix-vector ═════════════
const W12 = [-2, -1, 1, 2];
const mvMix = defineProbe<{ A: M2; v: V2 }, V2>({
  id: 'linalg.matrix-vector/mix-columns', concept: 'linalg.matrix-vector', pattern: 'place-point', prompt: 'Where does Av land?', difficulty: 2,
  generate: (r) => until(() => ({ A: randM(r, -2, 2), v: [r.pick(W12), r.pick(W12)] as V2 }),
    ({ A, v }) => Math.abs(det(A)) > 0.5 && inView(ap(A, v)) && v[0] !== v[1] && d2(ap(A, v), ap(transpose(A), v)) > 0.5 && d2(ap(A, v), v) > 0.5 && d2(ap(A, v), [-4.5, 3.4]) > 1,
    { A: [[1, -1], [1, 1]], v: [2, 1] }),
  scene: ({ A, v }) => mapScene(...arrowsOf(A), ...mx(colMx(v), P0, { name: 'v', cell: (i) => (i ? 'y' : 'x') }), ptext(2.1, 'Av = ?')),
  widget: () => ({ k: 'point', start: [-4.5, 3.4], snap: 0.5 }),
  truth: ({ A, v }) => ap(A, v),
  reveal: ({ A, v }) => { const s = sc(colv(A, 0), v[0]); return [arrow([0, 0], s, 'truth'), arrow(s, ap(A, v), 'truth'), truthPoint(ap(A, v), 'Av')]; },
  hints: ({ A, v }) => [
    [ring(colv(A, 0), 0.4), ring(cellC(P0, 0, 0), 0.35)],
    [nudge([0, 0], sc(colv(A, 0), v[0] * 0.55)), note(sideOf(sc(colv(A, 0), v[0] * 0.3), colv(A, 0), colv(A, 1), 0.45), `${n(v[0])}·a₁`)],
    [zone(ap(A, v))],
    [arrow([0, 0], sc(colv(A, 0), v[0]), 'hint', `${n(v[0])}a₁`)],
  ],
  misconceptions: [
    { test: (p, { A, v }) => d2(p, ap(A, [v[1], v[0]])) < 0.3, hint: () => [pnote(2.8, 'v₁ goes with a₁')] },
    { test: (p, { A, v }) => d2(p, ap(transpose(A), v)) < 0.3, hint: () => [pnote(2.8, 'mix columns, not rows')] },
    { test: (p, { v }) => d2(p, v) < 0.3, hint: () => [pnote(2.8, 'A moves v')] },
  ],
});

const mvNumbers = defineProbe<{ A: M2; v: V2 }, V2>({
  id: 'linalg.matrix-vector/from-numbers', concept: 'linalg.matrix-vector', pattern: 'place-vector', prompt: 'Draw A times v.', difficulty: 2,
  generate: (r) => until(() => ({ A: randM(r, -2, 2), v: [r.int(-2, 2), r.int(-2, 2)] as V2 }),
    ({ A, v }) => nz(v) && nz(ap(A, v)) && inView(ap(A, v)) && d2(ap(A, v), v) > 0.5 && d2(ap(A, v), ap(transpose(A), v)) > 0.5 && d2(ap(A, v), [1, 0.5]) > 0.3,
    { A: [[2, 1], [-1, 1]], v: [1, 2] }),
  scene: ({ A, v }) => mapScene(arrow([0, 0], v, 'fixed', 'v', { width: 2.5 }),
    ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ...mx(colMx(v), P1, { name: 'v', cell: (i) => (i ? 'y' : 'x') }), ptext(2.1, 'Av = ?')),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ A, v }) => ap(A, v),
  reveal: ({ A, v }) => {
    const s1 = sc(colv(A, 0), v[0]), t = ap(A, v), s2 = minus(t, s1);
    // leg labels sit beside the middle of each leg, on the side away from the answer arrow
    return [...(v[0] !== 0 ? [arrow([0, 0], s1, 'truth', undefined, { width: 2, dash: true }), truthText(sideOf(sc(s1, 0.5), s1, t, 0.45), `${n(v[0])}·col 1`, 15)] : []),
      ...(v[1] !== 0 ? [arrow(s1, t, 'truth', undefined, { width: 2, dash: true }), truthText(sideOf(plus(s1, sc(s2, 0.5)), s2, minus([0, 0], s1), 0.45), `${n(v[1])}·col 2`, 15)] : []),
      truthArrow([0, 0], t, 'Av'), truthPoint(t)];
  },
  hints: ({ A, v }) => [
    [cellBox(P0, 0, 0, 1, 0), ring(cellC(P1, 0, 0), 0.35)],
    [pnote(2.8, 'v₁·col 1 + v₂·col 2')],
    [zone(ap(A, v))],
    [arrow([0, 0], sc(colv(A, 0), v[0]), 'hint', `${n(v[0])}·col 1`), ...(v[0] === 0 ? [pnote(3.4, 'v₁ = 0')] : [])],
  ],
  misconceptions: [
    { test: (p, { A, v }) => d2(p, ap(transpose(A), v)) < 0.3, hint: () => [pnote(3.4, 'columns, not rows')] },
    { test: (p, { v }) => d2(p, v) < 0.3, hint: () => [pnote(3.4, 'A moves v')] },
    { test: (p, { A, v }) => (v[0] < 0 || v[1] < 0) && d2(ap(A, v), ap(A, [Math.abs(v[0]), Math.abs(v[1])])) > 0.3 && d2(p, ap(A, [Math.abs(v[0]), Math.abs(v[1])])) < 0.3, hint: () => [pnote(3.4, 'negative weight flips')] },
    { test: (p, { A, v }) => d2(ap(A, v), ap(A, [v[0], -v[1]])) > 0.3 && d2(p, ap(A, [v[0], -v[1]])) < 0.3, hint: () => [pnote(3.4, 'check v₂’s sign')] },
  ],
});

// ═════════════ linalg.linear-maps ═════════════
const lmCorner = defineProbe<{ A: M2 }, V2>({
  id: 'linalg.linear-maps/square-corner', concept: 'linalg.linear-maps', pattern: 'place-point', prompt: 'Where does the corner (1, 1) go?', difficulty: 2,
  cause: 1.2,
  generate: (r) => ({ A: until(() => randM(r, -2, 2), (A) => Math.abs(det(A)) > 0.5 && nz(colv(A, 0)) && nz(colv(A, 1)) && inView(ap(A, [1, 1])) && d2(ap(A, [1, 1]), [1, 1]) > 0.5 && nz(ap(A, [1, 1])), [[2, -1], [1, 1]]) }),
  scene: ({ A }, t) => { const At = lerpM(A, t); return mapScene(UNIT_SQ,
    arrow([0, 0], colv(At, 0), 'x', 'Ae₁'), arrow([0, 0], colv(At, 1), 'y', 'Ae₂'),
    dotP([1, 1], 'accent', '(1, 1)'), ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] })); },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ A }) => ap(A, [1, 1]),
  reveal: ({ A }) => [quad(A, 'truth', false), truthPoint(ap(A, [1, 1]), 'A(1, 1)')],
  hints: ({ A }) => [
    [ring([1, 1], 0.4), note([1.8, 1.5], '= e₁ + e₂')],
    [nudge(colv(A, 0), plus(colv(A, 0), sc(colv(A, 1), 0.6)), 'add Ae₂')],
    [zone(ap(A, [1, 1]))],
    [arrow(colv(A, 0), ap(A, [1, 1]), 'hint', undefined, { dash: true })],
  ],
  misconceptions: [
    { test: (p) => d2(p, [1, 1]) < 0.3, hint: () => [pnote(2.0, 'the corner moves')] },
    { test: (p, { A }) => d2(p, colv(A, 0)) < 0.3 || d2(p, colv(A, 1)) < 0.3, hint: () => [pnote(2.0, 'add both arrows')] },
  ],
});

type WK = 'lin' | 'bend' | 'uneven' | 'kink' | 'shift';
const WARP_A: M2[] = [[[1, 0.5], [0, 1]], [[1, 0], [0.5, 1]], [[0.9, -0.3], [0.3, 0.9]], [[1.1, 0.4], [-0.2, 0.9]], [[0.8, 0.2], [0.3, 1.1]]];
const warpF = (kind: WK, A: Mat) => (p: V2): V2 => {
  const q: V2 = kind === 'bend' ? [p[0], p[1] + 0.13 * p[0] * p[0]] : kind === 'uneven' ? [0.05 * p[0] ** 3 + 0.55 * p[0], p[1]] : kind === 'kink' ? [p[0], p[1] + (p[0] < 0 ? -0.6 * p[0] : 0)] : p;
  // 'shift': straight and evenly spaced, but the whole grid slides, so the origin moves
  return kind === 'shift' ? plus(ap(A, q), [0.8, 0.5]) : ap(A, q);
};
const warpLines = (F: (p: V2) => V2, role: Role, r = 3, width = 1.6): El2[] =>
  Array.from({ length: 2 * r + 1 }, (_, k) => k - r).flatMap((i): El2[] => [
    { k: 'polyline', pts: Array.from({ length: 25 }, (_, j) => F([i, -r + (2 * r * j) / 24])), role, width },
    { k: 'polyline', pts: Array.from({ length: 25 }, (_, j) => F([-r + (2 * r * j) / 24, i])), role, width },
  ]);
const lmWhich = defineProbe<{ A: M2; order: WK[] }, number>({
  id: 'linalg.linear-maps/which-warp', concept: 'linalg.linear-maps', pattern: 'pick-picture', prompt: 'Which warp could a matrix make?', difficulty: 1,
  generate: (r) => ({ A: r.pick(WARP_A), order: r.shuffle<WK>(['lin', ...r.shuffle<WK>(['bend', 'uneven', 'kink', 'shift']).slice(0, 3)]) }),
  scene: () => scene2([-6, -3.6, 6, 3.6], GRID,
    ...warpLines((p) => p, 'given', 3, 1.4), dotP([0, 0], 'accent'), { k: 'text', at: [0, 3.3], text: 'before', size: 18 }),
  // every card keeps a silver cross at the true origin, so a grid that slid away shows it
  widget: ({ A, order }) => ({ k: 'choice', options: order.map((kd) => scene2([-3.8, -3.8, 3.8, 3.8], ...warpLines(warpF(kd, A), 'given'), ...axesAt([0, 0], 0.6), dotP(warpF(kd, A)([0, 0]), 'accent', undefined, 5))) }),
  truth: ({ order }) => order.indexOf('lin'),
  reveal: ({ A }) => [...warpLines((p) => ap(A, p), 'truth', 3, 2), truthPoint([0, 0], '0 stays'), truthText([0, -3.3], 'straight, even')],
  hints: () => [
    [ring([0, 0], 0.5), note([-4.6, 2.6], 'origin stays put')],
    [note([-4.6, 1.8], 'lines stay straight')],
    [note([-4.6, 1.0], 'equal spacing too')],
    [...warpLines((p) => ap([[1, 0.6], [0, 1]], p), 'hint', 3, 1.4), note([4.6, 2.6], 'like this')],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'bend', hint: () => [note([-4.6, -2.6], 'no curving')] },
    { test: (p, { order }) => order[p] === 'uneven', hint: () => [note([-4.6, -2.6], 'gaps must match')] },
    { test: (p, { order }) => order[p] === 'kink', hint: () => [note([-4.6, -2.6], 'no bends')] },
    { test: (p, { order }) => order[p] === 'shift', hint: () => [ring([0, 0], 0.5), note([-4.6, -2.6], 'origin must stay')] },
  ],
});

// A(c₁u + c₂v) from the pictures of Au and Av alone: no matrix on stage
const MIXES: [number, number][] = [[2, -1], [1, 1], [-1, 1], [1, -1], [2, 1], [1, 2], [-1, -1], [1, -2], [-2, 1]];
const coef = (c: number, s: string, first: boolean) => `${c < 0 ? '−' : first ? '' : '+'}${Math.abs(c) === 1 ? '' : Math.abs(c)}${s}`;
const mixStr = ([c1, c2]: readonly [number, number], u: string, v: string) => `${coef(c1, u, true)} ${coef(c2, v, false)}`.replace(/ ([+−])/, ' $1 ');
const lmImages = defineProbe<{ u: V2; v: V2; A: M2; c: [number, number] }, V2>({
  id: 'linalg.linear-maps/from-images', concept: 'linalg.linear-maps', pattern: 'place-point', prompt: 'Where does A send this mix?', difficulty: 2,
  generate: (r) => until(() => ({ u: [r.int(-2, 2), r.int(-1, 2)] as V2, v: [r.int(-2, 2), r.int(-1, 2)] as V2, A: randM(r, -2, 2), c: r.pick(MIXES) }), ({ u, v, A, c }) => {
    const Au = ap(A, u), Av = ap(A, v), t = plus(sc(Au, c[0]), sc(Av, c[1])), raw = plus(sc(u, c[0]), sc(v, c[1]));
    return Math.abs(cross2(u, v)) >= 1 && Math.abs(det(A)) > 0.5 && nz(Au) && nz(Av) && d2(Au, Av) > 1 && [u, v, Au, Av, t, sc(Au, c[0])].every((x) => inView(x, 4.5, 3.3))
      && inView(t, 4, 2.5) && d2(t, raw) > 0.8 && d2(t, plus(Au, Av)) > 0.8 && d2(t, [-4.5, 3.4]) > 1 && d2(Au, u) > 0.5 && d2(Av, v) > 0.5 && d2(Au, v) > 0.5 && d2(Av, u) > 0.5 && nz(t);
  }, { u: [1, 0], v: [0, 1], A: [[1, 1], [-1, 1]], c: [2, 1] }),
  scene: ({ u, v, A, c }) => mapScene(arrow([0, 0], u, 'fixed', 'u', { width: 2, dash: true }), arrow([0, 0], v, 'fixed', 'v', { width: 2, dash: true }),
    arrow([0, 0], ap(A, u), 'x', 'Au'), arrow([0, 0], ap(A, v), 'y', 'Av'),
    ptext(0.6, 'A unknown', 'fixed'), ptext(1.4, `A(${mixStr(c, 'u', 'v')})`, 'accent'), ptext(2.1, '= ?', 'accent')),
  widget: () => ({ k: 'point', start: [-4.5, 3.4], snap: 0.5 }),
  truth: ({ u, v, A, c }) => plus(sc(ap(A, u), c[0]), sc(ap(A, v), c[1])),
  reveal: ({ u, v, A, c }) => { const s = sc(ap(A, u), c[0]), t = plus(s, sc(ap(A, v), c[1])); return [arrow([0, 0], s, 'truth', `${c[0] === 1 ? '' : c[0] === -1 ? '−' : n(c[0])}Au`), arrow(s, t, 'truth'), truthPoint(t, 'image')]; },
  hints: ({ u, v, A, c }) => {
    const s = sc(ap(A, u), c[0]);
    return [
      [ring(ap(A, u), 0.4), ring(ap(A, v), 0.4)],
      [pnote(2.8, `= ${mixStr(c, 'Au', 'Av')}`)],
      [zone(plus(s, sc(ap(A, v), c[1])))],
      [arrow([0, 0], s, 'hint', `${c[0] === 1 ? '' : c[0] === -1 ? '−' : n(c[0])}Au`), arrow(s, plus(s, sc(ap(A, v), c[1])), 'hint', coef(c[1], 'Av', false), { dash: true })],
    ];
  },
  misconceptions: [
    { test: (p, { u, v, c }) => d2(p, plus(sc(u, c[0]), sc(v, c[1]))) < 0.3, hint: () => [pnote(3.5, 'A acts on the mix')] },
    { test: (p, { u, v, A, c }) => (c[0] !== 1 || c[1] !== 1) && d2(p, plus(ap(A, u), ap(A, v))) < 0.3, hint: () => [pnote(3.5, 'scale Au and Av too')] },
    { test: (p, { u, v, A, c }) => d2(p, plus(sc(ap(A, u), c[0]), sc(v, c[1]))) < 0.3 || d2(p, plus(sc(u, c[0]), sc(ap(A, v), c[1]))) < 0.3, hint: () => [pnote(3.5, 'map both arrows')] },
  ],
});

// ═════════════ linalg.matrix-multiply ═════════════
const twoMaps = (r: Rng) => { const ks = r.shuffle([0, 1, 2, 3, 4, 5]); return { a: ks[0]!, b: ks[1]! }; };
const mmPoint = defineProbe<{ a: number; b: number; p: V2 }, V2>({
  id: 'linalg.matrix-multiply/two-steps', concept: 'linalg.matrix-multiply', pattern: 'place-point', prompt: 'Where does ABp land?', difficulty: 2,
  generate: (r) => until(() => ({ ...twoMaps(r), p: r.pick(PTS) }), ({ a, b, p }) => {
    const A = mp(a).M, B = mp(b).M, ab = ap(mul(A, B), p), ba = ap(mul(B, A), p);
    return d2(ab, ba) > 0.5 && inView(ab) && inView(ap(B, p)) && d2(ab, p) > 0.3
      && d2(ab, ap(B, p)) > 0.5 && d2(ab, ap(A, p)) > 0.5 && d2(ap(B, p), p) > 0.3;
  }, { a: 0, b: 2, p: [1, 1] }),
  scene: ({ a, b, p }) => mapScene(UNIT_SQ, dotP(p, 'accent', 'p'),
    ...mx(mp(a).M, P0, { name: 'A' }), ...mx(mp(b).M, P1, { name: 'B' }),
    { k: 'text', at: [P0[0] + 0.8, P0[1] - 1.7], text: mp(a).name, size: 16 }, { k: 'text', at: [P1[0] + 0.8, P1[1] - 1.7], text: mp(b).name, size: 16 },
    ptext(2.6, 'AB p = ?')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ a, b, p }) => ap(mul(mp(a).M, mp(b).M), p),
  reveal: ({ a, b, p }) => { const Bp = ap(mp(b).M, p), ABp = ap(mp(a).M, Bp); return [arrow(p, Bp, 'truth', undefined, { dash: true }), arrow(Bp, ABp, 'truth'), truthPoint(ABp, 'ABp')]; },
  hints: ({ a, b, p }) => [
    [cellBox(P1, 0, 0, 1, 1), note([P1[0] + 0.8, P1[1] - 2.2], 'B acts first')],
    [note([P0[0] + 0.8, P0[1] - 2.2], 'then A')],
    [zone(ap(mul(mp(a).M, mp(b).M), p))],
    [mark(ap(mp(b).M, p), 'Bp'), quad(mp(b).M, 'hint', false, true)],
  ],
  misconceptions: [
    { test: (q, { a, b, p }) => d2(q, ap(mul(mp(b).M, mp(a).M), p)) < 0.3, hint: () => [pnote(3.4, 'B first, then A')] },
    { test: (q, { a, b, p }) => d2(q, ap(mp(a).M, p)) < 0.3 || d2(q, ap(mp(b).M, p)) < 0.3, hint: () => [pnote(3.4, 'apply both maps')] },
  ],
});

type Prod = 'AB' | 'BA' | 'A' | 'B';
const prodM = (kd: Prod, A: Mat, B: Mat): M2 => (kd === 'AB' ? mul(A, B) : kd === 'BA' ? mul(B, A) : kd === 'A' ? A.map((r) => [...r]) : B.map((r) => [...r]));
const mmPick = defineProbe<{ a: number; b: number; order: Prod[] }, number>({
  id: 'linalg.matrix-multiply/pick-product', concept: 'linalg.matrix-multiply', pattern: 'pick-picture', prompt: 'Which picture shows AB?', difficulty: 2,
  generate: (r) => {
    const { a, b } = until(() => twoMaps(r), ({ a, b }) => {
      const A = mp(a).M, B = mp(b).M, ms = [mul(A, B), mul(B, A), A, B];
      const shape = (X: Mat) => LSH.map((q) => ap(X, q));
      const same = (X: Mat, Y: Mat) => { const sx = shape(X), sy = shape(Y); return sx.every((q) => sy.some((w) => d2(q, w) < 1e-9)); };
      return ms.every((X, i) => ms.every((Y, j) => i === j || (maxAbsDiff(X, Y) > 1e-9 && !same(X, Y))));
    }, { a: 0, b: 2 });
    return { a, b, order: r.shuffle<Prod>(['AB', 'BA', 'A', 'B']) };
  },
  scene: ({ a, b }) => scene2([-7.5, -3.2, 7.5, 3.2],
    ...axesAt([-5, -0.3], 1.8), lsh(I2, [-5, -0.3], 0.9, 'fixed'), { k: 'text', at: [-5, 2.5], text: 'start', size: 18 },
    ...axesAt([0, -0.3], 1.8), lsh(mp(b).M, [0, -0.3], 0.9, 'given'), { k: 'text', at: [0, 2.5], text: `B: ${mp(b).name}`, size: 18 },
    ...axesAt([5, -0.3], 1.8), lsh(mp(a).M, [5, -0.3], 0.9, 'given'), { k: 'text', at: [5, 2.5], text: `A: ${mp(a).name}`, size: 18 }),
  widget: ({ a, b, order }) => ({ k: 'choice', options: order.map((kd) => scene2([-3, -3, 3, 3], ...axesAt([0, 0], 2.7), lsh(prodM(kd, mp(a).M, mp(b).M), [0, 0], 0.9, 'given'))) }),
  truth: ({ order }) => order.indexOf('AB'),
  reveal: ({ a, b }) => [lsh(mul(mp(a).M, mp(b).M), [-5, -0.3], 0.9, 'truth', false), truthText([-5, -2.8], 'AB')],
  hints: ({ a, b }) => [
    [ring([0, -0.1], 2.2), note([0, -2.55], 'B acts first')],
    [nudge([2.0, -0.3], [3.0, -0.3], 'then A')],
    [note([5, -2.8], 'not BA')],
    [arrow([-5, -0.3], plus([-5, -0.3], sc(colv(mul(mp(a).M, mp(b).M), 0), 1.17)), 'hint', 'AB e₁')],
  ],
  misconceptions: [{ test: (p, { order }) => order[p] === 'BA', hint: () => [note([0, -3.05], 'that is BA')] }],
});

// Column j of AB is A times column j of B: mix A's columns with B's column as the weights
const fmtP = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
const mmColumn = defineProbe<{ A: M2; B: M2; j: number }, V2>({
  id: 'linalg.matrix-multiply/product-column', concept: 'linalg.matrix-multiply', pattern: 'place-vector', prompt: 'Draw the boxed column of the product.', difficulty: 2,
  generate: (r) => until(() => ({ A: randM(r, -2, 2), B: randM(r, -2, 2), j: r.int(0, 1) }), ({ A, B, j }) => {
    const b = colv(B, j), t = ap(A, b);
    return Math.abs(det(A)) > 0.5 && nz(colv(A, 0)) && nz(colv(A, 1)) && b[0] !== 0 && b[1] !== 0 && nz(t) && inView(t) && inView(sc(colv(A, 0), b[0]))
      && d2(t, b) > 0.5 && d2(t, ap(B, colv(A, j))) > 0.5 && d2(t, ap(transpose(A), b)) > 0.5 && d2(t, colv(A, j)) > 0.5 && d2(t, [-3, -3]) > 1;
  }, { A: [[1, -1], [1, 1]], B: [[2, 1], [1, -1]], j: 0 }),
  scene: ({ A, B, j }) => mapScene(...arrowsOf(A),
    ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ...mx(B, P1, { name: 'B', cell: (_i, b) => (b === j ? 'accent' : 'fixed') }), cellBox(P1, 0, j, 1, j, 'accent'),
    ptext(2.1, `AB col ${j + 1} = ?`)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [-3, -3], snap: 0.5 }),
  truth: ({ A, B, j }) => ap(A, colv(B, j)),
  reveal: ({ A, B, j }) => {
    const b = colv(B, j), s = sc(colv(A, 0), b[0]), t = ap(A, b);
    return [arrow([0, 0], s, 'truth', cf(b[0], 'a₁'), { width: 2, dash: true }), arrow(s, t, 'truth', cf(b[1], 'a₂'), { width: 2, dash: true }), truthArrow([0, 0], t, `AB col ${j + 1}`)];
  },
  hints: ({ A, B, j }) => {
    const b = colv(B, j);
    return [
      [cellBox(P1, 0, j, 1, j)],
      [pnote(2.8, `= A · (B col ${j + 1})`)],
      [zone(ap(A, b))],
      [arrow([0, 0], sc(colv(A, 0), b[0]), 'hint', cf(b[0], 'a₁')), pnote(3.5, `${fmtP(b[0])}a₁ + ${fmtP(b[1])}a₂`)],
    ];
  },
  misconceptions: [
    { test: (p, { A, B, j }) => d2(p, ap(B, colv(A, j))) < 0.3, hint: () => [pnote(4.2, 'A acts on B’s column')] },
    { test: (p, { B, j }) => d2(p, colv(B, j)) < 0.3, hint: () => [pnote(4.2, 'A still acts')] },
    { test: (p, { A, B, j }) => d2(p, ap(transpose(A), colv(B, j))) < 0.3, hint: () => [pnote(4.2, 'mix columns, not rows')] },
    { test: (p, { A, j }) => d2(p, colv(A, j)) < 0.3, hint: () => [pnote(4.2, 'weights from B’s column')] },
  ],
});

// Entry (i, j) of AB: row i of A against column j of B
const mmEntry = defineProbe<{ A: M2; B: M2; i: number; j: number }, number>({
  id: 'linalg.matrix-multiply/product-entry', concept: 'linalg.matrix-multiply', pattern: 'set-value', prompt: 'Which number belongs at the ?', difficulty: 2,
  generate: (r) => until(() => ({ A: randM(r, -2, 2), B: randM(r, -2, 2), i: r.int(0, 1), j: r.int(0, 1) }), ({ A, B, i, j }) => {
    const v = e(mul(A, B), i, j);
    return v !== 0 && v !== e(mul(B, A), i, j) && v !== e(A, i, j) * e(B, i, j) && v !== e(mul(A, B), j, i) && e(A, i, 0) * e(B, 0, j) !== 0 && e(A, i, 1) * e(B, 1, j) !== 0;
  }, { A: [[2, -1], [1, 1]], B: [[1, 2], [3, -1]], i: 0, j: 1 }),
  scene: ({ A, B, i, j }) => scene2([-7, -2.6, 7, 2.6],
    ...mx(A, [-6.2, 1.0], { name: 'A' }), ...mx(B, [-3.4, 1.0], { name: 'B' }), { k: 'text', at: [-0.4, 0.38], text: '=', size: 24 },
    ...mx([0, 1].map((a) => [0, 1].map((b) => (a === i && b === j ? '?' : '·'))), [0.6, 1.0], { name: 'AB', cell: (a, b) => (a === i && b === j ? 'accent' : 'fixed') })),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, display: 'slider', start: 0 }),
  truth: ({ A, B, i, j }) => e(mul(A, B), i, j),
  reveal: ({ A, B, i, j }) => [truthText(cellC([0.6, 1.0], i, j), n(e(mul(A, B), i, j))),
    truthText([4.6, 0.38], `${fmtP(e(A, i, 0))}·${fmtP(e(B, 0, j))} + ${fmtP(e(A, i, 1))}·${fmtP(e(B, 1, j))}`, 18),
    cellBox([-6.2, 1.0], i, 0, i, 1, 'truth'), cellBox([-3.4, 1.0], 0, j, 1, j, 'truth')],
  hints: ({ A, B, i, j }) => [
    [{ k: 'circle', c: cellC([0.6, 1.0], i, j), r: 0.4, role: 'hint' }, note([4.6, 1.5], `row ${i + 1}, col ${j + 1}`)],
    [cellBox([-6.2, 1.0], i, 0, i, 1), note([-5.4, -0.9], `row ${i + 1} of A`)],
    [cellBox([-3.4, 1.0], 0, j, 1, j), note([-2.6, -1.6], `col ${j + 1} of B`)],
    [note([4.6, -0.7], `${fmtP(e(A, i, 0))}·${fmtP(e(B, 0, j))} + …`)],
  ],
  misconceptions: [
    { test: (p, { A, B, i, j }) => p === e(mul(B, A), i, j), hint: () => [note([4.6, -1.6], 'row of A first')] },
    { test: (p, { A, B, i, j }) => p === e(A, i, j) * e(B, i, j), hint: () => [note([4.6, -1.6], 'row times column')] },
    { test: (p, { A, B, i, j }) => p === e(mul(A, B), j, i), hint: ({ i, j }) => [note([4.6, -1.6], `row ${i + 1}, not ${j + 1}`)] },
  ],
});

// ═════════════ linalg.non-commuting ═════════════
const SH: Named[] = [
  { name: 'shear', M: [[1, 1], [0, 1]] }, { name: 'shear', M: [[1, -1], [0, 1]] },
  { name: 'stretch x', M: [[2, 0], [0, 1]] }, { name: 'stretch y', M: [[1, 0], [0, 2]] },
];
const TU: Named[] = [{ name: 'turn', M: [[0, -1], [1, 0]] }, { name: 'turn', M: [[0, 1], [-1, 0]] }];
const ncSquare = defineProbe<{ s: number; t: number; p: V2 }, V2>({
  id: 'linalg.non-commuting/swap-order', concept: 'linalg.non-commuting', pattern: 'place-point', prompt: 'Swap the order: where does p go?', difficulty: 2,
  generate: (r) => until(() => ({ s: r.int(0, 3), t: r.int(0, 1), p: r.pick<V2>([[1, 1], [1, 0], [0, 1], [2, 1], [1, 2]]) }), ({ s, t, p }) => {
    const S = SH[s]!.M, T = TU[t]!.M, a = ap(mul(T, S), p), b = ap(mul(S, T), p);
    return d2(a, b) > 0.5 && inView(a) && inView(b) && d2(b, p) > 0.3 && d2(b, ap(T, p)) > 0.5 && d2(a, ap(T, p)) > 0.5;
  }, { s: 0, t: 0, p: [1, 1] }),
  scene: ({ s, t, p }) => {
    const S = SH[s]!.M, T = TU[t]!.M, TS = mul(T, S);
    return mapScene(UNIT_SQ, quad(TS, 'given', true, true), dotP(p, 'accent', 'p'), dotP(ap(TS, p), 'given', `${SH[s]!.name} → turn`),
      ...mx(S, P0, { name: SH[s]!.name }), ...mx(T, P1, { name: t ? 'turn −90°' : 'turn 90°' }),
      ptext(2.1, `${SH[s]!.name} → turn`), ptext(2.8, `turn → ${SH[s]!.name} ?`, 'accent'));
  },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ s, t, p }) => ap(mul(SH[s]!.M, TU[t]!.M), p),
  reveal: ({ s, t, p }) => [quad(mul(SH[s]!.M, TU[t]!.M), 'truth', false), truthPoint(ap(mul(SH[s]!.M, TU[t]!.M), p), `turn → ${SH[s]!.name}`)],
  hints: ({ s, t, p }) => {
    const a0 = ang(p), turn = t ? -PI / 2 : PI / 2;
    return [
      [ring(p, 0.4)],
      [{ k: 'arc', c: [0, 0], r: len(p), a0, a1: a0 + turn * 0.6, role: 'hint', label: 'turn first' }],
      [zone(ap(mul(SH[s]!.M, TU[t]!.M), p))],
      [mark(ap(TU[t]!.M, p), 'after turn')],
    ];
  },
  misconceptions: [
    { test: (q, { s, t, p }) => d2(q, ap(mul(TU[t]!.M, SH[s]!.M), p)) < 0.3, hint: () => [pnote(3.5, 'the order changed')] },
    { test: (q, { p }) => d2(q, p) < 0.3, hint: () => [pnote(3.5, 'both maps act')] },
  ],
});

const ncArrow = defineProbe<{ a: number; b: number; u: V2 }, V2>({
  id: 'linalg.non-commuting/other-order', concept: 'linalg.non-commuting', pattern: 'place-vector', prompt: 'Draw u after Q, then P.', difficulty: 2,
  // 1 seed in 5 uses a pair that happens to commute (both diagonal): order usually matters, not always
  generate: (r) => { const same = r.int(0, 4) === 0; return until(() => ({ ...twoMaps(r), u: r.pick(PTS) }), ({ a, b, u }) => {
    const P = mp(a).M, Q = mp(b).M, qp = ap(mul(Q, P), u), pq = ap(mul(P, Q), u);
    return (same ? commutes(P, Q) : d2(qp, pq) > 0.5) && inView(qp) && inView(pq) && inView(ap(Q, u)) && d2(pq, u) > 0.3 && d2(pq, plus(u, [1, 0.5])) > 0.3
      && d2(pq, ap(Q, u)) > 0.5 && d2(pq, ap(P, u)) > 0.5 && d2(ap(Q, u), u) > 0.3;
  }, same ? { a: 5, b: 3, u: [1, 1] } : { a: 5, b: 0, u: [1, 0] }); },
  scene: ({ a, b, u }) => mapScene(arrow([0, 0], u, 'fixed', 'u', { width: 2.5 }), arrow([0, 0], ap(mul(mp(b).M, mp(a).M), u), 'given', 'P, then Q', { dash: true }),
    ...mx(mp(a).M, P0, { name: 'P' }), ...mx(mp(b).M, P1, { name: 'Q' }),
    { k: 'text', at: [P0[0] + 0.8, P0[1] - 1.7], text: mp(a).name, size: 16 }, { k: 'text', at: [P1[0] + 0.8, P1[1] - 1.7], text: mp(b).name, size: 16 },
    ptext(2.6, 'Q, then P ?', 'accent')),
  widget: ({ a, b, u }) => ({ k: 'vector', from: [0, 0], start: d2(ap(mul(mp(a).M, mp(b).M), u), [-1.5, -1.5]) > 0.5 ? [-1.5, -1.5] : [1.5, -1.5], snap: 0.5 }),
  truth: ({ a, b, u }) => ap(mul(mp(a).M, mp(b).M), u),
  reveal: ({ a, b, u }) => [arrow([0, 0], ap(mp(b).M, u), 'truth', 'Qu', { width: 2, dash: true }), arrow(ap(mp(b).M, u), ap(mul(mp(a).M, mp(b).M), u), 'truth', undefined, { width: 2, dash: true }),
    truthArrow([0, 0], ap(mul(mp(a).M, mp(b).M), u), 'Q, then P'), ...(commutes(mp(a).M, mp(b).M) ? [truthText(PT(3.4), 'same here', 18)] : [])],
  hints: ({ a, b, u }) => [
    [cellBox(P1, 0, 0, 1, 1), note([P1[0] + 0.8, P1[1] - 2.2], 'Q first now')],
    [note([P0[0] + 0.8, P0[1] - 2.2], 'then P')],
    [zone(ap(mul(mp(a).M, mp(b).M), u))],
    [arrow([0, 0], ap(mp(b).M, u), 'hint', 'Qu')],
  ],
  misconceptions: [
    { test: (q, { a, b, u }) => !commutes(mp(a).M, mp(b).M) && d2(q, ap(mul(mp(b).M, mp(a).M), u)) < 0.3, hint: () => [pnote(3.4, 'order matters here')] },
    { test: (q, { u }) => d2(q, u) < 0.3, hint: () => [pnote(3.4, 'both maps act')] },
  ],
});

// ═════════════ linalg.identity ═════════════
interface Tagged { tag: string; M: M2 }
const ID_WRONG: Tagged[] = [
  { tag: 'ones', M: [[1, 1], [1, 1]] }, { tag: 'swap', M: [[0, 1], [1, 0]] }, { tag: 'flip', M: [[1, 0], [0, -1]] },
  { tag: 'double', M: [[2, 0], [0, 2]] }, { tag: 'zero', M: [[0, 0], [0, 0]] }, { tag: 'half', M: [[1, 0], [0, 0]] },
];
const idPick = defineProbe<{ opts: Tagged[] }, number>({
  id: 'linalg.identity/pick-matrix', concept: 'linalg.identity', pattern: 'pick-picture', prompt: 'Which matrix leaves the grid unchanged?', difficulty: 1,
  generate: (r) => ({ opts: r.shuffle([{ tag: 'id', M: I2 }, ...r.shuffle([...ID_WRONG]).slice(0, 3)]) }),
  scene: () => scene2([-6, -3.2, 6, 3.2], GRID, UNIT_SQ, arrow([0, 0], [1, 0], 'x', 'e₁'), arrow([0, 0], [0, 1], 'y', 'e₂'), { k: 'text', at: [0, 2.6], text: 'nothing moves', size: 20 }),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-1.5, -1.2, 1.5, 1.2], ...mx(o.M, [-0.8, 0.62]))) }),
  truth: ({ opts }) => opts.findIndex((o) => o.tag === 'id'),
  reveal: () => [quad(I2, 'truth', false), arrow([0, 0], [1, 0], 'truth', 'col 1'), arrow([0, 0], [0, 1], 'truth', 'col 2'), truthText([2.8, 0.6], 'I: no change')],
  hints: () => [
    [ring([1, 0], 0.3), ring([0, 1], 0.3)],
    [note([3.6, 1.6], 'columns = images')],
    [note([3.6, 0.8], 'col 1 = (1, 0)')],
    [note([3.6, 0.0], 'col 2 = (0, 1)')],
  ],
  // a wrong pick shows what that matrix does to the unit square and its two arrows
  misconceptions: [{
    test: (p, { opts }) => opts[p] !== undefined && opts[p]!.tag !== 'id',
    hint: ({ opts }, p) => {
      const o = opts[typeof p === 'number' ? p : -1] ?? opts.find((x) => x.tag !== 'id')!;
      return [quad(o.M, 'hint', true), ...arrowsOf(o.M, ['col 1', 'col 2'], ['hint', 'hint']), dotP([0, 0], 'hint', undefined, 5), note([-3.6, -2.4], ID_NOTE[o.tag] ?? 'that one moves')];
    },
  }],
});
const ID_NOTE: Record<string, string> = { ones: '1s on diagonal only', swap: 'swaps x and y', flip: 'flips y over', double: 'doubles everything', zero: 'crushes all to 0', half: 'crushes y to 0' };

const idTimes = defineProbe<{ A: M2; p: V2; side: 'IA' | 'AI' }, V2>({
  id: 'linalg.identity/times-identity', concept: 'linalg.identity', pattern: 'place-point', prompt: 'Where does the product send p?', difficulty: 1,
  generate: (r) => ({
    ...until(() => ({ A: randM(r, -2, 2), p: [r.int(-2, 2), r.int(-2, 2)] as V2 }), ({ A, p }) => Math.abs(det(A)) > 0.5 && nz(p) && inView(ap(A, p)) && d2(ap(A, p), p) > 0.5 && nz(colv(A, 0)) && nz(colv(A, 1)), { A: [[1, -1], [1, 1]], p: [1, 1] }),
    side: r.pick(['IA', 'AI'] as const),
  }),
  scene: ({ A, p, side }) => mapScene(...arrowsOf(A), dotP(p, 'accent', 'p'),
    ...mx(side === 'IA' ? I2 : A, P0, side === 'IA' ? { name: 'I' } : { name: 'A', colRoles: ['x', 'y'] }),
    ...mx(side === 'IA' ? A : I2, P1, side === 'IA' ? { name: 'A', colRoles: ['x', 'y'] } : { name: 'I' }),
    ptext(2.1, `${side} p = ?`)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ A, p }) => ap(A, p),
  reveal: ({ A, p, side }) => { const s = sc(colv(A, 0), p[0]); return [arrow([0, 0], s, 'truth'), arrow(s, ap(A, p), 'truth'), truthPoint(ap(A, p), `${side}p`)]; },
  hints: ({ A, p, side }) => {
    const at = side === 'IA' ? P0 : P1;
    return [
      [cellBox(at, 0, 0, 1, 1), note([at[0] + 0.8, at[1] - 1.7], 'changes nothing')],
      [pnote(2.8, `${side}p = Ap`)],
      [zone(ap(A, p))],
      [arrow([0, 0], sc(colv(A, 0), p[0]), 'hint', `${n(p[0])}a₁`)],
    ];
  },
  misconceptions: [
    { test: (q, { p }) => d2(q, p) < 0.3, hint: () => [pnote(3.5, 'A still acts')] },
    { test: (q, { A, p }) => d2(q, plus(ap(A, p), p)) < 0.3, hint: () => [pnote(3.5, 'I adds nothing')] },
  ],
});

// ═════════════ linalg.transpose ═════════════
const tpEntry = defineProbe<{ A: M2; i: number; j: number }, number>({
  id: 'linalg.transpose/mirror-entry', concept: 'linalg.transpose', pattern: 'set-value', prompt: 'Which number goes at the ?', difficulty: 1,
  generate: (r) => {
    const R = r.int(2, 3), C = R === 2 ? 3 : r.int(2, 3);
    const vals = r.shuffle([1, 2, 3, 4, 5, 6, 7, 8, 9]);
    const A = Array.from({ length: R }, (_, a) => Array.from({ length: C }, (_, b) => vals[a * C + b]!));
    const cells: [number, number][] = [];
    for (let i = 0; i < C; i++) for (let j = 0; j < R; j++) if (i !== j) cells.push([i, j]);
    const [i, j] = r.pick(cells);
    return { A, i, j };
  },
  scene: ({ A, i, j }) => {
    const At = transpose(A).map((row, a) => row.map((v, b) => (a === i && b === j ? '?' : '·')));
    return scene2([-6, -2.8, 6, 2.8], ...mx(A, [-5.2, 1.4], { name: 'A', w: 0.9, h: 0.72 }), ...mx(At, [1.4, 1.4], { name: 'Aᵀ', w: 0.9, h: 0.72, cell: (a, b) => (a === i && b === j ? 'accent' : 'fixed') }));
  },
  widget: () => ({ k: 'value', min: 0, max: 9, step: 1, display: 'slider', start: 0 }),
  truth: ({ A, i, j }) => e(A, j, i),
  reveal: ({ A, i, j }) => [truthText(cellC([1.4, 1.4], i, j, 0.9, 0.72), n(e(A, j, i))), ring(cellC([-5.2, 1.4], j, i, 0.9, 0.72), 0.4)],
  hints: ({ A, i, j }) => {
    const R = A.length;
    return [
      [ring(cellC([1.4, 1.4], i, j, 0.9, 0.72), 0.42)],
      [note([0, -2.3], 'rows ↔ columns')],
      [cellBox([1.4, 1.4], i, 0, i, R - 1, 'hint', 0.9, 0.72), cellBox([-5.2, 1.4], 0, i, R - 1, i, 'hint', 0.9, 0.72)],
      [ring(cellC([-5.2, 1.4], j, i, 0.9, 0.72), 0.42)],
    ];
  },
  misconceptions: [{ test: (p, { A, i, j }) => i < A.length && j < A[0]!.length && p === e(A, i, j), hint: () => [note([0, -2.3], 'swap row ↔ col')] }],
});

const tpColumn = defineProbe<{ A: M2; k: number }, V2>({
  id: 'linalg.transpose/columns-from-rows', concept: 'linalg.transpose', pattern: 'place-vector', prompt: 'Draw the missing column of Aᵀ.', difficulty: 2,
  generate: (r) => ({ A: until(() => randM(r, -3, 3), (A) => goodCols(A) && nz(rowv(A, 0)) && nz(rowv(A, 1)) && d2(rowv(A, 0), rowv(A, 1)) > 0.5, [[2, -1], [1, 3]]), k: r.int(0, 1) }),
  scene: ({ A, k }) => mapScene(...arrowsOf(A),
    ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }),
    ...mx(transpose(A).map((row) => row.map((v, b) => (b === k ? '?' : v))), P1, { name: 'Aᵀ', cell: (_a, b) => (b === k ? 'accent' : undefined) })),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ A, k }) => rowv(A, k),
  reveal: ({ A, k }) => [truthArrow([0, 0], rowv(A, k), `Aᵀ col ${k + 1}`)],
  hints: ({ A, k }) => [
    [cellBox(P0, k, 0, k, 1)],
    [pnote(2.1, 'rows become columns')],
    [signRegion(rowv(A, k))],
    [e(A, k, 0) !== 0 ? arrow([0, 0], [e(A, k, 0), 0], 'hint', n(e(A, k, 0))) : note([0.9, -0.5], 'no x-step')],
  ],
  misconceptions: [{ test: (p, { A, k }) => d2(p, colv(A, k)) < 0.3, hint: () => [pnote(2.8, 'use the row')] }],
});

// ═════════════ linalg.inverse ═════════════
const UNI: M2[] = [[[1, 1], [0, 1]], [[1, -1], [0, 1]], [[1, 0], [1, 1]], [[1, 0], [-1, 1]], [[2, 1], [1, 1]], [[1, 1], [1, 2]], [[0, -1], [1, 0]], [[0, 1], [-1, 0]], [[1, 2], [0, 1]], [[2, -1], [1, 0]], [[1, -1], [1, 0]]];
const invOf = (A: Mat): M2 => inv(A) ?? I2;
const invUndo = defineProbe<{ A: M2; k: number }, V2>({
  id: 'linalg.inverse/undo-warp', concept: 'linalg.inverse', pattern: 'place-vector', prompt: 'Which arrow does A send to the dot?', difficulty: 2,
  generate: (r) => until(() => ({ A: r.pick(UNI), k: r.int(0, 1) }), ({ A, k }) => { const x = colv(invOf(A), k); return inView(x) && d2(x, colv(A, k)) > 0.3 && d2(x, [-3.5, -3]) > 1; }, { A: [[1, 1], [0, 1]], k: 0 }),
  scene: ({ A, k }) => mapScene(...warp(A, 'given', 0.28), ...arrowsOf(A, ['Ae₁', 'Ae₂']), dotP(k ? [0, 1] : [1, 0], 'accent', k ? 'e₂' : 'e₁', 8),
    ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ptext(2.1, k ? 'A x = e₂' : 'A x = e₁')),
  widget: () => ({ k: 'vector', from: [0, 0], start: [-3.5, -3], snap: 0.5 }),
  truth: ({ A, k }) => colv(invOf(A), k),
  // why: x₁·Ae₁ then x₂·Ae₂, tip to tail along the warped grid, ends on the dot
  reveal: ({ A, k }) => {
    const x = colv(invOf(A), k), s = sc(colv(A, 0), x[0]), ek: V2 = k ? [0, 1] : [1, 0];
    return [truthArrow([0, 0], x, k ? 'A⁻¹e₂' : 'A⁻¹e₁'),
      ...(x[0] !== 0 ? [arrow([0, 0], s, 'truth', cf(x[0], 'Ae₁'), { width: 2, dash: true })] : []),
      ...(x[1] !== 0 ? [arrow(s, ek, 'truth', cf(x[1], 'Ae₂'), { width: 2, dash: true })] : [])];
  },
  hints: ({ A, k }) => {
    const x = colv(invOf(A), k);
    return [
      [ring(k ? [0, 1] : [1, 0], 0.35)],
      [pnote(2.8, 'which input lands?')],
      [zone(x)],
      [...seg(ap(A, [x[0], -9]), ap(A, [x[0], 9]), 'hint', { width: 2.5 }), ...seg(ap(A, [-9, x[1]]), ap(A, [9, x[1]]), 'hint', { width: 2.5 })],
    ];
  },
  misconceptions: [
    { test: (p, { A, k }) => d2(p, colv(A, k)) < 0.3, hint: () => [pnote(3.5, 'undo, not redo')] },
    { test: (p, { k }) => d2(p, k ? [0, 1] : [1, 0]) < 0.3, hint: () => [pnote(3.5, 'A moved it')] },
  ],
});

const invTurn = defineProbe<{ d: number }, number>({
  id: 'linalg.inverse/undo-turn', concept: 'linalg.inverse', pattern: 'set-angle', prompt: 'Where does A⁻¹ send e₁?', difficulty: 1,
  generate: (r) => ({ d: r.pick([30, 45, 60, 90, 120, 135, 150]) * r.sign() }),
  scene: ({ d }) => scene2([-5.6, -3.5, 5.6, 3.5], GRID, { k: 'circle', c: [0, 0], r: 2.5, role: 'fixed', dash: true },
    arrow([0, 0], [2.5, 0], 'fixed', 'e₁', { width: 2.5 }), arrow([0, 0], polar(2.5, d * DEG), 'given', 'Ae₁'),
    { k: 'arc', c: [0, 0], r: 0.9, a0: 0, a1: d * DEG, role: 'accent', label: deg(d) }, { k: 'text', at: [-3.8, 3.0], text: `A: turn ${deg(d)}`, size: 20 }),
  widget: () => ({ k: 'angle', center: [0, 0], radius: 2.5, start: PI, snap: 5 * DEG }),
  truth: ({ d }) => -d * DEG,
  reveal: ({ d }) => [truthArrow([0, 0], polar(2.5, -d * DEG), 'A⁻¹e₁'), { k: 'arc', c: [0, 0], r: 1.3, a0: 0, a1: -d * DEG, role: 'truth' }],
  hints: ({ d }) => {
    const t = d * DEG, s = Math.sign(d);
    return [
      [ring(polar(0.9, t / 2), 0.35)],
      [{ k: 'arc', c: [0, 0], r: 3.0, a0: 0, a1: -s * 0.7, role: 'hint', label: 'turn back' }],
      [{ k: 'arc', c: [0, 0], r: 2.5, a0: -t - s * 25 * DEG, a1: -t + s * 15 * DEG, wedge: true, role: 'hint' }],
      [{ k: 'arc', c: [0, 0], r: 1.8, a0: 0, a1: -t / 2, role: 'hint', label: 'halfway' }],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => angleDiff(p, d * DEG) < 10 * DEG, hint: () => [note([3.6, -3.0], 'that turns again')] },
    { test: (p, { d }) => angleDiff(p, d * DEG + PI) < 10 * DEG, hint: () => [note([3.6, -3.0], 'back, not flip')] },
  ],
});

// ═════════════ linalg.determinant ═════════════
const polyArea = (P: readonly V2[]) => Math.abs(P.reduce((s, p, k) => { const q = P[(k + 1) % P.length]!; return s + p[0] * q[1] - q[0] * p[1]; }, 0)) / 2;
const polyCentroid = (P: readonly V2[]): V2 => {
  let a = 0, cx = 0, cy = 0;
  P.forEach((p, k) => { const q = P[(k + 1) % P.length]!, c = p[0] * q[1] - q[0] * p[1]; a += c; cx += (p[0] + q[0]) * c; cy += (p[1] + q[1]) * c; });
  return Math.abs(a) < 1e-12 ? sc(P.reduce((s, p) => plus(s, p), [0, 0] as V2), 1 / P.length) : [cx / (3 * a), cy / (3 * a)];
};
/** The parallelogram 0, a₁, a₁ + a₂, a₂ inside its axis-aligned bounding box: the box and the corner pieces to cut away. */
function boxPieces(a1: V2, a2: V2): { lo: V2; hi: V2; pieces: V2[][] } {
  let P: V2[] = [[0, 0], a1, plus(a1, a2), a2];
  if (cross2(a1, a2) < 0) P = [P[0]!, P[3]!, P[2]!, P[1]!];            // counter-clockwise
  const lo: V2 = [Math.min(...P.map((p) => p[0])), Math.min(...P.map((p) => p[1]))], hi: V2 = [Math.max(...P.map((p) => p[0])), Math.max(...P.map((p) => p[1]))];
  const W = hi[0] - lo[0], H = hi[1] - lo[1], per = 2 * (W + H), eps = 1e-9;
  const sOf = (p: V2): number | null => Math.abs(p[1] - lo[1]) < eps ? p[0] - lo[0] : Math.abs(p[0] - hi[0]) < eps ? W + p[1] - lo[1]
    : Math.abs(p[1] - hi[1]) < eps ? W + H + hi[0] - p[0] : Math.abs(p[0] - lo[0]) < eps ? 2 * W + H + hi[1] - p[1] : null;
  const corners: [number, V2][] = [[0, lo], [W, [hi[0], lo[1]]], [W + H, hi], [2 * W + H, [lo[0], hi[1]]]];
  const touch = P.map((p, k) => ({ k, s: sOf(p) })).filter((t) => t.s !== null) as { k: number; s: number }[];
  const pieces: V2[][] = [];
  touch.forEach((ti, m) => {
    const tj = touch[(m + 1) % touch.length]!;
    const chain: V2[] = [];
    for (let k = ti.k; ; k = (k + 1) % 4) { chain.push(P[k]!); if (k === tj.k) break; }
    const dj = ((tj.s - ti.s) % per + per) % per || per;
    const between = corners.map(([s, c]) => ({ d: ((s - ti.s) % per + per) % per, c })).filter((x) => x.d > eps && x.d < dj - eps).sort((a, b) => a.d - b.d).map((x) => x.c);
    const piece = [...chain, ...between.reverse()];
    if (polyArea(piece) > 1e-6) pieces.push(piece);
  });
  return { lo, hi, pieces };
}
const detArea = defineProbe<{ A: M2 }, number>({
  id: 'linalg.determinant/signed-area', concept: 'linalg.determinant', pattern: 'set-value', prompt: 'What is the signed area now?', difficulty: 2,
  generate: (r) => ({ A: until(() => randM(r, -2, 2), (A) => { const d = det(A); return Math.abs(d) > 0.5 && Math.abs(d) <= 6 && inView(plus(colv(A, 0), colv(A, 1))) && nz(colv(A, 0)) && nz(colv(A, 1)); }, [[2, 1], [1, 2]]) }),
  scene: ({ A }) => mapScene(UNIT_SQ, quad(A, 'given'), ...arrowsOf(A, ['Ae₁', 'Ae₂']), ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ptext(2.1, 'area 1 → ?')),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, display: 'slider', start: 0 }),
  truth: ({ A }) => Math.round(det(A)),
  // why: area = base × height, with the base along Ae₁ and the height dropped from Ae₂'s tip
  reveal: ({ A }) => {
    const a1 = colv(A, 0), a2 = colv(A, 1), d = Math.round(det(A)), f = sc(a1, (a1[0] * a2[0] + a1[1] * a2[1]) / (len(a1) ** 2));
    const off = sc(perp2(unit(a1)), cross2(a1, a2) > 0 ? -0.4 : 0.4), hm = sc(plus(a2, f), 0.5), away = minus(hm, sc(plus(a1, a2), 0.5));
    const hOff = sc(unit(a1), away[0] * a1[0] + away[1] * a1[1] >= 0 ? 0.55 : -0.55);   // the height label sits outside the shape
    return [quad(A, 'truth', false), { k: 'segment', a: [0, 0], b: a1, role: 'truth', width: 6 }, { k: 'segment', a: a2, b: f, role: 'truth', dash: true, width: 2.5 },
      ...(len(f) > len(a1) || (f[0] * a1[0] + f[1] * a1[1]) < 0 ? [{ k: 'segment', a: (f[0] * a1[0] + f[1] * a1[1]) < 0 ? [0, 0] : a1, b: f, role: 'truth', dash: true, width: 1.5 } as El2] : []),
      truthText(plus(sc(a1, 0.5), off), 'base', 16), truthText(plus(hm, hOff), 'height', 16),
      truthText(PT(4.3), `area ${n(d)}`), truthText(PT(5.0), d > 0 ? 'left turn: +' : 'right turn: −', 16)];
  },
  hints: ({ A }) => {
    const d = Math.round(det(A)), a1 = colv(A, 0), { lo, hi, pieces } = boxPieces(a1, colv(A, 1));
    return [
      [ring(sc(plus(a1, colv(A, 1)), 0.5), 0.6)],
      [{ k: 'arc', c: [0, 0], r: 0.8, a0: ang(a1), a1: ang(a1) + angle2(a1, colv(A, 1)), role: 'hint' }, pnote(2.8, d > 0 ? 'left turn: +' : 'right turn: −')],
      // H3: the box around it, minus the corner pieces (count them on the grid)
      [rect(lo, hi, 'hint'), ...pieces.map((P): El2 => ({ k: 'polyline', pts: P, closed: true, fill: true, role: 'hint', width: 1 })),
        pnote(3.5, `box ${n((hi[0] - lo[0]) * (hi[1] - lo[1]))} − corners`)],
      [...pieces.map((P) => note(polyCentroid(P), n(polyArea(P)), 15)),
        pnote(4.2, `${fmtP(e(A, 0, 0))}·${fmtP(e(A, 1, 1))} − ${fmtP(e(A, 0, 1))}·${fmtP(e(A, 1, 0))}`)],
    ];
  },
  misconceptions: [
    { test: (p, { A }) => p === -Math.round(det(A)), hint: () => [note([0, -3.4], 'mind the flip')] },
    { test: (p, { A }) => p === e(A, 0, 0) * e(A, 1, 1) + e(A, 0, 1) * e(A, 1, 0) && p !== Math.round(det(A)), hint: () => [note([0, -3.4], 'minus, not plus')] },
  ],
});

const I4: Mat = homog(identity(3), [0, 0, 0]);
// A = [[±a, s, 0], [0, b, 0], [0, 0, c]]: a box, a mirrored box (x reversed) or a slanted box (shear s)
interface BoxI { a: number; b: number; c: number; s: number; flip: boolean }
const boxM = ({ a, b, c, s, flip }: BoxI): number[][] => [[flip ? -a : a, s, 0], [0, b, 0], [0, 0, c]];
const boxCols = (i: BoxI): [V3, V3, V3] => { const M = boxM(i); return [0, 1, 2].map((j) => v3([M[0]![j]!, M[1]![j]!, M[2]![j]!])) as [V3, V3, V3]; };
/** The 12 edges of the parallelepiped spanned by three columns. */
function boxEdges(cs: [V3, V3, V3], role: Role, width = 2): El3[] {
  const [u, v, w] = cs, P = (x: number, y: number, z: number) => v3(add(add(scale(u, x), scale(v, y)), scale(w, z)));
  const out: El3[] = [];
  for (const [i, j] of [[0, 0], [1, 0], [0, 1], [1, 1]] as const) {
    out.push({ k: 'segment3', a: P(0, i, j), b: P(1, i, j), role, width }, { k: 'segment3', a: P(i, 0, j), b: P(i, 1, j), role, width }, { k: 'segment3', a: P(i, j, 0), b: P(i, j, 1), role, width });
  }
  return out;
}
const unitCell = (x: number, y: number, z: number, role: Role, opacity: number): El3 => ({ k: 'box3', g: homog(identity(3), [x + 0.5, y + 0.5, z + 0.5]), half: [0.48, 0.48, 0.48], role, opacity });
const detBox = defineProbe<BoxI, number>({
  id: 'linalg.determinant/box-volume', concept: 'linalg.determinant', pattern: 'set-value', prompt: 'What volume does the unit cube get?', difficulty: 2,
  generate: (r) => until(() => ({ a: r.int(1, 3), b: r.int(1, 3), c: r.int(1, 3), s: r() < 0.35 ? r.pick([1, 2, -1]) : 0, flip: r() < 0.3 }), ({ a, b, c }) => a * b * c >= 2, { a: 2, b: 1, c: 3, s: 1, flip: false }),
  scene: (i) => {
    const cs = boxCols(i), M = boxM(i), sq = i.s === 0;
    return scene3([
      { k: 'floor', size: 8, step: 1 },
      { k: 'box3', g: homog(identity(3), [0.5, 0.5, 0.5]), half: [0.5, 0.5, 0.5], role: 'fixed', opacity: 0.45 },
      ...(sq ? [{ k: 'box3', g: homog(identity(3), v3(scale(add(add(cs[0], cs[1]), cs[2]), 0.5))), half: [i.a / 2, i.b / 2, i.c / 2], role: 'given', opacity: 0.14 } as El3] : []),
      ...boxEdges(cs, 'given', 1.5),
      { k: 'arrow3', from: [0, 0, 0], to: cs[0], role: 'x', label: 'Ae₁' },
      { k: 'arrow3', from: [0, 0, 0], to: cs[1], role: 'y', label: 'Ae₂' },
      { k: 'arrow3', from: [0, 0, 0], to: cs[2], role: 'z', label: 'Ae₃' },
      { k: 'text3', at: [0.5, 0.5, i.c + 1.0], text: `A = [${M.map((row) => row.map((x) => n(x)).join(' ')).join('; ')}]`, size: 15 },
    ], { distance: 10.5, target: [0.6, 1, 1], yaw: -0.7, pitch: 0.42 });
  },
  widget: () => ({ k: 'value', min: -27, max: 27, step: 1, display: 'slider', start: 0 }),
  truth: (i) => Math.round(det(boxM(i))),
  reveal: (i) => {
    const cs = boxCols(i), v = Math.round(det(boxM(i)));
    return [...boxEdges(cs, 'truth', 3), { k: 'text3', at: v3(add(scale(add(cs[0], cs[1]), 0.5), [0, 0, i.c + 0.5])), text: `volume ${v}`, role: 'truth' }];
  },
  hints: ({ a, b, c, s, flip }) => {
    const x0 = flip ? -a : 0;                                   // the floor rectangle the unit cubes fill
    const cells: El3[] = [];
    for (let x = 0; x < a; x++) for (let y = 0; y < b; y++) cells.push(unitCell(x0 + x, y, 0, 'hint', 0.3));
    return [
      [ring3([0.5, 0.5, 0.5], 0.7), note3([0.5, 0.5, 1.4], 'volume 1')],
      [note3([flip ? -a - 0.3 : a + 0.4, 0, 0.5], flip ? 'x reversed: −' : 'no flip: +')],
      // H3: the bottom layer, one unit cube per floor square (a slant does not change the floor area)
      [...cells, ...(s !== 0 ? [note3([x0 + a / 2, -0.6, 0.2], 'same floor area')] : [])],
      [...Array.from({ length: c }, (_, z): El3 => ({ k: 'box3', g: homog(identity(3), [x0 + a / 2, b / 2, z + 0.5]), half: [a / 2, b / 2, 0.5], role: 'hint', opacity: 0.12 })),
        note3([x0 + a + 0.6, b, c - 0.3], `${a * b} per layer`)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, c }) => Math.abs(p) === a + b + c && a + b + c !== a * b * c, hint: () => [note3([0, 0, 3.8], 'multiply, not add')] },
    { test: (p, i) => p === -Math.round(det(boxM(i))), hint: ({ flip }) => [note3([0, 0, 3.8], flip ? 'mirrored: sign is −' : 'no flip here: +')] },
    { test: (p, { a, b, c, s }) => s !== 0 && (Math.abs(p) === a * (b + Math.abs(s)) * c || (Math.abs(s) > 1 && Math.abs(p) === a * b * c * Math.abs(s))), hint: () => [note3([0, 0, 3.8], 'slant keeps the volume')] },
  ],
});

// ═════════════ linalg.linear-systems ═════════════
const lsTarget = defineProbe<{ A: M2; x: V2 }, V2>({
  id: 'linalg.linear-systems/hit-target', concept: 'linalg.linear-systems', pattern: 'place-point', prompt: 'Which input x lands on b?', difficulty: 2,
  generate: (r) => until(() => ({ A: randM(r, -2, 2), x: [r.int(-2, 2), r.int(-2, 2)] as V2 }), ({ A, x }) => {
    const b = ap(A, x); return Math.abs(det(A)) > 0.5 && nz(x) && inView(b) && inView(x) && d2(b, x) > 0.5 && d2(x, ap(A, b)) > 0.5 && nz(colv(A, 0)) && nz(colv(A, 1));
  }, { A: [[1, -1], [1, 1]], x: [2, 1] }),
  scene: ({ A, x }) => mapScene(...arrowsOf(A), dotP(ap(A, x), 'accent', 'b', 8), ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ptext(2.1, 'Ax = b')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ x }) => x,
  reveal: ({ A, x }) => { const s = sc(colv(A, 0), x[0]); return [truthPoint(x, 'x'), arrow([0, 0], s, 'truth'), arrow(s, ap(A, x), 'truth')]; },
  hints: ({ A, x }) => [
    [ring(ap(A, x), 0.4)],
    [pnote(2.8, 'x₁a₁ + x₂a₂ = b')],
    // H3: the grid after A — b sits on a crossing whose step counts are x
    [...warp(A, 'hint', 0.3), zone(x)],
    [x[0] !== 0 ? arrow([0, 0], sc(colv(A, 0), x[0]), 'hint', cf(x[0], 'a₁')) : arrow([0, 0], sc(colv(A, 1), x[1]), 'hint', cf(x[1], 'a₂'))],
  ],
  misconceptions: [
    { test: (p, { A, x }) => d2(p, ap(A, x)) < 0.3, hint: () => [pnote(3.5, 'x is the input')] },
    { test: (p, { A, x }) => d2(p, ap(A, ap(A, x))) < 0.3, hint: () => [pnote(3.5, 'undo A, not redo')] },
  ],
});

type Sol = 'none' | 'one' | 'line';
const lsCount = defineProbe<{ A: M2; b: V2; ans: Sol; u: V2; opts: Sol[] }, number>({
  id: 'linalg.linear-systems/how-many', concept: 'linalg.linear-systems', pattern: 'pick-picture', prompt: 'How many inputs land on b?', difficulty: 2,
  generate: (r) => {
    const ans = r.pick<Sol>(['none', 'one', 'line']);
    const opts = r.shuffle<Sol>(['none', 'one', 'line']);
    if (ans === 'one') {
      const { A, b } = until(() => ({ A: randM(r, -2, 2), b: [r.int(-3, 3), r.int(-3, 3)] as V2 }), ({ A, b }) => Math.abs(det(A)) > 0.5 && nz(colv(A, 0)) && nz(colv(A, 1)) && nz(b) && inView(v2s(solveOr(A, b)), 4.5, 3.4)
        && d2(b, colv(A, 0)) > 0.5 && d2(b, colv(A, 1)) > 0.5 && d2(v2s(solveOr(A, b)), b) > 0.5, { A: [[2, 1], [0, 1]], b: [1, 2] });
      return { A, b, ans, u: colv(A, 0), opts };
    }
    const { u, k } = until(() => ({ u: r.pick(US), k: r.pick([2, -1, -2]) }), ({ u, k }) => inView(sc(u, k)), { u: [1, 1] as V2, k: 2 });
    const A: M2 = [[u[0], k * u[0]], [u[1], k * u[1]]];
    const b: V2 = ans === 'line' ? until(() => sc(u, r.pick([1, -1, 2, -2])), (b) => inView(b) && d2(b, u) > 0.3 && d2(b, sc(u, k)) > 0.3, sc(u, -1)) : until(() => [r.int(-3, 3), r.int(-3, 3)] as V2, (b) => Math.abs(cross2(u, b)) > 0.5, [u[1] + 1, -u[0]]);
    return { A, b, ans, u, opts };
  },
  scene: ({ A, b }) => mapScene(...arrowsOf(A), dotP(b, 'accent', 'b', 8), ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ptext(2.1, 'Ax = b')),
  widget: ({ opts }) => ({
    k: 'choice', options: opts.map((o) => scene2([-2.2, -1.6, 2.2, 1.6],
      o === 'none' ? { k: 'circle', c: [0, 0.2], r: 0.8, role: 'fixed', dash: true } : o === 'one' ? dotP([0, 0.2], 'given', undefined, 9) : { k: 'segment', a: [-1.8, -0.6], b: [1.8, 1.0], role: 'given', width: 4 },
      { k: 'text', at: [0, -1.2], text: o === 'none' ? 'none' : o === 'one' ? 'exactly one' : 'a whole line', size: 18 })),
  }),
  truth: ({ ans, opts }) => opts.indexOf(ans),
  // inputs and outputs share this plane: each input x is drawn as a dot with a dashed arrow to where A sends it
  reveal: ({ A, b, ans, u }) => {
    if (ans === 'line') {
      const x0: V2 = [b[0] / u[0], 0], nn: V2 = [-e(A, 0, 1) / e(A, 0, 0), 1];     // A·nn = 0, A·x0 = b
      const xs = [-1, 0, 1].map((t) => plus(x0, sc(nn, t)));
      const lab = plus(plus(x0, sc(unit(nn), -2.4)), sc(perp2(unit(nn)), 0.45));
      return [...lineThru(x0, nn, 'truth', { width: 3 }), truthText(inView(lab, 4.8, 3.6) ? lab : plus(plus(x0, sc(unit(nn), 2.4)), sc(perp2(unit(nn)), 0.45)), 'all x', 16),
        ...xs.flatMap((x) => [dotP(x, 'truth', undefined, 6), arrow(x, b, 'truth', undefined, { width: 1.5, dash: true })]), truthText(PT(2.8), 'a whole line')];
    }
    if (ans === 'one') { const x = v2s(solveOr(A, b)); return [truthPoint(x, 'x'), arrow(x, b, 'truth', undefined, { width: 1.5, dash: true }), truthText(PT(2.8), 'exactly one')]; }
    return [truthText(PT(2.8), 'none'), truthText(PT(3.5), 'b is off it', 16), ...lineThru([0, 0], u, 'truth', { dash: true })];
  },
  hints: ({ A, b, ans, u }) => [
    [...arrowsOf(A).map((el) => ring((el as Extract<El2, { k: 'arrow' }>).to, 0.35))],
    [pnote(2.8, 'parallel columns?')],
    [pnote(3.5, 'b on their line?')],
    ans === 'one' ? [pnote(4.2, 'columns span all'), ring(b, 0.4)] : [...lineThru([0, 0], u, 'hint', { dash: true, width: 2 })],
  ],
  misconceptions: [
    { test: (p, { opts, ans }) => ans !== 'one' && opts[p] === 'one', hint: () => [pnote(4.2, 'columns are parallel')] },
    { test: (p, { opts, ans }) => ans === 'one' && opts[p] !== 'one', hint: () => [pnote(4.2, 'columns span all')] },
  ],
});
function solveOr(A: Mat, b: V2): number[] { const Ai = inv(A); return Ai ? mulV(Ai, b) : [0, 0]; }
const v2s = (x: readonly number[]): V2 => [x[0] ?? 0, x[1] ?? 0];

// ═════════════ linalg.rank ═════════════
type Img = 'plane' | 'line' | 'point';
const imgName = (k: number): Img => (k >= 2 ? 'plane' : k === 1 ? 'line' : 'point');
const imgPic = (o: Img, dir: V2 = [1, 0.6]) => scene2([-2.2, -1.6, 2.2, 1.6],
  o === 'plane' ? rect([-1.7, -1.0], [1.7, 1.1], 'given', true) : o === 'line' ? { k: 'segment', a: sc(unit(dir), -1.9), b: sc(unit(dir), 1.9), role: 'given', width: 4 } : dotP([0, 0], 'given', undefined, 9),
  { k: 'text', at: [0, -1.35], text: o === 'plane' ? 'a plane' : o === 'line' ? 'a line' : 'a point', size: 18 });
const rkShape = defineProbe<{ A: M2; opts: Img[] }, number>({
  id: 'linalg.rank/image-shape', concept: 'linalg.rank', pattern: 'pick-picture', prompt: 'What does A squash the plane to?', difficulty: 2,
  generate: (r) => {
    const x = r();
    const A: M2 = x < 0.4 ? until(() => randM(r, -2, 2), (A) => Math.abs(det(A)) > 0.5 && nz(colv(A, 0)) && nz(colv(A, 1)), [[1, 1], [-1, 1]])
      : x < 0.87 ? until(() => outer(r.pick(US), [r.int(-2, 2), r.int(-2, 2)]), (A) => (nz(colv(A, 0)) || nz(colv(A, 1))) && d2(colv(A, 0), colv(A, 1)) > 0.5 && inView(colv(A, 0)) && inView(colv(A, 1)), [[1, 2], [1, 2]])
        : [[0, 0], [0, 0]];
    return { A, opts: r.shuffle<Img>(['plane', 'line', 'point']) };
  },
  scene: ({ A }) => mapScene(...arrowsOf(A), dotP([0, 0], 'fixed', undefined, 5), ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ptext(2.1, 'all outputs?')),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => imgPic(o)) }),
  truth: ({ A, opts }) => opts.indexOf(imgName(rank(A))),
  reveal: ({ A }) => { const k = rank(A); const c = nz(colv(A, 0)) ? colv(A, 0) : colv(A, 1); return k >= 2 ? [rect([-5, -3.9], [5, 3.9], 'truth', true), truthText(PT(2.8), 'a plane')] : k === 1 ? [...lineThru([0, 0], c, 'truth', { width: 3 }), truthText(PT(2.8), 'a line')] : [truthPoint([0, 0], 'only 0')]; },
  hints: ({ A }) => {
    const k = rank(A), c = nz(colv(A, 0)) ? colv(A, 0) : colv(A, 1);
    return [
      k === 0 ? [ring([0, 0], 0.4)] : arrowsOf(A).map((el) => ring((el as Extract<El2, { k: 'arrow' }>).to, 0.35)),
      [pnote(2.8, 'mixes of columns')],
      [pnote(3.5, 'parallel columns?')],
      k >= 2 ? [rect([-5, -3.9], [5, 3.9], 'hint', true)] : k === 1 ? [...lineThru([0, 0], c, 'hint', { dash: true, width: 2 })] : [pnote(4.2, 'all entries 0')],
    ];
  },
  misconceptions: [
    { test: (p, { A, opts }) => rank(A) < 2 && opts[p] === 'plane', hint: ({ A }) => [pnote(4.2, rank(A) === 1 ? parNote(A) : 'all entries 0')] },
    { test: (p, { A, opts }) => rank(A) >= 1 && opts[p] === 'point', hint: () => [pnote(4.2, 'columns are not 0')] },
  ],
});

const rk3d = defineProbe<{ cs: V3[]; t: number; sgn: number }, number>({
  id: 'linalg.rank/count-dimensions', concept: 'linalg.rank', pattern: 'count', prompt: 'How many dimensions survive the map?', difficulty: 3,
  generate: (r) => until(() => {
    const t = r.pick([1, 2, 2, 3, 3]);
    const rv = (): V3 => [r.int(-1, 2), r.int(-1, 2), r.int(0, 2)];
    const a = t === 1 ? ([r.int(1, 2), r.int(-1, 1), r.int(0, 1)] as V3) : rv(), b0 = rv(), sgn = r.sign();
    const b: V3 = t === 1 ? v3(scale(a, -1)) : b0;
    const c: V3 = t === 3 ? rv() : t === 2 ? v3(add(a, scale(b, sgn))) : v3(scale(a, 2));
    return { cs: [a, b, c], t, sgn };
  }, ({ cs, t }) => {
    const [a, b, c] = cs as [V3, V3, V3];
    const nrm = (v: V3) => Math.hypot(...v);
    const ok = cs.every((v) => nrm(v) >= 1 && nrm(v) <= 3.2) && rank(fromCols(a, b, c)) === t;
    const dist = (p: V3, q: V3) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
    return ok && dist(a, b) > 0.8 && dist(a, c) > 0.8 && dist(b, c) > 0.8 && (t === 1 || Math.hypot(...cross(a, b)) > 0.8);
  }, { cs: [[1, 0, 1], [0, 1, 1], [1, 1, 2]], t: 2, sgn: 1 }),
  scene: ({ cs }) => scene3([
    { k: 'floor', size: 6, step: 1 },
    { k: 'frame3', g: I4, len: 0.5, role: 'fixed' },
    { k: 'arrow3', from: [0, 0, 0], to: cs[0]!, role: 'x', label: 'a₁' },
    { k: 'arrow3', from: [0, 0, 0], to: cs[1]!, role: 'y', label: 'a₂' },
    { k: 'arrow3', from: [0, 0, 0], to: cs[2]!, role: 'z', label: 'a₃' },
  ], { distance: 9, target: [0.4, 0.4, 0.6] }),
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ cs }) => rank(fromCols(cs[0]!, cs[1]!, cs[2]!)),
  reveal: ({ cs, t }) => [
    { k: 'text3', at: [0, 0, 3.4], text: `rank ${t}`, role: 'truth' },
    ...(t === 3 ? [{ k: 'text3', at: [0, 0, 2.9], text: 'fills space', role: 'truth' } as El3] : []),
    ...(t === 2 ? [{ k: 'plane3', point: [0, 0, 0], normal: v3(cross(cs[0]!, cs[1]!)), size: 5, role: 'truth', opacity: 0.25 } as El3]
      : t === 1 ? [{ k: 'axis3', point: [0, 0, 0], dir: cs[0]!, length: 7, role: 'truth' } as El3]
        : [{ k: 'box3', g: I4, half: [2.5, 2.5, 2.5], role: 'truth', opacity: 0.1 } as El3, ...boxEdges([cs[0]!, cs[1]!, cs[2]!], 'truth', 2)]),
  ],
  hints: ({ cs, t, sgn }) => [
    cs.map((c) => ring3(c, 0.22)),
    [note3([0, 0, 3.2], 'any arrow redundant?')],
    [t === 1 ? { k: 'axis3', point: [0, 0, 0], dir: cs[0]!, length: 7, role: 'hint' } : { k: 'plane3', point: [0, 0, 0], normal: v3(cross(cs[0]!, cs[1]!)), size: 5, role: 'hint', opacity: 0.2 }],
    t === 3 ? [note3(cs[2]!, 'a₃ leaves plane')] : t === 2
      ? [nudge3([0, 0, 0], cs[0]!), nudge3(cs[0]!, cs[2]!, sgn > 0 ? '+ a₂' : '− a₂')]
      : [note3(cs[2]!, 'all on a line')],
  ],
  misconceptions: [{ test: (p, { t }) => p === 3 && t < 3, hint: () => [note3([0, 0, 2.6], 'one is redundant')] }],
});

// ═════════════ linalg.null-space ═════════════
const rank1 = (r: Rng) => until(() => ({ w: r.pick(WS), u: [r.int(-2, 2), r.int(-2, 2)] as V2 }), ({ w, u }) => {
  const A = outer(u, w);
  return nz(u) && w[0] !== w[1] && Math.abs(cross2(u, perp2(w))) > 0.5 && A.flat().every((x) => Math.abs(x) <= 4) && inView(colv(A, 0)) && inView(colv(A, 1));
}, { w: [1, -1] as V2, u: [1, 2] as V2 });
const nsDir = defineProbe<{ w: V2; u: V2; start: number }, number>({
  id: 'linalg.null-space/crushed-direction', concept: 'linalg.null-space', pattern: 'set-angle', prompt: 'Which direction does A crush to 0?', difficulty: 3,
  generate: (r) => {
    const { w, u } = rank1(r), nn = perp2(w);
    const start = [20, 70, 110, 160].map((d) => d * DEG).find((s) => lineDiff(s, ang(nn)) > 20 * DEG && lineDiff(s, ang(u)) > 12 * DEG) ?? PI / 2 + ang(nn);
    return { w, u, start };
  },
  scene: ({ w, u }) => mapScene(...arrowsOf(outer(u, w)), { k: 'circle', c: [0, 0], r: 3, role: 'fixed', dash: true, opacity: 0.5 },
    ...mx(outer(u, w), P0, { name: 'A', colRoles: ['x', 'y'] }), ptext(2.1, 'Ax = 0')),
  widget: ({ start }) => ({ k: 'angle', center: [0, 0], radius: 3, start, snap: 5 * DEG }),
  truth: ({ w }) => ang(perp2(w)),
  judge: (p, { w }) => { const er = lineDiff(p, ang(perp2(w))); return { ok: er <= 8 * DEG, err: er }; },
  reveal: ({ w }) => [...lineThru([0, 0], perp2(w), 'truth', { width: 3 }), truthText(sc(unit(perp2(w)), 3.5), 'A sends to 0')],
  hints: ({ w, u }) => {
    const A = outer(u, w), nn = perp2(w), t = ang(nn), a1 = colv(A, 0), s1 = sc(a1, nn[0]);
    // the two legs n₁a₁ and n₂a₂ cancel; the return leg is drawn beside the first so both show
    const off = sc(unit(perp2(s1)), 0.18);
    const legs: El2[] = len(s1) < 1e-9 ? [] : [arrow([0, 0], s1, 'hint', cf(nn[0], 'a₁'), { width: 2.5 }), arrow(plus(s1, off), off, 'hint', cf(nn[1], 'a₂'), { width: 2.5, dash: true })];
    return [
      arrowsOf(A).map((el) => ring((el as Extract<El2, { k: 'arrow' }>).to, 0.35)).concat([pnote(2.8, parNote(A))]),
      [pnote(3.5, 'x₁a₁ + x₂a₂ = 0')],
      [{ k: 'arc', c: [0, 0], r: 3, a0: t - 25 * DEG, a1: t + 15 * DEG, wedge: true, role: 'hint' }],
      [...legs, pnote(4.2, `${n(nn[0])}a₁ + ${n(nn[1])}a₂ = 0`)],
    ];
  },
  misconceptions: [{ test: (p, { u }) => lineDiff(p, ang(u)) < 10 * DEG, hint: () => [pnote(4.9, 'outputs, not inputs')] }],
});

// n is on A's crushed line in half the seeds (A(p + n) = Ap) and off it in the other half (A(p + n) = Ap + An):
// the learner has to check which, so clicking the labelled Ap dot does not always win.
const dotW = (w: readonly number[], m: readonly number[]) => w[0]! * m[0]! + w[1]! * m[1]!;
const nsShift = defineProbe<{ w: V2; u: V2; p: V2; m: V2; on: boolean; start: V2 }, V2>({
  id: 'linalg.null-space/shifted-input', concept: 'linalg.null-space', pattern: 'place-point', prompt: 'Where does p + n land?', difficulty: 2,
  generate: (r) => {
    const on = r.int(0, 1) === 0;
    const g = until(() => {
      const base = rank1(r), k = r.pick([1, -1, 2, -2]);
      const m: V2 = on ? sc(perp2(base.w), k) : [r.int(-2, 2), r.int(-2, 2)];
      return { ...base, p: [r.int(-2, 2), r.int(-2, 2)] as V2, m };
    }, ({ w, u, p, m }) => {
      const A = outer(u, w), Ap = ap(A, p), q = plus(p, m), t = ap(A, q);
      const offOk = on || (Math.abs(dotW(w, m)) >= 1 && Math.abs(dotW(w, m)) <= 2 && lineDiff(ang(m), ang(perp2(w))) > 25 * DEG);
      return nz(m) && nz(t) && offOk && dotW(w, p) !== 0 && inView(Ap) && inView(q) && inView(t) && d2(Ap, q) > 0.8 && d2(Ap, p) > 0.5 && d2(t, q) > 0.8 && d2(t, p) > 0.5
        && inView(plus(Ap, m)) && d2(plus(Ap, m), t) > 0.5 && len(m) <= 3;
    }, on ? { w: [1, -1] as V2, u: [1, 2] as V2, p: [1, 0] as V2, m: [1, 1] as V2 } : { w: [1, -1] as V2, u: [1, 2] as V2, p: [1, 0] as V2, m: [1, 0] as V2 });
    const t = ap(outer(g.u, g.w), plus(g.p, g.m)), lab = [g.p, plus(g.p, g.m), ap(outer(g.u, g.w), g.p), [0, 0] as V2];
    const start = ([[-4, -3], [4, -3], [-4, 3], [3.5, 3]] as V2[]).find((c) => d2(c, t) > 1.5 && lab.every((l) => d2(c, l) > 0.8)) ?? [-4, -3];
    return { ...g, on, start };
  },
  scene: ({ w, u, p, m }) => {
    const A = outer(u, w), q = plus(p, m), nl = unit(perp2(w)), busy = [p, q, ap(A, p), ap(A, q)];
    // label the crushed line at whichever end is clear of the points
    const ends = [-3.6, 3.6].map((t) => plus(sc(nl, t), sc(unit(w), 0.4)));
    const lab = ends.reduce((b, c) => (Math.min(...busy.map((z) => d2(z, c))) > Math.min(...busy.map((z) => d2(z, b))) ? c : b));
    return mapScene(...lineThru([0, 0], perp2(w), 'fixed', { dash: true, width: 2 }), { k: 'text', at: lab, text: 'A sends to 0', size: 15 },
      ...arrowsOf(A), dotP(p, 'given', 'p'), dotP(ap(A, p), 'given', 'Ap'), arrow(p, q, 'accent', 'n', { width: 2.5 }), dotP(q, 'accent', 'p + n'),
      ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ...mx(colMx(m), P1, { name: 'n' }));
  },
  widget: ({ start }) => ({ k: 'point', start, snap: 0.5 }),
  truth: ({ w, u, p, m }) => ap(outer(u, w), plus(p, m)),
  reveal: ({ w, u, p, m, on }) => {
    const A = outer(u, w), Ap = ap(A, p), t = ap(A, plus(p, m));
    return on ? [truthPoint(t, 'A(p + n)'), truthText(PT(2.8), 'An = 0', 18), ...lineThru([0, 0], perp2(w), 'truth', { width: 2.5 })]
      : [arrow(Ap, t, 'truth', 'An', { dash: true }), truthPoint(t, 'A(p + n)'), truthText(PT(2.8), 'n not crushed', 18)];
  },
  hints: ({ w, u, p, m, on }) => {
    const A = outer(u, w), An = ap(A, m);
    return [
      [ring(plus(p, sc(m, 0.5)), 0.5)],
      [pnote(2.8, 'A(p+n) = Ap + An')],
      [zone(ap(A, plus(p, m))), pnote(3.5, 'parallel to dashes?')],
      on ? [note([0.5, -0.5], 'An = 0'), ...lineThru(p, perp2(w), 'hint', { dash: true, width: 1.5 })]
        : [arrow([0, 0], An, 'hint', 'An', { width: 2.5 })],
    ];
  },
  misconceptions: [
    { test: (q, { p, m }) => d2(q, plus(p, m)) < 0.3, hint: () => [pnote(4.2, 'A still acts')] },
    { test: (q, { w, u, p, on }) => !on && d2(q, ap(outer(u, w), p)) < 0.3, hint: () => [pnote(4.2, 'n is not crushed')] },
    { test: (q, { w, u, p, m, on }) => on && d2(q, plus(ap(outer(u, w), p), m)) < 0.3, hint: () => [pnote(4.2, 'An is zero')] },
    { test: (q, { w, u, p, m, on }) => !on && d2(q, plus(ap(outer(u, w), p), m)) < 0.3, hint: () => [pnote(4.2, 'A acts on n')] },
  ],
});

// ═════════════ linalg.range ═════════════
type Rg = 'plane' | 'lineU' | 'lineW' | 'point';
const rgSet = defineProbe<{ A: M2; u: V2; w: V2; full: boolean; opts: Rg[] }, number>({
  id: 'linalg.range/which-set', concept: 'linalg.range', pattern: 'pick-picture', prompt: 'Which set can A reach?', difficulty: 2,
  generate: (r) => {
    const full = r() < 0.35;
    const { w, u } = until(() => ({ w: r.pick(WS), u: r.pick(US) }), ({ w, u }) => Math.abs(cross2(u, w)) > 0.5 && w[0] !== w[1] && outer(u, w).flat().every((x) => Math.abs(x) <= 4) && inView(colv(outer(u, w), 0)) && inView(colv(outer(u, w), 1)), { w: [1, 0], u: [1, 2] });
    const A = full ? until(() => randM(r, -2, 2), (A) => Math.abs(det(A)) > 0.5 && nz(colv(A, 0)) && nz(colv(A, 1)) && inView(colv(A, 0)) && inView(colv(A, 1)), [[1, 1], [-1, 1]]) : outer(u, w);
    return { A, u, w, full, opts: r.shuffle<Rg>(['plane', 'lineU', 'lineW', 'point']) };
  },
  scene: ({ A }) => mapScene(...arrowsOf(A), ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ptext(2.1, 'all Ax ?')),
  widget: ({ u, w, opts }) => ({
    k: 'choice', options: opts.map((o) => scene2([-2.4, -2, 2.4, 2], ...axesAt([0, 0], 2.2),
      o === 'plane' ? rect([-2, -1.7], [2, 1.7], 'given', true) : o === 'point' ? dotP([0, 0], 'given', undefined, 9)
        : { k: 'segment', a: sc(unit(o === 'lineU' ? u : w), -2.6), b: sc(unit(o === 'lineU' ? u : w), 2.6), role: 'given', width: 4 })),
  }),
  truth: ({ full, opts }) => opts.indexOf(full ? 'plane' : 'lineU'),
  reveal: ({ full, u }) => full ? [rect([-5, -3.9], [5, 3.9], 'truth', true), truthText(PT(2.8), 'everything')] : [...lineThru([0, 0], u, 'truth', { width: 3 }), truthText(PT(2.8), 'one line')],
  hints: ({ A, full, u }) => [
    arrowsOf(A).map((el) => ring((el as Extract<El2, { k: 'arrow' }>).to, 0.35)),
    [pnote(2.8, 'outputs mix columns')],
    [pnote(3.5, 'columns parallel?')],
    full ? [rect([-5, -3.9], [5, 3.9], 'hint', true)] : [...seg(sc(unit(u), -2.5), sc(unit(u), 2.5), 'hint', { dash: true, width: 2 })],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'lineW', hint: () => [pnote(4.2, 'columns, not rows')] },
    { test: (p, { full, opts }) => !full && opts[p] === 'plane', hint: ({ A }) => [pnote(4.2, parNote(A))] },
    { test: (p, { opts }) => opts[p] === 'point', hint: () => [pnote(4.2, 'columns are not 0')] },
  ],
});

const rgReach = defineProbe<{ u: V2; w: V2; c: number }, V2>({
  id: 'linalg.range/make-reachable', concept: 'linalg.range', pattern: 'place-point', prompt: 'Slide b until A can reach it.', difficulty: 2,
  generate: (r) => until(() => ({ u: r.pick(US), w: r.pick(WS), c: r.pick([-3, -2, -1, 1, 2, 3]) }), ({ u, w, c }) => {
    const y = (c * u[1]) / u[0];
    return Math.abs(y) <= 3.5 && Math.abs(y * 2 - Math.round(y * 2)) < 1e-9 && outer(u, w).flat().every((x) => Math.abs(x) <= 4) && Math.abs(cross2(u, w)) > 0.5 && w[0] !== w[1] && inView(colv(outer(u, w), 0)) && inView(colv(outer(u, w), 1));
  }, { u: [1, 1], w: [1, 0], c: 2 }),
  scene: ({ u, w, c }) => mapScene(...arrowsOf(outer(u, w)), ...seg([c, -4], [c, 4], 'fixed', { dash: true, width: 2 }), { k: 'text', at: [c + 0.7, 3.5], text: `x = ${c}`, size: 16 },
    ...mx(outer(u, w), P0, { name: 'A', colRoles: ['x', 'y'] }), ptext(2.1, 'b = Ax ?')),
  widget: ({ u, c }) => ({ k: 'point', start: [c, (c * u[1]) / u[0] > 0 ? -3 : 3], snap: 0.5 }),
  truth: ({ u, c }) => [c, (c * u[1]) / u[0]],
  reveal: ({ u, c }) => [...lineThru([0, 0], u, 'truth', { width: 2.5 }), truthPoint([c, (c * u[1]) / u[0]], 'b')],
  hints: ({ u, w, c }) => {
    const y = (c * u[1]) / u[0];
    return [
      arrowsOf(outer(u, w)).map((el) => ring((el as Extract<El2, { k: 'arrow' }>).to, 0.35)),
      [pnote(2.8, 'outputs follow columns')],
      [{ k: 'segment', a: [c, y - 1.3], b: [c, y + 0.9], role: 'hint', width: 7 }],
      [...lineThru([0, 0], u, 'hint', { dash: true, width: 2 })],
    ];
  },
  misconceptions: [{ test: (p, { w, c }) => w[0] !== 0 && d2(p, [c, (c * w[1]) / w[0]]) < 0.3 && Math.abs(w[1] / w[0]) > 0, hint: () => [pnote(3.5, 'columns, not rows')] }],
});

// ═════════════ linalg.orthogonal-matrices ═════════════
const FLAG: V2[] = LSH.map((p) => sc(p, 1.6));
const orFrame = defineProbe<{ d: number }, { t: number; x: number; y: number }>({
  id: 'linalg.orthogonal-matrices/turn-frame', concept: 'linalg.orthogonal-matrices', pattern: 'place-frame', prompt: 'Where does Q turn the frame?', difficulty: 2,
  generate: (r) => { const d = r.pick([30, 45, 60, 90, 120, 135, 150, 180]); return { d: d === 180 ? 180 : d * r.sign() }; },
  scene: ({ d }) => mapScene({ k: 'body', pose: { t: 0, x: 0, y: 0 }, shape: FLAG, role: 'fixed', opacity: 0.6 }, { k: 'frame', pose: { t: 0, x: 0, y: 0 }, role: 'fixed', len: 1 },
    ...mx(rot2(d * DEG), P0, { name: 'Q', colRoles: ['x', 'y'] }), ptext(2.1, 'QᵀQ = I')),
  widget: () => ({ k: 'frame', start: { t: 0, x: 0, y: 0 }, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ d }) => ({ t: d * DEG, x: 0, y: 0 }),
  reveal: ({ d }) => [{ k: 'body', pose: { t: d * DEG, x: 0, y: 0 }, shape: FLAG, role: 'truth', opacity: 0.5 }, truthFrame({ t: d * DEG, x: 0, y: 0 }, 'Q')],
  hints: ({ d }) => {
    const t = d * DEG, s = d > 0 ? 1 : -1;
    return [
      [cellBox(P0, 0, 0, 1, 0), note([P0[0] + 0.4, P0[1] - 1.7], 'new x-axis')],
      [{ k: 'arc', c: [0, 0], r: 1.6, a0: 0, a1: s * 0.6, role: 'hint', label: s > 0 ? 'counter-clockwise' : 'clockwise' }],
      [{ k: 'arc', c: [0, 0], r: 2.2, a0: t - s * 25 * DEG, a1: t + s * 15 * DEG, wedge: true, role: 'hint' }],
      [arrow([0, 0], polar(1.5, t), 'hint', 'col 1')],
    ];
  },
  misconceptions: [{ test: (p, { d }) => Math.abs(d) !== 180 && angleDiff(p.t, -d * DEG) < 10 * DEG, hint: () => [pnote(2.8, 'read the column')] }],
});

// Q⁻¹ = Qᵀ: undo Q by its transpose. Entries 0.6/0.8 keep the numbers short; the answer x has the same length as y.
const OR_CS: V2[] = [[0.6, 0.8], [0.8, 0.6], [-0.6, 0.8], [-0.8, 0.6], [0.6, -0.8], [0.8, -0.6], [0, 1], [0, -1]];
const orQ = (cs: V2, refl: boolean): M2 => (refl ? [[cs[0], cs[1]], [cs[1], -cs[0]]] : [[cs[0], -cs[1]], [cs[1], cs[0]]]);
const orUndo = defineProbe<{ cs: V2; refl: boolean; x: V2; start: V2 }, V2>({
  id: 'linalg.orthogonal-matrices/undo-with-transpose', concept: 'linalg.orthogonal-matrices', pattern: 'place-vector', prompt: 'Which arrow does Q send onto y?', difficulty: 2,
  generate: (r) => {
    const g = until(() => ({ cs: r.pick(OR_CS), refl: r() < 0.35, x: [r.int(-3, 3), r.int(-3, 3)] as V2 }), ({ cs, refl, x }) => {
      const y = ap(orQ(cs, refl), x);
      // x off the axes, so y is never just a stretched column of Q
      return x[0] !== 0 && x[1] !== 0 && len(x) >= 1.4 && len(x) <= 3.2 && inView(y, 4.4, 3.3) && d2(x, y) > 0.8 && (refl || d2(ap(orQ(cs, refl), y), x) > 0.8);
    }, { cs: [0.6, 0.8], refl: false, x: [2, 1] });
    const y = ap(orQ(g.cs, g.refl), g.x);
    const start = ([[1, -2], [-2, -1], [2, 2], [-1, 2]] as V2[]).find((c) => d2(c, g.x) > 1 && d2(c, y) > 0.8) ?? [1, -2];
    return { ...g, start };
  },
  scene: ({ cs, refl, x }) => {
    const Q = orQ(cs, refl), y = ap(Q, x);
    return mapScene(...arrowsOf(Q, ['Qe₁', 'Qe₂']), arrow([0, 0], y, 'accent', 'y'), ...mx(Q, P0, { name: 'Q', colRoles: ['x', 'y'] }), ...mx(colMx(y.map((v) => Number(v.toFixed(2)))), P1, { name: 'y' }),
      ptext(2.1, 'Qx = y'), ptext(2.8, 'x = ?', 'accent'));
  },
  widget: ({ start }) => ({ k: 'vector', from: [0, 0], start, snap: 0.5 }),
  truth: ({ x }) => x,
  reveal: ({ cs, refl, x }) => {
    const y = ap(orQ(cs, refl), x);
    return [{ k: 'circle', c: [0, 0], r: len(y), role: 'truth', dash: true }, truthArrow([0, 0], x, 'x = Qᵀy'), truthText(PT(3.5), 'same length', 18)];
  },
  hints: ({ cs, refl, x }) => {
    const Q = orQ(cs, refl), y = ap(Q, x);
    return [
      [ring(y, 0.35), cellBox(P0, 0, 0, 1, 1)],
      [pnote(3.5, 'Q⁻¹ = Qᵀ')],
      [{ k: 'circle', c: [0, 0], r: len(y), role: 'hint', dash: true }, pnote(4.2, 'length is kept')],
      [pnote(4.9, `x₁ = col 1 · y`), cellBox(P0, 0, 0, 1, 0)],
    ];
  },
  misconceptions: [
    { test: (p, { cs, refl, x }) => { const Q = orQ(cs, refl); return d2(ap(Q, ap(Q, x)), x) > 0.5 && d2(p, ap(Q, ap(Q, x))) < 0.3; }, hint: () => [pnote(5.6, 'undo Q, not again')] },
    { test: (p, { cs, refl, x }) => d2(p, ap(orQ(cs, refl), x)) < 0.3, hint: () => [pnote(5.6, 'Q moves x')] },
  ],
});

type OK4 = 'ortho' | 'long' | 'skew' | 'short' | 'both';
const orCols = (kd: OK4, phi: number, refl: boolean): [V2, V2] => {
  const u = polar(1, phi), p = perp2(u);
  switch (kd) {
    case 'ortho': return [u, refl ? sc(p, -1) : p];
    case 'long': return [sc(u, 1.5), sc(p, 1.5)];
    case 'skew': return [u, polar(1, phi + 60 * DEG)];
    case 'short': return [u, sc(p, 0.55)];
    case 'both': return [sc(u, 1.4), polar(0.7, phi + 50 * DEG)];
  }
};
const orPick = defineProbe<{ phi: number; refl: boolean; opts: OK4[] }, number>({
  id: 'linalg.orthogonal-matrices/pick-columns', concept: 'linalg.orthogonal-matrices', pattern: 'pick-picture', prompt: 'Which columns make an orthogonal Q?', difficulty: 2,
  generate: (r) => ({ phi: r.int(0, 11) * 30 * DEG, refl: r() < 0.3, opts: r.shuffle<OK4>(['ortho', ...r.shuffle<OK4>(['long', 'skew', 'short', 'both']).slice(0, 3)]) }),
  scene: () => scene2([-6, -3, 6, 3], { k: 'grid', step: 1, role: 'fixed' }, { k: 'circle', c: [0, 0], r: 1, role: 'fixed', dash: true },
    arrow([0, 0], [1, 0], 'x', 'e₁'), arrow([0, 0], [0, 1], 'y', 'e₂'), { k: 'text', at: [0, 2.4], text: 'QᵀQ = I', size: 22 }),
  widget: ({ phi, refl, opts }) => ({
    k: 'choice', options: opts.map((o) => { const [c1, c2] = orCols(o, phi, refl); return scene2([-1.9, -1.9, 1.9, 1.9], { k: 'circle', c: [0, 0], r: 1, role: 'fixed', dash: true }, arrow([0, 0], c1, 'x'), arrow([0, 0], c2, 'y')); }),
  }),
  truth: ({ opts }) => opts.indexOf('ortho'),
  reveal: () => [{ k: 'circle', c: [0, 0], r: 1, role: 'truth' }, truthText([3.8, -1.2], 'unit and ⊥')],
  hints: () => [
    [{ k: 'circle', c: [0, 0], r: 1, role: 'hint' }, note([3.8, 1.2], 'length 1 each')],
    [{ k: 'polyline', pts: [[0.25, 0], [0.25, 0.25], [0, 0.25]], role: 'hint', width: 2 }, note([3.8, 0.4], 'right angle between')],
    [note([3.8, -0.4], 'both rules')],
    [note([-3.8, -1.2], 'like e₁, e₂')],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'long' || opts[p] === 'short', hint: () => [note([-3.8, 1.2], 'length must be 1')] },
    { test: (p, { opts }) => opts[p] === 'skew', hint: () => [note([-3.8, 1.2], 'need a right angle')] },
    { test: (p, { opts }) => opts[p] === 'both', hint: () => [note([-3.8, 1.2], 'neither rule holds')] },
  ],
});

// ═════════════ linalg.symmetric / skew-symmetric (3×3 fill-ins) ═════════════
const S_AT: V2 = [-1.5, 1.4], SW = 1.0, SH3 = 0.8;
const sCell = (i: number, j: number) => cellC(S_AT, i, j, SW, SH3);
const OFF: [number, number][] = [[0, 1], [0, 2], [1, 2], [1, 0], [2, 0], [2, 1]];
const fill3 = (A: M2, i: number, j: number, label: string, rule: string) => scene2([-5, -2.8, 5, 2.8],
  ...mx(A.map((row, a) => row.map((v, b) => (a === i && b === j ? '?' : v))), S_AT, { name: label, w: SW, h: SH3, cell: (a, b) => (a === i && b === j ? 'accent' : undefined) }),
  { k: 'text', at: [3.4, 0.2], text: rule, size: 22 });
const diagHint = (txt: string): El2[] => [{ k: 'segment', a: plus(sCell(0, 0), [-0.4, 0.3]), b: plus(sCell(2, 2), [0.4, -0.3]), role: 'hint', width: 2, dash: true }, note([-3.4, 1.0], txt)];

const symFill = defineProbe<{ A: M2; i: number; j: number }, number>({
  id: 'linalg.symmetric/fill-missing', concept: 'linalg.symmetric', pattern: 'set-value', prompt: 'Which number keeps A symmetric?', difficulty: 1,
  generate: (r) => {
    const v = r.shuffle([1, 2, 3, 4, 5, 6, 7, 8, 9]);
    const A: M2 = [[v[0]!, v[3]!, v[4]!], [v[3]!, v[1]!, v[5]!], [v[4]!, v[5]!, v[2]!]];
    const [i, j] = r.pick(OFF);
    return { A, i, j };
  },
  scene: ({ A, i, j }) => fill3(A, i, j, 'A', 'A = Aᵀ'),
  widget: () => ({ k: 'value', min: 0, max: 9, step: 1, display: 'slider', start: 0 }),
  truth: ({ A, i, j }) => e(A, i, j),
  reveal: ({ A, i, j }) => [truthText(sCell(i, j), n(e(A, i, j))), ring(sCell(j, i), 0.42)],
  hints: ({ i, j }) => [
    [ring(sCell(i, j), 0.42)],
    diagHint('mirror line'),
    [nudge(sCell(i, j), plus(sCell(j, i), sc(unit(minus(sCell(i, j), sCell(j, i))), 0.35)))],
    [ring(sCell(j, i), 0.42)],
  ],
  misconceptions: [{ test: (p, { A, i, j }) => p !== e(A, i, j) && A[i]!.includes(p), hint: () => [note([0, -2.2], 'mirror across diagonal')] }],
});

type SymK = 'sym' | 'broken' | 'skew' | 'flip';
const isSym = (M: Mat) => maxAbsDiff(M, transpose(M)) < 1e-9;
const symWhich = defineProbe<{ base: M2; alt: number; opts: SymK[] }, number>({
  id: 'linalg.symmetric/which-symmetric', concept: 'linalg.symmetric', pattern: 'pick-picture', prompt: 'Which matrix equals its own transpose?', difficulty: 2,
  generate: (r) => {
    const v = r.shuffle([1, 2, 3, 4, 5, 6, 7, 8, 9]);
    const base: M2 = [[v[0]!, v[3]!, v[4]!], [v[3]!, v[1]!, v[5]!], [v[4]!, v[5]!, v[2]!]];
    return { base, alt: v[6]!, opts: r.shuffle<SymK>(['sym', 'broken', 'skew', 'flip']) };
  },
  scene: () => scene2([-5, -2.6, 5, 2.6],
    ...mx([['·', '·', '·'], ['·', '·', '·'], ['·', '·', '·']], [-1.2, 1.2], { w: 0.8, h: 0.6, role: 'fixed' }),
    { k: 'segment', a: [-1.1, 1.1], b: [1.1, -0.6], role: 'fixed', dash: true }, { k: 'text', at: [3.2, 0.3], text: 'A = Aᵀ', size: 22 }),
  widget: ({ base, alt, opts }) => ({
    k: 'choice', options: opts.map((o) => {
      let M: M2 = base.map((r) => [...r]);
      if (o === 'broken') M[2]![0] = alt;
      if (o === 'skew') M = base.map((r, i) => r.map((x, j) => (i > j ? -x : x)));
      if (o === 'flip') { M = [...base].reverse().map((r) => [...r]); if (isSym(M)) M[0]![1] = alt; }
      return scene2([-1.6, -1.3, 1.6, 1.3], ...mx(M, [-1.2, 0.9], { w: 0.8, h: 0.6 }));
    }),
  }),
  truth: ({ opts }) => opts.indexOf('sym'),
  reveal: () => [truthText([3.2, -0.5], 'mirror pairs match')],
  hints: () => {
    const c = (i: number, j: number) => cellC([-1.2, 1.2], i, j, 0.8, 0.6);
    const pairs: [number, number, Role, string][] = [[0, 1, 'x', 'p'], [0, 2, 'y', 'q'], [1, 2, 'z', 'r']];
    return [
      [note([0, -1.9], 'compare across diagonal')],
      pairs.map(([i, j]): El2 => { const u = unit(minus(c(j, i), c(i, j))); return { k: 'segment', a: plus(c(i, j), sc(u, 0.2)), b: plus(c(j, i), sc(u, -0.2)), role: 'hint', width: 2 }; }),
      [...pairs.flatMap(([i, j, role, t]): El2[] => [{ k: 'text', at: c(i, j), text: t, role, size: 18 }, { k: 'text', at: c(j, i), text: t, role, size: 18 }]),
        note([-3.4, 0.8], 'equal letters match')],
      [note([-3.4, 0.0], 'signs match too')],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'skew', hint: () => [note([-3.4, -0.8], 'skew: signs flip')] },
    { test: (p, { opts }) => opts[p] === 'broken', hint: () => [note([-3.4, -0.8], 'one pair differs')] },
    { test: (p, { opts }) => opts[p] === 'flip', hint: () => [note([-3.4, -0.8], 'rows reversed: no')] },
  ],
});

const skFill = defineProbe<{ A: M2; i: number; j: number }, number>({
  id: 'linalg.skew-symmetric/fill-missing', concept: 'linalg.skew-symmetric', pattern: 'set-value', prompt: 'Which number keeps A skew?', difficulty: 2,
  generate: (r) => {
    const v = r.shuffle([-4, -3, -2, -1, 1, 2, 3, 4]);
    const a = v[0]!, b = v[1]!, c = v[2]!;
    const A: M2 = [[0, a, b], [-a, 0, c], [-b, -c, 0]];
    const [i, j] = r.pick(OFF);
    return { A, i, j };
  },
  scene: ({ A, i, j }) => fill3(A, i, j, 'A', 'Aᵀ = −A'),
  widget: () => ({ k: 'value', min: -5, max: 5, step: 1, display: 'slider', start: -5 }),
  truth: ({ A, i, j }) => e(A, i, j),
  reveal: ({ A, i, j }) => [truthText(sCell(i, j), n(e(A, i, j))), ring(sCell(j, i), 0.42)],
  hints: ({ A, i, j }) => [
    [ring(sCell(i, j), 0.42)],
    diagHint('mirror, flip sign'),
    [nudge(sCell(i, j), plus(sCell(j, i), sc(unit(minus(sCell(i, j), sCell(j, i))), 0.35)))],
    [ring(sCell(j, i), 0.42), note([0, -2.2], `−(${n(e(A, j, i))})`)],
  ],
  misconceptions: [{ test: (p, { A, i, j }) => p === e(A, j, i), hint: () => [note([0, -2.2], 'flip the sign')] }],
});

const axisRot = (k: number, a: number) => (k === 0 ? rotX(a) : k === 1 ? rotY(a) : rotZ(a));
const skCross = defineProbe<{ k: number; s: number; v: V3 }, V3>({
  id: 'linalg.skew-symmetric/omega-cross', concept: 'linalg.skew-symmetric', pattern: 'place-point', prompt: 'Where does [ω] send v?', difficulty: 3,
  generate: (r) => {
    const k = r.int(0, 2), s = r.sign();
    const others = [0, 1, 2].filter((x) => x !== k);
    const [ca, cb] = until(() => [r.int(-1, 1), r.int(-1, 1)] as const, ([a, b]) => a !== 0 || b !== 0, [1, 0] as const);
    const v = [0, 0, 0];
    v[others[0]!] = ca; v[others[1]!] = cb; v[k] = r.pick([0, 0, 1]);
    return { k, s, v: v3(v) };
  },
  scene: ({ k, s, v }) => {
    const w = [0, 0, 0]; w[k] = s;
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.6, role: 'fixed' },
      { k: 'arrow3', from: [0, 0, 0], to: v3(w), role: 'accent', label: 'ω, |ω| = 1' },
      { k: 'arrow3', from: [0, 0, 0], to: v, role: 'given', label: 'v' },
      { k: 'text3', at: [-1.2, -1.2, 2.2], text: '[ω]v = ω × v' },
    ], { distance: 6.5, target: [0, 0, 0.3] });
  },
  // start off every labelled tip (v, ω) and off the lattice the answers live on
  widget: () => ({ k: 'point3', start: [0.5, 0.5, 1.5] }),
  tolerance: 0.25,
  truth: ({ k, s, v }) => { const w = [0, 0, 0]; w[k] = s; return v3(cross(w, v)); },
  reveal: ({ k, s, v }) => {
    const w = [0, 0, 0]; w[k] = s; const t = v3(cross(w, v));
    // v's tip circles ω; ω × v is the velocity of that tip: tangent to the circle, drawn at v and from the origin
    return [
      { k: 'path3', role: 'truth', closed: true, width: 1.5, pts: Array.from({ length: 36 }, (_, q) => v3(mulV(axisRot(k, (q * 10 * DEG)), v))) },
      { k: 'arrow3', from: v, to: v3(add(v, t)), role: 'truth', width: 1.5 },
      { k: 'arrow3', from: [0, 0, 0], to: t, role: 'truth', label: 'ω × v' },
    ];
  },
  hints: ({ k, s, v }) => {
    const w = [0, 0, 0]; w[k] = s;
    const t = v3(cross(w, v));
    return [
      [ring3(v, 0.25)],
      [{ k: 'path3', role: 'hint', pts: Array.from({ length: 9 }, (_, q) => v3(mulV(axisRot(k, (s * q * 70 * DEG) / 8), v))) }, note3(v3(scale(w, 1.8)), 'spin about ω')],
      [note3([1.2, 1.2, 1.8], '⊥ to ω and v')],
      [nudge3(v, v3(add(v, scale(t, 0.6))), 'tip moves')],
    ];
  },
  misconceptions: [{ test: (p, { k, s, v }) => { const w = [0, 0, 0]; w[k] = s; const t = cross(w, v); return Math.hypot(p[0] + t[0], p[1] + t[1], p[2] + t[2]) < 0.3; }, hint: () => [note3([1.2, 1.2, 2.4], 'ω first: right hand')] }],
});

// ═════════════ linalg.eigen ═════════════
const DIRS: V2[] = [[1, 0], [0, 1], [1, 1], [1, -1], [1, 2], [2, 1], [1, -2], [2, -1]];
const EIG_V: V2[] = [[1, 1], [1, -1], [1, 2], [2, 1], [1, -2], [2, -1]];
const EIG_W: V2[] = [[1, 0], [0, 1], [1, 1], [1, -1], [1, 2], [2, 1], [1, -2], [2, -1]];
const fromEig = (d1: V2, d2: V2, l1: number, l2: number): M2 => { const P = fromCols(d1, d2); return mul(mul(P, [[l1, 0], [0, l2]]), invOf(P)); };
/** The real eigen-directions of a 2×2 matrix with their eigenvalues (none when the eigenvalues are complex). */
function realEig(A: Mat): { v: V2; l: number }[] {
  const a = e(A, 0, 0), b = e(A, 0, 1), c = e(A, 1, 0), d = e(A, 1, 1), tr = a + d, disc = tr * tr - 4 * (a * d - b * c);
  if (disc < -1e-9) return [];
  const ls = disc < 1e-9 ? [tr / 2] : [(tr + Math.sqrt(disc)) / 2, (tr - Math.sqrt(disc)) / 2];
  return ls.map((l) => ({ l, v: Math.abs(b) > 1e-9 ? unit([b, l - a]) : Math.abs(c) > 1e-9 ? unit([l - d, c]) : (Math.abs(l - a) < 1e-9 ? [1, 0] : [0, 1]) as V2 }));
}
const eigFan = defineProbe<{ d1: V2; d2: V2; l1: number; l2: number; fan: number[] }, number>({
  id: 'linalg.eigen/no-turn', concept: 'linalg.eigen', pattern: 'set-angle', prompt: 'Which arrow does the map not turn?', difficulty: 2,
  cause: 2,
  generate: (r) => until(() => {
    const [i1, i2] = r.shuffle([0, 1, 2, 3, 4, 5, 6, 7]);
    const [l1, l2] = r.shuffle([2, 1.5, 0.5]);
    const d1 = DIRS[i1!]!, d2 = DIRS[i2!]!;
    const cands = r.shuffle(Array.from({ length: 12 }, (_, k) => k * 15 * DEG)).filter((a) => lineDiff(a, ang(d1)) > 20 * DEG && lineDiff(a, ang(d2)) > 20 * DEG);
    const others: number[] = [];
    for (const a of cands) if (others.length < 4 && others.every((b) => lineDiff(a, b) > 25 * DEG)) others.push(a);
    return { d1, d2, l1: l1!, l2: l2!, fan: others };
  }, ({ d1, d2, l1, l2, fan }) => {
    const A = fromEig(d1, d2, l1, l2);
    const all = [ang(d1), ang(d2), ...fan];
    return fan.length === 4 && lineDiff(ang(d1) + PI / 3, ang(d2)) > 12 * DEG && all.every((a) => len(ap(A, polar(1.5, a))) <= 3.8) && fan.every((a) => lineDiff(ang(ap(A, polar(1, a))), a) > 12 * DEG);
  }, { d1: [1, 0], d2: [1, 1], l1: 2, l2: 0.5, fan: [60, 105, 150, 30].map((d) => d * DEG) }),
  scene: ({ d1, d2, l1, l2, fan }, t) => {
    const A = fromEig(d1, d2, l1, l2);
    const dirs = [ang(d1), ang(d2), ...fan].map((a) => (a < 0 ? a + PI : a)).map((a) => (a >= PI - 1e-9 ? a - PI : a));
    return scene2([-5.8, -4, 5.8, 4], GRID,
      ...dirs.map((a) => arrow([0, 0], polar(1.5, a), 'fixed', undefined, { width: 2, dash: true })),
      ...dirs.map((a) => { const u = polar(1.5, a); return arrow([0, 0], plus(sc(u, 1 - t), sc(ap(A, u), t)), 'given', undefined, { width: 2.5 }); }),
      { k: 'text', at: [-4.3, 3.5], text: 'dashed = before', size: 16 });
  },
  widget: ({ fan }) => ({ k: 'angle', center: [0, 0], radius: 3.6, start: fan[0]!, snap: 5 * DEG }),
  truth: ({ d1 }) => ang(d1),
  judge: (p, { d1, d2 }) => { const er = Math.min(lineDiff(p, ang(d1)), lineDiff(p, ang(d2))); return { ok: er <= 8 * DEG, err: er }; },
  // the ×λ tags sit beside their lines (not on them), clear of the answer handle at radius 3.6
  reveal: ({ d1, d2, l1, l2 }) => [...lineThru([0, 0], d1, 'truth', { width: 2.5 }), ...lineThru([0, 0], d2, 'truth', { width: 2.5 }),
    truthText(plus(sc(unit(d1), 2.7), sc(perp2(unit(d1)), 0.45)), `× ${n(l1)}`, 18), truthText(plus(sc(unit(d2), -2.7), sc(perp2(unit(d2)), -0.45)), `× ${n(l2)}`, 18)],
  hints: ({ d1 }) => {
    const t = ang(d1);
    return [
      [note([-4.3, 2.8], 'pair each arrow')],
      [note([-4.3, 2.1], 'stays on line')],
      [{ k: 'arc', c: [0, 0], r: 3.6, a0: t - 22 * DEG, a1: t + 14 * DEG, wedge: true, role: 'hint' }],
      [...seg(sc(unit(d1), -3.8), sc(unit(d1), 3.8), 'hint', { dash: true, width: 2 })],
    ];
  },
  misconceptions: [{
    test: (p, { d1, d2, l1, l2, fan }) => { const A = fromEig(d1, d2, l1, l2); return fan.some((a) => lineDiff(p, ang(ap(A, polar(1, a)))) < 6 * DEG && lineDiff(p, a) > 10 * DEG); },
    hint: () => [note([-4.3, -3.4], 'match input to output')],
  }],
});

const eigStretch = defineProbe<{ A: M2; v: V2; lam: number }, number>({
  id: 'linalg.eigen/stretch-factor', concept: 'linalg.eigen', pattern: 'set-value', prompt: 'How much does A stretch v?', difficulty: 2,
  // v is never an axis (that would make λ a diagonal entry): either A = [[a, b], [b, a]] with v = (1, ±1),
  // or A = P·diag(λ, μ)·P⁻¹ built from v and a partner w with det[v w] = ±1, so every entry is a whole number
  // the target λ is drawn first, so every factor in −3..3 (but 0 and 1) comes up about as often
  generate: (r) => { const want = r.pick([-3, -2, -1, 2, 3]); return until(() => {
    if (r() < 0.3) { const a = r.int(-1, 2), b = r.pick([-2, -1, 1, 2]), v: V2 = r.pick([[1, 1], [1, -1]]); return { A: [[a, b], [b, a]] as M2, v, lam: a + b * v[1] }; }
    const v = r.pick(EIG_V), w = r.pick(EIG_W.filter((x) => Math.abs(cross2(v, x)) === 1));
    const lam = r.pick([-3, -2, -1, 1, 2, 3]), mu = r.pick([-2, -1, 0, 1, 2, 3].filter((x) => x !== lam));
    return { A: fromEig(v, w, lam, mu).map((row) => row.map((x) => Math.round(x * 1e6) / 1e6)), v, lam };
  }, ({ A, v, lam }) => lam === want && d2(colv(A, 0), v) > 0.4 && d2(colv(A, 1), v) > 0.4 && d2(colv(A, 0), sc(v, lam)) > 0.4 && d2(colv(A, 1), sc(v, lam)) > 0.4 && e(A, 0, 0) !== lam && e(A, 1, 1) !== lam && A.flat().every((x) => Math.abs(x) <= 4 && Number.isInteger(x))
    && inView(sc(v, lam)) && inView(colv(A, 0)) && inView(colv(A, 1)) && nz(colv(A, 0)) && nz(colv(A, 1)) && d2(colv(A, 0), colv(A, 1)) > 0.5, { A: [[3, -1], [2, 0]], v: [1, 1], lam: 2 }); },
  scene: ({ A, v }) => mapScene(...lineThru([0, 0], v, 'fixed', { dash: true, width: 2 }), ...arrowsOf(A).map((el) => ({ ...el, width: 2 }) as El2), arrow([0, 0], v, 'given', 'v'),
    ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ...mx(colMx(v), P1, { name: 'v' }), ptext(2.1, 'Av = λv'), ptext(2.8, 'λ = ?', 'accent')),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, display: 'slider', start: 0 }),
  // the arrow λv follows the slider: it lands on Av only at the right λ
  live: ({ v }, p) => (p === 0 ? [] : [arrow([0, 0], sc(v, p), 'pred', 'λv', { width: 2 })]),
  truth: ({ lam }) => lam,
  reveal: ({ A, v, lam }) => {
    const s = sc(colv(A, 0), v[0]);
    return [arrow([0, 0], s, 'truth', undefined, { width: 1.5, dash: true }), arrow(s, ap(A, v), 'truth', undefined, { width: 1.5, dash: true }),
      truthArrow([0, 0], ap(A, v), 'Av'), truthText(PT(3.5), `Av = ${n(lam)}v`)];
  },
  hints: ({ A, v, lam }) => {
    const s = sc(colv(A, 0), v[0]), t = ap(A, v);
    return [
      [ring(v, 0.35), pnote(3.5, 'find Av first')],
      [arrow([0, 0], s, 'hint', cf(v[0], 'a₁')), pnote(4.2, 'Av = v₁a₁ + v₂a₂')],
      [arrow(s, t, 'hint', cf(v[1], 'a₂')), pnote(4.9, lam > 0 ? 'same way as v' : 'opposite to v')],
      [mark(t, 'Av'), pnote(5.6, `Av = (${n(t[0])}, ${n(t[1])})`)],
    ];
  },
  misconceptions: [
    { test: (p, { lam }) => p === -lam, hint: () => [pnote(6.3, 'check the direction')] },
    { test: (p, { A, lam }) => p !== lam && (p === e(A, 0, 0) || p === e(A, 1, 1)), hint: () => [pnote(6.3, 'Av, not one entry')] },
    { test: (p, { v, lam }) => p !== lam && (p === lam * v[0] || p === lam * v[1]), hint: () => [pnote(6.3, 'compare Av with v')] },
  ],
});

// ═════════════ linalg.complex-eigen ═════════════
const ceLines = defineProbe<{ A: M2; cnt: number; opts: number[] }, number>({
  id: 'linalg.complex-eigen/unturned-lines', concept: 'linalg.complex-eigen', pattern: 'pick-picture', prompt: 'How many directions stay unturned?', difficulty: 2,
  cause: 1.5,
  generate: (r) => {
    const kind = r.pick(['rot', 'rot', 'shear', 'stretch', 'mirror']);
    let A: M2, cnt: number;
    if (kind === 'rot') { A = rot2(r.pick([45, 60, 90, 120, 135]) * r.sign() * DEG).map((row) => row.map((x) => x * r.pick([1, 1.2]))); cnt = 0; }
    else if (kind === 'shear') { const k = r.pick([1, -1]); A = r() < 0.5 ? [[1, k], [0, 1]] : [[1, 0], [k, 1]]; cnt = 1; }
    else if (kind === 'stretch') { A = r.pick<M2>([[[2, 0], [0, 0.5]], [[0.5, 0], [0, 1.5]], [[1.5, 0.5], [0.5, 1.5]], [[1.5, 0], [0, 2]]]); cnt = 2; }
    else { A = r.pick<M2>([[[1, 0], [0, -1]], [[-1, 0], [0, 1]], [[0, 1], [1, 0]]]); cnt = 2; }
    return { A, cnt, opts: r.shuffle([0, 1, 2]) };
  },
  scene: ({ A }, t) => { const At = lerpM(A, t); return mapScene(...warp(At, 'given', 0.28), quad(At, 'given'), ...arrowsOf(At, ['Ae₁', 'Ae₂']), ...mx(A, P0, { name: 'A' })); },
  widget: ({ opts }) => ({
    k: 'choice', options: opts.map((c) => scene2([-2.2, -1.6, 2.2, 1.6],
      ...(c === 0 ? [{ k: 'arc', c: [0, 0.2], r: 0.9, a0: 0.3, a1: 5.6, role: 'given' } as El2, arrow(polar(0.9, 5.3), plus([0, 0.2], polar(0.9, 5.6)), 'given', undefined, { width: 2 })]
        : c === 1 ? [{ k: 'segment', a: [-1.8, 0.2], b: [1.8, 0.2], role: 'given', width: 4 } as El2]
          : [{ k: 'segment', a: [-1.6, -0.6], b: [1.6, 1.0], role: 'given', width: 4 } as El2, { k: 'segment', a: [-1.6, 1.0], b: [1.6, -0.6], role: 'given', width: 4 } as El2]),
      { k: 'text', at: [0, -1.3], text: c === 0 ? 'none' : c === 1 ? 'one line' : 'two lines', size: 18 })),
  }),
  truth: ({ cnt, opts }) => opts.indexOf(cnt),
  // two lines / one line: draw each unturned line with its stretch; none: every arrow turns by the same angle
  reveal: ({ A, cnt }) => {
    const txt = truthText(PT(2.2), cnt === 0 ? 'none: λ complex' : cnt === 1 ? 'one line' : 'two lines');
    if (cnt === 0) {
      const th = ang(colv(A, 0));
      return [txt, ...[0, 1, 2, 3].flatMap((k) => { const u = polar(2, k * PI / 2); return [arrow([0, 0], u, 'truth', undefined, { width: 1.5, dash: true }), arrow([0, 0], ap(A, u), 'truth', undefined, { width: 2.5 })]; }),
        { k: 'arc', c: [0, 0], r: 1.1, a0: 0, a1: th, role: 'truth', label: `all turn ${deg(Math.round(th / DEG))}` }];
    }
    return [txt, ...realEig(A).flatMap(({ v, l }, k): El2[] => [...lineThru([0, 0], v, 'truth', { width: 2.5 }),
      truthText(plus(sc(v, k ? -2.7 : 2.7), sc(perp2(v), k ? -0.45 : 0.45)), `× ${n(l)}`, 18)])];
  },
  hints: ({ A }) => {
    const tr = trace(A), dt = det(A), roles: Role[] = ['x', 'y', 'z', 'hint'];
    return [
      [ring(colv(A, 0), 0.4)],
      [pnote(2.2, 'any arrow unturned?')],
      [pnote(2.9, `λ² − ${n(tr)}λ + ${n(dt)} = 0`)],
      // H4: four test arrows (dashed) and their images (solid), each pair in one colour
      [0, 45, 90, 135].flatMap((d, k) => { const u = polar(1.6, d * DEG); return [arrow([0, 0], u, roles[k]!, undefined, { width: 1.5, dash: true }), arrow([0, 0], ap(A, u), roles[k]!, undefined, { width: 2.5 })]; })
        .concat([pnote(4.3, 'pairs share a colour')]),
    ];
  },
  misconceptions: [
    { test: (p, { cnt, opts }) => cnt === 0 && opts[p] !== 0, hint: () => [pnote(3.6, 'every arrow turns')] },
    { test: (p, { cnt, opts }) => cnt === 1 && opts[p] === 2, hint: () => [pnote(3.6, 'shear keeps one')] },
    { test: (p, { cnt, opts }) => cnt === 2 && opts[p] === 0, hint: () => [pnote(3.6, 'some arrows stay')] },
  ],
});

const C0: V2 = [3, 0], L0: V2 = [-4, 0];
const ceAngle = defineProbe<{ d: number }, number>({
  id: 'linalg.complex-eigen/eigen-angle', concept: 'linalg.complex-eigen', pattern: 'set-angle', prompt: 'Where is the eigenvalue on the circle?', difficulty: 3,
  generate: (r) => ({ d: r.pick([30, 45, 60, 90, 120, 135]) * r.sign() }),
  scene: ({ d }) => scene2([-7.2, -3.6, 7.2, 3.6],
    ...axesAt(L0, 2.4), arrow(L0, plus(L0, [2, 0]), 'fixed', 'e₁', { width: 2.5 }), arrow(L0, plus(L0, polar(2, d * DEG)), 'given', 'Ae₁'),
    { k: 'arc', c: L0, r: 0.8, a0: 0, a1: d * DEG, role: 'accent', label: deg(d) }, { k: 'text', at: [-4, 3.1], text: `A: turn ${deg(d)}`, size: 18 },
    { k: 'segment', a: [C0[0] - 3.2, 0], b: [C0[0] + 3.4, 0], role: 'fixed', width: 1.5 }, { k: 'segment', a: [C0[0], -3.2], b: [C0[0], 3.2], role: 'fixed', width: 1.5 },
    { k: 'text', at: [C0[0] + 3.6, -0.35], text: 'Re', size: 16 }, { k: 'text', at: [C0[0] + 0.4, 3.2], text: 'Im', size: 16 },
    { k: 'circle', c: C0, r: 2.5, role: 'fixed', dash: true }, dotP(plus(C0, [2.5, 0]), 'fixed', '1', 5), { k: 'text', at: [C0[0] + 2.6, 2.9], text: 'λ = ?', size: 20 }),
  widget: () => ({ k: 'angle', center: C0, radius: 2.5, start: PI, snap: 5 * DEG }),
  truth: ({ d }) => Math.abs(d) * DEG,
  judge: (p, { d }) => { const er = Math.min(angleDiff(p, d * DEG), angleDiff(p, -d * DEG)); return { ok: er <= 8 * DEG, err: er }; },
  reveal: ({ d }) => [truthPoint(plus(C0, polar(2.5, d * DEG)), 'eⁱᶿ'), truthPoint(plus(C0, polar(2.5, -d * DEG)), 'e⁻ⁱᶿ')],
  hints: ({ d }) => {
    const t = d * DEG, s = Math.sign(d);
    return [
      [ring(plus(L0, polar(0.8, t / 2)), 0.35)],
      [note([C0[0], -3.1], 'λ = cos θ ± i sin θ')],
      [{ k: 'arc', c: C0, r: 2.5, a0: t - s * 25 * DEG, a1: t + s * 15 * DEG, wedge: true, role: 'hint' }],
      // H4: up (or down, the same half as the H3 wedge) from cos θ to the circle
      [mark([C0[0] + 2.5 * Math.cos(t), 0], 'cos θ'), { k: 'segment', a: [C0[0] + 2.5 * Math.cos(t), 0], b: [C0[0] + 2.5 * Math.cos(t), 2.1 * Math.sin(t)], role: 'hint', dash: true }],
    ];
  },
  misconceptions: [{ test: (p) => angleDiff(p, 0) < 10 * DEG || angleDiff(p, PI) < 10 * DEG, hint: () => [note([C0[0], -3.1], 'not real: it turns')] }],
});

// ═════════════ linalg.trace ═════════════
const trRot = defineProbe<{ d: number }, number>({
  id: 'linalg.trace/rotation-trace', concept: 'linalg.trace', pattern: 'set-value', prompt: 'What is the trace of this turn?', difficulty: 2,
  generate: (r) => ({ d: r.pick([30, 45, 60, 90, 120, 135, 150]) * r.sign() }),
  scene: ({ d }) => { const t = d * DEG; return scene2([-2.7, -1.6, 2.7, 1.6], { k: 'grid', step: 0.5, role: 'fixed' }, { k: 'circle', c: [0, 0], r: 1, role: 'fixed', dash: true },
    arrow([0, 0], [1, 0], 'fixed', 'e₁', { width: 2, dash: true }), arrow([0, 0], [0, 1], 'fixed', 'e₂', { width: 2, dash: true }),
    arrow([0, 0], polar(1, t), 'x', 'Re₁'), arrow([0, 0], polar(1, t + PI / 2), 'y', 'Re₂'),
    { k: 'arc', c: [0, 0], r: 0.35, a0: 0, a1: t, role: 'accent', label: deg(d) }, { k: 'text', at: [-1.9, 1.35], text: 'tr R = ?', size: 20 }); },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.05, display: 'slider', start: -2 }),
  tolerance: 0.1,
  truth: ({ d }) => trace(rot2(d * DEG)),
  reveal: ({ d }) => { const c = Math.cos(d * DEG); return [{ k: 'segment', a: [0, -0.04], b: [c, -0.04], role: 'truth', width: 5 }, { k: 'segment', a: [-0.04, 0], b: [-0.04, c], role: 'truth', width: 5 }, truthText([1.8, -1.35], `2cos θ = ${n(2 * c)}`)]; },
  hints: ({ d }) => {
    const t = d * DEG, c = Math.cos(t), a = polar(1, t), b = polar(1, t + PI / 2);
    return [
      [ring(a, 0.15), ring(b, 0.15)],
      [{ k: 'segment', a, b: [a[0], 0], role: 'hint', dash: true, width: 2 }, { k: 'segment', a: b, b: [0, b[1]], role: 'hint', dash: true, width: 2 }, note([-1.9, -1.0], 'x of Re₁')],
      [note([1.8, -1.35], Math.abs(c) < 1e-9 ? 'trace near 0' : c > 0 ? 'trace > 0' : 'trace < 0')],
      [mark([c, 0], n(c)), mark([0, c], n(c))],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => Math.abs(Math.cos(d * DEG)) > 0.1 && Math.abs(p - Math.cos(d * DEG)) < 0.08, hint: () => [note([-1.9, -1.35], 'add both diagonals')] },
    { test: (p) => Math.abs(p - 2) < 0.08, hint: () => [note([-1.9, -1.35], 'it turned')] },
  ],
});

/** Reveal panel: A with its diagonal boxed, and two stacks on a number line, a₁₁ + a₂₂ and λ₁ + λ₂, ending at the same place. */
function traceBars(A: Mat, l1: number, l2: number): El2[] {
  const at: V2 = [6.0, -0.9], o = 8.4, k = 0.35, X = (v: number) => o + k * v, a = e(A, 0, 0), dd = e(A, 1, 1), t = a + dd;
  const hop = (from: number, to: number, y: number, role: Role, label: string): El2[] => (Math.abs(to - from) < 1e-9 ? [] : [arrow([X(from), y], [X(to), y], role, label, { width: 3 })]);
  return [
    ...mx(A, at, { name: 'A', role: 'truth' }), cellBox(at, 0, 0, 0, 0, 'truth'), cellBox(at, 1, 1, 1, 1, 'truth'),
    { k: 'segment', a: [6.0, -3.0], b: [10.4, -3.0], role: 'fixed', width: 1.5 }, { k: 'segment', a: [o, -3.15], b: [o, -2.85], role: 'fixed', width: 1.5 }, { k: 'text', at: [o, -3.4], text: '0', size: 13 },
    ...hop(0, a, -2.35, 'x', 'a₁₁'), ...hop(a, t, -2.35, 'y', 'a₂₂'),
    ...hop(0, l1, -2.75, 'truth', 'λ₁'), ...hop(l1, t, -2.75, 'truth', 'λ₂'),
    { k: 'segment', a: [X(t), -3.6], b: [X(t), -2.0], role: 'truth', dash: true, width: 1.5 }, { k: 'text', at: [X(t), -3.8], text: n(t), role: 'truth', size: 14 },
  ];
}
const trEig = defineProbe<{ d1: V2; d2: V2; l1: number; l2: number }, number>({
  id: 'linalg.trace/sum-of-stretches', concept: 'linalg.trace', pattern: 'set-value', prompt: 'What is the trace of A?', difficulty: 2,
  generate: (r) => until(() => {
    const [i1, i2] = r.shuffle([2, 3, 4, 5, 6, 7, 0, 1]);
    const [l1, l2] = r.shuffle([-2, -1, 0.5, 1.5, 2, 2.5]);
    return { d1: DIRS[i1!]!, d2: DIRS[i2!]!, l1: l1!, l2: l2! };
  }, ({ d1, d2, l1, l2 }) => lineDiff(ang(d1), ang(d2)) > 30 * DEG && Math.abs(cross2(d1, d2)) === 1 && l1 * l2 !== l1 + l2, { d1: [1, 1], d2: [1, 2], l1: 2, l2: -1 }),
  scene: ({ d1, d2, l1, l2 }) => { const v1 = sc(unit(d1), 1.2), v2 = sc(unit(d2), 1.2); return mapScene(
    ...lineThru([0, 0], d1, 'fixed', { dash: true, width: 1.5 }), ...lineThru([0, 0], d2, 'fixed', { dash: true, width: 1.5 }),
    arrow([0, 0], sc(v1, l1), 'x', 'Av₁'), arrow([0, 0], sc(v2, l2), 'y', 'Av₂'),
    arrow([0, 0], v1, 'fixed', 'v₁', { width: 2 }), arrow([0, 0], v2, 'fixed', 'v₂', { width: 2 }),
    ptext(0.4, 'tr A = ?')); },
  widget: () => ({ k: 'value', min: -5, max: 6, step: 0.5, display: 'slider', start: -5 }),
  truth: ({ l1, l2 }) => l1 + l2,
  // the reveal shows the matrix behind the picture: its diagonal adds up to the same number as the two stretches
  reveal: ({ d1, d2, l1, l2 }) => [truthText(PT(1.1), `λ₁ + λ₂ = ${n(l1 + l2)}`), ...traceBars(fromEig(d1, d2, l1, l2), l1, l2)],
  hints: ({ d1, d2, l1, l2 }) => {
    const s = l1 + l2, lo = s - 1.5;
    return [
      [ring(sc(unit(d1), 1.2 * l1), 0.35), ring(sc(unit(d2), 1.2 * l2), 0.35)],
      [pnote(1.8, 'trace = λ₁ + λ₂')],
      [pnote(2.5, `between ${n(lo)} and ${n(lo + 2.5)}`)],
      [note(plus(sc(unit(d1), 1.2 * l1), [0.3, -0.45]), `×${n(l1)}`), note(plus(sc(unit(d2), 1.2 * l2), [0.3, -0.45]), `×${n(l2)}`)],
    ];
  },
  misconceptions: [{ test: (p, { l1, l2 }) => p === l1 * l2, hint: () => [pnote(3.2, 'add, not multiply')] }],
});

// tr A = λ₁ + λ₂ used forwards: read the trace off A's diagonal, take away the stretch you can see, and place Av₂.
const trOther = defineProbe<{ d1: V2; d2: V2; l1: number; l2: number }, V2>({
  id: 'linalg.trace/other-stretch', concept: 'linalg.trace', pattern: 'place-point', prompt: 'Use the trace: where does Av₂ land?', difficulty: 3,
  generate: (r) => until(() => {
    const [d1, d2] = r.shuffle(DIRS.slice()).slice(0, 2) as [V2, V2];
    const [l1, l2] = r.shuffle([-3, -2, -1, 1, 2, 3]);
    return { d1, d2, l1: l1!, l2: l2! };
  }, ({ d1, d2, l1, l2 }) => {
    const A = fromEig(d1, d2, l1, l2), t = sc(d2, l2);
    // v₂ is never an axis arrow, so Av₂ is not just a column of A to copy
    return d2[0] !== 0 && d2[1] !== 0 && l1 !== 1 && Math.abs(cross2(d1, d2)) === 1 && lineDiff(ang(d1), ang(d2)) > 30 * DEG && l1 + l2 !== 0 && inView(sc(d1, l1), 4.4, 3.3) && inView(t, 4.4, 3.3)
      && d2v(t, sc(d1, l1)) > 0.8 && d2v(t, d2) > 0.8 && A.flat().every((x) => Math.abs(x - Math.round(x)) < 1e-9 && Math.abs(x) <= 6);
  }, { d1: [1, 1], d2: [1, 2], l1: 2, l2: -1 }),
  scene: ({ d1, d2, l1, l2 }) => mapScene(
    ...lineThru([0, 0], d1, 'fixed', { dash: true, width: 1.5 }), ...lineThru([0, 0], d2, 'fixed', { dash: true, width: 1.5 }),
    arrow([0, 0], sc(d1, l1), 'x', 'Av₁'), arrow([0, 0], d1, 'fixed', 'v₁', { width: 2 }), arrow([0, 0], d2, 'accent', 'v₂', { width: 2.5 }),
    ...mx(fromEig(d1, d2, l1, l2).map((row) => row.map((x) => Math.round(x))), P0, { name: 'A' }), ptext(2.1, 'Av₂ = ?', 'accent')),
  widget: ({ d2, l2 }) => ({ k: 'point', start: ([[-4, -3], [4, -3], [-4, 3]] as V2[]).find((c) => d2v(c, sc(d2, l2)) > 1.5) ?? [-4, -3], snap: 0.5 }),
  truth: ({ d2, l2 }) => sc(d2, l2),
  reveal: ({ d1, d2, l1, l2 }) => {
    const A = fromEig(d1, d2, l1, l2), t = trace(A);
    return [truthArrow([0, 0], sc(d2, l2), 'Av₂'), truthPoint(sc(d2, l2)), cellBox(P0, 0, 0, 0, 0, 'truth'), cellBox(P0, 1, 1, 1, 1, 'truth'),
      truthText(PT(2.8), `tr A = ${n(t)}`, 18), truthText(PT(3.5), `λ₂ = ${n(t)} − ${fmtP(l1)} = ${n(l2)}`, 18)];
  },
  hints: ({ d1, d2, l1, l2 }) => {
    const t = l1 + l2;
    return [
      [cellBox(P0, 0, 0, 0, 0), cellBox(P0, 1, 1, 1, 1), ring(sc(d1, l1), 0.35)],
      [pnote(2.8, 'tr A = λ₁ + λ₂'), note(plus(sc(d1, l1), [0.35, -0.45]), `λ₁ = ${n(l1)}`)],
      [...lineThru([0, 0], d2, 'hint', { width: 2 }), pnote(3.5, 'Av₂ = λ₂v₂')],
      [pnote(4.2, `λ₂ = ${n(t)} − ${fmtP(l1)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { d2, l1 }) => d2v(p, sc(d2, l1)) < 0.3, hint: () => [pnote(4.9, 'that is λ₁')] },
    { test: (p, { d2, l1, l2 }) => d2v(p, sc(d2, l1 + l2)) < 0.3, hint: () => [pnote(4.9, 'take away λ₁')] },
    { test: (p, { d2, l1, l2 }) => d2v(p, sc(d2, l2 + 2 * l1)) < 0.3, hint: () => [pnote(4.9, 'subtract, not add')] },
    { test: (p, { d2 }) => d2v(p, d2) < 0.3, hint: () => [pnote(4.9, 'A stretches v₂')] },
  ],
});

// ═════════════ linalg.quadratic-forms ═════════════
type QT = 'bowl' | 'dome' | 'saddle' | 'trough';
// The cards are the four shapes with their axes along the grid; the reveal draws xᵀAx turned the same way
// (A's eigen-axes along the grid, the larger eigenvalue along x), so it looks like the card it matches.
const QSHAPE: Record<QT, (x: number, y: number) => number> = { bowl: (x, y) => x * x + y * y, dome: (x, y) => -(x * x + y * y), saddle: (x, y) => x * x - y * y, trough: (x) => x * x };
/** xᵀAx seen along A's eigen-axes: λ_big·x² + λ_small·y². */
const qAxes = (A: Mat) => { const { values } = symEig(A), lb = Math.max(...values), ls = Math.min(...values); return (x: number, y: number) => lb * x * x + ls * y * y; };
const qfPick = defineProbe<{ A: M2; ty: QT; opts: QT[] }, number>({
  id: 'linalg.quadratic-forms/pick-surface', concept: 'linalg.quadratic-forms', pattern: 'pick-picture', prompt: 'Which surface is z = xᵀAx?', difficulty: 2,
  generate: (r) => {
    const ty = r.pick<QT>(['bowl', 'dome', 'saddle', 'trough']);
    const pd = () => until(() => [[r.int(1, 3), 0], [0, r.int(1, 3)]].map((row) => [...row]), () => true, [[1, 0], [0, 1]]);
    let A: M2;
    if (ty === 'bowl' || ty === 'dome') {
      const B = until(() => { const b = r.int(-1, 1), P = pd(); P[0]![1] = b; P[1]![0] = b; return P; }, (P) => det(P) >= 1, [[2, 1], [1, 2]]);
      A = ty === 'bowl' ? B : B.map((row) => row.map((x) => -x));
    } else if (ty === 'saddle') A = until(() => { const b = r.int(-2, 2); return [[r.int(-2, 2), b], [b, r.int(-2, 2)]]; }, (P) => det(P) <= -1, [[1, 2], [2, 1]]);
    else A = r.pick<M2>([[[1, 1], [1, 1]], [[1, -1], [-1, 1]], [[4, 2], [2, 1]], [[1, 2], [2, 4]], [[2, 0], [0, 0]], [[0, 0], [0, 1]]]);
    return { A, ty, opts: r.shuffle<QT>(['bowl', 'dome', 'saddle', 'trough']) };
  },
  scene: ({ A }) => scene2([-5, -2.6, 5, 2.6], ...mx(A, [-0.8, 0.9]), { k: 'text', at: [0, 1.8], text: 'z = xᵀAx', size: 22 }),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-2.3, -2, 2.3, 2], ...wire(QSHAPE[o], [0, -0.1], 1.1, 'given'))) }),
  truth: ({ ty, opts }) => opts.indexOf(ty),
  reveal: ({ A }) => {
    const c: V2 = [3.6, -1.75], q = qOf(A);
    const dots = Array.from({ length: 8 }, (_, k): El2 => { const u = polar(1, (k * PI) / 4), v = q(u[0], u[1]);
      return { k: 'point', at: plus(c, sc(u, 0.6)), role: Math.abs(v) < 1e-9 ? 'fixed' : v > 0 ? 'truth' : 'accent', size: 6, ...(Math.abs(v) < 1e-9 ? {} : { label: v > 0 ? '+' : '−' }) }; });
    return [...wire(qAxes(A), [0, -1.65], 0.55, 'truth'), truthText([-2.6, -2.3], 'turned to axes', 15),
      { k: 'circle', c, r: 0.6, role: 'fixed', dash: true }, ...dots, truthText([3.6, -0.85], 'sign of xᵀAx', 15)];
  },
  hints: ({ A }) => {
    const a = e(A, 0, 0), b = e(A, 0, 1), d = e(A, 1, 1);
    return [
      [ring(cellC([-0.8, 0.9], 0, 0), 0.35), note([-3.2, 0.6], `x-axis: ${n(a)}`)],
      [note([-3.2, -0.2], `y-axis: ${n(d)}`)],
      [note([3.2, 0.6], `(1, 1): ${n(a + 2 * b + d)}`), note([3.2, -0.2], `(1, −1): ${n(a - 2 * b + d)}`)],
      [note([-3.2, -1.0], `det = ${n(a * d - b * b)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { ty, opts }) => ty === 'saddle' && opts[p] !== 'saddle', hint: () => [note([-3.2, -1.7], 'off-diagonal matters')] },
    { test: (p, { ty, opts }) => ty === 'trough' && opts[p] === 'bowl', hint: () => [note([-3.2, -1.7], 'one way stays flat')] },
  ],
});

const qfHeight = defineProbe<{ A: M2; x: V2 }, number>({
  id: 'linalg.quadratic-forms/value-at', concept: 'linalg.quadratic-forms', pattern: 'set-value', prompt: 'What is xᵀAx at this x?', difficulty: 2,
  generate: (r) => until(() => { const b = r.int(-2, 2); return { A: [[r.int(-2, 3), b], [b, r.int(-2, 3)]], x: [r.int(-2, 2), r.int(-2, 2)] as V2 }; }, ({ A, x }) => {
    const f = x[0] * ap(A, x)[0] + x[1] * ap(A, x)[1];
    return x[0] * x[1] * e(A, 0, 1) !== 0 && Math.abs(f) <= 11 && inView(ap(A, x)) && nz(ap(A, x));
  }, { A: [[2, 1], [1, 1]], x: [1, 1] }),
  scene: ({ A, x }) => mapScene(arrow([0, 0], x, 'fixed', undefined, { width: 2 }), dotP(x, 'accent', 'x', 8), ...mx(A, P0, { name: 'A' }), ptext(2.1, 'xᵀAx = ?')),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, display: 'slider', start: -12 }),
  truth: ({ A, x }) => x[0] * ap(A, x)[0] + x[1] * ap(A, x)[1],
  reveal: ({ A, x }) => [truthArrow([0, 0], ap(A, x), 'Ax'), truthText(PT(2.8), `x · Ax = ${n(x[0] * ap(A, x)[0] + x[1] * ap(A, x)[1])}`)],
  hints: ({ A, x }) => {
    const f = x[0] * ap(A, x)[0] + x[1] * ap(A, x)[1];
    return [
      [ring(x, 0.4)],
      [pnote(2.8, 'first find Ax')],
      [pnote(3.5, `between ${n(f - 2)} and ${n(f + 3)}`)],
      [arrow([0, 0], ap(A, x), 'hint', 'Ax'), pnote(4.2, 'then x · Ax')],
    ];
  },
  misconceptions: [
    { test: (p, { A, x }) => p === e(A, 0, 0) * x[0] ** 2 + e(A, 1, 1) * x[1] ** 2, hint: () => [pnote(4.9, '2b·x₁x₂ counts')] },
    { test: (p, { x }) => p === x[0] ** 2 + x[1] ** 2, hint: () => [pnote(4.9, 'A matters')] },
  ],
});

// ═════════════ linalg.positive-definite ═════════════
const AD: [number, number][] = [[1, 1], [1, 4], [4, 1], [2, 2], [1, 9], [9, 1], [3, 3], [2, 8], [8, 2], [4, 4]];
// Layout: the b = 0 bowl on the left, A in the middle, the reveal's critical surface on the right.
const PD_BOWL: V2 = [-4.4, -0.5], PD_MX: V2 = [-0.9, 2.0], PD_CRIT: V2 = [4.4, -0.5];
/** The floor line along the direction (√d, −√a): the first direction to go flat as b grows. */
const valley = (a: number, d: number, q: (x: number, y: number) => number, c: V2, s: number, role: Role): El2 => {
  const P = wireProj(q, c, s), u = unit([Math.sqrt(d), -Math.sqrt(a)]), m = Math.max(Math.abs(u[0]), Math.abs(u[1]));
  return { k: 'polyline', pts: Array.from({ length: 21 }, (_, j) => { const t = (-1 + j / 10) / m; return P(t * u[0], t * u[1]); }), role, width: 3.5 };
};
const pdBreak = defineProbe<{ a: number; d: number }, number>({
  id: 'linalg.positive-definite/bowl-to-saddle', concept: 'linalg.positive-definite', pattern: 'set-value', prompt: 'At what b does the bowl break?', difficulty: 3,
  generate: (r) => { const [a, d] = r.pick(AD); return { a, d }; },
  scene: ({ a, d }) => scene2([-7, -3.2, 7, 3.2], ...wire((x, y) => a * x * x + d * y * y, PD_BOWL, 1.2, 'given'), { k: 'text', at: [PD_BOWL[0], 2.6], text: 'b = 0: bowl', size: 18 },
    ...mx([[a, 'b'], ['b', d]], PD_MX, { name: 'A', w: 0.9, h: 0.7, cell: (i, j) => (i !== j ? 'accent' : undefined) }), { k: 'text', at: [0, 0.3], text: 'b grows…', size: 18 }),
  widget: () => ({ k: 'value', min: 0, max: 5, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ a, d }) => Math.sqrt(a * d),
  reveal: ({ a, d }) => {
    const bs = Math.sqrt(a * d), q = (x: number, y: number) => a * x * x + 2 * bs * x * y + d * y * y;
    return [...wire(q, PD_CRIT, 1.2, 'truth'), valley(a, d, q, PD_CRIT, 1.2, 'truth'), truthText([PD_CRIT[0], 2.6], `b = ${n(bs)}: flat`), truthText([PD_CRIT[0], -1.45], 'flat valley', 16)];
  },
  hints: ({ a, d }) => {
    const bs = Math.sqrt(a * d), lo = Math.max(0, bs - 1);
    return [
      [ring(cellC(PD_MX, 0, 1, 0.9, 0.7), 0.4), ring(cellC(PD_MX, 1, 0, 0.9, 0.7), 0.4)],
      [valley(a, d, (x, y) => a * x * x + d * y * y, PD_BOWL, 1.2, 'hint'), note([PD_BOWL[0], -1.45], 'sinks here first'), note([0, -0.5], 'bowl needs det > 0')],
      [note([0, -1.3], `between ${n(lo)} and ${n(bs + 1)}`)],
      [note([0, -2.1], `b² = ${a}·${d}`)],
    ];
  },
  misconceptions: [
    { test: (p, { a, d }) => p === (a + d) / 2 && p !== Math.sqrt(a * d), hint: () => [note([0, -2.8], 'det, not average')] },
    { test: (p, { a, d }) => p === a * d && a * d !== 1, hint: () => [note([0, -2.8], 'that is b²')] },
  ],
});

// Each card's matrix is repeated in a slot (A–D) in the scene so hints can draw on it: diagonal, det, then its surface.
type PK = 'pd' | 't1' | 't2' | 't3';
const PK_TAG: Record<PK, string> = { pd: 'bowl', t1: 'det < 0: dips', t2: 'down along y', t3: 'det = 0: flat' };
const slotX = (k: number) => -4.5 + 3 * k;
const pdWhich = defineProbe<{ Ms: Record<PK, M2>; opts: PK[] }, number>({
  id: 'linalg.positive-definite/which-bowl', concept: 'linalg.positive-definite', pattern: 'pick-picture', prompt: 'Which A makes a bowl everywhere?', difficulty: 3,
  generate: (r) => {
    const sym = (a: number, b: number, d: number): M2 => [[a, b], [b, d]];
    const pd = until(() => sym(r.int(1, 4), r.int(-2, 2), r.int(1, 4)), (M) => det(M) >= 1, sym(2, 1, 2));
    const t1 = until(() => sym(r.int(1, 3), r.pick([-4, -3, -2, 2, 3, 4]), r.int(1, 3)), (M) => det(M) <= -1, sym(1, 3, 2));
    const t2 = sym(r.int(1, 3), r.int(-1, 1), r.int(-3, -1));
    const t3 = r.pick<M2>([[[1, 2], [2, 4]], [[2, 2], [2, 2]], [[4, -2], [-2, 1]], [[1, -1], [-1, 1]], [[9, 3], [3, 1]]]);
    return { Ms: { pd, t1, t2, t3 }, opts: r.shuffle<PK>(['pd', 't1', 't2', 't3']) };
  },
  scene: ({ Ms, opts }) => scene2([-6, -3.6, 6, 3.6], ...wire(QSHAPE.bowl, [-3.4, 1.9], 0.85, 'given'), { k: 'text', at: [2.4, 2.9], text: 'xᵀAx > 0', size: 22 }, { k: 'text', at: [2.4, 2.25], text: 'for all x ≠ 0', size: 18 },
    ...opts.flatMap((o, k): El2[] => [{ k: 'text', at: [slotX(k), 0.75], text: String.fromCharCode(65 + k), size: 18 }, ...mx(Ms[o], [slotX(k) - 0.6, 0.35], { w: 0.6, h: 0.48, role: 'fixed' })])),
  widget: ({ Ms, opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-1.5, -1.2, 1.5, 1.2], ...mx(Ms[o], [-0.8, 0.62]))) }),
  truth: ({ opts }) => opts.indexOf('pd'),
  reveal: ({ Ms, opts }) => opts.flatMap((o, k): El2[] => o === 'pd'
    ? [...wire(qOf(Ms[o]), [slotX(k), -2.2], 0.5, 'truth'), truthText([slotX(k), -3.35], 'bowl', 16)]
    : [...wire(qOf(Ms[o]), [slotX(k), -2.2], 0.5, 'fixed'), { k: 'text', at: [slotX(k), -3.35], text: PK_TAG[o], role: 'given', size: 14 }]),
  hints: ({ Ms, opts }) => [
    [...opts.flatMap((_, k) => [cellBox([slotX(k) - 0.6, 0.35], 0, 0, 0, 0, 'hint', 0.6, 0.48), cellBox([slotX(k) - 0.6, 0.35], 1, 1, 1, 1, 'hint', 0.6, 0.48)]), note([-1.0, 2.9], 'diagonal > 0?')],
    [note([-1.0, 2.25], 'det = ad − b²')],
    opts.map((o, k) => note([slotX(k), -0.95], `det ${n(det(Ms[o]))}`, 15)),
    opts.flatMap((o, k) => wire(qOf(Ms[o]), [slotX(k), -2.2], 0.5, 'hint')),
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 't1', hint: () => [note([2.4, 1.6], 'det < 0 there')] },
    { test: (p, { opts }) => opts[p] === 't2', hint: () => [note([2.4, 1.6], 'a negative diagonal')] },
    { test: (p, { opts }) => opts[p] === 't3', hint: () => [note([2.4, 1.6], 'det = 0: flat')] },
  ],
});

// ═════════════ linalg.hermitian-form ═════════════
type Cx = readonly [number, number];
const cmul = (a: Cx, b: Cx): Cx => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]];
const conj = (a: Cx): Cx => [a[0], -a[1]];
const cstr = (z: Cx) => {
  const [re, im] = z;
  if (im === 0) return n(re);
  const ip = Math.abs(im) === 1 ? 'i' : `${n(Math.abs(im))}i`;
  if (re === 0) return im < 0 ? `−${ip}` : ip;
  return `${n(re)}${im < 0 ? '−' : '+'}${ip}`;
};
function cform(v: readonly Cx[], K: Mat, withConj: boolean): Cx {
  let s: Cx = [0, 0];
  for (let i = 0; i < 2; i++) for (let j = 0; j < 2; j++) {
    const t = cmul(cmul(withConj ? conj(v[i]!) : v[i]!, [e(K, i, j), 0]), v[j]!);
    s = [s[0] + t[0], s[1] + t[1]];
  }
  return s;
}
const CV: (readonly [Cx, Cx])[] = [[[1, 0], [0, 1]], [[1, 0], [0, -1]], [[0, 1], [1, 0]], [[1, 0], [1, 1]], [[1, 1], [1, 0]], [[0, 1], [0, 1]], [[1, 0], [1, -1]], [[2, 0], [0, 1]]];
// v*Kv as a point on the complex plane: the learner decides whether it is real, not only how big
const HF_AT: V2 = [-4.2, 4.2], HV_AT: V2 = [-2.1, 4.2];   // clear of the Im axis
const cabs2 = (z: Cx) => z[0] * z[0] + z[1] * z[1];
const hfValue = defineProbe<{ K: M2; v: readonly [Cx, Cx] }, V2>({
  id: 'linalg.hermitian-form/value-on-axis', concept: 'linalg.hermitian-form', pattern: 'place-point', prompt: 'Where does v*Kv land?', difficulty: 3,
  generate: (r) => until(() => { const b = r.int(-1, 1); return { K: [[r.int(1, 3), b], [b, r.int(1, 3)]], v: r.pick(CV) }; }, ({ K, v }) => {
    const z = cform(v, K, true), w = cform(v, K, false);
    return det(K) >= 1 && z[0] >= 1 && z[0] <= 10 && Math.abs(z[1]) < 1e-9 && d2(w, z) > 0.5;
  }, { K: [[2, 1], [1, 2]], v: [[1, 0], [0, 1]] }),
  scene: ({ K, v }) => scene2([-4.4, -3.6, 11.6, 4.8], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    { k: 'text', at: [0.5, 2.4], text: 'Im', size: 16 }, { k: 'text', at: [11.2, -0.45], text: 'Re', size: 16 },
    ...mx(K, HF_AT, { name: 'K' }), ...mx(v.map((z) => [cstr(z)]), HV_AT, { name: 'v', w: 1.1 }), { k: 'text', at: [3.4, 3.6], text: 'v*Kv = ?', size: 20 }),
  widget: () => ({ k: 'point', start: [-2, 2], snap: 0.5 }),
  truth: ({ K, v }) => [Math.round(cform(v, K, true)[0]), 0],
  // why: v*Kv = a|v₁|² + d|v₂|² + 2b·Re(v̄₁v₂), three real pieces stacked along the Re axis
  reveal: ({ K, v }) => {
    const t1 = e(K, 0, 0) * cabs2(v[0]), t2 = e(K, 1, 1) * cabs2(v[1]), t3 = 2 * e(K, 0, 1) * cmul(conj(v[0]), v[1])[0], z = t1 + t2 + t3, w = cform(v, K, false);
    const piece = (a: number, b: number, y: number, label: string): El2[] => Math.abs(b - a) < 1e-9 ? [] : [{ k: 'segment', a: [a, y], b: [b, y], role: 'truth', width: 5 }, truthText([(a + b) / 2, y + 0.4], label, 15)];
    return [...piece(0, t1, 0.35, cf(e(K, 0, 0), '|v₁|²')), ...piece(t1, t1 + t2, 1.25, cf(e(K, 1, 1), '|v₂|²')), ...piece(t1 + t2, z, 2.15, `${n(2 * e(K, 0, 1))}·Re(v̄₁v₂)`),
      truthPoint([Math.round(z), 0], `v*Kv = ${n(Math.round(z))}`), ...(w[0] > -4 && w[0] < 11 && Math.abs(w[1]) < 3.4 ? [dotP([w[0], w[1]], 'fixed', 'vᵀKv', 6)] : [])];
  },
  hints: ({ K, v }) => {
    const z = Math.round(cform(v, K, true)[0]), ic = v.findIndex((c) => c[1] !== 0), t1 = e(K, 0, 0) * cabs2(v[0]);
    return [
      [ring(cellC(HV_AT, Math.max(0, ic), 0, 1.1), 0.4)],
      [note([3.4, 2.8], 'conjugate: i → −i')],
      [{ k: 'segment', a: [Math.max(0, z - 3), 0], b: [Math.min(10.5, z + 2), 0], role: 'hint', width: 8 }, note([6.5, -0.8], 'on Re axis')],
      [...(t1 > 0 ? [{ k: 'segment', a: [0, -1.6], b: [t1, -1.6], role: 'hint', width: 5 } as El2] : []), note([6.5, -2.4], `${cf(e(K, 0, 0), '|v₁|²')} + ${cf(e(K, 1, 1), '|v₂|²')} + …`)],
    ];
  },
  misconceptions: [
    { test: (p, { K, v }) => d2(p, cform(v, K, false)) < 0.3, hint: () => [note([6.5, -3.2], 'conjugate the first v')] },
    { test: (p, { K, v }) => Math.abs(p[1]) > 0.2 && d2(p, cform(v, K, false)) >= 0.3, hint: () => [note([6.5, -3.2], 'the conjugate makes it real')] },
    { test: (p) => Math.abs(p[1]) <= 0.2 && p[0] <= 0, hint: () => [note([6.5, -3.2], 'K is positive')] },
  ],
});

// Cards drawn from pools: always-real expressions (a conjugate pairs every factor) vs ones that can be complex.
type HfV = readonly [Cx, Cx];
const csum = (a: Cx, b: Cx): Cx => [a[0] + b[0], a[1] + b[1]];
const HF_REAL: Record<string, (v: HfV, K: Mat) => Cx> = {
  'v̄ᵀ K v': (v, K) => cform(v, K, true),
  'vᵀ K v̄': (v, K) => conj(cform(v, K, true)),
  'v̄ᵀ v': (v) => csum(cmul(conj(v[0]), v[0]), cmul(conj(v[1]), v[1])),
  '|v₁|² + |v₂|²': (v) => [cabs2(v[0]) + cabs2(v[1]), 0],
};
const HF_CPLX: Record<string, (v: HfV, K: Mat) => Cx> = {
  'vᵀ K v': (v, K) => cform(v, K, false),
  'v̄ᵀ K v̄': (v, K) => conj(cform(v, K, false)),
  'vᵀ v': (v) => csum(cmul(v[0], v[0]), cmul(v[1], v[1])),
  'v₁²': (v) => cmul(v[0], v[0]),
};
const hfVal = (o: string, v: HfV, K: Mat): Cx => (HF_REAL[o] ?? HF_CPLX[o]!)(v, K);
const HW_P: V2 = [7.4, 3.0], HW_K: V2 = [9.0, 3.0];
const hfWhich = defineProbe<{ v: HfV; K: M2; good: string; opts: string[] }, number>({
  id: 'linalg.hermitian-form/which-real', concept: 'linalg.hermitian-form', pattern: 'pick-picture', prompt: 'Which one is always a real number?', difficulty: 2,
  generate: (r) => until(() => {
    const v: HfV = [r.pick<Cx>([[1, 1], [1, -1]]), r.pick<Cx>([[1, 0], [-1, 0]])];
    const b = r.int(-1, 1), K: M2 = [[r.int(1, 3), b], [b, r.int(1, 3)]];
    const good = r.pick(Object.keys(HF_REAL)), bad = r.shuffle(Object.keys(HF_CPLX)).slice(0, 2);
    return { v, K, good, opts: r.shuffle([good, ...bad]) };
  }, ({ v, K, opts }) => opts.every((o) => { const z = hfVal(o, v, K); return z[0] >= -3.8 && z[0] <= 6.2 && Math.abs(z[1]) <= 3.1 && (o in HF_REAL || Math.abs(z[1]) >= 1); })
    && opts.every((o, i) => opts.every((q, j) => j <= i || d2(hfVal(o, v, K), hfVal(q, v, K)) >= 1.8)),   // marks far enough apart to read
  { v: [[1, 1], [1, 0]], K: [[1, 0], [0, 1]], good: 'v̄ᵀ K v', opts: ['vᵀ v', 'v̄ᵀ K v', 'v₁²'] }),
  scene: ({ v, K }) => scene2([-4.5, -3.6, 10.6, 3.6], { k: 'grid', step: 1, role: 'fixed' },
    { k: 'segment', a: [-4.2, 0], b: [6.4, 0], role: 'fixed', width: 2 }, { k: 'segment', a: [0, -3.4], b: [0, 3.4], role: 'fixed', width: 2 },
    { k: 'text', at: [6.2, -0.4], text: 'Re', size: 16 }, { k: 'text', at: [0.45, 3.2], text: 'Im', size: 16 },
    dotP([v[0][0], v[0][1]], 'given', 'v₁'), dotP([v[1][0], v[1][1]], 'given', 'v₂'),
    ...mx(v.map((z) => [cstr(z)]), HW_P, { name: 'v', w: 1.1 }), ...mx(K, HW_K, { name: 'K' }), { k: 'text', at: [8.8, 1.2], text: 'K = Kᵀ real', size: 16 }),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-2, -1, 2, 1], { k: 'text', at: [0, 0], text: o, size: 28 })) }),
  truth: ({ good, opts }) => opts.indexOf(good),
  reveal: ({ v, K, good }) => { const z = hfVal(good, v, K); return [truthPoint([z[0], z[1]], 'real'), truthText([8.8, -0.6], good), truthText([8.8, -1.5], 'pairs z̄ with z', 16)]; },
  hints: ({ v, K, good, opts }) => {
    const bad = opts.filter((o) => o !== good), w = hfVal(bad[0]!, v, K);
    return [
      [{ k: 'segment', a: [-4.2, 0], b: [6.4, 0], role: 'hint', width: 4 }, note([-2.4, 0.5], 'real: on axis')],
      [arrow([0, 0], [v[0][0], v[0][1]], 'hint'), arrow([0, 0], [v[0][0], -v[0][1]], 'hint', 'v̄₁'), note([-2.4, -1.2], 'z̄z = |z|²')],
      [mark([w[0], w[1]], `${bad[0]}: off axis`)],
      [...opts.filter((o) => o !== bad[0]).map((o) => { const z = hfVal(o, v, K); return mark([z[0], z[1]], o); })],
    ];
  },
  // a wrong pick: plot what it gives for this v and K
  misconceptions: [{
    test: (p, { good, opts }) => opts[p] !== undefined && opts[p] !== good,
    hint: ({ v, K, good, opts }, p) => { const o = opts[typeof p === 'number' ? p : -1] ?? opts.find((x) => x !== good)!, z = hfVal(o, v, K); return [mark([z[0], z[1]], o), note([-2.4, -2.4], o.includes('\u0304') ? 'conjugate one side only' : 'no conjugate: complex')]; },
  }],
});

// ═════════════ linalg.ellipsoids ═════════════
const ELL_X = Array.from({ length: 29 }, (_, k) => -3.5 + 0.25 * k);
const ellTop = (a: number, b: number) => ELL_X.map((x) => b * Math.sqrt(Math.max(0, 1 - (x * x) / (a * a))));
/** RMS error inside the ellipse's span (|x| ≤ a + 0.25) and outside it, judged separately, so a small ellipse is not swamped by the flat zeros. */
const ellErr = (p: readonly number[], t: readonly number[], a: number) => {
  const inn = ELL_X.map((_x, k) => k).filter((k) => Math.abs(ELL_X[k]!) <= a + 0.25 + 1e-9), out = ELL_X.map((_x, k) => k).filter((k) => Math.abs(ELL_X[k]!) > a + 0.25 + 1e-9);
  const rms = (ks: number[]) => (ks.length ? Math.sqrt(ks.reduce((s, k) => s + (p[k]! - t[k]!) ** 2, 0) / ks.length) : 0);
  return Math.max(rms(inn), rms(out));
};
const ellSketch = defineProbe<{ a: number; b: number }, number[]>({
  id: 'linalg.ellipsoids/sketch-top', concept: 'linalg.ellipsoids', pattern: 'sketch-curve', prompt: 'Sketch the top of xᵀAx = 1.', difficulty: 2,
  generate: (r) => until(() => ({ a: r.int(1, 3), b: r.int(1, 3) }), ({ a, b }) => a !== b, { a: 3, b: 2 }),
  scene: ({ a, b }) => scene2([-4.5, -1.2, 8.6, 4.2], GRID,
    ...mx([[a === 1 ? '1' : `1/${a * a}`, 0], [0, b === 1 ? '1' : `1/${b * b}`]], [4.9, 3.4], { name: 'A', w: 1.1 }), { k: 'text', at: [6.0, 1.5], text: 'xᵀAx = 1', size: 20 }),
  // a fixed drawing range, so the widget's ends do not give away where the curve meets the axis
  widget: () => ({ k: 'sketch', from: -3.5, to: 3.5, samples: 29, yMin: 0, yMax: 3.5 }),
  truth: ({ a, b }) => ellTop(a, b),
  judge: (p, { a, b }) => { const err = ellErr(p, ellTop(a, b), a); return { ok: err <= 0.42, err }; },
  reveal: ({ a, b }) => [{ k: 'param', f: (s) => [a * Math.cos(s), b * Math.sin(s)], from: 0, to: PI, role: 'truth', width: 3 },
    { k: 'segment', a: [0, 0], b: [a, 0], role: 'truth', width: 2, dash: true }, { k: 'segment', a: [0, 0], b: [0, b], role: 'truth', width: 2, dash: true },
    truthText([a + 0.2, -0.55], `${a} = 1/√A₁₁`, 15), truthText([1.5, b + 0.45], `${b} = 1/√A₂₂`, 15)],
  hints: ({ a, b }) => [
    [ring(cellC([4.9, 3.4], 0, 0, 1.1), 0.42)],
    [note([6.0, 0.7], 'y = 0: x² = 1/A₁₁')],
    [mark([-a, 0]), mark([a, 0])],
    [mark([0, b], `height ${b}`)],
  ],
  misconceptions: [{
    test: (p, { a }) => ellErr(p, ellTop(a, a), a) < 0.42,
    hint: () => [note([6.0, -0.1], 'height from A₂₂')],
  }],
});

// Level set xᵀAx = 4 (half-axis 2/√λ along each eigenvector), so the ellipse is big enough to read.
// Half the instances tilt the eigenvectors to (1, 2)-type directions, so no rule of thumb (axes, diagonals) replaces finding them.
const ELL_U: V2[] = [[1, 2], [2, 1], [1, -2], [2, -1]];
const ELL_L: [number, number][] = [[1, 6], [2, 7], [1, 11], [3, 8], [4, 9]];
const longDir = (A: Mat) => { const { values, vectors } = symEig(A); const k = values[0]! < values[1]! ? 0 : 1; return { v: colv(vectors, k), w: colv(vectors, 1 - k), lmin: values[k]!, lmax: values[1 - k]! }; };
const ellAxis = defineProbe<{ A: M2; start: number }, number>({
  id: 'linalg.ellipsoids/long-axis', concept: 'linalg.ellipsoids', pattern: 'set-angle', prompt: 'Which way is the ellipse longest?', difficulty: 3,
  generate: (r) => {
    const x = r();
    let A: M2;
    if (x < 0.25) A = until(() => [[r.int(1, 4), 0], [0, r.int(1, 4)]], (M) => e(M, 0, 0) !== e(M, 1, 1), [[1, 0], [0, 3]]);
    else if (x < 0.5) { const p = r.int(2, 3), q = r.pick([1, -1]); A = [[p, q], [q, p]]; }
    else {
      const u = r.pick(ELL_U), w: V2 = [-u[1], u[0]], [ls, ll] = r.pick(ELL_L);
      A = [0, 1].map((i) => [0, 1].map((j) => Math.round((ls * u[i]! * u[j]! + ll * w[i]! * w[j]!) / 5)));
    }
    const { v, w } = longDir(A);
    const start = [10, 80, 100, 170].map((d) => d * DEG).find((t) => lineDiff(t, ang(v)) > 15 * DEG && lineDiff(t, ang(w)) > 15 * DEG) ?? ang(v) + PI / 4;
    return { A, start };
  },
  scene: ({ A }) => mapScene({ k: 'circle', c: [0, 0], r: 2, role: 'fixed', dash: true }, { k: 'text', at: [-1.9, 2.25], text: 'A = I', role: 'fixed', size: 14 },
    ...mx(A, P0, { name: 'A' }), ptext(2.1, 'xᵀAx = 4'), ptext(2.8, 'longest way?', 'accent')),
  widget: ({ start }) => ({ k: 'angle', center: [0, 0], radius: 2.6, start, snap: 5 * DEG }),
  truth: ({ A }) => ang(longDir(A).v),
  judge: (p, { A }) => { const er = lineDiff(p, ang(longDir(A).v)); return { ok: er <= 8 * DEG, err: er }; },
  reveal: ({ A }) => {
    const { v, w, lmin, lmax } = longDir(A), r1 = 2 / Math.sqrt(lmin), r2 = 2 / Math.sqrt(lmax);
    return [{ k: 'param', f: (s) => plus(sc(v, r1 * Math.cos(s)), sc(w, r2 * Math.sin(s))), from: 0, to: 2 * PI, role: 'truth', width: 3 }, ...lineThru([0, 0], v, 'truth', { dash: true, width: 2 }),
      truthText(PT(3.5), `λ = ${n(lmin)}: long`, 18), truthText(PT(4.2), `half-axis 2/√${n(lmin)} = ${n(2 / Math.sqrt(lmin))}`, 16)];
  },
  hints: ({ A }) => {
    const { v, w, lmin, lmax } = longDir(A), diag = e(A, 0, 1) === 0;
    const dirs: [V2, number][] = [[v, lmin], [w, lmax]];
    return [
      diag ? [ring(cellC(P0, 0, 0), 0.35), ring(cellC(P0, 1, 1), 0.35)] : [ring(cellC(P0, 0, 1), 0.35), ring(cellC(P0, 1, 0), 0.35)],
      [pnote(3.5, 'small λ → far')],
      // H3: the two eigen-directions with xᵀAx for a unit arrow (= λ) on each
      dirs.flatMap(([u, l]) => [arrow([0, 0], sc(u, 1.4), 'hint', undefined, { width: 2 }), arrow([0, 0], sc(u, -1.4), 'hint', undefined, { width: 2 }), note(plus(sc(u, 1.85), sc(perp2(u), 0.3)), `λ = ${n(l)}`, 15)]),
      dirs.flatMap(([u, l]) => [mark(sc(u, 2 / Math.sqrt(l))), mark(sc(u, -2 / Math.sqrt(l)))]),
    ];
  },
  misconceptions: [
    { test: (p, { A }) => lineDiff(p, ang(longDir(A).w)) < 10 * DEG, hint: () => [pnote(4.9, 'big λ = short')] },
    { test: (p, { A }) => { const t = ang(longDir(A).v); return lineDiff(t, PI / 4) > 10 * DEG && lineDiff(t, -PI / 4) > 10 * DEG && (lineDiff(p, PI / 4) < 6 * DEG || lineDiff(p, -PI / 4) < 6 * DEG); }, hint: () => [pnote(4.9, 'find the eigenvector')] },
  ],
});

// ═════════════ linalg.change-of-basis ═════════════
const basisPair = (r: Rng) => until(() => ({ b1: [r.int(-1, 2), r.int(-1, 2)] as V2, b2: [r.int(-1, 2), r.int(-1, 2)] as V2 }),
  ({ b1, b2 }) => Math.abs(cross2(b1, b2)) >= 1 && len(b1) >= 1 && len(b2) >= 1 && !(b1[0] === 1 && b1[1] === 0 && b2[0] === 0 && b2[1] === 1), { b1: [1, 1] as V2, b2: [-1, 1] as V2 });
// p = P c with P = [b₁ b₂]: the matrix whose columns are B's axes does the conversion
const cobBtoA = defineProbe<{ b1: V2; b2: V2; c: V2 }, V2>({
  id: 'linalg.change-of-basis/b-to-world', concept: 'linalg.change-of-basis', pattern: 'place-point', prompt: 'Place p in the world grid.', difficulty: 2,
  generate: (r) => until(() => ({ ...basisPair(r), c: [r.pick([-2, -1, 1, 2]), r.pick([-2, -1, 1, 2])] as V2 }), ({ b1, b2, c }) => {
    const p = plus(sc(b1, c[0]), sc(b2, c[1])); return inView(p) && inView(sc(b1, c[0])) && d2(p, c) > 0.5 && d2(p, plus(sc(b1, c[1]), sc(b2, c[0]))) > 0.5 && d2(p, [-4.5, 3.4]) > 1;
  }, { b1: [1, 1], b2: [-1, 1], c: [2, 1] }),
  scene: ({ b1, b2, c }) => mapScene(...warp(fromCols(b1, b2), 'given', 0.22), arrow([0, 0], b1, 'x', 'b₁'), arrow([0, 0], b2, 'y', 'b₂'),
    ...mx(fromCols(b1, b2), P0, { name: 'P = [b₁ b₂]', colRoles: ['x', 'y'] }), ...mx(colMx(c), P1, { name: 'c', cell: (i) => (i ? 'y' : 'x') }),
    ptext(2.1, 'c = p in B', 'fixed'), ptext(2.8, 'p = P c = ?')),
  widget: () => ({ k: 'point', start: [-4.5, 3.4], snap: 0.5 }),
  truth: ({ b1, b2, c }) => plus(sc(b1, c[0]), sc(b2, c[1])),
  reveal: ({ b1, b2, c }) => { const s = sc(b1, c[0]), p = plus(s, sc(b2, c[1])); return [arrow([0, 0], s, 'truth', coef(c[0], 'b₁', true)), arrow(s, p, 'truth', coef(c[1], 'b₂', true)), truthPoint(p, 'p = P c')]; },
  hints: ({ b1, b2, c }) => [
    [ring(b1, 0.35), ring(cellC(P1, 0, 0), 0.35)],
    [nudge([0, 0], sc(b1, c[0] * 0.6), coef(c[0], 'b₁', true)), pnote(3.5, 'c₁b₁ + c₂b₂')],
    [zone(plus(sc(b1, c[0]), sc(b2, c[1])))],
    [arrow([0, 0], sc(b1, c[0]), 'hint'), arrow(sc(b1, c[0]), plus(sc(b1, c[0]), sc(b2, c[1])), 'hint', coef(c[1], 'b₂', false), { dash: true })],
  ],
  misconceptions: [
    { test: (p, { c }) => d2(p, c) < 0.3, hint: () => [pnote(4.2, 'count B steps')] },
    { test: (p, { b1, b2, c }) => d2(p, plus(sc(b1, c[1]), sc(b2, c[0]))) < 0.3, hint: () => [pnote(4.2, 'c₁ goes with b₁')] },
  ],
});

const cobAtoB = defineProbe<{ b1: V2; b2: V2; c: V2 }, number>({
  id: 'linalg.change-of-basis/world-to-b', concept: 'linalg.change-of-basis', pattern: 'set-value', prompt: 'What is p’s b₁ coordinate?', difficulty: 3,
  generate: (r) => until(() => ({ ...basisPair(r), c: [r.pick([-3, -2, -1, 1, 2, 3]), r.int(-2, 2)] as V2 }), ({ b1, b2, c }) => {
    const p = plus(sc(b1, c[0]), sc(b2, c[1])); return inView(p) && p[0] !== c[0];
  }, { b1: [1, 1], b2: [-1, 1], c: [2, 1] }),
  scene: ({ b1, b2, c }) => mapScene(...warp(fromCols(b1, b2), 'given', 0.22), arrow([0, 0], b1, 'x', 'b₁'), arrow([0, 0], b2, 'y', 'b₂'),
    dotP(plus(sc(b1, c[0]), sc(b2, c[1])), 'accent', 'p', 8), ...mx([['?'], ['·']], P0, { name: 'p in B', cell: (i) => (i ? 'fixed' : 'accent') })),
  widget: () => ({ k: 'value', min: -4, max: 4, step: 1, display: 'slider', start: 0 }),
  truth: ({ c }) => c[0],
  reveal: ({ b1, b2, c }) => { const s = sc(b1, c[0]), p = plus(s, sc(b2, c[1])); return [arrow([0, 0], s, 'truth', coef(c[0], 'b₁', true)), arrow(s, p, 'truth', undefined, { dash: true })]; },
  hints: ({ b1, b2, c }) => {
    const p = plus(sc(b1, c[0]), sc(b2, c[1]));
    return [
      [ring(p, 0.4)],
      c[1] !== 0 ? [nudge(p, minus(p, sc(b2, c[1] * 0.6)), 'slide along b₂')] : [pnote(2.1, 'already on b₁ line')],
      [pnote(2.8, c[0] > 0 ? 'positive' : 'negative')],
      [{ k: 'segment', a: p, b: sc(b1, c[0]), role: 'hint', dash: true, width: 2.5 }, mark(sc(b1, c[0]))],
    ];
  },
  misconceptions: [{ test: (v, { b1, b2, c }) => v === plus(sc(b1, c[0]), sc(b2, c[1]))[0], hint: () => [pnote(3.5, 'count b₁ steps')] }],
});

// ═════════════ linalg.block-matrices ═════════════
const BW = [1.4, 0.9], BH = [1.0, 0.6];
const blockC = (at: V2, i: number, j: number): V2 => [at[0] + (j === 0 ? BW[0]! / 2 : BW[0]! + BW[1]! / 2), at[1] - (i === 0 ? BH[0]! / 2 : BH[0]! + BH[1]! / 2)];
const blockBox = (at: V2, i: number, j: number, role: Role = 'hint', fill = false): El2 => {
  const x0 = at[0] + (j === 0 ? 0 : BW[0]!), x1 = x0 + BW[j]!, y0 = at[1] - (i === 0 ? 0 : BH[0]!), y1 = y0 - BH[i]!;
  return rect([x0 + 0.04, y0 - 0.04], [x1 - 0.04, y1 + 0.04], role, fill);
};
function blockM(at: V2, cells: readonly (readonly string[])[], name?: string): El2[] {
  const W = BW[0]! + BW[1]!, H = BH[0]! + BH[1]!, t = 0.13, [x0, y0] = at, x1 = x0 + W, y1 = y0 - H;
  const els: El2[] = [
    { k: 'polyline', pts: [[x0 + t, y0], [x0, y0], [x0, y1], [x0 + t, y1]], role: 'given', width: 2 },
    { k: 'polyline', pts: [[x1 - t, y0], [x1, y0], [x1, y1], [x1 - t, y1]], role: 'given', width: 2 },
    { k: 'segment', a: [x0 + BW[0]!, y0], b: [x0 + BW[0]!, y1], role: 'fixed', dash: true, width: 1.2 },
    { k: 'segment', a: [x0, y0 - BH[0]!], b: [x1, y0 - BH[0]!], role: 'fixed', dash: true, width: 1.2 },
  ];
  cells.forEach((row, i) => row.forEach((s, j) => els.push({ k: 'text', at: blockC(at, i, j), text: s, size: 20 })));
  if (name) els.push({ k: 'text', at: [(x0 + x1) / 2, y0 + 0.4], text: name, size: 18 });
  return els;
}
const G1 = [['R₁', 'p₁'], ['0', '1']], G2 = [['R₂', 'p₂'], ['0', '1']];
const BL: V2 = [-6.3, 1.1], BR: V2 = [-3.4, 1.1], BP: V2 = [0.9, 1.1];
const SUBN = (k: number) => (k === 1 ? '₁' : '₂');
/** The candidate expressions for one block of g_a g_b (a first): index 0 is right, the rest are the classic slips. */
const blockCards = (o: number, tgt: number): string[] => {
  const [a, b] = (o === 0 ? [1, 2] : [2, 1]).map(SUBN) as [string, string];
  return tgt === 0 ? [`R${a}R${b}`, `R${b}R${a}`, `R${a} + R${b}`] : [`R${a}p${b} + p${a}`, `R${b}p${a} + p${b}`, `p${a} + p${b}`, `R${b}p${b} + p${a}`];
};
const blkWhich = defineProbe<{ o: number; tgt: number; opts: number[] }, number>({
  id: 'linalg.block-matrices/which-block', concept: 'linalg.block-matrices', pattern: 'pick-picture', prompt: 'Which expression fills the boxed block?', difficulty: 3,
  generate: (r) => { const o = r.int(0, 1), tgt = r.int(0, 1); return { o, tgt, opts: r.shuffle(blockCards(o, tgt).map((_, k) => k)) }; },
  scene: ({ o, tgt }) => scene2([-7, -2.6, 7, 2.6],
    ...blockM(BL, o === 0 ? G1 : G2, o === 0 ? 'g₁' : 'g₂'), ...blockM(BR, o === 0 ? G2 : G1, o === 0 ? 'g₂' : 'g₁'),
    { k: 'text', at: [0.3, 0.3], text: '=', size: 24 }, ...blockM(BP, [[tgt === 0 ? '?' : '·', tgt === 1 ? '?' : '·'], ['0', '1']], 'product'),
    blockBox(BP, 0, tgt, 'accent')),
  widget: ({ o, tgt, opts }) => ({ k: 'choice', options: opts.map((k) => scene2([-2, -1, 2, 1], { k: 'text', at: [0, 0], text: blockCards(o, tgt)[k]!, size: 26 })) }),
  truth: ({ opts }) => opts.indexOf(0),
  reveal: ({ o, tgt }) => {
    const L = o === 0 ? G1 : G2, Rr = o === 0 ? G2 : G1;
    return [blockBox(BP, 0, tgt, 'truth', true), { k: 'text', at: [4.6, -1.2], text: blockCards(o, tgt)[0]!, role: 'truth', size: 20 },
      { k: 'text', at: [4.6, -2.0], text: `${L[0]![0]}·${Rr[0]![tgt]} + ${L[0]![1]}·${Rr[1]![tgt]}`, role: 'truth', size: 16 }];
  },
  hints: ({ o, tgt }) => {
    const L = o === 0 ? G1 : G2, Rr = o === 0 ? G2 : G1;
    return [
      [blockBox(BP, 0, tgt), note([0, -2.1], 'rows × columns')],
      [blockBox(BL, 0, 0), blockBox(BL, 0, 1), note([BL[0] + 1.15, -1.0], 'top row')],
      [blockBox(BR, 0, tgt), blockBox(BR, 1, tgt), note([BR[0] + 1.15, -1.0], tgt === 0 ? 'left column' : 'right column')],
      [note([4.6, -1.2], `${L[0]![0]}·${Rr[0]![tgt]} + ${L[0]![1]}·${Rr[1]![tgt]}`)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 1, hint: () => [note([4.6, -2.0], 'keep the order')] },
    { test: (p, { tgt, opts }) => tgt === 1 && opts[p] === 2, hint: ({ o }) => [note([4.6, -2.0], `R${SUBN(o === 0 ? 1 : 2)} turns p${SUBN(o === 0 ? 2 : 1)}`)] },
    { test: (p, { tgt, opts }) => tgt === 1 && opts[p] === 3, hint: ({ o }) => [note([4.6, -2.0], `R${SUBN(o === 0 ? 1 : 2)} is on the left`)] },
    { test: (p, { tgt, opts }) => tgt === 0 && opts[p] === 2, hint: () => [note([4.6, -2.0], 'multiply, not add')] },
  ],
});

const GP: V2 = [6.4, 2.7], GQ: V2 = [9.1, 2.7];          // g and q̃, a little below the stage's legend
const blkPoint = defineProbe<{ d: number; p: V2; q: V2 }, V2>({
  id: 'linalg.block-matrices/homogeneous-point', concept: 'linalg.block-matrices', pattern: 'place-point', prompt: 'Where does the block matrix send q?', difficulty: 2,
  generate: (r) => until(() => ({ d: r.pick([90, 180, -90]), p: [r.int(-2, 2), r.int(-2, 2)] as V2, q: [r.int(-2, 2), r.int(-2, 2)] as V2 }), ({ d, p, q }) => {
    const R = rot2(d * DEG), t = plus(ap(R, q), p);
    return nz(p) && nz(q) && inView(t) && inView(ap(R, q)) && d2(t, q) > 0.5 && d2(t, plus(q, p)) > 0.5 && d2(t, ap(R, plus(q, p))) > 0.5 && d2(t, [-4.5, 3.4]) > 1;
  }, { d: 90, p: [1, 1], q: [2, 0] }),
  scene: ({ d, p, q }) => {
    const R = rot2(d * DEG).map((row) => row.map((x) => Math.round(x)));
    const g = [[R[0]![0]!, R[0]![1]!, p[0]], [R[1]![0]!, R[1]![1]!, p[1]], [0, 0, 1]];
    return mapScene(dotP(q, 'accent', 'q', 8),
      ...mx(g, GP, { name: 'g', w: 0.7 }), { k: 'segment', a: [GP[0] + 1.4, GP[1]], b: [GP[0] + 1.4, GP[1] - 3 * CH], role: 'fixed', dash: true, width: 1.2 },
      { k: 'segment', a: [GP[0], GP[1] - 2 * CH], b: [GP[0] + 2.1, GP[1] - 2 * CH], role: 'fixed', dash: true, width: 1.2 },
      ...mx(colMx([q[0], q[1], 1]), GQ, { name: 'q̃' }), ptext(3.0, 'g q̃ = ?'));
  },
  widget: () => ({ k: 'point', start: [-4.5, 3.4], snap: 0.5 }),
  truth: ({ d, p, q }) => plus(ap(rot2(d * DEG), q), p),
  reveal: ({ d, p, q }) => { const Rq = ap(rot2(d * DEG), q); return [arrow(q, Rq, 'truth', undefined, { dash: true }), arrow(Rq, plus(Rq, p), 'truth'), truthPoint(plus(Rq, p), 'Rq + p')]; },
  hints: ({ d, p, q }) => [
    [cellBox(GP, 0, 0, 1, 1, 'hint', 0.7), pnote(3.7, 'turn block')],
    [pnote(4.4, 'turn q, then shift')],
    [zone(plus(ap(rot2(d * DEG), q), p))],
    [mark(ap(rot2(d * DEG), q), 'Rq')],
  ],
  misconceptions: [
    { test: (t, { p, q }) => d2(t, plus(q, p)) < 0.3, hint: () => [pnote(5.1, 'R turns q first')] },
    { test: (t, { d, p, q }) => d2(t, ap(rot2(d * DEG), plus(q, p))) < 0.3, hint: () => [pnote(5.1, 'shift after turning')] },
  ],
});

// ═════════════ linalg.vector-spaces ═════════════
type VS = 'line' | 'offset' | 'quadrant' | 'cross' | 'disk';
const vsClosed = defineProbe<{ phi: number; opts: VS[] }, number>({
  id: 'linalg.vector-spaces/closed-set', concept: 'linalg.vector-spaces', pattern: 'pick-picture', prompt: 'Which set survives adding and scaling?', difficulty: 2,
  generate: (r) => ({ phi: r.pick([0, 30, 45, 60, 90, 120, 135, 150]) * DEG, opts: r.shuffle<VS>(['line', ...r.shuffle<VS>(['offset', 'quadrant', 'cross', 'disk']).slice(0, 3)]) }),
  scene: () => scene2([-6, -3, 6, 3], GRID, arrow([0, 0], [2, 1], 'given', 'u'), arrow([0, 0], [-1, 1.5], 'given', 'v'),
    arrow([0, 0], [1, 2.5], 'fixed', 'u + v', { dash: true }), arrow([0, 0], [-3, -1.5], 'fixed', '−1.5u', { dash: true }), { k: 'text', at: [3.9, 2.5], text: 'add and scale', size: 18 }),
  widget: ({ phi, opts }) => ({
    k: 'choice', options: opts.map((o) => {
      const u = polar(1, phi), els: El2[] = [...axesAt([0, 0], 2.3)];
      const line = (c: V2, d: V2): El2 => ({ k: 'segment', a: plus(c, sc(d, -3)), b: plus(c, sc(d, 3)), role: 'given', width: 4 });
      if (o === 'line') els.push(line([0, 0], u));
      if (o === 'offset') els.push(line(sc(perp2(u), 0.9), u));
      if (o === 'quadrant') els.push(rect([0, 0], [2.4, 2.4], 'given', true));
      if (o === 'cross') els.push(line([0, 0], u), line([0, 0], polar(1, phi + 70 * DEG)));
      if (o === 'disk') els.push({ k: 'circle', c: [0, 0], r: 1.3, fill: true, role: 'given' });
      els.push(dotP([0, 0], 'fixed', undefined, 4));
      return scene2([-2.4, -2.4, 2.4, 2.4], ...els);
    }),
  }),
  truth: ({ opts }) => opts.indexOf('line'),
  reveal: () => [truthText([3.9, -2.4], 'line through 0')],
  hints: () => [
    [ring([0, 0], 0.4), note([3.9, 1.7], 'contains 0?')],
    [note([3.9, 1.0], 'flip by −1?')],
    [note([3.9, 0.3], 'sums stay inside?')],
    [rect([0, 0], [2.6, 2.6], 'hint', true), arrow([0, 0], [1, 1.8], 'hint', 'w'), arrow([0, 0], [-1, -1.8], 'hint', '−w leaves')],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'disk', hint: () => [note([-3.9, -2.4], 'scaling escapes it')] },
    { test: (p, { opts }) => opts[p] === 'quadrant', hint: () => [note([-3.9, -2.4], '−u leaves it')] },
    { test: (p, { opts }) => opts[p] === 'cross', hint: () => [note([-3.9, -2.4], 'sums leave it')] },
    { test: (p, { opts }) => opts[p] === 'offset', hint: () => [note([-3.9, -2.4], 'misses 0')] },
  ],
});

const TAU = 2 * PI;
const vsFuncs = defineProbe<{ A: number; m: number; c: number; k: number }, number[]>({
  id: 'linalg.vector-spaces/add-functions', concept: 'linalg.vector-spaces', pattern: 'sketch-curve', prompt: 'Sketch this combination of f and g.', difficulty: 2,
  generate: (r) => until(() => ({ A: r.pick([1, 1.5, 2]), m: r.pick([-0.5, -0.3, 0.3, 0.5]), c: r.int(-1, 1), k: r.pick([1, 1, 2, -1]) }), ({ A, m, c, k }) => {
    for (let x = 0; x <= TAU; x += 0.1) { const h = k * A * Math.sin(x) + m * x + c, g = m * x + c; if (Math.abs(h) > 3.6 || Math.abs(g) > 3.8) return false; }
    return true;
  }, { A: 1.5, m: 0.3, c: -1, k: 1 }),
  scene: ({ A, m, c, k }) => scene2([-0.8, -4.4, 9.8, 4.4], { k: 'grid', step: 1, role: 'fixed' },
    { k: 'curve', f: (x) => A * Math.sin(x), from: 0, to: TAU, role: 'x', width: 2.5, label: 'f' },
    { k: 'curve', f: (x) => m * x + c, from: 0, to: TAU, role: 'y', width: 2.5, label: 'g' },
    { k: 'text', at: [8.3, 3.6], text: k === 1 ? 'f + g' : k === 2 ? '2f + g' : '−f + g', role: 'accent', size: 24 }),
  widget: () => ({ k: 'sketch', from: 0, to: TAU, samples: 30, yMin: -4, yMax: 4 }),
  truth: ({ A, m, c, k }) => Array.from({ length: 30 }, (_, j) => { const x = (TAU * j) / 29; return k * A * Math.sin(x) + m * x + c; }),
  reveal: ({ A, m, c, k }) => [{ k: 'curve', f: (x) => k * A * Math.sin(x) + m * x + c, from: 0, to: TAU, role: 'truth', width: 3 }],
  hints: ({ A, m, c, k }) => {
    const g = (x: number) => m * x + c, h = (x: number) => k * A * Math.sin(x) + g(x);
    return [
      [ring([PI, g(PI)], 0.4), note([PI, g(PI) + 0.8], 'f = 0 here')],
      [note([8.3, 2.7], 'add heights')],
      [PI / 2, 1.5 * PI].map((x): El2 => ({ k: 'segment', a: [x, g(x)], b: [x, h(x)], role: 'hint', width: 4 })),
      [0, 0.5, 1, 1.5, 2].map((t) => mark([t * PI, h(t * PI)])),
    ];
  },
  misconceptions: [{
    test: (p, { A, m, c, k }) => k !== 1 && Math.sqrt(p.reduce((s, y, j) => { const x = (TAU * j) / 29; return s + (y - (A * Math.sin(x) + m * x + c)) ** 2; }, 0) / p.length) < 0.96,
    hint: () => [note([8.3, 1.9], 'scale f first')],
  }],
});

// ═════════════ linalg.matrix-exponential ═════════════
const J: M2 = [[0, -1], [1, 0]];
function stepsPath(th: number, p0: V2, nSteps: number): V2[] {
  const pts: V2[] = [p0];
  let p = p0;
  for (let k = 0; k < nSteps; k++) { p = plus(p, sc(ap(J, p), th / nSteps)); pts.push(p); }
  return pts;
}
/** A label just past the last step of a path (in the direction it was heading), kept inside the view. */
const endLabel = (pts: V2[]): V2 => {
  const a = pts[pts.length - 1]!, b = pts[pts.length - 2]!, t = plus(a, sc(unit(minus(a, b)), 0.65));
  return inView(t, 5, 3.7) ? t : plus(a, sc(unit(minus(a, b)), -0.65));
};
const meSteps = defineProbe<{ d: number; a0: number }, V2>({
  id: 'linalg.matrix-exponential/many-steps', concept: 'linalg.matrix-exponential', pattern: 'place-point', prompt: 'Where do the steps end as n grows?', difficulty: 3,
  // |d| ≥ 90° so the drawn n = 6 end is always clearly short of the limit (≥ 0.45 away), and every path stays in view
  generate: (r) => ({ d: r.pick([90, 120, -90, -120]), a0: r.pick([0, 90]) }),
  scene: ({ d, a0 }) => {
    const p = polar(2, a0 * DEG), th = d * DEG, s3 = stepsPath(th, p, 3), s6 = stepsPath(th, p, 6);
    return mapScene({ k: 'polyline', pts: s3, role: 'fixed', width: 2 }, { k: 'dots', pts: s3, role: 'fixed', size: 4 }, dotP(s3[3]!, 'fixed', undefined, 5),
      { k: 'text', at: endLabel(s3), text: 'n = 3', role: 'fixed', size: 14 },
      { k: 'polyline', pts: s6, role: 'given', width: 2.5 }, { k: 'dots', pts: s6, role: 'given', size: 3 }, dotP(s6[6]!, 'given', undefined, 5),
      { k: 'text', at: endLabel(s6), text: 'n = 6', role: 'given', size: 14 }, dotP(p, 'accent', 'p', 8),
      ...mx(scaleMx(J, th), P0, { name: 'A' }), ptext(2.1, '(I + A/n)ⁿ p'), ptext(2.8, 'n → ∞ ?', 'accent'));
  },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  tolerance: 0.25,
  truth: ({ d, a0 }) => polar(2, (a0 + d) * DEG),
  reveal: ({ d, a0 }) => [{ k: 'arc', c: [0, 0], r: 2, a0: a0 * DEG, a1: (a0 + d) * DEG, role: 'truth' }, truthPoint(polar(2, (a0 + d) * DEG), 'eᴬp')],
  hints: ({ d, a0 }) => {
    const th = d * DEG, p = polar(2, a0 * DEG), s = Math.sign(d), end = (a0 + d) * DEG;
    return [
      [ring(stepsPath(th, p, 3)[3]!, 0.35), ring(stepsPath(th, p, 6)[6]!, 0.35)],
      [pnote(3.5, 'drift shrinks')],
      [{ k: 'arc', c: [0, 0], r: 2, a0: end - s * 25 * DEG, a1: end + s * 15 * DEG, role: 'hint' }],
      [{ k: 'circle', c: [0, 0], r: 2, role: 'hint' }, pnote(4.2, 'radius stays 2')],
    ];
  },
  misconceptions: [
    { test: (q, { d, a0 }) => d2(q, stepsPath(d * DEG, polar(2, a0 * DEG), 6)[6]!) < 0.3, hint: () => [pnote(4.9, 'n keeps growing')] },
    { test: (q, { d, a0 }) => { const p = polar(2, a0 * DEG); return d2(q, plus(p, sc(ap(J, p), d * DEG))) < 0.3; }, hint: () => [pnote(4.9, 'many tiny steps')] },
  ],
});
function scaleMx(A: Mat, s: number): M2 { return A.map((r) => r.map((x) => Number((x * s).toFixed(2)))); }

const meSketch = defineProbe<{ w: number; r0: number; a0: number; s: number }, number[]>({
  id: 'linalg.matrix-exponential/sketch-x', concept: 'linalg.matrix-exponential', pattern: 'sketch-curve', prompt: 'Sketch x(t) for eᵗᴬp.', difficulty: 3,
  generate: (r) => ({ w: r.pick([0.5, 1, 2]), r0: r.pick([1, 2]), a0: r.pick([0, 90]), s: r.sign() }),
  scene: ({ w, r0, a0, s }) => {
    const c: V2 = [-3.1, -0.2], a = a0 * DEG;
    return scene2([-5.6, -3, 7, 3.2],
      { k: 'segment', a: [0, 0], b: [6.6, 0], role: 'fixed', width: 1.5 }, { k: 'text', at: [6.85, -0.3], text: 't', size: 16 },
      { k: 'segment', a: [0, -2.7], b: [0, 2.7], role: 'fixed', width: 1.5 }, { k: 'text', at: [0.35, 2.9], text: 'x', size: 16 },
      ...[-2, -1, 1, 2].map((y): El2 => ({ k: 'segment', a: [-0.1, y], b: [0.1, y], role: 'fixed', width: 1.5 })),
      ...[1, 2, 3, 4, 5, 6].map((x): El2 => ({ k: 'segment', a: [x, -0.1], b: [x, 0.1], role: 'fixed', width: 1.5 })),
      { k: 'circle', c, r: 1.2, role: 'fixed', dash: true }, ...axesAt(c, 1.5), dotP(plus(c, polar(1.2, a)), 'accent', 'p', 7),
      { k: 'arc', c, r: 1.55, a0: a, a1: a + s * 1.0, role: 'given' }, arrow(plus(c, polar(1.55, a + s * 0.85)), plus(c, polar(1.55, a + s * 1.05)), 'given', undefined, { width: 2 }),
      { k: 'text', at: [c[0], 1.9], text: `radius ${r0}`, size: 16 },
      ...mx(scaleMx(J, s * w), [-4.6, -1.8], { w: 0.75, h: 0.5 }), { k: 'text', at: [-5.1, -2.05], text: 'A', size: 16 });
  },
  widget: () => ({ k: 'sketch', from: 0, to: TAU, samples: 32, yMin: -2.5, yMax: 2.5 }),
  truth: ({ w, r0, a0, s }) => Array.from({ length: 32 }, (_, j) => r0 * Math.cos(a0 * DEG + s * w * ((TAU * j) / 31))),
  reveal: ({ w, r0, a0, s }) => [{ k: 'curve', f: (t) => r0 * Math.cos(a0 * DEG + s * w * t), from: 0, to: TAU, role: 'truth', width: 3 }],
  hints: ({ w, r0, a0, s }) => {
    const x = (t: number) => r0 * Math.cos(a0 * DEG + s * w * t);
    // x(t) = r0·cos(a0 + s·w·t): first zero and first turning point after t = 0 (the same for both turn senses)
    const tz = a0 === 0 ? PI / (2 * w) : PI / w, te = a0 === 0 ? PI / w : PI / (2 * w);
    return [
      [ring([0, x(0)], 0.3), note([0.9, x(0) + (x(0) >= 0 ? 0.5 : -0.5)], 'start')],
      [note([3.6, 2.9], 'round, not out')],
      [{ k: 'segment', a: [0, r0], b: [6.3, r0], role: 'hint', dash: true, width: 2 }, { k: 'segment', a: [0, -r0], b: [6.3, -r0], role: 'hint', dash: true, width: 2 }],
      [mark([tz, 0], 'x = 0'), mark([te, x(te)])],
    ];
  },
  misconceptions: [{
    test: (p, { w, r0, a0, s }) => a0 === 90 && Math.sqrt(p.reduce((acc, y, j) => acc + (y - r0 * Math.cos(a0 * DEG - s * w * ((TAU * j) / 31))) ** 2, 0) / p.length) < 0.6,
    hint: () => [note([3.6, -2.7], 'check turn direction')],
  }],
});

// The series I + A + A²/2! + …: each term is A applied to the last one, divided by the next k.
// For A = θJ (a quarter-turn times θ) Ap is a tangent step and A²p = −θ²p points back at the centre.
const seriesSums = (th: number, p0: V2, N: number): V2[] => {
  const out: V2[] = [p0]; let term: V2 = p0, sum: V2 = p0;
  for (let k = 1; k <= N; k++) { term = sc(ap(J, term), th / k); sum = plus(sum, term); out.push(sum); }
  return out;
};
const meSeries = defineProbe<{ th: number; a0: number }, V2>({
  id: 'linalg.matrix-exponential/series-steps', concept: 'linalg.matrix-exponential', pattern: 'place-point', prompt: 'Add the first three terms of the series.', difficulty: 3,
  generate: (r) => ({ th: r.pick([1, 1.5]) * r.sign(), a0: r.pick([0, 90, 180, 270]) }),
  scene: ({ th, a0 }) => {
    const p = polar(2, a0 * DEG), Ap = sc(ap(J, p), th);
    return mapScene({ k: 'circle', c: [0, 0], r: 2, role: 'fixed', dash: true, opacity: 0.6 },
      dotP(p, 'accent', 'p', 8), arrow(p, plus(p, Ap), 'given', 'Ap'),
      ...mx(scaleMx(J, th), P0, { name: 'A' }),
      ptext(1.9, 'eᴬp = p + Ap'), ptext(2.55, '+ A²p/2! + …'), ptext(3.4, 'p + Ap + A²p/2! ?', 'accent'));
  },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.25 }),
  tolerance: 0.2,
  truth: ({ th, a0 }) => seriesSums(th, polar(2, a0 * DEG), 2)[2]!,
  reveal: ({ th, a0 }) => {
    const p = polar(2, a0 * DEG), S = seriesSums(th, p, 8), lim = polar(2, a0 * DEG + th);
    return [{ k: 'polyline', pts: S, role: 'truth', width: 2 }, { k: 'dots', pts: S.slice(3), role: 'truth', size: 3 },
      { k: 'arc', c: [0, 0], r: 2, a0: a0 * DEG, a1: a0 * DEG + th, role: 'truth', width: 1.5 },
      dotP(lim, 'truth', 'eᴬp', 5), truthPoint(S[2]!, '3 terms')];
  },
  hints: ({ th, a0 }) => {
    const p = polar(2, a0 * DEG), Ap = sc(ap(J, p), th), q = plus(p, Ap), A2p = sc(p, -th * th);
    return [
      [ring(plus(p, sc(Ap, 0.5)), 0.5)],
      [arrow(q, plus(q, A2p), 'hint', 'A²p = A(Ap)', { width: 2.5 })],
      [zone(plus(q, sc(A2p, 0.5)), 0.9)],
      [pnote(4.2, `A²p = −${n(th * th)}p`), pnote(4.9, 'halve that arrow')],
    ];
  },
  misconceptions: [
    { test: (x, { th, a0 }) => { const p = polar(2, a0 * DEG); return d2(x, plus(plus(p, sc(ap(J, p), th)), sc(p, -th * th))) < 0.3; }, hint: () => [pnote(5.6, 'divide by 2!')] },
    { test: (x, { th, a0 }) => { const p = polar(2, a0 * DEG); return d2(x, plus(p, sc(ap(J, p), th))) < 0.3; }, hint: () => [pnote(5.6, 'add the A²p/2! term')] },
    { test: (x, { th, a0 }) => d2(x, polar(2, a0 * DEG + th)) < 0.3 && d2(x, seriesSums(th, polar(2, a0 * DEG), 2)[2]!) > 0.3, hint: () => [pnote(5.6, 'only three terms')] },
  ],
});

// ═════════════ linalg.commutator ═════════════
const comGap = defineProbe<{ a: number; b: number; p: V2 }, V2>({
  id: 'linalg.commutator/gap', concept: 'linalg.commutator', pattern: 'place-vector', prompt: 'Draw the gap from BAp to ABp.', difficulty: 3,
  generate: (r) => until(() => ({ ...twoMaps(r), p: r.pick(PTS) }), ({ a, b, p }) => {
    const A = mp(a).M, B = mp(b).M, ab = ap(mul(A, B), p), ba = ap(mul(B, A), p);
    return d2(ab, ba) > 0.5 && [ab, ba, ap(A, p), ap(B, p)].every((x) => inView(x)) && d2(ab, p) > 0.3 && d2(ab, plus(ba, [1, 0.5])) > 0.3;
  }, { a: 0, b: 2, p: [1, 1] }),
  scene: ({ a, b, p }) => {
    const A = mp(a).M, B = mp(b).M, Ap = ap(A, p), BAp = ap(B, Ap);
    return mapScene(dotP(p, 'accent', 'p'), arrow(p, Ap, 'fixed', undefined, { width: 2, dash: true }), dotP(Ap, 'fixed', 'Ap', 5), arrow(Ap, BAp, 'fixed', undefined, { width: 2, dash: true }), dotP(BAp, 'given', 'BAp', 8),
      ...mx(A, P0, { name: 'A' }), ...mx(B, P1, { name: 'B' }),
      { k: 'text', at: [P0[0] + 0.8, P0[1] - 1.7], text: mp(a).name, size: 16 }, { k: 'text', at: [P1[0] + 0.8, P1[1] - 1.7], text: mp(b).name, size: 16 },
      ptext(2.6, '[A,B]p = ABp − BAp'));
  },
  widget: ({ a, b, p }) => ({ k: 'vector', from: ap(mul(mp(b).M, mp(a).M), p), snap: 0.5 }),
  truth: ({ a, b, p }) => ap(mul(mp(a).M, mp(b).M), p),
  // the B-first path p → Bp → ABp (mirroring the given A-first path), then the gap between the two ends
  reveal: ({ a, b, p }) => {
    const Bp = ap(mp(b).M, p), ba = ap(mul(mp(b).M, mp(a).M), p), ab = ap(mul(mp(a).M, mp(b).M), p), mid = sc(plus(ab, ba), 0.5);
    return [arrow(p, Bp, 'truth', undefined, { width: 1.5, dash: true }), dotP(Bp, 'truth', 'Bp', 5), arrow(Bp, ab, 'truth', undefined, { width: 1.5, dash: true }),
      truthArrow(ba, ab), truthPoint(ab, 'ABp'), truthText(plus(mid, sc(perp2(unit(minus(ab, ba))), 0.45)), '[A,B]p', 16)];
  },
  hints: ({ a, b, p }) => [
    [cellBox(P1, 0, 0, 1, 1), note([P1[0] + 0.8, P1[1] - 2.2], 'B acts first')],
    [pnote(3.3, 'ABp: B, then A')],
    [zone(ap(mul(mp(a).M, mp(b).M), p))],
    [mark(ap(mp(b).M, p), 'Bp')],
  ],
  misconceptions: [
    { test: (q, { a, b, p }) => d2(q, ap(mul(mp(b).M, mp(a).M), p)) < 0.3, hint: () => [pnote(4.0, 'order matters here')] },
    { test: (q, { p }) => d2(q, p) < 0.3, hint: () => [pnote(4.0, 'apply both maps')] },
  ],
});

const MAPD: Record<string, M2> = Object.fromEntries([...MAPS.map((m) => [m.name, m.M] as const), ['double', [[2, 0], [0, 2]]] as const, ['shear up', [[1, 0], [1, 1]]] as const]);
const COMM: [string, string][] = [['turn 90°', 'turn −90°'], ['stretch x', 'stretch y'], ['stretch x', 'mirror'], ['double', 'shear'], ['double', 'turn 90°']];
const NONC: [string, string][] = [['turn 90°', 'shear'], ['stretch x', 'shear'], ['turn 90°', 'stretch x'], ['mirror', 'shear'], ['mirror', 'turn 90°'], ['shear', 'shear up']];
/** The L flag after both orders: AB filled, BA dashed. They coincide exactly when the pair commutes. */
const lshDash = (M: Mat, c: V2, s: number, role: Role): El2 => ({ k: 'polyline', pts: LSH.map((p) => plus(c, sc(ap(M, p), s))), closed: true, fill: false, role, width: 2, dash: true });
const bothOrders = ([m1, m2]: readonly [string, string], c: V2, s: number, role: Role): El2[] => { const A = MAPD[m1]!, B = MAPD[m2]!; return [lsh(mul(A, B), c, s, role), lshDash(mul(B, A), c, s, role)]; };
const CW_MAIN: V2 = [0, -0.4], CW_PANELS: V2[] = [[-5, 0.9], [-5, -2.1], [5, 0.9]];
const comWhich = defineProbe<{ opts: [string, string][]; good: number }, number>({
  id: 'linalg.commutator/which-commute', concept: 'linalg.commutator', pattern: 'pick-picture', prompt: 'Which pair gives AB = BA?', difficulty: 3,
  generate: (r) => {
    const c = r.pick(COMM), ns = r.shuffle([...NONC]).slice(0, 3);
    const opts = r.shuffle([c, ...ns]);
    return { opts, good: opts.indexOf(c) };
  },
  scene: () => scene2([-7.5, -3.4, 7.5, 3.4], ...axesAt(CW_MAIN, 1.9), lsh(I2, CW_MAIN, 1.3, 'fixed'), { k: 'text', at: [0, 2.6], text: 'AB = BA ?', size: 24 }),
  widget: ({ opts }) => ({
    k: 'choice', options: opts.map(([m1, m2]) => scene2([-3.6, -2, 3.6, 2.2],
      ...axesAt([-1.8, -0.2], 1.5), lsh(MAPD[m1]!, [-1.8, -0.2], 0.7, 'x'), { k: 'text', at: [-1.8, 1.75], text: m1, size: 15 },
      ...axesAt([1.8, -0.2], 1.5), lsh(MAPD[m2]!, [1.8, -0.2], 0.7, 'y'), { k: 'text', at: [1.8, 1.75], text: m2, size: 15 })),
  }),
  truth: ({ good }) => good,
  // the commuting pair: both orders land the flag in exactly the same place
  reveal: ({ opts, good }) => [...bothOrders(opts[good]!, CW_MAIN, 1.3, 'truth'), truthText([0, -2.9], `${opts[good]![0]} · ${opts[good]![1]}`, 18), truthText([3.4, -1.6], '[A,B] = 0', 18)],
  // the ladder works the wrong cards one by one: both orders drawn, and they differ
  hints: ({ opts, good }) => {
    const bad = opts.filter((_, k) => k !== good);
    const panel = (k: number): El2[] => [...axesAt(CW_PANELS[k]!, 1.0), ...bothOrders(bad[k]!, CW_PANELS[k]!, 0.5, 'hint'), note(plus(CW_PANELS[k]!, [0, 1.35]), `${bad[k]![0]} · ${bad[k]![1]}`, 13)];
    return [
      [note([5, -1.7], 'filled: A after B'), note([5, -2.4], 'dashed: B after A'), note([0, -2.9], 'try both orders')],
      panel(0),
      panel(1),
      panel(2),
    ];
  },
  misconceptions: [{ test: (p, { opts, good }) => p !== good && opts[p]!.some((m) => m.startsWith('shear')), hint: () => [note([3.4, -1.0], 'shears rarely commute')] }],
});
void commutes;

// ═════════════ linalg.svd ═════════════
const svdA = (s1: number, s2: number, phi: number, psi: number): M2 => mul(mul(rot2(phi), [[s1, 0], [0, s2]]), transpose(rot2(psi)));
const svdGen = (r: Rng) => until(() => ({ s1: r.pick([1.5, 2, 2.5, 3]), s2: r.pick([0.5, 1, 1.5]), phi: r.int(0, 11) * 15 * DEG, psi: r.int(0, 11) * 15 * DEG }), ({ s1, s2 }) => s1 - s2 >= 0.5, { s1: 2, s2: 1, phi: 30 * DEG, psi: 0 });
const svdAxis = defineProbe<{ s1: number; s2: number; phi: number; psi: number }, number>({
  id: 'linalg.svd/long-half-axis', concept: 'linalg.svd', pattern: 'set-value', prompt: 'How long is the ellipse’s long half-axis?', difficulty: 3,
  // only instances where the ellipse reaches ≥ 0.5 past both columns, so "longest column, rounded up" never wins
  generate: (r) => until(() => ({ s1: r.pick([2, 2.5, 3, 3.5]), s2: r.pick([0.5, 1, 1.5]), phi: r.int(0, 11) * 15 * DEG, psi: r.int(0, 23) * 15 * DEG }), ({ s1, s2, phi, psi }) => {
    const A = svdA(s1, s2, phi, psi);
    return s1 - s2 >= 1 && s1 - Math.max(len(colv(A, 0)), len(colv(A, 1))) >= 0.5;
  }, { s1: 3, s2: 0.5, phi: 30 * DEG, psi: 45 * DEG }),
  scene: ({ s1, s2, phi, psi }) => { const A = svdA(s1, s2, phi, psi); return mapScene({ k: 'circle', c: [0, 0], r: 1, role: 'fixed', dash: true }, ...arrowsOf(A, ['Ae₁', 'Ae₂']),
    ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ptext(2.1, 'circle → ellipse'), ptext(2.8, 'long half-axis?', 'accent')); },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ s1, s2, phi, psi }) => Math.round(Math.max(...svd(svdA(s1, s2, phi, psi)).S) * 2) / 2,
  reveal: ({ s1, s2, phi, psi }) => { const A = svdA(s1, s2, phi, psi); return [{ k: 'param', f: (t) => ap(A, [Math.cos(t), Math.sin(t)]), from: 0, to: TAU, role: 'truth', width: 3 }, truthArrow([0, 0], polar(s1, phi), `σ₁ = ${n(s1)}`)]; },
  hints: ({ s1, s2, phi, psi }) => {
    const A = svdA(s1, s2, phi, psi), mc = Math.max(len(colv(A, 0)), len(colv(A, 1)));
    return [
      [ring(colv(A, 0), 0.35), ring(colv(A, 1), 0.35)],
      [pnote(3.5, 'longest reach')],
      [{ k: 'dots', pts: Array.from({ length: 8 }, (_, k) => ap(A, polar(1, (k * TAU) / 8))), role: 'hint', size: 5 }, pnote(4.2, 'images of 8 arrows')],
      [{ k: 'dots', pts: Array.from({ length: 48 }, (_, k) => ap(A, polar(1, (k * TAU) / 48))), role: 'hint', size: 3 }, { k: 'circle', c: [0, 0], r: mc, role: 'hint', dash: true }, pnote(4.9, 'past the columns')],
    ];
  },
  misconceptions: [
    { test: (p, { s2 }) => Math.abs(p - s2) < 0.25, hint: () => [pnote(4.9, 'that is the short one')] },
    { test: (p, { s1, s2, phi, psi }) => { const A = svdA(s1, s2, phi, psi), mc = Math.max(len(colv(A, 0)), len(colv(A, 1))); return s1 - mc >= 0.4 && Math.abs(p - mc) < 0.25; }, hint: () => [pnote(4.9, 'ellipse reaches further')] },
  ],
});

// σ₁ from AᵀA: Aᵀ turns back and stretches again, so AᵀA stretches its eigen-directions by σ², and σ = √λ.
// Pool: whole-number A with a tilted AᵀA (off-diagonal ≠ 0), σ₁ ≤ 3.9 on the slider, σ₁ clearly above σ₂ and above the longest column.
const SVD_ATA: M2[] = (() => {
  const out: M2[] = [];
  for (let a = -3; a <= 3; a++) for (let b = -3; b <= 3; b++) for (let c = -3; c <= 3; c++) for (let d = -3; d <= 3; d++) {
    const p = a * a + c * c, q = a * b + c * d, s = b * b + d * d, tr = p + s, rt = Math.sqrt(tr * tr - 4 * (p * s - q * q));
    const s1 = Math.sqrt((tr + rt) / 2), s2 = Math.sqrt(Math.max((tr - rt) / 2, 0));
    if (a * d - b * c === 0 || q === 0 || s1 > 3.9 || s1 - s2 < 0.6 || s1 - Math.sqrt(Math.max(p, s)) < 0.2) continue;
    out.push([[a, b], [c, d]]);
  }
  return out;
})();
const ata = (A: Mat): M2 => mul(transpose(A), A);
const svdAta = defineProbe<{ A: M2 }, number>({
  id: 'linalg.svd/from-ata', concept: 'linalg.svd', pattern: 'set-value', prompt: 'Use AᵀA: how far can A stretch?', difficulty: 3,
  generate: (r) => ({ A: r.pick(SVD_ATA) }),
  scene: ({ A }) => mapScene({ k: 'circle', c: [0, 0], r: 1, role: 'fixed', dash: true }, ...arrowsOf(A, ['Ae₁', 'Ae₂']),
    ...mx(A, P0, { name: 'A', colRoles: ['x', 'y'] }), ...mx(ata(A), P1, { name: 'AᵀA' }), ptext(2.1, 'circle → ellipse'), ptext(2.8, 'σ₁ = ?', 'accent')),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.1, display: 'slider', start: 0 }),
  tolerance: 0.15,
  truth: ({ A }) => Math.max(...svd(A).S),
  reveal: ({ A }) => {
    const { S } = svd(A), s1 = Math.max(...S), { values, vectors } = symEig(ata(A)), k = values[0]! > values[1]! ? 0 : 1, l = values[k]!;
    return [{ k: 'param', f: (t) => ap(A, [Math.cos(t), Math.sin(t)]), from: 0, to: TAU, role: 'truth', width: 3 }, truthArrow([0, 0], ap(A, colv(vectors, k)), `σ₁ = ${n(s1)}`),
      truthText(PT(3.5), `√${n(l)} = ${n(s1)}`)];
  },
  hints: ({ A }) => {
    const M = ata(A), { values } = symEig(M), l1 = Math.max(...values), l2 = Math.min(...values);
    return [
      [cellBox(P1, 0, 0, 1, 1)],
      [pnote(3.5, 'σ² = λ of AᵀA')],
      [pnote(4.2, `λ² − ${n(trace(M))}λ + ${n(det(M))} = 0`)],
      [pnote(4.9, `λ = ${n(l1)} or ${n(l2)}`), { k: 'dots', pts: Array.from({ length: 16 }, (_, j) => ap(A, polar(1, (j * TAU) / 16))), role: 'hint', size: 4 }],
    ];
  },
  misconceptions: [
    { test: (p, { A }) => { const l = Math.max(...symEig(ata(A)).values); return Math.abs(p - l) < 0.2 && Math.abs(Math.sqrt(l) - l) > 0.4; }, hint: () => [pnote(5.6, 'σ is the square root')] },
    { test: (p, { A }) => Math.abs(p - Math.min(...svd(A).S)) < 0.2, hint: () => [pnote(5.6, 'that is the short one')] },
    { test: (p, { A }) => { const mc = Math.max(len(colv(A, 0)), len(colv(A, 1))), s1 = Math.max(...svd(A).S); return s1 - mc >= 0.4 && Math.abs(p - mc) < 0.2; }, hint: () => [pnote(5.6, 'ellipse reaches further')] },
  ],
});

const svdSend = defineProbe<{ s1: number; s2: number; phi: number; psi: number; refl: boolean; k: number }, V2>({
  id: 'linalg.svd/send-input', concept: 'linalg.svd', pattern: 'place-vector', prompt: 'Draw where A sends the marked input.', difficulty: 3,
  // the untouched vector (1, 0.5) is never already the answer
  generate: (r) => until(() => ({ ...until(() => svdGen(r), ({ phi, psi }) => lineDiff(phi, psi) > 20 * DEG && lineDiff(phi, psi + PI / 2) > 20 * DEG, { s1: 2, s2: 1, phi: 60 * DEG, psi: 0 }), refl: r() < 0.3, k: r.int(0, 1) }),
    ({ s1, s2, phi, refl, k }) => d2(k === 0 ? polar(s1, phi) : sc(refl ? sc(perp2(polar(1, phi)), -1) : perp2(polar(1, phi)), s2), [1, 0.5]) > 0.6,
    { s1: 2, s2: 1, phi: 60 * DEG, psi: 0, refl: false, k: 0 }),
  scene: ({ s1, s2, phi, psi, refl, k }) => {
    const v = [polar(1, psi), perp2(polar(1, psi))], u = [polar(1, phi), refl ? sc(perp2(polar(1, phi)), -1) : perp2(polar(1, phi))];
    return mapScene({ k: 'circle', c: [0, 0], r: 1, role: 'fixed', dash: true },
      arrow([0, 0], sc(u[0]!, 3.4), 'fixed', 'u₁', { width: 1.5, dash: true }), arrow([0, 0], sc(u[1]!, 3.4), 'fixed', 'u₂', { width: 1.5, dash: true }),
      arrow([0, 0], v[0]!, k === 0 ? 'accent' : 'given', k === 0 ? 'v₁ → ?' : 'v₁'), arrow([0, 0], v[1]!, k === 1 ? 'accent' : 'given', k === 1 ? 'v₂ → ?' : 'v₂'),
      ptext(0.4, `σ₁ = ${n(s1)}`), ptext(1.1, `σ₂ = ${n(s2)}`), ptext(1.8, 'turn, stretch, turn'));
  },
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.1 }),
  tolerance: 0.25,
  truth: ({ s1, s2, phi, refl, k }) => (k === 0 ? polar(s1, phi) : sc(refl ? sc(perp2(polar(1, phi)), -1) : perp2(polar(1, phi)), s2)),
  reveal: ({ s1, s2, phi, refl, k }) => {
    const u1 = polar(1, phi), u2 = refl ? sc(perp2(u1), -1) : perp2(u1);
    return [{ k: 'param', f: (t) => plus(sc(u1, s1 * Math.cos(t)), sc(u2, s2 * Math.sin(t))), from: 0, to: TAU, role: 'truth', width: 1.5 },
      truthArrow([0, 0], k === 0 ? sc(u1, s1) : sc(u2, s2), k === 0 ? 'σ₁u₁' : 'σ₂u₂')];
  },
  hints: ({ s1, s2, phi, psi, refl, k }) => {
    const uk = k === 0 ? polar(1, phi) : refl ? sc(perp2(polar(1, phi)), -1) : perp2(polar(1, phi)), vk = k === 0 ? polar(1, psi) : perp2(polar(1, psi)), sk = k === 0 ? s1 : s2;
    return [
      [ring(vk, 0.3)],
      [pnote(2.5, k === 0 ? 'v₁ → u₁ line' : 'v₂ → u₂ line')],
      [zone(sc(uk, sk), 0.8)],
      [arrow([0, 0], uk, 'hint', `× ${n(sk)}`, { dash: true })],
    ];
  },
  misconceptions: [
    { test: (p, { s1, s2, psi, k }) => d2(p, k === 0 ? polar(s1, psi) : sc(perp2(polar(1, psi)), s2)) < 0.3, hint: () => [pnote(3.2, 'turn onto u')] },
    { test: (p, { s1, s2, phi, refl, k }) => d2(p, sc(k === 0 ? polar(1, phi) : refl ? sc(perp2(polar(1, phi)), -1) : perp2(polar(1, phi)), k === 0 ? s2 : s1)) < 0.3, hint: () => [pnote(3.2, 'match the index')] },
  ],
});

// ═════════════ linalg.pseudo-inverse ═════════════
const piShort = defineProbe<{ u: V2; w: V2; s: number }, V2>({
  id: 'linalg.pseudo-inverse/shortest-input', concept: 'linalg.pseudo-inverse', pattern: 'place-point', prompt: 'Many inputs reach b: place the shortest.', difficulty: 3,
  generate: (r) => until(() => ({ u: r.pick(US), w: r.pick(WS), s: r.pick([-5, -4, -3, -2, -1, 1, 2, 3, 4, 5]) }), ({ u, w, s }) => {
    const xp = sc(w, s / (w[0] ** 2 + w[1] ** 2));
    return inView(xp, 3, 3) && len(xp) >= 0.9 && d2(xp, [-4.5, 3.2]) > 1 && outer(u, w).flat().every((x) => Math.abs(x) <= 4);
  }, { u: [1, 1], w: [1, 2], s: 5 }),
  scene: ({ u, w, s }) => {
    const A = outer(u, w), xp = sc(w, s / (w[0] ** 2 + w[1] ** 2)), dir = perp2(w);
    return mapScene(...lineThru(xp, dir, 'given', { dash: true, width: 2.5 }), { k: 'text', at: plus(plus(xp, sc(unit(dir), 2.6)), sc(unit(w), 0.45 * Math.sign(s))), text: 'Ax = b', size: 16 },
      dotP([0, 0], 'fixed', '0', 6), ...mx(A, P0, { name: 'A' }), ...mx(colMx(sc(u, s)), P1, { name: 'b' }), ptext(2.1, 'all x here work'));
  },
  widget: () => ({ k: 'point', start: [-4.5, 3.2], snap: 0.1 }),
  tolerance: 0.25,
  truth: ({ u, w, s }) => { const A = outer(u, w); return v2s(mulV(pinv(A), sc(u, s))); },
  reveal: ({ w, s }) => { const xp = sc(w, s / (w[0] ** 2 + w[1] ** 2)); return [{ k: 'segment', a: [0, 0], b: xp, role: 'truth', width: 3 }, truthPoint(xp, 'x⁺')]; },
  hints: ({ w, s }) => {
    const xp = sc(w, s / (w[0] ** 2 + w[1] ** 2)), d = unit(perp2(w));
    return [
      [ring([0, 0], 0.4), pnote(2.8, 'closest to 0')],
      [pnote(3.5, 'perpendicular to line')],
      [{ k: 'segment', a: minus(xp, sc(d, 1.3)), b: plus(xp, sc(d, 0.8)), role: 'hint', width: 7 }],
      [...seg([0, 0], sc(unit(w), 4 * Math.sign(s)), 'hint', { dash: true, width: 2 })],
    ];
  },
  misconceptions: [{
    test: (p, { w, s }) => { const xp = sc(w, s / (w[0] ** 2 + w[1] ** 2)); const ints: V2[] = []; if (w[0]) ints.push([s / w[0], 0]); if (w[1]) ints.push([0, s / w[1]]); return ints.some((q) => d2(q, xp) > 0.4 && d2(p, q) < 0.3); },
    hint: () => [pnote(4.2, 'a shorter one exists')],
  }],
});

const piClose = defineProbe<{ u: V2; w: V2; b: V2 }, V2>({
  id: 'linalg.pseudo-inverse/closest-output', concept: 'linalg.pseudo-inverse', pattern: 'place-point', prompt: 'No x hits b: place the closest Ax.', difficulty: 3,
  generate: (r) => until(() => ({ u: r.pick(US), w: r.pick(WS), b: [r.int(-3, 3), r.int(-3, 3)] as V2 }), ({ u, w, b }) => {
    const pr = sc(u, (u[0] * b[0] + u[1] * b[1]) / (u[0] ** 2 + u[1] ** 2));
    const vert: V2 = [b[0], (b[0] * u[1]) / u[0]];
    return Math.abs(cross2(u, b)) >= 1 && inView(pr) && d2(pr, vert) > 0.5 && outer(u, w).flat().every((x) => Math.abs(x) <= 4) && d2(pr, b) > 0.6 && len(pr) > 0.6;
  }, { u: [1, 1], w: [1, 0], b: [-1, 3] }),
  scene: ({ u, w, b }) => mapScene(...lineThru([0, 0], u, 'fixed', { dash: true, width: 2.5 }), { k: 'text', at: plus(sc(unit(u), -3.3), [0.5, -0.4]), text: 'all Ax', size: 16 },
    dotP(b, 'accent', 'b', 8), ...mx(outer(u, w), P0, { name: 'A' }), ptext(2.1, 'Ax = b: none')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  tolerance: 0.25,
  truth: ({ u, w, b }) => { const A = outer(u, w); return ap(A, mulV(pinv(A), b)); },
  reveal: ({ u, b }) => { const pr = sc(u, (u[0] * b[0] + u[1] * b[1]) / (u[0] ** 2 + u[1] ** 2)); return [{ k: 'segment', a: b, b: pr, role: 'truth', dash: true, width: 2.5 }, truthPoint(pr, 'Ax⁺')]; },
  hints: ({ u, b }) => {
    const pr = sc(u, (u[0] * b[0] + u[1] * b[1]) / (u[0] ** 2 + u[1] ** 2)), d = unit(u);
    return [
      [ring(b, 0.4)],
      [pnote(2.8, 'perpendicular drop')],
      [{ k: 'segment', a: minus(pr, sc(d, 1.2)), b: plus(pr, sc(d, 0.9)), role: 'hint', width: 7 }],
      [{ k: 'segment', a: b, b: plus(b, sc(minus(pr, b), 0.5)), role: 'hint', dash: true, width: 2.5 }],
    ];
  },
  misconceptions: [
    { test: (p, { u, b }) => d2(p, [b[0], (b[0] * u[1]) / u[0]]) < 0.3, hint: () => [pnote(3.5, 'perpendicular, not vertical')] },
    { test: (p, { u, b }) => d2(p, [(b[1] * u[0]) / u[1], b[1]]) < 0.3, hint: () => [pnote(3.5, 'perpendicular, not sideways')] },
  ],
});

// Both halves at once: b is off the range AND many inputs reach the nearest output. Outputs left, inputs right.
const PO: V2 = [-4.8, -0.2], PI_: V2 = [4.8, -0.2], PHW = 3.3, PHH = 3.3;
const panelGrid = (c: V2, title: string): El2[] => {
  const els: El2[] = [];
  for (let i = -3; i <= 3; i++) {
    els.push({ k: 'segment', a: [c[0] + i, c[1] - PHH], b: [c[0] + i, c[1] + PHH], role: 'fixed', width: i === 0 ? 1.6 : 0.8, opacity: i === 0 ? 0.9 : 0.35 });
    els.push({ k: 'segment', a: [c[0] - PHW, c[1] + i], b: [c[0] + PHW, c[1] + i], role: 'fixed', width: i === 0 ? 1.6 : 0.8, opacity: i === 0 ? 0.9 : 0.35 });
  }
  els.push({ k: 'text', at: [c[0], c[1] + PHH + 0.45], text: title, role: 'fixed', size: 16 });
  return els;
};
const inBox = (p: V2, m = 0.3) => Math.abs(p[0]) <= PHW - m && Math.abs(p[1]) <= PHH - m;
const piParts = ({ u, w, b }: { u: V2; w: V2; b: V2 }) => {
  const c = (u[0] * b[0] + u[1] * b[1]) / (u[0] ** 2 + u[1] ** 2);       // Ax⁺ = c·u, the nearest output
  return { Ax: sc(u, c), xp: sc(w, c / (w[0] ** 2 + w[1] ** 2)), c };     // wᵀx = c is every input that reaches it
};
const piBoth = defineProbe<{ u: V2; w: V2; b: V2 }, V2>({
  id: 'linalg.pseudo-inverse/both-steps', concept: 'linalg.pseudo-inverse', pattern: 'place-point', prompt: 'Place the input A⁺ picks for b.', difficulty: 4,
  generate: (r) => until(() => ({ u: r.pick(US), w: r.pick(WS), b: [r.int(-3, 3), r.int(-3, 3)] as V2 }), ({ u, w, b }) => {
    const { Ax, xp } = piParts({ u, w, b });
    return Math.abs(cross2(u, b)) >= 1 && inBox(b) && inBox(Ax) && inBox(xp, 0.5) && len(xp) >= 0.8 && d2(Ax, b) > 0.6 && len(Ax) > 0.6 && outer(u, w).flat().every((x) => Math.abs(x) <= 4)
      && Math.abs(cross2(u, w)) > 0.5 && d2(xp, b) > 0.6 && d2(xp, Ax) > 0.6 && d2(plus(PI_, xp), plus(PI_, [-2.6, 2.6])) > 1;
  }, { u: [1, 1], w: [1, 2], b: [-1, 3] }),
  scene: ({ u, w, b }) => scene2([-8.4, -3.9, 8.4, 3.9], ...panelGrid(PO, 'outputs'), ...panelGrid(PI_, 'inputs'),
    ...lineThru(PO, u, 'fixed', { dash: true, width: 2.5 }, [PO[0] - PHW, PO[1] - PHH, PO[0] + PHW, PO[1] + PHH]), { k: 'text', at: plus(PO, plus(sc(unit(u), -2.6), sc(perp2(unit(u)), 0.45))), text: 'all Ax', size: 15 },
    dotP(plus(PO, b), 'accent', 'b', 8), dotP(PI_, 'fixed', '0', 5),
    ...mx(outer(u, w), [-0.8, 1.9], { name: 'A' }), { k: 'text', at: [0, 0.0], text: '← A', size: 18 }),
  widget: () => ({ k: 'point', start: plus(PI_, [-2.6, 2.6]), snap: 0.1 }),
  tolerance: 0.25,
  truth: ({ u, w, b }) => plus(PI_, v2s(mulV(pinv(outer(u, w)), b))),
  reveal: (i) => {
    const { Ax, xp } = piParts(i), BX = [PI_[0] - PHW, PI_[1] - PHH, PI_[0] + PHW, PI_[1] + PHH];
    return [{ k: 'segment', a: plus(PO, i.b), b: plus(PO, Ax), role: 'truth', dash: true, width: 2 }, truthPoint(plus(PO, Ax), 'Ax⁺'),
      ...lineThru(plus(PI_, xp), perp2(i.w), 'truth', { dash: true, width: 1.5 }, BX), { k: 'segment', a: PI_, b: plus(PI_, xp), role: 'truth', width: 3 }, truthPoint(plus(PI_, xp), 'x⁺')];
  },
  hints: (i) => {
    const { Ax, xp } = piParts(i), BX = [PI_[0] - PHW, PI_[1] - PHH, PI_[0] + PHW, PI_[1] + PHH];
    return [
      [ring(plus(PO, i.b), 0.4), note([PO[0], PO[1] - PHH - 0.35], 'nearest output first', 15)],
      [{ k: 'segment', a: plus(PO, i.b), b: plus(PO, Ax), role: 'hint', dash: true, width: 2.5 }, mark(plus(PO, Ax), 'Ax⁺')],
      [...lineThru(plus(PI_, xp), perp2(i.w), 'hint', { dash: true, width: 2.5 }, BX), note([PI_[0], PI_[1] - PHH - 0.35], 'every x reaching Ax⁺', 15)],
      [...seg(PI_, plus(PI_, sc(unit(i.w), 3.2 * Math.sign(xp[0] * i.w[0] + xp[1] * i.w[1]))), 'hint', { dash: true, width: 2 }, BX), note(plus(PI_, [-1.8, -2.4]), 'shortest: ⊥ from 0', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { b }) => d2(p, plus(PI_, b)) < 0.3, hint: () => [note([0, -3.6], 'b is an output')] },
    { test: (p, i) => d2(p, plus(PI_, piParts(i).Ax)) < 0.3, hint: () => [note([0, -3.6], 'that is Ax⁺, an output')] },
    { test: (p, i) => { const q = minus(p, PI_), { xp, c } = piParts(i); return Math.abs(i.w[0] * q[0] + i.w[1] * q[1] - c) < 0.2 && d2(q, xp) > 0.4; }, hint: () => [note([0, -3.6], 'a shorter one exists')] },
  ],
});

// ═════════════ linalg.transpose-product ═════════════
const tpOrder = defineProbe<{ fs: string[]; tr: boolean[]; shown: number[] }, number[]>({
  id: 'linalg.transpose-product/order-tiles', concept: 'linalg.transpose-product', pattern: 'order-steps', prompt: 'Build the transposed product from the tiles.', difficulty: 2,
  generate: (r) => {
    const fs = r.shuffle(['A', 'B', 'C', 'D']).slice(0, 3);
    const k = r() < 0.4 ? r.int(0, 2) : -1;
    const tr = [0, 1, 2].map((i) => i === k);
    const shown = until(() => r.shuffle([0, 1, 2]), (s) => !(s[0] === 0 && s[1] === 1 && s[2] === 2) && !(s[0] === 2 && s[1] === 1 && s[2] === 0), [1, 2, 0]);
    return { fs, tr, shown };
  },
  scene: ({ fs, tr }) => scene2([-6, -2.6, 6, 2.6],
    { k: 'text', at: [-2.7, 1.2], text: '(', size: 34 },
    ...fs.map((f, i): El2 => ({ k: 'text', at: [-1.6 + 1.6 * i, 1.2], text: f + (tr[i] ? 'ᵀ' : ''), size: 34 })),
    { k: 'text', at: [2.7, 1.2], text: ')ᵀ', size: 34 }, { k: 'text', at: [-3.6, -1.0], text: '=', size: 30 },
    ...[-2, 0, 2].map((x): El2 => rect([x - 0.65, -0.55], [x + 0.65, -1.45], 'fixed'))),
  widget: ({ fs, tr, shown }) => ({ k: 'order', tiles: shown.map((i) => fs[i]! + (tr[i] ? '' : 'ᵀ')) }),
  truth: ({ shown }) => [shown.indexOf(2), shown.indexOf(1), shown.indexOf(0)],
  reveal: ({ fs, tr }) => [2, 1, 0].map((i, k): El2 => truthText([-2 + 2 * k, -1.0], fs[i]! + (tr[i] ? '' : 'ᵀ'), 26)),
  hints: ({ fs, tr }) => [
    [ring([1.6, 1.2], 0.6)],
    [note([4.4, 1.2], 'order reverses'), nudge([1.4, 0.6], [-1.8, -0.4])],
    [note([-2, -1.0], fs[2]! + (tr[2] ? '' : 'ᵀ'))],
    [note([0, -1.0], fs[1]! + (tr[1] ? '' : 'ᵀ'))],
  ],
  misconceptions: [{ test: (p, { shown }) => p[0] === shown.indexOf(0) && p[1] === shown.indexOf(1) && p[2] === shown.indexOf(2), hint: () => [note([4.4, -1.0], 'reverse the order')] }],
});

const tpProdEntry = defineProbe<{ A: M2; B: M2; i: number; j: number }, number>({
  id: 'linalg.transpose-product/entry', concept: 'linalg.transpose-product', pattern: 'set-value', prompt: 'Which number goes at the ?', difficulty: 2,
  generate: (r) => until(() => { const i = r.int(0, 1); return { A: randM(r, 0, 3), B: randM(r, 0, 3), i, j: 1 - i }; }, ({ A, B, i, j }) => {
    const P = mul(A, B); return e(P, j, i) >= 1 && e(P, i, j) !== e(P, j, i);
  }, { A: [[1, 2], [3, 1]], B: [[2, 0], [1, 1]], i: 0, j: 1 }),
  scene: ({ i, j, A, B }) => scene2([-7, -2.6, 7, 2.6],
    ...mx(A, [-6.2, 1.0], { name: 'A' }), ...mx(B, [-3.4, 1.0], { name: 'B' }),
    ...mx([0, 1].map((a) => [0, 1].map((b) => (a === i && b === j ? '?' : '·'))), [1.6, 1.0], { name: '(AB)ᵀ', cell: (a, b) => (a === i && b === j ? 'accent' : 'fixed') })),
  widget: () => ({ k: 'value', min: 0, max: 18, step: 1, display: 'slider', start: 0 }),
  truth: ({ A, B, i, j }) => e(mul(A, B), j, i),
  reveal: ({ A, B, i, j }) => [truthText(cellC([1.6, 1.0], i, j), n(e(mul(A, B), j, i)))],
  hints: ({ A, B, i, j }) => [
    [ring(cellC([1.6, 1.0], i, j), 0.4)],
    [note([2.4, -1.2], `= AB at (${j + 1}, ${i + 1})`)],
    [cellBox([-6.2, 1.0], j, 0, j, 1), cellBox([-3.4, 1.0], 0, i, 1, i)],
    [note([-4.0, -1.6], `${e(A, j, 0)}·${e(B, 0, i)} + …`)],
  ],
  misconceptions: [
    { test: (p, { A, B, i, j }) => p === e(mul(A, B), i, j), hint: () => [note([2.4, -1.9], 'swap the indices')] },
    { test: (p, { A, B, i, j }) => p === e(mul(B, A), j, i) && p !== e(mul(A, B), j, i), hint: () => [note([2.4, -1.9], 'BᵀAᵀ, not AᵀBᵀ')] },
  ],
});

export const probes = [
  matColumn, matRead, mvMix, mvNumbers, lmCorner, lmWhich, mmPoint, mmPick, ncSquare, ncArrow, idPick, idTimes,
  tpEntry, tpColumn, invUndo, invTurn, detArea, detBox, lsTarget, lsCount, rkShape, rk3d, nsDir, nsShift, rgSet, rgReach,
  orFrame, orPick, symFill, symWhich, skFill, skCross, eigFan, eigStretch, ceLines, ceAngle, trRot, trEig, qfPick, qfHeight,
  pdBreak, pdWhich, hfValue, hfWhich, ellSketch, ellAxis, cobBtoA, cobAtoB, blkWhich, blkPoint, vsClosed, vsFuncs,
  meSteps, meSketch, comGap, comWhich, svdAxis, svdSend, piShort, piClose, tpOrder, tpProdEntry,
  lmImages, mmColumn, mmEntry, svdAta, piBoth, meSeries, trOther, orUndo,
];
export type { El3 };
