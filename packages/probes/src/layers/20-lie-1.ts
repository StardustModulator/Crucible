// Lie layer, part 1: smooth maps and manifolds, charts and atlases, tangent and cotangent spaces,
// tangent maps, bundles, vector fields and flows, Lie derivatives, brackets of fields and Lie algebras.
// Pictures: deformed grids, graphs of maps, globes drawn with their latitude–longitude grid (a 2D
// orthographic view so points can be placed exactly), skewed chart grids, arrow fields, phase planes,
// commutator loops and 3D cross products. Given things to watch are violet (accent).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, note3, nudge3,
  truthPoint, truthArrow, truthText, shuffled, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Rng,
} from '../kit.ts';
import { rk4, angleDiff, wrap, cross, homog, rotY, rotZ, mul, rank, type Mat } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type F2 = (p: V2) => V2;
type Box4 = readonly [number, number, number, number];
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const dst = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const perpP = (a: V2): V2 => [-a[1], a[0]];
const dotP = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const u2 = (t: number): V2 => [Math.cos(t), Math.sin(t)];
const rotP = (a: V2, t: number): V2 => [a[0] * Math.cos(t) - a[1] * Math.sin(t), a[0] * Math.sin(t) + a[1] * Math.cos(t)];
const LET = (k: number) => String.fromCharCode(65 + k);
const fv = (v: readonly number[]) => `(${v.map((x) => n(cl(x))).join(', ')})`;
const last = <T,>(xs: readonly T[]): T => xs[xs.length - 1]!;
const range = (a: number, b: number, s = 1) => { const o: number[] = []; for (let x = a; x <= b + 1e-9; x += s) o.push(cl(x)); return o; };
const sgnTxt = (x: number) => (x > 0 ? `+${n(x)}` : n(x));

const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: { closed?: boolean; fill?: boolean; dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const circ = (c: V2, r: number, role: Role = 'given', ex: { fill?: boolean; width?: number; dash?: boolean; opacity?: number } = {}): El2 => ({ k: 'circle', c, r, role, ...ex });
const grid = (labels?: number): El2 => ({ k: 'grid', step: 1, role: 'fixed', ...(labels ? { labels } : {}) });
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 26): El2 => ({ k: 'matrix', at, rows, role, cell });
/** A matrix centred on `c` (the stage draws matrices from their top-left corner, sized in px). */
function matC(c: V2, rows: readonly (readonly number[])[], view: Box4, role: Role = 'given', cell = 34): El2 {
  const k = Math.min(1380 / (view[2] - view[0]), 680 / (view[3] - view[1])), fs = Math.max(11, Math.min(22, (15 * cell) / 34));
  const wpx = rows[0]!.map((_, j) => Math.max(cell * 1.4, ...rows.map((r) => n(r[j]!).length * fs * 0.62 + fs * 0.9))).reduce((a, b) => a + b, 0) + 16;
  return { k: 'matrix', at: [c[0] - wpx / 2 / k, c[1] + (rows.length * cell) / 2 / k], rows, role, cell };
}
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'fixed', width = 1.5, ex: { fill?: boolean; dash?: boolean; opacity?: number } = {}): El2 =>
  poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role, width, { closed: true, ...ex });
const circlePts = (c: V2, r: number, N = 64, a0 = 0, a1 = 2 * PI): V2[] => Array.from({ length: N + 1 }, (_, k) => addP(c, mulP(u2(a0 + ((a1 - a0) * k) / N), r)));
/** A curved arrow along a circle from angle a0 to a1. */
const arcArrow = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', width = 2.2, label?: string): El2[] => {
  const pts = circlePts(c, r, 16, a0, a1);
  return [poly(pts.slice(0, -1), role, width), arr(pts[pts.length - 2]!, last(pts), role, label, width)];
};
/** Lines of a skewed chart through o with basis e1, e2: u = const and v = const for |u|,|v| ≤ m. */
const chartGrid = (o: V2, e1: V2, e2: V2, m: number, role: Role = 'fixed', width = 1): El2[] => range(-m, m).flatMap((k): El2[] => [
  seg(addP(o, addP(mulP(e1, k), mulP(e2, -m))), addP(o, addP(mulP(e1, k), mulP(e2, m))), role, width),
  seg(addP(o, addP(mulP(e2, k), mulP(e1, -m))), addP(o, addP(mulP(e2, k), mulP(e1, m))), role, width),
]);
/** Arrows of a field at chosen points; length ∝ magnitude (times s), capped at L. */
function quiver(F: F2, pts: readonly V2[], role: Role, s = 0.45, L = 0.8, width = 1.8): El2[] {
  return pts.flatMap((p): El2[] => {
    const d = F(p), m = lenP(d);
    if (!(m > 1e-9) || !Number.isFinite(m)) return [pt(p, role, 2.5)];
    const k = Math.min(s, L / m);
    return [arr(p, [p[0] + d[0] * k, p[1] + d[1] * k], role, undefined, width)];
  });
}
const gridPts = (x0: number, x1: number, y0: number, y1: number, step = 1): V2[] => {
  const out: V2[] = [];
  for (let x = x0; x <= x1 + 1e-9; x += step) for (let y = y0; y <= y1 + 1e-9; y += step) out.push([cl(x), cl(y)]);
  return out;
};
/** Follow ṗ = F(p) for (signed) time T with RK4; returns the path. */
function flow(F: F2, p0: V2, T: number, N = 48): V2[] {
  const h = T / N, out: V2[] = [p0]; let x = [p0[0], p0[1]];
  for (let k = 0; k < N; k++) { x = rk4((_t, y) => { const d = F([y[0]!, y[1]!]); return [d[0], d[1]]; }, 0, x, h); out.push([x[0]!, x[1]!]); }
  return out;
}
const flowEnd = (F: F2, p0: V2, T: number) => clP(last(flow(F, p0, T, 80)));
type J2 = [[number, number], [number, number]];
/** Jacobian of a planar field by central differences. */
function jac(F: F2, p: V2): J2 {
  const h = 1e-5, fx1 = F([p[0] + h, p[1]]), fx0 = F([p[0] - h, p[1]]), fy1 = F([p[0], p[1] + h]), fy0 = F([p[0], p[1] - h]);
  return [[(fx1[0] - fx0[0]) / (2 * h), (fy1[0] - fy0[0]) / (2 * h)], [(fx1[1] - fx0[1]) / (2 * h), (fy1[1] - fy0[1]) / (2 * h)]];
}
const mv = (A: readonly (readonly number[])[], v: V2): V2 => [A[0]![0]! * v[0] + A[0]![1]! * v[1], A[1]![0]! * v[0] + A[1]![1]! * v[1]];
const mT = (A: readonly (readonly number[])[]): J2 => [[A[0]![0]!, A[1]![0]!], [A[0]![1]!, A[1]![1]!]];
const mm = (A: readonly (readonly number[])[], B: readonly (readonly number[])[]): J2 => [
  [A[0]![0]! * B[0]![0]! + A[0]![1]! * B[1]![0]!, A[0]![0]! * B[0]![1]! + A[0]![1]! * B[1]![1]!],
  [A[1]![0]! * B[0]![0]! + A[1]![1]! * B[1]![0]!, A[1]![0]! * B[0]![1]! + A[1]![1]! * B[1]![1]!]];
const det2 = (A: readonly (readonly number[])[]) => A[0]![0]! * A[1]![1]! - A[0]![1]! * A[1]![0]!;
const inv2 = (A: readonly (readonly number[])[]): J2 => { const d = det2(A); return [[A[1]![1]! / d, -A[0]![1]! / d], [-A[1]![0]! / d, A[0]![0]! / d]]; };
/** Lie bracket [X, Y](p) = (∂Y/∂q) X − (∂X/∂q) Y. */
const br = (X: F2, Y: F2, p: V2): V2 => clP(subP(mv(jac(Y, p), X(p)), mv(jac(X, p), Y(p))));
/** The four-leg loop: ε along X, Y, −X, −Y. */
function loop4(X: F2, Y: F2, q0: V2, eps: number): { legs: V2[][]; end: V2 } {
  const legs: V2[][] = []; let q = q0;
  for (const [g, s] of [[X, 1], [Y, 1], [X, -1], [Y, -1]] as [F2, number][]) { const path = flow(g, q, s * eps, 40); legs.push(path); q = last(path); }
  return { legs, end: clP(q) };
}
/** Choose 4 cards from a pool with at least one that fits and one that does not. */
function pickFour<T>(r: Rng, pool: readonly T[], ok: (t: T) => boolean): T[] {
  const yes = r.shuffle(pool.filter(ok)), no = r.shuffle(pool.filter((t) => !ok(t)));
  const ny = Math.max(1, Math.min(yes.length, 3, r.int(1, 3), 4 - Math.min(1, no.length)));
  return r.shuffle([...yes.slice(0, ny), ...no.slice(0, 4 - ny)]);
}
const fitIdx = <T,>(xs: readonly T[], ok: (t: T) => boolean) => xs.map((x, i) => (ok(x) ? i : -1)).filter((i) => i >= 0);
const letters = (idx: readonly number[]) => idx.map(LET).join(' · ');
/** Small text card for formula choices. */
const fcard = (f: string, size = 20): Scene2 => scene2([-2, -1.1, 2, 1.1], txt([0, 0], f, size));

// ── a globe drawn in 2D (orthographic view) ──
interface Cam { az: number; el: number; R: number; c: V2 }
const sph = (lat: number, lon: number): V3 => [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];
const eNorth = (lat: number, lon: number): V3 => [-Math.sin(lat) * Math.cos(lon), -Math.sin(lat) * Math.sin(lon), Math.cos(lat)];
const eEast = (_lat: number, lon: number): V3 => [-Math.sin(lon), Math.cos(lon), 0];
const d3 = (a: V3, b: V3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const add3 = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mul3 = (a: V3, s: number): V3 => [a[0] * s, a[1] * s, a[2] * s];
const camR = (k: Cam): V3 => [-Math.sin(k.az), Math.cos(k.az), 0];
const camU = (k: Cam): V3 => [-Math.sin(k.el) * Math.cos(k.az), -Math.sin(k.el) * Math.sin(k.az), Math.cos(k.el)];
const camD = (k: Cam): V3 => [Math.cos(k.el) * Math.cos(k.az), Math.cos(k.el) * Math.sin(k.az), Math.sin(k.el)];
/** Screen position of a point given on the unit sphere (scaled by the globe radius). */
const prj = (k: Cam, p: V3): V2 => [cl(k.c[0] + k.R * d3(p, camR(k))), cl(k.c[1] + k.R * d3(p, camU(k)))];
/** Screen image of a tangent vector (unit-sphere units). */
const prjV = (k: Cam, v: V3): V2 => [cl(k.R * d3(v, camR(k))), cl(k.R * d3(v, camU(k)))];
const facing = (k: Cam, p: V3) => d3(p, camD(k));
/** A curve on (or near) the sphere: only the runs that face the viewer are drawn. */
function sCurve(k: Cam, f: (s: number) => V3, N: number, role: Role, width = 1.5, dash = false): El2[] {
  const runs: V2[][] = []; let cur: V2[] = [];
  for (let j = 0; j <= N; j++) {
    const p = f(j / N);
    if (facing(k, p) >= -0.02) cur.push(prj(k, p)); else { if (cur.length > 1) runs.push(cur); cur = []; }
  }
  if (cur.length > 1) runs.push(cur);
  return runs.map((pts) => poly(pts, role, width, dash ? { dash } : {}));
}
const latLine = (k: Cam, lat: number, role: Role = 'fixed', width = 1.2, lon0 = -PI, lon1 = PI, dash = false) =>
  sCurve(k, (s) => sph(lat, lon0 + (lon1 - lon0) * s), 72, role, width, dash);
const lonLine = (k: Cam, lon: number, role: Role = 'fixed', width = 1.2, lat0 = -PI / 2, lat1 = PI / 2, dash = false) =>
  sCurve(k, (s) => sph(lat0 + (lat1 - lat0) * s, lon), 36, role, width, dash);
function globe(k: Cam, step = 30, role: Role = 'fixed', outline: Role = 'given'): El2[] {
  return [
    circ(k.c, k.R, outline, { width: 2 }),
    ...range(-90 + step, 90 - step, step).flatMap((la) => latLine(k, la * DEG, role, la === 0 ? 1.6 : 1)),
    ...range(-180, 180 - step, step).flatMap((lo) => lonLine(k, lo * DEG, role, lo === 0 ? 1.6 : 1)),
  ];
}
const deg = (x: number) => `${n(x)}°`;
const degS = (x: number) => `${n(Math.round(x / DEG))}°`;

// ═════════════════════════ lie.smooth-map ═════════════════════════
// Cards show the graph of the one coordinate that changes; corners, cliffs and jumps are not smooth.
type SMap = { f: string; g: (x: number) => number; ok: boolean; why: string };
const SMAPS: SMap[] = [
  { f: '(x², y)', g: (x) => x * x, ok: true, why: '' },
  { f: '(sin x, y)', g: (x) => Math.sin(1.5 * x) * 1.5, ok: true, why: '' },
  { f: '(x³, y)', g: (x) => x ** 3 / 2, ok: true, why: '' },
  { f: '(eˣ, y)', g: (x) => Math.exp(x) / 2, ok: true, why: '' },
  { f: '(|x|, y)', g: (x) => Math.abs(x), ok: false, why: 'corner' },
  { f: '(∛x, y)', g: (x) => Math.cbrt(x) * 1.3, ok: false, why: 'cliff' },
  { f: '(x, |y|)', g: (x) => Math.abs(x), ok: false, why: 'corner' },
  { f: '(⌊x⌋, y)', g: (x) => Math.floor(x), ok: false, why: 'jump' },
  { f: '(x·|x|, y)', g: (x) => (x * Math.abs(x)) / 1.5, ok: false, why: 'slope has corner' },
];
/** One truth note per card that fails: 'B: corner', placed in a row (x positions given). */
const whyRow = (bad: { k: number; why: string }[], xs: number[], y: number, size = 15): El2[] => bad.map((b, j) => truthText([xs[j % xs.length]!, y], `${LET(b.k)}: ${b.why}`, size));
const graphAxes = (w = 2.2, h = 2.2): El2[] => [arr([-w, 0], [w, 0], 'fixed', undefined, 1.2), arr([0, -h * 0.75], [0, h], 'fixed', undefined, 1.2)];
const graphOf = (g: (x: number) => number, role: Role = 'given', lo = -2, hi = 2, clip = 2.3, width = 2.5, N = 80, dx = 0): El2[] => {
  const runs: V2[][] = []; let cur: V2[] = [];
  for (let j = 0; j <= N; j++) {
    const x = lo + ((hi - lo) * j) / N, y = g(x);
    const brk = cur.length > 0 && Math.abs(y - last(cur)[1]) > 0.5;
    if (Math.abs(y) <= clip && !brk) cur.push([x, y]); else { if (cur.length > 1) runs.push(cur); cur = Math.abs(y) <= clip ? [[x, y]] : []; }
  }
  if (cur.length > 1) runs.push(cur);
  return runs.map((p) => poly(dx ? p.map((q): V2 => [q[0] + dx, q[1]]) : p, role, width));
};
const smapCard = (m: SMap): Scene2 => scene2([-2.4, -2.3, 2.4, 2.9], ...graphAxes(), ...graphOf(m.g), txt([0, 2.55], m.f, 17));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.smooth-map/pick-smooth', concept: 'lie.smooth-map', pattern: 'pick-picture', prompt: 'Pick every smooth map.', difficulty: 2,
  generate: (r) => ({ ids: pickFour(r, SMAPS.map((_, i) => i), (i) => SMAPS[i]!.ok) }),
  scene: () => scene2([-6, -3.6, 6, 3.2],
    txt([-3, 2.6], 'zoom: smooth graph', 15), txt([3, 2.6], 'zoom on a corner', 15),
    ...graphOf((x) => 0.4 * x * x - 1, 'given', -2.4, 2.4, 2.3, 2.5, 80, -3),
    circ([-2.2, -0.74], 0.45, 'accent', { width: 2 }), seg([-2.2, -0.74], [-1.2, 0.9], 'accent', 1, true),
    circ([-1.2, 1.4], 0.55, 'accent', { width: 2 }), seg([-1.65, 1.22], [-0.75, 1.58], 'given', 2.5),
    poly([[1.0, 1.0], [3, -1], [5, 1.0]], 'given', 2.5), circ([3, -1], 0.45, 'accent', { width: 2 }), seg([3, -1], [4.6, 0.9], 'accent', 1, true),
    circ([4.6, 1.5], 0.55, 'accent', { width: 2 }), poly([[4.25, 1.75], [4.6, 1.4], [4.95, 1.75]], 'given', 2.5),
    txt([-1.2, -2.3], 'looks straight', 14), txt([4.4, -2.3], 'still a corner', 14)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => smapCard(SMAPS[i]!)) }),
  truth: ({ ids }) => fitIdx(ids, (i) => SMAPS[i]!.ok),
  reveal: ({ ids }) => [txt([-4.6, -3.15], letters(fitIdx(ids, (i) => SMAPS[i]!.ok)), 24, 'truth'),
    ...whyRow(ids.map((i, k) => ({ k, why: SMAPS[i]!.why })).filter((b) => b.why), [-1.6, 1.4, 4.4], -3.15)],
  hints: ({ ids }) => {
    // Name the x·|x| card when it is on screen (its defect hides one derivative down), else the first bad card.
    const xx = ids.findIndex((i) => SMAPS[i]!.why === 'slope has corner'), bad = xx >= 0 ? xx : ids.findIndex((i) => !SMAPS[i]!.ok);
    return [
      [box([-3, 0.2], 5.2, 4.4), box([3.1, 0.2], 4.7, 4.4)],
      [note([-4, -2.85], 'corner, cliff, jump: ✗', 15)],
      [note([0, -2.85], `${ids.filter((i) => SMAPS[i]!.ok).length} of 4 smooth`, 16)],
      [note([4, -2.85], `${LET(bad)}: ${SMAPS[ids[bad]!]!.why}`, 16),
        ...(xx >= 0 ? [...graphOf((x) => (2 * Math.abs(x)) / 1.5 - 1.6, 'hint', -0.4, 0.4, 2, 3, 40, 0.17), note([0.17, -0.55], 'slope', 13), note([0.17, -0.95], 'of x·|x|', 13)] : [])],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => SMAPS[ids[k]!]!.why === 'slope has corner'), hint: () => [note([0, -3.35], 'check the slope’s graph too', 14)] },
    { test: (p, { ids }) => p.some((k) => SMAPS[ids[k]!]!.why === 'cliff'), hint: () => [note([0, -3.35], 'vertical slope: no derivative', 14)] },
    { test: (p, { ids }) => p.some((k) => SMAPS[ids[k]!]!.why === 'corner'), hint: () => [note([0, -3.35], 'a corner has two slopes', 14)] },
  ],
}));

// A grid pushed through F; where does the marked node land?
type Push = { vert: boolean; a: number; x0: number; y0: number };
const pushF = ({ vert, a }: { vert: boolean; a: number }, p: V2): V2 => (vert ? [p[0], p[1] + a * p[0] * p[0]] : [p[0] + a * p[1] * p[1], p[1]]);
P.push(defineProbe<Push, V2>({
  id: 'lie.smooth-map/push-grid', concept: 'lie.smooth-map', pattern: 'place-point', prompt: 'Where does the marked node land?', difficulty: 2,
  generate: (r) => {
    const vert = r() < 0.4, a = r.pick([0.25, 0.5, -0.25, -0.5]);
    let x0 = 0, y0 = 0;
    for (let t = 0; t < 30; t++) { x0 = r.int(-2, 2); y0 = r.int(-2, 2); if ((vert ? x0 : y0) !== 0 && (vert ? Math.abs(y0 + a * x0 * x0) : Math.abs(x0 + a * y0 * y0)) <= 4) break; }
    if ((vert ? x0 : y0) === 0) { if (vert) x0 = 1; else y0 = 1; }
    return { vert, a, x0, y0 };
  },
  scene: (i) => {
    const F = (p: V2) => pushF(i, p);
    const lines: El2[] = [
      ...range(-3, 3).map((k): El2 => ({ k: 'param', f: (s) => F(i.vert ? [k, s] : [s, k]), from: -3, to: 3, role: 'given', width: 1.3 })),
      ...range(-3, 3).map((k): El2 => ({ k: 'param', f: (s) => F(i.vert ? [s, k] : [k, s]), from: -2.6, to: 2.6, role: 'given', width: 1.3 })),
    ];
    const fx = i.vert ? `(x, y ${i.a > 0 ? '+' : '−'} ${n(Math.abs(i.a))}x²)` : `(x ${i.a > 0 ? '+' : '−'} ${n(Math.abs(i.a))}y², y)`;
    return scene2([-5, -4.3, 5, 4.6], { k: 'grid', step: 1, role: 'fixed', labels: 2, opacity: 0.5 }, ...lines,
      pt([i.x0, i.y0], 'accent', 8, `(${i.x0}, ${i.y0})`), { k: 'text', at: [0, 4.15], text: `F = ${fx}`, size: 20, role: 'given' });
  },
  widget: (i) => ({ k: 'point', start: [i.x0, i.y0], snap: 0.25 }),
  truth: (i) => clP(pushF(i, [i.x0, i.y0])),
  tolerance: 0.2,
  reveal: (i) => [truthPoint(clP(pushF(i, [i.x0, i.y0])), 'F(node)'), { k: 'param', f: (s) => pushF(i, i.vert ? [s, i.y0] : [i.x0, s]), from: -4.5, to: 4.5, role: 'truth', width: 2 }],
  hints: (i) => {
    const t = pushF(i, [i.x0, i.y0]), d: V2 = i.vert ? [0, Math.sign(t[1] - i.y0)] : [Math.sign(t[0] - i.x0), 0];
    return [
      [ring([i.x0, i.y0])],
      [nudge([i.x0, i.y0], addP([i.x0, i.y0], mulP(d, 1.2)), i.vert ? 'x stays' : 'y stays')],
      [box([0, 4.15], 5.2, 0.7), note([0, 3.4], i.vert ? `shift = ${n(i.a)}·${n(i.x0)}²` : `shift = ${n(i.a)}·${n(i.y0)}²`, 15)],
      [{ k: 'param', f: (s) => pushF(i, i.vert ? [s, i.y0] : [i.x0, s]), from: -3, to: 3, role: 'hint', width: 2.5 }],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const w: V2 = i.vert ? [i.x0, i.y0 + i.a * i.x0] : [i.x0 + i.a * i.y0, i.y0]; return dst(p, w) < 0.2 && dst(w, pushF(i, [i.x0, i.y0])) > 0.3; }, hint: () => [note([0, -3.6], 'square it first', 15)] },
    { test: (p, i) => (i.vert ? Math.abs(p[1] - i.y0) < 0.2 && Math.abs(p[0] - i.x0) > 0.2 : Math.abs(p[0] - i.x0) < 0.2 && Math.abs(p[1] - i.y0) > 0.2), hint: (i) => [note([0, -3.6], i.vert ? 'only y changes' : 'only x changes', 15)] },
  ],
}));

// ═════════════════════════ lie.diffeomorphism ═════════════════════════
type DMap = { f: string; g: (x: number) => number; ok: boolean; why: string };
const DMAPS: DMap[] = [
  { f: '2x − 1', g: (x) => 2 * x - 1, ok: true, why: '' },
  { f: 'x + x³', g: (x) => x + x ** 3, ok: true, why: '' },
  { f: '1 − x/2', g: (x) => 1 - x / 2, ok: true, why: '' },
  { f: 'x + sin(x)/2', g: (x) => x + Math.sin(x) / 2, ok: true, why: '' },
  { f: 'x³', g: (x) => x ** 3, ok: false, why: 'flat at 0' },
  { f: 'x²', g: (x) => x * x, ok: false, why: 'folds' },
  { f: 'x³ − 2x', g: (x) => x ** 3 - 2 * x, ok: false, why: 'wiggles' },
  { f: 'sin(2x)', g: (x) => Math.sin(2 * x), ok: false, why: 'repeats' },
];
const dmapCard = (m: DMap): Scene2 => scene2([-2.4, -2.5, 2.4, 2.9], arr([-2.2, 0], [2.2, 0], 'fixed', undefined, 1.2), arr([0, -2.3], [0, 2.2], 'fixed', undefined, 1.2),
  seg([-2.2, -2.2], [2.2, 2.2], 'fixed', 1, true), ...graphOf(m.g, 'given', -2.2, 2.2, 2.3), txt([0, 2.6], m.f, 18));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.diffeomorphism/pick-diffeo', concept: 'lie.diffeomorphism', pattern: 'pick-picture', prompt: 'Pick every diffeomorphism of the line.', difficulty: 3,
  generate: (r) => ({ ids: pickFour(r, DMAPS.map((_, i) => i), (i) => DMAPS[i]!.ok) }),
  scene: () => scene2([-6, -3.2, 6, 3.2],
    arr([-5.6, 0], [-0.6, 0], 'fixed', undefined, 1.2), arr([-3.1, -2.6], [-3.1, 2.6], 'fixed', undefined, 1.2), seg([-5.6, -2.5], [-0.6, 2.5], 'fixed', 1, true),
    ...graphOf((x) => x + x ** 3 / 3, 'given', -2.2, 2.2, 2.5, 2.5, 80, -3.1),
    ...graphOf((y) => { let x = y; for (let k = 0; k < 30; k++) x -= (x + x ** 3 / 3 - y) / (1 + x * x); return x; }, 'accent', -2.4, 2.4, 2.5, 2.5, 80, -3.1),
    txt([-4.6, 2.6], 'f', 18), txt([-1.3, 1.4], 'f⁻¹', 18, 'accent'),
    txt([2.8, 1.6], 'one-to-one, onto', 16), txt([2.8, 0.6], 'f smooth', 16), txt([2.8, -0.4], 'f⁻¹ smooth', 16, 'accent')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => dmapCard(DMAPS[i]!)) }),
  truth: ({ ids }) => fitIdx(ids, (i) => DMAPS[i]!.ok),
  reveal: ({ ids }) => [txt([2.8, -2.95], letters(fitIdx(ids, (i) => DMAPS[i]!.ok)), 24, 'truth'),
    ...ids.map((i, k) => ({ k, why: DMAPS[i]!.why })).filter((b) => b.why).map((b, j) => truthText([2.8, -1.25 - 0.55 * j], `${LET(b.k)}: ${b.why}`, 15))],
  hints: ({ ids }) => {
    const bad = ids.findIndex((i) => !DMAPS[i]!.ok);
    return [
      [box([2.8, 0.6], 4.4, 3.2)],
      [note([2.8, -1.3], 'slope never 0', 16)],
      [note([2.8, -2.0], `${ids.filter((i) => DMAPS[i]!.ok).length} of 4 pass`, 16)],
      [note([-3.1, -2.9], `${LET(bad)}: ${DMAPS[ids[bad]!]!.why}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => DMAPS[ids[k]!]!.f === 'x³'), hint: () => [note([2.8, 2.5], 'x³: inverse has a cliff', 14)] },
    { test: (p, { ids }) => p.some((k) => DMAPS[ids[k]!]!.why === 'folds' || DMAPS[ids[k]!]!.why === 'wiggles' || DMAPS[ids[k]!]!.why === 'repeats'), hint: () => [note([2.8, 2.5], 'two x hit one y', 14)] },
  ],
}));

// Sketch the inverse of x ↦ a x³ + k; it has a vertical tangent where the graph is flat.
type Cube = { a: number; k: number };
const cubeInv = ({ a, k }: Cube, x: number) => Math.cbrt((x - k) / a);
const CUBE_XS = (N: number) => Array.from({ length: N }, (_, j) => -2 + (4 * j) / (N - 1));
const cubeTruth = (c: Cube) => CUBE_XS(33).map((x) => cl(Math.max(-2.3, Math.min(2.3, cubeInv(c, x)))));
const cubeRms = (p: readonly number[], c: Cube) => { const t = cubeTruth(c); return Math.sqrt(p.reduce((s, y, j) => s + (y - t[j]!) ** 2, 0) / p.length); };
/** Steepest rise of the sketch over two samples (0.25 in x) near x = k, where the inverse turns vertical. */
const cubeRise = (p: readonly number[], c: Cube) => {
  const j = Math.round((c.k + 2) * 8); let m = -Infinity;
  for (let q = j - 2; q <= j + 2; q++) if (q >= 1 && q + 1 < p.length) m = Math.max(m, p[q + 1]! - p[q - 1]!);
  return m;
};
P.push(defineProbe<Cube, number[]>({
  id: 'lie.diffeomorphism/sketch-inverse', concept: 'lie.diffeomorphism', pattern: 'sketch-curve', prompt: 'Sketch the inverse of f.', difficulty: 3,
  generate: (r) => ({ a: r.pick([0.5, 1, 2]), k: r.pick([-0.5, 0, 0.5]) }),
  scene: ({ a, k }) => scene2([-2.5, -2.5, 2.5, 2.7], grid(1), seg([-2.4, -2.4], [2.4, 2.4], 'fixed', 1.5, true),
    ...graphOf((x) => a * x ** 3 + k, 'given', -2.3, 2.3, 2.4), txt([-1.3, 2.35], `f(x) = ${n(a) === '1' ? '' : n(a)}x³${k ? (k > 0 ? ' + ' : ' − ') + n(Math.abs(k)) : ''}`, 18), txt([2.1, 1.6], 'y = x', 13, 'fixed')),
  widget: () => ({ k: 'sketch', from: -2, to: 2, samples: 33, yMin: -2.3, yMax: 2.3 }),
  truth: (c) => cubeTruth(c),
  // Near enough to the inverse AND climbing steeply at x = k (where f is flat): a straight line (even y = x) fails.
  judge: (p, c) => { const rms = cubeRms(p, c); return { ok: rms <= 0.3 && cubeRise(p, c) >= 0.5, err: rms }; },
  reveal: (c) => [{ k: 'curve', f: (x) => Math.max(-2.3, Math.min(2.3, cubeInv(c, x))), from: -2, to: 2, role: 'truth', width: 3 }, truthText([c.k - 0.9, 0.6], 'vertical here', 14), { k: 'point', at: [c.k, 0], role: 'truth', size: 7 }],
  hints: (c) => {
    const xs = [-1.2, -0.7, 0, 0.7, 1.2];
    return [
      [ring([1.6, 1.6], 0.4), note([1.2, 2.0], 'mirror line', 14)],
      xs.slice(0, 2).map((x) => { const y = c.a * x ** 3 + c.k; return Math.abs(y) < 2.3 ? nudge([x, y], [y, x]) : note([1.5, -2], 'swap x, y', 14); }),
      xs.flatMap((x): El2[] => { const y = c.a * x ** 3 + c.k; return Math.abs(y) < 2.3 ? [mark([y, x])] : []; }).concat([note([-1.6, -2.2], 'swap x, y', 14)]),
      [mark([c.k, 0]), note([c.k - 0.8, 0.3], 'steep here', 14)],
    ];
  },
  misconceptions: [
    { test: (p, c) => cubeRms(p, c) < 0.45 && cubeRise(p, c) < 0.5, hint: (c) => [note([c.k - 0.9, 0.6], 'vertical where f is flat', 14)] },
    { test: (p, c) => { const f = CUBE_XS(33).map((x) => Math.max(-2.3, Math.min(2.3, c.a * x ** 3 + c.k))); return Math.sqrt(p.reduce((s, y, j) => s + (y - f[j]!) ** 2, 0) / p.length) < 0.5; }, hint: () => [note([0, -2.25], 'reflect it in y = x', 15)] },
  ],
}));

// ═════════════════════════ lie.manifold ═════════════════════════
type Shape = { name: string; ok: boolean; why: string; draw: () => El2[] };
const SHAPES: Shape[] = [
  { name: 'circle', ok: true, why: '', draw: () => [circ([0, 0], 1.1, 'given', { width: 2.5 })] },
  { name: 'sphere', ok: true, why: '', draw: () => [circ([0, 0], 1.1, 'given', { width: 2.5 }), poly(circlePts([0, 0], 1, 40, PI, 2 * PI).map((p): V2 => [p[0] * 1.1, p[1] * 0.35]), 'given', 1.5), poly(circlePts([0, 0], 1, 40, 0, PI).map((p): V2 => [p[0] * 1.1, p[1] * 0.35]), 'fixed', 1, { dash: true })] },
  { name: 'torus', ok: true, why: '', draw: () => [poly(circlePts([0, 0], 1, 48).map((p): V2 => [p[0] * 1.4, p[1] * 0.8]), 'given', 2.5), poly(circlePts([0, 0.25], 1, 24, PI * 1.15, PI * 1.85).map((p): V2 => [p[0] * 0.7, p[1] * 0.35 + 0.25]), 'given', 2), poly(circlePts([0, 0], 1, 24, PI * 0.2, PI * 0.8).map((p): V2 => [p[0] * 0.55, p[1] * 0.25 - 0.1]), 'given', 2)] },
  { name: 'bean loop', ok: true, why: '', draw: () => [poly(circlePts([0, 0], 1, 64).map((p): V2 => { const t = Math.atan2(p[1], p[0]); const rr = 1 + 0.3 * Math.cos(2 * t); return [rr * Math.cos(t) * 1.1, rr * Math.sin(t) * 0.8]; }), 'given', 2.5)] },
  { name: 'figure eight', ok: false, why: 'crossing', draw: () => [poly(Array.from({ length: 81 }, (_, j): V2 => { const t = (2 * PI * j) / 80; return [1.4 * Math.sin(t), 0.8 * Math.sin(t) * Math.cos(t) * 1.6]; }), 'given', 2.5)] },
  { name: 'double cone', ok: false, why: 'tip', draw: () => [seg([-0.9, 1.1], [0.9, -1.1], 'given', 2.5), seg([0.9, 1.1], [-0.9, -1.1], 'given', 2.5), poly(circlePts([0, 0], 1, 32).map((p): V2 => [p[0] * 0.9, p[1] * 0.25 + 1.1]), 'given', 2), poly(circlePts([0, 0], 1, 32).map((p): V2 => [p[0] * 0.9, p[1] * 0.25 - 1.1]), 'given', 2)] },
  { name: 'letter Y', ok: false, why: 'branch', draw: () => [seg([0, -0.1], [0, -1.2], 'given', 2.5), seg([0, -0.1], [-0.9, 1.1], 'given', 2.5), seg([0, -0.1], [0.9, 1.1], 'given', 2.5)] },
  { name: 'cross', ok: false, why: 'crossing', draw: () => [seg([-1.2, 0], [1.2, 0], 'given', 2.5), seg([0, -1.2], [0, 1.2], 'given', 2.5)] },
];
const shapeCard = (s: Shape): Scene2 => scene2([-1.8, -1.9, 1.8, 1.6], ...s.draw(), txt([0, -1.6], s.name, 15));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.manifold/pick-manifolds', concept: 'lie.manifold', pattern: 'pick-picture', prompt: 'Pick every manifold.', difficulty: 2,
  generate: (r) => ({ ids: pickFour(r, SHAPES.map((_, i) => i), (i) => SHAPES[i]!.ok) }),
  scene: () => scene2([-6, -3, 6, 3.2],
    circ([-3.4, -0.4], 1.8, 'given', { width: 2.5 }), circ([-1.85, 0.5], 0.35, 'accent', { width: 2 }), seg([-1.85, 0.5], [-1.0, 1.6], 'accent', 1, true),
    circ([-0.6, 1.9], 0.7, 'accent', { width: 2 }), seg([-0.3, 1.38], [-0.9, 2.42], 'given', 2.5), txt([-3.4, -2.6], 'flat piece: a line', 15),
    seg([1.4, -1.6], [4.6, 1.6], 'given', 2.5), seg([1.4, 1.6], [4.6, -1.6], 'given', 2.5), circ([3, 0], 0.4, 'accent', { width: 2 }),
    txt([3, -2.6], 'pinch: not flat', 15), txt([0, 2.85], 'zoom anywhere', 16)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => shapeCard(SHAPES[i]!)) }),
  truth: ({ ids }) => fitIdx(ids, (i) => SHAPES[i]!.ok),
  reveal: ({ ids }) => [txt([-0.1, 0.5], letters(fitIdx(ids, (i) => SHAPES[i]!.ok)), 24, 'truth'),
    ...ids.map((i, k) => ({ k, why: SHAPES[i]!.why })).filter((b) => b.why).map((b, j) => truthText([-0.1, -0.5 - 0.55 * j], `${LET(b.k)}: ${b.why}`, 14))],
  hints: ({ ids }) => {
    const bad = ids.findIndex((i) => !SHAPES[i]!.ok);
    return [
      [ring([3, 0], 0.6), ring([-1.85, 0.5], 0.5)],
      [note([0, -1.9], 'pinch or branch: ✗', 15)],
      [note([0, 1.0], `${ids.filter((i) => SHAPES[i]!.ok).length} of 4`, 18)],
      [note([0, 0.2], `${LET(bad)}: ${SHAPES[ids[bad]!]!.why}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !SHAPES[ids[k]!]!.ok), hint: () => [note([0, -1.3], 'zoom at the special point', 14)] },
  ],
}));

// Zoom into a point of a 3D shape: does it look like a line, a plane or space?
type Obj = 'torus' | 'sphere' | 'helix' | 'circle' | 'cylinder' | 'ball';
const OBJ_DIM: Record<Obj, number> = { torus: 2, sphere: 2, helix: 1, circle: 1, cylinder: 2, ball: 3 };
const torusP = (u: number, v: number): V3 => [(1.6 + 0.6 * Math.cos(v)) * Math.cos(u), (1.6 + 0.6 * Math.cos(v)) * Math.sin(u), 0.6 * Math.sin(v) + 1];
function objEls(o: Obj): { els: El3[]; at: V3; dirs: V3[] } {
  const loop = (f: (s: number) => V3, N = 40): El3 => ({ k: 'path3', pts: Array.from({ length: N + 1 }, (_, j) => f(j / N)), role: 'given', width: 1.5 });
  switch (o) {
    case 'torus': return { els: [...range(0, 11).map((k) => loop((s) => torusP((k * PI) / 6, 2 * PI * s), 20)), ...range(0, 5).map((k) => loop((s) => torusP(2 * PI * s, (k * PI) / 3), 48))],
      at: torusP(-0.5, 0.9), dirs: [[Math.sin(0.5), Math.cos(0.5), 0], [-Math.sin(0.9) * Math.cos(-0.5), -Math.sin(0.9) * Math.sin(-0.5), Math.cos(0.9)]] };
    case 'sphere': return { els: [{ k: 'sphere3', c: [0, 0, 1], r: 1.5, role: 'given', opacity: 0.25 }, ...range(-2, 2).map((k) => loop((s) => add3([0, 0, 1], mul3(sph((k * PI) / 6, 2 * PI * s), 1.5)), 48))],
      at: add3([0, 0, 1], mul3(sph(0.5, -0.4), 1.5)), dirs: [eEast(0.5, -0.4), eNorth(0.5, -0.4)] };
    case 'helix': return { els: [{ k: 'path3', pts: Array.from({ length: 121 }, (_, j): V3 => { const t = (6 * PI * j) / 120; return [Math.cos(t), Math.sin(t), 0.12 * t]; }), role: 'given', width: 2.5 }],
      at: [Math.cos(3 * PI), Math.sin(3 * PI), 0.36 * PI], dirs: [[0, -1, 0.12]] };
    case 'circle': return { els: [loop((s) => [1.6 * Math.cos(2 * PI * s), 1.6 * Math.sin(2 * PI * s), 1], 64)], at: [1.6 * Math.cos(-0.5), 1.6 * Math.sin(-0.5), 1], dirs: [[Math.sin(0.5), Math.cos(0.5), 0]] };
    case 'cylinder': return { els: [...range(0, 4).map((k) => loop((s) => [1.2 * Math.cos(2 * PI * s), 1.2 * Math.sin(2 * PI * s), k * 0.5], 48)), ...range(0, 11).map((k): El3 => ({ k: 'segment3', a: [1.2 * Math.cos((k * PI) / 6), 1.2 * Math.sin((k * PI) / 6), 0], b: [1.2 * Math.cos((k * PI) / 6), 1.2 * Math.sin((k * PI) / 6), 2], role: 'given', width: 1.2 }))],
      at: [1.2 * Math.cos(-0.4), 1.2 * Math.sin(-0.4), 1], dirs: [[Math.sin(0.4), Math.cos(0.4), 0], [0, 0, 1]] };
    case 'ball': return { els: [{ k: 'sphere3', c: [0, 0, 1], r: 1.5, role: 'given', opacity: 0.35 }, ...gridPts(-1, 1, -1, 1, 0.5).flatMap(([x, y]): El3[] => [-0.5, 0, 0.5].filter((z) => x * x + y * y + z * z < 1.2).map((z): El3 => ({ k: 'point3', at: [x, y, z + 1], size: 0.03, role: 'fixed' })))],
      at: [0.3, -0.2, 1.2], dirs: [[1, 0, 0], [0, 1, 0], [0, 0, 1]] };
  }
}
const flatCard = (d: number): Scene2 => {
  if (d === 1) return scene2([-2, -1.6, 2, 1.4], arr([0, 0], [1.7, 0], 'given', undefined, 2.5), arr([0, 0], [-1.7, 0], 'given', undefined, 2.5), txt([0, -1.2], 'line', 16));
  if (d === 2) return scene2([-2, -1.6, 2, 1.4], poly([[-1.5, -0.7], [0.9, -0.7], [1.5, 0.7], [-0.9, 0.7]], 'given', 2, { closed: true, fill: true, opacity: 0.25 }), poly([[-1.5, -0.7], [0.9, -0.7], [1.5, 0.7], [-0.9, 0.7]], 'given', 2, { closed: true }), txt([0, -1.2], 'plane', 16));
  return scene2([-2, -1.6, 2, 1.4], rect(-1, -0.8, 0.5, 0.6, 'given', 2), rect(-0.5, -0.4, 1, 1, 'given', 1.5), seg([-1, -0.8], [-0.5, -0.4], 'given', 1.5), seg([0.5, -0.8], [1, -0.4], 'given', 1.5), seg([0.5, 0.6], [1, 1], 'given', 1.5), seg([-1, 0.6], [-0.5, 1], 'given', 1.5), txt([0, -1.2], 'space', 16));
};
P.push(defineProbe<{ o: Obj }, number>({
  id: 'lie.manifold/zoom-flat', concept: 'lie.manifold', pattern: 'pick-picture', prompt: 'Zoom in at the dot: what flat piece?', difficulty: 2,
  generate: (r) => ({ o: r.pick(['torus', 'sphere', 'helix', 'circle', 'cylinder', 'ball'] as const) }),
  scene: ({ o }) => { const { els, at } = objEls(o); return scene3([...els, { k: 'point3', at, size: 0.09, role: 'accent' }, { k: 'sphere3', c: at, r: 0.32, role: 'accent', opacity: 0.18 }, { k: 'text3', at: [0, 0, 3], text: o === 'ball' ? 'solid ball' : o, size: 16 }], { distance: 7, target: [0, 0, 1], yaw: -0.5, pitch: 0.45 }); },
  widget: () => ({ k: 'choice', options: [1, 2, 3].map(flatCard) }),
  truth: ({ o }) => OBJ_DIM[o] - 1,
  reveal: ({ o }) => { const { at, dirs } = objEls(o); return dirs.map((d): El3 => ({ k: 'arrow3', from: at, to: add3(at, mul3(d, 0.8 / Math.hypot(...d))), role: 'truth', width: 3 })); },
  hints: ({ o }) => {
    const { at, dirs } = objEls(o), d = OBJ_DIM[o];
    const tip = (k: number) => add3(at, mul3(dirs[k]!, 0.8 / Math.hypot(...dirs[k]!)));
    return [
      [ring3(at, 0.45)],
      [note3(add3(at, [0, 0, 0.7]), 'count free directions')],
      [nudge3(at, tip(0), 'one way')],
      d >= 2 ? [nudge3(at, tip(1), 'another way'), ...(d === 3 ? [nudge3(at, tip(2))] : [])] : [note3(add3(at, [0, 0, -0.6]), 'no other way')],
    ];
  },
  misconceptions: [
    { test: (p, { o }) => p === 2 && OBJ_DIM[o] === 2, hint: () => [note3([0, 0, -0.4], 'a surface, not solid')] },
    { test: (p, { o }) => p === 1 && OBJ_DIM[o] === 1, hint: () => [note3([0, 0, -0.4], 'a curve: one way only')] },
  ],
}));

// Configuration spaces: how many numbers pin down the pose?
type Mech = 'door' | 'bead' | 'planar' | 'free' | 'spherical' | 'twolink' | 'balljoint';
const MECH: Record<Mech, { d: number; name: string; why: string }> = {
  door: { d: 1, name: 'door on hinge', why: 'swing angle' }, bead: { d: 1, name: 'bead on hoop', why: 'angle on hoop' },
  planar: { d: 3, name: 'block on table', why: 'slides: 2' }, free: { d: 6, name: 'free body', why: 'slides: 3' },
  spherical: { d: 2, name: 'ball on string', why: 'swing east–west' }, twolink: { d: 2, name: 'two-link arm', why: 'joint 1 turns' },
  balljoint: { d: 3, name: 'ball joint', why: 'turns only' },
};
function mechEls(m: Mech): { els: El2[]; at: V2; moves: [V2, V2][] } {
  switch (m) {
    case 'door': return { els: [seg([-3, -1], [3, -1], 'fixed', 4), pt([-1.5, -1], 'given', 7), seg([-1.5, -1], [0.9, 0.6], 'given', 6), ...arcArrow([-1.5, -1], 2.2, 0.2, 0.9, 'fixed', 1.5)], at: [-0.3, -0.2], moves: [[[0.9, 0.6], [0.4, 1.3]]] };
    case 'bead': return { els: [circ([0, 0], 2, 'given', { width: 2.5 }), circ(addP([0, 0], mulP(u2(0.6), 2)), 0.25, 'accent', { fill: true })], at: mulP(u2(0.6), 2), moves: [[mulP(u2(0.6), 2), addP(mulP(u2(0.6), 2), mulP(u2(0.6 + PI / 2), 1))]] };
    case 'planar': return { els: [rect(-3, -2, 3, 2, 'fixed', 1.5), poly([[-0.8, -0.5], [0.9, -0.2], [0.7, 0.8], [-1, 0.5]], 'given', 2.5, { closed: true })], at: [0, 0.15], moves: [[[0, 0.15], [1.2, 0.15]], [[0, 0.15], [0, 1.3]]] };
    case 'free': return { els: [poly([[-1, -0.8], [0.8, -0.8], [0.8, 0.6], [-1, 0.6]], 'given', 2.5, { closed: true }), poly([[0.8, -0.8], [1.3, -0.4], [1.3, 1.0], [0.8, 0.6]], 'given', 2), poly([[-1, 0.6], [-0.5, 1.0], [1.3, 1.0]], 'given', 2), pt([-2.5, 1.6], 'fixed', 2), pt([2.3, -1.5], 'fixed', 2), pt([2.6, 1.4], 'fixed', 2)], at: [0, 0], moves: [[[0, 0], [1.2, 0]], [[0, 0], [0, 1.2]]] };
    // A small bead on a thin string: only where the bead is counts (a string passes on no twist).
    case 'spherical': return { els: [seg([-1, 2], [1, 2], 'fixed', 4), pt([0, 2], 'given', 5), seg([0, 2], [1, -0.6], 'given', 1), circ([1, -0.6], 0.18, 'accent', { fill: true }), poly(circlePts([0, 0], 1, 40).map((p): V2 => [p[0] * 1.6, p[1] * 0.4 - 0.9]), 'fixed', 1, { dash: true })], at: [1, -0.6], moves: [[[1, -0.6], [1.9, -0.2]]] };
    case 'twolink': return { els: [seg([-2.5, -1.8], [-1.5, -1.8], 'fixed', 4), pt([-2, -1.8], 'given', 7), seg([-2, -1.8], [-0.2, -0.4], 'given', 6), pt([-0.2, -0.4], 'given', 7), seg([-0.2, -0.4], [1.8, -0.9], 'given', 6)], at: [-0.2, -0.4], moves: [[[-0.2, -0.4], [-1, 0.5]]] };
    case 'balljoint': return { els: [seg([-1, -2], [1, -2], 'fixed', 4), seg([0, -2], [0, -0.9], 'given', 5), circ([0, -0.6], 0.35, 'given', { fill: true }), seg([0, -0.6], [1.3, 1.5], 'given', 5)], at: [0, -0.6], moves: [[[1.3, 1.5], [0.5, 1.9]], [[1.3, 1.5], [2.0, 1.0]]] };
  }
}
P.push(defineProbe<{ m: Mech }, number>({
  id: 'lie.manifold/config-dim', concept: 'lie.manifold', pattern: 'count', prompt: 'How many numbers fix its pose?', difficulty: 2,
  promptFor: ({ m }) => (m === 'spherical' ? 'How many numbers fix where it is?' : 'How many numbers fix its pose?'),
  generate: (r) => ({ m: r.pick(['door', 'bead', 'planar', 'free', 'spherical', 'twolink', 'balljoint'] as const) }),
  scene: ({ m }) => scene2([-4, -3, 4, 3], ...mechEls(m).els, txt([0, 2.6], MECH[m].name, 20)),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ m }) => MECH[m].d,
  reveal: ({ m }) => [truthText([0, -2.6], `dim = ${MECH[m].d}`, 22)],
  hints: ({ m }) => {
    const { at, moves } = mechEls(m), d = MECH[m].d;
    return [
      [ring(at, 0.6)],
      [note([-2.6, 2.0], 'count free motions', 15)],
      [note([0, -2.6], d <= 2 ? 'fewer than 3' : d === 3 ? 'between 2 and 4' : 'more than 4', 16)],
      [...moves.map(([a, b]) => nudge(a, b)), note([2.6, 2.0], MECH[m].why, 14),
        ...(m === 'balljoint' ? arcArrow([0.65, 0.45], 0.4, 0.5, 0.5 + 1.6 * PI, 'hint', 2.2, 'spin') : [])],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => m === 'spherical' && p === 3, hint: () => [note([0, -1.4], 'a point bead: no spin', 15)] },
    { test: (p, { m }) => m === 'balljoint' && p === 2, hint: () => [note([0, -1.4], 'the rod can also spin', 15)] },
    { test: (p, { m }) => m === 'free' && p === 3, hint: () => [note([0, -1.4], 'add the three turns', 15)] },
    { test: (p, { m }) => m === 'spherical' && p === 1, hint: () => [note([0, -1.4], 'it swings two ways', 15)] },
    { test: (p, { m }) => m === 'planar' && p === 2, hint: () => [note([0, -1.4], 'it can also turn', 15)] },
  ],
}));

// ═════════════════════════ lie.coordinate-chart ═════════════════════════
// The latitude–longitude chart drawn on a globe; place the point with the given coordinates.
const CHART_CAM: Cam = { az: 0, el: 25 * DEG, R: 3.2, c: [0, -0.4] };
const chartLabels = (k: Cam): El2[] => [
  ...[-60, -30, 0, 30, 60].map((lo) => txt(addP(prj(k, sph(0, lo * DEG)), [0.05, -0.3]), `${n(lo)}°`, 12, 'fixed')),
  ...[-30, 30, 60].map((la) => txt(addP(prj(k, sph(la * DEG, -80 * DEG)), [-0.75, 0]), `lat ${n(la)}°`, 12, 'fixed')),
  txt(addP(prj(k, sph(0, 85 * DEG)), [0.55, 0.1]), 'lon', 14, 'fixed'), txt(addP(prj(k, sph(80 * DEG, 0)), [0.4, 0.25]), 'lat', 14, 'fixed'),
];
P.push(defineProbe<{ la: number; lo: number }, V2>({
  id: 'lie.coordinate-chart/place-latlon', concept: 'lie.coordinate-chart', pattern: 'place-point', prompt: 'Place the point with these coordinates.', difficulty: 2,
  generate: (r) => {
    let la = 30, lo = 45;
    for (let t = 0; t < 40; t++) { la = r.pick([-15, 15, 30, 45, 60]); lo = r.pick([-60, -45, -30, -15, 15, 30, 45, 60]); if (facing(CHART_CAM, sph(la * DEG, lo * DEG)) > 0.35 && la !== lo) break; }
    return { la, lo };
  },
  scene: ({ la, lo }) => scene2([-5.6, -4.1, 5.6, 4.3], ...globe(CHART_CAM, 30), ...chartLabels(CHART_CAM),
    txt([0, 3.75], `(lat, lon) = (${deg(la)}, ${deg(lo)})`, 22, 'accent')),
  widget: () => ({ k: 'point', start: [4.4, -3.4], snap: 0.05 }),
  truth: ({ la, lo }) => prj(CHART_CAM, sph(la * DEG, lo * DEG)),
  tolerance: 0.2,   // a 15° longitude slip near lat 60° is only 0.23 away
  reveal: ({ la, lo }) => [truthPoint(prj(CHART_CAM, sph(la * DEG, lo * DEG))), ...latLine(CHART_CAM, la * DEG, 'truth', 2, (lo - 40) * DEG, lo * DEG), ...lonLine(CHART_CAM, lo * DEG, 'truth', 2, 0, la * DEG)],
  hints: ({ la, lo }) => {
    const k = CHART_CAM, l0 = Math.floor(lo / 30) * 30, l1 = l0 + 30, b0 = lo % 30 === 0 ? lo - 15 : l0, b1 = lo % 30 === 0 ? lo + 15 : l1;
    return [
      [box([0, 3.75], 6.6, 0.75)],
      [nudge(prj(k, sph(0, 0)), prj(k, sph(Math.sign(la) * 25 * DEG, 0)), la > 0 ? 'north +' : 'south −')],
      [...latLine(k, la * DEG, 'hint', 2.5), note(addP(prj(k, sph(la * DEG, -70 * DEG)), [-0.2, 0.3]), `lat ${deg(la)}`, 13)],
      [...lonLine(k, b0 * DEG, 'hint', 2, -PI / 2, PI / 2, true), ...lonLine(k, b1 * DEG, 'hint', 2, -PI / 2, PI / 2, true)],
    ];
  },
  misconceptions: [
    { test: (p, { la, lo }) => facing(CHART_CAM, sph(lo * DEG, la * DEG)) > 0 && dst(p, prj(CHART_CAM, sph(lo * DEG, la * DEG))) < 0.35, hint: () => [note([0, -3.8], 'lat first: north–south', 15)] },
  ],
}));

// Which part of the sphere can this chart not reach?
type Uncov = 'poles+seam' | 'poles' | 'seam' | 'npole' | 'equator';
type ChartKind = { kind: 'latlon' | 'stereo'; seam: number };
const uncovCard = (u: Uncov, seam: number): Scene2 => {
  const k: Cam = { az: (seam - 35) * DEG, el: 12 * DEG, R: 1.3, c: [0, -0.05] };
  const N = prj(k, [0, 0, 1]), S = prj(k, [0, 0, -1]);
  const pole = (q: V2, dash = false): El2 => circ(q, 0.12, 'accent', { fill: !dash, width: 2.5, ...(dash ? { dash } : {}) });
  const els: El2[] = [...globe(k, 45, 'fixed', 'fixed')];
  if (u === 'poles+seam' || u === 'poles' || u === 'npole') els.push(pole(N));
  if (u === 'poles+seam' || u === 'poles') els.push(pole(S, true));
  if (u === 'poles+seam' || u === 'seam') els.push(...lonLine(k, seam * DEG, 'accent', 4));
  if (u === 'equator') els.push(...latLine(k, 0, 'accent', 4));
  return scene2([-1.7, -1.6, 1.7, 1.6], ...els);
};
P.push(defineProbe<ChartKind & { opts: Uncov[] }, number>({
  id: 'lie.coordinate-chart/uncovered', concept: 'lie.coordinate-chart', pattern: 'pick-picture', prompt: 'Which part can this chart not cover?', difficulty: 3,
  generate: (r) => {
    const kind = r() < 0.65 ? 'latlon' as const : 'stereo' as const, seam = r.pick([180, 0]);
    const opts: Uncov[] = kind === 'latlon' ? ['poles+seam', 'poles', 'seam', 'equator'] : ['npole', 'poles', 'poles+seam', 'equator'];
    return { kind, seam, opts: r.shuffle(opts) };
  },
  scene: ({ kind, seam }) => {
    if (kind === 'latlon') {
      const k: Cam = { az: (seam - 35) * DEG, el: 12 * DEG, R: 2.2, c: [-3.2, -0.2] };
      const lo0 = seam === 180 ? -180 : 0;
      return scene2([-6, -3, 6, 3.2], ...globe(k, 30), txt([-3.2, 2.7], 'globe', 16),
        arr([-0.6, 0], [0.6, 0], 'given', 'φ', 2), rect(1.2, -1.6, 5.4, 1.6, 'accent', 2, { dash: true }),
        txt([3.3, -2.05], `lon ∈ (${n(lo0)}°, ${n(lo0 + 360)}°)`, 15), txt([5.75, 0], 'lat', 14), txt([3.3, 2.05], 'lat ∈ (−90°, 90°)', 15),
        txt([3.3, 2.7], 'open box', 15, 'accent'));
    }
    const C: V2 = [-3, 0.5], R = 1.6, A: V2 = addP(C, mulP(u2(-0.5), R)), Nn: V2 = [C[0], C[1] + R];
    const hit: V2 = [Nn[0] + ((A[0] - Nn[0]) * (Nn[1] + 1.8)) / (Nn[1] - A[1]), -1.8];
    return scene2([-6, -3, 6, 3.2], circ(C, R, 'given', { width: 2.5 }), seg([-6, -1.8], [1.5, -1.8], 'fixed', 2.5),
      pt(Nn, 'accent', 7, 'N'), seg(Nn, hit, 'accent', 1.5, true), pt(A, 'given', 6), pt(hit, 'accent', 6),
      txt([-3, 2.75], 'from north pole', 15), txt([3.4, 2.6], 'point ↦ where', 15), txt([3.4, 2.0], 'its ray lands', 15));
  },
  widget: ({ opts, seam }) => ({ k: 'choice', options: opts.map((u) => uncovCard(u, seam)) }),
  truth: ({ kind, opts }) => opts.indexOf(kind === 'latlon' ? 'poles+seam' : 'npole'),
  reveal: ({ kind, opts }) => [txt([3.3, -2.7], `${LET(opts.indexOf(kind === 'latlon' ? 'poles+seam' : 'npole'))}`, 26, 'truth')],
  hints: ({ kind, seam }) => {
    if (kind === 'latlon') {
      const k: Cam = { az: (seam - 35) * DEG, el: 12 * DEG, R: 2.2, c: [-3.2, -0.2] };
      return [
        [box([3.3, 0], 4.8, 4.6)],
        [note([3.3, -0.6], 'open ends missing', 14)],
        [ring(prj(k, [0, 0, 1]), 0.3), note(addP(prj(k, [0, 0, 1]), [0.9, 0.3]), 'lon here?', 14)],
        [...lonLine(k, seam * DEG, 'hint', 3, -PI / 2, PI / 2, true), note(addP(prj(k, sph(-0.3, seam * DEG)), [0.9, 0]), `lon ${seam}°`, 14)],
      ];
    }
    // rays from N through points closer and closer to N land farther and farther out; N itself has none
    const C: V2 = [-3, 0.5], R = 1.6, Nn: V2 = [C[0], C[1] + R];
    const ray = (a: number): El2[] => {
      const A = addP(C, mulP(u2(a), R)), d = subP(A, Nn), t = Math.min((-1.8 - Nn[1]) / d[1], (5.9 - Nn[0]) / d[0]);
      return [seg(Nn, addP(Nn, mulP(d, t)), 'hint', 1.5, true), mark(A)];
    };
    return [
      [ring(Nn, 0.35)],
      [...ray(PI / 2 - 0.9), note([4.6, -2.4], 'near N: far out', 14)],
      [...ray(PI / 2 - 0.6), ...ray(PI / 2 - 0.4), ...ray(PI / 2 - 0.25), note([5.3, -0.2], '→ ∞', 15)],
      [note([-4.7, 2.2], 'N: no ray', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'equator', hint: () => [note([0, -2.6], 'the equator is inside', 15)] },
    { test: (p, { opts, kind }) => kind === 'latlon' && opts[p] === 'poles', hint: () => [note([0, -2.6], 'the open range misses a meridian', 13)] },
  ],
}));

// ═════════════════════════ lie.chart-transition ═════════════════════════
type CT = { th: number; cw: boolean };
const wrapDeg = (x: number) => { const w = ((((x + 180) % 360) + 360) % 360) - 180; return w === -180 ? 180 : w; };
const ctTruth = ({ th, cw }: CT) => wrapDeg(cw ? 90 - th : th - 90);
const ctAng = (cw: boolean, thN: number) => (cw ? 90 - thN : 90 + thN) * DEG;   // math angle of a point with chart-N coordinate thN
const CR = 2.3;
P.push(defineProbe<CT, number>({
  id: 'lie.chart-transition/convert-angle', concept: 'lie.chart-transition', pattern: 'set-value', prompt: 'Set the north-chart angle θ_N.', difficulty: 2,
  generate: (r) => {
    const cw = r() < 0.5;
    // never an instance where copying θ_E is already right (θ_E = 45° or −135° on a clockwise chart)
    const ths = range(-165, 165, 15).filter((t) => t !== -90 && t !== 90 && t !== 0 && ctTruth({ th: t, cw }) !== t);
    return { th: r.pick(ths), cw };
  },
  scene: ({ th, cw }) => {
    const P0 = mulP(u2(th * DEG), CR);
    return scene2([-4.6, -3.2, 4.6, 3.6], circ([0, 0], CR, 'given', { width: 2.5 }),
      seg([0, 0], [CR + 0.5, 0], 'fixed', 1.5, true), txt([CR + 0.75, -0.35], 'θ_E = 0', 14, 'fixed'),
      seg([0, 0], [0, CR + 0.4], 'fixed', 1.5, true), txt([0.75, CR + 0.55], 'θ_N = 0', 14, 'fixed'),
      ...arcArrow([0, 0], 0.7, 0, th * DEG, 'accent', 2.2),
      ...arcArrow([0, 0], CR + 0.3, 90 * DEG, (cw ? 70 : 110) * DEG, 'given', 1.8), txt(mulP(u2((cw ? 62 : 118) * DEG), CR + 0.75), 'θ_N +', 13),
      pt(P0, 'accent', 8, 'p'), txt([-3.3, 3.0], `θ_E = ${deg(th)}`, 22, 'accent'),
      txt([3.4, -2.7], cw ? 'clockwise' : 'counter-clockwise', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -180, max: 180, step: 15, start: 0, display: 'slider' }),
  truth: (c) => ctTruth(c),
  reveal: (c) => [...arcArrow([0, 0], 1.2, 90 * DEG, ctAng(c.cw, ctTruth(c)), 'truth', 3), truthText([-3.3, 2.3], `θ_N = ${deg(ctTruth(c))}`, 20)],
  hints: (c) => [
    [ring([0, CR], 0.4)],
    [...arcArrow([0, 0], CR + 0.3, 90 * DEG, (c.cw ? 45 : 135) * DEG, 'hint', 3), note([-3.3, -2.0], c.cw ? '+ is clockwise' : '+ is counter-clockwise', 14)],
    [note([-3.3, -2.6], `|θ_N| ${Math.abs(ctTruth(c)) > 90 ? '> 90°' : '≤ 90°'}`, 15)],
    [mark([CR, 0]), note([CR + 0.6, 0.45], c.cw ? 'θ_N = 90°' : 'θ_N = −90°', 14)],
  ],
  misconceptions: [
    { test: (v, c) => v === c.th && v !== ctTruth(c), hint: () => [note([0, -2.9], 'zero moved to north', 15)] },
    { test: (v, c) => v === wrapDeg(c.cw ? c.th - 90 : 90 - c.th) && v !== ctTruth(c), hint: (c) => [note([0, -2.9], c.cw ? 'this chart runs clockwise' : 'this chart runs counter-clockwise', 14)] },
  ],
}));

// Sketch the change of chart θ_E ↦ θ_N on the overlap (x = θ_E / 90°, y = θ_N / 90°).
const wrapH = (v: number) => { const w = ((((v + 2) % 4) + 4) % 4) - 2; return w === -2 ? 2 : w; };
const CT_XS = Array.from({ length: 32 }, (_, j) => -2 + (4 * j) / 31);
P.push(defineProbe<{ cw: boolean }, number[]>({
  id: 'lie.chart-transition/sketch-transition', concept: 'lie.chart-transition', pattern: 'sketch-curve', prompt: 'Sketch θ_N against θ_E.', difficulty: 3,
  generate: (r) => ({ cw: r() < 0.5 }),
  scene: ({ cw }) => scene2([-2.7, -2.7, 5.5, 2.8],
    arr([-2.2, 0], [2.3, 0], 'fixed', undefined, 1.2), arr([0, -2.3], [0, 2.4], 'fixed', undefined, 1.2),
    ...[-2, -1, 1, 2].flatMap((t): El2[] => [seg([t, -0.06], [t, 0.06], 'fixed', 1.5), seg([-0.06, t], [0.06, t], 'fixed', 1.5), txt([t, -0.25], `${n(t * 90)}°`, 11, 'fixed'), txt([-0.38, t], `${n(t * 90)}°`, 11, 'fixed')]),
    txt([2.35, 0.25], 'θ_E', 15), txt([0.35, 2.5], 'θ_N', 15),
    circ([4.0, 0], 1.1, 'given', { width: 2 }), arr([4.0, 0], [5.3, 0], 'fixed', undefined, 1.5), arr([4.0, 0], [4.0, 1.3], 'fixed', undefined, 1.5),
    txt([5.1, -0.3], 'E', 13), txt([4.3, 1.3], 'N', 13), ...arcArrow([4.0, 0], 0.5, 0.2, 1.2, 'accent', 1.8),
    ...arcArrow([4.0, 0], 1.45, 90 * DEG, (cw ? 60 : 120) * DEG, 'given', 1.6), txt([4.0, -1.6], cw ? 'θ_N clockwise' : 'θ_N counter-clockwise', 12)),
  widget: () => ({ k: 'sketch', from: -2, to: 2, samples: 32, yMin: -2.2, yMax: 2.2 }),
  truth: ({ cw }) => CT_XS.map((x) => cl(wrapH(cw ? 1 - x : x - 1))),
  // The overlap of the two charts is the circle minus W (θ_E's seam) and S (θ_N's seam): two open arcs, on each a
  // smooth shift with smooth inverse. The ends at S and W are drawn hollow: those points are not in the overlap.
  reveal: ({ cw }) => {
    const f1 = (x: number) => (cw ? 1 - x : x - 1), f2 = (x: number) => (cw ? -3 - x : x + 3);
    const hollow = (c: V2, r = 0.08): El2 => circ(c, r, 'truth', { width: 2 });
    return [
      { k: 'curve', f: f1, from: -0.96, to: 1.96, role: 'truth', width: 3 },
      { k: 'curve', f: f2, from: -1.96, to: -1.04, role: 'truth', width: 3 },
      hollow([-1, f1(-1)]), hollow([2, f1(2)]), hollow([-2, f2(-2)]), hollow([-1, f2(-1)]),
      seg([-1, -2.2], [-1, 2.2], 'truth', 1.5, true), truthText([-1.85, 0.3], 'S: not shared', 12),
      hollow([4.0, -1.1], 0.11), hollow([2.9, 0], 0.11), truthText([4.35, -1.3], 'S', 13), truthText([2.7, -0.35], 'W', 13),
    ];
  },
  hints: ({ cw }) => [
    [ring([4.0, 1.1], 0.3), note([4.0, 2.1], 'θ_N = 0 here', 13)],
    [note([1.3, -1.9], cw ? 'slope −1' : 'slope +1', 15)],
    [seg([-1, -2.2], [-1, 2.2], 'hint', 2, true), note([-1.2, -2.45], 'south: not shared', 13)],
    [mark([0, cw ? 1 : -1]), note([0.65, cw ? 1.25 : -1.25], 'east point', 13)],
  ],
  misconceptions: [
    { test: (p) => Math.sqrt(p.reduce((s, y, j) => s + (y - CT_XS[j]!) ** 2, 0) / p.length) < 0.5, hint: () => [note([1.2, 2.3], 'the zero moved: shift', 14)] },
    { test: (p, { cw }) => Math.sqrt(p.reduce((s, y, j) => s + (y - wrapH(cw ? CT_XS[j]! - 1 : 1 - CT_XS[j]!)) ** 2, 0) / p.length) < 0.5, hint: () => [note([1.2, 2.3], 'θ_N runs the other way', 14)] },
  ],
}));

// Two charts are compatible when the change of coordinates is smooth both ways. Each card shows a change
// ψ∘φ⁻¹ (solid) with its mirror in y = x (dashed): the inverse change φ∘ψ⁻¹. A vertical spot on the mirror fails.
type Trans = { f: string; g: (x: number) => number; ok: boolean; lo: number; hi: number };
const TRANS: Trans[] = [
  { f: '2x + 1', g: (x) => 2 * x + 1, ok: true, lo: -1.6, hi: 0.6 },
  { f: 'x + x³', g: (x) => x + x ** 3, ok: true, lo: -1.05, hi: 1.05 },
  { f: 'eˣ', g: Math.exp, ok: true, lo: -1.0, hi: 0.78 },
  { f: 'x/2 − 1', g: (x) => x / 2 - 1, ok: true, lo: -2.2, hi: 2.2 },
  { f: 'x + sin(x)/2', g: (x) => x + Math.sin(x) / 2, ok: true, lo: -1.6, hi: 1.6 },
  { f: 'x³', g: (x) => x ** 3, ok: false, lo: -1.3, hi: 1.3 },
  { f: '∛x', g: Math.cbrt, ok: false, lo: -2.2, hi: 2.2 },
  { f: '(x − 1)³', g: (x) => (x - 1) ** 3, ok: false, lo: -0.3, hi: 2.2 },
  { f: '−x³', g: (x) => -(x ** 3), ok: false, lo: -1.3, hi: 1.3 },
];
const transCard = (m: Trans): Scene2 => scene2([-2.4, -2.5, 2.4, 2.9], arr([-2.2, 0], [2.2, 0], 'fixed', undefined, 1.2), arr([0, -2.3], [0, 2.2], 'fixed', undefined, 1.2),
  seg([-2.2, -2.2], [2.2, 2.2], 'fixed', 1, true),
  { k: 'param', f: (s) => [s, m.g(s)], from: m.lo, to: m.hi, role: 'given', width: 2.5 },
  { k: 'param', f: (s) => [m.g(s), s], from: m.lo, to: m.hi, role: 'accent', width: 2, dash: true },
  txt([0, 2.6], `ψ∘φ⁻¹ = ${m.f}`, 15));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.chart-transition/compatible', concept: 'lie.chart-transition', pattern: 'pick-picture', prompt: 'Pick every pair of compatible charts.', difficulty: 3,
  generate: (r) => ({ ids: pickFour(r, TRANS.map((_, i) => i), (i) => TRANS[i]!.ok) }),
  scene: () => scene2([-6, -3.2, 6, 3.2],
    seg([-5.4, 1.9], [-0.8, 1.9], 'given', 3), txt([-3.1, 2.45], 'overlap on M', 14),
    arr([-4.6, 1.7], [-4.6, -0.3], 'given', 'φ', 2), arr([-1.6, 1.7], [-1.6, -0.3], 'given', 'ψ', 2),
    seg([-5.6, -0.6], [-3.6, -0.6], 'fixed', 2), seg([-2.6, -0.6], [-0.6, -0.6], 'fixed', 2),
    arr([-3.5, -1.1], [-2.7, -1.1], 'accent', undefined, 2), txt([-3.1, -1.55], 'ψ∘φ⁻¹', 15, 'accent'),
    arr([-2.7, -2.1], [-3.5, -2.1], 'accent', undefined, 2), txt([-3.1, -2.55], 'φ∘ψ⁻¹', 15, 'accent'),
    txt([3, 1.6], 'compatible:', 16), txt([3, 0.8], 'both changes smooth', 16), txt([3, -0.4], 'solid: ψ∘φ⁻¹', 14), txt([3, -1.0], 'dashed: φ∘ψ⁻¹', 14, 'accent')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => transCard(TRANS[i]!)) }),
  truth: ({ ids }) => fitIdx(ids, (i) => TRANS[i]!.ok),
  reveal: ({ ids }) => [txt([3, -2.4], letters(fitIdx(ids, (i) => TRANS[i]!.ok)), 26, 'truth'),
    truthText([3, -1.75], 'vertical: not smooth', 14)],
  hints: ({ ids }) => {
    const bad = ids.findIndex((i) => !TRANS[i]!.ok);
    return [
      [box([-3.1, -1.85], 2.6, 1.9)],
      [note([3, -1.75], 'dashed: smooth too', 14)],
      [note([0, 2.85], `${ids.filter((i) => TRANS[i]!.ok).length} of 4 pass`, 15)],
      [note([3, -2.5], `${LET(bad)}: ${TRANS[ids[bad]!]!.f === '∛x' ? 'solid' : 'dashed'} goes vertical`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !TRANS[ids[k]!]!.ok && TRANS[ids[k]!]!.f !== '∛x'), hint: () => [note([0, 2.85], 'its inverse has a cliff', 14)] },
    { test: (p, { ids }) => p.some((k) => TRANS[ids[k]!]!.f === '∛x'), hint: () => [note([0, 2.85], '∛x is vertical at 0', 14)] },
    { test: (p, { ids }) => ids.some((i, k) => TRANS[i]!.f === 'eˣ' && !p.includes(k)), hint: () => [note([0, 2.85], 'eˣ: its inverse ln x is smooth', 13)] },
  ],
}));

// ═════════════════════════ lie.smooth-atlas ═════════════════════════
// A chart only has to land on an OPEN set of ℝⁿ: the endless cylinder flattens onto the plane minus a point
// (height s ↦ ring of radius eˢ), so one chart does; closed surfaces (circle, sphere, torus) need two.
type AShape = 'circle' | 'sphere' | 'line' | 'plane' | 'cylinder' | 'disk' | 'torus';
const ATLAS: Record<AShape, { k: number; name: string }> = {
  circle: { k: 2, name: 'circle' }, sphere: { k: 2, name: 'sphere' }, line: { k: 1, name: 'open line' }, plane: { k: 1, name: 'plane' }, cylinder: { k: 1, name: 'endless tube' }, disk: { k: 1, name: 'open disk' },
  torus: { k: 2, name: 'torus' },
};
const AT_TOR = (q: V2): V2 => [q[0] * 2.4, q[1] * 2.4];
const sphereSide = (c: V2, R: number, role: Role = 'given'): El2[] => [circ(c, R, role, { width: 2.5 }), poly(circlePts([0, 0], 1, 40, PI, 2 * PI).map((p): V2 => [c[0] + p[0] * R, c[1] + p[1] * R * 0.3]), role, 1.5), poly(circlePts([0, 0], 1, 40, 0, PI).map((p): V2 => [c[0] + p[0] * R, c[1] + p[1] * R * 0.3]), 'fixed', 1, { dash: true })];
function atlasEls(s: AShape): El2[] {
  switch (s) {
    case 'circle': return [circ([0, 0], 2, 'given', { width: 2.5 })];
    case 'sphere': return sphereSide([0, 0], 2);
    case 'line': return [seg([-3.5, 0], [3.5, 0], 'given', 2.5), circ([-3.6, 0], 0.1, 'given', { width: 2 }), circ([3.6, 0], 0.1, 'given', { width: 2 })];
    case 'plane': return [poly([[-3.4, -1.4], [2.2, -1.4], [3.4, 1.4], [-2.2, 1.4]], 'given', 2, { closed: true, fill: true, opacity: 0.12 }), txt([3.3, -1.0], '→ ∞', 14, 'fixed')];
    case 'cylinder': return [poly(circlePts([0, 0], 1, 40).map((p): V2 => [p[0] * 1.4, p[1] * 0.4 + 1.8]), 'given', 2), poly(circlePts([0, 0], 1, 40, PI, 2 * PI).map((p): V2 => [p[0] * 1.4, p[1] * 0.4 - 1.8]), 'given', 2), seg([-1.4, 1.8], [-1.4, -1.8], 'given', 2), seg([1.4, 1.8], [1.4, -1.8], 'given', 2), txt([0, 2.5], '↕ ∞', 13, 'fixed')];
    case 'disk': return [circ([0, 0], 2, 'given', { fill: true, opacity: 0.12 }), circ([0, 0], 2, 'given', { width: 2, dash: true })];
    case 'torus': return SHAPES[2]!.draw().map((e) => (e.k === 'polyline' ? { ...e, pts: e.pts.map(AT_TOR) } : e));
  }
}
/** Ring s of the tube (y = 1.2·s) and its image, the circle of radius 0.45·e^s about the flat panel's centre. */
const AT_FLAT: V2 = [2.75, -0.4];
P.push(defineProbe<{ s: AShape }, number>({
  id: 'lie.smooth-atlas/fewest-charts', concept: 'lie.smooth-atlas', pattern: 'count', prompt: 'Fewest charts that cover it?', difficulty: 3,
  generate: (r) => ({ s: r.pick(['circle', 'sphere', 'line', 'plane', 'cylinder', 'disk', 'torus', 'cylinder'] as const) }),
  scene: ({ s }) => scene2([-4.2, -3.1, 4.2, 3.2], ...atlasEls(s), txt([-3.2, 2.7], ATLAS[s].name, 18)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ s }) => ATLAS[s].k,
  reveal: ({ s }) => [truthText([0, -2.75], `${ATLAS[s].k} chart${ATLAS[s].k > 1 ? 's' : ''}`, 22),
    ...(s === 'cylinder' ? [...[-1, 0, 1].map((k) => circ(AT_FLAT, 0.45 * Math.exp(k), 'truth', { width: 2 })), circ(AT_FLAT, 0.08, 'truth', { width: 2 }), truthText([2.75, -2.2], 'plane minus a point', 13)] : [])],
  hints: ({ s }) => {
    const compact = ATLAS[s].k === 2;
    // The torus chart: the torus cut along one tube circle (an open annulus); the cut is missed.
    const ta = -PI / 2 + 0.52, torCut = AT_TOR([0.53, -0.46]);
    const gap: V2 = s === 'torus' ? torCut : [0, 2];
    const patch: El2[] = s === 'circle' ? [poly(circlePts([0, 0], 2.25, 60, PI / 2 + 0.12, PI / 2 + 2 * PI - 0.12), 'hint', 4)]
      : s === 'sphere' ? [circ([0, 0], 1.85, 'hint', { fill: true, opacity: 0.2 })]
      : s === 'torus' ? [poly(circlePts([0, 0], 1, 48, ta + 0.12, ta + 2 * PI - 0.12).map((q) => AT_TOR([q[0] * 1.4, q[1] * 0.8])), 'hint', 4), seg(AT_TOR([0.7, -0.69]), AT_TOR([0.36, -0.22]), 'hint', 3, true)]
      : s === 'cylinder' ? [...[-1, 0, 1].flatMap((k): El2[] => [poly(circlePts([0, 0], 1, 40).map((p): V2 => [p[0] * 1.4, p[1] * 0.35 + 1.2 * k]), 'hint', 2), circ(AT_FLAT, 0.45 * Math.exp(k), 'hint', { width: 2 })]),
        arr([1.5, 1.3], [2.3, 1.3], 'hint', undefined, 2), note([2.75, 1.75], 'rings → circles', 13)]
      : [note([0, 0], 'one flat piece', 15)];
    return [
      [box([0, 0], s === 'torus' ? 7.3 : s === 'cylinder' ? 3.4 : 5, 4.6)],
      [note([2.6, 2.7], 'chart = flat piece', 14)],
      [...patch, ...(compact ? [ring(gap, 0.3), note(addP(gap, [1.3, 0.2]), 'missed', 14)] : [])],
      compact ? [circ(gap, 0.6, 'hint', { fill: true, opacity: 0.3 }), note(addP(gap, [-1.6, 0.2]), 'cover the gap', 14)]
        : s === 'cylinder' ? [poly(circlePts(AT_FLAT, 1.35, 48), 'hint', 1, { closed: true, fill: true, opacity: 0.18 }), circ(AT_FLAT, 0.08, 'hint', { width: 2 }), note([2.75, -2.2], 'plane minus a point', 13)]
        : [note([0, -2.5], 'already flat', 15)],
    ];
  },
  misconceptions: [
    { test: (v, { s }) => v === 1 && ATLAS[s].k === 2, hint: () => [note([0, -2.85], 'closed: no single flattening', 13)] },
    { test: (v, { s }) => v === 2 && s === 'cylinder', hint: () => [note([0, -2.85], 'it flattens to a ring', 13)] },
    { test: (v, { s }) => v > ATLAS[s].k, hint: () => [note([0, -2.85], 'fewer pieces will do', 14)] },
  ],
}));

// Which pair of angle charts covers the whole circle?
type Pair = 'good' | 'same' | 'halves' | 'short';
function pairEls(kind: Pair, off: number): El2[] {
  const g = 0.1, arcs: [number, number, Role, number][] = kind === 'good' ? [[off + g, off + 2 * PI - g, 'accent', 1.15], [off + PI * 0.75 + g, off + PI * 2.75 - g, 'given', 1.4]]
    : kind === 'same' ? [[off + g, off + 2 * PI - g, 'accent', 1.15], [off + g, off + 2 * PI - g, 'given', 1.4]]
    : kind === 'halves' ? [[off + g, off + PI - g, 'accent', 1.15], [off + PI + g, off + 2 * PI - g, 'given', 1.4]]
    : [[off + g, off + 2 * PI - g, 'accent', 1.15], [off + PI * 0.65, off + PI * 1.35, 'given', 1.4]];
  return [circ([0, 0], 0.9, 'fixed', { width: 1 }), ...arcs.flatMap(([a0, a1, role, rr]): El2[] => [poly(circlePts([0, 0], rr, 40, a0, a1), role, 3.5), circ(mulP(u2(a0), rr), 0.07, role, { width: 2 }), circ(mulP(u2(a1), rr), 0.07, role, { width: 2 })])];
}
P.push(defineProbe<{ off: number; opts: Pair[] }, number>({
  id: 'lie.smooth-atlas/pair-covers', concept: 'lie.smooth-atlas', pattern: 'pick-picture', prompt: 'Which pair of charts covers the circle?', difficulty: 2,
  generate: (r) => ({ off: r.pick([0, 0.5, 1, 1.6, 2.4, 3]), opts: r.shuffle(['good', 'same', 'halves', 'short'] as Pair[]) }),
  scene: ({ off }) => scene2([-5, -2.6, 5, 2.8], circ([-2, 0], 1.6, 'fixed', { width: 1 }), poly(circlePts([-2, 0], 1.85, 60, off + 0.1, off + 2 * PI - 0.1), 'accent', 4),
    circ(addP([-2, 0], mulP(u2(off), 1.85)), 0.1, 'accent', { width: 2.5 }), txt([-2, 2.35], 'one angle chart', 15),
    txt([2.6, 0.5], 'misses one point', 15), txt([2.6, -0.3], '(open arc)', 14, 'fixed')),
  widget: ({ off, opts }) => ({ k: 'choice', options: opts.map((o) => scene2([-1.7, -1.7, 1.7, 1.7], ...pairEls(o, off))) }),
  truth: ({ opts }) => opts.indexOf('good'),
  reveal: ({ opts }) => [truthText([2.6, -1.4], `${LET(opts.indexOf('good'))}`, 26)],
  hints: ({ off, opts }) => [
    [ring(addP([-2, 0], mulP(u2(off), 1.85)), 0.35)],
    [note([2.6, 1.6], 'cover every point', 13)],
    [note([2.6, -1.4], 'check each gap', 15)],
    [note([2.6, -2.1], `${LET(opts.indexOf('same'))}: same gap`, 15)],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'halves', hint: () => [note([0, -2.4], 'open halves miss their ends', 14)] },
    { test: (p, { opts }) => opts[p] === 'same', hint: () => [note([0, -2.4], 'both miss the same point', 14)] },
  ],
}));

// ═════════════════════════ lie.smooth-map-manifolds ═════════════════════════
// The line wraps onto the circle; read it through the circle's angle chart θ ∈ (−π, π].
type Wrap = { kk: number; c: number };
const WRAPS: Wrap[] = [{ kk: 1, c: 1 }, { kk: 1, c: -1 }, { kk: 1, c: 2 }, { kk: -1, c: 0.5 }, { kk: -1, c: -1.5 }, { kk: 2, c: 0 }, { kk: 2, c: 1 }];
const wrapPi = (x: number) => wrap(x);
const WR_XS = Array.from({ length: 31 }, (_, j) => -3 + (6 * j) / 30);
const wrapLabel = ({ kk, c }: Wrap) => `${kk === 1 ? '' : kk === -1 ? '−' : kk}t${c ? (c > 0 ? ' + ' : ' − ') + n(Math.abs(c)) : ''}`;
P.push(defineProbe<Wrap, number[]>({
  id: 'lie.smooth-map-manifolds/wrap-sketch', concept: 'lie.smooth-map-manifolds', pattern: 'sketch-curve', prompt: 'Sketch the map in the angle chart.', difficulty: 3,
  generate: (r) => r.pick(WRAPS),
  scene: (w) => scene2([-3.5, -3.9, 7, 4],
    arr([-3.2, 0], [3.3, 0], 'fixed', undefined, 1.2), arr([0, -3.6], [0, 3.7], 'fixed', undefined, 1.2),
    seg([-3, PI], [3, PI], 'fixed', 1, true), seg([-3, -PI], [3, -PI], 'fixed', 1, true), txt([-0.3, PI + 0.25], 'π', 14, 'fixed'), txt([-0.4, -PI - 0.25], '−π', 14, 'fixed'),
    ...[-3, -2, -1, 1, 2, 3].map((t) => txt([t, -0.3], String(t), 11, 'fixed')), txt([3.3, 0.3], 't', 15), txt([0.35, 3.8], 'θ', 15),
    circ([5.3, 0.3], 1.1, 'given', { width: 2.5 }), seg([5.3, 0.3], [6.6, 0.3], 'fixed', 1, true), pt(addP([5.3, 0.3], mulP(u2(wrapPi(w.c)), 1.1)), 'accent', 7),
    ...arcArrow([5.3, 0.3], 0.5, 0, wrapPi(w.c), 'accent', 1.8), txt([5.3, -1.3], 'θ ∈ (−π, π]', 13),
    txt([5.3, 2.75], 'F(t) = (cos u, sin u)', 14), txt([5.3, 2.1], `u = ${wrapLabel(w)}`, 15, 'accent')),
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: 31, yMin: -3.6, yMax: 3.6 }),
  truth: (w) => WR_XS.map((t) => cl(wrapPi(w.kk * t + w.c))),
  reveal: (w) => {
    const els: El2[] = [];
    for (let m = -3; m <= 3; m++) {
      const a = (-PI + 2 * PI * m - w.c) / w.kk, b = (PI + 2 * PI * m - w.c) / w.kk, lo = Math.max(-3, Math.min(a, b)), hi = Math.min(3, Math.max(a, b));
      if (hi > lo + 0.01) els.push({ k: 'curve', f: (t) => w.kk * t + w.c - 2 * PI * m, from: lo + 0.005, to: hi - 0.005, role: 'truth', width: 3 });
    }
    // Each jump is only the chart's seam (θ = ±π is not in the chart): the other chart θ' ∈ (0, 2π) reads F there
    // as a straight piece with no jump, so F is smooth.
    const jumps = range(-3, 3).map((m) => (PI + 2 * PI * m - w.c) / w.kk).filter((t) => t > -2.9 && t < 2.9).sort((a, b) => a - b);
    jumps.forEach((t, j) => els.push(circ([t, PI], 0.1, 'truth', { width: 2 }), circ([t, -PI], 0.1, 'truth', { width: 2 }),
      seg([t - 0.4, PI - 0.4 * w.kk], [t + 0.4, PI + 0.4 * w.kk], 'truth', 2.5, true),
      ...(j === 0 ? [truthText([Math.max(-2.4, Math.min(2.4, t + (w.kk > 0 ? -0.95 : 0.95))), PI + 0.45], 'other chart', 13)] : [])));
    els.push(circ([5.3 - 1.1, 0.3], 0.12, 'truth', { width: 2.5 }), truthText([3.7, -0.4], 'not in chart', 12));
    return els;
  },
  hints: (w) => {
    const a = (-PI - w.c) / w.kk, b = (PI - w.c) / w.kk;
    return [
      [mark([0, wrapPi(w.c)]), note([0.8, wrapPi(w.c) + 0.35], 't = 0', 13)],
      [note([-1.8, 3.6], `slope ${n(w.kk)}`, 15)],
      [seg([-3, PI], [3, PI], 'hint', 2.5, true), seg([-3, -PI], [3, -PI], 'hint', 2.5, true), note([2.2, -3.45], 'wraps at ±π', 13)],
      [seg([Math.max(-3, Math.min(a, b)), w.kk * Math.max(-3, Math.min(a, b)) + w.c], [Math.min(3, Math.max(a, b)), w.kk * Math.min(3, Math.max(a, b)) + w.c], 'hint', 3)],
    ];
  },
  misconceptions: [
    { test: (p, w) => Math.sqrt(p.reduce((s, y, j) => s + (y - Math.max(-3.6, Math.min(3.6, w.kk * WR_XS[j]! + w.c))) ** 2, 0) / p.length) < 0.5, hint: () => [note([-1.5, -3.45], 'the angle wraps at ±π', 14)] },
  ],
}));

// Which maps of the circle to itself are diffeomorphisms?
type CMap = { f: string; g: (t: number) => number; ok: boolean; why: string };
const CMAPS: CMap[] = [
  { f: 'θ + 1', g: (t) => t + 1, ok: true, why: '' },
  { f: '−θ', g: (t) => -t, ok: true, why: '' },
  { f: 'θ + sin(θ)/2', g: (t) => t + Math.sin(t) / 2, ok: true, why: '' },
  { f: '2θ', g: (t) => 2 * t, ok: false, why: 'two to one' },
  { f: '|θ|', g: (t) => Math.abs(wrap(t)), ok: false, why: 'folds' },
  { f: '3θ', g: (t) => 3 * t, ok: false, why: 'three to one' },
];
// 12 sample angles, symmetric under θ ↦ −θ: 2θ and |θ| send them in pairs onto 6 images, 3θ in triples onto 4,
// while the diffeomorphisms keep 12 distinct images.
const SRC12 = Array.from({ length: 12 }, (_, k) => wrap(PI / 12 + (k * PI) / 6));
/** How many sample dots land on the image of t (an image dot hit m times is drawn bigger). */
const hits = (m: CMap, t: number) => SRC12.filter((u) => Math.abs(angleDiff(m.g(u), m.g(t))) < 1e-6).length;
const cmapCard = (m: CMap): Scene2 => scene2([-1.9, -2.1, 1.9, 1.9], circ([0, 0], 1, 'fixed', { width: 1.2 }), circ([0, 0], 1.5, 'fixed', { width: 1, dash: true }),
  ...SRC12.flatMap((t): El2[] => [pt(mulP(u2(t), 1), 'given', 3.5), arr(mulP(u2(t), 1.05), mulP(u2(m.g(t)), 1.45), 'fixed', undefined, 1), pt(mulP(u2(m.g(t)), 1.5), 'accent', [0, 4, 7, 9][Math.min(3, hits(m, t))]!)]),
  txt([0, -1.85], m.f, 16));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.smooth-map-manifolds/circle-diffeo', concept: 'lie.smooth-map-manifolds', pattern: 'pick-picture', prompt: 'Pick every diffeomorphism of the circle.', difficulty: 3,
  generate: (r) => ({ ids: pickFour(r, CMAPS.map((_, i) => i), (i) => CMAPS[i]!.ok) }),
  scene: () => scene2([-6, -3, 6, 3.1], circ([-3, 0], 1.6, 'fixed', { width: 1.5 }), circ([-3, 0], 2.3, 'fixed', { width: 1, dash: true }),
    ...SRC12.flatMap((t): El2[] => [pt(addP([-3, 0], mulP(u2(t), 1.6)), 'given', 5), arr(addP([-3, 0], mulP(u2(t), 1.65)), addP([-3, 0], mulP(u2(t + 0.4), 2.25)), 'fixed', undefined, 1.2), pt(addP([-3, 0], mulP(u2(t + 0.4), 2.3)), 'accent', 6)]),
    pt([1.2, 1.2], 'given', 6), txt([2.6, 1.2], 'a point θ', 15), pt([1.2, 0.4], 'accent', 6), txt([2.8, 0.4], 'its image F(θ)', 15),
    txt([2.8, -0.8], 'θ in angle chart', 14, 'fixed'), txt([-3, 2.75], 'F = θ + 0.4', 15)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => cmapCard(CMAPS[i]!)), tall: true }),
  truth: ({ ids }) => fitIdx(ids, (i) => CMAPS[i]!.ok),
  reveal: ({ ids }) => [txt([5.1, -1.95], letters(fitIdx(ids, (i) => CMAPS[i]!.ok)), 22, 'truth'),
    ...ids.map((i, k) => ({ k, why: CMAPS[i]!.why })).filter((b) => b.why).map((b, j) => truthText([2.2, -1.4 - 0.55 * j], `${LET(b.k)}: ${b.why}`, 14))],
  hints: ({ ids }) => {
    const bad = ids.findIndex((i) => !CMAPS[i]!.ok);
    return [
      [ring([1.2, 0.4], 0.35), note([2.8, -1.4], 'watch outer dots', 14)],
      [note([2.8, -1.9], 'dots land together: ✗', 13)],
      [note([2.8, 2.2], `${ids.filter((i) => CMAPS[i]!.ok).length} of 4`, 17)],
      [note([-3, -2.7], `${LET(bad)}: ${CMAPS[ids[bad]!]!.why}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !CMAPS[ids[k]!]!.ok), hint: () => [note([0, -2.75], 'its inverse is not a map', 13)] },
  ],
}));

// ═════════════════════════ lie.derivation ═════════════════════════
// Rate of an area f·g whose sides grow at rates Df, Dg: the product rule as two strips.
type Prod = { c: number; d: number; a: number; b: number };
P.push(defineProbe<Prod, number>({
  id: 'lie.derivation/product-rate', concept: 'lie.derivation', pattern: 'set-value', prompt: 'How fast does the area f·g grow?', difficulty: 2,
  generate: (r) => {
    let o: Prod = { c: 3, d: 2, a: 1, b: 2 };
    for (let t = 0; t < 30; t++) { o = { c: r.int(1, 4), d: r.int(1, 4), a: r.pick([-2, -1, 1, 2, 3]), b: r.pick([-2, -1, 1, 2, 3]) }; const v = o.a * o.d + o.c * o.b; if (v !== 0 && o.a * o.b !== v && o.a + o.b !== v && o.a * o.d !== v && o.c * o.b !== v) break; }
    return o;
  },
  scene: ({ c, d, a, b }) => scene2([-1.6, -1.6, 8.4, 5.6], grid(1),
    rect(0, 0, c, d, 'given', 2.5, { fill: true, opacity: 0.12 }), rect(0, 0, c, d, 'given', 2.5),
    arr([c, d / 2], [c + 0.45 * a, d / 2], 'accent', undefined, 3), arr([c / 2, d], [c / 2, d + 0.45 * b], 'accent', undefined, 3),
    txt([c / 2, -0.55], `f = ${c}`, 16), txt([-0.7, d / 2], `g = ${d}`, 16),
    txt([6.2, 4.6], `Df = ${n(a)}`, 20, 'accent'), txt([6.2, 3.8], `Dg = ${n(b)}`, 20, 'accent'), txt([6.2, 2.7], 'D(f·g) = ?', 20)),
  widget: () => ({ k: 'value', min: -20, max: 28, step: 1, start: 0, display: 'slider' }),
  truth: ({ c, d, a, b }) => a * d + c * b,
  reveal: ({ c, d, a, b }) => [truthText([6.2, 1.6], `${n(a)}·${d} + ${c}·${n(b)} = ${n(a * d + c * b)}`, 18)],
  hints: ({ c, d, a, b }) => [
    [box([c / 2, d / 2], c + 0.3, d + 0.3)],
    [rect(c, 0, c + 0.35 * Math.sign(a), d, 'hint', 2.5, { fill: true, opacity: 0.35 }), note([c + 0.9, -0.55], 'Df·g', 15)],
    [rect(0, d, c, d + 0.35 * Math.sign(b), 'hint', 2.5, { fill: true, opacity: 0.35 }), note([-0.6, d + 0.6], 'f·Dg', 15)],
    [note([6.2, 1.6], `Df·g = ${n(a * d)}`, 18)],
  ],
  misconceptions: [
    { test: (v, { a, b }) => v === a * b, hint: () => [note([6.2, 0.6], 'rates do not multiply', 15)] },
    { test: (v, { a, b }) => v === a + b, hint: () => [note([6.2, 0.6], 'weight by the other side', 15)] },
    { test: (v, { a, d, c, b }) => v === a * d || v === c * b, hint: () => [note([6.2, 0.6], 'both sides grow', 15)] },
  ],
}));

// Which rules on functions are derivations (linear + product rule)?
// lhs/rhs: the product-rule test with f = g = x at p = (1, 0): D(x·x) against Dx·x(p) + x(p)·Dx = 2·Dx.
type Rule = { f: string; ok: boolean; why: string; lhs: number; rhs: number };
const RULES: Rule[] = [
  { f: 'f ↦ ∂f/∂x(p)', ok: true, why: '', lhs: 2, rhs: 2 },
  { f: 'f ↦ 3∂f/∂y(p)', ok: true, why: '', lhs: 0, rhs: 0 },
  { f: 'f ↦ ∂f/∂x(p) − ∂f/∂y(p)', ok: true, why: '', lhs: 2, rhs: 2 },
  { f: 'f ↦ f(p)', ok: false, why: 'no product rule', lhs: 1, rhs: 2 },
  { f: 'f ↦ (∂f/∂x(p))²', ok: false, why: 'not linear', lhs: 4, rhs: 2 },
  { f: 'f ↦ f(p) + ∂f/∂x(p)', ok: false, why: 'D(1) ≠ 0', lhs: 3, rhs: 4 },
  { f: 'f ↦ ∂²f/∂x²(p)', ok: false, why: 'no product rule', lhs: 2, rhs: 0 },
];
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.derivation/pick-derivation', concept: 'lie.derivation', pattern: 'pick-picture', prompt: 'Pick every derivation at p.', difficulty: 3,
  generate: (r) => ({ ids: pickFour(r, RULES.map((_, i) => i), (i) => RULES[i]!.ok) }),
  scene: () => scene2([-6, -3, 6, 3], txt([0, 2.4], 'a derivation D must be', 16, 'fixed'),
    txt([0, 1.3], 'D(f + g) = Df + Dg', 24), txt([0, 0.1], 'D(f·g) = Df·g(p) + f(p)·Dg', 24),
    pt([-5, -1.6], 'given', 6), txt([-5, -2.05], 'p = (1, 0)', 14), arr([-5, -1.6], [-3.8, -1.0], 'accent', 'v'), txt([-4.4, -2.65], 'like a rate along v', 14, 'fixed')),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => fcard(RULES[i]!.f, 16)) }),
  truth: ({ ids }) => fitIdx(ids, (i) => RULES[i]!.ok),
  reveal: ({ ids }) => [txt([4.6, -2.6], letters(fitIdx(ids, (i) => RULES[i]!.ok)), 26, 'truth'), truthText([-0.35, -0.95], 'test f = g = x', 14),
    ...ids.map((i, k) => txt([-1.2 + 1.7 * (k % 2), -1.55 - 0.6 * Math.floor(k / 2)], `${LET(k)}: ${RULES[i]!.lhs} ${RULES[i]!.lhs === RULES[i]!.rhs ? '=' : '≠'} ${RULES[i]!.rhs}`, 15, 'truth'))],
  hints: ({ ids }) => {
    const bad = ids.findIndex((i) => !RULES[i]!.ok), A = RULES[ids[0]!]!;
    return [
      [box([0, 0.1], 9.5, 0.9)],
      [note([0, -0.8], 'try f = g = x', 15)],
      [note([2.4, -1.55], `A: D(x·x) = ${A.lhs}`, 15), note([2.4, -2.15], `Dx·1 + 1·Dx = ${A.rhs}`, 15)],
      [note([2.4, -2.75], `${LET(bad)}: ${RULES[ids[bad]!]!.why}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => RULES[ids[k]!]!.f === 'f ↦ f(p)'), hint: () => [note([-1.6, -2.2], 'f(p): D(1·1) would be 1', 13)] },
    { test: (p, { ids }) => p.some((k) => RULES[ids[k]!]!.why === 'not linear'), hint: () => [note([-1.6, -2.2], 'squaring breaks D(2f) = 2Df', 13)] },
    { test: (p, { ids }) => p.some((k) => RULES[ids[k]!]!.f === 'f ↦ ∂²f/∂x²(p)'), hint: () => [note([-1.6, -2.2], '∂²: try f = g = x', 13)] },
  ],
}));

// ═════════════════════════ lie.tangent-space ═════════════════════════
const TS_R = 1.5;
type Tilt = { la: number; lo: number };
const tiltN = ({ la, lo }: Tilt): V3 => sph(la * DEG, lo * DEG);
const tiltP = (t: Tilt): V3 => mul3(tiltN(t), TS_R);
const I3: Mat = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const angle3 = (a: V3, b: V3) => Math.acos(Math.max(-1, Math.min(1, d3(a, b) / (Math.hypot(...a) * Math.hypot(...b) || 1))));
const colZ = (M: Mat): V3 => [M[0]![2]!, M[1]![2]!, M[2]![2]!];
const posOf = (M: Mat): V3 => [M[0]![3]!, M[1]![3]!, M[2]![3]!];
const sphereWire = (R: number, c: V3 = [0, 0, 0]): El3[] => [
  ...[-60, -30, 0, 30, 60].map((la): El3 => ({ k: 'path3', pts: Array.from({ length: 49 }, (_, j) => add3(c, mul3(sph(la * DEG, (2 * PI * j) / 48), R))), role: 'fixed', width: 1 })),
  ...range(0, 150, 30).map((lo): El3 => ({ k: 'path3', pts: Array.from({ length: 49 }, (_, j) => add3(c, mul3(sph((2 * PI * j) / 48, lo * DEG), R))), role: 'fixed', width: 1 })),
];
P.push(defineProbe<Tilt, Mat>({
  id: 'lie.tangent-space/tilt-sheet', concept: 'lie.tangent-space', pattern: 'place-frame', prompt: 'Tilt the sheet to touch at p.', difficulty: 3,
  generate: (r) => ({ la: r.pick([0, 15, 30, 45, 60, -30]), lo: r.pick(range(-90, 90, 15)) }),
  scene: (t) => scene3([
    { k: 'sphere3', c: [0, 0, 0], r: TS_R, role: 'given', opacity: 0.22 }, ...sphereWire(TS_R),
    { k: 'plane3', point: [0, 0, TS_R], normal: [0, 0, 1], size: 1.3, role: 'fixed', opacity: 0.5 }, { k: 'text3', at: [0, 0, TS_R + 0.35], text: 'touches here', size: 13 },
    { k: 'point3', at: tiltP(t), size: 0.07, role: 'accent', label: 'p' },
  ], { distance: 6.5, target: [0, 0, 0], yaw: t.lo * DEG + 0.55, pitch: 0.45 }),
  widget: (t) => ({ k: 'frame3', start: homog(I3, tiltP(t)) }),
  truth: (t) => homog(mul(rotZ(t.lo * DEG), rotY((90 - t.la) * DEG)), tiltP(t)),
  judge: (M, t) => {
    const ea = angle3(colZ(M), tiltN(t)), ep = Math.hypot(...posOf(M).map((x, k) => x - tiltP(t)[k]!));
    return { ok: ea <= 12 * DEG && ep <= 0.35, err: ea / (12 * DEG) + ep / 0.35 };
  },
  live: (_t, M) => [{ k: 'plane3', point: posOf(M), normal: colZ(M), size: 1.3, role: 'pred', opacity: 0.4 }],
  reveal: (t) => [{ k: 'plane3', point: tiltP(t), normal: tiltN(t), size: 1.4, role: 'truth', opacity: 0.45 }],
  hints: (t) => {
    const p = tiltP(t), e = eEast(t.la * DEG, t.lo * DEG);
    return [
      [ring3(p, 0.3)],
      [{ k: 'arrow3', from: [0, 0, 0], to: mul3(tiltN(t), TS_R + 0.6), role: 'hint', label: 'radius' }, note3(mul3(tiltN(t), TS_R + 0.9), 'sheet ⟂ radius')],
      [{ k: 'axis3', point: p, dir: tiltN(t), length: 2.4, role: 'hint', solid: true }],
      [{ k: 'path3', pts: Array.from({ length: 49 }, (_, j) => mul3(sph(t.la * DEG, (2 * PI * j) / 48), TS_R * 1.01)), role: 'hint', width: 3 }, nudge3(p, add3(p, mul3(e, 0.8)), 'in the sheet')],
    ];
  },
  misconceptions: [
    { test: (M) => angle3(colZ(M), [0, 0, 1]) < 10 * DEG, hint: () => [note3([0, 0, -2.2], 'tilt with the surface')] },
  ],
}));

// Dimension of tangent spaces.
type TObj = 'torus' | 'SO3' | 'SE3' | 'circle' | 'sphere' | 'SE2';
const TDIM: Record<TObj, { d: number; name: string }> = {
  torus: { d: 2, name: 'torus' }, SO3: { d: 3, name: 'SO(3)' }, SE3: { d: 6, name: 'SE(3)' },
  circle: { d: 1, name: 'circle' }, sphere: { d: 2, name: 'sphere' }, SE2: { d: 3, name: 'SE(2)' },
};
/** Hint pictures at p: H3 one tangent direction, H4 one more independent one (never all of them). */
function tdirs(o: TObj): [El2[], El2[]] {
  const { p } = tobjEls(o);
  const a = (d: V2, label?: string, w = 3): El2 => arr(p, addP(p, d), 'hint', label, w);
  switch (o) {
    case 'circle': { const t = u2(-0.7 + PI / 2), rr = u2(-0.7); return [[a(mulP(t, 1.0), 'one way')], [a(mulP(rr, 0.9)), note(addP(p, mulP(rr, 1.15)), '✗', 18), note(addP(p, [1.3, -0.45]), 'no other way', 13)]]; }
    case 'sphere': return [[a([0.95, -0.12], 'one way')], [a([-0.2, 0.9], 'another way')]];
    case 'torus': return [[a([0.95, 0.24], 'one way')], [a([-0.1, 0.85], 'another way')]];
    case 'SO3': return [arcArrow([1.05, -0.35], 0.32, 0.4, 0.4 + 1.6 * PI, 'hint', 2.5, 'one way'), arcArrow([0.35, 0.84], 0.32, 1.8, 1.8 + 1.6 * PI, 'hint', 2.5, 'another way')];
    case 'SE2': return [[a([0, -1.3], 'one way')], arcArrow(p, 1.1, 2.1, 3.5, 'hint', 2.5, 'another way')];
    case 'SE3': return [[arr([-1.5, -1.6], [-0.3, -2.0], 'hint', 'one way', 3)], [arr([-0.9, -0.8], [-0.5, 0.4], 'hint', undefined, 3), arr([-2.0, -1.4], [-2.8, -0.7], 'hint', 'more slides', 3)]];
  }
}
function tobjEls(o: TObj): { els: El2[]; p: V2 } {
  const fr = (o0: V2, t: number, s = 1, role: Role = 'given'): El2[] => [arr(o0, addP(o0, mulP(u2(t), 1.1 * s)), role, 'x', 2.5), arr(o0, addP(o0, mulP(u2(t + PI / 2), 1.1 * s)), role, 'y', 2.5)];
  switch (o) {
    case 'torus': return { els: SHAPES[2]!.draw().map((e) => e.k === 'polyline' ? { ...e, pts: e.pts.map((q): V2 => [q[0] * 1.8, q[1] * 1.8]) } : e), p: [0.9, -1.2] };
    case 'circle': return { els: [circ([0, 0], 1.8, 'given', { width: 2.5 })], p: mulP(u2(-0.7), 1.8) };
    case 'sphere': return { els: sphereSide([0, 0], 1.8), p: [0.7, 0.6] };
    case 'SO3': return { els: [circ([0, 0], 1.7, 'fixed', { dash: true }), arr([0, 0], [1.5, -0.5], 'x', 'x', 2.5), arr([0, 0], [0.5, 1.2], 'y', 'y', 2.5), arr([0, 0], [-0.9, 0.7], 'z', 'z', 2.5), txt([0, -2.2], 'all frame turns', 14, 'fixed')], p: [0, 0] };
    case 'SE3': return { els: [arr([-1.5, -1], [-0.3, -1.4], 'x', 'x', 2.5), arr([-1.5, -1], [-1.1, 0.2], 'y', 'y', 2.5), arr([-1.5, -1], [-2.3, -0.3], 'z', 'z', 2.5), { k: 'param', f: (s) => [-1.5 + 3 * s, -1 + 2.2 * s * s], from: 0, to: 1, role: 'fixed', width: 1.5, dash: true }, arr([1.5, 1.2], [2.4, 0.6], 'x', undefined, 2), arr([1.5, 1.2], [1.9, 2.1], 'y', undefined, 2), txt([0, -2.2], 'poses in space', 14, 'fixed')], p: [-1.5, -1] };
    case 'SE2': return { els: [rect(-2.6, -1.8, 2.6, 1.8, 'fixed', 1.2), poly([[-1, -0.5], [0.4, -0.5], [0.4, 0.3], [-1, 0.3]], 'given', 2, { closed: true }), ...fr([-0.3, -0.1], 0.3, 0.8), txt([0, -2.2], 'poses in a plane', 14, 'fixed')], p: [-0.3, -0.1] };
  }
}
P.push(defineProbe<{ o: TObj }, number>({
  id: 'lie.tangent-space/dim-tangent', concept: 'lie.tangent-space', pattern: 'count', prompt: 'How many dimensions does T_pM have?', difficulty: 2,
  generate: (r) => ({ o: r.pick(['torus', 'SO3', 'SE3', 'circle', 'sphere', 'SE2'] as const) }),
  scene: ({ o }) => { const { els, p } = tobjEls(o); return scene2([-4, -2.7, 4, 2.9], ...els, pt(p, 'accent', 7, 'p'), txt([-2.9, 2.4], `M = ${TDIM[o].name}`, 20)); },
  widget: () => ({ k: 'count', max: 9, start: 0 }),
  truth: ({ o }) => TDIM[o].d,
  reveal: ({ o }) => [truthText([2.6, 2.4], `dim = ${TDIM[o].d}`, 22)],
  hints: ({ o }) => {
    const { p } = tobjEls(o), d = TDIM[o].d;
    return [
      [ring(p, 0.5)],
      [note([2.6, 2.4], 'dim T_pM = dim M', 15)],
      [note([2.6, 1.7], d <= 2 ? 'at most 2' : d === 3 ? 'between 2 and 4' : 'more than 4', 15), ...tdirs(o)[0]],
      [...tdirs(o)[1]],
    ];
  },
  misconceptions: [
    { test: (v, { o }) => o === 'SO3' && v === 9, hint: () => [note([0, 2.5], '9 entries, but 6 rules', 15)] },
    { test: (v, { o }) => (o === 'SE3' && (v === 12 || v === 16)), hint: () => [note([0, 2.5], '3 turns + 3 slides', 15)] },
    { test: (v, { o }) => (o === 'torus' || o === 'sphere') && v === 3, hint: () => [note([0, 2.5], 'a surface: 2 directions', 15)] },
  ],
}));

// Edge-on view of a surface at p: which arrows lie in the tangent plane?
type Surf = 'sphere' | 'bowl';
type TanArr = { ang: number; len: number; tan: boolean };
const surfAt = (s: Surf, u: number): { p: V2; t: V2; prof: El2 } => s === 'sphere'
  ? { p: mulP(u2(u), 1.4), t: [-Math.sin(u), Math.cos(u)], prof: circ([0, 0], 1.4, 'given', { width: 2.5 }) }
  : { p: [u, 0.45 * u * u - 1], t: unitP([1, 0.9 * u]), prof: { k: 'curve', f: (x) => 0.45 * x * x - 1, from: -2.1, to: 2.1, role: 'given', width: 2.5 } };
P.push(defineProbe<{ s: Surf; u: number; arrs: TanArr[] }, number[]>({
  id: 'lie.tangent-space/pick-tangent', concept: 'lie.tangent-space', pattern: 'pick-picture', prompt: 'Pick every arrow tangent at p.', difficulty: 2,
  generate: (r) => {
    const s = r() < 0.5 ? 'sphere' as const : 'bowl' as const;
    const u = s === 'sphere' ? r.pick([0.5, 1.0, 2.2, 2.6, -0.6]) : r.pick([-1.3, -0.7, 0.8, 1.4]);
    const nt = r.int(1, 3), arrs: TanArr[] = [];
    for (let k = 0; k < 4; k++) arrs.push(k < nt ? { ang: r.pick([0, PI]), len: r.pick([0.8, 1.1]), tan: true } : { ang: r.pick([-1, 1]) * r.pick([35, 55, 90]) * DEG + r.pick([0, PI]), len: r.pick([0.8, 1.1]), tan: false });
    return { s, u, arrs: r.shuffle(arrs) };
  },
  scene: ({ s, u }) => { const { p, prof } = surfAt(s, u); return scene2([-4.5, -2.6, 4.5, 2.6], prof, pt(p, 'accent', 8, 'p'), txt([-3, 2.2], 'seen edge-on', 16), txt([3, 2.2], s === 'sphere' ? 'a ball' : 'a bowl', 16)); },
  widget: ({ s, u, arrs }) => ({ k: 'pick', options: arrs.map((a) => { const { p, t, prof } = surfAt(s, u); return scene2([-2.3, -2.1, 2.3, 2.3], prof, pt(p, 'accent', 6), arr(p, addP(p, mulP(rotP(t, a.ang), a.len)), 'given', undefined, 3)); }) }),
  truth: ({ arrs }) => fitIdx(arrs, (a) => a.tan),
  reveal: ({ s, u, arrs }) => { const { p, t } = surfAt(s, u); return [seg(addP(p, mulP(t, -2.2)), addP(p, mulP(t, 2.2)), 'truth', 3), truthText([0, -2.3], letters(fitIdx(arrs, (a) => a.tan)), 24)]; },
  hints: ({ s, u, arrs }) => {
    const { p, t } = surfAt(s, u), nrm = perpP(t);
    return [
      [ring(p, 0.4)],
      [nudge(p, addP(p, mulP(nrm, s === 'sphere' ? 1 : -1)), 'normal'), note([3, 1.5], 'sheet ⟂ normal', 14)],
      [seg(addP(p, mulP(t, -2.4)), addP(p, mulP(t, 2.4)), 'hint', 2.5, true)],
      [note([0, -2.3], `${arrs.filter((a) => a.tan).length} of 4`, 17)],
    ];
  },
  misconceptions: [
    { test: (p, { arrs }) => p.some((k) => !arrs[k]!.tan), hint: () => [note([0, -1.7], 'must stay in the sheet', 14)] },
  ],
}));

// ═════════════════════════ lie.coordinate-basis ═════════════════════════
type BasisQ = { la: number; lo: number; which: 'lat' | 'lon' };
const BS = 0.45;
const dLat = (la: number, lo: number): V3 => eNorth(la * DEG, lo * DEG);
const dLon = (la: number, lo: number): V3 => mul3(eEast(la * DEG, lo * DEG), Math.cos(la * DEG));
const basisVec = ({ la, lo, which }: BasisQ): V2 => mulP(prjV(CHART_CAM, which === 'lat' ? dLat(la, lo) : dLon(la, lo)), BS);
const dirErr = (a: V2, b: V2) => angleDiff(Math.atan2(a[1], a[0]), Math.atan2(b[1], b[0]));
P.push(defineProbe<BasisQ, V2>({
  id: 'lie.coordinate-basis/draw-basis', concept: 'lie.coordinate-basis', pattern: 'place-vector', prompt: 'Draw the coordinate arrow at p.', difficulty: 2,
  promptFor: ({ which }) => (which === 'lat' ? 'Draw the arrow ∂/∂lat at p.' : 'Draw the arrow ∂/∂lon at p.'),
  generate: (r) => {
    let la = 30, lo = 30;
    for (let t = 0; t < 40; t++) { la = r.pick([-15, 0, 15, 30, 45, 60]); lo = r.pick([-45, -30, -15, 0, 15, 30, 45]); if (facing(CHART_CAM, sph(la * DEG, lo * DEG)) > 0.45) break; }
    return { la, lo, which: r() < 0.5 ? 'lat' : 'lon' };
  },
  scene: (q) => {
    const p = prj(CHART_CAM, sph(q.la * DEG, q.lo * DEG)), other: BasisQ = { ...q, which: q.which === 'lat' ? 'lon' : 'lat' };
    return scene2([-5.6, -4.1, 5.6, 4.3], ...globe(CHART_CAM, 15, 'fixed'), ...chartLabels(CHART_CAM), pt(p, 'accent', 8, 'p'),
      arr(p, addP(p, basisVec(other)), 'given', other.which === 'lat' ? '∂/∂lat' : '∂/∂lon', 2.5),
      txt([-3.6, 3.75], `p = (${deg(q.la)}, ${deg(q.lo)})`, 17), txt([3.4, 3.75], `${q.which === 'lat' ? '∂/∂lat' : '∂/∂lon'} = ?`, 20, 'accent'));
  },
  widget: (q) => { const p = prj(CHART_CAM, sph(q.la * DEG, q.lo * DEG)); return { k: 'vector', from: p, start: addP(p, [-1.0, -1.0]), snap: 0.05 }; },
  truth: (q) => clP(addP(prj(CHART_CAM, sph(q.la * DEG, q.lo * DEG)), basisVec(q))),
  judge: (tip, q) => {
    const p = prj(CHART_CAM, sph(q.la * DEG, q.lo * DEG)), v = subP(tip, p), t = basisVec(q), e = dirErr(v, t), L = lenP(v) / lenP(t);
    return { ok: e <= 15 * DEG && L >= 0.4 && L <= 2.2, err: e / (15 * DEG) + Math.abs(Math.log(Math.max(L, 1e-6))) };
  },
  reveal: (q) => { const p = prj(CHART_CAM, sph(q.la * DEG, q.lo * DEG)); return [truthArrow(p, addP(p, basisVec(q)), q.which === 'lat' ? '∂/∂lat' : '∂/∂lon')]; },
  hints: (q) => {
    const k = CHART_CAM, p = prj(k, sph(q.la * DEG, q.lo * DEG));
    const line = q.which === 'lat' ? lonLine(k, q.lo * DEG, 'hint', 3) : latLine(k, q.la * DEG, 'hint', 3);
    const next = q.which === 'lat' ? prj(k, sph((q.la + 15) * DEG, q.lo * DEG)) : prj(k, sph(q.la * DEG, (q.lo + 15) * DEG));
    return [
      [ring(p, 0.4)],
      [...line, note([3.4, 3.1], q.which === 'lat' ? 'only lat changes' : 'only lon changes', 14)],
      [note([3.4, 2.5], q.which === 'lat' ? 'toward north' : 'toward east', 15)],
      [mark(next), note(addP(next, [0.7, 0.3]), q.which === 'lat' ? 'lat + 15°' : 'lon + 15°', 13)],
    ];
  },
  misconceptions: [
    { test: (tip, q) => { const p = prj(CHART_CAM, sph(q.la * DEG, q.lo * DEG)); return dirErr(subP(tip, p), basisVec({ ...q, which: q.which === 'lat' ? 'lon' : 'lat' })) < 20 * DEG; }, hint: (q) => [note([0, -3.8], q.which === 'lat' ? 'that one is ∂/∂lon' : 'that one is ∂/∂lat', 15)] },
    { test: (tip, q) => { const p = prj(CHART_CAM, sph(q.la * DEG, q.lo * DEG)); return dirErr(subP(tip, p), mulP(basisVec(q), -1)) < 20 * DEG; }, hint: () => [note([0, -3.8], 'the coordinate should grow', 15)] },
  ],
}));

// Read a tangent arrow's coordinates in a skewed chart basis.
type Skew = { e1: V2; e2: V2; a: number; b: number };
const SKEWS: [V2, V2][] = [[[1.2, 0.3], [0.4, 1.1]], [[1.1, -0.3], [0.6, 1.0]], [[1.0, 0.45], [-0.4, 1.1]], [[1.3, 0.3], [0.7, 1.0]]];
const CB_O: V2 = [-2.6, 0], CB_PAN: V2 = [5.6, 0];
const coefPanel = (c: V2, lab1: string, lab2: string): El2[] => [
  ...range(-3, 3).flatMap((k): El2[] => [seg([c[0] + k, c[1] - 3], [c[0] + k, c[1] + 3], 'fixed', 0.8), seg([c[0] - 3, c[1] + k], [c[0] + 3, c[1] + k], 'fixed', 0.8)]),
  arr([c[0] - 3.1, c[1]], [c[0] + 3.3, c[1]], 'fixed', undefined, 1.5), arr([c[0], c[1] - 3.1], [c[0], c[1] + 3.3], 'fixed', undefined, 1.5),
  txt([c[0] + 3.3, c[1] - 0.35], lab1, 14), txt([c[0] + 0.45, c[1] + 3.35], lab2, 14),
  ...[-2, 2].flatMap((k): El2[] => [txt([c[0] + k, c[1] - 0.3], String(k), 11, 'fixed'), txt([c[0] - 0.3, c[1] + k], String(k), 11, 'fixed')]),
];
P.push(defineProbe<Skew, V2>({
  id: 'lie.coordinate-basis/coords', concept: 'lie.coordinate-basis', pattern: 'place-point', prompt: 'Set the arrow’s two chart coordinates.', difficulty: 3,
  generate: (r) => {
    const [e1, e2] = r.pick(SKEWS), vals = [-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2];
    let a = 1, b = 1;
    for (let t = 0; t < 40; t++) { a = r.pick(vals); b = r.pick(vals); const X = addP(mulP(e1, a), mulP(e2, b)); if (a !== b && Math.abs(a) + Math.abs(b) >= 1.5 && Math.abs(X[1]) < 3.1 && X[0] < 3.2 && X[0] > -3.4) break; }
    return { e1, e2, a, b };
  },
  scene: ({ e1, e2, a, b }) => scene2([-6.4, -3.7, 9.3, 3.8], ...chartGrid(CB_O, e1, e2, 2), arr(CB_O, addP(CB_O, e1), 'given', '∂_u', 3), arr(CB_O, addP(CB_O, e2), 'given', '∂_v', 3),
    arr(CB_O, addP(CB_O, addP(mulP(e1, a), mulP(e2, b))), 'accent', 'X', 3), pt(CB_O, 'given', 6, 'p'), ...coefPanel(CB_PAN, 'X^u', 'X^v')),
  widget: () => ({ k: 'point', start: [CB_PAN[0] + 2.5, CB_PAN[1] - 2.5], snap: 0.5 }),
  truth: ({ a, b }) => [CB_PAN[0] + a, CB_PAN[1] + b],
  tolerance: 0.2,
  reveal: ({ e1, e2, a, b }) => { const A = addP(CB_O, mulP(e1, a)); return [seg(CB_O, A, 'truth', 3), arr(A, addP(A, mulP(e2, b)), 'truth', undefined, 3), truthPoint([CB_PAN[0] + a, CB_PAN[1] + b], `(${n(a)}, ${n(b)})`)]; },
  hints: ({ e1, e2, a, b }) => {
    const A = addP(CB_O, mulP(e1, a));
    return [
      [box(addP(CB_O, mulP(addP(e1, e2), 0.5)), 1.9, 1.7)],
      [note([-2.6, -3.3], 'steps of ∂_u, ∂_v', 14)],
      [rect(CB_PAN[0], CB_PAN[1], CB_PAN[0] + 3 * Math.sign(a), CB_PAN[1] + 3 * Math.sign(b), 'hint', 2, { fill: true, opacity: 0.15 })],
      [arr(CB_O, A, 'hint', `${n(a)}·∂_u`, 3), seg(A, addP(CB_O, addP(mulP(e1, a), mulP(e2, b))), 'hint', 1.5, true)],
    ];
  },
  misconceptions: [
    { test: (q, { e1, e2, a, b }) => { const X = addP(mulP(e1, a), mulP(e2, b)); return dst(q, addP(CB_PAN, X)) < 0.6 && dst(X, [a, b]) > 0.6; }, hint: () => [note([5.6, -3.45], 'count chart steps, not x, y', 13)] },
    { test: (q, { a, b }) => dst(q, [CB_PAN[0] + b, CB_PAN[1] + a]) < 0.2, hint: () => [note([5.6, -3.45], 'first number goes along ∂_u', 13)] },
  ],
}));

// ═════════════════════════ lie.curve-velocity ═════════════════════════
type CV = { la: number; lo: number; a: number; b: number };
const CV_CAM: Cam = { az: 0, el: 25 * DEG, R: 3.1, c: [0, -0.3] };
const cvAt = (c: CV, t: number): V3 => sph(c.la * DEG + c.a * t, c.lo * DEG + c.b * t);
const cvVel = (c: CV): V2 => prjV(CV_CAM, add3(mul3(eNorth(c.la * DEG, c.lo * DEG), c.a), mul3(eEast(c.la * DEG, c.lo * DEG), c.b * Math.cos(c.la * DEG))));
P.push(defineProbe<CV, V2>({
  id: 'lie.curve-velocity/draw-velocity', concept: 'lie.curve-velocity', pattern: 'place-vector', prompt: 'Draw the velocity ċ(0).', difficulty: 2,
  generate: (r) => {
    let c: CV = { la: 20, lo: 0, a: 0.3, b: 0.45 };
    for (let t = 0; t < 40; t++) {
      c = { la: r.pick([-10, 0, 10, 20, 30, 40]), lo: r.pick([-30, -15, 0, 15, 30]), a: r.pick([-0.45, -0.3, 0, 0.3, 0.45]), b: r.pick([-0.45, -0.3, 0, 0.3, 0.45]) };
      if ((c.a !== 0 || c.b !== 0) && [-1.5, 0, 1.5].every((s) => facing(CV_CAM, cvAt(c, s)) > 0.25) && lenP(cvVel(c)) > 0.7 && dirErr(cvVel(c), [-1, -1]) > 40 * DEG) break;
    }
    return c;
  },
  scene: (c) => scene2([-5.5, -4.1, 5.5, 4.2], ...globe(CV_CAM, 30), ...sCurve(CV_CAM, (s) => cvAt(c, -1.6 + 3.2 * s), 60, 'accent', 2.5),
    ...[-1, -0.5, 0.5, 1].map((t) => pt(prj(CV_CAM, cvAt(c, t)), 'accent', 4)), txt(addP(prj(CV_CAM, cvAt(c, 1)), [0.45, 0.3]), 't = 1', 13, 'accent'),
    txt(addP(prj(CV_CAM, cvAt(c, -1)), [-0.5, 0.3]), 't = −1', 13, 'accent'), pt(prj(CV_CAM, cvAt(c, 0)), 'given', 8, 'c(0)'), txt([-3.9, 3.7], 'dots every ½ s', 14, 'fixed')),
  widget: (c) => { const p = prj(CV_CAM, cvAt(c, 0)); return { k: 'vector', from: p, start: addP(p, [-1, -1]), snap: 0.05 }; },
  truth: (c) => clP(addP(prj(CV_CAM, cvAt(c, 0)), cvVel(c))),
  tolerance: 0.3,
  reveal: (c) => { const p = prj(CV_CAM, cvAt(c, 0)); return [truthArrow(p, addP(p, cvVel(c)), 'ċ(0)')]; },
  hints: (c) => {
    const p = prj(CV_CAM, cvAt(c, 0)), h = prj(CV_CAM, cvAt(c, 0.5)), v = cvVel(c);
    return [
      [ring(p, 0.4)],
      [nudge(p, addP(p, mulP(unitP(v), 0.8)), 'time runs')],
      [seg(addP(p, mulP(unitP(v), -2)), addP(p, mulP(unitP(v), 2.5)), 'hint', 2, true)],
      // the chord from c(−½) to c(½) covers 1 s; slid to start beside p it shows the length per second
      (() => { const ch = subP(h, prj(CV_CAM, cvAt(c, -0.5))), off = mulP(perpP(unitP(v)), -0.45); return [seg(prj(CV_CAM, cvAt(c, -0.5)), h, 'hint', 1.5, true), arr(addP(p, off), addP(addP(p, off), ch), 'hint', undefined, 3), note(addP(addP(p, mulP(off, 2)), mulP(ch, 0.5)), '1 s', 14)]; })(),
    ];
  },
  misconceptions: [
    { test: (tip, c) => { const p = prj(CV_CAM, cvAt(c, 0)); return dirErr(subP(tip, p), mulP(cvVel(c), -1)) < 25 * DEG; }, hint: () => [note([0, -3.8], 'point toward t = 1', 15)] },
    { test: (tip, c) => { const p = prj(CV_CAM, cvAt(c, 0)); const L = lenP(subP(tip, p)) / lenP(cvVel(c)); return dirErr(subP(tip, p), cvVel(c)) < 15 * DEG && (L < 0.7 || L > 1.4); }, hint: () => [note([0, -3.8], 'length = distance per second', 14)] },
  ],
}));

// Two curves through p: same tangent vector?
type Rel = 'same' | 'speed' | 'opposite' | 'turned';
type TwoC = { v1: V2; w1: V2; v2: V2; w2: V2; rel: Rel; opts: Rel[] };
const relCard = (rel: Rel): Scene2 => {
  const v: V2 = [1.3, 0.5];
  const els: El2[] = rel === 'same' ? [arr([0, 0], v, 'accent', undefined, 5), arr([0, 0], v, 'given', undefined, 2)]
    : rel === 'speed' ? [arr([0, 0], mulP(v, 1.3), 'given', undefined, 2), arr([0, 0], mulP(v, 0.6), 'accent', undefined, 4)]
    : rel === 'opposite' ? [arr([0, 0], v, 'accent', undefined, 3), arr([0, 0], mulP(v, -1), 'given', undefined, 3)]
    : [arr([0, 0], v, 'accent', undefined, 3), arr([0, 0], rotP(v, 1), 'given', undefined, 3)];
  return scene2([-1.9, -1.6, 1.9, 1.5], pt([0, 0], 'given', 5), ...els, txt([0, -1.3], { same: 'same vector', speed: 'other speed', opposite: 'opposite', turned: 'other direction' }[rel], 15));
};
P.push(defineProbe<TwoC, number>({
  id: 'lie.curve-velocity/same-tangent', concept: 'lie.curve-velocity', pattern: 'pick-picture', prompt: 'How do the two velocities at p compare?', difficulty: 2,
  generate: (r) => {
    const rel = r.pick(['same', 'same', 'speed', 'opposite', 'turned'] as const), al = r.uniform(-0.6, 0.6) + r.pick([0, PI / 2]), v1 = mulP(u2(al), 2.2);
    const v2 = rel === 'same' ? v1 : rel === 'speed' ? mulP(v1, r.pick([1.6, 0.5])) : rel === 'opposite' ? mulP(v1, -1) : rotP(v1, r.sign() * 0.9);
    const k1 = r.pick([1.0, 1.4]), w1 = mulP(perpP(unitP(v1)), k1), w2 = mulP(perpP(unitP(v1)), -r.pick([1.0, 1.5]));
    return { v1: clP(v1), w1: clP(w1), v2: clP(v2), w2: clP(w2), rel, opts: r.shuffle(['same', 'speed', 'opposite', 'turned'] as Rel[]) };
  },
  scene: ({ v1, w1, v2, w2 }) => {
    const c1 = (t: number): V2 => addP(mulP(v1, t), mulP(w1, t * t)), c2 = (t: number): V2 => addP(mulP(v2, t), mulP(w2, t * t));
    const lim = (v: V2) => Math.min(1, 2.6 / lenP(v));
    return scene2([-3.4, -3.6, 3.4, 3.6], grid(), { k: 'param', f: c1, from: -lim(v1), to: lim(v1), role: 'accent', width: 2.5 }, { k: 'param', f: c2, from: -lim(v2), to: lim(v2), role: 'given', width: 2.5 },
      ...[-0.5, -0.25, 0.25, 0.5].flatMap((t) => [pt(c1(t), 'accent', 4), pt(c2(t), 'given', 4)]),
      // which way time runs: an arrowhead at the late end of each curve and the t = ¼ dot named
      arr(c1(0.86 * lim(v1)), c1(lim(v1)), 'accent', undefined, 2.5), arr(c2(0.86 * lim(v2)), c2(lim(v2)), 'given', undefined, 2.5),
      txt(addP(c1(0.25), mulP(unitP(w1), 0.5)), 't = ¼', 13, 'accent'), txt(addP(c2(0.25), mulP(unitP(w2), 0.5)), 't = ¼', 13),
      txt(addP(c1(lim(v1)), [0.3, 0.3]), 'c₁', 16, 'accent'), txt(addP(c2(lim(v2)), [0.3, 0.3]), 'c₂', 16), pt([0, 0], 'given', 7, 'p'), txt([-2.3, 3.3], 'dots every ¼ s', 13, 'fixed'));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(relCard) }),
  truth: ({ rel, opts }) => opts.indexOf(rel),
  reveal: ({ v1, v2 }) => [truthArrow([0, 0], v1, 'ċ₁'), truthArrow([0, 0], v2, 'ċ₂')],
  hints: ({ v1, w1, v2, w2 }) => [
    [ring([0, 0], 0.4)],
    [ring(addP(mulP(v1, 0.25), mulP(w1, 1 / 16)), 0.2), ring(addP(mulP(v2, 0.25), mulP(w2, 1 / 16)), 0.2),
      nudge([0, 0], addP(mulP(v1, 0.25), mulP(w1, 1 / 16))), nudge([0, 0], addP(mulP(v2, 0.25), mulP(w2, 1 / 16))), note([2.4, -3.25], 'first ¼ s', 14)],
    [seg(mulP(unitP(v1), -3), mulP(unitP(v1), 3), 'hint', 1.5, true), seg(mulP(unitP(v2), -3), mulP(unitP(v2), 3), 'hint', 1.5, true)],
    [arr([0, 0], v1, 'hint', 'ċ₁', 3)],
  ],
  misconceptions: [
    { test: (p, { opts, rel }) => opts[p] === 'same' && rel !== 'same', hint: ({ rel }) => [note([0, -3.25], rel === 'opposite' ? 'follow the arrowheads' : 'compare the dot spacing', 14)] },
    { test: (p, { opts, rel }) => opts[p] !== 'same' && rel === 'same', hint: () => [note([0, -3.25], 'only the bend differs', 14)] },
  ],
}));

// The velocity as a derivation: d/dt f(c(t)) at t = 0, read from level lines of f = a·x + b·y crossed by the curve.
// The bend w changes from instance to instance but never the answer: only ċ(0) matters.
type RA = { a: number; b: number; v: V2; w: V2 };
const RA_BOX: Box4 = [-4.2, -3.4, 4.2, 3.4];
const raC = ({ v, w }: RA, t: number): V2 => addP(mulP(v, t), mulP(w, t * t));
const raF = ({ a, b }: RA, p: V2) => a * p[0] + b * p[1];
P.push(defineProbe<RA, number>({
  id: 'lie.curve-velocity/rate-along', concept: 'lie.curve-velocity', pattern: 'set-value', prompt: 'How fast does f change along the curve?', difficulty: 3,
  generate: (r) => {
    let o: RA = { a: 1, b: 1, v: [1, 0.5], w: [0, 1] };
    for (let t = 0; t < 80; t++) {
      const a = r.pick([-2, -1, 1, 2]), b = r.pick([-2, -1, 0, 1, 2]), v: V2 = [r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), r.pick([-1.5, -1, -0.5, 0, 0.5, 1, 1.5])];
      const w = mulP(perpP(unitP(v)), r.pick([-1.2, -0.8, 0.8, 1.2])), rate = a * v[0] + b * v[1];
      o = { a, b, v, w };
      if (rate !== 0 && Math.abs(rate) <= 5 && lenP(v) >= 0.9 && [-1, 1].every((s) => { const q = raC(o, s); return Math.abs(q[0]) < 3.6 && Math.abs(q[1]) < 2.8; })) break;
    }
    return o;
  },
  scene: (o) => {
    // only lines whose label lands inside the box
    const m2 = o.a * o.a + o.b * o.b, lab = (k: number) => addP([(k * o.a) / m2, (k * o.b) / m2], mulP(unitP(perpP([o.a, o.b])), 2.6));
    const ks = range(-6, 6).filter((k) => clipLine(o.a, o.b, k, RA_BOX) && Math.abs(lab(k)[0]) < 3.9 && Math.abs(lab(k)[1]) < 3.15);
    return scene2(RA_BOX, rect(RA_BOX[0], RA_BOX[1], RA_BOX[2], RA_BOX[3], 'fixed', 1), ...levelLines(o.a, o.b, ks, RA_BOX, 'fixed', true, 12),
      { k: 'param', f: (t) => raC(o, t), from: -1, to: 1, role: 'accent', width: 2.5 }, arr(raC(o, 0.9), raC(o, 1), 'accent', undefined, 2.5),
      ...[-0.75, -0.5, -0.25, 0.25, 0.5, 0.75].map((t) => pt(raC(o, t), 'accent', 4)), pt([0, 0], 'given', 7, 'p'),
      txt([-2.9, 3.0], `f = ${o.a === 1 ? '' : o.a === -1 ? '−' : n(o.a)}x${o.b === 0 ? '' : (o.b > 0 ? ' + ' : ' − ') + (Math.abs(o.b) === 1 ? '' : n(Math.abs(o.b))) + 'y'}`, 17),
      txt([2.6, 3.0], 'dots every ¼ s', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: 0, display: 'slider' }),
  truth: (o) => raF(o, o.v),
  reveal: (o) => { const pv = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
    return [truthArrow([0, 0], o.v, 'ċ(0)'), truthText([2.4, -3.0], `${n(o.a)}·${pv(o.v[0])} + ${pv(o.b)}·${pv(o.v[1])} = ${n(raF(o, o.v))}`, 15)]; },
  hints: (o) => {
    const q = raC(o, 0.25), tip = o.v, s = clipLine(o.a, o.b, raF(o, tip), RA_BOX);
    return [
      [ring([0, 0], 0.4), note([0.9, -0.45], 'f(p) = 0', 13)],
      [arr([0, 0], o.v, 'hint', 'ċ(0)', 3)],
      [ring(q, 0.25), note([-2.6, -3.0], `f(c(¼)) ≈ ${n(cl(Math.round(raF(o, q) * 100) / 100))}`, 14)],
      s ? [seg(s[0], s[1], 'hint', 2, true)] : [mark(tip)],
    ];
  },
  misconceptions: [
    { test: (v, o) => v === -raF(o, o.v), hint: () => [note([0, -3.0], 'f grows the other way', 14)] },
    { test: (v, o) => Math.abs(v - raF(o, raC(o, 0.25))) <= 0.26 && Math.abs(v - raF(o, o.v)) > 0.3, hint: () => [note([0, -3.0], 'that is per ¼ s', 14)] },
  ],
}));

// ═════════════════════════ lie.tangent-map ═════════════════════════
// F squashes the sphere straight down onto the plane (drop z). Where does the tangent arrow go?
type Sq = { la: number; lo: number; al: number; be: number };
const SQ_CAM: Cam = { az: -90 * DEG, el: 30 * DEG, R: 2.3, c: [-4.3, -0.2] };
const SQ_C: V2 = [3.6, -0.2], SQ_L = 0.6;
const sqX = ({ la, lo, al, be }: Sq): V3 => mul3(add3(mul3(eNorth(la * DEG, lo * DEG), al), mul3(eEast(la * DEG, lo * DEG), be)), SQ_L);
const sqF = (q: V3): V2 => [cl(SQ_C[0] + SQ_CAM.R * q[0]), cl(SQ_C[1] + SQ_CAM.R * q[1])];
P.push(defineProbe<Sq, V2>({
  id: 'lie.tangent-map/squash', concept: 'lie.tangent-map', pattern: 'place-vector', prompt: 'Draw where F_{*} sends the arrow.', difficulty: 3,
  generate: (r) => {
    let o: Sq = { la: 45, lo: -90, al: 1, be: 0 };
    for (let t = 0; t < 40; t++) {
      const [al, be] = r.pick([[1, 0], [-1, 0], [0, 1], [0, -1], [0.7, 0.7], [-0.7, 0.7], [0.7, -0.7]] as [number, number][]);
      o = { la: r.pick([20, 30, 45, 60]), lo: r.pick([-120, -105, -90, -75, -60]), al, be };
      if (facing(SQ_CAM, sph(o.la * DEG, o.lo * DEG)) > 0.35) break;
    }
    return o;
  },
  scene: (q) => {
    const p3 = sph(q.la * DEG, q.lo * DEG), p = prj(SQ_CAM, p3), X = sqX(q);
    return scene2([-7, -3.1, 6.4, 3.2], ...globe(SQ_CAM, 30), arr(p, addP(p, prjV(SQ_CAM, X)), 'accent', 'X', 3), pt(p, 'given', 7, 'p'),
      circ(SQ_C, SQ_CAM.R, 'given', { width: 2 }), ...[30, 60].map((la) => circ(SQ_C, SQ_CAM.R * Math.cos(la * DEG), 'fixed', { width: 1 })),
      ...range(0, 150, 30).map((lo) => seg(addP(SQ_C, mulP(u2(lo * DEG), -SQ_CAM.R)), addP(SQ_C, mulP(u2(lo * DEG), SQ_CAM.R)), 'fixed', 1)),
      pt(sqF(p3), 'given', 7, 'F(p)'), arr([-1.4, 0.2], [0.6, 0.2], 'given', 'F', 2.5), txt([-4.3, 2.85], 'sphere', 16), txt([3.6, 2.85], 'plane, from above', 16), txt([-0.4, -0.5], 'drop z', 14, 'fixed'));
  },
  widget: (q) => { const f = sqF(sph(q.la * DEG, q.lo * DEG)); return { k: 'vector', from: f, start: addP(f, [-1, -1]), snap: 0.05 }; },
  truth: (q) => { const X = sqX(q); return clP(addP(sqF(sph(q.la * DEG, q.lo * DEG)), [SQ_CAM.R * X[0], SQ_CAM.R * X[1]])); },
  tolerance: 0.25,
  reveal: (q) => { const f = sqF(sph(q.la * DEG, q.lo * DEG)), X = sqX(q); return [truthArrow(f, addP(f, [SQ_CAM.R * X[0], SQ_CAM.R * X[1]]), 'F_{*}X')]; },
  hints: (q) => {
    const f = sqF(sph(q.la * DEG, q.lo * DEG)), X = mul3(sqX(q), SQ_CAM.R), lo = q.lo * DEG;
    return [
      [ring(f, 0.4)],
      [note([-0.4, -1.2], 'height vanishes', 14)],
      [circ(SQ_C, SQ_CAM.R * Math.cos(q.la * DEG), 'hint', { width: 2 }), seg(SQ_C, addP(SQ_C, mulP(u2(lo), SQ_CAM.R)), 'hint', 2)],
      // Split X into its east part (kept at full length by the drop) and its north part (tips toward the centre, shrunk by sin(lat)).
      (() => {
        const p = prj(SQ_CAM, sph(q.la * DEG, q.lo * DEG)), E = mul3(eEast(q.la * DEG, lo), q.be * SQ_L), N = mul3(eNorth(q.la * DEG, lo), q.al * SQ_L);
        const both = q.al !== 0 && q.be !== 0, img = (v: V3): V2 => [SQ_CAM.R * v[0], SQ_CAM.R * v[1]];
        const els: El2[] = [];
        if (q.be !== 0) els.push(arr(p, addP(p, prjV(SQ_CAM, E)), 'hint', 'east', 2.5), ...(both ? [arr(f, addP(f, img(E)), 'hint', 'east kept', 2.5)] : [note([3.6, -2.85], 'east part: kept', 14)]));
        if (q.al !== 0) els.push(arr(p, addP(p, prjV(SQ_CAM, N)), 'hint', 'north', 2.5),
          ...(both ? [arr(f, addP(f, img(N)), 'hint', 'north shrunk', 2.5)] : [{ ...arr(f, addP(f, mulP(unitP(img(N)), SQ_CAM.R * SQ_L)), 'hint', 'before shrink', 2), dash: true } as El2, note([3.6, -2.85], 'north × sin(lat)', 14)]));
        return els;
      })(),
    ];
  },
  misconceptions: [
    { test: (tip, q) => { const f = sqF(sph(q.la * DEG, q.lo * DEG)), s2 = addP(f, prjV(SQ_CAM, sqX(q))); const X = sqX(q); return dst(tip, s2) < 0.3 && dst(s2, addP(f, [SQ_CAM.R * X[0], SQ_CAM.R * X[1]])) > 0.4; }, hint: () => [note([0, -2.85], 'view it from above', 15)] },
  ],
}));

// Given the Jacobian at p, push the tangent arrow forward.
type JQ = { J: J2; v: V2 };
const JL: V2 = [-4.5, 0], JR: V2 = [5, 0];
const panelGrid = (c: V2, h: number, w = h): El2[] => [
  ...range(-w, w).map((k) => seg([c[0] + k, c[1] - h], [c[0] + k, c[1] + h], 'fixed', k === 0 ? 1.4 : 0.7)),
  ...range(-h, h).map((k) => seg([c[0] - w, c[1] + k], [c[0] + w, c[1] + k], 'fixed', k === 0 ? 1.4 : 0.7)),
];
P.push(defineProbe<JQ, V2>({
  id: 'lie.tangent-map/jacobian', concept: 'lie.tangent-map', pattern: 'place-vector', prompt: 'Drag the image F_{*}v of the arrow.', difficulty: 2,
  generate: (r) => {
    let o: JQ = { J: [[1, 1], [0, 1]], v: [1, 1] };
    for (let t = 0; t < 60; t++) {
      const e = () => r.pick([-1, 0, 1, 1, 2]);
      const J: J2 = [[e(), e()], [e(), e()]], v = r.pick([[1, 1], [-1, 1], [1, -1], [2, 1], [1, 2], [-1, 2]] as V2[]), w = mv(J, v);   // no basis arrows: F_{*}e₁, F_{*}e₂ (H2, H3) would be the answer
      o = { J, v };
      if (det2(J) !== 0 && Math.abs(w[0]) <= 3 && Math.abs(w[1]) <= 3.5 && dst(w, v) > 0.5 && dst(mv(mT(J), v), w) > 0.5 && dst(w, [-1, -1]) > 0.6) break;
    }
    return o;
  },
  scene: ({ J, v }) => scene2([-8.6, -4.3, 8.6, 4.6], ...panelGrid(JL, 3), ...panelGrid(JR, 3.5, 3.5), pt(JL, 'given', 7, 'p'), arr(JL, addP(JL, v), 'accent', 'v', 3),
    pt(JR, 'given', 7, 'F(p)'), txt([0, 2.6], 'F_{*} = J =', 16), matC([0, 1.3], J, [-8.6, -4.3, 8.6, 4.6]), arr([-0.9, -2.4], [0.9, -2.4], 'given', 'F', 2.5),
    txt([-4.5, 3.45], 'M', 18), txt([5, 4.25], 'N', 18)),
  widget: () => ({ k: 'vector', from: JR, start: addP(JR, [-1, -1]), snap: 0.5 }),
  truth: ({ J, v }) => addP(JR, mv(J, v)),
  tolerance: 0.2,
  reveal: ({ J, v }) => [truthArrow(JR, addP(JR, mv(J, v)), 'F_{*}v')],
  hints: ({ J, v }) => {
    const c1: V2 = [J[0][0], J[1][0]], c2: V2 = [J[0][1], J[1][1]];
    return [
      [box([0, 1.3], 2.2, 1.6)],
      [arr(JR, addP(JR, c1), 'hint', 'F_{*}e₁', 2.5)],
      [arr(JR, addP(JR, c2), 'hint', 'F_{*}e₂', 2.5)],
      v[0] !== 0 ? [arr(JR, addP(JR, mulP(c1, v[0])), 'hint', `${n(v[0])}·F_{*}e₁`, 3)] : [arr(JR, addP(JR, mulP(c2, v[1])), 'hint', `${n(v[1])}·F_{*}e₂`, 3)],
    ];
  },
  misconceptions: [
    { test: (tip, { J, v }) => dst(tip, addP(JR, mv(mT(J), v))) < 0.2, hint: () => [note([0, -3.2], 'columns are F_{*}e₁, F_{*}e₂', 14)] },
    { test: (tip, { v }) => dst(tip, addP(JR, v)) < 0.2, hint: () => [note([0, -3.2], 'F_{*} changes the arrow', 15)] },
  ],
}));

// A tangent vector acts on functions: (F_{*}X)f = X(f∘F). Push X through F, then read f's rate along F_{*}X
// from f's level lines on N (f is linear here, with f = 0 at F(p)).
type RT = { J: J2; X: V2; c: V2 };
const rtW = ({ J, X }: RT) => mv(J, X);
const rtV = (o: RT) => cl(dotP(o.c, rtW(o)));
const RT_R = 2.9;
const coefTxt = (a: number, v: string) => (a === 1 ? v : a === -1 ? `−${v}` : `${n(a)}${v}`);
const linTxt = ([a, b]: V2) => `f = ${[a ? coefTxt(a, 'x') : '', b ? coefTxt(Math.abs(b), 'y') : ''].filter(Boolean).join(b < 0 ? ' − ' : ' + ').replace(/^ \+ /, '')}`.replace('= −', '= −');
/** Level lines of the linear f = c·(q − o) inside a disk, each labelled with its value. */
const rtLevels = (o: V2, c: V2, R: number, role: Role, labels = true, only?: number[]): El2[] => {
  const m = lenP(c), nh = mulP(c, 1 / m), t = perpP(nh), ks = (only ?? range(-8, 8)).filter((k) => Math.abs(k / m) < R - 0.15);
  return [...chords(o, c[0], c[1], R, role, ks, 1.2),
    ...(labels ? ks.map((k) => { const d = k / m, h = Math.sqrt(R * R - d * d); return txt(addP(addP(o, mulP(nh, d)), mulP(t, h + 0.25)), n(k), 11, role === 'fixed' ? 'given' : role); }) : [])];
};
P.push(defineProbe<RT, number>({
  id: 'lie.tangent-map/rate-through', concept: 'lie.tangent-map', pattern: 'set-value', prompt: 'How fast does f∘F change along X?', difficulty: 3,
  generate: (r) => {
    let o: RT = { J: [[1, 1], [0, 1]], X: [1, 1], c: [1, 0.5] };
    for (let t = 0; t < 120; t++) {
      const e = () => r.pick([-1, 0, 1, 1, 2]);
      o = { J: [[e(), e()], [e(), e()]], X: r.pick([[1, 1], [-1, 1], [1, -1], [2, 1], [1, 2], [-1, 2]] as V2[]), c: [r.pick([-1, -0.5, 0.5, 1, 1.5]), r.pick([-1, -0.5, 0, 0.5, 1])] };
      const w = rtW(o), v = rtV(o);
      if (det2(o.J) !== 0 && lenP(w) <= RT_R - 0.5 && lenP(w) >= 1 && lenP(o.c) >= 0.5 && v !== 0 && Math.abs(v) <= 6
        && Math.abs(v - dotP(o.c, o.X)) >= 1 && Math.abs(v - dotP(o.c, mv(mT(o.J), o.X))) >= 0.5) break;
    }
    return o;
  },
  scene: (o) => scene2([-8.6, -4.3, 8.6, 4.6], ...panelGrid(JL, 3), ...rtLevels(JR, o.c, RT_R, 'fixed'), circ(JR, RT_R, 'fixed', { width: 1 }),
    pt(JL, 'given', 7, 'p'), arr(JL, addP(JL, o.X), 'accent', 'X', 3), pt(JR, 'given', 7, 'F(p)'),
    txt([0, 2.6], 'F_{*} = J =', 16), matC([0, 1.3], o.J, [-8.6, -4.3, 8.6, 4.6]), arr([-0.9, -2.4], [0.9, -2.4], 'given', 'F', 2.5),
    txt([-4.5, 3.45], 'M', 18), txt([3.2, 3.9], 'N', 18), txt([5.6, 3.9], linTxt(o.c), 16), txt([5, -3.65], 'level lines of f', 12, 'fixed')),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: 0, display: 'slider' }),
  truth: (o) => rtV(o),
  // Both readings agree: F_{*}X crosses f's lines on N exactly as X crosses the lines of f∘F on M.
  reveal: (o) => { const w = rtW(o), cM = mv(mT(o.J), o.c);
    return [truthArrow(JR, addP(JR, w), 'F_{*}X'), { ...ring(addP(JR, w), 0.25), role: 'truth' },
      ...(lenP(cM) > 1e-9 ? rtLevels(JL, cM, 2.6, 'truth', true, range(Math.min(0, rtV(o)) - 1, Math.max(0, rtV(o)) + 1)) : []), truthText([-4.5, -3.65], 'lines of f∘F', 13), truthText([0, -3.4], `rate = ${n(rtV(o))}`, 18)]; },
  hints: (o) => {
    const c1: V2 = [o.J[0][0], o.J[1][0]];
    return [
      [ring(addP(JL, o.X), 0.35), box([0, 1.3], 2.2, 1.6)],
      [note([0, -1.2], 'push X first', 15)],
      [arr(JR, addP(JR, mulP(c1, o.X[0])), 'hint', `${n(o.X[0])}·F_{*}e₁`, 2.5)],
      [arr(JR, addP(JR, rtW(o)), 'hint', 'F_{*}X', 3), note([0, -3.4], 'count lines crossed', 14)],
    ];
  },
  misconceptions: [
    { test: (v, o) => Math.abs(v - dotP(o.c, o.X)) < 0.26, hint: () => [note([0, -2.9], 'push X through F first', 14)] },
    { test: (v, o) => Math.abs(v + rtV(o)) < 0.26, hint: () => [note([0, -2.9], 'f grows the other way', 14)] },
  ],
}));

// ═════════════════════════ lie.tangent-map-chain ═════════════════════════
const MATS: { J: J2; name: string }[] = [
  { J: [[0, -1], [1, 0]], name: 'turn 90°' }, { J: [[2, 0], [0, 1]], name: 'double x' }, { J: [[1, 1], [0, 1]], name: 'shear' },
  { J: [[1, 0], [0, -1]], name: 'flip y' }, { J: [[0, 1], [1, 0]], name: 'swap' }, { J: [[1, 0], [0, 2]], name: 'double y' },
];
type Chain = { g: number; f: number; v: V2 };
const CH = [-7, 0, 7].map((x): V2 => [x, -0.3]);
P.push(defineProbe<Chain, V2>({
  id: 'lie.tangent-map-chain/two-steps', concept: 'lie.tangent-map-chain', pattern: 'place-vector', prompt: 'Push v through G, then F.', difficulty: 3,
  generate: (r) => {
    let o: Chain = { g: 0, f: 1, v: [1, 0] };
    for (let t = 0; t < 60; t++) {
      const [g, f] = distinctPair(r, MATS.length), v = r.pick([[1, 0], [0, 1], [1, 1], [-1, 1], [1, -1]] as V2[]);
      const w = mv(MATS[g]!.J, v), u = mv(MATS[f]!.J, w), bad = mv(MATS[g]!.J, mv(MATS[f]!.J, v));
      o = { g, f, v };
      if (lenP(w) <= 2.4 && Math.abs(u[0]) <= 2.4 && Math.abs(u[1]) <= 2.4 && dst(u, bad) > 0.6 && dst(u, [-1, -1]) > 0.6) break;
    }
    return o;
  },
  scene: ({ g, f, v }) => scene2([-10, -3.3, 10, 4.3], ...CH.flatMap((c) => panelGrid(c, 2.5)), ...CH.map((c, k) => pt(c, 'given', 6, ['p', 'G(p)', 'F(G(p))'][k])),
    arr(CH[0]!, addP(CH[0]!, v), 'accent', 'v', 3), txt([-3.5, 3.9], 'G_{*}', 16), matC([-3.5, 2.7], MATS[g]!.J, [-10, -3.3, 10, 4.3]), arr([-4.2, 1.3], [-2.8, 1.3], 'given', undefined, 2),
    txt([3.5, 3.9], 'F_{*}', 16), matC([3.5, 2.7], MATS[f]!.J, [-10, -3.3, 10, 4.3]), arr([2.8, 1.3], [4.2, 1.3], 'given', undefined, 2)),
  widget: () => ({ k: 'vector', from: CH[2]!, start: addP(CH[2]!, [-1, -1]), snap: 0.5 }),
  truth: ({ g, f, v }) => addP(CH[2]!, mv(MATS[f]!.J, mv(MATS[g]!.J, v))),
  tolerance: 0.2,
  reveal: ({ g, f, v }) => { const w = mv(MATS[g]!.J, v); return [arr(CH[1]!, addP(CH[1]!, w), 'truth', 'G_{*}v', 2.5), truthArrow(CH[2]!, addP(CH[2]!, mv(MATS[f]!.J, w)), '(F∘G)_{*}v')]; },
  hints: ({ g, f, v }) => {
    const u = mv(MATS[f]!.J, mv(MATS[g]!.J, v));
    return [
      [box([-3.5, 2.7], 2.0, 1.4), note([-3.5, 1.75], 'first', 14)],
      [nudge([-5.4, -3.05], [-1.6, -3.05], 'G_{*} then F_{*}')],
      [rect(CH[2]![0], CH[2]![1], CH[2]![0] + 2.5 * (Math.sign(u[0]) || 1), CH[2]![1] + 2.5 * (Math.sign(u[1]) || 1), 'hint', 2, { fill: true, opacity: 0.15 })],
      [arr(CH[1]!, addP(CH[1]!, mv(MATS[g]!.J, v)), 'hint', 'G_{*}v', 3)],
    ];
  },
  misconceptions: [
    { test: (tip, { g, f, v }) => dst(tip, addP(CH[2]!, mv(MATS[g]!.J, mv(MATS[f]!.J, v)))) < 0.2, hint: () => [note([0, -3.0], 'G acts first', 15)] },
  ],
}));
function distinctPair(r: Rng, m: number): [number, number] { const a = r.int(0, m - 1); let b = r.int(0, m - 2); if (b >= a) b++; return [a, b]; }

// F_{*} is known; which arrow at p does it send onto the shown one?
type InvQ = { k: number; v: V2 };
const INV: { J: J2; name: string }[] = [
  { J: [[2, 0], [0, 1]], name: 'F doubles x' }, { J: [[1, 0], [0, 2]], name: 'F doubles y' }, { J: [[0.5, 0], [0, 1]], name: 'F halves x' },
  { J: [[0, -1], [1, 0]], name: 'F turns 90°' }, { J: [[1, 1], [0, 1]], name: 'F shears' },
];
P.push(defineProbe<InvQ, V2>({
  id: 'lie.tangent-map-chain/inverse', concept: 'lie.tangent-map-chain', pattern: 'place-vector', prompt: 'Which arrow does F_{*} send onto w?', difficulty: 3,
  generate: (r) => {
    let o: InvQ = { k: 0, v: [1, 1] };
    for (let t = 0; t < 60; t++) {
      const k = r.int(0, INV.length - 1), v = r.pick([[1, 1], [1, -1], [-1, 1], [1, 0.5], [0.5, 1], [-1, -0.5], [1.5, 0.5], [-0.5, 1.5]] as V2[]), w = mv(INV[k]!.J, v);
      o = { k, v };
      if (Math.abs(w[0]) <= 3 && Math.abs(w[1]) <= 3 && dst(v, [1, -1]) > 0.6 && dst(mv(INV[k]!.J, w), v) > 0.6) break;
    }
    return o;
  },
  scene: ({ k, v }) => {
    const J = INV[k]!.J, w = mv(J, v), sq: V2[] = [[0, 0], [1, 0], [1, 1], [0, 1]];
    return scene2([-8.6, -4.3, 8.6, 4.5], ...panelGrid(JL, 3), ...panelGrid(JR, 3.5, 3.5), pt(JL, 'given', 7, 'p'), pt(JR, 'given', 7, 'F(p)'),
      poly(sq.map((q) => addP(JL, q)), 'fixed', 2, { closed: true, dash: true }), poly(sq.map((q) => addP(JR, mv(J, q))), 'fixed', 2, { closed: true, dash: true }),
      arr(JR, addP(JR, w), 'accent', 'w', 3), txt([0, 2.2], INV[k]!.name, 18), arr([-0.9, 1.2], [0.9, 1.2], 'given', 'F_{*}', 2.5),
      txt([-4.5, 3.45], 'M', 18), txt([4.5, 4.25], 'N', 18));
  },
  widget: () => ({ k: 'vector', from: JL, start: addP(JL, [1, -1]), snap: 0.5 }),
  truth: ({ v }) => addP(JL, v),
  tolerance: 0.2,
  reveal: ({ v }) => [truthArrow(JL, addP(JL, v), '(F⁻¹)_{*}w')],
  hints: ({ k, v }) => {
    const Ji = inv2(INV[k]!.J), w = mv(INV[k]!.J, v);
    return [
      [ring(addP(JR, w), 0.4)],
      [note([0, -1.0], 'undo F_{*}', 16)],
      [rect(JL[0], JL[1], JL[0] + 3 * (Math.sign(v[0]) || 1), JL[1] + 3 * (Math.sign(v[1]) || 1), 'hint', 2, { fill: true, opacity: 0.15 })],
      [arr(JL, addP(JL, [Ji[0][0] * w[0], Ji[1][0] * w[0]]), 'hint', 'x-part back', 3)],
    ];
  },
  misconceptions: [
    { test: (tip, { k, v }) => dst(tip, addP(JL, mv(INV[k]!.J, mv(INV[k]!.J, v)))) < 0.2, hint: () => [note([0, -3.3], 'undo F_{*}, do not repeat it', 14)] },
    { test: (tip, { k, v }) => dst(tip, addP(JL, mv(INV[k]!.J, v))) < 0.2, hint: () => [note([0, -3.3], 'F_{*} changes arrows: go back', 14)] },
  ],
}));

// ═════════════════════════ lie.tangent-bundle ═════════════════════════
// The tangent arrows of a circle, stacked by speed, form a cylinder.
type TB = { th: number; s: number };
const CYL = { c: [2.8, -0.2] as V2, rx: 2.2, ry: 0.55, H: 1.35 };
const cylP = (thDeg: number, s: number): V2 => [cl(CYL.c[0] + CYL.rx * Math.cos(thDeg * DEG)), cl(CYL.c[1] + CYL.ry * Math.sin(thDeg * DEG) + CYL.H * s)];
const cylRing = (s: number, role: Role, width: number, frontOnly = false): El2[] => [
  poly(range(-180, 0, 10).map((t) => cylP(t, s)), role, width),
  ...(frontOnly ? [] : [poly(range(0, 180, 10).map((t) => cylP(t, s)), role, Math.max(1, width - 0.5), { dash: true })]),
];
const TB_C: V2 = [-4.8, -0.2];
P.push(defineProbe<TB, V2>({
  id: 'lie.tangent-bundle/cylinder', concept: 'lie.tangent-bundle', pattern: 'place-point', prompt: 'Place this arrow’s point on the cylinder.', difficulty: 3,
  generate: (r) => ({ th: r.pick([-30, -60, -90, -120, -150]), s: r.pick([-1, -0.5, 0.5, 1]) }),
  scene: ({ th, s }) => {
    const q = addP(TB_C, mulP(u2(th * DEG), 1.5)), dir = mulP(u2(th * DEG + PI / 2), s * 1.2);
    return scene2([-7.4, -3.5, 6.4, 3.6],
      // Read θ from the base point (ticks every 30°) and s from the arrow: its length against the bar, its turning sense the sign.
      circ(TB_C, 1.5, 'given', { width: 2.5 }), ...[0, 90, 180, 270].map((a) => txt(addP(TB_C, mulP(u2(a * DEG), 1.95)), a === 270 ? '−90°' : `${a}°`, 11, 'fixed')),
      ...range(0, 330, 30).map((a) => seg(addP(TB_C, mulP(u2(a * DEG), 1.4)), addP(TB_C, mulP(u2(a * DEG), 1.6)), 'fixed', 1.5)),
      pt(q, 'given', 6), arr(q, addP(q, dir), 'accent', undefined, 3),
      seg([-5.4, 2.6], [-4.2, 2.6], 'given', 3), seg([-5.4, 2.45], [-5.4, 2.75], 'given', 1.5), seg([-4.8, 2.5], [-4.8, 2.7], 'given', 1), seg([-4.2, 2.45], [-4.2, 2.75], 'given', 1.5),
      txt([-4.8, 3.0], 'speed 1', 12), txt([-4.8, -2.6], 's > 0: counter-clockwise', 12, 'fixed'),
      ...[-1.5, -1, -0.5, 0.5, 1, 1.5].flatMap((h) => cylRing(h, 'fixed', 1)), ...cylRing(0, 'given', 2.5),
      ...range(-180, 0, 30).map((t) => seg(cylP(t, -1.5), cylP(t, 1.5), 'fixed', t === -180 || t === 0 ? 1.5 : 0.8)),
      ...range(-150, -30, 30).map((t) => txt(addP(cylP(t, -1.5), [0, -0.35]), `${n(t)}°`, 11, 'fixed')),
      ...[-1, -0.5, 0.5, 1].map((h) => txt(addP(cylP(0, h), [0.45, 0]), n(h), 11, 'fixed')), txt(addP(cylP(0, 0), [0.55, 0]), 's = 0', 11),
      txt([2.8, 3.3], 'TS¹', 18));
  },
  widget: () => ({ k: 'point', start: [5.9, -2.8], snap: 0.05 }),
  truth: ({ th, s }) => cylP(th, s),
  tolerance: 0.25,
  // π: TS¹ → S¹ forgets the speed: down the ruling to s = 0, i.e. back to the base point.
  reveal: ({ th, s }) => [truthPoint(cylP(th, s), `(${deg(th)}, ${n(s)})`), seg(cylP(th, 0), cylP(th, s), 'truth', 3), truthPoint(cylP(th, 0)),
    truthText(addP(cylP(th, s / 2), [-0.3, 0]), 'π', 16), truthPoint(addP(TB_C, mulP(u2(th * DEG), 1.5))), truthText([-1.1, -0.3], 'π drops the speed', 13)],
  hints: ({ th, s }) => {
    const q = addP(TB_C, mulP(u2(th * DEG), 1.5)), d = mulP(u2(th * DEG + PI / 2), Math.sign(s)), side = addP(q, mulP(u2(th * DEG), 0.45));
    return [
      [ring(q, 0.45)],
      [note([2.8, 2.6], 'around: θ, up: s', 15)],
      [seg(cylP(th, -1.5), cylP(th, 1.5), 'hint', 3)],
      // A ruler beside the arrow (ticks every ½) and the sense it turns: |s| from the length, the sign from the sense.
      [seg(side, addP(side, mulP(d, 1.2)), 'hint', 2), ...[0, 0.6, 1.2].map((k) => seg(addP(side, addP(mulP(d, k), mulP(u2(th * DEG), -0.1))), addP(side, addP(mulP(d, k), mulP(u2(th * DEG), 0.1))), 'hint', 2)),
        note(addP(side, addP(mulP(d, 0.6), mulP(u2(th * DEG), 0.6))), 'length = |s|', 12)],
    ];
  },
  misconceptions: [
    { test: (p, { th, s }) => dst(p, cylP(th, -s)) < 0.25, hint: () => [note([0, -3.2], 'clockwise arrow: negative speed', 14)] },
    { test: (p, { th, s }) => Math.abs(p[1] - cylP(th, s)[1]) < 0.3 && dst(p, cylP(th, s)) > 0.4, hint: () => [note([0, -3.2], 'the angle sets the ruling', 14)] },
  ],
}));

// Dimension of the tangent bundle: a point plus an arrow.
type BObj = TObj | 'plane';
const BDIM: Record<BObj, { n: number; name: string }> = {
  torus: { n: 2, name: 'torus' }, SO3: { n: 3, name: 'SO(3)' }, SE3: { n: 6, name: 'SE(3)' }, circle: { n: 1, name: 'circle' }, sphere: { n: 2, name: 'sphere' }, SE2: { n: 3, name: 'SE(2)' }, plane: { n: 2, name: 'plane' },
};
const bobjEls = (o: BObj): { els: El2[]; p: V2 } => (o === 'plane' ? { els: [poly([[-3, -1.4], [2, -1.4], [3, 1.4], [-2, 1.4]], 'given', 2, { closed: true, fill: true, opacity: 0.1 })], p: [0, 0] } : tobjEls(o));
P.push(defineProbe<{ o: BObj; co: boolean }, number>({
  id: 'lie.tangent-bundle/dim', concept: 'lie.tangent-bundle', pattern: 'count', prompt: 'How many dimensions does TM have?', difficulty: 2,
  generate: (r) => ({ o: r.pick(['torus', 'SO3', 'SE3', 'circle', 'sphere', 'SE2', 'plane'] as const), co: false }),
  scene: ({ o }) => { const { els, p } = bobjEls(o); return scene2([-4.2, -2.7, 4.2, 2.9], ...els, pt(p, 'accent', 7, 'p'), arr(p, addP(p, [1.1, 0.5]), 'accent', 'v', 3), txt([-2.9, 2.4], `M = ${BDIM[o].name}`, 20), txt([2.7, 2.4], 'TM = {(p, v)}', 16)); },
  widget: () => ({ k: 'count', max: 14, start: 0 }),
  truth: ({ o }) => 2 * BDIM[o].n,
  reveal: ({ o }) => [truthText([2.7, -2.3], `${BDIM[o].n} + ${BDIM[o].n} = ${2 * BDIM[o].n}`, 22)],
  hints: ({ o }) => {
    const { p } = bobjEls(o), d = 2 * BDIM[o].n;
    return [
      [ring(p, 0.5), ring(addP(p, [1.1, 0.5]), 0.35)],
      [note([2.7, 1.7], 'point + arrow', 15)],
      [note([2.7, 1.1], d <= 4 ? 'at most 4' : d <= 6 ? 'between 5 and 7' : 'more than 10', 15)],
      [note([2.7, 0.5], `p: ${BDIM[o].n} numbers`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, { o }) => v === BDIM[o].n, hint: () => [note([0, -2.3], 'count the arrow too', 15)] },
    { test: (v, { o }) => v === BDIM[o].n ** 2 && v !== 2 * BDIM[o].n, hint: () => [note([0, -2.3], 'add the counts, not multiply', 14)] },
  ],
}));

// ═════════════════════════ lie.cotangent-space ═════════════════════════
type CoV = { a: number; b: number };
const COV_BOX: Box4 = [-4.2, -3.6, 4.2, 3.6];
/** The part of the line a·x + b·y = k inside a box. */
function clipLine(a: number, b: number, k: number, bx: Box4): [V2, V2] | null {
  const pts: V2[] = [];
  if (Math.abs(b) > 1e-9) for (const x of [bx[0], bx[2]]) { const y = (k - a * x) / b; if (y >= bx[1] - 1e-9 && y <= bx[3] + 1e-9) pts.push([x, y]); }
  if (Math.abs(a) > 1e-9) for (const y of [bx[1], bx[3]]) { const x = (k - b * y) / a; if (x >= bx[0] - 1e-9 && x <= bx[2] + 1e-9) pts.push([x, y]); }
  if (pts.length < 2) return null;
  let best: [V2, V2] = [pts[0]!, pts[1]!], bd = 0;
  for (const p of pts) for (const q of pts) if (dst(p, q) > bd) { bd = dst(p, q); best = [p, q]; }
  return bd > 1e-6 ? [clP(best[0]), clP(best[1])] : null;
}
const levelLines = (a: number, b: number, ks: number[], bx: Box4, role: Role, labelK = true, size = 13): El2[] => ks.flatMap((k): El2[] => {
  const s = clipLine(a, b, k, bx); if (!s) return [];
  const m2 = a * a + b * b, foot: V2 = [(k * a) / m2, (k * b) / m2], along = unitP(perpP([a, b]));
  return [seg(s[0], s[1], role, k === 0 ? 2 : 1.3), ...(labelK ? [txt(addP(foot, mulP(along, 2.6)), n(k), size, role === 'fixed' ? 'given' : role)] : [])];
});
const covVal = ({ a, b }: CoV, t: V2) => a * t[0] + b * t[1];
/** The labelled level line ±L: 3 when it fits well inside the box, else 2. */
const covTop = ({ a, b }: CoV) => (3 / Math.hypot(a, b) <= 3.2 ? 3 : 2);
P.push(defineProbe<CoV, V2>({
  id: 'lie.cotangent-space/level-one', concept: 'lie.cotangent-space', pattern: 'place-vector', prompt: 'Draw an arrow that α reads as 1.', difficulty: 2,
  generate: (r) => {
    const vals = [-1.5, -1, -0.5, 0.5, 1, 1.5];
    let o: CoV = { a: 1, b: 0.5 };
    for (let t = 0; t < 60; t++) { o = { a: r.pick(vals), b: r.pick(vals) }; if (Math.abs(o.a - o.b) >= 0.5 && Math.hypot(o.a, o.b) >= 0.7 && Math.abs(covVal(o, [-1.2, -1.6]) - 1) > 0.5) break; }
    return o;
  },
  // Only the 0 line and ±L lines are drawn and labelled: the learner must use equal spacing (linearity) to find 1.
  scene: (c) => { const L = covTop(c); return scene2(COV_BOX, rect(COV_BOX[0], COV_BOX[1], COV_BOX[2], COV_BOX[3], 'fixed', 1), ...levelLines(c.a, c.b, [-L, 0, L], COV_BOX, 'fixed'),
    pt([0, 0], 'given', 7, 'p'), txt([-3.2, 3.25], 'T_pM', 16), txt([2.6, 3.25], `α = (${n(c.a)}, ${n(c.b)})`, 16, 'accent')); },
  widget: () => ({ k: 'vector', from: [0, 0], start: [-1.2, -1.6], snap: 0.1 }),
  truth: (c) => { const m2 = c.a * c.a + c.b * c.b; return [c.a / m2, c.b / m2]; },
  judge: (t, c) => { const e = Math.abs(covVal(c, t) - 1); return { ok: e <= 0.15 && lenP(t) >= 0.15, err: e }; },
  reveal: (c) => {
    const m2 = c.a * c.a + c.b * c.b, s = clipLine(c.a, c.b, 1, COV_BOX)!, L = covTop(c);
    return [...levelLines(c.a, c.b, range(-L, L).filter((k) => k !== 0 && Math.abs(k) !== L && k !== 1), COV_BOX, 'truth', true, 12), seg(s[0], s[1], 'truth', 3),
      txt(addP([c.a / m2, c.b / m2], mulP(unitP(perpP([c.a, c.b])), 2.6)), '1', 14, 'truth'), truthArrow([0, 0], [c.a / m2, c.b / m2], 'α = 1')];
  },
  hints: (c) => {
    const m2 = c.a * c.a + c.b * c.b, L = covTop(c), s = clipLine(c.a, c.b, 1, COV_BOX)!;
    return [
      [ring(addP([(L * c.a) / m2, (L * c.b) / m2], mulP(unitP(perpP([c.a, c.b])), 2.6)), 0.35)],
      [nudge([0, 0], mulP(unitP([c.a, c.b]), 1.2), 'values grow')],
      [...range(-L, L).filter((k) => k !== 0 && Math.abs(k) !== L).flatMap((k): El2[] => { const q = clipLine(c.a, c.b, k, COV_BOX); return q ? [seg(q[0], q[1], 'hint', 1.5, true)] : []; }), note([0, -3.2], 'equal steps', 14)],
      [seg(s[0], s[1], 'hint', 3)],
    ];
  },
  misconceptions: [
    { test: (t, c) => Math.abs(covVal(c, t) + 1) <= 0.15, hint: () => [note([0, -3.2], 'that reads −1: other side', 14)] },
    { test: (t, c) => Math.abs(covVal(c, t) - 2) <= 0.15, hint: () => [note([0, -3.2], 'that reads 2: one line less', 14)] },
    { test: (t, c) => Math.abs(covVal(c, t) - covTop(c)) <= 0.15, hint: (c) => [note([0, -3.2], `that reads ${covTop(c)}, not 1`, 14)] },
  ],
}));

// ⟨dx_i, X⟩ reads the i-th chart coordinate of X.
type DX = Skew & { i: 1 | 2 };
P.push(defineProbe<DX, number>({
  id: 'lie.cotangent-space/read-dx', concept: 'lie.cotangent-space', pattern: 'set-value', prompt: 'Set ⟨dx_i, X⟩ for the arrow X.', difficulty: 2,
  promptFor: ({ i }) => `Set ⟨dx_${i}, X⟩ for the arrow X.`,
  generate: (r) => {
    const i: 1 | 2 = r() < 0.5 ? 1 : 2, [e1, e2] = r.pick(SKEWS), vals = [-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2];
    for (let t = 0; t < 60; t++) {
      const a = r.pick(vals), b = r.pick(vals), X = addP(mulP(e1, a), mulP(e2, b));
      // the plain x (or y) of X must not pass for the chart coordinate asked
      if (a !== b && Math.abs(X[1]) < 3.1 && Math.abs(X[0]) < 3.4 && Math.abs((i === 1 ? X[0] : X[1]) - (i === 1 ? a : b)) > 0.4) return { e1, e2, a, b, i };
    }
    return { e1: [1.2, 0.3], e2: [0.4, 1.1], a: -1.5, b: 1, i };
  },
  scene: ({ e1, e2, a, b, i }) => {
    const o: V2 = [0, 0], X = addP(mulP(e1, a), mulP(e2, b));
    return scene2([-4.8, -3.6, 4.8, 3.8], ...chartGrid(o, e1, e2, 3), arr(o, e1, 'given', '∂_1', 3), arr(o, e2, 'given', '∂_2', 3), arr(o, X, 'accent', 'X', 3), pt(o, 'given', 6, 'p'),
      txt([3.2, 3.35], `⟨dx_${i}, X⟩ = ?`, 18, 'accent'));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ a, b, i }) => (i === 1 ? a : b),
  reveal: ({ e1, e2, a, b, i }) => { const A = mulP(e1, a); return [seg([0, 0], A, 'truth', 3), seg(A, addP(A, mulP(e2, b)), 'truth', 3), truthText([3.2, 2.6], `= ${n(i === 1 ? a : b)}`, 20)]; },
  hints: ({ e1, e2, a, b, i }) => {
    const keep = i === 1 ? e2 : e1, step = i === 1 ? e1 : e2, X = addP(mulP(e1, a), mulP(e2, b));
    return [
      [box([3.2, 3.35], 2.6, 0.7)],
      [...range(-3, 3).map((k) => seg(addP(mulP(step, k), mulP(keep, -3)), addP(mulP(step, k), mulP(keep, 3)), 'hint', 1.5)), note([-3.2, 3.35], `x_${i} lines`, 14)],
      [note([-3.2, 2.7], `count ∂_${i} steps`, 14)],
      (() => {
        // skip the other steps (drawn beside the x_i = 0 line), then count the ∂_i steps up to X
        const other = mulP(keep, i === 1 ? b : a), coef = i === 1 ? a : b, off = mulP(unitP(perpP(keep)), 0.18), cross = mulP(unitP(perpP(step)), 0.16);
        const ticks = range(1, Math.floor(Math.abs(coef))).map((j) => { const q = addP(other, mulP(step, Math.sign(coef) * j)); return seg(subP(q, cross), addP(q, cross), 'hint', 2.5); });
        return [ring(X, 0.3), arr(off, addP(other, off), 'hint', undefined, 2.5), arr(other, X, 'hint', 'count these', 3), ...ticks];
      })(),
    ];
  },
  misconceptions: [
    { test: (v, { a, b, i }) => v === (i === 1 ? b : a) && a !== b, hint: ({ i }) => [note([0, -3.3], `dx_${i} skips the other steps`, 14)] },
    { test: (v, { e1, e2, a, b, i }) => { const X = addP(mulP(e1, a), mulP(e2, b)); return Math.abs(v - (i === 1 ? X[0] : X[1])) < 0.26 && Math.abs(v - (i === 1 ? a : b)) > 0.3; }, hint: () => [note([0, -3.3], 'chart lines, not x, y', 14)] },
  ],
}));

// ═════════════════════════ lie.differential ═════════════════════════
type Fam = { key: string; label: string; f: (p: V2) => number; g: (p: V2) => V2; levels: number[]; lines: (c: number, role: Role, w: number) => El2[] };
const FAMS: Fam[] = [
  { key: 'bowl', label: 'f = x² + 2y²', f: ([x, y]) => x * x + 2 * y * y, g: ([x, y]) => [2 * x, 4 * y], levels: [0.5, 2, 4.5, 8, 12.5],
    lines: (c, role, w) => [{ k: 'param', f: (s) => [Math.sqrt(c) * Math.cos(s), Math.sqrt(c / 2) * Math.sin(s)], from: 0, to: 2 * PI, role, width: w }] },
  { key: 'saddle', label: 'f = xy', f: ([x, y]) => x * y, g: ([x, y]) => [y, x], levels: [-4, -2, -1, -0.5, 0.5, 1, 2, 4],
    lines: (c, role, w) => [1, -1].map((sg): El2 => ({ k: 'param', f: (s) => { const x = sg * Math.exp(s); return [x, c / x]; }, from: Math.log(Math.abs(c) / 3.4), to: Math.log(3.6), role, width: w })) },
  { key: 'valley', label: 'f = y − x²/2', f: ([x, y]) => y - (x * x) / 2, g: ([x]) => [-x, 1], levels: [-3, -2, -1, 0, 1, 2],
    lines: (c, role, w) => [{ k: 'curve', f: (x) => c + (x * x) / 2, from: -Math.sqrt(Math.max(0.01, 2 * (3.4 - c))), to: Math.sqrt(Math.max(0.01, 2 * (3.4 - c))), role, width: w }] },
  { key: 'wave', label: 'f = x + sin y', f: ([x, y]) => x + Math.sin(y), g: ([, y]) => [1, Math.cos(y)], levels: [-3, -2, -1, 0, 1, 2, 3],
    lines: (c, role, w) => [{ k: 'param', f: (s) => [c - Math.sin(s), s], from: -3.4, to: 3.4, role, width: w }] },
];
const famMap = (F: Fam, role: Role = 'fixed'): El2[] => F.levels.flatMap((c) => F.lines(c, role, 1.3));
/** Three level values per family, written on their curves (so where f is high can be read off the picture). */
const FAM_TAGS: Record<string, [number, V2][]> = {
  bowl: [2, 4.5, 8].map((c): [number, V2] => [c, [Math.sqrt(c) * Math.cos(PI / 4), Math.sqrt(c / 2) * Math.sin(PI / 4)]]),
  saddle: [[1, [1.6, 1 / 1.6]], [-1, [1.6, -1 / 1.6]], [4, [-2.6, -4 / 2.6]]],
  valley: [-1, 0, 1].map((c): [number, V2] => [c, [1.5, c + 1.125]]),
  wave: [-2, 0, 2].map((c): [number, V2] => [c, [c, 0]]),
};
const famTags = (F: Fam): El2[] => (FAM_TAGS[F.key] ?? []).flatMap(([c, at]): El2[] => [pt(at, 'given', 3), txt(addP(at, [0.28, 0.22]), n(c), 12)]);
const DF_BOX: Box4 = [-3.6, -3.4, 3.6, 3.4];
type DFQ = { fi: number; p: V2 };
const tanDir = ({ fi, p }: DFQ): V2 => unitP(perpP(FAMS[fi]!.g(p)));
const lineErr = (a: number, b: number) => Math.min(angleDiff(a, b), angleDiff(a, b + PI));
P.push(defineProbe<DFQ, V2>({
  id: 'lie.differential/level-direction', concept: 'lie.differential', pattern: 'place-point', prompt: 'Aim the level line of df at p.', difficulty: 3,
  generate: (r) => {
    let o: DFQ = { fi: 0, p: [1, 1] };
    for (let t = 0; t < 80; t++) {
      const fi = r.int(0, FAMS.length - 1), F = FAMS[fi]!, p: V2 = [r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]), r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2])];
      o = { fi, p };
      const gp = F.g(p), td = Math.atan2(perpP(gp)[1], perpP(gp)[0]), sd = Math.atan2(gp[1], gp[0]) + PI / 6;
      if (lenP(gp) > 0.6 && F.levels.every((c) => Math.abs(F.f(p) - c) > 0.25) && lineErr(td, -PI / 4) > 20 * DEG && lineErr(td, sd) > 20 * DEG) break;
    }
    return o;
  },
  scene: (q) => { const F = FAMS[q.fi]!; return scene2(DF_BOX, grid(), ...famMap(F), pt(q.p, 'accent', 8, 'p'), txt([-1.9, 3.0], F.label, 18), txt([2.3, 3.0], 'level lines of f', 13, 'fixed')); },
  widget: (q) => ({ k: 'point', start: clP(addP(q.p, mulP(rotP(unitP(FAMS[q.fi]!.g(q.p)), PI / 6), 1.4))), snap: 0.05, through: q.p }),
  truth: (q) => clP(addP(q.p, mulP(tanDir(q), 1.4))),
  judge: (P2, q) => { const d = subP(P2, q.p), t = tanDir(q), e = lineErr(Math.atan2(d[1], d[0]), Math.atan2(t[1], t[0])); return { ok: lenP(d) >= 0.3 && e <= 8 * DEG, err: e }; },
  reveal: (q) => {
    const g = FAMS[q.fi]!.g(q.p), m = lenP(g), t = tanDir(q), u = mulP(unitP(g), 1 / m);
    return [-1, 0, 1].map((k): El2 => seg(addP(addP(q.p, mulP(u, k)), mulP(t, -2.2)), addP(addP(q.p, mulP(u, k)), mulP(t, 2.2)), 'truth', k === 0 ? 3 : 1.5, k !== 0)).concat([truthText(addP(addP(q.p, u), mulP(t, 2.4)), 'df = 1', 13)]);
  },
  hints: (q) => {
    const F = FAMS[q.fi]!, g = F.g(q.p);
    return [
      [ring(q.p, 0.4)],
      [note([0, -3.0], 'f stays flat', 14)],
      [arr(q.p, addP(q.p, mulP(unitP(g), 1.2)), 'hint', '∇f', 3), note(addP(q.p, mulP(unitP(g), 1.6)), '⟂ to this', 13)],
      [...F.lines(F.f(q.p), 'hint', 2.5)],
    ];
  },
  misconceptions: [
    { test: (P2, q) => { const d = subP(P2, q.p), g = FAMS[q.fi]!.g(q.p); return lineErr(Math.atan2(d[1], d[0]), Math.atan2(g[1], g[0])) < 15 * DEG; }, hint: () => [note([0, -2.4], 'that is steepest, not flat', 14)] },
  ],
}));

// ⟨df, X⟩ = rate of f along X.
type DFV = { fi: number; p: V2; X: V2 };
const dfv = ({ fi, p, X }: DFV) => dotP(FAMS[fi]!.g(p), X);
P.push(defineProbe<DFV, number>({
  id: 'lie.differential/pair', concept: 'lie.differential', pattern: 'set-value', prompt: 'Set ⟨df, X⟩ for the arrow X.', difficulty: 2,
  generate: (r) => {
    let o: DFV = { fi: 0, p: [1, 0], X: [1, 0] };
    for (let t = 0; t < 80; t++) {
      o = { fi: r.int(0, 2), p: [r.int(-2, 2), r.int(-2, 2)], X: [r.pick([-1, -0.5, 0, 0.5, 1]), r.pick([-1, -0.5, 0.5, 1])] };
      const v = dfv(o), g = FAMS[o.fi]!.g(o.p);
      if (Math.abs(v) >= 0.5 && Math.abs(v) <= 8 && lenP(g) > 0.4 && Math.abs(lenP(g) * lenP(o.X) - Math.abs(v)) > 0.4 && Math.abs(dotP([g[1], g[0]], o.X) - v) > 0.4 && Math.abs(v - FAMS[o.fi]!.f(o.p)) > 0.4) break;
    }
    return o;
  },
  scene: (q) => { const F = FAMS[q.fi]!; return scene2(DF_BOX, grid(), ...famMap(F), pt(q.p, 'given', 7, 'p'), arr(q.p, addP(q.p, q.X), 'accent', 'X', 3),
    txt([-1.9, 3.0], F.label, 18), txt([2.1, 3.0], `X = (${n(q.X[0])}, ${n(q.X[1])})`, 16, 'accent'), txt([2.4, -3.0], `p = (${q.p[0]}, ${q.p[1]})`, 15)); },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.5, start: 0, display: 'slider' }),
  truth: (q) => dfv(q),
  // df at p as a covector: its level lines (spaced 1/|∇f|) around p; X's tip lands on the line numbered ⟨df, X⟩.
  reveal: (q) => {
    const g = FAMS[q.fi]!.g(q.p), v = dfv(q), m = lenP(g), lo = Math.min(0, v), hi = Math.max(0, v);
    const ks = 1 / m >= 0.25 ? range(Math.ceil(lo), Math.floor(hi)).concat([0, v].filter((k) => !Number.isInteger(k))) : [0, v];
    const at = (k: number) => addP(q.p, mulP(unitP(g), k / m)), s0 = perpP(unitP(g));
    // Write the two numbers at the end of their lines that stays inside the picture.
    const inBox = (z: V2) => Math.abs(z[0]) <= 3.3 && Math.abs(z[1]) <= 2.7;
    const side = [s0, mulP(s0, -1)].find((d) => inBox(addP(at(0), mulP(d, 2.45))) && inBox(addP(at(v), mulP(d, 2.45)))) ?? s0;
    return [truthText([-1.6, -3.0], `${n(g[0])}·${pn(q.X[0])} + ${n(g[1])}·${pn(q.X[1])} = ${n(v)}`, 18), ...chords(q.p, g[0], g[1], 2.2, 'truth', ks, 1.4),
      txt(addP(at(0), mulP(side, 2.45)), '0', 13, 'truth'), txt(addP(at(v), mulP(side, 2.45)), n(v), 13, 'truth'), { ...ring(addP(q.p, q.X), 0.3), role: 'truth' }];
  },
  hints: (q) => {
    const g = FAMS[q.fi]!.g(q.p), v = dfv(q);
    return [
      [box([-1.9, 3.0], 3.4, 0.7)],
      [arr(q.p, addP(q.p, mulP(unitP(g), Math.min(2, lenP(g)))), 'hint', '∇f', 3)],
      [note([0, -2.4], v > 0 ? 'positive: f rises' : 'negative: f falls', 15)],
      [note([0, -3.0], `∂f/∂x·X₁ = ${n(g[0] * q.X[0])}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, q) => Math.abs(v - FAMS[q.fi]!.f(q.p)) < 0.26 && Math.abs(v - dfv(q)) > 0.3, hint: () => [note([0, -1.8], 'a rate, not the value', 15)] },
    { test: (v, q) => { const g = FAMS[q.fi]!.g(q.p); return Math.abs(v - dotP([g[1], g[0]], q.X)) < 0.26; }, hint: () => [note([0, -1.8], 'pair ∂f/∂x with X₁', 15)] },
  ],
}));

// ═════════════════════════ lie.cotangent-map ═════════════════════════
type PB = { J: J2; al: V2 };
const PB_PAN: V2 = [-5.2, 0], PB_M: V2 = [2.4, -0.9], PB_N: V2 = [7.6, -0.9], PB_R = 1.7;
/** Level lines of a covector (a, b) at c, as chords of a disk of radius R. */
const chords = (c: V2, a: number, b: number, R: number, role: Role, ks = [-2, -1, 0, 1, 2], width = 1.6): El2[] => {
  const m = Math.hypot(a, b); if (m < 1e-9) return [];
  const nh: V2 = [a / m, b / m], t = perpP(nh);
  return ks.flatMap((k): El2[] => { const d = k / m; if (Math.abs(d) >= R - 0.05) return []; const h = Math.sqrt(R * R - d * d), mid = addP(c, mulP(nh, d)); return [seg(addP(mid, mulP(t, -h)), addP(mid, mulP(t, h)), role, k === 0 ? width + 0.8 : width)]; });
};
P.push(defineProbe<PB, V2>({
  id: 'lie.cotangent-map/pullback', concept: 'lie.cotangent-map', pattern: 'place-point', prompt: 'Place the pulled-back covector F*α.', difficulty: 3,
  generate: (r) => {
    let o: PB = { J: [[1, 1], [0, 1]], al: [1, 0] };
    for (let t = 0; t < 80; t++) {
      const e = () => r.pick([-1, 0, 1, 1, 2]);
      o = { J: [[e(), e()], [e(), e()]], al: [r.int(-2, 2), r.int(-2, 2)] };
      const be = mv(mT(o.J), o.al);
      if (det2(o.J) !== 0 && lenP(o.al) > 0 && Math.abs(be[0]) <= 3 && Math.abs(be[1]) <= 3 && lenP(be) > 0.5 && dst(be, mv(o.J, o.al)) > 0.6 && dst(be, o.al) > 0.6) break;
    }
    return o;
  },
  scene: ({ J, al }) => scene2([-10, -4.6, 10, 4.6], ...panelGrid(PB_PAN, 4), arr([PB_PAN[0] - 4.1, 0], [PB_PAN[0] + 4.3, 0], 'fixed', undefined, 1.5), arr([PB_PAN[0], -4.1], [PB_PAN[0], 4.3], 'fixed', undefined, 1.5),
    txt([PB_PAN[0] + 4.4, -0.35], 'β₁', 15), txt([PB_PAN[0] + 0.4, 4.35], 'β₂', 15), ...[-4, -2, 2, 4].map((k) => txt([PB_PAN[0] + k, -0.3], String(k), 11, 'fixed')),
    circ(PB_M, PB_R, 'given', { width: 2 }), circ(PB_N, PB_R, 'given', { width: 2 }), pt(PB_M, 'given', 6, 'p'), pt(PB_N, 'given', 6, 'F(p)'),
    ...chords(PB_N, al[0], al[1], PB_R, 'accent'), arr([4.3, -0.9], [5.7, -0.9], 'given', 'F', 2.5), txt([2.4, -3.0], 'M', 16), txt([7.6, -3.0], 'N', 16),
    txt([3.1, 3.4], 'J =', 16), matC([4.6, 3.4], J, [-10, -4.6, 10, 4.6]), txt([7.6, 2.9], `α = (${n(al[0])}, ${n(al[1])})`, 16, 'accent')),
  widget: () => ({ k: 'point', start: PB_PAN, snap: 0.5 }),
  truth: ({ J, al }) => addP(PB_PAN, mv(mT(J), al)),
  tolerance: 0.3,
  live: (_q, P2) => { const b = subP(P2, PB_PAN); return chords(PB_M, b[0], b[1], PB_R, 'pred'); },
  // Why β = Jᵀα: e_j at p crosses as many β lines as F_*e_j (column j of J) crosses α lines on N.
  reveal: ({ J, al }) => {
    const be = mv(mT(J), al), c1: V2 = [J[0][0], J[1][0]], c2: V2 = [J[0][1], J[1][1]];
    return [truthPoint(addP(PB_PAN, be), `(${n(be[0])}, ${n(be[1])})`), ...chords(PB_M, be[0], be[1], PB_R, 'truth'),
      arr(PB_N, addP(PB_N, mulP(c1, 0.5)), 'truth', 'F_{*}e₁', 2.5), arr(PB_N, addP(PB_N, mulP(c2, 0.5)), 'truth', 'F_{*}e₂', 2.5),
      arr(PB_M, addP(PB_M, [0.5, 0]), 'truth', 'e₁', 2.5), arr(PB_M, addP(PB_M, [0, 0.5]), 'truth', 'e₂', 2.5)];
  },
  hints: ({ J, al }) => {
    const be = mv(mT(J), al);
    return [
      [box([4.6, 3.4], 2.2, 1.5)],
      [note([2.4, 2.2], 'β(e₁) = α(F_{*}e₁)', 14)],
      [rect(PB_PAN[0], 0, PB_PAN[0] + 4 * (Math.sign(be[0]) || 1), 4 * (Math.sign(be[1]) || 1), 'hint', 2, { fill: true, opacity: 0.3 })],
      [note([2.4, 1.5], `β₁ = α·(col 1) = ${n(be[0])}`, 14)],
    ];
  },
  misconceptions: [
    { test: (P2, { J, al }) => dst(P2, addP(PB_PAN, mv(J, al))) < 0.3, hint: () => [note([0, -4.2], 'use Jᵀ: rows meet α', 15)] },
    { test: (P2, { al }) => dst(P2, addP(PB_PAN, al)) < 0.3, hint: () => [note([0, -4.2], 'α must be pulled back', 15)] },
  ],
}));

// Which way do vectors and covectors travel under F?
const dirMap = (X: V2): V2 => [1.3 * X[0], 0.7 * X[1]];
type Way = 'vf-cb' | 'vf-cf' | 'vb-cb' | 'vb-cf';
const wayCard = (w: Way): Scene2 => {
  const vF = w[1] === 'f', cF = w[4] === 'f';
  return scene2([-2.2, -1.5, 2.2, 1.5], circ([-1.5, 0], 0.5, 'given', { width: 2 }), circ([1.5, 0], 0.5, 'given', { width: 2 }), txt([-1.5, 0], 'M', 14), txt([1.5, 0], 'N', 14),
    arr(vF ? [-0.8, 0.55] : [0.8, 0.55], vF ? [0.8, 0.55] : [-0.8, 0.55], 'given', undefined, 2.5), txt([0, 0.95], 'vectors', 13),
    arr(cF ? [-0.8, -0.55] : [0.8, -0.55], cF ? [0.8, -0.55] : [-0.8, -0.55], 'accent', undefined, 2.5), txt([0, -1.05], 'covectors', 13, 'accent'));
};
P.push(defineProbe<{ opts: Way[]; flip: boolean }, number>({
  id: 'lie.cotangent-map/direction', concept: 'lie.cotangent-map', pattern: 'pick-picture', prompt: 'Which way do vectors and covectors travel?', difficulty: 2,
  generate: (r) => ({ opts: r.shuffle(['vf-cb', 'vf-cf', 'vb-cb', 'vb-cf'] as Way[]), flip: r() < 0.5 }),
  scene: ({ flip }) => {
    const X: V2 = flip ? [0.9, 0.6] : [0.6, -0.9];
    return scene2([-6, -3, 6, 3], circ([-3.5, 0], 1.8, 'given', { width: 2.5 }), circ([3.5, 0], 1.8, 'given', { width: 2.5 }), txt([-3.5, 2.3], 'M', 18), txt([3.5, 2.3], 'N', 18),
      pt([-3.5, 0], 'given', 6, 'p'), arr([-3.5, 0], addP([-3.5, 0], X), 'given', 'X', 2.5), pt([3.5, 0], 'given', 6, 'F(p)'),
      ...chords([3.5, 0], 1.2, flip ? -0.5 : 0.7, 1.8, 'accent'), txt([4.8, -1.7], 'α', 18, 'accent'), arr([-1.3, 0.2], [1.3, 0.2], 'given', 'F', 3), txt([0, -2.6], 'F not invertible', 13, 'fixed'));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map(wayCard) }),
  truth: ({ opts }) => opts.indexOf('vf-cb'),
  // Reveal: X is pushed forward to F_{*}X at F(p); α is pulled back to F*α at p (β = Jᵀα with J = diag(1.3, 0.7)).
  reveal: ({ opts, flip }) => {
    const X: V2 = flip ? [0.9, 0.6] : [0.6, -0.9], al: V2 = [1.2, flip ? -0.5 : 0.7];
    return [truthText([0, 2.6], `${LET(opts.indexOf('vf-cb'))}`, 26), arr([3.5, 0], addP([3.5, 0], dirMap(X)), 'truth', 'F_{*}X', 3),
      ...chords([-3.5, 0], 1.3 * al[0], 0.7 * al[1], 1.8, 'truth'), txt([-4.8, -1.7], 'F*α', 16, 'truth'), arr([1.3, -0.7], [-1.3, -0.7], 'truth', 'pull back', 3)];
  },
  hints: ({ flip }) => {
    const X: V2 = flip ? [0.9, 0.6] : [0.6, -0.9];
    return [
      [ring([3.5, 0], 0.5), note([3.5, -2.4], 'α lives on N', 14)],
      [note([0, 1.4], 'F*α(X) = α(F_{*}X)', 15)],
      [arr([3.5, 0], addP([3.5, 0], dirMap(X)), 'hint', 'F_{*}X', 3)],
      [nudge([2.0, -1.4], [-2.0, -1.4], 'read back at p')],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'vf-cf', hint: () => [note([0, 2.6], 'points only map forward', 15)] },
    { test: (p, { opts }) => opts[p]!.startsWith('vb'), hint: () => [note([0, 2.6], 'F_{*} pushes vectors forward', 15)] },
  ],
}));

// ═════════════════════════ lie.cotangent-bundle ═════════════════════════
// Half the instances ask for the whole bundle T*M (2n), half for one fibre T*_pM (n).
P.push(defineProbe<{ o: BObj; fib: boolean }, number>({
  id: 'lie.cotangent-bundle/dim', concept: 'lie.cotangent-bundle', pattern: 'count', prompt: 'How many dimensions does T*M have?', difficulty: 2,
  promptFor: ({ fib }) => (fib ? 'How many dimensions does T*_{p}M have?' : 'How many dimensions does T*M have?'),
  generate: (r) => ({ o: r.pick(['SO3', 'SO3', 'SE3', 'circle', 'sphere', 'SE2', 'torus'] as const), fib: r() < 0.5 }),
  scene: ({ o, fib }) => { const { els, p } = bobjEls(o); return scene2([-4.2, -2.7, 4.2, 2.9], ...els, ...chords(p, 2.5, 1.5, 0.9, 'accent', [-2, -1, 0, 1, 2], 2), pt(p, 'accent', 7, 'p'),
    txt([-2.9, 2.4], `M = ${BDIM[o].name}`, 20), txt([2.7, 2.4], fib ? 'T*_{p}M = {α at p}' : 'T*M = {(p, α)}', 16)); },
  widget: () => ({ k: 'count', max: 14, start: 0 }),
  truth: ({ o, fib }) => (fib ? 1 : 2) * BDIM[o].n,
  reveal: ({ o, fib }) => [truthText([2.7, -2.3], fib ? `α: ${BDIM[o].n} numbers` : `${BDIM[o].n} + ${BDIM[o].n} = ${2 * BDIM[o].n}`, 22)],
  hints: ({ o, fib }) => {
    const { p } = bobjEls(o), d = (fib ? 1 : 2) * BDIM[o].n;
    return [
      [ring(p, 0.8)],
      [note([2.7, 1.7], fib ? 'covectors at p only' : 'point + covector', 15)],
      [note([2.7, 1.1], d <= 2 ? 'at most 2' : d <= 4 ? 'between 3 and 4' : d <= 7 ? 'between 5 and 7' : 'more than 10', 15)],
      [note([2.7, 0.5], fib ? `M: ${BDIM[o].n} directions` : `α: ${BDIM[o].n} numbers`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, { o, fib }) => !fib && v === BDIM[o].n, hint: () => [note([0, -2.3], 'count the covector too', 15)] },
    { test: (v, { o, fib }) => fib && v === 2 * BDIM[o].n, hint: () => [note([0, -2.3], 'p is fixed: covectors only', 14)] },
    { test: (v, { o, fib }) => !fib && v === BDIM[o].n ** 2 && v !== 2 * BDIM[o].n, hint: () => [note([0, -2.3], 'add the counts, not multiply', 14)] },
  ],
}));

// A pendulum's state is (θ, p_θ) in T*S¹; a sudden kick changes the momentum only.
type Pend = { th: number; p0: number; dp: number };
const PH_O: V2 = [2.8, 0], PIV: V2 = [-6.2, 2.4], PL = 2.6;
P.push(defineProbe<Pend, V2>({
  id: 'lie.cotangent-bundle/pendulum', concept: 'lie.cotangent-bundle', pattern: 'place-point', prompt: 'Place the state just after the kick.', difficulty: 2,
  generate: (r) => {
    let o: Pend = { th: 0.5, p0: 0, dp: 1 };
    for (let t = 0; t < 40; t++) { o = { th: r.pick([-1, -0.5, 0.5, 1]), p0: r.pick([-1, -0.5, 0, 0.5, 1]), dp: r.pick([-2, -1.5, -1, 1, 1.5, 2]) }; if (Math.abs(o.p0 + o.dp) <= 2.5) break; }
    return o;
  },
  scene: ({ th, p0, dp }) => {
    const bob = addP(PIV, mulP(u2(th - PI / 2), PL)), kd = mulP(u2(th), Math.sign(dp));
    return scene2([-9.2, -3.7, 6.4, 3.8], seg([-7.2, 2.4], [-5.2, 2.4], 'fixed', 4), pt(PIV, 'given', 5), seg(PIV, bob, 'given', 2.5), circ(bob, 0.3, 'given', { fill: true }),
      seg(PIV, addP(PIV, [0, -PL - 0.4]), 'fixed', 1, true), ...arcArrow(PIV, 0.9, -PI / 2, th - PI / 2, 'fixed', 1.5),
      arr(addP(bob, mulP(kd, 0.35)), addP(bob, mulP(kd, 0.35 + 0.45 * Math.abs(dp))), 'accent', `kick ${sgnTxt(dp)}`, 3.5),
      txt([-6.2, -1.4], `θ = ${n(th)}, p = ${n(p0)}`, 15),
      ...panelGrid(PH_O, 3, 3).map((e) => ({ ...e, opacity: 0.6 } as El2)), arr([PH_O[0] - 3.2, 0], [PH_O[0] + 3.4, 0], 'fixed', undefined, 1.5), arr([PH_O[0], -3.2], [PH_O[0], 3.4], 'fixed', undefined, 1.5),
      txt([PH_O[0] + 3.4, -0.35], 'θ', 15), txt([PH_O[0] + 0.45, 3.4], 'p_θ', 15), ...[-2, 2].flatMap((k) => [txt([PH_O[0] + k, -0.3], String(k), 11, 'fixed'), txt([PH_O[0] - 0.3, k], String(k), 11, 'fixed')]),
      pt([PH_O[0] + th, p0], 'given', 8, 'now'), txt([-2.2, 3.4], 'T*S¹', 16));
  },
  widget: ({ th, p0 }) => ({ k: 'point', start: [PH_O[0] + th + 0.8, p0 - 0.8], snap: 0.25 }),
  truth: ({ th, p0, dp }) => [PH_O[0] + th, p0 + dp],
  tolerance: 0.2,
  // The vertical line over θ is the fibre T*_θS¹: a kick moves the state along it.
  reveal: ({ th, p0, dp }) => [seg([PH_O[0] + th, -3], [PH_O[0] + th, 3], 'truth', 1.5, true), truthText([PH_O[0] + th + 0.75, 3.35], 'T*_{θ}S¹', 14),
    truthPoint([PH_O[0] + th, p0 + dp], 'after'), arr([PH_O[0] + th, p0], [PH_O[0] + th, p0 + dp], 'truth', undefined, 2.5)],
  hints: ({ th, p0, dp }) => [
    [ring([PH_O[0] + th, p0], 0.4)],
    [note([PH_O[0], -3.5], 'instant kick: θ stays', 13)],
    [seg([PH_O[0] + th, -3], [PH_O[0] + th, 3], 'hint', 2.5, true)],
    [nudge([PH_O[0] + th, p0], [PH_O[0] + th, p0 + dp / 2], 'half the kick')],
  ],
  misconceptions: [
    { test: (q, { th, p0 }) => Math.abs(q[1] - p0) < 0.2 && Math.abs(q[0] - PH_O[0] - th) > 0.2, hint: () => [note([-2.2, -3.4], 'a kick changes momentum, not angle', 13)] },
    { test: (q, { th, p0, dp }) => dst(q, [PH_O[0] + th, p0 - dp]) < 0.2, hint: () => [note([-2.2, -3.4], 'push direction sets the sign', 13)] },
  ],
}));

// ═════════════════════════ lie.vector-field ═════════════════════════
// The globe spins about its polar axis: X(q) = ω ẑ × q points east with length ω·cos(latitude).
type Spin = { la: number; lo: number; w: number };
const SP_CAM: Cam = { az: 0, el: 25 * DEG, R: 3.2, c: [0, -0.4] };
const spinV = (la: number, lo: number, w: number): V2 => prjV(SP_CAM, mul3(eEast(la * DEG, lo * DEG), w * Math.cos(la * DEG)));
const spinP = (la: number, lo: number): V2 => prj(SP_CAM, sph(la * DEG, lo * DEG));
P.push(defineProbe<Spin, V2>({
  id: 'lie.vector-field/spin-arrow', concept: 'lie.vector-field', pattern: 'place-vector', prompt: 'Draw the spin field’s arrow at p.', difficulty: 2,
  generate: (r) => {
    let o: Spin = { la: 45, lo: 30, w: 0.6 };
    for (let t = 0; t < 40; t++) {
      o = { la: r.pick([-30, 30, 40, 50, 60]), lo: r.pick([-45, -30, -15, 15, 30, 45]), w: r.sign() * r.pick([0.35, 0.5]) };
      if (facing(SP_CAM, sph(o.la * DEG, o.lo * DEG)) > 0.3 && lenP(spinV(o.la, o.lo, o.w)) > 0.5) break;
    }
    return o;
  },
  scene: ({ la, lo, w }) => {
    const top = Array.from({ length: 25 }, (_, j) => prj(SP_CAM, [0.28 * Math.cos(Math.sign(w) * 1.6 * PI * j / 24 - PI / 2), 0.28 * Math.sin(Math.sign(w) * 1.6 * PI * j / 24 - PI / 2), 1.3]));
    return scene2([-5.5, -4.3, 5.5, 4.2], ...globe(SP_CAM, 30), seg(prj(SP_CAM, [0, 0, -1.3]), prj(SP_CAM, [0, 0, 1.3]), 'fixed', 1.5, true),
      poly(top.slice(0, -1), 'accent', 2), arr(top[top.length - 2]!, last(top), 'accent', undefined, 2),
      ...[-40, 0, 40].map((l) => arr(spinP(0, l), addP(spinP(0, l), spinV(0, l, w)), 'accent', l === -40 ? 'X' : undefined, 2.5)),
      pt(spinP(la, lo), 'given', 8, 'p'), txt([-3.9, 3.8], 'X spins about axis', 15, 'accent'));
  },
  widget: ({ la, lo }) => { const p = spinP(la, lo); return { k: 'vector', from: p, start: addP(p, [0, -0.9]), snap: 0.05 }; },
  truth: ({ la, lo, w }) => clP(addP(spinP(la, lo), spinV(la, lo, w))),
  tolerance: 0.25,
  reveal: ({ la, lo, w }) => [...latLine(SP_CAM, la * DEG, 'truth', 1.5), truthArrow(spinP(la, lo), addP(spinP(la, lo), spinV(la, lo, w)), 'X(p)')],
  hints: ({ la, lo, w }) => {
    const p = spinP(la, lo), e = spinP(0, lo), c = prj(SP_CAM, [0, 0, Math.sin(la * DEG)]);
    return [
      [ring(p, 0.45)],
      [...latLine(SP_CAM, la * DEG, 'hint', 2.5)],
      [arr(e, addP(e, spinV(0, lo, w)), 'hint', 'equator speed', 3)],
      [seg(c, p, 'hint', 2.5), mark(c), note(addP(mulP(addP(c, p), 0.5), [0, 0.35]), `r = cos ${Math.abs(la)}°`, 14)],
    ];
  },
  misconceptions: [
    { test: (tip, { la, lo, w }) => dirErr(subP(tip, spinP(la, lo)), mulP(spinV(la, lo, w), -1)) < 30 * DEG, hint: () => [note([0, -4.0], 'it spins the other way', 14)] },
    { test: (tip, { la, lo, w }) => { const d = subP(tip, spinP(la, lo)); return dirErr(d, spinV(la, lo, w)) < 20 * DEG && Math.abs(lenP(d) - lenP(spinV(0, lo, w))) < 0.25 && Math.abs(lenP(d) - lenP(spinV(la, lo, w))) > 0.25; }, hint: () => [note([0, -4.0], 'shorter: nearer the axis', 14)] },
  ],
}));

// Which arrow fields stay tangent to the circle?
type TF = 'spin' | 'down' | 'radial' | 'const' | 'spinout' | 'wavy';
const TF_OK: Record<TF, boolean> = { spin: true, down: true, radial: false, const: false, spinout: false, wavy: true };
const tfVec = (f: TF, a: number, sg: number): V2 => {
  const nr = u2(a), t = mulP(perpP(nr), sg), g: V2 = [0, -0.6];
  switch (f) {
    case 'spin': return mulP(t, 0.5);
    case 'down': return subP(g, mulP(nr, dotP(g, nr)));
    case 'radial': return mulP(nr, 0.45);
    case 'const': return mulP(unitP([sg, -1]), 0.45);
    case 'spinout': return addP(mulP(t, 0.42), mulP(nr, 0.3));
    case 'wavy': return mulP(t, 0.55 * Math.cos(2 * a));
  }
};
const tfCard = (f: TF, off: number, sg: number): Scene2 => scene2([-1.95, -1.95, 1.95, 1.95], circ([0, 0], 1.3, 'given', { width: 2 }),
  ...Array.from({ length: 12 }, (_, k): El2 => { const a = off + (2 * PI * k) / 12, p = mulP(u2(a), 1.3), v = tfVec(f, a, sg); return lenP(v) < 0.06 ? pt(p, 'accent', 3) : arr(p, addP(p, v), 'accent', undefined, 2); }));
P.push(defineProbe<{ opts: TF[]; off: number; sg: number }, number[]>({
  id: 'lie.vector-field/pick-tangent-field', concept: 'lie.vector-field', pattern: 'pick-picture', prompt: 'Pick every field tangent to the circle.', difficulty: 2,
  generate: (r) => ({ opts: pickFour(r, ['spin', 'down', 'radial', 'const', 'spinout', 'wavy'] as TF[], (f) => TF_OK[f]), off: r.pick([0, 0.13, 0.26]), sg: r.sign() }),
  scene: () => scene2([-6, -2.8, 6, 2.8], circ([-2.5, 0], 1.9, 'given', { width: 2.5 }), pt([-2.5, 1.9], 'given', 6, 'p'), arr([-2.5, 1.9], [-1.1, 1.9], 'accent', '✓ tangent', 3),
    pt([-4.4, 0], 'given', 6), arr([-4.4, 0], [-5.4, 0.6], 'fixed', '✗ pokes out', 2.5), txt([3, 1.2], 'M = circle', 18), txt([3, 0.2], 'X(p) ∈ T_{p}M', 18)),
  widget: ({ opts, off, sg }) => ({ k: 'pick', options: opts.map((f) => tfCard(f, off, sg)) }),
  truth: ({ opts }) => fitIdx(opts, (f) => TF_OK[f]),
  reveal: ({ opts }) => [truthText([3, -1.4], letters(fitIdx(opts, (f) => TF_OK[f])), 24)],
  hints: () => [
    [ring([-2.5, 1.9], 0.5)],
    [seg([-4.7, 1.9], [-0.3, 1.9], 'hint', 2, true), note([-2.5, 2.4], 'along the circle', 14)],
    [note([3, -0.7], 'length may vary', 15)],
    [arr([-0.6, 0], [0.2, 0], 'hint', 'must be 0', 2.5), note([0.2, -0.6], 'radial part', 14)],
  ],
  misconceptions: [
    { test: (p, { opts }) => p.some((i) => opts[i] === 'const'), hint: () => [note([3, -2.2], 'one fixed arrow pokes out', 14)] },
    { test: (p, { opts }) => opts.some((f, i) => (f === 'down' || f === 'wavy') && !p.includes(i)), hint: () => [note([3, -2.2], 'lengths may change: still tangent', 14)] },
  ],
}));

// ═════════════════════════ lie.integral-curve ═════════════════════════
// Rotation about an axis: the integral curve through p is the circle around that axis.
type RSK = 'truth' | 'mer' | 'other';
type RS = { ax: V3; p: V3; axes: V3[]; kinds: RSK[] };
const RS_CAM: Cam = { az: 0, el: 25 * DEG, R: 3.0, c: [-2.2, -0.3] };
const CARD_CAM: Cam = { az: 0, el: 25 * DEG, R: 1.45, c: [0, 0] };
const n3 = (a: V3): V3 => { const l = Math.hypot(...a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const cr3 = (a: V3, b: V3): V3 => cross(a, b) as V3;
const RS_AXES: V3[] = [[0, 0, 1], [1, 0, 0], [0, 1, 0], n3([1, 0, 1]), n3([0, 1, 1]), n3([1, 1, 0]), n3([0, -1, 1]), n3([1, 0, -1])];
// Axes whose arrow keeps ≥ 0.9 of its length in the globe view (az 0, el 25°): one pointing at the viewer would look like the polar axis.
const RS_AX_SHOWN: V3[] = [[0, 0, 1], [0, 1, 0], n3([0, 1, 1]), n3([0, -1, 1])];
const circAbout = (b: V3, p: V3) => { const c = mul3(b, d3(p, b)), u = add3(p, mul3(c, -1)), v = cr3(b, u); return (s: number): V3 => add3(c, add3(mul3(u, Math.cos(2 * PI * s)), mul3(v, Math.sin(2 * PI * s)))); };
const rsCard = (b: V3, p: V3): Scene2 => scene2([-1.9, -1.8, 1.9, 1.8], circ(CARD_CAM.c, CARD_CAM.R, 'given', { width: 1.8 }), ...latLine(CARD_CAM, 0, 'fixed', 1),
  ...sCurve(CARD_CAM, circAbout(b, p), 64, 'accent', 2.8), pt(prj(CARD_CAM, p), 'given', 6, 'p'));
P.push(defineProbe<RS, number>({
  id: 'lie.integral-curve/rotation-sphere', concept: 'lie.integral-curve', pattern: 'pick-picture', prompt: 'Which curve does p follow?', difficulty: 2,
  generate: (r) => {
    let o: RS = { ax: [0, 0, 1], p: sph(0.3, 0.3), axes: [], kinds: [] };
    for (let t = 0; t < 80; t++) {
      const ax = r.pick(RS_AX_SHOWN), p = sph(r.pick([-20, 0, 20, 35]) * DEG, r.pick([-40, -20, 0, 20, 40]) * DEG);
      if (facing(CARD_CAM, p) < 0.4 || Math.abs(d3(p, ax)) > 0.8) continue;
      const mer = n3(cr3(p, ax)), others = r.shuffle(RS_AXES.filter((b) => Math.abs(d3(b, ax)) < 0.8 && Math.abs(d3(b, mer)) < 0.8 && Math.abs(d3(b, p)) < 0.8));
      if (others.length < 2) continue;
      const b1 = others[0]!, b2 = others.slice(1).find((b) => Math.abs(d3(b, b1)) < 0.8);
      if (!b2) continue;
      const items = r.shuffle([[ax, 'truth'], [mer, 'mer'], [b1, 'other'], [b2, 'other']] as [V3, RSK][]);
      o = { ax, p, axes: items.map((x) => x[0].map(cl) as unknown as V3), kinds: items.map((x) => x[1]) };
      break;
    }
    return o;
  },
  scene: ({ ax, p }) => {
    const pts = range(-60, 60, 30).flatMap((la) => range(-60, 60, 30).map((lo) => sph(la * DEG, lo * DEG))).filter((q) => facing(RS_CAM, q) > 0.2);
    return scene2([-6, -3.8, 6, 3.6], ...globe(RS_CAM, 30), arr(prj(RS_CAM, mul3(ax, -1.3)), prj(RS_CAM, mul3(ax, 1.35)), 'fixed', 'axis', 2),
      ...pts.map((q) => { const v = cr3(ax, q), s = prj(RS_CAM, q); return lenP(prjV(RS_CAM, v)) < 0.05 ? pt(s, 'accent', 3) : arr(s, addP(s, mulP(prjV(RS_CAM, v), 0.32)), 'accent', undefined, 1.8); }),
      pt(prj(RS_CAM, p), 'given', 8, 'p'), txt([3.9, 2.4], 'X turns about', 16, 'accent'), txt([3.9, 1.8], 'the axis', 16, 'accent'));
  },
  widget: ({ axes, p }) => ({ k: 'choice', options: axes.map((b) => rsCard(b, p)) }),
  truth: ({ kinds }) => kinds.indexOf('truth'),
  reveal: ({ ax, p, kinds }) => [...sCurve(RS_CAM, circAbout(ax, p), 80, 'truth', 3), truthText([3.9, -2.6], LET(kinds.indexOf('truth')), 26)],
  hints: ({ ax, p }) => {
    const s = prj(RS_CAM, p), c = mul3(ax, d3(p, ax));
    return [
      [ring(s, 0.45)],
      [arr(s, addP(s, mulP(prjV(RS_CAM, cr3(ax, p)), 0.8)), 'hint', 'X(p)', 3)],
      [note([3.9, 0.6], 'circle ⟂ axis', 16)],
      [seg(prj(RS_CAM, c), s, 'hint', 2.5), mark(prj(RS_CAM, c)), note([3.9, 0], 'centre on axis', 15)],
    ];
  },
  misconceptions: [
    { test: (k, { kinds }) => kinds[k] === 'mer', hint: () => [note([3.9, -1.4], 'that one meets the axis', 14)] },
    { test: (k, { kinds }) => kinds[k] === 'other', hint: () => [note([3.9, -1.4], 'wrong axis: check the tilt', 14)] },
  ],
}));

// Follow the flow for one second (or back one second).
type FlowF = { name: string; F: F2 };
const FLOWS: FlowF[] = [
  { name: 'X = (−y, x)', F: ([x, y]) => [-y, x] },
  { name: 'X = (y, −x)', F: ([x, y]) => [y, -x] },
  { name: 'X = (1, x)', F: ([x]) => [1, x] },
  { name: 'X = (x, −y)', F: ([x, y]) => [x, -y] },
  { name: 'X = (1, −y)', F: ([, y]) => [1, -y] },
];
type FQ = { fi: number; p: V2 };
const FQ_BOX: Box4 = [-6, -3.8, 6, 3.8];
/** A start known to pass the tests below for each field (T = 1). */
const FLOW_FALLBACK: V2[] = [[1.5, 1], [1, 1.5], [-1.5, -1], [0.5, 2], [-2, 1.5]];
const flowOk = (fi: number, p: V2, T: number) => {
  const F = FLOWS[fi]!.F, e = flowEnd(F, p, T);
  return Math.abs(e[0]) <= 2.8 && Math.abs(e[1]) <= 2.8 && lenP(F(p)) >= 0.8 && dst(e, addP(p, mulP(F(p), T))) > 0.3 && dst(e, flowEnd(F, p, -T)) > 0.8;
};
// The field is chosen first (every field equally often), then a start that keeps the path on screen.
const genFlowQ = (r: Rng, T: number): FQ => {
  const fi = r.int(0, FLOWS.length - 1);
  for (let t = 0; t < 80; t++) {
    const p: V2 = [r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]), r.pick([-2, -1.5, -1, -0.5, 0, 0.5, 1, 1.5, 2])];
    if (flowOk(fi, p, T)) return { fi, p };
  }
  return { fi, p: FLOW_FALLBACK[fi]! };
};
// Arrows are drawn uncapped at 0.2 × the velocity, so speed can be read from length everywhere.
const flowScene = ({ fi, p }: FQ, lab: string) => scene2(FQ_BOX, grid(), ...quiver(FLOWS[fi]!.F, gridPts(-3, 3, -3, 3, 1), 'accent', 0.2, 10, 1.6),
  pt(p, 'given', 8, lab), txt([-4.7, 3.2], FLOWS[fi]!.name, 17, 'accent'), txt([-4.7, 2.5], 'arrows ×0.2', 13, 'fixed'));
const flowOff = (F: F2, e: V2): V2 => addP(e, mulP(rotP(unitP(F(e)), 2.2), 0.45));
P.push(defineProbe<FQ, V2>({
  id: 'lie.integral-curve/after-1s', concept: 'lie.integral-curve', pattern: 'place-point', prompt: 'Where is the dot after 1 s?', difficulty: 3,
  generate: (r) => genFlowQ(r, 1),
  scene: (q) => flowScene(q, 't = 0'),
  widget: ({ fi, p }) => ({ k: 'point', start: clP(subP(p, mulP(unitP(FLOWS[fi]!.F(p)), 0.6))), snap: 0.05 }),
  truth: ({ fi, p }) => flowEnd(FLOWS[fi]!.F, p, 1),
  tolerance: 0.3,
  reveal: ({ fi, p }) => [poly(flow(FLOWS[fi]!.F, p, 1), 'truth', 3), truthPoint(flowEnd(FLOWS[fi]!.F, p, 1), 't = 1')],
  hints: ({ fi, p }) => {
    const F = FLOWS[fi]!.F, e = flowEnd(F, p, 1), h = flow(F, p, 0.5);
    return [
      [ring(p, 0.45)],
      [arr(p, addP(p, mulP(unitP(F(p)), 1)), 'hint', undefined, 3), note(addP(p, addP(mulP(unitP(F(p)), 0.5), mulP(perpP(unitP(F(p))), 0.5))), 'leaves this way', 13)],
      [circ(flowOff(F, e), 1.1, 'hint', { width: 2.5, dash: true })],
      [poly(h, 'hint', 3), mark(last(h)), note(addP(last(h), mulP(perpP(unitP(F(last(h)))), -0.45)), 't = ½', 14)],
    ];
  },
  misconceptions: [
    { test: (q, { fi, p }) => dst(q, addP(p, FLOWS[fi]!.F(p))) < 0.35, hint: () => [note([4.7, -3.2], 'arrows turn along the way', 14)] },
    { test: (q, { fi, p }) => dst(q, flowEnd(FLOWS[fi]!.F, p, -1)) < 0.35, hint: () => [note([4.7, -3.2], 'go with the arrows', 14)] },
  ],
}));

// ═════════════════════════ lie.complete-flow ═════════════════════════
// esc: the escape times (in t ∈ [−2, 2]) of the solution from x₀ = 1, drawn as dashed asymptotes in the reveal.
type LF = { f: string; v: (x: number) => number; ok: boolean; esc?: number[] };
const LFS: LF[] = [
  { f: 'ẋ = 1', v: () => 1, ok: true }, { f: 'ẋ = x²', v: (x) => x * x, ok: false, esc: [1] }, { f: 'ẋ = −x', v: (x) => -x, ok: true },
  { f: 'ẋ = x', v: (x) => x, ok: true }, { f: 'ẋ = 1 + x²', v: (x) => 1 + x * x, ok: false, esc: [PI / 4, (-3 * PI) / 4] }, { f: 'ẋ = sin x', v: Math.sin, ok: true },
  { f: 'ẋ = −x³', v: (x) => -(x ** 3), ok: false, esc: [-0.5] }, { f: 'ẋ = x³', v: (x) => x ** 3, ok: false, esc: [0.5] }, { f: 'ẋ = 2 + sin x', v: (x) => 2 + Math.sin(x), ok: true },
];
/** The solution from x₀ = 1 over t ∈ [−2, 2] (RK4), cut where |x| passes 8; drawn as a small t–x inset. */
function lfInset(m: LF, c: V2, role: Role): El2[] {
  const run = (dir: number): V2[] => {
    const out: V2[] = []; let x = 1, t = 0; const h = 0.01 * dir;
    for (let k = 0; k <= 200 && Math.abs(x) <= 8; k++) { out.push([c[0] + 0.6 * t, c[1] + 0.17 * x]); x = rk4((_t, y) => [m.v(y[0]!)], 0, [x], h)[0]!; t += h; }
    return out;
  };
  const back = run(-1).reverse(), fwd = run(1);
  return [seg([c[0] - 1.3, c[1]], [c[0] + 1.3, c[1]], 'fixed', 1), seg([c[0], c[1] - 1.45], [c[0], c[1] + 1.45], 'fixed', 1),
    poly([...back, ...fwd.slice(1)], role, 2.5),
    ...(m.esc ?? []).map((t) => seg([c[0] + 0.6 * t, c[1] - 1.45], [c[0] + 0.6 * t, c[1] + 1.45], role, 1.5, true))];
}
const LF_INSET = (k: number): V2 => [-4.5 + 3 * k, -2.75];

const lfCard = (m: LF): Scene2 => scene2([-2.4, -3.1, 2.4, 3.7], arr([-2.3, 0], [2.3, 0], 'fixed', undefined, 1.2), arr([0, -3.0], [0, 3.0], 'fixed', undefined, 1),
  ...graphOf(m.v, 'given', -2, 2, 3.0, 2.2), ...[-2, -1, 0, 1, 2].map((x): El2 => { const d = Math.max(-0.7, Math.min(0.7, 0.3 * m.v(x))); return Math.abs(d) < 0.04 ? pt([x, 0], 'accent', 4) : arr([x, 0], [x + d, 0], 'accent', undefined, 2.5); }),
  txt([0, 3.4], m.f, 17));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.complete-flow/pick-complete', concept: 'lie.complete-flow', pattern: 'pick-picture', prompt: 'Pick every field whose flow is complete.', difficulty: 3,
  generate: (r) => ({ ids: pickFour(r, LFS.map((_, i) => i), (i) => LFS[i]!.ok) }),
  scene: () => scene2([-6, -4.6, 6, 2.2], arr([-5.6, 0], [5.6, 0], 'given', undefined, 2), txt([5.6, -0.4], 'x', 16), pt([0, 0], 'accent', 8, 'x₀'),
    arr([0.2, 0.6], [3.5, 0.6], 'fixed', 'future', 2), arr([-0.2, 0.6], [-3.5, 0.6], 'fixed', 'past', 2), txt([0, 1.6], 'defined for all t?', 17)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => lfCard(LFS[i]!)) }),
  truth: ({ ids }) => fitIdx(ids, (i) => LFS[i]!.ok),
  // Reveal: each card's solution from x₀ = 1, past and future (t from −2 to 2); dashed lines mark escapes.
  reveal: ({ ids }) => [truthText([0, -1.0], letters(fitIdx(ids, (i) => LFS[i]!.ok)), 24), truthText([0, -4.45], 'x(t) from x₀ = 1, t from −2 to 2', 13),
    ...ids.flatMap((i, k) => [...lfInset(LFS[i]!, LF_INSET(k), 'truth'), txt(addP(LF_INSET(k), [-1.2, -1.2]), LET(k), 15, 'truth')])],
  hints: () => [
    [ring([0, 0], 0.5)],
    [note([0, -0.8], 'finite-time escape?', 15)],
    [...lfInset(LFS[1]!, [0, -3.0], 'hint'), note([2.3, -2.2], 'ẋ = x²: escapes', 14), note([-3.6, -1.25], 'faster than linear: ✗', 14)],
    [note([3.6, -1.25], 'check t < 0 too', 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => LFS[ids[k]!]!.f === 'ẋ = −x³'), hint: () => [note([0, -1.3], 'backward in time it explodes', 14)] },
    { test: (p, { ids }) => ids.some((i, k) => LFS[i]!.f === 'ẋ = x' && !p.includes(k)), hint: () => [note([0, -1.3], 'linear growth never blows up', 14)] },
  ],
}));

// How long does the solution through x₀ live, into the past and the future? Ends past ±3 count as ∞.
type LTC = { f: string; v: (x: number) => number; x0: number; sol: (t: number) => number; lo: number; hi: number };
const LT_INF = 3;
const LT_CASES: LTC[] = [
  ...[-1, 0, 1].map((x0): LTC => { const c = Math.atan(x0); return { f: 'ẋ = 1 + x²', v: (x) => 1 + x * x, x0, sol: (t) => Math.tan(t + c), lo: -PI / 2 - c, hi: PI / 2 - c }; }),
  ...[0.5, 1, 2].map((x0): LTC => ({ f: 'ẋ = x²', v: (x) => x * x, x0, sol: (t) => x0 / (1 - x0 * t), lo: -Infinity, hi: 1 / x0 })),
  { f: 'ẋ = x²', v: (x) => x * x, x0: -1, sol: (t) => -1 / (1 + t), lo: -1, hi: Infinity },
  { f: 'ẋ = −x³', v: (x) => -(x ** 3), x0: 1, sol: (t) => 1 / Math.sqrt(1 + 2 * t), lo: -0.5, hi: Infinity },
  { f: 'ẋ = x³', v: (x) => x ** 3, x0: 1, sol: (t) => 1 / Math.sqrt(1 - 2 * t), lo: -Infinity, hi: 0.5 },
  { f: 'ẋ = x', v: (x) => x, x0: 1, sol: (t) => Math.exp(t), lo: -Infinity, hi: Infinity },
  { f: 'ẋ = −x', v: (x) => -x, x0: -1, sol: (t) => -Math.exp(-t), lo: -Infinity, hi: Infinity },
  { f: 'ẋ = sin x', v: Math.sin, x0: 1, sol: (t) => 2 * Math.atan(Math.tan(0.5) * Math.exp(t)), lo: -Infinity, hi: Infinity },
];
const ltEnd = (t: number) => cl(Math.max(-LT_INF, Math.min(LT_INF, t)));
const ltTruth = (c: LTC): [number, number] => [ltEnd(c.lo), ltEnd(c.hi)];
/** Picture: the t axis (y = 0, where the interval handles sit) with slope marks of ẋ = v(x) above and below. */
const LT_X = 0.75;   // screen height per unit of x
P.push(defineProbe<{ c: number }, [number, number]>({
  id: 'lie.complete-flow/lifetime', concept: 'lie.complete-flow', pattern: 'mark-interval', prompt: 'Mark every time the solution exists.', difficulty: 3,
  generate: (r) => ({ c: r.int(0, LT_CASES.length - 1) }),
  scene: ({ c }) => {
    const C = LT_CASES[c]!;
    return scene2([-4.2, -3.1, 4.2, 3.3],
      { k: 'field', f: ([, y]) => [1, C.v(y / LT_X) * LT_X], step: 0.5, region: [-3, -2.6, 3, 2.6], ticks: true, role: 'fixed' },
      arr([-3.4, 0], [3.5, 0], 'given', undefined, 1.5), seg([0, -2.7], [0, 2.7], 'fixed', 1.2), txt([3.75, -0.3], 't', 15), txt([0.35, 2.9], 'x', 15),
      ...[-3, -2, -1, 1, 2, 3].map((t) => txt([t, -0.3], Math.abs(t) === LT_INF ? (t > 0 ? '∞' : '−∞') : String(t), 12, 'fixed')),
      pt([0, C.x0 * LT_X], 'accent', 8, 'x₀'), txt([-2.6, 2.95], C.f, 18, 'accent'), txt([2.4, 2.95], `x₀ = ${n(C.x0)}`, 16, 'accent'));
  },
  widget: () => ({ k: 'interval', min: -LT_INF, max: LT_INF, step: 0.05 }),
  truth: ({ c }) => ltTruth(LT_CASES[c]!),
  tolerance: 0.1,
  reveal: ({ c }) => {
    const C = LT_CASES[c]!, [a, b] = ltTruth(C);
    return [
      ...graphOf((t) => C.sol(t) * LT_X, 'truth', Math.max(-LT_INF, C.lo + 0.002), Math.min(LT_INF, C.hi - 0.002), 2.7, 3, 160),
      ...[C.lo, C.hi].filter((t) => Number.isFinite(t)).flatMap((t): El2[] => [seg([t, -2.7], [t, 2.7], 'truth', 1.5, true), txt([t, -2.95], `t = ${n(cl(t))}`, 13, 'truth')]),
      { k: 'interval', a, b, y: 0, role: 'truth' },
      ...(Number.isFinite(C.lo) ? [] : [truthText([-3.3, 0.45], '→ −∞', 13)]), ...(Number.isFinite(C.hi) ? [] : [truthText([3.3, 0.45], '→ ∞', 13)]),
    ];
  },
  hints: ({ c }) => {
    const C = LT_CASES[c]!, x0: V2 = [0, C.x0 * LT_X], d = unitP([1, C.v(C.x0) * LT_X]);
    return [
      [ring(x0, 0.4)],
      [nudge(x0, addP(x0, mulP(d, 1.1)), 'future'), nudge(x0, addP(x0, mulP(d, -1.1)), 'past')],
      [note([-2.2, -1.9], Number.isFinite(C.lo) ? 'past: escapes' : 'past: never escapes', 13), note([2.2, -1.9], Number.isFinite(C.hi) ? 'future: escapes' : 'future: never escapes', 13)],
      [...graphOf((t) => C.sol(t) * LT_X, 'hint', Math.max(-LT_INF, C.lo + 0.002), Math.min(LT_INF, C.hi - 0.002), 2.2, 2.5, 160)],
    ];
  },
  misconceptions: [
    { test: ([a, b], { c }) => { const [, hi] = ltTruth(LT_CASES[c]!); return Math.abs(a) <= 0.1 && Math.abs(b - hi) <= 0.15 && hi > 0.2; }, hint: () => [note([0, -2.5], 'run time backward too', 14)] },
    { test: ([a, b], { c }) => { const [lo, hi] = ltTruth(LT_CASES[c]!); return a <= -LT_INF + 0.1 && b >= LT_INF - 0.1 && (lo > -LT_INF || hi < LT_INF); }, hint: () => [note([0, -2.5], 'it escapes in finite time', 14)] },
    { test: ([a, b], { c }) => { const [lo, hi] = ltTruth(LT_CASES[c]!); return lo === -LT_INF && hi === LT_INF && (a > -LT_INF + 0.1 || b < LT_INF - 0.1); }, hint: () => [note([0, -2.5], 'growth like x stays finite', 14)] },
  ],
}));

// ═════════════════════════ lie.lie-derivative ═════════════════════════
// Xf = ⟨df, X⟩ is linear in p for these f and constant X, so Xf < 0 on a half-plane.
type NK = 'neg' | 'pos' | 'rotL' | 'rotR';
type NR = { fi: number; a: number; b: number; opts: NK[] };
const nrLin = ({ fi, a, b }: { fi: number; a: number; b: number }): { c: V2; d: number } =>
  fi === 0 ? { c: [2 * a, 4 * b], d: 0 } : fi === 1 ? { c: [b, a], d: 0 } : { c: [-a, 0], d: b };
/** Clip a convex polygon to s(p) ≤ 0 for an affine s. */
function clipPoly(pts: readonly V2[], s: (p: V2) => number): V2[] {
  const out: V2[] = [];
  pts.forEach((a, k) => {
    const b = pts[(k + 1) % pts.length]!, sa = s(a), sb = s(b);
    if (sa <= 0) out.push(a);
    if ((sa < 0 && sb > 0) || (sa > 0 && sb < 0)) out.push(addP(a, mulP(subP(b, a), sa / (sa - sb))));
  });
  return out;
}
const nrSide = (q: { fi: number; a: number; b: number }, k: NK): ((p: V2) => number) => {
  const { c, d } = nrLin(q), p0 = mulP(c, -d / dotP(c, c)), cr = perpP(c);
  return k === 'neg' ? (p) => dotP(c, p) + d : k === 'pos' ? (p) => -(dotP(c, p) + d) : k === 'rotL' ? (p) => dotP(cr, subP(p, p0)) : (p) => -dotP(cr, subP(p, p0));
};
const LD_BOX: Box4 = [-7.4, -3.5, 7.4, 3.5];
const NR_SQ: V2[] = [[-2.4, -2.4], [2.4, -2.4], [2.4, 2.4], [-2.4, 2.4]];
const nrCard = (q: NR, k: NK): Scene2 => {
  const s = nrSide(q, k), reg = clipPoly(NR_SQ, s), z = clipPoly(clipPoly(NR_SQ, s), (p) => -s(p) - 1e-9);
  return scene2([-2.6, -2.6, 2.6, 2.6], rect(-2.4, -2.4, 2.4, 2.4, 'fixed', 1.2), seg([-2.4, 0], [2.4, 0], 'fixed', 1), seg([0, -2.4], [0, 2.4], 'fixed', 1),
    reg.length > 2 ? poly(reg, 'accent', 1, { closed: true, fill: true, opacity: 0.6 }) : null, z.length > 1 ? poly(z, 'accent', 2.5) : null,
    ...[-2, 2].flatMap((v) => [txt([v, -0.3], String(v), 11, 'fixed'), txt([-0.3, v], String(v), 11, 'fixed')]));
};
P.push(defineProbe<NR, number>({
  id: 'lie.lie-derivative/negative-region', concept: 'lie.lie-derivative', pattern: 'pick-picture', prompt: 'Where is Xf negative?', difficulty: 3,
  generate: (r) => {
    let o = { fi: 0, a: 1, b: 1 };
    for (let t = 0; t < 40; t++) { o = { fi: r.int(0, 2), a: r.pick([-1, 0, 1]), b: r.pick([-1, 0, 1]) }; if ((o.a !== 0 || o.b !== 0) && (o.fi !== 2 || o.a !== 0)) break; }
    return { ...o, opts: r.shuffle(['neg', 'pos', 'rotL', 'rotR'] as NK[]) };
  },
  scene: (q) => { const F = FAMS[q.fi]!; return scene2(LD_BOX, grid(), ...famMap(F), ...famTags(F), ...quiver(() => [q.a, q.b], gridPts(-3, 3, -3, 3, 1.5), 'accent', 0.6, 1, 2.2),
    txt([-5.4, 2.8], F.label, 18), txt([-5.4, 2.0], `X = (${n(q.a)}, ${n(q.b)})`, 17, 'accent')); },
  widget: (q) => ({ k: 'choice', options: q.opts.map((k) => nrCard(q, k)) }),
  truth: ({ opts }) => opts.indexOf('neg'),
  reveal: (q) => { const reg = clipPoly([[-3.5, -3.4], [3.5, -3.4], [3.5, 3.4], [-3.5, 3.4]], nrSide(q, 'neg')); return [poly(reg, 'truth', 2, { closed: true, fill: true, opacity: 0.35 }), truthText([5.4, -1.0], LET(q.opts.indexOf('neg')), 26)]; },
  hints: (q) => {
    const F = FAMS[q.fi]!, s = ([[1, 0], [0, 1], [1, 1], [-1, 0], [0, -1]] as V2[]).find((p) => Math.abs(dotP(F.g(p), [q.a, q.b])) > 1e-9) ?? [1, 0];
    return [
      [box([-5.4, 2.0], 2.8, 0.7)],
      [note([5.4, 2.0], 'f falls along X', 15)],
      [...quiver(F.g, [[-2, -2], [2, -2], [-2, 2], [2, 2], [0, 0], [2, 0], [-2, 0], [0, 2], [0, -2]], 'hint', 0.3, 0.9, 2.2), note([5.4, 1.2], 'hint arrows: ∇f', 14)],
      [mark(s), note([5.4, 0.4], `Xf(${n(s[0])}, ${n(s[1])}) = ${n(cl(dotP(F.g(s), [q.a, q.b])))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (k, { opts }) => opts[k] === 'pos', hint: () => [note([5.4, -2.2], 'there f rises along X', 14)] },
    { test: (k, { opts }) => opts[k] === 'rotL' || opts[k] === 'rotR', hint: () => [note([5.4, -2.2], 'boundary: where Xf = 0', 14)] },
  ],
}));

// Xf at one point for a non-constant field X.
const LXS: FlowF[] = [
  { name: 'X = (−y, x)', F: ([x, y]) => [-y, x] }, { name: 'X = (1, y)', F: ([, y]) => [1, y] },
  { name: 'X = (y, 1)', F: ([, y]) => [y, 1] }, { name: 'X = (x, −y)/2', F: ([x, y]) => [x / 2, -y / 2] },
];
type LV = { fi: number; xi: number; p: V2 };
const lvVal = ({ fi, xi, p }: LV) => cl(dotP(FAMS[fi]!.g(p), LXS[xi]!.F(p)));
P.push(defineProbe<LV, number>({
  id: 'lie.lie-derivative/value', concept: 'lie.lie-derivative', pattern: 'set-value', prompt: 'Set Xf at the point p.', difficulty: 2,
  generate: (r) => {
    let o: LV = { fi: 0, xi: 0, p: [1, 1] };
    for (let t = 0; t < 80; t++) {
      o = { fi: r.int(0, 2), xi: r.int(0, LXS.length - 1), p: [r.int(-2, 2), r.int(-2, 2)] };
      const v = lvVal(o);
      if (Math.abs(v) >= 0.5 && Math.abs(v) <= 8 && lenP(LXS[o.xi]!.F(o.p)) >= 0.5 && Math.abs(v - FAMS[o.fi]!.f(o.p)) > 0.4) break;
    }
    return o;
  },
  scene: (q) => { const F = FAMS[q.fi]!, X = LXS[q.xi]!; return scene2(LD_BOX, grid(), ...famMap(F), ...quiver(X.F, gridPts(-3, 3, -3, 3, 1), 'accent', 0.35, 0.8, 1.6),
    pt(q.p, 'given', 8, 'p'), txt([-5.4, 2.8], F.label, 18), txt([-5.4, 2.0], X.name, 17, 'accent'), txt([-5.4, 1.2], `p = (${q.p[0]}, ${q.p[1]})`, 16)); },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.5, start: 0, display: 'slider' }),
  truth: (q) => lvVal(q),
  // A gauge beside the plot (not an arrow at p, which would read as a field vector).
  live: (_q, v) => [seg([6.6, 0], [6.6, Math.max(-3, Math.min(3, v * 0.3))], 'pred', 4), seg([6.35, 0], [6.85, 0], 'fixed', 2), txt([7.05, 0], '0', 12, 'fixed'), txt([6.6, -3.25], 'Xf', 14, 'fixed')],
  reveal: (q) => { const g = FAMS[q.fi]!.g(q.p), X = LXS[q.xi]!.F(q.p); return [truthText([4.9, -1.0], `${fv(g)}·${fv(X)} = ${n(lvVal(q))}`, 18)]; },
  hints: (q) => {
    const X = LXS[q.xi]!.F(q.p), g = FAMS[q.fi]!.g(q.p);
    return [
      [ring(q.p, 0.45)],
      [arr(q.p, addP(q.p, mulP(X, 0.6)), 'hint', 'X(p)', 3)],
      [arr(q.p, addP(q.p, mulP(unitP(g), 1.2)), 'hint', '∇f', 3), note([5.4, 2.0], lvVal(q) > 0 ? 'Xf > 0' : 'Xf < 0', 16)],
      [note([5.4, 1.2], `X(p) = ${fv(X)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, q) => Math.abs(v - FAMS[q.fi]!.f(q.p)) < 0.26, hint: () => [note([5.4, -2.2], 'a rate, not f(p)', 15)] },
    { test: (v, q) => Math.abs(v + lvVal(q)) < 0.26, hint: () => [note([5.4, -2.2], 'mind the sign', 15)] },
  ],
}));

// ═════════════════════════ lie.vector-field-bracket ═════════════════════════
const VF: Record<string, FlowF> = {
  dx: { name: '∂_x', F: () => [1, 0] }, dy: { name: '∂_y', F: () => [0, 1] }, xdy: { name: 'x∂_y', F: ([x]) => [0, x] }, ydx: { name: 'y∂_x', F: ([, y]) => [y, 0] },
  mxdy: { name: '−x∂_y', F: ([x]) => [0, -x] }, hx2: { name: '½x²∂_y', F: ([x]) => [0, (x * x) / 2] }, xdx: { name: 'x∂_x', F: ([x]) => [x, 0] },
  ydy: { name: 'y∂_y', F: ([, y]) => [0, y] }, rot: { name: '−y∂_x + x∂_y', F: ([x, y]) => [-y, x] }, rad: { name: 'x∂_x + y∂_y', F: ([x, y]) => [x, y] },
  diag: { name: '∂_x + ∂_y', F: () => [1, 1] },
};
const BR_DRAW: [string, string][] = [['dx', 'xdy'], ['dy', 'ydx'], ['dx', 'mxdy'], ['ydx', 'dy'], ['dx', 'hx2'], ['xdy', 'dx'], ['diag', 'xdy'], ['rot', 'dx'], ['xdx', 'dx']];
const BR_BOX: Box4 = [-6.4, -3.6, 6.4, 3.6];
const twoFields = (X: FlowF, Y: FlowF): El2[] => [
  ...quiver(X.F, gridPts(-3, 3, -3, 3, 1), 'accent', 0.4, 0.8, 1.8), ...quiver(Y.F, gridPts(-2.5, 2.5, -2.5, 2.5, 1), 'given', 0.4, 0.8, 1.4),
  txt([-4.9, 2.9], `X = ${X.name}`, 17, 'accent'), txt([-4.9, 2.2], `Y = ${Y.name}`, 17),
];
type BD = { k: number; p: V2 };
const bdXY = ({ k }: BD) => [VF[BR_DRAW[k]![0]]!, VF[BR_DRAW[k]![1]]!] as const;
const bdB = (q: BD) => { const [X, Y] = bdXY(q); return br(X.F, Y.F, q.p); };
P.push(defineProbe<BD, V2>({
  id: 'lie.vector-field-bracket/draw', concept: 'lie.vector-field-bracket', pattern: 'place-vector', prompt: 'Draw the bracket [X, Y] at p.', difficulty: 3,
  generate: (r) => {
    let o: BD = { k: 0, p: [0, 0] };
    for (let t = 0; t < 60; t++) {
      o = { k: r.int(0, BR_DRAW.length - 1), p: [r.int(-2, 2), r.int(-2, 2)] };
      const B = bdB(o), e = addP(o.p, B);
      if (lenP(B) >= 0.5 && Math.abs(e[0]) <= 3.2 && Math.abs(e[1]) <= 3.2 && dst(B, [-0.6, -0.9]) > 0.5) break;
    }
    return o;
  },
  scene: (q) => { const [X, Y] = bdXY(q); return scene2(BR_BOX, grid(), ...twoFields(X, Y), pt(q.p, 'given', 8, 'p'), txt([4.9, 2.9], 'arrows ×0.4', 13, 'fixed')); },
  widget: ({ p }) => ({ k: 'vector', from: p, start: addP(p, [-0.6, -0.9]), snap: 0.05 }),
  truth: (q) => clP(addP(q.p, bdB(q))),
  tolerance: 0.25,
  reveal: (q) => [truthArrow(q.p, addP(q.p, bdB(q)), '[X, Y]'), truthText([4.9, -2.6], `[X, Y] = ${fv(bdB(q))}`, 16)],
  hints: (q) => {
    const [X, Y] = bdXY(q), e = addP(q.p, bdB(q)), q2 = addP(q.p, mulP(unitP(X.F(q.p)), 1));
    return [
      [ring(q.p, 0.45)],
      [note([4.9, 1.6], 'Y changes along X', 15)],
      [circ(addP(e, mulP(rotP(unitP(bdB(q)), 2), 0.35)), 0.95, 'hint', { width: 2.5, dash: true })],
      [arr(q.p, addP(q.p, mulP(Y.F(q.p), 0.7)), 'hint', undefined, 3), arr(q2, addP(q2, mulP(Y.F(q2), 0.7)), 'hint', undefined, 3), mark(q2), note([4.9, 0.9], 'Y here, then there', 14)],
    ];
  },
  misconceptions: [
    { test: (tip, q) => dst(tip, subP(q.p, bdB(q))) < 0.3, hint: () => [note([4.9, -3.2], 'order: X first, then Y', 14)] },
    { test: (tip, q) => dst(tip, q.p) < 0.3, hint: () => [note([4.9, -3.2], 'these fields do not commute', 14)] },
  ],
}));

// Which pairs commute?
const BR_PICK: [string, string][] = [['dx', 'dy'], ['dx', 'ydx'], ['xdx', 'ydy'], ['rot', 'rad'], ['dy', 'xdy'], ['dx', 'xdy'], ['dy', 'ydx'], ['xdx', 'dx'], ['rot', 'dx'], ['xdy', 'ydx'], ['xdx', 'xdy']];
const brZero = ([a, b]: [string, string]) => ([[1, 0.5], [-0.7, 1.3], [0.4, -1.1]] as V2[]).every((p) => lenP(br(VF[a]!.F, VF[b]!.F, p)) < 1e-6);
const pairCard = ([a, b]: [string, string]): Scene2 => scene2([-2.2, -1.3, 2.2, 1.3], txt([0, 0.45], `X = ${VF[a]!.name}`, 18, 'accent'), txt([0, -0.45], `Y = ${VF[b]!.name}`, 18));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.vector-field-bracket/pick-zero', concept: 'lie.vector-field-bracket', pattern: 'pick-picture', prompt: 'Pick every pair with [X, Y] = 0.', difficulty: 3,
  generate: (r) => ({ ids: pickFour(r, BR_PICK.map((_, i) => i), (i) => brZero(BR_PICK[i]!)) }),
  scene: () => scene2([-6, -2.6, 6, 2.6], arr([-4.5, -1.2], [-2.1, -1.2], 'accent', undefined, 2.5), arr([-2.1, -1.2], [-2.1, 1.2], 'given', undefined, 2.5),
    arr([-2.1, 1.2], [-4.5, 1.2], 'accent', undefined, 2.5), arr([-4.5, 1.2], [-4.5, -1.2], 'given', undefined, 2.5), pt([-4.5, -1.2], 'given', 7),
    txt([-3.3, -1.6], 'X', 16, 'accent'), txt([-1.7, 0], 'Y', 16), txt([-3.3, 1.6], '−X', 16, 'accent'), txt([-5.0, 0], '−Y', 16), txt([-4.85, -1.5], 'p', 15),
    txt([2.4, 0.6], 'loop closes', 18), txt([2.4, -0.2], '⇔ [X, Y] = 0', 18)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => pairCard(BR_PICK[i]!)) }),
  truth: ({ ids }) => fitIdx(ids, (i) => brZero(BR_PICK[i]!)),
  reveal: ({ ids }) => [truthText([2.4, -1.4], letters(fitIdx(ids, (i) => brZero(BR_PICK[i]!))), 24)],
  hints: ({ ids }) => {
    const [a, b] = BR_PICK[ids[0]!]!;
    return [
      [ring([-4.5, -1.2], 0.45), note([-3.3, -2.2], 'start = end?', 14)],
      [note([2.4, 2.0], '[X, Y] = X·∇Y − Y·∇X', 15)],
      [note([2.4, 1.4], 'constant fields: ∇ = 0', 14)],
      [note([2.4, -2.2], `A at (1, 1): ${fv(br(VF[a]!.F, VF[b]!.F, [1, 1]))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !brZero(BR_PICK[ids[k]!]!)), hint: () => [note([0, -2.3], 'compute X·∇Y − Y·∇X', 14)] },
    { test: (p, { ids }) => ids.some((i, k) => BR_PICK[i]![0] === 'dy' && BR_PICK[i]![1] === 'xdy' && !p.includes(k)), hint: () => [note([0, -2.3], 'x∂_y is constant along y', 14)] },
    { test: (p, { ids }) => ids.some((i, k) => BR_PICK[i]![0] === 'rot' && BR_PICK[i]![1] === 'rad' && !p.includes(k)), hint: () => [note([0, -2.3], 'spin and swell commute', 14)] },
  ],
}));

// The commutator loop with ε = 1: where does it end?
const BR_LOOP: [string, string][] = [['dx', 'xdy'], ['dy', 'ydx'], ['dx', 'mxdy'], ['ydx', 'dy'], ['rot', 'dx'], ['dx', 'xdx'], ['diag', 'xdy']];
type BL = { k: number; p: V2 };
const blXY = ({ k }: BL) => [VF[BR_LOOP[k]![0]]!, VF[BR_LOOP[k]![1]]!] as const;
const blLoop = (q: BL) => { const [X, Y] = blXY(q); return loop4(X.F, Y.F, q.p, 1); };
P.push(defineProbe<BL, V2>({
  id: 'lie.vector-field-bracket/loop-end', concept: 'lie.vector-field-bracket', pattern: 'place-point', prompt: 'Where does the four-leg loop end?', difficulty: 3,
  generate: (r) => {
    let o: BL = { k: 0, p: [0, 0] };
    for (let t = 0; t < 80; t++) {
      o = { k: r.int(0, BR_LOOP.length - 1), p: [r.int(-2, 1), r.int(-2, 1)] };
      const L = blLoop(o), all = L.legs.flat();
      if (dst(L.end, o.p) >= 0.6 && all.every((q) => Math.abs(q[0]) <= 3.3 && Math.abs(q[1]) <= 3.3)) break;
    }
    return o;
  },
  scene: (q) => { const [X, Y] = blXY(q); return scene2(BR_BOX, grid(), ...twoFields(X, Y), pt(q.p, 'given', 8, 'p'),
    txt([4.9, 2.9], 'X, Y, −X, −Y', 16), txt([4.9, 2.2], 'each for 1 s', 15), txt([4.9, 1.5], 'arrows ×0.4', 13, 'fixed')); },
  widget: ({ p }) => ({ k: 'point', start: p, snap: 0.05 }),
  truth: (q) => blLoop(q).end,
  tolerance: 0.25,
  reveal: (q) => { const L = blLoop(q); return [...L.legs.map((g) => poly(g, 'truth', 2.5)), truthPoint(L.end, 'end')]; },
  hints: (q) => {
    const L = blLoop(q);
    return [
      [ring(q.p, 0.45)],
      [poly(L.legs[0]!, 'hint', 3), mark(last(L.legs[0]!), '1')],
      [poly(L.legs[1]!, 'hint', 3), mark(last(L.legs[1]!), '2')],
      [poly(L.legs[2]!, 'hint', 3), mark(last(L.legs[2]!), '3')],
    ];
  },
  misconceptions: [
    { test: (e, q) => dst(e, q.p) < 0.3, hint: () => [note([4.9, -3.0], 'the loop need not close', 14)] },
    { test: (e, q) => { const [X, Y] = blXY(q); return dst(e, loop4(Y.F, X.F, q.p, 1).end) < 0.3; }, hint: () => [note([4.9, -3.0], 'go along X first', 14)] },
  ],
}));

// ═════════════════════════ lie.push-forward-field ═════════════════════════
// F = diag(a, b). The pushed field at q is F_{*}X at the source point p = F⁻¹(q).
const PF_X: FlowF[] = [{ name: 'X = (−y, x)', F: ([x, y]) => [-y, x] }, { name: 'X = (1, x)', F: ([x]) => [1, x] }, { name: 'X = (y, 1)', F: ([, y]) => [y, 1] }];
const PF_AB: V2[] = [[2, 1], [1, 2], [0.5, 1], [1, 0.5], [2, 0.5], [-1, 1], [1, -1]];
const PFL: V2 = [-4.6, 0], PFR: V2 = [4.6, 0], PFS = 0.35;
type PS = { ab: V2; xi: number; p: V2 };
const psQ = ({ ab, p }: PS): V2 => [ab[0] * p[0], ab[1] * p[1]];
const psW = ({ ab, xi, p }: PS): V2 => { const v = PF_X[xi]!.F(p); return [ab[0] * v[0], ab[1] * v[1]]; };
const fName = ([a, b]: V2) => `F(x, y) = (${a === 1 ? '' : a === -1 ? '−' : n(a)}x, ${b === 1 ? '' : b === -1 ? '−' : n(b)}y)`;
P.push(defineProbe<PS, V2>({
  id: 'lie.push-forward-field/stretch', concept: 'lie.push-forward-field', pattern: 'place-vector', prompt: 'Draw the pushed field F_{*}X at q.', difficulty: 3,
  generate: (r) => {
    let o: PS = { ab: [2, 1], xi: 0, p: [1, 1] };
    for (let t = 0; t < 80; t++) {
      o = { ab: r.pick(PF_AB), xi: r.int(0, PF_X.length - 1), p: [r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]), r.pick([-2, -1, -0.5, 0.5, 1, 2])] };
      const q = psQ(o), w = mulP(psW(o), PFS), X = PF_X[o.xi]!.F;
      if (Math.abs(q[0]) <= 2.5 && Math.abs(q[1]) <= 2.5 && lenP(w) >= 0.35 && Math.abs(q[0] + w[0]) <= 2.9 && Math.abs(q[1] + w[1]) <= 2.9 && dst(q, o.p) > 0.4
        && dst(w, mulP(X(q), PFS)) > 0.3 && dst(w, mulP(X(o.p), PFS)) > 0.3 && dst(w, [-0.6, -0.6]) > 0.35) break;
    }
    return o;
  },
  scene: (o) => {
    const X = PF_X[o.xi]!.F, q = addP(PFR, psQ(o));
    return scene2([-8.4, -3.8, 8.4, 3.8], ...panelGrid(PFL, 3), ...panelGrid(PFR, 3), ...quiver((P2) => X(subP(P2, PFL)), gridPts(-2, 2, -2, 2, 1).map((g) => addP(PFL, g)), 'accent', PFS, 2, 1.8),
      arr([-1.2, 3.3], [1.2, 3.3], 'given', 'F', 2.5), txt([0, 2.6], fName(o.ab), 15), txt([-4.6, -3.45], PF_X[o.xi]!.name, 16, 'accent'), txt([4.6, -3.45], 'N', 16), pt(q, 'given', 8, 'q'));
  },
  widget: (o) => { const q = addP(PFR, psQ(o)); return { k: 'vector', from: q, start: addP(q, [-0.6, -0.6]), snap: 0.05 }; },
  truth: (o) => clP(addP(addP(PFR, psQ(o)), mulP(psW(o), PFS))),
  tolerance: 0.25,
  reveal: (o) => { const q = addP(PFR, psQ(o)); return [truthArrow(q, addP(q, mulP(psW(o), PFS)), 'F_{*}X'), truthPoint(addP(PFL, o.p), 'p')]; },
  hints: (o) => {
    const q = addP(PFR, psQ(o)), p = addP(PFL, o.p), v = mulP(PF_X[o.xi]!.F(o.p), PFS);
    return [
      [ring(q, 0.45)],
      [note([0, -1.0], 'which p lands here?', 14)],
      [ring(p, 0.45), arr(p, addP(p, v), 'hint', 'X(p)', 3)],
      [arr(q, addP(q, v), 'hint', 'stretch this', 2.5)],
    ];
  },
  misconceptions: [
    { test: (tip, o) => dst(tip, addP(addP(PFR, psQ(o)), mulP(PF_X[o.xi]!.F(psQ(o)), PFS))) < 0.25, hint: () => [note([0, -2.2], 'use X at the source', 14)] },
    { test: (tip, o) => dst(tip, addP(addP(PFR, psQ(o)), mulP(PF_X[o.xi]!.F(o.p), PFS))) < 0.25, hint: () => [note([0, -2.2], 'F stretches arrows too', 14)] },
  ],
}));

// The pull-back of a field: (F^{*}Y)(p) = (F_{*})⁻¹ Y(F(p)). Find F(p), read Y there, undo F's stretch.
type PBF = { ab: V2; yi: number; p: V2 };
const pbQ = ({ ab, p }: PBF): V2 => [ab[0] * p[0], ab[1] * p[1]];
const pbW = (o: PBF): V2 => { const y = PF_X[o.yi]!.F(pbQ(o)); return [y[0] / o.ab[0], y[1] / o.ab[1]]; };
const pbName = (s: string) => s.replace('X =', 'Y =');
P.push(defineProbe<PBF, V2>({
  id: 'lie.push-forward-field/pull-back', concept: 'lie.push-forward-field', pattern: 'place-vector', prompt: 'Draw the pulled-back field F^{*}Y at p.', difficulty: 3,
  generate: (r) => {
    let o: PBF = { ab: [2, 1], yi: 0, p: [1, 1] };
    for (let t = 0; t < 120; t++) {
      o = { ab: r.pick(PF_AB), yi: r.int(0, PF_X.length - 1), p: [r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]), r.pick([-2, -1, -0.5, 0.5, 1, 2])] };
      const q = pbQ(o), w = mulP(pbW(o), PFS), Y = PF_X[o.yi]!.F, Yq = Y(q);
      if (Math.abs(q[0]) <= 2.5 && Math.abs(q[1]) <= 2.5 && lenP(w) >= 0.35 && Math.abs(o.p[0] + w[0]) <= 2.9 && Math.abs(o.p[1] + w[1]) <= 2.9 && dst(q, o.p) > 0.4
        && dst(w, mulP(Yq, PFS)) > 0.3 && dst(w, mulP(Y(o.p), PFS)) > 0.3 && dst(w, mulP([o.ab[0] * Yq[0], o.ab[1] * Yq[1]], PFS)) > 0.3 && dst(w, [-0.6, -0.6]) > 0.35) break;
    }
    return o;
  },
  scene: (o) => {
    const Y = PF_X[o.yi]!.F, p = addP(PFL, o.p);
    return scene2([-8.4, -3.8, 8.4, 3.8], ...panelGrid(PFL, 3), ...panelGrid(PFR, 3), ...quiver((P2) => Y(subP(P2, PFR)), gridPts(-2, 2, -2, 2, 1).map((g) => addP(PFR, g)), 'accent', PFS, 2, 1.8),
      arr([-1.2, 3.3], [1.2, 3.3], 'given', 'F', 2.5), txt([0, 2.6], fName(o.ab), 15), txt([4.6, -3.45], pbName(PF_X[o.yi]!.name), 16, 'accent'), txt([-4.6, -3.45], 'M', 16), pt(p, 'given', 8, 'p'));
  },
  widget: (o) => { const p = addP(PFL, o.p); return { k: 'vector', from: p, start: addP(p, [-0.6, -0.6]), snap: 0.05 }; },
  truth: (o) => clP(addP(addP(PFL, o.p), mulP(pbW(o), PFS))),
  tolerance: 0.25,
  reveal: (o) => { const p = addP(PFL, o.p), q = addP(PFR, pbQ(o)); return [truthArrow(p, addP(p, mulP(pbW(o), PFS)), 'F^{*}Y'), truthPoint(q, 'F(p)'), arr(q, addP(q, mulP(PF_X[o.yi]!.F(pbQ(o)), PFS)), 'truth', 'Y(F(p))', 2)]; },
  hints: (o) => {
    const p = addP(PFL, o.p), q = addP(PFR, pbQ(o)), y = mulP(PF_X[o.yi]!.F(pbQ(o)), PFS);
    return [
      [ring(p, 0.45)],
      [note([0, -1.0], 'where does p land?', 14)],
      [ring(q, 0.45), arr(q, addP(q, y), 'hint', 'Y(F(p))', 3)],
      [arr(p, addP(p, y), 'hint', 'undo the stretch', 2.5)],
    ];
  },
  misconceptions: [
    { test: (tip, o) => { const y = PF_X[o.yi]!.F(pbQ(o)); return dst(tip, addP(addP(PFL, o.p), mulP([o.ab[0] * y[0], o.ab[1] * y[1]], PFS))) < 0.25; }, hint: () => [note([0, -2.2], 'pull back: undo F', 14)] },
    { test: (tip, o) => dst(tip, addP(addP(PFL, o.p), mulP(PF_X[o.yi]!.F(o.p), PFS))) < 0.25, hint: () => [note([0, -2.2], 'use Y at F(p)', 14)] },
    { test: (tip, o) => dst(tip, addP(addP(PFL, o.p), mulP(PF_X[o.yi]!.F(pbQ(o)), PFS))) < 0.25, hint: () => [note([0, -2.2], 'F stretches; undo it', 14)] },
  ],
}));

// A turn F = R carries the whole picture: F_{*}X(q) = R·X(R⁻¹q).
type WK = 'ok' | 'turned' | 'moved' | 'orig' | 'rev';
const WP_X: FlowF[] = [{ name: 'X = (y, 0)', F: ([, y]) => [y, 0] }, { name: 'X = (1, y)', F: ([, y]) => [1, y] }, { name: 'X = (1, x)', F: ([x]) => [1, x] }, { name: 'X = (x, 1)', F: ([x]) => [x, 1] }];
type WP = { th: number; xi: number; opts: WK[] };
const wpF = (th: number, X: F2, k: WK): F2 => (q) => {
  const t = th * DEG, back = rotP(q, -t);
  return k === 'ok' ? rotP(X(back), t) : k === 'turned' ? rotP(X(q), t) : k === 'moved' ? X(back) : k === 'orig' ? X(q) : mulP(rotP(X(back), t), -1);
};
const WP_PTS = gridPts(-2, 2, -2, 2, 1);
const sameField = (A: F2, B: F2) => WP_PTS.every((p) => dst(A(p), B(p)) < 0.3);
const wpCard = (F: F2): Scene2 => scene2([-2.6, -2.6, 2.6, 2.6], rect(-2.5, -2.5, 2.5, 2.5, 'fixed', 1.2), pt([0, 0], 'given', 4), ...quiver(F, gridPts(-1.6, 1.6, -1.6, 1.6, 1.6), 'accent', 0.5, 1.3, 2.4));
const WL: V2 = [-4.4, 0], WR: V2 = [4.4, 0], WA: V2 = [1, 1];
P.push(defineProbe<WP, number>({
  id: 'lie.push-forward-field/whirlpool', concept: 'lie.push-forward-field', pattern: 'pick-picture', prompt: 'Which picture shows F_{*}X?', difficulty: 3,
  generate: (r) => {
    let o: WP = { th: 90, xi: 0, opts: ['ok', 'turned', 'moved', 'orig'] };
    for (let t = 0; t < 40; t++) {
      const th = r.pick([90, -90, 180]), xi = r.int(0, WP_X.length - 1), X = WP_X[xi]!.F, chosen: WK[] = ['ok'];
      for (const k of r.shuffle(['turned', 'moved', 'orig', 'rev'] as WK[])) if (chosen.length < 4 && chosen.every((c) => !sameField(wpF(th, X, c), wpF(th, X, k)))) chosen.push(k);
      o = { th, xi, opts: r.shuffle(chosen) };
      if (chosen.length === 4) break;
    }
    return o;
  },
  scene: ({ th, xi }) => scene2([-7.6, -3.6, 7.6, 3.6], rect(WL[0] - 2.8, -2.8, WL[0] + 2.8, 2.8, 'fixed', 1.2), rect(WR[0] - 2.8, -2.8, WR[0] + 2.8, 2.8, 'fixed', 1.2),
    pt(WL, 'given', 4), pt(WR, 'given', 4), ...quiver((P2) => WP_X[xi]!.F(subP(P2, WL)), WP_PTS.map((g) => addP(WL, g)), 'accent', 0.35, 0.9, 1.8),
    txt([WL[0], 3.2], WP_X[xi]!.name, 16, 'accent'), txt([WR[0], 3.2], 'N', 16), txt([WR[0], 0.6], '?', 30, 'fixed'),
    ...arcArrow([0, 0], 0.7, th > 0 ? -PI / 2 : PI / 2, th > 0 ? -PI / 2 + th * DEG : PI / 2 + th * DEG, 'given', 2.2), txt([0, 1.2], `F: turn ${n(th)}°`, 15)),
  widget: ({ th, xi, opts }) => ({ k: 'choice', options: opts.map((k) => wpCard(wpF(th, WP_X[xi]!.F, k))) }),
  truth: ({ opts }) => opts.indexOf('ok'),
  reveal: ({ th, xi, opts }) => [...quiver((P2) => wpF(th, WP_X[xi]!.F, 'ok')(subP(P2, WR)), WP_PTS.map((g) => addP(WR, g)), 'truth', 0.35, 0.9, 1.8), truthText([0, -1.4], LET(opts.indexOf('ok')), 26)],
  hints: ({ th, xi }) => {
    const a = addP(WL, WA), qa = addP(WR, rotP(WA, th * DEG)), v = mulP(rotP(WP_X[xi]!.F(WA), th * DEG), 0.35);
    return [
      [ring(a, 0.4)],
      [note([0, -2.0], 'everything turns', 15)],
      [ring(qa, 0.4), note(addP(qa, [0, 0.6]), 'a lands here', 13)],
      [arr(qa, addP(qa, v), 'hint', undefined, 3)],
    ];
  },
  misconceptions: [
    { test: (k, { opts }) => opts[k] === 'turned', hint: () => [note([0, -2.9], 'the bases move too', 14)] },
    { test: (k, { opts }) => opts[k] === 'moved', hint: () => [note([0, -2.9], 'arrows turn as well', 14)] },
    { test: (k, { opts }) => opts[k] === 'orig', hint: () => [note([0, -2.9], 'F changes the field', 14)] },
    { test: (k, { opts }) => opts[k] === 'rev', hint: () => [note([0, -2.9], 'turn, do not flip', 14)] },
  ],
}));

// ═════════════════════════ lie.bracket-naturality ═════════════════════════
// F_{*}[X, Y] = [F_{*}X, F_{*}Y]: for a turn, the bracket arrow just turns with the picture.
type RB = { th: number; k: number; p: V2 };
const RBL: V2 = [-4.6, 0], RBR: V2 = [4.6, 0];
const rbB = ({ k, p }: RB) => br(VF[BR_DRAW[k]![0]]!.F, VF[BR_DRAW[k]![1]]!.F, p);
const rbQ = ({ th, p }: RB) => clP(rotP(p, th * DEG));
const rbW = (o: RB) => clP(rotP(rbB(o), o.th * DEG));
/** The pushed field F_{*}X on N for the turn F: (F_{*}X)(q) = R·X(R⁻¹q), in N-panel coordinates. */
const rbPush = (X: F2, th: number): F2 => (q) => rotP(X(rotP(q, -th * DEG)), th * DEG);
P.push(defineProbe<RB, V2>({
  id: 'lie.bracket-naturality/rotate-bracket', concept: 'lie.bracket-naturality', pattern: 'place-vector', prompt: 'Draw [F_{*}X, F_{*}Y] at F(p).', difficulty: 3,
  generate: (r) => {
    let o: RB = { th: 90, k: 0, p: [1, 0] };
    for (let t = 0; t < 80; t++) {
      o = { th: r.pick([90, -90, 180, 45]), k: r.int(0, BR_DRAW.length - 1), p: [r.int(-2, 2), r.int(-2, 2)] };
      const B = rbB(o), q = rbQ(o), w = rbW(o);
      if (lenP(o.p) > 0 && lenP(B) >= 0.6 && lenP(B) <= 2 && [o.p, addP(o.p, B), q, addP(q, w)].every((z) => Math.abs(z[0]) <= 2.8 && Math.abs(z[1]) <= 2.8) && dst(w, B) > 0.5 && dst(w, [-0.6, -0.9]) > 0.4) break;
    }
    return o;
  },
  scene: (o) => {
    const [a, b] = BR_DRAW[o.k]!, p = addP(RBL, o.p), q = addP(RBR, rbQ(o));
    const FX = rbPush(VF[a]!.F, o.th), FY = rbPush(VF[b]!.F, o.th), pts = gridPts(-2.5, 2.5, -2.5, 2.5, 1);
    return scene2([-8.4, -3.8, 8.4, 3.8], ...panelGrid(RBL, 3), ...panelGrid(RBR, 3),
      ...quiver((z) => FX(subP(z, RBR)), pts.map((g) => addP(RBR, g)), 'accent', 0.3, 0.6, 1.4), ...quiver((z) => FY(subP(z, RBR)), pts.map((g) => addP(RBR, addP(g, [0.12, 0.12]))), 'fixed', 0.3, 0.6, 1.4),
      pt(p, 'given', 7, 'p'), arr(p, addP(p, rbB(o)), 'accent', '[X, Y]', 3),
      txt([-4.6, -3.45], `X = ${VF[a]!.name},  Y = ${VF[b]!.name}`, 15), pt(q, 'given', 7, 'F(p)'), txt([4.6, -3.45], 'N: F_{*}X, F_{*}Y', 15),
      ...arcArrow([0, 1.6], 0.6, -PI / 2, -PI / 2 + o.th * DEG, 'given', 2.2), txt([0, 2.7], `F: turn ${n(o.th)}°`, 15));
  },
  widget: (o) => { const q = addP(RBR, rbQ(o)); return { k: 'vector', from: q, start: addP(q, [-0.6, -0.9]), snap: 0.05 }; },
  truth: (o) => clP(addP(addP(RBR, rbQ(o)), rbW(o))),
  tolerance: 0.25,
  // Both routes: push the bracket (R·[X, Y](p)) and bracket the pushed fields at F(p). They land on the same arrow.
  reveal: (o) => {
    const [a, b] = BR_DRAW[o.k]!, q = addP(RBR, rbQ(o)), w = rbW(o), u = br(rbPush(VF[a]!.F, o.th), rbPush(VF[b]!.F, o.th), rbQ(o));
    return [truthArrow(q, addP(q, w)), arr(addP(q, mulP(perpP(unitP(w)), 0.08)), addP(addP(q, u), mulP(perpP(unitP(w)), 0.08)), 'truth', undefined, 2),
      truthText([2.2, 3.45], 'bracket, then push', 13), truthText([3.75, 3.45], '=', 15), truthText([5.3, 3.45], 'push, then bracket', 13)];
  },
  hints: (o) => {
    const q = addP(RBR, rbQ(o)), B = rbB(o);
    return [
      [ring(q, 0.45)],
      [note([0, -1.2], 'F_{*} keeps brackets', 15)],
      [arr(q, addP(q, B), 'hint', undefined, 2.5), note(addP(q, addP(mulP(B, 0.6), mulP(perpP(unitP(B)), -0.5 * Math.sign(o.th)))), 'turn this', 13)],
      [arr(q, addP(q, rotP(B, (o.th * DEG) / 2)), 'hint', undefined, 2.5), note(addP(q, mulP(rotP(B, (o.th * DEG) / 2), 1.35)), 'halfway', 13)],
    ];
  },
  misconceptions: [
    { test: (tip, o) => dst(tip, addP(addP(RBR, rbQ(o)), rbB(o))) < 0.25, hint: () => [note([0, -2.4], 'F turns arrows too', 14)] },
    { test: (tip, o) => dst(tip, subP(addP(RBR, rbQ(o)), rbW(o))) < 0.25, hint: () => [note([0, -2.4], 'keep the order X, Y', 14)] },
  ],
}));

// For F = diag(a, b) and a constant bracket c, the answer field is the constant J·c.
type PK = 'ok' | 'unp' | 'rev' | 'pull' | 'side';
const BR_CONST: [string, string][] = [['dx', 'xdy'], ['dy', 'ydx'], ['dx', 'mxdy'], ['ydx', 'dy'], ['diag', 'xdy']];
type PR = { k: number; ab: V2; opts: PK[] };
const prC = ({ k }: { k: number }) => br(VF[BR_CONST[k]![0]]!.F, VF[BR_CONST[k]![1]]!.F, [0.3, 0.7]);
const prVec = (o: { k: number; ab: V2 }, kind: PK): V2 => {
  const c = prC(o), [a, b] = o.ab;
  return kind === 'ok' ? [a * c[0], b * c[1]] : kind === 'unp' ? c : kind === 'rev' ? [-a * c[0], -b * c[1]] : kind === 'pull' ? [c[0] / a, c[1] / b] : [-a * c[1], b * c[0]];
};
const constCard = (v: V2): Scene2 => scene2([-2.3, -2.3, 2.3, 2.3], rect(-2.2, -2.2, 2.2, 2.2, 'fixed', 1.2),
  ...range(-2, 2).flatMap((k): El2[] => [{ ...seg([k, -2.2], [k, 2.2], 'fixed', 0.6), opacity: 0.5 }, { ...seg([-2.2, k], [2.2, k], 'fixed', 0.6), opacity: 0.5 }]),
  ...gridPts(-1, 1, -1, 1, 2).map((g) => arr(subP(g, mulP(v, 0.375)), addP(g, mulP(v, 0.375)), 'accent', undefined, 2.4)));
P.push(defineProbe<PR, number>({
  id: 'lie.bracket-naturality/pick-result', concept: 'lie.bracket-naturality', pattern: 'pick-picture', prompt: 'Which field is [F_{*}X, F_{*}Y]?', difficulty: 3,
  generate: (r) => {
    let o: PR = { k: 0, ab: [2, 1], opts: ['ok', 'unp', 'rev', 'side'] };
    for (let t = 0; t < 60; t++) {
      const k = r.int(0, BR_CONST.length - 1), ab = r.pick([[2, 1], [1, 2], [2, 0.5], [0.5, 2], [-1, 2], [2, -1]] as V2[]), chosen: PK[] = ['ok'];
      for (const kind of r.shuffle(['unp', 'rev', 'pull', 'side'] as PK[])) if (chosen.length < 4 && chosen.every((c) => dst(prVec({ k, ab }, c), prVec({ k, ab }, kind)) > 0.4)) chosen.push(kind);
      o = { k, ab, opts: r.shuffle(chosen) };
      if (chosen.length === 4) break;
    }
    return o;
  },
  scene: (o) => {
    const [a, b] = BR_CONST[o.k]!, X = VF[a]!, Y = VF[b]!, L: V2 = [-4.4, 0];
    return scene2([-7.6, -3.6, 7.6, 3.6], rect(L[0] - 2.8, -2.8, L[0] + 2.8, 2.8, 'fixed', 1.2), rect(1.6, -2.8, 7.2, 2.8, 'fixed', 1.2),
      ...quiver((P2) => X.F(subP(P2, L)), WP_PTS.map((g) => addP(L, g)), 'accent', 0.35, 0.8, 1.8), ...quiver((P2) => Y.F(subP(P2, L)), gridPts(-1.5, 1.5, -1.5, 1.5, 1).map((g) => addP(L, g)), 'given', 0.35, 0.8, 1.4),
      txt([L[0] - 1.2, 3.2], `X = ${X.name}`, 16, 'accent'), txt([L[0] + 1.3, 3.2], `Y = ${Y.name}`, 16), arr([-1.1, 0], [1.1, 0], 'given', 'F', 2.5),
      txt([4.4, 3.2], fName(o.ab), 15), txt([4.4, 0], '?', 30, 'fixed'));
  },
  widget: (o) => ({ k: 'choice', options: o.opts.map((kind) => constCard(prVec(o, kind))) }),
  truth: ({ opts }) => opts.indexOf('ok'),
  reveal: (o) => { const c = prC(o), w = prVec(o, 'ok');
    return [...quiver(() => w, gridPts(2.9, 5.9, -1.5, 1.5, 1.5), 'truth', 0.4, 1.2, 2.2), truthText([0, -1.4], LET(o.opts.indexOf('ok')), 26),
      { ...arr([4.4, -2.35], addP([4.4, -2.35], mulP(c, Math.min(0.4, 1.2 / lenP(c)))), 'truth', undefined, 3), dash: true }, truthText([4.4, -3.2], 'dashed: [X, Y] before F', 13)]; },
  hints: (o) => [
    [box([-4.4, 3.2], 5, 0.7)],
    [note([0, 1.4], 'bracket, then push', 14)],
    [note([0, -1.4], 'F_{*} keeps brackets', 14)],
    [...quiver(() => prC(o), [[-5.4, -1.5], [-3.4, -1.5], [-5.4, 1.5], [-3.4, 1.5]], 'hint', 0.6, 1.2, 3), note([-4.4, -3.25], 'hint arrows: [X, Y]', 14)],
  ],
  misconceptions: [
    { test: (k, { opts }) => opts[k] === 'unp', hint: () => [note([0, -2.9], 'push it through F', 14)] },
    { test: (k, { opts }) => opts[k] === 'rev', hint: () => [note([0, -2.9], 'keep the order', 14)] },
    { test: (k, { opts }) => opts[k] === 'pull', hint: () => [note([0, -2.9], 'F_{*} pushes forward', 14)] },
    { test: (k, { opts }) => opts[k] === 'side', hint: () => [note([0, -2.9], 'stretch, do not turn', 14)] },
  ],
}));

// ═════════════════════════ lie.lie-algebra ═════════════════════════
// ℝ³ with the cross product: the Jacobi identity says the three nested brackets cancel.
type JC = { X: V3; Y: V3; Z: V3 };
const jcT = ({ X, Y, Z }: JC): [V3, V3, V3] => [cr3(X, cr3(Y, Z)), cr3(Y, cr3(Z, X)), cr3(Z, cr3(X, Y))];
const t3 = (at: V3, text: string, role: Role = 'given', size = 14): El3 => ({ k: 'text3', at, text, role, size });
const axes3 = (L = 3.2): El3[] => [
  ...([[1, 0, 0], [0, 1, 0], [0, 0, 1]] as V3[]).map((e): El3 => ({ k: 'arrow3', from: mul3(e, -L), to: mul3(e, L), role: 'fixed', width: 1.5 })),
  t3([L + 0.3, 0, 0], 'x', 'fixed'), t3([0, L + 0.3, 0], 'y', 'fixed'), t3([0, 0, L + 0.3], 'z', 'fixed'),
];
const drop3 = (p: V3, role: Role = 'fixed'): El3[] => [{ k: 'segment3', a: p, b: [p[0], p[1], 0], role, width: 1 }, { k: 'point3', at: [p[0], p[1], 0], role, size: 0.04 }];
const fv3 = (v: V3) => `(${v.map((x) => n(cl(x))).join(', ')})`;
const V3_VIEW = { distance: 13, target: [0, 0, 0.2] as V3, yaw: -0.75, pitch: 0.42 };
const JC_VIEW = { distance: 14, target: [0, 0, 0.2] as V3, yaw: -0.75, pitch: 0.6 };
P.push(defineProbe<JC, V3>({
  id: 'lie.lie-algebra/jacobi', concept: 'lie.lie-algebra', pattern: 'place-point', prompt: 'Place the tip of [Z, [X, Y]].', difficulty: 3,
  generate: (r) => {
    let o: JC = { X: [1, 0, 0], Y: [0, 1, 0], Z: [1, 1, 1] };
    for (let t = 0; t < 120; t++) {
      const e = () => r.pick([-1, 0, 1]);
      o = { X: [e(), e(), 1], Y: [e(), 1, e()], Z: [1, e(), e()] };
      const [T1, T2, T3] = jcT(o), S = add3(T1, T2);
      if ([T1, T2, T3].every((v) => Math.hypot(...v) >= 1 && v.every((x) => Math.abs(x) <= 3)) && Math.hypot(...cr3(T1, T2)) > 0.5 && Math.hypot(...add3(T3, mul3(S, -1))) > 1
        && Math.hypot(...add3(T3, T1)) > 1 && Math.hypot(...cr3(o.X, o.Y)) >= 1) break;
    }
    return o;
  },
  // X, Y, Z are shown (thin) so [Z, [X, Y]] = Z × (X × Y) can be built; the given term [X, [Y, Z]] lets the Jacobi sum check it.
  scene: (o) => { const [T1] = jcT(o); return scene3([{ k: 'floor', size: 8, step: 1 }, ...axes3(),
    ...(['X', 'Y', 'Z'] as const).flatMap((nm): El3[] => [{ k: 'arrow3', from: [0, 0, 0], to: o[nm], role: 'fixed', width: 2 }, t3(add3(mul3(o[nm], 1.12), [0, 0, 0.3]), `${nm} ${fv3(o[nm])}`, 'given', 13)]),
    { k: 'arrow3', from: [0, 0, 0], to: T1, role: 'accent', width: 3 }, t3(add3(T1, [0, 0, 0.35]), `[X, [Y, Z]] ${fv3(T1)}`, 'accent'), ...drop3(T1),
    t3([3.2, -3.2, 0.2], 'bracket = cross product', 'given', 15)], JC_VIEW); },
  widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.5 }),
  truth: (o) => jcT(o)[2].map(cl) as unknown as V3,
  tolerance: 0.3,
  // The three terms head to tail close a triangle: T1 from O, T2 from its tip, T3 back to O.
  reveal: (o) => { const [T1, T2, T3] = jcT(o), S = add3(T1, T2);
    return [{ k: 'arrow3', from: [0, 0, 0], to: T3, role: 'truth', width: 3 }, { k: 'point3', at: T3, role: 'truth', size: 0.1 }, t3(add3(T3, [0, 0, -0.4]), fv3(T3), 'truth'), ...drop3(T3, 'truth'),
      { k: 'arrow3', from: T1, to: S, role: 'truth', width: 2 }, { k: 'arrow3', from: S, to: [0, 0, 0], role: 'truth', width: 2 }, t3(add3(mul3(S, 0.5), [0, 0, 0.4]), 'sum = 0', 'truth')]; },
  hints: (o) => {
    const [, T2] = jcT(o), XY = cr3(o.X, o.Y);
    return [
      [ring3([0, 0, 0], 0.3)],
      [note3([-3, 3, 1.5], 'Jacobi: sum = 0')],
      [{ k: 'arrow3', from: [0, 0, 0], to: XY, role: 'hint', width: 2.5 }, note3(add3(XY, [0, 0, 0.35]), `X × Y ${fv3(XY)}`)],
      [{ k: 'arrow3', from: [0, 0, 0], to: T2, role: 'hint', width: 2.5 }, note3(add3(T2, [0, 0, 0.35]), `[Y, [Z, X]] ${fv3(T2)}`)],
    ];
  },
  misconceptions: [
    { test: (q, o) => Math.hypot(...add3(q as V3, jcT(o)[0])) < 0.3, hint: () => [note3([0, 0, -1.2], 'compute Z × (X × Y)')] },
    { test: (q, o) => Math.hypot(...add3(q as V3, jcT(o)[2])) < 0.3, hint: () => [note3([0, 0, -1.2], 'order: Z first')] },
    { test: (q, o) => { const [T1, T2] = jcT(o); return Math.hypot(...add3(q as V3, mul3(add3(T1, T2), -1))) < 0.3; }, hint: () => [note3([0, 0, -1.2], 'the sum must cancel')] },
  ],
}));

// Which operations are skew: swapping the inputs flips the sign?
type SKC = { f: string; sub: string; ok: boolean };
const SKS: SKC[] = [
  { f: 'a × b', sub: 'vectors in ℝ³', ok: true }, { f: 'AB − BA', sub: 'square matrices', ok: true }, { f: '[V₁, V₂]', sub: 'vector fields', ok: true },
  { f: 'a · b', sub: 'dot product', ok: false }, { f: 'AB', sub: 'square matrices', ok: false }, { f: 'a + b', sub: 'vectors', ok: false }, { f: 'AB + BA', sub: 'square matrices', ok: false },
];
const skCard = (s: SKC): Scene2 => scene2([-2.2, -1.4, 2.2, 1.4], txt([0, 0.3], s.f, 26), txt([0, -0.8], s.sub, 13, 'fixed'));
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.lie-algebra/skew', concept: 'lie.lie-algebra', pattern: 'pick-picture', prompt: 'Pick every bracket with [b, a] = −[a, b].', difficulty: 2,
  generate: (r) => ({ ids: pickFour(r, SKS.map((_, i) => i), (i) => SKS[i]!.ok) }),
  scene: () => scene2([-6, -2.8, 6, 2.8], arr([-3, 0], [-1, -0.8], 'given', 'a', 2.5), arr([-3, 0], [-4.4, -1.1], 'given', 'b', 2.5), arr([-3, 0], [-3, 2.2], 'accent', 'a × b', 3),
    txt([2.6, 1.0], 'swap test:', 18), txt([2.6, 0.2], '[b, a] = −[a, b]?', 18)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => skCard(SKS[i]!)) }),
  truth: ({ ids }) => fitIdx(ids, (i) => SKS[i]!.ok),
  reveal: ({ ids }) => [truthText([2.6, -1.4], letters(fitIdx(ids, (i) => SKS[i]!.ok)), 24)],
  hints: () => [
    [note([2.6, 2.0], 'swap the inputs', 15)],
    [note([2.6, -0.6], 'sign must flip', 15)],
    [note([2.6, -2.2], 'symmetric: no flip', 15)],
    [arr([-3, 0], [-3, -2.2], 'hint', 'b × a', 3)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => SKS[ids[k]!]!.f === 'a · b'), hint: () => [note([0, -2.5], 'a · b = b · a', 15)] },
    { test: (p, { ids }) => p.some((k) => SKS[ids[k]!]!.f === 'AB'), hint: () => [note([0, -2.5], 'BA ≠ −AB in general', 15)] },
    { test: (p, { ids }) => ids.some((i, k) => SKS[i]!.f === '[V₁, V₂]' && !p.includes(k)), hint: () => [note([0, -2.5], 'brackets of fields are skew', 14)] },
  ],
}));

// ═════════════════════════ lie.lie-subalgebra ═════════════════════════
// Twists (ω, v) with [(ω₁, v₁), (ω₂, v₂)] = (ω₁ × ω₂, ω₁ × v₂ − ω₂ × v₁).
type Tw = [number, number, number, number, number, number];
const TW: Record<string, Tw> = { tx: [1, 0, 0, 0, 0, 0], ty: [0, 1, 0, 0, 0, 0], tz: [0, 0, 1, 0, 0, 0], sx: [0, 0, 0, 1, 0, 0], sy: [0, 0, 0, 0, 1, 0], sz: [0, 0, 0, 0, 0, 1] };
const twBr = (a: Tw, b: Tw): Tw => { const w1: V3 = [a[0], a[1], a[2]], v1: V3 = [a[3], a[4], a[5]], w2: V3 = [b[0], b[1], b[2]], v2: V3 = [b[3], b[4], b[5]];
  const w = cr3(w1, w2), v = add3(cr3(w1, v2), mul3(cr3(w2, v1), -1)); return [...w, ...v] as Tw; };
const TSETS: string[][] = [['tz'], ['sx', 'sy'], ['tz', 'sx', 'sy'], ['tz', 'sz'], ['sx', 'sy', 'sz'], ['tz', 'sx'], ['tx', 'ty'], ['tx', 'sy'], ['tz', 'sx', 'sz']];
const twClosed = (s: string[]) => { const G = s.map((k) => TW[k]!), B = G.flatMap((a) => G.map((b) => twBr(a, b))); return rank([...G, ...B], 1e-6) === rank(G, 1e-6); };
const twLine = (s: string[], kind: 't' | 's') => { const ax = s.filter((k) => k[0] === kind).map((k) => k[1]!); return ax.length ? `${kind === 't' ? 'turn' : 'slide'} ${ax.join(', ')}` : ''; };
const TW_KEYS = ['tx', 'ty', 'tz', 'sx', 'sy', 'sz'];
/** Name of a twist that is ± one basis motion ('−slide y'), as on the cards. */
const twName = (t: Tw) => { const j = t.findIndex((x) => Math.abs(x) > 1e-9); if (j < 0) return '0'; const k = TW_KEYS[j]!; return `${t[j]! < 0 ? '−' : ''}${k[0] === 't' ? 'turn' : 'slide'} ${k[1]}`; };
/** For a set that is not closed: the first bracket of two of its members that leaves their span. */
const twEscape = (s: string[]): string | null => {
  const G = s.map((k) => TW[k]!), r0 = rank(G, 1e-6);
  for (const a of s) for (const b of s) { const B = twBr(TW[a]!, TW[b]!); if (rank([...G, B], 1e-6) > r0) return `[${twName(TW[a]!)}, ${twName(TW[b]!)}] = ${twName(B)}`; }
  return null;
};
const twCard = (s: string[]): Scene2 => scene2([-2.2, -1.4, 2.2, 1.4], twLine(s, 't') ? txt([0, twLine(s, 's') ? 0.45 : 0], twLine(s, 't'), 20, 'accent') : null,
  twLine(s, 's') ? txt([0, twLine(s, 't') ? -0.45 : 0], twLine(s, 's'), 20) : null);
P.push(defineProbe<{ ids: number[] }, number[]>({
  id: 'lie.lie-subalgebra/pick-closed', concept: 'lie.lie-subalgebra', pattern: 'pick-picture', prompt: 'Pick every set closed under the bracket.', difficulty: 3,
  generate: (r) => ({ ids: pickFour(r, TSETS.map((_, i) => i), (i) => twClosed(TSETS[i]!)) }),
  scene: () => scene2([-6, -2.8, 6, 2.8], arr([-4.6, -1.4], [-2.4, -1.4], 'fixed', 'x', 1.5), arr([-4.6, -1.4], [-3.5, -0.5], 'fixed', 'y', 1.5), arr([-4.6, -1.4], [-4.6, 0.9], 'fixed', 'z', 1.5),
    ...arcArrow([-4.6, 1.35], 0.4, -PI / 2, PI, 'accent', 2.2), txt([-3.7, 1.9], 'turn z', 15, 'accent'), arr([-4.0, -2.2], [-2.6, -2.2], 'given', undefined, 3), txt([-1.9, -2.2], 'slide x', 15),
    txt([3, 1.2], 'turn = rotation', 16, 'accent'), txt([3, 0.4], 'slide = translation', 16)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((i) => twCard(TSETS[i]!)) }),
  truth: ({ ids }) => fitIdx(ids, (i) => twClosed(TSETS[i]!)),
  // Under the letters: for every set that is not closed, the bracket that escapes it.
  reveal: ({ ids }) => [truthText([3, -0.35], letters(fitIdx(ids, (i) => twClosed(TSETS[i]!))), 24),
    ...ids.map((i, k) => ({ k, e: twEscape(TSETS[i]!) })).filter((x) => x.e).map((x, j) => truthText([3, -1.05 - 0.6 * j], `${LET(x.k)}: ${x.e}`, 14))],
  hints: ({ ids }) => {
    const k = ids.findIndex((i) => !twClosed(TSETS[i]!));
    return [
      [note([3, 2.2], 'bracket each pair', 15)],
      [note([3, -0.4], 'stay inside the span', 14)],
      [note([3, -1.8], '[turn x, turn y] = turn z', 14)],
      [note([3, -2.5], `${LET(k)}: ${twEscape(TSETS[ids[k]!]!)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((k) => !twClosed(TSETS[ids[k]!]!)), hint: () => [note([-2, 2.4], 'a bracket leaves the set', 14)] },
    { test: (p, { ids }) => ids.some((i, k) => TSETS[i]!.every((s) => s[0] === 's') && !p.includes(k)), hint: () => [note([-2, 2.4], 'slides commute: always closed', 14)] },
  ],
}));

// Two rotation axes in the floor: their bracket points out of it.
type CO = { w1: V3; w2: V3 };
const pn = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
// Looking down at 0.8 rad, floor arrows keep ≥ 70% of their length on screen and never stand up like a z arrow.
const CO_VIEW = { distance: 13, target: [0, 0, 0.2] as V3, yaw: -0.75, pitch: 0.8 };
/** Fraction of a vector's length that survives projection in a view (camera along yaw/pitch). */
const shown = (v: V3, vw: { yaw: number; pitch: number }) => {
  const d: V3 = [Math.cos(vw.pitch) * Math.cos(vw.yaw), Math.cos(vw.pitch) * Math.sin(vw.yaw), Math.sin(vw.pitch)], L = Math.hypot(...v);
  return L ? Math.hypot(...add3(v, mul3(d, -d3(v, d)))) / L : 1;
};
P.push(defineProbe<CO, V3>({
  id: 'lie.lie-subalgebra/cross-out', concept: 'lie.lie-subalgebra', pattern: 'place-point', prompt: 'Place the tip of ω₁ × ω₂.', difficulty: 2,
  generate: (r) => {
    let o: CO = { w1: [1, 0, 0], w2: [0, 1, 0] };
    for (let t = 0; t < 60; t++) {
      o = { w1: [r.int(-2, 2), r.int(-2, 2), 0], w2: [r.int(-2, 2), r.int(-2, 2), 0] };
      const k = cr3(o.w1, o.w2)[2];
      if (k !== 0 && Math.abs(k) <= 3 && Math.hypot(...o.w1) >= 1 && Math.hypot(...o.w2) >= 1 && shown(o.w1, CO_VIEW) >= 0.6 && shown(o.w2, CO_VIEW) >= 0.6) break;
    }
    return o;
  },
  scene: ({ w1, w2 }) => scene3([{ k: 'floor', size: 8, step: 1 }, ...axes3(), { k: 'plane3', point: [0, 0, 0], normal: [0, 0, 1], size: 3, role: 'accent', opacity: 0.12 },
    { k: 'arrow3', from: [0, 0, 0], to: w1, role: 'accent', width: 3 }, t3(add3(mul3(w1, 1.15), [0, 0, 0.3]), `ω₁ ${fv3(w1)}`, 'accent'),
    { k: 'arrow3', from: [0, 0, 0], to: w2, role: 'given', width: 3 }, t3(add3(mul3(w2, 1.15), [0, 0, 0.3]), `ω₂ ${fv3(w2)}`),
    t3([2.6, -2.6, 0.2], 'span{ω₁, ω₂}', 'accent')], CO_VIEW),
  widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.5 }),
  truth: ({ w1, w2 }) => cr3(w1, w2).map(cl) as unknown as V3,
  tolerance: 0.3,
  reveal: ({ w1, w2 }) => { const c = cr3(w1, w2); return [{ k: 'arrow3', from: [0, 0, 0], to: c, role: 'truth', width: 4 }, { k: 'point3', at: c, role: 'truth', size: 0.1 }, t3(add3(c, [0.5, 0.5, 0.2]), fv3(c), 'truth')]; },
  hints: ({ w1, w2 }) => [
    [ring3([0, 0, 0], 0.3)],
    [note3([2.5, -2.5, 2.0], 'right-hand rule')],
    [{ k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 7, role: 'hint', solid: true }, note3([0.3, 0.3, 2.6], 'leaves the floor')],
    [note3([2.4, 2.4, 1.2], `z: ${pn(w1[0])}·${pn(w2[1])} − ${pn(w1[1])}·${pn(w2[0])}`)],
  ],
  misconceptions: [
    { test: (q) => Math.abs(q[2]) < 0.3, hint: () => [note3([0, 0, -2], 'cross is ⟂ to both')] },
    { test: (q, { w1, w2 }) => Math.abs(q[2] + cr3(w1, w2)[2]) < 0.3 && Math.hypot(q[0], q[1]) < 0.3, hint: () => [note3([0, 0, -2], 'mind the order: ω₁ first')] },
  ],
}));

// ═════════════════════════ lie.vector-fields-algebra ═════════════════════════
// The bracket of fields is bilinear and skew: rewrite each expression as k·[X, Y].
const SBC: { s: string; k: number; h4: string }[] = [
  { s: '[Y, X]', k: -1, h4: 'swap X and Y' }, { s: '[2X, Y]', k: 2, h4: 'pull the 2 out' }, { s: '[X, −Y]', k: -1, h4: 'pull the − out' },
  { s: '[−X, 2Y]', k: -2, h4: 'pull out −1, 2' }, { s: '[X + Y, Y]', k: 1, h4: 'split: [X,Y] + [Y,Y]' }, { s: '[Y, X + Y]', k: -1, h4: 'split: [Y,X] + [Y,Y]' },
];
type SB = { B: V2; ci: number; p: V2 };
const sbStart = ({ B, p }: SB): V2 => clP(addP(p, mulP(perpP(unitP(B)), 1)));
P.push(defineProbe<SB, V2>({
  id: 'lie.vector-fields-algebra/skew-bilinear', concept: 'lie.vector-fields-algebra', pattern: 'place-vector', prompt: 'Draw the new bracket at p.', difficulty: 2,
  promptFor: ({ ci }) => `Draw ${SBC[ci]!.s} at p.`,
  generate: (r) => {
    let o: SB = { B: [1, 0.5], ci: 0, p: [0, 0] };
    for (let t = 0; t < 60; t++) {
      o = { B: r.pick([[1.5, 0.5], [-0.5, 1.5], [1, -1], [1, 1.5], [-1.5, -0.5], [1.5, 0], [0, -1.5]] as V2[]), ci: r.int(0, SBC.length - 1), p: [r.int(-1, 1), r.int(-1, 1)] };
      const e = addP(o.p, mulP(o.B, SBC[o.ci]!.k));
      if (Math.abs(e[0]) <= 3.2 && Math.abs(e[1]) <= 3.1 && Math.abs(o.p[0] + o.B[0]) <= 3.2 && Math.abs(o.p[1] + o.B[1]) <= 3.1) break;
    }
    return o;
  },
  scene: ({ B, ci, p }) => scene2([-6, -3.6, 6, 3.6], grid(), pt(p, 'given', 7, 'p'), arr(p, addP(p, B), 'accent', '[X, Y]', 3),
    txt([-4.6, 3.0], '[X, Y] given', 16, 'accent'), txt([4.4, 3.0], `${SBC[ci]!.s} = ?`, 20)),
  widget: (o) => ({ k: 'vector', from: o.p, start: sbStart(o), snap: 0.05 }),
  truth: ({ B, ci, p }) => clP(addP(p, mulP(B, SBC[ci]!.k))),
  tolerance: 0.25,
  reveal: ({ B, ci, p }) => [truthArrow(p, addP(p, mulP(B, SBC[ci]!.k)), SBC[ci]!.s)],
  hints: ({ B, ci, p }) => [
    [ring(p, 0.45)],
    [note([4.4, 2.3], 'skew and bilinear', 15)],
    [seg(addP(p, mulP(unitP(B), -3)), addP(p, mulP(unitP(B), 3)), 'hint', 2.5, true)],
    [note([4.4, -3.0], SBC[ci]!.h4, 16)],
  ],
  misconceptions: [
    { test: (tip, { B, ci, p }) => SBC[ci]!.k !== 1 && dst(tip, addP(p, B)) < 0.25, hint: () => [note([-4.2, -3.0], 'swap or scale changes it', 14)] },
    { test: (tip, { B, ci, p }) => dst(tip, addP(p, mulP(B, -SBC[ci]!.k))) < 0.25, hint: () => [note([-4.2, -3.0], 'check the sign', 14)] },
    { test: (tip, { B, ci, p }) => Math.abs(SBC[ci]!.k) === 2 && dst(tip, addP(p, mulP(B, Math.sign(SBC[ci]!.k)))) < 0.25, hint: () => [note([-4.2, -3.0], 'scaling scales the bracket', 14)] },
  ],
}));

// span{∂x, x∂x, x²∂x} is closed; [xⁱ∂x, xʲ∂x] = (j − i)x^{i+j−1}∂x.
const MONO = ['∂_x', 'x∂_x', 'x²∂_x', 'x³∂_x'];
const SUPS = ['', '', '²', '³', '⁴', '⁵'];
const ndRes = ([i, j]: [number, number]) => { const c = j - i, d = i + j - 1; return `${c === 1 ? '' : c === -1 ? '−' : n(c)}${d === 0 ? '' : d === 1 ? 'x' : 'x' + SUPS[d]}∂_x`; };
const ND_IN: [number, number][] = [[0, 1], [0, 2], [1, 2], [0, 3], [1, 0], [2, 0], [2, 1], [3, 0]];
const ND_OUT: [number, number][] = [[1, 3], [2, 3], [3, 1], [3, 2]];
P.push(defineProbe<{ pairs: [number, number][]; out: number }, number>({
  id: 'lie.vector-fields-algebra/new-direction', concept: 'lie.vector-fields-algebra', pattern: 'pick-picture', prompt: 'Which bracket leaves this span?', difficulty: 3,
  generate: (r) => {
    const ins = r.shuffle([...ND_IN]).slice(0, 3), out = r.pick(ND_OUT), all = r.shuffle([...ins, out]);
    return { pairs: all, out: all.indexOf(out) };
  },
  scene: () => scene2([-6, -2.8, 6, 2.8], txt([0, 2.4], 'span{∂_x, x∂_x, x²∂_x}', 18, 'accent'),
    ...[0, 1, 2].flatMap((d, row): El2[] => { const y = 1.1 - 1.3 * row; return [seg([-3.8, y], [3.8, y], 'fixed', 1.2), txt([-4.8, y], MONO[d]!, 17),
      ...[-3, -1.5, 0, 1.5, 3].map((x): El2 => { const v = 0.3 * (x / 1.5) ** d; return Math.abs(v) < 0.02 ? pt([x, y], 'accent', 4) : arr([x, y], [x + v, y], 'accent', undefined, 2.2); })]; })),
  widget: ({ pairs }) => ({ k: 'choice', options: pairs.map(([i, j]) => fcard(`[${MONO[i]}, ${MONO[j]}]`, 20)) }),
  truth: ({ out }) => out,
  reveal: ({ pairs, out }) => [truthText([-4.4, -2.2], `${LET(out)}: ${ndRes(pairs[out]!)}`, 20)],
  hints: ({ pairs }) => [
    [note([0, -2.1], 'compute each bracket', 14)],
    [note([4.6, 2.4], '[f∂_x, g∂_x] = (fg′ − f′g)∂_x', 14)],
    [note([-4.6, 2.4], 'degree above 2 leaves', 14)],
    [note([4.6, -2.1], `A = ${ndRes(pairs[0]!)}`, 15)],
  ],
  misconceptions: [
    { test: (k, { pairs }) => pairs[k]!.includes(3) && pairs[k]!.includes(0), hint: () => [note([0, -2.6], 'the x³ gets differentiated', 14)] },
    { test: (k, { pairs, out }) => k !== out && !pairs[k]!.includes(3), hint: () => [note([0, -2.6], 'its degree stays ≤ 2', 14)] },
  ],
}));

// Bracketing again and again with x^q∂_x: [x^q∂_x, xʲ∂_x] = (j − q)x^(j+q−1)∂_x, so starting from x^s∂_x (s ≠ q) the degree
// climbs by q − 1 every time and never comes back: the fields on the line do not fit in any finite span.
type NC = { q: number; s: number; k: number };
const ncSup = (d: number) => String(d).split('').map((c) => '⁰¹²³⁴⁵⁶⁷⁸⁹'[Number(c)]).join('');
const ncDeg = ({ q, s }: NC, m: number) => s + m * (q - 1);
const ncCoef = (o: NC, m: number) => { let c = 1; for (let j = 0; j < m; j++) c *= ncDeg(o, j) - o.q; return c; };   // coefficient after m brackets
const ncMono = (d: number, c = 1) => `${c === 1 ? '' : c}${d === 0 ? '' : d === 1 ? 'x' : 'x' + ncSup(d)}∂_x`;
const ncRow = (d: number, y: number, role: Role): El2[] => [seg([-3.8, y], [3.8, y], 'fixed', 1.2),
  ...[-3, -1.5, 0, 1.5, 3].map((x): El2 => { const v = Math.max(-0.6, Math.min(0.6, 0.3 * (x / 1.5) ** d)); return Math.abs(v) < 0.02 ? pt([x, y], role, 4) : arr([x, y], [x + v, y], role, undefined, 2.2); })];
const NC_Y = (row: number) => 2.5 - 0.9 * row;
P.push(defineProbe<NC, number>({
  id: 'lie.vector-fields-algebra/never-closes', concept: 'lie.vector-fields-algebra', pattern: 'count', prompt: 'What degree after these brackets?', difficulty: 3,
  promptFor: ({ k }) => `Degree after ${k} brackets with the violet field?`,
  generate: (r) => { const [q, s] = r.pick([[2, 3], [2, 3], [2, 4], [3, 4]] as [number, number][]); return { q, s, k: r.pick([2, 3, 4]) }; },
  scene: (o) => scene2([-6, -3.2, 6, 3.2],
    ...ncRow(o.q, NC_Y(0), 'accent'), txt([-4.9, NC_Y(0)], ncMono(o.q), 17, 'accent'),
    ...ncRow(o.s, NC_Y(1), 'given'), txt([-4.9, NC_Y(1)], ncMono(o.s), 17),
    ...range(1, o.k).flatMap((m): El2[] => [seg([-3.8, NC_Y(1 + m)], [3.8, NC_Y(1 + m)], 'fixed', 1.2, true), txt([-5.5, NC_Y(1 + m)], '?', 18, 'fixed'),
      txt([4.9, NC_Y(1 + m)], `[${ncMono(o.q)}, row ${m - 1}]`, 13, 'fixed')]),
    txt([4.9, NC_Y(1)], 'row 0', 13, 'fixed')),
  widget: () => ({ k: 'count', max: 14, start: 0 }),
  truth: (o) => ncDeg(o, o.k),
  reveal: (o) => [...range(1, o.k).flatMap((m): El2[] => [...ncRow(ncDeg(o, m), NC_Y(1 + m), 'truth'), txt([-4.5, NC_Y(1 + m)], ncMono(ncDeg(o, m), ncCoef(o, m)), 15, 'truth')]),
    truthText([0, NC_Y(1 + o.k) - 0.55], `degree ${ncDeg(o, o.k)}: never stops`, 15)],
  hints: (o) => [
    [box([-4.9, (NC_Y(0) + NC_Y(1)) / 2], 1.5, 1.8)],
    [note([0, -2.95], '[f∂_x, g∂_x] = (fg′ − f′g)∂_x', 14)],
    [...ncRow(ncDeg(o, 1), NC_Y(2), 'hint'), note([-4.5, NC_Y(2)], ncMono(ncDeg(o, 1), ncCoef(o, 1)), 15)],
    [note([2.2, NC_Y(1 + o.k) - 0.4], `degree +${o.q - 1} per bracket`, 13)],
  ],
  misconceptions: [
    { test: (v, o) => v === o.s, hint: () => [note([0, -2.95], 'each bracket raises it', 14)] },
    { test: (v, o) => v === ncDeg(o, 1), hint: () => [note([0, -2.95], 'bracket again: still new', 14)] },
    { test: (v, o) => o.q === 3 && v === o.s + o.k, hint: () => [note([0, -2.95], 'x³ raises it by two', 14)] },
    { test: (v, o) => v >= 1 && v < o.s, hint: () => [note([0, -2.95], 'the degree only rises', 14)] },
  ],
}));
