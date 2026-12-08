// Nonholonomic systems, part 2: bracket algebra (skew, Jacobi, scaled fields, brackets as
// derivations), distributions and their dimension, involutivity and closure, Lie algebras,
// integrability, integral surfaces, Frobenius and foliations, one-forms and constraints,
// building the allowed fields, the Pfaffian test, and controllability / reachable sets.
// Pictures: plane fields in R³ are drawn either in 3D or as small oblique patches (z up);
// given rates / fields that matter are violet (accent); the learner's prediction is red.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, bracket, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, n, DEG,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Rng,
} from '../kit.ts';
import { homog, rotY, rotZ, rank, cross, norm, normalize, dot, mulV, type Mat } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
const D = DEG;
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: readonly number[]): V2 => [cl(p[0]!), cl(p[1]!)];
const clP3 = (p: readonly number[]): V3 => [cl(p[0]!), cl(p[1]!), cl(p[2]!)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const dst = (a: readonly number[], b: readonly number[]) => Math.hypot(...a.map((x, i) => x - b[i]!));
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const perpP = (a: V2): V2 => [-a[1], a[0]];
const u2 = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const add3 = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub3 = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul3 = (a: V3, s: number): V3 => [a[0] * s, a[1] * s, a[2] * s];
/** Vector as "(a, b, c)". */
const vs = (v: readonly number[]) => `(${v.map((x) => n(cl(x))).join(', ')})`;

// ── vector fields and brackets (numerical, exact enough for the polynomial / trig fields used here) ──
type Vn = number[];
type Fld = (q: Vn) => Vn;
const HH = 1e-4;
const jacN = (f: Fld, q: Vn): number[][] => {
  const cols = q.map((_, j) => { const a = [...q], b = [...q]; a[j]! += HH; b[j]! -= HH; const fa = f(a), fb = f(b); return fa.map((x, i) => (x - fb[i]!) / (2 * HH)); });
  return cols[0]!.map((_, i) => cols.map((c) => c[i]!));
};
/** [f, g](q) = (∂g/∂q) f − (∂f/∂q) g. */
const brk = (f: Fld, g: Fld): Fld => (q) => { const a = mulV(jacN(g, q), f(q)), b = mulV(jacN(f, q), g(q)); return a.map((x, i) => x - b[i]!); };
/** Rank of a set of column vectors (tolerant of finite-difference noise). */
const rankOf = (vecs: Vn[]) => rank(vecs[0]!.map((_, i) => vecs.map((v) => v[i]!)), 1e-6);

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 3): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', fill = false, width = 2, closed = false, dash = false): El2 => ({ k: 'polyline', pts, closed, fill, role, width, ...(dash ? { dash } : {}) });
const circ = (c: V2, r: number, role: Role = 'given', fill = false, dash = false): El2 => ({ k: 'circle', c, r, role, ...(fill ? { fill } : {}), ...(dash ? { dash } : {}) });
const rectPts = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, dash = false): El2 => poly(rectPts(x0, y0, x1, y1), role, fill, 2, true, dash);
const grid = (labels = 2): El2 => ({ k: 'grid', step: 1, labels, role: 'fixed' });
const fieldEl = (f: (p: V2) => V2, role: Role = 'fixed', step = 1, scale?: number, region?: readonly [number, number, number, number], opacity?: number): El2 =>
  ({ k: 'field', f, step, role, ...(scale ? { scale } : {}), ...(region ? { region } : {}), ...(opacity !== undefined ? { opacity } : {}) });
const card = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 26, role: Role = 'given', sub?: string): Scene2 =>
  card([-2.2, -1.2, 2.2, 1.2], txt([0, sub ? 0.25 : 0], s, role, size), sub ? txt([0, -0.7], sub, 'fixed', 14) : null);
/** Clip a polyline to a box; returns the inside runs. */
function clipRuns(pts: V2[], [x0, y0, x1, y1]: readonly [number, number, number, number]): V2[][] {
  const out: V2[][] = []; let run: V2[] = [];
  for (const p of pts) {
    if (p[0] >= x0 && p[0] <= x1 && p[1] >= y0 && p[1] <= y1 && Number.isFinite(p[0]) && Number.isFinite(p[1])) run.push(clP(p));
    else { if (run.length > 1) out.push(run); run = []; }
  }
  if (run.length > 1) out.push(run);
  return out;
}
const curvePts = (f: (s: number) => V2, a: number, b: number, k: number): V2[] => Array.from({ length: k + 1 }, (_, i) => f(a + ((b - a) * i) / k));

// ── oblique pictures of R³ (z up) on a 2D page ──
interface Cam { az: number; el: number; o: V2; s: number }
const CAM: Cam = { az: 28, el: 22, o: [0, 0], s: 1 };
const prj = (p: V3, c: Cam = CAM): V2 => {
  const a = c.az * D, e = c.el * D;
  const e1: V3 = [-Math.sin(a), Math.cos(a), 0], e2: V3 = [-Math.sin(e) * Math.cos(a), -Math.sin(e) * Math.sin(a), Math.cos(e)];
  return clP([c.o[0] + c.s * dot(p, e1), c.o[1] + c.s * dot(p, e2)]);
};
/** Small square patch of the plane spanned by u, v at q (Gram–Schmidt so it looks square). */
function patch(q: V3, u: Vn, v: Vn, s: number, c: Cam, role: Role = 'given', fill = true): El2 {
  const e1 = normalize(u); const w = v.map((x, i) => x - dot(v, e1) * e1[i]!); const e2 = normalize(w);
  const P3 = (a: number, b: number): V3 => [q[0] + s * (a * e1[0]! + b * e2[0]!), q[1] + s * (a * e1[1]! + b * e2[1]!), q[2] + s * (a * e1[2]! + b * e2[2]!)];
  return { ...poly([P3(-1, -1), P3(1, -1), P3(1, 1), P3(-1, 1)].map((p) => prj(p, c)), role, fill, 1.5, true), opacity: fill ? 0.75 : 1 };
}
/** Axis arrows x, y, z for an oblique picture. */
const axes3 = (c: Cam, L = 1.2, at: V3 = [0, 0, 0]): El2[] => (['x', 'y', 'z'] as const).map((ax, k): El2 => {
  const d: V3 = [k === 0 ? L : 0, k === 1 ? L : 0, k === 2 ? L : 0];
  return { k: 'arrow', from: prj(at, c), to: prj(add3(at, d), c), role: ax, width: 2, label: ax };
});
/** A plane field (two spanning fields) drawn as patches at sample points. */
const PATCH_PTS: V3[] = [[-1, -1, 0], [-1, 1, 0], [1, -1, 0], [1, 1, 0], [0, 0, 0], [-1, 0, 0], [1, 0, 0]];
const planeField = (g1: Fld, g2: Fld, c: Cam, role: Role = 'given', s = 0.32, pts: V3[] = PATCH_PTS): El2[] =>
  pts.map((q) => patch(q, g1([...q]), g2([...q]), s, c, role));
/** A line field (one spanning field) drawn as short segments. */
const lineField = (g: Fld, c: Cam, role: Role = 'given', s = 0.4, pts: V3[] = PATCH_PTS): El2[] =>
  pts.map((q) => { const u = normalize(g([...q])); return seg(prj(add3(q, mul3(u as unknown as V3, -s)), c), prj(add3(q, mul3(u as unknown as V3, s)), c), role, 2.5); });

// 3D (three.js) helpers
const t3 = (at: V3, text: string, role: Role = 'given', size = 15): El3 => ({ k: 'text3', at, text, role, size });
const a3 = (from: V3, to: V3, role: Role = 'given', label?: string, width = 3): El3 => ({ k: 'arrow3', from, to, role, width, ...(label ? { label } : {}) });
const p3 = (at: V3, role: Role = 'given', label?: string, size = 0.07): El3 => ({ k: 'point3', at, role, size, ...(label ? { label } : {}) });
/** A small square of the plane spanned by u, v at q, as a closed 3D path. */
function patch3(q: V3, u: Vn, v: Vn, s: number, role: Role = 'given', width = 2): El3 {
  const e1 = normalize(u); const w = v.map((x, i) => x - dot(v, e1) * e1[i]!); const e2 = normalize(w);
  const P3 = (a: number, b: number): V3 => clP3([q[0] + s * (a * e1[0]! + b * e2[0]!), q[1] + s * (a * e1[1]! + b * e2[1]!), q[2] + s * (a * e1[2]! + b * e2[2]!)]);
  return { k: 'path3', pts: [P3(-1, -1), P3(1, -1), P3(1, 1), P3(-1, 1)], closed: true, role, width };
}
const normal3 = (u: Vn, v: Vn): V3 => clP3(normalize(cross(u, v)));

// ── little machines for system pictures ──
/** A wheel seen from above at c, heading t (deg). */
const wheelTop = (c: V2, t: number, role: Role = 'given', L = 0.55, W = 0.16): El2 => {
  const h = u2(t), s = perpP(h);
  return poly([addP(addP(c, mulP(h, L)), mulP(s, W)), addP(addP(c, mulP(h, L)), mulP(s, -W)), addP(addP(c, mulP(h, -L)), mulP(s, -W)), addP(addP(c, mulP(h, -L)), mulP(s, W))], role, true, 2, true);
};
/** A car seen from above: reference point c (rear axle), heading t, steering phi (deg). */
function carTop(c: V2, t: number, phi: number, role: Role = 'given', L = 1.2): El2[] {
  const h = u2(t), s = perpP(h), W = 0.45;
  const corner = (a: number, b: number) => addP(addP(c, mulP(h, a)), mulP(s, b));
  const front = addP(c, mulP(h, L));
  return [
    { ...poly([corner(-0.35, W), corner(L + 0.35, W), corner(L + 0.35, -W), corner(-0.35, -W)], role, false, 2, true) },
    wheelTop(addP(c, mulP(s, W)), t, role, 0.22, 0.07), wheelTop(addP(c, mulP(s, -W)), t, role, 0.22, 0.07),
    wheelTop(addP(front, mulP(s, W)), t + phi, role, 0.22, 0.07), wheelTop(addP(front, mulP(s, -W)), t + phi, role, 0.22, 0.07),
  ];
}
/** A curved arrow on a circle about c from a0 to a1 (degrees), head at a1. */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(16, Math.abs(a1 - a0) * 0.3);
  return [{ k: 'arc', c, r, a0: Math.min(a0, back) * D, a1: Math.max(a0, back) * D, role },
    { k: 'arrow', from: addP(c, mulP(u2(back), r)), to: addP(c, mulP(u2(a1), r)), role, width: 2.5, ...(label ? { label } : {}) }];
};

void rotY; void norm; void mark; void sub3; void dst; void unitP; void bracket;

/** Light grid drawn only inside a box (so side panels stay clean), with a few axis numbers. */
function gridBox(x0: number, y0: number, x1: number, y1: number, every = 2): El2[] {
  const out: El2[] = [];
  for (let x = Math.ceil(x0); x <= x1; x++) out.push({ ...seg([x, y0], [x, y1], 'fixed', x === 0 ? 1.6 : 0.8), opacity: x === 0 ? 0.9 : 0.5 });
  for (let y = Math.ceil(y0); y <= y1; y++) out.push({ ...seg([x0, y], [x1, y], 'fixed', y === 0 ? 1.6 : 0.8), opacity: y === 0 ? 0.9 : 0.5 });
  for (let x = Math.ceil(x0); x <= x1; x++) if (x !== 0 && x % every === 0) out.push(txt([x, -0.3], n(x), 'fixed', 12));
  for (let y = Math.ceil(y0); y <= y1; y++) if (y !== 0 && y % every === 0) out.push(txt([-0.3, y], n(y), 'fixed', 12));
  return out;
}
/** "a x + b y + c" with tidy signs. */
function lin(terms: [number, string][], c = 0): string {
  let s = '';
  for (const [k, v] of terms) {
    if (k === 0) continue;
    const mag = Math.abs(k) === 1 ? v : `${n(Math.abs(k))}${v}`;
    s += s ? (k > 0 ? ` + ${mag}` : ` − ${mag}`) : (k > 0 ? mag : `−${mag}`);
  }
  if (c !== 0) s += s ? (c > 0 ? ` + ${n(Math.abs(c))}` : ` − ${n(Math.abs(c))}`) : n(c);
  return s || '0';
}

// ═════════════ bracket skew-symmetry ═════════════
P.push(defineProbe<{ q: V2; fq: V2; gq: V2; v: V2 }, V2>({
  id: 'nonholonomic.bracket-skew/swap-arrow', concept: 'nonholonomic.bracket-skew', pattern: 'place-vector',
  prompt: 'Drag the arrow for [g, f].', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 400; k++) {
      const A = [[r.int(-1, 1), r.int(-1, 1)], [r.int(-1, 1), r.int(-1, 1)]], B = [[r.int(-1, 1), r.int(-1, 1)], [r.int(-1, 1), r.int(-1, 1)]];
      const a = [r.int(-1, 1), r.int(-1, 1)], b = [r.int(-1, 1), r.int(-1, 1)], q: V2 = [r.int(-1, 1), r.int(-1, 1)];
      const fq = clP(mulV(A, q).map((x, i) => x + a[i]!)), gq = clP(mulV(B, q).map((x, i) => x + b[i]!));
      const v = clP(mulV(B, fq).map((x, i) => x - mulV(A, gq)[i]!));
      const ok = lenP(v) >= 1 && lenP(v) <= 2.3 && lenP(fq) >= 0.9 && lenP(fq) <= 2.2 && lenP(gq) >= 0.9 && lenP(gq) <= 2.2
        && Math.abs(fq[0] * gq[1] - fq[1] * gq[0]) > 0.5 && Math.max(Math.abs(q[0] - v[0]), Math.abs(q[1] - v[1]), Math.abs(q[0] + v[0]), Math.abs(q[1] + v[1])) <= 3.2;
      if (ok) return { q, fq, gq, v };
    }
    return { q: [1, 0], fq: [1, 0], gq: [0, 1], v: [0, 1] };
  },
  scene: ({ q, fq, gq, v }) => scene2([-6.5, -3.5, 6.5, 3.5], grid(2),
    arr(q, addP(q, fq), 'given', 'f', 2.5), arr(q, addP(q, gq), 'given', 'g', 2.5),
    arr(q, addP(q, v), 'accent', '[f, g]', 3.5), pt(q, 'given', 'q', 7)),
  widget: ({ q }) => ({ k: 'vector', from: q, snap: 0.5 }),
  truth: ({ q, v }) => clP(subP(q, v)),
  reveal: ({ q, v }) => [truthArrow(q, clP(subP(q, v)), '[g, f]')],
  hints: ({ q, v }) => [
    [ring(addP(q, v), 0.45), note([-4.6, 3], 'given: [f, g]')],
    [note([-4.6, 2.4], 'swap f ↔ g')],
    [seg(clP(addP(q, mulP(v, -1.7))), clP(addP(q, mulP(v, 1.7))), 'hint', 1.6, true)],
    [circ(q, lenP(v), 'hint', false, true), note([4.6, 3], 'same length')],
  ],
  misconceptions: [
    { test: (p, { q, v }) => dst(p, addP(q, v)) < 0.3, hint: () => [note([4.6, -3], 'swapping flips the sign')] },
    { test: (p, { q }) => dst(p, q) < 0.3, hint: () => [note([4.6, -3], 'only [f, f] is zero')] },
  ],
}));

/** Fields with exact flows for the f, f, −f, −f loop. */
const FLOWS: { name: string; f: (p: V2) => V2; phi: (p: V2, t: number) => V2; tau: number }[] = [
  { name: 'f = (1, x/2)', f: ([x]) => [1, x / 2], phi: ([x, y], t) => [x + t, y + 0.5 * (x * t + (t * t) / 2)], tau: 1.1 },
  { name: 'f = (−y, x)', f: ([x, y]) => [-y, x], phi: ([x, y], t) => [x * Math.cos(t) - y * Math.sin(t), x * Math.sin(t) + y * Math.cos(t)], tau: 0.6 },
  { name: 'f = (1, sin x)', f: ([x]) => [1, Math.sin(x)], phi: ([x, y], t) => [x + t, y - Math.cos(x + t) + Math.cos(x)], tau: 1.2 },
];
const legEls = (k: number, q: V2, t0: number, t1: number, role: Role, label?: string, dash = false): El2[] => {
  const F = FLOWS[k]!, pts = curvePts((s) => clP(F.phi(q, s)), t0, t1, 16);
  const end = pts[pts.length - 1]!, pre = pts[pts.length - 3]!;
  return [poly(pts, role, false, 2.5, false, dash), { k: 'arrow', from: pre, to: end, role, width: 2.5, ...(label ? { label } : {}) }];
};
P.push(defineProbe<{ k: number; q: V2 }, V2>({
  id: 'nonholonomic.bracket-skew/f-twice-loop', concept: 'nonholonomic.bracket-skew', pattern: 'place-point',
  prompt: 'After f, f, −f, −f: where is it?', difficulty: 2,
  generate: (r) => {
    const k = r.int(0, 2);
    const q: V2 = k === 1 ? clP(mulP(u2(r.pick([-150, -120, -60, -30, 30, 60, 150, 200])), 2))
      : k === 0 ? [r.pick([-1.5, -1, -0.5]), r.pick([-0.5, 0, 0.5])] : [r.pick([-2.5, -2, -1.5, -1]), r.pick([-1, -0.5, 0])];
    return { k, q };
  },
  scene: ({ k, q }) => {
    const F = FLOWS[k]!, p1 = clP(F.phi(q, F.tau));
    return scene2([-5.6, -2.8, 5.6, 2.8], grid(2), fieldEl(F.f, 'fixed', 1, 0.25, undefined, 0.6),
      ...legEls(k, q, 0, F.tau, 'accent', 'f'), ...legEls(k, p1, 0, F.tau, 'accent', 'f'),
      pt(q, 'given', 'start', 7), txt([-4, 2.4], F.name, 'given', 17), txt([4, 2.4], 'then −f, −f', 'accent', 17));
  },
  widget: ({ k, q }) => { const F = FLOWS[k]!; return { k: 'point', start: clP(F.phi(q, 2 * F.tau)), snap: 0.1 }; },
  truth: ({ q }) => q,
  tolerance: 0.25,
  reveal: ({ k, q }) => { const F = FLOWS[k]!; return [...legEls(k, clP(F.phi(q, 2 * F.tau)), 0, -2 * F.tau, 'truth'), truthPoint(q, 'back at start'), truthText([4, -2.4], '[f, f] = 0', 20)]; },
  hints: ({ k, q }) => {
    const F = FLOWS[k]!, p1 = clP(F.phi(q, F.tau)), p2 = clP(F.phi(q, 2 * F.tau)), d = unitP(F.f(p2));
    return [
      [ring(p2, 0.4)],
      [nudge(p2, clP(subP(p2, mulP(d, 1))), '−f')],
      [...legEls(k, p2, 0, -F.tau, 'hint', undefined, true)],
      [mark(p1, 'after one −f')],
    ];
  },
  misconceptions: [
    { test: (p, { k, q }) => dst(p, FLOWS[k]!.phi(q, 2 * FLOWS[k]!.tau)) < 0.3, hint: () => [note([-4, -2.4], 'the −f legs move it')] },
    { test: (p, { q }) => dst(p, q) >= 0.25, hint: () => [note([-4, -2.4], '−f undoes f exactly')] },
  ],
}));

// ═════════════ Jacobi identity ═════════════
P.push(defineProbe<{ A: V2; B: V2 }, V2>({
  id: 'nonholonomic.jacobi-identity/third-arrow', concept: 'nonholonomic.jacobi-identity', pattern: 'place-vector',
  prompt: 'Drag the third double bracket.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 300; k++) {
      const A: V2 = [r.int(-2, 2), r.int(-2, 2)], B: V2 = [r.int(-2, 2), r.int(-2, 2)], C = addP(A, B);
      if (lenP(A) >= 1 && lenP(A) <= 2.3 && lenP(B) >= 1 && lenP(B) <= 2.3 && lenP(C) >= 1 && lenP(C) <= 3 && Math.abs(A[0] * B[1] - A[1] * B[0]) >= 1) return { A, B };
    }
    return { A: [2, 0], B: [0, 1] };
  },
  scene: ({ A, B }) => scene2([-6.5, -3.6, 6.5, 3.6], grid(2),
    arr([0, 0], A, 'accent', '[f,[g,h]]', 3), arr([0, 0], B, 'accent', '[h,[f,g]]', 3), pt([0, 0], 'given', 'q', 7),
    txt([-4.6, 3.1], '[g,[h,f]] = ?', 'given', 20)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ A, B }) => clP(mulP(addP(A, B), -1)),
  reveal: ({ A, B }) => [truthArrow([0, 0], clP(mulP(addP(A, B), -1)), '[g,[h,f]]'), truthText([4.6, -3.1], 'all three cancel', 18)],
  hints: ({ A, B }) => [
    [ring(A, 0.4), ring(B, 0.4)],
    [note([-4.6, -3.1], 'three add to 0')],
    [arr(A, addP(A, B), 'hint', undefined, 2.5)],
    [arr([0, 0], addP(A, B), 'hint', 'first two', 2.5)],
  ],
  misconceptions: [
    { test: (p, { A, B }) => dst(p, addP(A, B)) < 0.3, hint: () => [note([4.6, 3.1], 'it must cancel them')] },
    { test: (p, { A, B }) => dst(p, A) < 0.3 || dst(p, B) < 0.3 || dst(p, mulP(A, -1)) < 0.3 || dst(p, mulP(B, -1)) < 0.3, hint: () => [note([4.6, 3.1], 'use both given arrows')] },
  ],
}));

type M2 = number[][];
const mm = (X: M2, Y: M2): M2 => X.map((r) => Y[0]!.map((_, j) => r.reduce((s, x, k) => s + x * Y[k]![j]!, 0)));
const msub = (X: M2, Y: M2): M2 => X.map((r, i) => r.map((x, j) => x - Y[i]![j]!));
/** Matrix of the bracket of linear fields Xq and Yq: [Xq, Yq] = (YX − XY)q. */
const lbr = (X: M2, Y: M2): M2 => msub(mm(Y, X), mm(X, Y));
P.push(defineProbe<{ A: M2; B: M2; C: M2; q: V2; T1: V2; T2: V2 }, V2>({
  id: 'nonholonomic.jacobi-identity/linear-sum', concept: 'nonholonomic.jacobi-identity', pattern: 'place-point',
  prompt: 'Where does the cyclic sum’s arrow end?', difficulty: 3,
  generate: (r) => {
    const rm = (): M2 => [[r.int(-1, 1), r.int(-1, 1)], [r.int(-1, 1), r.int(-1, 1)]];
    for (let k = 0; k < 500; k++) {
      const A = rm(), B = rm(), C = rm(), q: V2 = [r.int(-2, 2), r.int(-2, 2)];
      const T1 = clP(mulV(lbr(A, lbr(B, C)), q)), T2 = clP(mulV(lbr(C, lbr(A, B)), q)), s = addP(q, T1), e = addP(s, T2);
      const inV = (p: V2) => Math.abs(p[0]) <= 3.6 && Math.abs(p[1]) <= 3.6;
      if (lenP(T1) >= 0.9 && lenP(T1) <= 3 && lenP(T2) >= 0.9 && lenP(T2) <= 3 && inV(s) && inV(e) && dst(e, q) > 0.8) return { A, B, C, q, T1, T2 };
    }
    return { A: [[1, 0], [0, 0]], B: [[0, 1], [0, 0]], C: [[0, 0], [1, 0]], q: [1, 1], T1: [0, 0], T2: [0, 0] };
  },
  scene: ({ A, B, C, q }) => scene2([-4.6, -4.6, 12.6, 4.6], ...gridBox(-4, -4, 4, 4),
    pt(q, 'given', 'q', 7),
    txt([8.6, 4.1], 'f = Aq, g = Bq, h = Cq', 'given', 16),
    txt([6.6, 2.85], 'A =', 'given', 18), { k: 'matrix', at: [7.4, 3.3], rows: A, role: 'accent', cell: 32 },
    txt([6.6, 1.05], 'B =', 'given', 18), { k: 'matrix', at: [7.4, 1.5], rows: B, role: 'accent', cell: 32 },
    txt([6.6, -0.75], 'C =', 'given', 18), { k: 'matrix', at: [7.4, -0.3], rows: C, role: 'accent', cell: 32 },
    txt([8.6, -2.5], '[f,[g,h]] + [h,[f,g]]', 'given', 17), txt([8.6, -3.2], '+ [g,[h,f]] at q', 'given', 17)),
  widget: ({ q }) => ({ k: 'point', start: clP([q[0] > 0 ? q[0] - 2.5 : q[0] + 2.5, q[1] > 0 ? q[1] - 1.5 : q[1] + 1.5]), snap: 0.5 }),
  truth: ({ q }) => q,
  tolerance: 0.3,
  reveal: ({ q, T1, T2 }) => [arr(q, addP(q, T1), 'truth', undefined, 2.5), arr(addP(q, T1), addP(addP(q, T1), T2), 'truth', undefined, 2.5),
    arr(addP(addP(q, T1), T2), q, 'truth', undefined, 2.5), truthPoint(q, 'sum = 0')],
  hints: ({ q, T1, T2 }) => [
    [box([8.6, -2.85], 5.4, 1.4)],
    [note([8.6, -4], 'Jacobi: cyclic sum')],
    [arr(q, addP(q, T1), 'hint', '[f,[g,h]]', 2.5)],
    [arr(addP(q, T1), addP(addP(q, T1), T2), 'hint', '[h,[f,g]]', 2.5)],
  ],
  misconceptions: [
    { test: (p, { q, T1, T2 }) => dst(p, addP(addP(q, T1), T2)) < 0.3, hint: () => [note([0, -4.35], 'third term brings it back')] },
    { test: (p, { q }) => dst(p, q) >= 0.3, hint: () => [note([0, -4.35], 'the three always cancel')] },
  ],
}));

// ═════════════ bracket of scaled fields ═════════════
P.push(defineProbe<{ dir: 0 | 1; a: number; b: number; c: number; q: V2 }, V2>({
  id: 'nonholonomic.bracket-chain-rule/scaled-commuting', concept: 'nonholonomic.bracket-chain-rule', pattern: 'place-vector',
  prompt: 'f and g commute. Drag [f, βg].', difficulty: 3,
  generate: (r) => {
    const dir = r.pick([0, 1] as const);
    const d = r.pick([-2, -1, 0, 1, 1, 2]), e = r.pick([-1, 0, 1]), c = r.pick([0, 1, 2]);
    const a = dir === 0 ? d : e, b = dir === 0 ? e : d;
    for (let k = 0; k < 50; k++) {
      const q: V2 = [r.int(-2, 2), r.int(-2, 2)], g: V2 = dir === 0 ? [0, 1] : [1, 0], t = addP(q, mulP(g, d));
      if (Math.abs(t[0]) <= 3 && Math.abs(t[1]) <= 3) return { dir, a, b, c, q };
    }
    return { dir, a, b, c, q: [0, 0] };
  },
  scene: ({ dir, a, b, c, q }) => {
    const f: V2 = dir === 0 ? [1, 0] : [0, 1], g: V2 = dir === 0 ? [0, 1] : [1, 0];
    const beta = (p: V2) => a * p[0] + b * p[1] + c;
    return scene2([-7.2, -3.6, 7.2, 3.6], grid(2),
      fieldEl(() => f, 'fixed', 1, 0.35, [-3.5, -3.2, 3.5, 3.2], 0.55),
      fieldEl((p) => mulP(g, beta(p)), 'accent', 1, 0.3, [-3.5, -3.2, 3.5, 3.2]),
      pt(q, 'given', 'q', 7),
      txt([-5.6, 2.9], `f = ${vs(f)}`, 'given', 17), txt([-5.6, 2.2], `g = ${vs(g)}`, 'given', 17), txt([5.6, 2.9], `β = ${lin([[a, 'x'], [b, 'y']], c)}`, 'accent', 17));
  },
  widget: ({ q }) => ({ k: 'vector', from: q, snap: 0.5 }),
  truth: ({ dir, a, b, q }) => clP(addP(q, mulP(dir === 0 ? [0, 1] : [1, 0], dir === 0 ? a : b))),
  reveal: ({ dir, a, b, q }) => {
    const d = dir === 0 ? a : b, t = clP(addP(q, mulP(dir === 0 ? [0, 1] : [1, 0], d)));
    return d === 0 ? [truthPoint(q, '[f, βg] = 0')] : [truthArrow(q, t, '[f, βg]'), truthText([5.6, -2.9], `L_f β = ${n(d)}`, 18)];
  },
  hints: ({ dir, a, b, c, q }) => {
    const f: V2 = dir === 0 ? [1, 0] : [0, 1], g: V2 = dir === 0 ? [0, 1] : [1, 0], beta = (p: V2) => a * p[0] + b * p[1] + c;
    const q1 = addP(q, f);
    return [
      [ring(q, 0.4), box([5.6, 2.9], 2.8, 0.6)],
      [nudge(q, q1, 'along f')],
      [arr(q, addP(q, mulP(g, beta(q) * 0.3)), 'hint', undefined, 2.5), arr(q1, addP(q1, mulP(g, beta(q1) * 0.3)), 'hint', undefined, 2.5)],
      [note([5.6, 2.2], '[f, βg] = (L_f β) g')],
    ];
  },
  misconceptions: [
    { test: (p, { dir, a, b, q }) => (dir === 0 ? a : b) !== 0 && dst(p, q) < 0.3, hint: () => [note([-5.4, -2.9], 'β changes along f')] },
    { test: (p, { dir, a, b, q }) => (dir === 0 ? a : b) === 0 && dst(p, q) >= 0.3, hint: () => [note([-5.4, -2.9], 'β is flat along f')] },
    { test: (p, { dir, a, b, q }) => { const d = dir === 0 ? a : b; return d !== 0 && dst(p, addP(q, mulP(dir === 0 ? [0, 1] : [1, 0], -d))) < 0.3; }, hint: () => [note([-5.4, -2.9], 'β grows → bracket along +g')] },
  ],
}));

const CR_PAIRS: { f: string; g: string; e: V2 }[] = [
  { f: '(1, 0)', g: '(0, x)', e: [0, 1] }, { f: '(0, 1)', g: '(y, 0)', e: [1, 0] },
  { f: '(1, 0)', g: '(0, −x)', e: [0, -1] }, { f: '(0, 1)', g: '(−y, 0)', e: [-1, 0] },
];
P.push(defineProbe<{ k: number; al: number; be: number }, number>({
  id: 'nonholonomic.bracket-chain-rule/constant-scale', concept: 'nonholonomic.bracket-chain-rule', pattern: 'set-value',
  prompt: '[αf, βg] is how many times [f, g]?', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 100; t++) {
      const k = r.int(0, 3), al = r.pick([2, 3, -1, -2, 0.5]), be = r.pick([1, 1, 2, -1, 3]);
      const p = al * be;
      if (Math.abs(p) <= 4 && p !== 1 && !(Math.abs(al + be) <= 4 && al + be === p)) return { k, al, be };
    }
    return { k: 0, al: 2, be: 1 };
  },
  scene: ({ k, al, be }) => {
    const e = CR_PAIRS[k]!.e;
    return scene2([-9.2, -4.6, 9.2, 4.6], grid(2), arr([0, 0], e, 'accent', '[f, g]', 3.5), pt([0, 0], 'given', 'q', 7),
      txt([-6.6, 3.9], `f = ${CR_PAIRS[k]!.f}`, 'given', 18), txt([-6.6, 3.1], `g = ${CR_PAIRS[k]!.g}`, 'given', 18),
      txt([6.6, 3.9], `α = ${n(al)}`, 'accent', 20), txt([6.6, 3.1], `β = ${n(be)}`, 'accent', 20));
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.5, start: 1, display: 'slider' }),
  truth: ({ al, be }) => al * be,
  live: ({ k }, p) => { const e = CR_PAIRS[k]!.e; return Math.abs(p) < 1e-9 ? [] : [{ ...arr([0, 0], clP(mulP(e, p)), 'pred', '[αf, βg]', 2.5), dash: true }]; },
  reveal: ({ k, al, be }) => [truthArrow([0, 0], clP(mulP(CR_PAIRS[k]!.e, al * be)), '[αf, βg]'), truthText([6.6, -3.6], `αβ = ${n(al * be)}`, 20)],
  hints: ({ k, al, be }) => {
    const e = CR_PAIRS[k]!.e, s = Math.sign(al * be);
    return [
      [box([6.6, 3.5], 2.6, 1.5)],
      [note([6.6, 2.2], 'constants pass through')],
      [nudge([0, 0], clP(mulP(e, s * 2.5)), 'this way')],
      [note([-6.6, -3.6], `[αf, g] = ${n(al)}[f, g]`)],
    ];
  },
  misconceptions: [
    { test: (p, { al, be }) => be !== 1 && Math.abs(p - (al + be)) < 0.25, hint: () => [note([6.6, 1.5], 'multiply, do not add')] },
    { test: (p, { al, be }) => be !== 1 && Math.abs(p - al) < 0.25, hint: () => [note([6.6, 1.5], 'β scales it too')] },
    { test: (p) => Math.abs(p - 1) < 0.25, hint: () => [note([6.6, 1.5], 'scaling is not free')] },
  ],
}));

// ═════════════ bracket via Lie derivatives ═════════════
const signed = (k: number, v: string) => (k === 1 ? v : k === -1 ? `−${v}` : `${n(k)}${v}`);
P.push(defineProbe<{ a: number; b: number; c: number; d: number }, number>({
  id: 'nonholonomic.bracket-as-derivation/test-function', concept: 'nonholonomic.bracket-as-derivation', pattern: 'place-point',
  prompt: 'Place L_f L_g α − L_g L_f α.', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 50; k++) {
      const a = r.pick([1, 2, -1]), b = r.pick([1, 2, -1]), c = r.pick([1, 2, -1]), d = r.pick([0, 1, -1]);
      if (Math.abs(a * b * c) <= 4) return { a, b, c, d };
    }
    return { a: 1, b: 2, c: 1, d: 0 };
  },
  scene: ({ a, b, c, d }) => {
    const cx = -3.4, cy = 3.2, h = 1.6;
    return scene2([-6.8, -1.6, 6.8, 5.6],
      { k: 'numberline', from: -6, to: 6, step: 1, role: 'fixed' },
      rect(cx - h, cy - h, cx + h, cy + h, 'fixed', false),
      fieldEl(() => [a, 0], 'fixed', 0.8, 0.3, [cx - h + 0.2, cy - h + 0.2, cx + h - 0.2, cy + h - 0.2], 0.6),
      fieldEl((p) => [0, b * (p[0] - cx)], 'accent', 0.8, 0.45, [cx - h + 0.2, cy - h + 0.2, cx + h - 0.2, cy + h - 0.2]),
      txt([cx, cy - h - 0.35], 'f grey, g violet', 'fixed', 13),
      txt([2.2, 4.6], `f = (${n(a)}, 0)`, 'given', 17), txt([2.2, 3.85], `g = (0, ${signed(b, 'x')})`, 'accent', 17),
      txt([2.2, 3.1], `α = ${lin([[c, 'y'], [d, 'x']])}`, 'given', 17), txt([2.2, 1.95], 'L_f L_g α − L_g L_f α', 'given', 19));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, start: 0, display: 'numberline' }),
  truth: ({ a, b, c }) => a * b * c,
  reveal: ({ a, b, c }) => [truthPoint([a * b * c, 0], n(a * b * c)), truthText([a * b * c, 0.95], 'L_{[f,g]} α', 16)],
  hints: ({ a, b, c }) => [
    [box([2.2, 1.95], 5, 0.7)],
    [note([2.2, 1.1], 'inside first: L_g α')],
    [bracket(a * b * c > 0 ? 0 : -6, a * b * c > 0 ? 6 : 0)],
    [note([-3.4, 0.9], `L_g α = ${signed(b * c, 'x')}`)],
  ],
  misconceptions: [
    { test: (p, { a, b, c }) => p === -a * b * c, hint: () => [note([2.2, 1.1], 'f acts last, outside')] },
    { test: (p, { a, b, c }) => p === 0 && a * b * c !== 0, hint: () => [note([2.2, 1.1], 'α changes along g')] },
  ],
}));

P.push(defineProbe<{ v: V2; q: V2; ax: 0 | 1 }, number>({
  id: 'nonholonomic.bracket-as-derivation/read-component', concept: 'nonholonomic.bracket-as-derivation', pattern: 'set-value',
  promptFor: ({ ax }) => `What is L_{[f,g]} α for α = ${ax === 0 ? 'x' : 'y'}?`,
  prompt: 'What does α = qᵢ read off?', difficulty: 2,
  generate: (r) => {
    for (let k = 0; k < 200; k++) {
      const v: V2 = [r.int(-3, 3), r.int(-3, 3)];
      if (v[0] === 0 || v[1] === 0 || Math.abs(v[0]) === Math.abs(v[1])) continue;
      const q: V2 = [v[0] > 0 ? r.int(-3, -1) : r.int(1, 3), v[1] > 0 ? r.int(-3, -1) : r.int(1, 3)];
      const t = addP(q, v);
      if (Math.abs(t[0]) <= 3.5 && Math.abs(t[1]) <= 3.5) return { v, q, ax: r.pick([0, 1] as const) };
    }
    return { v: [2, 1], q: [-1, -1], ax: 0 };
  },
  scene: ({ v, q, ax }) => scene2([-7.4, -3.8, 7.4, 3.8],
    ...(ax === 0 ? [-6, -5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 6] : [-3, -2, -1, 0, 1, 2, 3]).flatMap((c): El2[] => ax === 0
      ? [{ ...seg([c, -3.8], [c, 3.2], 'accent', 1.4), opacity: 0.5 }, txt([c, 3.5], `α=${c}`, 'accent', 13)]
      : [{ ...seg([-6.4, c], [7.4, c], 'accent', 1.4), opacity: 0.5 }, txt([-6.9, c], `α=${c}`, 'accent', 13)]),
    arr(q, addP(q, v), 'given', '[f, g]', 3.5), pt(q, 'given', 'q', 7),
    txt([5.6, ax === 0 ? -3.3 : 3.5], `α = ${ax === 0 ? 'x' : 'y'}`, 'accent', 20)),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 1, start: 0, display: 'slider' }),
  truth: ({ v, ax }) => v[ax],
  reveal: ({ v, q, ax }) => {
    const t = addP(q, v), foot: V2 = ax === 0 ? [t[0], q[1]] : [q[0], t[1]];
    return [{ k: 'interval', a: ax === 0 ? Math.min(q[0], t[0]) : Math.min(q[1], t[1]), b: ax === 0 ? Math.max(q[0], t[0]) : Math.max(q[1], t[1]), y: ax === 0 ? q[1] : 0, role: 'truth' }, seg(t, foot, 'truth', 1.5, true), truthText(addP(foot, [0.5, -0.5]), `= ${n(v[ax])}`, 18)];
  },
  hints: ({ v, q, ax }) => {
    const t = addP(q, v), foot: V2 = ax === 0 ? [t[0], q[1]] : [q[0], t[1]];
    return [
      [ring(t, 0.4)],
      [note([-5, ax === 0 ? -3.3 : 3.5], 'count lines crossed')],
      [nudge(q, addP(q, ax === 0 ? [1.2, 0] : [0, 1.2]), 'α grows')],
      [seg(t, foot, 'hint', 1.8, true), mark(foot)],
    ];
  },
  misconceptions: [
    { test: (p, { v, ax }) => p === v[1 - ax], hint: ({ ax }) => [note([5, -2.6], `α = ${ax === 0 ? 'x' : 'y'} reads ${ax === 0 ? 'x' : 'y'}-steps`)] },
    { test: (p, { v, ax }) => p === -v[ax], hint: () => [note([5, -2.6], 'which way does α grow?')] },
  ],
}));
