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
    return scene2([-5.6, -2.8, 5.6, 2.8], grid(2), fieldEl(F.f, 'fixed', 1, undefined, undefined, 0.6),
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
/** βg drawn along the line through q in the f direction (where L_f β shows). */
function betaRow(f: V2, g: V2, beta: (p: V2) => number, q: V2): El2[] {
  const pts = [-3, -2, -1, 0, 1, 2, 3].map((k): V2 => (f[0] ? [k, q[1]] : [q[0], k]));
  const mx = Math.max(...pts.map((p) => Math.abs(beta(p))), 1e-9), sc = Math.min(0.45, 1.4 / mx);
  return [{ ...seg(pts[0]!, pts[6]!, 'accent', 1, true), opacity: 0.5 },
    ...pts.filter((p) => Math.abs(beta(p)) > 1e-9).map((p) => arr(p, clP(addP(p, mulP(g, beta(p) * sc))), 'accent', undefined, 2.5)),
    txt(addP(pts[6]!, f[0] ? [0.7, 0] : [0, 0.4]), 'βg', 'accent', 16)];
}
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
      fieldEl(() => f, 'fixed', 1, 0.3, [-3.5, -3.2, 3.5, 3.2], 0.5),
      ...betaRow(f, g, beta, q),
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
      [note(addP(q, f[0] ? [0.5, -0.55] : [0.9, 0.5]), `β = ${n(beta(q))}`, 14), note(addP(q1, f[0] ? [0.5, -0.55] : [0.9, 0.5]), `β = ${n(beta(q1))}`, 14), mark(q1)],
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

// ═════════════ distributions ═════════════
const zcol = (g: Mat): V3 => [g[0]![2]!, g[1]![2]!, g[2]![2]!];
const tr3 = (g: Mat): V3 => [g[0]![3]!, g[1]![3]!, g[2]![3]!];
const DQ: V3 = [0, 0, 0.9];
const spanRot = (b: number, c: number) => mulM3(rotZ(c * D), rotY(b * D));
function mulM3(A: number[][], B: number[][]): number[][] { return A.map((r) => B[0]!.map((_, j) => r.reduce((s, x, k) => s + x * B[k]![j]!, 0))); }
const spanVecs = (b: number, c: number, t: number, ph: number): [V3, V3] => {
  const R = spanRot(b, c);
  return [clP3(mulV(R, [1.2 * Math.cos(t * D), 1.2 * Math.sin(t * D), 0])), clP3(mulV(R, [Math.cos((t + ph) * D), Math.sin((t + ph) * D), 0]))];
};
P.push(defineProbe<{ b: number; c: number; t: number; ph: number }, Mat>({
  id: 'nonholonomic.distribution/span-plane', concept: 'nonholonomic.distribution', pattern: 'place-frame',
  prompt: 'Tilt the plane so it holds both arrows.', difficulty: 2,
  generate: (r) => ({ b: r.pick([30, 45, 60, 90]), c: r.pick([0, 45, 90, 135, 180, 225, 270, 315]), t: r.pick([0, 30, 60]), ph: r.pick([70, 90, 110]) }),
  scene: ({ b, c, t, ph }) => {
    const [g1, g2] = spanVecs(b, c, t, ph);
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      a3(DQ, add3(DQ, g1), 'accent', 'g₁'), a3(DQ, add3(DQ, g2), 'accent', 'g₂'), p3(DQ, 'given', 'q'),
      t3([0, 0, 2.6], 'Δ_q = span{g₁, g₂}', 'given', 16),
    ], { distance: 6.5, target: [0, 0, 0.9] });
  },
  widget: () => ({ k: 'frame3', start: homog(rotZ(0), DQ) }),
  truth: ({ b, c }) => homog(spanRot(b, c), DQ),
  judge: (p, { b, c }) => {
    const nT = zcol(homog(spanRot(b, c), DQ)), nP = zcol(p), d = dst(tr3(p), DQ);
    const ang = Math.acos(Math.min(1, Math.abs(dot(nT, nP)) / (norm(nP) || 1)));
    return { ok: d <= 0.3 && ang <= 12 * D, err: d / 0.3 + ang / (12 * D) };
  },
  live: (_i, p) => [{ k: 'plane3', point: tr3(p), normal: zcol(p), size: 2.6, role: 'pred', opacity: 0.22 }],
  reveal: ({ b, c }) => [{ k: 'plane3', point: DQ, normal: zcol(homog(spanRot(b, c), DQ)), size: 2.6, role: 'truth', opacity: 0.3 }, t3([0, 0, -0.4], 'plane of g₁, g₂', 'truth')],
  hints: ({ b, c, t, ph }) => {
    const [g1, g2] = spanVecs(b, c, t, ph);
    return [
      [ring3(DQ, 0.22)],
      [{ k: 'axis3', point: DQ, dir: g1, length: 3.4, role: 'hint', solid: true, width: 2 }, note3(add3(DQ, mul3(g1, 1.35)), 'plane holds g₁')],
      [{ k: 'axis3', point: DQ, dir: g2, length: 3.4, role: 'hint', solid: true, width: 2 }],
      [{ k: 'segment3', a: add3(DQ, g1), b: add3(DQ, g2), role: 'hint', width: 3 }, note3(add3(DQ, mul3(add3(g1, g2), 0.6)), 'and this edge')],
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(zcol(p)[2]) > 0.995, hint: () => [note3([0, 0, 2.2], 'turn it: still flat')] },
    { test: (p, { b, c, t, ph }) => { const [g1, g2] = spanVecs(b, c, t, ph), z = zcol(p); return Math.abs(dot(z, normalize(g1))) > 0.97 || Math.abs(dot(z, normalize(g2))) > 0.97; }, hint: () => [note3([0, 0, 2.2], 'blue z is the normal')] },
  ],
}));

const SLOPE_F: { lab: string; s: (x: number) => number }[] = [
  { lab: 'g₂ = (0, 1, x)', s: (x) => x }, { lab: 'g₂ = (0, 1, x/2)', s: (x) => x / 2 }, { lab: 'g₂ = (0, 1, −x)', s: (x) => -x },
  { lab: 'g₂ = (0, 1, −x/2)', s: (x) => -x / 2 }, { lab: 'g₂ = (0, 1, 1)', s: () => 1 }, { lab: 'g₂ = (0, 1, −1/2)', s: () => -0.5 },
];
P.push(defineProbe<{ k: number; x0: number; x1: number }, number>({
  id: 'nonholonomic.distribution/move-point', concept: 'nonholonomic.distribution', pattern: 'set-value',
  prompt: 'Set the plane’s slope at q₁.', difficulty: 3,
  generate: (r) => {
    const k = r.int(0, SLOPE_F.length - 1), x0 = r.pick([-1, 0]);
    for (let t = 0; t < 30; t++) { const x1 = r.pick([-2, -1, 1, 2]); if (x1 !== x0 && SLOPE_F[k]!.s(x1) !== 0) return { k, x0, x1 }; }
    return { k, x0, x1: 2 };
  },
  scene: ({ k, x0, x1 }) => {
    const F = SLOPE_F[k]!, q0: V3 = [x0, 0, 1];
    return scene3([
      { k: 'floor', size: 6, step: 0.5 }, p3([x1, 0, 1], 'given', 'q₁', 0.09), { k: 'segment3', a: [x1, 0, 0], b: [x1, 0, 1], role: 'fixed', width: 1.5, dash: true },
      patch3(q0, [1, 0, 0], [0, 1, F.s(x0)], 0.6, 'given', 2.5),
      a3(q0, add3(q0, [0.9, 0, 0]), 'given', 'g₁'), a3(q0, add3(q0, clP3([0, 0.9, 0.9 * F.s(x0)])), 'accent', 'g₂'), p3(q0, 'given', 'q₀'),
      t3([0, 0, 2.9], 'g₁ = (1, 0, 0)', 'given', 17), t3([0, 0, 2.5], F.lab, 'accent', 17), t3([0, 0, 2.1], 'slope = rise per y', 'fixed', 14),
    ], { distance: 6, target: [0, 0, 1.2] });
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ k, x1 }) => SLOPE_F[k]!.s(x1),
  live: ({ x1 }, p) => [patch3([x1, 0, 1], [1, 0, 0], [0, 1, p], 0.6, 'pred', 2.5)],
  reveal: ({ k, x1 }) => { const s = SLOPE_F[k]!.s(x1), q1: V3 = [x1, 0, 1]; return [patch3(q1, [1, 0, 0], [0, 1, s], 0.6, 'truth', 3), a3(q1, add3(q1, clP3([0, 0.9, 0.9 * s])), 'truth', 'g₂(q₁)')]; },
  hints: ({ k, x1 }) => {
    const q1: V3 = [x1, 0, 1], lin = k < 4;
    return [
      [ring3(q1, 0.22)],
      [note3([x1, 0, 1.6], 'g₂ at q₁')],
      [{ k: 'axis3', point: q1, dir: [1, 0, 0], length: 1.6, role: 'hint', solid: true, width: 2 }],
      [note3([x1, 0, 0.5], lin ? `x = ${n(x1)} here` : 'g₂ has no x')],
    ];
  },
  misconceptions: [
    { test: (p, { k, x0, x1 }) => SLOPE_F[k]!.s(x0) !== SLOPE_F[k]!.s(x1) && Math.abs(p - SLOPE_F[k]!.s(x0)) < 0.13, hint: () => [note3([0, 0, 2.3], 'g₂ depends on x')] },
    { test: (p, { k, x1 }) => Math.abs(p + SLOPE_F[k]!.s(x1)) < 0.13, hint: () => [note3([0, 0, 2.3], 'check the sign of x')] },
  ],
}));
P.push(defineProbe<{ v: 0 | 1; a: number }, number>({
  id: 'nonholonomic.regular-distribution/dimension-drop', concept: 'nonholonomic.regular-distribution', pattern: 'place-point',
  prompt: 'Where does dim Δ drop to 1?', difficulty: 2,
  generate: (r) => ({ v: r.pick([0, 1] as const), a: r.int(-4, 4) }),
  scene: ({ v, a }) => {
    const g2 = (p: V2): V2 => (v === 0 ? [(p[0] - a) / 2, (p[0] - a) / 2] : [1, (p[0] - a) / 2]);
    const xm = a === 0 ? 'x' : a > 0 ? `x − ${a}` : `x + ${-a}`;
    return scene2([-7.4, -3.7, 7.4, 3.7], grid(2),
      fieldEl(() => [1, 0], 'fixed', 1, 0.45, [-6.5, -3, 6.5, 3], 0.7), fieldEl(g2, 'accent', 1, 0.45, [-6.5, -3, 6.5, 3]),
      txt([-5.3, 3.35], 'g₁ = (1, 0)', 'given', 16), txt([0, 3.35], v === 0 ? `g₂ = ½(${xm}, ${xm})` : `g₂ = (1, ½(${xm}))`, 'accent', 16),
      txt([5.3, 3.35], 'Δ = span{g₁, g₂}', 'given', 16));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, start: -6, display: 'numberline' }),
  truth: ({ a }) => a,
  live: (_i, p) => [{ ...seg([p, -3.3], [p, 3], 'pred', 1.5, true), opacity: 0.7 }],
  reveal: ({ v, a }) => [seg([a, -3.3], [a, 3], 'truth', 2.5, true), truthPoint([a, 0], 'dim 1'), truthText([a + (a > 3 ? -1.8 : 1.8), -2.6], v === 0 ? 'g₂ = 0' : 'g₂ ∥ g₁', 17)],
  hints: ({ a }) => [
    [box([0, 3.35], 4.8, 0.6)],
    [note([0, -3.3], 'parallel or zero?')],
    [bracket(Math.max(-6, a - 1), Math.min(6, a + 1), 0)],
    [note([-5, -3.3], `det = ½(${a === 0 ? 'x' : a > 0 ? `x − ${a}` : `x + ${-a}`})`)],
  ],
  misconceptions: [
    { test: (p, { a }) => a !== 0 && p === -a, hint: () => [note([5, -3.3], 'solve x − a = 0')] },
    { test: (p, { a }) => p !== a, hint: ({ v }) => [note([5, -2.7], v === 0 ? 'where does g₂ vanish?' : 'where is g₂ flat?')] },
  ],
}));

/** Planar distributions for the regularity cards. */
const REG_POOL: { lab: string; gs: ((p: V2) => V2)[] }[] = [
  { lab: '(1, 0), (0, 1)', gs: [() => [1, 0], () => [0, 1]] },
  { lab: '(1, 0), (0, x)', gs: [() => [1, 0], (p) => [0, p[0]]] },
  { lab: '(1, 0), (0, 1 + x²)', gs: [() => [1, 0], (p) => [0, 1 + p[0] * p[0]]] },
  { lab: '(1, 0), (x, x)', gs: [() => [1, 0], (p) => [p[0], p[0]]] },
  { lab: '(1, 0), (y, 0)', gs: [() => [1, 0], (p) => [p[1], 0]] },
  { lab: '(1, y), (0, 1)', gs: [(p) => [1, p[1]], () => [0, 1]] },
  { lab: '(x, y)', gs: [(p) => [p[0], p[1]]] },
  { lab: '(1, 0), (1, y)', gs: [() => [1, 0], (p) => [1, p[1]]] },
  { lab: '(cos x, sin x)', gs: [(p) => [Math.cos(p[0]), Math.sin(p[0])]] },
];
const REG_OK = REG_POOL.map(({ gs }) => {
  const ranks = new Set<number>();
  for (let x = -2; x <= 2.001; x += 0.5) for (let y = -2; y <= 2.001; y += 0.5) ranks.add(rankOf(gs.map((g) => [...g([x, y])])));
  return ranks.size === 1;
});
const pick4 = (r: Rng, ok: boolean[], m = 4): number[] => {
  for (let t = 0; t < 100; t++) {
    const ks = r.shuffle(ok.map((_, i) => i)).slice(0, m);
    const good = ks.filter((k) => ok[k]).length;
    if (good >= 1 && good <= m - 1) return ks;
  }
  return [ok.indexOf(true), ok.indexOf(false), ...ok.map((_, i) => i).filter((i) => i !== ok.indexOf(true) && i !== ok.indexOf(false))].slice(0, m);
};
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'nonholonomic.regular-distribution/pick-regular', concept: 'nonholonomic.regular-distribution', pattern: 'pick-picture',
  prompt: 'Pick every Δ with the same dimension everywhere.', difficulty: 2,
  generate: (r) => ({ ks: pick4(r, REG_OK) }),
  scene: () => scene2([-7, -3.2, 7, 3.2],
    arr([-4.5, -0.5], [-2.8, 0.3], 'given', undefined, 3), arr([-4.5, -0.5], [-4.1, 1.3], 'accent', undefined, 3), pt([-4.5, -0.5]), txt([-4.2, -1.6], 'dim 2', 'given', 20),
    arr([0, -0.5], [1.6, -0.5], 'given', undefined, 3), arr([0, -0.2], [1.1, -0.2], 'accent', undefined, 3), pt([0, -0.5]), txt([0.7, -1.6], 'dim 1', 'given', 20),
    pt([4.5, -0.5]), arr([4.5, -0.5], [6, -0.5], 'given', undefined, 3), txt([5.2, -1.6], 'dim 1 (g₂ = 0)', 'given', 16),
    txt([0, 2.4], 'regular: same dim', 'given', 22)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => {
    const E = REG_POOL[k]!, cx = -2.2;
    return card([-4.7, -2.5, 4.7, 2.5], rect(cx - 2.4, -2.4, cx + 2.4, 2.4, 'fixed', false),
      ...E.gs.map((g, j) => fieldEl((p) => g([p[0] - cx, p[1]]), j === 0 ? 'given' : 'accent', 1, 0.3, [cx - 2, -2, cx + 2, 2])),
      txt([2.5, 0], E.lab, 'given', 17));
  }) }),
  truth: ({ ks }) => ks.map((k, i) => (REG_OK[k] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([0, -2.6], ks.map((k) => (REG_OK[k] ? '✓' : '✗')).join('   '), 24)],
  hints: () => [
    [box([0, 2.4], 9, 0.8)],
    [note([0, -2.6], 'find a collapse point')],
    [note([-4.5, 1.9], 'look at x = 0, y = 0', 15)],
    [note([4.5, 1.9], 'single field: zero?', 15)],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, i) => k === 4 && !p.includes(i)), hint: () => [note([0, -2.6], 'dim 1 everywhere is regular')] },
    { test: (p, { ks }) => ks.some((k, i) => (k === 1 || k === 3) && p.includes(i)), hint: () => [note([0, -2.6], 'at x = 0 g₂ collapses')] },
  ],
}));

// ═════════════ involutive ═════════════
interface Pair3 { l1: string; l2: string; g1: Fld; g2: Fld }
const INV_A: Pair3[] = [
  { l1: '(1, 0, 0)', l2: '(0, 1, x)', g1: () => [1, 0, 0], g2: (q) => [0, 1, q[0]!] },
  { l1: '(1, 0, 0)', l2: '(0, 1, −x)', g1: () => [1, 0, 0], g2: (q) => [0, 1, -q[0]!] },
  { l1: '(1, 0, 0)', l2: '(0, 1, y)', g1: () => [1, 0, 0], g2: (q) => [0, 1, q[1]!] },
  { l1: '(1, 0, 0)', l2: '(0, 1, 1)', g1: () => [1, 0, 0], g2: () => [0, 1, 1] },
  { l1: '(1, 0, y)', l2: '(0, 1, 0)', g1: (q) => [1, 0, q[1]!], g2: () => [0, 1, 0] },
  { l1: '(1, 0, y)', l2: '(0, 1, x)', g1: (q) => [1, 0, q[1]!], g2: (q) => [0, 1, q[0]!] },
  { l1: '(1, 0, −y)', l2: '(0, 1, x)', g1: (q) => [1, 0, -q[1]!], g2: (q) => [0, 1, q[0]!] },
];
const brAt = (E: Pair3, q: V3): V3 => clP3(brk(E.g1, E.g2)([...q]));
P.push(defineProbe<{ k: number; q: V3 }, V3>({
  id: 'nonholonomic.involutive/bracket-leaves', concept: 'nonholonomic.involutive', pattern: 'place-point',
  prompt: 'Drag the tip of [g₁, g₂] at q.', difficulty: 3,
  generate: (r) => ({ k: r.int(0, INV_A.length - 1), q: [r.int(-1, 1), r.int(-1, 1), 1] }),
  scene: ({ k, q }) => {
    const E = INV_A[k]!, a = E.g1([...q]), b = E.g2([...q]);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'plane3', point: q, normal: normal3(a, b), size: 2.4, role: 'fixed', opacity: 0.16 },
      patch3(q, a, b, 0.7, 'given', 2),
      a3(q, add3(q, clP3(a)), 'given', 'g₁'), a3(q, add3(q, clP3(b)), 'accent', 'g₂'), p3(q, 'given', 'q'),
      t3([q[0], q[1] - 2, 2.9], `g₁ = ${E.l1}`, 'given', 16), t3([q[0], q[1] - 2, 2.55], `g₂ = ${E.l2}`, 'accent', 16),
    ], { distance: 7, target: [q[0], q[1], 1.2] });
  },
  widget: ({ q }) => ({ k: 'point3', start: add3(q, [0.6, 0.6, 0.6]) }),
  truth: ({ k, q }) => clP3(add3(q, brAt(INV_A[k]!, q))),
  tolerance: 0.25,
  live: ({ q }, p) => (dst(p, q) < 0.05 ? [] : [a3(q, p as V3, 'pred', undefined, 2.5)]),
  reveal: ({ k, q }) => {
    const b = brAt(INV_A[k]!, q);
    return norm(b) < 1e-6 ? [p3(q, 'truth', '[g₁, g₂] = 0', 0.1), t3(add3(q, [0, 0, -0.5]), 'involutive here', 'truth')]
      : [a3(q, add3(q, b), 'truth', '[g₁, g₂]'), t3(add3(q, [0, 0, -0.5]), 'leaves the plane', 'truth')];
  },
  hints: ({ k, q }) => {
    const E = INV_A[k]!, q1 = add3(q, [0.8, 0, 0]), Dg2g1 = clP3(mulV(jacN(E.g2, [...q]), E.g1([...q])));
    return [
      [ring3(q, 0.22)],
      [note3(add3(q, [0, 0, 1.4]), 'g₂ along g₁')],
      [a3(q1, add3(q1, clP3(E.g2([...q1]))), 'hint', 'g₂ further on', 2.5)],
      [note3([q[0], q[1] - 2, 2.2], `(∂g₂/∂q)g₁ = ${vs(Dg2g1)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { k, q }) => { const b = brAt(INV_A[k]!, q); return norm(b) > 0.1 && dst(p, sub3(q, b)) < 0.25; }, hint: ({ q }) => [note3(add3(q, [0, 0, 1.8]), 'order: (∂g₂)g₁ − (∂g₁)g₂')] },
    { test: (p, { k, q }) => norm(brAt(INV_A[k]!, q)) > 0.1 && dst(p, q) < 0.25, hint: ({ q }) => [note3(add3(q, [0, 0, 1.8]), 'g₂ tilts along g₁')] },
    { test: (p, { k, q }) => norm(brAt(INV_A[k]!, q)) < 0.1 && dst(p, q) >= 0.25, hint: ({ q }) => [note3(add3(q, [0, 0, 1.8]), 'nothing changes here: zero')] },
  ],
}));

const INV_B: Pair3[] = [
  ...INV_A,
  { l1: '(1, 0, 0)', l2: '(0, 0, 1)', g1: () => [1, 0, 0], g2: () => [0, 0, 1] },
  { l1: '(0, 1, 0)', l2: '(1, 0, y)', g1: () => [0, 1, 0], g2: (q) => [1, 0, q[1]!] },
  { l1: '(1, 0, x)', l2: '(0, 1, 0)', g1: (q) => [1, 0, q[0]!], g2: () => [0, 1, 0] },
];
const SAMPLE3: V3[] = [[0.3, -0.7, 0.2], [-1.1, 0.4, 0.5], [0.8, 1.2, -0.3], [1.5, -1.3, 0.9]];
const INV_OK = INV_B.map((E) => SAMPLE3.every((q) => rankOf([E.g1([...q]), E.g2([...q]), brk(E.g1, E.g2)([...q])]) <= 2));
const PCAM: Cam = { az: 55, el: 20, o: [0, 0.3], s: 1.05 };
const CARD_PTS: V3[] = [-1.2, 0, 1.2].flatMap((x) => [-1.2, 0, 1.2].map((y): V3 => [x, y, 0]));
const planeCard = (E: Pair3, lab = true): Scene2 => card([-3.6, -2.1, 3.6, 1.9], ...planeField(E.g1, E.g2, PCAM, 'accent', 0.36, CARD_PTS), lab ? txt([0, -1.75], `${E.l1}, ${E.l2}`, 'given', 15) : null);
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'nonholonomic.involutive/pick-involutive', concept: 'nonholonomic.involutive', pattern: 'pick-picture',
  prompt: 'Pick every involutive plane field.', difficulty: 3,
  generate: (r) => ({ ks: pick4(r, INV_OK) }),
  scene: () => {
    const c: Cam = { ...CAM, o: [0, -0.2], s: 1.6 };
    return scene2([-6.6, -3, 6.6, 3],
      patch([0, 0, 0], [1, 0, 0], [0, 1, 0], 1, c, 'fixed'),
      { k: 'arrow', from: prj([0, 0, 0], c), to: prj([1.1, 0, 0], c), role: 'given', width: 3, label: 'g₁' },
      { k: 'arrow', from: prj([0, 0, 0], c), to: prj([0, 1.1, 0], c), role: 'given', width: 3, label: 'g₂' },
      { k: 'arrow', from: prj([0, 0, 0], c), to: prj([0.3, 0.2, 1.1], c), role: 'accent', width: 3, label: '[g₁, g₂] ?' },
      txt([-4.4, 2.4], 'involutive:', 'given', 20), txt([-4.4, 1.7], 'bracket stays in Δ', 'given', 18));
  },
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => planeCard(INV_B[k]!)) }),
  truth: ({ ks }) => ks.map((k, i) => (INV_OK[k] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([4.4, -2.4], ks.map((k) => (INV_OK[k] ? '✓' : '✗')).join('   '), 24)],
  hints: () => [
    [note([4.4, 2.4], 'compute [g₁, g₂]')],
    [note([4.4, 1.7], 'constant fields: 0')],
    [note([4.4, 1.0], 'z-part must cancel')],
    [note([4.4, 0.3], 'twisting planes fail')],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, i) => k === 0 && !p.includes(i)), hint: () => [note([-4.4, -2.4], 'flat planes: bracket 0')] },
    { test: (p, { ks }) => ks.some((k, i) => (k === 0 || k === 1) && p.includes(i) && !INV_OK[k]), hint: () => [note([-4.4, -2.4], '(0,1,x) twists along x')] },
  ],
}));

// ═════════════ involutive closure ═════════════
const VEH: { name: string; n: number; add: number; fl: string }[] = [
  { name: 'unicycle', n: 3, add: 1, fl: 'drive, turn' },
  { name: 'car', n: 4, add: 2, fl: 'drive, steer' },
  { name: 'puck', n: 2, add: 0, fl: 'push x, push y' },
  { name: 'rail puck', n: 3, add: 0, fl: 'slide x, spin' },
];
const vehEls = (v: number, c: V2, t: number, role: Role = 'given'): El2[] => {
  if (v === 0) return [wheelTop(c, t, role, 0.7, 0.2), arr(c, addP(c, mulP(u2(t), 1.6)), 'accent', 'drive', 3), ...curl(c, 1, t + 40, t + 140, 'accent', 'turn'), txt(addP(c, [0, -1.6]), 'wheel, top view', 'fixed', 14)];
  if (v === 1) { const f = addP(c, mulP(u2(t), 1.2)); return [...carTop(c, t, 25, role), arr(c, addP(c, mulP(u2(t), -1.4)), 'accent', 'drive', 3), ...curl(f, 0.55, t + 70, t + 160, 'accent', 'steer')]; }
  if (v === 2) return [circ(c, 0.45, role, true), arr(c, addP(c, [1.5, 0]), 'accent', 'x', 3), arr(c, addP(c, [0, 1.5]), 'accent', 'y', 3)];
  return [seg(addP(c, [-2.5, 0]), addP(c, [2.5, 0]), 'fixed', 2), circ(c, 0.45, role, true), seg(c, addP(c, mulP(u2(t), 0.45)), 'fixed', 2), arr(addP(c, [0, -0.7]), addP(c, [1.5, -0.7]), 'accent', 'slide x', 3), ...curl(c, 0.75, 40, 140, 'accent', 'spin')];
};
P.push(defineProbe<{ v: number; t: number }, number>({
  id: 'nonholonomic.involutive-closure/new-directions', concept: 'nonholonomic.involutive-closure', pattern: 'count',
  prompt: 'How many new directions does the closure add?', difficulty: 3,
  generate: (r) => ({ v: r.pick([0, 0, 1, 1, 2, 3]), t: r.pick([0, 20, 35, -20]) }),
  scene: ({ v, t }) => scene2([-6.6, -3.2, 6.6, 3.2], ...vehEls(v, [-1.2, -0.3], t),
    txt([3.9, 2.2], `state in R^${VEH[v]!.n}`, 'given', 20), txt([3.9, 1.4], `Δ = span{${VEH[v]!.fl}}`, 'accent', 17), txt([3.9, 0.6], 'dim Δ = 2', 'given', 17)),
  widget: () => ({ k: 'count', max: 4, start: 3 }),
  truth: ({ v }) => VEH[v]!.add,
  reveal: ({ v }) => [truthText([3.9, -1.2], VEH[v]!.add === VEH[v]!.n - 2 ? `closure: all R^${VEH[v]!.n}` : 'closure = Δ', 20), truthText([3.9, -2.0], `+${VEH[v]!.add} new`, 20)],
  hints: ({ v, t }) => {
    const c: V2 = [-1.2, -0.3];
    const h4: El2[] = v === 0 ? [arr(c, addP(c, mulP(u2(t - 90), 1.5)), 'hint', '[drive, turn]', 2.5)]
      : v === 1 ? [...curl(c, 1.9, t - 30, t + 30, 'hint', 'heading turns'), note([3.9, -2.8], 'then: bracket again')]
      : [note([3.9, -2.8], 'constant fields: [f, g] = 0')];
    return [
      [ring(c, 1.7)],
      [note([3.9, -0.4], 'bracket until stuck')],
      [note([3.9, -1.2], `between 0 and ${VEH[v]!.n - 2}`)],
      h4,
    ];
  },
  misconceptions: [
    { test: (p, { v }) => v === 1 && p === 1, hint: () => [note([3.9, -2.2], 'bracket again: one more')] },
    { test: (p, { v }) => VEH[v]!.add === 0 && p > 0, hint: () => [note([3.9, -2.2], 'these flows commute')] },
  ],
}));

const CL_POOL = INV_B.filter((_, i) => i !== 3); // drop the constant-tilt plane (looks like the flat one)
const CL_OK = CL_POOL.map((E) => SAMPLE3.every((q) => rankOf([E.g1([...q]), E.g2([...q]), brk(E.g1, E.g2)([...q])]) <= 2));
const cubeCard = (): Scene2 => {
  const c: Cam = { ...PCAM, s: 1 }, P8 = (x: number, y: number, z: number) => prj([x, y, z], c);
  return card([-3.6, -2.1, 3.6, 1.9],
    poly([P8(1, -1, -1), P8(1, 1, -1), P8(1, 1, 1), P8(1, -1, 1)], 'accent', true, 1.5, true),
    poly([P8(-1, -1, 1), P8(1, -1, 1), P8(1, 1, 1), P8(-1, 1, 1)], 'accent', true, 1.5, true),
    poly([P8(-1, 1, -1), P8(1, 1, -1), P8(1, 1, 1), P8(-1, 1, 1)], 'accent', true, 1.5, true));
};
P.push(defineProbe<{ k: number; other: number; order: number[] }, number>({
  id: 'nonholonomic.involutive-closure/closure-picture', concept: 'nonholonomic.involutive-closure', pattern: 'pick-picture',
  prompt: 'Which picture is the closure of Δ?', difficulty: 3,
  generate: (r) => {
    const goods = CL_OK.map((o, i) => (o ? i : -1)).filter((i) => i >= 0), bads = CL_OK.map((o, i) => (o ? -1 : i)).filter((i) => i >= 0);
    const k = r() < 0.6 ? r.pick(goods) : r.pick(bads);
    let other = r.pick(goods); for (let t = 0; t < 20 && other === k; t++) other = r.pick(CL_POOL.map((_, i) => i));
    if (other === k) other = (k + 1) % CL_POOL.length;
    return { k, other, order: r.shuffle([0, 1, 2, 3]) };
  },
  scene: ({ k }) => {
    const E = CL_POOL[k]!, c: Cam = { ...PCAM, o: [-2.6, 0.2], s: 1.5 };
    return scene2([-7, -3.3, 7, 3.3], ...planeField(E.g1, E.g2, c, 'accent', 0.42, CARD_PTS), ...axes3({ ...c, o: [-5.6, -2.2] }, 0.8),
      txt([3.8, 1.6], `g₁ = ${E.l1}`, 'given', 18), txt([3.8, 0.9], `g₂ = ${E.l2}`, 'given', 18), txt([3.8, -0.1], 'Δ = span{g₁, g₂}', 'accent', 18));
  },
  widget: ({ k, other, order }) => {
    const E = CL_POOL[k]!, cards = [planeCard(E, false), cubeCard(),
      card([-3.6, -2.1, 3.6, 1.9], ...lineField(E.g1, PCAM, 'accent', 0.4, CARD_PTS)), planeCard(CL_POOL[other]!, false)];
    return { k: 'choice', options: order.map((j) => cards[j]!) };
  },
  truth: ({ k, order }) => order.indexOf(CL_OK[k] ? 0 : 1),
  reveal: ({ k }) => [truthText([3.8, -1.4], CL_OK[k] ? 'closure = Δ' : 'closure: all R³', 22), truthText([3.8, -2.2], CL_OK[k] ? 'already involutive' : 'bracket leaves Δ', 16)],
  hints: ({ k }) => {
    const E = CL_POOL[k]!, q: V3 = [0, 0, 0], b = brk(E.g1, E.g2)([...q]), c: Cam = { ...PCAM, o: [-2.6, 0.2], s: 1.5 };
    return [
      [box([3.8, 1.25], 4.6, 1.4)],
      [note([3.8, -1.0], 'add every bracket')],
      [note([3.8, -1.7], `[g₁, g₂] = ${vs(b)}`)],
      [norm(b) < 1e-6 ? note([-2.6, 2.6], 'nothing new appears') : { k: 'arrow', from: prj(q, c), to: prj(add3(q, clP3(normalize(b))), c), role: 'hint', width: 3, label: '[g₁, g₂]' }],
    ];
  },
  misconceptions: [
    { test: (p, { k, order }) => !CL_OK[k] && order[p] === 0, hint: () => [note([3.8, -2.6], 'the bracket points out')] },
    { test: (p, { k, order }) => !!CL_OK[k] && order[p] === 1, hint: () => [note([3.8, -2.6], 'brackets add nothing new')] },
  ],
}));

// ═════════════ one field is always involutive ═════════════
/** Arrows h(p)·f along the f-line through q, shifted sideways by `off`. */
function rowArrows(f: V2, h: (p: V2) => number, q: V2, off: number, role: Role, label: string): El2[] {
  const side = perpP(f), pts = [-3, -2, -1, 0, 1, 2, 3].map((k): V2 => addP(f[0] ? [k, q[1]] : [q[0], k], mulP(side, off)));
  const mx = Math.max(...pts.map((p) => Math.abs(h(p))), 1e-9), sc = Math.min(0.5, 0.85 / mx);
  return [...pts.filter((p) => Math.abs(h(p)) > 1e-9).map((p) => arr(p, clP(addP(p, mulP(f, h(p) * sc))), role, undefined, 2.5)), txt(addP(pts[6]!, f[0] ? [0.75, 0] : [0, 0.45]), label, role, 16)];
}
interface OneI { dir: 0 | 1; kind: 0 | 1 | 2; a: number; b: number; c: number; q: V2 }
const oneS = (i: OneI, p: V2) => (i.dir === 0 ? p[0] : p[1]);
const oneAl = (i: OneI, p: V2) => (i.kind === 0 ? i.a : i.kind === 1 ? i.a * oneS(i, p) : oneS(i, p));
const oneBe = (i: OneI, p: V2) => (i.kind === 0 ? i.b * oneS(i, p) : i.kind === 1 ? i.b : oneS(i, p) + i.c);
const oneCoef = (i: OneI) => (i.kind === 0 ? i.a * i.b : i.kind === 1 ? -i.a * i.b : -i.c);
const oneTruth = (i: OneI) => { const base = i.dir === 0 ? 0 : Math.PI / 2, t = oneCoef(i) > 0 ? base : base + Math.PI; return cl(Math.atan2(Math.sin(t), Math.cos(t))); };
P.push(defineProbe<OneI, number>({
  id: 'nonholonomic.one-dim-involutive/bracket-direction', concept: 'nonholonomic.one-dim-involutive', pattern: 'set-angle',
  prompt: 'Which way does [αf, βf] point?', difficulty: 3,
  generate: (r) => ({ dir: r.pick([0, 1] as const), kind: r.pick([0, 1, 2] as const), a: r.pick([1, 2, -1]), b: r.pick([1, 2, -1, 3]), c: r.pick([1, 2, -1, -2]), q: [r.int(-2, 2), r.int(-1, 1)] }),
  scene: (i) => {
    const f: V2 = i.dir === 0 ? [1, 0] : [0, 1], s = i.dir === 0 ? 'x' : 'y';
    const al = i.kind === 0 ? n(i.a) : i.kind === 1 ? signed(i.a, s) : s, be = i.kind === 0 ? signed(i.b, s) : i.kind === 1 ? n(i.b) : lin([[1, s]], i.c);
    return scene2([-7.4, -3.7, 7.4, 3.7], grid(2),
      ...rowArrows(f, (p) => oneAl(i, p), i.q, -0.3, 'fixed', 'αf'), ...rowArrows(f, (p) => oneBe(i, p), i.q, 0.3, 'accent', 'βf'),
      pt(i.q, 'given', 'q', 7),
      txt([-5.6, 3.1], `f = ${vs(f)}`, 'given', 18), txt([-5.6, 2.4], `α = ${al}`, 'given', 18), txt([-5.6, 1.7], `β = ${be}`, 'accent', 18));
  },
  widget: ({ q }) => ({ k: 'angle', center: q, radius: 1.6 }),
  truth: (i) => oneTruth(i),
  reveal: (i) => [truthArrow(i.q, clP(addP(i.q, mulP(u2(oneTruth(i) / D), 1.9))), '[αf, βf]'), truthText([5.4, -3.1], `= (${n(oneCoef(i))}) f`, 20)],
  hints: (i) => {
    const f: V2 = i.dir === 0 ? [1, 0] : [0, 1], first = oneAl(i, i.q) * (i.kind === 0 ? i.b : i.kind === 1 ? 0 : 1);
    return [
      [box([-5.6, 2.4], 3, 2)],
      [note([5.4, 3.1], 'a multiple of f')],
      [seg(clP(addP(i.q, mulP(f, -3))), clP(addP(i.q, mulP(f, 3))), 'hint', 1.8, true)],
      [note([5.4, 2.4], `α L_f β = ${n(cl(first))}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(angleDiffR(p, oneTruth(i)) - Math.PI / 2) < 0.35, hint: () => [note([5.4, -2.4], 'it stays along f')] },
    { test: (p, i) => angleDiffR(p, oneTruth(i)) > Math.PI - 0.35, hint: () => [note([5.4, -2.4], 'sign: α L_fβ − β L_fα')] },
  ],
}));
function angleDiffR(a: number, b: number) { const d = Math.atan2(Math.sin(a - b), Math.cos(a - b)); return Math.abs(d); }

const ONE_F: { lab: string; f: (p: V2) => V2; curve: (q: V2) => (s: number) => V2; range: [number, number]; circle?: boolean }[] = [
  { lab: 'f = (1, x/2)', f: ([x]) => [1, x / 2], curve: ([x0, y0]) => (x) => [x, y0 + (x * x - x0 * x0) / 4], range: [-3.6, 3.6] },
  { lab: 'f = (−y, x)', f: ([x, y]) => [-y, x], curve: (q) => (t) => mulP(u2(t), lenP(q)), range: [0, 360], circle: true },
  { lab: 'f = (1, cos x)', f: ([x]) => [1, Math.cos(x)], curve: ([x0, y0]) => (x) => [x, y0 + Math.sin(x) - Math.sin(x0)], range: [-3.6, 3.6] },
];
const CARD_BOX = [-3.6, -2.1, 3.6, 2.1] as const;
function reachCard(k: number, q: V2, kind: number): Scene2 {
  const F = ONE_F[k]!, cv = F.curve(q), q0 = F.circle ? Math.atan2(q[1], q[0]) / D : q[0];
  const runs = (a: number, b: number) => clipRuns(curvePts((s) => clP(cv(s)), a, b, 40), CARD_BOX);
  let set: El2[] = [];
  if (kind === 0) set = runs(F.range[0], F.range[1]).map((r) => poly(r, 'accent', false, 4));
  else if (kind === 1) set = F.circle ? [circ([0, 0], lenP(q), 'accent', true)] : runs(q0, F.range[1]).map((r) => poly(r, 'accent', false, 4));
  else if (kind === 2) {
    if (F.circle) set = [{ k: 'polyline', pts: curvePts((t) => clP(mulP(u2(t), lenP(q) + 0.45)), 0, 360, 36), closed: true, fill: true, role: 'accent', width: 1.5, holes: [curvePts((t) => clP(mulP(u2(t), lenP(q) - 0.45)), 0, 360, 36)] }];
    else { const up = curvePts((x) => addP(cv(x), [0, 0.45]), -3.6, 3.6, 24), dn = curvePts((x) => addP(cv(x), [0, -0.45]), 3.6, -3.6, 24); set = [{ ...poly([...up, ...dn].map(clP), 'accent', true, 1.5, true), opacity: 0.7 }]; }
  } else set = [{ ...rect(-3.5, -2, 3.5, 2, 'accent', true), opacity: 0.6 }];
  return card([-3.8, -2.2, 3.8, 2.2], fieldEl(F.f, 'fixed', 1, undefined, [-3.5, -2, 3.5, 2], 0.45), ...set, pt(q, 'given', undefined, 6));
}
P.push(defineProbe<{ k: number; q: V2; order: number[] }, number>({
  id: 'nonholonomic.one-dim-involutive/one-input-reach', concept: 'nonholonomic.one-dim-involutive', pattern: 'pick-picture',
  prompt: 'With one input, where can q go?', difficulty: 2,
  generate: (r) => {
    const k = r.int(0, 2);
    const q: V2 = k === 1 ? clP(mulP(u2(r.pick([0, 60, 120, 200, 300])), r.pick([1.2, 1.5]))) : [r.pick([-1, -0.5, 0.5]), r.pick([-0.5, 0, 0.5])];
    return { k, q, order: r.shuffle([0, 1, 2, 3]) };
  },
  scene: ({ k, q }) => scene2([-6.6, -3.2, 6.6, 3.2], fieldEl(ONE_F[k]!.f, 'fixed', 1, undefined, [-4, -3, 4, 3], 0.7), pt(q, 'given', 'q', 8),
    txt([-5.3, 2.5], ONE_F[k]!.lab, 'given', 18), txt([-5.3, 1.8], 'q̇ = f(q) u', 'accent', 18), txt([-5.3, 1.1], 'u: any sign', 'accent', 16)),
  widget: ({ k, q, order }) => ({ k: 'choice', options: order.map((j) => reachCard(k, q, j)) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ k, q }) => { const F = ONE_F[k]!; return [...clipRuns(curvePts((s) => clP(F.curve(q)(s)), F.range[0], F.range[1], 60), [-6.5, -3.1, 6.5, 3.1]).map((r) => poly(r, 'truth', false, 4)), truthText([5.2, -2.6], 'one curve', 20)]; },
  hints: ({ k, q }) => {
    const F = ONE_F[k]!, d = unitP(F.f(q)), cv = F.curve(q), q0 = F.circle ? Math.atan2(q[1], q[0]) / D : q[0], w = F.circle ? 35 : 0.8;
    return [
      [ring(q, 0.45)],
      [nudge(q, clP(addP(q, mulP(d, 1.2))), '+u'), nudge(q, clP(addP(q, mulP(d, -1.2))), '−u')],
      [note([5.2, 2.5], 'velocity always ∥ f')],
      [poly(curvePts((s) => clP(cv(s)), q0 - w, q0 + w, 12), 'hint', false, 3, false, true)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 3, hint: () => [note([5.2, -2.6], 'one input: one direction')] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([5.2, -2.6], 'no sideways step at all')] },
    { test: (p, { order }) => order[p] === 1, hint: () => [note([5.2, -2.6], 'u can be negative')] },
  ],
}));

// ═════════════ Lie algebra axioms ═════════════
const LIE_POOL: { f: string; sub: string; ok: boolean }[] = [
  { f: 'AB − BA', sub: 'A, B matrices', ok: true }, { f: 'a × b', sub: 'a, b in R³', ok: true },
  { f: 'a · b', sub: 'a, b in R³', ok: false }, { f: 'AB', sub: 'A, B matrices', ok: false },
  { f: 'AB + BA', sub: 'A, B matrices', ok: false }, { f: '[f, g]', sub: 'vector fields', ok: true },
  { f: 'a + b', sub: 'a, b in R³', ok: false }, { f: '2(AB − BA)', sub: 'A, B matrices', ok: true },
];
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'nonholonomic.lie-algebra-def/pick-brackets', concept: 'nonholonomic.lie-algebra-def', pattern: 'pick-picture',
  prompt: 'Pick every product that is a Lie bracket.', difficulty: 2,
  generate: (r) => ({ ks: pick4(r, LIE_POOL.map((e) => e.ok)) }),
  scene: () => scene2([-7, -2.6, 7, 2.6],
    txt([0, 2.1], 'a Lie bracket is', 'given', 20),
    rect(-6.4, -0.25, -2.8, 0.85, 'fixed', false), txt([-4.6, 0.3], 'bilinear', 'given', 22),
    rect(-1.9, -0.25, 1.9, 0.85, 'fixed', false), txt([0, 0.3], '[x, y] = −[y, x]', 'given', 22),
    rect(2.8, -0.25, 6.4, 0.85, 'fixed', false), txt([4.6, 0.3], 'Jacobi holds', 'given', 22)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => textCard(LIE_POOL[k]!.f, 30, 'given', LIE_POOL[k]!.sub)) }),
  truth: ({ ks }) => ks.map((k, i) => (LIE_POOL[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([0, -1.9], ks.map((k) => (LIE_POOL[k]!.ok ? '✓' : '✗')).join('   '), 24)],
  hints: () => [
    [box([0, 0.3], 4.2, 1.4)],
    [note([0, -1.0], 'swap → minus sign?')],
    [note([-4.6, -1.0], 'so [x, x] = 0')],
    [note([4.6, -1.0], 'test with x = y')],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, i) => k === 3 && p.includes(i)), hint: () => [note([0, -1.9], 'AB ≠ −BA in general')] },
    { test: (p, { ks }) => ks.some((k, i) => k === 2 && p.includes(i)), hint: () => [note([0, -1.9], 'a · b = b · a: symmetric')] },
    { test: (p, { ks }) => ks.some((k, i) => k === 1 && !p.includes(i)), hint: () => [note([0, -1.9], 'b × a = −(a × b)')] },
  ],
}));

P.push(defineProbe<{ a: V3; b: V3 }, V3>({
  id: 'nonholonomic.lie-algebra-def/cross-swap', concept: 'nonholonomic.lie-algebra-def', pattern: 'place-point',
  prompt: 'Given a × b, drag the tip of b × a.', difficulty: 1,
  generate: (r) => {
    for (let t = 0; t < 300; t++) {
      const a: V3 = [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)], b: V3 = [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)], c = cross(a, b);
      if (norm(a) >= 1 && norm(b) >= 1 && norm(c) >= 1 && norm(c) <= 1.8) return { a, b };
    }
    return { a: [1, 0, 0], b: [0, 1, 0] };
  },
  scene: ({ a, b }) => {
    const c = clP3(cross(a, b));
    return scene3([{ k: 'floor', size: 4, step: 0.5 }, a3([0, 0, 0], a, 'given', 'a'), a3([0, 0, 0], b, 'given', 'b'), a3([0, 0, 0], c, 'accent', 'a × b'), p3([0, 0, 0], 'given')], { distance: 6, target: [0, 0, 0] });
  },
  widget: () => ({ k: 'point3', start: [0.6, -0.6, 0.6] }),
  truth: ({ a, b }) => clP3(cross(b, a)),
  tolerance: 0.25,
  live: (_i, p) => (norm(p) < 0.05 ? [] : [a3([0, 0, 0], p as V3, 'pred', undefined, 2.5)]),
  reveal: ({ a, b }) => [a3([0, 0, 0], clP3(cross(b, a)), 'truth', 'b × a')],
  hints: ({ a, b }) => {
    const c = clP3(cross(a, b)), ua = normalize(a), ub = normalize(b);
    const arc: V3[] = Array.from({ length: 9 }, (_, k) => clP3(mul3(normalize(add3(mul3(ub as unknown as V3, 1 - k / 8), mul3(ua as unknown as V3, k / 8))) as unknown as V3, 0.7)));
    return [
      [ring3(c, 0.2)],
      [note3(mul3(c, 1.4), 'swap the order')],
      [{ k: 'axis3', point: [0, 0, 0], dir: c, length: 4.5, role: 'hint', solid: true, width: 2 }],
      [{ k: 'path3', pts: arc, role: 'hint', width: 3 }, a3(arc[7]!, arc[8]!, 'hint', 'b turns to a', 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => dst(p, cross(a, b)) < 0.25, hint: ({ a, b }) => [note3(mul3(clP3(cross(a, b)), 1.6), 'swapping flips the sign')] },
    { test: (p) => norm(p) < 0.25, hint: () => [note3([0, 0, 1.5], 'only a × a = 0')] },
  ],
}));

// ═════════════ Lie algebra generated by fields ═════════════
const GEN: { l1: string; l2: string; br: string; g1: Fld; g2: Fld }[] = [
  { l1: '(1, 0, 0)', l2: '(0, 1, x)', br: '(0, 0, 1)', g1: () => [1, 0, 0], g2: (q) => [0, 1, q[0]!] },
  { l1: '(1, 0, 0)', l2: '(0, 1, 0)', br: '(0, 0, 0)', g1: () => [1, 0, 0], g2: () => [0, 1, 0] },
  { l1: '(1, 0, 0)', l2: '(0, 1, x²)', br: '(0, 0, 2x)', g1: () => [1, 0, 0], g2: (q) => [0, 1, q[0]! * q[0]!] },
  { l1: '(cos z, sin z, 0)', l2: '(0, 0, 1)', br: '(sin z, −cos z, 0)', g1: (q) => [Math.cos(q[2]!), Math.sin(q[2]!), 0], g2: () => [0, 0, 1] },
  { l1: '(1, 0, y)', l2: '(0, 1, x)', br: '(0, 0, 0)', g1: (q) => [1, 0, q[1]!], g2: (q) => [0, 1, q[0]!] },
  { l1: '(1, 0, 0)', l2: '(x, 0, 0)', br: '(1, 0, 0)', g1: () => [1, 0, 0], g2: (q) => [q[0]!, 0, 0] },
];
const genRank = (k: number, q: V3) => { const E = GEN[k]!; return rankOf([E.g1([...q]), E.g2([...q]), brk(E.g1, E.g2)([...q])]); };
P.push(defineProbe<{ k: number; q: V3 }, number>({
  id: 'nonholonomic.generated-lie-algebra/rank-after-bracket', concept: 'nonholonomic.generated-lie-algebra', pattern: 'count',
  prompt: 'Rank at q after one bracket round?', difficulty: 3,
  generate: (r) => {
    const k = r.int(0, GEN.length - 1);
    return { k, q: [k === 2 ? r.pick([0, 0, 1, -1]) : r.int(-1, 1), r.int(-1, 1), k === 3 ? r.pick([0.5, 1, 1.5]) : 1] };
  },
  scene: ({ k, q }) => {
    const E = GEN[k]!, a = clP3(E.g1([...q])), b = clP3(E.g2([...q]));
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      a3(q, add3(q, mul3(a, 1.3)), 'given', 'g₁'), a3(q, add3(q, mul3(b, 1.3)), 'accent', 'g₂'), p3(q, 'given', `q = ${vs(q)}`),
      t3([q[0], q[1], 3.1], `g₁ = ${E.l1}`, 'given', 17), t3([q[0], q[1], 2.7], `g₂ = ${E.l2}`, 'accent', 17),
    ], { distance: 5, target: [q[0], q[1], 1.6] });
  },
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ k, q }) => genRank(k, q),
  reveal: ({ k, q }) => { const b = clP3(brk(GEN[k]!.g1, GEN[k]!.g2)([...q])); return [...(norm(b) > 1e-6 ? [a3(q, add3(q, mul3(b, 0.9)), 'truth', '[g₁, g₂]')] : []), t3(add3(q, [0, 0, -0.5]), `rank ${genRank(k, q)}`, 'truth', 18)]; },
  hints: ({ k, q }) => {
    const E = GEN[k]!, b = clP3(brk(E.g1, E.g2)([...q]));
    return [
      [ring3(q, 0.22)],
      [note3([q[0], q[1], 2.3], 'add [g₁, g₂]')],
      [note3([q[0], q[1], 1.95], `[g₁, g₂] = ${E.br}`)],
      [norm(b) > 1e-6 ? a3(q, add3(q, mul3(b, 0.9)), 'hint', 'new arrow', 2.5) : note3(add3(q, [0, 0, -0.4]), 'zero here')],
    ];
  },
  misconceptions: [
    { test: (p, { k, q }) => p === 3 && genRank(k, q) === 2, hint: ({ q }) => [note3([q[0], q[1], 1.6], 'bracket adds nothing here')] },
    { test: (p, { k, q }) => p === 2 && genRank(k, q) === 3, hint: ({ q }) => [note3([q[0], q[1], 1.6], 'bracket leaves their plane')] },
    { test: (p, { k, q }) => p === 2 && genRank(k, q) === 1, hint: ({ q }) => [note3([q[0], q[1], 1.6], 'g₁ and g₂ are parallel')] },
  ],
}));

const MEMB: { lab: string; ok: boolean }[] = [
  { lab: 'f − g', ok: true }, { lab: '[f, g]', ok: true }, { lab: '2f + [f, g]', ok: true }, { lab: '[f, [f, g]]', ok: true }, { lab: '3g', ok: true },
  { lab: 'x f', ok: false }, { lab: '(0, 1, 0)', ok: false }, { lab: 'y g', ok: false }, { lab: '(0, 0, x)', ok: false },
];
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'nonholonomic.generated-lie-algebra/pick-members', concept: 'nonholonomic.generated-lie-algebra', pattern: 'pick-picture',
  prompt: 'Pick every field in the algebra of f, g.', difficulty: 4,
  generate: (r) => ({ ks: pick4(r, MEMB.map((e) => e.ok)) }),
  scene: () => {
    const c: Cam = { ...CAM, o: [-3, -0.4], s: 1.3 };
    return scene2([-7, -2.8, 7, 2.8],
      ...[-1.2, 0, 1.2].flatMap((x): El2[] => { const q: V3 = [x * 0.9, x, 0]; return [
        { k: 'arrow', from: prj(q, c), to: prj(add3(q, [0.8, 0, 0]), c), role: 'given', width: 2.5 },
        { k: 'arrow', from: prj(q, c), to: prj(add3(q, [0, 0.8, 0.8 * x * 0.9]), c), role: 'accent', width: 2.5 },
        { k: 'arrow', from: prj(q, c), to: prj(add3(q, [0, 0, 0.8]), c), role: 'fixed', width: 2.5 }]; }),
      ...axes3({ ...c, o: [-6.2, -2] }, 0.6),
      txt([3.6, 2.0], 'f = (1, 0, 0)', 'given', 18), txt([3.6, 1.3], 'g = (0, 1, x)', 'accent', 18), txt([3.6, 0.6], '[f, g] = (0, 0, 1)', 'fixed', 18),
      txt([3.6, -0.6], 'a f + b g + c[f, g]', 'given', 18));
  },
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => textCard(MEMB[k]!.lab, 30)) }),
  truth: ({ ks }) => ks.map((k, i) => (MEMB[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([3.6, -2.3], ks.map((k) => (MEMB[k]!.ok ? '✓' : '✗')).join('   '), 24)],
  hints: () => [
    [box([3.6, -0.6], 5.2, 0.7)],
    [note([3.6, -1.3], 'a, b, c: numbers')],
    [note([-3, 2.4], '[f, [f, g]] = 0')],
    [note([-3, -2.4], 'x f: x varies')],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, i) => (k === 5 || k === 7) && p.includes(i)), hint: () => [note([3.6, -2.3], 'coefficients must be constants')] },
    { test: (p, { ks }) => ks.some((k, i) => k === 6 && p.includes(i)), hint: () => [note([3.6, -2.3], 'g − x[f, g]: x varies')] },
  ],
}));

// ═════════════ integrable distributions ═════════════
const INTG: (Pair3 & { h: string; h4: string })[] = [
  { l1: '(1, 0, 0)', l2: '(0, 1, 0)', g1: () => [1, 0, 0], g2: () => [0, 1, 0], h: 'h = z', h4: 'z never changes' },
  { l1: '(1, 0, 0)', l2: '(0, 0, 1)', g1: () => [1, 0, 0], g2: () => [0, 0, 1], h: 'h = y', h4: 'y never changes' },
  { l1: '(1, 0, y)', l2: '(0, 1, x)', g1: (q) => [1, 0, q[1]!], g2: (q) => [0, 1, q[0]!], h: 'h = z − xy', h4: 'ż = y ẋ + x ẏ' },
  { l1: '(1, 0, 0)', l2: '(0, 1, y)', g1: () => [1, 0, 0], g2: (q) => [0, 1, q[1]!], h: 'h = z − y²/2', h4: 'ż = y ẏ' },
  { l1: '(1, 0, 2x)', l2: '(0, 1, 0)', g1: (q) => [1, 0, 2 * q[0]!], g2: () => [0, 1, 0], h: 'h = z − x²', h4: 'ż = 2x ẋ' },
  { l1: '(0, 1, 0)', l2: '(0, 0, 1)', g1: () => [0, 1, 0], g2: () => [0, 0, 1], h: 'h = x', h4: 'x never changes' },
];
P.push(defineProbe<{ k: number; opts: number[]; ans: number }, number>({
  id: 'nonholonomic.integrable-distribution/guess-h', concept: 'nonholonomic.integrable-distribution', pattern: 'pick-picture',
  prompt: 'Which h is constant along Δ?', difficulty: 3,
  generate: (r) => {
    const k = r.int(0, INTG.length - 1), wrong = r.shuffle(INTG.map((_, i) => i).filter((i) => i !== k)).slice(0, 3);
    const s = shuffled(r, k, wrong);
    return { k, opts: s.options, ans: s.answer };
  },
  scene: ({ k }) => {
    const E = INTG[k]!, c: Cam = { ...PCAM, o: [-2.6, 0.2], s: 1.5 };
    return scene2([-7, -3.3, 7, 3.3], ...planeField(E.g1, E.g2, c, 'accent', 0.42, CARD_PTS), ...axes3({ ...c, o: [-5.8, -2.3] }, 0.8),
      txt([3.8, 1.8], `g₁ = ${E.l1}`, 'given', 18), txt([3.8, 1.1], `g₂ = ${E.l2}`, 'given', 18), txt([3.8, 0.1], 'L_g h = 0 for both', 'accent', 17));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((j) => textCard(INTG[j]!.h, 30)) }),
  truth: ({ ans }) => ans,
  reveal: ({ k }) => [truthText([3.8, -1.3], INTG[k]!.h, 26), truthText([3.8, -2.1], 'level sets hold Δ', 16)],
  hints: ({ k }) => [
    [box([3.8, 1.45], 4.6, 1.4)],
    [note([3.8, -0.7], 'h flat along g₁')],
    [note([3.8, -1.4], 'and flat along g₂')],
    [note([3.8, -2.4], INTG[k]!.h4)],
  ],
  misconceptions: [{ test: (p, { ans }) => p !== ans, hint: () => [note([-2.6, 2.8], 'test L_g h on each')] }],
}));

type Cand = { lab: string; ok: boolean; kind: 'lin' | 'circ' | 'para'; a?: number; b?: number; k?: number };
const INTB: { lab: string; f: (p: V2) => V2; cands: Cand[] }[] = [
  { lab: 'f = (1, 1)', f: () => [1, 1], cands: [
    { lab: 'h = x − y', ok: true, kind: 'lin', a: 1, b: -1 }, { lab: 'h = 2y − 2x', ok: true, kind: 'lin', a: -2, b: 2 }, { lab: 'h = (x − y)²', ok: true, kind: 'lin', a: 1, b: -1 },
    { lab: 'h = x + y', ok: false, kind: 'lin', a: 1, b: 1 }, { lab: 'h = x', ok: false, kind: 'lin', a: 1, b: 0 }, { lab: 'h = y', ok: false, kind: 'lin', a: 0, b: 1 }] },
  { lab: 'f = (−y, x)', f: ([x, y]) => [-y, x], cands: [
    { lab: 'h = x² + y²', ok: true, kind: 'circ' }, { lab: 'h = x² + y² + 3', ok: true, kind: 'circ' }, { lab: 'h = √(x² + y²)', ok: true, kind: 'circ' },
    { lab: 'h = x', ok: false, kind: 'lin', a: 1, b: 0 }, { lab: 'h = x + y', ok: false, kind: 'lin', a: 1, b: 1 }, { lab: 'h = y', ok: false, kind: 'lin', a: 0, b: 1 }] },
  { lab: 'f = (1, 0)', f: () => [1, 0], cands: [
    { lab: 'h = y', ok: true, kind: 'lin', a: 0, b: 1 }, { lab: 'h = 3y + 1', ok: true, kind: 'lin', a: 0, b: 3 }, { lab: 'h = y³', ok: true, kind: 'lin', a: 0, b: 1 },
    { lab: 'h = x', ok: false, kind: 'lin', a: 1, b: 0 }, { lab: 'h = x + y', ok: false, kind: 'lin', a: 1, b: 1 }, { lab: 'h = x − y', ok: false, kind: 'lin', a: 1, b: -1 }] },
  { lab: 'f = (1, 2x)', f: ([x]) => [1, 2 * x], cands: [
    { lab: 'h = y − x²', ok: true, kind: 'para', k: 1 }, { lab: 'h = 2x² − 2y', ok: true, kind: 'para', k: 1 },
    { lab: 'h = y', ok: false, kind: 'lin', a: 0, b: 1 }, { lab: 'h = y + x²', ok: false, kind: 'para', k: -1 }, { lab: 'h = x', ok: false, kind: 'lin', a: 1, b: 0 }] },
];
const LBOX = [-2.1, -2.1, 2.1, 2.1] as const;
function levelCurves(c: Cand): V2[][] {
  if (c.kind === 'circ') return [0.7, 1.3, 1.9].map((r) => curvePts((t) => clP(mulP(u2(t), r)), 0, 360, 32));
  if (c.kind === 'para') return [-2, -1, 0, 1].flatMap((c0) => clipRuns(curvePts((x) => [x, c.k! * x * x + c0], -2.1, 2.1, 20), LBOX));
  const a = c.a!, b = c.b!, L = Math.hypot(a, b), d: V2 = [-b / L, a / L], nn: V2 = [a / L, b / L];
  return [-2.4, -1.6, -0.8, 0, 0.8, 1.6, 2.4].flatMap((s) => clipRuns(curvePts((t) => addP(mulP(nn, s), mulP(d, t)), -4, 4, 16), LBOX));
}
const shiftRuns = (runs: V2[][], dx: number) => runs.map((r) => r.map((p): V2 => [cl(p[0] + dx), p[1]]));
P.push(defineProbe<{ k: number; cs: number[] }, number[]>({
  id: 'nonholonomic.integrable-distribution/pick-constant', concept: 'nonholonomic.integrable-distribution', pattern: 'pick-picture',
  prompt: 'Pick every h that stays constant along f.', difficulty: 2,
  generate: (r) => { const k = r.int(0, INTB.length - 1); return { k, cs: pick4(r, INTB[k]!.cands.map((c) => c.ok)) }; },
  scene: ({ k }) => scene2([-7, -3.2, 7, 3.2], fieldEl(INTB[k]!.f, 'accent', 1, undefined, [-3, -3, 3, 3]),
    txt([-5.2, 2.5], INTB[k]!.lab, 'accent', 20), txt([5.2, 2.5], 'L_f h = 0 ?', 'given', 20), txt([5.2, 1.7], 'h: level curves', 'given', 16)),
  widget: ({ k, cs }) => ({ k: 'pick', options: cs.map((j) => {
    const C = INTB[k]!.cands[j]!, cx = -2.2;
    return card([-4.7, -2.5, 4.7, 2.5], rect(cx - 2.2, -2.2, cx + 2.2, 2.2, 'fixed', false),
      ...shiftRuns(levelCurves(C), cx).map((r) => poly(r, 'given', false, 1.6)),
      fieldEl((p) => INTB[k]!.f([p[0] - cx, p[1]]), 'accent', 1, undefined, [cx - 1.9, -1.9, cx + 1.9, 1.9]),
      txt([2.4, 0], C.lab, 'given', 17));
  }) }),
  truth: ({ k, cs }) => cs.map((j, i) => (INTB[k]!.cands[j]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ k, cs }) => [truthText([5.2, -2.4], cs.map((j) => (INTB[k]!.cands[j]!.ok ? '✓' : '✗')).join('   '), 24)],
  hints: () => [
    [note([5.2, 0.9], 'arrows vs curves')],
    [note([5.2, 0.2], 'along, not across')],
    [note([5.2, -0.5], 'L_f h = ∇h · f')],
    [note([5.2, -1.2], 'F(good h) works too')],
  ],
  misconceptions: [{ test: (p, { k, cs }) => cs.some((j, i) => !INTB[k]!.cands[j]!.ok && p.includes(i)), hint: () => [note([-5.2, -2.4], 'its curves cross the arrows')] }],
}));

// ═════════════ integral manifolds ═════════════
const SURF: { l1: string; l2: string; hlab: string; phi: (x: number, y: number) => number }[] = [
  { l1: '(1, 0, x)', l2: '(0, 1, 0)', hlab: 'z − x²/2', phi: (x) => (x * x) / 2 },
  { l1: '(1, 0, −x)', l2: '(0, 1, 0)', hlab: 'z + x²/2', phi: (x) => -(x * x) / 2 },
  { l1: '(1, 0, y/2)', l2: '(0, 1, x/2)', hlab: 'z − xy/2', phi: (x, y) => (x * y) / 2 },
  { l1: '(1, 0, −y/2)', l2: '(0, 1, −x/2)', hlab: 'z + xy/2', phi: (x, y) => -(x * y) / 2 },
  { l1: '(1, 0, 1/2)', l2: '(0, 1, −1/2)', hlab: 'z − (x − y)/2', phi: (x, y) => (x - y) / 2 },
  { l1: '(1, 0, 0)', l2: '(0, 1, 1/2)', hlab: 'z − y/2', phi: (_x, y) => y / 2 },
];
const sg = (k: number): [Fld, Fld] => { const f = SURF[k]!.phi, h = 1e-5; return [(q) => [1, 0, (f(q[0]! + h, q[1]!) - f(q[0]! - h, q[1]!)) / (2 * h)], (q) => [0, 1, (f(q[0]!, q[1]! + h) - f(q[0]!, q[1]! - h)) / (2 * h)]]; };
const wire = (k: number, c: number, role: Role, R = 1.8, opacity?: number): El3[] => {
  const f = SURF[k]!.phi, ts = [-R, -R / 2, 0, R / 2, R];
  const line = (pts: V3[]): El3 => ({ k: 'path3', pts, role, width: 2, ...(opacity !== undefined ? { opacity } : {}) });
  return [...[-R, 0, R].map((y0) => line(ts.flatMap((_, i) => Array.from({ length: i === 4 ? 1 : 3 }, (_, j) => { const x = ts[i]! + (j * R) / 6; return clP3([x, y0, f(x, y0) + c]); })))),
    ...[-R, 0, R].map((x0) => line(ts.flatMap((_, i) => Array.from({ length: i === 4 ? 1 : 3 }, (_, j) => { const y = ts[i]! + (j * R) / 6; return clP3([x0, y, f(x0, y) + c]); }))))];
};
const surfPatches = (k: number, z = 0.25, pts: number[] = [-1.5, 0, 1.5]): El3[] => {
  const [g1, g2] = sg(k);
  return pts.flatMap((x) => pts.map((y) => patch3([x, y, z], g1([x, y, z]), g2([x, y, z]), 0.3, 'accent', 1.6)));
};
P.push(defineProbe<{ k: number; q: V3; c: number }, number>({
  id: 'nonholonomic.integral-manifold/surface-through-q', concept: 'nonholonomic.integral-manifold', pattern: 'set-value',
  prompt: 'Where does q’s surface meet the z-axis?', difficulty: 3,
  generate: (r) => {
    const k = r.int(0, SURF.length - 1);
    for (let t = 0; t < 100; t++) {
      const x = r.pick([-1.5, -1, 1, 1.5]), y = r.pick([-1.5, -1, 1, 1.5]), c = r.pick([-0.5, -0.25, 0.25, 0.5, 0.75, 1, 1.25, 1.5]);
      const z = cl(c + SURF[k]!.phi(x, y));
      if (z >= 0.3 && z <= 2.6 && Math.abs(z - c) > 0.2) return { k, q: [x, y, z], c };
    }
    return { k, q: [1, 1, cl(1 + SURF[k]!.phi(1, 1))], c: 1 };
  },
  scene: ({ k, q }) => scene3([
    { k: 'floor', size: 5, step: 0.5 }, ...surfPatches(k),
    { k: 'axis3', point: [0, 0, 0.9], dir: [0, 0, 1], length: 4.2, role: 'fixed', solid: true, width: 2.5 }, t3([0.35, 0, 2.85], 'z-axis', 'fixed', 15),
    p3(q, 'given', 'q', 0.09), { k: 'segment3', a: [q[0], q[1], 0], b: q, role: 'fixed', width: 1.5, dash: true },
    t3([0, -2.6, 3.0], `g₁ = ${SURF[k]!.l1}`, 'accent', 16), t3([0, -2.6, 2.6], `g₂ = ${SURF[k]!.l2}`, 'accent', 16),
  ], { distance: 7.5, target: [0, 0, 1.1] }),
  widget: () => ({ k: 'value', min: -2, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ c }) => c,
  live: ({ k }, p) => [...wire(k, p, 'pred', 1.8, 0.7), p3([0, 0, p], 'pred', undefined, 0.08)],
  reveal: ({ k, c }) => [...wire(k, c, 'truth'), p3([0, 0, c], 'truth', `z = ${n(c)}`, 0.1)],
  hints: ({ k, q, c }) => {
    const f = SURF[k]!.phi;
    return [
      [ring3(q, 0.22)],
      [note3(add3(q, [0, 0, 0.5]), 'surface follows patches')],
      [{ k: 'path3', pts: Array.from({ length: 9 }, (_, i) => { const x = q[0] * (1 - i / 8); return clP3([x, q[1], f(x, q[1]) + c]); }), role: 'hint', width: 3.5 }],
      [note3([0, 0, -0.5], `${SURF[k]!.hlab}: same at q`)],
    ];
  },
  misconceptions: [
    { test: (p, { q }) => Math.abs(p - q[2]) < 0.13, hint: () => [note3([0, 0, 3.2], 'surface tilts with Δ')] },
    { test: (p, { k, q }) => Math.abs(p - (q[2] + SURF[k]!.phi(q[0], q[1]))) < 0.13, hint: () => [note3([0, 0, 3.2], 'subtract, do not add')] },
  ],
}));

P.push(defineProbe<{ k: number; q: V3; e: V2; c: number; bend: number }, number>({
  id: 'nonholonomic.integral-manifold/stay-on-surface', concept: 'nonholonomic.integral-manifold', pattern: 'set-value',
  prompt: 'The path follows Δ. How high does it end?', difficulty: 3,
  generate: (r) => {
    const k = r.int(0, 3);
    for (let t = 0; t < 200; t++) {
      const x = r.int(-2, 2), y = r.int(-2, 2), ex = r.int(-2, 2), ey = r.int(-2, 2), c = r.pick([0.5, 1, 1.5]);
      const z = cl(c + SURF[k]!.phi(x, y)), ze = cl(c + SURF[k]!.phi(ex, ey));
      if (Math.hypot(ex - x, ey - y) >= 2 && z >= 0 && z <= 2.75 && ze >= -0.75 && ze <= 3 && Math.abs(ze - z) >= 0.5) return { k, q: [x, y, z], e: [ex, ey], c, bend: r.pick([-0.7, 0.7]) };
    }
    return { k: 0, q: [0, 0, 1], e: [2, 0], c: 1, bend: 0.7 };
  },
  scene: ({ k, q, e, bend }) => {
    const sh = floorPath(q, e, bend);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, ...surfPatches(k, 0.02, [-2, 0, 2]),
      p3(q, 'given', 'q', 0.09), { k: 'segment3', a: [q[0], q[1], 0], b: q, role: 'fixed', width: 1.5, dash: true },
      { k: 'path3', pts: sh, role: 'given', width: 2.5, dash: true }, a3(sh[sh.length - 3]!, sh[sh.length - 1]!, 'given', undefined, 2.5),
      p3([e[0], e[1], 0], 'fixed', 'path end (below)', 0.06),
      t3([0, -2.8, 3.1], `g₁ = ${SURF[k]!.l1}`, 'accent', 16), t3([0, -2.8, 2.7], `g₂ = ${SURF[k]!.l2}`, 'accent', 16),
    ], { distance: 8, target: [0, 0, 0.9] });
  },
  widget: ({ q }) => ({ k: 'value', min: -1, max: 3.5, step: 0.25, start: q[2], display: 'slider' }),
  truth: ({ k, e, c }) => cl(c + SURF[k]!.phi(e[0], e[1])),
  live: ({ e }, p) => [p3([e[0], e[1], p], 'pred', undefined, 0.08), { k: 'segment3', a: [e[0], e[1], 0], b: [e[0], e[1], p], role: 'pred', width: 1.5, dash: true }],
  reveal: ({ k, q, e, c, bend }) => {
    const lift = floorPath(q, e, bend).map((p) => clP3([p[0], p[1], c + SURF[k]!.phi(p[0], p[1])]));
    return [{ k: 'path3', pts: lift, role: 'truth', width: 3.5 }, p3(lift[lift.length - 1]!, 'truth', 'end', 0.09)];
  },
  hints: ({ k, q, e, c, bend }) => [
    [ring3([e[0], e[1], 0], 0.22)],
    [note3(add3(q, [0, 0, 0.55]), 'stays on q’s surface')],
    [note3([0, -2.8, 2.3], `${SURF[k]!.hlab} is fixed`)],
    [{ k: 'path3', pts: floorPath(q, e, bend).slice(0, 9).map((p) => clP3([p[0], p[1], c + SURF[k]!.phi(p[0], p[1])])), role: 'hint', width: 3.5 }],
  ],
  misconceptions: [{ test: (p, { q }) => Math.abs(p - q[2]) < 0.13, hint: ({ q }) => [note3(add3(q, [0, 0, 0.9]), 'the surface bends: height changes')] }],
}));
function floorPath(q: V3, e: V2, bend: number): V3[] {
  const d: V2 = [e[0] - q[0], e[1] - q[1]], L = lenP(d) || 1, nrm: V2 = [-d[1] / L, d[0] / L];
  return Array.from({ length: 17 }, (_, i) => { const s = i / 16, w = bend * Math.sin(Math.PI * s) + 0.25 * Math.sin(3 * Math.PI * s); return clP3([q[0] + d[0] * s + nrm[0] * w, q[1] + d[1] * s + nrm[1] * w, 0]); });
}

// ═════════════ Frobenius ═════════════
const FROB: { l1: string; l2: string; rule: string; A: (x: number, y: number) => number; B: (x: number, y: number) => number; curl: number }[] = [
  { l1: '(1, 0, 0)', l2: '(0, 1, x)', rule: 'ż = x ẏ', A: () => 0, B: (x) => x, curl: 1 },
  { l1: '(1, 0, −y)', l2: '(0, 1, 0)', rule: 'ż = −y ẋ', A: (_x, y) => -y, B: () => 0, curl: 1 },
  { l1: '(1, 0, y)', l2: '(0, 1, x)', rule: 'ż = y ẋ + x ẏ', A: (_x, y) => y, B: (x) => x, curl: 0 },
  { l1: '(1, 0, 0)', l2: '(0, 1, y)', rule: 'ż = y ẏ', A: () => 0, B: (_x, y) => y, curl: 0 },
  { l1: '(1, 0, −y/2)', l2: '(0, 1, x/2)', rule: 'ż = (x ẏ − y ẋ)/2', A: (_x, y) => -y / 2, B: (x) => x / 2, curl: 1 },
  { l1: '(1, 0, 2y)', l2: '(0, 1, 0)', rule: 'ż = 2y ẋ', A: (_x, y) => 2 * y, B: () => 0, curl: -2 },
  { l1: '(1, 0, 0)', l2: '(0, 1, −x)', rule: 'ż = −x ẏ', A: () => 0, B: (x) => -x, curl: -1 },
];
const FQ: V3 = [-0.5, -0.5, 1.2];
const loopLegs = (ccw: boolean): V2[] => (ccw ? [[1, 0], [0, 1], [-1, 0], [0, -1]] : [[0, 1], [1, 0], [0, -1], [-1, 0]]);
/** The lifted loop: legs 0..m-1, 8 steps each, z from ż = A ẋ + B ẏ. */
function liftLoop(k: number, ccw: boolean, m = 4): V3[] {
  const F = FROB[k]!, pts: V3[] = [FQ]; let [x, y, z] = FQ;
  for (const [dx, dy] of loopLegs(ccw).slice(0, m)) for (let s = 0; s < 8; s++) {
    const mx = x + dx / 16, my = y + dy / 16;
    z += F.A(mx, my) * (dx / 8) + F.B(mx, my) * (dy / 8); x += dx / 8; y += dy / 8;
    pts.push(clP3([x, y, z]));
  }
  return pts;
}
P.push(defineProbe<{ k: number; ccw: boolean }, number>({
  id: 'nonholonomic.frobenius/loop-climb', concept: 'nonholonomic.frobenius', pattern: 'set-value',
  prompt: 'After the square loop, how much higher?', difficulty: 3,
  generate: (r) => ({ k: r.int(0, FROB.length - 1), ccw: r() < 0.5 }),
  scene: ({ k, ccw }) => {
    const F = FROB[k]!, legs = loopLegs(ccw), corners: V2[] = [[FQ[0], FQ[1]]];
    for (const l of legs) corners.push(addP(corners[corners.length - 1]!, l));
    const g1: Fld = (q) => [1, 0, F.A(q[0]!, q[1]!)], g2: Fld = (q) => [0, 1, F.B(q[0]!, q[1]!)];
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'path3', pts: corners.map((c) => [c[0], c[1], 0] as V3), closed: true, role: 'fixed', width: 2 },
      ...legs.map((l, i): El3 => { const a = corners[i]!; return a3([a[0] + l[0] * 0.3, a[1] + l[1] * 0.3, 0], [a[0] + l[0] * 0.7, a[1] + l[1] * 0.7, 0], 'accent', i === 0 ? '1st leg' : undefined, 2.5); }),
      ...corners.slice(0, 4).map((c) => patch3([c[0], c[1], FQ[2]], g1([c[0], c[1], 0]), g2([c[0], c[1], 0]), 0.22, 'accent', 1.5)),
      p3(FQ, 'given', 'start', 0.08), { k: 'segment3', a: [FQ[0], FQ[1], 0], b: FQ, role: 'fixed', width: 1.5, dash: true },
      t3([0, 0, 2.55], `g₁ = ${F.l1}, g₂ = ${F.l2}`, 'accent', 16), t3([0, 0, 2.15], F.rule, 'given', 17),
    ], { distance: 6, target: [0, 0, 1] });
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.25, start: 0.5, display: 'slider' }),
  truth: ({ k, ccw }) => (ccw ? 1 : -1) * FROB[k]!.curl,
  live: (_i, p) => [p3([FQ[0], FQ[1], FQ[2] + p], 'pred', 'end', 0.08)],
  reveal: ({ k, ccw }) => { const L = liftLoop(k, ccw), dz = (ccw ? 1 : -1) * FROB[k]!.curl; return [{ k: 'path3', pts: L, role: 'truth', width: 3.5 }, p3(L[L.length - 1]!, 'truth', undefined, 0.09), t3([0, 0, 2.3], dz === 0 ? 'loop closes: surfaces' : 'gap: no surfaces', 'truth', 16)]; },
  hints: ({ k, ccw }) => {
    const L = liftLoop(k, ccw);
    return [
      [ring3(FQ, 0.2)],
      [note3([FQ[0], FQ[1], FQ[2] + 0.5], 'climb per leg')],
      [{ k: 'path3', pts: L.slice(0, 17), role: 'hint', width: 3.5 }],
      [{ k: 'path3', pts: L.slice(16, 25), role: 'hint', width: 3.5 }],
    ];
  },
  misconceptions: [
    { test: (p, { k, ccw }) => FROB[k]!.curl !== 0 && Math.abs(p + (ccw ? 1 : -1) * FROB[k]!.curl) < 0.13, hint: () => [note3([0, 0, 3.5], 'check the loop direction')] },
    { test: (p, { k }) => FROB[k]!.curl !== 0 && Math.abs(p) < 0.13, hint: () => [note3([0, 0, 3.5], 'the climbs do not cancel')] },
    { test: (p, { k }) => FROB[k]!.curl === 0 && Math.abs(p) >= 0.13, hint: () => [note3([0, 0, 3.5], 'here the climbs cancel')] },
  ],
}));

const LEAF_CASES: { dim: number; n: number }[] = [{ dim: 2, n: 3 }, { dim: 2, n: 3 }, { dim: 1, n: 3 }, { dim: 1, n: 2 }];
const LEAF_PLANES = [0, 4, 7]; // involutive entries of INV_B: flat, (1,0,y),(0,1,x) … picked by index below
P.push(defineProbe<{ c: number; j: number }, number>({
  id: 'nonholonomic.frobenius/leaf-dimension', concept: 'nonholonomic.frobenius', pattern: 'count',
  prompt: 'Involutive Δ: what dimension are its leaves?', difficulty: 2,
  generate: (r) => ({ c: r.int(0, 3), j: r.int(0, 2) }),
  scene: ({ c, j }) => {
    const cam: Cam = { ...PCAM, o: [-2.2, 0.2], s: 1.5 };
    if (c <= 1) { const E = INV_B[[0, 5, 2][j]!]!; return scene2([-7, -3.3, 7, 3.3], ...planeField(E.g1, E.g2, cam, 'accent', 0.42, CARD_PTS), ...axes3({ ...cam, o: [-5.8, -2.3] }, 0.8), txt([4, 1.4], 'plane field in R³', 'given', 18), txt([4, 0.6], 'involutive', 'accent', 18)); }
    if (c === 2) { const g: Fld = [(q: Vn) => [1, 0, q[1]!], (q: Vn) => [1, 1, 0], (q: Vn) => [0, 1, q[0]!]][j]!; return scene2([-7, -3.3, 7, 3.3], ...lineField(g, cam, 'accent', 0.45, CARD_PTS), ...axes3({ ...cam, o: [-5.8, -2.3] }, 0.8), txt([4, 1.4], 'line field in R³', 'given', 18), txt([4, 0.6], 'involutive', 'accent', 18)); }
    const f = [([x, y]: V2): V2 => [-y, x], (): V2 => [1, 0.5], ([x]: V2): V2 => [1, x / 2]][j]!;
    return scene2([-7, -3.3, 7, 3.3], fieldEl(f, 'accent', 1, undefined, [-5, -3, 1, 3]), txt([4, 1.4], 'line field in R²', 'given', 18), txt([4, 0.6], 'involutive', 'accent', 18));
  },
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ c }) => LEAF_CASES[c]!.dim,
  reveal: ({ c }) => [truthText([4, -0.6], LEAF_CASES[c]!.dim === 2 ? 'leaves: surfaces (2)' : 'leaves: curves (1)', 20)],
  hints: ({ c }) => {
    const cam: Cam = { ...PCAM, o: [-2.2, 0.2], s: 1.5 };
    const two = LEAF_CASES[c]!.dim === 2;
    return [
      [ring(c === 3 ? [-2, 0] : prj([0, 0, 0], cam), 1)],
      [note([4, -1.4], 'leaf tangent to Δ')],
      [note([4, -2.1], two ? 'arrows per patch' : 'one arrow each')],
      [c === 3 ? note([-2, 2.8], 'arrows trace curves') : note(prj([0, 0, 0.9], cam), two ? 'patches form sheets' : 'segments form curves')],
    ];
  },
  misconceptions: [
    { test: (p, { c }) => p === LEAF_CASES[c]!.n, hint: () => [note([4, -2.8], 'leaves are thinner')] },
    { test: (p, { c }) => p === LEAF_CASES[c]!.n - LEAF_CASES[c]!.dim, hint: () => [note([4, -2.8], 'that counts labels')] },
  ],
}));
void LEAF_PLANES;

// ═════════════ foliation into leaves ═════════════
const FOL: { lab: string; z: (x: number, c: number) => number }[] = [
  { lab: 'h = z − x²/2', z: (x, c) => (x * x) / 2 + c }, { lab: 'h = z + x²/2', z: (x, c) => -(x * x) / 2 + c },
  { lab: 'h = z − x/2', z: (x, c) => x / 2 + c }, { lab: 'h = z + x', z: (x, c) => -x + c },
];
const FBOX = [-5.6, -3, 5.6, 3] as const;
P.push(defineProbe<{ k: number; xq: number; c0: number; x1: number }, V2>({
  id: 'nonholonomic.foliation/stay-on-leaf', concept: 'nonholonomic.foliation', pattern: 'place-point',
  prompt: 'Where does q’s leaf cross the dashed line?', difficulty: 2,
  generate: (r) => {
    const k = r.int(0, FOL.length - 1);
    for (let t = 0; t < 200; t++) {
      const xq = r.pick([-2, -1.5, -1]), c0 = r.pick([-1, 0, 0.5, 1]), x1 = r.pick([1, 1.5, 2, 2.5]);
      const zq = FOL[k]!.z(xq, c0), z1 = FOL[k]!.z(x1, c0);
      if (x1 !== -xq && Math.abs(zq) <= 2.7 && Math.abs(z1) <= 2.7 && Math.abs(z1 - zq) >= 0.4) return { k, xq, c0, x1 };
    }
    return { k: 2, xq: -2, c0: 0, x1: 2 };
  },
  scene: ({ k, xq, c0, x1 }) => scene2([-6, -3.3, 6, 3.3],
    seg([-5.6, 0], [5.6, 0], 'fixed', 1.2), seg([0, -3], [0, 3], 'fixed', 1.2), txt([5.75, -0.3], 'x', 'fixed', 14), txt([0.3, 3.1], 'z', 'fixed', 14),
    ...[-4, -3, -2, -1, 0, 1, 2, 3, 4].flatMap((c) => clipRuns(curvePts((x) => [x, FOL[k]!.z(x, c)], -5.6, 5.6, 40), FBOX).map((rn) => ({ ...poly(rn, 'accent', false, 1.5), opacity: 0.45 }))),
    seg([x1, -3], [x1, 3], 'given', 1.8, true), txt([x1, -3.05], `x = ${n(x1)}`, 'given', 14),
    pt([xq, cl(FOL[k]!.z(xq, c0))], 'given', 'q', 8),
    txt([-4.3, 2.7], FOL[k]!.lab, 'accent', 18), txt([-4.3, 2.1], 'move along Δ', 'given', 16)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  truth: ({ k, c0, x1 }) => [x1, cl(FOL[k]!.z(x1, c0))],
  tolerance: 0.25,
  reveal: ({ k, xq, c0, x1 }) => [poly(curvePts((x) => clP([x, FOL[k]!.z(x, c0)]), xq, x1, 24), 'truth', false, 3.5), truthPoint([x1, cl(FOL[k]!.z(x1, c0))], 'same leaf')],
  hints: ({ k, xq, c0, x1 }) => {
    const zq = FOL[k]!.z(xq, c0), z1 = FOL[k]!.z(x1, c0), d = unitP([1, (FOL[k]!.z(xq + 0.01, c0) - zq) / 0.01]);
    return [
      [ring([xq, zq], 0.4)],
      [nudge([xq, zq], clP(addP([xq, zq], mulP(d, 1.3))), 'along the leaf')],
      [seg([x1, cl(z1 - 0.9)], [x1, cl(z1 + 0.9)], 'hint', 6)],
      [poly(curvePts((x) => clP([x, FOL[k]!.z(x, c0)]), xq, (xq + x1) / 2, 20), 'hint', false, 3.5)],
    ];
  },
  misconceptions: [
    { test: (p, { k, xq, c0 }) => Math.abs(p[1] - FOL[k]!.z(xq, c0)) < 0.25, hint: () => [note([3.6, 2.7], 'stay on q’s leaf, not level')] },
    { test: (p, { k, c0, x1 }) => Math.abs(p[0] - x1) < 0.25 && Math.abs(p[1] - FOL[k]!.z(x1, c0)) >= 0.25, hint: () => [note([3.6, 2.7], 'that is another leaf')] },
  ],
}));

P.push(defineProbe<{ nn: number; k: number }, number>({
  id: 'nonholonomic.foliation/count-labels', concept: 'nonholonomic.foliation', pattern: 'count',
  prompt: 'How many numbers label each leaf?', difficulty: 2,
  generate: (r) => { const nn = r.int(3, 6); return { nn, k: r.int(1, nn - 1) }; },
  scene: ({ nn, k }) => {
    const c: Cam = { ...PCAM, o: [-3.4, -0.4], s: 1.2 };
    const sheet = (z: number): El2 => ({ ...poly([[-1.3, -1.3, z], [1.3, -1.3, z], [1.3, 1.3, z], [-1.3, 1.3, z]].map((p) => prj(p as unknown as V3, c)), 'fixed', true, 1.5, true), opacity: 0.8 });
    return scene2([-7, -3.3, 7, 3.3], sheet(-1), sheet(0), sheet(1),
      ...[-1, 0, 1].map((z) => { const rc = [[1.3, -1.3], [1.3, 1.3], [-1.3, 1.3], [-1.3, -1.3]].map(([x, y]) => prj([x!, y!, z], c)).reduce((a, b) => (b[0] > a[0] ? b : a)); return txt(addP(rc, [0.8, 0]), `h = ${z + 2}`, 'fixed', 15); }),
      txt([-3.4, -2.8], 'R³, planes', 'fixed', 15),
      txt([3.6, 1.5], `space R^${nn}`, 'given', 24), txt([3.6, 0.5], `dim Δ = ${k}`, 'accent', 24), txt([3.6, -0.4], 'involutive', 'given', 18));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ nn, k }) => nn - k,
  reveal: ({ nn, k }) => [truthText([3.6, -1.5], `${nn} − ${k} = ${nn - k}`, 24)],
  hints: ({ nn, k }) => [
    [box([3.6, 1.0], 4, 2)],
    [note([3.6, -1.4], `leaf: ${k} free directions`)],
    [note([-3.4, 2.6], 'R³, planes: 1 number')],
    [note([3.6, -2.2], `${nn} = ${k} + ?`)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === k, hint: () => [note([3.6, -2.9], 'k is the leaf size')] },
    { test: (p, { nn }) => p === nn, hint: () => [note([3.6, -2.9], 'only the missing directions')] },
  ],
}));

// ═════════════ one-forms ═════════════
const OMEGA: { lab: string; w: (p: V2) => V2 }[] = [
  { lab: 'ω = (y, −x)', w: ([x, y]) => [y, -x] }, { lab: 'ω = (−y, x)', w: ([x, y]) => [-y, x] },
  { lab: 'ω = (x, y)', w: ([x, y]) => [x, y] }, { lab: 'ω = (y, x)', w: ([x, y]) => [y, x] },
];
const FVEC: V2[] = [[1, 1], [1, 0], [0, 1], [1, -1]];
const pair = (w: V2, f: V2) => cl(w[0] * f[0] + w[1] * f[1]);
P.push(defineProbe<{ k: number; fi: number; pts: V2[] }, number[]>({
  id: 'nonholonomic.one-form/order-pairings', concept: 'nonholonomic.one-form', pattern: 'order-steps',
  prompt: 'Order P, Q, R by ω·f, smallest first.', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 300; t++) {
      const k = r.int(0, OMEGA.length - 1), fi = r.int(0, FVEC.length - 1);
      const pts: V2[] = [0, 1, 2].map(() => [r.int(-4, 4), r.int(-2, 2)]);
      const v = pts.map((p) => pair(OMEGA[k]!.w(p), FVEC[fi]!));
      if (new Set(v).size === 3 && !(v[0]! < v[1]! && v[1]! < v[2]!) && new Set(pts.map((p) => p.join())).size === 3 && v.every((x) => Math.abs(x) <= 8)) return { k, fi, pts };
    }
    return { k: 0, fi: 0, pts: [[2, 0], [0, 1], [-1, -1]] };
  },
  scene: ({ k, fi, pts }) => scene2([-7.2, -3.4, 7.2, 3.4], grid(2),
    ...pts.flatMap((p, i): El2[] => [arr(p, clP(addP(p, mulP(FVEC[fi]!, 0.8))), 'accent', undefined, 2.5), pt(p, 'given', 'PQR'[i], 8)]),
    txt([-5.6, 2.9], OMEGA[k]!.lab, 'given', 18), txt([-5.6, 2.2], `f = ${vs(FVEC[fi]!)}`, 'accent', 18)),
  widget: () => ({ k: 'order', tiles: ['P', 'Q', 'R'] }),
  truth: ({ k, fi, pts }) => [0, 1, 2].sort((a, b) => pair(OMEGA[k]!.w(pts[a]!), FVEC[fi]!) - pair(OMEGA[k]!.w(pts[b]!), FVEC[fi]!)),
  reveal: ({ k, fi, pts }) => pts.map((p) => truthText(addP(p, [0, -0.55]), `ω·f = ${n(pair(OMEGA[k]!.w(p), FVEC[fi]!))}`, 15)),
  hints: ({ k, fi, pts }) => {
    const f = FVEC[fi]!, w = OMEGA[k]!.w, a = pair(w([1, 0]), f), b = pair(w([0, 1]), f);
    const zero: El2 = Math.abs(b) > 1e-9 ? seg(clP([-6.5, (a * 6.5) / b]), clP([6.5, (-a * 6.5) / b]), 'hint', 1.8, true) : seg([0, -3.2], [0, 3.2], 'hint', 1.8, true);
    return [
      [box([-5.6, 2.55], 3.2, 1.4)],
      [note([5.4, 2.9], 'ω·f = ω₁f₁ + ω₂f₂')],
      [zero, note([5.4, 2.2], 'dashed: ω·f = 0')],
      [note(addP(pts[0]!, [0, -0.6]), `ω·f = ${n(pair(w(pts[0]!), f))}`, 14)],
    ];
  },
  misconceptions: [{ test: (p, { k, fi, pts }) => { const t = [0, 1, 2].sort((a, b) => pair(OMEGA[k]!.w(pts[a]!), FVEC[fi]!) - pair(OMEGA[k]!.w(pts[b]!), FVEC[fi]!)); return p.join() === [...t].reverse().join(); }, hint: () => [note([5.4, -2.9], 'smallest first')] }],
}));

const angMod = (a: number, b: number) => { const d = Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b))); return Math.min(d, Math.PI - d); };
P.push(defineProbe<{ k: number; q: V2 }, number>({
  id: 'nonholonomic.one-form/aim-zero', concept: 'nonholonomic.one-form', pattern: 'set-angle',
  prompt: 'Aim v so that ω reads zero on it.', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 200; t++) {
      const k = r.int(0, OMEGA.length - 1), q: V2 = [r.int(-3, 3), r.int(-2, 2)], w = OMEGA[k]!.w(q);
      if (lenP(w) >= 1 && angMod(0.6, Math.atan2(w[0], -w[1])) > 15 * D) return { k, q };
    }
    return { k: 0, q: [2, 1] };
  },
  scene: ({ k, q }) => scene2([-7.2, -3.4, 7.2, 3.4], grid(2), pt(q, 'given', 'q', 8),
    txt([-5.6, 2.9], OMEGA[k]!.lab, 'given', 18), txt([-5.6, 2.2], 'want ω(q)·v = 0', 'accent', 16)),
  widget: ({ q }) => ({ k: 'angle', center: q, radius: 1.6 }),
  truth: ({ k, q }) => { const w = OMEGA[k]!.w(q); return cl(Math.atan2(w[0], -w[1])); },
  judge: (p, { k, q }) => { const w = OMEGA[k]!.w(q), e = angMod(p, Math.atan2(w[0], -w[1])); return { ok: e <= 8 * D, err: e }; },
  live: ({ q }, p) => [arr(q, clP(addP(q, mulP(u2(p / D), 1.6))), 'pred', 'v', 2.5)],
  reveal: ({ k, q }) => { const w = OMEGA[k]!.w(q), v = unitP([-w[1], w[0]]); return [seg(clP(addP(q, mulP(v, -2.2))), clP(addP(q, mulP(v, 2.2))), 'truth', 3), truthText([5.4, -2.9], 'v ⟂ ω(q)', 18)]; },
  hints: ({ k, q }) => {
    const w = OMEGA[k]!.w(q), u = unitP(w), v = unitP([-w[1], w[0]]), c = 0.35;
    return [
      [ring(q, 0.45), box([-5.4, 2.9], 2.8, 0.6)],
      [note([5.4, 2.9], 'plug q into ω')],
      [arr(q, clP(addP(q, mulP(u, 1.5))), 'hint', 'ω(q)', 2.5), note([5.4, 2.2], `ω(q) = ${vs(w)}`)],
      [poly([addP(q, mulP(u, c)), addP(addP(q, mulP(u, c)), mulP(v, c)), addP(q, mulP(v, c))].map(clP), 'hint', false, 2), note([5.4, 1.5], 'right angle')],
    ];
  },
  misconceptions: [{ test: (p, { k, q }) => { const w = OMEGA[k]!.w(q); return angMod(p, Math.atan2(w[1], w[0])) < 12 * D; }, hint: () => [note([5.4, -2.2], 'along ω(q) it reads most')] }],
}));

// ═════════════ exact one-forms ═════════════
const EXF: { lab: string; w: (p: V2) => V2 }[] = [
  { lab: 'ω = (y, x)', w: ([x, y]) => [y, x] }, { lab: 'ω = (x, y)', w: ([x, y]) => [x, y] }, { lab: 'ω = (1, 0)', w: () => [1, 0] },
  { lab: 'ω = (2xy, x²)', w: ([x, y]) => [2 * x * y, x * x] }, { lab: 'ω = (1, y)', w: ([, y]) => [1, y] },
  { lab: 'ω = (−y, x)', w: ([x, y]) => [-y, x] }, { lab: 'ω = (y, −x)', w: ([x, y]) => [y, -x] }, { lab: 'ω = (y, 0)', w: ([, y]) => [y, 0] },
  { lab: 'ω = (0, x)', w: ([x]) => [0, x] }, { lab: 'ω = (x, x)', w: ([x]) => [x, x] },
];
const EX_OK = EXF.map(({ w }) => [[0.3, -0.7], [-1.1, 0.4], [0.8, 1.2]].every(([x, y]) => {
  const h = 1e-5, d1y = (w([x!, y! + h])[0] - w([x!, y! - h])[0]) / (2 * h), d2x = (w([x! + h, y!])[1] - w([x! - h, y!])[1]) / (2 * h);
  return Math.abs(d1y - d2x) < 1e-6;
}));
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'nonholonomic.exact-form/pick-exact', concept: 'nonholonomic.exact-form', pattern: 'pick-picture',
  prompt: 'Pick every ω that is some dβ.', difficulty: 3,
  generate: (r) => ({ ks: pick4(r, EX_OK) }),
  scene: () => {
    const cx = -3.2;
    return scene2([-7, -3.3, 7, 3.3], rect(cx - 2.6, -2.6, cx + 2.6, 2.6, 'fixed', false),
      ...[0.6, 1.3, 2].map((rr) => poly(curvePts((t) => clP(addP([cx, 0], mulP(u2(t), rr))), 0, 360, 36), 'fixed', false, 1.4)),
      fieldEl(([x, y]) => [(x - cx) * 0.5, y * 0.5], 'accent', 1, undefined, [cx - 2.2, -2.2, cx + 2.2, 2.2]),
      txt([3.4, 1.6], 'β = (x² + y²)/4', 'given', 18), txt([3.4, 0.8], 'dβ = (x/2, y/2)', 'accent', 18), txt([3.4, -0.4], 'exact: ω = dβ', 'given', 20));
  },
  widget: ({ ks }) => ({ k: 'pick', options: ks.map((k) => {
    const cx = -2.2;
    return card([-4.7, -2.5, 4.7, 2.5], rect(cx - 2.4, -2.4, cx + 2.4, 2.4, 'fixed', false),
      fieldEl((p) => EXF[k]!.w([p[0] - cx, p[1]]), 'accent', 1, 0.3, [cx - 2, -2, cx + 2, 2]), txt([2.5, 0], EXF[k]!.lab, 'given', 17));
  }) }),
  truth: ({ ks }) => ks.map((k, i) => (EX_OK[k] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([3.4, -2.6], ks.map((k) => (EX_OK[k] ? '✓' : '✗')).join('   '), 24)],
  hints: () => [
    [box([3.4, 0.8], 4.4, 0.7)],
    [note([3.4, -1.2], 'no endless swirl')],
    [note([3.4, -1.9], '∂ω₁/∂y vs ∂ω₂/∂x')],
    [note([-3.2, 2.95], 'loop sum: 0')],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, i) => (k === 5 || k === 6) && p.includes(i)), hint: () => [note([3.4, 2.6], 'a swirl climbs forever')] },
    { test: (p, { ks }) => ks.some((k, i) => k === 3 && !p.includes(i)), hint: () => [note([3.4, 2.6], 'try β = x²y')] },
  ],
}));

const BETA: { lab: string; g: (p: V2) => V2; lev: (c: number) => V2[]; cs: number[] }[] = [
  { lab: 'β = x² + y', g: ([x]) => [2 * x, 1], lev: (c) => curvePts((x) => [x, c - x * x], -4, 4, 40), cs: [-6, -4, -2, 0, 2, 4, 6] },
  { lab: 'β = x + y²/2', g: ([, y]) => [1, y], lev: (c) => curvePts((y) => [c - (y * y) / 2, y], -3.5, 3.5, 30), cs: [-6, -4, -2, 0, 2, 4, 6] },
  { lab: 'β = 2x − y', g: () => [2, -1], lev: (c) => curvePts((x) => [x, 2 * x - c], -7, 7, 2), cs: [-12, -8, -4, 0, 4, 8, 12] },
  { lab: 'β = y − x²/2', g: ([x]) => [-x, 1], lev: (c) => curvePts((x) => [x, c + (x * x) / 2], -6, 6, 40), cs: [-5, -3, -1, 1, 3] },
  { lab: 'β = x + y', g: () => [1, 1], lev: (c) => curvePts((x) => [x, c - x], -7, 7, 2), cs: [-8, -6, -4, -2, 0, 2, 4, 6, 8] },
  { lab: 'β = xy', g: ([x, y]) => [y, x], lev: (c) => (c === 0 ? [[-7, 0], [7, 0]] : curvePts((x) => [x, c / x], 0.3, 7, 40)), cs: [0, 1, 3, 6] },
];
const DBOX = [-6.8, -3.3, 6.8, 3.3] as const;
const betaLevels = (k: number): El2[] => {
  const B = BETA[k]!, runs: V2[][] = [];
  for (const c of B.cs) { runs.push(...clipRuns(B.lev(c), DBOX)); if (k === 5 && c !== 0) runs.push(...clipRuns(B.lev(c).map(([x, y]): V2 => [-x, -y]), DBOX)); }
  if (k === 5) runs.push([[0, -3.3], [0, 3.3]], ...[1, 3, 6].flatMap((c) => clipRuns(curvePts((x) => [x, -c / x], 0.3, 7, 40), DBOX).concat(clipRuns(curvePts((x) => [-x, c / x], 0.3, 7, 40), DBOX))));
  return runs.map((r) => ({ ...poly(r.map(clP), 'fixed', false, 1.4), opacity: 0.7 }));
};
P.push(defineProbe<{ k: number; q: V2 }, V2>({
  id: 'nonholonomic.exact-form/d-beta-arrow', concept: 'nonholonomic.exact-form', pattern: 'place-vector',
  prompt: 'Draw dβ at q as an arrow.', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 200; t++) {
      const k = r.int(0, BETA.length - 1), q: V2 = [r.int(-3, 3), r.int(-2, 2)], g = BETA[k]!.g(q), e = addP(q, g);
      if (lenP(g) >= 1 && Math.abs(g[0]) <= 3 && Math.abs(g[1]) <= 3 && Math.abs(e[0]) <= 6 && Math.abs(e[1]) <= 3) return { k, q };
    }
    return { k: 2, q: [0, 0] };
  },
  scene: ({ k, q }) => scene2([-7, -3.5, 7, 3.5], grid(2), ...betaLevels(k), pt(q, 'given', 'q', 8),
    { ...rect(-6.9, 2.4, -3.3, 3.4, 'fixed', true), opacity: 0.9 }, txt([-5.1, 2.9], BETA[k]!.lab, 'accent', 18)),
  widget: ({ q }) => ({ k: 'vector', from: q, snap: 0.5 }),
  truth: ({ k, q }) => clP(addP(q, BETA[k]!.g(q))),
  reveal: ({ k, q }) => [truthArrow(q, clP(addP(q, BETA[k]!.g(q))), 'dβ(q)')],
  hints: ({ k, q }) => {
    const g = BETA[k]!.g(q), u = unitP(g);
    return [
      [ring(q, 0.45)],
      [note([4.8, 2.9], 'steepest climb of β')],
      [seg(clP(addP(q, mulP(u, -3))), clP(addP(q, mulP(u, 3))), 'hint', 1.6, true), note([4.8, 2.2], 'across the curves')],
      [note([4.8, 1.5], `∂β/∂x = ${n(cl(g[0]))}`)],
    ];
  },
  misconceptions: [
    { test: (p, { k, q }) => dst(p, subP(q, BETA[k]!.g(q))) < 0.3, hint: () => [note([4.8, -2.9], 'wrong way: β drops')] },
    { test: (p, { k, q }) => { const g = BETA[k]!.g(q), v = subP(p, q); return lenP(v) > 0.3 && Math.abs(v[0] * g[0] + v[1] * g[1]) < 0.2 * lenP(v) * lenP(g); }, hint: () => [note([4.8, -2.9], 'runs along curves')] },
  ],
}));

// ═════════════ codistributions ═════════════
const COD: { l1: string; l2: string; w1: (p: V2) => V2; w2: (p: V2) => V2 }[] = [
  { l1: '(1, 0)', l2: '(0, x)', w1: () => [1, 0], w2: ([x]) => [0, x] },
  { l1: '(x, y)', l2: '(−y, x)', w1: ([x, y]) => [x, y], w2: ([x, y]) => [-y, x] },
  { l1: '(1, y)', l2: '(x, xy)', w1: ([, y]) => [1, y], w2: ([x, y]) => [x, x * y] },
  { l1: '(1, 1)', l2: '(x, y)', w1: () => [1, 1], w2: ([x, y]) => [x, y] },
  { l1: '(x, 0)', l2: '(0, y)', w1: ([x]) => [x, 0], w2: ([, y]) => [0, y] },
  { l1: '(y, 1)', l2: '(y², y)', w1: ([, y]) => [y, 1], w2: ([, y]) => [y * y, y] },
];
const codRank = (k: number, q: V2) => rankOf([[...COD[k]!.w1(q)], [...COD[k]!.w2(q)]]);
P.push(defineProbe<{ k: number; q: V2 }, number>({
  id: 'nonholonomic.codistribution/rank-at-q', concept: 'nonholonomic.codistribution', pattern: 'count',
  prompt: 'What is the rank of Ω at q?', difficulty: 2,
  generate: (r) => {
    const want = r.int(1, 2);
    for (let t = 0; t < 300; t++) {
      const k = r.int(0, COD.length - 1), q: V2 = [r.int(-3, 3), r.int(-2, 2)];
      if (codRank(k, q) === want && lenP(q) > 0) return { k, q };
    }
    return { k: 0, q: [1, 1] };
  },
  scene: ({ k, q }) => scene2([-7, -3.5, 7, 3.5], grid(2), fieldEl(COD[k]!.w1, 'given', 2, 0.15, [-6, -2, 6, 2], 0.45), fieldEl(COD[k]!.w2, 'accent', 2, 0.15, [-6, -2, 6, 2], 0.45),
    { ...rect(-6.9, 1.7, -2.9, 3.4, 'fixed', true), opacity: 0.9 }, txt([-4.9, 2.9], `ω₁ = ${COD[k]!.l1}`, 'given', 18), txt([-4.9, 2.2], `ω₂ = ${COD[k]!.l2}`, 'accent', 18),
    pt(q, 'given', 'q', 9)),
  widget: () => ({ k: 'count', max: 2, start: 0 }),
  truth: ({ k, q }) => codRank(k, q),
  reveal: ({ k, q }) => [truthText([4.8, -2.9], `rank ${codRank(k, q)} at q`, 20)],
  hints: ({ k, q }) => {
    const a = COD[k]!.w1(q), b = COD[k]!.w2(q);
    return [
      [ring(q, 0.45)],
      [note([4.8, 2.9], 'plug q into both')],
      [note([4.8, 2.2], `ω₁(q) = ${vs(a)}`)],
      [note([4.8, 1.5], `ω₂(q) = ${vs(b)}`), arr(q, clP(addP(q, mulP(unitP(a), 1.2))), 'hint', undefined, 2.5), lenP(b) > 1e-9 ? arr(q, clP(addP(q, mulP(unitP(b), 1.2))), 'hint', undefined, 2.5) : null].filter((e): e is El2 => !!e),
    ];
  },
  misconceptions: [
    { test: (p, { k, q }) => p === 2 && codRank(k, q) === 1, hint: () => [note([4.8, -2.2], 'parallel rows: once')] },
    { test: (p, { k, q }) => p === 1 && codRank(k, q) === 2, hint: () => [note([4.8, -2.2], 'really parallel?')] },
  ],
}));

const CODR: { l1: string; l2: string; w1: (p: V2) => V2; w2: (p: V2) => V2; d: (p: V2) => number }[] = [
  { l1: '(1, 0)', l2: '(0, x)', w1: () => [1, 0], w2: ([x]) => [0, x], d: ([x]) => Math.abs(x) },
  { l1: '(1, 1)', l2: '(x, y)', w1: () => [1, 1], w2: ([x, y]) => [x, y], d: ([x, y]) => Math.abs(x - y) / Math.SQRT2 },
  { l1: '(x, 0)', l2: '(0, y)', w1: ([x]) => [x, 0], w2: ([, y]) => [0, y], d: ([x, y]) => Math.min(Math.abs(x), Math.abs(y)) },
  { l1: '(x, y)', l2: '(−y, x)', w1: ([x, y]) => [x, y], w2: ([x, y]) => [-y, x], d: (p) => lenP(p) },
];
const DISKS: V2[] = [[0, 0], [1.2, 1.2], [-1.2, 1.2], [1.2, -1.2], [-1.2, -1.2], [0, 1.4], [1.4, 0], [-1.4, 0], [0, -1.4], [1.3, 0.4], [0.4, -1.3]];
const DR = 0.6;
const diskOk = (k: number, c: V2) => CODR[k]!.d(c) > DR;
P.push(defineProbe<{ k: number; ds: number[] }, number[]>({
  id: 'nonholonomic.codistribution/regular-disks', concept: 'nonholonomic.codistribution', pattern: 'pick-picture',
  prompt: 'Pick every disk where Ω is regular.', difficulty: 3,
  generate: (r) => {
    const k = r.int(0, CODR.length - 1), ok = DISKS.map((c) => (Math.abs(CODR[k]!.d(c) - DR) < 0.25 ? null : diskOk(k, c)));
    const idx = DISKS.map((_, i) => i).filter((i) => ok[i] !== null);
    const sub = pick4(r, idx.map((i) => ok[i]!));
    return { k, ds: sub.map((j) => idx[j]!) };
  },
  scene: ({ k }) => scene2([-7, -3.3, 7, 3.3], rect(-5.8, -2.8, -0.2, 2.8, 'fixed', false), seg([-5.8, 0], [-0.2, 0], 'fixed', 1), seg([-3, -2.8], [-3, 2.8], 'fixed', 1),
    fieldEl((p) => CODR[k]!.w1([p[0] + 3, p[1]]), 'given', 1, 0.14, [-5.5, -2.5, -0.5, 2.5], 0.6), fieldEl((p) => CODR[k]!.w2([p[0] + 3, p[1]]), 'accent', 1, 0.14, [-5.5, -2.5, -0.5, 2.5], 0.6),
    txt([3.6, 1.6], `ω₁ = ${CODR[k]!.l1}`, 'given', 20), txt([3.6, 0.8], `ω₂ = ${CODR[k]!.l2}`, 'accent', 20), txt([3.6, -0.3], 'regular: rank constant', 'given', 16)),
  widget: ({ k, ds }) => ({ k: 'pick', options: ds.map((d) => {
    const c = DISKS[d]!;
    void k; const cx = -2.3;
    return card([-4.7, -2.5, 4.7, 2.5], rect(cx - 2.2, -2.2, cx + 2.2, 2.2, 'fixed', false), seg([cx - 2.2, 0], [cx + 2.2, 0], 'fixed', 1), seg([cx, -2.2], [cx, 2.2], 'fixed', 1),
      txt([cx + 2.0, -0.3], 'x', 'fixed', 12), txt([cx + 0.25, 2.0], 'y', 'fixed', 12),
      circ([cx + c[0], c[1]], DR, 'given', true), txt([2.4, 0.35], `center ${vs(c)}`, 'given', 16), txt([2.4, -0.4], 'radius 0.6', 'fixed', 13));
  }) }),
  truth: ({ k, ds }) => ds.map((d, i) => (diskOk(k, DISKS[d]!) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ k, ds }) => [truthText([3.6, -2.6], ds.map((d) => (diskOk(k, DISKS[d]!) ? '✓' : '✗')).join('   '), 24)],
  hints: ({ k }) => [
    [box([3.6, 1.2], 4.4, 1.5)],
    [note([3.6, -1.1], 'where rank drops?')],
    [note([3.6, -1.8], 'ω₂ ∥ ω₁ or ω = 0')],
    [note([-3, -3.0], ['drop: x = 0', 'drop: x = y', 'drop: the axes', 'drop: origin'][k]!)],
  ],
  misconceptions: [{ test: (p, { k, ds }) => ds.some((d, i) => !diskOk(k, DISKS[d]!) && p.includes(i)), hint: () => [note([3.6, 2.6], 'disk touches drop')] }],
}));

// ═════════════ annihilating distribution ═════════════
const annOk = (w: V3, v: readonly number[]) => norm(v) >= 0.4 && Math.abs(dot(w, v)) <= Math.sin(10 * D) * norm(w) * norm(v);
P.push(defineProbe<{ w: V3 }, V3>({
  id: 'nonholonomic.annihilating-distribution/kill-vector', concept: 'nonholonomic.annihilating-distribution', pattern: 'place-point',
  prompt: 'Drag v so that ω(v) = 0.', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 200; t++) {
      const w: V3 = [r.int(-1, 2), r.int(-1, 2), r.int(-1, 2)];
      const tv = clP3(mul3(clP3(normalize(cross(w, [0.3, 0.5, 0.8]))), 1.3));
      if (norm(w) >= 1 && !annOk(w, add3(tv, [1.2, -1.2, 1.2])) && !annOk(w, w) && Math.abs(dot(normalize(w), [0.558, -0.705, 0.435])) < 0.7) return { w };
    }
    return { w: [1, 0, 1] };
  },
  scene: ({ w }) => scene3([
    { k: 'floor', size: 4, step: 0.5 }, { k: 'axis3', point: [0, 0, 0], dir: [0, 0, 1], length: 4, role: 'fixed', width: 1.5 },
    p3([0, 0, 0], 'given', 'q', 0.07), t3([0, -1.9, 2.4], `ω = ${vs(w)}`, 'accent', 18), t3([0, -1.9, 2.0], 'Δ = ker ω', 'given', 15),
  ], { distance: 6.5, target: [0, 0, 0.5] }),
  widget: ({ w }) => ({ k: 'point3', start: clP3(mul3(clP3(normalize(w)), 1.2)) }),
  truth: ({ w }) => clP3(mul3(clP3(normalize(cross(w, [0.3, 0.5, 0.8]))), 1.3)),
  judge: (p, { w }) => ({ ok: annOk(w, p), err: norm(p) < 1e-9 ? 1 : Math.abs(dot(w, p)) / (norm(w) * norm(p)) }),
  live: ({ w }, p) => (norm(p) < 0.05 ? [] : [a3([0, 0, 0], p as V3, 'pred', 'v', 2.5), t3(add3(p as V3, [0, 0, 0.35]), `ω(v) = ${n(cl(dot(w, p)))}`, 'pred', 14)]),
  reveal: ({ w }) => { const u = clP3(normalize(w)); return [{ k: 'plane3', point: [0, 0, 0], normal: clP3(u), size: 2.6, role: 'truth', opacity: 0.22 }, t3([0, -1.9, 1.6], 'this whole plane', 'truth', 15)]; },
  hints: ({ w }) => {
    const u = clP3(normalize(w)), a = w[0], b = w[1];
    return [
      [ring3([0, 0, 0], 0.22)],
      [a3([0, 0, 0], clP3(mul3(u, 1.3)), 'hint', 'ω as arrow', 2.5)],
      [note3([0, -1.9, 1.6], 'v ⟂ that arrow')],
      [note3([0, -1.9, 1.2], Math.abs(a) + Math.abs(b) > 0 ? `v₃ = 0: ${lin([[a, 'v₁'], [b, 'v₂']])} = 0` : 'try v₃ = 0')],
    ];
  },
  misconceptions: [{ test: (p, { w }) => norm(p) >= 0.4 && Math.abs(dot(w, p)) >= 0.9 * norm(w) * norm(p), hint: () => [note3([0, -1.9, 2.8], 'along ω: largest')] }],
}));

P.push(defineProbe<{ nn: number; rows: number[][]; rk: number }, number>({
  id: 'nonholonomic.annihilating-distribution/count-free', concept: 'nonholonomic.annihilating-distribution', pattern: 'count',
  prompt: 'What is the dimension of Δ = ker Ω?', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 100; t++) {
      const nn = r.int(3, 5), k = r.int(1, Math.min(3, nn - 1)), dep = k >= 2 && r() < 0.35;
      const rows = Array.from({ length: k }, () => Array.from({ length: nn }, () => r.int(-2, 2)));
      if (dep) rows[k - 1] = rows[0]!.map((x) => 2 * x);
      const rk = rank(rows, 1e-9);
      if (rk === (dep ? k - 1 : k) && rows.every((rw) => rw.some((x) => x !== 0))) return { nn, rows, rk };
    }
    return { nn: 3, rows: [[1, 0, 0]], rk: 1 };
  },
  scene: ({ nn, rows }) => scene2([-7, -3.3, 7, 3.3],
    txt([-4.2, 2.2], `Ω at q, in R^${nn}`, 'given', 20),
    ...rows.map((_, i) => txt([-5.6, cl(1.55 - (i + 0.5) * 0.47)], `ω${'₁₂₃'[i]} =`, 'accent', 18)),
    { k: 'matrix', at: [-4.9, 1.55], rows, role: 'accent', cell: 44 },
    txt([3.6, 1.2], 'v with ω(v) = 0', 'given', 18), txt([3.6, 0.4], 'for every row', 'given', 18)),
  widget: ({ nn }) => ({ k: 'count', max: nn, start: 0 }),
  truth: ({ nn, rk }) => nn - rk,
  reveal: ({ nn, rk }) => [truthText([3.6, -1.6], `${nn} − ${rk} = ${nn - rk}`, 24)],
  hints: ({ nn, rows }) => [
    [box([cl(-4.9 + nn * 0.36), cl(1.55 - rows.length * 0.235)], cl(nn * 0.72 + 0.4), cl(rows.length * 0.47 + 0.3))],
    [note([3.6, -0.5], 'each new row: −1')],
    [note([3.6, -1.2], 'only independent rows')],
    [note([3.6, -1.9], rows.length >= 2 && rank(rows, 1e-9) < rows.length ? 'a row repeats?' : `n = ${nn}, rows: ${rows.length}`)],
  ],
  misconceptions: [
    { test: (p, { rows }) => p === rows.length, hint: () => [note([3.6, 2.6], 'counts rows, not Δ')] },
    { test: (p, { nn, rows, rk }) => rk < rows.length && p === nn - rows.length, hint: () => [note([3.6, 2.6], 'doubled rows: nothing')] },
  ],
}));

// ═════════════ building the annihilator ═════════════
const AC_V = [-1, -0.5, 0.5, 1];
P.push(defineProbe<{ a: number; b: number }, V3>({
  id: 'nonholonomic.annihilator-construction/normal-row', concept: 'nonholonomic.annihilator-construction', pattern: 'place-point',
  prompt: 'Drag ω (third entry 1) killing g₁, g₂.', difficulty: 3,
  generate: (r) => ({ a: r.pick([0, ...AC_V]), b: r.pick(AC_V) }),
  scene: ({ a, b }) => scene3([
    { k: 'floor', size: 4, step: 0.5 }, patch3([0, 0, 0], [1, 0, a], [0, 1, b], 0.9, 'fixed', 1.5),
    a3([0, 0, 0], [1, 0, a], 'given', 'g₁'), a3([0, 0, 0], [0, 1, b], 'accent', 'g₂'), p3([0, 0, 0], 'given', undefined, 0.06),
    t3([0, -1.9, 2.4], `g₁ = (1, 0, ${n(a)})`, 'given', 17), t3([0, -1.9, 2.0], `g₂ = (0, 1, ${n(b)})`, 'accent', 17),
  ], { distance: 6.5, target: [0, 0, 0.5] }),
  widget: () => ({ k: 'point3', start: [0, 0, -1] }),
  truth: ({ a, b }) => [cl(-a), cl(-b), 1],
  tolerance: 0.25,
  live: (_i, p) => (norm(p) < 0.05 ? [] : [a3([0, 0, 0], p as V3, 'pred', 'ω', 2.5)]),
  reveal: ({ a, b }) => [a3([0, 0, 0], [cl(-a), cl(-b), 1], 'truth', `ω = (${n(cl(-a))}, ${n(cl(-b))}, 1)`)],
  hints: ({ a, b }) => [
    [ring3([0, 0, 0], 0.22)],
    [note3([0, -1.9, 1.6], 'ω(g₁) = 0 = ω(g₂)')],
    [note3([0, 0, 1.6], 'ω = (u, v, 1)')],
    [note3([0, -1.9, 1.2], `u + ${n(a)} = 0`)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => (a !== 0 || b !== 0) && dst(p, [a, b, 1]) < 0.25, hint: () => [note3([0, -1.9, 2.8], 'check the signs')] },
    { test: (p, { a, b }) => dst(p, [a, b, -1]) < 0.25, hint: () => [note3([0, -1.9, 2.8], 'third entry: 1')] },
  ],
}));

const SYM = ['x', 'y', '2', '1', 'x²', 'y²', '2x', '3y'];
const negS = (s: string) => (s.startsWith('−') ? s.slice(1) : `−${s}`);
P.push(defineProbe<{ p: string; q: string; opts: number[]; ans: number }, number>({
  id: 'nonholonomic.annihilator-construction/kernel-pair', concept: 'nonholonomic.annihilator-construction', pattern: 'pick-picture',
  prompt: 'Which pair spans the kernel of ω?', difficulty: 2,
  generate: (r) => {
    const [p0, q0] = r.shuffle([...SYM]).slice(0, 2) as [string, string], p = r() < 0.5 ? p0 : negS(p0), q = r() < 0.5 ? q0 : negS(q0);
    const s = shuffled(r, 0, [1, 2, 3]);
    return { p, q, opts: s.options, ans: s.answer };
  },
  scene: ({ p, q }) => scene2([-7, -3.3, 7, 3.3], txt([0, 1.6], `ω = (${p}, ${q}, 1)`, 'accent', 34), txt([0, 0.2], 'ω = p dx + q dy + dz', 'fixed', 16),
    txt([0, -1.2], 'want g₁, g₂ with ω(g) = 0', 'given', 18)),
  widget: ({ p, q, opts }) => {
    const pairs: [string, string][] = [[`(1, 0, ${negS(p)})`, `(0, 1, ${negS(q)})`], [`(1, 0, ${p})`, `(0, 1, ${q})`], [`(1, 0, ${negS(q)})`, `(0, 1, ${negS(p)})`], [`(${p}, 0, 1)`, `(0, ${q}, 1)`]];
    return { k: 'choice', options: opts.map((j) => card([-2.2, -1.2, 2.2, 1.2], txt([0, 0.45], `g₁ = ${pairs[j]![0]}`, 'given', 20), txt([0, -0.45], `g₂ = ${pairs[j]![1]}`, 'given', 20))) };
  },
  truth: ({ ans }) => ans,
  reveal: ({ p, q }) => [truthText([0, -2.4], `g₁ = (1, 0, ${negS(p)}), g₂ = (0, 1, ${negS(q)})`, 20)],
  hints: ({ p }) => [
    [box([0, 1.6], 6, 1)],
    [note([0, -2.0], 'ω(g) = 0 for each')],
    [note([-4.6, -2.7], 'fill g = (1, 0, ?)')],
    [note([4.6, -2.7], `${p}·1 + ? = 0`)],
  ],
  misconceptions: [
    { test: (pr, { opts }) => opts[pr] === 1, hint: () => [note([0, 2.8], 'a sign is off')] },
    { test: (pr, { opts }) => opts[pr] === 2, hint: () => [note([0, 2.8], 'g₁ pairs with p')] },
    { test: (pr, { opts }) => opts[pr] === 3, hint: () => [note([0, 2.8], 'check ω(g₁) directly')] },
  ],
}));

// ═════════════ Pfaffian integrability test ═════════════
P.push(defineProbe<{ th: number; rho: number }, V2>({
  id: 'nonholonomic.pfaffian-integrability-test/roll-turn-bracket', concept: 'nonholonomic.pfaffian-integrability-test', pattern: 'place-vector',
  prompt: 'Draw [roll, turn] at the wheel.', difficulty: 3,
  generate: (r) => { const th = r.pick([0, 90, 180, 270, 45, 135, 225, 315]); return { th, rho: th % 90 === 0 ? r.pick([1, 1.5, 2]) : Math.SQRT2 }; },
  scene: ({ th, rho }) => {
    const c: V2 = [-1, 0];
    return scene2([-7, -3.5, 7, 3.5], grid(2), wheelTop(c, th, 'given', 0.7, 0.2), arr(c, clP(addP(c, mulP(u2(th), rho))), 'accent', 'roll', 3), ...curl(c, 1.1, th + 120, th + 200, 'accent', 'turn'),
      { ...rect(2.2, 0.7, 6.4, 2.9, 'fixed', true), opacity: 0.9 },
      txt([4.3, 2.45], `roll: ρ = ${n(cl(rho))}, θ = ${th}°`, 'accent', 15), txt([4.3, 1.85], 'ẋ = ρ cos θ, ẏ = ρ sin θ', 'given', 15), txt([4.3, 1.25], 'turn: θ̇ = 1', 'accent', 15));
  },
  widget: () => ({ k: 'vector', from: [-1, 0], snap: 0.5 }),
  truth: ({ th, rho }) => clP(addP([-1, 0], mulP([Math.sin(th * D), -Math.cos(th * D)], rho))),
  reveal: ({ th, rho }) => [truthArrow([-1, 0], clP(addP([-1, 0], mulP([Math.sin(th * D), -Math.cos(th * D)], rho))), '[roll, turn]'), truthText([4.65, -2.9], 'sideways: not in Δ', 17)],
  hints: ({ th, rho }) => {
    const c: V2 = [-1, 0], s = perpP(u2(th));
    return [
      [ring(c, 0.9)],
      [note([4.3, 0.1], 'roll, turn, undo')],
      [seg(clP(addP(c, mulP(s, -2.8))), clP(addP(c, mulP(s, 2.8))), 'hint', 1.6, true), note([4.3, -0.6], 'net slip: sideways')],
      [note([4.3, -1.3], `∂roll/∂θ = ${vs(mulP([-Math.sin(th * D), Math.cos(th * D)], rho))}`)],
    ];
  },
  misconceptions: [
    { test: (p, { th, rho }) => dst(p, addP([-1, 0], mulP([-Math.sin(th * D), Math.cos(th * D)], rho))) < 0.3, hint: () => [note([4.65, -2.2], 'reversed: [turn, roll]')] },
    { test: (p, { th }) => { const v = subP(p, [-1, 0]), h = u2(th); return lenP(v) > 0.3 && Math.abs(v[0] * h[1] - v[1] * h[0]) < 0.25 * lenP(v); }, hint: () => [note([4.65, -2.2], 'rolling stays in Δ')] },
  ],
}));

const PF: { lab: string; w: (q: Vn) => V3; g1: Fld; g2: Fld }[] = [
  { lab: 'ż = 2x ẋ', w: (q) => [-2 * q[0]!, 0, 1], g1: (q) => [1, 0, 2 * q[0]!], g2: () => [0, 1, 0] },
  { lab: 'ẋ + ẏ = 0', w: () => [1, 1, 0], g1: () => [1, -1, 0], g2: () => [0, 0, 1] },
  { lab: 'ż = y ẋ + x ẏ', w: (q) => [-q[1]!, -q[0]!, 1], g1: (q) => [1, 0, q[1]!], g2: (q) => [0, 1, q[0]!] },
  { lab: 'ż = y ẏ', w: (q) => [0, -q[1]!, 1], g1: () => [1, 0, 0], g2: (q) => [0, 1, q[1]!] },
  { lab: 'ż = y ẋ', w: (q) => [-q[1]!, 0, 1], g1: (q) => [1, 0, q[1]!], g2: () => [0, 1, 0] },
  { lab: 'ż = x ẏ', w: (q) => [0, -q[0]!, 1], g1: () => [1, 0, 0], g2: (q) => [0, 1, q[0]!] },
  { lab: 'ż = x ẏ − y ẋ', w: (q) => [q[1]!, -q[0]!, 1], g1: (q) => [1, 0, -q[1]!], g2: (q) => [0, 1, q[0]!] },
  { lab: 'ż = 2y ẋ', w: (q) => [-2 * q[1]!, 0, 1], g1: (q) => [1, 0, 2 * q[1]!], g2: () => [0, 1, 0] },
];
/** ω · curl ω vanishes everywhere ⇔ the Pfaffian constraint is integrable (n = 3). */
const PF_HOL = PF.map(({ w }) => SAMPLE3.every((q) => {
  const h = 1e-5, d = (i: number, j: number) => { const a = [...q], b = [...q]; a[j]! += h; b[j]! -= h; return (w(a)[i]! - w(b)[i]!) / (2 * h); };
  const c: V3 = [d(2, 1) - d(1, 2), d(0, 2) - d(2, 0), d(1, 0) - d(0, 1)];
  return Math.abs(dot(w([...q]), c)) < 1e-6;
}));
P.push(defineProbe<{ opts: number[]; ans: number }, number>({
  id: 'nonholonomic.pfaffian-integrability-test/which-holonomic', concept: 'nonholonomic.pfaffian-integrability-test', pattern: 'pick-picture',
  prompt: 'Which constraint is secretly holonomic?', difficulty: 3,
  generate: (r) => {
    const hol = PF.map((_, i) => i).filter((i) => PF_HOL[i]), non = PF.map((_, i) => i).filter((i) => !PF_HOL[i]);
    const s = shuffled(r, r.pick(hol), r.shuffle(non).slice(0, 3));
    return { opts: s.options, ans: s.answer };
  },
  scene: () => {
    const c: Cam = { ...PCAM, o: [-3.4, -0.4], s: 1.1 };
    const sheet = (z: number): El2 => ({ ...poly(([[-1.3, -1.3, z], [1.3, -1.3, z], [1.3, 1.3, z], [-1.3, 1.3, z]] as V3[]).map((p) => prj(p, c)), 'fixed', true, 1.5, true), opacity: 0.8 });
    return scene2([-7, -3.3, 7, 3.3], sheet(-1), sheet(0), sheet(1), txt([-3.4, -2.8], 'holonomic: h(q) = c', 'fixed', 15),
      txt([3.6, 1.4], 'constraint ω(q) q̇ = 0', 'given', 18), txt([3.6, 0.6], 'cards: ker ω patches', 'accent', 16));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((j) => { const E = PF[j]!; return card([-3.6, -2.1, 3.6, 1.9], ...planeField(E.g1, E.g2, PCAM, 'accent', 0.36, CARD_PTS), txt([0, -1.75], E.lab, 'given', 17)); }) }),
  truth: ({ ans }) => ans,
  reveal: ({ opts, ans }) => [truthText([3.6, -2.4], `${PF[opts[ans]!]!.lab}: sheets`, 20)],
  hints: () => [
    [box([3.6, 1.4], 5.2, 0.8)],
    [note([3.6, -0.3], 'patches form sheets?')],
    [note([3.6, -1.0], 'test ω · curl ω = 0')],
    [note([3.6, -1.7], 'ż = y ẋ: gives −1')],
  ],
  misconceptions: [{ test: (p, { ans }) => p !== ans, hint: () => [note([-3.4, 2.8], 'its patches twist')] }],
}));

// ═════════════ controllability ═════════════
const SYS: { lab: string; ctrl: boolean; stlc: boolean }[] = [
  { lab: 'rail, both ways', ctrl: true, stlc: true },
  { lab: 'rail, forward only', ctrl: false, stlc: false },
  { lab: 'ring, forward only', ctrl: true, stlc: false },
  { lab: 'plane: ±x, ±y', ctrl: true, stlc: true },
  { lab: 'plane: ±x only', ctrl: false, stlc: false },
  { lab: 'unicycle', ctrl: true, stlc: true },
  { lab: 'car, with reverse', ctrl: true, stlc: true },
  { lab: 'car, forward only', ctrl: true, stlc: false },
];
function sysEls(k: number, c: V2): El2[] {
  const dbl = (a: V2, b: V2): El2[] => [arr(addP(a, mulP(subP(b, a), 0.5)), b, 'accent', undefined, 2.5), arr(addP(a, mulP(subP(b, a), 0.5)), a, 'accent', undefined, 2.5)];
  const puck = circ(c, 0.35, 'given', true);
  switch (k) {
    case 0: return [seg(addP(c, [-1.9, 0]), addP(c, [1.9, 0]), 'fixed', 3), rect(c[0] - 0.3, c[1] - 0.2, c[0] + 0.3, c[1] + 0.2, 'given'), ...dbl(addP(c, [-1.4, 0.55]), addP(c, [1.4, 0.55]))];
    case 1: return [seg(addP(c, [-1.9, 0]), addP(c, [1.9, 0]), 'fixed', 3), rect(c[0] - 0.3, c[1] - 0.2, c[0] + 0.3, c[1] + 0.2, 'given'), arr(addP(c, [0, 0.55]), addP(c, [1.4, 0.55]), 'accent', undefined, 2.5)];
    case 2: { const p = addP(c, [0, -1.3]); return [circ(c, 1.3, 'fixed', false), circ(p, 0.22, 'given', true), ...curl(c, 1.65, -80, -30, 'accent')]; }
    case 3: return [puck, ...dbl(addP(c, [-1.3, 0]), addP(c, [1.3, 0])), ...dbl(addP(c, [0, -1.3]), addP(c, [0, 1.3]))];
    case 4: return [puck, ...dbl(addP(c, [-1.3, 0]), addP(c, [1.3, 0])), seg(addP(c, [0, 0.5]), addP(c, [0, 1.3]), 'fixed', 1.5, true), seg(addP(c, [0, -0.5]), addP(c, [0, -1.3]), 'fixed', 1.5, true)];
    case 5: return [wheelTop(c, 0, 'given', 0.55, 0.16), ...dbl(addP(c, [-1.4, 0]), addP(c, [1.4, 0])), ...curl(c, 0.9, 50, 140, 'accent')];
    case 6: return [...carTop(addP(c, [-0.6, -0.2]), 0, 20, 'given', 1.1), ...dbl(addP(c, [-1.6, 0.75]), addP(c, [1.6, 0.75]))];
    default: return [...carTop(addP(c, [-0.6, -0.2]), 0, 20, 'given', 1.1), arr(addP(c, [-0.2, 0.75]), addP(c, [1.6, 0.75]), 'accent', undefined, 2.5)];
  }
}
const sysCard = (k: number): Scene2 => card([-4.7, -2.2, 4.7, 2.2], ...sysEls(k, [-2.3, 0]), txt([2.4, 0], SYS[k]!.lab, 'given', 17));
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'nonholonomic.controllable/pick-systems', concept: 'nonholonomic.controllable', pattern: 'pick-picture',
  prompt: 'Pick every controllable system.', difficulty: 2,
  generate: (r) => ({ ks: pick4(r, SYS.slice(0, 6).map((s) => s.ctrl)) }),
  scene: () => scene2([-7, -3.3, 7, 3.3],
    { ...poly(curvePts((t) => clP(addP([-2.6, 0], [2.9 * Math.cos(t * D) + 0.3 * Math.cos(3 * t * D), 2.2 * Math.sin(t * D)])), 0, 360, 48), 'fixed', true, 1.5, true), opacity: 0.6 },
    pt([-4, -0.8], 'given', 'q₀', 8), pt([-1, 1], 'accent', 'q₁', 8),
    poly(curvePts((s) => clP([-4 + 3 * s, -0.8 + 1.8 * s + 0.9 * Math.sin(Math.PI * s)]), 0, 1, 20), 'accent', false, 2.5, false, true),
    txt([3.8, 1.2], 'controllable:', 'given', 20), txt([3.8, 0.4], 'any q₀ to any q₁', 'given', 18)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(sysCard) }),
  truth: ({ ks }) => ks.map((k, i) => (SYS[k]!.ctrl ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([3.8, -2.6], ks.map((k) => (SYS[k]!.ctrl ? '✓' : '✗')).join('   '), 24)],
  hints: () => [
    [box([3.8, 0.8], 4.6, 1.6)],
    [note([3.8, -0.6], 'way back?')],
    [note([3.8, -1.3], 'every place reachable?')],
    [note([-2.6, 2.8], 'loops return')],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, i) => k === 1 && p.includes(i)), hint: () => [note([3.8, 2.6], 'no way back')] },
    { test: (p, { ks }) => ks.some((k, i) => k === 2 && !p.includes(i)), hint: () => [note([3.8, 2.6], 'ring loops around')] },
    { test: (p, { ks }) => ks.some((k, i) => k === 4 && p.includes(i)), hint: () => [note([3.8, 2.6], 'y never changes')] },
  ],
}));

const BOATS: [number, number][] = [[1, 2], [2, 1], [0, 1], [1.5, 1], [1, 1.5], [2, 2.5], [2, 1.5], [0.5, 1], [1, 0.5]];
const boatOk = (j: number) => BOATS[j]![1] > BOATS[j]![0];
const boatCard = (j: number): Scene2 => {
  const [c, e] = BOATS[j]!, b: V2 = [-2.4, 0], k = 0.75;
  return card([-4.7, -2.3, 4.7, 2.3], seg([-4.5, 1.7], [-0.3, 1.7], 'fixed', 1.5), seg([-4.5, -1.7], [-0.3, -1.7], 'fixed', 1.5),
    c > 0 ? arr([-3.9, 1.3], [-3.9 + c * k, 1.3], 'fixed', undefined, 2) : null, circ(b, e * k, 'accent', false, true), c > 0 ? arr(b, [b[0] + c * k, 0], 'given', undefined, 2.5) : null, pt(b, 'given', undefined, 7),
    txt([2.4, 0.4], `current ${n(c)}`, 'given', 17), txt([2.4, -0.4], `engine ${n(e)}`, 'accent', 17));
};
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'nonholonomic.controllable/pick-boats', concept: 'nonholonomic.controllable', pattern: 'pick-picture',
  prompt: 'Pick every boat that can reach anywhere.', difficulty: 3,
  generate: (r) => ({ ks: pick4(r, BOATS.map((_, j) => boatOk(j))) }),
  scene: () => scene2([-7, -3.3, 7, 3.3], seg([-6.8, 2.2], [0.6, 2.2], 'fixed', 2), seg([-6.8, -2.2], [0.6, -2.2], 'fixed', 2),
    ...[-1.2, 0, 1.2].flatMap((y) => [-5.6, -3.2, -0.8].map((x) => arr([x, y], [x + 1, y], 'fixed', undefined, 1.5))),
    pt([-2.2, -0.6], 'given', 'boat', 8), circ([-2.2, -0.6], 0.9, 'accent', false, true), txt([-2.2, -1.85], 'engine: any way', 'accent', 14), txt([-5.9, 2.6], 'current →', 'fixed', 14),
    txt([4, 1.2], 'q̇ = current + u', 'given', 19), txt([4, 0.4], '|u| ≤ engine', 'accent', 19)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(boatCard) }),
  truth: ({ ks }) => ks.map((k, i) => (boatOk(k) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([4, -2.6], ks.map((k) => (boatOk(k) ? '✓' : '✗')).join('   '), 24)],
  hints: () => [
    [box([4, 0.8], 4.4, 1.6)],
    [note([4, -0.6], 'go upstream?')],
    [note([4, -1.3], 'net = current + u')],
    [note([-2.2, 2.75], 'compare arrow, circle')],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, i) => !boatOk(k) && p.includes(i)), hint: () => [note([4, 2.6], 'current wins here')] },
    { test: (p, { ks }) => ks.some((k, i) => BOATS[k]![0] === 0 && !p.includes(i)), hint: () => [note([4, 2.6], 'no current: free')] },
  ],
}));

// ═════════════ reachable set in time T inside V′ ═════════════
const VB = [-2.5, -1.5, 2.5, 1.5] as const;
const clampBox = (p: V2, b: readonly number[]): V2 => [Math.min(Math.max(p[0], b[0]!), b[2]!), Math.min(Math.max(p[1], b[1]!), b[3]!)];
const diskIn = (q: V2, R: number, b: readonly number[] | null, off: V2 = [0, 0]): V2[] => curvePts((t) => { const p = addP(q, mulP(u2(t), R)); return clP(addP(b ? clampBox(p, b) : p, off)); }, 0, 360, 48);
P.push(defineProbe<{ q: V2; R: number; order: number[] }, number>({
  id: 'nonholonomic.reachable-set-time/disk-in-box', concept: 'nonholonomic.reachable-set-time', pattern: 'pick-picture',
  prompt: 'Where can q₀ get by time T?', difficulty: 2,
  generate: (r) => ({ q: [r.pick([-1.5, -1, 1, 1.5]), r.pick([-0.5, 0, 0.5])], R: r.pick([1.5, 2]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ q, R }) => scene2([-7, -3.3, 7, 3.3], { ...rect(VB[0] - 2, VB[1], VB[2] - 2, VB[3], 'fixed', true), opacity: 0.5 }, rect(VB[0] - 2, VB[1], VB[2] - 2, VB[3], 'fixed', false, true),
    txt([VB[0] - 1.6, VB[3] + 0.35], 'V′', 'fixed', 18), pt([q[0] - 2, q[1]], 'given', 'q₀', 8), arr([q[0] - 2, q[1]], [q[0] - 1, q[1]], 'accent', undefined, 2), arr([q[0] - 2, q[1]], [q[0] - 2.7, q[1] + 0.7], 'accent', undefined, 2),
    txt([4.2, 1.6], 'speed ≤ 1, any way', 'accent', 18), txt([4.2, 0.8], `T = ${n(R)}`, 'given', 20), txt([4.2, 0], 'never leave V′', 'given', 18)),
  widget: ({ q, R, order }) => {
    const cards = [diskIn(q, R, VB), diskIn(q, R, null), rectPts(VB[0], VB[1], VB[2], VB[3]), diskIn(q, R / 2, null)];
    return { k: 'choice', options: order.map((j) => card([-3.8, -2.2, 3.8, 2.2], rect(VB[0], VB[1], VB[2], VB[3], 'fixed', false, true), { ...poly(cards[j]!, 'accent', true, 2, true), opacity: 0.75 }, pt(q, 'given', undefined, 6))) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ q, R }) => [{ ...poly(diskIn(q, R, VB, [-2, 0]), 'truth', false, 3, true) }, truthText([4.2, -2.4], 'disk ∩ V′', 20)],
  hints: ({ q, R }) => [
    [ring([q[0] - 2, q[1]], 0.5)],
    [note([4.2, -0.8], `distance ≤ 1 · ${n(R)}`)],
    [circ([q[0] - 2, q[1]], R, 'hint', false, true)],
    [note([4.2, -1.6], 'cut off at V′')],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([-2, 2.8], 'paths stay in V′')] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([-2, 2.8], 'time T limits distance')] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([-2, 2.8], 'radius is speed × T')] },
  ],
}));

P.push(defineProbe<{ a: number; b: number; q0: number; s: number; T: number }, [number, number]>({
  id: 'nonholonomic.reachable-set-time/line-interval', concept: 'nonholonomic.reachable-set-time', pattern: 'mark-interval',
  prompt: 'Mark where the cart can be at T.', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 200; t++) {
      const a = r.pick([0.5, 1, 1.5, 2]), b = r.pick([7.5, 8, 8.5, 9]), q0 = r.pick([2.5, 3, 3.5, 6, 6.5, 7]), s = r.pick([1, 2]), T = r.pick([1, 1.5, 2]);
      const lo = Math.max(a, q0 - s * T), hi = Math.min(b, q0 + s * T);
      if (q0 > a && q0 < b && (lo === a || hi === b) && !(lo === 3 && hi === 6) && hi - lo >= 1.5) return { a, b, q0, s, T };
    }
    return { a: 1, b: 8, q0: 2, s: 1, T: 2 };
  },
  scene: ({ a, b, q0, s, T }) => scene2([-0.8, -2.4, 10.8, 3.2], { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' },
    { ...rect(a, -0.35, b, 0.35, 'fixed', true), opacity: 0.6 }, txt([(a + b) / 2, 0.75], 'V′', 'fixed', 16),
    pt([q0, 0], 'given', 'q₀', 9), txt([2.2, 2.6], `speed ≤ ${s}`, 'accent', 18), txt([5, 2.6], `T = ${n(T)}`, 'given', 18), txt([7.8, 2.6], 'stay in V′', 'given', 18)),
  widget: () => ({ k: 'interval', min: 0, max: 10, step: 0.5 }),
  truth: ({ a, b, q0, s, T }) => [Math.max(a, q0 - s * T), Math.min(b, q0 + s * T)],
  reveal: ({ a, b, q0, s, T }) => [{ k: 'interval', a: Math.max(a, q0 - s * T), b: Math.min(b, q0 + s * T), y: -0.9, role: 'truth' }, truthText([q0, -1.6], `±${n(s * T)}, cut at V′`, 16)],
  hints: ({ a, b, q0, s, T }) => [
    [ring([q0, 0], 0.45)],
    [nudge([q0, 1.2], [q0 + 1.5, 1.2], 'both ways'), nudge([q0, 1.2], [q0 - 1.5, 1.2])],
    [{ ...rect(a - 0.12, -0.5, a + 0.12, 0.5, 'hint', true) }, { ...rect(b - 0.12, -0.5, b + 0.12, 0.5, 'hint', true) }],
    [note([5, 1.8], `reach ${n(s * T)} each way`)],
  ],
  misconceptions: [
    { test: (p, { a, b, q0, s, T }) => (q0 - s * T < a || q0 + s * T > b) && Math.abs(p[0] - (q0 - s * T)) < 0.3 && Math.abs(p[1] - (q0 + s * T)) < 0.3, hint: () => [note([5, -1.9], 'stay inside V′')] },
    { test: (p, { q0 }) => Math.abs(p[0] - q0) < 0.3 || Math.abs(p[1] - q0) < 0.3, hint: () => [note([5, -1.9], 'drives back too')] },
  ],
}));

// ═════════════ small-time local controllability ═════════════
P.push(defineProbe<{ order: number[]; th: number }, number>({
  id: 'nonholonomic.stlc/tiny-box-move', concept: 'nonholonomic.stlc', pattern: 'pick-picture',
  prompt: 'Shift sideways, never leaving the box. How?', difficulty: 3,
  generate: (r) => ({ order: r.shuffle([0, 1, 2, 3]), th: r.pick([0, 0, 180]) }),
  scene: ({ th }) => {
    const c: V2 = th === 0 ? [-1.1, -0.3] : [1.1, -0.3];
    return scene2([-7, -3.3, 7, 3.3], rect(-2.6, -2, 2.6, 2, 'fixed', false, true), txt([-2.2, 2.3], 'V', 'fixed', 18), ...carTop(c, th, 0, 'given', 1.1),
      ...carTop([c[0], c[1] + 1.25], th, 0, 'fixed', 1.1).map((e) => ({ ...e, opacity: 0.45 })), txt([4.8, 1.4], 'goal: lane over', 'fixed', 15),
      txt([4.8, 0.4], 'wheels cannot slide', 'given', 17), txt([4.8, -0.4], 'reverse allowed', 'accent', 17));
  },
  widget: ({ order }) => {
    const box = rect(-2.6, -1.9, 2.6, 1.9, 'fixed', false, true), car = carTop([-1.1, -0.6], 0, 0, 'given', 1.1);
    const zz: V2[] = [[-0.4, -0.6], [0.9, -0.15], [-0.6, 0.3], [0.9, 0.75]];
    const cards: El2[][] = [
      [box, ...car, arr(zz[0]!, zz[1]!, 'accent', undefined, 2.5), arr(zz[1]!, zz[2]!, 'accent', undefined, 2.5), arr(zz[2]!, zz[3]!, 'accent', undefined, 2.5), txt([1.4, 1.4], 'wiggle', 'accent', 16)],
      [box, ...car, poly(curvePts((t) => clP(addP([1.8, -0.4], mulP(u2(t), 1.4))), 180, 520, 34), 'accent', false, 2.5), txt([-1.2, 1.1], 'big loop', 'accent', 16)],
      [box, ...car, arr([-0.5, -0.6], [-0.5, 0.6], 'accent', undefined, 3), txt([1.2, 0.2], 'slide', 'accent', 16)],
      [box, ...car, txt([0.9, 0.9], 'impossible', 'accent', 18)],
    ];
    return { k: 'choice', options: order.map((j) => card([-3.6, -2.1, 3.6, 2.1], ...cards[j]!)) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: () => [truthText([4.8, -2.4], 'small wiggles: STLC', 18)],
  hints: ({ th }) => {
    const c: V2 = th === 0 ? [-1.1, -0.3] : [1.1, -0.3];
    return [
      [box([0, 0], 5.6, 4.4)],
      [note([4.8, -1.2], 'slide: not allowed')],
      [note([4.8, -1.9], 'loop: leaves V')],
      [...curl(c, 0.9, th + 20, th + 80, 'hint', 'forward-turn'), note([-4.6, -2.6], 'then back-turn')],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, 2.8], 'wheels cannot slide')] },
    { test: (p, { order }) => order[p] === 1, hint: () => [note([0, 2.8], 'that leaves V')] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, 2.8], 'reverse helps')] },
  ],
}));

const STLC_K = [0, 1, 2, 3, 4, 6, 7];
P.push(defineProbe<{ ks: number[] }, number[]>({
  id: 'nonholonomic.stlc/pick-stlc', concept: 'nonholonomic.stlc', pattern: 'pick-picture',
  prompt: 'Pick every system that can nudge anywhere nearby.', difficulty: 3,
  generate: (r) => ({ ks: pick4(r, STLC_K.map((k) => SYS[k]!.stlc)).map((i) => STLC_K[i]!) }),
  scene: () => scene2([-7, -3.3, 7, 3.3], rect(-4.4, -1.4, -1.6, 1.4, 'fixed', false, true), pt([-3, 0], 'given', 'q', 8),
    ...[0, 60, 120, 180, 240, 300].map((t) => arr([-3, 0], clP(addP([-3, 0], mulP(u2(t), 1.1))), 'accent', undefined, 2)), txt([-3, 1.8], 'tiny V, short time', 'fixed', 15),
    txt([3.6, 1.2], 'reach all nearby', 'given', 20), txt([3.6, 0.4], 'quickly, staying close', 'given', 17)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(sysCard) }),
  truth: ({ ks }) => ks.map((k, i) => (SYS[k]!.stlc ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [truthText([3.6, -2.6], ks.map((k) => (SYS[k]!.stlc ? '✓' : '✗')).join('   '), 24)],
  hints: () => [
    [box([-3, 0], 3.2, 3.2)],
    [note([3.6, -0.6], 'step back slightly?')],
    [note([3.6, -1.3], 'no long detours')],
    [note([-3, -2.0], 'reverse undoes forward')],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, i) => k === 2 && p.includes(i)), hint: () => [note([3.6, 2.6], 'going around: slow')] },
    { test: (p, { ks }) => ks.some((k, i) => k === 7 && p.includes(i)), hint: () => [note([3.6, 2.6], 'no reverse: stuck')] },
    { test: (p, { ks }) => ks.some((k, i) => k === 6 && !p.includes(i)), hint: () => [note([3.6, 2.6], 'reverse allows wiggles')] },
  ],
}));
