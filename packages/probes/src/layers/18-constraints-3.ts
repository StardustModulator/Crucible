// Constraints, part 3: nonmanipulable and SCARA grasps, tendon-driven fingers (extension
// functions, coupling matrix P, elastic tendons, positive tensions, force closure, tendon
// counts and force distribution), control of constrained systems (track + squeeze, computed
// torque for the object, internal forces, the force-feedback algebraic loop, integral force
// control), hierarchical controllers (robots as objects, attach, control, biological and
// two-finger hierarchies), the four-bar and an arm pushing on a wall.
// Pictures: given forces / tensions / rates are violet (accent); the learner's guess is red.
import {
  defineProbe, scene2, ring, nudge, note, box, mark, bracket,
  truthPoint, truthArrow, truthText, scramble, n, DEG,
  type El2, type V2, type Role, type Scene2, type ProbeDef, type Rng,
} from '../kit.ts';
import { rk4, clamp, twoLinkIK, planarJacobian, nullSpace, pinv, mulV, type Mat } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
type Box4 = readonly [number, number, number, number];
const D = DEG;
const u = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const perpP = (a: V2): V2 => [-a[1], a[0]];
const rotP = (a: V2, deg: number): V2 => { const c = Math.cos(deg * D), s = Math.sin(deg * D); return [c * a[0] - s * a[1], s * a[0] + c * a[1]]; };
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const sgnS = (x: number) => (x < 0 ? '−' : '+');
const pm = (x: number) => `${x < 0 ? '−' : '+'}${n(Math.abs(x))}`;

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2.5, dash = false, closed = false, fill = false): El2 => ({ k: 'polyline', pts, role, width, ...(dash ? { dash } : {}), ...(closed ? { closed } : {}), ...(fill ? { fill } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', fill = false, dash = false, width?: number): El2 => ({ k: 'circle', c, r, role, ...(fill ? { fill } : {}), ...(dash ? { dash } : {}), ...(width ? { width } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}) });
const armE = (pts: readonly V2[], role: Role = 'given', extra: { opacity?: number; dash?: boolean; width?: number } = {}): El2 => ({ k: 'arm', pts, role, ...extra });
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 28): El2 => ({ k: 'matrix', at, rows, role, cell });
const rectPts = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, width = 2): El2 => poly(rectPts(x0, y0, x1, y1), role, width, false, true, fill);
const card = (view: Box4, ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const textCard = (s: string, size = 24, role: Role = 'given'): Scene2 => card([-2.2, -1, 2.2, 1], txt([0, 0], s, role, size));
/** A curved arrow on a circle about c from a0 to a1 (degrees), head at a1. */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(16, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role),
    { k: 'arrow', from: addP(c, mulP(u(back), r)), to: addP(c, mulP(u(a1), r)), role, width: 2.5, ...(label ? { label } : {}) }];
};
/** A turn about c: counter-clockwise for w > 0 (an arc over the top). */
const spin = (c: V2, w: number, role: Role = 'accent', r = 0.5, label?: string): El2[] =>
  Math.abs(w) < 1e-9 ? [] : w > 0 ? curl(c, r, 20, 160, role, label) : curl(c, r, 160, 20, role, label);
/** Hatched ground / wall from a to b with hatches on the `side` normal. */
const wall = (a: V2, b: V2, side: V2, role: Role = 'fixed'): El2[] => {
  const out: El2[] = [seg(a, b, role, 3)], L = lenP(subP(b, a)), d = unitP(subP(b, a)), k = Math.max(2, Math.floor(L / 0.35));
  for (let i = 0; i <= k; i++) { const p = addP(a, mulP(d, (L * i) / k)); out.push(seg(p, addP(p, addP(mulP(side, 0.25), mulP(d, -0.15))), role, 1.2)); }
  return out;
};
/** Index of `kind` in a shuffled option order. */
const at = <T,>(order: readonly T[], kind: T) => order.indexOf(kind);
/** A shuffled copy that is (when possible) not the identity. */
function perm<T>(r: Rng, xs: readonly T[]): T[] { return r.shuffle([...xs]); }

function memo<I, R>(fn: (i: I) => R): (i: I) => R {
  const m = new Map<string, R>();
  return (i) => { const k = JSON.stringify(i); let v = m.get(k); if (v === undefined) { if (m.size > 300) m.clear(); v = fn(i); m.set(k, v); } return v; };
}

// ── time plots: t ∈ [x0, x1] → X ∈ [0, W]; value v → Y (time axis at Y = 0 when 0 is in range) ──
interface Plot { x0: number; x1: number; lo: number; hi: number; W: number; X: (t: number) => number; Y: (v: number) => number; P: (t: number, v: number) => V2; view: Box4 }
function mkPlot(x0: number, x1: number, lo: number, hi: number, H = 6, W = 10, ox = 0): Plot {
  const base = lo <= 0 && hi >= 0 ? 0 : lo, sy = H / (hi - lo);
  const X = (t: number) => ox + ((t - x0) / (x1 - x0)) * W, Y = (v: number) => (v - base) * sy;
  return { x0, x1, lo, hi, W, X, Y, P: (t, v) => [X(t), Y(v)], view: [ox - 1.7, Y(lo) - 0.9, ox + W + 1.0, Y(hi) + 0.9] };
}
function axesP(p: Plot, xl: string, yl: string, yt: readonly number[] = [], xt: readonly number[] = [], fx: (v: number) => string = n): El2[] {
  const y0 = p.Y(p.lo <= 0 && p.hi >= 0 ? 0 : p.lo), ox = p.X(p.x0);
  return [
    arr([ox, y0], [ox + p.W + 0.5, y0], 'fixed', undefined, 1.8), arr([ox, p.Y(p.lo) - 0.15], [ox, p.Y(p.hi) + 0.45], 'fixed', undefined, 1.8),
    txt([ox + p.W + 0.55, y0 - 0.42], xl, 'fixed', 15), txt([ox + 0.05, p.Y(p.hi) + 0.75], yl, 'fixed', 15),
    ...xt.flatMap((t): El2[] => [seg([p.X(t), y0 - 0.1], [p.X(t), y0 + 0.1], 'fixed', 1.5), txt([p.X(t), y0 - 0.42], fx(t), 'fixed', 13)]),
    ...yt.flatMap((v): El2[] => [seg([ox - 0.1, p.Y(v)], [ox + 0.1, p.Y(v)], 'fixed', 1.5), txt([ox - 0.62, p.Y(v)], n(v), 'fixed', 13)]),
  ];
}
function curveP(p: Plot, f: (t: number) => number, t0: number, t1: number, role: Role = 'given', width = 2.5, dash = false, N = 60): El2[] {
  const out: El2[] = []; let cur: V2[] = [];
  const flush = () => { if (cur.length > 1) out.push(poly(cur, role, width, dash)); cur = []; };
  for (let k = 0; k <= N; k++) {
    const t = t0 + ((t1 - t0) * k) / N, v = f(t);
    if (Number.isFinite(v) && v >= p.lo - 1e-9 && v <= p.hi + 1e-9) cur.push(clP(p.P(t, v))); else flush();
  }
  flush();
  return out;
}
/** The default sketch test (RMS within tol, in scene y units). */
const judgeSketchRms = (p: readonly number[], t: readonly number[], tol: number) => { const err = Math.sqrt(p.reduce((s, x, k) => s + (x - t[k]!) ** 2, 0) / p.length); return { ok: err <= tol, err }; };
const skW = (p: Plot, N = 31) => ({ k: 'sketch' as const, from: p.X(p.x0), to: p.X(p.x1), samples: N, yMin: p.Y(p.lo), yMax: p.Y(p.hi) });
const skT = (p: Plot, f: (t: number) => number, N = 31) =>
  Array.from({ length: N }, (_, k) => cl(clamp(p.Y(f(p.x0 + ((p.x1 - p.x0) * k) / (N - 1))), p.Y(p.lo), p.Y(p.hi))));
const skV = (p: Plot, ys: readonly number[], k: number) => (ys[k]! - p.Y(p.lo)) / (p.Y(p.hi) - p.Y(p.lo)) * (p.hi - p.lo) + p.lo;
function plotCard(p: Plot, xl: string, yl: string, f: (t: number) => number, label: string): Scene2 {
  const v = p.view;
  return scene2([v[0], v[1] - 1.1, v[2], v[3]], ...axesP(p, xl, yl), ...curveP(p, f, p.x0, p.x1, 'accent', 3.5, false, 40), txt([p.X(p.x0) + p.W / 2, p.Y(p.lo) - 1.1], label, 'given', 22));
}
/** A small square grid panel [x0, x1] × [y0, y1] (world units) with axes through `o`. */
function panel(x0: number, y0: number, x1: number, y1: number, o: V2, step = 1, xl = '', yl = '', lab = 0): El2[] {
  const out: El2[] = [];
  for (let x = Math.ceil((x0 - o[0]) / step) * step + o[0]; x <= x1 + 1e-9; x += step) out.push(seg([cl(x), y0], [cl(x), y1], 'fixed', 0.6));
  for (let y = Math.ceil((y0 - o[1]) / step) * step + o[1]; y <= y1 + 1e-9; y += step) out.push(seg([x0, cl(y)], [x1, cl(y)], 'fixed', 0.6));
  out.push(arr([x0, o[1]], [x1 + 0.3, o[1]], 'fixed', undefined, 1.6), arr([o[0], y0], [o[0], y1 + 0.3], 'fixed', undefined, 1.6));
  if (xl) out.push(txt([x1 + 0.3, o[1] - 0.45], xl, 'fixed', 16));
  if (yl) out.push(txt([o[0] + 0.5, y1 + 0.45], yl, 'fixed', 16));
  if (lab) {
    for (let k = -20; k <= 20; k += lab) {
      if (k === 0) continue;
      const x = o[0] + k * step, y = o[1] + k * step;
      if (x >= x0 && x <= x1) out.push(txt([x, o[1] - 0.35], n(k), 'fixed', 12));
      if (y >= y0 && y <= y1) out.push(txt([o[0] - 0.35, y], n(k), 'fixed', 12));
    }
  }
  return out;
}
/** RK4 on [0, T]; returns the state at any t. */
function sim(f: (t: number, x: number[]) => number[], x0: number[], T: number, N = 300): (t: number) => number[] {
  const h = T / N, xs: number[][] = [x0]; let x = x0;
  for (let k = 0; k < N; k++) { x = rk4(f, k * h, x, h); xs.push(x); }
  return (t) => { const s = clamp(t / h, 0, N), i = Math.min(Math.floor(s), N - 1), r = s - i; return xs[i]!.map((v, j) => v * (1 - r) + xs[i + 1]![j]! * r); };
}

// ── tendon fingers: a straight finger along +x, joints at o + (k L, 0), pulley radii r[k] ──
/** gap: palm face to first joint (default 0.55); pass max drawn radius + 0.3 for big pulleys. */
interface Fing { o: V2; L: number; r: readonly number[]; gap?: number }
const gapOf = (f: Fing) => f.gap ?? 0.55;
const jx = (f: Fing, k: number) => f.o[0] + k * f.L;
const jp = (f: Fing, k: number): V2 => [jx(f, k), f.o[1]];
function fingerEls(f: Fing, role: Role = 'given', labels = true, palm = true): El2[] {
  const J = f.r.length, out: El2[] = [];
  if (palm) out.push(rect(f.o[0] - gapOf(f) - 1.05, f.o[1] - 1.1, f.o[0] - gapOf(f), f.o[1] + 1.1, 'fixed', true));
  for (let k = 0; k < J; k++) out.push(seg(jp(f, k), k === J - 1 ? [jx(f, J) - f.L * 0.15, f.o[1]] : jp(f, k + 1), role, 7));
  for (let k = 0; k < J; k++) out.push(circ(jp(f, k), f.r[k]!, 'fixed', true), circ(jp(f, k), f.r[k]!, role, false, false, 2), pt(jp(f, k), role, undefined, 3));
  if (labels) for (let k = 0; k < J; k++) out.push(txt([jx(f, k), f.o[1] - Math.max(...f.r) - 0.55], `J${k + 1}`, 'fixed', 13));
  return out;
}
/** A tendon from the palm over joints 0..end−1 (sides: +1 top, −1 bottom), ending on link end−1. */
function tendonPts(f: Fing, sides: readonly number[], end: number, lane = 0): V2[] {
  const ys = (k: number) => f.o[1] + sides[k]! * (f.r[k]! + lane);
  const pts: V2[] = [[f.o[0] - gapOf(f) - 0.55, ys(0)]];
  for (let k = 0; k < end; k++) pts.push([jx(f, k), ys(k)]);
  pts.push([jx(f, end - 1) + f.L * 0.55, f.o[1] + sides[end - 1]! * 0.16]);
  return pts.map(clP);
}
function tendonEls(f: Fing, sides: readonly number[], end: number, role: Role = 'accent', lane = 0, label?: string, width = 2.5): El2[] {
  const pts = tendonPts(f, sides, end, lane), last = pts[pts.length - 1]!;
  return [poly(pts, role, width), pt(last, role, undefined, 5), ...(label ? [txt([f.o[0] - gapOf(f) - 1.45, pts[0]![1]], label, role, 14)] : [])];
}
/** Torque on joint k from pulling a tendon with tension f: + (counter-clockwise) when it runs over the top. */
const tendonTorque = (fg: Fing, sides: readonly number[], end: number, k: number, f = 1) => (k < end ? sides[k]! * fg.r[k]! * f : 0);

// ── stacked level diagrams for hierarchies ──
function stack(levels: readonly string[], x: number, y0: number, w: number, h: number, gap: number, hl: number[] = [], hlRole: Role = 'accent', size = 15): El2[] {
  return levels.flatMap((s, k): El2[] => {
    const y = y0 + k * (h + gap), on = hl.includes(k);
    return [rect(x - w / 2, y, x + w / 2, y + h, on ? hlRole : 'given', false, on ? 3.5 : 2), txt([x, y + h / 2], s, on ? hlRole : 'given', size),
      ...(k > 0 ? [seg([x, y - gap], [x, y], 'fixed', 1.5)] : [])];
  });
}

// ═════════════ constraints.nonmanipulable-dynamics ═════════════
type Push = 'up' | 'down' | 'spin' | 'left' | 'right';
type Who = 'motors' | 'structure' | 'nobody';
const WHO_TXT: Record<Who, string> = { motors: 'slide motors', structure: 'rails and links', nobody: 'nobody: slides' };
function pinchEls(s: number, hl: Who | null, hlRole: Role = 'accent'): El2[] {
  const out: El2[] = [rect(-s, -s, s, s, 'given', true)];
  for (const sg of [-1, 1]) {
    const tip = sg * s, end = sg * 4.2 * s;
    out.push(seg([tip, 0], [end, 0], 'given', 6), pt([tip, 0], 'given', undefined, 4));
    const railRole: Role = hl === 'structure' ? hlRole : 'fixed', motRole: Role = hl === 'motors' ? hlRole : 'fixed';
    out.push(seg([sg * 2.2 * s, 0.4 * s], [sg * 5 * s, 0.4 * s], railRole, hl === 'structure' ? 4 : 3), seg([sg * 2.2 * s, -0.4 * s], [sg * 5 * s, -0.4 * s], railRole, hl === 'structure' ? 4 : 3));
    out.push(rect(sg * 5 * s, -0.65 * s, sg * 6 * s, 0.65 * s, motRole, true));
  }
  return out;
}
const pushEls = (push: Push, s = 1, role: Role = 'accent', label?: string): El2[] => {
  switch (push) {
    case 'up': return [arr([0, 1.15 * s], [0, 2.4 * s], role, label, 3)];
    case 'down': return [arr([0, -1.15 * s], [0, -2.4 * s], role, label, 3)];
    case 'left': return [arr([0.7 * s, 1.5 * s], [-0.7 * s, 1.5 * s], role, label, 3)];
    case 'right': return [arr([-0.7 * s, 1.5 * s], [0.7 * s, 1.5 * s], role, label, 3)];
    case 'spin': return curl([0, 0], 1.65 * s, 30, 150, role, label);
  }
};
const nobodyEls = (push: Push): El2[] => {
  const s = 0.85, d: V2 = push === 'up' ? [0, 1] : push === 'down' ? [0, -1] : push === 'left' ? [-1, 0] : [1, 0];
  if (push === 'spin') return [poly(rectPts(-s, -s, s, s).map((p) => rotP(p, 25)), 'accent', 2, true, true), ...curl([0, 0], 1.3, 40, 120, 'accent')];
  return [poly(rectPts(-s, -s, s, s).map((p) => addP(p, mulP(d, 0.8))), 'accent', 2, true, true), arr(addP([0, 0], mulP(d, 0.2)), addP([0, 0], mulP(d, 1.1)), 'accent')];
};
P.push(defineProbe<{ push: Push; order: Who[] }, number>({
  id: 'constraints.nonmanipulable-dynamics/who-resists', concept: 'constraints.nonmanipulable-dynamics', pattern: 'pick-picture', prompt: 'Who holds the block against the push?', difficulty: 2,
  generate: (r) => ({ push: r.pick(['up', 'down', 'spin', 'left', 'right', 'up', 'spin'] as const), order: perm(r, ['motors', 'structure', 'nobody'] as Who[]) }),
  scene: ({ push }) => scene2([-7, -3.3, 7, 3.4], ...pinchEls(1, null), ...pushEls(push, 1, 'accent', 'push'),
    txt([-3.2, 1.05], 'slide ↔', 'given', 14), txt([3.2, 1.05], 'slide ↔', 'given', 14),
    txt([-5.5, -1.1], 'motor', 'fixed', 13), txt([-3.6, -0.75], 'rails', 'fixed', 13)),
  widget: ({ order, push }) => ({ k: 'choice', options: order.map((w) => card([-6.4, -2.2, 6.4, 2.2], ...pinchEls(0.85, w === 'nobody' ? null : w),
    ...(w === 'nobody' ? nobodyEls(push) : []),
    txt([0, -1.75], WHO_TXT[w], 'given', 26))) }),
  truth: ({ push, order }) => at(order, push === 'left' || push === 'right' ? 'motors' : 'structure'),
  reveal: ({ push }) => {
    const ok = push === 'left' || push === 'right';
    return [...pinchEls(1, ok ? 'motors' : 'structure', 'truth').slice(1).filter((e) => e.role === 'truth'), truthText([0, -2.75], ok ? 'motors push back' : 'structure resists', 20)];
  },
  hints: ({ push }) => {
    const tipMove: V2 = push === 'up' ? [0, 1] : push === 'down' ? [0, -1] : push === 'left' ? [-1, 0] : push === 'right' ? [1, 0] : [0, 1];
    return [
      [ring([-1, 0], 0.4), ring([1, 0], 0.4)],
      [note([0, -2.0], 'tips go there?', 15)],
      [arr([-1.9, -1.45], [-0.6, -1.45], 'hint'), arr([1.9, -1.45], [0.6, -1.45], 'hint'), note([0, -2.6], 'tips: only ↔', 15)],
      [nudge([-1, 0], addP([-1, 0], mulP(push === 'spin' ? [0, -1] : tipMove, 1.0)), 'tip needs'), ...(push === 'spin' ? [nudge([1, 0], [1, 1])] : [])],
    ];
  },
  misconceptions: [
    { test: (p, { push, order }) => order[p] === 'motors' && !(push === 'left' || push === 'right'), hint: () => [note([0, 2.9], 'slides only push along ↔', 15)] },
    { test: (p, { order }) => order[p] === 'nobody', hint: ({ push }) => [note([0, 2.9], push === 'left' || push === 'right' ? 'motors hold the slides' : 'tips cannot move that way', 15)] },
    { test: (p, { push, order }) => order[p] === 'structure' && (push === 'left' || push === 'right'), hint: () => [note([0, 2.9], 'rails let it slide ↔', 15)] },
  ],
}));

const FREE = ['v_x', 'v_y', 'v_z', 'ω_x', 'ω_y', 'ω_z'];
function freedomIcon(k: number, c: V2, on: boolean, role: Role): El2[] {
  const r0: Role = on ? role : 'fixed';
  const dirs: V2[] = [[1, 0], [0.7, 0.55], [0, 1]];
  const ic: El2[] = k < 3 ? [arr(addP(c, mulP(dirs[k]!, -0.6)), addP(c, mulP(dirs[k]!, 0.6)), r0, undefined, 3)] : curl(c, 0.55, k === 3 ? 200 : k === 4 ? 110 : 20, k === 3 ? 340 : k === 4 ? 250 : 160, r0);
  return [...ic, txt(addP(c, [0, -0.95]), FREE[k]!, r0, 16), ...(on ? [] : [txt(addP(c, [0.75, 0.55]), '✗', 'fixed', 20)])];
}
const ICON_AT = (k: number): V2 => [-4 + (k % 3) * 4, k < 3 ? 1.6 : -1.6];
P.push(defineProbe<{ on: boolean[] }, number>({
  id: 'constraints.nonmanipulable-dynamics/count-equations', concept: 'constraints.nonmanipulable-dynamics', pattern: 'count', prompt: 'How many equations of motion remain?', difficulty: 2,
  generate: (r) => {
    const k = r.int(2, 5), idx = r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, k);
    return { on: [0, 1, 2, 3, 4, 5].map((j) => idx.includes(j)) };
  },
  scene: ({ on }) => scene2([-6.5, -3.4, 6.5, 4.2],
    txt([0, 3.6], 'ẋ = H w,  M̃ ẇ + C̃ w + Ñ = F', 'given', 22),
    ...on.flatMap((o, k) => freedomIcon(k, ICON_AT(k), o, 'accent')),
    txt([-5.6, 1.6], 'move', 'fixed', 13), txt([-5.6, -1.6], 'turn', 'fixed', 13)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ on }) => on.filter(Boolean).length,
  reveal: ({ on }) => [...on.flatMap((o, k) => (o ? [ring(ICON_AT(k), 0.8), truthPoint(addP(ICON_AT(k), [-0.9, 0.6]))] : [])).map((e) => ({ ...e, role: 'truth' as Role })),
    truthText([0, -3.0], `w has ${on.filter(Boolean).length} entries`, 18)],
  hints: ({ on }) => {
    const first = on.indexOf(true), off = on.indexOf(false);
    return [
      [box([0, 3.6], 7.4, 0.8)],
      [note([0, 2.85], 'one per w entry', 14)],
      [ring(ICON_AT(off), 0.8), note(addP(ICON_AT(off), [0, 1.0]), 'blocked: none', 13)],
      [ring(ICON_AT(first), 0.8), note(addP(ICON_AT(first), [0, 1.0]), 'allowed: one', 13)],
    ];
  },
  misconceptions: [
    { test: (p) => p === 6, hint: () => [note([0, -3.0], 'blocked directions give no equation', 15)] },
    { test: (p, { on }) => p === on.filter((x) => !x).length, hint: () => [note([0, -3.0], 'count the allowed arrows', 15)] },
  ],
}));

// ═════════════ constraints.scara-grasp-dynamics ═════════════
// Top view: two 3-link fingers touch a box at (±1.2, 0). Left finger base (−4.6, −2.0), links 2, 2, 1.
const SC = { B: [-4.6, -2.0] as V2, l1: 2, l2: 2, l3: 1, T: [-1.2, 0] as V2 };
/** Left finger joints when the last link points at angle phi (deg) and the tip sits at T. */
function scaraPose(T: V2, phi: number): V2[] {
  const J3 = subP(T, mulP(u(phi), SC.l3)), rel = subP(J3, SC.B);
  const q = twoLinkIK(SC.l1, SC.l2, rel[0], rel[1], false) ?? [0, 0];
  const J2 = addP(SC.B, mulP(u(q[0] / D), SC.l1));
  return [SC.B, J2, J3, T].map(clP);
}
const mirror = (ps: readonly V2[]): V2[] => ps.map(([x, y]) => [-x, y] as V2);
type ScaraKind = 'stays' | 'slides' | 'turns';
interface ScI { tipFixed: boolean; dl: number; dr: number; order: ScaraKind[] }
/** Poses before/after: tipFixed → last link turns about the tip; else only the last joint turns. */
function scaraMoves({ tipFixed, dl, dr }: ScI) {
  const L0 = scaraPose(SC.T, 0);
  const after = (d: number): V2[] => {
    if (tipFixed) return scaraPose(SC.T, d);
    const ps = [...L0]; ps[3] = clP(addP(L0[2]!, mulP(u(d), SC.l3))); return ps;
  };
  return { L0, L1: after(dl), R0: mirror(L0), R1: mirror(after(dr)) };
}
const scaraTruth = (i: ScI): ScaraKind => (i.tipFixed ? 'stays' : Math.sign(i.dl) === Math.sign(i.dr) ? 'slides' : 'turns');
const ANG = (a: V2, b: V2) => Math.atan2(b[1] - a[1], b[0] - a[0]) / D;
function scaraCurls(before: V2[], after: V2[], mirrored: boolean): El2[] {
  const out: El2[] = [];
  let prev0 = 0, prev1 = 0;
  for (let k = 0; k < 3; k++) {
    const a0 = ANG(before[k]!, before[k + 1]!), a1 = ANG(after[k]!, after[k + 1]!);
    const d = ((a1 - prev1) - (a0 - prev0)), w = ((d + 540) % 360) - 180;
    prev0 = a0; prev1 = a1;
    if (Math.abs(w) > 1) out.push(...spin(before[k]!, mirrored ? -w : w, 'accent', 0.42));
  }
  return out;
}
const scaraCard = (kind: ScaraKind): Scene2 => card([-2.4, -2.1, 2.4, 2.1],
  rect(-1, -1, 1, 1, kind === 'stays' ? 'given' : 'fixed', kind === 'stays'),
  ...(kind === 'slides' ? [poly(rectPts(-1, -0.4, 1, 1.6), 'accent', 2.5, true, true), arr([1.4, -0.4], [1.4, 0.6], 'accent')] : []),
  ...(kind === 'turns' ? [poly(rectPts(-1, -1, 1, 1).map((p) => rotP(p, 25)), 'accent', 2.5, true, true), ...curl([0, 0], 1.6, 40, 110, 'accent')] : []),
  txt([0, -1.7], kind === 'stays' ? 'box stays' : kind === 'slides' ? 'box slides' : 'box turns', 'given', 24));
P.push(defineProbe<ScI, number>({
  id: 'constraints.scara-grasp-dynamics/spin-fingers', concept: 'constraints.scara-grasp-dynamics', pattern: 'pick-picture', prompt: 'The fingers turn as shown. The box?', difficulty: 3,
  generate: (r) => {
    const tipFixed = r() < 0.45, mag = () => r.pick([25, 30, 35]);
    return { tipFixed, dl: r.sign() * mag(), dr: r.sign() * mag(), order: perm(r, ['stays', 'slides', 'turns'] as ScaraKind[]) };
  },
  scene: (i) => {
    const { L0, L1, R0, R1 } = scaraMoves(i);
    return scene2([-6.2, -3.4, 6.2, 3.0],
      rect(-1.2, -1.2, 1.2, 1.2, 'given', true), txt([0, 0], 'box', 'fixed', 16),
      armE(L1, 'given', { dash: true, opacity: 0.4, width: 9 }), armE(R1, 'given', { dash: true, opacity: 0.4, width: 9 }),
      armE(L0, 'given', { width: 9 }), armE(R0, 'given', { width: 9 }),
      ...scaraCurls(L0, L1, false), ...scaraCurls(R0, R1, true),
      txt([0, 2.5], 'top view', 'fixed', 14), txt([-4.6, -2.75], 'finger 1', 'fixed', 13), txt([4.6, -2.75], 'finger 2', 'fixed', 13));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(scaraCard) }),
  truth: (i) => at(i.order, scaraTruth(i)),
  reveal: (i) => {
    const { L1, R1 } = scaraMoves(i), k = scaraTruth(i);
    return [pt(L1[3]!, 'truth', undefined, 7), pt(R1[3]!, 'truth', undefined, 7), truthText([0, -2.9], k === 'stays' ? 'tips stay: internal' : k === 'slides' ? 'tips move together' : 'tips move apart', 18)];
  },
  hints: (i) => {
    const { L0, L1, R0, R1 } = scaraMoves(i);
    return [
      [ring(L0[3]!, 0.45), ring(R0[3]!, 0.45)],
      [note([0, 2.0], 'box follows tips', 14)],
      [mark(L1[3]!), mark(R1[3]!)],
      [nudge(L0[3]!, addP(L0[3]!, mulP(subP(L1[3]!, L0[3]!), 2.5))), nudge(R0[3]!, addP(R0[3]!, mulP(subP(R1[3]!, R0[3]!), 2.5))), note([0, -2.9], 'tip motion ×2.5', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.tipFixed && i.order[p] !== 'stays', hint: () => [note([0, -1.9], 'the tips never moved', 15)] },
    { test: (p, i) => !i.tipFixed && i.order[p] === 'stays', hint: () => [note([0, -1.9], 'the tips swing', 15)] },
  ],
}));

P.push(defineProbe<{ nf: number }, number>({
  id: 'constraints.scara-grasp-dynamics/count-task-variables', concept: 'constraints.scara-grasp-dynamics', pattern: 'count', prompt: 'How many task variables remain?', difficulty: 3,
  generate: (r) => ({ nf: r() < 0.65 ? 2 : 3 }),
  scene: ({ nf }) => {
    const L0 = scaraPose(SC.T, 0), fingers: V2[][] = nf === 2 ? [L0, mirror(L0)] : [L0, mirror(L0), L0.map(([x, y]) => [-y, x] as V2)];
    return scene2([-6.2, -5.2, 10.5, 3.4],
      rect(-1.2, -1.2, 1.2, 1.2, 'given', true), txt([0, 0.3], 'box', 'fixed', 16), txt([0, -0.3], '6 freedoms', 'fixed', 13),
      ...fingers.map((f) => armE(f, 'given', { width: 9 })),
      ...(nf === 2 ? [seg([-3.5, 0], [3.5, 0], 'accent', 2, true), txt([3.1, 0.45], 'contact line', 'accent', 13)] : []),
      ...fingers.flatMap((f, k) => [txt(addP(f[1]!, [0, 0.6]), `y_${k + 1}`, 'accent', 16)]),
      txt([7.3, 2.0], 'y_i = θ_1 + θ_2 + θ_3', 'given', 15), txt([7.3, 1.2], 'per finger', 'fixed', 13),
      txt([7.3, -0.3], nf === 2 ? 'tilt about line:' : 'three contacts:', 'given', 14), txt([7.3, -1.0], nf === 2 ? 'uncontrolled' : 'no free tilt', 'given', 14));
  },
  widget: () => ({ k: 'count', max: 14, start: 0 }),
  truth: ({ nf }) => 6 - (nf === 2 ? 1 : 0) + nf,
  reveal: ({ nf }) => [truthText([7.3, -2.6], nf === 2 ? '6 − 1 + 2 = 7' : '6 − 0 + 3 = 9', 24)],
  hints: ({ nf }) => [
    [ring([0, 0], 1.6)],
    [note([7.3, -3.5], nf === 2 ? 'drop the tilt' : 'nothing to drop', 14)],
    [note([7.3, -4.2], nf === 2 ? 'between 6 and 8' : 'between 7 and 10', 14)],
    [note([7.3, -4.9], `+1 per finger: +${nf}`, 14)],
  ],
  misconceptions: [
    { test: (p, { nf }) => p === 4 * nf, hint: () => [note([2, 2.9], 'not joints: object plus internals', 14)] },
    { test: (p) => p === 6 || p === 5, hint: () => [note([2, 2.9], 'add one angle per finger', 14)] },
  ],
}));

// ═════════════ constraints.tendon-transmission ═════════════
interface TtI { J: number; end: number; sides: number[]; cards: number[] }
const TT_F = (J: number): Fing => ({ o: [-5.5, 0], L: J === 3 ? 3.2 : 2.5, r: Array(J).fill(0.45) });
P.push(defineProbe<TtI, number[]>({
  id: 'constraints.tendon-transmission/which-joints', concept: 'constraints.tendon-transmission', pattern: 'pick-picture', prompt: 'Pick every joint the pulled tendon turns.', difficulty: 2,
  generate: (r) => {
    const J = r.pick([3, 4]), end = r.int(1, J - 1) + (r() < 0.4 ? 1 : 0);
    return { J, end: Math.min(end, J), sides: Array.from({ length: J }, () => (r() < 0.75 ? 1 : -1)), cards: Array.from({ length: J }, (_, k) => k) };
  },
  scene: ({ J, end, sides }) => {
    const f = TT_F(J);
    return scene2([-7.6, -2.4, 6.0, 2.6], ...fingerEls(f), ...tendonEls(f, sides, end, 'accent', 0, undefined, 3),
      arr([f.o[0] - 1.2, f.o[1] + sides[0]! * f.r[0]!], [f.o[0] - 2.0, f.o[1] + sides[0]! * f.r[0]!], 'accent', 'pull', 3),
      txt([jx(f, end - 1) + f.L * 0.55, 1.35], 'tendon ends', 'accent', 13));
  },
  widget: ({ J }) => {
    const f: Fing = { o: [-3.2, 0], L: J === 3 ? 2.3 : 1.8, r: Array(J).fill(0.32) };
    return { k: 'pick', options: Array.from({ length: J }, (_, k) => card([-5, -1.6, 4.4, 1.5], ...fingerEls(f, 'given', false, true), circ(jp(f, k), 0.65, 'accent', false, false, 3.5), txt([0.6, -1.25], `joint ${k + 1}`, 'given', 26))) };
  },
  truth: ({ end }) => Array.from({ length: end }, (_, k) => k),
  reveal: ({ J, end }) => { const f = TT_F(J); return Array.from({ length: end }, (_, k) => circ(jp(f, k), 0.75, 'truth', false, false, 3)).concat([truthText([0, 2.2], `J1 … J${end}`, 18)]); },
  hints: ({ J, end, sides }) => {
    const f = TT_F(J);
    return [
      [ring(tendonPts(f, sides, end).slice(-1)[0]!, 0.4)],
      [nudge([jx(f, end - 1) + f.L * 0.55, -1.6], [f.o[0], -1.6], 'crossed joints')],
      [bracket(f.o[0] - 0.3, jx(f, end - 1) + f.L * 0.55, -1.9)],
      [ring(jp(f, 0), 0.65), note([jx(f, 0), 1.3], 'crosses J1', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { end }) => p.length === 1 && p[0] === end - 1 && end > 1, hint: () => [note([0, -2.1], 'every joint it crosses', 15)] },
    { test: (p, { end }) => p.some((k) => k >= end), hint: () => [note([0, -2.1], 'past its end: no pull', 15)] },
  ],
}));

type Why = 'lighter' | 'stiffer' | 'fewer';
const WHY_TXT: Record<Why, string> = { lighter: 'lighter fingers', stiffer: 'stiffer fingers', fewer: 'fewer joints' };
function whyCard(w: Why): Scene2 {
  const f: Fing = { o: [-2.2, 0.3], L: w === 'fewer' ? 2.6 : 1.7, r: w === 'fewer' ? [0.25, 0.25] : [0.25, 0.25, 0.25] };
  return card([-4.2, -1.5, 4.2, 1.6], ...fingerEls(f, 'given', false),
    ...(w === 'stiffer' ? [seg([-2.2, 0.3], [3, 0.3], 'given', 14)] : []),
    ...(w === 'lighter' ? [arr([0.5, 1.4], [0.5, 0.85], 'accent', undefined, 2)] : []),
    txt([0.4, -1.1], WHY_TXT[w], 'given', 24));
}
P.push(defineProbe<{ J: number; order: Why[] }, number>({
  id: 'constraints.tendon-transmission/why-tendons', concept: 'constraints.tendon-transmission', pattern: 'pick-picture', prompt: 'What do remote motors with tendons buy?', difficulty: 1,
  generate: (r) => ({ J: r.pick([2, 3]), order: perm(r, ['lighter', 'stiffer', 'fewer'] as Why[]) }),
  scene: ({ J }) => {
    const a: Fing = { o: [-6.2, 1.6], L: 1.9, r: Array(J).fill(0.3) }, b: Fing = { o: [1.6, 1.6], L: 1.9, r: Array(J).fill(0.3) };
    return scene2([-8.2, -1.6, 8.2, 3.4],
      ...fingerEls(a, 'given', false), ...Array.from({ length: J }, (_, k) => rect(jx(a, k) - 0.45, 1.6 - 0.45, jx(a, k) + 0.45, 1.6 + 0.45, 'given', true)),
      txt([-4.2, -0.4], 'motors at joints', 'given', 14),
      ...fingerEls(b, 'given', false), ...tendonEls(b, Array(J).fill(1), J, 'accent', 0), ...tendonEls(b, Array(J).fill(-1), J, 'accent', 0),
      txt([3.6, -0.4], 'motors in palm', 'given', 14));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(whyCard) }),
  truth: ({ order }) => at(order, 'lighter'),
  reveal: ({ J }) => [ring([1.6 + 1.9 * (J - 1), 1.6], 0.6), truthText([3.6, 3.0], 'light, fast finger', 18)].map((e) => ({ ...e, role: 'truth' as Role })),
  hints: ({ J }) => [
    [...Array.from({ length: J }, (_, k) => ring([-6.2 + 1.9 * k, 1.6], 0.55))],
    [note([-4.2, -1.1], 'motors are heavy', 14)],
    [note([3.6, -1.1], 'mass in palm', 14)],
    [nudge([-3, 3.0], [-3, 2.3], 'weight here')],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'stiffer', hint: () => [note([0, -1.2], 'tendons stretch: less stiff', 15)] },
    { test: (p, { order }) => order[p] === 'fewer', hint: () => [note([0, -1.2], 'same joints in both', 15)] },
  ],
}));

// ═════════════ constraints.extension-function ═════════════
// Convention (shared with the coupling matrix and the elastic-tendon probes): hᵢ = how far tendon i's end is drawn OUT
// toward its motor. Bending a joint toward the side a tendon runs on shortens its path there, so the end comes out
// by r·θ: + for a top tendon and a counter-clockwise turn. Then P = (∂h/∂θ)ᵀ and τ = P f agree with "over top: +".
interface ExI { r: number[]; s: number[]; th: number[]; flip: number }
const exSides = (i: ExI, flip: boolean) => (flip ? i.s.map((s, k) => (k === i.flip ? -s : s)) : i.s);
/** Joint k's share of the extension: + (end drawn out) when the joint bends toward the tendon's side. */
const extTerm = (i: ExI, k: number, flip = false) => exSides(i, flip)[k]! * i.r[k]! * i.th[k]!;
const extSum = (i: ExI, flip = false) => cl(extTerm(i, 0, flip) + extTerm(i, 1, flip));
const EX_F = (i: ExI): Fing => ({ o: [-2.4, 0], L: 3.6, r: i.r.map((x) => x * 0.55) });
const EX_S = 2.5; // drawn length of one unit of extension (live arrow, hint bars, reveal)
const exEnd = (i: ExI, flip: boolean): V2 => tendonPts(EX_F(i), exSides(i, flip), 2, 0.05)[0]!;
function genEx(r: Rng, needFlip: boolean): ExI {
  for (let t = 0; t < 60; t++) {
    const i: ExI = { r: [r.pick([0.5, 1, 1.5]), r.pick([0.5, 1, 1.5])], s: [r.sign(), r.sign()], th: [r.sign() * r.pick([0.1, 0.2, 0.3, 0.4]), r.sign() * r.pick([0.1, 0.2, 0.3, 0.4])], flip: r.int(0, 1) };
    const v = extSum(i), w = extSum(i, true);
    if (Math.abs(v) > 0.04 && Math.abs(v) <= 1.0 && (!needFlip || (Math.abs(w) > 0.04 && Math.abs(w) <= 1.0 && Math.abs(Math.abs(w) - Math.abs(v)) > 0.04))) return i;
  }
  return { r: [1, 0.5], s: [1, -1], th: [0.2, 0.4], flip: 1 };
}
/** The finger after the turn: link 2 turned by θ₁ about J1, link 3 by θ₁ + θ₂ about the moved J2 (a faint ghost). */
function exGhost(i: ExI): El2[] {
  const f = EX_F(i), j1 = jp(f, 0), j2 = clP(addP(j1, mulP(u(i.th[0]! / D), f.L))), tip = clP(addP(j2, mulP(u((i.th[0]! + i.th[1]!) / D), f.L * 0.85)));
  return [armE([j1, j2, tip], 'fixed', { opacity: 0.35, width: 7 }), txt(addP(tip, [-0.4, i.th[0]! + i.th[1]! > 0 ? 0.45 : -0.45]), 'after turning', 'fixed', 13)];
}
/** The view: room for the ghost above or below, the bars and the reveal underneath. */
function exView(i: ExI): Box4 {
  const f = EX_F(i), j2y = f.L * Math.sin(i.th[0]!), ty = j2y + f.L * 0.85 * Math.sin(i.th[0]! + i.th[1]!), lo = Math.min(0, j2y, ty), hi = Math.max(0, j2y, ty);
  return [-7.4, cl(Math.min(-3.9, lo - 0.8)), 6.6, cl(Math.max(2.9, hi + 0.9))];
}
function exScene(i: ExI, flipped: boolean): El2[] {
  const f = EX_F(i), sides = exSides(i, flipped), e = exEnd(i, flipped);
  return [
    ...exGhost(i), ...fingerEls(f), ...tendonEls(f, sides, 2, 'given', 0.05, undefined, 2.5),
    ...(flipped ? [poly(tendonPts(f, i.s, 2, 0.05), 'fixed', 1.5, true)] : []),
    ...[0, 1].flatMap((k) => [...spin(jp(f, k), i.th[k]!, 'accent', f.r[k]! + 0.4), txt(addP(jp(f, k), [0, f.r[k]! + 1.05]), `θ_${k + 1} = ${n(i.th[k]!)}`, 'accent', 15),
      txt(addP(jp(f, k), [0.95, -0.25 - f.r[k]!]), `r = ${n(i.r[k]!)}`, 'given', 13)]),
    txt(addP(e, [0, sides[0]! > 0 ? 0.45 : -0.45]), 'end', 'given', 14), pt(e, 'given', undefined, 6),
    seg([e[0], -3.0], [e[0], -1.75], 'fixed', 1.5), txt([-6.2, -1.6], '← out', 'fixed', 13), txt([-6.2, exView(i)[3] - 0.5], '+ = end out', 'fixed', 14),
  ];
}
/** Hint 2: the arc r·θ that each pulley lets out ('out') or takes in ('in'); only joint `only` when given. */
function exArcs(i: ExI, flip: boolean, only?: number): El2[] {
  const f = EX_F(i), sides = exSides(i, flip);
  return [0, 1].filter((k) => only === undefined || k === only).flatMap((k): El2[] => {
    const c = sides[k]! > 0 ? 90 : 270, a = i.th[k]! / D, t = extTerm(i, k, flip);
    return [{ ...arcE(jp(f, k), f.r[k]! + 0.1, Math.min(c, c + a), Math.max(c, c + a), 'hint'), width: 7 } as El2,
      note(addP(jp(f, k), [0.95, sides[k]! * (f.r[k]! + 0.75)]), t > 0 ? 'out' : 'in', 16)];
  });
}
/** Hint 3: the joints' shares laid end to end beside the palm (+ = out, to the left), one row each. */
function exBars(i: ExI, flip: boolean): El2[] {
  const x0 = exEnd(i, flip)[0], t0 = extTerm(i, 0, flip), t1 = extTerm(i, 1, flip), xa = cl(x0 - EX_S * t0), xb = cl(xa - EX_S * t1);
  return [seg([x0, -2.0], [xa, -2.0], 'hint', 6), txt([cl((x0 + xa) / 2), -1.7], 'J1', 'hint', 12),
    seg([xa, -2.35], [xb, -2.35], 'hint', 6), txt([cl((xa + xb) / 2), -2.65], 'J2', 'hint', 12)];
}
const exLive = (i: ExI, p: number, flipped: boolean): El2[] => {
  const e = exEnd(i, flipped);
  return Math.abs(p) < 1e-9 ? [] : [arr(e, [cl(e[0] - p * EX_S), e[1]], 'pred', `Δh = ${n(p)}`, 3)];
};
/** Reveal: the summed share as a bar and the end where it ends up. */
const exReveal = (i: ExI, flip: boolean, eq: string): El2[] => {
  const e = exEnd(i, flip), x = cl(e[0] - EX_S * extSum(i, flip));
  return [seg([e[0], -2.75], [x, -2.75], 'truth', 6), truthPoint([x, e[1]]), truthText([2.6, -2.75], eq, 18)];
};
P.push(defineProbe<ExI, number>({
  id: 'constraints.extension-function/two-pulleys', concept: 'constraints.extension-function', pattern: 'set-value', prompt: 'Both joints turn. How much extension Δh?', difficulty: 3,
  generate: (r) => genEx(r, false),
  scene: (i) => scene2(exView(i), ...exScene(i, false)),
  widget: () => ({ k: 'value', min: -1.2, max: 1.2, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => extSum(i),
  live: (i, p) => exLive(i, p, false),
  reveal: (i) => exReveal(i, false, `Δh = ${pm(extTerm(i, 0))} ${sgnS(extTerm(i, 1))} ${n(Math.abs(extTerm(i, 1)))} = ${n(extSum(i))}`),
  hints: (i) => {
    const f = EX_F(i);
    return [
      [ring(addP(jp(f, 0), [0, i.s[0]! * f.r[0]!]), 0.35), ring(addP(jp(f, 1), [0, i.s[1]! * f.r[1]!]), 0.35)],
      [...exArcs(i, false), note([2.6, -1.9], 'bend toward: out', 15)],
      exBars(i, false),
      [note([2.6, -3.4], `J1: ${n(i.r[0]!)}·${n(Math.abs(i.th[0]!))} = ${pm(cl(extTerm(i, 0)))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p + extSum(i)) < 0.03, hint: () => [note([4.4, -1.25], 'bend toward it: end out', 14)] },
    { test: (p, i) => Math.abs(p - cl(i.s[0]! * i.th[0]! + i.s[1]! * i.th[1]!)) < 0.03 && (i.r[0] !== 1 || i.r[1] !== 1), hint: () => [note([4.4, -1.25], 'multiply each angle by r', 14)] },
  ],
}));

P.push(defineProbe<ExI, number>({
  id: 'constraints.extension-function/flip-side', concept: 'constraints.extension-function', pattern: 'set-value', prompt: 'Re-route one joint. New extension Δh?', difficulty: 3,
  generate: (r) => genEx(r, true),
  scene: (i) => scene2(exView(i), ...exScene(i, true),
    txt([-6.0, exView(i)[3] - 1.1], `old Δh = ${n(extSum(i))}`, 'given', 15), txt([-6.0, exView(i)[3] - 1.7], `J${i.flip + 1} re-routed`, 'accent', 14)),
  widget: () => ({ k: 'value', min: -1.2, max: 1.2, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => extSum(i, true),
  live: (i, p) => exLive(i, p, true),
  reveal: (i) => exReveal(i, true, `Δh = ${n(extSum(i))} ${sgnS(-2 * extTerm(i, i.flip))} ${n(Math.abs(2 * extTerm(i, i.flip)))} = ${n(extSum(i, true))}`),
  hints: (i) => {
    const f = EX_F(i);
    return [
      [ring(jp(f, i.flip), f.r[i.flip]! + 0.4)],
      [...exArcs(i, true, i.flip), note([0.2, -1.9], `only J${i.flip + 1} flips`, 14)],
      [note([0.2, -3.4], `old J${i.flip + 1}: ${pm(cl(extTerm(i, i.flip)))}`, 15)],
      exBars(i, true),
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p + extSum(i)) < 0.03, hint: () => [note([4.4, -1.25], 'only one joint changed side', 14)] },
    { test: (p, i) => Math.abs(p - extSum(i)) < 0.03, hint: () => [note([4.4, -1.25], 'that term changes sign', 14)] },
  ],
}));

// ═════════════ constraints.nonlinear-extension ═════════════
// Two guides: p1 = (−b, a) on link 1 and p2 = R(θ)(b, a) on link 2 (a: height above the joint, b: distance along the
// link); the tendon runs straight between them. Its path there is the chord 2√(a²+b²)cos(tan⁻¹(a/b) + θ/2), which is
// 2b at θ = 0. As in extension-function, h counts how far the end is drawn OUT, so h = 2b − chord (rises with θ).
interface NlI { a: number; b: number; th: number }
const nlP1 = (a: number, b: number): V2 => [-b, a];
const nlP2 = (a: number, b: number, thDeg: number): V2 => rotP([b, a], thDeg);
const nlLen = (a: number, b: number, thDeg: number) => lenP(subP(nlP1(a, b), nlP2(a, b, thDeg)));
/** How far the end is drawn out after bending by θ (the path between the guides shortens by this much). */
const nlOut = (a: number, b: number, thDeg: number) => cl(2 * b - nlLen(a, b, thDeg));
/** Moment arm: distance from the joint to the straight tendon line (= |dh/dθ|). */
const nlArm = (a: number, b: number, thDeg: number) => { const p1 = nlP1(a, b), d = subP(nlP2(a, b, thDeg), p1); return Math.abs(d[0] * -p1[1] - d[1] * -p1[0]) / lenP(d); };
function nlJoint(c: V2, S: number, a: number, b: number, th: number, tendonRole: Role = 'accent', dims = true): El2[] {
  const T = (p: V2): V2 => clP(addP(c, mulP(p, S)));
  const p1 = T(nlP1(a, b)), p2 = T(nlP2(a, b, th));
  return [
    seg(T([-1.7, 0]), c, 'given', 8), seg(c, T(rotP([1.7, 0], th)), 'given', 8), circ(c, 0.12 * S, 'given', true),
    circ(p1, 0.07 * S, 'given', false, false, 2), circ(p2, 0.07 * S, 'given', false, false, 2),
    poly([T([-1.7, a]), p1, p2, T(rotP([1.45, a], th))], tendonRole, 3), pt(T(rotP([1.45, a], th)), tendonRole, undefined, 5),
    ...(dims ? [seg(T([-b, -0.25]), T([0, -0.25]), 'fixed', 1.2), txt(T([-b / 2, -0.45]), `b = ${n(b)}`, 'given', 13),
      seg(T([-b - 0.12, 0]), T([-b - 0.12, a]), 'fixed', 1.2), txt(T([-b - 0.5, a / 2]), `a = ${n(a)}`, 'given', 13)] : []),
  ];
}
const nlGen = (r: Rng) => ({ a: r.pick([0.3, 0.4, 0.5]), b: r.pick([0.8, 1, 1.2]) });
const NL_PLOT = mkPlot(0, 90, -0.4, 1.6, 6, 10, 0);
P.push(defineProbe<NlI, number[]>({
  id: 'constraints.nonlinear-extension/sketch-bend', concept: 'constraints.nonlinear-extension', pattern: 'sketch-curve', prompt: 'Sketch how far the end draws out.', difficulty: 3,
  generate: (r) => ({ ...nlGen(r), th: 0 }),
  scene: ({ a, b }) => scene2([-9.4, -2.4, 11.4, 6.6],
    ...nlJoint([-5.4, 0.6], 1.8, a, b, 50), ...curl([-5.4, 0.6], 0.9, -10, 60, 'accent'), txt([-4.2, -0.5], 'θ: 0 → 90°', 'accent', 15),
    arr([-7.4, 1.65 + 1.8 * a], [-8.8, 1.65 + 1.8 * a], 'fixed', 'end out', 2),
    ...axesP(NL_PLOT, 'θ', 'Δh', [0.5, 1, 1.5], [30, 60, 90], (v) => `${v}°`)),
  widget: () => skW(NL_PLOT),
  truth: ({ a, b }) => skT(NL_PLOT, (t) => nlOut(a, b, t)),
  reveal: ({ a, b }) => [...curveP(NL_PLOT, (t) => nlOut(a, b, t), 0, 90, 'truth', 3), truthText(addP(NL_PLOT.P(90, nlOut(a, b, 90)), [-1.4, 0.5]), n(nlOut(a, b, 90)), 15),
    truthText([5, -1.6], 'path: −Δh', 14)],
  hints: ({ a, b }) => {
    const e = nlOut(a, b, 90);
    return [
      [ring(NL_PLOT.P(0, 0), 0.4)],
      [nudge(NL_PLOT.P(8, 0.05), NL_PLOT.P(8, 0.6), 'end drawn out')],
      [seg(NL_PLOT.P(90, e - 0.15), NL_PLOT.P(90, e + 0.15), 'hint', 4), note(addP(NL_PLOT.P(90, e), [-1.3, 0]), 'ends near', 13)],
      [poly([NL_PLOT.P(0, 0), NL_PLOT.P(60, a * 60 * D)], 'hint', 2, true), note(addP(NL_PLOT.P(60, a * 60 * D), [0.4, -0.45]), 'starts: a θ', 13)],
    ];
  },
  misconceptions: [
    { test: (p) => p[p.length - 1]! < p[0]! - 0.3, hint: () => [note([2, 6.2], 'toward it: end out', 14)] },
    { test: (p, { a, b }) => { const ys = p.map((_, k) => skV(NL_PLOT, p, k)), m = ys[15]!, chord = (ys[0]! + ys[30]!) / 2; return m > chord + 0.12 && nlOut(a, b, 45) < chord; }, hint: () => [note([2, 6.2], 'slow at first, then faster', 14)] },
  ],
}));

P.push(defineProbe<NlI, number>({
  id: 'constraints.nonlinear-extension/moment-arm', concept: 'constraints.nonlinear-extension', pattern: 'set-value', prompt: 'How fast does it shorten per radian here?', difficulty: 3,
  generate: (r) => ({ ...nlGen(r), th: r.pick([30, 60, 90, 60, 90]) }),
  scene: ({ a, b, th }) => scene2([-2.5, -0.9, 2.4, 2.3], ...nlJoint([0, 0], 1, a, b, th), ...curl([0, 0], 0.32, 8, th - 8, 'accent'),
    txt([0.55, -0.55], `θ = ${th}°`, 'accent', 16), txt([-1.5, 2.0], '|dh/dθ| = ?', 'given', 18)),
  widget: () => ({ k: 'value', min: 0, max: 1.5, step: 0.02, start: 0, display: 'slider' }),
  tolerance: 0.05,
  truth: ({ a, b, th }) => cl(Math.round(nlArm(a, b, th) * 50) / 50),
  live: (_i, p) => (p > 0.01 ? [circ([0, 0], p, 'pred', false, true, 2)] : []),
  reveal: ({ a, b, th }) => {
    const p1 = nlP1(a, b), d = unitP(subP(nlP2(a, b, th), p1)), foot = addP(p1, mulP(d, -(p1[0] * d[0] + p1[1] * d[1])));
    return [seg([0, 0], clP(foot), 'truth', 3), truthText([1.2, 2.0], `arm = ${n(nlArm(a, b, th))}`, 18)];
  },
  hints: ({ a, b, th }) => {
    const p1 = nlP1(a, b), d = unitP(subP(nlP2(a, b, th), p1)), foot = addP(p1, mulP(d, -(p1[0] * d[0] + p1[1] * d[1])));
    return [
      [ring([0, 0], 0.25)],
      [note([1.2, 1.4], 'distance to tendon', 13)],
      [note([1.2, 1.0], `between ${n(a)} and ${n(cl(Math.hypot(a, b)))}`, 13)],
      [poly([[0, 0], clP(foot)], 'hint', 2.5, true), mark(clP(foot))],
    ];
  },
  misconceptions: [
    { test: (p, { a, th }) => th > 0 && Math.abs(p - a) < 0.04, hint: () => [note([0, -0.7], 'the arm grows with bending', 13)] },
    { test: (p, { a, b }) => Math.abs(p - Math.hypot(a, b)) < 0.04, hint: () => [note([0, -0.7], 'measure perpendicular to the tendon', 13)] },
  ],
}));

// ═════════════ constraints.coupling-matrix ═════════════
const term = (c: number, v: string, first = false) => `${c < 0 ? '−' : first ? '' : '+'}${first ? '' : ' '}${Math.abs(c) === 1 ? '' : n(Math.abs(c))}${v}`;
const hForm = (k: number, a: number, b: number) => `h_${k} = l_${k} ${term(a, 'θ_1')} ${term(b, 'θ_2')}`;
interface CmI { a: number; b: number; c: number; d: number }
const NZ = [-2, -1, 1, 2];
P.push(defineProbe<CmI, V2>({
  id: 'constraints.coupling-matrix/first-column', concept: 'constraints.coupling-matrix', pattern: 'place-vector', prompt: 'Draw the first column of P.', difficulty: 2,
  generate: (r) => { let i: CmI; let t = 0; do i = { a: r.pick(NZ), b: r.pick(NZ), c: r.pick(NZ), d: r.pick(NZ) }; while (i.b === i.c && t++ < 30); return i; },
  scene: ({ a, b, c, d }) => scene2([-3.6, -3.4, 9.6, 3.6], ...panel(-3, -3, 3, 3, [0, 0], 1, 'P_11', 'P_21', 1),
    txt([6.4, 2.4], hForm(1, a, b), 'given', 20), txt([6.4, 1.4], hForm(2, c, d), 'given', 20),
    txt([6.4, 0.0], 'P = (∂h/∂θ)ᵀ', 'given', 20), txt([6.4, -1.0], 'τ = P f', 'fixed', 16)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 1 }),
  truth: ({ a, b }) => [a, b],
  reveal: ({ a, b }) => [truthArrow([0, 0], [a, b], `(${n(a)}, ${n(b)})`)],
  hints: ({ a, b }) => [
    [box([6.4, 2.4], 5.2, 0.8)],
    [note([6.4, -2.0], 'column 1 ↔ tendon 1', 14)],
    [note([6.4, -2.7], 'entries: ∂h_1/∂θ_i', 14)],
    [mark([a, 0], `∂h_1/∂θ_1 = ${n(a)}`)],
  ],
  misconceptions: [
    { test: (p, { a, c }) => p[0] === a && p[1] === c, hint: () => [note([6.4, -3.2], 'column 1 comes from h₁', 14)] },
    { test: (p, { a, b }) => p[0] === -a && p[1] === -b, hint: () => [note([6.4, -3.2], 'keep the signs', 14)] },
  ],
}));

interface CtI2 { r: number[]; s: number[]; f: number; s2: number[] }
// Pulleys drawn at 0.75 × r; the palm sits clear of the biggest one (gap = biggest drawn radius + 0.3).
const CT_F = (i: CtI2): Fing => { const r = i.r.map((x) => x * 0.75); return { o: [-11.9, 0], L: 3.3, r, gap: Math.max(0.55, Math.max(...r) + 0.3) }; };
P.push(defineProbe<CtI2, V2>({
  id: 'constraints.coupling-matrix/pull-one', concept: 'constraints.coupling-matrix', pattern: 'place-point', prompt: 'Pull tendon 1. Place (τ₁, τ₂).', difficulty: 3,
  generate: (r) => ({ r: [r.pick([0.5, 1, 1.5]), r.pick([0.5, 1, 1.5])], s: [r.sign(), r.sign()], f: r.pick([1, 2, 3]), s2: [r.sign(), r.sign()] }),
  scene: (i) => {
    const f = CT_F(i);
    const x0 = f.o[0] - gapOf(f) - 0.65, y1 = f.o[1] + i.s[0]! * f.r[0]!;
    return scene2([-16.2, -5.4, 6.2, 5.6], ...fingerEls(f, 'given', false),
      ...tendonEls(f, i.s2.map((x, k) => (x === i.s[k] ? -x : x)), 2, 'fixed', 0.12, '2', 1.5),
      ...tendonEls(f, i.s, 2, 'accent', 0, undefined, 3),
      arr([x0, y1], [x0 - 1.2, y1], 'accent', `f₁ = ${i.f}`, 3),
      ...[0, 1].map((k) => txt([jx(f, k), f.o[1] - Math.max(...f.r) - 0.6], `J${k + 1}: r = ${n(i.r[k]!)}`, 'given', 13)),
      ...curl([-11.5, 3.2], 0.55, 20, 160, 'fixed'), txt([-9.6, 3.2], 'over top: +', 'fixed', 14),
      ...panel(-5, -5, 5, 5, [0, 0], 1, 'τ_1', 'τ_2', 2));
  },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: (i) => [cl(i.s[0]! * i.r[0]! * i.f), cl(i.s[1]! * i.r[1]! * i.f)],
  reveal: (i) => { const t: V2 = [cl(i.s[0]! * i.r[0]! * i.f), cl(i.s[1]! * i.r[1]! * i.f)]; return [truthArrow([0, 0], t), truthPoint(t, `(${n(t[0])}, ${n(t[1])})`)]; },
  hints: (i) => {
    const f = CT_F(i), t: V2 = [i.s[0]! * i.r[0]! * i.f, i.s[1]! * i.r[1]! * i.f];
    return [
      [ring(addP(jp(f, 0), [0, i.s[0]! * f.r[0]!]), 0.35), ring(addP(jp(f, 1), [0, i.s[1]! * f.r[1]!]), 0.35)],
      [...spin(jp(f, 0), i.s[0]!, 'hint', f.r[0]! + 0.5), ...spin(jp(f, 1), i.s[1]!, 'hint', f.r[1]! + 0.5)],
      [rect(Math.min(0, Math.sign(t[0]) * 5), Math.min(0, Math.sign(t[1]) * 5), Math.max(0, Math.sign(t[0]) * 5), Math.max(0, Math.sign(t[1]) * 5), 'hint', false, 2.5)],
      [mark([t[0], 0], `τ₁ = ${n(cl(t[0]))}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p[0] - i.s[1]! * i.r[1]! * i.f) < 0.1 && Math.abs(p[1] - i.s[0]! * i.r[0]! * i.f) < 0.1 && (i.s[0]! * i.r[0]! !== i.s[1]! * i.r[1]!), hint: () => [note([0, -4.4], 'τ₁ is the first joint', 14)] },
    { test: (p, i) => Math.abs(p[0] - i.s[0]! * i.f) < 0.1 && Math.abs(p[1] - i.s[1]! * i.f) < 0.1 && (i.r[0] !== 1 || i.r[1] !== 1), hint: () => [note([0, -4.4], 'torque = radius × tension', 14)] },
    { test: (p, i) => Math.abs(p[0] + i.s[0]! * i.r[0]! * i.f) < 0.1 && Math.abs(p[1] + i.s[1]! * i.r[1]! * i.f) < 0.1, hint: () => [note([0, -4.4], 'it turns toward the tendon', 14)] },
  ],
}));

// Power balance: the motor's work f·Δe equals the joint's work τ·Δθ, so τ = (Δe/Δθ) f = P f. The routing is
// hidden in a housing, so only the two small motions can be used, not a pulley radius.
interface WbI { dth: number; Pk: number; f: number }
const wbDe = (i: WbI) => cl(i.Pk * i.dth);
const wbTau = (i: WbI) => cl(i.Pk * i.f);
const WB_J: V2 = [-2.2, -0.8], WB_S = 3, WB_X = 3.4;
const wbBar = (y: number, w: number, role: Role): El2 => seg([WB_X, y], [cl(WB_X + w * WB_S), y], role, 12);
P.push(defineProbe<WbI, number>({
  id: 'constraints.coupling-matrix/work-balance', concept: 'constraints.coupling-matrix', pattern: 'set-value', prompt: 'Pull the tendon. What torque at the joint?', difficulty: 3,
  generate: (r) => ({ dth: r.pick([0.1, 0.2]), Pk: r.pick([0.5, 1, 1.5, 2]), f: r.pick([2, 3, 4]) }),
  scene: (i) => {
    const deg = i.dth / D, ty = WB_J[1] + 0.55;
    return scene2([-7.4, -3.4, 8.8, 3.4],
      rect(-6.9, ty - 0.5, -6.0, ty + 0.5, 'fixed', true), txt([-6.45, ty - 0.9], 'motor', 'fixed', 13),
      poly([[-6.0, ty], [WB_J[0] - 0.2, ty]], 'accent', 3), arr([-4.0, ty], [-5.2, ty], 'accent', `f = ${i.f}`, 3),
      txt([-4.6, ty + 0.75], `Δe = ${n(wbDe(i))}`, 'accent', 15),
      seg(WB_J, addP(WB_J, [3.2, 0]), 'fixed', 7, true), seg(WB_J, clP(addP(WB_J, mulP(u(deg), 3.2))), 'given', 8),
      circ(WB_J, 0.75, 'fixed', true), circ(WB_J, 0.75, 'given', false, false, 2), txt([WB_J[0], WB_J[1] - 1.2], 'routing hidden', 'fixed', 13),
      arcE(WB_J, 2.4, 0, deg, 'accent'), txt(addP(WB_J, [4.45, 0.4]), `Δθ = ${n(i.dth)}`, 'accent', 15),
      txt([WB_X + 1.6, 2.85], 'tendon work', 'given', 14), txt([WB_X - 0.75, 2.2], 'f·Δe', 'accent', 15), wbBar(2.2, i.f * wbDe(i), 'accent'),
      txt([WB_X + 1.6, 1.45], 'joint work', 'given', 14), txt([WB_X - 0.75, 0.8], 'τ·Δθ', 'given', 15), seg([WB_X, 0.45], [WB_X, 1.15], 'fixed', 1.5));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'slider' }),
  truth: wbTau,
  live: (i, p) => (p > 1e-9 ? [wbBar(0.8, Math.min(p * i.dth, 1.75), 'pred')] : []),
  reveal: (i) => [wbBar(0.8, i.f * wbDe(i), 'truth'), truthText([-3.0, -2.75], `τ = ${i.f}·${n(wbDe(i))} / ${n(i.dth)} = ${n(wbTau(i))}`, 18)],
  hints: (i) => [
    [box([-4.6, WB_J[1] + 1.3], 2.4, 0.6), box(addP(WB_J, [4.45, 0.4]), 2.4, 0.6)],
    [note([5.9, -0.7], 'work in = out', 15)],
    [note([5.9, -1.4], `f·Δe = ${n(cl(i.f * wbDe(i)))}`, 15)],
    [note([5.9, -2.1], `τ × ${n(i.dth)} = ${n(cl(i.f * wbDe(i)))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.Pk !== 1 && Math.abs(p - i.f) < 0.1, hint: () => [note([5.9, -2.9], 'Δe and Δθ differ here', 14)] },
    { test: (p, i) => Math.abs(p - cl(i.f * wbDe(i))) < 0.1 && Math.abs(p - wbTau(i)) > 0.1, hint: () => [note([5.9, -2.9], 'then divide by Δθ', 14)] },
    { test: (p, i) => Math.abs(p - cl((i.f * i.dth) / wbDe(i))) < 0.1 && Math.abs(p - wbTau(i)) > 0.1, hint: () => [note([5.9, -2.9], 'the ratio is Δe / Δθ', 14)] },
  ],
}));

// ═════════════ constraints.tendon-dynamics ═════════════
interface TdI { r: number; I: number; f1: number; f2: number }
const tdTruth = ({ r, I, f1, f2 }: TdI) => cl((r * (f1 - f2)) / I);
function pulleyJoint(c: V2, R: number, linkLen: number, ang = 0, role: Role = 'given'): El2[] {
  return [seg(c, addP(c, mulP(u(ang), linkLen)), role, 9), circ(c, R, 'fixed', true), circ(c, R, role, false, false, 2.5), pt(c, role, undefined, 4)];
}
P.push(defineProbe<TdI, number>({
  id: 'constraints.tendon-dynamics/antagonist-accel', concept: 'constraints.tendon-dynamics', pattern: 'set-value', prompt: 'Two tendons pull. What is θ̈?', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const i = { r: r.pick([0.5, 1]), I: r.pick([0.5, 1, 2]), f1: r.int(1, 6), f2: r.int(1, 6) };
      if (i.f1 !== i.f2 && Math.abs(tdTruth(i)) <= 8 && Math.abs((tdTruth(i) * 4) - Math.round(tdTruth(i) * 4)) < 1e-9) return i;
    }
    return { r: 1, I: 1, f1: 4, f2: 1 };
  },
  scene: (i) => {
    const R = i.r * 1.6;
    return scene2([-7, -3.4, 5.4, 3.4], ...pulleyJoint([0, 0], R, 4),
      seg([-4.4, R], [0, R], 'given', 2.5), seg([-4.4, -R], [0, -R], 'given', 2.5), arcE([0, 0], R, 90, 270, 'given'),
      arr([-4.5, R], [-4.5 - 0.35 * i.f1, R], 'accent', `f₁ = ${i.f1}`, 3), arr([-4.5, -R], [-4.5 - 0.35 * i.f2, -R], 'accent', `f₂ = ${i.f2}`, 3),
      txt([0.9, -R - 0.5], `r = ${n(i.r)}`, 'given', 15), txt([3, 0.7], `I = ${n(i.I)}`, 'given', 16),
      ...curl([0, 0], R + 0.55, 30, 150, 'fixed'), txt([0, R + 1.3], '+θ', 'fixed', 15),
      txt([3, -2.6], 'no gravity', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.25, start: 0, display: 'slider' }),
  truth: tdTruth,
  live: (i, p) => (Math.abs(p) < 1e-9 ? [] : spin([0, 0], p, 'pred', i.r * 1.6 + 1.0, `θ̈ = ${n(p)}`)),
  reveal: (i) => [truthText([1.2, 2.8], `${n(i.r)}(${i.f1} − ${i.f2}) / ${n(i.I)} = ${n(tdTruth(i))}`, 20)],
  hints: (i) => {
    const R = i.r * 1.6;
    return [
      [ring([-4.5 - 0.17 * i.f1, R], 0.5), ring([-4.5 - 0.17 * i.f2, -R], 0.5)],
      [...spin([0, 0], i.f1 - i.f2, 'hint', R + 0.9), note([-2.2, 0], i.f1 > i.f2 ? 'top wins' : 'bottom wins', 14)],
      [note([3, 2.0], `τ = ${n(i.r)}(f₁ − f₂)`, 15)],
      [note([3, -1.6], `τ = ${n(cl(i.r * (i.f1 - i.f2)))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p + tdTruth(i)) < 0.1, hint: () => [note([0, -3.0], 'the bigger pull wins', 14)] },
    { test: (p, i) => i.r !== 1 && Math.abs(p - (i.f1 - i.f2) / i.I) < 0.1, hint: () => [note([0, -3.0], 'torque needs the radius', 14)] },
    { test: (p, i) => i.I !== 1 && Math.abs(p - i.r * (i.f1 - i.f2)) < 0.1, hint: () => [note([0, -3.0], 'divide the torque by I', 14)] },
  ],
}));

type TKind = 'massless' | 'heavy' | 'slack';
const TK_TXT: Record<TKind, string> = { massless: 'massless tendon', heavy: 'heavy tendon', slack: 'slack tendon' };
function tendonCard(k: TKind): Scene2 {
  const line: El2 = k === 'slack' ? poly(Array.from({ length: 21 }, (_, j): V2 => [-2.6 + j * 0.2, 0.7 + 0.3 * Math.sin(j * 0.9)]), 'accent', 2.5)
    : poly([[-2.6, 0.7], [1.2, 0.7]], 'accent', k === 'heavy' ? 7 : 2);
  return card([-3.6, -1.4, 3.6, 1.8], rect(-3.4, 0.2, -2.6, 1.2, 'fixed', true), line, ...pulleyJoint([1.6, 0.2], 0.5, 1.6),
    ...(k === 'heavy' ? [-2, -1, 0, 0.8].map((x) => pt([x, 0.7], 'given', undefined, 5)) : []), txt([0, -1.0], TK_TXT[k], 'given', 24));
}
P.push(defineProbe<{ order: TKind[]; f: number }, number>({
  id: 'constraints.tendon-dynamics/instant-force', concept: 'constraints.tendon-dynamics', pattern: 'pick-picture', prompt: 'Which tendon delivers the motor force instantly?', difficulty: 2,
  generate: (r) => ({ order: perm(r, ['massless', 'heavy', 'slack'] as TKind[]), f: r.int(2, 5) }),
  scene: ({ f }) => scene2([-7, -2.8, 5.4, 3.0], rect(-6.6, -0.6, -5.2, 0.9, 'fixed', true), txt([-5.9, -1.0], 'motor', 'fixed', 13),
    seg([-5.2, 0.6], [0, 0.6], 'given', 2.5), ...pulleyJoint([0, 0], 0.6, 4), arr([-5.3, 1.5], [-6.3, 1.5], 'accent', `f = ${f}`, 3),
    txt([2, 2.2], 'τ = P f ?', 'given', 22), txt([2, -1.6], 'joint', 'fixed', 13)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(tendonCard) }),
  truth: ({ order }) => at(order, 'massless'),
  reveal: () => [truthText([2, -2.3], 'massless: instant', 20)],
  hints: () => [
    [ring([-2.6, 0.6], 0.6)],
    [note([-2.6, -0.6], 'mass needs force', 14)],
    [note([-2.6, -1.3], 'slack: no pull', 14)],
    [note([2, 1.3], 'm = 0 ⇒ F = 0', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'heavy', hint: () => [note([0, 2.6], 'some force accelerates the tendon', 14)] },
    { test: (p, { order }) => order[p] === 'slack', hint: () => [note([0, 2.6], 'slack must tighten first', 14)] },
  ],
}));

// ═════════════ constraints.two-link-tendon-finger ═════════════
// Four tendons: 1, 2 end on link 1 (top / bottom of J1); 3, 4 cross J1 and end on link 2.
const TL_F: Fing = { o: [-5.2, 0], L: 4, r: [0.6, 0.45] };
const TL_SIDES = [[1, 1], [-1, -1], [1, 1], [-1, -1]], TL_END = [1, 1, 2, 2], TL_LANE = [0, 0, 0.22, 0.22];
interface TlI { k: number; f: number; r1: number; r2: number }
const tlF = (i: TlI): Fing => ({ ...TL_F, r: [i.r1 * 0.6, i.r2 * 0.6] });
P.push(defineProbe<TlI, number>({
  id: 'constraints.two-link-tendon-finger/outer-pull', concept: 'constraints.two-link-tendon-finger', pattern: 'set-value', prompt: 'Pull an outer tendon. Torque on joint 1?', difficulty: 3,
  generate: (r) => ({ k: r.pick([2, 3]), f: r.int(1, 4), r1: r.pick([0.5, 1]), r2: r.pick([0.5, 1]) }),
  scene: (i) => {
    const f = tlF(i);
    return scene2([-7.6, -2.8, 4.8, 2.8], ...fingerEls(f),
      ...[0, 1, 2, 3].flatMap((t) => (t === i.k ? [] : tendonEls(f, TL_SIDES[t]!, TL_END[t]!, 'fixed', TL_LANE[t]!, String(t + 1), 1.5))),
      ...tendonEls(f, TL_SIDES[i.k]!, 2, 'accent', TL_LANE[i.k]!, undefined, 3),
      arr([f.o[0] - 1.2, TL_SIDES[i.k]![0]! * (f.r[0]! + 0.22)], [f.o[0] - 2.2, TL_SIDES[i.k]![0]! * (f.r[0]! + 0.22)], 'accent', `f = ${i.f}`, 3),
      txt([jx(f, 0) + 1.0, -2.2], `r₁ = ${n(i.r1)}`, 'given', 14), txt([jx(f, 1) + 1.0, -2.2], `r₂ = ${n(i.r2)}`, 'given', 14),
      ...curl([2.6, 2.0], 0.4, 20, 160, 'fixed'), txt([3.9, 2.0], 'τ > 0', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: (i) => cl(TL_SIDES[i.k]![0]! * i.r1 * i.f),
  live: (i, p) => (Math.abs(p) < 1e-9 ? [] : spin(jp(tlF(i), 0), p, 'pred', 1.3, `τ₁ = ${n(p)}`)),
  reveal: (i) => [...spin(jp(tlF(i), 0), TL_SIDES[i.k]![0]!, 'truth', 1.3), truthText([jx(tlF(i), 0), 2.3], `τ₁ = ${n(cl(TL_SIDES[i.k]![0]! * i.r1 * i.f))}`, 18)],
  hints: (i) => {
    const f = tlF(i);
    return [
      [ring(jp(f, 0), f.r[0]! + 0.45)],
      [...spin(jp(f, 0), TL_SIDES[i.k]![0]!, 'hint', f.r[0]! + 0.8), note([jx(f, 0), -1.7], 'crosses J1 too', 13)],
      [note([0, 2.4], `|τ₁| ≤ ${n(cl(i.r1 * i.f))}`, 15)],
      [note([0, -2.6], 'τ₁ = ± r₁ f', 15)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(p) < 0.1, hint: (i) => [note([jx(tlF(i), 0), 2.3], 'it crosses joint 1 too', 14)] },
    { test: (p, i) => i.r1 !== i.r2 && Math.abs(Math.abs(p) - i.r2 * i.f) < 0.1, hint: (i) => [note([jx(tlF(i), 0), 2.3], 'use joint 1’s radius', 14)] },
    { test: (p, i) => Math.abs(p + TL_SIDES[i.k]![0]! * i.r1 * i.f) < 0.1, hint: (i) => [note([jx(tlF(i), 0), 2.3], 'it turns toward the tendon', 14)] },
  ],
}));

interface TzI { ends: number[] }
P.push(defineProbe<TzI, number>({
  id: 'constraints.two-link-tendon-finger/zero-entries', concept: 'constraints.two-link-tendon-finger', pattern: 'count', prompt: 'How many entries of P are zero?', difficulty: 3,
  generate: (r) => { const k1 = r.pick([1, 2, 2, 3]); return { ends: r.shuffle([...Array(k1).fill(1), ...Array(4 - k1).fill(2)]) }; },
  scene: ({ ends }) => {
    const f = TL_F, sides = [[1, 1], [-1, -1], [1, 1], [-1, -1]];
    return scene2([-7.6, -3.4, 9.0, 3.0], ...fingerEls(f),
      ...ends.flatMap((e, t) => tendonEls(f, sides[t]!, e, t === 0 || t === 2 ? 'accent' : 'given', t < 2 ? 0 : 0.22, String(t + 1), 2)),
      mat([4.4, 1.9], [['?', '?', '?', '?'], ['?', '?', '?', '?']], 'given', 30), txt([3.8, 1.2], 'P =', 'given', 18),
      txt([6.3, -0.6], 'rows J1, J2', 'fixed', 13), txt([6.3, -1.1], 'cols tendons 1–4', 'fixed', 13));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ ends }) => ends.filter((e) => e === 1).length,
  reveal: ({ ends }) => [mat([4.4, -1.6], [ends.map(() => '±r'), ends.map((e) => (e === 1 ? 0 : '±r'))], 'truth', 30)],
  hints: ({ ends }) => {
    const t = ends.indexOf(1), f = TL_F;
    return [
      [box([6.3, 1.1], 4.4, 1.9)],
      [note([6.3, 2.6], 'zeros: row J2', 13)],
      [ring([jx(f, 1), 0], 0.8), note([jx(f, 1), -1.6], 'who reaches J2?', 13)],
      [ring(tendonPts(f, t % 2 === 0 ? [1, 1] : [-1, -1], 1, t < 2 ? 0 : 0.22).slice(-1)[0]!, 0.4), note([jx(f, 0) + 2, 2.4], `tendon ${t + 1} stops`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, { ends }) => p === ends.filter((e) => e === 2).length && p !== ends.filter((e) => e === 1).length, hint: () => [note([0, -2.9], 'zero where a tendon never reaches', 14)] },
    { test: (p) => p === 0, hint: () => [note([0, -2.9], 'short tendons skip joint 2', 14)] },
  ],
}));

// ═════════════ constraints.position-controlled-tendon ═════════════
/** A zig-zag spring from a to b. */
function spring(a: V2, b: V2, role: Role = 'given', coils = 6, amp = 0.18, width = 2): El2 {
  const d = subP(b, a), L = lenP(d), t = unitP(d), nrm = perpP(t), pts: V2[] = [a, addP(a, mulP(t, L * 0.15))];
  for (let k = 1; k <= 2 * coils; k++) pts.push(addP(addP(a, mulP(t, L * (0.15 + (0.7 * (k - 0.5)) / (2 * coils)))), mulP(nrm, k % 2 ? amp : -amp)));
  pts.push(addP(a, mulP(t, L * 0.85)), b);
  return poly(pts.map(clP), role, width);
}
/** One joint with two elastic tendons: motors at x = −6.4, springs, then cables to the pulley top / bottom. */
function elasticJoint(R: number, bend: number, labels: [string, string] = ['k₁', 'k₂'], role: Role = 'given'): El2[] {
  return [
    rect(-7.2, R - 0.45, -6.3, R + 0.45, 'fixed', true), rect(-7.2, -R - 0.45, -6.3, -R + 0.45, 'fixed', true),
    spring([-6.3, R], [-3.2, R], role), spring([-6.3, -R], [-3.2, -R], role), seg([-3.2, R], [0, R], role, 2), seg([-3.2, -R], [0, -R], role, 2),
    arcE([0, 0], R, 90, 270, role), txt([-4.75, R + 0.55], labels[0], 'given', 15), txt([-4.75, -R - 0.55], labels[1], 'given', 15),
    ...pulleyJoint([0, 0], R, 4, bend),
  ];
}
type Rot = 'ccw' | 'cw' | 'none';
const ROT_TXT: Record<Rot, string> = { ccw: 'counter-clockwise', cw: 'clockwise', none: 'no torque' };
const rotCard = (k: Rot): Scene2 => card([-2.6, -1.8, 2.6, 1.9], ...pulleyJoint([-0.6, 0.2], 0.45, 2.4),
  ...(k === 'none' ? [txt([-0.6, 1.25], '0', 'accent', 22)] : spin([-0.6, 0.2], k === 'ccw' ? 1 : -1, 'accent', 0.95)), txt([0, -1.35], ROT_TXT[k], 'given', 22));
P.push(defineProbe<{ bend: number; order: Rot[] }, number>({
  id: 'constraints.position-controlled-tendon/restoring-torque', concept: 'constraints.position-controlled-tendon', pattern: 'pick-picture', prompt: 'Motors held, finger bent. Which way is τ?', difficulty: 1,
  generate: (r) => ({ bend: r.sign() * r.pick([20, 30, 40]), order: perm(r, ['ccw', 'cw', 'none'] as Rot[]) }),
  scene: ({ bend }) => scene2([-7.8, -3.4, 5.2, 3.6], ...elasticJoint(1, bend),
    seg([0, 0], [4, 0], 'given', 2, true), ...curl([0, 0], 2.6, bend > 0 ? 3 : -3, bend, 'accent', 'bent'),
    txt([-6.75, 2.0], 'motors held', 'fixed', 13), txt([3.4, -0.45], 'rest', 'fixed', 13)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(rotCard) }),
  truth: ({ bend, order }) => at(order, bend > 0 ? 'cw' : 'ccw'),
  reveal: ({ bend }) => [...spin([0, 0], -bend, 'truth', 1.6), truthText([2, 3.0], 'springs pull back', 18)],
  hints: ({ bend }) => [
    [ring([-4.75, bend > 0 ? -1 : 1], 0.8)],
    [note([-4.75, bend > 0 ? -2.3 : 2.3], 'this one stretches', 13)],
    [note([2.5, -2.6], 'stretched pulls harder', 14)],
    [nudge([-2.0, bend > 0 ? -1.6 : 1.6], [-3.4, bend > 0 ? -1.6 : 1.6], 'more tension')],
  ],
  misconceptions: [
    { test: (p, { bend, order }) => order[p] === (bend > 0 ? 'ccw' : 'cw'), hint: () => [note([0, -2.6], 'springs resist the bend', 14)] },
    { test: (p, { order }) => order[p] === 'none', hint: () => [note([0, -2.6], 'one spring stretches more', 14)] },
  ],
}));

interface PkI { r: number; k1: number; k2: number; e1: number; e2: number }
const pkOld = (i: PkI) => cl(i.r * (i.k1 * i.e1 - i.k2 * i.e2));
const pkNew = (i: PkI) => cl(i.r * (2 * i.k1 * i.e1 - i.k2 * i.e2));
P.push(defineProbe<PkI, number>({
  id: 'constraints.position-controlled-tendon/double-stiffness', concept: 'constraints.position-controlled-tendon', pattern: 'set-value', prompt: 'k₁ doubles. New joint torque τ?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 80; t++) {
      const i = { r: r.pick([0.5, 1]), k1: r.int(1, 3), k2: r.int(1, 3), e1: r.pick([0.5, 1, 1.5, 2]), e2: r.pick([0.5, 1, 1.5, 2]) };
      if (Math.abs(pkNew(i)) <= 8 && Math.abs(pkNew(i)) > 0.2 && Math.abs(pkNew(i) - 2 * pkOld(i)) > 0.3) return i;
    }
    return { r: 1, k1: 1, k2: 2, e1: 2, e2: 0.5 };
  },
  scene: (i) => scene2([-8.2, -3.6, 5.4, 3.6], ...elasticJoint(1, 0, [`k₁: ${i.k1} → ${2 * i.k1}`, `k₂ = ${i.k2}`]),
    arr([-7.3, 1], [-7.3 - 0.4 * i.e1, 1], 'accent', `Δe₁ = ${n(i.e1)}`, 3), arr([-7.3, -1], [-7.3 - 0.4 * i.e2, -1], 'accent', `Δe₂ = ${n(i.e2)}`, 3),
    txt([0.9, -1.5], `r = ${n(i.r)}`, 'given', 15), txt([3, 2.6], `old τ = ${n(pkOld(i))}`, 'given', 16),
    ...curl([0, 0], 1.6, 30, 150, 'fixed'), txt([0, 2.3], '+τ', 'fixed', 14)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.25, start: 0, display: 'slider' }),
  truth: pkNew,
  live: (_i, p) => (Math.abs(p) < 1e-9 ? [] : spin([0, 0], p, 'pred', 2.3, `τ = ${n(p)}`)),
  reveal: (i) => [truthText([2.4, -2.6], `${n(i.r)}(${2 * i.k1}·${n(i.e1)} − ${i.k2}·${n(i.e2)}) = ${n(pkNew(i))}`, 19)],
  hints: (i) => [
    [ring([-4.75, 1], 0.9)],
    [note([2.4, 1.6], 'only f₁ changes', 14)],
    [note([2.4, -1.6], `f₁: ${n(cl(i.k1 * i.e1))} → ${n(cl(2 * i.k1 * i.e1))}`, 15)],
    [note([2.4, -2.2], `τ = ${n(i.r)}(f₁ − ${n(cl(i.k2 * i.e2))})`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - 2 * pkOld(i)) < 0.15, hint: () => [note([0, -3.1], 'k₂ did not double', 14)] },
    { test: (p, i) => Math.abs(p - pkOld(i)) < 0.15, hint: () => [note([0, -3.1], 'stiffer spring pulls harder', 14)] },
  ],
}));

// ═════════════ constraints.tendon-stiffness-example ═════════════
interface TsT { sides: number[]; end: number; k: number }
interface TsI { r1: number; r2: number; ts: TsT[] }
const tsP = (i: TsI, t: TsT, j: number) => (j < t.end ? t.sides[j]! * (j === 0 ? i.r1 : i.r2) : 0);
const tsS = (i: TsI, a: number, b: number) => cl(i.ts.reduce((s, t) => s + t.k * tsP(i, t, a) * tsP(i, t, b), 0));
const TS_F = (i: TsI): Fing => ({ o: [-5.6, 0], L: 4, r: [i.r1 * 0.7, i.r2 * 0.7] });
P.push(defineProbe<TsI, number>({
  id: 'constraints.tendon-stiffness-example/off-diagonal', concept: 'constraints.tendon-stiffness-example', pattern: 'set-value', prompt: 'What is the coupling stiffness S₁₂?', difficulty: 4,
  generate: (r) => {
    for (let t = 0; t < 80; t++) {
      const c = r.pick([1, 2]), ts: TsT[] = [{ sides: [1, 0], end: 1, k: r.int(1, 3) }, { sides: [-1, 0], end: 1, k: r.int(1, 3) }];
      const longSides = r.shuffle([[1, 1], [-1, -1], [1, -1], [-1, 1]]).slice(0, c);
      for (const s of longSides) ts.push({ sides: s, end: 2, k: r.int(1, 3) });
      const i = { r1: r.pick([0.5, 1]), r2: r.pick([0.5, 1]), ts };
      if (Math.abs(tsS(i, 0, 1)) > 0.1 && Math.abs(tsS(i, 0, 1)) <= 6) return i;
    }
    return { r1: 1, r2: 0.5, ts: [{ sides: [1, 0], end: 1, k: 1 }, { sides: [-1, 0], end: 1, k: 2 }, { sides: [1, 1], end: 2, k: 2 }] };
  },
  scene: (i) => {
    const f = TS_F(i);
    return scene2([-8.4, -2.6, 8.4, 2.6], ...fingerEls(f),
      ...i.ts.flatMap((t, k) => tendonEls(f, t.sides, t.end, t.end === 2 ? 'accent' : 'given', k < 2 ? 0 : 0.18 * (k - 1), `k = ${t.k}`, 2)),
      txt([jx(f, 0) + 1.1, -1.25], `r₁ = ${n(i.r1)}`, 'given', 14), txt([jx(f, 1) + 1.1, -1.25], `r₂ = ${n(i.r2)}`, 'given', 14),
      txt([6.4, 1.6], 'S = P K Pᵀ', 'given', 22), txt([6.4, 0.6], 'S₁₂ = ?', 'given', 20), txt([6.4, -0.4], 'over top: +r', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.25, start: 0, display: 'slider' }),
  truth: (i) => tsS(i, 0, 1),
  reveal: (i) => [truthText([6.4, -1.4], `S₁₂ = ${n(tsS(i, 0, 1))}`, 22)],
  hints: (i) => {
    const f = TS_F(i), longs = i.ts.filter((t) => t.end === 2), t0 = longs[0]!;
    return [
      [ring(jp(f, 1), f.r[1]! + 0.5)],
      [note([6.4, -1.4], 'crossing both only', 14)],
      [note([6.4, -2.0], `|S₁₂| ≤ ${n(cl(longs.reduce((s, t) => s + t.k * i.r1 * i.r2, 0)))}`, 15)],
      [note([6.4, -2.6], `${t0.k}·(${n(tsP(i, t0, 0))})(${n(tsP(i, t0, 1))}) + …`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - tsS(i, 0, 0)) < 0.13, hint: () => [note([0, 2.8], 'that is S₁₁, the diagonal', 14)] },
    { test: (p, i) => Math.abs(p + tsS(i, 0, 1)) < 0.13, hint: () => [note([0, 2.8], 'opposite sides give minus', 14)] },
    { test: (p, i) => Math.abs(p - cl(i.ts.reduce((s, t) => s + (t.end === 2 ? t.k * Math.abs(tsP(i, t, 0) * tsP(i, t, 1)) : 0), 0))) < 0.13 && i.ts.some((t) => t.end === 2 && t.sides[0] !== t.sides[1]), hint: () => [note([0, 2.8], 'keep each product’s sign', 14)] },
  ],
}));

P.push(defineProbe<{ modes: number[] }, number[]>({
  id: 'constraints.tendon-stiffness-example/decoupled', concept: 'constraints.tendon-stiffness-example', pattern: 'pick-picture', prompt: 'Pick every finger whose joint stiffnesses decouple.', difficulty: 3,
  generate: (r) => {
    let modes: number[] = [];
    for (let t = 0; t < 40; t++) { modes = [0, 1, 2, 3].map(() => r.pick([0, 0, 1, 2])); const z = modes.filter((m) => m === 0).length; if (z >= 1 && z <= 3) break; }
    return { modes };
  },
  scene: () => {
    const f: Fing = { o: [-6, -0.6], L: 3.4, r: [0.5, 0.4] };
    return scene2([-8.4, -3.2, 8.4, 3.4], ...fingerEls(f),
      ...tendonEls(f, [1, 1], 2, 'accent', 0.15, undefined, 2), ...tendonEls(f, [0, -1], 2, 'given', 0, undefined, 2),
      txt([jx(f, 0) + 1.2, 0.5], 'over J1', 'accent', 14), txt([jx(f, 0) + 1.6, -1.6], 'through axis', 'given', 14),
      txt([5.0, 1.4], 'decoupled: S₁₂ = 0', 'given', 20), txt([5.0, -0.4], 'S₁₂ = Σ k P₁ⱼ P₂ⱼ', 'given', 18));
  },
  widget: ({ modes }) => ({ k: 'pick', options: modes.map((m) => {
    const f: Fing = { o: [-2.8, 0], L: 2.9, r: [0.42, 0.34] };
    const longA = m >= 1 ? [1, 1] : [0, 1], longB = m >= 2 ? [-1, -1] : [0, -1];
    return card([-4.5, -1.15, 3.7, 1.15], ...fingerEls(f, 'given', false),
      ...tendonEls(f, [1, 0], 1, 'fixed', 0, undefined, 1.5), ...tendonEls(f, [-1, 0], 1, 'fixed', 0, undefined, 1.5),
      ...tendonEls(f, longA, 2, 'accent', 0.16, undefined, 2.5), ...tendonEls(f, longB, 2, 'accent', 0.16, undefined, 2.5));
  }) }),
  truth: ({ modes }) => modes.map((m, k) => (m === 0 ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([5.0, -1.4], 'none cross both', 18)],
  hints: () => [
    [box([5.0, -0.4], 5.6, 0.8)],
    [note([5.0, -1.4], 'needs both P₁ⱼ, P₂ⱼ', 14)],
    [ring([-6, -0.6], 0.9), note([-6, 1.2], 'look at J1', 14)],
    [note([5.0, -2.2], 'axis routing: P₁ⱼ = 0', 14)],
  ],
  misconceptions: [
    { test: (p, { modes }) => p.some((k) => modes[k]! > 0), hint: () => [note([0, 2.9], 'a tendon over both couples them', 14)] },
    { test: (p, { modes }) => modes.some((m, k) => m === 0 && !p.includes(k)), hint: () => [note([0, 2.9], 'through the axis: no coupling', 14)] },
  ],
}));

// ═════════════ constraints.tendon-positive-tension ═════════════
interface PtI { p: number[] }
function pulleyTendons(c: V2, R: number, ps: readonly number[], roles: Role[] = [], labels: string[] = [], removed = -1): El2[] {
  const out: El2[] = [...pulleyJoint(c, R, 3.2)];
  ps.forEach((p, k) => {
    const s = Math.sign(p), rr = R * (0.55 + 0.3 * Math.abs(p)), y = c[1] + s * rr, role = roles[k] ?? 'accent';
    out.push(poly([[c[0] - 4, y], [c[0], y]], role, k === removed ? 1.5 : 2.5, k === removed), circ(c, rr, 'fixed', false, true, 1));
    out.push(txt([c[0] - 4.4, y], labels[k] ?? `${k + 1}`, role, 14));
    if (k === removed) out.push(txt([c[0] - 2, y + 0.35 * s], '✗', 'given', 20));
  });
  return out;
}
P.push(defineProbe<PtI, [number, number]>({
  id: 'constraints.tendon-positive-tension/reachable-torques', concept: 'constraints.tendon-positive-tension', pattern: 'mark-interval', prompt: 'Mark every torque τ the tendons can make.', difficulty: 2,
  generate: (r) => ({ p: [r.sign() * r.pick([0.5, 1, 1.5]), r.sign() * r.pick([0.5, 1, 1.5])] }),
  scene: ({ p }) => scene2([-6.2, -1.8, 6.2, 5.6], { k: 'numberline', from: -5, to: 5, step: 1, role: 'fixed' }, txt([5.6, -0.6], 'τ', 'fixed', 18),
    ...pulleyTendons([-0.5, 3.2], 1.1, p), mat([3.6, 4.6], [p.map((x) => n(x))], 'given', 30), txt([3.0, 4.2], 'P =', 'given', 18),
    txt([4.4, 2.9], 'f₁, f₂ ≥ 0', 'given', 16), ...curl([-0.5, 3.2], 1.7, 100, 150, 'fixed'), txt([-2.2, 5.2], '+τ', 'fixed', 14)),
  widget: () => ({ k: 'interval', min: -5, max: 5, step: 0.5 }),
  truth: ({ p }) => (p[0]! > 0 && p[1]! > 0 ? [0, 5] : p[0]! < 0 && p[1]! < 0 ? [-5, 0] : [-5, 5]),
  reveal: ({ p }) => { const t = p[0]! > 0 && p[1]! > 0 ? [0, 5] : p[0]! < 0 && p[1]! < 0 ? [-5, 0] : [-5, 5]; return [{ k: 'interval', a: t[0]!, b: t[1]!, y: 0.5, role: 'truth' }, truthText([0, 1.1], t[0] === -5 && t[1] === 5 ? 'every τ' : 'one side only', 16)]; },
  hints: ({ p }) => [
    [box([4.4, 4.1], 3.0, 1.2)],
    [note([4.4, 2.2], 'only pull: f ≥ 0', 14)],
    [mark([p[0]!, 0], 'pull 1'), mark([p[1]!, -0.01], 'pull 2')],
    [nudge([0, 0.7], [Math.sign(p[0]!) * 2.5, 0.7], 'f₁ p₁'), nudge([0, 1.5], [Math.sign(p[1]!) * 2.5, 1.5], 'f₂ p₂')],
  ],
  misconceptions: [
    { test: ([a, b], { p }) => a < -4 && b > 4 && p[0]! * p[1]! > 0, hint: () => [note([0, -1.3], 'both turn the same way', 14)] },
    { test: ([a, b], { p }) => p[0]! * p[1]! < 0 && (Math.abs(a) < 0.3 || Math.abs(b) < 0.3), hint: () => [note([0, -1.3], 'the other tendon pulls back', 14)] },
  ],
}));

type Kept = 'pos' | 'neg' | 'all';
const KEPT_TXT: Record<Kept, string> = { pos: 'τ ≥ 0 only', neg: 'τ ≤ 0 only', all: 'all τ' };
const keptCard = (k: Kept): Scene2 => card([-3.6, -1.2, 3.6, 1.2], { k: 'numberline', from: -3, to: 3, step: 1, role: 'fixed', labels: false },
  { k: 'interval', a: k === 'neg' ? -3 : k === 'pos' ? 0 : -3, b: k === 'pos' ? 3 : k === 'neg' ? 0 : 3, y: 0, role: 'accent' }, txt([0, 0.75], KEPT_TXT[k], 'given', 22));
P.push(defineProbe<{ p: number[]; gone: number; order: Kept[] }, number>({
  id: 'constraints.tendon-positive-tension/remove-antagonist', concept: 'constraints.tendon-positive-tension', pattern: 'pick-picture', prompt: 'Cut one tendon. Which torques remain?', difficulty: 2,
  generate: (r) => { const s = r.sign(); return { p: [s * r.pick([0.5, 1, 1.5]), -s * r.pick([0.5, 1, 1.5])], gone: r.int(0, 1), order: perm(r, ['pos', 'neg', 'all'] as Kept[]) }; },
  scene: ({ p, gone }) => scene2([-6.2, -2.6, 6.2, 3.2], ...pulleyTendons([0, 0], 1.2, p, p.map((_, k): Role => (k === gone ? 'fixed' : 'accent')), ['1', '2'], gone),
    mat([3.0, 2.6], [p.map((x, k) => (k === gone ? '·' : n(x)))], 'given', 30), txt([2.4, 2.2], 'P =', 'given', 18), txt([4.2, 1.0], 'f ≥ 0', 'given', 16),
    ...curl([0, 0], 1.9, 60, 120, 'fixed'), txt([0, 2.4], '+τ', 'fixed', 14)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(keptCard) }),
  truth: ({ p, gone, order }) => at(order, p[1 - gone]! > 0 ? 'pos' : 'neg'),
  reveal: ({ p, gone }) => [...spin([0, 0], p[1 - gone]!, 'truth', 1.6), truthText([3.6, -1.6], p[1 - gone]! > 0 ? 'only τ ≥ 0' : 'only τ ≤ 0', 18)],
  hints: ({ p, gone }) => {
    const y = Math.sign(p[1 - gone]!) * 1.2 * (0.55 + 0.3 * Math.abs(p[1 - gone]!));
    return [
      [ring([-2, y], 0.5)],
      [...spin([0, 0], p[1 - gone]!, 'hint', 2.3), note([3.6, -0.4], 'one way only', 14)],
      [note([3.6, -1.0], 'f ≥ 0: no flip', 14)],
      [note([3.6, -2.2], `τ = ${n(p[1 - gone]!)}·f`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 'all', hint: () => [note([0, -2.3], 'a tendon cannot push', 14)] },
    { test: (p, { p: ps, gone, order }) => order[p] === (ps[1 - gone]! > 0 ? 'neg' : 'pos'), hint: () => [note([0, -2.3], 'which tendon is left?', 14)] },
  ],
}));

// ═════════════ constraints.tendon-force-closure ═════════════
const mixed = (ps: readonly number[]) => ps.some((x) => x > 0) && ps.some((x) => x < 0);
P.push(defineProbe<{ rows: number[][] }, number[]>({
  id: 'constraints.tendon-force-closure/pick-closure', concept: 'constraints.tendon-force-closure', pattern: 'pick-picture', prompt: 'Pick every force-closure joint.', difficulty: 2,
  generate: (r) => {
    let rows: number[][] = [];
    for (let t = 0; t < 40; t++) {
      rows = [0, 1, 2, 3].map(() => Array.from({ length: r.pick([2, 2, 3]) }, () => r.sign() * r.pick([1, 2])));
      const z = rows.filter(mixed).length; if (z >= 1 && z <= 3) break;
    }
    return { rows };
  },
  scene: () => scene2([-6, -2.6, 6, 2.6], txt([0, 1.4], 'τ = P f,  every f_i > 0', 'given', 24), txt([0, 0.2], 'force closure:', 'given', 18), txt([0, -0.6], 'every τ reachable', 'given', 18)),
  widget: ({ rows }) => ({ k: 'pick', options: rows.map((ps) => card([-5.2, -2.0, 3.4, 2.0], ...pulleyTendons([0, 0.1], 0.9, ps.map((x) => x * 0.6)), txt([-1.5, -1.6], `[${ps.map((x) => n(x)).join(', ')}]`, 'given', 26))) }),
  truth: ({ rows }) => rows.map((ps, k) => (mixed(ps) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -1.6], 'both signs present', 18)],
  hints: () => [
    [box([0, 1.4], 7.6, 0.8)],
    [note([0, -1.4], 'need ± torques', 14)],
    [note([0, -2.0], 'some f > 0: Pf = 0?', 14)],
    [note([3.6, -2.4], '[1, 2]: never cancels', 14)],
  ],
  misconceptions: [
    { test: (p, { rows }) => p.some((k) => !mixed(rows[k]!)), hint: () => [note([0, 2.3], 'same-sign tendons never cancel', 14)] },
    { test: (p, { rows }) => rows.some((ps, k) => mixed(ps) && !p.includes(k)), hint: () => [note([0, 2.3], 'one opposer is enough', 14)] },
  ],
}));

interface FcI { p1: number; p2: number; f1: number }
const fcF2 = (i: FcI) => cl((i.p1 * i.f1) / i.p2);
P.push(defineProbe<FcI, number>({
  id: 'constraints.tendon-force-closure/cancel-tension', concept: 'constraints.tendon-force-closure', pattern: 'set-value', prompt: 'Set f₂ so the torques cancel.', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const i = { p1: r.pick([0.5, 1, 1.5, 2]), p2: r.pick([0.5, 1, 1.5, 2]), f1: r.pick([1, 2, 3]) };
      const v = fcF2(i);
      if (i.p1 !== i.p2 && v <= 6 && Math.abs(v * 4 - Math.round(v * 4)) < 1e-9) return i;
    }
    return { p1: 2, p2: 1, f1: 2 };
  },
  scene: (i) => scene2([-7.4, -3.4, 5.6, 3.4], ...pulleyTendons([0, 0], 1.2, [i.p1 / 2, -i.p2 / 2], ['accent', 'accent'], ['1', '2']),
    arr([-4.5, 1.2 * (0.55 + 0.15 * i.p1)], [-4.5 - 0.5 * i.f1, 1.2 * (0.55 + 0.15 * i.p1)], 'accent', `f₁ = ${i.f1}`, 3),
    mat([2.4, 3.0], [[n(i.p1), n(-i.p2)]], 'given', 30), txt([1.8, 2.6], 'P =', 'given', 18), txt([3.6, 1.3], 'P f = 0', 'given', 18),
    txt([-6.4, -2.6], 'f₂ = ?', 'accent', 16)),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 0, display: 'slider' }),
  truth: fcF2,
  live: (i, p) => (p < 1e-9 ? [] : [arr([-4.5, -1.2 * (0.55 + 0.15 * i.p2)], [-4.5 - 0.5 * p, -1.2 * (0.55 + 0.15 * i.p2)], 'pred', `f₂ = ${n(p)}`, 3)]),
  reveal: (i) => [truthText([3.6, -1.4], `${n(i.p1)}·${i.f1} = ${n(i.p2)}·${n(fcF2(i))}`, 20)],
  hints: (i) => [
    [box([3.1, 2.6], 3.2, 0.9)],
    [note([3.6, 0.4], 'equal and opposite', 14)],
    [note([3.6, -0.3], `τ₁ = ${n(cl(i.p1 * i.f1))}`, 15)],
    [note([3.6, -2.2], `${n(i.p2)}·f₂ = ${n(cl(i.p1 * i.f1))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.f1) < 0.1, hint: () => [note([0, -3.0], 'radii differ: torques, not tensions', 14)] },
    { test: (p, i) => Math.abs(p - cl((i.p2 * i.f1) / i.p1)) < 0.1, hint: () => [note([0, -3.0], 'smaller radius needs more tension', 14)] },
  ],
}));

// ═════════════ constraints.tendon-count ═════════════
P.push(defineProbe<{ J: number }, number>({
  id: 'constraints.tendon-count/fewest-tendons', concept: 'constraints.tendon-count', pattern: 'count', prompt: 'Fewest tendons for a force-closure finger?', difficulty: 2,
  generate: (r) => ({ J: r.int(2, 5) }),
  scene: ({ J }) => { const f: Fing = { o: [-6, 0], L: 12 / (J + 0.4), r: Array(J).fill(0.4) }; return scene2([-8, -2.4, 7.4, 2.6], ...fingerEls(f), txt([0, 2.0], `${J} joints, all directions`, 'given', 18)); },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ J }) => J + 1,
  reveal: ({ J }) => [truthText([0, -2.0], `${J} + 1 = ${J + 1}`, 22)],
  hints: ({ J }) => [
    [note([0, -1.4], 'tendons only pull', 14)],
    [note([0, -2.0], 'every joint: ±', 14)],
    [note([4, 1.2], `between ${J} and ${2 * J}`, 14)],
    [note([-4, 1.2], 'one opposes all', 14)],
  ],
  misconceptions: [
    { test: (p, { J }) => p === J, hint: () => [note([0, -2.0], 'one more must pull back', 14)] },
    { test: (p, { J }) => p === 2 * J, hint: () => [note([0, -2.0], 'one shared tendon opposes all', 14)] },
  ],
}));

interface LtT { end: number; s1: number; s2: number }
const ltP = (ts: readonly LtT[]): number[][] => [ts.map((t) => t.s1), ts.map((t) => (t.end === 2 ? t.s2 : 0))];
function closure2(ts: readonly LtT[]): boolean {
  const [a, b] = ltP(ts) as [number[], number[]];
  const nn = [a[1]! * b[2]! - a[2]! * b[1]!, a[2]! * b[0]! - a[0]! * b[2]!, a[0]! * b[1]! - a[1]! * b[0]!];
  return nn.every((x) => x > 0) || nn.every((x) => x < 0);
}
function genLayout(r: Rng): LtT[] { return [0, 1, 2].map(() => { const end = r.pick([1, 2, 2]); return { end, s1: r.sign(), s2: end === 2 ? r.sign() : 0 }; }); }
P.push(defineProbe<{ lays: LtT[][] }, number[]>({
  id: 'constraints.tendon-count/n-plus-one-routing', concept: 'constraints.tendon-count', pattern: 'pick-picture', prompt: 'Pick every 3-tendon routing with force closure.', difficulty: 4,
  generate: (r) => {
    let lays: LtT[][] = [];
    for (let t = 0; t < 200; t++) {
      lays = [0, 1, 2, 3].map(() => genLayout(r));
      const z = lays.filter(closure2).length; if (z >= 1 && z <= 2) break;
    }
    return { lays };
  },
  scene: () => {
    const f: Fing = { o: [-5.6, -0.4], L: 3.6, r: [0.5, 0.5] };
    return scene2([-8, -3.0, 8, 3.2], ...fingerEls(f), ...tendonEls(f, [1, 1], 2, 'accent', 0, '1'), ...tendonEls(f, [-1, 0], 1, 'accent', 0, '2'), ...tendonEls(f, [-1, -1], 2, 'accent', 0.15, '3'),
      txt([5.0, 2.2], 'J1 row:  +  −  −', 'given', 18), txt([5.0, 1.4], 'J2 row:  +  0  −', 'given', 18), txt([5.0, 0.6], 'closure example', 'fixed', 13),
      txt([0, 2.7], 'over top: +', 'fixed', 13));
  },
  widget: ({ lays }) => ({ k: 'pick', options: lays.map((ts) => {
    const f: Fing = { o: [-2.8, 0], L: 2.9, r: [0.4, 0.4] };
    return card([-4.5, -1.2, 3.7, 1.2], ...fingerEls(f, 'given', false), ...ts.flatMap((t, k) => tendonEls(f, [t.s1, t.s2], t.end, 'accent', 0.15 * k, undefined, 2.5)));
  }) }),
  truth: ({ lays }) => lays.map((ts, k) => (closure2(ts) ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([5.0, -1.0], 'P onto, Pf = 0, f > 0', 16)],
  hints: () => [
    [box([5.0, 1.8], 4.4, 1.7)],
    [note([5.0, -1.0], 'each row: + and −', 14)],
    [note([5.0, -1.7], 'J2 needs ± too', 14)],
    [note([5.0, -2.4], 'find f > 0, Pf = 0', 14)],
  ],
  misconceptions: [
    { test: (p, { lays }) => p.some((k) => { const [a, b] = ltP(lays[k]!) as [number[], number[]]; return !mixed(a) || !mixed(b.filter((x) => x !== 0)); }), hint: () => [note([0, -2.6], 'every joint needs both signs', 14)] },
    { test: (p, { lays }) => p.some((k) => !closure2(lays[k]!)), hint: () => [note([0, -2.6], 'can positive tensions all cancel?', 14)] },
  ],
}));

// ═════════════ constraints.tendon-force-distribution ═════════════
interface FdI { r1: number; r2: number; m: number }
const fd0 = ({ r1, r2, m }: FdI): [number, number] => [cl(m * r1), cl(-m * r2)];
const fdN = ({ r1, r2 }: FdI): [number, number] => [r2, r1];
const fdC = (i: FdI) => { const f = fd0(i), N = fdN(i); return cl(Math.max(-f[0] / N[0], -f[1] / N[1])); };
const FD_S = 0.32, FD_X = [-0.6, 2.2];
function fdBars(f: readonly number[], role: Role, dx = 0, w = 0.7): El2[] {
  return f.map((v, k): El2 => ({ k: 'bar', x: FD_X[k]! + dx, h: cl(v * FD_S), w, y0: 0, role }));
}
P.push(defineProbe<FdI, number>({
  id: 'constraints.tendon-force-distribution/slide-squeeze', concept: 'constraints.tendon-force-distribution', pattern: 'set-value', prompt: 'Smallest c that keeps every tendon taut?', difficulty: 3,
  generate: (r) => ({ r1: r.pick([1, 2]), r2: r.pick([1, 2]), m: r.sign() * r.pick([0.5, 1, 1.5, 2]) }),
  scene: (i) => {
    const f = fd0(i), N = fdN(i);
    return scene2([-8.4, -2.4, 5.0, 5.2],
      ...pulleyTendons([-5.2, 2.6], 0.9, [i.r1 / 3, -i.r2 / 3], ['accent', 'accent'], ['1', '2']).map((e) => e),
      txt([-5.2, 0.6], `P = [${i.r1}, −${i.r2}]`, 'given', 16), txt([-5.2, -0.2], `P⁺τ = (${n(f[0])}, ${n(f[1])})`, 'given', 16),
      txt([-5.2, -1.0], `f_N = (${N[0]}, ${N[1]})`, 'accent', 16),
      seg([-1.6, 0], [3.4, 0], 'fixed', 1.5), ...fdBars(f, 'given', -0.25, 0.45), ...fdBars(N, 'accent', 0.25, 0.45),
      txt([FD_X[0]!, -1.8], 'f₁', 'given', 16), txt([FD_X[1]!, -1.8], 'f₂', 'given', 16), txt([1.0, 4.7], 'f = P⁺τ + c f_N', 'given', 20));
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.25, start: 0, display: 'slider' }),
  truth: fdC,
  live: (i, p) => { const f = fd0(i), N = fdN(i); return fdBars([f[0] + p * N[0], f[1] + p * N[1]], 'pred', 0, 1.1).map((e) => ({ ...e, opacity: 0.35 })); },
  reveal: (i) => { const f = fd0(i), N = fdN(i), c = fdC(i); return [...fdBars([f[0] + c * N[0], f[1] + c * N[1]], 'truth', 0, 1.1), truthText([1.0, 3.9], `c = ${n(c)}`, 20)]; },
  hints: (i) => {
    const f = fd0(i), k = f[0] < 0 ? 0 : 1, N = fdN(i);
    return [
      [ring([FD_X[k]! - 0.25, f[k]! * FD_S / 2], 0.6)],
      [nudge([FD_X[k]! - 0.9, f[k]! * FD_S], [FD_X[k]! - 0.9, 0], 'lift to 0')],
      [note([1.0, -1.4], `each c adds ${N[k]}`, 14)],
      [note([1.0, -2.0], `${n(f[k]!)} + c·${N[k]} = 0`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const f = fd0(i), k = f[0] < 0 ? 0 : 1; return fdN(i)[k] !== 1 && Math.abs(p - Math.abs(f[k]!)) < 0.13; }, hint: () => [note([1.0, 3.2], 'f_N is not (1, 1)', 14)] },
    { test: (p, i) => p > fdC(i) + 0.4, hint: () => [note([1.0, 3.2], 'taut is enough: smaller', 14)] },
  ],
}));

type FdK = 'torque' | 'tension' | 'wear' | 'motion';
const FDK_TXT: Record<FdK, string> = { torque: 'joint torque', tension: 'tendon tension', wear: 'tendon wear', motion: 'finger motion' };
const fdkCard = (k: FdK): Scene2 => card([-3, -1.4, 3, 1.6],
  ...(k === 'torque' ? spin([0, 0.4], 1, 'given', 0.7) : k === 'motion' ? [arr([-1, 0.4], [1, 0.4], 'given', undefined, 3)] : k === 'tension' ? [arr([1.2, 0.4], [-1.2, 0.4], 'given', undefined, 4)] : [seg([-1.2, 0.4], [1.2, 0.4], 'given', 4), txt([0, 0.85], '~ ~', 'given', 18)]),
  txt([0, -0.9], FDK_TXT[k], 'given', 24));
P.push(defineProbe<{ order: FdK[]; big: number }, number[]>({
  id: 'constraints.tendon-force-distribution/big-squeeze', concept: 'constraints.tendon-force-distribution', pattern: 'pick-picture', prompt: 'f_N grows far too big. What changes?', difficulty: 2,
  generate: (r) => ({ order: perm(r, ['torque', 'tension', 'wear', 'motion'] as FdK[]), big: r.pick([5, 10, 20]) }),
  scene: ({ big }) => scene2([-7, -2.6, 6, 3.2], ...pulleyTendons([-1.5, 0], 1.1, [0.8, -0.8], ['accent', 'accent'], ['1', '2']),
    arr([-5.6, 1.05], [-6.6, 1.05], 'accent', undefined, 5), arr([-5.6, -1.05], [-6.6, -1.05], 'accent', undefined, 5),
    txt([3.4, 2.2], 'f = P⁺τ + f_N', 'given', 20), txt([3.4, 1.2], `f_N × ${big}`, 'accent', 18), txt([3.4, 0.2], 'same τ', 'given', 16)),
  widget: ({ order }) => ({ k: 'pick', options: order.map(fdkCard) }),
  truth: ({ order }) => (['tension', 'wear'] as FdK[]).map((k) => order.indexOf(k)).sort((a, b) => a - b),
  reveal: () => [truthText([3.4, -1.2], 'P f_N = 0', 20), truthText([3.4, -2.0], 'tension, wear grow', 16)],
  hints: () => [
    [box([3.4, 2.2], 4.4, 0.8)],
    [note([3.4, -0.6], 'P f_N = 0', 15)],
    [note([3.4, -1.3], 'τ is unchanged', 14)],
    [note([3.4, -2.0], 'tendons feel f', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => p.some((k) => order[k] === 'torque' || order[k] === 'motion'), hint: () => [note([0, -2.3], 'f_N makes no torque', 14)] },
    { test: (p, { order }) => !p.includes(order.indexOf('wear')), hint: () => [note([0, -2.3], 'higher tension wears tendons', 14)] },
  ],
}));

// ═════════════ constraints.control-split ═════════════
const pathF = (A: number, w: number) => (x: number) => A * Math.sin(w * x);
function heldBox(c: V2, s: number, squeeze: number, role: Role = 'given'): El2[] {
  return [rect(c[0] - s, c[1] - s, c[0] + s, c[1] + s, role, true),
    seg([c[0] - s - 1.6 * s, c[1]], [c[0] - s, c[1]], role, 5), seg([c[0] + s, c[1]], [c[0] + s + 1.6 * s, c[1]], role, 5),
    ...(squeeze > 0 ? [arr([c[0] - s - 1.4 * s - 0.3 * squeeze, c[1] + 0.5 * s], [c[0] - s - 0.1, c[1] + 0.5 * s], 'accent', undefined, 2 + squeeze),
      arr([c[0] + s + 1.4 * s + 0.3 * squeeze, c[1] + 0.5 * s], [c[0] + s + 0.1, c[1] + 0.5 * s], 'accent', undefined, 2 + squeeze)] : [])];
}
/** A box held by two fingers, with each contact's friction cone (half-angle al°, dashed) and the contact force
 *  on the box tilted ph° up from the inward normal (it carries half the weight). |ph| > al means it slips. */
function gripEls(c: V2, s: number, ph: number, al: number, mag: number, role: Role = 'given', fRole: Role = 'accent'): El2[] {
  const L = clamp(0.4 * mag, 1.3, 2.3), out: El2[] = [rect(c[0] - s, c[1] - s, c[0] + s, c[1] + s, role, true)];
  for (const sg of [-1, 1]) {
    const k: V2 = [c[0] + sg * s, c[1]], nrm: V2 = [sg, 0], d: V2 = [-sg * Math.cos(ph * D), Math.sin(ph * D)];
    out.push(seg(k, addP(k, [sg * 2.0, 0]), role, 5),
      seg(k, clP(addP(k, mulP(rotP(nrm, al), 2.2))), 'given', 1.5, true), seg(k, clP(addP(k, mulP(rotP(nrm, -al), 2.2))), 'given', 1.5, true),
      arr(clP(subP(k, mulP(d, L))), k, fRole, undefined, 3));
  }
  return out;
}
type SqCase = 'up' | 'down' | 'push' | 'slip';
type PathK = 'same' | 'shift' | 'slip';
const PATH_TXT: Record<PathK, string> = { same: 'same path', shift: 'path shifts', slip: 'grip slips' };
const SP_X = 0.5, SP_S = 0.75;
const spK = (k: SqCase): PathK => (k === 'push' ? 'shift' : k === 'slip' ? 'slip' : 'same');
/** The object's path after the change at x = x0 (world x), for each outcome. */
const spPath = (A: number, w: number, k: PathK, dir: number, x0: number) => (x: number) => {
  const f = pathF(A, w), q = Math.max(0, x - x0);
  return k === 'shift' ? f(x) + dir * 0.9 * Math.min(1, q / 2) ** 2 * (3 - 2 * Math.min(1, q / 2)) : k === 'slip' ? (x <= x0 ? f(x) : f(x0) - 0.5 * q * q) : f(x);
};
const spPts = (g: (x: number) => number, a: number, b: number, lo = -9): V2[] => Array.from({ length: Math.round((b - a) / 0.2) + 1 }, (_, j): V2 => clP([a + j * 0.2, g(a + j * 0.2)])).filter((p) => p[1] >= lo);
function pathCard(k: PathK, A: number, w: number, dir: number): Scene2 {
  const g = spPath(A, w, k, dir, 0);
  return card([-3.4, -2.6, 3.4, 2.4], poly(spPts(pathF(A, w), -3, 3), 'fixed', 2, true), poly(spPts(g, -3, 3, -2.0), 'accent', 3),
    pt([0, pathF(A, w)(0)], 'given', undefined, 6), txt([0, -2.2], PATH_TXT[k], 'given', 24));
}
interface SpI { A: number; w: number; k: SqCase; mu: number; N: number; dir: number; order: PathK[] }
const spAl = (i: SpI) => Math.atan(i.mu) / D;
const spPh = (i: SpI) => Math.atan(1 / i.N) / D;
P.push(defineProbe<SpI, number>({
  id: 'constraints.control-split/squeeze-path', concept: 'constraints.control-split', pattern: 'pick-picture', prompt: 'A force changes mid-path. What happens next?', difficulty: 2,
  generate: (r) => {
    const k = r.pick(['up', 'down', 'up', 'down', 'push', 'push', 'push', 'slip', 'slip', 'slip'] as SqCase[]), mu = r.pick([0.5, 0.8]), al = Math.atan(mu) / D;
    // before: squeeze 5 (well inside every cone); 'down' stays ≥ 12° inside the edge, 'slip' leaves it by ≥ 15°
    const N = k === 'up' ? r.pick([10, 15]) : k === 'down' ? Number((1 / Math.tan((al - r.pick([12, 14])) * D)).toFixed(2)) : k === 'slip' ? Number((1 / Math.tan((al + r.pick([15, 20])) * D)).toFixed(2)) : 5;
    return { A: r.pick([0.6, 0.9, 1.2]), w: r.pick([0.7, 1, 1.3]), k, mu, N, dir: r.sign(), order: perm(r, ['same', 'shift', 'slip'] as PathK[]) };
  },
  scene: (i) => {
    const f = pathF(i.A, i.w), c: V2 = [SP_X, f(SP_X)];
    return scene2([-7.4, -3.6, 7.4, 3.6],
      poly(spPts(f, -6, 6), 'fixed', 2, true), txt([-5.6, -2.3], 'desired path', 'fixed', 13),
      rect(-4.6, f(-4) - 0.45, -3.4, f(-4) + 0.45, 'fixed', true), txt([-4, f(-4) + 0.85], 'before', 'fixed', 13),
      ...gripEls(c, SP_S, spPh(i), spAl(i), Math.hypot(i.N, 1)),
      ...(i.k === 'push' ? [arr([SP_X, c[1] + i.dir * (SP_S + 0.15)], [SP_X, c[1] + i.dir * (SP_S + 1.4)], 'accent', 'extra net F', 3)]
        : [txt([SP_X, c[1] + SP_S + 0.55], i.k === 'up' ? 'squeeze up' : 'squeeze down', 'accent', 16)]),
      txt([5.6, -2.9], 'cones: dashed', 'fixed', 13));
  },
  widget: ({ order, A, w, dir }) => ({ k: 'choice', options: order.map((k) => pathCard(k, A, w, dir)) }),
  truth: ({ order, k }) => at(order, spK(k)),
  reveal: (i) => {
    const f = pathF(i.A, i.w), c: V2 = [SP_X, f(SP_X)], kk = spK(i.k);
    return [poly(spPts(spPath(i.A, i.w, kk, i.dir, SP_X), kk === 'same' ? -6 : SP_X, 6, -3.4), 'truth', 3),
      ...(kk === 'slip' ? gripEls(c, SP_S, spPh(i), spAl(i), Math.hypot(i.N, 1), 'given', 'truth').filter((e) => e.role === 'truth') : []),
      truthText([4.2, 2.9], kk === 'same' ? 'ΣF unchanged' : kk === 'shift' ? 'ΣF changed' : 'left the cone', 18)];
  },
  hints: (i) => {
    const f = pathF(i.A, i.w), c: V2 = [SP_X, f(SP_X)], kk = spK(i.k);
    return [
      [i.k === 'push' ? ring([SP_X, c[1] + i.dir * (SP_S + 0.9)], 0.75) : box([SP_X, c[1] + SP_S + 0.55], 2.8, 0.6)],
      [note([4.2, 2.9], 'internal or net?', 14)],
      [ring([SP_X - SP_S - 0.9, c[1]], 1.1), ring([SP_X + SP_S + 0.9, c[1]], 1.1), note([4.2, 2.3], 'arrows in cones?', 14)],
      [note([4.2, 1.7], kk === 'same' ? 'inside: ΣF same' : kk === 'shift' ? 'new ΣF: new ẍ' : 'outside: no grip', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { order, k }) => spK(k) === 'same' && order[p] === 'shift', hint: () => [note([0, -3.2], 'squeeze forces cancel out', 14)] },
    { test: (p, { order, k }) => spK(k) === 'same' && order[p] === 'slip', hint: () => [note([0, -3.2], 'still inside the cones', 14)] },
    { test: (p, { order, k }) => spK(k) === 'slip' && order[p] !== 'slip', hint: () => [note([0, -3.2], 'the force left its cone', 14)] },
    { test: (p, { order, k }) => spK(k) === 'shift' && order[p] !== 'shift', hint: () => [note([0, -3.2], 'net force moves it', 14)] },
  ],
}));

type GoalK = 'track' | 'squeeze' | 'slow';
const GOAL_TXT: Record<GoalK, string> = { track: 'track the path', squeeze: 'raise the squeeze', slow: 'move slowly' };
function goalCard(k: GoalK): Scene2 {
  const els: El2[] = k === 'track' ? [poly(Array.from({ length: 17 }, (_, j): V2 => clP([-2.4 + j * 0.3, 0.5 * Math.sin(j * 0.5) + 0.3])), 'accent', 3), rect(-0.3, 0.0, 0.3, 0.6, 'given', true)]
    : k === 'squeeze' ? heldBox([0, 0.3], 0.45, 3) : [rect(-0.3, 0.0, 0.3, 0.6, 'given', true), arr([0.5, 0.3], [1.0, 0.3], 'accent', undefined, 2), txt([1.6, 0.3], 'slow', 'accent', 14)];
  return card([-3, -1.6, 3, 1.6], ...els, txt([0, -1.15], GOAL_TXT[k], 'given', 22));
}
// Two failures, two jobs: a contact force near its cone edge (internal-force job: squeeze more) or the box
// lagging its desired point with the forces well inside the cones (tracking job).
interface NsI { mu: number; lag: boolean; fr: number; order: GoalK[] }
const NS_S = 0.9, NS_D = 2.3;
P.push(defineProbe<NsI, number>({
  id: 'constraints.control-split/no-slip-goal', concept: 'constraints.control-split', pattern: 'pick-picture', prompt: 'Which job fixes the problem shown?', difficulty: 1,
  generate: (r) => ({ mu: r.pick([0.4, 0.6, 0.8]), lag: r() < 0.5, fr: r.pick([0.25, 0.35]), order: perm(r, ['track', 'squeeze', 'slow'] as GoalK[]) }),
  scene: ({ mu, lag, fr }) => {
    const al = Math.atan(mu) / D, ph = lag ? al * fr : al * 0.92;
    return scene2([-6.4, -3.4, 6.4, 3.8], seg([0, -2.9], [0, 3.5], 'fixed', 1.5, true),
      ...gripEls([0, 0], NS_S, ph, al, 4),
      rect(-NS_S, (lag ? NS_D : 0) - NS_S, NS_S, (lag ? NS_D : 0) + NS_S, 'accent', false, 2), txt([NS_S + 0.6, lag ? NS_D + 0.6 : 1.3], 'x_d', 'accent', 16),
      arr([0, -NS_S - 0.1], [0, -NS_S - 1.2], 'given', 'mg', 2.5), txt([-4.6, 2.9], 'friction cones', 'fixed', 14), txt([4.8, -2.9], 'lifting up', 'fixed', 13));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(goalCard) }),
  truth: ({ order, lag }) => at(order, lag ? 'track' : 'squeeze'),
  reveal: ({ mu, lag }) => {
    const al = Math.atan(mu) / D;
    return lag ? [rect(-NS_S, NS_D - NS_S, NS_S, NS_D + NS_S, 'truth', false, 3), arr([1.6, 0], [1.6, NS_D], 'truth', undefined, 3), truthText([3.9, 1.0], 'tracking job', 18)]
      : [...gripEls([0, 0], NS_S, al * 0.35, al, 6, 'given', 'truth').filter((e) => e.role === 'truth'), truthText([3.9, 1.0], 'internal-force job', 18)];
  },
  hints: ({ lag }) => [
    [ring([-NS_S - 0.9, 0], 1.1), ring([NS_S + 0.9, 0], 1.1), ring([NS_S + 0.6, lag ? NS_D + 0.6 : 1.3], 0.45)],
    [note([3.9, 2.9], 'what goes wrong?', 14)],
    [note([3.9, 2.3], lag ? 'arrows: deep inside' : 'arrows: at edge', 14)],
    [note([3.9, 1.7], lag ? 'x behind x_d' : 'more normal force', 14)],
  ],
  misconceptions: [
    { test: (p, { order, lag }) => !lag && order[p] === 'track', hint: () => [note([0, -3.05], 'tracking moves, not grips', 14)] },
    { test: (p, { order, lag }) => lag && order[p] === 'squeeze', hint: () => [note([0, -3.05], 'the grip is safe here', 14)] },
    { test: (p, { order, lag }) => order[p] === 'slow', hint: ({ lag }) => [note([0, -3.05], lag ? 'slower lags even more' : 'even at rest it slips', 14)] },
  ],
}));

// ═════════════ constraints.constrained-computed-torque ═════════════
// The scene shows the grasped box off its desired path and the object-space control law (not the error ODE): the
// learner has to see that F cancels the object's own M, C, N, leaving ë + K_v ė + K_p e = 0.
interface CcI { kp: number; kv: number; s: number }
const CC_GAINS: [number, number][] = [[4, 4], [9, 6], [16, 8], [4, 1.6], [9, 2.4], [16, 4.8]];
const ccP = (sg: number) => mkPlot(0, 4, sg > 0 ? -0.06 : -0.12, sg > 0 ? 0.12 : 0.06, 6, 10);
const ccE = memo(({ kp, kv, s: sg }: CcI) => sim((_t, [e, v]) => [v!, -kv * v! - kp * e!], [0.1 * sg, 0], 4));
const ccZ = ({ kp, kv }: CcI) => kv / (2 * Math.sqrt(kp));
const ccTrue = (i: CcI) => skT(ccP(i.s), (t) => ccE(i)(t)[0]!);
/** The lowest point of a sketch, measured toward the far side of 0 (overshoot), in error units. */
const ccDip = (i: CcI, p: readonly number[]) => Math.min(...p.map((_, k) => skV(ccP(i.s), p, k) * i.s));
/** Right-hand picture: box on its dashed path (x_d), drawn off it by the (exaggerated) start error. */
/** Where a targeted note goes: on the far side of the time axis from the start, right half of the plot. */
const ccMis = (i: CcI): V2 => ccP(i.s).P(3, i.s > 0 ? -0.045 : 0.045);
const CC_C = (i: CcI): V2 => [14.6, ccP(i.s).Y(ccP(i.s).hi) - (i.s > 0 ? 2.0 : 1.0)];
P.push(defineProbe<CcI, number[]>({
  id: 'constraints.constrained-computed-torque/sketch-error', concept: 'constraints.constrained-computed-torque', pattern: 'sketch-curve', prompt: 'Box starts off its path. Sketch the error.', difficulty: 3,
  generate: (r) => { const [kp, kv] = r.pick(CC_GAINS); return { kp, kv, s: r.sign() }; },
  scene: (i) => {
    const P0 = ccP(i.s), c = CC_C(i), b: V2 = [c[0], c[1] + i.s * 0.7], top = P0.Y(P0.hi);
    return scene2([-1.8, P0.Y(P0.lo) - 1.0, 18.0, top + 0.9], ...axesP(P0, 't', 'e', i.s > 0 ? [-0.05, 0.05, 0.1] : [-0.1, -0.05, 0.05], [1, 2, 3, 4]),
      pt(P0.P(0, 0.1 * i.s), 'accent', 'e(0)', 8), txt(addP(P0.P(0, 0.1 * i.s), [1.7, 0.45 * i.s]), 'ė(0) = 0', 'accent', 14),
      seg([11.9, c[1]], [17.6, c[1]], 'fixed', 2, true), txt([12.5, c[1] - 0.4 * i.s], 'x_d', 'fixed', 15),
      ...twoFingerBlock(b, 0.45), arr([c[0] + 1.25, c[1]], [c[0] + 1.25, b[1]], 'accent', `e = ${n(0.1 * i.s)}`, 2.5),
      txt([14.6, top - 3.75], 'F = M(ẍ_d − K_v ė − K_p e)', 'given', 15), txt([15.3, top - 4.3], '+ C ẋ + N', 'given', 15),
      txt([14.6, top - 5.0], `K_p = ${n(i.kp)},  K_v = ${n(i.kv)}`, 'accent', 16));
  },
  widget: (i) => skW(ccP(i.s)),
  truth: ccTrue,
  // shape, not just closeness: light damping must dip past 0, critical damping must not
  judge: (p, i) => {
    const P0 = ccP(i.s), base = judgeSketchRms(p, ccTrue(i), 0.12 * (P0.Y(P0.hi) - P0.Y(P0.lo))), z = ccZ(i), dip = ccDip(i, p);
    const trueDip = ccDip(i, ccTrue(i));
    const ok = base.ok && (z >= 0.7 || dip < 0.4 * trueDip) && (z < 0.95 || dip > -0.01);
    return { ok, err: base.err };
  },
  reveal: (i) => {
    const P0 = ccP(i.s), c = CC_C(i), top = P0.Y(P0.hi);
    return [...curveP(P0, (t) => ccE(i)(t)[0]!, 0, 4, 'truth', 3), rect(c[0] - 0.42, c[1] - 0.27, c[0] + 0.42, c[1] + 0.27, 'truth', false, 2.5),
      truthText([14.6, top - 0.2], `ë + ${n(i.kv)}ė + ${n(i.kp)}e = 0`, 17)];
  },
  hints: (i) => {
    const P0 = ccP(i.s), z = ccZ(i), top = P0.Y(P0.hi), e0 = 0.1 * i.s;
    return [
      [ring(P0.P(0, e0), 0.45), box([14.9, top - 4.05], 6.0, 1.3)],
      [nudge(P0.P(0.3, e0), P0.P(0.9, e0 * 0.2), 'toward 0')],
      [note([14.6, top - 5.75], `ë + ${n(i.kv)}ė + ${n(i.kp)}e = 0`, 15), note([14.6, top - 6.4], z < 0.95 ? `ζ = ${n(z)}: overshoot` : 'ζ = 1: no overshoot', 14)],
      z < 0.95 ? [...[1, -1].flatMap((sg) => curveP(P0, (t) => sg * (0.1 / Math.sqrt(1 - z * z)) * Math.exp((-i.kv * t) / 2), 0, 4, 'hint', 2, true)), note(P0.P(2.6, -0.045 * i.s), 'envelope', 14)]
        : [mark(P0.P(1, ccE(i)(1)[0]!), 't = 1'), mark(P0.P(2, ccE(i)(2)[0]!), 't = 2')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(skV(ccP(i.s), p, 30)) > 0.05, hint: (i) => [note(ccMis(i), 'the error dies out', 14)] },
    { test: (p, i) => skV(ccP(i.s), p, 0) * i.s < 0.02, hint: (i) => [note(ccMis(i), 'start at e(0)', 14)] },
    { test: (p, i) => ccZ(i) < 0.7 && ccDip(i, p) >= 0.4 * ccDip(i, ccTrue(i)), hint: (i) => [note(ccMis(i), 'low damping overshoots zero', 14)] },
    { test: (p, i) => ccZ(i) >= 0.95 && ccDip(i, p) <= -0.01, hint: (i) => [note(ccMis(i), 'critical damping: no overshoot', 14)] },
  ],
}));

type PropK = 'pd' | 'skew' | 'diag' | 'czero';
const PROP_TXT: Record<PropK, string> = { pd: 'M > 0', skew: 'Ṁ − 2C skew', diag: 'M diagonal', czero: 'C = 0' };
P.push(defineProbe<{ order: PropK[] }, number[]>({
  id: 'constraints.constrained-computed-torque/proof-needs', concept: 'constraints.constrained-computed-torque', pattern: 'pick-picture', prompt: 'Pick every property the convergence proof needs.', difficulty: 3,
  generate: (r) => ({ order: perm(r, ['pd', 'skew', 'diag', 'czero'] as PropK[]) }),
  scene: () => scene2([-6, -2.6, 6, 2.6], txt([0, 1.6], 'F = M(ẍ_d − K_v ė − K_p e) + Cẋ + N', 'given', 20),
    txt([0, 0.4], 'object: M̃, C̃, Ñ', 'given', 18), txt([0, -0.7], 'arm proof works?', 'fixed', 15)),
  widget: ({ order }) => ({ k: 'pick', options: order.map((k) => textCard(PROP_TXT[k], 26)) }),
  truth: ({ order }) => (['pd', 'skew'] as PropK[]).map((k) => order.indexOf(k)).sort((a, b) => a - b),
  reveal: () => [truthText([0, -1.8], 'M > 0, Ṁ − 2C skew', 20)],
  hints: () => [
    [box([0, 0.4], 5.0, 0.8)],
    [note([0, -1.4], 'V = ½ėᵀMė + …', 15)],
    [note([0, -2.0], 'V > 0 needs M > 0', 14)],
    [note([0, 2.3], 'V̇: ėᵀ(Ṁ − 2C)ė = 0', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => p.some((k) => order[k] === 'diag' || order[k] === 'czero'), hint: () => [note([0, 2.3], 'M̃, C̃ are full, coupled', 14)] },
    { test: (p, { order }) => !p.includes(order.indexOf('skew')), hint: () => [note([0, 2.3], 'V̇ needs the skew property', 14)] },
  ],
}));

// With holonomic constraints the θ in M(θ, x) can be removed, but only by solving h(θ, x) = 0 for θ: a nonlinear
// inverse with more than one answer. Two-link finger, tip on the contact x: where can the elbow be?
interface TxI { X: V2 }
const TX_B: V2 = [-2.6, -2.2], TX_L1 = 2.2, TX_L2 = 1.8;
const txElbows = ({ X }: TxI): [V2, V2] => {
  const d = subP(X, TX_B), q1 = twoLinkIK(TX_L1, TX_L2, d[0], d[1], true)!, q2 = twoLinkIK(TX_L1, TX_L2, d[0], d[1], false)!;
  return [clP(addP(TX_B, mulP([Math.cos(q1[0]), Math.sin(q1[0])], TX_L1))), clP(addP(TX_B, mulP([Math.cos(q2[0]), Math.sin(q2[0])], TX_L1)))];
};
P.push(defineProbe<TxI, V2>({
  id: 'constraints.constrained-computed-torque/theta-from-x', concept: 'constraints.constrained-computed-torque', pattern: 'place-point', prompt: 'The tip touches x. Where is the elbow?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 200; t++) {
      const X: V2 = [r.int(-3, 6) * 0.2, r.int(-3, 6) * 0.2], d = lenP(subP(X, TX_B));
      if (d < 1.6 || d > 3.6) continue;
      const [a, b] = txElbows({ X });
      if (lenP(subP(a, b)) > 1.0 && lenP(subP(b, addP(a, [1.5, -1.5]))) > 0.6 && Math.min(a[1], b[1]) > -3.0 && Math.max(a[1], b[1]) < 3.1) return { X };
    }
    return { X: [0.6, 0.4] };
  },
  scene: ({ X }) => scene2([-6.6, -3.4, 6.6, 3.1], ...wall([TX_B[0] - 0.6, TX_B[1]], [TX_B[0] + 0.6, TX_B[1]], [0, -1]), pt(TX_B, 'given', undefined, 7),
    rect(X[0], X[1] - 0.55, X[0] + 1.5, X[1] + 0.55, 'given', true), pt(X, 'accent', 'x', 8),
    txt([-5.2, 2.6], `L₁ = ${TX_L1}`, 'given', 15), txt([-5.2, 2.05], `L₂ = ${TX_L2}`, 'given', 15),
    txt([5.0, 2.6], 'M(θ, x)', 'given', 16), txt([5.0, 2.05], 'h(θ, x) = 0', 'given', 15)),
  widget: () => ({ k: 'point', start: [3.4, -2.6], snap: 0.1 }),
  truth: (i) => txElbows(i)[0],
  judge: (p, i) => { const e = Math.min(...txElbows(i).map((q) => lenP(subP(p, q)))); return { ok: e <= 0.25, err: e }; },
  live: ({ X }, p) => [poly([TX_B, p, X], 'pred', 4)],
  reveal: (i) => { const [a, b] = txElbows(i); return [armE([TX_B, a, i.X], 'truth', { width: 5 }), armE([TX_B, b, i.X], 'truth', { width: 5, opacity: 0.6 }), truthPoint(a), truthPoint(b), truthText([4.6, -2.6], 'two θ, one x', 18)]; },
  hints: ({ X }) => [
    [ring(TX_B, 0.4), ring(X, 0.4)],
    [{ k: 'circle', c: TX_B, r: TX_L1, role: 'hint', dash: true }, note([-5.2, 1.5], 'L₁ from base', 13)],
    [{ k: 'circle', c: X, r: TX_L2, role: 'hint', dash: true }, note([5.0, 1.5], 'L₂ from tip', 13)],
    [note([5.0, 0.95], 'where both cross', 13)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(lenP(subP(p, TX_B)) - TX_L1) > 0.3, hint: () => [note([-4.6, -3.0], 'link 1 has length L₁', 14)] },
    { test: (p, i) => Math.abs(lenP(subP(p, i.X)) - TX_L2) > 0.3, hint: () => [note([-4.6, -3.0], 'link 2 must reach x', 14)] },
  ],
}));

// ═════════════ constraints.torque-from-object-force ═════════════
interface TfI { F: number; c: number }
const tfT = ({ F, c }: TfI): V2 => [cl(F / 2 + c), cl(-F / 2 + c)];
const TF_O: V2 = [0, 0];
function sliderFingers(c: V2, s: number, F: number, sq: number): El2[] {
  return [...pinchEls(s, null).map((e) => (e.k === 'polyline' || e.k === 'segment' || e.k === 'point' ? shiftEl(e, c) : shiftEl(e, c))),
    ...(F !== 0 ? [arr(addP(c, [0, 1.3 * s]), addP(c, [Math.sign(F) * (0.4 + 0.25 * Math.abs(F)) * s, 1.3 * s]), 'accent', `F = ${n(F)}`, 3)] : []),
    txt(addP(c, [-3 * s, -1.0 * s]), 'f₁ →', 'given', 15), txt(addP(c, [3 * s, -1.0 * s]), '← f₂', 'given', 15),
    ...(sq ? [txt(addP(c, [0, -1.7 * s]), `squeeze c = ${sq}`, 'accent', 16)] : [])];
}
function shiftEl(e: El2, d: V2): El2 {
  const sh = (p: V2): V2 => clP(addP(p, d));
  switch (e.k) {
    case 'polyline': return { ...e, pts: e.pts.map(sh) };
    case 'segment': return { ...e, a: sh(e.a), b: sh(e.b) };
    case 'point': return { ...e, at: sh(e.at) };
    case 'arrow': return { ...e, from: sh(e.from), to: sh(e.to) };
    case 'text': return { ...e, at: sh(e.at) };
    case 'circle': case 'arc': return { ...e, c: sh(e.c) };
    default: return e;
  }
}
P.push(defineProbe<TfI, V2>({
  id: 'constraints.torque-from-object-force/split-and-squeeze', concept: 'constraints.torque-from-object-force', pattern: 'place-point', prompt: 'Place the finger forces (f₁, f₂).', difficulty: 3,
  generate: (r) => ({ F: r.pick([-4, -2, 2, 4]), c: r.pick([0, 1, 2, 3, 2]) }),
  scene: (i) => scene2([-15, -3.8, 7.2, 6.8], ...sliderFingers([-9.4, 2.2], 0.85, i.F, i.c),
    txt([-9.4, 5.6], 'slide fingers: J = I', 'fixed', 14), txt([-9.4, -1.6], 'G = [1, −1]', 'given', 18), txt([-9.4, -2.6], 'f = G⁺F + c(1, 1)', 'given', 18),
    ...panel(-3, -3, 6, 6, TF_O, 1, 'f_1', 'f_2', 2)),
  widget: () => ({ k: 'point', start: [-2, 5], snap: 0.5 }),
  truth: tfT,
  reveal: (i) => { const t = tfT(i); return [truthPoint(t, `(${n(t[0])}, ${n(t[1])})`), seg([i.F / 2, -i.F / 2], t, 'truth', 2, true)]; },
  hints: (i) => {
    const g: V2 = [i.F / 2, -i.F / 2];
    return [
      [ring([-9.4 + Math.sign(i.F) * 0.7, 2.2 + 1.1], 0.7)],
      [nudge([0, 0], [Math.sign(i.F) * 0.8, -Math.sign(i.F) * 0.8], 'G⁺F splits')],
      [note([-9.4, -3.4], `G⁺F = (F/2, −F/2)`, 15)],
      [mark(g, 'G⁺F'), ...(i.c ? [nudge(g, addP(g, [0.6, 0.6]), 'then + c(1, 1)')] : [])],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.c > 0 && Math.abs(p[0] - i.F / 2) < 0.1 && Math.abs(p[1] + i.F / 2) < 0.1, hint: () => [note([1.5, -3.5], 'add the squeeze to both', 14)] },
    { test: (p, i) => Math.abs(p[0] - (i.F + i.c)) < 0.1 && Math.abs(p[1] - i.c) < 0.1, hint: () => [note([1.5, -3.5], 'both fingers share F', 14)] },
    { test: (p, i) => Math.abs(p[0] - tfT(i)[1]) < 0.1 && Math.abs(p[1] - tfT(i)[0]) < 0.1 && i.F !== 0, hint: () => [note([1.5, -3.5], 'f₁ pushes toward +x', 14)] },
  ],
}));

type PartK = 'force' | 'squeeze' | 'both';
const PART_TXT: Record<PartK, string> = { force: 'JᵀG⁺F part', squeeze: 'Jᵀf_N part', both: 'both parts' };
P.push(defineProbe<{ what: 'squeeze' | 'force'; order: PartK[] }, number>({
  id: 'constraints.torque-from-object-force/which-part', concept: 'constraints.torque-from-object-force', pattern: 'pick-picture', prompt: 'Which part of τ changes?', difficulty: 2,
  promptFor: ({ what }) => (what === 'squeeze' ? 'Squeeze doubles. Which part of τ changes?' : 'Object force doubles. Which part of τ changes?'),
  generate: (r) => ({ what: r() < 0.6 ? 'squeeze' : 'force', order: perm(r, ['force', 'squeeze', 'both'] as PartK[]) }),
  scene: ({ what }) => scene2([-6.4, -2.8, 6.4, 3.0], txt([0, 1.6], 'τ = JᵀG⁺F + Jᵀf_N', 'given', 30),
    txt([0, 0.2], what === 'squeeze' ? 'f_N → 2 f_N' : 'F → 2F', 'accent', 22), ...sliderFingers([0, -1.7], 0.45, 0, 0).map((e) => ({ ...e, opacity: 0.5 }))),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(PART_TXT[k], 26)) }),
  truth: ({ what, order }) => at(order, what === 'squeeze' ? 'squeeze' : 'force'),
  reveal: ({ what }) => [truthText(what === 'squeeze' ? [2.6, 2.4] : [-1.6, 2.4], 'only this', 18)],
  hints: ({ what }) => [
    [box([0, 1.6], 8.4, 1.0)],
    [note([0, -0.6], what === 'squeeze' ? 'where is f_N?' : 'where is F?', 14)],
    [box(what === 'squeeze' ? [2.6, 1.6] : [-1.4, 1.6], what === 'squeeze' ? 3.0 : 3.6, 0.8)],
    [note([0, 2.6], 'other term: unchanged', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'both', hint: () => [note([0, -2.5], 'each term: own input', 14)] },
    { test: (p, { what, order }) => order[p] === (what === 'squeeze' ? 'force' : 'squeeze'), hint: () => [note([0, -2.5], 'find the doubled symbol', 14)] },
  ],
}));

// ═════════════ constraints.internal-force-choice ═════════════
// The fingers must carry the weight mg plus the extra ma needed to accelerate the box up: each lifts (mg + ma)/2 by
// friction, so μN ≥ (mg + ma)/2. Lifting faster (larger ma) needs a harder squeeze; ma = 0 is a steady lift.
interface IfI { mg: number; ma: number; mu: number }
const ifW = (i: IfI) => i.mg + i.ma;
const ifN = (i: IfI) => cl(ifW(i) / (2 * i.mu));
const IF_S = 0.3, IF_H = 2.2;
function coneEls(c: V2, inward: V2, mu: number, len = 3.0, role: Role = 'fixed'): El2[] {
  const a = Math.atan(mu) / D;
  return [seg(c, clP(addP(c, mulP(rotP(inward, a), len))), role, 1.6, true), seg(c, clP(addP(c, mulP(rotP(inward, -a), len))), role, 1.6, true)];
}
const ifForces = (i: IfI, N: number, role: Role, label = false): El2[] => [-1, 1].map((s): El2 => {
  const c: V2 = [s * IF_H, 0], v: V2 = [-s * N * IF_S, (ifW(i) / 2) * IF_S];
  return arr(c, clP(addP(c, v)), role, label && s < 0 ? `N = ${n(N)}` : undefined, 3);
});
P.push(defineProbe<IfI, number>({
  id: 'constraints.internal-force-choice/slide-squeeze', concept: 'constraints.internal-force-choice', pattern: 'set-value', prompt: 'Lifted faster. Smallest squeeze N that holds?', difficulty: 3,
  promptFor: (i) => (i.ma > 0 ? 'Lifted faster. Smallest squeeze N that holds?' : 'Lifted steadily. Smallest squeeze N that holds?'),
  generate: (r) => ({ mg: r.pick([2, 4]), ma: r.pick([0, 1, 2, 1, 2, 2]), mu: r.pick([0.5, 1]) }),
  scene: (i) => scene2([-7.0, -4.0, 7.0, 4.2], rect(-IF_H, -1.5, IF_H, 1.5, 'given', true), seg([-6.0, 0], [-IF_H, 0], 'given', 6), seg([IF_H, 0], [6.0, 0], 'given', 6),
    ...coneEls([-IF_H, 0], [1, 0], i.mu, 2.1), ...coneEls([IF_H, 0], [-1, 0], i.mu, 2.1),
    arr([0, -1.6], [0, -1.6 - 0.3 * i.mg], 'given', undefined, 3), txt([1.0, -1.6 - 0.15 * i.mg], `mg = ${i.mg}`, 'given', 15),
    ...(i.ma > 0 ? [arr([0, -1.6 - 0.3 * i.mg], [0, -1.6 - 0.3 * ifW(i)], 'accent', undefined, 3), txt([1.0, -1.6 - 0.3 * i.mg - 0.15 * i.ma - 0.1], `ma = ${i.ma}`, 'accent', 15)] : []),
    i.ma > 0 ? arr([-3.4, 2.4], [-3.4, 3.4], 'accent', 'speeding up', 2) : txt([-3.4, 2.9], 'steady lift', 'accent', 15),
    txt([4.4, 3.2], `μ = ${n(i.mu)}`, 'given', 18), txt([4.4, -2.6], 'forces on box', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.25, start: 0, display: 'slider' }),
  truth: ifN,
  live: (i, p) => ifForces(i, p, 'pred', true),
  reveal: (i) => [...ifForces(i, ifN(i), 'truth'), truthText([4.4, 2.4], `N = ${n(ifN(i))}`, 20)],
  hints: (i) => [
    [ring([-IF_H, 0], 0.5), ring([IF_H, 0], 0.5)],
    [note([-4.4, -1.6], i.ma > 0 ? `each lifts (${i.mg}+${i.ma})/2` : `each lifts ${i.mg}/2`, 14), nudge([-IF_H - 0.4, 0], [-IF_H - 0.4, (ifW(i) / 2) * IF_S])],
    [note([4.4, 1.6], `μN ≥ ${n(ifW(i) / 2)}`, 15)],
    [seg([-IF_H, (ifW(i) / 2) * IF_S], [-IF_H + (ifW(i) / 2 / i.mu) * IF_S, (ifW(i) / 2) * IF_S], 'hint', 2, true), mark([-IF_H + (ifW(i) / 2 / i.mu) * IF_S, (ifW(i) / 2) * IF_S], 'cone edge')],
  ],
  misconceptions: [
    { test: (p, i) => i.ma > 0 && Math.abs(p - cl(i.mg / (2 * i.mu))) < 0.13, hint: () => [note([-4.4, -3.3], 'motion adds load', 14)] },
    { test: (p, i) => i.mu !== 1 && Math.abs(p - ifW(i) / 2) < 0.13, hint: () => [note([-4.4, -3.3], 'friction is only μ times N', 14)] },
    { test: (p, i) => Math.abs(p - ifW(i) / i.mu) < 0.13, hint: () => [note([-4.4, -3.3], 'two fingers share the load', 14)] },
    { test: (p, i) => p > ifN(i) + 1, hint: () => [note([-4.4, -3.3], 'holds, but more than needed', 14)] },
  ],
}));

// Three grips: two arms welded to a beam (welds carry any force: no squeeze), a box pinched from the sides by
// friction contacts (the weight share points along the surface, outside the cones, until N tilts it in), and a box
// resting on two palms from below (the weight already presses along the normals: no squeeze needed).
type Grip = 'welded' | 'touching' | 'palms';
type SqK = 'zero' | 'enough' | 'huge';
const SQ_TXT: Record<SqK, string> = { zero: 'zero squeeze', enough: 'enough to grip', huge: 'maximum squeeze' };
const sqCard = (k: SqK): Scene2 => card([-3.2, -1.7, 3.2, 1.6], ...heldBox([0, 0.3], 0.55, k === 'zero' ? 0 : k === 'enough' ? 1 : 5), txt([0, -1.25], SQ_TXT[k], 'given', 22));
const GR_MU = 0.6, GR_A = Math.atan(GR_MU) / D;
function gripScene(g: Grip): El2[] {
  if (g === 'palms') return [armE([[-5.4, -2.6], [-3.6, -1.6], [-1.6, -0.6]], 'given', { width: 10 }), armE([[5.4, -2.6], [3.6, -1.6], [1.6, -0.6]], 'given', { width: 10 }),
    seg([-2.0, -0.6], [-1.0, -0.6], 'given', 5), seg([1.0, -0.6], [2.0, -0.6], 'given', 5),
    rect(-2.0, -0.6, 2.0, 1.4, 'given', true), txt([-3.2, 0.3], 'touching', 'accent', 15), txt([3.2, 0.3], 'touching', 'accent', 15), txt([0, 2.6], 'resting on palms', 'given', 16)];
  return [armE([[-5.6, -2.4], [-4.4, -0.2], [-2.2, 0.4]], 'given', { width: 10 }), armE([[5.6, -2.4], [4.4, -0.2], [2.2, 0.4]], 'given', { width: 10 }),
    g === 'welded' ? rect(-2.2, 0.1, 2.2, 0.7, 'given', true) : rect(-2.0, -0.6, 2.0, 1.4, 'given', true),
    ...(g === 'welded' ? [txt([-2.2, 1.2], 'welded', 'accent', 15), txt([2.2, 1.2], 'welded', 'accent', 15)] : [txt([-2.6, 1.8], 'touching', 'accent', 15), txt([2.6, 1.8], 'touching', 'accent', 15)]),
    txt([0, 2.6], g === 'welded' ? 'beam, firm joints' : 'box, friction contacts', 'given', 16)];
}
/** The contact points (on the box) and their inward normals. */
const gripContacts = (g: Grip): [V2, V2][] => (g === 'palms' ? [[[-1.5, -0.6], [0, 1]], [[1.5, -0.6], [0, 1]]] : g === 'welded' ? [[[-2.2, 0.4], [1, 0]], [[2.2, 0.4], [-1, 0]]] : [[[-2.0, 0.4], [1, 0]], [[2.0, 0.4], [-1, 0]]]);
const gripCones = (g: Grip, role: Role): El2[] => gripContacts(g).flatMap(([c, nr]) => coneEls(c, nr, GR_MU, 1.5, role));
/** The force each contact puts on the box, tilted `tilt`° from straight up toward the inward normal. */
const gripForces = (g: Grip, tilt: number, role: Role, label?: string): El2[] => gripContacts(g).map(([c, nr], k): El2 => {
  const d = g === 'palms' ? [0, 1] as V2 : rotP([0, 1], -Math.sign(nr[0]) * tilt);
  return arr(c, clP(addP(c, mulP(d, 1.3))), role, k === 0 ? label : undefined, 3);
});
P.push(defineProbe<{ g: Grip; order: SqK[] }, number>({
  id: 'constraints.internal-force-choice/weld-or-pinch', concept: 'constraints.internal-force-choice', pattern: 'pick-picture', prompt: 'Which squeeze f_N should the controller use?', difficulty: 2,
  generate: (r) => ({ g: r.pick(['welded', 'touching', 'palms'] as Grip[]), order: perm(r, ['zero', 'enough', 'huge'] as SqK[]) }),
  scene: ({ g }) => scene2([-6.4, -3.0, 6.4, 3.2], ...gripScene(g)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(sqCard) }),
  truth: ({ g, order }) => at(order, g === 'touching' ? 'enough' : 'zero'),
  reveal: ({ g }) => g === 'welded' ? [...gripForces(g, 0, 'truth', 'weld holds'), truthText([0, -2.4], 'f_N = 0 is fine', 18)]
    : g === 'palms' ? [...gripCones(g, 'truth'), ...gripForces(g, 0, 'truth'), truthText([0, -2.4], 'f_N = 0 is fine', 18)]
      : [...gripCones(g, 'truth'), ...gripForces(g, 90 - GR_A + 5, 'truth'), truthText([0, -2.4], 'inside the cones', 18)],
  hints: ({ g }) => [
    gripContacts(g).map(([c]) => ring(c, 0.6)),
    [note([0, -1.3], g === 'welded' ? 'can a weld slip?' : 'can it slip?', 14)],
    g === 'touching' ? [...gripCones(g, 'hint'), ...gripForces(g, 0, 'hint'), note([0, -1.9], 'no squeeze: outside', 14)]
      : g === 'palms' ? [...gripCones(g, 'hint'), ...gripForces(g, 0, 'hint'), note([0, -1.9], 'weight along normals', 14)]
        : [note([0, -1.9], 'squeeze wastes effort', 14)],
    g === 'touching' ? [...gripForces(g, 90 - GR_A + 5, 'hint'), note([0, -2.5], 'N tilts it inside', 14)]
      : g === 'palms' ? [note([0, -2.5], 'already inside cones', 14)] : [note([0, -2.5], 'welds carry anything', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'huge', hint: () => [note([0, 2.0], 'extra squeeze only adds load', 14)] },
    { test: (p, { g, order }) => g === 'touching' && order[p] === 'zero', hint: () => [note([0, 2.0], 'without squeeze, friction vanishes', 14)] },
    { test: (p, { g, order }) => g === 'welded' && order[p] === 'enough', hint: () => [note([0, 2.0], 'a weld needs no grip', 14)] },
    { test: (p, { g, order }) => g === 'palms' && order[p] === 'enough', hint: () => [note([0, 2.0], 'the palms hold it up', 14)] },
  ],
}));

// ═════════════ constraints.force-algebraic-loop ═════════════
const AL_PAIRS: [number, number][] = [[2, 1], [2, 2], [3, 1], [3, 2], [3, 3], [5, 2], [5, 4], [-1, 2], [-1, 4], [-3, 4]];
const alF = ([a, fd]: [number, number]) => cl((a * fd) / (a - 1));
P.push(defineProbe<{ pr: [number, number] }, number>({
  id: 'constraints.force-algebraic-loop/solve-loop', concept: 'constraints.force-algebraic-loop', pattern: 'place-point', prompt: 'Which f satisfies this loop?', difficulty: 3,
  generate: (r) => ({ pr: r.pick(AL_PAIRS) }),
  scene: ({ pr: [a, fd] }) => scene2([-0.8, -1.6, 6.8, 6.6], { k: 'numberline', from: 0, to: 6, step: 0.5, role: 'fixed' }, txt([6.5, -0.6], 'f', 'fixed', 16),
    poly([[0, 0], [6, 6]], 'fixed', 2), txt([5.2, 5.8], 'y = f', 'fixed', 14),
    pt([fd, 0], 'accent', `f_d = ${fd}`, 7), txt([2.2, 5.6], 'f = α(f − f_d)', 'given', 22), txt([2.2, 4.7], `α = ${a}`, 'accent', 20)),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ pr }) => alF(pr),
  reveal: ({ pr }) => { const [a, fd] = pr, x = alF(pr); return [{ k: 'curve', f: (t: number) => a * (t - fd), from: Math.max(0, fd + (a > 0 ? 0 : -6 / -a)), to: Math.min(6, a > 0 ? fd + 6 / a : fd), role: 'truth' }, truthPoint([x, x]), truthPoint([x, 0], n(x)),
    seg([fd, -0.75], [x, -0.75], 'truth', 3), seg([fd, -0.6], [fd, -0.9], 'truth', 2), truthText([(fd + x) / 2, -1.2], '≠ f_d', 15)]; },
  hints: ({ pr: [a, fd] }) => [
    [box([2.2, 5.6], 4.0, 0.8)],
    [note([2.2, 3.9], 'f on both sides', 14)],
    [note([2.2, 3.2], `f(${a} − 1) = ${a}·${fd}`, 15)],
    [{ k: 'curve', f: (t: number) => a * (t - fd), from: a > 0 ? fd : Math.max(0, fd - 6 / -a), to: a > 0 ? Math.min(6, fd + 6 / a) : fd, role: 'hint' } as El2, note([5.4, 2.2], 'y = α(f − f_d)', 14)],
  ],
  misconceptions: [
    { test: (p, { pr: [, fd] }) => Math.abs(p - fd) < 0.1, hint: () => [note([3, 1.4], 'f = f_d does not solve it', 14)] },
  ],
}));

type RespK = 'jump' | 'ramp' | 'ring';
const RESP_TXT: Record<RespK, string> = { jump: 'instant jump', ramp: 'slow rise', ring: 'oscillates' };
const RESP_P = mkPlot(0, 4, -0.2, 1.6, 4, 8);
const respF = (k: RespK) => (t: number) => (t < 1 ? 0 : k === 'jump' ? 1 : k === 'ramp' ? 1 - Math.exp(-(t - 1) * 1.2) : 1 - Math.exp(-(t - 1) * 0.8) * Math.cos((t - 1) * 5));
// What sits between the finger and the wall decides the response: nothing (rigid: the force is fixed by τ at once,
// an algebraic loop), a pad with a damper (the finger's mass must squeeze it slowly), or a bare spring (it rings).
type Contact = 'rigid' | 'damped' | 'springy';
const RESP_OF: Record<Contact, RespK> = { rigid: 'jump', damped: 'ramp', springy: 'ring' };
const zigzag = (x0: number, x1: number, y: number, n = 7, h = 0.22): V2[] =>
  [[x0, y], ...Array.from({ length: n }, (_, k): V2 => [cl(x0 + ((k + 0.5) * (x1 - x0)) / n), cl(y + (k % 2 ? -h : h))]), [x1, y]];
function contactEls(c: Contact): El2[] {
  const out: El2[] = [...wall([2.4, -2], [2.4, 2], [1, 0]), rect(-5.6, -0.6, -4.6, 0.6, 'fixed', true)];
  if (c === 'rigid') return [...out, seg([-4.6, 0], [2.4, 0], 'given', 7), txt([-1.2, 1.1], 'rigid finger', 'given', 15), txt([3.6, 2.4], 'rigid wall', 'fixed', 14)];
  out.push(seg([-4.6, 0], [-1.6, 0], 'given', 7), rect(-1.6, -0.6, -0.4, 0.6, 'given', true), txt([-1.0, 1.0], 'finger mass', 'given', 14));
  if (c === 'springy') return [...out, poly(zigzag(-0.4, 2.4, 0), 'given', 2), txt([1.0, 1.0], 'soft pad', 'accent', 15)];
  return [...out, poly(zigzag(-0.4, 2.4, 0.3, 7, 0.16), 'given', 2),
    seg([-0.4, -0.3], [0.7, -0.3], 'given', 2), seg([0.7, -0.5], [0.7, -0.1], 'given', 2.5),
    poly([[0.5, -0.55], [1.6, -0.55], [1.6, -0.05], [0.5, -0.05]], 'given', 2), seg([1.6, -0.3], [2.4, -0.3], 'given', 2), txt([1.0, 1.0], 'pad + damper', 'accent', 15)];
}
// The reveal draws the true force curve in a small plot under the wall.
const RR_O: V2 = [3.4, -3.2], RR_W = 3.0, RR_H = 1.5;
const rrPt = (t: number, f: number): V2 => [cl(RR_O[0] + (t / 4) * RR_W), cl(RR_O[1] + (f / 1.6) * RR_H)];
P.push(defineProbe<{ c: Contact; order: RespK[] }, number>({
  id: 'constraints.force-algebraic-loop/rigid-response', concept: 'constraints.force-algebraic-loop', pattern: 'pick-picture', prompt: 'Step command. The contact force?', difficulty: 2,
  generate: (r) => ({ c: r.pick(['rigid', 'rigid', 'damped', 'springy'] as Contact[]), order: perm(r, ['jump', 'ramp', 'ring'] as RespK[]) }),
  scene: ({ c }) => scene2([-6.4, -3.6, 6.6, 3.0], ...contactEls(c), arr([-3.8, -1.3], [-2.2, -1.3], 'accent', 'step at t = 1', 3)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => plotCard(RESP_P, 't', 'f', respF(k), RESP_TXT[k])) }),
  truth: ({ c, order }) => at(order, RESP_OF[c]),
  reveal: ({ c }) => [seg(RR_O, [RR_O[0] + RR_W + 0.2, RR_O[1]], 'fixed', 1.5), seg(RR_O, [RR_O[0], RR_O[1] + RR_H + 0.2], 'fixed', 1.5),
    txt([RR_O[0] + 0.3, RR_O[1] + RR_H + 0.15], 'f', 'fixed', 14),
    { k: 'param', f: (s: number) => rrPt(4 * s, respF(RESP_OF[c])(4 * s)), from: 0, to: 1, role: 'truth', width: 3 } as El2,
    ...(c === 'rigid' ? [seg(rrPt(1, 0), rrPt(1, 1), 'truth', 3), truthText(addP(rrPt(1, 1), [0.2, 0.45]), 'same instant', 14)] : []),
    truthText([-1.0, -2.4], c === 'rigid' ? 'no delay: algebraic' : c === 'damped' ? 'mass squeezes slowly' : 'mass bounces', 16)],
  hints: ({ c }) => [
    [ring(c === 'rigid' ? [2.4, 0] : [1.0, 0], c === 'rigid' ? 0.6 : 1.4)],
    [note([-1.0, 2.4], c === 'rigid' ? 'nothing gives way' : 'pad must compress', 14)],
    [note([-1.0, -1.8], c === 'rigid' ? 'no spring between' : 'mass on a spring', 14)],
    [note([-1.0, -2.4], c === 'rigid' ? 'f follows τ' : c === 'damped' ? 'damper slows it' : 'nothing damps it', 14)],
  ],
  misconceptions: [
    { test: (p, { c, order }) => c === 'rigid' && order[p] !== 'jump', hint: () => [note([2, 2.6], 'rigid: no dynamics between', 14)] },
    { test: (p, { c, order }) => c !== 'rigid' && order[p] === 'jump', hint: () => [note([2, 2.6], 'the pad must compress first', 14)] },
    { test: (p, { c, order }) => c === 'springy' && order[p] === 'ramp', hint: () => [note([2, 2.6], 'no damper: it overshoots', 14)] },
    { test: (p, { c, order }) => c === 'damped' && order[p] === 'ring', hint: () => [note([2, 2.6], 'the damper kills bouncing', 14)] },
  ],
}));

// ═════════════ constraints.integral-force-control ═════════════
// u = −k∫(f − f_d)dt (the law's α = −k) while the sensor reads 0.2 too high for d seconds from t1; u ramps down at
// 0.2k per second, then holds −0.2kd. The plot is scaled per instance (from a few fixed depths) so the curve fills it.
interface IcI { k: number; t1: number; d: number; deep: number }
const icDepth = (i: IcI) => cl(0.2 * i.k * i.d);
const icPlot = memo((i: IcI) => mkPlot(0, 10, -i.deep * icDepth(i), 0.3 * icDepth(i), 5, 10));
/** Tick marks every 0.1 (or 0.2 for deep plots) below zero. */
const icTicks = (i: IcI) => { const p = icPlot(i), st = p.lo < -0.6 ? 0.2 : 0.1, out: number[] = []; for (let v = -st; v >= p.lo - 1e-9; v -= st) out.push(cl(v)); return out; };
const IC_EY = 2.6, IC_ES = 5;
const icU = ({ k, t1, d }: IcI) => (t: number) => -k * 0.2 * clamp(t - t1, 0, d);
P.push(defineProbe<IcI, number[]>({
  id: 'constraints.integral-force-control/sketch-correction', concept: 'constraints.integral-force-control', pattern: 'sketch-curve', prompt: 'Sketch the integrator’s correction u(t).', difficulty: 3,
  generate: (r) => ({ k: r.pick([0.5, 1]), t1: r.pick([1, 2]), d: r.pick([2, 3]), deep: r.pick([1.3, 1.6]) }),
  scene: (i) => scene2([-1.8, -5.4, 15.6, 4.8], ...axesP(icPlot(i), 't', 'u', icTicks(i), [2, 4, 6, 8, 10]),
    seg([0, IC_EY], [10, IC_EY], 'fixed', 1.2), txt([-0.8, IC_EY + 0.5], 'f − f_d', 'accent', 14),
    poly([[0, IC_EY], [i.t1, IC_EY], [i.t1, IC_EY + 0.2 * IC_ES], [i.t1 + i.d, IC_EY + 0.2 * IC_ES], [i.t1 + i.d, IC_EY], [10, IC_EY]], 'accent', 3),
    txt([i.t1 + i.d / 2, IC_EY + 1.4], '0.2 too high', 'accent', 14),
    txt([13.2, -1.0], `u = −${i.k === 1 ? '' : n(i.k)}∫(f − f_{d})dt`, 'given', 16), txt([13.2, -0.4], `α = −${n(i.k)}`, 'fixed', 13)),
  widget: (i) => skW(icPlot(i)),
  tolerance: 0.5, // 0.1 of the 5-unit plot height: a ramp that never holds or a half slope fails
  truth: (i) => skT(icPlot(i), icU(i)),
  reveal: (i) => [...curveP(icPlot(i), icU(i), 0, 10, 'truth', 3), truthText(addP(icPlot(i).P(i.t1 + i.d + 2.5, icU(i)(10)), [0, -0.45]), `holds ${n(-icDepth(i))}`, 14)],
  hints: (i) => {
    const p = icPlot(i);
    return [
      [ring([i.t1 + i.d / 2, IC_EY + 0.5], 0.8)],
      [nudge(p.P(i.t1 + 0.3, 0.05 * icDepth(i)), p.P(i.t1 + 1.3, -0.6 * icDepth(i)), 'against it')],
      [note([13.2, -2.0], `flat before t = ${i.t1}`, 14), note([13.2, -2.6], `flat after t = ${i.t1 + i.d}`, 14)],
      [note([13.2, -3.3], `slope −${n(cl(0.2 * i.k))} per s`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => skV(icPlot(i), p, 30) > icU(i)(10) / 2 + 0.05 * icDepth(i), hint: () => [note([13.2, 1.0], 'an integral keeps its value', 14)] },
    { test: (p, i) => skV(icPlot(i), p, 30) < 1.25 * icU(i)(10), hint: () => [note([13.2, 1.0], 'error gone: ∫ holds', 14)] },
    { test: (p, i) => p.some((_, k) => skV(icPlot(i), p, k) > 0.25 * icDepth(i)), hint: () => [note([13.2, 1.0], 'too high: correct downward', 14)] },
  ],
}));

// The sensor reads f + b. The integrator stops only when the READING equals f_d, so the true force ends at f_d − b.
interface SfI { pr: [number, number]; b: number }
const sfTrue = ({ pr: [, fd], b }: SfI) => cl(fd - b);
/** Where the proportional loop with the same biased sensor would sit (a distractor): f = α(f + b − f_d). */
const sfP = ({ pr: [a, fd], b }: SfI) => cl((a * (fd - b)) / (a - 1));
P.push(defineProbe<SfI, number>({
  id: 'constraints.integral-force-control/steady-force', concept: 'constraints.integral-force-control', pattern: 'place-point', prompt: 'Integral law: where does the true f settle?', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 80; t++) {
      const i: SfI = { pr: r.pick(AL_PAIRS), b: r.pick([0, 0.5, -0.5, 1]) };
      const f = sfTrue(i), q = sfP(i);
      if (f >= 0.5 && f <= 6 && Math.abs(q - f) > 0.4 && q >= 0 && q <= 6) return i;
    }
    return { pr: [2, 2], b: 0.5 };
  },
  scene: (i) => scene2([-0.8, -1.8, 6.8, 4.4], { k: 'numberline', from: 0, to: 6, step: 0.5, role: 'fixed' }, txt([6.5, -0.6], 'f', 'fixed', 16),
    pt([sfP(i), 0], 'fixed', 'P-loop root', 6),
    txt([3, 3.6], 'f = f_d + α∫(f_meas − f_{d})dt', 'given', 20), txt([1.4, 2.6], `f_d = ${i.pr[1]}`, 'accent', 18),
    txt([4.4, 2.6], i.b === 0 ? 'f_meas = f' : `f_meas = f ${i.b > 0 ? '+' : '−'} ${n(Math.abs(i.b))}`, 'accent', 18)),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.5, start: 0, display: 'numberline' }),
  truth: sfTrue,
  reveal: (i) => {
    const f = sfTrue(i), fd = i.pr[1];
    return [truthPoint([f, 0], 'true f'), ...(i.b !== 0 ? [truthPoint([fd, 0.9], 'measured = f_d'), seg([f, 0.9], [fd, 0.9], 'truth', 2.5), truthText([(f + fd) / 2, 1.35], `b = ${n(i.b)}`, 14)] : [truthText([3, 1.4], 'f − f_d = 0', 16)])];
  },
  hints: (i) => [
    [box([3, 3.6], 6.6, 0.8)],
    [note([3, 1.7], 'steady: ∫ stops', 14)],
    [note([3, 1.1], 'so f_meas = f_d', 14)],
    [ring([i.pr[1], 0], 0.4), note([i.pr[1], 0.75], i.b === 0 ? 'f_meas = f' : `f ${i.b > 0 ? '+' : '−'} ${n(Math.abs(i.b))} = ${i.pr[1]}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.b !== 0 && Math.abs(p - i.pr[1]) < 0.1, hint: (i) => [note([3, -1.4], i.b > 0 ? 'the sensor reads high' : 'the sensor reads low', 14)] },
    { test: (p, i) => i.b !== 0 && Math.abs(p - cl(i.pr[1] + i.b)) < 0.1, hint: () => [note([3, -1.4], 'bias goes the other way', 14)] },
    { test: (p, i) => Math.abs(p - sfP(i)) < 0.1, hint: () => [note([3, -1.4], 'that was the P loop', 14)] },
  ],
}));

// ═════════════ constraints.control-complexity ═════════════
const CX_F = [100, 200, 250, 500, 500, 1000, 2000];
P.push(defineProbe<{ hz: number }, number>({
  id: 'constraints.control-complexity/time-budget', concept: 'constraints.control-complexity', pattern: 'place-point', prompt: 'How many ms per controller update?', difficulty: 1,
  generate: (r) => ({ hz: r.pick(CX_F) }),
  scene: ({ hz }) => scene2([-0.8, -2.9, 12.8, 3.6], { k: 'numberline', from: 0, to: 12, step: 0.5, role: 'fixed' }, txt([12.5, -0.65], 'ms', 'fixed', 15),
    txt([6, 2.8], `${hz} updates / s`, 'accent', 24), txt([6, 1.8], '1 s = 1000 ms', 'given', 16)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ hz }) => 1000 / hz,
  // the budget against what one big hand model might need per update (an example cost): does it fit?
  reveal: ({ hz }) => {
    const b = 1000 / hz, big = 6;
    return [truthPoint([b, 0], `${n(b)} ms`), truthText([6, 1.0], `1000 ÷ ${hz} = ${n(b)}`, 18),
      seg([0, -1.25], [b, -1.25], 'truth', 10), txt([-0.35, -1.25], 'budget', 'truth', 13),
      seg([0, -2.05], [Math.min(big, b), -2.05], 'fixed', 10), ...(big > b ? [seg([b, -2.05], [big, -2.05], 'accent', 10)] : []),
      txt([big + 2.0, -2.05], 'big model: 6 ms', 'fixed', 13), truthText([Math.max(b, big) + 1.3, -1.25], big > b ? 'too slow' : 'fits', 15)];
  },
  hints: ({ hz }) => [
    [box([6, 2.8], 4.6, 0.8)],
    [note([6, 1.2], '1000 ms shared', 14)],
    [bracket(Math.max(0, 1000 / hz - 1.5), Math.min(12, 1000 / hz + 1.5), -1.2)],
    [note([6, 0.7], `${hz} × ? = 1000`, 15)],
  ],
  misconceptions: [
    { test: (p, { hz }) => Math.abs(p - hz / 1000) < 0.2 && hz !== 1000, hint: () => [note([6, -1.5], '1000 divided by the rate', 14)] },
  ],
}));

// Cost of one update grows like n³ (solving with an n × n model). Split N states into k loops of N/k: the loops
// cost k·(N/k)³ = N³/k², so they are k² times cheaper. N is a distractor: only k matters.
const CX_NK: [number, number][] = [[24, 2], [24, 3], [24, 4], [24, 6], [30, 2], [30, 3], [30, 5], [30, 6], [36, 2], [36, 3], [36, 4], [36, 6], [20, 4], [20, 5], [40, 5]];
/** Where loop j of k sits: one row for k ≤ 3, two rows otherwise. */
const cxAt = (k: number, j: number): V2 => {
  const cols = k <= 3 ? k : Math.ceil(k / 2), r = Math.floor(j / cols), c = j % cols;
  return [cl(0.8 + (c + 0.5) * (5.6 / cols)), k <= 3 ? 0.5 : 1.3 - r * 1.6];
};
/** Cost bars: one model (N³) is 10 units long; the k loops together are 10/k². */
const cxBars = (N: number, k: number, role: Role = 'given'): El2[] => [
  seg([-6, -2.3], [4, -2.3], role, 12), txt([-6.4, -2.3], `${N}³`, role, 14),
  seg([-6, -3.0], [cl(-6 + 10 / (k * k)), -3.0], role, 12), txt([-6.4, -3.0], 'loops', role, 13)];
P.push(defineProbe<{ N: number; k: number }, number>({
  id: 'constraints.control-complexity/how-much-cheaper', concept: 'constraints.control-complexity', pattern: 'set-value', prompt: 'How many times cheaper are the small loops?', difficulty: 2,
  generate: (r) => { const [N, k] = r.pick(CX_NK); return { N, k }; },
  scene: ({ N, k }) => scene2([-7.2, -3.6, 7.2, 3.2], rect(-6, -1.2, -1.6, 2.2, 'given', false), txt([-3.8, 0.9], `${N} states`, 'given', 18), txt([-3.8, 0.1], 'one model', 'fixed', 14),
    ...Array.from({ length: k }, (_, j): El2[] => { const c = cxAt(k, j); return [circ(c, 0.62, 'given'), txt(c, `${N / k}`, 'given', 14)]; }).flat(),
    txt([3.5, 2.7], `${k} small loops`, 'fixed', 14), txt([-3.8, 2.7], 'cost ∝ n³', 'accent', 16)),
  widget: () => ({ k: 'value', min: 1, max: 40, step: 1, start: 1, display: 'slider' }),
  truth: ({ k }) => k * k,
  reveal: ({ N, k }) => [...cxBars(N, k, 'fixed'), ...Array.from({ length: k * k }, (_, j) => seg([cl(-6 + (10 * j) / (k * k)), -2.62], [cl(-6 + (10 * j) / (k * k)), -1.98], 'truth', 1.5)),
    truthText([5.4, -1.55], `${k}² = ${k * k}×`, 18)],
  hints: ({ N, k }) => [
    [box([-3.8, 0.9], 3.4, 0.8)],
    [note([-3.8, -0.65], `cost ∝ ${N}³`, 14), note([3.5, -0.9], `${k} × (${N / k})³`, 14)],
    [...cxBars(N, k, 'hint')],
    [note([5.7, -2.3], `${N ** 3}`, 14), note([5.7, -3.0], `${k}·${(N / k) ** 3} = ${k * (N / k) ** 3}`, 14)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === k, hint: () => [note([0, -1.6], 'cost grows as n³', 14)] },
    { test: (p, { k }) => p === k * k * k, hint: ({ k }) => [note([0, -1.6], `there are ${k} loops`, 14)] },
  ],
}));

// ═════════════ constraints.robot-object ═════════════
type Port = 'xd' | 'Fd' | 'x' | 'F';
const PORT_TXT: Record<Port, string> = { xd: 'x_d in', Fd: 'F_d in', x: 'x out', F: 'F out' };
const PORT_Y: Record<Port, number> = { xd: 0.55, Fd: -0.55, x: 0.55, F: -0.55 };
function robotBlock(c: V2, w: number, h: number, name: string, hl: Port | null = null, hlRole: Role = 'accent', size = 16): El2[] {
  const out: El2[] = [rect(c[0] - w / 2, c[1] - h / 2, c[0] + w / 2, c[1] + h / 2, 'given', false), txt(c, name, 'given', size)];
  for (const p of ['xd', 'Fd', 'x', 'F'] as Port[]) {
    const inp = p === 'xd' || p === 'Fd', y = c[1] + PORT_Y[p] * h * 0.6, x0 = inp ? c[0] - w / 2 - 1.3 : c[0] + w / 2, role: Role = p === hl ? hlRole : 'fixed';
    out.push(arr([x0, y], [x0 + 1.3, y], role, undefined, p === hl ? 3.5 : 2), txt([inp ? x0 - 0.45 : x0 + 1.75, y], p === 'xd' ? 'x_d' : p === 'Fd' ? 'F_d' : p, role, size - 1));
  }
  return out;
}
P.push(defineProbe<{ who: 'box' | 'arm' }, number[]>({
  id: 'constraints.robot-object/ignored-ports', concept: 'constraints.robot-object', pattern: 'pick-picture', prompt: 'Pick every port this robot ignores.', difficulty: 2,
  generate: (r) => ({ who: r() < 0.5 ? 'box' : 'arm' }),
  scene: ({ who }) => scene2([-6.4, -3.0, 6.4, 3.0], ...robotBlock([0, 0], 4.4, 3.4, ''),
    ...(who === 'box' ? [rect(-0.8, -0.7, 0.8, 0.5, 'given', true), txt([0, 1.15], 'a plain box', 'given', 15)]
      : [armE([[-1.2, -0.9], [-0.2, 0.3], [1.1, 0.1]], 'given', { width: 9 }), txt([0, 1.25], 'bare arm', 'given', 15)]),
    txt([0, -2.4], who === 'box' ? 'no motors' : 'motors: τ = Jᵀ F_d', 'fixed', 14)),
  widget: () => ({ k: 'pick', options: (['xd', 'Fd', 'x', 'F'] as Port[]).map((p) => card([-4.2, -1.8, 4.2, 1.8], ...robotBlock([0, 0.2], 2.6, 2.0, '', p, 'accent', 22), txt([0, -1.45], PORT_TXT[p], 'given', 24))) }),
  truth: ({ who }) => (who === 'box' ? [0, 1] : [0]),
  reveal: ({ who }) => [...[ring([-3.1, 0.55 * 3.4 * 0.6], 0.6), ...(who === 'box' ? [ring([-3.1, -0.55 * 3.4 * 0.6], 0.6)] : [])].map((e): El2 => ({ ...e, role: 'truth' })), truthText([0, 2.5], who === 'box' ? 'ignores both inputs' : 'ignores x_d', 18)],
  hints: ({ who }) => [
    [ring([-3.1, 0], 1.6)],
    [note([4.4, -2.2], 'outputs always exist', 13)],
    [note([-4.4, -2.2], who === 'box' ? 'no motors' : 'motors obey forces', 13)],
    [note([-4.4, 2.4], who === 'box' ? 'can it act?' : 'no position loop', 13)],
  ],
  misconceptions: [
    { test: (p) => p.includes(2) || p.includes(3), hint: () => [note([0, -2.9], 'every robot reports x, F', 14)] },
    { test: (p, { who }) => who === 'arm' && p.includes(1), hint: () => [note([0, -2.9], 'a bare arm applies F_d', 14)] },
  ],
}));

type ArmResp = 'goes' | 'ignores' | 'swings';
const AR_TXT: Record<ArmResp, string> = { goes: 'goes to x_d', ignores: 'ignores it', swings: 'swings past' };
const AR0: V2[] = [[-1.8, -1.3], [-0.6, 0.0], [1.0, -0.4]];
function armRespCard(k: ArmResp, tgt: V2): Scene2 {
  const toward = (s: number): V2[] => { const tip = addP(AR0[2]!, mulP(subP(tgt, AR0[2]!), s)); return [AR0[0]!, AR0[1]!, clP(tip)]; };
  return card([-2.8, -2.2, 2.8, 1.8], pt(tgt, 'accent', undefined, 7), armE(AR0, 'given', { width: 7, opacity: k === 'ignores' ? 1 : 0.35 }),
    ...(k === 'goes' ? [armE(toward(1), 'accent', { width: 7 })] : k === 'swings' ? [armE(toward(1.6), 'accent', { width: 7 })] : []), txt([0, -1.85], AR_TXT[k], 'given', 22));
}
P.push(defineProbe<{ tgt: V2; order: ArmResp[] }, number>({
  id: 'constraints.robot-object/desired-position', concept: 'constraints.robot-object', pattern: 'pick-picture', prompt: 'Send x_d to a bare arm. It?', difficulty: 2,
  generate: (r) => ({ tgt: [r.pick([0.6, 1.0, 1.4]), r.pick([0.6, 1.0, 1.2])] as V2, order: perm(r, ['goes', 'ignores', 'swings'] as ArmResp[]) }),
  scene: ({ tgt }) => scene2([-6.4, -3.2, 6.4, 3.0], ...robotBlock([-0.6, 0], 3.2, 3.0, ''), armE(AR0.map((p) => addP(mulP(p, 0.7), [-0.6, 0])), 'given', { width: 7 }),
    txt([-4.6, 1.6], `x_d = (${n(tgt[0])}, ${n(tgt[1])})`, 'accent', 15), txt([-0.6, -2.3], 'no controller', 'fixed', 14), txt([-4.6, -1.7], 'F_d = 0', 'given', 15)),
  widget: ({ order, tgt }) => ({ k: 'choice', options: order.map((k) => armRespCard(k, tgt)) }),
  truth: ({ order }) => at(order, 'ignores'),
  reveal: () => [truthText([3.6, 2.4], 'only F_d acts', 18)],
  hints: () => [
    [ring([-2.6, 0.9], 0.7)],
    [note([3.6, -1.6], 'what reads x_d?', 14)],
    [note([3.6, -2.2], 'motors: τ = Jᵀ F_d', 14)],
    [note([3.6, -2.8], 'F_d = 0 ⇒ τ = 0', 14)],
  ],
  misconceptions: [{ test: (p, { order }) => order[p] !== 'ignores', hint: () => [note([0, 2.6], 'no loop reads x_d', 14)] }],
}));

// ═════════════ constraints.attach-operation ═════════════
const ATT_TILES = ['F_d on block', 'contact forces G⁺F_d', 'joint torques Jᵀf', 'finger motors'];
function twoFingerBlock(c: V2, s = 1): El2[] {
  return [rect(c[0] - 0.9 * s, c[1] - 0.6 * s, c[0] + 0.9 * s, c[1] + 0.6 * s, 'given', true),
    armE([[c[0] - 3.6 * s, c[1] - 2.6 * s], [c[0] - 2.6 * s, c[1] - 0.6 * s], [c[0] - 0.9 * s, c[1]]], 'given', { width: 8 * s }),
    armE([[c[0] + 3.6 * s, c[1] - 2.6 * s], [c[0] + 2.6 * s, c[1] - 0.6 * s], [c[0] + 0.9 * s, c[1]]], 'given', { width: 8 * s })];
}
P.push(defineProbe<{ shown: number[] }, number[]>({
  id: 'constraints.attach-operation/force-flow', concept: 'constraints.attach-operation', pattern: 'order-steps', prompt: 'Trace a desired block force down to motors.', difficulty: 2,
  generate: (r) => ({ shown: scramble(r, 4) }),
  scene: () => scene2([-6.4, -3.4, 6.4, 3.4], ...twoFingerBlock([0, 0.4]), arr([0, 1.1], [0, 2.4], 'accent', 'F_d', 3), txt([4.6, 2.6], 'attach: h(θ, x) = 0', 'given', 15)),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => ATT_TILES[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  // each step drawn where it acts: F_d on the block, half of it at each fingertip, Jᵀf at every joint, then the motors
  reveal: () => [
    truthArrow([0, 1.1], [0, 2.4]), truthText([0.75, 2.2], '1', 18),
    ...[-1, 1].flatMap((sg): El2[] => [truthArrow([sg * 1.2, -0.3], [sg * 1.2, 0.5]), truthText([sg * 1.55, -0.45], '2', 18),
      ...spin([sg * 2.6, -0.2], -sg, 'truth', 0.45), ...spin([sg * 3.6, -2.2], -sg, 'truth', 0.45), truthText([sg * 2.0, -0.85], '3', 18),
      rect(sg * 3.6 - 0.45, -3.25, sg * 3.6 + 0.45, -2.75, 'truth', false, 2.5), truthText([sg * 4.4, -3.0], '4', 18)]),
    truthText([-4.8, 2.6], '2: G⁺F_d', 14), truthText([-4.8, 2.05], '3: Jᵀf', 14), truthText([-4.8, 1.5], '4: motors', 14)],
  hints: () => [
    [ring([0, 2.0], 0.6)],
    [nudge([5.4, 2.0], [5.4, -2.2], 'downward')],
    [note([4.6, 1.2], 'block → contacts', 13)],
    [note([4.6, 0.5], 'then Jᵀ: joints', 13)],
  ],
  misconceptions: [{ test: (p, { shown }) => shown[p[0]!] === 3, hint: () => [note([0, -3.0], 'start at the block', 14)] }],
}));

// Find x from the measured joint angles: the second links are hidden, only their joint angles are shown at the
// elbows. Build both fingertips (forward kinematics), then the block's centre sits halfway between them.
interface XfI { a1: number; a2: number; b1: number; b2: number }
const FC_BL: V2 = [-2.8, -2.6], FC_BR: V2 = [2.8, -2.6], FC_L1 = 2.0, FC_L2 = 1.6;
const fcElb = (b: V2, t1: number): V2 => clP(addP(b, mulP(u(t1), FC_L1)));
const fcTip = (b: V2, t1: number, t2: number): V2 => clP(addP(fcElb(b, t1), mulP(u(t1 + t2), FC_L2)));
const fcTips = (i: XfI): [V2, V2] => [fcTip(FC_BL, i.a1, i.a2), fcTip(FC_BR, i.b1, i.b2)];
const fcX = (i: XfI): V2 => { const [l, r] = fcTips(i); return clP(mulP(addP(l, r), 0.5)); };
function fcOk(i: XfI): boolean {
  const [l, r] = fcTips(i), el = fcElb(FC_BL, i.a1), er = fcElb(FC_BR, i.b1), d = r[0] - l[0];
  return d >= 1.3 && d <= 2.8 && Math.abs(l[1] - r[1]) <= 0.5 && Math.min(l[1], r[1]) >= -0.4 && Math.max(l[1], r[1]) <= 2.0 && er[0] - el[0] >= 2.2;
}
/** The angle mark at an elbow: dashed link-1 extension and an arc from it to link 2's direction. */
function fcElbowMark(b: V2, t1: number, t2: number, side: number): El2[] {
  const e = fcElb(b, t1);
  return [seg(e, clP(addP(e, mulP(u(t1), 0.9))), 'fixed', 1.5, true), arcE(e, 0.6, Math.min(t1, t1 + t2), Math.max(t1, t1 + t2), 'accent'),
    txt(clP(addP(e, [side * 1.15, 0.15])), `θ₂ = ${t2 < 0 ? '−' : ''}${Math.abs(t2)}°`, 'accent', 14)];
}
P.push(defineProbe<XfI, V2>({
  id: 'constraints.attach-operation/find-configuration', concept: 'constraints.attach-operation', pattern: 'place-point', prompt: 'No block sensor. Where is the block’s centre?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 400; t++) {
      const i = { a1: r.int(10, 20) * 5, a2: -r.int(4, 18) * 5, b1: r.int(16, 26) * 5, b2: r.int(4, 18) * 5 };
      if (fcOk(i)) return i;
    }
    return { a1: 75, a2: -60, b1: 105, b2: 60 };
  },
  scene: (i) => scene2([-5.4, -3.4, 5.4, 3.2], { k: 'grid', step: 1, role: 'fixed' },
    ...wall([-3.4, -2.6], [-2.2, -2.6], [0, -1]), ...wall([2.2, -2.6], [3.4, -2.6], [0, -1]),
    armE([FC_BL, fcElb(FC_BL, i.a1)], 'given', { width: 8 }), armE([FC_BR, fcElb(FC_BR, i.b1)], 'given', { width: 8 }),
    ...fcElbowMark(FC_BL, i.a1, i.a2, -1), ...fcElbowMark(FC_BR, i.b1, i.b2, 1),
    txt([-4.3, 2.7], `L₂ = ${FC_L2}`, 'given', 16), txt([0, 2.7], 'links 2 hidden', 'fixed', 14), txt([4.2, 2.7], 'x = ?', 'accent', 18)),
  widget: () => ({ k: 'point', start: [0, -3.0], snap: 0.1 }),
  tolerance: 0.2,
  truth: fcX,
  reveal: (i) => {
    const [l, r] = fcTips(i), x = fcX(i), d = unitP(subP(r, l)), nn = perpP(d), hw = lenP(subP(r, l)) / 2;
    const corner = (a: number, b: number): V2 => clP(addP(x, addP(mulP(d, a * hw), mulP(nn, b * 0.45))));
    return [seg(fcElb(FC_BL, i.a1), l, 'truth', 6), seg(fcElb(FC_BR, i.b1), r, 'truth', 6), truthPoint(l), truthPoint(r),
      poly([corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, 1)], 'truth', 2.5, false, true), truthPoint(x, 'x'), truthText([0, -1.4], 'x from θ', 18)];
  },
  hints: (i) => {
    const el = fcElb(FC_BL, i.a1), er = fcElb(FC_BR, i.b1), [l, r] = fcTips(i);
    return [
      [ring(el, 0.75), ring(er, 0.75)],
      [nudge(el, clP(addP(el, mulP(u(i.a1 + i.a2), 0.8)))), nudge(er, clP(addP(er, mulP(u(i.b1 + i.b2), 0.8)))), note([0, -1.9], 'link 2 goes here', 14)],
      [seg(el, l, 'hint', 4, true), mark(l, 'tip')],
      [seg(er, r, 'hint', 4, true), mark(r, 'tip'), note([0, -2.5], 'centre: halfway', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lenP(subP(p, clP(mulP(addP(fcElb(FC_BL, i.a1), fcElb(FC_BR, i.b1)), 0.5)))) < 0.25, hint: () => [note([0, -2.95], 'the tips touch it', 14)] },
    { test: (p, i) => fcTips(i).some((t) => lenP(subP(p, t)) < 0.25), hint: () => [note([0, -2.95], 'that is one contact', 14)] },
  ],
}));

// Commanding a position goes down through the same constraint: the finger setpoint θ_d solves h(θ_d, x_d) = 0.
interface SpdI { th0: number; thd: number }
const SPD_B: V2 = [-3.4, -2.4], SPD_L = 3.0, SPD_W = 0.8, SPD_H = 0.5, SPD_BR: V2 = [3.6, -2.4], SPD_R = 2.6;
const spdC = (th: number): V2 => clP(addP(addP(SPD_B, mulP(u(th), SPD_L)), [SPD_W, 0]));
const spdBlock = (c: V2, role: Role, fill: boolean, dash = false): El2 => poly(rectPts(c[0] - SPD_W, c[1] - SPD_H, c[0] + SPD_W, c[1] + SPD_H), role, 2.5, dash, true, fill);
/** The right finger: two links reaching the block's right face (elbow out). */
const spdRight = (c: V2): V2[] => {
  const tgt = addP(c, [SPD_W, 0]), q = twoLinkIK(SPD_R, SPD_R, tgt[0] - SPD_BR[0], tgt[1] - SPD_BR[1], true);
  if (!q) return [SPD_BR, clP(tgt)];
  return [SPD_BR, clP(addP(SPD_BR, mulP([Math.cos(q[0]), Math.sin(q[0])], SPD_R))), clP(tgt)];
};
P.push(defineProbe<SpdI, number>({
  id: 'constraints.attach-operation/finger-setpoint', concept: 'constraints.attach-operation', pattern: 'set-angle', prompt: 'Move the block to x_d. Left finger’s target angle?', difficulty: 2,
  generate: (r) => { const thd = r.int(7, 15) * 5; let th0 = thd; while (Math.abs(th0 - thd) < 15) th0 = r.int(7, 15) * 5; return { th0, thd }; },
  scene: ({ th0, thd }) => {
    const c = spdC(th0), cd = spdC(thd);
    return scene2([-5.0, -3.2, 5.4, 3.4], ...wall([-4.2, -2.4], [-2.6, -2.4], [0, -1]), ...wall([2.8, -2.4], [4.4, -2.4], [0, -1]),
      spdBlock(cd, 'accent', false, true), txt([cd[0], cd[1] + SPD_H + 0.4], 'x_d', 'accent', 16),
      spdBlock(c, 'given', true), armE([SPD_B, clP(addP(SPD_B, mulP(u(th0), SPD_L)))], 'given', { width: 8 }), armE(spdRight(c), 'given', { width: 8 }),
      txt([-4.7, -2.0], `L = ${SPD_L}`, 'given', 14), txt([2.6, 2.9], 'h(θ_d, x_d) = 0', 'given', 16));
  },
  widget: ({ th0 }) => ({ k: 'angle', center: SPD_B, radius: SPD_L, start: th0 * D, snap: 5 * D }),
  truth: ({ thd }) => thd * D,
  live: (_, p) => [armE([SPD_B, clP(addP(SPD_B, [SPD_L * Math.cos(p), SPD_L * Math.sin(p)]))], 'pred', { width: 6, opacity: 0.7 })],
  reveal: ({ thd }) => { const tip = clP(addP(SPD_B, mulP(u(thd), SPD_L))); return [seg(SPD_B, tip, 'truth', 6), truthPoint(tip), truthText([2.6, -1.4], 'tip on face', 16)]; },
  hints: ({ thd }) => {
    const cd = spdC(thd), k = clP(subP(cd, [SPD_W, 0]));
    return [
      [ring(cd, 1.0)],
      [note([2.6, 2.3], 'tip meets face', 14)],
      [mark(k, 'contact')],
      [poly([SPD_B, [k[0], SPD_B[1]], k], 'hint', 2, true), note([cl((SPD_B[0] + k[0]) / 2), SPD_B[1] - 0.35], `${n(cl(k[0] - SPD_B[0]))}`, 13), note([k[0] + 0.45, cl((SPD_B[1] + k[1]) / 2)], `${n(cl(k[1] - SPD_B[1]))}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, { th0 }) => Math.abs(p - th0 * D) < 5 * D, hint: () => [note([0, 3.0], 'x_d moves the target', 14)] },
    { test: (p, { thd }) => { const cd = spdC(thd); return Math.abs(p - Math.atan2(cd[1] - SPD_B[1], cd[0] - SPD_B[0])) < 4 * D && Math.abs(p - thd * D) > 4 * D; }, hint: () => [note([0, 3.0], 'tip touches the left face', 14)] },
  ],
}));

// Who uses the position command? Uncontrolled fingers ignore x_d (only F_d acts); PD fingers track the θ_d that
// attach computes from h(θ_d, x_d) = 0.
type PcCase = 'none' | 'pd' | 'push';
type PcOut = 'goes' | 'stays' | 'pushed';
const PC_TXT: Record<PcOut, string> = { goes: 'goes to x_d', stays: 'stays put', pushed: 'pushed by F_d' };
interface PcI { c: PcCase; xd: V2; fd: V2; order: PcOut[] }
function pcCard(k: PcOut, xd: V2, fd: V2): Scene2 {
  const s = 0.55, blk = (c: V2, role: Role, fill: boolean, dash = false) => poly(rectPts(c[0] - 0.5 * s, c[1] - 0.33 * s, c[0] + 0.5 * s, c[1] + 0.33 * s), role, 2.5, dash, true, fill);
  const o: V2 = [0, -0.4], g = clP(addP(o, mulP(xd, s))), f = clP(addP(o, mulP(fd, 1.1)));
  return card([-2.6, -2.2, 2.6, 1.9], blk(g, 'accent', false, true), blk(o, 'given', k !== 'stays' ? false : true),
    ...(k === 'goes' ? [arr(o, g, 'accent', undefined, 2.5), blk(g, 'accent', true)] : k === 'pushed' ? [arr(o, f, 'accent', undefined, 2.5), blk(f, 'accent', true)] : [pt(o, 'accent', undefined, 6)]),
    txt([0, -1.75], PC_TXT[k], 'given', 22));
}
const pcTruth = (c: PcCase): PcOut => (c === 'none' ? 'stays' : c === 'pd' ? 'goes' : 'pushed');
P.push(defineProbe<PcI, number>({
  id: 'constraints.attach-operation/position-command', concept: 'constraints.attach-operation', pattern: 'pick-picture', prompt: 'Send x_d to the hand. The block?', difficulty: 2,
  generate: (r) => {
    const sx = r.sign(), xd: V2 = [sx * r.pick([1.2, 1.6]), r.pick([1.3, 1.7])], fd: V2 = [-sx, 0];
    return { c: r.pick(['none', 'pd', 'push'] as PcCase[]), xd, fd, order: perm(r, ['goes', 'stays', 'pushed'] as PcOut[]) };
  },
  scene: ({ c, xd, fd }) => {
    const ctl = c === 'pd' ? 'PD loop' : 'no controller', g = addP([0, -0.2], xd);
    return scene2([-6.4, -3.6, 6.4, 3.4], ...twoFingerBlock([0, -0.2], 0.9),
      poly(rectPts(g[0] - 0.81, g[1] - 0.54, g[0] + 0.81, g[1] + 0.54), 'accent', 2.5, true, true), txt([g[0], g[1] + 0.9], 'x_d', 'accent', 16),
      txt([-3.3, -3.15], ctl, c === 'pd' ? 'accent' : 'fixed', 14), txt([3.3, -3.15], ctl, c === 'pd' ? 'accent' : 'fixed', 14),
      c === 'push' ? arr([fd[0] * 0.95, -0.2], [fd[0] * 2.6, -0.2], 'accent', 'F_d', 3) : txt([-4.6, 1.6], 'F_d = 0', 'given', 16),
      txt([4.6, 2.9], 'top view', 'fixed', 13));
  },
  widget: ({ order, xd, fd }) => ({ k: 'choice', options: order.map((k) => pcCard(k, xd, fd)) }),
  truth: ({ c, order }) => at(order, pcTruth(c)),
  reveal: ({ c, xd, fd }) => {
    const o: V2 = [0, -0.2], g = addP(o, xd), f = addP(o, mulP(fd, 2.2)), end = c === 'pd' ? g : c === 'push' ? f : o;
    return [poly(rectPts(end[0] - 0.81, end[1] - 0.54, end[0] + 0.81, end[1] + 0.54), 'truth', 3, false, true),
      ...(c === 'none' ? [] : [truthArrow(o, end)]), truthText([4.4, 1.6], c === 'none' ? 'x_d ignored' : c === 'pd' ? 'θ_d tracked' : 'only F_d acts', 17)];
  },
  hints: ({ c }) => [
    [ring([-3.3, -3.15], 0.9), ring([3.3, -3.15], 0.9)],
    [note([4.4, 2.3], 'who reads x_d?', 14)],
    [note([4.4, 1.7], 'x_d → θ_d by h', 14)],
    [note([4.4, 1.1], c === 'pd' ? 'PD tracks θ_d' : c === 'push' ? 'motors apply F_d' : 'θ_d goes unused', 14)],
  ],
  misconceptions: [
    { test: (p, { c, order }) => c !== 'pd' && order[p] === 'goes', hint: () => [note([0, 2.9], 'no loop reads θ_d', 14)] },
    { test: (p, { c, order }) => c === 'pd' && order[p] !== 'goes', hint: () => [note([0, 2.9], 'PD loops track θ_d', 14)] },
    { test: (p, { c, order }) => c === 'none' && order[p] === 'pushed', hint: () => [note([0, 2.9], 'F_d is zero here', 14)] },
    { test: (p, { c, order }) => c === 'push' && order[p] === 'stays', hint: () => [note([0, 2.9], 'motors still apply F_d', 14)] },
  ],
}));

// The attach operation is not only for grasps: any constraint h tying robots to new variables is an attach
// (a massless tip point gives workspace coordinates; v_N adds a redundant arm's internal motion). A controller
// wrapped around a robot is a control operation.
type AtK = 'grasp' | 'tip' | 'redund' | 'lift' | 'pd' | 'ct';
const AT_TXT: Record<AtK, string> = { grasp: 'fingers + box', tip: 'arm + tip point', redund: 'arm + v_N', lift: 'two arms, bar', pd: 'PD around arm', ct: 'law around hand' };
const isAttach = (k: AtK) => k !== 'pd' && k !== 'ct';
function atCard(k: AtK): Scene2 {
  const arm: V2[] = [[-1.6, -0.9], [-0.6, 0.5], [0.9, 0.3]];
  const els: El2[] = k === 'grasp' ? twoFingerBlock([0, 0.5], 0.5)
    : k === 'tip' ? [armE(arm, 'given', { width: 6 }), circ([0.9, 0.3], 0.22, 'accent', false, false, 2.5), txt([1.5, 0.75], 'x', 'accent', 16), txt([0.9, -0.5], 'h = x − f(θ)', 'given', 14)]
    : k === 'redund' ? [armE([[-1.8, -0.9], [-1.1, 0.4], [0.0, 0.8], [0.9, 0.1]], 'given', { width: 6 }), seg([1.0, -0.7], [2.0, -0.7], 'fixed', 2), pt([1.6, -0.7], 'accent', undefined, 7), txt([1.5, -0.25], 'v_N', 'accent', 15)]
    : k === 'lift' ? [armE([[-2.0, -0.9], [-1.6, 0.3], [-0.9, 0.6]], 'given', { width: 6 }), armE([[2.0, -0.9], [1.6, 0.3], [0.9, 0.6]], 'given', { width: 6 }), rect(-0.95, 0.5, 0.95, 0.75, 'given', true)]
    : k === 'pd' ? [rect(-2.2, -1.1, 2.2, 1.3, 'accent', false, 2.5), armE([[-1.2, -0.8], [-0.3, 0.4], [1.0, 0.2]], 'given', { width: 6 }), txt([1.4, 0.9], 'PD', 'accent', 16)]
    : [rect(-2.3, -1.1, 2.3, 1.3, 'accent', false, 2.5), ...twoFingerBlock([0, 0.4], 0.45), txt([1.6, 1.0], 'law', 'accent', 15)];
  return card([-2.6, -1.9, 2.6, 1.6], ...els, txt([0, -1.5], AT_TXT[k], 'given', 20));
}
P.push(defineProbe<{ ks: AtK[] }, number[]>({
  id: 'constraints.attach-operation/is-it-attach', concept: 'constraints.attach-operation', pattern: 'pick-picture', prompt: 'Pick every attach operation.', difficulty: 2,
  generate: (r) => {
    const na = r.pick([2, 3, 3]), att = r.shuffle(['grasp', 'tip', 'redund', 'lift'] as AtK[]).slice(0, na), ctl = r.shuffle(['pd', 'ct'] as AtK[]).slice(0, 4 - na);
    return { ks: r.shuffle([...att, ...ctl]) };
  },
  scene: () => scene2([-6.4, -2.6, 6.4, 2.6],
    rect(-5.8, -0.4, -4.4, 0.6, 'given', false), rect(-3.6, -0.4, -2.2, 0.6, 'given', false), seg([-4.4, 0.1], [-3.6, 0.1], 'accent', 3),
    txt([-4.0, 1.2], 'h(θ, x) = 0', 'accent', 15), txt([-4.0, -1.3], 'attach', 'given', 18),
    rect(1.6, -0.9, 5.0, 1.1, 'accent', false, 2.5), rect(2.6, -0.4, 4.0, 0.6, 'given', false), txt([3.3, 1.55], 'controller', 'accent', 14), txt([3.3, -1.5], 'control', 'given', 18),
    txt([0, 2.2], 'two build ways', 'fixed', 14)),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(atCard) }),
  truth: ({ ks }) => ks.map((k, j) => (isAttach(k) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ ks }) => [truthText([0, -2.2], ks.filter(isAttach).length === 3 ? 'three constraints h' : 'two constraints h', 18)],
  hints: ({ ks }) => [
    [box([-4.0, 1.2], 2.6, 0.6)],
    [note([0, 0.8], 'a constraint h?', 14)],
    [note([0, 0.1], 'new variables: attach', 14)],
    [note([0, -0.6], ks.some((k) => k === 'tip' || k === 'redund') ? 'not only grasps' : 'wrapper: control', 14)],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((j) => !isAttach(ks[j]!)), hint: () => [note([0, -2.2], 'a wrapper is control', 14)] },
    { test: (p, { ks }) => ks.some((k, j) => (k === 'tip' || k === 'redund') && !p.includes(j)), hint: () => [note([0, -2.2], 'attach is not only grasps', 14)] },
  ],
}));

// ═════════════ constraints.control-operation ═════════════
interface CoI { M: number; Mh: number }
P.push(defineProbe<CoI, number>({
  id: 'constraints.control-operation/seen-inertia', concept: 'constraints.control-operation', pattern: 'place-point', prompt: 'What inertia does the next level see?', difficulty: 2,
  generate: (r) => { const M = r.int(2, 6), k = r.pick([0, 1, 1, 2]); return { M, Mh: k === 0 ? 0 : k === 1 ? M : r.int(1, M - 1) }; },
  scene: ({ M, Mh }) => scene2([-0.8, -1.8, 8.8, 7.1], { k: 'numberline', from: 0, to: 8, step: 0.5, role: 'fixed' }, txt([8.5, -0.6], 'M̃', 'fixed', 16),
    rect(1.4, 1.9, 6.6, 3.5, 'given', false), txt([4, 2.7], `arm: M = ${M}`, 'given', 18),
    rect(0.8, 1.5, 7.2, 5.4, 'accent', false, 2.5), txt([4, 4.7], Mh === 0 ? 'controller: plain PD' : `controller cancels ${Mh}`, 'accent', 16), txt([4, 6.1], 'new robot', 'fixed', 14)),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, start: 8, display: 'numberline' }),
  truth: ({ M, Mh }) => M - Mh,
  reveal: ({ M, Mh }) => [truthPoint([M - Mh, 0], `M̃ = ${M - Mh}`)],
  hints: ({ M, Mh }) => [
    [box([4, 4.7], 5.8, 0.8)],
    [note([2.4, 0.95], 'cancelled part vanishes', 13)],
    [bracket(0, M, -1.2)],
    [note([6.2, 0.95], `${M} − ${Mh}`, 15)],
  ],
  misconceptions: [
    { test: (p, { M, Mh }) => Mh !== 0 && Mh !== M && Math.abs(p - Mh) < 0.1, hint: () => [note([4, -1.5], 'what is left over?', 14)] },
    { test: (p, { M, Mh }) => Mh > 0 && Math.abs(p - M) < 0.1, hint: () => [note([4, -1.5], 'cancelled inertia is hidden', 14)] },
  ],
}));

type Wrap = 'pd' | 'grav' | 'ct';
type Seen = 'all' | 'mc' | 'none';
const WRAP_LAW: Record<Wrap, string> = { pd: 'τ = −K_p e − K_v ė', grav: 'τ = N(θ) − K_p e − K_v ė', ct: 'τ = M a + Cθ̇ + N' };
const WRAP_NAME: Record<Wrap, string> = { pd: 'plain PD', grav: 'PD + gravity', ct: 'computed torque' };
const SEEN_TXT: Record<Seen, string> = { all: 'M, C, N', mc: 'M, C only', none: 'nothing: 0' };
const WRAP_SEEN: Record<Wrap, Seen> = { pd: 'all', grav: 'mc', ct: 'none' };
const WR_X = [-0.2, 0.6, 1.4];
P.push(defineProbe<{ wrap: Wrap; order: Seen[] }, number>({
  id: 'constraints.control-operation/what-remains', concept: 'constraints.control-operation', pattern: 'pick-picture', prompt: 'Which dynamics does the next level see?', difficulty: 3,
  generate: (r) => ({ wrap: r.pick(['pd', 'grav', 'ct'] as Wrap[]), order: perm(r, ['all', 'mc', 'none'] as Seen[]) }),
  scene: ({ wrap }) => scene2([-6.4, -3.0, 7.2, 3.0], rect(-2.6, -1.8, 2.6, -0.4, 'given', false), txt([-1.3, -1.1], 'arm:', 'given', 18),
    ...(['M', 'C', 'N'] as const).map((m, j) => txt([WR_X[j]!, -1.1], m, 'given', 20)),
    rect(-4.4, -2.4, 4.4, 2.2, 'accent', false, 2.5), txt([0, 1.4], WRAP_NAME[wrap], 'accent', 18), txt([0, 0.5], WRAP_LAW[wrap], 'accent', 18),
    arr([0, 2.2], [0, 2.9], 'fixed', undefined, 2)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(SEEN_TXT[k], 26)) }),
  truth: ({ wrap, order }) => at(order, WRAP_SEEN[wrap]),
  // cancelled symbols struck through; what is left travels up to the next level
  reveal: ({ wrap }) => {
    const gone = wrap === 'pd' ? [] : wrap === 'grav' ? [2] : [0, 1, 2], left = SEEN_TXT[WRAP_SEEN[wrap]] === 'nothing: 0' ? '0' : SEEN_TXT[WRAP_SEEN[wrap]];
    return [...gone.map((j) => seg([WR_X[j]! - 0.3, -1.35], [WR_X[j]! + 0.3, -0.85], 'truth', 3)),
      truthArrow([3.3, -1.1], [3.3, 2.7]), truthText([4.9, 2.5], `up: ${left}`, 17), truthText([0, -2.6], `sees ${SEEN_TXT[WRAP_SEEN[wrap]]}`, 18)];
  },
  hints: ({ wrap }) => [
    [box([0, 0.5], 7.4, 0.8)],
    [note([5.8, -0.4], 'cancelled ⇒ hidden', 13)],
    [note([5.8, -1.0], wrap === 'pd' ? 'cancels: none' : wrap === 'grav' ? 'cancels: N' : 'cancels: M, C, N', 13)],
    [note([5.8, -1.6], 'rest passes up', 13)],
  ],
  misconceptions: [
    { test: (p, { wrap, order }) => wrap === 'pd' && order[p] !== 'all', hint: () => [note([0, 2.6], 'PD cancels no dynamics', 14)] },
    { test: (p, { wrap, order }) => wrap === 'ct' && order[p] !== 'none', hint: () => [note([0, 2.6], 'it cancels all of them', 14)] },
    { test: (p, { wrap, order }) => wrap === 'grav' && order[p] !== 'mc', hint: () => [note([0, 2.6], 'only gravity N is cancelled', 14)] },
  ],
}));

// The controlled robot's inner wiring: the control law reads the commands from above (x_d, F_d) and the robot's
// own x and F fed back; it sends x_c, F_c down; the new robot reports the inner robot's own x and F up.
type Sig = 'xd' | 'Fd' | 'xc' | 'Fc' | 'x' | 'F' | 'xb' | 'Fb';
type WireQ = 'reads' | 'sends' | 'reports';
const SIG_TXT: Record<Sig, string> = { xd: 'x_d in', Fd: 'F_d in', xc: 'x_c down', Fc: 'F_c down', x: 'x up', F: 'F up', xb: 'x fed back', Fb: 'F fed back' };
const SIG_PTS: Record<Sig, V2[]> = {
  xd: [[-6.4, 0.5], [-3.4, 0.5]], Fd: [[-6.4, -0.5], [-3.4, -0.5]], xc: [[-0.8, 0.5], [0.8, 0.5]], Fc: [[-0.8, -0.5], [0.8, -0.5]],
  x: [[3.4, 0.5], [6.4, 0.5]], F: [[3.4, -0.5], [6.4, -0.5]], xb: [[4.2, 0.5], [4.2, 1.8], [-2.1, 1.8], [-2.1, 1.0]], Fb: [[4.8, -0.5], [4.8, -1.8], [-2.1, -1.8], [-2.1, -1.0]],
};
const WIRE_TRUTH: Record<WireQ, Sig[]> = { reads: ['xd', 'Fd', 'xb', 'Fb'], sends: ['xc', 'Fc'], reports: ['x', 'F'] };
const WIRE_Q: Record<WireQ, string> = { reads: 'Pick every signal the control law reads.', sends: 'Pick every signal the control law sends down.', reports: 'Pick every signal reported to the level above.' };
const sigEls = (k: Sig, role: Role, width: number): El2[] => {
  const pts = SIG_PTS[k], a = pts[pts.length - 2]!, b = pts[pts.length - 1]!;
  return [...(pts.length > 2 ? [poly(pts.slice(0, -1), role, width)] : []), arr(a, b, role, undefined, width)];
};
const wireBoxes = (labels = true): El2[] => [rect(-4.9, -2.4, 5.4, 2.4, 'fixed', false, 1.5), rect(-3.4, -1.0, -0.8, 1.0, 'given', false), rect(0.8, -1.0, 3.4, 1.0, 'given', false),
  ...(labels ? [txt([-2.1, 0.25], 'control', 'given', 15), txt([-2.1, -0.35], 'law', 'given', 15), txt([2.1, 0.25], 'robot', 'given', 15), txt([2.1, -0.35], 'M, C, N', 'given', 14)] : [])];
P.push(defineProbe<{ q: WireQ; sigs: Sig[] }, number[]>({
  id: 'constraints.control-operation/wire-loop', concept: 'constraints.control-operation', pattern: 'pick-picture', prompt: 'Pick every signal the control law reads.', difficulty: 2,
  promptFor: ({ q }) => WIRE_Q[q],
  generate: (r) => {
    const q = r.pick(['reads', 'reads', 'sends', 'reports'] as WireQ[]), t = WIRE_TRUTH[q];
    const others = r.shuffle((['xd', 'Fd', 'xc', 'Fc', 'x', 'F', 'xb', 'Fb'] as Sig[]).filter((k) => !t.includes(k))).slice(0, 6 - t.length);
    return { q, sigs: r.shuffle([...t, ...others]) };
  },
  scene: ({ q }) => scene2([-7.0, -3.2, 7.0, 3.4], ...wireBoxes(), txt([0.25, 2.85], 'controlled robot', 'fixed', 14),
    txt([-6.0, 2.85], 'from above', 'fixed', 13), txt([6.2, 2.85], 'to above', 'fixed', 13),
    ...(q === 'reads' ? [rect(-3.5, -1.1, -0.7, 1.1, 'accent', false, 3)] : q === 'sends' ? [rect(-3.5, -1.1, -0.7, 1.1, 'accent', false, 3)] : [rect(-4.95, -2.45, 5.45, 2.45, 'accent', false, 3)])),
  widget: ({ sigs }) => ({ k: 'pick', options: sigs.map((k) => card([-7.0, -3.4, 7.0, 2.6], ...wireBoxes(false),
    ...(Object.keys(SIG_PTS) as Sig[]).flatMap((j) => (j === k ? [] : sigEls(j, 'fixed', 1.2))), ...sigEls(k, 'accent', 5), txt([0, -3.0], SIG_TXT[k], 'given', 30))) }),
  truth: ({ q, sigs }) => WIRE_TRUTH[q].map((k) => sigs.indexOf(k)).sort((a, b) => a - b),
  reveal: ({ q }) => [...WIRE_TRUTH[q].flatMap((k) => sigEls(k, 'truth', 3.5)),
    truthText([0, -2.85], q === 'reads' ? 'wishes + feedback' : q === 'sends' ? 'commands down' : 'real x, F up', 17)],
  hints: ({ q }) => [
    [q === 'reports' ? ring([5.9, 0], 1.0) : ring([-2.1, 0], 1.6)],
    [note([0.25, -1.55], q === 'reads' ? 'wish and result' : q === 'sends' ? 'to the robot' : 'leaves the box', 14)],
    [note([0.25, -2.1], `${WIRE_TRUTH[q].length} signals`, 14)],
    [note([0.25, -2.65], q === 'reads' ? 'it must see x' : q === 'sends' ? 'x_c and F_c' : 'state passes through', 14)],
  ],
  misconceptions: [
    { test: (p, { q, sigs }) => q === 'reads' && !p.includes(sigs.indexOf('xb')), hint: () => [note([0, 3.05], 'feedback: it must see x', 14)] },
    { test: (p, { q, sigs }) => q === 'reports' && p.some((j) => sigs[j] === 'xd' || sigs[j] === 'xc'), hint: () => [note([0, 3.05], 'it reports the real state', 14)] },
    { test: (p, { q, sigs }) => q === 'sends' && p.some((j) => sigs[j] === 'xd' || sigs[j] === 'Fd'), hint: () => [note([0, 3.05], 'those come from above', 14)] },
  ],
}));

// A controlled robot reports the inner robot's real state, not the trajectory it was asked to follow.
interface RsI { x: number; xd: number }
const RS_Y = 1.0;
const cart = (x: number, role: Role, fill: boolean, dash = false): El2[] => [poly(rectPts(x - 0.6, RS_Y - 0.35, x + 0.6, RS_Y + 0.35), role, 2.5, dash, true, fill),
  circ([x - 0.35, RS_Y - 0.5], 0.14, role, fill, dash, 2), circ([x + 0.35, RS_Y - 0.5], 0.14, role, fill, dash, 2)];
P.push(defineProbe<RsI, number>({
  id: 'constraints.control-operation/reported-state', concept: 'constraints.control-operation', pattern: 'set-value', prompt: 'The top asks for x. Which value returns?', difficulty: 1,
  generate: (r) => { const x = r.int(4, 16) * 0.5; let xd = x; while (Math.abs(xd - x) < 1.5 || xd < 0.5 || xd > 9.5) xd = x + r.sign() * r.int(3, 6) * 0.5; return { x, xd }; },
  scene: ({ x, xd }) => scene2([-0.8, -1.8, 10.8, 6.0], { k: 'numberline', from: 0, to: 10, step: 0.5, role: 'fixed' },
    seg([0, RS_Y - 0.66], [10, RS_Y - 0.66], 'fixed', 2), ...cart(xd, 'accent', false, true), txt([xd, RS_Y + 0.7], 'x_d', 'accent', 15),
    ...cart(x, 'given', true), arr([xd + Math.sign(xd - x) * 0.65, RS_Y], [xd + Math.sign(xd - x) * 1.25, RS_Y], 'accent', undefined, 2),
    rect(1.6, 2.5, 8.4, 4.3, 'accent', false, 2.5), txt([5, 3.75], 'PD controller', 'accent', 15), txt([5, 3.05], 'wraps the cart', 'given', 14),
    arr([5, 4.3], [5, 5.2], 'given', undefined, 2), txt([6.0, 5.4], 'x = ?', 'given', 17), txt([2.6, 5.4], 'top level', 'fixed', 14)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ x }) => x,
  reveal: ({ x }) => [truthPoint([x, 0], `x = ${n(x)}`), truthArrow([x, RS_Y + 0.45], [x, 2.4]), truthText([7.6, 4.8], 'real x up', 16)],
  hints: ({ x }) => [
    [box([6.0, 5.4], 1.4, 0.6)],
    [note([5, 2.0], 'state passes up', 14)],
    [note([8.9, 2.0], 'x_d: a wish', 14)],
    [ring([x, RS_Y], 0.9)],
  ],
  misconceptions: [
    { test: (p, { xd }) => Math.abs(p - xd) < 0.3, hint: () => [note([5, -1.4], 'it reports the real state', 14)] },
  ],
}));

// ═════════════ constraints.hierarchical-controller ═════════════
// A state query climbs the stack (sensors → fingers → object → top); a force command flows back down
// (top → G⁺ at the attach level → Jᵀ at the fingers → motors). The seeded direction decides which is asked.
type HqDir = 'query' | 'command';
const HQ_TILES: Record<HqDir, string[]> = {
  query: ['read joint angles', 'finger tip poses', 'solve for object', 'top gets x'],
  command: ['top sends F_d', 'attach: G⁺F_d', 'fingers: Jᵀf', 'motors apply τ'],
};
const HQ_LEVELS = ['top level', 'attach: object', 'finger robots', 'joint sensors'];
P.push(defineProbe<{ dir: HqDir; shown: number[] }, number[]>({
  id: 'constraints.hierarchical-controller/state-query', concept: 'constraints.hierarchical-controller', pattern: 'order-steps', prompt: 'The top asks for x. Order the steps.', difficulty: 2,
  promptFor: ({ dir }) => (dir === 'query' ? 'The top asks for x. Order the steps.' : 'The top sends F_d. Order the steps.'),
  generate: (r) => ({ dir: r() < 0.5 ? 'query' : 'command', shown: scramble(r, 4) }),
  scene: ({ dir }) => scene2([-6.4, -3.6, 6.4, 4.6], ...stack([...HQ_LEVELS].reverse(), -2.2, -3.2, 4.2, 1.2, 0.5, [3], 'accent'),
    dir === 'query' ? arr([-2.2, 3.0], [-2.2, 3.7], 'accent', 'x = ?', 2.5) : arr([-2.2, 4.2], [-2.2, 3.2], 'accent', 'F_d', 2.5)),
  widget: ({ dir, shown }) => ({ k: 'order', tiles: shown.map((k) => HQ_TILES[dir][k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  reveal: ({ dir }) => HQ_TILES[dir].map((t, k) => truthText([3.8, dir === 'query' ? -2.6 + k * 1.7 : 2.5 - k * 1.7], `${k + 1}. ${t}`, 15)),
  hints: ({ dir }) => dir === 'query' ? [
    [ring([-2.2, 2.4], 0.9)],
    [nudge([1.2, -2.8], [1.2, 2.6], 'climbs up')],
    [note([3.8, -2.6], 'start: sensors', 14)],
    [note([3.8, 0.8], 'then h(θ, x) = 0', 14)],
  ] : [
    [ring([-2.2, 2.4], 0.9)],
    [nudge([1.2, 2.6], [1.2, -2.8], 'flows down')],
    [note([3.8, 2.5], 'start: the top', 14)],
    [note([3.8, -0.9], 'G⁺ before Jᵀ', 14)],
  ],
  misconceptions: [
    { test: (p, { dir, shown }) => dir === 'query' && shown[p[0]!] === 3, hint: () => [note([3.8, 3.6], 'nobody measures x directly', 14)] },
    { test: (p, { dir, shown }) => dir === 'command' && shown[p[0]!] === 3, hint: () => [note([3.8, 3.6], 'commands start at the top', 14)] },
    { test: (p, { dir, shown }) => dir === 'command' && p.indexOf(shown.indexOf(2)) < p.indexOf(shown.indexOf(1)), hint: () => [note([3.8, 3.6], 'contact forces come first', 14)] },
  ],
}));

// Velocities climb too: each fingertip rides on the block, v_tip = v + ω × r. With contacts at ±w the spin parts
// cancel in the average, so the block's velocity is the mean of the tip velocities (G⁺ᵀ for this symmetric grasp).
interface VuI { vx: number; vy: number; w: number }
const VU_W = 1.5;
const vuTips = (i: VuI): [V2, V2] => [[i.vx, cl(i.vy - VU_W * i.w)], [i.vx, cl(i.vy + VU_W * i.w)]];
P.push(defineProbe<VuI, V2>({
  id: 'constraints.hierarchical-controller/velocity-up', concept: 'constraints.hierarchical-controller', pattern: 'place-vector', prompt: 'Tip velocities known. Draw the block’s velocity.', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const i: VuI = { vx: r.pick([-1, -0.5, 0, 0.5, 1]), vy: r.pick([-1, -0.5, 0.5, 1, 1.5]), w: r.pick([-1, -2 / 3, -1 / 3, 1 / 3, 2 / 3, 1]) };
      const [l, rr] = vuTips(i);
      if (Math.abs(l[1]) <= 2.5 && Math.abs(rr[1]) <= 2.5 && Math.hypot(...l) > 0.4 && Math.hypot(...rr) > 0.4) return i;
    }
    return { vx: 0.5, vy: 1, w: 1 / 3 };
  },
  scene: (i) => {
    const [l, rr] = vuTips(i);
    return scene2([-5.2, -3.4, 5.2, 3.4], { k: 'grid', step: 0.5, role: 'fixed' },
      rect(-VU_W, -0.7, VU_W, 0.7, 'given', false), seg([-4.6, -1.2], [-3.0, -0.25], 'fixed', 5), seg([-3.0, -0.25], [-VU_W - 0.05, 0], 'fixed', 5), seg([4.6, -1.2], [3.0, -0.25], 'fixed', 5), seg([3.0, -0.25], [VU_W + 0.05, 0], 'fixed', 5),
      pt([0, 0], 'given', undefined, 5), arr([-VU_W, 0], addP([-VU_W, 0], l), 'accent', `v_l`, 3), arr([VU_W, 0], addP([VU_W, 0], rr), 'accent', `v_r`, 3),
      txt([-3.9, 2.9], `v_l = (${n(l[0])}, ${n(l[1])})`, 'accent', 14), txt([3.9, 2.9], `v_r = (${n(rr[0])}, ${n(rr[1])})`, 'accent', 14), txt([0, -1.1], 'block', 'fixed', 13));
  },
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: (i) => [i.vx, i.vy],
  reveal: (i) => [truthArrow([0, 0], [i.vx, i.vy], `(${n(i.vx)}, ${n(i.vy)})`), ...spin([0, 0], i.w, 'truth', 1.0), truthText([0, -2.9], 'mean of tips', 16)],
  hints: (i) => {
    const [l, rr] = vuTips(i);
    return [
      [ring(addP([-VU_W, 0], l), 0.4), ring(addP([VU_W, 0], rr), 0.4)],
      [note([0, -1.9], 'tips ride along', 14)],
      [arr([0, 0], l, 'hint', undefined, 2), arr([0, 0], rr, 'hint', undefined, 2), note([0, -2.4], 'spin parts cancel', 14)],
      [seg(l, rr, 'hint', 2, true), note(addP(rr, [0.9, 0]), 'halfway along', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.w !== 0 && vuTips(i).some((t) => Math.abs(p[0] - t[0]) < 0.1 && Math.abs(p[1] - t[1]) < 0.1), hint: () => [note([0, 3.2], 'average both tips', 14)] },
    { test: (p, i) => Math.abs(p[0] - 2 * i.vx) < 0.1 && Math.abs(p[1] - 2 * i.vy) < 0.1, hint: () => [note([0, 3.2], 'average, not the sum', 14)] },
  ],
}));

type Lvl = 'above' | 'below' | 'every';
const LVL_TXT: Record<Lvl, string> = { above: 'all above', below: 'just below', every: 'every level' };
const HC_X = (j: number) => -5.6 + j * 2.8;
const hcRow = (lv: readonly string[], k: number): El2[] => lv.flatMap((t, j): El2[] => [rect(HC_X(j) - 1.15, -0.65, HC_X(j) + 1.15, 0.85, j === k ? 'accent' : 'given', false, j === k ? 3 : 2), txt([HC_X(j), 0.1], t, j === k ? 'accent' : 'given', 15),
  ...(j > 0 ? [arr([HC_X(j - 1) + 1.15, 0.1], [HC_X(j) - 1.15, 0.1], 'fixed', undefined, 1.5)] : [])]);
function hcLevels(k: number): string[] { const base = ['fingers', 'attach 1', 'attach 2', 'top']; return [...base.slice(0, k), 'controller', ...base.slice(k)]; }
/** Every level above the inserted controller works with the robot it returns (attach builds on it, and so on up). */
const hcAbove = (k: number) => [0, 1, 2, 3, 4].filter((j) => j > k);
P.push(defineProbe<{ k: number; order: Lvl[] }, number>({
  id: 'constraints.hierarchical-controller/inserted-controller', concept: 'constraints.hierarchical-controller', pattern: 'pick-picture', prompt: 'Who sees simplified dynamics?', difficulty: 3,
  generate: (r) => ({ k: r.pick([1, 2, 3]), order: perm(r, ['above', 'below', 'every'] as Lvl[]) }),
  scene: ({ k }) => scene2([-7.4, -2.6, 7.4, 2.8], ...hcRow(hcLevels(k), k), txt([HC_X(k), 1.75], 'inserted', 'accent', 14), arr([-6.6, -1.9], [6.6, -1.9], 'fixed', 'up the hierarchy', 1.5)),
  widget: ({ k, order }) => ({ k: 'choice', options: order.map((o) => {
    const hl = o === 'above' ? hcAbove(k) : o === 'below' ? [k - 1] : [0, 1, 2, 3, 4].filter((j) => j !== k);
    const bx = (j: number) => -4.0 + j * 2.0;
    return card([-5.0, -1.7, 5.0, 1.3], ...[0, 1, 2, 3, 4].flatMap((j): El2[] => [rect(bx(j) - 0.7, -0.1, bx(j) + 0.7, 1.0, j === k ? 'fixed' : hl.includes(j) ? 'accent' : 'given', j === k, hl.includes(j) ? 3.5 : 2),
      ...(j > 0 ? [arr([bx(j - 1) + 0.7, 0.45], [bx(j) - 0.7, 0.45], 'fixed', undefined, 1.5)] : [])]), txt([0, -1.0], LVL_TXT[o], 'given', 26));
  }) }),
  truth: ({ order }) => at(order, 'above'),
  reveal: ({ k }) => [...hcAbove(k).map((j) => rect(HC_X(j) - 1.25, -0.75, HC_X(j) + 1.25, 0.95, 'truth', false, 3.5)), truthText([HC_X(k + 1), 1.75], 'sees it', 16),
    ...(k < 3 ? [truthText([HC_X(4), 1.75], 'sees it too', 14)] : [])],
  hints: ({ k }) => [
    [ring([HC_X(k), 0.1], 1.4)],
    [nudge([HC_X(k), -1.1], [HC_X(k + 1), -1.1], 'returns a robot')],
    [note([HC_X(k - 1), -1.35], 'raw dynamics', 13)],
    [note([HC_X(k + 1), 2.3], 'built on it', 13), ...(k < 3 ? [nudge([HC_X(k + 1) + 1.2, 1.4], [HC_X(4) - 1.2, 1.4])] : [])],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'below', hint: () => [note([0, 2.4], 'below is uncontrolled', 14)] },
    { test: (p, { order }) => order[p] === 'every', hint: () => [note([0, 2.4], 'below sits the raw robot', 14)] },
  ],
}));

// ═════════════ constraints.biological-motor-hierarchy ═════════════
type Bio = 'spinal' | 'brainstem' | 'cortex';
const BIO_TXT: Record<Bio, string> = { spinal: 'spinal reflex', brainstem: 'brainstem, cerebellum', cortex: 'motor cortex' };
const BIO_Y: Record<Bio, number> = { spinal: -0.6, brainstem: 1.2, cortex: 2.6 };
function body(hl: Bio | null, s = 1, hlRole: Role = 'accent'): El2[] {
  const out: El2[] = [circ([0, 2.6 * s], 0.9 * s, 'given', false, false, 2), seg([0, 1.7 * s], [0, -1.2 * s], 'given', 3),
    seg([0, -1.2 * s], [2.6 * s, -1.9 * s], 'given', 2), pt([2.6 * s, -1.9 * s], 'given', undefined, 6)];
  for (const b of ['spinal', 'brainstem', 'cortex'] as Bio[]) {
    const y = BIO_Y[b] * s, on = hl === b;
    out.push(poly([[2.6 * s, -1.9 * s], [0.25 * s, y]], on ? hlRole : 'fixed', on ? 3.5 : 1.2, !on));
  }
  return out;
}
type BioTask = 'bump' | 'plan' | 'drift';
const BIO_FOR: Record<BioTask, Bio> = { bump: 'spinal', drift: 'brainstem', plan: 'cortex' };
P.push(defineProbe<{ task: BioTask; order: Bio[] }, number>({
  id: 'constraints.biological-motor-hierarchy/first-response', concept: 'constraints.biological-motor-hierarchy', pattern: 'pick-picture', prompt: 'Which loop handles this first?', difficulty: 1,
  promptFor: ({ task }) => (task === 'bump' ? 'A finger is bumped. Which loop reacts first?' : task === 'drift' ? 'The pinch drifts slowly. Which level corrects it?' : 'A new pinch is planned. Which level decides?'),
  generate: (r) => { const x = r(); return { task: x < 0.45 ? 'bump' : x < 0.75 ? 'drift' : 'plan', order: perm(r, ['spinal', 'brainstem', 'cortex'] as Bio[]) }; },
  scene: ({ task }) => scene2([-6.4, -3.0, 6.4, 3.8], ...body(null, 1), txt([-1.6, 2.6], 'cortex', 'fixed', 14), txt([-1.8, 1.2], 'brainstem', 'fixed', 14), txt([-1.6, -0.6], 'spinal cord', 'fixed', 14),
    task === 'bump' ? arr([4.2, -1.0], [2.8, -1.8], 'accent', 'bump', 3) : task === 'drift' ? arr([2.9, -2.4], [4.3, -2.4], 'accent', 'slow drift', 3) : txt([3.8, 2.8], 'plan a pinch', 'accent', 18)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((b) => card([-2.8, -2.8, 3.4, 4.0], ...body(b, 0.9), txt([0.3, -2.45], BIO_TXT[b], 'given', 22))) }),
  truth: ({ task, order }) => at(order, BIO_FOR[task]),
  reveal: ({ task }) => [poly([[2.6, -1.9], [0.25, BIO_Y[BIO_FOR[task]]]], 'truth', 4), truthText([3.8, 1.6], task === 'bump' ? '≈ 30 ms loop' : task === 'drift' ? 'corrects, coordinates' : 'slow, whole pinch', 16)],
  hints: ({ task }) => [
    [ring([2.6, -1.9], 0.5)],
    [note([3.8, 0.6], task === 'bump' ? 'shortest path wins' : task === 'drift' ? 'no new plan' : 'plans: top level', 14)],
    [note([3.8, 0.0], 'reflex ≈ 30 ms', 14)],
    [note([3.8, -0.6], task === 'drift' ? 'middle: coordinates' : 'cortex ≈ 100–200 ms', 14)],
  ],
  misconceptions: [
    { test: (p, { task, order }) => task === 'bump' && order[p] === 'cortex', hint: () => [note([0, -2.6], 'the cortex is too slow', 14)] },
    { test: (p, { task, order }) => task === 'plan' && order[p] === 'spinal', hint: () => [note([0, -2.6], 'reflexes do not plan', 14)] },
    { test: (p, { task, order }) => task === 'drift' && order[p] === 'spinal', hint: () => [note([0, -2.6], 'reflexes act per finger', 14)] },
    { test: (p, { task, order }) => task === 'drift' && order[p] === 'cortex', hint: () => [note([0, -2.6], 'no new plan is needed', 14)] },
  ],
}));

// Each level treats the fingers differently: a reflex loop per finger, brainstem and cerebellum coordinating
// both, the cortex treating the pair as one pincer for a task.
type BioCtl = 'one' | 'both' | 'pincer';
const BIOCTL_TXT: Record<BioCtl, string> = { one: 'one finger', both: 'both, coordinated', pincer: 'pincer picks' };
const BIOCTL_FOR: Record<Bio, BioCtl> = { spinal: 'one', brainstem: 'both', cortex: 'pincer' };
function handPic(k: BioCtl, role: Role = 'accent'): El2[] {
  const f1: V2[] = [[-1.2, -1.0], [-1.0, 0.2], [-0.25, 0.9]], f2: V2[] = [[1.2, -1.0], [1.0, 0.2], [0.25, 0.9]];
  return [rect(-1.6, -1.5, 1.6, -1.0, 'given', true),
    armE(f1, k === 'pincer' ? 'given' : role, { width: k === 'pincer' ? 6 : 8 }), armE(f2, k === 'one' || k === 'pincer' ? 'given' : role, { width: k === 'pincer' ? 6 : 8 }),
    ...(k === 'both' ? [seg([-1.0, 0.2], [1.0, 0.2], role, 2.5, true)] : []),
    ...(k === 'pincer' ? [circ([0, 1.05], 0.22, 'given', true), poly([[-1.9, -1.7], [1.9, -1.7], [1.9, 1.5], [-1.9, 1.5]], role, 3, false, true)] : [])];
}
P.push(defineProbe<{ lvl: Bio; order: BioCtl[] }, number>({
  id: 'constraints.biological-motor-hierarchy/what-level-controls', concept: 'constraints.biological-motor-hierarchy', pattern: 'pick-picture', prompt: 'What does the highlighted level control?', difficulty: 2,
  generate: (r) => ({ lvl: r.pick(['spinal', 'brainstem', 'cortex'] as Bio[]), order: perm(r, ['one', 'both', 'pincer'] as BioCtl[]) }),
  scene: ({ lvl }) => scene2([-6.4, -3.0, 6.4, 3.8], ...body(lvl, 1), txt([-1.6, 2.6], 'cortex', lvl === 'cortex' ? 'accent' : 'fixed', 14), txt([-1.8, 1.2], 'brainstem', lvl === 'brainstem' ? 'accent' : 'fixed', 14),
    txt([-1.6, -0.6], 'spinal cord', lvl === 'spinal' ? 'accent' : 'fixed', 14), txt([4.4, 2.8], 'two fingers', 'given', 15), txt([4.4, 2.2], 'forefinger, thumb', 'fixed', 13)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => card([-2.6, -2.5, 2.6, 1.9], ...handPic(k), txt([0, -2.1], BIOCTL_TXT[k], 'given', 22))) }),
  truth: ({ lvl, order }) => at(order, BIOCTL_FOR[lvl]),
  reveal: ({ lvl }) => [poly([[2.6, -1.9], [0.25, BIO_Y[lvl]]], 'truth', 4),
    truthText([4.4, 1.2], lvl === 'spinal' ? 'loop per finger' : lvl === 'brainstem' ? 'coordinates both' : 'pair as pincer', 17)],
  hints: ({ lvl }) => [
    [ring([0.25, BIO_Y[lvl]], 0.5)],
    [note([4.4, 0.6], 'higher: bigger unit', 14)],
    [note([4.4, 0.0], lvl === 'cortex' ? 'top: whole tasks' : lvl === 'spinal' ? 'lowest: local' : 'middle level', 14)],
    [note([4.4, -0.6], lvl === 'spinal' ? 'one reflex each' : lvl === 'brainstem' ? 'links the two' : 'one tool, a task', 14)],
  ],
  misconceptions: [
    { test: (p, { lvl, order }) => lvl === 'spinal' && order[p] !== 'one', hint: () => [note([0, -2.6], 'reflex loops: one finger', 14)] },
    { test: (p, { lvl, order }) => lvl === 'cortex' && order[p] !== 'pincer', hint: () => [note([0, -2.6], 'the cortex plans tasks', 14)] },
    { test: (p, { lvl, order }) => lvl === 'brainstem' && order[p] === 'pincer', hint: () => [note([0, -2.6], 'coordinates, does not plan', 14)] },
    { test: (p, { lvl, order }) => lvl === 'brainstem' && order[p] === 'one', hint: () => [note([0, -2.6], 'it links both fingers', 14)] },
  ],
}));

// The finger hierarchy is built with the same two operations: muscles and joints are the robots, a spinal loop
// (muscle stiffness, like a PD loop) wraps each finger, the two are attached into a pincer composite, and the
// higher levels wrap that.
type BLv = 'muscles' | 'spinal' | 'pincer' | 'brain' | 'cortex';
type BOp = 'control' | 'attach' | 'plain';
const BLV_OP: Record<BLv, BOp> = { muscles: 'plain', spinal: 'control', pincer: 'attach', brain: 'control', cortex: 'control' };
const BOP_TXT: Record<BOp, string> = { control: 'control', attach: 'attach', plain: 'plain robot' };
const BLV_ROWS: BLv[] = ['muscles', 'spinal', 'pincer', 'brain', 'cortex'];
const BLV_Y = (l: BLv) => -3.0 + BLV_ROWS.indexOf(l) * 1.3;
function bioStack(hl: BLv | null, role: Role = 'accent'): El2[] {
  const out: El2[] = [];
  const bx = (x0: number, x1: number, l: BLv, t: string, dbl = false): El2[] => {
    const y = BLV_Y(l), on = hl === l, r0: Role = on ? role : 'given';
    return [rect(x0, y, x1, y + 0.8, r0, false, on ? 3.5 : 2), ...(dbl ? [rect(x0 + 0.12, y + 0.12, x1 - 0.12, y + 0.68, r0, false, 1.2)] : []), txt([(x0 + x1) / 2, y + 0.4], t, r0, 13)];
  };
  for (const sg of [-1, 1]) {
    out.push(...bx(sg < 0 ? -3.2 : 0.4, sg < 0 ? -0.4 : 3.2, 'muscles', sg < 0 ? 'forefinger' : 'thumb'),
      ...bx(sg < 0 ? -3.2 : 0.4, sg < 0 ? -0.4 : 3.2, 'spinal', 'spinal reflex', true),
      seg([sg * 1.8, BLV_Y('muscles') + 0.8], [sg * 1.8, BLV_Y('spinal')], 'fixed', 1.5), seg([sg * 1.8, BLV_Y('spinal') + 0.8], [sg * 1.8, BLV_Y('pincer')], 'fixed', 1.5));
  }
  out.push(...bx(-3.2, 3.2, 'pincer', 'pincer composite'), ...bx(-3.2, 3.2, 'brain', 'brainstem, cerebellum', true), ...bx(-3.2, 3.2, 'cortex', 'cortex', true),
    seg([0, BLV_Y('pincer') + 0.8], [0, BLV_Y('brain')], 'fixed', 1.5), seg([0, BLV_Y('brain') + 0.8], [0, BLV_Y('cortex')], 'fixed', 1.5));
  return out;
}
function opCard(k: BOp): Scene2 {
  const els: El2[] = k === 'control' ? [rect(-1.3, -0.5, 1.3, 1.5, 'accent', false, 3), rect(-0.7, -0.2, 0.7, 0.6, 'given', false), txt([0, 1.1], 'controller', 'accent', 13)]
    : k === 'attach' ? [rect(-1.9, -0.4, -0.3, 0.3, 'given', false), rect(0.3, -0.4, 1.9, 0.3, 'given', false), rect(-1.9, 0.9, 1.9, 1.5, 'accent', false, 3),
      seg([-1.1, 0.3], [-1.1, 0.9], 'accent', 2.5), seg([1.1, 0.3], [1.1, 0.9], 'accent', 2.5)]
    : [rect(-0.8, 0.0, 0.8, 0.9, 'given', false)];
  return card([-2.4, -1.6, 2.4, 1.8], ...els, txt([0, -1.15], BOP_TXT[k], 'given', 22));
}
P.push(defineProbe<{ lv: BLv; order: BOp[] }, number>({
  id: 'constraints.biological-motor-hierarchy/which-operation', concept: 'constraints.biological-motor-hierarchy', pattern: 'pick-picture', prompt: 'Which operation builds the highlighted level?', difficulty: 2,
  generate: (r) => ({ lv: r.pick(['muscles', 'muscles', 'spinal', 'pincer', 'pincer', 'brain', 'cortex'] as BLv[]), order: perm(r, ['control', 'attach', 'plain'] as BOp[]) }),
  scene: ({ lv }) => scene2([-6.4, -3.4, 6.4, 3.6], ...bioStack(lv), txt([5.0, 3.0], 'double box:', 'fixed', 13), txt([5.0, 2.5], 'a controller', 'fixed', 13)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(opCard) }),
  truth: ({ lv, order }) => at(order, BLV_OP[lv]),
  reveal: ({ lv }) => [rect(-3.35, BLV_Y(lv) - 0.15, 3.35, BLV_Y(lv) + 0.95, 'truth', false, 3),
    truthText([4.9, BLV_Y(lv) + 0.4], lv === 'muscles' ? 'the robots' : lv === 'spinal' ? 'stiffness ≈ PD' : lv === 'pincer' ? 'two joined' : 'wraps one robot', 15)],
  hints: ({ lv }) => {
    const y = BLV_Y(lv), below = lv === 'muscles' ? [] : lv === 'spinal' ? [[-1.8, y - 0.5], [1.8, y - 0.5]] as V2[] : lv === 'pincer' ? [[-1.8, y - 0.5], [1.8, y - 0.5]] as V2[] : [[0, y - 0.5]] as V2[];
    return [
      [ring([-4.0, y + 0.4], 0.45)],
      [note([-5.0, y + 0.4], 'what feeds it?', 13)],
      [...(below.length ? below.map((b) => nudge(b, [b[0], y + 0.05])) : [note([4.9, y - 0.2], 'nothing below', 13)])],
      [note([4.9, y + 0.4], lv === 'muscles' ? 'no operation' : lv === 'pincer' ? 'two into one' : lv === 'spinal' ? 'one each, wrapped' : 'one in, wrapped', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { lv, order }) => lv === 'pincer' && order[p] === 'control', hint: () => [note([0, 3.25], 'two fingers become one', 14)] },
    { test: (p, { lv, order }) => lv !== 'pincer' && lv !== 'muscles' && order[p] === 'attach', hint: () => [note([0, 3.25], 'one robot in, wrapped', 14)] },
    { test: (p, { lv, order }) => lv === 'muscles' && order[p] !== 'plain', hint: () => [note([0, 3.25], 'these are the robots', 14)] },
  ],
}));

// ═════════════ constraints.two-finger-hierarchy ═════════════
const TF_LAYERS = ['box computed torque', 'attach to box', 'finger feedforward', 'finger PD loops'];
const TF_Y = (k: number) => -3.0 + (3 - k) * 1.55 + 0.5;
P.push(defineProbe<{ fast: boolean; order: number[] }, number>({
  id: 'constraints.two-finger-hierarchy/reject-bump', concept: 'constraints.two-finger-hierarchy', pattern: 'pick-picture', prompt: 'Which layer handles the disturbance?', difficulty: 2,
  promptFor: ({ fast }) => (fast ? 'A quick bump hits one finger. Which layer?' : 'The box drifts slowly off path. Which layer?'),
  generate: (r) => ({ fast: r() < 0.65, order: perm(r, [0, 2, 3]) }),
  scene: ({ fast }) => scene2([-7.4, -3.4, 7.4, 3.6], ...stack([...TF_LAYERS].reverse(), -3.4, -3.0, 5.0, 1.0, 0.55, []),
    txt([-3.4, 3.3], 'top', 'fixed', 13), ...twoFingerBlock([4.2, 0.6], 0.65),
    fast ? arr([6.8, -1.4], [6.0, -0.4], 'accent', 'quick bump', 3) : arr([3.0, 2.0], [4.8, 2.0], 'accent', 'slow drift', 3),
    txt([4.2, -2.6], fast ? '≈ 1 kHz shake' : '≈ 0.5 Hz error', 'accent', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => textCard(TF_LAYERS[k]!, 24)) }),
  truth: ({ fast, order }) => at(order, fast ? 3 : 0),
  reveal: ({ fast }) => [rect(-5.9, TF_Y(fast ? 3 : 0) - 0.5, -0.9, TF_Y(fast ? 3 : 0) + 0.5, 'truth', false, 3.5), truthText([0.6, TF_Y(fast ? 3 : 0)], fast ? 'fastest' : 'box level', 15)],
  hints: ({ fast }) => [
    [ring(fast ? [6.0, -0.4] : [4.2, 0.6], 0.7)],
    [note([1.4, -2.0], fast ? 'fast ⇒ low layer' : 'box error ⇒ top', 13)],
    [note([1.4, -2.6], 'low = fast, local', 13)],
    [note([1.4, 3.0], 'high = slow, global', 13)],
  ],
  misconceptions: [
    { test: (p, { fast, order }) => fast && order[p] !== 3, hint: () => [note([1.4, 2.3], 'upper layers are too slow', 14)] },
    { test: (p, { fast, order }) => !fast && order[p] !== 0, hint: () => [note([1.4, 2.3], 'finger loops never see x', 14)] },
  ],
}));

P.push(defineProbe<{ shown: number[] }, number[]>({
  id: 'constraints.two-finger-hierarchy/order-layers', concept: 'constraints.two-finger-hierarchy', pattern: 'order-steps', prompt: 'Order the layers from box down to motors.', difficulty: 2,
  generate: (r) => ({ shown: scramble(r, 4) }),
  scene: () => scene2([-6.4, -3.4, 6.4, 3.4], ...twoFingerBlock([0, 0.6]), arr([0, 1.3], [0, 2.6], 'accent', 'x_d box', 3), txt([0, -2.8], 'motors', 'fixed', 14), arr([-3.6, -2.0], [-3.6, -2.6], 'fixed'), arr([3.6, -2.0], [3.6, -2.6], 'fixed')),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => TF_LAYERS[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  reveal: () => TF_LAYERS.map((t, k) => truthText([4.6, 2.4 - k * 1.3], `${k + 1}. ${t}`, 14)),
  hints: () => [
    [ring([0, 2.0], 0.6)],
    [nudge([5.6, 2.6], [5.6, -2.6], 'downward')],
    [note([4.6, -1.6], 'PD sits lowest', 13)],
    [note([4.6, 2.4], 'top: box error', 13)],
  ],
  misconceptions: [{ test: (p, { shown }) => shown[p[0]!] !== 0, hint: () => [note([0, 3.0], 'the box command comes first', 14)] }],
}));

// Fig 6.15 as five layers (top → bottom). The Cartesian feedforward cancels the attached fingers' dynamics, so
// every level above it sees two pure force sources; attaching those to the box leaves only the box's dynamics.
const TF5 = ['box computed torque', 'attach to box', 'Cartesian feedforward', 'attach fingers', 'finger PD loops'];
const TF5_Y = (k: number, y0: number, h: number, gap: number) => y0 + (4 - k) * (h + gap);
/** The five-layer stack at x (centre), bottom y0; the feedforward slot (k = 2) drawn on/off/absent. */
function tf5Stack(x: number, y0: number, w: number, h: number, gap: number, ff: 'on' | 'off' | 'absent', size = 14): El2[] {
  const out: El2[] = [];
  TF5.forEach((t, k) => {
    const y = TF5_Y(k, y0, h, gap), isFF = k === 2, role: Role = isFF && ff !== 'absent' ? 'accent' : 'given';
    if (isFF && ff === 'absent') out.push(poly(rectPts(x - w / 2, y, x + w / 2, y + h), 'fixed', 1.5, true, true), txt([x, y + h / 2], 'no feedforward', 'fixed', size));
    else out.push(rect(x - w / 2, y, x + w / 2, y + h, role, false, isFF ? 3 : 2), txt([x - (isFF && ff !== 'absent' ? 0.5 : 0), y + h / 2], t, role, size));
    if (isFF && ff !== 'absent') {
      const sx = x + w / 2 - 0.55, on = ff === 'on';
      out.push(poly(rectPts(sx - 0.38, y + h / 2 - 0.17, sx + 0.38, y + h / 2 + 0.17), on ? 'accent' : 'fixed', 2, false, true, on),
        circ([sx + (on ? 0.2 : -0.2), y + h / 2], 0.14, on ? 'given' : 'fixed', true), txt([sx, y + h + 0.25], on ? 'on' : 'off', on ? 'accent' : 'fixed', 13));
    }
    if (k < 4) out.push(seg([x, y], [x, y - gap], 'fixed', 1.5));
  });
  return out;
}
type SeenF = 'mcn' | 'forces' | 'none';
const SEENF_TXT: Record<SeenF, string> = { mcn: 'finger M, C, N', forces: 'two force sources', none: 'nothing at all' };
function seenCard(k: SeenF): Scene2 {
  const L: V2[] = [[-1.9, -1.1], [-1.4, 0.1], [-0.6, 0.6]], R: V2[] = [[1.9, -1.1], [1.4, 0.1], [0.6, 0.6]];
  const els: El2[] = k === 'mcn' ? [armE(L, 'accent', { width: 7 }), armE(R, 'accent', { width: 7 }), txt([0, -0.4], 'M, C, N', 'accent', 16)]
    : k === 'forces' ? [armE(L, 'fixed', { width: 3, opacity: 0.35 }), armE(R, 'fixed', { width: 3, opacity: 0.35 }), arr([-1.5, 0.6], [-0.6, 0.6], 'accent', undefined, 4), arr([1.5, 0.6], [0.6, 0.6], 'accent', undefined, 4)]
    : [poly(rectPts(-1.4, -0.9, 1.4, 1.0), 'fixed', 2, true, true)];
  return card([-2.4, -1.9, 2.4, 1.4], ...els, txt([0, -1.55], SEENF_TXT[k], 'given', 20));
}
P.push(defineProbe<{ ff: boolean; order: SeenF[] }, number>({
  id: 'constraints.two-finger-hierarchy/box-sees', concept: 'constraints.two-finger-hierarchy', pattern: 'pick-picture', prompt: 'To the upper levels, the fingers look like?', difficulty: 2,
  generate: (r) => ({ ff: r() < 0.5, order: perm(r, ['mcn', 'forces', 'none'] as SeenF[]) }),
  scene: ({ ff }) => scene2([-7.0, -3.4, 7.0, 3.6], ...tf5Stack(-2.8, -3.1, 5.6, 0.95, 0.42, ff ? 'on' : 'absent'),
    ...twoFingerBlock([3.9, 0.2], 0.8), txt([3.9, 2.4], 'upper levels', 'fixed', 14), arr([0.2, 2.5], [2.5, 2.5], 'fixed', undefined, 1.5)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(seenCard) }),
  truth: ({ ff, order }) => at(order, ff ? 'forces' : 'mcn'),
  reveal: ({ ff }) => ff ? [truthArrow([1.7, 0.2], [3.0, 0.2]), truthArrow([6.1, 0.2], [4.8, 0.2]), truthText([3.9, -2.9], 'force sources', 17)]
    : [armE([[3.9 - 2.88, 0.2 - 2.08], [3.9 - 2.08, 0.2 - 0.48], [3.9 - 0.72, 0.2]], 'truth', { width: 4 }), armE([[3.9 + 2.88, 0.2 - 2.08], [3.9 + 2.08, 0.2 - 0.48], [3.9 + 0.72, 0.2]], 'truth', { width: 4 }), truthText([3.9, -2.9], 'M, C, N pass up', 17)],
  hints: ({ ff }) => {
    const y = TF5_Y(2, -3.1, 0.95, 0.42) + 0.475;
    return [
      [box([-2.8, y], 5.9, 1.2)],
      [note([3.9, 3.2], 'cancels finger dynamics?', 14)],
      [note([3.9, -2.2], ff ? 'feedforward: yes' : 'no layer cancels', 14)],
      [note([3.9, -2.8], ff ? 'only forces remain' : 'dynamics pass up', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ff, order }) => ff && order[p] === 'mcn', hint: () => [note([0, 3.3], 'feedforward hides the dynamics', 14)] },
    { test: (p, { ff, order }) => !ff && order[p] === 'forces', hint: () => [note([0, 3.3], 'nothing cancels them here', 14)] },
    { test: (p, { order }) => order[p] === 'none', hint: () => [note([0, 3.3], 'something always passes up', 14)] },
  ],
}));

// The number: with the feedforward on, the top computed torque sees only the box's mass; off, attaching the
// fingers adds their tip masses (G = I, so the masses just add).
interface TopMI { ml: number; mr: number; mb: number; on: boolean }
const tsTruth = (i: TopMI) => (i.on ? i.mb : i.mb + i.ml + i.mr);
P.push(defineProbe<TopMI, number>({
  id: 'constraints.two-finger-hierarchy/top-sees-mass', concept: 'constraints.two-finger-hierarchy', pattern: 'set-value', prompt: 'What mass does the top layer see?', difficulty: 3,
  generate: (r) => ({ ml: r.int(1, 4), mr: r.int(1, 4), mb: r.int(1, 6), on: r() < 0.5 }),
  scene: (i) => scene2([-0.8, -2.0, 16.2, 8.6], { k: 'numberline', from: 0, to: 15, step: 1, role: 'fixed' }, txt([15.6, -0.6], 'M̃', 'fixed', 16),
    ...tf5Stack(3.7, 1.3, 6.6, 0.95, 0.42, i.on ? 'on' : 'off', 14),
    ...twoFingerBlock([12.0, 4.4], 1.0), txt([12.0, 4.4], `m_b = ${i.mb}`, 'given', 15),
    txt([9.6, 5.3], `m_l = ${i.ml}`, 'accent', 15), txt([14.4, 5.3], `m_r = ${i.mr}`, 'accent', 15), txt([12.0, 7.6], 'tip masses: G = I', 'fixed', 13)),
  widget: () => ({ k: 'value', min: 0, max: 15, step: 1, start: 0, display: 'numberline' }),
  truth: tsTruth,
  reveal: (i) => [truthPoint([tsTruth(i), 0], `M̃ = ${tsTruth(i)}`), truthText([12.0, 1.3], i.on ? 'box only' : 'box + fingers', 18)],
  hints: (i) => {
    const y = TF5_Y(2, 1.3, 0.95, 0.42) + 0.475;
    return [
      [box([3.7, y], 6.9, 1.2)],
      [note([12.0, 2.6], 'cancelled ⇒ hidden', 14)],
      [bracket(i.mb, i.mb + i.ml + i.mr, -1.2)],
      [note([12.0, 2.0], i.on ? 'fingers: pure forces' : 'attach adds tips', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.on && p === i.mb + i.ml + i.mr, hint: () => [note([7.5, -1.6], 'feedforward cancelled the fingers', 14)] },
    { test: (p, i) => !i.on && p === i.mb, hint: () => [note([7.5, -1.6], 'nothing cancels finger mass', 14)] },
    { test: (p, i) => p === i.ml + i.mr && i.ml + i.mr !== tsTruth(i), hint: () => [note([7.5, -1.6], 'the box mass stays', 14)] },
  ],
}));

// The hierarchy lets the nonlinear compensation run on several processors: side by side, a round of all three
// layers takes as long as the slowest; queued on one chip, the times add.
interface PlI { t: number[]; one: boolean }
const plTruth = (i: PlI) => cl(i.one ? i.t.reduce((a, b) => a + b, 0) : Math.max(...i.t));
const PL_NAMES = ['box CT', 'feedforward', 'finger PD'];
const PL_X = [0.5, 1.5, 2.5];
P.push(defineProbe<PlI, number>({
  id: 'constraints.two-finger-hierarchy/parallel-layers', concept: 'constraints.two-finger-hierarchy', pattern: 'set-value', prompt: 'How long until all three layers finish?', difficulty: 2,
  generate: (r) => { let t = [r.int(2, 10), r.int(2, 10), r.int(2, 10)]; while (new Set(t).size < 3) t = [r.int(2, 10), r.int(2, 10), r.int(2, 10)]; return { t: t.map((x) => x / 10), one: r() < 0.5 }; },
  scene: (i) => scene2([-0.35, -0.75, 3.45, 3.55], { k: 'numberline', from: 0, to: 3, step: 0.1, role: 'fixed' }, txt([3.25, -0.2], 'ms', 'fixed', 14),
    ...PL_X.flatMap((x, k): El2[] => [rect(x - 0.45, 2.55, x + 0.45, 3.15, 'given', false), txt([x, 2.95], PL_NAMES[k]!, 'given', 13), txt([x, 2.72], `${n(i.t[k]!)} ms`, 'accent', 13),
      seg([x, 2.55], [x, i.one ? 1.75 : 1.75], 'fixed', 1.5)]),
    ...(i.one ? [rect(0.1, 1.3, 2.9, 1.75, 'given', true), txt([1.5, 1.52], 'one CPU', 'given', 14)]
      : PL_X.flatMap((x): El2[] => [rect(x - 0.35, 1.3, x + 0.35, 1.75, 'given', true), txt([x, 1.52], 'CPU', 'given', 13)]))),
  widget: () => ({ k: 'value', min: 0, max: 3, step: 0.1, start: 0, display: 'numberline' }),
  truth: plTruth,
  reveal: (i) => {
    let acc = 0;
    const bars = i.t.map((t, k): El2 => { const a = i.one ? acc : 0; acc += t; return seg([cl(a), i.one ? 0.6 : 0.4 + 0.25 * k], [cl(a + t), i.one ? 0.6 : 0.4 + 0.25 * k], 'truth', 7); });
    return [...bars, truthPoint([plTruth(i), 0], `${n(plTruth(i))} ms`), truthText([1.5, 1.05], i.one ? 'end to end' : 'side by side', 15)];
  },
  hints: (i) => [
    [rect(0, 1.2, 3, 1.85, 'hint', false)],
    [note([1.5, 2.2], 'one chip, three?', 13)],
    [bracket(Math.max(...i.t), cl(i.t.reduce((a, b) => a + b, 0)), -0.45)],
    [note([1.5, 1.05], i.one ? 'they queue: add' : 'slowest sets it', 13)],
  ],
  misconceptions: [
    { test: (p, i) => !i.one && Math.abs(p - i.t.reduce((a, b) => a + b, 0)) < 0.05, hint: () => [note([1.5, 0.95], 'they run side by side', 13)] },
    { test: (p, i) => i.one && Math.abs(p - Math.max(...i.t)) < 0.05, hint: () => [note([1.5, 0.95], 'one chip: they queue', 13)] },
  ],
}));

// ═════════════ constraints.four-bar-dynamics ═════════════
const FB = { a: 1, b: 3, c: 2.5, d: 3 };
function fourBar(th: number, o: V2 = [0, 0], s = 1): [V2, V2, V2, V2] {
  const A: V2 = o, Dp: V2 = [o[0] + FB.d * s, o[1]], B = addP(A, mulP(u(th), FB.a * s));
  const dv = subP(Dp, B), L = lenP(dv), r0 = FB.b * s, r1 = FB.c * s;
  const x = (L * L + r0 * r0 - r1 * r1) / (2 * L), h = Math.sqrt(Math.max(0, r0 * r0 - x * x));
  const C = addP(addP(B, mulP(unitP(dv), x)), mulP(perpP(unitP(dv)), h));
  return [clP(A), clP(B), clP(C), clP(Dp)];
}
const fbEls = (th: number, o: V2, s: number, role: Role = 'given', opacity?: number): El2[] => {
  const [A, B, C, Dp] = fourBar(th, o, s), op = (e: El2): El2 => (opacity === undefined ? e : { ...e, opacity } as El2);
  return [...(opacity === undefined ? wall([A[0] - 0.5 * s, A[1] - 0.25 * s], [Dp[0] + 0.5 * s, Dp[1] - 0.25 * s], [0, -1]) : []),
    ...[seg(A, B, role, 7 * s), seg(B, C, role, 5 * s), seg(C, Dp, role, 5 * s), ...[A, B, C, Dp].map((p) => pt(p, role, undefined, 5))].map(op)];
};
// Effective crank inertia: unit point masses at the three link midpoints; M(θ) = Σ |dv_mid/dθ|² (crank rate 1).
const fbMids = (th: number, o: V2 = [0, 0], s = 1): V2[] => { const q = fourBar(th, o, s); return [0, 1, 2].map((k) => mulP(addP(q[k]!, q[k + 1]!), 0.5)); };
const fbMidVel = (th: number, o: V2 = [0, 0], s = 1): V2[] => { const e = 0.05, a = fbMids(th - e, o, s), b = fbMids(th + e, o, s); return a.map((p, k) => mulP(subP(b[k]!, p), 1 / (2 * e * D))); };
const fbM = (th: number) => fbMidVel(th).reduce((acc, v) => acc + v[0] ** 2 + v[1] ** 2, 0);
const fbdM = (th: number) => (fbM(th + 1) - fbM(th - 1)) / (2 * D);
/** Crank angles where M′ is clearly away from zero (so push / brake is unambiguous). */
const FB_TH = Array.from({ length: 17 }, (_, k) => 20 + k * 20).filter((t) => Math.abs(fbdM(t)) > 0.6);
type TqK = 'push' | 'brake' | 'none';
const TQ_TXT: Record<TqK, string> = { push: 'crank must push', brake: 'crank must brake', none: 'no torque needed' };
const tqCard = (k: TqK, th: number): Scene2 => card([-1.8, -1.9, 1.8, 1.5], seg([0, 0], clP(mulP(u(th), 0.85)), 'given', 7), pt([0, 0], 'given', undefined, 6),
  ...curl([0, 0], 0.5, th + 20, th + 130, 'fixed', 'ω'),
  ...(k === 'none' ? [] : curl([0, 0], 1.05, k === 'push' ? th + 30 : th + 150, k === 'push' ? th + 150 : th + 30, 'accent', 'τ')), txt([0, -1.6], TQ_TXT[k], 'given', 22));
// The mini M(θ) plot of the reveal: θ ∈ [0, 360] over x ∈ [4.4, 6.8], M over y ∈ [−0.7, 0.7].
const FBP = { x0: 4.4, w: 2.4, y0: -0.7, h: 1.4 };
const fbMax = Math.max(...Array.from({ length: 73 }, (_, k) => fbM(k * 5)));
const fbPt = (t: number): V2 => [cl(FBP.x0 + (t / 360) * FBP.w), cl(FBP.y0 + (fbM(t) / fbMax) * FBP.h)];
P.push(defineProbe<{ th: number; order: TqK[] }, number>({
  id: 'constraints.four-bar-dynamics/crank-torque', concept: 'constraints.four-bar-dynamics', pattern: 'pick-picture', prompt: 'Constant crank speed here. Crank torque?', difficulty: 3,
  generate: (r) => ({ th: r.pick(FB_TH), order: perm(r, ['push', 'brake', 'none'] as TqK[]) }),
  scene: ({ th }) => scene2([-2.4, -1.9, 7.0, 4.6], ...fbEls(th, [0, 0], 1.2), ...curl([0, 0], 0.8, th + 15, th + 75, 'accent'), txt([-1.5, 0.7], 'ω const', 'accent', 15),
    ...fbMids(th, [0, 0], 1.2).map((p) => pt(p, 'accent', undefined, 7)), txt([5.6, 4.1], 'gravity off', 'fixed', 13), txt([5.6, 3.5], 'masses at midpoints', 'fixed', 13),
    txt([5.6, 2.7], 'Mθ̈ + Cθ̇² = τ', 'given', 18)),
  widget: ({ order, th }) => ({ k: 'choice', options: order.map((k) => tqCard(k, th)) }),
  truth: ({ th, order }) => at(order, fbdM(th) > 0 ? 'push' : 'brake'),
  reveal: ({ th }) => {
    const m = fbMids(th, [0, 0], 1.2), v = fbMidVel(th, [0, 0], 1.2), m2 = fbMids(th + 15, [0, 0], 1.2), v2 = fbMidVel(th + 15, [0, 0], 1.2);
    return [...[1, 2].flatMap((k) => [truthArrow(m[k]!, clP(addP(m[k]!, mulP(v[k]!, 0.5)))), { ...truthArrow(m2[k]!, clP(addP(m2[k]!, mulP(v2[k]!, 0.5)))), dash: true } as El2]),
      seg([FBP.x0, FBP.y0], [FBP.x0 + FBP.w, FBP.y0], 'fixed', 1.2), { k: 'param', f: (s: number) => fbPt(360 * s), from: 0, to: 1, role: 'truth', width: 2.5 } as El2,
      truthPoint(fbPt(th), 'M(θ)'), truthText([5.6, -1.1], fbdM(th) > 0 ? 'M grows: push' : 'M shrinks: brake', 15), truthText([5.6, -1.6], 'τ = ½M′ω²', 15)];
  },
  hints: ({ th }) => {
    const m = fbMids(th, [0, 0], 1.2), v = fbMidVel(th, [0, 0], 1.2), m2 = fbMids(th + 15, [0, 0], 1.2), v2 = fbMidVel(th + 15, [0, 0], 1.2);
    return [
      [ring(m[1]!, 0.45), ring(m[2]!, 0.45)],
      [1, 2].map((k) => nudge(m[k]!, clP(addP(m[k]!, mulP(v[k]!, 0.5))))),
      [...fbEls(th + 15, [0, 0], 1.2, 'hint', 0.45), ...[1, 2].map((k) => ({ ...nudge(m2[k]!, clP(addP(m2[k]!, mulP(v2[k]!, 0.5)))), dash: true } as El2)), note([5.6, 1.9], 'a bit later', 13)],
      [note([5.6, 1.3], 'KE = ½Mω²', 14), note([5.6, 0.7], 'KE up: push', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 'none', hint: () => [note([1.6, -1.6], 'speeds change: energy changes', 14)] },
    { test: (p, { th, order }) => order[p] === (fbdM(th) > 0 ? 'brake' : 'push'), hint: ({ th }) => [note([1.6, -1.6], fbdM(th) > 0 ? 'the links speed up here' : 'the links slow down here', 14)] },
  ],
}));

// Counting for a closed planar loop of n links (ground included), cut open at one joint: n − 1 joint angles,
// 2 closure equations (the cut ends meet in x and y), n − 3 freedoms. 'slider' is a three-link chain whose end
// frame T rides in a horizontal guide: 3 angles, 2 equations (T's height and angle stay fixed), 1 freedom.
type FbQ = 'coords' | 'cons' | 'free';
type FbLoop = 4 | 5 | 6 | 'slider';
const fbN = (l: FbLoop) => (l === 'slider' ? 4 : l);
const fbCount = (q: FbQ, l: FbLoop) => (q === 'coords' ? fbN(l) - 1 : q === 'cons' ? 2 : fbN(l) - 3);
/** Joints of an n-link loop: A, the moving joints on a bulging arc (jittered by the seed), then D on the ground. */
function loopPts(n: number, jit: number): V2[] {
  const c: V2 = [2.4, 0], R = 2.5;
  return Array.from({ length: n }, (_, j): V2 => {
    const a = 180 - (j * 180) / (n - 1), rr = j === 0 || j === n - 1 ? R : R * (1 + 0.12 * Math.sin((j + 1) * jit));
    return clP(addP(c, mulP(u(a), rr)));
  });
}
const SL = { l1: 1.3, l2: 2.2, l3: 1.3 };
/** The slider chain: B on the ground, three links, the last one level, ending at T on a guided block. */
function sliderPts(th1: number, o: V2 = [0, 0], s = 1): [V2, V2, V2, V2] {
  const B = o, P1 = addP(B, mulP(u(th1), SL.l1 * s)), P2: V2 = [P1[0] + Math.sqrt((SL.l2 * s) ** 2 - (P1[1] - o[1]) ** 2), o[1]], T: V2 = [P2[0] + SL.l3 * s, o[1]];
  return [clP(B), clP(P1), clP(P2), clP(T)];
}
function sliderEls(th1: number, o: V2, s: number, role: Role = 'given'): El2[] {
  const [B, P1, P2, T] = sliderPts(th1, o, s);
  return [...wall([B[0] - 0.5 * s, B[1] - 0.6 * s], [B[0] + 0.5 * s, B[1] - 0.6 * s], [0, -1]), seg([B[0], B[1] - 0.6 * s], B, 'fixed', 2),
    seg([T[0] - 1.3 * s, T[1] + 0.42 * s], [T[0] + 1.3 * s, T[1] + 0.42 * s], 'fixed', 3), seg([T[0] - 1.3 * s, T[1] - 0.42 * s], [T[0] + 1.3 * s, T[1] - 0.42 * s], 'fixed', 3),
    rect(T[0] - 0.4 * s, T[1] - 0.38 * s, T[0] + 0.4 * s, T[1] + 0.38 * s, 'fixed', true),
    seg(B, P1, role, 7 * s), seg(P1, P2, role, 5 * s), seg(P2, T, role, 5 * s), ...[B, P1, P2].map((p) => pt(p, role, undefined, 5)), pt(T, 'accent', undefined, 6)];
}
P.push(defineProbe<{ q: FbQ; th: number; l?: FbLoop }, number>({
  id: 'constraints.four-bar-dynamics/count-freedoms', concept: 'constraints.four-bar-dynamics', pattern: 'count', prompt: 'Count for the cut closed chain.', difficulty: 2,
  promptFor: ({ q }) => (q === 'coords' ? 'How many joint angles θᵢ are there?' : q === 'cons' ? 'How many loop-closure equations?' : 'How many freedoms remain?'),
  generate: (r) => ({ q: r.pick(['coords', 'cons', 'free', 'free', 'coords'] as FbQ[]), th: r.pick([50, 70, 110]), l: r.pick([4, 5, 6, 'slider', 5, 6] as FbLoop[]) }),
  scene: ({ th, l = 4 }) => {
    if (l === 'slider') {
      const [B, P1, P2, T] = sliderPts(th, [0, 0], 1.3);
      return scene2([-2.6, -1.6, 8.4, 4.6], ...sliderEls(th, [0, 0], 1.3),
        txt(addP(B, [0.5, -0.35]), 'θ₁', 'given', 15), txt(addP(P1, [0.45, 0.25]), 'θ₂', 'given', 15), txt(addP(P2, [0.3, 0.45]), 'θ₃', 'given', 15),
        txt(addP(T, [0, -0.95]), 'T stays on guide', 'accent', 14), txt([6.4, 3.8], 'planar, revolute', 'fixed', 13));
    }
    const p = loopPts(l, th), k = l - 2, C = p[k]!, Dp = p[l - 1]!, gap = addP(C, mulP(unitP(subP(Dp, C)), 0.45));
    return scene2([-2.6, -1.6, 8.4, 4.6], ...wall([p[0]![0] - 0.6, -0.3], [Dp[0] + 0.6, -0.3], [0, -1]),
      ...p.slice(0, k).map((a, j) => seg(a, p[j + 1]!, 'given', j === 0 ? 7 : 5)), seg(gap, Dp, 'given', 5),
      ...p.map((a, j) => pt(a, j === k ? 'accent' : 'given', undefined, j === k ? 6 : 5)), pt(gap, 'accent', undefined, 6),
      ...p.slice(0, k).map((a, j) => txt(addP(a, j === 0 ? [0.45, -0.45] : [0.5, 0.25]), `θ_${j + 1}`, 'given', 15)), txt(addP(Dp, [0.5, 0.35]), `θ_${l - 1}`, 'given', 15),
      txt(addP(C, [0.2, 0.75]), 'cut: must meet', 'accent', 14), txt([6.4, 3.8], 'planar, revolute', 'fixed', 13));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ q, l = 4 }) => fbCount(q, l),
  reveal: ({ l = 4 }) => [truthText([6.4, 3.0], `${fbN(l) - 1} angles − 2 = ${fbN(l) - 3}`, 18)],
  hints: ({ q, th, l = 4 }) => {
    const sl = l === 'slider', C = sl ? sliderPts(th, [0, 0], 1.3)[3]! : loopPts(l, th)[l - 2]!;
    return [
      [ring(C, 0.6)],
      [note([6.4, 2.2], sl ? 'height, angle fixed' : 'meet in x and y', 13)],
      [note([6.4, 1.6], q === 'coords' ? 'one per joint' : q === 'cons' ? (sl ? 'one per fixed' : 'one per axis') : 'angles − equations', 13)],
      [note([6.4, 1.0], q === 'coords' ? (sl ? 'θ₁ θ₂ θ₃' : `${fbN(l) - 2} + 1`) : q === 'cons' ? (sl ? 'x: free' : 'x: 1, y: 1') : `${fbN(l) - 1} − 2`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, { q, l = 4 }) => q === 'free' && p === fbN(l) - 1, hint: () => [note([3, -1.2], 'the cut must close', 14)] },
    { test: (p, { q, l = 4 }) => q === 'cons' && p === 1, hint: ({ l = 4 }) => [note([3, -1.2], l === 'slider' ? 'height and angle: two' : 'a point meets in 2D', 14)] },
    { test: (p, { q, l = 4 }) => q === 'cons' && p === 3 && l === 'slider', hint: () => [note([3, -1.2], 'T may slide along', 14)] },
    { test: (p, { q, l = 4 }) => q === 'coords' && p === fbN(l) && l !== 'slider', hint: () => [note([3, -1.2], 'the cut joint is shared', 14)] },
  ],
}));

// Which quantities does the guide fix? The block slides, so T's x is free; T's height and its angle are held, and
// the joint heights follow from those, so they are not extra constraints.
type SlK = 'Ty' | 'Tang' | 'Tx' | 'J2y';
const SL_TXT: Record<SlK, string> = { Ty: 'T height', Tang: 'T angle', Tx: 'T x', J2y: 'joint 2 height' };
function slCard(k: SlK, th: number): Scene2 {
  const [, P1, , T] = sliderPts(th, [0, 0], 0.7);
  const mk = k === 'Ty' ? [arr(addP(T, [0, -0.1]), addP(T, [0, 0.9]), 'accent', undefined, 3)] : k === 'Tx' ? [arr(addP(T, [-0.2, 0]), addP(T, [0.9, 0]), 'accent', undefined, 3)]
    : k === 'Tang' ? curl(T, 0.55, 20, 150, 'accent') : [arr(P1, addP(P1, [0, 0.8]), 'accent', undefined, 3)];
  return card([-1.0, -1.3, 4.2, 2.1], ...sliderEls(th, [0, 0], 0.7), ...mk, txt([1.6, -1.0], SL_TXT[k], 'given', 22));
}
P.push(defineProbe<{ th: number; order: SlK[] }, number[]>({
  id: 'constraints.four-bar-dynamics/slider-closure', concept: 'constraints.four-bar-dynamics', pattern: 'pick-picture', prompt: 'Pick every quantity the guide holds fixed.', difficulty: 2,
  generate: (r) => ({ th: r.pick([40, 60, 120]), order: perm(r, ['Ty', 'Tang', 'Tx', 'J2y'] as SlK[]) }),
  scene: ({ th }) => scene2([-2.2, -1.6, 7.6, 3.4], ...sliderEls(th, [0, 0], 1.3), txt(addP(sliderPts(th, [0, 0], 1.3)[3]!, [0, 0.95]), 'T', 'accent', 16),
    txt([-0.8, 2.8], 'block in a guide', 'fixed', 14)),
  widget: ({ order, th }) => ({ k: 'pick', options: order.map((k) => slCard(k, th)) }),
  truth: ({ order }) => [at(order, 'Ty'), at(order, 'Tang')].sort((a, b) => a - b),
  reveal: ({ th }) => {
    const T = sliderPts(th, [0, 0], 1.3)[3]!;
    return [truthArrow(addP(T, [-1.2, -0.75]), addP(T, [1.2, -0.75]), 'slides only'), truthText([-0.8, 2.2], 'y_T = 0, angle 0', 16)];
  },
  hints: ({ th }) => {
    const [, , P2, T] = sliderPts(th, [0, 0], 1.3);
    return [
      [ring(T, 0.8)],
      [nudge(addP(T, [-0.6, -0.8]), addP(T, [0.6, -0.8]), 'slides only')],
      [arr(addP(T, [0, 0.45]), addP(T, [0, 1.2]), 'hint', 'blocked', 2.5), ...curl(T, 0.75, 30, 150, 'hint')],
      [note([-0.8, 2.2], 'θ₁+θ₂+θ₃ = 0', 14), mark(P2, 'follows')],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => p.includes(at(order, 'Tx')), hint: () => [note([3, -1.3], 'the block slides along', 14)] },
    { test: (p, { order }) => p.includes(at(order, 'J2y')), hint: () => [note([3, -1.3], 'joint 2 still moves', 14)] },
    { test: (p, { order }) => !p.includes(at(order, 'Tang')), hint: () => [note([3, -1.3], 'the block cannot tilt', 14)] },
  ],
}));

// A slider-crank with massless links and a slider of mass m: the crank feels M(θ) = m (dx/dθ)², zero at the dead
// points (θ = 0°, 180°), where the slider stops. x = r cos θ + √(L² − r² sin² θ).
interface SkI { r: number; L: number; m: number }
const skX = ({ r, L }: SkI, t: number) => r * Math.cos(t * D) + Math.sqrt(L * L - (r * Math.sin(t * D)) ** 2);
const skDx = (i: SkI, t: number) => { const s = Math.sin(t * D), c = Math.cos(t * D); return -i.r * s - (i.r * i.r * s * c) / Math.sqrt(i.L * i.L - (i.r * s) ** 2); };
const skM = (i: SkI, t: number) => i.m * skDx(i, t) ** 2;
const skPeak = (i: SkI) => Math.max(...Array.from({ length: 73 }, (_, k) => skM(i, k * 5)));
const skPlot = memo((i: SkI) => { const hi = [1, 1.5, 2, 3, 4, 5].find((h) => h >= 1.2 * skPeak(i)) ?? 6; return mkPlot(0, 360, 0, hi, 5, 10, 0); });
const SK_C: V2 = [-6.4, 0.6];
function skEls(i: SkI, t: number, s = 1, role: Role = 'given'): El2[] {
  const P = addP(SK_C, mulP(u(t), i.r * s)), X: V2 = [SK_C[0] + skX(i, t) * s, SK_C[1]];
  return [circ(SK_C, i.r * s, 'fixed', false, true, 1.2), seg([SK_C[0] - 0.4, SK_C[1] - 0.42 * s - 0.04], [SK_C[0] + (i.r + i.L + 0.6) * s, SK_C[1] - 0.42 * s - 0.04], 'fixed', 2.5),
    seg(SK_C, clP(P), role, 7), seg(clP(P), clP(X), role, 5), rect(X[0] - 0.4 * s, X[1] - 0.4 * s, X[0] + 0.4 * s, X[1] + 0.4 * s, 'given', true), pt(SK_C, role, undefined, 5), pt(clP(P), role, undefined, 5)];
}
P.push(defineProbe<SkI, number[]>({
  id: 'constraints.four-bar-dynamics/crank-inertia-sketch', concept: 'constraints.four-bar-dynamics', pattern: 'sketch-curve', prompt: 'Sketch the inertia M(θ) the crank feels.', difficulty: 3,
  generate: (r) => ({ r: r.pick([0.8, 1, 1.2]), L: r.pick([2.5, 3]), m: r.pick([1, 2]) }),
  scene: (i) => scene2([-8.2, -2.4, 11.2, 6.6], ...skEls(i, 60), ...curl(SK_C, i.r + 0.35, 75, 135, 'accent', 'θ'),
    txt([-4.6, 2.9], `m = ${i.m}`, 'given', 16), txt([-6.4, -1.4], `r = ${n(i.r)}, L = ${n(i.L)}`, 'given', 15), txt([-4.6, 4.4], 'M = m(dx/dθ)²', 'given', 17),
    txt([-4.6, 3.7], 'links massless', 'fixed', 13), ...axesP(skPlot(i), 'θ', 'M', [skPlot(i).hi / 2, skPlot(i).hi], [90, 180, 270, 360], (v) => `${v}°`)),
  widget: (i) => skW(skPlot(i), 25),
  truth: (i) => skT(skPlot(i), (t) => skM(i, t), 25),
  reveal: (i) => curveP(skPlot(i), (t) => skM(i, t), 0, 360, 'truth', 3, false, 90),
  hints: (i) => {
    const p = skPlot(i), X: V2 = [SK_C[0] + skX(i, 60), SK_C[1]];
    return [
      [ring(X, 0.7)],
      [mark(p.P(0, 0)), mark(p.P(180, 0), 'dead points'), mark(p.P(360, 0))],
      [...skEls(i, 90, 1, 'hint').slice(2, 4), nudge([SK_C[0] + skX(i, 90), SK_C[1] + 0.7], [SK_C[0] + skX(i, 90) - i.r, SK_C[1] + 0.7], `ẋ = ${n(i.r)}`)],
      [mark(p.P(90, skM(i, 90)), `m·${n(i.r)}² = ${n(cl(skM(i, 90)))}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => skV(skPlot(i), p, 12) > 0.5 * skPeak(i), hint: () => [note([5, 6.2], 'dead point: slider stops', 14)] },
    { test: (p, i) => i.m !== 1 && Math.max(...p.map((_, k) => skV(skPlot(i), p, k))) < 0.7 * skPeak(i), hint: () => [note([5, 6.2], 'times the mass m', 14)] },
  ],
}));

// τ at constant crank speed: KE = ½M(θ)ω², so τ = dKE/dθ = ½M′(θ)ω². The two M values just before and after θ give M′.
interface CvI { r: number; L: number; m: number; t: number; w: number }
const CV_DT = 0.1; // radians on each side
const cvMs = (i: CvI): [number, number] => [cl(Math.round(skM(i, i.t - CV_DT / D) * 100) / 100), cl(Math.round(skM(i, i.t + CV_DT / D) * 100) / 100)];
const cvTau = (i: CvI) => { const [a, b] = cvMs(i); return cl(Math.round(0.5 * ((b - a) / (2 * CV_DT)) * i.w * i.w * 10) / 10); };
P.push(defineProbe<CvI, number>({
  id: 'constraints.four-bar-dynamics/crank-torque-value', concept: 'constraints.four-bar-dynamics', pattern: 'set-value', prompt: 'Constant crank speed. What torque is needed here?', difficulty: 3,
  generate: (r) => {
    for (let k = 0; k < 60; k++) {
      const i: CvI = { r: 1, L: r.pick([2.5, 3]), m: r.pick([1, 2]), t: r.pick([30, 60, 120, 150, 210, 240, 300, 330]), w: r.pick([1, 2]) };
      if (Math.abs(cvTau(i)) >= 0.3 && Math.abs(cvTau(i)) <= 5.5) return i;
    }
    return { r: 1, L: 2.5, m: 2, t: 60, w: 2 };
  },
  scene: (i) => {
    const [a, b] = cvMs(i);
    return scene2([-8.2, -2.4, 4.8, 4.4], ...skEls(i, i.t), ...curl(SK_C, i.r + 0.35, i.t + 10, i.t + 70, 'accent', `ω = ${i.w}`),
      txt([-6.4, -1.4], `θ = ${i.t}°, m = ${i.m}`, 'given', 15), txt([1.8, 3.6], 'gravity off', 'fixed', 13),
      txt([1.8, 2.6], `M(θ − 0.1) = ${n(a)}`, 'given', 16), txt([1.8, 1.8], `M(θ + 0.1) = ${n(b)}`, 'given', 16), txt([1.8, 0.8], 'τ = ?', 'given', 18));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.1, start: 0, display: 'slider' }),
  tolerance: 0.15,
  truth: cvTau,
  live: (_i, p) => (Math.abs(p) < 0.05 ? [] : curl(SK_C, 1.6, p > 0 ? 200 : 200 + Math.min(150, 25 * Math.abs(p)), p > 0 ? 200 + Math.min(150, 25 * p) : 200, 'pred', `τ = ${n(p)}`)),
  reveal: (i) => { const [a, b] = cvMs(i); return [truthText([1.8, -0.4], `½·${n(cl(b - a))}/0.2·${i.w}² = ${n(cvTau(i))}`, 16), ...curl(SK_C, 1.9, cvTau(i) > 0 ? 200 : 320, cvTau(i) > 0 ? 320 : 200, 'truth')]; },
  hints: (i) => {
    const [a, b] = cvMs(i), dM = cl((b - a) / (2 * CV_DT));
    return [
      [box([1.8, 2.2], 5.2, 1.7)],
      [note([1.8, 0.1], 'τ = ½ M′ ω²', 15)],
      [note([1.8, -0.6], `M′ ≈ ${n(cl(b - a))} / 0.2`, 15)],
      [note([1.8, -1.3], `M′ = ${n(dM)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p + cvTau(i)) < 0.15 && Math.abs(cvTau(i)) > 0.2, hint: () => [note([1.8, -2.0], 'M grows: push forward', 14)] },
    { test: (p, i) => Math.abs(p - 2 * cvTau(i)) < 0.15, hint: () => [note([1.8, -2.0], 'KE has a ½', 14)] },
    { test: (p, i) => i.w !== 1 && Math.abs(p - cvTau(i) / (i.w * i.w)) < 0.15, hint: () => [note([1.8, -2.0], 'times ω squared', 14)] },
  ],
}));

// ═════════════ constraints.wall-contact-arm ═════════════
type WfK = 'const' | 'varies' | 'zero';
const WF_TXT: Record<WfK, string> = { const: 'stays constant', varies: 'changes', zero: 'drops to zero' };
const WF_P = mkPlot(0, 4, -0.4, 1.6, 4, 8);
const wfF = (k: WfK) => (t: number) => (k === 'const' ? 0.9 : k === 'zero' ? Math.max(0, 0.9 - t * 0.9) : 0.9 + 0.45 * Math.sin(t * 1.4) - 0.1 * t);
const WC = { l1: 1.6, l2: 1.4 };
function wallArm(c: number, y: number, up: boolean): V2[] {
  const q = twoLinkIK(WC.l1, WC.l2, c, y, up) ?? [0, 0];
  const e: V2 = [WC.l1 * Math.cos(q[0]), WC.l1 * Math.sin(q[0])];
  return [[0, 0], clP(e), [c, y]];
}
P.push(defineProbe<{ c: number; order: WfK[] }, number>({
  id: 'constraints.wall-contact-arm/force-along-wall', concept: 'constraints.wall-contact-arm', pattern: 'pick-picture', prompt: 'No force control. Wall force as it slides?', difficulty: 3,
  generate: (r) => ({ c: r.pick([1.8, 2.1, 2.4]), order: perm(r, ['const', 'varies', 'zero'] as WfK[]) }),
  scene: ({ c }) => scene2([-1.6, -2.4, 6.4, 2.8], ...wall([c, -2.2], [c, 2.4], [1, 0]),
    armE(wallArm(c, -1.0, true), 'given', { width: 9, opacity: 0.3 }), armE(wallArm(c, 1.0, true), 'given', { width: 9 }),
    arr([c - 0.35, -0.6], [c - 0.35, 0.6], 'accent', 'ẏ const', 3), txt([4.6, 1.6], 'joint torques:', 'given', 15), txt([4.6, 1.0], 'track y only', 'given', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => plotCard(WF_P, 't', 'f', wfF(k), WF_TXT[k])) }),
  truth: ({ order }) => at(order, 'varies'),
  reveal: () => [truthText([4.6, -0.6], 'pose changes ⇒ f changes', 16)],
  hints: ({ c }) => [
    [ring(wallArm(c, 1.0, true)[1]!, 0.5)],
    [note([4.6, 0.2], 'the elbow moves', 14)],
    [note([4.6, -0.4], 'J changes with y', 14)],
    [note([4.6, -1.0], 'nobody regulates f', 14)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'const', hint: () => [note([2, 2.5], 'constant needs a force loop', 14)] },
    { test: (p, { order }) => order[p] === 'zero', hint: () => [note([2, 2.5], 'the wall still blocks x', 14)] },
  ],
}));

interface WpI { c: number; y: number; up: boolean }
const WP_O: V2 = [6.4, 0];
const wpJ = ({ c, y, up }: WpI) => { const q = twoLinkIK(WC.l1, WC.l2, c, y, up) ?? [0, 0]; return planarJacobian([WC.l1, WC.l2], q); };
/** Torque direction that only pushes on the wall: Jᵀ(1, 0) = first row of J. */
const wpDir = (i: WpI): V2 => unitP([wpJ(i)[0]![0]!, wpJ(i)[0]![1]!]);
const lineAng = (a: V2, b: V2) => { const d = Math.abs(Math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])) / D; return Math.min(d, 180 - d); };
P.push(defineProbe<WpI, V2>({
  id: 'constraints.wall-contact-arm/push-only-torque', concept: 'constraints.wall-contact-arm', pattern: 'place-vector', prompt: 'Aim a torque that only pushes the wall.', difficulty: 4,
  generate: (r) => {
    for (let t = 0; t < 80; t++) {
      const i = { c: r.pick([1.8, 2.1, 2.4]), y: r.pick([-1.0, -0.5, 0.4, 0.9, 1.3]), up: r() < 0.6 };
      if (!twoLinkIK(WC.l1, WC.l2, i.c, i.y, i.up)) continue;
      const d = wpDir(i);
      if (lineAng(d, [1, -1]) > 20 && lineAng(d, [1, 0]) > 10 && lineAng(d, [0, 1]) > 10) return i;
    }
    return { c: 2.1, y: 0.4, up: true };
  },
  scene: (i) => scene2([-1.6, -3.4, 10.2, 3.4], ...wall([i.c, -2.6], [i.c, 2.6], [1, 0]), armE(wallArm(i.c, i.y, i.up), 'given', { width: 9 }),
    txt([0.3, -0.5], 'θ₁', 'given', 14), txt(addP(wallArm(i.c, i.y, i.up)[1]!, [0.3, -0.4]), 'θ₂', 'given', 14),
    ...panel(WP_O[0] - 2.8, -2.8, WP_O[0] + 2.8, 2.8, WP_O, 0.7, 'τ_1', 'τ_2'), txt([WP_O[0] - 1.9, 3.15], 'joint torques', 'fixed', 13)),
  widget: (i) => ({ k: 'point', start: clP(addP(WP_O, mulP(perpP(wpDir(i)), 2.2))), through: WP_O }),
  truth: (i) => clP(addP(WP_O, mulP(wpDir(i), 2.2))),
  judge: (p, i) => { const v = subP(p, WP_O); if (lenP(v) < 0.3) return { ok: false, err: 90 }; const e = lineAng(v, wpDir(i)); return { ok: e <= 8, err: e }; },
  live: (i, p) => {
    const v = subP(p, WP_O); if (lenP(v) < 0.3) return [];
    const J = wpJ(i), det = J[0]![0]! * J[1]![1]! - J[0]![1]! * J[1]![0]!;
    if (Math.abs(det) < 1e-6) return [];
    // tip force F with Jᵀ F = τ
    const F: V2 = [(J[1]![1]! * v[0] - J[1]![0]! * v[1]) / det, (-J[0]![1]! * v[0] + J[0]![0]! * v[1]) / det], tip: V2 = [i.c, i.y];
    return [arr(addP(tip, mulP(unitP(F), -1.3)), tip, 'pred', 'tip force', 3)];
  },
  reveal: (i) => { const d = wpDir(i); return [seg(clP(addP(WP_O, mulP(d, -2.6))), clP(addP(WP_O, mulP(d, 2.6))), 'truth', 3), truthArrow([i.c - 1.3, i.y], [i.c, i.y], 'pure push')]; },
  hints: (i) => {
    const J = wpJ(i), d = wpDir(i);
    return [
      [ring([i.c, i.y], 0.4)],
      [nudge([i.c - 1.4, i.y + 0.5], [i.c - 0.2, i.y + 0.5], 'force ⟂ wall')],
      [note([WP_O[0], -3.1], 'τ = Jᵀ(f, 0)', 15)],
      [note([2.8, -3.0], `row 1 of J: (${n(cl(J[0]![0]!))}, ${n(cl(J[0]![1]!))})`, 14), mark(clP(addP(WP_O, [Math.sign(d[0]) * 0.7, 0])))],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const J = wpJ(i), v = subP(p, WP_O); return lenP(v) > 0.3 && lineAng(v, [J[1]![0]!, J[1]![1]!]) <= 10; }, hint: () => [note([WP_O[0], 3.0], 'that slides the tip along', 14)] },
  ],
}));
