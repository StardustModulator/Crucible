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
const skW = (p: Plot, N = 31) => ({ k: 'sketch' as const, from: p.X(p.x0), to: p.X(p.x1), samples: N, yMin: p.Y(p.lo), yMax: p.Y(p.hi) });
const skT = (p: Plot, f: (t: number) => number, N = 31) =>
  Array.from({ length: N }, (_, k) => cl(clamp(p.Y(f(p.x0 + ((p.x1 - p.x0) * k) / (N - 1))), p.Y(p.lo), p.Y(p.hi))));
const skV = (p: Plot, ys: readonly number[], k: number) => (ys[k]! - p.Y(p.lo)) / (p.Y(p.hi) - p.Y(p.lo)) * (p.hi - p.lo) + p.lo;
function plotCard(p: Plot, xl: string, yl: string, f: (t: number) => number, extra: El2[] = [], role: Role = 'given'): Scene2 {
  return scene2(p.view, ...axesP(p, xl, yl), ...curveP(p, f, p.x0, p.x1, role, 3, false, 40), ...extra);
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
interface Fing { o: V2; L: number; r: readonly number[] }
const jx = (f: Fing, k: number) => f.o[0] + k * f.L;
const jp = (f: Fing, k: number): V2 => [jx(f, k), f.o[1]];
function fingerEls(f: Fing, role: Role = 'given', labels = true, palm = true): El2[] {
  const J = f.r.length, out: El2[] = [];
  if (palm) out.push(rect(f.o[0] - 1.6, f.o[1] - 1.1, f.o[0] - 0.55, f.o[1] + 1.1, 'fixed', true));
  for (let k = 0; k < J; k++) out.push(seg(jp(f, k), k === J - 1 ? [jx(f, J) - f.L * 0.15, f.o[1]] : jp(f, k + 1), role, 7));
  for (let k = 0; k < J; k++) out.push(circ(jp(f, k), f.r[k]!, 'fixed', true), circ(jp(f, k), f.r[k]!, role, false, false, 2), pt(jp(f, k), role, undefined, 3));
  if (labels) for (let k = 0; k < J; k++) out.push(txt([jx(f, k), f.o[1] - Math.max(...f.r) - 0.55], `J${k + 1}`, 'fixed', 13));
  return out;
}
/** A tendon from the palm over joints 0..end−1 (sides: +1 top, −1 bottom), ending on link end−1. */
function tendonPts(f: Fing, sides: readonly number[], end: number, lane = 0): V2[] {
  const ys = (k: number) => f.o[1] + sides[k]! * (f.r[k]! + lane);
  const pts: V2[] = [[f.o[0] - 1.1, ys(0)]];
  for (let k = 0; k < end; k++) pts.push([jx(f, k), ys(k)]);
  pts.push([jx(f, end - 1) + f.L * 0.55, f.o[1] + sides[end - 1]! * 0.16]);
  return pts.map(clP);
}
function tendonEls(f: Fing, sides: readonly number[], end: number, role: Role = 'accent', lane = 0, label?: string, width = 2.5): El2[] {
  const pts = tendonPts(f, sides, end, lane), last = pts[pts.length - 1]!;
  return [poly(pts, role, width), pt(last, role, undefined, 5), ...(label ? [txt(addP(pts[0]!, [-0.35, 0.3 * Math.sign(pts[0]![1] - f.o[1] || 1)]), label, role, 14)] : [])];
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
      rect(-0.6, 0.6, 0.35, 2.6, 'fixed', true), txt([3.6, -0.4], 'motors in palm', 'given', 14));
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
interface ExI { r: number[]; s: number[]; th: number[]; flip: number }
/** Extension change: + where the path lengthens; a CCW turn shortens the top tendon. */
const extTerm = (i: ExI, k: number, flip = false) => -(flip && k === i.flip ? -i.s[k]! : i.s[k]!) * i.r[k]! * i.th[k]!;
const extSum = (i: ExI, flip = false) => cl(extTerm(i, 0, flip) + extTerm(i, 1, flip));
const EX_F = (i: ExI): Fing => ({ o: [-4.2, 0], L: 4, r: i.r.map((x) => x * 0.55) });
function genEx(r: Rng, needFlip: boolean): ExI {
  for (let t = 0; t < 60; t++) {
    const i: ExI = { r: [r.pick([0.5, 1, 1.5]), r.pick([0.5, 1, 1.5])], s: [r.sign(), r.sign()], th: [r.sign() * r.pick([0.1, 0.2, 0.3, 0.4]), r.sign() * r.pick([0.1, 0.2, 0.3, 0.4])], flip: r.int(0, 1) };
    const v = extSum(i), w = extSum(i, true);
    if (Math.abs(v) > 0.04 && Math.abs(v) <= 1.0 && (!needFlip || (Math.abs(w) > 0.04 && Math.abs(w) <= 1.0 && Math.abs(Math.abs(w) - Math.abs(v)) > 0.04))) return i;
  }
  return { r: [1, 0.5], s: [1, -1], th: [0.2, 0.4], flip: 1 };
}
function exScene(i: ExI, flipped: boolean): El2[] {
  const f = EX_F(i), sides = flipped ? i.s.map((s, k) => (k === i.flip ? -s : s)) : i.s;
  return [
    ...fingerEls(f), ...tendonEls(f, sides, 2, 'given', 0.05, undefined, 2.5),
    ...(flipped ? [poly(tendonPts(f, i.s, 2, 0.05), 'fixed', 1.5, true)] : []),
    ...[0, 1].flatMap((k) => [...spin(jp(f, k), i.th[k]!, 'accent', f.r[k]! + 0.4), txt(addP(jp(f, k), [0, f.r[k]! + 1.05]), `θ_${k + 1} = ${n(i.th[k]!)}`, 'accent', 15),
      txt(addP(jp(f, k), [0.95, -0.25 - f.r[k]!]), `r = ${n(i.r[k]!)}`, 'given', 13)]),
    txt(addP(tendonPts(f, sides, 2, 0.05)[0]!, [-0.9, 0]), 'end', 'given', 14), pt(tendonPts(f, sides, 2, 0.05)[0]!, 'given', undefined, 6),
  ];
}
const exLive = (i: ExI, p: number, flipped: boolean): El2[] => {
  const f = EX_F(i), s0 = flipped && i.flip === 0 ? -i.s[0]! : i.s[0]!, y = f.o[1] + s0 * (f.r[0]! + 0.05);
  return Math.abs(p) < 1e-9 ? [] : [arr([f.o[0] - 1.1, y], [f.o[0] - 1.1 - p * 1.6, y], 'pred', `Δh = ${n(p)}`, 3)];
};
P.push(defineProbe<ExI, number>({
  id: 'constraints.extension-function/two-pulleys', concept: 'constraints.extension-function', pattern: 'set-value', prompt: 'Both joints turn. How much extension Δh?', difficulty: 3,
  generate: (r) => genEx(r, false),
  scene: (i) => scene2([-7.6, -2.6, 6.4, 2.8], ...exScene(i, false), txt([3.8, 2.3], '+ when path lengthens', 'fixed', 13)),
  widget: () => ({ k: 'value', min: -1.2, max: 1.2, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => extSum(i),
  live: (i, p) => exLive(i, p, false),
  reveal: (i) => [truthText([0, -2.2], `Δh = ${pm(extTerm(i, 0))} ${sgnS(extTerm(i, 1))} ${n(Math.abs(extTerm(i, 1)))} = ${n(extSum(i))}`, 20)],
  hints: (i) => {
    const f = EX_F(i);
    return [
      [ring(addP(jp(f, 0), [0, i.s[0]! * f.r[0]!]), 0.35), ring(addP(jp(f, 1), [0, i.s[1]! * f.r[1]!]), 0.35)],
      [note([0, 2.3], 'toward it: shorter', 14)],
      [note([0, -2.2], `|Δh| ≤ ${n(cl(Math.abs(extTerm(i, 0)) + Math.abs(extTerm(i, 1))))}`, 16)],
      [note(addP(jp(f, 0), [0, -1.9]), `J1: ${pm(cl(extTerm(i, 0)))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p + extSum(i)) < 0.03, hint: () => [note([0, -1.6], 'sign flipped: which way shortens?', 14)] },
    { test: (p, i) => Math.abs(p - cl(-i.s[0]! * i.th[0]! - i.s[1]! * i.th[1]!)) < 0.03 && (i.r[0] !== 1 || i.r[1] !== 1), hint: () => [note([0, -1.6], 'multiply each angle by r', 14)] },
  ],
}));

P.push(defineProbe<ExI, number>({
  id: 'constraints.extension-function/flip-side', concept: 'constraints.extension-function', pattern: 'set-value', prompt: 'Re-route one joint. New extension Δh?', difficulty: 3,
  generate: (r) => genEx(r, true),
  scene: (i) => scene2([-7.6, -2.6, 6.4, 2.8], ...exScene(i, true),
    txt([3.8, 2.3], `old Δh = ${n(extSum(i))}`, 'given', 15), txt([3.8, 1.7], `J${i.flip + 1} re-routed`, 'accent', 14)),
  widget: () => ({ k: 'value', min: -1.2, max: 1.2, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => extSum(i, true),
  live: (i, p) => exLive(i, p, true),
  reveal: (i) => [truthText([0, -2.2], `Δh = ${n(extSum(i))} ${sgnS(-2 * extTerm(i, i.flip))} ${n(Math.abs(2 * extTerm(i, i.flip)))} = ${n(extSum(i, true))}`, 20)],
  hints: (i) => {
    const f = EX_F(i);
    return [
      [ring(jp(f, i.flip), f.r[i.flip]! + 0.4)],
      [note([0, 2.35], `only J${i.flip + 1}'s term flips`, 14)],
      [note([0, -2.2], `old J${i.flip + 1} term ${pm(cl(extTerm(i, i.flip)))}`, 15)],
      [note([0, -1.6], `new term ${pm(cl(-extTerm(i, i.flip)))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p + extSum(i)) < 0.03, hint: () => [note([0, -1.0], 'only one joint changed side', 14)] },
    { test: (p, i) => Math.abs(p - extSum(i)) < 0.03, hint: () => [note([0, -1.0], 'that term changes sign', 14)] },
  ],
}));

// ═════════════ constraints.nonlinear-extension ═════════════
// Two guides: p1 = (−a, b) on link 1 and p2 = R(θ)(a, b) on link 2; the tendon runs straight between them.
interface NlI { a: number; b: number; th: number }
const nlP2 = (a: number, b: number, thDeg: number): V2 => rotP([a, b], thDeg);
const nlLen = (a: number, b: number, thDeg: number) => lenP(subP([-a, b], nlP2(a, b, thDeg)));
const nlDelta = (a: number, b: number, thDeg: number) => cl(nlLen(a, b, thDeg) - 2 * a);
/** Moment arm: distance from the joint to the straight tendon line. */
const nlArm = (a: number, b: number, thDeg: number) => { const p1: V2 = [-a, b], d = subP(nlP2(a, b, thDeg), p1); return Math.abs(d[0] * -p1[1] - d[1] * -p1[0]) / lenP(d); };
function nlJoint(c: V2, S: number, a: number, b: number, th: number, tendonRole: Role = 'accent', dims = true): El2[] {
  const T = (p: V2): V2 => clP(addP(c, mulP(p, S)));
  const p1 = T([-a, b]), p2 = T(nlP2(a, b, th));
  return [
    seg(T([-1.7, 0]), c, 'given', 8), seg(c, T(rotP([1.7, 0], th)), 'given', 8), circ(c, 0.12 * S, 'given', true),
    circ(p1, 0.07 * S, 'given', false, false, 2), circ(p2, 0.07 * S, 'given', false, false, 2),
    poly([T([-1.7, b]), p1, p2, T(rotP([1.45, b], th))], tendonRole, 3), pt(T(rotP([1.45, b], th)), tendonRole, undefined, 5),
    ...(dims ? [seg(T([-a, -0.25]), T([0, -0.25]), 'fixed', 1.2), txt(T([-a / 2, -0.45]), `a = ${n(a)}`, 'given', 13),
      seg(T([-a - 0.12, 0]), T([-a - 0.12, b]), 'fixed', 1.2), txt(T([-a - 0.45, b / 2]), `b = ${n(b)}`, 'given', 13)] : []),
  ];
}
const NL_PLOT = mkPlot(0, 90, -1.6, 0.4, 6, 10, 0);
P.push(defineProbe<NlI, number[]>({
  id: 'constraints.nonlinear-extension/sketch-bend', concept: 'constraints.nonlinear-extension', pattern: 'sketch-curve', prompt: 'Sketch the tendon’s length change as it bends.', difficulty: 3,
  generate: (r) => ({ a: r.pick([0.8, 1, 1.2]), b: r.pick([0.3, 0.4, 0.5]), th: 0 }),
  scene: ({ a, b }) => scene2([-9.4, -5.8, 11.4, 2.8],
    ...nlJoint([-5.4, -2.6], 1.8, a, b, 50), ...curl([-5.4, -2.6], 0.9, -10, 60, 'accent'), txt([-4.2, -3.5], 'θ: 0 → 90°', 'accent', 15),
    ...axesP(NL_PLOT, 'θ', 'Δh', [-1.5, -1, -0.5], [30, 60, 90], (v) => `${v}°`)),
  widget: () => skW(NL_PLOT),
  truth: ({ a, b }) => skT(NL_PLOT, (t) => nlDelta(a, b, t)),
  reveal: ({ a, b }) => curveP(NL_PLOT, (t) => nlDelta(a, b, t), 0, 90, 'truth', 3),
  hints: ({ a, b }) => {
    const e = nlDelta(a, b, 90);
    return [
      [ring(NL_PLOT.P(0, 0), 0.4)],
      [nudge(NL_PLOT.P(8, 0.2), NL_PLOT.P(8, -0.5), 'shortens')],
      [seg(NL_PLOT.P(90, e - 0.2), NL_PLOT.P(90, e + 0.2), 'hint', 4), note(addP(NL_PLOT.P(90, e), [-1.3, 0]), 'ends near', 13)],
      [poly([NL_PLOT.P(0, 0), NL_PLOT.P(60, -b * 60 * D)], 'hint', 2, true), note(addP(NL_PLOT.P(60, -b * 60 * D), [0.4, -0.45]), 'starts: −b θ', 13)],
    ];
  },
  misconceptions: [
    { test: (p) => p[p.length - 1]! > p[0]! + 0.3, hint: () => [note([2, 2.3], 'bending toward it shortens it', 14)] },
    { test: (p, { a, b }) => { const ys = p.map((_, k) => skV(NL_PLOT, p, k)), m = ys[15]!, chord = (ys[0]! + ys[30]!) / 2; return m < chord - 0.12 && nlDelta(a, b, 45) > chord; }, hint: () => [note([2, 2.3], 'slow at first, then faster', 14)] },
  ],
}));

P.push(defineProbe<NlI, number>({
  id: 'constraints.nonlinear-extension/moment-arm', concept: 'constraints.nonlinear-extension', pattern: 'set-value', prompt: 'How fast does it shorten per radian here?', difficulty: 3,
  generate: (r) => ({ a: r.pick([0.8, 1, 1.2]), b: r.pick([0.3, 0.4, 0.5]), th: r.pick([30, 60, 90, 60, 90]) }),
  scene: ({ a, b, th }) => scene2([-2.5, -0.9, 2.4, 2.3], ...nlJoint([0, 0], 1, a, b, th), ...curl([0, 0], 0.32, 8, th - 8, 'accent'),
    txt([0.55, -0.55], `θ = ${th}°`, 'accent', 16), txt([-1.5, 2.0], '|dh/dθ| = ?', 'given', 18)),
  widget: () => ({ k: 'value', min: 0, max: 1.5, step: 0.02, start: 0, display: 'slider' }),
  tolerance: 0.05,
  truth: ({ a, b, th }) => cl(Math.round(nlArm(a, b, th) * 50) / 50),
  live: ({ a, b }, p) => (p > 0.01 ? [circ([0, 0], p, 'pred', false, true, 2)] : []),
  reveal: ({ a, b, th }) => {
    const p1: V2 = [-a, b], d = unitP(subP(nlP2(a, b, th), p1)), foot = addP(p1, mulP(d, -(p1[0] * d[0] + p1[1] * d[1])));
    return [seg([0, 0], clP(foot), 'truth', 3), truthText([1.2, 2.0], `arm = ${n(nlArm(a, b, th))}`, 18)];
  },
  hints: ({ a, b, th }) => {
    const p1: V2 = [-a, b], d = unitP(subP(nlP2(a, b, th), p1)), foot = addP(p1, mulP(d, -(p1[0] * d[0] + p1[1] * d[1])));
    return [
      [ring([0, 0], 0.25)],
      [note([1.2, 1.4], 'distance to tendon', 13)],
      [note([1.2, 1.0], `between ${n(b)} and ${n(cl(Math.hypot(a, b)))}`, 13)],
      [poly([[0, 0], clP(foot)], 'hint', 2.5, true), mark(clP(foot))],
    ];
  },
  misconceptions: [
    { test: (p, { b, th }) => th > 0 && Math.abs(p - b) < 0.04, hint: () => [note([0, -0.7], 'the arm grows with bending', 13)] },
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
  scene: ({ a, b, c, d }) => scene2([-3.6, -3.4, 9.6, 3.6], ...panel(-3, -3, 3, 3, [0, 0], 1, 'P_{1·}', 'P_{2·}', 1),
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
const CT_F = (i: CtI2): Fing => ({ o: [-12.5, 0], L: 3.4, r: i.r.map((x) => x * 0.5) });
P.push(defineProbe<CtI2, V2>({
  id: 'constraints.coupling-matrix/pull-one', concept: 'constraints.coupling-matrix', pattern: 'place-point', prompt: 'Pull tendon 1. Place (τ₁, τ₂).', difficulty: 3,
  generate: (r) => ({ r: [r.pick([0.5, 1, 1.5]), r.pick([0.5, 1, 1.5])], s: [r.sign(), r.sign()], f: r.pick([1, 2, 3]), s2: [r.sign(), r.sign()] }),
  scene: (i) => {
    const f = CT_F(i);
    return scene2([-15.2, -5.4, 6.2, 5.6], ...fingerEls(f),
      ...tendonEls(f, i.s2.map((x, k) => (x === i.s[k] ? -x : x)), 2, 'fixed', 0.12, '2', 1.5),
      ...tendonEls(f, i.s, 2, 'accent', 0, '1', 3),
      arr([f.o[0] - 1.2, f.o[1] + i.s[0]! * f.r[0]!], [f.o[0] - 2.4, f.o[1] + i.s[0]! * f.r[0]!], 'accent', `f = ${i.f}`, 3),
      ...[0, 1].map((k) => txt(addP(jp(f, k), [0.85, f.r[k]! + 0.4]), `r = ${n(i.r[k]!)}`, 'given', 13)),
      ...curl([-11.5, 3.6], 0.55, 20, 160, 'fixed'), txt([-9.6, 3.6], 'over top: +', 'fixed', 14),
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
      ...tendonEls(f, TL_SIDES[i.k]!, 2, 'accent', TL_LANE[i.k]!, String(i.k + 1), 3),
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
