// Vectors, part 1: arrows, sums, lengths, dot and cross products, bases, frames, lines in
// space, convexity, cones and hyperplanes. Every probe is a picture you predict into.
import {
  defineProbe, scene2, scene3, ring, nudge, note, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, snapTo, n, DEG, PI,
  type El2, type El3, type V2, type V3, type Rng, type Role, type Scene2, type Scene3,
} from '../kit.ts';
import {
  add, sub, scale, dot, norm, normalize, cross, cross2, angleBetween, project, perp2, polar,
  rank, fromCols, wrap, angleDiff, dist, homog, rotZ, rotX, mul, identity, type Mat,
} from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type View = readonly [number, number, number, number];
const P2 = (x: readonly number[]): V2 => [x[0]!, x[1]!];
const P3 = (x: readonly number[]): V3 => [x[0]!, x[1]!, x[2]!];
const VIEW: View = [-6, -4.5, 6, 4.5];
const gridEl: El2 = { k: 'grid', step: 1, role: 'fixed' };
const G = (view: View, ...els: (El2 | false | null | undefined)[]) => scene2(view, gridEl, ...els);
const arr = (from: V2, to: V2, role: Role = 'given', label?: string, width = 3): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const seg = (a: V2, b: V2, role: Role = 'hint', dash = false, width = 2): El2 => ({ k: 'segment', a, b, role, dash, width });
const poly = (pts: readonly V2[], role: Role, fill = false, closed = true, width = 2): El2 => ({ k: 'polyline', pts, role, fill, closed, width });
const txt = (at: V2, text: string, role: Role = 'given', size = 18): El2 => ({ k: 'text', at, text, role, size });
const dot2 = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const dir = (deg: number): V2 => [Math.cos(deg * DEG), Math.sin(deg * DEG)];
const fmtV = (v: readonly number[]) => `(${v.map((x) => n(x)).join(', ')})`;
const sgnTxt = (x: number) => (x < 0 ? `− ${n(-x)}` : `+ ${n(x)}`);
const near = (a: readonly number[], b: readonly number[], tol = 0.2) => dist(a, b) <= tol;
/** H3 bracket in the plane: a 2 × 2 amber box that holds the answer, never centred on it. */
const zone = (t: V2, h = 1): El2 => {
  const ox = Math.round(t[0] * 2) % 2 === 0 ? 0.4 : -0.4, oy = Math.round(t[1] * 2) % 2 === 0 ? -0.4 : 0.4;
  const c: V2 = [t[0] + ox * h, t[1] + oy * h];
  return poly([[c[0] - h, c[1] - h], [c[0] + h, c[1] - h], [c[0] + h, c[1] + h], [c[0] - h, c[1] + h]], 'hint', true);
};
/** A long line through c along d. */
const lineThrough = (c: V2, d: readonly number[], role: Role = 'hint', L = 16, dash = true): El2 => {
  const u = normalize(d);
  return seg([c[0] - u[0]! * L, c[1] - u[1]! * L], [c[0] + u[0]! * L, c[1] + u[1]! * L], role, dash, 1.6);
};
/** A filled circular sector from angle a0 sweeping `span` radians (signed). */
const sectorPts = (c: V2, r: number, a0: number, span: number): V2[] => {
  const k = Math.max(4, Math.ceil(Math.abs(span) / 0.15));
  return [c, ...Array.from({ length: k + 1 }, (_, i): V2 => [c[0] + r * Math.cos(a0 + (span * i) / k), c[1] + r * Math.sin(a0 + (span * i) / k)])];
};
const arcPts = (c: V2, r: number, a0: number, span: number): V2[] => sectorPts(c, r, a0, span).slice(1);
/** Clip a convex polygon to the half-plane nrm·(p − c) ≥ 0. */
function clipHalf(pts: readonly V2[], nrm: readonly number[], c: V2): V2[] {
  const out: V2[] = [], f = (p: V2) => nrm[0]! * (p[0] - c[0]) + nrm[1]! * (p[1] - c[1]);
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i]!, b = pts[(i + 1) % pts.length]!, fa = f(a), fb = f(b);
    if (fa >= 0) out.push(a);
    if ((fa >= 0) !== (fb >= 0)) { const t = fa / (fa - fb); out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]); }
  }
  return out;
}
const rect = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
/** The skew lattice a·u + b·v for integer a, b: amber guide lines. */
const lattice = (u: V2, v: V2, k = 4, role: Role = 'hint'): El2[] => {
  const out: El2[] = [];
  for (let i = -k; i <= k; i++) {
    out.push(seg(P2(add(scale(u, i), scale(v, -12))), P2(add(scale(u, i), scale(v, 12))), role, true, 1));
    out.push(seg(P2(add(scale(v, i), scale(u, -12))), P2(add(scale(v, i), scale(u, 12))), role, true, 1));
  }
  return out;
};
const angOf = (v: readonly number[]) => Math.atan2(v[1]!, v[0]!);
const deg = (r: number) => Math.round((r * 180) / PI);

// Picture panels for pick-picture probes: the main stage shows all four as A–D, each choice card one.
type Pic = (o: V2, s: number) => El2[];
const T = (o: V2, s: number, p: readonly number[]): V2 => [o[0] + s * p[0]!, o[1] + s * p[1]!];
const PANEL_O: V2[] = [[-4.3, 3.3], [4.3, 3.3], [-4.3, -3.3], [4.3, -3.3]];
const panelScene = (pics: Pic[], s = 0.95): Scene2 => scene2([-8.8, -6.8, 8.8, 6.8],
  ...pics.flatMap((pic, k) => [
    poly(rect(PANEL_O[k]![0] - 3.15, PANEL_O[k]![1] - 3.15, PANEL_O[k]![0] + 3.15, PANEL_O[k]![1] + 3.15), 'fixed', false, true, 1),
    txt([PANEL_O[k]![0] - 2.75, PANEL_O[k]![1] + 2.7], 'ABCD'[k]!, 'given', 18),
    ...pic(PANEL_O[k]!, s),
  ]));
const miniScene = (pic: Pic): Scene2 => scene2([-3.2, -3.2, 3.2, 3.2], ...pic([0, 0], 1));
/** Mini axes for a panel. */
const miniAxes = (o: V2, s: number): El2[] => [seg(T(o, s, [-2.9, 0]), T(o, s, [2.9, 0]), 'fixed', false, 1), seg(T(o, s, [0, -2.9]), T(o, s, [0, 2.9]), 'fixed', false, 1)];

// 3D helpers
const ar3 = (from: V3, to: V3, role: Role = 'given', label?: string, width = 3): El3 => ({ k: 'arrow3', from, to, role, width, ...(label ? { label } : {}) });
const floor3 = (size = 6): El3 => ({ k: 'floor', size, step: 0.5 });
const O3: V3 = [0, 0, 0];
const axes3 = (L = 2.6): El3[] => [
  { k: 'arrow3', from: O3, to: [L, 0, 0], role: 'x', width: 1.5, label: 'x' },
  { k: 'arrow3', from: O3, to: [0, L, 0], role: 'y', width: 1.5, label: 'y' },
  { k: 'arrow3', from: O3, to: [0, 0, L * 0.8], role: 'z', width: 1.5, label: 'z' },
];
/** H3 bracket in space: a faint amber box that holds the answer, off-centre. */
const zone3 = (t: V3, h = 0.7): El3 => ({ k: 'box3', g: homog(identity(3), [t[0] + h * 0.35, t[1] - h * 0.35, t[2] + h * 0.3]), half: [h, h, h], role: 'hint', opacity: 0.12 });
const seg3 = (a: V3, b: V3, role: Role = 'hint', dash = false): El3 => ({ k: 'segment3', a, b, role, dash });
const pt3 = (at: V3, role: Role = 'given', label?: string, size = 0.08): El3 => ({ k: 'point3', at, role, size, ...(label ? { label } : {}) });
const path3 = (pts: readonly V3[], role: Role = 'hint', closed = false): El3 => ({ k: 'path3', pts, role, closed });
const lerp3 = (a: readonly number[], b: readonly number[], t: number): V3 => P3(add(a, scale(sub(b, a), t)));
/** The arc that curls from direction a to direction b (radius r, about their common normal). */
function curl3(a: readonly number[], b: readonly number[], r = 0.9, steps = 14): V3[] {
  const ua = normalize(a), nb = normalize(sub(b, scale(ua, dot(b, ua)))), th = angleBetween(a, b);
  return Array.from({ length: steps + 1 }, (_, i) => P3(add(scale(ua, r * Math.cos((th * i) / steps)), scale(nb, r * Math.sin((th * i) / steps)))));
}
const parallelogram3 = (o: V3, u: readonly number[], v: readonly number[]): V3[] => [o, P3(add(o, u)), P3(add(add(o, u), v)), P3(add(o, v))];

// Sketch plots: x is the widget's axis in world units; values are drawn at y = value · ys.
const plotAxes = (x0: number, x1: number, y0: number, y1: number, xt: [number, string][], yt: [number, string][]): El2[] => [
  seg([x0, 0], [x1 + 0.2, 0], 'fixed', false, 1.4), seg([x0, y0], [x0, y1], 'fixed', false, 1.4),
  ...xt.flatMap(([x, s]): El2[] => [seg([x, -0.1], [x, 0.1], 'fixed', false, 1.2), txt([x, y0 < -0.5 ? -0.35 : -0.35], s, 'fixed', 12)]),
  ...yt.flatMap(([y, s]): El2[] => [seg([x0 - 0.1, y], [x0 + 0.1, y], 'fixed', false, 1.2), txt([x0 - 0.45, y], s, 'fixed', 12)]),
];
const samplesOf = (from: number, to: number, k: number, f: (x: number) => number) => Array.from({ length: k }, (_, i) => f(from + ((to - from) * i) / (k - 1)));
const rmsTo = (p: readonly number[], q: readonly number[]) => Math.sqrt(p.reduce((s, x, i) => s + (x - q[i]!) ** 2, 0) / p.length);

/** Two non-parallel integer arrows with comps in [-m, m]. */
function twoArrows(r: Rng, m: number, minAng = 25): [V2, V2] {
  for (;;) {
    const u: V2 = [r.int(-m, m), r.int(-m, m)], v: V2 = [r.int(-m, m), r.int(-m, m)];
    if (norm(u) < 1 || norm(v) < 1) continue;
    const a = angleBetween(u, v);
    if (a > minAng * DEG && a < PI - minAng * DEG) return [u, v];
  }
}
const inView = (p: readonly number[], v: View, pad = 0.4) => p[0]! >= v[0] + pad && p[0]! <= v[2] - pad && p[1]! >= v[1] + pad && p[1]! <= v[3] - pad;

// ═════════════ vectors.arrows ═════════════
type SameI = { v: V2; tail: V2; cands: V2[]; tails: V2[]; answer: number; kinds: string[] };
const arrowsSame = defineProbe<SameI, number>({
  id: 'vectors.arrows/same-arrow', concept: 'vectors.arrows', pattern: 'pick-picture', prompt: 'Which arrow is the same vector?', difficulty: 1,
  generate: (r) => {
    let a = 0, b = 0;
    do { a = r.sign() * r.int(1, 3); b = r.sign() * r.int(1, 3); } while (Math.abs(a) === Math.abs(b));
    const all: V2[] = [[a, b], [-a, -b], [b, a], [a + Math.sign(a), b]], kinds = ['same', 'flip', 'swap', 'long'];
    const { options, answer } = shuffled(r, 0, [1, 2, 3]);
    const cands = options.map((k) => all[k]!);
    const tails = cands.map((c): V2 => [-Math.round(c[0] / 2) + r.int(-1, 1), -Math.round(c[1] / 2) + r.int(-1, 1)]);
    return { v: [a, b], tail: [-Math.round(a / 2) - 1, -Math.round(b / 2)], cands, tails, answer, kinds: options.map((k) => kinds[k]!) };
  },
  scene: ({ v, tail }) => G([-5, -3.6, 5, 3.6], arr(tail, P2(add(tail, v)), 'given', 'v')),
  widget: ({ cands, tails }) => ({ k: 'choice', options: cands.map((c, k) => G([-4, -3.2, 4, 3.2], arr(tails[k]!, P2(add(tails[k]!, c)), 'accent'))) }),
  truth: ({ answer }) => answer,
  reveal: ({ v, tail }) => [truthArrow(tail, P2(add(tail, v)), fmtV(v))],
  hints: ({ v, tail }) => {
    const tip = P2(add(tail, v)), mid: V2 = [tail[0] + v[0], tail[1]];
    return [
      [ring(tail), ring(tip)],
      [ring(tail), note([0, 3.1], 'length + direction')],
      [nudge(tail, mid, n(v[0]))],
      [nudge(mid, tip, n(v[1]))],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'flip', hint: () => [note([0, 3.1], 'points backwards')] },
    { test: (p, i) => i.kinds[p] === 'swap', hint: () => [note([0, 3.1], 'x and y swapped')] },
    { test: (p, i) => i.kinds[p] === 'long', hint: ({ v, tail }) => [note([0, 3.1], 'count the steps'), nudge(tail, [tail[0] + v[0], tail[1]], n(v[0]))] },
  ],
});

type SlideI = { v: V2; P: V2; Q: V2 };
const arrowsSlide = defineProbe<SlideI, V2>({
  id: 'vectors.arrows/slide-tip', concept: 'vectors.arrows', pattern: 'place-point', prompt: 'Same arrow from Q: where is its tip?', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const v: V2 = [r.sign() * r.int(1, 3), r.sign() * r.int(1, 3)];
      const P: V2 = [r.int(-5, -2), r.int(-3, 1)], Q: V2 = [r.int(0, 3), r.int(-3, 2)];
      if (inView(add(P, v), VIEW, 0.6) && inView(add(Q, v), VIEW, 0.6) && inView(sub(Q, v), VIEW, 0.2) && !near(add(Q, v), add(P, v), 0.1)) return { v, P, Q };
    }
  },
  scene: ({ v, P, Q }) => G(VIEW, arr(P, P2(add(P, v)), 'given', 'v'), dot2(Q, 'accent', 'Q', 7)),
  widget: ({ Q }) => ({ k: 'point', start: Q, snap: 0.5 }),
  truth: ({ v, Q }) => P2(add(Q, v)),
  reveal: ({ v, Q }) => [truthArrow(Q, P2(add(Q, v)), 'v'), truthPoint(P2(add(Q, v)))],
  hints: ({ v, P, Q }) => [
    [ring(P), ring(P2(add(P, v)))],
    [ring(Q), note([Q[0], Q[1] - 0.7], 'copy the steps', 14)],
    [zone(P2(add(Q, v)))],
    [nudge(Q, [Q[0] + v[0], Q[1]], n(v[0]))],
  ],
  misconceptions: [
    { test: (p, { v, Q }) => near(p, sub(Q, v), 0.1), hint: ({ Q }) => [note([Q[0], Q[1] + 0.8], 'same direction', 14)] },
    { test: (p, { v, P }) => near(p, add(P, v), 0.1), hint: ({ Q }) => [ring(Q), note([Q[0], Q[1] + 0.8], 'start at Q', 14)] },
    { test: (p, { v, Q }) => near(p, [Q[0] + v[1], Q[1] + v[0]], 0.1), hint: ({ Q }) => [note([Q[0], Q[1] + 0.8], 'x step first', 14)] },
  ],
});

// ═════════════ vectors.add ═════════════
type AddI = { a: V2; b: V2; S: V2 };
const addTipTail = defineProbe<AddI, V2>({
  id: 'vectors.add/tip-to-tail', concept: 'vectors.add', pattern: 'place-point', prompt: 'Where is the tip of a + b?', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const [a, b] = twoArrows(r, 3, 20);
      const S: V2 = [r.int(-5, 3), r.int(-4, 3)];
      const s = add(a, b);
      if (inView(s, VIEW, 0.6) && norm(s) >= 1 && inView(add(S, b), VIEW, 0.4) && inView(a, VIEW, 0.6) && dist(S, a) > 1.5 && dist(S, [0, 0]) > 1 && inView(sub(a, b), VIEW, -3)) return { a, b, S };
    }
  },
  scene: ({ a, b, S }) => G(VIEW, arr([0, 0], a, 'given', 'a'), arr(S, P2(add(S, b)), 'accent', 'b')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ a, b }) => P2(add(a, b)),
  reveal: ({ a, b }) => [truthArrow(a, P2(add(a, b)), 'b'), truthArrow([0, 0], P2(add(a, b)), 'a + b')],
  hints: ({ a, b, S }) => [
    [ring(a)],
    [nudge(S, a, 'slide b here')],
    [zone(P2(add(a, b)))],
    [nudge(a, [a[0] + b[0], a[1]], n(b[0]))],
  ],
  misconceptions: [
    { test: (p, { a, b }) => near(p, sub(a, b), 0.1), hint: ({ a }) => [note([a[0], a[1] + 0.8], 'b forwards', 14)] },
    { test: (p, { a }) => near(p, a, 0.1), hint: ({ a }) => [note([a[0], a[1] + 0.8], 'then walk b', 14)] },
  ],
});

const addParallelogram = defineProbe<{ a: V2; b: V2 }, V2>({
  id: 'vectors.add/parallelogram', concept: 'vectors.add', pattern: 'place-vector', prompt: 'Draw a + b from the origin.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [a, b] = twoArrows(r, 3, 30);
      const s = add(a, b);
      if (inView(s, VIEW, 0.6) && norm(s) >= 1.5 && !near(s, [1, 0.5], 0.3)) return { a, b };
    }
  },
  scene: ({ a, b }) => G(VIEW, arr([0, 0], a, 'given', 'a'), arr([0, 0], b, 'given', 'b')),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ a, b }) => P2(add(a, b)),
  reveal: ({ a, b }) => [seg(a, P2(add(a, b)), 'truth', true), seg(b, P2(add(a, b)), 'truth', true), truthArrow([0, 0], P2(add(a, b)), 'a + b')],
  hints: ({ a, b }) => [
    [ring(a), ring(b)],
    [nudge(a, P2(add(a, scale(b, 0.45))), 'b from a')],
    [zone(P2(add(a, b)))],
    [seg(a, P2(add(a, b)), 'hint', true), note(P2(add(a, scale(b, 0.5))), 'copy of b', 13)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => near(p, sub(a, b), 0.1) || near(p, sub(b, a), 0.1), hint: () => [note([0, 4], 'add, not subtract')] },
  ],
});

// ═════════════ vectors.scale ═════════════
type ScI = { v: V2; k: number };
const scaleFlip = defineProbe<ScI, V2>({
  id: 'vectors.scale/flip-stretch', concept: 'vectors.scale', pattern: 'place-vector', prompt: 'Draw k·v from the origin.', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const v: V2 = [r.int(-3, 3), r.int(-3, 3)], k = r.pick([-2, -1.5, -1, -0.5, 0.5, 1.5, 2]);
      if (norm(v) >= 1.4 && inView(scale(v, k), VIEW, 0.5) && inView(v, VIEW, 0.5)) return { v, k };
    }
  },
  scene: ({ v, k }) => G(VIEW, arr([0, 0], v, 'given', 'v'), txt([-4, 3.8], `k = ${n(k)}`, 'given', 22)),
  widget: ({ v }) => ({ k: 'vector', from: [0, 0], start: v, snap: 0.5 }),
  truth: ({ v, k }) => P2(scale(v, k)),
  reveal: ({ v, k }) => [truthArrow([0, 0], P2(scale(v, k)), `${n(k)}v`)],
  hints: ({ v, k }) => [
    [ring(v)],
    [nudge([0, 0], P2(scale(normalize(v), k < 0 ? -1.4 : 1.4)), k < 0 ? 'flipped' : 'same way')],
    [lineThrough([0, 0], v)],
    [...Array.from({ length: Math.round(Math.abs(k) * 2) }, (_, j) => mark(P2(scale(v, (Math.sign(k) * (j + 1)) / 2)))), note([-4, 3.0], 'half-v steps', 14)],
  ],
  misconceptions: [
    { test: (p, { v, k }) => near(p, scale(v, -k), 0.1), hint: ({ k }) => [note([-4, 3.0], k < 0 ? 'negative flips' : 'positive keeps way', 14)] },
    { test: (p, { v, k }) => near(p, scale(v, 1 / k), 0.1) && Math.abs(k) !== 1, hint: ({ k }) => [note([-4, 3.0], `times ${n(k)}`, 14)] },
  ],
});

type FacI = { v: V2; k: number; Tw: V2 };
const scaleFactor = defineProbe<FacI, number>({
  id: 'vectors.scale/what-factor', concept: 'vectors.scale', pattern: 'set-value', prompt: 'w = k·v. What is k?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const v: V2 = [r.int(-2, 2), r.int(-2, 2)], k = r.pick([-3, -2, -1.5, -1, -0.5, 0.5, 1.5, 2, 2.5, 3]);
      if (norm(v) < 1) continue;
      const off = P2(scale(perp2(normalize(v)), r.sign() * 2.2)), Tw: V2 = [Math.round(off[0] - (k * v[0]) / 2), Math.round(off[1] - (k * v[1]) / 2)];
      if (inView(v, VIEW) && inView(Tw, VIEW) && inView(add(Tw, scale(v, k)), VIEW) && dist(Tw, [0, 0]) > 1.2) return { v, k, Tw };
    }
  },
  scene: ({ v, k, Tw }) => G(VIEW, arr([0, 0], v, 'given', 'v'), arr(Tw, P2(add(Tw, scale(v, k))), 'accent', 'w')),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ k }) => k,
  reveal: ({ v, k, Tw }) => [truthText(P2(add(Tw, scale(v, k / 2 + 0.0))), `w = ${n(k)}v`, 18)],
  hints: ({ v, k, Tw }) => {
    const m = Math.floor(Math.abs(k));
    return [
      [ring(v), ring(P2(add(Tw, scale(v, k))))],
      [note([0, 4], k < 0 ? 'opposite way: k < 0' : 'same way: k > 0', 15)],
      [note([0, -4], `|k| from ${m} to ${m + 1}`, 15)],
      Array.from({ length: Math.max(1, m) }, (_, j) => arr(P2(add(Tw, scale(v, Math.sign(k) * j))), P2(add(Tw, scale(v, Math.sign(k) * (j + 1)))), 'hint', undefined, 2)),
    ];
  },
  misconceptions: [{ test: (p, { k }) => p === -k, hint: () => [note([0, 4], 'check the direction', 15)] }],
});

// ═════════════ vectors.length ═════════════
const lengthSlider = defineProbe<{ v: V2 }, number>({
  id: 'vectors.length/pythagoras', concept: 'vectors.length', pattern: 'set-value', prompt: 'How long is the arrow?', difficulty: 1,
  generate: (r) => {
    if (r() < 0.35) { const t = r.pick([[3, 4], [4, 3]] as const); return { v: [r.sign() * t[0], r.sign() * t[1]] as V2 }; }
    let v: V2; do v = [r.sign() * r.int(1, 5), r.sign() * r.int(1, 4)]; while (Math.abs(v[0]) + Math.abs(v[1]) < 3); return { v };
  },
  scene: ({ v }) => G(VIEW, arr([0, 0], v, 'given', fmtV(v))),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ v }) => snapTo(norm(v), 0.1),
  tolerance: 0.1,
  reveal: ({ v }) => [truthText([v[0] / 2 - 1.2 * Math.sign(v[1] || 1) * 0.6, v[1] / 2 + 0.6], `‖v‖ ≈ ${n(norm(v), 1)}`, 18)],
  hints: ({ v }) => {
    const s = v[0] ** 2 + v[1] ** 2, f = Math.floor(Math.sqrt(s));
    return [
      [ring(P2(scale(v, 0.5)), 0.6)],
      [seg([0, 0], [v[0], 0], 'hint', true), seg([v[0], 0], v, 'hint', true), note([v[0] / 2, -0.5 * Math.sign(v[1])], n(Math.abs(v[0])), 14), note([v[0] + 0.5 * Math.sign(v[0]), v[1] / 2], n(Math.abs(v[1])), 14)],
      [note([0, 4], `${f} < ‖v‖ < ${f + 1}`, 15)],
      [note([0, -4], `${v[0] ** 2} + ${v[1] ** 2} = ${s}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { v }) => Math.abs(p - (Math.abs(v[0]) + Math.abs(v[1]))) < 0.05, hint: () => [note([0, 4], 'straight, not around', 15)] },
    { test: (p, { v }) => Math.abs(p - (v[0] ** 2 + v[1] ** 2)) < 0.05, hint: () => [note([0, 4], 'take the root', 15)] },
  ],
});

type OrdI = { vs: V2[]; tails: V2[]; shown: number[] };
const ORD_C: V2[] = [[-3.2, 2.1], [2.8, 2.1], [-3.2, -2.3], [2.8, -2.3]];
const lengthOrder = defineProbe<OrdI, number[]>({
  id: 'vectors.length/order', concept: 'vectors.length', pattern: 'order-steps', prompt: 'Order the arrows, shortest first.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const vs: V2[] = Array.from({ length: 4 }, (): V2 => [r.int(-3, 3), r.int(-2, 2)]);
      const L = vs.map((v) => v[0] ** 2 + v[1] ** 2).sort((a, b) => a - b);
      if (L[0]! < 2 || L.some((x, i) => i > 0 && x - L[i - 1]! < 2)) continue;
      const shown = r.shuffle([0, 1, 2, 3]);
      if (shown.every((x, i) => x === i)) continue;
      return { vs, tails: vs.map((v, k): V2 => [ORD_C[k]![0] - Math.round(v[0] / 2), ORD_C[k]![1] - Math.round(v[1] / 2)]), shown };
    }
  },
  scene: ({ vs, tails }) => G(VIEW, ...vs.map((v, k) => arr(tails[k]!, P2(add(tails[k]!, v)), 'given', 'ABCD'[k]))),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => 'ABCD'[k]!) }),
  truth: ({ vs, shown }) => shown.map((_, j) => j).sort((a, b) => norm(vs[shown[a]!]!) - norm(vs[shown[b]!]!)),
  reveal: ({ vs, tails }) => vs.map((v, k) => truthText([tails[k]![0] + v[0] / 2, tails[k]![1] + v[1] / 2 - 0.55], n(norm(v), 1), 15)),
  hints: ({ vs, tails }) => {
    const L = vs.map((v) => norm(v)), lo = L.indexOf(Math.min(...L));
    return [
      vs.map((v, k) => ring(P2(add(tails[k]!, scale(v, 0.5))), 0.7)),
      vs.flatMap((v, k) => [seg(tails[k]!, [tails[k]![0] + v[0], tails[k]![1]], 'hint', true), seg([tails[k]![0] + v[0], tails[k]![1]], P2(add(tails[k]!, v)), 'hint', true)]),
      [note([tails[lo]![0] + vs[lo]![0] / 2, tails[lo]![1] + vs[lo]![1] / 2 + 0.7], 'shortest', 14)],
      vs.map((v, k) => note([tails[k]![0] + v[0] / 2, tails[k]![1] + v[1] / 2 - 0.6], `${v[0] ** 2}+${v[1] ** 2}`, 13)),
    ];
  },
});

// ═════════════ vectors.unit ═════════════
const UV: View = [-4.5, -3.4, 4.5, 3.4];
const unitShrink = defineProbe<{ v: V2 }, V2>({
  id: 'vectors.unit/shrink', concept: 'vectors.unit', pattern: 'place-point', prompt: 'Shrink v to length 1: tip?', difficulty: 2,
  generate: (r) => {
    let v: V2; do v = [r.int(-4, 4), r.int(-3, 3)]; while (norm(v) < 2 || v[0] === 0 || v[1] === 0 && r() < 0.6); return { v };
  },
  scene: ({ v }) => G(UV, arr([0, 0], v, 'given', 'v')),
  widget: ({ v }) => ({ k: 'point', start: P2(scale(v, 0.75)) }),
  truth: ({ v }) => P2(normalize(v)),
  tolerance: 0.2,
  reveal: ({ v }) => [{ k: 'circle', c: [0, 0], r: 1, role: 'truth', dash: true }, truthArrow([0, 0], P2(normalize(v)), 'v̂')],
  hints: ({ v }) => [
    [ring(v)],
    [nudge([0.15 * Math.sign(-v[1] || 1), 0.15 * Math.sign(v[0] || 1)], P2(add([0.15 * Math.sign(-v[1] || 1), 0.15 * Math.sign(v[0] || 1)], scale(normalize(v), 0.6))), 'same way')],
    [{ k: 'circle', c: [0, 0], r: 1, role: 'hint', dash: true, label: 'length 1' }],
    [note([0, -2.9], `v ÷ ${n(norm(v), 2)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { v }) => near(p, scale(v, 1 / (Math.abs(v[0]) + Math.abs(v[1]))), 0.15), hint: () => [note([0, 2.9], 'divide by length', 15)] },
    { test: (p, { v }) => near(p, [Math.sign(v[0]), Math.sign(v[1])], 0.15), hint: () => [note([0, 2.9], 'length 1, not steps', 15)] },
  ],
});

type UPick = { cands: V2[]; answer: number; kinds: string[] };
const unitPick = defineProbe<UPick, number>({
  id: 'vectors.unit/which-unit', concept: 'vectors.unit', pattern: 'pick-picture', prompt: 'Which arrow has length 1?', difficulty: 1,
  generate: (r) => {
    const th = () => r.pick([15, 30, 60, 75, 105, 120, 150, 165, 195, 210, 240, 255, 285, 300, 330, 345]);
    const all: V2[] = [dir(th()), [r.sign(), r.sign()], P2(scale(dir(th()), 0.5)), P2(scale(dir(th()), 1.6))];
    const { options, answer } = shuffled(r, 0, [1, 2, 3]);
    return { cands: options.map((k) => all[k]!), answer, kinds: options.map((k) => ['unit', 'ones', 'short', 'long'][k]!) };
  },
  scene: () => scene2([-3, -1.8, 3, 1.8], { k: 'grid', step: 0.5, role: 'fixed' }, arr([-0.5, -0.6], [0.5, -0.6], 'accent', undefined, 3), txt([0, -1.05], 'length 1', 'accent', 16)),
  widget: ({ cands }) => ({ k: 'choice', options: cands.map((c) => scene2([-1.8, -1.8, 1.8, 1.8], { k: 'grid', step: 0.5, role: 'fixed' }, arr([0, 0], c, 'given'))) }),
  truth: ({ answer }) => answer,
  reveal: () => [{ k: 'circle', c: [0, 0.2], r: 1, role: 'truth', dash: true }, truthText([0, 1.45], 'all unit tips', 15)],
  hints: () => [
    [ring([0, -0.6], 0.75)],
    [note([0, 1.4], 'length, not steps', 15)],
    [{ k: 'circle', c: [0, 0.2], r: 1, role: 'hint', dash: true }, dot2([0, 0.2], 'hint')],
    [note([1.9, 1.3], 'x² + y² = 1', 14)],
  ],
  misconceptions: [{ test: (p, i) => i.kinds[p] === 'ones', hint: () => [note([0, 1.4], 'that is √2 long', 15)] }],
});

// ═════════════ vectors.components ═════════════
type CompI = { v: V2; Tl: V2; ax: 0 | 1 };
const compStep = defineProbe<CompI, number>({
  id: 'vectors.components/axis-step', concept: 'vectors.components', pattern: 'set-value', prompt: 'How many steps along that axis?', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const v: V2 = [r.sign() * r.int(1, 5), r.sign() * r.int(1, 4)], Tl: V2 = [r.int(-5, 5), r.int(-4, 4)];
      const ax = r.pick([0, 1] as const), tip = add(Tl, v);
      if (inView(tip, VIEW, 0.5) && Tl[0] !== 0 && Tl[1] !== 0 && tip[ax] !== v[ax]) return { v, Tl, ax };
    }
  },
  scene: ({ v, Tl, ax }) => G(VIEW, arr(Tl, P2(add(Tl, v)), 'given', 'v'), txt([0, 4.0], `${ax ? 'y' : 'x'} step = ?`, 'accent', 20)),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, start: 0, display: 'slider' }),
  truth: ({ v, ax }) => v[ax],
  reveal: ({ v, Tl, ax }) => {
    const e: V2 = ax ? [Tl[0], Tl[1] + v[1]] : [Tl[0] + v[0], Tl[1]];
    return [arr(Tl, e, 'truth', n(v[ax]), 3)];
  },
  hints: ({ v, Tl, ax }) => {
    const e: V2 = ax ? [Tl[0], Tl[1] + v[1]] : [Tl[0] + v[0], Tl[1]];
    const d = Math.sign(v[ax]), word = ax ? (d > 0 ? 'up: +' : 'down: −') : (d > 0 ? 'right: +' : 'left: −');
    const lo = v[ax] - 1 - (Math.abs(v[ax]) % 2);
    return [
      [ring(Tl), ring(P2(add(Tl, v)))],
      [nudge(Tl, P2(add(Tl, ax ? [0, d * 0.9] : [d * 0.9, 0])), word)],
      [note([0, -4.0], `${n(lo)} to ${n(lo + 3)}`, 15)],
      [seg(Tl, e, 'hint', true, 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, { v, Tl, ax }) => p === Tl[ax] + v[ax], hint: () => [note([0, -4.0], 'from the tail', 15)] },
    { test: (p, { v, ax }) => p === -v[ax], hint: () => [note([0, -4.0], 'which way?', 15)] },
    { test: (p, { v, ax }) => p === v[1 - ax] && v[0] !== v[1], hint: ({ ax }) => [note([0, -4.0], `the ${ax ? 'y' : 'x'} axis`, 15)] },
  ],
});

type RebI = { S: V2; p: number; q: number };
const compRebuild = defineProbe<RebI, V2>({
  id: 'vectors.components/walk-steps', concept: 'vectors.components', pattern: 'place-point', prompt: 'Walk the steps from S. Where?', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const S: V2 = [r.int(-4, 4), r.int(-3, 3)], p = r.sign() * r.int(1, 5), q = r.sign() * r.int(1, 4);
      if (inView([S[0] + p, S[1] + q], VIEW, 0.5) && p !== q && inView([S[0] + q, S[1] + p], VIEW, -2)) return { S, p, q };
    }
  },
  scene: ({ S, p, q }) => G(VIEW, arr([-5.5, -4], [-4.5, -4], 'x', 'x̂', 2.5), arr([-5.5, -4], [-5.5, -3], 'y', 'ŷ', 2.5), dot2(S, 'accent', 'S', 7),
    txt([0, 4.0], `${n(p)}x̂ ${q < 0 ? '−' : '+'} ${n(Math.abs(q))}ŷ`, 'accent', 22)),
  widget: ({ S }) => ({ k: 'point', start: S, snap: 0.5 }),
  truth: ({ S, p, q }) => [S[0] + p, S[1] + q],
  reveal: ({ S, p, q }) => [arr(S, [S[0] + p, S[1]], 'truth', `${n(p)}x̂`, 2.5), arr([S[0] + p, S[1]], [S[0] + p, S[1] + q], 'truth', `${n(q)}ŷ`, 2.5), truthPoint([S[0] + p, S[1] + q])],
  hints: ({ S, p, q }) => [
    [ring(S)],
    [nudge(S, [S[0] + Math.sign(p) * 1, S[1]], 'x̂ first')],
    [zone([S[0] + p, S[1] + q])],
    [arr(S, [S[0] + p, S[1]], 'hint', `${n(p)}x̂`, 2.5)],
  ],
  misconceptions: [
    { test: (x, { S, p, q }) => near(x, [S[0] + q, S[1] + p], 0.1), hint: ({ S }) => [note([S[0], S[1] - 0.7], 'x̂ is sideways', 14)] },
    { test: (x, { S, p, q }) => near(x, [S[0] + p, S[1] - q], 0.1) || near(x, [S[0] - p, S[1] + q], 0.1), hint: ({ S }) => [note([S[0], S[1] - 0.7], 'mind the signs', 14)] },
  ],
});

// ═════════════ vectors.space ═════════════
const SPACE_VIEW = { distance: 9, target: [0, 0, 0.6] as V3 };
const spaceTip = defineProbe<{ v: V3 }, V3>({
  id: 'vectors.space/place-tip', concept: 'vectors.space', pattern: 'place-point', prompt: 'Place the tip of the 3D arrow.', difficulty: 1,
  generate: (r) => ({ v: [r.sign() * r.int(1, 2), r.sign() * r.int(1, 2), r.pick([-1, 1, 2])] }),
  scene: ({ v }) => scene3([floor3(6), ...axes3(2.6), { k: 'text3', at: [0, 0, 2.7], text: `v = ${fmtV(v)}`, role: 'accent' }], SPACE_VIEW),
  widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.5 }),
  truth: ({ v }) => v,
  tolerance: 0.25,
  reveal: ({ v }) => [ar3(O3, v, 'truth', 'v'), path3([O3, [v[0], 0, 0], [v[0], v[1], 0], v], 'truth')],
  hints: ({ v }) => [
    [ring3(O3, 0.3)],
    [nudge3(O3, [v[0], 0, 0], 'x first')],
    [path3([O3, [v[0], 0, 0], [v[0], v[1], 0]])],
    [pt3([v[0], v[1], 0], 'hint'), nudge3([v[0], v[1], 0], [v[0], v[1], v[2] * 0.6], v[2] > 0 ? `up ${v[2]}` : `down ${-v[2]}`)],
  ],
  misconceptions: [
    { test: (p, { v }) => near(p, [v[1], v[0], v[2]], 0.25) && v[0] !== v[1], hint: () => [note3([0, 0, 3.1], 'x before y')] },
    { test: (p, { v }) => near(p, [v[0], v[1], -v[2]], 0.25), hint: () => [note3([0, 0, 3.1], 'z: + is up')] },
  ],
});

const spaceAdd = defineProbe<{ a: V3; b: V3 }, V3>({
  id: 'vectors.space/add-3d', concept: 'vectors.space', pattern: 'place-point', prompt: 'Place the tip of a + b.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 2)], b: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(-1, 1)];
      const s = add(a, b);
      if (norm(a) >= 1.4 && norm(b) >= 1.4 && s.every((x) => Math.abs(x) <= 3) && s[2]! >= -1 && norm(s) >= 1 && angleBetween(a, b) > 0.4 && angleBetween(a, b) < 2.7) return { a, b };
    }
  },
  scene: ({ a, b }) => scene3([floor3(7), ...axes3(1.2), ar3(O3, a, 'given', 'a'), ar3(O3, b, 'accent', 'b')], SPACE_VIEW),
  widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.5 }),
  truth: ({ a, b }) => P3(add(a, b)),
  tolerance: 0.25,
  reveal: ({ a, b }) => [ar3(a, P3(add(a, b)), 'truth', 'b'), ar3(O3, P3(add(a, b)), 'truth', 'a + b')],
  hints: ({ a, b }) => [
    [ring3(a, 0.3)],
    [nudge3(a, lerp3(a, add(a, b), 0.45), 'b from a')],
    [zone3(P3(add(a, b)))],
    [note3([a[0], a[1], a[2] + 0.5], `x: ${n(a[0])} ${sgnTxt(b[0])} = ${n(a[0] + b[0])}`)],
  ],
  misconceptions: [{ test: (p, { a, b }) => near(p, sub(a, b), 0.25), hint: ({ a }) => [note3([a[0], a[1], a[2] + 0.5], 'add, not subtract')] }],
});

// ═════════════ vectors.linear-combination ═════════════
const comboTxt = (a: number, u: string, b: number, v: string) => `${n(a)}${u} ${b < 0 ? '−' : '+'} ${n(Math.abs(b))}${v}`;
type LcI = { u: V2; v: V2; a: number; b: number };
const lcPlace = defineProbe<LcI, V2>({
  id: 'vectors.linear-combination/place-tip', concept: 'vectors.linear-combination', pattern: 'place-point', prompt: 'Place the tip of the mix.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [u, v] = twoArrows(r, 2, 35), a = r.pick([-2, -1, -0.5, 0.5, 1, 1.5, 2]), b = r.pick([-1.5, -1, -0.5, 0.5, 1, 2]);
      const t = add(scale(u, a), scale(v, b));
      if (a !== b && inView(t, VIEW, 0.5) && norm(t) > 1 && inView(scale(u, a), VIEW, 0.3) && Math.abs(a) * norm(u) >= 1) return { u, v, a, b };
    }
  },
  scene: ({ u, v, a, b }) => G(VIEW, arr([0, 0], u, 'given', 'u'), arr([0, 0], v, 'given', 'v'), txt([-3.6, 3.9], comboTxt(a, 'u', b, 'v'), 'accent', 22)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ u, v, a, b }) => P2(add(scale(u, a), scale(v, b))),
  reveal: ({ u, v, a, b }) => [arr([0, 0], P2(scale(u, a)), 'truth', `${n(a)}u`, 2.5), arr(P2(scale(u, a)), P2(add(scale(u, a), scale(v, b))), 'truth', `${n(b)}v`, 2.5), truthPoint(P2(add(scale(u, a), scale(v, b))))],
  hints: ({ u, v, a, b }) => [
    [ring(u), ring(v)],
    [nudge([0, 0], P2(scale(u, a * Math.min(1, 1.2 / (Math.abs(a) * norm(u))))), `${n(a)}u first`)],
    lattice(u, v, 5),
    [arr([0, 0], P2(scale(u, a)), 'hint', `${n(a)}u`, 2.5)],
  ],
  misconceptions: [
    { test: (p, { u, v, a, b }) => near(p, add(scale(u, b), scale(v, a)), 0.1), hint: () => [note([-3.6, 3.1], 'a goes with u', 15)] },
    { test: (p, { u, v, a, b }) => near(p, add(scale(u, a), scale(v, -b)), 0.1) || near(p, add(scale(u, -a), scale(v, b)), 0.1), hint: () => [note([-3.6, 3.1], 'mind the signs', 15)] },
  ],
});

const lcWeight = defineProbe<LcI, number>({
  id: 'vectors.linear-combination/find-weight', concept: 'vectors.linear-combination', pattern: 'set-value', prompt: 'Which weight on u reaches W?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [u, v] = twoArrows(r, 2, 40), a = r.pick([-2.5, -2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2, 2.5]), b = r.pick([-1.5, -1, 1, 1.5, 2]);
      const t = add(scale(u, a), scale(v, b));
      if (inView(t, VIEW, 0.5) && inView(scale(u, a), VIEW, 0.3) && norm(t) > 1) return { u, v, a, b };
    }
  },
  scene: ({ u, v, a, b }) => G(VIEW, arr([0, 0], u, 'given', 'u'), arr([0, 0], v, 'given', 'v'), dot2(P2(add(scale(u, a), scale(v, b))), 'accent', 'W', 7),
    txt([-3.4, 3.9], `W = ?u ${b < 0 ? '−' : '+'} ${n(Math.abs(b))}v`, 'accent', 22)),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ a }) => a,
  reveal: ({ u, v, a, b }) => [arr([0, 0], P2(scale(u, a)), 'truth', `${n(a)}u`, 2.5), arr(P2(scale(u, a)), P2(add(scale(u, a), scale(v, b))), 'truth', undefined, 2.5)],
  hints: ({ u, v, a, b }) => {
    const W = P2(add(scale(u, a), scale(v, b)));
    return [
      [ring(W)],
      [nudge(W, P2(add(W, scale(v, -b * 0.5))), `undo ${n(b)}v`)],
      [lineThrough([0, 0], u)],
      [arr(W, P2(scale(u, a)), 'hint', `−${n(b)}v`.replace('−−', '+'), 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => p === b && a !== b, hint: () => [note([-3.4, 3.1], 'that is v’s weight', 15)] },
    { test: (p, { a }) => p === -a, hint: () => [note([-3.4, 3.1], 'which way along u?', 15)] },
  ],
});

const probesA = [arrowsSame, arrowsSlide, addTipTail, addParallelogram, scaleFlip, scaleFactor, lengthSlider, lengthOrder, unitShrink, unitPick, compStep, compRebuild, spaceTip, spaceAdd, lcPlace, lcWeight];
export const probes = [...probesA];
