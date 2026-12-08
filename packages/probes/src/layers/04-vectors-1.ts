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
const lattice = (u: V2, v: V2, k = 4, role: Role = 'hint', width = 1): El2[] => {
  const out: El2[] = [];
  for (let i = -k; i <= k; i++) {
    out.push(seg(P2(add(scale(u, i), scale(v, -12))), P2(add(scale(u, i), scale(v, 12))), role, true, width));
    out.push(seg(P2(add(scale(v, i), scale(u, -12))), P2(add(scale(v, i), scale(u, 12))), role, true, width));
  }
  return out;
};
const angOf = (v: readonly number[]) => Math.atan2(v[1]!, v[0]!);
/** A spot 0.65 off the point m, square to d, on the side farther from `avoid` (another label's centre). */
/** Where a short word next to point c sits clearest of the given segments, inside |x| ≤ xm, |y| ≤ ym
 *  (two rings of 8 spots round c; text is wide, so horizontal gaps count for half). */
const freeSpot = (c: V2, segs: readonly (readonly [V2, V2])[], xm: number, ym: number): V2 => {
  const gap = (q: V2, a: V2, b: V2) => {
    const d = [b[0] - a[0], b[1] - a[1]], L = d[0]! * d[0]! + d[1]! * d[1]!, t = L ? Math.max(0, Math.min(1, ((q[0] - a[0]) * d[0]! + (q[1] - a[1]) * d[1]!) / L)) : 0;
    return Math.hypot(0.5 * (q[0] - a[0] - t * d[0]!), q[1] - a[1] - t * d[1]!);
  };
  const spots = [1, 0.6].flatMap((r) => Array.from({ length: 8 }, (_, k): V2 => [c[0] + r * Math.cos(k * PI / 4), c[1] + 0.68 * r * Math.sin(k * PI / 4)]))
    .filter((q) => Math.abs(q[0]) <= xm && Math.abs(q[1]) <= ym);
  return spots.reduce((best, q) => (Math.min(...segs.map(([a, b]) => gap(q, a, b))) > Math.min(...segs.map(([a, b]) => gap(best, a, b))) ? q : best), spots[0] ?? c);
};
const awayFrom = (m: V2, d: readonly number[], avoid: V2): V2 => {
  const nn = perp2(normalize(d)), p: V2 = [m[0] + 0.65 * nn[0], m[1] + 0.65 * nn[1]], q: V2 = [m[0] - 0.65 * nn[0], m[1] - 0.65 * nn[1]];
  return dist(p, avoid) >= dist(q, avoid) ? p : q;
};
/** Unit normal of the edge a → a + b, pointing away from the origin (the outside of triangle 0, a, a + b). */
const outN = (a: readonly number[], b: readonly number[]): V2 => { const nn = perp2(normalize(b)); return P2(scale(nn, dot(nn, a) < 0 ? -1 : 1)); };
const deg = (r: number) => Math.round((r * 180) / PI);

// Picture panels for pick-picture probes: the main stage shows all four as A–D, each choice card one.
type Pic = (o: V2, s: number) => El2[];
const T = (o: V2, s: number, p: readonly number[]): V2 => [o[0] + s * p[0]!, o[1] + s * p[1]!];
const PANEL_O: V2[] = [[-10.5, 0], [-3.5, 0], [3.5, 0], [10.5, 0]];
/** Where panel-wide hint notes go (above the row of panels). */
const PANEL_NOTE: V2 = [0, 3.75];
/** Where misconception notes go (below the panels). */
const PANEL_MISC: V2 = [0, -3.75];
const panelScene = (pics: Pic[], s = 0.95): Scene2 => scene2([-14.1, -4.3, 14.1, 4.3],
  ...pics.flatMap((pic, k) => [
    poly(rect(PANEL_O[k]![0] - 3.15, PANEL_O[k]![1] - 3.15, PANEL_O[k]![0] + 3.15, PANEL_O[k]![1] + 3.15), 'fixed', false, true, 1),
    txt([PANEL_O[k]![0] - 2.75, PANEL_O[k]![1] + 2.7], 'ABCD'[k]!, 'given', 18),
    ...pic(PANEL_O[k]!, s),
  ]));
const miniScene = (pic: Pic): Scene2 => scene2([-3.2, -3.2, 3.2, 3.2], ...pic([0, 0], 1));
/** The dashed edge of a panel's window (±2.9): a region that reaches it goes on beyond it. */
const windowEdge = (o: V2, s: number): El2 => ({ k: 'polyline', pts: rect(-2.9, -2.9, 2.9, 2.9).map((p) => T(o, s, p)), role: 'fixed', closed: true, width: 1, dash: true });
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
// v sits in the left half and each card repeats it there, next to the candidate in the right half: the card is
// the main grid at one scale, so lengths compare inside one picture (cards are drawn smaller than the stage).
type SameI = { v: V2; tail: V2; cands: V2[]; tails: V2[]; answer: number; kinds: string[] };
const SAME_V: View = [-6.2, -3.4, 6.2, 3.4];
const arrowsSame = defineProbe<SameI, number>({
  id: 'vectors.arrows/same-arrow', concept: 'vectors.arrows', pattern: 'pick-picture', prompt: 'Which arrow is the same vector?', difficulty: 1,
  generate: (r) => {
    let a = 0, b = 0;
    do { a = r.sign() * r.int(1, 3); b = r.sign() * r.int(1, 3); } while (Math.abs(a) === Math.abs(b));
    const all: V2[] = [[a, b], [-a, -b], [b, a], [a + Math.sign(a), b]], kinds = ['same', 'flip', 'swap', 'long'];
    const { options, answer } = shuffled(r, 0, [1, 2, 3]);
    const cands = options.map((k) => all[k]!);
    // candidates: tail and tip inside x ∈ [0, 5.5], y ∈ [−3, 3] (right half); v: x ∈ [−5, −2] (left half)
    const tails = cands.map((c): V2 => {
      const xs = [0, 1, 2, 3, 4, 5].filter((x) => Math.min(x, x + c[0]) >= 0 && Math.max(x, x + c[0]) <= 5.5);
      const ys = [-3, -2, -1, 0, 1, 2, 3].filter((y) => Math.min(y, y + c[1]) >= -3 && Math.max(y, y + c[1]) <= 3 && Math.abs(y + c[1] / 2) <= 1);
      return [r.pick(xs), r.pick(ys)];
    });
    const tail: V2 = [-3 - Math.round(a / 2), -Math.round(b / 2) + r.pick([-1, 0, 0, 1].filter((j) => Math.abs(j - Math.round(b / 2) + b) <= 3 && Math.abs(j - Math.round(b / 2)) <= 3))];
    return { v: [a, b], tail, cands, tails, answer, kinds: options.map((k) => kinds[k]!) };
  },
  scene: ({ v, tail }) => G(SAME_V, arr(tail, P2(add(tail, v)), 'given', 'v')),
  widget: ({ v, tail, cands, tails }) => ({ k: 'choice', options: cands.map((c, k) => G(SAME_V, arr(tail, P2(add(tail, v)), 'given', 'v', 2), arr(tails[k]!, P2(add(tails[k]!, c)), 'accent'))) }),
  truth: ({ answer }) => answer,
  // the right card's arrow (dashed, where the card drew it) slides tail to tail onto v without turning or stretching
  reveal: ({ v, tail, tails, answer }) => {
    const t = tails[answer]!;
    return [{ k: 'arrow', from: t, to: P2(add(t, v)), role: 'truth', width: 2.5, dash: true }, arr(t, tail, 'truth', 'slide', 1.5), truthArrow(tail, P2(add(tail, v)), fmtV(v))];
  },
  hints: ({ v, tail }) => {
    const tip = P2(add(tail, v)), mid: V2 = [tail[0] + v[0], tail[1]];
    return [
      [ring(tail), ring(tip)],
      [ring(tail), note([0, 3.0], 'length + direction')],
      [nudge(tail, mid, n(v[0]))],
      [nudge(mid, tip, n(v[1]))],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'flip', hint: () => [note([0, -3.0], 'points backwards')] },
    { test: (p, i) => i.kinds[p] === 'swap', hint: () => [note([0, -3.0], 'x and y swapped')] },
    { test: (p, i) => i.kinds[p] === 'long', hint: ({ v, tail }) => [note([0, -3.0], 'count the steps'), nudge(tail, [tail[0] + v[0], tail[1]], n(v[0]))] },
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
  widget: () => ({ k: 'point', start: [0, -4], snap: 0.5 }),
  truth: ({ v, Q }) => P2(add(Q, v)),
  // the slide P → Q moves tail and tip by the same step: a parallelogram
  reveal: ({ v, P, Q }) => [seg(P, Q, 'truth', true, 1.5), seg(P2(add(P, v)), P2(add(Q, v)), 'truth', true, 1.5), truthArrow(Q, P2(add(Q, v)), 'v'), truthPoint(P2(add(Q, v)))],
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
  // both arrows end at the same tip, so each is labelled at its middle, on the outside of the triangle 0, a, a + b
  reveal: ({ a, b }) => {
    const s = P2(add(a, b)), ns = perp2(normalize(s)), away = dot(ns, a) > 0 ? -1 : 1;
    return [truthArrow(a, s), truthText(P2(add(add(a, scale(b, 0.5)), scale(outN(a, b), 0.45))), 'b', 16),
      truthArrow([0, 0], s), truthText(P2(add(scale(s, 0.5), scale(ns, 0.55 * away))), 'a + b', 16)];
  },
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
    [seg(a, P2(add(a, b)), 'hint', true), note(awayFrom(P2(add(a, scale(b, 0.5))), b, P2(add(add(a, scale(b, 0.45)), [0.5, 0.2]))), 'copy of b', 13)],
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
    { test: (p, { v, k }) => near(p, scale(v, -k), 0.1), hint: ({ k }) => [note([-4, -3.8], k < 0 ? 'negative flips' : 'positive keeps way', 14)] },
    { test: (p, { v, k }) => near(p, scale(v, 1 / k), 0.1) && Math.abs(k) !== 1, hint: ({ k }) => [note([-4, -3.8], `times ${n(k)}`, 14)] },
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
  misconceptions: [{ test: (p, { k }) => p === -k, hint: () => [note([3.5, -4.0], 'check the direction', 15)] }],
});

// ═════════════ vectors.length ═════════════
const lengthSlider = defineProbe<{ v: V2 }, number>({
  id: 'vectors.length/pythagoras', concept: 'vectors.length', pattern: 'set-value', prompt: 'How long is the arrow?', difficulty: 1,
  generate: (r) => {
    if (r() < 0.15) { const t = r.pick([[3, 4], [4, 3]] as const); return { v: [r.sign() * t[0], r.sign() * t[1]] as V2 }; }
    let v: V2; do v = [r.sign() * r.int(1, 5), r.sign() * r.int(1, 4)]; while (Math.abs(v[0]) + Math.abs(v[1]) < 3); return { v };
  },
  scene: ({ v }) => G(VIEW, arr([0, 0], v, 'given', fmtV(v))),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ v }) => snapTo(norm(v), 0.1),
  tolerance: 0.1,
  // the right triangle that justifies the number: legs |x| and |y|, the arrow as its long side, √(x² + y²) on the far side
  reveal: ({ v }) => {
    const sx = Math.sign(v[0]), sy = Math.sign(v[1]), nn = perp2(normalize(v)), out = dot(nn, [v[0] / 2, -v[1] / 2]) > 0 ? -1 : 1;
    const at = P2(add(scale(v, 0.5), scale(nn, 1.0 * out)));
    return [
      seg([0, 0], [v[0], 0], 'truth', true), seg([v[0], 0], v, 'truth', true), truthArrow([0, 0], v),
      truthText([v[0] / 2, -0.45 * sy], n(Math.abs(v[0])), 15), truthText([v[0] + 0.45 * sx, v[1] / 2], n(Math.abs(v[1])), 15),
      truthText([Math.max(-4.3, Math.min(4.3, at[0])), at[1]], `√(${v[0] ** 2}+${v[1] ** 2}) ${Number.isInteger(norm(v)) ? '=' : '≈'} ${n(norm(v), 1)}`, 17),
    ];
  },
  hints: ({ v }) => {
    const s = v[0] ** 2 + v[1] ** 2, f = Math.floor(Math.sqrt(s));
    return [
      [ring(P2(scale(v, 0.5)), 0.6)],
      [seg([0, 0], [v[0], 0], 'hint', true), seg([v[0], 0], v, 'hint', true), note([v[0] / 2, -0.5 * Math.sign(v[1])], n(Math.abs(v[0])), 14), note([v[0] + 0.5 * Math.sign(v[0]), v[1] / 2], n(Math.abs(v[1])), 14)],
      [note([0, 4], `${f} ≤ ‖v‖ < ${f + 1}`, 15)],
      [note([0, -4], `${v[0] ** 2} + ${v[1] ** 2} = ${s}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { v }) => Math.abs(p - (Math.abs(v[0]) + Math.abs(v[1]))) < 0.05, hint: () => [note([-3.5, 4], 'straight, not around', 15)] },
    { test: (p, { v }) => Math.abs(p - (v[0] ** 2 + v[1] ** 2)) < 0.05, hint: () => [note([-3.5, 4], 'take the root', 15)] },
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
      vs.map((v, k) => ring(P2(add(tails[k]!, scale(v, 0.5))), 0.55)),
      vs.flatMap((v, k) => [seg(tails[k]!, [tails[k]![0] + v[0], tails[k]![1]], 'hint', true), seg([tails[k]![0] + v[0], tails[k]![1]], P2(add(tails[k]!, v)), 'hint', true)]),
      [note([tails[lo]![0] + vs[lo]![0] / 2 - 0.9 * (Math.sign(vs[lo]![0]) || 1), tails[lo]![1] + vs[lo]![1] / 2 + 0.75], 'shortest', 14)],
      // each sum on the far side of its arrow from the dashed legs, clear of the ring
      vs.map((v, k) => { const m = P2(add(tails[k]!, scale(v, 0.5))), nn = perp2(normalize(v)), c = [tails[k]![0] + v[0], tails[k]![1]], sg = dot(nn, sub(c, m)) > 0 ? -1 : 1; return note(P2(add(m, scale(nn, 0.95 * sg))), `${v[0] ** 2}+${v[1] ** 2}`, 13); }),
    ];
  },
  // ordering by grid steps |x| + |y| instead of the straight length
  misconceptions: [{
    test: (p, { vs, shown }) => {
      const tc = (j: number) => Math.abs(vs[shown[j]!]![0]) + Math.abs(vs[shown[j]!]![1]);
      const truth = shown.map((_, j) => j).sort((a, b) => norm(vs[shown[a]!]!) - norm(vs[shown[b]!]!));
      return p.length === 4 && p.every((j, k) => k === 0 || tc(p[k - 1]!) <= tc(j)) && p.some((j, k) => j !== truth[k]);
    },
    hint: () => [note([0, -4.1], 'straight, not steps', 15)],
  }],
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
  misconceptions: [{ test: (p, i) => i.kinds[p] === 'ones', hint: () => [note([-1.9, 1.3], 'that is √2 long', 15)] }],
});

// ═════════════ vectors.components ═════════════
type CompI = { v: V2; Tl: V2; ax: 0 | 1 };
const compStep = defineProbe<CompI, number>({
  id: 'vectors.components/axis-step', concept: 'vectors.components', pattern: 'set-value', prompt: 'Signed step along that axis?', difficulty: 1,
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
  // the asked leg, then the other leg to the tip: v = x·x̂ + y·ŷ as a staircase
  reveal: ({ v, Tl, ax }) => {
    const e: V2 = ax ? [Tl[0], Tl[1] + v[1]] : [Tl[0] + v[0], Tl[1]];
    // each leg labelled at its middle, on the outside of the right triangle the two legs make with v
    const m1 = P2(scale(add(Tl, e), 0.5)), o1: V2 = ax ? [-0.8 * Math.sign(v[0]), 0] : [0, -0.4 * Math.sign(v[1])];
    const m2 = P2(scale(add(e, add(Tl, v)), 0.5)), o2: V2 = ax ? [0, 0.4 * Math.sign(v[1])] : [0.8 * Math.sign(v[0]), 0];
    return [arr(Tl, e, 'truth', undefined, 3), truthText(P2(add(m1, o1)), `${ax ? 'y' : 'x'} = ${n(v[ax])}`, 16),
      arr(e, P2(add(Tl, v)), 'truth', undefined, 1.6), truthText(P2(add(m2, o2)), `${ax ? 'x' : 'y'} = ${n(ax ? v[0] : v[1])}`, 13)];
  },
  hints: ({ v, Tl, ax }) => {
    const e: V2 = ax ? [Tl[0], Tl[1] + v[1]] : [Tl[0] + v[0], Tl[1]];
    const d = Math.sign(v[ax]), word = ax ? (d > 0 ? 'up: +' : 'down: −') : (d > 0 ? 'right: +' : 'left: −'), nt = P2(add(Tl, ax ? [0, d * 0.5] : [d * 0.5, 0]));
    const lo = v[ax] - 1 - (Math.abs(v[ax]) % 2);
    return [
      [ring(Tl), ring(P2(add(Tl, v)))],
      // the word goes in the clearest spot round the tail, off v's line and off the nudge
      [nudge(Tl, nt), note(freeSpot(Tl, [[Tl, P2(add(Tl, v))], [Tl, nt]], 5.5, 4.3), word, 13)],
      [note([0, -4.0], `${n(lo)} to ${n(lo + 3)}`, 15)],
      [seg(Tl, e, 'hint', true, 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, { v, Tl, ax }) => p === Tl[ax] + v[ax], hint: () => [note([3.8, -4.0], 'from the tail', 15)] },
    { test: (p, { v, ax }) => p === -v[ax], hint: () => [note([3.8, -4.0], 'which way?', 15)] },
    { test: (p, { v, ax }) => p === v[1 - ax] && v[0] !== v[1], hint: ({ ax }) => [note([3.8, -4.0], `the ${ax ? 'y' : 'x'} axis`, 15)] },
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
    { test: (p, { v }) => near(p, [v[1], v[0], v[2]], 0.25) && v[0] !== v[1], hint: () => [note3([0, 0, 3.5], 'x before y')] },
    { test: (p, { v }) => near(p, [v[0], v[1], -v[2]], 0.25), hint: () => [note3([0, 0, 3.5], 'z: + is up')] },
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
  reveal: ({ a, b }) => {
    const out = sub(a, scale(normalize(b), dot(a, normalize(b)))), o = norm(out) > 1e-9 ? scale(normalize(out), 0.3) : [0, 0, 0.3];
    return [ar3(a, P3(add(a, b)), 'truth'), { k: 'text3', at: P3(add(add(a, scale(b, 0.5)), o)), text: 'b', role: 'truth' }, ar3(O3, P3(add(a, b)), 'truth', 'a + b')];
  },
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
    // a light grey lattice under u and v (redrawn on top so they stay readable), and the amber box round the tip
    [...lattice(u, v, 4, 'fixed', 0.8), arr([0, 0], u, 'given', 'u'), arr([0, 0], v, 'given', 'v'), zone(P2(add(scale(u, a), scale(v, b))))],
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

// ═════════════ vectors.span ═════════════
type SpanI = { u: V2; v: V2; par: boolean; kinds: string[]; answer: number };
/** The wedge {a·u + b·v : a, b ≥ 0} (u, v less than half a turn apart) cut to the square [−R, R]²: unbounded
 *  regions run to the panel's edge, only bounded shapes show an edge of their own. `flip` gives the opposite wedge. */
const wedgeIn = (u: readonly number[], v: readonly number[], R: number, flip = 1): V2[] => {
  const sg = (cross2(u, v) < 0 ? -1 : 1) * flip;
  return clipHalf(clipHalf(rect(-R, -R, R, R), scale(perp2(P2(u)), sg), [0, 0]), scale(perp2(P2(v)), -sg), [0, 0]);
};
const regionPic = (kind: string, u: V2, v: V2): Pic => (o, s) => {
  const sc = 2.3 / Math.max(norm(u), norm(v)), uu = P2(scale(u, sc)), vv = P2(scale(v, sc)), ue = normalize(u);
  const R = 2.9, reg: El2[] = [];
  if (kind === 'plane') reg.push(poly(rect(-R, -R, R, R).map((p) => T(o, s, p)), 'accent', true, true, 1));
  if (kind === 'line') reg.push(seg(T(o, s, scale(ue, -R)), T(o, s, scale(ue, R)), 'accent', false, 7));
  if (kind === 'ray') reg.push(seg(T(o, s, [0, 0]), T(o, s, scale(ue, R)), 'accent', false, 7));
  if (kind === 'wedge') reg.push(poly(wedgeIn(u, v, R).map((p) => T(o, s, p)), 'accent', true, true, 1));
  if (kind === 'para') reg.push(poly([[0, 0], uu, P2(add(uu, vv)), vv].map((p) => T(o, s, p)), 'accent', true, true, 1));
  if (kind === 'two') reg.push(dot2(T(o, s, uu), 'accent', undefined, 8), dot2(T(o, s, vv), 'accent', undefined, 8));
  return [...miniAxes(o, s), ...reg, windowEdge(o, s), arr(T(o, s, [0, 0]), T(o, s, uu), 'given', 'u', 2.5), arr(T(o, s, [0, 0]), T(o, s, vv), 'given', 'v', 2.5)];
};
const spanShape = defineProbe<SpanI, number>({
  id: 'vectors.span/what-shape', concept: 'vectors.span', pattern: 'pick-picture', prompt: 'What can mixes of u and v reach?', difficulty: 2,
  generate: (r) => {
    const par = r() < 0.45;
    let u: V2, v: V2;
    if (par) { do u = [r.int(-2, 2), r.int(-2, 2)]; while (norm(u) < 1); v = P2(scale(u, r.pick([-1.5, -1, -0.5, 1.5]))); }
    else [u, v] = twoArrows(r, 2, 30);
    const kinds = par ? ['line', 'plane', 'ray', 'two'] : ['plane', 'line', 'wedge', 'para'];
    const { options, answer } = shuffled(r, kinds[0]!, kinds.slice(1));
    return { u, v, par, kinds: options, answer };
  },
  scene: ({ u, v }) => G([-5, -3.6, 5, 3.6], arr([0, 0], u, 'given', 'u'), arr([0, 0], v, 'given', 'v'), txt([-3, 3.1], 'a·u + b·v', 'accent', 20)),
  widget: ({ u, v, kinds }) => ({ k: 'choice', options: kinds.map((k) => miniScene(regionPic(k, u, v))) }),
  truth: ({ answer }) => answer,
  reveal: ({ u, par }) => [par ? seg(P2(scale(normalize(u), -9)), P2(scale(normalize(u), 9)), 'truth', false, 6) : poly(rect(-4.8, -3.4, 4.8, 3.4), 'truth', true, true, 1), truthText([3, 3.1], par ? 'a line' : 'whole plane', 18)],
  hints: ({ u, v }) => {
    const pts: V2[] = [];
    for (let a = -2; a <= 2; a++) for (let b = -2; b <= 2; b++) { const p = P2(add(scale(u, a), scale(v, b))); if (inView(p, [-5, -3.6, 5, 3.6], 0.2)) pts.push(p); }
    return [
      [ring(u), ring(v)],
      [note([3, 3.1], 'negatives allowed too', 15)],
      [lineThrough([0, 0], u), lineThrough([0, 0], v)],
      [{ k: 'dots', pts, role: 'hint', size: 5 }],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'wedge' || i.kinds[p] === 'ray', hint: () => [note([3, -3.1], 'negatives allowed too', 15)] },
    { test: (p, i) => i.kinds[p] === 'para', hint: () => [note([3, -3.1], 'weights can grow', 15)] },
    { test: (p, i) => i.kinds[p] === 'line' && !i.par, hint: () => [note([3, -3.1], 'two directions here', 15)] },
    { test: (p, i) => i.kinds[p] === 'plane' && i.par, hint: () => [note([3, -3.1], 'parallel: one line', 15)] },
  ],
});

type Span3I = { u: V3; v: V3; w: V3; base: V3; ab: [number, number]; on: boolean; answer: number };
const sheetPic = (on: boolean): Pic => (o, s) => [
  poly([[-2.6, -1.6], [1.4, -1.6], [2.6, 0.4], [-1.4, 0.4]].map((p) => T(o, s, p)), 'fixed', true, true, 1.5),
  ...(on ? [dot2(T(o, s, [0, -0.6]), 'accent', undefined, 8)] : [seg(T(o, s, [0, -0.6]), T(o, s, [0, 1.7]), 'accent', true, 1.5), dot2(T(o, s, [0, 1.7]), 'accent', undefined, 8)]),
  txt(T(o, s, [0, -2.5]), on ? 'can reach' : 'out of reach', 'given', 15),
];
const spanReach = defineProbe<Span3I, number>({
  id: 'vectors.span/reach-3d', concept: 'vectors.span', pattern: 'pick-picture', prompt: 'Can mixes of u and v reach w?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const u: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 2)], v: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(-1, 2)];
      if (norm(u) < 1.4 || norm(v) < 1.4 || angleBetween(u, v) < 0.6 || angleBetween(u, v) > 2.5) continue;
      const ab: [number, number] = [r.pick([-1, -0.5, 0.5, 1]), r.pick([-1, -0.5, 0.5, 1])], on = r() < 0.5;
      const base = P3(add(scale(u, ab[0]), scale(v, ab[1])));
      const w = on ? base : P3(add(base, scale(normalize(cross(u, v)), r.pick([-1.5, -1.2, 1.2, 1.5]))));
      if (w.some((x) => Math.abs(x) > 3) || norm(w) < 1 || w[2] < -1.5) continue;
      return { u, v, w, base, ab, on, answer: r.int(0, 1) };
    }
  },
  scene: ({ u, v, w }) => scene3([floor3(7), ar3(O3, u, 'given', 'u'), ar3(O3, v, 'given', 'v'), pt3(w, 'accent', 'w', 0.1), seg3(w, [w[0], w[1], 0], 'fixed', true), seg3(O3, w, 'fixed', true)], faceCam(cross(u, v), 9)),
  widget: ({ on, answer }) => ({ k: 'choice', options: [answer === 0 ? on : !on, answer === 0 ? !on : on].map((x) => miniScene(sheetPic(x))) }),
  truth: ({ answer }) => answer,
  reveal: ({ u, v, w, base, on }) => [{ k: 'plane3', point: O3, normal: cross(u, v), size: 6, role: 'truth', opacity: 0.18 }, pt3(base, 'truth', on ? 'reached' : undefined, 0.09), ...(on ? [] : [seg3(w, base, 'truth')])],
  hints: ({ u, v, w, base, ab }) => [
    [ring3(w, 0.3)],
    [{ k: 'plane3', point: O3, normal: cross(u, v), size: 6, role: 'hint', opacity: 0.16 }, note3([u[0] + v[0], u[1] + v[1], u[2] + v[2] + 0.3], 'span of u, v')],
    [seg3(w, base, 'hint'), pt3(base, 'hint', undefined, 0.07)],
    [path3([O3, P3(scale(u, ab[0])), base]), note3([base[0], base[1], base[2] - 0.35], `${n(ab[0])}u + ${n(ab[1])}v`)],
  ],
  misconceptions: [{ test: (p, i) => p !== i.answer, hint: (i) => [note3([i.w[0], i.w[1], i.w[2] + 0.4], i.on ? 'on the sheet' : 'it floats off')] }],
});

/** A camera that never sees the plane with normal `nv` edge-on (nor flat-on): a clear slant. */
function faceCam(nv: V3, distance: number, target: V3 = [0, 0, 0.5]): { distance: number; target: V3; yaw: number; pitch: number } {
  const nn = normalize(nv);
  let best = { yaw: -0.9, pitch: 0.45, s: -1 };
  for (const yaw of [-0.9, -0.4, -1.4, 0.1, -1.9, 0.6, -2.4]) for (const pitch of [0.45, 0.65, 0.3]) {
    const c: V3 = [Math.cos(pitch) * Math.cos(yaw), Math.cos(pitch) * Math.sin(yaw), Math.sin(pitch)];
    const sc = -Math.abs(Math.abs(dot(c, nn)) - 0.7) - 0.03 * Math.abs(yaw + 0.9);
    if (sc > best.s) best = { yaw, pitch, s: sc };
  }
  return { distance, target, yaw: best.yaw, pitch: best.pitch };
}

// ═════════════ vectors.independence ═════════════
const pairPic = (u: V2, v: V2): Pic => (o, s) => {
  const sc = 2.5 / Math.max(norm(u), norm(v));
  return [...miniAxes(o, s), arr(T(o, s, [0, 0]), T(o, s, scale(u, sc)), 'given', undefined, 2.5), arr(T(o, s, [0, 0]), T(o, s, scale(v, sc)), 'accent', undefined, 2.5)];
};
type IndI = { pairs: [V2, V2][]; answer: number[] };
/** v = k·u for a parallel pair (0 when the pair is not parallel). */
const parK = ([u, v]: [V2, V2]) => (Math.abs(cross2(u, v)) < 1e-9 ? dot(u, v) / dot(u, u) : 0);
// one or two of the four pairs lie on one line, so every panel has to be checked, not just the odd one out
const indepPick = defineProbe<IndI, number[]>({
  id: 'vectors.independence/lose-direction', concept: 'vectors.independence', pattern: 'pick-picture', prompt: 'Pick every pair stuck on one line.', difficulty: 1,
  generate: (r) => {
    const m = r.pick([1, 2, 2]);
    const answer = r.shuffle([0, 1, 2, 3]).slice(0, m).sort((a, b) => a - b);
    const pairs = [0, 1, 2, 3].map((k): [V2, V2] => {
      if (!answer.includes(k)) return twoArrows(r, 3, 28);
      let u: V2; do u = [r.int(-3, 3), r.int(-3, 3)]; while (norm(u) < 1.5);
      return [u, P2(scale(u, r.pick([-1, -0.5, 1.5, -1.5])))];
    });
    return { pairs, answer };
  },
  scene: ({ pairs }) => panelScene(pairs.map(([u, v]) => pairPic(u, v))),
  widget: ({ pairs }) => ({ k: 'pick', options: pairs.map(([u, v]) => miniScene(pairPic(u, v))) }),
  truth: ({ answer }) => answer,
  // the shared line through each stuck pair, and how far along it the second arrow sits
  reveal: ({ pairs, answer }) => answer.flatMap((a) => {
    const o = PANEL_O[a]!, uh = normalize(pairs[a]![0]);
    return [
      poly(rect(o[0] - 3.15, o[1] - 3.15, o[0] + 3.15, o[1] + 3.15), 'truth', false, true, 4),
      seg(T(o, 0.95, scale(uh, -2.9)), T(o, 0.95, scale(uh, 2.9)), 'truth', true, 2),
      truthText([o[0], o[1] - 3.75], `v = ${n(parK(pairs[a]!))}u`, 16),
    ];
  }),
  hints: ({ pairs }) => [
    PANEL_O.map((o) => ring(o, 0.5)),
    [note(PANEL_NOTE, 'same line?', 15)],
    pairs.map(([u], k) => seg(T(PANEL_O[k]!, 0.95, scale(normalize(u), -2.9)), T(PANEL_O[k]!, 0.95, scale(normalize(u), 2.9)), 'hint', true, 1.5)),
    pairs.map(([, v], k) => seg(T(PANEL_O[k]!, 0.95, scale(normalize(v), -2.9)), T(PANEL_O[k]!, 0.95, scale(normalize(v), 2.9)), 'hint', true, 1.5)),
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !i.answer.includes(k) && Math.abs(dot(i.pairs[k]![0], i.pairs[k]![1])) < 1e-9), hint: () => [note(PANEL_MISC, '⟂ is fine', 15)] },
    { test: (p, i) => i.answer.some((k) => !p.includes(k) && parK(i.pairs[k]!) < 0), hint: () => [note([-7, -4.05], 'opposite: same line', 15)] },
  ],
});

type RankI = { vs: V3[]; rk: number };
const rankCam = (vs: readonly V3[]) => {
  const c = cross(vs[0]!, vs[1]!), alt = cross(vs[0]!, [0, 0, 1]);
  return faceCam(norm(c) > 1e-6 ? P3(c) : norm(alt) > 1e-6 ? P3(alt) : [1, 0, 0], 9);
};
const rankCount = defineProbe<RankI, number>({
  id: 'vectors.independence/how-many-needed', concept: 'vectors.independence', pattern: 'count', prompt: 'How many arrows are truly needed?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick([1, 2, 3]);
    const iv = (z: [number, number]): V3 => [r.int(-2, 2), r.int(-2, 2), r.int(z[0], z[1])];
    for (;;) {
      let vs: V3[];
      if (kind === 1) { const u = iv([0, 2]); vs = [u, P3(scale(u, r.pick([-1, 1.5, -0.5]))), P3(scale(u, r.pick([0.5, -1.5, 2])))]; }
      else if (kind === 2) {
        const pl = r.pick(['floor', 'wall', 'any']);
        const u: V3 = pl === 'floor' ? [r.int(-2, 2), r.int(-2, 2), 0] : pl === 'wall' ? [r.int(-2, 2), 0, r.int(0, 2)] : iv([0, 2]);
        const v: V3 = pl === 'floor' ? [r.int(-2, 2), r.int(-2, 2), 0] : pl === 'wall' ? [r.int(-2, 2), 0, r.int(0, 2)] : iv([0, 2]);
        const w = P3(add(scale(u, r.pick([1, -1, 0.5])), scale(v, r.pick([1, -1, 0.5]))));
        vs = r.shuffle([u, v, w]);
      } else vs = [iv([0, 2]), iv([-1, 2]), iv([0, 2])];
      if (vs.some((x) => norm(x) < 1 || x.some((c) => Math.abs(c) > 3))) continue;
      const rk = rank(fromCols(...vs), 1e-6);
      if (rk !== kind) continue;
      if (kind > 1 && ([[0, 1], [0, 2], [1, 2]] as const).some(([i, j]) => angleBetween(vs[i]!, vs[j]!) < 0.35 || angleBetween(vs[i]!, vs[j]!) > PI - 0.35)) continue;
      if (kind === 3 && Math.abs(dot(vs[2]!, normalize(cross(vs[0]!, vs[1]!)))) < 0.8) continue;
      return { vs, rk };
    }
  },
  // dashed drops to the floor give depth; one camera rule for every rank (slanted to the plane of u and v,
  // or to a plane holding u when all three share a line), so the view itself never tells the rank
  scene: ({ vs }) => scene3([floor3(7), ...vs.flatMap((v, k) => [ar3(O3, v, k === 2 ? 'accent' : 'given', 'uvw'[k]), ...(Math.abs(v[2]) > 1e-9 ? [seg3(v, [v[0], v[1], 0], 'fixed', true)] : [])])], rankCam(vs)),
  widget: () => ({ k: 'count', max: 4, start: 0 }),
  truth: ({ rk }) => rk,
  reveal: ({ vs, rk }) => [{ k: 'text3', at: [0, 0, 2.4], text: `${rk} needed`, role: 'truth' } as El3, ...(rk === 2 ? [{ k: 'plane3', point: O3, normal: cross(vs[0]!, vs[1]!), size: 6, role: 'truth', opacity: 0.15 } as El3] : rk === 1 ? [{ k: 'axis3', point: O3, dir: vs[0]!, length: 8, role: 'truth' } as El3] : [pt3(vs[2]!, 'truth', 'new direction')])],
  hints: ({ vs }) => {
    const [u, v, w] = vs as [V3, V3, V3], indep = norm(cross(u, v)) > 1e-6;
    let H2: El3[], H3: El3[], H4: El3[];
    if (indep) {
      const A = dot(u, u), B = dot(u, v), C = dot(v, v), d = A * C - B * B, p = dot(u, w), q = dot(v, w);
      const al = (C * p - B * q) / d, be = (A * q - B * p) / d, pr = P3(add(scale(u, al), scale(v, be)));
      // H2 the sheet through u and v; H3 how far w sits off it; H4 the walk along u then v
      H2 = [{ k: 'plane3', point: O3, normal: cross(u, v), size: 6, role: 'hint', opacity: 0.16 }];
      H3 = [note3([0, 0, 2.0], 'mix of others?'), ...(dist(pr, w) > 0.05 ? [seg3(pr, w, 'hint', true), pt3(pr, 'hint', undefined, 0.06)] : [ring3(w, 0.35)])];
      H4 = [path3([O3, P3(scale(u, al)), pr])];
    } else {
      H2 = [{ k: 'axis3', point: O3, dir: u, length: 8, role: 'hint' }];
      H3 = [note3([0, 0, 2.0], 'mix of others?')];
      H4 = [note3([u[0], u[1], u[2] + 0.4], 'u, v on one line')];
    }
    return [vs.map((x) => ring3(x, 0.25)), H2, H3, H4];
  },
  misconceptions: [
    { test: (p, { rk }) => p === 3 && rk < 3, hint: () => [note3([0, 0, 2.5], 'one is a mix')] },
    { test: (p, { rk }) => p === 2 && rk === 1, hint: () => [note3([0, 0, 2.5], 'one line only')] },
  ],
});

// ═════════════ vectors.dot ═════════════
const YS = 0.45;
const dirDiagram = (D: V2, L1: number, L2: number, th: number, l1: string, l2: string, n1 = 'u', n2 = 'v', base = 0): El2[] => [
  arr(D, P2(add(D, scale(dir(base), 0.6 * L1))), 'given', n1, 2.5), arr(D, P2(add(D, scale(dir(base + th), 0.6 * L2))), 'accent', n2, 2.5),
  poly(arcPts(D, 0.55, base * DEG, th * DEG), 'given', false, false, 1.5), txt(P2(add(D, scale(dir(base + th / 2), 0.85))), 'θ', 'given', 15),
  txt([D[0] + 0.8, D[1] - 0.9], l1, 'given', 15), txt([D[0] + 0.8, D[1] - 1.6], l2, 'given', 15),
];
const degTicks = (k: number, each: number): [number, string][] => Array.from({ length: k + 1 }, (_, i): [number, string] => [i, i % 2 === 0 ? `${i * each}°` : '']);
const valTicks = (ys: number, max: number, every: number): [number, string][] => Array.from({ length: 2 * max + 1 }, (_, i) => i - max).filter((v) => v !== 0).map((v): [number, string] => [v * ys, v % every === 0 ? n(v) : '']);

type DsI = { L1: number; L2: number };
const DS_D: V2 = [-4.9, 0.2];
const dsTruth = ({ L1, L2 }: DsI) => samplesOf(0, 8, 33, (x) => YS * L1 * L2 * Math.cos(x * 45 * DEG));
/** RMS bound for the u·v sketch: a quarter of the peak (the default 12 % of the pad lets half or 1.5× the height through when ‖u‖‖v‖ is small). */
const dsTol = ({ L1, L2 }: DsI) => Math.max(0.25, 0.25 * YS * L1 * L2);
const dotSketch = defineProbe<DsI, number[]>({
  id: 'vectors.dot/sketch-turn', concept: 'vectors.dot', pattern: 'sketch-curve', prompt: 'Turn v once round. Sketch u·v.', difficulty: 3,
  generate: (r) => { const [L1, L2] = r.pick([[1.5, 2], [2, 2], [1.5, 3], [2, 3], [3, 2], [2, 1.5], [3, 1.5]] as const); return { L1, L2 }; },
  scene: ({ L1, L2 }) => scene2([-7, -3.7, 8.8, 3.7],
    ...dirDiagram(DS_D, L1, L2, 55, `‖u‖ = ${n(L1)}`, `‖v‖ = ${n(L2)}`),
    ...plotAxes(0, 8, -3.2, 3.2, degTicks(8, 45), valTicks(YS, 6, 2)), txt([0.55, 3.45], 'u·v', 'given', 15), txt([8.45, 0.35], 'θ', 'given', 15)),
  widget: () => ({ k: 'sketch', from: 0, to: 8, samples: 33, yMin: -3, yMax: 3 }),
  truth: dsTruth,
  // shape by RMS, and the peak and trough must sit near ±‖u‖‖v‖ (the height is the point, not just the wave)
  judge: (p, i) => {
    const m = YS * i.L1 * i.L2, rms = rmsTo(p, dsTruth(i));
    return { ok: rms <= dsTol(i) && Math.abs(Math.max(...p) - m) <= 0.3 * m && Math.abs(Math.min(...p) + m) <= 0.3 * m, err: rms };
  },
  // u·v = ‖u‖ × (v's shadow on u): the shadow of the drawn v (55°), of v at 90° (none) and at 180° (full, backwards),
  // each matched to its point on the curve; at 0° v lies along u and the curve tops out at ‖u‖‖v‖
  reveal: ({ L1, L2 }) => {
    const m = YS * L1 * L2, l = 0.6 * L2, D = DS_D, c55 = Math.cos(55 * DEG), tip = P2(add(D, scale(dir(55), l)));
    const sh = (s: number, y = 0.13): El2 => seg([D[0], D[1] - y], [D[0] + s, D[1] - y], 'truth', false, 5);
    return [
      { k: 'curve', f: (x) => m * Math.cos(x * 45 * DEG), from: 0, to: 8, role: 'truth', width: 3 },
      seg(tip, [tip[0], D[1]], 'truth', true, 1.5), sh(l * c55), truthText([D[0] + (l * c55) / 2, D[1] - 0.42], 'shadow', 12),
      arr(D, [D[0], D[1] + l], 'truth', '90°', 2), dot2(D, 'truth', undefined, 5),
      arr(D, [D[0] - l, D[1]], 'truth', '180°', 2), sh(-l, 0.3),
      truthPoint([0, m], `${n(L1)}·${n(L2)}`), truthPoint([55 / 45, m * c55], '55°'), truthPoint([2, 0], '0'), truthPoint([4, -m], `−${n(L1)}·${n(L2)}`),
    ];
  },
  hints: ({ L1, L2 }) => {
    const m = YS * L1 * L2;
    return [
      [ring([-4.6, 0.45], 0.7)],
      [mark([2, 0]), note([2, 0.55], 'u ⟂ v', 14), mark([6, 0])],
      [seg([0, m], [8, m], 'hint', true, 1.5), seg([0, -m], [8, -m], 'hint', true, 1.5), note([8.3, m], `${n(L1 * L2)}`, 13)],
      [mark([0, m]), mark([4, -m]), mark([8, m])],
    ];
  },
  misconceptions: [
    { test: (p, i) => rmsTo(p, samplesOf(0, 8, 33, (x) => YS * i.L1 * i.L2 * Math.sin(x * 45 * DEG))) <= dsTol(i), hint: () => [note([4, 3.3], 'at 0°, aligned: biggest', 14)] },
    { test: (p, i) => { const m = YS * i.L1 * i.L2; return rmsTo(p.map((y) => y / Math.max(1e-9, Math.max(...p.map(Math.abs)))), dsTruth(i).map((y) => y / m)) <= 0.25 && Math.abs(Math.max(...p.map(Math.abs)) - m) > 0.3 * m; },
      hint: ({ L1, L2 }) => [note([4, 3.3], `peak ‖u‖‖v‖ = ${n(L1 * L2)}`, 14)] },
  ],
});

/** A factor in a printed product: negatives in brackets, so (−3)·(−2) never reads as −3·−2. */
const fac = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
const dotSum = defineProbe<{ u: V2; v: V2 }, number>({
  id: 'vectors.dot/sum-of-products', concept: 'vectors.dot', pattern: 'set-value', prompt: 'What is u·v?', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const u: V2 = [r.int(-4, 4), r.int(-3, 3)], v: V2 = [r.int(-4, 4), r.int(-3, 3)];
      const d = dot(u, v);
      if (norm(u) >= 1.4 && norm(v) >= 1.4 && d !== 0 && Math.abs(d) <= 20 && angleBetween(u, v) > 0.3 && cross2(u, v) !== d) return { u, v };
    }
  },
  scene: ({ u, v }) => G(VIEW, arr([0, 0], u, 'given', `u ${fmtV(u)}`), arr([0, 0], v, 'accent', `v ${fmtV(v)}`)),
  widget: () => ({ k: 'value', min: -20, max: 20, step: 1, start: 0, display: 'slider' }),
  truth: ({ u, v }) => dot(u, v),
  reveal: ({ u, v }) => [truthText([0, 4.0], `${fac(u[0])}·${fac(v[0])} + ${fac(u[1])}·${fac(v[1])} = ${n(dot(u, v))}`, 18)],
  hints: ({ u, v }) => {
    const d = dot(u, v), lo = d - 1 - (Math.abs(d) % 3);
    return [
      [ring(P2(scale(u, 0.5)), 0.4), ring(P2(scale(v, 0.5)), 0.4)],  // on the arrows, clear of their component labels
      [note([0, 4.0], 'x·x + y·y', 16)],
      [note([0, -4.0], `${n(lo)} to ${n(lo + 4)}`, 15)],
      [note([0, -3.3], `${fac(u[0])}·${fac(v[0])} = ${n(u[0] * v[0])}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { u, v }) => p === cross2(u, v), hint: () => [note([-3.8, 4.0], 'x with x, y with y', 15)] },
    { test: (p, { u, v }) => p === u[0] * v[0] - u[1] * v[1] && u[1] * v[1] !== 0, hint: () => [note([-3.8, 4.0], 'add both products', 15)] },
  ],
});

// u·v as ‖u‖ × (v's signed shadow on u): u lies along a grid axis (either way), so the shadow is read off the grid,
// and the reveal sets the shadow product beside the component sum: the same number by both routes
type DlI = { L: number; d: V2; s: number; o: number };
const dlU = ({ L, d }: DlI): V2 => P2(scale(d, L));
const dlV = ({ d, s, o }: DlI): V2 => P2(add(scale(d, s), scale(perp2(d), o)));
const dotShadow = defineProbe<DlI, number>({
  id: 'vectors.dot/shadow-times-length', concept: 'vectors.dot', pattern: 'set-value', prompt: 'What is u·v here?', difficulty: 2,
  generate: (r) => ({ L: r.pick([2, 3]), d: r.pick([[1, 0], [0, 1], [-1, 0], [0, -1]] as V2[]), s: r.sign() * r.int(1, 3), o: r.sign() * r.int(1, 3) }),
  scene: (i) => G(VIEW, lineThrough([0, 0], i.d, 'fixed', 16, false), arr([0, 0], dlU(i), 'given', 'u'), arr([0, 0], dlV(i), 'accent', `v ${fmtV(dlV(i))}`),
    txt([-4.3, 3.9], `‖u‖ = ${i.L}`, 'given', 18)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: (i) => dot(dlU(i), dlV(i)),
  reveal: (i) => {
    // the shadow is drawn just beside u's line (on v's side) so it never hides under u
    const u = dlU(i), v = dlV(i), f = P2(scale(i.d, i.s)), off = P2(scale(perp2(i.d), 0.2 * Math.sign(i.o)));
    return [
      seg(v, f, 'truth', true), seg(off, P2(add(f, off)), 'truth', false, 6),
      truthText(P2(add(scale(f, 0.5), scale(perp2(i.d), -0.75 * Math.sign(i.o)))), `shadow ${n(i.s)}`, 14),
      truthText([3.4, 3.9], `${i.L} × ${fac(i.s)} = ${n(i.L * i.s)}`, 17),
      truthText([3.4, 3.2], `${fac(u[0])}·${fac(v[0])} + ${fac(u[1])}·${fac(v[1])} = ${n(i.L * i.s)}`, 15),
    ];
  },
  hints: (i) => {
    const v = dlV(i), f = P2(scale(i.d, i.s)), lab = P2(add(scale(f, 0.5), scale(perp2(i.d), -0.5 * Math.sign(i.o))));
    return [
      [ring(v, 0.3)],
      [seg(v, f, 'hint', true), note([-4.3, -3.9], 'drop onto u’s line', 15)],
      [seg([0, 0], f, 'hint', false, 6), note([3.4, -3.9], i.s > 0 ? 'shadow along u' : 'shadow against u', 15)],
      [note(lab, `${n(Math.abs(i.s))} long`, 14), note([3.4, 3.9], '‖u‖ × shadow', 16)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === -i.L * i.s, hint: () => [note([-3.4, 3.2], 'check the shadow’s sign', 15)] },
    { test: (p, i) => p === i.s, hint: () => [note([-3.4, 3.2], 'times ‖u‖', 15)] },
    { test: (p, i) => Math.abs(i.o) !== Math.abs(i.s) && Math.abs(p) === Math.abs(i.L * i.o), hint: () => [note([-3.4, 3.2], 'shadow on u’s line', 15)] },
  ],
});

// ═════════════ vectors.angle-between ═════════════
const ABV: View = [-7.2, -3.6, 6.4, 3.8];
/** +1 when v is counter-clockwise from u, −1 when clockwise: the side a faithful copy of the wedge opens to. */
const cwSign = (u: readonly number[], v: readonly number[]) => (cross2(u, v) < 0 ? -1 : 1);
const angDial = defineProbe<{ u: V2; v: V2; D: V2 }, number>({
  id: 'vectors.angle-between/copy-angle', concept: 'vectors.angle-between', pattern: 'set-angle', prompt: 'Set the angle between u and v.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const D: V2 = [-4, -0.6], [u, v] = twoArrows(r, 3, 20);
      if (inView(add(D, u), ABV, 0.4) && inView(add(D, v), ABV, 0.4) && add(D, u)[0]! < -0.6 && add(D, v)[0]! < -0.6) return { u, v, D };
    }
  },
  scene: ({ u, v, D }) => scene2(ABV, gridEl, arr(D, P2(add(D, u)), 'given', `u ${fmtV(u)}`), arr(D, P2(add(D, v)), 'accent', `v ${fmtV(v)}`),
    seg([3.2, -1], [5.9, -1], 'given', false, 3), txt([5.7, -1.4], 'u', 'given', 15), dot2([3.2, -1], 'given'), txt([3.7, 3.2], 'copy θ here', 'given', 16)),
  widget: () => ({ k: 'angle', center: [3.2, -1], start: PI, radius: 2.7 }),
  // the copy on the picture's side; either side is judged right, so near 30°/150° truth names the side whose
  // 60° neighbour is not the mirror copy (a turn of 60° away from the answer must stay wrong)
  truth: ({ u, v }) => { const t = angleBetween(u, v) * cwSign(u, v); return angleDiff(t + PI / 3, -t) <= 9 * DEG ? -t : t; },
  // the angle between two arrows has no turning sense: a copy on either side of the reference line is right
  judge: (p, { u, v }) => { const th = angleBetween(u, v), e = Math.min(angleDiff(p, th), angleDiff(p, -th)); return { ok: e <= 8 * DEG, err: e }; },
  reveal: ({ u, v }) => {
    const th = angleBetween(u, v) * cwSign(u, v);
    return [{ k: 'polyline', pts: sectorPts([3.2, -1], 1.2, 0, th), closed: true, fill: true, role: 'truth' }, arr([3.2, -1], P2(add([3.2, -1], scale(dir(th / DEG), 2.7))), 'truth', `${deg(Math.abs(th))}°`, 3)];
  },
  hints: ({ u, v, D }) => {
    const th = angleBetween(u, v) * cwSign(u, v), d = dot(u, v);
    return [
      [ring(D, 0.6)],
      [note([3.7, 2.5], d > 0 ? 'u·v > 0: acute' : d < 0 ? 'u·v < 0: obtuse' : 'u·v = 0: square', 15)],
      [poly(sectorPts([3.2, -1], 2.2, th - Math.sign(th) * 18 * DEG, Math.sign(th) * 30 * DEG), 'hint', true)],
      [note([3.7, 1.8], `cos θ ≈ ${n(d / (norm(u) * norm(v)), 2)}`, 15)],
    ];
  },
  misconceptions: [{ test: (p, { u, v }) => Math.min(angleDiff(p, PI - angleBetween(u, v)), angleDiff(p, angleBetween(u, v) - PI)) < 8 * DEG && Math.abs(angleBetween(u, v) - PI / 2) > 12 * DEG, hint: () => [note([3.7, -3.1], 'acute or obtuse?', 15)] }],
});

type CosI = { al: number; Lu: number; Lv: number; th: number };
const cosOk = (p: number, { al, th }: CosI) => Math.min(angleDiff(p, (al + th) * DEG), angleDiff(p, (al - th) * DEG));
const angFromCos = defineProbe<CosI, number>({
  id: 'vectors.angle-between/from-dot', concept: 'vectors.angle-between', pattern: 'set-angle', prompt: 'Turn v so u·v matches.', difficulty: 3,
  generate: (r) => ({ al: r.int(0, 23) * 15, Lu: r.pick([2, 3]), Lv: r.pick([2, 2.5, 3]), th: r.pick([45, 60, 90, 120, 135, 180]) }),
  scene: ({ al, Lu, Lv, th }) => scene2([-7, -3.6, 3.8, 3.6], gridEl, arr([0, 0], P2(scale(dir(al), Lu)), 'given', 'u', 3),
    { k: 'circle', c: [0, 0], r: Lv, role: 'fixed', dash: true },
    txt([-5.3, 2.8], `‖u‖ = ${n(Lu)}`, 'given', 18), txt([-5.3, 2.0], `‖v‖ = ${n(Lv)}`, 'given', 18), txt([-5.3, 1.2], `u·v = ${n(Lu * Lv * Math.cos(th * DEG), 2)}`, 'accent', 18)),
  // start 160° clockwise of u: off u (which it would hide) and ≥ 20° from every possible answer
  widget: ({ al, Lv }) => ({ k: 'angle', center: [0, 0], start: (al - 160) * DEG, radius: Lv }),
  truth: ({ al, th }) => (al + th) * DEG,
  judge: (p, i) => { const e = cosOk(p, i); return { ok: e <= 8 * DEG, err: e }; },
  reveal: ({ al, Lv, th }) => [poly(sectorPts([0, 0], 0.9, al * DEG, th * DEG), 'truth', true), truthArrow([0, 0], P2(scale(dir(al + th), Lv)), 'v'), ...(th < 180 ? [arr([0, 0], P2(scale(dir(al - th), Lv)), 'truth', 'or v', 2)] : []),
    truthText([-5.3, -1.6], `θ = ${th}°`, 18), truthText([-5.3, -2.4], `cos θ = ${n(Math.cos(th * DEG), 2)}`, 16)],
  hints: ({ al, Lu, Lv, th }) => {
    const c = Math.cos(th * DEG);
    return [
      [ring(P2(scale(dir(al), Lu)))],
      [note([-5.3, 0.3], c > 1e-9 ? 'positive: acute' : c < -1e-9 ? 'negative: obtuse' : 'zero: square', 15)],
      [poly(sectorPts([0, 0], Lv, (al + th - 14) * DEG, 26 * DEG), 'hint', true), poly(sectorPts([0, 0], Lv, (al - th - 12) * DEG, 26 * DEG), 'hint', true)],
      [note([-5.3, -0.5], `cos θ = ${n(Lu * Lv * c, 2)} ÷ ${n(Lu * Lv)}`, 15)],
    ];
  },
  misconceptions: [{ test: (p, i) => i.th !== 90 && i.th !== 180 && cosOk(p, { ...i, th: 180 - i.th }) < 8 * DEG, hint: () => [note([-5.3, -3.0], 'sign of u·v', 15)] }],
});

// ═════════════ vectors.projection ═════════════
type ProjI = { al: number; v: V2; side: number };
const projShadow = defineProbe<ProjI, V2>({
  id: 'vectors.projection/shadow', concept: 'vectors.projection', pattern: 'place-point', prompt: 'Light falls square to u. Shadow tip?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const al = r.pick([0, 15, 30, 45, 60, 120, 135, 150, 165, -15, -30, -45]), v: V2 = [r.int(-4, 4), r.int(-3, 3)];
      const u = dir(al), s = dot(v, u), h = cross2(u, v);
      if (Math.abs(s) >= 1.2 && Math.abs(h) >= 1.2 && inView(v, VIEW, 0.5)) return { al, v, side: Math.sign(h) };
    }
  },
  scene: ({ al, v, side }) => {
    const u = dir(al), nn = P2(scale(perp2(u), side));
    const lights = [-1, 1].map((sg) => sg * ([3.5, 3, 2.5, 2].find((t) => inView(add(scale(u, sg * t), scale(nn, 3.9)), VIEW, 0.3)) ?? 1.5));
    return G(VIEW, lineThrough([0, 0], u, 'fixed', 16, false), arr([0, 0], P2(scale(u, 2)), 'given', 'u'), arr([0, 0], v, 'accent', 'v'),
      // two light rays, each as far out along u as still fits the view whole (start and label)
      ...lights.map((t) => arr(P2(add(scale(u, t), scale(nn, 3.6))), P2(add(scale(u, t), scale(nn, 2.5))), 'fixed', undefined, 1.5)), txt(P2(add(scale(u, lights[1]!), scale(nn, 3.85))), 'light', 'fixed', 13));
  },
  widget: ({ v }) => ({ k: 'point', start: v }),
  truth: ({ al, v }) => P2(project(v, dir(al))),
  tolerance: 0.25,
  reveal: ({ al, v }) => { const p = P2(project(v, dir(al))); return [seg(v, p, 'truth', true), truthArrow([0, 0], p, 'shadow')]; },
  hints: ({ al, v }) => {
    const u = dir(al), p = P2(project(v, u));
    return [
      [ring(v)],
      [nudge(v, P2(add(v, scale(sub(p, v), 0.45))), '⟂ to u')],
      [seg(P2(sub(p, scale(u, 1.2))), P2(add(p, scale(u, 0.7))), 'hint', false, 6)],
      [seg(v, p, 'hint', true, 2)],
    ];
  },
  misconceptions: [
    { test: (q, { al, v }) => { const u = dir(al); if (Math.abs(u[0]) < 0.3) return false; const g = scale(u, v[0] / u[0]); return near(q, g, 0.3) && dist(g, project(v, u)) > 0.6; }, hint: ({ v }) => [note([v[0], v[1] + 0.7], 'drop ⟂ to u', 14)] },
    { test: (q, { al, v }) => near(q, scale(project(v, dir(al)), -1), 0.3), hint: ({ v }) => [note([v[0], v[1] + 0.7], 'the near side', 14)] },
  ],
});

const U345: V2[] = [[3, 4], [4, 3], [-3, 4], [4, -3], [-4, 3], [3, -4]];
const projLen = defineProbe<{ u: V2; v: V2 }, number>({
  id: 'vectors.projection/signed-shadow', concept: 'vectors.projection', pattern: 'set-value', prompt: 'Signed length of v’s shadow on u?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const u = r.pick(U345), v: V2 = [r.int(-4, 4), r.int(-3, 3)], s = dot(v, u) / 5;
      if (Math.abs(s) >= 0.6 && Math.abs(s) <= 5 && Math.abs(cross2(u, v)) >= 3 && norm(v) >= 1.5) return { u, v };
    }
  },
  scene: ({ u, v }) => G(VIEW, lineThrough([0, 0], u, 'fixed', 16, false), arr([0, 0], u, 'given', `u ${fmtV(u)}`), arr([0, 0], v, 'accent', `v ${fmtV(v)}`)),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ u, v }) => snapTo(dot(v, u) / 5, 0.1),
  tolerance: 0.1,
  reveal: ({ u, v }) => { const p = P2(project(v, u)); return [seg(v, p, 'truth', true), truthArrow([0, 0], p, n(dot(v, u) / 5))]; },
  hints: ({ u, v }) => {
    const s = dot(v, u) / 5, lo = Math.floor(s) - (Math.floor(s) % 2 === 0 ? 1 : 0);
    return [
      [ring(v)],
      [note([0, 4.0], s > 0 ? 'acute: positive' : 'obtuse: negative', 15)],
      [note([0, -4.0], `${n(lo)} to ${n(lo + 2)}`, 15)],
      [note([0, -3.3], `v·u = ${dot(v, u)}, ‖u‖ = 5`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { u, v }) => Math.abs(p + dot(v, u) / 5) < 0.06, hint: () => [note([3.8, -4.0], 'which side?', 15)] },
    { test: (p, { v }) => Math.abs(p - norm(v)) < 0.06, hint: () => [note([3.8, -4.0], 'shadow, not length', 15)] },
  ],
});

// ═════════════ vectors.orthogonal ═════════════
const OV: View = [-4.5, -3.6, 4.5, 3.6];
const perpOk = (p: number, u: V2) => Math.min(angleDiff(p, angOf(u) + PI / 2), angleDiff(p, angOf(u) - PI / 2));
const orthTurn = defineProbe<{ u: V2 }, number>({
  id: 'vectors.orthogonal/turn-to-zero', concept: 'vectors.orthogonal', pattern: 'set-angle', prompt: 'Turn v until u·v = 0.', difficulty: 1,
  generate: (r) => { let u: V2; do u = [r.int(-3, 3), r.int(-3, 3)]; while (norm(u) < 1.5 || ((u[0] === 0 || u[1] === 0) && r() < 0.7)); return { u }; },
  scene: ({ u }) => G(OV, arr([0, 0], u, 'given', `u ${fmtV(u)}`)),
  widget: ({ u }) => ({ k: 'angle', center: [0, 0], start: angOf(u) + 0.5, radius: 2.5 }),
  truth: ({ u }) => angOf(u) + PI / 2,
  judge: (p, { u }) => { const e = perpOk(p, u); return { ok: e <= 8 * DEG, err: e }; },
  // the square corner, and the zero worked out for the grid arrow (−u_y, u_x) that points the same way as v
  reveal: ({ u }) => [truthArrow([0, 0], P2(scale(perp2(normalize(u)), 2.5)), 'v'), arr([0, 0], P2(scale(perp2(normalize(u)), -2.5)), 'truth', 'or v', 2), poly([P2(scale(normalize(u), 0.4)), P2(add(scale(normalize(u), 0.4), scale(perp2(normalize(u)), 0.4))), P2(scale(perp2(normalize(u)), 0.4))], 'truth', false, false),
    truthText([0, -3.2], `${fac(u[0])}·${fac(-u[1])} + ${fac(u[1])}·${fac(u[0])} = 0`, 16)],
  hints: ({ u }) => {
    const a = angOf(u);
    return [
      [ring([0, 0], 0.5)],
      [note([0, 3.2], 'square corner', 16)],
      [poly(sectorPts([0, 0], 2.5, a + PI / 2 - 10 * DEG, 24 * DEG), 'hint', true), poly(sectorPts([0, 0], 2.5, a - PI / 2 - 14 * DEG, 24 * DEG), 'hint', true)],
      [note([0, -3.2], `${n(u[0])}·x ${sgnTxt(u[1])}·y = 0`, 15)],
    ];
  },
  misconceptions: [{ test: (p, { u }) => Math.min(angleDiff(p, angOf(u)), angleDiff(p, angOf(u) + PI)) < 12 * DEG, hint: () => [note([0, -2.5], '∥ gives max, not 0', 15)] }],
});

type FyI = { u: V2; c: number; y: number };
const orthFindY = defineProbe<FyI, V2>({
  id: 'vectors.orthogonal/find-height', concept: 'vectors.orthogonal', pattern: 'place-point', prompt: 'Place v’s tip so v ⟂ u.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.sign() * r.int(1, 3), b = r.pick([-2, -1, 1, 2]), c = r.sign() * r.int(1, 3), y = (-a * c) / b;
      if (Number.isInteger(y * 2) && Math.abs(y) <= 4 && Math.abs(y) >= 0.5) return { u: [a, b], c, y };
    }
  },
  scene: ({ u, c }) => G(VIEW, arr([0, 0], u, 'given', `u ${fmtV(u)}`), seg([c, -4.5], [c, 4.5], 'fixed', true, 1.6), txt([c + (c > 0 ? 0.9 : -0.9), 4.0], `x = ${n(c)}`, 'given', 15)),
  widget: ({ c }) => ({ k: 'point', start: [c, 0], snap: 0.5 }),
  truth: ({ c, y }) => [c, y],
  reveal: ({ u, c, y }) => {
    const a = normalize(u), b = normalize([c, y]), s = 0.45;
    return [truthArrow([0, 0], [c, y], 'v'), truthPoint([c, y]), poly([P2(scale(a, s)), P2(add(scale(a, s), scale(b, s))), P2(scale(b, s))], 'truth', false, false),
      truthText([-3, -4.0], `${fac(u[0])}·${fac(c)} + ${fac(u[1])}·${fac(y)} = 0`, 16)];
  },
  hints: ({ u, c, y }) => [
    [ring(u)],
    [nudge([c, 0], [c, Math.sign(y) * 1.2], y > 0 ? 'up' : 'down')],
    [seg([c, y - 1.5], [c, y + 0.5], 'hint', false, 6)],
    [note([-3, -4.0], `${n(u[0])}·${n(c)} ${sgnTxt(u[1])}·y = 0`, 15)],
  ],
  misconceptions: [{ test: (p, { c, y }) => near(p, [c, -y], 0.1), hint: () => [note([-3, -3.3], 'sign check: u·v = 0', 15)] }],
});

// ═════════════ vectors.cross ═════════════
function crossPair(r: Rng): [V3, V3] {
  for (;;) {
    const u: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 1)], v: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 1)];
    const t = cross(u, v);
    if (norm(u) >= 1 && norm(v) >= 1 && norm(t) >= 1 && t.every((x) => Math.abs(x) <= 3) && angleBetween(u, v) > 0.5 && angleBetween(u, v) < 2.6) return [u, v];
  }
}
const CV = { distance: 9.5, target: [0, 0, 0.4] as V3 };
const par3 = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
/** Why u × v is what it is: its parallelogram and area, square corners with u and v, and the curl u → v. */
function crossWhy(u: V3, v: V3): El3[] {
  const t = cross(u, v), et = normalize(t), c = curl3(u, v, 0.7), sq = (w: V3) => path3([P3(scale(normalize(w), 0.3)), P3(add(scale(normalize(w), 0.3), scale(et, 0.3))), P3(scale(et, 0.3))], 'truth');
  return [path3(parallelogram3(O3, u, v), 'truth', true), { k: 'text3', at: P3(add(add(u, v), scale(normalize(add(u, v)), 0.5))), text: `area ${n(norm(t), 1)}`, role: 'truth' },
    sq(u), sq(v), path3(c, 'truth'), ar3(c[11]!, c[14]!, 'truth', undefined, 2)];
}
/** H4 for u × v: each component's recipe with the numbers put in (not worked out), stacked in the empty upper left. */
const crossRecipe = (u: V3, v: V3): El3[] => [
  [`x: ${par3(u[1])}·${par3(v[2])} − ${par3(u[2])}·${par3(v[1])}`, 3.1], [`y: ${par3(u[2])}·${par3(v[0])} − ${par3(u[0])}·${par3(v[2])}`, 2.65], [`z: ${par3(u[0])}·${par3(v[1])} − ${par3(u[1])}·${par3(v[0])}`, 2.2],
].map(([text, z]): El3 => ({ k: 'text3', at: [-2.5, -2, z as number], text: text as string, role: 'hint', size: 15 }));
const crossTip = defineProbe<{ u: V3; v: V3 }, V3>({
  id: 'vectors.cross/place-tip', concept: 'vectors.cross', pattern: 'place-point', prompt: 'Place the tip of u × v.', difficulty: 3,
  generate: (r) => { const [u, v] = crossPair(r); return { u, v }; },
  scene: ({ u, v }) => scene3([floor3(7), ...axes3(1.2), path3(parallelogram3(O3, u, v), 'fixed', true), ar3(O3, u, 'given', `u ${fmtV(u)}`), ar3(O3, v, 'accent', `v ${fmtV(v)}`)], CV),
  widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.5 }),
  truth: ({ u, v }) => cross(u, v),
  tolerance: 0.25,
  reveal: ({ u, v }) => [ar3(O3, cross(u, v), 'truth', `u × v ${fmtV(cross(u, v))}`), ...crossWhy(u, v)],
  hints: ({ u, v }) => {
    const t = cross(u, v);
    return [
      [{ k: 'plane3', point: O3, normal: t, size: 4, role: 'hint', opacity: 0.16 }],
      [{ k: 'axis3', point: O3, dir: t, length: 7, role: 'hint' }, note3(P3(scale(normalize(t), -1.5)), '⟂ to both')],
      [note3([0, 0, 3.3], `length = area ≈ ${n(norm(t), 1)}`)],
      crossRecipe(u, v),
    ];
  },
  misconceptions: [{ test: (p, { u, v }) => near(p, scale(cross(u, v), -1), 0.25), hint: ({ u, v }) => [path3(curl3(u, v, 0.9)), note3([0, 0, 3.3], 'curl u → v')] }],
});

const crossArea = defineProbe<{ u: V3; v: V3 }, number>({
  id: 'vectors.cross/area', concept: 'vectors.cross', pattern: 'set-value', prompt: 'How long is u × v?', difficulty: 2,
  generate: (r) => { for (;;) { const [u, v] = crossPair(r); if (norm(cross(u, v)) <= 7.5) return { u, v }; } },
  scene: ({ u, v }) => scene3([floor3(7), { k: 'path3', pts: parallelogram3(O3, u, v), role: 'given', closed: true }, ar3(O3, u, 'given', `u ${fmtV(u)}`), ar3(O3, v, 'accent', `v ${fmtV(v)}`)], CV),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ u, v }) => snapTo(norm(cross(u, v)), 0.1),
  tolerance: 0.1,
  reveal: ({ u, v }) => [ar3(O3, cross(u, v), 'truth', `‖u × v‖ ≈ ${n(norm(cross(u, v)), 1)}`), ...crossWhy(u, v)],
  hints: ({ u, v }) => {
    // the words go on the empty side of the origin, opposite the parallelogram, so they never sit on u, v or their labels
    const A = norm(cross(u, v)), f = Math.floor(A), foot = P3(project(v, u)), c = P3(scale(normalize(add(u, v)), -1.6));
    return [
      [path3(parallelogram3(O3, u, v), 'hint', true)],
      [note3([c[0], c[1], c[2] + 0.5], 'base × height')],
      [note3(c, `${f} to ${f + 1}`)],
      // base along u, height from v's tip square down onto u's line: both measured, the product is left to do
      [seg3(v, foot, 'hint', true), note3(P3(scale(u, 0.5)), `base ${n(norm(u), 2)}`), note3(lerp3(v, foot, 0.5), `height ${n(dist(v, foot), 2)}`)],
    ];
  },
  misconceptions: [{ test: (p, { u, v }) => Math.abs(p - norm(u) * norm(v)) < 0.06 && Math.abs(norm(u) * norm(v) - norm(cross(u, v))) > 0.2, hint: ({ u, v }) => [note3(P3(add(scale(normalize(add(u, v)), -1.6), [0, 0, 1])), 'height, not side')] }],
});

// u and v flat on the floor: u × v points straight up or down, and its signed height is the
// parallelogram's area with the curl's sign: u₁v₂ − u₂v₁, the one component a flat pair leaves
const crossFlat = defineProbe<{ u: V3; v: V3 }, number>({
  id: 'vectors.cross/flat-pair', concept: 'vectors.cross', pattern: 'set-value', prompt: 'Both lie flat. Signed height of u × v?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const u: V3 = [r.int(-2, 2), r.int(-2, 2), 0], v: V3 = [r.int(-2, 2), r.int(-2, 2), 0], z = u[0] * v[1] - u[1] * v[0];
      if (norm(u) >= 1 && norm(v) >= 1 && z !== 0 && Math.abs(z) <= 4 && Math.abs(z) !== Math.abs(dot(u, v)) && angleBetween(u, v) > 0.4 && angleBetween(u, v) < PI - 0.4) return { u, v };
    }
  },
  scene: ({ u, v }) => scene3([floor3(6), ...axes3(1.2), { k: 'path3', pts: parallelogram3(O3, u, v), role: 'fixed', closed: true }, ar3(O3, u, 'given', `u ${fmtV(u)}`), ar3(O3, v, 'accent', `v ${fmtV(v)}`)],
    { distance: 9, target: [0, 0, 0.3], pitch: 0.85 }),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, start: 0, display: 'slider' }),
  truth: ({ u, v }) => u[0] * v[1] - u[1] * v[0],
  reveal: ({ u, v }) => { const z = u[0] * v[1] - u[1] * v[0]; return [ar3(O3, [0, 0, z], 'truth', `u × v = (0, 0, ${n(z)})`), ...crossWhy(u, v)]; },
  hints: ({ u, v }) => {
    const z = u[0] * v[1] - u[1] * v[0], c = curl3(u, v, 0.8), lo = Math.max(1, Math.abs(z) - 1 - (Math.abs(z) % 2));
    return [
      [path3(parallelogram3(O3, u, v), 'hint', true)],
      [path3(c), nudge3(c[11]!, c[14]!), nudge3(O3, [0, 0, 0.9 * Math.sign(z)], z > 0 ? 'curl: up' : 'curl: down')],
      [note3(P3(add(scale(add(u, v), 0.5), [0, 0, 0.4])), `area ${lo} to ${lo + 2}`)],
      [{ k: 'text3', at: [-2.5, -2, 2.2], text: `${par3(u[0])}·${par3(v[1])} − ${par3(u[1])}·${par3(v[0])}`, role: 'hint', size: 15 }],
    ];
  },
  misconceptions: [
    { test: (p, { u, v }) => p === -(u[0] * v[1] - u[1] * v[0]), hint: ({ u, v }) => [path3(curl3(u, v, 0.8)), note3([0, 0, 1.6], 'curl u → v')] },
    { test: (p, { u, v }) => p === u[0] * v[1] + u[1] * v[0] && u[1] * v[0] !== 0, hint: () => [note3([0, 0, 1.6], 'minus, not plus')] },
    { test: (p, { u, v }) => p === dot(u, v), hint: () => [note3([0, 0, 1.6], 'area, not dot')] },
  ],
});

// ═════════════ vectors.right-hand ═════════════
const rhSwap = defineProbe<{ u: V3; v: V3 }, V3>({
  id: 'vectors.right-hand/swap-order', concept: 'vectors.right-hand', pattern: 'place-point', prompt: 'Place the tip of v × u.', difficulty: 2,
  generate: (r) => { const [u, v] = crossPair(r); return { u, v }; },
  scene: ({ u, v }) => scene3([floor3(7), ar3(O3, u, 'given', 'u'), ar3(O3, v, 'accent', 'v'), ar3(O3, cross(u, v), 'given', 'u × v', 2)], CV),
  widget: ({ u, v }) => ({ k: 'point3', start: cross(u, v), snap: 0.5 }),
  truth: ({ u, v }) => cross(v, u),
  tolerance: 0.25,
  reveal: ({ u, v }) => [ar3(O3, cross(v, u), 'truth', 'v × u')],
  hints: ({ u, v }) => [
    [ring3(cross(u, v), 0.3)],
    [path3(curl3(v, u, 0.9)), nudge3(curl3(v, u, 0.9)[12]!, curl3(v, u, 0.9)[14]!, 'curl v → u')],
    [{ k: 'axis3', point: O3, dir: cross(u, v), length: 7, role: 'hint' }, note3(P3(scale(normalize(cross(u, v)), 1.2)), 'same line')],
    [nudge3(O3, P3(scale(normalize(cross(v, u)), 0.8)), 'flip')],
  ],
  misconceptions: [{ test: (p, { u, v }) => near(p, cross(u, v), 0.25), hint: ({ u, v }) => [note3(P3(add(cross(u, v), [0, 0, 0.4])), 'order matters')] }],
});

type RhI = { u: V2; v: V2; out: boolean; answer: number };
const facePic = (out: boolean): Pic => (o, s) => [
  { k: 'circle', c: T(o, s, [0, 0.3]), r: 1.4 * s, role: 'given' },
  ...(out ? [dot2(T(o, s, [0, 0.3]), 'given', undefined, 9)] : [seg(T(o, s, [-1, -0.7]), T(o, s, [1, 1.3]), 'given', false, 3), seg(T(o, s, [-1, 1.3]), T(o, s, [1, -0.7]), 'given', false, 3)]),
  txt(T(o, s, [0, -2.1]), out ? 'toward you' : 'away from you', 'given', 16),
];
const rhFace = defineProbe<RhI, number>({
  id: 'vectors.right-hand/out-or-in', concept: 'vectors.right-hand', pattern: 'pick-picture', prompt: 'Which way does u × v point?', difficulty: 1,
  generate: (r) => { const [u, v] = twoArrows(r, 3, 30); return { u, v, out: cross2(u, v) > 0, answer: r.int(0, 1) }; },
  scene: ({ u, v }) => G(OV, arr([0, 0], u, 'given', 'u'), arr([0, 0], v, 'accent', 'v'), txt([-3, 3.1], 'page = u, v plane', 'given', 15)),
  widget: ({ out, answer }) => ({ k: 'choice', options: [answer === 0 ? out : !out, answer === 0 ? !out : out].map((x) => miniScene(facePic(x))) }),
  truth: ({ answer }) => answer,
  // the curl u → v (the fingers), and the thumb's end: a dot coming out of the page, or a cross going in (as on the cards)
  reveal: ({ u, v, out }) => {
    const a = angOf(u), sp = wrap(angOf(v) - a), pts = arcPts([0, 0], 1.3, a, sp);
    return [poly(pts.slice(0, -1), 'truth', false, false, 3), arr(pts[pts.length - 3]!, pts[pts.length - 1]!, 'truth', undefined, 3),
      { k: 'circle', c: [3.2, 2.6], r: 0.5, role: 'truth' },
      ...(out ? [dot2([3.2, 2.6], 'truth', undefined, 6)] : [seg([2.85, 2.25], [3.55, 2.95], 'truth', false, 3), seg([2.85, 2.95], [3.55, 2.25], 'truth', false, 3)]),
      truthText([3.2, 1.8], out ? 'toward you' : 'away from you', 15)];
  },
  hints: ({ u, v }) => {
    const a = angOf(u), sp = wrap(angOf(v) - a), pts = arcPts([0, 0], 1.3, a, sp);
    return [
      [ring([0, 0], 0.5)],
      [poly(pts.slice(0, -1), 'hint', false, false, 2.5), nudge(pts[pts.length - 3]!, pts[pts.length - 1]!)],
      [note([-3, -3.1], 'ccw → toward you', 15)],
      [note([-3, -2.4], sp > 0 ? 'this curl: ccw' : 'this curl: cw', 15)],
    ];
  },
  misconceptions: [{ test: (p, i) => p !== i.answer, hint: () => [note([3, -3.1], 'thumb follows curl', 15)] }],
});

// ═════════════ vectors.triple-product ═════════════
const YV = 0.4;
const tripleSketch = defineProbe<{ A: number; L: number }, number[]>({
  id: 'vectors.triple-product/tilt-sketch', concept: 'vectors.triple-product', pattern: 'sketch-curve', prompt: 'Tilt w over. Sketch the signed volume.', difficulty: 3,
  generate: (r) => { const [A, L] = r.pick([[2, 2], [3, 1.5], [3, 2], [4, 1.5], [4, 2]] as const); return { A, L }; },
  scene: ({ A, L }) => scene2([-6.6, -3.9, 7, 3.9],
    seg([-6, -1.2], [-2.2, -1.2], 'given', false, 6), seg([-4.1, -1.2], [-4.1, 1.6], 'fixed', true, 1.2),
    arr([-4.1, -1.2], P2(add([-4.1, -1.2], scale(dir(90 - 35), 0.9 * L))), 'accent', 'w', 3), poly(arcPts([-4.1, -1.2], 0.8, 90 * DEG, -35 * DEG), 'given', false, false, 1.5),
    txt([-4.75, -0.1], 'tilt', 'given', 14), txt([-4.1, -1.9], `base area ${n(A)}`, 'given', 15), txt([-4.1, -2.6], `‖w‖ = ${n(L)}`, 'given', 15),
    ...plotAxes(0, 6, -3.5, 3.5, [[0, '0°'], [1, ''], [2, ''], [3, '90°'], [4, ''], [5, ''], [6, '180°']], valTicks(YV, 8, 2)), txt([0.75, 3.7], 'volume', 'given', 14), txt([6.5, 0.35], 'tilt', 'given', 14)),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 31, yMin: -3.5, yMax: 3.5 }),
  truth: ({ A, L }) => samplesOf(0, 6, 31, (x) => YV * A * L * Math.cos(x * 30 * DEG)),
  reveal: ({ A, L }) => [{ k: 'curve', f: (x) => YV * A * L * Math.cos(x * 30 * DEG), from: 0, to: 6, role: 'truth', width: 3 }],
  hints: ({ A, L }) => {
    const m = YV * A * L;
    return [
      [ring([-4, -0.4], 0.9)],
      [mark([3, 0]), note([3, 0.55], 'w lies flat', 14)],
      [seg([0, m], [6, m], 'hint', true, 1.5), seg([0, -m], [6, -m], 'hint', true, 1.5), note([6.5, m], n(A * L), 13)],
      [mark([0, m]), mark([6, -m]), note([1, m + 0.4], 'upright: full', 13)],
    ];
  },
  misconceptions: [{ test: (p, { A, L }) => rmsTo(p, samplesOf(0, 6, 31, (x) => YV * A * L * Math.abs(Math.cos(x * 30 * DEG)))) < 0.84, hint: () => [note([4.5, -2.8], 'below base: negative', 14)] }],
});

type BoxI = { u: V3; v: V3; w: V3 };
const boxEdges = (u: V3, v: V3, w: V3): El3[] => {
  const c = (a: number, b: number, d: number) => P3(add(add(scale(u, a), scale(v, b)), scale(w, d)));
  const out: El3[] = [];
  for (const [a, b] of [[0, 0], [1, 0], [0, 1], [1, 1]] as const) {
    out.push(seg3(c(a, b, 0), c(a, b, 1), 'fixed'));
    out.push(seg3(c(a, 0, b), c(a, 1, b), 'fixed'));
    out.push(seg3(c(0, a, b), c(1, a, b), 'fixed'));
  }
  return out;
};
const tripleBox = defineProbe<BoxI, number>({
  id: 'vectors.triple-product/box-volume', concept: 'vectors.triple-product', pattern: 'set-value', prompt: 'Signed volume u·(v × w)?', difficulty: 2,
  generate: (r) => ({ u: [r.int(1, 3), 0, 0], v: [r.int(-1, 1), r.int(1, 2), 0], w: [r.int(-1, 1), r.int(-1, 1), r.pick([-2, -1, 1, 2])] }),
  scene: ({ u, v, w }) => scene3([floor3(7), ...boxEdges(u, v, w), ar3(O3, u, 'given', `u ${fmtV(u)}`), ar3(O3, v, 'given', `v ${fmtV(v)}`), ar3(O3, w, 'accent', `w ${fmtV(w)}`)], { distance: 8.5, target: [0.8, 0.6, 0.2] }),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: ({ u, v, w }) => dot(u, cross(v, w)),
  reveal: ({ u, v, w }) => [note3(P3(add(scale(add(u, v), 0.5), [0, 0, w[2] + 0.5])), `volume ${n(dot(u, cross(v, w)))}`), { k: 'box3', g: homog(identity(3), P3(scale(add(add(u, v), w), 0.5))), half: [0.05, 0.05, 0.05], role: 'truth' }],
  hints: ({ u, v, w }) => {
    const b = P3(scale(add(u, v), 0.5));
    return [
      [path3(parallelogram3(O3, u, v), 'hint', true)],
      [note3([b[0], b[1], 1.6], 'base × height')],
      [note3(P3(add(w, [0, 0, 0.35])), w[2] > 0 ? 'w above: +' : 'w below: −')],
      [seg3(w, [w[0], w[1], 0], 'hint', true), note3([b[0], b[1], -0.3], `base = ${u[0] * v[1]}`)],
    ];
  },
  misconceptions: [{ test: (p, { u, v, w }) => p === -dot(u, cross(v, w)), hint: ({ w }) => [note3(P3(add(w, [0, 0, 0.35])), w[2] > 0 ? 'w above: +' : 'w below: −')] }],
});

const probesB = [spanShape, spanReach, indepPick, rankCount, dotSketch, dotSum, dotShadow, angDial, angFromCos, projShadow, projLen, orthTurn, orthFindY, crossFlat, crossTip, crossArea, rhSwap, rhFace, tripleSketch, tripleBox];

// ═════════════ vectors.basis ═════════════
type BasI = { b1: V2; b2: V2; p: number; q: number; k: 1 | 2 };
function skewBasis(r: Rng): [V2, V2] {
  for (;;) {
    const [b1, b2] = twoArrows(r, 2, 35);
    const a = angleBetween(b1, b2) / DEG;
    if (Math.abs(a - 90) > 15 && norm(b1) <= 2.3 && norm(b2) <= 2.3) return [b1, b2];
  }
}
/** k·b written the usual way: b, −b, 2b. */
const coefTxt = (k: number, b: string) => (k === 1 ? b : k === -1 ? `−${b}` : `${n(k)}${b}`);
const basisPlace = defineProbe<BasI, V2>({
  id: 'vectors.basis/skewed-point', concept: 'vectors.basis', pattern: 'place-point', prompt: 'Place the point with these b-coordinates.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [b1, b2] = skewBasis(r), p = r.pick([-2, -1, 1, 2]), q = r.pick([-2, -1, 1, 2]);
      const t = add(scale(b1, p), scale(b2, q));
      if (inView(t, VIEW, 0.5) && norm(t) >= 1 && !near(t, [p, q], 0.3) && inView(scale(b1, p), VIEW, 0.3)) return { b1, b2, p, q, k: 1 };
    }
  },
  scene: ({ b1, b2, p, q }) => G(VIEW, arr([0, 0], b1, 'given', 'b₁'), arr([0, 0], b2, 'accent', 'b₂'), txt([-3.6, 3.9], `(${n(p)}, ${n(q)}) in b₁, b₂`, 'given', 20)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ b1, b2, p, q }) => P2(add(scale(b1, p), scale(b2, q))),
  reveal: ({ b1, b2, p, q }) => [arr([0, 0], P2(scale(b1, p)), 'truth', coefTxt(p, 'b₁'), 2.5), arr(P2(scale(b1, p)), P2(add(scale(b1, p), scale(b2, q))), 'truth', coefTxt(q, 'b₂'), 2.5), truthPoint(P2(add(scale(b1, p), scale(b2, q))))],
  hints: ({ b1, b2, p, q }) => [
    [ring(b1), ring(b2)],
    [nudge([0, 0], P2(scale(b1, Math.sign(p) * 0.7)), `${n(p)} of b₁`)],
    lattice(b1, b2, 5),
    // the second step: from the end of the b₁ step, half of the b₂ step (where it starts and which way it goes)
    [dot2(P2(scale(b1, p)), 'hint', undefined, 5), arr(P2(scale(b1, p)), P2(add(scale(b1, p), scale(b2, 0.5 * q))), 'hint', `then ${coefTxt(q, 'b₂')}`, 2.5)],
  ],
  misconceptions: [
    { test: (x, { p, q }) => near(x, [p, q], 0.1), hint: () => [note([-3.6, -3.9], 'b-steps, not grid', 15)] },
    { test: (x, { b1, b2, p, q }) => p !== q && near(x, add(scale(b1, q), scale(b2, p)), 0.1), hint: () => [note([-3.6, -3.9], 'first number: b₁', 15)] },
  ],
});

const basisRead = defineProbe<BasI, number>({
  id: 'vectors.basis/read-coordinate', concept: 'vectors.basis', pattern: 'set-value', prompt: 'What is W’s coordinate along that arrow?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [b1, b2] = skewBasis(r), p = r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]), q = r.pick([-2, -1.5, -1, -0.5, 0.5, 1, 1.5, 2]);
      const t = add(scale(b1, p), scale(b2, q));
      if (inView(t, VIEW, 0.5) && norm(t) >= 1 && p !== q) return { b1, b2, p, q, k: r.pick([1, 2] as const) };
    }
  },
  scene: ({ b1, b2, p, q, k }) => G(VIEW, arr([0, 0], b1, k === 1 ? 'accent' : 'given', 'b₁'), arr([0, 0], b2, k === 2 ? 'accent' : 'given', 'b₂'), dot2(P2(add(scale(b1, p), scale(b2, q))), 'given', 'W', 7), txt([-3.6, 3.9], `W = ${k === 1 ? '?' : n(p)}·b₁ + ${k === 2 ? '?' : n(q)}·b₂`, 'given', 20)),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ p, q, k }) => (k === 1 ? p : q),
  reveal: ({ b1, b2, p, q }) => [arr([0, 0], P2(scale(b1, p)), 'truth', `${n(p)}b₁`, 2.5), arr(P2(scale(b1, p)), P2(add(scale(b1, p), scale(b2, q))), 'truth', `${n(q)}b₂`, 2.5)],
  hints: ({ b1, b2, p, q, k }) => {
    const W = P2(add(scale(b1, p), scale(b2, q))), mine = k === 1 ? b1 : b2, other = k === 1 ? b2 : b1, wo = k === 1 ? q : p;
    return [
      [ring(W)],
      [nudge(W, P2(add(W, scale(other, -wo * 0.5))), 'slide along other')],
      lattice(b1, b2, 5),
      [lineThrough([0, 0], mine), seg(W, P2(add(W, scale(other, -wo))), 'hint', false, 2.5)],
    ];
  },
  misconceptions: [{ test: (x, { p, q, k }) => x === (k === 1 ? q : p), hint: () => [note([-3.6, -3.9], 'the other arrow', 15)] }],
});

// ═════════════ vectors.orthonormal ═════════════
type OnI = { e1: V2; P: V2; k: 0 | 1 };
const onShadow = defineProbe<OnI, number>({
  id: 'vectors.orthonormal/shadow-coordinate', concept: 'vectors.orthonormal', pattern: 'set-value', prompt: 'P’s coordinate along the marked axis?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const u = r.pick(U345), e1 = P2(scale(u, 0.2)), P: V2 = [r.int(-4, 4), r.int(-3, 3)], k = r.pick([0, 1] as const);
      const e = k ? perp2(e1) : e1, c = dot(P, e);
      if (Math.abs(c) >= 0.6 && Math.abs(c) <= 5.5 && norm(P) >= 2 && Math.abs(c - P[k]) > 0.3 && Math.abs(c - dot(P, k ? e1 : perp2(e1))) > 0.3) return { e1, P, k };
    }
  },
  scene: ({ e1, P, k }) => {
    const e2 = perp2(e1), ek = k ? e2 : e1;
    return G(VIEW, lineThrough([0, 0], e1, 'fixed', 16, false), lineThrough([0, 0], e2, 'fixed', 16, false),
      ...Array.from({ length: 13 }, (_, i) => i - 6).filter((t) => t !== 0).map((t) => seg(P2(add(scale(ek, t), scale(perp2(ek), -0.15))), P2(add(scale(ek, t), scale(perp2(ek), 0.15))), 'fixed', false, 1.5)),
      arr([0, 0], e1, k ? 'given' : 'accent', 'e₁', 3), arr([0, 0], e2, k ? 'accent' : 'given', 'e₂', 3), dot2(P, 'given', `P ${fmtV(P)}`, 7));
  },
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ e1, P, k }) => snapTo(dot(P, k ? perp2(e1) : e1), 0.1),
  tolerance: 0.1,
  reveal: ({ e1, P, k }) => { const e = k ? perp2(e1) : e1, c = dot(P, e); return [seg(P, P2(scale(e, c)), 'truth', true), truthPoint(P2(scale(e, c)), n(c))]; },
  hints: ({ e1, P, k }) => {
    const e = k ? perp2(e1) : e1, c = dot(P, e), f = P2(scale(e, c));
    return [
      [ring(P)],
      [nudge(P, P2(add(P, scale(sub(f, P), 0.45))), '⟂ drop')],
      [seg(P2(scale(e, c - 1.3)), P2(scale(e, c + 0.7)), 'hint', false, 6)],
      [note([0, -4.0], `${n(P[0])}·${n(e[0])} ${sgnTxt(P[1] * e[1])}`, 15)],
    ];
  },
  misconceptions: [{ test: (x, { P, k }) => Math.abs(x - P[k]) < 0.06, hint: () => [note([0, 4.0], 'tilted axes, not x', 15)] }],
});

type OnPick = { th: number; kinds: string[]; answer: number };
const onPairPic = (th: number, kind: string): Pic => (o, s) => {
  const U = 1.8, a = dir(th), b = dir(th + (kind === 'sixty' ? 60 : 90));
  const la = kind === 'short' ? 0.55 : 1, lb = kind === 'long' ? 1.5 : kind === 'short' ? 0.55 : 1;
  return [...miniAxes(o, s), { k: 'circle', c: o, r: U * s, role: 'fixed', dash: true },
    arr(o, T(o, s, scale(a, U * la)), 'given', undefined, 2.5), arr(o, T(o, s, scale(b, U * lb)), 'accent', undefined, 2.5)];
};
const onPick = defineProbe<OnPick, number>({
  id: 'vectors.orthonormal/which-pair', concept: 'vectors.orthonormal', pattern: 'pick-picture', prompt: 'Which pair is orthonormal?', difficulty: 1,
  generate: (r) => { const { options, answer } = shuffled(r, 'ok', ['long', 'sixty', 'short']); return { th: r.int(0, 23) * 15, kinds: options, answer }; },
  scene: ({ th, kinds }) => panelScene(kinds.map((k) => onPairPic(th, k))),
  widget: ({ th, kinds }) => ({ k: 'choice', options: kinds.map((k) => miniScene(onPairPic(th, k))) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [poly(rect(PANEL_O[answer]![0] - 3.15, -3.15, PANEL_O[answer]![0] + 3.15, 3.15), 'truth', false, true, 4)],
  hints: ({ th }) => [
    PANEL_O.map((o) => ring(o, 0.4)),
    [note(PANEL_NOTE, 'length 1 and ⟂', 15)],
    PANEL_O.map((o): El2 => ({ k: 'circle', c: o, r: 1.8 * 0.95, role: 'hint' })),
    PANEL_O.map((o) => seg(T(o, 0.95, scale(dir(th + 90), -2.6)), T(o, 0.95, scale(dir(th + 90), 2.6)), 'hint', true, 1.5)),
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'long', hint: () => [note([-7, -3.75], 'one too long', 15)] },
    { test: (p, i) => i.kinds[p] === 'sixty', hint: () => [note(PANEL_MISC, 'not a right angle', 15)] },
    { test: (p, i) => i.kinds[p] === 'short', hint: () => [note([7, -3.75], 'both too short', 15)] },
  ],
});

// ═════════════ vectors.frames ═════════════
const colsOf = (R: Mat): V3[] => [0, 1, 2].map((j) => P3([R[0]![j]!, R[1]![j]!, R[2]![j]!]));
const frameArrows = (o: V3, R: Mat, len = 1, role?: Role): El3[] => colsOf(R).map((c, j) => ar3(o, P3(add(o, scale(c, len))), role ?? (['x', 'y', 'z'] as const)[j]!, 'xyz'[j], 3));
const FRAME_X = [-4.5, -1.5, 1.5, 4.5];
// A generic slant: every world axis shows at least 0.6 of its length, so no axis of a quarter-turn frame is a stub.
// The frames float FZ above the floor with dashed drops from each tip: where a drop lands on the floor tells
// whether that tip comes toward you or goes away (a bare projection fits both handednesses).
const FRAME_VIEW = { distance: 12, target: [0, 0, 1.0] as V3, yaw: -1.05, pitch: 0.5 };
const FZ = 1.3;
const frameAt = (k: number): V3 => [FRAME_X[k]!, 0, FZ];
const frameDrops = (o: V3, R: Mat, len = 1): El3[] => colsOf(R).flatMap((c) => {
  const t = P3(add(o, scale(c, len)));
  return [seg3(t, [t[0], t[1], 0], 'fixed', true), pt3([t[0], t[1], 0], 'fixed', undefined, 0.04)];
});
const quarterR = (r: Rng): Mat => mul(mul(rotZ(r.int(0, 3) * 90 * DEG), rotX(r.int(0, 3) * 90 * DEG)), rotZ(r.int(0, 1) * 90 * DEG));
const roundM = (R: Mat): Mat => R.map((row) => row.map((x) => Math.round(x)));
type FrI = { Rs: Mat[]; answer: number };
const framesPick = defineProbe<FrI, number>({
  id: 'vectors.frames/right-handed', concept: 'vectors.frames', pattern: 'pick-picture', prompt: 'Which frame is right-handed?', difficulty: 2,
  generate: (r) => {
    const Rs: Mat[] = [0, 1, 2, 3].map(() => {
      const R = roundM(quarterR(r)), c = r.int(0, 2);
      return R.map((row) => row.map((x, j) => (j === c ? -x : x)));
    });
    const answer = r.int(0, 3);
    Rs[answer] = roundM(quarterR(r));
    return { Rs, answer };
  },
  scene: ({ Rs }) => scene3([floor3(12), ...Rs.flatMap((R, k) => [...frameArrows(frameAt(k), R, 1), ...frameDrops(frameAt(k), R), { k: 'text3', at: [FRAME_X[k]!, -1.6, 0], text: 'ABCD'[k]!, role: 'given' } as El3])], FRAME_VIEW),
  widget: ({ Rs }) => ({ k: 'choice', options: Rs.map((R) => scene3([floor3(3), ...frameArrows([0, 0, FZ], R, 1), ...frameDrops([0, 0, FZ], R)], { distance: 5, target: [0, 0, 0.9], yaw: FRAME_VIEW.yaw, pitch: FRAME_VIEW.pitch })) }),
  truth: ({ answer }) => answer,
  // the curl x → y on the right-handed frame, and the thumb x × y landing on its own z
  reveal: ({ Rs, answer }) => {
    const o = frameAt(answer), [x, y] = colsOf(Rs[answer]!) as [V3, V3, V3];
    return [{ k: 'sphere3', c: o, r: 1.25, role: 'truth', opacity: 0.12 }, path3(curl3(x, y, 0.6).map((p) => P3(add(p, o))), 'truth'),
      ar3(o, P3(add(o, scale(cross(x, y), 1.35))), 'truth', 'x × y', 4)];
  },
  hints: ({ Rs }) => [
    [note3([0, 0, 3.0], 'curl x → y')],
    Rs.map((R, k) => path3(curl3(colsOf(R)[0]!, colsOf(R)[1]!, 0.6).map((p) => P3(add(p, frameAt(k)))))),
    [note3([0, 0, 2.6], 'thumb along z?')],
    Rs.map((R, k) => ar3(frameAt(k), P3(add(frameAt(k), scale(cross(colsOf(R)[0]!, colsOf(R)[1]!), 0.7))), 'hint', undefined, 4)),
  ],
});

type FzI = { o: V3; R: Mat };
const framesZ = defineProbe<FzI, V3>({
  id: 'vectors.frames/missing-z', concept: 'vectors.frames', pattern: 'place-point', prompt: 'Place the tip of this frame’s z-axis.', difficulty: 2,
  generate: (r) => ({ o: [r.int(-1, 1), r.int(-1, 1), 1.5], R: roundM(quarterR(r)) }),
  scene: ({ o, R }) => scene3([floor3(6), pt3(o, 'given', 'o', 0.07), ...frameArrows(o, R, 1.2).slice(0, 2), seg3(o, [o[0], o[1], 0], 'fixed', true)], { distance: 8, target: [o[0], o[1], 1] }),
  // the handle starts off the frame, so its own (world-aligned) drag arrows never sit on the frame's origin
  widget: ({ o }) => ({ k: 'point3', start: [o[0] + 1.5, o[1] + 1.5, o[2]], snap: 0.1 }),
  truth: ({ o, R }) => P3(add(o, scale(colsOf(R)[2]!, 1.2))),
  tolerance: 0.25,
  reveal: ({ o, R }) => [path3(curl3(colsOf(R)[0]!, colsOf(R)[1]!, 0.7).map((p) => P3(add(p, o))), 'truth'), ar3(o, P3(add(o, scale(colsOf(R)[2]!, 1.2))), 'truth', 'z = x × y')],
  hints: ({ o, R }) => {
    const [x, y, z] = colsOf(R) as [V3, V3, V3];
    return [
      [ring3(o, 0.25)],
      [path3(curl3(x, y, 0.7).map((p) => P3(add(p, o))))],
      [{ k: 'axis3', point: o, dir: z, length: 4, role: 'hint' }],
      [note3(P3(add(o, [0, 0, 0.5])), 'z = x × y')],
    ];
  },
  misconceptions: [{ test: (p, { o, R }) => near(p, add(o, scale(colsOf(R)[2]!, -1.2)), 0.25), hint: ({ o }) => [note3(P3(add(o, [0, 0, 1.6])), 'right hand: x → y')] }],
});

// ═════════════ vectors.coords-in-frame ═════════════
const rot2v = (v: readonly number[], th: number): V2 => [Math.cos(th * DEG) * v[0]! - Math.sin(th * DEG) * v[1]!, Math.sin(th * DEG) * v[0]! + Math.cos(th * DEG) * v[1]!];
const rnd2 = (v: readonly number[]): V2 => [Math.round(v[0]! * 1e9) / 1e9, Math.round(v[1]! * 1e9) / 1e9];
type CfI = { o: V2; th: number; p: V2; k: 0 | 1 };
/** x_B / y_B names just past the tips of a 2D frame's axes (the colours alone do not say which is which). */
const axisNames = (o: V2, th: number, len: number, f: string): El2[] => [
  txt(P2(add(o, rot2v([len + 0.4, 0], th))), `x_${f}`, 'x', 13), txt(P2(add(o, rot2v([0, len + 0.4], th))), `y_${f}`, 'y', 13)];
const cfRead = defineProbe<CfI, number>({
  id: 'vectors.coords-in-frame/seen-from-b', concept: 'vectors.coords-in-frame', pattern: 'set-value', prompt: 'What is p’s coordinate in frame B?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const o: V2 = [r.int(-3, 3), r.int(-2, 2)], th = r.pick([0, 90, 180, -90, 90, -90]), p: V2 = [r.int(-5, 5), r.int(-4, 4)], k = r.pick([0, 1] as const);
      const loc = rnd2(rot2v(sub(p, o), -th));
      if (norm(o) < 1.5 || dist(p, o) < 1.5 || loc[k] === 0 || loc[k] === p[k] || (th !== 0 && loc[k] === sub(p, o)[k])) continue;
      return { o, th, p, k };
    }
  },
  scene: ({ o, th, p, k }) => G(VIEW, { k: 'frame', pose: { t: 0, x: 0, y: 0 }, role: 'fixed', label: 'A', len: 1.2 }, { k: 'frame', pose: { t: th * DEG, x: o[0], y: o[1] }, role: 'given', label: 'B', len: 1.6 },
    ...axisNames([0, 0], 0, 1.2, 'A'), ...axisNames(o, th, 1.6, 'B'),
    dot2(p, 'accent', 'p', 7), txt([-3.8, 3.9], `p’s ${k ? 'y' : 'x'} in B = ?`, 'accent', 20)),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 0, display: 'slider' }),
  truth: ({ o, th, p, k }) => rnd2(rot2v(sub(p, o), -th))[k],
  reveal: ({ o, th, p, k }) => { const loc = rnd2(rot2v(sub(p, o), -th)), ax = rot2v(k ? [0, 1] : [1, 0], th); return [arr(o, P2(add(o, scale(ax, loc[k]))), 'truth', `${n(loc[k])}`, 3), seg(P2(add(o, scale(ax, loc[k]))), p, 'truth', true)]; },
  hints: ({ o, th, p, k }) => {
    const ax = rot2v(k ? [0, 1] : [1, 0], th), c = rnd2(rot2v(sub(p, o), -th))[k], lo = c - 1 - (Math.abs(c) % 2);
    return [
      [ring(o), ring(p)],
      [nudge(o, P2(add(o, scale(ax, 1.3 * Math.sign(c)))), `${c < 0 ? 'against' : 'along'} B’s ${k ? 'y' : 'x'}`)],
      [note([-3.8, -3.9], `${n(lo)} to ${n(lo + 3)}`, 15)],
      [arr(o, p, 'hint', 'p − o', 2)],
    ];
  },
  misconceptions: [
    { test: (x, { p, k }) => x === p[k], hint: () => [note([3.8, -3.9], 'measure from B', 15)] },
    { test: (x, { o, th, p, k }) => th !== 0 && x === sub(p, o)[k], hint: () => [note([3.8, -3.9], 'B is turned', 15)] },
  ],
});

type CfpI = { o: V2; th: number; a: number; b: number };
const cfPlace = defineProbe<CfpI, V2>({
  id: 'vectors.coords-in-frame/place-from-b', concept: 'vectors.coords-in-frame', pattern: 'place-point', prompt: 'Place the point given in B.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const o: V2 = [r.int(-3, 3), r.int(-2, 2)], th = r.pick([90, 180, -90, 90, -90, 0]), a = r.sign() * r.int(1, 3), b = r.sign() * r.int(1, 3);
      const t = add(o, rot2v([a, b], th));
      if (inView(t, VIEW, 0.5) && norm(o) >= 1.5 && !near(t, [a, b], 0.3) && !near(t, add(o, [a, b]), 0.3) || (th === 0 && inView(t, VIEW, 0.5) && !near(t, [a, b], 0.3) && norm(o) >= 1.5)) return { o, th, a, b };
    }
  },
  scene: ({ o, th, a, b }) => G(VIEW, { k: 'frame', pose: { t: 0, x: 0, y: 0 }, role: 'fixed', label: 'A', len: 1.2 }, { k: 'frame', pose: { t: th * DEG, x: o[0], y: o[1] }, role: 'given', label: 'B', len: 1.6 },
    txt([-3.8, 3.9], `(${n(a)}, ${n(b)}) in B`, 'accent', 20)),
  widget: ({ o }) => ({ k: 'point', start: o, snap: 0.5 }),
  truth: ({ o, th, a, b }) => rnd2(add(o, rot2v([a, b], th))),
  reveal: ({ o, th, a, b }) => { const m = rnd2(add(o, rot2v([a, 0], th))), t = rnd2(add(o, rot2v([a, b], th))); return [arr(o, m, 'truth', `${n(a)}·x_B`, 2.5), arr(m, t, 'truth', `${n(b)}·y_B`, 2.5), truthPoint(t)]; },
  hints: ({ o, th, a, b }) => [
    [ring(o)],
    [nudge(o, P2(add(o, rot2v([Math.sign(a) * 1.3, 0], th))), 'along B’s x')],
    [zone(rnd2(add(o, rot2v([a, b], th))))],
    [arr(o, rnd2(add(o, rot2v([a, 0], th))), 'hint', `${n(a)}·x_B`, 2.5)],
  ],
  misconceptions: [
    { test: (x, { a, b }) => near(x, [a, b], 0.1), hint: () => [note([3.8, -3.9], 'start from B', 15)] },
    { test: (x, { o, a, b, th }) => th !== 0 && near(x, add(o, [a, b]), 0.1), hint: () => [note([3.8, -3.9], 'B is turned', 15)] },
  ],
});

// ═════════════ vectors.point-line-distance ═════════════
const DIRS3: V3[] = [[1, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 1], [0, 1, 1], [1, -1, 0], [-1, 0, 1]];
type PlI = { q: V3; w: V3; p: V3 };
const footOf = ({ q, w, p }: PlI): V3 => P3(add(q, scale(w, dot(sub(p, q), w) / dot(w, w))));
function genPl(r: Rng): PlI {
  for (;;) {
    const w = r.pick(DIRS3), q: V3 = [r.int(-1, 1), r.int(-1, 1), r.pick([0.5, 1])], p: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 3)];
    const i = { q, w, p }, f = footOf(i), lam = dot(sub(p, q), w) / dot(w, w);
    if (dist(p, f) >= 1 && Math.abs(lam) >= 0.5 && Math.abs(lam) <= 2.5 && f.every((x) => Math.abs(x) <= 3) && f[2] >= -0.5 && dist(p, q) > 1.2) return i;
  }
}
const lineEls = (q: V3, w: V3, role: Role = 'given', label = `ω ${fmtV(w)}`): El3[] => [seg3(P3(add(q, scale(normalize(w), -4.5))), P3(add(q, scale(normalize(w), 4.5))), role), pt3(q, role, 'q', 0.07), ar3(q, P3(add(q, w)), 'accent', label, 3)];
const plLam = ({ q, w, p }: PlI) => dot(sub(p, q), w) / dot(w, w);
/** A small square corner at the foot f, between the line direction w and the way up to p. */
const corner3 = (f: V3, w: readonly number[], p: V3, role: Role = 'hint', s = 0.3): El3 => {
  const a = scale(normalize(w), s), b = scale(normalize(sub(p, f)), s);
  return path3([P3(add(f, a)), P3(add(add(f, a), b)), P3(add(f, b))], role);
};
const plClosest = defineProbe<PlI, V3>({
  id: 'vectors.point-line-distance/closest-point', concept: 'vectors.point-line-distance', pattern: 'place-point', prompt: 'Place the line’s point closest to p.', difficulty: 3,
  // the foot must sit on the widget's 0.5 grid (q + λω with λ·ω_z on a quarter grid cannot be placed)
  generate: (r) => { for (;;) { const i = genPl(r); if (footOf(i).every((x) => Number.isInteger(Math.round(x * 1e9) / 1e9 * 2))) return i; } },
  scene: ({ q, w, p }) => scene3([floor3(7), ...lineEls(q, w), pt3(p, 'accent', 'p', 0.1), seg3(p, [p[0], p[1], 0], 'fixed', true), { k: 'text3', at: [0, 0, 3.6], text: `p ${fmtV(p)}, q ${fmtV(q)}`, role: 'given' }], { distance: 9, target: [0, 0, 0.8] }),
  widget: ({ p }) => ({ k: 'point3', start: p, snap: 0.5 }),
  truth: footOf,
  tolerance: 0.25,
  // the step λ = (p − q)·ω / ω·ω along the line, and the square corner at the foot
  reveal: (i) => {
    const f = footOf(i), lam = plLam(i);
    return [pt3(f, 'truth', fmtV(f), 0.1), seg3(i.p, f, 'truth'), seg3(i.q, f, 'truth', true), corner3(f, i.w, i.p, 'truth'),
      { k: 'text3', at: P3(add(lerp3(i.q, f, 0.5), [0, 0, -0.45])), text: `q ${lam < 0 ? '−' : '+'} ${n(Math.abs(lam))}ω`, role: 'truth' }];
  },
  hints: (i) => {
    const f = footOf(i), u = normalize(i.w), lam = plLam(i);
    return [
      [ring3(i.p, 0.3), ring3(P3(add(i.q, i.w)), 0.25)],
      [seg3(i.p, i.q, 'hint', true), note3(P3(add(lerp3(i.p, i.q, 0.5), [0, 0, 0.4])), `p − q = ${fmtV(sub(i.p, i.q))}`)],
      [{ k: 'segment3', a: P3(add(f, scale(u, -1.2))), b: P3(add(f, scale(u, 0.7))), role: 'hint', width: 8 }, note3(P3(add(i.q, [0, 0, 0.9])), 'λ = (p−q)·ω / ω·ω')],
      [note3(P3(add(i.q, [0, 0, -0.4])), `q ${lam < 0 ? '−' : '+'} ${n(Math.abs(lam))}ω`)],
    ];
  },
  misconceptions: [{ test: (x, { q }) => near(x, q, 0.25), hint: ({ q }) => [note3(P3(add(q, [0, 0, 0.5])), 'closest, not q')] }],
});

const plGap = defineProbe<PlI, number>({
  id: 'vectors.point-line-distance/gap', concept: 'vectors.point-line-distance', pattern: 'set-value', prompt: 'How far is p from the line?', difficulty: 3,
  generate: genPl,
  scene: ({ q, w, p }) => scene3([floor3(7), ...lineEls(q, w), pt3(p, 'accent', 'p', 0.1), seg3(p, [p[0], p[1], 0], 'fixed', true), { k: 'text3', at: [0, 0, 3.6], text: `p ${fmtV(p)}, q ${fmtV(q)}`, role: 'given' }], { distance: 9, target: [0, 0, 0.8] }),
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.1, start: 0, display: 'slider' }),
  truth: (i) => snapTo(dist(i.p, footOf(i)), 0.1),
  tolerance: 0.1,
  reveal: (i) => [seg3(i.p, footOf(i), 'truth'), corner3(footOf(i), i.w, i.p, 'truth'), pt3(footOf(i), 'truth', `gap ≈ ${n(dist(i.p, footOf(i)), 1)}`, 0.08)],
  hints: (i) => {
    const f = footOf(i), d = dist(i.p, f), fl = Math.floor(d), along = Math.abs(dot(sub(i.p, i.q), normalize(i.w)));
    return [
      [ring3(i.p, 0.3)],
      [nudge3(i.p, lerp3(i.p, f, 0.45), '⟂ to line')],
      [note3(P3(add(i.p, [0, 0, 0.5])), `${fl} to ${fl + 1}`)],
      [seg3(i.p, i.q, 'hint', true), seg3(i.q, f, 'hint', true), corner3(f, i.w, i.p), note3(lerp3(i.p, i.q, 0.5), `‖p − q‖ ≈ ${n(dist(i.p, i.q), 2)}`), note3(lerp3(i.q, f, 0.5), `along ≈ ${n(along, 2)}`)],
    ];
  },
  misconceptions: [{ test: (x, i) => Math.abs(x - dist(i.p, i.q)) < 0.06, hint: (i) => [note3(P3(add(i.q, [0, 0, 0.5])), 'not to q: ⟂')] }],
});

// ═════════════ vectors.triple-cross ═════════════
type TcI = { a: V3; b: V3; c: V3 };
function genTc(r: Rng, lim = 3): TcI {
  for (;;) {
    const a: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(-1, 2)], b: V3 = [r.int(-2, 2), r.int(-1, 2), r.int(0, 1)], c: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 2)];
    const bc = cross(b, c), t = cross(a, bc);
    if (norm(b) < 1 || norm(c) < 1 || norm(a) < 1 || norm(bc) < 1 || angleBetween(b, c) < 0.5 || angleBetween(b, c) > 2.6) continue;
    if (norm(t) < 1 || t.some((x) => Math.abs(x) > lim)) continue;
    const off = Math.abs(dot(normalize(a), normalize(bc)));
    if (off < 0.25 || off > 0.9) continue;
    return { a, b, c };
  }
}
const tcLabels = ({ a, b, c }: TcI): El3[] => [ar3(O3, a, 'accent', `a ${fmtV(a)}`), ar3(O3, b, 'given', `b ${fmtV(b)}`), ar3(O3, c, 'given', `c ${fmtV(c)}`)];
const tcPlace = defineProbe<TcI, V3>({
  id: 'vectors.triple-cross/place-tip', concept: 'vectors.triple-cross', pattern: 'place-point', prompt: 'Place the tip of a×(b×c).', difficulty: 4,
  generate: (r) => genTc(r),
  scene: (i) => scene3([floor3(7), ...axes3(1), ...tcLabels(i)], faceCam(cross(i.b, i.c), CV.distance, CV.target)),
  widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.5 }),
  truth: ({ a, b, c }) => cross(a, cross(b, c)),
  tolerance: 0.25,
  reveal: ({ a, b, c }) => [ar3(O3, cross(a, cross(b, c)), 'truth', `${fmtV(cross(a, cross(b, c)))}`)],
  hints: ({ a, b, c }) => [
    [{ k: 'plane3', point: O3, normal: cross(b, c), size: 5, role: 'hint', opacity: 0.16 }, note3(P3(scale(add(b, c), 0.6)), 'lands in here')],
    [ar3(O3, cross(b, c), 'hint', 'b × c', 2)],
    [zone3(cross(a, cross(b, c)))],
    [note3([0, 0, 2.6], `${n(dot(a, c))}·b − ${n(dot(a, b))}·c`.replace('− −', '+ '))],
  ],
  misconceptions: [{ test: (p, { a, b, c }) => near(p, cross(cross(a, b), c), 0.25) && !near(cross(cross(a, b), c), cross(a, cross(b, c)), 0.3), hint: () => [note3([0, 0, 3.0], 'b × c first')] }],
});

type TcPick = TcI & { kinds: string[]; answer: number };
const tcDirOf = (kind: string, { a, b, c }: TcI): V3 => {
  const t = normalize(cross(a, cross(b, c))), nn = normalize(cross(b, c));
  return P3(kind === 'in' ? t : kind === 'normal' ? nn : kind === 'a' ? normalize(a) : normalize(add(t, nn)));
};
const tcPickScene = (i: TcI, d: V3, compact: boolean): Scene3 => scene3([
  { k: 'plane3', point: O3, normal: cross(i.b, i.c), size: compact ? 3.6 : 6, role: 'fixed', opacity: 0.2 },
  ar3(O3, P3(scale(normalize(i.b), 1.4)), 'given', compact ? undefined : 'b', 2), ar3(O3, P3(scale(normalize(i.c), 1.4)), 'given', compact ? undefined : 'c', 2),
  ar3(O3, P3(scale(d, 1.8)), 'accent', undefined, 4),
], faceCam(cross(i.b, i.c), compact ? 5.5 : 8, [0, 0, 0.3]));
const tcWhere = defineProbe<TcPick, number>({
  id: 'vectors.triple-cross/which-way', concept: 'vectors.triple-cross', pattern: 'pick-picture', prompt: 'Where can a × (b × c) point?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = genTc(r, 9), { options, answer } = shuffled(r, 'in', ['normal', 'a', 'tilt']);
      const ds = options.map((k) => tcDirOf(k, i));
      if (ds.every((d, x) => ds.every((e, y) => x >= y || angleBetween(d, e) > 0.45))) return { ...i, kinds: options, answer };
    }
  },
  scene: (i) => scene3([{ k: 'plane3', point: O3, normal: cross(i.b, i.c), size: 6, role: 'fixed', opacity: 0.2 }, ...tcLabels(i)], faceCam(cross(i.b, i.c), CV.distance, CV.target)),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => tcPickScene(i, tcDirOf(k, i), true)) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [ar3(O3, P3(scale(tcDirOf('in', i), 2)), 'truth', 'in the plane')],
  hints: (i) => [
    [note3([0, 0, 2.6], 'b × c first')],
    [ar3(O3, cross(i.b, i.c), 'hint', 'b × c', 2)],
    [note3(P3(add(cross(i.b, i.c), [0, 0, 0.4])), '⟂ to b × c')],
    [{ k: 'plane3', point: O3, normal: cross(i.b, i.c), size: 6, role: 'hint', opacity: 0.2 }, note3(P3(scale(add(i.b, i.c), 0.6)), 'back in plane')],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'normal', hint: (i) => [note3(P3(add(cross(i.b, i.c), [0, 0, 0.8])), 'that is b × c')] },
    { test: (p, i) => i.kinds[p] === 'a', hint: () => [note3([0, 0, 3.0], 'it is ⟂ to a')] },
  ],
});

type TcwI = TcI & { which: 'x' | 'y' };
const tcWeights = defineProbe<TcwI, number>({
  id: 'vectors.triple-cross/weights', concept: 'vectors.triple-cross', pattern: 'set-value', prompt: 'Find the weight in a×(b×c).', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = genTc(r, 9), which = r.pick(['x', 'y'] as const), v = which === 'x' ? dot(i.a, i.c) : -dot(i.a, i.b);
      if (v !== 0 && Math.abs(v) <= 6) return { ...i, which };
    }
  },
  scene: (i) => scene3([floor3(7), ...tcLabels(i), { k: 'text3', at: [0, 0, 3.3], text: `a × (b × c) = x·b + y·c`, role: 'given' }, { k: 'text3', at: [0, 0, 2.8], text: `${i.which} = ?`, role: 'accent' }], CV),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, start: 0, display: 'slider' }),
  truth: ({ a, b, c, which }) => (which === 'x' ? dot(a, c) : -dot(a, b)),
  reveal: ({ a, b, c, which }) => [note3([0, 0, 2.3], which === 'x' ? `x = a·c = ${dot(a, c)}` : `y = −a·b = ${-dot(a, b)}`), ar3(O3, cross(a, cross(b, c)), 'truth', 'a × (b × c)')],
  hints: ({ a, b, c, which }) => [
    [ring3(which === 'x' ? b : c, 0.3)],
    [note3([0, 0, 2.3], which === 'x' ? 'x pairs a with c' : 'y pairs a with b')],
    [note3([0, 0, 1.9], which === 'x' ? 'x = +(a·c)' : 'y = −(a·b)')],
    [note3([0, 0, 1.5], which === 'x' ? `a·c = ${n(a[0] * c[0])} ${sgnTxt(a[1] * c[1])} ${sgnTxt(a[2] * c[2])}` : `a·b = ${n(a[0] * b[0])} ${sgnTxt(a[1] * b[1])} ${sgnTxt(a[2] * b[2])}`)],
  ],
  misconceptions: [
    { test: (p, { a, b, c, which }) => which === 'x' ? p === dot(a, b) && dot(a, b) !== dot(a, c) : p === -dot(a, c) && dot(a, c) !== dot(a, b), hint: () => [note3([0, 0, 3.8], 'b’s weight uses c')] },
    { test: (p, { a, b, c, which }) => p === -(which === 'x' ? dot(a, c) : -dot(a, b)), hint: () => [note3([0, 0, 3.8], 'sign: + on b')] },
  ],
});

// ═════════════ vectors.line-3d ═════════════
type L3I = { q: V3; w: V3; lam: number };
const lineStep = defineProbe<L3I, V3>({
  id: 'vectors.line-3d/step-along', concept: 'vectors.line-3d', pattern: 'place-point', prompt: 'Place the point q + λω.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const q: V3 = [r.int(-1, 1), r.int(-1, 1), r.pick([1, 1.5])], w: V3 = [r.int(-1, 1), r.int(-1, 1), r.pick([0, 0, 0.5, -0.5])], lam = r.pick([2, -1, 1.5, -1.5, 3, -2]);
      const t = add(q, scale(w, lam));
      // λ = ±1.5 with ω_z = ±0.5 would put the tip on a quarter grid the 0.5-snap handle cannot reach
      if (w[2] !== 0 && Math.abs(lam) === 1.5) continue;
      if (norm(w) >= 1 && t.every((x) => Math.abs(x) <= 3) && t[2]! >= 0 && t[2]! <= 3) return { q, w, lam };
    }
  },
  scene: ({ q, w, lam }) => scene3([floor3(7), pt3(q, 'given', 'q', 0.08), ar3(q, P3(add(q, w)), 'accent', 'ω'), seg3(q, [q[0], q[1], 0], 'fixed', true), { k: 'text3', at: [0, 0, 3.3], text: `λ = ${n(lam)}`, role: 'accent' }], { distance: 9, target: [0, 0, 0.8] }),
  widget: ({ q }) => ({ k: 'point3', start: [q[0], q[1], q[2] + 1], snap: 0.5 }),
  truth: ({ q, w, lam }) => P3(add(q, scale(w, lam))),
  tolerance: 0.25,
  reveal: ({ q, w, lam }) => [ar3(q, P3(add(q, scale(w, lam))), 'truth', `${n(lam)}ω`)],
  hints: ({ q, w, lam }) => [
    [ring3(q, 0.3)],
    [nudge3(q, P3(add(q, scale(w, Math.sign(lam) * 0.6))), lam < 0 ? 'backwards' : 'forwards')],
    [{ k: 'axis3', point: q, dir: w, length: 9, role: 'hint' }],
    [ar3(q, P3(add(q, scale(w, Math.sign(lam)))), 'hint', 'one step', 2)],
  ],
  misconceptions: [
    { test: (p, { q, w, lam }) => lam < 0 && near(p, add(q, scale(w, -lam)), 0.25), hint: ({ q }) => [note3(P3(add(q, [0, 0, 0.6])), 'λ < 0: back')] },
    { test: (p, { w, lam }) => near(p, scale(w, lam), 0.25), hint: ({ q }) => [note3(P3(add(q, [0, 0, 0.6])), 'start from q')] },
  ],
});

type SlKind = 'same' | 'par' | 'cross' | 'skew';
type SlI = { q1: V3; w1: V3; q2: V3; w2: V3; kinds: SlKind[]; answer: number; kind: SlKind; X: V3; gap: V3 };
const SL_NAME: Record<SlKind, string> = { same: 'one line', par: 'parallel lines', cross: 'crossing lines', skew: 'skew lines' };
const lineKindPic = (kind: SlKind): Pic => (o, s) => {
  const L = (a: V2, b: V2) => seg(T(o, s, a), T(o, s, b), 'fixed', false, 2);
  const A = (a: V2, b: V2, role: Role) => arr(T(o, s, a), T(o, s, b), role, undefined, 3);
  const lab = txt(T(o, s, [0, -2.6]), SL_NAME[kind], 'given', 15);
  if (kind === 'same') return [L([-2.8, -1.2], [2.8, 1.2]), A([-2, -0.86], [-0.8, -0.34], 'given'), A([0.8, 0.34], [2, 0.86], 'accent'), lab];
  if (kind === 'par') return [L([-2.8, -0.4], [2.8, 2]), L([-2.8, -2], [2.8, 0.4]), A([-1.6, 0.11], [-0.4, 0.63], 'given'), A([0.4, -0.63], [1.6, -0.11], 'accent'), lab];
  if (kind === 'cross') return [L([-2.8, -1.2], [2.8, 1.2]), L([-2, 1.6], [2, -1.6]), A([-2, -0.86], [-0.8, -0.34], 'given'), A([0.9, -0.72], [1.9, -1.52], 'accent'), dot2(T(o, s, [0, 0]), 'given', undefined, 5), lab];
  // skew: line 2 passes under line 1 (broken where it goes behind), so they never touch
  return [L([-2.8, -1.2], [2.8, 1.2]), L([-2, 1.6], [-0.45, 0.36]), L([0.45, -0.36], [2, -1.6]),
    A([-2, -0.86], [-0.8, -0.34], 'given'), A([0.9, -0.72], [1.9, -1.52], 'accent'), lab];
};
/** Angle between two lines (0 … π/2), whatever way their direction arrows point. */
const lineAngle = (a: readonly number[], b: readonly number[]) => { const g = angleBetween(a, b); return Math.min(g, PI - g); };
/** A view as square as it can be to both directions and to the gap between the lines (none of them seen end-on). */
function slCam({ q1, w1, q2, w2 }: { q1: V3; w1: V3; q2: V3; w2: V3 }) {
  let nv = cross(w1, w2);
  if (norm(nv) < 1e-6) nv = cross(w1, sub(q2, q1));
  if (norm(nv) < 1e-6) nv = cross(w1, Math.abs(w1[2]) < 0.9 * norm(w1) ? [0, 0, 1] : [1, 0, 0]);
  const dirs = [normalize(w1), normalize(w2), normalize(nv)];
  let best = { yaw: -0.9, pitch: 0.45, s: -9 };
  for (let k = 0; k < 24; k++) for (const pitch of [0.3, 0.45, 0.6, 0.75]) {
    const yaw = -PI + (k * PI) / 12, c: V3 = [Math.cos(pitch) * Math.cos(yaw), Math.cos(pitch) * Math.sin(yaw), Math.sin(pitch)];
    const sc = -Math.max(...dirs.map((d) => Math.abs(dot(c, d))));
    if (sc > best.s + 1e-9) best = { yaw, pitch, s: sc };
  }
  const m = lerp3(q1, q2, 0.5);
  return { distance: 7.5, target: [m[0], m[1], Math.max(0.8, m[2])] as V3, yaw: best.yaw, pitch: best.pitch };
}
const lineSame = defineProbe<SlI, number>({
  id: 'vectors.line-3d/same-line', concept: 'vectors.line-3d', pattern: 'pick-picture', prompt: 'Do these two describe the same line?', difficulty: 3,
  generate: (r) => {
    const perpInts = (w: V3): V3[] => { const out: V3[] = []; for (let x = -1; x <= 1; x++) for (let y = -1; y <= 1; y++) for (let z = -1; z <= 1; z++) if (dot([x, y, z], w) === 0 && (x || y || z)) out.push([x, y, z]); return out; };
    const onGrid = (v: readonly number[]) => v.every((x) => Math.abs(x * 2 - Math.round(x * 2)) < 1e-9);
    const kind = r.pick(['same', 'par', 'cross', 'skew'] as const);  // picked once, so every kind is a quarter of the seeds
    for (;;) {
      const q1: V3 = [r.int(-2, 0), r.int(-1, 1), r.pick([0.5, 1, 1.5])], w1: V3 = [r.int(-1, 1), r.int(-1, 1), r.pick([0, 0.5])];
      if (norm(w1) < 1) continue;
      let q2: V3, w2: V3, X: V3 = O3, gap: V3 = O3;
      if (kind === 'same') { q2 = P3(add(q1, scale(w1, r.pick([1.5, 2, -1.5])))); w2 = P3(scale(w1, r.pick([1, -1, 1.5]))); }
      else if (kind === 'par') { q2 = P3(add(add(q1, scale(w1, r.pick([1.5, 2, -1.5]))), r.pick(perpInts(w1)))); w2 = P3(scale(w1, r.pick([1, -1, 1.5]))); }
      else {
        X = P3(add(q1, scale(w1, r.pick([1, 1.5])))); w2 = [r.int(-1, 1), r.int(-1, 1), r.pick([0, 0.5, 1])];
        if (norm(w2) < 1 || lineAngle(w1, w2) < 0.5) continue;
        if (kind === 'skew') {
          // lift line 2 off line 1 square to both directions, by a whole visible gap that stays on the half grid
          const c = cross(w1, w2), g = [c, scale(c, 2), scale(c, -1), scale(c, -2)].find((v) => onGrid(v) && norm(v) >= 0.9 && norm(v) <= 1.8);
          if (!g) continue;
          gap = P3(g);
        }
        q2 = P3(add(add(X, scale(w2, r.pick([-1.5, 1.5]))), gap));
      }
      if (norm(w2) < 1 || [q1, q2, add(q1, w1), add(q2, w2), X, add(X, gap)].some((p) => p.some((x) => Math.abs(x) > 3) || p[2]! < 0)) continue;
      if ((kind === 'cross' || kind === 'skew') && lineAngle(w1, w2) < 0.5) continue;
      if (dist(q1, q2) < 1.4) continue;
      const { options, answer } = shuffled<SlKind>(r, kind, (['same', 'par', 'cross', 'skew'] as const).filter((k) => k !== kind));
      return { q1, w1, q2, w2, kinds: options, answer, kind, X, gap };
    }
  },
  // coordinates beside the picture, and labels set off the points along each line so q and ω never pile up
  scene: (i) => {
    const { q1, w1, q2, w2 } = i, c = slCam(i), u1 = normalize(w1), u2 = normalize(w2);
    return scene3([floor3(7),
      pt3(q1, 'given', undefined, 0.08), ar3(q1, P3(add(q1, w1)), 'given'), pt3(q2, 'accent', undefined, 0.08), ar3(q2, P3(add(q2, w2)), 'accent'),
      { k: 'text3', at: P3(add(add(q1, scale(u1, -0.35)), [0, 0, -0.25])), text: 'q₁', role: 'given' }, { k: 'text3', at: P3(add(add(q1, w1), scale(u1, 0.3))), text: 'ω₁', role: 'given' },
      { k: 'text3', at: P3(add(add(q2, scale(u2, -0.35)), [0, 0, -0.25])), text: 'q₂', role: 'accent' }, { k: 'text3', at: P3(add(add(q2, w2), scale(u2, 0.3))), text: 'ω₂', role: 'accent' },
      { k: 'text3', at: [c.target[0], c.target[1], 3.0], text: `q₁ ${fmtV(q1)}  ω₁ ${fmtV(w1)}`, role: 'given' },
      { k: 'text3', at: [c.target[0], c.target[1], 2.6], text: `q₂ ${fmtV(q2)}  ω₂ ${fmtV(w2)}`, role: 'accent' },
      seg3(q1, [q1[0], q1[1], 0], 'fixed', true), seg3(q2, [q2[0], q2[1], 0], 'fixed', true)], c);
  },
  widget: ({ kinds }) => ({ k: 'choice', options: kinds.map((k) => miniScene(lineKindPic(k))) }),
  truth: ({ answer }) => answer,
  // both whole lines, and why: where they meet, or the gap that keeps them apart
  reveal: ({ q1, w1, q2, w2, kind, X, gap }) => [{ k: 'axis3', point: q1, dir: w1, length: 10, role: 'truth' }, { k: 'axis3', point: q2, dir: w2, length: 10, role: 'truth' },
    ...(kind === 'cross' ? [pt3(X, 'truth', 'they meet', 0.1)] : kind === 'skew' ? [seg3(X, P3(add(X, gap)), 'truth'), pt3(X, 'truth', undefined, 0.06), pt3(P3(add(X, gap)), 'truth', 'never meet', 0.06)] : kind === 'same' ? [pt3(q2, 'truth', 'q₂ on line 1', 0.1)] : [pt3(q2, 'truth', 'q₂ off line 1', 0.1)])],
  hints: ({ q1, w1, q2, w2 }) => [
    [ring3(q1, 0.3), ring3(q2, 0.3)],
    [nudge3(q1, lerp3(q1, q2, 0.8), 'q₂ − q₁')],
    [{ k: 'axis3', point: q1, dir: w1, length: 10, role: 'hint' }, { k: 'axis3', point: q2, dir: w2, length: 10, role: 'hint' }],
    [note3(P3(add(q2, [0, 0, 0.5])), 'is q₂ on line 1?'), note3(P3(add(q1, [0, 0, -0.5])), 'ω₂ ∥ ω₁? meet?')],
  ],
  misconceptions: [
    { test: (p, i) => i.kind === 'same' && i.kinds[p] === 'par', hint: (i) => [note3(P3(add(i.q2, [0, 0, 0.9])), 'q₂ is on line 1')] },
    { test: (p, i) => i.kind === 'par' && i.kinds[p] === 'same', hint: (i) => [note3(P3(add(i.q2, [0, 0, 0.9])), 'q₂ is off it')] },
    { test: (p, i) => (i.kind === 'cross' || i.kind === 'skew') && (i.kinds[p] === 'same' || i.kinds[p] === 'par'), hint: (i) => [note3(P3(add(i.q2, [0, 0, 0.9])), 'ω₂ is not ∥ ω₁')] },
    { test: (p, i) => i.kind === 'skew' && i.kinds[p] === 'cross', hint: (i) => [note3(P3(add(i.q2, [0, 0, 0.9])), 'they never meet')] },
    { test: (p, i) => i.kind === 'cross' && i.kinds[p] === 'skew', hint: (i) => [note3(P3(add(i.q2, [0, 0, 0.9])), 'they meet somewhere')] },
  ],
});

type NbI = { q: V3; w: V3; f: V3; start: V3 };
const lineDist = (p: readonly number[], q: readonly number[], w: readonly number[]) => { const d = sub(p, q), u = normalize(w); return norm(sub(d, scale(u, dot(d, u)))); };
const nbJudge = (p: readonly number[], { q, w }: { q: V3; w: V3 }) => lineDist(p, q, w) <= 0.2 && dist(p, q) >= 0.4;
const lineNewBase = defineProbe<NbI, V3>({
  id: 'vectors.line-3d/new-base', concept: 'vectors.line-3d', pattern: 'place-point', prompt: 'Move q′ to another point of this line.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const w: V3 = [r.int(-1, 1), r.int(-1, 1), r.pick([1, 0.5, -1])], f: V3 = [r.int(-2, 2), r.int(-2, 2), 0], mu = r.pick([1, 1.5, 2, 2.5]);
      const q = P3(add(f, scale(w, mu)));
      if (q[2] <= 0.4 || q[2] > 3 || q.some((x) => Math.abs(x) > 3)) continue;
      const start = P3(add(q, scale(normalize(cross(w, [0.3, 0.2, 1])), 1.2)));
      if (lineDist(start, q, w) < 0.8 || lineDist(add(f, [1.2, -1.2, 1.2]), q, w) < 0.5 || norm(cross(w, [0.3, 0.2, 1])) < 0.3) continue;
      return { q, w, f, start };
    }
  },
  scene: ({ q, w }) => scene3([floor3(7), ...lineEls(q, w, 'given'), seg3(q, [q[0], q[1], 0], 'fixed', true)], { distance: 9, target: [0, 0, 0.8] }),
  widget: ({ start }) => ({ k: 'point3', start, snap: 0.5 }),
  truth: ({ f }) => f,
  judge: (p, i) => ({ ok: nbJudge(p, i), err: lineDist(p, i.q, i.w) + (dist(p, i.q) < 0.4 ? 1 : 0) }),
  reveal: ({ q, w, f }) => [pt3(f, 'truth', 'q′', 0.1), pt3(P3(add(q, w)), 'truth', 'or q′', 0.07), { k: 'axis3', point: q, dir: w, length: 10, role: 'truth' }],
  hints: ({ q, w }) => [
    [ring3(q, 0.3)],
    [nudge3(q, P3(add(q, scale(w, 0.6))), 'along ω')],
    [{ k: 'axis3', point: q, dir: w, length: 10, role: 'hint' }],
    [note3(P3(add(q, [0, 0, 0.6])), 'q + λω, any λ')],
  ],
  misconceptions: [{ test: (p, { q }) => near(p, q, 0.4), hint: ({ q }) => [note3(P3(add(q, [0, 0, 1.0])), 'a new point')] }],
});

// ═════════════ vectors.skew-lines ═════════════
type SkI = { X: V2; z1: number; z2: number; t1: number; t2: number; s1: number; s2: number };
const skP = (X: V2, t: number, s: number, z: number): V3 => [X[0] + s * Math.cos(t * DEG), X[1] + s * Math.sin(t * DEG), z];
const skewConnector = defineProbe<SkI, V3>({
  id: 'vectors.skew-lines/connector-end', concept: 'vectors.skew-lines', pattern: 'place-point', prompt: 'Place the shortest link’s end on line 2.', difficulty: 3,
  generate: (r) => {
    const t1 = r.pick([0, 45, 90, 135]); let t2: number; do t2 = r.pick([0, 45, 90, 135]); while (t2 === t1);
    return { X: [r.int(-1, 1), r.int(-1, 1)], z1: 0.5, z2: r.pick([1.5, 2, 2.5]), t1, t2, s1: r.sign() * r.pick([1.5, 2]), s2: r.sign() * r.pick([1.5, 2]) };
  },
  scene: ({ X, z1, z2, t1, t2, s1, s2 }) => scene3([floor3(7),
    { k: 'segment3', a: skP(X, t1, s1 - 4, z1), b: skP(X, t1, s1 + 3, z1), role: 'given', width: 3, label: 'line 1' },
    { k: 'segment3', a: skP(X, t2, s2 - 4, z2), b: skP(X, t2, s2 + 3, z2), role: 'accent', width: 3, label: 'line 2' }], { distance: 9, target: [X[0], X[1], 1.1], pitch: 0.4 }),
  widget: ({ X, z2, t2, s2 }) => ({ k: 'point3', start: skP(X, t2, s2, z2), snap: 0.5 }),
  truth: ({ X, z2 }) => [X[0], X[1], z2],
  tolerance: 0.25,
  reveal: ({ X, z1, z2 }) => [seg3([X[0], X[1], z1], [X[0], X[1], z2], 'truth'), pt3([X[0], X[1], z2], 'truth', 'shortest link', 0.09)],
  hints: ({ X, z1, z2, t1, t2, s1 }) => [
    [note3([X[0], X[1], z2 + 1.0], 'look from above')],
    [nudge3(skP(X, t1, s1, z1), skP(X, t1, s1, z1 + 0.8), '⟂ to both')],
    [path3([skP(X, t1, -3, 0), skP(X, t1, 3, 0)]), path3([skP(X, t2, -3, 0), skP(X, t2, 3, 0)])],
    [ring3([X[0], X[1], 0], 0.25), note3([X[0], X[1], -0.4], 'cross from above')],
  ],
  misconceptions: [{ test: (p, { X, z1 }) => near(p, [X[0], X[1], z1], 0.25), hint: ({ X, z2 }) => [note3([X[0], X[1], z2 + 1.4], 'end on line 2')] }],
});

type SdI = { q1: V3; d1: V3; q2: V3; d2: V3 };
const skewDist = ({ q1, d1, q2, d2 }: SdI) => Math.abs(dot(sub(q2, q1), normalize(cross(d1, d2))));
const skewGap = defineProbe<SdI, number>({
  id: 'vectors.skew-lines/gap', concept: 'vectors.skew-lines', pattern: 'set-value', prompt: 'How far apart are the two lines?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const d1 = r.pick(DIRS3), d2 = r.pick(DIRS3), q1: V3 = [r.int(-2, 0), r.int(-1, 1), r.int(0, 1)], q2: V3 = [r.int(0, 2), r.int(-1, 1), r.int(1, 3)];
      if (norm(cross(d1, d2)) < 0.5) continue;
      const i = { q1, d1, q2, d2 }, d = skewDist(i);
      if (d >= 0.5 && d <= 4 && Math.abs(d - dist(q1, q2)) > 0.3) return i;
    }
  },
  scene: ({ q1, d1, q2, d2 }) => scene3([floor3(7), seg3(P3(add(q1, scale(normalize(d1), -4))), P3(add(q1, scale(normalize(d1), 4))), 'given'), seg3(P3(add(q2, scale(normalize(d2), -4))), P3(add(q2, scale(normalize(d2), 4))), 'accent'),
    pt3(q1, 'given', `q₁ ${fmtV(q1)}`, 0.07), pt3(q2, 'accent', `q₂ ${fmtV(q2)}`, 0.07), ar3(q1, P3(add(q1, d1)), 'given', `ω₁ ${fmtV(d1)}`, 2), ar3(q2, P3(add(q2, d2)), 'accent', `ω₂ ${fmtV(d2)}`, 2)], { distance: 10, target: [0, 0, 1] }),
  widget: () => ({ k: 'value', min: 0, max: 5, step: 0.1, start: 0, display: 'slider' }),
  truth: (i) => snapTo(skewDist(i), 0.1),
  tolerance: 0.1,
  reveal: (i) => {
    const nn = normalize(cross(i.d1, i.d2)), s = dot(sub(i.q2, i.q1), nn);
    return [ar3(i.q1, P3(add(i.q1, scale(nn, s))), 'truth', `gap ≈ ${n(Math.abs(s), 1)}`)];
  },
  hints: (i) => {
    const d = skewDist(i), f = Math.floor(d), nn = normalize(cross(i.d1, i.d2));
    return [
      [ring3(i.q1, 0.3), ring3(i.q2, 0.3)],
      [note3([0, 0, 3.6], '⟂ to both lines')],
      [note3([0, 0, 3.2], `${f} to ${f + 1}`)],
      [ar3(i.q1, P3(add(i.q1, nn)), 'hint', 'ω₁ × ω₂ dir', 2), seg3(i.q1, i.q2, 'hint', true), note3(lerp3(i.q1, i.q2, 0.5), 'shadow on it')],
    ];
  },
  misconceptions: [{ test: (x, { q1, q2 }) => Math.abs(x - dist(q1, q2)) < 0.06, hint: () => [note3([0, 0, 4.0], 'not q₁ to q₂')] }],
});

type LiftI = { h0: number; al: number };
const skewLift = defineProbe<LiftI, number[]>({
  id: 'vectors.skew-lines/lift-sketch', concept: 'vectors.skew-lines', pattern: 'sketch-curve', prompt: 'Lift line 2. Sketch the gap.', difficulty: 4,
  generate: (r) => ({ h0: r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), al: r.pick([0, 30, 45]) }),
  scene: ({ h0, al }) => {
    const C: V2 = [-6.6, 2.2], k = 0.55, u = dir(al);
    return scene2([-9.6, -0.9, 3.8, 5.3],
      dot2(C, 'given', 'line 1', 7), seg(P2(add(add(C, [0, h0 * k]), scale(u, -2))), P2(add(add(C, [0, h0 * k]), scale(u, 2))), 'accent', false, 3),
      txt(P2(add(add(C, [0, h0 * k]), scale(u, 2.3))), 'line 2', 'accent', 13), arr([C[0] + 1.6, C[1] - 1.3], [C[0] + 1.6, C[1] - 0.3], 'given', undefined, 2), txt([C[0] + 2.2, C[1] - 0.8], 'lift', 'given', 13),
      txt([C[0], -0.3], 'end-on view', 'fixed', 13),
      ...plotAxes(-3, 3, 0, 4.8, [[-3, '−3'], [-2, ''], [-1, '−1'], [0, '0'], [1, '1'], [2, ''], [3, '3']], [[1, '1'], [2, '2'], [3, '3'], [4, '4']]),
      txt([-2.4, 5.05], 'gap', 'given', 14), txt([3.5, 0.35], 'lift', 'given', 14));
  },
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: 31, yMin: 0, yMax: 4.6 }),
  truth: ({ h0, al }) => samplesOf(-3, 3, 31, (s) => Math.abs((h0 + s) * Math.cos(al * DEG))),
  reveal: ({ h0, al }) => [{ k: 'curve', f: (s) => Math.abs((h0 + s) * Math.cos(al * DEG)), from: -3, to: 3, role: 'truth', width: 3 }],
  hints: ({ h0, al }) => {
    const C: V2 = [-6.6, 2.2], k = 0.55, u = dir(al), base = add(C, [0, h0 * k]), foot = add(base, scale(u, dot(sub(C, base), u)));
    return [
      [ring(C, 0.4)],
      [seg(C, P2(foot), 'hint', false, 2.5), note([C[0] - 1.6, C[1] + 0.7], 'gap = ⟂ distance', 13)],
      [mark([-h0, 0], 'they meet')],
      [mark([-3, Math.abs((h0 - 3) * Math.cos(al * DEG))]), mark([3, Math.abs((h0 + 3) * Math.cos(al * DEG))])],
    ];
  },
  misconceptions: [{ test: (p, { h0, al }) => rmsTo(p, samplesOf(-3, 3, 31, (s) => (h0 + s) * Math.cos(al * DEG))) < 0.6, hint: ({ h0 }) => [note([-h0, 4.4], 'a gap is never < 0', 13)] }],
});

const probesC = [basisPlace, basisRead, onShadow, onPick, framesPick, framesZ, cfRead, cfPlace, plClosest, plGap, tcPlace, tcWhere, tcWeights, lineStep, lineSame, lineNewBase, skewConnector, skewGap, skewLift];

// ═════════════ vectors.length-of-sum ═════════════
type LsI = { A: number; B: number; D: number; phi: number };
const lsPts = ({ A, B, D, phi }: LsI): [V2, V2, V2] => {
  const th = Math.acos(D / (A * B)) / DEG, a = P2(scale(dir(phi), A)), s = P2(add(a, scale(dir(phi + th), B)));
  const cx = (Math.min(0, a[0], s[0]) + Math.max(0, a[0], s[0])) / 2, cy = (Math.min(0, a[1], s[1]) + Math.max(0, a[1], s[1])) / 2;
  const o: V2 = [-cx + 1.2, -cy];
  return [o, P2(add(o, a)), P2(add(o, s))];
};
const lsFromDot = defineProbe<LsI, number>({
  id: 'vectors.length-of-sum/from-dot', concept: 'vectors.length-of-sum', pattern: 'set-value', prompt: 'How long is a + b?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const A = r.pick([2, 3, 4]), B = r.pick([2, 3, 4]), D = r.int(-(A * B - 1), A * B - 1), S2 = A * A + B * B + 2 * D;
      if (D === 0 || S2 < 1 || Math.sqrt(S2) > 7.9) continue;
      return { A, B, D, phi: r.pick([-20, -10, 0, 10, 20]) };
    }
  },
  scene: (i) => {
    const [o, a, s] = lsPts(i);
    return scene2([-7.5, -4.5, 7.5, 4.5], arr(o, a, 'given', 'a'), arr(a, s, 'given', 'b'), seg(o, s, 'fixed', true, 2), txt(P2(scale(add(o, s), 0.5)), '?', 'accent', 22),
      txt([-5.8, 3.6], `‖a‖ = ${i.A}`, 'given', 18), txt([-5.8, 2.8], `‖b‖ = ${i.B}`, 'given', 18), txt([-5.8, 2.0], `a·b = ${n(i.D)}`, 'accent', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ A, B, D }) => snapTo(Math.sqrt(A * A + B * B + 2 * D), 0.1),
  tolerance: 0.1,
  reveal: (i) => { const [o, , s] = lsPts(i); return [truthArrow(o, s, `‖a + b‖ ≈ ${n(Math.sqrt(i.A ** 2 + i.B ** 2 + 2 * i.D), 1)}`)]; },
  hints: (i) => {
    const [o, , s] = lsPts(i), S = Math.sqrt(i.A ** 2 + i.B ** 2 + 2 * i.D), f = Math.floor(S);
    return [
      [ring(P2(scale(add(o, s), 0.5)), 0.6)],
      [note([-5.8, 1.1], i.D > 0 ? 'a·b > 0 → longer' : 'a·b < 0 → shorter', 15)],
      [note([-5.8, -3.0], `${f} < ‖a + b‖ < ${f + 1}`, 15)],
      [note([-5.8, -3.7], `${i.A}² + 2·${n(i.D)} + ${i.B}²`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { A, B }) => Math.abs(p - (A + B)) < 0.06, hint: () => [note([4.5, -3.7], 'only if parallel', 15)] },
    { test: (p, { A, B }) => Math.abs(p - snapTo(Math.sqrt(A * A + B * B), 0.1)) < 0.06, hint: () => [note([4.5, -3.7], 'add 2a·b too', 15)] },
    { test: (p, { A, B, D }) => A * A + B * B + D > 0 && Math.abs(p - snapTo(Math.sqrt(A * A + B * B + D), 0.1)) < 0.06, hint: () => [note([4.5, -3.7], 'twice a·b', 15)] },
  ],
});

const YQ = 0.2;
const lsSketch = defineProbe<{ A: number; B: number }, number[]>({
  id: 'vectors.length-of-sum/sketch-turn', concept: 'vectors.length-of-sum', pattern: 'sketch-curve', prompt: 'Turn b round. Sketch ‖a + b‖².', difficulty: 3,
  generate: (r) => { const [A, B] = r.pick([[1, 2], [2, 1], [2, 2], [1, 3], [3, 1]] as const); return { A, B }; },
  scene: ({ A, B }) => scene2([-6, -1.1, 8.8, 4.2],
    ...dirDiagram([-4.9, 2.4], A, B, 55, `‖a‖ = ${A}`, `‖b‖ = ${B}`, 'a', 'b'),
    ...plotAxes(0, 8, 0, 3.5, degTicks(8, 45), Array.from({ length: 16 }, (_, k): [number, string] => [(k + 1) * YQ, (k + 1) % 4 === 0 ? String(k + 1) : ''])),
    txt([0.9, 3.75], '‖a + b‖²', 'given', 15), txt([8.45, 0.35], 'θ', 'given', 15)),
  widget: () => ({ k: 'sketch', from: 0, to: 8, samples: 33, yMin: 0, yMax: 3.4 }),
  truth: ({ A, B }) => samplesOf(0, 8, 33, (x) => YQ * (A * A + B * B + 2 * A * B * Math.cos(x * 45 * DEG))),
  reveal: ({ A, B }) => [{ k: 'curve', f: (x) => YQ * (A * A + B * B + 2 * A * B * Math.cos(x * 45 * DEG)), from: 0, to: 8, role: 'truth', width: 3 }],
  hints: ({ A, B }) => [
    [ring([-4.6, 2.65], 0.7)],
    [mark([4, YQ * (A - B) ** 2]), note([4, YQ * (A - B) ** 2 + 0.5], 'opposite: smallest', 13)],
    [seg([0, YQ * (A + B) ** 2], [8, YQ * (A + B) ** 2], 'hint', true, 1.5), seg([0, YQ * (A - B) ** 2], [8, YQ * (A - B) ** 2], 'hint', true, 1.5), note([8.4, YQ * (A + B) ** 2], String((A + B) ** 2), 13)],
    [mark([0, YQ * (A + B) ** 2]), mark([2, YQ * (A * A + B * B)]), mark([6, YQ * (A * A + B * B)]), mark([8, YQ * (A + B) ** 2])],
  ],
  misconceptions: [{ test: (p, { A, B }) => rmsTo(p, samplesOf(0, 8, 33, (x) => YQ * (A * A + B * B - 2 * A * B * Math.cos(x * 45 * DEG)))) < 0.41, hint: () => [note([4, 3.8], 'aligned: biggest', 13)] }],
});

type PolI = { S: number; D: number; phi: number; psi: number };
const polPts = ({ S, D, phi, psi }: PolI) => {
  const d1 = scale(dir(phi), S), d2 = scale(dir(phi + psi), D), a = scale(add(d1, d2), 0.5), b = scale(sub(d1, d2), 0.5), o = scale(d1, -0.5);
  return { o: P2(o), A: P2(add(o, a)), B: P2(add(o, b)), C: P2(add(add(o, a), b)) };
};
const lsPolar = defineProbe<PolI, number>({
  id: 'vectors.length-of-sum/two-rulers', concept: 'vectors.length-of-sum', pattern: 'set-value', prompt: 'From the two diagonals, find a·b.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const S = r.int(2, 7), D = r.int(2, 7);
      if (S === D || (S - D) % 2 !== 0 || Math.abs(S * S - D * D) / 4 > 10) continue;
      return { S, D, phi: r.pick([-15, 0, 15, 165, 180]), psi: r.pick([55, 70, 90, 110, 125]) };
    }
  },
  scene: (i) => {
    const { o, A, B, C } = polPts(i);
    return scene2([-7.5, -4.5, 7.5, 4.5], arr(o, A, 'given', 'a'), arr(o, B, 'given', 'b'), seg(A, C, 'fixed', true, 1.5), seg(B, C, 'fixed', true, 1.5),
      seg(o, C, 'accent', false, 3), seg(B, A, 'y', false, 3),
      txt([-5.6, 3.6], `‖a + b‖ = ${i.S}`, 'accent', 18), txt([-5.6, 2.8], `‖a − b‖ = ${i.D}`, 'y', 18));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: ({ S, D }) => (S * S - D * D) / 4,
  reveal: ({ S, D }) => [truthText([-5.6, 1.9], `a·b = ${n((S * S - D * D) / 4)}`, 18)],
  hints: ({ S, D }) => {
    const t = (S * S - D * D) / 4, lo = t - 1 - (Math.abs(t) % 2);
    return [
      [ring([0, 0], 0.6)],
      [note([-5.6, 1.9], S > D ? 'sum longer: a·b > 0' : 'sum shorter: a·b < 0', 15)],
      [note([-5.6, -3.0], `${n(lo)} to ${n(lo + 3)}`, 15)],
      [note([-5.6, -3.7], `${S}² = ${S * S}, ${D}² = ${D * D}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { S, D }) => p === (S * S - D * D) / 2, hint: () => [note([4.6, -3.7], 'divide by 4', 15)] },
    { test: (p, { S, D }) => p === S - D, hint: () => [note([4.6, -3.7], 'square them first', 15)] },
  ],
});

// ═════════════ vectors.convex-combination ═════════════
type CcI = { A: V2; B: V2; C: V2; w: [number, number, number] };
function genTri(r: Rng): CcI {
  for (;;) {
    const A: V2 = [r.int(-5, -2), r.int(-3, -1)], B: V2 = [r.int(2, 5), r.int(-3, -1)], C: V2 = [r.int(-2, 2), r.int(2, 3)];
    if (Math.abs(cross2(sub(B, A), sub(C, A))) < 16) continue;
    const w1 = r.int(1, 8), w2 = r.int(1, 9 - w1);
    return { A, B, C, w: [w1 / 10, w2 / 10, (10 - w1 - w2) / 10] };
  }
}
const ccPoint = ({ A, B, C, w }: CcI): V2 => P2(add(add(scale(A, w[0]), scale(B, w[1])), scale(C, w[2])));
/** The mix of A and B alone (weights w_A, w_B renormalised): the first of the two steps. */
const abMix = ({ A, B, w }: CcI): V2 => P2(scale(add(scale(A, w[0]), scale(B, w[1])), 1 / (w[0] + w[1])));
/** The line of points whose weight on corner k is l: parallel to the opposite side, l of the way to the corner. */
const ccLevel = ({ A, B, C }: CcI, k: number, l: number, role: Role): El2 => {
  const P = [A, B, C], V = P[k]!, X = P[(k + 1) % 3]!, Y = P[(k + 2) % 3]!;
  return seg(P2(add(scale(X, 1 - l), scale(V, l))), P2(add(scale(Y, 1 - l), scale(V, l))), role, true, 1.5);
};
const triEls = ({ A, B, C }: CcI, labels: string[]): El2[] => [poly([A, B, C], 'fixed', true, true, 1.5), dot2(A, 'given', labels[0], 7), dot2(B, 'given', labels[1], 7), dot2(C, 'given', labels[2], 7)];
const ccPlace = defineProbe<CcI, V2>({
  id: 'vectors.convex-combination/place-mix', concept: 'vectors.convex-combination', pattern: 'place-point', prompt: 'Place the weighted mix of A, B, C.', difficulty: 3,
  generate: genTri,
  scene: (i) => G(VIEW, ...triEls(i, [`A ${n(i.w[0])}`, `B ${n(i.w[1])}`, `C ${n(i.w[2])}`])),
  widget: () => ({ k: 'point', start: [0, -4] }),
  truth: ccPoint,
  tolerance: 0.25,
  // two mixes: A with B first (M), then M with C, C taking its weight of the way
  reveal: (i) => {
    const M = abMix(i), P = ccPoint(i);
    return [seg(i.A, i.B, 'truth', false, 2.5), dot2(M, 'truth', 'A–B mix', 6), seg(M, i.C, 'truth', true, 2), truthText(P2(add(scale(add(M, P), 0.5), scale(perp2(normalize(sub(i.C, M))), 0.6))), `${n(i.w[2])} of the way`, 13), truthPoint(P, 'mix')];
  },
  hints: (i) => {
    const P = [i.A, i.B, i.C], k = i.w.indexOf(Math.max(...i.w)), g = P2(scale(add(add(i.A, i.B), i.C), 1 / 3));
    const M = abMix(i);
    return [
      [ring(P[k]!)],
      [nudge(g, P2(add(g, scale(sub(P[k]!, g), 0.45))), 'pulled here')],
      [seg(i.A, i.B, 'hint', false, 2.5), mark(M, 'A–B mix')],
      [seg(M, i.C, 'hint', true, 2), note([M[0] + 1.6, M[1] + 0.9], `${n(i.w[2])} of the way`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, scale(add(add(i.A, i.B), i.C), 1 / 3), 0.3) && dist(ccPoint(i), scale(add(add(i.A, i.B), i.C), 1 / 3)) > 0.6, hint: () => [note([0, 4.0], 'weights differ', 15)] },
    { test: (p, i) => i.w[0] !== i.w[2] && near(p, add(add(scale(i.A, i.w[2]), scale(i.B, i.w[1])), scale(i.C, i.w[0])), 0.25), hint: () => [note([0, 4.0], 'match each weight', 15)] },
  ],
});

type CcwI = CcI & { k: 0 | 1 | 2 };
const ccWeight = defineProbe<CcwI, number>({
  id: 'vectors.convex-combination/find-weight', concept: 'vectors.convex-combination', pattern: 'set-value', prompt: 'What weight does the ringed corner get?', difficulty: 3,
  generate: (r) => ({ ...genTri(r), k: r.pick([0, 1, 2] as const) }),
  scene: (i) => G(VIEW, ...triEls(i, ['A', 'B', 'C']), { k: 'circle', c: [i.A, i.B, i.C][i.k]!, r: 0.4, role: 'accent' }, dot2(ccPoint(i), 'accent', 'P', 7)),
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.1, start: 0, display: 'slider' }),
  truth: (i) => i.w[i.k],
  // P's level line: parallel to the side facing the ringed corner, counted in tenths from that side (0) to the corner (1)
  reveal: (i) => {
    const P = [i.A, i.B, i.C], V = P[i.k]!, X = P[(i.k + 1) % 3]!, w = i.w[i.k], g = P2(scale(add(add(i.A, i.B), i.C), 1 / 3));
    const hit = P2(add(scale(X, 1 - w), scale(V, w))), out = P2(scale(normalize(sub(hit, g)), 0.5));
    return [ccLevel(i, i.k, w, 'truth'), ...Array.from({ length: 9 }, (_, j) => dot2(P2(add(scale(X, 1 - (j + 1) / 10), scale(V, (j + 1) / 10))), 'truth', undefined, 3)),
      truthText(P2(add(hit, out)), `${n(w * 10)} tenths`, 13), truthText([0, 4.0], `${'ABC'[i.k]}: ${n(w)}`, 18)];
  },
  hints: (i) => {
    const P = [i.A, i.B, i.C], V = P[i.k]!, X = P[(i.k + 1) % 3]!, w = i.w[i.k];
    const level = (l: number): El2 => ccLevel(i, i.k, l, 'hint');
    const lo = Math.max(0, Math.round((w - 0.2) * 10) / 10), hi = Math.min(1, Math.round((w + 0.1) * 10) / 10);
    return [
      [ring(V)],
      [note([V[0], V[1] + 0.7], 'closer → bigger', 14)],
      [level(lo), level(hi), note(P2(add(scale(X, 1 - lo), scale(V, lo))), n(lo), 12), note(P2(add(scale(X, 1 - hi), scale(V, hi))), n(hi), 12)],
      [level(w), ...Array.from({ length: 9 }, (_, j) => mark(P2(add(scale(X, 1 - (j + 1) / 10), scale(V, (j + 1) / 10)))))],
    ];
  },
  misconceptions: [{ test: (p, i) => i.w.some((x, j) => j !== i.k && x !== i.w[i.k] && Math.abs(p - x) < 0.05), hint: () => [note([0, 4.0], 'ringed corner only', 15)] }],
});

type CpI = { a: number; b: number };
const ccPath = defineProbe<CpI, number[]>({
  id: 'vectors.convex-combination/slide-sketch', concept: 'vectors.convex-combination', pattern: 'sketch-curve', prompt: 'Slide weight 0 → 1. Sketch P’s height.', difficulty: 1,
  generate: (r) => { for (;;) { const a = r.int(-5, 5) / 2, b = r.int(-5, 5) / 2; if (Math.abs(a - b) >= 3.5) return { a, b }; } },
  scene: ({ a, b }) => scene2([-6.2, -3.4, 7, 3.4],
    seg([-5.4, -3], [-5.4, 3], 'fixed', false, 1.2), seg([-4.6, a], [-2.2, b], 'fixed', true, 1.5), dot2([-4.6, a], 'given', 'A', 7), dot2([-2.2, b], 'given', 'B', 7),
    dot2([-4.6 + 0.3 * 2.4, a + 0.3 * (b - a)], 'accent', 'P', 6),
    ...plotAxes(0, 6, -3, 3, [[0, '0 (A)'], [3, '0.5'], [6, '1 (B)']], [[-3, '−3'], [-2, '−2'], [-1, '−1'], [1, '1'], [2, '2'], [3, '3']]),
    // P's own weight (0.3) marked on the weight axis, so the scene says which way the weight runs
    seg([1.8, -0.2], [1.8, 0.2], 'accent', false, 2.5), txt([1.8, -0.38], 'P', 'accent', 13),
    seg([-5.4, 0], [-1.2, 0], 'fixed', true, 1), txt([1.6, 3.2], 'height of P', 'given', 14), txt([4.6, -0.85], 'weight on B', 'given', 13)),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 25, yMin: -3, yMax: 3 }),
  truth: ({ a, b }) => samplesOf(0, 6, 25, (x) => a + (b - a) * (x / 6)),
  reveal: ({ a, b }) => [{ k: 'curve', f: (x) => a + (b - a) * (x / 6), from: 0, to: 6, role: 'truth', width: 3 }],
  hints: ({ a, b }) => [
    [ring([-4.6 + 0.72, a + 0.3 * (b - a)], 0.4)],
    [nudge([0.4, (a + b) / 2], [1.6, (a + b) / 2 + Math.sign(b - a) * 0.8], b > a ? 'rises' : 'falls')],
    [mark([0, a], 'at A'), mark([6, b], 'at B')],
    [mark([3, (a + b) / 2], 'halfway')],
  ],
  misconceptions: [{ test: (p, { a, b }) => rmsTo(p, samplesOf(0, 6, 25, (x) => b + (a - b) * (x / 6))) < 0.72, hint: () => [note([3, -3.2], 'weight 0: at A', 13)] }],
});

// ═════════════ vectors.convex-hull ═════════════
function hullOf(pts: readonly V2[]): V2[] {
  const p = [...pts].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const half = (ps: V2[]) => { const h: V2[] = []; for (const q of ps) { while (h.length >= 2 && cross2(sub(h[h.length - 1]!, h[h.length - 2]!), sub(q, h[h.length - 2]!)) <= 0) h.pop(); h.push(q); } return h; };
  const lo = half(p), up = half([...p].reverse());
  return [...lo.slice(0, -1), ...up.slice(0, -1)];
}
const areaOf = (ps: readonly V2[]) => Math.abs(ps.reduce((s, p, i) => s + cross2(p, ps[(i + 1) % ps.length]!), 0)) / 2;
const noThree = (ps: readonly V2[]) => ps.every((a, i) => ps.every((b, j) => j <= i || ps.every((c, k) => k <= j || cross2(sub(b, a), sub(c, a)) !== 0)));
function genPins(r: Rng, k: number, xr = 4, yr = 2): V2[] {
  for (;;) {
    const ps: V2[] = [];
    while (ps.length < k) { const p: V2 = [r.int(-xr, xr), r.int(-yr, yr)]; if (!ps.some((q) => q[0] === p[0] && q[1] === p[1])) ps.push(p); }
    const h = hullOf(ps);
    if (noThree(ps) && h.length >= 4 && h.length <= k - 2) return ps;
  }
}
const lowerChain = (pts: readonly V2[]): V2[] => { const h = hullOf(pts), i0 = h.indexOf(h.reduce((m, p) => (p[0] < m[0] ? p : m))), i1 = h.indexOf(h.reduce((m, p) => (p[0] > m[0] ? p : m))); const out: V2[] = []; for (let i = i0; ; i = (i + 1) % h.length) { out.push(h[i]!); if (i === i1) break; } return out; };
type HbI = { pins: V2[]; kinds: string[]; answer: number; skip: number; dent: number };
const bandOf = (kind: string, i: HbI): V2[] => {
  const h = hullOf(i.pins);
  if (kind === 'skip') return h.filter((_, j) => j !== i.skip);
  if (kind === 'dent') { const inside = i.pins.filter((p) => !h.includes(p)); return [...h.slice(0, i.dent + 1), inside[0]!, ...h.slice(i.dent + 1)].map((p) => p); }
  if (kind === 'loose') { const g = scale(h.reduce<number[]>((s, p) => add(s, p), [0, 0]), 1 / h.length); return h.map((p) => P2(add(g, scale(sub(p, g), 1.3)))); }
  return h;
};
const HV: View = [-5.2, -3, 5.2, 3];
const hullBand = defineProbe<HbI, number>({
  id: 'vectors.convex-hull/rubber-band', concept: 'vectors.convex-hull', pattern: 'pick-picture', prompt: 'Which shape does the rubber band snap to?', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const pins = genPins(r, 7), h = hullOf(pins), inside = pins.filter((p) => !h.includes(p));
      const skip = r.int(0, h.length - 1), rest = h.filter((_, j) => j !== skip);
      if (hullOf(rest).length !== rest.length) continue;
      let best = 0, bd = Infinity;
      h.forEach((p, j) => { const q = h[(j + 1) % h.length]!, m = scale(add(p, q), 0.5), d = dist(m, inside[0]!); if (d < bd) { bd = d; best = j; } });
      const { options, answer } = shuffled(r, 'hull', ['skip', 'dent', 'loose']);
      return { pins, kinds: options, answer, skip, dent: best };
    }
  },
  scene: ({ pins }) => G(HV, { k: 'dots', pts: pins, role: 'given', size: 8 }),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => scene2(HV, poly(bandOf(k, i), 'accent', true, true, 2.5), { k: 'dots', pts: i.pins, role: 'given', size: 6 })) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [poly(hullOf(i.pins), 'truth', false, true, 3)],
  hints: ({ pins }) => {
    const h = hullOf(pins), xs = h.map((p) => p[0]), ys = h.map((p) => p[1]);
    const L = h[xs.indexOf(Math.min(...xs))]!, R = h[xs.indexOf(Math.max(...xs))]!, Tp = h[ys.indexOf(Math.max(...ys))]!, Bt = h[ys.indexOf(Math.min(...ys))]!;
    return [
      [ring(L), ring(R)],
      [note([0, 2.7], 'band snaps tight', 15)],
      [ring(Tp), ring(Bt)],
      [poly(lowerChain(pins), 'hint', false, false, 2.5)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'skip', hint: () => [note([-3, -2.7], 'a pin is outside', 15)] },
    { test: (p, i) => i.kinds[p] === 'dent', hint: () => [note([0, -2.7], 'no dents inward', 15)] },
    { test: (p, i) => i.kinds[p] === 'loose', hint: () => [note([3, -2.7], 'it touches pins', 15)] },
  ],
});

// corner-count: the hull size is drawn first (3 to 7, equally likely), then a pin count that makes it common
// enough to sample (6 to 9 pins, 1 to 3 inside), so neither "5" nor "all of them" can be learnt by heart.
const HCV: View = [-5.2, -4.1, 5.2, 4.1];
const CORNER_K: Record<number, [number, number]> = { 3: [6, 6], 4: [6, 7], 5: [6, 8], 6: [7, 9], 7: [8, 9] };
function genCornerPins(r: Rng): V2[] {
  const h = r.int(3, 7), [k0, k1] = CORNER_K[h]!, k = r.int(k0, k1);
  for (;;) {
    const ps: V2[] = [];
    while (ps.length < k) { const p: V2 = [r.int(-4, 4), r.int(-3, 3)]; if (!ps.some((q) => q[0] === p[0] && q[1] === p[1])) ps.push(p); }
    if (hullOf(ps).length === h && noThree(ps)) return ps;
  }
}
const hullCount = defineProbe<{ pins: V2[] }, number>({
  id: 'vectors.convex-hull/corner-count', concept: 'vectors.convex-hull', pattern: 'count', prompt: 'How many pins does the band touch?', difficulty: 1,
  generate: (r) => ({ pins: genCornerPins(r) }),
  scene: ({ pins }) => G(HCV, { k: 'dots', pts: pins, role: 'given', size: 8 }),
  widget: () => ({ k: 'count', max: 9, start: 0 }),
  truth: ({ pins }) => hullOf(pins).length,
  reveal: ({ pins }) => [poly(hullOf(pins), 'truth', false, true, 3), ...hullOf(pins).map((p) => truthPoint(p))],
  hints: ({ pins }) => {
    const h = hullOf(pins), lc = lowerChain(pins), L = lc[0]!;
    return [
      [ring(L), note([L[0], L[1] + 0.7], 'start here', 13)],
      [nudge(L, P2(add(L, scale(normalize(sub(lc[1]!, L)), 1))), 'wrap around')],
      [note([0, 3.65], `${h.length - 1} to ${h.length + 1}`, 15)],
      [poly(lc, 'hint', false, false, 2.5)],
    ];
  },
  misconceptions: [{ test: (p, { pins }) => p === pins.length, hint: () => [note([0, -3.65], 'only outer pins', 15)] }],
});

type HgI = { pins: V2[]; E: V2 };
/** The region the band gains: E, then the old hull's corners it now hides, from a round to b (a, b: E's neighbours on the new hull). */
function gainedPoly(pins: readonly V2[], E: V2): V2[] {
  const h0 = hullOf(pins), h1 = hullOf([...pins, E]), j = h1.indexOf(E), a = h1[(j + h1.length - 1) % h1.length]!, b = h1[(j + 1) % h1.length]!;
  const out: V2[] = [];
  for (let i = h0.indexOf(a), g = 0; g <= h0.length; i = (i + 1) % h0.length, g++) { out.push(h0[i]!); if (h0[i] === b) break; }
  return [...out, E];
}
const hullGain = defineProbe<HgI, number>({
  id: 'vectors.convex-hull/area-gained', concept: 'vectors.convex-hull', pattern: 'set-value', prompt: 'How much area does the band gain?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const pins = genPins(r, 6, 3, 2), E: V2 = [r.int(-5, 5), r.int(-3, 3)];
      const h0 = hullOf(pins), h1 = hullOf([...pins, E]);
      if (!h1.includes(E) || !noThree([...pins, E])) continue;
      const g = areaOf(h1) - areaOf(h0);
      if (g >= 1.5 && g <= 10) return { pins, E };
    }
  },
  scene: ({ pins, E }) => G(VIEW, poly(hullOf(pins), 'fixed', true, true, 2), { k: 'dots', pts: pins, role: 'given', size: 7 }, dot2(E, 'accent', 'new pin', 8)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ pins, E }) => areaOf(hullOf([...pins, E])) - areaOf(hullOf(pins)),
  reveal: ({ pins, E }) => [poly(gainedPoly(pins, E), 'truth', true, true, 1.5), poly(hullOf([...pins, E]), 'truth', false, true, 3), truthText([0, 4.0], `gain ${n(areaOf(hullOf([...pins, E])) - areaOf(hullOf(pins)))}`, 18)],
  hints: ({ pins, E }) => {
    const h1 = hullOf([...pins, E]), j = h1.indexOf(E), a = h1[(j + h1.length - 1) % h1.length]!, b = h1[(j + 1) % h1.length]!;
    const g = areaOf(h1) - areaOf(hullOf(pins)), lo = Math.max(0, Math.floor(g) - 1);
    return [
      [ring(E)],
      [nudge(E, P2(add(E, scale(sub(a, E), 0.4))), 'band moves'), nudge(E, P2(add(E, scale(sub(b, E), 0.4))))],
      [note([0, 4.0], `${lo} to ${lo + 2}`, 15)],
      [seg(E, a, 'hint', false, 2.5), seg(E, b, 'hint', false, 2.5), note([0, -4.0], 'count squares', 14)],
    ];
  },
  misconceptions: [{ test: (p, { pins, E }) => Math.abs(p - areaOf(hullOf([...pins, E]))) < 0.3, hint: () => [note([3.5, -4.0], 'only the gain', 15)] }],
});

// ═════════════ vectors.cone ═════════════
const coneRegionPic = (kind: string, u: V2, v: V2): Pic => (o, s) => {
  if (kind !== 'double') return regionPic(kind, u, v)(o, s);
  const base = regionPic('wedge', u, v)(o, s);
  return [...base.slice(0, 2), poly(wedgeIn(u, v, 2.9, -1).map((p) => T(o, s, p)), 'accent', true, true, 1), ...base.slice(2)];
};
type ConeI = { u: V2; v: V2; kinds: string[]; answer: number };
const coneWedge = defineProbe<ConeI, number>({
  id: 'vectors.cone/reach-wedge', concept: 'vectors.cone', pattern: 'pick-picture', prompt: 'Where can a·u + b·v reach?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [u, v] = twoArrows(r, 2, 40);
      if (angleBetween(u, v) > 140 * DEG) continue;
      const { options, answer } = shuffled(r, 'wedge', ['plane', 'para', 'double']);
      return { u, v, kinds: options, answer };
    }
  },
  scene: ({ u, v }) => G([-5, -3.6, 5, 3.6], arr([0, 0], u, 'given', 'u'), arr([0, 0], v, 'given', 'v'), txt([-3, 3.1], 'a, b ≥ 0', 'accent', 20)),
  widget: ({ u, v, kinds }) => ({ k: 'choice', options: kinds.map((k) => miniScene(coneRegionPic(k, u, v))) }),
  truth: ({ answer }) => answer,
  reveal: ({ u, v }) => [poly(wedgeIn(u, v, 12), 'truth', true, true, 1)],
  hints: ({ u, v }) => {
    const pts: V2[] = [];
    for (const a of [0, 0.5, 1, 1.5, 2]) for (const b of [0, 0.5, 1, 1.5, 2]) { const p = P2(add(scale(u, a), scale(v, b))); if ((a || b) && inView(p, [-5, -3.6, 5, 3.6], 0.2)) pts.push(p); }
    return [
      [ring(u), ring(v)],
      [note([3, 3.1], 'stretch and add', 15)],
      [{ k: 'dots', pts, role: 'hint', size: 5 }],
      [seg([0, 0], P2(scale(normalize(u), 8)), 'hint', true, 2), seg([0, 0], P2(scale(normalize(v), 8)), 'hint', true, 2)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'para', hint: () => [note([3, -3.1], 'weights can grow', 15)] },
    { test: (p, i) => i.kinds[p] === 'plane' || i.kinds[p] === 'double', hint: () => [note([3, -3.1], 'no negative weights', 15)] },
  ],
});

type NcI = { kinds: string[]; dirs: number[]; answer: number };
const setPic = (kind: string, d: number): Pic => (o, s) => {
  const R = 2.9, base: El2[] = [...miniAxes(o, s), windowEdge(o, s), dot2(o, 'given', 'O', 5)];
  const F = (pts: V2[]) => poly(pts.map((p) => T(o, s, p)), 'accent', true, true, 1.5);
  if (kind === 'wedge') return [...base, F(wedgeIn(dir(d - 30), dir(d + 30), R))];
  if (kind === 'ray') return [...base, seg(o, T(o, s, scale(dir(d), R)), 'accent', false, 5)];
  if (kind === 'half') return [...base, F(clipHalf(rect(-R, -R, R, R), dir(d), [0, 0]))];
  if (kind === 'disk') return [...base, { k: 'circle', c: T(o, s, scale(dir(d), 1.7)), r: 0.8 * s, role: 'accent', fill: true }];
  if (kind === 'shifted') { const a = P2(scale(dir(d), 1.2)); return [...base, F(sectorPts(a, 1.6, (d - 30) * DEG, 60 * DEG))]; }
  return [...base, seg(o, T(o, s, scale(dir(d), 1.4)), 'accent', false, 5), dot2(T(o, s, scale(dir(d), 1.4)), 'accent', undefined, 4)];
};
const testPts = (kind: string, d: number): [V2, V2] => {
  const m = kind === 'half' ? P2(scale(dir(d), 1.1)) : kind === 'disk' ? P2(scale(dir(d), 1.7)) : kind === 'shifted' ? P2(add(scale(dir(d), 1.2), scale(dir(d), 0.9))) : kind === 'segment' ? P2(scale(dir(d), 1.2)) : P2(scale(dir(d), 1.2));
  const k = kind === 'disk' || kind === 'shifted' ? 0.4 : 2.2;
  return [m, P2(scale(m, k))];
};
const coneNot = defineProbe<NcI, number>({
  id: 'vectors.cone/not-a-cone', concept: 'vectors.cone', pattern: 'pick-picture', prompt: 'Which set is NOT a cone?', difficulty: 2,
  generate: (r) => {
    const { options, answer } = shuffled(r, r.pick(['disk', 'shifted', 'segment']), ['wedge', 'ray', 'half']);
    return { kinds: options, dirs: options.map(() => r.int(0, 11) * 30), answer };
  },
  scene: ({ kinds, dirs }) => panelScene(kinds.map((k, j) => setPic(k, dirs[j]!))),
  widget: ({ kinds, dirs }) => ({ k: 'choice', options: kinds.map((k, j) => miniScene(setPic(k, dirs[j]!))) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [poly(rect(PANEL_O[answer]![0] - 3.15, -3.15, PANEL_O[answer]![0] + 3.15, 3.15), 'truth', false, true, 4)],
  hints: ({ kinds, dirs }) => [
    PANEL_O.map((o) => ring(o, 0.4)),
    [note(PANEL_NOTE, 'stretch any member', 15)],
    [note([7, 3.75], 'rays from O only', 15)],
    kinds.flatMap((k, j) => { const [m, m2] = testPts(k, dirs[j]!); return [mark(T(PANEL_O[j]!, 0.95, m)), arr(T(PANEL_O[j]!, 0.95, m), T(PANEL_O[j]!, 0.95, m2), 'hint', undefined, 2)]; }),
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'half', hint: () => [note([-7, -3.75], 'half-planes are cones', 15)] },
    { test: (p, i) => i.kinds[p] === 'ray', hint: () => [note(PANEL_MISC, 'a ray is one', 15)] },
    { test: (p, i) => i.kinds[p] === 'wedge', hint: () => [note([7, -3.75], 'wedges are cones', 15)] },
  ],
});

type RcI = { u: V3; v: V3 };
const rimPt = (h: number, ph: number): V3 => [h * Math.cos(ph * DEG), h * Math.sin(ph * DEG), h];
const coneEls = (): El3[] => [
  ...[1, 2, 3].map((z) => path3(Array.from({ length: 41 }, (_, i) => rimPt(z, i * 9)), 'fixed', true)),
  ...Array.from({ length: 8 }, (_, i) => seg3(O3, rimPt(3, i * 45), 'fixed')),
];
/** u and v on one ray of the cone: their sum stays on the cone's surface instead of going inside. */
const sameRay = ({ u, v }: RcI) => norm(cross(u, v)) < 1e-9;
const coneSum = defineProbe<RcI, V3>({
  id: 'vectors.cone/sum-in-cone', concept: 'vectors.cone', pattern: 'place-point', prompt: 'Place the tip of u + v.', difficulty: 2,
  generate: (r) => {
    const p1 = r.int(0, 11) * 30;
    if (r() < 0.2) { const [h1, h2] = r.pick([[1, 1.5], [1.5, 1], [0.5, 1.5], [1.5, 0.5]] as const); return { u: rimPt(h1, p1), v: rimPt(h2, p1) }; }
    const p2 = p1 + r.pick([60, 90, 120, 150]) * r.sign();
    return { u: rimPt(r.pick([1, 1.5]), p1), v: rimPt(r.pick([1, 1.5]), p2) };
  },
  // camera turned from the u–v bisector so u, v and u + v fan out on screen (a fixed camera can stack them)
  scene: ({ u, v }) => scene3([floor3(7), ...coneEls(), ar3(O3, u, 'given', 'u'), ar3(O3, v, 'accent', 'v')],
    { distance: 10, target: [0, 0, 1.3], pitch: 0.4, yaw: angOf(add(normalize(P2(u)), normalize(P2(v)))) - PI / 2 - 0.5 }),
  widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.1 }),
  truth: ({ u, v }) => P3(add(u, v)),
  tolerance: 0.3,
  reveal: (i) => [seg3(i.v, P3(add(i.u, i.v)), 'truth', true), ar3(i.u, P3(add(i.u, i.v)), 'truth', undefined, 2), ar3(O3, P3(add(i.u, i.v)), 'truth', sameRay(i) ? 'on the cone' : 'inside the cone')],
  hints: ({ u, v }) => [
    [ring3(u, 0.3)],
    [nudge3(u, lerp3(u, add(u, v), 0.45), 'then v')],
    [zone3(P3(add(u, v)))],
    [ar3(u, P3(add(u, scale(v, 0.5))), 'hint', 'half of v', 2)],
  ],
  misconceptions: [{ test: (p, { u, v }) => near(p, sub(u, v), 0.3) || near(p, sub(v, u), 0.3), hint: ({ u }) => [note3(P3(add(u, [0, 0, 0.6])), 'add, not subtract')] }],
});

// ═════════════ vectors.positive-span ═════════════
const inOpenWedge = (p: readonly number[], a: number, b: number, m = 5 * DEG) => { const s = wrap(b - a), d = wrap(angOf(p) - a); return Math.sign(d) === Math.sign(s) && Math.abs(d) > m && Math.abs(d) < Math.abs(s) - m; };
type PsI = { u: V2; v: V2 };
const psOk = (p: readonly number[], { u, v }: PsI) => norm(p) >= 0.5 && inOpenWedge(p, angOf(u) + PI, angOf(v) + PI);
const psTruth = ({ u, v }: PsI): V2 => P2(scale(normalize(scale(add(normalize(u), normalize(v)), -1)), 2.5));
/** Where 'any w here' goes: past the wedge's rim (radius 3.4) on its middle ray, kept inside the view. */
const psLabel = (u: V2, v: V2): V2 => { const m = normalize(scale(add(normalize(u), normalize(v)), -1)), p = scale(m, 3.75); return [Math.max(-3.6, Math.min(3.6, p[0]!)), Math.max(-3.3, Math.min(3.3, p[1]!))]; };
const psThird = defineProbe<PsI, V2>({
  id: 'vectors.positive-span/third-arrow', concept: 'vectors.positive-span', pattern: 'place-vector', prompt: 'Draw w: positive mixes reach everywhere.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [u, v] = twoArrows(r, 3, 50);
      if (angleBetween(u, v) > 110 * DEG) continue;
      const i = { u, v }, t = psTruth(i);
      if (!psOk(add(t, [1.5, -1.5]), i) && !psOk(scale(normalize(u), 2), i) && inView(add(t, [1.5, -1.5]), OV, 0)) return i;
    }
  },
  scene: ({ u, v }) => G(OV, arr([0, 0], u, 'given', 'u'), arr([0, 0], v, 'given', 'v')),
  widget: ({ u }) => ({ k: 'vector', from: [0, 0], start: P2(scale(normalize(u), 2)), snap: 0.5 }),
  truth: psTruth,
  judge: (p, i) => ({ ok: psOk(p, i), err: psOk(p, i) ? 0 : 1 }),
  reveal: ({ u, v }) => [poly(sectorPts([0, 0], 3.4, angOf(u) + PI, wrap(angOf(v) - angOf(u))), 'truth', true, true, 1), truthText(psLabel(u, v), 'any w here', 14)],
  hints: ({ u, v }) => [
    [ring([0, 0], 0.5)],
    [note([0, 3.2], 'cover far side', 15)],
    [seg([0, 0], P2(scale(normalize(u), -5)), 'hint', true, 2), seg([0, 0], P2(scale(normalize(v), -5)), 'hint', true, 2), note(P2(scale(normalize(u), -3.2)), '−u', 13), note(P2(scale(normalize(v), -3.2)), '−v', 13)],
    [poly(sectorPts([0, 0], 2.6, angOf(u) + PI, wrap(angOf(v) - angOf(u))), 'hint', true, true, 1)],
  ],
  misconceptions: [{ test: (p, { u, v }) => inOpenWedge(p, angOf(u), angOf(v), 0), hint: () => [note([0, -3.2], 'already covered there', 15)] }],
});

type PrI = { angs: number[]; spans: boolean; kinds: string[]; answer: number };
const biggestGap = (angs: readonly number[]): [number, number] => {
  const a = [...angs].map((x) => ((x % 360) + 360) % 360).sort((x, y) => x - y);
  let best = 0, at = 0;
  a.forEach((x, i) => { const g = i === a.length - 1 ? a[0]! + 360 - x : a[i + 1]! - x; if (g > best) { best = g; at = x; } });
  return [at, best];
};
const genAngles = (r: Rng, k: number, spans: boolean, half = false): number[] => {
  for (;;) {
    const base = r.int(0, 23) * 15;
    // `half`: two opposite arrows (the rest on one side), so the biggest gap is exactly 180°: a closed half-plane, still stuck
    if (half) { const angs = [base, base + 180, ...Array.from({ length: k - 2 }, () => base + r.int(1, 11) * 15)]; if (new Set(angs).size === k) return angs; continue; }
    const angs = spans ? Array.from({ length: k }, () => r.int(0, 23) * 15) : Array.from({ length: k }, () => base + r.int(0, r.pick([6, 8, 10])) * 15);
    if (new Set(angs.map((x) => ((x % 360) + 360) % 360)).size < k) continue;
    const [, g] = biggestGap(angs);
    if (spans ? g <= 160 : g >= 200) return angs;  // (exact 180° gaps come only through `half`)
  }
};
const arrowsPic = (angs: readonly number[], extra: El2[] = [], L = 2.3): Pic => (o, s) => [...miniAxes(o, s), ...extra.map((e) => e), ...angs.map((a) => arr(o, T(o, s, scale(dir(a), L)), 'given', undefined, 2.5))];
const regionFor = (kind: string, angs: readonly number[]): Pic => (o, s) => {
  const R = 2.9, [at, g] = biggestGap(angs), F = (pts: V2[]) => poly(pts.map((p) => T(o, s, p)), 'accent', true, true, 1);
  let reg: El2[] = [];
  if (kind === 'plane') reg = [F(rect(-R, -R, R, R))];
  // wedges (always under 180°) are the square cut by two half-planes, so like the plane and half-plane they run to the frame
  const wedge = (a0: number, a1: number) => clipHalf(clipHalf(rect(-R, -R, R, R), perp2(dir(a0)), [0, 0]), scale(perp2(dir(a1)), -1), [0, 0]);
  if (kind === 'wedge') reg = [F(wedge(at + g, at + 360))];
  if (kind === 'adj') { const a = [...angs].map((x) => ((x % 360) + 360) % 360).sort((x, y) => x - y); reg = [F(wedge(a[0]!, a[1]!))]; }
  if (kind === 'half') { const mid = at + g + (360 - g) / 2; reg = [F(clipHalf(rect(-R, -R, R, R), dir(mid), [0, 0]))]; }
  if (kind === 'rays') reg = angs.map((a) => seg(o, T(o, s, scale(dir(a), R)), 'accent', false, 5));
  return arrowsPic(angs, reg)(o, s);
};
const psRegion = defineProbe<PrI, number>({
  id: 'vectors.positive-span/reach-region', concept: 'vectors.positive-span', pattern: 'pick-picture', prompt: 'Which region do positive mixes reach?', difficulty: 2,
  generate: (r) => {
    const spans = r() < 0.5, angs = genAngles(r, 4, spans);
    const { options, answer } = spans ? shuffled(r, 'plane', ['adj', 'half', 'rays']) : shuffled(r, 'wedge', ['plane', 'half', 'rays']);
    return { angs, spans, kinds: options, answer };
  },
  scene: ({ angs }) => G([-5, -3.6, 5, 3.6], ...angs.map((a) => arr([0, 0], P2(scale(dir(a), 2.8)), 'given'))),
  widget: ({ angs, kinds }) => ({ k: 'choice', options: kinds.map((k) => miniScene(regionFor(k, angs))) }),
  truth: ({ answer }) => answer,
  reveal: ({ angs, spans }) => { const [at, g] = biggestGap(angs); return [spans ? poly(rect(-4.8, -3.4, 4.8, 3.4), 'truth', true, true, 1) : poly(sectorPts([0, 0], 6, (at + g) * DEG, (360 - g) * DEG), 'truth', true, true, 1)]; },
  hints: ({ angs }) => {
    const [at, g] = biggestGap(angs), pts: V2[] = [];
    angs.forEach((a, i) => angs.forEach((b, j) => { if (j > i) for (const [x, y] of [[1, 1], [2, 1], [1, 2]] as const) { const p = P2(add(scale(dir(a), 1.4 * x), scale(dir(b), 1.4 * y))); if (inView(p, [-5, -3.6, 5, 3.6], 0.2) && norm(p) > 0.3) pts.push(p); } }));
    return [
      angs.map((a) => ring(P2(scale(dir(a), 2.8)), 0.35)),
      [note([-3, 3.1], 'only + weights', 15)],
      [poly(sectorPts([0, 0], 2, at * DEG, g * DEG), 'hint', true, true, 1), note(P2(scale(dir(at + g / 2), 2.5)), 'biggest gap', 13)],
      [{ k: 'dots', pts, role: 'hint', size: 4 }],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'plane' && !i.spans, hint: () => [note([-3, -3.1], 'a gap ≥ 180°', 15)] },
    { test: (p, i) => i.kinds[p] === 'rays' || i.kinds[p] === 'adj', hint: () => [note([-3, -3.1], 'mixes fill between', 15)] },
  ],
});

type PwI = { sets: number[][]; answer: number };
const psWhich = defineProbe<PwI, number>({
  id: 'vectors.positive-span/which-set', concept: 'vectors.positive-span', pattern: 'pick-picture', prompt: 'Which set reaches every direction?', difficulty: 2,
  // stuck sets: a narrow fan, often one with a gap of exactly 180°, and sometimes just two opposite arrows
  // (they balance, yet reach only a line)
  generate: (r) => {
    const kinds = r.shuffle([r.pick(['fan', 'half']), r.pick(['half', 'pair', 'fan']), 'fan']);
    const sets = kinds.map((k) => (k === 'fan' ? genAngles(r, 3, false) : k === 'half' ? genAngles(r, 3, false, true) : genAngles(r, 2, false, true))), answer = r.int(0, 3);
    sets.splice(answer, 0, genAngles(r, 3, true));
    return { sets, answer };
  },
  scene: ({ sets }) => panelScene(sets.map((a) => arrowsPic(a))),
  widget: ({ sets }) => ({ k: 'choice', options: sets.map((a) => miniScene(arrowsPic(a))) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [poly(rect(PANEL_O[answer]![0] - 3.15, -3.15, PANEL_O[answer]![0] + 3.15, 3.15), 'truth', false, true, 4)],
  hints: ({ sets }) => [
    PANEL_O.map((o) => ring(o, 0.4)),
    [note(PANEL_NOTE, 'positive weights only', 15)],
    sets.map((a, k) => { const [at, g] = biggestGap(a); return poly(sectorPts([0, 0], 2, at * DEG, g * DEG).map((p) => T(PANEL_O[k]!, 0.95, p)), 'hint', true, true, 1); }),
    [note([7, 3.75], 'gap ≥ 180°: stuck', 15)],
  ],
  misconceptions: [
    { test: (p, i) => p !== i.answer && i.sets[p]!.length === 2, hint: () => [note(PANEL_MISC, 'balances, but one line', 15)] },
    { test: (p, i) => p !== i.answer && i.sets[p]!.length > 2, hint: () => [note(PANEL_MISC, 'all in a half-plane', 15)] },
  ],
});

// ═════════════ vectors.positive-dependence ═════════════
type BwI = { u: V2; v: V2; be: number; ga: number };
const bwW = ({ u, v, be, ga }: BwI): V2 => P2(scale(add(u, scale(v, be)), -1 / ga));
const pdWeight = defineProbe<BwI, number>({
  id: 'vectors.positive-dependence/balance-weight', concept: 'vectors.positive-dependence', pattern: 'set-value', prompt: 'Which weight on w balances to zero?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [u, v] = twoArrows(r, 3, 35), be = r.pick([0.5, 1, 1.5, 2]), ga = r.pick([0.5, 1, 1.5, 2, 2.5, 3]), i = { u, v, be, ga }, w = bwW(i);
      if (norm(w) < 0.8 || norm(w) > 4 || !inView(add(u, scale(v, be)), VIEW, 0.4) || !inView(w, VIEW, 0.4) || angleBetween(w, u) < 0.35 || angleBetween(w, v) < 0.35) continue;
      return i;
    }
  },
  scene: (i) => G(VIEW, arr([0, 0], i.u, 'given', 'u'), arr([0, 0], i.v, 'given', 'v'), arr([0, 0], bwW(i), 'accent', 'w'), txt([-3.2, 3.9], `1·u + ${n(i.be)}·v + ?·w = 0`, 'given', 20)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ ga }) => ga,
  // the walk u, then βv, then γw straight home; γw is named at the middle of its leg, outside the triangle
  reveal: (i) => { const s = P2(add(i.u, scale(i.v, i.be))); return [arr([0, 0], i.u, 'truth', undefined, 2), arr(i.u, s, 'truth', undefined, 2), arr(s, [0, 0], 'truth', undefined, 3), truthText(awayFrom(P2(scale(s, 0.5)), s, i.u), `${n(i.ga)}w`, 17)]; },
  hints: (i) => {
    const s = P2(add(i.u, scale(i.v, i.be)));
    return [
      [ring(bwW(i))],
      [note([-3.2, 3.1], 'walk back home', 15)],
      [arr([0, 0], i.u, 'hint', 'u', 2), arr(i.u, s, 'hint', `${n(i.be)}v`, 2)],
      [arr(s, [0, 0], 'hint', 'back', 2)],
    ];
  },
  misconceptions: [{ test: (p, { ga }) => ga !== 1 && Math.abs(p - 1 / ga) < 0.26, hint: () => [note([3.2, -3.9], 'how many w’s?', 15)] }],
});

type TwI = { sets: number[][]; answer: number };
const ropesPic = (angs: readonly number[]): Pic => (o, s) => [{ k: 'circle', c: o, r: 0.35 * s, role: 'given' }, ...angs.map((a) => arr(T(o, s, scale(dir(a), 0.35)), T(o, s, scale(dir(a), 2.5)), 'given', undefined, 2.5))];
const pdWhich = defineProbe<TwI, number>({
  id: 'vectors.positive-dependence/never-balances', concept: 'vectors.positive-dependence', pattern: 'pick-picture', prompt: 'Which tug of war can never balance?', difficulty: 2,
  generate: (r) => {
    // one balancing card is sometimes two opposite ropes: it balances although it reaches only a line
    const pairAt = r() < 0.5 ? r.int(0, 2) : -1, sets = [0, 1, 2].map((k) => (k === pairAt ? genAngles(r, 2, false, true) : genAngles(r, 3, true))), answer = r.int(0, 3);
    sets.splice(answer, 0, genAngles(r, 3, false));
    return { sets, answer };
  },
  scene: ({ sets }) => panelScene(sets.map((a) => ropesPic(a))),
  widget: ({ sets }) => ({ k: 'choice', options: sets.map((a) => miniScene(ropesPic(a))) }),
  truth: ({ answer }) => answer,
  reveal: ({ answer }) => [poly(rect(PANEL_O[answer]![0] - 3.15, -3.15, PANEL_O[answer]![0] + 3.15, 3.15), 'truth', false, true, 4)],
  hints: ({ sets }) => [
    PANEL_O.map((o) => ring(o, 0.5)),
    [note(PANEL_NOTE, 'pulls must cancel', 15)],
    sets.map((a, k) => { const [at, g] = biggestGap(a); return poly(sectorPts([0, 0], 2, at * DEG, g * DEG).map((p) => T(PANEL_O[k]!, 0.95, p)), 'hint', true, true, 1); }),
    [note([7, 3.75], 'one side only?', 15)],
  ],
  misconceptions: [
    { test: (p, i) => p !== i.answer && i.sets[p]!.length === 2, hint: () => [note(PANEL_MISC, 'opposite pulls cancel', 15)] },
    { test: (p, i) => p !== i.answer && i.sets[p]!.length > 2, hint: () => [note(PANEL_MISC, 'that one cancels', 15)] },
  ],
});

const pdThird = defineProbe<{ u: V2; v: V2 }, V2>({
  id: 'vectors.positive-dependence/third-rope', concept: 'vectors.positive-dependence', pattern: 'place-vector', prompt: 'Draw the arrow that balances u and v.', difficulty: 1,
  generate: (r) => { for (;;) { const [u, v] = twoArrows(r, 3, 30); const t = add(u, v); if (norm(t) >= 1.2 && inView(t, VIEW, 0.5) && !near(u, scale(t, -1), 0.6)) return { u, v }; } },
  scene: ({ u, v }) => G(VIEW, { k: 'circle', c: [0, 0], r: 0.25, role: 'given' }, arr([0, 0], u, 'given', 'u'), arr([0, 0], v, 'given', 'v')),
  widget: ({ u }) => ({ k: 'vector', from: [0, 0], start: u, snap: 0.5 }),
  truth: ({ u, v }) => P2(scale(add(u, v), -1)),
  reveal: ({ u, v }) => [truthArrow([0, 0], P2(scale(add(u, v), -1)), '−(u + v)')],
  hints: ({ u, v }) => [
    [ring(u), ring(v)],
    [arr([0, 0], P2(add(u, v)), 'hint', 'u + v', 2)],
    [zone(P2(scale(add(u, v), -1)))],
    [nudge([0, 0], P2(scale(normalize(add(u, v)), -1.3)), 'opposite')],
  ],
  misconceptions: [{ test: (p, { u, v }) => near(p, add(u, v), 0.1), hint: () => [note([0, -4.0], 'cancel, not add', 15)] }],
});

// ═════════════ vectors.hyperplane ═════════════
type HpI = { c: V2; v: V2 };
const genHp = (r: Rng): HpI => { for (;;) { const c: V2 = [r.int(-2, 2), r.int(-1, 1)], v: V2 = [r.int(-2, 2), r.int(-2, 2)]; if (norm(v) >= 1.4 && inView(add(c, v), VIEW, 0.5)) return { c, v }; } };
const lineOk = (p: number, t: number) => Math.min(angleDiff(p, t), angleDiff(p, t + PI));
const hpLine = defineProbe<HpI, number>({
  id: 'vectors.hyperplane/draw-line', concept: 'vectors.hyperplane', pattern: 'set-angle', prompt: 'Turn the line v·(x−c) = 0.', difficulty: 1,
  generate: genHp,
  scene: ({ c, v }) => G(VIEW, dot2(c, 'given', 'c', 7), arr(c, P2(add(c, v)), 'accent', 'v')),
  widget: ({ c, v }) => ({ k: 'angle', center: c, start: angOf(v), radius: 3.2 }),
  // the whole line the learner is turning, both ways through c (the handle alone draws a ray)
  live: ({ c }, th) => [lineThrough(c, [Math.cos(th), Math.sin(th)], 'accent', 12, true)],
  truth: ({ v }) => angOf(v) + PI / 2,
  judge: (p, { v }) => { const e = lineOk(p, angOf(v) + PI / 2); return { ok: e <= 8 * DEG, err: e }; },
  reveal: ({ c, v }) => [lineThrough(c, perp2(v), 'truth', 12, false)],
  hints: ({ c, v }) => {
    const t = angOf(v) + PI / 2;
    return [
      [ring(c)],
      [note([0, 4.0], 'x − c ⟂ v', 16)],
      [poly(sectorPts(c, 3.2, t - 12 * DEG, 22 * DEG), 'hint', true), poly(sectorPts(c, 3.2, t + PI - 10 * DEG, 22 * DEG), 'hint', true)],
      [poly([P2(add(c, scale(normalize(v), 0.5))), P2(add(add(c, scale(normalize(v), 0.5)), scale(perp2(normalize(v)), 0.5))), P2(add(c, scale(perp2(normalize(v)), 0.5)))], 'hint', false, false, 2)],
    ];
  },
  misconceptions: [{ test: (p, { v }) => lineOk(p, angOf(v)) < 12 * DEG, hint: () => [note([0, -4.0], '⟂ to v, not along', 15)] }],
});

// In space the same rule v·(x − c) = 0 is a plane: every arrow x − c in it is square to v.
type Hp3I = { c: V3; v: V3; kinds: string[]; answer: number };
const hp3Normal = (kind: string, v: V3): V3 => {
  const side = normalize(cross(v, Math.abs(v[2]) < 0.9 * norm(v) ? [0, 0, 1] : [1, 0, 0]));
  // 'perp': square to v (right); 'holds': contains v; 'tilt': turned 45° off square
  return kind === 'perp' ? v : kind === 'holds' ? P3(side) : P3(add(normalize(v), side));
};
const HP3_CAM = { distance: 7.5, target: [0, 0, 1.0] as V3, yaw: -0.75, pitch: 0.5 };
const hp3Card = (kind: string, c: V3, v: V3): Scene3 => scene3([floor3(4), { k: 'plane3', point: c, normal: hp3Normal(kind, v), size: 3, role: 'accent', opacity: 0.35 },
  pt3(c, 'given', 'c', 0.08), ar3(c, P3(add(c, v)), 'given', 'v')], { ...HP3_CAM, target: c, distance: 6 });
const hpPlane3 = defineProbe<Hp3I, number>({
  id: 'vectors.hyperplane/plane-in-space', concept: 'vectors.hyperplane', pattern: 'pick-picture', prompt: 'Which plane is v·(x−c) = 0?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const c: V3 = [r.int(-1, 1), r.int(-1, 1), r.pick([1, 1.5])], v: V3 = [r.int(-1, 1), r.int(-1, 1), r.pick([1, -1, 0.5, 0])];
      if (norm(v) < 1 || Math.abs(normalize(v)[2]!) > 0.85) continue;
      const { options, answer } = shuffled(r, 'perp', ['holds', 'tilt']);
      return { c, v, kinds: options, answer };
    }
  },
  scene: ({ c, v }) => scene3([floor3(6), pt3(c, 'given', 'c', 0.09), ar3(c, P3(add(c, v)), 'accent', `v ${fmtV(v)}`), seg3(c, [c[0], c[1], 0], 'fixed', true)], { ...HP3_CAM, target: c }),
  widget: ({ c, v, kinds }) => ({ k: 'choice', options: kinds.map((k) => hp3Card(k, c, v)) }),
  truth: ({ answer }) => answer,
  // the plane square to v, with two arrows x − c lying in it, each meeting v at a square corner
  reveal: ({ c, v }) => {
    const a = normalize(cross(v, Math.abs(v[2]) < 0.9 * norm(v) ? [0, 0, 1] : [1, 0, 0])), b = normalize(cross(v, a));
    return [{ k: 'plane3', point: c, normal: v, size: 4, role: 'truth', opacity: 0.3 }, ar3(c, P3(add(c, scale(a, 1.3))), 'truth', 'x − c', 2), ar3(c, P3(add(c, scale(b, 1.3))), 'truth', undefined, 2),
      corner3(c, a, P3(add(c, v)), 'truth', 0.25), corner3(c, b, P3(add(c, v)), 'truth', 0.25)];
  },
  hints: ({ c, v }) => {
    const a = normalize(cross(v, Math.abs(v[2]) < 0.9 * norm(v) ? [0, 0, 1] : [1, 0, 0])), b = normalize(cross(v, a));
    return [
      [ring3(c, 0.3)],
      [note3(P3(add(c, [0, 0, 1.6])), 'x − c ⟂ v')],
      [ar3(c, P3(add(c, scale(a, 1.3))), 'hint', undefined, 2), corner3(c, a, P3(add(c, v)))],
      [ar3(c, P3(add(c, scale(b, 1.3))), 'hint', undefined, 2), corner3(c, b, P3(add(c, v))), note3(P3(add(c, [0, 0, -0.5])), 'v sticks straight out')],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'holds', hint: (i) => [note3(P3(add(i.c, [0, 0, 2.1])), 'v lies in that one')] },
    { test: (p, i) => i.kinds[p] === 'tilt', hint: (i) => [note3(P3(add(i.c, [0, 0, 2.1])), 'v leans in that one')] },
  ],
});

type HsI = HpI & { kinds: string[]; answer: number };
const sidePic = (kind: string, v: V2): Pic => (o, s) => {
  const R = 2.9, u = normalize(v), F = (pts: V2[]) => poly(pts.map((p) => T(o, s, p)), 'accent', true, true, 1);
  const sq = rect(-R, -R, R, R);
  const reg = kind === 'plus' ? clipHalf(sq, u, [0, 0]) : kind === 'minus' ? clipHalf(sq, scale(u, -1), [0, 0]) : kind === 'left' ? clipHalf(sq, perp2(u), [0, 0]) : clipHalf(sq, scale(perp2(u), -1), [0, 0]);
  return [F(reg), seg(T(o, s, scale(perp2(u), -R)), T(o, s, scale(perp2(u), R)), 'given', false, 2), arr(o, T(o, s, scale(u, 1.6)), 'given', 'v', 2.5), dot2(o, 'given', 'c', 5)];
};
const hpSide = defineProbe<HsI, number>({
  id: 'vectors.hyperplane/positive-side', concept: 'vectors.hyperplane', pattern: 'pick-picture', prompt: 'Where is v·(x−c) > 0?', difficulty: 1,
  generate: (r) => { const i = genHp(r), { options, answer } = shuffled(r, 'plus', ['minus', 'left', 'right']); return { ...i, kinds: options, answer }; },
  scene: ({ c, v }) => G(VIEW, lineThrough(c, perp2(v), 'given', 12, false), dot2(c, 'given', 'c', 7), arr(c, P2(add(c, v)), 'accent', 'v')),
  widget: ({ v, kinds }) => ({ k: 'choice', options: kinds.map((k) => miniScene(sidePic(k, v))) }),
  truth: ({ answer }) => answer,
  reveal: ({ c, v }) => [poly(clipHalf(rect(-6, -4.5, 6, 4.5), v, c), 'truth', true, true, 1)],
  hints: ({ c, v }) => [
    [ring(P2(add(c, v)))],
    [note([0, 4.0], 'v points to +', 16)],
    [mark(P2(add(c, v)), 'x = c + v')],
    [note([0, -4.0], 'there: v·v > 0', 15)],
  ],
  misconceptions: [
    { test: (p, i) => i.kinds[p] === 'minus', hint: () => [note([3.6, -4.0], 'v points to +', 15)] },
    { test: (p, i) => i.kinds[p] === 'left' || i.kinds[p] === 'right', hint: () => [note([3.6, -4.0], 'the line divides', 15)] },
  ],
});

type HcI = HpI & { pts: V2[] };
const hpVal = (p: readonly number[], { c, v }: HpI) => dot(v, sub(p, c));
const hpCount = defineProbe<HcI, number>({
  id: 'vectors.hyperplane/count-positive', concept: 'vectors.hyperplane', pattern: 'count', prompt: 'How many dots have v·(x−c) > 0?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = genHp(r), pts: V2[] = [];
      while (pts.length < 7) { const p: V2 = [r.int(-5, 5), r.int(-4, 4)]; if (hpVal(p, i) !== 0 && dist(p, i.c) > 0.9 && dist(p, add(i.c, i.v)) > 0.6 && !pts.some((q) => q[0] === p[0] && q[1] === p[1])) pts.push(p); }
      const k = pts.filter((p) => hpVal(p, i) > 0).length;
      if (k >= 1 && k <= 6 && k !== 7 - k) return { ...i, pts };
    }
  },
  scene: ({ c, v, pts }) => G(VIEW, lineThrough(c, perp2(v), 'given', 14, false), dot2(c, 'given', 'c', 6), arr(c, P2(add(c, v)), 'accent', 'v'), { k: 'dots', pts, role: 'given', size: 7 }),
  widget: () => ({ k: 'count', max: 7, start: 0 }),
  truth: (i) => i.pts.filter((p) => hpVal(p, i) > 0).length,
  reveal: (i) => i.pts.filter((p) => hpVal(p, i) > 0).map((p) => truthPoint(p)),
  hints: (i) => [
    [ring(i.c)],
    [nudge(i.c, P2(add(i.c, scale(normalize(i.v), 1.5))), 'positive side')],
    [poly(clipHalf(rect(-6, -4.5, 6, 4.5), i.v, i.c), 'hint', true, true, 1)],
    i.pts.map((p) => note([p[0] + 0.35, p[1] + 0.35], (hpVal(p, i) > 0 ? '+' : '') + n(hpVal(p, i)), 12)),
  ],
  misconceptions: [{ test: (p, i) => p === i.pts.filter((q) => hpVal(q, i) < 0).length, hint: () => [note([0, -4.0], 'v points to +', 15)] }],
});

// ═════════════ vectors.separating-hyperplane ═════════════
function blob(r: Rng, cx: number, cy: number, k = 7): V2[] {
  for (;;) {
    const ang = Array.from({ length: k }, (_, i) => (i * 360) / k + r.int(-12, 12)), pts = ang.map((a): V2 => P2(add([cx, cy], scale(dir(a), r.uniform(1.4, 2.1)))));
    const h = hullOf(pts.map((p) => P2([Math.round(p[0] * 100) / 100, Math.round(p[1] * 100) / 100])));
    if (h.length >= 5) return h;
  }
}
const closestOn = (poly_: readonly V2[], p: V2): V2 => {
  let best: V2 = poly_[0]!, bd = Infinity;
  poly_.forEach((a, i) => { const b = poly_[(i + 1) % poly_.length]!, ab = sub(b, a), t = Math.max(0, Math.min(1, dot(sub(p, a), ab) / dot(ab, ab))), q = P2(add(a, scale(ab, t))), d = dist(q, p); if (d < bd) { bd = d; best = q; } });
  return best;
};
const sideVals = (pts: readonly V2[], m: V2, th: number) => pts.map((q) => cross2(dir(th / DEG), sub(q, m)));
type SpI = { pg: V2[]; p: V2; m: V2; lo: number; hi: number };
const sepValid = (th: number, { pg, p, m }: { pg: V2[]; p: V2; m: V2 }, margin = 0.08) => {
  const s = sideVals(pg, m, th), sp = cross2(dir(th / DEG), sub(p, m));
  return (s.every((x) => x > margin) && sp < -margin) || (s.every((x) => x < -margin) && sp > margin);
};
const sepSeparate = defineProbe<SpI, number>({
  id: 'vectors.separating-hyperplane/separate', concept: 'vectors.separating-hyperplane', pattern: 'set-angle', prompt: 'Turn the line to separate dot and blob.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const pg = blob(r, -2.6, r.uniform(-0.6, 0.6)), p: V2 = [r.int(2, 4) - 0.5, r.int(-2, 2) * 0.8];
      const cq = closestOn(pg, p), m = P2(scale(add(cq, p), 0.5)), i = { pg, p, m };
      const ok = Array.from({ length: 360 }, (_, k) => sepValid((k / 2) * DEG, i));
      const k0 = ok.findIndex((x) => x);
      if (k0 < 0 || ok[0]) continue;
      let k1 = k0; while (k1 + 1 < 360 && ok[k1 + 1]) k1++;
      if (ok.slice(k1 + 1).some((x) => x)) continue;
      const lo = (k0 / 2) * DEG, hi = (k1 / 2) * DEG, mid = (lo + hi) / 2;
      if (hi - lo < 16 * DEG || hi - lo > 100 * DEG || sepValid(mid + PI / 3, i) || sepValid(angOf(sub(p, m)), i)) continue;
      return { pg, p, m, lo, hi };
    }
  },
  scene: ({ pg, p, m }) => scene2([-6.2, -3.6, 6.2, 3.6], poly(pg, 'given', true, true, 2), dot2(p, 'accent', 'dot', 8), dot2(m, 'given', 'pin', 5)),
  widget: ({ p, m }) => ({ k: 'angle', center: m, start: angOf(sub(p, m)), radius: 3.2 }),
  truth: ({ lo, hi }) => (lo + hi) / 2,
  judge: (th, i) => { const ok = sepValid(th, i, 0.02); return { ok, err: ok ? 0 : 1 }; },
  reveal: ({ m, lo, hi }) => [lineThrough(m, dir(((lo + hi) / 2) / DEG), 'truth', 9, false)],
  hints: ({ pg, p, m, lo, hi }) => {
    const cq = closestOn(pg, p), mid = (lo + hi) / 2;
    return [
      [ring(p), ring(m, 0.35)],
      [nudge(cq, P2(add(cq, scale(sub(p, cq), 0.8)))), note(P2(add(scale(add(cq, p), 0.5), [0.3, 0.6])), 'the gap')],
      [poly(sectorPts(m, 3, mid - 12 * DEG, 20 * DEG), 'hint', true), poly(sectorPts(m, 3, mid + PI - 8 * DEG, 20 * DEG), 'hint', true)],
      [seg(cq, p, 'hint', true, 2), note([m[0], m[1] - 0.8], 'cut across it', 13)],
    ];
  },
  misconceptions: [{ test: (th, i) => !sepValid(th, i, 0) && sideVals(i.pg, i.m, th).some((x) => x > 0) && sideVals(i.pg, i.m, th).some((x) => x < 0), hint: () => [note([0, -3.2], 'cuts the blob', 15)] }],
});

type SuI = { pg: V2[]; b: V2; lo: number; hi: number; edge: boolean };
const supValid = (th: number, pg: readonly V2[], b: V2) => { const s = sideVals(pg, b, th); return s.every((x) => x >= -0.02) || s.every((x) => x <= 0.02); };
const supErr = (th: number, { lo, hi }: { lo: number; hi: number }) => {
  const t = ((th % PI) + PI) % PI, d = (x: number) => Math.min(Math.abs(t - x), PI - Math.abs(t - x));
  if (t >= lo && t <= hi) return 0;
  return Math.min(d(lo), d(hi));
};
const sepSupport = defineProbe<SuI, number>({
  id: 'vectors.separating-hyperplane/supporting-line', concept: 'vectors.separating-hyperplane', pattern: 'set-angle', prompt: 'Turn a line that touches here only.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const pg = blob(r, 0, 0, 6), edge = r() < 0.4, j = r.int(0, pg.length - 1);
      const b = edge ? P2(scale(add(pg[j]!, pg[(j + 1) % pg.length]!), 0.5)) : pg[j]!;
      const ok = Array.from({ length: 360 }, (_, k) => supValid((k / 2) * DEG, pg, b));
      if (ok[0] && ok[359]) continue;
      const k0 = ok.findIndex((x) => x); if (k0 < 0) continue;
      let k1 = k0; while (k1 + 1 < 360 && ok[k1 + 1]) k1++;
      if (ok.slice(k1 + 1).some((x) => x)) continue;
      const lo = (k0 / 2) * DEG, hi = (k1 / 2) * DEG;
      if (hi - lo > 100 * DEG || (!edge && hi - lo < 10 * DEG)) continue;
      const g = scale(pg.reduce<number[]>((s, q) => add(s, q), [0, 0]), 1 / pg.length);
      if (supErr(angOf(sub(g, b)), { lo, hi }) < 15 * DEG || supErr((lo + hi) / 2 + PI / 3, { lo, hi }) <= (edge ? 8 : 4) * DEG) continue;
      return { pg, b, lo, hi, edge };
    }
  },
  scene: ({ pg, b }) => scene2([-6.2, -3.6, 6.2, 3.6], poly(pg, 'given', true, true, 2), dot2(b, 'accent', 'touch', 8)),
  widget: ({ pg, b }) => ({ k: 'angle', center: b, start: angOf(sub(scale(pg.reduce<number[]>((s, q) => add(s, q), [0, 0]), 1 / pg.length), b)), radius: 3 }),
  truth: ({ lo, hi }) => (lo + hi) / 2,
  judge: (th, i) => { const e = supErr(th, i); return { ok: e <= (i.edge ? 8 : 4) * DEG, err: e }; },
  reveal: ({ b, lo, hi }) => [lineThrough(b, dir(((lo + hi) / 2) / DEG), 'truth', 8, false)],
  hints: ({ pg, b, lo, hi }) => {
    const j = pg.findIndex((q) => dist(q, b) < 1e-9), mid = (lo + hi) / 2;
    const nb = j >= 0 ? [pg[(j + pg.length - 1) % pg.length]!, pg[(j + 1) % pg.length]!] : (() => { const k = pg.findIndex((q, i) => near(scale(add(q, pg[(i + 1) % pg.length]!), 0.5), b, 1e-6)); return [pg[k]!, pg[(k + 1) % pg.length]!]; })();
    return [
      [ring(b)],
      [note([0, 3.2], 'touch, don’t cut', 15)],
      [poly(sectorPts(b, 2.8, mid - 14 * DEG, 24 * DEG), 'hint', true), poly(sectorPts(b, 2.8, mid + PI - 10 * DEG, 24 * DEG), 'hint', true)],
      nb.map((q) => lineThrough(b, sub(q, b), 'hint', 4, true)),
    ];
  },
  misconceptions: [{ test: (th, i) => !supValid(th, i.pg, i.b), hint: () => [note([0, -3.2], 'cuts the blob', 15)] }],
});

type CrI = { rho: number; hollow: boolean; p: V2; answer: number };
const crescent = (rho: number): V2[] => {
  const R = 2.4, d = 1.3, r2 = 2.0, xi = (R * R - r2 * r2 + d * d) / (2 * d), yi = Math.sqrt(R * R - xi * xi);
  const a0 = Math.atan2(yi, xi), b0 = Math.atan2(yi, xi - d);
  const outer = Array.from({ length: 31 }, (_, i): V2 => polar(R, a0 + ((2 * PI - 2 * a0) * i) / 30));
  const inner = Array.from({ length: 31 }, (_, i): V2 => { const t = -b0 - ((2 * PI - 2 * b0) * i) / 30; return [d + r2 * Math.cos(t), r2 * Math.sin(t)]; });
  return [...outer, ...inner].map((q) => rot2v(q, rho));
};
const fitPic = (fits: boolean): Pic => (o, s) => fits
  ? [poly(sectorPts([-1.2, 0], 1.4, 0, 2 * PI).slice(1).map((q) => T(o, s, q)), 'given', true, true, 1.5), dot2(T(o, s, [1.8, 0.3]), 'accent', undefined, 7), seg(T(o, s, [0.8, -2]), T(o, s, [0.9, 2]), 'accent', false, 2.5), txt(T(o, s, [0, -2.6]), 'a line fits', 'given', 15)]
  : [poly(arcPts([0, 0], 1.6, 0.3 * PI, 1.4 * PI).concat(arcPts([0.5, 0], 0.9, 1.7 * PI, -1.4 * PI)).map((q) => T(o, s, q)), 'given', true, true, 1.5), dot2(T(o, s, [0.1, 0]), 'accent', undefined, 7),
    seg(T(o, s, [-1.4, -2]), T(o, s, [1.6, 2]), 'fixed', true, 1.5), seg(T(o, s, [-1.4, 2]), T(o, s, [1.6, -2]), 'fixed', true, 1.5), txt(T(o, s, [0, -2.6]), 'no line fits', 'given', 15)];
const sepCrescent = defineProbe<CrI, number>({
  id: 'vectors.separating-hyperplane/crescent', concept: 'vectors.separating-hyperplane', pattern: 'pick-picture', prompt: 'Can one straight line separate them?', difficulty: 2,
  generate: (r) => {
    const rho = r.int(0, 11) * 30, hollow = r() < 0.55;
    const p = rot2v(hollow ? [r.pick([0.2, 0.5, 0.8]), r.pick([-0.6, 0, 0.6])] : [r.pick([2.1, 2.5, 2.9]), r.pick([-0.8, 0, 0.8])], rho);
    return { rho, hollow, p, answer: r.int(0, 1) };
  },
  scene: ({ rho, p }) => scene2([-4.6, -3.2, 4.6, 3.2], poly(crescent(rho), 'given', true, true, 2), dot2(p, 'accent', 'dot', 8)),
  widget: ({ hollow, answer }) => ({ k: 'choice', options: [answer === 0 ? !hollow : hollow, answer === 0 ? hollow : !hollow].map((f) => miniScene(fitPic(f))) }),
  truth: ({ answer }) => answer,
  reveal: ({ rho, hollow, p }) => {
    const hz = [rot2v([1.327, 2.0], rho), rot2v([1.327, -2.0], rho)];
    return hollow ? [seg(hz[0]!, hz[1]!, 'truth', true, 2), truthText(P2(add(p, [0, -0.6])), 'trapped', 14)] : [lineThrough(rot2v([1.7, 0], rho), rot2v([0, 1], rho), 'truth', 4, false)];
  },
  hints: ({ rho, p }) => {
    const hz = [rot2v([1.327, 2.0], rho), rot2v([1.327, -2.0], rho)], outer = crescent(rho).slice(0, 31);
    return [
      [ring(p)],
      [note([0, 2.95], 'try a straight line', 15)],
      [seg(hz[0]!, hz[1]!, 'hint', false, 2.5), note(P2(scale(add(hz[0]!, hz[1]!), 0.5)), 'horn to horn', 12)],
      [poly(outer, 'hint', false, true, 2.5)],
    ];
  },
  misconceptions: [{ test: (p, i) => p !== i.answer, hint: (i) => [note([0, -2.95], i.hollow ? 'lines all cut' : 'beyond the horns', 15)] }],
});

// ═════════════ vectors.cross-2d ═════════════
const C2D: V2 = [0, 3.1];
const c2Interval = defineProbe<{ al: number }, [number, number]>({
  id: 'vectors.cross-2d/positive-angles', concept: 'vectors.cross-2d', pattern: 'mark-interval', prompt: 'Mark b’s angles: a ⊗ b > 0', difficulty: 2,
  generate: (r) => ({ al: -r.int(0, 12) * 15 }),
  scene: ({ al }) => scene2([-7.2, -1.2, 7.2, 5.2],
    { k: 'numberline', from: -6, to: 6, step: 0.5, role: 'fixed', labels: false },
    ...([[-6, '−180°'], [-3, '−90°'], [0, '0°'], [3, '90°'], [6, '180°']] as [number, string][]).map(([x, s]) => txt([x, -0.55], s, 'fixed', 13)),
    { k: 'circle', c: C2D, r: 1.7, role: 'fixed', dash: true }, seg(C2D, P2(add(C2D, [2.1, 0])), 'fixed', true, 1.2), txt(P2(add(C2D, [2.4, 0])), '0°', 'fixed', 12),
    arr(C2D, P2(add(C2D, scale(dir(al), 1.7))), 'accent', 'a', 3), txt([-4.4, 4.4], `a at ${al}°`, 'accent', 18), txt([4.6, 4.4], 'b’s angle below', 'given', 15)),
  widget: () => ({ k: 'interval', min: -6, max: 6, step: 0.5 }),
  truth: ({ al }) => [al / 30, al / 30 + 6],
  tolerance: 0.26,
  reveal: ({ al }) => [{ k: 'interval', a: al / 30, b: al / 30 + 6, y: 0.5, role: 'truth' }, poly(sectorPts(C2D, 1.7, al * DEG, PI), 'truth', true, true, 1)],
  hints: ({ al }) => [
    [mark([al / 30, 0], 'a'), ring([al / 30, 0], 0.4)],
    [nudge([al / 30, 0.7], [al / 30 + 1.8, 0.7], 'ccw from a')],
    [note([al / 30 + 3, 1.3], 'half a turn', 14)],
    [poly(sectorPts(C2D, 1.7, al * DEG, PI), 'hint', true, true, 1)],
  ],
  misconceptions: [{ test: (p, { al }) => Math.abs(p[0] - (al / 30 - 6)) < 0.3 && Math.abs(p[1] - al / 30) < 0.3, hint: () => [note([4.6, 3.6], 'ccw from a: +', 14)] }],
});

const c2Dial = defineProbe<{ a: V2; b: V2 }, number>({
  id: 'vectors.cross-2d/value', concept: 'vectors.cross-2d', pattern: 'set-value', prompt: 'What is a ⊗ b?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [a, b] = twoArrows(r, 3, 20), c = cross2(a, b);
      if (Math.abs(c) <= 12 && c !== dot(a, b) && c !== -dot(a, b) && inView(add(a, b), VIEW, -1)) return { a, b };
    }
  },
  scene: ({ a, b }) => G(VIEW, arr([0, 0], a, 'given', `a ${fmtV(a)}`), arr([0, 0], b, 'accent', `b ${fmtV(b)}`)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: ({ a, b }) => cross2(a, b),
  reveal: ({ a, b }) => [poly([[0, 0], a, P2(add(a, b)), b], 'truth', true, true, 1), truthText([0, 4.0], `${n(a[0])}·${n(b[1])} − ${n(a[1])}·${n(b[0])} = ${n(cross2(a, b))}`, 18)],
  hints: ({ a, b }) => {
    const c = cross2(a, b), A = Math.abs(c), lo = Math.max(0, A - 1 - (A % 2));
    return [
      [poly([[0, 0], a, P2(add(a, b)), b], 'hint', true, true, 1)],
      [note([0, 4.0], c > 0 ? 'b ccw from a: +' : 'b cw from a: −', 15)],
      [note([0, -4.0], `area ${lo} to ${lo + 3}`, 15)],
      [note([0, -3.3], `${n(a[0])}·${n(b[1])} = ${n(a[0] * b[1])}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => p === dot(a, b), hint: () => [note([3.6, -4.0], 'cross, not dot', 15)] },
    { test: (p, { a, b }) => p === -cross2(a, b), hint: () => [note([3.6, -4.0], 'order: a then b', 15)] },
    { test: (p, { a, b }) => p === a[0] * b[1] + a[1] * b[0] && a[1] * b[0] !== 0, hint: () => [note([3.6, -4.0], 'minus, not plus', 15)] },
  ],
});

const c2Sketch = defineProbe<{ L1: number; L2: number; al: number }, number[]>({
  id: 'vectors.cross-2d/sketch-turn', concept: 'vectors.cross-2d', pattern: 'sketch-curve', prompt: 'Turn b once round. Sketch a ⊗ b.', difficulty: 3,
  generate: (r) => { const [L1, L2] = r.pick([[1.5, 2], [2, 2], [1.5, 3], [2, 3], [3, 2], [3, 1.5]] as const); return { L1, L2, al: r.pick([0, 45, 90, 135, 180, 270]) }; },
  scene: ({ L1, L2, al }) => scene2([-6, -3.7, 8.8, 3.7],
    ...dirDiagram([-4.6, 0.2], L1, L2, 55, `‖a‖ = ${n(L1)}`, `‖b‖ = ${n(L2)}`, 'a', 'b', al), txt([-4.6, 2.6], `a at ${al}°`, 'accent', 14),
    ...plotAxes(0, 8, -3.2, 3.2, degTicks(8, 45), valTicks(YS, 6, 2)), txt([0.55, 3.45], 'a ⊗ b', 'given', 15), txt([8.4, 0.35], 'b’s angle', 'given', 13)),
  widget: () => ({ k: 'sketch', from: 0, to: 8, samples: 33, yMin: -3, yMax: 3 }),
  truth: ({ L1, L2, al }) => samplesOf(0, 8, 33, (x) => YS * L1 * L2 * Math.sin((x * 45 - al) * DEG)),
  reveal: ({ L1, L2, al }) => [{ k: 'curve', f: (x) => YS * L1 * L2 * Math.sin((x * 45 - al) * DEG), from: 0, to: 8, role: 'truth', width: 3 }],
  hints: ({ L1, L2, al }) => {
    const m = YS * L1 * L2, z = (al % 180) / 45;
    return [
      [ring([-4.6, 0.2], 0.9)],
      [mark([z, 0]), mark([z + 4, 0]), note([z + 0.75, 0.55], 'b ∥ a: 0', 13)],
      [seg([0, m], [8, m], 'hint', true, 1.5), seg([0, -m], [8, -m], 'hint', true, 1.5), note([8.3, m], n(L1 * L2), 13)],
      [mark([((al + 90) % 360) / 45, m]), mark([((al + 270) % 360) / 45, -m])],
    ];
  },
  misconceptions: [{ test: (p, { L1, L2, al }) => rmsTo(p, samplesOf(0, 8, 33, (x) => YS * L1 * L2 * Math.cos((x * 45 - al) * DEG))) < 0.72, hint: () => [note([4, 3.4], 'parallel → zero', 13)] }],
});

const probesD = [lsFromDot, lsSketch, lsPolar, ccPlace, ccWeight, ccPath, hullBand, hullCount, hullGain, coneWedge, coneNot, coneSum, psThird, psRegion, psWhich, pdWeight, pdWhich, pdThird, hpLine, hpPlane3, hpSide, hpCount, sepSeparate, sepSupport, sepCrescent, c2Interval, c2Dial, c2Sketch];
/** Several targeted hints can stack in one attempt: fan their notes out so they never overlap. */
function spreadMisconceptions<T extends { misconceptions?: { hint: (i: never) => unknown[] }[] }>(p: T): T {
  if (!p.misconceptions || p.misconceptions.length < 2) return p;
  const shift = (e: El2 | El3, k: number): El2 | El3 =>
    e.k === 'text' ? { ...e, at: [e.at[0], e.at[1] + k * 0.6 * (e.at[1] > 0 ? -1 : 1)] } : e.k === 'text3' ? { ...e, at: [e.at[0], e.at[1], e.at[2] + k * 0.4] } : e;
  return { ...p, misconceptions: p.misconceptions.map((m, k) => ({ ...m, hint: (i: never) => (m.hint(i) as (El2 | El3)[]).map((e) => shift(e, k)) })) };
}
export const probes = [...probesA, ...probesB, ...probesC, ...probesD].map((p) => (p.id.match(/(orthonormal\/which-pair|cone\/not-a-cone|convex-hull\/rubber-band|positive-span\/which-set|positive-dependence\/never-balances)$/) ? p : spreadMisconceptions(p)));
