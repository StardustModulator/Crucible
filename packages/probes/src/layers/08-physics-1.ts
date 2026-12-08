// Physics, part 1: motion, forces, momentum, torque, work and energy, springs, friction,
// spin, pulleys, density, potentials, least action and rolling. Every probe is a picture:
// bodies with force / velocity / momentum arrows, energy as bars, curves you sketch over time.
// Numbers use g = 10 m/s² so the pictures stay clean.
import {
  defineProbe, scene2, scene3, ring, nudge, bracket, note, mark, box, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, n, PI, DEG, v3,
  type El2, type El3, type V2, type V3, type Role, type Scene2, type Rng,
} from '../kit.ts';
import { add, sub, scale, dot, norm, cross, cross2, normalize, clamp, angleDiff, wrap, homog, rotZ, type Mat } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type Box = readonly [number, number, number, number];
interface Ex { dash?: boolean; opacity?: number }
const P2 = (x: number, y: number): V2 => [x, y];
const vv = (a: readonly number[]): V2 => [a[0]!, a[1]!];
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, ex: Ex = {}): El2 => ({ k: 'segment', a, b, role, width, ...ex });
const arr = (from: V2, to: V2, role: Role = 'given', width = 2.5, label?: string, ex: Ex = {}): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}), ...ex });
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: Ex & { closed?: boolean; fill?: boolean } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const circ = (c: V2, r: number, role: Role = 'given', ex: Ex & { fill?: boolean } = {}): El2 => ({ k: 'circle', c, r, role, ...ex });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, width = 2, ex: Ex = {}): El2 =>
  poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role, width, { closed: true, fill, ...ex });
const GRID: El2 = { k: 'grid', step: 1, role: 'fixed' };
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const sketchJudge = <I,>(truth: (i: I) => number[], tol: (i: I) => number) => (p: number[], i: I) => { const e = rms(p, truth(i)); return { ok: e <= tol(i), err: e }; };
const LET = ['A', 'B', 'C', 'D'];
const sgn = (x: number) => (x > 0 ? `+${n(x)}` : n(x));
/** Ground line with hatching below it. */
function ground(x0: number, x1: number, y = 0, role: Role = 'fixed'): El2[] {
  const out: El2[] = [seg([x0, y], [x1, y], role, 2)];
  for (let x = x0 + 0.3; x < x1; x += 0.6) out.push(seg([x, y], [x - 0.3, y - 0.3], role, 1));
  return out;
}
/** A block resting with its bottom centre at `at`. */
const block = (at: V2, w: number, h: number, role: Role = 'given', label?: string, size = 15): El2[] => [
  rect(at[0] - w / 2, at[1], at[0] + w / 2, at[1] + h, role, true, 2),
  ...(label ? [txt([at[0], at[1] + h / 2], label, size, role)] : []),
];
/** Zig-zag spring from a to b. */
function springPts(a: V2, b: V2, coils = 7, amp = 0.22): V2[] {
  const d = sub(b, a), L = norm(d), u = scale(d, 1 / (L || 1)), w = [-u[1]!, u[0]!];
  const pts: V2[] = [a, vv(add(a, scale(u, L * 0.12)))];
  for (let k = 0; k < 2 * coils; k++) {
    const s = 0.12 + (0.76 * (k + 0.5)) / (2 * coils), side = k % 2 ? -1 : 1;
    pts.push(vv(add(add(a, scale(u, L * s)), scale(w, amp * side))));
  }
  pts.push(vv(add(a, scale(u, L * 0.88))), b);
  return pts;
}
/** A wheel: rim, hub and spokes; spoke 0 (the marked one) at angle `ang`. */
function wheel(c: V2, r: number, ang: number, role: Role = 'given', spokes = 4, mark0 = true): El2[] {
  const out: El2[] = [circ(c, r, role), pt(c, role, 4)];
  for (let k = 0; k < spokes; k++) {
    const a = ang + (2 * PI * k) / spokes, tip: V2 = [c[0] + r * Math.cos(a), c[1] + r * Math.sin(a)];
    out.push(seg(c, tip, k === 0 && mark0 ? 'accent' : role, k === 0 && mark0 ? 3 : 1.5));
  }
  if (mark0) out.push(pt([c[0] + r * Math.cos(ang), c[1] + r * Math.sin(ang)], 'accent', 6));
  return out;
}
/** A curved arrow around c (radius r) from angle a0 to a1 — shows a spin direction. */
function spinArrow(c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2[] {
  const N = 20, pts: V2[] = [];
  for (let k = 0; k <= N; k++) { const a = a0 + ((a1 - a0) * k) / N; pts.push([c[0] + r * Math.cos(a), c[1] + r * Math.sin(a)]); }
  return [poly(pts.slice(0, -1), role, 2.5), arr(pts[N - 1]!, pts[N]!, role, 2.5, label)];
}
/** Horizontal bar from x0 to x0 + len at height y (thickness h) — energies and inertias. */
const hbar = (x0: number, len: number, y: number, h = 0.5, role: Role = 'given'): El2 =>
  rect(x0, y - h / 2, x0 + len, y + h / 2, role, true, 1.5);
/** Time-plot axes: horizontal axis along y = y0 from x = 0, vertical axis at x = 0. */
function plotAxes(X: number, y0: number, ylo: number, yhi: number, xl: string, yl: string, ticks: { at: number; label: string }[] = []): El2[] {
  return [
    arr([0, y0], [X + 0.5, y0], 'fixed', 1.6), arr([0, ylo], [0, yhi], 'fixed', 1.6),
    txt([X + 0.6, y0 - 0.45], xl, 15, 'fixed'), txt([-0.55, yhi - 0.1], yl, 15, 'fixed'),
    ...ticks.flatMap((k): El2[] => [seg([k.at, y0 - 0.1], [k.at, y0 + 0.1], 'fixed', 1.5), txt([k.at, y0 - 0.42], k.label, 13, 'fixed')]),
  ];
}
const yTicks = (ys: readonly { at: number; label: string }[], x = 0): El2[] =>
  ys.flatMap((k): El2[] => [seg([x - 0.1, k.at], [x + 0.1, k.at], 'fixed', 1.5), txt([x - 0.45, k.at], k.label, 13, 'fixed')]);
/** y = f(x) sampled into a polyline, clipped to [lo, hi] in y. */
function plot(f: (x: number) => number, x0: number, x1: number, role: Role = 'given', width = 2.5, ex: Ex = {}, lo = -1e9, hi = 1e9, N = 120): El2[] {
  const out: El2[] = []; let cur: V2[] = [];
  for (let k = 0; k <= N; k++) {
    const x = x0 + ((x1 - x0) * k) / N, y = f(x);
    if (Number.isFinite(y) && y >= lo - 1e-9 && y <= hi + 1e-9) cur.push([x, y]); else { if (cur.length > 1) out.push(poly(cur, role, width, ex)); cur = []; }
  }
  if (cur.length > 1) out.push(poly(cur, role, width, ex));
  return out;
}
/** Shift every point of an element by (dx, dy) (for thumbnails and insets). */
function shift(e: El2, dx: number, dy: number): El2 {
  const m = (p: V2): V2 => [p[0] + dx, p[1] + dy];
  switch (e.k) {
    case 'segment': return { ...e, a: m(e.a), b: m(e.b) };
    case 'arrow': return { ...e, from: m(e.from), to: m(e.to) };
    case 'text': case 'point': return { ...e, at: m(e.at) };
    case 'polyline': return { ...e, pts: e.pts.map(m) };
    case 'circle': return { ...e, c: m(e.c) };
    default: return e;
  }
}
/** One targeted misconception per wrong picture of a choice probe. */
function optMis<I extends { answer: number }>(count: number, hint: (i: I, k: number) => El2[]) {
  return Array.from({ length: count }, (_, k) => ({ test: (p: number, i: I) => p === k && k !== i.answer, hint: (i: I) => hint(i, k) }));
}
const near = (a: number, b: number, tol = 1e-6) => Math.abs(a - b) <= tol;
const dist2 = (a: readonly number[], b: readonly number[]) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!);
void cross; void dot; void angleDiff; void wrap;

// ═════════════════════════ physics.velocity ═════════════════════════
// A ball leaves a dot every Δt; its velocity arrow is how far it goes in 1 s.
interface TrailI { v: V2; dt: number; p0: V2 }
const trailPts = ({ v, dt, p0 }: TrailI) => [0, 1, 2, 3].map((k): V2 => [p0[0] + v[0] * dt * k, p0[1] + v[1] * dt * k]);
const velTrail = defineProbe<TrailI, V2>({
  id: 'physics.velocity/dot-trail', concept: 'physics.velocity', pattern: 'place-vector', prompt: 'Draw the ball’s velocity arrow.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const dt = r.pick([1, 0.5]), lim = dt === 1 ? 1 : 2;
      const v: V2 = [r.sign() * r.int(1, 2), r.int(-lim, lim)];
      const span = 3 * dt + 1, p0: V2 = [Math.round(-v[0] * span) / 2, Math.round(-v[1] * span) / 2];
      const tip: V2 = [p0[0] + v[0] * span, p0[1] + v[1] * span];
      if (Math.max(Math.abs(p0[0]), Math.abs(tip[0])) <= 6.5 && Math.max(Math.abs(p0[1]), Math.abs(tip[1])) <= 3.4) return { v, dt, p0 };
    }
  },
  scene: (i) => {
    const ps = trailPts(i);
    return scene2([-8, -4.5, 8, 4.5], GRID,
      ...ps.map((p, k) => pt(p, k === 3 ? 'accent' : 'given', 8)),
      ...ps.map((p, k) => txt([p[0], p[1] - 0.5], `${n(k * i.dt)} s`, 13, 'fixed')),
      txt([-5.6, 3.95], `a dot every ${n(i.dt)} s`, 17), txt([5.6, 3.95], '1 square = 1 m', 15, 'fixed'));
  },
  widget: (i) => ({ k: 'vector', from: trailPts(i)[3]!, snap: 0.5 }),
  truth: (i) => { const p = trailPts(i)[3]!; return [p[0] + i.v[0], p[1] + i.v[1]]; },
  reveal: (i) => {
    const p = trailPts(i)[3]!, steps = Math.round(1 / i.dt);
    return [
      ...Array.from({ length: steps }, (_, k) => pt([p[0] + i.v[0] * i.dt * (k + 1), p[1] + i.v[1] * i.dt * (k + 1)], 'truth', 4)),
      truthArrow(p, [p[0] + i.v[0], p[1] + i.v[1]], 'v'),
      truthText([p[0] + i.v[0] / 2, p[1] + i.v[1] / 2 + 0.6], '1 s of travel', 14),
    ];
  },
  hints: (i) => {
    const ps = trailPts(i), p = ps[3]!, u = normalize(i.v);
    return [
      [ring(p, 0.5), ring(ps[2]!, 0.4)],
      [nudge(p, [p[0] + u[0]! * 1.1, p[1] + u[1]! * 1.1], 'same way')],
      [seg(p, [p[0] + u[0]! * 3.2, p[1] + u[1]! * 3.2], 'hint', 2.5, { dash: true }), note([p[0] + u[0]! * 3.9, p[1] + u[1]! * 3.9 + 0.3], 'on this line', 14)],
      [arr(ps[2]!, p, 'hint', 3, `in ${n(i.dt)} s`)],
    ];
  },
  misconceptions: [
    { test: (q, i) => i.dt !== 1 && dist2(q, add(trailPts(i)[3]!, scale(i.v, i.dt))) < 0.2, hint: () => [note([0, -3.9], '1 s = 2 gaps')] },
    { test: (q, i) => dist2(q, sub(trailPts(i)[3]!, i.v)) < 0.2, hint: () => [note([0, -3.9], 'points the way')] },
  ],
});

// Read a velocity off a position–time graph: the slope of the marked piece.
interface XtI { x0: number; s: number[]; j: number }
const XT_X = 2; // world x per second
const xtAt = ({ x0, s }: XtI, t: number) => { let x = x0; for (let k = 0; k < 3; k++) { const d = clamp(t - 2 * k, 0, 2); x += s[k]! * d; } return x; };
const velSlope = defineProbe<XtI, number>({
  id: 'physics.velocity/graph-slope', concept: 'physics.velocity', pattern: 'set-value', prompt: 'Set the velocity on the marked piece.', difficulty: 2,
  generate: (r) => {
    const S = [-2, -1.5, -1, -0.5, 0, 0.5, 1, 1.5, 2];
    for (;;) {
      const x0 = r.int(0, 8), s = [r.pick(S), r.pick(S), r.pick(S)], j = r.int(0, 2);
      const xs = [0, 2, 4, 6].map((t) => xtAt({ x0, s, j }, t));
      if (xs.every((x) => x >= 0 && x <= 8) && s[j] !== 0 && new Set(s).size > 1) return { x0, s, j };
    }
  },
  scene: (i) => {
    const a = 2 * i.j, b = a + 2;
    return scene2([-1.6, -1.3, 14.2, 9.4],
      ...[2, 4, 6, 8].map((y) => seg([0, y], [12, y], 'fixed', 0.8, { opacity: 0.45 })),
      rect(a * XT_X, 0, b * XT_X, 8.4, 'accent', true, 0, { opacity: 0.5 }),
      ...plotAxes(12.4, 0, 0, 8.8, 't (s)', 'x (m)', [1, 2, 3, 4, 5, 6].map((t) => ({ at: t * XT_X, label: String(t) }))),
      ...yTicks([2, 4, 6, 8].map((y) => ({ at: y, label: String(y) }))),
      poly([0, 1, 2, 3].map((k): V2 => [2 * k * XT_X, xtAt(i, 2 * k)]), 'given', 3),
      seg([a * XT_X, xtAt(i, a)], [b * XT_X, xtAt(i, b)], 'accent', 4.5),
      txt([(a + b) / 2 * XT_X, 8.9], 'v = ? m/s', 20, 'accent'));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: -3, display: 'slider' }),
  truth: (i) => i.s[i.j]!,
  reveal: (i) => {
    const a = 2 * i.j, b = a + 2, xa = xtAt(i, a), xb = xtAt(i, b);
    return [seg([a * XT_X, xa], [b * XT_X, xb], 'truth', 4.5), truthText([(a + b) / 2 * XT_X, Math.max(xa, xb) + 0.9], `v = ${n(i.s[i.j]!)} m/s`, 18)];
  },
  hints: (i) => {
    const a = 2 * i.j, b = a + 2, xa = xtAt(i, a), xb = xtAt(i, b), mid: V2 = [(a + b) / 2 * XT_X, (xa + xb) / 2];
    return [
      [ring(mid, 0.8)],
      [note([mid[0], Math.min(xa, xb) - 0.8], xb > xa ? 'rising: v > 0' : 'falling: v < 0', 15)],
      [seg([a * XT_X, xa], [b * XT_X, xa], 'hint', 3), note([mid[0], xa + (xb > xa ? -0.45 : 0.45)], 'Δt = 2 s', 14)],
      [seg([b * XT_X, xa], [b * XT_X, xb], 'hint', 3), note([b * XT_X + 1.2, (xa + xb) / 2], `Δx = ${n(xb - xa)} m`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, -i.s[i.j]!), hint: () => [note([6, -0.95], 'down = negative v', 14)] },
    { test: (p, i) => near(p, 2 * i.s[i.j]!) && Math.abs(2 * i.s[i.j]!) <= 3, hint: () => [note([6, -0.95], 'divide by 2 s', 14)] },
  ],
});

// ═════════════════════════ physics.acceleration ═════════════════════════
// A car on a circle at constant speed: average acceleration = (v₂ − v₁) / 1 s.
interface TurnI { q1: number; dir: 1 | -1; s: number }
const TURN_R = 2 * Math.SQRT2;
const turnAt = (q: number): V2 => [TURN_R * Math.cos(q * PI / 2), TURN_R * Math.sin(q * PI / 2)];
const turnVel = (q: number, dir: number, s: number): V2 => [Math.round(-s * dir * Math.sin(q * PI / 2) * 2) / 2, Math.round(s * dir * Math.cos(q * PI / 2) * 2) / 2];
const turnMid = ({ q1, dir }: TurnI): V2 => { const a = (q1 + dir * 0.5) * PI / 2; return [Math.round(TURN_R * Math.cos(a)), Math.round(TURN_R * Math.sin(a))]; };
const turnA = ({ q1, dir, s }: TurnI): V2 => vv(sub(turnVel(q1 + dir, dir, s), turnVel(q1, dir, s)));
const accTurn = defineProbe<TurnI, V2>({
  id: 'physics.acceleration/turning-car', concept: 'physics.acceleration', pattern: 'place-vector', prompt: 'Draw the car’s average acceleration arrow.', difficulty: 3,
  generate: (r) => ({ q1: r.int(0, 3), dir: r.sign(), s: r.pick([1, 1.5, 2]) }),
  scene: (i) => {
    const p1 = turnAt(i.q1), p2 = turnAt(i.q1 + i.dir), v1 = turnVel(i.q1, i.dir, i.s), v2 = turnVel(i.q1 + i.dir, i.dir, i.s), m = turnMid(i);
    return scene2([-6.6, -4.3, 6.6, 4.3], GRID,
      circ([0, 0], TURN_R, 'fixed', { dash: true, opacity: 0.45 }), pt([0, 0], 'fixed', 4),
      pt(p1, 'given', 7), arr(p1, vv(add(p1, v1)), 'given', 3, 'v₁'),
      pt(p2, 'given', 7), arr(p2, vv(add(p2, v2)), 'given', 3, 'v₂'),
      pt(m, 'accent', 9),
      txt([-4.6, 3.8], '1 s from v₁ to v₂', 15), txt([4.6, 3.8], `speed ${n(i.s)} m/s`, 15),
      txt([4.6, 3.1], 'square: 1 m/s', 13, 'fixed'), txt([-4.6, 3.1], 'path: not scaled', 13, 'fixed'));
  },
  widget: (i) => ({ k: 'vector', from: turnMid(i), snap: 0.5 }),
  truth: (i) => vv(add(turnMid(i), turnA(i))),
  reveal: (i) => { const m = turnMid(i); return [truthArrow(m, vv(add(m, turnA(i))), 'a'), truthText([0, -3.8], 'toward the centre', 15)]; },
  hints: (i) => {
    const m = turnMid(i), v1 = turnVel(i.q1, i.dir, i.s), v2 = turnVel(i.q1 + i.dir, i.dir, i.s), u = normalize(scale(m, -1));
    return [
      [ring(m, 0.5), ring(vv(add(turnAt(i.q1), v1)), 0.3), ring(vv(add(turnAt(i.q1 + i.dir), v2)), 0.3)],
      [nudge(m, vv(add(m, scale(u, 1))), 'turns inward')],
      [arr(m, vv(add(m, v1)), 'hint', 2, 'v₁'), arr(m, vv(add(m, v2)), 'hint', 2, 'v₂')],
      [arr(vv(add(m, v2)), vv(add(add(m, v2), scale(v1, -1))), 'hint', 2.5, '−v₁')],
    ];
  },
  misconceptions: [
    { test: (q, i) => dist2(q, sub(turnMid(i), turnA(i))) < 0.2, hint: () => [note([0, -3.8], 'Δv = v₂ − v₁')] },
    { test: (q, i) => dist2(q, add(turnMid(i), turnVel(i.q1 + i.dir, i.dir, i.s))) < 0.2 || dist2(q, add(turnMid(i), turnVel(i.q1, i.dir, i.s))) < 0.2, hint: () => [note([0, -3.8], 'change, not velocity')] },
    { test: (q, i) => dist2(q, turnMid(i)) < 0.3, hint: () => [note([0, -3.8], 'turning = accelerating')] },
  ],
});

// From v(t) (three straight pieces) sketch a(t), the slope of v.
interface VaI { v0: number; s: number[] }
const VA_X = 2, VA_B = 4; // world x per second; v panel baseline
const vAt = ({ v0, s }: VaI, t: number) => { let v = v0; for (let k = 0; k < 3; k++) v += s[k]! * clamp(t - 2 * k, 0, 2); return v; };
const VA_XS = xsOf(0, 6 * VA_X, 31);
const vaTruth = ({ s }: VaI) => VA_XS.map((X) => {
  const t = X / VA_X, k = Math.min(2, Math.floor(t / 2 + 1e-9));
  if (Math.abs(t - 2) < 1e-6 || Math.abs(t - 4) < 1e-6) { const j = Math.round(t / 2); return s[j - 1]! + s[j]!; } // 2·(average of both sides)
  return 2 * s[k]!;
});
const accSketch = defineProbe<VaI, number[]>({
  id: 'physics.acceleration/sketch-from-v', concept: 'physics.acceleration', pattern: 'sketch-curve', prompt: 'Sketch the acceleration a(t) below.', difficulty: 3,
  generate: (r) => {
    const S = [-1, -0.5, 0, 0.5, 1];
    for (;;) {
      const v0 = r.int(0, 4), s = [r.pick(S), r.pick(S), r.pick(S)];
      const vs = [0, 2, 4, 6].map((t) => vAt({ v0, s }, t));
      if (vs.every((v) => v >= 0 && v <= 4) && new Set(s).size === 3) return { v0, s };
    }
  },
  scene: (i) => scene2([-1.8, -3.2, 13.8, 8.3],
    ...plotAxes(12.2, VA_B, VA_B, 7.9, 't', 'v (m/s)'),
    ...yTicks([0, 1, 2, 3, 4].map((v) => ({ at: VA_B + 0.8 * v, label: String(v) }))),
    ...[2, 4].map((t) => seg([t * VA_X, -2.7], [t * VA_X, 7.4], 'fixed', 0.8, { dash: true, opacity: 0.4 })),
    ...[1, 2, 3, 4, 5, 6].map((t) => seg([t * VA_X, VA_B - 0.1], [t * VA_X, VA_B + 0.1], 'fixed', 1.2)),
    poly([0, 1, 2, 3].map((k): V2 => [2 * k * VA_X, VA_B + 0.8 * vAt(i, 2 * k)]), 'given', 3),
    ...plotAxes(12.2, 0, -2.7, 2.8, 't (s)', 'a'),
    ...yTicks([{ at: 2, label: '1' }, { at: -2, label: '−1' }]),
    ...[1, 2, 3, 4, 5, 6].map((t) => txt([t * VA_X, -0.42], String(t), 12, 'fixed')),
    seg([0, 2], [12, 2], 'fixed', 0.8, { dash: true, opacity: 0.5 }), seg([0, -2], [12, -2], 'fixed', 0.8, { dash: true, opacity: 0.5 })),
  widget: () => ({ k: 'sketch', from: 0, to: 6 * VA_X, samples: 31, yMin: -2.6, yMax: 2.6 }),
  truth: vaTruth,
  judge: sketchJudge(vaTruth, () => 0.55),
  reveal: (i) => [
    ...[0, 1, 2].map((k) => seg([2 * k * VA_X, 2 * i.s[k]!], [2 * (k + 1) * VA_X, 2 * i.s[k]!], 'truth', 3.5)),
    truthText([6, -2.95], 'a = slope of v', 15),
  ],
  hints: (i) => [
    [ring([VA_X, VA_B + 0.8 * vAt(i, 1)], 0.6)],
    [note([6, 3.35], 'a = slope of v', 15)],
    [seg([2 * VA_X, -2.7], [2 * VA_X, 8], 'hint', 1.5, { dash: true }), seg([4 * VA_X, -2.7], [4 * VA_X, 8], 'hint', 1.5, { dash: true }), note([2 * VA_X + 2, -2.95], 'flat per piece', 13)],
    [seg([0, 2 * i.s[0]!], [2 * VA_X, 2 * i.s[0]!], 'hint', 3.5), note([VA_X, 2 * i.s[0]! + (i.s[0]! >= 0 ? 0.45 : -0.45)], `a = ${n(i.s[0]!)}`, 13)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, vaTruth(i).map((y) => -y)) < 0.55, hint: () => [note([6, -2.95], 'v rising: a > 0', 15)] },
  ],
});

// ═════════════════════════ physics.force-mass ═════════════════════════
// Equal pushes on two blocks: after 1 s from rest the speed is F/m.
interface PushI { F: number; m1: number; m2: number }
function massBlock(at: V2, m: number, role: Role = 'given'): El2[] {
  const c = 3, rows = Math.ceil(m / c), s = 0.5, out: El2[] = [];
  const w = Math.min(m, c) * s;
  for (let k = 0; k < m; k++) {
    const col = k % c, row = Math.floor(k / c);
    out.push(rect(at[0] - w + col * s, at[1] + row * s, at[0] - w + (col + 1) * s, at[1] + (row + 1) * s, role, true, 1.5));
  }
  out.push(txt([at[0] - w / 2, at[1] + rows * s + 0.35], `${m} kg`, 14, role));
  return out;
}
const pushLane = (y: number, m: number, F: number): El2[] => [
  seg([-6.4, y], [-0.3, y], 'fixed', 1.5),
  ...massBlock([-0.6, y + 0.05], m),
  arr([-6.2, y + 0.3], [-0.8 - Math.min(m, 3) * 0.5, y + 0.3], 'accent', 3),
  txt([-3.4, y + 0.75], `${F} N`, 15, 'accent'),
];
const pushEqual = defineProbe<PushI, number>({
  id: 'physics.force-mass/equal-push', concept: 'physics.force-mass', pattern: 'place-point', prompt: 'Same push: how fast is block B?', difficulty: 2,
  generate: (r) => {
    const F = r.pick([6, 12]), ms = F === 6 ? [1, 2, 3, 6] : [2, 3, 4, 6];
    const [m1, m2] = r.shuffle([...ms]).slice(0, 2) as [number, number];
    return { F, m1, m2 };
  },
  scene: ({ F, m1, m2 }) => scene2([-6.8, -2.2, 13, 6.4],
    ...pushLane(3.4, m1, F), { k: 'numberline', from: 0, to: 12, step: 1, y: 3.4, role: 'fixed' },
    arr([0, 3.85], [F / m1, 3.85], 'given', 3, `${n(F / m1)} m/s`), txt([-3.6, 5.6], 'A', 20),
    ...pushLane(0, m2, F), { k: 'numberline', from: 0, to: 12, step: 1, role: 'fixed' }, txt([-3.6, 2.2], 'B', 20),
    txt([8.5, 5.6], 'speed after 1 s', 16)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ F, m2 }) => F / m2,
  reveal: ({ F, m2 }) => [truthArrow([0, 0.45], [F / m2, 0.45], `${n(F / m2)} m/s`), truthPoint([F / m2, 0])],
  hints: ({ F, m1, m2 }) => {
    const v1 = F / m1;
    return [
      [ring([-1.3, 3.9], 1.1), ring([-1.3, 0.5], 1.1)],
      [nudge([v1, -0.9], [v1 + (m2 > m1 ? -2 : 2), -0.9], m2 > m1 ? 'heavier: slower' : 'lighter: faster')],
      [m2 > m1 ? bracket(0, v1) : bracket(v1, 12)],
      [note([8.5, 1.6], `a = ${F} ÷ ${m2}`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { F, m1 }) => near(p, F / m1), hint: () => [note([8.5, 2.3], 'B has other mass', 14)] },
    { test: (p, { F, m1, m2 }) => near(p, (F / m1) * (m2 / m1)), hint: () => [note([8.5, 2.3], 'heavier: less speed', 14)] },
  ],
});

// Two forces on a puck: a = (F₁ + F₂) / m.
interface NetI { F1: V2; F2: V2; m: number }
const netA = ({ F1, F2, m }: NetI): V2 => [(F1[0] + F2[0]) / m, (F1[1] + F2[1]) / m];
const netForce = defineProbe<NetI, V2>({
  id: 'physics.force-mass/net-force', concept: 'physics.force-mass', pattern: 'place-vector', prompt: 'Draw the puck’s acceleration arrow.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const m = r.pick([2, 3]), F1: V2 = [r.int(-4, 4), r.int(-3, 3)], F2: V2 = [r.int(-4, 4), r.int(-3, 3)];
      const S = add(F1, F2);
      if (cross2(F1, F2) === 0 || norm(F1) < 2 || norm(F2) < 2) continue;
      if (S[0]! % m !== 0 || S[1]! % m !== 0 || (S[0] === 0 && S[1] === 0)) continue;
      if (Math.abs(S[0]!) > 6 || Math.abs(S[1]!) > 4) continue;
      return { F1, F2, m };
    }
  },
  scene: ({ F1, F2, m }) => scene2([-7, -4.6, 7, 4.6], GRID,
    circ([0, 0], 0.35, 'given', { fill: true }),
    arr([0, 0], F1, 'given', 2.5, 'F₁'), arr([0, 0], F2, 'given', 2.5, 'F₂'),
    txt([-5.3, 4.05], `m = ${m} kg`, 18), txt([5.0, 4.05], 'square: 1 N', 14, 'fixed')),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: netA,
  reveal: (i) => {
    const S = vv(add(i.F1, i.F2));
    return [
      arr(i.F1, S, 'fixed', 2, undefined, { dash: true }), arr([0, 0], S, 'truth', 2, 'ΣF', { dash: true }),
      truthArrow([0, 0], netA(i), 'a'), truthText([0, -4.1], `a = ΣF ÷ ${i.m}`, 16),
    ];
  },
  hints: (i) => {
    const S = vv(add(i.F1, i.F2));
    return [
      [ring([0, 0], 0.6)],
      [note([-5.3, 3.3], 'add F₁ + F₂', 15)],
      [arr(i.F1, S, 'hint', 2.5, 'F₂'), mark(S, 'ΣF')],
      [seg([0, 0], S, 'hint', 2, { dash: true }), note([-5.3, 2.6], `÷ ${i.m} kg`, 15)],
    ];
  },
  misconceptions: [
    { test: (q, i) => dist2(q, add(i.F1, i.F2)) < 0.2, hint: (i) => [note([0, -4.1], `divide by ${i.m} kg`)] },
    { test: (q, i) => dist2(q, scale(i.F1, 1 / i.m)) < 0.2 || dist2(q, scale(i.F2, 1 / i.m)) < 0.2 || dist2(q, i.F1) < 0.2 || dist2(q, i.F2) < 0.2, hint: () => [note([0, -4.1], 'both forces count')] },
  ],
});

// ═════════════════════════ physics.gravity ═════════════════════════
// A ball thrown from the ground: sketch its height across the field.
interface ThrowI { vx: number; vy: number }
const throwR = ({ vx, vy }: ThrowI) => (vx * vy) / 5;
const throwY = ({ vx, vy }: ThrowI, x: number) => { const t = x / vx; return Math.max(0, vy * t - 5 * t * t); };
const throwXs = (i: ThrowI) => xsOf(0, throwR(i), 31);
const throwTruth = (i: ThrowI) => throwXs(i).map((x) => throwY(i, x));
const throwSketch = defineProbe<ThrowI, number[]>({
  id: 'physics.gravity/throw-path', concept: 'physics.gravity', pattern: 'sketch-curve', prompt: 'Sketch the ball’s path to landing.', difficulty: 3,
  generate: (r) => ({ vx: r.pick([2, 3, 4]), vy: r.pick([6, 8, 10]) }),
  scene: (i) => scene2([-1.4, -1.1, 9.6, 6.3],
    ...ground(-1, 9.2), ...[1, 2, 3, 4, 5, 6, 7, 8].map((x) => txt([x, -0.65], String(x), 12, 'fixed')),
    ...yTicks([1, 2, 3, 4, 5].map((y) => ({ at: y, label: String(y) })), -0.6),
    seg([-0.6, 0], [-0.6, 5.6], 'fixed', 1.2),
    circ([0, 0.18], 0.18, 'given', { fill: true }),
    arr([0, 0], [i.vx * 0.3, i.vy * 0.3], 'accent', 3, 'v₀'),
    pt([throwR(i), 0], 'given', 6, 'lands'),
    txt([6.6, 5.7], `v₀ = (${i.vx}, ${i.vy}) m/s`, 17), txt([6.6, 4.9], 'g = 10 m/s² ↓', 16)),
  widget: (i) => ({ k: 'sketch', from: 0, to: throwR(i), samples: 31, yMin: 0, yMax: 6 }),
  truth: throwTruth,
  judge: sketchJudge(throwTruth, ({ vy }) => 0.1 * (vy * vy) / 20 + 0.15),
  reveal: (i) => [...plot((x) => throwY(i, x), 0, throwR(i), 'truth', 3), truthPoint([throwR(i) / 2, (i.vy * i.vy) / 20], `top ${n((i.vy * i.vy) / 20)} m`)],
  hints: (i) => {
    const R = throwR(i), H = (i.vy * i.vy) / 20;
    return [
      [ring([i.vx * 0.15, i.vy * 0.15], 0.6)],
      [nudge([R / 2, Math.min(5.6, H + 0.9)], [R / 2, Math.min(5.6, H + 0.9) - 0.8], 'g pulls down')],
      [seg([R / 2, 0], [R / 2, 5.8], 'hint', 2, { dash: true }), note([R / 2 + 1.0, 0.45], 'top: halfway', 14)],
      [...[0.2, 0.4].map((t) => mark([i.vx * t, i.vy * t - 5 * t * t])), note([6.6, 4.1], `top at ${n(i.vy / 10)} s`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p[15]! < 0.6 * ((i.vy * i.vy) / 20) && p[15]! > 0.05, hint: (i) => [note([6.6, 3.4], `rises ${n(i.vy / 10)} s first`, 14)] },
    { test: (p) => { const k = p.indexOf(Math.max(...p)); return k < 9 || k > 21; }, hint: () => [note([6.6, 3.4], 'symmetric path', 14)] },
  ],
});

// A ball rolls off a ledge: strobe dots every 0.2 s, place it at a later time.
interface LedgeI { vx: number; tq: number }
const LX = -4;
const ledgeAt = ({ vx }: LedgeI, t: number): V2 => [Number((LX + vx * t).toFixed(6)), Number((-5 * t * t).toFixed(6))];
const ledgeDrop = defineProbe<LedgeI, V2>({
  id: 'physics.gravity/ledge-strobe', concept: 'physics.gravity', pattern: 'place-point', prompt: 'Place the ball at the asked time.', difficulty: 3,
  generate: (r) => ({ vx: r.pick([2, 3, 4]), tq: r.pick([0.8, 1]) }),
  scene: (i) => scene2([-5.8, -6.4, 5.8, 1.5],
    rect(-5.8, -6.2, LX, 0, 'fixed', true, 1.5), ...ground(-5.8, 5.6, -6.2),
    ...[-1, -2, -3, -4, -5].map((y) => txt([-5.3, y], `${y} m`, 12, 'fixed')),
    ...[0, 0.2, 0.4].map((t) => pt(ledgeAt(i, t), 'given', 7)),
    ...[0.2, 0.4].map((t) => txt([ledgeAt(i, t)[0] + 0.55, ledgeAt(i, t)[1] - 0.05], `${t} s`, 12, 'fixed')),
    arr(ledgeAt(i, 0), [LX + i.vx * 0.3, 0], 'accent', 2.5, `${i.vx} m/s`),
    txt([2.9, 0.95], `t = ${n(i.tq)} s ?`, 22, 'accent'), txt([2.9, 0.15], 'g = 10 m/s²', 15)),
  widget: () => ({ k: 'point', start: [LX + 0.6, 0.9], snap: 0.1 }),
  truth: (i) => ledgeAt(i, i.tq),
  tolerance: 0.2,
  reveal: (i) => [
    ...[0.6, 0.8, 1].filter((t) => t <= i.tq + 1e-9).map((t) => pt(ledgeAt(i, t), 'truth', 4)),
    ...plot((x) => -5 * ((x - LX) / i.vx) ** 2, LX, ledgeAt(i, i.tq)[0], 'truth', 1.5, { dash: true }),
    truthPoint(ledgeAt(i, i.tq), `${n(i.tq)} s`),
  ],
  hints: (i) => {
    const p = ledgeAt(i, i.tq);
    return [
      [ring(ledgeAt(i, 0.2), 0.4), ring(ledgeAt(i, 0.4), 0.4)],
      [nudge([LX, 0.6], [LX + 1.4, 0.6], 'steady sideways'), nudge([LX - 0.4, -1], [LX - 0.4, -2.2], 'faster down')],
      [...[0.6, 0.8, 1].filter((t) => t <= i.tq + 1e-9).map((t) => mark([LX + i.vx * t, 0.5])), seg([p[0], 0.5], [p[0], -6], 'hint', 1.5, { dash: true })],
      [mark(ledgeAt(i, 0.6), '0.6 s'), note([2.9, -0.6], 'drop = 5 t²', 15)],
    ];
  },
  misconceptions: [
    { test: (q, i) => Math.abs(q[1] - (-0.8 - 3 * (i.tq - 0.4))) < 0.25, hint: () => [note([2.9, -1.3], 'it speeds up', 15)] },
    { test: (q) => Math.abs(q[0] - LX) < 0.3, hint: () => [note([2.9, -1.3], 'still moves sideways', 14)] },
  ],
});

// ═════════════════════════ physics.momentum ═════════════════════════
// Two carts collide and stick: total m·v is unchanged.
interface StickI { mA: number; mB: number; vA: number; vB: number }
const stickV = ({ mA, mB, vA, vB }: StickI) => (mA * vA + mB * vB) / (mA + mB);
function cart(cx: number, y: number, m: number, role: Role, label: string): El2[] {
  const w = 0.6 + 0.35 * m;
  return [rect(cx - w / 2, y + 0.2, cx + w / 2, y + 0.95, role, true, 2), circ([cx - w / 3, y + 0.12], 0.12, role), circ([cx + w / 3, y + 0.12], 0.12, role), txt([cx, y + 0.58], label, 13, role)];
}
const momStick = defineProbe<StickI, number>({
  id: 'physics.momentum/stick-together', concept: 'physics.momentum', pattern: 'place-point', prompt: 'They stick. Where is the final velocity?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { mA: r.int(1, 4), mB: r.int(1, 4), vA: r.int(1, 6), vB: r.int(-4, 0) };
      const v = stickV(i);
      if (Number.isInteger(v * 2) && v !== i.vA && v !== 6 && !(i.mA === i.mB && i.vB === 0 && r() < 0.5)) return i;
    }
  },
  scene: (i) => scene2([-6.8, -2.2, 6.8, 5.2],
    { k: 'numberline', from: -6, to: 6, step: 1, role: 'fixed' }, txt([0, -1.55], 'velocity (m/s)', 13, 'fixed'),
    seg([-6.6, 2], [6.6, 2], 'fixed', 1.5),
    ...cart(-3.5, 2, i.mA, 'given', `${i.mA} kg`), ...cart(2.5, 2, i.mB, 'accent', `${i.mB} kg`),
    i.vA !== 0 && arr([-3.5, 3.3], [-3.5 + 0.45 * i.vA, 3.3], 'given', 3, `${i.vA} m/s`),
    i.vB !== 0 ? arr([2.5, 3.3], [2.5 + 0.45 * i.vB, 3.3], 'accent', 3, `${i.vB} m/s`) : txt([2.5, 3.4], 'at rest', 14, 'accent'),
    pt([i.vA, 0], 'given', 7, 'A'), pt([i.vB, 0], 'accent', 7, 'B'),
    txt([0, 4.7], 'they stick together', 17)),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 0.5, start: 6, display: 'numberline' }),
  truth: stickV,
  reveal: (i) => [truthPoint([stickV(i), 0], n(stickV(i))), truthText([0, 1.1], `${i.mA * i.vA + i.mB * i.vB} ÷ ${i.mA + i.mB} = ${n(stickV(i))}`, 16)],
  hints: (i) => [
    [ring([-3.5, 2.6], 1.1), ring([2.5, 2.6], 1.1)],
    [note([0, 1.15], 'total m·v stays', 15)],
    [bracket(Math.min(i.vA, i.vB), Math.max(i.vA, i.vB))],
    [note([0, -2.0], `p = ${i.mA * i.vA} + (${i.mB * i.vB})`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.mA !== i.mB && near(p, (i.vA + i.vB) / 2), hint: () => [note([4.3, 4.0], 'heavier counts more', 14)] },
    { test: (p, i) => i.vB !== 0 && near(p, (i.mA * i.vA - i.mB * i.vB) / (i.mA + i.mB)), hint: () => [note([4.3, 4.0], 'B moves left', 14)] },
  ],
});

// A push F for Δt changes momentum: p₂ = p₁ + F Δt.
interface ImpI { p1: V2; F: V2; dt: number }
const impP2 = ({ p1, F, dt }: ImpI): V2 => [p1[0] + F[0] * dt, p1[1] + F[1] * dt];
const momImpulse = defineProbe<ImpI, V2>({
  id: 'physics.momentum/push-changes-p', concept: 'physics.momentum', pattern: 'place-vector', prompt: 'Draw the momentum after the push.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const dt = r.pick([1, 2]), p1: V2 = [r.int(-4, 4), r.int(-3, 3)], F: V2 = [r.int(-2, 2), r.int(-2, 2)];
      const p2 = impP2({ p1, F, dt });
      if (norm(p1) < 2 || norm(F) === 0 || cross2(p1, F) === 0 || Math.abs(p2[0]) > 5 || Math.abs(p2[1]) > 3.5 || norm(p2) < 1) continue;
      return { p1, F, dt };
    }
  },
  scene: (i) => scene2([-7, -4.6, 7, 4.6], GRID,
    circ([0, 0], 0.3, 'given', { fill: true }),
    arr([0, 0], i.p1, 'given', 3.5, 'p'), arr([0, 0], i.F, 'given', 2, 'F', { dash: true }),
    txt([-4.8, 4.05], `push for ${i.dt} s`, 17), txt([4.8, 4.05], 'p in kg·m/s', 14, 'fixed')),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: impP2,
  reveal: (i) => [truthArrow([0, 0], impP2(i), 'p after'), truthText([0, -4.1], 'p + F Δt', 16)],
  hints: (i) => [
    [ring(i.F, 0.45)],
    [note([-4.8, 3.3], 'Δp = F Δt', 16)],
    [arr([0, 0], vv(scale(i.F, i.dt)), 'hint', 2.5, 'F Δt')],
    [arr(i.p1, impP2(i), 'hint', 2.5), note([i.p1[0], i.p1[1] + 0.5], 'add to p', 14)],
  ],
  misconceptions: [
    { test: (q, i) => i.dt !== 1 && dist2(q, add(i.p1, i.F)) < 0.2, hint: (i) => [note([0, -4.1], `F acts ${i.dt} s`)] },
    { test: (q, i) => dist2(q, scale(i.F, i.dt)) < 0.2, hint: () => [note([0, -4.1], 'start from old p')] },
    { test: (q, i) => dist2(q, sub(i.p1, scale(i.F, i.dt))) < 0.2, hint: () => [note([0, -4.1], 'push adds to p')] },
  ],
});

// ═════════════════════════ physics.torque ═════════════════════════
// Same-size pushes on a door (top view): far out and square-on turns it most.
interface DoorPush { d: number; deg: number }
interface DoorI { opts: DoorPush[]; answer: number }
const doorTau = (o: DoorPush) => o.d * Math.sin(o.deg * DEG);
const DOOR_CANDS: DoorPush[] = [
  { d: 4, deg: 90 }, { d: 4, deg: 30 }, { d: 2, deg: 90 }, { d: 4, deg: 0 }, { d: 3, deg: 45 }, { d: 1, deg: 90 },
  { d: 2, deg: 45 }, { d: 3, deg: 90 }, { d: 4, deg: 45 }, { d: 1, deg: 45 }, { d: 2, deg: 0 }, { d: 3, deg: 30 },
];
function doorPic(o: DoorPush | null, big = false): Scene2 {
  const els: El2[] = [
    rect(-0.6, -0.5, 0, 0.5, 'fixed', true, 1.5), seg([0, 0], [4.3, 0], 'given', big ? 7 : 6), pt([0, 0], 'fixed', 5),
    ...[1, 2, 3, 4].map((d) => seg([d, 0.12], [d, 0.32], 'fixed', 1.5)),
  ];
  if (o) {
    const F: V2 = [-Math.cos(o.deg * DEG), Math.sin(o.deg * DEG)], tail: V2 = [o.d - 1.6 * F[0], -1.6 * F[1] - 0.12];
    els.push(arr(o.deg === 0 ? [o.d + 1.7, 0.25] : tail, o.deg === 0 ? [o.d + 0.1, 0.25] : [o.d, -0.12], 'accent', 3.5));
  }
  return scene2(big ? [-2, -2.4, 6.4, 2.4] : [-1, -1.9, 6.3, 1.2], ...els);
}
const doorChoice = defineProbe<DoorI, number>({
  id: 'physics.torque/door-push', concept: 'physics.torque', pattern: 'pick-picture', prompt: 'Same push size. Which turns the door fastest?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const pick = r.shuffle([...DOOR_CANDS]).slice(0, 4), taus = pick.map(doorTau), mx = Math.max(...taus);
      const sorted = [...taus].sort((a, b) => b - a);
      if (sorted[0]! - sorted[1]! < 0.4) continue;
      if (!pick.some((o) => o.deg !== 90) || !pick.some((o) => o.d < pick[taus.indexOf(mx)]!.d)) continue;
      if (new Set(pick.map((o) => o.deg)).size < 3 || new Set(pick.map((o) => o.d)).size < 3) continue;
      return { opts: pick, answer: taus.indexOf(mx) };
    }
  },
  scene: () => {
    const sc = doorPic(null, true);
    return { ...sc, els: [...sc.els, txt([-1.1, 0.95], 'hinge', 15, 'fixed'), txt([2.2, 0.55], 'door, from above', 15), txt([2.2, -1.6], 'all pushes equal', 16)] };
  },
  widget: (i) => ({ k: 'choice', options: i.opts.map((o) => doorPic(o)) }),
  truth: (i) => i.answer,
  reveal: (i) => {
    const o = i.opts[i.answer]!;
    return [arr([o.d, -1.6], [o.d, -0.1], 'truth', 3.5), truthText([2.2, 1.6], 'far and square', 17)];
  },
  hints: () => [
    [ring([0, 0], 0.5), note([0, -0.95], 'turns about here', 14)],
    [nudge([1.2, 0.95], [3.8, 0.95], 'farther turns more')],
    [note([4.6, -1.0], 'along door: zero', 14)],
    [seg([0, 0], [4, 0], 'hint', 4), note([2.2, 1.6], 'τ = r × F⊥', 17)],
  ],
  misconceptions: optMis<DoorI>(4, (i, k) => {
    const o = i.opts[k]!, best = i.opts[i.answer]!;
    return [note([2.2, -2.15], o.deg === 0 ? 'aimed at hinge' : o.d < best.d ? 'push farther out' : 'push square on', 15)];
  }),
});

// Torque of a force on a bar: τ = r × F (counter-clockwise positive).
interface WrenchI { r: V2; F: V2 }
const wrenchTau = ({ r, F }: WrenchI) => cross2(r, F);
const torqueValue = defineProbe<WrenchI, number>({
  id: 'physics.torque/bar-torque', concept: 'physics.torque', pattern: 'set-value', prompt: 'Set the torque about the pivot.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const rr: V2 = [r.int(-4, 4), r.int(-3, 3)], F: V2 = [r.int(-3, 3), r.int(-3, 3)];
      const t = cross2(rr, F), tip = add(rr, F);
      if (norm(rr) < 2 || norm(F) < 1 || t === 0 || Math.abs(t) > 11 || Math.abs(tip[0]!) > 5.5 || Math.abs(tip[1]!) > 3.6) continue;
      if (Math.abs(dot(rr, F)) === Math.abs(t)) continue; // keep r·F and r×F apart
      return { r: rr, F };
    }
  },
  scene: ({ r, F }) => scene2([-6.6, -4.3, 6.6, 4.3], GRID,
    seg([0, 0], r, 'given', 7), circ([0, 0], 0.22, 'fixed', { fill: true }),
    arr(r, vv(add(r, F)), 'accent', 3.5, 'F'), txt([r[0] / 2 + 0.35, r[1] / 2 + 0.4], 'r', 16),
    txt([-4.6, 3.75], '+ = ↺ (N·m)', 17), txt([4.6, 3.75], 'square: 1 m, 1 N', 13, 'fixed')),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: -12, display: 'slider' }),
  truth: wrenchTau,
  reveal: (i) => [...spinArrow([0, 0], 1.1, 0.3, wrenchTau(i) > 0 ? 2.2 : -1.6, 'truth'), truthText([0, -3.75], `τ = ${n(wrenchTau(i))} N·m`, 20)],
  hints: (i) => {
    const t = wrenchTau(i), u = normalize(i.r), Fperp = dot(i.F, [-u[1]!, u[0]!]);
    return [
      [ring([0, 0], 0.4), ring(i.r, 0.4)],
      [...spinArrow([0, 0], 1.0, 0.3, t > 0 ? 2.2 : -1.6, 'hint'), note([-4.6, 3.0], t > 0 ? 'turns ↺: τ > 0' : 'turns ↻: τ < 0', 15)],
      [note([-4.6, 2.3], `|τ| ≤ |r||F| = ${n(norm(i.r) * norm(i.F), 1)}`, 14)],
      [arr(i.r, vv(add(i.r, scale([-u[1]!, u[0]!], Fperp))), 'hint', 2.5, 'F⊥'), note([-4.6, 1.6], `${i.r[0]}·${i.F[1]} − ${i.r[1]}·${i.F[0]}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, -wrenchTau(i)), hint: () => [note([4.6, -3.75], 'wrong turn way', 14)] },
    { test: (p, i) => near(p, dot(i.r, i.F)), hint: () => [note([4.6, -3.75], 'sideways part only', 14)] },
  ],
});

// ═════════════════════════ physics.work ═════════════════════════
// A slanted rope: only the part along the floor drags the box.
interface RopeI { T: number; dir: V2; lab: string }
const ROPES: RopeI[] = [
  { T: 5, dir: [0.8, 0.6], lab: '37°' }, { T: 10, dir: [0.8, 0.6], lab: '37°' }, { T: 5, dir: [0.6, 0.8], lab: '53°' },
  { T: 4, dir: [0.5, Math.sqrt(3) / 2], lab: '60°' }, { T: 6, dir: [0.5, Math.sqrt(3) / 2], lab: '60°' }, { T: 8, dir: [0.5, Math.sqrt(3) / 2], lab: '60°' },
];
const ropeUseful = defineProbe<{ k: number }, number>({
  id: 'physics.work/useful-pull', concept: 'physics.work', pattern: 'place-point', prompt: 'How much of the pull drags the box?', difficulty: 2,
  generate: (r) => ({ k: r.int(0, ROPES.length - 1) }),
  scene: ({ k }) => {
    const R = ROPES[k]!, tip: V2 = [R.T * R.dir[0], R.T * R.dir[1]];
    return scene2([-3.4, -2.3, 10.8, 7.6], GRID,
      ...block([-1.3, 0], 2.4, 1.6, 'given', 'box'), arr([-2.4, 2.1], [-0.6, 2.1], 'fixed', 2, 'moves'),
      { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' },
      arr([0, 0], tip, 'given', 3.5), txt([tip[0] - 1.3, tip[1] + 0.2], `T = ${R.T} N`, 16),
      { k: 'arc', c: [0, 0], r: 1.1, a0: 0, a1: Math.atan2(R.dir[1], R.dir[0]), role: 'fixed', label: R.lab },
      txt([7.5, 7.0], 'square: 1 N', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ k }) => Number((ROPES[k]!.T * ROPES[k]!.dir[0]).toFixed(6)),
  reveal: ({ k }) => {
    const R = ROPES[k]!, tip: V2 = [R.T * R.dir[0], R.T * R.dir[1]];
    return [seg(tip, [tip[0], 0], 'truth', 2, { dash: true }), truthArrow([0, 0.05], [tip[0], 0.05], 'useful'), truthPoint([tip[0], 0], n(tip[0]))];
  },
  hints: ({ k }) => {
    const R = ROPES[k]!, tip: V2 = [R.T * R.dir[0], R.T * R.dir[1]];
    return [
      [ring(tip, 0.5)],
      [nudge([0, -1.2], [2.2, -1.2], 'along the floor')],
      [bracket(0, R.T, 0)],
      [seg(tip, [tip[0], 0], 'hint', 2.5, { dash: true }), note([tip[0] + 1.3, tip[1] / 2], 'drop straight down', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => near(p, ROPES[k]!.T), hint: () => [note([5, -1.6], 'floor part only', 14)] },
    { test: (p, { k }) => Math.abs(p - ROPES[k]!.T * ROPES[k]!.dir[1]) < 0.3, hint: () => [note([5, -1.6], 'that part lifts', 14)] },
  ],
});

// Work as area under F(x): a force that changes along the way.
interface AreaI { F: number[] }
const AX = 2, AY = 1.4;
const areaW = ({ F }: AreaI) => [0, 1, 2].reduce((s, k) => s + (F[k]! + F[k + 1]!), 0); // each piece is 2 m wide
const workArea = defineProbe<AreaI, number>({
  id: 'physics.work/area-under-force', concept: 'physics.work', pattern: 'set-value', prompt: 'How much work does the force do?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const F = [r.int(0, 4), r.int(0, 4), r.int(0, 4), r.int(0, 4)];
      if (Math.max(...F) >= 2 && new Set(F).size >= 3 && areaW({ F }) >= 4) return { F };
    }
  },
  scene: ({ F }) => scene2([-1.6, -1.3, 13.6, 7.2],
    ...[1, 2, 3, 4].map((y) => seg([0, y * AY], [12, y * AY], 'fixed', 0.8, { opacity: 0.45 })),
    ...[1, 2, 3, 4, 5].map((x) => seg([x * AX, 0], [x * AX, 4 * AY], 'fixed', 0.8, { opacity: 0.3 })),
    ...plotAxes(12.2, 0, 0, 6.6, 'x (m)', 'F (N)', [1, 2, 3, 4, 5, 6].map((x) => ({ at: x * AX, label: String(x) }))),
    ...yTicks([1, 2, 3, 4].map((y) => ({ at: y * AY, label: String(y) }))),
    poly([[0, 0], ...F.map((f, k): V2 => [2 * k * AX, f * AY]), [12, 0]], 'accent', 0, { closed: true, fill: true, opacity: 0.6 }),
    poly(F.map((f, k): V2 => [2 * k * AX, f * AY]), 'given', 3),
    txt([9.5, 6.6], 'W = ? J', 20, 'accent')),
  widget: () => ({ k: 'value', min: 0, max: 24, step: 1, start: 0, display: 'slider' }),
  truth: areaW,
  reveal: (i) => [
    ...[0, 1, 2].map((k) => truthText([(2 * k + 1) * AX, 0.45], `${i.F[k]! + i.F[k + 1]!} J`, 15)),
    truthText([9.5, 5.8], `W = ${areaW(i)} J`, 20),
  ],
  hints: ({ F }) => [
    [poly([[0, 0], ...F.map((f, k): V2 => [2 * k * AX, f * AY]), [12, 0]], 'hint', 2.5, { closed: true })],
    [note([9.5, 5.9], 'W = area under F', 15)],
    [note([9.5, 5.2], `between ${6 * Math.min(...F)} and ${6 * Math.max(...F)}`, 15)],
    [seg([2 * AX, 0], [2 * AX, F[1]! * AY], 'hint', 2, { dash: true }), note([AX, Math.max(F[0]!, F[1]!) * AY + 0.45], `${F[0]! + F[1]!} J`, 15)],
  ],
  misconceptions: [
    { test: (p, { F }) => p === 6 * F[3]! || p === 6 * Math.max(...F), hint: () => [note([9.5, 4.5], 'F changes along', 15)] },
    { test: (p, { F }) => p === F[0]! + F[1]! + F[2]! + F[3]!, hint: () => [note([9.5, 4.5], 'each piece: 2 m', 15)] },
  ],
});

// ═════════════════════════ physics.power ═════════════════════════
// Power = F · v: positive when the force helps the motion, negative when it brakes.
interface PowI { F: V2; v: V2 }
const powerOf = ({ F, v }: PowI) => dot(F, v);
const powerDot = defineProbe<PowI, number>({
  id: 'physics.power/force-dot-velocity', concept: 'physics.power', pattern: 'set-value', prompt: 'Set the power the force delivers.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const F: V2 = [r.int(-3, 3), r.int(-3, 3)], v: V2 = [r.int(-3, 3), r.int(-3, 3)];
      const P = dot(F, v);
      if (norm(F) < 1.5 || norm(v) < 1.5 || Math.abs(P) > 11 || Math.abs(P) === Math.round(norm(F) * norm(v))) continue;
      if (P === 0 && r() < 0.8) continue;
      return { F, v };
    }
  },
  scene: ({ F, v }) => scene2([-6.6, -4.3, 6.6, 4.3], GRID,
    rect(-0.35, -0.35, 0.35, 0.35, 'given', true, 2),
    arr([0, 0], v, 'given', 3, 'v (m/s)'), arr([0, 0], F, 'accent', 3.5, 'F (N)'),
    txt([-4.6, 3.75], 'P = ? W', 20, 'accent'), txt([4.6, 3.75], 'square: 1 unit', 13, 'fixed')),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: -12, display: 'slider' }),
  truth: powerOf,
  reveal: (i) => {
    const u = normalize(i.v), along = dot(i.F, u);
    return [arr([0, 0], vv(scale(u, along)), 'truth', 3, 'F along v'), truthText([-4.6, -3.75], `P = ${n(powerOf(i))} W`, 20)];
  },
  hints: (i) => {
    const P = powerOf(i), u = normalize(i.v), along = dot(i.F, u), foot = vv(scale(u, along));
    const a0 = Math.atan2(i.v[1], i.v[0]), a1 = Math.atan2(i.F[1], i.F[0]);
    return [
      [{ k: 'arc', c: [0, 0], r: 0.9, a0, a1: a0 + wrap(a1 - a0), role: 'hint' }],
      [note([-4.6, 3.0], P > 0 ? 'helps: P > 0' : P < 0 ? 'brakes: P < 0' : 'square: P = 0', 15)],
      [note([-4.6, 2.3], `|P| ≤ ${n(norm(i.F) * norm(i.v), 1)}`, 15)],
      [seg(i.F, foot, 'hint', 2, { dash: true }), seg([-u[0]! * 4, -u[1]! * 4], [u[0]! * 4, u[1]! * 4], 'hint', 1.5, { dash: true }), mark(foot, 'F along v')],
    ];
  },
  misconceptions: [
    { test: (p, i) => powerOf(i) !== 0 && near(p, -powerOf(i)), hint: () => [note([4.6, -3.75], 'braking: P < 0', 15)] },
    { test: (p, i) => near(p, Math.round(norm(i.F) * norm(i.v))), hint: () => [note([4.6, -3.75], 'only F along v', 15)] },
  ],
});

// Three lifts: power is work per second.
interface Lift { m: number; h: number; t: number }
interface LiftI { lifts: Lift[] }
const liftP = (l: Lift) => (10 * l.m * l.h) / l.t;
const liftOrder = defineProbe<LiftI, number[]>({
  id: 'physics.power/order-lifts', concept: 'physics.power', pattern: 'order-steps', prompt: 'Order the lifts by power, least first.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const lifts = [0, 1, 2].map((): Lift => ({ m: r.pick([10, 20, 30, 40]), h: r.pick([2, 3, 4, 6]), t: r.pick([2, 4, 5, 8, 10]) }));
      const P = lifts.map(liftP), W = lifts.map((l) => l.m * l.h), T = lifts.map((l) => l.t);
      if (new Set(P).size < 3 || new Set(W).size < 3) continue;
      const ord = (xs: number[]) => [0, 1, 2].sort((a, b) => xs[a]! - xs[b]!).join();
      if (ord(P) === ord(W) || ord(P) === ord(T.map((t) => -t)) || ord(P) === '0,1,2') continue;
      return { lifts };
    }
  },
  scene: ({ lifts }) => scene2([-6.6, -2.4, 6.6, 6.6],
    ...ground(-6.4, 6.4),
    ...lifts.flatMap((l, k): El2[] => {
      const x = -4.2 + 4.2 * k, y = l.h * 0.75, s = 0.45 + l.m / 80;
      return [
        seg([x - 0.9, 0], [x - 0.9, y + s], 'fixed', 1.2), arr([x - 0.9, 0.2], [x - 0.9, y], 'fixed', 1.5),
        rect(x - s / 2, y, x + s / 2, y + s, 'given', true, 2),
        txt([x + 0.95, y + s / 2], `${l.m} kg`, 13), txt([x - 1.55, y / 2], `${l.h} m`, 13, 'fixed'),
        txt([x, -0.7], `in ${l.t} s`, 15), txt([x, -1.6], LET[k]!, 22, 'accent'),
      ];
    })),
  widget: () => ({ k: 'order', tiles: ['A', 'B', 'C'] }),
  truth: ({ lifts }) => [0, 1, 2].sort((a, b) => liftP(lifts[a]!) - liftP(lifts[b]!)),
  reveal: ({ lifts }) => lifts.map((l, k) => truthText([-4.2 + 4.2 * k, 6.0], `${n(liftP(l))} W`, 18)),
  hints: ({ lifts }) => {
    const W = lifts.map((l) => 10 * l.m * l.h), lo = [0, 1, 2].sort((a, b) => liftP(lifts[a]!) - liftP(lifts[b]!))[0]!;
    return [
      [...[0, 1, 2].map((k) => ring([-4.2 + 4.2 * k, -0.7], 0.6))],
      [note([-3.6, 6.1], 'P = work ÷ time', 16)],
      [note([-4.2 + 4.2 * lo, 5.3], 'least', 15)],
      W.map((w, k) => note([-4.2 + 4.2 * k, 4.6], `W = ${w} J`, 14)),
    ];
  },
  misconceptions: [
    { test: (p, { lifts }) => p.join() === [0, 1, 2].sort((a, b) => lifts[a]!.m * lifts[a]!.h - lifts[b]!.m * lifts[b]!.h).join(), hint: () => [note([4.2, 6.1], 'per second counts', 15)] },
    { test: (p, { lifts }) => p.join() === [0, 1, 2].sort((a, b) => lifts[b]!.t - lifts[a]!.t).join(), hint: () => [note([4.2, 6.1], 'height counts too', 15)] },
  ],
});

// ═════════════════════════ physics.kinetic-energy ═════════════════════════
// Change the speed of the same cart: the energy bar grows with v².
interface KeI { E1: number; v1: number; k: number }
const KE_CASES: KeI[] = [
  ...[1, 2, 3, 4].map((E1) => ({ E1, v1: 2, k: 2 })), ...[1, 2, 3, 4].map((E1) => ({ E1, v1: 1, k: 2 })),
  { E1: 1, v1: 1, k: 3 }, { E1: 1, v1: 2, k: 3 },
  ...[4, 8, 12, 16].map((E1) => ({ E1, v1: 4, k: 0.5 })), { E1: 4, v1: 2, k: 1.5 },
];
const keSpeed = defineProbe<KeI, number>({
  id: 'physics.kinetic-energy/change-speed', concept: 'physics.kinetic-energy', pattern: 'place-point', prompt: 'New speed: where does the energy bar end?', difficulty: 2,
  generate: (r) => r.pick(KE_CASES),
  scene: ({ E1, v1, k }) => scene2([-6.2, -2.2, 17, 5.4],
    ...cart(-3.6, 2.6, 2, 'given', ''), arr([-3.6, 4.05], [-3.6 + 0.35 * v1, 4.05], 'given', 3, `${n(v1)} m/s`),
    seg([0, -0.2], [0, 3.7], 'fixed', 1.5), hbar(0, E1, 3.2, 0.45, 'given'), txt([E1 + 1.1, 3.2], `${E1} J`, 16),
    seg([E1, 0.1], [E1, 2.95], 'fixed', 1, { dash: true }),
    ...cart(-3.6, -0.4, 2, 'given', ''), arr([-3.6, 1.05], [-3.6 + 0.35 * v1 * k, 1.05], 'given', 3, `${n(v1 * k)} m/s`), txt([-1.2, -0.75], 'KE = ?', 15, 'accent'),
    { k: 'numberline', from: 0, to: 16, step: 1, role: 'fixed' }, txt([8, -1.55], 'kinetic energy (J)', 13, 'fixed'),
    txt([8, 4.85], 'same cart', 16)),
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ E1, k }) => E1 * k * k,
  reveal: ({ E1, k }) => [hbar(0, E1 * k * k, 0.5, 0.5, 'truth'), truthText([E1 * k * k + 1.2, 1.15], `${n(E1 * k * k)} J`, 16)],
  hints: ({ E1, v1, k }) => [
    [ring([-3.6 + 0.35 * v1, 4.05], 0.5), ring([-3.6 + 0.35 * v1 * k, 1.05], 0.5)],
    [note([8, 2.0], 'KE ∝ v²', 18)],
    [k > 1 ? bracket(E1 * k, 16) : bracket(0, E1 * k)],
    [note([12, 2.0], `speed × ${n(k)}`, 15), note([12, 1.3], `${n(k)} × ${n(k)} = ?`, 15)],
  ],
  misconceptions: [
    { test: (p, { E1, k }) => near(p, E1 * k), hint: () => [note([12, 4.4], 'v is squared', 15)] },
    { test: (p, { E1 }) => near(p, E1), hint: () => [note([12, 4.4], 'faster, more KE', 15)] },
  ],
});

// Read the speed from the energy: KE = ½ m v².
interface KvI { m: number; E: number }
const KV_CASES: KvI[] = [{ m: 2, E: 9 }, { m: 2, E: 16 }, { m: 2, E: 25 }, { m: 4, E: 8 }, { m: 1, E: 8 }, { m: 2, E: 4 }, { m: 1, E: 18 }, { m: 4, E: 32 }, { m: 2, E: 36 }, { m: 8, E: 16 }, { m: 2, E: 49 }, { m: 1, E: 32 }, { m: 4, E: 50 }];
const kvV = ({ m, E }: KvI) => Math.sqrt((2 * E) / m);
const keFromEnergy = defineProbe<KvI, number>({
  id: 'physics.kinetic-energy/speed-from-energy', concept: 'physics.kinetic-energy', pattern: 'place-point', prompt: 'How fast is the cart moving?', difficulty: 3,
  generate: (r) => r.pick(KV_CASES),
  scene: ({ m, E }) => scene2([-1.2, -2.2, 11.2, 5.6],
    { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' }, txt([5, -1.55], 'speed (m/s)', 13, 'fixed'),
    seg([-1, 1.6], [11, 1.6], 'fixed', 1.5), ...cart(1.5, 1.6, Math.min(4, m), 'given', `${m} kg`),
    arr([2.8, 2.25], [4.2, 2.25], 'accent', 3, 'v = ?'),
    hbar(5.5, E / 10, 4.6, 0.55, 'accent'), txt([5.5 + E / 10 + 1.2, 4.6], `KE ${E} J`, 16), txt([2.2, 4.6], 'energy', 15, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'numberline' }),
  truth: kvV,
  reveal: (i) => [truthPoint([kvV(i), 0], `${n(kvV(i))} m/s`), truthText([7.5, 3.3], `½·${i.m}·${n(kvV(i))}² = ${i.E}`, 17)],
  hints: (i) => [
    [ring([5.5 + i.E / 20, 4.6], 0.8)],
    [note([7.5, 3.3], 'KE = ½ m v²', 17)],
    [bracket(Math.floor(kvV(i)) - 1, Math.ceil(kvV(i)) + 1)],
    [note([7.5, 2.6], `v² = ${(2 * i.E) / i.m}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, (2 * i.E) / i.m), hint: () => [note([7.5, 2.6], 'square root it', 14)] },
    { test: (p, i) => near(p, Math.sqrt(i.E / i.m)) || near(p, i.E / i.m), hint: () => [note([7.5, 2.6], 'keep the ½', 15)] },
  ],
});

// ═════════════════════════ physics.potential-energy ═════════════════════════
// A ball on a curved slope: stored energy grows with height, not distance along the slope.
interface PeI { c: number; h1: number; h2: number }
const PE_TOP = 6.5;
const peX = (h: number) => -8 + 6.5 * Math.sqrt(h / PE_TOP);
/** Ball centre resting on the curve y = PE_TOP((x + 8)/6.5)² at height h. */
const peBall = (h: number): V2 => { const x = peX(h), m = (2 * (x + 8)) / 6.5, d = Math.hypot(m, 1); return [x - (0.3 * m) / d, h + 0.3 / d]; };
const peSlope = defineProbe<PeI, number>({
  id: 'physics.potential-energy/slope-bar', concept: 'physics.potential-energy', pattern: 'place-point', prompt: 'Ball B: where does its energy bar end?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const c = r.pick([1, 2]), h1 = r.int(1, 6), h2 = r.int(1, 6);
      if (h1 !== h2 && c * h2 <= 12 && c * h1 <= 12 && h2 !== 2 * h1) return { c, h1, h2 };
    }
  },
  scene: ({ c, h1, h2 }) => scene2([-9.4, -2.2, 13.2, 7.3],
    ...ground(-9.2, -1.2, 0),
    ...plot((x) => PE_TOP * ((x + 8) / 6.5) ** 2, -8, -1.5, 'given', 3),
    seg([-9, 0], [-9, 6.5], 'fixed', 1.2), ...[1, 2, 3, 4, 5, 6].flatMap((y): El2[] => [seg([-9.1, y], [-8.9, y], 'fixed', 1.2), txt([-8.6, y], `${y}`, 11, 'fixed')]),
    seg([-9, h1], [peX(h1), h1], 'fixed', 1, { dash: true }), seg([-9, h2], [peX(h2), h2], 'fixed', 1, { dash: true }),
    circ(peBall(h1), 0.3, 'given', { fill: true }), txt([peBall(h1)[0] - 0.75, peBall(h1)[1] + 0.35], 'A', 16),
    circ(peBall(h2), 0.3, 'accent', { fill: true }), txt([peBall(h2)[0] - 0.75, peBall(h2)[1] + 0.35], 'B', 16, 'accent'),
    hbar(0, c * h1, 2.4, 0.6, 'given'), txt([-0.8, 2.4], 'A', 16), txt([c * h1 + 1.0, 2.4], `${c * h1} J`, 15),
    { k: 'numberline', from: 0, to: 12, step: 1, role: 'fixed' }, txt([-0.8, 0.45], 'B', 16, 'accent'),
    txt([6, -1.55], 'stored energy (J)', 13, 'fixed'), txt([-8.3, 7.0], 'height (m)', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ c, h2 }) => c * h2,
  reveal: ({ c, h2 }) => [hbar(0, c * h2, 0.55, 0.45, 'truth'), truthText([c * h2 + 1.0, 1.1], `${c * h2} J`, 16)],
  hints: ({ c, h1, h2 }) => [
    [ring(peBall(h1), 0.6), ring(peBall(h2), 0.6)],
    [note([6, 4.8], 'PE ∝ height', 17)],
    [h2 > h1 ? bracket(c * h1, 12) : bracket(0, c * h1)],
    [note([6, 4.1], `${c * h1} J for ${h1} m`, 15), seg([-9, h2], [peX(h2), h2], 'hint', 1.5, { dash: true })],
  ],
  misconceptions: [
    { test: (p, { c, h1 }) => near(p, c * h1), hint: () => [note([10, 4.8], 'B sits elsewhere', 15)] },
  ],
});

// Four balls on hilly ground: order by stored energy m g h.
interface HillI { m: number[]; h: number[] }
const HILL_X = [-6, -2, 2, 6];
const hillY = ({ h }: HillI) => (x: number) => {
  const xs = [-8.5, ...HILL_X, 8.5], ys = [0, ...h, 0];
  const k = clamp(xs.findIndex((a, j) => x >= a && x <= xs[j + 1]!), 0, xs.length - 2), t = (x - xs[k]!) / (xs[k + 1]! - xs[k]!);
  return ys[k]! + (ys[k + 1]! - ys[k]!) * (1 - Math.cos(PI * t)) / 2;
};
const peOrder = defineProbe<HillI, number[]>({
  id: 'physics.potential-energy/order-balls', concept: 'physics.potential-energy', pattern: 'order-steps', prompt: 'Order by stored energy, least first.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const m = [0, 1, 2, 3].map(() => r.int(1, 3)), h = [0, 1, 2, 3].map(() => r.int(1, 5));
      const pe = m.map((x, k) => x * h[k]!);
      const ord = (xs: number[]) => [0, 1, 2, 3].sort((a, b) => xs[a]! - xs[b]!).join();
      if (new Set(pe).size < 4 || new Set(h).size < 3 || ord(pe) === ord(h) || ord(pe) === ord(m)) continue;
      return { m, h };
    }
  },
  scene: (i) => scene2([-9, -1.6, 9, 7.2],
    ...ground(-8.8, 8.8), ...plot(hillY(i), -8.5, 8.5, 'given', 2.5, {}, -1, 9, 200),
    ...HILL_X.flatMap((x, k): El2[] => {
      const rr = 0.2 + 0.1 * i.m[k]!, y = i.h[k]!;
      return [
        circ([x, y + rr], rr, 'accent', { fill: true }), txt([x, y + 2 * rr + 0.45], `${LET[k]}: ${i.m[k]} kg`, 15),
        seg([x, 0], [x, y], 'fixed', 1, { dash: true }), txt([x + 0.55, y / 2], `${y} m`, 12, 'fixed'),
      ];
    })),
  widget: () => ({ k: 'order', tiles: ['A', 'B', 'C', 'D'] }),
  truth: ({ m, h }) => [0, 1, 2, 3].sort((a, b) => m[a]! * h[a]! - m[b]! * h[b]!),
  reveal: ({ m, h }) => HILL_X.map((x, k) => truthText([x, -1.0], `${10 * m[k]! * h[k]!} J`, 15)),
  hints: ({ m, h }) => {
    const lo = [0, 1, 2, 3].sort((a, b) => m[a]! * h[a]! - m[b]! * h[b]!)[0]!;
    return [
      [ring([HILL_X[0]!, 0], 0.5), note([-7.6, 0.6], 'h from here', 13)],
      [note([0, 6.7], 'PE = m g h', 17)],
      [mark([HILL_X[lo]!, h[lo]!], 'least')],
      HILL_X.map((x, k) => note([x, -1.0], `m·h = ${m[k]! * h[k]!}`, 13)),
    ];
  },
  misconceptions: [
    { test: (p, { h }) => p.join() === [0, 1, 2, 3].sort((a, b) => h[a]! - h[b]!).join(), hint: () => [note([0, 6.0], 'mass counts too', 15)] },
    { test: (p, { m }) => p.join() === [0, 1, 2, 3].sort((a, b) => m[a]! - m[b]!).join(), hint: () => [note([0, 6.0], 'height counts too', 15)] },
  ],
});

// ═════════════════════════ physics.energy-conservation ═════════════════════════
// A skater starts at rest high on a frictionless ramp; speed at the bottom from height alone.
const RAMP_H = [0.45, 0.8, 1.25, 1.8, 2.45, 3.2, 4.05, 5];
const rampV = (h: number) => Math.sqrt(20 * h);
const rampY = (h: number) => (x: number) => 1 + h * (x < 6 ? ((6 - x) / 6) ** 2 : 0);
const rampSpeed = defineProbe<{ h: number; m: number }, number>({
  id: 'physics.energy-conservation/ramp-speed', concept: 'physics.energy-conservation', pattern: 'place-point', prompt: 'Speed at the bottom of the ramp?', difficulty: 3,
  generate: (r) => ({ h: r.pick(RAMP_H), m: r.pick([40, 50, 60]) }),
  scene: ({ h, m }) => scene2([-1.6, -2.2, 13.6, 7.4],
    { k: 'numberline', from: 0, to: 12, step: 1, role: 'fixed' }, txt([6, -1.55], 'speed at bottom (m/s)', 13, 'fixed'),
    ...plot(rampY(h), 0, 12.5, 'given', 3), seg([0, 1], [12.5, 1], 'fixed', 1, { dash: true }),
    arr([-0.7, 1], [-0.7, 1 + h], 'fixed', 1.5), txt([-1.1, 1 + h / 2 + 0.2], `${h} m`, 13, 'fixed'),
    circ([0.35, 1 + h + 0.35], 0.3, 'accent', { fill: true }), txt([1.6, 1 + h + 0.6], 'at rest', 14, 'accent'),
    txt([9, 6.6], `m = ${m} kg`, 16), txt([9, 5.8], 'g = 10, no friction', 14)),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ h }) => rampV(h),
  reveal: ({ h, m }) => [
    truthPoint([rampV(h), 0], `${n(rampV(h))} m/s`),
    hbar(7, 4, 3.4, 0.45, 'fixed'), txt([9, 4.0], `top: ${m}·10·${h}`, 14, 'fixed'),
    hbar(7, 4, 2.0, 0.45, 'truth'), truthText([9, 2.6], `bottom: ½·${m}·v²`, 14),
    truthText([9, 4.8], `m cancels: ½v² = ${n(10 * h)}`, 15),
  ],
  hints: ({ h }) => [
    [ring([0.35, 1 + h + 0.35], 0.6)],
    [note([9, 4.8], 'PE becomes KE', 15)],
    [bracket(Math.max(0, Math.floor(rampV(h)) - 1), Math.min(12, Math.ceil(rampV(h)) + 1))],
    [note([9, 4.1], `v² = 2 g h = ${n(20 * h)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { h }) => near(p, 20 * h) || near(p, 10 * h), hint: () => [note([9, 3.4], 'square root it', 15)] },
    { test: (p, { h }) => Math.abs(p - Math.sqrt(10 * h)) < 0.3, hint: () => [note([9, 3.4], 'v² = 2 g h', 15)] },
  ],
});

// Energy bars on a track: total fixed, so KE = total − PE now.
interface TrackI { H: number; h: number; x: number }
const TR_E = 20, TR_S = 1.1;
const trackY = (H: number) => (x: number) => (TR_S * H) * (0.5 + 0.5 * Math.cos((x / 20) * 2 * PI)) * (x < 10 ? 1 : 0.85) + 1.7;
const trackKE = ({ H, h }: TrackI) => (TR_E * (H - h)) / H;
const energyBars = defineProbe<TrackI, number>({
  id: 'physics.energy-conservation/energy-bars', concept: 'physics.energy-conservation', pattern: 'place-point', prompt: 'Set the kinetic energy bar here.', difficulty: 2,
  generate: (r) => {
    const H = r.pick([4, 5]);
    let h = r.int(1, H - 1);
    while (2 * h === H) h = r.int(1, H - 1); // at half height KE = PE, so a KE/PE mix-up would pass
    // where the track is at height h (right half, going up again)
    const f = trackY(H); let x = 10;
    for (let k = 0; k < 400; k++) { const X = 10 + k * 0.025; if (Math.abs(f(X) - 1.7 - TR_S * h) < 0.03) { x = X; break; } }
    if (h === 0) x = 10;
    return { H, h, x: Number(x.toFixed(3)) };
  },
  scene: (i) => {
    const f = trackY(i.H);
    return scene2([-2, -2.2, 22, 8.4],
      ...plot(f, 0, 20, 'given', 3), seg([0, 1.7], [20, 1.7], 'fixed', 1, { dash: true }),
      circ([0.3, f(0) + 0.3], 0.3, 'fixed', { fill: true, dash: true }), txt([1.9, f(0) + 0.55], 'start, at rest', 13, 'fixed'),
      circ([i.x, f(i.x) + 0.32], 0.32, 'accent', { fill: true }), txt([i.x, f(i.x) + 1.1], 'now', 15, 'accent'),
      arr([-0.8, 1.7], [-0.8, f(0)], 'fixed', 1.4), txt([-1.3, (1.7 + f(0)) / 2], `${i.H} m`, 13, 'fixed'),
      i.h > 0 && arr([i.x + 0.9, 1.7], [i.x + 0.9, f(i.x)], 'fixed', 1.4), i.h > 0 && txt([i.x + 1.5, (1.7 + f(i.x)) / 2], `${i.h} m`, 13, 'fixed'),
      hbar(0, TR_E, 0.95, 0.35, 'given'), txt([21.0, 1.35], 'total', 13), txt([21.0, 0.75], '20 J', 13),
      { k: 'numberline', from: 0, to: 20, step: 1, role: 'fixed' }, txt([10, -1.55], 'kinetic energy now (J)', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, start: 0, display: 'numberline' }),
  truth: trackKE,
  reveal: (i) => [hbar(0, trackKE(i), 0.4, 0.3, 'truth'), truthText([trackKE(i) + 1.4, 0.45], `KE ${n(trackKE(i))} J`, 15)],
  hints: (i) => {
    const PE = TR_E - trackKE(i);
    return [
      [ring([i.x, trackY(i.H)(i.x) + 0.32], 0.7)],
      [note([16, 7.6], 'KE + PE = 20 J', 16)],
      [arr([1.6, trackY(i.H)(0)], [1.6, trackY(i.H)(i.x)], 'hint', 2.5), note([3.2, (trackY(i.H)(0) + trackY(i.H)(i.x)) / 2], `fell ${i.H - i.h} m`, 14)],
      [hbar(0, PE, 0.4, 0.3, 'hint'), note([PE / 2, 0.45], `PE ${n(PE)} J`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.h > 0 && near(p, TR_E - trackKE(i)), hint: () => [note([16, 6.9], 'KE = lost PE', 15)] },
    { test: (p, i) => i.h > 0 && near(p, TR_E), hint: () => [note([16, 6.9], 'part is PE', 15)] },
  ],
});

// ═════════════════════════ physics.springs-dampers ═════════════════════════
// A spring pulls back in proportion to its stretch (and pushes when squeezed).
interface SprI { k: number; x1: number; x2: number }
const SP_E = -5, SP_W = -11.6;
function springRow(y: number, x: number, role: Role, label: string): El2[] {
  const face = SP_E + x;
  return [
    seg([SP_W, y - 0.6], [SP_W, y + 0.6], 'fixed', 4),
    poly(springPts([SP_W, y], [face, y], 9, 0.25), 'given', 2),
    rect(face, y - 0.55, face + 1.4, y + 0.55, role, true, 2), txt([face + 0.7, y], label, 15, role),
  ];
}
const springPull = defineProbe<SprI, number>({
  id: 'physics.springs-dampers/stretch-pull', concept: 'physics.springs-dampers', pattern: 'place-point', prompt: 'Where is the spring force on B?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const k = r.pick([1, 2, 3]), x1 = r.pick([1, 2]), x2 = r.pick([-3, -2, -1, 1, 2, 3, 4]);
      if (x2 !== x1 && Math.abs(k * x2) <= 12 && k * x1 <= 6) return { k, x1, x2 };
    }
  },
  scene: ({ k, x1, x2 }) => scene2([-12.6, -2.2, 12.6, 6.4],
    seg([SP_E, 0.9], [SP_E, 5.9], 'fixed', 1.5, { dash: true }), txt([SP_E, 6.15], 'rest length', 13, 'fixed'),
    ...springRow(4.6, x1, 'given', 'A'), txt([SP_E + x1 + 2.6, 4.6], `stretched ${x1} cm`, 14),
    ...springRow(2.2, x2, 'accent', 'B'), txt([SP_E + x2 + (x2 > 0 ? 3.0 : 3.2), 2.2], x2 > 0 ? `stretched ${x2} cm` : `squeezed ${-x2} cm`, 14, 'accent'),
    { k: 'numberline', from: -12, to: 12, step: 1, role: 'fixed' }, txt([0, -1.55], 'force (N), + right', 13, 'fixed'),
    pt([-k * x1, 0], 'given', 7, 'A'), arr([SP_E + x1 + 0.7, 5.5], [SP_E + x1 + 0.7 - 0.5 * k * x1, 5.5], 'given', 2.5, `${k * x1} N`)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 12, display: 'numberline' }),
  truth: ({ k, x2 }) => -k * x2,
  reveal: ({ k, x2 }) => [truthPoint([-k * x2, 0], `${n(-k * x2)} N`), truthArrow([SP_E + x2 + 0.7, 3.1], [SP_E + x2 + 0.7 - 0.5 * k * x2, 3.1])],
  hints: ({ k, x1, x2 }) => [
    [ring([SP_E + x1 + 0.7, 4.6], 0.8), ring([SP_E + x2 + 0.7, 2.2], 0.8)],
    [nudge([SP_E + x2 + 0.7, 1.2], [SP_E + x2 + 0.7 + (x2 > 0 ? -1.6 : 1.6), 1.2], x2 > 0 ? 'pulls back' : 'pushes out')],
    [x2 > 0 ? bracket(-12, 0) : bracket(0, 12)],
    [note([7, 4.6], `${k} N per cm`, 16)],
  ],
  misconceptions: [
    { test: (p, { k, x2 }) => near(p, k * x2), hint: () => [note([7, 3.4], 'force opposes stretch', 14)] },
    { test: (p, { k, x1 }) => near(p, -k * x1), hint: () => [note([7, 3.4], 'B stretched differently', 14)] },
  ],
});

// Spring and damper side by side: F = −k x − b v.
interface SdI { k: number; b: number; x: number; v: number }
function dashpot(a: V2, b: V2, role: Role = 'given'): El2[] {
  const L = b[0] - a[0], c0 = a[0] + L * 0.25, c1 = a[0] + L * 0.65, y = a[1], p = a[0] + L * 0.5;
  return [
    seg(a, [c0, y], role, 2), poly([[c1, y + 0.3], [c0, y + 0.3], [c0, y - 0.3], [c1, y - 0.3]], role, 2),
    seg([p, y - 0.24], [p, y + 0.24], role, 3), seg([p, y], b, role, 2),
  ];
}
const sdForce = defineProbe<SdI, number>({
  id: 'physics.springs-dampers/spring-plus-damper', concept: 'physics.springs-dampers', pattern: 'place-point', prompt: 'Place the total force on the block.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const k = r.pick([1, 2]), b = r.pick([1, 2]), x = r.pick([-3, -2, -1, 1, 2, 3]), v = r.pick([-3, -2, -1, 1, 2, 3]);
      const F = -k * x - b * v;
      if (Math.abs(F) <= 10 && F !== 0 && F !== -k * x + b * v && F !== -k * x) return { k, b, x, v };
    }
  },
  scene: ({ k, b, x, v }) => {
    const face = -3 + x;
    return scene2([-10.8, -2.2, 10.8, 6.6],
      seg([-10, 1.5], [-10, 5.3], 'fixed', 4), seg([-3, 1.2], [-3, 5.8], 'fixed', 1.5, { dash: true }), txt([-3, 6.1], 'rest', 13, 'fixed'),
      poly(springPts([-10, 4.4], [face, 4.4], 8, 0.25), 'given', 2), txt([-6.5, 5.2], `k = ${k} N/m`, 14),
      ...dashpot([-10, 2.4], [face, 2.4]), txt([-6.5, 1.55], `b = ${b} N·s/m`, 14),
      rect(face, 1.7, face + 1.6, 5.1, 'given', true, 2),
      arr([face + 0.8, 5.5], [face + 0.8 + 0.6 * v, 5.5], 'given', 3, `v = ${v} m/s`),
      arr([-3, 1.2], [face, 1.2], 'fixed', 1.5), txt([face + 3.3, 3.4], `x = ${x} m`, 15),
      { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' }, txt([0, -1.55], 'force (N), + right', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'numberline' }),
  truth: ({ k, b, x, v }) => -k * x - b * v,
  reveal: ({ k, b, x, v }) => [truthPoint([-k * x - b * v, 0], `${-k * x - b * v} N`)],
  hints: ({ k, b, x, v }) => [
    [ring([-3 + x + 0.8, 3.4], 1.2)],
    [note([6.5, 5.6], 'spring: −k x', 15), note([6.5, 4.9], 'damper: −b v', 15)],
    [mark([-k * x, 0], 'spring')],
    [...(() => { const a = -k * x, c = a - b * v; return [arr([a, 0.6], [c, 0.6], 'hint', 3, 'damper')]; })()],
  ],
  misconceptions: [
    { test: (p, { k, x }) => near(p, -k * x), hint: () => [note([6.5, 4.2], 'add the damper', 15)] },
    { test: (p, { k, b, x, v }) => near(p, -k * x + b * v), hint: () => [note([6.5, 4.2], 'damper resists v', 15)] },
    { test: (p, { k, b, x, v }) => near(p, k * x + b * v), hint: () => [note([6.5, 4.2], 'both pull back', 15)] },
  ],
});

// ═════════════════════════ physics.friction ═════════════════════════
// Dry (Coulomb) friction: the same braking force until the block stops — speed falls in a straight line.
interface SlideI { v0: number; mu: number }
const SL_X = 2, SL_Y = 0.6;
const SL_XS = xsOf(0, 5 * SL_X, 31);
/** A sketch's value at time t (s), linearly interpolated between its samples (6 per second). */
const slideAt = (p: readonly number[], t: number) => { const x = clamp(t * 6, 0, 30), k = Math.min(29, Math.floor(x)); return p[k]! + (p[k + 1]! - p[k]!) * (x - k); };
const slideTruth = ({ v0, mu }: SlideI) => SL_XS.map((X) => SL_Y * Math.max(0, v0 - 10 * mu * (X / SL_X)));
const slideSketch = defineProbe<SlideI, number[]>({
  id: 'physics.friction/slide-speed', concept: 'physics.friction', pattern: 'sketch-curve', prompt: 'Sketch the block’s speed over time.', difficulty: 2,
  generate: (r) => {
    for (;;) { const v0 = r.pick([4, 6, 8]), mu = r.pick([0.2, 0.4]); if (v0 / (10 * mu) <= 4 && v0 / (10 * mu) >= 1) return { v0, mu }; }
  },
  scene: ({ v0, mu }) => scene2([-1.6, -1.3, 11.8, 7.6],
    ...plotAxes(10.4, 0, 0, 5.5, 't (s)', 'v (m/s)', [1, 2, 3, 4, 5].map((t) => ({ at: t * SL_X, label: String(t) }))),
    ...yTicks([2, 4, 6, 8].map((v) => ({ at: v * SL_Y, label: String(v) }))),
    pt([0, v0 * SL_Y], 'accent', 7, 'start'),
    ...ground(4, 10, 6.0), ...block([5.6, 6.0], 1.2, 0.8, 'given'), arr([6.4, 6.4], [7.8, 6.4], 'accent', 3, `${v0} m/s`),
    txt([8.4, 7.25], `μ = ${mu}, g = 10`, 15)),
  widget: () => ({ k: 'sketch', from: 0, to: 5 * SL_X, samples: 31, yMin: 0, yMax: 5.2 }),
  truth: slideTruth,
  judge: (p, i) => {
    // close overall, AND the shape of dry friction: halfway down at half the stop time, at rest by the stop time
    const e = rms(p, slideTruth(i)), ts = i.v0 / (10 * i.mu), top = SL_Y * i.v0;
    const ok = e <= 0.4 && slideAt(p, ts) <= 0.15 * top && Math.abs(slideAt(p, ts / 2) - top / 2) <= 0.12 * top;
    return { ok, err: e };
  },
  reveal: ({ v0, mu }) => [...plot((X) => SL_Y * Math.max(0, v0 - 10 * mu * (X / SL_X)), 0, 5 * SL_X, 'truth', 3), truthPoint([SL_X * v0 / (10 * mu), 0], `stops ${n(v0 / (10 * mu))} s`)],
  hints: ({ v0, mu }) => {
    const ts = v0 / (10 * mu);
    return [
      [ring([0, v0 * SL_Y], 0.5)],
      [note([3.2, 4.9], 'steady braking', 14)],
      [seg([SL_X * Math.max(0, ts - 0.5), 0], [SL_X * Math.min(5, ts + 0.5), 0], 'hint', 6), note([SL_X * ts, 0.5], 'stops here', 13)],
      [mark([SL_X, SL_Y * (v0 - 10 * mu)], `${n(v0 - 10 * mu)} m/s at 1 s`), note([3.2, 4.2], `a = μ g = ${n(10 * mu)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, SL_XS.map((X) => SL_Y * i.v0 * Math.exp((-10 * i.mu * X) / SL_X / i.v0))) < 0.4, hint: () => [note([8.4, 3.6], 'dry: constant drag', 14)] },
    { test: (p) => p[30]! > 0.6, hint: () => [note([8.4, 3.6], 'comes to rest', 14)] },
  ],
});

// Pick the speed curve for a given friction: dry → straight line that stops at v₀ ÷ μg; oil → fades with start slope (b/m)·v₀.
type FricK = 'coulomb' | 'viscous';
type CurveK = 'line' | 'exp' | 'flat' | 'reverse';
interface FricCard { c: CurveK; T: number } // line: stops at T s; exp: v₀·e^(−t/T); reverse: line through 0 at T
interface FricI { kind: FricK; v0: number; mu: number; bm: number; cards: FricCard[]; answer: number }
const fricV = ({ c, T }: FricCard, v0: number) => (t: number) =>
  c === 'line' ? Math.max(0, v0 * (1 - t / T)) : c === 'exp' ? v0 * Math.exp(-t / T) : c === 'flat' ? v0 : v0 * (1 - t / T);
const FC_X = 1, FC_Y = 2.8; // card: 1 unit per second; v₀ at height 2.8
const fricPic = (card: FricCard, v0: number): Scene2 => scene2([-0.9, -1.5, 5.6, 3.7],
  arr([0, 0], [5.2, 0], 'fixed', 1.4), arr([0, -1.3], [0, 3.5], 'fixed', 1.4), txt([5.3, -0.45], 't', 13, 'fixed'), txt([-0.45, 3.3], 'v', 13, 'fixed'),
  ...[1, 2, 3, 4].flatMap((t): El2[] => [seg([t * FC_X, -0.1], [t * FC_X, 0.1], 'fixed', 1.2), txt([t * FC_X, -0.45], String(t), 12, 'fixed')]),
  seg([-0.1, FC_Y], [0.1, FC_Y], 'fixed', 1.2), txt([-0.5, FC_Y], String(v0), 12, 'fixed'),
  ...plot((x) => (FC_Y / v0) * fricV(card, v0)(x / FC_X), 0, 5, 'given', 3, {}, -1.3, 3.5));
const fricTrueCard = (i: FricI) => i.cards[i.answer]!;
const fricChoice = defineProbe<FricI, number>({
  id: 'physics.friction/pick-speed-curve', concept: 'physics.friction', pattern: 'pick-picture', prompt: 'Which speed curve fits this friction?', difficulty: 2,
  generate: (r) => {
    const kind: FricK = r.pick(['coulomb', 'viscous']);
    if (kind === 'coulomb') {
      for (;;) {
        const v0 = r.pick([2, 3, 4, 6]), mu = r.pick([0.1, 0.2, 0.3, 0.4]), ts = v0 / (10 * mu);
        if (ts < 1 || ts > 4 || !Number.isInteger(ts * 2)) continue;
        const others = r.shuffle([1, 2, 3, 4, 5].filter((T) => Math.abs(T - ts) >= 1)).slice(0, 2);
        const odd: FricCard = r.pick([{ c: 'exp', T: ts / 2 }, { c: 'reverse', T: ts }, { c: 'flat', T: 1 }] as FricCard[]);
        const { options, answer } = shuffled<FricCard>(r, { c: 'line', T: ts }, [...others.map((T): FricCard => ({ c: 'line', T })), odd]);
        return { kind, v0, mu, bm: 0, cards: options, answer };
      }
    }
    const v0 = r.pick([3, 4, 6]), bm = r.pick([0.5, 1, 2]), T = 1 / bm;
    const others = r.shuffle([0.5, 1, 2, 4].filter((x) => x !== T)).slice(0, 2);
    const odd: FricCard = r.pick([{ c: 'line', T }, { c: 'line', T }, { c: 'flat', T: 1 }] as FricCard[]);
    const { options, answer } = shuffled<FricCard>(r, { c: 'exp', T }, [...others.map((x): FricCard => ({ c: 'exp', T: x })), odd]);
    return { kind, v0, mu: 0, bm, cards: options, answer };
  },
  scene: ({ kind, v0, mu, bm }) => scene2([-6, -3.6, 6, 3.6],
    ...ground(-5.5, 5.5, 0.4), ...block([-1, 0.4], 2, 1.2, 'given'), arr([0.2, 1.0], [2.4, 1.0], 'accent', 3, `v₀ = ${v0} m/s`),
    kind === 'viscous' && rect(-5.5, 0.4, 5.5, 2.1, 'fixed', true, 0, { opacity: 0.6 }),
    arr([-2.2, 0.75], [-3.8, 0.75], 'given', 2.5, 'friction'),
    txt([0, 3.15], kind === 'coulomb' ? 'dry floor: F = μ N' : 'in oil: F = b v', 20),
    txt([0, 2.45], kind === 'coulomb' ? `μ = ${mu}, g = 10` : `b/m = ${bm} per s`, 16)),
  widget: (i) => ({ k: 'choice', options: i.cards.map((c) => fricPic(c, i.v0)) }),
  truth: (i) => i.answer,
  reveal: (i) => {
    // the true curve, with the braking (slope) drawn at three moments: the same for dry, shrinking with v for oil
    const c = fricTrueCard(i), f = fricV(c, i.v0), X = (t: number) => -5 + 2 * t, Y = (v: number) => -3.2 + (2.4 * v) / i.v0;
    const end = i.kind === 'coulomb' ? c.T : 4.6, ts = i.kind === 'coulomb' ? [0, c.T / 3, (2 * c.T) / 3] : [0, c.T, 2 * c.T];
    const slope = (t: number) => (i.kind === 'coulomb' ? -i.v0 / c.T : -f(t) / c.T); // m/s per s
    return [
      arr([-5, -3.2], [5.2, -3.2], 'fixed', 1.2), arr([-5, -3.4], [-5, -0.5], 'fixed', 1.2), txt([5.4, -3.0], 't', 13, 'fixed'),
      ...plot((x) => Y(f((x + 5) / 2)), -5, X(Math.min(end, 5)), 'truth', 3),
      ...ts.flatMap((t): El2[] => {
        const p: V2 = [X(t), Y(f(t))], d = 0.45, q: V2 = [p[0] + 2 * d, p[1] + (2.4 / i.v0) * slope(t) * d], b = [p[0] - 2 * d, p[1] - (2.4 / i.v0) * slope(t) * d];
        return [seg(t === 0 ? p : vv(b), q, 'truth', 2, { dash: true }), arr(p, [p[0], p[1] - 0.9 * (slope(t) / slope(0))], 'truth', 2.5)];
      }),
      truthText([2.4, -0.9], i.kind === 'coulomb' ? 'same drag: straight' : 'drag ∝ v: fades', 15),
    ];
  },
  hints: (i) => [
    [box([0, 2.45], 4.4, 0.8)],
    [note([0, -0.4], i.kind === 'coulomb' ? 'drag never changes' : 'slower → less drag', 15)],
    [note([0, -1.2], i.kind === 'coulomb' ? `slows ${n(10 * i.mu)} m/s each s` : `starts: −${n(i.bm * i.v0)} m/s²`, 15)],
    [note([0, -2.0], i.kind === 'coulomb' ? `stops: ${i.v0} ÷ ${n(10 * i.mu)}` : `tangent hits 0: ${n(1 / i.bm)} s`, 15)],
  ],
  misconceptions: [
    ...optMis<FricI>(4, (i, k) => {
      const c = i.cards[k]!;
      const t = c.c === 'reverse' ? 'never goes backwards' : c.c === 'flat' ? 'friction slows it' : i.kind === 'coulomb' ? (c.c === 'exp' ? 'dry drag: constant' : 'stops at v₀ ÷ μg') : c.c === 'line' ? 'oil drag shrinks' : 'check the start slope';
      return [note([0, -2.9], t, 14)];
    }),
  ],
});

// ═════════════════════════ physics.center-of-mass ═════════════════════════
// Two masses on a light rod: the balance point is the mass-weighted average.
interface RodI { m1: number; x1: number; m2: number; x2: number }
const rodC = ({ m1, x1, m2, x2 }: RodI) => (m1 * x1 + m2 * x2) / (m1 + m2);
const rodBalance = defineProbe<RodI, number>({
  id: 'physics.center-of-mass/rod-balance', concept: 'physics.center-of-mass', pattern: 'place-point', prompt: 'Where does the rod balance?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const m1 = r.int(1, 4), m2 = r.int(1, 4), x1 = r.int(0, 3), x2 = r.int(6, 10);
      const c = rodC({ m1, x1, m2, x2 });
      if (m1 !== m2 && Number.isInteger(c * 2)) return { m1, x1, m2, x2 };
    }
  },
  scene: (i) => scene2([-1, -2.2, 11, 4.4],
    { k: 'numberline', from: 0, to: 10, step: 0.5, role: 'fixed' },
    seg([0, 0.7], [10, 0.7], 'given', 5),
    ...[[i.m1, i.x1], [i.m2, i.x2]].flatMap(([m, x]): El2[] => [
      circ([x!, 0.95 + 0.2 + 0.12 * m!], 0.2 + 0.12 * m!, 'accent', { fill: true }), txt([x!, 1.95 + 0.25 * m!], `${m} kg`, 15),
    ]),
    txt([5, 3.9], 'light rod', 15, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'numberline' }),
  truth: rodC,
  reveal: (i) => [poly([[rodC(i), 0.55], [rodC(i) - 0.35, 0.05], [rodC(i) + 0.35, 0.05]], 'truth', 2, { closed: true, fill: true }), truthText([rodC(i), -1.55], `x = ${n(rodC(i))}`, 16)],
  hints: (i) => {
    const heavy = i.m1 > i.m2 ? i.x1 : i.x2, mid = (i.x1 + i.x2) / 2;
    return [
      [ring([heavy, 1.4], 0.9)],
      [nudge([mid, 2.6], [mid + Math.sign(heavy - mid) * 1.6, 2.6], 'toward heavier')],
      [bracket(Math.min(mid, heavy), Math.max(mid, heavy), 0)],
      [note([5, 3.3], `distances ${i.m2} : ${i.m1}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, (i.x1 + i.x2) / 2), hint: () => [note([5, -1.55], 'heavier pulls it', 15)] },
    { test: (p, i) => near(p, (i.m2 * i.x1 + i.m1 * i.x2) / (i.m1 + i.m2)), hint: () => [note([5, -1.55], 'nearer heavy one', 15)] },
  ],
});

// Three masses on a plane: place their centre of mass.
interface Com2I { ps: V2[]; ms: number[] }
const com2 = ({ ps, ms }: Com2I): V2 => {
  const M = ms.reduce((s, m) => s + m, 0);
  return [ps.reduce((s, p, k) => s + p[0] * ms[k]!, 0) / M, ps.reduce((s, p, k) => s + p[1] * ms[k]!, 0) / M];
};
const comPlane = defineProbe<Com2I, V2>({
  id: 'physics.center-of-mass/three-masses', concept: 'physics.center-of-mass', pattern: 'place-point', prompt: 'Place the centre of mass.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const ps: V2[] = [0, 1, 2].map(() => [r.int(-5, 5), r.int(-3, 3)]), ms = [r.int(1, 3), r.int(1, 3), r.int(1, 4)];
      const c = com2({ ps, ms }), plain = com2({ ps, ms: [1, 1, 1] });
      if (Math.abs(cross2(sub(ps[1]!, ps[0]!), sub(ps[2]!, ps[0]!))) < 8) continue;
      if (!Number.isInteger(c[0] * 2) || !Number.isInteger(c[1] * 2) || dist2(c, plain) < 0.6 || dist2(c, [-6, -3.5]) < 1) continue;
      return { ps, ms };
    }
  },
  scene: ({ ps, ms }) => scene2([-6.6, -4.2, 6.6, 4.2], GRID,
    ...ps.flatMap((p, k): El2[] => [circ(p, 0.15 + 0.1 * ms[k]!, 'accent', { fill: true }), txt([p[0], p[1] + 0.45 + 0.1 * ms[k]!], `${ms[k]} kg`, 14)])),
  widget: () => ({ k: 'point', start: [-6, -3.5], snap: 0.5 }),
  truth: com2,
  reveal: (i) => [truthPoint(com2(i), 'centre of mass')],
  hints: (i) => {
    const hv = i.ms.indexOf(Math.max(...i.ms)), pairC = com2({ ps: [i.ps[0]!, i.ps[1]!], ms: [i.ms[0]!, i.ms[1]!] });
    return [
      [ring(i.ps[hv]!, 0.7)],
      [note([0, 3.75], 'weighted average', 16)],
      [poly(i.ps, 'hint', 2, { closed: true, dash: true }), note([0, -3.75], 'inside the triangle', 14)],
      [mark(pairC, `${i.ms[0]! + i.ms[1]!} kg`), seg(pairC, i.ps[2]!, 'hint', 2, { dash: true }),
        note([clamp((pairC[0] + i.ps[2]![0]) / 2, -5, 5), clamp((pairC[1] + i.ps[2]![1]) / 2 - 0.55, -3.7, 3.7)], `split ${i.ms[2]} : ${i.ms[0]! + i.ms[1]!}`, 14)],
    ];
  },
  misconceptions: [{ test: (q, i) => dist2(q, com2({ ps: i.ps, ms: [1, 1, 1] })) < 0.4, hint: () => [note([0, -3.1], 'heavier pulls closer', 15)] }],
});

// ═════════════════════════ physics.angular-velocity ═════════════════════════
const PI_LAB: Record<string, string> = { '1': 'π', '0.5': 'π/2', '0.333': 'π/3', '0.25': 'π/4', '0.167': 'π/6', '0.75': '3π/4', '1.5': '3π/2', '0.125': 'π/8', '0.375': '3π/8', '0.667': '2π/3', '2': '2π' };
const piLab = (f: number) => (f < 0 ? '−' : '') + (PI_LAB[String(Number(Math.abs(f).toFixed(3)))] ?? `${n(Math.abs(f))}π`);
// A wheel spins at ω; where is the marked spoke after t seconds?
interface SpokeI { th0: number; wf: number; t: number }
const spokeAfter = defineProbe<SpokeI, number>({
  id: 'physics.angular-velocity/spoke-after', concept: 'physics.angular-velocity', pattern: 'set-angle', prompt: 'Turn the spoke to where it is later.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const wf = r.sign() * r.pick([0.5, 1 / 3, 0.25, 1 / 6]), t = r.pick([1, 2, 3]), th0 = r.int(0, 11) * 30;
      const turn = Math.abs(wf * t);
      if (turn <= 1.5 && turn >= 0.25 && Math.abs(turn - 1) > 0.01) return { th0, wf, t };
    }
  },
  scene: ({ th0, wf, t }) => scene2([-6.4, -3.6, 6.4, 3.6],
    ...wheel([0, 0], 2.6, th0 * DEG, 'given', 6),
    ...spinArrow([0, 0], 3.05, wf > 0 ? 0.25 : 1.25, wf > 0 ? 1.25 : 0.25, 'fixed'),
    txt([-4.6, 2.6], `ω = ${piLab(wf)} rad/s`, 20), txt([-4.6, 1.7], wf > 0 ? '(↺ positive)' : '(↻ negative)', 14, 'fixed'),
    txt([4.6, 2.6], `after ${t} s ?`, 20, 'accent')),
  widget: ({ th0 }) => ({ k: 'angle', center: [0, 0], start: th0 * DEG, radius: 2.6 }),
  truth: ({ th0, wf, t }) => wrap(th0 * DEG + wf * PI * t),
  reveal: ({ th0, wf, t }) => [
    { k: 'arc', c: [0, 0], r: 1.2, a0: th0 * DEG, a1: th0 * DEG + wf * PI * t, role: 'truth', label: piLab(wf * t) },
    seg([0, 0], [2.6 * Math.cos(th0 * DEG + wf * PI * t), 2.6 * Math.sin(th0 * DEG + wf * PI * t)], 'truth', 4),
  ],
  hints: ({ th0, wf, t }) => {
    const a0 = th0 * DEG, mid = a0 + (wf * PI * t) / 2;
    return [
      [ring([2.6 * Math.cos(a0), 2.6 * Math.sin(a0)], 0.5)],
      [...spinArrow([0, 0], 1.6, a0, a0 + Math.sign(wf) * 0.9, 'hint'), note([4.6, 1.7], wf > 0 ? 'turns ↺' : 'turns ↻', 16)],
      [note([4.6, 0.9], `turn = ω × ${t} s`, 15), { k: 'arc', c: [0, 0], r: 0.8, a0: mid - 0.5, a1: mid + 0.5, role: 'hint', wedge: true }],
      [seg([0, 0], [2.6 * Math.cos(mid), 2.6 * Math.sin(mid)], 'hint', 2.5, { dash: true }), note([4.6, 0.1], `after ${n(t / 2)} s`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, i.th0 * DEG - i.wf * PI * i.t) < 8 * DEG, hint: (i) => [note([4.6, -1.0], i.wf > 0 ? '+ω turns ↺' : '−ω turns ↻', 15)] },
    { test: (p, i) => i.t !== 1 && angleDiff(p, i.th0 * DEG + i.wf * PI) < 8 * DEG, hint: (i) => [note([4.6, -1.0], `it spins ${i.t} s`, 15)] },
  ],
});

// Read the spin rate from a turn: ω = Δθ / Δt (in units of π rad/s on the line).
interface RateI { turnF: number; T: number; th0: number }
const RATE_Y = 3.1;
const rateRead = defineProbe<RateI, number>({
  id: 'physics.angular-velocity/rate-from-turn', concept: 'physics.angular-velocity', pattern: 'place-point', prompt: 'How fast is the wheel spinning?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const turnF = r.sign() * r.pick([0.5, 1, 1.5, 0.25, 0.75]), T = r.pick([1, 2, 3]), w = turnF / T;
      if (Math.abs(w) <= 1 && Number.isInteger(w * 8) && !(T === 1 && r() < 0.4)) return { turnF, T, th0: r.int(0, 7) * 45 };
    }
  },
  scene: ({ turnF, T, th0 }) => {
    const a0 = th0 * DEG, a1 = a0 + turnF * PI, c: V2 = [0, RATE_Y];
    return scene2([-5.4, -2.3, 5.4, 5.6],
      circ(c, 1.8, 'given'), pt(c, 'given', 4),
      seg(c, [c[0] + 1.8 * Math.cos(a0), c[1] + 1.8 * Math.sin(a0)], 'fixed', 2.5, { dash: true }),
      seg(c, [c[0] + 1.8 * Math.cos(a1), c[1] + 1.8 * Math.sin(a1)], 'accent', 3.5),
      ...spinArrow(c, 2.15, a0, a1, 'given'),
      txt([-3.9, 4.9], 'dashed: start', 13, 'fixed'), txt([3.8, 4.9], `turned in ${T} s`, 16),
      { k: 'numberline', from: -4, to: 4, step: 0.5, role: 'fixed', labels: false },
      ...[[-4, '−π'], [-2, '−π/2'], [0, '0'], [2, 'π/2'], [4, 'π']].map(([x, l]) => txt([x as number, -0.55], l as string, 14, 'fixed')),
      txt([0, -1.45], 'ω in rad/s (↺ = +)', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ turnF, T }) => (4 * turnF) / T,
  reveal: ({ turnF, T }) => [truthPoint([(4 * turnF) / T, 0], `${piLab(turnF / T)}`), truthText([0, 0.85], `${piLab(turnF)} ÷ ${T} s`, 16)],
  hints: ({ turnF, T, th0 }) => {
    const a0 = th0 * DEG, a1 = a0 + turnF * PI;
    return [
      [{ k: 'arc', c: [0, RATE_Y], r: 1.0, a0, a1, role: 'hint', wedge: true }],
      [note([3.8, 4.1], turnF > 0 ? '↺: ω > 0' : '↻: ω < 0', 15)],
      [turnF > 0 ? bracket(0, 4) : bracket(-4, 0)],
      [note([3.8, 3.3], `turned ${piLab(turnF)}`, 15), note([3.8, 2.6], `÷ ${T} s`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, (-4 * i.turnF) / i.T), hint: () => [note([-3.8, 3.3], '↻ is negative', 14)] },
    { test: (p, i) => i.T !== 1 && near(p, 4 * i.turnF), hint: (i) => [note([-3.8, 3.3], `÷ ${i.T} s`, 15)] },
  ],
});

// ═════════════════════════ physics.angular-velocity-vector ═════════════════════════
// A wheel spins in 3D; place the tip of ω (right-hand rule, length = rate).
type AxK = 'x' | 'y' | 'z';
interface W3I { ax: AxK; s: 1 | -1; w: number }
const W3C: V3 = [0, 0, 2.2];
const W3AX: Record<AxK, { n: V3; u: V3; v: V3 }> = {
  x: { n: [1, 0, 0], u: [0, 1, 0], v: [0, 0, 1] }, y: { n: [0, 1, 0], u: [0, 0, 1], v: [1, 0, 0] }, z: { n: [0, 0, 1], u: [1, 0, 0], v: [0, 1, 0] },
};
const w3pt = (ax: AxK, r: number, phi: number): V3 => {
  const { u, v } = W3AX[ax];
  return [W3C[0] + r * (Math.cos(phi) * u[0] + Math.sin(phi) * v[0]), W3C[1] + r * (Math.cos(phi) * u[1] + Math.sin(phi) * v[1]), W3C[2] + r * (Math.cos(phi) * u[2] + Math.sin(phi) * v[2])];
};
const w3tip = ({ ax, s, w }: W3I): V3 => { const nn = W3AX[ax].n; return [W3C[0] + s * w * nn[0], W3C[1] + s * w * nn[1], W3C[2] + s * w * nn[2]]; };
const omegaAxis = defineProbe<W3I, V3>({
  id: 'physics.angular-velocity-vector/axis-arrow', concept: 'physics.angular-velocity-vector', pattern: 'place-point', prompt: 'Place the tip of the ω arrow.', difficulty: 3,
  generate: (r) => ({ ax: r.pick(['x', 'y', 'z'] as const), s: r.sign(), w: r.pick([1, 1.5, 2]) }),
  scene: (i) => {
    const N = 40, rim = Array.from({ length: N }, (_, k) => w3pt(i.ax, 1, (2 * PI * k) / N));
    const sp = Array.from({ length: 13 }, (_, k) => w3pt(i.ax, 1.3, i.s * (0.3 + (k / 12) * 1.6)));
    return scene3([
      { k: 'floor', size: 6, step: 0.5 },
      { k: 'frame3', g: homog(rotZ(0), [-2.2, -2.2, 0]), len: 0.7, role: 'fixed' },
      { k: 'path3', pts: rim, closed: true, role: 'given' },
      ...[0, 1, 2, 3].map((k): El3 => ({ k: 'segment3', a: W3C, b: w3pt(i.ax, 1, (k * PI) / 2 + 0.4), role: 'given' })),
      { k: 'point3', at: W3C, role: 'given', size: 0.06 },
      { k: 'path3', pts: sp.slice(0, -2), role: 'given' },
      { k: 'arrow3', from: sp[10]!, to: sp[12]!, role: 'given' },
      { k: 'text3', at: [W3C[0], W3C[1], W3C[2] + (i.ax === 'z' ? 0.6 : 1.6)], text: `spins ${i.w} rad/s` },
    ], { distance: 8, target: [0, 0, 1.8] });
  },
  widget: () => ({ k: 'point3', start: [W3C[0] + 0.8, W3C[1] - 0.8, W3C[2] + 0.8] }),
  truth: w3tip,
  tolerance: 0.25,
  reveal: (i) => {
    const t = w3tip(i), nn = W3AX[i.ax].n;
    return [
      { k: 'arrow3', from: W3C, to: t, role: 'truth', width: 3 },
      { k: 'text3', at: [t[0] + i.s * nn[0] * 0.3, t[1] + i.s * nn[1] * 0.3, t[2] + i.s * nn[2] * 0.3 + 0.15], text: 'ω', role: 'truth', size: 16 },
    ];
  },
  hints: (i) => {
    const nn = W3AX[i.ax].n, t = w3tip(i);
    return [
      [ring3(W3C, 0.3)],
      [{ k: 'axis3', point: W3C, dir: nn, length: 5, role: 'hint' }, note3([W3C[0] + nn[0] * 2.4, W3C[1] + nn[1] * 2.4, W3C[2] + nn[2] * 2.4 + 0.2], 'along the axle')],
      [nudge3(W3C, [W3C[0] + i.s * nn[0] * 0.6, W3C[1] + i.s * nn[1] * 0.6, W3C[2] + i.s * nn[2] * 0.6], 'thumb way'), note3([W3C[0], W3C[1], W3C[2] - 0.9], 'curl with spin')],
      [note3([t[0], t[1], t[2] + 0.45], `length ${i.w}`), { k: 'point3', at: [W3C[0] - i.s * nn[0] * i.w, W3C[1] - i.s * nn[1] * i.w, W3C[2] - i.s * nn[2] * i.w], role: 'hint', size: 0.05 }, { k: 'point3', at: t, role: 'hint', size: 0.05 }],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const t = w3tip(i); return Math.hypot(q[0] - (2 * W3C[0] - t[0]), q[1] - (2 * W3C[1] - t[1]), q[2] - (2 * W3C[2] - t[2])) < 0.3; }, hint: () => [note3([0, 0, 4.4], 'right hand: flip')] },
    { test: (q, i) => { const nn = W3AX[i.ax].n, d = [q[0] - W3C[0], q[1] - W3C[1], q[2] - W3C[2]]; return Math.abs(dot(d, nn)) < 0.3 && norm(d) > 0.5; }, hint: () => [note3([0, 0, 4.4], 'ω is along axle')] },
  ],
});

// ω out of / into the page; draw the velocity ω × r of a marked point.
interface WvI { P: V2; w: number }
const wvV = ({ P, w }: WvI): V2 => [-w * P[1], w * P[0]];
const omegaCross = defineProbe<WvI, V2>({
  id: 'physics.angular-velocity-vector/point-velocity', concept: 'physics.angular-velocity-vector', pattern: 'place-vector', prompt: 'Draw the marked point’s velocity.', difficulty: 3,
  generate: (r) => {
    const PS: V2[] = [[2, 0], [0, 2], [-2, 0], [0, -2], [1, 1], [-1, 1], [1, -1], [-1, -1], [2, 1], [1, 2], [-2, 1], [-1, -2], [2, -1], [3, 0], [0, -3]];
    for (;;) {
      const P = r.pick(PS), w = r.sign() * r.pick([1, 2]), v = wvV({ P, w }), tip = add(P, v);
      if (norm(v) <= 4.5 && Math.abs(tip[0]!) <= 6.2 && Math.abs(tip[1]!) <= 4.1) return { P, w };
    }
  },
  scene: ({ P, w }) => scene2([-7, -4.6, 7, 4.6], GRID,
    circ([0, 0], 3.3, 'fixed', { fill: true }),
    txt([0, 0], w > 0 ? '⊙' : '⊗', 30), ...spinArrow([0, 0], 3.75, w > 0 ? 2.3 : 3.2, w > 0 ? 3.2 : 2.3, 'given'),
    seg([0, 0], P, 'given', 2), txt([P[0] / 2 - 0.25 * P[1] / norm(P), P[1] / 2 + 0.25 * P[0] / norm(P) + 0.1], 'r', 15),
    pt(P, 'accent', 8),
    txt([-5.2, 4.0], `|ω| = ${Math.abs(w)} rad/s`, 17), txt([-5.2, 3.2], w > 0 ? '⊙ out of page' : '⊗ into page', 15),
    txt([5.2, 4.0], 'v = ω × r', 18)),
  widget: ({ P }) => ({ k: 'vector', from: P, snap: 0.5 }),
  truth: (i) => vv(add(i.P, wvV(i))),
  reveal: (i) => [truthArrow(i.P, vv(add(i.P, wvV(i))), 'v')],
  hints: (i) => {
    const u = normalize(i.P), perp: V2 = [-u[1]!, u[0]!], sgnw = Math.sign(i.w);
    return [
      [ring(i.P, 0.5)],
      [seg(vv(sub(i.P, scale(perp, 2.5))), vv(add(i.P, scale(perp, 2.5))), 'hint', 2, { dash: true }), note([5.2, 3.2], 'v ⊥ r', 16)],
      [nudge(i.P, vv(add(i.P, scale(perp, sgnw * 1.0))), 'with the spin')],
      [note([5.2, 2.4], `|v| = ${Math.abs(i.w)} × ${n(norm(i.P), 2)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (q, i) => dist2(q, sub(i.P, wvV(i))) < 0.2, hint: () => [note([5.2, -4.0], 'follow the spin', 15)] },
    { test: (q, i) => { const d = sub(q, i.P); return norm(d) > 0.4 && Math.abs(cross2(d, i.P)) < 0.3 * norm(d) * norm(i.P); }, hint: () => [note([5.2, -4.0], 'v is ⊥ to r', 15)] },
  ],
});

// ═════════════════════════ physics.moment-of-inertia ═════════════════════════
// Same torque on four spinners: the one with the smallest Σ m r² spins up fastest.
type Bead = readonly [number, number];
const SPINNERS: Bead[][] = [
  [[-1, 1], [1, 1]], [[-2, 1], [2, 1]], [[-1.5, 1], [-0.5, 1], [0.5, 1], [1.5, 1]], [[0.5, 1], [1.5, 1], [2.5, 1], [3.5, 1]],
  [[-0.5, 2], [0.5, 2]], [[1, 2], [2, 1]], [[-2, 2], [2, 2]], [[-1, 2], [1, 2]], [[3, 1]],
];
const spinI = (b: Bead[]) => b.reduce((s, [x, m]) => s + m * x * x, 0);
const spinPic = (b: Bead[], big = false): Scene2 => {
  const xs = b.map(([x]) => x), lo = Math.min(0, ...xs), hi = Math.max(0, ...xs);
  return scene2(big ? [-4.4, -2.2, 4.4, 2.6] : [-4.2, -1.6, 4.2, 1.6],
    ...[-4, -3, -2, -1, 1, 2, 3, 4].map((x) => seg([x, -0.12], [x, 0.12], 'fixed', 1)),
    seg([lo - 0.15, 0], [hi + 0.15, 0], 'given', 4),
    ...b.flatMap(([x, m]): El2[] => [circ([x, 0], 0.1 + 0.14 * m, m > 1 ? 'accent' : 'given', { fill: true }), txt([x, 0.75], `${m}`, 14, m > 1 ? 'accent' : 'given')]),
    circ([0, 0], 0.13, 'given', { fill: true }), ...spinArrow([0, 0], 0.62, -0.6, -2.5, 'fixed'));
};
interface MoiI { opts: number[]; answer: number }
const moiChoice = defineProbe<MoiI, number>({
  id: 'physics.moment-of-inertia/spins-up-fastest', concept: 'physics.moment-of-inertia', pattern: 'pick-picture', prompt: 'Same torque. Which spins up fastest?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const opts = r.shuffle(SPINNERS.map((_, k) => k)).slice(0, 4), Is = opts.map((k) => spinI(SPINNERS[k]!));
      const mass = opts.map((k) => SPINNERS[k]!.reduce((s, [, m]) => s + m, 0));
      const a = Is.indexOf(Math.min(...Is));
      if (new Set(Is).size < 4) continue;
      if (mass[a]! < Math.max(...mass) || r() < 0.3) return { opts, answer: a }; // usually the winner is not the lightest
    }
  },
  scene: () => {
    const sc = spinPic([[-2, 1], [2, 1]], true);
    return { ...sc, els: [...sc.els, txt([0, 1.7], 'axis: black dot', 15), txt([0, -1.0], 'numbers: bead kg', 15), txt([0, -1.75], 'light rod', 14, 'fixed'), txt([3.1, 1.0], 'same τ', 18)] };
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((k) => spinPic(SPINNERS[k]!)) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([0, 2.25], `least I = ${spinI(SPINNERS[i.opts[i.answer]!]!)} kg·m²`, 17)],
  hints: () => [
    [ring([0, 0], 0.5), note([-3.0, 1.0], 'turns here', 14)],
    [nudge([0.6, -0.5], [3.4, -0.5], 'far mass resists')],
    [note([-3.0, 2.2], 'I = Σ m r²', 18)],
    [note([3.1, 2.2], 'r × 2 → I × 4', 15), note([3.1, 1.6], 'α = τ ÷ I', 15)],
  ],
  misconceptions: optMis<MoiI>(4, (i, k) => {
    const mk = SPINNERS[i.opts[k]!]!.reduce((s, [, m]) => s + m, 0), ma = SPINNERS[i.opts[i.answer]!]!.reduce((s, [, m]) => s + m, 0);
    return [note([0, 2.25], mk < ma ? 'distance counts most' : 'bigger I, slower', 15)];
  }),
});

// Two masses slide in along the arms: the new moment of inertia I₀ + 2 m r².
interface SlideInI { I0: number; m: number; r1: number; r2: number }
const moiAt = ({ I0, m }: SlideInI, r: number) => I0 + 2 * m * r * r;
function spinnerTop(c: V2, r: number, m: number, role: Role, scaleR = 0.75): El2[] {
  const R = r * scaleR;
  return [
    seg([c[0] - 3 * scaleR, c[1]], [c[0] + 3 * scaleR, c[1]], 'fixed', 2), circ(c, 0.5, role, { fill: true }),
    circ([c[0] - R, c[1]], 0.16 + 0.08 * m, role, { fill: true }), circ([c[0] + R, c[1]], 0.16 + 0.08 * m, role, { fill: true }),
    txt([c[0] + R, c[1] - 0.7], `${r} m`, 13, 'fixed'),
  ];
}
const moiSlide = defineProbe<SlideInI, number>({
  id: 'physics.moment-of-inertia/masses-slide-in', concept: 'physics.moment-of-inertia', pattern: 'place-point', prompt: 'Masses slide in. Where is the new I?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const I0 = r.pick([1, 2]), m = r.pick([1, 2]), r1 = r.pick([2, 3]), r2 = r.pick([1, 2]);
      if (r2 < r1 && I0 + 2 * m * r1 * r1 <= 20) return { I0, m, r1, r2 };
    }
  },
  scene: (i) => scene2([-1.2, -2.2, 21, 7.2],
    ...spinnerTop([5, 4.7], i.r1, i.m, 'given'), txt([5, 6.6], 'before', 16),
    ...spinnerTop([15, 4.7], i.r2, i.m, 'accent'), txt([15, 6.6], 'after', 16, 'accent'),
    arr([8.3, 4.7], [11.7, 4.7], 'fixed', 2, 'slide in'),
    txt([10, 3.2], `core I₀ = ${i.I0}, each ${i.m} kg`, 14),
    hbar(0, moiAt(i, i.r1), 1.4, 0.45, 'given'), txt([moiAt(i, i.r1) / 2, 2.05], `before: I = ${moiAt(i, i.r1)}`, 14),
    seg([0, -0.2], [0, 1.8], 'fixed', 1.5),
    { k: 'numberline', from: 0, to: 20, step: 1, role: 'fixed' }, txt([10, -1.55], 'I (kg·m²)', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, start: 20, display: 'numberline' }),
  truth: (i) => moiAt(i, i.r2),
  reveal: (i) => [hbar(0, moiAt(i, i.r2), 0.55, 0.35, 'truth'), truthText([moiAt(i, i.r2) + 1.4, 0.75], `I = ${moiAt(i, i.r2)}`, 15)],
  hints: (i) => [
    [ring([15 - 0.75 * i.r2, 4.7], 0.5), ring([15 + 0.75 * i.r2, 4.7], 0.5)],
    [nudge([moiAt(i, i.r1), -0.9], [moiAt(i, i.r1) - 3, -0.9], 'nearer: smaller I')],
    [bracket(i.I0, moiAt(i, i.r1))],
    [mark([i.I0, 0], 'core'), note([15, 2.5], `2·${i.m}·${i.r2}² = ${2 * i.m * i.r2 * i.r2}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - (i.I0 + (2 * i.m * i.r1 * i.r1 * i.r2) / i.r1)) < 0.6, hint: () => [note([10, 2.4], 'r is squared', 15)] },
    { test: (p, i) => p === 2 * i.m * i.r2 * i.r2, hint: () => [note([10, 2.4], 'add the core I₀', 15)] },
  ],
});

// ═════════════════════════ physics.pendulum ═════════════════════════
// Change the length: the period goes with √L.
interface PendI { T1: number; k: number; mk: number } // B is k× as long and mk× as heavy
const PEND_CASES: PendI[] = [
  ...[{ T1: 1, k: 4 }, { T1: 2, k: 4 }, { T1: 1.5, k: 4 }, { T1: 1, k: 9 }, { T1: 2, k: 0.25 }, { T1: 3, k: 0.25 }, { T1: 4, k: 0.25 }, { T1: 0.5, k: 9 }, { T1: 2.5, k: 4 }].map((c) => ({ ...c, mk: 1 })),
  { T1: 1, k: 4, mk: 3 }, { T1: 2, k: 0.25, mk: 3 },
  { T1: 1.5, k: 1, mk: 3 }, { T1: 2, k: 1, mk: 4 }, { T1: 3, k: 1, mk: 2 }, { T1: 2.5, k: 1, mk: 3 },
];
const pendLen = defineProbe<PendI, number>({
  id: 'physics.pendulum/longer-period', concept: 'physics.pendulum', pattern: 'place-point', prompt: 'Where is the period of pendulum B?', difficulty: 3,
  generate: (r) => r.pick(PEND_CASES),
  scene: ({ T1, k, mk }) => {
    const unit = 5.2 / Math.max(k, 1), L1 = unit, L2 = unit * k, top = 7.2;
    const bob = (x: number, L: number, role: Role, m = 1): El2[] => [
      seg([x, top], [x + L * Math.sin(0.25), top - L * Math.cos(0.25)], role, 2), circ([x + L * Math.sin(0.25), top - L * Math.cos(0.25)], 0.3 * Math.sqrt(m), role, { fill: true }),
      { k: 'arc', c: [x, top], r: L, a0: -PI / 2 - 0.3, a1: -PI / 2 + 0.3, role: 'fixed', dash: true },
    ];
    return scene2([-0.8, -2.2, 10.8, 7.9],
      rect(0.8, top, 9.2, top + 0.3, 'fixed', true, 1.5),
      ...bob(2.6, L1, 'given'), txt([2.6 + (L1 / 2) * Math.sin(0.25) - 0.55, top - (L1 / 2) * Math.cos(0.25)], 'L', 17), txt([4.1, top - 0.6], `A: T = ${n(T1)} s`, 16),
      ...bob(7.0, L2, 'accent', mk), txt([7.0 + (L2 / 2) * Math.sin(0.25) - 0.75, top - (L2 / 2) * Math.cos(0.25)], k < 1 ? 'L/4' : k === 1 ? 'L' : `${k}L`, 17, 'accent'), txt([8.6, top - 0.6], 'B: T = ?', 16, 'accent'),
      txt([4.1, top - 1.3], 'mass m', 14), txt([8.6, top - 1.3], mk === 1 ? 'mass m' : `mass ${mk} × m`, 14, 'accent'),
      { k: 'numberline', from: 0, to: 10, step: 0.5, role: 'fixed' }, txt([5, -1.55], 'period (s)', 13, 'fixed'),
      pt([T1, 0], 'given', 6, 'A'));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ T1, k }) => T1 * Math.sqrt(k),
  reveal: ({ T1, k }) => [truthPoint([T1 * Math.sqrt(k), 0], `${n(T1 * Math.sqrt(k))} s`)],
  hints: ({ T1, k, mk }) => [
    [ring([2.6 + (2.6 / Math.max(k, 1)) * Math.sin(0.25) - 0.55, 7.2 - (2.6 / Math.max(k, 1)) * Math.cos(0.25)], 0.6), ring([7.0 + ((2.6 * k) / Math.max(k, 1)) * Math.sin(0.25) - 0.75, 7.2 - ((2.6 * k) / Math.max(k, 1)) * Math.cos(0.25)], 0.6)],
    [note([5, 1.1], mk === 1 ? 'T ∝ √L' : 'T ∝ √L, not m', 18)],
    [k > 1 ? bracket(T1, Math.min(10, T1 * k)) : k < 1 ? bracket(T1 * k, T1) : bracket(Math.max(0, T1 - 1), T1 + 1)],
    [note([8.5, 1.1], `√${k < 1 ? '¼' : k} = ${n(Math.sqrt(k))}`, 16)],
  ],
  misconceptions: [
    { test: (p, { T1, k }) => k !== 1 && near(p, T1 * k), hint: () => [note([8.5, 1.8], 'square root of L', 15)] },
    { test: (p, { T1, k }) => k !== 1 && near(p, T1), hint: () => [note([8.5, 1.8], 'length matters', 15)] },
    { test: (p, { T1, k, mk }) => mk !== 1 && !near(p, T1 * Math.sqrt(k)) && (near(p, T1 * Math.sqrt(k) * mk) || near(p, T1 * Math.sqrt(k * mk)) || near(p, (T1 * Math.sqrt(k)) / mk) || near(p, T1 * Math.sqrt(k / mk))), hint: () => [note([8.5, 1.8], 'mass does not matter', 15)] },
  ],
});

// Release the bob from one side; sketch θ(t).
interface SwingI { th0: number; T: number }
const SW_X = 2, SW_S = 0.1;
const SW_XS = xsOf(0, 5 * SW_X, 31);
const swingTruth = ({ th0, T }: SwingI) => SW_XS.map((X) => SW_S * th0 * Math.cos((2 * PI * (X / SW_X)) / T));
const swingSketch = defineProbe<SwingI, number[]>({
  id: 'physics.pendulum/swing-sketch', concept: 'physics.pendulum', pattern: 'sketch-curve', prompt: 'Released at rest: sketch the angle θ(t).', difficulty: 3,
  generate: (r) => ({ th0: r.sign() * r.pick([20, 30]), T: r.pick([2, 2.5, 5]) }),
  scene: ({ th0, T }) => {
    const pv: V2 = [-4, 3.6], L = 3.2, a = th0 * DEG;
    const bobP: V2 = [pv[0] + L * Math.sin(a), pv[1] - L * Math.cos(a)];
    return scene2([-6.6, -4.2, 11.4, 4.4],
      rect(-5.3, 3.6, -2.7, 3.85, 'fixed', true, 1.5), seg(pv, [pv[0], pv[1] - L - 0.4], 'fixed', 1, { dash: true }),
      seg(pv, bobP, 'given', 2), circ(bobP, 0.28, 'accent', { fill: true }),
      { k: 'arc', c: pv, r: 1.2, a0: -PI / 2, a1: -PI / 2 + a, role: 'fixed', label: `${th0}°` },
      txt([-4, -1.4], 'released at rest', 14), txt([-4, -2.2], `period ${n(T)} s`, 16),
      ...plotAxes(10.2, 0, -3.6, 3.8, 't (s)', 'θ', [1, 2, 3, 4, 5].map((t) => ({ at: t * SW_X, label: String(t) }))),
      ...yTicks([{ at: 3, label: '30°' }, { at: 2, label: '20°' }, { at: -2, label: '−20°' }, { at: -3, label: '−30°' }]));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 5 * SW_X, samples: 31, yMin: -3.5, yMax: 3.5 }),
  truth: swingTruth,
  judge: sketchJudge(swingTruth, () => 0.55),
  reveal: ({ th0, T }) => plot((X) => SW_S * th0 * Math.cos((2 * PI * (X / SW_X)) / T), 0, 5 * SW_X, 'truth', 3),
  hints: ({ th0, T }) => [
    [ring([0, SW_S * th0], 0.5), note([1.6, SW_S * th0 + (th0 > 0 ? 0.5 : -0.5)], 'starts here', 13)],
    [nudge([0.3, SW_S * th0 * 0.9], [1.2, SW_S * th0 * 0.2], 'swings back')],
    [mark([SW_X * T / 2, -SW_S * th0], 'other side'), mark([SW_X * T, SW_S * th0], 'back')],
    [mark([SW_X * T / 4, 0]), mark([SW_X * (3 * T) / 4, 0]), note([SW_X * T / 4, th0 > 0 ? -0.6 : 0.6], 'passes 0', 13)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[0]!) < 0.6 * Math.abs(SW_S * i.th0), hint: () => [note([6, 3.9], 'starts at θ₀, not 0', 14)] },
    { test: (p, i) => rms(p, swingTruth(i).map((y) => -y)) < 0.55, hint: () => [note([6, 3.9], 'wrong start side', 14)] },
  ],
});

// ═════════════════════════ physics.cable-pulley ═════════════════════════
// Turning a pulley of radius r by θ winds on (↻) or pays out (↺) r θ of cable: where does the cable's tag end up?
interface WindI { r: number; q: number; s: 1 | -1 } // q = quarter turns; s = +1 winds on (↻), −1 pays out (↺)
const WIND_P = 12.6;
const QLAB = ['', '¼ turn', '½ turn', '¾ turn', '1 turn'];
const QRAD = ['', 'π/2', 'π', '3π/2', '2π'];
const windX0 = ({ s }: WindI) => (s > 0 ? 0 : 9.5);
const windD = ({ r, q }: WindI) => (r * q * PI) / 2;
const windTruth = (i: WindI) => windX0(i) + i.s * windD(i);
const windOn = defineProbe<WindI, number>({
  id: 'physics.cable-pulley/wind-on', concept: 'physics.cable-pulley', pattern: 'place-point', prompt: 'Where does the cable’s tag end up?', difficulty: 2,
  generate: (r) => {
    for (;;) { const rr = r.pick([1, 1.5, 2]), q = r.int(1, 4), s = r.sign(); if ((rr * q * PI) / 2 <= (s > 0 ? 10 : 9.5)) return { r: rr, q, s }; }
  },
  scene: (i) => {
    const { r, q, s } = i, c: V2 = [WIND_P, -r], x0 = windX0(i);
    return scene2([-1.2, -2 * 2 - 0.6, 15.2, 3.0],
      { k: 'numberline', from: 0, to: 10, step: 0.5, role: 'fixed' },
      seg([x0, 0.06], [WIND_P, 0.06], 'given', 3),
      rect(x0 - 0.35, -0.3, x0 + 0.35, 0.36, 'accent', true, 2), txt([x0, 0.85], 'tag', 14, 'accent'),
      ...wheel(c, r, PI / 2, 'given', 6),
      ...spinArrow(c, r + 0.45, s > 0 ? 2.4 : 0.9, s > 0 ? 0.9 : 2.4, 'given'),
      txt([WIND_P, 1.25], `r = ${r} m`, 16), txt([WIND_P, 2.15], `${QLAB[q]} ${s > 0 ? '↻' : '↺'}`, 18, 'accent'),
      txt([5, -1.5], 'metres', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.1, start: 5.5, display: 'numberline' }),
  truth: windTruth,
  tolerance: 0.2,
  reveal: (i) => {
    const { r, q, s } = i, c: V2 = [WIND_P, -r], a1 = PI / 2 - (s * q * PI) / 2, x0 = windX0(i), xt = windTruth(i);
    return [
      { k: 'arc', c, r, a0: PI / 2, a1, role: 'truth', width: 4 },
      seg(c, [c[0] + r * Math.cos(a1), c[1] + r * Math.sin(a1)], 'truth', 3.5),
      seg([x0, 0.45], [xt, 0.45], 'truth', 4),
      truthPoint([xt, 0], n(xt, 1)), truthText([5, 1.7], `r θ = ${r} × ${QRAD[q]}`, 17),
    ];
  },
  hints: (i) => {
    const { r, q, s } = i, x0 = windX0(i);
    const lo = x0 + s * Math.max(0, Math.floor(r * q * 1.5) - 0.5), hi = x0 + s * (Math.ceil(r * q * 1.6) + 0.5);
    return [
      [ring([WIND_P, 0], 0.5)],
      [nudge([x0 + s * 0.4, -0.9], [x0 + s * 2.4, -0.9], s > 0 ? 'tag moves right' : 'tag moves left')],
      [bracket(clamp(Math.min(lo, hi), 0, 10), clamp(Math.max(lo, hi), 0, 10))],
      [note([5, 1.7], `θ = ${QRAD[q]} ≈ ${n((q * PI) / 2, 2)}`, 16), { k: 'arc', c: [WIND_P, -r], r: r * 0.7, a0: PI / 2, a1: PI / 2 - (s * q * PI) / 2, role: 'hint', wedge: true }],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.s < 0 && (Math.abs(p - windD(i)) < 0.2 || p > 9.75), hint: () => [note([5, 2.5], 'that turn pays out', 15)] },
    { test: (p, i) => { const d = i.s * (p - windX0(i)); return Math.abs(d - (i.r * i.q) / 4) < 0.2 || Math.abs(d - i.r * i.q) < 0.2; }, hint: () => [note([5, 2.5], 'one turn = 2π r', 15)] },
    { test: (p, i) => Math.abs(i.s * (p - windX0(i)) - i.r * i.q * PI) < 0.2, hint: () => [note([5, 2.5], 'use the radius', 15)] },
  ],
});

// A motor pulls each cable with a set force; each cable is clamped to the rim: net torque r (T₁ − T₂), ↺ positive.
interface PullTI { r: number; T1: number; T2: number }
const pullTau = ({ r, T1, T2 }: PullTI) => r * (T1 - T2);
const pullR = (r: number) => 0.8 + 0.45 * r;
const pulleyTorque = defineProbe<PullTI, number>({
  id: 'physics.cable-pulley/tension-torque', concept: 'physics.cable-pulley', pattern: 'set-value', prompt: 'Set the torque the cables apply.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const rr = r.pick([0.5, 1, 1.5, 2]), T1 = r.int(1, 10), T2 = r.int(1, 10), t = rr * (T1 - T2);
      if (T1 !== T2 && Number.isInteger(t) && Math.abs(t) <= 18 && Math.abs(rr * (T1 + T2)) !== Math.abs(t)) return { r: rr, T1, T2 };
    }
  },
  scene: ({ r, T1, T2 }) => {
    const c: V2 = [0, 2.2], R = pullR(r), clampAt = (a: number): V2 => [c[0] + R * Math.cos(a), c[1] + R * Math.sin(a)];
    return scene2([-5.6, -3.4, 5.6, 4.6],
      rect(-0.3, 4.0, 0.3, 4.4, 'fixed', true, 1.5), seg([0, 4.0], c, 'fixed', 2),
      circ(c, R, 'given', { fill: true }), pt(c, 'given', 4),
      ...[-1, 1].map((sd) => seg([c[0] + sd * R, c[1]], [c[0] + sd * R, -1.3], 'given', 2.5)),
      { k: 'arc', c, r: R, a0: PI, a1: PI / 2 + 0.3, role: 'given', width: 2.5 }, { k: 'arc', c, r: R, a0: 0, a1: PI / 2 - 0.3, role: 'given', width: 2.5 },
      pt(clampAt(PI / 2 + 0.3), 'given', 6), pt(clampAt(PI / 2 - 0.3), 'given', 6),
      txt([c[0] + (R + 0.5) * Math.cos(PI / 2 + 0.6) - 0.3, c[1] + (R + 0.5) * Math.sin(PI / 2 + 0.6)], 'clamped', 12, 'fixed'),
      arr([-R, -1.3], [-R, -1.3 - 0.12 * T1], 'accent', 3), txt([-R - 1.3, -1.6], `T₁ = ${T1} N`, 14, 'accent'),
      arr([R, -1.3], [R, -1.3 - 0.12 * T2], 'accent', 3), txt([R + 1.3, -1.6], `T₂ = ${T2} N`, 14, 'accent'),
      seg(c, [c[0] + R, c[1]], 'fixed', 1.5), txt([c[0] + R / 2, c[1] + 0.35], `r = ${r} m`, 14),
      txt([-3.9, 4.0], '+ = ↺ (N·m)', 16), txt([3.9, 4.0], 'motors pull cables', 14, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -20, max: 20, step: 1, start: -20, display: 'slider' }),
  truth: pullTau,
  reveal: (i) => {
    const R = pullR(i.r), c: V2 = [0, 2.2];
    return [
      seg(c, [-R, c[1]], 'truth', 3), truthText([-R / 2 - 0.2, c[1] - 0.45], `+${n(i.r)}×${i.T1}`, 14),
      seg(c, [R, c[1]], 'truth', 3), truthText([R / 2 + 0.2, c[1] - 0.45], `−${n(i.r)}×${i.T2}`, 14),
      ...spinArrow(c, 0.5, 0.2, pullTau(i) > 0 ? 2.6 : -2.2, 'truth'), truthText([0, -3.0], `τ = ${n(pullTau(i))} N·m`, 20),
    ];
  },
  hints: (i) => {
    const R = pullR(i.r), t = pullTau(i), c: V2 = [0, 2.2];
    return [
      [ring([-R, -1.6], 0.55), ring([R, -1.6], 0.55)],
      [...spinArrow(c, R + 0.35, t > 0 ? -0.4 : PI + 0.4, t > 0 ? 1.4 : PI - 1.4, 'hint'), note([-3.9, 3.2], t > 0 ? 'left wins: ↺' : 'right wins: ↻', 15)],
      [seg(c, [-R, c[1]], 'hint', 3), seg(c, [R, c[1]], 'hint', 3), note([-R / 2, c[1] + 0.4], 'r', 15), note([-3.9, 2.4], 'each: r × T', 15)],
      [note([-3.9, 1.6], `${i.r} × (${i.T1} − ${i.T2})`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, -pullTau(i)), hint: () => [note([3.9, 3.2], 'left side turns ↺', 14)] },
    { test: (p, i) => near(p, i.T1 - i.T2) && i.r !== 1, hint: () => [note([3.9, 3.2], 'times the radius', 14)] },
    { test: (p, i) => near(p, i.r * (i.T1 + i.T2)) || near(p, -i.r * (i.T1 + i.T2)), hint: () => [note([3.9, 3.2], 'they oppose', 14)] },
  ],
});

// A cable can only pull, along itself: pick the force it can put on the block.
type CabK = 'pull' | 'push' | 'side' | 'up';
interface CabI { ang: number; order: CabK[]; answer: number }
const cabDir = (ang: number): V2 => [Math.cos(ang * DEG), Math.sin(ang * DEG)];
function cablePic(ang: number, k: CabK | null): Scene2 {
  const B: V2 = [0, 0], u = cabDir(ang), A: V2 = [B[0] + 3.2 * u[0], B[1] + 3.2 * u[1]];
  const f: V2 = k === 'pull' ? u : k === 'push' ? [-u[0], -u[1]] : k === 'side' ? [-u[1], u[0]] : [0, 1];
  return scene2([-3.4, -2.4, 3.6, 3.6],
    rect(A[0] - 0.5, A[1], A[0] + 0.5, A[1] + 0.3, 'fixed', true, 1.5), seg(A, B, 'given', 2),
    rect(-0.45, -0.45, 0.45, 0.45, 'given', true, 2),
    ...(k ? [arr(B, [B[0] + 1.7 * f[0], B[1] + 1.7 * f[1]], 'accent', 3.5)] : []));
}
const cablePick = defineProbe<CabI, number>({
  id: 'physics.cable-pulley/pull-only', concept: 'physics.cable-pulley', pattern: 'pick-picture', prompt: 'Which force can the cable exert?', difficulty: 1,
  generate: (r) => {
    const ang = r.pick([50, 60, 120, 130, 40, 140]), order = r.shuffle(['pull', 'push', 'side', 'up'] as CabK[]);
    return { ang, order, answer: order.indexOf('pull') };
  },
  scene: ({ ang }) => {
    const sc = cablePic(ang, null), u = cabDir(ang), side = u[0] > 0 ? 1 : -1, w: V2 = [side * u[1], -side * u[0]];
    return { ...sc, els: [...sc.els, txt([1.8 * u[0] + 0.75 * w[0], 1.8 * u[1] + 0.75 * w[1]], 'taut cable', 16), txt([0, -0.85], 'block', 14)] };
  },
  widget: ({ ang, order }) => ({ k: 'choice', options: order.map((k) => cablePic(ang, k)) }),
  truth: (i) => i.answer,
  reveal: ({ ang }) => {
    const u = cabDir(ang), w: V2 = [-u[1], u[0]], A: V2 = [3.2 * u[0], 3.2 * u[1]], d = u[0] > 0 ? -1 : 1;
    // a push only folds the cable: it goes slack (drawn bowed to the side) and moves nothing
    const slack: V2[] = Array.from({ length: 13 }, (_, k) => { const t = k / 12, b = d * 0.9 * Math.sin(PI * t) + 0.18 * Math.sin(5 * PI * t); return [A[0] * t + w[0] * b, A[1] * t + w[1] * b]; });
    return [
      poly(slack, 'fixed', 1.8, { dash: true }), arr([0, 0], [-1.3 * u[0], -1.3 * u[1]], 'fixed', 2, undefined, { dash: true }),
      txt([-1.5 * u[0] + 0.2, -1.5 * u[1] - 0.45], 'push: goes slack', 13, 'fixed'),
      truthArrow([0, 0], [1.7 * u[0], 1.7 * u[1]], 'tension'), truthText([1.6, -2.1], 'pulls along it', 16),
    ];
  },
  hints: ({ ang }) => {
    const u = cabDir(ang);
    return [
      [ring([1.6 * u[0], 1.6 * u[1]], 0.5)],
      [note([1.6, -2.1], 'cables only pull', 16)],
      [seg([-1.5 * u[0], -1.5 * u[1]], [3.2 * u[0], 3.2 * u[1]], 'hint', 2, { dash: true }), note([-1.6, -1.6], 'along the cable', 14)],
      [mark([3.2 * u[0], 3.2 * u[1]], 'toward anchor')],
    ];
  },
  misconceptions: optMis<CabI>(4, (i, k) => [note([1.6, 2.9], i.order[k] === 'push' ? 'a rope can’t push' : 'runs along it', 15)]),
});

// ═════════════════════════ physics.density ═════════════════════════
// Same stuff per litre → mass ∝ volume; denser stuff → more mass per litre.
interface DensI { rhoA: number; VA: number; VB: number; k: number }
const densMB = ({ rhoA, VB, k }: DensI) => rhoA * k * VB;
const cellW = (V: number) => (V <= 3 ? V : Math.ceil(V / 2)) * 0.9, cellH = (V: number) => (V <= 3 ? 0.9 : 1.8);
function cellBlock(x0: number, V: number, level: number, role: Role): El2[] {
  const cols = V <= 3 ? V : Math.ceil(V / 2), out: El2[] = [];
  for (let j = 0; j < V; j++) {
    const cx = x0 + (j % cols) * 0.9, cy = Math.floor(j / cols) * 0.9;
    for (let l = 0; l < level; l++) out.push(rect(cx, cy, cx + 0.9, cy + 0.9, role, true, l === 0 ? 1.5 : 0));
  }
  return out;
}
const densityMass = defineProbe<DensI, number>({
  id: 'physics.density/denser-block', concept: 'physics.density', pattern: 'set-value', prompt: 'Set the mass of block B.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const rhoA = r.pick([1, 2, 3]), VA = r.int(2, 6), VB = r.int(2, 6), k = r.pick([2, 3, 0.5]);
      const mB = rhoA * k * VB;
      if (VA !== VB && Number.isInteger(mB) && mB <= 36 && mB !== rhoA * VA * k && mB !== rhoA * VB) return { rhoA, VA, VB, k };
    }
  },
  scene: (i) => scene2([-0.8, -1.6, 13.6, 4.8],
    ...cellBlock(0, i.VA, Math.round(2 * i.rhoA), 'given'), txt([cellW(i.VA) / 2, cellH(i.VA) + 0.55], 'A', 22), txt([cellW(i.VA) / 2, -0.6], `${i.rhoA * i.VA} kg`, 18),
    ...cellBlock(7.2, i.VB, Math.round(2 * i.rhoA * i.k), 'accent'), txt([7.2 + cellW(i.VB) / 2, cellH(i.VB) + 0.55], 'B', 22, 'accent'),
    txt([7.2 + cellW(i.VB) / 2, -0.6], i.k === 0.5 ? 'half as dense' : `${i.k}× as dense`, 18, 'accent'),
    txt([12.3, 4.1], 'cell = 1 L', 14, 'fixed'), txt([4.6, 4.1], 'darker = denser', 14, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 40, step: 1, start: 0, display: 'slider' }),
  truth: densMB,
  reveal: (i) => [truthText([7.2 + cellW(i.VB) + 1.4, 0.9], `${densMB(i)} kg`, 24)],
  hints: (i) => [
    [ring([cellW(i.VA) / 2, -0.6], 0.8)],
    [note([4.6, 3.3], 'mass = ρ × V', 17)],
    [note([4.6, 2.5], `A: ρ = ${i.rhoA} kg/L`, 15)],
    [note([4.6, 1.7], `B: ρ = ${n(i.rhoA * i.k)} kg/L`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, i.rhoA * i.VA * i.k), hint: () => [note([4.6, 0.6], 'B: other size', 14)] },
    { test: (p, i) => near(p, i.rhoA * i.VB), hint: () => [note([4.6, 0.6], 'B is denser', 14)] },
  ],
});

// A rod made of pieces with different densities: where is half of the mass on each side?
interface HalfI { cuts: number[]; rho: number[] }
const halfPoint = ({ cuts, rho }: HalfI) => {
  const ends = [0, ...cuts, 10], M = rho.reduce((s, p, k) => s + p * (ends[k + 1]! - ends[k]!), 0);
  let acc = 0;
  for (let k = 0; k < rho.length; k++) {
    const m = rho[k]! * (ends[k + 1]! - ends[k]!);
    if (acc + m >= M / 2) return ends[k]! + (M / 2 - acc) / rho[k]!;
    acc += m;
  }
  return 10;
};
const halfMass = defineProbe<HalfI, number>({
  id: 'physics.density/half-mass-point', concept: 'physics.density', pattern: 'place-point', prompt: 'Where is half the mass on each side?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const nseg = r.pick([2, 3]), cuts = nseg === 2 ? [r.int(2, 8)] : [r.int(2, 4), r.int(6, 8)];
      const rho = Array.from({ length: nseg }, () => r.int(1, 4));
      const x = halfPoint({ cuts, rho });
      if (new Set(rho).size === nseg && Number.isInteger(x * 2) && Math.abs(x - 5) >= 1) return { cuts, rho };
    }
  },
  scene: ({ cuts, rho }) => {
    const ends = [0, ...cuts, 10];
    return scene2([-0.9, -2.2, 10.9, 3.4],
      { k: 'numberline', from: 0, to: 10, step: 0.5, role: 'fixed' },
      ...rho.flatMap((p, k): El2[] => [
        ...Array.from({ length: p }, (_, l) => rect(ends[k]!, 0.5, ends[k + 1]!, 1.3, 'given', true, l === 0 ? 1.5 : 0)),
        txt([(ends[k]! + ends[k + 1]!) / 2, 1.85], `${p} kg/m`, 15),
      ]),
      txt([5, 2.85], 'darker = denser', 14, 'fixed'), txt([5, -1.55], 'metres', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'numberline' }),
  truth: halfPoint,
  reveal: (i) => [seg([halfPoint(i), 0.3], [halfPoint(i), 1.5], 'truth', 4), truthPoint([halfPoint(i), 0], `x = ${n(halfPoint(i))}`)],
  hints: (i) => {
    const ends = [0, ...i.cuts, 10], M = i.rho.reduce((s, p, k) => s + p * (ends[k + 1]! - ends[k]!), 0);
    const dense = i.rho.indexOf(Math.max(...i.rho)), dc = (ends[dense]! + ends[dense + 1]!) / 2, x = halfPoint(i);
    return [
      [ring([dc, 0.9], 0.7)],
      [nudge([5, -1.0], [5 + Math.sign(x - 5) * 2, -1.0], 'toward denser')],
      [bracket(Math.min(5, x), Math.max(5, x))],
      [note([5, 2.4], `total ${M} kg, half ${n(M / 2)}`, 15)],
    ];
  },
  misconceptions: [{ test: (p) => p === 5, hint: () => [note([5, -1.6], 'mass, not length', 15)] }],
});

// ═════════════════════════ physics.angular-momentum ═════════════════════════
// Constant torque for 2 s, then none: L climbs at rate τ, then stays.
interface LtI { L0: number; tau: number }
const LT_X = 2.5;
const LT_XS = xsOf(0, 4 * LT_X, 31);
const ltTruth = ({ L0, tau }: LtI) => LT_XS.map((X) => L0 + tau * Math.min(X / LT_X, 2));
const angMomSketch = defineProbe<LtI, number[]>({
  id: 'physics.angular-momentum/torque-sketch', concept: 'physics.angular-momentum', pattern: 'sketch-curve', prompt: 'Sketch the wheel’s angular momentum L(t).', difficulty: 2,
  generate: (r) => {
    for (;;) { const L0 = r.int(0, 2), tau = r.pick([1, 1.5, 2, -1]); const L2 = L0 + 2 * tau; if (L2 >= 0 && L2 <= 5.5 && L2 !== L0) return { L0, tau }; }
  },
  scene: ({ L0, tau }) => scene2([-1.6, -1.6, 15.6, 6.8],
    ...plotAxes(10.2, 0, -0.6, 6.2, 't (s)', 'L', [1, 2, 3, 4].map((t) => ({ at: t * LT_X, label: String(t) }))),
    ...yTicks([1, 2, 3, 4, 5].map((y) => ({ at: y, label: String(y) }))),
    rect(0, 0, 2 * LT_X, 6, 'accent', true, 0, { opacity: 0.35 }), txt([LT_X, 6.3], `τ = ${n(tau)} N·m`, 15, 'accent'),
    txt([3 * LT_X, 6.3], 'τ = 0', 15),
    pt([0, L0], 'given', 7, 'L(0)'),
    ...wheel([13.4, 3.2], 1.2, 0.3, 'given', 4, false), ...spinArrow([13.4, 3.2], 1.6, tau > 0 ? -0.6 : 2.2, tau > 0 ? 1.6 : 0, 'accent', 'τ'),
    txt([13.4, 0.9], 'kg·m²/s', 13, 'fixed')),
  widget: () => ({ k: 'sketch', from: 0, to: 4 * LT_X, samples: 31, yMin: -0.5, yMax: 6 }),
  truth: ltTruth,
  judge: sketchJudge(ltTruth, () => 0.5),
  reveal: ({ L0, tau }) => [poly([[0, L0], [2 * LT_X, L0 + 2 * tau], [4 * LT_X, L0 + 2 * tau]], 'truth', 3)],
  hints: ({ L0, tau }) => [
    [ring([0, L0], 0.5)],
    [nudge([0.2, L0], [1.6, L0 + Math.sign(tau) * 1.0], tau > 0 ? 'rises' : 'falls'), note([13.4, 5.9], 'dL/dt = τ', 16)],
    [seg([2 * LT_X, -0.5], [2 * LT_X, 6], 'hint', 2, { dash: true }), note([2 * LT_X + 1.6, 5.5], 'torque off', 14)],
    [mark([LT_X, L0 + tau], `${n(L0 + tau)} at 1 s`)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[30]! - (i.L0 + 4 * i.tau)) < 0.8 && Math.abs(i.tau) >= 1, hint: () => [note([7.5, 5.0], 'no torque: L stays', 15)] },
    { test: (p, i) => Math.abs(p[30]! - i.L0) < 0.4, hint: () => [note([7.5, 5.0], 'L keeps its gain', 15)] },
  ],
});

// A skater pulls her arms in: I drops, I ω stays, so ω rises.
interface SkI { I1: number; k: number; w1: number }
function skater(c: V2, armsOut: boolean, role: Role): El2[] {
  const a = armsOut ? 1.9 : 0.75;
  return [circ(c, 0.55, role, { fill: true }), seg([c[0] - a, c[1]], [c[0] + a, c[1]], role, 4), circ([c[0] - a, c[1]], 0.16, role, { fill: true }), circ([c[0] + a, c[1]], 0.16, role, { fill: true })];
}
const skaterSpin = defineProbe<SkI, number>({
  id: 'physics.angular-momentum/skater-arms-in', concept: 'physics.angular-momentum', pattern: 'place-point', prompt: 'Arms in: where is the new spin rate?', difficulty: 2,
  generate: (r) => {
    for (;;) { const k = r.pick([2, 3, 4]), I1 = k * r.pick([1, 2, 3]), w1 = r.pick([1, 1.5, 2, 3]); if (k * w1 <= 12) return { I1, k, w1 }; }
  },
  scene: ({ I1, k, w1 }) => scene2([-1.2, -2.2, 13.2, 6.4],
    ...skater([3, 4.0], true, 'given'), ...spinArrow([3, 4.0], 2.3, 0.4, 1.6, 'given'),
    txt([3, 1.8], `I = ${I1} kg·m²`, 15), txt([3, 6.0], `${n(w1)} rad/s`, 16),
    ...skater([9.6, 4.0], false, 'accent'), ...spinArrow([9.6, 4.0], 1.3, 0.4, 1.6, 'accent'),
    txt([9.6, 1.8], `I = ${n(I1 / k)} kg·m²`, 15, 'accent'), txt([9.6, 6.0], 'ω = ?', 16, 'accent'),
    arr([5.6, 4.0], [7.6, 4.0], 'fixed', 2), txt([6.6, 4.5], 'no torque', 13, 'fixed'),
    { k: 'numberline', from: 0, to: 12, step: 0.5, role: 'fixed' }, txt([6, -1.55], 'spin rate (rad/s)', 13, 'fixed'),
    pt([w1, 0], 'given', 6, 'before')),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ k, w1 }) => k * w1,
  reveal: ({ I1, k, w1 }) => [truthPoint([k * w1, 0], `${n(k * w1)} rad/s`), truthText([6.6, 2.6], `L = ${n(I1 * w1)} both`, 16)],
  hints: ({ I1, k, w1 }) => [
    [ring([3, 1.8], 0.9), ring([9.6, 1.8], 0.9)],
    [note([6.6, 2.6], 'L = I ω stays', 16)],
    [bracket(w1, 12)],
    [note([6.6, 5.6], `L = ${n(I1 * w1)}`, 16)],
  ],
  misconceptions: [
    { test: (p, { w1 }) => near(p, w1), hint: () => [note([6.6, -1.0], 'smaller I, faster', 14)] },
    { test: (p, { k, w1 }) => near(p, w1 / k), hint: () => [note([6.6, -1.0], 'L stays: ω rises', 14)] },
  ],
});

// A spinning top: gravity's torque is sideways; L moves by τ Δt (Δt = 1 s).
interface TopI { h: number; Lz: number; Lh: number; tau: number }
const TOP_H: V3[] = [[1, 0, 0], [0, 1, 0], [-1, 0, 0], [0, -1, 0]];
const topL = ({ h, Lz, Lh }: TopI): V3 => [TOP_H[h]![0] * Lh, TOP_H[h]![1] * Lh, Lz];
const topTau = ({ h, tau }: TopI): V3 => { const d = TOP_H[h]!; return [-d[1] * tau, d[0] * tau, 0]; };
const topNext = (i: TopI): V3 => { const L = topL(i), t = topTau(i); return [L[0] + t[0], L[1] + t[1], L[2]]; };
const topPrecess = defineProbe<TopI, V3>({
  id: 'physics.angular-momentum/top-torque', concept: 'physics.angular-momentum', pattern: 'place-point', prompt: 'Place the tip of L a second later.', difficulty: 4,
  generate: (r) => ({ h: r.int(0, 3), Lz: r.pick([1.5, 2]), Lh: r.pick([1, 1.5]), tau: r.pick([0.5, 1]) }),
  scene: (i) => {
    const L = topL(i), t = topTau(i), u = normalize(L), disc: V3[] = [];
    const a = normalize(cross(u, [0, 0, 1])), b = cross(u, a);
    for (let k = 0; k < 36; k++) { const ph = (2 * PI * k) / 36, c = 0.6; disc.push([u[0]! * 0.9 + c * (Math.cos(ph) * a[0]! + Math.sin(ph) * b[0]), u[1]! * 0.9 + c * (Math.cos(ph) * a[1]! + Math.sin(ph) * b[1]), u[2]! * 0.9 + c * (Math.cos(ph) * a[2]! + Math.sin(ph) * b[2])]); }
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'path3', pts: disc, closed: true, role: 'fixed' },
      ...[0, 9, 18, 27].map((k): El3 => ({ k: 'segment3', a: [0, 0, 0], b: disc[k]!, role: 'fixed' })),
      { k: 'arrow3', from: [0, 0, 0], to: L, role: 'given', width: 3, label: 'L' },
      { k: 'arrow3', from: [0, 0, 0], to: t, role: 'accent', width: 3, label: 'τ' },
      { k: 'text3', at: [0, 0, 3.0], text: 'Δt = 1 s' },
    ], { distance: 6.5, target: [0, 0, 1], yaw: 0.6 });
  },
  widget: (i) => ({ k: 'point3', start: topL(i) }),
  truth: topNext,
  tolerance: 0.25,
  reveal: (i) => [{ k: 'arrow3', from: [0, 0, 0], to: topNext(i), role: 'truth', width: 3, label: 'L new' }],
  hints: (i) => {
    const L = topL(i), t = topTau(i), circle: V3[] = [];
    const R = Math.hypot(L[0], L[1]);
    for (let k = 0; k <= 36; k++) { const ph = (2 * PI * k) / 36; circle.push([R * Math.cos(ph), R * Math.sin(ph), L[2]]); }
    return [
      [ring3(t, 0.25)],
      [note3([L[0], L[1], L[2] + 0.5], 'ΔL = τ Δt')],
      [{ k: 'path3', pts: circle, role: 'hint' }, note3([0, 0, L[2] + 0.3], 'tip stays level')],
      [nudge3(L, [L[0] + t[0] * 0.5, L[1] + t[1] * 0.5, L[2]], 'along τ')],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const L = topL(i), t = topTau(i); return Math.hypot(q[0] - L[0] + t[0], q[1] - L[1] + t[1], q[2] - L[2]) < 0.3; }, hint: () => [note3([0, 0, 3.5], 'add τ Δt')] },
    { test: (q, i) => { const t = topTau(i); return Math.hypot(q[0] - t[0], q[1] - t[1], q[2] - t[2]) < 0.3; }, hint: () => [note3([0, 0, 3.5], 'start from old L')] },
    { test: (q, i) => { const L = topL(i); return Math.hypot(q[0] - L[0], q[1] - L[1]) < 0.2 && Math.abs(q[2] - L[2]) > 0.3; }, hint: () => [note3([0, 0, 3.5], 'τ is sideways')] },
  ],
});

// ═════════════════════════ physics.potential-force ═════════════════════════
// Contour map of V: the force at a point points straight downhill, F = −∇V.
interface CtI { kind: 'bowl' | 'plane'; kx: number; ky: number; c: V2; P: V2 }
const ctF = ({ kind, kx, ky, c, P }: CtI): V2 => (kind === 'bowl' ? [-kx * (P[0] - c[0]), -ky * (P[1] - c[1])] : [-kx, -ky]);
const ctV = ({ kind, kx, ky, c }: CtI) => (p: V2) => (kind === 'bowl' ? 0.5 * kx * (p[0] - c[0]) ** 2 + 0.5 * ky * (p[1] - c[1]) ** 2 : kx * p[0] + ky * p[1]);
const contourForce = defineProbe<CtI, V2>({
  id: 'physics.potential-force/contour-arrow', concept: 'physics.potential-force', pattern: 'place-vector', prompt: 'Draw the force at the marked point.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const kind = r() < 0.75 ? 'bowl' as const : 'plane' as const;
      const kx = r.pick(kind === 'bowl' ? [0.5, 1, 2] : [-2, -1, 0, 1, 2]), ky = r.pick(kind === 'bowl' ? [0.5, 1, 2] : [-2, -1, 1, 2]);
      const c: V2 = kind === 'bowl' ? [r.int(-2, 2), r.int(-1, 1)] : [0, 0], P: V2 = [r.int(-5, 5), r.int(-3, 3)];
      const i: CtI = { kind, kx, ky, c, P }, F = ctF(i), tip = add(P, F);
      if (!Number.isInteger(F[0] * 2) || !Number.isInteger(F[1] * 2) || norm(F) < 1 || norm(F) > 4.5) continue;
      if (Math.abs(tip[0]!) > 6.3 || Math.abs(tip[1]!) > 4.1 || (kind === 'bowl' && kx === ky && r() < 0.5)) continue;
      return i;
    }
  },
  scene: (i) => {
    const els: El2[] = [];
    if (i.kind === 'bowl') {
      for (const lv of [0.5, 2, 4.5, 8, 12.5, 18]) {
        const ax = Math.sqrt((2 * lv) / i.kx), ay = Math.sqrt((2 * lv) / i.ky);
        els.push({ k: 'param', f: (s) => [i.c[0] + ax * Math.cos(s), i.c[1] + ay * Math.sin(s)], from: 0, to: 2 * PI, role: 'fixed', width: 1.5 });
        if (i.c[1] + ay < 4.1) els.push(txt([i.c[0], i.c[1] + ay + 0.25], `${lv}`, 11, 'fixed'));
      }
      els.push(pt(i.c, 'fixed', 5), txt([i.c[0] + 0.6, i.c[1] - 0.3], 'V = 0', 12, 'fixed'));
    } else {
      const g = normalize([i.kx, i.ky]), t: V2 = [-g[1]!, g[0]!];
      for (let lv = -12; lv <= 12; lv += 2) {
        const base = scale(g, lv / norm([i.kx, i.ky]));
        els.push(seg(vv(add(base, scale(t, -9))), vv(add(base, scale(t, 9))), 'fixed', 1.5));
      }
      els.push(arr([-6.6 + 0.2, -4.2 + 0.3], vv(add([-6.4, -3.9], scale(g, 1.2))), 'fixed', 1.5, 'V up'));
    }
    return scene2([-7, -4.6, 7, 4.6], ...els, pt(i.P, 'accent', 8), txt([5.4, 4.15], 'contours of V', 14, 'fixed'));
  },
  widget: (i) => ({ k: 'vector', from: i.P, snap: 0.5 }),
  truth: (i) => vv(add(i.P, ctF(i))),
  reveal: (i) => [truthArrow(i.P, vv(add(i.P, ctF(i))), 'F = −∇V')],
  hints: (i) => {
    const F = ctF(i), u = normalize(F), t: V2 = [-u[1]!, u[0]!];
    return [
      [ring(i.P, 0.5)],
      [nudge(i.P, vv(add(i.P, scale(u, 1.0))), 'downhill')],
      [seg(vv(sub(i.P, scale(t, 1.5))), vv(add(i.P, scale(t, 1.5))), 'hint', 2, { dash: true }), note([-5.4, 4.15], 'F ⊥ contour', 15)],
      [note([-5.4, 3.4], `−∂V/∂x = ${n(F[0])}`, 14), note([-5.4, 2.8], `−∂V/∂y = ${n(F[1])}`, 14)],
    ];
  },
  misconceptions: [
    { test: (q, i) => dist2(q, sub(i.P, ctF(i))) < 0.3, hint: () => [note([0, -4.15], 'force points downhill', 15)] },
    { test: (q, i) => { const d = sub(q, i.P); return norm(d) > 0.5 && Math.abs(dot(d, ctF(i))) < 0.25 * norm(d) * norm(ctF(i)); }, hint: () => [note([0, -4.15], 'cross the contours', 15)] },
  ],
});

// V(x) is drawn on top; sketch F(x) = −V′(x) underneath.
interface VfI { kind: 'bowl' | 'hill' | 'ramp'; k: number; c: number }
const VF_X = 2, VF_FY = 0.7, VF_VB = 3.6, VF_VY = 0.38;
const vfV = ({ kind, k, c }: VfI) => (x: number) => (kind === 'bowl' ? 0.5 * k * (x - c) ** 2 : kind === 'hill' ? 8 - 0.5 * k * (x - c) ** 2 : 4 + k * x);
const vfF = ({ kind, k, c }: VfI) => (x: number) => (kind === 'bowl' ? -k * (x - c) : kind === 'hill' ? k * (x - c) : -k);
const VF_XS = xsOf(-3 * VF_X, 3 * VF_X, 31);
const vfTruth = (i: VfI) => VF_XS.map((X) => VF_FY * vfF(i)(X / VF_X));
const forceSketch = defineProbe<VfI, number[]>({
  id: 'physics.potential-force/sketch-force', concept: 'physics.potential-force', pattern: 'sketch-curve', prompt: 'Sketch the force F(x) = −V′(x) below.', difficulty: 3,
  generate: (r) => {
    const kind = r.pick(['bowl', 'hill', 'ramp'] as const);
    return kind === 'ramp' ? { kind, k: r.pick([-1, -0.5, 0.5, 1]), c: 0 } : { kind, k: r.pick([0.5, 1]), c: r.int(-1, 1) };
  },
  scene: (i) => scene2([-6.8, -3.4, 6.8, 7.2],
    seg([-6.2, VF_VB], [6.2, VF_VB], 'fixed', 1.2), txt([-6.3, 6.8], 'V', 16, 'fixed'),
    ...plot((X) => VF_VB + VF_VY * vfV(i)(X / VF_X), -3 * VF_X, 3 * VF_X, 'given', 3, {}, VF_VB - 0.5, 7.2),
    ...plotAxes(6.2, 0, -3.1, 3.1, 'x', 'F').map((e) => e.k === 'arrow' && e.from[0] === 0 && e.from[1] === 0 ? { ...e, from: [-6.2, 0] as V2 } : e),
    ...[-3, -2, -1, 1, 2, 3].map((x) => txt([x * VF_X, -0.4], String(x), 12, 'fixed')),
    ...[-3, -2, -1, 0, 1, 2, 3].map((x) => seg([x * VF_X, -3.1], [x * VF_X, 7], 'fixed', 0.6, { opacity: 0.35 }))),
  widget: () => ({ k: 'sketch', from: -3 * VF_X, to: 3 * VF_X, samples: 31, yMin: -3.1, yMax: 3.1 }),
  truth: vfTruth,
  judge: sketchJudge(vfTruth, () => 0.5),
  reveal: (i) => [...plot((X) => VF_FY * vfF(i)(X / VF_X), -3 * VF_X, 3 * VF_X, 'truth', 3, {}, -3.1, 3.1), truthText([4.2, -2.6], 'F = −V′', 16)],
  hints: (i) => {
    const flat = i.kind === 'ramp' ? null : i.c;
    return [
      [flat !== null ? ring([flat * VF_X, VF_VB + VF_VY * vfV(i)(flat)], 0.5) : ring([0, VF_VB + VF_VY * 4], 0.6)],
      [note([3.6, 6.8], 'F = −slope of V', 15)],
      [flat !== null ? mark([flat * VF_X, 0], 'F = 0 here') : note([0, 2.4], 'same slope everywhere', 14)],
      [mark([((i.kind === 'ramp' ? 0 : i.c) + 1) * VF_X, VF_FY * vfF(i)((i.kind === 'ramp' ? 0 : i.c) + 1)], `F = ${n(vfF(i)((i.kind === 'ramp' ? 0 : i.c) + 1))}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, vfTruth(i).map((y) => -y)) < 0.5, hint: () => [note([0, -3.0], 'minus the slope', 15)] },
  ],
});

// ═════════════════════════ physics.centripetal ═════════════════════════
// Constant speed on a circle: acceleration ω² r, pointing at the centre.
interface CenI { r: number; w: number; q: number }
const cenP = ({ r, q }: CenI): V2 => [Math.round(r * Math.cos((q * PI) / 2)), Math.round(r * Math.sin((q * PI) / 2))];
const cenA = (i: CenI): V2 => { const P = cenP(i), a = i.w * i.w * i.r; return [(-P[0] / i.r) * a, (-P[1] / i.r) * a]; };
const cenArrow = defineProbe<CenI, V2>({
  id: 'physics.centripetal/arrow-at-moment', concept: 'physics.centripetal', pattern: 'place-vector', prompt: 'Draw the ball’s acceleration arrow now.', difficulty: 2,
  generate: (r) => {
    for (;;) { const rr = r.pick([2, 3, 4]), w = r.pick([0.5, 1, 1.5]), q = r.int(0, 3), a = w * w * rr; if (a <= 4.6 && Number.isInteger(a * 4) && !(w === 1 && r() < 0.5)) return { r: rr, w, q }; }
  },
  scene: (i) => {
    const P = cenP(i), t: V2 = [-P[1] / i.r, P[0] / i.r], v = i.w * i.r;
    return scene2([-7, -4.7, 7, 4.7], GRID,
      circ([0, 0], i.r, 'fixed', { dash: true }), pt([0, 0], 'fixed', 5),
      circ(P, 0.22, 'given', { fill: true }), arr(P, vv(add(P, scale(t, Math.min(2, v * 0.6)))), 'given', 2.5, 'v'),
      txt([-5.2, 4.2], `ω = ${n(i.w)} rad/s`, 17), txt([-5.2, 3.4], `r = ${i.r} m`, 17), txt([5.0, 4.2], 'square: 1 m/s²', 13, 'fixed'));
  },
  widget: (i) => ({ k: 'vector', from: cenP(i), snap: 0.25 }),
  truth: (i) => vv(add(cenP(i), cenA(i))),
  reveal: (i) => [truthArrow(cenP(i), vv(add(cenP(i), cenA(i))), `${n(i.w * i.w * i.r)} m/s²`)],
  hints: (i) => {
    const P = cenP(i), u: V2 = [-P[0] / i.r, -P[1] / i.r];
    return [
      [ring([0, 0], 0.4)],
      [nudge(P, vv(add(P, scale(u, 1))), 'toward centre')],
      [seg(P, vv(add(P, scale(u, 6))), 'hint', 2, { dash: true }), note([5.0, 3.4], 'a = ω² r', 17)],
      [note([5.0, 2.6], `${n(i.w)}² × ${i.r} = ?`, 15)],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const d = sub(q, cenP(i)), P = cenP(i); return norm(d) > 0.3 && Math.abs(dot(d, P)) < 0.3 * norm(d) * i.r; }, hint: () => [note([0, -4.2], 'not along v', 15)] },
    { test: (q, i) => { const d = sub(q, cenP(i)); return dot(d, cenP(i)) > 0.3; }, hint: () => [note([0, -4.2], 'pulled inward', 15)] },
    { test: (q, i) => i.w !== 1 && dist2(q, [0, 0]) < 0.2, hint: () => [note([0, -4.2], 'length is ω² r', 15)] },
  ],
});

// Spin faster (and maybe change radius): a = ω² r scales.
interface CenSI { a1: number; kw: number; kr: number }
const CEN_CASES: CenSI[] = [];
for (const a1 of [1, 2, 3, 4]) for (const kw of [2, 3, 0.5]) for (const kr of [1, 2, 0.5]) {
  const a2 = a1 * kw * kw * kr; if (a2 <= 20 && Number.isInteger(a2 * 2) && a2 !== a1 * kw * kr && a2 !== a1) CEN_CASES.push({ a1, kw, kr });
}
const KW_LAB: Record<string, string> = { '2': '2ω', '3': '3ω', '0.5': 'ω/2' }, KR_LAB: Record<string, string> = { '1': 'r', '2': '2r', '0.5': 'r/2' };
const cenScale = defineProbe<CenSI, number>({
  id: 'physics.centripetal/spin-faster', concept: 'physics.centripetal', pattern: 'place-point', prompt: 'Where is the new inward acceleration?', difficulty: 3,
  generate: (r) => r.pick(CEN_CASES),
  scene: ({ a1, kw, kr }) => scene2([-1.2, -2.2, 21.2, 7.2],
    circ([4, 4.3], 1.2, 'fixed', { dash: true }), pt([4, 4.3], 'fixed', 4), circ([5.2, 4.3], 0.2, 'given', { fill: true }), ...spinArrow([4, 4.3], 1.6, 0.3, 1.5, 'given'),
    txt([4, 6.5], 'ω, r', 18), txt([1.4, 4.3], 'before', 14, 'fixed'),
    circ([15, 4.3], 1.2 * kr, 'fixed', { dash: true }), pt([15, 4.3], 'fixed', 4), circ([15 + 1.2 * kr, 4.3], 0.2, 'accent', { fill: true }), ...spinArrow([15, 4.3], 1.2 * kr + 0.4, 0.3, 1.5, 'accent'),
    txt([15, 6.7], `${KW_LAB[String(kw)]}, ${KR_LAB[String(kr)]}`, 18, 'accent'), txt([18.6, 4.3], 'after', 14, 'accent'),
    seg([0, -0.2], [0, 2.0], 'fixed', 1.5), hbar(0, a1, 1.4, 0.45, 'given'), txt([a1 + 1.6, 1.4], `${a1} m/s²`, 14),
    { k: 'numberline', from: 0, to: 20, step: 0.5, role: 'fixed' }, txt([10, -1.55], 'inward acceleration (m/s²)', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 20, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ a1, kw, kr }) => a1 * kw * kw * kr,
  reveal: ({ a1, kw, kr }) => [hbar(0, a1 * kw * kw * kr, 0.5, 0.3, 'truth'), truthText([a1 * kw * kw * kr + 1.6, 0.75], `${n(a1 * kw * kw * kr)} m/s²`, 15)],
  hints: ({ a1, kw, kr }) => [
    [ring([15, 6.7], 1.0)],
    [note([9.5, 6.1], 'a = ω² r', 18)],
    [kw * kw * kr > 1 ? bracket(a1, Math.min(20, a1 * kw * kw * kr + 2)) : bracket(0, a1)],
    [note([9.5, 5.2], `× ${n(kw)}² × ${n(kr)}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, i.a1 * i.kw * i.kr), hint: () => [note([9.5, 3.0], 'ω is squared', 15)] },
    { test: (p, i) => near(p, i.a1), hint: () => [note([9.5, 3.0], 'it changes', 15)] },
  ],
});

// ═════════════════════════ physics.energy-partials ═════════════════════════
// T − V over the (q, q̇) plane; hold q still and read the slope in the q̇ direction: m q̇.
interface PartI { m: number; k: number; q0: number; qd0: number }
const PX = (q: number) => -4 + q * 0.9, PY = (qd: number) => qd * 0.9;           // phase plane
const SX = (qd: number) => 4.4 + qd * 0.9, SY = (f: number) => -0.2 + f * 0.32;  // slice plot
const partL = ({ m, k, q0 }: PartI) => (qd: number) => 0.5 * m * qd * qd - 0.5 * k * q0 * q0;
const partialSlope = defineProbe<PartI, number>({
  id: 'physics.energy-partials/slope-in-qdot', concept: 'physics.energy-partials', pattern: 'set-value', prompt: 'Slope of T − V along q̇?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const m = r.pick([1, 2]), k = r.pick([1, 2]), q0 = r.pick([-2, -1, 1, 2]), qd0 = r.pick([-3, -2, -1, 1, 2, 3]);
      if (Math.abs(m * qd0) <= 6 && m * qd0 !== -k * q0 && m * qd0 !== 0.5 * m * qd0 * qd0) return { m, k, q0, qd0 };
    }
  },
  scene: (i) => {
    const f = partL(i);
    return scene2([-7.6, -3.8, 8.4, 4.4],
      arr([PX(-3.3), 0], [PX(3.4), 0], 'fixed', 1.5), arr([PX(0), PY(-3.5)], [PX(0), PY(3.6)], 'fixed', 1.5),
      txt([PX(3.4), -0.4], 'q', 15, 'fixed'), txt([PX(0) - 0.4, PY(3.6)], 'q̇', 15, 'fixed'),
      ...[-3, -2, -1, 1, 2, 3].flatMap((v): El2[] => [txt([PX(v), -0.35], String(v), 11, 'fixed'), txt([PX(0) - 0.3, PY(v)], String(v), 11, 'fixed')]),
      seg([PX(i.q0), PY(-3.4)], [PX(i.q0), PY(3.4)], 'fixed', 1.5, { dash: true }),
      pt([PX(i.q0), PY(i.qd0)], 'accent', 8),
      arr([SX(-3.4), SY(0)], [SX(3.6), SY(0)], 'fixed', 1.5), txt([SX(3.6), SY(0) - 0.4], 'q̇', 15, 'fixed'),
      ...[-3, -2, -1, 1, 2, 3].map((v) => txt([SX(v), SY(0) - 0.35], String(v), 11, 'fixed')),
      arr([SX(0), SY(-1.5)], [SX(0), SY(10)], 'fixed', 1.2), txt([SX(0) + 0.75, SY(10)], 'T − V', 13, 'fixed'),
      ...[2, 4, 6, 8].map((v) => txt([SX(0) - 0.3, SY(v)], String(v), 11, 'fixed')),
      ...plot((X) => SY(f((X - 4.4) / 0.9)), SX(-3.3), SX(3.3), 'given', 3, {}, -3.8, 4.4),
      pt([SX(i.qd0), SY(f(i.qd0))], 'accent', 8),
      txt([SX(0), 3.9], `slice at q = ${i.q0}`, 15),
      txt([0.4, -3.3], `T − V = ½·${i.m}·q̇² − ½·${i.k}·q²`, 17));
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: -8, display: 'slider' }),
  truth: ({ m, qd0 }) => m * qd0,
  reveal: (i) => {
    const s = i.m * i.qd0, P: V2 = [SX(i.qd0), SY(partL(i)(i.qd0))], d = normalize([0.9, 0.32 * s]);
    return [seg(vv(sub(P, scale(d, 1.6))), vv(add(P, scale(d, 1.6))), 'truth', 3), truthText([SX(0), -2.7], `slope = m q̇ = ${s}`, 16)];
  },
  hints: (i) => [
    [ring([SX(i.qd0), SY(partL(i)(i.qd0))], 0.5)],
    [note([PX(0), 3.9], 'hold q still', 15), nudge([PX(i.q0) + 0.4, PY(i.qd0)], [PX(i.q0) + 0.4, PY(i.qd0) + 1.0])],
    [note([SX(0), -1.3], i.qd0 > 0 ? 'rising here: > 0' : 'falling here: < 0', 15)],
    [note([SX(0), -2.0], '∂(½ m q̇²)/∂q̇', 15)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, 0.5 * i.m * i.qd0 * i.qd0) || near(p, Math.round(partL(i)(i.qd0))), hint: () => [note([0.4, -2.6], 'slope, not height', 15)] },
    { test: (p, i) => near(p, -i.k * i.q0), hint: () => [note([0.4, -2.6], 'that is ∂/∂q', 15)] },
  ],
});

// Move the state straight up (q̇ only) or sideways (q only): which energy changes?
type EK = 'T' | 'V' | 'both' | 'none';
interface MoveI { dir: 'up' | 'side'; q0: number; qd0: number; step: number; order: EK[]; answer: number }
const ePair = (q: number, qd: number) => ({ T: 0.5 * qd * qd, V: 0.5 * q * q });
function barsPic(before: { T: number; V: number }, after: { T: number; V: number }): Scene2 {
  const S = 0.6;
  return scene2([-2.2, -1.0, 5.4, 3.0],
    seg([-0.6, 0], [3.8, 0], 'fixed', 1.5),
    rect(0, 0, 1, Math.max(0.05, before.T * S), 'fixed', false, 1.5, { dash: true }), rect(0.1, 0, 0.9, Math.max(0.05, after.T * S), 'given', true, 2),
    rect(2.2, 0, 3.2, Math.max(0.05, before.V * S), 'fixed', false, 1.5, { dash: true }), rect(2.3, 0, 3.1, Math.max(0.05, after.V * S), 'given', true, 2),
    txt([0.5, -0.6], 'T', 18), txt([2.7, -0.6], 'V', 18));
}
const moveWhich = defineProbe<MoveI, number>({
  id: 'physics.energy-partials/move-one-input', concept: 'physics.energy-partials', pattern: 'pick-picture', prompt: 'The state moves. Which energy changes?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const dir = r.pick(['up', 'side'] as const), q0 = r.int(-3, 3), qd0 = r.int(-3, 3), step = r.sign() * r.pick([1, 2]);
      const moved = dir === 'up' ? qd0 : q0, still = dir === 'up' ? q0 : qd0;
      if (Math.abs(moved + step) > 3 || Math.abs((moved + step) ** 2 - moved ** 2) < 3 || Math.abs(still) < 2) continue;
      const order = r.shuffle(['T', 'V', 'both', 'none'] as EK[]);
      return { dir, q0, qd0, step, order, answer: order.indexOf(dir === 'up' ? 'T' : 'V') };
    }
  },
  scene: (i) => {
    const P: V2 = [i.q0, i.qd0], Q: V2 = i.dir === 'up' ? [i.q0, i.qd0 + i.step] : [i.q0 + i.step, i.qd0];
    return scene2([-6.4, -4.2, 6.4, 4.2], GRID,
      txt([3.75, -0.4], 'q', 15, 'fixed'), txt([-0.45, 3.75], 'q̇', 15, 'fixed'),
      pt(P, 'given', 8), arr(P, Q, 'accent', 3.5), pt(Q, 'accent', 6),
      ...[-3, -2, -1, 1, 2, 3].flatMap((v): El2[] => [txt([v, -0.35], String(v), 11, 'fixed'), txt([-0.3, v], String(v), 11, 'fixed')]),
      txt([-4.6, 3.7], 'T = ½ q̇²', 17), txt([-4.6, 2.9], 'V = ½ q²', 17),
      txt([-4.6, -2.9], 'dashed = before', 14, 'fixed'), txt([-4.6, -3.5], 'solid = after', 14, 'fixed'));
  },
  widget: (i) => {
    const b = ePair(i.q0, i.qd0), moved = i.dir === 'up' ? ePair(i.q0, i.qd0 + i.step) : ePair(i.q0 + i.step, i.qd0);
    const dT = moved.T - b.T || moved.V - b.V, dV = moved.V - b.V || moved.T - b.T;
    const pics: Record<EK, { T: number; V: number }> = { T: { T: b.T + dT, V: b.V }, V: { T: b.T, V: b.V + dV }, both: { T: b.T + dT, V: b.V + dV }, none: b };
    return { k: 'choice', options: i.order.map((k) => barsPic(b, pics[k])) };
  },
  truth: (i) => i.answer,
  reveal: (i) => [truthText([4.4, 3.7], i.dir === 'up' ? 'only T changes' : 'only V changes', 17)],
  hints: (i) => {
    const Q: V2 = i.dir === 'up' ? [i.q0, i.qd0 + i.step] : [i.q0 + i.step, i.qd0];
    return [
      [ring(Q, 0.45)],
      [note([4.4, 3.7], i.dir === 'up' ? 'only q̇ changes' : 'only q changes', 15)],
      [note([4.4, 2.9], 'T needs q̇ only', 14), note([4.4, 2.3], 'V needs q only', 14)],
      [note([4.4, -3.6], i.dir === 'up' ? `q̇: ${i.qd0} → ${i.qd0 + i.step}` : `q: ${i.q0} → ${i.q0 + i.step}`, 15)],
    ];
  },
  misconceptions: optMis<MoveI>(4, (i, k) => [note([-4.6, -2.1], i.order[k] === 'none' ? 'something moved' : i.order[k] === 'both' ? 'one input held' : 'wrong input', 15)]),
});

// Mass on a spring at state (q, q̇): match ∂T/∂q̇ (momentum) and −∂V/∂q (force) to arrows.
type MatchK = 'right' | 'flipF' | 'swap' | 'flipP';
interface MatchI { m: number; k: number; q: number; qd: number; order: MatchK[]; answer: number }
const REST_X = 0;
function springPic(i: MatchI, kind: MatchK | null): Scene2 {
  const bx = REST_X + i.q * 0.8, y = 0;
  const p = i.m * i.qd, F = -i.k * i.q;
  const arrows: [number, number][] = kind === 'right' ? [[p, F]] : kind === 'flipF' ? [[p, -F]] : kind === 'swap' ? [[F, p]] : kind === 'flipP' ? [[-p, F]] : [];
  const els: El2[] = [
    seg([-5.2, -0.7], [-5.2, 0.7], 'fixed', 4), poly(springPts([-5.2, y], [bx - 0.5, y], 7, 0.25), 'given', 2),
    rect(bx - 0.5, -0.5, bx + 0.5, 0.5, 'given', true, 2), seg([REST_X, -1.1], [REST_X, 1.1], 'fixed', 1.2, { dash: true }),
  ];
  for (const [pp, ff] of arrows) {
    els.push(arr([bx, 0.95], [bx + 0.6 * pp, 0.95], 'accent', 3.5, 'p'), arr([bx, -0.95], [bx + 0.6 * ff, -0.95], 'given', 3.5, 'F'));
  }
  return scene2([-5.8, -2.0, 6.6, 2.0], ...els);
}
const matchPF = defineProbe<MatchI, number>({
  id: 'physics.energy-partials/momentum-and-force', concept: 'physics.energy-partials', pattern: 'pick-picture', prompt: 'Which arrows show ∂T/∂q̇ and −∂V/∂q?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const m = r.pick([1, 2]), k = r.pick([1, 2]), q = r.pick([-3, -2, -1, 1, 2, 3]), qd = r.pick([-3, -2, -1, 1, 2, 3]);
      const p = m * qd, F = -k * q;
      if (Math.abs(p) === Math.abs(F) || Math.abs(p) > 6 || Math.abs(F) > 6 || Math.abs(p) < 2 || Math.abs(F) < 2 || Math.sign(p) === Math.sign(F) && r() < 0.5) continue;
      const order = r.shuffle(['right', 'flipF', 'swap', 'flipP'] as MatchK[]);
      return { m, k, q, qd, order, answer: order.indexOf('right') };
    }
  },
  scene: (i) => {
    const sc = springPic(i, null), bx = REST_X + i.q * 0.8;
    return { ...sc, els: [...sc.els,
      arr([bx, 0.75], [bx + 0.35 * i.qd, 0.75], 'fixed', 2, `q̇ = ${i.qd}`), txt([REST_X, 1.35], 'rest', 13, 'fixed'),
      txt([3.4, 1.7], `m = ${i.m}, k = ${i.k}`, 15), txt([-2.6, 1.7], `q = ${i.q}`, 15)] };
  },
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => springPic(i, k)) }),
  truth: (i) => i.answer,
  reveal: (i) => [truthText([0, -1.75], `p = ${i.m * i.qd}, F = ${-i.k * i.q}`, 17)],
  hints: (i) => [
    [ring([REST_X + i.q * 0.8, 0], 0.7)],
    [note([3.4, -1.0], '∂T/∂q̇ = m q̇', 15)],
    [note([3.4, -1.6], '−∂V/∂q = −k q', 15)],
    [nudge([REST_X + i.q * 0.8, -1.3], [REST_X + i.q * 0.8 - Math.sign(i.q) * 1.2, -1.3], 'F toward rest')],
  ],
  misconceptions: optMis<MatchI>(4, (i, k) => [note([0, -1.75], i.order[k] === 'flipF' ? 'spring pulls back' : i.order[k] === 'swap' ? 'p goes with q̇' : 'p points with q̇', 15)]),
});

// ═════════════════════════ physics.stationary-action ═════════════════════════
// Thrown up, caught 2 s later: which height curve makes the action stationary (the real one)?
type PathK = 'true' | 'flat' | 'tall' | 'low' | 'kink';
interface PathI { order: PathK[]; answer: number }
const PATH_F: Record<PathK, (t: number) => number> = {
  true: (t) => 5 * t * (2 - t), flat: () => 0, tall: (t) => 10 * t * (2 - t), low: (t) => 2.5 * t * (2 - t), kink: (t) => 5 * (1 - Math.abs(t - 1)),
};
const pathPic = (k: PathK): Scene2 => scene2([-1.0, -0.9, 7.0, 5.6],
  seg([0, 0], [6.6, 0], 'fixed', 1.4), seg([0, 0], [0, 5.3], 'fixed', 1.4),
  ...[2.5, 5].map((y) => seg([-0.1, y], [0.1, y], 'fixed', 1.2)), txt([-0.45, 2.5], '5', 13, 'fixed'), txt([-0.5, 5], '10', 13, 'fixed'),
  ...plot((X) => 0.5 * PATH_F[k](X / 3), 0, 6, 'given', 3), pt([0, 0], 'given', 4), pt([6, 0], 'given', 4));
const pickPath = defineProbe<PathI, number>({
  id: 'physics.stationary-action/pick-path', concept: 'physics.stationary-action', pattern: 'pick-picture', prompt: 'Which height curve has stationary action?', difficulty: 3,
  generate: (r) => {
    const wrong = r.shuffle(['flat', 'tall', 'low', 'kink'] as PathK[]).slice(0, 3), order = r.shuffle(['true', ...wrong] as PathK[]);
    return { order, answer: order.indexOf('true') };
  },
  scene: () => scene2([-1.4, -2.2, 6.4, 7.2],
    seg([0, 0], [5, 0], 'fixed', 1.5), seg([0, 0], [0, 6.6], 'fixed', 1.5), txt([5.3, -0.4], 't (s)', 14, 'fixed'), txt([-0.6, 6.6], 'y (m)', 14, 'fixed'),
    ...[2.5, 5].map((y) => seg([-0.08, y], [0.08, y], 'fixed', 1.2)), txt([-0.4, 2.5], '5', 12, 'fixed'), txt([-0.45, 5], '10', 12, 'fixed'),
    pt([0, 0], 'accent', 8, 'thrown'), pt([4, 0], 'accent', 8, 'caught'), txt([2, -0.55], '1', 12, 'fixed'), txt([4, -0.55], '2', 12, 'fixed'),
    txt([2, -1.5], 'S = ∫ (T − V) dt', 18), txt([5.0, 1.4], 'g = 10 m/s²', 15)),
  widget: (i) => ({ k: 'choice', options: i.order.map(pathPic) }),
  truth: (i) => i.answer,
  reveal: () => [...plot((X) => 0.5 * PATH_F.true(X / 2), 0, 4, 'truth', 3), truthText([2, 3.2], 'ÿ = −10 all along', 15)],
  hints: () => [
    [ring([0, 0], 0.5), ring([4, 0], 0.5)],
    [note([2, 5.6], 'real path: m ÿ = −m g', 15)],
    [note([2, 4.9], 'smooth, top at 1 s', 15)],
    [note([2, 4.2], 'rises 10 m/s × 1 s', 14), note([2, 3.5], 'average 5 m/s up', 14)],
  ],
  misconceptions: optMis<PathI>(4, (i, k) => [note([2, 6.4], i.order[k] === 'flat' ? 'it was thrown up' : i.order[k] === 'kink' ? 'kinks aren’t stationary' : 'ÿ must be −10', 15)]),
});

// Euler–Lagrange for L = ½ m ẋ² − V(x): pick the equation of motion.
interface ElCase { V: string; dV: string; f: (x: number) => number }
const EL_CASES: ElCase[] = [
  { V: 'V = 3x²', dV: '6x', f: (x) => 3 * x * x }, { V: 'V = 5x', dV: '5', f: (x) => 5 * x }, { V: 'V = x³', dV: '3x²', f: (x) => x ** 3 },
  { V: 'V = 2x⁴', dV: '8x³', f: (x) => 2 * x ** 4 }, { V: 'V = −4x', dV: '−4', f: (x) => -4 * x }, { V: 'V = x²/2', dV: 'x', f: (x) => x * x / 2 },
];
type ElK = 'right' | 'plus' | 'noDeriv' | 'noLeft';
interface ElI { c: number; order: ElK[]; answer: number }
const neg = (s: string) => (s.startsWith('−') ? s.slice(1) : `−${s}`);
const elText = (c: ElCase, k: ElK) => {
  const rhs = k === 'right' ? neg(c.dV) : k === 'plus' ? c.dV : k === 'noDeriv' ? neg(c.V.slice(4)) : neg(c.dV);
  return `${k === 'noLeft' ? '0' : 'm ẍ'} = ${rhs.replace(/^−−/, '')}`;
};
const elPick = defineProbe<ElI, number>({
  id: 'physics.stationary-action/el-equation', concept: 'physics.stationary-action', pattern: 'pick-picture', prompt: 'Which equation does Euler–Lagrange give?', difficulty: 3,
  generate: (r) => { const c = r.int(0, EL_CASES.length - 1), order = r.shuffle(['right', 'plus', 'noDeriv', 'noLeft'] as ElK[]); return { c, order, answer: order.indexOf('right') }; },
  scene: ({ c }) => {
    const C = EL_CASES[c]!, mx = Math.max(...[-1.5, -1, 0, 1, 1.5].map((x) => Math.abs(C.f(x)))) || 1;
    return scene2([-6.4, -3.2, 6.4, 3.4],
      txt([-3, 2.6], 'L = ½ m ẋ² − V', 22), txt([-3, 1.4], C.V, 26, 'accent'),
      txt([-3, -0.2], 'd/dt ∂L/∂ẋ = ∂L/∂x', 17), txt([-3, -1.4], 'gives: m ẍ = ?', 17),
      seg([1.4, 0], [6, 0], 'fixed', 1.2), seg([3.7, -2.6], [3.7, 2.6], 'fixed', 1.2), txt([6, -0.35], 'x', 13, 'fixed'), txt([4.0, 2.7], 'V', 13, 'fixed'),
      ...plot((X) => (2.4 * C.f((X - 3.7) / 1.5)) / mx, 1.4, 6, 'given', 3, {}, -2.6, 2.6));
  },
  widget: ({ c, order }) => ({ k: 'choice', options: order.map((k) => scene2([-3, -1.2, 3, 1.2], txt([0, 0], elText(EL_CASES[c]!, k), 26))) }),
  truth: (i) => i.answer,
  reveal: ({ c }) => [truthText([-3, -2.5], elText(EL_CASES[c]!, 'right'), 22)],
  hints: ({ c }) => [
    [ring([-3, 1.4], 0.75)],
    [note([-3, -2.5], '∂L/∂ẋ = m ẋ', 16)],
    [note([3.7, -2.9], '∂L/∂x = −V′', 16)],
    [note([3.7, 3.1], `V′ = ${EL_CASES[c]!.dV}`, 16)],
  ],
  misconceptions: optMis<ElI>(4, (i, k) => [note([0, -2.9], i.order[k] === 'plus' ? 'force runs downhill' : i.order[k] === 'noDeriv' ? 'use V′, not V' : 'd/dt m ẋ = m ẍ', 15)]),
});

// Bump the true path by ε·η(t): the action has a flat bottom at ε = 0 and grows like ε².
interface ActI { S0: number; c: number }
const ACT_X = 2.5;
const ACT_XS = xsOf(-2 * ACT_X, 2 * ACT_X, 31);
const actTruth = ({ S0, c }: ActI) => ACT_XS.map((X) => S0 + c * (X / ACT_X) ** 2);
const actionBowl = defineProbe<ActI, number[]>({
  id: 'physics.stationary-action/action-vs-bump', concept: 'physics.stationary-action', pattern: 'sketch-curve', prompt: 'Sketch the action S against the bump ε.', difficulty: 4,
  generate: (r) => ({ S0: r.pick([-2, -1, 0, 1]), c: r.pick([0.5, 1]) }),
  scene: ({ S0, c }) => scene2([-6.2, -3.4, 10.6, 6.4],
    arr([-5.4, 0], [5.6, 0], 'fixed', 1.5), arr([0, -3], [0, 6], 'fixed', 1.5), txt([5.7, -0.4], 'ε', 16, 'fixed'), txt([-0.4, 6.0], 'S', 16, 'fixed'),
    ...[-2, -1, 1, 2].map((e) => txt([e * ACT_X, -0.4], String(e), 12, 'fixed')),
    ...[-2, 2, 4].map((y) => txt([-0.4, y], String(y), 12, 'fixed')),
    pt([0, S0], 'accent', 8, 'true path'), pt([ACT_X, S0 + c], 'given', 7, 'ε = 1'),
    seg([6.4, 0.6], [10.2, 0.6], 'fixed', 1.2), ...plot((X) => 0.6 + 3.4 * ((X - 6.4) / 3.8) * (1 - (X - 6.4) / 3.8) * 1.0, 6.4, 10.2, 'given', 2.5),
    ...plot((X) => 0.6 + 3.4 * ((X - 6.4) / 3.8) * (1 - (X - 6.4) / 3.8) + 0.8 * Math.sin((PI * (X - 6.4)) / 3.8), 6.4, 10.2, 'fixed', 2, { dash: true }),
    txt([8.3, 5.0], 'path + ε·bump', 14), txt([8.3, -0.2], 'same ends', 13, 'fixed')),
  widget: () => ({ k: 'sketch', from: -2 * ACT_X, to: 2 * ACT_X, samples: 31, yMin: -3, yMax: 5.8 }),
  truth: actTruth,
  judge: sketchJudge(actTruth, () => 0.55),
  reveal: (i) => [...plot((X) => i.S0 + i.c * (X / ACT_X) ** 2, -2 * ACT_X, 2 * ACT_X, 'truth', 3), truthText([-3, 5.6], 'flat at ε = 0', 16)],
  hints: ({ S0, c }) => [
    [ring([0, S0], 0.5)],
    [seg([-1.4, S0], [1.4, S0], 'hint', 3), note([-3, 5.6], 'stationary: flat here', 15)],
    [mark([-ACT_X, S0 + c], 'same as ε = 1')],
    [mark([2 * ACT_X, S0 + 4 * c], '× 4 at ε = 2')],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, ACT_XS.map((X) => i.S0 + i.c * (X / ACT_X))) < 0.6, hint: () => [note([-3, 4.8], 'no slope at ε = 0', 15)] },
    { test: (p, i) => rms(p, actTruth(i).map((y) => 2 * i.S0 - y)) < 0.6, hint: () => [note([-3, 4.8], 'bumps add action', 15)] },
  ],
});

// ═════════════════════════ physics.static-friction-limit ═════════════════════════
// The largest sideways push static friction can resist: μ N.
interface MuNI { N: number; mu: number }
const muMax = defineProbe<MuNI, number>({
  id: 'physics.static-friction-limit/largest-push', concept: 'physics.static-friction-limit', pattern: 'place-point', prompt: 'Largest push the block can resist?', difficulty: 2,
  generate: (r) => {
    for (;;) { const N = r.pick([10, 20, 30, 40, 50]), mu = r.pick([0.2, 0.25, 0.3, 0.4, 0.5, 0.6, 0.8]), f = N * mu; if (f <= 30 && Number.isInteger(f * 2) && f !== N / 2 || (f <= 30 && r() < 0.1 && Number.isInteger(f * 2))) return { N, mu }; }
  },
  scene: ({ N, mu }) => scene2([-1.4, -2.2, 31.4, 9.8],
    ...ground(-1, 31, 2.2), ...block([22, 2.2], 5, 3.2, 'given'),
    arr([22, 5.4], [22, 8.6], 'given', 2.5), txt([24.6, 8.0], `N = ${N} N`, 17),
    arr([12, 3.8], [19.3, 3.8], 'accent', 3), txt([15.4, 5.0], 'push = ?', 17, 'accent'), txt([6, 7.2], `μ = ${mu}`, 22),
    { k: 'numberline', from: 0, to: 30, step: 1, role: 'fixed' }, txt([15, -1.55], 'push (N)', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ N, mu }) => N * mu,
  reveal: ({ N, mu }) => [truthPoint([N * mu, 0], `${n(N * mu)} N`), truthText([6, 5.6], `${mu} × ${N} = ${n(N * mu)}`, 18)],
  hints: ({ N, mu }) => [
    [ring([6, 7.2], 1.3)],
    [note([6, 5.3], 'limit = μ N', 18)],
    [bracket(0, Math.min(30, N))],
    [note([6, 4.4], `${mu} × ${N}`, 17)],
  ],
  misconceptions: [
    { test: (p, { N }) => near(p, N) && N <= 30, hint: () => [note([6, 3.4], 'times μ', 15)] },
    { test: (p, { N, mu }) => Math.abs(p - N / mu) < 0.3, hint: () => [note([6, 3.4], 'μ × N, not ÷', 15)] },
  ],
});

// Raise the push slowly: friction matches it until μN, then the block slides (friction stays μN).
interface FpI { lim: number }
const FP_X = 0.5, FP_Y = 0.4;
const FP_XS = xsOf(0, 20 * FP_X, 31);
const fpTruth = ({ lim }: FpI) => FP_XS.map((X) => FP_Y * Math.min(X / FP_X, lim));
const frictionRamp = defineProbe<FpI, number[]>({
  id: 'physics.static-friction-limit/friction-vs-push', concept: 'physics.static-friction-limit', pattern: 'sketch-curve', prompt: 'Sketch the friction force as the push grows.', difficulty: 3,
  generate: (r) => ({ lim: r.pick([6, 8, 10, 12]) }),
  scene: ({ lim }) => scene2([-1.6, -1.4, 12.4, 7.4],
    ...plotAxes(10.4, 0, 0, 6.0, 'push (N)', 'friction', [4, 8, 12, 16, 20].map((p) => ({ at: p * FP_X, label: String(p) }))),
    ...yTicks([4, 8, 12].map((f) => ({ at: f * FP_Y, label: String(f) }))),
    txt([7.5, 6.8], `μ N = ${lim} N`, 18), ...ground(5.8, 9.4, 5.2), ...block([7.6, 5.2], 1.2, 0.8, 'given'), arr([5.6, 5.6], [6.95, 5.6], 'accent', 2.5)),
  widget: () => ({ k: 'sketch', from: 0, to: 20 * FP_X, samples: 31, yMin: 0, yMax: 6 }),
  truth: fpTruth,
  judge: sketchJudge(fpTruth, () => 0.45),
  reveal: ({ lim }) => [poly([[0, 0], [lim * FP_X, lim * FP_Y], [20 * FP_X, lim * FP_Y]], 'truth', 3), truthText([lim * FP_X, lim * FP_Y + 0.6], 'slips', 15)],
  hints: ({ lim }) => [
    [ring([0, 0], 0.5), note([1.4, -0.9], 'no push, none', 13)],
    [seg([0, 0], [3 * FP_X, 3 * FP_Y], 'hint', 3), note([2.4, 2.4], 'grips: f = push', 14)],
    [mark([lim * FP_X, lim * FP_Y], 'slips here')],
    [seg([lim * FP_X, lim * FP_Y], [10, lim * FP_Y], 'hint', 2, { dash: true }), note([8.5, lim * FP_Y - 0.5], 'then μ N', 14)],
  ],
  misconceptions: [
    { test: (p) => p[30]! > 0.6 * 20 * FP_Y * 0.9 && p[30]! > p[20]! + 0.3, hint: () => [note([7.5, 6.1], 'friction has a limit', 14)] },
    { test: (p, { lim }) => Math.abs(p[2]! - lim * FP_Y) < 0.6, hint: () => [note([7.5, 6.1], 'small push, small f', 14)] },
  ],
});

// Same push on four contacts: which one slips (μ N below the push)?
interface Pair { name: string; mu: number }
const PAIRS: Pair[] = [
  { name: 'steel/steel', mu: 0.5 }, { name: 'wood/wood', mu: 0.3 }, { name: 'rubber/concrete', mu: 1.0 }, { name: 'ice/steel', mu: 0.05 },
  { name: 'metal/wood', mu: 0.4 }, { name: 'rubber/wood', mu: 0.8 }, { name: 'teflon/steel', mu: 0.1 },
];
interface SlipI { P: number; picks: { p: number; N: number }[]; answer: number }
const slipPic = (pr: Pair, N: number): Scene2 => scene2([-2.6, -1.9, 2.6, 2.6],
  ...ground(-2.4, 2.4, 0), ...block([0.3, 0], 1.6, 1.0, 'given'), arr([-2.2, 0.5], [-0.55, 0.5], 'accent', 3),
  arr([0.3, 1.0], [0.3, 1.25 + N / 90], 'fixed', 2), txt([0.3, 2.3], `N = ${N} N`, 16),
  txt([0, -0.7], pr.name, 15), txt([0, -1.45], `μ = ${pr.mu}`, 16));
const whichSlips = defineProbe<SlipI, number>({
  id: 'physics.static-friction-limit/which-slips', concept: 'physics.static-friction-limit', pattern: 'pick-picture', prompt: 'Same push P on each. Which one slips?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const idx = r.shuffle(PAIRS.map((_, k) => k)).slice(0, 4), picks = idx.map((p) => ({ p, N: r.pick([10, 20, 40, 60]) }));
      const lim = picks.map((x) => PAIRS[x.p]!.mu * x.N), P = r.pick([4, 5, 6, 8, 10, 12, 15]);
      const slip = lim.map((l) => l < P - 0.5), hold = lim.map((l) => l >= P + 0.5);
      if (slip.filter(Boolean).length !== 1 || slip.some((s, k) => !s && !hold[k])) continue;
      const a = slip.indexOf(true), mus = picks.map((x) => PAIRS[x.p]!.mu);
      if (mus[a] === Math.min(...mus) && r() < 0.6) continue; // usually the slipper is not simply the lowest μ
      return { P, picks, answer: a };
    }
  },
  scene: ({ P }) => scene2([-4.6, -2.2, 4.6, 2.8],
    ...ground(-4, 4, 0), ...block([0.6, 0], 2.0, 1.2, 'given'), arr([-3.6, 0.6], [-0.5, 0.6], 'accent', 3.5), txt([-2.0, 1.1], `P = ${P} N`, 17, 'accent'),
    txt([0, 2.2], 'slips if P > μ N', 18), txt([0, -0.8], 'N = weight pressing', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.picks.map((x) => slipPic(PAIRS[x.p]!, x.N)) }),
  truth: (i) => i.answer,
  reveal: (i) => { const x = i.picks[i.answer]!; return [truthText([0, -1.7], `${PAIRS[x.p]!.mu} × ${x.N} = ${n(PAIRS[x.p]!.mu * x.N)} < ${i.P}`, 17)]; },
  hints: ({ P }) => [
    [ring([-2.0, 0.6], 0.8)],
    [note([0, 1.5], 'limit = μ × N', 16)],
    [note([-3.2, -1.6], 'heavier grips more', 14)],
    [note([3.0, -1.6], `find μ N < ${P}`, 14)],
  ],
  misconceptions: optMis<SlipI>(4, (i, k) => {
    const x = i.picks[k]!, lim = PAIRS[x.p]!.mu * x.N;
    return [note([0, -1.7], `${PAIRS[x.p]!.mu} × ${x.N} = ${n(lim)} holds`, 15)];
  }),
});

// ═════════════════════════ physics.rolling-without-slipping ═════════════════════════
// A wheel rolls a few quarter turns without slipping: centre moves r θ.
interface RollI { r: number; q: number; x0: number }
const rollTo = ({ r, q, x0 }: RollI): V2 => [x0 + (r * q * PI) / 2, r];
const rollPlace = defineProbe<RollI, V2>({
  id: 'physics.rolling-without-slipping/place-centre', concept: 'physics.rolling-without-slipping', pattern: 'place-point', prompt: 'Place the wheel’s centre after rolling.', difficulty: 2,
  generate: (r) => {
    for (;;) { const rr = r.pick([0.5, 1, 1.5]), q = r.int(1, 4), x0 = rr + r.pick([0, 0.5]); if (x0 + (rr * q * PI) / 2 + rr <= 11.4) return { r: rr, q, x0 }; }
  },
  scene: (i) => scene2([-1, -1.7, 11.8, 4.6],
    ...ground(-0.8, 11.6, 0), ...Array.from({ length: 12 }, (_, k) => txt([k, -0.75], String(k), 12, 'fixed')),
    ...Array.from({ length: 12 }, (_, k) => seg([k, -0.12], [k, 0.12], 'fixed', 1.2)),
    ...wheel([i.x0, i.r], i.r, PI / 2, 'given', 4),
    ...spinArrow([i.x0, i.r], i.r + 0.35, 2.2, 0.9, 'given'),
    txt([7.5, 4.1], `r = ${i.r} m, rolls ${QLAB[i.q]} →`, 18), txt([7.5, 3.3], 'no slipping', 15, 'fixed')),
  widget: (i) => ({ k: 'point', start: [i.x0, i.r], snap: 0.05 }),
  truth: rollTo,
  reveal: (i) => {
    const c = rollTo(i);
    return [...wheel(c, i.r, PI / 2 - (i.q * PI) / 2, 'truth', 4).map((e) => ({ ...e, role: 'truth' as const })), truthText([c[0], i.r * 2 + 0.5], `${n(c[0] - i.x0, 2)} m`, 15)];
  },
  hints: (i) => [
    [ring([i.x0, 0], 0.4), note([i.x0 + 0.9, -1.3], 'contact grips', 13)],
    [nudge([i.x0, i.r * 2 + 0.6], [i.x0 + 1.6, i.r * 2 + 0.6], 'rolls right')],
    [seg([i.x0, i.r], [11.5, i.r], 'hint', 2, { dash: true }), note([10.3, i.r + 0.4], 'height stays r', 13)],
    [{ k: 'arc', c: [i.x0, i.r], r: i.r, a0: -PI / 2, a1: -PI / 2 + (i.q * PI) / 2, role: 'hint' }, note([7.5, 2.5], `r θ = ${i.r} × ${QRAD[i.q]}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[0] - (i.x0 + i.r * i.q * PI)) < 0.2, hint: () => [note([7.5, 1.8], 'use the radius', 15)] },
    { test: (p, i) => Math.abs(p[0] - (i.x0 + (i.r * i.q) / 4)) < 0.2 || Math.abs(p[0] - (i.x0 + i.r * i.q)) < 0.2, hint: () => [note([7.5, 1.8], 'one turn = 2π r', 15)] },
    { test: (p, i) => Math.abs(p[1] - i.r) > 0.2, hint: () => [note([7.5, 1.8], 'centre stays at r', 15)] },
  ],
});

// Centre speed of a rolling wheel: v = r ω, and the spin sense decides the direction.
interface RvI { r: number; w: number }
const rollSpeed = defineProbe<RvI, number>({
  id: 'physics.rolling-without-slipping/centre-speed', concept: 'physics.rolling-without-slipping', pattern: 'place-point', prompt: 'Where is the centre’s velocity?', difficulty: 2,
  generate: (r) => {
    for (;;) { const rr = r.pick([0.5, 1, 1.5, 2, 3]), w = r.sign() * r.int(1, 4), v = -rr * w; if (Math.abs(v) <= 12 && Number.isInteger(v * 2) && Math.abs(rr) !== 1) return { r: rr, w }; }
  },
  scene: ({ r, w }) => {
    const R = 0.9 + 0.35 * r, c: V2 = [0, 1.6 + R];
    return scene2([-12.8, -2.2, 12.8, 1.6 + 2 * R + 1.4],
      ...ground(-6, 6, 1.6), ...wheel(c, R, 0.4, 'given', 6, false),
      ...spinArrow(c, R + 0.4, w > 0 ? 0.3 : 2.8, w > 0 ? 2.8 : 0.3, 'accent'),
      txt([-8.5, c[1] + 0.6], `r = ${r} m`, 18), txt([-8.5, c[1] - 0.4], `ω = ${Math.abs(w)} rad/s ${w > 0 ? '↺' : '↻'}`, 18),
      txt([8.5, c[1]], 'rolls, no slip', 15, 'fixed'),
      { k: 'numberline', from: -12, to: 12, step: 1, role: 'fixed' }, txt([0, -1.55], 'centre velocity (m/s), + right', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ r, w }) => -r * w,
  reveal: ({ r, w }) => [truthPoint([-r * w, 0], `${n(-r * w)} m/s`)],
  hints: ({ r, w }) => [
    [ring([0, 1.6], 0.5), note([w > 0 ? 2.8 : -2.8, 1.0], 'contact at rest', 13)],
    [nudge([0, 0.75], [w > 0 ? -2.5 : 2.5, 0.75], w > 0 ? '↺ rolls left' : '↻ rolls right')],
    [w > 0 ? bracket(-12, 0) : bracket(0, 12)],
    [note([8.5, 1.6 + 0.9 + 0.35 * r - 1.0], `v = r ω = ${r} × ${Math.abs(w)}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, i.r * i.w), hint: () => [note([8.5, -1.0], 'which way it rolls', 14)] },
    { test: (p, i) => near(Math.abs(p), Math.abs(i.w)) || near(Math.abs(p), 2 * Math.abs(i.r * i.w)), hint: () => [note([8.5, -1.0], 'v = r ω exactly', 14)] },
  ],
});

// A rim point traces a cycloid as the wheel rolls one full turn.
interface CycI { r: number }
const cycX = (r: number, th: number) => r * (th - Math.sin(th));
const cycY = (r: number, x: number) => {
  let lo = 0, hi = 2 * PI;
  for (let k = 0; k < 60; k++) { const mid = (lo + hi) / 2; if (cycX(r, mid) < x) lo = mid; else hi = mid; }
  return r * (1 - Math.cos((lo + hi) / 2));
};
const cycXs = ({ r }: CycI) => xsOf(0, 2 * PI * r, 31);
const cycTruth = (i: CycI) => cycXs(i).map((x) => cycY(i.r, x));
const cycloid = defineProbe<CycI, number[]>({
  id: 'physics.rolling-without-slipping/rim-path', concept: 'physics.rolling-without-slipping', pattern: 'sketch-curve', prompt: 'Sketch the rim dot’s path for one turn.', difficulty: 3,
  generate: (r) => ({ r: r.pick([1, 1.25, 1.5]) }),
  scene: ({ r }) => scene2([-2.0, -1.3, 10.6, 4.6],
    ...ground(-1.2, 10.4, 0), ...Array.from({ length: 10 }, (_, k) => txt([k, -0.7], String(k), 12, 'fixed')),
    ...wheel([0, r], r, -PI / 2, 'given', 4), ...spinArrow([0, r], r + 0.3, 2.4, 1.0, 'given'),
    seg([2 * PI * r, -0.3], [2 * PI * r, 0.3], 'accent', 2.5), txt([2 * PI * r, 0.65], '1 turn', 14, 'accent'),
    txt([6.6, 4.1], `r = ${r} m, rolls →`, 16)),
  widget: ({ r }) => ({ k: 'sketch', from: 0, to: 2 * PI * r, samples: 31, yMin: 0, yMax: 2 * r + 0.4 }),
  truth: cycTruth,
  judge: sketchJudge(cycTruth, ({ r }) => 0.16 * r),
  reveal: ({ r }) => [{ k: 'param', f: (th) => [cycX(r, th), r * (1 - Math.cos(th))], from: 0, to: 2 * PI, role: 'truth', width: 3 }, truthText([PI * r, 2 * r + 0.35], 'cycloid', 15)],
  hints: ({ r }) => [
    [ring([0, 0], 0.4), note([0.9, -1.05], 'starts on ground', 13)],
    [mark([PI * r, 2 * r], 'top at ½ turn')],
    [mark([2 * PI * r, 0], 'down again')],
    [mark([cycX(r, PI / 2), r], '¼ turn'), note([1.2, 2.2 * r], 'starts straight up', 13)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, cycXs(i).map((x) => i.r * (1 - Math.cos(x / i.r)))) < 0.3 * i.r, hint: () => [note([6.6, 3.4], 'rises steeply first', 14)] },
    { test: (p, i) => { const L = 2 * PI * i.r; return rms(p, cycXs(i).map((x) => 8 * i.r * (x / L) * (1 - x / L))) < 0.12 * i.r; }, hint: () => [note([6.6, 3.4], 'cusps at the ground', 14)] },
  ],
});

// ═════════════════════════ more probes: one per gist idea the probes above leave out ═════════════════════════

// physics.gravity — a heavy and a light ball dropped together fall side by side: a = m g ÷ m = g.
interface HlI { mS: number; mQ: number; tq: number; left: boolean } // S = the strobed ball, Q = the asked one
const HL_X = 1.6;
const hlR = (m: number) => 0.14 + 0.07 * Math.sqrt(m);
const hlCol = (i: HlI, which: 'S' | 'Q') => ((which === 'S') === i.left ? -HL_X : HL_X);
const hlTruth = (i: HlI): V2 => [hlCol(i, 'Q'), Number((-5 * i.tq * i.tq).toFixed(6))];
const heavyLight = defineProbe<HlI, V2>({
  id: 'physics.gravity/heavy-light-strobe', concept: 'physics.gravity', pattern: 'place-point', prompt: 'Place the other ball at the asked time.', difficulty: 2,
  generate: (r) => {
    const [mS, mQ] = r.shuffle([r.pick([1, 2]), r.pick([5, 10])]) as [number, number];
    return { mS, mQ, tq: r.pick([0.5, 0.6, 0.7, 0.8, 0.9, 1]), left: r() < 0.5 };
  },
  scene: (i) => {
    const xs = hlCol(i, 'S'), xq = hlCol(i, 'Q');
    return scene2([-5, -5.8, 5, 1.6],
      seg([-4.2, 0.5], [4.2, 0.5], 'fixed', 3),
      ...[-1, -2, -3, -4, -5].flatMap((y): El2[] => [seg([-3.9, y], [3.9, y], 'fixed', 0.8, { opacity: 0.35 }), txt([-4.45, y], `${y} m`, 12, 'fixed')]),
      ...[0, 0.2, 0.4].map((t) => circ([xs, -5 * t * t], hlR(i.mS), 'given', { fill: true, opacity: t === 0 ? 1 : 0.7 })),
      ...[0.2, 0.4].map((t) => txt([xs + (xs < 0 ? -0.75 : 0.75), -5 * t * t], `${t} s`, 12, 'fixed')),
      circ([xq, 0], hlR(i.mQ), 'accent', { fill: true }),
      txt([xs, 1.05], `${i.mS} kg`, 15), txt([xq, 1.05], `${i.mQ} kg`, 15, 'accent'),
      txt([0, -4.3], `t = ${n(i.tq)} s ?`, 20, 'accent'), txt([0, -5.2], 'dropped together, g = 10', 13));
  },
  widget: (i) => ({ k: 'point', start: [hlCol(i, 'Q') > 0 ? 3.4 : -3.4, -0.6], snap: 0.1 }),
  truth: hlTruth,
  tolerance: 0.2,
  reveal: (i) => {
    const xs = hlCol(i, 'S'), xq = hlCol(i, 'Q'), wS = 10 * i.mS, wQ = 10 * i.mQ, L = (w: number) => 0.35 + 0.012 * w;
    return [
      ...[0.2, 0.4, 0.6, 0.8].filter((t) => t < i.tq - 1e-9).map((t) => pt([xq, -5 * t * t], 'truth', 4)),
      truthPoint(hlTruth(i), `${n(i.tq)} s`),
      arr([xs, 0], [xs, -L(wS)], 'truth', 2.5), txt([xs + (xs < 0 ? -0.9 : 0.9), -0.45], `${wS} N`, 13, 'truth'),
      arr([xq, 0], [xq, -L(wQ)], 'truth', 2.5), txt([xq + (xq < 0 ? -0.9 : 0.9), -0.45], `${wQ} N`, 13, 'truth'),
      truthText([0, -3.5], 'a = m g ÷ m = g', 16),
    ];
  },
  hints: (i) => {
    const xs = hlCol(i, 'S'), xq = hlCol(i, 'Q');
    return [
      [ring([xs, 1.05], 0.6), ring([xq, 1.05], 0.6)],
      [note([0, -2.6], 'more m: more pull', 14), note([0, -3.2], 'harder to move', 13)],
      [...[0.2, 0.4].map((t) => seg([xs, -5 * t * t], [xq, -5 * t * t], 'hint', 1.5, { dash: true })), note([xq + (xq < 0 ? -1.1 : 1.1), -0.5], 'level so far', 13)],
      [note([0, -1.6], 'drop = 5 t²', 14), note([0, -1.0], `5 × ${n(i.tq)}² = ?`, 14)],
    ];
  },
  misconceptions: [
    { test: (q, i) => Math.abs(q[1] - -5 * i.tq * i.tq * (i.mQ / i.mS)) < 0.25 || Math.abs(q[1] - -5 * i.tq * i.tq * (i.mS / i.mQ)) < 0.25, hint: () => [note([0, -2.0], 'same g for all', 15)] },
    { test: (q, i) => Math.abs(q[1] - -5 * i.tq * i.tq) > 0.4 && Math.abs(q[0] - hlCol(i, 'Q')) < 0.4, hint: (i) => [note([0, -2.0], i.mQ > i.mS ? 'heavy is not faster' : 'light is not slower', 14)] },
    { test: (q, i) => Math.abs(q[0] - hlCol(i, 'Q')) > 0.4, hint: () => [note([0, -2.0], 'it falls straight down', 14)] },
  ],
});

// physics.work — W = F · d: only the part of F along the motion counts, and it can be zero or negative.
interface FdI { F: number; d: number; th: number; s: 1 | -1 }
const fdPar = ({ F, th }: FdI) => Number((F * Math.cos(th * DEG)).toFixed(9));
const fdW = (i: FdI) => fdPar(i) * i.d;
const FD_K = 0.55; // world per newton
const forceDist = defineProbe<FdI, number>({
  id: 'physics.work/force-times-distance', concept: 'physics.work', pattern: 'set-value', prompt: 'How much work does the force do?', difficulty: 3,
  generate: (r) => ({ F: r.pick([2, 4, 6]), d: r.pick([2, 3, 4]), th: r.pick([0, 60, 90, 120, 180, 60, 120]), s: r.sign() }),
  scene: (i) => {
    const x0 = i.s > 0 ? -3.5 : 3.5, a = (i.s > 0 ? 0 : PI) + i.s * i.th * DEG, c: V2 = [x0, 1.3];
    const tip: V2 = [c[0] + FD_K * i.F * Math.cos(a), c[1] + FD_K * i.F * Math.sin(a)];
    return scene2([-7, -2.6, 7, 5.2], { k: 'grid', step: 1, role: 'fixed', axes: false },
      ...ground(-6.8, 6.8, 0),
      ...block([x0, 0], 1.6, 1.2, 'given'), rect(x0 + i.s * i.d - 0.8, 0, x0 + i.s * i.d + 0.8, 1.2, 'fixed', false, 1.5, { dash: true }),
      arr([x0, -0.9], [x0 + i.s * i.d, -0.9], 'given', 2.5, undefined, { dash: true }), txt([x0 + (i.s * i.d) / 2, -1.45], `d = ${i.d} m`, 15),
      arr(c, tip, 'accent', 3.5), txt([tip[0] + 0.75 * Math.cos(a), tip[1] + 0.45 * Math.sin(a) + (Math.abs(Math.sin(a)) < 0.1 ? 0.45 : 0)], `F = ${i.F} N`, 15, 'accent'),
      i.th > 0 && { k: 'arc', c, r: 0.7, a0: i.s > 0 ? 0 : PI, a1: a, role: 'fixed', label: `${i.th}°` },
      seg(c, [c[0] + i.s * 1.6, c[1]], 'fixed', 1, { dash: true }),
      txt([-5.2, 4.6], 'W = ? J', 20, 'accent'), txt([5.3, 4.6], 'square: 1 m', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -24, max: 24, step: 1, start: 24, display: 'slider' }),
  truth: fdW,
  reveal: (i) => {
    const bx = i.s > 0 ? -3.5 : 3.5, x0 = i.s > 0 ? 0.6 : -0.6, Fp = fdPar(i), h = 0.25 * Fp, y0 = 2.0, c: V2 = [bx, 1.3];
    return [
      ...(Fp !== 0 ? [arr(c, [c[0] + i.s * FD_K * Fp, c[1]], 'truth', 3)] : []),
      seg([x0, y0], [x0 + i.s * i.d, y0], 'fixed', 1.5),
      ...(Fp !== 0 ? [rect(Math.min(x0, x0 + i.s * i.d), Math.min(y0, y0 + h), Math.max(x0, x0 + i.s * i.d), Math.max(y0, y0 + h), 'truth', true, 2)] : []),
      truthText([x0 + (i.s * i.d) / 2, Fp >= 0 ? y0 + h + 0.4 : y0 + 0.4], `${n(Fp)} × ${i.d}`, 14),
      truthText([4.6 * i.s, 3.9], `W = ${n(fdW(i))} J`, 18),
    ];
  },
  hints: (i) => {
    const x0 = i.s > 0 ? -3.5 : 3.5, a = (i.s > 0 ? 0 : PI) + i.s * i.th * DEG, c: V2 = [x0, 1.3], Fp = fdPar(i);
    const tip: V2 = [c[0] + FD_K * i.F * Math.cos(a), c[1] + FD_K * i.F * Math.sin(a)], foot: V2 = [c[0] + i.s * FD_K * Fp, c[1]];
    return [
      [i.th > 0 ? { k: 'arc', c, r: 0.7, a0: i.s > 0 ? 0 : PI, a1: a, role: 'hint', width: 3 } : ring(tip, 0.45), ring([x0 + (i.s * i.d) / 2, -0.9], 0.5)],
      [note([4.6 * i.s, 3.8], i.th < 90 ? 'helps: W > 0' : i.th > 90 ? 'resists: W < 0' : 'sideways: W = 0', 14)],
      [seg(tip, foot, 'hint', 2, { dash: true }), ...(Fp !== 0 ? [arr(c, foot, 'hint', 3)] : []), note([4.6 * i.s, 3.1], 'F along × d', 14)],
      [note([4.6 * i.s, 2.4], `${n(Fp)} N × ${i.d} m`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.th % 180 !== 0 && near(p, i.F * i.d * Math.sign(Math.cos(i.th * DEG) || 1)), hint: (i) => [note([4.6 * i.s, 1.7], 'only F along counts', 14)] },
    { test: (p, i) => fdW(i) !== 0 && near(p, -fdW(i)), hint: (i) => [note([4.6 * i.s, 1.7], fdW(i) < 0 ? 'against motion: W < 0' : 'with motion: W > 0', 14)] },
    { test: (p, i) => i.th === 90 && p !== 0, hint: (i) => [note([4.6 * i.s, 1.7], 'sideways force: no work', 14)] },
  ],
});

// physics.kinetic-energy — the work a push does is the change in K: K = K₀ ± F d.
interface PkI { K0: number; F: number; d: number; s: 1 | -1 } // s = +1 push with the motion, −1 against it
const pkK = ({ K0, F, d, s }: PkI) => K0 + s * F * d;
const pushKE = defineProbe<PkI, number>({
  id: 'physics.kinetic-energy/push-adds-energy', concept: 'physics.kinetic-energy', pattern: 'place-point', prompt: 'After the push: where does K end?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const F = r.pick([2, 3, 4]), d = r.pick([2, 3]), s = r.sign(), K0 = s > 0 ? r.int(1, 8) : r.int(F * d + 1, 20);
      if (pkK({ K0, F, d, s }) <= 20 && pkK({ K0, F, d, s }) !== F * d) return { K0, F, d, s };
    }
  },
  scene: (i) => {
    const x0 = -4.2, x1 = x0 + i.d * 1.2;
    return scene2([-6.4, -2.2, 21, 7.6],
      seg([-6, 4.3], [6.4, 4.3], 'fixed', 1.5),
      ...cart(-4.2, 4.3, 2, 'given', ''), arr([-4.8, 5.75], [-3.4, 5.75], 'given', 2.5, 'moving'),
      arr(i.s > 0 ? [-3.5, 4.9] : [-1.1, 4.9], i.s > 0 ? [-1.1, 4.9] : [-3.5, 4.9], 'accent', 3.5), txt([-2.3, 5.45], `F = ${i.F} N`, 15, 'accent'),
      arr([x0, 3.75], [x1, 3.75], 'fixed', 2, undefined, { dash: true }), txt([(x0 + x1) / 2, 3.2], `over ${i.d} m`, 14, 'fixed'),
      txt([-3.5, 1.6], 'before:', 15), hbar(0, i.K0, 1.6, 0.5, 'given'), txt([i.K0 + 1.3, 1.6], `${i.K0} J`, 15),
      { k: 'numberline', from: 0, to: 20, step: 1, role: 'fixed' }, txt([-3.5, 0.3], 'after: K = ?', 15, 'accent'),
      txt([10, -1.55], 'kinetic energy K (J)', 13, 'fixed'),
      txt([14, 6.6], i.s > 0 ? 'push with motion' : 'push against motion', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, start: 20, display: 'numberline' }),
  truth: pkK,
  reveal: (i) => {
    const K = pkK(i), W = i.F * i.d;
    return [
      hbar(0, Math.min(i.K0, K), 0.55, 0.4, 'given'),
      i.s > 0 ? hbar(i.K0, W, 0.55, 0.4, 'truth') : rect(K, 0.35, i.K0, 0.75, 'truth', false, 2, { dash: true }),
      truthText([i.K0 + (i.s * W) / 2, 1.05], `${i.s > 0 ? '+' : '−'}${i.F}×${i.d}`, 14),
      truthPoint([K, 0], `${K} J`),
    ];
  },
  hints: (i) => [
    [ring([-2.3, 4.9], 0.9)],
    [note([14, 5.8], i.s > 0 ? 'work adds K' : 'work takes K', 15)],
    [i.s > 0 ? bracket(i.K0, 20) : bracket(0, i.K0)],
    [note([14, 5.0], `W = ${i.F} × ${i.d}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, i.F * i.d), hint: () => [note([14, 4.2], 'K₀ was there', 15)] },
    { test: (p, i) => near(p, i.K0 - i.s * i.F * i.d), hint: (i) => [note([14, 4.2], i.s > 0 ? 'with motion: K grows' : 'against: K drops', 14)] },
    { test: (p, i) => near(p, i.K0 + i.s * i.F) || near(p, i.K0 + i.s * i.d), hint: () => [note([14, 4.2], 'force times distance', 14)] },
  ],
});

// physics.potential-energy — a spring stores ½ k x²: twice the stretch, four times the energy (squeezing stores too).
interface SeI { E1: number; x1: number; x2: number }
const SE_CASES: SeI[] = (() => {
  const out: SeI[] = [];
  for (const E1 of [0.5, 1, 2, 4]) for (const x1 of [1, 2]) for (const x2 of [-4, -3, -2, -1, 1, 2, 3, 4]) {
    const E2 = E1 * (x2 / x1) ** 2;
    if (Math.abs(x2) !== x1 && E2 <= 16 && Number.isInteger(E2 * 2) && E2 !== E1 * Math.abs(x2 / x1)) out.push({ E1, x1, x2 });
  }
  return out;
})();
const seE = ({ E1, x1, x2 }: SeI) => E1 * (x2 / x1) ** 2;
const SE_W = 0.6, SE_R = 7; // wall x; spring end at rest
function seRow(y: number, x: number, role: Role, label: string): El2[] {
  const face = SE_R + x;
  return [
    seg([SE_W, y - 0.6], [SE_W, y + 0.6], 'fixed', 4),
    poly(springPts([SE_W, y], [face, y], 9, 0.25), 'given', 2),
    rect(face, y - 0.5, face + 1.2, y + 0.5, role, true, 2), txt([face + 0.6, y], label, 15, role),
  ];
}
const springEnergy = defineProbe<SeI, number>({
  id: 'physics.potential-energy/spring-energy', concept: 'physics.potential-energy', pattern: 'place-point', prompt: 'Spring B: where does its energy bar end?', difficulty: 3,
  generate: (r) => r.pick(SE_CASES),
  scene: (i) => scene2([-3.2, -2.2, 17.2, 7.6],
    seg([SE_R, 2.4], [SE_R, 7.0], 'fixed', 1.5, { dash: true }), txt([SE_R, 7.3], 'rest', 13, 'fixed'),
    ...seRow(5.9, i.x1, 'given', 'A'), txt([SE_R + i.x1 + 3.2, 5.9], `stretched ${i.x1} cm`, 14),
    ...seRow(3.5, i.x2, 'accent', 'B'), txt([SE_R + Math.max(i.x2, 0) + 3.2, 3.5], i.x2 > 0 ? `stretched ${i.x2} cm` : `squeezed ${-i.x2} cm`, 14, 'accent'),
    txt([2.6, 7.3], 'same spring', 15),
    txt([-1.6, 1.5], 'A', 16), hbar(0, i.E1, 1.5, 0.5, 'given'), txt([i.E1 + 1.1, 1.5], `${n(i.E1)} J`, 14),
    { k: 'numberline', from: 0, to: 16, step: 0.5, role: 'fixed', labels: false },
    ...[0, 2, 4, 6, 8, 10, 12, 14, 16].map((x) => txt([x, -0.55], String(x), 12, 'fixed')),
    txt([-1.6, 0.45], 'B', 16, 'accent'), txt([8, -1.5], 'stored energy (J)', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, start: 0, display: 'numberline' }),
  truth: seE,
  reveal: (i) => {
    const o: V2 = [12.6, 0.9], k = 0.75, X = (x: number) => o[0] + x, Y = (x: number) => o[1] + k * x;
    const tri = (x: number, role: Role, fill: boolean): El2 => poly([o, [X(Math.abs(x)), o[1]], [X(Math.abs(x)), Y(Math.abs(x))]], role, 2, { closed: true, fill });
    return [
      hbar(0, seE(i), 0.5, 0.4, 'truth'), truthText([Math.min(seE(i) + 1.3, 15), 1.0], `${n(seE(i))} J`, 14),
      arr([o[0], o[1]], [o[0] + 4.4, o[1]], 'fixed', 1.2), arr([o[0], o[1]], [o[0], o[1] + 3.6], 'fixed', 1.2),
      txt([o[0] + 4.3, o[1] - 0.4], '|x|', 13, 'fixed'), txt([o[0] - 0.4, o[1] + 3.4], 'F', 13, 'fixed'),
      seg(o, [X(4.2), Y(4.2)], 'fixed', 1.5),
      tri(i.x2, 'truth', true), tri(i.x1, 'given', false),
      truthText([o[0] + 1.6, o[1] + 4.1], 'E = area', 14),
    ];
  },
  hints: (i) => {
    const r = Math.abs(i.x2 / i.x1), lin = i.E1 * r;
    return [
      [ring([SE_R + i.x1 + 0.6, 5.9], 0.8), ring([SE_R + i.x2 + 0.6, 3.5], 0.8)],
      [note([15, 6.4], 'E = ½ k x²', 16)],
      [r > 1 ? bracket(lin + 0.5, 16) : bracket(0, lin - 0.5)],
      [note([15, 5.6], `x × ${n(r)} → E × ${n(r)}²`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, i.E1 * Math.abs(i.x2 / i.x1)), hint: () => [note([15, 4.8], 'x is squared', 15)] },
    { test: (p, i) => i.x2 < 0 && p <= 0.5, hint: () => [note([15, 4.8], 'squeezed also stores', 15)] },
    { test: (p, i) => near(p, i.E1), hint: () => [note([15, 4.8], 'B is stretched differently', 14)] },
  ],
});

// physics.pendulum — gravity's torque about the pivot always turns the bob back toward straight down: τ = −W L sin θ.
interface GtI { W: number; L: number; th: number } // θ in degrees from straight down, ↺ positive
const GT_S = 2, GT_P: V2 = [0, 0.6]; // world per metre; pivot
const gtSin = (th: number) => Number(Math.sin(th * DEG).toFixed(9));
const gtTau = ({ W, L, th }: GtI) => Number((-W * L * gtSin(th)).toFixed(9));
const gtBob = ({ L, th }: GtI): V2 => [GT_P[0] + GT_S * L * Math.sin(th * DEG), GT_P[1] - GT_S * L * Math.cos(th * DEG)];
const gravTorque = defineProbe<GtI, number>({
  id: 'physics.pendulum/gravity-torque', concept: 'physics.pendulum', pattern: 'set-value', prompt: 'Set gravity’s torque about the pivot.', difficulty: 3,
  generate: (r) => ({ W: r.pick([2, 4, 6]), L: r.pick([1, 2]), th: r.sign() * r.pick([30, 90, 150]) }),
  scene: (i) => {
    const b = gtBob(i), a = -PI / 2 + i.th * DEG;
    return scene2([-5.6, -4.6, 5.6, 5.0], { k: 'grid', step: 1, role: 'fixed', axes: false },
      circ(GT_P, 0.22, 'fixed', { fill: true }), pt(GT_P, 'given', 5),
      seg(GT_P, [GT_P[0], GT_P[1] - GT_S * i.L - 0.6], 'fixed', 1.2, { dash: true }),
      seg(GT_P, b, 'given', 3), circ(b, 0.3, 'given', { fill: true }),
      txt([(GT_P[0] + b[0]) / 2 + (i.th > 0 ? -0.55 : 0.55) * Math.cos(a), (GT_P[1] + b[1]) / 2 + 0.45], `L = ${i.L} m`, 14),
      { k: 'arc', c: GT_P, r: 0.9, a0: -PI / 2, a1: a, role: 'fixed', label: `${Math.abs(i.th)}°` },
      arr(b, [b[0], b[1] - 0.25 * i.W - 0.2], 'accent', 3), txt([b[0] + (b[0] >= 0 ? 1.0 : -1.0), b[1] - 0.5], `W = ${i.W} N`, 14, 'accent'),
      txt([-3.9, 4.5], '+ = ↺ (N·m)', 15), txt([4.0, 4.5], 'square: 0.5 m', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: gtTau,
  reveal: (i) => {
    const b = gtBob(i), t = gtTau(i);
    return [
      seg(GT_P, [b[0], GT_P[1]], 'truth', 3), seg([b[0], GT_P[1]], b, 'truth', 1.5, { dash: true }),
      truthText([b[0] / 2, GT_P[1] - 0.45], `arm ${n(Math.abs(b[0] / GT_S))} m`, 14),
      ...spinArrow(GT_P, 1.5, t > 0 ? -2.2 : -0.9, t > 0 ? -0.9 : -2.2, 'truth'),
      truthText([-3.9, 3.7], `τ = ${n(t)} N·m`, 18),
    ];
  },
  hints: (i) => {
    const b = gtBob(i), t = gtTau(i);
    return [
      [ring(GT_P, 0.45), ring([b[0], b[1] - 0.4], 0.6)],
      [...spinArrow(GT_P, 1.5, t > 0 ? -2.2 : -0.9, t > 0 ? -0.9 : -2.2, 'hint'), note([-3.9, 3.7], t > 0 ? 'back down: ↺' : 'back down: ↻', 14)],
      [seg([b[0], b[1] + 1.2], [b[0], GT_P[1] + 0.8], 'hint', 1.5, { dash: true }), seg(GT_P, [b[0], GT_P[1]], 'hint', 3), note([-3.9, 3.0], 'solid: lever arm', 14)],
      [note([-3.9, 2.3], `${i.W} N × ${n(Math.abs(b[0] / GT_S))} m`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, -gtTau(i)), hint: () => [note([3.9, 3.7], 'it pulls back down', 14)] },
    { test: (p, i) => Math.abs(gtSin(i.th)) !== 1 && (near(p, i.W * i.L) || near(p, -i.W * i.L)), hint: () => [note([3.9, 3.7], 'arm: sideways distance', 14)] },
  ],
});

// physics.angular-velocity — every point of a spinning wheel turns through the same angle; the one at r moves r ω.
interface RwI { w: number; r1: number; r2: number; s: 1 | -1 }
const RW_C: V2 = [3.6, 4.6], RW_K = 0.7;
const rwPt = (r: number): V2 => [RW_C[0] + RW_K * r, RW_C[1]];
const rimSpeed = defineProbe<RwI, number>({
  id: 'physics.angular-velocity/rim-speed', concept: 'physics.angular-velocity', pattern: 'place-point', prompt: 'How fast does the outer dot move?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const w = r.pick([0.5, 1, 1.5, 2, 2.5]), r1 = r.pick([1, 2]), r2 = r.pick([2, 3, 4]);
      if (r2 > r1 && w * r2 <= 8 && Number.isInteger(w * r2 * 2)) return { w, r1, r2, s: r.sign() };
    }
  },
  scene: (i) => {
    const p1 = rwPt(i.r1), p2 = rwPt(i.r2), v1 = i.w * i.r1;
    return scene2([-1.2, -2.2, 13.2, 8.6],
      circ(RW_C, RW_K * 4.3, 'given'), pt(RW_C, 'given', 5), seg(RW_C, rwPt(4.3), 'fixed', 2),
      ...spinArrow(RW_C, RW_K * 4.3 + 0.35, i.s > 0 ? 2.0 : 3.0, i.s > 0 ? 3.0 : 2.0, 'given'),
      pt(p1, 'given', 8), pt(p2, 'accent', 9),
      txt([p1[0], p1[1] - 0.5], `${i.r1} m`, 13, 'fixed'), txt([p2[0], p2[1] - 0.5], `${i.r2} m`, 13, 'accent'),
      arr(p1, [p1[0], p1[1] + i.s * 0.4 * v1], 'given', 3), txt([p1[0] - 0.9, p1[1] + i.s * 0.4 * v1], `${n(v1)} m/s`, 14),
      txt([10, 7.6], `ω = ${n(i.w)} rad/s`, 18), txt([10, 6.8], 'one rigid wheel', 14, 'fixed'),
      { k: 'numberline', from: 0, to: 12, step: 0.5, role: 'fixed', labels: false },
      ...[0, 2, 4, 6, 8, 10, 12].map((x) => txt([x, -0.55], String(x), 12, 'fixed')),
      txt([6, -1.5], 'outer dot speed (m/s)', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 12, display: 'numberline' }),
  truth: (i) => i.w * i.r2,
  reveal: (i) => {
    const a1 = i.s * i.w; // radians turned in 1 s
    return [
      { k: 'arc', c: RW_C, r: RW_K * i.r1, a0: 0, a1, role: 'fixed', width: 3 },
      { k: 'arc', c: RW_C, r: RW_K * i.r2, a0: 0, a1, role: 'truth', width: 4 },
      truthText([10, 5.8], `in 1 s: ${n(i.w)} × ${i.r2} m`, 14),
      truthPoint([i.w * i.r2, 0], `${n(i.w * i.r2)} m/s`),
    ];
  },
  hints: (i) => [
    [ring(rwPt(i.r1), 0.5), ring(rwPt(i.r2), 0.5)],
    [note([10, 5.8], 'farther: longer arc', 14)],
    [bracket(i.w * i.r1, 12)],
    [note([10, 5.0], 'v = ω × r', 15), { k: 'arc', c: RW_C, r: RW_K * i.r1, a0: 0, a1: i.s * i.w, role: 'hint', width: 3 }],
  ],
  misconceptions: [
    { test: (p, i) => near(p, i.w * i.r1), hint: () => [note([10, 4.2], 'farther: bigger circle', 14)] },
    { test: (p, i) => near(p, i.w), hint: () => [note([10, 4.2], 'times the radius', 14)] },
  ],
});

// physics.moment-of-inertia — a torque spins a body up at α = τ ÷ I, with I = Σ m r².
interface SaI { m: number; r: number; tau: number; t: number }
const saI = ({ m, r }: SaI) => 2 * m * r * r;
const saW = (i: SaI) => (i.tau * i.t) / saI(i);
const spinAfter = defineProbe<SaI, number>({
  id: 'physics.moment-of-inertia/spin-after-push', concept: 'physics.moment-of-inertia', pattern: 'place-point', prompt: 'How fast is it spinning then?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const m = r.pick([0.5, 1, 2]), rr = r.pick([1, 2]), tau = r.pick([1, 2, 3, 4, 6]), t = r.pick([1, 2, 3]), i = { m, r: rr, tau, t };
      const w = saW(i);
      if (w >= 0.5 && w <= 8 && Number.isInteger(w * 2) && !near(w, tau * t * saI(i)) && !near(w, (tau * t) / (2 * m * rr))) return i;
    }
  },
  scene: (i) => {
    const c: V2 = [4, 4.6], R = 1.4 * i.r;
    return scene2([-1.2, -2.2, 13.2, 8.4],
      seg([c[0] - 3, c[1]], [c[0] + 3, c[1]], 'fixed', 2.5), circ(c, 0.18, 'given', { fill: true }),
      circ([c[0] - R, c[1]], 0.18 + 0.12 * Math.sqrt(i.m), 'accent', { fill: true }), circ([c[0] + R, c[1]], 0.18 + 0.12 * Math.sqrt(i.m), 'accent', { fill: true }),
      seg([c[0], c[1] - 0.75], [c[0] + R, c[1] - 0.75], 'fixed', 1.2), txt([c[0] + R / 2, c[1] - 1.15], `r = ${i.r} m`, 13, 'fixed'),
      txt([c[0] - R, c[1] + 0.75], `${i.m} kg`, 14), txt([c[0] + R, c[1] + 0.75], `${i.m} kg`, 14),
      ...spinArrow(c, 1.0, -0.5, 1.9, 'accent', ''), txt([c[0] - 0.2, c[1] + 1.55], `τ = ${i.tau} N·m`, 15, 'accent'),
      txt([10.2, 7.6], 'starts at rest', 15), txt([10.2, 6.8], `pushed for ${i.t} s`, 15), txt([10.2, 6.0], 'light rod', 13, 'fixed'),
      { k: 'numberline', from: 0, to: 8, step: 0.5, role: 'fixed' }, txt([4, -1.5], 'spin rate ω (rad/s)', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.5, start: 8, display: 'numberline' }),
  truth: saW,
  reveal: (i) => {
    const a = i.tau / saI(i);
    return [
      ...Array.from({ length: i.t }, (_, k) => arr([a * k, 0.6 + 0.0 * k], [a * (k + 1), 0.6], 'truth', 3, `+${n(a)}`)),
      truthPoint([saW(i), 0], `${n(saW(i))} rad/s`), truthText([10.2, 4.9], `α = ${i.tau} ÷ ${saI(i)}`, 15),
    ];
  },
  hints: (i) => [
    [ring([4 - 1.4 * i.r, 4.6], 0.55), ring([4 + 1.4 * i.r, 4.6], 0.55)],
    [note([10.2, 4.9], 'I = Σ m r²', 16)],
    [note([10.2, 4.1], 'α = τ ÷ I', 16)],
    [note([10.2, 3.3], `I = 2·${i.m}·${i.r}² = ${saI(i)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => near(p, i.tau * i.t * saI(i)) || near(p, i.tau * saI(i)), hint: () => [note([10.2, 2.5], 'bigger I, slower', 15)] },
    { test: (p, i) => near(p, (i.tau * i.t) / (2 * i.m * i.r)) || near(p, (i.tau * i.t) / (2 * i.m)), hint: () => [note([10.2, 2.5], 'r is squared', 15)] },
    { test: (p, i) => i.t !== 1 && near(p, i.tau / saI(i)), hint: (i) => [note([10.2, 2.5], `it spins up ${i.t} s`, 15)] },
  ],
});

// physics.cable-pulley — one cable keeps the same tension all along, over any idler: the torque on B is r_B × T.
interface StI { T: number; rA: number; rB: number }
const ST_A: V2 = [0, 2.4];
const stRa = (r: number) => 0.45 + 0.45 * r, stRb = (r: number) => 0.35 + 0.55 * r;
const stB = ({ rA, rB }: StI): V2 => [ST_A[0] + stRa(rA) + stRb(rB), -1.2];
const sameTension = defineProbe<StI, number>({
  id: 'physics.cable-pulley/same-tension', concept: 'physics.cable-pulley', pattern: 'set-value', prompt: 'Set the torque the cable puts on B.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const T = r.int(4, 12), rA = r.pick([0.5, 1, 1.5]), rB = r.pick([0.5, 1, 2]);
      if (rA !== rB && Number.isInteger(rB * T * 2) && rB * T <= 24) return { T, rA, rB };
    }
  },
  scene: (i) => {
    const Ra = stRa(i.rA), Rb = stRb(i.rB), B = stB(i), top = ST_A[1] + Ra, xs = ST_A[0] + Ra;
    return scene2([-7.2, -4.2, 6.4, 5.0],
      rect(-6.8, top - 0.6, -5.4, top + 0.6, 'fixed', true, 1.5), txt([-6.1, top - 1.0], 'motor', 13, 'fixed'),
      seg([-5.4, top], [ST_A[0], top], 'given', 2.5), { k: 'arc', c: ST_A, r: Ra, a0: PI / 2, a1: 0, role: 'given', width: 2.5 },
      circ(ST_A, Ra, 'fixed'), pt(ST_A, 'given', 4), txt([ST_A[0] - Ra - 0.3, ST_A[1] - Ra - 0.3], 'A', 16),
      seg([xs, ST_A[1]], [xs, B[1]], 'given', 2.5),
      circ(B, Rb, 'given', { fill: true }), pt(B, 'given', 4), pt([xs, B[1]], 'given', 7), txt([B[0] + Rb + 0.4, B[1] - Rb - 0.2], 'B', 16),
      seg(B, [B[0], B[1] - Rb], 'fixed', 1.5), txt([B[0] + 0.85, B[1] - Rb / 2 - 0.1], `r_B = ${i.rB} m`, 13),
      txt([ST_A[0] + 0.2, ST_A[1] + Ra + 0.55], `r_A = ${i.rA} m`, 13),
      arr([-4.4, top + 0.45], [-5.4, top + 0.45], 'accent', 3), txt([-3.0, top + 0.95], `pulls ${i.T} N`, 14, 'accent'),
      txt([-4.4, -2.0], 'A turns freely', 13, 'fixed'), txt([-4.4, -2.7], 'clamped on B', 13, 'fixed'));
  },
  widget: () => ({ k: 'value', min: 0, max: 24, step: 0.5, start: 24, display: 'slider' }),
  truth: (i) => i.rB * i.T,
  reveal: (i) => {
    const Ra = stRa(i.rA), B = stB(i), top = ST_A[1] + Ra, xs = ST_A[0] + Ra, L = 1.1;
    return [
      arr([-3.2, top], [-3.2 - L, top], 'truth', 3, 'T'), arr([-0.3, top], [-0.3 - L, top], 'truth', 3, 'T'),
      arr([xs, ST_A[1] - 0.6], [xs, ST_A[1] - 0.6 + L], 'truth', 3, 'T'), arr([xs, B[1]], [xs, B[1] + L], 'truth', 3, 'T'),
      truthText([-3.8, -3.5], `τ = ${n(i.rB)} × ${i.T} = ${n(i.rB * i.T)} N·m`, 15),
    ];
  },
  hints: (i) => {
    const B = stB(i), xs = ST_A[0] + stRa(i.rA);
    return [
      [ring([xs, B[1]], 0.45)],
      [note([-3.8, 0.4], 'same T all along', 14)],
      [arr([xs + 0.35, B[1]], [xs + 0.35, B[1] + 1.1], 'hint', 3, 'T'), seg(B, [xs, B[1]], 'hint', 2.5)],
      [note([-3.8, -0.4], 'τ = r_B × T', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near(p, (i.rB * i.T) / 2), hint: () => [note([-3.8, -1.2], 'tension doesn’t drop', 14)] },
    { test: (p, i) => near(p, i.rA * i.T), hint: () => [note([-3.8, -1.2], 'radius of B', 15)] },
    { test: (p, i) => i.rB !== 1 && near(p, i.T), hint: () => [note([-3.8, -1.2], 'times the radius', 14)] },
  ],
});

export const probes = [velTrail, velSlope, accTurn, accSketch, pushEqual, netForce, throwSketch, ledgeDrop, momStick, momImpulse, doorChoice, torqueValue, ropeUseful, workArea, powerDot, liftOrder, keSpeed, keFromEnergy, peSlope, peOrder, rampSpeed, energyBars, springPull, sdForce, slideSketch, fricChoice, rodBalance, comPlane, spokeAfter, rateRead, omegaAxis, omegaCross, moiChoice, moiSlide, pendLen, swingSketch, windOn, pulleyTorque, cablePick, densityMass, halfMass, angMomSketch, skaterSpin, topPrecess, contourForce, forceSketch, cenArrow, cenScale, partialSlope, moveWhich, matchPF, pickPath, elPick, actionBowl, muMax, frictionRamp, whichSlips, rollPlace, rollSpeed, cycloid,
  heavyLight, forceDist, pushKE, springEnergy, gravTorque, rimSpeed, spinAfter, sameTension];
