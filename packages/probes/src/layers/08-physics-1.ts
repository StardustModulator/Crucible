// Physics, part 1: motion, forces, momentum, torque, work and energy, springs, friction,
// spin, pulleys, density, potentials, least action and rolling. Every probe is a picture:
// bodies with force / velocity / momentum arrows, energy as bars, curves you sketch over time.
// Numbers use g = 10 m/s² so the pictures stay clean.
import {
  defineProbe, scene2, scene3, ring, nudge, bracket, note, mark, ring3, nudge3, note3,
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
      circ([0, 0], TURN_R, 'fixed', { dash: true }), pt([0, 0], 'fixed', 4),
      pt(p1, 'given', 7), arr(p1, vv(add(p1, v1)), 'given', 3, 'v₁'),
      pt(p2, 'given', 7), arr(p2, vv(add(p2, v2)), 'given', 3, 'v₂'),
      pt(m, 'accent', 9),
      txt([-4.6, 3.8], '1 s from v₁ to v₂', 15), txt([4.6, 3.8], `speed ${n(i.s)} m/s`, 15));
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
    ...yTicks([0, 2, 4].map((v) => ({ at: VA_B + 0.8 * v, label: String(v) }))),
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
  arr([-6.2, y + 0.3], [-0.65 - Math.min(m, 3) * 0.5, y + 0.3], 'accent', 3, `${F} N`),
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
  reveal: (i) => [truthArrow([0, 0], netA(i), 'a'), truthText([0, -4.1], `a = ΣF ÷ ${i.m}`, 16)],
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
const RAMP_H = [0.2, 0.45, 0.8, 1.25, 1.8, 2.45, 3.2, 4.05, 5];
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
  reveal: ({ h }) => [truthPoint([rampV(h), 0], `${n(rampV(h))} m/s`), truthText([9, 4.8], `½v² = g·${h}`, 17)],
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
    const H = r.pick([4, 5]), h = r.int(1, H - 1);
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
  judge: sketchJudge(slideTruth, () => 0.4),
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

// Pick the speed curve for a given kind of friction.
type FricK = 'coulomb' | 'viscous';
type CurveK = 'line' | 'exp' | 'flat' | 'reverse';
interface FricI { kind: FricK; order: CurveK[]; answer: number }
const FRIC_CURVE: Record<CurveK, (t: number) => number> = {
  line: (t) => Math.max(0, 3 - 1.2 * t), exp: (t) => 3 * Math.exp(-0.75 * t), flat: () => 3, reverse: (t) => 3 - 1.2 * t,
};
const fricPic = (c: CurveK): Scene2 => scene2([-0.7, -2.4, 5.4, 3.8],
  arr([0, 0], [5, 0], 'fixed', 1.4), arr([0, -2.2], [0, 3.6], 'fixed', 1.4), txt([5.0, -0.4], 't', 13, 'fixed'), txt([-0.35, 3.4], 'v', 13, 'fixed'),
  ...plot(FRIC_CURVE[c], 0, 4.6, 'given', 3, {}, -2.2, 3.6));
const fricChoice = defineProbe<FricI, number>({
  id: 'physics.friction/pick-speed-curve', concept: 'physics.friction', pattern: 'pick-picture', prompt: 'Which speed curve fits this friction?', difficulty: 2,
  generate: (r) => {
    const kind: FricK = r.pick(['coulomb', 'viscous']), order = r.shuffle(['line', 'exp', 'flat', 'reverse'] as CurveK[]);
    return { kind, order, answer: order.indexOf(kind === 'coulomb' ? 'line' : 'exp') };
  },
  scene: ({ kind }) => scene2([-6, -3.2, 6, 3.2],
    ...ground(-5.5, 5.5, -0.6), ...block([-1, -0.6], 2, 1.2, 'given'), arr([0.2, 0], [2.4, 0], 'accent', 3, 'sliding'),
    kind === 'viscous' && rect(-5.5, -0.6, 5.5, 1.3, 'fixed', true, 0, { opacity: 0.6 }),
    arr([-2.2, -0.35], [-3.8, -0.35], 'given', 2.5, 'friction'),
    txt([0, 2.4], kind === 'coulomb' ? 'dry floor: F = μ N' : 'in oil: F = b v', 22)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(fricPic) }),
  truth: (i) => i.answer,
  reveal: ({ kind }) => [truthText([0, -2.3], kind === 'coulomb' ? 'steady drop, stops' : 'fades, never quite 0', 18)],
  hints: ({ kind }) => [
    [ring([0, 2.4], 1.2)],
    [note([0, 1.6], kind === 'coulomb' ? 'drag never changes' : 'slower → less drag', 15)],
    [note([0, -1.6], 'friction never reverses', 15)],
    [note([0, -2.3], kind === 'coulomb' ? 'steady slowing' : 'slowing slows down', 15)],
  ],
  misconceptions: [
    ...optMis<FricI>(4, (i, k) => [note([3.5, -2.9], i.order[k] === 'reverse' ? 'never goes backwards' : i.order[k] === 'flat' ? 'friction slows it' : i.order[k] === 'exp' ? 'dry drag: constant' : 'oil drag shrinks', 14)]),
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
      [mark(pairC, 'first pair'), seg(pairC, i.ps[2]!, 'hint', 2, { dash: true })],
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
const W3C: V3 = [0, 0, 1.4];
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
      { k: 'path3', pts: sp.slice(0, -1), role: 'accent' },
      { k: 'arrow3', from: sp[11]!, to: sp[12]!, role: 'accent' },
      { k: 'text3', at: [W3C[0], W3C[1], W3C[2] + (i.ax === 'z' ? 0.6 : 1.6)], text: `spins ${i.w} rad/s` },
    ], { distance: 7.5, target: [0, 0, 1.2] });
  },
  widget: () => ({ k: 'point3', start: [W3C[0] + 0.8, W3C[1] - 0.8, W3C[2] + 0.8] }),
  truth: w3tip,
  tolerance: 0.25,
  reveal: (i) => [{ k: 'arrow3', from: W3C, to: w3tip(i), role: 'truth', width: 3, label: 'ω' }],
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
    { test: (q, i) => { const t = w3tip(i); return Math.hypot(q[0] - (2 * W3C[0] - t[0]), q[1] - (2 * W3C[1] - t[1]), q[2] - (2 * W3C[2] - t[2])) < 0.3; }, hint: () => [note3([0, 0, 3.4], 'right hand: flip')] },
    { test: (q, i) => { const nn = W3AX[i.ax].n, d = [q[0] - W3C[0], q[1] - W3C[1], q[2] - W3C[2]]; return Math.abs(dot(d, nn)) < 0.3 && norm(d) > 0.5; }, hint: () => [note3([0, 0, 3.4], 'ω is along axle')] },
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
    ...b.map(([x, m]) => circ([x, 0], 0.16 + 0.1 * m, 'given', { fill: true })),
    circ([0, 0], 0.22, 'accent', { fill: true }), ...spinArrow([0, 0], 0.75, 0.6, 2.6, 'accent'));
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
    return { ...sc, els: [...sc.els, txt([0, 1.7], 'axis = red dot', 15, 'accent'), txt([0, -1.0], 'beads: 1 kg', 15), txt([0, -1.75], 'big bead = 2 kg', 14, 'fixed'), txt([3.1, 1.0], 'same τ', 18)] };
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
    hbar(0, moiAt(i, i.r1), 1.4, 0.45, 'given'), txt([moiAt(i, i.r1) + 1.2, 1.4], `I = ${moiAt(i, i.r1)}`, 14),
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
interface PendI { T1: number; k: number }
const PEND_CASES: PendI[] = [{ T1: 1, k: 4 }, { T1: 2, k: 4 }, { T1: 1.5, k: 4 }, { T1: 1, k: 9 }, { T1: 2, k: 0.25 }, { T1: 3, k: 0.25 }, { T1: 4, k: 0.25 }, { T1: 0.5, k: 9 }, { T1: 2.5, k: 4 }];
const pendLen = defineProbe<PendI, number>({
  id: 'physics.pendulum/longer-period', concept: 'physics.pendulum', pattern: 'place-point', prompt: 'Where is the period of pendulum B?', difficulty: 3,
  generate: (r) => r.pick(PEND_CASES),
  scene: ({ T1, k }) => {
    const unit = 5.2 / Math.max(k, 1), L1 = unit, L2 = unit * k, top = 7.2;
    const bob = (x: number, L: number, role: Role): El2[] => [
      seg([x, top], [x + L * Math.sin(0.25), top - L * Math.cos(0.25)], role, 2), circ([x + L * Math.sin(0.25), top - L * Math.cos(0.25)], 0.3, role, { fill: true }),
      { k: 'arc', c: [x, top], r: L, a0: -PI / 2 - 0.3, a1: -PI / 2 + 0.3, role: 'fixed', dash: true },
    ];
    return scene2([-0.8, -2.2, 10.8, 7.9],
      rect(0.8, top, 9.2, top + 0.3, 'fixed', true, 1.5),
      ...bob(2.6, L1, 'given'), txt([1.4, top - L1 / 2], 'L', 17), txt([4.1, top - 0.6], `T = ${n(T1)} s`, 16),
      ...bob(7.0, L2, 'accent'), txt([5.6, top - L2 / 2], k < 1 ? 'L/4' : `${k}L`, 17, 'accent'), txt([8.5, top - 0.6], 'T = ?', 16, 'accent'),
      { k: 'numberline', from: 0, to: 10, step: 0.5, role: 'fixed' }, txt([5, -1.55], 'period (s)', 13, 'fixed'),
      pt([T1, 0], 'given', 6, 'A'));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ T1, k }) => T1 * Math.sqrt(k),
  reveal: ({ T1, k }) => [truthPoint([T1 * Math.sqrt(k), 0], `${n(T1 * Math.sqrt(k))} s`)],
  hints: ({ T1, k }) => [
    [ring([1.4, 7.2 - 2.6 / Math.max(k, 1)], 0.6), ring([5.6, 7.2 - (2.6 * k) / Math.max(k, 1)], 0.6)],
    [note([5, 1.1], 'T ∝ √L', 18)],
    [k > 1 ? bracket(T1, Math.min(10, T1 * k)) : bracket(T1 * k, T1)],
    [note([8.5, 1.1], `√${k < 1 ? '¼' : k} = ${n(Math.sqrt(k))}`, 16)],
  ],
  misconceptions: [
    { test: (p, { T1, k }) => near(p, T1 * k), hint: () => [note([8.5, 1.8], 'square root of L', 15)] },
    { test: (p, { T1 }) => near(p, T1), hint: () => [note([8.5, 1.8], 'length matters', 15)] },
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

export const probes = [velTrail, velSlope, accTurn, accSketch, pushEqual, netForce, throwSketch, ledgeDrop, momStick, momImpulse, doorChoice, torqueValue, ropeUseful, workArea, powerDot, liftOrder, keSpeed, keFromEnergy, peSlope, peOrder, rampSpeed, energyBars, springPull, sdForce, slideSketch, fricChoice, rodBalance, comPlane, spokeAfter, rateRead, omegaAxis, omegaCross, moiChoice, moiSlide, pendLen, swingSketch];
