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
      [seg(p, [p[0] + u[0]! * 3.2, p[1] + u[1]! * 3.2], 'hint', 2.5, { dash: true }), note([p[0] - u[1]! * 0.8, p[1] + u[0]! * 0.8], 'on this line', 14)],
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
      txt([(a + b) / 2 * XT_X, 8.9], 'v = ?', 20, 'accent'));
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
    arr([0, 0], F1, 'accent', 3, 'F₁'), arr([0, 0], F2, 'accent', 3, 'F₂'),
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
    arr([0, 0], i.p1, 'given', 3, 'p'), arr([0, 0], i.F, 'accent', 3, 'F'),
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

export const probes = [velTrail, velSlope, accTurn, accSketch, pushEqual, netForce, throwSketch, ledgeDrop, momStick, momImpulse];
