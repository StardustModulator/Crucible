// Graph repair, part 1: rungs the prerequisite graph was missing, plus two probes that train a step
// existing concepts only stated in a hint.
//   geometry.distance-3d            — Pythagoras twice: floor diagonal, then the rise
//   geometry.perpendicular-bisector — the points equally far from A and B; the center through three points
//   geometry.ball-volume            — (4/3)πr³, a little over half the cube; volume scales by k³
//   linalg.det-of-exp               — e^(tA) scales area by e^(t tr A): never 0, never negative
//   physics.spin-exchange           — parts of a free system turn against each other: I_a Δa + I_b Δb = 0
//   linalg.det-multilinear          — det A of a slanted 3×3 box = c₁ · (c₂ × c₃) (columns-box)
//   rigid.rotation-eigen            — where a rotation's eigenvalues can sit (where-eigen-live)
// Every probe is a picture: the learner drags a point, turns a stripe, sets a length or picks cards.
import {
  defineProbe, scene2, scene3, ring, ring3, note, note3, mark, bracket, truthPoint, truthText, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Role,
} from '../kit.ts';
import { add, sub, scale, norm, normalize, cross, dot, det, mul, identity, homog, angleDiff, wrap } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type P2 = readonly number[];
const vv = (a: P2): V2 => [a[0]!, a[1]!];
const v3 = (a: P2): V3 => [a[0]!, a[1]!, a[2]!];
const dg = (d: number) => `${Math.round(d)}°`.replace('-', '−');
const sgnDg = (d: number) => (d > 0 ? `+${dg(d)}` : dg(d));
const txt = (at: P2, text: string, role: Role = 'given', size = 17): El2 => ({ k: 'text', at: vv(at), text, role, size });
const seg = (a: P2, b: P2, role: Role = 'given', width = 2, dash = false): El2 =>
  ({ k: 'segment', a: vv(a), b: vv(b), role, width, ...(dash ? { dash } : {}) });
const arr = (from: P2, to: P2, role: Role = 'given', width = 2.5, label?: string): El2 =>
  ({ k: 'arrow', from: vv(from), to: vv(to), role, width, ...(label ? { label } : {}) });
const pt = (at: P2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at: vv(at), role, size, ...(label ? { label } : {}) });
const circ = (c: P2, r: number, role: Role = 'fixed', dash = false, fill = false, width = 2): El2 =>
  ({ k: 'circle', c: vv(c), r, role, width, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcEl = (c: P2, r: number, a0: number, a1: number, role: Role = 'given', label?: string, wedge = false, width = 2): El2 =>
  ({ k: 'arc', c: vv(c), r, a0, a1, role, width, ...(wedge ? { wedge } : {}), ...(label ? { label } : {}) });
const poly = (pts: readonly P2[], role: Role = 'given', width = 2, closed = false, fill = false, dash = false): El2 =>
  ({ k: 'polyline', pts: pts.map(vv), role, width, closed, fill, ...(dash ? { dash } : {}) });
const P = (t: number, r = 1, c: P2 = [0, 0]): V2 => [c[0]! + r * Math.cos(t), c[1]! + r * Math.sin(t)];
const perp = (u: P2): V2 => [-u[1]!, u[0]!];
const mid = (a: P2, b: P2): V2 => [(a[0]! + b[0]!) / 2, (a[1]! + b[1]!) / 2];
const d2 = (a: P2, b: P2) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!);
/** A small right-angle mark at `at` between directions u and w. */
const rightMark = (at: P2, u: P2, w: P2, s = 0.3, role: Role = 'hint'): El2 => {
  const a = add(at, scale(normalize(u), s)), b = add(a, scale(normalize(w), s)), c = add(at, scale(normalize(w), s));
  return poly([a, b, c], role, 2);
};
/** The part of the line through `p` along `u` that lies inside the view (a long segment, clipped by a box). */
function lineIn(p: P2, u: P2, view: readonly number[], role: Role, width = 2, dash = false): El2 {
  const [x0, y0, x1, y1] = view as [number, number, number, number];
  let lo = -1e3, hi = 1e3;
  for (const [pk, uk, a, b] of [[p[0]!, u[0]!, x0, x1], [p[1]!, u[1]!, y0, y1]] as const) {
    if (Math.abs(uk) < 1e-9) continue;
    const s0 = (a - pk) / uk, s1 = (b - pk) / uk;
    lo = Math.max(lo, Math.min(s0, s1)); hi = Math.min(hi, Math.max(s0, s1));
  }
  return seg(add(p, scale(u, lo)), add(p, scale(u, hi)), role, width, dash);
}

// 3D helpers
const s3 = (a: P2, b: P2, role: Role = 'given', width = 2, dash = false): El3 =>
  ({ k: 'segment3', a: v3(a), b: v3(b), role, width, ...(dash ? { dash } : {}) });
const t3 = (at: P2, text: string, role: Role = 'given', size = 15): El3 => ({ k: 'text3', at: v3(at), text, role, size });
const p3 = (at: P2, role: Role = 'accent', size = 0.12, label?: string): El3 => ({ k: 'point3', at: v3(at), role, size, ...(label ? { label } : {}) });
const a3 = (from: P2, to: P2, role: Role = 'given', label?: string, width = 3): El3 =>
  ({ k: 'arrow3', from: v3(from), to: v3(to), role, width, ...(label ? { label } : {}) });
/** The 12 edges of the slanted box spanned by u, v, w from the origin. */
function boxEdges(u: P2, v: P2, w: P2, role: Role, width = 1.6, dash = false, o: P2 = [0, 0, 0]): El3[] {
  const c = [[0, 0, 0], u, v, w, add(u, v), add(u, w), add(v, w), add(add(u, v), w)].map((x) => add(x, o));
  const E: [number, number][] = [[0, 1], [0, 2], [0, 3], [1, 4], [1, 5], [2, 4], [2, 6], [3, 5], [3, 6], [4, 7], [5, 7], [6, 7]];
  return E.map(([i, j]) => s3(c[i]!, c[j]!, role, width, dash));
}
/** A matrix written as rows of text in 2D world units. */
function mx2(M: readonly (readonly number[])[], at: P2, role: Role = 'given', cw = 1.1, ch = 0.7, size = 19): El2[] {
  const [x0, y0] = [at[0]!, at[1]!], x1 = x0 + M[0]!.length * cw, y1 = y0 - M.length * ch, t = 0.14;
  return [
    poly([[x0 + t, y0], [x0, y0], [x0, y1], [x0 + t, y1]], role, 2),
    poly([[x1 - t, y0], [x1, y0], [x1, y1], [x1 - t, y1]], role, 2),
    ...M.flatMap((row, i) => row.map((v, j) => txt([x0 + (j + 0.5) * cw, y0 - (i + 0.5) * ch], n(v), role, size))),
  ];
}
const rowsTxt = (M: readonly (readonly number[])[]) => `[${M.map((r) => r.map((x) => n(x)).join(' ')).join('; ')}]`;

// ═════════════════════════ geometry.distance-3d ═════════════════════════
// Edge triples whose space diagonal is a whole number: a² + b² + c² = d².
const QUADS: readonly (readonly [number, number, number])[] = [[1, 2, 2], [2, 3, 6], [2, 4, 4], [3, 6, 6], [4, 4, 7], [1, 4, 8], [2, 6, 9], [6, 6, 7]];
const hyp = (...xs: number[]) => Math.sqrt(xs.reduce((s, x) => s + x * x, 0));

// 1. The corner-to-corner line of a box: floor diagonal first, then the rise.
interface BoxI { a: number; b: number; c: number }
const boxDiag = defineProbe<BoxI, number>({
  id: 'geometry.distance-3d/box-diagonal', concept: 'geometry.distance-3d', pattern: 'set-value', prompt: 'How long is the corner-to-corner line?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const q = r.shuffle([...r.pick(QUADS)]);
      if (hyp(q[0]!, q[1]!, q[2]!) - hyp(q[0]!, q[1]!) >= 0.75) return { a: q[0]!, b: q[1]!, c: q[2]! };   // the rise must matter
    }
  },
  scene: ({ a, b, c }) => {
    const m = Math.max(a, b, c);
    return scene3([
      { k: 'floor', size: 2 * Math.max(a, b) + 4, step: 1 },
      ...boxEdges([a, 0, 0], [0, b, 0], [0, 0, c], 'given', 1.8),
      t3([a / 2, -0.6, 0], String(a)), t3([a + 0.6, b / 2, 0], String(b)), t3([a + 0.5, -0.4, c / 2], String(c)),
      p3([0, 0, 0], 'accent', 0.14), p3([a, b, c], 'accent', 0.14),
      s3([0, 0, 0], [a, b, c], 'ghost', 2.5, true), t3([a / 2 - 0.4, b / 2, c / 2 + 0.5], '?', 'accent', 20),
    ], { distance: 2.6 * m + 6, target: [a / 2, b / 2, c / 2], yaw: -0.75, pitch: 0.38 });
  },
  widget: () => ({ k: 'value', min: 0, max: 20, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ a, b, c }) => hyp(a, b, c),
  reveal: ({ a, b, c }) => [
    s3([0, 0, 0], [a, b, c], 'truth', 4), t3([a / 2 + 0.5, b / 2, c / 2 + 0.6], n(hyp(a, b, c)), 'truth', 20),
    t3([a / 2, b / 2, c + 1.4], `√(${a * a} + ${b * b} + ${c * c})`, 'truth', 16),
  ],
  hints: ({ a, b, c }) => {
    const fd = hyp(a, b);
    return [
      [ring3([a, b, 0], 0.35), t3([a + 0.4, b + 0.6, 0.3], 'via this corner', 'hint')],
      [s3([0, 0, 0], [a, b, 0], 'hint', 2.5, true), t3([a / 2, b / 2 - 0.5, 0.2], `√(${a}² + ${b}²)`, 'hint')],
      [t3([a / 2, b / 2, c + 2.2], `longer than ${n(fd, 1)}`, 'hint'), t3([a / 2, b / 2, c + 2.9], `shorter than ${n(fd + c, 1)}`, 'hint')],
      [s3([a, b, 0], [a, b, c], 'hint', 3), note3([a + 0.5, b + 0.3, c / 2], `d² = ${a * a + b * b} + ${c * c}`)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, c }) => p === a + b + c, hint: () => [note3([0, 0, -1], 'straight, not along edges')] },
    { test: (p, { a, b }) => Math.abs(p - hyp(a, b)) < 0.3, hint: ({ a, b, c }) => [note3([a, b, c + 0.8], 'it also rises')] },
    { test: (p, { a, b, c }) => Math.abs(p - (hyp(a, b) + c)) < 0.3, hint: () => [note3([0, 0, -1], 'square the legs first')] },
  ],
});

// 2. Two points at different heights: subtract coordinates, then Pythagoras twice.
interface PairI { p: V3; q: V3 }
const twoPoints = defineProbe<PairI, number>({
  id: 'geometry.distance-3d/two-points', concept: 'geometry.distance-3d', pattern: 'set-value', prompt: 'How far apart are p and q?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q4 = r.shuffle([...r.pick(QUADS.slice(0, 6))]);
      const dz = q4[2]!;
      if (dz > 7 || hyp(q4[0]!, q4[1]!, dz) - hyp(q4[0]!, q4[1]!) < 0.75) continue;   // the rise must matter
      const dx = r.sign() * q4[0]!, dy = r.sign() * q4[1]!;
      const p: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 2)];
      const q: V3 = [p[0] + dx, p[1] + dy, p[2] + dz];
      if (Math.max(...[p[0], p[1], q[0], q[1]].map(Math.abs)) > 7 || q[2] > 8) continue;
      if (Math.abs(norm(q) - hyp(dx, dy, dz)) < 0.6) continue;          // "distance from the origin" must look different
      return { p, q };
    }
  },
  scene: ({ p, q }) => {
    const c = scale(add(p, q), 0.5);
    return scene3([
      { k: 'floor', size: 18, step: 1 },
      s3(p, [p[0], p[1], 0], 'fixed', 1.5, true), s3(q, [q[0], q[1], 0], 'fixed', 1.5, true),
      p3([p[0], p[1], 0], 'fixed', 0.08), p3([q[0], q[1], 0], 'fixed', 0.08),
      p3(p, 'accent', 0.16, 'p'), p3(q, 'accent', 0.16, 'q'),
      t3([p[0], p[1], p[2] + 0.8], `(${p.map(n).join(', ')})`, 'given', 15), t3([q[0], q[1], q[2] + 0.8], `(${q.map(n).join(', ')})`, 'given', 15),
      s3(p, q, 'ghost', 2.2, true),
    ], { distance: 17, target: v3(c), yaw: -0.6, pitch: 0.35 });
  },
  widget: () => ({ k: 'value', min: 0, max: 16, step: 0.5, display: 'slider', start: 0 }),
  truth: ({ p, q }) => norm(sub(q, p)),
  reveal: ({ p, q }) => [s3(p, q, 'truth', 4), t3(add(scale(add(p, q), 0.5), [0.6, 0, 0.6]), n(norm(sub(q, p))), 'truth', 20)],
  hints: ({ p, q }) => {
    const [dx, dy, dz] = sub(q, p) as [number, number, number], corner: V3 = [q[0], q[1], p[2]];
    return [
      [ring3(p, 0.4), ring3(q, 0.4)],
      [note3([p[0], p[1], p[2] - 1.2], `Δ = (${[dx, dy, dz].map(n).join(', ')})`)],
      [s3([p[0], p[1], 0], [q[0], q[1], 0], 'hint', 2.5, true), note3(v3(scale(add([p[0], p[1], 0], [q[0], q[1], 0]), 0.5)), `floor: √${dx * dx + dy * dy}`)],
      [s3(p, corner, 'hint', 2.5), s3(corner, q, 'hint', 2.5), note3(v3(add(corner, [0.5, 0.5, dz / 2])), `d² = ${dx * dx + dy * dy} + ${dz * dz}`)],
    ];
  },
  misconceptions: [
    { test: (v, { p, q }) => v === Math.abs(q[0] - p[0]) + Math.abs(q[1] - p[1]) + Math.abs(q[2] - p[2]), hint: ({ p }) => [note3([p[0], p[1], p[2] - 2], 'straight, not along edges')] },
    { test: (v, { p, q }) => Math.abs(v - hyp(q[0] - p[0], q[1] - p[1])) < 0.3, hint: ({ q }) => [note3([q[0], q[1], q[2] + 1.6], 'q sits higher too')] },
    { test: (v, { q }) => Math.abs(v - norm(q)) < 0.3, hint: ({ p }) => [note3([p[0], p[1], p[2] - 2], 'from p, not the origin')] },
  ],
});

// ═════════════════════════ geometry.perpendicular-bisector ═════════════════════════
const PBV = [-6, -4.5, 6, 4.5] as const;
const off = (p: V2, A: V2, B: V2) => Math.abs(d2(p, A) - d2(p, B));

// 1. Place any point (off the segment) that is as far from A as from B.
interface EqI { A: V2; B: V2; T: V2; S: V2 }
const eqOk = (p: P2, { A, B }: { A: V2; B: V2 }) => off(vv(p), A, B) <= 0.2 && d2(p, mid(A, B)) >= 0.6;
const equalFar = defineProbe<EqI, V2>({
  id: 'geometry.perpendicular-bisector/equal-distance', concept: 'geometry.perpendicular-bisector', pattern: 'place-point', prompt: 'Place a point equally far from A, B.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const A: V2 = [r.int(-4, 1), r.int(-3, 3)], B: V2 = [A[0] + r.int(2, 5), A[1] + r.sign() * r.int(0, 3)];
      const L = d2(A, B), u = normalize(sub(B, A));
      if (L < 3 || L > 6 || Math.abs(B[1]) > 3.5 || B[0] > 4.5) continue;
      if (Math.abs(dot(u, [Math.SQRT1_2, -Math.SQRT1_2])) < 0.45) continue;   // a step of (1.5, −1.5) must leave the line
      const M = mid(A, B), nn = perp(u), s = r.sign() * 2.2, T = vv(add(M, scale(nn, s)));
      if (T[0] < -5.4 || T[0] > 5.4 || T[1] < -4 || T[1] > 4) continue;
      const S: V2 = [r.pick([-5, 5]), r.pick([-3.8, 3.8])];
      if (eqOk(S, { A, B }) || eqOk(add(T, [1.5, -1.5]), { A, B })) continue;
      return { A, B, T, S };
    }
  },
  scene: ({ A, B }) => scene2(PBV, { k: 'grid', step: 1, role: 'fixed' }, seg(A, B, 'given', 2),
    pt(A, 'accent', 8, 'A'), pt(B, 'accent', 8, 'B')),
  widget: ({ S }) => ({ k: 'point', start: S, snap: 0.1 }),
  truth: ({ T }) => T,
  judge: (p, i) => ({ ok: eqOk(p, i), err: off(vv(p), i.A, i.B) }),
  live: ({ A, B }, p) => [seg(p, A, 'pred', 1.5, true), seg(p, B, 'pred', 1.5, true)],
  reveal: ({ A, B, T }) => {
    const M = mid(A, B), u = normalize(sub(B, A));
    return [lineIn(M, perp(u), PBV, 'truth', 2.5), rightMark(M, u, perp(u), 0.35, 'truth'), truthPoint(T), seg(T, A, 'truth', 1.5, true), seg(T, B, 'truth', 1.5, true)];
  },
  hints: ({ A, B }) => {
    const M = mid(A, B), L = d2(A, B), rr = 0.75 * L, h = Math.sqrt(rr * rr - (L / 2) ** 2), nn = perp(normalize(sub(B, A)));
    return [
      [ring(A, 0.5), ring(B, 0.5)],
      [note([-3.6, -3.9], 'equal to both')],
      [mark(M, 'halfway')],
      [circ(A, rr, 'hint', true), circ(B, rr, 'hint', true), mark(vv(add(M, scale(nn, h)))), mark(vv(add(M, scale(nn, -h))))],
    ];
  },
  misconceptions: [
    { test: (p, { A, B }) => d2(p, mid(A, B)) < 0.6, hint: () => [note([3.2, -3.9], 'leave the segment')] },
    { test: (p, { A, B }) => off(vv(p), A, B) > 0.2 && d2(p, A) < d2(p, B), hint: ({ A }) => [note(vv(add(A, [0, 0.8])), 'closer to A')] },
    { test: (p, { A, B }) => off(vv(p), A, B) > 0.2 && d2(p, B) < d2(p, A), hint: ({ B }) => [note(vv(add(B, [0, 0.8])), 'closer to B')] },
  ],
});

// 2. A and B above a rail: the one spot on the rail equally far from both.
interface RailI { A: V2; B: V2; x: number }
const railX = (A: V2, B: V2) => (B[0] ** 2 + B[1] ** 2 - A[0] ** 2 - A[1] ** 2) / (2 * (B[0] - A[0]));
const railSpot = defineProbe<RailI, number>({
  id: 'geometry.perpendicular-bisector/rail-spot', concept: 'geometry.perpendicular-bisector', pattern: 'place-point', prompt: 'Where on the rail is it equally far?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const A: V2 = [r.int(-6, 2), r.int(1, 4)], B: V2 = [A[0] + r.int(2, 5), r.int(1, 4)];
      if (A[1] === B[1] || B[0] > 6) continue;
      const x = railX(A, B);
      if (Math.abs(x * 2 - Math.round(x * 2)) > 1e-9 || Math.abs(x) > 7 || Math.abs(x) < 0.75) continue;
      if (Math.abs(x - mid(A, B)[0]) < 1) continue;   // "straight below the midpoint" must be wrong
      return { A, B, x };
    }
  },
  scene: ({ A, B }) => scene2([-8.8, -2.2, 8.8, 5.2], { k: 'numberline', from: -8, to: 8, step: 1, role: 'fixed' },
    txt([-7.6, 0.45], 'rail', 'fixed', 15), seg(A, B, 'given', 1.5, true), pt(A, 'accent', 8, 'A'), pt(B, 'accent', 8, 'B')),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.5, display: 'numberline', start: 0 }),
  truth: ({ x }) => x,
  live: ({ A, B }, p) => [seg([p, 0], A, 'pred', 1.5, true), seg([p, 0], B, 'pred', 1.5, true)],
  reveal: ({ A, B, x }) => {
    const M = mid(A, B), u = normalize(sub(B, A));
    return [seg(add(M, scale(sub([x, 0], M), -0.25)), [x, 0], 'truth', 2.5), rightMark(M, u, sub([x, 0], M), 0.35, 'truth'),
      seg([x, 0], A, 'truth', 1.5, true), seg([x, 0], B, 'truth', 1.5, true), truthPoint([x, 0], n(x))];
  },
  hints: ({ A, B, x }) => {
    const M = mid(A, B), u = normalize(sub(B, A)), nn = perp(u), lo = Math.floor(x) - 1;
    return [
      [ring(A, 0.5), ring(B, 0.5)],
      [mark(M, 'halfway')],
      [bracket(lo, lo + 3)],
      [seg(add(M, scale(nn, -1.6)), add(M, scale(nn, 1.6)), 'hint', 2, true), rightMark(M, u, nn, 0.3)],
    ];
  },
  misconceptions: [
    { test: (p, { A, B }) => Math.abs(p - mid(A, B)[0]) <= 0.25, hint: () => [note([4.5, 4.6], 'not straight below M')] },
    { test: (p, { A, B }) => Math.abs(p - A[0]) <= 0.25 || Math.abs(p - B[0]) <= 0.25, hint: () => [note([4.5, 4.6], 'equal from both, not one')] },
  ],
});

// 3. Three points: the center of the circle through them (where two bisectors cross).
interface CenI { O: V2; pts: V2[] }
const LATTICE: Record<number, V2[]> = {
  5: [[1, 2], [2, 1], [-1, 2], [-2, 1], [1, -2], [2, -1], [-1, -2], [-2, -1]],
  10: [[1, 3], [3, 1], [-1, 3], [-3, 1], [1, -3], [3, -1], [-1, -3], [-3, -1]],
  13: [[2, 3], [3, 2], [-2, 3], [-3, 2], [2, -3], [3, -2], [-2, -3], [-3, -2]],
  25: [[3, 4], [4, 3], [-3, 4], [-4, 3], [3, -4], [4, -3], [-3, -4], [-4, -3], [5, 0], [0, 5], [-5, 0], [0, -5]],
};
const CV = [-7.5, -7.5, 7.5, 7.5] as const;
const centroid = (ps: V2[]): V2 => [(ps[0]![0] + ps[1]![0] + ps[2]![0]) / 3, (ps[0]![1] + ps[1]![1] + ps[2]![1]) / 3];
const circCenter = defineProbe<CenI, V2>({
  id: 'geometry.perpendicular-bisector/circle-center', concept: 'geometry.perpendicular-bisector', pattern: 'place-point', prompt: 'Place the center of the circle through them.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const r2 = r.pick([5, 10, 13, 25]), O: V2 = r2 === 25 ? [r.int(-1, 1), r.int(-1, 1)] : [r.int(-2, 2), r.int(-2, 2)];
      const pts = r.shuffle([...LATTICE[r2]!]).slice(0, 3).map((o) => vv(add(O, o)));
      const [a, b, c] = pts as [V2, V2, V2];
      if (Math.min(d2(a, b), d2(b, c), d2(a, c)) < 2.5) continue;
      if (Math.abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) < 6) continue;
      if (d2(centroid(pts), O) < 0.9 || d2(O, [-6.5, -6.5]) < 1) continue;
      return { O, pts };
    }
  },
  scene: ({ pts }) => scene2(CV, { k: 'grid', step: 1, role: 'fixed' }, ...pts.map((p, k) => pt(p, 'accent', 8, 'ABC'[k]))),
  widget: () => ({ k: 'point', start: [-6.5, -6.5], snap: 0.5 }),
  truth: ({ O }) => O,
  tolerance: 0.3,
  live: ({ pts }, p) => pts.map((q) => seg(p, q, 'pred', 1.3, true)),
  reveal: ({ O, pts }) => {
    const [a, b, c] = pts as [V2, V2, V2];
    return [circ(O, d2(O, a), 'truth', false, false, 2.5), lineIn(mid(a, b), perp(sub(b, a)), CV, 'truth', 1.5, true),
      lineIn(mid(b, c), perp(sub(c, b)), CV, 'truth', 1.5, true), truthPoint(O)];
  },
  hints: ({ pts }) => {
    const [a, b, c] = pts as [V2, V2, V2], Mb = mid(b, c), ub = normalize(sub(c, b));
    return [
      [ring(a, 0.5), ring(b, 0.5)],
      [note([-4.6, 6.8], 'equal to all')],
      [lineIn(mid(a, b), perp(sub(b, a)), CV, 'hint', 2, true), note(vv(add(mid(a, b), [0.4, -0.6])), 'A, B equal')],
      [mark(Mb), seg(add(Mb, scale(perp(ub), -1.2)), add(Mb, scale(perp(ub), 1.2)), 'hint', 2), rightMark(Mb, ub, perp(ub), 0.3)],
    ];
  },
  misconceptions: [
    { test: (p, { pts }) => d2(p, centroid(pts)) < 0.4, hint: () => [note([3.6, 6.8], 'average is not center')] },
    { test: (p, { pts }) => pts.some((q) => d2(p, q) < 0.4), hint: () => [note([3.6, 6.8], 'inside, equally far')] },
  ],
});

// ═════════════════════════ geometry.ball-volume ═════════════════════════
const ballV = (r: number) => (4 / 3) * PI * r ** 3;
const BALL_STEP: Record<number, number> = { 1: 0.1, 1.5: 0.25, 2: 0.5, 3: 1 };
// 1. A ball inside the cube that just holds it: how much does the ball hold?
interface BallI { r: number }
const ballInCube = defineProbe<BallI, number>({
  id: 'geometry.ball-volume/ball-in-cube', concept: 'geometry.ball-volume', pattern: 'set-value', prompt: 'How much does the ball hold?', difficulty: 2,
  generate: (r) => ({ r: r.pick([1, 1.5, 2, 3]) }),
  scene: ({ r }) => scene3([
    { k: 'floor', size: 6 * r + 2, step: r },
    { k: 'sphere3', c: [0, 0, r], r, role: 'given', opacity: 0.55 },
    ...boxEdges([2 * r, 0, 0], [0, 2 * r, 0], [0, 0, 2 * r], 'fixed', 1.6, false, [-r, -r, 0]),
    s3([0, 0, r], [r, 0, r], 'accent', 2.5), t3([r / 2, 0, r + 0.25 * r], `r = ${n(r)}`, 'accent', 16),
    t3([0, 0, 2 * r + 0.6 * r], `cube: ${n(8 * r ** 3)}`, 'given', 16), t3([-r, -r, 2 * r + 0.3 * r], 'π ≈ 3.14', 'fixed', 14),
  ], { distance: 7.5 * r + 2, target: [0, 0, r], yaw: -0.7, pitch: 0.35 }),
  widget: ({ r }) => ({ k: 'value', min: 0, max: 8 * r ** 3, step: BALL_STEP[r]!, display: 'slider', start: 0 }),
  truth: ({ r }) => ballV(r),
  judge: (p, { r }) => ({ ok: Math.abs(p - ballV(r)) <= 0.03 * ballV(r), err: Math.abs(p - ballV(r)) }),
  // The predicted volume poured into the cube: the water level shows what share of the cube it is.
  live: ({ r }, p) => {
    const h = Math.max(0.02, Math.min(2 * r, p / (4 * r * r)));
    return [{ k: 'box3', g: homog(identity(3), [0, 0, h / 2]), half: [r, r, h / 2], role: 'pred', opacity: 0.22 }];
  },
  reveal: ({ r }) => {
    const h = ballV(r) / (4 * r * r);
    return [{ k: 'box3', g: homog(identity(3), [0, 0, h / 2]), half: [r, r, h / 2], role: 'truth', opacity: 0.3 },
      t3([0, 0, 2 * r + 1.1 * r], `(4/3)π r³ ≈ ${n(ballV(r), 1)}`, 'truth', 17), t3([r * 1.3, -r, h], '≈ 0.52 of cube', 'truth', 15)];
  },
  hints: ({ r }) => [
    [ring3([0, 0, r], r * 1.04), note3([-r, r, 2 * r + 0.3 * r], 'the ball only')],
    [note3([r * 1.4, r, r * 1.6], `less than ${n(8 * r ** 3)}`)],
    [{ k: 'box3', g: homog(identity(3), [0, 0, r / 2]), half: [r, r, r / 2], role: 'hint', opacity: 0.18 }, note3([r * 1.4, r, r * 0.9], `half: ${n(4 * r ** 3)}`), note3([r * 1.4, r, r * 0.3], 'a bit more')],
    [note3([-r, r, 2 * r + 0.9 * r], `(4/3)π × ${n(r ** 3, 3)}`)],
  ],
  misconceptions: [
    { test: (p, { r }) => Math.abs(p - 4 * r ** 3) <= 0.03 * 4 * r ** 3, hint: ({ r }) => [note3([r * 1.4, -r, r * 2.2], 'a bit more than half')] },
    { test: (p, { r }) => Math.abs(p - 8 * r ** 3) <= 0.05 * 8 * r ** 3, hint: ({ r }) => [note3([r * 1.4, -r, r * 2.2], 'corners stay empty')] },
    { test: (p, { r }) => Math.abs(p - PI * r ** 3) <= 0.03 * PI * r ** 3, hint: ({ r }) => [note3([r * 1.4, -r, r * 2.2], 'times 4/3 too')] },
    { test: (p, { r }) => Math.abs(p - (4 / 3) * r ** 3) <= 0.05 * r ** 3, hint: ({ r }) => [note3([r * 1.4, -r, r * 2.2], 'π is missing')] },
  ],
});

// 2. A second ball with k times the radius: how many times as much does it hold?
interface ScaleI { r: number; k: number }
const scaleUp = defineProbe<ScaleI, number>({
  id: 'geometry.ball-volume/scale-up', concept: 'geometry.ball-volume', pattern: 'set-value', prompt: 'How many times as much does B hold?', difficulty: 2,
  generate: (r) => { const k = r.pick([2, 3, 1.5, 0.5, 2.5]); return { k, r: k === 0.5 ? 2 : 1 }; },
  scene: ({ r, k }) => {
    const R = k * r, xa = -(r + 0.8), xb = R + 0.8;
    return scene3([
      { k: 'floor', size: 12, step: 1 },
      { k: 'sphere3', c: [xa, 0, r], r, role: 'given', opacity: 0.55 }, { k: 'sphere3', c: [xb, 0, R], r: R, role: 'accent', opacity: 0.45 },
      s3([xa, 0, r], [xa + r, 0, r], 'given', 2.5), s3([xb, 0, R], [xb + R, 0, R], 'accent', 2.5),
      t3([xa, 0, 2 * r + 0.6], `A: r = ${n(r)}`, 'given', 16), t3([xb, 0, 2 * R + 0.6], `B: r = ${n(R)}`, 'accent', 16),
    ], { distance: 13, target: [(xa + xb) / 2, 0, Math.max(r, R)], yaw: -0.25, pitch: 0.3 });
  },
  widget: () => ({ k: 'value', min: 0, max: 30, step: 0.125, display: 'slider', start: 1 }),
  truth: ({ k }) => k ** 3,
  reveal: ({ k }) => [t3([0, 0, -1.2], `${n(k)}³ = ${n(k ** 3, 3)}`, 'truth', 20)],
  hints: ({ r, k }) => {
    const R = k * r, xa = -(r + 0.8), xb = R + 0.8;
    const cube = (x: number, s: number): El3 => ({ k: 'box3', g: homog(identity(3), [x, 0, s]), half: [s, s, s], role: 'hint', opacity: 0.12 });
    return [
      [ring3([xa + r / 2, 0, r], 0.3), ring3([xb + R / 2, 0, R], 0.3)],
      [note3([0, 0, Math.max(2 * r, 2 * R) + 1.6], `radius × ${n(k)}`)],
      [cube(xa, r), cube(xb, R), note3([0, 0, Math.max(2 * r, 2 * R) + 2.3], 'cubes scale too')],
      [note3([0, 0, -0.5], `${n(k)} × ${n(k)} × ${n(k)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p === k, hint: () => [note3([0, 0, -1.9], 'volume, not radius')] },
    { test: (p, { k }) => p === k * k, hint: () => [note3([0, 0, -1.9], 'three directions grow')] },
  ],
});

// ═════════════════════════ linalg.det-of-exp ═════════════════════════
type M2 = [[number, number], [number, number]];
/** e^(tA) for a 2×2 matrix by its power series (|tA| stays small here). */
function expm2(A: M2, t: number): M2 {
  let term: number[][] = identity(2), sum: number[][] = identity(2);
  for (let k = 1; k < 40; k++) {
    term = mul(term, A).map((row) => row.map((x) => (x * t) / k));
    sum = sum.map((row, i) => row.map((x, j) => x + term[i]![j]!));
  }
  return sum as M2;
}
const sqImg = (M: M2): V2[] => [[0, 0], [M[0][0], M[1][0]], [M[0][0] + M[0][1], M[1][0] + M[1][1]], [M[0][1], M[1][1]]];
const unitSq: V2[] = [[0, 0], [1, 0], [1, 1], [0, 1]];

// 1. A and t given: the area of the unit square after e^(tA).
interface AreaI { A: M2; t: number; s: number }
const DOE_V = [-4.6, -2.6, 6.2, 5.2] as const;
const areaAfter = defineProbe<AreaI, number>({
  id: 'linalg.det-of-exp/area-after-t', concept: 'linalg.det-of-exp', pattern: 'set-value', prompt: 'What area does e^(tA) give the square?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const t = r.pick([1, 2]), s = r.pick(t === 1 ? [-1, 0, 1] : [-1, 0, 1, 2]), tau = s / t;
      const fam = r.pick(['diag', 'turn', 'shear'] as const);
      let A: M2;
      if (fam === 'turn') { const b = r.pick([1, 2]) * r.sign(); A = [[tau / 2, -b], [b, tau / 2]]; }
      else {
        const a = r.pick([-1, -0.5, 0, 0.5, 1, 1.5]), d = tau - a;
        if (Math.abs(d) > 1.5 || (a === 0 && d === 0)) continue;
        A = fam === 'diag' ? [[a, 0], [0, d]] : [[a, r.pick([1, -1])], [0, d]];
      }
      const E = expm2(A, t);
      if (Math.max(...E.flat().map(Math.abs)) > 4.6) continue;
      const pts = sqImg(E);
      if (pts.some(([x, y]) => x < -4.4 || x > 6 || y < -2.4 || y > 5 || (x < -0.9 && y > 1.2))) continue;
      return { A, t, s };
    }
  },
  scene: ({ A, t }) => scene2(DOE_V, { k: 'grid', step: 1, role: 'fixed' },
    poly(unitSq, 'fixed', 2, true, true), txt([0.5, 0.5], '1', 'fixed', 15),
    txt([-3.9, 4.25], 'A =', 'given', 20), ...mx2(A, [-3.3, 4.75]),
    txt([-2.2, 2.6], `t = ${t}`, 'accent', 20), txt([-2.2, 1.7], 'e ≈ 2.72', 'fixed', 15)),
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.05, display: 'slider', start: 0 }),
  truth: ({ s }) => Math.exp(s),
  judge: (p, { s }) => { const e = Math.abs(p - Math.exp(s)); return { ok: e <= Math.max(0.04, 0.06 * Math.exp(s)), err: e }; },
  // A square with the predicted area, drawn on the unit square's corner for comparison.
  live: (_i, p) => { const q = Math.sqrt(Math.max(p, 0.0001)); return [poly([[0, 0], [q, 0], [q, q], [0, q]], 'pred', 2, true, false, true)]; },
  reveal: ({ A, t, s }) => [poly(sqImg(expm2(A, t)), 'truth', 2.5, true, true), truthText([3.4, 4.6], `e^(${s}) ≈ ${n(Math.exp(s))}`, 18), truthText([3.4, 3.8], 'det = e^(t tr A)', 15)],
  hints: ({ A, t, s }) => {
    const lo = s === -1 ? 0.3 : s === 0 ? 0.5 : s === 1 ? 2 : 7, hi = s === -1 ? 0.5 : s === 0 ? 2 : s === 1 ? 3 : 8;
    const H = expm2(A, t / 2), half = Math.exp(s / 2);
    return [
      [ring([-2.75, 4.4], 0.42), ring([-1.65, 3.7], 0.42), note([-2.1, 5.0], 'diagonal: tr A', 15)],
      [ring([0.5, 0.5], 0.85), note([2.4, -1.9], 'starts at 1', 15)],
      [note([3.4, 4.6], `between ${n(lo)} and ${n(hi)}`, 15)],
      [poly(sqImg(H), 'hint', 2, true), note([3.4, 3.8], `half time: ${n(half)}`, 15), note([3.4, 3.1], 'same factor again', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { s }) => s !== 0 && Math.abs(p - 1) <= 0.05, hint: () => [note([3.4, 2.3], 'tr A ≠ 0: area changes', 14)] },
    { test: (p, { A, t, s }) => { const v = Math.exp(t * det(A)); return Math.abs(v - Math.exp(s)) > 0.3 && Math.abs(p - v) <= 0.06 * v + 0.04; }, hint: () => [note([3.4, 2.3], 'trace, not det of A', 14)] },
    { test: (p, { s }) => s !== 0 && Math.abs(1 + s - Math.exp(s)) > 0.3 && Math.abs(p - (1 + s)) <= 0.05, hint: () => [note([3.4, 2.3], 'it compounds, like e^t', 14)] },
  ],
});

// 2. Which matrices can never be an exponential? Their area factor would have to reach 0 or below.
type Kind = 'yes' | 'no';
const NE_CARDS: { M: M2; kind: Kind; tag: string }[] = [
  { M: [[2, 0], [0, 0.5]], kind: 'yes', tag: 'stretch' },
  { M: [[0.5, -0.87], [0.87, 0.5]], kind: 'yes', tag: 'turn' },
  { M: [[1, 1], [0, 1]], kind: 'yes', tag: 'shear' },
  { M: [[-1, 0], [0, -1]], kind: 'yes', tag: 'half' },
  { M: [[0, -1.5], [1.5, 0]], kind: 'yes', tag: 'turn' },
  { M: [[1.5, 0.5], [0, 1]], kind: 'yes', tag: 'shear' },
  { M: [[1, 0], [0, -1]], kind: 'no', tag: 'mirror' },
  { M: [[0, 1], [1, 0]], kind: 'no', tag: 'mirror' },
  { M: [[1, 2], [0.5, 1]], kind: 'no', tag: 'flat' },
  { M: [[-1, 0], [0, 1.5]], kind: 'no', tag: 'mirror' },
  { M: [[1, 1], [1, 1]], kind: 'no', tag: 'flat' },
  { M: [[1.5, 0], [0, 0]], kind: 'no', tag: 'flat' },
];
const NEV = [-2.4, -2.4, 2.4, 2.6] as const;
const neCard = (M: M2) => scene2(NEV,
  poly(unitSq, 'fixed', 1.2, true, false, true),
  poly(sqImg(M), 'given', 2, true, true),
  arr([0, 0], [M[0][0], M[1][0]], 'x', 2.5, 'Ae₁'), arr([0, 0], [M[0][1], M[1][1]], 'y', 2.5, 'Ae₂'),
  txt([0, -2.05], rowsTxt(M), 'given', 15));
interface NeI { ids: number[] }
const neverExp = defineProbe<NeI, number[]>({
  id: 'linalg.det-of-exp/never-exp', concept: 'linalg.det-of-exp', pattern: 'pick-picture', prompt: 'Pick every matrix that is never e^A.', difficulty: 3,
  generate: (r) => {
    const yes = NE_CARDS.map((c, k) => (c.kind === 'yes' ? k : -1)).filter((k) => k >= 0), no = NE_CARDS.map((c, k) => (c.kind === 'no' ? k : -1)).filter((k) => k >= 0);
    const nNo = r.int(2, 4);
    return { ids: r.shuffle([...r.shuffle(no).slice(0, nNo), ...r.shuffle(yes).slice(0, 6 - nNo)]) };
  },
  scene: () => scene2([-0.6, -1.6, 4.6, 3.4],
    seg([0, 0], [4.3, 0], 'given', 2.5), seg([0, -1.4], [0, 3.2], 'fixed', 1.4), txt([4.4, -0.35], 't', 'fixed', 15), txt([-0.35, 0], '0', 'given', 15),
    txt([1.2, 3.05], 'area factor', 'given', 15),
    { k: 'curve', f: (x) => Math.exp(0.45 * x), from: 0, to: 2.6, role: 'given', width: 2 },
    { k: 'curve', f: () => 1, from: 0, to: 4, role: 'given', width: 2 },
    { k: 'curve', f: (x) => Math.exp(-0.7 * x), from: 0, to: 4, role: 'given', width: 2 },
    pt([0, 1], 'accent', 7)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => neCard(NE_CARDS[k]!.M)) }),
  truth: ({ ids }) => ids.map((k, i) => (NE_CARDS[k]!.kind === 'no' ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([2.6, 2.4], 'det ≤ 0: never', 16)],
  hints: ({ ids }) => [
    [ring([0, 1], 0.35), note([1.0, 1.75], 'at t = 0: 1', 14)],
    [arr([2.4, 1.35], [3.6, 1.35], 'hint', 2.5), note([2.6, 0.6], 'never reaches 0', 14)],
    [poly([[0, 0], [4.3, 0], [4.3, -1.4], [0, -1.4]], 'hint', 1.5, true, true), note([2.2, -0.8], 'flipped or flat', 14)],
    [note([2.2, -1.3], `${ids.filter((k) => NE_CARDS[k]!.kind === 'no').length} can’t be`, 14)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => NE_CARDS[ids[i]!]!.tag === 'half'), hint: () => [note([2.6, 2.4], 'a half turn: det 1', 14)] },
    { test: (p, { ids }) => ids.some((k, i) => NE_CARDS[k]!.tag === 'flat' && !p.includes(i)), hint: () => [note([2.6, 2.4], 'flat: area 0', 14)] },
    { test: (p, { ids }) => ids.some((k, i) => NE_CARDS[k]!.tag === 'mirror' && !p.includes(i)), hint: () => [note([2.6, 2.4], 'mirror: area below 0', 14)] },
    { test: (p, { ids }) => p.some((i) => NE_CARDS[ids[i]!]!.kind === 'yes'), hint: () => [note([2.6, 2.4], 'det > 0 there', 14)] },
  ],
});

// ═════════════════════════ physics.spin-exchange ═════════════════════════
const SPV = [-5.2, -4.2, 5.2, 4.2] as const;
const stripe = (t: number, r0: number, r1: number, role: Role, width = 5): El2 => seg(P(t, r0), P(t, r1), role, width);

// 1. On a swivel chair, a wheel is turned by a given angle (in the room): how far does the chair turn back?
interface ChairI { Iw: number; Ic: number; dw: number }
const chairTurn = ({ Iw, Ic, dw }: ChairI) => (-Iw * dw) / Ic;
const chairWheel = defineProbe<ChairI, number>({
  id: 'physics.spin-exchange/chair-and-wheel', concept: 'physics.spin-exchange', pattern: 'set-angle', prompt: 'Turn the chair’s stripe to where it ends.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const Iw = r.pick([1, 2]), Ic = r.pick([3, 4, 6, 8]), dw = r.sign() * r.pick([90, 180, 270, 360, 540]);
      const c = Math.abs(chairTurn({ Iw, Ic, dw }));
      if (c >= 30 && c <= 150 && Iw < Ic) return { Iw, Ic, dw };
    }
  },
  scene: ({ Iw, Ic, dw }) => scene2(SPV,
    circ([0, 0], 2.6, 'fixed', false, true), stripe(0, 1.4, 2.6, 'given'), txt([3.2, 0.5], 'chair', 'given', 14),
    circ([0, 0], 1.1, 'accent', false, false, 3), seg(P(0, -1.1), P(0, 1.1), 'accent', 2), seg(P(PI / 2, -1.1), P(PI / 2, 1.1), 'accent', 2),
    arcEl([0, 0], 1.45, 0, dw * DEG, 'accent', `wheel ${sgnDg(dw)}`, false, 2.5),
    txt([-3.9, 3.6], `wheel: I = ${Iw}`, 'accent', 15), txt([-3.9, 2.9], `chair: I = ${Ic}`, 'given', 15),
    txt([3.6, -3.6], 'starts at rest', 'fixed', 13)),
  widget: () => ({ k: 'angle', center: [0, 0], radius: 2.6, start: 0, snap: 5 * DEG }),
  truth: (i) => wrap(chairTurn(i) * DEG),
  live: (_i, p) => (typeof p === 'number' ? [stripe(p, 1.4, 2.6, 'pred'), arcEl([0, 0], 2.0, 0, wrap(p), 'pred', undefined, false, 1.6)] : []),
  reveal: (i) => {
    const c = chairTurn(i);
    return [stripe(c * DEG, 1.4, 2.6, 'truth'), arcEl([0, 0], 2.0, 0, c * DEG, 'truth', dg(c), true),
      truthText([3.0, 3.6], `${i.Iw}·${n(i.dw)} + ${i.Ic}·(${n(c)}) = 0`, 15)];
  },
  hints: (i) => {
    const sg = Math.sign(i.dw), naive = Math.min(Math.abs(i.dw), 175);
    return [
      [ring([-3.4, 3.6], 0.6), ring([-3.4, 2.9], 0.6)],
      [arcEl([0, 0], 3.1, 0, -sg * 35 * DEG, 'hint', 'the other way', false, 2.5)],
      [arcEl([0, 0], 2.3, 0, -sg * naive * DEG, 'hint', undefined, true)],
      [note([3.0, 3.6], `${i.Iw} × ${n(i.dw)}° = ${n(i.Iw * i.dw)}`, 14), note([3.0, 2.9], `${i.Ic} × turn = ${n(-i.Iw * i.dw)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, -chairTurn(i) * DEG) < 8 * DEG, hint: () => [note([3.0, -2.6], 'it turns against the wheel', 14)] },
    { test: (p, i) => angleDiff(p, -i.dw * DEG) < 8 * DEG && angleDiff(-i.dw * DEG, chairTurn(i) * DEG) > 10 * DEG, hint: () => [note([3.0, -2.6], 'heavier part turns less', 14)] },
    { test: (p, i) => angleDiff(p, (-i.Ic * i.dw * DEG) / i.Iw) < 8 * DEG && angleDiff((-i.Ic * i.dw * DEG) / i.Iw, chairTurn(i) * DEG) > 10 * DEG, hint: () => [note([3.0, -2.6], 'big I, small turn', 14)] },
  ],
});

// 2. A satellite's motor turns its reaction wheel by ψ relative to the body: how far does the body turn?
interface SatI { Ib: number; psi: number }
const satTurn = ({ Ib, psi }: SatI) => -psi / (1 + Ib);
const SAT_SHAPE: V2[] = [[-1.6, -1.6], [1.6, -1.6], [1.6, 1.6], [-1.6, 1.6]];
const satBody = (t: number, role: Role, fill: boolean): El2[] => [
  poly(SAT_SHAPE.map((q) => vv([q[0] * Math.cos(t) - q[1] * Math.sin(t), q[0] * Math.sin(t) + q[1] * Math.cos(t)])), role, 2, true, fill),
  stripe(t, 1.6, 2.7, role, 5),
];
const reactionWheel = defineProbe<SatI, number>({
  id: 'physics.spin-exchange/reaction-wheel', concept: 'physics.spin-exchange', pattern: 'set-angle', prompt: 'Turn the antenna to where the body ends.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const Ib = r.pick([2, 3, 4, 5, 7, 8, 11]), psi = r.sign() * r.pick([360, 540, 720]);
      const b = Math.abs(satTurn({ Ib, psi })), naive = Math.abs(psi / Ib);
      if (b >= 30 && b <= 150 && Math.abs(naive - b) >= 12 && angleDiff(naive * DEG, b * DEG) >= 12 * DEG) return { Ib, psi };
    }
  },
  scene: ({ Ib, psi }) => scene2(SPV, ...satBody(0, 'given', true),
    circ([0, 0], 0.9, 'accent', false, false, 3), seg(P(0, -0.9), P(0, 0.9), 'accent', 2), seg(P(PI / 2, -0.9), P(PI / 2, 0.9), 'accent', 2),
    arcEl([0, 0], 1.2, 0, psi * DEG, 'accent', undefined, false, 2.5),
    txt([-3.6, 3.7], `motor: ${sgnDg(psi)}`, 'accent', 15), txt([-3.6, 3.05], 'wheel vs body', 'accent', 13),
    txt([3.5, 3.7], 'wheel: I = 1', 'accent', 15), txt([3.5, 3.05], `body: I = ${Ib}`, 'given', 15),
    txt([3.6, -3.7], 'starts at rest', 'fixed', 13)),
  widget: () => ({ k: 'angle', center: [0, 0], radius: 2.7, start: 0, snap: 5 * DEG }),
  truth: (i) => wrap(satTurn(i) * DEG),
  live: (_i, p) => (typeof p === 'number' ? satBody(p, 'pred', false) : []),
  reveal: (i) => {
    const b = satTurn(i);
    return [...satBody(b * DEG, 'truth', false), arcEl([0, 0], 2.2, 0, b * DEG, 'truth', dg(b), true),
      truthText([-3.4, -3.7], `1·(${n(i.psi)} ${b < 0 ? '−' : '+'} ${n(Math.abs(b), 1)}) + ${i.Ib}·(${n(b, 1)}) = 0`, 14)];
  },
  hints: (i) => {
    const sg = Math.sign(i.psi), naive = Math.min(Math.abs(i.psi / i.Ib), 175);
    return [
      [ring([-2.6, 3.7], 1.0), ring([3.5, 3.05], 1.0)],
      [arcEl([0, 0], 3.2, 0, -sg * 35 * DEG, 'hint', 'body turns back', false, 2.5)],
      [arcEl([0, 0], 2.4, 0, -sg * naive * DEG, 'hint', undefined, true)],
      [note([-3.4, -2.9], 'wheel: ψ + turn', 14), note([-3.4, -3.6], `1·(ψ + turn) + ${i.Ib}·turn = 0`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, (-i.psi / i.Ib) * DEG) < 6 * DEG, hint: () => [note([3.4, -2.8], 'the wheel rides along', 14)] },
    { test: (p, i) => angleDiff(p, -satTurn(i) * DEG) < 8 * DEG, hint: () => [note([3.4, -2.8], 'body turns against wheel', 14)] },
  ],
});

// ═════════════════════════ linalg.det-multilinear: det of a slanted box from its columns ═════════════════════════
interface ColI { c1: V3; c2: V3; c3: V3 }
const colDet = ({ c1, c2, c3 }: ColI) => Math.round(dot(c1, cross(c2, c3)));
const colsOf = ({ c1, c2, c3 }: ColI) => [0, 1, 2].map((r) => [c1[r]!, c2[r]!, c3[r]!]);
const columnsBox = defineProbe<ColI, number>({
  id: 'linalg.det-multilinear/columns-box', concept: 'linalg.det-multilinear', pattern: 'set-value', prompt: 'Set det A from the slanted box.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const c2y = r() < 0.5 ? 0 : r.int(-1, 1);
      const c2: V3 = [r.int(1, 3), c2y, 0], c3: V3 = [r.int(-1, 1), r.int(1, 3), 0];
      const B = c2[0] * c3[1] - c2[1] * c3[0];
      const ord = r() < 0.3;                                   // sometimes c₂, c₃ turn clockwise: c₂ × c₃ points down
      const C2: V3 = ord ? c3 : c2, C3: V3 = ord ? c2 : c3;
      const h = r.int(2, 3), c1: V3 = [r.int(-1, 2), r.int(-1, 2), h];
      const i = { c1, c2: C2, c3: C3 }, D = colDet(i);
      if (Math.abs(B) < 2 || Math.abs(B) > 6 || D === 0 || Math.abs(D) > 18) continue;
      const M = colsOf(i);
      if (Math.abs(M[0]![0]! * M[1]![1]! * M[2]![2]! - D) < 1 || Math.abs(Math.abs(B) - Math.abs(D)) < 1) continue;
      return i;
    }
  },
  scene: (i) => {
    const { c1, c2, c3 } = i, top = Math.max(0, c1[2]) + 1.6;
    return scene3([
      { k: 'floor', size: 10, step: 1 },
      ...boxEdges(c1, c2, c3, 'given', 1.5),
      a3([0, 0, 0], c1, 'z', 'c₁'), a3([0, 0, 0], c2, 'x', 'c₂'), a3([0, 0, 0], c3, 'y', 'c₃'),
      t3([1, 1, top + 0.6], `A = ${rowsTxt(colsOf(i))}`, 'given', 15),
    ], { distance: 13, target: [1, 1, c1[2] / 2], yaw: -0.65, pitch: 0.45 });
  },
  widget: () => ({ k: 'value', min: -20, max: 20, step: 1, display: 'slider', start: 0 }),
  truth: (i) => colDet(i),
  reveal: (i) => [...boxEdges(i.c1, i.c2, i.c3, 'truth', 3), t3([1, 1, Math.max(0, i.c1[2]) + 3], `det = ${colDet(i)}`, 'truth', 20)],
  hints: (i) => {
    const { c1, c2, c3 } = i, nrm = cross(c2, c3), B = nrm[2], up = Math.sign(B);
    return [
      [{ k: 'path3', pts: [[0, 0, 0], c2, v3(add(c2, c3)), c3], closed: true, role: 'hint', width: 4 }, note3(v3(scale(add(c2, c3), 0.5)), 'base: c₂, c₃')],
      [a3([0, 0, 0], [0, 0, 1.6 * up], 'hint', 'c₂ × c₃')],
      [s3(c1, [c1[0], c1[1], 0], 'hint', 2.5, true), note3([c1[0] + 0.4, c1[1], c1[2] / 2], `height ${Math.abs(c1[2])}`)],
      [note3(v3(add(scale(add(c2, c3), 0.5), [0, 0, -0.6])), `base area ${Math.abs(B)}`), note3([1, 1, Math.max(0, c1[2]) + 2.2], 'det = c₁ · (c₂ × c₃)')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const M = colsOf(i); return p === M[0]![0]! * M[1]![1]! * M[2]![2]!; }, hint: () => [note3([1, 1, -1.2], 'columns are slanted')] },
    { test: (p, i) => p === -colDet(i), hint: () => [note3([1, 1, -1.2], 'mind the hand: sign')] },
    { test: (p, i) => Math.abs(p) === Math.abs(cross(i.c2, i.c3)[2]), hint: () => [note3([1, 1, -1.2], 'times the height')] },
  ],
});

// ═════════════════════════ rigid.rotation-eigen: where can a rotation's eigenvalues sit? ═════════════════════════
type EigKind = 'pair' | 'half' | 'ident' | 'skew' | 'big' | 'small' | 'mirror' | 'real';
const EIG_OK: Record<EigKind, boolean> = { pair: true, half: true, ident: true, skew: false, big: false, small: false, mirror: false, real: false };
const KE = 1.5;
const eigPts = (kind: EigKind, th: number): { p: V2; mult?: number }[] => {
  const e = (r: number, a: number): V2 => P(a * DEG, KE * r);
  switch (kind) {
    case 'pair': return [{ p: e(1, 0) }, { p: e(1, th) }, { p: e(1, -th) }];
    case 'half': return [{ p: e(1, 0) }, { p: e(1, 180), mult: 2 }];
    case 'ident': return [{ p: e(1, 0), mult: 3 }];
    case 'skew': return [{ p: e(1, 0) }, { p: e(1, th) }, { p: e(1, th + 70) }];
    case 'big': return [{ p: e(1.45, 0) }, { p: e(1.45, th) }, { p: e(1.45, -th) }];
    case 'small': return [{ p: e(1, 0) }, { p: e(0.5, th) }, { p: e(0.5, -th) }];
    case 'mirror': return [{ p: e(1, 180) }, { p: e(1, th) }, { p: e(1, -th) }];
    case 'real': return [{ p: e(1, 0) }, { p: e(1.45, 0) }, { p: e(0.6, 0) }];
  }
};
const EIGV = [-2.5, -2.4, 2.5, 2.4] as const;
const eigCard = (kind: EigKind, th: number) => scene2(EIGV,
  seg([-2.3, 0], [2.3, 0], 'fixed', 1.2), seg([0, -2.3], [0, 2.3], 'fixed', 1.2), circ([0, 0], KE, 'fixed', true, false, 1.5),
  ...eigPts(kind, th).flatMap(({ p, mult }) => [pt(p, 'given', 8), ...(mult ? [txt(add(p, [p[0] > 0 ? 0.1 : -0.1, 0.45]), `×${mult}`, 'given', 14)] : [])]));
interface EigI { cards: EigKind[]; th: number }
const whereEigen = defineProbe<EigI, number[]>({
  id: 'rigid.rotation-eigen/where-eigen-live', concept: 'rigid.rotation-eigen', pattern: 'pick-picture', prompt: 'Pick every set R’s eigenvalues could be.', difficulty: 3,
  generate: (r) => {
    const th = r.pick([50, 60, 75, 100, 120, 135]);
    const good = r.shuffle(['half', 'ident'] as EigKind[]).slice(0, r.int(0, 2));
    const bad = r.shuffle(['skew', 'big', 'small', 'mirror', 'real'] as EigKind[]).slice(0, 5 - good.length);
    return { th, cards: r.shuffle(['pair', ...good, ...bad] as EigKind[]) };
  },
  scene: () => {
    const v: V2 = [2.0, 0.7], w = P(Math.atan2(v[1], v[0]) + 1.1, norm(v));
    return scene2([-3.6, -2.2, 3.6, 2.6], { k: 'grid', step: 1, role: 'fixed' },
      arr([0, 0], v, 'given', 2.5, 'v'), arr([0, 0], w, 'accent', 2.5, 'Rv'), arcEl([0, 0], 0.8, Math.atan2(v[1], v[0]), Math.atan2(w[1], w[0]), 'accent'),
      txt([-2.2, 2.2], 'R: a rotation', 'given', 16));
  },
  widget: ({ cards, th }) => ({ k: 'pick', options: cards.map((c) => eigCard(c, th)) }),
  truth: ({ cards }) => cards.map((c, i) => (EIG_OK[c] ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([-1.6, -1.6], '1, e^(±iθ)', 18)],
  hints: ({ cards }) => {
    const v: V2 = [2.0, 0.7], w = P(Math.atan2(v[1], v[0]) + 1.1, norm(v));
    return [
      [ring(v, 0.35), ring(w, 0.35), note([-2.2, 1.5], 'same length', 15)],
      [note([-2.2, 0.9], 'real R: pairs mirror', 15)],
      [note([-2.2, 0.3], 'product = det = 1', 15)],
      [note([-2.2, -0.3], ((k) => `${k} ${k === 1 ? "set fits" : "sets fit"}`)(cards.filter((c) => EIG_OK[c]).length), 15)],
    ];
  },
  misconceptions: [
    { test: (p, { cards }) => p.some((i) => ['big', 'small', 'real'].includes(cards[i]!)), hint: () => [note([1.6, 1.6], 'R keeps lengths: |λ| = 1', 14)] },
    { test: (p, { cards }) => p.some((i) => cards[i] === 'skew'), hint: () => [note([1.6, 1.6], 'complex ones come mirrored', 14)] },
    { test: (p, { cards }) => p.some((i) => cards[i] === 'mirror'), hint: () => [note([1.6, 1.6], 'product must be +1', 14)] },
    { test: (p, { cards }) => cards.some((c, i) => (c === 'half' || c === 'ident') && !p.includes(i)), hint: () => [note([1.6, 1.6], 'θ = π or 0 counts', 14)] },
  ],
});

export const probes = [boxDiag, twoPoints, equalFar, railSpot, circCenter, ballInCube, scaleUp, areaAfter, neverExp, chairWheel, reactionWheel, columnsBox, whereEigen];
