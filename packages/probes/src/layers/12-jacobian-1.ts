// Chapter 3, the manipulator Jacobian. Every probe is an arm: which way the tip moves for given
// joint rates, which frame a column lives in, which torques balance a push, and where the arm
// loses a direction (singular poses). Planar arms: angles in degrees, counter-clockwise, home
// along +x; velocity arrows are drawn at half scale (arrow length = ½ × speed) unless noted.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, DEG,
  type El2, type El3, type V2, type V3, type Pose2, type Scene2, type Role, type ProbeDef, type Rng,
} from '../kit.ts';
import {
  revoluteTwist, prismaticTwist, spatialJacobian, screwOf, rank, homog, identity, rotX, rotY, rotZ, mulV, mul, cross, norm,
  eulerZYZ, eulerZYZFromR, transpose, normalize, type Mat, type Twist,
} from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
const D = DEG;
const u = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const dst = (a: V2, b: V2) => Math.hypot(a[0] - b[0], a[1] - b[1]);
const perpP = (a: V2): V2 => [-a[1], a[0]];
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const cr2 = (a: V2, b: V2) => a[0] * b[1] - a[1] * b[0];
const dotP = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const rotP = (p: V2, deg: number, c: V2 = [0, 0]): V2 => {
  const t = deg * D, x = p[0] - c[0], y = p[1] - c[1];
  return [c[0] + x * Math.cos(t) - y * Math.sin(t), c[1] + x * Math.sin(t) + y * Math.cos(t)];
};
const angOf = (v: V2) => Math.atan2(v[1], v[0]) / D;
const wrapD = (d: number) => { const x = ((((d + 180) % 360) + 360) % 360) - 180; return x === -180 ? 180 : x; };
const adiff = (a: number, b: number) => Math.abs(wrapD(a - b));
/** Angle between two lines (direction mod 180°), in degrees. */
const lineDiff = (a: number, b: number) => { const d = Math.abs(wrapD(a - b)); return Math.min(d, 180 - d); };
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const inView = (p: V2, v: readonly number[], m = 0.3) => p[0] >= v[0]! + m && p[0] <= v[2]! - m && p[1] >= v[1]! + m && p[1] <= v[3]! - m;
const sgn = (x: number) => (x > 0 ? `+${n(x)}` : n(x));
const dg = (d: number) => `${n(d)}°`;
const VS = 0.5; // arrow length per unit speed

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'given', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', dash = false): El2 => ({ k: 'circle', c, r, role, ...(dash ? { dash } : {}) });
const arcE = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2 => ({ k: 'arc', c, r, a0: a0 * D, a1: a1 * D, role, ...(label ? { label } : {}) });
/** A curved arrow from angle a0 to a1 (degrees) on a circle about c (head at a1). */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(14, Math.abs(a1 - a0) * 0.3);
  return [arcE(c, r, Math.min(a0, back), Math.max(a0, back), role), arr(addP(c, mulP(u(back), r)), addP(c, mulP(u(a1), r)), role, label)];
};
/** A joint-rate curl at c: counter-clockwise for w > 0, size grows with |w|. */
const rateCurl = (c: V2, w: number, role: Role = 'accent', label?: string, r = 0.5): El2[] => {
  if (Math.abs(w) < 1e-9) return label ? [txt(addP(c, [0.1, r + 0.35]), label, role, 14)] : [];
  const span = 50 + 40 * Math.min(Math.abs(w), 3), a0 = 100 - span / 2, a1 = 100 + span / 2;
  return [...curl(c, r, w > 0 ? a0 : a1, w > 0 ? a1 : a0, role), ...(label ? [txt(addP(c, [0.1, r + 0.4]), label, role, 14)] : [])];
};
const arm = (pts: readonly V2[], role: Role = 'given', extra: { opacity?: number; dash?: boolean; width?: number } = {}): El2 => ({ k: 'arm', pts, role, ...extra });
const grid = (step = 1, labels?: number): El2 => ({ k: 'grid', step, role: 'fixed', ...(labels ? { labels } : {}) });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, width = 2): El2 =>
  ({ k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, fill, role, width });
const poly = (pts: readonly V2[], role: Role = 'accent', fill = true, width = 2): El2 => ({ k: 'polyline', pts, closed: true, fill, role, width });
const fr = (p: Pose2, role: Role = 'given', label?: string, len = 0.8, dash = false): El2 => ({ k: 'frame', pose: p, role, len, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const pose = (p: V2, headDeg: number): Pose2 => ({ t: headDeg * D, x: p[0], y: p[1] });
const card = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
/** ⊙: an axis pointing out of the page. */
const dotAx = (at: V2, role: Role = 'accent', size = 24): El2 => txt(at, '⊙', role, size);
/** A matrix column (or block) with its top-left corner at `at`. */
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 22): El2 => ({ k: 'matrix', at, rows, role, cell });
const colM = (v: readonly number[]) => v.map((x) => [cl(x)]);
/** A ground triangle under a base point. */
const ground = (p: V2, role: Role = 'fixed'): El2 => poly([[p[0] - 0.32, p[1] - 0.3], [p[0] + 0.32, p[1] - 0.3], [p[0], p[1]]], role, true, 1.5);
/** A double-headed arrow (a slide or a free direction). */
const dbl = (a: V2, b: V2, role: Role = 'accent', label?: string): El2[] => { const m = mulP(addP(a, b), 0.5); return [arr(m, b, role, label), arr(m, a, role)]; };
/** A force drawn along its full line of action (dashed) with the arrow at `at`. */
const forceLine = (at: V2, dir: V2, len: number, role: Role = 'accent', label?: string, reach = 6): El2[] => {
  const d = unitP(dir);
  return [seg(addP(at, mulP(d, -reach)), addP(at, mulP(d, reach)), role === 'accent' ? 'fixed' : role, 1, true), arr(at, addP(at, mulP(d, len)), role, label, 3)];
};

/** Planar serial chain: q are relative joint angles (deg). */
function fk(L: readonly number[], q: readonly number[], base: V2 = [0, 0]) {
  const pts: V2[] = [base]; let a = 0, p = base;
  L.forEach((l, i) => { a += q[i]!; p = addP(p, mulP(u(a), l)); pts.push(clP(p)); });
  return { pts, tip: pts[pts.length - 1]!, head: a };
}
/** Tip-velocity columns of a planar chain (one per joint): joint-to-tip arrow turned 90°. */
const cols = (pts: readonly V2[], tip: V2 = pts[pts.length - 1]!) => pts.slice(0, -1).map((p) => perpP(subP(tip, p)));
const combo = (cs: readonly V2[], w: readonly number[]): V2 => cs.reduce<V2>((s, c, i) => addP(s, mulP(c, w[i]!)), [0, 0]);
/** A two-link arm with readable bends. */
function arm2(r: Rng, Ls: number[][] = [[2, 1.5], [1.8, 1.5], [2, 1.2], [1.6, 1.4]], q1s = [-30, -15, 0, 15, 30, 45, 60]) {
  const L = r.pick(Ls), q = [r.pick(q1s), r.sign() * r.pick([60, 75, 90, 105, 120])];
  return { L, q };
}

// ── 3D helpers ──
const ad3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (v: readonly number[], s: number): V3 => [v[0]! * s, v[1]! * s, v[2]! * s];
const cl3 = (v: readonly number[]): V3 => [cl(v[0]!), cl(v[1]!), cl(v[2]!)];
const d3 = (a: readonly number[], b: readonly number[]) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!);
const t3 = (at: V3, text: string, role: El3['role'] = 'given'): El3 => ({ k: 'text3', at, text, role });
type View3 = { distance: number; target: V3; yaw: number; pitch: number };
const cam = (distance: number, target: V3, yaw = -0.9, pitch = 0.45): View3 => ({ distance, target, yaw, pitch });
/** A world point that lands at screen position (sx, sy) ∈ [−1, 1]² for this camera: keeps 3D labels inside the view. */
function hud(v: View3, sx: number, sy: number): V3 {
  const f = [-Math.cos(v.pitch) * Math.cos(v.yaw), -Math.cos(v.pitch) * Math.sin(v.yaw), -Math.sin(v.pitch)];
  const rr = cross(f, [0, 0, 1]), rn = norm(rr), rgt = [rr[0] / rn, rr[1] / rn, rr[2] / rn], up = cross(rgt, f);
  const h = Math.tan(20 * D) * v.distance;
  return [0, 1, 2].map((i) => v.target[i]! + rgt[i]! * sx * h * 2.0 + up[i]! * sy * h * 0.9) as unknown as V3;
}
const hudT = (v: View3, sx: number, sy: number, text: string, role: El3['role'] = 'given'): El3 => ({ k: 'text3', at: hud(v, sx, sy), text, role });
const axis3 = (point: V3, dir: V3, role: El3['role'] = 'accent', length = 3, label?: string): El3 => ({ k: 'axis3', point, dir, role, length, ...(label ? { label } : {}) });
/** Points of a circle in 3D about unit axis w through c, radius vector v ⟂ w. */
function circle3(c: V3, w: V3, v: V3, a0 = 0, a1 = 360, k = 24): V3[] {
  return Array.from({ length: k + 1 }, (_, i) => { const a = (a0 + ((a1 - a0) * i) / k) * D, R = rodrigues(w, a); return ad3(c, mulV(R, v)); });
}
function rodrigues(w: readonly number[], a: number): number[][] {
  const [x, y, z] = [w[0]!, w[1]!, w[2]!], c = Math.cos(a), s = Math.sin(a), C = 1 - c;
  return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s], [y * x * C + z * s, c + y * y * C, y * z * C - x * s], [z * x * C - y * s, z * y * C + x * s, c + z * z * C]];
}
/** Oblique drawing of a 3D point on a 2D card: y to the right, z up, x toward the viewer (down-left). */
const ob = (p: readonly number[]): V2 => [cl(p[1]! - 0.42 * p[0]!), cl(p[2]! - 0.3 * p[0]!)];
/** Oblique-drawn line through p along d (length 2·h). */
const obLine = (p: readonly number[], d: readonly number[], h: number, role: Role = 'accent', width = 2, dash = false): El2 => seg(ob(ad3(p, sc3(d, -h))), ob(ad3(p, sc3(d, h))), role, width, dash);

type V4 = [number, number, number, number];
/** The bounding box of pts, padded and grown to a minimum size. */
function fitV(pts: readonly V2[], pad = 0.9, minW = 5, minH = 5): V4 {
  let x0 = Math.min(...pts.map((p) => p[0])) - pad, x1 = Math.max(...pts.map((p) => p[0])) + pad;
  let y0 = Math.min(...pts.map((p) => p[1])) - pad, y1 = Math.max(...pts.map((p) => p[1])) + pad;
  if (x1 - x0 < minW) { const c = (x0 + x1) / 2; x0 = c - minW / 2; x1 = c + minW / 2; }
  if (y1 - y0 < minH) { const c = (y0 + y1) / 2; y0 = c - minH / 2; y1 = c + minH / 2; }
  return [cl(x0), cl(y0), cl(x1), cl(y1)];
}
/** A fitted view with a legend column of width `lw` on its left; at(k) is the centre of legend row k. */
function legV(pts: readonly V2[], pad = 0.9, minW = 5, minH = 5.5, lw = 4) {
  const f = fitV(pts, pad, minW, minH), v: V4 = [cl(f[0] - lw), f[1], f[2], f[3]];
  return { v, at: (k: number): V2 => [cl(v[0] + lw / 2), cl(v[3] - 0.55 - 0.62 * k)] };
}
const around = (p: V2, r: number): V2[] => [addP(p, [r, 0]), addP(p, [-r, 0]), addP(p, [0, r]), addP(p, [0, -r])];

/** Cards that say whether each of two things stays the same or changes. */
const SAME_CHANGE: [boolean, boolean][] = [[false, true], [true, false], [true, true], [false, false]];
function sameChangeCard(a: string, b: string, ca: boolean, cb: boolean): Scene2 {
  const row = (y: number, name: string, ch: boolean): El2[] => [txt([-1.1, y], name, 'given', 26), txt([0.1, y], ch ? '≠' : '=', ch ? 'accent' : 'fixed', 26), txt([1.2, y], ch ? 'changes' : 'same', ch ? 'accent' : 'given', 18)];
  return card([-2.2, -1.6, 2.4, 1.6], ...row(0.65, a, ca), ...row(-0.65, b, cb));
}

// ═════════════ 1. tool velocity is linear in θ̇ ═════════════
const V1: [number, number, number, number] = [-4.5, -3.5, 5, 4.5];
const eevSumV = ({ L, q, w }: { L: number[]; q: number[]; w: number[] }) => {
  const { pts, tip } = fk(L, q), c = cols(pts);
  return legV([...pts, ...c.map((ci) => addP(tip, mulP(ci, VS))), addP(tip, mulP(combo(c, w), VS)), ...around(tip, 1.8)]);
};
const eevSum = defineProbe<{ L: number[]; q: number[]; w: number[] }, V2>({
  id: 'jacobian.end-effector-velocity/sum-columns', concept: 'jacobian.end-effector-velocity', pattern: 'place-vector', prompt: 'Draw the tip velocity for these rates.', difficulty: 2,
  generate: (r) => {
    for (let k = 0; ; k++) {
      const a = arm2(r), w = [r.pick([1, 2, -1]), r.pick([1, -1, 2, -2])];
      const { pts, tip } = fk(a.L, a.q), c = cols(pts), v = combo(c, w), end = addP(tip, mulP(v, VS));
      const ends = c.map((ci) => addP(tip, mulP(ci, VS)));
      if (k > 60 || (lenP(v) > 0.8 && inView(end, V1, 0.5) && ends.every((e) => inView(e, V1, 0.5)) && Math.abs(w[0]! - 1) + Math.abs(w[1]! - 1) > 0)) return { ...a, w };
    }
  },
  scene: (i) => {
    const { L, q, w } = i, { pts, tip } = fk(L, q), c = cols(pts), { v, at } = eevSumV(i);
    return scene2(v, grid(1), arm(pts),
      ...c.map((ci, k) => arr(tip, addP(tip, mulP(ci, VS)), 'given', `joint ${k + 1}`, 2)),
      ...rateCurl(pts[0]!, w[0]!), ...rateCurl(pts[1]!, w[1]!),
      txt(at(0), `θ̇₁ = ${n(w[0]!)}`, 'accent', 20), txt(at(1), `θ̇₂ = ${n(w[1]!)}`, 'accent', 20), txt(at(2), 'black: rate 1', 'given', 14));
  },
  widget: ({ L, q }) => { const { tip } = fk(L, q); return { k: 'vector', from: tip, start: addP(tip, [0.5, -0.8]), snap: 0.1 }; },
  truth: ({ L, q, w }) => { const { pts, tip } = fk(L, q); return clP(addP(tip, mulP(combo(cols(pts), w), VS))); },
  tolerance: 0.3,
  reveal: ({ L, q, w }) => {
    const { pts, tip } = fk(L, q), c = cols(pts), a = addP(tip, mulP(c[0]!, VS * w[0]!)), e = addP(a, mulP(c[1]!, VS * w[1]!));
    return [arr(tip, a, 'truth', undefined, 1.5), arr(a, e, 'truth', undefined, 1.5), truthArrow(tip, e, 'v')];
  },
  hints: (i) => {
    const { L, q, w } = i, { pts, tip } = fk(L, q), c = cols(pts), { at } = eevSumV(i);
    return [
      [ring(addP(tip, mulP(c[0]!, VS)), 0.35), ring(addP(tip, mulP(c[1]!, VS)), 0.35)],
      [note(at(3.2), 'scale, then add', 15)],
      [arr(tip, addP(tip, mulP(c[0]!, VS * w[0]!)), 'hint', `${n(w[0]!)} × joint 1`)],
      [arr(tip, addP(tip, mulP(c[1]!, VS * w[1]!)), 'hint', `${n(w[1]!)} × joint 2`)],
    ];
  },
  misconceptions: [
    { test: (p, { L, q, w }) => { const { pts, tip } = fk(L, q); return dst(p, addP(tip, mulP(combo(cols(pts), [w[0]!, -w[1]!]), VS))) < 0.3; }, hint: (i) => [note(eevSumV(i).at(4.2), 'check θ̇₂ sign', 15)] },
    { test: (p, { L, q }) => { const { pts, tip } = fk(L, q); return dst(p, addP(tip, mulP(combo(cols(pts), [1, 1]), VS))) < 0.3; }, hint: (i) => [note(eevSumV(i).at(4.2), 'use the rates', 15)] },
  ],
});

const eevDoubleV = ({ L, q, dir, S, k }: { L: number[]; q: number[]; dir: V2; S: number; k: number }) => {
  const { pts, tip } = fk(L, q);
  return legV([...pts, addP(tip, mulP(dir, S * VS * 2 * Math.max(1, k))), addP(tip, mulP(dir, -S * VS * 2)), ...around(tip, 1.2)], 0.9, 5.5, 4.2);
};
const eevDouble = defineProbe<{ L: number[]; q: number[]; dir: V2; S: number; k: number }, number>({
  id: 'jacobian.end-effector-velocity/scale-rates', concept: 'jacobian.end-effector-velocity', pattern: 'set-value', prompt: 'All joint rates scale. New tip speed?', difficulty: 1,
  generate: (r) => {
    const a = arm2(r), { pts } = fk(a.L, a.q), w = [r.pick([1, -1, 0.5]), r.pick([1, -1, 1.5])];
    const v = combo(cols(pts), w);
    return { ...a, dir: clP(unitP(v)), S: r.pick([1, 1.5, 2, 2.5]), k: r.pick([2, 3, 0.5, -1, -2]) };
  },
  scene: (i) => {
    const { L, q, dir, S, k } = i, { pts, tip } = fk(L, q), { v, at } = eevDoubleV(i);
    return scene2(v, grid(1), arm(pts), arr(tip, addP(tip, mulP(dir, S * VS * 2)), 'accent', `speed ${n(S)}`, 3),
      txt(at(0.2), `θ̇ → ${k === 0.5 ? '½' : n(k)} × θ̇`, 'accent', 24), txt(at(1.1), 'every joint', 'given', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ S, k }) => cl(Math.abs(k) * S),
  tolerance: 0.1,
  reveal: (i) => {
    const { L, q, dir, S, k } = i, { tip } = fk(L, q);
    return [truthArrow(tip, addP(tip, mulP(dir, S * VS * 2 * k)), `speed ${n(Math.abs(k) * S)}`), truthText(eevDoubleV(i).at(4.5), `${n(Math.abs(k))} × ${n(S)} = ${n(Math.abs(k) * S)}`, 18)];
  },
  hints: (i) => {
    const { L, q, dir, S, k } = i, { tip } = fk(L, q), e = addP(tip, mulP(dir, S * VS * 2)), { at } = eevDoubleV(i);
    return [
      [box(at(0.2), 3.2, 0.8)],
      [note(at(2), k < 0 ? 'reverse, same size' : 'same direction', 15)],
      [note(at(2.7), k === 0.5 ? 'slower than before' : 'speed × |factor|', 15)],
      [k >= 2 ? arr(e, addP(e, mulP(dir, S * VS * 2)), 'hint', 'again') : k === 0.5 ? mark(addP(tip, mulP(dir, S * VS)), 'half way') : arr(tip, addP(tip, mulP(dir, -S * VS * 2)), 'hint', 'flipped')],
    ];
  },
  misconceptions: [
    { test: (v, { S, k }) => Math.abs(k) !== 1 && Math.abs(v - S) < 0.06, hint: (i) => [note(eevDoubleV(i).at(3.4), 'speed changes too', 15)] },
    { test: (v, { S, k }) => k === 0.5 && Math.abs(v - 2 * S) < 0.06, hint: (i) => [note(eevDoubleV(i).at(3.4), '½ means slower', 15)] },
    { test: (v, { S, k }) => k > 1 && Math.abs(v - (S + k)) < 0.06, hint: (i) => [note(eevDoubleV(i).at(3.4), 'multiply, not add', 15)] },
  ],
});

const eevPickV = ({ L, q, opts }: { L: number[]; q: number[]; opts: V2[] }) => {
  const { pts, tip } = fk(L, q);
  return legV([...pts, ...opts.map((o) => addP(tip, mulP(o, VS)))], 0.9, 5, 4.5);
};
const eevPick = defineProbe<{ L: number[]; q: number[]; w: number[]; opts: V2[]; answer: number }, number>({
  id: 'jacobian.end-effector-velocity/pick-arrow', concept: 'jacobian.end-effector-velocity', pattern: 'pick-picture', prompt: 'Pick the tip velocity for these rates.', difficulty: 2,
  generate: (r) => {
    for (let t = 0; ; t++) {
      const a = arm2(r), w = r.pick([[1, -1], [-1, 1], [1, 1]]);
      const { pts, tip } = fk(a.L, a.q), c = cols(pts);
      const right = combo(c, w), wrong = [combo(c, [w[0]!, -w[1]!]), mulP(right, -1), mulP(c[0]!, w[0]!)];
      const all = [right, ...wrong];
      const ok = all.every((x, i) => lenP(x) > 0.7 && inView(addP(tip, mulP(x, VS)), V1, 0.4) && all.every((y, j) => j <= i || dst(x, y) > 1.0));
      if (ok || t > 80) { const s = shuffled(r, right, wrong); return { ...a, w, opts: s.options.map(clP), answer: s.answer }; }
    }
  },
  scene: (i) => {
    const { L, q, w } = i, { pts } = fk(L, q), { v, at } = eevPickV(i);
    return scene2(v, grid(1), arm(pts), ...rateCurl(pts[0]!, w[0]!), ...rateCurl(pts[1]!, w[1]!),
      txt(at(0.2), `θ̇₁ = ${n(w[0]!)}`, 'accent', 22), txt(at(1.1), `θ̇₂ = ${n(w[1]!)}`, 'accent', 22));
  },
  widget: (i) => { const { L, q, opts } = i, { pts, tip } = fk(L, q), f = fitV([...pts, ...opts.map((o) => addP(tip, mulP(o, VS)))], 0.6, 4, 3.5); return { k: 'choice', options: opts.map((v) => card(f, arm(pts, 'fixed', { opacity: 0.7 }), arr(tip, addP(tip, mulP(v, VS)), 'accent', undefined, 3))) }; },
  truth: ({ answer }) => answer,
  reveal: ({ L, q, w }) => {
    const { pts, tip } = fk(L, q), c = cols(pts), a = addP(tip, mulP(c[0]!, VS * w[0]!));
    return [arr(tip, a, 'truth', 'joint 1', 1.5), arr(a, addP(a, mulP(c[1]!, VS * w[1]!)), 'truth', 'joint 2', 1.5), truthArrow(tip, addP(tip, mulP(combo(c, w), VS)), 'v')];
  },
  hints: (i) => {
    const { L, q, w } = i, { pts, tip } = fk(L, q), c = cols(pts), { at } = eevPickV(i);
    return [
      [ring(tip, 0.4)],
      [seg(pts[0]!, tip, 'hint', 1.5, true), seg(pts[1]!, tip, 'hint', 1.5, true), note(at(2.2), 'each ⊥ its line', 15)],
      [arr(tip, addP(tip, mulP(c[0]!, VS * w[0]!)), 'hint', 'joint 1')],
      [arr(tip, addP(tip, mulP(c[1]!, VS * w[1]!)), 'hint', 'joint 2')],
    ];
  },
  misconceptions: [{ test: (p, { opts, L, q, w }) => dst(opts[p]!, combo(cols(fk(L, q).pts), [w[0]!, -w[1]!])) < 1e-6, hint: (i) => [note(eevPickV(i).at(3), 'θ̇₂ sign flipped?', 15)] }],
});
P.push(eevSum, eevDouble, eevPick);

// ═════════════ 2. spatial Jacobian ═════════════
const SJ_L = [2, 1.5, 1];
const sjMoved = defineProbe<{ t1: number; t2: number }, V2>({
  id: 'jacobian.spatial-jacobian/moved-axis', concept: 'jacobian.spatial-jacobian', pattern: 'place-point', prompt: 'Where is column 3’s axis now?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const t1 = r.pick([30, 45, 60, 90, -30]), t2 = r.pick([45, 90, -45, -90, 135]);
      const j3 = fk(SJ_L, [t1, t2, 0]).pts[2]!;
      if (inView(j3, [-4, -3.5, 5, 4.5], 0.4)) return { t1, t2 };
    }
  },
  scene: ({ t1, t2 }) => {
    const home = fk(SJ_L, [0, 0, 0]).pts;
    return scene2([-4, -3.5, 5, 4.5], grid(1), arm(home, 'fixed', { opacity: 0.55 }),
      ...home.slice(0, 3).map((p, i) => txt(addP(p, [0, -0.55]), `ξ${'₁₂₃'[i]}`, 'given', 16)),
      dotAx(home[2]!, 'accent', 22),
      ...curl(home[0]!, 0.7, 10, 10 + Math.abs(t1) * 0.9 * Math.sign(t1) || 10, 'accent', `θ₁ = ${dg(t1)}`),
      ...curl(home[1]!, 0.55, 10 * Math.sign(t2), (10 + Math.abs(t2) * 0.9) * Math.sign(t2), 'accent', `θ₂ = ${dg(t2)}`),
      txt([-2, 4.0], 'home pose', 'fixed', 16));
  },
  widget: () => ({ k: 'point', start: [3.5, 0], snap: 0.1 }),
  truth: ({ t1, t2 }) => fk(SJ_L, [t1, t2, 0]).pts[2]!,
  tolerance: 0.3,
  reveal: ({ t1, t2 }) => { const pts = fk(SJ_L, [t1, t2, 0]).pts; return [arm(pts, 'truth', { opacity: 0.6 }), truthPoint(pts[2]!, 'ξ₃′')]; },
  hints: ({ t1, t2 }) => {
    const home = fk(SJ_L, [0, 0, 0]).pts, mid = fk(SJ_L, [0, t2, 0]).pts;
    return [
      [ring(home[2]!, 0.45)],
      [note([-2, 3.4], 'joints 1, 2 carry it', 15)],
      [arm(mid, 'hint', { opacity: 0.5 }), mark(mid[2]!, `θ₂ only`)],
      [circ([0, 0], lenP(mid[2]!), 'hint', true), ...curl([0, 0], 1.1, angOf(mid[2]!), angOf(mid[2]!) + t1 * 0.9, 'hint', 'then θ₁')],
    ];
  },
  misconceptions: [
    { test: (p, { t1 }) => dst(p, rotP([3.5, 0], t1)) < 0.3, hint: () => [note([-2, 2.8], 'θ₂ moves it too', 15)] },
    { test: (p, { t2 }) => dst(p, fk(SJ_L, [0, t2, 0]).pts[2]!) < 0.3, hint: () => [note([-2, 2.8], 'θ₁ carries all', 15)] },
  ],
});

const sjHinge = defineProbe<{ a: number; b: number; opts: number[][]; answer: number }, number>({
  id: 'jacobian.spatial-jacobian/hinge-column', concept: 'jacobian.spatial-jacobian', pattern: 'pick-picture', prompt: 'Pick this vertical hinge’s column.', difficulty: 2,
  generate: (r) => {
    let a = 0, b = 0;
    do { a = r.int(-2, 2); b = r.int(-2, 2); } while (a === 0 || b === 0 || Math.abs(a) === Math.abs(b) && r() < 0.5);
    const right = [b, -a, 0, 0, 0, 1], wrong = [[-b, a, 0, 0, 0, 1], [a, b, 0, 0, 0, 1], [0, 0, 1, b, -a, 0]];
    const s = shuffled(r, right, wrong);
    return { a, b, opts: s.options, answer: s.answer };
  },
  scene: ({ a, b }) => scene2([-3.4, -3, 6.2, 3], grid(1, 1), dotAx([a, b], 'accent', 30), txt([a + 0.55, b + 0.5], `(${a}, ${b})`, 'accent', 16),
    txt([4.6, 2.2], 'top view', 'fixed', 16), txt([4.6, 1.2], 'ω = ẑ', 'accent', 22), txt([4.6, 0.2], 'ξ = (v, ω)', 'given', 20), txt([4.6, -0.8], 'v = −ω × q', 'given', 18)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((c) => card([-2, -2.1, 2, 2.1], mat([-0.4, 1.95], colM(c), 'given', 20), txt([-1.2, 0], 'ξ =', 'given', 18))) }),
  truth: ({ answer }) => answer,
  reveal: ({ a, b }) => [truthArrow([0, 0], [b * 0.5, -a * 0.5], 'v'), truthText([4.6, -1.9], `(${b}, ${-a}, 0, 0, 0, 1)`, 18)],
  hints: ({ a, b }) => [
    [ring([a, b], 0.5)],
    [note([4.6, -1.8], 'linear part first', 15)],
    [arr([0, 0], [a, b], 'hint', 'q'), note([4.6, -2.5], 'ω × q ⊥ both', 15)],
    [circ([a, b], Math.hypot(a, b), 'hint', true), note([0.3, -0.5], 'origin spins here', 14)],
  ],
  misconceptions: [
    { test: (p, { opts }) => opts[p]![2] === 1, hint: () => [note([4.6, -2.5], 'v comes first', 15)] },
    { test: (p, { opts, a, b }) => opts[p]![0] === -b && opts[p]![1] === a, hint: () => [note([4.6, -2.5], 'minus ω × q', 15)] },
  ],
});

const SJ3_L = [2, 1.8, 1.2];
const sjAxis = defineProbe<{ q: number[]; i: number; j: number; wi: number; wj: number }, V2>({
  id: 'jacobian.spatial-jacobian/twist-axis', concept: 'jacobian.spatial-jacobian', pattern: 'place-point', prompt: 'Where is the tool’s twist axis?', difficulty: 3,
  generate: (r) => {
    const q = [r.pick([0, 15, 30, 45]), r.pick([60, 75, 90, -60]), r.pick([60, 90, -45])];
    const [i, j] = r.pick([[0, 1], [0, 2], [1, 2]] as const), [wi, wj] = r.pick([[1, 2], [2, 1], [1, 1], [1, 3], [3, 1]] as const);
    return { q, i, j, wi, wj };
  },
  scene: ({ q, i, j, wi, wj }) => {
    const { pts } = fk(SJ3_L, q), w = [0, 0, 0]; w[i] = wi; w[j] = wj;
    return scene2([-3.5, -2.5, 5, 5], grid(1), arm(pts), ...pts.slice(0, 3).flatMap((p, k) => rateCurl(p, w[k]!, 'accent', `θ̇${'₁₂₃'[k]} = ${w[k]}`, 0.45)),
      txt([-1.6, 4.5], 'V = J θ̇', 'given', 22));
  },
  widget: ({ q }) => ({ k: 'point', start: fk(SJ3_L, q).tip, snap: 0.1 }),
  truth: ({ q, i, j, wi, wj }) => {
    const { pts } = fk(SJ3_L, q), w = [0, 0, 0]; w[i] = wi; w[j] = wj;
    const tw = [0, 1, 2].map((k) => revoluteTwist([0, 0, 1], [...fk(SJ3_L, [0, 0, 0]).pts[k]!, 0]));
    const J = spatialJacobian(tw, q.map((x) => x * D)), V = J.map((row) => row.reduce((s, x, k) => s + x * w[k]!, 0));
    const c = screwOf(V as unknown as Twist).q;
    void pts;
    return clP([c[0], c[1]]);
  },
  tolerance: 0.25,
  reveal: ({ q, i, j, wi, wj }) => {
    const { pts } = fk(SJ3_L, q), c = mulP(addP(mulP(pts[i]!, wi), mulP(pts[j]!, wj)), 1 / (wi + wj));
    return [seg(pts[i]!, pts[j]!, 'truth', 1.5, true), dotAx(c, 'truth', 28), truthText(addP(c, [0.3, -0.6]), `ω = ${wi + wj}`, 16)];
  },
  hints: ({ q, i, j, wi, wj }) => {
    const { pts } = fk(SJ3_L, q), a = pts[i]!, b = pts[j]!;
    return [
      [ring(a, 0.45), ring(b, 0.45)],
      [note([-1.6, 3.8], 'nearer the faster', 15)],
      [seg(a, b, 'hint', 3)],
      Array.from({ length: wi + wj - 1 }, (_, k) => mark(addP(a, mulP(subP(b, a), (k + 1) / (wi + wj))))),
    ];
  },
  misconceptions: [
    { test: (p, { q, i, j, wi, wj }) => { const { pts } = fk(SJ3_L, q); return wi !== wj && dst(p, mulP(addP(mulP(pts[i]!, wj), mulP(pts[j]!, wi)), 1 / (wi + wj))) < 0.25; }, hint: () => [note([-1.6, 3.2], 'pulled to faster', 15)] },
    { test: (p, { q }) => dst(p, fk(SJ3_L, q).tip) < 0.3, hint: () => [note([-1.6, 3.2], 'axis, not tool', 15)] },
  ],
});
P.push(sjMoved, sjHinge, sjAxis);

// ═════════════ 3. column i ignores later joints ═════════════
const CS_L = [1.6, 1.4, 1.2, 0.8];
const CSV: [number, number, number, number] = [-4.5, -3.5, 5, 5];
function arm4(r: Rng) {
  for (;;) {
    const q = [r.pick([15, 30, 45]), r.sign() * r.pick([30, 45, 60]), r.sign() * r.pick([30, 45, 60]), r.sign() * r.pick([30, 45])];
    const { pts } = fk(CS_L, q);
    if (pts.every((p) => inView(p, CSV, 0.8))) return q;
  }
}
const csChanged = defineProbe<{ q: number[]; k: number }, number[]>({
  id: 'jacobian.column-structure/changed-columns', concept: 'jacobian.column-structure', pattern: 'pick-picture', prompt: 'Joint turns: pick every column that changes.', difficulty: 2,
  generate: (r) => ({ q: arm4(r), k: r.int(1, 3) }),
  scene: ({ q, k }) => {
    const { pts } = fk(CS_L, q);
    return scene2(CSV, grid(1), arm(pts), ...pts.slice(0, 4).map((p, i) => txt(addP(p, [0.05, -0.55]), `${i + 1}`, 'given', 15)),
      ...curl(pts[k - 1]!, 0.6, 20, 160, 'accent', `joint ${k} turns`), txt([-2.5, 4.4], 'col i = axis i', 'given', 16));
  },
  widget: ({ q }) => {
    const { pts } = fk(CS_L, q);
    return { k: 'pick', options: [0, 1, 2, 3].map((i) => card(CSV, arm(pts, 'fixed', { opacity: 0.45 }), circ(pts[i]!, 0.45, 'accent'), dotAx(pts[i]!, 'accent', 22), txt([-2.5, 4.1], `col ${i + 1}`, 'accent', 30))) };
  },
  truth: ({ k }) => [0, 1, 2, 3].filter((i) => i + 1 > k),
  reveal: ({ q, k }) => { const moved = fk(CS_L, q.map((x, i) => (i === k - 1 ? x + 25 : x))).pts; return [arm(moved, 'truth', { opacity: 0.5 }), ...moved.slice(k, 4).map((p) => dotAx(p, 'truth', 22))]; },
  hints: ({ q, k }) => {
    const { pts } = fk(CS_L, q), moved = fk(CS_L, q.map((x, i) => (i === k - 1 ? x + 25 : x))).pts;
    return [
      [ring(pts[k - 1]!, 0.55)],
      [note([-2.5, 3.7], 'which axes move?', 15)],
      [note([-2.5, 3.1], `joint ${k}’s own: stays`, 15)],
      [arm(moved, 'hint', { opacity: 0.5 })],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p.includes(k - 1), hint: () => [note([-2.5, 2.5], 'own axis stays', 15)] },
    { test: (p, { k }) => p.some((i) => i < k - 1), hint: () => [note([-2.5, 2.5], 'earlier axes stay', 15)] },
  ],
});

/** Unit vector out of the bend at joint 3 (away from both neighbouring joints): a free spot for its label. */
const csOut = (pts: readonly V2[]): V2 => { const a = unitP(subP(pts[1]!, pts[2]!)), b = unitP(subP(pts[3]!, pts[2]!)), m = addP(a, b); return lenP(m) < 0.2 ? perpP(a) : unitP(mulP(m, -1)); };
const csCol3 = defineProbe<{ q: number[]; d: number }, V2>({
  id: 'jacobian.column-structure/col3-after-joint1', concept: 'jacobian.column-structure', pattern: 'place-point', prompt: 'Joint 1 turns. Where is column 3’s axis?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const q = arm4(r), d = r.pick([90, -90, 45, -45]), j3 = fk(CS_L, q).pts[2]!;
      if (inView(rotP(j3, d), CSV, 0.5)) return { q, d };
    }
  },
  scene: ({ q, d }) => {
    const { pts } = fk(CS_L, q);
    return scene2(CSV, grid(1), arm(pts), dotAx(pts[2]!, 'given', 22), txt(addP(pts[2]!, mulP(csOut(pts), 0.7)), 'col 3', 'given', 14),
      ...curl(pts[0]!, 0.7, d > 0 ? 10 : 170, d > 0 ? 10 + d : 170 + d, 'accent', `θ₁ ${sgn(d)}°`),
      ...curl(pts[3]!, 0.45, 20, 140, 'accent'), txt(addP(pts[3]!, [0.15, 0.85]), 'θ₄ +30°', 'accent', 14));
  },
  widget: ({ q }) => ({ k: 'point', start: clP(addP(fk(CS_L, q).pts[2]!, mulP(csOut(fk(CS_L, q).pts), -1.1))), snap: 0.1 }),
  truth: ({ q, d }) => clP(rotP(fk(CS_L, q).pts[2]!, d)),
  tolerance: 0.3,
  reveal: ({ q, d }) => { const pts = fk(CS_L, q).pts.map((p) => rotP(p, d)); return [arm(pts, 'truth', { opacity: 0.5 }), truthPoint(pts[2]!, 'col 3')]; },
  hints: ({ q, d }) => {
    const j3 = fk(CS_L, q).pts[2]!;
    return [
      [ring(j3, 0.5), ring([0, 0], 0.5)],
      [note([-2.5, 4.4], 'θ₄ is later: ignore', 15)],
      [circ([0, 0], lenP(j3), 'hint', true)],
      [...curl([0, 0], lenP(j3), angOf(j3), angOf(j3) + d * 0.5, 'hint', 'half way')],
    ];
  },
  misconceptions: [
    { test: (p, { q }) => dst(p, fk(CS_L, q).pts[2]!) < 0.3, hint: () => [note([-2.5, 3.8], 'joint 1 carries it', 15)] },
    { test: (p, { q, d }) => dst(p, rotP(fk(CS_L, q).pts[2]!, -d)) < 0.3, hint: () => [note([-2.5, 3.8], '+ is counter-clockwise', 15)] },
  ],
});

const csAngles = defineProbe<{ q: number[]; k: number }, number[]>({
  id: 'jacobian.column-structure/angles-in-column', concept: 'jacobian.column-structure', pattern: 'pick-picture', prompt: 'Pick every angle this column depends on.', difficulty: 2,
  generate: (r) => ({ q: arm4(r), k: r.int(2, 4) }),
  scene: ({ q, k }) => {
    const { pts } = fk(CS_L, q);
    return scene2(CSV, grid(1), arm(pts), circ(pts[k - 1]!, 0.45, 'accent'), dotAx(pts[k - 1]!, 'accent', 22), txt([-2.5, 4.3], `column ${k}`, 'accent', 28));
  },
  widget: ({ q }) => {
    const { pts } = fk(CS_L, q);
    return { k: 'pick', options: [0, 1, 2, 3].map((i) => card(CSV, arm(pts, 'fixed', { opacity: 0.45 }), ...curl(pts[i]!, 0.6, 20, 160, 'accent'), txt([-2.5, 4.1], `θ${'₁₂₃₄'[i]}`, 'accent', 34))) };
  },
  truth: ({ k }) => Array.from({ length: k - 1 }, (_, i) => i),
  reveal: ({ q, k }) => { const { pts } = fk(CS_L, q); return [...pts.slice(0, k).map((p, i) => (i < k - 1 ? seg(p, pts[i + 1]!, 'truth', 6) : truthPoint(p, `axis ${k}`)))]; },
  hints: ({ q, k }) => {
    const { pts } = fk(CS_L, q);
    return [
      [ring(pts[k - 1]!, 0.55)],
      [note([-2.5, 3.6], 'what moves it?', 15)],
      [...pts.slice(0, k - 1).map((p, i) => seg(p, pts[i + 1]!, 'hint', 5))],
      [note([-2.5, 3.0], `θ${'₁₂₃₄'[k - 1]} spins it`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p.includes(k - 1), hint: () => [note([-2.5, 2.4], 'own angle: stays', 15)] },
    { test: (p, { k }) => p.some((i) => i > k - 1), hint: () => [note([-2.5, 2.4], 'later joints: no', 15)] },
  ],
});
P.push(csChanged, csCol3, csAngles);

// ═════════════ 4. body Jacobian ═════════════
const PANEL: V2 = [7, 0];
const TWO_V: [number, number, number, number] = [-3.4, -3.6, 10.6, 3.6];
const panelEls = (title: string): El2[] => [rect(PANEL[0] - 3.3, -3.3, PANEL[0] + 3.3, 3.3, 'fixed', false, 2), fr(pose(PANEL, 0), 'given', 'T', 1), txt([PANEL[0], 3.0], title, 'given', 15)];
const BJ_L = [1.5, 1.2];
const bjTool = defineProbe<{ q: number[] }, V2>({
  id: 'jacobian.body-jacobian/joint1-in-tool', concept: 'jacobian.body-jacobian', pattern: 'place-point', prompt: 'Where does joint 1 sit, seen from T?', difficulty: 3,
  generate: (r) => ({ q: [r.pick([-30, 0, 30, 60, 90]), r.sign() * r.pick([45, 60, 90, 120, 135])] }),
  scene: ({ q }) => {
    const { pts, tip, head } = fk(BJ_L, q);
    return scene2(TWO_V, grid(1), rect(-3.3, -3.3, 3.3, 3.3, 'fixed', false, 2), arm(pts), fr(pose(tip, head), 'accent', 'T', 0.9), dotAx([0, 0], 'accent', 24), txt([0.6, -0.6], 'joint 1', 'accent', 14),
      txt([0, 3.0], 'world', 'given', 15), ...panelEls('tool’s view'));
  },
  widget: () => ({ k: 'point', start: PANEL, snap: 0.1 }),
  truth: ({ q }) => { const { tip, head } = fk(BJ_L, q); return clP(addP(PANEL, rotP(mulP(tip, -1), -head))); },
  tolerance: 0.3,
  reveal: ({ q }) => { const { tip, head } = fk(BJ_L, q), c = addP(PANEL, rotP(mulP(tip, -1), -head)); return [arr(PANEL, c, 'truth', undefined, 1.5), dotAx(c, 'truth', 26), truthText(addP(c, [0.4, -0.6]), 'joint 1', 14)]; },
  hints: ({ q }) => {
    const { tip, head } = fk(BJ_L, q), a = wrapD(angOf(mulP(tip, -1)) - head);
    return [
      [ring([0, 0], 0.45), ring(PANEL, 0.45)],
      [arr(tip, [0, 0], 'hint', 'T → joint 1')],
      [circ(PANEL, lenP(tip), 'hint', true), note([PANEL[0], -2.9], `same distance ${n(lenP(tip), 1)}`, 14)],
      [...curl(tip, 0.7, head, head + a, 'hint', `${n(Math.round(a))}° from x_T`)],
    ];
  },
  misconceptions: [{ test: (p, { q }) => dst(p, addP(PANEL, mulP(fk(BJ_L, q).tip, -1))) < 0.3, hint: () => [note([PANEL[0], -2.3], 'turn with T', 15)] }],
});

/** What moves: 0 the base frame S, 1 the tool frame T (re-fixed on the flange), 2 both. SAME_CHANGE index of (Jˢ, Jᵇ) for each. */
const BJ_SC = [1, 0, 2];
type BjB = { L: number[]; q: number[]; off: V2; turn: number; ext: number; tt: number; sc: number; opts: number[]; answer: number };
const bjT2 = ({ L, q, ext, tt }: BjB) => { const { tip, head } = fk(L, q); return { T2: clP(addP(tip, mulP(u(head), ext))), h2: head + tt }; };
const bjBaseV = (i: BjB) => legV([[0, 0], i.off, ...fk(i.L, i.q).pts, bjT2(i).T2, ...around([0, 0], 1.2)], 1.1, 5, 5, 4.2);
const bjBase = defineProbe<BjB, number>({
  id: 'jacobian.body-jacobian/base-moved', concept: 'jacobian.body-jacobian', pattern: 'pick-picture', prompt: 'A frame moves. What changes?', difficulty: 2,
  generate: (r) => {
    const a = arm2(r, [[1.8, 1.4]], [15, 30, 45]), off = r.pick([[-2, 1], [-2, -1.5], [2.5, -2], [-1.5, 2.5]] as V2[]), turn = r.pick([0, 30, -45, 90]);
    const sc = r.pick([0, 1, 2]), order = r.shuffle([0, 1, 2, 3]);
    return { ...a, off, turn, ext: r.pick([1.2, 1.5]), tt: r.pick([0, 90, -90]), sc, opts: order, answer: order.indexOf(BJ_SC[sc]!) };
  },
  scene: (i) => {
    const { L, q, off, turn, sc } = i, { pts, tip, head } = fk(L, q), { T2, h2 } = bjT2(i), { v, at } = bjBaseV(i), sMoves = sc !== 1, tMoves = sc !== 0;
    return scene2(v, grid(1), arm(pts, 'given', { opacity: 0.6 }), fr(pose([0, 0], 0), 'fixed', 'S', 1),
      ...(sMoves ? [fr(pose(off, turn), 'accent', 'S′', 1, true), arr([0, 0], mulP(off, 0.85), 'accent', undefined, 2)] : []),
      ...(tMoves ? [seg(tip, addP(T2, mulP(u(head), 0.25)), 'given', 6), fr(pose(T2, h2), 'accent', 'T′', 0.8, true), arr(addP(tip, mulP(u(head + 90), 0.4)), addP(T2, mulP(u(head + 90), 0.4)), 'accent', undefined, 2)] : []),
      fr(pose(tip, head), 'given', 'T', 0.8), txt(at(0.2), sc === 0 ? 'S moves to S′' : sc === 1 ? 'T moves to T′' : 'both move', 'accent', 17));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => sameChangeCard('Jˢ', 'Jᵇ', SAME_CHANGE[o]![0], SAME_CHANGE[o]![1])) }),
  truth: ({ answer }) => answer,
  reveal: (i) => {
    const { tip, head } = fk(i.L, i.q), at = bjBaseV(i).at;
    return [
      ...(i.sc === 0 ? [fr(pose(tip, head), 'truth', 'T: same', 1)] : i.sc === 1 ? [fr(pose([0, 0], 0), 'truth', 'S: same', 1)] : []),
      truthText(at(4.5), i.sc === 0 ? 'only Jˢ changes' : i.sc === 1 ? 'only Jᵇ changes' : 'both change', 16),
    ];
  },
  hints: (i) => {
    const { tip } = fk(i.L, i.q), { at } = bjBaseV(i), sMoves = i.sc !== 1, tMoves = i.sc !== 0;
    return [
      [...(sMoves ? [ring(i.off, 0.5)] : []), ...(tMoves ? [ring(bjT2(i).T2, 0.5)] : [])],
      [note(at(2), 'Jᵇ: seen from T', 15)],
      [note(at(2.6), 'Jˢ: seen from S', 15)],
      [note(sMoves && !tMoves ? addP(tip, [0, 1.0]) : [0.3, -0.9], sMoves ? (tMoves ? 'both moved' : 'T did not move') : 'S did not move', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { opts, sc }) => sc < 2 && opts[p] === BJ_SC[1 - sc], hint: (i) => [note(bjBaseV(i).at(3.9), 'which frame moved?', 15)] },
    { test: (p, { opts, sc }) => sc === 2 && opts[p] !== 2, hint: (i) => [note(bjBaseV(i).at(3.9), 'both frames moved', 15)] },
  ],
});

const BJ_E: V2[] = [[2, 0], [1, 1], [2, 1], [1, 2], [0, 2], [2, -1]];
const BJ_D: V2[] = [[1, 0], [0, 1], [1, 1], [-1, 1], [1, -1], [0, -1]];
const bjTurned = defineProbe<{ e: V2; p: V2; h: number; s: number; opts: V2[]; answer: number }, number>({
  id: 'jacobian.body-jacobian/tool-turned', concept: 'jacobian.body-jacobian', pattern: 'pick-picture', prompt: 'Tool frame turns. Pick the new column 1.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const e = r.pick(BJ_E), p = addP(e, r.pick(BJ_D)), h = r.pick([0, 90, 180, -90]), s = r.pick([90, -90]);
      if (lenP(p) < 1 || dst(p, [0, 0]) < 1e-6 || !inView(p, [-3, -2.5, 4, 3.5], 0.3)) continue;
      const c = clP(rotP(mulP(p, -1), -h)), v: V2 = [c[1], -c[0]];
      const right = clP(rotP(v, -s)), wrong = [clP(rotP(v, s)), v, clP(mulP(v, -1))];
      const sh = shuffled(r, right, wrong);
      return { e, p, h, s, opts: sh.options, answer: sh.answer };
    }
  },
  scene: ({ e, p, h, s }) => {
    const c = clP(rotP(mulP(p, -1), -h)), v: V2 = [c[1], -c[0]];
    return scene2([-4, -3, 5, 4.2], grid(1, 1), arm([[0, 0], e, p], 'given', { opacity: 0.55 }), fr(pose(p, h), 'given', undefined, 0.9), fr(pose(p, h + s), 'accent', undefined, 1.2, true),
      txt(addP(p, mulP(u(h + 225), 0.6)), 'T', 'given', 16), txt(addP(p, mulP(u(h + s + 225), 0.6)), 'T′', 'accent', 16),
      txt([-2.6, 3.7], 'col 1 in T', 'given', 15), mat([-3.6, 3.3], [[v[0]], [v[1]], [1]], 'given', 20));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((v) => card([-2, -1.6, 2, 1.6], txt([-1.0, 0], 'in T′:', 'given', 15), mat([0.1, 1.1], [[v[0]], [v[1]], [1]], 'given', 22))) }),
  truth: ({ answer }) => answer,
  reveal: ({ p, h }) => { const c = rotP(mulP(p, -1), -h), vw = rotP([c[1], -c[0]], h); return [truthArrow(p, addP(p, mulP(vw, 0.5)), 'same v')]; },
  hints: ({ p, h, s }) => {
    const c = rotP(mulP(p, -1), -h), vw = rotP([c[1], -c[0]], h);
    return [
      [ring([0, 0], 0.45)],
      [note([-2.6, -2.4], 'same motion', 15)],
      [arr(p, addP(p, mulP(vw, 0.5)), 'hint', 'v (½ scale)')],
      [seg(addP(p, mulP(u(h + s), -3)), addP(p, mulP(u(h + s), 3)), 'hint', 1.5, true), note(addP(p, mulP(u(h + s), 2.2)), 'x′', 15)],
    ];
  },
  misconceptions: [
    { test: (k, { opts, p, h }) => { const c = rotP(mulP(p, -1), -h); return dst(opts[k]!, [c[1], -c[0]]) < 1e-6; }, hint: () => [note([-2.6, -1.8], 'frame turned', 15)] },
    { test: (k, { opts, p, h, s }) => { const c = rotP(mulP(p, -1), -h); return dst(opts[k]!, rotP([c[1], -c[0]], s)) < 1e-6; }, hint: () => [note([-2.6, -1.8], 'axes turn, not v', 15)] },
  ],
});
/** Joint k's axis point in tool-frame coordinates (what column k of Jᵇ encodes in the plane). */
const bjAxisInT = (q: readonly number[], k: number): V2 => { const { pts, tip, head } = fk(CS_L, q); return rotP(subP(pts[k - 1]!, tip), -head); };
/** Indices j (0-based) whose nudge by 25° moves joint k's axis as seen from T. */
const bjDeps = (q: readonly number[], k: number) => [0, 1, 2, 3].filter((j) => dst(bjAxisInT(q.map((x, i) => (i === j ? x + 25 : x)), k), bjAxisInT(q, k)) > 1e-3);
const bjNudged = (q: readonly number[], j: number) => fk(CS_L, q.map((x, i) => (i === j ? x + 25 : x)));
const bjAngles = defineProbe<{ q: number[]; k: number }, number[]>({
  id: 'jacobian.body-jacobian/angles-in-column', concept: 'jacobian.body-jacobian', pattern: 'pick-picture', prompt: 'Pick every angle this body column depends on.', difficulty: 3,
  generate: (r) => ({ q: arm4(r), k: r.int(1, 3) }),
  scene: ({ q, k }) => {
    const { pts, tip, head } = fk(CS_L, q);
    return scene2(CSV, grid(1), arm(pts), fr(pose(tip, head), 'given', 'T', 0.7), circ(pts[k - 1]!, 0.45, 'accent'), dotAx(pts[k - 1]!, 'accent', 22), txt([-2.4, 4.3], `Jᵇ column ${k}`, 'accent', 26));
  },
  widget: ({ q }) => {
    const { pts } = fk(CS_L, q);
    return { k: 'pick', options: [0, 1, 2, 3].map((i) => card(CSV, arm(pts, 'fixed', { opacity: 0.45 }), ...curl(pts[i]!, 0.6, 20, 160, 'accent'), txt([-2.5, 4.1], `θ${'₁₂₃₄'[i]}`, 'accent', 34))) };
  },
  truth: ({ q, k }) => bjDeps(q, k),
  reveal: ({ q, k }) => { const { pts, tip, head } = fk(CS_L, q); return [seg(pts[k - 1]!, tip, 'truth', 1.5, true), ...pts.slice(k, 4).map((p) => truthPoint(p)), fr(pose(tip, head), 'truth', undefined, 0.7), truthText([-2.4, 3.6], 'joints between', 16)]; },
  hints: ({ q, k }) => {
    const { pts, tip } = fk(CS_L, q), own = bjNudged(q, k - 1).pts;
    return [
      [ring(pts[k - 1]!, 0.55), ring(tip, 0.5)],
      [seg(pts[k - 1]!, tip, 'hint', 1.5, true), note([-2.4, 3.6], 'axis seen from T', 15)],
      [arm(own, 'hint', { opacity: 0.45 }), note([-2.4, 3.0], 'own turn: rigid', 15)],
      [arm(bjNudged(q, k).pts, 'hint', { opacity: 0.45 }), note([-2.4, 2.4], 'later turn: T moves', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p.includes(k - 1), hint: () => [note([-2.4, 1.8], 'own turn moves both', 15)] },
    { test: (p, { k }) => p.some((i) => i < k - 1), hint: () => [note([-2.4, 1.8], 'earlier joints move both', 15)] },
  ],
});

const bjChanged = defineProbe<{ q: number[]; k: number }, number[]>({
  id: 'jacobian.body-jacobian/changed-columns', concept: 'jacobian.body-jacobian', pattern: 'pick-picture', prompt: 'Joint turns: pick every body column that changes.', difficulty: 3,
  generate: (r) => ({ q: arm4(r), k: r.int(2, 4) }),
  scene: ({ q, k }) => {
    const { pts, tip, head } = fk(CS_L, q);
    return scene2(CSV, grid(1), arm(pts), fr(pose(tip, head), 'given', 'T', 0.7), ...pts.slice(0, 4).map((p, i) => txt(addP(p, [0.05, -0.55]), `${i + 1}`, 'given', 15)),
      ...curl(pts[k - 1]!, 0.6, 20, 160, 'accent', `joint ${k} turns`), txt([-2.5, 4.4], 'Jᵇ: seen from T', 'given', 16));
  },
  widget: ({ q }) => {
    const { pts } = fk(CS_L, q);
    return { k: 'pick', options: [0, 1, 2, 3].map((i) => card(CSV, arm(pts, 'fixed', { opacity: 0.45 }), circ(pts[i]!, 0.45, 'accent'), dotAx(pts[i]!, 'accent', 22), txt([-2.5, 4.1], `col ${i + 1}`, 'accent', 30))) };
  },
  truth: ({ q, k }) => [1, 2, 3, 4].filter((c) => bjDeps(q, c).includes(k - 1)).map((c) => c - 1),
  reveal: ({ q, k }) => { const moved = bjNudged(q, k - 1); return [arm(moved.pts, 'truth', { opacity: 0.5 }), fr(pose(moved.tip, moved.head), 'truth', 'T moved', 0.7), ...moved.pts.slice(0, k - 1).map((p) => dotAx(p, 'truth', 22))]; },
  hints: ({ q, k }) => {
    const { pts, tip } = fk(CS_L, q), moved = bjNudged(q, k - 1);
    return [
      [ring(pts[k - 1]!, 0.55), ring(tip, 0.5)],
      [note([-2.5, 3.7], 'axis relative to T', 15)],
      [arm(moved.pts, 'hint', { opacity: 0.5 }), fr(pose(moved.tip, moved.head), 'hint', undefined, 0.7)],
      [note([-2.5, 3.1], `T turns about ${k}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p.includes(k - 1), hint: () => [note([-2.5, 2.5], 'T turns about it', 15)] },
    { test: (p, { k }) => p.some((i) => i > k - 1), hint: () => [note([-2.5, 2.5], 'later axes ride along', 15)] },
  ],
});
P.push(bjTool, bjBase, bjTurned, bjAngles, bjChanged);

// ═════════════ 5. J^s = Ad_g J^b ═════════════
const SB_C: V2[] = [[-1, 1], [1, 1], [-2, 0], [0, -1], [1, -2], [-1, -2], [2, 1], [0, 2]];
const sbCarry = defineProbe<{ q: number[]; c: V2 }, V2>({
  id: 'jacobian.spatial-body-relation/carry-to-base', concept: 'jacobian.spatial-body-relation', pattern: 'place-point', prompt: 'Place this tool-frame axis in the world.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q = [r.pick([-30, 0, 30, 60, 90]), r.sign() * r.pick([45, 60, 90, 120])], c = r.pick(SB_C);
      const { tip, head } = fk(BJ_L, q), w = addP(tip, rotP(c, head));
      if (inView(w, [-3.3, -3.3, 3.3, 3.3], 0.3) && dst(w, c) > 0.6 && dst(w, addP(tip, c)) > 0.6) return { q, c };
    }
  },
  scene: ({ q, c }) => {
    const { pts, tip, head } = fk(BJ_L, q);
    return scene2(TWO_V, grid(1), rect(-3.3, -3.3, 3.3, 3.3, 'fixed', false, 2), arm(pts), fr(pose(tip, head), 'accent', 'T', 0.9), fr(pose([0, 0], 0), 'fixed', 'S', 0.8),
      txt([0, 3.0], 'world', 'given', 15), ...panelEls('Jᵇ column'), dotAx(addP(PANEL, c), 'accent', 28), txt(addP(PANEL, [c[0] + 0.1, c[1] - 0.6]), `(${c[0]}, ${c[1]})`, 'accent', 14));
  },
  widget: ({ q }) => ({ k: 'point', start: fk(BJ_L, q).tip, snap: 0.1 }),
  truth: ({ q, c }) => { const { tip, head } = fk(BJ_L, q); return clP(addP(tip, rotP(c, head))); },
  tolerance: 0.3,
  reveal: ({ q, c }) => { const { tip, head } = fk(BJ_L, q), a = addP(tip, mulP(u(head), c[0])), w = addP(tip, rotP(c, head)); return [arr(tip, a, 'truth', undefined, 1.5), arr(a, w, 'truth', undefined, 1.5), dotAx(w, 'truth', 28), truthText(addP(w, [0.3, -0.6]), 'Ad_g', 14)]; },
  hints: ({ q, c }) => {
    const { tip, head } = fk(BJ_L, q), a = addP(tip, mulP(u(head), c[0]));
    return [
      [ring(addP(PANEL, c), 0.5)],
      [ring(tip, 0.45), note([0, -2.9], 'start at T', 15)],
      [arr(tip, a, 'hint', `${c[0]} along x_T`)],
      [arr(a, addP(a, mulP(u(head + 90), c[1])), 'hint', `${c[1]} along y_T`)],
    ];
  },
  misconceptions: [
    { test: (p, { c }) => dst(p, c) < 0.3, hint: () => [note([0, -2.3], 'measured from T', 15)] },
    { test: (p, { q, c }) => dst(p, addP(fk(BJ_L, q).tip, c)) < 0.3, hint: () => [note([0, -2.3], 'use T’s axes', 15)] },
  ],
});

const SB_T = [['Jˢ', 'Ad_g', 'Jᵇ'], ['Jᵇ', 'Ad_g⁻¹', 'Jˢ']];
const sbOrder = defineProbe<{ v: number; shown: number[] }, number[]>({
  id: 'jacobian.spatial-body-relation/order-equation', concept: 'jacobian.spatial-body-relation', pattern: 'order-steps', prompt: 'Fill the slots: _ = _ _', difficulty: 2,
  generate: (r) => ({ v: r.int(0, 1), shown: scramble(r, 3) }),
  scene: ({ v }) => {
    const { pts, tip, head } = fk([1.8, 1.4], [30, 75]);
    return scene2([-3, -1.5, 6, 5], arm(pts), fr(pose([0, 0], 0), 'fixed', 'S', 0.9), fr(pose(tip, head), 'accent', 'T', 0.9),
      { k: 'param', f: (s) => [0.4 + (tip[0] - 0.6) * s, 0.4 + (tip[1] - 0.4) * s + 1.2 * Math.sin(Math.PI * s)], from: 0, to: 0.93, role: 'accent', width: 2 },
      txt([tip[0] / 2 - 0.6, tip[1] / 2 + 1.3], 'g', 'accent', 22), txt([3.6, 4.2], '□ = □ □', 'given', 34),
      txt([4.6, 1.6], v === 0 ? 'Jˢ: seen from S' : 'Jᵇ: seen from T', 'given', 16));
  },
  widget: ({ v, shown }) => ({ k: 'order', tiles: shown.map((k) => SB_T[v]![k]!) }),
  truth: ({ shown }) => [0, 1, 2].map((k) => shown.indexOf(k)),
  reveal: ({ v }) => [truthText([3.6, 3.2], v === 0 ? 'Jˢ = Ad_g Jᵇ' : 'Jᵇ = Ad_g⁻¹ Jˢ', 26)],
  hints: ({ v }) => [
    [box([3.6, 4.2], 4.2, 1.0)],
    [note([4.6, 0.9], 'Ad_g: T → S', 15)],
    [note([4.6, 0.3], v === 0 ? 'S-version alone' : 'T-version alone', 15)],
    [note([2.2, 3.2], v === 0 ? 'Jˢ = …' : 'Jᵇ = …', 20)],
  ],
  misconceptions: [{ test: (p, { v, shown }) => SB_T[v]![shown[p[0]!]!] !== SB_T[v]![0], hint: ({ v }) => [note([4.6, -0.4], v === 0 ? 'Jˢ stands alone' : 'Jᵇ stands alone', 15)] }],
});

const SB_F = ['Jˢ = Jᵇ', 'Jˢ = −Jᵇ', 'Jˢ = (Jᵇ)ᵀ', 'Jˢ ≠ Jᵇ'];
const sbSame = defineProbe<{ b: number; A: V2; order: number[] }, number>({
  id: 'jacobian.spatial-body-relation/tool-at-base', concept: 'jacobian.spatial-body-relation', pattern: 'pick-picture', prompt: 'T sits on S: how do they relate?', difficulty: 2,
  generate: (r) => { const b = r.pick([2, 2.5, 3]); return { b, A: [-b / 2 + r.pick([-0.5, 0, 0.5]), r.pick([1.5, 2, -1.5, -2])], order: r.shuffle([0, 1, 2, 3]) }; },
  scene: ({ b, A }) => scene2([-4.5, -3, 3, 3], grid(1), arm([[0, 0], A, [-b, 0], [0, 0]]), fr(pose([0, 0], 0), 'fixed', 'S', 1.3), fr(pose([0, 0], 0), 'accent', 'T', 0.9, true),
    txt([1.6, 2.4], 'g = ?', 'given', 22)),
  widget: ({ order }) => ({ k: 'choice', options: order.map((o) => card([-2, -1, 2, 1], txt([0, 0], SB_F[o]!, 'given', 26))) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: () => [truthText([1.6, -1.6], 'Jˢ = Jᵇ', 26)],
  hints: () => [[ring([0, 0], 0.6)], [note([1.6, 1.6], 'T on top of S', 15)], [note([1.6, 1.0], 'Jˢ = Ad_g Jᵇ', 15)], [note([1.6, 0.4], 'g = I here', 15)]],
  misconceptions: [{ test: (p, { order }) => order[p] === 3, hint: () => [note([1.6, -0.4], 'same frame, same J', 15)] }],
});
P.push(sbCarry, sbOrder, sbSame);

// ═════════════ 6. velocity of a point on the tool ═════════════
const gripper = (tip: V2, head: number, P0: V2): El2[] => [seg(tip, P0, 'given', 6), seg(P0, addP(P0, mulP(u(head), 0.45)), 'given', 4), seg(tip, addP(tip, mulP(u(head - 90), 0.3)), 'given', 4)];
const tpP = (L: number[], q: number[]) => { const { pts, tip, head } = fk(L, q); return { pts, tip, head, Pp: clP(addP(tip, rotP([0.5, 0.4], head))) }; };
const tpTipV = ({ L, q, w }: { L: number[]; q: number[]; w: number[] }) => { const { pts, Pp } = tpP(L, q); return legV([...pts, Pp, addP(Pp, mulP(combo(cols(pts, Pp), w), VS)), ...around(Pp, 1.8)]); };
const tpTip = defineProbe<{ L: number[]; q: number[]; w: number[] }, V2>({
  id: 'jacobian.tool-point-velocity/gripper-point', concept: 'jacobian.tool-point-velocity', pattern: 'place-vector', prompt: 'Draw the velocity of point P.', difficulty: 3,
  generate: (r) => {
    for (let t = 0; ; t++) {
      const a = arm2(r, [[1.8, 1.2], [1.6, 1.4]]), w = r.pick([[1, 1], [1, -1], [2, -1], [-1, 2], [1, 2]]);
      const { pts, Pp } = tpP(a.L, a.q), v = combo(cols(pts, Pp), w), e = addP(Pp, mulP(v, VS));
      if (t > 80 || (lenP(v) > 0.8 && inView(e, V1, 0.4) && inView(Pp, V1, 0.6))) return { ...a, w };
    }
  },
  scene: (i) => {
    const { L, q, w } = i, { pts, tip, head, Pp } = tpP(L, q), { v, at } = tpTipV(i);
    return scene2(v, grid(1), arm(pts), ...gripper(tip, head, Pp), pt(Pp, 'accent', 'P', 7), ...rateCurl(pts[0]!, w[0]!), ...rateCurl(pts[1]!, w[1]!),
      txt(at(0.2), `θ̇₁ = ${n(w[0]!)}`, 'accent', 20), txt(at(1.1), `θ̇₂ = ${n(w[1]!)}`, 'accent', 20), txt(at(2), 'arrow = ½ speed', 'given', 14));
  },
  widget: ({ L, q, w }) => { const { pts, Pp } = tpP(L, q); return { k: 'vector', from: Pp, start: clP(addP(Pp, mulP(unitP(combo(cols(pts, Pp), w)), -0.7))), snap: 0.1 }; },
  truth: ({ L, q, w }) => { const { pts, Pp } = tpP(L, q); return clP(addP(Pp, mulP(combo(cols(pts, Pp), w), VS))); },
  tolerance: 0.3,
  reveal: ({ L, q, w }) => { const { pts, Pp } = tpP(L, q); return [truthArrow(Pp, addP(Pp, mulP(combo(cols(pts, Pp), w), VS)), 'v_P')]; },
  hints: (i) => {
    const { L, q, w } = i, { pts, Pp } = tpP(L, q), c = cols(pts, Pp), { at } = tpTipV(i);
    return [
      [ring(Pp, 0.4)],
      [seg(pts[0]!, Pp, 'hint', 1.5, true), seg(pts[1]!, Pp, 'hint', 1.5, true), note(at(3), 'each ⊥ its line', 15)],
      [arr(Pp, addP(Pp, mulP(c[0]!, VS * w[0]!)), 'hint', 'joint 1')],
      [arr(Pp, addP(Pp, mulP(c[1]!, VS * w[1]!)), 'hint', 'joint 2')],
    ];
  },
  misconceptions: [{ test: (p, { L, q, w }) => { const { pts, Pp } = tpP(L, q); return dst(p, addP(Pp, mulP(combo(cols(pts), w), VS))) < 0.3; }, hint: (i) => [note(tpTipV(i).at(3.7), 'lines to P', 15)] }],
});

type TP2 = { c: V2; w: number; A: V2; B: V2; opts: [V2, V2][]; answer: number };
const TPV: [number, number, number, number] = [-4.5, -3.5, 4.5, 3.5];
const tpTwo = defineProbe<TP2, number>({
  id: 'jacobian.tool-point-velocity/two-points', concept: 'jacobian.tool-point-velocity', pattern: 'pick-picture', prompt: 'Pick both points’ velocity arrows.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const c: V2 = [r.pick([-1.5, -1, 0, 1]), r.pick([-1, 0, 1])], w = r.sign(), d = u(r.pick([0, 30, 60, 150, 200, 240, 300, -30]));
      const G = addP(c, mulP(d, 2.2)), A = clP(addP(G, mulP(perpP(d), 0.7))), B = clP(addP(G, mulP(d, 0.9)));
      const v = (p: V2) => mulP(perpP(subP(p, c)), w * VS), m = mulP(addP(A, B), 0.5);
      const right: [V2, V2] = [v(A), v(B)];
      const wrong: [V2, V2][] = [[v(m), v(m)], [mulP(unitP(subP(A, c)), lenP(v(A))), mulP(unitP(subP(B, c)), lenP(v(B)))], [mulP(v(A), -1), mulP(v(B), -1)]];
      if (![A, B, addP(A, v(A)), addP(B, v(B)), addP(A, mulP(v(A), -1)), addP(B, mulP(v(B), -1))].every((p) => inView(p, TPV, 0.3))) continue;
      const s = shuffled(r, right, wrong);
      return { c, w, A, B, opts: s.options.map((o) => [clP(o[0]), clP(o[1])] as [V2, V2]), answer: s.answer };
    }
  },
  scene: ({ c, w, A, B }) => scene2(TPV, grid(1), dotAx(c, 'accent', 28), ...curl(c, 0.7, w > 0 ? 200 : 340, w > 0 ? 340 : 200, 'accent', `ω = ${w}`),
    poly([A, B, addP(B, mulP(subP(A, B), -0.2)), mulP(addP(A, B), 0.5)], 'given', true, 2), seg(A, B, 'given', 6), pt(A, 'given', 'A', 7), pt(B, 'given', 'B', 7),
    txt([-3, 3.0], 'tool twist', 'given', 15)),
  widget: ({ c, A, B, opts }) => ({ k: 'choice', options: opts.map(([a, b]) => card(TPV, dotAx(c, 'fixed', 22), seg(A, B, 'fixed', 5), arr(A, addP(A, a), 'accent', undefined, 3.5), arr(B, addP(B, b), 'accent', undefined, 3.5))) }),
  truth: ({ answer }) => answer,
  reveal: ({ c, w, A, B }) => [seg(c, A, 'truth', 1, true), seg(c, B, 'truth', 1, true), truthArrow(A, addP(A, mulP(perpP(subP(A, c)), w * VS)), 'v_A'), truthArrow(B, addP(B, mulP(perpP(subP(B, c)), w * VS)), 'v_B')],
  hints: ({ c, w, A, B }) => [
    [ring(c, 0.5)],
    [seg(c, A, 'hint', 1.5, true), seg(c, B, 'hint', 1.5, true), note([-3, 2.4], '⊥ to these lines', 15)],
    [note([-3, 1.8], 'farther = faster', 15)],
    [arr(A, addP(A, mulP(perpP(subP(A, c)), w * VS)), 'hint', 'A')],
  ],
  misconceptions: [
    { test: (p, { opts }) => dst(opts[p]![0], opts[p]![1]) < 1e-6, hint: () => [note([-3, 1.2], 'it turns', 15)] },
    { test: (p, { opts, c, A }) => Math.abs(cr2(opts[p]![0], subP(A, c))) < 1e-6, hint: () => [note([-3, 1.2], 'not away from ⊙', 15)] },
  ],
});

const tpSpeedV = ({ L, q1, s2 }: { L: number[]; q1: number; s2: number }) => { const { pts, tip } = fk(L, [q1, s2]); return legV([...pts, ...around(tip, 1.5)], 0.9, 5, 5, 4.4); };
const tpSpeed = defineProbe<{ L: number[]; q1: number; s2: number; a: number; b: number }, number>({
  id: 'jacobian.tool-point-velocity/origin-speed', concept: 'jacobian.tool-point-velocity', pattern: 'set-value', prompt: 'How fast does the tool origin move?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const L = [r.pick([1, 1.5, 2]), r.pick([1, 1.5, 2])], a = r.pick([-2, -1, 1, 2]), b = r.int(-2, 2);
      const sp = Math.hypot(a * L[0]!, (a + b) * L[1]!);
      if (sp >= 0.8 && sp <= 7.5) return { L, q1: r.pick([0, 15, 30, 45]), s2: r.sign() * 90, a, b };
    }
  },
  scene: (i) => {
    const { L, q1, s2, a, b } = i, { pts, tip, head } = fk(L, [q1, s2]), { v, at } = tpSpeedV(i);
    return scene2(v, grid(0.5), arm(pts), fr(pose(tip, head), 'given', 'T', 0.7), ...rateCurl(pts[0]!, a), ...rateCurl(pts[1]!, b),
      txt(at(0.2), `θ̇₁ = ${a}, θ̇₂ = ${b}`, 'accent', 18), txt(at(1.1), `ℓ₁ = ${L[0]}, ℓ₂ = ${L[1]}`, 'given', 16), txt(at(1.8), 'elbow at 90°', 'given', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 8, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ L, a, b }) => cl(Math.round(Math.hypot(a * L[0]!, (a + b) * L[1]!) * 10) / 10),
  tolerance: 0.15,
  reveal: (i) => { const { pts, tip } = fk(i.L, [i.q1, i.s2]), v = combo(cols(pts), [i.a, i.b]); return [truthArrow(tip, addP(tip, mulP(v, VS)), '½ v'), truthText(tpSpeedV(i).at(5), `speed ${n(lenP(v), 1)}`, 18)]; },
  hints: (i) => {
    const { pts, tip } = fk(i.L, [i.q1, i.s2]), c = cols(pts), { at } = tpSpeedV(i);
    return [
      [ring(tip, 0.4)],
      [note(at(2.6), 'add both joints', 15)],
      [arr(tip, addP(tip, mulP(c[0]!, i.a * VS)), 'hint', 'joint 1'), ...(i.b ? [arr(tip, addP(tip, mulP(c[1]!, i.b * VS)), 'hint', 'joint 2')] : []), note(at(3.2), 'arrows ½ scale', 14)],
      [arr(tip, addP(tip, mulP(combo(c, [i.a, i.b]), VS)), 'hint', 'sum (½)')],
    ];
  },
  misconceptions: [{ test: (v, { L, q1, s2, a, b }) => { const c = cols(fk(L, [q1, s2]).pts); return Math.abs(v - (Math.abs(a) * lenP(c[0]!) + Math.abs(b) * lenP(c[1]!))) < 0.15; }, hint: (i) => [note(tpSpeedV(i).at(3.9), 'add as arrows', 15)] }],
});
type TpB = { q: number[]; qp: V2; v: V2; w: number };
const TPB_V: V4 = [-3.4, -4.4, 10.6, 3.6];
const tpbGeo = ({ q, qp, v, w }: TpB) => {
  const { pts, tip, head } = fk(BJ_L, q), Pw = clP(addP(tip, rotP(qp, head))), Pt = addP(PANEL, qp), rot = mulP(perpP(qp), w);
  return { pts, tip, head, Pw, Pt, rot, end: clP(addP(Pt, addP(v, rot))), wrongEnd: clP(addP(Pt, addP(v, mulP(perpP(Pw), w)))) };
};
const tpBody = defineProbe<TpB, V2>({
  id: 'jacobian.tool-point-velocity/body-frame-point', concept: 'jacobian.tool-point-velocity', pattern: 'place-vector', prompt: 'Draw P’s velocity in the tool’s view.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: TpB = { q: [r.pick([-30, 0, 30, 60, 90]), r.sign() * r.pick([45, 60, 90, 120])], qp: r.pick([[1, 0.5], [1, -0.5], [0.5, 1], [1.5, 0], [1, 1], [-0.5, 1], [1.5, -0.5]] as V2[]),
        v: r.pick([[1, 0], [0, 1], [0.5, -0.5], [-0.5, 1], [1, 0.5], [0, -1]] as V2[]), w: r.pick([1, -1, 0.5, -0.5]) };
      const g = tpbGeo(i);
      if (inView(g.Pw, [-3.3, -3.3, 3.3, 3.3], 0.4) && inView(subP(g.end, PANEL), [-3.3, -3.3, 3.3, 3.3], 0.4) && lenP(subP(g.end, g.Pt)) > 0.6 && dst(g.end, g.wrongEnd) > 0.7) return i;
    }
  },
  scene: (i) => {
    const { pts, tip, head, Pw, Pt } = tpbGeo(i);
    return scene2(TPB_V, grid(1), rect(-3.3, -3.3, 3.3, 3.3, 'fixed', false, 2), arm(pts), seg(tip, Pw, 'given', 5), fr(pose(tip, head), 'accent', 'T', 0.9), pt(Pw, 'accent', 'P', 7),
      txt([0, 3.0], 'world', 'given', 15), ...panelEls('tool’s view'), seg(PANEL, Pt, 'given', 5), pt(Pt, 'accent', 'P', 7),
      arr(PANEL, addP(PANEL, i.v), 'accent', 'v', 3), ...rateCurl(PANEL, i.w, 'accent', 'ω', 0.75),
      txt([PANEL[0], -3.9], `Vᵇ: v = (${n(i.v[0])}, ${n(i.v[1])}), ω = ${n(i.w)}`, 'accent', 16));
  },
  widget: (i) => { const { Pt } = tpbGeo(i); return { k: 'vector', from: clP(Pt), start: clP(addP(Pt, [-0.7, -0.7])), snap: 0.1 }; },
  truth: (i) => tpbGeo(i).end,
  tolerance: 0.3,
  reveal: (i) => { const { Pt, rot, end } = tpbGeo(i), a = addP(Pt, i.v); return [arr(Pt, a, 'truth', 'v', 1.5), arr(a, end, 'truth', 'ω × q', 1.5), truthArrow(Pt, end, 'v_P')]; },
  hints: (i) => {
    const { Pt, rot } = tpbGeo(i), a = addP(Pt, i.v);
    return [
      [ring(Pt, 0.4), ring(PANEL, 0.4)],
      [arr(PANEL, Pt, 'hint', 'q')],
      [arr(Pt, a, 'hint', 'v')],
      [arr(a, addP(a, rot), 'hint', 'ω × q')],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, tpbGeo(i).wrongEnd) < 0.3, hint: () => [note([0, -3.9], 'same frame: use q', 15)] },
    { test: (p, i) => { const { Pt, rot } = tpbGeo(i); return dst(p, addP(Pt, subP(i.v, rot))) < 0.3; }, hint: () => [note([0, -3.9], 'check the turn sense', 15)] },
    { test: (p, i) => dst(p, addP(tpbGeo(i).Pt, i.v)) < 0.3, hint: () => [note([0, -3.9], 'P also turns', 15)] },
  ],
});
P.push(tpTip, tpTwo, tpSpeed, tpBody);

// ═════════════ 7. steering with J⁻¹ ═════════════
const RR_B: V2 = [-4.6, 0.6], RR_L = 1.6;
const elbowBend = (r: number) => Math.acos(Math.max(-1, Math.min(1, (r * r - 2 * RR_L * RR_L) / (2 * RR_L * RR_L)))) / D;
/** Two-link pose (elbow left) reaching base + r·u(phi). */
function reach(r: number, phi: number) {
  const b = elbowBend(r), q1 = phi + b / 2;
  return fk([RR_L, RR_L], [q1, -b], RR_B);
}
const RR_N = 25;
const rrSketch = defineProbe<{ r0: number; r1: number; phi: number }, number[]>({
  id: 'jacobian.resolved-rate/sketch-elbow', concept: 'jacobian.resolved-rate', pattern: 'sketch-curve', prompt: 'Sketch the elbow angle along the path.', difficulty: 3,
  generate: (r) => { const a = r.pick([2.9, 2.7]), b = r.pick([1.0, 1.3]), inward = r() < 0.6; return { r0: inward ? a : b, r1: inward ? b : a, phi: r.pick([30, 45, 60]) }; },
  scene: ({ r0, r1, phi }) => {
    const A = addP(RR_B, mulP(u(phi), r0)), B = addP(RR_B, mulP(u(phi), r1));
    return scene2([-6.9, -1.2, 6.6, 7],
      arm(reach(r0, phi).pts), arm(reach(r1, phi).pts, 'fixed', { opacity: 0.3 }), arr(A, B, 'accent', undefined, 3), txt(addP(A, [0.5, 0.3]), 't = 0', 'accent', 14), txt(addP(B, [0.55, -0.1]), 't = 1', 'accent', 14),
      seg([0, 0], [6.2, 0], 'fixed', 1.5), seg([0, 0], [0, 6.3], 'fixed', 1.5), seg([0, 3], [6, 3], 'fixed', 1, true), seg([0, 6], [6, 6], 'fixed', 1, true),
      txt([-0.5, 0], '0°', 'given', 13), txt([-0.55, 3], '90°', 'given', 13), txt([-0.6, 6], '180°', 'given', 13), txt([6.3, -0.4], 't', 'given', 16), txt([3, 6.6], 'elbow bend θ₂', 'given', 15),
      txt([6, -0.45], '1', 'given', 13));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: RR_N, yMin: 0, yMax: 6 }),
  truth: ({ r0, r1 }) => Array.from({ length: RR_N }, (_, i) => cl(elbowBend(r0 + ((r1 - r0) * i) / (RR_N - 1)) / 30)),
  reveal: ({ r0, r1 }) => [{ k: 'param', f: (s) => [6 * s, elbowBend(r0 + (r1 - r0) * s) / 30], from: 0, to: 1, role: 'truth', width: 3, label: 'θ₂(t)' }],
  hints: ({ r0, r1, phi }) => [
    [ring(reach(r0, phi).pts[1]!, 0.45)],
    [note([3, 5.2], r1 < r0 ? 'tip in: bends' : 'tip out: straightens', 15)],
    [mark([0, elbowBend(r0) / 30], dg(Math.round(elbowBend(r0)))), mark([6, elbowBend(r1) / 30], dg(Math.round(elbowBend(r1))))],
    [mark([3, elbowBend((r0 + r1) / 2) / 30], 'half way')],
  ],
  misconceptions: [{ test: (p, { r0, r1 }) => Math.sign(p[RR_N - 1]! - p[0]!) === Math.sign(r1 - r0) && Math.abs(p[RR_N - 1]! - p[0]!) > 1, hint: ({ r1, r0 }) => [note([3, 4.5], r1 < r0 ? 'closer = more bent' : 'farther = straighter', 15)] }],
});

const RR_L2 = [2, 1.5];
// One Euler step: the joint rates θ̇ = (a, b) (rad per unit time) are hidden; only V = J θ̇ is drawn (full length).
// The elbow depends on θ₁ alone, so after Δt = 1 it has turned by a about the base.
type RrE = { q: number[]; a: number; b: number };
const rrEulerGeo = ({ q, a, b }: RrE) => {
  const { pts, tip } = fk(RR_L2, q), c = cols(pts), V = combo(c, [a, b]), E = pts[1]!, E2 = clP(rotP(E, a / D));
  const lg = legV([...pts, addP(tip, V), addP(tip, c[0]!), addP(tip, c[1]!), addP(tip, mulP(c[0]!, a)), E2, addP(E, V), rotP(E, -a / D), ...around(E, 1.0)], 0.9, 5, 5, 4.4);
  return { pts, tip, c, V, E, E2, ...lg };
};
const rrEuler = defineProbe<RrE, V2>({
  id: 'jacobian.resolved-rate/euler-step', concept: 'jacobian.resolved-rate', pattern: 'place-point', prompt: 'Where is the elbow after one step?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: RrE = { q: [r.pick([-30, -15, 0, 15, 30, 45, 60]), r.sign() * r.pick([60, 90, 120])], a: r.sign() * r.pick([0.5, 0.8]), b: r.sign() * r.pick([0.4, 0.7]) };
      const g = rrEulerGeo(i), w = g.v[2] - g.v[0], h = g.v[3] - g.v[1];
      if (lenP(g.V) < 0.8 || w > 15 || h > 12) continue;
      // V must differ visibly from the joint-1 column, so θ̇₂ matters in the split
      if (lineDiff(angOf(g.V), angOf(g.c[0]!)) < 15 || lineDiff(angOf(g.V), angOf(subP(g.tip, g.E))) < 20 || lineDiff(angOf(g.V), angOf(g.E)) < 15) continue;
      // the "moved by V" and "turned by θ̇₂" mistakes must land away from the truth
      if (dst(addP(g.E, g.V), g.E2) < 0.7 || dst(rotP(g.E, i.b / D), g.E2) < 0.5) continue;
      return i;
    }
  },
  scene: (i) => {
    const { pts, tip, V, v, at } = rrEulerGeo(i);
    return scene2(v, grid(1), arm(pts), arr(tip, addP(tip, V), 'accent', 'V', 3), txt(at(0.2), 'θ̇ = J⁻¹V', 'given', 22), txt(at(1.1), 'Δt = 1', 'given', 18), txt(at(1.8), 'V: full length', 'fixed', 14));
  },
  widget: ({ q }) => ({ k: 'point', start: fk(RR_L2, q).pts[1]!, snap: 0.1 }),
  truth: (i) => rrEulerGeo(i).E2,
  tolerance: 0.3,
  reveal: (i) => {
    const { pts, tip, c, E, E2 } = rrEulerGeo(i), moved = fk(RR_L2, [i.q[0]! + i.a / D, i.q[1]! + i.b / D]).pts, m = addP(tip, mulP(c[0]!, i.a));
    return [arr(tip, m, 'truth', `θ̇₁ = ${n(i.a, 1)}`, 2), arr(m, addP(m, mulP(c[1]!, i.b)), 'truth', `θ̇₂ = ${n(i.b, 1)}`, 2),
      ...curl([0, 0], lenP(E), angOf(E), angOf(E) + i.a / D, 'truth'), arm(moved, 'truth', { opacity: 0.55 }), truthPoint(E2, 'elbow')];
  },
  hints: (i) => {
    const { tip, c, E, at } = rrEulerGeo(i), m = addP(tip, mulP(c[0]!, i.a));
    return [
      [ring(addP(tip, mulP(rrEulerGeo(i).V, 0.5)), 0.5), note(at(2.6), 'split V by joint', 14)],
      [arr(tip, addP(tip, c[0]!), 'hint', 'col 1'), arr(tip, addP(tip, c[1]!), 'hint', 'col 2'), note(at(3.2), 'each at rate 1', 14)],
      [arr(tip, m, 'hint', `θ̇₁ = ${n(i.a, 1)}`), seg(m, addP(tip, rrEulerGeo(i).V), 'hint', 1.5, true), note(at(3.8), 'elbow: θ̇₁ only', 14)],
      [...curl([0, 0], lenP(E), angOf(E), angOf(E) + (i.a / D) * 0.6, 'hint', `${n(Math.abs(i.a), 1)} rad`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const g = rrEulerGeo(i); return dst(p, addP(g.E, g.V)) < 0.3; }, hint: (i) => [note(rrEulerGeo(i).at(4.5), 'only θ̇₁ moves it', 14)] },
    { test: (p, i) => dst(p, rotP(rrEulerGeo(i).E, -i.a / D)) < 0.3, hint: (i) => [note(rrEulerGeo(i).at(4.5), 'check the turn sense', 14)] },
    { test: (p, i) => dst(p, rotP(rrEulerGeo(i).E, i.b / D)) < 0.3, hint: (i) => [note(rrEulerGeo(i).at(4.5), 'that is θ̇₂', 14)] },
  ],
});

// Which joint rates make the tip go in a drawn goal direction? Distractors keep the right sign pattern.
const RR_G: [number, string][] = [[90, '↑'], [-90, '↓'], [180, '←'], [0, '→'], [45, '↗'], [135, '↖'], [-45, '↘'], [-135, '↙']];
type RrU = { L: number[]; q: number[]; g: number; opts: [number, number][]; answer: number };
const rrUpV = ({ L, q, g }: RrU) => { const { pts, tip } = fk(L, q); return legV([...pts, addP(tip, mulP(u(g), 1.4)), ...around(tip, 1.6)], 0.9, 5, 5, 4); };
const rrNorm = (w: readonly number[]): [number, number] => { const m = Math.max(Math.abs(w[0]!), Math.abs(w[1]!)); return [Math.round((w[0]! / m) * 10) / 10, Math.round((w[1]! / m) * 10) / 10]; };
const rrUp = defineProbe<RrU, number>({
  id: 'jacobian.resolved-rate/straight-up', concept: 'jacobian.resolved-rate', pattern: 'pick-picture', prompt: 'Which joint rates move the tip straight up?', difficulty: 3,
  promptFor: () => 'Which rates move the tip this way?',
  generate: (r) => {
    for (;;) {
      const a = arm2(r, [[2, 1.5], [1.8, 1.5]], [-60, -30, 0, 30, 60, 90, 120]), g = r.pick(RR_G)[0], gv = u(g), c = cols(fk(a.L, a.q).pts), det = cr2(c[0]!, c[1]!);
      if (Math.abs(det) < 0.8) continue;
      { const P = fk(a.L, a.q).pts; if (lineDiff(g, angOf(subP(P[2]!, P[1]!))) < 25) continue; }
      const w = rrNorm([cr2(gv, c[1]!) / det, cr2(c[0]!, gv) / det]);
      if (Math.abs(w[0]) < 0.2 || Math.abs(w[1]) < 0.2) continue;
      const wrong: [number, number][] = [rrNorm([w[0], 2 * w[1]]), rrNorm([2 * w[0], w[1]]), [w[1], w[0]]];
      const all = [w, ...wrong];
      if (!all.every((x, i) => all.every((y, j) => j <= i || Math.abs(x[0] - y[0]) + Math.abs(x[1] - y[1]) > 0.3))) continue;
      // every wrong card must send the tip clearly off the goal direction
      if (wrong.some((x) => adiff(angOf(combo(c, x)), g) < 12)) continue;
      const s = shuffled(r, w, wrong);
      return { ...a, g, opts: s.options, answer: s.answer };
    }
  },
  scene: (i) => {
    const { pts, tip } = fk(i.L, i.q), { v, at } = rrUpV(i), sym = RR_G.find((x) => x[0] === i.g)![1];
    return scene2(v, grid(1), arm(pts), arr(tip, addP(tip, mulP(u(i.g), 1.4)), 'accent', 'goal', 3), txt(at(0.2), `tip goes ${sym}`, 'accent', 18), txt(at(1.0), 'rates: max 1', 'fixed', 14));
  },
  widget: ({ L, q, opts }) => {
    const { pts } = fk(L, q), f = fitV(pts, 1.0, 4, 3.6), top: V2 = [(f[0] + f[2]) / 2, f[3] + 0.5];
    return { k: 'choice', options: opts.map((w) => card([f[0], f[1], f[2], f[3] + 1.0], arm(pts, 'fixed', { opacity: 0.6 }), ...rateCurl(pts[0]!, w[0], 'accent', undefined, 0.55), ...rateCurl(pts[1]!, w[1], 'accent', undefined, 0.55), txt(top, `θ̇ = (${n(w[0], 1)}, ${n(w[1], 1)})`, 'accent', 24))) };
  },
  truth: ({ answer }) => answer,
  reveal: ({ L, q, opts, answer }) => {
    const { pts, tip } = fk(L, q), c = cols(pts), w = opts[answer]!, a = addP(tip, mulP(c[0]!, VS * w[0]));
    return [arr(tip, a, 'truth', undefined, 2), arr(a, addP(a, mulP(c[1]!, VS * w[1])), 'truth', undefined, 2), truthArrow(tip, addP(tip, mulP(combo(c, w), VS)), 'J θ̇'),
      ...rateCurl(pts[0]!, w[0], 'truth'), ...rateCurl(pts[1]!, w[1], 'truth')];
  },
  hints: (i) => {
    const { pts, tip } = fk(i.L, i.q), c = cols(pts), w = i.opts[i.answer]!, { at } = rrUpV(i);
    return [
      [ring(tip, 0.45)],
      [arr(tip, addP(tip, mulP(c[0]!, VS)), 'hint', 'joint 1'), arr(tip, addP(tip, mulP(c[1]!, VS)), 'hint', 'joint 2')],
      [seg(addP(tip, mulP(u(i.g), -3)), addP(tip, mulP(u(i.g), 3)), 'hint', 1.5, true), note(at(1.8), 'mix to goal', 15)],
      [arr(tip, addP(tip, mulP(c[0]!, VS * w[0])), 'hint', `${n(w[0], 1)} × joint 1`)],
    ];
  },
  misconceptions: [
    { test: (p, { opts, answer }) => opts[p]![0] === opts[answer]![1] && opts[p]![1] === opts[answer]![0], hint: (i) => [note(rrUpV(i).at(2.6), 'rates swapped joints', 15)] },
  ],
});
P.push(rrSketch, rrEuler, rrUp);

// ═════════════ 8. SCARA Jacobian ═════════════
const SC = { h: 1.2, l1: 1.3, l2: 1.0 };
function scara(t1: number, t2: number, d = 0) {
  const a2: V2 = mulP(u(t1), SC.l1), a3: V2 = addP(a2, mulP(u(t1 + t2), SC.l2));
  const J: V3[] = [[0, 0, 0], [0, 0, SC.h], [a2[0], a2[1], SC.h], [a3[0], a3[1], SC.h], [a3[0], a3[1], 0.35 - d]];
  return { a2: clP(a2), a3: clP(a3), joints: J.map(cl3) };
}
const SCV = cam(6.2, [0.4, 0, 0.6], -1.1, 0.6);
const scAxes = defineProbe<{ t1: number; t2: number }, V3>({
  id: 'jacobian.scara-jacobian/axis-foot', concept: 'jacobian.scara-jacobian', pattern: 'place-point', prompt: 'Where does hinge axis 3 now stand?', difficulty: 2,
  generate: (r) => ({ t1: r.pick([45, 90, 135, -45, -90]), t2: r.pick([45, 90, -45, -90, 135]) }),
  scene: ({ t1, t2 }) => {
    const h = scara(0, 0);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'arm3', joints: h.joints, role: 'fixed', width: 0.06, opacity: 0.5 },
      axis3([0, 0, 1], [0, 0, 1], 'fixed', 2.6), axis3([h.a2[0], h.a2[1], 1], [0, 0, 1], 'fixed', 2.6), axis3([h.a3[0], h.a3[1], 1], [0, 0, 1], 'accent', 2.6),
      t3([h.a3[0], h.a3[1], 2.4], 'axis 3 (home)', 'accent'),
      hudT(SCV, -0.75, 0.85, `θ₁ = ${dg(t1)}`, 'accent'), hudT(SCV, -0.75, 0.68, `θ₂ = ${dg(t2)}`, 'accent'),
    ], SCV);
  },
  widget: () => ({ k: 'point3', start: [SC.l1 + SC.l2, 0, 0] }),
  truth: ({ t1, t2 }) => { const a = scara(t1, t2).a3; return [a[0], a[1], 0]; },
  tolerance: 0.25,
  reveal: ({ t1, t2 }) => { const s = scara(t1, t2); return [{ k: 'arm3', joints: s.joints, role: 'truth', width: 0.05 }, axis3([s.a3[0], s.a3[1], 1], [0, 0, 1], 'truth', 2.6), { k: 'point3', at: [s.a3[0], s.a3[1], 0], role: 'truth', size: 0.08, label: 'axis 3' }]; },
  hints: ({ t1, t2 }) => {
    const h = scara(0, 0).a3, m = scara(t1, 0), s = scara(t1, t2);
    return [
      [ring3([h[0], h[1], 0], 0.25)],
      [note3([0, 0, 2.3], 'stays vertical; moves')],
      [{ k: 'point3', at: [m.a3[0], m.a3[1], 0], role: 'hint', size: 0.07, label: 'after θ₁' }, { k: 'path3', role: 'hint', pts: circle3([0, 0, 0], [0, 0, 1], [h[0], h[1], 0], 0, t1, 16) }],
      [{ k: 'path3', role: 'hint', pts: circle3([s.a2[0], s.a2[1], 0], [0, 0, 1], [m.a3[0] - s.a2[0], m.a3[1] - s.a2[1], 0], 0, t2, 16) }],
    ];
  },
  misconceptions: [
    { test: (p, { t1 }) => { const m = scara(t1, 0).a3; return d3(p, [m[0], m[1], 0]) < 0.25; }, hint: () => [note3([0, 0, 2.8], 'θ₂ turns it too')] },
    { test: (p, { t2 }) => { const m = scara(0, t2).a3; return d3(p, [m[0], m[1], 0]) < 0.25; }, hint: () => [note3([0, 0, 2.8], 'θ₁ carries everything')] },
  ],
});

const scCol2 = defineProbe<{ t1: number; l1: number; t2: number }, V2>({
  id: 'jacobian.scara-jacobian/column2-linear', concept: 'jacobian.scara-jacobian', pattern: 'place-vector', prompt: 'Draw column 2’s linear part v₂.', difficulty: 3,
  generate: (r) => ({ t1: r.pick([0, 30, 60, 90, 120, 180, -45, -90]), l1: r.pick([1, 1.5, 2]), t2: r.pick([45, -60, 90]) }),
  scene: ({ t1, l1, t2 }) => {
    const q2 = mulP(u(t1), l1), a3 = addP(q2, mulP(u(t1 + t2), 0.9));
    return scene2([-3, -3, 3, 3], grid(0.5), seg([-3, 0], [3, 0], 'fixed', 1), seg([0, -3], [0, 3], 'fixed', 1), arm([[0, 0], q2, a3], 'given', { opacity: 0.8 }),
      dotAx(q2, 'accent', 26), txt(addP(q2, [0.45, 0.4]), 'axis 2', 'accent', 14), txt([-2, 2.6], 'top view', 'fixed', 15), txt([1.6, -2.3], 'v₂ = −ω × q₂', 'given', 17), txt([1.6, -2.75], `ℓ₁ = ${l1}, θ₁ = ${t1}°`, 'given', 14));
  },
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.3, 1.2], snap: 0.1 }),
  truth: ({ t1, l1 }) => { const q = mulP(u(t1), l1); return clP([q[1], -q[0]]); },
  tolerance: 0.2,
  reveal: ({ t1, l1 }) => { const q = mulP(u(t1), l1); return [truthArrow([0, 0], [q[1], -q[0]], 'v₂'), circ(q, l1, 'truth', true)]; },
  hints: ({ t1, l1 }) => {
    const q = mulP(u(t1), l1);
    return [
      [ring(q, 0.4)],
      [note([-1.8, -2.3], 'origin circles it', 15)],
      [arr([0, 0], q, 'hint', 'q₂')],
      [circ(q, l1, 'hint', true), ...curl(q, l1, angOf(mulP(q, -1)) - 15, angOf(mulP(q, -1)) + 15, 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { t1, l1 }) => { const q = mulP(u(t1), l1); return dst(p, [-q[1], q[0]]) < 0.2; }, hint: () => [note([-1.8, -2.8], 'minus ω × q', 15)] },
    { test: (p, { t1, l1 }) => dst(p, mulP(u(t1), l1)) < 0.2, hint: () => [note([-1.8, -2.8], 'turn q by 90°', 15)] },
  ],
});

const ROWS = ['vx', 'vy', 'vz', 'ωx', 'ωy', 'ωz'];
const OBAX: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
function rowIcon(k: number): Scene2 {
  const ax = OBAX[k % 3]!, e1 = OBAX[(k + 1) % 3]!, e2 = OBAX[(k + 2) % 3]!;
  const els: El2[] = OBAX.map((a, i) => arr([0, 0], ob(sc3(a, 1.3)), 'fixed', 'xyz'[i], 1.5));
  if (k < 3) els.push(arr([0, 0], ob(sc3(ax, 1.3)), 'accent', undefined, 4));
  else {
    const pts = Array.from({ length: 14 }, (_, i) => { const a = (i / 13) * 1.6 * Math.PI; return ob(ad3(sc3(ax, 0.9), ad3(sc3(e1, 0.35 * Math.cos(a)), sc3(e2, 0.35 * Math.sin(a))))); });
    els.push(seg([0, 0], ob(sc3(ax, 1.3)), 'accent', 3), { k: 'polyline', pts: pts.slice(0, -1), role: 'accent', width: 2.5 }, arr(pts[pts.length - 2]!, pts[pts.length - 1]!, 'accent', undefined, 2.5));
  }
  els.push(txt([-1.2, 1.5], `${ROWS[k]} row`, 'accent', 24));
  return card([-2.2, -1.2, 2, 1.9], ...els);
}
const scRows = defineProbe<{ t1: number; t2: number; rows: number[] }, number[]>({
  id: 'jacobian.scara-jacobian/zero-rows', concept: 'jacobian.scara-jacobian', pattern: 'pick-picture', prompt: 'Pick every always-zero row of Jˢ.', difficulty: 3,
  generate: (r) => ({ t1: r.pick([30, 60, -30]), t2: r.pick([60, -60, 90]), rows: r.shuffle([3, 4, ...r.shuffle([0, 1, 2, 5]).slice(0, 2)]) }),
  scene: ({ t1, t2 }) => {
    const s = scara(t1, t2);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, { k: 'arm3', joints: s.joints, role: 'given', width: 0.07 },
      axis3([0, 0, 1], [0, 0, 1], 'accent', 2.6, '1'), axis3([s.a2[0], s.a2[1], 1], [0, 0, 1], 'accent', 2.6, '2'), axis3([s.a3[0], s.a3[1], 1], [0, 0, 1], 'accent', 2.6, '3'),
      { k: 'arrow3', from: [s.a3[0] + 0.25, s.a3[1], 0.3], to: [s.a3[0] + 0.25, s.a3[1], 0.9], role: 'accent', label: 'slide 4' },
      hudT(SCV, -0.7, 0.85, 'Jˢ: 6 rows', 'given'),
    ], SCV);
  },
  widget: ({ rows }) => ({ k: 'pick', options: rows.map(rowIcon) }),
  truth: ({ rows }) => rows.map((k, i) => (k === 3 || k === 4 ? i : -1)).filter((i) => i >= 0),
  reveal: () => [hudT(SCV, 0.2, -0.75, 'ω = ẑ or 0', 'truth')],
  hints: ({ t1, t2 }) => {
    const s = scara(t1, t2);
    return [
      [ring3([s.a2[0], s.a2[1], 2.1], 0.3), note3([s.a2[0], s.a2[1], 2.6], 'all hinges vertical')],
      [note3([0, 0, 3.0], 'each ω: ẑ or 0')],
      [hudT(SCV, 0.3, 0.85, 'slide: ω = 0', 'hint')],
      [hudT(SCV, 0.3, 0.68, 'ω only along z', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { rows }) => p.some((i) => rows[i] === 5), hint: () => [hudT(SCV, 0.3, -0.6, 'hinges spin about z', 'hint')] },
    { test: (p, { rows }) => p.some((i) => rows[i]! < 3), hint: () => [hudT(SCV, 0.3, -0.6, 'hinges move points', 'hint')] },
  ],
});
P.push(scAxes, scCol2, scRows);

// ═════════════ 9. sliding-elbow arm ═════════════
const RW_S: V3 = [0, 0, 1.0];
const RWV = cam(6.5, [0, 0, 0.9], -0.6, 0.45);
const rwDir = (t1: number, t2: number): V3 => [Math.cos(t2 * D) * Math.cos(t1 * D), Math.cos(t2 * D) * Math.sin(t1 * D), Math.sin(t2 * D)];
/** Unit vector from the scene toward the RWV camera: arrows nearly along it are drawn as stubs. */
const RW_C: V3 = [Math.cos(RWV.pitch) * Math.cos(RWV.yaw), Math.cos(RWV.pitch) * Math.sin(RWV.yaw), Math.sin(RWV.pitch)];
const dot3 = (a: readonly number[], b: readonly number[]) => a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]!;
/** Depth cues for a point x: its floor shadow from the yaw axis foot and a dashed drop to the floor. */
const rwShadow = (x: V3, role: El3['role']): El3[] => [
  { k: 'segment3', a: [0, 0, 0], b: [x[0], x[1], 0], role, width: 2 },
  { k: 'axis3', point: [x[0], x[1], x[2] / 2], dir: [0, 0, 1], length: Math.abs(x[2]), role },
];
const rwSlide = defineProbe<{ t1: number; t2: number }, V3>({
  id: 'jacobian.rrp-wrist-jacobian/slide-direction', concept: 'jacobian.rrp-wrist-jacobian', pattern: 'place-point', prompt: 'Where does the slide arrow point now?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const t1 = r.pick([45, 90, 135, -45, -90, -135, 180]), t2 = r.pick([30, 45, 60, -30]);
      if (Math.abs(dot3(rwDir(t1, t2), RW_C)) <= 0.75) return { t1, t2 };
    }
  },
  scene: ({ t1, t2 }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'arm3', joints: [[0, 0, 0], RW_S, ad3(RW_S, [1.6, 0, 0])], role: 'fixed', width: 0.07, opacity: 0.5 },
    { k: 'arrow3', from: RW_S, to: ad3(RW_S, [1.5, 0, 0]), role: 'accent', label: 'slide (home)' },
    axis3([0, 0, 0.5], [0, 0, 1], 'fixed', 2.4), axis3(RW_S, [0, 1, 0], 'fixed', 1.6),
    hudT(RWV, -0.75, 0.85, `yaw θ₁ = ${dg(t1)}`, 'accent'), hudT(RWV, -0.75, 0.68, `lift θ₂ = ${dg(t2)}`, 'accent'),
  ], RWV),
  widget: () => ({ k: 'point3', start: ad3(RW_S, [0, 0, 1.2]) }),
  live: (_i, p) => [{ k: 'arrow3', from: RW_S, to: p, role: 'pred' }],
  truth: ({ t1, t2 }) => cl3(ad3(RW_S, sc3(rwDir(t1, t2), 1.5))),
  tolerance: 0.3,
  reveal: ({ t1, t2 }) => { const x = cl3(ad3(RW_S, sc3(rwDir(t1, t2), 1.5))); return [{ k: 'arrow3', from: RW_S, to: x, role: 'truth', label: 'slide now' }, ...rwShadow(x, 'truth')]; },
  hints: ({ t1, t2 }) => {
    const y = cl3(ad3(RW_S, sc3(rwDir(t1, 0), 1.5)));
    return [
      [ring3(RW_S, 0.25)],
      [note3([0, 0, 2.6], 'shoulders carry slide')],
      [{ k: 'point3', at: y, role: 'hint', size: 0.07, label: 'after yaw' }, ...rwShadow(y, 'hint')],
      [{ k: 'path3', role: 'hint', pts: Array.from({ length: 13 }, (_, i) => cl3(ad3(RW_S, sc3(rwDir(t1, (t2 * i) / 12), 1.5)))) }],
    ];
  },
  misconceptions: [{ test: (p, { t1 }) => d3(p, ad3(RW_S, sc3(rwDir(t1, 0), 1.5))) < 0.3, hint: () => [note3([0, 0, 3.0], 'lift tilts it')] }],
});

const RW_O: V2 = [0, 1.2];
const rwWrist = defineProbe<{ b: number; d: number; tau: number; dl: number }, V2>({
  id: 'jacobian.rrp-wrist-jacobian/wrist-center', concept: 'jacobian.rrp-wrist-jacobian', pattern: 'place-point', prompt: 'Slide extends. Where is the wrist centre?', difficulty: 2,
  promptFor: ({ dl }) => (dl < 0 ? 'Slide retracts. Where is the wrist centre?' : 'Slide extends. Where is the wrist centre?'),
  generate: (r) => ({ b: r.pick([15, 30, 45, -10]), d: r.pick([2, 2.5]), tau: r.pick([-50, 50, -70]), dl: r.pick([0.5, 1, -0.5, -1]) }),
  scene: ({ b, d, tau, dl }) => {
    const S = RW_O, e = u(b), W = addP(S, mulP(e, d)), T = addP(W, mulP(u(b + tau), 0.9)), nn = mulP(u(b + 90), 0.12);
    return scene2([-1.5, -0.6, 6.5, 5],
      rect(-0.25, 0, 0.25, 1.2, 'fixed', true), seg([-1.5, 0], [6.5, 0], 'fixed', 2), dotAx(S, 'given', 18),
      seg(addP(S, mulP(e, -0.4)), addP(S, mulP(e, 4.2)), 'fixed', 1, true),
      ...[1, 2, 3, 4, 5, 6, 7, 8].map((k) => { const c = addP(S, mulP(e, 0.5 * k)); return seg(addP(c, nn), subP(c, nn), 'fixed', k % 2 ? 1 : 2); }),
      seg(S, addP(S, mulP(e, 1.3)), 'given', 12), seg(addP(S, mulP(e, 0.9)), W, 'given', 6), seg(W, T, 'given', 5), pt(T, 'given', 'tool tip', 5),
      seg(addP(W, mulP(e, -0.7)), addP(W, mulP(e, 0.7)), 'accent', 1.5, true), seg(addP(W, mulP(u(b + 90), -0.7)), addP(W, mulP(u(b + 90), 0.7)), 'accent', 1.5, true), dotAx(W, 'accent', 18),
      txt([2.5, 4.6], `slide ${dl > 0 ? '+' : ''}${n(dl)}`, 'accent', 24), txt([2.5, 4.0], 'wrist axes', 'accent', 14), txt([5.3, 4.0], 'ticks: 0.5', 'fixed', 13));
  },
  widget: () => ({ k: 'point', start: [5.6, 0.6], snap: 0.1 }),
  truth: ({ b, d, dl }) => clP(addP(RW_O, mulP(u(b), d + dl))),
  tolerance: 0.2,
  reveal: ({ b, d, tau, dl }) => {
    const e = u(b), W2 = addP(RW_O, mulP(e, d + dl)), T2 = addP(W2, mulP(u(b + tau), 0.9));
    return [seg(RW_O, W2, 'truth', 4), seg(W2, T2, 'truth', 3), seg(addP(W2, mulP(e, -0.7)), addP(W2, mulP(e, 0.7)), 'truth', 1.5, true),
      seg(addP(W2, mulP(u(b + 90), -0.7)), addP(W2, mulP(u(b + 90), 0.7)), 'truth', 1.5, true), truthPoint(W2, 'wrist centre')];
  },
  hints: ({ b, d, dl }) => {
    const W = addP(RW_O, mulP(u(b), d));
    return [
      [ring(W, 0.4), note(addP(W, [0, -0.7]), 'axes meet here', 14)],
      [nudge(W, addP(W, mulP(u(b), dl > 0 ? 0.6 : -0.6)), dl > 0 ? 'out along arm' : 'back along arm')],
      [seg(addP(RW_O, mulP(u(b), -0.5)), addP(RW_O, mulP(u(b), d + 1.6)), 'hint', 1.5, true)],
      [1, 2].flatMap((k) => [mark(addP(W, mulP(u(b), 0.5 * k)), `+${n(0.5 * k)}`), mark(addP(W, mulP(u(b), -0.5 * k)), `−${n(0.5 * k)}`)]),
    ];
  },
  misconceptions: [
    { test: (p, { b, d, tau, dl }) => { const W = addP(RW_O, mulP(u(b), d)); return dst(p, addP(addP(W, mulP(u(b + tau), 0.9)), mulP(u(b), dl))) < 0.25; }, hint: () => [note([4.5, 3.3], 'centre, not tip', 15)] },
    { test: (p, { b, d, dl }) => dst(p, addP(RW_O, mulP(u(b), d - dl))) < 0.2, hint: () => [note([4.5, 3.3], 'check the sign', 15)] },
  ],
});

// Wrist axes after the shoulders turn (arm home along +x; yaw θ₁ about z; lift θ₂ about −y, up is +;
// wrist axis 4 home = z, axis 5 home = −y turned by θ₄ about axis 4). ω′ = R_z(θ₁) R_y(−θ₂) [R_z(θ₄)] ω(0).
const RW_LEN = 1.6, RW_AX = 1.2;
type RwA = { t1: number; t2: number; k: 4 | 5; t4: number };
const rwRot = (t1: number, t2: number) => mul(rotZ(t1 * D), rotY(-t2 * D));
const rwHome = ({ k, t4 }: RwA): V3 => (k === 4 ? [0, 0, 1] : cl3(mulV(rotZ(t4 * D), [0, -1, 0])));
function rwAxGeo(i: RwA) {
  const d = rwDir(i.t1, i.t2), W = cl3(ad3(RW_S, sc3(d, RW_LEN))), h = rwHome(i), pre = cl3(mulV(rotZ(i.t1 * D), h)), lift = cl3(mulV(rotZ(i.t1 * D), [0, -1, 0]));
  const w = cl3(mulV(rwRot(i.t1, i.t2), h)), back = cl3(mulV(rodrigues(lift, -i.t2 * D), pre));
  return { d, W, h, pre, lift, w, back, tip: cl3(ad3(W, sc3(w, RW_AX))), Wh: ad3(RW_S, [RW_LEN, 0, 0]) as V3 };
}
const rwAxis = defineProbe<RwA, V3>({
  id: 'jacobian.rrp-wrist-jacobian/wrist-axis', concept: 'jacobian.rrp-wrist-jacobian', pattern: 'place-point', prompt: 'Where does this wrist axis point now?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: RwA = { t1: r.pick([45, 90, 135, -45, -90, -135, 180]), t2: r.pick([30, 45, 60, -30]), k: r.pick([4, 4, 5] as const), t4: r.pick([45, 90, -45, -90, 135]) };
      const g = rwAxGeo(i);
      if (Math.abs(dot3(g.w, RW_C)) > 0.8 || Math.abs(dot3(g.d, RW_C)) > 0.8) continue;
      // the "wrist only" and "lift reversed" answers must sit away from the truth
      if (d3(g.tip, ad3(g.W, sc3(g.h, RW_AX))) < 0.5 || d3(g.tip, ad3(g.W, sc3(g.back, RW_AX))) < 0.5) continue;
      return i;
    }
  },
  scene: (i) => {
    const g = rwAxGeo(i);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, axis3([0, 0, 0.5], [0, 0, 1], 'fixed', 2.4),
      { k: 'arm3', joints: [[0, 0, 0], RW_S, g.Wh], role: 'fixed', width: 0.05, opacity: 0.35 },
      { k: 'arrow3', from: g.Wh, to: ad3(g.Wh, sc3(g.h, RW_AX * 0.8)), role: 'fixed', label: `axis ${i.k} home` },
      { k: 'arm3', joints: [[0, 0, 0], RW_S, g.W], role: 'given', width: 0.07 },
      { k: 'point3', at: g.W, role: 'given', size: 0.08, label: 'wrist' },
      hudT(RWV, -0.75, 0.85, `yaw θ₁ = ${dg(i.t1)}`, 'accent'), hudT(RWV, -0.75, 0.68, `lift θ₂ = ${dg(i.t2)}`, 'accent'),
      i.k === 5 && hudT(RWV, -0.75, 0.51, `wrist θ₄ = ${dg(i.t4)}`, 'accent'), hudT(RWV, 0.45, 0.85, `place ω${i.k === 4 ? '₄' : '₅'}′ tip`, 'given'),
    ], RWV);
  },
  widget: (i) => { const g = rwAxGeo(i); return { k: 'point3', start: cl3(ad3(g.W, sc3(g.h, RW_AX))) }; },
  live: (i, p) => [{ k: 'arrow3', from: rwAxGeo(i).W, to: p, role: 'pred' }],
  truth: (i) => rwAxGeo(i).tip,
  tolerance: 0.3,
  reveal: (i) => { const g = rwAxGeo(i); return [{ k: 'arrow3', from: g.W, to: g.tip, role: 'truth', label: `ω${i.k === 4 ? '₄' : '₅'}′` }, axis3(g.W, g.lift, 'truth', 1.6)]; },
  hints: (i) => {
    const g = rwAxGeo(i);
    return [
      [ring3(g.W, 0.25)],
      [hudT(RWV, 0.45, 0.68, 'shoulders carry it', 'hint')],
      [{ k: 'arrow3', from: g.W, to: ad3(g.W, sc3(g.pre, RW_AX)), role: 'hint', label: 'before lift' }, axis3(g.W, g.lift, 'hint', 1.8, 'lift axis')],
      [{ k: 'path3', role: 'hint', pts: Array.from({ length: 10 }, (_, s) => cl3(ad3(g.W, sc3(mulV(rodrigues(g.lift, (i.t2 * D * 0.6 * s) / 9), g.pre), RW_AX)))) }],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const g = rwAxGeo(i); return d3(p, ad3(g.W, sc3(g.h, RW_AX))) < 0.3 || d3(p, ad3(g.W, sc3(g.pre, RW_AX))) < 0.3; }, hint: () => [hudT(RWV, 0.45, -0.7, 'shoulders turn it too', 'hint')] },
    { test: (p, i) => { const g = rwAxGeo(i); return d3(p, ad3(g.W, sc3(g.back, RW_AX))) < 0.3; }, hint: () => [hudT(RWV, 0.45, -0.7, 'check the lift sense', 'hint')] },
  ],
});

// A whole wrist column (−ω′ × q_w, ω′): ω′ from the turned arm, q_w the moved wrist centre (not the shoulder).
type RwC = { t1: number; t2: number; l: number; k: 4 | 5 | 6; opts: number[][]; answer: number };
const rwColGeo = ({ t1, t2, l, k }: { t1: number; t2: number; l: number; k: 4 | 5 | 6 }) => {
  const R = rwRot(t1, t2), h: V3 = k === 4 ? [0, 0, 1] : k === 5 ? [0, -1, 0] : [1, 0, 0], w = cl3(mulV(R, h)), q = cl3(ad3(RW_S, sc3(rwDir(t1, t2), l)));
  return { w, q, h, col: [...sc3(cross(w, q), -1), ...w].map(cl) };
};
const RWCV = cam(7, [0, 0, 1.1], -0.6, 0.45);
const rwCol = defineProbe<RwC, number>({
  id: 'jacobian.rrp-wrist-jacobian/wrist-column', concept: 'jacobian.rrp-wrist-jacobian', pattern: 'pick-picture', prompt: 'Pick this wrist joint’s column of Jˢ.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const b = { t1: r.pick([0, 90, 180, -90]), t2: r.pick([0, 0, 90]), l: r.pick([1, 2]), k: r.pick([4, 5, 6] as const) }, g = rwColGeo(b);
      const S = RW_S, hw = cl3(g.h);
      const cands = [[...cross(g.w, g.q), ...g.w], [...sc3(cross(g.w, S), -1), ...g.w], [...sc3(cross(hw, g.q), -1), ...hw], [...g.w, ...sc3(cross(g.w, g.q), -1)], [0, 0, 0, ...g.w]].map((c) => c.map(cl));
      const far = (a: number[], c: number[]) => a.some((x, j) => Math.abs(x - c[j]!) > 0.05);
      const wrong: number[][] = [];
      for (const c of cands) if (far(c, g.col) && wrong.every((w) => far(w, c))) wrong.push(c);
      if (wrong.length < 3) continue;
      const s = shuffled(r, g.col, wrong.slice(0, 3));
      return { ...b, opts: s.options, answer: s.answer };
    }
  },
  scene: (i) => {
    const g = rwColGeo(i), fmt = (v: readonly number[]) => `(${v.map((x) => n(x)).join(',')})`;
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, axis3([0, 0, 0.5], [0, 0, 1], 'fixed', 2.6),
      { k: 'arm3', joints: [[0, 0, 0], RW_S, g.q], role: 'given', width: 0.07 },
      { k: 'point3', at: RW_S, role: 'given', size: 0.06, label: 'S' }, { k: 'point3', at: g.q, role: 'given', size: 0.08, label: 'q_w' },
      { k: 'arrow3', from: g.q, to: ad3(g.q, sc3(g.w, 1.0)), role: 'accent', label: `ω${['₄', '₅', '₆'][i.k - 4]}′` },
      hudT(RWCV, -0.72, 0.85, `S = ${fmt(RW_S)}`, 'given'), hudT(RWCV, -0.72, 0.68, `q_w = ${fmt(g.q)}`, 'given'), hudT(RWCV, -0.72, 0.51, `ω′ = ${fmt(g.w)}`, 'accent'),
      hudT(RWCV, 0.45, 0.85, 'ξ = (v,ω)', 'given'),
    ], RWCV);
  },
  widget: ({ opts }) => ({ k: 'choice', tall: true, options: opts.map((c) => card([-2, -2.2, 2, 2.2], txt([-1.2, 0], 'ξ =', 'given', 18), mat([-0.4, 1.4], c.map((x) => [n(x)]), 'given', 22))) }),
  truth: ({ answer }) => answer,
  reveal: (i) => { const g = rwColGeo(i); return [{ k: 'segment3', a: [0, 0, 0], b: g.q, role: 'truth', width: 2 }, hudT(RWCV, 0.25, -0.7, 'v = −ω′×q_w', 'truth'), { k: 'arrow3', from: g.q, to: ad3(g.q, sc3(g.w, 1.0)), role: 'truth' }]; },
  hints: (i) => {
    const g = rwColGeo(i);
    return [
      [ring3(g.q, 0.25)],
      [hudT(RWCV, 0.45, 0.68, 'bottom: ω′ itself', 'hint')],
      [hudT(RWCV, 0.45, 0.51, 'top: −ω′×q_w', 'hint'), { k: 'segment3', a: [0, 0, 0], b: g.q, role: 'hint', width: 2 }],
      [hudT(RWCV, 0.45, 0.34, `v₁ = ${n(g.col[0]!)}`, 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const g = rwColGeo(i); return i.opts[p]!.slice(0, 3).every((x, j) => Math.abs(x + g.col[j]!) < 0.05) && i.opts[p]!.slice(3).every((x, j) => Math.abs(x - g.col[j + 3]!) < 0.05); }, hint: () => [hudT(RWCV, 0.45, -0.55, 'v = −ω′×q', 'hint')] },
    { test: (p, i) => { const c = i.opts[p]!, g = rwColGeo(i), v = sc3(cross(g.w, RW_S), -1); return c.slice(0, 3).every((x, j) => Math.abs(x - v[j]!) < 0.05) && c.slice(3).every((x, j) => Math.abs(x - g.w[j]!) < 0.05); }, hint: () => [hudT(RWCV, 0.45, -0.55, 'axis passes q_w', 'hint')] },
  ],
});

/** Side view of the slide arm with one joint highlighted (0 yaw, 1 lift, 2 slide, 3 wrist roll). */
function rwCard(j: number): Scene2 {
  const S: V2 = [0, 1.2], e = u(25), W = addP(S, mulP(e, 2.6)), T = addP(W, mulP(u(-20), 0.8));
  const base: El2[] = [rect(-0.2, 0, 0.2, 1.2, 'fixed', true), seg([-1.4, 0], [4.8, 0], 'fixed', 1.5), seg(S, addP(S, mulP(e, 1.4)), 'fixed', 10), seg(addP(S, mulP(e, 1.0)), W, 'fixed', 5), seg(W, T, 'fixed', 4)];
  const hl: El2[] = j === 0 ? [seg([0, -0.2], [0, 3.2], 'accent', 2, true), ...curl([0, 2.6], 0.5, 200, 340, 'accent')]
    : j === 1 ? [dotAx(S, 'accent', 26), ...curl(S, 0.6, 40, 150, 'accent')]
      : j === 2 ? dbl(addP(S, mulP(e, 1.2)), addP(S, mulP(e, 2.4)), 'accent')
        : [seg(addP(W, mulP(e, -0.8)), addP(W, mulP(e, 1.4)), 'accent', 2, true), ...curl(addP(W, mulP(e, 0.9)), 0.35, 120, 300, 'accent')];
  return card([-1.5, -0.6, 4.9, 3.6], ...base, ...hl, txt([3.6, 3.2], `col ${j + 1}`, 'accent', 22));
}
const rwZero = defineProbe<{ order: number[] }, number>({
  id: 'jacobian.rrp-wrist-jacobian/zero-angular', concept: 'jacobian.rrp-wrist-jacobian', pattern: 'pick-picture', prompt: 'Which column has zero angular part ω?', difficulty: 1,
  generate: (r) => ({ order: r.shuffle([0, 1, 2, 3]) }),
  scene: () => scene2([-1.5, -0.6, 6, 4.2], ...rwCard(2).els.filter((e) => e.role === 'fixed').map((e) => ({ ...e, role: 'given' as Role })), txt([4.6, 3.6], 'ξ = (v, ω)', 'given', 22),
    txt([4.6, 2.8], 'ω = 0 ?', 'accent', 22)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(rwCard) }),
  truth: ({ order }) => order.indexOf(2),
  reveal: () => [...dbl(addP([0, 1.2], mulP(u(25), 1.2)), addP([0, 1.2], mulP(u(25), 2.4)), 'truth', 'no turning')],
  hints: () => [[box([4.6, 2.8], 2.2, 0.7)], [note([4.6, 2.0], 'ω: how it turns', 15)], [note([4.6, 1.4], 'hinges all turn', 15)], [note([4.6, 0.8], 'which only moves?', 15)]],
  misconceptions: [{ test: (p, { order }) => order[p] === 3, hint: () => [note([4.6, 0.2], 'roll still turns', 15)] }],
});
P.push(rwSlide, rwWrist, rwZero, rwAxis, rwCol);

// ═════════════ 10. coordinate vs twist Jacobian ═════════════
type AjC = { L: number[]; q: number[]; k: number };
const ajGeo = ({ L, q, k }: AjC) => {
  const { pts, tip, head } = fk(L, q), j = pts[k - 1]!, c = clP(perpP(subP(tip, j))), ax = clP(subP(j, tip));
  return { pts, tip, head, j, c, ax, ...legV([...pts, ax, [0, 0], addP(tip, mulP(c, VS)), ...around([0, 0], 1.2), ...around(ax, 0.8)], 0.9, 5, 5.5, 4.4) };
};
const ajAxis = defineProbe<AjC, V2>({
  id: 'jacobian.analytic-jacobian/coordinate-column', concept: 'jacobian.analytic-jacobian', pattern: 'place-point', prompt: 'Read this column as a twist: where’s its axis?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: AjC = { L: r.pick([[2, 1.5], [1.8, 1.5], [2, 1.2]]), q: [r.pick([-30, 0, 30, 60]), r.sign() * r.pick([60, 90, 120])], k: r.pick([1, 1, 2]) };
      const g = ajGeo(i);
      if (lenP(g.ax) > 1 && dst(g.ax, g.j) > 1 && dst(g.ax, g.tip) > 1 && g.v[2] - g.v[0] < 14) return i;
    }
  },
  scene: (i) => {
    const { pts, tip, head, j, c, v, at } = ajGeo(i);
    return scene2(v, grid(1), arm(pts), fr(pose(tip, head), 'given', 'T', 0.7), fr(pose([0, 0], 0), 'fixed', 'S', 0.8), dotAx(j, 'given', 20), txt(addP(j, [0.55, -0.3]), `joint ${i.k}`, 'given', 13),
      arr(tip, addP(tip, mulP(c, VS)), 'accent', 'ṗ_T (½)', 3),
      txt(at(0.2), `col ${i.k}: ∂(x, y, φ)/∂θ`, 'accent', 15), mat([at(1)[0] - 0.8, at(1)[1] + 0.3], [[n(c[0], 1)], [n(c[1], 1)], [1]], 'accent', 22), txt([at(1)[0] + 0.9, at(2)[1]], 'ẋ, ẏ, φ̇', 'given', 14),
      txt(at(3.4), 'twist: (v, ω)', 'given', 15));
  },
  widget: (i) => { const { v } = ajGeo(i); return { k: 'point', start: [cl(v[2] - 0.7), cl(v[1] + 0.7)], snap: 0.1 }; },
  truth: (i) => ajGeo(i).ax,
  tolerance: 0.3,
  reveal: (i) => {
    const { j, c, ax } = ajGeo(i);
    return [arr([0, 0], mulP(c, VS), 'truth', 'v (½)', 2), seg([0, 0], ax, 'truth', 1, true), dotAx(ax, 'truth', 28), truthText(addP(ax, [0, -0.6]), 'read as twist', 14), dotAx(j, 'truth', 22), truthText(addP(j, [0, 0.6]), 'joint twist', 14)];
  },
  hints: (i) => {
    const { c, at } = ajGeo(i), d = unitP(perpP(c)), R = lenP(c);
    return [
      [ring([0, 0], 0.45)],
      [note(at(4.2), 'twist v: at S', 15)],
      [arr([0, 0], mulP(c, VS), 'hint', 'v (½)')],
      [seg(mulP(d, -R - 0.8), mulP(d, R + 0.8), 'hint', 1.5, true), circ([0, 0], R, 'hint', true)],
    ];
  },
  misconceptions: [
    { test: (p, i) => dst(p, ajGeo(i).j) < 0.3, hint: (i) => [note(ajGeo(i).at(5), 'that is the joint', 15)] },
    { test: (p, i) => dst(p, mulP(ajGeo(i).ax, -1)) < 0.3, hint: (i) => [note(ajGeo(i).at(5), 'v = −ω × q', 15)] },
    { test: (p, i) => dst(p, ajGeo(i).tip) < 0.3, hint: (i) => [note(ajGeo(i).at(5), 'twist v is at S', 15)] },
  ],
});

type AjT = { L: number[]; q: number[]; k: number };
const ajTipGeo = ({ L, q, k }: AjT) => {
  const { pts, tip } = fk(L, q), j = pts[k - 1]!, vk = clP(perpP(mulP(j, -1))), c = clP(perpP(subP(tip, j)));
  return { pts, tip, j, vk, c, ...legV([...pts, [0, 0], mulP(vk, VS), addP(tip, mulP(c, VS)), ...around(tip, 1.6), ...around([0, 0], 1)], 0.9, 5, 5.5, 4.2) };
};
const ajTip = defineProbe<AjT, V2>({
  id: 'jacobian.analytic-jacobian/tip-column', concept: 'jacobian.analytic-jacobian', pattern: 'place-vector', prompt: 'Draw this joint’s column of ∂p/∂θ.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: AjT = { L: r.pick([[1.6, 1.4, 1.0], [1.4, 1.4, 1.2]]), q: [r.pick([0, 20, 40, 60]), r.sign() * r.pick([50, 70, 90]), r.sign() * r.pick([40, 60])], k: r.pick([2, 3]) };
      const g = ajTipGeo(i);
      if (lenP(g.vk) > 0.8 && lenP(g.c) > 0.8 && dst(g.c, g.vk) > 0.8 && g.v[2] - g.v[0] < 14) return i;
    }
  },
  scene: (i) => {
    const { pts, tip, j, vk, v, at } = ajTipGeo(i);
    return scene2(v, grid(1), arm(pts), pt(tip, 'given', 'p', 6), fr(pose([0, 0], 0), 'fixed', 'S', 0.8), circ(j, 0.4, 'accent'), dotAx(j, 'accent', 20),
      arr([0, 0], mulP(vk, VS), 'accent', `v${'₁₂₃'[i.k - 1]} (½)`, 3),
      txt(at(0.2), 'top view', 'fixed', 15), txt(at(1.0), `Jˢ column ${i.k}`, 'accent', 16), txt(at(1.7), 'drawn: its v', 'given', 14));
  },
  widget: (i) => { const { tip } = ajTipGeo(i); return { k: 'vector', from: tip, start: clP(addP(tip, [0.6, -0.6])), snap: 0.1 }; },
  truth: (i) => { const { tip, c } = ajTipGeo(i); return clP(addP(tip, mulP(c, VS))); },
  tolerance: 0.3,
  reveal: (i) => { const { tip, j, c } = ajTipGeo(i); return [seg(j, tip, 'truth', 1, true), truthArrow(tip, addP(tip, mulP(c, VS)), '∂p/∂θ (½)')]; },
  hints: (i) => {
    const { tip, j, c, at } = ajTipGeo(i);
    return [
      [ring(j, 0.5), ring(tip, 0.4)],
      [note(at(2.6), 'velocity of p', 15)],
      [seg(j, tip, 'hint', 1.5, true)],
      [circ(j, dst(j, tip), 'hint', true), note(at(3.2), '⊥ to that line', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const { tip, vk } = ajTipGeo(i); return dst(p, addP(tip, mulP(vk, VS))) < 0.3; }, hint: (i) => [note(ajTipGeo(i).at(3.9), 'twist v is at S', 15)] },
    { test: (p, i) => { const { tip, c } = ajTipGeo(i); return dst(p, addP(tip, mulP(c, -VS))) < 0.3; }, hint: (i) => [note(ajTipGeo(i).at(3.9), 'turn counter-clockwise', 15)] },
  ],
});

const WC: V3 = [0, 0, 1.2];
const WV = cam(5, [0, 0, 1.0], -0.7, 0.35);
const xyzWrist = (a: number, b: number, c: number) => {
  const R1 = rotX(a * D), R2 = mul(R1, rotY(b * D)), R = mul(R2, rotZ(c * D));
  return { R, w: [[1, 0, 0], mulV(R1, [0, 1, 0]), mulV(R2, [0, 0, 1])].map(cl3) as V3[] };
};
const wristEls = (a: number, b: number, c: number, tool = true): El3[] => {
  const { R, w } = xyzWrist(a, b, c);
  return [
    { k: 'floor', size: 3, step: 0.5 }, { k: 'segment3', a: [0, 0, 0], b: ad3(WC, [0, 0, -0.25]), role: 'fixed', width: 4 },
    ...w.map((d, i) => axis3(WC, d, 'accent', 2.2, `${i + 1}`)),
    ...(tool ? [{ k: 'frame3', g: homog(R, WC), role: 'given', len: 0.7, label: 'tool' } as El3] : []),
  ];
};
const zyzBeta = (R: Mat) => Math.round(eulerZYZFromR(R)[1] / D);
/** The ZYZ chart's three rotation axes z, y′ = R_z(α)ŷ, z″ = R_z(α)R_y(β)ẑ: the columns of B. */
const chartAxes = (R: Mat): V3[] => { const [al, be] = eulerZYZFromR(R), Rz = rotZ(al); return [[0, 0, 1], mulV(Rz, [0, 1, 0]), mulV(mul(Rz, rotY(be)), [0, 0, 1])].map(cl3); };
const chartEls = (R: Mat, role: El3['role'] = 'given'): El3[] => chartAxes(R).map((d, i) => ({ k: 'arrow3', from: WC, to: ad3(WC, sc3(d, [1.0, 0.9, 1.35][i]!)), role, width: 3, label: ['z', 'y′', 'z″'][i] }));
const AJ_ST: [number, number][] = [[0, 0], [30, 90], [30, -30]];
const ajFlags = (st: number, c: number) => {
  const [a, b] = AJ_ST[st]!, { R, w } = xyzWrist(a, b, c);
  return { R, w, free: rank(transpose(w as unknown as number[][]), 1e-6) === 3, sing: rank(transpose(chartAxes(R) as unknown as number[][]), 1e-6) < 3 };
};
const ajLock = defineProbe<{ st: number; c: number; order: number[] }, number>({
  id: 'jacobian.analytic-jacobian/gimbal-lock', concept: 'jacobian.analytic-jacobian', pattern: 'pick-picture', prompt: 'Which is true at this pose?', difficulty: 3,
  generate: (r) => ({ st: r.pick([0, 1, 2]), c: r.pick([0, 30, 60, -45, 90]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ st, c }) => {
    const [a, b] = AJ_ST[st]!, { R } = ajFlags(st, c);
    return scene3([...wristEls(a, b, c, false), ...chartEls(R), hudT(WV, -0.7, 0.85, 'dashed: joints 1–3', 'accent'), hudT(WV, -0.7, 0.68, 'solid: chart axes', 'given'),
      hudT(WV, -0.7, 0.51, `ZYZ: β = ${zyzBeta(R)}°`, 'given'), hudT(WV, -0.7, 0.34, 'ω = B φ̇', 'given')], WV);
  },
  widget: ({ order }) => ({
    k: 'choice', options: order.map((o) => {
      const free = o < 2, sing = o % 2 === 0;
      return card([-2.2, -1.4, 2.2, 1.4], txt([-0.6, 0.55], 'arm: any turn', 'given', 17), txt([1.5, 0.55], free ? '✓' : '✗', free ? 'accent' : 'fixed', 28),
        txt([-0.6, -0.55], 'chart B: singular', 'given', 17), txt([1.5, -0.55], sing ? '✓' : '✗', sing ? 'accent' : 'fixed', 28));
    }),
  }),
  truth: ({ st, c, order }) => { const f = ajFlags(st, c); return order.indexOf((f.free ? 0 : 2) + (f.sing ? 0 : 1)); },
  reveal: ({ st, c }) => {
    const f = ajFlags(st, c);
    return [
      ...(f.sing ? [{ k: 'arrow3', from: WC, to: ad3(WC, [0, 0, 1.6]), role: 'truth', width: 4, label: 'z″ = z' } as El3] : []),
      ...(!f.free ? [axis3(WC, f.w[0]!, 'truth', 2.8, '1 = 3')] : []),
      hudT(WV, 0.15, -0.75, f.sing ? 'chart stuck only' : !f.free ? 'arm stuck only' : 'both fine', 'truth'),
    ];
  },
  hints: () => [
    [ring3(WC, 0.3)],
    [hudT(WV, 0.25, 0.85, 'singular: two coincide', 'hint')],
    [hudT(WV, 0.25, 0.68, 'compare 1 with 3', 'hint')],
    [hudT(WV, 0.25, 0.51, 'compare z with z″', 'hint')],
  ],
  misconceptions: [
    { test: (p, { st, c, order }) => ajFlags(st, c).free && order[p]! >= 2, hint: () => [hudT(WV, 0.25, -0.6, 'joint axes all differ', 'hint')] },
    { test: (p, { st, c, order }) => !ajFlags(st, c).free && order[p]! < 2, hint: () => [hudT(WV, 0.25, -0.6, 'axes 1 and 3 coincide', 'hint')] },
    { test: (p, { st, c, order }) => ajFlags(st, c).sing && order[p]! % 2 === 1, hint: () => [hudT(WV, 0.25, -0.6, 'z and z″ coincide', 'hint')] },
    { test: (p, { st, c, order }) => !ajFlags(st, c).sing && order[p]! % 2 === 0, hint: () => [hudT(WV, 0.25, -0.6, 'z, y′, z″ all differ', 'hint')] },
  ],
});

const ajRank = defineProbe<{ a: number; b: number; c: number; which: number }, number>({
  id: 'jacobian.analytic-jacobian/rank-each', concept: 'jacobian.analytic-jacobian', pattern: 'count', prompt: 'What is the rank of the named matrix?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick([0, 0, 1, 2]);
    const [a, b] = kind === 0 ? [0, 0] : kind === 1 ? [r.pick([30, 45]), r.pick([30, 45])] : [r.pick([0, 30]), 90];
    return { a, b, c: r.pick([0, 30, 60]), which: r.int(0, 1) };
  },
  scene: ({ a, b, c, which }) => {
    const { R } = xyzWrist(a, b, c);
    return scene3([...wristEls(a, b, c, which === 0), ...(which === 1 ? chartEls(R) : []), hudT(WV, -0.7, 0.85, which === 0 ? 'dashed: joints 1–3' : 'solid: B’s columns', 'given'),
      hudT(WV, -0.7, 0.68, which === 0 ? 'Jˢ: joint axes' : 'ω = B φ̇', 'given'), hudT(WV, 0.5, 0.85, which === 0 ? 'rank Jˢ ?' : 'rank B ?', 'accent')], WV);
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ a, b, c, which }) => {
    const { R, w } = xyzWrist(a, b, c);
    return rank(transpose((which === 0 ? w : chartAxes(R)) as unknown as number[][]), 1e-6);
  },
  reveal: ({ a, b, c, which }) => {
    const { R, w } = xyzWrist(a, b, c), lock = zyzBeta(R) === 0;
    if (which === 0) return [...(b === 90 ? [axis3(WC, w[0]!, 'truth', 2.8, '1 = 3')] : []), hudT(WV, 0.2, -0.75, b === 90 ? 'axes 1, 3 align' : 'three free axes', 'truth')];
    return [...(lock ? [{ k: 'arrow3', from: WC, to: ad3(WC, [0, 0, 1.6]), role: 'truth', width: 4, label: 'z″ = z' } as El3] : []), hudT(WV, 0.2, -0.75, lock ? 'two coincide' : 'three independent', 'truth')];
  },
  hints: ({ a, b, c, which }) => {
    const { R, w } = xyzWrist(a, b, c);
    return [
      [ring3(WC, 0.3)],
      [hudT(WV, 0.3, 0.68, which === 0 ? 'columns: joint axes' : 'columns: solid arrows', 'hint')],
      [hudT(WV, 0.3, 0.51, 'at most 3', 'hint')],
      [which === 0 ? nudge3(WC, ad3(WC, sc3(w[2]!, 0.9)), 'axis 3') : hudT(WV, 0.3, 0.34, zyzBeta(R) === 0 ? 'z″ on top of z' : 'three different axes', 'hint')],
    ];
  },
  misconceptions: [{ test: (v) => v === 6, hint: () => [hudT(WV, 0.3, -0.6, 'only 3 columns', 'hint')] }],
});
P.push(ajAxis, ajTip, ajLock, ajRank);

// ═════════════ 11. Jˢ ignores where T sits ═════════════
const TI_L = [1.8, 1.4];
const tiV = ({ q, s }: { q: number[]; s: number }) => { const { pts, tip, head } = fk(TI_L, q); return legV([...pts, addP(tip, mulP(u(head), s + 0.5)), ...around([0, 0], 1)], 0.9, 5, 5, 4.2); };
const tiWhich = defineProbe<{ q: number[]; w: number[]; s: number; opts: number[]; answer: number }, number>({
  id: 'jacobian.tool-independence/which-velocity', concept: 'jacobian.tool-independence', pattern: 'pick-picture', prompt: 'Tool frame shifts. Which velocity changes?', difficulty: 2,
  generate: (r) => { const order = r.shuffle([0, 1, 2, 3]); return { q: [r.pick([15, 30, 45]), r.sign() * r.pick([60, 90])], w: [r.pick([1, -1]), r.pick([1, 2, -1])], s: r.pick([0.8, 1.1]), opts: order, answer: order.indexOf(0) }; },
  scene: (i) => {
    const { q, w, s } = i, { pts, tip, head } = fk(TI_L, q), T2 = addP(tip, mulP(u(head), s)), { v, at } = tiV(i);
    return scene2(v, grid(1), arm(pts, 'given', { opacity: 0.6 }), seg(tip, addP(T2, mulP(u(head), 0.3)), 'fixed', 6), ...rateCurl(pts[0]!, w[0]!), ...rateCurl(pts[1]!, w[1]!),
      fr(pose(tip, head), 'given', 'T', 0.7), fr(pose(T2, head), 'accent', 'T′', 0.7, true), fr(pose([0, 0], 0), 'fixed', 'S', 0.8),
      txt(at(0.2), `θ̇ = (${w[0]}, ${w[1]})`, 'accent', 20), txt(at(1.1), 'T moves to T′', 'accent', 15));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => sameChangeCard('Vˢ', 'Vᵇ', SAME_CHANGE[o]![0], SAME_CHANGE[o]![1])) }),
  truth: ({ answer }) => answer,
  reveal: (i) => [truthText(tiV(i).at(5), 'only Vᵇ changes', 16)],
  hints: (i) => {
    const { tip, head } = fk(TI_L, i.q), { at } = tiV(i);
    return [[ring(addP(tip, mulP(u(head), i.s / 2)), 0.6)], [note(at(2), 'same body motion', 15)], [note(at(2.6), 'Vˢ: read at S', 15)], [note(at(3.2), 'Vᵇ: read at T', 15)]];
  },
  misconceptions: [{ test: (p, { opts }) => opts[p] === 1, hint: (i) => [note(tiV(i).at(3.9), 'S did not move', 15)] }],
});

const tiAxis = defineProbe<{ q: number[]; w: number[]; s: number }, V2>({
  id: 'jacobian.tool-independence/twist-axis-shift', concept: 'jacobian.tool-independence', pattern: 'place-point', prompt: 'Tool moved to T₂. Where is the axis?', difficulty: 2,
  generate: (r) => ({ q: [r.pick([0, 15, 30, 45]), r.sign() * r.pick([60, 90, 120])], w: r.pick([[1, 1], [1, 2], [2, 1], [1, 3]]), s: r.pick([0.9, 1.2]) }),
  scene: (i) => {
    const { q, w, s } = i, { pts, tip, head } = fk(TI_L, q), T2 = addP(tip, mulP(u(head), s)), c = mulP(pts[1]!, w[1]! / (w[0]! + w[1]!)), { v, at } = tiV(i);
    return scene2(v, grid(1), arm(pts, 'given', { opacity: 0.6 }), seg(tip, addP(T2, mulP(u(head), 0.3)), 'fixed', 6), ...rateCurl(pts[0]!, w[0]!), ...rateCurl(pts[1]!, w[1]!),
      fr(pose(tip, head), 'given', 'T₁', 0.7), fr(pose(T2, head), 'accent', 'T₂', 0.7), dotAx(c, 'given', 24), txt(addP(c, [0.4, -0.55]), 'axis for T₁', 'given', 14),
      txt(at(0.2), `θ̇ = (${w[0]}, ${w[1]})`, 'accent', 20));
  },
  widget: ({ q, s }) => { const { tip, head } = fk(TI_L, q); return { k: 'point', start: clP(addP(tip, mulP(u(head), s))), snap: 0.1 }; },
  truth: ({ q, w }) => clP(mulP(fk(TI_L, q).pts[1]!, w[1]! / (w[0]! + w[1]!))),
  tolerance: 0.25,
  reveal: (i) => [dotAx(mulP(fk(TI_L, i.q).pts[1]!, i.w[1]! / (i.w[0]! + i.w[1]!)), 'truth', 30), truthText(tiV(i).at(5), 'same axis', 18)],
  hints: (i) => {
    const { pts, tip, head } = fk(TI_L, i.q), c = mulP(pts[1]!, i.w[1]! / (i.w[0]! + i.w[1]!)), { at } = tiV(i);
    return [[ring(c, 0.45)], [note(at(1.4), 'same θ̇, same motion', 15)], [note(at(2), 'axis of motion', 15)], [mark(addP(tip, mulP(u(head), i.s)), 'T₂: a label')]];
  },
  misconceptions: [{ test: (p, { q, w, s }) => { const { pts, head } = fk(TI_L, q); return dst(p, addP(mulP(pts[1]!, w[1]! / (w[0]! + w[1]!)), mulP(u(head), s))) < 0.25; }, hint: (i) => [note(tiV(i).at(2.8), 'motion unchanged', 15)] }],
});

const tiCol = defineProbe<{ b: V2; q: number[]; d: number; opts: V2[]; answer: number }, number>({
  id: 'jacobian.tool-independence/column1-after-shift', concept: 'jacobian.tool-independence', pattern: 'pick-picture', prompt: 'Tool frame shifts. Pick column 1 of Jˢ.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const b = r.pick([[1, 0], [0, 1], [-1, 1], [1, -1], [2, 1], [-1, 0]] as V2[]), q = [r.pick([0, 30, 45]), r.sign() * r.pick([60, 90])], d = r.pick([1, 1.5]);
      const { head } = fk(TI_L, q, b), sh = mulP(u(head), d);
      const right: V2 = [b[1], -b[0]], wrong: V2[] = [clP([b[1] + sh[1], -(b[0] + sh[0])]), [-b[1], b[0]], clP([sh[1], -sh[0]])];
      const all = [right, ...wrong];
      if (!all.every((x, i) => all.every((y, j) => j <= i || dst(x, y) > 0.4))) continue;
      const s = shuffled(r, right, wrong);
      return { b, q, d, opts: s.options, answer: s.answer };
    }
  },
  scene: ({ b, q, d }) => {
    const { pts, tip, head } = fk(TI_L, q, b), T2 = addP(tip, mulP(u(head), d));
    return scene2([-3.5, -2.5, 6, 5], grid(1, 1), fr(pose([0, 0], 0), 'fixed', 'S', 0.8), arm(pts, 'given', { opacity: 0.6 }), seg(tip, addP(T2, mulP(u(head), 0.3)), 'fixed', 6),
      fr(pose(tip, head), 'given', 'T', 0.6), fr(pose(T2, head), 'accent', 'T′', 0.6, true), arr(addP(tip, [0, 0.35]), addP(T2, [0, 0.35]), 'accent', undefined, 2),
      txt([-2, 4.5], 'col 1 before', 'given', 15), mat([-2.8, 4.1], [[b[1]], [-b[0]], [1]], 'given', 20));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((v) => card([-2, -1.6, 2, 1.6], txt([-1.0, 0], 'col 1:', 'given', 15), mat([0.1, 1.1], [[v[0]], [v[1]], [1]], 'given', 22))) }),
  truth: ({ answer }) => answer,
  reveal: ({ b }) => [dotAx(b, 'truth', 30), truthText([3, -1.8], 'joint 1 never moved', 16)],
  hints: ({ b }) => [[ring(b, 0.45)], [note([3, -1.2], 'col 1 = joint 1 axis', 15)], [note([3, -1.8], 'does T enter it?', 15)], [note([3, -2.3], 'only S matters', 15)]],
  misconceptions: [{ test: (p, { opts, b }) => dst(opts[p]!, [b[1], -b[0]]) > 1e-6, hint: () => [note([3, 0.6], 'axis 1 unmoved', 15)] }],
});
P.push(tiWhich, tiAxis, tiCol);

// ═════════════ 12. joint torques from a tool wrench ═════════════
const EF_E: V2[] = [[1.5, 1], [1, 1.5], [2, 0.5], [-0.5, 2], [1, -1], [1.5, 2]];
const EF_D: V2[] = [[1.5, 0], [1, -1], [1.5, 1], [-1, 1], [0.5, -1.5], [2, 0.5], [1.5, -1]];
const efWeight = defineProbe<{ e: V2; p: V2; W: number; k: number }, number>({
  id: 'jacobian.end-effector-forces/hanging-weight', concept: 'jacobian.end-effector-forces', pattern: 'set-value', prompt: 'Set the joint torque that holds the weight.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const e = r.pick(EF_E), p = addP(e, r.pick(EF_D)), W = r.pick([1, 2, 3]), k = r.int(1, 2);
      const lever = k === 1 ? p[0] : p[0] - e[0];
      if (Math.abs(lever) > 0.2 && Math.abs(W * lever) <= 9.5 && inView(p, [-3, -3, 4.5, 4], 0.5)) return { e, p, W, k };
    }
  },
  scene: ({ e, p, W, k }) => {
    const j = k === 1 ? [0, 0] as V2 : e;
    return scene2([-3.5, -3.5, 5, 4.2], grid(0.5), arm([[0, 0], e, p]), seg(p, addP(p, [0, -0.9]), 'given', 1.5), rect(p[0] - 0.3, p[1] - 1.5, p[0] + 0.3, p[1] - 0.9, 'given', true),
      arr(addP(p, [0.55, -0.9]), addP(p, [0.55, -0.9 - 0.4 * W]), 'accent', `W = ${W}`, 3),
      circ(j, 0.4, 'accent'), txt([-1.8, 3.7], `τ${k === 1 ? '₁' : '₂'} = ?`, 'accent', 26), txt([-1.8, 3.0], 'ccw is +', 'given', 15));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ e, p, W, k }) => cl(W * (k === 1 ? p[0] : p[0] - e[0])),
  reveal: ({ e, p, W, k }) => {
    const j = k === 1 ? [0, 0] as V2 : e, t = W * (p[0] - j[0]), c = perpP(subP(p, j));
    return [seg(j, [p[0], j[1]], 'truth', 3), ...curl(j, 0.7, t > 0 ? 200 : 340, t > 0 ? 340 : 200, 'truth', `τ = ${n(t)}`),
      arr(p, addP(p, mulP(c, VS)), 'truth', 'c (½)', 1.5), seg(addP(p, mulP(c, VS)), [p[0], p[1] + c[1] * VS], 'truth', 1, true), truthText([-1.8, 1.1], 'τ = c·F', 16)];
  },
  hints: ({ e, p, W, k }) => {
    const j = k === 1 ? [0, 0] as V2 : e;
    return [
      [ring(j, 0.55), ring(p, 0.4)],
      [seg([p[0], p[1] + 2], [p[0], p[1] - 2.5], 'hint', 1.5, true), note([-1.8, 2.3], 'arm pushes up W', 15)],
      [seg(j, [p[0], j[1]], 'hint', 3), note([(j[0] + p[0]) / 2, j[1] - 0.4], 'lever', 14)],
      [note([-1.8, 1.7], `lever = ${n(Math.abs(p[0] - j[0]))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, { e, p, W, k }) => Math.abs(v + W * (k === 1 ? p[0] : p[0] - e[0])) < 0.3, hint: () => [note([-1.8, 1.1], 'motor lifts it', 15)] },
    { test: (v, { e, p, W, k }) => Math.abs(Math.abs(v) - W * dst(p, k === 1 ? [0, 0] : e)) < 0.3, hint: () => [note([-1.8, 1.1], 'horizontal lever only', 15)] },
  ],
});

const efWhich = defineProbe<{ e: V2; p: V2; dir: number; ans: number }, number>({
  id: 'jacobian.end-effector-forces/larger-torque', concept: 'jacobian.end-effector-forces', pattern: 'pick-picture', prompt: 'A sideways push: which joint feels more?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const e = r.pick([[1.5, 1.5], [1.5, -1], [2, 0], [1, 2.5], [2, -1.5], [1.5, 0]] as V2[]), p = addP(e, r.pick([[1.5, 1], [1, -1], [1.5, -0.5], [1, 1.5], [2, 0.5]] as V2[]));
      const t1 = Math.abs(p[1]), t2 = Math.abs(p[1] - e[1]);
      if (Math.abs(t1 - t2) > 1e-9 && Math.abs(t1 - t2) < 0.5) continue;
      if (Math.min(t1, t2) < 0.2 && Math.abs(t1 - t2) < 1e-9) continue;
      return { e, p, dir: r.sign(), ans: Math.abs(t1 - t2) < 1e-9 ? 2 : t1 > t2 ? 0 : 1 };
    }
  },
  scene: ({ e, p, dir }) => scene2([-3, -3.5, 5.5, 4.5], grid(0.5), arm([[0, 0], e, p]), arr(addP(p, [-dir * 1.4, 0]), p, 'accent', 'push', 3.5), txt([0, 1.2], '1', 'given', 15), txt(addP(e, [0.1, 0.5]), '2', 'given', 15)),
  widget: ({ e, p, dir }) => ({
    k: 'choice', options: [0, 1, 2].map((i) => card([-3, -3.5, 5.5, 4.5], arm([[0, 0], e, p], 'fixed', { opacity: 0.6 }), arr(addP(p, [-dir * 1.4, 0]), p, 'fixed', undefined, 2.5),
      ...(i === 2 ? [circ([0, 0], 0.5, 'accent'), circ(e, 0.5, 'accent'), txt([1.2, 3.6], 'equal', 'accent', 30)] : [circ(i === 0 ? [0, 0] : e, 0.6, 'accent'), txt([1.2, 3.6], `joint ${i + 1}`, 'accent', 30)]))),
  }),
  truth: ({ ans }) => ans,
  reveal: ({ e, p }) => [seg([0, 0], [0, p[1]], 'truth', 3), seg(e, [e[0], p[1]], 'truth', 3), truthText([-1.6, p[1] / 2], n(Math.abs(p[1])), 16), truthText([e[0] + 0.6, (e[1] + p[1]) / 2], n(Math.abs(p[1] - e[1])), 16)],
  hints: ({ e, p }) => [
    [ring(p, 0.45)],
    [seg([-3, p[1]], [5.5, p[1]], 'hint', 1.5, true), note([3.5, p[1] + 0.4], 'line of push', 14)],
    [note([3.5, -2.8], 'lever ⊥ push line', 15)],
    [seg([0, 0], [0, p[1]], 'hint', 3), seg(e, [e[0], p[1]], 'hint', 3)],
  ],
  misconceptions: [{ test: (k, { ans }) => ans !== 2 && k !== ans && k !== 2, hint: () => [note([3.5, -3.2], 'vertical distance counts', 15)] }],
});

const efZero = defineProbe<{ e: V2; p: V2 }, V2>({
  id: 'jacobian.end-effector-forces/zero-torque-push', concept: 'jacobian.end-effector-forces', pattern: 'place-vector', prompt: 'Aim the push so joint 1 feels nothing.', difficulty: 2,
  generate: (r) => { const e = r.pick([[1.5, 1.5], [2, 0.5], [1, 2], [2, -1]] as V2[]); return { e, p: addP(e, r.pick([[1.5, 0], [1, -1.5], [1, 1], [0.5, -2]] as V2[])) }; },
  scene: ({ e, p }) => scene2([-3, -3.5, 5.5, 4.5], grid(0.5), arm([[0, 0], e, p]), circ([0, 0], 0.45, 'accent'), txt([-1.6, 0.6], 'τ₁ = 0', 'accent', 20)),
  widget: ({ p }) => ({ k: 'vector', from: p, start: addP(p, rotP(mulP(unitP(mulP(p, -1)), 1.4), 90)), snap: 0.1 }),
  truth: ({ p }) => clP(addP(p, mulP(unitP(mulP(p, -1)), 1.5))),
  judge: (v, { p }) => {
    const d = subP(v, p), L = lenP(d);
    if (L < 0.5) return { ok: false, err: 10 };
    const e = lineDiff(angOf(d), angOf(p));
    return { ok: e <= 8, err: e };
  },
  reveal: ({ p }) => [...forceLine(p, mulP(p, -1), 1.5, 'truth', 'through joint 1', 7)],
  hints: ({ p }) => [
    [ring([0, 0], 0.55)],
    [note([3, -2.8], 'zero lever there', 15)],
    [note([3, -3.3], 'line through joint 1', 15)],
    [seg([0, 0], p, 'hint', 1.5, true)],
  ],
  misconceptions: [{ test: (v, { e, p }) => lineDiff(angOf(subP(v, p)), angOf(subP(p, e))) < 8, hint: () => [note([3, 3.8], 'that zeroes joint 2', 15)] }],
});
// τ_k = c_k · F: joint k's column (tip velocity at unit rate) dotted with the tip force.
const EF_F: V2[] = [[1, 0], [0, 1], [1, 1], [-1, 1], [2, -1], [1, -2], [-2, 0], [0, -2], [2, 1], [-1, -1]];
type EfD = { e: V2; p: V2; F: V2; k: number };
const efDotGeo = ({ e, p, F, k }: EfD) => {
  const j = k === 1 ? [0, 0] as V2 : e, c = clP(perpP(subP(p, j))), t = cl(dotP(c, F));
  return { j, c, t, ...legV([[0, 0], e, p, addP(p, mulP(c, VS)), addP(p, F), ...around(p, 1.4)], 0.8, 5, 5.5, 4.2) };
};
const efDot = defineProbe<EfD, number>({
  id: 'jacobian.end-effector-forces/column-dot-force', concept: 'jacobian.end-effector-forces', pattern: 'set-value', prompt: 'Set this joint’s torque for force F.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const e = r.pick(EF_E), p = addP(e, r.pick(EF_D)), F = r.pick(EF_F), k = r.int(1, 2), g = efDotGeo({ e, p, F, k });
      const lenProd = lenP(g.c) * lenP(F), crs = cr2(g.c, F);
      if (Math.abs(g.t) >= 0.5 && Math.abs(g.t) <= 9.5 && Math.abs(Math.abs(crs) - Math.abs(g.t)) > 0.6 && Math.abs(lenProd - Math.abs(g.t)) > 0.6 && g.v[2] - g.v[0] < 15) return { e, p, F, k };
    }
  },
  scene: (i) => {
    const { e, p, F, k } = i, { j, c, v, at } = efDotGeo(i);
    return scene2(v, grid(1), arm([[0, 0], e, p]), circ(j, 0.4, 'accent'), arr(p, addP(p, mulP(c, VS)), 'given', `c${k === 1 ? '₁' : '₂'} (½)`, 2.5), arr(p, addP(p, F), 'accent', 'F', 3.5),
      txt(at(0.2), `τ${k === 1 ? '₁' : '₂'} = ?`, 'accent', 24), txt(at(1.1), `c = (${n(c[0])}, ${n(c[1])})`, 'given', 15), txt(at(1.8), `F = (${n(F[0])}, ${n(F[1])})`, 'accent', 15),
      txt(at(2.5), 'c: tip velocity', 'given', 13), txt(at(3.0), 'at rate 1', 'given', 13));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => efDotGeo(i).t,
  reveal: (i) => {
    const { p, F } = i, { c, t, at } = efDotGeo(i), cu = unitP(c), foot = addP(p, mulP(cu, dotP(F, cu)));
    return [seg(addP(p, F), foot, 'truth', 1, true), seg(p, foot, 'truth', 5), truthText(at(5.2), `τ = c·F = ${n(t)}`, 16)];
  },
  hints: (i) => {
    const { p, F } = i, { j, c, at } = efDotGeo(i), cu = unitP(c), foot = addP(p, mulP(cu, dotP(F, cu)));
    return [
      [ring(j, 0.55), ring(p, 0.4)],
      [note(at(3.8), 'power: τ·1 = F·c', 15)],
      [seg(addP(p, mulP(cu, -2.5)), addP(p, mulP(cu, 2.5)), 'hint', 1.5, true), seg(addP(p, F), foot, 'hint', 1.5, true), seg(p, foot, 'hint', 4)],
      [note(at(4.5), `${n(c[0])}·${n(F[0])} + ${n(c[1])}·${n(F[1])}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, i) => Math.abs(v + efDotGeo(i).t) < 0.3, hint: (i) => [note(efDotGeo(i).at(5.2), 'check the sign', 15)] },
    { test: (v, i) => { const g = efDotGeo(i); return Math.abs(Math.abs(v) - Math.abs(cr2(g.c, i.F))) < 0.3; }, hint: (i) => [note(efDotGeo(i).at(5.2), 'dot, not cross', 15)] },
    { test: (v, i) => Math.abs(Math.abs(v) - lenP(efDotGeo(i).c) * lenP(i.F)) < 0.3, hint: (i) => [note(efDotGeo(i).at(5.2), 'only F’s part along c', 15)] },
  ],
});

// Power balance: θ̇·τ = V·F must hold for every θ̇. The learner places (τ₁, τ₂) in a τ-plane; live bars compare the powers for three test motions.
const EFP_T: V2 = [9, 0];
const EFP_TH: V2[] = [[1, 0], [0, 1], [1, 1]];
const EFP_ROW = (k: number) => -2.5 - 0.95 * k;
type EfP = { e: V2; p: V2; F: V2 };
const efPowGeo = ({ e, p, F }: EfP) => { const c1 = clP(perpP(p)), c2 = clP(perpP(subP(p, e))); return { c1, c2, tau: [cl(dotP(c1, F)), cl(dotP(c2, F))] as V2 }; };
const efPowBars = (tau: V2, th: V2, k: number, role: Role, dy: number): El2 => { const P0 = dotP(th, tau), y = EFP_ROW(k) + dy; return rect(0.4, y - 0.13, cl(0.4 + 0.35 * P0) === 0.4 ? 0.42 : cl(0.4 + 0.35 * P0), y + 0.13, role, true, 1); };
const efPow = defineProbe<EfP, V2>({
  id: 'jacobian.end-effector-forces/power-balance', concept: 'jacobian.end-effector-forces', pattern: 'place-point', prompt: 'Find torques matching power for every motion.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const e = r.pick(EF_E), p = addP(e, r.pick(EF_D)), F = r.pick(EF_F), { tau } = efPowGeo({ e, p, F });
      if (p[1] >= -0.8 && p[1] + F[1] >= -1.2 && p[1] <= 4 && p[0] + F[0] <= 5 && tau.every((t) => Math.abs(t) <= 3.5) && Math.abs(tau[0]) + Math.abs(tau[1]) >= 1 && tau[0] !== 0 && tau[1] !== 0) return { e, p, F };
    }
  },
  scene: ({ e, p, F }) => {
    const { tau } = efPowGeo({ e, p, F }), T = EFP_T;
    return scene2([-3.5, -5.6, 13.6, 4.8], grid(1), arm([[0, 0], e, p]), txt([0.05, -0.55], '1', 'given', 14), txt(addP(e, [0.1, -0.5]), '2', 'given', 14), arr(p, addP(p, F), 'accent', 'F', 3.5),
      rect(T[0] - 4, T[1] - 4, T[0] + 4, T[1] + 4, 'fixed', false, 2), seg([T[0] - 4, T[1]], [T[0] + 4, T[1]], 'given', 1.5), seg([T[0], T[1] - 4], [T[0], T[1] + 4], 'given', 1.5),
      txt([T[0] + 3.6, T[1] + 0.35], 'τ₁', 'given', 16), txt([T[0] + 0.4, T[1] + 3.6], 'τ₂', 'given', 16), txt([T[0] + 1, T[1] - 0.35], '1', 'given', 12),
      seg([0.4, -2.1], [0.4, EFP_ROW(2) - 0.35], 'given', 1.5), txt([-1.7, -2.0], 'θ̇', 'given', 15), txt([2.4, -2.0], 'tool V·F', 'accent', 14),
      ...EFP_TH.flatMap((th, k) => [txt([-1.7, EFP_ROW(k)], `(${th[0]}, ${th[1]})`, 'given', 14), efPowBars(tau, th, k, 'accent', 0.16)]),
      txt([2.4, EFP_ROW(2) - 0.6], 'joints θ̇·τ', 'pred', 14));
  },
  live: (_i, p) => { const tau: V2 = [p[0] - EFP_T[0], p[1] - EFP_T[1]]; return EFP_TH.map((th, k) => efPowBars(tau, th, k, 'pred', -0.16)); },
  widget: () => ({ k: 'point', start: EFP_T, snap: 0.5 }),
  truth: (i) => clP(addP(EFP_T, efPowGeo(i).tau)),
  tolerance: 0.3,
  reveal: (i) => { const { tau } = efPowGeo(i), at = addP(EFP_T, tau); return [truthPoint(at, `(${n(tau[0])}, ${n(tau[1])})`), truthText([EFP_T[0], -4.6], 'τ = Jᵀ F', 18)]; },
  hints: (i) => {
    const { c1, tau } = efPowGeo(i);
    return [
      [box([0.6, EFP_ROW(0)], 5.8, 0.75)],
      [note([EFP_T[0], 4.4], 'row 1: only τ₁', 15)],
      [arr(i.p, addP(i.p, mulP(c1, VS)), 'hint', 'c₁ (½)'), note([EFP_T[0], -4.6], 'τ₁ = c₁·F', 15)],
      [seg([EFP_T[0] + tau[0], EFP_T[1] - 4], [EFP_T[0] + tau[0], EFP_T[1] + 4], 'hint', 2, true), note([EFP_T[0] + tau[0], EFP_T[1] - 4.35], 'row 1 holds', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const { tau } = efPowGeo(i), d: V2 = [p[0] - EFP_T[0], p[1] - EFP_T[1]]; return (Math.abs(d[0] - tau[0]) < 0.3) !== (Math.abs(d[1] - tau[1]) < 0.3); }, hint: () => [note([EFP_T[0], 3.6], 'every row must match', 15)] },
    { test: (p, i) => dst(p, addP(EFP_T, i.F)) < 0.3, hint: () => [note([EFP_T[0], 3.6], 'τ is not F', 15)] },
  ],
});

// A wrench given in tool-frame components: turn it into the world before taking moments (Jᵇ pairs with Fᵇ).
type EfB = { e: V2; p: V2; h: number; fb: V2 };
const efBodyGeo = ({ p, h, fb }: EfB) => {
  const Fw = clP(rotP(fb, h)), t = cl(cr2(p, Fw)), mis = cl(cr2(p, fb));
  return { Fw, t, mis, ...legV([[0, 0], p, addP(p, Fw), ...around(p, 1.4), ...around([0, 0], 0.8)], 0.8, 5, 5.5, 4.2) };
};
const efBody = defineProbe<EfB, number>({
  id: 'jacobian.end-effector-forces/body-wrench', concept: 'jacobian.end-effector-forces', pattern: 'set-value', prompt: 'Force given in tool axes: set τ₁.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: EfB = { e: r.pick(EF_E), p: [0, 0], h: r.pick([90, 180, -90]), fb: r.pick([[1, 0], [0, 1], [1, 1], [2, -1], [-1, 2], [0, -2], [2, 0]] as V2[]) };
      i.p = addP(i.e, r.pick(EF_D));
      const g = efBodyGeo(i);
      if (Math.abs(g.t) >= 0.5 && Math.abs(g.t) <= 9.5 && Math.abs(g.t - g.mis) >= 1 && Math.abs(g.t + g.mis) >= 0.6 && g.v[2] - g.v[0] < 15) return i;
    }
  },
  scene: (i) => {
    const { e, p, h, fb } = i, { v, at } = efBodyGeo(i);
    return scene2(v, grid(1), arm([[0, 0], e, p]), fr(pose([0, 0], 0), 'fixed', 'S', 0.8), circ([0, 0], 0.4, 'accent'), fr(pose(p, h), 'accent', 'T', 0.9),
      txt(at(0.2), 'τ₁ = ?', 'accent', 24), txt(at(1.1), 'F in T axes:', 'accent', 15), txt(at(1.8), `(${n(fb[0])}, ${n(fb[1])})`, 'accent', 20), txt(at(2.6), 'ccw is +', 'given', 14));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => efBodyGeo(i).t,
  reveal: (i) => {
    const { p } = i, { Fw, t, at } = efBodyGeo(i), d = unitP(Fw), foot = addP(p, mulP(d, -dotP(p, d)));
    return [arr(p, addP(p, Fw), 'truth', 'F', 3), seg(addP(p, mulP(d, -7)), addP(p, mulP(d, 7)), 'truth', 1, true), seg([0, 0], foot, 'truth', 3), truthText(at(4.6), `τ₁ = ${n(t)}`, 18)];
  },
  hints: (i) => {
    const { p, h, fb } = i, { Fw, at } = efBodyGeo(i), a = addP(p, mulP(u(h), fb[0])), d = unitP(Fw), foot = addP(p, mulP(d, -dotP(p, d)));
    return [
      [ring(p, 0.5), note(at(3.2), 'T’s axes, not S’s', 14)],
      [arr(p, a, 'hint', `${n(fb[0])} x_T`), arr(a, addP(a, mulP(u(h + 90), fb[1])), 'hint', `${n(fb[1])} y_T`)],
      [arr(p, addP(p, Fw), 'hint', 'F'), seg(addP(p, mulP(d, -7)), addP(p, mulP(d, 7)), 'hint', 1.5, true)],
      [seg([0, 0], foot, 'hint', 3), note(addP(mulP(foot, 0.5), [0, -0.4]), `lever ${n(lenP(foot), 2)}`, 13)],
    ];
  },
  misconceptions: [
    { test: (v, i) => Math.abs(v - efBodyGeo(i).mis) < 0.3, hint: (i) => [note(efBodyGeo(i).at(3.9), 'components are in T', 15)] },
    { test: (v, i) => Math.abs(v + efBodyGeo(i).t) < 0.3, hint: (i) => [note(efBodyGeo(i).at(3.9), 'ccw is +', 15)] },
  ],
});
P.push(efWeight, efWhich, efZero, efDot, efPow, efBody);

// ═════════════ 13. resisting vs producing wrenches ═════════════
/** Tip forces on a one-joint arm: 0/1 along the tip path (tangent ±), 2/3 along the link (out / in). */
function raForce(phi: number, k: number): V2 {
  const t = u(phi + 90), rr = u(phi);
  return k === 0 ? t : k === 1 ? mulP(t, -1) : k === 2 ? rr : mulP(rr, -1);
}
const raPick = defineProbe<{ phi: number; ks: number[] }, number[]>({
  id: 'jacobian.resist-vs-apply/paint-applicable', concept: 'jacobian.resist-vs-apply', pattern: 'pick-picture', prompt: 'Pick every tip force this arm can apply.', difficulty: 2,
  generate: (r) => ({ phi: r.pick([20, 35, 50, 70]), ks: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ phi }) => { const T = mulP(u(phi), 2.5); return scene2([-2.5, -2, 4.5, 4], arm([[0, 0], T]), ...curl([0, 0], 0.6, phi + 20, phi + 140, 'accent', 'one motor'), txt([3, -1.4], 'one joint', 'given', 18)); },
  widget: ({ phi, ks }) => {
    const T = mulP(u(phi), 2.5);
    return { k: 'pick', options: ks.map((k) => card([-2.5, -2, 4.5, 4], arm([[0, 0], T], 'fixed', { opacity: 0.6 }), arr(T, addP(T, mulP(raForce(phi, k), 1.3)), 'accent', undefined, 4))) };
  },
  truth: ({ ks }) => ks.map((k, i) => (k < 2 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ phi }) => {
    const T = mulP(u(phi), 2.5);
    return [...dbl(addP(T, mulP(u(phi), -1.0)), addP(T, mulP(u(phi), 1.0)), 'fixed', 'bearing only'), ...dbl(addP(T, mulP(u(phi + 90), -1.2)), addP(T, mulP(u(phi + 90), 1.2)), 'truth', 'can apply')];
  },
  hints: ({ phi }) => {
    const T = mulP(u(phi), 2.5);
    return [
      [ring([0, 0], 0.5)],
      [note([3, -1.4], 'motor only turns', 15)],
      [{ k: 'arc', c: [0, 0], r: 2.5, a0: (phi - 30) * D, a1: (phi + 30) * D, role: 'hint' }, note(addP(T, [0.9, 0.5]), 'tip path', 14)],
      [seg(addP(T, mulP(u(phi + 90), -1.3)), addP(T, mulP(u(phi + 90), 1.3)), 'hint', 2, true)],
    ];
  },
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => ks[i] === 2 || ks[i] === 3), hint: () => [note([3, -1.9], 'bearing takes that', 15)] },
    { test: (p, { ks }) => ks.some((k, i) => k < 2 && !p.includes(i)), hint: () => [note([3, -1.9], 'motor pushes both ways', 15)] },
  ],
});

/**
 * Two-joint arm holding a tool with a rigid bracket that reaches X, on the line through both joints.
 * Every candidate force acts on the tool: 0 at X along that line (resisted only), 1 at p toward joint 1,
 * 2 at p along link 2, 3 at the bracket's end, parallel to the joint line but offset.
 */
const raGeo = (e: V2) => {
  const p = addP(e, rotP(mulP(unitP(e), 1.6), -70)), X = mulP(e, 1 + 0.8 / lenP(e)), nr = unitP(perpP(e)), Y = addP(X, mulP(nr, 0.5));
  const lines: [V2, V2][] = [[X, unitP(e)], [p, unitP(mulP(p, -1))], [p, unitP(subP(p, e))], [Y, unitP(e)]];
  const tool: El2[] = [poly([addP(p, [-0.5, -0.4]), addP(p, [0.9, -0.4]), addP(p, [0.9, 0.5]), addP(p, [-0.5, 0.5])], 'fixed', true, 1.5)];
  const bracket = (role: Role): El2 => ({ k: 'polyline', pts: [p, X, Y], closed: false, fill: false, role, width: 5 });
  return { p, X, Y, lines, tool, bracket };
};
const raResist = defineProbe<{ e: V2; order: number[] }, number>({
  id: 'jacobian.resist-vs-apply/resist-only', concept: 'jacobian.resist-vs-apply', pattern: 'pick-picture', prompt: 'Pick the push the arm can only resist.', difficulty: 3,
  generate: (r) => ({ e: r.pick([[1.6, 1.2], [1.8, 0.6], [1.2, 1.6]] as V2[]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ e }) => {
    const g = raGeo(e);
    return scene2([-2.5, -2.5, 5.5, 4], arm([[0, 0], e, g.p]), ...g.tool, g.bracket('given'), txt(addP(g.Y, [0.2, 0.45]), 'tool bracket', 'given', 13),
      txt([-1.2, 3.4], 'two joints', 'given', 16), txt([-1.2, 2.8], 'resist: τ = Jᵀ F', 'given', 15));
  },
  widget: ({ e, order }) => {
    const g = raGeo(e);
    return {
      k: 'choice', options: order.map((o) => {
        const [at, d] = g.lines[o]!;
        return card([-2.5, -2.5, 5.5, 4], arm([[0, 0], e, g.p], 'fixed', { opacity: 0.6 }), ...g.tool, g.bracket('fixed'), ...forceLine(at, d, 1.1, 'accent', undefined, 8));
      }),
    };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ e }) => { const g = raGeo(e); return [...forceLine(g.X, unitP(e), 1.1, 'truth', 'τ = 0, 0', 8)]; },
  hints: ({ e }) => [
    [ring([0, 0], 0.45), ring(e, 0.45)],
    [note([2.8, -1.6], 'τ = push × lever', 15)],
    [note([2.8, -2.1], 'both levers zero?', 15)],
    [mark([0, 0]), mark(e), seg(mulP(e, -0.6), mulP(e, 1.25), 'hint', 1.5, true)],
  ],
  misconceptions: [
    { test: (k, { order }) => order[k] === 1, hint: () => [note([2.8, 3.4], 'joint 2 feels it', 15)] },
    { test: (k, { order }) => order[k] === 2, hint: () => [note([2.8, 3.4], 'joint 1 feels it', 15)] },
    { test: (k, { order }) => order[k] === 3, hint: () => [note([2.8, 3.4], 'parallel, but has levers', 15)] },
  ],
});

/** Distance from point c to the line through a with direction d. */
const lineDist = (c: V2, a: V2, d: V2) => Math.abs(cr2(unitP(d), subP(c, a)));

/** Oblique icon of a SCARA (arm along y). */
function scaraIcon(role: Role = 'given'): { els: El2[]; tool: V3 } {
  const J: V3[] = [[0, 0, 0], [0, 0, 1.3], [0, 1.3, 1.3], [0.6, 2.2, 1.3], [0.6, 2.2, 0.45]];
  const els: El2[] = [seg(ob([0, -0.5, 0]), ob([0, 3, 0]), 'fixed', 1), ...J.slice(1).map((p, i) => seg(ob(J[i]!), ob(p), role, i === 0 ? 9 : 6)), ...J.slice(1, 4).map((p) => pt(ob(p), 'fixed', undefined, 5))];
  return { els, tool: J[4]! };
}
// Robots: 0–2 = 1R/2R/3R planar (bent), 3 = SCARA, 4 = 4R planar (more motors than the plane's 3), 5 = 3R planar stretched (joints on one line).
const RA_L4 = [1.3, 1.1, 0.9, 0.7];
type RaC = { k: number; q: number[] };
const raPlanar = ({ k, q }: RaC) => {
  const L = k === 4 ? RA_L4 : [1.6, 1.3, 1.0].slice(0, k === 5 ? 3 : k + 1), qq = k === 5 ? [q[0]!, 0, 0] : q.slice(0, L.length);
  return { L, ...fk(L, qq) };
};
const raTruth = ({ k }: RaC) => (k === 3 ? 4 : k === 4 ? 3 : k === 5 ? 2 : k + 1);
const raCountV = (i: RaC) => legV([...raPlanar(i).pts, [0, -0.5], ...around([0, 0], 1.2)], 0.8, 5, 5.5, 4.4);
const raCount = defineProbe<RaC, number>({
  id: 'jacobian.resist-vs-apply/count-applicable', concept: 'jacobian.resist-vs-apply', pattern: 'count', prompt: 'How many independent wrenches can it apply?', difficulty: 2,
  generate: (r) => ({ k: r.pick([0, 1, 2, 3, 4, 4, 5, 5]), q: [r.pick([20, 40, 60]), r.sign() * r.pick([50, 80]), r.sign() * r.pick([40, 70]), r.sign() * r.pick([45, 60])] }),
  scene: (i) => {
    if (i.k === 3) { const s = scaraIcon(); return scene2([-1.5, -1, 4, 3.4], ...s.els, txt([2.8, 3.0], 'SCARA', 'accent', 20), txt([2.8, 2.4], '3 hinges + slide', 'given', 14), txt([-0.6, 3.0], 'space: 6', 'given', 15)); }
    const { pts } = raPlanar(i), { v, at } = raCountV(i);
    return scene2(v, arm(pts), ...pts.slice(0, -1).map((p) => dotAx(p, 'accent', 16)), txt(at(0.2), 'flat arm', 'accent', 18), txt(at(0.9), 'plane: 3', 'given', 15), txt(at(1.5), `${pts.length - 1} motors`, 'given', 15));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: raTruth,
  reveal: (i) => {
    if (i.k === 3) return [truthText([1.2, -0.6], 'rank J = 4', 20)];
    const { pts } = raPlanar(i), { at } = raCountV(i), t = raTruth(i);
    return [...pts.slice(0, -1).map((p) => dotAx(p, 'truth', 16)), truthText(at(4.6), `rank J = ${t}`, 18),
      ...(i.k === 4 ? [truthText(at(5.3), 'min(4, 3)', 15)] : i.k === 5 ? [seg(mulP(pts[3]!, -0.15), mulP(pts[3]!, 1.1), 'truth', 1.5, true), truthText(addP(pts[2]!, [0.2, 0.6]), 'adds nothing', 13)] : [])];
  },
  hints: (i) => {
    if (i.k === 3) return [[ring(ob([0, 0, 1.3]), 0.35), ring(ob([0, 1.3, 1.3]), 0.35)], [note([2.8, 1.8], 'one per motor', 15)], [note([2.8, 1.2], 'rank J ≤ motors', 15)], [note([2.8, 0.6], 'count every joint', 15)]];
    const { pts } = raPlanar(i), { at } = raCountV(i);
    return [
      [...pts.slice(0, -1).map((p) => ring(p, 0.35))],
      [note(at(2.4), 'one per motor', 15)],
      [note(at(3.0), 'rank J ≤ motors', 15), note(at(3.6), 'and ≤ 3 in plane', 14)],
      i.k === 5 ? [seg(mulP(pts[3]!, -0.15), mulP(pts[3]!, 1.1), 'hint', 1.5, true), note(at(4.2), 'joints on a line', 14)]
        : [...pts.slice(0, -1).map((p, j) => mark(p, `${j + 1}`))],
    ];
  },
  misconceptions: [
    { test: (v, i) => i.k === 4 && v === 4, hint: (i) => [note(raCountV(i).at(4.2), 'plane allows only 3', 14)] },
    { test: (v, i) => i.k === 5 && v === 3, hint: (i) => [note(raCountV(i).at(4.2), 'line up: one repeats', 14)] },
    { test: (v, i) => v === (i.k === 3 ? 6 : 3) && i.k < 2, hint: (i) => [note(i.k === 3 ? [2.8, 0] : raCountV(i).at(4.2), '≤ number of motors', 15)] },
  ],
});
P.push(raPick, raResist, raCount);

// ═════════════ 14. wrenches the structure carries ═════════════
const SCtw = (): Twist[] => [revoluteTwist([0, 0, 1], [0, 0, 0]), revoluteTwist([0, 0, 1], [SC.l1, 0, 0]), revoluteTwist([0, 0, 1], [SC.l1 + SC.l2, 0, 0]), prismaticTwist([0, 0, 1])];
const SW_NAMES = ['twist about x', 'twist about y', 'twist about z', 'push down'];
/** Spatial wrench (f, m) for wrench kind k of size s at tool point p. */
function swWrench(k: number, s: number, p: V3): number[] {
  if (k < 3) { const m = [0, 0, 0]; m[k] = s; return [0, 0, 0, ...m]; }
  const f: V3 = [0, 0, -s]; return [...f, ...cross(p, f)];
}
const wrenchEls3 = (k: number, p: V3, role: El3['role']): El3[] => {
  if (k === 3) return [{ k: 'arrow3', from: ad3(p, [0, 0, 0.9]), to: p, role, label: 'push' }];
  const a = OBAX[k]!, e1 = OBAX[(k + 1) % 3]!, e2 = OBAX[(k + 2) % 3]!;
  return [{ k: 'arrow3', from: p, to: ad3(p, sc3(a, 0.9)), role }, { k: 'path3', role, pts: Array.from({ length: 16 }, (_, i) => { const t = (i / 15) * 1.6 * Math.PI; return cl3(ad3(ad3(p, sc3(a, 0.6)), ad3(sc3(e1, 0.3 * Math.cos(t)), sc3(e2, 0.3 * Math.sin(t))))); }) }];
};
const swTorque = defineProbe<{ t1: number; t2: number; kind: number; s: number; j: number }, number>({
  id: 'jacobian.structural-wrenches/scara-torques', concept: 'jacobian.structural-wrenches', pattern: 'set-value', prompt: 'Set this joint’s torque for the wrench.', difficulty: 3,
  generate: (r) => ({ t1: r.pick([30, 60, -30]), t2: r.pick([60, -60, 90]), kind: r.pick([0, 1, 0, 1, 2, 3]), s: r.pick([1, 2, 3]), j: r.int(1, 4) }),
  scene: ({ t1, t2, kind, s, j }) => {
    const g = scara(t1, t2), p = g.joints[4]!;
    return scene3([
      { k: 'floor', size: 5, step: 0.5 }, { k: 'arm3', joints: g.joints, role: 'given', width: 0.07 },
      ...wrenchEls3(kind, p, 'accent'),
      hudT(SCV, -0.75, 0.85, `${SW_NAMES[kind]} ${s}`, 'accent'), hudT(SCV, -0.75, 0.68, `τ${'₁₂₃₄'[j - 1]} = ?`, 'accent'), hudT(SCV, -0.75, 0.51, '1–3 hinges, 4 slide', 'given'),
    ], SCV);
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.5, start: -4, display: 'slider' }),
  truth: ({ t1, t2, kind, s, j }) => {
    const p = scara(t1, t2).joints[4]!, J = spatialJacobian(SCtw(), [t1 * D, t2 * D, 0, 0]), F = swWrench(kind, s, p);
    return cl(Math.round(J.reduce((acc, row, i) => acc + row[j - 1]! * F[i]!, 0) * 2) / 2);
  },
  reveal: ({ kind }) => [hudT(SCV, 0.1, -0.75, kind < 2 ? 'bearings carry it' : kind === 2 ? 'hinges feel it' : 'slide feels it', 'truth')],
  hints: ({ t1, t2, j }) => {
    const g = scara(t1, t2), a = j <= 3 ? [[0, 0], g.a2, g.a3][j - 1]! : g.a3;
    return [
      [ring3(g.joints[4]!, 0.3)],
      [hudT(SCV, 0.25, 0.85, 'hinges spin about z', 'hint')],
      [hudT(SCV, 0.25, 0.68, 'τ = Jᵀ F', 'hint')],
      [axis3([a[0], a[1], 0.8], [0, 0, 1], 'hint', 2.2, j <= 3 ? `axis ${j}` : 'slide')],
    ];
  },
  misconceptions: [{ test: (v, { kind }) => kind < 2 && Math.abs(v) > 0.2, hint: () => [hudT(SCV, 0.25, -0.6, 'horizontal: no motor', 'hint')] }],
});

function swCard(k: number): Scene2 {
  const s = scaraIcon('fixed'), p = s.tool;
  const w: El2[] = k === 3 ? [arr(ob(ad3(p, [0, 0, 1])), ob(p), 'accent', undefined, 4)] : k === 4 ? [arr(ob(p), ob(ad3(p, [0, 1, 0])), 'accent', undefined, 4)]
    : (() => {
      const a = OBAX[k]!, e1 = OBAX[(k + 1) % 3]!, e2 = OBAX[(k + 2) % 3]!;
      const pts = Array.from({ length: 14 }, (_, i) => { const t = (i / 13) * 1.6 * Math.PI; return ob(ad3(ad3(p, sc3(a, 0.6)), ad3(sc3(e1, 0.3 * Math.cos(t)), sc3(e2, 0.3 * Math.sin(t))))); });
      return [seg(ob(p), ob(ad3(p, sc3(a, 0.9))), 'accent', 3), { k: 'polyline', pts: pts.slice(0, -1), role: 'accent', width: 2.5 } as El2, arr(pts[pts.length - 2]!, pts[pts.length - 1]!, 'accent', undefined, 2.5)];
    })();
  return card([-1.5, -0.8, 4, 3.2], ...s.els, ...w, txt([-0.6, 2.8], ['about x', 'about y', 'about z', 'push down', 'push sideways'][k]!, 'accent', 18));
}
const swPick = defineProbe<{ ks: number[] }, number[]>({
  id: 'jacobian.structural-wrenches/no-motor-wrenches', concept: 'jacobian.structural-wrenches', pattern: 'pick-picture', prompt: 'Pick every tool wrench that loads no motor.', difficulty: 2,
  generate: (r) => { for (;;) { const ks = r.shuffle([0, 1, 2, 3, 4]).slice(0, 4); if (ks.some((k) => k < 2) && ks.some((k) => k >= 2)) return { ks }; } },
  scene: () => { const s = scaraIcon(); return scene2([-1.5, -0.8, 5.5, 3.4], ...s.els, ...OBAX.map((a, i) => arr(ob([0, 4, 0]), ob(ad3([0, 4, 0], sc3(a, 0.8))), 'fixed', 'xyz'[i], 1.5)), txt([4.2, 3.0], 'SCARA', 'accent', 20), txt([4.2, 2.4], 'hinges: z', 'given', 15)); },
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(swCard) }),
  truth: ({ ks }) => ks.map((k, i) => (k < 2 ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([2.2, -0.4], 'about x, y: free', 18)],
  hints: () => [[ring(ob([0, 0, 1.3]), 0.35), ring(ob([0, 1.3, 1.3]), 0.35)], [note([4.2, 1.8], 'motors: z turns', 15)], [note([4.2, 1.2], 'and up-down slide', 15)], [note([4.2, 0.6], 'tilting: bearings', 15)]],
  misconceptions: [{ test: (p, { ks }) => p.some((i) => ks[i]! >= 2), hint: () => [note([4.2, 0], 'that loads motors', 15)] }],
});

const swAxis = defineProbe<{ l1: number; l2: number }, V2>({
  id: 'jacobian.structural-wrenches/absorbed-axis', concept: 'jacobian.structural-wrenches', pattern: 'place-vector', prompt: 'Draw a torque axis the structure absorbs.', difficulty: 2,
  generate: (r) => ({ l1: r.pick([1.5, 2]), l2: r.pick([1.2, 1.5]) }),
  scene: ({ l1, l2 }) => {
    const h = 2.2, x3 = l1 + l2;
    return scene2([-1.5, -0.5, 6.5, 4.5], seg([-1.5, 0], [6.5, 0], 'fixed', 2), rect(-0.25, 0, 0.25, h, 'given', true), seg([0, h], [l1, h], 'given', 9), seg([l1, h + 0.1], [x3, h + 0.1], 'given', 7), seg([x3, h + 0.5], [x3, 1.0], 'given', 5),
      ...[0, l1, x3].map((x) => seg([x, 0.2], [x, 4.2], 'accent', 1.5, true)), txt([0.4, 4.2], 'hinge axes', 'accent', 14), txt([4.8, 4.0], 'side view', 'fixed', 15), pt([x3, 1.0], 'given', 'tool', 6));
  },
  widget: ({ l1, l2 }) => ({ k: 'vector', from: [l1 + l2, 1.0], start: [l1 + l2, 2.2], snap: 0.1 }),
  truth: ({ l1, l2 }) => [l1 + l2 + 1.5, 1.0],
  judge: (v, { l1, l2 }) => {
    const d = subP(v, [l1 + l2, 1.0]);
    if (lenP(d) < 0.5) return { ok: false, err: 10 };
    const e = lineDiff(angOf(d), 0);
    return { ok: e <= 10, err: e };
  },
  reveal: ({ l1, l2 }) => [truthArrow([l1 + l2, 1.0], [l1 + l2 + 1.5, 1.0], 'any level axis')],
  hints: ({ l1 }) => [[ring([0, 3.6], 0.35), ring([l1, 3.6], 0.35)], [note([4.8, 3.4], 'hinges spin about z', 15)], [note([4.8, 2.8], 'torque ⊥ all hinges', 15)], [arr([5.2, 0.6], [5.2, 2.0], 'hint', 'z: loads motors')]],
  misconceptions: [{ test: (v, { l1, l2 }) => lineDiff(angOf(subP(v, [l1 + l2, 1.0])), 90) < 15, hint: () => [note([4.8, 2.2], 'vertical loads hinges', 15)] }],
});
P.push(swTorque, swPick, swAxis);

// ═════════════ 15. singular configuration ═════════════
const SG_L = [2, 1.5];
const sgView = (q1: number, extra: V2[] = []) => { const e = mulP(u(q1), SG_L[0]!); return legV([[0, 0], e, ...around(e, SG_L[1]! + 0.3), ...extra], 0.8, 5, 5, 4.2); };
const sgOut = defineProbe<{ q1: number; q2: number }, number>({
  id: 'jacobian.singularity/no-outward-pose', concept: 'jacobian.singularity', pattern: 'set-angle', prompt: 'Pose link 2: tip can’t move outward.', difficulty: 2,
  generate: (r) => ({ q1: r.pick([0, 15, 30, 45, 60]), q2: r.sign() * r.pick([60, 90, 120]) }),
  scene: ({ q1, q2 }) => {
    const e = mulP(u(q1), SG_L[0]!), { v, at } = sgView(q1);
    return scene2(v, grid(1), arm([[0, 0], e]), seg(e, addP(e, mulP(u(q1 + q2), SG_L[1]!)), 'fixed', 8, true), txt(at(0.2), 'outward:', 'given', 16), arr(addP(at(1.1), [-0.8, 0]), addP(at(1.1), [0.8, 0]), 'accent', undefined, 2.5), txt(at(1.8), 'away from base', 'given', 14));
  },
  widget: ({ q1, q2 }) => ({ k: 'angle', center: mulP(u(q1), SG_L[0]!), radius: SG_L[1]!, start: (q1 + q2) * D, snap: 5 * D }),
  truth: ({ q1 }) => q1 * D,
  judge: (p, { q1 }) => { const e = lineDiff(p / D, q1); return { ok: e <= 8, err: e }; },
  reveal: ({ q1 }) => [arm(fk(SG_L, [q1, 0]).pts, 'truth', { opacity: 0.6 }), truthText(sgView(q1).at(4.6), 'straight (or folded)', 15)],
  hints: ({ q1, q2 }) => {
    const e = mulP(u(q1), SG_L[0]!), t = addP(e, mulP(u(q1 + q2), SG_L[1]!)), { at } = sgView(q1);
    return [
      [ring(e, 0.45)],
      [arr(t, addP(t, mulP(perpP(t), 0.25)), 'hint', 'joint 1'), arr(t, addP(t, mulP(perpP(subP(t, e)), 0.5)), 'hint', 'joint 2')],
      [note(at(2.6), 'both ⊥ to outward?', 15)],
      [seg(addP(e, mulP(u(q1), -1.5)), addP(e, mulP(u(q1), 2.5)), 'hint', 1.5, true), note(at(3.2), 'link 1’s line', 14)],
    ];
  },
  misconceptions: [{ test: (p, { q1 }) => lineDiff(p / D, q1 + 90) < 15, hint: ({ q1 }) => [note(sgView(q1).at(3.9), 'that turns outward easily', 14)] }],
});

const sgPick = defineProbe<{ c: { q1: number; q2: number }[] }, number[]>({
  id: 'jacobian.singularity/dependent-columns', concept: 'jacobian.singularity', pattern: 'pick-picture', prompt: 'Pick every pose where J’s columns are dependent.', difficulty: 2,
  generate: (r) => {
    const ns = r.int(1, 2), sing = r.shuffle([0, 180]).slice(0, ns), non = r.shuffle([45, -45, 90, -90, 135, -135]).slice(0, 4 - ns);
    return { c: r.shuffle([...sing, ...non]).map((q2) => ({ q1: r.pick([0, 20, 40, 60, 80]), q2 })) };
  },
  scene: () => scene2([-1, -1.5, 9, 3.5], arm(fk(SG_L, [20, -70], [1.5, 0]).pts), txt([6.5, 2.8], 'J = [ J₁  J₂ ]', 'given', 22), txt([6.5, 1.8], 'Jᵢ: tip velocity', 'given', 15), txt([6.5, 1.2], 'from joint i', 'given', 15)),
  widget: ({ c }) => ({ k: 'pick', options: c.map(({ q1, q2 }) => { const { pts } = fk(SG_L, [q1, q2]); return card(fitV(pts, 0.7, 3.5, 3), arm(pts)); }) }),
  truth: ({ c }) => c.map((x, i) => (x.q2 % 180 === 0 ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([6.5, -0.6], 'joints in line', 16)],
  hints: () => [[ring([4.0, 1.0], 0.5)], [note([6.5, 0.4], 'Jᵢ ⊥ joint–tip line', 15)], [note([6.5, -0.2], 'dependent = parallel', 15)], [note([6.5, -0.8], 'lines coincide?', 15)]],
  misconceptions: [{ test: (p, { c }) => p.some((i) => c[i]!.q2 % 180 !== 0), hint: () => [note([2.5, 3.0], 'bent: two directions', 14)] }],
});

const sgVel = defineProbe<{ q1: number; fold: boolean }, V2>({
  id: 'jacobian.singularity/impossible-velocity', concept: 'jacobian.singularity', pattern: 'place-vector', prompt: 'Draw a tip velocity it cannot make.', difficulty: 2,
  generate: (r) => ({ q1: r.pick([0, 15, 30, 45, 60, 90]), fold: r() < 0.3 }),
  scene: ({ q1, fold }) => { const { pts, tip } = fk(SG_L, [q1, fold ? 180 : 0]), { v, at } = legV([...pts, ...around(tip, 2)], 0.6, 5, 5, 4); return scene2(v, grid(1), arm(pts), txt(at(0.2), fold ? 'folded' : 'stretched', 'accent', 18), txt(at(1.0), 'any rates θ̇', 'given', 15)); },
  widget: ({ q1, fold }) => { const { tip } = fk(SG_L, [q1, fold ? 180 : 0]); return { k: 'vector', from: tip, start: clP(addP(tip, mulP(u(q1 + 90), 1.2))), snap: 0.1 }; },
  truth: ({ q1, fold }) => { const { tip } = fk(SG_L, [q1, fold ? 180 : 0]); return clP(addP(tip, mulP(u(q1), 1.5))); },
  judge: (p, { q1, fold }) => { const { tip } = fk(SG_L, [q1, fold ? 180 : 0]), d = subP(p, tip); if (lenP(d) < 0.5) return { ok: false, err: 10 }; const e = lineDiff(angOf(d), q1); return { ok: e <= 10, err: e }; },
  reveal: ({ q1, fold }) => { const { tip } = fk(SG_L, [q1, fold ? 180 : 0]); return [...dbl(addP(tip, mulP(u(q1), -1.3)), addP(tip, mulP(u(q1), 1.3)), 'truth', 'lost')]; },
  hints: ({ q1, fold }) => {
    const { pts, tip } = fk(SG_L, [q1, fold ? 180 : 0]);
    return [
      [ring(tip, 0.4)],
      [arr(tip, addP(tip, mulP(perpP(subP(tip, pts[0]!)), 0.3)), 'hint', 'joint 1'), arr(tip, addP(tip, mulP(perpP(subP(tip, pts[1]!)), 0.5)), 'hint', 'joint 2')],
      [seg(addP(tip, mulP(u(q1 + 90), -1.5)), addP(tip, mulP(u(q1 + 90), 1.5)), 'hint', 2, true), note(addP(tip, mulP(u(q1 + 90), 1.9)), 'its only motion', 14)],
      [note(addP(tip, mulP(u(q1), 1.2)), 'try ⊥ to that', 14)],
    ];
  },
  misconceptions: [{ test: (p, { q1, fold }) => lineDiff(angOf(subP(p, fk(SG_L, [q1, fold ? 180 : 0]).tip)), q1 + 90) < 15, hint: ({ q1, fold }) => [note(addP(fk(SG_L, [q1, fold ? 180 : 0]).tip, [0, -1]), 'joints do that one', 14)] }],
});
P.push(sgOut, sgPick, sgVel);

// ═════════════ 16. huge joint rates near singularity ═════════════
const NS_N = 25, NS_L = 1.6;
const halfSin = (r: number) => Math.sqrt(Math.max(1e-6, 1 - (r / (2 * NS_L)) ** 2));
const nsSketch = defineProbe<{ r0: number; r1: number; phi: number }, number[]>({
  id: 'jacobian.near-singular-speeds/sketch-elbow-rate', concept: 'jacobian.near-singular-speeds', pattern: 'sketch-curve', prompt: 'Sketch the elbow speed as tip moves out.', difficulty: 3,
  generate: (r) => ({ r0: r.pick([1.6, 1.8]), r1: r.pick([3.14, 3.15]), phi: r.pick([20, 35, 50]) }),
  scene: ({ r0, r1, phi }) => {
    const base: V2 = [-4.8, 0.4], pose = (rr: number) => { const b = Math.acos((rr * rr - 2 * NS_L * NS_L) / (2 * NS_L * NS_L)) / D; return fk([NS_L, NS_L], [phi + b / 2, -b], base).pts; };
    const A = addP(base, mulP(u(phi), r0)), B = addP(base, mulP(u(phi), r1));
    return scene2([-6.9, -1.2, 6.6, 7], arm(pose(r0)), arm(pose(r1), 'fixed', { opacity: 0.3 }), arr(A, B, 'accent', 'steady speed', 3),
      seg([0, 0], [6.2, 0], 'fixed', 1.5), seg([0, 0], [0, 6.3], 'fixed', 1.5), seg([0, 1], [6, 1], 'fixed', 1, true), seg([0, 5], [6, 5], 'fixed', 1, true),
      txt([-0.5, 1], '×1', 'given', 13), txt([-0.5, 5], '×5', 'given', 13), txt([6.3, -0.4], 't', 'given', 16), txt([3, 6.6], 'elbow speed |θ̇₂|', 'given', 15), txt([6, -0.45], 'end', 'given', 13));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: NS_N, yMin: 0, yMax: 6 }),
  truth: ({ r0, r1 }) => Array.from({ length: NS_N }, (_, i) => cl(halfSin(r0) / halfSin(r0 + ((r1 - r0) * i) / (NS_N - 1)))),
  // shape matters: a flat line (end too low) and a straight ramp (middle too high) both miss the late blow-up
  judge: (p, { r0, r1 }) => {
    const t = Array.from({ length: NS_N }, (_, i) => halfSin(r0) / halfSin(r0 + ((r1 - r0) * i) / (NS_N - 1))), e = Math.sqrt(t.reduce((s, y, i) => s + (y - p[i]!) ** 2, 0) / NS_N);
    return { ok: e <= 0.72 && p[NS_N - 1]! >= 0.75 * t[NS_N - 1]! && p[12]! <= 1 + 0.35 * (t[NS_N - 1]! - 1), err: e };
  },
  reveal: ({ r0, r1 }) => [{ k: 'param', f: (s) => [6 * s, halfSin(r0) / halfSin(r0 + (r1 - r0) * s)], from: 0, to: 1, role: 'truth', width: 3, label: '|θ̇₂|' }],
  hints: ({ r0, r1 }) => [
    [ring([1.5, 3.6], 0.6), note([1.5, 4.4], 'near straight', 14)],
    [note([3, 5.6], 'outward needs elbow', 15)],
    [mark([0, 1], '×1'), mark([6, halfSin(r0) / halfSin(r1)], `×${n(halfSin(r0) / halfSin(r1), 1)}`)],
    [mark([3, halfSin(r0) / halfSin((r0 + r1) / 2)], 'half way')],
  ],
  misconceptions: [{ test: (p, { r0, r1 }) => { const e = halfSin(r0) / halfSin(r1); return p.reduce((s, y, i) => s + Math.abs(y - (1 + ((e - 1) * i) / (NS_N - 1))), 0) / NS_N < 0.5; }, hint: () => [note([3, 4.6], 'it shoots up late', 15)] }],
});

const NS_V: V4 = [-3.8, -1.2, 5.2, 3.2];
const nsRate = defineProbe<{ d: number; q1: number }, number>({
  id: 'jacobian.near-singular-speeds/elbow-rate', concept: 'jacobian.near-singular-speeds', pattern: 'set-value', prompt: 'Elbow rate for outward tip speed 1?', difficulty: 4,
  generate: (r) => ({ d: r.pick([60, 30, 20, 10]), q1: r.pick([5, 10, 15]) }),
  scene: ({ d, q1 }) => {
    const pts = fk([2, 2], [q1 + d / 2, -d]).pts, t = pts[2]!;
    return scene2(NS_V, arm(pts), arr(t, addP(t, mulP(unitP(t), 1.0)), 'accent', 'speed 1', 3), arcE(pts[1]!, 0.7, q1 - d / 2, q1 + d / 2, 'accent'),
      txt(addP(pts[1]!, [0, 1.1]), `bend ${d}°`, 'accent', 16), txt([-2.2, 2.7], 'ℓ₁ = ℓ₂ = 1', 'given', 16), txt([-2.2, 2.1], 'drawn ×2', 'fixed', 13));
  },
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.1, start: 0, display: 'slider' }),
  truth: ({ d }) => cl(Math.round((1 / Math.sin((d / 2) * D)) * 10) / 10),
  judge: (p, { d }) => { const t = 1 / Math.sin((d / 2) * D), e = Math.abs(p - t); return { ok: e <= Math.max(0.15, 0.04 * t), err: e }; },
  reveal: ({ d }) => [truthText([-2.2, -0.4], `1 / sin ${d / 2}° = ${n(1 / Math.sin((d / 2) * D), 1)}`, 16)],
  hints: ({ d, q1 }) => {
    const pts = fk([2, 2], [q1 + d / 2, -d]).pts, t = pts[2]!, c2 = mulP(unitP(perpP(subP(t, pts[1]!))), 1.0);
    return [
      [ring(pts[1]!, 0.5)],
      [arr(t, addP(t, c2), 'hint', 'elbow alone')],
      [note([-2.2, 1.4], 'part goes outward', 14)],
      [note([-2.2, 0.8], `outward part: sin ${d / 2}°`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => Math.abs(p - 1 / Math.sin(d * D)) < 0.2 && d !== 60, hint: () => [note([-2.2, 0.2], 'use half the bend', 14)] },
    { test: (p) => Math.abs(p - 1) < 0.15, hint: () => [note([-2.2, 0.2], 'elbow pushes mostly sideways', 14)] },
  ],
});

// Cards: 0/1 across (cheap: joint 1 does it), 2/3 out/in (costly), 4 a slant with an outward part (costly too).
const nsDirs = (t: V2, sl: number): V2[] => { const rr = unitP(t), pp = perpP(rr); return [pp, mulP(pp, -1), rr, mulP(rr, -1), unitP(addP(rr, mulP(pp, sl)))]; };
const nsPick = defineProbe<{ q1: number; d: number; s: number; sl: number; order: number[] }, number[]>({
  id: 'jacobian.near-singular-speeds/costly-directions', concept: 'jacobian.near-singular-speeds', pattern: 'pick-picture', prompt: 'Pick every direction needing very fast joints.', difficulty: 2,
  generate: (r) => ({ q1: r.pick([10, 30, 50]), d: r.pick([10, 15, 20]), s: r.sign(), sl: r.sign(), order: r.shuffle([0, 1, 2, 3, 4]) }),
  scene: ({ q1, d, s }) => { const pts = fk(SG_L, [q1 + (s * d) / 2, -s * d]).pts; return scene2(fitV([...pts, ...around(pts[2]!, 1.5)], 0.6, 6, 5), grid(1), arm(pts), txt(addP(pts[1]!, [0, -0.8]), `bend ${d}°`, 'accent', 15)); },
  widget: ({ q1, d, s, sl, order }) => {
    const pts = fk(SG_L, [q1 + (s * d) / 2, -s * d]).pts, t = pts[2]!, dirs = nsDirs(t, sl);
    return { k: 'pick', options: order.map((o) => card(fitV([...pts, ...around(t, 1.4)], 0.4, 4, 3), arm(pts, 'fixed', { opacity: 0.6 }), arr(t, addP(t, mulP(dirs[o]!, 1.2)), 'accent', undefined, 3))) };
  },
  truth: ({ order }) => order.map((o, i) => (o >= 2 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ q1, d, s }) => { const t = fk(SG_L, [q1 + (s * d) / 2, -s * d]).tip; return [...dbl(addP(t, mulP(unitP(t), -1.2)), addP(t, mulP(unitP(t), 1.2)), 'truth', 'costly part'), ...dbl(addP(t, mulP(perpP(unitP(t)), -1.0)), addP(t, mulP(perpP(unitP(t)), 1.0)), 'fixed', 'cheap')]; },
  hints: ({ q1, d, s }) => {
    const pts = fk(SG_L, [q1 + (s * d) / 2, -s * d]).pts, t = pts[2]!;
    return [
      [ring(pts[1]!, 0.5)],
      [arr(t, addP(t, mulP(perpP(t), 0.3)), 'hint', 'joint 1'), arr(t, addP(t, mulP(perpP(subP(t, pts[1]!)), 0.6)), 'hint', 'joint 2')],
      [note(addP(t, [0, 1.6]), 'cheap: along these', 14)],
      [note(addP(t, [0, -1.2]), 'outward part: costly', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => p.some((i) => order[i]! < 2), hint: () => [note([0, -1], 'joint 1 does across easily', 14)] },
    { test: (p, { order }) => !p.includes(order.indexOf(4)), hint: () => [note([0, -1], 'slant has an outward part', 14)] },
  ],
});
P.push(nsSketch, nsRate, nsPick);

// ═════════════ 17. wrenches at a singularity ═════════════
const sfForce = defineProbe<{ q1: number }, V2>({
  id: 'jacobian.singular-forces/no-torque-force', concept: 'jacobian.singular-forces', pattern: 'place-vector', prompt: 'Draw a tip force needing no torque.', difficulty: 2,
  generate: (r) => ({ q1: r.pick([0, 15, 30, 45, 60, 90]) }),
  scene: ({ q1 }) => { const { pts, tip } = fk(SG_L, [q1, 0]), { v, at } = legV([...pts, ...around(tip, 2)], 0.6, 5, 5, 4); return scene2(v, grid(1), arm(pts), txt(at(0.2), 'stretched', 'accent', 18), txt(at(1.0), 'τ₁ = τ₂ = 0', 'given', 16)); },
  widget: ({ q1 }) => { const { tip } = fk(SG_L, [q1, 0]); return { k: 'vector', from: tip, start: clP(addP(tip, mulP(u(q1 - 90), 1.2))), snap: 0.1 }; },
  truth: ({ q1 }) => { const { tip } = fk(SG_L, [q1, 0]); return clP(addP(tip, mulP(u(q1), -1.5))); },
  judge: (p, { q1 }) => { const d = subP(p, fk(SG_L, [q1, 0]).tip); if (lenP(d) < 0.5) return { ok: false, err: 10 }; const e = lineDiff(angOf(d), q1); return { ok: e <= 10, err: e }; },
  reveal: ({ q1 }) => { const { tip } = fk(SG_L, [q1, 0]); return [...forceLine(tip, u(q1 + 180), 1.5, 'truth', 'through both joints', 6)]; },
  hints: ({ q1 }) => {
    const { pts, tip } = fk(SG_L, [q1, 0]);
    return [[ring(pts[0]!, 0.4), ring(pts[1]!, 0.4)], [note(addP(tip, [0, 1.3]), 'τ = force × lever', 14)], [note(addP(tip, [0, -1.0]), 'zero levers', 14)], [seg(addP(pts[0]!, mulP(u(q1), -1)), addP(tip, mulP(u(q1), 1.5)), 'hint', 1.5, true)]];
  },
  misconceptions: [{ test: (p, { q1 }) => lineDiff(angOf(subP(p, fk(SG_L, [q1, 0]).tip)), q1 + 90) < 15, hint: ({ q1 }) => [note(addP(fk(SG_L, [q1, 0]).tip, [0, -1.6]), 'that one twists both joints', 14)] }],
});

const SF_L = [1.6, 1.4, 1.0];
const sfRecip = defineProbe<{ q1: number; order: number[] }, number>({
  id: 'jacobian.singular-forces/reciprocal-wrench', concept: 'jacobian.singular-forces', pattern: 'pick-picture', prompt: 'Pick the wrench reciprocal to every joint.', difficulty: 3,
  generate: (r) => ({ q1: r.pick([10, 25, 40]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ q1 }) => { const { pts } = fk(SF_L, [q1, 0, 0]); return scene2(fitV([...pts, [0, 3]], 1, 6, 4), arm(pts), ...pts.slice(0, 3).map((p) => dotAx(p, 'accent', 20)), txt([1.0, 3.0], 'three hinges ⊙', 'given', 16)); },
  widget: ({ q1, order }) => {
    const { pts, tip } = fk(SF_L, [q1, 0, 0]), f = fitV([...pts, ...around(tip, 1.4)], 0.4, 4, 3);
    const w = (o: number): El2[] => o === 0 ? forceLine(tip, u(q1 + 180), 1.1, 'accent', undefined, 8) : o === 1 ? forceLine(tip, u(q1 + 90), 1.1, 'accent', undefined, 3)
      : o === 2 ? forceLine(tip, u(q1 + 140), 1.1, 'accent', undefined, 3) : curl(tip, 0.6, 30, 300, 'accent');
    return { k: 'choice', options: order.map((o) => card(f, arm(pts, 'fixed', { opacity: 0.6 }), ...w(o))) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ q1 }) => { const { tip } = fk(SF_L, [q1, 0, 0]); return forceLine(tip, u(q1 + 180), 1.1, 'truth', 'no work', 8); },
  hints: ({ q1 }) => { const { pts } = fk(SF_L, [q1, 0, 0]); return [[...pts.slice(0, 3).map((p) => ring(p, 0.35))], [note([1.0, 2.4], 'lever 0: no work', 14)], [note([1.0, 1.9], 'through every axis', 14)], [seg(pts[0]!, pts[3]!, 'hint', 3)]]; },
  misconceptions: [{ test: (k, { order }) => order[k] === 3, hint: () => [note([1.0, -0.6], 'a twist loads all hinges', 14)] }],
});

const SF_KIND = ['push in', 'pull out', 'push across'];
const sfTorque = defineProbe<{ q1: number; kind: number; P: number; k: number; s: number }, number>({
  id: 'jacobian.singular-forces/stretched-torques', concept: 'jacobian.singular-forces', pattern: 'set-value', prompt: 'Set this motor’s torque at full stretch.', difficulty: 2,
  generate: (r) => ({ q1: r.pick([0, 20, 40]), kind: r.pick([0, 0, 1, 2]), P: r.pick([1, 2]), k: r.int(1, 2), s: r.sign() }),
  scene: ({ q1, kind, P, k, s }) => {
    const { pts, tip } = fk(SG_L, [q1, 0]), dir = kind === 0 ? u(q1 + 180) : kind === 1 ? u(q1) : u(q1 + 90 * s), from = kind === 1 ? tip : subP(tip, mulP(dir, 1.3));
    const { v, at } = legV([...pts, ...around(tip, 1.8)], 0.6, 5, 5, 4.2);
    return scene2(v, grid(1), arm(pts), arr(from, addP(from, mulP(dir, 1.3)), 'accent', `${SF_KIND[kind]} ${P}`, 3.5), circ(pts[k - 1]!, 0.45, 'accent'),
      txt(at(0.2), `τ${k === 1 ? '₁' : '₂'} = ?`, 'accent', 24), txt(at(1.1), 'ccw is +', 'given', 14), txt(at(1.7), 'motors hold it', 'given', 14));
  },
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.5, start: 7.5, display: 'slider' }),
  truth: ({ q1, kind, P, k, s }) => {
    if (kind < 2) return 0;
    const { pts, tip } = fk(SG_L, [q1, 0]), F = mulP(u(q1 + 90 * s), -P);
    return cl(Math.round(cr2(subP(tip, pts[k - 1]!), F) * 2) / 2);
  },
  reveal: ({ q1, kind, k }) => { const { pts, tip } = fk(SG_L, [q1, 0]); return [kind < 2 ? truthText(addP(tip, [0, -1.2]), 'line hits joint: 0', 15) : seg(pts[k - 1]!, tip, 'truth', 4)]; },
  hints: ({ q1, k }) => { const { pts, tip } = fk(SG_L, [q1, 0]); return [[ring(pts[k - 1]!, 0.55)], [note(addP(tip, [0, 1.4]), 'motor balances push', 14)], [seg(addP(tip, mulP(u(q1), 2)), addP(pts[0]!, mulP(u(q1), -1)), 'hint', 1.5, true)], [note(addP(tip, [0, -1.6]), 'lever = ⊥ distance', 14)]]; },
  misconceptions: [{ test: (v, { kind }) => kind < 2 && Math.abs(v) > 0.2, hint: ({ q1 }) => [note(addP(fk(SG_L, [q1, 0]).tip, [0, -2.1]), 'push line hits the joint', 14)] }],
});
/** At full stretch both motors push the tip only across the arm: tip forces they can make, for any torques. */
const sfPushGeo = (q1: number) => { const { pts, tip } = fk(SG_L, [q1, 0]); return { pts, tip, f: fitV([...pts, ...around(tip, 1.5)], 0.4, 4, 3) }; };
const sfPush = defineProbe<{ q1: number; ks: number[] }, number[]>({
  id: 'jacobian.singular-forces/cannot-push', concept: 'jacobian.singular-forces', pattern: 'pick-picture', prompt: 'Pick the tip forces the motors can make.', difficulty: 2,
  generate: (r) => {
    for (;;) { const ks = r.shuffle([0, 1, 2, 3, 4]).slice(0, 4); if (ks.some((k) => k < 2) && ks.some((k) => k >= 2)) return { q1: r.pick([0, 15, 30, 45, 60]), ks }; }
  },
  scene: ({ q1 }) => {
    const { pts, tip } = sfPushGeo(q1), { v, at } = legV([...pts, ...around(tip, 1.8)], 0.6, 5, 5, 4);
    return scene2(v, grid(1), arm(pts), ...rateCurl(pts[0]!, 1, 'accent', 'τ₁'), ...rateCurl(pts[1]!, -1, 'accent', 'τ₂'), txt(at(0.2), 'stretched', 'accent', 18), txt(at(1.0), 'any torques', 'given', 15));
  },
  widget: ({ q1, ks }) => {
    const { pts, tip, f } = sfPushGeo(q1);
    return { k: 'pick', options: ks.map((k) => card(f, arm(pts, 'fixed', { opacity: 0.6 }), arr(tip, addP(tip, mulP(raForce(q1, k), 1.2)), 'accent', undefined, 4))) };
  },
  truth: ({ ks }) => ks.map((k, i) => (k < 2 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ q1 }) => { const { tip } = sfPushGeo(q1); return [...dbl(addP(tip, mulP(u(q1 + 90), -1.3)), addP(tip, mulP(u(q1 + 90), 1.3)), 'truth', 'can push'), truthText(addP(tip, mulP(u(q1), 1.3)), 'radial: held', 14)]; },
  hints: ({ q1 }) => {
    const { pts, tip } = sfPushGeo(q1), at = legV([...pts, ...around(tip, 1.8)], 0.6, 5, 5, 4).at;
    return [
      [ring(pts[0]!, 0.4), ring(pts[1]!, 0.4)],
      [note(at(2), 'each ⊥ its lever', 14)],
      [arr(tip, addP(tip, mulP(u(q1 + 90), 0.9)), 'hint', 'motor 1'), arr(tip, addP(tip, mulP(u(q1 + 90), -0.6)), 'hint', 'motor 2')],
      [seg(addP(pts[0]!, mulP(u(q1), -0.8)), addP(tip, mulP(u(q1), 1.2)), 'hint', 1.5, true), note(at(2.7), 'levers in line', 14)],
    ];
  },
  misconceptions: [{ test: (p, { ks }) => p.some((i) => ks[i]! >= 2), hint: () => [note([0, -1.2], 'held, not pushed', 15)] }],
});
P.push(sfForce, sfRecip, sfTorque, sfPush);

// ═════════════ 18. rank survives frame changes ═════════════
const SI_OPS = ['swap columns', 'col₂ − col₁', 'zero col 1', 'R J', '2 × col 1'];
function siApply(J: number[][], o: number): number[][] {
  const [[a, c], [b, d]] = J as [[number, number], [number, number]];
  return o === 0 ? [[c, a], [d, b]] : o === 1 ? [[a, c - a], [b, d - b]] : o === 2 ? [[0, c], [0, d]] : o === 3 ? [[-b, -d], [a, c]] : [[2 * a, c], [2 * b, d]];
}
const siPick = defineProbe<{ J: number[][]; ops: number[] }, number[]>({
  id: 'jacobian.singularity-invariance/same-rank', concept: 'jacobian.singularity-invariance', pattern: 'pick-picture', prompt: 'Pick matrices with the same rank.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.int(-2, 2), b = r.int(-2, 2);
      if (a === 0 && b === 0) continue;
      let c: number, d: number;
      if (r() < 0.3) { const k = r.pick([-2, -1, 2]); c = k * a; d = k * b; } else { c = r.int(-2, 2); d = r.int(-2, 2); if (a * d - b * c === 0) continue; }
      if (c === 0 && d === 0) continue;
      return { J: [[a, c], [b, d]], ops: r.shuffle([2, ...r.shuffle([0, 1, 3, 4]).slice(0, 3)]) };
    }
  },
  scene: ({ J }) => scene2([-3, -2, 5, 2], txt([-1.5, 0.45], 'J =', 'given', 32), mat([-0.9, 0.95], J, 'given', 50), txt([3.4, 0.6], 'rank: how many', 'given', 15), txt([3.4, 0.05], 'independent columns', 'given', 15)),
  widget: ({ J, ops }) => ({ k: 'pick', options: ops.map((o) => card([-2, -1.6, 2, 1.6], txt([0, 1.15], SI_OPS[o]!, 'accent', 18), mat([-0.8, 0.55], siApply(J, o), 'given', 34))) }),
  truth: ({ J, ops }) => ops.map((o, i) => (rank(siApply(J, o)) === rank(J) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ J }) => [truthText([3.4, -1.0], `rank J = ${rank(J)}`, 20)],
  hints: ({ J }) => [
    [box([-0.2, 0], 3.2, 2.0)],
    [note([3.4, -0.6], 'column ops: same', 14)],
    [note([3.4, -1.1], 'invertible R: same', 14)],
    [note([3.4, -1.6], rank(J) === 2 ? 'zeroing loses one' : 'J has one direction', 14)],
  ],
  misconceptions: [{ test: (p, { J, ops }) => ops.some((o, i) => o !== 2 && !p.includes(i) && rank(siApply(J, o)) === rank(J)), hint: () => [note([3.4, 1.4], 'reversible steps keep rank', 14)] }],
});

const SI_L = [1.5, 1.3, 1.0];
const siBase = (phi: number, b: V2) => fk(SI_L, [phi, 0, 0], b);
const siFrame = defineProbe<{ phi: number; b: V2 }, V2>({
  id: 'jacobian.singularity-invariance/obvious-frame', concept: 'jacobian.singularity-invariance', pattern: 'place-point', prompt: 'Where should the frame origin go?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const phi = r.pick([0, 20, 30, 60, 90, 110, 160]), b = r.pick([[-2, -1], [-1, -2], [1, -2], [-2, 1], [1, 1]] as V2[]);
      if (Math.abs(cr2(u(phi), mulP(b, -1))) >= 1) return { phi, b };
    }
  },
  scene: ({ phi, b }) => {
    const { pts } = siBase(phi, b), { v, at } = legV([...pts, [0, 0], ...around([0, 0], 1)], 1, 5, 5, 4.6);
    return scene2(v, grid(1), arm(pts), ...pts.slice(0, 3).map((p) => dotAx(p, 'accent', 20)), fr(pose([0, 0], 0), 'fixed', 'S', 0.8),
      txt(at(0.2), 'col i = (q_y, −q_x, 1)', 'given', 15), txt(at(1.0), 'q: from origin', 'given', 14), txt(at(1.8), 'make a row 0', 'accent', 16));
  },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  truth: ({ phi, b }) => siBase(phi, b).pts[1]!,
  judge: (p, { phi, b }) => { const e = lineDist(p, b, u(phi)); return { ok: e <= 0.25, err: e }; },
  reveal: ({ phi, b }) => { const { pts } = siBase(phi, b); return [seg(addP(b, mulP(u(phi), -1.5)), addP(b, mulP(u(phi), 5)), 'truth', 2), fr(pose(pts[1]!, phi), 'truth', 'S′', 0.8)]; },
  hints: ({ phi, b }) => { const { pts } = siBase(phi, b); return [[...pts.slice(0, 3).map((p) => ring(p, 0.35))], [note(addP(pts[3]!, [0, 0.9]), 'joints in a line', 14)], [seg(addP(b, mulP(u(phi), -1.5)), addP(b, mulP(u(phi), 5)), 'hint', 1.5, true)], [note(addP(pts[1]!, [0, -0.8]), 'q ∥ line here', 14)]]; },
  misconceptions: [{ test: (p) => dst(p, [0, 0]) < 0.3, hint: ({ phi, b }) => [note(addP(siBase(phi, b).pts[2]!, [0, -1.3]), 'move it onto the line', 14)] }],
});
void normalize;

const siColop = defineProbe<{ J: number[][] }, number>({
  id: 'jacobian.singularity-invariance/rank-after-colop', concept: 'jacobian.singularity-invariance', pattern: 'count', prompt: 'Rank after col₂ − col₁?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const rr = r.int(1, 3), v = () => [r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)];
      const c1 = v(); if (c1.every((x) => x === 0)) continue;
      let c2: number[], c3: number[];
      if (rr === 1) { const k = r.pick([2, -1, 3]), m = r.pick([1, -2, 2]); c2 = c1.map((x) => x * k); c3 = c1.map((x) => x * m); }
      else { c2 = v(); c3 = rr === 2 ? c1.map((x, i) => x + r.pick([1, -1]) * c2[i]!) : v(); }
      const J = [0, 1, 2].map((i) => [c1[i]!, c2[i]!, c3[i]!]);
      if (rank(J) === rr && J.flat().every((x) => Math.abs(x) <= 6)) return { J };
    }
  },
  scene: ({ J }) => scene2([-3, -2.2, 5, 2.2], txt([-2.1, 0], 'J =', 'given', 28), mat([-1.4, 1.1], J, 'given', 30), txt([3.2, 0.7], 'col₂ → col₂ − col₁', 'accent', 18), txt([3.2, -0.1], 'then rank?', 'given', 16)),
  widget: () => ({ k: 'count', max: 4, start: 0 }),
  truth: ({ J }) => rank(J),
  reveal: ({ J }) => [mat([2.2, -0.5], J.map((row) => [row[0]!, row[1]! - row[0]!, row[2]!]), 'truth', 22), truthText([3.2, -1.9], `rank ${rank(J)}`, 18)],
  hints: ({ J }) => [
    [box([3.2, 0.7], 3.8, 0.7)],
    [note([3.2, -0.8], 'col ops keep rank', 14)],
    [mat([2.2, -0.5], J.map((row) => [row[0]!, row[1]! - row[0]!, row[2]!]), 'hint', 22)],
    [note([-1.2, -1.9], 'count independent cols', 14)],
  ],
  misconceptions: [{ test: (v, { J }) => v === 3 && rank(J) < 3, hint: () => [note([-1.2, 1.9], 'some col repeats a mix', 14)] }],
});
P.push(siPick, siFrame, siColop);

// ═════════════ 19. two collinear revolute axes ═════════════
/** The +θ₂ sense about +y: a curled arrow (right hand) near axis 2's + end. */
const CO_CURL = circle3(ad3(WC, [0, 0.75, 0]), [0, 1, 0], [0.32, 0, 0], 0, 290, 20);
const coWrist = (a3: V3): El3[] => [
  { k: 'floor', size: 3, step: 0.5 }, { k: 'segment3', a: [0, 0, 0], b: ad3(WC, [0, 0, -0.3]), role: 'fixed', width: 4 },
  axis3(WC, [0, 0, 1], 'accent', 2.4, '1'), { ...axis3(WC, [0, 1, 0], 'given', 2.0, '2 (+y)'), arrow: true } as El3, axis3(WC, a3, 'fixed', 2.4, '3 at θ₂ = 0'),
  { k: 'path3', role: 'given', pts: CO_CURL.slice(0, -2) }, { k: 'arrow3', from: CO_CURL[CO_CURL.length - 3]!, to: CO_CURL[CO_CURL.length - 1]!, role: 'given', label: '+θ₂' },
];
const coA3 = (al: number): V3 => cl3([Math.cos(al * D), 0, Math.sin(al * D)]);
const coAngle = defineProbe<{ al: number }, number>({
  id: 'jacobian.collinear-axes-singularity/middle-angle', concept: 'jacobian.collinear-axes-singularity', pattern: 'set-value', prompt: 'Set θ₂ so axes 1 and 3 align.', difficulty: 3,
  generate: (r) => ({ al: r.pick([0, 30, -30, 45, -45]) }),
  scene: ({ al }) => scene3([...coWrist(coA3(al)), hudT(WV, -0.7, 0.85, 'joint 2 turns about y', 'given'), hudT(WV, -0.7, 0.68, `axis 3 tilt ${al}°`, 'accent'), hudT(WV, -0.7, 0.51, 'θ₂ = ?', 'accent')], WV),
  widget: () => ({ k: 'value', min: -180, max: 180, step: 15, start: 0, display: 'slider' }),
  live: ({ al }, p) => [axis3(WC, cl3(mulV(rotY(p * D), coA3(al))), 'pred', 2.6, `3 at ${n(p)}°`)],
  truth: ({ al }) => wrapD(al + 90),
  judge: (p, { al }) => { const e = Math.min(adiff(p, al + 90), adiff(p, al - 90)); return { ok: e <= 7.5, err: e }; },
  reveal: ({ al }) => [axis3(WC, cl3(mulV(rotY((al + 90) * D), coA3(al))), 'truth', 2.6, '3 on 1')],
  hints: ({ al }) => [
    [ring3(ad3(WC, [0, 0, 0.9]), 0.2), ring3(ad3(WC, sc3(coA3(al), 0.9)), 0.2)],
    [hudT(WV, 0.3, 0.85, 'axis 3 → vertical', 'hint')],
    [{ k: 'path3', role: 'hint', pts: Array.from({ length: 13 }, (_, k) => cl3(ad3(WC, sc3(mulV(rotY(((al + 90) * D * k) / 12), coA3(al)), 1.1)))) }],
    [hudT(WV, 0.3, 0.68, `90° from tilt ${al}°`, 'hint')],
  ],
  misconceptions: [{ test: (p, { al }) => al !== 0 && (adiff(p, 90) < 7.5 || adiff(p, -90) < 7.5), hint: () => [hudT(WV, 0.3, -0.6, 'axis 3 starts tilted', 'hint')] }],
});

const coLost = defineProbe<{ phi: number; order: number[] }, number>({
  id: 'jacobian.collinear-axes-singularity/lost-rotation', concept: 'jacobian.collinear-axes-singularity', pattern: 'pick-picture', prompt: 'Which rotation can’t the wrist make now?', difficulty: 3,
  generate: (r) => ({ phi: r.pick([0, 30, 60, 90, 120]), order: r.shuffle([0, 1, 2]) }),
  scene: ({ phi }) => {
    const a2 = cl3(mulV(rotZ(phi * D), [0, 1, 0]));
    return scene3([{ k: 'floor', size: 3, step: 0.5 }, { k: 'segment3', a: [0, 0, 0], b: ad3(WC, [0, 0, -0.3]), role: 'fixed', width: 4 }, axis3(WC, [0, 0, 1], 'accent', 2.6, '1 and 3'), axis3(WC, a2, 'accent', 2.0, '2'),
      { k: 'frame3', g: homog(rotZ(phi * D), WC), role: 'given', len: 0.6 }, hudT(WV, -0.7, 0.85, 'ZYZ wrist, θ₂ = 0', 'given'), hudT(WV, -0.7, 0.68, 'cards: top view', 'fixed')], WV);
  },
  widget: ({ phi, order }) => ({
    k: 'choice', options: order.map((o) => {
      const a = o === 1 ? phi + 90 : phi, hl: El2[] = o === 0 ? [...curl([0, 0], 0.7, 20, 300, 'accent', 'spin')] : [seg(mulP(u(a), -1.6), mulP(u(a), 1.6), 'accent', 3), ...curl(mulP(u(a), 1.3), 0.3, a + 100, a + 400, 'accent')];
      return card([-2.2, -1.9, 2.2, 1.9], dotAx([0, 0], 'fixed', 20), seg(mulP(u(phi + 90), -1.7), mulP(u(phi + 90), 1.7), 'fixed', 1.5, true), txt(mulP(u(phi + 90), -1.95), '2', 'fixed', 14), ...hl);
    }),
  }),
  truth: ({ order }) => order.indexOf(2),
  reveal: ({ phi }) => [axis3(WC, cl3(mulV(rotZ(phi * D), [1, 0, 0])), 'truth', 2.4, 'lost')],
  hints: ({ phi }) => [
    [ring3(ad3(WC, [0, 0, 1.0]), 0.25)],
    [hudT(WV, 0.3, 0.85, '1 and 3: same spin', 'hint')],
    [hudT(WV, 0.3, 0.68, 'only 2 directions', 'hint')],
    [nudge3(WC, ad3(WC, mulV(rotZ(phi * D), [0, 0.9, 0]) as unknown as V3), 'tilt about 2: ok')],
  ],
  misconceptions: [{ test: (k, { order }) => order[k] === 0, hint: () => [hudT(WV, 0.3, -0.6, 'joints 1, 3 both spin', 'hint')] }],
});

/** Side view of a yaw–roll arm on a mount turned by m (0 floor, 90 wall, 180 ceiling): everything rotates about the shoulder O. */
const CO_O: V2 = [0, 1.5];
const coRot = (m: number) => (p: V2): V2 => clP(rotP(p, m, CO_O));
const coPoseView = (m: number, L: number) => { const R = coRot(m); return fitV([R([-2.2, 0]), R([2.2, 0]), R([0, 4.4]), R([0, 0]), ...around(CO_O, L + 1.1)], 0.6, 7, 6); };
const coPose = defineProbe<{ p0: number; L: number; m: number }, number>({
  id: 'jacobian.collinear-axes-singularity/collinear-pose', concept: 'jacobian.collinear-axes-singularity', pattern: 'set-angle', prompt: 'Tilt the arm until two axes line up.', difficulty: 2,
  generate: (r) => ({ p0: r.pick([20, 30, 45, 140]), L: r.pick([2.2, 2.6]), m: r.pick([0, 30, -40, 90, 180]) }),
  scene: ({ L, m }) => {
    const R = coRot(m), v = coPoseView(m, L);
    return scene2(v, seg(R([-2.2, 0]), R([2.2, 0]), 'fixed', 2), poly([R([-0.3, 0]), R([0.3, 0]), R([0.3, 1.4]), R([-0.3, 1.4])], 'fixed', true, 1.5),
      seg(R([0, -0.4]), R([0, 4.4]), 'accent', 2, true), txt(R([0.6, 4.2]), 'yaw axis', 'accent', 14), dotAx(CO_O, 'given', 18),
      txt([v[2] - 1.3, v[1] + 0.4], 'side view', 'fixed', 14));
  },
  live: ({ L }, p) => { const d = u(p / D); return [seg(addP(CO_O, mulP(d, L)), addP(CO_O, mulP(d, L + 1.0)), 'pred', 2, true), txt(addP(CO_O, mulP(d, L + 1.35)), 'roll axis', 'pred', 14)]; },
  widget: ({ p0, L, m }) => ({ k: 'angle', center: CO_O, radius: L, start: (p0 + m) * D, snap: 5 * D }),
  truth: ({ m }) => wrapD(m + 90) * D,
  judge: (p, { m }) => { const e = lineDiff(p / D, m + 90); return { ok: e <= 8, err: e }; },
  reveal: ({ L, m }) => { const d = u(m + 90); return [seg(CO_O, addP(CO_O, mulP(d, L)), 'truth', 6), truthText(addP(CO_O, addP(mulP(d, L * 0.6), mulP(u(m), 1.0))), 'roll = yaw', 15)]; },
  hints: ({ p0, L, m }) => {
    const R = coRot(m), v = coPoseView(m, L), at = (k: number): V2 => [v[2] - 1.6, v[3] - 0.5 - 0.55 * k];
    return [[ring(CO_O, 0.4)], [note(at(0), 'roll: along link', 14)], [seg(R([0, -0.4]), R([0, 4.4]), 'hint', 3, true), note(at(1), 'yaw: this line', 14)], [...curl(CO_O, L * 0.6, p0 + m, p0 + m + (90 - p0) * 0.5, 'hint')]];
  },
  misconceptions: [
    { test: (p, { m }) => lineDiff(p / D, m) < 10, hint: ({ L, m }) => { const v = coPoseView(m, L); return [note([v[2] - 1.6, v[1] + 1.0], 'level is not aligned', 14)]; } },
    { test: (p, { m }) => m % 180 !== 0 && lineDiff(p / D, 90) < 8, hint: ({ L, m }) => { const v = coPoseView(m, L); return [note([v[2] - 1.6, v[1] + 1.0], 'the mount is turned', 14)]; } },
  ],
});

// Two hinge axes ⊙ seen end-on (top view, ω = +1 for both): column = (q_y, −q_x, 1). Equal columns ⇔ same line.
const CC_V: V4 = [-3.6, -3.2, 7.4, 3.2];
const ccCol = (q: V2) => [q[1], -q[0], 1];
const coCols = defineProbe<{ q1: V2 }, V2>({
  id: 'jacobian.collinear-axes-singularity/equal-columns', concept: 'jacobian.collinear-axes-singularity', pattern: 'place-point', prompt: 'Place axis 2 so its column equals column 1.', difficulty: 3,
  generate: (r) => { for (;;) { const q1: V2 = [r.int(-2, 2), r.int(-2, 2)]; if (q1[0] !== 0 && q1[1] !== 0 || r() < 0.3 && (q1[0] !== 0 || q1[1] !== 0)) return { q1 }; } },
  scene: ({ q1 }) => scene2(CC_V, grid(1, 1), fr(pose([0, 0], 0), 'fixed', 'S', 0.8), txt([-2.4, 2.8], 'top view', 'fixed', 14),
    txt([4.2, 2.8], 'col 1', 'given', 15), mat([3.75, 2.45], ccCol(q1).map((x) => [x]), 'given', 22), txt([5.9, 2.8], 'col 2', 'pred', 15),
    txt([4.6, -0.55], 'col 2 − col 1', 'given', 14), txt([4.9, -2.95], 'ω = +1 both', 'given', 13)),
  live: ({ q1 }, p) => { const c2 = ccCol(p), c1 = ccCol(q1); return [dotAx(p, 'pred', 24), mat([5.45, 2.45], c2.map((x) => [cl(x)]), 'pred', 22), mat([4.6, -0.9], c2.map((x, i) => [cl(x - c1[i]!)]), 'pred', 22)]; },
  widget: () => ({ k: 'point', start: [-2.5, -2.5], snap: 0.1 }),
  truth: ({ q1 }) => q1,
  tolerance: 0.2,
  reveal: ({ q1 }) => [dotAx(q1, 'truth', 30), truthText(addP(q1, [0, -0.65]), 'axis 1 here', 14), truthText([4.6, -2.35], 'difference 0', 15)],
  hints: ({ q1 }) => [
    [box([4.2, 1.9], 1.2, 1.3)],
    [note([1.8, 2.8], 'v = −ω × q', 15)],
    [circ([0, 0], lenP(q1), 'hint', true), note([1.8, 2.2], '|q| = |v|', 15)],
    [note([1.8, 1.6], 'q = (−v_y, v_x)', 15)],
  ],
  misconceptions: [
    { test: (p, { q1 }) => dst(p, q1) > 0.2 && Math.abs(lenP(p) - lenP(q1)) < 0.2 && dst(p, [q1[1], -q1[0]]) >= 0.2 && dst(p, mulP(q1, -1)) >= 0.2, hint: () => [note([1.8, -2.9], 'parallel is not enough', 15)] },
    { test: (p, { q1 }) => dst(p, [q1[1], -q1[0]]) < 0.2, hint: () => [note([1.8, -2.9], 'v is not q', 15)] },
    { test: (p, { q1 }) => dst(p, mulP(q1, -1)) < 0.2, hint: () => [note([1.8, -2.9], 'check the signs', 15)] },
  ],
});
P.push(coAngle, coLost, coPose, coCols);

// ═════════════ 20. three parallel coplanar axes ═════════════
/** Elbow arm whose second link is kinked: the wrist hinge sits 0.5 to one side (k = ±1) of the link's straight line. */
const CP_S: V2 = [0, 0.6];
const cpKink = (p: number, e: number, k: number, o: number) => {
  const E = addP(CP_S, mulP(u(p), 2)), K = addP(E, mulP(u(p + e), 1.6)), W = addP(K, mulP(u(p + e + 90 * k), o)), T = addP(W, mulP(u(p + e + 30), 0.9));
  return { E: clP(E), K: clP(K), W: clP(W), T: clP(T) };
};
/** Elbow angles that put shoulder, elbow and wrist on one line. */
const cpStar = (k: number, o: number) => -k * Math.atan2(o, 1.6) / D;
const cpView = (p: number) => { const E = addP(CP_S, mulP(u(p), 2)); return fitV([[0, 0], CP_S, ...around(E, 2.6), [0, 4.8]], 0.5, 7, 5.6); };
const cpArmEls = (p: number, e: number, k: number, o: number, role: Role, opacity = 1): El2[] => {
  const { E, K, W, T } = cpKink(p, e, k, o);
  return [arm([CP_S, E], role, { opacity }), { k: 'polyline', pts: [E, K, W], role, width: 7, opacity } as El2, { k: 'arm', pts: [W, T], role, opacity, base: false } as El2];
};
const cpAngle = defineProbe<{ p: number; e: number; k: number; o: number }, number>({
  id: 'jacobian.coplanar-parallel-singularity/elbow-angle', concept: 'jacobian.coplanar-parallel-singularity', pattern: 'set-value', prompt: 'Set the elbow: three axes coplanar.', difficulty: 2,
  generate: (r) => ({ p: r.pick([20, 35, 50]), e: r.sign() * r.pick([40, 60, 90, 120]), k: r.sign(), o: r.pick([0.4, 0.5, 0.7]) }),
  scene: ({ p, e, k, o }) => {
    const { E, W } = cpKink(p, e, k, o), v = cpView(p);
    return scene2(v, seg([v[0], 0], [v[2], 0], 'fixed', 2), ...cpArmEls(p, e, k, o, 'fixed', 0.35), dotAx(CP_S, 'accent', 18), txt(addP(CP_S, [-0.2, 0.55]), 'shoulder', 'accent', 13),
      txt(addP(E, [0.3, 0.5]), 'elbow', 'given', 13), txt(addP(W, [0.35, -0.5]), 'wrist', 'given', 13), txt([v[0] + 1.6, v[3] - 0.4], 'axes ⊙ ∥', 'given', 16));
  },
  live: ({ p, k, o }, e) => { const { E, W } = cpKink(p, e, k, o); return [...cpArmEls(p, e, k, o, 'pred'), dotAx(E, 'pred', 18), dotAx(W, 'pred', 18), seg(CP_S, W, 'pred', 1.2, true)]; },
  widget: ({ e }) => ({ k: 'value', min: -180, max: 180, step: 1, start: e, display: 'slider' }),
  truth: ({ k, o }) => cl(cpStar(k, o)),
  judge: (v, { k, o }) => { const t = cpStar(k, o), e = Math.min(adiff(v, t), adiff(v, t + 180)); return { ok: e <= 2.5, err: e }; },
  reveal: ({ p, k, o }) => { const { W } = cpKink(p, cpStar(k, o), k, o); return [...cpArmEls(p, cpStar(k, o), k, o, 'truth', 0.6), seg(addP(CP_S, mulP(u(p), -0.6)), addP(W, mulP(u(p), 0.8)), 'truth', 1.5, true), truthText([cpView(p)[0] + 1.6, cpView(p)[3] - 1.0], 'S, E, W in line', 15)]; },
  hints: ({ p, e, k, o }) => {
    const { E } = cpKink(p, e, k, o), v = cpView(p), at = (j: number): V2 => [v[0] + 1.6, v[3] - 1.0 - 0.55 * j], W0 = cpKink(p, cpStar(k, o), k, o).W;
    return [
      [ring(CP_S, 0.35), ring(E, 0.35)],
      [note(at(0), 'plane: a line here', 14)],
      [seg(addP(CP_S, mulP(u(p), -0.6)), addP(CP_S, mulP(u(p), 6)), 'hint', 1.5, true), note(at(1), 'wrist: on line', 14)],
      [mark(W0, 'wrist here'), note(at(2), 'link 2 is bent', 14)],
    ];
  },
  misconceptions: [
    { test: (v) => Math.min(Math.abs(v), Math.abs(Math.abs(v) - 180)) <= 2.5, hint: ({ p }) => [note([cpView(p)[0] + 1.6, cpView(p)[1] + 0.5], 'link 2 has a kink', 14)] },
    { test: (v) => Math.abs(Math.abs(v) - 90) < 3, hint: ({ p }) => [note([cpView(p)[0] + 1.6, cpView(p)[1] + 0.5], 'line up, not square', 14)] },
  ],
});

function cpPose(kind: number, a: number): V2[] {
  const S: V2 = [0, 0];
  if (kind === 0) return fk([2, 1.4, 1], [a, 0, 55]).pts;
  if (kind === 1) return fk([2, 1.4, 1], [a, 45, -45]).pts;
  if (kind === 2) return fk([2, 1.4, 1], [a, -60, 30]).pts;
  const E = mulP(u(a), 2), W = addP(E, mulP(u(a + 40), 1.4)), c = 1.4 * Math.cos(40 * D) + Math.sqrt(1.6 * 1.6 - (1.4 * Math.sin(40 * D)) ** 2);
  return [S, clP(E), clP(W), clP(addP(E, mulP(u(a), c)))];
}
const cpPick = defineProbe<{ a: number; order: number[] }, number>({
  id: 'jacobian.coplanar-parallel-singularity/singular-pose', concept: 'jacobian.coplanar-parallel-singularity', pattern: 'pick-picture', prompt: 'Which pose is singular?', difficulty: 3,
  generate: (r) => ({ a: r.pick([10, 20, 30]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ a }) => scene2([-1, -1.5, 8, 3.8], arm(fk([2, 1.4, 1], [a, 50, -20]).pts), txt([6, 3.0], 'hinges ⊙ ∥', 'given', 16), txt([6, 2.3], 'shoulder, elbow,', 'given', 14), txt([6, 1.8], 'wrist + tool', 'given', 14)),
  widget: ({ a, order }) => ({ k: 'choice', options: order.map((k) => { const pts = cpPose(k, a); return card(fitV(pts, 0.6, 3.5, 2.6), arm(pts)); }) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ a }) => { const pts = cpPose(0, a); return [arm(pts, 'truth', { opacity: 0.6 }), seg(addP(pts[0]!, mulP(u(a), -0.5)), addP(pts[2]!, mulP(u(a), 0.6)), 'truth', 2), ...pts.slice(0, 3).map((q) => circ(q, 0.3, 'truth')), truthText([6, 0.2], 'hinges collinear', 15)]; },
  hints: () => [[ring([6, 2.0], 0.9)], [note([6, 1.1], 'hinges only', 14)], [note([6, 0.5], 'tool tip: ignore', 14)], [note([6, -0.1], 'three in a row?', 14)]],
  misconceptions: [{ test: (k, { order }) => order[k] === 3, hint: () => [note([2, 3.4], 'the wrist is off line', 14)] }],
});

/** Straight three-hinge arm; the tool point P sits on the hinge line, 0.9 past the last link. */
const cpLostGeo = (phi: number) => {
  const { pts } = fk([1.6, 1.4, 0.9], [phi, 0, 0]), Pp = clP(addP(pts[3]!, mulP(u(phi), 0.9)));
  return { pts, Pp, ...legV([...pts, Pp, ...around(Pp, 2)], 0.6, 5, 5, 4) };
};
const cpLost = defineProbe<{ phi: number }, V2>({
  id: 'jacobian.coplanar-parallel-singularity/lost-velocity', concept: 'jacobian.coplanar-parallel-singularity', pattern: 'place-vector', prompt: 'Draw a velocity of P lost here.', difficulty: 3,
  generate: (r) => ({ phi: r.pick([0, 15, 30, 60, -20, 45]) }),
  scene: ({ phi }) => {
    const { pts, Pp, v, at } = cpLostGeo(phi);
    return scene2(v, grid(1), arm(pts), seg(pts[3]!, Pp, 'given', 6), pt(Pp, 'accent', 'P', 7), ...pts.slice(0, 3).map((q) => dotAx(q, 'accent', 18)), txt(at(0.2), 'hinges in line', 'given', 15), txt(at(1.0), 'P on the line', 'accent', 15));
  },
  widget: ({ phi }) => { const { Pp } = cpLostGeo(phi); return { k: 'vector', from: Pp, start: clP(addP(Pp, mulP(u(phi + 60), 1.2))), snap: 0.1 }; },
  truth: ({ phi }) => clP(addP(cpLostGeo(phi).Pp, mulP(u(phi), 1.5))),
  judge: (p, { phi }) => { const d = subP(p, cpLostGeo(phi).Pp); if (lenP(d) < 0.5) return { ok: false, err: 10 }; const e = lineDiff(angOf(d), phi); return { ok: e <= 10, err: e }; },
  reveal: ({ phi }) => { const { Pp } = cpLostGeo(phi); return [...dbl(addP(Pp, mulP(u(phi), -1.3)), addP(Pp, mulP(u(phi), 1.3)), 'truth'), txt(addP(Pp, mulP(u(phi - 90), 1.4)), 'along the line', 'truth')]; },
  hints: ({ phi }) => {
    const { pts, Pp, at } = cpLostGeo(phi);
    return [
      [...pts.slice(0, 3).map((q) => ring(q, 0.35)), ring(Pp, 0.35)],
      [note(at(2), 'hinge: ⊥ its lever', 14)],
      [...pts.slice(0, 3).map((q, i) => arr(Pp, addP(Pp, mulP(perpP(subP(Pp, q)), 0.22)), 'hint', i === 0 ? 'hinge 1' : undefined, 2))],
      [seg(addP(pts[0]!, mulP(u(phi), -1)), addP(Pp, mulP(u(phi), 1)), 'hint', 1.5, true), note(at(2.8), 'all ⊥ the line', 14)],
    ];
  },
  misconceptions: [{ test: (p, { phi }) => { const d = subP(p, cpLostGeo(phi).Pp); return lenP(d) >= 0.5 && lineDiff(angOf(d), phi + 90) < 15; }, hint: ({ phi }) => [note(cpLostGeo(phi).at(3.5), 'hinges do that one', 14)] }],
});
P.push(cpAngle, cpPick, cpLost);

// ═════════════ 21. four axes through one point ═════════════
const FI_K = ['through', 'through', 'parallel', 'misses', 'misses'];
function fiCard(k: number, a: number): Scene2 {
  const els: El2[] = [dotAx([0, 0], 'given', 22), txt([-0.9, 0.55], 'hinge', 'given', 13)];
  if (k === 0) els.push(...forceLine(mulP(u(a), -0.8), u(a), 1.0, 'accent', undefined, 4));
  else if (k === 1) els.push(...forceLine(mulP(u(a + 70), 0.9), u(a + 70 + 180), 1.0, 'accent', undefined, 4));
  else if (k === 2) els.push(dotAx(rotP([1.3, 0.6], a), 'accent', 26), txt(addP(rotP([1.3, 0.6], a), [0, 0.55]), 'F out', 'accent', 13));
  else if (k === 3) els.push(...forceLine(addP(mulP(u(a + 90), 1.0), mulP(u(a), -0.5)), u(a), 1.0, 'accent', undefined, 4));
  else els.push(...forceLine(addP(mulP(u(a - 90), 0.8), mulP(u(a + 40), -0.5)), u(a + 40), 1.0, 'accent', undefined, 4));
  return card([-2.4, -1.8, 2.4, 1.8], ...els);
}
const fiLines = defineProbe<{ a: number; ks: number[] }, number[]>({
  id: 'jacobian.four-intersecting-singularity/no-work-lines', concept: 'jacobian.four-intersecting-singularity', pattern: 'pick-picture', prompt: 'Pick forces doing no hinge work.', difficulty: 2,
  generate: (r) => { for (;;) { const ks = r.shuffle([0, 1, 2, 3, 4]).slice(0, 4); if (ks.some((k) => k < 3) && ks.some((k) => k >= 3)) return { a: r.pick([0, 20, 40, -20]), ks }; } },
  scene: () => scene2([-3, -2, 5, 2.4], dotAx([0, 0], 'given', 30), ...curl([0, 0], 0.8, 30, 300, 'accent', 'hinge turns'), txt([3, 1.4], 'axis ⊙ outward', 'given', 15), txt([3, 0.7], 'work = moment', 'given', 15), txt([3, 0.1], 'about the axis', 'given', 15)),
  widget: ({ a, ks }) => ({ k: 'pick', options: ks.map((k) => fiCard(k, a)) }),
  truth: ({ ks }) => ks.map((k, i) => (k < 3 ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([3, -1.2], 'hits the axis: 0', 16)],
  hints: () => [[ring([0, 0], 0.5)], [note([3, -0.6], 'lever = distance', 14)], [note([3, -1.2], 'line hits axis: 0', 14)], [note([3, -1.8], '∥ axis: 0 too', 14)]],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => ks[i]! >= 3), hint: () => [note([-1.5, 1.8], 'that line has a lever', 14)] },
    { test: (p, { ks }) => ks.includes(2) && !p.includes(ks.indexOf(2)), hint: () => [note([-1.5, 1.8], 'out-of-page force: no turn', 14)] },
  ],
});

const FI_GEN: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 0], [1, 0, 1], [0, 1, 1], [1, -1, 1]];
const FI_PLN: V3[] = [[1, 0, 0], [0, 1, 1], [1, 1, 1], [1, -1, -1], [2, 1, 1]];
const FIP: V3 = [0, 0, 1.4];
const FIV = cam(5.5, [0, 0, 1.2], -0.8, 0.35);
/** A curled arrow about the unit axis w at centre c (a turn about that axis), for 3D scenes. */
function curl3(c: V3, w: V3, r: number, role: El3['role'], label?: string): El3[] {
  const e1: V3 = Math.abs(w[2]) > 0.9 ? [1, 0, 0] : [0, 0, 1], cx = cross(w, e1), v = cl3(sc3(cx, r / norm(cx))), pts = circle3(c, w, v, 0, 290, 16);
  return [{ k: 'path3', pts: pts.slice(0, -2), role, width: 3 }, { k: 'arrow3', from: pts[pts.length - 3]!, to: pts[pts.length - 1]!, role, ...(label ? { label } : {}) }];
}
const fiTw = (dirs: readonly V3[]) => rank(transpose(dirs.map((d) => [...revoluteTwist(d, FIP)])), 1e-6);
const fiRank = defineProbe<{ dirs: V3[]; plane: boolean }, number>({
  id: 'jacobian.four-intersecting-singularity/rank-through-point', concept: 'jacobian.four-intersecting-singularity', pattern: 'count', prompt: 'Rank of these hinge twists?', difficulty: 3,
  generate: (r) => { const plane = r() < 0.3, k = r.int(2, 5); return { plane, dirs: r.shuffle(plane ? [...FI_PLN] : [...FI_GEN]).slice(0, Math.min(k, plane ? 5 : 7)).map((d) => cl3(normalize(d))) }; },
  scene: ({ dirs }) => scene3([{ k: 'floor', size: 3, step: 0.5 }, ...dirs.map((d, i) => axis3(FIP, d, 'accent', 2.6, `${i + 1}`)), { k: 'point3', at: FIP, role: 'given', size: 0.07, label: 'common point' },
    hudT(FIV, -0.7, 0.85, `${dirs.length} hinge axes`, 'given'), hudT(FIV, -0.7, 0.68, 'all meet here', 'given')], FIV),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ dirs }) => fiTw(dirs),
  reveal: ({ dirs }) => {
    const k = fiTw(dirs), E: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    // the turns the hinges can make: about each in-span direction through the common point
    const span = k === 3 ? E : k === 2 ? [dirs[0]!, cl3(normalize(dirs.find((d) => norm(cross(d, dirs[0]!)) > 1e-6)!))] : [dirs[0]!];
    return [hudT(FIV, 0.2, -0.75, `rank ${k}`, 'truth'), ...span.flatMap((w, j) => curl3(ad3(FIP, sc3(w, 0.9)), cl3(w), 0.25, 'truth', j === 0 ? `${k} ways to turn` : undefined))];
  },
  hints: ({ dirs }) => [[ring3(FIP, 0.25)], [hudT(FIV, 0.3, 0.85, 'one pivot point', 'hint')], [hudT(FIV, 0.3, 0.68, 'at most 3 such', 'hint')],
    [hudT(FIV, 0.3, 0.51, 'rest in plane?', 'hint'), { k: 'plane3', point: FIP, normal: cl3(normalize(cross(dirs[0]!, dirs[1]!))), size: 2.4, role: 'hint', opacity: 0.15 } as El3]],
  misconceptions: [{ test: (v, { dirs }) => v === dirs.length && dirs.length > 3, hint: () => [hudT(FIV, 0.3, -0.6, 'only 3 turn directions', 'hint')] }],
});

const fiAlign = defineProbe<{ q: number[]; psi: number }, number>({
  id: 'jacobian.four-intersecting-singularity/align-last-axis', concept: 'jacobian.four-intersecting-singularity', pattern: 'set-angle', prompt: 'Aim the last axis through the shoulder.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const q = [r.pick([20, 40]), r.pick([-50, -70, 60])], psi = r.pick([0, 30, 100, 150]), W = fk([2, 1.8], q, [0, 1.2]).pts[2]!;
      if (lineDiff(psi, angOf(subP([0, 1.2], W))) > 20) return { q, psi };
    }
  },
  scene: ({ q, psi }) => {
    const S: V2 = [0, 1.2], { pts } = fk([2, 1.8], q, S), W = pts[2]!;
    return scene2(fitV([...pts, [0, 0], ...around(W, 1.8), [0, 4]], 0.6, 7, 5), seg([-2, 0], [6, 0], 'fixed', 2), rect(-0.25, 0, 0.25, 1.2, 'fixed', true), arm(pts),
      seg([0, -0.2], [0, 4], 'accent', 1.5, true), dotAx(S, 'accent', 22), txt(addP(S, [-1.1, 0.35]), 'shoulder', 'accent', 13), dotAx(W, 'accent', 20), txt(addP(W, [0.6, -0.6]), 'wrist', 'accent', 13),
      seg(addP(S, mulP(u(q[0]!), -0.9)), addP(S, mulP(u(q[0]!), 1.4)), 'accent', 1.5, true), txt(addP(S, mulP(u(q[0]!), -1.25)), 'roll', 'accent', 13), txt(addP(S, [-1.1, -0.45]), '3 axes here', 'accent', 13),
      seg(addP(W, mulP(u(psi), -1.6)), addP(W, mulP(u(psi), 1.6)), 'fixed', 2, true));
  },
  widget: ({ q, psi }) => ({ k: 'angle', center: fk([2, 1.8], q, [0, 1.2]).pts[2]!, radius: 1.6, start: psi * D, snap: 2 * D }),
  truth: ({ q }) => { const W = fk([2, 1.8], q, [0, 1.2]).pts[2]!; return angOf(subP([0, 1.2], W)) * D; },
  judge: (p, { q }) => { const W = fk([2, 1.8], q, [0, 1.2]).pts[2]!, e = lineDiff(p / D, angOf(subP([0, 1.2], W))); return { ok: e <= 6, err: e }; },
  reveal: ({ q }) => {
    const S: V2 = [0, 1.2], W = fk([2, 1.8], q, S).pts[2]!;
    return [seg(W, S, 'truth', 2.5), seg([0, -0.2], [0, 4], 'truth', 1.5, true), seg(addP(S, mulP(u(q[0]!), -0.9)), addP(S, mulP(u(q[0]!), 1.4)), 'truth', 1.5, true), dotAx(S, 'truth', 22),
      { k: 'circle', c: S, r: 0.5, role: 'truth' }, truthText(addP(mulP(addP(W, S), 0.5), [0, -0.45]), '4 axes meet', 14)];
  },
  hints: ({ q }) => { const W = fk([2, 1.8], q, [0, 1.2]).pts[2]!; return [[ring([0, 1.2], 0.45)], [note(addP(W, [0, 1.3]), 'pivot at wrist', 14)], [note(addP(W, [0, 0.8]), 'aim at the ⊙', 14)], [seg(W, mulP(addP(W, [0, 1.2]), 0.5), 'hint', 2, true)]]; },
  misconceptions: [{ test: (p, { q }) => { const { pts } = fk([2, 1.8], q, [0, 1.2]); return lineDiff(p / D, angOf(subP(pts[1]!, pts[2]!))) < 6; }, hint: () => [note([3, 3.6], 'past the elbow', 14)] }],
});
P.push(fiLines, fiRank, fiAlign);

// ═════════════ elbow arm (yaw, shoulder, elbow + ZYZ-like wrist) ═════════════
const EA = { l0: 1, l1: 1.2, l2: 1.2 };
const EA_W: V3 = [0, EA.l1 + EA.l2, EA.l0];
const EA_TW: Twist[] = [revoluteTwist([0, 0, 1], [0, 0, 0]), revoluteTwist([1, 0, 0], [0, 0, EA.l0]), revoluteTwist([1, 0, 0], [0, EA.l1, EA.l0]),
  revoluteTwist([0, 1, 0], EA_W), revoluteTwist([1, 0, 0], EA_W), revoluteTwist([0, 1, 0], EA_W)];
type Ln = { p: V3; w: V3 };
const eaJ = (q: readonly number[]) => spatialJacobian(EA_TW, q.map((x) => x * D));
const eaRank = (q: readonly number[]) => rank(eaJ(q), 1e-6);
/** Current joint axes (point + unit direction) from the spatial Jacobian's columns. */
const eaLines = (q: readonly number[]): Ln[] => transpose(eaJ(q)).map((c) => { const s = screwOf(c as unknown as Twist); return { p: cl3(s.q), w: cl3(s.w) }; });
function eaPts(q: readonly number[]) {
  const rz = rotZ(q[0]! * D), a = q[1]! * D, b = (q[1]! + q[2]!) * D;
  const S: V3 = [0, 0, EA.l0], E = cl3(ad3(S, mulV(rz, [0, EA.l1 * Math.cos(a), EA.l1 * Math.sin(a)]))), W = cl3(ad3(E, mulV(rz, [0, EA.l2 * Math.cos(b), EA.l2 * Math.sin(b)])));
  const T = cl3(ad3(W, sc3(eaLines(q)[5]!.w, 0.55)));
  return { S, E, W, T, joints: [[0, 0, 0] as V3, S, E, W, T] };
}
const EA_LEN = [4.4, 1.6, 1.6, 2.2, 2.4, 2.6];
/** Axis i of the elbow arm at pose q, drawn as in eaEls. */
function eaAxis(q: readonly number[], i: number, role: El3['role'], label?: string, width?: number): El3 {
  const { S, E, W } = eaPts(q), at = [[0, 0, 0.5] as V3, S, E, W, W, W];
  return { ...axis3(at[i]!, eaLines(q)[i]!.w, role, EA_LEN[i]!, label), ...(width ? { width } : {}) };
}
function eaEls(q: readonly number[], labels = true): El3[] {
  const { joints } = eaPts(q);
  return [{ k: 'floor', size: 3, step: 0.5 }, { k: 'arm3', joints, role: 'given', width: 0.06 }, ...[0, 1, 2, 3, 4, 5].map((i) => eaAxis(q, i, 'accent', labels ? `${i + 1}` : undefined))];
}
const EAV = cam(8.6, [0, 0.9, 1.7], 0.35, 0.28);
// line geometry for the condition checks
const sub3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!];
const onLine = (x: readonly number[], l: Ln) => norm(cross(sub3(x, l.p), l.w)) < 1e-6;
const parL = (a: Ln, b: Ln) => norm(cross(a.w, b.w)) < 1e-6;
function meetL(a: Ln, b: Ln): V3 | null {
  const nn = cross(a.w, b.w), m = norm(nn); if (m < 1e-6) return null;
  const d = sub3(b.p, a.p); if (Math.abs(d[0] * nn[0]! + d[1] * nn[1]! + d[2] * nn[2]!) > 1e-6) return null;
  const c = cross(d, b.w), s = (c[0]! * nn[0]! + c[1]! * nn[1]! + c[2]! * nn[2]!) / (m * m);
  return ad3(a.p, sc3(a.w, s));
}
/**
 * Which classic singular conditions a set of hinge axes meets, with the axes that witness each.
 * Coincident axes are merged into one line first: "three ∥ coplanar", "four meet" and "four coplanar"
 * count distinct lines (two axes on one line are one line); "two collinear" is about the raw axes.
 */
function eaCondW(Ls: Ln[]): { c: boolean[]; wit: (number[] | null)[] } {
  const groups: number[][] = [];
  Ls.forEach((l, i) => { const g = groups.find((gr) => parL(Ls[gr[0]!]!, l) && onLine(l.p, Ls[gr[0]!]!)); if (g) g.push(i); else groups.push([i]); });
  const G = groups.map((g) => Ls[g[0]!]!), m = G.length, wit: (number[] | null)[] = [groups.find((g) => g.length >= 2) ?? null, null, null, null];
  const mem = (gs: number[]) => gs.flatMap((g) => groups[g]!).sort((a, b) => a - b);
  for (let i = 0; i < m; i++) for (let j = i + 1; j < m; j++) {
    const p = meetL(G[i]!, G[j]!);
    if (p && !wit[2]) { const on = G.map((l, k) => (onLine(p, l) ? k : -1)).filter((k) => k >= 0); if (on.length >= 4) wit[2] = mem(on); }
    for (let k = j + 1; k < m; k++) { const [a, b, c] = [G[i]!, G[j]!, G[k]!]; if (!wit[1] && parL(a, b) && parL(a, c) && rank([sub3(b.p, a.p), sub3(c.p, a.p), a.w], 1e-6) <= 2) wit[1] = mem([i, j, k]); }
  }
  for (let a = 0; a < m; a++) for (let b = a + 1; b < m; b++) for (let c = b + 1; c < m; c++) for (let d = c + 1; d < m; d++) {
    const ps = [a, b, c, d].flatMap((i) => [G[i]!.p, ad3(G[i]!.p, G[i]!.w)]);
    if (!wit[3] && rank(ps.slice(1).map((p) => sub3(p, ps[0]!)), 1e-6) <= 2) wit[3] = mem([a, b, c, d]);
  }
  return { c: wit.map((w) => w !== null), wit };
}
const eaConds = (Ls: Ln[]) => eaCondW(Ls).c;
/**
 * The tool motions the arm has lost at pose q, as twists at the wrist centre W: a basis of what J cannot make,
 * picked greedily from W's three translations (up, along hinge, forward) and three turns about lines through W.
 */
function eaLost(q: readonly number[]): { kind: 'move' | 'turn'; dir: V3 }[] {
  const W = eaPts(q).W, rz = rotZ(q[0]! * D), dirs: V3[] = [[0, 0, 1], cl3(mulV(rz, [1, 0, 0])), cl3(mulV(rz, [0, 1, 0]))];
  const Vw = eaWVel(q), r0 = rank(Vw, 1e-6), stuck = (d: V3) => rank([...Vw, d], 1e-6) > r0;
  const moves = dirs.map((d) => ({ kind: 'move' as const, dir: d, tw: [...d, 0, 0, 0] }));
  const cands = [...moves.filter((m) => stuck(m.dir)), ...dirs.map((d) => ({ kind: 'turn' as const, dir: d, tw: [...sc3(cross(d, W), -1), ...d] })), ...moves.filter((m) => !stuck(m.dir))];
  let M = transpose(eaJ(q)); const out: { kind: 'move' | 'turn'; dir: V3 }[] = [];
  for (const c of cands) { const M2 = [...M, c.tw]; if (rank(transpose(M2), 1e-6) > rank(transpose(M), 1e-6)) { out.push({ kind: c.kind, dir: c.dir }); M = M2; } }
  return out;
}
/** Velocities of the wrist centre W from each joint at unit rate (v + ω × W of each column). */
const eaWVel = (q: readonly number[]): V3[] => { const W = eaPts(q).W; return transpose(eaJ(q)).map((c) => cl3(ad3(c.slice(0, 3), cross(c.slice(3, 6), W)))); };
/** Draw lost motions at W: an arrow for a lost move, a curl for a lost turn. */
function eaLostEls(q: readonly number[], role: El3['role'], labels: boolean): El3[] {
  const W = eaPts(q).W;
  return eaLost(q).flatMap((l, i) => {
    const lab = labels ? `lost ${i + 1}` : undefined;
    if (l.kind === 'move') return [{ k: 'arrow3', from: W, to: ad3(W, sc3(l.dir, 1.0)), role, width: 4, ...(lab ? { label: lab } : {}) } as El3];
    const e1: V3 = Math.abs(l.dir[2]) > 0.9 ? [1, 0, 0] : [0, 0, 1], v = cl3(sc3(cross(l.dir, e1), 0.3 / norm(cross(l.dir, e1)))), pts = circle3(ad3(W, sc3(l.dir, 0.55)), l.dir, v, 0, 290, 16);
    return [{ k: 'path3', pts: pts.slice(0, -2), role, width: 3 } as El3, { k: 'arrow3', from: pts[pts.length - 3]!, to: pts[pts.length - 1]!, role, ...(lab ? { label: lab } : {}) } as El3];
  });
}
/** Oblique 2D icon of the elbow arm with short axis strokes. */
function eaIcon(q: readonly number[], hl: number[] = []): El2[] {
  const { joints } = eaPts(q), Ls = eaLines(q), at = [[0, 0, 0.5] as V3, ...joints.slice(1, 4), joints[3]!, joints[3]!];
  return [seg(ob([0, -0.5, 0]), ob([0, 3, 0]), 'fixed', 1.5), arm(joints.map((j) => ob(j))),
    ...Ls.map((l, i) => obLine(at[i]!, l.w, i === 0 ? 1.1 : 0.75, hl.includes(i) ? 'accent' : 'fixed', hl.includes(i) ? 2.5 : 1.5, true))];
}

// ═════════════ 22. several conditions at once ═════════════
const CB_POSES = [[0, 90, 0, 0, 90, 0], [0, 90, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], [0, 60, 60, 0, 0, 0], [0, 90, 0, 30, 60, 0], [0, 20, 70, 0, 0, 0]];
const cbRank = defineProbe<{ q: number[]; yaw: number }, number>({
  id: 'jacobian.combined-singularities/rank-of-pose', concept: 'jacobian.combined-singularities', pattern: 'count', prompt: 'Rank of this arm’s Jacobian here?', difficulty: 4,
  generate: (r) => { const q = [...r.pick(CB_POSES)]; q[0] = r.pick([0, 30, -30]); return { q, yaw: q[0]! }; },
  scene: ({ q }) => scene3([...eaEls(q), hudT(EAV, -0.75, 0.85, 'six hinges', 'given'), hudT(EAV, -0.75, 0.68, 'lines: their axes', 'fixed')], EAV),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ q }) => eaRank(q),
  reveal: ({ q }) => [...eaLostEls(q, 'truth', true), hudT(EAV, 0.25, -0.75, `rank ${eaRank(q)}: lost ${6 - eaRank(q)}`, 'truth')],
  hints: ({ q }) => {
    const c = eaConds(eaLines(q)), names = ['collinear pair', 'three ∥ coplanar', 'four meet'].filter((_, i) => c[i]);
    return [[ring3(eaPts(q).W, 0.3)], [hudT(EAV, 0.3, 0.85, names[0] ?? 'look for overlaps', 'hint')], [hudT(EAV, 0.3, 0.68, names[1] ?? 'shared losses: once', 'hint')],
      [...eaLostEls(q, 'hint', false), hudT(EAV, 0.3, 0.51, 'count lost motions', 'hint')]];
  },
  misconceptions: [{ test: (v, { q }) => { const k = eaConds(eaLines(q)).slice(0, 3).filter(Boolean).length; return v === 6 - k && v !== eaRank(q); }, hint: () => [hudT(EAV, 0.3, -0.6, 'conditions can overlap', 'hint')] }],
});

const CB_NAMES = ['two collinear', 'three ∥ coplanar', 'four meet', 'four coplanar'];
const CB_PICK = [[0, 90, 0, 0, 90, 0], [20, 0, 0, 0, 0, 0], [0, 0, 0, 0, 90, 0], [0, 20, -60, 10, 0, 0], [0, 60, 60, 0, 90, 0], [0, 60, 60, 0, 0, 0], [0, 30, 0, 0, 90, 0], [0, 20, 70, 0, 0, 0], [0, 90, 0, 30, 60, 0], [10, 45, 90, 20, 60, 0]]
  .filter((q) => eaConds(eaLines(q)).some(Boolean));
function cbIcon(k: number): El2[] {
  if (k === 0) return [seg([-1.5, 0], [1.5, 0], 'accent', 3, true), seg([-0.4, 0.12], [1.4, 0.12], 'accent', 3, true)];
  if (k === 1) return [-0.6, 0, 0.6].map((y, i) => seg([-1.4 + 0.3 * i, y], [1.4 + 0.3 * i, y], 'accent', 2.5, true));
  if (k === 2) return [0, 45, 90, 135].map((a) => seg(mulP(u(a), -1.2), mulP(u(a), 1.2), 'accent', 2.5, true));
  return [poly([[-1.8, -0.9], [1.4, -0.9], [1.8, 0.9], [-1.4, 0.9]], 'fixed', false, 1), ...[[-1.3, -0.5, 1.2, 0.6], [-1.2, 0.5, 1.4, -0.4], [-0.6, -0.7, -0.2, 0.7], [0.5, -0.7, 0.9, 0.7]].map(([a, b, c, d]) => seg([a!, b!], [c!, d!], 'accent', 2.5, true))];
}
const CB_TAG = ['collinear', '∥ coplanar', 'meet', 'coplanar'];
const cbConds = defineProbe<{ q: number[] }, number[]>({
  id: 'jacobian.combined-singularities/paint-conditions', concept: 'jacobian.combined-singularities', pattern: 'pick-picture', prompt: 'Pick every condition this pose meets.', difficulty: 4,
  generate: (r) => ({ q: [...r.pick(CB_PICK)] }),
  scene: ({ q }) => scene3([...eaEls(q), hudT(EAV, -0.75, 0.85, 'hinge axes', 'given'), hudT(EAV, -0.75, 0.68, 'one line: once', 'fixed')], EAV),
  widget: () => ({ k: 'pick', options: CB_NAMES.map((nm, k) => card([-2.4, -1.9, 2.4, 1.9], ...cbIcon(k), txt([0, -1.5], nm, 'given', 16))) }),
  truth: ({ q }) => eaConds(eaLines(q)).map((c, i) => (c ? i : -1)).filter((i) => i >= 0),
  reveal: ({ q }) => {
    const { wit } = eaCondW(eaLines(q)), on = wit.map((w, k) => [w, k] as const).filter(([w]) => w);
    return [...[...new Set(on.flatMap(([w]) => w!))].map((i) => eaAxis(q, i, 'truth', undefined, 3)),
      ...on.map(([w, k], j) => hudT(EAV, 0.25, -0.3 - 0.15 * j, `${w!.map((i) => i + 1).join(',')} ${CB_TAG[k]}`, 'truth')), hudT(EAV, 0.25, -0.9, `rank ${eaRank(q)}`, 'truth')];
  },
  hints: ({ q }) => {
    const { wit } = eaCondW(eaLines(q)), on = wit.filter((w): w is number[] => !!w), hl = (w: number[] | undefined) => (w ?? []).map((i) => eaAxis(q, i, 'hint', undefined, 3));
    return [
      [ring3(eaPts(q).W, 0.3), ring3(eaPts(q).S, 0.3)],
      [...hl(on[0]), hudT(EAV, 0.3, 0.85, 'these axes: which?', 'hint')],
      [...hl(on[1]), hudT(EAV, 0.3, 0.68, on[1] ? 'and these?' : 'one line: once', 'hint')],
      [...hl(on.slice(2).flat()), hudT(EAV, 0.3, 0.51, on.length > 2 ? 'and these?' : 'check the others', 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { q }) => p.length === 1 && eaConds(eaLines(q)).filter(Boolean).length > 1, hint: () => [hudT(EAV, 0.3, -0.6, 'more than one holds', 'hint')] },
    { test: (p, { q }) => p.some((k) => !eaConds(eaLines(q))[k]), hint: () => [hudT(EAV, 0.3, -0.6, 'coincident axes: one line', 'hint')] },
  ],
});

const CB_LOST = ['up', 'along hinge', 'forward', 'up + side'];
const CB_LP = [[0, 90, 0, 0, 90, 0], [0, 0, 0, 0, 0, 0]];
const cbLQ = (yaw: number, ps: number) => { const q = [...CB_LP[ps]!]; q[0] = yaw; return q; };
/** Candidate directions for the wrist centre W: up, along hinge 2, forward (horizontal, along the arm's plane), up and sideways. */
const cbDirs = (yaw: number): V3[] => { const rz = rotZ(yaw * D), x = mulV(rz, [1, 0, 0]), y = mulV(rz, [0, 1, 0]); return [[0, 0, 1], cl3(x), cl3(y), cl3(sc3(ad3(x, [0, 0, 1]), Math.SQRT1_2))]; };
/** Which candidate directions W cannot move in: not in the span of W's velocities from the six joints. */
const cbLostK = (yaw: number, ps: number) => { const Vw = eaWVel(cbLQ(yaw, ps)), r0 = rank(Vw, 1e-6); return cbDirs(yaw).map((d) => rank([...Vw, d], 1e-6) > r0); };
function cbLostCard(q: readonly number[], k: number): Scene2 {
  const { joints, W } = eaPts(q), rz = rotZ(q[0]! * D), Wo = ob(W), dir = cbDirs(q[0]!)[k]!;
  const els: El2[] = [seg(ob([0, -0.5, 0]), ob([0, 3, 0]), 'fixed', 1.5), arm(joints.slice(0, 4).map((j) => ob(j)), 'fixed', { opacity: 0.7 }), obLine(joints[1]!, mulV(rz, [1, 0, 0]), 0.6, 'fixed', 1.5, true), pt(Wo, 'given', undefined, 6),
    arr(Wo, ob(ad3(W, sc3(dir, 1.1))), 'accent', undefined, 3)];
  const f = fitV([...joints.map((j) => ob(j)), ob([0, -0.6, 0]), ob([0, 3, 0]), ...around(Wo, 1.4)], 0.5, 4, 4);
  return card(f, ...els, txt([f[0] + 1.1, f[3] - 0.35], CB_LOST[k]!, 'accent', 15));
}
const cbLost = defineProbe<{ yaw: number; ps: number; order: number[] }, number[]>({
  id: 'jacobian.combined-singularities/lost-directions', concept: 'jacobian.combined-singularities', pattern: 'pick-picture', prompt: 'Pick the directions the wrist centre can’t move.', difficulty: 3,
  generate: (r) => ({ yaw: r.pick([0, 20, -20, 40]), ps: r.int(0, 1), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ yaw, ps }) => { const q = cbLQ(yaw, ps); return scene3([...eaEls(q), hudT(EAV, -0.75, 0.85, ps === 0 ? 'straight up' : 'stretched out', 'given'), hudT(EAV, -0.75, 0.68, 'wrist centre ●', 'given'), { k: 'point3', at: eaPts(q).W, role: 'given', size: 0.07 }], EAV); },
  widget: ({ yaw, ps, order }) => ({ k: 'pick', options: order.map((k) => cbLostCard(cbLQ(yaw, ps), k)) }),
  truth: ({ yaw, ps, order }) => { const lost = cbLostK(yaw, ps); return order.map((k, i) => (lost[k] ? i : -1)).filter((i) => i >= 0); },
  reveal: ({ yaw, ps }) => {
    const W = eaPts(cbLQ(yaw, ps)).W, lost = cbLostK(yaw, ps), dirs = cbDirs(yaw);
    return [...dirs.flatMap((d, k) => (lost[k] ? [{ k: 'arrow3', from: W, to: ad3(W, sc3(d, 1.0)), role: 'truth', width: 4, label: CB_LOST[k] } as El3] : [])), hudT(EAV, 0.45, 0.85, 'blue: lost', 'truth')];
  },
  hints: ({ yaw, ps }) => {
    const q = cbLQ(yaw, ps), W = eaPts(q).W;
    return [[ring3(W, 0.3)], [hudT(EAV, 0.3, 0.85, 'yaw: W on axis?', 'hint')], [hudT(EAV, 0.3, 0.68, 'wrist joints: W stays', 'hint')], [hudT(EAV, 0.3, 0.51, 'hinges 2, 3: ⊥ arm', 'hint')]];
  },
  misconceptions: [
    { test: (p, { yaw, ps, order }) => p.some((i) => !cbLostK(yaw, ps)[order[i]!] && order[i] === 0), hint: () => [hudT(EAV, 0.3, -0.6, 'the shoulder lifts it', 'hint')] },
    { test: (p, { yaw, ps, order }) => p.some((i) => !cbLostK(yaw, ps)[order[i]!] && order[i] === 1), hint: () => [hudT(EAV, 0.3, -0.6, 'yaw swings it sideways', 'hint')] },
    { test: (p, { yaw, ps, order }) => p.some((i) => !cbLostK(yaw, ps)[order[i]!] && order[i] === 2), hint: () => [hudT(EAV, 0.3, -0.6, 'the elbow pushes it forward', 'hint')] },
  ],
});
P.push(cbRank, cbConds, cbLost);

// ═════════════ 23. four hinge axes in one plane ═════════════
const FC_GEN: [number, number, number][] = [[-1, 0, 90], [1, 0.5, 30], [0, -1, 0], [0.5, 1, 135], [-0.5, -0.6, 60]];
const fcLine = ([x, y, a]: readonly number[]): Ln => ({ p: [x!, y!, 0], w: cl3([Math.cos(a! * D), Math.sin(a! * D), 0]) });
const FCV = cam(6.5, [0, 0, 0.3], -0.75, 0.6);
const fcEls = (ls: readonly (readonly number[])[]): El3[] => [{ k: 'plane3', point: [0, 0, 0], normal: [0, 0, 1], size: 2.6, role: 'fixed', opacity: 0.15 },
  ...ls.map((l, i) => { const L = fcLine(l); return axis3(L.p, L.w, 'accent', 4.2, `${i + 1}`); })];
const fcRankOf = (ls: readonly (readonly number[])[]) => rank(transpose(ls.map((l) => { const L = fcLine(l); return [...revoluteTwist(L.w, L.p)]; })), 1e-6);
type FcK = 'gen' | 'par' | 'pt';
const fcRank = defineProbe<{ ls: number[][]; kind: FcK }, number>({
  id: 'jacobian.four-coplanar-singularity/rank-table', concept: 'jacobian.four-coplanar-singularity', pattern: 'count', prompt: 'Rank of these hinge twists?', difficulty: 3,
  generate: (r) => {
    const x = r();
    if (x < 0.2) { const c = r.pick([[0, 0], [0.5, -0.3], [-0.4, 0.4]]), k = r.int(3, 4); return { kind: 'pt' as FcK, ls: r.shuffle([0, 45, 90, 135]).slice(0, k).map((a) => [c[0]!, c[1]!, a]) }; }
    if (x < 0.45) { const a = r.pick([0, 30, 60, 90]), k = r.int(3, 4); return { kind: 'par' as FcK, ls: [-1.2, -0.4, 0.4, 1.2].slice(0, k).map((o) => [cl(-o * Math.sin(a * D)), cl(o * Math.cos(a * D)), a]) }; }
    return { kind: 'gen' as FcK, ls: r.shuffle(FC_GEN.map((l) => [...l])).slice(0, r.int(2, 5)) };
  },
  scene: ({ ls }) => scene3([...fcEls(ls), hudT(FCV, -0.7, 0.85, `${ls.length} hinges`, 'given'), hudT(FCV, -0.7, 0.68, 'all on table', 'given')], FCV),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ ls }) => fcRankOf(ls),
  reveal: ({ ls }) => {
    const k = fcRankOf(ls);
    const motions: El3[] = k === 3
      ? [{ k: 'arrow3', from: [0, 0, 0], to: [0, 0, 1.0], role: 'truth', label: 'lift' }, ...curl3([1.3, 0, 0.05], [1, 0, 0], 0.3, 'truth', 'tilt'), ...curl3([0, 1.3, 0.05], [0, 1, 0], 0.3, 'truth', 'tilt')]
      : ls.slice(0, 2).flatMap((l, j) => { const L = fcLine(l); return curl3(ad3(L.p, sc3(L.w, 0.9 + 0.6 * j)), L.w, 0.3, 'truth', j === 0 ? 'only these' : undefined); });
    return [hudT(FCV, 0.25, -0.75, `rank ${k}`, 'truth'), ...motions];
  },
  hints: () => [
    [{ k: 'plane3', point: [0, 0, 0.01], normal: [0, 0, 1], size: 2.8, role: 'hint', opacity: 0.2 }, hudT(FCV, 0.3, 0.85, 'all in table', 'hint')],
    [{ k: 'arrow3', from: [0, 0, 0], to: [0, 0, 1.0], role: 'hint', label: 'lift' }, hudT(FCV, 0.3, 0.68, 'table points: rise', 'hint')],
    [...curl3([1.3, 0, 0.05], [1, 0, 0], 0.3, 'hint', 'tilt'), ...curl3([0, 1.3, 0.05], [0, 1, 0], 0.3, 'hint', 'tilt'), hudT(FCV, 0.3, 0.51, '3 motions at most', 'hint')],
    [hudT(FCV, 0.3, 0.34, 'all ∥? one point?', 'hint')],
  ],
  misconceptions: [
    { test: (v, { ls }) => v === ls.length && ls.length > 3, hint: () => [hudT(FCV, 0.3, -0.6, 'at most three', 'hint')] },
    { test: (v, { kind }) => kind === 'pt' && v === 3, hint: () => [hudT(FCV, 0.3, -0.6, 'one point: no lift there', 'hint')] },
    { test: (v, { kind }) => kind === 'par' && v === 3, hint: () => [hudT(FCV, 0.3, -0.6, 'parallel: one tilt only', 'hint')] },
  ],
});

const FC_YES = [[0, 0, 0, 0, 90, 0], [0, 30, 0, 0, 90, 0], [30, 0, 0, 0, 90, 0]];
const FC_NO = [[0, 20, -60, 10, 70, 0], [0, 60, 60, 0, 90, 0], [0, 30, -60, 30, 60, 0], [0, 45, -90, 20, 50, 0]];
/** The four axes of pose q that come closest to one plane (least spread off their best-fit plane). */
function fcNear(q: readonly number[]): number[] {
  const Ls = eaLines(q), wit = eaCondW(Ls).wit[3];
  if (wit) return wit.slice(0, 4);
  let best: number[] = [0, 1, 2, 3], bv = Infinity;
  for (let a = 0; a < 6; a++) for (let b = a + 1; b < 6; b++) for (let c = b + 1; c < 6; c++) for (let d = c + 1; d < 6; d++) {
    const ps = [a, b, c, d].flatMap((i) => [Ls[i]!.p, ad3(Ls[i]!.p, Ls[i]!.w)]), m = sc3(ps.reduce((x, y) => ad3(x, y), [0, 0, 0] as V3), 1 / ps.length);
    let v = Infinity;
    for (let ti = 0; ti <= 30; ti++) for (let pj = 0; pj < 60; pj++) {
      const th = (ti / 30) * Math.PI, ph = (pj / 60) * 2 * Math.PI, nn = [Math.sin(th) * Math.cos(ph), Math.sin(th) * Math.sin(ph), Math.cos(th)];
      v = Math.min(v, ps.reduce((sum, x) => sum + dot3(sub3(x, m), nn) ** 2, 0));
    }
    if (v < bv) { bv = v; best = [a, b, c, d]; }
  }
  return best;
}
const fcPick = defineProbe<{ yes: number[]; no: number[][]; order: number[] }, number>({
  id: 'jacobian.four-coplanar-singularity/pick-pose', concept: 'jacobian.four-coplanar-singularity', pattern: 'pick-picture', prompt: 'Which pose has four coplanar axes?', difficulty: 4,
  generate: (r) => ({ yes: [...r.pick(FC_YES)], no: r.shuffle(FC_NO.map((q) => [...q])).slice(0, 2), order: r.shuffle([0, 1, 2]) }),
  scene: () => scene3([...fcEls(FC_GEN.slice(0, 4)), hudT(FCV, -0.7, 0.85, 'like these:', 'given'), hudT(FCV, -0.7, 0.68, 'four in a plane', 'accent'), hudT(FCV, -0.7, 0.51, 'parallel or not', 'given'), hudT(FCV, 0.3, 0.85, 'cards: 4 axes lit', 'fixed')], FCV),
  widget: ({ yes, no, order }) => ({ k: 'choice', tall: true, options: order.map((o) => { const q = o === 0 ? yes : no[o - 1]!, els = eaIcon(q, fcNear(q)); return card(fitV(eaPts(q).joints.map((j) => ob(j)).concat([ob([0, -0.6, 0]), ob([0, 3, 0])]), 0.7, 3.4, 4), ...els); }) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ yes }) => {
    const w = eaCondW(eaLines(yes)).wit[3]!, off: V3 = [0, -2.6, 0], Ls = eaLines(yes), { joints } = eaPts(yes), pts = w.map((i) => ad3(Ls[i]!.p, off));
    const P8 = w.flatMap((i) => [Ls[i]!.p, ad3(Ls[i]!.p, Ls[i]!.w)]), dv = P8.slice(1).map((p) => sub3(p, P8[0]!));
    const nn = dv.flatMap((a) => dv.map((b) => cross(a, b))).reduce((m, c) => (norm(c) > norm(m) ? c : m), [0, 0, 1]);
    return [{ k: 'arm3', joints: joints.map((j) => ad3(j, off)), role: 'truth', width: 0.05, opacity: 0.8 } as El3, { k: 'plane3', point: pts[0]!, normal: cl3(sc3(nn, 1 / norm(nn))), size: 2.2, role: 'truth', opacity: 0.15 } as El3,
      ...w.map((i) => axis3(ad3(Ls[i]!.p, off), Ls[i]!.w, 'truth', 2.4, `${i + 1}`)), hudT(FCV, 0.25, -0.75, `${w.map((i) => i + 1).join(',')}: one plane`, 'truth')];
  },
  hints: () => [[ring3([0, 0, 0], 0.4)], [hudT(FCV, 0.3, 0.85, 'parallel hinges first', 'hint')], [hudT(FCV, 0.3, 0.68, 'a plane holds them?', 'hint')], [hudT(FCV, 0.3, 0.51, 'roll inside too?', 'hint')]],
  misconceptions: [{ test: (k, { order, no }) => order[k]! > 0 && no[order[k]! - 1]![2] !== 0 && Math.abs(no[order[k]! - 1]![2]!) < 70, hint: () => [hudT(FCV, 0.3, -0.6, 'bent elbow breaks it', 'hint')] }],
});
const fcCheck = () => { for (const q of FC_YES) if (!eaConds(eaLines(q))[3]) throw new Error('fc yes'); for (const q of FC_NO) if (eaConds(eaLines(q))[3]) throw new Error('fc no'); };
fcCheck();

const FC_P: V3[] = [[0.6, -0.4, 0], [-0.5, 0.7, 0], [0.8, 0.8, 0], [-0.6, -0.8, 0]];
const fcVel = defineProbe<{ ls: number[][]; P: V3 }, V3>({
  id: 'jacobian.four-coplanar-singularity/cannot-produce', concept: 'jacobian.four-coplanar-singularity', pattern: 'place-point', prompt: 'Place v’s tip: a velocity P can’t have.', difficulty: 3,
  generate: (r) => ({ ls: r.shuffle(FC_GEN.map((l) => [...l])).slice(0, 4), P: r.pick(FC_P) }),
  scene: ({ ls, P }) => scene3([...fcEls(ls), { k: 'point3', at: P, role: 'given', size: 0.08, label: 'P' }, hudT(FCV, -0.7, 0.85, 'P on the table', 'given'), hudT(FCV, -0.7, 0.68, 'tip = P + v', 'fixed')], FCV),
  widget: ({ P }) => ({ k: 'point3', start: ad3(P, [0, 0, 1]) }),
  truth: ({ P }) => ad3(P, [-1.2, 1.2, 0]),
  judge: (p, { P }) => { const h = Math.hypot(p[0] - P[0], p[1] - P[1]); return { ok: h >= 0.3, err: Math.max(0, 0.3 - h) }; },
  reveal: ({ P }) => [{ k: 'arrow3', from: P, to: ad3(P, [-1.2, 1.2, 0]), role: 'truth', label: 'in the plane' }],
  hints: ({ P }) => [[ring3(P, 0.3)], [hudT(FCV, 0.3, 0.85, 'one hinge: v = ω × r', 'hint')], [hudT(FCV, 0.3, 0.68, 'ω, r in the plane', 'hint')], [{ k: 'arrow3', from: P, to: ad3(P, [0, 0, 1.0]), role: 'hint', label: "one hinge: ↑" }]],
  misconceptions: [{ test: (p, { P }) => Math.hypot(p[0] - P[0], p[1] - P[1]) < 0.3, hint: () => [hudT(FCV, 0.3, -0.6, 'vertical is reachable', 'hint')] }],
});
P.push(fcRank, fcPick, fcVel);

// ═════════════ 24. six axes cross one line ═════════════
const CL_Q = (phi: number, e: number, rho: number) => [phi, e, 0, rho, 60, 0];
const clLineD = (q: number[], p: readonly number[]) => { const { S, W } = eaPts(q), d = sub3(W, S), m = norm(d); return norm(cross(sub3(p, S), d)) / m; };
const clLine = defineProbe<{ q: number[] }, V3>({
  id: 'jacobian.common-line-singularity/common-line', concept: 'jacobian.common-line-singularity', pattern: 'place-point', prompt: 'Place a second point on the common line.', difficulty: 4,
  generate: (r) => ({ q: CL_Q(r.pick([0, 30, -30]), r.pick([0, 20, 30]), r.pick([20, -30])) }),
  scene: ({ q }) => { const { W } = eaPts(q); return scene3([...eaEls(q), { k: 'point3', at: W, role: 'given', size: 0.08, label: 'point 1' }, hudT(EAV, -0.75, 0.85, 'one line crosses', 'given'), hudT(EAV, -0.75, 0.68, 'all six axes', 'given')], EAV); },
  widget: ({ q }) => ({ k: 'point3', start: ad3(eaPts(q).W, [0, 0, 1]) }),
  truth: ({ q }) => eaPts(q).S,
  judge: (p, { q }) => { const e = clLineD(q, p), far = d3(p, eaPts(q).W); return { ok: e <= 0.25 && far >= 0.5, err: far < 0.5 ? 1 : e }; },
  reveal: ({ q }) => { const { S, E, W } = eaPts(q), d = sub3(W, S); return [axis3(S, cl3(sc3(d, 1 / norm(d))), 'truth', 6, 'common line'), ...([[S, '1,2'], [E, '3'], [W, '4,5,6']] as [V3, string][]).map(([at, l]) => ({ k: 'point3', at, role: 'truth', size: 0.09, label: l } as El3))]; },
  hints: ({ q }) => { const { S, E } = eaPts(q); return [[ring3(S, 0.3)], [hudT(EAV, 0.3, 0.85, 'axes 1, 2 meet', 'hint')], [hudT(EAV, 0.3, 0.68, 'arm is straight', 'hint')], [ring3(E, 0.25), hudT(EAV, 0.3, 0.51, 'elbow on it', 'hint')]]; },
  misconceptions: [{ test: (p, { q }) => d3(p, eaPts(q).W) < 0.5, hint: () => [hudT(EAV, 0.3, -0.6, 'that is point 1', 'hint')] }],
});

/** Joint torques of a planar force (in the arm's plane, yaw 0) for the elbow arm. */
function clTorques(q: number[], at: V2, dir: V2): number[] {
  const r: V3 = [0, at[0], at[1]], f: V3 = [0, dir[0], dir[1]], m = cross(r, f);
  return transpose(eaJ(q)).map((c) => c[0]! * f[0] + c[1]! * f[1] + c[2]! * f[2] + c[3]! * m[0]! + c[4]! * m[1]! + c[5]! * m[2]!);
}
function clForce(k: number, e: number): { at: V2; dir: V2 } {
  const S: V2 = [0, EA.l0], d = u(e), W = addP(S, mulP(d, EA.l1 + EA.l2));
  if (k === 0) return { at: addP(W, mulP(d, 0.3)), dir: d };
  if (k === 1) return { at: W, dir: perpP(d) };
  if (k === 2) return { at: addP(S, [0, 0.5]), dir: [0, 1] };
  return { at: addP(addP(W, mulP(d, -0.8)), mulP(perpP(d), 0.55)), dir: d };
}
const clWrench = defineProbe<{ e: number; rho: number; order: number[] }, number>({
  id: 'jacobian.common-line-singularity/zero-torque-wrench', concept: 'jacobian.common-line-singularity', pattern: 'pick-picture', prompt: 'Which push needs no joint torque?', difficulty: 4,
  generate: (r) => ({ e: r.pick([0, 15, 30]), rho: r.pick([20, -30]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ e, rho }) => scene3([...eaEls(CL_Q(0, e, rho)), hudT(EAV, -0.75, 0.85, 'stretched arm', 'given'), hudT(EAV, -0.75, 0.68, 'cards: side view', 'fixed')], EAV),
  widget: ({ e, order }) => ({
    k: 'choice', options: order.map((k) => {
      const S: V2 = [0, EA.l0], E = addP(S, mulP(u(e), EA.l1)), W = addP(E, mulP(u(e), EA.l2)), F = clForce(k, e);
      return card([-1.0, -0.4, 3.6, 2.9], seg([-1, 0], [3.6, 0], 'fixed', 1.5), seg([0, -0.4], [0, 2.9], 'fixed', 1, true), arm([[0, 0], S, E, W], 'given', { width: 3 }), dotAx(S, 'given', 14), dotAx(E, 'given', 14), pt(W, 'given', undefined, 4), ...forceLine(F.at, F.dir, 0.8, 'accent', undefined, 5));
    }),
  }),
  truth: ({ e, rho, order }) => order.indexOf([0, 1, 2, 3].find((k) => { const F = clForce(k, e); return clTorques(CL_Q(0, e, rho), F.at, F.dir).every((t) => Math.abs(t) < 1e-6); })!),
  reveal: ({ e, rho }) => { const { S, W } = eaPts(CL_Q(0, e, rho)); return [{ k: 'arrow3', from: W, to: ad3(W, sc3(sub3(W, S), 0.4)), role: 'truth', label: 'along the line' }]; },
  hints: ({ e, rho }) => { const { S, E, W } = eaPts(CL_Q(0, e, rho)); return [[ring3(S, 0.25), ring3(E, 0.25), ring3(W, 0.25)], [hudT(EAV, 0.3, 0.85, 'torque = lever × force', 'hint')], [hudT(EAV, 0.3, 0.68, 'cross every axis', 'hint')], [hudT(EAV, 0.3, 0.51, 'S, E, W in line', 'hint')]]; },
  misconceptions: [{ test: (k, { order }) => order[k] === 2, hint: () => [hudT(EAV, 0.3, -0.6, 'elbow has a lever', 'hint')] }],
});

const CL_RQ = [[0, 20, 0, 20, 60, 0], [30, 30, 0, -30, 60, 0], [-30, 0, 0, 20, 60, 0], [0, 30, -60, 30, 60, 0], [30, 40, -90, 20, 50, 0], [-30, 20, -60, 10, 70, 0]];
const clRank = defineProbe<{ q: number[] }, number>({
  id: 'jacobian.common-line-singularity/rank-six', concept: 'jacobian.common-line-singularity', pattern: 'count', prompt: 'Rank of the six twists here?', difficulty: 3,
  generate: (r) => ({ q: [...r.pick(CL_RQ)] }),
  scene: ({ q }) => scene3([...eaEls(q), hudT(EAV, -0.75, 0.85, 'six hinges', 'given')], EAV),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ q }) => eaRank(q),
  reveal: ({ q }) => [hudT(EAV, 0.25, -0.75, `rank ${eaRank(q)}`, 'truth')],
  hints: ({ q }) => { const { S, W } = eaPts(q); return [[ring3(S, 0.25), ring3(W, 0.25)], [hudT(EAV, 0.3, 0.85, 'try line S–W', 'hint')], [hudT(EAV, 0.3, 0.68, 'elbow on it?', 'hint')], [hudT(EAV, 0.3, 0.51, 'yes: one lost', 'hint')]]; },
  misconceptions: [{ test: (v) => v === 6, hint: ({ q }) => [hudT(EAV, 0.3, -0.6, q[2] === 0 ? 'a line crosses all' : 'check: elbow off line', 'hint')] }],
});
P.push(clLine, clWrench, clRank);

// ═════════════ 25. slide normal to two parallel hinges ═════════════
const ppGeo = (a: number, b: number) => { const A: V2 = [0, 0], B = clP(mulP(u(a), 2)), C = clP(addP(B, mulP(u(a + b), 1.4))); return { A, B, C }; };
function ppArm(a: number, b: number, slide: number | null, role: Role = 'accent'): El2[] {
  const { A, B, C } = ppGeo(a, b);
  const housing = poly(([[-0.3, -0.22], [0.3, -0.22], [0.3, 0.22], [-0.3, 0.22]] as V2[]).map(([s, t]) => clP(addP(C, addP(mulP(u(a + b), s), mulP(u(a + b + 90), t))))), 'fixed', true, 1.5);
  return [arm([A, B, C]), housing, dotAx(A, 'given', 20), dotAx(B, 'given', 20), ...(slide === null ? [] : dbl(addP(C, mulP(u(slide), -1.1)), addP(C, mulP(u(slide), 1.1)), role))];
}
const ppView = (a: number, b: number, lw = 4) => { const { A, B, C } = ppGeo(a, b); return legV([A, B, C, ...around(C, 1.5), ...around(A, 0.8)], 0.6, 5, 5, lw); };
const ppSlide = defineProbe<{ a: number; b: number; s0: number }, number>({
  id: 'jacobian.prismatic-plane-singularity/slide-normal', concept: 'jacobian.prismatic-plane-singularity', pattern: 'set-angle', prompt: 'Turn the slide to make the arm singular.', difficulty: 3,
  generate: (r) => { const a = r.pick([0, 20, 45, -30, 70]); return { a, b: r.sign() * r.pick([50, 70]), s0: a + r.pick([0, 35, 140]) }; },
  scene: ({ a, b }) => { const { v, at } = ppView(a, b), { A, B } = ppGeo(a, b); return scene2(v, grid(1), ...ppArm(a, b, null), txt(addP(A, [-0.4, -0.5]), 'A', 'given', 14), txt(addP(B, [0.1, -0.55]), 'B', 'given', 14), txt(at(0.2), 'top view', 'fixed', 15), txt(at(1.0), 'hinges ⊙ ∥', 'given', 15), txt(at(1.8), 'slide: in page', 'accent', 15)); },
  widget: ({ a, b, s0 }) => ({ k: 'angle', center: ppGeo(a, b).C, radius: 1.3, start: s0 * D, snap: 5 * D }),
  truth: ({ a }) => wrapD(a + 90) * D,
  judge: (p, { a }) => { const e = lineDiff(p / D, a + 90); return { ok: e <= 6, err: e }; },
  reveal: ({ a, b }) => { const { C } = ppGeo(a, b); return [...dbl(addP(C, mulP(u(a + 90), -1.2)), addP(C, mulP(u(a + 90), 1.2)), 'truth', '⊥ AB')]; },
  hints: ({ a, b }) => { const { A, B } = ppGeo(a, b); return [[ring(A, 0.35), ring(B, 0.35)], [seg(addP(A, mulP(u(a), -1)), addP(B, mulP(u(a), 1)), 'hint', 1.5, true)], [note(ppView(a, b).at(2.8), 'opposite A, B turns', 14)], [note(ppView(a, b).at(3.6), 'give slide ⊥ AB', 14)]]; },
  misconceptions: [{ test: (p, { a, b }) => lineDiff(p / D, a + b + 90) < 6, hint: ({ a, b }) => [note(ppView(a, b).at(4.4), 'use A and B', 14)] }],
});

const PP_K = ['⊥ AB', '∥ AB', '45°', '⊙'];
const ppDir = (k: number, a: number): V3 => (k === 3 ? [0, 0, 1] : [...u(a + [90, 0, 45][k]!), 0] as V3);
const ppRankOf = (a: number, b: number, k: number) => { const { A, B } = ppGeo(a, b); return rank([revoluteTwist([0, 0, 1], [...A, 0]), revoluteTwist([0, 0, 1], [...B, 0]), prismaticTwist(ppDir(k, a))], 1e-6); };
const ppRank = defineProbe<{ a: number; b: number; k: number }, number>({
  id: 'jacobian.prismatic-plane-singularity/rank-three', concept: 'jacobian.prismatic-plane-singularity', pattern: 'count', prompt: 'Rank of the three twists?', difficulty: 3,
  generate: (r) => ({ a: r.pick([0, 20, 45, -30]), b: r.sign() * r.pick([50, 70]), k: r() < 0.45 ? 0 : r.pick([1, 2, 3]) }),
  scene: ({ a, b, k }) => {
    const { v, at } = ppView(a, b), { C } = ppGeo(a, b);
    return scene2(v, grid(1), ...ppArm(a, b, k === 3 ? null : a + [90, 0, 45][k]!), ...(k === 3 ? [dotAx(addP(C, [0.55, 0.45]), 'accent', 22)] : []), txt(at(0.2), 'top view', 'fixed', 15), txt(at(1.0), 'hinges ⊙ ∥', 'given', 15), txt(at(1.8), k === 3 ? 'slide ⊙ (up)' : 'slide in page', 'accent', 15));
  },
  widget: () => ({ k: 'count', max: 4, start: 0 }),
  truth: ({ a, b, k }) => ppRankOf(a, b, k),
  reveal: ({ a, b, k }) => [truthText(ppView(a, b).at(3), `rank ${ppRankOf(a, b, k)}`, 18)],
  hints: ({ a, b }) => { const { A, B } = ppGeo(a, b), at = ppView(a, b).at; return [[ring(A, 0.35), ring(B, 0.35)], [note(at(2.8), 'hinge B − hinge A', 14)], [note(at(3.6), '= slide ⊥ AB', 14)], [note(at(4.4), 'same as yours?', 14)]]; },
  misconceptions: [{ test: (v, { a, b, k }) => v === 3 && ppRankOf(a, b, k) === 2, hint: ({ a, b }) => [note(ppView(a, b).at(5.2), 'hinges already slide', 14)] }],
});

const ppPick = defineProbe<{ a: number; b: number; order: number[] }, number>({
  id: 'jacobian.prismatic-plane-singularity/pick-arm', concept: 'jacobian.prismatic-plane-singularity', pattern: 'pick-picture', prompt: 'Which arm is singular now?', difficulty: 3,
  generate: (r) => ({ a: r.pick([0, 20, -20, 40]), b: r.sign() * r.pick([50, 70]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ a, b }) => { const { v, at } = ppView(a, b), { A, B } = ppGeo(a, b); return scene2(v, grid(1), ...ppArm(a, b, null), txt(addP(A, [-0.4, -0.5]), 'A', 'given', 14), txt(addP(B, [0.1, -0.55]), 'B', 'given', 14), txt(at(0.2), 'top view', 'fixed', 15), txt(at(1.0), 'hinges ⊙ ∥', 'given', 15), txt(at(1.8), 'cards: slide', 'accent', 15)); },
  widget: ({ a, b, order }) => ({
    k: 'choice', options: order.map((o) => {
      const s = o === 0 ? a + 90 : o === 1 ? a : o === 2 ? a + b + 90 : a + 45 * Math.sign(b), { A, B, C } = ppGeo(a, b);
      return card(fitV([A, B, C, ...around(C, 1.2)], 0.5, 4, 3.2), ...ppArm(a, b, s));
    }),
  }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ a, b }) => [truthText(ppView(a, b).at(3), 'slide ⊥ AB', 18)],
  hints: ({ a, b }) => { const { A, B } = ppGeo(a, b), at = ppView(a, b).at; return [[ring(A, 0.35), ring(B, 0.35)], [note(at(2.8), 'two ∥ hinges', 14)], [note(at(3.6), 'they slide ⊥ AB', 14)], [note(at(4.4), 'slide repeats it?', 14)]]; },
  misconceptions: [{ test: (k, { order }) => order[k] === 2, hint: ({ a, b }) => [note(ppView(a, b).at(5.2), 'B to slide: no', 14)] }],
});
P.push(ppSlide, ppRank, ppPick);

// ═════════════ 26. Euler angles as a wrist ═════════════
type Conv = 'ZYZ' | 'ZYX' | 'XYZ';
const EU_F: Record<Conv, string> = { ZYZ: 'R = R_z(α) R_y(β) R_z(γ)', ZYX: 'R = R_z(α) R_y(β) R_x(γ)', XYZ: 'R = R_x(α) R_y(β) R_z(γ)' };
/** Page angles (x right, z up) of axis 1 and of axis 3 at middle angle β (Ry turns home x to −β, home z to 90 − β). */
const euAx = (c: Conv, beta: number) => ({ a1: c === 'XYZ' ? 0 : 90, a3: (c === 'ZYX' ? 0 : 90) - beta });
const euSing = (c: Conv, beta: number) => (c === 'ZYZ' ? Math.min(adiff(beta, 0), adiff(beta, 180)) : Math.min(adiff(beta, 90), adiff(beta, -90)));
function euPic(c: Conv, beta: number | null, at: V2 = [0, 0], s = 1): El2[] {
  const { a1, a3 } = euAx(c, beta ?? 0), L = 1.8 * s;
  return [seg(addP(at, mulP(u(a1), -L)), addP(at, mulP(u(a1), L)), 'given', 2, true), txt(addP(at, mulP(u(a1), L + 0.3)), '1', 'given', 14), dotAx(at, 'given', 20), txt(addP(at, [0.45, -0.35]), '2', 'given', 14),
    ...(beta === null ? [] : [seg(addP(at, mulP(u(a3), -L)), addP(at, mulP(u(a3), L)), 'accent', 3), txt(addP(at, mulP(u(a3), L + 0.3)), '3', 'accent', 14)])];
}
const euMid = defineProbe<{ c: Conv; b0: number }, number>({
  id: 'jacobian.euler-angle-singularity/middle-angle', concept: 'jacobian.euler-angle-singularity', pattern: 'set-value', prompt: 'Set the middle angle β where it’s singular.', difficulty: 3,
  generate: (r) => { const c = r.pick(['ZYZ', 'ZYZ', 'ZYX', 'XYZ'] as Conv[]); return { c, b0: r.pick([45, -60, 30, 120]) }; },
  scene: ({ c, b0 }) => scene2([-4.6, -2.6, 4.6, 2.8], txt([0, 2.3], EU_F[c], 'given', 24), ...euPic(c, b0, [-1.6, -0.3]), ...curl([-1.6, -0.3], 0.8, euAx(c, 0).a3, euAx(c, b0).a3, 'accent', 'β'),
    txt([2.6, 0.6], 'joints: α, β, γ', 'given', 15), txt([2.6, -0.1], `axis 3 at β = ${b0}°`, 'accent', 15)),
  widget: ({ b0 }) => ({ k: 'value', min: -180, max: 180, step: 15, start: b0, display: 'slider' }),
  truth: ({ c }) => (c === 'ZYZ' ? 0 : 90),
  judge: (v, { c }) => { const e = euSing(c, v); return { ok: e <= 7.5, err: e }; },
  reveal: ({ c }) => [...euPic(c, c === 'ZYZ' ? 0 : 90, [-1.6, -0.3]).map((e) => ({ ...e, role: 'truth' as Role })), truthText([2.6, -1.0], '3 on top of 1', 16)],
  hints: ({ c }) => [[ring([-1.6, -0.3], 0.5)], [note([2.6, -0.8], 'when do 1, 3 align?', 14)], [note([2.6, -1.4], c === 'ZYZ' ? '3 starts along 1' : '3 starts ⊥ 1', 14)], [note([2.6, -2.0], c === 'ZYZ' ? 'β: no tilt' : 'β: a quarter turn', 14)]],
  misconceptions: [{ test: (v, { c }) => (c === 'ZYZ' ? euSing('ZYX', v) < 7.5 : euSing('ZYZ', v) < 7.5), hint: () => [note([2.6, 1.3], 'check where 3 starts', 14)] }],
});

const EU_B = [-90, -45, 0, 45, 90, 180, 135];
const euSingSet = (c: Conv) => (c === 'ZYZ' ? '0°, 180°' : '±90°');
const euPick = defineProbe<{ c: Conv; bs: number[] }, number[]>({
  id: 'jacobian.euler-angle-singularity/pitch-pick', concept: 'jacobian.euler-angle-singularity', pattern: 'pick-picture', prompt: 'Pick every singular middle angle.', difficulty: 3,
  promptFor: ({ c }) => (c === 'ZYZ' ? 'Pick every singular middle angle.' : 'Pick every singular pitch angle.'),
  generate: (r) => {
    const c = r.pick(['ZYZ', 'ZYX', 'XYZ'] as Conv[]);
    for (;;) {
      const bs = r.shuffle([...EU_B]).slice(0, 4), k = bs.filter((b) => euSing(c, b) < 1e-9).length, other = bs.filter((b) => euSing(c === 'ZYZ' ? 'ZYX' : 'ZYZ', b) < 1e-9).length;
      if (k >= 1 && k <= 2 && other >= 1) return { c, bs };
    }
  },
  scene: ({ c }) => scene2([-4.6, -2.6, 4.6, 2.8], txt([0, 2.3], EU_F[c], 'given', 24), ...euPic(c, 0, [-1.6, -0.3]), txt([2.6, 0.6], 'drawn: β = 0', 'fixed', 15), txt([2.6, -0.1], 'β turns about 2', 'accent', 15)),
  widget: ({ c, bs }) => ({ k: 'pick', options: bs.map((b) => card([-2.3, -2.1, 2.3, 2.3], txt([0, 1.85], `β = ${b}°`, 'given', 24), ...euPic(c, b, [0, -0.25], 0.62))) }),
  truth: ({ c, bs }) => bs.map((b, i) => (euSing(c, b) < 1e-9 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ c }) => [...euPic(c, c === 'ZYZ' ? 0 : 90, [-1.6, -0.3]).slice(4).map((e) => ({ ...e, role: 'truth' as Role })), truthText([2.6, -1.0], `β = ${euSingSet(c)}`, 18)],
  hints: ({ c }) => [[ring([-1.6, -0.3], 0.5)], [note([2.6, -0.8], 'singular: 1 ∥ 3', 14)], [note([2.6, -1.4], c === 'ZYZ' ? '3 starts along 1' : '3 starts ⊥ 1', 14)],
    [...euPic(c, 45, [-1.6, -0.3]).slice(4).map((e) => ({ ...e, role: 'hint' as Role })), note([2.6, -2.0], 'cards: 3 on 1?', 14)]],
  misconceptions: [{ test: (p, { c, bs }) => p.some((i) => euSing(c === 'ZYZ' ? 'ZYX' : 'ZYZ', bs[i]!) < 1e-9), hint: ({ c }) => [note([2.6, 1.3], c === 'ZYZ' ? 'that is ZYX case' : 'that is the ZYZ case', 14)] }],
});

// Drag axis 3 (the middle angle β turns it about axis 2, ⊙) until it lies on axis 1: gimbal lock.
const EU_S0 = [30, 45, -60, 120, -135, 60];
const euHome3 = (c: Conv) => euAx(c, 0).a3;
const euBeta = (c: Conv, p: number) => wrapD(euHome3(c) - p / D);
const euAlign = defineProbe<{ c: Conv; b0: number }, number>({
  id: 'jacobian.euler-angle-singularity/align-rings', concept: 'jacobian.euler-angle-singularity', pattern: 'set-angle', prompt: 'Align the inner axis with the outer.', difficulty: 2,
  promptFor: () => 'Turn the middle angle until axes align.',
  generate: (r) => ({ c: r.pick(['ZYZ', 'ZYX', 'XYZ'] as Conv[]), b0: r.pick(EU_S0) }),
  scene: ({ c }) => {
    const { a1 } = euAx(c, 0), h3 = euHome3(c);
    return scene2([-4.6, -2.8, 4.6, 2.8], txt([0, 2.35], EU_F[c], 'given', 22),
      seg(mulP(u(a1), -2.2), mulP(u(a1), 2.2), 'given', 2, true), txt(mulP(u(a1), 2.5), '1', 'given', 15), dotAx([0, 0], 'given', 20), txt([0.45, -0.4], '2', 'given', 14),
      seg(mulP(u(h3), -1.6), mulP(u(h3), 1.6), 'fixed', 1.5, true), txt(addP(mulP(u(h3), 1.6), [0.25, 0.3]), 'β = 0', 'fixed', 12),
      txt([3.2, 1.2], 'drag axis 3', 'fixed', 14));
  },
  widget: ({ c, b0 }) => ({ k: 'angle', center: [0, 0], radius: 1.8, start: (euHome3(c) - b0) * D, snap: 5 * D }),
  live: ({ c }, p) => { const b = euBeta(c, p); return [seg(mulP(u(p / D), -1.8), mulP(u(p / D), 1.8), 'pred', 3), txt(addP(mulP(u(p / D), 2.05), [0, 0.1]), '3', 'pred', 14), txt([3.2, 0.5], `β = ${Math.round(b)}°`, 'pred', 18)]; },
  truth: ({ c }) => euAx(c, 0).a1 * D,
  judge: (p, { c }) => { const e = euSing(c, euBeta(c, p)); return { ok: e <= 6, err: e }; },
  reveal: ({ c }) => {
    const { a1 } = euAx(c, 0), n1 = u(a1 + 90), ell: V2[] = Array.from({ length: 15 }, (_, k) => { const t = (k / 14) * 1.6 * Math.PI; return addP(mulP(n1, 1.7 + 0.18 * Math.sin(t)), mulP(u(a1), 0.45 * Math.cos(t))); });
    return [seg(mulP(u(a1), -2.2), mulP(u(a1), 2.2), 'truth', 3), truthText(addP(mulP(u(a1), 1.2), mulP(n1, -0.5)), 'gimbal lock', 15),
      seg(mulP(n1, -2.2), mulP(n1, 2.2), 'truth', 1.2, true), { k: 'polyline', pts: ell.map(clP), closed: false, fill: false, role: 'truth', width: 2 },
      truthText(addP(mulP(n1, 1.7), [0, 0]), '✕', 22), truthText(addP(mulP(n1, 2.35), mulP(u(a1), 0.9)), 'lost turn', 14), truthText([3.2, -0.3], `β = ${euSingSet(c)}`, 16)];
  },
  hints: ({ c, b0 }) => {
    const { a1 } = euAx(c, 0), p0 = euHome3(c) - b0, tgt = [a1, a1 + 180, a1 - 180].reduce((m, x) => (Math.abs(x - p0) < Math.abs(m - p0) ? x : m), a1);
    return [[ring(mulP(u(a1), 2.2), 0.4)], [note([3.2, -1.0], 'lay 3 on 1', 14)], [...curl([0, 0], 1.2, p0, p0 + (tgt - p0) * 0.5, 'hint')],
      [note([3.2, -1.6], c === 'ZYZ' ? '1, 3 start together' : '1 ⊥ 3 at β = 0', 14), note([3.2, -2.2], 'either end works', 14)]];
  },
  misconceptions: [{ test: (p, { c }) => lineDiff(p / D, euAx(c, 0).a1 + 90) < 8, hint: () => [note([3.2, -0.4], 'that is ⊥ axis 1', 14)] }],
});
P.push(euMid, euPick, euAlign);
