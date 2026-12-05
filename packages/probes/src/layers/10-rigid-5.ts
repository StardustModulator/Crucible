// Rigid motion, part 5: wrenches, screws and reciprocity; planar SO(2)/SE(2); hybrid velocity.
// Most force/moment ideas are shown in the plane (moments as curled arrows, + = counter-clockwise);
// ideas that only live in space (skew screw axes, pitch, spans of hinges) are drawn in 3D.
import {
  defineProbe, scene2, scene3, ring, nudge, note, mark, box, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, scramble, n, PI, DEG, v3,
  type El2, type El3, type V2, type V3, type Scene2, type ProbeDef, type Role, type Rng,
} from '../kit.ts';
import {
  cross, dot, norm, add, sub, scale, normalize, rotX, rotY, rotZ, homog, mulV, adjoint, invSE3, rank, angleDiff, type Mat, type Twist,
} from '@crucible/math';

export const probes: ProbeDef<any, any>[] = [];

// ───────────── 2D helpers ─────────────
const add2 = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const sub2 = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mul2 = (a: V2, k: number): V2 => [a[0] * k, a[1] * k];
const len2 = (a: V2) => Math.hypot(a[0], a[1]);
const unit2 = (a: V2): V2 => mul2(a, 1 / (len2(a) || 1));
const cr2 = (a: V2, b: V2) => a[0] * b[1] - a[1] * b[0];
const dot2 = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const rot2v = (a: V2, t: number): V2 => [Math.cos(t) * a[0] - Math.sin(t) * a[1], Math.sin(t) * a[0] + Math.cos(t) * a[1]];
/** (ω ẑ) × r: the velocity a spin ω gives to a point at offset r. */
const zx = (w: number, r: V2): V2 => [-w * r[1], w * r[0]];
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const c2 = (a: V2): V2 => [cl(a[0]), cl(a[1])];
const sgn = (x: number) => (x > 0 ? 1 : x < 0 ? -1 : 0);
const xsOf = (a: number, b: number, k: number) => Array.from({ length: k }, (_, i) => a + ((b - a) * i) / (k - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
/** Distance from point p to the line through a with direction d. */
const lineDist = (p: V2, a: V2, d: V2) => Math.abs(cr2(sub2(p, a), unit2(d)));

const A = (from: V2, to: V2, role: Role = 'given', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const force = (at: V2, f: V2, role: Role = 'accent', label?: string): El2 => A(at, add2(at, f), role, label, 3);
const T = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const seg = (a: V2, b: V2, role: Role = 'given', dash = false, width = 2, label?: string): El2 => ({ k: 'segment', a, b, role, dash, width, ...(label ? { label } : {}) });
const poly = (pts: V2[], role: Role = 'fixed', fill = true, width = 2): El2 => ({ k: 'polyline', pts, closed: true, fill, role, width });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'fixed', fill = true): El2 => poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role, fill);
const frame = (x: number, y: number, t: number, role: Role = 'given', label?: string, len = 0.8): El2 => ({ k: 'frame', pose: { x, y, t }, len, role, ...(label ? { label } : {}) });
const G = (labels = 1): El2 => ({ k: 'grid', step: 1, role: 'fixed', labels });
/** A long dashed line through p along d. */
const lineThru = (p: V2, d: V2, L = 12, role: Role = 'hint', dash = true): El2 => { const u = unit2(d); return seg(add2(p, mul2(u, -L)), add2(p, mul2(u, L)), role, dash, 1.8); };
/** A curled arrow around c: + = counter-clockwise. */
function spin(c: V2, s: number, role: Role = 'given', r = 0.55, label?: string): El2[] {
  const a0 = 0.3 * PI, a1 = a0 + (s >= 0 ? 1 : -1) * 1.45 * PI, back = a1 - (s >= 0 ? 1 : -1) * 0.35;
  const at = (a: number): V2 => [c[0] + r * Math.cos(a), c[1] + r * Math.sin(a)];
  return [
    { k: 'arc', c, r, a0, a1: back, role },
    { k: 'arrow', from: at(back), to: at(a1), role, width: 2.5 },
    ...(label ? [T([c[0], c[1] + r + 0.35], label, 15, role)] : []),
  ];
}
/** A hinge axis seen end-on (⊙). */
const hinge = (q: V2, role: Role = 'given', label?: string): El2[] => [
  { k: 'circle', c: q, r: 0.2, role }, { k: 'point', at: q, role, size: 3.5 },
  ...(label ? [T([q[0] + 0.15, q[1] - 0.5], label, 14, role)] : []),
];
/** A moment drawn as a double-headed arrow (side view). */
const dbl = (from: V2, to: V2, role: Role = 'given', label?: string): El2[] => {
  const d = sub2(to, from), u = unit2(d);
  return [A(from, to, role, label, 3), A(from, sub2(to, mul2(u, 0.28)), role, undefined, 3)];
};
/** A view around some points, padded, widened to the card aspect (≈ 2 : 1). */
function fitView(pts: V2[], pad = 1, aspect = 2): [number, number, number, number] {
  let x0 = Math.min(...pts.map((p) => p[0])) - pad, x1 = Math.max(...pts.map((p) => p[0])) + pad;
  let y0 = Math.min(...pts.map((p) => p[1])) - pad, y1 = Math.max(...pts.map((p) => p[1])) + pad;
  const w = x1 - x0, h = y1 - y0;
  if (w < aspect * h) { const e = (aspect * h - w) / 2; x0 -= e; x1 += e; } else { const e = (w / aspect - h) / 2; y0 -= e; y1 += e; }
  return [x0, y0, x1, y1];
}
const card = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
const signed = (x: number) => (x > 0 ? `+${n(x)}` : n(x));
const deg = (x: number) => `${Math.round(x)}°`;
/** Cabinet projection of a 3D point onto a card (x right, z up, y into the page). */
const pr = (p: readonly number[]): V2 => [p[0]! + 0.45 * p[1]!, p[2]! + 0.3 * p[1]!];

// ───────────── 3D helpers ─────────────
const I4: Mat = homog(rotZ(0), [0, 0, 0]);
const F3 = (g: Mat = I4, role: Role = 'fixed', label?: string, len = 0.7): El3 => ({ k: 'frame3', g, len, role, ...(label ? { label } : {}) });
const A3 = (from: V3, to: V3, role: Role = 'given', label?: string, width = 3): El3 => ({ k: 'arrow3', from, to, role, width, ...(label ? { label } : {}) });
const T3 = (at: V3, text: string, role: Role = 'given'): El3 => ({ k: 'text3', at, text, role });
const AX3 = (point: V3, dir: V3, role: Role = 'accent', length = 5): El3 => ({ k: 'axis3', point, dir, role, length });
const S3 = (a: V3, b: V3, role: Role = 'hint', dash = true): El3 => ({ k: 'segment3', a, b, role, dash });
const P3 = (at: V3, role: Role = 'given', label?: string, size = 0.07): El3 => ({ k: 'point3', at, role, size, ...(label ? { label } : {}) });
const floor = (size = 6): El3 => ({ k: 'floor', size, step: 0.5 });
const a3 = (x: readonly number[]): V3 => v3(x.map(cl));
const add3 = (a: readonly number[], b: readonly number[]): V3 => a3(add(a, b));
const sub3 = (a: readonly number[], b: readonly number[]): V3 => a3(sub(a, b));
const sc3 = (a: readonly number[], k: number): V3 => a3(scale(a, k));
const vstr = (v: readonly number[]) => `(${v.map((x) => n(cl(x))).join(', ')})`;
const UNIT: Record<string, V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1], '-x': [-1, 0, 0], '-y': [0, -1, 0], '-z': [0, 0, -1] };
/** Twist of a screw (v, ω) and the wrench along a screw (f, τ). */
const twistOf = (w: readonly number[], q: readonly number[], h: number): number[] => [...add(scale(cross(w, q), -1), scale(w, h)), ...w];
const wrenchOf = (w: readonly number[], q: readonly number[], h: number): number[] => [...w, ...add(scale(cross(w, q), -1), scale(w, h))];
const recip = (a: readonly number[], b: readonly number[]) => dot(a.slice(0, 3), b.slice(3)) + dot(a.slice(3), b.slice(0, 3));

// ═════════════ rigid.equivalent-wrench ═════════════
const EW_VIEW = [-5.5, -4, 5.5, 4] as const;
const eqMoment = defineProbe<{ b: V2; c: V2; f: V2; m: number }, number>({
  id: 'rigid.equivalent-wrench/moment-at-c', concept: 'rigid.equivalent-wrench', pattern: 'set-value', prompt: 'Move f to C. What moment appears?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const b: V2 = [r.int(-3, 3), r.int(-2, 2)], c: V2 = [r.int(-3, 3), r.int(-2, 1)], f: V2 = [r.int(-2, 2), r.int(-2, 2)];
      const m = cr2(sub2(b, c), f), tip = add2(b, f);
      if (len2(f) >= 1 && len2(sub2(b, c)) >= 2 && m !== 0 && Math.abs(m) <= 10 && Math.abs(tip[0]) <= 4.5 && Math.abs(tip[1]) <= 3) return { b, c, f, m };
    }
  },
  scene: ({ b, c, f }) => scene2(EW_VIEW, G(), rect(-4.6, -3.1, 4.6, 3.1),
    frame(c[0], c[1], 0, 'given', 'C'), { k: 'point', at: b, role: 'given', label: 'B' }, force(b, f, 'accent', 'f'),
    T([0, 3.6], 'moment at C = ?', 20)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ m }) => m,
  reveal: ({ c, f, m }) => [...spin(c, m, 'truth', 0.65, `m = ${n(m)}`), A(c, add2(c, f), 'truth', undefined, 3)],
  hints: ({ b, c, f, m }) => {
    const u = unit2(f), foot = add2(b, mul2(u, dot2(sub2(c, b), u)));
    return [
      [ring(b, 0.4), ring(c, 0.55)],
      [...spin(c, m, 'hint', 1.0, m > 0 ? '↺ = +' : '↻ = −')],
      [lineThru(b, f), seg(c, foot, 'hint', false, 3, 'arm')],
      [A(c, b, 'hint', 'r', 2.5), note([0, -3.55], `r = (${n(b[0] - c[0])}, ${n(b[1] - c[1])})`)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p === -m, hint: () => [note([0, -3.55], '↺ counts +')] },
    { test: (p) => p === 0, hint: ({ c }) => [note([c[0], c[1] - 0.9], 'f misses C')] },
  ],
});

type EwKind = 'none' | 'ccw' | 'cw' | 'flip';
const ewCard = (a: V2, b: V2, f: V2, k: EwKind): Scene2 => card(fitView([a, b, add2(a, f), add2(b, f), sub2(a, f)], 1.1), force(b, f, 'fixed', undefined),
  { k: 'point', at: a, role: 'given', size: 6, label: 'A' }, { k: 'point', at: b, role: 'fixed', size: 4 },
  force(a, k === 'flip' ? mul2(f, -1) : f, 'accent'), ...(k === 'ccw' || k === 'cw' ? spin(a, k === 'ccw' ? 1 : -1, 'accent', 0.7) : []));
const slideOrAdd = defineProbe<{ a: V2; b: V2; f: V2; m: number; kinds: EwKind[] }, number>({
  id: 'rigid.equivalent-wrench/slide-or-add', concept: 'rigid.equivalent-wrench', pattern: 'pick-picture', prompt: 'Which wrench at A matches f?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a: V2 = [r.int(-3, 3), r.int(-2, 1)], f: V2 = r.pick<V2>([[2, 0], [0, 2], [-2, 0], [0, -2], [2, 1], [1, 2], [-1, 2], [2, -1]]);
      const onLine = r() < 0.25, s = r.int(1, 2) * r.sign();
      const b: V2 = onLine ? add2(a, mul2(f, s * 0.5 * (Math.abs(f[0]) + Math.abs(f[1]) > 2 ? 1 : 2))) : [r.int(-3, 3), r.int(-2, 2)];
      const m = cr2(sub2(b, a), f), tip = add2(b, f);
      if (len2(sub2(b, a)) >= 1.5 && Math.abs(tip[0]) <= 4.5 && Math.abs(tip[1]) <= 3 && Math.abs(b[0]) <= 4 && Math.abs(b[1]) <= 2.5) {
        if (!onLine && m === 0) continue;
        return { a, b, f, m, kinds: r.shuffle<EwKind>(['none', 'ccw', 'cw', 'flip']) };
      }
    }
  },
  scene: ({ a, b, f }) => scene2(EW_VIEW, G(), rect(-4.6, -3.1, 4.6, 3.1), frame(a[0], a[1], 0, 'given', 'A'), { k: 'point', at: b, role: 'given', label: 'B' }, force(b, f, 'accent', 'f')),
  widget: ({ a, b, f, kinds }) => ({ k: 'choice', options: kinds.map((k) => ewCard(a, b, f, k)) }),
  truth: ({ m, kinds }) => kinds.indexOf(m === 0 ? 'none' : m > 0 ? 'ccw' : 'cw'),
  reveal: ({ a, f, m }) => [A(a, add2(a, f), 'truth', 'f', 3), ...(m !== 0 ? spin(a, m, 'truth', 0.75, `m = ${n(m)}`) : [truthText([a[0], a[1] - 1], 'no moment', 16)])],
  hints: ({ a, b, f, m }) => {
    const u = unit2(f), foot = add2(b, mul2(u, dot2(sub2(a, b), u)));
    return [
      [ring(a, 0.55), ring(b, 0.4)],
      [lineThru(b, f), note([0, -3.6], 'slide along line')],
      [seg(a, foot, 'hint', false, 3, m === 0 ? undefined : 'arm'), mark(foot)],
      [A(a, b, 'hint', 'r'), note([0, 3.6], 'sign of r × f')],
    ];
  },
  misconceptions: [
    { test: (p, { m, kinds }) => m !== 0 && kinds[p] === 'none', hint: ({ a }) => [note([a[0], a[1] - 1.1], 'f misses A')] },
    { test: (p, { m, kinds }) => (m > 0 && kinds[p] === 'cw') || (m < 0 && kinds[p] === 'ccw'), hint: () => [note([0, 3.6], 'which way f swings')] },
    { test: (p, { kinds }) => kinds[p] === 'flip', hint: () => [note([0, 3.6], 'force keeps direction')] },
  ],
});

const momentSketch = defineProbe<{ a: number; fy: number; yb: number }, number[]>({
  id: 'rigid.equivalent-wrench/moment-vs-distance', concept: 'rigid.equivalent-wrench', pattern: 'sketch-curve', prompt: 'C slides along the rail. Sketch its moment.', difficulty: 3,
  generate: (r) => ({ a: r.pick([-1, -0.5, 0.5, 1]), fy: r.pick([1, 1.5, -1, -1.5]), yb: 0 }),
  scene: ({ a, fy }) => scene2([-3.8, -6.8, 3.8, 11.5],
    seg([-3.3, 0], [3.3, 0], 'fixed', false, 1.5), seg([-3, -6.5], [-3, 6.5], 'fixed', false, 1.5),
    T([-3.35, 6.9], 'm', 18), T([3.55, -0.45], 'C at x', 14),
    ...[-2, -1, 1, 2, 3].map((x) => T([x, -0.5], String(x), 12, 'fixed')), ...[-4, 4].map((y) => T([-3.4, y], n(y), 12, 'fixed')),
    seg([-3.3, 8.6], [3.3, 8.6], 'given', false, 3), T([-3.25, 9.2], 'rail', 14),
    force([a, 8.6 - fy * 0.8], [0, fy * 1.6], 'accent', 'f'), lineThru([a, 8.6], [0, 1], 2, 'fixed', true),
    frame(-2, 8.6, 0, 'given', 'C', 0.6), A([-1.6, 10.6], [-0.4, 10.6], 'fixed'), A([-2.4, 10.6], [-3.6, 10.6], 'fixed')),
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: 25, yMin: -6.5, yMax: 6.5 }),
  truth: ({ a, fy }) => xsOf(-3, 3, 25).map((x) => (a - x) * fy),
  reveal: ({ a, fy }) => [{ k: 'curve', f: (x) => (a - x) * fy, from: -3, to: 3, role: 'truth', width: 3 }, truthPoint([a, 0], 'm = 0')],
  hints: ({ a, fy }) => [
    [ring([a, 8.6], 0.45), ring([a, 0], 0.4)],
    [note([1.5, 5.5], 'farther → bigger'), nudge([a, 0.3], [a + (fy > 0 ? -1.2 : 1.2), 0.3 + 1.6])],
    [mark([a, 0], 'C on line'), mark([a - 2, 2 * fy])],
    [{ k: 'segment', a: [a - 2, 8.6], b: [a, 8.6], role: 'hint', width: 3, label: 'arm 2' }, note([a - 2, 2 * fy + 0.6], `m = ${n(2 * fy)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { a, fy }) => rms(p, xsOf(-3, 3, 25).map((x) => Math.abs((a - x) * fy))) < 1.2, hint: ({ a }) => [note([a + 1.5, -5.5], 'sign flips across')] },
    { test: (p, { a, fy }) => rms(p, xsOf(-3, 3, 25).map((x) => -(a - x) * fy)) < 1.2, hint: () => [note([1.5, -5.5], '↺ is +')] },
  ],
});
probes.push(eqMoment, slideOrAdd, momentSketch);

// ═════════════ rigid.adding-wrenches ═════════════
const twoForces = (r: Rng) => {
  for (;;) {
    const p1: V2 = [r.int(-4, -1), r.int(-2, 2)], p2: V2 = [r.int(1, 4), r.int(-2, 2)], o: V2 = [r.int(-1, 1), r.int(-2, 0)];
    const f1: V2 = [r.int(-2, 2), r.int(-2, 2)], f2: V2 = [r.int(-2, 2), r.int(-2, 2)];
    const m1 = cr2(sub2(p1, o), f1), m2 = cr2(sub2(p2, o), f2), t1 = add2(p1, f1), t2 = add2(p2, f2);
    if (len2(f1) < 1 || len2(f2) < 1 || m1 === 0 || m2 === 0 || m1 + m2 === 0 || Math.abs(m1 + m2) > 12) continue;
    if ([t1, t2].some((t) => Math.abs(t[0]) > 4.8 || Math.abs(t[1]) > 3.2) || len2(sub2(p1, o)) < 1.5 || len2(sub2(p2, o)) < 1.5) continue;
    return { p1, p2, o, f1, f2, m1, m2 };
  }
};
const netMoment = defineProbe<ReturnType<typeof twoForces>, number>({
  id: 'rigid.adding-wrenches/net-moment', concept: 'rigid.adding-wrenches', pattern: 'set-value', prompt: 'Net moment of both pushes about O?', difficulty: 3,
  generate: (r) => twoForces(r),
  scene: ({ p1, p2, o, f1, f2 }) => scene2(EW_VIEW, G(), rect(-4.9, -3.3, 4.9, 3.3), frame(o[0], o[1], 0, 'given', 'O'),
    force(p1, f1, 'accent', 'f₁'), force(p2, f2, 'accent', 'f₂'), { k: 'point', at: p1, role: 'given' }, { k: 'point', at: p2, role: 'given' },
    T([0, 3.65], 'net m at O = ?', 20)),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: ({ m1, m2 }) => m1 + m2,
  reveal: ({ o, f1, f2, m1, m2 }) => [A(o, add2(o, add2(f1, f2)), 'truth', 'f₁+f₂', 3), ...spin(o, m1 + m2, 'truth', 0.7, `m = ${n(m1 + m2)}`)],
  hints: ({ p1, p2, o, m1, m2 }) => [
    [ring(p1, 0.4), ring(p2, 0.4), ring(o, 0.5)],
    [...spin(add2(o, [-0.9, 0]), m1, 'hint', 0.4, '1'), ...spin(add2(o, [0.9, 0]), m2, 'hint', 0.4, '2')],
    [A(o, p1, 'hint', 'r₁'), A(o, p2, 'hint', 'r₂')],
    [note([0, -3.65], `m₁ = r₁ × f₁ = ${n(m1)}`)],
  ],
  misconceptions: [
    { test: (p, { m1, m2 }) => p === -(m1 + m2), hint: () => [note([0, -3.65], '↺ counts +')] },
    { test: (p, { m1, m2 }) => p === m1 || p === m2, hint: () => [note([0, -3.65], 'add both moments')] },
  ],
});

const ADD_TILES = ['choose point O', 'move F₁ to O', 'move F₂ to O', 'add at O'];
const addOrder = defineProbe<ReturnType<typeof twoForces> & { shown: number[] }, number[]>({
  id: 'rigid.adding-wrenches/order-steps', concept: 'rigid.adding-wrenches', pattern: 'order-steps', prompt: 'Order the steps to add two wrenches.', difficulty: 1,
  generate: (r) => {
    const base = twoForces(r);
    let shown: number[];
    do shown = scramble(r, 4); while (shown[0] === 0 && shown[3] === 3);
    return { ...base, shown };
  },
  scene: ({ p1, p2, o, f1, f2 }) => scene2(EW_VIEW, G(0), rect(-4.9, -3.3, 4.9, 3.3), frame(o[0], o[1], 0, 'given', 'O'),
    force(p1, f1, 'accent', 'F₁'), force(p2, f2, 'accent', 'F₂'), { k: 'point', at: p1, role: 'given' }, { k: 'point', at: p2, role: 'given' }),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => ADD_TILES[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  judge: (p, { shown }) => { const seq = p.map((j) => shown[j]!); const ok = seq[0] === 0 && seq[3] === 3; return { ok, err: ok ? 0 : 1 }; },
  reveal: ({ o, f1, f2, m1, m2 }) => [A(o, add2(o, f1), 'truth', 'F₁', 2), A(o, add2(o, f2), 'truth', 'F₂', 2), A(o, add2(o, add2(f1, f2)), 'truth', 'sum', 3), ...spin(o, m1 + m2, 'truth', 0.7)],
  hints: ({ p1, o, f1, m1 }) => [
    [ring(o, 0.55)],
    [nudge(add2(p1, [0, 0.3]), add2(o, [0, 0.3]), 'move first')],
    [note([0, -3.65], 'add only at O')],
    [A(o, add2(o, f1), 'hint', 'F₁ at O'), ...spin(o, m1, 'hint', 0.5)],
  ],
  misconceptions: [{ test: (p, { shown }) => shown[p[0]!] === 3 || shown[p[1]!] === 3, hint: () => [note([0, 3.65], 'move, then add')] }],
});

const couple = defineProbe<{ p1: V2; d: V2; f: V2; o: V2; m: number }, number>({
  id: 'rigid.adding-wrenches/couple', concept: 'rigid.adding-wrenches', pattern: 'set-value', prompt: 'Equal, opposite, offset. Net moment?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const f: V2 = r.pick<V2>([[0, 2], [0, -2], [2, 0], [-2, 0], [0, 1], [1, 0], [0, -3], [3, 0]]);
      const k = r.int(1, 3) * r.sign(), d: V2 = mul2(unit2([-f[1], f[0]]), k);
      const p1: V2 = [r.int(-2, 1), r.int(-1, 1)], p2 = add2(p1, d), o: V2 = [r.int(-3, 3), r.int(-2, 2)];
      const m = cr2(sub2(p1, p2), f);
      if ([add2(p1, f), add2(p2, mul2(f, -1)), p2].every((t) => Math.abs(t[0]) <= 4.5 && Math.abs(t[1]) <= 3) && len2(sub2(o, p1)) > 1 && len2(sub2(o, p2)) > 1 && Math.abs(m) <= 9) return { p1, d, f, o, m };
    }
  },
  scene: ({ p1, d, f, o }) => {
    const p2 = add2(p1, d);
    return scene2(EW_VIEW, G(), rect(-4.9, -3.3, 4.9, 3.3), frame(o[0], o[1], 0, 'given', 'O'),
      force(p1, f, 'accent', 'f'), force(p2, mul2(f, -1), 'accent', '−f'), { k: 'point', at: p1, role: 'given' }, { k: 'point', at: p2, role: 'given' },
      T([0, 3.65], 'net m = ?', 20));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ m }) => m,
  reveal: ({ o, m }) => [...spin(o, m, 'truth', 0.7, `m = ${n(m)}`), truthText([0, -3.65], 'same about anywhere', 16)],
  hints: ({ p1, d, f, m }) => {
    const p2 = add2(p1, d), mid = add2(p1, mul2(d, 0.5));
    return [
      [ring(p1, 0.4), ring(p2, 0.4)],
      [...spin(mid, m, 'hint', 0.6, 'they turn it')],
      [note([0, -3.65], 'net force = 0'), lineThru(p1, f, 6), lineThru(p2, f, 6)],
      [seg(p1, p2, 'hint', false, 3, `gap ${n(len2(d))}`)],
    ];
  },
  misconceptions: [
    { test: (p) => p === 0, hint: () => [note([0, -3.65], 'offset → they turn it')] },
    { test: (p, { m }) => p === -m, hint: () => [note([0, -3.65], '↺ counts +')] },
  ],
});
probes.push(netMoment, addOrder, couple);

// ═════════════ rigid.spatial-body-wrench ═════════════
const pushInB = defineProbe<{ t: number; p: V2; f: V2 }, V2>({
  id: 'rigid.spatial-body-wrench/push-in-body-axes', concept: 'rigid.spatial-body-wrench', pattern: 'place-vector', prompt: 'Draw the push as B’s axes see it.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const t = r.pick([90, -90, 180]), f: V2 = [r.int(-2, 2), r.int(-2, 2)], p: V2 = [r.int(-2, 0), r.int(-1, 1)];
      if (len2(f) >= 1.4 && f[0] !== 0 && f[1] !== 0 || (len2(f) >= 2 && r() < 0.3)) return { t, p, f };
    }
  },
  scene: ({ t, p, f }) => {
    const box: V2[] = [[-0.9, -0.6], [0.9, -0.6], [0.9, 0.6], [-0.9, 0.6]];
    return scene2([-4.6, -3.6, 8.6, 3.6], G(0), frame(-3.8, -2.8, 0, 'fixed', 'S', 0.9),
      { k: 'body', pose: { t: t * DEG, x: p[0], y: p[1] }, shape: box, role: 'fixed' }, frame(p[0], p[1], t * DEG, 'given', 'B', 1),
      force(p, f, 'accent', 'push'),
      rect(2.6, -3.3, 8.4, 3.3, 'fixed', true), T([5.5, 3.0], 'in B’s axes', 15),
      A([5.5, 0], [8.2, 0], 'x', 'x_B', 2), A([5.5, 0], [5.5, 3.0], 'y', 'y_B', 2),
      seg([2.8, 0], [5.5, 0], 'x', false, 1), seg([5.5, -3.1], [5.5, 0], 'y', false, 1),
      ...[-2, -1, 1, 2].map((k): El2 => seg([5.5 + k, -0.1], [5.5 + k, 0.1], 'fixed', false, 1.5)),
      ...[-2, -1, 1, 2].map((k): El2 => seg([5.4, k], [5.6, k], 'fixed', false, 1.5)));
  },
  widget: () => ({ k: 'vector', from: [5.5, 0], start: [6.5, 0.5], snap: 0.5 }),
  truth: ({ t, f }) => c2(add2([5.5, 0], rot2v(f, -t * DEG))),
  reveal: ({ t, f }) => [truthArrow([5.5, 0], c2(add2([5.5, 0], rot2v(f, -t * DEG))), 'f_B')],
  hints: ({ t, p, f }) => {
    const xb = rot2v([1, 0], t * DEG), yb = rot2v([0, 1], t * DEG), fx = dot2(f, xb);
    return [
      [ring(p, 0.6), ring([5.5, 0], 0.5)],
      [A(p, add2(p, mul2(xb, 1.6)), 'hint', 'x_B'), note([-1.2, 3.1], 'measure along x_B')],
      [note([5.5, -2.6], fx > 0 ? 'x part > 0' : fx < 0 ? 'x part < 0' : 'x part = 0', 14)],
      [seg(p, add2(p, mul2(xb, fx)), 'hint', false, 4, `${n(fx)} along x_B`), seg(add2(p, mul2(xb, fx)), add2(p, f), 'hint', true, 2)],
    ];
  },
  misconceptions: [
    { test: (q, { f }) => len2(sub2(q, add2([5.5, 0], f))) < 0.3, hint: () => [note([5.5, -2.6], 'use B’s axes', 14)] },
    { test: (q, { t, f }) => len2(sub2(q, add2([5.5, 0], rot2v(f, t * DEG)))) < 0.3, hint: () => [note([5.5, -2.6], 'turn back, not forward', 14)] },
  ],
});

const powerBoth = defineProbe<{ t: number; p: V2; vb: V2; w: number; fb: V2; tb: number; vs: V2; fs: V2; ts: number }, number>({
  id: 'rigid.spatial-body-wrench/power-both-ways', concept: 'rigid.spatial-body-wrench', pattern: 'set-value', prompt: 'What power does the wrench deliver?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const t = r.pick([0, 90, 180, -90]), p: V2 = [r.int(1, 2), r.int(-1, 1)];
      const vb: V2 = [r.int(-1, 2), r.int(-1, 1)], w = r.pick([0, 1, -1]), fb: V2 = [r.int(-2, 2), r.int(-1, 2)], tb = r.int(-1, 1);
      const R = (a: V2) => c2(rot2v(a, t * DEG));
      const vs = c2(add2(R(vb), zx(w, mul2(p, -1)))), fs = R(fb), ts = tb + cr2(p, fs);
      const P = dot2(vb, fb) + w * tb;
      if (P !== 0 && Math.abs(P) <= 9 && len2(fb) > 0 && len2(vb) > 0) return { t, p, vb, w, fb, tb, vs, fs, ts };
    }
  },
  scene: ({ t, p, vb, w, fb, tb, vs, fs, ts }) => scene2([-4.4, -3.4, 6.4, 3.4], G(0), frame(-3, -1.5, 0, 'fixed', 'S', 0.9),
    { k: 'body', pose: { t: t * DEG, x: p[0], y: p[1] }, shape: [[-0.8, -0.5], [0.8, -0.5], [0.8, 0.5], [-0.8, 0.5]], role: 'fixed' },
    frame(p[0], p[1], t * DEG, 'given', 'B', 0.9),
    T([-3.3, 2.7], 'Vˢ', 18), { k: 'matrix', at: [-3.7, 2.4], rows: [[vs[0]], [vs[1]], [w]], cell: 26 },
    T([-1.9, 2.7], 'Fˢ', 18), { k: 'matrix', at: [-2.3, 2.4], rows: [[fs[0]], [fs[1]], [ts]], cell: 26 },
    T([4.0, 2.7], 'Vᵇ', 18), { k: 'matrix', at: [3.6, 2.4], rows: [[vb[0]], [vb[1]], [w]], cell: 26 },
    T([5.4, 2.7], 'Fᵇ', 18), { k: 'matrix', at: [5.0, 2.4], rows: [[fb[0]], [fb[1]], [tb]], cell: 26 },
    T([1, -3], 'power = ?', 20)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ vb, w, fb, tb }) => dot2(vb, fb) + w * tb,
  reveal: ({ vb, w, fb, tb, vs, fs, ts }) => [truthText([1, -2.3], `Vᵇ·Fᵇ = ${n(dot2(vb, fb) + w * tb)} = Vˢ·Fˢ`, 18), truthText([1, -1.6], `${n(dot2(vs, fs) + w * ts)}`, 14)],
  hints: ({ vb, fb }) => [
    [box([4.3, 1.7], 3.0, 2.4)],
    [note([1, 2.9], 'top·top + … ', 15)],
    [note([1, -2.3], 'Vˢ·Fˢ = Vᵇ·Fᵇ', 16)],
    [note([4.3, -0.6], `${n(vb[0])}·${n(fb[0])} + …`, 15)],
  ],
  misconceptions: [{ test: (p, { vb, fb, w, tb }) => p === -(dot2(vb, fb) + w * tb), hint: () => [note([1, -2.3], 'check each sign', 15)] }],
});

type WcMode = 'fixed' | 'carried';
const WC_OPTS = ['only Fˢ changes', 'only Fᵇ changes', 'both change', 'neither changes'];
const whichChanges = defineProbe<{ mode: WcMode; t1: number; d: V2; order: number[] }, number>({
  id: 'rigid.spatial-body-wrench/which-changes', concept: 'rigid.spatial-body-wrench', pattern: 'pick-picture', prompt: 'The body moves. Which wrench changes?', difficulty: 2,
  generate: (r) => ({ mode: r.pick<WcMode>(['fixed', 'carried']), t1: r.pick([60, 90, -60, -90]), d: [r.pick([2, 3]), r.pick([-1, 1])], order: r.shuffle([0, 1, 2, 3]) }),
  cause: 2,
  scene: ({ mode, t1, d }, t) => {
    const pose = { t: t1 * DEG * t, x: -1 + d[0] * t, y: d[1] * t };
    const at0: V2 = [-1 + 0.9, 0.6], f: V2 = [0, -1.5];
    const at = mode === 'fixed' ? at0 : add2(rot2v([0.9, 0.6], pose.t), [pose.x, pose.y]);
    const ff = mode === 'fixed' ? f : rot2v(f, pose.t);
    return scene2([-4.5, -3.2, 5.5, 3.2], G(0), frame(-3.6, -2.5, 0, 'fixed', 'S', 0.9),
      { k: 'body', pose: { t: 0, x: -1, y: 0 }, shape: [[-1, -0.7], [1, -0.7], [1, 0.7], [-1, 0.7]], role: 'fixed', dash: true, opacity: 0.5 },
      { k: 'body', pose, shape: [[-1, -0.7], [1, -0.7], [1, 0.7], [-1, 0.7]], role: 'fixed' },
      frame(pose.x, pose.y, pose.t, 'given', 'B', 0.8),
      force(sub2(at, ff), ff, 'accent', mode === 'fixed' ? 'push fixed' : 'push rides'));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => card([-3, -1.4, 3, 1.4], T([0, 0], WC_OPTS[k]!, 24))) }),
  truth: ({ mode, order }) => order.indexOf(mode === 'fixed' ? 1 : 0),
  reveal: ({ mode }) => [truthText([0.5, -2.7], mode === 'fixed' ? 'only Fᵇ changes' : 'only Fˢ changes', 18)],
  hints: ({ mode, t1, d }) => {
    const p: V2 = [-1 + d[0], d[1]];
    return [
      [ring([-3.6, -2.5], 0.6), ring(p, 0.7)],
      [note([0.5, 2.8], mode === 'fixed' ? 'push stays put' : 'push rides along')],
      [note([-2.8, -1.4], 'S never moves', 14)],
      [note([p[0], p[1] - 1.3], `B turned ${deg(t1)}`, 14), note([0.5, -2.7], 'Fᵇ uses B’s axes', 14)],
    ];
  },
  misconceptions: [{ test: (p, { order }) => order[p] === 3, hint: () => [note([0.5, -2.7], 'one view must change', 15)] }],
});
probes.push(pushInB, powerBoth, whichChanges);
