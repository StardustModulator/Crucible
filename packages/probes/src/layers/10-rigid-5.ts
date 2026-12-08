// Rigid motion, part 5: wrenches, screws and reciprocity; planar SO(2)/SE(2); hybrid velocity.
// Most force/moment ideas are shown in the plane (moments as curled arrows, + = counter-clockwise);
// ideas that only live in space (skew screw axes, pitch, spans of hinges) are drawn in 3D.
import {
  defineProbe, scene2, scene3, ring, nudge, note, mark, box, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, scramble, n, PI, DEG, v3,
  type El2, type El3, type V2, type V3, type Scene2, type ProbeDef, type Role, type Rng,
} from '../kit.ts';
import {
  cross, dot, norm, add, sub, scale, normalize, rotX, rotY, rotZ, homog, mulV, adjoint, invSE3, rank, angleDiff, mul, transpose, type Mat, type Twist,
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
/** A hinge axis seen end-on (⊙). The label sits straight below, clear of a spin arrow of radius ≤ 0.7 around it. */
const hinge = (q: V2, role: Role = 'given', label?: string, off: V2 = [0, -1.05]): El2[] => [
  { k: 'circle', c: q, r: 0.2, role }, { k: 'point', at: q, role, size: 3.5 },
  ...(label ? [T(add2(q, off), label, 14, role)] : []),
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
// C's axes may be turned: the moment about C does not care (in the plane it is one number), only f's
// components in C's axes do — the reveal shows both.
const eqMoment = defineProbe<{ b: V2; c: V2; f: V2; m: number; t: number }, number>({
  id: 'rigid.equivalent-wrench/moment-at-c', concept: 'rigid.equivalent-wrench', pattern: 'set-value', prompt: 'Move f to C. What moment appears?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const b: V2 = [r.int(-3, 3), r.int(-2, 2)], c: V2 = [r.int(-3, 3), r.int(-2, 1)], f: V2 = [r.int(-2, 2), r.int(-2, 2)], t = r.pick([0, 90, -90, 180]);
      const m = cr2(sub2(b, c), f), tip = add2(b, f);
      if (len2(f) >= 1 && len2(sub2(b, c)) >= 2 && m !== 0 && Math.abs(m) <= 10 && Math.abs(tip[0]) <= 4.5 && Math.abs(tip[1]) <= 3) return { b, c, f, m, t };
    }
  },
  scene: ({ b, c, f, t }) => scene2(EW_VIEW, G(), rect(-4.6, -3.1, 4.6, 3.1),
    frame(c[0], c[1], t * DEG, 'given', 'C'), { k: 'point', at: b, role: 'given', label: 'B' }, force(b, f, 'accent', 'f'),
    T([0, 3.6], 'moment at C = ?', 20)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ m }) => m,
  reveal: ({ c, f, m, t }) => {
    const fc = c2(rot2v(f, -t * DEG));
    return [...spin(c, m, 'truth', 0.65, `m = ${n(m)}`), A(c, add2(c, f), 'truth', undefined, 3), truthText([-3.4, 3.6], `f_C = (${n(fc[0])}, ${n(fc[1])})`, 16)];
  },
  hints: ({ b, c, f, m, t }) => {
    const u = unit2(f), foot = add2(b, mul2(u, dot2(sub2(c, b), u)));
    return [
      [ring(b, 0.4), ring(c, 0.55)],
      [...spin(c, m, 'hint', 1.0, m > 0 ? '↺ = +' : '↻ = −')],
      [lineThru(b, f), seg(c, foot, 'hint', false, 3, 'arm')],
      [A(c, b, 'hint', 'r', 2.5), note([0, -3.55], `r = (${n(b[0] - c[0])}, ${n(b[1] - c[1])})`), ...(t !== 0 ? [note([3.3, 3.6], 'C’s turn: no change', 14)] : [])],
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

/** Axes for a sketch graph (y = 0 is the horizontal axis; data → scene by kx, ky). */
function graphAxes(x0: number, x1: number, y0: number, y1: number, xl: string, yl: string, xt: number[], yt: number[], kx: number, ky: number): El2[] {
  return [seg([x0 - 0.2, 0], [x1 + 0.3, 0], 'fixed', false, 1.5), seg([x0, y0], [x0, y1], 'fixed', false, 1.5),
    T([x0, y1 + 0.4], yl, 18), T([x1 + 0.9, -0.4], xl, 14),
    ...xt.map((v) => T([v * kx, -0.4], n(v), 12, 'fixed')), ...yt.map((v) => T([x0 - 0.4, v * ky], n(v), 12, 'fixed'))];
}
const MK = 2.2, MY = 0.45, RAIL = 4.6;
const mSamples = (a: number, fy: number, f: (x: number) => number = (x) => x) => xsOf(-6.6, 6.6, 25).map((x) => MY * f((a - x / MK) * fy));
const momentSketch = defineProbe<{ a: number; fy: number }, number[]>({
  id: 'rigid.equivalent-wrench/moment-vs-distance', concept: 'rigid.equivalent-wrench', pattern: 'sketch-curve', prompt: 'C slides along the rail. Sketch its moment.', difficulty: 3,
  generate: (r) => ({ a: r.pick([-1, -0.5, 0.5, 1]), fy: r.pick([1, 1.5, -1, -1.5]) }),
  scene: ({ a, fy }) => scene2([-7.6, -3.4, 7.8, 6.6],
    ...graphAxes(-6.6, 6.6, -3, 3, 'x of C', 'm at C', [-2, -1, 1, 2, 3], [-4, -2, 2, 4], MK, MY),
    seg([-6.6, RAIL], [6.6, RAIL], 'given', false, 3), T([-6.0, RAIL + 0.45], 'rail', 14),
    seg([a * MK, RAIL - 1.4], [a * MK, 0.2], 'fixed', true, 1.2),
    force([a * MK, RAIL - fy * 0.7], [0, fy * 1.4], 'accent', 'f'),
    frame(-2 * MK, RAIL, 0, 'given', 'C', 0.6), A([-2 * MK + 0.8, RAIL + 1.1], [-2 * MK + 2.2, RAIL + 1.1], 'fixed'), A([-2 * MK - 0.4, RAIL + 1.1], [-2 * MK - 1.8, RAIL + 1.1], 'fixed')),
  widget: () => ({ k: 'sketch', from: -6.6, to: 6.6, samples: 25, yMin: -3, yMax: 3 }),
  truth: ({ a, fy }) => mSamples(a, fy),
  reveal: ({ a, fy }) => [{ k: 'curve', f: (x) => MY * (a - x / MK) * fy, from: -6.6, to: 6.6, role: 'truth', width: 3 }, truthPoint([a * MK, 0], 'm = 0')],
  hints: ({ a, fy }) => [
    [ring([a * MK, RAIL], 0.5), ring([a * MK, 0], 0.4)],
    [note([4.5, 2.6], 'farther → bigger')],
    [mark([a * MK, 0], 'C on line'), mark([-2 * MK, MY * (a + 2) * fy])],
    [{ k: 'segment', a: [-2 * MK, RAIL - 0.3], b: [a * MK, RAIL - 0.3], role: 'hint', width: 3, label: `arm ${n(a + 2)}` }, note([-2 * MK + 0.3, MY * (a + 2) * fy + (fy > 0 ? 0.5 : -0.5)], `m = ${n((a + 2) * fy)}`, 14)],
  ],
  misconceptions: [
    { test: (p, { a, fy }) => rms(p, mSamples(a, fy, Math.abs)) < 0.5, hint: ({ a }) => [note([a * MK + 2.5, -2.6], 'sign flips across')] },
    { test: (p, { a, fy }) => rms(p, mSamples(a, fy, (m) => -m)) < 0.5, hint: () => [note([3, -2.6], '↺ is +')] },
  ],
});
// F_b sits at B's origin (numbers in B's axes). Moved to C it gains the lever moment (p_b − p_c) × f, and both parts
// are then written in C's turned axes: F_c = Adᵀ_(g_bc) F_b. Cards: the right numbers and three tempting mistakes.
type WcK = 'truth' | 'reexp' | 'unturned' | 'flip';
type WcI = { pb: V2; tb: number; pc: V2; tc: number; fb: V2; taub: number; kinds: WcK[] };
const wcParts = ({ pb, tb, pc, tc, fb, taub }: WcI) => {
  const fw = c2(rot2v(fb, tb * DEG)), lever = cl(cr2(sub2(pb, pc), fw)), fc = c2(rot2v(fw, -tc * DEG));
  return { fw, lever, fc, tauc: taub + lever };
};
const wcNums = (i: WcI, k: WcK): [number, number, number] => {
  const { fc, lever, tauc } = wcParts(i);
  return k === 'truth' ? [fc[0], fc[1], tauc] : k === 'reexp' ? [fc[0], fc[1], i.taub] : k === 'unturned' ? [i.fb[0], i.fb[1], tauc] : [fc[0], fc[1], i.taub - lever];
};
const wrenchAtC = defineProbe<WcI, number>({
  id: 'rigid.equivalent-wrench/wrench-at-c', concept: 'rigid.equivalent-wrench', pattern: 'pick-picture', prompt: 'Which numbers give the same wrench at C?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const pb: V2 = [r.int(-3, 0), r.int(-1, 2)], tb = r.pick([0, 0, 90, -90]), pc: V2 = [r.int(1, 3), r.int(-2, 1)], tc = tb + r.pick([90, 180, -90]);
      const fb: V2 = [r.int(-2, 2), r.int(-2, 2)], taub = r.int(-2, 2), i = { pb, tb, pc, tc, fb, taub, kinds: [] as WcK[] };
      const { fw, lever, tauc } = wcParts(i), tip = add2(pb, fw);
      if (len2(fb) < 1 || lever === 0 || Math.abs(tauc) > 9 || Math.abs(tip[0]) > 4.6 || Math.abs(tip[1]) > 3.2 || pb[0] === 0 || pb[1] === 0 || pc[1] === 0) continue;
      return { ...i, kinds: r.shuffle<WcK>(['truth', 'reexp', 'unturned', 'flip']) };
    }
  },
  scene: (i) => {
    const { pb, tb, pc, tc, fb, taub } = i, fw = wcParts(i).fw;
    return scene2(EW_VIEW, G(), frame(pb[0], pb[1], tb * DEG, 'given', 'B'), frame(pc[0], pc[1], tc * DEG, 'given', 'C'),
      force(pb, fw, 'accent', 'f'), ...(taub !== 0 ? spin(pb, taub, 'accent', 0.6) : []),
      T([4.0, 3.5], `f_b = (${n(fb[0])}, ${n(fb[1])})`, 17), T([4.0, 2.9], `τ_b = ${n(taub)}`, 17), T([4.0, 2.35], 'in B’s axes', 14));
  },
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => { const [x, y, t] = wcNums(i, k); return card([-3, -1.7, 3, 1.7], T([0, 0.6], `f_C = (${n(x)}, ${n(y)})`, 24), T([0, -0.6], `τ_C = ${n(t)}`, 24)); }) }),
  truth: ({ kinds }) => kinds.indexOf('truth'),
  reveal: (i) => {
    const { pc, tc } = i, { fw, fc, tauc } = wcParts(i);
    return [A(pc, add2(pc, fw), 'truth', `f_C = (${n(fc[0])}, ${n(fc[1])})`, 3), ...(tauc !== 0 ? spin(pc, tauc, 'truth', 0.7, `τ_C = ${n(tauc)}`) : [truthText(add2(pc, [0, 1]), 'τ_C = 0', 15)]),
      frame(pc[0], pc[1], tc * DEG, 'truth', undefined, 1.2)];
  },
  hints: (i) => {
    const { pb, pc, tc } = i, { fw, lever } = wcParts(i);
    return [
      [ring(pb, 0.45), ring(pc, 0.55)],
      [A(pc, add2(pc, fw), 'hint', 'f moved'), A(pc, add2(pc, rot2v([1.3, 0], tc * DEG)), 'hint', 'x_C', 2)],
      [A(pc, pb, 'hint', 'r'), note([-2.5, -3.6], 'lever moment r × f')],
      [note([0.3, -3.6], `r × f = ${n(lever)}`), note([3.1, -3.6], 'read f on x_C, y_C', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { kinds }) => kinds[p] === 'reexp', hint: () => [note([0, 3.6], 'point moved: add lever')] },
    { test: (p, { kinds }) => kinds[p] === 'unturned', hint: () => [note([0, 3.6], 'turn into C’s axes')] },
    { test: (p, { kinds }) => kinds[p] === 'flip', hint: () => [note([0, 3.6], 'r runs from C to B')] },
  ],
});

// Equivalent = same work in EVERY motion. Each card: a wrench at C and, for three test motions (slide, spin about C,
// spin about Q), the power of the original force at B (grey) next to the card's power (red).
type SwK = 'truth' | 'noM' | 'flipF' | 'flipM';
type SwI = { b: V2; c: V2; q: V2; f: V2; v: V2; kinds: SwK[] };
const swWrench = ({ b, c, f }: SwI, k: SwK): { fc: V2; mc: number } => {
  const m = cr2(sub2(b, c), f);
  return k === 'truth' ? { fc: f, mc: m } : k === 'noM' ? { fc: f, mc: 0 } : k === 'flipF' ? { fc: mul2(f, -1), mc: m } : { fc: f, mc: -m };
};
/** Powers [slide, spin about C, spin about Q] of the force f at B, or of the wrench (fc, mc) at C. */
const swPowB = ({ b, c, q, f, v }: SwI) => [dot2(f, v), cr2(sub2(b, c), f), cr2(sub2(b, q), f)];
const swPowC = ({ c, q, v }: SwI, w: { fc: V2; mc: number }) => [dot2(w.fc, v), w.mc, cr2(sub2(c, q), w.fc) + w.mc];
const SW_TESTS = ['slide', 'spin C', 'spin Q'];
const swCard = (i: SwI, k: SwK): Scene2 => {
  const w = swWrench(i, k), pb = swPowB(i), pc = swPowC(i, w), big = Math.max(...pb.map(Math.abs), ...pc.map(Math.abs)), K = 1.2 / big;
  const fu = mul2(unit2(w.fc), 1.2), C0: V2 = [-2.9, 0.1];
  return card([-4.2, -1.9, 4.2, 1.9], { k: 'point', at: C0, role: 'given', size: 5 }, A(C0, add2(C0, fu), 'accent', undefined, 3),
    ...(w.mc !== 0 ? spin(C0, w.mc, 'accent', 0.4) : []), T([-2.9, -1.55], w.mc === 0 ? 'm = 0' : `m = ${n(w.mc)}`, 16), T([-3.75, -0.45], 'C', 15),
    seg([-1.4, 0], [3.9, 0], 'fixed', false, 1.2),
    ...[0, 1, 2].flatMap((j): El2[] => [
      { k: 'bar', x: -0.6 + j * 1.8 - 0.25, h: pb[j]! * K, w: 0.45, role: 'fixed' }, { k: 'bar', x: -0.6 + j * 1.8 + 0.25, h: pc[j]! * K, w: 0.45, role: 'accent' },
      T([-0.6 + j * 1.8, -1.6], SW_TESTS[j]!, 14, 'fixed')]));
};
const sameWork = defineProbe<SwI, number>({
  id: 'rigid.equivalent-wrench/same-work-test', concept: 'rigid.equivalent-wrench', pattern: 'pick-picture', prompt: 'Which wrench at C always does equal work?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const b: V2 = [r.int(-3, -1), r.int(-1, 2)], c: V2 = [r.int(0, 3), r.int(-2, 1)], q: V2 = [r.int(-3, 3), r.int(-2, 2)];
      const f: V2 = r.pick<V2>([[0, 2], [2, 0], [0, -2], [-2, 0], [1, 2], [2, -1], [-1, 2]]), v: V2 = r.pick<V2>([[1, 0], [0, 1], [1, 1], [-1, 1]]);
      const i: SwI = { b, c, q, f, v, kinds: [] };
      const m = cr2(sub2(b, c), f), pb = swPowB(i);
      if (m === 0 || dot2(f, v) === 0 || cr2(sub2(c, q), f) === 0 || pb[2] === 0 || len2(sub2(q, c)) < 1.5 || len2(sub2(q, b)) < 1.5 || Math.abs(m) > 8) continue;
      if (Math.abs(add2(b, f)[0]) > 4.6 || Math.abs(add2(b, f)[1]) > 3) continue;
      return { ...i, kinds: r.shuffle<SwK>(['truth', 'noM', 'flipF', 'flipM']) };
    }
  },
  scene: ({ b, c, q, f, v }) => scene2(EW_VIEW, G(0), rect(-4.6, -3.1, 4.6, 3.1),
    { k: 'point', at: b, role: 'given', label: 'B' }, force(b, f, 'accent', 'f'), { k: 'point', at: c, role: 'given', size: 6, label: 'C' },
    { k: 'point', at: q, role: 'fixed', size: 5, label: 'Q' }, ...spin(q, 1, 'fixed', 0.45), ...spin(c, 1, 'fixed', 0.45),
    A([5.6, 1.6], add2([5.6, 1.6], mul2(unit2(v), 1.1)), 'fixed', 'slide test', 2.5), T([6.2, 0.2], 'spin tests: C, Q', 14), T([-3.4, 3.6], 'grey: f at B', 15)),
  widget: (i) => ({ k: 'choice', options: i.kinds.map((k) => swCard(i, k)) }),
  truth: ({ kinds }) => kinds.indexOf('truth'),
  reveal: ({ b, c, f }) => [A(c, add2(c, f), 'truth', 'same f', 3), ...spin(c, cr2(sub2(b, c), f), 'truth', 0.7, `m = ${n(cr2(sub2(b, c), f))}`), truthText([0, 3.6], 'same work always', 16)],
  hints: ({ b, c, q }) => [
    [ring(c, 0.55), ring(q, 0.55)],
    [note([-1.4, -3.6], 'all must match')],
    [A(c, b, 'hint', 'r'), note(add2(mul2(add2(b, c), 0.5), mul2(unit2(rot2v(sub2(b, c), PI / 2)), 0.45)), 'lever adds m', 14)],
    [note([2.8, -3.6], 'm = r × f, same f')],
  ],
  misconceptions: [
    { test: (p, { kinds }) => kinds[p] === 'noM' || kinds[p] === 'flipM', hint: () => [note([3.0, 3.6], 'one motion is not enough', 15)] },
    { test: (p, { kinds }) => kinds[p] === 'flipF', hint: () => [note([3.0, 3.6], 'force keeps direction', 15)] },
  ],
});
// In space the moment's numbers turn too: τ_C = R_bcᵀ(τ_b − p_bc × f_b), the lower half of Adᵀ_(g_bc) F_b.
// B's axes are the scene's axes; C sits at p_bc, turned. The answer is placed in a panel drawn along C's axes.
const TC_R: { R: Mat; lab: string }[] = [
  { R: rotX(PI / 2), lab: 'Rot(x, 90°)' }, { R: rotX(-PI / 2), lab: 'Rot(x, −90°)' }, { R: rotZ(PI / 2), lab: 'Rot(z, 90°)' },
  { R: rotZ(-PI / 2), lab: 'Rot(z, −90°)' }, { R: rotY(PI / 2), lab: 'Rot(y, 90°)' },
];
const TC_P: V3[] = [[1, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 1], [0, 1, 1]];
const TC_Q: V3 = [-1.5, -2.5, 0.5];
type TcI = { k: number; p: V3; f: V3; tb: V3 };
const tcParts = ({ k, p, f, tb }: TcI) => {
  const R = TC_R[k]!.R, g = homog(R, p), Fc = mulV(transpose(adjoint(g)), [...f, ...tb]);
  const atC = sub3(tb, cross(p, f));
  return { R, g, tauC: a3(Fc.slice(3)), atC, flip: a3(mulV(transpose(R), add(tb, cross(p, f)))) };
};
const tauInC = defineProbe<TcI, V3>({
  id: 'rigid.equivalent-wrench/tau-in-c-3d', concept: 'rigid.equivalent-wrench', pattern: 'place-point', prompt: 'Place τ_C’s tip in C’s own axes.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const p = r.pick(TC_P), f = r.pick<V3>([[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [0, 0, -1]]), tb = r.pick<V3>([[0, 0, 1], [1, 0, 0], [0, 1, 0], [0, 0, -1], [-1, 0, 0]]), k = r.int(0, TC_R.length - 1);
      const i = { k, p, f, tb }, { tauC, atC, flip } = tcParts(i);
      // f_b and τ_b must be told apart, and τ_b's drawn tip must not sit on C.
      if (norm(cross(f, tb)) < 0.5 || norm(sub(sc3(tb, 0.8), p)) < 0.5 || tauC[2] < -1) continue;
      if (norm(cross(p, f)) < 0.5 || norm(tauC) > 2.3 || norm(tauC) < 0.5 || norm(sub(tauC, atC)) < 0.5 || norm(sub(tauC, tb)) < 0.5 || norm(sub(tauC, flip)) < 0.5) continue;
      return i;
    }
  },
  scene: (i) => {
    const { k, p, f, tb } = i, { g } = tcParts(i);
    return scene3([floor(6), F3(I4, 'given', 'B', 0.8), F3(g, 'given', 'C', 0.8), S3([0, 0, 0], p, 'fixed', true),
      A3([0, 0, 0], f, 'accent', 'f_b', 4), A3([0, 0, 0], sc3(tb, 0.8), 'accent', 'τ_b', 2.5),
      T3([1.6, 1.8, 2.6], `f_b = ${vstr(f)}`, 'accent'), T3([1.6, 1.8, 2.2], `τ_b = ${vstr(tb)}`, 'accent'), T3([1.6, 1.8, 1.8], `p_bc = ${vstr(p)}`), T3([1.6, 1.8, 1.4], `R_bc = ${TC_R[k]!.lab}`),
      A3(TC_Q, add3(TC_Q, [1.6, 0, 0]), 'x', 'x_C', 2.5), A3(TC_Q, add3(TC_Q, [0, 1.6, 0]), 'y', 'y_C', 2.5), A3(TC_Q, add3(TC_Q, [0, 0, 1.6]), 'z', 'z_C', 2.5),
      A3(TC_Q, add3(TC_Q, [-1.6, 0, 0]), 'fixed', undefined, 1), A3(TC_Q, add3(TC_Q, [0, -1.6, 0]), 'fixed', undefined, 1), A3(TC_Q, add3(TC_Q, [0, 0, -1.2]), 'fixed', undefined, 1),
      ...[-1, 1].flatMap((t) => [P3(add3(TC_Q, [t, 0, 0]), 'fixed', undefined, 0.04), P3(add3(TC_Q, [0, t, 0]), 'fixed', undefined, 0.04), P3(add3(TC_Q, [0, 0, t]), 'fixed', undefined, 0.04)]),
      T3(add3(TC_Q, [0, 0, 2.0]), 'in C’s axes')],
    { distance: 8, target: [-0.3, -0.6, 0.6], yaw: -0.75, pitch: 0.45 });
  },
  widget: () => ({ k: 'point3', start: add3(TC_Q, [0.75, 0.75, 0.75]), snap: 0.25 }),
  truth: (i) => add3(TC_Q, tcParts(i).tauC),
  tolerance: 0.25,
  reveal: (i) => {
    const { p } = i, { R, tauC, atC } = tcParts(i);
    return [A3(TC_Q, add3(TC_Q, tauC), 'truth', `τ_C = ${vstr(tauC)}`, 4), A3(p, add3(p, mulV(R, tauC)), 'truth', 'same arrow at C', 2.5), T3(add3(TC_Q, [0, 0, 2.45]), `B’s axes: ${vstr(atC)}`, 'truth')];
  },
  hints: (i) => {
    const { p, f } = i, { R, atC } = tcParts(i), lever = sub3([0, 0, 0], cross(p, f));
    return [
      [ring3([0, 0, 0], 0.3), ring3(p, 0.3)],
      [A3(p, [0, 0, 0], 'hint', 'r = −p_bc', 2.5), note3(add3(p, [0, 0, 0.7]), 'τ_b + r × f')],
      // Labelled at its middle: in hint 4, C's axis arrows end where this arrow's tip may be.
      [A3(p, add3(p, atC), 'hint', undefined, 3), note3(add3(add3(p, sc3(atC, 0.5)), [0, 0, 0.3]), 'moment at C'), note3(add3(TC_Q, [0, 0, 2.5]), `r × f = ${vstr(lever)}`)],
      [note3(add3(TC_Q, [0, 0, -1.6]), `B’s axes: ${vstr(atC)}`), ...(['x', 'y', 'z'] as const).map((a, j) => A3(p, add3(p, sc3([R[0]![j]!, R[1]![j]!, R[2]![j]!], 1.2)), 'hint', `${a}_C`, 2))],
    ];
  },
  misconceptions: [
    { test: (q, i) => norm(sub(q, add(TC_Q, i.tb))) < 0.25, hint: () => [note3(add3(TC_Q, [0, 0, 3.0]), 'f misses C: add lever')] },
    { test: (q, i) => norm(sub(q, add(TC_Q, tcParts(i).atC))) < 0.25, hint: () => [note3(add3(TC_Q, [0, 0, 3.0]), 'now turn into C’s axes')] },
    { test: (q, i) => norm(sub(q, add(TC_Q, tcParts(i).flip))) < 0.25, hint: () => [note3(add3(TC_Q, [0, 0, 3.0]), 'r runs from C to B')] },
  ],
});
probes.push(eqMoment, slideOrAdd, momentSketch, wrenchAtC, sameWork, tauInC);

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
      rect(2.6, -3.3, 8.4, 3.3, 'fixed', true), T([3.9, 3.0], 'in B’s axes', 15),
      A([5.5, 0], [8.2, 0], 'x', 'x_B', 2), A([5.5, 0], [5.5, 3.0], 'y', 'y_B', 2),
      seg([2.8, 0], [5.5, 0], 'x', false, 1), seg([5.5, -3.1], [5.5, 0], 'y', false, 1),
      ...[-2, -1, 1, 2].map((k): El2 => seg([5.5 + k, -0.1], [5.5 + k, 0.1], 'fixed', false, 1.5)),
      ...[-2, -1, 1, 2].map((k): El2 => seg([5.4, k], [5.6, k], 'fixed', false, 1.5)));
  },
  widget: () => ({ k: 'vector', from: [5.5, 0], start: [6.5, 0.5], snap: 0.5 }),
  truth: ({ t, f }) => c2(add2([5.5, 0], rot2v(f, -t * DEG))),
  reveal: ({ t, f }) => [truthArrow([5.5, 0], c2(add2([5.5, 0], rot2v(f, -t * DEG))), 'f_B')],
  hints: ({ t, p, f }) => {
    const xb = rot2v([1, 0], t * DEG), fx = cl(dot2(f, xb));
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

// Power needs both six-vectors in one frame. Only Vᵇ (B's axes, about B) and Fˢ (S's axes, about S) are given, so the
// learner must carry one across first: f_b = Rᵀ fˢ, τ_b = τˢ − p × fˢ. S sits at the grid origin, so p is read off the grid.
type PbI = { t: number; p: V2; vb: V2; w: number; fb: V2; tb: number; vs: V2; fs: V2; ts: number };
const pbPower = ({ vb, w, fb, tb }: PbI) => cl(dot2(vb, fb) + w * tb);
const pbMixed = ({ vb, w, fs, ts }: PbI) => cl(dot2(vb, fs) + w * ts);
const powerBoth = defineProbe<PbI, number>({
  id: 'rigid.spatial-body-wrench/power-both-ways', concept: 'rigid.spatial-body-wrench', pattern: 'set-value', prompt: 'What power does the wrench deliver?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const t = r.pick([0, 90, 180, -90, 90, -90]), p: V2 = [r.int(2, 3), r.int(-1, 1)];
      const vb: V2 = [r.int(-1, 2), r.int(-1, 1)], w = r.pick([0, 1, -1]), fb: V2 = [r.int(-2, 2), r.int(-1, 2)], tb = r.int(-1, 1);
      const R = (a: V2) => c2(rot2v(a, t * DEG));
      const vs = c2(add2(R(vb), zx(w, mul2(p, -1)))), fs = R(fb), ts = cl(tb + cr2(p, fs)), i = { t, p, vb, w, fb, tb, vs, fs, ts };
      const P = pbPower(i), tips = [add2(p, R(vb)), add2(p, fs)];
      if (P === 0 || Math.abs(P) > 9 || len2(fb) === 0 || len2(vb) === 0 || pbMixed(i) === P || Math.abs(ts) > 9) continue;
      if (tips.some((q) => q[0] > 6 || Math.abs(q[1]) > 3) || (t === 0 && w === 0)) continue;
      return i;
    }
  },
  scene: ({ t, p, vb, w, fs, ts }) => scene2([-4.4, -3.4, 6.4, 3.4], G(0), frame(0, 0, 0, 'fixed', 'S', 0.9),
    { k: 'body', pose: { t: t * DEG, x: p[0], y: p[1] }, shape: [[-0.8, -0.5], [0.8, -0.5], [0.8, 0.5], [-0.8, 0.5]], role: 'fixed' },
    frame(p[0], p[1], t * DEG, 'given', 'B', 0.9),
    A([p[0], p[1]], add2(p, rot2v(vb, t * DEG)), 'given', 'v', 2.5), force(p, fs, 'accent', 'f'),
    ...(w !== 0 ? spin(p, w, 'given', 0.45) : []),
    T([-3.3, 2.7], 'Vᵇ', 18), { k: 'matrix', at: [-3.7, 2.4], rows: [[vb[0]], [vb[1]], [w]], cell: 26 },
    T([-1.9, 2.7], 'Fˢ', 18), { k: 'matrix', at: [-2.3, 2.4], rows: [[fs[0]], [fs[1]], [ts]], cell: 26 },
    T([-3.3, 0.85], 'in B', 13), T([-1.9, 0.85], 'in S', 13),
    T([3.6, -3], 'power = ?', 20)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: (i) => pbPower(i),
  reveal: (i) => [truthText([3.6, 2.9], `Fᵇ = (${n(i.fb[0])}, ${n(i.fb[1])}, ${n(i.tb)})`, 16), truthText([3.6, 2.3], `Vᵇ·Fᵇ = ${n(pbPower(i))}`, 18),
    truthText([3.6, -2.3], `Vˢ·Fˢ = ${n(cl(dot2(i.vs, i.fs) + i.w * i.ts))}`, 15)],
  hints: ({ t, p, fs, fb, ts, tb }) => [
    [box([-2.6, 1.7], 3.4, 2.4), note([-2.6, -0.2], 'frames differ', 14)],
    [note([3.6, 2.9], 'carry Fˢ to B', 15)],
    [note([3.6, 2.3], `f_b = (${n(fb[0])}, ${n(fb[1])})`, 15), note([3.6, 1.7], t === 0 ? 'axes agree' : `turn by ${deg(-t)}`, 14)],
    [note([3.6, -2.3], `τ_b = ${n(ts)} − p × f`, 15), note([3.6, -1.7], `p × f = ${n(cl(ts - tb))}`, 14), mark(p)],
  ],
  misconceptions: [
    { test: (x, i) => x === pbMixed(i), hint: () => [note([3.6, -1.1], 'same frame first', 15)] },
    { test: (x, i) => x === -pbPower(i), hint: () => [note([3.6, -1.1], 'check each sign', 15)] },
  ],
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
// F^s is the same push seen from the fixed origin S in S's axes: f^s = R f_b, τ^s = τ_b + p × f^s.
type SmI = { p: V2; t: number; fb: V2; tb: number };
const smParts = ({ p, t, fb, tb }: SmI) => { const fs = c2(rot2v(fb, t * DEG)), lever = cl(cr2(p, fs)); return { fs, lever, ts: tb + lever }; };
const SM_BOX: V2[] = [[-0.8, -0.5], [0.8, -0.5], [0.8, 0.5], [-0.8, 0.5]];
const spatialMoment = defineProbe<SmI, number>({
  id: 'rigid.spatial-body-wrench/spatial-moment', concept: 'rigid.spatial-body-wrench', pattern: 'set-value', prompt: 'Set τˢ, the moment about S.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(2, 3), r.int(-2, 2)], t = r.pick([90, 180, -90]), fb: V2 = [r.int(-2, 2), r.int(-2, 2)], tb = r.int(-2, 2), i = { p, t, fb, tb };
      const { fs, lever, ts } = smParts(i), tip = add2(p, fs);
      if (len2(fb) < 1 || lever === 0 || ts === 0 || Math.abs(ts) > 10 || tb + cr2(p, fb) === ts || Math.abs(tip[1]) > 3.3 || tip[0] > 5.2) continue;
      return i;
    }
  },
  scene: (i) => {
    const { p, t, fb, tb } = i, { fs } = smParts(i);
    return scene2([-4, -4, 7, 4], G(1), frame(0, 0, 0, 'given', 'S', 1),
      { k: 'body', pose: { t: t * DEG, x: p[0], y: p[1] }, shape: SM_BOX, role: 'fixed' }, frame(p[0], p[1], t * DEG, 'given', 'B', 0.9),
      force(p, fs, 'accent', 'f'), ...(tb !== 0 ? spin(p, tb, 'accent', 0.75) : []),
      T([-2.4, 3.5], `f_b = (${n(fb[0])}, ${n(fb[1])})`, 17), T([-2.4, 2.9], `τ_b = ${n(tb)}`, 17), T([-2.4, 2.35], 'in B’s axes', 14),
      T([2.5, 3.6], 'τˢ = ?', 20));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: (i) => smParts(i).ts,
  reveal: (i) => { const { fs, ts } = smParts(i); return [A([0, 0], fs, 'truth', 'fˢ = R f_b', 3), ...spin([0, 0], ts, 'truth', 0.8, `τˢ = ${n(ts)}`)]; },
  hints: (i) => {
    const { p, tb } = i, { fs, lever } = smParts(i);
    return [
      [ring([0, 0], 0.6), ring(p, 0.6)],
      [A([0, 0], p, 'hint', 'r'), note([2.5, -3.6], 'τˢ = τ_b + r × f')],
      [seg(p, add2(p, [fs[0], 0]), 'hint', false, 3), seg(add2(p, [fs[0], 0]), add2(p, fs), 'hint', false, 3), note([-1.4, -3.6], `f in S: (${n(fs[0])}, ${n(fs[1])})`, 15)],
      [...spin([0, 0], lever, 'hint', 1.3, `r × f = ${n(lever)}`), ...(tb === 0 ? [note([2.5, -3.0], 'τ_b = 0', 15)] : [])],
    ];
  },
  misconceptions: [
    { test: (x, { tb }) => x === tb, hint: () => [note([2.5, 3.0], 'S is far: add lever')] },
    { test: (x, { p, fb, tb }) => x === tb + cr2(p, fb), hint: () => [note([2.5, 3.0], 'turn f_b into S axes')] },
    { test: (x, i) => x === i.tb - smParts(i).lever, hint: () => [note([2.5, 3.0], 'r runs from S to B')] },
  ],
});
probes.push(pushInB, powerBoth, whichChanges, spatialMoment);

// ═════════════ rigid.grasp-wrench-preview ═════════════
// A box with frame O at its centre; fingers push straight into faces.
const BW = 2.2, BH = 1.3;
type Finger = { at: V2; f: V2 };
const fingerAt = (face: 'L' | 'R' | 'T' | 'B', s: number, mag: number): Finger =>
  face === 'L' ? { at: [-BW, s], f: [mag, 0] } : face === 'R' ? { at: [BW, s], f: [-mag, 0] } : face === 'T' ? { at: [s, BH], f: [0, -mag] } : { at: [s, -BH], f: [0, mag] };
/** A finger: a round pad behind the contact plus the push arrow ending on the face. */
const fingerEls = (o: V2, g: Finger, role: Role = 'accent', label?: string): El2[] => {
  const at = add2(o, g.at), from = sub2(at, mul2(unit2(g.f), 0.4 + len2(g.f) * 0.55));
  return [{ k: 'circle', c: sub2(from, mul2(unit2(g.f), 0.28)), r: 0.25, role: 'fixed', fill: true }, A(from, at, role, label, 3.5)];
};
const boxEls = (o: V2, role: Role = 'fixed', label = 'O'): El2[] => [rect(o[0] - BW, o[1] - BH, o[0] + BW, o[1] + BH, role), frame(o[0], o[1], 0, 'given', label, 0.7)];
const fMoment = (gs: Finger[]) => gs.reduce((s, g) => s + cr2(g.at, g.f), 0);
const FACES = ['L', 'R', 'T', 'B'] as const;
const graspMoment = defineProbe<{ gs: Finger[]; m: number }, number>({
  id: 'rigid.grasp-wrench-preview/net-moment', concept: 'rigid.grasp-wrench-preview', pattern: 'set-value', prompt: 'Two fingers push. Net moment about O?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [f1, f2] = r.shuffle([...FACES]).slice(0, 2) as ('L' | 'R' | 'T' | 'B')[];
      const pos = (f: string) => (f === 'L' || f === 'R' ? r.pick([-1, -0.5, 0.5, 1]) : r.pick([-2, -1.5, -1, 1, 1.5, 2]));
      const gs = [fingerAt(f1!, pos(f1!), r.pick([1, 1.5, 2])), fingerAt(f2!, pos(f2!), r.pick([1, 1.5, 2]))];
      const m = fMoment(gs);
      if (m !== 0 && Math.abs(m) <= 8) return { gs, m };
    }
  },
  scene: ({ gs }) => scene2([-5.5, -3.6, 5.5, 3.6], G(0), ...boxEls([0, 0]), ...gs.flatMap((g, k) => fingerEls([0, 0], g, 'accent', `${n(len2(g.f))}`)),
    T([0, 3.3], 'net m at O = ?', 20), ...[-2, -1, 1, 2].map((x) => T([x, -BH - 0.3], String(x), 12, 'fixed')), ...[-1, 1].map((y) => T([-BW - 0.3, y], String(y), 12, 'fixed'))),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ m }) => m,
  reveal: ({ m, gs }) => [...spin([0, 0], m, 'truth', 0.9, `m = ${n(m)}`), A([0, 0], add2([0, 0], gs.reduce<V2>((s, g) => add2(s, g.f), [0, 0])), 'truth', 'net f', 3)],
  hints: ({ gs }) => {
    const ms = gs.map((g) => cr2(g.at, g.f));
    return [
      [ring([0, 0], 0.5), ...gs.map((g) => ring(g.at, 0.35))],
      gs.flatMap((g, k) => spin(add2(g.at, mul2(unit2(g.at), 0.9)), ms[k]!, 'hint', 0.35)),
      gs.map((g) => lineThru(g.at, g.f, 5)),
      [ring(gs[0]!.at, 0.5), note(add2(gs[0]!.at, mul2(unit2(gs[0]!.at), 1.75)), signed(ms[0]!), 15)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p === -m, hint: () => [note([0, -3.3], '↺ counts +')] },
    { test: (p, { gs }) => gs.some((g) => p === cr2(g.at, g.f)), hint: () => [note([0, -3.3], 'add both fingers')] },
  ],
});

const GK = 2.5, GY = 0.4, BW2 = 2.2, BH2 = 0.7, GC = 6.6;
const gMom = (y1: number, a: number, b: number, side: 'T' | 'B', s: number) => -a * y1 + (side === 'T' ? -b * s : b * s);
const gSamples = (i: { y1: number; a: number; b: number; side: 'T' | 'B' }, f: (s: number) => number = (s) => gMom(i.y1, i.a, i.b, i.side, s)) => xsOf(-5.5, 5.5, 23).map((x) => GY * f(x / GK));
const graspSketch = defineProbe<{ y1: number; a: number; b: number; side: 'T' | 'B' }, number[]>({
  id: 'rigid.grasp-wrench-preview/slide-contact', concept: 'rigid.grasp-wrench-preview', pattern: 'sketch-curve', prompt: 'One finger slides along. Sketch the net moment.', difficulty: 3,
  generate: (r) => ({ y1: r.pick([-0.5, 0.5]), a: r.pick([1, 2]), b: r.pick([1, 1.5, 2]), side: r.pick<'T' | 'B'>(['T', 'B']) }),
  scene: ({ y1, a, b, side }) => {
    const sy = side === 'T' ? GC + BH2 * GK : GC - BH2 * GK, slider: Finger = { at: [-1 * GK, sy], f: [0, side === 'T' ? -b : b] };
    return scene2([-7.4, -3.2, 7.6, 10.6],
      ...graphAxes(-5.5, 5.5, -2.7, 2.7, 's', 'net m', [-2, -1, 1, 2], [-6, -3, 3, 6], GK, GY),
      rect(-BW2 * GK, GC - BH2 * GK, BW2 * GK, GC + BH2 * GK), frame(0, GC, 0, 'given', 'O', 0.7),
      ...fingerEls([0, 0], { at: [-BW2 * GK, GC + y1 * GK], f: [a, 0] }, 'accent', `${a}`), T([-BW2 * GK + 0.9, GC + y1 * GK], `y = ${n(y1)}`, 13),
      ...fingerEls([0, 0], slider, 'accent', `${b}`), A([0.2 - GK, side === 'T' ? sy + 2.6 : sy - 2.6], [2.2 - GK, side === 'T' ? sy + 2.6 : sy - 2.6], 'fixed', 'slides'),
      T([-1 * GK, side === 'T' ? sy - 0.35 : sy + 0.35], 's', 14),
      seg([-BW2 * GK, GC - BH2 * GK], [-BW2 * GK, 0.2], 'fixed', true, 1), seg([BW2 * GK, GC - BH2 * GK], [BW2 * GK, 0.2], 'fixed', true, 1));
  },
  widget: () => ({ k: 'sketch', from: -5.5, to: 5.5, samples: 23, yMin: -2.7, yMax: 2.7 }),
  truth: (i) => gSamples(i),
  reveal: ({ y1, a, b, side }) => [{ k: 'curve', f: (x) => GY * gMom(y1, a, b, side, x / GK), from: -5.5, to: 5.5, role: 'truth', width: 3 }],
  hints: ({ y1, a, b, side }) => [
    [ring([-BW2 * GK, GC + y1 * GK], 0.5), note([-3.5, 3.4], 'one part fixed', 14)],
    [note([4, -2.4], side === 'T' ? 'right → ↻ more' : 'right → ↺ more')],
    [mark([0, GY * gMom(y1, a, b, side, 0)], 's = 0')],
    [mark([2 * GK, GY * gMom(y1, a, b, side, 2)]), note([2 * GK, GY * gMom(y1, a, b, side, 2) + 0.5], n(gMom(y1, a, b, side, 2)), 14)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, gSamples(i, (s) => -a1(i) * i.y1 - (gMom(i.y1, i.a, i.b, i.side, s) + i.a * i.y1))) < 0.4, hint: () => [note([0, -2.4], 'which way?')] },
    { test: (p, i) => rms(p, gSamples(i, (s) => gMom(i.y1, i.a, i.b, i.side, s) + i.a * i.y1)) < 0.25, hint: () => [note([0, -2.4], 'add fixed finger')] },
  ],
});
const a1 = (i: { a: number }) => i.a;

type ZKind = 'colX' | 'colY' | 'offset' | 'unequal' | 'corner' | 'same';
const zeroCard = (k: ZKind, v: number): Finger[] => {
  switch (k) {
    case 'colX': return [fingerAt('L', v * 0.5, 1.5), fingerAt('R', v * 0.5, 1.5)];
    case 'colY': return [fingerAt('T', v, 1.5), fingerAt('B', v, 1.5)];
    case 'offset': return [fingerAt('L', 0.8, 1.5), fingerAt('R', -0.8, 1.5)];
    case 'unequal': return [fingerAt('T', v, 2), fingerAt('B', v, 1)];
    case 'corner': return [fingerAt('L', 0, 1.5), fingerAt('B', 0, 1.5)];
    case 'same': return [fingerAt('T', -1.2, 1.5), fingerAt('T', 1.2, 1.5)];
  }
};
const isZero = (gs: Finger[]) => Math.abs(fMoment(gs)) < 1e-9 && len2(gs.reduce<V2>((s, g) => add2(s, g.f), [0, 0])) < 1e-9;
const graspZero = defineProbe<{ kinds: ZKind[]; v: number }, number[]>({
  id: 'rigid.grasp-wrench-preview/zero-net', concept: 'rigid.grasp-wrench-preview', pattern: 'pick-picture', prompt: 'Pick every grasp with zero net wrench.', difficulty: 2,
  generate: (r) => {
    const yes = r.shuffle<ZKind>(['colX', 'colY']).slice(0, r.int(1, 2)), no = r.shuffle<ZKind>(['offset', 'unequal', 'corner', 'same']).slice(0, 4 - yes.length);
    return { kinds: r.shuffle([...yes, ...no]), v: r.pick([-1, 0, 1]) };
  },
  scene: () => scene2([-5.5, -3.2, 5.5, 3.2], ...boxEls([0, 0]), T([0, 2.6], 'net f = 0 and m = 0 ?', 20)),
  widget: ({ kinds, v }) => ({ k: 'pick', options: kinds.map((k) => card([-6.4, -3.2, 6.4, 3.2], ...boxEls([0, 0], 'fixed', ''), ...zeroCard(k, v).flatMap((g) => fingerEls([0, 0], g)))) }),
  truth: ({ kinds, v }) => kinds.map((k, i) => (isZero(zeroCard(k, v)) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds, v }) => [truthText([0, -2.6], kinds.map((k, i) => (isZero(zeroCard(k, v)) ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), 26)],
  hints: () => [
    [ring([0, 0], 0.6)],
    [note([0, -1.9], 'forces must cancel'), A([-3.6, 0], [-BW, 0], 'hint'), A([3.6, 0], [BW, 0], 'hint')],
    [note([0, -2.6], 'moments cancel too')],
    [lineThru([0, 0.8], [1, 0], 4), note([3.7, 1.3], 'same line', 14)],
  ],
  misconceptions: [{ test: (p, { kinds }) => p.some((j) => kinds[j] === 'offset'), hint: () => [note([0, -2.6], 'offset pair turns')] }],
});
probes.push(graspMoment, graspSketch, graspZero);

// ═════════════ rigid.wrench-along-screw ═════════════
const AXES3 = ['x', 'y', 'z'] as const;
const screwMoment = defineProbe<{ ax: 'x' | 'y' | 'z'; q: V3; h: number; M: number }, V3>({
  id: 'rigid.wrench-along-screw/moment-arrow', concept: 'rigid.wrench-along-screw', pattern: 'place-point', prompt: 'Place the tip of the moment τ.', difficulty: 3,
  generate: (r) => {
    const ax = r.pick(AXES3), q = [0, 0, 0] as number[];
    const others = [0, 1, 2].filter((k) => k !== AXES3.indexOf(ax));
    q[others[0]!] = r.pick([-1, 1]); if (r() < 0.5) q[others[1]!] = r.pick([-1, 1]);
    return { ax, q: v3(q), h: r.pick([0, 0.5, 1, -0.5]), M: r.pick([1, 2]) };
  },
  scene: ({ ax, q, h, M }) => {
    const w = UNIT[ax]!, tip = add3(q, sc3(w, M));
    return scene3([floor(5), F3(I4, 'fixed', 'S', 0.6), AX3(q, w, 'accent', 5), A3(q, tip, 'accent', 'f'), P3(q, 'given', 'q'),
      T3(add3(q, add3(sc3(w, -1.6), [0, 0, 0.3])), `h = ${n(h)}, M = ${M}`)],
      // An upright f (2 long) needs more height than a level one.
      ax === 'z' ? { distance: 8, target: [0, 0, 0.2], yaw: -1.05, pitch: 0.42 } : { distance: 7, target: [0, 0, -0.2], yaw: -1.05, pitch: 0.42 });
  },
  widget: ({ ax }) => ({ k: 'point3', start: ax === 'z' ? [0.6, -0.6, 0] : [0, 0, 0.8], snap: 0.25 }),
  truth: ({ ax, q, h, M }) => a3(scale(wrenchOf(UNIT[ax]!, q, h).slice(3), M)),
  tolerance: 0.25,
  // τ = q × f (lever part) + h f (pitch part), drawn tip to tail.
  reveal: ({ ax, q, h, M }) => {
    const w = UNIT[ax]!, t = a3(scale(wrenchOf(w, q, h).slice(3), M)), lever = sc3(cross(q, w), M);
    // 'h f' sits beside its own leg (pushed away from τ), so it never lands on τ's tip label.
    const hfAt = add3(sc3(add(lever, t), 0.5), sc3(normalize(lever), 0.4));
    return [A3([0, 0, 0], lever, 'truth', 'q × f', 2.5), ...(h !== 0 ? [A3(lever, t, 'truth', undefined, 2.5), T3(hfAt, 'h f', 'truth')] : []), A3([0, 0, 0], t, 'truth', 'τ', 4), P3(t, 'truth')];
  },
  hints: ({ ax, q, h, M }) => {
    const w = UNIT[ax]!, lever = sc3(cross(q, w), M);
    return [
      [ring3([0, 0, 0], 0.3), ring3(q, 0.3)],
      [A3([0, 0, 0], q, 'hint', 'r = q'), note3(add3(sc3(q, -0.9), [0, 0, -0.3]), 'τ = r × f + h f')],
      [nudge3([0, 0, 0], sc3(normalize(cross(q, w)), 1.1), 'r × f way')],
      [A3([0, 0, 0], lever, 'hint', 'r × f'), ...(h !== 0 ? [note3(add3(lever, [0, 0, 0.4]), `then ${signed(h * M)} f̂`)] : [note3(add3(lever, [0, 0, 0.4]), 'h = 0')])],
    ];
  },
  misconceptions: [
    { test: (p, { ax, q, h, M }) => h !== 0 && norm(sub(p, scale(cross(q, UNIT[ax]!), M))) < 0.3, hint: ({ h }) => [note3([0, 0, 2.2], `add h·f, h = ${n(h)}`)] },
    { test: (p, { ax, q, h, M }) => norm(sub(p, add(scale(cross(q, UNIT[ax]!), -M), scale(UNIT[ax]!, h * M)))) < 0.3, hint: () => [note3([0, 0, 2.2], 'r × f, not f × r')] },
  ],
});

type PKind = 'force' | 'plus' | 'minus' | 'moment';
const PITCH_OF: Record<PKind, string> = { force: '0', plus: '0.5', minus: '−0.5', moment: '∞' };
const pitchCard = (k: PKind): Scene2 => card([-3.2, -1.3, 3.2, 1.3], seg([-3, 0], [3, 0], 'fixed', true, 1.5),
  ...(k !== 'moment' ? [A([-1.4, 0.35], [1.4, 0.35], 'accent', 'f', 3.5)] : []),
  ...(k === 'plus' ? dbl([-0.8, -0.45], [0.8, -0.45], 'accent') : k === 'minus' ? dbl([0.8, -0.45], [-0.8, -0.45], 'accent') : k === 'moment' ? dbl([-1.2, 0], [1.2, 0], 'accent', 'τ') : []));
const pitchPick = defineProbe<{ k: PKind; order: PKind[] }, number>({
  id: 'rigid.wrench-along-screw/pitch-picture', concept: 'rigid.wrench-along-screw', pattern: 'pick-picture', prompt: 'Which wrench lies along this screw?', difficulty: 2,
  generate: (r) => ({ k: r.pick<PKind>(['force', 'plus', 'minus', 'moment']), order: r.shuffle<PKind>(['force', 'plus', 'minus', 'moment']) }),
  scene: ({ k }) => scene2([-5, -2.6, 5, 2.6], seg([-4.6, 0], [4.6, 0], 'accent', true, 2), T([4.3, 0.4], 'axis', 14, 'accent'),
    T([0, 1.8], `pitch h = ${PITCH_OF[k]}`, 28), A([-4.2, -1.6], [-3.2, -1.6], 'given'), T([-1.9, -1.6], '= force', 15), ...dbl([0.9, -1.6], [1.9, -1.6]), T([3.2, -1.6], '= moment', 15)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(pitchCard) }),
  truth: ({ k, order }) => order.indexOf(k),
  reveal: ({ k }) => [truthText([0, 0.9], k === 'force' ? 'pure force' : k === 'moment' ? 'pure moment' : k === 'plus' ? 'both, same way' : 'force + moment, opposite', 18)],
  hints: ({ k }) => [
    [box([0, 1.8], 5.2, 0.9)],
    [note([0, 0.9], 'moment = h·force', 15)],
    [note([0, -0.6], k === 'moment' ? 'h = ∞: f → 0' : k === 'force' ? 'h = 0: no moment' : 'h ≠ 0: both', 15)],
    [note([0, -2.3], k === 'minus' ? 'h < 0: moment flips' : 'h > 0: moment along f', 14)],
  ],
  misconceptions: [
    { test: (p, { k, order }) => k === 'moment' && order[p] === 'force', hint: () => [note([0, -0.6], '∞ pitch: no force')] },
    { test: (p, { k, order }) => k === 'force' && order[p] === 'moment', hint: () => [note([0, -0.6], '0 pitch: no moment')] },
  ],
});

type SqMode = 'along' | 'across';
const SQ_OPTS = ['nothing changes', 'only τ changes', 'only f changes', 'both change'];
const slideQ = defineProbe<{ mode: SqMode; h: number; order: number[] }, number>({
  id: 'rigid.wrench-along-screw/slide-q', concept: 'rigid.wrench-along-screw', pattern: 'pick-picture', prompt: 'Point q slides. Does the wrench change?', difficulty: 2,
  generate: (r) => ({ mode: r.pick<SqMode>(['along', 'across']), h: r.pick([0, 0.5]), order: r.shuffle([0, 1, 2, 3]) }),
  cause: 2,
  scene: ({ mode, h }, t) => {
    const q0: V3 = [0, 1, 0], q: V3 = mode === 'along' ? [1.5 * t - 0.5, 1, 0] : [-0.5, 1 + 1.2 * t, 0];
    return scene3([floor(5), F3(I4, 'fixed', 'S', 0.6), AX3(mode === 'along' ? q0 : q, [1, 0, 0], 'accent', 5), A3(q, add3(q, [1.2, 0, 0]), 'accent', 'f'), P3(q, 'given', 'q'),
      ...(mode === 'across' ? [AX3([-0.5, 1, 0], [1, 0, 0], 'fixed', 5)] : []), T3([-2.2, 0, 1.4], `h = ${n(h)}`)],
    { distance: 5.2, target: [0, 0.8, 0.2], yaw: -1.2, pitch: 0.55 });
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => card([-3, -1.4, 3, 1.4], T([0, 0], SQ_OPTS[k]!, 24))) }),
  truth: ({ mode, order }) => order.indexOf(mode === 'along' ? 0 : 1),
  reveal: ({ mode }) => [T3([0, 1, 1.6], mode === 'along' ? 'same line' : 'line moved', 'truth')],
  hints: ({ mode }) => [
    [ring3(mode === 'along' ? [1, 1, 0] : [-0.5, 2.2, 0], 0.3)],
    [note3([1.5, 1, 1.0], 'f follows the axis')],
    [note3([-1.5, 1, 1.0], 'τ = −f × q + h f')],
    [note3([0, 1, -0.6], mode === 'along' ? 'same line?' : 'line moved?')],
  ],
  misconceptions: [{ test: (p, { order }) => order[p] === 2 || order[p] === 3, hint: () => [note3([0, 1, 2.0], 'direction never changed')] }],
});
probes.push(screwMoment, pitchPick, slideQ);

// ═════════════ rigid.poinsot ═════════════
const PV = [-6, -4, 6, 4] as const;
/** Intersection of lines p1 + s d1 and p2 + t d2. */
const meet = (p1: V2, d1: V2, p2: V2, d2: V2): V2 => { const s = cr2(sub2(p2, p1), d2) / cr2(d1, d2); return add2(p1, mul2(d1, s)); };
const netLine = defineProbe<{ p1: V2; f1: V2; p2: V2; f2: V2; X: V2 }, V2>({
  id: 'rigid.poinsot/net-line', concept: 'rigid.poinsot', pattern: 'place-point', prompt: 'Drop a point on the net force’s line.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const p1: V2 = [r.int(-4, -1), r.int(-2, 2)], p2: V2 = [r.int(1, 4), r.int(-2, 2)];
      const f1: V2 = [r.int(-2, 2), r.int(-2, 2)], f2: V2 = [r.int(-2, 2), r.int(-2, 2)];
      if (len2(f1) < 1 || len2(f2) < 1 || Math.abs(cr2(f1, f2)) < 1) continue;
      const X = meet(p1, f1, p2, f2), F = add2(f1, f2);
      if (len2(F) < 1 || Math.abs(X[0]) > 4.5 || Math.abs(X[1]) > 3 || len2(sub2(X, p1)) < 1.2 || len2(sub2(X, p2)) < 1.2) continue;
      if (lineDist(add2(X, [1.5, -1.5]), X, F) < 0.6 || lineDist([-5, -3.2], X, F) < 1 || [add2(p1, f1), add2(p2, f2)].some((t) => Math.abs(t[0]) > 5.5 || Math.abs(t[1]) > 3.6)) continue;
      return { p1, f1, p2, f2, X: c2(X) };
    }
  },
  scene: ({ p1, f1, p2, f2 }) => scene2(PV, G(0), poly([[-5.4, -3.6], [5.4, -3.6], [5.6, 3.6], [-5.2, 3.7]]),
    force(p1, f1, 'accent', 'f₁'), force(p2, f2, 'accent', 'f₂'), { k: 'point', at: p1, role: 'given' }, { k: 'point', at: p2, role: 'given' }),
  widget: () => ({ k: 'point', start: [-5, -3.2], snap: 0.1 }),
  truth: ({ X }) => X,
  judge: (p, { X, f1, f2 }) => { const e = lineDist(p, X, add2(f1, f2)); return { ok: e <= 0.25, err: e }; },
  // Both forces slide along their own lines to the crossing X; there they add, so the net force acts through X.
  reveal: ({ X, f1, f2 }) => [{ ...lineThru(X, add2(f1, f2), 14, 'truth', true) }, { ...A(X, add2(X, f1), 'truth', 'f₁', 2), dash: true },
    { ...A(X, add2(X, f2), 'truth', 'f₂', 2), dash: true }, seg(add2(X, f1), add2(X, add2(f1, f2)), 'truth', true, 1), seg(add2(X, f2), add2(X, add2(f1, f2)), 'truth', true, 1),
    A(X, add2(X, add2(f1, f2)), 'truth', 'f₁+f₂', 3), truthPoint(X, 'X')],
  hints: ({ p1, f1, p2, f2 }) => [
    [ring(p1, 0.4), ring(p2, 0.4)],
    [nudge(add2(p1, mul2(unit2(f1), -0.4)), add2(p1, mul2(unit2(f1), -1.6)), 'slides along line')],
    [lineThru(p1, f1), lineThru(p2, f2)],
    [A([3.4, -3.2], add2([3.4, -3.2], f1), 'hint'), A(add2([3.4, -3.2], f1), add2([3.4, -3.2], add2(f1, f2)), 'hint', 'f₁+f₂')],
  ],
  misconceptions: [{ test: (p, { p1, p2 }) => len2(sub2(p, mul2(add2(p1, p2), 0.5))) < 0.4, hint: () => [note([0, 3.6], 'not the midpoint')] }],
});

const axisPoint = defineProbe<{ ax: 'x' | 'y' | 'z'; a: number; tau: V3 }, V3>({
  id: 'rigid.poinsot/axis-point', concept: 'rigid.poinsot', pattern: 'place-point', prompt: 'Place the point f × τ / ‖f‖².', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const ax = r.pick(AXES3), a = r.pick([1, 2]), tau = v3([r.int(-2, 2), r.int(-2, 2), r.int(-2, 2)]);
      const p = scale(cross(scale(UNIT[ax]!, a), tau), 1 / (a * a));
      if (norm(p) >= 0.5 && norm(p) <= 2.3) return { ax, a, tau };
    }
  },
  scene: ({ ax, a, tau }) => {
    const f = sc3(UNIT[ax]!, a);
    return scene3([floor(5), F3(I4, 'fixed', 'O', 0.5), A3([0, 0, 0], f, 'accent', `f = ${vstr(f)}`), A3([0, 0, 0], tau, 'given', `τ = ${vstr(tau)}`)],
      { distance: 8, target: [0, 0, 0.4], yaw: -1.0, pitch: 0.42 });
  },
  widget: ({ ax, a }) => ({ k: 'point3', start: sc3(UNIT[ax]!, -1.4 * Math.sign(a)), snap: 0.25 }),
  truth: ({ ax, a, tau }) => a3(scale(cross(scale(UNIT[ax]!, a), tau), 1 / (a * a))),
  tolerance: 0.25,
  // While dragging: the moment left over when the wrench is moved to the learner's point. It lines up with f only on the axis.
  live: ({ ax, a, tau }, p) => {
    const rest = sub(tau, cross(p, sc3(UNIT[ax]!, a))), L = norm(rest);
    return L < 1e-6 ? [T3(add3(p, [0, 0, 0.35]), 'moment here = 0', 'given')] : [A3(p, add3(p, sc3(rest, Math.min(1.4, L) / L)), 'given', 'moment here', 2.5)];
  },
  reveal: ({ ax, a, tau }) => {
    const f = sc3(UNIT[ax]!, a), p = a3(scale(cross(f, tau), 1 / (a * a))), rest = sub3(tau, cross(p, f));
    return [P3(p, 'truth', 'on axis', 0.1), AX3(p, UNIT[ax]!, 'truth', 5),
      // The label goes behind the point (the live arrow keeps its own label at its tip).
      ...(norm(rest) > 1e-6 ? [A3(p, add3(p, rest), 'truth', undefined, 3), T3(sub3(p, sc3(normalize(rest), 0.6)), 'τ − q × f ∥ f', 'truth')] : [T3(add3(p, [0, 0, 0.4]), 'τ − q × f = 0', 'truth')])];
  },
  hints: ({ ax, a, tau }) => {
    const c = cross(scale(UNIT[ax]!, a), tau);
    return [
      [ring3([0, 0, 0], 0.35)],
      [nudge3([0, 0, 0], sc3(normalize(c), 1.2), 'f × τ way')],
      [note3([0, 0, -0.7], '⟂ to f and τ')],
      [note3(add3(sc3(normalize(c), 2.1), [0, 0, 0.45]), `f × τ = ${vstr(c)}`), note3(add3(sc3(normalize(c), 2.1), [0, 0, -0.05]), `‖f‖² = ${a * a}`)],
    ];
  },
  misconceptions: [{ test: (p, { ax, a, tau }) => norm(add(p, scale(cross(scale(UNIT[ax]!, a), tau), 1 / (a * a)))) < 0.3, hint: () => [note3([0, 0, 2.2], 'f × τ, not τ × f')] }],
});

type PmKind = 'couple' | 'concur' | 'cancel' | 'parallel';
type PmForce = { at: V2; f: V2 };
/** Each card's two forces, drawn at random within its kind (direction, offset, size, sense). */
function pmForces(r: Rng, k: PmKind): PmForce[] {
  for (;;) {
    const u = rot2v([1, 0], r.pick([0, 180, 90, -90, 30, 150, -30, -150]) * DEG), nn = rot2v(u, PI / 2);
    const m = r.pick([1.2, 1.5, 1.8]), d = r.pick([0.8, 1.2, 1.6]), c: V2 = [r.pick([-0.6, 0, 0.6]), r.pick([-0.3, 0, 0.3])];
    let fs: PmForce[];
    if (k === 'couple') fs = [{ at: add2(c, add2(mul2(nn, d / 2), mul2(u, -m / 2))), f: mul2(u, m) }, { at: add2(c, add2(mul2(nn, -d / 2), mul2(u, m / 2))), f: mul2(u, -m) }];
    else if (k === 'parallel') fs = [{ at: add2(c, add2(mul2(nn, d / 2), mul2(u, -m / 2))), f: mul2(u, m) }, { at: add2(c, add2(mul2(nn, -d / 2), mul2(u, -m / 2))), f: mul2(u, m) }];
    else if (k === 'cancel') {
      const push = r() < 0.6, mm = Math.min(m, 1.5);
      fs = push ? [{ at: add2(c, mul2(u, -(mm + 0.3))), f: mul2(u, mm) }, { at: add2(c, mul2(u, mm + 0.3)), f: mul2(u, -mm) }]
        : [{ at: add2(c, mul2(u, -0.3)), f: mul2(u, -mm) }, { at: add2(c, mul2(u, 0.3)), f: mul2(u, mm) }];
    } else {
      const v = rot2v(u, r.pick([90, -90, 120, -120]) * DEG);
      fs = [{ at: add2(c, mul2(u, -(m + 0.2))), f: mul2(u, m) }, { at: add2(c, mul2(v, -(m + 0.2))), f: mul2(v, m) }];
    }
    if (fs.every((g) => [g.at, add2(g.at, g.f)].every((q) => Math.abs(q[0]) <= 3.9 && Math.abs(q[1]) <= 1.9))) return fs.map((g) => ({ at: c2(g.at), f: c2(g.f) }));
  }
}
const PM_KINDS: PmKind[] = ['couple', 'concur', 'cancel', 'parallel'];
const pureMoment = defineProbe<{ order: PmKind[]; cards: PmForce[][] }, number>({
  id: 'rigid.poinsot/pure-moment', concept: 'rigid.poinsot', pattern: 'pick-picture', prompt: 'Which leaves only a pure moment?', difficulty: 2,
  generate: (r) => { const order = r.shuffle<PmKind>([...PM_KINDS]); return { order, cards: order.map((k) => pmForces(r, k)) }; },
  scene: () => scene2([-5, -2.8, 5, 2.8], rect(-3, -1.6, 3, 1.6), ...spin([0, 0], 1, 'accent', 0.8), T([0, 2.3], 'f = 0, τ ≠ 0', 24)),
  widget: ({ cards }) => ({ k: 'choice', options: cards.map((fs) => card([-4.2, -2.1, 4.2, 2.1], rect(-3, -1.6, 3, 1.6), ...fs.flatMap((g) => [force(g.at, g.f, 'accent'), lineThru(g.at, g.f, 5, 'fixed', true)]))) }),
  truth: ({ order }) => order.indexOf('couple'),
  reveal: () => [truthText([0, -2.3], 'equal, opposite, offset', 18)],
  hints: () => [
    [box([0, 2.3], 4.4, 0.8)],
    [note([0, -1.0], 'forces add to 0', 15)],
    [note([0, -2.3], 'yet something turns', 15)],
    [A([-2.6, 0.7], [-1.2, 0.7], 'hint'), A([2.6, -0.7], [1.2, -0.7], 'hint')],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'cancel', hint: () => [note([0, -2.3], 'same line: zero')] },
    { test: (p, { order }) => order[p] === 'concur' || order[p] === 'parallel', hint: () => [note([0, -2.3], 'net force ≠ 0')] },
  ],
});
probes.push(netLine, axisPoint, pureMoment);

// ═════════════ rigid.wrench-screw-coords ═════════════
const wrenchPitch = defineProbe<{ ax: 'x' | 'y' | 'z'; a: number; tau: V3 }, number>({
  id: 'rigid.wrench-screw-coords/pitch', concept: 'rigid.wrench-screw-coords', pattern: 'set-value', prompt: 'Set the pitch of this wrench.', difficulty: 2,
  generate: (r) => {
    const ax = r.pick(AXES3), a = r.pick([1, 2]), t = [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)];
    t[AXES3.indexOf(ax)] = r.pick([-2, -1, 1, 2]);
    return { ax, a, tau: v3(t) };
  },
  scene: ({ ax, a, tau }) => {
    const f = sc3(UNIT[ax]!, a);
    return scene3([floor(5), F3(I4, 'fixed', 'O', 0.5), A3([0, 0, 0], f, 'accent', `f = ${vstr(f)}`), A3([0, 0, 0], tau, 'given', `τ = ${vstr(tau)}`), T3([-1.6, 1.6, 2.2], 'h = ?')],
      { distance: 8, target: [0, 0, 0.4], yaw: -1.0, pitch: 0.42 });
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ ax, a, tau }) => dot(UNIT[ax]!, tau) / a,
  reveal: ({ ax, a, tau }) => [T3([-1.6, 1.6, 1.7], `h = ${n(dot(UNIT[ax]!, tau) / a)}`, 'truth'), A3([0, 0, 0], sc3(UNIT[ax]!, dot(UNIT[ax]!, tau)), 'truth', 'τ along f')],
  hints: ({ ax, a, tau }) => {
    const along = sc3(UNIT[ax]!, dot(UNIT[ax]!, tau));
    return [
      [ring3(tau, 0.3)],
      [A3([0, 0, 0], along, 'hint', 'part along f'), S3(tau, along)],
      [note3([0, 0, -0.7], 'h = f·τ / ‖f‖²')],
      [note3([1.4, -1.4, -0.3], `f·τ = ${n(a * dot(UNIT[ax]!, tau))}`)],
    ];
  },
  misconceptions: [
    { test: (p, { ax, a, tau }) => a !== 1 && Math.abs(p - a * dot(UNIT[ax]!, tau)) < 0.01, hint: ({ a }) => [note3([0, 0, 2.2], `divide by ‖f‖² = ${a * a}`)] },
    { test: (p, { ax, a, tau }) => a !== 1 && Math.abs(p - dot(UNIT[ax]!, tau)) < 0.01, hint: ({ a }) => [note3([0, 0, 2.2], `‖f‖² = ${a * a}, not ${a}`)] },
  ],
});

const axisPierce = defineProbe<{ fz: number; tau: V2; tz: number }, V2>({
  id: 'rigid.wrench-screw-coords/axis-pierce', concept: 'rigid.wrench-screw-coords', pattern: 'place-point', prompt: 'Where does the wrench’s axis cross the floor?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const fz = r.pick([1, -1, 2, -2]), tau: V2 = [r.int(-3, 3), r.int(-3, 3)];
      const p: V2 = [-tau[1] / fz, tau[0] / fz];
      if (len2(p) >= 1 && Math.abs(p[0]) <= 3 && Math.abs(p[1]) <= 3) return { fz, tau, tz: r.pick([0, 0, 1, -1]) };
    }
  },
  scene: ({ fz, tau, tz }) => scene2([-4.2, -4, 4.2, 4], G(1),
    { k: 'circle', c: [0, 0], r: 0.28, role: 'accent' }, fz > 0 ? { k: 'point', at: [0, 0], role: 'accent', size: 4 } : seg([-0.2, -0.2], [0.2, 0.2], 'accent', false, 2.5),
    ...(fz < 0 ? [seg([-0.2, 0.2], [0.2, -0.2], 'accent', false, 2.5)] : []),
    T([0.9, -0.45], `f = ${fz > 0 ? '' : '−'}${Math.abs(fz)} ẑ`, 15, 'accent'), A([0, 0], tau, 'given', 'τ_xy', 3),
    T([-2.6, 3.6], `τ_z = ${n(tz)}`, 16), T([2.6, 3.6], fz > 0 ? '⊙ out of page' : '⊗ into page', 15)),
  widget: () => ({ k: 'point', start: [-3.5, -3.4], snap: 0.5 }),
  truth: ({ fz, tau }) => c2([-tau[1] / fz, tau[0] / fz]),
  // The axis pierces the floor at q = f × τ / ‖f‖²: τ_xy turned 90° (way set by f), shrunk by |f|.
  reveal: ({ fz, tau }) => {
    const q = c2([-tau[1] / fz, tau[0] / fz]);
    return [truthArrow([0, 0], q), T(add2(mul2(q, 0.5), mul2(unit2(rot2v(q, PI / 2)), 0.45)), `‖τ‖ / ${Math.abs(fz)}`, 14, 'truth'),
      { k: 'circle', c: q, r: 0.3, role: 'truth', width: 2.5 },
      fz > 0 ? truthPoint(q) : seg(add2(q, [-0.2, -0.2]), add2(q, [0.2, 0.2]), 'truth', false, 2.5), ...(fz < 0 ? [seg(add2(q, [-0.2, 0.2]), add2(q, [0.2, -0.2]), 'truth', false, 2.5)] : []),
      T(add2(q, mul2(unit2(q), 0.7)), fz > 0 ? 'axis ⊙' : 'axis ⊗', 15, 'truth')];
  },
  hints: ({ fz, tau }) => {
    const turned = rot2v(unit2(tau), fz > 0 ? PI / 2 : -PI / 2);
    return [
      [ring(tau, 0.4), ring([0, 0], 0.45)],
      [nudge(mul2(turned, 0.4), mul2(turned, 1.6), fz > 0 ? 'turn τ ↺ 90°' : 'turn τ ↻ 90°')],
      [lineThru([0, 0], turned, 0, 'hint'), seg([0, 0], mul2(turned, 4), 'hint', true, 2)],
      [note([0, -3.6], `length ‖τ‖ / ${Math.abs(fz)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { fz, tau }) => len2(sub2(p, [tau[1] / fz, -tau[0] / fz])) < 0.3, hint: () => [note([0, -3.6], 'f × τ: right hand')] },
    { test: (p, { tau }) => len2(sub2(p, tau)) < 0.3, hint: () => [note([0, -3.6], 'axis ⟂ to τ')] },
  ],
});

type FzKind = 'along' | 'perp' | 'zero' | 'square';
const fZero = defineProbe<{ tau: V2; order: FzKind[] }, number>({
  id: 'rigid.wrench-screw-coords/f-zero', concept: 'rigid.wrench-screw-coords', pattern: 'pick-picture', prompt: 'f = 0. Pick the axis and magnitude.', difficulty: 2,
  generate: (r) => ({ tau: r.pick<V2>([[2, 0], [0, 2], [-3, 0], [0, -3], [2, 2], [-2, 2]]), order: r.shuffle<FzKind>(['along', 'perp', 'zero', 'square']) }),
  scene: ({ tau }) => scene2([-4, -3.6, 4, 3.6], G(0), A([0, 0], tau, 'accent', 'τ', 3.5), T([-2.6, 3.0], 'f = 0', 24)),
  widget: ({ tau, order }) => ({
    k: 'choice', options: order.map((k) => {
      const d = k === 'perp' ? rot2v(tau, PI / 2) : tau, M = k === 'zero' ? 0 : k === 'square' ? dot2(tau, tau) : len2(tau);
      return card([-4, -2, 4, 2], { ...lineThru([0, 0], d, 5, 'accent', true) }, { k: 'point', at: [0, 0], role: 'given', size: 4 }, T([-2.4, 1.5], `M = ${n(M, 2)}`, 22), T([2.4, -1.5], 'h = ∞', 18));
    }),
  }),
  truth: ({ order }) => order.indexOf('along'),
  reveal: ({ tau }) => [lineThru([0, 0], tau, 6, 'truth', true), truthText([2.2, 3.0], `M = ‖τ‖ = ${n(len2(tau))}`, 18)],
  hints: ({ tau }) => [
    [box([-2.6, 3.0], 2.4, 0.8)],
    [note([-2.2, -3.2], 'pure moment: h = ∞')],
    [nudge(mul2(unit2(tau), 0.5), mul2(unit2(tau), 2.2), 'axis way')],
    [note([2.4, -2.5], 'M = size of τ', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'perp', hint: () => [note([2.2, -3.2], 'axis ∥ τ when f = 0')] },
    { test: (p, { order }) => order[p] === 'zero' || order[p] === 'square', hint: () => [note([2.2, -3.2], 'M = ‖τ‖')] },
  ],
});
// The magnitude of a wrench: ‖f‖ whenever f ≠ 0 (τ only matters when f = 0).
/** Text stack of the magnitude probe: in front of and left of O, where no arrow tip in the pools lands. */
const MG = (z: number): V3 => [-1.8, -1.8, z];
const F_POOL: V3[] = [[2, 1, 2], [1, 2, 2], [2, 2, 1], [-2, 1, 2], [2, -2, 1], [0, 0, 2], [2, 0, 0], [0, -2, 0], [0, 0, 1], [-1, 0, 0], [0, 1, 0]];
const T_POOL: V3[] = [[0, 0, 1], [1, 0, 0], [0, -1, 0], [0, 0, 2], [-2, 0, 0], [0, 2, 0], [1, 2, 2], [2, -1, 2], [-2, 2, 1]];
const wrenchMag = defineProbe<{ f: V3; tau: V3 }, number>({
  id: 'rigid.wrench-screw-coords/magnitude', concept: 'rigid.wrench-screw-coords', pattern: 'set-value', prompt: 'Set the magnitude M of this wrench.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const f0 = r.pick(F_POOL), tau = r.pick(T_POOL), f: V3 = r() < 0.25 ? [0, 0, 0] : f0, nf = norm(f), nt = norm(tau);
      if (nf === nt || (nf > 0 && norm(cross(f, tau)) / (nf * nf) > 2.2)) continue;
      return { f, tau };
    }
  },
  scene: ({ f, tau }) => scene3([floor(5), F3(I4, 'fixed', 'O', 0.5),
    ...(norm(f) > 0 ? [A3([0, 0, 0], f, 'accent', `f = ${vstr(f)}`)] : [T3(MG(2.9), 'f = (0, 0, 0)', 'accent')]),
    A3([0, 0, 0], tau, 'given', `τ = ${vstr(tau)}`), T3(MG(2.4), 'M = ?')],
  { distance: 8.5, target: [0, 0, 0.6], yaw: -1.0, pitch: 0.42 }),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ f, tau }) => (norm(f) > 0 ? norm(f) : norm(tau)),
  reveal: ({ f, tau }) => {
    const nf = norm(f), d = nf > 0 ? sc3(f, 1 / nf) : sc3(tau, 1 / norm(tau)), q = nf > 0 ? sc3(cross(f, tau), 1 / (nf * nf)) : a3([0, 0, 0]), M = nf > 0 ? nf : norm(tau);
    return [AX3(q, d, 'truth', 6), A3(q, add3(q, sc3(d, M)), 'truth', undefined, 4), T3(MG(1.9), nf > 0 ? `M = ‖f‖ = ${n(M)}` : `f = 0: M = ‖τ‖ = ${n(M)}`, 'truth')];
  },
  hints: ({ f, tau }) => {
    const nf = norm(f), big = nf > 0 ? f : tau;
    return [
      [ring3(nf > 0 ? f : [0, 0, 0], 0.3), ring3(tau, 0.3)],
      [note3(MG(1.9), 'is f zero?')],
      [AX3(nf > 0 ? sc3(cross(f, tau), 1 / (nf * nf)) : [0, 0, 0], big, 'hint', 6), note3(add3(sc3(big, 0.5), [0, 0, 0.35]), nf > 0 ? 'axis along f' : 'axis along τ')],
      [note3(MG(1.4), nf > 0 ? `‖f‖² = ${n(dot(f, f))}` : `‖τ‖² = ${n(dot(tau, tau))}`)],
    ];
  },
  misconceptions: [
    { test: (p, { f, tau }) => norm(f) > 0 && Math.abs(p - norm(tau)) < 0.01, hint: () => [note3(MG(0.9), 'f ≠ 0: M = ‖f‖')] },
    { test: (p, { f }) => norm(f) > 1 && Math.abs(p - dot(f, f)) < 0.01, hint: () => [note3(MG(0.9), 'length, not squared')] },
    { test: (p, { f, tau }) => norm(f) > 0 && Math.abs(p - norm(f)) > 0.01 && Math.abs(p - Math.hypot(norm(f), norm(tau))) < 0.26, hint: () => [note3(MG(0.9), 'τ does not count')] },
    { test: (p, { f }) => norm(f) === 0 && p === 0, hint: () => [note3(MG(0.9), 'f = 0: M = ‖τ‖')] },
  ],
});
probes.push(wrenchPitch, axisPierce, fZero, wrenchMag);

// ═════════════ rigid.twist-wrench-duality ═════════════
type DKind = 'hinge' | 'slide' | 'push' | 'couple' | 'bolt' | 'drill';
const DUAL: Record<DKind, { h: '0' | '∞' | 'h'; what: string }> = {
  hinge: { h: '0', what: 'turns (motion)' }, slide: { h: '∞', what: 'slides (motion)' }, bolt: { h: 'h', what: 'screws in' },
  push: { h: '0', what: 'pushed (force)' }, couple: { h: '∞', what: 'twisted (couple)' }, drill: { h: 'h', what: 'push + twist' },
};
const dualCard = (k: DKind): Scene2 => {
  const body: V2[] = [[-1, -0.6], [1, -0.6], [1, 0.6], [-1, 0.6]];
  const ghost = (pose: { t: number; x: number; y: number }): El2 => ({ k: 'body', pose, shape: body, role: 'fixed', dash: true, opacity: 0.6 });
  const base: El2 = { k: 'body', pose: { t: 0, x: 0, y: 0 }, shape: body, role: 'fixed' };
  const lab = T([0, -1.55], DUAL[k].what, 18);
  switch (k) {
    case 'hinge': return card([-3, -2, 3, 1.6], { k: 'body', pose: { t: 0, x: 0, y: 0 }, shape: [[-1.8, -0.15], [0, -0.15], [0, 0.15], [-1.8, 0.15]], role: 'fixed' },
      { k: 'body', pose: { t: -0.7, x: 0, y: 0 }, shape: [[-1.8, -0.15], [0, -0.15], [0, 0.15], [-1.8, 0.15]], role: 'fixed', dash: true, opacity: 0.6 }, ...hinge([0, 0]), ...spin([0, 0], -1, 'accent', 0.7), lab);
    case 'slide': return card([-3, -2, 3, 1.6], base, ghost({ t: 0, x: 1.4, y: 0 }), A([-0.2, 0], [1.6, 0], 'accent', undefined, 3), seg([-2.6, -0.65], [2.6, -0.65], 'given', false, 3), lab);
    case 'bolt': return card([-3, -2, 3, 1.6], rect(-0.3, -0.9, 0.3, 1.0, 'fixed'), ...spin([0, 0.2], 1, 'accent', 0.65), A([0, 1.2], [0, 0.2], 'accent', undefined, 3), lab);
    case 'push': return card([-3, -2, 3, 1.6], base, A([-2.7, 0], [-1, 0], 'accent', undefined, 4), lab);
    case 'couple': return card([-3, -2, 3, 1.6], base, A([-1, 0.9], [1, 0.9], 'accent', undefined, 3), A([1, -0.9], [-1, -0.9], 'accent', undefined, 3), lab);
    case 'drill': return card([-3, -2, 3, 1.6], base, A([-2.7, 0], [-1, 0], 'accent', undefined, 4), ...spin([-1.9, 0], 1, 'accent', 0.45), lab);
  }
};
type Want = '0' | '∞' | 'h';
const WANT_LAB: Record<Want, string> = { '0': 'pitch h = 0', '∞': 'pitch h = ∞', h: 'pitch 0 < |h| < ∞' };
const dualPick = defineProbe<{ want: Want; order: DKind[] }, number[]>({
  id: 'rigid.twist-wrench-duality/match-pitch', concept: 'rigid.twist-wrench-duality', pattern: 'pick-picture', prompt: 'Pick every picture with this pitch.', difficulty: 2,
  generate: (r) => ({ want: r.pick<Want>(['0', '∞', 'h']), order: r.shuffle<DKind>(['hinge', 'slide', 'push', 'couple', 'bolt', 'drill']) }),
  scene: ({ want }) => scene2([-5, -2.4, 5, 2.4], T([0, 1.1], WANT_LAB[want], 32), T([-2.4, -0.6], 'motion → twist', 16), T([2.4, -0.6], 'force → wrench', 16)),
  widget: ({ order }) => ({ k: 'pick', options: order.map(dualCard) }),
  truth: ({ want, order }) => order.map((k, i) => (DUAL[k].h === want ? i : -1)).filter((i) => i >= 0),
  reveal: ({ want, order }) => [truthText([0, -1.8], order.map((k, i) => (DUAL[k].h === want ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), 26)],
  hints: ({ want }) => [
    [box([0, 1.1], 5.4, 1)],
    [note([-2.4, -1.3], want === '0' ? 'twist: pure turn' : want === '∞' ? 'twist: pure slide' : 'twist: turn + slide', 15)],
    [note([2.4, -1.3], want === '0' ? 'wrench: pure force' : want === '∞' ? 'wrench: pure couple' : 'wrench: force + couple', 15)],
    [note([0, -2.1], 'motion and force', 15)],
  ],
  misconceptions: [
    { test: (p) => p.length === 1, hint: () => [note([0, 2.0], 'motion and force', 15)] },
    { test: (p, { want, order }) => want !== 'h' && p.some((j) => DUAL[order[j]!].h === 'h'), hint: () => [note([0, 2.0], 'mixed = finite pitch', 15)] },
    { test: (p, { want, order }) => want === 'h' && p.some((j) => DUAL[order[j]!].h !== 'h'), hint: () => [note([0, 2.0], 'pure = 0 or ∞', 15)] },
  ],
});

type DwKind = 'force' | 'moment' | 'perp' | 'offset';
const dwCard = (k: DwKind): Scene2 => card([-3.2, -1.4, 3.2, 1.4], seg([-3, 0], [3, 0], 'fixed', true, 1.5),
  ...(k === 'force' ? [A([-1.2, 0], [1.2, 0], 'accent', 'f', 3.5)] : k === 'moment' ? dbl([-1.2, 0], [1.2, 0], 'accent', 'τ')
    : k === 'perp' ? [A([0, -1.1], [0, 1.1], 'accent', 'f', 3.5)] : [A([-1.2, 0.8], [1.2, 0.8], 'accent', 'f', 3.5)]));
const dualOf = defineProbe<{ mode: 'turn' | 'slide'; order: DwKind[] }, number>({
  id: 'rigid.twist-wrench-duality/dual-of-motion', concept: 'rigid.twist-wrench-duality', pattern: 'pick-picture', prompt: 'Pick the wrench with the same screw.', difficulty: 2,
  generate: (r) => ({ mode: r.pick<'turn' | 'slide'>(['turn', 'slide']), order: r.shuffle<DwKind>(['force', 'moment', 'perp', 'offset']) }),
  scene: ({ mode }) => scene2([-5, -2.4, 5, 2.4], seg([-4.6, 0], [4.6, 0], 'accent', true, 2), T([4.2, 0.4], 'axis', 14, 'accent'),
    ...(mode === 'turn'
      ? [{ k: 'param', f: (s: number): V2 => [0.35 * Math.sin(s), 0.9 * Math.cos(s)], from: 0.3, to: 2 * PI - 0.5, role: 'given', width: 2.5 } as El2, A([0.35 * Math.sin(-0.5), 0.9 * Math.cos(-0.5)], [0.35 * Math.sin(-0.2), 0.9 * Math.cos(-0.2)], 'given'), T([0, 1.6], 'pure turn (h = 0)', 18)]
      : [rect(-0.8, -0.45, 0.8, 0.45, 'fixed'), A([0.9, 0], [2.4, 0], 'given', undefined, 3), T([0, 1.6], 'pure slide (h = ∞)', 18)]),
    A([-4.2, -1.8], [-3.2, -1.8], 'given'), T([-2.0, -1.8], '= force', 14), ...dbl([0.9, -1.8], [1.9, -1.8]), T([3.1, -1.8], '= moment', 14)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(dwCard) }),
  truth: ({ mode, order }) => order.indexOf(mode === 'turn' ? 'force' : 'moment'),
  reveal: ({ mode }) => [truthText([0, -1.0], mode === 'turn' ? 'force on axis' : 'moment along axis', 18)],
  hints: ({ mode }) => [
    [box([0, 1.6], 4.4, 0.8)],
    [note([0, -1.0], 'same axis & pitch', 15)],
    [note([-3, 1.0], mode === 'turn' ? 'h = 0 wrench?' : 'h = ∞ wrench?', 15)],
    [note([3, 1.0], 'on the axis', 15)],
  ],
  misconceptions: [{ test: (p, { mode, order }) => order[p] === (mode === 'turn' ? 'moment' : 'force'), hint: () => [note([0, -1.0], 'turn ↔ force', 15)] }],
});

// The helix shows at most 1.8 of rise so it stays on screen; a sinking one starts high and ends just above the floor.
const mpS = (h: number) => Math.min(2 * PI, 1.8 / Math.abs(h));
const mpZ0 = (h: number) => (h > 0 ? 0.2 : 0.2 + Math.abs(h) * mpS(h));
const pushMoment = defineProbe<{ h: number; M: number }, number>({
  id: 'rigid.twist-wrench-duality/motion-to-push', concept: 'rigid.twist-wrench-duality', pattern: 'set-value', prompt: 'Same screw, as a push: moment along it?', difficulty: 3,
  generate: (r) => ({ h: r.pick([0.25, 0.5, 1, -0.5, -0.25]), M: r.pick([2, 4]) }),
  scene: ({ h, M }) => {
    // The helix rises h per radian (drawn to scale), for as many radians as fit on screen.
    const z0 = mpZ0(h), R0 = 1.1, S = mpS(h);
    const pts: V3[] = Array.from({ length: 49 }, (_, k) => { const s = (k / 48) * S; return [R0 * Math.cos(s), R0 * Math.sin(s), z0 + h * s] as V3; });
    const g0 = homog(rotZ(0), [R0, 0, z0]), g1 = homog(rotZ(1), [R0 * Math.cos(1), R0 * Math.sin(1), z0 + h]);
    return scene3([floor(4), AX3([0, 0, 0.8], [0, 0, 1], 'accent', 4.5), { k: 'path3', pts, role: 'fixed' }, F3(g0, 'fixed', undefined, 0.35), F3(g1, 'given', undefined, 0.35),
      T3([1.9, 0.6, z0 + h * 0.5], `turn 1 rad: ${h > 0 ? 'up' : 'down'} ${n(Math.abs(h))}`), T3([-1.4, -1.4, 2.4], `f = ${M} along axis`), A3([-0.0, 0, 1.6], [0, 0, 1.6 + 0.5], 'accent', 'f')],
    { distance: 6.5, target: [0, 0, 0.6], yaw: -0.9, pitch: 0.35 });
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ h, M }) => h * M,
  reveal: ({ h, M }) => [A3([0, 0, h > 0 ? 0.3 : 1.2], [0, 0, h > 0 ? 1.2 : 0.3], 'truth', `τ = ${n(h * M)} along f`)],
  hints: ({ h, M }) => [
    [ring3([1.1 * Math.cos(1), 1.1 * Math.sin(1), mpZ0(h) + h], 0.25)],
    [note3([0, 0, -0.5], "h = rise per rad")],
    [note3([-1.4, -1.4, 2.0], h > 0 ? 'climbs: τ along f' : 'sinks: τ against f')],
    [note3([-1.4, -1.4, 1.6], `M = ${M}: τ = h M`)],
  ],
  misconceptions: [{ test: (p, { h, M }) => Math.abs(p + h * M) < 0.01, hint: () => [note3([0, 0, 2.8], 'sign follows climb')] }],
});
probes.push(dualPick, dualOf, pushMoment);

// ═════════════ rigid.reciprocal-twist-wrench ═════════════
// A plate hinged at q (its pin seen end-on). A push f does no work exactly where the plate's velocity is ⟂ f: on the
// line through the hinge along f. Points right at the pin are excluded (they never move, so they say nothing).
const NW_PLATE: V2[] = [[-1.2, -1.8], [4.4, -1.8], [4.4, 1.8], [-1.2, 1.8]];
const NW_MIN = 1.2;
const nwLocal = (p: V2, q: V2, t: number) => rot2v(sub2(p, q), -t);
const onPlate = (p: V2, q: V2, t: number, m = 0) => { const l = nwLocal(p, q, t); return l[0] >= -1.2 + m && l[0] <= 4.4 - m && l[1] >= -1.8 + m && l[1] <= 1.8 - m; };
type NwI = { q: V2; t: number; f: V2; p0: V2; s: number; start: V2 };
const noWorkLine = defineProbe<NwI, V2>({
  id: 'rigid.reciprocal-twist-wrench/no-work-point', concept: 'rigid.reciprocal-twist-wrench', pattern: 'place-point', prompt: 'Where can this push act, doing no work?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-3, -1), r.pick([-0.5, 0, 0.5])], t = r.pick([0, 15, -15]) * DEG;
      const f: V2 = r.pick<V2>([[0, 1.5], [0, -1.5], [1.5, 0], [-1.5, 0], [1, 1.2], [-1, 1.2], [1.2, -1], [1.2, 0.6]]);
      const p0 = c2(add2(q, rot2v([r.pick([2.4, 3.4]), r.pick([-1, 0, 1])], t)));
      const tail = sub2(p0, f);
      if (lineDist(p0, q, f) < 1.2 || Math.abs(tail[0]) > 5.2 || Math.abs(tail[1]) > 3.3) continue;
      // A point of the zero-work line well inside the plate, about 2.4 from the pin.
      const u = unit2(f), ss = xsOf(-6, 6, 121).filter((k) => Math.abs(k) >= NW_MIN + 0.2 && onPlate(add2(q, mul2(u, k)), q, t, 0.15));
      if (!ss.length) continue;
      const s = ss.reduce((a, b) => (Math.abs(Math.abs(b) - 2.4) < Math.abs(Math.abs(a) - 2.4) ? b : a));
      const start: V2 = [4.6, r.pick([-3, 3])];
      if (onPlate(start, q, t) || lineDist(start, q, f) < 1) continue;
      return { q, t, f, p0, s: cl(s), start };
    }
  },
  scene: ({ q, t, f, p0 }) => scene2([-5.5, -3.6, 5.5, 3.6], G(0), { k: 'body', pose: { t, x: q[0], y: q[1] }, shape: NW_PLATE, role: 'fixed' },
    ...hinge(q, 'given', 'hinge'), ...spin(q, 1, 'given', 0.7),
    force(sub2(p0, f), f, 'accent', 'push'), { k: 'point', at: p0, role: 'given' }, T([3.4, 3.2], 'push keeps direction', 14)),
  widget: ({ start }) => ({ k: 'point', start, snap: 0.1 }),
  truth: ({ q, f, s }) => c2(add2(q, mul2(unit2(f), s))),
  judge: (p, { q, t, f }) => {
    const e = lineDist(p, q, f), near = Math.max(0, NW_MIN - len2(sub2(p, q))), off = onPlate(p, q, t) ? 0 : 1;
    return { ok: e <= 0.25 && near === 0 && off === 0, err: e + near + off };
  },
  reveal: ({ q, f, s }) => {
    const at = c2(add2(q, mul2(unit2(f), s)));
    return [lineThru(q, f, 9, 'truth', true), truthPoint(at), A(at, add2(at, mul2(unit2(zx(1, sub2(at, q))), 1.2)), 'truth', 'v ⟂ f', 2.5)];
  },
  hints: ({ q, t, f, p0 }) => {
    // The spin's velocity field on a circle round the pin: every arrow is ⟂ to its radius.
    const pts = Array.from({ length: 8 }, (_, k) => add2(q, rot2v([1.9, 0], t + (k * PI) / 4)));
    return [
      [ring(q, 0.5)],
      [A(p0, add2(p0, mul2(unit2(zx(1, sub2(p0, q))), 1.2)), 'hint', 'p moves'), note([0, -3.2], 'work = f · velocity')],
      [...pts.map((p) => A(sub2(p, mul2(unit2(zx(1, sub2(p, q))), 0.35)), add2(p, mul2(unit2(zx(1, sub2(p, q))), 0.35)), 'hint', undefined, 2)), note([0, 3.2], 'need velocity ⟂ f')],
      [A(q, add2(q, mul2(unit2(f), 1.6)), 'hint', 'along f'), note([0, -2.6], 'velocity ⟂ r', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { q }) => len2(sub2(p, q)) < NW_MIN, hint: () => [note([0, -3.2], 'pin never moves: go further')] },
    { test: (p, { q, f }) => Math.abs(dot2(sub2(p, q), unit2(f))) < 0.25 && lineDist(p, q, f) > 0.25, hint: () => [note([0, -3.2], 'r ∥ f, not ⟂')] },
    { test: (p, { q, t, f }) => lineDist(p, q, f) <= 0.25 && !onPlate(p, q, t), hint: () => [note([0, -3.2], 'push must touch plate')] },
  ],
});

const powerTW = defineProbe<{ kind: 'turn' | 'slide'; q: V2; w: number; v: V2; p: V2; f: V2; P: number }, number>({
  id: 'rigid.reciprocal-twist-wrench/power', concept: 'rigid.reciprocal-twist-wrench', pattern: 'set-value', prompt: 'Set the power. Zero means reciprocal.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const kind = r() < 0.65 ? 'turn' : 'slide', q: V2 = [r.int(-3, -1), r.int(-1, 1)], w = r.pick([1, 2, -1]), v: V2 = r.pick<V2>([[1, 0], [0, 1], [2, 0], [1, 1]]);
      const p: V2 = [r.int(-1, 3), r.int(-2, 2)], f: V2 = [r.int(-2, 2), r.int(-2, 2)];
      if (len2(f) < 1 || len2(sub2(p, q)) < 1.5 || Math.abs(add2(p, f)[0]) > 4.8 || Math.abs(add2(p, f)[1]) > 3.2) continue;
      const P = kind === 'turn' ? w * cr2(sub2(p, q), f) : dot2(v, f);
      if (Math.abs(P) <= 8 && (P !== 0 || r() < 0.4)) return { kind, q, w, v, p, f, P };
    }
  },
  scene: ({ kind, q, w, v, p, f }) => scene2([-5.5, -3.6, 5.5, 3.6], G(1),
    ...(kind === 'turn' ? [...hinge(q, 'given'), ...spin(q, w, 'given', 0.6, `ω = ${w}`)] : [A([-4.5, -3], add2([-4.5, -3], v), 'given', `v = (${v.join(', ')})`, 3), T([-3.4, -2.3], 'slide, ω = 0', 14)]),
    force(p, f, 'accent', 'f'), { k: 'point', at: p, role: 'given' }, T([3.2, 3.2], 'power = ?', 20)),
  widget: () => ({ k: 'value', min: -9, max: 9, step: 1, start: -9, display: 'slider' }),
  truth: ({ P }) => P,
  reveal: ({ P }) => [truthText([3.2, 2.5], P === 0 ? 'P = 0: reciprocal' : `P = ${n(P)}`, 18)],
  hints: ({ kind, q, w, v, p, f }) => {
    const vel = kind === 'turn' ? zx(w, sub2(p, q)) : v;
    return [
      [ring(p, 0.4)],
      [A(p, add2(p, len2(vel) <= 3 ? vel : mul2(unit2(vel), 1.5)), 'hint', len2(vel) <= 3 ? 'v_p' : 'p moves'), note([0, -3.2], 'power = f · v_p')],
      [note([0, 3.2], dot2(vel, f) > 0 ? 'with f: P > 0' : dot2(vel, f) < 0 ? 'against f: P < 0' : 'f ⟂ motion')],
      [note([0, -2.6], `v_p = (${n(vel[0])}, ${n(vel[1])})`)],
    ];
  },
  misconceptions: [{ test: (x, { P }) => x === -P && P !== 0, hint: () => [note([0, 3.2], 'check the sign')] }],
});

const slideXPick = defineProbe<{ dirs: number[]; ats: V2[] }, number[]>({
  id: 'rigid.reciprocal-twist-wrench/slide-forces', concept: 'rigid.reciprocal-twist-wrench', pattern: 'pick-picture', prompt: 'Pick every force reciprocal to this slide.', difficulty: 2,
  generate: (r) => {
    const yes = r.shuffle([90, 270]).slice(0, r.int(1, 2)), no = r.shuffle([0, 30, 45, 135, 180, 210, 315]).slice(0, 5 - yes.length);
    return { dirs: r.shuffle([...yes, ...no]), ats: Array.from({ length: 5 }, (): V2 => [r.pick([-1, 0, 1]), r.pick([-0.3, 0, 0.3])]) };
  },
  scene: () => scene2([-5, -2.6, 5, 2.6], seg([-4.5, -0.75], [4.5, -0.75], 'given', false, 3), rect(-1.2, -0.7, 1.2, 0.7), A([1.4, 0], [3.2, 0], 'accent', 'slide x', 3.5)),
  widget: ({ dirs, ats }) => ({ k: 'pick', options: dirs.map((d, i) => card([-3.2, -1.6, 3.2, 1.6], seg([-3, -0.75], [3, -0.75], 'given', false, 2), rect(-1.2, -0.7, 1.2, 0.7),
    force(sub2(ats[i]!, mul2(rot2v([1, 0], d * DEG), 0.6)), mul2(rot2v([1, 0], d * DEG), 1.3), 'accent'))) }),
  truth: ({ dirs }) => dirs.map((d, i) => (d === 90 || d === 270 ? i : -1)).filter((i) => i >= 0),
  reveal: () => [A([0, -0.4], [0, 1.6], 'truth', 'f ⟂ slide', 3)],
  hints: () => [
    [ring([2.3, 0], 0.6)],
    [note([0, 1.8], 'power = v · f')],
    [note([0, -1.6], 'place irrelevant here', 14)],
    [A([-3, -0.3], [-3, 1.3], 'hint'), A([-3, -0.3], [-1.6, -0.3], 'hint', '✗')],
  ],
  misconceptions: [{ test: (p, { dirs }) => p.some((j) => dirs[j] === 0 || dirs[j] === 180), hint: () => [note([0, -2.2], 'along slide: work')] }],
});
probes.push(noWorkLine, powerTW, slideXPick);

// ═════════════ rigid.reciprocal-screws ═════════════
// A hinge (⊙ at q) or a slider (block sliding along v). A zero-pitch line through P is reciprocal to a hinge when it
// meets the hinge, and to a slide when it is ⟂ to the slide.
type AimMode = 'hinge' | 'slide';
const aimDir = ({ mode, q, p, v }: { mode: AimMode; q: V2; p: V2; v: V2 }) => (mode === 'hinge' ? Math.atan2(q[1] - p[1], q[0] - p[0]) : Math.atan2(v[1], v[0]) + PI / 2);
const lineErr = (a: number, t: number) => Math.min(angleDiff(a, t), angleDiff(a, t + PI));
const aimLine = defineProbe<{ mode: AimMode; q: V2; p: V2; v: V2 }, number>({
  id: 'rigid.reciprocal-screws/aim-line', concept: 'rigid.reciprocal-screws', pattern: 'set-angle', prompt: 'Turn the force line until it is reciprocal.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const mode = r() < 0.35 ? 'slide' : 'hinge', q: V2 = [r.int(-3, 3), r.int(-2, 2)], p: V2 = [r.int(-3, 3), r.int(-2, 2)];
      const v = rot2v([1, 0], r.pick([0, 90, 30, 150, 60, 120, 45, 135]) * DEG), i = { mode, q, p, v } as const;
      if (mode === 'hinge' && len2(sub2(q, p)) < 2.5) continue;
      if (mode === 'slide' && (len2(sub2(q, p)) < 2.5 || Math.abs(q[1]) > 1.5)) continue;
      if (lineErr(0.6, aimDir(i)) > 25 * DEG) return { mode, q, p, v: c2(v) };
    }
  },
  scene: ({ mode, q, p, v }) => scene2([-5, -3.6, 5, 3.6], G(0),
    ...(mode === 'hinge' ? [...hinge(q, 'accent', 'hinge'), ...spin(q, 1, 'accent', 0.55)]
      : [{ k: 'body', pose: { t: Math.atan2(v[1], v[0]), x: q[0], y: q[1] }, shape: [[-0.6, -0.4], [0.6, -0.4], [0.6, 0.4], [-0.6, 0.4]], role: 'fixed' } as El2,
        lineThru(q, v, 1.9, 'fixed', false), A(add2(q, mul2(v, 0.7)), add2(q, mul2(v, 1.9)), 'accent', 'slide', 3)]),
    { k: 'point', at: p, role: 'given', label: 'P' }, T([0, 3.2], 'zero-pitch line through P', 15)),
  widget: ({ p }) => ({ k: 'angle', center: p, start: 0.6, radius: 2.2 }),
  truth: (i) => aimDir(i),
  judge: (a, i) => { const e = lineErr(a, aimDir(i)); return { ok: e <= 8 * DEG, err: e }; },
  // The whole family of zero-work lines, then the one through P.
  reveal: (i) => {
    const { mode, q, p, v } = i, fam: El2[] = mode === 'hinge'
      ? [30, 90, 150].map((d) => ({ ...lineThru(q, rot2v([1, 0], aimDir(i) + d * DEG), 9, 'truth', true), width: 1, opacity: 0.45 } as El2))
      : [-2, -1, 1, 2].map((k) => ({ ...lineThru(add2(p, mul2(v, k * 1.6)), rot2v(v, PI / 2), 9, 'truth', true), width: 1, opacity: 0.45 } as El2));
    return [...fam, lineThru(p, rot2v([1, 0], aimDir(i)), 9, 'truth', false), truthText([0, -3.2], mode === 'hinge' ? 'lines through hinge' : 'every line ⟂ slide', 15)];
  },
  hints: (i) => {
    const { mode, q, p, v } = i, t = aimDir(i);
    return [
      [ring(q, mode === 'hinge' ? 0.5 : 0.9)],
      [note([0, -3.2], mode === 'hinge' ? 'lines must meet' : 'work = f · v')],
      [{ k: 'arc', c: p, r: 1.6, a0: t - 0.45, a1: t + 0.45, wedge: true, role: 'hint' }],
      [note(add2(p, [0, -0.6]), mode === 'hinge' ? 'aim at hinge' : 'f ⟂ slide', 14)],
    ];
  },
  misconceptions: [
    { test: (a, i) => i.mode === 'hinge' && lineErr(a, aimDir(i) + PI / 2) < 12 * DEG, hint: () => [note([0, -3.2], 'meet, not ⟂')] },
    { test: (a, i) => i.mode === 'slide' && lineErr(a, aimDir(i) + PI / 2) < 12 * DEG, hint: () => [note([0, -3.2], 'along slide: does work')] },
  ],
});

type RsKind = 'hingeThru' | 'hingeMiss' | 'slidePerp' | 'slideAlong' | 'slideCouple' | 'hingeCouple';
const RS_YES: Record<RsKind, boolean> = { hingeThru: true, hingeMiss: false, slidePerp: true, slideAlong: false, slideCouple: true, hingeCouple: false };
type RsCard = { k: RsKind; at: V2; f: V2 };
const RS_H: V2 = [-0.8, 0];
const inCard = (...ps: V2[]) => ps.every((p) => Math.abs(p[0]) <= 3 && Math.abs(p[1]) <= 1.45);
/** One card's wrench, drawn at random within its kind: a force (at, f), or a couple centred at `at` with sign f[0]. */
function rsGeom(r: Rng, k: RsKind): RsCard {
  for (;;) {
    const u = rot2v([1, 0], r.pick([0, 15, 30, 40, -15, -30, -40, 90, 180, 165, 150, -150, 60, -60]) * DEG), m = r.pick([1.3, 1.6]);
    let at: V2, f: V2;
    if (k === 'hingeThru') {
      const gap = r.pick([0.4, 0.6]), inward = r() < 0.6;
      at = add2(RS_H, mul2(u, inward ? gap + m : gap)); f = mul2(u, inward ? -m : m);
    } else if (k === 'hingeMiss') {
      const c = add2(RS_H, mul2(rot2v(u, PI / 2), r.pick([0.9, 1.2, -0.9, -1.2]))), sh = r.pick([-0.5, 0, 0.5]);
      at = add2(c, mul2(u, sh - m / 2)); f = mul2(u, m);
    } else if (k === 'slidePerp') {
      const up = r.sign();
      at = [r.pick([1.6, 2.1, 2.6]), up > 0 ? -0.8 : 0.8]; f = [0, up * m];
    } else if (k === 'slideAlong') {
      const v = rot2v([1, 0], r.pick([0, 180, 30, 150, -30, -150, 45]) * DEG);
      at = [r.pick([1.7, 2.1]), r.pick([-0.9, 0.9])]; f = mul2(v, m);
      at = sub2(at, mul2(f, 0.5));
    } else {
      at = k === 'slideCouple' ? [r.pick([2.2, 2.4]), r.pick([-0.7, 0.4])] : [r.pick([1.2, 1.8, -2.3]), r.pick([-0.6, 0.6])]; f = [r.sign(), 0];
      if (len2(sub2(at, RS_H)) < 1.3) continue;
    }
    const tip = add2(at, f);
    if (k !== 'slideCouple' && k !== 'hingeCouple') {
      if (!inCard(at, tip)) continue;
      // Forces must stay clear of the slider block, and only a 'through' force may come close to the hinge.
      if ((k === 'slidePerp' || k === 'slideAlong') && [at, tip, mul2(add2(at, tip), 0.5)].some((p) => p[0] < -0.3 && Math.abs(p[1]) < 0.6)) continue;
      if ((k === 'slideAlong') && Math.abs(f[0]) < 0.3) continue;
    }
    return { k, at: c2(at), f: c2(f) };
  }
}
const rsCard = ({ k, at, f }: RsCard): Scene2 => {
  const V = [-3.2, -1.7, 3.2, 1.7] as const;
  const hingeTw = [...hinge(RS_H, 'given'), ...spin(RS_H, 1, 'given', 0.5)];
  const slideTw = [rect(-2.2, -0.4, -0.6, 0.4, 'fixed'), A([-0.4, 0], [0.8, 0], 'given', 'slide', 3)];
  switch (k) {
    case 'hingeThru': case 'hingeMiss': return card(V, ...hingeTw, lineThru(at, f, 7, 'fixed'), force(at, f, 'accent'));
    case 'slidePerp': case 'slideAlong': return card(V, ...slideTw, force(at, f, 'accent'));
    case 'slideCouple': return card(V, ...slideTw, ...spin(at, f[0], 'accent', 0.6, 'couple'));
    case 'hingeCouple': return card(V, ...hingeTw, ...spin(at, f[0], 'accent', 0.6, 'couple'));
  }
};
const recipPairs = defineProbe<{ kinds: RsKind[]; cards: RsCard[] }, number[]>({
  id: 'rigid.reciprocal-screws/pick-pairs', concept: 'rigid.reciprocal-screws', pattern: 'pick-picture', prompt: 'Pick every reciprocal motion–wrench pair.', difficulty: 3,
  generate: (r) => {
    let kinds: RsKind[];
    do kinds = r.shuffle<RsKind>(['hingeThru', 'hingeMiss', 'slidePerp', 'slideAlong', 'slideCouple', 'hingeCouple']).slice(0, 5);
    while (kinds.every((k) => RS_YES[k]) || kinds.every((k) => !RS_YES[k]));
    return { kinds, cards: kinds.map((k) => rsGeom(r, k)) };
  },
  scene: () => scene2([-5, -2.4, 5, 2.4], T([0, 1.4], 'black = motion', 18), T([0, 0.6], 'purple = wrench', 18, 'accent'), T([0, -0.6], 'reciprocal: zero work', 18), T([0, -1.5], 'hinge axis ⊥ page', 15)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map(rsCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (RS_YES[k] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([0, -2.1], kinds.map((k, i) => (RS_YES[k] ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), 24)],
  hints: () => [
    [box([0, -0.6], 6.4, 0.8)],
    [note([-3.4, 1.0], 'hinge: line meets', 13)],
    [note([3.4, 1.0], 'slide: f ⟂ slide', 13)],
    [note([0, 2.1], 'couple: spins only', 14)],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'hingeCouple'), hint: () => [note([0, -2.1], 'couple turns a hinge')] },
    { test: (p, { kinds }) => kinds.includes('slideCouple') && !p.includes(kinds.indexOf('slideCouple')), hint: () => [note([0, -2.1], 'couple can’t push')] },
  ],
});

const pitchRecip = defineProbe<{ h1: number; tilt: boolean; d: number }, number>({
  id: 'rigid.reciprocal-screws/pitch-to-reciprocal', concept: 'rigid.reciprocal-screws', pattern: 'set-value', prompt: 'Set S₂’s pitch so the pair is reciprocal.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const tilt = r() < 0.5, h1 = r.pick([0.5, -0.5, 1, 0]), d = r.pick([1, -1]);
      const t = tilt ? -h1 - d : -h1;
      if (t !== 0 && Math.abs(t) <= 2) return { h1, tilt, d };
    }
  },
  scene: ({ h1, tilt, d }) => {
    const w2: V3 = tilt ? [0, Math.SQRT1_2, Math.SQRT1_2] : [0, 0, 1], q2: V3 = [d, 0, 0];
    return scene3([floor(5), F3(I4, 'fixed', undefined, 0.4), AX3([0, 0, 0.8], [0, 0, 1], 'given', 4.5), A3([0, 0, 1.6], [0, 0, 2.3], 'given', 'S₁'),
      AX3(add3(q2, sc3(w2, 0.8)), w2, 'accent', 4.5), A3(add3(q2, sc3(w2, 1.6)), add3(q2, sc3(w2, 2.3)), 'accent', 'S₂'),
      S3([0, 0, 0], q2, 'fixed', true), T3([d / 2, 0, -0.35], `q₂ = (${d}, 0, 0)`), T3([-0.6 * d, 0, 2.6], `h₁ = ${n(h1)}`), T3([1.6 * d, 0, 2.2], 'h₂ = ?', 'accent'),
      T3([1.6 * d, 0, 1.7], tilt ? 'ω₂ = (0, .71, .71)' : 'ω₂ = (0, 0, 1)', 'accent'), T3([0.6, 0, 0.15], 'x'), T3([0, 0.6, 0.15], 'y')],
    { distance: 6.8, target: [d / 2, 0, 1], yaw: -0.85, pitch: 0.32 });
  },
  widget: () => ({ k: 'value', min: -2.5, max: 2.5, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ h1, tilt, d }) => {
    const w2 = tilt ? [0, Math.SQRT1_2, Math.SQRT1_2] : [0, 0, 1];
    const xi = twistOf([0, 0, 1], [0, 0, 0], h1), P = (h2: number) => dot(xi, wrenchOf(w2, [d, 0, 0], h2));
    return cl(-P(0) / (P(1) - P(0)));
  },
  // Work picture: S₁'s unit motion moves q₂ by a climb h₁ (along z) and a swing d (along y). The push along S₂ works
  // against both parts it is not ⟂ to; its own moment h₂ f works against S₁'s spin. All three must cancel.
  reveal: ({ h1, tilt, d }) => {
    const t = tilt ? -h1 - d : -h1, q2: V3 = [d, 0, 0];
    return [T3([d + 0.4, 0, 2.4], `h₂ = ${n(t)}`, 'truth'), A3(q2, [d, d, 0], 'truth', 'swing', 2.5), ...(h1 !== 0 ? [A3(q2, [d, 0, h1], 'truth', 'climb', 2.5)] : []),
      T3([d / 2, 0, -0.9], tilt ? `${n(h1)} ${d > 0 ? '+' : '−'} 1 + h₂ = 0` : `${n(h1)} + h₂ = 0`, 'truth')];
  },
  hints: ({ h1, tilt, d }) => {
    const q2: V3 = [d, 0, 0], w2: V3 = tilt ? [0, Math.SQRT1_2, Math.SQRT1_2] : [0, 0, 1];
    return [
      [ring3([0, 0, 1.2], 0.3), ring3(add3(q2, sc3(w2, 1.2)), 0.3), note3([d / 2, 0, 2.3], 'need zero power')],
      [nudge3(q2, [d, d, 0], 'swing'), ...(h1 !== 0 ? [nudge3(q2, [d, 0, h1], 'climb h₁')] : [note3([d, 0, -0.4], 'no climb')])],
      [note3([d / 2, 0, -0.9], tilt ? 'f feels both' : 'swing ⟂ f'), note3([1.6 * d, 0, 2.6], 'moment = h₂ f')],
      [note3([d / 2, 0, -1.4], tilt ? `h₁ ${d > 0 ? '+' : '−'} 1 + h₂` : 'h₁ + h₂'), note3([d / 2, 0, -1.8], 'must be 0')],
    ];
  },
  misconceptions: [
    { test: (p, { h1, tilt }) => tilt && Math.abs(p + h1) < 0.01, hint: (i) => [note3([i.d / 2, 0, 2.0], 'f feels the swing too')] },
    { test: (p, { h1, tilt, d }) => tilt && Math.abs(p + h1 - d) < 0.01, hint: (i) => [note3([i.d / 2, 0, 2.0], 'which way is the swing?')] },
    { test: (p, { h1, tilt, d }) => Math.abs(p - h1) < 0.01 && Math.abs(p - (tilt ? -h1 - d : -h1)) > 0.01, hint: (i) => [note3([i.d / 2, 0, 2.0], 'pitches must cancel')] },
  ],
});
probes.push(aimLine, recipPairs, pitchRecip);

// ═════════════ rigid.reciprocal-product ═════════════
// S₁ runs along x through (0, 0, RZ); S₂ runs along (cos a, sin a, 0) through (0, 0, RZ + dz), dz < 0 = below S₁.
// The common normal n points from S₁ to S₂ (±z), so the book's signed angle is α = atan2((ω₁ × ω₂)·n, ω₁·ω₂) = a·sign(dz).
const RZ = 1.6;
const rpGeom = (a: number, dz: number, h1: number, h2: number) => {
  const w2 = [Math.cos(a * DEG), Math.sin(a * DEG), 0];
  return cl(recip(twistOf([1, 0, 0], [0, 0, 0], h1), twistOf(w2, [0, 0, dz], h2)));
};
const rpAlpha = (a: number, dz: number) => {
  const w1 = [1, 0, 0], w2 = [Math.cos(a * DEG), Math.sin(a * DEG), 0], nn = [0, 0, Math.sign(dz)];
  return cl(Math.atan2(dot(cross(w1, w2), nn), dot(w1, w2)) / DEG);
};
/** The two axes, their shadows on the floor, and the common normal n from S₁ up or down to S₂. */
const rpAxes = (a: number, dz: number): El3[] => {
  const w2: V3 = a3([Math.cos(a * DEG), Math.sin(a * DEG), 0]), o: V3 = [0, 0, RZ], o2: V3 = [0, 0, RZ + dz];
  return [floor(4), AX3(o, [1, 0, 0], 'given', 4.5), A3(add3(o, [1.2, 0, 0]), add3(o, [1.9, 0, 0]), 'given', 'S₁'), AX3(o2, w2, 'accent', 4.5),
    A3(add3(o2, sc3(w2, 1.2)), add3(o2, sc3(w2, 1.9)), 'accent', 'S₂'), A3(o, o2, 'given', 'n', 2.5),
    S3([-2, 0, 0], [2, 0, 0], 'fixed', true), S3(sc3(w2, -2), sc3(w2, 2), 'accent', true), S3([0, 0, 0], o, 'fixed', true)];
};
const productValue = defineProbe<{ a: number; dz: number; h1: number; h2: number }, number>({
  id: 'rigid.reciprocal-product/value', concept: 'rigid.reciprocal-product', pattern: 'set-value', prompt: 'Set the reciprocal product of S₁ and S₂.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.pick([0, 90, -90, 90, -90, 180]), dz = r.pick([0.5, 1, 1.5]) * r.sign(), h1 = r.pick([0, 0.5, 1, -0.5]), h2 = r.pick([0, 0.5, 1]);
      const P = rpGeom(a, dz, h1, h2);
      if (P !== 0 && Math.abs(P) <= 3) return { a, dz, h1, h2 };
    }
  },
  scene: ({ a, dz, h1, h2 }) => {
    const w2: V3 = a3([Math.cos(a * DEG), Math.sin(a * DEG), 0]);
    return scene3([...rpAxes(a, dz), T3([0.2, -0.35, RZ + dz / 2], `d = ${n(Math.abs(dz))}`),
      T3([-1.6, 0, RZ + 0.3], `h₁ = ${n(h1)}`), T3(add3([0, 0, RZ + dz + 0.3], sc3(w2, -1.6)), `h₂ = ${n(h2)}`)],
    { distance: 6, target: [0, 0, RZ + dz / 2 - 0.3], yaw: -0.55, pitch: 0.5 });
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ a, dz, h1, h2 }) => rpGeom(a, dz, h1, h2),
  reveal: ({ a, dz, h1, h2 }) => [T3([0, 0, RZ + Math.max(dz, 0) + 1.2], `α = ${rpAlpha(a, dz)}°: ${n(rpGeom(a, dz, h1, h2))}`, 'truth')],
  hints: ({ a, dz, h1, h2 }) => {
    const al = rpAlpha(a, dz), o: V3 = [0, 0, RZ], c = cross([1, 0, 0], [Math.cos(a * DEG), Math.sin(a * DEG), 0]);
    return [
      [ring3([0, 0, RZ + dz / 2], 0.3), note3([0, 0, -0.4], '(h₁+h₂)cos α − d sin α')],
      [norm(c) > 0.1 ? A3(add3(o, [0.3, 0.3, 0]), add3(add3(o, [0.3, 0.3, 0]), sc3(c, 0.9)), 'hint', 'ω₁ × ω₂', 2.5) : note3(add3(o, [0.4, 0.4, 0.3]), 'ω₁ × ω₂ = 0'), note3([1.6, 0, RZ - 1.0], 'thumb on n')],
      [note3([-1.6, 0, RZ - 0.6], `α = ${al}°`)],
      [note3([1.6, 0, RZ - 1.4], `cos α = ${n(cl(Math.cos(al * DEG)))}, sin α = ${n(cl(Math.sin(al * DEG)))}`), note3([-1.6, 0, RZ - 1.0], `h₁ + h₂ = ${n(h1 + h2)}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(rpAlpha(i.a, i.dz)) === 90 && Math.abs(p + rpGeom(i.a, i.dz, i.h1, i.h2)) < 0.01, hint: ({ dz }) => [note3([0, 0, -0.9], dz < 0 ? 'n points down: α flips' : 'α signed about n')] },
    { test: (p, i) => Math.abs(rpAlpha(i.a, i.dz)) !== 90 && Math.abs(p + rpGeom(i.a, i.dz, i.h1, i.h2)) < 0.01, hint: ({ a }) => [note3([0, 0, -0.9], a === 0 ? 'cos 0° = 1' : 'cos 180° = −1')] },
  ],
});

/** Height of the read-alpha question text: above the upper axis, inside the view. */
const raQ = (dz: number) => RZ + Math.max(dz, 0) / 2 + 0.6;
const readAlpha = defineProbe<{ a: number; dz: number }, number>({
  id: 'rigid.reciprocal-product/read-alpha', concept: 'rigid.reciprocal-product', pattern: 'set-value', prompt: 'Set the angle α from S₁ to S₂.', difficulty: 3,
  generate: (r) => ({ a: r.pick([45, 90, 135, -45, -90, -135]), dz: r.pick([1, 1.4]) * r.sign() }),
  scene: ({ a, dz }) => scene3([...rpAxes(a, dz), T3([-1.8, -1.4, raQ(dz)], 'α = ?')],
    { distance: 7.2, target: [0, 0, (RZ + Math.max(dz, 0)) / 2 + 0.1], yaw: -0.6, pitch: 0.62 }),
  widget: () => ({ k: 'value', min: -180, max: 180, step: 45, start: 0, display: 'slider' }),
  truth: ({ a, dz }) => rpAlpha(a, dz),
  reveal: ({ a, dz }) => {
    const al = rpAlpha(a, dz), pts: V3[] = xsOf(0, a * DEG, 16).map((s) => [1.1 * Math.cos(s), 1.1 * Math.sin(s), 0.02]);
    return [{ k: 'path3', pts, role: 'truth', width: 4 }, A3(pts[14]!, pts[15]!, 'truth', undefined, 3), T3([1.6 * Math.cos(a * DEG / 2), 1.6 * Math.sin(a * DEG / 2), 0.15], `α = ${al}°`, 'truth')];
  },
  hints: ({ a, dz }) => {
    const o: V3 = [0, 0, RZ], c = cross([1, 0, 0], [Math.cos(a * DEG), Math.sin(a * DEG), 0]);
    const pts: V3[] = xsOf(0, a * DEG, 16).map((s) => [1.1 * Math.cos(s), 1.1 * Math.sin(s), 0.02]);
    return [
      [ring3([0, 0, RZ + dz / 2], 0.3), note3([1.4, 0, RZ + dz / 2], 'n: S₁ → S₂')],
      [A3(add3(o, [0.3, 0.3, 0]), add3(add3(o, [0.3, 0.3, 0]), sc3(c, 1.1 / Math.max(norm(c), 0.7))), 'hint', 'ω₁ × ω₂', 2.5)],
      [note3([-1.8, -1.4, raQ(dz) - 0.45], 'along n: α > 0')],
      [{ k: 'path3', pts, role: 'hint', width: 3 }, note3([0, 0, -0.4], 'size: read here')],
    ];
  },
  misconceptions: [
    { test: (p, { a, dz }) => p === -rpAlpha(a, dz), hint: ({ dz }) => [note3([0, 0, -0.8], dz < 0 ? 'n points down: flip' : 'sign: (ω₁×ω₂)·n')] },
  ],
});

const RK = 2, RYK = 1;
const productSketch = defineProbe<{ hs: number; d: number }, number[]>({
  id: 'rigid.reciprocal-product/sketch-alpha', concept: 'rigid.reciprocal-product', pattern: 'sketch-curve', prompt: 'Turn S₂ through α. Sketch the product.', difficulty: 3,
  generate: (r) => ({ hs: r.pick([1, 0.5, -1, -0.5, 0]), d: r.pick([0.5, 1, 1.5]) }),
  scene: ({ hs, d }) => scene2([-1.4, -3.3, 7.6, 3.3],
    ...graphAxes(0, PI * RK, -2.6, 2.6, 'α', 'product', [], [-2, -1, 1, 2], RK, RYK),
    T([PI / 2 * RK, -0.4], '90°', 12, 'fixed'), T([PI * RK, -0.4], '180°', 12, 'fixed'),
    T([4.6, 2.9], `h₁ + h₂ = ${n(hs)}, d = ${n(d)}`, 16), T([4.6, 2.3], 'M₁ = M₂ = 1', 14)),
  widget: () => ({ k: 'sketch', from: 0, to: PI * RK, samples: 25, yMin: -2.6, yMax: 2.6 }),
  truth: ({ hs, d }) => xsOf(0, PI * RK, 25).map((x) => RYK * (hs * Math.cos(x / RK) - d * Math.sin(x / RK))),
  reveal: ({ hs, d }) => [{ k: 'curve', f: (x) => RYK * (hs * Math.cos(x / RK) - d * Math.sin(x / RK)), from: 0, to: PI * RK, role: 'truth', width: 3 }],
  hints: ({ hs, d }) => [
    [ring([0, hs], 0.3), note([1.2, hs + 0.4], 'α = 0', 14)],
    [note([4.6, -2.4], '(h₁+h₂)cos α − d sin α', 15)],
    [mark([PI / 2 * RK, -d], `−d`), mark([PI * RK, -hs])],
    [mark([PI / 4 * RK, cl(RYK * (hs - d) * Math.SQRT1_2)], '45°')],
  ],
  misconceptions: [{ test: (p, { hs, d }) => rms(p, xsOf(0, PI * RK, 25).map((x) => hs * Math.cos(x / RK) + d * Math.sin(x / RK))) < 0.35, hint: () => [note([4.6, -2.4], 'minus d sin α')] }],
});

type LpKind = 'crossPerp' | 'crossOblique' | 'parallel' | 'skewPerp' | 'skewOblique';
const LP_YES: Record<LpKind, boolean> = { crossPerp: true, crossOblique: true, parallel: true, skewPerp: false, skewOblique: false };
const lpCard = (k: LpKind): Scene2 => {
  const L = (a: number[], b: number[], role: Role, label?: string): El2 => seg(pr(a), pr(b), role, false, 3, label);
  const s1 = L([-2.4, 0, 0], [2.4, 0, 0], 'given');
  const gap = [seg(pr([0, 0, 0]), pr([0, 0, 1]), 'fixed', true, 1.5), T(add2(pr([0, 0, 0.5]), [0.45, 0]), 'gap', 13, 'fixed')];
  const meet = [{ k: 'point', at: [0, 0], role: 'given', size: 5 } as El2, T([0.35, -0.35], 'meet', 13, 'fixed')];
  switch (k) {
    case 'crossPerp': return card([-3, -1.6, 3, 1.6], s1, L([0, -2.4, 0], [0, 2.4, 0], 'accent'), ...meet);
    case 'crossOblique': return card([-3, -1.6, 3, 1.6], s1, L([-1.2, 0, -1.2], [1.2, 0, 1.2], 'accent'), ...meet);
    case 'parallel': return card([-3, -1.6, 3, 1.6], s1, L([-2.4, 0, 1], [2.4, 0, 1], 'accent'), T([2.6, 0.5], '∥', 18, 'fixed'));
    case 'skewPerp': return card([-3, -1.6, 3, 1.6], s1, L([0, -2.4, 1], [0, 2.4, 1], 'accent'), ...gap);
    case 'skewOblique': return card([-3, -1.6, 3, 1.6], s1, L([-1.3, -1.3, 1], [1.3, 1.3, 1], 'accent'), ...gap);
  }
};
const linePairs = defineProbe<{ kinds: LpKind[] }, number[]>({
  id: 'rigid.reciprocal-product/zero-pitch-pairs', concept: 'rigid.reciprocal-product', pattern: 'pick-picture', prompt: 'Pick every reciprocal pair of zero-pitch lines.', difficulty: 2,
  generate: (r) => {
    let kinds: LpKind[];
    do kinds = r.shuffle<LpKind>(['crossPerp', 'crossOblique', 'parallel', 'skewPerp', 'skewOblique']).slice(0, 4);
    while (kinds.every((k) => LP_YES[k]) || kinds.every((k) => !LP_YES[k]));
    return { kinds };
  },
  scene: () => scene2([-5, -2.4, 5, 2.4], T([0, 1.5], 'h₁ = h₂ = 0', 28), T([0, 0.3], '(h₁+h₂)cos α − d sin α', 20), T([-2.2, -1.3], 'dot = meet', 15), T([2.2, -1.3], 'dashed = gap d', 15)),
  widget: ({ kinds }) => ({ k: 'pick', options: kinds.map(lpCard) }),
  truth: ({ kinds }) => kinds.map((k, i) => (LP_YES[k] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([0, -2.1], kinds.map((k, i) => (LP_YES[k] ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), 24)],
  hints: () => [
    [box([0, 0.3], 6.6, 0.8)],
    [note([0, -0.4], 'h = 0: only − d sin α', 14)],
    [note([-2.2, -1.9], 'd = 0 works', 14)],
    [note([2.2, -1.9], 'α = 0 works', 14)],
  ],
  misconceptions: [{ test: (p, { kinds }) => p.some((j) => kinds[j] === 'skewPerp'), hint: () => [note([0, -2.2], 'gap and 90°: d ≠ 0')] }],
});
probes.push(productValue, readAlpha, productSketch, linePairs);

// ═════════════ rigid.reciprocal-product-coords ═════════════
const coordsValue = defineProbe<{ x1: number[]; x2: number[] }, number>({
  id: 'rigid.reciprocal-product-coords/value', concept: 'rigid.reciprocal-product-coords', pattern: 'set-value', prompt: 'Set the reciprocal product of ξ₁ and ξ₂.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const g = () => Array.from({ length: 6 }, () => (r() < 0.45 ? 0 : r.int(-2, 2)));
      const x1 = g(), x2 = g(), P = recip(x1, x2);
      if (P !== 0 && Math.abs(P) <= 10 && P !== dot(x1, x2)) return { x1, x2 };
    }
  },
  scene: ({ x1, x2 }) => scene2([-5, -3.6, 5, 3.6],
    T([-2.4, 3.1], 'ξ₁', 22), { k: 'matrix', at: [-2.85, 2.6], rows: x1.map((v) => [v]), cell: 30 },
    T([2.4, 3.1], 'ξ₂', 22), { k: 'matrix', at: [1.95, 2.6], rows: x2.map((v) => [v]), cell: 30 },
    T([-3.9, 1.6], 'v', 18), T([-3.9, -0.3], 'ω', 18), seg([-4.4, 0.65], [4.4, 0.65], 'fixed', true, 1),
    T([0, -3.2], 'ξ₁ ∘ ξ₂ = ?', 22)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ x1, x2 }) => recip(x1, x2),
  reveal: ({ x1, x2 }) => [truthText([0, -2.5], `${n(dot(x1.slice(0, 3), x2.slice(3)))} + ${n(dot(x1.slice(3), x2.slice(0, 3)))} = ${n(recip(x1, x2))}`, 20)],
  hints: ({ x1, x2 }) => [
    [box([-2.4, 1.6], 1.4, 1.9), box([2.4, -0.3], 1.4, 1.9)],
    [A([-1.6, 1.6], [1.6, -0.3], 'hint', 'v₁ · ω₂'), A([-1.6, -0.3], [1.6, 1.6], 'hint', 'ω₁ · v₂')],
    [note([0, -2.5], 'swap halves, dot')],
    [note([0, -2.5 + 0.6], `v₁·ω₂ = ${n(dot(x1.slice(0, 3), x2.slice(3)))}`)],
  ],
  misconceptions: [{ test: (p, { x1, x2 }) => p === dot(x1, x2), hint: () => [note([0, -2.5], 'not plain dot')] }],
});

type HKind = 'cross' | 'straight' | 'within' | 'half';
const halvesCard = (k: HKind): Scene2 => {
  const B = (c: V2, lab: string, role: Role): El2[] => [rect(c[0] - 0.45, c[1] - 0.45, c[0] + 0.45, c[1] + 0.45, role, true), T(c, lab, 18)];
  const v1: V2 = [-1.8, 0.7], w1: V2 = [-1.8, -0.7], v2: V2 = [1.8, 0.7], w2: V2 = [1.8, -0.7];
  const link = (a: V2, b: V2): El2 => seg(add2(a, [Math.sign(b[0] - a[0]) * 0.5 || 0, 0]), add2(b, [Math.sign(a[0] - b[0]) * 0.5 || 0, 0]), 'accent', false, 3);
  const links = k === 'cross' ? [link(v1, w2), link(w1, v2)] : k === 'straight' ? [link(v1, v2), link(w1, w2)] : k === 'within' ? [seg([-1.8, 0.25], [-1.8, -0.25], 'accent', false, 4), seg([1.8, 0.25], [1.8, -0.25], 'accent', false, 4)] : [link(v1, w2)];
  return card([-3.2, -1.5, 3.2, 1.5], ...B(v1, 'v₁', 'fixed'), ...B(w1, 'ω₁', 'fixed'), ...B(v2, 'v₂', 'fixed'), ...B(w2, 'ω₂', 'fixed'), ...links);
};
const whichHalves = defineProbe<{ order: HKind[] }, number>({
  id: 'rigid.reciprocal-product-coords/which-halves', concept: 'rigid.reciprocal-product-coords', pattern: 'pick-picture', prompt: 'Which halves pair up in ξ₁ ∘ ξ₂?', difficulty: 1,
  generate: (r) => ({ order: r.shuffle<HKind>(['cross', 'straight', 'within', 'half']) }),
  scene: () => scene2([-5, -2.6, 5, 2.6], T([0, 1.8], 'ξ₁ ∘ ξ₂', 30), T([0, 0.6], 'hinge ∘ its force = 0', 16), T([0, -0.4], 'v: motion · f', 16), T([0, -1.4], 'ω: spin · τ', 16)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(halvesCard) }),
  truth: ({ order }) => order.indexOf('cross'),
  reveal: () => [truthText([0, -2.2], 'v₁·ω₂ + ω₁·v₂', 22)],
  hints: () => [
    [box([0, 1.8], 2.8, 1)],
    [note([0, -2.2], 'treat ξ₂ as a wrench', 15)],
    [note([3.6, 0.6], 'pair v with ω', 15)],
    [note([-3.6, 0.6], 'both pairs count', 15)],
  ],
  misconceptions: [{ test: (p, { order }) => order[p] === 'straight', hint: () => [note([0, -2.2], 'that’s plain dot')] }],
});

const dragZero = defineProbe<{ h1: number; h2: number }, number>({
  id: 'rigid.reciprocal-product-coords/slide-to-zero', concept: 'rigid.reciprocal-product-coords', pattern: 'set-value', prompt: 'Slide S₂ along x to zero product.', difficulty: 4,
  generate: (r) => {
    for (;;) { const h1 = r.pick([0, 0.5, 1, -0.5]), h2 = r.pick([0, 0.5, -1, 1]); if (h1 + h2 !== 0 && Math.abs(h1 + h2) <= 2) return { h1, h2 }; }
  },
  scene: ({ h1, h2 }) => {
    const u: V3 = [0, Math.SQRT1_2, Math.SQRT1_2];
    return scene3([floor(5), AX3([0, 0, 0.8], [0, 0, 1], 'given', 4), A3([0, 0, 1.8], [0, 0, 2.4], 'given', 'S₁'), AX3([0, 0, 0], u, 'accent', 4), A3(sc3(u, 1.5), sc3(u, 2.1), 'accent', 'S₂'),
      A3([0.15, 0, 0], [2.2, 0, 0], 'x', 'x'), A3([-0.15, 0, 0], [-2.2, 0, 0], 'fixed'),
      ...[-2, -1, 1, 2].map((x) => T3([x, -0.3, 0], String(x))), T3([-1.4, 0, 2.4], `h₁ = ${n(h1)}`), T3([0.3, 1.9, 2.0], `h₂ = ${n(h2)}`), T3([0.4, 1.0, 0.4], 'ω₂ = (0, .71, .71)')],
    { distance: 6, target: [0, 0.4, 0.8], yaw: -0.4, pitch: 0.35 });
  },
  widget: () => ({ k: 'value', min: -2.5, max: 2.5, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ h1, h2 }) => {
    const u = [0, Math.SQRT1_2, Math.SQRT1_2], P = (x: number) => recip(twistOf([0, 0, 1], [0, 0, 0], h1), twistOf(u, [x, 0, 0], h2));
    return cl(-P(0) / (P(1) - P(0)));
  },
  reveal: ({ h1, h2 }) => [AX3([-(h1 + h2), 0, 0], [0, Math.SQRT1_2, Math.SQRT1_2], 'truth', 4), T3([-(h1 + h2), -0.4, 0.3], `x = ${n(-(h1 + h2))}`, 'truth')],
  hints: ({ h1, h2 }) => [
    [ring3([0, 0, 0], 0.3)],
    [note3([0, 0, 3.0], 'v₁·ω₂ + v₂·ω₁')],
    [note3([1.6, 0, 1.4], `x = 0: ${n(cl((h1 + h2) * Math.SQRT1_2))}`)],
    [note3([1.6, 0, 1.0], 'each +1 in x: +.71')],
  ],
  misconceptions: [{ test: (p, { h1, h2 }) => Math.abs(p - (h1 + h2)) < 0.01, hint: () => [note3([0, 0, 3.4], 'flip the sign')] }],
});
probes.push(coordsValue, whichHalves, dragZero);

// ═════════════ rigid.screw-system ═════════════
const comboPole = defineProbe<{ q1: V2; q2: V2; a: number; b: number }, V2>({
  id: 'rigid.screw-system/combo-pole', concept: 'rigid.screw-system', pattern: 'place-point', prompt: 'Where is the pole of the combination?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q1: V2 = [r.int(-4, -1), r.int(-2, 2)], q2: V2 = [r.int(1, 4), r.int(-2, 2)], a = r.int(1, 3), b = r.int(1, 3);
      if (len2(sub2(q2, q1)) >= 4 && !(a === b && r() < 0.5)) return { q1, q2, a, b };
    }
  },
  scene: ({ q1, q2, a, b }) => scene2([-5.2, -3.6, 5.2, 3.6], G(1), ...hinge(q1, 'given', 'ξ₁'), ...spin(q1, 1, 'given', 0.55), ...hinge(q2, 'given', 'ξ₂'), ...spin(q2, 1, 'given', 0.55),
    T([0, 3.25], `${a === 1 ? '' : a}ξ₁ + ${b === 1 ? '' : b}ξ₂`, 24)),
  widget: () => ({ k: 'point', start: [0, -3], snap: 0.1 }),
  truth: ({ q1, q2, a, b }) => c2(mul2(add2(mul2(q1, a), mul2(q2, b)), 1 / (a + b))),
  reveal: ({ q1, q2, a, b }) => { const c = c2(mul2(add2(mul2(q1, a), mul2(q2, b)), 1 / (a + b))); return [truthPoint(c, 'pole'), ...spin(c, 1, 'truth', 0.6, `ω = ${a + b}`)]; },
  hints: ({ q1, q2, a, b }) => [
    [ring(q1, 0.5), ring(q2, 0.5)],
    [seg(q1, q2, 'hint', true, 2), note([0, -3.2], 'pole on line')],
    [note([0, -2.6], a === b ? 'equal weights' : `closer to ξ${a > b ? '₁' : '₂'}`)],
    [note([0, 2.6], `split ${b} : ${a}`)],
  ],
  misconceptions: [
    { test: (p, { q1, q2, a, b }) => a !== b && len2(sub2(p, mul2(add2(q1, q2), 0.5))) < 0.3, hint: () => [note([0, -2.6], 'weight by numbers')] },
    { test: (p, { q1, q2, a, b }) => a !== b && len2(sub2(p, mul2(add2(mul2(q1, b), mul2(q2, a)), 1 / (a + b)))) < 0.3, hint: () => [note([0, -2.6], 'pulled toward bigger')] },
  ],
});

type CsKind = 'mid' | 'ext' | 'perpSlide' | 'off' | 'alongSlide';
const CS_YES: Record<CsKind, boolean> = { mid: true, ext: true, perpSlide: true, off: false, alongSlide: false };
const CS_LAB: Record<CsKind, string> = { mid: 'ξ₁ + ξ₂', ext: '2ξ₂ − ξ₁', perpSlide: 'ξ₁ − ξ₂', off: 'ξ₃', alongSlide: 'ξ₄' };
const csCard = (k: CsKind, q1: V2, q2: V2): Scene2 => {
  const u = unit2(sub2(q2, q1)), nrm: V2 = [-u[1], u[0]];
  const base = [lineThru(q1, u, 6, 'accent', true), ...hinge(q1, 'fixed'), ...hinge(q2, 'fixed'), T([-3.6, 2.1], CS_LAB[k], 20)];
  const at = k === 'mid' ? mul2(add2(q1, q2), 0.5) : k === 'ext' ? sub2(mul2(q2, 2), q1) : k === 'off' ? add2(mul2(add2(q1, q2), 0.5), mul2(nrm, 1.5)) : mul2(add2(q1, q2), 0.5);
  const tw = k === 'perpSlide' ? [A(sub2(at, mul2(nrm, 0.8)), add2(at, mul2(nrm, 0.8)), 'given', 'slide', 3)] : k === 'alongSlide' ? [A(add2(at, mul2(nrm, 0.8)), add2(add2(at, mul2(nrm, 0.8)), mul2(u, 1.8)), 'given', 'slide', 3)]
    : [...hinge(at, 'given'), ...spin(at, 1, 'given', 0.45)];
  return card([-4.4, -2.6, 4.4, 2.6], ...base, ...tw);
};
const stillRecip = defineProbe<{ q1: V2; q2: V2; kinds: CsKind[] }, number[]>({
  id: 'rigid.screw-system/still-reciprocal', concept: 'rigid.screw-system', pattern: 'pick-picture', prompt: 'Which twists does F do no work on?', difficulty: 3,
  generate: (r) => {
    const q1: V2 = r.pick<V2>([[-1.5, -0.5], [-1.5, 0.5], [-1, 0]]), q2: V2 = add2(q1, r.pick<V2>([[1.5, 0.5], [1.5, -0.5], [1.5, 0]]));
    let kinds: CsKind[];
    do kinds = r.shuffle<CsKind>(['mid', 'ext', 'perpSlide', 'off', 'alongSlide']).slice(0, 4);
    while (kinds.every((k) => CS_YES[k]) || kinds.every((k) => !CS_YES[k]));
    return { q1, q2, kinds };
  },
  scene: ({ q1, q2 }) => scene2([-5, -2.8, 5, 2.8], lineThru(q1, sub2(q2, q1), 6, 'accent', true), force(q1, mul2(unit2(sub2(q2, q1)), -1.3), 'accent', 'F'),
    ...hinge(q1, 'given', 'ξ₁'), ...spin(q1, 1, 'given', 0.45), ...hinge(q2, 'given', 'ξ₂'), ...spin(q2, 1, 'given', 0.45),
    T([0, 2.3], 'F ∘ ξ₁ = F ∘ ξ₂ = 0', 16)),
  widget: ({ q1, q2, kinds }) => ({ k: 'pick', options: kinds.map((k) => csCard(k, q1, q2)) }),
  truth: ({ kinds }) => kinds.map((k, i) => (CS_YES[k] ? i : -1)).filter((i) => i >= 0),
  reveal: ({ kinds }) => [truthText([0, -2.3], kinds.map((k, i) => (CS_YES[k] ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), 24)],
  hints: ({ q1, q2 }) => [
    [ring(q1, 0.45), ring(q2, 0.45)],
    [note([0, -1.6], 'combos stay reciprocal', 15)],
    [note([0, -2.3], 'ξ₁ − ξ₂ is a slide', 15)],
    [note([3, 1.6], 'others: check work', 14)],
  ],
  misconceptions: [{ test: (p, { kinds }) => kinds.includes('perpSlide') && !p.includes(kinds.indexOf('perpSlide')), hint: () => [note([0, -2.3], 'slide ⟂ F: no work')] }],
});

type CcKind = 'three' | 'plane' | 'four' | 'two';
const CC_DIRS: Record<CcKind, V3[]> = {
  three: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], plane: [[1, 0, 0], [0, 1, 0], [Math.SQRT1_2, Math.SQRT1_2, 0]],
  four: [[1, 0, 0], [0, 1, 0], [0, 0, 1], [Math.SQRT1_2, 0, Math.SQRT1_2]], two: [[1, 0, 0], [0, Math.SQRT1_2, Math.SQRT1_2]],
};
const concurrentDim = defineProbe<{ kind: CcKind; P: V3 }, number>({
  id: 'rigid.screw-system/concurrent-hinges', concept: 'rigid.screw-system', pattern: 'count', prompt: 'How many dimensions do these hinges span?', difficulty: 3,
  generate: (r) => ({ kind: r.pick<CcKind>(['three', 'three', 'plane', 'four', 'two']), P: [r.pick([-0.5, 0, 0.5]), r.pick([-0.5, 0, 0.5]), 1] }),
  scene: ({ kind, P }) => scene3([floor(5), P3(P, 'given', 'P', 0.09), ...CC_DIRS[kind].flatMap((d, k) => [AX3(P, d, 'accent', 3.6), T3(add3(P, sc3(d, 1.5)), `ξ${'₁₂₃₄'[k]}`, 'accent')]),
    ...(kind === 'plane' ? [{ k: 'plane3', point: P, normal: [0, 0, 1], size: 2.6, role: 'fixed', opacity: 0.15 } as El3] : []), T3([-2, 2, 2.4], 'all through P')],
  { distance: 6, target: P, yaw: -0.95, pitch: 0.42 }),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ kind, P }) => rank(CC_DIRS[kind].map((d) => twistOf(d, P, 0)), 1e-6),
  reveal: ({ kind, P }) => [T3([-1, 3, 2.4], `span = ${rank(CC_DIRS[kind].map((d) => twistOf(d, P, 0)), 1e-6)}`, 'truth')],
  hints: ({ P }) => [
    [ring3(P, 0.3)],
    [note3([P[0], P[1], P[2] - 0.5], 'seen from P: ξ = (0, ω)')],
    [note3([P[0], P[1], P[2] - 1.3], 'count independent ω')],
    [note3([P[0], P[1], P[2] - 0.9], 'one plane?')],
  ],
  misconceptions: [{ test: (p, { kind }) => p === CC_DIRS[kind].length && kind !== 'three' && kind !== 'two', hint: () => [note3([-1, 3, 2.4], 'some are dependent')] }],
});
probes.push(comboPole, stillRecip, concurrentDim);

// ═════════════ rigid.reciprocal-system ═════════════
const PENT: V2[] = [[-3, -2.2], [3, -2.2], [3.8, 0.8], [0.2, 3], [-3.7, 1.2]];
/** Foot of the perpendicular from c onto edge k, if it lies well inside the edge. */
const footOn = (c: V2, k: number): V2 | null => {
  const a = PENT[k]!, b = PENT[(k + 1) % 5]!, d = sub2(b, a), t = dot2(sub2(c, a), d) / dot2(d, d);
  return t > 0.15 && t < 0.85 ? add2(a, mul2(d, t)) : null;
};
const pushEls = (foot: V2, c: V2, role: Role = 'accent'): El2[] => { const u = unit2(sub2(c, foot)); return [A(sub2(foot, mul2(u, 1.2)), foot, role, undefined, 3.5), { k: 'circle', c: sub2(foot, mul2(u, 1.45)), r: 0.22, role: 'fixed', fill: true }]; };
const freePole = defineProbe<{ c: V2; edges: number[] }, V2>({
  id: 'rigid.reciprocal-system/free-pole', concept: 'rigid.reciprocal-system', pattern: 'place-point', prompt: 'Which point can the body still turn about?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const c: V2 = [r.int(-3, 3) * 0.5, r.int(-2, 3) * 0.5];
      const ok = [0, 1, 2, 3, 4].filter((k) => footOn(c, k));
      if (ok.length < 3) continue;
      const edges = r.shuffle(ok).slice(0, r.int(2, 3));
      return { c, edges };
    }
  },
  scene: ({ c, edges }) => scene2([-6, -4, 6, 4.2], poly(PENT), ...edges.flatMap((k) => pushEls(footOn(c, k)!, c)), T([-4.6, 3.6], `${edges.length} pushes`, 16)),
  widget: () => ({ k: 'point', start: [4.6, -3.2], snap: 0.1 }),
  truth: ({ c }) => c,
  reveal: ({ c }) => [truthPoint(c, 'pole'), ...spin(c, 1, 'truth', 0.6)],
  hints: ({ c, edges }) => {
    const f0 = footOn(c, edges[0]!)!, f1 = footOn(c, edges[1]!)!;
    return [
      edges.map((k) => ring(footOn(c, k)!, 0.4)),
      [note([0, -3.6], 'pole on lines')],
      [lineThru(f0, sub2(c, f0), 9)],
      [lineThru(f1, sub2(c, f1), 9)],
    ];
  },
  misconceptions: [{ test: (p) => len2(sub2(p, [0.06, 0.12])) < 0.4, hint: () => [note([0, -3.6], 'not the middle')] }],
});

type FpMode = 'thru' | 'off';
const FP_OPTS = ['still turns', 'now locked', 'slides only'];
const fourthPush = defineProbe<{ c: V2; edges: number[]; extra: number; mode: FpMode; shift: number; order: number[] }, number>({
  id: 'rigid.reciprocal-system/fourth-push', concept: 'rigid.reciprocal-system', pattern: 'pick-picture', prompt: 'Add a fourth push. What motion survives?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const c: V2 = [r.int(-2, 2) * 0.5, r.int(-1, 2) * 0.5];
      const ok = [0, 1, 2, 3, 4].filter((k) => footOn(c, k));
      if (ok.length < 4) continue;
      const sh = r.shuffle(ok);
      return { c, edges: sh.slice(0, 3), extra: sh[3]!, mode: r.pick<FpMode>(['thru', 'off']), shift: r.pick([-1, 1]) * r.pick([0.9, 1.2]), order: r.shuffle([0, 1, 2]) };
    }
  },
  scene: ({ c, edges, extra, mode, shift }) => {
    const ft = footOn(c, extra)!, a = PENT[extra]!, b = PENT[(extra + 1) % 5]!, t = unit2(sub2(b, a));
    const at = mode === 'thru' ? ft : add2(ft, mul2(t, shift)), inward = sub2(c, ft);
    const u = unit2(inward);
    return scene2([-6, -4, 6, 4.2], poly(PENT), ...edges.flatMap((k) => pushEls(footOn(c, k)!, c, 'given')), { k: 'point', at: c, role: 'given', label: 'free pole' }, ...spin(c, 1, 'fixed', 0.5),
      A(sub2(at, mul2(u, 1.4)), at, 'accent', 'new push', 4));
  },
  widget: ({ order }) => ({
    k: 'choice', options: order.map((k) => card([-3.5, -1.8, 3.5, 1.8], poly(PENT.map((p) => mul2(p, 0.4))), T([0, -1.5], FP_OPTS[k]!, 20),
      ...(k === 0 ? spin([0, 0.2], 1, 'accent', 0.6) : k === 1 ? [seg([-0.6, -0.4], [0.6, 0.8], 'accent', false, 4), seg([-0.6, 0.8], [0.6, -0.4], 'accent', false, 4)] : [A([-0.9, 0.2], [0.9, 0.2], 'accent', undefined, 3.5)]))),
  }),
  truth: ({ mode, order }) => order.indexOf(mode === 'thru' ? 0 : 1),
  reveal: ({ c, mode }) => [truthText([0, -3.6], mode === 'thru' ? 'meets pole: free' : 'misses pole: locked', 18), ...(mode === 'thru' ? spin(c, 1, 'truth', 0.7) : [])],
  hints: ({ c, extra, mode, shift }) => {
    const ft = footOn(c, extra)!, a = PENT[extra]!, b = PENT[(extra + 1) % 5]!, t = unit2(sub2(b, a));
    const at = mode === 'thru' ? ft : add2(ft, mul2(t, shift));
    return [
      [ring(c, 0.5)],
      [note([0, 3.7], 'works on turn?')],
      [lineThru(at, sub2(c, ft), 9)],
      [note([0, -3.6], 'through pole: free')],
    ];
  },
  misconceptions: [{ test: (p, { order }) => order[p] === 2, hint: () => [note([0, -3.6], 'pushes block sliding')] }],
});

const HQ: V3 = [0, 0, 1.4];
/** The push direction for a door hinged along ax: straight down, or level and ⟂ to the door. */
const doorDir = (ax: 'x' | 'y', dir: 'z' | 'h'): V3 => (dir === 'z' ? [0, 0, -1] : ax === 'x' ? [0, 1, 0] : [1, 0, 0]);
/** How far the push line through p misses the hinge line (0 = it meets the hinge). */
const doorMiss = (p: readonly number[], ax: 'x' | 'y', dir: 'z' | 'h') => Math.abs(dot(sub(p, HQ), normalize(cross(UNIT[ax]!, doorDir(ax, dir)))));
const onDoor = (p: readonly number[], ax: 'x' | 'y') => Math.abs(p[ax === 'x' ? 1 : 0]!) <= 0.15 && Math.abs(p[ax === 'x' ? 0 : 1]!) <= 1.2 && p[2]! >= 0.1 && p[2]! <= 1.4;
const doorPush = defineProbe<{ ax: 'x' | 'y'; dir: 'z' | 'h' }, V3>({
  id: 'rigid.reciprocal-system/hinge-carries', concept: 'rigid.reciprocal-system', pattern: 'place-point', prompt: 'Place the push so the door stays still.', difficulty: 3,
  generate: (r) => ({ ax: r.pick<'x' | 'y'>(['x', 'y']), dir: r.pick<'z' | 'h'>(['z', 'h']) }),
  scene: ({ ax }) => {
    const w = UNIT[ax]!;
    const door = homog(rotZ(0), [0, 0, 0.75]);
    return scene3([floor(5), AX3(HQ, w, 'accent', 4), T3(add3(HQ, sc3(w, 1.9)), 'hinge', 'accent'),
      { k: 'box3', g: door, half: ax === 'x' ? [1.1, 0.03, 0.6] : [0.03, 1.1, 0.6], role: 'fixed', opacity: 0.35 },
      ...[-1, 1].map((s) => ({ k: 'box3', g: homog(rotZ(0), add3(HQ, sc3(w, 1.15 * s))), half: [0.12, 0.12, 0.12], role: 'given' } as El3))],
    { distance: 6.2, target: [0, 0, 0.8], yaw: ax === 'x' ? -1.15 : -0.45, pitch: 0.38 });
  },
  // The push follows the learner's point: its arrow ends there and its whole line is dashed.
  live: ({ ax, dir }, p) => {
    const d = doorDir(ax, dir);
    return [S3(sub3(p, sc3(d, 2.4)), add3(p, sc3(d, 2.4)), 'accent', true), A3(sub3(p, sc3(d, 0.9)), p, 'accent', 'push', 4)];
  },
  widget: ({ ax, dir }) => { const w = UNIT[ax]!, d = doorDir(ax, dir), nn = normalize(cross(w, d)); return { k: 'point3', start: add3(dir === 'z' ? add3(sc3(w, 0.5), [0, 0, 0.7]) : add3(HQ, sc3(w, 0.5)), sc3(nn, 0.9)), snap: 0.05 }; },
  truth: ({ ax, dir }) => { const w = UNIT[ax]!; return dir === 'z' ? add3(sc3(w, 0.5), [0, 0, 0.7]) : add3(HQ, sc3(w, 0.5)); },
  judge: (p, { ax, dir }) => { const e = doorMiss(p, ax, dir); return { ok: e <= 0.2, err: e }; },
  reveal: ({ ax, dir }) => [dir === 'z' ? { k: 'plane3', point: [0, 0, 0.75], normal: normalize(cross(UNIT[ax]!, [0, 0, 1])) as unknown as V3, size: 2.6, role: 'truth', opacity: 0.25 } : { k: 'plane3', point: HQ, normal: [0, 0, 1], size: 2.6, role: 'truth', opacity: 0.25 }, T3([0, 0, 2.3], 'line meets hinge', 'truth')],
  hints: ({ ax, dir }) => [
    [ring3(HQ, 0.3)],
    [note3([0, 0, 2.6], 'turning: zero work')],
    [note3([0, 0, -0.5], 'line meets hinge')],
    [note3(add3(HQ, [0, 0, 0.5]), dir === 'z' ? 'vertical: which plane?' : 'level: which height?')],
  ],
  misconceptions: [
    { test: (p, { ax, dir }) => dir === 'h' && onDoor(p, ax) && doorMiss(p, ax, dir) > 0.2, hint: () => [note3([0, 0, 2.9], 'line misses the hinge')] },
    { test: (p, { ax, dir }) => dir === 'z' && Math.abs(p[2] - HQ[2]) < 0.2 && doorMiss(p, ax, dir) > 0.2, hint: () => [note3([0, 0, 2.9], 'vertical line must cross it')] },
  ],
});
probes.push(freePole, fourthPush, doorPush);

// ═════════════ rigid.reciprocal-dimension ═════════════
// Normal pushes on a box (bottom face at z = 0): point, direction.
type Push3 = { at: V3; d: V3 };
const BOX_H: V3 = [1, 0.7, 0.5];
const PUSHES: Push3[] = [
  { at: [-0.8, -0.5, 0], d: [0, 0, 1] }, { at: [0.8, -0.5, 0], d: [0, 0, 1] }, { at: [0, 0.5, 0], d: [0, 0, 1] },
  { at: [-1, -0.35, 0.5], d: [1, 0, 0] }, { at: [-1, 0.4, 0.5], d: [1, 0, 0] }, { at: [0.3, -0.7, 0.5], d: [0, 1, 0] },
];
const wrenchOfPush = (p: Push3) => [...p.d, ...cross(p.at, p.d)];
const pushEls3 = (ps: Push3[], role: Role = 'accent'): El3[] => ps.map((p) => A3(sub3(p.at, sc3(p.d, 0.75)), p.at, role, undefined, 4));
const boxScene = (ps: Push3[], extra: El3[] = []) => scene3([floor(5), { k: 'box3', g: homog(rotZ(0), [0, 0, BOX_H[2]]), half: BOX_H, role: 'fixed', opacity: 0.3 }, ...pushEls3(ps), ...extra],
  { distance: 5.4, target: [0, 0, 0.3], yaw: -1.0, pitch: 0.5 });
// The push pool: the six independent pushes, plus three that repeat one: 6 squeezes push 0's line from above,
// 7 sits halfway between pushes 0 and 1 (their average), 8 squeezes push 3's line from the other side.
const FC_POOL: Push3[] = [...PUSHES, { at: [-0.8, -0.5, 1], d: [0, 0, -1] }, { at: [0, -0.5, 0], d: [0, 0, 1] }, { at: [1, -0.35, 0.5], d: [-1, 0, 0] }];
/** A simple free motion to show: a slide along an axis, or a turn about an axis-parallel line. */
type FreeTw = { k: 'slide' | 'turn'; w: V3; q: V3; tw: number[] };
const FREE_TW: FreeTw[] = (() => {
  const out: FreeTw[] = [], ws: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], vals = [-1, -0.8, -0.5, -0.35, 0, 0.3, 0.4, 0.5, 0.8, 1];
  for (const w of ws) out.push({ k: 'slide', w, q: [0, 0, BOX_H[2]], tw: [...w, 0, 0, 0] });
  for (const w of ws) for (const a of vals) for (const b of vals) for (const c of [0.5, 0, 1]) { const q: V3 = [a, b, c]; out.push({ k: 'turn', w, q, tw: twistOf(w, q, 0) }); }
  return out;
})();
const freeOf = (ids: number[]) => FREE_TW.find((c) => ids.every((k) => Math.abs(dot(c.tw, wrenchOfPush(FC_POOL[k]!))) < 1e-9));
/** Every set of 2–5 pool pushes that leaves a simple free motion to draw, split by whether a push repeats. */
const FC_SETS = (() => {
  const dep: number[][] = [], ind: number[][] = [];
  for (let m = 1; m < 1 << FC_POOL.length; m++) {
    const ids = FC_POOL.map((_, k) => k).filter((k) => (m >> k) & 1);
    if (ids.length < 2 || ids.length > 5 || !freeOf(ids)) continue;
    (rank(ids.map((k) => wrenchOfPush(FC_POOL[k]!)), 1e-6) < ids.length ? dep : ind).push(ids);
  }
  return { dep, ind };
})();
const fcRank = (ids: number[]) => rank(ids.map((k) => wrenchOfPush(FC_POOL[k]!)), 1e-6);
const freeCount = defineProbe<{ ids: number[] }, number>({
  id: 'rigid.reciprocal-dimension/free-count', concept: 'rigid.reciprocal-dimension', pattern: 'count', prompt: 'How many independent free motions remain?', difficulty: 2,
  generate: (r) => ({ ids: r.pick(r() < 0.45 ? FC_SETS.dep : FC_SETS.ind) }),
  scene: ({ ids }) => boxScene(ids.map((k) => FC_POOL[k]!), [T3([-1.6, 1.6, 1.8], `${ids.length} pushes`)]),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ ids }) => 6 - fcRank(ids),
  // One motion the pushes cannot resist (it does no work against any of them), and the count.
  reveal: ({ ids }) => {
    const rk = fcRank(ids), c = freeOf(ids)!;
    return [T3([0, 0, 1.7], `${rk} + ${6 - rk} = 6`, 'truth'),
      ...(c.k === 'slide' ? [A3(add3(c.q, sc3(c.w, 1.1)), add3(c.q, sc3(c.w, 2.0)), 'truth', 'free slide', 4)]
        : [AX3(c.q, c.w, 'truth', 3.2), T3(add3(c.q, sc3(c.w, 1.7)), 'free turn', 'truth')])];
  },
  hints: ({ ids }) => [
    [...ids.map((k) => ring3(FC_POOL[k]!.at, 0.25))],
    [note3([0, 0, 2.0], 'twists: 6 numbers')],
    [...ids.map((k) => ({ k: 'axis3', point: FC_POOL[k]!.at, dir: FC_POOL[k]!.d, role: 'hint', length: 3 } as El3)), note3([0, 0, 1.6], 'same line: once')],
    [note3([0, 0, -0.5], `${fcRank(ids)} independent pushes`)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p === ids.length && p !== 6 - fcRank(ids), hint: () => [note3([0, 0, 2.4], 'free = 6 − blocked')] },
    { test: (p, { ids }) => fcRank(ids) < ids.length && p === 6 - ids.length, hint: () => [note3([0, 0, 2.4], 'some pushes repeat')] },
  ],
});

const dimSketch = defineProbe<{ mk: number }, number[]>({
  id: 'rigid.reciprocal-dimension/sketch-n', concept: 'rigid.reciprocal-dimension', pattern: 'sketch-curve', prompt: 'Sketch the reciprocal dimension n against r.', difficulty: 1,
  generate: (r) => ({ mk: r.int(1, 5) }),
  scene: ({ mk }) => scene2([-1.4, -1.2, 8.6, 7.4], ...graphAxes(0, 6, -0.3, 6.6, 'r', 'n', [1, 2, 3, 4, 5, 6], [1, 2, 3, 4, 5, 6], 1, 1),
    T([7.2, 5.6], 'r = system', 15), T([7.2, 4.9], 'n = reciprocal', 15), seg([mk, -0.2], [mk, 0.2], 'accent', false, 3), T([mk, 0.6], `r = ${mk}`, 14, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 25, yMin: 0, yMax: 6.6 }),
  truth: () => xsOf(0, 6, 25).map((x) => 6 - x),
  reveal: () => [{ k: 'curve', f: (x) => 6 - x, from: 0, to: 6, role: 'truth', width: 3 }, truthText([4.6, 3.2], 'r + n = 6', 20)],
  hints: ({ mk }) => [
    [ring([0, 0], 0.4), note([1.3, 0.6], 'r = 0: all free', 14)],
    [note([4.6, 5.6], 'more r → less n')],
    [mark([0, 6], 'n = 6'), mark([6, 0], 'n = 0')],
    [mark([mk, 6 - mk], `${mk} + ${6 - mk}`)],
  ],
  misconceptions: [{ test: (p) => rms(p, xsOf(0, 6, 25)) < 0.8, hint: () => [note([4.6, 5.6], 'n shrinks as r grows')] }],
});

type DupKind = 'indep' | 'sameLine' | 'midpoint' | 'twoSame';
const DUP: Record<DupKind, Push3[]> = {
  indep: [PUSHES[0]!, PUSHES[1]!, PUSHES[2]!],
  sameLine: [PUSHES[0]!, { at: [-0.8, -0.5, 1], d: [0, 0, -1] }, PUSHES[2]!],
  midpoint: [PUSHES[0]!, PUSHES[1]!, { at: [0, -0.5, 0], d: [0, 0, 1] }],
  twoSame: [PUSHES[3]!, { at: [1, -0.35, 0.5], d: [-1, 0, 0] }, PUSHES[5]!],
};
const dupCount = defineProbe<{ kind: DupKind }, number>({
  id: 'rigid.reciprocal-dimension/repeated-push', concept: 'rigid.reciprocal-dimension', pattern: 'count', prompt: 'Three pushes. How many free motions remain?', difficulty: 3,
  generate: (r) => ({ kind: r.pick<DupKind>(['indep', 'sameLine', 'sameLine', 'midpoint', 'twoSame']) }),
  scene: ({ kind }) => boxScene(DUP[kind], DUP[kind].map((p) => ({ k: 'axis3', point: p.at, dir: p.d, role: 'fixed', length: 3 } as El3))),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ kind }) => 6 - rank(DUP[kind].map(wrenchOfPush), 1e-6),
  reveal: ({ kind }) => [T3([0, 0, 1.7], `rank ${rank(DUP[kind].map(wrenchOfPush), 1e-6)} → free ${6 - rank(DUP[kind].map(wrenchOfPush), 1e-6)}`, 'truth')],
  hints: ({ kind }) => [
    DUP[kind].map((p) => ring3(p.at, 0.2)),
    [note3([0, 0, 2.0], 'same line, screw')],
    [note3([0, 0, 1.6], 'count distinct wrenches')],
    [note3([0, 0, -0.5], kind === 'midpoint' ? 'middle = half sum' : 'then 6 − that')],
  ],
  misconceptions: [{ test: (p, { kind }) => p === 3 && kind !== 'indep', hint: () => [note3([0, 0, 2.4], 'one push repeats')] }],
});
probes.push(freeCount, dimSketch, dupCount);

// ═════════════ rigid.dof-count ═════════════
// An n × n grid for the entries of ω̂. The learner fills it in their head: hints write the 0 diagonal, the mirrored
// lower half, then shade the free upper half.
const SK = 4.4, SX = -2.2, SY = 2.2;
const skCell = (n_: number, i: number, j: number): V2 => { const s = SK / n_; return [SX + j * s + s / 2, SY - i * s - s / 2]; };
const skCells = (n_: number) => Array.from({ length: n_ * n_ }, (_, k) => [Math.floor(k / n_), k % n_] as const);
const skewGrid = (n_: number): El2[] => skCells(n_).map(([i, j]) => { const s = SK / n_, c = skCell(n_, i, j); return rect(c[0] - s / 2, c[1] - s / 2, c[0] + s / 2, c[1] + s / 2, 'fixed', false); });
const skewMarks = (n_: number, part: 'diag' | 'lower', role: Role): El2[] => skCells(n_).filter(([i, j]) => (part === 'diag' ? i === j : j < i))
  .map(([i, j]) => T(skCell(n_, i, j), part === 'diag' ? '0' : '−', Math.min(22, 70 / n_), role));
const skewUpper = (n_: number, role: Role): El2[] => skCells(n_).filter(([i, j]) => j > i)
  .map(([i, j]) => { const s = SK / n_, c = skCell(n_, i, j); return poly([[c[0] - s / 2 + 0.04, c[1] - s / 2 + 0.04], [c[0] + s / 2 - 0.04, c[1] - s / 2 + 0.04], [c[0] + s / 2 - 0.04, c[1] + s / 2 - 0.04], [c[0] - s / 2 + 0.04, c[1] + s / 2 - 0.04]], role, true, 1); });
const rotCount = defineProbe<{ d: number }, number>({
  id: 'rigid.dof-count/rotations', concept: 'rigid.dof-count', pattern: 'count', prompt: 'How many turning freedoms in this dimension?', difficulty: 2,
  generate: (r) => ({ d: r.pick([2, 3, 4, 4, 5, 6]) }),
  scene: ({ d }) => scene2([-5.5, -3.2, 5.5, 3.2], ...skewGrid(d), T([-4, 2.2], `n = ${d}`, 26), T([-4, 1.2], 'ω̂ is skew', 16), T([-4, 0.4], `${d} × ${d}`, 16), T([-4, -0.4], 'ω̂ᵀ = −ω̂', 16)),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ d }) => (d * (d - 1)) / 2,
  reveal: ({ d }) => [...skewMarks(d, 'diag', 'fixed'), ...skewMarks(d, 'lower', 'fixed'), ...skewUpper(d, 'truth'), truthText([4, 0], `${(d * (d - 1)) / 2}`, 32)],
  hints: ({ d }) => {
    const s = SK / d;
    return [
      [...skewMarks(d, 'diag', 'hint'), note([4, 2.2], 'diagonal = 0')],
      [...skewMarks(d, 'lower', 'hint'), nudge(add2(skCell(d, 0, 1), [0, -s * 0.25]), add2(skCell(d, 1, 0), [s * 0.25, 0])), note([4, 1.2], 'below = −above')],
      [...skewUpper(d, 'hint'), note([4, 0.2], 'count above only')],
      Array.from({ length: d - 1 }, (_, i) => note([2.2 + 0.45, skCell(d, i, 0)[1]], String(d - 1 - i), 15)),
    ];
  },
  misconceptions: [
    { test: (p, { d }) => p === d * d - d, hint: () => [note([4, -1.8], 'half are copies')] },
    { test: (p, { d }) => p === d && d !== 3, hint: () => [note([4, -1.8], 'that counts sliding')] },
    { test: (p, { d }) => p === (d * (d + 1)) / 2, hint: () => [note([4, -1.8], 'diagonal is all 0')] },
  ],
});

type DofQ = 'total' | 'rot' | 'trans';
const DOF_F: Record<DofQ, (x: number) => number> = { total: (x) => (x + x * x) / 2, rot: (x) => (x * (x - 1)) / 2, trans: (x) => x };
// Data n ∈ [1, 6] → scene x = DKX·n; count → scene y = DKY·count, so the graph is wide enough to draw in.
const DKX = 2.4, DKY = 0.5;
const dofY = (q: DofQ) => (x: number) => DKY * DOF_F[q](x / DKX);
const dofXs = () => xsOf(DKX, 6 * DKX, 26);
const dofSketch = defineProbe<{ q: DofQ }, number[]>({
  id: 'rigid.dof-count/sketch-total', concept: 'rigid.dof-count', pattern: 'sketch-curve', prompt: 'Sketch the count against dimension n.', difficulty: 2,
  generate: (r) => ({ q: r.pick<DofQ>(['total', 'total', 'rot', 'trans']) }),
  scene: ({ q }) => scene2([0.6, -1.5, 19.6, 12.6], ...graphAxes(DKX, 6 * DKX, 0, 11, 'n', q === 'total' ? 'all freedoms' : q === 'rot' ? 'turning' : 'sliding', [1, 2, 3, 4, 5, 6], [5, 10, 15, 20], DKX, DKY),
    T([17.2, 10], q === 'total' ? 'all freedoms' : q === 'rot' ? 'turning only' : 'sliding only', 18), T([17.2, 8.5], 'n = 2: plane', 14), T([17.2, 7.5], 'n = 3: space', 14)),
  widget: () => ({ k: 'sketch', from: DKX, to: 6 * DKX, samples: 26, yMin: 0, yMax: 11 }),
  truth: ({ q }) => dofXs().map(dofY(q)),
  tolerance: 0.8,
  reveal: ({ q }) => [{ k: 'curve', f: dofY(q), from: DKX, to: 6 * DKX, role: 'truth', width: 3 }, ...[2, 3, 4, 5, 6].map((x) => truthPoint([x * DKX, DKY * DOF_F[q](x)], String(DOF_F[q](x))))],
  hints: ({ q }) => {
    const at = (x: number): V2 => [x * DKX, DKY * DOF_F[q](x)];
    return [
      [ring(at(2), 0.5), ring(at(3), 0.5)],
      [note([17.2, 5.5], q === 'trans' ? 'one per axis' : 'grows ever faster', 14)],
      [mark(at(2), String(DOF_F[q](2))), mark(at(3), String(DOF_F[q](3)))],
      [mark(at(4), String(DOF_F[q](4)))],
    ];
  },
  misconceptions: [{ test: (p, { q }) => q !== 'trans' && rms(p, dofXs().map((x) => DKY * (2 * (x / DKX) - (q === 'rot' ? 2 : 1)))) < 0.75, hint: () => [note([17.2, 4.5], 'not a straight line')] }],
});

type DofCard = [number, number, number, number];
const dofCardScene = (v: DofCard): Scene2 => card([-0.5, -1.4, 8.5, 4.4], seg([-0.2, 0], [8.2, 0], 'fixed', false, 1.5),
  ...v.map((h, k): El2 => ({ k: 'bar', x: k < 2 ? 1 + k * 1.6 : 5 + (k - 2) * 1.6, h: h * 0.6, w: 1.1, role: k % 2 ? 'accent' : 'given', label: String(h) })),
  T([1.8, -0.8], 'plane', 15), T([5.8, -0.8], 'space', 15));
const dofMatch = defineProbe<{ order: number[] }, number>({
  id: 'rigid.dof-count/plane-space', concept: 'rigid.dof-count', pattern: 'pick-picture', prompt: 'Pick the right slide and turn counts.', difficulty: 1,
  generate: (r) => ({ order: r.shuffle([0, 1, 2, 3]) }),
  scene: () => scene2([-5, -2.6, 5, 2.6], T([-2.5, 1.4], 'plane (n = 2)', 22), T([2.5, 1.4], 'space (n = 3)', 22),
    frame(-3.2, -1.2, 0, 'given', undefined, 1.2), { k: 'body', pose: { t: 0.5, x: -1.6, y: -0.8 }, shape: [[-0.6, -0.4], [0.6, -0.4], [0.6, 0.4], [-0.6, 0.4]], role: 'fixed' },
    { k: 'bar', x: 1.6, h: 0.5, w: 0.5, role: 'given' }, T([2.6, -0.4], 'black = slide', 14), T([2.6, -1.0], 'purple = turn', 14, 'accent'), { k: 'bar', x: 1.6, h: -0.5, w: 0.5, y0: -0.6, role: 'accent' }),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => dofCardScene(([[2, 1, 3, 3], [2, 2, 3, 3], [2, 1, 3, 6], [1, 2, 3, 3]] as DofCard[])[k]!)) }),
  truth: ({ order }) => order.indexOf(0),
  reveal: () => [truthText([0, -2.2], 'plane 2 + 1, space 3 + 3', 18)],
  hints: () => [
    [box([-2.5, 1.4], 4, 0.8)],
    [note([-2.5, 0.3], 'turn only about ⊙', 14)],
    [note([2.5, 0.3], 'turn about x, y, z', 14)],
    [note([0, -2.2], 'n(n − 1)/2 turns', 15)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 1 || order[p] === 3, hint: () => [note([0, -2.2], 'plane turns: just 1')] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, -2.2], 'space: 3 turn axes')] },
  ],
});
probes.push(rotCount, dofSketch, dofMatch);

// ═════════════ rigid.so2 ═════════════
const UC = [-1.9, -1.45, 1.9, 1.45] as const;
const unitCirclePt = defineProbe<{ w: number; th: number }, V2>({
  id: 'rigid.so2/unit-circle', concept: 'rigid.so2', pattern: 'place-point', prompt: 'Place the first column of e^(ω̂θ).', difficulty: 2,
  generate: (r) => {
    for (;;) { const w = r.pick([1, 2, 3, -1, -2]), th = r.pick([30, 45, 60, 90, 120]); if ((((w * th) % 360) + 360) % 360 !== 0) return { w, th }; }
  },
  scene: ({ w, th }) => scene2(UC, { k: 'grid', step: 0.5, role: 'fixed' }, { k: 'circle', c: [0, 0], r: 1, role: 'given' }, A([0, 0], [1, 0], 'x', '(1, 0)', 2),
    T([-1.35, 1.25], `ω = ${w}`, 20), T([-1.35, 1.0], `θ = ${th}°`, 20)),
  widget: () => ({ k: 'point', start: [1.4, -1.2], snap: 0.05 }),
  truth: ({ w, th }) => c2([Math.cos(w * th * DEG), Math.sin(w * th * DEG)]),
  tolerance: 0.12,
  reveal: ({ w, th }) => [truthArrow([0, 0], c2([Math.cos(w * th * DEG), Math.sin(w * th * DEG)]), `${w * th}°`), { k: 'arc', c: [0, 0], r: 0.3, a0: 0, a1: w * th * DEG, role: 'truth' }],
  hints: ({ w, th }) => [
    [ring([1, 0], 0.15)],
    [nudge([1.05, 0.05], [1.05 * Math.cos(0.5 * sgn(w)), 1.05 * Math.sin(0.5 * sgn(w))], w > 0 ? '↺' : '↻')],
    [note([1.25, 1.25], `turn ωθ = ${w * th}°`, 16)],
    [{ k: 'arc', c: [0, 0], r: 1.15, a0: 0, a1: sgn(w) * th * DEG, role: 'hint' }, note([1.25, -1.25], `one θ = ${th}°`, 14)],
  ],
  misconceptions: [
    { test: (p, { th }) => len2(sub2(p, [Math.cos(th * DEG), Math.sin(th * DEG)])) < 0.15, hint: ({ w }) => [note([0, -1.3], `turn ω = ${w} times θ`, 15)] },
    { test: (p, { w, th }) => len2(sub2(p, [Math.cos(w * th * DEG), -Math.sin(w * th * DEG)])) < 0.15, hint: () => [note([0, -1.3], '+ is counter-clockwise', 15)] },
  ],
});

const sameRot = defineProbe<{ k: number; top: number }, number>({
  id: 'rigid.so2/same-rotation', concept: 'rigid.so2', pattern: 'count', prompt: 'How many θ here give this rotation?', difficulty: 2,
  generate: (r) => ({ k: r.pick([1, 2, 3, 4, 5]), top: r.pick([4, 6, 8]) }),
  scene: ({ k, top }) => scene2([-0.8, -2, top + 0.8, 2.4], { k: 'numberline', from: 0, to: top, step: 0.5, role: 'fixed', labels: false },
    ...Array.from({ length: top + 1 }, (_, j): El2 => T([j, -0.5], j === 0 ? '0' : j === 1 ? 'π' : `${j}π`, 14, 'fixed')),
    { k: 'point', at: [k / 3, 0], role: 'accent', size: 7, label: `θ = ${k === 3 ? '' : k}π/3`.replace('= π/3', '= π/3') },
    { k: 'circle', c: [top - 0.7, 1.5], r: 0.5, role: 'given' }, A([top - 0.7, 1.5], [top - 0.7 + 0.5 * Math.cos(k * PI / 3), 1.5 + 0.5 * Math.sin(k * PI / 3)], 'accent', undefined, 2.5),
    T([top / 2 - 0.5, 1.8], `θ from 0 to ${top}π`, 18)),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ k, top }) => Array.from({ length: 8 }, (_, j) => k / 3 + 2 * j).filter((x) => x <= top + 1e-9).length,
  reveal: ({ k, top }) => Array.from({ length: 8 }, (_, j) => k / 3 + 2 * j).filter((x) => x <= top + 1e-9).map((x) => truthPoint([x, 0])),
  hints: ({ k }) => [
    [ring([k / 3, 0], 0.3)],
    [nudge([k / 3, 0.6], [k / 3 + 2, 0.6], '+2π: same')],
    [{ k: 'interval', a: k / 3, b: k / 3 + 2, y: -1.2, role: 'hint' }],
    [mark([k / 3 + 2, 0]), note([k / 3 + 2, -1.6], 'same turn', 14)],
  ],
  misconceptions: [{ test: (p, { k, top }) => p === Array.from({ length: 8 }, (_, j) => k / 3 + j).filter((x) => x <= top + 1e-9).length, hint: () => [note([2, -1.6], 'repeats every 2π')] }],
});

type CmMode = 'turn' | 'mirror';
const CM_OPTS = ['same spin', 'spin reversed', 'spin turns too'];
const commuteSpin = defineProbe<{ mode: CmMode; s: number; a: number; order: number[] }, number>({
  id: 'rigid.so2/turn-the-view', concept: 'rigid.so2', pattern: 'pick-picture', prompt: 'Change the view. What happens to ω̂?', difficulty: 2,
  generate: (r) => ({ mode: r() < 0.7 ? 'turn' : 'mirror', s: r.sign(), a: r.pick([60, 90, 135]), order: r.shuffle([0, 1, 2]) }),
  cause: 1.6,
  scene: ({ mode, s, a }, t) => {
    const ang = mode === 'turn' ? a * DEG * t : 0, flip = mode === 'mirror' ? 1 - 2 * t : 1;
    const ax: V2 = rot2v([1.5 * flip, 0], ang), ay: V2 = rot2v([0, 1.5], ang);
    return scene2([-3.2, -2.2, 3.2, 2.2], { k: 'circle', c: [0, 0], r: 1, role: 'fixed', fill: true }, ...spin([0, 0], s, 'accent', 0.75),
      A([0, 0], ax, 'x', 'x', 2.5), A([0, 0], ay, 'y', 'y', 2.5), T([-2.2, 1.8], mode === 'turn' ? `view turned ${a}°` : 'view mirrored', 16));
  },
  widget: ({ s, order }) => ({ k: 'choice', options: order.map((k) => card([-2, -1.4, 2, 1.4], { k: 'circle', c: [0, 0], r: 0.8, role: 'fixed', fill: true },
    ...(k === 0 ? spin([0, 0], s, 'accent', 0.6) : k === 1 ? spin([0, 0], -s, 'accent', 0.6) : [...spin([0, 0], s, 'accent', 0.6), A([0, 0], [0.9, 0.9], 'accent')]), T([0, -1.15], CM_OPTS[k]!, 16))) }),
  truth: ({ mode, order }) => order.indexOf(mode === 'turn' ? 0 : 1),
  reveal: ({ mode }) => [truthText([0, -1.9], mode === 'turn' ? 'R ω̂ Rᵀ = ω̂' : 'mirror flips spin', 18)],
  hints: ({ mode }) => [
    [ring([0, 0], 1.1)],
    [note([0, -1.9], 'spin = one number')],
    [note([2.2, 1.8], mode === 'turn' ? 'turns keep ↺' : 'mirrors swap ↺ ↻', 14)],
    [note([2.2, -1.8], 'R ω̂ Rᵀ = ?', 14)],
  ],
  misconceptions: [{ test: (p, { order }) => order[p] === 2, hint: () => [note([0, -1.9], 'nothing to tilt')] }],
});
probes.push(unitCirclePt, sameRot, commuteSpin);

// ═════════════ rigid.se2 ═════════════
const CARD: V2[] = [[-0.6, -0.35], [0.6, -0.35], [0.6, 0.35], [-0.6, 0.35]];
const cardEls = (p: { t: number; x: number; y: number }, role: Role = 'fixed', label?: string, dash = false): El2[] =>
  [{ k: 'body', pose: p, shape: CARD, role, dash, opacity: dash ? 0.6 : 1 }, frame(p.x, p.y, p.t, role === 'fixed' ? 'given' : role, label, 0.7)];
/** Turn a planar pose about q by angle a. */
const turnAbout = (p: { t: number; x: number; y: number }, q: V2, a: number) => { const o = add2(q, rot2v(sub2([p.x, p.y], q), a)); return { t: p.t + a, x: cl(o[0]), y: cl(o[1]) }; };
const SE_VIEW = [-5.2, -3.8, 5.2, 3.8] as const;

const colCard = (vals: number[]): Scene2 => card([-2, -1.6, 2, 1.6], { k: 'matrix', at: [-0.55, 1.25], rows: vals.map((v) => [v]), cell: 30 }, T([1.3, 0.85], 'v_x', 14, 'fixed'), T([1.3, 0], 'v_y', 14, 'fixed'), T([1.3, -0.85], 'ω', 14, 'fixed'));
const twistFromPole = defineProbe<{ q: V2; w: number; order: number[] }, number>({
  id: 'rigid.se2/twist-from-pole', concept: 'rigid.se2', pattern: 'pick-picture', prompt: 'Pick the planar twist of this turn.', difficulty: 2,
  generate: (r) => {
    for (;;) { const q: V2 = [r.int(-3, 3), r.int(-2, 2)]; if (q[0] !== 0 && q[1] !== 0 && Math.abs(q[0]) !== Math.abs(q[1])) return { q, w: r.pick([1, 1, 2]), order: r.shuffle([0, 1, 2, 3]) }; }
  },
  scene: ({ q, w }) => scene2(SE_VIEW, G(1), ...hinge(q, 'accent', 'q'), ...spin(q, 1, 'accent', 0.6, `ω = ${w}`), frame(0, 0, 0, 'fixed', 'O', 0.8)),
  widget: ({ q, w, order }) => {
    const opts = [[w * q[1], -w * q[0], w], [-w * q[1], w * q[0], w], [w * q[0], w * q[1], w], [w * q[1], w * q[0], w]];
    return { k: 'choice', options: order.map((k) => colCard(opts[k]!)) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ q, w }) => [truthArrow([0, 0], [w * q[1], -w * q[0]], 'v at O')],
  hints: ({ q, w }) => [
    [ring([0, 0], 0.45)],
    [seg(q, [0, 0], 'hint', true, 2, 'radius'), note([0, -3.4], 'v = O’s velocity')],
    [nudge([0, 0], mul2(unit2(zx(w, mul2(q, -1))), 1.3), 'O moves ⟂')],
    [note([0, 3.4], `ω ẑ × (O − q)`)],
  ],
  misconceptions: [{ test: (p, { order }) => order[p] === 1, hint: () => [note([0, -3.4], 'check ↺ direction')] }],
});

const slideCard = defineProbe<{ p: { t: number; x: number; y: number }; v: V2; th: number }, { t: number; x: number; y: number }>({
  id: 'rigid.se2/slide-card', concept: 'rigid.se2', pattern: 'place-frame', prompt: 'Apply e^(ξ̂θ). Where does the card go?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const p = { t: r.pick([0, 45, 90, -45]) * DEG, x: r.int(-3, 0), y: r.int(-2, 1) }, v: V2 = [r.int(-2, 2), r.int(-1, 1)], th = r.pick([1, 1.5, 2]);
      const e = add2([p.x, p.y], mul2(v, th));
      if (len2(v) > 0 && len2(mul2(v, th)) >= 1.5 && Math.abs(e[0]) <= 4.5 && Math.abs(e[1]) <= 3.2) return { p, v, th };
    }
  },
  scene: ({ p, v, th }) => scene2(SE_VIEW, G(1), ...cardEls(p), { k: 'matrix', at: [-4.9, 3.6], rows: [[v[0]], [v[1]], [0]], cell: 26 }, T([-3.2, 3.2], 'ξ', 22), T([-3.2, 2.5], `θ = ${th}`, 18)),
  widget: ({ p }) => ({ k: 'frame', start: p, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ p, v, th }) => ({ t: p.t, x: cl(p.x + v[0] * th), y: cl(p.y + v[1] * th) }),
  reveal: ({ p, v, th }) => cardEls({ t: p.t, x: p.x + v[0] * th, y: p.y + v[1] * th }, 'truth'),
  hints: ({ p, v, th }) => [
    [box([-4.25, 2.9], 1.4, 1.7)],
    [nudge([p.x, p.y], add2([p.x, p.y], v), 'v'), note([0, -3.4], 'ω = 0: no turning')],
    [note([0, 3.4], `move θ v = ${n(th)} v`)],
    [A([p.x, p.y], add2([p.x, p.y], mul2(v, 1)), 'hint', 'θ = 1'), mark(add2([p.x, p.y], v))],
  ],
  misconceptions: [
    { test: (q, { p }) => Math.abs(((q.t - p.t + 3 * PI) % (2 * PI)) - PI) > 0.2, hint: () => [note([0, -3.4], 'ω = 0: same angle')] },
    { test: (q, { p, v }) => Math.hypot(q.x - p.x - v[0], q.y - p.y - v[1]) < 0.3, hint: ({ th }) => [note([0, 3.4], `times θ = ${th}`)] },
  ],
});

const turnCard = defineProbe<{ p: { t: number; x: number; y: number }; q: V2; w: number; th: number }, { t: number; x: number; y: number }>({
  id: 'rigid.se2/turn-card', concept: 'rigid.se2', pattern: 'place-frame', prompt: 'Apply e^(ξ̂θ). Where does the card go?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-2, 2), r.int(-1, 1)], w = r.pick([1, -1]), th = r.pick([90, 180, 90]), p = { t: r.pick([0, 90]) * DEG, x: r.int(-3, 3), y: r.int(-2, 2) };
      const e = turnAbout(p, q, w * th * DEG);
      if (len2(sub2([p.x, p.y], q)) >= 1.5 && Math.abs(e.x) <= 4.5 && Math.abs(e.y) <= 3.2 && len2([q[1], q[0]]) > 0) return { p, q, w, th };
    }
  },
  scene: ({ p, q, w, th }) => scene2(SE_VIEW, G(1), ...cardEls(p), { k: 'matrix', at: [-4.9, 3.6], rows: [[w * q[1]], [-w * q[0]], [w]], cell: 26 }, T([-3.2, 3.2], 'ξ', 22), T([-3.2, 2.5], th === 90 ? 'θ = π/2' : 'θ = π', 18)),
  widget: ({ p }) => ({ k: 'frame', start: p, snap: { pos: 0.5, ang: 15 * DEG } }),
  truth: ({ p, q, w, th }) => turnAbout(p, q, w * th * DEG),
  reveal: ({ p, q, w, th }) => [...cardEls(turnAbout(p, q, w * th * DEG), 'truth'), truthPoint(q, 'pole')],
  hints: ({ p, q, w, th }) => [
    [box([-4.25, 2.9], 1.4, 1.7)],
    [...spin([p.x, p.y], w, 'hint', 0.9, w > 0 ? 'ω > 0: ↺' : 'ω < 0: ↻')],
    [mark(q, 'pole'), note([0, -3.4], 'pole = (−v_y, v_x)/ω')],
    [{ k: 'arc', c: q, r: len2(sub2([p.x, p.y], q)), a0: Math.atan2(p.y - q[1], p.x - q[0]), a1: Math.atan2(p.y - q[1], p.x - q[0]) + (w * th * DEG) / 3, role: 'hint' }],
  ],
  misconceptions: [
    { test: (x, { p, w, th }) => { const e = turnAbout(p, [0, 0], w * th * DEG); return Math.hypot(x.x - e.x, x.y - e.y) < 0.3; }, hint: () => [note([0, -3.4], 'turn about the pole')] },
    { test: (x, { p, q, w, th }) => { const e = turnAbout(p, q, -w * th * DEG); return Math.hypot(x.x - e.x, x.y - e.y) < 0.3; }, hint: () => [note([0, 3.4], 'sign of ω: ↺ or ↻')] },
  ],
});
probes.push(twistFromPole, slideCard, turnCard);

// ═════════════ rigid.planar-pole ═════════════
const placePole = defineProbe<{ c: V2; a: number; p: { t: number; x: number; y: number } }, V2>({
  id: 'rigid.planar-pole/place-pole', concept: 'rigid.planar-pole', pattern: 'place-point', prompt: 'Place the pole of this motion.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const c: V2 = [r.int(-2, 2), r.int(-1, 1)], a = r.pick([90, -90, 180, 90, -90]), p = { t: r.pick([0, 30, -30]) * DEG, x: r.int(-4, 4), y: r.int(-3, 3) };
      const e = turnAbout(p, c, a * DEG);
      if (len2(sub2([p.x, p.y], c)) >= 1.8 && Math.abs(e.x) <= 4.5 && Math.abs(e.y) <= 3.2 && Math.abs(p.x) <= 4.5 && Math.abs(p.y) <= 3.2) return { c, a, p };
    }
  },
  scene: ({ c, a, p }) => scene2(SE_VIEW, G(1), ...cardEls(p, 'fixed', 'start', true), ...cardEls(turnAbout(p, c, a * DEG), 'fixed', 'end')),
  widget: () => ({ k: 'point', start: [4.6, -3.4], snap: 0.5 }),
  truth: ({ c }) => c,
  tolerance: 0.2,
  reveal: ({ c, a, p }) => [truthPoint(c, 'pole'), { k: 'arc', c, r: len2(sub2([p.x, p.y], c)), a0: Math.atan2(p.y - c[1], p.x - c[0]), a1: Math.atan2(p.y - c[1], p.x - c[0]) + a * DEG, role: 'truth' }],
  hints: ({ c, a, p }) => {
    const e = turnAbout(p, c, a * DEG), o1: V2 = [p.x, p.y], o2: V2 = [e.x, e.y], m = mul2(add2(o1, o2), 0.5);
    const x1 = add2(o1, rot2v([0.7, 0], p.t)), x2 = add2(o2, rot2v([0.7, 0], e.t));
    return [
      [ring(o1, 0.4), ring(o2, 0.4)],
      [seg(o1, o2, 'hint', true, 2), note([0, -3.4], 'pole: same distance')],
      [len2(sub2(o1, o2)) > 1e-6 ? lineThru(m, rot2v(sub2(o2, o1), PI / 2), 9) : mark(m)],
      [lineThru(mul2(add2(x1, x2), 0.5), rot2v(sub2(x2, x1), PI / 2), 9), ring(x1, 0.2), ring(x2, 0.2)],
    ];
  },
  misconceptions: [{ test: (q, { c, a, p }) => { const e = turnAbout(p, c, a * DEG); return len2(sub2(q, [(p.x + e.x) / 2, (p.y + e.y) / 2])) < 0.3 && len2(sub2(q, c)) > 0.3; }, hint: () => [note([0, 3.4], 'midpoint moves too')] }],
});

const noPole = defineProbe<{ ps: { t: number; x: number; y: number }[]; ends: { t: number; x: number; y: number }[]; ans: number }, number>({
  id: 'rigid.planar-pole/no-pole', concept: 'rigid.planar-pole', pattern: 'pick-picture', prompt: 'Which motion has no pole?', difficulty: 2,
  generate: (r) => {
    const ans = r.int(0, 3), ps: { t: number; x: number; y: number }[] = [], ends: { t: number; x: number; y: number }[] = [];
    for (let k = 0; k < 4; k++) {
      const p = { t: r.pick([0, 30, -30, 60]) * DEG, x: -1.4, y: r.pick([-0.4, 0, 0.4]) };
      ps.push(p);
      ends.push(k === ans ? { t: p.t, x: 1.4, y: r.pick([-0.6, 0.6, 0]) } : turnAbout(p, [r.pick([0, 0.5]), r.pick([-1.2, 1.2, -2])], r.pick([40, -40, 70, -70]) * DEG));
    }
    return { ps, ends, ans };
  },
  scene: () => scene2([-5, -2.4, 5, 2.4], ...cardEls({ t: 0, x: -2.5, y: 0 }, 'fixed', 'start', true), A([-1.4, 0], [1.2, 0], 'given', undefined, 2), ...cardEls({ t: 0.5, x: 2.5, y: 0.3 }, 'fixed', 'end'),
    T([0, 1.9], 'start (dashed) → end', 18)),
  widget: ({ ps, ends }) => ({ k: 'choice', options: ps.map((p, k) => card(fitView([[p.x, p.y], [ends[k]!.x, ends[k]!.y]], 0.95), ...cardEls(p, 'fixed', undefined, true), ...cardEls(ends[k]!, 'fixed'))) }),
  truth: ({ ans }) => ans,
  reveal: () => [truthText([0, -1.9], 'same angle: slide', 18)],
  hints: () => [
    [ring([-2.5, 0], 0.9), ring([2.5, 0.3], 0.9)],
    [note([0, -1.0], 'compare the angles', 15)],
    [note([0, -1.6], 'turned → has a pole', 15)],
    [note([0, -2.2], 'no turn: none', 15)],
  ],
  misconceptions: [],
});

const PK = 1.2;
const poleSketch = defineProbe<{ d: number }, number[]>({
  id: 'rigid.planar-pole/sketch-pole', concept: 'rigid.planar-pole', pattern: 'sketch-curve', prompt: 'Card turns by φ: sketch pole height.', difficulty: 4,
  generate: (r) => ({ d: r.pick([2, 3]) }),
  scene: ({ d }) => {
    const o: V2 = [-3.6, 0], s0 = { t: 0, x: o[0] - d / 2, y: 0 }, e90 = { t: PI / 2, x: o[0] + d / 2, y: 0 };
    return scene2([-6.6, -4.4, 8.2, 4.9],
      ...graphAxes(0.7 * PK, 5.6 * PK, -3.8, 3.8, 'φ', 'pole y', [], [-3, -2, -1, 1, 2, 3], PK, 1),
      ...[90, 180, 270].map((g) => T([g * DEG * PK, -0.4], `${g}°`, 12, 'fixed')),
      ...cardEls(s0, 'fixed', 'start', true), ...cardEls(e90, 'fixed', 'end φ'), seg([o[0], -3.6], [o[0], 3.6], 'fixed', true, 1.2), T([o[0], -3.9], 'pole: on line', 13, 'fixed'));
  },
  widget: () => ({ k: 'sketch', from: 0.7 * PK, to: 5.6 * PK, samples: 25, yMin: -3.8, yMax: 3.8 }),
  truth: ({ d }) => xsOf(0.7 * PK, 5.6 * PK, 25).map((x) => Math.max(-3.8, Math.min(3.8, (d / 2) / Math.tan(x / PK / 2)))),
  reveal: ({ d }) => [{ k: 'curve', f: (x) => Math.max(-3.8, Math.min(3.8, (d / 2) / Math.tan(x / PK / 2))), from: 0.7 * PK, to: 5.6 * PK, role: 'truth', width: 3 }],
  hints: ({ d }) => [
    [ring([PI * PK, 0], 0.35), note([PI * PK, 0.6], 'φ = 180°: middle', 13)],
    [note([4, 3.6], 'small φ → far away', 14)],
    [mark([PI / 2 * PK, d / 2], `${n(d / 2)}`), mark([1.5 * PI * PK, -d / 2], `−${n(d / 2)}`)],
    [mark([-3.6, d / 2], 'φ = 90°')],
  ],
  misconceptions: [{ test: (p, { d }) => rms(p, xsOf(0.7 * PK, 5.6 * PK, 25).map((x) => -Math.max(-3.8, Math.min(3.8, (d / 2) / Math.tan(x / PK / 2))))) < 1, hint: () => [note([4, -3.6], 'small ↺ turn: pole above')] }],
});
probes.push(placePole, noPole, poleSketch);

// ═════════════ rigid.planar-velocity-adjoint ═════════════
const vsOrigin = defineProbe<{ q: V2; w: number; p: { t: number; x: number; y: number } }, V2>({
  id: 'rigid.planar-velocity-adjoint/vs-at-origin', concept: 'rigid.planar-velocity-adjoint', pattern: 'place-vector', prompt: 'Draw vˢ: the velocity felt at O.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-2, 2), r.int(-2, 2)], w = r.pick([1, -1]), p = { t: r.pick([0, 30]) * DEG, x: q[0] + r.pick([-1.5, 1.5]), y: q[1] + r.pick([-1, 1]) };
      if (len2(q) >= 1.4 && len2(q) <= 3) return { q, w, p };
    }
  },
  scene: ({ q, w, p }) => scene2([-4.8, -3.8, 4.8, 3.8], G(1), frame(0, 0, 0, 'fixed', 'O', 0.7), ...cardEls(p), ...hinge(q, 'accent', 'pin'), ...spin(q, w, 'accent', 0.55, `ω = ${w}`)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [0.5, -1.5], snap: 0.5 }),
  truth: ({ q, w }) => c2(zx(w, mul2(q, -1))),
  reveal: ({ q, w }) => [truthArrow([0, 0], c2(zx(w, mul2(q, -1))), 'vˢ'), seg(q, [0, 0], 'truth', true, 1.5)],
  hints: ({ q, w }) => [
    [ring([0, 0], 0.4)],
    [seg(q, [0, 0], 'hint', true, 2, 'r'), note([0, -3.4], 'O rides along')],
    [nudge([0, 0], mul2(unit2(zx(w, mul2(q, -1))), 1), '⟂ to r')],
    [note([0, 3.4], `length |ω| r = ${n(len2(q))}`)],
  ],
  misconceptions: [
    { test: (v, { q, w }) => len2(sub2(v, zx(w, q))) < 0.3, hint: () => [note([0, -3.4], 'check ↺ direction')] },
    { test: (v, { q, w, p }) => len2(sub2(v, zx(w, sub2([p.x, p.y], q)))) < 0.3, hint: () => [note([0, -3.4], 'at O, not the card')] },
  ],
});

const vbToVs = defineProbe<{ t: number; p: V2; vb: V2; w: number }, V2>({
  id: 'rigid.planar-velocity-adjoint/vb-to-vs', concept: 'rigid.planar-velocity-adjoint', pattern: 'place-vector', prompt: 'Given Vᵇ, draw vˢ at O.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const t = r.pick([0, 90, 180, -90]), p: V2 = [r.int(-2, 2), r.int(-2, 2)], vb: V2 = [r.int(-1, 2), r.int(-1, 1)], w = r.pick([0, 1, -1, 1]);
      const vs = add2(rot2v(vb, t * DEG), zx(w, mul2(p, -1)));
      if (len2(p) >= 1 && len2(vs) >= 1 && Math.abs(vs[0]) <= 3.5 && Math.abs(vs[1]) <= 3.3 && len2(vb) > 0) return { t, p, vb, w };
    }
  },
  scene: ({ t, p, vb, w }) => scene2([-4.8, -3.8, 4.8, 3.8], G(1), frame(0, 0, 0, 'fixed', 'O', 0.7), ...cardEls({ t: t * DEG, x: p[0], y: p[1] }, 'fixed', 'B'),
    A(p, add2(p, rot2v(vb, t * DEG)), 'accent', 'ṗ', 3), ...(w !== 0 ? spin(p, w, 'accent', 0.5) : []),
    T([-3.4, 3.3], 'Vᵇ', 20), { k: 'matrix', at: [-3.0, 3.6], rows: [[vb[0]], [vb[1]], [w]], cell: 24 }),
  widget: () => ({ k: 'vector', from: [0, 0], start: [-0.5, -1.5], snap: 0.5 }),
  truth: ({ t, p, vb, w }) => c2(add2(rot2v(vb, t * DEG), zx(w, mul2(p, -1)))),
  reveal: ({ t, p, vb, w }) => [truthArrow([0, 0], c2(add2(rot2v(vb, t * DEG), zx(w, mul2(p, -1)))), 'vˢ')],
  hints: ({ t, p, vb, w }) => {
    const pd = rot2v(vb, t * DEG);
    return [
      [ring([0, 0], 0.4), ring(p, 0.4)],
      [A([0, 0], pd, 'hint', 'R vᵇ'), note([0, -3.4], 'start with R vᵇ')],
      [note([0, 3.4], w === 0 ? 'ω = 0: nothing more' : `add ω × (O − p)`)],
      [seg(p, [0, 0], 'hint', true, 2, 'O − p'), ...(w !== 0 ? [A(pd, add2(pd, mul2(unit2(zx(w, mul2(p, -1))), 0.8)), 'hint', 'spin part')] : [])],
    ];
  },
  misconceptions: [
    { test: (v, { t, vb, w }) => w !== 0 && len2(sub2(v, rot2v(vb, t * DEG))) < 0.3, hint: () => [note([0, -3.4], 'spin adds at O')] },
    { test: (v, { t, p, vb, w }) => t !== 0 && len2(sub2(v, add2(vb, zx(w, mul2(p, -1))))) < 0.3, hint: () => [note([0, -3.4], 'turn vᵇ by R')] },
  ],
});

const adjCol = (t: number, c: V2): Scene2 => {
  const R = [[cl(Math.cos(t * DEG)), cl(-Math.sin(t * DEG))], [cl(Math.sin(t * DEG)), cl(Math.cos(t * DEG))]];
  return card([-2.2, -1.6, 2.2, 1.6], { k: 'matrix', at: [-1.6, 1.25], rows: [[R[0]![0]!, R[0]![1]!, c[0]], [R[1]![0]!, R[1]![1]!, c[1]], [0, 0, 1]], cell: 30 });
};
const adjointColumn = defineProbe<{ t: number; p: V2; order: number[] }, number>({
  id: 'rigid.planar-velocity-adjoint/adjoint-column', concept: 'rigid.planar-velocity-adjoint', pattern: 'pick-picture', prompt: 'Pick the planar adjoint of this pose.', difficulty: 2,
  generate: (r) => {
    for (;;) { const p: V2 = [r.int(-3, 3), r.int(-2, 2)]; if (p[0] !== 0 && p[1] !== 0 && Math.abs(p[0]) !== Math.abs(p[1])) return { t: r.pick([0, 90, 180]), p, order: r.shuffle([0, 1, 2, 3]) }; }
  },
  scene: ({ t, p }) => scene2([-4.8, -3.8, 4.8, 3.8], G(1), frame(0, 0, 0, 'fixed', 'O', 0.7), ...cardEls({ t: t * DEG, x: p[0], y: p[1] }, 'fixed', `p = (${p[0]}, ${p[1]})`)),
  widget: ({ t, p, order }) => { const cols: V2[] = [[p[1], -p[0]], [p[0], p[1]], [-p[1], p[0]], [-p[0], -p[1]]]; return { k: 'choice', options: order.map((k) => adjCol(t, cols[k]!)) }; },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ p }) => [truthText([0, -3.3], `(p_y, −p_x) = (${p[1]}, ${-p[0]})`, 18)],
  hints: ({ p }) => [
    [ring(p, 0.5)],
    [note([0, 3.4], 'column: spin about B')],
    [seg(p, [0, 0], 'hint', true, 2), note([0, -3.4], 'velocity it gives O')],
    [nudge([0, 0], mul2(unit2(zx(1, mul2(p, -1))), 1.2), 'O moves')],
  ],
  misconceptions: [{ test: (x, { order }) => order[x] === 2, hint: () => [note([0, -3.4], 'ẑ × (O − p), sign')] }],
});
probes.push(vsOrigin, vbToVs, adjointColumn);

// ═════════════ rigid.frame-invariance ═════════════
// Two vertical screws (ω = ẑ) on the line y = 0; an observer frame slides along x.
const FK = 2, FY = 0.3, FRAIL = 5.4, FY0 = -1.6, FY1 = 4;
type FiI = { a: number; c: number; h1: number; h2: number };
const fiDot = ({ a, c, h1, h2 }: FiI, s: number) => dot(twistOf([0, 0, 1], [a - s, 0, 0], h1), twistOf([0, 0, 1], [c - s, 0, 0], h2));
const fiRec = ({ a, c, h1, h2 }: FiI, s: number) => recip(twistOf([0, 0, 1], [a - s, 0, 0], h1), twistOf([0, 0, 1], [c - s, 0, 0], h2));
const clipF = (y: number) => Math.max(FY0, Math.min(FY1, y));
const fiSamples = (i: FiI) => xsOf(-3 * FK, 3 * FK, 25).map((x) => clipF(FY * fiDot(i, x / FK)));
const dotSketch = defineProbe<FiI, number[]>({
  id: 'rigid.frame-invariance/sketch-dot', concept: 'rigid.frame-invariance', pattern: 'sketch-curve', prompt: 'Observer slides. Sketch the twist dot product.', difficulty: 4,
  generate: (r) => { const [a, c] = r.pick<[number, number]>([[-2, 1], [-1, 2], [-2, 2], [-1, 1]]); return { a, c, h1: r.pick([0, 0.5, 1]), h2: r.pick([0, 1, -1]) }; },
  scene: (i) => scene2([-7.6, -2.2, 7.8, 7.0],
    ...graphAxes(-3 * FK, 3 * FK, FY0, FY1, 'observer s', 'V₁·V₂', [-3, -2, -1, 1, 2, 3], [-4, 4, 8, 12], FK, FY),
    seg([-3 * FK, FRAIL], [3 * FK, FRAIL], 'fixed', true, 1.2), T([6.4, FRAIL + 0.9], 'top view', 13, 'fixed'),
    ...hinge([i.a * FK, FRAIL], 'accent'), T([i.a * FK, FRAIL + 0.6], `h₁ = ${n(i.h1)}`, 14, 'accent'),
    ...hinge([i.c * FK, FRAIL], 'accent'), T([i.c * FK, FRAIL + 0.6], `h₂ = ${n(i.h2)}`, 14, 'accent'),
    frame(-3 * FK, FRAIL, 0, 'given', undefined, 0.7), T([-3 * FK, FRAIL + 0.9], 'observer', 14), A([-3 * FK + 0.9, FRAIL - 0.6], [-3 * FK + 2.3, FRAIL - 0.6], 'fixed')),
  widget: () => ({ k: 'sketch', from: -3 * FK, to: 3 * FK, samples: 25, yMin: FY0, yMax: FY1 }),
  truth: (i) => fiSamples(i),
  reveal: (i) => [{ k: 'curve', f: (x) => clipF(FY * fiDot(i, x / FK)), from: -3 * FK, to: 3 * FK, role: 'truth', width: 3 },
    seg([-3 * FK, FY * fiRec(i, 0)], [3 * FK, FY * fiRec(i, 0)], 'truth', true, 2, 'reciprocal: flat')],
  hints: (i) => [
    [ring([-3 * FK, FRAIL], 0.6), ring([i.a * FK, FRAIL], 0.4), ring([i.c * FK, FRAIL], 0.4)],
    [note([3.5, FY1 - 0.2], 'v depends on s', 14)],
    [mark([i.a * FK, FY * fiDot(i, i.a)], 's = q₁'), mark([i.c * FK, FY * fiDot(i, i.c)], 's = q₂')],
    [note([3.5, FY1 - 0.9], `vᵢ = (0, s − qᵢ, hᵢ)`, 14)],
  ],
  misconceptions: [
    { test: (p) => Math.max(...p) - Math.min(...p) < 0.5, hint: () => [note([-3.5, FY1 - 0.2], 'dot: frame-dependent', 14)] },
    { test: (p, i) => rms(p, fiSamples(i).map((y) => -y)) < 0.6, hint: () => [note([-3.5, FY1 - 0.2], 'far away: big', 14)] },
  ],
});

type FiAx = { p: V3; w: V3 };
const FI_AXES: [FiAx, FiAx][] = [
  [{ p: [0, -0.8, 0.5], w: [1, 0, 0] }, { p: [0.6, 0.8, 1.2], w: [0, 1, 0] }],
  [{ p: [-0.8, 0, 0.6], w: [0, 0, 1] }, { p: [0.4, 0.8, 1.3], w: [1, 0, 0] }],
  [{ p: [0, -0.8, 1.2], w: [1, 0, 0] }, { p: [0.8, 0.4, 0.6], w: [0, 0, 1] }],
];
// Six numbers built from the two twists; the first three survive any change of observer frame, the rest do not.
const FI_OPTS = ['v₁·ω₂ + ω₁·v₂', 'ω₁·ω₂', 'v₁·ω₁', 'v₁·v₂', 'v₁·v₂ + ω₁·ω₂', '|v₁|'];
const FI_KEEP = [true, true, true, false, false, false];
const fiVal = (j: number, a: readonly number[], b: readonly number[]) => {
  const v1 = a.slice(0, 3), w1 = a.slice(3), v2 = b.slice(0, 3), w2 = b.slice(3);
  return cl([dot(v1, w2) + dot(w1, v2), dot(w1, w2), dot(v1, w1), dot(v1, v2), dot(v1, v2) + dot(w1, w2), norm(v1)][j]!);
};
type FwI = { k: number; h1: number; h2: number; turn: number; opts: number[] };
const fwG0 = () => homog(rotZ(0), [-1.6, -1.2, 0]);
const fwG = (turn: number, t: number) => homog(rotZ(turn * DEG * t), [-1.6 + 2.2 * t, -1.2 + 0.6 * t, 0]);
/** Each card's number seen from the observer's start pose and from its end pose. */
const fwVals = ({ k, h1, h2, turn, opts }: FwI) => {
  const [s1, s2] = FI_AXES[k]!, x1 = twistOf(s1.w, s1.p, h1), x2 = twistOf(s2.w, s2.p, h2);
  const seen = (g: Mat) => { const Ad = adjoint(invSE3(g)); return [mulV(Ad, x1), mulV(Ad, x2)] as const; };
  const [a0, b0] = seen(fwG0()), [a1, b1] = seen(fwG(turn, 1));
  return opts.map((j) => [fiVal(j, a0, b0), fiVal(j, a1, b1)] as const);
};
const whichFixed = defineProbe<FwI, number[]>({
  id: 'rigid.frame-invariance/which-fixed', concept: 'rigid.frame-invariance', pattern: 'pick-picture', prompt: 'Which numbers stay fixed as the frame moves?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const yes = r.int(1, 3), opts = r.shuffle([...r.shuffle([0, 1, 2]).slice(0, yes), ...r.shuffle([3, 4, 5]).slice(0, 4 - yes)]);
      const i: FwI = { k: r.int(0, 2), h1: r.pick([0, 0.5, 1]), h2: r.pick([0, 1, -1]), turn: r.pick([60, 90, -60]), opts };
      // Every frame-dependent card must really change for this motion.
      if (fwVals(i).every(([a, b], m) => FI_KEEP[opts[m]!] || Math.abs(a - b) > 0.2)) return i;
    }
  },
  cause: 2,
  scene: ({ k, h1, h2, turn }, t) => {
    const [s1, s2] = FI_AXES[k]!;
    return scene3([floor(5), AX3(s1.p, s1.w, 'accent', 3.6), AX3(s2.p, s2.w, 'accent', 3.6),
      T3(add3(s1.p, sc3(s1.w, 1.5)), `S₁, h = ${n(h1)}`, 'accent'), T3(add3(s2.p, sc3(s2.w, 1.5)), `S₂, h = ${n(h2)}`, 'accent'),
      { k: 'frame3', g: fwG0(), len: 0.7, role: 'fixed', dash: true }, F3(fwG(turn, t), 'given', 'observer', 0.8)],
    { distance: 7, target: [0, 0, 0.8], yaw: -0.9, pitch: 0.45 });
  },
  widget: ({ opts }) => ({ k: 'pick', options: opts.map((j) => card([-3, -1.4, 3, 1.4], T([0, 0], FI_OPTS[j]!, 26))) }),
  truth: ({ opts }) => opts.map((j, m) => (FI_KEEP[j] ? m : -1)).filter((m) => m >= 0),
  // Each card's number before → after the observer moves.
  reveal: (i) => fwVals(i).map(([a, b], m) => T3([-2.4, 0, 2.7 - 0.4 * m], `${String.fromCharCode(65 + m)}: ${n(a)} → ${n(b)}`, FI_KEEP[i.opts[m]!] ? 'truth' : 'given')),
  hints: () => [
    [ring3([0.6, -0.6, 0], 0.4)],
    [note3([0, 0, 2.4], 'v changes, ω turns')],
    [note3([0, 0, 2.0], 'turning keeps angles')],
    [note3([0, 0, 1.6], 'shift: v gains q×ω')],
  ],
  misconceptions: [
    { test: (p, { opts }) => p.some((m) => opts[m] === 4), hint: () => [note3([0, 0, 2.9], 'v·v needs origin')] },
    { test: (p, { opts }) => p.some((m) => opts[m] === 3 || opts[m] === 5), hint: () => [note3([0, 0, 2.9], 'v changes with origin')] },
    { test: (p, { opts }) => opts.some((j, m) => j === 1 && !p.includes(m)), hint: () => [note3([0, 0, 2.9], 'turning keeps ω₁·ω₂')] },
    { test: (p, { opts }) => opts.some((j, m) => j === 2 && !p.includes(m)), hint: () => [note3([0, 0, 2.9], 'v₁·ω₁ is pitch-like')] },
  ],
});

const dotNewFrame = defineProbe<{ q1: V2; q2: V2; h1: number; h2: number; b: V2; tb: number; dA: number; dB: number }, number>({
  id: 'rigid.frame-invariance/dot-in-new-frame', concept: 'rigid.frame-invariance', pattern: 'set-value', prompt: 'Set V₁·V₂ measured in frame B.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const q1: V2 = [r.int(-3, 0), r.int(-2, 2)], q2: V2 = [r.int(1, 3), r.int(-2, 2)], h1 = r.pick([0, 1, -1]), h2 = r.pick([0, 1, 2]), b: V2 = [r.int(-3, 3), r.int(-2, 2)], tb = r.pick([0, 90, -90]);
      const tw = (q: V2, h: number, o: V2) => twistOf([0, 0, 1], [q[0] - o[0], q[1] - o[1], 0], h);
      const dA = dot(tw(q1, h1, [0, 0]), tw(q2, h2, [0, 0])), dB = dot(tw(q1, h1, b), tw(q2, h2, b));
      if (len2(b) < 1.5 || len2(q1) < 1 || len2(q2) < 1 || len2(sub2(b, q1)) < 1 || len2(sub2(b, q2)) < 1 || Math.abs(dB) > 11 || Math.abs(dA) > 14 || dB === dA || dB === 0 || dB === h1 + h2) continue;
      return { q1, q2, h1, h2, b, tb, dA, dB };
    }
  },
  scene: ({ q1, q2, h1, h2, b, tb, dA }) => scene2([-5, -3.6, 5, 3.6], G(1), frame(0, 0, 0, 'given', 'A', 0.7), frame(b[0], b[1], tb * DEG, 'accent', 'B', 0.7),
    ...hinge(q1, 'accent'), T([q1[0], q1[1] + 0.5], `h₁=${n(h1)}`, 14, 'accent'), ...hinge(q2, 'accent'), T([q2[0], q2[1] + 0.5], `h₂=${n(h2)}`, 14, 'accent'),
    T([0, 3.3], `in A: V₁·V₂ = ${n(dA)}`, 18), T([-4.2, 3.3], '⊙ screws ∥ z', 13, 'fixed')),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'slider' }),
  truth: ({ dB }) => dB,
  reveal: ({ q1, q2, b, dB }) => [truthText([0, -3.3], `in B: ${n(dB)}`, 20), seg(b, q1, 'truth', true, 1.5), seg(b, q2, 'truth', true, 1.5)],
  hints: ({ q1, q2, b, tb }) => [
    [ring(b, 0.5)],
    [note([-2.5, -3.3], 'measure from B')],
    [seg(b, q1, 'hint', true, 2, 'r₁'), seg(b, q2, 'hint', true, 2, 'r₂'), note([2.5, -2.7], 'r₁·r₂ + 1 + h₁h₂', 14)],
    [note([2.5, -3.3], `r₁ = (${n(q1[0] - b[0])}, ${n(q1[1] - b[1])})`, 14), ...(tb !== 0 ? [note([-2.5, -2.7], 'B’s turn: no effect', 14)] : [])],
  ],
  misconceptions: [
    { test: (x, { dA }) => x === dA, hint: () => [note([-2.5, 2.7], 'dot: frame-dependent')] },
    { test: (x, { h1, h2 }) => x === h1 + h2, hint: () => [note([-2.5, 2.7], 'that’s the reciprocal')] },
  ],
});
probes.push(dotSketch, whichFixed, dotNewFrame);

// ═════════════ rigid.reciprocal-basis-examples ═════════════
const HCEN: Record<string, V3> = { x: [0, 0, 1], y: [0, 0, 1], z: [0, 0, 1.2] };
const aimHinge = defineProbe<{ ax: 'x' | 'y' | 'z'; P: V3 }, V3>({
  id: 'rigid.reciprocal-basis-examples/aim-at-hinge', concept: 'rigid.reciprocal-basis-examples', pattern: 'place-point', prompt: 'Place Q: line PQ reciprocal to the hinge.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const ax = r.pick<'x' | 'y' | 'z'>(['x', 'y', 'z']), P: V3 = [r.int(-2, 2), r.int(-2, 2), r.pick([0.5, 2, 2.5])], c = HCEN[ax]!, w = UNIT[ax]!;
      const off = sub(P, c), perp = sub(off, scale(w, dot(off, w)));
      if (norm(perp) < 1.2) continue;
      const nn = normalize(cross(w, off));
      if (Math.abs(dot([1.2, -1.2, 1.2], nn)) < 0.4) continue;
      return { ax, P };
    }
  },
  scene: ({ ax, P }) => {
    const c = HCEN[ax]!, w = UNIT[ax]!;
    return scene3([floor(5), F3(I4, 'fixed', 'S', 0.5), AX3(c, w, 'accent', 4.4), { k: 'box3', g: homog(rotZ(0), c), half: sc3([0.12, 0.12, 0.12], 1), role: 'accent', opacity: 0.6 },
      T3(add3(c, sc3(w, 2.0)), 'hinge', 'accent'), P3(P, 'given', 'P', 0.09), T3([P[0], P[1], P[2] + 0.5], 'line from P', 'given')],
    { distance: 7, target: [0, 0, 1], yaw: -0.9, pitch: 0.42 });
  },
  widget: ({ ax, P }) => { const nn = normalize(cross(UNIT[ax]!, sub(P, HCEN[ax]!))); return { k: 'point3', start: add3(P, sc3(nn, 1)), snap: 0.05 }; },
  truth: ({ ax }) => HCEN[ax]!,
  judge: (Q, { ax, P }) => {
    const c = HCEN[ax]!, w = UNIT[ax]!, d = sub(Q, P);
    if (norm(d) < 0.4) return { ok: false, err: 1 };
    // Power of the hinge twist against a unit force along PQ, scaled to Q's distance from the plane of P and the hinge.
    const e = Math.abs(dot(twistOf(w, c, 0), wrenchOf(normalize(d), P, 0))) * norm(d) / norm(sub(sub(P, c), scale(w, dot(sub(P, c), w))));
    return { ok: e <= 0.2, err: e };
  },
  reveal: ({ ax, P }) => { const c = HCEN[ax]!; return [{ k: 'plane3', point: c, normal: a3(normalize(cross(UNIT[ax]!, sub(P, c)))), size: 4, role: 'truth', opacity: 0.2 }, S3(P, c, 'truth', false), T3(add3(c, [0, 0, -0.6]), 'meets the hinge', 'truth')]; },
  hints: ({ ax, P }) => [
    [ring3(HCEN[ax]!, 0.35), ring3(P, 0.25)],
    [note3(add3(HCEN[ax]!, [0, 0, 1.0]), 'meet the hinge')],
    [note3(add3(P, [0, 0, -0.5]), 'or run parallel')],
    [note3(add3(HCEN[ax]!, [0, 0, 1.5]), 'moment arm: zero')],
  ],
  misconceptions: [],
});

type CaMode = 'radial' | 'tilted' | 'vertical' | 'normal' | 'oblique';
const CA_F: Record<CaMode, { a: V3; d: V3 }> = {
  radial: { a: [1.7, 0, 1.2], d: [-1, 0, 0] }, tilted: { a: [1.6, 0, 1.5], d: a3(normalize([-1, 0, -0.6])) }, vertical: { a: [1.5, 0, 1.5], d: [0, 0, -1] },
  normal: { a: [1.6, 0, 1.0], d: [0, 1, 0] }, oblique: { a: [1.6, 0, 1.0], d: a3(normalize([-1, 1, 0])) },
};
const CA_OPTS = ['can’t resist', 'can resist', 'only if harder'];
const caResists = (m: CaMode) => Math.abs(dot(twistOf([0, 0, 1], [0, 0, 0], 0), wrenchOf(CA_F[m].d, CA_F[m].a, 0))) > 1e-9;
const crossesAxis = defineProbe<{ mode: CaMode; order: number[] }, number>({
  id: 'rigid.reciprocal-basis-examples/crosses-axis', concept: 'rigid.reciprocal-basis-examples', pattern: 'pick-picture', prompt: 'Can this push resist the door turning?', difficulty: 2,
  generate: (r) => ({ mode: r.pick<CaMode>(['radial', 'tilted', 'vertical', 'normal', 'oblique', 'radial', 'normal']), order: r.shuffle([0, 1, 2]) }),
  scene: ({ mode }) => {
    const { a, d } = CA_F[mode];
    return scene3([floor(5), AX3([0, 0, 1], [0, 0, 1], 'accent', 3.2), T3([0, 0, 2.5], 'hinge', 'accent'),
      { k: 'box3', g: homog(rotZ(0), [1.1, 0, 1]), half: [1.1, 0.03, 0.8], role: 'fixed', opacity: 0.35 },
      S3(sub3(a, sc3(d, 3)), add3(a, sc3(d, 3)), 'fixed', true), A3(sub3(a, sc3(d, 1.1)), a, 'accent', 'push', 4), P3(a, 'accent')],
    { distance: 6.4, target: [0.7, 0, 0.9], yaw: -1.15, pitch: 0.55 });
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((j) => card([-3, -1.4, 3, 1.4], T([0, 0], CA_OPTS[j]!, 26))) }),
  truth: ({ mode, order }) => order.indexOf(caResists(mode) ? 1 : 0),
  reveal: ({ mode }) => [T3([0.8, 0, 2.6], caResists(mode) ? 'misses the hinge' : 'meets the hinge', 'truth')],
  hints: ({ mode }) => [
    [ring3(CA_F[mode].a, 0.3)],
    [note3([0.8, 0, 2.6], 'follow the line')],
    [note3([0.8, 0, -0.3], 'crossing: no arm')],
    [note3([0.8, 0, 3.0], 'arm about hinge?')],
  ],
  misconceptions: [{ test: (p, { order }) => order[p] === 2, hint: () => [note3([0.8, 0, 3.2], 'size never helps')] }],
});

// Cabinet-projected slider cards: a block on a rail along x.
type SlK = 'fx' | 'fy' | 'fz' | 'fxz' | 'fyz' | 'fxy' | 'cz' | 'cy' | 'cx';
const SL: Record<SlK, [V3, V3][]> = {
  fx: [[[-0.8, 0, 0.45], [1, 0, 0]]], fy: [[[0, -0.5, 0.45], [0, 1, 0]]], fz: [[[0, 0, 0.9], [0, 0, -1]]],
  fxz: [[[-0.8, -0.5, 0.9], a3(normalize([1, 0, -1]))]], fyz: [[[0.3, -0.5, 0.9], a3(normalize([0, 1, -1]))]], fxy: [[[-0.8, -0.5, 0.45], a3(normalize([1, 1, 0]))]],
  cz: [[[-0.5, -0.5, 0.9], [1, 0, 0]], [[0.5, 0.5, 0.9], [-1, 0, 0]]],
  cy: [[[-0.4, -0.5, 0.15], [1, 0, 0]], [[0.4, -0.5, 0.75], [-1, 0, 0]]],
  cx: [[[0.8, -0.4, 0], [0, 0, 1]], [[0.8, 0.4, 0.9], [0, 0, -1]]],
};
const slWrench = (k: SlK) => { let f = [0, 0, 0], tq = [0, 0, 0]; for (const [at, d] of SL[k]) { f = add(f, d); tq = add(tq, cross(at, d)); } return [...f, ...tq]; };
const slLabel = (k: SlK) => {
  const w = slWrench(k);
  if (k[0] === 'f') return k.length === 2 ? `f along ${k[1]}` : `f in ${k.slice(1)}`;
  const ax = [3, 4, 5].reduce((b, j) => (Math.abs(w[j]!) > Math.abs(w[b]!) ? j : b), 3);
  return `couple about ${'xyz'[ax - 3]}`;
};
const slPower = (k: SlK) => dot([1, 0, 0, 0, 0, 0].slice(0, 3), slWrench(k).slice(0, 3)) + dot([0, 0, 0], slWrench(k).slice(3));
const boxPr = (c: V3, h: V3, role: Role = 'fixed'): El2[] => {
  const P = (sx: number, sy: number, sz: number) => pr([c[0] + sx * h[0], c[1] + sy * h[1], c[2] + sz * h[2]]);
  return [poly([P(-1, -1, -1), P(1, -1, -1), P(1, -1, 1), P(-1, -1, 1)], role), poly([P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1)], role), poly([P(1, -1, -1), P(1, 1, -1), P(1, 1, 1), P(1, -1, 1)], role)];
};
const triad = (o: V3): El2[] => (['x', 'y', 'z'] as const).map((a, j) => A(pr(o), pr(add3(o, sc3(UNIT[a]!, j === 1 ? 1.4 : 0.8))), 'fixed', a, 1.5));
const slCard = (k: SlK): Scene2 => card([-3.3, -1.55, 3.5, 1.85], seg(pr([-2.6, 0, 0]), pr([2.6, 0, 0]), 'given', false, 3), ...boxPr([0, 0, 0.45], [0.8, 0.5, 0.45]), ...triad([-2.9, 0, 0.3]),
  ...SL[k].map(([at, d]) => A(pr(sub3(at, sc3(d, 1.1 / Math.max(0.55, len2(sub2(pr(d), [0, 0])))))), pr(at), 'accent', undefined, 3)), T([0.2, -1.25], slLabel(k), 18));
const sliderPick = defineProbe<{ ks: SlK[] }, number[]>({
  id: 'rigid.reciprocal-basis-examples/slider-wrenches', concept: 'rigid.reciprocal-basis-examples', pattern: 'pick-picture', prompt: 'Pick every wrench reciprocal to this slider.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const ks = r.shuffle<SlK>(['fx', 'fy', 'fz', 'fxz', 'fyz', 'fxy', 'cz', 'cy', 'cx']).slice(0, 5), yes = ks.filter((k) => slPower(k) === 0).length;
      if (yes >= 1 && yes <= 4 && ks.some((k) => k[0] === 'c')) return { ks };
    }
  },
  scene: () => scene3([floor(5), F3(homog(rotZ(0), [-2.2, -1.4, 0]), 'fixed', 'S', 0.6), { k: 'box3', g: homog(rotZ(0), [0, 0, 0.05]), half: [2.4, 0.08, 0.05], role: 'given', opacity: 0.8 },
    { k: 'box3', g: homog(rotZ(0), [0, 0, 0.5]), half: [0.6, 0.45, 0.4], role: 'fixed', opacity: 0.4 }, A3([0.8, 0, 0.5], [2.0, 0, 0.5], 'accent', 'slides along x', 4)],
  { distance: 5.4, target: [0, 0, 0.4], yaw: -1.1, pitch: 0.45 }),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(slCard) }),
  truth: ({ ks }) => ks.map((k, i) => (slPower(k) === 0 ? i : -1)).filter((i) => i >= 0),
  reveal: () => [T3([0, 0, 1.6], 'no f along x', 'truth')],
  hints: () => [
    [ring3([1.4, 0, 0.5], 0.4)],
    [note3([0, 0, 1.8], 'work = v · f')],
    [note3([0, 0, 1.4], 'couples: no turning')],
    [note3([0, 0, 1.0], 'check f’s x part')],
  ],
  misconceptions: [
    { test: (p, { ks }) => ks.some((k, i) => k[0] === 'c' && !p.includes(i)), hint: () => [note3([0, 0, 2.2], 'slider cannot turn')] },
    { test: (p, { ks }) => p.some((i) => ks[i] === 'fxz' || ks[i] === 'fxy'), hint: () => [note3([0, 0, 2.2], 'any x part works')] },
  ],
});
// A door on a vertical hinge (the z axis through the origin). A wrench does no work on the hinge's turn exactly when its
// moment about the z axis is 0: couples about x or y, forces that meet the axis or run parallel to it.
type HcK = 'cx' | 'cy' | 'cz' | 'meet' | 'para' | 'tilt' | 'perp';
const HC: Record<HcK, [V3, V3][]> = {
  cx: [[[1.0, -0.6, 0.45], [0, 0, 1]], [[1.0, 0.6, 1.05], [0, 0, -1]]],
  cy: [[[0.5, 0, 0.45], [0, 0, 1]], [[1.5, 0, 1.05], [0, 0, -1]]],
  cz: [[[0.5, 0, 0.8], [0, 1, 0]], [[1.5, 0, 0.8], [0, -1, 0]]],
  meet: [[[1.5, 0, 0.8], [-1, 0, 0]]], para: [[[1.3, 0, 1.5], [0, 0, -1]]], tilt: [[[1.2, 0, 1.2], a3(normalize([-1, 0, -1]))]],
  perp: [[[1.3, 0, 0.8], [0, 1, 0]]],
};
const HC_LAB: Partial<Record<HcK, string>> = { cx: 'couple about x', cy: 'couple about y', cz: 'couple about z' };
/** Moment about the hinge axis (z through the origin) = the work rate when the door turns at 1 rad/s. */
const hcWork = (k: HcK) => HC[k].reduce((s, [at, d]) => s + cross(at, d)[2]!, 0);
const hcCard = (k: HcK): Scene2 => card([-1.9, -0.75, 2.9, 2.05], seg(pr([0, 0, -0.3]), pr([0, 0, 1.9]), 'given', false, 3.5),
  poly([pr([0, 0, 0.1]), pr([1.8, 0, 0.1]), pr([1.8, 0, 1.5]), pr([0, 0, 1.5])], 'fixed'), ...triad([-1.4, 0, 0.1]),
  ...HC[k].map(([at, d]) => A(pr(sub3(at, sc3(d, 0.75))), pr(at), 'accent', undefined, 3)), ...(HC_LAB[k] ? [T([1.0, -0.5], HC_LAB[k]!, 15)] : []));
const hingeCouples = defineProbe<{ ks: HcK[] }, number[]>({
  id: 'rigid.reciprocal-basis-examples/hinge-couples', concept: 'rigid.reciprocal-basis-examples', pattern: 'pick-picture', prompt: 'Pick every wrench reciprocal to this hinge.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const ks = r.shuffle<HcK>(['cx', 'cy', 'cz', 'meet', 'para', 'tilt', 'perp']).slice(0, 5), yes = ks.filter((k) => Math.abs(hcWork(k)) < 1e-9).length;
      if (yes >= 2 && yes <= 4 && ks.filter((k) => k[0] === 'c').length >= 2) return { ks };
    }
  },
  scene: () => scene3([floor(5), F3(homog(rotZ(0), [-1.6, -1.4, 0]), 'fixed', undefined, 0.6), T3([-0.9, -1.4, 0.1], 'x', 'fixed'), T3([-1.6, -0.7, 0.1], 'y', 'fixed'), T3([-1.6, -1.4, 0.75], 'z', 'fixed'),
    AX3([0, 0, 1], [0, 0, 1], 'given', 3.0), T3([0, 0, 2.65], 'hinge (z)', 'given'), { k: 'box3', g: homog(rotZ(0), [0.9, 0, 0.8]), half: [0.9, 0.03, 0.7], role: 'fixed', opacity: 0.35 },
    { k: 'path3', pts: xsOf(0.2, 1.6 * PI, 24).map((a): V3 => [0.45 * Math.cos(a), 0.45 * Math.sin(a), 2.0]), role: 'accent', width: 3 },
    A3([0.45 * Math.cos(1.5 * PI), 0.45 * Math.sin(1.5 * PI), 2.0], [0.45 * Math.cos(1.6 * PI), 0.45 * Math.sin(1.6 * PI), 2.0], 'accent', 'turns', 3)],
  { distance: 7.4, target: [0.6, 0, 1.1], yaw: -1.2, pitch: 0.45 }),
  widget: ({ ks }) => ({ k: 'pick', options: ks.map(hcCard) }),
  truth: ({ ks }) => ks.map((k, i) => (Math.abs(hcWork(k)) < 1e-9 ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ks }) => [T3([1.2, 0, 2.3], ks.map((k, i) => (Math.abs(hcWork(k)) < 1e-9 ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), 'truth'),
    T3([0.9, 0, -0.4], 'five independent ones', 'truth')],
  hints: () => [
    [ring3([0, 0, 1], 0.35)],
    [note3([1.2, 0, 2.4], 'work = ω τ_z')],
    [note3([1.0, 0, -0.5], 'couple: only τ')],
    [note3([1.6, 0, 1.9], 'force: meet or ∥')],
  ],
  misconceptions: [
    { test: (p, { ks }) => p.some((i) => ks[i] === 'cz'), hint: () => [note3([1.2, 0, 2.75], 'couple about z turns it')] },
    { test: (p, { ks }) => ks.some((k, i) => (k === 'cx' || k === 'cy') && !p.includes(i)), hint: () => [note3([1.2, 0, 2.75], 'couple ⟂ axis: no work')] },
    { test: (p, { ks }) => p.some((i) => ks[i] === 'perp'), hint: () => [note3([1.2, 0, 2.75], 'that push misses the axis')] },
  ],
});
probes.push(aimHinge, crossesAxis, sliderPick, hingeCouples);

// ═════════════ rigid.coplanar-parallel-dependent ═════════════
type Hg = { q: V3; w: V3 };
const hgTwist = (h: Hg) => twistOf(h.w, h.q, 0);
const spanOf = (hs: Hg[]) => rank(hs.map(hgTwist));
const hgEls = (hs: Hg[], role: Role = 'accent', L = 2.6): El3[] => hs.flatMap((h, k) => [
  S3(sub3(h.q, sc3(h.w, 0.2)), add3(h.q, sc3(h.w, L)), role, false), { k: 'box3', g: homog(rotZ(0), add3(h.q, sc3(h.w, 0.8))), half: [0.1, 0.1, 0.18], role, opacity: 0.7 } as El3,
  T3(add3(h.q, sc3(h.w, L + 0.15)), `${k + 1}`, role)]);
type SdMode = 'line' | 'tri' | 'tilt';
const spanDim = defineProbe<{ mode: SdMode; hs: Hg[] }, number>({
  id: 'rigid.coplanar-parallel-dependent/span-dim', concept: 'rigid.coplanar-parallel-dependent', pattern: 'count', prompt: 'How many independent twists do these hinges span?', difficulty: 3,
  generate: (r) => {
    const mode = r.pick<SdMode>(['line', 'line', 'tri', 'tilt']), z: V3 = [0, 0, 1];
    if (mode === 'line') {
      const u = r.pick<V2>([[1, 0], [0, 1], [1, 1], [1, -1]]), c: V2 = [r.pick([-0.5, 0, 0.5]), r.pick([-0.5, 0])], ss = r.pick([[-1.5, 0, 1.5], [-1.5, -0.5, 1.5], [-1, 0.5, 1.5]]);
      return { mode, hs: ss.map((s) => ({ q: a3([c[0] + s * u[0] / len2(u) * 1.2, c[1] + s * u[1] / len2(u) * 1.2, 0]), w: z })) };
    }
    const qs: V3[] = r.pick([[[-1.5, -1, 0], [1.5, -1, 0], [0, 1.2, 0]], [[-1.5, 0.5, 0], [0, -1.2, 0], [1.5, 1, 0]], [[-1, -1.5, 0], [1.5, 0, 0], [-1, 1.5, 0]]]);
    if (mode === 'tri') return { mode, hs: qs.map((q) => ({ q, w: z })) };
    const ql: V3[] = [[-1.5, 0, 0], [0, 0, 0], [1.5, 0, 0]];
    return { mode, hs: ql.map((q, k) => ({ q, w: k === 2 ? a3(normalize([0, r.pick([0.5, -0.5]), 1])) : z })) };
  },
  scene: ({ hs }) => scene3([floor(5), ...hgEls(hs), ...hs.map((h) => P3(h.q, 'given')),
    ...hs.map((h, k) => S3(h.q, hs[(k + 1) % 3]!.q, 'fixed', true)), T3([-2, -1.5, 3], 'zero-pitch hinges', 'given')],
  { distance: 9, target: [0, 0, 1.1], yaw: -0.5, pitch: 0.55 }),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ hs }) => spanOf(hs),
  reveal: ({ hs, mode }) => [T3([0, 0, -0.5], `span ${spanOf(hs)}`, 'truth'), ...(mode === 'line' ? [{ k: 'plane3', point: add3(hs[0]!.q, [0, 0, 1.2]), normal: a3(normalize(cross(sub(hs[2]!.q, hs[0]!.q), [0, 0, 1]))), size: 4.5, role: 'truth', opacity: 0.2 } as El3] : [])],
  hints: ({ hs, mode }) => [
    [...hs.map((h) => ring3(h.q, 0.25))],
    [note3([2.6, 0, 2.4], 'coplanar? parallel?')],
    [note3([2.6, 0, 2.0], 'at most 3')],
    mode === 'tilt' ? [S3(hs[2]!.q, add3(hs[2]!.q, [0, 0, 2.6]), 'hint', true), note3(add3(hs[2]!.q, [0.3, 0, -0.5]), 'still parallel?')] : [note3([0, 0, -0.4], 'feet in line?')],
  ],
  misconceptions: [
    { test: (x, { mode }) => mode === 'line' && x === 3, hint: () => [note3([0, 0, -0.9], 'coplanar: one redundant')] },
    { test: (x, { mode }) => mode === 'tilt' && x === 2, hint: () => [note3([0, 0, -0.9], 'hinge 3 not parallel')] },
    { test: (x, { mode }) => mode === 'tri' && x === 2, hint: () => [note3([0, 0, -0.9], 'feet not in line')] },
    { test: (x) => x === 1, hint: () => [note3([0, 0, -0.9], 'distinct axes: distinct')] },
  ],
});

// Three vertical hinges in the plane y = 0; P is the anchor of a zero-pitch line PQ.
const CP_HS: Hg[] = [-1.5, 0, 1.5].map((x) => ({ q: [x, 0, 0], w: [0, 0, 1] }));
const fourthScrew = defineProbe<{ P: V3; inPlane: boolean }, V3>({
  id: 'rigid.coplanar-parallel-dependent/fourth-screw', concept: 'rigid.coplanar-parallel-dependent', pattern: 'place-point', prompt: 'Place Q: line PQ reciprocal to all three.', difficulty: 4,
  generate: (r) => { const inPlane = r.pick([true, false]); return { inPlane, P: [r.pick([-0.8, 0.8, -2.2, 2.2]), inPlane ? 0 : r.pick([-1.4, 1.4]), r.pick([0.8, 1.6])] }; },
  scene: ({ P }) => scene3([floor(5), ...hgEls(CP_HS), { k: 'plane3', point: [0, 0, 1.3], normal: [0, 1, 0], size: 4.6, role: 'fixed', opacity: 0.1 },
    P3(P, 'given', 'P', 0.09), ...(P[1] !== 0 ? [S3(P, [P[0], P[1], 0], 'fixed', true)] : [])],
  { distance: 8.2, target: [0, 0, 1.1], yaw: -0.75, pitch: 0.42 }),
  widget: ({ P, inPlane }) => ({ k: 'point3', start: add3(P, inPlane ? [0.6, -1, 0.4] : [1, 0, 0.4]), snap: 0.05 }),
  truth: ({ P, inPlane }) => (inPlane ? add3(P, [P[0] > 0 ? -1.2 : 1.2, 0, 0.6]) : add3(P, [0, 0, 1])),
  // Judged by distance to the valid set: P in the hinges' plane → any Q in that plane (y = 0); P off it → Q straight
  // above or below P (a line parallel to the hinges).
  judge: (Q, { P, inPlane }) => {
    if (norm(sub(Q, P)) < 0.4) return { ok: false, err: 1 };
    const e = inPlane ? Math.abs(Q[1]) : Math.hypot(Q[0] - P[0], Q[1] - P[1]);
    return { ok: e <= 0.2, err: e };
  },
  reveal: ({ P, inPlane }) => [inPlane ? { k: 'plane3', point: [0, 0, 1.3], normal: [0, 1, 0], size: 4.6, role: 'truth', opacity: 0.25 } : S3([P[0], P[1], 0], [P[0], P[1], 3], 'truth', false),
    T3(add3(P, [0, 0, -0.6]), inPlane ? 'lines in plane' : 'parallel to hinges', 'truth')],
  hints: ({ P, inPlane }) => [
    [ring3(P, 0.3)],
    [note3([0, 0, 3.4], 'meet every hinge')],
    [note3(add3(P, [0, 0, 0.6]), inPlane ? 'P in their plane' : 'P off their plane')],
    [note3([0, 0, 3.0], inPlane ? 'stay in plane' : 'parallel: meets at ∞')],
  ],
  misconceptions: [{ test: (Q, { P, inPlane }) => !inPlane && Math.abs(Q[1]) < 0.2, hint: () => [note3([0, 0, -0.5], 'in-plane Q: misses')] }],
});

type TiMode = 'tilt' | 'tiltIn' | 'shift' | 'slide' | 'lift';
const tiltHinge = (mode: TiMode, t: number): Hg => {
  const a = 30 * DEG * t;
  switch (mode) {
    case 'tilt': return { q: [1.5, 0, 0], w: a3([0, Math.sin(a), Math.cos(a)]) };
    case 'tiltIn': return { q: [1.5, 0, 0], w: a3([Math.sin(a), 0, Math.cos(a)]) };
    case 'shift': return { q: [1.5, 1.2 * t, 0], w: [0, 0, 1] };
    case 'slide': return { q: [1.5 + 1 * t, 0, 0], w: [0, 0, 1] };
    case 'lift': return { q: [1.5, 0, 0.9 * t], w: [0, 0, 1] };
  }
};
const TI_OPTS = ['grows to 3', 'stays 2', 'drops to 1'];
const TI_CAP: Record<TiMode, string> = { tilt: 'hinge 3 tilts', tiltIn: 'hinge 3 tilts', shift: 'hinge 3 shifts', slide: 'hinge 3 slides', lift: 'hinge 3 rises' };
const tiltSpan = defineProbe<{ mode: TiMode; order: number[] }, number>({
  id: 'rigid.coplanar-parallel-dependent/tilt', concept: 'rigid.coplanar-parallel-dependent', pattern: 'pick-picture', prompt: 'Hinge 3 moves. What happens to the span?', difficulty: 3,
  generate: (r) => ({ mode: r.pick<TiMode>(['tilt', 'tiltIn', 'shift', 'slide', 'lift', 'tilt', 'slide']), order: r.shuffle([0, 1, 2]) }),
  cause: 2,
  scene: ({ mode }, t) => {
    const h3 = tiltHinge(mode, t);
    return scene3([floor(5), { k: 'plane3', point: [0, 0, 1.3], normal: [0, 1, 0], size: 4.6, role: 'fixed', opacity: 0.1 }, ...hgEls([CP_HS[0]!, CP_HS[1]!]),
      S3([1.5, 0, -0.2], [1.5, 0, 2.6], 'fixed', true), ...hgEls([h3]).map((e) => (e.k === 'text3' ? { ...e, text: '3' } : e)), T3([-3.3, 0, 1.8], TI_CAP[mode], 'given')],
    { distance: 9.2, target: [0.3, 0, 1.4], yaw: -0.6, pitch: 0.4 });
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((j) => card([-3, -1.4, 3, 1.4], T([0, 0], TI_OPTS[j]!, 26))) }),
  truth: ({ mode, order }) => order.indexOf(spanOf([CP_HS[0]!, CP_HS[1]!, tiltHinge(mode, 1)]) === 3 ? 0 : 1),
  reveal: ({ mode }) => [T3([0, 0, -0.5], `span ${spanOf([CP_HS[0]!, CP_HS[1]!, tiltHinge(mode, 1)])}`, 'truth')],
  hints: ({ mode }) => [
    [ring3(tiltHinge(mode, 1).q, 0.3)],
    [note3([3.0, 0, 2.4], 'coplanar? still parallel?')],
    [note3([0, 0, -0.5], 'span: 2 or 3')],
    [note3([3.0, 0, 2.0], 'both kept: 2')],
  ],
  misconceptions: [{ test: (p, { order }) => order[p] === 2, hint: () => [note3([0, 0, -0.9], 'never below two')] }],
});
probes.push(spanDim, fourthScrew, tiltSpan);

// ═════════════ rigid.hybrid-velocity ═════════════
const HV_VIEW = [-5, -3.6, 5, 3.6] as const;
const linkEls = (j: V2, p: V2, role: Role = 'fixed'): El2[] => {
  const t = Math.atan2(p[1] - j[1], p[0] - j[0]), L = len2(sub2(p, j));
  return [{ k: 'body', pose: { t, x: j[0], y: j[1] }, shape: [[-0.3, -0.25], [L + 0.4, -0.25], [L + 0.4, 0.25], [-0.3, 0.25]], role }];
};
const pdotProbe = defineProbe<{ j: V2; d: V2; w: number }, V2>({
  id: 'rigid.hybrid-velocity/pdot', concept: 'rigid.hybrid-velocity', pattern: 'place-vector', prompt: 'Draw ṗ, the link origin’s velocity.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const j: V2 = [r.int(-3, -1), r.int(-2, 1)], d = r.pick<V2>([[2, 1], [3, 0], [2, -1], [1, 2], [2, 2], [3, 1]]), w = r.pick([1, -1, 1]);
      const p = add2(j, d), tip = add2(p, zx(w, d));
      if (Math.abs(tip[0]) <= 4.5 && Math.abs(tip[1]) <= 3.3 && Math.abs(p[1]) <= 3 && len2(j) >= 1.4) return { j, d, w };
    }
  },
  scene: ({ j, d, w }) => {
    const p = add2(j, d), t = Math.atan2(d[1], d[0]);
    return scene2(HV_VIEW, G(1), frame(0, 0, 0, 'fixed', 'S', 0.7), ...linkEls(j, p), ...hinge(j, 'accent'), ...spin(j, w, 'accent', 0.6, `joint ω = ${w}`),
      frame(p[0], p[1], t, 'given', 'B', 0.7));
  },
  widget: ({ j, d }) => ({ k: 'vector', from: add2(j, d), start: add2(add2(j, d), [0.5, -1]), snap: 0.5 }),
  truth: ({ j, d, w }) => c2(add2(add2(j, d), zx(w, d))),
  reveal: ({ j, d, w }) => [truthArrow(add2(j, d), add2(add2(j, d), zx(w, d)), 'ṗ'), seg(j, add2(j, d), 'truth', true, 1.5)],
  hints: ({ j, d, w }) => [
    [ring(add2(j, d), 0.45)],
    [seg(j, add2(j, d), 'hint', true, 2, 'r'), note([0, -3.3], 'p circles the joint')],
    [nudge(add2(j, d), add2(add2(j, d), mul2(unit2(zx(w, d)), 1)), '⟂ to r')],
    [note([0, 3.3], `|ṗ| = |ω| r = ${n(len2(d))}`)],
  ],
  misconceptions: [
    { test: (v, { j, d, w }) => len2(sub2(v, add2(add2(j, d), zx(-w, d)))) < 0.3, hint: () => [note([0, 3.3], 'check ↺ direction')] },
    { test: (v, { j, d, w }) => len2(sub2(v, add2(add2(j, d), zx(w, mul2(j, -1))))) < 0.3, hint: () => [note([0, 3.3], 'that’s vˢ at S')] },
  ],
});

type HvR = { R: Mat; lab: string };
const HV_RS: HvR[] = [
  { R: rotZ(PI / 2), lab: 'Rot(z, 90°)' }, { R: rotX(PI / 2), lab: 'Rot(x, 90°)' }, { R: rotY(-PI / 2), lab: 'Rot(y, −90°)' },
  { R: rotZ(PI), lab: 'Rot(z, 180°)' }, { R: mul(rotZ(PI / 2), rotX(PI / 2)), lab: 'Rot(z,90°)Rot(x,90°)' },
];
const HV_VB: V3[] = [[1, 0, 1], [0, 1, 1], [1, 1, 0], [1, -1, 0], [1, 0, -1], [0, 1, -1]];
const HP: V3 = [1.1, 0.9, 1.1];
const vbToVh = defineProbe<{ k: number; vb: V3 }, V3>({
  id: 'rigid.hybrid-velocity/vb-to-vh', concept: 'rigid.hybrid-velocity', pattern: 'place-point', prompt: 'Given vᵇ, place the tip of ṗ.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const k = r.int(0, HV_RS.length - 1), vb = r.pick(HV_VB), Rv = mulV(HV_RS[k]!.R, vb);
      if (norm(sub(Rv, vb)) > 0.5 && Rv[2]! + HP[2] >= -0.05 && norm(sub(add(HP, Rv), add(HP, [-0.8, -0.8, 0]))) > 0.5) return { k, vb };
    }
  },
  scene: ({ k, vb }) => {
    const R = HV_RS[k]!.R, g = homog(R, HP);
    return scene3([floor(5), F3(I4, 'fixed', 'S', 0.7), T3([0.9, 0, 0], 'x', 'fixed'), T3([0, 0.9, 0], 'y', 'fixed'), T3([0, 0, 0.9], 'z', 'fixed'),
      { k: 'box3', g, half: [0.3, 0.2, 0.12], role: 'fixed', opacity: 0.35 }, F3(g, 'given', 'B', 0.75),
      ...[0, 1, 2].map((j) => T3(add3(HP, sc3([R[0]![j]!, R[1]![j]!, R[2]![j]!], 0.95)), ['xᵇ', 'yᵇ', 'zᵇ'][j]!, 'given')),
      T3([-1.8, -1.2, 2.2], `vᵇ = ${vstr(vb)}`, 'accent'), T3([-1.8, -1.2, 1.8], HV_RS[k]!.lab, 'fixed')],
    { distance: 6.6, target: [0.6, 0.5, 0.9], yaw: -0.9, pitch: 0.42 });
  },
  widget: () => ({ k: 'point3', start: add3(HP, [-0.8, -0.8, 0]), snap: 0.05 }),
  truth: ({ k, vb }) => add3(HP, mulV(HV_RS[k]!.R, vb)),
  tolerance: 0.25,
  reveal: ({ k, vb }) => [A3(HP, add3(HP, mulV(HV_RS[k]!.R, vb)), 'truth', 'ṗ = R vᵇ', 4)],
  hints: ({ k, vb }) => {
    const R = HV_RS[k]!.R, j = vb.findIndex((x) => x !== 0), col: V3 = [R[0]![j]!, R[1]![j]!, R[2]![j]!];
    return [
      [ring3(HP, 0.3)],
      [note3(add3(HP, [0, 0, 1.3]), 'use B’s axes')],
      [note3(add3(HP, [0, 0, 1.0]), 'ṗ = R vᵇ')],
      [nudge3(HP, add3(HP, sc3(col, vb[j]!)), `${vb[j]} ${['xᵇ', 'yᵇ', 'zᵇ'][j]}`)],
    ];
  },
  misconceptions: [
    { test: (q, { vb }) => norm(sub(q, add(HP, vb))) < 0.25, hint: () => [note3([0, 0, -0.5], 'that ignores R')] },
    { test: (q, { k, vb }) => norm(sub(q, add(HP, mulV(transpose(HV_RS[k]!.R), vb)))) < 0.25, hint: () => [note3([0, 0, -0.5], 'R, not Rᵀ')] },
  ],
});

// Four candidate measuring frames: [origin at body?, body axes?]
const HF_KINDS: [boolean, boolean][] = [[true, false], [true, true], [false, false], [false, true]];
const whichFrame = defineProbe<{ p: V2; t: number; order: number[] }, number>({
  id: 'rigid.hybrid-velocity/which-frame', concept: 'rigid.hybrid-velocity', pattern: 'pick-picture', prompt: 'Which frame measures Vʰ?', difficulty: 2,
  generate: (r) => ({ p: [r.pick([1, 1.5]), r.pick([0.5, 1])], t: r.pick([40, 60, -40]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ p, t }) => scene2([-4.6, -3, 4.6, 3], G(0), frame(-3, -2.2, 0, 'given', 'S', 0.9),
    { k: 'body', pose: { t: t * DEG, x: p[0], y: p[1] }, shape: [[-1.2, -0.6], [1.2, -0.6], [1.2, 0.6], [-1.2, 0.6]], role: 'fixed' }, frame(p[0], p[1], t * DEG, 'given', 'B', 0.8),
    A(p, add2(p, [1.4, 0.9]), 'accent', 'ṗ', 3), ...spin(p, 1, 'accent', 0.45), T([p[0] - 0.75, p[1] - 0.65], 'ωˢ', 16, 'accent')),
  widget: ({ p, t, order }) => ({
    k: 'choice', options: order.map((j) => {
      const [atB, bodyAx] = HF_KINDS[j]!, o: V2 = atB ? p : [-3, -2.2], a = bodyAx ? t * DEG : 0;
      return card([-4.4, -2.9, 3.6, 2.5], frame(-3, -2.2, 0, 'fixed', 'S', 0.7),
        { k: 'body', pose: { t: t * DEG, x: p[0], y: p[1] }, shape: [[-1.2, -0.6], [1.2, -0.6], [1.2, 0.6], [-1.2, 0.6]], role: 'fixed', opacity: 0.6 },
        A(o, add2(o, rot2v([1.5, 0], a)), 'accent', 'x', 4), A(o, add2(o, rot2v([0, 1.5], a)), 'accent', 'y', 4), { k: 'point', at: o, role: 'accent', size: 6 });
    }),
  }),
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ p }) => [A(p, add2(p, [1.4, 0]), 'truth', 'x', 3), A(p, add2(p, [0, 1.4]), 'truth', 'y', 3), truthText([0, -2.7], 'at B, S’s axes', 18)],
  hints: ({ p }) => [
    [ring(p, 0.5), ring([-3, -2.2], 0.5)],
    [note([0, 2.7], 'ṗ: where?')],
    [note([0, -2.1], 'axes: never turn')],
    [note([0, -2.7], 'origin rides B')],
  ],
  misconceptions: [
    { test: (x, { order }) => order[x] === 1, hint: () => [note([1.8, 2.2], 'body axes: Vᵇ', 14)] },
    { test: (x, { order }) => order[x] === 2, hint: () => [note([1.8, 2.2], 'at S: Vˢ', 14)] },
  ],
});
probes.push(pdotProbe, vbToVh, whichFrame);

// ═════════════ rigid.hybrid-frame-dependence ═════════════
type HfMode = 'slideS' | 'turnS' | 'turnB' | 'moveB';
const HFD_OPTS = ['no numbers change', 'ṗ changes', 'ω changes', 'both change'];
const HFD_CAP: Record<HfMode, string> = { slideS: 'S slides', turnS: 'S turns', turnB: 'B turns', moveB: 'B moves' };
const BODY_SH: V2[] = [[-1.4, -0.6], [1.4, -0.6], [1.4, 0.6], [-1.4, 0.6]];
const slideOrTurn = defineProbe<{ mode: HfMode; tb: number; order: number[] }, number>({
  id: 'rigid.hybrid-frame-dependence/slide-or-turn', concept: 'rigid.hybrid-frame-dependence', pattern: 'pick-picture', prompt: 'A frame moves. Do Vʰ’s numbers change?', difficulty: 3,
  generate: (r) => ({ mode: r.pick<HfMode>(['slideS', 'turnS', 'turnB', 'moveB']), tb: r.pick([0, 30, -30]), order: r.shuffle([0, 1, 2, 3]) }),
  cause: 2,
  scene: ({ mode, tb }, t) => {
    const p: V2 = [1, 0.3], s0: V2 = [-3.4, -2.2];
    const sPose = mode === 'slideS' ? { x: s0[0] + 2 * t, y: s0[1] + 0.6 * t, t: 0 } : mode === 'turnS' ? { x: s0[0], y: s0[1], t: 60 * DEG * t } : { x: s0[0], y: s0[1], t: 0 };
    const bPose = mode === 'turnB' ? { x: p[0], y: p[1], t: (tb + 90 * t) * DEG } : mode === 'moveB' ? { x: p[0] + 1.1 * t * Math.cos(tb * DEG), y: p[1] + 1.1 * t * Math.sin(tb * DEG), t: tb * DEG } : { x: p[0], y: p[1], t: tb * DEG };
    return scene2([-4.8, -3.2, 4.8, 3.2], G(0),
      { k: 'body', pose: { t: tb * DEG, x: p[0], y: p[1] }, shape: BODY_SH, role: 'fixed' },
      ...(mode === 'slideS' || mode === 'turnS' ? [frame(s0[0], s0[1], 0, 'fixed', undefined, 0.8)] : [frame(p[0], p[1], tb * DEG, 'fixed', undefined, 0.7)]),
      frame(sPose.x, sPose.y, sPose.t, 'given', 'S', 0.9), frame(bPose.x, bPose.y, bPose.t, 'given', 'B', 0.7),
      A(p, add2(p, [-1.2, 1.3]), 'accent', 'ṗ', 3), ...spin(p, 1, 'accent', 0.45), T([0, 2.8], HFD_CAP[mode], 20));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((j) => card([-3, -1.4, 3, 1.4], T([0, 0], HFD_OPTS[j]!, 26))) }),
  truth: ({ mode, order }) => order.indexOf(mode === 'slideS' || mode === 'turnB' ? 0 : 1),
  reveal: ({ mode }) => [truthText([0, -2.8], mode === 'slideS' ? 'S’s place: ignored' : mode === 'turnB' ? 'B’s axes: ignored' : mode === 'turnS' ? 'S’s axes: matter' : 'B’s origin: matters', 18)],
  hints: ({ mode }) => [
    [mode === 'slideS' || mode === 'turnS' ? ring([-3.4, -2.2], 0.7) : ring([1, 0.3], 0.7)],
    [note([0, -2.2], 'ṗ: origin of B')],
    [note([0, -2.8], 'axes: those of S')],
    [note([-2.5, 2.2], 'planar ω: just ẑ', 14)],
  ],
  misconceptions: [
    { test: (x, { order }) => order[x] === 2 || order[x] === 3, hint: () => [note([2.5, -2.2], 'ω ∥ ẑ always', 14)] },
  ],
});

const moveOrigin = defineProbe<{ p: V2; pd: V2; d: V2; w: number }, V2>({
  id: 'rigid.hybrid-frame-dependence/move-body-origin', concept: 'rigid.hybrid-frame-dependence', pattern: 'place-vector', prompt: 'Origin moves to p′. Draw the new ṗ′.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-3, -1), r.int(-2, 1)], pd: V2 = [r.int(-1, 1), r.int(-1, 1)], d = r.pick<V2>([[2, 0], [2, 1], [1, 1], [2, -1], [0, 2], [1, 2]]), w = r.pick([1, -1]);
      const pp = add2(p, d), v = add2(pd, zx(w, d)), tip = add2(pp, v), tip0 = add2(p, pd);
      if (Math.abs(tip[0]) <= 4.5 && Math.abs(tip[1]) <= 3.3 && Math.abs(pp[1]) <= 3 && len2(v) >= 1 && len2(sub2(v, pd)) > 0.5 && Math.abs(tip0[1]) <= 3.3) return { p, pd, d, w };
    }
  },
  scene: ({ p, pd, d, w }) => {
    const pp = add2(p, d), t = Math.atan2(d[1], d[0]), L = len2(d);
    return scene2([-5, -3.6, 5, 3.6], G(1), frame(-4.2, -3, 0, 'fixed', 'S', 0.6),
      { k: 'body', pose: { t, x: p[0], y: p[1] }, shape: [[-0.7, -0.5], [L + 0.7, -0.5], [L + 0.7, 0.5], [-0.7, 0.5]], role: 'fixed' },
      { k: 'point', at: p, role: 'given', label: 'p' }, { k: 'point', at: pp, role: 'accent', label: 'p′' },
      ...(len2(pd) > 0 ? [A(p, add2(p, pd), 'given', 'ṗ', 3)] : [T([p[0], p[1] - 0.5], 'ṗ = 0', 14)]), ...spin(p, w, 'accent', 0.4, `ω = ${w}`));
  },
  widget: ({ p, d }) => ({ k: 'vector', from: add2(p, d), start: add2(add2(p, d), [0.5, -1]), snap: 0.5 }),
  truth: ({ p, pd, d, w }) => c2(add2(add2(p, d), add2(pd, zx(w, d)))),
  reveal: ({ p, pd, d, w }) => [truthArrow(add2(p, d), add2(add2(p, d), add2(pd, zx(w, d))), 'ṗ′')],
  hints: ({ p, pd, d, w }) => [
    [ring(add2(p, d), 0.45)],
    [A(add2(p, d), add2(add2(p, d), pd), 'hint', 'ṗ copied'), note([0, -3.3], 'plus spin part')],
    [seg(p, add2(p, d), 'hint', true, 2, 'r'), note([0, 3.3], 'ω ẑ × r')],
    [A(add2(add2(p, d), pd), add2(add2(add2(p, d), pd), mul2(unit2(zx(w, d)), 0.8)), 'hint', '⟂ r')],
  ],
  misconceptions: [
    { test: (v, { p, pd, d }) => len2(sub2(v, add2(add2(p, d), pd))) < 0.3, hint: () => [note([0, 3.3], 'p′ also circles p')] },
    { test: (v, { p, pd, d, w }) => len2(sub2(v, add2(add2(p, d), add2(pd, zx(-w, d))))) < 0.3, hint: () => [note([0, 3.3], 'check ↺ direction')] },
  ],
});

// Chaining hybrid velocities: link B (origin p_ab, turned θ, moving with ṗ_ab and spinning ω) carries a slider C at
// p_bc (B's axes); C also slides on B with u = ṗ_bc in B's axes. ṗ_ac = ṗ_ab + ω ẑ × (R p_bc) + R u.
type ChI = { pab: V2; th: number; w: number; pd: V2; pbc: V2; u: V2 };
const chParts = ({ pab, th, w, pd, pbc, u }: ChI) => {
  const rc = c2(rot2v(pbc, th * DEG)), C = add2(pab, rc), lever = zx(w, rc), Ru = c2(rot2v(u, th * DEG));
  return { C, rc, lever, Ru, v: c2(add2(add2(pd, lever), Ru)) };
};
const chain = defineProbe<ChI, V2>({
  id: 'rigid.hybrid-frame-dependence/chain', concept: 'rigid.hybrid-frame-dependence', pattern: 'place-vector', prompt: 'Draw ṗ_ac, the velocity of C’s origin.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const pab: V2 = [r.int(-3, 0), r.int(-2, 1)], th = r.pick([90, -90, 180]), w = r.pick([1, -1]), pd = r.pick<V2>([[1, 0], [0, 1], [-1, 0], [1, 1], [0, -1]]);
      const pbc = r.pick<V2>([[2, 0], [2, 1], [1, 1], [2, -1], [1, -1]]), u = r.pick<V2>([[1, 0], [-1, 0], [0, 1], [1, 1]]), i = { pab, th, w, pd, pbc, u };
      const { C, v, lever, Ru } = chParts(i), tip = add2(C, v);
      // The three parts drawn from C in the hints must not lie on top of each other.
      if ([sub2(pd, lever), sub2(pd, Ru), sub2(lever, Ru)].some((d) => len2(d) < 0.6)) continue;
      // Every corner of the revealed chain stays in view and clear of the given text at the top right.
      const a = add2(C, pd), b = add2(a, lever);
      if ([C, a, b, tip].some((q) => Math.abs(q[1]) > 3 || (q[0] > 1.6 && q[1] > 2.2))) continue;
      if (len2(v) < 1 || [C, tip, add2(pab, pd)].some((q) => Math.abs(q[0]) > 4.5 || Math.abs(q[1]) > 3.2) || C[1] < -2.4 || len2(sub2(C, [-4.2, -3])) < 1.5) continue;
      return i;
    }
  },
  scene: (i) => {
    const { pab, th, w, pd, u } = i, { C } = chParts(i);
    return scene2(HV_VIEW, G(1), frame(-4.2, -3, 0, 'fixed', 'A', 0.6), ...linkEls(pab, C), frame(pab[0], pab[1], th * DEG, 'given', 'B', 0.8),
      A(pab, add2(pab, pd), 'accent', 'ṗ_ab', 3), ...spin(pab, w, 'accent', 0.5, `ω_ab = ${w}`),
      { k: 'body', pose: { t: th * DEG, x: C[0], y: C[1] }, shape: [[-0.35, -0.3], [0.35, -0.3], [0.35, 0.3], [-0.35, 0.3]], role: 'given', opacity: 0.5 },
      { k: 'point', at: C, role: 'given', size: 5, label: 'C' },
      T([3.3, 3.25], `ṗ_bc = (${n(u[0])}, ${n(u[1])})`, 16, 'accent'), T([3.3, 2.65], 'in B’s axes', 14));
  },
  widget: (i) => { const { C } = chParts(i); return { k: 'vector', from: C, start: add2(C, [-0.5, C[1] < 0 ? 1 : -1]), snap: 0.5 }; },
  truth: (i) => { const { C, v } = chParts(i); return c2(add2(C, v)); },
  reveal: (i) => {
    const { pd } = i, { C, lever, Ru, v } = chParts(i), a = add2(C, pd), b = add2(a, lever);
    return [A(C, a, 'truth', 'ṗ_ab', 2), A(a, b, 'truth', 'ω × r', 2), A(b, add2(b, Ru), 'truth', 'R u', 2), truthArrow(C, add2(C, v), 'ṗ_ac')];
  },
  hints: (i) => {
    const { pab, pd, w } = i, { C, lever, Ru } = chParts(i);
    return [
      [ring(C, 0.5)],
      [A(C, add2(C, pd), 'hint', 'ṗ_ab copied'), note([-3.3, 3.25], 'add three parts')],
      [seg(pab, C, 'hint', true, 2, 'r'), A(C, add2(C, lever), 'hint', w > 0 ? 'ω × r ↺' : 'ω × r ↻')],
      [A(C, add2(C, Ru), 'hint', 'u turned')],
    ];
  },
  misconceptions: [
    { test: (q, i) => { const { C, v, Ru } = chParts(i); return len2(sub2(q, add2(add2(C, sub2(v, Ru)), i.u))) < 0.3; }, hint: () => [note([0, 3.35], 'turn u by B’s angle')] },
    { test: (q, i) => { const { C, v, lever } = chParts(i); return len2(sub2(q, add2(C, sub2(v, lever)))) < 0.3; }, hint: () => [note([0, 3.35], 'B’s spin swings C')] },
    { test: (q, i) => { const { C, v, lever } = chParts(i); return len2(sub2(q, add2(C, sub2(v, mul2(lever, 2))))) < 0.3; }, hint: () => [note([0, 3.35], 'check ↺ direction')] },
  ],
});

type HwI = { r: V3; f: V3; k: number };
const HW_P: V3 = [-0.4, -0.3, 0.8];
const HW_R: Mat[] = [rotZ(PI / 2), rotZ(-PI / 2), rotX(PI / 2), mul(rotZ(PI / 2), rotY(PI / 2))];
const hybridWrench = defineProbe<HwI, V3>({
  id: 'rigid.hybrid-frame-dependence/hybrid-wrench', concept: 'rigid.hybrid-frame-dependence', pattern: 'place-point', prompt: 'Place the tip of τ about B, S-axes.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const rr = r.pick<V3>([[1, 0, 0], [0, 1, 0], [1, 0, 0.5], [1, 1, 0], [0, 0, 0.6]]), f = r.pick<V3>([[0, 1, 0], [0, 0, 1], [0, 0, -1], [1, 0, 0], [0, -1, 0]]), k = r.int(0, HW_R.length - 1);
      const tq = cross(rr, f), tip = add(HW_P, tq);
      if (norm(tq) >= 0.9 && tip[2]! >= -0.05 && norm(sub(tip, add(HW_P, [0.9, -0.9, 0.4]))) > 0.6 && norm(sub(mulV(transpose(HW_R[k]!), tq), tq)) > 0.5) return { r: rr, f, k };
    }
  },
  scene: ({ r, f, k }) => {
    const a = add3(HW_P, r), g = homog(HW_R[k]!, HW_P);
    return scene3([floor(5), F3(I4, 'fixed', 'S', 0.7), T3([0.9, 0, 0], 'x', 'fixed'), T3([0, 0.9, 0], 'y', 'fixed'), T3([0, 0, 0.9], 'z', 'fixed'),
      { k: 'box3', g: homog(rotZ(0), add3(HW_P, sc3(r, 0.5))), half: [0.75, 0.6, 0.3], role: 'fixed', opacity: 0.25 }, F3(g, 'given', 'B', 0.45),
      S3(HW_P, a, 'fixed', true), P3(a, 'given', 'a'), A3(a, add3(a, f), 'accent', 'f', 4),
      T3([-1.6, -1.6, 2.4], `a − p = ${vstr(r)}`, 'given'), T3([-1.6, -1.6, 2.0], `f = ${vstr(f)}`, 'accent')],
    { distance: 7, target: [0, 0, 0.9], yaw: -0.9, pitch: 0.42 });
  },
  widget: () => ({ k: 'point3', start: add3(HW_P, [0.9, -0.9, 0.4]), snap: 0.05 }),
  truth: ({ r, f }) => add3(HW_P, cross(r, f)),
  tolerance: 0.25,
  // B's axes are drawn short (0.45) so the revealed τ (length ≥ 0.9) always reaches past them, even when it runs along one.
  reveal: ({ r, f }) => [A3(HW_P, add3(HW_P, cross(r, f)), 'truth', undefined, 5), T3(add3(add3(HW_P, cross(r, f)), [0.25, 0.25, 0.2]), 'τ = r × f', 'truth')],
  hints: ({ r, f }) => [
    [ring3(HW_P, 0.3)],
    [note3([0, 0, 2.1], 'τ = (a − p) × f')],
    [note3(add3(HW_P, [0, 0, -0.5]), 'S’s axes, B’s origin')],
    [nudge3(HW_P, add3(HW_P, f), 'f moved to B'), note3([1.4, 1.0, 1.9], 'right-hand rule')],
  ],
  misconceptions: [
    { test: (q, { r, f }) => norm(sub(q, add(HW_P, cross(f, r)))) < 0.25, hint: () => [note3([0, 0, -0.6], 'order: r then f')] },
    { test: (q, { r, f, k }) => norm(sub(q, add(HW_P, mulV(transpose(HW_R[k]!), cross(r, f))))) < 0.25, hint: () => [note3([0, 0, -0.6], 'not B’s axes')] },
  ],
});

// The hybrid wrench of one push: f and its moment τ about B's origin, in S's axes. Planar, so τ is one number (∥ ẑ).
type HwcMode = 'slideS' | 'turnS' | 'turnB' | 'moveB';
const HWC_OPTS = ['nothing changes', 'only τ changes', 'only f changes', 'both change'];
const HWC_TRUTH: Record<HwcMode, number> = { slideS: 0, turnB: 0, moveB: 1, turnS: 2 };
const HWC_F: V2 = [-0.5, 1.4];
/** Where B's origin moves (in B's own axes: back and down), so the lever to the push visibly turns. */
const mvB = (tb: number) => rot2v([-0.7, -1.0], tb * DEG);
const hwcPoses = (mode: HwcMode, tb: number, t: number) => {
  const p: V2 = [0.6, -0.2], s0: V2 = [-3.4, -2.2];
  const sPose = mode === 'slideS' ? { x: s0[0] + 2 * t, y: s0[1] + 0.6 * t, t: 0 } : mode === 'turnS' ? { x: s0[0], y: s0[1], t: 60 * DEG * t } : { x: s0[0], y: s0[1], t: 0 };
  const bPose = mode === 'turnB' ? { x: p[0], y: p[1], t: (tb + 90 * t) * DEG } : mode === 'moveB' ? { x: p[0] + t * mvB(tb)[0], y: p[1] + t * mvB(tb)[1], t: tb * DEG } : { x: p[0], y: p[1], t: tb * DEG };
  return { p, s0, sPose, bPose, a: add2(p, rot2v([1.4, 0.2], tb * DEG)) };
};
const wrenchWhich = defineProbe<{ mode: HwcMode; tb: number; order: number[] }, number>({
  id: 'rigid.hybrid-frame-dependence/wrench-which-changes', concept: 'rigid.hybrid-frame-dependence', pattern: 'pick-picture', prompt: 'A frame moves. Do Fʰ’s numbers change?', difficulty: 3,
  generate: (r) => ({ mode: r.pick<HwcMode>(['slideS', 'turnS', 'turnB', 'moveB', 'moveB']), tb: r.pick([0, 30, -30]), order: r.shuffle([0, 1, 2, 3]) }),
  cause: 2,
  scene: ({ mode, tb }, t) => {
    const { p, s0, sPose, bPose, a } = hwcPoses(mode, tb, t);
    return scene2([-4.8, -3.2, 4.8, 3.2], G(0),
      { k: 'body', pose: { t: tb * DEG, x: p[0], y: p[1] }, shape: BODY_SH, role: 'fixed' },
      ...(mode === 'slideS' || mode === 'turnS' ? [frame(s0[0], s0[1], 0, 'fixed', undefined, 0.8)] : [frame(p[0], p[1], tb * DEG, 'fixed', undefined, 0.7)]),
      frame(sPose.x, sPose.y, sPose.t, 'given', 'S', 0.9), frame(bPose.x, bPose.y, bPose.t, 'given', 'B', 0.7),
      force(sub2(a, HWC_F), HWC_F, 'accent', 'push f'), { k: 'point', at: a, role: 'given' },
      T([0, 2.8], HFD_CAP[mode], 20), T([-2.6, 2.1], 'Fʰ = (f, τ)', 15));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((j) => card([-3, -1.4, 3, 1.4], T([0, 0], HWC_OPTS[j]!, 26))) }),
  truth: ({ mode, order }) => order.indexOf(HWC_TRUTH[mode]),
  reveal: ({ mode, tb }) => {
    const { p, bPose, a } = hwcPoses(mode, tb, 1), b1: V2 = [bPose.x, bPose.y];
    return [truthText([0, -2.8], mode === 'slideS' ? 'S’s place: ignored' : mode === 'turnB' ? 'B’s axes: ignored' : mode === 'turnS' ? 'f turns, τ ∥ ẑ' : 'new lever, new τ', 18),
      ...(mode === 'moveB' ? [A(p, a, 'truth', undefined, 2), A(b1, a, 'truth', undefined, 2), T(add2(mul2(add2(b1, a), 0.5), [0.3, -0.45]), 'new lever', 14, 'truth')] : [])];
  },
  hints: ({ mode, tb }) => {
    const { p, s0, bPose, a } = hwcPoses(mode, tb, 1);
    return [
      [mode === 'slideS' || mode === 'turnS' ? ring(s0, 0.7) : ring(p, 0.7)],
      [note([0, -2.2], 'τ about B’s origin')],
      [note([0, -2.8], 'axes: those of S')],
      mode === 'moveB' ? [seg([bPose.x, bPose.y], a, 'hint', true, 2), seg(p, a, 'hint', true, 1.5), note(add2(mul2(add2([bPose.x, bPose.y], a), 0.5), [0.3, -0.45]), 'lever', 14)]
        : mode === 'turnS' ? [note([2.6, 2.1], 'τ ∥ ẑ: turn-proof', 14)]
          : [note([2.6, 2.1], mode === 'slideS' ? 'S’s place: unused' : 'B’s axes: unused', 14)],
    ];
  },
  misconceptions: [
    { test: (x, { mode, order }) => mode === 'moveB' && (order[x] === 2 || order[x] === 3), hint: () => [note([2.5, -2.2], 'f just slides', 14)] },
    { test: (x, { mode, order }) => mode === 'moveB' && order[x] === 0, hint: () => [note([2.5, -2.2], 'lever to push changed', 14)] },
    { test: (x, { mode, order }) => mode === 'turnS' && (order[x] === 1 || order[x] === 3), hint: () => [note([2.5, -2.2], 'τ ∥ ẑ: turning keeps it', 14)] },
    { test: (x, { mode, order }) => (mode === 'slideS' || mode === 'turnB') && order[x] !== 0, hint: () => [note([2.5, -2.2], 'that frame part is unused', 14)] },
  ],
});
probes.push(slideOrTurn, moveOrigin, chain, hybridWrench, wrenchWhich);
