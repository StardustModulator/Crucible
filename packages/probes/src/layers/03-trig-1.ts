// Trigonometry, part 1: radians → unit circle → sine/cosine → tangent → inverse angles →
// sums, waves, polar form, e^(iθ), the half-angle line and the globe.
// Every probe is a picture on (or around) the unit circle; truths come from @crucible/math.
import {
  defineProbe, scene2, scene3, ring, nudge, bracket, note, mark, ring3, nudge3, note3,
  truthPoint, truthText, snapTo, n, PI, DEG, shuffled,
  type El2, type El3, type V2, type V3, type Role, type Scene2,
} from '../kit.ts';
import { wrap, angleDiff, dist, norm, polar } from '@crucible/math';

// ───────────── helpers ─────────────
/** Point at angle t (radians) on a circle of radius r around c. */
const P = (t: number, r = 1, c: V2 = [0, 0]): V2 => [c[0] + r * Math.cos(t), c[1] + r * Math.sin(t)];
/** Degrees label: 135°, −45°. */
const dg = (d: number) => `${d < 0 ? '−' : ''}${Math.abs(Math.round(d))}°`;
const gcd = (a: number, b: number): number => (b === 0 ? Math.abs(a) : gcd(b, a % b));
/** k·π/d as a label: π/3, −3π/4, 2π. */
function piLabel(k: number, d: number): string {
  if (k === 0) return '0';
  const g = gcd(Math.abs(k), d), kk = Math.abs(k) / g, dd = d / g;
  return `${k < 0 ? '−' : ''}${kk === 1 ? '' : kk}π${dd === 1 ? '' : `/${dd}`}`;
}
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false, label?: string): El2 =>
  ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}), ...(label ? { label } : {}) });
const hseg = (a: V2, b: V2, dash = false, label?: string): El2 => seg(a, b, 'hint', 3, dash, label);
const txt = (at: V2, text: string, role: Role = 'given', size = 18): El2 => ({ k: 'text', at, text, role, size });
const wedge = (a0: number, a1: number, r: number, role: Role, label?: string, c: V2 = [0, 0]): El2 =>
  ({ k: 'arc', c, r, a0, a1, wedge: true, role, ...(label ? { label } : {}) });
const arcEl = (a0: number, a1: number, r: number, role: Role, label?: string, c: V2 = [0, 0]): El2 =>
  ({ k: 'arc', c, r, a0, a1, role, ...(label ? { label } : {}) });
const circ = (r: number, role: Role = 'fixed', c: V2 = [0, 0], dash = false): El2 => ({ k: 'circle', c, r, role, ...(dash ? { dash } : {}) });
const pt = (at: V2, role: Role = 'given', label?: string, size = 7): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const GRID: El2 = { k: 'grid', step: 0.5, role: 'fixed' };
const UC_VIEW = [-1.8, -1.45, 1.8, 1.45] as const;
/** Small fixed labels on the unit circle's axis crossings. */
/** `signed`: the atan2 range (−180°, 180°], so the bottom reads −90° and the left ±180°. */
const ucMarks = (deg = true, signed = false): El2[] => [
  { k: 'text', at: [1.32, -0.13], text: deg ? '0°' : '0', role: 'fixed', size: 13 },
  { k: 'text', at: [0.2, 1.24], text: deg ? '90°' : 'π/2', role: 'fixed', size: 13 },
  { k: 'text', at: [signed ? -1.42 : -1.36, -0.13], text: signed ? '±180°' : deg ? '180°' : 'π', role: 'fixed', size: 13 },
  { k: 'text', at: [0.25, -1.24], text: signed ? '−90°' : deg ? '270°' : '3π/2', role: 'fixed', size: 13 },
];
/** A counter-clockwise (dir = 1) or clockwise (dir = −1) curved hint arrow around the origin. */
const turnHint = (from: number, dir: 1 | -1, r = 1.25, span = 0.8): El2[] => {
  const to = from + dir * span;
  return [arcEl(Math.min(from, to - dir * 0.12), Math.max(from, to - dir * 0.12), r, 'hint'), nudge(P(to - dir * 0.14, r), P(to, r))];
};
const rmsOf = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const nearAng = (p: number, t: number, tol = 10 * DEG) => angleDiff(p, t) < tol;
const sph = (rho: number, u: number, v: number): V3 => [rho * Math.cos(u) * Math.cos(v), rho * Math.cos(u) * Math.sin(v), rho * Math.sin(u)];
const range = (a: number, b: number, step: number) => Array.from({ length: Math.round((b - a) / step) + 1 }, (_, k) => a + k * step);

// ═════════════ trig.radians ═════════════
/** Walk a rope of length s around the unit circle: what angle is swept? */
const radWalk = defineProbe<{ s: number }, number>({
  id: 'trig.radians/walk-arc', concept: 'trig.radians', pattern: 'set-angle', prompt: 'Wrap the rope: where does it end?', difficulty: 2,
  generate: (r) => ({ s: r.pick([1, 1.5, 2, 2.5, 3, 3.5, 4, 4.5, 5]) }),
  scene: ({ s }) => scene2([-2.9, -2.25, 2.9, 1.55],
    circ(1), seg([0, 0], [1, 0], 'fixed', 2, false, 'r = 1'),
    pt([1, 0], 'given'), txt([1.35, -0.28], 'start', 'given', 15),
    seg([-s / 2, -1.72], [s / 2, -1.72], 'accent', 5),
    ...range(0, Math.floor(s), 1).map((k) => seg([-s / 2 + k, -1.6], [-s / 2 + k, -1.84], 'accent', 2)),
    txt([0, -2.05], `rope = ${n(s)}`, 'accent', 16), txt([-s / 2 + 0.5, -1.45], '1', 'accent', 14),
    { k: 'text', at: [-1.45, 1.2], text: 'walk ↺', role: 'given', size: 16 }),
  widget: () => ({ k: 'angle', center: [0, 0], radius: 1, start: 0 }),
  truth: ({ s }) => wrap(s),
  reveal: ({ s }) => [
    arcEl(0, s, 1, 'truth', `${n(s)} rad`), { k: 'arrow', from: [0, 0], to: P(s), role: 'truth', width: 3 }, truthPoint(P(s)),
    // the rope's unit marks carried onto the circle: each one is one radius of arc
    ...range(1, Math.floor(s), 1).map((k) => seg(P(k, 0.9), P(k, 1.1), 'truth', 3)), truthText(P(0.5, 1.2), '1', 15),
  ],
  hints: ({ s }) => [
    [ring([1, 0], 0.22)],
    [...turnHint(0.05, 1, 1.25, 0.9), note([1.95, 0.75], 'counter-clockwise', 14)],
    [wedge(s - 0.5, s + 0.5, 1.05, 'hint')],
    [arcEl(0, 1, 1, 'hint'), wedge(0, 1, 0.25, 'hint'), mark(P(1)), note(P(0.5, 0.62), '1 rad', 14), note([0, -0.4], `${n(s)} of these`, 14)],
  ],
  misconceptions: [
    { test: (p, { s }) => nearAng(p, -s) && !nearAng(s, -s), hint: () => [...turnHint(0.05, 1, 1.25, 0.9), note([1.95, 0.75], 'counter-clockwise', 14)] },
    { test: (p, { s }) => nearAng(p, (s * PI) / 2), hint: () => [arcEl(0, 1, 1, 'hint'), note(P(0.5, 0.62), '1 rad ≈ 57°', 14)] },
    { test: (p, { s }) => nearAng(p, s * DEG, 4 * DEG), hint: () => [note([0, 0.35], 'radians, not degrees', 14)] },
  ],
});

/** Unroll a turn onto the number line: how many radians? */
const radLine = defineProbe<{ d: number }, number>({
  id: 'trig.radians/unroll', concept: 'trig.radians', pattern: 'set-value', prompt: 'How many radians is this turn?', difficulty: 2,
  generate: (r) => ({ d: r.pick([30, 45, 60, 90, 120, 135, 150, 210, 225, 240, 270, 300, 315, 330]) }),
  scene: ({ d }) => {
    const C: V2 = [3.3, 2.4];
    return scene2([-0.6, -1.0, 7.6, 3.85],
      { k: 'numberline', from: 0, to: 7, step: 0.5, role: 'fixed' },
      seg([PI, -0.15], [PI, 0.3], 'fixed', 2), txt([PI, 0.55], 'π', 'fixed', 16),
      seg([2 * PI, -0.15], [2 * PI, 0.3], 'fixed', 2), txt([2 * PI, 0.55], '2π', 'fixed', 16),
      circ(1, 'fixed', C), wedge(0, d * DEG, 1, 'accent', undefined, C), pt(C, 'given', undefined, 4),
      txt([C[0] + 2.2, C[1] + 0.2], `turn ${d}°`, 'accent', 20), txt([C[0] + 2.2, C[1] - 0.45], 'radius 1', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: 0, max: 7, step: 0.01, start: 0, display: 'numberline' }),
  truth: ({ d }) => d * DEG,
  tolerance: 0.06,
  reveal: ({ d }) => [arcEl(0, d * DEG, 1, 'truth', undefined, [3.3, 2.4]), { k: 'interval', a: 0, b: d * DEG, y: 0.3, role: 'truth' }, truthPoint([d * DEG, 0], n(d * DEG, 2))],
  hints: ({ d }) => {
    const q = Math.floor(d / 90), lo = d % 90 === 0 ? d * DEG - PI / 4 : (q * PI) / 2, hi = d % 90 === 0 ? d * DEG + PI / 4 : ((q + 1) * PI) / 2;
    return [
      [arcEl(0, d * DEG, 1, 'hint', undefined, [3.3, 2.4])],
      [mark([PI, 0]), note([PI, 1.05], '180° = π', 14), nudge([PI, -0.6], [PI + (d < 180 ? -1.1 : 1.1), -0.6], d < 180 ? 'less' : 'more')],
      [bracket(lo, hi)],
      [note([5.5, 1.3], `${d}/180 × π`, 16)],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => Math.abs(p - d / 180) < 0.06, hint: () => [note([5.5, 1.3], 'times π', 16)] },
    { test: (p, { d }) => Math.abs(p - d / 90) < 0.06, hint: () => [mark([PI / 2, 0]), note([PI / 2, 1.05], '90° = π/2', 14)] },
  ],
});

// ═════════════ trig.unit-circle ═════════════
const UC_DEGS = [30, 45, 60, 90, 120, 135, 150, 180, 210, 225, 240, 270, 300, 315, 330] as const;

/** Given θ in degrees, place the point on the unit circle. */
const ucPlace = defineProbe<{ d: number }, V2>({
  id: 'trig.unit-circle/place-degrees', concept: 'trig.unit-circle', pattern: 'place-point', prompt: 'Place the point at angle θ.', difficulty: 1,
  generate: (r) => ({ d: r.pick(UC_DEGS) }),
  scene: ({ d }) => scene2(UC_VIEW, GRID, circ(1), ...ucMarks(), pt([0, 0], 'given', undefined, 4), txt([-1.3, 1.25], `θ = ${d}°`, 'accent', 20)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  truth: ({ d }) => P(d * DEG),
  reveal: ({ d }) => [{ k: 'arrow', from: [0, 0], to: P(d * DEG), role: 'truth', width: 3 }, wedge(0, d * DEG, 0.3, 'truth'), truthPoint(P(d * DEG), `${d}°`)],
  hints: ({ d }) => {
    const q = Math.ceil(d / 90) * 90 - 90;
    return [
      [ring([1, 0], 0.2)],
      [...turnHint(0.05, 1), note([1.45, 0.95], '↺', 22)],
      [wedge((d - 20) * DEG, (d + 20) * DEG, 1.1, 'hint')],
      q > 0
        ? [hseg([0, 0], P(q * DEG), true), wedge(0, q * DEG, 0.35, 'hint'), note([-1.3, 0.85], `${q}° + ${d - q}°`, 15)]
        : d === 90 ? [wedge(0, PI / 4, 0.35, 'hint'), note([-1.3, 0.85], 'quarter turn', 15)] : [hseg([0, 0], P(PI / 4, 1.3), true), note([-1.3, 0.85], '45° line', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => d % 180 !== 0 && dist(p, [Math.cos(d * DEG), -Math.sin(d * DEG)]) < 0.2, hint: () => [...turnHint(0.05, 1), note([1.45, 0.95], 'counter-clockwise', 14)] },
    { test: (p, { d }) => nearAng(Math.atan2(p[1], p[0]), d * DEG) && Math.abs(norm(p) - 1) > 0.2, hint: () => [circ(1, 'hint'), note([-1.3, 0.85], 'radius is 1', 15)] },
    { test: (p, { d }) => d !== 45 && d !== 225 && dist(p, [Math.sin(d * DEG), Math.cos(d * DEG)]) < 0.2, hint: () => [ring([1, 0], 0.2), note([1.3, 0.3], '0° is here', 14)] },
  ],
});

/** Radians beyond one turn or below zero: where does the ray point? */
const UC_RAD: readonly [number, number][] = [[-1, 2], [-1, 4], [-3, 4], [-2, 3], [-5, 6], [-1, 1], [-4, 3], [9, 4], [5, 2], [7, 3], [13, 6], [3, 1], [11, 4]];
const ucWrap = defineProbe<{ k: number; d: number }, number>({
  id: 'trig.unit-circle/wrap-radians', concept: 'trig.unit-circle', pattern: 'set-angle', prompt: 'Turn the ray to θ.', difficulty: 2,
  generate: (r) => { const [k, d] = r.pick(UC_RAD); return { k, d }; },
  scene: ({ k, d }) => scene2(UC_VIEW, GRID, circ(1), ...ucMarks(false), txt([-1.3, 1.25], `θ = ${piLabel(k, d)}`, 'accent', 20)),
  widget: () => ({ k: 'angle', center: [0, 0], radius: 1, start: 0 }),
  truth: ({ k, d }) => wrap((k * PI) / d),
  reveal: ({ k, d }) => {
    const th = (k * PI) / d;
    return [
      { k: 'param', f: (s) => P(th * s, 0.3 + 0.25 * s), from: 0, to: 1, role: 'truth', width: 2.5 },
      { k: 'arrow', from: [0, 0], to: P(th), role: 'truth', width: 3 }, truthPoint(P(th), piLabel(k, d)),
    ];
  },
  hints: ({ k, d }) => {
    const th = (k * PI) / d, neg = th < 0;
    return [
      [ring([1, 0], 0.2)],
      neg ? [...turnHint(-0.05, -1), note([1.35, -0.95], 'minus: clockwise', 14)] : [circ(0.4, 'hint'), note([-1.25, 0.85], '2π = full turn', 14)],
      [wedge(wrap(th) - 25 * DEG, wrap(th) + 25 * DEG, 1.1, 'hint')],
      neg
        ? [1, 2, 3].map((j) => hseg([0, 0], P((-j * PI) / 2, 1.2), true)).concat([note([-1.3, 0.85], 'quarter = π/2', 14)])
        : [note([1.2, -1.2], `${piLabel(k, d)} − 2π`, 15), hseg([0, 0], [1.2, 0], true)],
    ];
  },
  misconceptions: [
    { test: (p, { k, d }) => k < 0 && nearAng(p, (-k * PI) / d), hint: () => [...turnHint(-0.05, -1), note([1.35, -0.95], 'minus: clockwise', 14)] },
    { test: (p, { k, d }) => k > 2 * d && nearAng(p, 0), hint: () => [circ(0.4, 'hint'), note([-1.25, 0.85], 'keep turning', 14)] },
  ],
});

// ═════════════ trig.sin-cos ═════════════
/** A hint arrow from P straight onto the x-axis ('x') or across onto the y-axis ('y'), pointing the right way. */
const dropTo = (p: V2, axis: 'x' | 'y'): El2 => {
  const k = axis === 'x' ? 1 : 0, off = p[k]!;
  if (Math.abs(off) < 0.05) return note([p[0] + (axis === 'x' ? 0 : 0.45), p[1] + (axis === 'x' ? 0.3 : 0)], 'already on axis', 14);
  const at = (f: number): V2 => (axis === 'x' ? [p[0], p[1] * f] : [p[0] * f, p[1]]);
  return nudge(at(0.85), at(0.25), axis === 'x' ? (off > 0 ? 'straight down' : 'straight up') : 'straight across');
};
/** θ sweeps; drop the x-shadow of the point onto the axis. */
const cosShadow = defineProbe<{ d: number }, number>({
  id: 'trig.sin-cos/x-shadow', concept: 'trig.sin-cos', pattern: 'place-point', prompt: 'Where does the x-shadow land?', difficulty: 1,
  generate: (r) => ({ d: r.pick(range(15, 345, 15).filter((x) => x !== 90 && x !== 270)) }),
  cause: 1.2,
  scene: ({ d }, t) => {
    const th = d * DEG * t;
    return scene2([-1.7, -1.45, 1.7, 1.45],
      circ(1), seg([0, -1.25], [0, 1.25], 'fixed', 1.4),
      { k: 'numberline', from: -1, to: 1, step: 0.25, role: 'fixed' },
      wedge(0, th, 0.28, 'given'), seg([0, 0], P(th), 'given', 2.5), pt(P(th), 'accent', 'P'),
      txt([-1.25, 1.25], `θ = ${Math.round(d * t)}°`, 'accent', 20));
  },
  widget: () => ({ k: 'value', min: -1, max: 1, step: 0.05, start: 0, display: 'numberline' }),
  truth: ({ d }) => Math.cos(d * DEG),
  tolerance: 0.06,
  reveal: ({ d }) => [seg(P(d * DEG), [Math.cos(d * DEG), 0], 'truth', 2.5, true), truthPoint([Math.cos(d * DEG), 0], `cos θ = ${n(Math.cos(d * DEG), 2)}`)],
  hints: ({ d }) => {
    const p = P(d * DEG), c = Math.cos(d * DEG);
    return [
      [ring(p, 0.18)],
      [dropTo(p, 'x')],
      [bracket(Math.max(-1, c - 0.25), Math.min(1, c + 0.25), -0.35)],
      [hseg([0, 0], p, false, 'hyp 1'), note([c > 0 ? -0.9 : 0.9, -1.0], c > 0 ? 'x > 0' : 'x < 0', 16)],
    ];
  },
  misconceptions: [
    { test: (v, { d }) => Math.abs(v - Math.sin(d * DEG)) < 0.06, hint: ({ d }) => [ring(P(d * DEG), 0.18), note([0, -1.05], 'x, not height', 15)] },
    { test: (v, { d }) => Math.abs(v + Math.cos(d * DEG)) < 0.06, hint: ({ d }) => [note([0, -1.05], Math.cos(d * DEG) < 0 ? 'left = negative' : 'right = positive', 15)] },
  ],
});

/** θ sweeps; slide the height shadow of the point onto the vertical axis (sin θ = y). */
const sinShadow = defineProbe<{ d: number }, V2>({
  id: 'trig.sin-cos/y-shadow', concept: 'trig.sin-cos', pattern: 'place-point', prompt: 'Where does the height shadow land?', difficulty: 1,
  generate: (r) => ({ d: r.pick(range(15, 345, 15).filter((x) => x !== 180)) }),
  cause: 1.2,
  scene: ({ d }, t) => {
    const th = d * DEG * t;
    return scene2([-1.7, -1.45, 1.7, 1.45],
      circ(1), seg([-1.25, 0], [1.25, 0], 'fixed', 1.4), seg([0, -1.15], [0, 1.15], 'fixed', 2),
      ...range(-1, 1, 0.25).map((y) => seg([-0.05, y], [0.05, y], 'fixed', 1.6)),
      ...[-1, -0.5, 0.5, 1].map((y) => txt([-0.22, y], n(y), 'fixed', 12)),
      wedge(0, th, 0.28, 'given'), seg([0, 0], P(th), 'given', 2.5), pt(P(th), 'accent', 'P'),
      txt([-1.25, 1.25], `θ = ${Math.round(d * t)}°`, 'accent', 20));
  },
  widget: () => ({ k: 'point', start: [0.6, -1.25], snap: 0.05 }),
  truth: ({ d }) => [0, Math.sin(d * DEG)],
  judge: (p, { d }) => { const e = Math.hypot(p[0], p[1] - Math.sin(d * DEG)); return { ok: Math.abs(p[0]) <= 0.1 && Math.abs(p[1] - Math.sin(d * DEG)) <= 0.06, err: e }; },
  reveal: ({ d }) => {
    const p = P(d * DEG);
    return [seg(p, [0, p[1]], 'truth', 2.5, true), seg([0, 0], [0, p[1]], 'truth', 4), truthPoint([0, p[1]]), truthText([p[0] > 0 ? -0.75 : 0.75, p[1] / 2], `sin θ = ${n(p[1], 2)}`, 16)];
  },
  hints: ({ d }) => {
    const p = P(d * DEG), s = p[1];
    return [
      [ring(p, 0.18)],
      [dropTo(p, 'y')],
      [seg([0, Math.max(-1, s - 0.25)], [0, Math.min(1, s + 0.25)], 'hint', 6)],
      [hseg([0, 0], p, false, 'hyp 1'), note([p[0] > 0 ? -0.9 : 0.9, s > 0 ? -1.0 : 1.0], s > 0 ? 'y > 0' : 'y < 0', 16)],
    ];
  },
  misconceptions: [
    { test: (v, { d }) => Math.abs(v[0]) <= 0.1 && Math.abs(v[1] - Math.cos(d * DEG)) < 0.06 && Math.abs(Math.cos(d * DEG) - Math.sin(d * DEG)) > 0.1, hint: () => [note([0.9, -1.25], 'height, not x', 15)] },
    { test: (v, { d }) => Math.abs(v[0]) <= 0.1 && Math.abs(v[1] + Math.sin(d * DEG)) < 0.06, hint: ({ d }) => [note([0.9, -1.25], Math.sin(d * DEG) > 0 ? 'above = positive' : 'below = negative', 15)] },
    { test: (v, { d }) => Math.abs(v[0]) > 0.1 && Math.abs(v[1] - Math.sin(d * DEG)) < 0.06, hint: () => [note([0.9, -1.25], 'onto the y-axis', 15)] },
  ],
});

/** Where is sin θ (or cos θ) positive / negative? Pick the shaded half. */
type Half = 0 | 1 | 2 | 3; // upper, lower, right, left
const HALF_ARC: Record<Half, [number, number]> = { 0: [0, PI], 1: [PI, 2 * PI], 2: [-PI / 2, PI / 2], 3: [PI / 2, 1.5 * PI] };
const halfDisk = (h: Half, role: Role): El2 => ({ k: 'polyline', pts: range(0, 36, 1).map((j) => P(HALF_ARC[h][0] + ((HALF_ARC[h][1] - HALF_ARC[h][0]) * j) / 36)), closed: true, fill: true, role, width: 2 });
const halfScene = (h: Half): Scene2 => scene2([-1.35, -1.35, 1.35, 1.35],
  { k: 'grid', step: 0.5, role: 'fixed' }, halfDisk(h, 'accent'), circ(1, 'given'));
const signHalf = defineProbe<{ fn: 'sin' | 'cos'; sg: 1 | -1; d: number; options: Half[]; answer: number }, number>({
  id: 'trig.sin-cos/sign-half', concept: 'trig.sin-cos', pattern: 'pick-picture', prompt: 'Which shaded half makes it true?', difficulty: 2,
  generate: (r) => {
    const fn = r.pick(['sin', 'cos'] as const), sg = r.sign();
    const correct: Half = fn === 'sin' ? (sg > 0 ? 0 : 1) : (sg > 0 ? 2 : 3);
    const { options, answer } = shuffled<Half>(r, correct, ([0, 1, 2, 3] as Half[]).filter((h) => h !== correct));
    // the sweep ends on a P inside the true half, so its accent segment has the stated sign
    const inHalf: Record<Half, number[]> = { 0: [35, 150], 1: [215, 320], 2: [35, 320], 3: [150, 215] };
    return { fn, sg, d: r.pick(inHalf[correct]), options, answer };
  },
  cause: 2,
  scene: ({ fn, sg, d }, t) => {
    const th = d * DEG + 2 * PI * t, p = P(th);
    return scene2([-2.4, -1.45, 2.4, 1.45],
      GRID, circ(1), pt([0, 0], 'given', undefined, 4), seg([0, 0], p, 'given', 2),
      fn === 'sin' ? seg([p[0], 0], p, 'accent', 4) : seg([0, p[1]], p, 'accent', 4),
      pt(p, 'given', 'P'),
      txt([-1.75, 1.2], `${fn} θ ${sg > 0 ? '>' : '<'} 0`, 'accent', 22));
  },
  widget: ({ options }) => ({ k: 'choice', options: options.map(halfScene) }),
  truth: ({ answer }) => answer,
  reveal: ({ fn, sg }) => {
    const h: Half = fn === 'sin' ? (sg > 0 ? 0 : 1) : (sg > 0 ? 2 : 3);
    return [halfDisk(h, 'truth'), truthText([1.8, -1.15], `${fn} θ ${sg > 0 ? '>' : '<'} 0`, 18)];
  },
  hints: ({ fn, sg, d }) => {
    const p = P(d * DEG);
    return [
      [ring(fn === 'sin' ? [p[0], p[1] / 2] : [p[0] / 2, p[1]], 0.35)],
      [note([1.8, 1.2], fn === 'sin' ? 'sin = height' : 'cos = x', 16)],
      fn === 'sin'
        ? [nudge([1.8, 0], [1.8, sg * 0.8], sg > 0 ? 'above' : 'below')]
        : [nudge([0, -1.25], [sg * 0.8, -1.25], sg > 0 ? 'right' : 'left')],
      [
        ...(fn === 'sin'
          ? [mark([0, 1], 'sin 90° = 1'), mark([0, -1], 'sin 270° = −1')]
          : [mark([1, 0], 'cos 0° = 1'), mark([-1, 0], 'cos 180° = −1')]),
        // two more sample points in the true half, each with its shadow drawn
        ...[-40, 40].flatMap((o) => {
          const mid = fn === 'sin' ? (sg > 0 ? 90 : 270) : (sg > 0 ? 0 : 180), q = P((mid + o) * DEG);
          return [fn === 'sin' ? hseg([q[0], 0], q) : hseg([0, q[1]], q), mark(q)];
        }),
      ],
    ];
  },
  misconceptions: [
    {
      test: (p, { fn, options }) => { const h = options[p]; return fn === 'sin' ? h === 2 || h === 3 : h === 0 || h === 1; },
      hint: ({ fn }) => [note([1.8, 1.2], fn === 'sin' ? 'sin = height' : 'cos = x', 16)],
    },
  ],
});

// ═════════════ trig.identity ═════════════
type Legs = readonly [number, number];
const ID_UNIT: readonly Legs[] = [[0.6, 0.8], [0.8, 0.6], [0.28, 0.96], [0.96, 0.28]];                       // a² + b² = 1
const ID_SUM1: readonly Legs[] = [[0.5, 0.5], [0.3, 0.7], [0.7, 0.3], [0.4, 0.6], [0.6, 0.4], [0.2, 0.8]];     // a + b = 1: inside
const ID_NEAR: readonly Legs[] = [[0.7, 0.7], [0.4, 0.9], [0.9, 0.4], [0.5, 0.85], [0.85, 0.5], [0.45, 0.85]]; // a² + b² just under 1
const ID_OUT: readonly Legs[] = [[0.6, 0.9], [0.9, 0.6], [0.75, 0.75], [0.5, 0.9], [0.9, 0.5], [0.7, 0.8]];    // a² + b² over 1
const sq = (l: Legs) => l[0] * l[0] + l[1] * l[1];
const legTri = (l: Legs, role: Role, legRole: Role = 'accent', labels = true): El2[] => [
  seg([0, 0], [l[0], 0], legRole, 4), seg([l[0], 0], l as V2, legRole, 4), seg([0, 0], l as V2, role, 2.5, true), pt(l as V2, role, labels ? 'P' : undefined, 6),
  ...(labels ? [txt([l[0] / 2, -0.14], n(l[0], 2), legRole, 15), txt([l[0] + 0.17, l[1] / 2], n(l[1], 2), legRole, 15)] : []),
];
const legCard = (l: Legs): Scene2 => scene2([-0.2, -0.3, 1.35, 1.15], GRID, pt([0, 0], 'given', undefined, 4), ...legTri(l, 'given'));
/** Four right triangles with labelled legs: whose corner P lies on the unit circle (slant exactly 1)? */
const idHyp = defineProbe<{ legs: Legs[]; answer: number }, number>({
  id: 'trig.identity/hypotenuse', concept: 'trig.identity', pattern: 'pick-picture', prompt: 'Which corner lies on the unit circle?', difficulty: 2,
  generate: (r) => {
    const { options, answer } = shuffled<Legs>(r, r.pick(ID_UNIT), [r.pick(ID_SUM1), r.pick(ID_NEAR), r.pick(ID_OUT)]);
    return { legs: options, answer };
  },
  scene: () => scene2([-0.5, -0.6, 1.7, 1.35], GRID, circ(1, 'fixed', [0, 0], true), pt([0, 0], 'given', undefined, 4),
    seg([0, 0], [1, 0], 'given', 2.5, false, 'r = 1'), txt([1.2, 1.2], 'slant = 1?', 'accent', 18)),
  widget: ({ legs }) => ({ k: 'choice', options: legs.map(legCard) }),
  truth: ({ answer }) => answer,
  reveal: ({ legs, answer }) => {
    const l = legs[answer]!;
    return [...legTri(l, 'truth', 'truth', false), truthText([0.2, 1.2], `${n(l[0], 2)}² + ${n(l[1], 2)}² = 1`, 15)];
  },
  hints: ({ legs }) => {
    const sum1 = legs.find((l) => Math.abs(l[0] + l[1] - 1) < 1e-9)!, out = legs.find((l) => sq(l) > 1.02)!;
    return [
      [ring([0.5, 0.06], 0.25)],
      [note([1.25, 0.95], 'a² + b² = c²', 15)],
      [note([1.3, 0.75], 'need c² = 1', 15)],
      [note([0.55, -0.22], `${n(sum1[0], 2)}² + ${n(sum1[1], 2)}² = ${n(sq(sum1), 3)}`, 14), note([0.55, -0.45], `${n(out[0], 2)}² + ${n(out[1], 2)}² = ${n(sq(out), 3)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { legs }) => Math.abs(legs[p]![0] + legs[p]![1] - 1) < 1e-9, hint: () => [note([1.25, 0.55], 'square, then add', 15)] },
    { test: (p, { legs }) => sq(legs[p]!) < 1 && sq(legs[p]!) > 0.85, hint: () => [note([1.25, 0.55], 'close, but not 1', 15)] },
    { test: (p, { legs }) => sq(legs[p]!) > 1.02, hint: () => [note([1.25, 0.55], 'slant is over 1', 15)] },
  ],
});

/** cos θ is given; the point is on the unit circle: how tall is it? */
const idHeight = defineProbe<{ c: number; sx: 1 | -1 }, number>({
  id: 'trig.identity/missing-height', concept: 'trig.identity', pattern: 'set-value', prompt: 'How tall is the height shadow?', difficulty: 2,
  generate: (r) => ({ c: r.pick([0.6, 0.8, 0.28, 0.96, 0.5, 0.2, 0.4, 0.9, 0.3, 0.1, 0.45]), sx: r.sign() }),
  scene: ({ c, sx }) => {
    const x = sx * c, h = Math.sqrt(1 - c * c);
    return scene2([-1.6, -0.55, 1.6, 1.4], GRID, circ(1, 'fixed', [0, 0], true),
      seg([0, 0], [x, 0], 'accent', 4), seg([0, 0], [x, h], 'given', 2.5), seg([x, 0], [x, h], 'fixed', 3, true),
      pt([x, h], 'given', 'P'),
      txt([x / 2, -0.22], `cos θ = ${n(c, 2)}`, 'accent', 16), txt([x / 2 - sx * 0.12, h / 2 + 0.2], '1', 'given', 18),
      txt([x + sx * 0.15, h / 2], '?', 'given', 22));
  },
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.01, start: 0, display: 'slider' }),
  truth: ({ c }) => snapTo(Math.sqrt(1 - c * c), 0.01),
  tolerance: 0.02,
  reveal: ({ c, sx }) => { const h = Math.sqrt(1 - c * c); return [seg([sx * c, 0], [sx * c, h], 'truth', 4), truthText([sx * c + sx * 0.45, h / 2], n(h, 2), 18)]; },
  hints: ({ c, sx }) => {
    const h = Math.sqrt(1 - c * c), lo = Math.floor(h * 10) / 10, tx = -sx * 0.95;
    return [
      [ring([sx * c, h / 2], 0.28)],
      [note([tx, 1.2], 'x² + y² = 1', 16)],
      [note([tx, 0.9], `${n(lo, 1)} < y < ${n(lo + 0.1, 1)}`, 15)],
      [note([tx, 0.6], `y² = 1 − ${n(c * c, 4)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (v, { c }) => Math.abs(v - (1 - c)) < 0.02, hint: ({ sx }) => [note([-sx * 0.95, 0.3], 'square first', 15)] },
    { test: (v, { c }) => Math.abs(v - c) < 0.02 && Math.abs(c - Math.SQRT1_2) > 0.05, hint: ({ sx }) => [note([-sx * 0.95, 0.3], 'not the same', 15)] },
  ],
});

// ═════════════ trig.two-solutions ═════════════
/** A vertical line x = c cuts the circle twice: find the other angle with this cosine. */
const twoMirror = defineProbe<{ d: number }, number>({
  id: 'trig.two-solutions/mirror-angle', concept: 'trig.two-solutions', pattern: 'set-angle', prompt: 'Find the other angle, same cosine.', difficulty: 2,
  generate: (r) => ({ d: r.pick(range(25, 155, 10)) }),
  scene: ({ d }) => {
    const c = Math.cos(d * DEG);
    return scene2(UC_VIEW, GRID, circ(1), ...ucMarks(),
      seg([c, -1.35], [c, 1.35], 'accent', 2.5), txt([c + (c > 0 ? 0.45 : -0.45), -1.25], `x = ${n(c, 2)}`, 'accent', 15),
      seg([0, 0], P(d * DEG), 'given', 3), wedge(0, d * DEG, 0.3, 'given'), pt(P(d * DEG), 'given', `θ₁ = ${d}°`));
  },
  widget: ({ d }) => ({ k: 'angle', center: [0, 0], radius: 1, start: d * DEG }),
  truth: ({ d }) => -d * DEG,
  reveal: ({ d }) => [{ k: 'arrow', from: [0, 0], to: P(-d * DEG), role: 'truth', width: 3 }, wedge(0, -d * DEG, 0.35, 'truth', `−${d}°`), truthPoint(P(-d * DEG))],
  hints: ({ d }) => {
    const c = Math.cos(d * DEG), s = Math.sin(d * DEG);
    return [
      [hseg([c, -1.3], [c, 1.3]), note([c + (c > 0 ? 0.4 : -0.4), 1.25], 'same x', 15)],
      [nudge([c + 0.12, s - 0.1], [c + 0.12, -s + 0.25], 'mirror')],
      [wedge(-(d + 25) * DEG, -(d - 25) * DEG, 1.1, 'hint')],
      [wedge(0, d * DEG, 0.55, 'hint'), note([-1.2, -0.95], 'flip below', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => nearAng(p, PI - d * DEG), hint: () => [note([-1.2, 1.2], 'same height ≠ same x', 14)] },
    { test: (p, { d }) => nearAng(p, PI + d * DEG), hint: () => [note([-1.2, 1.2], 'that x is opposite', 14)] },
  ],
});

/** A two-link arm reaches a target with one elbow; place the mirrored elbow. */
const twoElbow = defineProbe<{ L1: number; L2: number; phi: number; d: number; up: boolean }, V2>({
  id: 'trig.two-solutions/elbow-mirror', concept: 'trig.two-solutions', pattern: 'place-point', prompt: 'Place the other elbow that reaches.', difficulty: 3,
  generate: (r) => {
    const L1 = r.pick([2, 2.5]), L2 = r.pick([1.5, 2]), phi = r.pick([-15, 0, 15, 30, 45, 60, 75, 90, 105, 120]) * DEG;
    let d = 0, alpha = 0;
    do { d = snapTo(r.uniform(Math.abs(L1 - L2) + 0.8, L1 + L2 - 0.4), 0.1); alpha = Math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)); } while (alpha < 25 * DEG);
    return { L1, L2, phi, d, up: r() < 0.5 };
  },
  scene: ({ L1, L2, phi, d, up }) => {
    const a = Math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)), E = polar(L1, phi + (up ? a : -a)) as V2, T = polar(d, phi) as V2;
    return scene2([-4.6, -4.6, 4.6, 4.6], { k: 'grid', step: 1, role: 'fixed' },
      { k: 'arm', pts: [[0, 0], E, T], role: 'given' },
      { k: 'circle', c: T, r: 0.22, role: 'accent' }, pt(T, 'accent'), txt([T[0], T[1] + 0.5], 'target', 'accent', 15),
      txt([E[0] / 2 + 0.3, E[1] / 2 - 0.3], n(L1), 'given', 15), txt([(E[0] + T[0]) / 2 + 0.35, (E[1] + T[1]) / 2], n(L2), 'given', 15));
  },
  widget: ({ L1, L2, phi, d, up }) => {
    const a = Math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d));
    return { k: 'point', start: polar(L1, phi + (up ? a : -a)) as V2, snap: 0.1 };
  },
  truth: ({ L1, L2, phi, d, up }) => { const a = Math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)); return polar(L1, phi + (up ? -a : a)) as V2; },
  tolerance: 0.25,
  reveal: ({ L1, L2, phi, d, up }) => {
    const a = Math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)), E = polar(L1, phi + (up ? -a : a)) as V2, T = polar(d, phi) as V2;
    return [seg([0, 0], E, 'truth', 6), seg(E, T, 'truth', 6), truthPoint(E, 'mirrored')];
  },
  hints: ({ L1, L2, phi, d }) => {
    const T = polar(d, phi) as V2;
    return [
      [ring([0, 0], 0.35), ring(T, 0.35)],
      [hseg([0, 0], polar(d + 0.8, phi) as V2, true), note(polar(d + 1.4, phi) as V2, 'mirror line', 14)],
      [circ(L1, 'hint'), note(polar(L1 + 0.45, phi + PI) as V2, 'elbow circle', 14)],
      [circ(L2, 'hint', T), note([T[0], T[1] - L2 - 0.3], 'forearm reach', 14)],
    ];
  },
  misconceptions: [
    {
      test: (p, { L1, L2, phi, d, up }) => {
        const a = Math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)), E = polar(L1, phi + (up ? a : -a)), Tr = polar(L1, phi + (up ? -a : a));
        return dist(p, [E[0], -E[1]]) < 0.3 && dist(Tr, [E[0], -E[1]]) > 0.4;
      },
      hint: ({ phi, d }) => [hseg([0, 0], polar(d + 0.8, phi) as V2, true), note([-3.3, -4.1], 'mirror in line', 14)],
    },
    { test: (p, { L1 }) => Math.abs(norm(p) - L1) > 0.4, hint: ({ L1 }) => [circ(L1, 'hint'), note([-3.3, -4.1], 'upper arm fixed', 14)] },
  ],
});

// ═════════════ trig.tan ═════════════
/** A ray at θ on a grid: what is its rise over run? */
const tanRise = defineProbe<{ d: number }, number>({
  id: 'trig.tan/rise-over-run', concept: 'trig.tan', pattern: 'set-value', prompt: 'What is tan θ for this ray?', difficulty: 2,
  generate: (r) => ({ d: r.pick([15, 20, 30, 35, 40, 45, 50, 55, 60, 65, 110, 120, 125, 135, 145, 150, 160]) }),
  scene: ({ d }) => {
    const th = d * DEG, L = Math.min(3.3, 2.9 / Math.abs(Math.sin(th)), 2.4 / Math.abs(Math.cos(th)));
    return scene2([-2.6, -0.9, 2.6, 3.1], GRID,
      { k: 'arrow', from: [0, 0], to: P(th, L), role: 'accent', width: 3 }, wedge(0, th, 0.35, 'given', `${d}°`),
      pt([0, 0], 'given', undefined, 4), txt([d < 90 ? -1.7 : 1.7, 2.7], 'tan θ = ?', 'accent', 20));
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ d }) => Math.tan(d * DEG),
  tolerance: 0.06,
  reveal: ({ d }) => {
    const t = Math.tan(d * DEG), sx = d < 90 ? 1 : -1;
    return [seg([0, 0], [sx, 0], 'truth', 3, false, 'run'), seg([sx, 0], [sx, sx * t], 'truth', 3, false, 'rise'), truthText([sx * 1.7, sx * t + 0.35], `tan θ = ${n(t, 2)}`, 18)];
  },
  hints: ({ d }) => {
    const t = Math.tan(d * DEG), sx = d < 90 ? 1 : -1, lo = Math.floor(t * 4) / 4;
    return [
      [ring([sx, sx * t], 0.22)],
      [note([sx * 1.6, -0.55], d < 90 ? 'up-right: +' : 'up-left: −', 15)],
      [note([-sx * 1.6, -0.55], `${n(lo)} to ${n(lo + 0.25)}`, 15)],
      [hseg([0, 0], [sx, 0], false, 'run 1'), hseg([sx, 0], [sx, 3], true)],
    ];
  },
  misconceptions: [
    { test: (v, { d }) => Math.abs(v - 1 / Math.tan(d * DEG)) < 0.06 && Math.abs(d - 45) > 2 && Math.abs(d - 135) > 2, hint: () => [note([0, -0.55], 'rise over run', 15)] },
    { test: (v, { d }) => Math.abs(v + Math.tan(d * DEG)) < 0.06, hint: ({ d }) => [note([0, -0.55], d < 90 ? 'climbs right: +' : 'run is left: −', 15)] },
    { test: (v, { d }) => Math.abs(v - Math.sin(d * DEG)) < 0.06, hint: () => [note([0, -0.55], 'height ÷ run', 15)] },
  ],
});

/** Draw a ray whose tangent is m. Both directions along the line count. */
const tanDraw = defineProbe<{ m: number }, V2>({
  id: 'trig.tan/draw-slope', concept: 'trig.tan', pattern: 'place-vector', prompt: 'Draw a ray with this tangent.', difficulty: 2,
  generate: (r) => ({ m: r.pick([0.5, 1, 1.5, 2, 2.5, 3, -0.5, -1.5, -2, -2.5, -3]) }),
  scene: ({ m }) => scene2([-3.4, -3.4, 3.4, 3.4], GRID, pt([0, 0], 'given', undefined, 5), txt([-2.2, 3.0], `tan θ = ${n(m)}`, 'accent', 20)),
  widget: () => ({ k: 'vector', from: [0, 0], start: [2, 0], snap: 0.1 }),
  truth: ({ m }) => [1, m],
  judge: (p, { m }) => {
    if (norm(p) < 0.4) return { ok: false, err: Infinity };
    const e = Math.abs(wrap(2 * (Math.atan2(p[1], p[0]) - Math.atan(m)))) / 2;  // a line: θ and θ + 180° both count
    return { ok: e <= 4 * DEG, err: e };
  },
  reveal: ({ m }) => [{ k: 'arrow', from: [0, 0], to: [1, m], role: 'truth', width: 3 }, seg([-3.3 / Math.max(1, Math.abs(m)), (-3.3 * m) / Math.max(1, Math.abs(m))], [3.3 / Math.max(1, Math.abs(m)), (3.3 * m) / Math.max(1, Math.abs(m))], 'truth', 1.5, true), seg([0, 0], [1, 0], 'truth', 2, false, 'run 1'), seg([1, 0], [1, m], 'truth', 2, false, `rise ${n(m)}`)],
  hints: ({ m }) => [
    [ring([1, 0], 0.22), note([1, Math.sign(m) * -0.45], 'run 1', 15)],
    [nudge([1.35, 0], [1.35, Math.sign(m) * 1], m > 0 ? 'up' : 'down')],
    [hseg([1, m - 0.5], [1, m + 0.5])],
    [hseg([0, 0], [1, 0]), note([2.3, -2.9], `rise = ${n(m)} × 1`, 15)],
  ],
  misconceptions: [
    { test: (p, { m }) => Math.abs(m) !== 1 && norm(p) > 0.4 && Math.abs(wrap(2 * (Math.atan2(p[1], p[0]) - Math.atan(1 / m)))) / 2 < 5 * DEG, hint: () => [note([2.3, -2.9], 'rise over run', 15)] },
    { test: (p, { m }) => norm(p) > 0.4 && Math.abs(wrap(2 * (Math.atan2(p[1], p[0]) + Math.atan(m)))) / 2 < 5 * DEG, hint: ({ m }) => [note([2.3, -2.9], m > 0 ? '+: up to right' : '−: down to right', 14)] },
  ],
});

// ═════════════ trig.inverse-trig ═════════════
const sinRefs: [number, number][] = [[15, 0.26], [30, 0.5], [45, 0.71], [60, 0.87], [75, 0.97]];
/** A height line y = h cuts the circle: arcsin(h) is the right-hand crossing. */
const invArcsin = defineProbe<{ h: number }, number>({
  id: 'trig.inverse-trig/arcsin-height', concept: 'trig.inverse-trig', pattern: 'set-angle', prompt: 'Turn the ray to arcsin(h).', difficulty: 2,
  generate: (r) => ({ h: r.sign() * r.pick([0.25, 0.4, 0.5, 0.6, 0.75, 0.9]) }),
  scene: ({ h }) => scene2(UC_VIEW, GRID, circ(1), ...ucMarks(),
    seg([-1.45, h], [1.45, h], 'accent', 2.5), txt([-1.45, h + (h > 0 ? 0.18 : -0.18)], `h = ${n(h)}`, 'accent', 15),
    txt([-1.25, h > 0 ? -1.25 : 1.25], `arcsin(${n(h)})`, 'accent', 18)),
  widget: ({ h }) => ({ k: 'angle', center: [0, 0], radius: 1, start: h > 0 ? -0.35 : 0.35 }),
  truth: ({ h }) => Math.asin(h),
  reveal: ({ h }) => [{ k: 'arrow', from: [0, 0], to: P(Math.asin(h)), role: 'truth', width: 3 }, wedge(0, Math.asin(h), 0.35, 'truth', dg(Math.asin(h) / DEG)), truthPoint(P(Math.asin(h)))],
  hints: ({ h }) => {
    const c = Math.sqrt(1 - h * h), sg = Math.sign(h);
    const ref = sinRefs.filter(([, v]) => Math.abs(v - Math.abs(h)) > 0.05).sort((a, b) => Math.abs(a[1] - Math.abs(h)) - Math.abs(b[1] - Math.abs(h)))[0]!;
    return [
      [ring([c, h], 0.18), ring([-c, h], 0.18)],
      [arcEl(-PI / 2, PI / 2, 1.12, 'hint'), note([1.35, -sg * 0.9], 'right half', 14)],
      [wedge(Math.asin(h) - 22 * DEG, Math.asin(h) + 22 * DEG, 1.1, 'hint')],
      [mark(P(sg * ref[0] * DEG), `${sg < 0 ? '−' : ''}${ref[0]}°: ${sg < 0 ? '−' : ''}${ref[1]}`)],
    ];
  },
  misconceptions: [
    { test: (p, { h }) => nearAng(p, PI - Math.asin(h)), hint: ({ h }) => [arcEl(-PI / 2, PI / 2, 1.12, 'hint'), note([1.35, -Math.sign(h) * 0.9], 'right half', 14)] },
    { test: (p, { h }) => nearAng(p, -Math.asin(h)), hint: ({ h }) => [note([-1.25, Math.sign(h) * 0.6], h > 0 ? 'h > 0: above' : 'h < 0: below', 14)] },
  ],
});

/** One angle with a given height is shown; find the other angle with the same sine. */
const invSecond = defineProbe<{ d: number }, number>({
  id: 'trig.inverse-trig/second-angle', concept: 'trig.inverse-trig', pattern: 'set-angle', prompt: 'Find the other angle, same height.', difficulty: 2,
  generate: (r) => ({ d: r.sign() * r.pick([15, 20, 30, 40, 50, 60, 70, 75]) }),
  scene: ({ d }) => {
    const s = Math.sin(d * DEG);
    return scene2(UC_VIEW, GRID, circ(1), ...ucMarks(),
      seg([-1.45, s], [1.45, s], 'accent', 2.5), txt([-1.45, s + (s > 0 ? 0.18 : -0.18)], `y = ${n(s, 2)}`, 'accent', 15),
      seg([0, 0], P(d * DEG), 'given', 3), wedge(0, d * DEG, 0.3, 'given'), pt(P(d * DEG), 'given', `θ₁ = ${dg(d)}`));
  },
  widget: ({ d }) => ({ k: 'angle', center: [0, 0], radius: 1, start: d * DEG }),
  truth: ({ d }) => wrap(PI - d * DEG),
  reveal: ({ d }) => [{ k: 'arrow', from: [0, 0], to: P(PI - d * DEG), role: 'truth', width: 3 }, wedge(0, wrap(PI - d * DEG), 0.42, 'truth', dg(wrap(PI - d * DEG) / DEG)), truthPoint(P(PI - d * DEG))],
  hints: ({ d }) => {
    const s = Math.sin(d * DEG), c = Math.cos(d * DEG);
    return [
      [hseg([-1.4, s], [1.4, s]), note([0.15, s + (s > 0 ? 0.2 : -0.2)], 'same height', 14)],
      [nudge([c - 0.1, s - Math.sign(s) * 0.12], [-c + 0.25, s - Math.sign(s) * 0.12], 'mirror')],
      [wedge(PI - (d + 22) * DEG, PI - (d - 22) * DEG, 1.1, 'hint')],
      [note([1.1, -Math.sign(s) * 1.15], d > 0 ? `180° − ${d}°` : `−180° + ${-d}°`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => nearAng(p, -d * DEG), hint: () => [note([1.1, 1.2], 'same x ≠ same y', 14)] },
    { test: (p, { d }) => nearAng(p, PI + d * DEG), hint: () => [note([1.1, 1.2], 'height flips there', 14)] },
  ],
});

const cosRefs: [number, number][] = [[15, 0.97], [30, 0.87], [45, 0.71], [60, 0.5], [75, 0.26], [105, -0.26], [120, -0.5], [135, -0.71], [150, -0.87], [165, -0.97]];
/** A vertical line x = c cuts the circle twice: arccos(c) is the crossing in the upper half (0° to 180°). */
const invArccos = defineProbe<{ c: number }, number>({
  id: 'trig.inverse-trig/arccos-width', concept: 'trig.inverse-trig', pattern: 'set-angle', prompt: 'Turn the ray to arccos(c).', difficulty: 2,
  generate: (r) => ({ c: r.sign() * r.pick([0.25, 0.4, 0.5, 0.6, 0.75, 0.9]) }),
  scene: ({ c }) => scene2(UC_VIEW, GRID, circ(1), ...ucMarks(),
    seg([c, -1.35], [c, 1.35], 'accent', 2.5), txt([c + (c > 0 ? 0.42 : -0.42), -1.25], `c = ${n(c)}`, 'accent', 15),
    txt([c > 0 ? -1.25 : 1.25, 1.25], `arccos(${n(c)})`, 'accent', 18)),
  // starts on the lower crossing's side, below the axis: the wrong half
  widget: ({ c }) => ({ k: 'angle', center: [0, 0], radius: 1, start: c > 0 ? -0.35 : -PI + 0.35 }),
  truth: ({ c }) => Math.acos(c),
  reveal: ({ c }) => [
    arcEl(0, PI, 1.08, 'truth', '0° to 180°'),
    { k: 'arrow', from: [0, 0], to: P(Math.acos(c)), role: 'truth', width: 3 }, wedge(0, Math.acos(c), 0.35, 'truth', dg(Math.acos(c) / DEG)), truthPoint(P(Math.acos(c))),
  ],
  hints: ({ c }) => {
    const s = Math.sqrt(1 - c * c), t = Math.acos(c);
    const ref = cosRefs.filter(([, v]) => Math.abs(v - c) > 0.05).sort((a, b) => Math.abs(a[1] - c) - Math.abs(b[1] - c))[0]!;
    return [
      [ring([c, s], 0.18), ring([c, -s], 0.18)],
      [arcEl(0, PI, 1.12, 'hint'), note([-c * 0.9, 0.55], 'upper half', 14)],
      [wedge(t - 22 * DEG, t + 22 * DEG, 1.1, 'hint')],
      [mark(P(ref[0] * DEG), `${ref[0]}°: ${n(ref[1])}`)],
    ];
  },
  misconceptions: [
    { test: (p, { c }) => nearAng(p, -Math.acos(c)), hint: ({ c }) => [arcEl(0, PI, 1.12, 'hint'), note([-c * 0.9, 0.55], 'arccos: 0° to 180°', 14)] },
    { test: (p, { c }) => nearAng(p, PI - Math.acos(c)), hint: ({ c }) => [note([-c * 0.9, -0.55], c > 0 ? 'c > 0: right side' : 'c < 0: left side', 14)] },
    { test: (p, { c }) => nearAng(p, Math.asin(c)) && angleDiff(Math.asin(c), Math.acos(c)) > 15 * DEG, hint: ({ c }) => [note([-c * 0.9, -0.55], 'x = c, not height', 14)] },
  ],
});

// ═════════════ trig.atan2 ═════════════
/** Only the numbers (x, y) are given: turn the dial to the full-circle direction atan2(y, x). */
const atanDial = defineProbe<{ x: number; y: number }, number>({
  id: 'trig.atan2/dial', concept: 'trig.atan2', pattern: 'set-angle', prompt: 'Turn the dial to this direction.', difficulty: 2,
  generate: (r) => {
    let x = 0, y = 0;
    do { x = r.int(-3, 3); y = r.int(-3, 3); } while ((x === 0 && y === 0) || Math.abs(Math.atan2(y, x)) < 12 * DEG || (x > 0 && r() < 0.5));
    return { x, y };
  },
  // no dot: the learner turns the numbers into a direction (left/right from x, up/down from y)
  scene: ({ x, y }) => scene2([-3.8, -3.8, 3.8, 4.6], { k: 'grid', step: 1, role: 'fixed', labels: 1 },
    pt([0, 0], 'given', undefined, 4), txt([-1.5, 4.15], `(x, y) = (${n(x)}, ${n(y)})`, 'accent', 20), txt([2.3, 4.15], 'atan2(y, x)', 'given', 17)),
  widget: () => ({ k: 'angle', center: [0, 0], radius: 1.5, start: 0 }),
  truth: ({ x, y }) => Math.atan2(y, x),
  reveal: ({ x, y }) => {
    const t = Math.atan2(y, x), wrongT = Math.atan(y / x);
    return [
      ...(x < 0 && y !== 0 ? [arcEl(0, wrongT, 0.95, 'fixed', 'atan(y/x)'), seg([0, 0], P(wrongT, 1.6), 'fixed', 1.5, true)] : []),
      { k: 'arrow', from: [0, 0], to: [x, y], role: 'truth', width: 3 }, truthPoint([x, y], `(${n(x)}, ${n(y)})`), wedge(0, t, 0.6, 'truth', dg(t / DEG)),
    ];
  },
  hints: ({ x, y }) => {
    const qa = Math.atan2(Math.sign(y) || 0.0001, Math.sign(x) || 0.0001);
    return [
      [ring([x, 0], 0.3), ring([0, y], 0.3)],
      [nudge([0, -0.25], [Math.sign(x) * 1.2, -0.25], x < 0 ? 'x < 0' : x > 0 ? 'x > 0' : 'x = 0'), nudge([-0.25, 0], [-0.25, Math.sign(y) * 1.2], y < 0 ? 'y < 0' : y > 0 ? 'y > 0' : 'y = 0')],
      [wedge(qa - 45 * DEG, qa + 45 * DEG, 3.3, 'hint')],
      [hseg([x, 0], [x, y], true), hseg([0, y], [x, y], true), mark([x, y]),
        note([-2.5, -3.3], x === 0 ? (y > 0 ? 'straight up' : 'straight down') : `tan = ${n(y)}/${n(x)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { x, y }) => x < 0 && y !== 0 && nearAng(p, Math.atan(y / x)), hint: ({ x }) => [ring([x, 0], 0.3), note([-2.3, 3.3], 'x < 0: left side', 15)] },
    { test: (p, { x, y }) => y !== 0 && nearAng(p, -Math.atan2(y, x)), hint: ({ y }) => [ring([0, y], 0.3), note([-2.3, 3.3], y < 0 ? 'y < 0: below' : 'y > 0: above', 15)] },
    { test: (p, { x, y }) => x !== y && nearAng(p, Math.atan2(x, y)), hint: () => [note([-2.3, 3.3], 'x across, y up', 15)] },
  ],
});

/** atan2 = θ: which of four look-alike points (same |y/x|) has that direction? */
const ATAN_DEGS = [30, 45, 60, 120, 135, 150, -30, -45, -60, -120, -135, -150] as const;
const dotScene = (p: V2): Scene2 => scene2([-3, -3, 3, 3], { k: 'grid', step: 1, role: 'fixed' }, pt([0, 0], 'given', undefined, 4), pt(p, 'accent', undefined, 9));
const atanPick = defineProbe<{ d: number; pts: V2[]; answer: number }, number>({
  id: 'trig.atan2/pick-point', concept: 'trig.atan2', pattern: 'pick-picture', prompt: 'Which dot has this direction?', difficulty: 2,
  generate: (r) => {
    const d = r.pick(ATAN_DEGS), c = snapTo(2.2 * Math.cos(d * DEG), 0.1), s = snapTo(2.2 * Math.sin(d * DEG), 0.1);
    const { options, answer } = shuffled<V2>(r, [c, s], [[-c, -s], [c, -s], [-c, s]]);
    return { d, pts: options, answer };
  },
  scene: ({ d }) => scene2([-2.6, -1.6, 2.6, 1.6],
    circ(1), seg([-1.25, 0], [1.25, 0], 'fixed', 1.4), seg([0, -1.25], [0, 1.25], 'fixed', 1.4), ...ucMarks(true, true),
    txt([-1.55, 1.3], `atan2 = ${dg(d)}`, 'accent', 20)),
  widget: ({ pts }) => ({ k: 'choice', options: pts.map(dotScene) }),
  truth: ({ answer }) => answer,
  reveal: ({ d }) => [{ k: 'arrow', from: [0, 0], to: P(d * DEG), role: 'truth', width: 3 }, wedge(0, d * DEG, 0.35, 'truth')],
  hints: ({ d }) => [
    [ring([1, 0], 0.2)],
    [...turnHint(d > 0 ? 0.05 : -0.05, d > 0 ? 1 : -1), note([1.6, d > 0 ? 0.95 : -0.95], d > 0 ? '↺' : '↻', 22)],
    [halfDisk(d > 0 ? 0 : 1, 'hint'), note([1.7, -1.3], d > 0 ? 'y > 0: above' : 'y < 0: below', 15)],
    [note([1.7, 1.3], Math.abs(d) > 90 ? 'x < 0: left' : 'x > 0: right', 15)],
  ],
  misconceptions: [
    {
      test: (p, { d, pts }) => { const q = pts[p]!; return Math.sign(q[0]) !== Math.sign(Math.cos(d * DEG)) && Math.sign(q[1]) !== Math.sign(Math.sin(d * DEG)); },
      hint: () => [note([1.7, -1.3], 'same y/x, other side', 14)],
    },
  ],
});

// ═════════════ trig.angle-sum ═════════════
/** Turn by a, then by b: where does the point end up? */
const sumTurns = defineProbe<{ a: number; b: number }, V2>({
  id: 'trig.angle-sum/two-turns', concept: 'trig.angle-sum', pattern: 'place-point', prompt: 'Turn again: where does it land?', difficulty: 2,
  generate: (r) => { let a = 0, b = 0; do { a = r.pick([30, 45, 60, 90, 120, 150]); b = r.pick([30, 45, 60, 90, 120, 135]); } while (a + b >= 360); return { a, b }; },
  scene: ({ a, b }) => scene2(UC_VIEW, GRID, circ(1), ...ucMarks(),
    wedge(0, a * DEG, 0.3, 'given', `${a}°`), seg([0, 0], P(a * DEG), 'given', 2.5), pt(P(a * DEG), 'given', 'A'),
    txt([-1.3, 1.25], `then +${b}°`, 'accent', 20)),
  widget: ({ a }) => ({ k: 'point', start: P(a * DEG), snap: 0.05 }),
  truth: ({ a, b }) => P((a + b) * DEG),
  reveal: ({ a, b }) => [arcEl(a * DEG, (a + b) * DEG, 1, 'truth', `+${b}°`), { k: 'arrow', from: [0, 0], to: P((a + b) * DEG), role: 'truth', width: 3 }, truthPoint(P((a + b) * DEG), `${a + b}°`)],
  hints: ({ a, b }) => [
    [ring(P(a * DEG), 0.2)],
    [arcEl(a * DEG, (a + 12) * DEG, 1.22, 'hint'), nudge(P((a + 12) * DEG, 1.22), P((a + 20) * DEG, 1.22), '↺')],
    [wedge((a + b - 20) * DEG, (a + b + 20) * DEG, 1.1, 'hint')],
    [note([1.3, -1.25], `${a}° + ${b}°`, 16)],
  ],
  misconceptions: [
    { test: (p, { b }) => dist(p, P(b * DEG)) < 0.2, hint: ({ a }) => [ring(P(a * DEG), 0.2), note([1.3, -1.25], 'start from A', 15)] },
    { test: (p, { a, b }) => dist(p, P((a - b) * DEG)) < 0.2, hint: () => [note([1.3, -1.25], '+ is ↺', 16)] },
  ],
});

/** cos(a + b) is the x-shadow after both turns, not cos a + cos b. */
const sumCos = defineProbe<{ a: number; b: number }, number>({
  id: 'trig.angle-sum/cos-of-sum', concept: 'trig.angle-sum', pattern: 'place-point', prompt: 'Where is cos(a + b)?', difficulty: 3,
  generate: (r) => {
    let a = 0, b = 0;
    do { a = r.pick([30, 45, 60, 90, 120]); b = r.pick([30, 45, 60, 90, 120]); }
    while (a + b > 330 || Math.abs(Math.cos((a + b) * DEG)) < 0.15 || Math.abs(Math.cos(a * DEG) + Math.cos(b * DEG) - Math.cos((a + b) * DEG)) < 0.2
      || Math.abs(Math.cos(a * DEG) - Math.cos((a + b) * DEG)) < 0.15 || Math.abs(Math.cos(b * DEG) - Math.cos((a + b) * DEG)) < 0.15);
    return { a, b };
  },
  scene: ({ a, b }) => scene2([-1.7, -1.45, 1.7, 1.45],
    circ(1), seg([0, -1.25], [0, 1.25], 'fixed', 1.4),
    { k: 'numberline', from: -1, to: 1, step: 0.25, role: 'fixed' },
    wedge(0, a * DEG, 0.32, 'given', `a = ${a}°`), wedge(a * DEG, (a + b) * DEG, 0.55, 'accent', `b = ${b}°`),
    txt([-1.2, 1.25], `cos(${a}° + ${b}°)`, 'accent', 18)),
  widget: () => ({ k: 'value', min: -1, max: 1, step: 0.05, start: 0, display: 'numberline' }),
  truth: ({ a, b }) => Math.cos((a + b) * DEG),
  tolerance: 0.06,
  reveal: ({ a, b }) => { const p = P((a + b) * DEG); return [seg([0, 0], p, 'truth', 2.5), seg(p, [p[0], 0], 'truth', 2.5, true), truthPoint([p[0], 0], `cos ${a + b}° = ${n(p[0], 2)}`)]; },
  hints: ({ a, b }) => {
    const p = P((a + b) * DEG);
    return [
      [ring(p, 0.2)],
      [hseg([0, 0], p, true), dropTo(p, 'x')],
      [bracket(Math.max(-1, p[0] - 0.2), Math.min(1, p[0] + 0.2), -0.35)],
      [note([1.1, -1.25], `= cos ${a + b}°`, 16)],
    ];
  },
  misconceptions: [
    { test: (v, { a, b }) => Math.abs(v - (Math.cos(a * DEG) + Math.cos(b * DEG))) < 0.06, hint: () => [note([1.05, -1.25], 'turns add, not x', 14)] },
    { test: (v, { a }) => Math.abs(v - Math.cos(a * DEG)) < 0.06, hint: () => [note([1.05, -1.25], 'turn both', 15)] },
  ],
});

/** A point A known only by its coordinates is turned by b: where does it land? (The sum formulas, as two arrows.) */
const ROT_A: readonly V2[] = [[0.6, 0.8], [0.8, 0.6], [-0.6, 0.8], [0.8, -0.6], [-0.8, -0.6], [0.28, 0.96], [-0.96, 0.28], [0.96, -0.28]];
const co = (v: number) => (v < -1e-9 ? `(${n(v, 2)})` : n(Math.abs(v) < 1e-9 ? 0 : v, 2));
const rotBy = (q: V2, b: number): V2 => [Math.cos(b * DEG) * q[0] - Math.sin(b * DEG) * q[1], Math.sin(b * DEG) * q[0] + Math.cos(b * DEG) * q[1]];
const sumRotate = defineProbe<{ A: V2; b: number }, V2>({
  id: 'trig.angle-sum/rotate-coords', concept: 'trig.angle-sum', pattern: 'place-point', prompt: 'Turn point A: where does it land?', difficulty: 3,
  generate: (r) => ({ A: r.pick(ROT_A), b: r.pick([90, -90, 180, 60, -60, 30, 120]) }),
  scene: ({ A, b }) => scene2(UC_VIEW, GRID, circ(1), ...ucMarks(), pt([0, 0], 'given', undefined, 4),
    seg([0, 0], A, 'given', 2), pt(A, 'given', 'A'),
    txt([-1.25, 1.27], `A = (${n(A[0])}, ${n(A[1])})`, 'given', 16), txt([1.3, 1.27], `turn ${b > 0 ? '+' : '−'}${Math.abs(b)}°`, 'accent', 18)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  truth: ({ A, b }) => rotBy(A, b),
  tolerance: 0.12,
  reveal: ({ A, b }) => {
    const c = Math.cos(b * DEG), s = Math.sin(b * DEG), p1: V2 = [c * A[0], c * A[1]], T = rotBy(A, b), a0 = Math.atan2(A[1], A[0]);
    return [
      arcEl(Math.min(a0, a0 + b * DEG), Math.max(a0, a0 + b * DEG), 0.45, 'truth'),
      ...(Math.abs(c) > 0.01 ? [{ k: 'arrow', from: [0, 0], to: p1, role: 'truth', width: 2.5, label: `${n(c, 2)}·A` } as El2] : []),
      ...(Math.abs(s) > 0.01 ? [{ k: 'arrow', from: Math.abs(c) > 0.01 ? p1 : [0, 0], to: T, role: 'truth', width: 2.5, label: `${n(s, 2)}·A⊥` } as El2] : []),
      truthPoint(T, `(${n(T[0], 2)}, ${n(T[1], 2)})`),
    ];
  },
  hints: ({ A, b }) => {
    const c = Math.cos(b * DEG), s = Math.sin(b * DEG), a0 = Math.atan2(A[1], A[0]), t = a0 + b * DEG;
    return [
      [ring(A, 0.2)],
      [...turnHint(a0 + Math.sign(b) * 0.05, b > 0 ? 1 : -1, 1.22, 0.6), note([1.3, -1.25], b > 0 ? '+: turn ↺' : '−: turn ↻', 15)],
      [wedge(t - 20 * DEG, t + 20 * DEG, 1.1, 'hint')],
      // the sum formulas with this A and b filled in: only the arithmetic is left
      [note([-1.0, -1.05], `x′ = ${co(c)}·(${n(A[0])}) − ${co(s)}·(${n(A[1])})`, 14), note([-1.0, -1.3], `y′ = ${co(s)}·(${n(A[0])}) + ${co(c)}·(${n(A[1])})`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { A, b }) => b !== 180 && dist(p, rotBy(A, -b)) < 0.15, hint: ({ b }) => [note([1.3, -1.25], b > 0 ? '+ turns ↺' : '− turns ↻', 15)] },
    { test: (p, { A, b }) => Math.abs(b) === 90 && dist(p, [A[1], A[0]]) < 0.15, hint: () => [note([1.3, -1.25], 'swap, then flip sign', 15)] },
    { test: (p, { A, b }) => dist(p, [A[0] + Math.cos(b * DEG), A[1] + Math.sin(b * DEG)]) < 0.15 && Math.abs(norm(p) - 1) > 0.15, hint: () => [circ(1, 'hint'), note([1.3, -1.25], 'turning keeps length', 15)] },
  ],
});

/** The book's shorthand c₁ = cos θ₁, c₁₂ = cos(θ₁ + θ₂): read the tip's x of a two-link arm. Link 2 is shown only by its direction. */
const fkX = (l1: number, l2: number, t1: number, t2: number) => l1 * Math.cos(t1 * DEG) + l2 * Math.cos((t1 + t2) * DEG);
const fkShort = defineProbe<{ l1: number; l2: number; t1: number; t2: number }, number>({
  id: 'kinematics.planar-chain-fk/shorthand-x', concept: 'kinematics.planar-chain-fk', pattern: 'set-value', prompt: 'Decode the shorthand: where is the tip’s x?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const l1 = r.pick([1.5, 2, 2.5]), l2 = r.pick([1, 1.5]), t1 = r.pick([20, 30, 45, 60, 75, 105, 120, 135, 150]), t2 = r.pick([-120, -90, -60, -45, 45, 60, 90, 120]);
      const x = fkX(l1, l2, t1, t2), c1 = l1 * Math.cos(t1 * DEG);
      if (Math.abs(x) < 0.3 || x > 3.4 || x < -3.3) continue;
      if (Math.abs(x - (c1 + l2 * Math.cos(t2 * DEG))) < 0.35 || Math.abs(x - c1) < 0.3 || Math.abs(x - (c1 + l2)) < 0.3) continue;
      return { l1, l2, t1, t2 };
    }
  },
  scene: ({ l1, l2, t1, t2 }) => {
    const E = P(t1 * DEG, l1), u12 = P((t1 + t2) * DEG), lo = Math.min(t1, t1 + t2) * DEG, hi = Math.max(t1, t1 + t2) * DEG;
    return scene2([-3.9, -1.9, 3.9, 3.7],
      { k: 'numberline', from: -3.5, to: 3.5, step: 0.5, role: 'fixed' },
      { k: 'arm', pts: [[0, 0], E], role: 'given' }, seg(E, P(t1 * DEG, l1 + 0.7), 'fixed', 1.4, true),
      { k: 'arrow', from: E, to: [E[0] + 0.65 * u12[0], E[1] + 0.65 * u12[1]], role: 'given', width: 3 },
      wedge(0, t1 * DEG, 0.45, 'accent', `θ₁ = ${t1}°`), arcEl(lo, hi, 0.5, 'accent', `θ₂ = ${t2 > 0 ? '' : '−'}${Math.abs(t2)}°`, E),
      txt(P(t1 * DEG - 0.35, l1 / 2), `l₁ = ${n(l1)}`, 'given', 15), txt([E[0] + 1.2 * u12[0], E[1] + 1.2 * u12[1]], `l₂ = ${n(l2)}`, 'given', 15),
      txt([-2.2, 3.3], 'x = l₁c₁ + l₂c₁₂', 'accent', 19));
  },
  widget: () => ({ k: 'value', min: -3.5, max: 3.5, step: 0.05, start: -3.5, display: 'numberline' }),
  truth: ({ l1, l2, t1, t2 }) => fkX(l1, l2, t1, t2),
  tolerance: 0.1,
  reveal: ({ l1, l2, t1, t2 }) => {
    const E = P(t1 * DEG, l1), T: V2 = [fkX(l1, l2, t1, t2), E[1] + l2 * Math.sin((t1 + t2) * DEG)];
    return [seg(E, T, 'truth', 5), seg(T, [T[0], 0], 'truth', 1.5, true), seg([0, -0.25], [E[0], -0.25], 'truth', 3, false, 'l₁c₁'), seg([E[0], -0.5], [T[0], -0.5], 'truth', 3, false, 'l₂c₁₂'),
      truthPoint([T[0], 0], n(T[0], 2))];
  },
  hints: ({ l1, l2, t1, t2 }) => {
    const E = P(t1 * DEG, l1), lo = Math.min(0, t1 + t2) * DEG, hi = Math.max(0, t1 + t2) * DEG;
    return [
      [ring(E, 0.3), note([-2.2, 2.85], 'c₁₂: which angle?', 14)],
      [seg(E, [E[0] + 0.9, E[1]], 'hint', 2, true), arcEl(lo, hi, 0.55, 'hint', `θ₁ + θ₂ = ${dg(t1 + t2)}`, E), note([2.2, 3.3], 'c₁₂ = cos(θ₁ + θ₂)', 14)],
      [seg([0, -0.25], [E[0], -0.25], 'hint', 4, false, `l₁c₁ = ${n(E[0], 2)}`), hseg(E, [E[0], 0], true)],
      [note([2.2, 2.85], `l₂c₁₂ = ${n(l2)} cos ${dg(t1 + t2)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (v, { l1, l2, t1, t2 }) => Math.abs(v - (l1 * Math.cos(t1 * DEG) + l2 * Math.cos(t2 * DEG))) < 0.1, hint: () => [note([2.2, 2.4], 'c₁₂ = cos(θ₁ + θ₂)', 14)] },
    { test: (v, { l1, t1 }) => Math.abs(v - l1 * Math.cos(t1 * DEG)) < 0.1, hint: () => [note([2.2, 2.4], 'add link 2', 14)] },
    { test: (v, { l1, l2, t1 }) => Math.abs(v - (l1 * Math.cos(t1 * DEG) + l2)) < 0.1, hint: () => [note([2.2, 2.4], 'project link 2 too', 14)] },
  ],
});

// ═════════════ trig.law-of-cosines ═════════════
const locC = (a: number, b: number, C: number) => Math.sqrt(a * a + b * b - 2 * a * b * Math.cos(C * DEG));
/** Two links and the elbow angle: how far is the hand from the shoulder? */
const locReach = defineProbe<{ a: number; b: number; C: number }, number>({
  id: 'trig.law-of-cosines/arm-reach', concept: 'trig.law-of-cosines', pattern: 'set-value', prompt: 'How far is hand from shoulder?', difficulty: 3,
  generate: (r) => ({ a: r.pick([1.5, 2, 2.5, 3]), b: r.pick([1, 1.5, 2, 2.5]), C: r.pick([45, 60, 90, 120, 135, 150]) }),
  scene: ({ a, b, C }) => {
    const E: V2 = [a, 0], H = P(PI - C * DEG, b, E);
    return scene2([-1.0, -1.0, 6.0, 3.2],
      { k: 'arm', pts: [[0, 0], E, H], role: 'given' },
      arcEl(PI - C * DEG, PI, 0.45, 'accent', `${C}°`, E),
      seg([0, 0], H, 'fixed', 2, true), txt([H[0] / 2 - 0.3, H[1] / 2 + 0.3], 'c = ?', 'given', 18),
      txt([a / 2, -0.45], `a = ${n(a)}`, 'given', 16), txt([(E[0] + H[0]) / 2 + 0.55, (E[1] + H[1]) / 2], `b = ${n(b)}`, 'given', 16),
      { k: 'text', at: [0, -0.75], text: 'shoulder', role: 'fixed', size: 13 }, { k: 'text', at: [H[0], H[1] + 0.35], text: 'hand', role: 'fixed', size: 13 });
  },
  widget: ({ a, b }) => ({ k: 'value', min: 0, max: snapTo(a + b + 0.5, 0.5), step: 0.1, start: 0, display: 'slider' }),
  // unsnapped: the slider's nearest step is always within 0.05, and a straight arm (a + b) is always > 0.07 away
  truth: ({ a, b, C }) => locC(a, b, C),
  tolerance: 0.07,
  reveal: ({ a, b, C }) => {
    const H = P(PI - C * DEG, b, [a, 0]), F: V2 = [H[0], 0];
    // the right triangle under the hand: legs a − b cos C and b sin C, so c² = leg² + leg²
    return [seg([0, 0], F, 'truth', 1.5, true, `${n(H[0], 2)}`), seg(F, H, 'truth', 1.5, true, `${n(H[1], 2)}`), seg([0, 0], H, 'truth', 3),
      truthText([H[0] / 2 - 0.6, H[1] / 2 + 0.8], `c ≈ ${n(locC(a, b, C), 2)}`, 18)];
  },
  hints: ({ a, b, C }) => {
    const c = locC(a, b, C), lo = Math.floor(c * 2) / 2, H = P(PI - C * DEG, b, [a, 0]), F: V2 = [H[0], 0];
    return [
      [ring([a, 0], 0.5)],
      [note([3.4, 2.9], C > 90 ? 'more than √(a² + b²)' : C < 90 ? 'less than √(a² + b²)' : 'right angle!', 15)],
      [note([3.4, 2.5], `${n(lo)} < c < ${n(lo + 0.5)}`, 15)],
      [seg([0, -0.2], [F[0], -0.2], 'hint', 3, true), seg([F[0], -0.2], H, 'hint', 3, true), note([F[0] / 2 + 0.9, -0.95], `a − b cos C ≈ ${n(F[0], 2)}`, 14), note([3.4, 1.7], `b sin C ≈ ${n(H[1], 2)}`, 14),
        note([3.4, 1.3], 'c² = leg₁² + leg₂²', 15)],
    ];
  },
  misconceptions: [
    { test: (v, { a, b, C }) => C !== 90 && Math.abs(v - Math.hypot(a, b)) < 0.05, hint: ({ C }) => [note([3.4, 2.9], `${C}° isn't 90°`, 15)] },
    { test: (v, { a, b }) => Math.abs(v - (a + b)) < 0.05, hint: () => [note([3.4, 2.9], 'the elbow bends', 15)] },
    { test: (v, { a, b, C }) => C !== 90 && Math.abs(v - Math.sqrt(a * a + b * b + 2 * a * b * Math.cos(C * DEG))) < 0.05, hint: () => [note([3.4, 2.9], 'minus 2ab cos C', 15)] },
  ],
});

/** Reach c is required: how far must the elbow open? (Elbow up or down both work.) */
const locElbow = defineProbe<{ a: number; b: number; C: number }, number>({
  id: 'trig.law-of-cosines/elbow-angle', concept: 'trig.law-of-cosines', pattern: 'set-angle', prompt: 'Open the elbow to reach c.', difficulty: 3,
  generate: (r) => ({ a: r.pick([1.5, 2, 2.5]), b: r.pick([1, 1.5, 2]), C: r.pick([50, 60, 75, 90, 105, 120, 135]) }),
  scene: ({ a, b, C }) => { const c = locC(a, b, C); return scene2([-a - 1.1, Math.min(-c - 0.3, -b - 0.7), Math.max(b, c - a) + 1.3, Math.max(c + 0.4, b + 0.9)],
    seg([-a, 0], [0, 0], 'given', 10), pt([-a, 0], 'given', undefined, 8), pt([0, 0], 'accent', undefined, 6),
    txt([-a / 2, -0.4], `a = ${n(a)}`, 'given', 16), { k: 'text', at: [-a, -0.45], text: 'shoulder', role: 'fixed', size: 13 },
    txt([-a / 2 + 0.2, b + 0.5], `forearm b = ${n(b)}`, 'given', 16), txt([-a / 2 + 0.2, b + 0.05], `reach c = ${n(c, 2)}`, 'accent', 16)); },
  widget: ({ b }) => ({ k: 'angle', center: [0, 0], radius: b, start: 0 }),
  live: ({ a, b }, p) => { const t = Math.abs(wrap(p)), s = Math.sign(wrap(p)) || 1, lo = Math.min(s * t, s * PI), hi = Math.max(s * t, s * PI);
    return [seg([-a, 0], P(p, b), 'pred', 2, true), wedge(lo, hi, 0.4, 'pred')]; },
  truth: ({ C }) => PI - C * DEG,
  judge: (p, { C }) => { const e = Math.abs(Math.abs(wrap(p)) - (PI - C * DEG)); return { ok: e <= 8 * DEG, err: e }; },
  reveal: ({ a, b, C }) => { const H = P(PI - C * DEG, b); return [seg([0, 0], H, 'truth', 6), seg([-a, 0], H, 'truth', 2, true, `c`), wedge(PI - C * DEG, PI, 0.4, 'truth', `C = ${C}°`)]; },
  hints: ({ a, b, C }) => [
    [ring([0, 0], 0.35)],
    [note([-a / 2, -b - 0.35], C > 90 ? 'c² > a² + b²: wide' : C < 90 ? 'c² < a² + b²: tight' : 'c² vs a² + b²', 14)],
    [wedge(PI - (C + 22) * DEG, PI - (C - 22) * DEG, 1.1, 'hint')],
    [circ(locC(a, b, C), 'hint', [-a, 0]), note([b * 0.6, -b - 0.35], 'reach circle', 14)],
  ],
  misconceptions: [
    { test: (p, { C }) => C !== 90 && Math.abs(Math.abs(wrap(p)) - C * DEG) < 8 * DEG, hint: ({ a }) => [wedge(PI - 0.6, PI, 0.45, 'hint'), note([-a / 2, 0.45], 'C is inside', 14)] },
  ],
});

// ═════════════ trig.waves ═════════════
const WAVE_N = 30;
const waveTs = range(0, 2 * PI, (2 * PI) / (WAVE_N - 1)).slice(0, WAVE_N);
/** A point circles at one radian per second: sketch its height over one turn. */
const waveTrace = defineProbe<{ p0: number }, number[]>({
  id: 'trig.waves/height-trace', concept: 'trig.waves', pattern: 'sketch-curve', prompt: 'Sketch the height over one turn.', difficulty: 2,
  generate: (r) => ({ p0: r.pick([0, 45, 90, 135, 180, 225, 270, 315]) }),
  scene: ({ p0 }) => {
    const C: V2 = [-2.3, 0], s = P(p0 * DEG, 1, C);
    return scene2([-3.6, -1.75, 6.75, 1.75],
      circ(1, 'given', C), pt(C, 'given', undefined, 3), pt(s, 'accent', 'start'),
      arcEl(p0 * DEG + 0.25, p0 * DEG + 1.0, 1.25, 'given', undefined, C), { k: 'arrow', from: P(p0 * DEG + 0.95, 1.25, C), to: P(p0 * DEG + 1.1, 1.25, C), role: 'given' },
      seg([s[0], s[1]], [0, s[1]], 'fixed', 1.4, true),
      seg([0, 0], [2 * PI + 0.2, 0], 'fixed', 1.6), seg([0, -1.35], [0, 1.35], 'fixed', 1.6),
      seg([0, 1], [2 * PI, 1], 'fixed', 1, true), seg([0, -1], [2 * PI, -1], 'fixed', 1, true),
      txt([-0.25, 1], '1', 'fixed', 13), txt([-0.3, -1], '−1', 'fixed', 13),
      txt([PI, -1.5], 'π', 'fixed', 14), txt([2 * PI, -1.5], '2π', 'fixed', 14), txt([6.5, 0.25], 't', 'fixed', 14),
      txt([PI, 1.5], 'height vs time', 'given', 16));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 2 * PI, samples: WAVE_N, yMin: -1.3, yMax: 1.3 }),
  truth: ({ p0 }) => waveTs.map((t) => Math.sin(p0 * DEG + t)),
  reveal: ({ p0 }) => [{ k: 'curve', f: (t) => Math.sin(p0 * DEG + t), from: 0, to: 2 * PI, role: 'truth', width: 3 }, truthPoint([0, Math.sin(p0 * DEG)])],
  hints: ({ p0 }) => {
    const y0 = Math.sin(p0 * DEG), up = Math.cos(p0 * DEG) > 0.01 ? 1 : Math.cos(p0 * DEG) < -0.01 ? -1 : -Math.sign(y0);
    const tTop = (((90 - p0) % 360) + 360) % 360 * DEG, tBot = (((270 - p0) % 360) + 360) % 360 * DEG;
    return [
      [ring(P(p0 * DEG, 1, [-2.3, 0]), 0.2), ring([0, y0], 0.2)],
      [nudge([0.15, y0], [0.85, y0 + up * 0.5], up > 0 ? 'up first' : 'down first')],
      [mark([tTop, 1], 'top'), mark([tBot, -1], 'bottom')],
      [{ k: 'curve', f: (t) => Math.sin(p0 * DEG + t), from: 0, to: PI / 2, role: 'hint', width: 3 }],
    ];
  },
  misconceptions: [
    { test: (p, { p0 }) => rmsOf(p, waveTs.map((t) => Math.cos(p0 * DEG + t))) < 0.32, hint: () => [note([PI, 1.5], 'height, not x', 15)] },
  ],
});

/** The first peak of a sine wave is drawn; where is the next one? */
const wavePeak = defineProbe<{ tp: number }, number>({
  id: 'trig.waves/next-peak', concept: 'trig.waves', pattern: 'place-point', prompt: 'Where is the next peak?', difficulty: 2,
  generate: (r) => ({ tp: r.pick([0.5, 0.8, 1, 1.3, 1.6, 2, 2.4, 2.8]) }),
  scene: ({ tp }) => scene2([-0.8, -2.0, 10.8, 2.3],
    { k: 'numberline', from: 0, to: 10, step: 0.5, role: 'fixed' },
    seg([PI, -0.45], [PI, -0.75], 'fixed', 2), txt([PI, -1.05], 'π', 'fixed', 14),
    seg([2 * PI, -0.45], [2 * PI, -0.75], 'fixed', 2), txt([2 * PI, -1.05], '2π', 'fixed', 14),
    seg([3 * PI, -0.45], [3 * PI, -0.75], 'fixed', 2), txt([3 * PI, -1.05], '3π', 'fixed', 14),
    { k: 'curve', f: (t) => Math.cos(t - tp), from: 0, to: tp + PI / 2, role: 'given', width: 3 },
    pt([tp, 1], 'accent', 'peak'), txt([7.5, 1.5], 'y = sin(t + φ)', 'given', 16)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.05, start: 0, display: 'numberline' }),
  truth: ({ tp }) => tp + 2 * PI,
  tolerance: 0.2,
  reveal: ({ tp }) => [{ k: 'curve', f: (t) => Math.cos(t - tp), from: tp + PI / 2, to: 10, role: 'truth', width: 3 }, truthPoint([tp + 2 * PI, 1], 'next peak'), { k: 'interval', a: tp, b: tp + 2 * PI, y: 1.7, role: 'truth' }],
  hints: ({ tp }) => [
    [ring([tp, 1], 0.3)],
    [nudge([tp + 0.3, 1.25], [tp + 2, 1.25], 'one full turn')],
    [bracket(tp + 2 * PI - 0.6, tp + 2 * PI + 0.6)],
    [{ k: 'interval', a: tp, b: tp + PI, y: 1.7, role: 'hint' }, note([tp + PI / 2, 2.0], 'half turn = π', 14)],
  ],
  misconceptions: [
    { test: (v, { tp }) => Math.abs(v - (tp + PI)) < 0.25, hint: ({ tp }) => [mark([tp + PI, -1], 'trough'), note([tp + PI, -1.5], 'a trough, not peak', 14)] },
    { test: (v, { tp }) => Math.abs(v - (tp + 2)) < 0.25 || Math.abs(v - 2 * tp) < 0.25, hint: () => [note([7.5, -1.6], 'period is 2π', 15)] },
  ],
});

// ═════════════ trig.small-angle ═════════════
/** Near θ = 0 the arc and the height almost agree (and the x barely moves from 1); for a big θ they clearly do not. */
const ZOOM: readonly [number, number, number, number] = [0.3, -0.21, 1.3, 0.36];
const ZOOM_BIG: readonly [number, number, number, number] = [-0.25, -0.4, 1.6, 1.15];
const zoomBase = (th: number, arcLabel: string, big = false): El2[] => [
  big ? { k: 'grid', step: 0.1, role: 'fixed', labels: 2 } : { k: 'grid', step: 0.05, role: 'fixed' },
  big ? arcEl(-0.2, 1.75, 1, 'fixed') : arcEl(-0.25, 0.4, 1, 'fixed'), seg([0, 0], [1.25, 0], 'fixed', 1.4), seg([0, 0], P(th), 'given', 2),
  arcEl(0, th, 1, 'accent'), big ? txt(P(th / 2, 1.17), arcLabel, 'accent', 14) : txt([1.1, Math.max(th / 2, 0.035)], arcLabel, 'accent', 14), pt(P(th), 'given'),
];
const smallHeight = defineProbe<{ th: number; fn: 'sin' | 'cos'; big: boolean }, number>({
  id: 'trig.small-angle/height', concept: 'trig.small-angle', pattern: 'set-value', prompt: 'Estimate it for this angle.', difficulty: 2,
  generate: (r) => {
    // 30% of items: a clearly not-small angle, where sin θ ≈ θ fails
    if (r() < 0.3) return { fn: 'sin' as const, th: r.pick([0.6, 0.9, 1.2]), big: true };
    const fn = r.pick(['sin', 'sin', 'cos'] as const);
    return { fn, th: snapTo(fn === 'sin' ? r.uniform(0.08, 0.25) : r.uniform(0.05, 0.15), 0.01), big: false };
  },
  scene: ({ th, fn, big }) => {
    const p = P(th);
    return big
      ? scene2(ZOOM_BIG, ...zoomBase(th, `arc ${n(th)}`, true), seg([p[0], 0], p, 'fixed', 3, true),
        txt([1.2, 1.02], `θ = ${n(th)} rad`, 'given', 18), txt([1.2, 0.88], 'sin θ = ?', 'accent', 18))
      : scene2(ZOOM, ...zoomBase(th, `arc ${n(th)}`),
        fn === 'sin' ? seg([p[0], 0], p, 'fixed', 3, true) : seg([0, -0.04], [p[0], -0.04], 'fixed', 3, true),
        txt([0.55, 0.3], `θ = ${n(th)} rad`, 'given', 18), txt([0.55, 0.23], `${fn} θ = ?`, 'accent', 18));
  },
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.01, start: 0, display: 'slider' }),
  truth: ({ th, fn }) => snapTo(fn === 'sin' ? Math.sin(th) : Math.cos(th), 0.01),
  judge: (v, { th, fn, big }) => { const e = Math.abs(v - snapTo(fn === 'sin' ? Math.sin(th) : Math.cos(th), 0.01)); return { ok: e <= (big ? 0.02 : 0.015), err: e }; },
  reveal: ({ th, fn, big }) => {
    const p = P(th);
    if (big) return [seg([p[0], 0], p, 'truth', 3), truthText([p[0] - 0.14, p[1] / 2], n(Math.sin(th), 2), 16), truthText([1.4, 0.15], `arc ${n(th)} > ${n(Math.sin(th), 2)}`, 15)];
    return fn === 'sin' ? [seg([p[0], 0], p, 'truth', 3), truthText([p[0] - 0.09, p[1] / 2 + 0.01], n(Math.sin(th), 3), 16)] : [seg([0, -0.04], [p[0], -0.04], 'truth', 3), truthText([0.5, -0.12], n(Math.cos(th), 3), 16)];
  },
  hints: ({ th, fn, big }) => {
    const p = P(th), v = fn === 'sin' ? Math.sin(th) : Math.cos(th), lo = Math.floor(v * 20) / 20;
    if (big) return [
      [ring([p[0], p[1] / 2], 0.2)],
      [nudge([p[0] - 0.1, p[1] * 0.95], [p[0] - 0.1, p[1] * 0.55], 'shorter than arc')],
      [note([1.4, 0.7], `${n(lo, 2)} to ${n(lo + 0.05, 2)}`, 15)],
      [hseg(p, [0, p[1]], true), note([1.4, 0.58], 'read across', 15)],
    ];
    return [
      fn === 'sin' ? [ring([p[0], p[1] / 2], Math.max(0.06, th * 0.6))] : [ring([0.85, -0.04], 0.07)],
      fn === 'sin' ? [nudge([1.17, 0.005], [1.17, th], 'like the arc')] : [nudge([0.6, -0.075], [p[0] - 0.01, -0.075], 'nearly 1')],
      [note([0.5, -0.12], `${n(lo, 2)} to ${n(lo + 0.05, 2)}`, 15)],
      [note([0.5, -0.175], fn === 'sin' ? 'sin θ ≈ θ' : 'cos θ ≈ 1', 15)],
    ];
  },
  misconceptions: [
    { test: (v, { th, big }) => big && Math.abs(v - th) < 0.03, hint: () => [note([1.4, 0.84], 'not small now', 15)] },
    { test: (v, { fn }) => fn === 'sin' && v < 0.02, hint: ({ big }) => [note(big ? [1.4, 0.84] : [1.05, 0.3], 'small, not zero', 15)] },
    { test: (v, { th, fn }) => fn === 'cos' && Math.abs(v - th) < 0.02, hint: () => [note([1.05, 0.3], 'that is sin θ', 15)] },
    { test: (v, { th, fn, big }) => fn === 'sin' && Math.abs(v - Math.cos(th)) < 0.02 && Math.abs(Math.cos(th) - Math.sin(th)) > 0.05, hint: ({ big }) => [note(big ? [1.4, 0.84] : [1.05, 0.3], 'that is cos θ', 15)] },
  ],
});

/** Zoomed near 0, no reference line: which curve is sin θ (slope 1, nearly straight) or cos θ (flat at 0, dipping)? */
type SmallCurve = 'sin' | 'half' | 'up' | 'down' | 'cos' | 'flat' | 'drop' | 'steep';
const SMALL_F: Record<SmallCurve, (t: number) => number> = {
  sin: Math.sin, half: (t) => t / 2, up: (t) => t + t * t, down: (t) => t - t * t,
  cos: Math.cos, flat: () => 1, drop: (t) => 1 - 0.5 * t, steep: (t) => 1 - 2 * t * t,
};
const smallGraph = (fn: 'sin' | 'cos', c: SmallCurve): Scene2 => scene2(fn === 'sin' ? [-0.07, -0.07, 0.47, 0.66] : [-0.07, -0.07, 0.47, 1.1],
  { k: 'grid', step: 0.1, role: 'fixed', labels: 2 },
  { k: 'curve', f: SMALL_F[c], from: 0, to: 0.42, role: 'accent', width: 3.5 });
const smallPick = defineProbe<{ fn: 'sin' | 'cos'; options: SmallCurve[]; answer: number }, number>({
  id: 'trig.small-angle/zoom-graph', concept: 'trig.small-angle', pattern: 'pick-picture', prompt: 'Zoomed near 0: which graph is it?', difficulty: 2,
  generate: (r) => {
    const fn = r.pick(['sin', 'cos'] as const);
    const { options, answer } = fn === 'sin' ? shuffled<SmallCurve>(r, 'sin', ['half', 'up', 'down']) : shuffled<SmallCurve>(r, 'cos', ['flat', 'drop', 'steep']);
    return { fn, options, answer };
  },
  scene: ({ fn }) => scene2(ZOOM, ...zoomBase(0.3, 'arc θ'),
    fn === 'sin' ? seg([Math.cos(0.3), 0], P(0.3), 'given', 3) : seg([0, -0.04], [Math.cos(0.3), -0.04], 'given', 3),
    txt([0.55, 0.3], fn === 'sin' ? 'graph of sin θ' : 'graph of cos θ', 'accent', 18)),
  widget: ({ fn, options }) => ({ k: 'choice', options: options.map((c) => smallGraph(fn, c)), tall: fn === 'cos' }),
  truth: ({ answer }) => answer,
  reveal: ({ fn }) => fn === 'sin'
    ? [seg([Math.cos(0.3), 0], P(0.3), 'truth', 4), truthText([0.5, -0.12], 'sin 0.3 ≈ 0.296', 16)]
    : [seg([0, -0.04], [Math.cos(0.3), -0.04], 'truth', 4), truthText([0.5, -0.12], 'cos 0.3 ≈ 0.955', 16)],
  hints: ({ fn }) => fn === 'sin'
    ? [[ring([Math.cos(0.3), 0.15], 0.17)], [nudge([1.17, 0.005], [1.17, 0.3], 'height ≈ arc')], [note([0.5, -0.12], 'slope 1, nearly straight', 14)], [note([0.5, -0.175], 'sin 0.3 ≈ 0.30', 14)]]
    : [[ring([0.8, -0.04], 0.08)], [nudge([0.6, -0.075], [0.94, -0.075], 'x ≈ 1')], [note([0.5, -0.12], 'flat, then dips', 14)], [note([0.5, -0.175], 'cos 0.3 ≈ 0.96', 14)]],
  misconceptions: [
    { test: (p, { fn, options }) => fn === 'cos' && options[p] === 'flat', hint: () => [note([1.05, 0.3], 'it dips a little', 14)] },
    { test: (p, { fn, options }) => fn === 'cos' && options[p] === 'drop', hint: () => [note([1.05, 0.3], 'flat at 0', 14)] },
    { test: (p, { fn, options }) => fn === 'cos' && options[p] === 'steep', hint: () => [note([1.05, 0.3], 'dips too fast', 14)] },
    { test: (p, { fn, options }) => fn === 'sin' && options[p] === 'half', hint: () => [note([1.05, 0.3], 'height ≈ arc', 14)] },
    { test: (p, { fn, options }) => fn === 'sin' && (options[p] === 'up' || options[p] === 'down'), hint: () => [note([1.05, 0.3], 'nearly straight', 14)] },
  ],
});

// ═════════════ trig.polar ═════════════
const polarGrid = (R: number): El2[] => [
  ...range(1, R, 1).map((k) => circ(k, 'fixed')),
  ...range(0, 330, 30).map((a) => seg([0, 0], P(a * DEG, R + 0.2), 'fixed', 1)),
  ...range(1, R, 1).map((k): El2 => ({ k: 'text', at: [k - 0.12, -0.2], text: String(k), role: 'fixed', size: 12 })),
  { k: 'text', at: [R + 0.45, 0], text: '0°', role: 'fixed', size: 13 }, { k: 'text', at: [0, R + 0.4], text: '90°', role: 'fixed', size: 13 },
  { k: 'text', at: [-R - 0.5, 0], text: '180°', role: 'fixed', size: 13 }, { k: 'text', at: [0, -R - 0.4], text: '270°', role: 'fixed', size: 13 },
];
/** Given (r, θ), place the point. */
const polarPlace = defineProbe<{ r: number; d: number }, V2>({
  id: 'trig.polar/place', concept: 'trig.polar', pattern: 'place-point', prompt: 'Place the point (r, θ).', difficulty: 2,
  generate: (r) => ({ r: r.pick([1, 1.5, 2, 2.5, 3]), d: r.pick([30, 45, 60, 120, 135, 150, 210, 225, 240, 300, 315, 330, 90, 180, 270]) }),
  scene: ({ r, d }) => scene2([-4.1, -3.8, 4.1, 3.8], ...polarGrid(3), pt([0, 0], 'given', undefined, 4), txt([-2.9, 3.45], `(${n(r)}, ${d}°)`, 'accent', 22)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  truth: ({ r, d }) => P(d * DEG, r),
  tolerance: 0.2,
  reveal: ({ r, d }) => [{ k: 'arrow', from: [0, 0], to: P(d * DEG, r), role: 'truth', width: 3, label: `r = ${n(r)}` }, wedge(0, d * DEG, 0.5, 'truth'), truthPoint(P(d * DEG, r))],
  hints: ({ r, d }) => [
    [ring([0, 0], 0.3)],
    [nudge([0, 0], P(d * DEG, 0.9), `turn ${d}°`)],
    [circ(r, 'hint'), note([-2.9, -3.45], `r = ${n(r)} ring`, 15)],
    [hseg([0, 0], P(d * DEG, 3.3), true)],
  ],
  misconceptions: [
    { test: (p, { r, d }) => d % 180 !== 0 && dist(p, P(-d * DEG, r)) < 0.25, hint: () => [note([-2.9, -3.45], 'θ goes ↺', 16)] },
    { test: (p, { r, d }) => nearAng(Math.atan2(p[1], p[0]), d * DEG, 8 * DEG) && Math.abs(norm(p) - r) > 0.3, hint: ({ r }) => [circ(r, 'hint'), note([-2.9, -3.45], `distance ${n(r)}`, 15)] },
    { test: (p, { r, d }) => dist(p, [r, d / 90]) < 0.25, hint: () => [note([-2.9, -3.45], 'r out, θ around', 15)] },
  ],
});

/** Polar to Cartesian on a plain square grid (no rings, no spokes): x = r cos θ, y = r sin θ. */
const polarXY = defineProbe<{ r: number; d: number }, V2>({
  id: 'trig.polar/to-xy', concept: 'trig.polar', pattern: 'place-point', prompt: 'Place the point on the square grid.', difficulty: 3,
  generate: (r) => ({ r: r.pick([1.5, 2, 2.5, 3]), d: r.pick([20, 30, 60, 70, 110, 120, 150, 160, 200, 210, 240, 250, 290, 300, 330, 340]) }),
  scene: ({ r, d }) => scene2([-3.6, -3.6, 3.6, 4.3], { k: 'grid', step: 0.5, role: 'fixed', labels: 2 }, pt([0, 0], 'given', undefined, 4),
    txt([-1.7, 3.95], `r = ${n(r)}, θ = ${d}°`, 'accent', 20)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  truth: ({ r, d }) => P(d * DEG, r),
  tolerance: 0.15,
  reveal: ({ r, d }) => {
    const q = P(d * DEG, r);
    return [seg([0, 0], [q[0], 0], 'truth', 3, false, `x = ${n(q[0], 2)}`), seg([q[0], 0], q, 'truth', 3, false, `y = ${n(q[1], 2)}`),
      { k: 'arrow', from: [0, 0], to: q, role: 'truth', width: 2, label: `r = ${n(r)}` }, wedge(0, d * DEG, 0.45, 'truth'), truthPoint(q)];
  },
  hints: ({ r, d }) => {
    const c = Math.cos(d * DEG), s = Math.sin(d * DEG), u = P(d * DEG);
    return [
      [ring([0, 0], 0.3), note([-2.4, -3.25], 'x first, then y', 15)],
      [nudge([0, -0.3], [Math.sign(c) * 1.2, -0.3], c > 0 ? 'right' : 'left'), nudge([-0.3, 0], [-0.3, Math.sign(s) * 1.2], s > 0 ? 'up' : 'down')],
      [circ(1, 'hint', [0, 0], true), mark(u), hseg(u, [u[0], 0], true), hseg(u, [0, u[1]], true), note([2.3, -3.25], `times ${n(r)}`, 15)],
      [hseg([0, 0], P(d * DEG, r + 0.5), true), note([-2.4, 3.45], `x = ${n(r)} cos ${d}°`, 15), note([2.3, 3.45], `y = ${n(r)} sin ${d}°`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { r, d }) => dist(p, [r * Math.sin(d * DEG), r * Math.cos(d * DEG)]) < 0.15, hint: () => [note([2.3, -3.25], 'x uses cos', 15)] },
    { test: (p, { d }) => dist(p, P(d * DEG)) < 0.15, hint: () => [note([2.3, -3.25], 'times r', 15)] },
    { test: (p, { r, d }) => dist(p, P(-d * DEG, r)) < 0.15, hint: () => [note([2.3, -3.25], 'θ goes ↺', 15)] },
  ],
});

// ═════════════ trig.euler-formula ═════════════
const EUL: readonly [number, number][] = [[1, 3], [2, 3], [1, 1], [-1, 2], [3, 4], [5, 4], [1, 6], [5, 6], [-1, 4], [-2, 3], [3, 2], [-5, 6]];
const complexAxes = (): El2[] => [
  { k: 'text', at: [1.62, -0.13], text: 'Re', role: 'fixed', size: 14 }, { k: 'text', at: [0.2, 1.32], text: 'Im', role: 'fixed', size: 14 },
  { k: 'text', at: [1.12, -0.13], text: '1', role: 'fixed', size: 13 }, { k: 'text', at: [0.12, 1.1], text: 'i', role: 'fixed', size: 13 },
];
/** Where does e^(iθ) sit in the complex plane? */
const eulerPlace = defineProbe<{ k: number; d: number }, V2>({
  id: 'trig.euler-formula/place', concept: 'trig.euler-formula', pattern: 'place-point', prompt: 'Place e^(iθ) in the plane.', difficulty: 2,
  generate: (r) => { const [k, d] = r.pick(EUL); return { k, d }; },
  scene: ({ k, d }) => scene2([-1.8, -1.45, 1.8, 1.45], GRID, circ(1, 'fixed', [0, 0], true), ...complexAxes(), pt([0, 0], 'given', undefined, 4),
    txt([-1.25, 1.25], `θ = ${piLabel(k, d)}`, 'accent', 20)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  truth: ({ k, d }) => P((k * PI) / d),
  reveal: ({ k, d }) => { const th = (k * PI) / d; return [{ k: 'arrow', from: [0, 0], to: P(th), role: 'truth', width: 3 }, wedge(0, th, 0.3, 'truth'), truthPoint(P(th), 'cos θ + i sin θ')]; },
  hints: ({ k, d }) => {
    const th = (k * PI) / d;
    return [
      [ring([1, 0], 0.18), note([1.35, 0.25], 'e⁰ = 1', 14)],
      [...turnHint(Math.sign(th) * 0.05, th > 0 ? 1 : -1), note([1.45, Math.sign(th) * 0.95], th > 0 ? '↺' : '↻', 22)],
      [wedge(th - 22 * DEG, th + 22 * DEG, 1.1, 'hint')],
      [hseg([0, -0.04], [Math.cos(th), -0.04], false, 'cos θ'), note([-1.25, -1.25], 'real part', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { k, d }) => Math.abs(p[1]) < 0.15 && Math.abs(Math.sin((k * PI) / d)) > 0.3, hint: () => [...turnHint(0.05, 1), note([-1.25, -1.25], 'i makes it turn', 15)] },
    { test: (p, { k, d }) => nearAng(Math.atan2(p[1], p[0]), (k * PI) / d) && Math.abs(norm(p) - 1) > 0.2, hint: () => [circ(1, 'hint'), note([-1.25, -1.25], 'length stays 1', 15)] },
    { test: (p, { k, d }) => Math.abs(Math.sin((k * PI) / d)) > 0.2 && dist(p, P((-k * PI) / d)) < 0.2, hint: () => [note([-1.25, -1.25], '+θ turns ↺', 15)] },
  ],
});

/** w = e^(iθ) is drawn; where is w² (or w³)? Multiplying adds angles. */
const eulerPower = defineProbe<{ d: number; k: 2 | 3 }, V2>({
  id: 'trig.euler-formula/power', concept: 'trig.euler-formula', pattern: 'place-point', prompt: 'Where does the power land?', difficulty: 3,
  generate: (r) => { let d = 0, k: 2 | 3 = 2; do { d = r.pick([30, 40, 50, 60, 70, 80, 100, 110, 120]); k = r.pick([2, 3] as const); } while (d * k > 330); return { d, k }; },
  scene: ({ d, k }) => scene2([-1.8, -1.45, 1.8, 1.45], GRID, circ(1, 'fixed', [0, 0], true), ...complexAxes(),
    seg([0, 0], P(d * DEG), 'given', 2.5), wedge(0, d * DEG, 0.3, 'given', `${d}°`), pt(P(d * DEG), 'accent', 'w = e^(iθ)'),
    txt([-1.3, 1.25], `w${k === 2 ? '²' : '³'} = ?`, 'accent', 22)),
  widget: ({ d }) => ({ k: 'point', start: P(d * DEG), snap: 0.05 }),
  truth: ({ d, k }) => P(k * d * DEG),
  reveal: ({ d, k }) => [{ k: 'arrow', from: [0, 0], to: P(k * d * DEG), role: 'truth', width: 3 }, arcEl(0, k * d * DEG, 0.45, 'truth', `${k * d}°`), truthPoint(P(k * d * DEG), `w${k === 2 ? '²' : '³'}`)],
  hints: ({ d, k }) => [
    [ring(P(d * DEG), 0.2)],
    [arcEl(d * DEG, (d + 12) * DEG, 1.22, 'hint'), nudge(P((d + 12) * DEG, 1.22), P((d + 20) * DEG, 1.22), 'angles add')],
    [wedge((k * d - 20) * DEG, (k * d + 20) * DEG, 1.1, 'hint')],
    k === 3 ? [mark(P(2 * d * DEG), 'w²'), hseg([0, 0], P(2 * d * DEG), true)] : [note([1.25, -1.25], `${d}° + ${d}°`, 16)],
  ],
  misconceptions: [
    { test: (p, { d, k }) => dist(p, P(d * DEG, k)) < 0.3 || norm(p) > 1.4, hint: () => [circ(1, 'hint'), note([1.25, -1.25], '|w| = 1 stays', 15)] },
    { test: (p, { d, k }) => dist(p, P((d + k) * DEG)) < 0.15 && k * d !== d + k, hint: () => [note([1.25, -1.25], 'angles add', 15)] },
  ],
});

// ═════════════ trig.tan-half-angle ═════════════
const halfPt = (x: number): V2 => [(1 - x * x) / (1 + x * x), (2 * x) / (1 + x * x)];
const HALF_XS = [0.25, 0.5, 0.75, 1, 1.5, 2, -0.25, -0.5, -0.75, -1.5, -2] as const;
/** x = tan(θ/2) is marked on the y-axis; compute sin θ = 2x/(1 + x²). */
const halfSin = defineProbe<{ x: number }, number>({
  id: 'trig.tan-half-angle/sin-from-x', concept: 'trig.tan-half-angle', pattern: 'set-value', prompt: 'Set sin θ from x.', difficulty: 3,
  generate: (r) => ({ x: r.pick(HALF_XS) }),
  scene: ({ x }) => {
    const xe = Math.max((1 - x * x) / (1 + x * x), 0) + 0.15;
    return scene2([-2.6, -2.45, 2.6, 2.45], GRID, circ(1), seg([0, -2.3], [0, 2.3], 'fixed', 1.4),
      pt([-1, 0], 'given', 'S'), seg([-1, 0], [xe, x * (xe + 1)], 'given', 2),
      pt([0, x], 'accent', `x = ${n(x)}`, 8),
      txt([1.55, x > 0 ? -1.7 : 1.7], 'sin θ = 2x/(1 + x²)', 'given', 16), txt([1.55, x > 0 ? -2.15 : 2.15], 'x = tan(θ/2)', 'fixed', 14));
  },
  widget: () => ({ k: 'value', min: -1, max: 1, step: 0.01, start: 0, display: 'slider' }),
  truth: ({ x }) => snapTo((2 * x) / (1 + x * x), 0.01),
  tolerance: 0.02,
  reveal: ({ x }) => { const p = halfPt(x); return [seg([p[0], 0], p, 'truth', 3), truthPoint(p, `sin θ = ${n(p[1], 2)}`)]; },
  hints: ({ x }) => {
    const s = (2 * x) / (1 + x * x), lo = Math.floor(s * 10) / 10, ty = x > 0 ? -1.25 : 1.25;
    return [
      [ring([0, x], 0.22)],
      [note([-1.6, ty], x > 0 ? 'x > 0: sin > 0' : 'x < 0: sin < 0', 14)],
      [note([-1.6, ty - Math.sign(x) * 0.4], `${n(lo, 1)} to ${n(lo + 0.1, 1)}`, 14)],
      [note([-1.6, ty - Math.sign(x) * 0.8], `${n(2 * x)} ÷ ${n(1 + x * x, 4)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (v, { x }) => Math.abs(x) < 1 && Math.abs(v - x) < 0.02, hint: () => [note([-1.6, 2.15], 'x is not sin θ', 14)] },
    { test: (v, { x }) => Math.abs(x) !== 1 && Math.abs(v - (1 - x * x) / (1 + x * x)) < 0.02, hint: () => [note([-1.6, 2.15], 'that is cos θ', 14)] },
  ],
});

/** Sketch one of the half-angle curves (picked per seed): x = tan(θ/2) against θ, θ = 2 atan x, or sin θ / cos θ against x. */
const HALF_N = 30;
type HalfMode = 'x' | 'th' | 'sin' | 'cos';
interface HalfK { mode: HalfMode; W: number }  // W: half-width of the window (θ in degrees for 'x', x otherwise)
/** World x → world y. 'x': world x = θ/40; 'th': world y = θ°/40; 'sin'/'cos': world y = 3·value. */
const halfF = ({ mode }: HalfK) => (w: number): number =>
  mode === 'x' ? Math.tan((w * 40 * DEG) / 2) : mode === 'th' ? (2 * Math.atan(w)) / DEG / 40 : mode === 'sin' ? (6 * w) / (1 + w * w) : (3 * (1 - w * w)) / (1 + w * w);
const halfEnd = ({ mode, W }: HalfK) => (mode === 'x' ? W / 40 : W);
const halfYs = ({ mode }: HalfK) => (mode === 'x' || mode === 'th' ? 5 : 3.6);
const halfXsOf = (k: HalfK) => range(-halfEnd(k), halfEnd(k), (2 * halfEnd(k)) / (HALF_N - 1)).slice(0, HALF_N);
const HALF_TITLE: Record<HalfMode, string> = { x: 'x = tan(θ/2)', th: 'θ = 2 atan x', sin: 'sin θ = 2x/(1 + x²)', cos: 'cos θ = (1 − x²)/(1 + x²)' };
const halfSketch = defineProbe<HalfK, number[]>({
  id: 'trig.tan-half-angle/sketch-x', concept: 'trig.tan-half-angle', pattern: 'sketch-curve', prompt: 'Sketch the curve named at the top.', difficulty: 3,
  generate: (r) => {
    const mode = r.pick(['x', 'th', 'sin', 'cos'] as const);
    return { mode, W: mode === 'x' ? r.pick([120, 140, 150]) : r.pick([3, 4]) };
  },
  scene: (k) => {
    const E = halfEnd(k), Y = halfYs(k), deg = k.mode === 'x', yDeg = k.mode === 'th';
    const xt = deg ? [-90, -45, 45, 90].map((a) => a / 40) : range(-k.W, k.W, 1).filter((x) => x !== 0);
    const yt = deg ? [-4, -3, -2, -1, 1, 2, 3, 4] : yDeg ? [-180, -135, -90, -45, 45, 90, 135, 180].map((a) => a / 40) : [-3, -1.5, 1.5, 3];
    const yl: [number, string][] = deg ? [-4, -2, -1, 1, 2, 4].map((y) => [y, n(y)]) : yDeg ? [-180, -90, 90, 180].map((a) => [a / 40, dg(a)]) : [[-3, '−1'], [-1.5, '−0.5'], [1.5, '0.5'], [3, '1']];
    const xl: [number, string][] = deg ? [[-90 / 40, dg(-90)], [90 / 40, dg(90)], [-E, dg(-k.W)], [E, dg(k.W)]] : range(-k.W, k.W, 1).filter((x) => x !== 0).map((x) => [x, n(x)]);
    return scene2([-E - 0.85, -Y - 0.45, E + 0.85, Y + 0.45],
      seg([-E - 0.2, 0], [E + 0.2, 0], 'fixed', 1.6), seg([0, -Y + 0.1], [0, Y + 0.1], 'fixed', 1.6),
      ...xt.map((x) => seg([x, -0.1], [x, 0.1], 'fixed', 1.6)), ...xl.map(([x, t]) => txt([x, -0.4], t, 'fixed', 13)),
      ...yt.map((y) => seg([-0.1, y], [0.1, y], 'fixed', 1.6)), ...yl.map(([y, t]) => txt([yDeg ? -0.55 : -0.42, y], t, 'fixed', 13)),
      txt([E + 0.4, 0.4], deg ? 'θ' : 'x', 'fixed', 15), txt([0.6, Y + 0.1], deg ? 'x' : yDeg ? 'θ' : k.mode === 'sin' ? 'sin θ' : 'cos θ', 'fixed', 15),
      txt([-E / 2 - 0.2, Y - 0.35], HALF_TITLE[k.mode], 'accent', 20));
  },
  widget: (k) => ({ k: 'sketch', from: -halfEnd(k), to: halfEnd(k), samples: HALF_N, yMin: -halfYs(k), yMax: halfYs(k) }),
  truth: (k) => halfXsOf(k).map(halfF(k)),
  tolerance: 0.4,
  reveal: (k) => {
    const f = halfF(k), E = halfEnd(k);
    const marks: [V2, string][] = k.mode === 'x' ? [[[90 / 40, 1], '(90°, 1)'], [[-90 / 40, -1], '']] : k.mode === 'th' ? [[[1, 90 / 40], '(1, 90°)'], [[-1, -90 / 40], '']]
      : k.mode === 'sin' ? [[[1, 3], '(1, 1)'], [[-1, -3], '']] : [[[1, 0], '(1, 0)'], [[-1, 0], ''], [[0, 3], '(0, 1)']];
    return [{ k: 'curve', f, from: -E, to: E, role: 'truth', width: 3 }, ...marks.map(([at, l]) => truthPoint(at, l || undefined))];
  },
  hints: (k) => {
    const f = halfF(k), E = halfEnd(k), Y = halfYs(k), nx = -E / 2 - 0.2, part = (a: number, b: number): El2 => ({ k: 'curve', f, from: a, to: b, role: 'hint', width: 3 });
    switch (k.mode) {
      case 'x': return [
        [ring([0, 0], 0.3), note([1.1, -0.75], 'θ = 0: x = 0', 14)],
        [nudge([-1.2, -0.9], [1.2, 0.9], 'rises')],
        [mark([90 / 40, 1], 'tan 45° = 1'), mark([-90 / 40, -1])],
        [part(-60 / 40, 60 / 40), note([2.4, -4.6], 'steep near 180°', 14)],
      ];
      case 'th': return [
        [ring([0, 0], 0.3), note([1.2, -0.75], 'x = 0: θ = 0', 14)],
        [nudge([-0.8, -1.2], [0.8, 1.2], 'rises')],
        [mark([1, 90 / 40], 'x = 1: 90°'), mark([-1, -90 / 40])],
        [part(-1, 1), note([E / 2, -4.6], 'flattens near 180°', 14)],
      ];
      case 'sin': return [
        [ring([0, 0], 0.3), note([1.4, -0.75], 'x = 0: sin θ = 0', 14)],
        [nudge([0.15, 0.3], [0.7, 2.3], 'rises first')],
        [mark([1, 3], 'top at x = 1'), mark([-1, -3])],
        [part(-1, 1), note([E / 2 + 0.3, -Y + 0.35], 'then back toward 0', 14)],
      ];
      case 'cos': return [
        [ring([0, 3], 0.3), note([1.6, 3.3], 'x = 0: cos θ = 1', 14)],
        [nudge([0.3, 2.7], [1.1, 0.7], 'falls both ways')],
        [mark([1, 0], 'x = ±1: 0'), mark([-1, 0])],
        [part(-1, 1), note([E / 2 + 0.3, -Y + 0.35], 'toward −1', 14)],
      ];
    }
  },
  misconceptions: [
    { test: (p, k) => k.mode === 'x' && rmsOf(p, halfXsOf(k).map((w) => w / (90 / 40))) < rmsOf(p, halfXsOf(k).map(halfF(k))), hint: () => [note([2.4, -4.6], 'steep near 180°', 14)] },
    { test: (p, k) => k.mode === 'th' && rmsOf(p, halfXsOf(k).map((w) => Math.max(-4.5, Math.min(4.5, (90 * w) / 40)))) < rmsOf(p, halfXsOf(k).map(halfF(k))), hint: (k) => [note([halfEnd(k) / 2, -4.6], 'never past 180°', 14)] },
    { test: (p, k) => k.mode === 'sin' && rmsOf(p, halfXsOf(k).map(halfF({ mode: 'cos', W: k.W }))) < rmsOf(p, halfXsOf(k).map(halfF(k))), hint: (k) => [note([halfEnd(k) / 2 + 0.3, 2.4], 'that is cos θ', 14)] },
    { test: (p, k) => k.mode === 'cos' && rmsOf(p, halfXsOf(k).map(halfF({ mode: 'sin', W: k.W }))) < rmsOf(p, halfXsOf(k).map(halfF(k))), hint: (k) => [note([-halfEnd(k) / 2 - 0.3, -2.4], 'that is sin θ', 14)] },
  ],
});

/** x is marked on the y-axis: place the circle point it names (the line from (−1, 0) through x). */
const halfPlace = defineProbe<{ x: number }, V2>({
  id: 'trig.tan-half-angle/x-to-point', concept: 'trig.tan-half-angle', pattern: 'place-point', prompt: 'Place the circle point for this x.', difficulty: 3,
  generate: (r) => ({ x: r.pick([0.25, 0.5, 0.75, 1, 1.5, 2, -0.25, -0.5, -0.75, -1, -1.5, -2]) }),
  scene: ({ x }) => scene2([-2.3, -2.4, 2.3, 2.4], GRID, circ(1), seg([0, -2.3], [0, 2.3], 'fixed', 1.4),
    pt([-1, 0], 'given', 'S (−1, 0)'), pt([0, x], 'accent', `x = ${n(x)}`, 8), txt([-1.55, x > 0 ? -2.05 : 2.05], 'x = tan(θ/2)', 'given', 16)),
  widget: () => ({ k: 'point', start: [0.5, 0], snap: 0.05 }),
  truth: ({ x }) => halfPt(x),
  reveal: ({ x }) => { const p = halfPt(x), far = Math.max(1, p[0]) + 0.3; return [seg([-1, 0], [far, x * (far + 1)], 'truth', 2), wedge(0, 2 * Math.atan(x), 0.3, 'truth', `θ = ${dg((2 * Math.atan(x)) / DEG)}`), truthPoint(p)]; },
  hints: ({ x }) => {
    const th = 2 * Math.atan(x), far = Math.max(1, halfPt(x)[0]) + 0.3;
    return [
      [ring([-1, 0], 0.18), ring([0, x], 0.18)],
      [nudge([-1, 0], [-0.55, x * 0.45], 'line from S')],
      [wedge(th - 22 * DEG, th + 22 * DEG, 1.1, 'hint')],
      [hseg([-1, 0], [far, x * (far + 1)], true)],
    ];
  },
  misconceptions: [
    { test: (p, { x }) => dist(p, P(Math.atan(x))) < 0.15, hint: ({ x }) => [note([1.4, x > 0 ? -2.05 : 2.05], 'θ is double', 15)] },
    { test: (p, { x }) => dist(p, [0, x]) < 0.15, hint: () => [circ(1, 'hint'), note([1.4, 2.05], 'on the circle', 15)] },
  ],
});

/** a cos θ + b sin θ = c, as a line cutting the circle: the line from S = (−1, 0) through a crossing hits the y-axis at x = tan(θ/2),
 *  a root of (a + c)x² − 2bx + (c − a) = 0. Aim at the upper crossing. */
const lineRoots = (a: number, b: number, c: number): [number, number] => {
  const D = Math.sqrt(a * a + b * b - c * c);
  return [(b + D) / (a + c), (b - D) / (a + c)].sort((u, v) => v - u) as [number, number];
};
const trigLin = (a: number, b: number, c: number): string => {
  const term = (k: number, f: string, first: boolean) => (k === 0 ? '' : `${first ? (k < 0 ? '−' : '') : k < 0 ? ' − ' : ' + '}${Math.abs(k) === 1 ? '' : `${Math.abs(k)} `}${f}`);
  return `${term(a, 'cos θ', true)}${term(b, 'sin θ', a === 0)} = ${n(c)}`;
};
const quadText = (A: number, B: number, C: number): string => {
  const t = (k: number, f: string, first: boolean) => (k === 0 ? '' : `${first ? (k < 0 ? '−' : '') : k < 0 ? ' − ' : ' + '}${Math.abs(k) === 1 && f ? '' : Math.abs(k)}${f}`);
  return `${t(A, 'x²', true)}${t(B, 'x', A === 0)}${t(C, '', false)} = 0`;
};
const S_PT: V2 = [-1, 0];
const sLine = (q: V2, role: Role, dash = false): El2 => {
  const tEnd = Math.max(1, 1 / (q[0] + 1)) + 0.12;
  return seg(S_PT, [-1 + tEnd * (q[0] + 1), tEnd * q[1]], role, 2, dash);
};
const halfRoots = defineProbe<{ a: number; b: number; c: number }, V2>({
  id: 'trig.tan-half-angle/line-roots', concept: 'trig.tan-half-angle', pattern: 'place-point', prompt: 'Aim from S at the upper crossing.', difficulty: 4,
  generate: (r) => {
    let a = 0, b = 0, c = 0;
    for (;;) {
      a = r.int(-3, 3); b = r.int(-3, 3); c = r.int(-3, 3);
      if (a + c === 0 || a * a + b * b - c * c < 1) continue;
      const [u, l] = lineRoots(a, b, c);
      // the upper crossing well off the y-axis, so aiming from S is needed (not just touching the crossing)
      if (u >= 0.3 && u <= 2.1 && l <= -0.3 && l >= -2.1 && u - l > 0.6 && Math.abs(halfPt(u)[0]) >= 0.2) break;
    }
    return { a, b, c };
  },
  scene: ({ a, b, c }) => {
    const nn = Math.hypot(a, b), p0: V2 = [(c * a) / (nn * nn), (c * b) / (nn * nn)], d: V2 = [-b / nn, a / nn];
    return scene2([-2.6, -2.6, 2.6, 3.0], { k: 'grid', step: 0.5, role: 'fixed', labels: 2 }, circ(1), seg([0, -2.5], [0, 2.5], 'fixed', 1.6),
      seg([p0[0] - 6 * d[0], p0[1] - 6 * d[1]], [p0[0] + 6 * d[0], p0[1] + 6 * d[1]], 'accent', 2.5),
      pt(S_PT, 'given', 'S'), txt([-1.2, 2.7], trigLin(a, b, c), 'accent', 17), txt([1.55, 2.7], 'x = tan(θ/2)', 'given', 15));
  },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05, through: S_PT }),
  truth: ({ a, b, c }) => [0, lineRoots(a, b, c)[0]],
  judge: (p, { a, b, c }) => { const u = lineRoots(a, b, c)[0]; return { ok: Math.abs(p[0]) <= 0.1 && Math.abs(p[1] - u) <= 0.1, err: Math.hypot(p[0], p[1] - u) }; },
  reveal: ({ a, b, c }) => {
    const [u, l] = lineRoots(a, b, c);
    return [sLine(halfPt(u), 'truth'), sLine(halfPt(l), 'truth', true), truthPoint(halfPt(u)), truthPoint([0, u], `x = ${n(u, 2)}`), truthPoint([0, l], `${n(l, 2)}`),
      truthText([1.2, -2.3], quadText(a + c, -2 * b, c - a), 15)];
  },
  hints: ({ a, b, c }) => {
    const [u] = lineRoots(a, b, c), Qu = halfPt(u), Ql = halfPt(lineRoots(a, b, c)[1]);
    const dir = Math.atan2(Qu[1], Qu[0] + 1);
    return [
      [ring(Qu, 0.17), ring(Ql, 0.17)],
      [ring(S_PT, 0.17), nudge(S_PT, P(dir, 0.6, S_PT), 'aim from S'), note([1.6, 0.25], 'upper crossing', 14)],
      [seg([0, u - 0.3], [0, u + 0.3], 'hint', 6)],
      [hseg(S_PT, Qu, true), note([1.2, -2.3], quadText(a + c, -2 * b, c - a), 15)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, c }) => Math.abs(p[0]) > 0.1 && dist(p, halfPt(lineRoots(a, b, c)[0])) < 0.15, hint: () => [note([1.4, -1.9], 'x sits on the y-axis', 14)] },
    { test: (p, { a, b, c }) => Math.abs(p[0]) <= 0.15 && Math.abs(p[1] - lineRoots(a, b, c)[1]) < 0.12, hint: () => [note([1.4, -1.9], 'the upper crossing', 14)] },
    { test: (p, { a, b, c }) => { const u = lineRoots(a, b, c)[0], q = halfPt(u); return Math.abs(p[0]) <= 0.15 && Math.abs(p[1] - q[1]) < 0.1 && Math.abs(q[1] - u) > 0.2; }, hint: () => [note([1.4, -1.9], 'aim the line from S', 14)] },
  ],
});

// ═════════════ trig.spherical-coordinates ═════════════
const globe = (rho: number, grid = true): El3[] => [
  { k: 'sphere3', c: [0, 0, 0], r: rho, role: 'fixed', opacity: 0.1 },
  { k: 'path3', pts: range(0, 360, 10).map((v) => sph(rho, 0, v * DEG)), role: 'given' },
  ...(grid ? [
    ...[-60, -30, 30, 60].map((u): El3 => ({ k: 'path3', pts: range(0, 360, 10).map((v) => sph(rho, u * DEG, v * DEG)), role: 'fixed', opacity: 0.6 })),
    ...range(0, 315, 45).map((v): El3 => ({ k: 'path3', pts: range(-90, 90, 10).map((u) => sph(rho, u * DEG, v * DEG)), role: v === 0 ? 'given' : 'fixed', opacity: v === 0 ? 1 : 0.6 })),
  ] : []),
  { k: 'arrow3', from: [0, 0, 0], to: [rho + 0.6, 0, 0], role: 'x', label: 'x' },
  { k: 'arrow3', from: [0, 0, 0], to: [0, rho + 0.6, 0], role: 'y', label: 'y' },
  { k: 'arrow3', from: [0, 0, 0], to: [0, 0, rho + 0.6], role: 'z', label: 'z' },
];
/** Latitude u, longitude v on a ball of radius ρ: place the point. */
const sphPlace = defineProbe<{ rho: number; u: number; v: number }, V3>({
  id: 'trig.spherical-coordinates/place', concept: 'trig.spherical-coordinates', pattern: 'place-point', prompt: 'Place the point (u, v) on the ball.', difficulty: 3,
  generate: (r) => ({ rho: r.pick([1, 1.5]), u: r.pick([-60, -30, 30, 60]), v: r.pick([45, 90, 135, -45, -90, 0, 180]) }),
  scene: ({ rho, u, v }) => scene3([
    ...globe(rho),
    { k: 'text3', at: [0, 0, -rho - 0.45], text: `u = ${dg(u)}, v = ${dg(v)}`, role: 'accent' },
    { k: 'text3', at: sph(rho + 0.25, 0, 0), text: 'v = 0', role: 'fixed' },
  ], { distance: 3.8 * rho + 1.6, target: [0, 0, 0.1], yaw: v * DEG + 0.55, pitch: 0.35 }),
  widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.05 }),
  truth: ({ rho, u, v }) => sph(rho, u * DEG, v * DEG),
  tolerance: 0.25,
  reveal: ({ rho, u, v }) => [
    { k: 'path3', pts: range(0, 1, 0.05).map((s) => sph(rho, 0, v * DEG * s)), role: 'truth' },
    { k: 'path3', pts: range(0, 1, 0.05).map((s) => sph(rho, u * DEG * s, v * DEG)), role: 'truth' },
    { k: 'point3', at: sph(rho, u * DEG, v * DEG), role: 'truth', size: 0.09, label: `(${dg(u)}, ${dg(v)})` },
  ],
  hints: ({ rho, u, v }) => [
    [ring3(sph(rho, 0, 0), 0.15 * rho + 0.05), note3(sph(rho + 0.2, -0.25, 0), 'u = v = 0')],
    [{ k: 'path3', pts: range(0, 1, 0.1).map((s) => sph(rho * 1.05, 0, v * DEG * s * 0.6)), role: 'hint' }, nudge3(sph(rho * 1.05, 0, v * DEG * 0.55), sph(rho * 1.05, 0, v * DEG * 0.65), 'v along equator')],
    [{ k: 'path3', pts: range(-90, 90, 10).map((a) => sph(rho * 1.01, a * DEG, v * DEG)), role: 'hint' }],
    [{ k: 'path3', pts: range(0, 360, 10).map((a) => sph(rho * 1.01, u * DEG, a * DEG)), role: 'hint' }, note3([0, 0, rho * Math.sin(u * DEG) + (u > 0 ? 0.35 : -0.35)], `latitude ${dg(u)}`)],
  ],
  misconceptions: [
    { test: (p, { rho, u, v }) => dist(p, sph(rho, v * DEG, u * DEG)) < 0.3 && Math.abs(v) !== Math.abs(u), hint: ({ rho }) => [note3([0, 0, rho + 0.6], 'u is up–down')] },
    { test: (p, { rho, u, v }) => dist(p, sph(rho, -u * DEG, v * DEG)) < 0.3, hint: ({ rho, u }) => [note3([0, 0, rho + 0.6], u > 0 ? 'u > 0: north' : 'u < 0: south')] },
  ],
});

/** The circle of latitude u on a ball of radius ρ: how big is its radius? */
const sphLatRadius = defineProbe<{ rho: number; u: number }, number>({
  id: 'trig.spherical-coordinates/latitude-radius', concept: 'trig.spherical-coordinates', pattern: 'set-value', prompt: 'How big is the latitude circle?', difficulty: 2,
  generate: (r) => ({ rho: r.pick([1, 1.5, 2, 2.5]), u: r.pick([30, 45, 60, 75]) }),
  scene: ({ rho, u }) => {
    const z = rho * Math.sin(u * DEG), a = rho * Math.cos(u * DEG);
    return scene3([
      ...globe(rho, false),
      { k: 'path3', pts: range(0, 360, 8).map((v) => sph(rho, u * DEG, v * DEG)), role: 'accent' },
      { k: 'segment3', a: [0, 0, 0], b: [a, 0, z], role: 'given', label: `ρ = ${n(rho)}` },
      { k: 'segment3', a: [0, 0, z], b: [a, 0, z], role: 'fixed', dash: true, width: 3 },
      { k: 'text3', at: [a / 2, 0, z + 0.18], text: '?', role: 'given' },
      { k: 'path3', pts: range(0, u, 5).map((t) => sph(rho * 0.35, t * DEG, 0)), role: 'accent' },
      { k: 'text3', at: sph(rho * 0.5, (u / 2) * DEG, 0), text: `u = ${u}°`, role: 'accent' },
    ], { distance: 4.2 * rho + 1.5, target: [0, 0, rho * 0.25], yaw: -PI / 2 + 0.35, pitch: 0.3 });
  },
  widget: ({ rho }) => ({ k: 'value', min: 0, max: Math.max(2, rho + 0.5), step: 0.05, start: 0, display: 'slider' }),
  truth: ({ rho, u }) => rho * Math.cos(u * DEG),
  tolerance: 0.05,
  reveal: ({ rho, u }) => { const z = rho * Math.sin(u * DEG), a = rho * Math.cos(u * DEG); return [{ k: 'segment3', a: [a, 0, z], b: [0, 0, z], role: 'truth', width: 4, label: `ρ cos u = ${n(a, 2)}` }]; },  // label at the z-axis end, clear of the ρ label
  hints: ({ rho, u }) => {
    const z = rho * Math.sin(u * DEG), a = rho * Math.cos(u * DEG), lo = Math.floor(a * 4) / 4;
    return [
      [ring3([a / 2, 0, z], 0.15 + 0.1 * rho)],
      [note3([0, 0, rho + 0.9], 'shrinks toward pole')],
      [note3([-rho, 0, -rho * 0.6], `${n(lo)} to ${n(lo + 0.25)}`)],
      [{ k: 'segment3', a: [a, 0, z], b: [a, 0, 0], role: 'hint', dash: true }, { k: 'segment3', a: [0, 0, 0], b: [a, 0, 0], role: 'hint', width: 3 }, note3([a / 2, 0, -0.25], 'ρ cos u')],
    ];
  },
  misconceptions: [
    { test: (v, { rho, u }) => u !== 45 && Math.abs(v - rho * Math.sin(u * DEG)) < 0.05, hint: ({ rho }) => [note3([0, 0, rho + 0.9], 'radius, not height')] },
    { test: (v, { rho }) => Math.abs(v - rho) < 0.05, hint: ({ rho }) => [note3([0, 0, rho + 0.9], 'only the equator')] },
  ],
});

/** Sketch how long one degree of longitude is, from equator (L) to pole. World x = latitude/30. */
const DEG_N = 30;
const degXs = range(0, 3, 3 / (DEG_N - 1)).slice(0, DEG_N);
const sphDegree = defineProbe<{ L: number }, number[]>({
  id: 'trig.spherical-coordinates/degree-length', concept: 'trig.spherical-coordinates', pattern: 'sketch-curve', prompt: 'Sketch 1° of longitude vs latitude.', difficulty: 3,
  generate: (r) => ({ L: r.pick([1, 1.5, 2]) }),
  scene: ({ L }) => scene2([-0.9, -0.7, 3.7, 2.75],
    seg([0, 0], [3.2, 0], 'fixed', 1.6), seg([0, 0], [0, 2.4], 'fixed', 1.6),
    ...[0, 1, 2, 3].map((k) => seg([k, -0.06], [k, 0.06], 'fixed', 1.6)),
    ...[0, 1, 2, 3].map((k) => txt([k, -0.28], `${k * 30}°`, 'fixed', 13)),
    txt([3.35, 0.25], 'lat', 'fixed', 14), txt([3, -0.55], 'pole', 'fixed', 13), txt([0, -0.55], 'equator', 'fixed', 13),
    seg([-0.12, L], [0.12, L], 'accent', 3), txt([-0.45, L], n(L), 'accent', 15),
    txt([1.6, 2.5], '1° of longitude', 'given', 18)),
  widget: ({ L }) => ({ k: 'sketch', from: 0, to: 3, samples: DEG_N, yMin: 0, yMax: 1.25 * L }),
  truth: ({ L }) => degXs.map((x) => L * Math.cos(x * 30 * DEG)),
  judge: (p, { L }) => { const e = rmsOf(p, degXs.map((x) => L * Math.cos(x * 30 * DEG))); return { ok: e <= 0.1 * L, err: e }; },
  reveal: ({ L }) => [{ k: 'curve', f: (x) => L * Math.cos(x * 30 * DEG), from: 0, to: 3, role: 'truth', width: 3 }, truthPoint([2, L / 2], 'half at 60°')],
  hints: ({ L }) => [
    [ring([0, L], 0.18), ring([3, 0], 0.18)],
    [nudge([2.45, L * 0.85], [2.95, 0.2], 'shrinks to 0')],
    [mark([2, L / 2], '60°: half')],
    [{ k: 'curve', f: (x) => L * Math.cos(x * 30 * DEG), from: 0, to: 1, role: 'hint', width: 3 }, note([1.3, L + 0.25], 'flat near equator', 14)],
  ],
  misconceptions: [
    { test: (p, { L }) => rmsOf(p, degXs.map((x) => L * (1 - x / 3))) < rmsOf(p, degXs.map((x) => L * Math.cos(x * 30 * DEG))), hint: ({ L }) => [note([1.3, L + 0.25], 'flat near equator', 14)] },
    { test: (p) => p[p.length - 1]! > p[0]! + 0.2, hint: () => [note([1.6, 2.15], 'shrinks, not grows', 14)] },
  ],
});

// ═════════════ trig.latitude-longitude ═════════════
/** Seen from above the north pole (or from below the south pole): latitude sets the radius (ρ cos u), longitude the direction.
 *  From below, the globe is seen mirrored, so longitude runs clockwise. */
const llTop = defineProbe<{ u: number; v: number }, V2>({
  id: 'trig.latitude-longitude/top-view', concept: 'trig.latitude-longitude', pattern: 'place-point', prompt: 'Looking along the axis: place it.', difficulty: 3,
  generate: (r) => ({ u: r.sign() * r.pick([15, 30, 45, 60, 75]), v: r.pick([0, 30, 60, 90, 120, 150, 180, -30, -60, -90, -120, -150]) }),
  scene: ({ u, v }) => {
    const below = u < 0;
    return scene2([-3.0, -2.85, 3.0, 2.85],
      circ(2, 'given'), ...range(0, 330, 30).map((a) => seg([0, 0], P(a * DEG, 2), 'fixed', 1)),
      pt([0, 0], 'given', below ? 'S' : 'N', 5), { k: 'text', at: [2.35, -0.15], text: 'lon 0°', role: 'fixed', size: 13 },
      { k: 'text', at: [0.0, 2.3], text: below ? '−90°' : '90°', role: 'fixed', size: 13 },
      { k: 'text', at: [0, -2.3], text: below ? '90°' : '−90°', role: 'fixed', size: 13 }, { k: 'text', at: [-2.4, -0.15], text: '180°', role: 'fixed', size: 13 },
      txt([1.9, -2.15], 'equator ρ = 2', 'fixed', 14), txt([-2.1, -2.55], below ? 'from below' : 'from above', 'given', 15),
      txt([-1.9, 2.55], `lat ${dg(u)}, lon ${dg(v)}`, 'accent', 20));
  },
  widget: () => ({ k: 'point', start: [0.2, 0.1], snap: 0.05 }),
  truth: ({ u, v }) => P((u < 0 ? -v : v) * DEG, 2 * Math.cos(u * DEG)),
  tolerance: 0.2,
  reveal: ({ u, v }) => [circ(2 * Math.cos(u * DEG), 'truth', [0, 0], true), truthPoint(P((u < 0 ? -v : v) * DEG, 2 * Math.cos(u * DEG)), `2 cos ${dg(u)} = ${n(2 * Math.cos(u * DEG), 2)}`)],
  hints: ({ u, v }) => {
    const sv = u < 0 ? -v : v;
    return [
      [ring([0, 0], 0.3), note([0.75, 0.3], u < 0 ? 'lat −90°' : 'lat 90°', 14)],
      [nudge([0, 0], P(sv * DEG, 0.8), 'lon direction'), ...(u < 0 ? [note([1.9, 2.55], 'from below: ↻', 14)] : [])],
      [circ(2 * Math.cos(u * DEG), 'hint'), note([-1.9, -2.2], `lat ${dg(u)} ring`, 14)],
      [hseg([0, 0], P(sv * DEG, 2.2), true), note([1.9, u < 0 ? 2.2 : 2.55], `r = 2 cos ${dg(u)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, { u, v }) => Math.abs(u) !== 45 && dist(p, P((u < 0 ? -v : v) * DEG, 2 * Math.sin(Math.abs(u) * DEG))) < 0.2, hint: ({ u }) => [note([1.9, 2.55], `cos ${dg(u)}, not sin`, 14)] },
    { test: (p, { u }) => Math.abs(u) > 20 && Math.abs(norm(p) - 2) < 0.15, hint: () => [note([1.9, 2.55], 'nearer the pole', 14)] },
    { test: (p, { u, v }) => dist(p, P((u < 0 ? v : -v) * DEG, 2 * Math.cos(u * DEG))) < 0.2 && v % 180 !== 0, hint: ({ u }) => [note([1.9, 2.55], u < 0 ? 'from below: ↻' : 'lon goes ↺', 15)] },
  ],
});

/** A globe tilted toward the viewer by `tau` and turned in the picture by `phi`: (lat, lon) → picture point, and whether it is on the near side. */
interface Tilt { tau: number; phi: number }
const tiltPt = ({ tau, phi }: Tilt, lat: number, lon: number): { at: V2; front: boolean } => {
  const X = Math.cos(lat) * Math.cos(lon), Y = Math.cos(lat) * Math.sin(lon), Z = Math.sin(lat);
  const Yp = Y * Math.cos(tau) - Z * Math.sin(tau), Zp = Y * Math.sin(tau) + Z * Math.cos(tau);
  return { at: [X * Math.cos(phi) - Zp * Math.sin(phi), X * Math.sin(phi) + Zp * Math.cos(phi)], front: Yp < 1e-9 };
};
/** Picture point → (lat, lon) on the near side (null off the disk). */
const untilt = ({ tau, phi }: Tilt, p: V2): { lat: number; lon: number } | null => {
  const sx = p[0] * Math.cos(phi) + p[1] * Math.sin(phi), sz = -p[0] * Math.sin(phi) + p[1] * Math.cos(phi), r2 = sx * sx + sz * sz;
  if (r2 > 1) return null;
  const Yp = -Math.sqrt(1 - r2), Y = Yp * Math.cos(tau) + sz * Math.sin(tau), Z = -Yp * Math.sin(tau) + sz * Math.cos(tau);
  return { lat: Math.asin(Math.max(-1, Math.min(1, Z))), lon: Math.atan2(Y, sx) };
};
/** A curve on the tilted globe, split into near (solid) and far (dashed, faint) runs. */
const globeCurve = (T: Tilt, f: (s: number) => [number, number], from: number, to: number, role: Role, width: number, steps = 48): El2[] => {
  const out: El2[] = [];
  let run: V2[] = [], front: boolean | null = null;
  const flush = () => { if (run.length > 1) out.push({ k: 'polyline', pts: run, role: front || role === 'hint' ? role : 'fixed', width: front ? width : role === 'hint' ? 2 : 1, ...(front ? {} : { dash: true, opacity: role === 'hint' ? 0.8 : 0.5 }) }); };
  for (let j = 0; j <= steps; j++) {
    const [la, lo] = f(from + ((to - from) * j) / steps), q = tiltPt(T, la, lo);
    if (front !== null && q.front !== front) { run.push(q.at); flush(); run = []; }
    front = q.front; run.push(q.at);
  }
  flush();
  return out;
};
const meridian = (T: Tilt, lon: number, role: Role = 'fixed', width = 1.3) => globeCurve(T, (s) => [s, lon * DEG], -PI / 2, PI / 2, role, width);
const parallel = (T: Tilt, lat: number, role: Role = 'fixed', width = 1.3) => globeCurve(T, (s) => [lat * DEG, s], 0, 2 * PI, role, width, 72);
const LL_LONS = range(0, 330, 30);
const llPoles = defineProbe<Tilt & { v1: number; v2: number }, V2>({
  id: 'trig.latitude-longitude/many-names', concept: 'trig.latitude-longitude', pattern: 'place-point', prompt: 'Place a point with many names.', difficulty: 2,
  generate: (r) => {
    const tau = r.pick([20, 30, 40, 50, 60]) * DEG, phi = r.pick([-50, -35, -20, 0, 20, 35, 50]) * DEG;
    const v1 = r.pick([-150, -120]), v2 = r.pick([-60, -30]);  // both on the near side
    return { tau, phi, v1, v2 };
  },
  scene: (T) => scene2([-1.75, -1.4, 1.75, 1.4], circ(1, 'given'),
    ...LL_LONS.flatMap((v) => meridian(T, v)), ...[-60, -30, 30, 60].flatMap((u) => parallel(T, u)), ...parallel(T, 0, 'given', 2),
    txt([-1.4, 1.2], '(lat, lon)', 'accent', 17), txt([1.35, 1.2], 'one point?', 'accent', 17)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  // either pole: the near one is drawn, the far one is where the dashed back halves meet
  truth: (T) => tiltPt(T, PI / 2, 0).at,
  judge: (p, T) => { const e = Math.min(dist(p, tiltPt(T, PI / 2, 0).at), dist(p, tiltPt(T, -PI / 2, 0).at)); return { ok: e <= 0.15, err: e }; },
  reveal: (T) => [truthPoint(tiltPt(T, PI / 2, 0).at, 'lon: any'), truthPoint(tiltPt(T, -PI / 2, 0).at, 'lon: any')],
  hints: (T) => {
    const { v1, v2 } = T, lab = (v: number) => tiltPt(T, 0, v * DEG);
    const at1 = lab(v1).at, at2 = lab(v2).at, mid1 = tiltPt(T, 35 * DEG, v1 * DEG).at, hi1 = tiltPt(T, 65 * DEG, v1 * DEG).at, N = tiltPt(T, PI / 2, 0).at;
    return [
      [...meridian(T, v1, 'hint', 3), note([-1.4, -1.2], `lon ${dg(v1)}`, 15)],
      [nudge(mid1, hi1, 'go north'), ...(lab(v1).front ? [mark(at1)] : [])],
      [...meridian(T, v2, 'hint', 3), note([1.35, -1.2], `lon ${dg(v2)}`, 15), ...(lab(v2).front ? [mark(at2)] : [])],
      [ring(N, 0.3), note([N[0] > 0 ? N[0] - 0.6 : N[0] + 0.6, N[1] + 0.3 > 1.3 ? N[1] - 0.35 : N[1] + 0.3], 'they meet?', 14)],
    ];
  },
  misconceptions: [
    { test: (p, T) => { const g = untilt(T, p); return g !== null && Math.abs(g.lat) < 20 * DEG; }, hint: () => [note([0, -1.3], 'one lon each here', 13)] },
    { test: (p, T) => { const g = untilt(T, p); return g !== null && Math.abs(g.lat) >= 20 * DEG && Math.abs(g.lat) < 75 * DEG; }, hint: () => [note([0, -1.3], 'own lon here', 13)] },
    { test: (p) => norm(p) > 1.05, hint: () => [note([0, -1.3], 'on the globe', 13)] },
  ],
});

export const probes = [
  radWalk, radLine, ucPlace, ucWrap, cosShadow, sinShadow, signHalf, idHyp, idHeight, twoMirror, twoElbow,
  tanRise, tanDraw, invArcsin, invSecond, invArccos, atanDial, atanPick, sumTurns, sumCos, sumRotate, fkShort, locReach, locElbow,
  waveTrace, wavePeak, smallHeight, smallPick, polarPlace, polarXY, eulerPlace, eulerPower,
  halfSin, halfSketch, halfPlace, halfRoots, sphPlace, sphLatRadius, sphDegree, llTop, llPoles,
];
