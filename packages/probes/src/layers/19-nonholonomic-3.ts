// Chapter 7, part 3: controllability of drift-free systems and the classic nonholonomic models.
// The controllability Lie algebra and Chow's theorem, the four-step bracket loop, the rank test,
// reachable sets with interior, time reversal and rescaling, via-point covering, momentum as a
// constraint (hopper, space robot), the rolling disk, the car (wheel rules, kinematic model),
// fingertip / ball rolling, hidden integrals, and the filtration Δ¹ ⊂ Δ² ⊂ … with its degree κ.
// Pictures: given things black, the fixed world silver, given inputs / rates violet (accent).
// Truths come from exact flows or from numerical Lie brackets of the real vector fields.
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, shuffled, n, DEG, PI,
  type El2, type El3, type V2, type V3, type Scene2, type Role, type ProbeDef, type Pose2, type Rng,
} from '../kit.ts';
import { rank, angleDiff, wrap, rotX, rotY, rotZ, mul, mulV, identity, solve, type Mat } from '@crucible/math';

const P: ProbeDef<any, any>[] = [];
export const probes = P;

// ═════════════ shared helpers ═════════════
const D = DEG;
const SUBS = '₀₁₂₃₄₅₆₇₈₉', SUPS = '⁰¹²³⁴⁵⁶⁷⁸⁹';
const u2 = (deg: number): V2 => [Math.cos(deg * D), Math.sin(deg * D)];
const ur = (rad: number): V2 => [Math.cos(rad), Math.sin(rad)];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const perpP = (a: V2): V2 => [-a[1], a[0]];
const dotP = (a: V2, b: V2) => a[0] * b[0] + a[1] * b[1];
const rotP = (p: V2, a: number, c: V2 = [0, 0]): V2 => { const d = subP(p, c), co = Math.cos(a), s = Math.sin(a); return [c[0] + co * d[0] - s * d[1], c[1] + s * d[0] + co * d[1]]; };
const cl = (x: number) => Number(x.toFixed(6)) + 0;
const clP = (p: V2): V2 => [cl(p[0]), cl(p[1])];
const sgnS = (x: number) => (x < 0 ? '−' : '+');
const degS = (x: number) => { const r = Math.round(x); return r === 0 ? '0°' : `${r < 0 ? '−' : '+'}${Math.abs(r)}°`; };
const inView = (p: V2, v: readonly [number, number, number, number], m = 0.4) => p[0] > v[0] + m && p[0] < v[2] - m && p[1] > v[1] + m && p[1] < v[3] - m;

// ── 2D element builders ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'accent', label?: string, width = 3): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: Role = 'given', fill = false, dash = false, width?: number): El2 => ({ k: 'circle', c, r, role, ...(fill ? { fill } : {}), ...(dash ? { dash } : {}), ...(width ? { width } : {}) });
const arcR = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', wedge = false, label?: string): El2 => ({ k: 'arc', c, r, a0, a1, role, ...(wedge ? { wedge } : {}), ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', fill = false, width = 2, closed = false, dash = false): El2 => ({ k: 'polyline', pts, closed, fill, role, width, ...(dash ? { dash } : {}) });
const mat = (at: V2, rows: readonly (readonly (number | string)[])[], role: Role = 'given', cell = 30): El2 => ({ k: 'matrix', at, rows, role, cell });
/** A column vector written entry by entry at world positions (header above, thin brackets either side). */
const colText = (x: number, yTop: number, name: string, v: readonly number[], role: Role = 'given', dy = 0.42, fs = 14, hw = 0.42): El2[] => {
  const yb = yTop - (v.length - 1) * dy;
  return [txt([x, yTop + 0.48], name, role, 12), ...v.map((val, r) => txt([x, yTop - r * dy], n(cl(val), 2), role, fs)),
    poly([[x - hw + 0.08, yTop + 0.22], [x - hw, yTop + 0.22], [x - hw, yb - 0.22], [x - hw + 0.08, yb - 0.22]], role === 'given' ? 'fixed' : role, false, 1.5),
    poly([[x + hw - 0.08, yTop + 0.22], [x + hw, yTop + 0.22], [x + hw, yb - 0.22], [x + hw - 0.08, yb - 0.22]], role === 'given' ? 'fixed' : role, false, 1.5)];
};
const rectPts = (x0: number, y0: number, x1: number, y1: number): V2[] => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = true, dash = false): El2 => poly(rectPts(x0, y0, x1, y1), role, fill, 2, true, dash);
const textCard = (s: string, size = 22, role: Role = 'given', sub?: string): Scene2 => scene2([-2.2, -1.3, 2.2, 1.3], txt([0, sub ? 0.3 : 0], s, role, size), sub ? txt([0, -0.6], sub, 'fixed', 14) : null);
/** A curved arrow on a circle about c from a0 to a1 (radians), head at a1. */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'accent', label?: string, width = 2.5): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(0.3, Math.abs(a1 - a0) * 0.3);
  return [arcR(c, r, Math.min(a0, back), Math.max(a0, back), role),
    { k: 'arrow', from: addP(c, mulP(ur(back), r)), to: addP(c, mulP(ur(a1), r)), role, width, ...(label ? { label } : {}) }];
};
/** Two amber sectors (half-angle h, radians) around the line through c at angle a (radians). */
const lineWedges = (c: V2, a: number, h = 0.26, r = 2): El2[] => [arcR(c, r, a - h, a + h, 'hint', true), arcR(c, r, a + PI - h, a + PI + h, 'hint', true)];
/** Angle (radians, 0…π/2) between the line anchor→p and direction dir; π/2 if p sits on the anchor. */
const aimErr = (anchor: V2, dir: V2, p: V2) => {
  const d = subP(p, anchor), L = lenP(d);
  if (L < 0.3) return PI / 2;
  return Math.acos(Math.min(1, Math.abs(dotP(d, dir)) / (L * (lenP(dir) || 1))));
};
/** A row of step tiles (boxed text) centred at y, starting at x0. */
const tiles = (x0: number, y: number, labels: readonly string[], w = 1.9, role: Role = 'given', size = 15, h = 0.62): El2[] =>
  labels.flatMap((s, k) => [rect(x0 + k * (w + 0.15), y - h / 2, x0 + k * (w + 0.15) + w, y + h / 2, role === 'given' ? 'fixed' : role, false), txt([x0 + k * (w + 0.15) + w / 2, y], s, role, size)]);
const tileC = (x0: number, k: number, w = 1.9): number => x0 + k * (w + 0.15) + w / 2;

// ── little robots ──
/** Unicycle robot top view: a pointed body at pose. */
const robot = (p: Pose2, role: Role = 'given', s = 1): El2[] => [
  { k: 'body', pose: p, role, shape: [[-0.42 * s, -0.3 * s], [0.25 * s, -0.3 * s], [0.5 * s, 0], [0.25 * s, 0.3 * s], [-0.42 * s, 0.3 * s]] },
  seg(addP([p.x, p.y], mulP(rotP([-0.2 * s, 0.36 * s], p.t), 1)), addP([p.x, p.y], rotP([0.12 * s, 0.36 * s], p.t)), role, 4),
  seg(addP([p.x, p.y], rotP([-0.2 * s, -0.36 * s], p.t)), addP([p.x, p.y], rotP([0.12 * s, -0.36 * s], p.t)), role, 4),
];
/** A disk seen from above (a thin bar) with its heading arrow. */
const diskTop = (c: V2, th: number, rho: number, role: Role = 'given', head = true): El2[] => {
  const u = ur(th), w = mulP(perpP(u), 0.12);
  return [poly([addP(addP(c, mulP(u, -rho)), w), addP(addP(c, mulP(u, rho)), w), subP(addP(c, mulP(u, rho)), w), subP(addP(c, mulP(u, -rho)), w)], role, true, 2, true),
    pt(c, role, undefined, 4), ...(head ? [arr(addP(c, mulP(u, rho + 0.05)), addP(c, mulP(u, rho + 0.7)), role, undefined, 2.5)] : [])];
};
/** Car (bicycle-style top view): rear axle centre (x, y), heading th, steer phi (radians), wheelbase l. */
const carTop = (x: number, y: number, th: number, phi: number, l: number, role: Role = 'given', w = 0.45, head = true, frontWheels = true): El2[] => {
  const o: V2 = [x, y], h = ur(th), s = perpP(h), at = (a: number, b: number): V2 => addP(o, addP(mulP(h, a), mulP(s, b)));
  const wheel = (c: V2, dir: V2): El2 => seg(addP(c, mulP(dir, -0.26)), addP(c, mulP(dir, 0.26)), role, 6);
  const fd = ur(th + phi);
  return [
    poly([at(-0.35, -w - 0.12), at(l + 0.35, -w - 0.12), at(l + 0.35, w + 0.12), at(-0.35, w + 0.12)], role === 'given' ? 'fixed' : role, true, 1.5, true),
    seg(at(0, -w), at(0, w), role, 2), seg(at(l, -w), at(l, w), role, 2), seg(at(0, 0), at(l, 0), role, 1.5),
    wheel(at(0, -w), h), wheel(at(0, w), h), ...(frontWheels ? [wheel(at(l, -w), fd), wheel(at(l, w), fd)] : []),
    pt(o, role, undefined, 4),
    ...(head ? [{ k: 'arrow', from: at(l + 0.2, 0), to: at(l + 0.75, 0), role, width: 2 } as El2] : []),
  ];
};

// ═════════════ vector fields and numerical Lie brackets ═════════════
type Q = number[]; type Fld = (q: Q) => number[];
const HH = 1e-3;
function jacobian(f: Fld, q: Q): number[][] {
  const cols = q.map((_, j) => { const a = [...q], b = [...q]; a[j]! += HH; b[j]! -= HH; const fa = f(a), fb = f(b); return fa.map((v, i) => (v - fb[i]!) / (2 * HH)); });
  return cols[0]!.map((_, i) => cols.map((c) => c[i]!));
}
/** [f, g](q) = (∂g/∂q) f − (∂f/∂q) g. */
const lie = (f: Fld, g: Fld): Fld => (q) => {
  const fq = f(q), gq = g(q), Jg = jacobian(g, q), Jf = jacobian(f, q);
  return Jg.map((r, i) => r.reduce((s, v, j) => s + v * fq[j]!, 0) - Jf[i]!.reduce((s, v, j) => s + v * gq[j]!, 0));
};
const rankCols = (cols: number[][]) => (cols.length ? rank(cols[0]!.map((_, i) => cols.map((c) => c[i]!)), 1e-5) : 0);
/** Ranks of Δ¹ … Δ^L at q (left-normed products [g_i, X]). */
function growth(gs: Fld[], q: Q, L: number): number[] {
  let level = gs; const all: number[][] = gs.map((g) => g(q)); const out = [rankCols(all)];
  for (let k = 2; k <= L; k++) { level = level.flatMap((X) => gs.map((g) => lie(g, X))); all.push(...level.map((f) => f(q))); out.push(rankCols(all)); }
  return out;
}
/** κ: first level where the rank stops growing. */
const kappaOf = (r: number[]) => { for (let i = 0; i + 1 < r.length; i++) if (r[i] === r[i + 1]) return i + 1; return r.length; };

type SysKey = 'uni' | 'disk' | 'car' | 'hop' | 'puck' | 'heis' | 'flag';
interface Sys { name: string; n: number; q: string; g: [string, string]; gs: Fld[]; q0: Q; br: string; br2?: string }
const SYS: Record<SysKey, Sys> = {
  uni: { name: 'unicycle', n: 3, q: '(x, y, θ)', g: ['(cos θ, sin θ, 0)', '(0, 0, 1)'], gs: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), 0], () => [0, 0, 1]], q0: [0.3, -0.2, 0.7], br: '(sin θ, −cos θ, 0)' },
  disk: { name: 'rolling disk', n: 4, q: '(x, y, θ, φ)', g: ['(cos θ, sin θ, 0, 1)', '(0, 0, 1, 0)'], gs: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), 0, 1], () => [0, 0, 1, 0]], q0: [0.2, 0.1, 0.6, 0.4], br: '(sin θ, −cos θ, 0, 0)', br2: '[g₂, [g₁, g₂]] = (cos θ, sin θ, 0, 0)' },
  car: { name: 'kinematic car', n: 4, q: '(x, y, θ, φ)', g: ['(cos θ, sin θ, tan φ, 0)', '(0, 0, 0, 1)'], gs: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), Math.tan(q[3]!), 0], () => [0, 0, 0, 1]], q0: [0.2, 0.1, 0.6, 0.3], br: '(0, 0, −sec²φ, 0)', br2: '[g₁, [g₁, g₂]] = (−sin θ sec²φ, cos θ sec²φ, 0, 0)' },
  hop: { name: 'hopper', n: 3, q: '(ψ, l, θ)', g: ['(1, 0, −k(l))', '(0, 1, 0)'], gs: [(q) => [1, 0, -((q[1]! + 1) ** 2) / (1 + (q[1]! + 1) ** 2)], () => [0, 1, 0]], q0: [0.2, 0.5, 0.1], br: '(0, 0, k′(l))' },
  puck: { name: 'sliding puck', n: 3, q: '(x, y, θ)', g: ['(1, 0, 0)', '(0, 1, 0)'], gs: [() => [1, 0, 0], () => [0, 1, 0]], q0: [0.2, 0.3, 0.5], br: '(0, 0, 0)' },
  heis: { name: 'twisted slider', n: 3, q: '(x, y, z)', g: ['(1, 0, 0)', '(0, 1, x)'], gs: [() => [1, 0, 0], (q) => [0, 1, q[0]!]], q0: [0.4, 0.2, 0.1], br: '(0, 0, 1)' },
  flag: { name: 'stacked slider', n: 4, q: '(x, y, z, w)', g: ['(1, 0, 0, 0)', '(0, 1, x, 0)'], gs: [() => [1, 0, 0, 0], (q) => [0, 1, q[0]!, 0]], q0: [0.4, 0.2, 0.1, 0.3], br: '(0, 0, 1, 0)' },
};
const growthCache = new Map<string, number[]>();
const sysGrowth = (k: SysKey): number[] => { const c = growthCache.get(k); if (c) return c; const r = growth(SYS[k].gs, SYS[k].q0, 4); growthCache.set(k, r); return r; };

/** A small picture of a system (icon), centred at c, about 2.4 wide. */
function sysIcon(k: SysKey, c: V2, role: Role = 'given'): El2[] {
  const [x, y] = c;
  switch (k) {
    case 'uni': return [...robot({ t: 0.5, x, y }, role, 1.3), ...curl([x, y], 0.95, 1.6, 2.6, 'accent')];
    case 'disk': return [...diskTop([x - 0.3, y - 0.2], 0.5, 0.7, role), ...curl([x - 0.3, y - 0.2], 1.0, 1.7, 2.7, 'accent')];
    case 'car': return carTop(x - 0.8, y - 0.3, 0.35, 0.45, 1.5, role, 0.4);
    case 'hop': return hopper([x, y + 0.3], 0, 0, 0.4, role, 0.55);
    case 'puck': return [rect(x - 0.5, y - 0.5, x + 0.5, y + 0.5, role), arr([x + 0.6, y], [x + 1.3, y], 'accent', undefined, 2.5), arr([x, y + 0.6], [x, y + 1.3], 'accent', undefined, 2.5)];
    case 'heis': case 'flag': return [arr([x - 0.9, y - 0.7], [x + 0.6, y - 0.7], 'x', undefined, 2.5), arr([x - 0.9, y - 0.7], [x - 0.9, y + 0.8], 'z', undefined, 2.5), arr([x - 0.9, y - 0.7], [x - 0.1, y - 0.1], 'y', undefined, 2.5), txt([x + 0.7, y + 0.6], k === 'heis' ? 'R³' : 'R⁴', role, 18)];
  }
}

// ── hopper and space robot drawings ──
/** Hopper in flight: body disc at c (radius rb) with a stripe at angle th; leg at absolute th + psi − 90°, length 0.6 + l. */
function hopper(c: V2, th: number, psi: number, l: number, role: Role = 'given', rb = 0.7, legRole?: Role): El2[] {
  const legDir = ur(th + psi - PI / 2), foot = addP(c, mulP(legDir, rb + 0.5 + l));
  return [
    seg(addP(c, mulP(legDir, rb * 0.6)), foot, legRole ?? role, 5), circ(foot, 0.13, legRole ?? role, true),
    circ(c, rb, role, true), seg(addP(c, mulP(ur(th), -rb * 0.85)), addP(c, mulP(ur(th), rb * 0.85)), role, 3), pt(addP(c, mulP(ur(th), rb * 0.85)), role, undefined, 5),
  ];
}

// ═════════════ 1. controllability Lie algebra ═════════════
P.push(defineProbe<{ sys: SysKey }, number>({
  id: 'nonholonomic.controllability-lie-algebra/count-directions', concept: 'nonholonomic.controllability-lie-algebra', pattern: 'count',
  prompt: 'How many directions can the inputs reach?', difficulty: 3,
  generate: (r) => ({ sys: r.pick(['uni', 'disk', 'car', 'puck', 'heis', 'flag'] as SysKey[]) }),
  scene: ({ sys }) => {
    const S = SYS[sys];
    return scene2([-6, -3.2, 6, 3.2],
      ...sysIcon(sys, [-4, 0.3]), txt([-4, -2.3], S.name, 'given', 16),
      txt([1.5, 2.6], `q = ${S.q}`, 'given', 20),
      txt([1.5, 1.55], `g₁ = ${S.g[0]}`, 'given', 22), txt([1.5, 0.55], `g₂ = ${S.g[1]}`, 'given', 22),
      txt([1.5, -0.55], 'q̇ = g₁u₁ + g₂u₂', 'accent', 20));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ sys }) => sysGrowth(sys)[3]!,
  reveal: ({ sys }) => { const r = sysGrowth(sys); return [truthText([1.5, -2.85], `dim = ${r[3]} of ${SYS[sys].n}`, 20)]; },
  hints: ({ sys }) => {
    const S = SYS[sys];
    return [
      [box([1.5, 1.05], 7.4, 1.9)],
      [note([-4, 2.5], 'brackets add more')],
      [note([-4, 1.95], `between 2 and ${S.n}`, 15)],
      [note([1.5, -1.45], `[g₁, g₂] = ${S.br}`, 16), ...(S.br2 ? [note([1.5, -2.05], S.br2, 15)] : [])],
    ];
  },
  misconceptions: [
    { test: (p, { sys }) => p === 2 && sysGrowth(sys)[3]! > 2, hint: () => [note([-4, -2.9], 'brackets add new directions', 15)] },
    { test: (p, { sys }) => p === 3 && sysGrowth(sys)[3]! === 4, hint: () => [note([-4, -2.9], 'bracket the bracket', 15)] },
    { test: (p, { sys }) => p === SYS[sys].n && sysGrowth(sys)[3]! < p, hint: () => [note([-4, -2.9], 'some brackets add nothing', 15)] },
    { test: (p, { sys }) => p > SYS[sys].n, hint: () => [note([-4, -2.9], 'at most n directions', 15)] },
  ],
}));

// Membership follows from the algebra's closure alone: brackets, sums and multiples of members are members,
// and h is GIVEN to lie outside, so (member) + c·h (c ≠ 0) is outside too (else h would be inside).
type MemKind = 'br' | 'combo' | 'zero' | 'h' | 'mix';
const BR_POOL: { s: string; kind: MemKind; back?: string }[] = [
  { s: '[g₁, g₂]', kind: 'br' }, { s: '[g₂, [g₁, g₂]]', kind: 'br' }, { s: '[g₁, [g₂, [g₁, g₂]]]', kind: 'br' },
  { s: '[[g₁, g₂], [g₁, [g₁, g₂]]]', kind: 'br' }, { s: 'g₁ − [g₂, g₁]', kind: 'combo' }, { s: '3[g₁, g₂]', kind: 'combo' },
  { s: 'g₂ + 2g₁', kind: 'combo' }, { s: '[g₁, g₁]', kind: 'zero' },
  { s: 'h', kind: 'h' }, { s: '2h', kind: 'h' }, { s: 'g₁ + h', kind: 'mix', back: '(g₁ + h) − g₁ = h' },
  { s: '[g₁, g₂] − h', kind: 'mix', back: '[g₁, g₂] − ([g₁, g₂] − h) = h' },
  { s: 'h − g₂', kind: 'mix', back: '(h − g₂) + g₂ = h' }, { s: '[g₂, [g₁, g₂]] + h', kind: 'mix', back: '(… + h) − [g₂, [g₁, g₂]] = h' },
];
const brIn = (k: number) => { const t = BR_POOL[k]!.kind; return t !== 'h' && t !== 'mix'; };
const LBLOB: V2 = [-1.7, -0.5];
P.push(defineProbe<{ cards: number[] }, number[]>({
  id: 'nonholonomic.controllability-lie-algebra/pick-members', concept: 'nonholonomic.controllability-lie-algebra', pattern: 'pick-picture',
  prompt: 'Pick every field in the controllability algebra.', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const cards = r.shuffle(BR_POOL.map((_, k) => k)).slice(0, 4);
      const inn = cards.filter(brIn).length;
      if (inn >= 1 && inn <= 3 && cards.some((k) => BR_POOL[k]!.kind === 'mix' || BR_POOL[k]!.kind === 'zero' || BR_POOL[k]!.kind === 'combo')) return { cards };
    }
    return { cards: [0, 10, 4, 8] };
  },
  scene: () => scene2([-6, -3.2, 6, 3.2],
    txt([0, 2.5], 'q̇ = g₁u₁ + g₂u₂', 'given', 26),
    poly(Array.from({ length: 48 }, (_, j): V2 => [LBLOB[0] + 3.4 * Math.cos((j * PI) / 24), LBLOB[1] + 1.9 * Math.sin((j * PI) / 24)]), 'fixed', true, 2, true),
    txt([LBLOB[0], 1.0], 'L(g₁, g₂)', 'given', 17),
    pt([-4.0, -0.2], 'accent', 'g₁', 7), pt([-3.3, -1.4], 'accent', 'g₂', 7),
    pt([3.7, -0.2], 'given', 'h', 7), txt([3.7, -0.95], 'h ∉ L', 'accent', 18)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((k) => textCard(BR_POOL[k]!.s, 22)) }),
  truth: ({ cards }) => cards.map((k, j) => (brIn(k) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ cards }) => {
    const ins = cards.filter(brIn), outs = cards.filter((k) => !brIn(k));
    return [
      ...ins.map((k, j) => truthText([-0.9, 0.25 - j * 0.6], BR_POOL[k]!.s, 15)),
      ...outs.map((k, j) => txt([3.7, -1.65 - j * 0.5], BR_POOL[k]!.s, 'fixed', 14)),
      { k: 'polyline', pts: Array.from({ length: 48 }, (_, j): V2 => [LBLOB[0] + 3.4 * Math.cos((j * PI) / 24), LBLOB[1] + 1.9 * Math.sin((j * PI) / 24)]), closed: true, role: 'truth', width: 2.5 },
    ];
  },
  hints: ({ cards }) => {
    const mix = cards.map((k) => BR_POOL[k]!).find((c) => c.kind === 'mix');
    return [
      [ring([-3.65, -0.8], 1.0), ring([3.7, -0.5], 0.75)],
      [note([LBLOB[0], 1.6], 'closed: [ , ] and +', 15)],
      [note([3.7, 1.4], 'g₁ + h in ⇒ h in', 15)],
      [note([2.6, 0.8], mix ? mix.back! : '[g₁, g₁] = 0', 15), note([LBLOB[0], -2.75], '0 and sums: inside', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { cards }) => p.some((j) => BR_POOL[cards[j]!]!.kind === 'mix'), hint: () => [note([0, -2.9], '(X + h) − X = h', 15)] },
    { test: (p, { cards }) => p.some((j) => BR_POOL[cards[j]!]!.kind === 'h'), hint: () => [note([0, -2.9], 'h is given outside', 15)] },
    { test: (p, { cards }) => cards.some((k, j) => BR_POOL[k]!.kind === 'zero' && !p.includes(j)), hint: () => [note([0, -2.9], '0 lies in every algebra', 15)] },
    { test: (p, { cards }) => cards.some((k, j) => BR_POOL[k]!.kind === 'combo' && !p.includes(j)), hint: () => [note([0, -2.9], 'sums and multiples stay inside', 15)] },
    { test: (p, { cards }) => cards.some((k, j) => BR_POOL[k]!.kind === 'br' && !p.includes(j)), hint: () => [note([0, -2.9], 'deep brackets count too', 15)] },
  ],
}));

// ═════════════ 2. four-step inputs that make a bracket ═════════════
type Step = { k: 'd' | 't'; v: number };            // drive v metres, or turn v degrees
/** Run unicycle steps exactly from a pose; returns the drive segments and the end pose. */
function runSteps(p0: Pose2, steps: readonly Step[]): { segs: [V2, V2][]; poses: Pose2[]; end: Pose2 } {
  let p = { ...p0 }; const segs: [V2, V2][] = [], poses: Pose2[] = [p];
  for (const s of steps) {
    if (s.k === 'd') { const q = { ...p, x: p.x + s.v * Math.cos(p.t), y: p.y + s.v * Math.sin(p.t) }; segs.push([[p.x, p.y], [q.x, q.y]]); p = q; }
    else p = { ...p, t: p.t + s.v * D };
    poses.push(p);
  }
  return { segs, poses, end: { t: p.t, x: cl(p.x), y: cl(p.y) } };
}
const stepLabel = (s: Step) => (s.k === 'd' ? `drive ${sgnS(s.v)}${n(Math.abs(s.v))}` : `turn ${degS(s.v)}`);
const LOOPS: ((Dd: number, a: number) => Step[])[] = [
  (Dd, a) => [{ k: 'd', v: Dd }, { k: 't', v: a }, { k: 'd', v: -Dd }, { k: 't', v: -a }],
  (Dd, a) => [{ k: 't', v: a }, { k: 'd', v: Dd }, { k: 't', v: -a }, { k: 'd', v: -Dd }],
  (Dd, a) => [{ k: 'd', v: Dd }, { k: 't', v: -a }, { k: 'd', v: -Dd }, { k: 't', v: a }],
  (Dd, a) => [{ k: 'd', v: -Dd }, { k: 't', v: a }, { k: 'd', v: Dd }, { k: 't', v: -a }],
];
const LOOP_V = [-4.5, -3.8, 4.5, 4.2] as const;
P.push(defineProbe<{ th: number; Dd: number; a: number; loop: number }, V2>({
  id: 'nonholonomic.bracket-input-sequence/net-move', concept: 'nonholonomic.bracket-input-sequence', pattern: 'place-point',
  prompt: 'Where does the four-step loop end?', difficulty: 3,
  generate: (r) => ({ th: r.pick([0, 30, 60, 90, 120, 150, 180, -30, -60, -90, -120, -150]), Dd: r.pick([1.5, 2]), a: r.pick([45, 60, 90]), loop: r.int(0, 3) }),
  scene: ({ th, Dd, a, loop }) => {
    const st = LOOPS[loop]!(Dd, a);
    return scene2(LOOP_V, { k: 'grid', step: 1, role: 'fixed', labels: 2 },
      ...tiles(-4.02, 3.5, st.map(stepLabel), 1.9, 'accent', 15),
      ...st.map((_, k) => txt([tileC(-4.02, k) - 0.75, 3.05], String(k + 1), 'fixed', 12)),
      ...robot({ t: th * D, x: 0, y: 0 }, 'given', 1.1), txt([0, -0.75], 'start', 'given', 13));
  },
  widget: () => ({ k: 'point', start: [3.6, -3.2], snap: 0.1 }),
  truth: ({ th, Dd, a, loop }) => { const e = runSteps({ t: th * D, x: 0, y: 0 }, LOOPS[loop]!(Dd, a)).end; return [e.x, e.y]; },
  tolerance: 0.3,
  live: (_, p) => (lenP(p) > 0.3 ? [seg([0, 0], p, 'pred', 2, true)] : []),
  reveal: ({ th, Dd, a, loop }) => {
    const run = runSteps({ t: th * D, x: 0, y: 0 }, LOOPS[loop]!(Dd, a));
    const sd: V2 = [Math.sin(th * D), -Math.cos(th * D)], sg = Math.sign(dotP([run.end.x, run.end.y], sd)) || 1;
    return [...run.segs.map(([p, q]) => arr(p, q, 'truth', undefined, 2.5)), truthPoint([run.end.x, run.end.y], 'end'), ...robot(run.end, 'truth', 0.8),
      { k: 'arrow', from: [0, 0], to: mulP(sd, 1.5 * sg), role: 'truth', width: 2, dash: true, label: '[g₁, g₂] dir' }];
  },
  hints: ({ th, Dd, a, loop }) => {
    const run = runSteps({ t: th * D, x: 0, y: 0 }, LOOPS[loop]!(Dd, a)), e: V2 = [run.end.x, run.end.y];
    const side = mulP(perpP(ur(th * D)), Math.sign(dotP(e, perpP(ur(th * D)))) || 1);
    const off = addP(e, mulP(unitP(perpP(e)), 0.35));
    const p2 = run.poses[2]!;
    return [
      [ring([0, 0], 0.75)],
      [nudge([0, 0], mulP(side, 1.3), 'this side')],
      [circ(off, 1.1, 'hint', false, true), note(addP(off, [0, 1.35]), 'ends in here', 14)],
      [...run.segs.slice(0, 1).map(([p, q]) => arr(p, q, 'hint', undefined, 2.5)),
        ...robot(p2, 'hint', 0.8), note([p2.x, p2.y - 0.8], 'after step 2', 13)],
    ];
  },
  misconceptions: [
    { test: (p) => lenP(p) < 0.4, hint: () => [note([0, -2.8], 'the loop does not close')] },
    { test: (p, i) => { const e = runSteps({ t: i.th * D, x: 0, y: 0 }, LOOPS[i.loop]!(i.Dd, i.a)).end; return lenP(addP(p, [e.x, e.y])) < 0.6; }, hint: () => [note([0, -2.8], 'check each turn direction')] },
  ],
}));

type Variant = 'cyclic' | 'swapFirst' | 'swapMid' | 'double';
const VAR_STEPS: Record<Variant, (Dd: number, a: number) => Step[]> = {
  cyclic: (Dd, a) => [{ k: 't', v: a }, { k: 'd', v: -Dd }, { k: 't', v: -a }, { k: 'd', v: Dd }],
  swapFirst: (Dd, a) => [{ k: 't', v: a }, { k: 'd', v: Dd }, { k: 't', v: -a }, { k: 'd', v: -Dd }],
  swapMid: (Dd, a) => [{ k: 'd', v: Dd }, { k: 'd', v: -Dd }, { k: 't', v: a }, { k: 't', v: -a }],
  double: (Dd, a) => [{ k: 'd', v: 2 * Dd }, { k: 't', v: a }, { k: 'd', v: -2 * Dd }, { k: 't', v: -a }],
};
/** Magnified drawing of both loops: run from the origin at unit steps, then map q ↦ o + K·q so that every
 *  path fits the free area under the tiles (x ∈ [−4.8, 1.6], y ∈ [−3.5, 1.3]; notes sit at x ≈ 3.4). */
function reGeo(th: number, a: number, v: Variant) {
  const pts: V2[] = [[0, 0]];
  for (const st of [LOOPS[0]!(1, a), VAR_STEPS[v](1, a)]) for (const [p, q] of runSteps({ t: th * D, x: 0, y: 0 }, st).segs) pts.push(p, q);
  const x0 = Math.min(...pts.map((p) => p[0])) - 0.45, x1 = Math.max(...pts.map((p) => p[0])) + 0.45, y0 = Math.min(...pts.map((p) => p[1])) - 0.45, y1 = Math.max(...pts.map((p) => p[1])) + 0.45;
  const K = Math.min(2.6, 6.4 / (x1 - x0), 4.8 / (y1 - y0)), o: V2 = [-1.6 - K * (x0 + x1) / 2, -1.1 - K * (y0 + y1) / 2];
  const map = (p: V2): V2 => addP(o, mulP(p, K));
  const runM = (st: Step[]) => { const r = runSteps({ t: th * D, x: 0, y: 0 }, st); return { segs: r.segs.map(([p, q]) => [map(p), map(q)] as [V2, V2]), end: map([r.end.x, r.end.y]), endT: r.end.t }; };
  return { o, K, map, runM };
}
const NET_CARDS = [1, 2, -1, 0] as const;          // multiples of the old net move
const NET_CAP = ['same', 'double', 'reversed', 'none'];
P.push(defineProbe<{ th: number; a: number; v: Variant; order: number[] }, number>({
  id: 'nonholonomic.bracket-input-sequence/reorder-steps', concept: 'nonholonomic.bracket-input-sequence', pattern: 'pick-picture',
  prompt: 'Which net move does the new loop make?', difficulty: 3,
  generate: (r) => ({ th: r.pick([0, 45, 90, 135, -45, -90]), a: r.pick([60, 90]), v: r.pick(['cyclic', 'swapFirst', 'swapMid', 'double'] as Variant[]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ th, a, v }) => {
    const old = LOOPS[0]!(1, a), neu = VAR_STEPS[v](1, a), G = reGeo(th, a, v), o = G.o;
    const run = G.runM(old), e = { x: run.end[0], y: run.end[1] };
    return scene2([-5.2, -3.8, 5.2, 3.6],
      txt([-4.6, 2.9], 'old', 'given', 15), ...tiles(-3.95, 2.9, old.map(stepLabel), 1.95, 'given', 14),
      txt([-4.6, 2.0], 'new', 'accent', 15), ...tiles(-3.95, 2.0, neu.map(stepLabel), 1.95, 'accent', 14),
      ...robot({ t: th * D, x: o[0], y: o[1] }, 'given', 0.6 * G.K).map((el) => ({ ...el, opacity: 0.5 })),
      ...run.segs.map(([p, q]) => arr(p, q, 'fixed', undefined, 1.5)),
      arr(o, [e.x, e.y], 'given', 'old net', 3.5));
  },
  widget: ({ th, a, order }) => {
    const e = runSteps({ t: th * D, x: 0, y: 0 }, LOOPS[0]!(1, a)).end, u = unitP([e.x, e.y]);
    return { k: 'choice', options: order.map((k) => {
      const m = NET_CARDS[k]!, dir = mulP(u, Math.sign(m) || 1), L = 0.3 + 0.9 * Math.abs(m), T = m === 0 ? [0, 0.1] as V2 : mulP(dir, -L / 2);
      return scene2([-2, -2.2, 2, 1.8], ...robot({ t: th * D, x: T[0], y: T[1] }, 'given', 0.5),
        m === 0 ? circ(T, 0.6, 'accent', false, true) : arr(addP(T, mulP(dir, 0.3)), addP(T, mulP(dir, L)), 'accent', undefined, 4), txt([0, -1.85], NET_CAP[k]!, 'fixed', 15));
    }) };
  },
  truth: ({ th, a, v, order }) => {
    const o = runSteps({ t: th * D, x: 0, y: 0 }, LOOPS[0]!(1, a)).end, w = runSteps({ t: th * D, x: 0, y: 0 }, VAR_STEPS[v](1, a)).end;
    const ov: V2 = [o.x, o.y], wv: V2 = [w.x, w.y];
    const m = NET_CARDS.findIndex((k) => lenP(subP(wv, mulP(ov, k))) < 1e-4);
    return order.indexOf(m);
  },
  reveal: ({ th, a, v }) => {
    const G = reGeo(th, a, v), o = G.o, run = G.runM(VAR_STEPS[v](1, a)), e = G.runM(LOOPS[0]!(1, a)).end;
    return [...run.segs.map(([p, q]) => arr(p, q, 'truth', undefined, 2.5)), { k: 'arrow', from: o, to: e, role: 'truth', width: 2, dash: true } as El2,
      truthPoint(run.end, 'new end')];
  },
  hints: ({ th, a, v }) => {
    const G = reGeo(th, a, v), st = VAR_STEPS[v](1, a), r2 = G.runM(st.slice(0, 2)), run = { segs: r2.segs, end: { t: r2.endT, x: r2.end[0], y: r2.end[1] } };
    return [
      [box([0.15, 2.0], 8.3, 0.8)],
      [note([3.5, 0.6], 'spot undo pairs', 15)],
      [note([3.5, -0.2], 'order sets sign', 15)],
      [...run.segs.map(([p, q]) => arr(p, q, 'hint', undefined, 2.5)), ...robot(run.end, 'hint', 0.7), note([3.5, -1.0], 'new steps 1–2', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.v === 'swapFirst' && NET_CARDS[i.order[p]!] === 1, hint: () => [note([3.4, -2.6], 'swapping flips the bracket', 15)] },
    { test: (p, i) => i.v === 'swapMid' && NET_CARDS[i.order[p]!] !== 0, hint: () => [note([3.4, -2.6], 'drive, undo: nothing left', 15)] },
    { test: (p, i) => i.v === 'double' && NET_CARDS[i.order[p]!] === 1, hint: () => [note([3.4, -2.6], 'longer drives, bigger drift', 15)] },
    { test: (p, i) => i.v === 'cyclic' && NET_CARDS[i.order[p]!] !== 1, hint: () => [note([3.4, -2.6], 'same loop, later start', 15)] },
  ],
}));

// ═════════════ 3. Chow's theorem ═════════════
const cross3 = (a: V3, b: V3): V3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const add3 = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sc3 = (a: V3, s: number): V3 => [a[0] * s, a[1] * s, a[2] * s];
const dot3 = (a: V3, b: V3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const unit3 = (a: V3): V3 => sc3(a, 1 / (Math.hypot(...a) || 1));
const rz3 = (a: V3, yaw: number): V3 => [Math.cos(yaw) * a[0] - Math.sin(yaw) * a[1], Math.sin(yaw) * a[0] + Math.cos(yaw) * a[1], a[2]];
type BrKind = 'out' | 'in' | 'zero';
const chowVecs = (yaw: number, kind: BrKind, tilt: number) => {
  const g1 = rz3([1.5, 0, 0.15], yaw), g2 = rz3([0.1, 1.4, tilt], yaw), nrm = unit3(cross3(g1, g2));
  const b: V3 = kind === 'out' ? add3(sc3(nrm, 1.2), sc3(unit3(g1), -0.5)) : kind === 'in' ? add3(sc3(g1, -0.55), sc3(g2, 0.6)) : [0, 0, 0];
  return { g1, g2, nrm, b };
};
const SHAPES = ['solid blob', 'a surface', 'a curve', 'only q'];
function shapeCard(k: number): Scene2 {
  const V = [-2.3, -2.0, 2.3, 2.0] as const, cap = txt([0, -1.65], SHAPES[k]!, 'fixed', 15);
  switch (k) {
    case 0: return scene2(V, circ([0, 0.15], 1.25, 'accent', true), poly(Array.from({ length: 25 }, (_, j): V2 => [1.25 * Math.cos((j * PI) / 12), 0.15 + 0.38 * Math.sin((j * PI) / 12)]), 'accent', false, 1.5, true, true), pt([0, 0.15], 'given', 'q', 5), cap);
    case 1: return scene2(V, poly([[-1.8, -0.6], [0.9, -0.9], [1.8, 0.8], [-0.9, 1.1]], 'accent', true, 2, true), pt([0, 0.1], 'given', 'q', 5), cap);
    case 2: return scene2(V, { k: 'param', f: (s) => [s, 0.15 + 0.5 * Math.sin(s * 1.6)], from: -1.8, to: 1.8, role: 'accent', width: 3 }, pt([0, 0.15], 'given', 'q', 5), cap);
    default: return scene2(V, pt([0, 0.15], 'accent', 'q', 7), cap);
  }
}
P.push(defineProbe<{ yaw: number; kind: BrKind; tilt: number; order: number[] }, number>({
  id: 'nonholonomic.chow-theorem/reach-shape', concept: 'nonholonomic.chow-theorem', pattern: 'pick-picture',
  prompt: 'What do the reachable states near q fill?', difficulty: 3,
  generate: (r) => ({ yaw: r.pick([0, 0.4, 0.8, -0.4, 1.2]), kind: r.pick(['out', 'out', 'in', 'zero'] as BrKind[]), tilt: r.pick([0, 0.3, -0.3]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ yaw, kind, tilt }) => {
    const { g1, g2, nrm, b } = chowVecs(yaw, kind, tilt);
    return scene3([
      { k: 'plane3', point: [0, 0, 0], normal: nrm, size: 3.2, role: 'fixed', opacity: 0.15 },
      { k: 'point3', at: [0, 0, 0], role: 'given', size: 0.07, label: 'q' },
      { k: 'arrow3', from: [0, 0, 0], to: g1, role: 'given', label: 'g₁' },
      { k: 'arrow3', from: [0, 0, 0], to: g2, role: 'given', label: 'g₂' },
      kind !== 'zero' && { k: 'arrow3', from: [0, 0, 0], to: b, role: 'accent', label: '[g₁, g₂]' },
      { k: 'text3', at: [0, 0, 2.1], text: kind === 'zero' ? '[g₁, g₂] = 0' : 'no further brackets', role: kind === 'zero' ? 'accent' : 'given', size: 16 },
    ], { distance: 6, target: [0, 0, 0.3], yaw: 0.6, pitch: 0.45 });
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(shapeCard) }),
  truth: ({ kind, order }) => order.indexOf(kind === 'out' ? 0 : 1),
  reveal: ({ yaw, kind, tilt }) => [
    kind === 'out' ? { k: 'sphere3', c: [0, 0, 0], r: 0.6, role: 'truth', opacity: 0.3 } : { k: 'plane3', point: [0, 0, 0], normal: chowVecs(yaw, kind, tilt).nrm, size: 2.4, role: 'truth', opacity: 0.3 },
    { k: 'text3', at: [0, 0, -1.3], text: kind === 'out' ? 'rank 3: open set' : 'rank 2: a sheet', role: 'truth', size: 18 }],
  hints: ({ yaw, kind, tilt }) => {
    const { nrm, b } = chowVecs(yaw, kind, tilt), h = dot3(b, nrm), foot = add3(b, sc3(nrm, -h));
    return [
      [ring3(kind === 'zero' ? [0, 0, 2.1] : b, 0.3)],
      [note3([0, 0, -0.9], 'off the plane?')],
      [{ k: 'axis3', point: [0, 0, 0], dir: nrm, length: 3, role: 'hint' }],
      kind === 'zero' ? [note3([1.5, 0, 1.2], 'nothing new added')] : [{ k: 'segment3', a: b, b: foot, role: 'hint', width: 3 }, note3(add3(b, [0, 0, 0.35]), `height ${n(Math.abs(h), 1)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 2 || order[p] === 3, hint: () => [note3([0, 0, -1.6], 'two inputs already sweep a sheet')] },
    { test: (p, { kind, order }) => kind === 'out' && order[p] === 1, hint: () => [note3([0, 0, -1.6], 'the bracket leaves the plane')] },
    { test: (p, { kind, order }) => kind !== 'out' && order[p] === 0, hint: () => [note3([0, 0, -1.6], 'no direction leaves the plane')] },
  ],
}));

interface Trio { q: string; F: Fld[]; S: string[]; br: Record<string, string> }
const TRIOS: Trio[] = [
  { q: '(x, y, z)', F: [() => [1, 0, 0], (q) => [0, 1, q[0]!], () => [0, 0, 1]], S: ['(1, 0, 0)', '(0, 1, x)', '(0, 0, 1)'], br: { '01': '(0, 0, 1)', '02': '0', '12': '0' } },
  { q: '(x, y, θ)', F: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), 0], () => [0, 0, 1], (q) => [-Math.sin(q[2]!), Math.cos(q[2]!), 0]], S: ['(cos θ, sin θ, 0)', '(0, 0, 1)', '(−sin θ, cos θ, 0)'], br: { '01': '(sin θ, −cos θ, 0)', '02': '0', '12': '(−cos θ, −sin θ, 0)' } },
  { q: '(x, y, z)', F: [() => [1, 0, 0], (q) => [0, Math.cos(q[0]!), Math.sin(q[0]!)], (q) => [0, -Math.sin(q[0]!), Math.cos(q[0]!)]], S: ['(1, 0, 0)', '(0, cos x, sin x)', '(0, −sin x, cos x)'], br: { '01': '(0, −sin x, cos x)', '02': '(0, −cos x, −sin x)', '12': '0' } },
  { q: '(x, y, z)', F: [(q) => [1, 0, -q[1]! / 2], (q) => [0, 1, q[0]! / 2], () => [0, 0, 1]], S: ['(1, 0, −y/2)', '(0, 1, x/2)', '(0, 0, 1)'], br: { '01': '(0, 0, 1)', '02': '0', '12': '0' } },
];
const Q3: Q = [0.3, 0.5, 0.7];
const keepsFull = (t: Trio, perm: number[], drop: number) => { const keep = perm.filter((_, j) => j !== drop).map((k) => t.F[k]!); return growth(keep, Q3, 3)[2] === 3; };
const brOf = (t: Trio, a: number, b: number) => { const s = t.br[`${Math.min(a, b)}${Math.max(a, b)}`]!; return s === '0' || a < b ? s : `−${s}`; };
P.push(defineProbe<{ t: number; perm: number[] }, number[]>({
  id: 'nonholonomic.chow-theorem/drop-a-field', concept: 'nonholonomic.chow-theorem', pattern: 'pick-picture',
  prompt: 'Which drops keep it locally controllable?', difficulty: 3,
  generate: (r) => ({ t: r.int(0, TRIOS.length - 1), perm: r.shuffle([0, 1, 2]) }),
  scene: ({ t, perm }) => {
    const T = TRIOS[t]!;
    return scene2([-6, -3, 6, 3],
      txt([0, 2.4], `q = ${T.q} in R³`, 'given', 20),
      ...perm.map((k, j) => txt([0, 1.1 - j * 1.05], `g${SUBS[j + 1]} = ${T.S[k]}`, 'given', 24)),
      txt([0, -2.4], 'drop one field…', 'accent', 18));
  },
  widget: ({ perm }) => ({ k: 'pick', options: perm.map((_, j) => textCard(`drop g${SUBS[j + 1]}`, 22, 'given', `keep ${[1, 2, 3].filter((k) => k !== j + 1).map((k) => `g${SUBS[k]}`).join(', ')}`)) }),
  truth: ({ t, perm }) => [0, 1, 2].filter((j) => keepsFull(TRIOS[t]!, perm, j)),
  reveal: ({ t, perm }) => [0, 1, 2].map((j) => truthText([4.6, 1.1 - j * 1.05], keepsFull(TRIOS[t]!, perm, j) ? 'drop ok' : 'drop ✗', 16)),
  hints: ({ t, perm }) => [
    [box([0, 0.05], 8.4, 3.2)],
    [note([0, -1.7], 'bracket the rest', 15)],
    [note([-4.3, -2.4], 'need 3 directions', 15)],
    [note([0, -2.95], `[g₁, g₂] = ${brOf(TRIOS[t]!, perm[0]!, perm[1]!)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { t, perm }) => p.some((j) => !keepsFull(TRIOS[t]!, perm, j)), hint: () => [note([3.8, -2.4], 'their bracket adds nothing', 15)] },
    { test: (p, { t, perm }) => [0, 1, 2].some((j) => keepsFull(TRIOS[t]!, perm, j) && !p.includes(j)), hint: () => [note([3.8, -2.4], 'a bracket can replace it', 15)] },
  ],
}));

// ═════════════ 4. the rank condition ═════════════
type Pair = 'dt' | 'ds' | 'xt' | 'st';
const PAIR_F: Record<Pair, [Fld, Fld]> = {
  dt: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), 0], () => [0, 0, 1]],
  ds: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), 0], (q) => [-Math.sin(q[2]!), Math.cos(q[2]!), 0]],
  xt: [() => [1, 0, 0], () => [0, 0, 1]],
  st: [(q) => [-Math.sin(q[2]!), Math.cos(q[2]!), 0], () => [0, 0, 1]],
};
const PAIR_N: Record<Pair, [string, string]> = { dt: ['drive', 'turn'], ds: ['drive', 'slide'], xt: ['slide x', 'turn'], st: ['slide', 'turn'] };
const pairCols = (pr: Pair, th: number) => { const q = [0, 0, th * D], [f, g] = PAIR_F[pr]; return [f(q), g(q), lie(f, g)(q)].map((c) => c.map((x) => cl(Math.round(x * 100) / 100))); };
/** Draw an input motion of the robot at pose p: 'drive', 'slide', 'slide x', 'turn'. */
const motionArrow = (kind: string, p: Pose2, label: string): El2[] => {
  const o: V2 = [p.x, p.y];
  if (kind === 'turn') return curl(o, 1.05, p.t + 0.9, p.t + 2.0, 'accent', label);
  const d = kind === 'drive' ? ur(p.t) : kind === 'slide' ? ur(p.t + PI / 2) : [1, 0] as V2;
  return [arr(addP(o, mulP(d, 0.6)), addP(o, mulP(d, 1.7)), 'accent', label, 3)];
};
P.push(defineProbe<{ pr: Pair; th: number }, number>({
  id: 'nonholonomic.rank-condition/rank-with-bracket', concept: 'nonholonomic.rank-condition', pattern: 'count',
  prompt: 'What rank does this matrix have?', difficulty: 2,
  generate: (r) => ({ pr: r.pick(['dt', 'ds', 'xt', 'st'] as Pair[]), th: r.pick([0, 30, 45, 60, 90, 120, 135, 150, -30, -60]) }),
  scene: ({ pr, th }) => {
    const c = pairCols(pr, th), p: Pose2 = { t: th * D, x: -3.3, y: -0.2 };
    return scene2([-6, -3.2, 6, 3.2],
      ...robot(p, 'given', 1.3), ...motionArrow(PAIR_N[pr][0], p, 'g₁'), ...motionArrow(PAIR_N[pr][1], p, 'g₂'),
      txt([-3.3, -2.6], `${PAIR_N[pr][0]} + ${PAIR_N[pr][1]}`, 'given', 16), txt([-3.3, 2.6], `θ = ${n(th)}°`, 'given', 16),
      txt([2.0, 2.5], 'columns g₁, g₂, [g₁, g₂]', 'given', 15),
      mat([0.4, 2.0], [0, 1, 2].map((i) => [c[0]![i]!, c[1]![i]!, '?']), 'given', 50),
      txt([2.6, -2.4], 'q = (x, y, θ)', 'fixed', 15));
  },
  widget: () => ({ k: 'count', max: 3, start: 0 }),
  truth: ({ pr, th }) => rankCols(pairCols(pr, th)),
  reveal: ({ pr, th }) => { const c = pairCols(pr, th); return [mat([3.6, 2.0], c[2]!.map((v) => [v]), 'truth', 50), truthText([2.0, -1.2], `rank ${rankCols(c)}`, 22)]; },
  hints: ({ pr, th }) => {
    const c = pairCols(pr, th);
    return [
      [box([1.6, 1.2], 3.0, 2.0)],
      [note([2.0, -0.6], 'fill column 3', 15)],
      [note([-3.3, -3.0], 'rank 2 or 3', 15)],
      [mat([3.6, 2.0], c[2]!.map((v) => [v]), 'hint', 50), note([4.1, 2.5], '[g₁, g₂]', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { pr, th }) => p === 2 && rankCols(pairCols(pr, th)) === 3, hint: () => [note([2.6, -3.0], 'the bracket column is new', 15)] },
    { test: (p, { pr, th }) => p === 3 && rankCols(pairCols(pr, th)) === 2, hint: () => [note([2.6, -3.0], 'the bracket adds nothing new', 15)] },
    { test: (p) => p === 1, hint: () => [note([2.6, -3.0], 'g₁, g₂ already differ', 15)] },
  ],
}));

type Ln = { kind: 'x' | 'y' | 'd'; c: number };
const lnK = ({ kind, c }: Ln, p: V2) => (kind === 'x' ? p[0] - c : kind === 'y' ? p[1] - c : (p[0] - p[1] - c) / 2);
const lnStr = ({ kind, c }: Ln) => { const s = c === 0 ? '' : ` ${c > 0 ? '−' : '+'} ${Math.abs(c)}`; return kind === 'x' ? `x${s}` : kind === 'y' ? `y${s}` : `(x − y${s})/2`; };
const lnDist = (l: Ln, p: V2) => (l.kind === 'd' ? Math.abs(p[0] - p[1] - l.c) / Math.SQRT2 : Math.abs(lnK(l, p)));
const lnFoot = (l: Ln): V2 => (l.kind === 'x' ? [l.c, 0] : l.kind === 'y' ? [0, l.c] : [l.c / 2, -l.c / 2]);
/** The line k = 0 (and its shifts), clipped below the header strip (y ≤ 2.85). */
const lnEnds = (l: Ln): [V2, V2] => (l.kind === 'x' ? [[l.c, -4], [l.c, 2.85]] : l.kind === 'y' ? [[-9.5, l.c], [9.5, l.c]] : [[-4 + l.c, -4], [2.85 + l.c, 2.85]]);
const lnShift = (l: Ln, k: number): Ln => ({ kind: l.kind, c: l.c + (l.kind === 'd' ? 2 * k : k) });
// g₁ = k(x, y)·(cos θ, sin θ, 0), g₂ = (0, 0, 1): every bracket carries the factor k, so on k = 0 the whole
// algebra is span{g₂} (rank 1), and off it g₁, g₂, [g₁, g₂] already give rank 3.
const RD_TH = 0.6;
const rdFields = (l: Ln): Fld[] => [(q) => { const k = lnK(l, [q[0]!, q[1]!]); return [k * Math.cos(q[2]!), k * Math.sin(q[2]!), 0]; }, () => [0, 0, 1]];
P.push(defineProbe<{ l: Ln }, V2>({
  id: 'nonholonomic.rank-condition/find-rank-drop', concept: 'nonholonomic.rank-condition', pattern: 'place-point',
  prompt: 'Mark a point where the rank drops.', difficulty: 3,
  generate: (r) => { const kind = r.pick(['x', 'y', 'd'] as const); return { l: { kind, c: kind === 'd' ? r.pick([-2, -1, 0, 1, 2]) : kind === 'y' ? r.pick([-2, -1, 1]) : r.pick([-3, -2, -1, 1, 2, 3]) } }; },
  scene: ({ l }) => scene2([-5, -4, 5, 4.6], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    rect(-4.9, 3.0, 4.9, 4.5, 'fixed', true),
    txt([-1.6, 4.05], `g₁ = (${lnStr(l)})·(cos θ, sin θ, 0)`, 'accent', 17), txt([3.4, 4.05], 'g₂ = (0, 0, 1)', 'given', 17),
    txt([-1.6, 3.35], 'q = (x, y, θ)', 'fixed', 15), txt([3.4, 3.35], 'test all brackets', 'given', 15)),
  widget: () => ({ k: 'point', start: [4.4, -3.6], snap: 0.1 }),
  truth: ({ l }) => lnFoot(l),
  judge: (p, { l }) => { const e = lnDist(l, p); return { ok: e <= 0.3, err: e }; },
  reveal: ({ l }) => {
    const [a, b] = lnEnds(l), f = lnFoot(l), off: V2 = f[1] > 1.5 ? [1.2, -0.5] : [1.2, 0.5];
    // the ranks are computed from the real fields: on the line, off the line
    const on = growth(rdFields(l), [f[0], f[1], RD_TH], 3)[2]!, offQ = addP(f, l.kind === 'y' ? [0, -1] : [1, 0]), offR = growth(rdFields(l), [offQ[0], offQ[1], RD_TH], 3)[2]!;
    return [seg(a, b, 'truth', 4), truthText(addP(f, off), `rank ${on}`, 16), truthPoint(offQ), truthText(addP(offQ, l.kind === 'y' ? [1.2, -0.4] : [0.2, -0.5]), `rank ${offR}`, 14)];
  },
  hints: ({ l }) => {
    const arrows: El2[] = [];
    for (const p of [[-3, -1], [-1, 1], [1, -1], [3, 1], [-3, 2], [3, -2], [0, 0], [-1, -3], [2, -3]] as V2[]) {
      const k = lnK(l, p), L = Math.min(1.1, 0.3 * Math.abs(k));
      arrows.push(pt(p, 'hint', undefined, 4));
      if (L > 0.08) arrows.push(arr(p, addP(p, mulP(ur(RD_TH), Math.sign(k) * L)), 'hint', undefined, 2));
    }
    const [a1, b1] = lnEnds(lnShift(l, 1)), [a2, b2] = lnEnds(lnShift(l, -1));
    const lab = (s: Ln, t: string) => { const f = lnFoot(s), at = addP(f, [0.6, 0.3]); return note([Math.min(4.2, Math.max(-4.2, at[0])), Math.min(2.6, at[1])], t, 13); };
    return [
      [box([-1.6, 4.05], 6.2, 0.6)],
      [note([0, 2.5], 'where no driving?', 15)],
      arrows,
      [seg(a1, b1, 'hint', 1.5, true), seg(a2, b2, 'hint', 1.5, true), lab(lnShift(l, 1), 'speed 1'), lab(lnShift(l, -1), 'speed −1'), note([-3.3, -3.6], 'brackets carry k', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { l }) => l.c !== 0 && lnDist({ kind: l.kind, c: 0 }, p) < 0.3, hint: ({ l }) => [note([0, -3.6], `solve ${lnStr(l)} = 0`, 15)] },
  ],
}));

// ═════════════ 5. stacking flows fills an open set ═════════════
const STAGE_R = 2.5, STAGE_E1 = 2, STAGE_W = 0.8;
/** Annular sector about c between radii r0, r1 and angles a0 → a1 (radians). */
const sector = (c: V2, r0: number, r1: number, a0: number, a1: number, k = 12): V2[] => [
  ...Array.from({ length: k + 1 }, (_, j) => addP(c, mulP(ur(a0 + ((a1 - a0) * j) / k), r0))),
  ...Array.from({ length: k + 1 }, (_, j) => addP(c, mulP(ur(a1 - ((a1 - a0) * j) / k), r1))),
];
const stageGeo = (a1: number, s: number) => { const d = u2(a1), c = mulP(d, -STAGE_R), base = a1 * D; return { d, c, base, w: s * STAGE_W }; };
const STAGE_CAP = ['a patch', 'a curve', 'around q₀', 'an arc'];
// tangent: stage 2's field is parallel to stage 1's (f₂ = f₁ everywhere), so it only slides along the curve: no width.
P.push(defineProbe<{ a1: number; s: number; tangent: boolean; order: number[] }, number>({
  id: 'nonholonomic.interior-nonempty/two-stage-set', concept: 'nonholonomic.interior-nonempty', pattern: 'pick-picture',
  prompt: 'What set do the two stages sweep?', difficulty: 3,
  generate: (r) => ({ a1: r.pick([0, 20, -20, 160, 180, 200]), s: r.sign(), tangent: r.pick([false, false, true]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ a1, s, tangent }) => {
    const { d, c } = stageGeo(a1, s), off = mulP(perpP(d), s * 0.4);
    return scene2([-5, -4.4, 5, 4.2],
      tangent
        ? { k: 'field', f: () => mulP(d, 0.45), step: 1.25, role: 'accent', opacity: 0.45, region: [-4.8, -3.6, 4.8, 3.1] }
        : { k: 'field', f: (p) => mulP(perpP(subP(p, c)), s * 0.35), step: 1.25, role: 'accent', opacity: 0.45, region: [-4.8, -3.6, 4.8, 3.1] },
      pt([0, 0], 'given', 'q₀', 7), arr([0, 0], mulP(d, 1.6), 'given', 'f₁', 3.5),
      tangent ? arr(off, addP(off, mulP(d, 1.4)), 'accent', 'f₂', 3.5) : arr([0, 0], mulP(perpP(d), s * 1.4), 'accent', 'f₂', 3.5),
      rect(-4.9, 3.35, 4.9, 4.15, 'fixed', true),
      txt([-2.4, 3.75], 'stage 1: f₁, t₁ ∈ (0, 2)', 'given', 15), txt([2.5, 3.75], 'stage 2: f₂, t₂ ∈ (0, ε)', 'accent', 15));
  },
  widget: ({ a1, s, tangent, order }) => {
    const { d, c, base, w } = stageGeo(a1, s), V = [-4, -4, 4, 4] as const;
    const pic = (k: number): Scene2 => {
      const els: El2[] = [pt([0, 0], 'given', 'q₀', 5)];
      if (k === 0) els.unshift(poly(sector(c, STAGE_R, STAGE_R + STAGE_E1, base, base + w), 'accent', true, 2, true));
      if (k === 1) els.unshift(seg([0, 0], mulP(d, STAGE_E1 + (tangent ? 0.6 : 0)), 'accent', 4));
      if (k === 2) els.unshift(poly(sector(c, STAGE_R - 1, STAGE_R + 1, base - w / 2, base + w / 2), 'accent', true, 2, true));
      if (k === 3) els.unshift({ k: 'param', f: (t) => addP(c, mulP(ur(base + w * t), STAGE_R)), from: 0, to: 1, role: 'accent', width: 4 });
      return scene2(V, ...els, txt([0, -3.5], STAGE_CAP[k]!, 'fixed', 15));
    };
    return { k: 'choice', options: order.map(pic) };
  },
  truth: ({ tangent, order }) => order.indexOf(tangent ? 1 : 0),
  reveal: ({ a1, s, tangent }) => {
    const { d, c, base, w } = stageGeo(a1, s);
    return tangent
      ? [seg([0, 0], mulP(d, STAGE_E1 + 0.6), 'truth', 5), truthText(addP(mulP(d, 1.3), mulP(perpP(d), -s * 0.7)), 'still a curve', 15)]
      : [poly(sector(c, STAGE_R, STAGE_R + STAGE_E1, base, base + w), 'truth', true, 2, true), truthText(addP(c, mulP(ur(base + w * 0.5), STAGE_R + STAGE_E1 + 0.6)), 'has width', 15)];
  },
  hints: ({ a1, s, tangent }) => {
    const { d, c, base, w } = stageGeo(a1, s), tip = mulP(d, STAGE_E1);
    return [
      [ring([0, 0], 0.5)],
      [nudge([0, 0], mulP(d, 2.2), 'stage 1')],
      [seg([0, 0], tip, 'hint', 5), note(addP(mulP(d, 1), mulP(perpP(d), -s * 0.5)), 'a curve so far', 14)],
      tangent
        ? [nudge(addP(tip, mulP(perpP(d), s * 0.4)), addP(tip, addP(mulP(perpP(d), s * 0.4), mulP(d, 0.8))), 'f₂ ∥ curve'), note(addP(mulP(d, 1), mulP(perpP(d), s * 0.9)), 'points slide along', 14)]
        : [arcR(c, STAGE_R, Math.min(base, base + w), Math.max(base, base + w), 'hint'), arcR(c, STAGE_R + STAGE_E1, Math.min(base, base + w), Math.max(base, base + w), 'hint'), note(addP(c, mulP(ur(base + w * 1.3), STAGE_R + 1)), 'each point turns', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { tangent, order }) => tangent && order[p] === 0, hint: () => [note([0, -3.9], 'f₂ ∥ f₁: no width')] },
    { test: (p, { tangent, order }) => !tangent && order[p] === 1, hint: () => [note([0, -3.9], 'stage 2 adds width')] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, -3.9], 'flow times are positive only')] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, -3.9], 'stage 1 happens first')] },
  ],
}));

const E3: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const v3s = (v: V3) => `(${v.map((x) => n(x)).join(', ')})`;
const firstSolid = (vs: V3[]) => { for (let k = 1; k <= vs.length; k++) if (rankCols(vs.slice(0, k).map((v) => [...v])) === 3) return k; return vs.length; };
P.push(defineProbe<{ vs: V3[] }, number>({
  id: 'nonholonomic.interior-nonempty/stages-to-solid', concept: 'nonholonomic.interior-nonempty', pattern: 'count',
  prompt: 'After how many stages is the set solid?', difficulty: 3,
  generate: (r) => {
    const [a, b, c] = r.shuffle([0, 1, 2]).map((k) => sc3(E3[k]!, r.sign())) as [V3, V3, V3];
    const pat = r.int(0, 3);
    const vs: V3[] = pat === 0 ? [a, b, c, add3(a, c)] : pat === 1 ? [a, sc3(a, -1), b, c] : pat === 2 ? [a, b, add3(a, b), c] : [a, b, c, add3(a, b)];
    return { vs };
  },
  scene: ({ vs }) => scene3([
    { k: 'frame3', g: identity(4), len: 0.5, role: 'fixed' },
    { k: 'point3', at: [0, 0, 0], role: 'given', size: 0.07, label: 'q₀' },
    ...vs.map((v, k): El3 => ({ k: 'arrow3', from: [0, 0, 0], to: sc3(v, 1.5), role: 'accent', label: `f${SUBS[k + 1]}` })),
    ...vs.map((v, k): El3 => ({ k: 'text3', at: [-2.6, 2.4, 1.9 - 0.45 * k], text: `stage ${k + 1}: f${SUBS[k + 1]} = ${v3s(v)}`, role: 'given', size: 15 })),
  ], { distance: 7.5, target: [-0.4, 0.4, 0.4], yaw: 0.7, pitch: 0.4 }),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ vs }) => firstSolid(vs),
  reveal: ({ vs }) => [{ k: 'text3', at: [0, 0, -1.4], text: `solid after ${firstSolid(vs)}`, role: 'truth', size: 18 }],
  hints: ({ vs }) => {
    const b = vs.find((v, k) => k > 0 && rankCols([[...vs[0]!], [...v]]) === 2)!;
    const dims = [1, 2, 3, 4].map((k) => rankCols(vs.slice(0, k).map((v) => [...v])));
    return [
      [ring3([0, 0, 0], 0.3)],
      [note3([0, 0, -1.0], 'tangent adds nothing')],
      [{ k: 'plane3', point: [0, 0, 0], normal: cross3(vs[0]!, b), size: 3, role: 'hint', opacity: 0.2 }],
      [note3([0, 0, -1.5], `dims: ${dims[0]}, ${dims[1]}, …`)],
    ];
  },
  misconceptions: [
    { test: (p, { vs }) => p === 3 && firstSolid(vs) === 4, hint: () => [note3([0, 0, 2.3], 'one stage is tangent')] },
    { test: (p, { vs }) => p === 4 && firstSolid(vs) === 3, hint: () => [note3([0, 0, 2.3], 'first three already independent')] },
    { test: (p) => p < 3, hint: () => [note3([0, 0, 2.3], 'R³ needs three directions')] },
  ],
}));

// Small time: capping every stage at ε = T/n keeps the whole n-stage set reachable within T, and for any ε > 0 the
// set still has width in every direction (only its size shrinks).
interface TbI { n: number; T: number }
const TB_Q: V2 = [0.4, 0.2];
/** Timeline x for time t (0 … 1.5 T across the stage). */
const tbX = (i: TbI, t: number) => -4 + (8 * t) / (1.5 * i.T);
const tbPatch = (i: TbI, e: number, role: Role): El2[] => {
  const c = addP(TB_Q, [-STAGE_R, 0]), f = Math.min(e / i.T, 0.5), rr = 6 * f, w = 1.6 * f;
  return [poly(sector(c, STAGE_R, STAGE_R + rr, 0, w), role, true, 2, true)];
};
const tbBar = (i: TbI, e: number, role: Role, y = -2.3): El2[] => Array.from({ length: i.n }, (_, k) => {
  const x0 = tbX(i, k * e), x1 = tbX(i, (k + 1) * e);
  return [rect(x0, y - 0.25, x1, y + 0.25, role, true), seg([x0, y - 0.3], [x0, y + 0.3], role === 'pred' ? 'pred' : 'given', 1.5)];
}).flat();
P.push(defineProbe<TbI, number>({
  id: 'nonholonomic.interior-nonempty/time-budget', concept: 'nonholonomic.interior-nonempty', pattern: 'set-value',
  prompt: 'Longest time allowed for each stage?', difficulty: 2,
  generate: (r) => ({ n: r.pick([2, 3, 4]), T: r.pick([1.2, 1.8, 2.4]) }),
  scene: (i) => scene2([-5, -3.5, 5, 3.5],
    pt(TB_Q, 'given', 'q₀', 7), arr(TB_Q, addP(TB_Q, [1.4, 0]), 'given', 'f₁', 3),
    seg([-4, -2.3], [4, -2.3], 'fixed', 2), seg([-4, -2.65], [-4, -1.95], 'fixed', 2), seg([tbX(i, i.T), -2.75], [tbX(i, i.T), -1.85], 'given', 3),
    txt([-4, -2.95], '0', 'fixed', 13), txt([tbX(i, i.T), -3.05], `T = ${n(i.T)}`, 'given', 14), txt([-1.6, -2.95], 'time used', 'fixed', 13),
    rect(-4.9, 2.6, 4.9, 3.4, 'fixed', true),
    txt([-2.4, 3.0], `${i.n} stages, each ≤ ε`, 'given', 16), txt([2.4, 3.0], `reach within T = ${n(i.T)}`, 'accent', 16)),
  widget: (i) => ({ k: 'value', min: 0, max: i.T, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => cl(i.T / i.n),
  tolerance: 0.03,
  live: (i, p) => (p > 0.01 ? [...tbPatch(i, p, 'pred'), ...tbBar(i, Math.min(p, (1.5 * i.T) / i.n), 'pred')] : []),
  reveal: (i) => [...tbPatch(i, i.T / i.n, 'truth'), ...tbBar(i, i.T / i.n, 'truth'), truthText([2.6, 1.8], 'still solid', 16), truthText([0, -1.6], `ε = ${n(i.T)} ÷ ${i.n} = ${n(cl(i.T / i.n))}`, 16)],
  hints: (i) => [
    [ring([tbX(i, i.T), -2.3], 0.45)],
    [note([0, -1.6], `${i.n} stages share T`, 14)],
    [note([-2.4, 2.2], `ε between ${n(cl(i.T / (i.n + 1)))} and ${n(cl(i.T / (i.n - 1)))}`, 14)],
    [...tbBar(i, i.T / i.n, 'hint', -1.0), note([2.6, -0.5], `${i.n} blocks fill T`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.T) < 0.03, hint: () => [note([0, 1.6], 'stage times add up', 15)] },
    { test: (p, i) => p < i.T / i.n - 0.03 && p > 0, hint: () => [note([0, 1.6], 'longer still fits in T', 15)] },
  ],
}));

// ═════════════ 6. retracing by reversed inputs ═════════════
type Rev = 'revneg' | 'neg' | 'rev';
const REV_LBL: Record<Rev, string> = { revneg: '−u(T − t)', neg: '−u(t)', rev: 'u(T − t)' };
const recSteps = (a: number, al: number, b: number): Step[] => [{ k: 'd', v: a }, { k: 't', v: al }, { k: 'd', v: b }];
const playSteps = (v: Rev, a: number, al: number, b: number): Step[] =>
  v === 'revneg' ? [{ k: 'd', v: -b }, { k: 't', v: -al }, { k: 'd', v: -a }] : v === 'neg' ? [{ k: 'd', v: -a }, { k: 't', v: -al }, { k: 'd', v: -b }] : [{ k: 'd', v: b }, { k: 't', v: al }, { k: 'd', v: a }];
const REV_V = [-5.5, -4.2, 5.5, 4.3] as const;
interface RevI { S: Pose2; a: number; al: number; b: number; v: Rev }
const revRuns = (i: RevI) => { const rec = runSteps(i.S, recSteps(i.a, i.al, i.b)); const play = runSteps(rec.end, playSteps(i.v, i.a, i.al, i.b)); return { rec, play }; };
const posesIn = (ps: Pose2[]) => ps.every((p) => p.x > -5 && p.x < 5 && p.y > -3.7 && p.y < 2.6);
P.push(defineProbe<RevI, Pose2>({
  id: 'nonholonomic.time-reversal/replay-pose', concept: 'nonholonomic.time-reversal', pattern: 'place-frame',
  prompt: 'Where does the replayed input leave the robot?', difficulty: 3,
  generate: (r) => {
    const v = r.pick(['revneg', 'revneg', 'neg', 'rev'] as Rev[]);
    for (let t = 0; t < 60; t++) {
      const i: RevI = { S: { t: r.pick([0, 90, 180, -90]) * D, x: r.int(-3, 3), y: r.int(-2, 1) }, a: r.int(1, 3), al: r.pick([90, -90]), b: r.int(1, 2), v };
      const { rec, play } = revRuns(i);
      // plain −u(t) with a = b would land back on the start (it ends at S + (a − b)(h − h′)): keep a ≠ b there
      if ((v !== 'neg' || i.a !== i.b) && posesIn([...rec.poses, ...play.poses])) return i;
    }
    return { S: { t: 0, x: -2, y: -2 }, a: 2, al: 90, b: 1, v };
  },
  scene: (i) => {
    const { rec } = revRuns(i), rs = recSteps(i.a, i.al, i.b), ps = playSteps(i.v, i.a, i.al, i.b);
    return scene2(REV_V, { k: 'grid', step: 1, role: 'fixed', labels: 2 },
      rect(-5.45, 2.85, 5.45, 4.25, 'fixed', true),
      txt([-4.6, 3.85], 'record u(t)', 'given', 14), ...tiles(-3.5, 3.85, rs.map(stepLabel), 1.9, 'given', 14),
      txt([-4.6, 3.2], `play ${REV_LBL[i.v]}`, 'accent', 14), ...tiles(-3.5, 3.2, ps.map(stepLabel), 1.9, 'accent', 14),
      ...rec.segs.map(([p, q]) => arr(p, q, 'given', undefined, 2.5)),
      { k: 'frame', pose: i.S, role: 'fixed', len: 0.7, label: 'start' }, ...robot(rec.end, 'given', 0.8));
  },
  widget: (i) => ({ k: 'frame', start: revRuns(i).rec.end, snap: { pos: 0.5, ang: 15 * D } }),
  truth: (i) => { const e = revRuns(i).play.end; return { t: wrap(e.t), x: e.x, y: e.y }; },
  reveal: (i) => { const { play } = revRuns(i); return [...play.segs.map(([p, q]) => arr(p, q, 'truth', undefined, 2.5)), truthFrame(play.end, 'end')]; },
  hints: (i) => {
    const { rec, play } = revRuns(i), E = rec.end, e = play.end, ps = playSteps(i.v, i.a, i.al, i.b);
    const first: V2 = [E.x + Math.sign(ps[0]!.v) * Math.cos(E.t) * 1.1, E.y + Math.sign(ps[0]!.v) * Math.sin(E.t) * 1.1];
    const two = runSteps(E, ps.slice(0, 2));
    return [
      [ring([E.x, E.y], 0.7), note([E.x, E.y - 0.95], 'replay starts', 13)],
      [nudge([E.x, E.y], first, 'first step')],
      [circ([e.x + 0.4, e.y - 0.3], 1.5, 'hint', false, true), note([e.x + 0.4, e.y + 1.5], 'ends in here', 13)],
      [...two.segs.map(([p, q]) => arr(p, q, 'hint', undefined, 2.5)), ...robot(two.end, 'hint', 0.7)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.v === 'revneg' && Math.hypot(p.x - revRuns(i).rec.end.x, p.y - revRuns(i).rec.end.y) < 0.4, hint: () => [note([0, -3.9], 'the replay undoes each step')] },
    { test: (p, i) => i.v !== 'revneg' && Math.hypot(p.x - i.S.x, p.y - i.S.y) < 0.4, hint: () => [note([0, -3.9], 'only −u(T − t) retraces')] },
  ],
}));

interface BoatI { A: V2; dx: number; c: number; T: number; u1: number; u2: number }
const boatPath = (i: BoatI, s: number): V2 => [i.A[0] + i.c * i.T * s * i.dx + i.u1 * s + 0.7 * Math.sin(PI * s), i.A[1] + i.u2 * s + 0.5 * Math.sin(PI * s) * Math.sign(i.u2)];
const BOAT_V = [-6, -4, 6, 4] as const;
P.push(defineProbe<BoatI, V2>({
  id: 'nonholonomic.time-reversal/drift-boat', concept: 'nonholonomic.time-reversal', pattern: 'place-point',
  prompt: 'Where does the boat end after the replay?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const i: BoatI = { A: [r.int(-4, 4), r.int(-2, 2)], dx: r.sign(), c: r.pick([0.5, 1]), T: r.pick([1, 2]), u1: r.int(-1, 1), u2: r.pick([-3, -2, 2, 3]) };
      const B = boatPath(i, 1), E: V2 = [i.A[0] + 2 * i.c * i.T * i.dx, i.A[1]];
      if ([i.A, B, E, boatPath(i, 0.5)].every((p) => inView(p, BOAT_V, 0.8)) && i.A[1] + i.u2 < 3) return i;
    }
    return { A: [-2, -2], dx: 1, c: 1, T: 1, u1: 0, u2: 2 };
  },
  scene: (i) => scene2(BOAT_V, { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    { k: 'field', f: () => [i.dx * i.c, 0], step: 2, scale: 1, role: 'accent', opacity: 0.4 },
    { k: 'param', f: (s) => boatPath(i, s), from: 0, to: 1, role: 'given', width: 2.5 },
    pt(i.A, 'given', 'A', 7), pt(boatPath(i, 1), 'given', 'B', 7),
    rect(-5.9, 3.0, 5.9, 3.9, 'fixed', true),
    txt([-3.4, 3.45], `current ${n(i.c)} m/s ${i.dx > 0 ? '→' : '←'}`, 'accent', 16), txt([0.6, 3.45], `record T = ${i.T} s`, 'given', 16), txt([4.0, 3.45], 'play −u(T − t)', 'given', 16)),
  widget: (i) => ({ k: 'point', start: [i.A[0] > 0 ? -5.3 : 5.3, -3.5], snap: 0.1 }),
  truth: (i) => [i.A[0] + 2 * i.c * i.T * i.dx, i.A[1]],
  tolerance: 0.3,
  reveal: (i) => {
    const E: V2 = [i.A[0] + 2 * i.c * i.T * i.dx, i.A[1]];
    return [{ k: 'param', f: (s) => { const q = boatPath(i, 1 - s); return [q[0] + 2 * i.c * i.T * s * i.dx, q[1]]; }, from: 0, to: 1, role: 'truth', width: 2.5 }, truthPoint(E, 'end')];
  },
  hints: (i) => {
    const A = i.A, B = boatPath(i, 1);
    return [
      [ring(A, 0.45), ring(B, 0.45)],
      [note([0, -3.5], 'current never reverses', 15)],
      [mark(A, 'drift-free end')],
      [nudge([A[0], A[1] - 0.6], [A[0] + i.c * i.T * i.dx, A[1] - 0.6], 'record drift')],
    ];
  },
  misconceptions: [
    { test: (p, i) => lenP(subP(p, i.A)) < 0.4, hint: () => [note([0, -3.5], 'the current keeps pushing it', 15)] },
    { test: (p, i) => lenP(subP(p, [i.A[0] + i.c * i.T * i.dx, i.A[1]])) < 0.4, hint: () => [note([0, -3.5], 'drift acts in both runs', 15)] },
  ],
}));

// ═════════════ 7. interior points give local controllability ═════════════
const PB_R = 2.6;
interface PbI { b0: number; al: number; g: number }
const pbGeo = ({ b0, al, g }: PbI) => { const q0 = mulP(u2(b0), PB_R), qf = rotP(q0, al * D), m = addP(qf, mulP(u2(g), 0.6)); return { q0, qf, m, back: rotP(m, -al * D) }; };
P.push(defineProbe<PbI, V2>({
  id: 'nonholonomic.local-controllability-equiv/pull-back-blob', concept: 'nonholonomic.local-controllability-equiv', pattern: 'place-point',
  prompt: 'Where does the reversed path send m?', difficulty: 3,
  generate: (r) => ({ b0: r.pick([-150, -120, -90, -60, -30, 0, 30, 150, 180]), al: r.pick([60, 90, 120, -60, -90, -120]), g: r.pick([0, 45, 90, 135, 180, 225, 270, 315]) }),
  scene: (i) => {
    const { q0, qf, m } = pbGeo(i), a0 = i.b0 * D, a1 = (i.b0 + i.al) * D;
    return scene2([-4.5, -4, 4.5, 4],
      { k: 'field', f: (p) => mulP(perpP(p), Math.sign(i.al) * 0.3), step: 1.8, role: 'fixed', opacity: 0.35 },
      pt([0, 0], 'fixed', undefined, 4),
      ...curl([0, 0], PB_R, a0, a1, 'given', undefined, 2.5),
      circ(qf, 0.85, 'accent', true), pt(q0, 'given', 'q₀', 7), pt(qf, 'given', 'q_f', 5), pt(m, 'accent', 'm', 6),
      txt([0, 3.6], 'reverse: flow back', 'given', 15));
  },
  widget: () => ({ k: 'point', start: [3.7, -3.4], snap: 0.1 }),
  truth: (i) => clP(pbGeo(i).back),
  tolerance: 0.25,
  reveal: (i) => { const { qf, back } = pbGeo(i); return [circ(rotP(qf, -i.al * D), 0.85, 'truth', false, true), truthPoint(back, 'm′')]; },
  hints: (i) => {
    const { q0, m } = pbGeo(i), rm = lenP(m), am = Math.atan2(m[1], m[0]);
    return [
      [ring(m, 0.4)],
      [...curl([0, 0], rm, am, am - Math.sign(i.al) * 0.5, 'hint'), note(addP(m, mulP(unitP(m), 0.9)), 'ride it back', 14)],
      [circ(q0, 1.1, 'hint', false, true), note(addP(q0, [0, 1.4]), 'near q₀', 14)],
      [arcR([0, 0], rm, Math.min(am, am - (i.al * D) / 2), Math.max(am, am - (i.al * D) / 2), 'hint'), mark(rotP(m, (-i.al * D) / 2), 'halfway')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const { q0, qf, m } = pbGeo(i); return lenP(subP(p, addP(q0, subP(m, qf)))) < 0.3; }, hint: () => [note([0, -3.6], 'the flow turns it too')] },
    { test: (p, i) => lenP(subP(p, pbGeo(i).q0)) < 0.3, hint: () => [note([0, -3.6], 'm sits off q_f')] },
  ],
}));

// The premise near q_f decides the answer: piece 2 (the reversed piece 1) carries q_f to q₀ and moves the whole
// set with it (drawn as a translation along the path), so an open set around q_f gives one around q₀, a set with
// q_f on its rim gives q₀ on the rim, and a mere curve through q_f gives a curve through q₀.
type BlobPrem = 'blob' | 'rim' | 'curve';
interface BlobI { bend: number; prem: BlobPrem; u: number; w: number; order: number[] }
const blobPath = (bend: number) => (s: number): V2 => [-3 + 5.4 * s, -1.2 + 2.4 * s + bend * Math.sin(PI * s)];
/** The premise set drawn around the point P (q_f in the scene, q₀ after the pull-back). */
const blobSet = (i: BlobI, P: V2, prem: BlobPrem, role: Role, fill = true): El2 =>
  prem === 'curve' ? { k: 'param', f: (t) => addP(P, blobCv(i, t)), from: -1, to: 1, role, width: 5 }
    : circ(prem === 'rim' ? addP(P, mulP(u2(i.u), 0.9)) : addP(P, mulP(u2(i.u), 0.25)), 0.9, role, fill);
/** The reachable curve's shape (relative to its centre point), t ∈ [−1, 1]. */
const blobCv = (i: BlobI, t: number): V2 => addP(mulP(u2(i.w), 1.3 * t), mulP(perpP(u2(i.w)), 0.4 * t * t));
const blobTruth = (i: BlobI) => (i.prem === 'blob' ? 0 : i.prem === 'rim' ? 1 : 3);
P.push(defineProbe<BlobI, number>({
  id: 'nonholonomic.local-controllability-equiv/where-is-q0', concept: 'nonholonomic.local-controllability-equiv', pattern: 'pick-picture',
  prompt: 'Which picture shows the final reachable set?', difficulty: 2,
  generate: (r) => ({ bend: r.pick([-1.2, -0.7, 0.7, 1.2]), prem: r.pick(['blob', 'rim', 'curve'] as BlobPrem[]), u: r.pick([45, 135, -45, -135, 90]), w: r.pick([-60, -20, 30, 70]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: (i) => {
    const f = blobPath(i.bend), q0 = f(0), qf = f(1);
    return scene2([-5, -3.6, 5, 3.6],
      { k: 'param', f, from: 0, to: 0.96, role: 'given', width: 2.5 }, arr(f(0.96), qf, 'given', undefined, 2.5), txt(addP(f(0.5), [-0.3, 0.45]), 'piece 1', 'given', 14),
      blobSet(i, qf, i.prem, 'accent'), txt([3.4, -2.2], i.prem === 'curve' ? 'reachable: curve' : 'reachable: open set', 'accent', 14),
      { k: 'param', f: (s) => addP(f(1 - s), [0.35, -0.35]), from: 0.04, to: 0.9, role: 'accent', width: 2, dash: true },
      arr(addP(f(0.1), [0.35, -0.35]), addP(f(0.04), [0.35, -0.35]), 'accent', 'piece 2: reversed', 2),
      pt(q0, 'given', 'q₀', 7), pt(qf, 'given', 'q_f', 6));
  },
  widget: (i) => {
    const f = blobPath(i.bend), q0 = f(0), qf = f(1), V = [-5, -3.6, 5, 3.6] as const;
    const pic = (k: number): Scene2 => scene2(V,
      { k: 'param', f, from: 0, to: 1, role: 'fixed', width: 1.5 },
      k === 0 && blobSet(i, q0, 'blob', 'accent'), k === 1 && blobSet(i, q0, 'rim', 'accent'),
      k === 2 && blobSet(i, qf, 'blob', 'accent'), k === 3 && blobSet(i, q0, 'curve', 'accent'),
      pt(q0, 'given', 'q₀', 7), pt(qf, 'fixed', 'q_f', 5));
    return { k: 'choice', options: i.order.map(pic) };
  },
  truth: (i) => i.order.indexOf(blobTruth(i)),
  reveal: (i) => {
    const f = blobPath(i.bend), q0 = f(0), qf = f(1), sh = subP(q0, qf);
    const e = i.prem === 'curve' ? addP(qf, blobCv(i, 1)) : i.prem === 'rim' ? addP(qf, mulP(u2(i.u), 1.8)) : addP(qf, mulP(u2(i.u), 1.15));
    return [blobSet(i, q0, i.prem, 'truth', i.prem !== 'curve'), { k: 'param', f: (s) => addP(f(1 - s), subP(e, qf)), from: 0, to: 1, role: 'truth', width: 1.5, dash: true }, truthPoint(addP(e, sh)),
      truthText([-3, 2.9], i.prem === 'blob' ? 'q₀ inside' : i.prem === 'rim' ? 'q₀ on edge' : 'a curve', 16)];
  },
  hints: (i) => {
    const f = blobPath(i.bend), q0 = f(0), qf = f(1);
    const e = i.prem === 'curve' ? addP(qf, blobCv(i, -1)) : i.prem === 'rim' ? addP(qf, mulP(u2(i.u), 1.8)) : addP(qf, mulP(u2(i.u), -0.65));
    return [
      [ring(qf, 1.15)],
      [nudge(addP(f(0.5), [0, -0.9]), addP(f(0.3), [0, -0.9]), 'reverse piece')],
      [mark(q0), note(addP(q0, [-0.2, -0.8]), 'q_f lands here', 14), note([2.5, -2.9], 'whole set moves', 14)],
      [mark(e), { k: 'param', f: (s) => addP(f(1 - s), subP(e, qf)), from: 0, to: 0.9, role: 'hint', width: 2 }, mark(addP(e, subP(q0, qf)))],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.order[p] === 2, hint: () => [note([0, 3.1], 'piece 2 carries it back')] },
    { test: (p, i) => i.prem === 'curve' && i.order[p] !== 3, hint: () => [note([0, 3.1], 'a curve maps to a curve')] },
    { test: (p, i) => i.prem === 'rim' && i.order[p] === 0, hint: () => [note([0, 3.1], 'q_f on edge: q₀ on edge')] },
    { test: (p, i) => i.prem === 'blob' && i.order[p] === 1, hint: () => [note([0, 3.1], 'q_f inside maps to q₀')] },
    { test: (p, i) => i.prem !== 'curve' && i.order[p] === 3, hint: () => [note([0, 3.1], 'a whole set moves back')] },
  ],
}));

// ═════════════ 8. chaining local reachable sets ═════════════
interface ViaI { r: number; L: number }
const viaTruth = ({ r, L }: ViaI) => Math.ceil(L / r - 1e-9) - 1;
const viaV = ({ r, L }: ViaI) => [-L / 2 - r - 0.6, -r - 1.6, L / 2 + r + 0.6, r + 1.6] as const;
P.push(defineProbe<ViaI, number>({
  id: 'nonholonomic.via-point-steering/fewest-vias', concept: 'nonholonomic.via-point-steering', pattern: 'count',
  prompt: 'Fewest via points to steer q₀ to q_f?', difficulty: 2,
  generate: (r) => {
    const rr = r.pick([1, 1.5, 2]);
    for (let t = 0; t < 30; t++) { const k = r.int(3, 6), L = cl((k - r.pick([0.3, 0.5, 0.7])) * rr); if (L <= 9.5) return { r: rr, L }; }
    return { r: rr, L: 2.5 * rr };
  },
  scene: (i) => {
    const q0: V2 = [-i.L / 2, 0], qf: V2 = [i.L / 2, 0], V = viaV(i);
    return scene2(V,
      seg(q0, qf, 'given', 2.5), circ(q0, i.r, 'accent', true), arr(q0, addP(q0, [0, i.r]), 'accent', `reach ${n(i.r)}`, 2),
      pt(q0, 'given', 'q₀', 7), pt(qf, 'given', 'q_f', 7),
      txt([0, V[3] - 0.6], `distance ${n(i.L)}`, 'given', 17), txt([0, V[1] + 0.6], 'same reach everywhere', 'fixed', 14));
  },
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: viaTruth,
  live: (i, p) => {
    const q0: V2 = [-i.L / 2, 0], h = i.L / (p + 1);
    return Array.from({ length: p }, (_, j): El2[] => { const c: V2 = [q0[0] + (j + 1) * h, 0]; return [circ(c, i.r, 'pred', false, true), pt(c, 'pred', undefined, 5)]; }).flat();
  },
  reveal: (i) => {
    const k = viaTruth(i), h = i.L / (k + 1);
    return [...Array.from({ length: k }, (_, j) => truthPoint([-i.L / 2 + (j + 1) * h, 0])), truthText([0, viaV(i)[1] + 1.1], `${k} via points`, 18)];
  },
  hints: (i) => [
    [ring([-i.L / 2, 0], i.r + 0.15)],
    [note([0, viaV(i)[1] + 1.1], `each hop ≤ ${n(i.r)}`, 15)],
    [note([0, viaV(i)[1] + 1.6], `${n(i.L)} ÷ ${n(i.r)} hops`, 15)],
    [note([0, i.r + 0.4], `${n(i.L)} ÷ ${n(i.r)} = ${n(i.L / i.r)}`, 16)],
  ],
  misconceptions: [
    { test: (p, i) => p === viaTruth(i) + 1, hint: (i) => [note([0, -i.r - 0.6], 'q_f needs no via point', 15)] },
    { test: (p, i) => p < viaTruth(i) && (p + 1) * 2 * i.r >= i.L, hint: (i) => [note([0, -i.r - 0.6], 'next point must be reachable', 15)] },
  ],
}));

const PROOF_TRUE = ['a path exists', 'finitely many hops'];
const PROOF_FALSE = ['the actual inputs', 'the shortest path', 'a parking recipe', 'the fastest route'];
P.push(defineProbe<{ cards: string[]; ok: boolean[] }, number[]>({
  id: 'nonholonomic.via-point-steering/what-proof-gives', concept: 'nonholonomic.via-point-steering', pattern: 'pick-picture',
  prompt: 'Pick everything the covering proof guarantees.', difficulty: 2,
  generate: (r) => {
    const nt = r.pick([1, 2]), t = r.shuffle([...PROOF_TRUE]).slice(0, nt), f = r.shuffle([...PROOF_FALSE]).slice(0, 4 - nt);
    const all = r.shuffle([...t.map((s) => ({ s, ok: true })), ...f.map((s) => ({ s, ok: false }))]);
    return { cards: all.map((c) => c.s), ok: all.map((c) => c.ok) };
  },
  scene: () => scene2([-6, -3, 6, 3],
    ...carTop(-4.6, -0.3, 0, 0, 1.2, 'given', 0.35),
    rect(3.6, -0.9, 5.6, 0.4, 'fixed', false, true), txt([4.6, 0.85], 'parking spot', 'fixed', 14),
    seg([-4.6, -0.3], [4.4, -0.3], 'fixed', 1.5, true),
    ...[-4.6, -2.4, -0.2, 2.0, 4.2].map((x) => circ([x, -0.3], 1.3, 'accent', false, true)),
    ...[-2.4, -0.2, 2.0].map((x) => pt([x, -0.3], 'accent', undefined, 5)),
    txt([0, 2.2], 'reachable disk chain', 'given', 18), txt([0, -2.3], 'inputs: ?', 'given', 20)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((s) => textCard(s, 20)) }),
  truth: ({ ok }) => ok.map((o, j) => (o ? j : -1)).filter((j) => j >= 0),
  reveal: () => [truthText([0, -2.3], 'existence, not recipe', 20)],
  hints: () => [
    [ring([-0.2, -0.3], 1.5)],
    [note([0, 1.4], 'it proves existence', 15)],
    [note([0, -1.7], 'no formula for u(t)', 15)],
    [seg([-4.6, -0.3], [4.4, -0.3], 'hint', 4), ...[-4.6, -2.4, -0.2, 2.0, 4.2].map((x) => circ([x, -0.3], 1.3, 'hint', false, false, 2)), note([3.8, 2.2], 'finitely many disks', 14)],
  ],
  misconceptions: [
    { test: (p, { ok }) => p.some((j) => !ok[j]), hint: () => [note([0, -2.85], 'existence, not a recipe', 15)] },
    { test: (p, { ok }) => ok.some((o, j) => o && !p.includes(j)), hint: () => [note([0, -2.85], 'finitely many disks suffice', 15)] },
  ],
}));

// ═════════════ 9. rescaling time ═════════════
interface ResI { w1: number; w2: number; th: number; k: number; t: number }
/** Unicycle with unit speed, turn rate w1 on [0, 2) and w2 on [2, 4]; exact pose at time s. */
function resPose(i: ResI, s: number): Pose2 { const p = resPose0(i, s); return { t: p.t, x: p.x, y: p.y + resY0(i) }; }
/** Start height: −1.5, moved so the whole 4 s path stays between y = −3.6 and 2.5 (clear of the header). */
function resY0(i: ResI): number {
  let lo = 9, hi = -9;
  for (let s = 0; s <= 4.001; s += 0.1) { const y = resPose0(i, s).y; lo = Math.min(lo, y); hi = Math.max(hi, y); }
  return Math.min(Math.max(-1.5, -3.6 - lo), 2.5 - hi);
}
function resPose0({ w1, w2, th }: ResI, s: number): Pose2 {
  const arc = (p: Pose2, w: number, dt: number): Pose2 => Math.abs(w) < 1e-9
    ? { t: p.t, x: p.x + dt * Math.cos(p.t), y: p.y + dt * Math.sin(p.t) }
    : { t: p.t + w * dt, x: p.x + (Math.sin(p.t + w * dt) - Math.sin(p.t)) / w, y: p.y - (Math.cos(p.t + w * dt) - Math.cos(p.t)) / w };
  const p0: Pose2 = { t: th * D, x: -2, y: 0 }, a = arc(p0, w1, Math.min(s, 2));
  return s <= 2 ? a : arc(a, w2, s - 2);
}
P.push(defineProbe<ResI, V2>({
  id: 'nonholonomic.time-rescaling/where-at-time', concept: 'nonholonomic.time-rescaling', pattern: 'place-point',
  prompt: 'Where is the robot at the asked time?', difficulty: 2,
  promptFor: ({ t }) => `Where is it at t = ${n(t)} s?`,
  generate: (r) => {
    const k = r.pick([2, 3, 0.5]);
    return { w1: r.pick([0.5, -0.5, 0]), w2: r.pick([0.6, -0.6]), th: r.pick([0, 30, -30, 60]), k, t: k === 0.5 ? r.pick([2, 4, 6]) : k === 2 ? r.pick([1, 1.5, 2]) : 1 };
  },
  scene: (i) => scene2([-5, -4, 5, 4], { k: 'grid', step: 1, role: 'fixed' },
    { k: 'param', f: (s) => { const p = resPose(i, s); return [p.x, p.y]; }, from: 0, to: 4, role: 'given', width: 2.5 },
    ...[1, 2, 3, 4].flatMap((s) => { const p = resPose(i, s); return [pt([p.x, p.y], 'given', `${s} s`, 5)]; }),
    ...robot(resPose(i, 0), 'given', 0.8),
    rect(-4.9, 3.0, 4.9, 3.9, 'fixed', true),
    txt([-2.5, 3.45], 'old: u(t), ticks 1 s', 'given', 15), txt([2.5, 3.45], `new: ũ(t) = ${n(i.k)}·u(${n(i.k)}t)`, 'accent', 16)),
  widget: () => ({ k: 'point', start: [4.2, -3.4], snap: 0.1 }),
  truth: (i) => { const p = resPose(i, i.k * i.t); return [cl(p.x), cl(p.y)]; },
  tolerance: 0.25,
  reveal: (i) => {
    const p = resPose(i, i.k * i.t);
    // new-time ticks: the old tick at s seconds is passed at s / k seconds
    const ticks = [1, 2, 3, 4].flatMap((s) => { const q = resPose(i, s); return [pt([q.x, q.y], 'truth', undefined, 4), txt([q.x + 0.75, q.y - 0.45], `${n(s / i.k)} s`, 'truth', 13)]; });
    return [...ticks, truthPoint([p.x, p.y]), circ([p.x, p.y], 0.35, 'truth', false), truthText([-2.5, 2.6], `t_new = t_old ÷ ${n(i.k)}`, 15)];
  },
  hints: (i) => {
    const s = i.k * i.t, lo = resPose(i, Math.max(0, s - 1)), hi = resPose(i, Math.min(4, s + 1));
    return [
      [ring([resPose(i, 0).x, resPose(i, 0).y], 0.7)],
      [note([0, -3.6], 'same path, faster', 15)],
      [mark([lo.x, lo.y]), mark([hi.x, hi.y]), note([2.5, 2.6], 'between these', 14)],
      [note([2.5, 2.1], `old time = ${n(i.k)} × ${n(i.t)} s`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const q = resPose(i, i.t); return Math.abs(i.k - 1) > 0 && lenP(subP(p, [q.x, q.y])) < 0.3; }, hint: (i) => [note([0, -3.2], i.k > 1 ? 'faster inputs cover more' : 'slower inputs cover less', 15)] },
    { test: (p, i) => { const q = resPose(i, i.t / i.k); return lenP(subP(p, [q.x, q.y])) < 0.3; }, hint: () => [note([0, -3.2], 'multiply time by the factor', 15)] },
  ],
}));

interface SqI { T: number; h: number; a: number; b: number }
const SQ_Y = 0.45;
P.push(defineProbe<SqI, number>({
  id: 'nonholonomic.time-rescaling/squash-height', concept: 'nonholonomic.time-rescaling', pattern: 'set-value',
  prompt: 'How tall must the squashed input be?', difficulty: 2,
  generate: (r) => { const T = r.pick([2, 3, 4]), full = r() < 0.5; return { T, h: r.pick([1, 1.5, 2]), a: full ? 0 : 0.5, b: full ? T : T - 0.5 }; },
  scene: (i) => {
    const x1 = i.T + 1.5;
    return scene2([-0.9, -1.4, x1 + 2.2, 5.2],
      seg([0, 0], [i.T + 0.3, 0], 'fixed', 2), seg([0, 0], [0, 4.6], 'fixed', 2), seg([x1, 0], [x1 + 1.3, 0], 'fixed', 2), seg([x1, 0], [x1, 4.6], 'fixed', 2),
      rect(i.a, 0, i.b, i.h * SQ_Y, 'accent', true), txt([(i.a + i.b) / 2, i.h * SQ_Y + 0.35], `height ${n(i.h)}`, 'accent', 15),
      txt([0, -0.45], '0', 'fixed', 13), txt([i.T, -0.45], `T = ${i.T}`, 'fixed', 13), txt([x1, -0.45], '0', 'fixed', 13), txt([x1 + 1, -0.45], '1', 'fixed', 13),
      seg([x1 + 1, -0.15], [x1 + 1, 0.15], 'fixed', 2), seg([i.T, -0.15], [i.T, 0.15], 'fixed', 2),
      txt([i.T / 2, -1.0], 'u(t) on [0, T]', 'given', 15), txt([x1 + 0.6, -1.0], 'ũ on [0, 1]', 'given', 15),
      rect(x1 + i.a / i.T, 0, x1 + i.b / i.T, 4.4, 'fixed', false, true));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.5, start: 0, display: 'slider' }),
  truth: (i) => i.T * i.h,
  live: (i, p) => (p > 0 ? [rect(i.T + 1.5 + i.a / i.T, 0, i.T + 1.5 + i.b / i.T, p * SQ_Y, 'pred', true)] : []),
  reveal: (i) => [
    { ...rect(i.a, 0, i.b, i.h * SQ_Y, 'truth', true), opacity: 0.35 } as El2, { ...rect(i.T + 1.5 + i.a / i.T, 0, i.T + 1.5 + i.b / i.T, i.T * i.h * SQ_Y, 'truth', true), opacity: 0.35 } as El2,
    truthText([i.T + 2.1, i.T * i.h * SQ_Y + 0.35], n(i.T * i.h), 18),
    truthText([(i.T + 2.8) / 2, 5.0], `${n(i.h)}·${n(i.b - i.a)} = ${n(i.T * i.h)}·${n((i.b - i.a) / i.T)}`, 16),
  ],
  hints: (i) => [
    [rect(i.a, 0, i.b, i.h * SQ_Y, 'hint', false)],
    [note([i.T / 2, 4.6], 'keep the area', 15)],
    [note([i.T / 2, 4.0], `width ÷ ${i.T}`, 15)],
    [note([i.T / 2, 3.4], `area = ${n(i.h * (i.b - i.a))}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => p === i.h, hint: (i) => [note([i.T / 2, 2.8], 'same height arrives short', 15)] },
    { test: (p, i) => Math.abs(p - i.h / i.T) < 0.3, hint: (i) => [note([i.T / 2, 2.8], 'narrower needs taller', 15)] },
  ],
}));

// ═════════════ 10. the rank condition is also necessary ═════════════
type LeafSys = 'flat' | 'saddle' | 'twist' | 'uniz' | 'one';
const LEAF: Record<LeafSys, { F: Fld[]; S: [string, string]; br: string }> = {
  flat: { F: [() => [1, 0, 0], () => [0, 1, 0]], S: ['(1, 0, 0)', '(0, 1, 0)'], br: '0' },
  saddle: { F: [(q) => [1, 0, q[1]!], (q) => [0, 1, q[0]!]], S: ['(1, 0, y)', '(0, 1, x)'], br: '0' },
  twist: { F: [() => [1, 0, 0], (q) => [0, 1, q[0]!]], S: ['(1, 0, 0)', '(0, 1, x)'], br: '(0, 0, 1)' },
  uniz: { F: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), 0], () => [0, 0, 1]], S: ['(cos z, sin z, 0)', '(0, 0, 1)'], br: '(sin z, −cos z, 0)' },
  one: { F: [() => [1, 0, 0], () => [2, 0, 0]], S: ['(1, 0, 0)', '(2, 0, 0)'], br: '0' },
};
const LQ: Q = [0.5, 0.5, 0];
const leafRank = (k: LeafSys) => growth(LEAF[k].F, LQ, 3)[2]!;
const rankToCard = (r: number) => (r === 3 ? 0 : r === 2 ? 1 : 2);
P.push(defineProbe<{ sys: LeafSys; order: number[] }, number>({
  id: 'nonholonomic.rank-condition-necessary/leaf-shape', concept: 'nonholonomic.rank-condition-necessary', pattern: 'pick-picture',
  prompt: 'What shape is the reachable set?', difficulty: 3,
  generate: (r) => ({ sys: r.pick(['flat', 'saddle', 'saddle', 'twist', 'uniz', 'one'] as LeafSys[]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ sys }) => {
    const L = LEAF[sys], g1 = v3s3(L.F[0]!(LQ)), g2 = v3s3(L.F[1]!(LQ));
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'point3', at: [0, 0, 0], role: 'given', size: 0.07, label: 'q₀' },
      { k: 'arrow3', from: [0, 0, 0], to: sc3(g1, 1.2), role: 'accent', label: 'g₁' },
      { k: 'arrow3', from: [0, 0, 0], to: sc3(g2, 1.2), role: 'accent', label: 'g₂' },
      { k: 'text3', at: [0, 0, 2.2], text: `g₁ = ${L.S[0]}   g₂ = ${L.S[1]}`, role: 'given', size: 18 },
      { k: 'text3', at: [0, 0, 1.75], text: 'q = (x, y, z) in R³', role: 'fixed', size: 14 },
    ], { distance: 6, target: [0, 0, 0.6], yaw: 0.7, pitch: 0.35 });
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map(shapeCard) }),
  truth: ({ sys, order }) => order.indexOf(rankToCard(leafRank(sys))),
  reveal: ({ sys }) => {
    const rk = leafRank(sys), L = LEAF[sys], els: El3[] = [{ k: 'text3', at: [0, 0, -1.1], text: `closure rank = ${rk}`, role: 'truth', size: 18 }];
    if (rk === 3) {
      const b = v3s3(lie(L.F[0]!, L.F[1]!)(LQ));
      els.push({ k: 'arrow3', from: [0, 0, 0], to: sc3(b, 1.2), role: 'truth', label: '[g₁, g₂]' });
    } else if (rk === 1) {
      const g = v3s3(L.F[0]!(LQ)), u = sc3(g, 1.6 / Math.hypot(...g));
      els.push({ k: 'segment3', a: sc3(u, -1), b: u, role: 'truth', width: 4 }, { k: 'text3', at: add3(u, [0, 0, 0.3]), text: 'trapped line', role: 'truth', size: 15 });
    } else {
      // the leaf through q₀ = LQ, drawn relative to q₀: z − xy stays constant (saddle) or z stays 0 (flat)
      const Z = (X: number, Y: number) => (sys === 'saddle' ? (X + LQ[0]!) * (Y + LQ[1]!) - LQ[0]! * LQ[1]! : 0) + 0.02;
      const g = [-0.7, -0.35, 0, 0.35, 0.7], ts = Array.from({ length: 15 }, (_, j) => -0.7 + j * 0.1);
      for (const c of g) {
        els.push({ k: 'path3', pts: ts.map((t): V3 => [t, c, Z(t, c)]), role: 'truth', width: 2 });
        els.push({ k: 'path3', pts: ts.map((t): V3 => [c, t, Z(c, t)]), role: 'truth', width: 2 });
      }
      els.push({ k: 'text3', at: [0.8, -0.8, Z(0.7, -0.7) + 0.35], text: 'trapped leaf', role: 'truth', size: 15 });
    }
    return els;
  },
  hints: ({ sys }) => [
    [ring3([0, 0, 0], 0.3)],
    [note3([0, 0, -0.7], 'bracket them first')],
    [{ k: 'text3', at: [0, 0, 1.3], text: `[g₁, g₂] = ${LEAF[sys].br}`, role: 'hint', size: 16 }],
    [note3([0, 0, -1.2], `dim Δ̄ = ${leafRank(sys)}`)],
  ],
  misconceptions: [
    { test: (p, { sys, order }) => leafRank(sys) < 3 && order[p] === 0, hint: () => [note3([0, 0, -1.6], 'a leaf traps the motion')] },
    { test: (p, { sys, order }) => leafRank(sys) === 3 && order[p] !== 0, hint: () => [note3([0, 0, -1.6], 'the bracket leaves the leaf')] },
    { test: (p, { sys, order }) => leafRank(sys) === 1 && order[p] === 1, hint: () => [note3([0, 0, -1.6], 'g₂ is parallel to g₁')] },
  ],
}));
function v3s3(x: number[]): V3 { return [x[0]!, x[1]!, x[2]!]; }

// Each card shows the closure Δ̄ at q₀ in R³: g₁, g₂ and their bracket (deeper brackets add nothing here).
// Full rank (the bracket leaves the g₁g₂ plane) is needed; a bracket inside the plane, or zero, leaves a 2D leaf.
type RvdKind = 'out' | 'in' | 'zero';
interface RvdCard { g1: V3; g2: V3; kind: RvdKind; b: V3 }
const RVD_DIRS: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0.7, 0.7, 0], [0, 0.7, 0.7], [0.7, 0, 0.7], [0.7, -0.7, 0]];
const rvdOk = (c: RvdCard) => c.kind === 'out';
const RVD_CAM: V3 = [Math.cos(0.45) * Math.cos(0.6), Math.cos(0.45) * Math.sin(0.6), Math.sin(0.45)];
/** Pairs (g₁, g₂) whose plane faces the card camera well enough to see an arrow leave it. */
const RVD_PAIRS: [V3, V3][] = RVD_DIRS.flatMap((a, j) => RVD_DIRS.slice(j + 1).map((b): [V3, V3] => [a, b]))
  .filter(([a, b]) => { const nn = unit3(cross3(a, b)); return Math.hypot(...cross3(a, b)) > 0.5 && Math.abs(nn[0] * RVD_CAM[0] + nn[1] * RVD_CAM[1] + nn[2] * RVD_CAM[2]) >= 0.45; });
P.push(defineProbe<{ cards: RvdCard[] }, number[]>({
  id: 'nonholonomic.rank-condition-necessary/rank-vs-dimension', concept: 'nonholonomic.rank-condition-necessary', pattern: 'pick-picture',
  prompt: 'Which can be locally controllable?', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 50; t++) {
      const cards: RvdCard[] = [0, 1, 2, 3].map(() => {
        const [g1, g2] = r.shuffle([...r.pick(RVD_PAIRS)]) as [V3, V3], kind = r.pick(['out', 'out', 'in', 'zero'] as RvdKind[]);
        const b: V3 = kind === 'out' ? sc3(unit3(cross3(g1, g2)), r.sign()) : kind === 'in' ? unit3(add3(sc3(g1, r.pick([0.6, -0.6])), sc3(g2, r.pick([0.6, -0.6])))) : [0, 0, 0];
        return { g1, g2, kind, b: [cl(b[0]), cl(b[1]), cl(b[2])] };
      });
      const full = cards.filter(rvdOk).length;
      if (full >= 1 && full <= 3 && cards.every((c) => rankCols([[...c.g1], [...c.g2]]) === 2)) return { cards };
    }
    return { cards: [{ g1: [1, 0, 0], g2: [0, 1, 0], kind: 'out', b: [0, 0, 1] }, { g1: [1, 0, 0], g2: [0, 0, 1], kind: 'in', b: [0.71, 0, 0.71] }, { g1: [0, 1, 0], g2: [0, 0, 1], kind: 'zero', b: [0, 0, 0] }, { g1: [0.7, 0.7, 0], g2: [0, 0, 1], kind: 'out', b: [0.71, -0.71, 0] }] };
  },
  scene: () => scene2([-6, -3, 6, 3],
    poly([[-4.5, -1.6], [-0.5, -2.2], [0.8, 0.6], [-3.2, 1.2]], 'accent', true, 2, true),
    poly([[-4.5, -0.6], [-0.5, -1.2], [0.8, 1.6], [-3.2, 2.2]], 'fixed', false, 1.5, true, true),
    poly([[-4.5, -2.6], [-0.5, -3.2], [0.8, -0.4], [-3.2, 0.2]], 'fixed', false, 1.5, true, true),
    pt([-1.8, -0.5], 'given', 'q₀', 7), txt([3.4, 1.9], 'n = 3', 'given', 18), txt([3.4, 1.1], 'Δ̄ = span{g₁, g₂, [g₁, g₂]}', 'given', 15), txt([3.4, 0.3], 'leaves of Δ̄', 'accent', 16)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((c: RvdCard) => scene3([
    { k: 'path3', pts: [[0, 0, 0], sc3(c.g1, 1.2), add3(sc3(c.g1, 1.2), sc3(c.g2, 1.2)), sc3(c.g2, 1.2)], closed: true, role: 'fixed', width: 1.5 },
    { k: 'plane3', point: [0, 0, 0], normal: cross3(c.g1, c.g2), size: 2.6, role: 'fixed', opacity: 0.12 },
    { k: 'point3', at: [0, 0, 0], role: 'given', size: 0.07 },
    { k: 'arrow3', from: [0, 0, 0], to: sc3(c.g1, 1.2), role: 'accent', label: 'g₁' },
    { k: 'arrow3', from: [0, 0, 0], to: sc3(c.g2, 1.2), role: 'accent', label: 'g₂' },
    c.kind === 'zero' ? { k: 'text3', at: [0, 0, -1.1], text: '[g₁, g₂] = 0', role: 'given', size: 14 } : { k: 'arrow3', from: [0, 0, 0], to: sc3(c.b, 1.2), role: 'given', label: '[g₁, g₂]' },
  ], { distance: 5, target: [0.2, 0.2, 0.2], yaw: 0.6, pitch: 0.45 })) }),
  truth: ({ cards }) => cards.map((c: RvdCard, j: number) => (rvdOk(c) ? j : -1)).filter((j: number) => j >= 0),
  reveal: () => [poly([[-4.5, -1.6], [-0.5, -2.2], [0.8, 0.6], [-3.2, 1.2]], 'truth', false, 3, true), truthText([-1.6, 2.6], 'rank 2: trapped leaf', 15), truthText([3.4, -1.0], 'need rank 3', 20)],
  hints: () => [
    [ring([-1.8, -0.5], 0.5)],
    [note([3.4, -0.6], 'count independent arrows', 15)],
    [note([3.4, -1.4], 'in plane: rank 2', 15)],
    [note([3.4, -2.2], 'leaves trap motion', 15)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((j) => cards[j]!.kind === 'in'), hint: () => [note([0, 2.6], 'bracket stays in plane', 15)] },
    { test: (p, { cards }) => p.some((j) => cards[j]!.kind === 'zero'), hint: () => [note([0, 2.6], 'zero bracket adds nothing', 15)] },
    { test: (p, { cards }) => cards.some((c: RvdCard, j: number) => rvdOk(c) && !p.includes(j)), hint: () => [note([0, 2.6], 'bracket leaves the plane', 15)] },
  ],
}));

// ═════════════ 11. conserved momentum as a constraint ═════════════
/** Floating disc body with a rod arm hinged at its centre. Body angle th, arm angle relative psi (radians). */
const floater = (th: number, psi: number, role: Role = 'given', armRole?: Role): El2[] => {
  const tip = mulP(ur(th + psi), 2.3);
  return [seg(mulP(ur(th + psi), 0.5), tip, armRole ?? role, 6), circ(tip, 0.22, armRole ?? role, true),
    circ([0, 0], 0.95, role, true), seg(mulP(ur(th), -0.85), mulP(ur(th), 0.85), role, 3), pt(mulP(ur(th), 0.85), role, undefined, 5), pt([0, 0], role, undefined, 4)];
};
interface ArmI { Ib: number; Ia: number; th0: number; psi0: number; dpsi: number }
const armTruth = (i: ArmI) => wrap((i.th0 - (i.Ia / (i.Ia + i.Ib)) * i.dpsi) * D);
P.push(defineProbe<ArmI, number>({
  id: 'nonholonomic.momentum-constraint/arm-turns-body', concept: 'nonholonomic.momentum-constraint', pattern: 'set-angle',
  prompt: 'Where does the body stripe point now?', difficulty: 3,
  generate: (r) => { const [Ib, Ia] = r.pick([[3, 1], [2, 1], [1, 1], [1, 2]] as [number, number][]); return { Ib, Ia, th0: r.pick([0, 30, 90, -60, 150]), psi0: r.pick([-90, 0, 90, 180]), dpsi: r.pick([60, 120, 180, -60, -120, -180]) }; },
  scene: (i) => scene2([-4.2, -3.3, 4.2, 3.3],
    ...floater(i.th0 * D, i.psi0 * D),
    ...curl([0, 0], 1.75, (i.th0 + i.psi0) * D, (i.th0 + i.psi0 + i.dpsi) * D, 'accent', `${degS(i.dpsi)} vs body`),
    txt([-3.2, 2.9], `I_body = ${i.Ib}`, 'given', 16), txt([-3.2, 2.35], `I_arm = ${i.Ia}`, 'given', 16), txt([3.2, 2.9], 'total L = 0', 'accent', 16)),
  widget: (i) => ({ k: 'angle', center: [0, 0], start: i.th0 * D, radius: 1.4 }),
  truth: armTruth,
  live: (i, p) => floater(p, (i.psi0 + i.dpsi) * D, 'pred'),
  reveal: (i) => {
    const dth = -(i.Ia / (i.Ia + i.Ib)) * i.dpsi, a0 = i.th0 * D, b0 = (i.th0 + i.psi0) * D;
    return [...floater(armTruth(i), (i.psi0 + i.dpsi) * D, 'truth'),
      ...curl([0, 0], 1.1, a0, a0 + dth * D, 'truth', 'body'),
      ...curl([0, 0], 2.75, b0, b0 + (dth + i.dpsi) * D, 'truth', `arm ${degS(dth + i.dpsi)}`),
      truthText([3.2, -2.9], `Δθ = ${degS(dth)}`, 18),
      truthText([-1.6, -2.9], `${i.Ib}·(${degS(dth)}) + ${i.Ia}·(${degS(dth + i.dpsi)}) = 0`, 15)];
  },
  hints: (i) => {
    const s = -Math.sign(i.dpsi), a0 = i.th0 * D;
    return [
      [ring([0, 0], 1.1)],
      [...curl([0, 0], 1.25, a0, a0 + s * 0.7, 'hint', 'opposite way')],
      [arcR([0, 0], 1.6, Math.min(a0, a0 - i.dpsi * D), Math.max(a0, a0 - i.dpsi * D), 'hint', true), note([3.2, -2.3], 'less than arm', 14)],
      [note([3.2, -1.7], 'I_b Δθ = −I_a(Δθ + Δψ)', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.sign(wrap(p - i.th0 * D)) === Math.sign(i.dpsi) && angleDiff(p, i.th0 * D) > 5 * D, hint: () => [note([0, -3.0], 'body turns against arm', 15)] },
    { test: (p, i) => angleDiff(p, (i.th0 - i.dpsi) * D) < 8 * D, hint: () => [note([0, -3.0], 'arm turns less in world', 15)] },
    { test: (p, i) => angleDiff(p, i.th0 * D) < 5 * D, hint: () => [note([0, -3.0], 'total momentum must stay zero', 15)] },
  ],
}));

// Each card's allowed velocities at a fixed q, drawn in a small (v₁, v₂) plane: a Pfaffian (linear) constraint
// gives a line through 0 (stopping, scaling and adding stay allowed); energy-like equations give curves that miss 0,
// and the product θ̇₁θ̇₂ = 0 gives both axes (closed under scaling but not under adding).
type PfSet = { k: 'line'; a: number } | { k: 'ell'; rx: number; ry: number } | { k: 'axes' };
const PF: { s: string; ok: boolean; set: PfSet }[] = [
  { s: 'I₁θ̇₁ + I₂θ̇₂ = 0', ok: true, set: { k: 'line', a: -45 } }, { s: 'm₁ẋ₁ + m₂ẋ₂ = 0', ok: true, set: { k: 'line', a: -27 } },
  { s: 'Iθ̇ + mr²(θ̇ + ψ̇) = 0', ok: true, set: { k: 'line', a: -63 } }, { s: 'cos θ ẋ + sin θ ẏ = 0', ok: true, set: { k: 'line', a: 120 } },
  { s: '½I₁θ̇₁² + ½I₂θ̇₂² = E', ok: false, set: { k: 'ell', rx: 0.62, ry: 0.4 } }, { s: 'ẋ² + ẏ² = 1', ok: false, set: { k: 'ell', rx: 0.55, ry: 0.55 } },
  { s: 'θ̇₁ θ̇₂ = 0', ok: false, set: { k: 'axes' } }, { s: '½mv² + mgh = E', ok: false, set: { k: 'ell', rx: 0.45, ry: 0.45 } },
];
const PF_X = [-4.5, -1.5, 1.5, 4.5], PF_Y = 0.1, PF_H = 1.25, LET = 'ABCD';
const pfSetEls = (k: number, c: V2, role: Role): El2[] => {
  const st = PF[k]!.set;
  if (st.k === 'line') { const u = u2(st.a); return [seg(addP(c, mulP(u, -PF_H)), addP(c, mulP(u, PF_H)), role, 3)]; }
  if (st.k === 'axes') return [seg(addP(c, [-PF_H, 0]), addP(c, [PF_H, 0]), role, 3), seg(addP(c, [0, -PF_H]), addP(c, [0, PF_H]), role, 3)];
  return [{ k: 'param', f: (t) => addP(c, [st.rx * Math.cos(t), st.ry * Math.sin(t)]), from: 0, to: 2 * PI, role, width: 3 }];
};
/** A sample allowed velocity on card k's set (relative to the panel centre). */
const pfV = (k: number): V2 => { const st = PF[k]!.set; return st.k === 'line' ? mulP(u2(st.a), 0.5) : st.k === 'axes' ? [0.5, 0] : [st.rx, 0]; };
const pfV2 = (k: number): V2 => { const st = PF[k]!.set; return st.k === 'line' ? mulP(u2(st.a), -0.35) : st.k === 'axes' ? [0, 0.5] : [0, st.ry]; };
P.push(defineProbe<{ cards: number[] }, number[]>({
  id: 'nonholonomic.momentum-constraint/which-are-pfaffian', concept: 'nonholonomic.momentum-constraint', pattern: 'pick-picture',
  prompt: 'Which equations act as Pfaffian constraints?', difficulty: 2,
  generate: (r) => {
    const nt = r.int(1, 3), t = r.shuffle([0, 1, 2, 3]).slice(0, nt), f = r.shuffle([4, 5, 6, 7]).slice(0, 4 - nt);
    return { cards: r.shuffle([...t, ...f]) };
  },
  scene: ({ cards }) => scene2([-6, -3, 6, 3],
    txt([0, 2.55], 'allowed velocities (v₁, v₂)', 'given', 16),
    ...cards.flatMap((k, j) => { const c: V2 = [PF_X[j]!, PF_Y]; return [
      seg(addP(c, [-PF_H - 0.1, 0]), addP(c, [PF_H + 0.1, 0]), 'fixed', 1), seg(addP(c, [0, -PF_H - 0.1]), addP(c, [0, PF_H + 0.1]), 'fixed', 1),
      ...pfSetEls(k, c, 'accent'), txt(addP(c, [0, -1.75]), LET[j]!, 'given', 18)]; }),
    txt([0, -2.65], 'Pfaffian: A(q) q̇ = 0', 'accent', 15)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((k) => textCard(PF[k]!.s, 20)) }),
  truth: ({ cards }) => cards.map((k, j) => (PF[k]!.ok ? j : -1)).filter((j) => j >= 0),
  reveal: ({ cards }) => [...cards.flatMap((k, j) => (PF[k]!.ok ? pfSetEls(k, [PF_X[j]!, PF_Y], 'truth') : [])), truthText([0, -2.65], 'line through 0', 18)],
  hints: ({ cards }) => [
    [...PF_X.map((x) => ring([x, PF_Y], 0.25)), note([-3.6, 1.75], 'v = 0 allowed?', 14)],
    [...cards.flatMap((k, j) => { const c: V2 = [PF_X[j]!, PF_Y]; return [mark(addP(c, pfV(k))), { k: 'point', at: addP(c, mulP(pfV(k), 2)), role: 'hint', size: 6 } as El2, seg(c, addP(c, mulP(pfV(k), 2)), 'hint', 1, true)]; }), note([0, 1.75], 'is 2v allowed?', 14)],
    [...cards.flatMap((k, j) => { const c: V2 = [PF_X[j]!, PF_Y], s = addP(pfV(k), pfV2(k)); return [mark(addP(c, pfV2(k))), { k: 'point', at: addP(c, s), role: 'hint', size: 6 } as El2]; }), note([3.6, 1.75], 'sums allowed?', 14)],
    [note([0, -2.25], 'only lines through 0', 14)],
  ],
  misconceptions: [
    { test: (p, { cards }) => p.some((j) => PF[cards[j]!]!.set.k === 'axes'), hint: () => [note([0, 2.15], 'sum leaves the axes', 15)] },
    { test: (p, { cards }) => p.some((j) => !PF[cards[j]!]!.ok), hint: () => [note([0, 2.15], 'not linear in velocities', 15)] },
    { test: (p, { cards }) => cards.some((k, j) => PF[k]!.ok && !p.includes(j)), hint: () => [note([0, 2.15], 'momentum is linear in q̇', 15)] },
  ],
}));

// ═════════════ 12. hopping robot in flight ═════════════
const hopK = (l: number) => (l + 0.5) ** 2 / (1 + (l + 0.5) ** 2);
interface HopCard { l: number; dp: number }
// Every layout (4 leg lengths × 4 swings) whose winner beats the runner-up by 15% and is neither the card with the
// extreme leg nor the one with the extreme swing among its own four: no one-factor rule picks it.
const HOP_LS = [0, 0.25, 0.5, 1, 1.5, 2], HOP_DPS = [20, 30, 45, 60, 75, 90];
const hopVal = (c: HopCard) => hopK(c.l) * c.dp;
const hopBest = (cards: HopCard[], most: boolean) => { const v = cards.map(hopVal); return v.indexOf(most ? Math.max(...v) : Math.min(...v)); };
const HOP_VALID: Record<'most' | 'least', HopCard[][]> = (() => {
  const out = { most: [] as HopCard[][], least: [] as HopCard[][] };
  const subsets = (xs: number[], k: number): number[][] => (k === 0 ? [[]] : xs.flatMap((x, j) => subsets(xs.slice(j + 1), k - 1).map((r) => [x, ...r])));
  const perms = (xs: number[]): number[][] => (xs.length <= 1 ? [xs] : xs.flatMap((x, j) => perms([...xs.slice(0, j), ...xs.slice(j + 1)]).map((r) => [x, ...r])));
  const dpOrders = subsets(HOP_DPS, 4).flatMap(perms);
  for (const ls of subsets(HOP_LS, 4)) for (const dps of dpOrders) {
    const cards = ls.map((l, j) => ({ l, dp: dps[j]! })), v = cards.map(hopVal), s = [...v].sort((x, y) => y - x);
    for (const most of [true, false]) {
      const ok = most ? s[0]! > 1.15 * s[1]! : s[2]! > 1.15 * s[3]!, w = cards[hopBest(cards, most)]!;
      const exL = most ? Math.max(...ls) : Math.min(...ls), exD = most ? Math.max(...dps) : Math.min(...dps);
      if (ok && w.l !== exL && w.dp !== exD) out[most ? 'most' : 'least'].push(cards);
    }
  }
  return out;
})();
P.push(defineProbe<{ cards: HopCard[]; most: boolean }, number>({
  id: 'nonholonomic.hopping-robot-model/biggest-turn', concept: 'nonholonomic.hopping-robot-model', pattern: 'pick-picture',
  prompt: 'Which leg swing turns the body most?', difficulty: 3,
  promptFor: ({ most }) => `Which leg swing turns the body ${most ? 'most' : 'least'}?`,
  generate: (r) => { const most = r() < 0.5; return { cards: r.shuffle([...r.pick(HOP_VALID[most ? 'most' : 'least'])]), most }; },
  scene: () => scene2([-6, -3.2, 6, 3.2],
    ...hopper([-3.6, 0.6], 0, 0.5, 1.0, 'given', 0.8), ...curl([-3.6, 0.6], 2.6, -PI / 2 + 0.5, -PI / 2 + 1.0, 'accent', 'ψ̇'),
    txt([2.2, 2.0], 'θ̇ = −k(ℓ) ψ̇', 'given', 26), txt([2.2, 0.7], 'k = m(ℓ+d)²/(J + m(ℓ+d)²)', 'given', 18),
    txt([2.2, -0.5], 'J = 1, m = 1, d = 0.5', 'fixed', 16)),
  widget: ({ cards }) => ({ k: 'choice', options: cards.map((c) => scene2([-2.2, -2.6, 2.2, 1.8],
    ...hopper([0, 0.6], 0, 0, c.l, 'given', 0.55), arcR([0, 0.6], 1.5 + c.l * 0.5, -PI / 2, -PI / 2 + c.dp * D, 'accent', true),
    txt([0, -2.3], `ℓ = ${n(c.l)}, Δψ = ${c.dp}°`, 'given', 15))) }),
  truth: ({ cards, most }) => hopBest(cards, most),
  reveal: ({ cards, most }) => { const j = hopBest(cards, most); return [truthText([2.2, -1.6], `|Δθ| = ${n(hopVal(cards[j]!), 0)}°`, 20), truthText([2.2, -2.3], `${n(hopK(cards[j]!.l), 2)} × ${cards[j]!.dp}°`, 16)]; },
  hints: ({ cards }) => [
    [box([2.2, 1.35], 7.0, 2.2)],
    [note([2.2, -1.3], 'longer leg: bigger k', 15)],
    [note([2.2, -1.9], '|Δθ| = k · Δψ', 15)],
    [...[...cards].sort((x, y) => x.l - y.l).map((c, j) => note([j < 2 ? 0.9 : 3.5, j % 2 === 0 ? -2.5 : -2.95], `ℓ = ${n(c.l)}: k ${n(hopK(c.l), 2)}`, 13))],
  ],
  misconceptions: [
    { test: (p, { cards, most }) => cards[p]!.dp === (most ? Math.max : Math.min)(...cards.map((c) => c.dp)), hint: () => [note([-3.6, -2.7], 'leg length matters too', 15)] },
    { test: (p, { cards, most }) => cards[p]!.l === (most ? Math.max : Math.min)(...cards.map((c) => c.l)), hint: () => [note([-3.6, -2.7], 'swing size matters too', 15)] },
  ],
}));

// Build the momentum balance yourself: the foot (mass m) sits at ℓ + d from the body's centre and turns at θ̇ + ψ̇.
const HOP_SC = 1.6;
interface HopBI { J: number; m: number; l: number; dp: number; th0: number }
const HOP_D = 0.5;
const hopBK = (i: HopBI, dd = HOP_D) => (i.m * (i.l + dd) ** 2) / (i.J + i.m * (i.l + dd) ** 2);
const hopBTruth = (i: HopBI) => wrap((i.th0 - hopBK(i) * i.dp) * D);
const HOPB_C: V2 = [-1.6, 0.9];
P.push(defineProbe<HopBI, number>({
  id: 'nonholonomic.hopping-robot-model/body-turn-from-leg', concept: 'nonholonomic.hopping-robot-model', pattern: 'set-angle',
  prompt: 'Where does the body point after the swing?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 80; t++) {
      const i: HopBI = { J: r.pick([1, 2, 3]), m: r.pick([1, 2]), l: r.pick([0.5, 1, 1.5]), dp: r.pick([60, 90, 120, -60, -90, -120]), th0: r.pick([0, 20, -20]) };
      const k = hopBK(i), kl = hopBK(i, 0);
      if (Math.abs(k - kl) * Math.abs(i.dp) >= 14 && (1 - k) * Math.abs(i.dp) >= 14) return i;
    }
    return { J: 3, m: 1, l: 0.5, dp: 90, th0: 0 };
  },
  scene: (i) => {
    const c = HOPB_C, rb = 0.6, legDir = ur(i.th0 * D - PI / 2), side = mulP(perpP(legDir), -0.75);
    const hip = addP(c, mulP(legDir, HOP_SC * HOP_D)), foot = addP(c, mulP(legDir, HOP_SC * (HOP_D + i.l)));
    const fa = Math.atan2(foot[1] - c[1], foot[0] - c[0]);
    return scene2([-5.2, -3.6, 5.2, 3.6],
      ...hopper(c, i.th0 * D, 0, HOP_SC * (HOP_D + i.l) - rb - 0.5, 'given', rb),
      pt(hip, 'given', undefined, 5),
      seg(addP(c, side), addP(hip, side), 'fixed', 1.5), seg(addP(hip, side), addP(foot, side), 'fixed', 1.5),
      txt(addP(addP(c, side), mulP(legDir, HOP_SC * HOP_D / 2 + 0.1)), `d = ${HOP_D}`, 'fixed', 13),
      txt(addP(addP(hip, mulP(side, 1.0)), mulP(legDir, HOP_SC * i.l / 2)), `ℓ = ${n(i.l)}`, 'fixed', 13),
      txt(addP(foot, [0.55, -0.1]), `m = ${i.m}`, 'given', 15), txt(addP(c, [-1.25, 0.55]), `J = ${i.J}`, 'given', 15),
      ...curl(c, HOP_SC * (HOP_D + i.l) + 0.25, fa, fa + i.dp * D, 'accent', `swing ${degS(i.dp)}`),
      txt([3.2, 2.9], 'in flight, L = 0', 'fixed', 15), txt([3.2, 2.3], 'Δψ = leg − body', 'fixed', 14));
  },
  widget: (i) => ({ k: 'angle', center: HOPB_C, start: (i.th0 + 180) * D, radius: 1.0 }),
  truth: hopBTruth,
  live: (i, p) => hopper(HOPB_C, p, i.dp * D, HOP_SC * (HOP_D + i.l) - 1.1, 'pred', 0.6),
  reveal: (i) => {
    const k = hopBK(i), L = n(i.m * (i.l + HOP_D) ** 2, 2);
    return [...hopper(HOPB_C, hopBTruth(i), i.dp * D, HOP_SC * (HOP_D + i.l) - 1.1, 'truth', 0.6),
      truthText([3.2, -1.6], `k = ${L}/(${i.J} + ${L})`, 15), truthText([3.2, -2.3], `Δθ = ${degS(-k * i.dp)}`, 18)];
  },
  hints: (i) => {
    const c = HOPB_C, legDir = ur(i.th0 * D - PI / 2), foot = addP(c, mulP(legDir, HOP_SC * (HOP_D + i.l)));
    return [
      [ring(foot, 0.4), seg(c, foot, 'hint', 2, true)],
      [note([3.2, 1.3], 'leg inertia m(ℓ+d)²', 14)],
      [note([3.2, 0.7], 'foot turns θ̇ + ψ̇', 14)],
      [note([3.2, 0.1], 'Jθ̇ + m(ℓ+d)²(θ̇+ψ̇) = 0', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, (i.th0 - i.dp) * D) < 6 * D, hint: () => [note([0, -3.3], 'J resists: smaller turn', 15)] },
    { test: (p, i) => angleDiff(p, (i.th0 - hopBK(i, 0) * i.dp) * D) < 5 * D, hint: () => [note([0, -3.3], 'foot sits at ℓ + d', 15)] },
    { test: (p, i) => Math.sign(wrap(p - i.th0 * D)) === Math.sign(i.dp) && angleDiff(p, i.th0 * D) > 5 * D, hint: () => [note([0, -3.3], 'body turns against leg', 15)] },
  ],
}));

const KFR: Record<number, string> = { 0.25: '1/4', 0.5: '1/2', 0.75: '3/4' };
interface HopI { kS: number; kL: number; startLong: boolean; extFirst: boolean; dp: number; th0: number }
const hopSwingK = (i: HopI) => ((i.extFirst ? !i.startLong : i.startLong) ? i.kL : i.kS);
const hopTruth = (i: HopI) => wrap((i.th0 - hopSwingK(i) * i.dp) * D);
P.push(defineProbe<HopI, number>({
  id: 'nonholonomic.hopping-robot-model/extend-and-swing', concept: 'nonholonomic.hopping-robot-model', pattern: 'set-angle',
  prompt: 'Where does the body point after both steps?', difficulty: 3,
  generate: (r) => { const [kS, kL] = r.pick([[0.25, 0.5], [0.5, 0.75], [0.25, 0.75]] as [number, number][]); return { kS, kL, startLong: r() < 0.5, extFirst: r() < 0.5, dp: r.pick([60, 90, 120, -60, -90, -120]), th0: r.pick([0, 20, -20, 45]) }; },
  scene: (i) => {
    const c: V2 = [-1.2, 0.4], l0 = i.startLong ? 1.3 : 0.2, l1 = i.startLong ? 0.2 : 1.3;
    const lenStep = i.startLong ? 'retract leg' : 'extend leg', sw = `swing ${degS(i.dp)}`;
    return scene2([-5.2, -3.6, 5.2, 3.6],
      ...hopper(c, i.th0 * D, 0, l1, 'fixed', 0.7), ...hopper(c, i.th0 * D, 0, l0, 'given', 0.7),
      txt([3.0, 2.9], 'θ̇ = −k ψ̇', 'given', 22), txt([3.0, 2.1], `short leg: k = ${KFR[i.kS]}`, 'given', 15), txt([3.0, 1.5], `long leg: k = ${KFR[i.kL]}`, 'given', 15),
      ...tiles(1.0, 0.3, ['1: ' + (i.extFirst ? lenStep : sw)], 3.9, 'accent', 15), ...tiles(1.0, -0.55, ['2: ' + (i.extFirst ? sw : lenStep)], 3.9, 'accent', 15),
      txt([3.0, -1.5], 'in flight, L = 0', 'fixed', 14));
  },
  widget: (i) => ({ k: 'angle', center: [-1.2, 0.4], start: i.th0 * D, radius: 1.3 }),
  truth: hopTruth,
  live: (i, p) => hopper([-1.2, 0.4], p, i.dp * D, i.startLong ? 0.2 : 1.3, 'pred', 0.7),
  reveal: (i) => [...hopper([-1.2, 0.4], hopTruth(i), i.dp * D, i.startLong ? 0.2 : 1.3, 'truth', 0.7), truthText([3.0, -2.4], `Δθ = ${degS(-hopSwingK(i) * i.dp)}`, 18)],
  hints: (i) => [
    [box([3.0, -0.12], 4.2, 1.8)],
    [note([3.0, -2.0], 'resizing: no turn', 14)],
    [note([3.0, -2.6], 'k while swinging', 14)],
    [note([3.0, -3.2], `Δθ = −k · ${degS(i.dp)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => angleDiff(p, (i.th0 - (hopSwingK(i) === i.kS ? i.kL : i.kS) * i.dp) * D) < 6 * D, hint: () => [note([-1.2, -3.2], 'which leg length while swinging?', 15)] },
    { test: (p, i) => angleDiff(p, i.th0 * D) < 6 * D, hint: () => [note([-1.2, -3.2], 'the swing still turns it', 15)] },
    { test: (p, i) => angleDiff(p, (i.th0 - i.dp) * D) < 6 * D, hint: () => [note([-1.2, -3.2], 'the leg keeps some', 15)] },
  ],
}));

// ═════════════ 13. planar space robot ═════════════
const SR = { M: 4, Ib: 0.6, m: 1, La: 1.1, hx: 0.6 };
type SRS = [number, number, number, number, number];          // cx, cy, θ, ψ₁ (left), ψ₂ (right)
function srRates(s: SRS, dp: [number, number]): SRS {
  const [cx, cy, th, p1, p2] = s, c: V2 = [cx, cy];
  const hs = [rotP([-SR.hx, 0], th), rotP([SR.hx, 0], th)], us = [ur(th + p1), ur(th + p2)];
  const tips = [0, 1].map((i) => addP(addP(c, hs[i]!), mulP(us[i]!, SR.La)));
  const cr = (a: V2, b: V2) => a[0] * b[1] - a[1] * b[0];
  const mom = (cd: V2, thd: number, pd: [number, number]): number[] => {
    let Px = SR.M * cd[0], Py = SR.M * cd[1], L = SR.Ib * thd + SR.M * cr(c, cd);
    for (let i = 0; i < 2; i++) {
      const v = addP(addP(cd, mulP(perpP(hs[i]!), thd)), mulP(perpP(us[i]!), SR.La * (thd + pd[i]!)));
      Px += SR.m * v[0]; Py += SR.m * v[1]; L += SR.m * cr(tips[i]!, v);
    }
    return [Px, Py, L];
  };
  const cols = [mom([1, 0], 0, [0, 0]), mom([0, 1], 0, [0, 0]), mom([0, 0], 1, [0, 0])], b = mom([0, 0], 0, dp);
  const x = solve(cols[0]!.map((_, i) => cols.map((cc) => cc[i]!)), b.map((v) => -v)) ?? [0, 0, 0];
  return [x[0]!, x[1]!, x[2]!, dp[0], dp[1]];
}
function srRun(s: SRS, d1: number, d2: number, N = 120): SRS {
  const dp: [number, number] = [d1 / N, d2 / N];
  for (let k = 0; k < N; k++) { const k1 = srRates(s, dp), mid = s.map((v, i) => v + k1[i]! / 2) as SRS, k2 = srRates(mid, dp); s = s.map((v, i) => v + k2[i]!) as SRS; }
  return s;
}
const srDraw = (s: SRS, role: Role = 'given', dash = false): El2[] => {
  const [cx, cy, th, p1, p2] = s, c: V2 = [cx, cy];
  const arm = (h: V2, p: number): El2[] => { const a = addP(c, rotP(h, th)), t = addP(a, mulP(ur(th + p), SR.La)); return [seg(a, t, role, 5, dash), circ(t, 0.17, role, !dash, dash), pt(a, role, undefined, 4)]; };
  return [{ k: 'body', pose: { t: th, x: cx, y: cy }, shape: rectPts(-0.6, -0.45, 0.6, 0.45), role, ...(dash ? { dash, opacity: 0.6 } : {}) },
    seg(c, addP(c, mulP(ur(th + PI / 2), 0.42)), role, 3), ...arm([-SR.hx, 0], p1), ...arm([SR.hx, 0], p2)];
};
// Step 2 sends both arms back by a fraction f of step 1. Along this one-dimensional shape path the body angle
// depends only on where the arms are, so the body returns to the angle it had when the arms were at al·(1 − f).
interface SrI { th0: number; al: number; f: number }
const sr1 = (i: SrI) => srRun([0, 0, i.th0 * D, PI, 0], i.al * D, i.al * D);
const sr2 = (i: SrI) => srRun(sr1(i), -i.al * i.f * D, -i.al * i.f * D);
P.push(defineProbe<SrI, number>({
  id: 'nonholonomic.space-robot-model/arms-there-and-back', concept: 'nonholonomic.space-robot-model', pattern: 'set-angle',
  prompt: 'Where does the body point after step 2?', difficulty: 3,
  generate: (r) => ({ th0: r.pick([0, 20, -20, 40]), al: r.pick([60, 90, 120, -60, -90, -120]), f: r.pick([1, 0.5, 0.5, 1 / 3]) }),
  scene: (i) => {
    const s0: SRS = [0, 0, i.th0 * D, PI, 0], s1 = sr1(i);
    // the body stripe's direction at each sixth of the step-1 arm sweep
    const ticks = [0, 1, 2, 3, 4, 5, 6].map((j) => srRun(s0, (i.al * j * D) / 6, (i.al * j * D) / 6, 40)[2] + PI / 2);
    return scene2([-4.5, -3.4, 4.5, 3.4],
      ...srDraw(s0, 'fixed', true), ...srDraw(s1, 'given'),
      ...curl([0, 0], 0.32, s0[2] + PI / 2, s1[2] + PI / 2, 'given'),
      ...ticks.map((a, j) => seg(mulP(ur(a), 1.95), mulP(ur(a), j % 3 === 0 ? 2.45 : 2.25), 'fixed', 2)),
      txt(mulP(ur(ticks[0]! - Math.sign(i.al) * -0.32), 2.25), 'arms 0°', 'fixed', 12), txt(mulP(ur(ticks[6]! + Math.sign(i.al) * -0.32), 2.25), `arms ${degS(i.al)}`, 'fixed', 12),
      ...tiles(-4.3, 3.0, [`1: arms ${degS(i.al)} ✓`, `2: arms ${degS(-i.al * i.f)}`], 2.9, 'accent', 15),
      txt([-3.3, -3.0], 'dashed: start', 'fixed', 14), txt([3.3, -3.0], 'total L = 0', 'accent', 15));
  },
  widget: (i) => ({ k: 'angle', center: [0, 0], start: wrap(sr1(i)[2] + PI / 2), radius: 1.6 }),
  truth: (i) => wrap(sr2(i)[2] + PI / 2),
  live: (i, p) => { const s1 = sr1(i), a = i.al * (1 - i.f) * D; return srDraw([s1[0], s1[1], p - PI / 2, PI + a, a], 'pred'); },
  reveal: (i) => [...srDraw(sr2(i), 'truth'), truthText([3.3, -2.4], i.f === 1 ? 'back to start' : `arms at ${degS(i.al * (1 - i.f))}`, 18)],
  hints: (i) => {
    const s1 = sr1(i), s2 = sr2(i), a0 = s2[2] + PI / 2, a1 = s1[2] + PI / 2, gh = srRun([0, 0, i.th0 * D, PI, 0], i.al * (1 - i.f) * D, i.al * (1 - i.f) * D);
    return [
      [box([-1.3, 3.0], 6.1, 0.8)],
      [note([3.3, 1.6], 'arms set body', 14), note([3.3, 1.1], 'path runs back', 14)],
      [arcR([0, 0], 1.9, Math.min(a1, a0 + (a0 - a1) * 0.4), Math.max(a1, a0 + (a0 - a1) * 0.4), 'hint', true)],
      [...srDraw(gh, 'hint', true), note([3.3, 0.4], `arms at ${degS(i.al * (1 - i.f))}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, sr1(i)[2] + PI / 2) < 6 * D, hint: () => [note([0, -3.0], 'the arms moved back too', 15)] },
    { test: (p, i) => i.f < 1 && angleDiff(p, i.th0 * D + PI / 2) < 5 * D, hint: () => [note([0, -3.0], 'arms went only part way', 15)] },
    { test: (p, i) => angleDiff(p, 2 * sr2(i)[2] - sr1(i)[2] + PI / 2) < 6 * D, hint: () => [note([0, -3.0], 'reverse motion undoes the turn', 15)] },
  ],
}));

type SrMove = 'left' | 'right' | 'mirror';
const SR_CAP = ['counter-clockwise', 'clockwise', 'no turn'];
const srMoveD = (mv: SrMove, a: number): [number, number] => (mv === 'left' ? [a, 0] : mv === 'right' ? [0, a] : [-a, a]);
P.push(defineProbe<{ mv: SrMove; a: number; order: number[] }, number>({
  id: 'nonholonomic.space-robot-model/one-arm-sign', concept: 'nonholonomic.space-robot-model', pattern: 'pick-picture',
  prompt: 'Which way does the body turn?', difficulty: 2,
  generate: (r) => ({ mv: r.pick(['left', 'right', 'mirror'] as SrMove[]), a: r.pick([60, 90, -60, -90]), order: r.shuffle([0, 1, 2]) }),
  scene: ({ mv, a }) => {
    const s0: SRS = [0, 0, 0, PI, 0], [d1, d2] = srMoveD(mv, a * D);
    const hinge = (h: V2, p: number, d: number): El2[] => (Math.abs(d) < 1e-9 ? [] : curl(h, SR.La + 0.35, p, p + d, 'accent', `${degS(d / D)}`));
    return scene2([-4.5, -3, 4.5, 3],
      ...srDraw(s0, 'given'), ...hinge([-SR.hx, 0], PI, d1), ...hinge([SR.hx, 0], 0, d2),
      txt([0, 2.6], mv === 'mirror' ? 'both arms swing' : `${mv} arm swings`, 'given', 17), txt([0, -2.6], 'floating, L = 0', 'fixed', 15));
  },
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => {
    const t = k === 0 ? 0.45 : k === 1 ? -0.45 : 0;
    return scene2([-2, -2, 2, 2], { k: 'body', pose: { t: 0, x: 0, y: 0.2 }, shape: rectPts(-0.8, -0.6, 0.8, 0.6), role: 'fixed', dash: true },
      { k: 'body', pose: { t, x: 0, y: 0.2 }, shape: rectPts(-0.8, -0.6, 0.8, 0.6), role: 'accent' },
      ...(k < 2 ? curl([0, 0.2], 1.25, PI / 2, PI / 2 + t * 1.4, 'accent') : []), txt([0, -1.6], SR_CAP[k]!, 'fixed', 15));
  }) }),
  truth: ({ mv, a, order }) => { const [d1, d2] = srMoveD(mv, a * D), th = srRun([0, 0, 0, PI, 0], d1, d2)[2]; return order.indexOf(Math.abs(th) < D ? 2 : th > 0 ? 0 : 1); },
  reveal: ({ mv, a }) => { const [d1, d2] = srMoveD(mv, a * D), s = srRun([0, 0, 0, PI, 0], d1, d2); return [...srDraw(s, 'truth'), truthText([3.2, 2.0], `Δθ = ${degS(s[2] / D)}`, 18)]; },
  hints: ({ mv, a }) => {
    const [d1, d2] = srMoveD(mv, a * D);
    const react = (h: V2, d: number): El2[] => (Math.abs(d) < 1e-9 ? [] : curl(h, 0.45, PI / 2, PI / 2 - Math.sign(d) * 1.2, 'hint'));
    return [
      [...(d1 ? [ring([-SR.hx - 0.6, 0], 0.8)] : []), ...(d2 ? [ring([SR.hx + 0.6, 0], 0.8)] : [])],
      [note([-3.2, 2.0], 'total L stays 0', 14)],
      [note([-3.2, 1.4], 'body counter-rotates', 14)],
      [...react([-SR.hx, 0], d1), ...react([SR.hx, 0], d2), note([-3.2, 0.8], 'reaction per arm', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { mv, order }) => mv === 'mirror' && order[p] !== 2, hint: () => [note([0, -2.0], 'mirror swings cancel out', 15)] },
    { test: (p, { mv, a, order }) => mv !== 'mirror' && order[p] === (a > 0 ? 0 : 1), hint: () => [note([0, -2.0], 'body turns against arm', 15)] },
    { test: (p, { mv, order }) => mv !== 'mirror' && order[p] === 2, hint: () => [note([0, -2.0], 'one arm alone must react', 15)] },
  ],
}));

// The same swing turns the body by different amounts in different arm postures (the field entries change with the
// arm angles): a swinging tip far from the centre carries more momentum (bigger turn); an idle arm stretched far out
// adds inertia (smaller turn). Truths from the exact momentum balance (srRun).
type SrPv = 'swing' | 'idle';
interface SrPI { v: SrPv; post: number[]; a: number; most: boolean }
const srPostState = (v: SrPv, ang: number): SRS => (v === 'swing' ? [0, 0, 0, ang * D, 0] : [0, 0, 0, PI, ang * D]);
const srPostTurn = (i: SrPI, ang: number) => srRun(srPostState(i.v, ang), i.a * D, 0, 60)[2] / D;
const srPostBest = (i: SrPI) => { const v = i.post.map((g) => Math.abs(srPostTurn(i, g))); return v.indexOf(i.most ? Math.max(...v) : Math.min(...v)); };
const srTipDist = (i: SrPI, ang: number) => { const s = srPostState(i.v, ang), h: V2 = i.v === 'swing' ? [-SR.hx, 0] : [SR.hx, 0]; return lenP(addP(h, mulP(ur(i.v === 'swing' ? s[3] : s[4]), SR.La))); };
const SR_POST: Record<SrPv, number[]> = { swing: [180, 135, 45, 0], idle: [0, 90, 135, 180] };
P.push(defineProbe<SrPI, number>({
  id: 'nonholonomic.space-robot-model/posture-matters', concept: 'nonholonomic.space-robot-model', pattern: 'pick-picture',
  prompt: 'Which posture turns the body most?', difficulty: 3,
  promptFor: ({ most }) => `Which posture turns the body ${most ? 'most' : 'least'}?`,
  generate: (r) => {
    const v = r.pick(['swing', 'idle'] as SrPv[]), a = r.pick([60, -60]), most = r() < 0.5;
    for (let t = 0; t < 40; t++) {
      const post = r.shuffle([...SR_POST[v]]).slice(0, 3), i: SrPI = { v, post, a, most };
      const turns = post.map((g) => Math.abs(srPostTurn(i, g))).sort((x, y) => x - y);
      if (turns[1]! - turns[0]! >= 3 && turns[2]! - turns[1]! >= 3) return i;
    }
    return { v, post: v === 'swing' ? [180, 45, 0] : [0, 90, 180], a, most };
  },
  scene: (i) => scene2([-4.5, -3, 4.5, 3],
    ...srDraw([0, 0, 0, PI, 0], 'given'), ...curl([-SR.hx, 0], SR.La + 0.35, PI, PI + i.a * D, 'accent', `${degS(i.a)}`),
    txt([0, 2.6], `left arm swings ${degS(i.a)}`, 'given', 17),
    txt([0, -2.1], i.v === 'swing' ? 'its start varies' : 'right arm varies', 'accent', 15), txt([0, -2.65], 'floating, L = 0', 'fixed', 15)),
  widget: (i) => ({ k: 'choice', options: i.post.map((g, j) => {
    const st = srPostState(i.v, g), sw = st[3];
    return scene2([-2.4, -1.7, 2.4, 1.7], ...srDraw(st, 'given'), ...curl([-SR.hx, 0], SR.La + 0.3, sw, sw + i.a * D, 'accent'), txt([2.0, -1.45], 'ABC'[j]!, 'fixed', 15));
  }) }),
  truth: srPostBest,
  reveal: (i) => [truthText([0, 1.9], i.post.map((g, j) => `${'ABC'[j]} ${degS(srPostTurn(i, g))}`).join(', '), 16)],
  hints: (i) => [
    [ring([-SR.hx - 0.9, 0], 0.7), ring([SR.hx + 0.9, 0], 0.7)],
    [note([-2.9, 1.3], i.v === 'swing' ? 'far tip: more L' : 'far mass: inertia', 14)],
    [note([2.9, 1.3], 'body turn = −L/inertia', 14)],
    [note([0, -1.5], `${i.v === 'swing' ? 'swing' : 'idle'} tip: ${i.post.map((g, j) => `${'ABC'[j]} ${n(srTipDist(i, g), 1)}`).join(', ')}`, 13)],
  ],
  misconceptions: [
    { test: (p, i) => { const v = i.post.map((g) => Math.abs(srPostTurn(i, g))); return v[p] === (i.most ? Math.min(...v) : Math.max(...v)); },
      hint: (i) => [note([0, 1.4], i.v === 'swing' ? 'far tip carries more L' : 'spread arm adds inertia', 15)] },
  ],
}));

// ═════════════ 14. rolling disk as a control system ═════════════
const DISK_V = [-5.5, -4, 5.5, 4] as const;
interface RollI { p0: V2; th: number; rho: number; dphi: number }
const rollEnd = (i: RollI): V2 => clP(addP(i.p0, mulP(u2(i.th), i.rho * i.dphi)));
P.push(defineProbe<RollI, V2>({
  id: 'nonholonomic.rolling-disk-system/roll-at-heading', concept: 'nonholonomic.rolling-disk-system', pattern: 'place-point',
  prompt: 'Where is the contact point after rolling?', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const i: RollI = { p0: [r.int(-3, 3), r.int(-2, 2)], th: r.pick([0, 30, 60, 90, 120, 150, 180, -30, -60, -90, -120, -150]), rho: r.pick([0.5, 1, 1.5]), dphi: r.pick([1, 2, 3, -1, -2]) };
      if (Math.abs(i.rho * i.dphi) >= 1 && Math.abs(i.rho * i.dphi) <= 4.5 && inView(rollEnd(i), DISK_V, 0.6) && i.p0[1] < 2.2) return i;
    }
    return { p0: [-2, 0], th: 30, rho: 1, dphi: 2 };
  },
  scene: (i) => scene2(DISK_V, { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    ...diskTop(i.p0, i.th * D, 0.6, 'given'), txt(addP(i.p0, [0, -0.6]), 'contact', 'given', 13),
    rect(-5.4, 2.9, 5.4, 3.9, 'fixed', true),
    txt([-3.2, 3.4], `heading ${i.th}°`, 'given', 16), txt([0, 3.4], `ρ = ${n(i.rho)}`, 'given', 17), txt([3.2, 3.4], `roll Δφ = ${n(i.dphi)} rad`, 'accent', 16)),
  widget: () => ({ k: 'point', start: [4.8, -3.4], snap: 0.1 }),
  truth: rollEnd,
  tolerance: 0.25,
  live: (i, p) => diskTop(p, i.th * D, 0.6, 'pred', false),
  reveal: (i) => [arr(i.p0, rollEnd(i), 'truth', undefined, 2.5), truthPoint(rollEnd(i), `${n(Math.abs(i.rho * i.dphi))} m`)],
  hints: (i) => {
    const h = mulP(u2(i.th), Math.sign(i.dphi));
    return [
      [ring(i.p0, 0.8)],
      [nudge(addP(i.p0, mulP(h, 0.8)), addP(i.p0, mulP(h, 2)), i.dphi > 0 ? 'rolls forward' : 'rolls backward')],
      [seg(addP(i.p0, mulP(u2(i.th), -5)), addP(i.p0, mulP(u2(i.th), 5)), 'hint', 1.5, true), note([0, -3.6], 'on this line', 14)],
      [nudge(addP(i.p0, mulP(perpP(h), 0.5)), addP(addP(i.p0, mulP(perpP(h), 0.5)), mulP(h, i.rho)), '1 rad = ρ')],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.rho !== 1 && lenP(subP(p, clP(addP(i.p0, mulP(u2(i.th), i.dphi))))) < 0.3, hint: () => [note([0, -3.6], 'distance is ρ·Δφ', 15)] },
    { test: (p, i) => lenP(subP(p, clP(addP(i.p0, mulP(u2(i.th), -i.rho * i.dphi))))) < 0.3, hint: () => [note([0, -3.6], 'check the sign of Δφ', 15)] },
  ],
}));

interface TrI { p0: V2; th0: number; dth: number; d: number }
const trA = (i: TrI): Pose2 => { const q = addP(i.p0, mulP(u2(i.th0), i.d)); return { t: wrap((i.th0 + i.dth) * D), x: cl(q[0]), y: cl(q[1]) }; };
const trB = (i: TrI): Pose2 => { const q = addP(i.p0, mulP(u2(i.th0 + i.dth), i.d)); return { t: wrap((i.th0 + i.dth) * D), x: cl(q[0]), y: cl(q[1]) }; };
P.push(defineProbe<TrI, Pose2>({
  id: 'nonholonomic.rolling-disk-system/turn-then-roll', concept: 'nonholonomic.rolling-disk-system', pattern: 'place-frame',
  prompt: 'Where does turn-then-roll leave the disk?', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const i: TrI = { p0: [r.int(-2, 2), r.int(-2, 1)], th0: r.pick([0, 90, 180, -90]), dth: r.pick([45, 90, 135, -45, -90, -135]), d: r.pick([2, 3]) };
      const a = trA(i), b = trB(i);
      if (inView([a.x, a.y], DISK_V, 0.8) && inView([b.x, b.y], DISK_V, 0.8) && a.y < 2.2 && b.y < 2.2) return i;
    }
    return { p0: [0, -1], th0: 0, dth: 90, d: 2 };
  },
  scene: (i) => {
    const a = trA(i);
    return scene2(DISK_V, { k: 'grid', step: 1, role: 'fixed', labels: 2 },
      ...diskTop(i.p0, i.th0 * D, 0.5, 'fixed'), arr(i.p0, [a.x, a.y], 'given', undefined, 2.5), ...diskTop([a.x, a.y], a.t, 0.5, 'given'),
      txt(addP([a.x, a.y], [0, -0.75]), 'roll, then turn', 'given', 13), txt(addP(i.p0, [0, -0.75]), 'start', 'fixed', 13),
      rect(-5.4, 2.9, 5.4, 3.9, 'fixed', true),
      txt([-3, 3.4], `roll ${i.d} m`, 'given', 16), txt([0, 3.4], `turn ${degS(i.dth)}`, 'given', 16), txt([3, 3.4], 'swap the order', 'accent', 16));
  },
  widget: (i) => ({ k: 'frame', start: trA(i), snap: { pos: 0.1, ang: 15 * D } }),
  truth: trB,
  reveal: (i) => { const b = trB(i); return [...diskTop(i.p0, (i.th0 + i.dth) * D, 0.5, 'truth', false), ...curl(i.p0, 0.85, i.th0 * D, (i.th0 + i.dth) * D, 'truth', 'turn first'), arr(i.p0, [b.x, b.y], 'truth', undefined, 2.5), truthFrame(b, 'then roll')]; },
  hints: (i) => {
    const h = u2(i.th0 + i.dth);
    return [
      [ring(i.p0, 0.7)],
      [nudge(i.p0, addP(i.p0, mulP(h, 1.4)), 'turn first')],
      [circ(i.p0, i.d, 'hint', false, true), note(addP(i.p0, [0, i.d + 0.3]), 'same distance', 13)],
      [seg(i.p0, addP(i.p0, mulP(h, i.d + 1)), 'hint', 2, true)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const a = trA(i); return Math.hypot(p.x - a.x, p.y - a.y) < 0.3; }, hint: () => [note([0, -3.6], 'it rolls the new way', 15)] },
    { test: (p, i) => Math.hypot(p.x - i.p0[0], p.y - i.p0[1]) < 0.3, hint: () => [note([0, -3.6], 'it still rolls after turning', 15)] },
  ],
}));

// ═════════════ 15. no sideways slip at either axle ═════════════
const CAR_L = 1.6;
type Mot = 'straight0' | 'straight30' | 'arcok' | 'spin' | 'side' | 'arcwide' | 'crab';
const MOT: Record<Mot, { phi: number; V: V2; w: number }> = {
  straight0: { phi: 0, V: [1, 0], w: 0 }, straight30: { phi: 30, V: [1, 0], w: 0 },
  arcok: { phi: 30, V: [1, 0], w: Math.tan(30 * D) / CAR_L }, spin: { phi: 30, V: [0, 0], w: 0.7 },
  side: { phi: 0, V: [0, 1], w: 0 }, arcwide: { phi: 30, V: [1, 0], w: Math.tan(30 * D) / (2.5 * CAR_L) }, crab: { phi: 30, V: [Math.cos(30 * D), Math.sin(30 * D)], w: 0 },
};
/** Car-frame velocities at the rear and front axle centres, and the sideways (slip) parts. */
const motV = (m: Mot) => { const { phi, V, w } = MOT[m], vf = addP(V, [0, w * CAR_L]); return { vr: V, vf, slipR: Math.abs(V[1]), slipF: Math.abs(dotP(vf, perpP(u2(phi)))) }; };
const slips = (m: Mot, front: boolean) => (front ? motV(m).slipF : motV(m).slipR) > 1e-6;
P.push(defineProbe<{ mots: Mot[]; front: boolean; th: number }, number[]>({
  id: 'nonholonomic.car-wheel-constraints/which-slip', concept: 'nonholonomic.car-wheel-constraints', pattern: 'pick-picture',
  prompt: 'Pick every car whose wheel slides sideways.', difficulty: 3,
  promptFor: ({ front }) => `Pick every car whose ${front ? 'front' : 'rear'} wheel slides.`,
  generate: (r) => {
    const front = r() < 0.6;
    for (let t = 0; t < 60; t++) {
      const mots = r.shuffle(Object.keys(MOT) as Mot[]).slice(0, 4), k = mots.filter((m) => slips(m, front)).length;
      if (k >= 1 && k <= 3) return { mots, front, th: r.pick([0, 30, 90, -30]) };
    }
    return { mots: ['straight0', 'straight30', 'arcok', 'side'], front, th: 0 };
  },
  scene: ({ front }) => scene2([-6, -3, 6, 3],
    ...carTop(-4.2, -0.4, 0, 30 * D, 2.6, 'given', 0.7, false),
    seg([front ? -1.6 : -4.2, -0.4], addP([front ? -1.6 : -4.2, -0.4], mulP(front ? u2(30) : [1, 0], 1.4)), 'accent', 2, true),
    txt([front ? -1.0 : -3.6, 2.1], front ? 'front wheel' : 'rear wheel', 'accent', 16),
    txt([3.0, 1.5], 'violet: axle velocities', 'given', 15), txt([3.0, 0.6], 'rule: velocity ∥ wheel', 'given', 17), txt([3.0, -0.3], 'else it slides', 'given', 15)),
  widget: ({ mots, th, front }) => ({ k: 'pick', tall: true, options: mots.map((m) => {
    const { phi } = MOT[m], { vr, vf } = motV(m), t = th * D, o: V2 = rotP([-CAR_L / 2, 0], t), f = addP(o, rotP([CAR_L, 0], t));
    const ax = front ? f : o, wd = u2(front ? th + phi : th);
    return scene2([-2.5, -2.1, 2.5, 2.1], ...carTop(o[0], o[1], t, phi * D, CAR_L, 'given', 0.42, false),
      seg(addP(ax, mulP(wd, -1.1)), addP(ax, mulP(wd, 1.1)), 'fixed', 1.5, true),
      lenP(vr) > 1e-6 ? arr(o, addP(o, mulP(rotP(vr, t), 0.8)), 'accent', undefined, 2.5) : circ(o, 0.12, 'accent', false),
      arr(f, addP(f, mulP(rotP(vf, t), 0.8)), 'accent', undefined, 2.5));
  }) }),
  truth: ({ mots, front }) => mots.map((m, j) => (slips(m, front) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ mots, front }) => {
    // On the big car (heading 0, steer 30°, axle centres at x = −4.2 and −1.6) split one slipping card's velocity.
    const m = mots.find((k) => slips(k, front) && (!front || MOT[k].phi === 30));
    const split: El2[] = [];
    if (m) {
      const c: V2 = front ? [-1.6, -0.4] : [-4.2, -0.4], d = front ? u2(30) : [1, 0] as V2, v = mulP(front ? motV(m).vf : motV(m).vr, 1.4);
      const along = mulP(d, dotP(v, d)), side = mulP(perpP(d), dotP(v, perpP(d)));
      split.push(arr(c, addP(c, v), 'accent', undefined, 2.5), ...(lenP(along) > 0.05 ? [arr(c, addP(c, along), 'truth', undefined, 2.5)] : []), truthArrow(addP(c, along), addP(addP(c, along), side), 'slip'));
    }
    return [...split, truthText([3.0, -1.6], mots.map((k) => (slips(k, front) ? '✗' : '✓')).join('  '), 22), truthText([3.0, -2.4], '✗ = slides', 15)];
  },
  hints: ({ front }) => {
    const c: V2 = front ? [-1.6, -0.4] : [-4.2, -0.4], d = front ? u2(30) : [1, 0] as V2;
    return [
      [ring(c, 0.7)],
      [note([3.0, -1.2], 'split each arrow', 15)],
      [note([3.0, -1.8], 'sideways part = slip', 15)],
      [seg(addP(c, mulP(perpP(d), -1.3)), addP(c, mulP(perpP(d), 1.3)), 'hint', 2, true), note(addP(c, mulP(perpP(d), 1.6)), 'forbidden', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { mots, front }) => p.some((j) => !slips(mots[j]!, front)), hint: () => [note([0, -2.6], 'that arrow follows the wheel', 15)] },
    { test: (p, { mots, front }) => mots.some((m, j) => slips(m, front) && !p.includes(j)), hint: () => [note([0, -2.6], 'look for a sideways part', 15)] },
  ],
}));

interface AimI { th: number; phi: number; front: boolean }
const aimGeo = (i: AimI) => { const h = u2(i.th), o = mulP(h, -0.9), f = addP(o, mulP(h, 1.8)); return { o, f, anchor: i.front ? f : o, dir: u2(i.front ? i.th + i.phi : i.th) }; };
P.push(defineProbe<AimI, V2>({
  id: 'nonholonomic.car-wheel-constraints/aim-allowed-velocity', concept: 'nonholonomic.car-wheel-constraints', pattern: 'place-point',
  prompt: 'Aim the allowed velocity line of the wheel.', difficulty: 2,
  promptFor: ({ front }) => `Aim the ${front ? 'front' : 'rear'} wheel's allowed velocity line.`,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const i: AimI = { th: r.int(0, 23) * 15, phi: r.pick([20, 30, 40, -20, -30, -40]), front: r() < 0.6 };
      const a = (i.front ? i.th + i.phi : i.th) * D, e = Math.min(angleDiff(a, -PI / 4), angleDiff(a, 3 * PI / 4));
      if (e > 15 * D) return i;
    }
    return { th: 30, phi: 30, front: true };
  },
  scene: (i) => { const { o } = aimGeo(i); return scene2([-5, -3.5, 5, 3.5], { k: 'grid', step: 1, role: 'fixed' },
    ...carTop(o[0], o[1], i.th * D, i.phi * D, 1.8, 'given', 0.55),
    rect(-4.9, 2.6, 4.9, 3.45, 'fixed', true),
    txt([-2.6, 3.02], `heading θ = ${i.th}°`, 'given', 16), txt([0.6, 3.02], `steer φ = ${degS(i.phi)}`, 'given', 16), txt([3.6, 3.02], 'no sideways slip', 'accent', 15)); },
  widget: (i) => { const { anchor, dir } = aimGeo(i); return { k: 'point', start: addP(anchor, mulP(rotP(dir, 1.25), 2)), snap: 0.1, through: anchor }; },
  truth: (i) => { const { anchor, dir } = aimGeo(i); return clP(addP(anchor, mulP(dir, 2))); },
  judge: (p, i) => { const { anchor, dir } = aimGeo(i), e = aimErr(anchor, dir, p); return { ok: e <= 8 * D, err: e }; },
  reveal: (i) => { const { anchor, dir } = aimGeo(i); return [seg(addP(anchor, mulP(dir, -3)), addP(anchor, mulP(dir, 3)), 'truth', 3), truthArrow(anchor, addP(anchor, mulP(dir, 1.6)), 'allowed')]; },
  hints: (i) => {
    const { anchor, dir } = aimGeo(i), a = Math.atan2(dir[1], dir[0]), h = u2(i.th);
    return [
      [ring(anchor, 0.55)],
      [note([0, -3.1], 'rolls, never slides', 15)],
      lineWedges(anchor, a, 0.28, 2.2),
      i.front ? [seg(anchor, addP(anchor, mulP(h, 2.4)), 'hint', 1.5, true), arcR(anchor, 1.4, Math.min(i.th, i.th + i.phi) * D, Math.max(i.th, i.th + i.phi) * D, 'hint', false, 'φ')]
        : [seg(addP(anchor, mulP(perpP(h), -2)), addP(anchor, mulP(perpP(h), 2)), 'hint', 1.5, true), note(addP(anchor, mulP(perpP(h), 2.3)), 'forbidden', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.front && aimErr(aimGeo(i).anchor, u2(i.th), p) <= 8 * D, hint: () => [note([0, -3.1], 'the front wheel is steered', 15)] },
    { test: (p, i) => { const { anchor, dir } = aimGeo(i); return aimErr(anchor, perpP(dir), p) <= 10 * D; }, hint: () => [note([0, -3.1], 'that is sideways slip', 15)] },
  ],
}));

// The front axle moves with the rear axle's velocity plus l·θ̇ sideways (the body turns about the rear axle).
interface FaI { th: number; v: number; w: number }
const FA_L = 2;
const faGeo = (i: FaI) => { const h = u2(i.th), f = mulP(h, -0.6), o = addP(f, mulP(h, -FA_L)); return { h, o, f, s: perpP(h), tip: addP(f, addP(mulP(h, i.v), mulP(perpP(h), FA_L * i.w))) }; };
P.push(defineProbe<FaI, V2>({
  id: 'nonholonomic.car-wheel-constraints/front-axle-velocity', concept: 'nonholonomic.car-wheel-constraints', pattern: 'place-vector',
  prompt: 'Drag the velocity of the front axle.', difficulty: 3,
  generate: (r) => ({ th: r.pick([0, 20, 30, 150, 160, 180, -20, -30, -150, -160]), v: r.pick([1, 1.5, 2]), w: r.pick([0.25, 0.5, 0.75, -0.25, -0.5, -0.75]) }),
  scene: (i) => {
    const { h, o, f } = faGeo(i);
    return scene2([-4, -3.2, 4, 3.2], { k: 'grid', step: 1, role: 'fixed' },
      ...carTop(o[0], o[1], i.th * D, 0, FA_L, 'given', 0.5, false, false),
      circ(f, 0.3, 'fixed', false, true), pt(f, 'given', undefined, 5),
      arr(o, addP(o, mulP(h, i.v)), 'accent', 'v', 3),
      ...curl(addP(o, mulP(h, FA_L / 2)), 1.2, i.th * D - PI / 2 - Math.sign(i.w) * 0.5, i.th * D - PI / 2 + Math.sign(i.w) * 0.5, 'accent', `θ̇ = ${n(i.w)}`),
      rect(-3.95, 2.5, 3.95, 3.15, 'fixed', true),
      txt([-2.2, 2.83], `l = ${FA_L}, v = ${n(i.v)}`, 'given', 16), txt([0.5, 2.83], `θ̇ = ${n(i.w)}`, 'accent', 16), txt([2.7, 2.83], 'front wheel?', 'fixed', 15));
  },
  widget: (i) => { const { f, h } = faGeo(i); return { k: 'vector', from: f, start: addP(f, mulP(rotP(h, 2.4), 1.0)), snap: 0.1 }; },
  truth: (i) => clP(faGeo(i).tip),
  tolerance: 0.25,
  reveal: (i) => {
    const { h, f, s, tip } = faGeo(i), mid = addP(f, mulP(h, i.v)), d = unitP(subP(tip, f));
    return [arr(f, mid, 'fixed', undefined, 2), arr(mid, tip, 'truth', 'l·θ̇', 2.5), truthArrow(f, tip, 'front velocity'),
      seg(addP(f, mulP(d, -0.35)), addP(f, mulP(d, 0.35)), 'truth', 6), seg(addP(f, mulP(s, -0.5)), addP(f, mulP(s, 0.5)), 'truth', 2)];
  },
  hints: (i) => {
    const { h, o, f, s } = faGeo(i), mid = addP(f, mulP(h, i.v));
    return [
      [ring(f, 0.5), ring(o, 0.5)],
      [arr(f, mid, 'hint', 'same push', 2.5)],
      [nudge(mid, addP(mid, mulP(s, 0.7 * Math.sign(i.w))), 'turning adds')],
      [note(addP(mid, mulP(s, -0.6 * Math.sign(i.w))), `l·θ̇ = ${FA_L}·${i.w < 0 ? `(${n(i.w)})` : n(i.w)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => lenP(subP(p, addP(faGeo(i).f, mulP(faGeo(i).h, i.v)))) < 0.3, hint: (i) => [note([Math.cos(i.th * D) > 0 ? -2.3 : 2.3, -2.9], 'the body is turning too', 15)] },
    { test: (p, i) => { const { f, h, s } = faGeo(i); return lenP(subP(p, addP(f, addP(mulP(h, i.v), mulP(s, -FA_L * i.w))))) < 0.3; }, hint: (i) => [note([Math.cos(i.th * D) > 0 ? -2.3 : 2.3, -2.9], i.w > 0 ? 'left turn: front swings left' : 'right turn: front swings right', 15)] },
    { test: (p, i) => { const { f, h, s } = faGeo(i); return lenP(subP(p, addP(f, addP(mulP(h, i.v), mulP(s, i.w))))) < 0.2; }, hint: (i) => [note([Math.cos(i.th * D) > 0 ? -2.3 : 2.3, -2.9], 'times the wheelbase l', 15)] },
  ],
}));

// The front no-slip rule fixes the turning rate: the sideways part l·θ̇ must match v·tan φ.
interface NsI { th: number; v: number; l: number; phi: number }
const nsGeo = (i: NsI) => { const h = u2(i.th), f = mulP(h, -0.5), o = addP(f, mulP(h, -i.l)); return { h, o, f, s: perpP(h), wd: u2(i.th + i.phi) }; };
const nsTruth = (i: NsI) => (i.v * Math.tan(i.phi * D)) / i.l;
P.push(defineProbe<NsI, number>({
  id: 'nonholonomic.car-wheel-constraints/no-slip-turn-rate', concept: 'nonholonomic.car-wheel-constraints', pattern: 'set-value',
  prompt: 'What turning rate keeps the front wheel rolling?', difficulty: 3,
  generate: (r) => ({ th: r.pick([0, 20, 160, 180, -20, -160]), v: r.pick([1.5, 2]), l: r.pick([1.5, 2]), phi: r.pick([30, 40, 45, -30, -40, -45]) }),
  scene: (i) => {
    const { h, o, f, wd } = nsGeo(i);
    return scene2([-4, -3.2, 4, 3.2], { k: 'grid', step: 1, role: 'fixed' },
      ...carTop(o[0], o[1], i.th * D, i.phi * D, i.l, 'given', 0.5, false),
      seg(addP(f, mulP(wd, -2.2)), addP(f, mulP(wd, 2.2)), 'fixed', 1.5, true),
      arr(o, addP(o, mulP(h, i.v)), 'accent', 'v', 3),
      rect(-3.95, 2.5, 3.95, 3.15, 'fixed', true),
      txt([-2.2, 2.83], `v = ${n(i.v)}, l = ${n(i.l)}`, 'given', 16), txt([0.5, 2.83], `φ = ${degS(i.phi)}`, 'given', 16), txt([2.6, 2.83], 'no sideways slip', 'accent', 15));
  },
  widget: () => ({ k: 'value', min: -1.5, max: 1.5, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => nsTruth(i),
  tolerance: 0.03,
  live: (i, p) => { const { h, f, s } = nsGeo(i); return [arr(f, addP(f, addP(mulP(h, i.v), mulP(s, i.l * p))), 'pred', undefined, 2.5)]; },
  reveal: (i) => {
    const { h, f, s } = nsGeo(i), w = nsTruth(i), mid = addP(f, mulP(h, i.v));
    return [arr(f, mid, 'fixed', undefined, 2), arr(mid, addP(mid, mulP(s, i.l * w)), 'truth', 'l·θ̇', 2.5), truthArrow(f, addP(mid, mulP(s, i.l * w))),
      truthText([Math.cos(i.th * D) > 0 ? -1.6 : 1.6, -2.9], `θ̇ = ${n(i.v)}·tan ${Math.abs(i.phi)}° / ${n(i.l)} = ${n(w)}`.replace('tan', i.phi < 0 ? '−tan' : 'tan'), 17)];
  },
  hints: (i) => {
    const { h, f, s } = nsGeo(i), mid = addP(f, mulP(h, i.v));
    return [
      [ring(f, 0.55)],
      [arr(f, mid, 'hint', 'same push', 2.5), note([Math.cos(i.th * D) > 0 ? -2.3 : 2.3, -2.3], 'sideways = l·θ̇', 15)],
      [nudge(mid, addP(mid, mulP(s, 0.8 * Math.sign(i.phi))), 'meet wheel line')],
      [note([Math.cos(i.th * D) > 0 ? -2.3 : 2.3, -2.9], `l·θ̇ = ${n(i.v)}·tan φ`, 15)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.abs(p) < 0.03, hint: (i) => [note([Math.cos(i.th * D) > 0 ? -2.3 : 2.3, -2.9], 'then the front wheel slides', 15)] },
    { test: (p, i) => Math.abs(p + nsTruth(i)) < 0.05, hint: (i) => [note([Math.cos(i.th * D) > 0 ? -2.3 : 2.3, -2.9], i.phi > 0 ? 'steer left: turn left' : 'steer right: turn right', 15)] },
    { test: (p, i) => Math.abs(p - (i.v * Math.sin(i.phi * D)) / i.l) < 0.03, hint: (i) => [note([Math.cos(i.th * D) > 0 ? -2.3 : 2.3, -2.9], 'side over forward: tan', 15)] },
  ],
}));

// ═════════════ 16. kinematic car ═════════════
interface RadI { l: number; phi: number }
P.push(defineProbe<RadI, number>({
  id: 'nonholonomic.kinematic-car/turn-radius', concept: 'nonholonomic.kinematic-car', pattern: 'set-value',
  prompt: 'What radius does the rear axle trace?', difficulty: 2,
  generate: (r) => ({ l: r.pick([1, 1.5, 2]), phi: r.pick([20, 30, 45, 60, -20, -30, -45, -60]) }),
  scene: (i) => scene2([-7.5, -3.5, 7.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    ...carTop(0, 0, PI / 2, i.phi * D, i.l, 'given', 0.45),
    txt([i.phi > 0 ? 4 : -4, 3.6], `l = ${n(i.l)}, φ = ${degS(i.phi)}`, 'given', 18), txt([i.phi > 0 ? 4 : -4, 2.9], 'steering held', 'fixed', 15),
    txt([i.phi > 0 ? 4 : -4, 2.2], 'θ̇ = (tan φ / l) u₁', 'accent', 17)),
  widget: () => ({ k: 'value', min: 0, max: 7, step: 0.1, start: 0, display: 'slider' }),
  truth: (i) => cl(Math.round((i.l / Math.tan(Math.abs(i.phi) * D)) * 10) / 10),
  tolerance: 0.15,
  live: (i, p) => (p > 0.05 ? [circ([-Math.sign(i.phi) * p, 0], p, 'pred', false, true), pt([-Math.sign(i.phi) * p, 0], 'pred', undefined, 5)] : []),
  reveal: (i) => {
    const R = i.l / Math.tan(Math.abs(i.phi) * D), c: V2 = [-Math.sign(i.phi) * R, 0], f: V2 = [0, i.l];
    // the centre is where the rear-axle line (y = 0) meets the normal to the front wheel through (0, l)
    return [seg([0, 0], c, 'truth', 1.5, true), seg(f, c, 'truth', 1.5, true), circ(c, R, 'truth'), truthPoint(c, `R = ${n(R, 2)}`)];
  },
  hints: (i) => {
    const s = -Math.sign(i.phi), R = i.l / Math.tan(Math.abs(i.phi) * D), fd = u2(90 + i.phi), fn = perpP(fd), f: V2 = [0, i.l];
    return [
      [ring([0, 0], 0.6), ring(f, 0.6)],
      [seg([-7.5, 0], [7.5, 0], 'hint', 1.5, true), note([s * 5.5, -0.5], 'centre lies here', 13)],
      [note([i.phi > 0 ? 4 : -4, 1.4], `between ${Math.floor(R)} and ${Math.floor(R) + 1}`, 15)],
      [seg(addP(f, mulP(fn, -8)), addP(f, mulP(fn, 8)), 'hint', 1.5, true), note(addP(f, mulP(fn, 1.2 * s)), '⊥ front wheel', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.l * Math.tan(Math.abs(i.phi) * D)) < 0.15, hint: () => [note([0, -3.0], 'R = l / tan φ', 15)] },
    { test: (p, i) => Math.abs(p - i.l / Math.sin(Math.abs(i.phi) * D)) < 0.15, hint: () => [note([0, -3.0], 'rear axle radius, not front', 15)] },
  ],
}));

interface HdI { th0: number; s: number; l: number; phi: number }
const hdDelta = (i: HdI) => (i.s * Math.tan(i.phi * D)) / i.l;
const CMP: V2 = [3.6, 0];
const HD0: V2 = [-3.8, -2];
/** Rear-axle path of the car for a heading change dth over length s (from its pose at HD0). */
const hdPath = (i: HdI, dth: number) => (u: number): V2 => {
  const k = dth / i.s, t0 = i.th0 * D, x = u * i.s;
  return Math.abs(k) < 1e-6 ? [HD0[0] + x * Math.cos(t0), HD0[1] + x * Math.sin(t0)] : [HD0[0] + (Math.sin(t0 + k * x) - Math.sin(t0)) / k, HD0[1] - (Math.cos(t0 + k * x) - Math.cos(t0)) / k];
};
P.push(defineProbe<HdI, number>({
  id: 'nonholonomic.kinematic-car/heading-after-drive', concept: 'nonholonomic.kinematic-car', pattern: 'set-angle',
  prompt: 'Which way does the car head afterwards?', difficulty: 3,
  generate: (r) => {
    for (let t = 0; t < 40; t++) {
      const i: HdI = { th0: r.pick([0, 30, 60, 90]), s: r.pick([1, 2]), l: r.pick([1, 2]), phi: r.pick([30, 45, -30, -45]) };
      if (Math.abs(hdDelta(i)) <= 2.1 && Math.abs(hdDelta(i)) >= 0.25) return i;
    }
    return { th0: 30, s: 1, l: 1, phi: 45 };
  },
  scene: (i) => scene2([-5.5, -3.6, 6, 3.6],
    ...carTop(HD0[0], HD0[1], i.th0 * D, i.phi * D, i.l, 'given', 0.35),
    circ(CMP, 1.9, 'fixed', false), arr(CMP, addP(CMP, mulP(u2(i.th0), 1.9)), 'given', 'now', 2.5),
    txt([-2.2, 3.0], 'θ̇ = (tan φ / l) u₁', 'accent', 20), txt([-2.2, 2.2], `l = ${i.l}, φ = ${degS(i.phi)}`, 'given', 17),
    txt([-2.2, 1.5], `drive ${i.s} m forward`, 'given', 16), txt([CMP[0], -2.4], 'heading dial', 'fixed', 14)),
  widget: (i) => ({ k: 'angle', center: CMP, start: i.th0 * D + PI, radius: 1.45 }),
  truth: (i) => wrap(i.th0 * D + hdDelta(i)),
  live: (i, p) => { const d = wrap(p - i.th0 * D); return Math.abs(d) < 1e-3 ? [] : [{ k: 'param', f: hdPath(i, d), from: 0, to: 1, role: 'pred', width: 2.5 }]; },
  reveal: (i) => {
    const d = hdDelta(i), e = hdPath(i, d)(1), a0 = i.th0 * D;
    return [...carTop(e[0], e[1], a0 + d, i.phi * D, i.l, 'truth', 0.35, false), { k: 'param', f: hdPath(i, d), from: 0, to: 1, role: 'truth', width: 3 },
      arcR(CMP, 1.1, Math.min(a0, a0 + d), Math.max(a0, a0 + d), 'truth'), truthArrow(CMP, addP(CMP, mulP(ur(a0 + d), 1.9)), 'after'),
      truthText([CMP[0], 2.3], `Δθ = ${degS(d / D)}`, 18)];
  },
  hints: (i) => {
    const sgn = Math.sign(i.phi), a0 = i.th0 * D, d = hdDelta(i);
    return [
      [box([-2.2, 3.0], 4.8, 0.8)],
      [...curl(CMP, 1.2, a0, a0 + sgn * 0.6, 'hint', sgn > 0 ? 'turns left' : 'turns right')],
      [arcR(CMP, 1.6, Math.min(a0 + d * 0.6, a0 + d * 1.35), Math.max(a0 + d * 0.6, a0 + d * 1.35), 'hint', true)],
      [note([-2.2, 0.8], `tan ${Math.abs(i.phi)}° = ${n(Math.tan(Math.abs(i.phi) * D), 2)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, (i.th0 + i.phi) * D) < 6 * D && Math.abs(hdDelta(i) - i.phi * D) > 10 * D, hint: () => [note([-2.2, -3.0], 'rate × distance, not φ', 15)] },
    { test: (p, i) => angleDiff(p, i.th0 * D - hdDelta(i)) < 8 * D, hint: () => [note([-2.2, -3.0], 'steer left: heading grows', 15)] },
  ],
}));

// ═════════════ 17. fingertip rolling as constraints ═════════════
/** A curved arrow on an ellipse (radii rx, ry, turned by rot) about c, from a0 to a1 (radians). */
const ellCurl = (c: V2, rx: number, ry: number, rot: number, a0: number, a1: number, role: Role, label?: string): El2[] => {
  const at = (a: number): V2 => addP(c, rotP([rx * Math.cos(a), ry * Math.sin(a)], rot));
  const pts = Array.from({ length: 21 }, (_, j) => at(a0 + ((a1 - a0) * j) / 20));
  return [poly(pts.slice(0, 19), role, false, 2.5), { k: 'arrow', from: pts[18]!, to: pts[20]!, role, width: 2.5, ...(label ? { label } : {}) }];
};
// The five relative motions at the contact, drawn on a small oblique axis cross: v_x, v_y slides, ω_z spin, ω_x, ω_y rolls.
const CI_C: V2 = [2.3, -0.9], CI_X: V2 = [1, 0], CI_Y: V2 = [0.6, 0.45], CI_Z: V2 = [0, 1];
const CI_MOT: { lab: string; at: V2; draw: (role: Role) => El2[] }[] = [
  { lab: 'slide v_x', at: addP(CI_C, [1.25, 0]), draw: (role) => [arr(addP(CI_C, mulP(CI_X, 0.3)), addP(CI_C, mulP(CI_X, 1.8)), role, undefined, 3), txt(addP(CI_C, [1.25, -0.35]), 'slide v_x', role, 14)] },
  { lab: 'slide v_y', at: addP(CI_C, mulP(CI_Y, 1.3)), draw: (role) => [arr(addP(CI_C, mulP(CI_Y, 0.4)), addP(CI_C, mulP(CI_Y, 2.2)), role, undefined, 3), txt(addP(CI_C, [2.0, 1.2]), 'slide v_y', role, 14)] },
  { lab: 'spin ω_z', at: addP(CI_C, [0, 1.45]), draw: (role) => [...ellCurl(addP(CI_C, [0, 1.45]), 0.55, 0.18, 0, -2.6, 2.2, role), txt(addP(CI_C, [-1.05, 1.75]), 'spin ω_z', role, 14)] },
  { lab: 'roll ω_x', at: addP(CI_C, [-1.4, 0]), draw: (role) => [...ellCurl(addP(CI_C, [-1.4, 0]), 0.2, 0.5, 0, -2.4, 2.4, role), txt(addP(CI_C, [-2.05, 0.75]), 'roll ω_x', role, 14)] },
  { lab: 'roll ω_y', at: addP(CI_C, mulP(CI_Y, -1.6)), draw: (role) => [...ellCurl(addP(CI_C, mulP(CI_Y, -1.6)), 0.42, 0.25, 0.65, -2.4, 2.4, role), txt(addP(CI_C, [-0.1, -1.35]), 'roll ω_y', role, 14)] },
];
const xMark = (c: V2, r = 0.3): El2[] => [seg(addP(c, [-r, -r]), addP(c, [r, r]), 'accent', 3.5), seg(addP(c, [-r, r]), addP(c, [r, -r]), 'accent', 3.5)];
P.push(defineProbe<{ banned: boolean[] }, number>({
  id: 'nonholonomic.fingertip-rolling-constraints/count-inputs', concept: 'nonholonomic.fingertip-rolling-constraints', pattern: 'count',
  prompt: 'How many inputs are left?', difficulty: 2,
  generate: (r) => { const k = r.pick([3, 3, 2, 1]), idx = r.shuffle([0, 1, 2]).slice(0, k); return { banned: [0, 1, 2].map((j) => idx.includes(j)) }; },
  scene: ({ banned }) => scene2([-6, -3.2, 6, 3.2],
    circ([-4.2, -2.9], 2.0, 'fixed', true), { k: 'arm', pts: [[-5.8, 1.6], [-5.0, 0.3], [-4.2, -0.65]], role: 'given', width: 12 }, circ([-4.2, -0.65], 0.25, 'given', true),
    pt([-4.2, -0.9], 'accent', 'contact', 5),
    ...[['α_f', '2'], ['α_o', '2'], ['ψ', '1']].flatMap(([a, b], j): El2[] => [rect(-3.0 + j * 1.9, 2.15, -1.3 + j * 1.9, 3.0, 'fixed', false), txt([-2.15 + j * 1.9, 2.57], `${a}: ${b}`, 'given', 17)]),
    txt([3.6, 2.57], 'state numbers', 'fixed', 14),
    seg(addP(CI_C, [-2.0, 0]), addP(CI_C, [2.0, 0]), 'fixed', 1, true), seg(addP(CI_C, mulP(CI_Y, -2.4)), addP(CI_C, mulP(CI_Y, 2.4)), 'fixed', 1, true), seg(addP(CI_C, [0, -0.6]), addP(CI_C, [0, 2.0]), 'fixed', 1, true),
    pt(CI_C, 'accent', undefined, 5),
    ...CI_MOT.flatMap((m) => m.draw('given')),
    ...banned.flatMap((b, j) => (b ? xMark(CI_MOT[j]!.at) : []))),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ banned }) => 5 - banned.filter(Boolean).length,
  live: (_, p) => (p > 0 ? [{ k: 'dots', pts: Array.from({ length: Math.min(p, 6) }, (_, j): V2 => [2.2 + j * 0.45, -2.85]), role: 'pred' }] : []),
  reveal: ({ banned }) => [...CI_MOT.flatMap((m, j) => (j < 3 && banned[j] ? [] : m.draw('truth'))),
    truthText([0.2, -2.0], 'inputs', 18), truthText([0.2, -2.7], `5 − ${banned.filter(Boolean).length} = ${5 - banned.filter(Boolean).length}`, 20)],
  hints: ({ banned }) => [
    [box([-0.25, 2.57], 5.9, 1.0)],
    [note([-2.0, 1.4], '−1 per ban', 15)],
    [...banned.flatMap((b, j) => (b ? [ring(CI_MOT[j]!.at, 0.5)] : []))],
    [note([0.2, -2.7], `5 − ${banned.filter(Boolean).length}`, 18)],
  ],
  misconceptions: [
    { test: (p, { banned }) => p === banned.filter(Boolean).length && p !== 5 - p, hint: () => [note([0, -3.0], 'inputs = states − bans', 15)] },
    { test: (p) => p === 5, hint: () => [note([0, -3.0], 'each ban removes a freedom', 15)] },
    { test: (p, { banned }) => p === 2 && banned.filter(Boolean).length < 3, hint: () => [note([0, -3.0], 'free slides are inputs too', 15)] },
  ],
}));

// Pure rolling moves the contact on both surfaces; sliding (no turn) keeps the same finger point;
// turning in place keeps the same object point. Signs: + = toward the travel / rolling side.
type CtMotion = 'roll' | 'slide' | 'skid';
interface CtI { dir: number; convex: boolean; mo: CtMotion; order: number[] }
const CT_OPTS: [number, number][] = [[1, 1], [1, 0], [0, 1], [-1, 1], [1, -1]];   // [object arrow sign, finger rim arrow sign]
const CT_TRUE: Record<CtMotion, number> = { roll: 0, slide: 1, skid: 2 };
function contactPic(convex: boolean, sObj: number, sFin: number, dirTravel: number, big: boolean): El2[] {
  const r = big ? 1.4 : 1, c: V2 = [0, r], els: El2[] = [];
  if (convex) els.push(circ([0, -3 * r], 3 * r, 'fixed', true)); else els.push(rect(-3 * r, -0.9 * r, 3 * r, 0, 'fixed', true));
  els.push(circ(c, r, 'given', true), pt([0, 0], 'given', undefined, 5));
  const s1 = sObj * dirTravel;
  if (s1 !== 0) {
    els.push(convex ? { k: 'arc', c: [0, -3 * r], r: 3 * r - 0.25, a0: Math.min(PI / 2, PI / 2 - s1 * 0.3), a1: Math.max(PI / 2, PI / 2 - s1 * 0.3), role: 'accent', width: 3 } : seg([0, -0.25], [s1 * 1.0 * r, -0.25], 'accent', 3));
    els.push(convex ? arr(addP([0, -3 * r], mulP(ur(PI / 2 - s1 * 0.3), 3 * r - 0.25)), addP([0, -3 * r], mulP(ur(PI / 2 - s1 * 0.38), 3 * r - 0.25)), 'accent', undefined, 3)
      : arr([s1 * 1.0 * r, -0.25], [s1 * 1.3 * r, -0.25], 'accent', undefined, 3));
  }
  const s2 = sFin * dirTravel;
  if (s2 !== 0) els.push(...curl(c, r - 0.25, -PI / 2, -PI / 2 + s2 * 0.9, 'accent'));
  return els;
}
P.push(defineProbe<CtI, number>({
  id: 'nonholonomic.fingertip-rolling-constraints/contact-moves', concept: 'nonholonomic.fingertip-rolling-constraints', pattern: 'pick-picture',
  prompt: 'Which way does the contact move on each?', difficulty: 3,
  generate: (r) => {
    const mo = r.pick(['roll', 'roll', 'slide', 'skid'] as CtMotion[]), t = CT_TRUE[mo];
    const others = r.shuffle([0, 1, 2, 3, 4].filter((k) => k !== t)).slice(0, 3);
    return { dir: r.sign(), convex: r() < 0.5, mo, order: r.shuffle([t, ...others]) };
  },
  scene: ({ dir, convex, mo }) => scene2([-5.5, -2.6, 5.5, 3.8],
    ...(convex ? [circ([0, -4.2], 4.2, 'fixed', true)] : [rect(-5.5, -1.4, 5.5, 0, 'fixed', true)]),
    circ([0, 1.4], 1.4, 'given', true), seg([0, 1.4], [0.9, 2.4], 'given', 1.5), pt([0, 0], 'accent', 'contact', 6),
    ...(mo === 'slide' ? [arr([-dir * 0.9, 3.25], [dir * 0.9, 3.25], 'accent', dir > 0 ? 'slides right' : 'slides left', 3)]
      : [...curl([0, 1.4], 1.75, PI / 2 + dir * 0.6, PI / 2 - dir * 0.6, 'accent', mo === 'roll' ? (dir > 0 ? 'rolls right' : 'rolls left') : 'turns in place')]),
    txt([-3.8, 2.9], mo === 'roll' ? 'pure rolling' : mo === 'slide' ? 'no turning' : 'centre fixed', 'given', 15),
    txt([-3.8, 2.3], mo === 'roll' ? 'allowed motion' : 'banned motion', mo === 'roll' ? 'fixed' : 'accent', 15),
    txt([3.8, 2.9], convex ? 'curved object' : 'flat object', 'fixed', 15)),
  widget: ({ dir, convex, order }) => ({ k: 'choice', options: order.map((k) => scene2([-3.0, -0.8, 3.0, 2.15], ...contactPic(convex, CT_OPTS[k]![0], CT_OPTS[k]![1], dir, false))) }),
  truth: ({ mo, order }) => order.indexOf(CT_TRUE[mo]),
  reveal: ({ dir, convex, mo }) => {
    const [o, f] = CT_OPTS[CT_TRUE[mo]]!;
    return [...contactPic(convex, o, f, dir, true).filter((e) => e.role === 'accent').map((e) => ({ ...e, role: 'truth' as Role })),
      ...(o === 0 ? [truthText([-2.6, -0.6], 'object: same point', 14)] : []), ...(f === 0 ? [truthText([-2.6, 1.4], 'finger: same point', 14)] : [])];
  },
  hints: ({ dir, mo }) => {
    const [o, f] = CT_OPTS[CT_TRUE[mo]]!, ahead: V2 = addP([0, 1.4], mulP(ur(-PI / 2 + dir * 0.5), 1.4));
    return [
      [ring([0, 0], 0.5)],
      [mo === 'skid' ? note([0, 1.0], 'centre stays', 14) : nudge([0, 1.4], [dir * 1.6, 1.4], 'centre moves')],
      [note([3.8, 2.2], mo === 'slide' ? 'stripe never turns' : 'stripe turns', 14)],
      [f ? mark(addP(ahead, [0, 0.45]), 'next on finger') : note([-2.6, 1.2], 'finger: same point', 14),
        o ? mark([dir * 0.7, -0.45], 'next on object') : note([-2.6, -0.7], 'object: same point', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => CT_OPTS[order[p]!]![1] < 0, hint: () => [note([0, -2.2], 'the rim ahead touches next', 15)] },
    { test: (p, { order }) => CT_OPTS[order[p]!]![0] < 0, hint: () => [note([0, -2.2], 'the contact follows the finger', 15)] },
    { test: (p, { mo, order }) => mo === 'slide' && CT_OPTS[order[p]!]![1] !== 0, hint: () => [note([0, -2.2], 'no turn: same finger point', 15)] },
    { test: (p, { mo, order }) => mo === 'skid' && CT_OPTS[order[p]!]![0] !== 0, hint: () => [note([0, -2.2], 'centre fixed: same object point', 15)] },
    { test: (p, { mo, order }) => mo === 'roll' && CT_OPTS[order[p]!]!.includes(0), hint: () => [note([0, -2.2], 'rolling: both points change', 15)] },
  ],
}));

// ═════════════ 18. ball on a plate ═════════════
const MARKS: { v: V3; s: string }[] = [
  { v: [0, 0, 1], s: 'on top' }, { v: [0, 0, -1], s: 'underneath' }, { v: [1, 0, 0], s: 'side +x' },
  { v: [-1, 0, 0], s: 'side −x' }, { v: [0, 1, 0], s: 'side +y' }, { v: [0, -1, 0], s: 'side −y' },
];
interface BallI { side: number; ccw: boolean; opts: number[] }
/** Directions of the square's sides (unit, in the plane). */
const sqDirs = (ccw: boolean): V2[] => (ccw ? [[1, 0], [0, 1], [-1, 0], [0, -1]] : [[1, 0], [0, -1], [-1, 0], [0, 1]]);
/** Roll the unit ball distance d along unit direction u: rotation about z × u by d. */
const rollRot = (u: V2, d: number): Mat => (u[0] > 0.5 ? rotY(d) : u[0] < -0.5 ? rotY(-d) : u[1] > 0.5 ? rotX(-d) : rotX(d));
const ballMarkAfter = (i: { side: number; ccw: boolean }, k = 4): V3 => {
  let m: number[] = [0, 0, 1];
  for (const u of sqDirs(i.ccw).slice(0, k)) m = mulV(rollRot(u, i.side * PI / 2), m);
  return [cl(m[0]!), cl(m[1]!), cl(m[2]!)];
};
const markIdx = (v: V3) => MARKS.findIndex((m) => Math.hypot(m.v[0] - v[0], m.v[1] - v[1], m.v[2] - v[2]) < 1e-6);
const BR = 0.5;
/** Ball-centre positions at the square's corners (start first), centred on the origin. */
const sqCorners = (i: { side: number; ccw: boolean }): V3[] => { const L = i.side * PI / 2 * BR, c: V2 = [-L / 2, -L / 2 * (i.ccw ? 1 : -1)]; return [[0, 0], [L, 0], [L, i.ccw ? L : -L], [0, i.ccw ? L : -L]].map(([x, y]) => [c[0] + x!, c[1] + y!, BR] as V3); };
P.push(defineProbe<BallI, number>({
  id: 'nonholonomic.sphere-on-plane-system/square-loop', concept: 'nonholonomic.sphere-on-plane-system', pattern: 'pick-picture',
  prompt: 'Where is the marked spot after the square?', difficulty: 4,
  generate: (r) => {
    const side = r.pick([1, 2, 1, 3]), ccw = r() < 0.5, t = markIdx(ballMarkAfter({ side, ccw }));
    const others = r.shuffle([0, 1, 2, 3, 4, 5].filter((k) => k !== t)).slice(0, 3);
    return { side, ccw, opts: r.shuffle([t, ...others]) };
  },
  scene: (i) => {
    const corners = sqCorners(i);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'arrow3', from: [0, 0, 0.01], to: [1.5, 0, 0.01], role: 'x', label: 'x', width: 3 },
      { k: 'arrow3', from: [0, 0, 0.01], to: [0, 1.5, 0.01], role: 'y', label: 'y', width: 3 },
      { k: 'path3', pts: corners.map((p) => [p[0], p[1], 0.01] as V3), closed: true, role: 'accent', width: 3 },
      ...corners.flatMap((p, k): El3[] => { const q = corners[(k + 1) % 4]!, a = add3(sc3(p, 0.75), sc3(q, 0.25)), b = add3(sc3(p, 0.25), sc3(q, 0.75));
        return [{ k: 'arrow3', from: [a[0], a[1], 0.02], to: [b[0], b[1], 0.02], role: 'accent', width: 4 },
          { k: 'text3', at: add3(sc3(add3(p, q), 0.5), [0, 0, 0.25]), text: String(k + 1), role: 'accent', size: 15 }]; }),
      { k: 'sphere3', c: corners[0]!, r: BR, role: 'given', opacity: 0.35 },
      { k: 'point3', at: add3(corners[0]!, [0, 0, BR]), role: 'accent', size: 0.08, label: 'mark' },
      { k: 'text3', at: [0, 0, 2.0], text: `side = ${['', 'π/2', 'π', '3π/2'][i.side]} × radius`, role: 'given', size: 17 },
      { k: 'text3', at: [0, 0, 1.6], text: 'roll, no spin', role: 'fixed', size: 14 },
    ], { distance: 4.3 + 0.7 * i.side, target: [0, 0, 0.6], yaw: 0.5, pitch: 0.6 });
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((k) => { const m = MARKS[k]!.v; return scene2([-1.8, -1.9, 1.8, 1.6],
    circ([0, 0], 1.2, 'given', true), m[2] >= 0 ? pt([m[0] * 1.2, m[1] * 1.2], 'accent', undefined, 9) : circ([0, 0], 0.18, 'accent', false, true),
    arr([-1.7, 0.85], [-1.1, 0.85], 'x', undefined, 2), arr([-1.7, 0.85], [-1.7, 1.45], 'y', undefined, 2), txt([-1.0, 1.05], 'x', 'x', 11), txt([-1.45, 1.45], 'y', 'y', 11),
    txt([0, -1.6], `${MARKS[k]!.s}`, 'fixed', 14)); }) }),
  truth: (i) => i.opts.indexOf(markIdx(ballMarkAfter(i))),
  reveal: (i) => {
    const corners = sqCorners(i);
    return [1, 2, 3, 4].flatMap((k): El3[] => {
      const c = corners[k % 4]!, m = ballMarkAfter(i, k), last = k === 4;
      return [{ k: 'sphere3', c, r: BR, role: 'truth', opacity: last ? 0.25 : 0.1 }, { k: 'point3', at: add3(c, sc3(m, BR * 1.02)), role: 'truth', size: last ? 0.11 : 0.06, label: last ? `4: ${MARKS[markIdx(m)]!.s}` : String(k) }];
    });
  },
  hints: (i) => {
    const corners = sqCorners(i), m1 = ballMarkAfter(i, 1), m2 = ballMarkAfter(i, 2);
    return [
      [ring3(add3(corners[0]!, [0, 0, BR]), 0.2)],
      [note3([0, 0, -0.6], 'every side tips')],
      [{ k: 'sphere3', c: corners[1]!, r: BR, role: 'hint', opacity: 0.15 }, { k: 'point3', at: add3(corners[1]!, sc3(m1, BR * 1.02)), role: 'hint', size: 0.08, label: 'after 1' }],
      [{ k: 'sphere3', c: corners[2]!, r: BR, role: 'hint', opacity: 0.15 }, { k: 'point3', at: add3(corners[2]!, sc3(m2, BR * 1.02)), role: 'hint', size: 0.08, label: 'after 2' }],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.opts[p] === 0 && markIdx(ballMarkAfter(i)) !== 0, hint: () => [note3([0, 0, -1.2], 'rolling turns the ball')] },
    { test: (p, i) => i.opts[p] !== 0 && markIdx(ballMarkAfter(i)) === 0, hint: () => [note3([0, 0, -1.2], 'half turns undo each other')] },
  ],
}));

const LATS = [0, 30, 45, 60];
const circle3 = (z: number, r: number, k = 48): V3[] => Array.from({ length: k }, (_, j): V3 => [r * Math.cos((2 * PI * j) / k), r * Math.sin((2 * PI * j) / k), z]);
P.push(defineProbe<{ lat: number }, number>({
  id: 'nonholonomic.sphere-on-plane-system/longitude-rate', concept: 'nonholonomic.sphere-on-plane-system', pattern: 'set-value',
  prompt: 'How fast does the contact longitude change?', difficulty: 3,
  generate: (r) => ({ lat: r.pick([0, 30, 45, 60, 60, 45]) }),
  scene: ({ lat }) => {
    const z = Math.sin(lat * D), rr = Math.cos(lat * D), p: V3 = [rr * Math.cos(-0.4), rr * Math.sin(-0.4), z];
    return scene3([
      { k: 'sphere3', c: [0, 0, 0], r: 1, role: 'fixed', opacity: 0.12 },
      { k: 'path3', pts: circle3(0, 1), closed: true, role: 'fixed', width: 1.5 },
      { k: 'path3', pts: Array.from({ length: 25 }, (_, j): V3 => { const a = -PI / 2 + (PI * j) / 24; return [Math.cos(a), 0, Math.sin(a)]; }), role: 'fixed', width: 1.5 },
      lat > 0 && { k: 'path3', pts: circle3(z, rr), closed: true, role: 'accent', width: 3 },
      { k: 'point3', at: p, role: 'given', size: 0.06, label: 'contact' },
      { k: 'arrow3', from: p, to: add3(p, [-Math.sin(-0.4) * 0.6, Math.cos(-0.4) * 0.6, 0]), role: 'accent', label: 'speed 1' },
      { k: 'text3', at: [0, 0, 1.55], text: `latitude q₁ = ${lat}°`, role: 'given', size: 17 },
      { k: 'text3', at: [0, 0, -1.45], text: 'unit ball, u₁ = 1', role: 'fixed', size: 14 },
      // the latitude angle: centre → equator point and centre → contact, with the arc between them
      { k: 'segment3', a: [0, 0, 0], b: [Math.cos(-0.4), Math.sin(-0.4), 0], role: 'fixed', width: 1.5 },
      lat > 0 && { k: 'segment3', a: [0, 0, 0], b: p, role: 'fixed', width: 1.5 },
      lat > 0 && { k: 'path3', pts: Array.from({ length: 13 }, (_, j): V3 => { const a = (lat * D * j) / 12; return [0.45 * Math.cos(a) * Math.cos(-0.4), 0.45 * Math.cos(a) * Math.sin(-0.4), 0.45 * Math.sin(a)]; }), role: 'accent', width: 2.5 },
      lat > 0 && { k: 'text3', at: [0.6 * Math.cos(lat * D / 2) * Math.cos(-0.4), 0.6 * Math.cos(lat * D / 2) * Math.sin(-0.4), 0.6 * Math.sin(lat * D / 2)], text: 'q₁', role: 'accent', size: 15 },
    ], { distance: 5.4, target: [0, 0, 0.2], yaw: 0.25, pitch: 0.35 });
  },
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ lat }) => cl(Math.round(20 / Math.cos(lat * D)) / 20),
  tolerance: 0.06,
  reveal: ({ lat }) => [{ k: 'text3', at: [0, 0, -1.8], text: `rate = sec ${lat}° = ${n(1 / Math.cos(lat * D), 2)}`, role: 'truth', size: 17 }],
  hints: ({ lat }) => {
    const z = Math.sin(lat * D), rr = Math.cos(lat * D);
    return [
      [{ k: 'path3', pts: circle3(z, rr), closed: true, role: 'hint', width: 4 }],
      [note3([0, 0, 1.25], lat > 0 ? 'smaller circle here' : 'equator: full radius')],
      [{ k: 'segment3', a: [0, 0, z], b: [rr, 0, z], role: 'hint', width: 3 }, note3([rr / 2, 0, z + 0.15], 'radius cos q₁')],
      [note3([0, 0, -1.75], `cos ${lat}° = ${n(Math.cos(lat * D), 3)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { lat }) => lat > 0 && Math.abs(p - 1) < 0.06, hint: () => [note3([1.4, 0, 1.3], 'this circle is smaller')] },
    { test: (p, { lat }) => lat > 0 && Math.abs(p - Math.cos(lat * D)) < 0.06, hint: () => [note3([1.4, 0, 1.3], 'divide by the radius')] },
  ],
}));

// Rows 3-4 of the ball-on-plate system: the contact runs on the plate along the ball's contact frame, which is turned
// by −q₅ from the plate axes. At q₅ = 0, u₁ = 1 moves it along −y and u₂ = 1 along −x; for other q₅ the same arrow
// turns with the frame: u₁ → (−sin q₅, −cos q₅), u₂ → (−cos q₅, sin q₅).
interface PlI { q5: number; inp: 1 | 2 }
const PL_C: V2 = [0.8, -0.2], PL_S = 2;
const rotD = (v: V2, deg: number) => rotP(v, deg * D);
const plRef = (inp: 1 | 2): V2 => (inp === 1 ? [0, -1] : [-1, 0]);
const plDir = (i: PlI): V2 => { const a = i.q5 * D; return i.inp === 1 ? [-Math.sin(a), -Math.cos(a)] : [-Math.cos(a), Math.sin(a)]; };
const plJudge = (i: PlI, p: V2, d: V2) => { const v = subP(p, PL_C), L = lenP(v); const ang = L < 0.3 ? PI : Math.acos(Math.max(-1, Math.min(1, dotP(v, d) / L))); return { ang, L }; };
P.push(defineProbe<PlI, V2>({
  id: 'nonholonomic.sphere-on-plane-system/plate-direction', concept: 'nonholonomic.sphere-on-plane-system', pattern: 'place-vector',
  prompt: 'Where does the contact head on the plate?', difficulty: 3,
  generate: (r) => ({ q5: r.pick([30, 60, 120, 150, -45, -90, -135]), inp: r.pick([1, 2] as const) }),
  scene: (i) => {
    const xc = rotD([1, 0], -i.q5), yc = rotD([0, 1], -i.q5), R: V2 = [-3.2, 1.6];
    return scene2([-4.5, -3.6, 4.5, 3.6], { k: 'grid', step: 1, role: 'fixed' },
      arr([-4.1, -3.2], [-3.1, -3.2], 'x', 'x', 2.5), arr([-4.1, -3.2], [-4.1, -2.2], 'y', 'y', 2.5), txt([-3.0, -2.6], 'plate', 'fixed', 13),
      circ(PL_C, 1.0, 'fixed', false, true), pt(PL_C, 'given', 'contact', 6),
      arr(PL_C, addP(PL_C, mulP(xc, 1.4)), 'given', 'x_c', 2.5), arr(PL_C, addP(PL_C, mulP(yc, 1.4)), 'given', 'y_c', 2.5),
      seg(PL_C, addP(PL_C, [1.6, 0]), 'fixed', 1.5, true), arcR(PL_C, 0.75, Math.min(0, -i.q5 * D), Math.max(0, -i.q5 * D), 'accent', false, '−q₅'),
      // the reference: at q₅ = 0 the contact frame is the plate frame
      rect(-4.4, 0.3, -1.9, 3.5, 'fixed', false), txt([-3.15, 3.15], 'at q₅ = 0', 'fixed', 13),
      arr(R, addP(R, [0.9, 0]), 'fixed', 'x_c', 1.5), arr(R, addP(R, [0, 0.9]), 'fixed', 'y_c', 1.5),
      arr(R, addP(R, mulP(plRef(i.inp), 1.0)), 'accent', `u${SUBS[i.inp]} = 1`, 3),
      txt([2.6, 3.2], `input u${SUBS[i.inp]} = 1`, 'accent', 16), txt([2.6, 2.6], `q₅ = ${i.q5}°`, 'given', 16));
  },
  widget: () => ({ k: 'vector', from: PL_C, start: addP(PL_C, [0, PL_S]), snap: 0.1 }),
  truth: (i) => clP(addP(PL_C, mulP(plDir(i), PL_S))),
  judge: (p, i) => { const { ang, L } = plJudge(i, p, plDir(i)); return { ok: ang <= 10 * D && Math.abs(L - PL_S) <= 0.35, err: ang }; },
  reveal: (i) => {
    const t = addP(PL_C, mulP(plDir(i), PL_S));
    return [truthArrow(PL_C, t, `u${SUBS[i.inp]}: ${i.inp === 1 ? '−y_c' : '−x_c'}`), seg(PL_C, addP(PL_C, mulP(plDir(i), 3.2)), 'truth', 1.5, true),
      truthText([2.6, -3.2], `(${n(cl(plDir(i)[0]), 2)}, ${n(cl(plDir(i)[1]), 2)})`, 16)];
  },
  hints: (i) => {
    const ref = mulP(plRef(i.inp), PL_S), ra = Math.atan2(ref[1], ref[0]);
    return [
      [ring(PL_C, 1.55)],
      [arr(PL_C, addP(PL_C, ref), 'hint', 'if q₅ = 0', 2)],
      [...curl(PL_C, 1.75, ra, ra - i.q5 * D, 'hint', 'turn with frame')],
      [note([2.6, -2.6], i.inp === 1 ? '(−sin q₅, −cos q₅)' : '(−cos q₅, sin q₅)', 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => plJudge(i, p, plRef(i.inp)).ang <= 10 * D, hint: () => [note([0, 3.2], 'the frame turned by q₅', 15)] },
    { test: (p, i) => plJudge(i, p, rotD(plRef(i.inp), i.q5)).ang <= 10 * D, hint: () => [note([0, 3.2], 'turn by −q₅, not +q₅', 15)] },
    { test: (p, i) => plJudge(i, p, mulP(plDir(i), -1)).ang <= 10 * D, hint: (i) => [note([0, 3.2], i.inp === 1 ? 'u₁ > 0: along −y_c' : 'u₂ > 0: along −x_c', 15)] },
  ],
}));

// ═════════════ 19. hidden integrals ═════════════
interface HidI { nn: number; k: number; r: number }
const cellRow = (nn: number, filled: number, y: number, role: Role = 'accent', from = 0): El2[] =>
  Array.from({ length: nn }, (_, j) => rect(-nn * 0.55 + j * 1.1 + 0.05, y, -nn * 0.55 + j * 1.1 + 1.0, y + 0.9, j >= from && j < from + filled ? role : 'fixed', j >= from && j < from + filled));
P.push(defineProbe<HidI, number>({
  id: 'nonholonomic.hidden-integrals/count-conserved', concept: 'nonholonomic.hidden-integrals', pattern: 'count',
  prompt: 'How many quantities stay constant?', difficulty: 2,
  generate: (r) => { const nn = r.int(3, 6), k = r.int(1, nn - 1), p = r() < 0.2 ? 0 : r.int(1, k); return { nn, k, r: nn - p }; },
  scene: (i) => scene2([-5, -3, 5, 3],
    txt([0, 2.4], `n = ${i.nn} states, k = ${i.k} constraints`, 'given', 18),
    ...cellRow(i.nn, 0, 0.2), txt([0, -0.4], `closure rank = ${i.r}`, 'accent', 18),
    txt([0, -1.6], 'span{∂h/∂q} = Δ̄⊥', 'given', 18)),
  widget: (i) => ({ k: 'count', max: 6, start: i.nn }),
  truth: (i) => i.nn - i.r,
  live: (i, p) => Array.from({ length: Math.min(p, i.nn) }, (_, j) => { const x = -i.nn * 0.55 + (i.nn - 1 - j) * 1.1; return rect(x + 0.12, 0.27, x + 0.93, 1.03, 'pred', false); }),
  reveal: (i) => [...cellRow(i.nn, i.r, 0.2, 'fixed'),
    ...Array.from({ length: i.nn - i.r }, (_, j) => { const x = -i.nn * 0.55 + (i.r + j) * 1.1; return truthText([x + 0.52, 0.65], `h${SUBS[j + 1] ?? ''}`, 16); }),
    truthText([0, -2.5], `p = ${i.nn} − ${i.r} = ${i.nn - i.r}`, 20)],
  hints: (i) => [
    [box([0, -0.4], 4.4, 0.7)],
    [note([3.4, 1.5], 'a cell per state', 14)],
    [note([-3.4, -1.0], `at most k = ${i.k}`, 14)],
    [...cellRow(i.nn, i.r, 0.2, 'hint').filter((e) => e.k === 'polyline' && e.role === 'hint')],
  ],
  misconceptions: [
    { test: (p, i) => p === i.k && i.k !== i.nn - i.r, hint: () => [note([0, -2.6], 'not every constraint integrates', 15)] },
    { test: (p, i) => p === i.r && i.r !== i.nn - i.r, hint: () => [note([0, -2.6], 'count the missing directions', 15)] },
    { test: (p, i) => p > 0 && i.r === i.nn, hint: () => [note([0, -2.6], 'full rank: nothing conserved', 15)] },
  ],
}));

// Constant fields g₁ = (1, 0, a), g₂ = (0, 1, b) commute, so Δ̄ is the plane they span and h = z − ax − by is
// conserved: its gradient (−a, −b, 1) is perpendicular to both.
interface AgI { a: number; b: number }
const agN = (i: AgI): V3 => [-i.a, -i.b, 1];
const hStr = (i: AgI) => `h = z ${i.a < 0 ? '+' : '−'} ${n(Math.abs(i.a))}x ${i.b < 0 ? '+' : '−'} ${n(Math.abs(i.b))}y`.replace(/ 1([xy])/g, ' $1');
const ang3 = (u: V3, v: V3) => Math.acos(Math.min(1, Math.abs(dot3(u, v)) / ((Math.hypot(...u) * Math.hypot(...v)) || 1)));
P.push(defineProbe<AgI, V3>({
  id: 'nonholonomic.hidden-integrals/aim-gradient', concept: 'nonholonomic.hidden-integrals', pattern: 'place-point',
  prompt: 'Aim the conserved quantity\'s gradient from q₀.', difficulty: 3,
  generate: (r) => {
    // (a < 0, b > 0) would put the gradient close to the (1, −1, 1) diagonal, too near the stock wrong answer: skip it
    for (let t = 0; t < 30; t++) { const a = r.pick([-1, -0.5, 0.5, 1]), b = r.pick([-1, -0.5, 0.5, 1]); if (!(a < 0 && b > 0)) return { a, b }; }
    return { a: 0.5, b: -1 };
  },
  scene: (i) => scene3([
    { k: 'floor', size: 4, step: 1, role: 'fixed' },
    { k: 'point3', at: [0, 0, 0], role: 'given', size: 0.07, label: 'q₀' },
    { k: 'arrow3', from: [0, 0, 0], to: [1, 0, i.a], role: 'accent', label: 'g₁' },
    { k: 'arrow3', from: [0, 0, 0], to: [0, 1, i.b], role: 'accent', label: 'g₂' },
    { k: 'text3', at: [-1.6, -1.6, 2.2], text: `g₁ = (1, 0, ${n(i.a)})`, role: 'given', size: 16 },
    { k: 'text3', at: [-1.6, -1.6, 1.7], text: `g₂ = (0, 1, ${n(i.b)})`, role: 'given', size: 16 },
    { k: 'text3', at: [-1.6, -1.6, 1.2], text: '[g₁, g₂] = 0', role: 'given', size: 15 },
  ], { distance: 7, target: [0, 0, 0.4], yaw: 0.7, pitch: 0.4 }),
  widget: () => ({ k: 'point3', start: [-1.1, 0.9, 0], snap: 0.05 }),
  truth: (i) => agN(i),
  judge: (p, i) => { const L = Math.hypot(...p), e = L < 0.3 ? PI / 2 : ang3(p, agN(i)); return { ok: e <= 10 * D, err: e }; },
  live: (_, p) => (Math.hypot(...p) > 0.1 ? [{ k: 'arrow3', from: [0, 0, 0], to: p, role: 'pred' }] : []),
  reveal: (i) => [
    { k: 'plane3', point: [0, 0, 0], normal: agN(i), size: 2.6, role: 'truth', opacity: 0.25 },
    { k: 'arrow3', from: [0, 0, 0], to: agN(i), role: 'truth', label: '∂h/∂q' },
    { k: 'text3', at: [1.6, 1.6, -0.9], text: hStr(i), role: 'truth', size: 16 },
  ],
  hints: (i) => [
    [ring3([0, 0, 0], 0.3)],
    [note3([1.3, -1.0, 1.5], '⊥ to g₁ and g₂')],
    [{ k: 'plane3', point: [0, 0, 0], normal: agN(i), size: 2.6, role: 'hint', opacity: 0.3 }],
    [note3([1.6, 1.6, -0.9], hStr(i))],
  ],
  misconceptions: [
    { test: (p, i) => Math.hypot(...p) > 0.3 && (ang3(p, [1, 0, i.a]) < 15 * D || ang3(p, [0, 1, i.b]) < 15 * D), hint: () => [note3([0, 0, -1.2], 'that is an input direction')] },
    { test: (p, i) => Math.hypot(...p) > 0.3 && ang3(p, agN(i)) > 70 * D, hint: () => [note3([0, 0, -1.2], 'the gradient leaves the plane')] },
  ],
}));

// From a stalled filtration to the number of hidden integrals: Δ^κ is then involutive, so it is Δ̄ and p = n − rank Δ^κ.
interface FsI { ranks: number[]; nn: number }
P.push(defineProbe<FsI, number>({
  id: 'nonholonomic.hidden-integrals/from-stall', concept: 'nonholonomic.hidden-integrals', pattern: 'count',
  prompt: 'How many quantities stay constant?', difficulty: 3,
  generate: (r) => {
    const m = r.pick([1, 2, 2, 3]), ranks = growRanks(r, m, m === 1 ? 0 : r.int(1, 2), 6);
    ranks.push(ranks[ranks.length - 1]!);
    return { ranks, nn: ranks[ranks.length - 1]! + r.int(1, 3) };
  },
  scene: ({ ranks, nn }) => scene2([-1, -1.3, 8.6, 5.6],
    ...rankBars(ranks, 0, 0.5), ...levelLabels(ranks.length, 0),
    seg([-0.6, nn * 0.5], [8.4, nn * 0.5], 'accent', 2, true), txt([7.6, nn * 0.5 + 0.3], `n = ${nn}`, 'accent', 15),
    txt([6.2, 0.6], 'regular filtration', 'given', 15)),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ ranks, nn }) => nn - ranks[ranks.length - 1]!,
  live: ({ ranks }, p) => { const L = ranks.length, top = ranks[L - 1]!; return Array.from({ length: Math.min(p, 6) }, (_, j) => rect((L - 1) * 1.2 - 0.42, (top + j) * 0.5 + 0.03, (L - 1) * 1.2 + 0.42, (top + j + 1) * 0.5 - 0.03, 'pred', false)); },
  reveal: ({ ranks, nn }) => {
    const L = ranks.length, top = ranks[L - 1]!;
    return [...Array.from({ length: nn - top }, (_, j) => rect((L - 1) * 1.2 - 0.42, (top + j) * 0.5 + 0.03, (L - 1) * 1.2 + 0.42, (top + j + 1) * 0.5 - 0.03, 'truth', true)),
      truthText([4.6, 4.9], `p = ${nn} − ${top} = ${nn - top}`, 18)];
  },
  hints: ({ ranks, nn }) => {
    const L = ranks.length, top = ranks[L - 1]!;
    return [
      [ring([(L - 1.5) * 1.2, top * 0.5], 1.0)],
      [note([3.4, 5.2], 'stalled level = Δ̄', 15)],
      [seg([(L - 1) * 1.2 + 0.6, top * 0.5], [(L - 1) * 1.2 + 0.6, nn * 0.5], 'hint', 3), note([(L - 1) * 1.2 + 1.5, (top + nn) * 0.25], 'gap to n', 14)],
      [note([3.4, 4.6], 'p = n − rank Δ̄', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ranks, nn }) => p === ranks[ranks.length - 1]! && p !== nn - p, hint: () => [note([4.6, 4.0], 'count the missing directions', 15)] },
    { test: (p) => p === 0, hint: () => [note([4.6, 4.0], 'stuck below n: integrals', 15)] },
    { test: (p, { nn }) => p === nn, hint: () => [note([4.6, 4.0], 'Δ̄ already fills some', 15)] },
  ],
}));

P.push(defineProbe<{ pairs: [number, number][] }, number[]>({
  id: 'nonholonomic.hidden-integrals/integrals-vs-constraints', concept: 'nonholonomic.hidden-integrals', pattern: 'pick-picture',
  prompt: 'Which (k, p) pairs can really happen?', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const pairs: [number, number][] = [];
      while (pairs.length < 4) { const k = r.int(1, 4), p = r.int(0, 5); if (!pairs.some(([a, b]) => a === k && b === p)) pairs.push([k, p]); }
      const ok = pairs.filter(([k, p]) => p <= k).length;
      if (ok >= 1 && ok <= 3) return { pairs };
    }
    return { pairs: [[2, 1], [1, 3], [3, 3], [2, 4]] };
  },
  scene: () => scene2([-5, -3, 5, 3],
    txt([0, 1.9], 'k constraints ω_i q̇ = 0', 'given', 22), txt([0, 0.6], 'p integrals h_j(q) = c_j', 'accent', 22),
    txt([0, -0.8], 'dh = Σ α_i ω_i', 'given', 17)),
  widget: ({ pairs }) => ({ k: 'pick', options: pairs.map(([k, p]) => scene2([-2.6, -1.6, 2.6, 1.6],
    ...Array.from({ length: k }, (_, j) => rect(-2.3 + j * 0.62, 0.35, -1.8 + j * 0.62, 0.95, 'given', true)),
    ...Array.from({ length: p }, (_, j) => rect(-2.3 + j * 0.62, -0.45, -1.8 + j * 0.62, 0.15, 'accent', true)),
    txt([1.4, 0.65], `k = ${k}`, 'given', 17), txt([1.4, -0.15], `p = ${p}`, 'accent', 17))) }),
  truth: ({ pairs }) => pairs.map(([k, p], j) => (p <= k ? j : -1)).filter((j) => j >= 0),
  reveal: () => [truthText([0, -2.2], 'p ≤ k always', 22)],
  hints: () => [
    [box([0, 0.6], 8.4, 0.8)],
    [note([0, -1.5], 'built from constraints', 14)],
    [note([-3.2, -2.3], 'p = 0 allowed', 14)],
    [note([3.2, -2.3], 'at most k', 14)],
  ],
  misconceptions: [
    { test: (p, { pairs }) => p.some((j) => pairs[j]![1] > pairs[j]![0]), hint: () => [note([0, 2.7], 'integrals come from constraints', 15)] },
    { test: (p, { pairs }) => pairs.some(([k, q], j) => q <= k && !p.includes(j)), hint: () => [note([0, 2.7], 'fewer integrals is fine', 15)] },
  ],
}));

// ═════════════ 20. the filtration Δ¹ ⊂ Δ² ⊂ … ═════════════
// Δⁱ is built from products of up to i generators, so for ANY fields g₁, g₂ it contains every such product.
// (For a particular system a longer product can also fall into a lower level: see car-level-two.)
const FIL_POOL: Tree[] = [1, 2, [1, 2], [1, [1, 2]], [2, [1, 2]], [1, [1, [1, 2]]], [2, [1, [1, 2]]], [[1, 2], [1, [1, 2]]]];
/** A bracket tree centred in a card. */
const treeCard = (t: Tree, top = 3.1, cap = false): Scene2 => { const L = leaves(t), sp = 1.05; return scene2([-2.9, -1.0, 2.9, top + (cap ? 0.6 : 0)], ...treeEls(t, -((L - 1) * sp) / 2, 'given', sp, 0.85, 17).els, cap ? txt([0, top + 0.15], treeStr(t), 'fixed', 14) : null); };
P.push(defineProbe<{ lvl: number; cards: number[] }, number[]>({
  id: 'nonholonomic.filtration/which-in-level', concept: 'nonholonomic.filtration', pattern: 'pick-picture',
  prompt: 'Which products must this level contain?', difficulty: 2,
  promptFor: ({ lvl }) => `Which products must Δ${SUPS[lvl]} contain?`,
  generate: (r) => {
    const lvl = r.pick([1, 2, 2, 3, 3, 4]);
    for (let t = 0; t < 60; t++) {
      const cards = r.shuffle(FIL_POOL.map((_, k) => k)).slice(0, 4), inn = cards.filter((k) => leaves(FIL_POOL[k]!) <= lvl).length;
      if (inn >= 1 && inn <= 3) return { lvl, cards };
    }
    return { lvl, cards: [0, 2, 3, 7] };
  },
  scene: ({ lvl }) => scene2([-6, -3, 6, 3],
    txt([-3.6, 2.0], 'any fields g₁, g₂', 'given', 17), ...treeEls([1, 2], -4.25, 'given', 1.3, 0.9, 18).els, txt([-3.6, -1.3], 'dot = bracket', 'fixed', 14),
    txt([2.0, 2.0], 'Δ¹ = span{g₁, g₂}', 'given', 20), txt([2.0, 0.8], 'Δⁱ = Δⁱ⁻¹ + [Δ¹, Δⁱ⁻¹]', 'given', 20),
    txt([2.0, -0.6], `which are in Δ${SUPS[lvl]}?`, 'accent', 20)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((k) => treeCard(FIL_POOL[k]!)) }),
  truth: ({ lvl, cards }) => cards.map((k, j) => (leaves(FIL_POOL[k]!) <= lvl ? j : -1)).filter((j) => j >= 0),
  reveal: ({ lvl }) => [truthText([2.0, -1.8], `Δ${SUPS[lvl]}: up to ${lvl} leaves`, 20)],
  hints: ({ lvl }) => [
    [box([2.0, 0.8], 6.4, 0.8)],
    [note([2.0, -1.5], 'each step: +1 g', 15)],
    [note([2.0, -2.1], `at most ${lvl} leaves`, 15)],
    [note([2.0, -2.7], '[g₁, [g₁, g₂]]: 3', 15)],
  ],
  misconceptions: [
    { test: (p, { lvl, cards }) => p.some((j) => leaves(FIL_POOL[cards[j]!]!) > lvl), hint: () => [note([-3.6, 2.6], 'too many generators', 15)] },
    { test: (p, { lvl, cards }) => cards.some((k, j) => leaves(FIL_POOL[k]!) <= lvl && !p.includes(j)), hint: () => [note([-3.6, 2.6], 'lower levels are inside', 15)] },
  ],
}));

// For the car itself, membership is a rank question at q₀: Δ² = span{g₁, g₂, [g₁, g₂]} moves x, y only along the
// heading (θ, φ freely), so a long bracket with no sideways part already lies in Δ².
const CAR_FLD: { t: Tree; f: (th: number, ph: number) => number[] }[] = (() => {
  const S = (ph: number) => 1 / Math.cos(ph) ** 2, T = Math.tan;
  return [
    { t: 1, f: (th, ph) => [Math.cos(th), Math.sin(th), T(ph), 0] },
    { t: 2, f: () => [0, 0, 0, 1] },
    { t: [1, 2], f: (_, ph) => [0, 0, -S(ph), 0] },
    { t: [1, [1, 2]], f: (th, ph) => [-Math.sin(th) * S(ph), Math.cos(th) * S(ph), 0, 0] },
    { t: [2, [1, 2]], f: (_, ph) => [0, 0, -2 * S(ph) * T(ph), 0] },
    { t: [1, [1, [1, 2]]], f: (th, ph) => [-T(ph) * S(ph) * Math.cos(th), -T(ph) * S(ph) * Math.sin(th), 0, 0] },
    { t: [2, [1, [1, 2]]], f: (th, ph) => [-2 * S(ph) * T(ph) * Math.sin(th), 2 * S(ph) * T(ph) * Math.cos(th), 0, 0] },
    { t: [[1, 2], [1, [1, 2]]], f: (th, ph) => [S(ph) ** 2 * Math.cos(th), S(ph) ** 2 * Math.sin(th), 0, 0] },
  ];
})();
const carIn2 = (k: number, th: number, ph: number) => rankCols([0, 1, 2, k].map((j) => CAR_FLD[j]!.f(th, ph))) === 3;
interface CdI { th: number; ph: number; cards: number[] }
const CD_O: V2 = [-4.0, -0.9];
P.push(defineProbe<CdI, number[]>({
  id: 'nonholonomic.filtration/car-level-two', concept: 'nonholonomic.filtration', pattern: 'pick-picture',
  prompt: "Pick every field inside the car's Δ².", difficulty: 3,
  generate: (r) => {
    const th = r.pick([20, 40, 60, 110, 135, -30]) * D, ph = r.pick([0.3, 0.45, -0.35, -0.5]);
    for (let t = 0; t < 80; t++) {
      const cards = r.shuffle([0, 2, 3, 4, 5, 6, 7]).slice(0, 4), inn = cards.filter((k) => carIn2(k, th, ph));
      if (inn.length >= 1 && inn.length <= 3 && inn.some((k) => leaves(CAR_FLD[k]!.t) >= 3)) return { th, ph, cards };
    }
    return { th, ph, cards: [3, 4, 0, 6] };
  },
  scene: ({ th, ph }) => {
    const cols = [0, 1, 2].map((j) => CAR_FLD[j]!.f(th, ph));
    return scene2([-6, -3.2, 6, 3.2],
      ...carTop(CD_O[0] - 0.75 * Math.cos(th), CD_O[1] - 0.75 * Math.sin(th), th, ph, 1.5, 'given', 0.4),
      txt([-4.0, 2.4], 'car at q₀', 'given', 16), txt([-4.0, -2.8], 'q = (x, y, θ, φ)', 'fixed', 14),
      txt([2.3, 2.5], 'Δ² at q₀', 'accent', 18),
      ...cols.flatMap((c, j) => colText(1.15 + j * 1.15, 1.25, ['g₁', 'g₂', '[g₁, g₂]'][j]!, c, 'given', 0.45, 15, 0.45)),
      ...['x', 'y', 'θ', 'φ'].map((s, r) => txt([0.35, 1.25 - r * 0.45], s, 'fixed', 14)));
  },
  widget: ({ th, ph, cards }) => ({ k: 'pick', options: cards.map((k) => {
    const F = CAR_FLD[k]!, v = F.f(th, ph), xy: V2 = [v[0]!, v[1]!], c: V2 = [0, -0.35];
    return scene2([-2.4, -1.7, 2.4, 1.8], txt([0, 1.35], treeStr(F.t), 'given', 16),
      seg(addP(c, mulP(ur(th), -1.25)), addP(c, mulP(ur(th), 1.25)), 'fixed', 1.5, true), pt(c, 'given', undefined, 5),
      lenP(xy) > 1e-6 ? arr(c, addP(c, mulP(unitP(xy), 1.2)), 'accent', undefined, 3) : txt([0, -1.2], 'no x, y part', 'fixed', 13));
  }) }),
  truth: ({ th, ph, cards }) => cards.map((k, j) => (carIn2(k, th, ph) ? j : -1)).filter((j) => j >= 0),
  reveal: ({ th }) => [seg(addP(CD_O, mulP(ur(th), -2.2)), addP(CD_O, mulP(ur(th), 2.2)), 'truth', 3), truthText(addP(CD_O, addP(mulP(ur(th), 1.2), [0, 0.6])), 'Δ²: along heading', 14)],
  hints: ({ th }) => [
    [box([2.25, 0.85], 4.2, 2.6)],
    [note([2.3, -0.75], 'θ, φ rows: free', 15)],
    [note([2.3, -1.35], 'x, y ∥ heading', 15)],
    [seg(addP(CD_O, mulP(perpP(ur(th)), -1.8)), addP(CD_O, mulP(perpP(ur(th)), 1.8)), 'hint', 2, true), note(addP(CD_O, mulP(perpP(ur(th)), 2.1)), 'not in Δ²', 14)],
  ],
  misconceptions: [
    { test: (p, { th, ph, cards }) => cards.some((k, j) => carIn2(k, th, ph) && leaves(CAR_FLD[k]!.t) >= 3 && !p.includes(j)), hint: () => [note([0, -2.95], 'long bracket, low level', 15)] },
    { test: (p, { th, ph, cards }) => p.some((j) => !carIn2(cards[j]!, th, ph)), hint: () => [note([0, -2.95], 'sideways motion needs Δ³', 15)] },
  ],
}));

/** The spanning columns of Δ¹ … Δ^lvl at q₀ (left-normed products), each with its name. */
function levelCols(sys: SysKey, lvl: number): { name: string; v: number[] }[] {
  const S = SYS[sys], [g1, g2] = S.gs as [Fld, Fld], b = lie(g1, g2), q = S.q0;
  const all = [{ name: 'g₁', v: g1(q) }, { name: 'g₂', v: g2(q) }, { name: '[g₁, g₂]', v: b(q) }, { name: '[g₁, [g₁, g₂]]', v: lie(g1, b)(q) }, { name: '[g₂, [g₁, g₂]]', v: lie(g2, b)(q) }];
  return all.slice(0, lvl === 1 ? 2 : lvl === 2 ? 3 : 5);
}
const RL_X = (j: number) => -0.6 + j * 1.3, RL_Y = -1.95;
const colEls = (cols: { name: string; v: number[] }[], from: number, roleOf: (j: number) => Role): El2[] => cols.flatMap((c, j) => (j < from ? [] : colText(RL_X(j), RL_Y, c.name, c.v, roleOf(j), 0.42, 14, 0.5)));
P.push(defineProbe<{ sys: SysKey; lvl: number }, number>({
  id: 'nonholonomic.filtration/rank-of-level', concept: 'nonholonomic.filtration', pattern: 'count',
  prompt: 'What is the rank of this level?', difficulty: 3,
  promptFor: ({ lvl }) => `What is the rank of Δ${SUPS[lvl]}?`,
  generate: (r) => ({ sys: r.pick(['uni', 'disk', 'car', 'heis', 'flag', 'puck', 'disk', 'car'] as SysKey[]), lvl: r.pick([2, 2, 3]) }),
  scene: ({ sys, lvl }) => {
    const S = SYS[sys];
    return scene2([-6, -4.2, 6, 3.2],
      ...sysIcon(sys, [-4, 0.6]), txt([-4, -1.8], S.name, 'given', 16), txt([-4, -2.5], `at q₀ = (${S.q0.join(', ')})`, 'fixed', 12),
      txt([1.5, 2.6], `q = ${S.q}`, 'given', 18),
      txt([1.5, 1.6], `g₁ = ${S.g[0]}`, 'given', 21), txt([1.5, 0.6], `g₂ = ${S.g[1]}`, 'given', 21),
      txt([1.5, -0.4], `Δ${SUPS[lvl]}: brackets up to ${lvl} g's`, 'accent', 17));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ sys, lvl }) => sysGrowth(sys)[lvl - 1]!,
  reveal: ({ sys, lvl }) => {
    const cols = levelCols(sys, lvl), keep = cols.map((_, j) => rankCols(cols.slice(0, j + 1).map((c) => c.v)) > rankCols(cols.slice(0, j).map((c) => c.v)));
    return [...colEls(cols, 0, (j) => (keep[j] ? 'truth' : 'fixed')), truthText([-4, -3.4], `ranks ${sysGrowth(sys).slice(0, lvl).join(', ')}`, 18)];
  },
  hints: ({ sys, lvl }) => {
    const cols = levelCols(sys, lvl);
    return [
      [box([1.5, 1.1], 7.4, 1.9)],
      [note([1.5, -1.0], 'new columns only', 15)],
      [...colEls(cols.slice(0, 3), 0, () => 'hint')],
      lvl === 2 ? [note([RL_X(3) + 0.5, RL_Y], 'column 3 new?', 14)] : [...colEls(cols, 3, () => 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { sys, lvl }) => p === 2 && sysGrowth(sys)[lvl - 1]! > 2, hint: () => [note([-4, -3.95], 'brackets add directions', 15)] },
    { test: (p, { sys, lvl }) => p > sysGrowth(sys)[lvl - 1]! && p <= SYS[sys].n, hint: () => [note([-4, -3.95], 'some brackets add nothing', 15)] },
    { test: (p, { sys }) => p > SYS[sys].n, hint: () => [note([-4, -3.95], 'rank ≤ number of states', 15)] },
  ],
}));

// ═════════════ 21. brackets climb the filtration ═════════════
type Tree = number | [Tree, Tree];
const treeStr = (t: Tree): string => (typeof t === 'number' ? `g${SUBS[t]}` : `[${treeStr(t[0])}, ${treeStr(t[1])}]`);
const leaves = (t: Tree): number => (typeof t === 'number' ? 1 : leaves(t[0]) + leaves(t[1]));
const depth = (t: Tree): number => (typeof t === 'number' ? 0 : 1 + Math.max(depth(t[0]), depth(t[1])));
/** Sign-free canonical form: [a, b] and [b, a] = −[a, b] print the same, so equal canons mean a zero bracket. */
const canon = (u: Tree): string => { if (typeof u === 'number') return `g${u}`; const a = canon(u[0]), b = canon(u[1]); return a < b ? `[${a},${b}]` : `[${b},${a}]`; };
function randTree(r: Rng, L: number, gens: number): Tree {
  for (let t = 0; t < 40; t++) {
    const tr = (k: number): Tree => { if (k === 1) return r.int(1, gens); const a = r.int(1, k - 1); return [tr(a), tr(k - a)]; };
    const x = tr(L), ok = (u: Tree): boolean => typeof u === 'number' || (canon(u[0]) !== canon(u[1]) && ok(u[0]) && ok(u[1]));
    if (ok(x)) return x;
  }
  return L === 1 ? 1 : [1, randTree(r, L - 1, gens) as Tree] as Tree;
}
/** Lay out a bracket tree: leaves on y = 0, spaced 1.3; returns segments, leaf labels and node dots. */
function treeEls(t: Tree, x0: number, role: Role = 'given', sp = 1.3, lh = 0.9, fs = 20): { els: El2[]; leafPts: V2[] } {
  const els: El2[] = [], leafPts: V2[] = []; let next = 0;
  const walk = (u: Tree): V2 => {
    if (typeof u === 'number') { const p: V2 = [x0 + next * sp, 0]; next++; leafPts.push(p); els.push(txt([p[0], p[1] - 0.45], `g${SUBS[u]}`, role, fs), pt(p, role, undefined, 4)); return p; }
    const a = walk(u[0]), b = walk(u[1]), p: V2 = [(a[0] + b[0]) / 2, Math.max(a[1], b[1]) + lh];
    els.push(seg(p, a, role, 2), seg(p, b, role, 2), pt(p, 'accent', undefined, 6));
    return p;
  };
  walk(t);
  return { els, leafPts };
}
P.push(defineProbe<{ tr: Tree }, number>({
  id: 'nonholonomic.filtration-bracket-inclusion/tree-level', concept: 'nonholonomic.filtration-bracket-inclusion', pattern: 'count',
  prompt: 'Lowest level Δⁱ sure to contain it?', difficulty: 2,
  generate: (r) => ({ tr: randTree(r, r.int(3, 6), 2) }),
  scene: ({ tr }) => {
    const L = leaves(tr), { els } = treeEls(tr, -((L - 1) * 1.3) / 2);
    return scene2([-5, -1.4, 5, 6.2], ...els, txt([0, 5.6], treeStr(tr), 'given', 22), txt([0, -1.1], 'dot = bracket', 'fixed', 14));
  },
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ tr }) => leaves(tr),
  reveal: ({ tr }) => [truthText([3.6, 4.6], `in Δ${SUPS[leaves(tr)]}`, 22)],
  hints: ({ tr }) => {
    const L = leaves(tr), { leafPts } = treeEls(tr, -((L - 1) * 1.3) / 2);
    return [
      [...leafPts.map((p) => ring([p[0], p[1] - 0.25], 0.45))],
      [note([-3.6, 4.6], "count the g's", 15)],
      [note([-3.6, 4.0], `between ${L - 1} and ${L + 1}`, 15)],
      [...leafPts.slice(0, 2).map((p, k) => note([p[0], p[1] - 1.0], String(k + 1), 16))],
    ];
  },
  misconceptions: [
    { test: (p, { tr }) => p === depth(tr) && depth(tr) !== leaves(tr), hint: () => [note([0, 4.8], "count g's, not nesting depth", 15)] },
    { test: (p, { tr }) => p === leaves(tr) - 1, hint: () => [note([0, 4.8], "count g's, not brackets", 15)] },
  ],
}));

const RING_S = 0.62;
interface RingI { i: number; j: number; A: Tree; B: Tree }
P.push(defineProbe<RingI, V2>({
  id: 'nonholonomic.filtration-bracket-inclusion/drop-in-ring', concept: 'nonholonomic.filtration-bracket-inclusion', pattern: 'place-point',
  prompt: 'Drop [A, B] into the smallest sure level.', difficulty: 3,
  generate: (r) => {
    const i = r.int(1, 3), j = r.int(1, Math.min(3, 6 - i)), A = randTree(r, i, 3);
    let B = randTree(r, j, 3);
    for (let t = 0; t < 30 && canon(B) === canon(A); t++) B = randTree(r, j, 3);
    if (canon(B) === canon(A) && typeof A === 'number') B = (A % 3) + 1;   // (trees: 30 equal draws in a row never happen)
    return { i, j, A, B };
  },
  scene: ({ i, j, A, B }) => {
    const pA = mulP(u2(205), (i - 0.5) * RING_S), pB = mulP(u2(335), (j - 0.5) * RING_S);
    return scene2([-6.5, -4.2, 6.5, 4.2],
      ...[6, 5, 4, 3, 2, 1].map((k) => circ([0, 0], k * RING_S, k % 2 ? 'fixed' : 'fixed', true)),
      ...[1, 2, 3, 4, 5, 6].map((k) => txt([0, k * RING_S - 0.24], `Δ${SUPS[k]}`, 'fixed', 12)),
      pt(pA, 'accent', 'A', 7), pt(pB, 'accent', 'B', 7),
      txt([-5.0, 3.2], `A = ${treeStr(A)}`, 'given', 17), txt([-5.0, 2.5], `A ∈ Δ${SUPS[i]}`, 'accent', 15),
      txt([5.0, 3.2], `B = ${treeStr(B)}`, 'given', 17), txt([5.0, 2.5], `B ∈ Δ${SUPS[j]}`, 'accent', 15));
  },
  widget: () => ({ k: 'point', start: [-5.5, -3.5], snap: 0.05 }),
  truth: ({ i, j }) => clP(mulP(u2(-45), (i + j - 0.5) * RING_S)),
  judge: (p, { i, j }) => { const k = Math.ceil(lenP(p) / RING_S); return { ok: k === i + j, err: Math.abs(k - (i + j)) }; },
  reveal: ({ i, j }) => [circ([0, 0], (i + j) * RING_S, 'truth', false, false, 3), truthPoint(mulP(u2(-45), (i + j - 0.5) * RING_S), `Δ${SUPS[i + j]}`)],
  hints: ({ i, j }) => [
    [ring(mulP(u2(205), (i - 0.5) * RING_S), 0.35), ring(mulP(u2(335), (j - 0.5) * RING_S), 0.35)],
    [note([0, -3.95], 'generator counts add', 15)],
    [circ([0, 0], Math.max(1, i + j - 1) * RING_S, 'hint', false, true), circ([0, 0], (i + j + 1) * RING_S, 'hint', false, true)],
    [note([4.8, -2.6], `${i} + ${j} = ?`, 18)],
  ],
  misconceptions: [
    { test: (p, { i, j }) => Math.ceil(lenP(p) / RING_S) === Math.max(i, j), hint: () => [note([0, -3.95], 'brackets climb levels', 15)] },
    { test: (p, { i, j }) => i * j !== i + j && Math.ceil(lenP(p) / RING_S) === i * j, hint: () => [note([0, -3.95], 'levels add, not multiply', 15)] },
  ],
}));

// Jacobi moves the inner pair outside one generator at a time: [[a, b], Z] = [a, [b, Z]] − [b, [a, Z]].
// Both terms keep every leaf, which is why [Δⁱ, Δʲ] lands in [Δ¹, Δⁱ⁺ʲ⁻¹] ⊂ Δⁱ⁺ʲ.
type JsCard = 'ab' | 'ba' | 'swap' | 'lostB' | 'lostA' | 'aa' | 'bb';
interface JsI { a: number; b: number; Z: Tree; cards: JsCard[] }
const jsTree = (c: JsCard, a: number, b: number, Z: Tree): Tree => {
  switch (c) {
    case 'ab': return [a, [b, Z]]; case 'ba': return [b, [a, Z]]; case 'swap': return [Z, [a, b]];
    case 'lostB': return [a, Z]; case 'lostA': return [b, Z]; case 'aa': return [a, [a, Z]]; default: return [b, [b, Z]];
  }
};
P.push(defineProbe<JsI, number[]>({
  id: 'nonholonomic.filtration-bracket-inclusion/jacobi-split', concept: 'nonholonomic.filtration-bracket-inclusion', pattern: 'pick-picture',
  prompt: 'Jacobi splits it into which two?', difficulty: 3,
  generate: (r) => {
    const [a, b] = r.shuffle([1, 2, 3]) as [number, number, number];
    const x = r.int(1, 3), y = r.pick([1, 2, 3].filter((k) => k !== x)), Z: Tree = r() < 0.5 ? [x, y] : [r.int(1, 3), [x, y]];
    const dis = r.shuffle(['swap', 'lostB', 'lostA', 'aa', 'bb'] as JsCard[]).slice(0, 2);
    return { a, b, Z, cards: r.shuffle(['ab', 'ba', ...dis] as JsCard[]) };
  },
  scene: ({ a, b, Z }) => {
    const T: Tree = [[a, b], Z], L = leaves(T), { els } = treeEls(T, -1.6 - ((L - 1) * 1.3) / 2);
    return scene2([-6, -1.6, 6, 5.6], ...els, txt([-1.6, 5.0], treeStr(T), 'given', 22), txt([-1.6, -1.25], 'dot = bracket', 'fixed', 14),
      txt([4.0, 3.9], 'a sum of two', 'given', 16), txt([4.0, 3.3], 'g outside each', 'given', 16));
  },
  widget: ({ a, b, Z, cards }) => { const ts = cards.map((c) => jsTree(c, a, b, Z)), top = Math.max(3.1, ...ts.map((t) => depth(t) * 0.85 + 0.5)); return { k: 'pick', options: ts.map((t) => treeCard(t, top, true)) }; },
  truth: ({ cards }) => cards.map((c, j) => (c === 'ab' || c === 'ba' ? j : -1)).filter((j) => j >= 0),
  reveal: ({ a, b, Z }) => {
    const L = leaves(Z) + 2, sb = (k: number) => `g${SUBS[k]}`;
    return [truthText([4.0, 1.7], `Z = ${treeStr(Z)}`, 15), truthText([4.0, 1.0], `[${sb(a)}, [${sb(b)}, Z]]`, 17), truthText([4.0, 0.3], `− [${sb(b)}, [${sb(a)}, Z]]`, 17), truthText([4.0, -0.5], `${L} leaves: Δ${SUPS[L]}`, 17)];
  },
  hints: ({ a, b, Z }) => {
    const T: Tree = [[a, b], Z], L = leaves(T), { leafPts } = treeEls(T, -1.6 - ((L - 1) * 1.3) / 2);
    return [
      [ring([(leafPts[0]![0] + leafPts[1]![0]) / 2, 0.45], 0.95)],
      [note([4.0, 2.5], 'move a g outside', 15)],
      [note([4.0, 1.9], `all ${L} leaves stay`, 15)],
      [note([-1.6, 4.35], '[[a, b], c] = [a, [b, c]] − …', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { cards }) => p.some((j) => cards[j] === 'swap'), hint: () => [note([4.0, -1.2], 'a swap is not a split', 15)] },
    { test: (p, { cards }) => p.some((j) => cards[j] === 'lostA' || cards[j] === 'lostB'), hint: () => [note([4.0, -1.2], 'every g must stay', 15)] },
    { test: (p, { cards }) => p.some((j) => cards[j] === 'aa' || cards[j] === 'bb'), hint: () => [note([4.0, -1.2], 'use each inner g once', 15)] },
  ],
}));

// ═════════════ 22. regular filtration ═════════════
interface CircI { a: number; b: number; r: number }
const sqStr = (v: string, c: number) => (c === 0 ? `${v}²` : `(${v} ${c > 0 ? '−' : '+'} ${Math.abs(c)})²`);
P.push(defineProbe<CircI, V2>({
  id: 'nonholonomic.regular-filtration/where-rank-drops', concept: 'nonholonomic.regular-filtration', pattern: 'place-point',
  prompt: 'Mark a point where Δ² loses rank.', difficulty: 3,
  generate: (r) => ({ a: r.int(-2, 2), b: r.int(-1, 1), r: r.pick([1.5, 2, 2.5]) }),
  scene: (i) => scene2([-5.5, -4, 5.5, 4.8], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    rect(-5.4, 3.0, 5.4, 4.7, 'fixed', true),
    txt([-2.6, 4.3], 'g₁ = (1, 0, 0)', 'given', 16), txt([2.6, 4.3], 'g₂ = (0, 1, f(x, y))', 'given', 16),
    txt([0, 3.45], `[g₁, g₂] = (0, 0, ${sqStr('x', i.a)} + ${sqStr('y', i.b)} − ${n(i.r * i.r)})`, 'accent', 17)),
  widget: () => ({ k: 'point', start: [-4.8, -3.4], snap: 0.1 }),
  truth: (i) => [i.a + i.r, i.b],
  judge: (p, i) => { const e = Math.abs(Math.hypot(p[0] - i.a, p[1] - i.b) - i.r); return { ok: e <= 0.25, err: e }; },
  reveal: (i) => [circ([i.a, i.b], i.r, 'truth', false, false, 3), truthText([i.a, i.b + i.r + 0.35], 'rank 2 here', 15)],
  hints: (i) => [
    [box([0, 3.45], 9.6, 0.65)],
    [note([0, -3.6], 'third entry = 0', 15)],
    [ring([i.a, i.b], 0.35), note([i.a, i.b - 0.6], `(${i.a}, ${i.b})`, 14)],
    [note([i.a, i.b + 0.6], `distance² = ${n(i.r * i.r)}`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.hypot(p[0] - i.a, p[1] - i.b) < 0.4, hint: () => [note([0, -3.6], 'the zero set is a circle', 15)] },
    { test: (p, i) => Math.abs(Math.hypot(p[0] - i.a, p[1] - i.b) - i.r * i.r) < 0.3, hint: (i) => [note([0, -3.6], `radius is √${n(i.r * i.r)}`, 15)] },
  ],
}));

/** Rank bars: level k at x = x0 + k·w, height rank·hs. */
const rankBars = (ranks: readonly (number | null)[], x0: number, hs: number, role: Role = 'given', w = 1.2, y0 = 0): El2[] =>
  ranks.flatMap((r, k): El2[] => (r === null ? [] : [{ k: 'bar', x: x0 + k * w, h: r * hs, w: w * 0.7, role, ...(y0 ? { y0 } : {}) }, txt([x0 + k * w, y0 + r * hs + 0.3], String(r), role, 15)]));
const levelLabels = (count: number, x0: number, w = 1.2): El2[] => Array.from({ length: count }, (_, k) => txt([x0 + k * w, -0.4], `Δ${SUPS[k + 1]}`, 'fixed', 14));
interface MaxI { nn: number; m: number }
P.push(defineProbe<MaxI, number>({
  id: 'nonholonomic.regular-filtration/most-levels', concept: 'nonholonomic.regular-filtration', pattern: 'count',
  prompt: 'Most levels before the ranks stop growing?', difficulty: 3,
  generate: (r) => { const m = r.pick([2, 3]); return { nn: r.int(m + 1, 7), m }; },
  scene: (i) => scene2([-1.2, -1.2, 10.2, 4.8],
    seg([-0.6, i.nn * 0.5], [9.8, i.nn * 0.5], 'accent', 2, true), txt([9.2, i.nn * 0.5 + 0.3], `n = ${i.nn}`, 'accent', 15),
    ...rankBars([i.m], 0, 0.5), ...levelLabels(8, 0),
    txt([5.5, -0.95], `regular, ${i.m} inputs`, 'given', 15)),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: (i) => i.nn - i.m + 1,
  live: (i, p) => rankBars(Array.from({ length: p }, (_, k) => (k === 0 ? null : Math.min(i.m + k, i.nn + 1))), 0, 0.5, 'pred'),
  reveal: (i) => rankBars(Array.from({ length: i.nn - i.m + 1 }, (_, k) => (k === 0 ? null : i.m + k)), 0, 0.5, 'truth'),
  hints: (i) => [
    [ring([0, i.m * 0.25], 0.6)],
    [note([5.5, 3.9], 'each step adds ≥ 1', 15)],
    [note([5.5, 3.3], 'slowest: +1 each', 15)],
    [{ k: 'bar', x: 1.2, h: (i.m + 1) * 0.5, w: 0.84, role: 'hint' }, note([1.2, (i.m + 1) * 0.5 + 0.3], String(i.m + 1), 15)],
  ],
  misconceptions: [
    { test: (p, i) => p === i.nn - i.m, hint: () => [note([5.5, 4.5], 'count Δ¹ as a level', 15)] },
    { test: (p, i) => p === i.nn, hint: (i) => [note([5.5, 4.5], `Δ¹ already has ${i.m}`, 15)] },
  ],
}));

// ═════════════ 23. a stalled filtration stops ═════════════
/** Most new directions each level can add for m fields (levels 2, 3, 4, …): one field never grows, two add
 *  1, 2, 3 (Hall basis), three add at most 3 a level here (the free bound 3, 8, … is larger). */
const STEP_CAP: Record<number, number[]> = { 1: [0, 0, 0, 0], 2: [1, 2, 3, 3], 3: [3, 3, 3, 3] };
/** Strictly growing ranks of Δ¹ … from m fields, `grow` levels of growth, each step within the cap, never above maxRank. */
function growRanks(r: Rng, m: number, grow: number, maxRank: number): number[] {
  const ranks = [m];
  for (let k = 0; k < grow; k++) {
    const last = ranks[ranks.length - 1]!, cap = Math.min(STEP_CAP[m]![k] ?? 3, maxRank - last);
    if (cap < 1) break;
    ranks.push(last + r.int(1, cap));
  }
  return ranks;
}
interface StallI { ranks: number[]; ask: number }
P.push(defineProbe<StallI, number>({
  id: 'nonholonomic.filtration-stalls/rank-after-stall', concept: 'nonholonomic.filtration-stalls', pattern: 'set-value',
  prompt: 'What rank does the later level have?', difficulty: 2,
  promptFor: ({ ask }) => `What is the rank of Δ${SUPS[ask]}?`,
  generate: (r) => {
    const m = r.pick([1, 2, 2, 3]), ranks = growRanks(r, m, m === 1 ? 0 : r.int(1, 3), 8);
    ranks.push(ranks[ranks.length - 1]!);
    return { ranks, ask: ranks.length + r.int(1, 2) };
  },
  scene: ({ ranks, ask }) => scene2([-1, -1.5, 8.6, 6.0],
    ...rankBars(ranks, 0, 0.5), ...levelLabels(ask, 0),
    txt([(ask - 1) * 1.2, -0.95], '?', 'accent', 20), txt([1.6, 5.6], 'regular filtration', 'given', 16)),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ ranks }) => ranks[ranks.length - 1]!,
  live: ({ ask }, p) => (p > 0 ? [{ k: 'bar', x: (ask - 1) * 1.2, h: p * 0.5, w: 0.84, role: 'pred' }] : []),
  reveal: ({ ranks, ask }) => {
    const L = ranks.length, top = ranks[L - 1]!;
    return [...Array.from({ length: ask - L }, (_, j): El2 => ({ k: 'bar', x: (L + j) * 1.2, h: top * 0.5, w: 0.84, role: 'truth' })),
      seg([(L - 2) * 1.2, top * 0.5 + 0.05], [(ask - 1) * 1.2 + 0.42, top * 0.5 + 0.05], 'truth', 2, true),
      truthText([(ask - 1) * 1.2, top * 0.5 + 0.35], String(top), 18), truthText([(L - 0.5) * 1.2, top * 0.5 + 0.75], 'stays', 15)];
  },
  hints: ({ ranks }) => {
    const L = ranks.length;
    return [
      [ring([(L - 1.5) * 1.2, ranks[L - 1]! * 0.5], 1.0)],
      [note([1.6, 5.0], 'equal ranks: stall', 15)],
      [note([5.2, 5.6], 'involutive from here', 15)],
      [note([5.2, 5.0], `Δ${SUPS[L]} = Δ${SUPS[L - 1]}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ranks }) => p > ranks[ranks.length - 1]!, hint: () => [note([6.8, 4.4], 'a stall is permanent', 15)] },
    { test: (p, { ranks }) => p < ranks[ranks.length - 1]!, hint: () => [note([6.8, 4.4], 'ranks never drop', 15)] },
  ],
}));

const seqOk = (s: number[]) => { let stalled = false; for (let k = 1; k < s.length; k++) { if (s[k]! < s[k - 1]!) return false; if (stalled && s[k]! > s[k - 1]!) return false; if (s[k] === s[k - 1]) stalled = true; } return true; };
const SEQ_POOL = [[2, 3, 4, 4], [2, 3, 5, 5], [3, 3, 3], [3, 5, 5], [2, 3, 4, 5], [1, 1, 1], [2, 2, 3], [2, 3, 3, 4], [2, 3, 2], [3, 4, 3, 3], [2, 2, 2, 3], [3, 4, 4, 5]];
/** Why a valid sequence might be missed, from its shape. */
const seqWhy = (s: number[]) => {
  if (s.every((x) => x === s[0])) return 'a stall can start early';
  if (s.some((x, k) => k > 0 && x - s[k - 1]! >= 2)) return 'jumps of two are fine';
  if (s[s.length - 1] === s[s.length - 2]) return 'stalls may come late';
  return 'steady growth is fine';
};
P.push(defineProbe<{ seqs: number[][] }, number[]>({
  id: 'nonholonomic.filtration-stalls/possible-sequences', concept: 'nonholonomic.filtration-stalls', pattern: 'pick-picture',
  prompt: 'Pick every possible rank sequence.', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 60; t++) {
      const seqs = r.shuffle(SEQ_POOL.map((s) => [...s])).slice(0, 4), k = seqs.filter(seqOk).length;
      if (k >= 1 && k <= 3) return { seqs };
    }
    return { seqs: [[2, 3, 4, 4], [2, 2, 3], [2, 3, 2], [3, 3, 3]] };
  },
  scene: () => scene2([-5, -2.6, 5, 2.6],
    txt([0, 1.9], 'ranks of Δ¹, Δ², Δ³, …', 'given', 22), txt([0, 1.1], 'regular filtration', 'given', 18),
    ...rankBars([2, 3, 3], -1.2, 0.35, 'fixed', 1.2, -1.9), txt([-3.3, -1.5], 'example bars', 'fixed', 13)),
  widget: ({ seqs }) => ({ k: 'pick', options: seqs.map((s) => scene2([-0.8, -1.2, 4.6, 2.6], ...rankBars(s, 0, 0.35, 'accent', 1.2), txt([1.9, -0.75], s.join(', '), 'given', 17))) }),
  truth: ({ seqs }) => seqs.map((s, j) => (seqOk(s) ? j : -1)).filter((j) => j >= 0),
  reveal: () => [truthText([0, 0.35], 'equal stays equal', 18)],
  hints: () => [
    [box([0, 1.9], 6.4, 0.8)],
    [note([-3.2, -0.5], 'never decreases', 15)],
    [note([-3.2, 0.1], 'a stall is final', 15)],
    [{ k: 'bar', x: 2.4, h: 3 * 0.35, w: 0.84, y0: -1.9, role: 'hint', dash: true }, note([2.4, -1.9 + 3 * 0.35 + 0.3], 'must stay 3', 13),
      { k: 'bar', x: 3.6, h: 4 * 0.35, w: 0.84, y0: -1.9, role: 'fixed', dash: true }, ...xMark([3.6, -1.9 + 0.7], 0.35).map((e) => ({ ...e, role: 'hint' as Role }))],
  ],
  misconceptions: [
    { test: (p, { seqs }) => p.some((j) => !seqOk(seqs[j]!)), hint: () => [note([0, -2.4], 'a stall never resumes', 15)] },
    { test: (p, { seqs }) => seqs.some((s, j) => seqOk(s) && !p.includes(j)), hint: ({ seqs }) => [note([0, -2.4], seqWhy(seqs.find((s) => seqOk(s))!), 15)] },
  ],
}));

// ═════════════ 24. degree of nonholonomy κ ═════════════
P.push(defineProbe<{ ranks: number[] }, number>({
  id: 'nonholonomic.degree-of-nonholonomy/kappa-from-ranks', concept: 'nonholonomic.degree-of-nonholonomy', pattern: 'count',
  prompt: 'What is κ for these ranks?', difficulty: 2,
  generate: (r) => {
    const ranks = growRanks(r, r.pick([2, 3]), r.int(1, 3), 7), top = ranks[ranks.length - 1]!, extra = r.int(1, 2);
    for (let k = 0; k <= extra; k++) ranks.push(top);
    return { ranks };
  },
  scene: ({ ranks }) => scene2([-1, -1.3, 8.6, 6.4],
    ...rankBars(ranks, 0, 0.45), ...levelLabels(ranks.length, 0),
    txt([2.0, 6.0], 'κ: first i with', 'given', 15), txt([2.0, 5.4], 'rank Δⁱ = rank Δⁱ⁺¹', 'given', 15)),
  widget: () => ({ k: 'count', max: 8, start: 0 }),
  truth: ({ ranks }) => kappaOf(ranks),
  live: ({ ranks }, p) => (p >= 1 && p <= ranks.length ? [{ k: 'bar', x: (p - 1) * 1.2, h: ranks[p - 1]! * 0.45, w: 0.84, role: 'pred' }] : []),
  reveal: ({ ranks }) => { const k = kappaOf(ranks); return [{ k: 'bar', x: (k - 1) * 1.2, h: ranks[k - 1]! * 0.45, w: 0.84, role: 'truth' }, truthText([(k - 1) * 1.2, -0.9], `κ = ${k}`, 18)]; },
  hints: ({ ranks }) => {
    const k = kappaOf(ranks);
    return [
      [ring([(k - 0.5) * 1.2, ranks[k - 1]! * 0.45 + 0.3], 1.0)],
      [note([6.0, 6.0], 'find equal neighbours', 15)],
      [note([6.0, 5.4], 'first equal pair', 15)],
      [note([6.0, 4.8], `rank Δ${SUPS[k]} = ${ranks[k - 1]}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ranks }) => p === ranks.length - 1 && p !== kappaOf(ranks), hint: () => [note([2.0, 4.6], 'first equal pair, not last', 15)] },
    { test: (p, { ranks }) => p === kappaOf(ranks) + 1, hint: () => [note([2.0, 4.6], 'κ: the level before', 15)] },
    { test: (p, { ranks }) => p === ranks[ranks.length - 1] && p !== kappaOf(ranks), hint: () => [note([2.0, 4.6], 'κ counts levels, not rank', 15)] },
  ],
}));

const DEEP: SysKey[] = ['car', 'disk', 'hop', 'uni', 'puck'];
P.push(defineProbe<{ cards: SysKey[]; deep: boolean }, number>({
  id: 'nonholonomic.degree-of-nonholonomy/deepest-brackets', concept: 'nonholonomic.degree-of-nonholonomy', pattern: 'pick-picture',
  prompt: 'Which system needs the deepest brackets?', difficulty: 3,
  promptFor: ({ deep }) => (deep ? 'Which system needs the deepest brackets?' : 'Which system needs the shallowest brackets?'),
  generate: (r) => {
    const deep = r() < 0.65;
    for (let t = 0; t < 60; t++) {
      const cards = r.shuffle([...DEEP]).slice(0, r.pick([3, 4])), ks = cards.map((k) => kappaOf(sysGrowth(k))), best = deep ? Math.max(...ks) : Math.min(...ks);
      if (ks.filter((k) => k === best).length === 1) return { cards, deep };
    }
    return { cards: ['car', 'hop', 'puck'], deep };
  },
  scene: () => scene2([-5, -2.6, 5, 2.6],
    txt([0, 1.6], 'κ: levels until stall', 'given', 20), txt([0, 0.5], 'bigger κ: longer loops', 'accent', 18),
    txt([0, -0.8], 'all with 2 inputs', 'fixed', 15)),
  widget: ({ cards }) => ({ k: 'choice', options: cards.map((k) => scene2([-1.9, -2.7, 1.9, 2.4], txt([0, 2.0], SYS[k].q, 'given', 15), ...sysIcon(k, [0, 0.2]),
    txt([0, -1.75], SYS[k].name, 'given', 15), txt([0, -2.35], sysGrowth(k)[3]! === SYS[k].n ? 'fills all' : 'stuck at 2', 'accent', 13))) }),
  truth: ({ cards, deep }) => { const ks = cards.map((k) => kappaOf(sysGrowth(k))); return ks.indexOf(deep ? Math.max(...ks) : Math.min(...ks)); },
  reveal: ({ cards }) => cards.map((k, j) => truthText([-3.6 + j * 2.4, -1.9], `${SYS[k].name} κ = ${kappaOf(sysGrowth(k))}`, 14)),
  hints: () => [
    [box([0, 1.6], 7.6, 0.8)],
    [note([-3, -1.6], 'count the states', 14)],
    [note([3, -1.6], 'each level: +1', 14)],
    [note([0, -2.2], '4 states: [g, [g, g]]', 14)],
  ],
  misconceptions: [
    { test: (p, { cards }) => cards[p] === 'puck', hint: () => [note([0, 2.3], 'the puck never needs brackets', 15)] },
    { test: (p, { cards, deep }) => deep && (cards[p] === 'hop' || cards[p] === 'uni'), hint: () => [note([0, 2.3], 'three states: one bracket', 15)] },
  ],
}));
