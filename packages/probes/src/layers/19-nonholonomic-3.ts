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
const degS = (x: number) => `${x < 0 ? '−' : '+'}${Math.abs(Math.round(x))}°`;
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
const carTop = (x: number, y: number, th: number, phi: number, l: number, role: Role = 'given', w = 0.45): El2[] => {
  const o: V2 = [x, y], h = ur(th), s = perpP(h), at = (a: number, b: number): V2 => addP(o, addP(mulP(h, a), mulP(s, b)));
  const wheel = (c: V2, dir: V2): El2 => seg(addP(c, mulP(dir, -0.26)), addP(c, mulP(dir, 0.26)), role, 6);
  const fd = ur(th + phi);
  return [
    poly([at(-0.35, -w - 0.12), at(l + 0.35, -w - 0.12), at(l + 0.35, w + 0.12), at(-0.35, w + 0.12)], role === 'given' ? 'fixed' : role, true, 1.5, true),
    seg(at(0, -w), at(0, w), role, 2), seg(at(l, -w), at(l, w), role, 2), seg(at(0, 0), at(l, 0), role, 1.5),
    wheel(at(0, -w), h), wheel(at(0, w), h), wheel(at(l, -w), fd), wheel(at(l, w), fd),
    pt(o, role, undefined, 4),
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
interface Sys { name: string; n: number; q: string; g: [string, string]; gs: Fld[]; q0: Q; br: string }
const SYS: Record<SysKey, Sys> = {
  uni: { name: 'unicycle', n: 3, q: '(x, y, θ)', g: ['(cos θ, sin θ, 0)', '(0, 0, 1)'], gs: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), 0], () => [0, 0, 1]], q0: [0.3, -0.2, 0.7], br: '(sin θ, −cos θ, 0)' },
  disk: { name: 'rolling disk', n: 4, q: '(x, y, θ, φ)', g: ['(cos θ, sin θ, 0, 1)', '(0, 0, 1, 0)'], gs: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), 0, 1], () => [0, 0, 1, 0]], q0: [0.2, 0.1, 0.6, 0.4], br: '(sin θ, −cos θ, 0, 0)' },
  car: { name: 'kinematic car', n: 4, q: '(x, y, θ, φ)', g: ['(cos θ, sin θ, tan φ, 0)', '(0, 0, 0, 1)'], gs: [(q) => [Math.cos(q[2]!), Math.sin(q[2]!), Math.tan(q[3]!), 0], () => [0, 0, 0, 1]], q0: [0.2, 0.1, 0.6, 0.3], br: '(0, 0, −sec²φ, 0)' },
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
      txt([1.5, 2.4], `q = ${S.q}`, 'given', 20),
      txt([1.5, 1.0], `g₁ = ${S.g[0]}`, 'given', 22), txt([1.5, -0.2], `g₂ = ${S.g[1]}`, 'given', 22),
      txt([1.5, -1.7], 'q̇ = g₁u₁ + g₂u₂', 'accent', 20));
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ sys }) => sysGrowth(sys)[3]!,
  reveal: ({ sys }) => { const r = sysGrowth(sys); return [truthText([1.5, -2.7], `dim = ${r[3]} of ${SYS[sys].n}`, 20)]; },
  hints: ({ sys }) => {
    const S = SYS[sys];
    return [
      [box([1.5, 0.4], 7.2, 2.4)],
      [note([-4, 2.5], 'brackets add more')],
      [note([1.5, -2.7], `between 2 and ${S.n}`)],
      [note([1.5, -2.7], `[g₁, g₂] = ${S.br}`, 17)],
    ];
  },
  misconceptions: [
    { test: (p, { sys }) => p === 2 && sysGrowth(sys)[3]! > 2, hint: () => [note([-4, -2.9], 'brackets add new directions', 15)] },
    { test: (p, { sys }) => p === SYS[sys].n && sysGrowth(sys)[3]! < p, hint: () => [note([-4, -2.9], 'some brackets add nothing', 15)] },
    { test: (p, { sys }) => p > SYS[sys].n, hint: () => [note([-4, -2.9], 'at most n directions', 15)] },
  ],
}));

const BR_POOL: { s: string; uses: number[] }[] = [
  { s: '[g₁, g₂]', uses: [1, 2] }, { s: '[g₁, [g₁, g₂]]', uses: [1, 2] }, { s: '[g₂, [g₁, g₂]]', uses: [1, 2] },
  { s: '[[g₁, g₂], [g₁, [g₁, g₂]]]', uses: [1, 2] }, { s: 'g₁ − [g₂, g₁]', uses: [1, 2] },
  { s: '[g₁, g₃]', uses: [1, 3] }, { s: '[g₂, g₃]', uses: [2, 3] }, { s: 'g₃', uses: [3] }, { s: '[g₃, [g₁, g₂]]', uses: [1, 2, 3] },
  { s: '[g₂, [g₂, g₃]]', uses: [2, 3] }, { s: '[g₁, [g₁, g₃]]', uses: [1, 3] }, { s: '[g₁, [g₂, [g₁, g₂]]]', uses: [1, 2] },
];
const SUBS = '₀₁₂₃';
/** Rename generators so the two inputs are ins and the outsider takes the remaining index. */
const swapSyms = (s: string, ins: [number, number]) => {
  const o = [1, 2, 3].find((k) => !ins.includes(k))!, m: Record<string, string> = { '₁': SUBS[ins[0]]!, '₂': SUBS[ins[1]]!, '₃': SUBS[o]! };
  return s.replace(/[₁₂₃]/g, (c) => m[c]!);
};
P.push(defineProbe<{ ins: [number, number]; cards: number[] }, number[]>({
  id: 'nonholonomic.controllability-lie-algebra/pick-members', concept: 'nonholonomic.controllability-lie-algebra', pattern: 'pick-picture',
  prompt: 'Pick every field in the controllability algebra.', difficulty: 2,
  generate: (r) => {
    const ins = r.pick([[1, 2], [1, 3], [2, 3]] as [number, number][]);
    for (let t = 0; t < 40; t++) {
      const cards = r.shuffle(BR_POOL.map((_, k) => k)).slice(0, 4);
      const inn = cards.filter((k) => !BR_POOL[k]!.uses.includes(3)).length;
      if (inn >= 1 && inn <= 3) return { ins, cards };
    }
    return { ins, cards: [0, 5, 1, 7] };
  },
  scene: ({ ins }) => {
    const o = [1, 2, 3].find((k) => !ins.includes(k))!, sub = (k: number) => '₀₁₂₃'[k]!;
    return scene2([-6, -3, 6, 3],
      txt([0, 2.2], `q̇ = g${sub(ins[0])}u₁ + g${sub(ins[1])}u₂`, 'given', 28),
      pt([-2.5, -1.2], 'given', undefined, 6),
      arr([-2.5, -1.2], [-0.6, -0.6], 'accent', `g${sub(ins[0])}`), arr([-2.5, -1.2], [-2.0, 0.6], 'accent', `g${sub(ins[1])}`),
      arr([-2.5, -1.2], [-4.3, -2.0], 'fixed', `g${sub(o)}`, 2),
      txt([3, -0.4], `inputs: g${sub(ins[0])}, g${sub(ins[1])}`, 'given', 18), txt([3, -1.3], `g${sub(o)}: not input`, 'fixed', 16));
  },
  widget: ({ ins, cards }) => ({ k: 'pick', options: cards.map((k) => textCard(swapSyms(BR_POOL[k]!.s, ins), 22)) }),
  truth: ({ cards }) => cards.map((k, j) => (BR_POOL[k]!.uses.includes(3) ? -1 : j)).filter((j) => j >= 0),
  reveal: ({ ins }) => [truthText([0, -2.5], `only g${'₀₁₂₃'[ins[0]]}, g${'₀₁₂₃'[ins[1]]} inside`, 20)],
  hints: ({ ins }) => {
    const o = [1, 2, 3].find((k) => !ins.includes(k))!;
    return [
      [box([0, 2.2], 7.5, 1.0)],
      [note([0, 1.2], 'inputs only')],
      [note([-3.4, -2.6], `g${'₀₁₂₃'[o]} never allowed`)],
      [note([3, -2.3], 'any nesting counts')],
    ];
  },
  misconceptions: [
    { test: (p, { cards }) => p.some((j) => BR_POOL[cards[j]!]!.uses.includes(3)), hint: ({ ins }) => [note([0, -2.6], `g${'₀₁₂₃'[[1, 2, 3].find((k) => !ins.includes(k))!]} is not an input`)] },
    { test: (p, { cards }) => cards.some((k, j) => !BR_POOL[k]!.uses.includes(3) && !p.includes(j)), hint: () => [note([0, -2.6], 'deep brackets count too')] },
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
    return [...run.segs.map(([p, q]) => arr(p, q, 'truth', undefined, 2.5)), truthPoint([run.end.x, run.end.y], 'end'), ...robot(run.end, 'truth', 0.8)];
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
const NET_CARDS = [1, 2, -1, 0] as const;          // multiples of the old net move
const NET_CAP = ['same', 'double', 'reversed', 'none'];
P.push(defineProbe<{ th: number; a: number; v: Variant; order: number[] }, number>({
  id: 'nonholonomic.bracket-input-sequence/reorder-steps', concept: 'nonholonomic.bracket-input-sequence', pattern: 'pick-picture',
  prompt: 'Which net move does the new loop make?', difficulty: 3,
  generate: (r) => ({ th: r.pick([0, 45, 90, 135, -45, -90]), a: r.pick([45, 60]), v: r.pick(['cyclic', 'swapFirst', 'swapMid', 'double'] as Variant[]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ th, a, v }) => {
    const old = LOOPS[0]!(1, a), neu = VAR_STEPS[v](1, a), o: V2 = [-1.5, -1.8];
    const e = runSteps({ t: th * D, x: o[0], y: o[1] }, old).end;
    return scene2([-5.2, -3.8, 5.2, 3.6],
      txt([-4.6, 2.9], 'old', 'given', 15), ...tiles(-3.95, 2.9, old.map(stepLabel), 1.95, 'given', 14),
      txt([-4.6, 2.0], 'new', 'accent', 15), ...tiles(-3.95, 2.0, neu.map(stepLabel), 1.95, 'accent', 14),
      ...robot({ t: th * D, x: o[0], y: o[1] }, 'given', 0.9),
      arr(o, addP(o, mulP(subP([e.x, e.y], o), 1.6)), 'given', 'old net', 3));
  },
  widget: ({ th, a, order }) => {
    const e = runSteps({ t: th * D, x: 0, y: 0 }, LOOPS[0]!(1, a)).end, v: V2 = mulP(unitP([e.x, e.y]), 1.1);
    return { k: 'choice', options: order.map((k) => { const m = NET_CARDS[k]!; return scene2([-2.6, -2.6, 2.6, 2.6], ...robot({ t: th * D, x: 0, y: 0 }, 'given', 0.8),
      m === 0 ? circ([0, 0], 0.7, 'accent', false, true) : arr([0, 0], mulP(v, m), 'accent', undefined, 3.5), txt([0, -2.2], NET_CAP[k]!, 'fixed', 15)); }) };
  },
  truth: ({ th, a, v, order }) => {
    const o = runSteps({ t: th * D, x: 0, y: 0 }, LOOPS[0]!(1, a)).end, w = runSteps({ t: th * D, x: 0, y: 0 }, VAR_STEPS[v](1, a)).end;
    const ov: V2 = [o.x, o.y], wv: V2 = [w.x, w.y];
    const m = NET_CARDS.findIndex((k) => lenP(subP(wv, mulP(ov, k))) < 1e-6);
    return order.indexOf(m);
  },
  reveal: ({ th, a, v }) => {
    const o: V2 = [-1.5, -1.8], run = runSteps({ t: th * D, x: o[0], y: o[1] }, VAR_STEPS[v](1, a));
    return [...run.segs.map(([p, q]) => arr(p, q, 'truth', undefined, 2.5)), truthPoint([run.end.x, run.end.y], 'new end')];
  },
  hints: ({ th, a, v }) => {
    const o: V2 = [-1.5, -1.8], st = VAR_STEPS[v](1, a), run = runSteps({ t: th * D, x: o[0], y: o[1] }, st.slice(0, 2));
    return [
      [box([0.15, 2.0], 8.3, 0.8)],
      [note([2.6, -0.4], 'spot undo pairs', 15)],
      [note([2.6, -1.2], 'order sets sign', 15)],
      [...run.segs.map(([p, q]) => arr(p, q, 'hint', undefined, 2.5)), ...robot(run.end, 'hint', 0.7), note([2.6, -2.0], 'new steps 1–2', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.v === 'swapFirst' && NET_CARDS[i.order[p]!] === 1, hint: () => [note([2.4, -3.2], 'swapping flips the bracket', 15)] },
    { test: (p, i) => i.v === 'swapMid' && NET_CARDS[i.order[p]!] !== 0, hint: () => [note([2.4, -3.2], 'drive, undo: nothing left', 15)] },
    { test: (p, i) => i.v === 'double' && NET_CARDS[i.order[p]!] === 1, hint: () => [note([2.4, -3.2], 'longer drives, bigger drift', 15)] },
    { test: (p, i) => i.v === 'cyclic' && NET_CARDS[i.order[p]!] !== 1, hint: () => [note([2.4, -3.2], 'same loop, later start', 15)] },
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
  reveal: ({ kind }) => [{ k: 'text3', at: [0, 0, -1.3], text: kind === 'out' ? 'rank 3: open set' : 'rank 2: a sheet', role: 'truth', size: 18 }],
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
const lnEnds = (l: Ln): [V2, V2] => (l.kind === 'x' ? [[l.c, -4], [l.c, 4]] : l.kind === 'y' ? [[-5, l.c], [5, l.c]] : [[-4 + l.c, -4], [4 + l.c, 4]]);
const lnShift = (l: Ln, k: number): Ln => ({ kind: l.kind, c: l.c + (l.kind === 'd' ? 2 * k : k) });
P.push(defineProbe<{ l: Ln }, V2>({
  id: 'nonholonomic.rank-condition/find-rank-drop', concept: 'nonholonomic.rank-condition', pattern: 'place-point',
  prompt: 'Mark a point where the rank drops.', difficulty: 3,
  generate: (r) => { const kind = r.pick(['x', 'y', 'd'] as const); return { l: { kind, c: kind === 'd' ? r.pick([-2, -1, 0, 1, 2]) : r.pick([-3, -2, -1, 1, 2, 3]) } }; },
  scene: ({ l }) => scene2([-5, -4, 5, 4.6], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    rect(-4.9, 3.0, 4.9, 4.5, 'fixed', true),
    txt([-2.4, 4.05], 'g₁ = (cos θ, sin θ, 0)', 'given', 17), txt([2.6, 4.05], `g₂ = (0, 0, ${lnStr(l)})`, 'accent', 17),
    txt([0, 3.35], 'test [g₁  g₂  [g₁, g₂]]', 'given', 15),
    ...robot({ t: 0.6, x: -3.6, y: -3.1 }, 'given', 0.8)),
  widget: () => ({ k: 'point', start: [4.4, -3.6], snap: 0.1 }),
  truth: ({ l }) => lnFoot(l),
  judge: (p, { l }) => { const e = lnDist(l, p); return { ok: e <= 0.3, err: e }; },
  reveal: ({ l }) => { const [a, b] = lnEnds(l); return [seg(a, b, 'truth', 4), truthText(addP(lnFoot(l), [0.9, 0.5]), 'rank 2', 16)]; },
  hints: ({ l }) => {
    const curls: El2[] = [];
    for (const p of [[-3, -1], [-1, 1], [1, -1], [3, 1], [-3, 2], [3, -2], [0, 0]] as V2[]) {
      const k = lnK(l, p), r = Math.min(0.45, 0.12 * Math.abs(k));
      if (r > 0.04) curls.push(...curl(p, r, 0.3, k > 0 ? 2.4 : -1.8, 'hint', undefined, 2));
    }
    const [a1, b1] = lnEnds(lnShift(l, 1)), [a2, b2] = lnEnds(lnShift(l, -1));
    return [
      [box([2.6, 4.05], 4.4, 0.6)],
      [note([0, -3.6], 'where no turning?', 15)],
      curls.length ? curls : [note([0, 2.4], 'turn rate fades', 15)],
      [seg(a1, b1, 'hint', 1.5, true), seg(a2, b2, 'hint', 1.5, true), note(addP(lnFoot(lnShift(l, 1)), [0.5, 0.35]), 'rate 1', 13), note(addP(lnFoot(lnShift(l, -1)), [0.5, 0.35]), 'rate −1', 13)],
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
P.push(defineProbe<{ a1: number; s: number; order: number[] }, number>({
  id: 'nonholonomic.interior-nonempty/two-stage-set', concept: 'nonholonomic.interior-nonempty', pattern: 'pick-picture',
  prompt: 'What set do the two stages sweep?', difficulty: 3,
  generate: (r) => ({ a1: r.pick([0, 20, -20, 160, 180, 200]), s: r.sign(), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ a1, s }) => {
    const { d, c } = stageGeo(a1, s);
    return scene2([-5, -3.8, 5, 3.8],
      { k: 'field', f: (p) => mulP(perpP(subP(p, c)), s * 0.35), step: 1.25, role: 'accent', opacity: 0.45, region: [-4.8, -3, 4.8, 3] },
      pt([0, 0], 'given', 'q₀', 7), arr([0, 0], mulP(d, 1.6), 'given', 'f₁', 3.5),
      arr([0, 0], mulP(perpP(d), s * 1.4), 'accent', 'f₂', 3.5),
      rect(-4.9, 2.95, 4.9, 3.75, 'fixed', true),
      txt([-2.4, 3.35], 'stage 1: f₁, t₁ ∈ (0, 2)', 'given', 15), txt([2.5, 3.35], 'stage 2: f₂, t₂ ∈ (0, ε)', 'accent', 15));
  },
  widget: ({ a1, s, order }) => {
    const { d, c, base, w } = stageGeo(a1, s), V = [-4, -4, 4, 4] as const;
    const pic = (k: number): Scene2 => {
      const els: El2[] = [pt([0, 0], 'given', 'q₀', 5)];
      if (k === 0) els.unshift(poly(sector(c, STAGE_R, STAGE_R + STAGE_E1, base, base + w), 'accent', true, 2, true));
      if (k === 1) els.unshift(seg([0, 0], mulP(d, STAGE_E1), 'accent', 4));
      if (k === 2) els.unshift(poly(sector(c, STAGE_R - 1, STAGE_R + 1, base - w / 2, base + w / 2), 'accent', true, 2, true));
      if (k === 3) els.unshift({ k: 'param', f: (t) => addP(c, mulP(ur(base + w * t), STAGE_R)), from: 0, to: 1, role: 'accent', width: 4 });
      return scene2(V, ...els, txt([0, -3.5], STAGE_CAP[k]!, 'fixed', 15));
    };
    return { k: 'choice', options: order.map(pic) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ a1, s }) => { const { c, base, w } = stageGeo(a1, s); return [poly(sector(c, STAGE_R, STAGE_R + STAGE_E1, base, base + w), 'truth', true, 2, true)]; },
  hints: ({ a1, s }) => {
    const { d, c, base, w } = stageGeo(a1, s);
    return [
      [ring([0, 0], 0.5)],
      [nudge([0, 0], mulP(d, 2.2), 'stage 1')],
      [seg([0, 0], mulP(d, STAGE_E1), 'hint', 5), note(addP(mulP(d, 1), mulP(perpP(d), -s * 0.5)), 'a curve so far', 14)],
      [arcR(c, STAGE_R, Math.min(base, base + w), Math.max(base, base + w), 'hint'), arcR(c, STAGE_R + STAGE_E1, Math.min(base, base + w), Math.max(base, base + w), 'hint'), note(addP(c, mulP(ur(base + w * 1.3), STAGE_R + 1)), 'each point turns', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 1, hint: () => [note([0, -3.3], 'stage 2 adds width')] },
    { test: (p, { order }) => order[p] === 2, hint: () => [note([0, -3.3], 'flow times are positive only')] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([0, -3.3], 'stage 1 happens first')] },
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
      if (posesIn([...rec.poses, ...play.poses])) return i;
    }
    return { S: { t: 0, x: -2, y: -2 }, a: 3, al: 90, b: 2, v };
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
  widget: (i) => ({ k: 'point', start: boatPath(i, 1), snap: 0.1 }),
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
      { k: 'field', f: (p) => mulP(perpP(p), Math.sign(i.al) * 0.3), step: 1.5, role: 'fixed', opacity: 0.5 },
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
      [...curl([0, 0], rm, am, am - Math.sign(i.al) * 0.5, 'hint', 'ride it back')],
      [circ(q0, 1.1, 'hint', false, true), note(addP(q0, [0, 1.4]), 'near q₀', 14)],
      [arcR([0, 0], rm, Math.min(am, am - (i.al * D) / 2), Math.max(am, am - (i.al * D) / 2), 'hint'), mark(rotP(m, (-i.al * D) / 2), 'halfway')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const { q0, qf, m } = pbGeo(i); return lenP(subP(p, addP(q0, subP(m, qf)))) < 0.3; }, hint: () => [note([0, -3.6], 'the flow turns it too')] },
    { test: (p, i) => lenP(subP(p, pbGeo(i).q0)) < 0.3, hint: () => [note([0, -3.6], 'm sits off q_f')] },
  ],
}));

const BLOB_CAP = ['q₀ inside', 'q₀ on edge', 'near q_f only', 'a curve'];
const blobPath = (bend: number) => (s: number): V2 => [-3 + 5.4 * s, -1.2 + 2.4 * s + bend * Math.sin(PI * s)];
P.push(defineProbe<{ bend: number; order: number[] }, number>({
  id: 'nonholonomic.local-controllability-equiv/where-is-q0', concept: 'nonholonomic.local-controllability-equiv', pattern: 'pick-picture',
  prompt: 'Which picture shows the final reachable set?', difficulty: 2,
  generate: (r) => ({ bend: r.pick([-1.2, -0.7, 0.7, 1.2]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: ({ bend }) => {
    const f = blobPath(bend), q0 = f(0), qf = f(1);
    return scene2([-5, -3.6, 5, 3.6],
      { k: 'param', f, from: 0, to: 0.96, role: 'given', width: 2.5 }, arr(f(0.96), qf, 'given', 'piece 1', 2.5),
      circ(qf, 0.9, 'accent', true), txt(addP(qf, [0, 1.25]), 'open blob', 'accent', 14),
      { k: 'param', f: (s) => addP(f(1 - s), [0.35, -0.35]), from: 0.04, to: 0.9, role: 'accent', width: 2, dash: true },
      arr(addP(f(0.1), [0.35, -0.35]), addP(f(0.04), [0.35, -0.35]), 'accent', 'piece 2: reversed', 2),
      pt(q0, 'given', 'q₀', 7), pt(qf, 'given', 'q_f', 5));
  },
  widget: ({ bend, order }) => {
    const f = blobPath(bend), q0 = f(0), qf = f(1), V = [-5, -3.6, 5, 3.6] as const;
    const pic = (k: number): Scene2 => scene2(V,
      { k: 'param', f, from: 0, to: 1, role: 'fixed', width: 1.5 },
      k === 0 && circ(addP(q0, [0.15, 0.1]), 0.9, 'accent', true), k === 1 && circ(addP(q0, [0.9, 0]), 0.9, 'accent', true),
      k === 2 && circ(qf, 0.9, 'accent', true), k === 3 && { k: 'param', f: (s) => f(1 - s), from: 0, to: 1, role: 'accent', width: 4 },
      pt(q0, 'given', 'q₀', 6), txt([0, -3.1], BLOB_CAP[k]!, 'fixed', 20));
    return { k: 'choice', options: order.map(pic) };
  },
  truth: ({ order }) => order.indexOf(0),
  reveal: ({ bend }) => [circ(addP(blobPath(bend)(0), [0.15, 0.1]), 0.9, 'truth', true), truthText([-3, -2.9], 'q₀ inside', 16)],
  hints: ({ bend }) => {
    const f = blobPath(bend), qf = f(1), e = addP(qf, [0, 0.9]);
    return [
      [ring(qf, 1.15)],
      [nudge(addP(f(0.5), [0, -0.9]), addP(f(0.3), [0, -0.9]), 'reverse piece')],
      [note([2.5, -2.6], 'whole blob moves', 15)],
      [{ k: 'param', f: (s) => addP(f(1 - s), mulP(subP(e, qf), 1 - 0.85 * s)), from: 0, to: 1, role: 'hint', width: 2 }, mark(e)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 2, hint: () => [note([2.5, -3.2], 'piece 2 carries it back')] },
    { test: (p, { order }) => order[p] === 3, hint: () => [note([2.5, -3.2], 'a whole blob moves back')] },
    { test: (p, { order }) => order[p] === 1, hint: () => [note([2.5, -3.2], 'q_f maps onto q₀')] },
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
    [note([3.8, 2.2], 'compact: finite cover', 14)],
  ],
  misconceptions: [
    { test: (p, { ok }) => p.some((j) => !ok[j]), hint: () => [note([0, -2.85], 'existence, not a recipe', 15)] },
    { test: (p, { ok }) => ok.some((o, j) => o && !p.includes(j)), hint: () => [note([0, -2.85], 'finitely many disks suffice', 15)] },
  ],
}));

// ═════════════ 9. rescaling time ═════════════
interface ResI { w1: number; w2: number; th: number; k: number; t: number }
/** Unicycle with unit speed, turn rate w1 on [0, 2) and w2 on [2, 4]; exact pose at time s. */
function resPose({ w1, w2, th }: ResI, s: number): Pose2 {
  const arc = (p: Pose2, w: number, dt: number): Pose2 => Math.abs(w) < 1e-9
    ? { t: p.t, x: p.x + dt * Math.cos(p.t), y: p.y + dt * Math.sin(p.t) }
    : { t: p.t + w * dt, x: p.x + (Math.sin(p.t + w * dt) - Math.sin(p.t)) / w, y: p.y - (Math.cos(p.t + w * dt) - Math.cos(p.t)) / w };
  const p0: Pose2 = { t: th * D, x: -2, y: -1 }, a = arc(p0, w1, Math.min(s, 2));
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
    txt([-2.5, 3.45], 'old: u(t), ticks 1 s', 'given', 15), txt([2.5, 3.45], `new: ${n(i.k)} × u`, 'accent', 17)),
  widget: () => ({ k: 'point', start: [4.2, -3.4], snap: 0.1 }),
  truth: (i) => { const p = resPose(i, i.k * i.t); return [cl(p.x), cl(p.y)]; },
  tolerance: 0.25,
  reveal: (i) => { const p = resPose(i, i.k * i.t); return [truthPoint([p.x, p.y], `t = ${n(i.t)} s`), ...robot(p, 'truth', 0.7)]; },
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
  reveal: (i) => [rect(i.T + 1.5 + i.a / i.T, 0, i.T + 1.5 + i.b / i.T, i.T * i.h * SQ_Y, 'truth', false), truthText([i.T + 2.1, i.T * i.h * SQ_Y + 0.35], n(i.T * i.h), 18)],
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
  reveal: ({ sys }) => [{ k: 'text3', at: [0, 0, -1.1], text: `rank Δ̄ = ${leafRank(sys)}`, role: 'truth', size: 18 }],
  hints: ({ sys }) => [
    [ring3([0, 0, 2.2], 0.45)],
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

P.push(defineProbe<{ pairs: [number, number][] }, number[]>({
  id: 'nonholonomic.rank-condition-necessary/rank-vs-dimension', concept: 'nonholonomic.rank-condition-necessary', pattern: 'pick-picture',
  prompt: 'Which can be locally controllable?', difficulty: 2,
  generate: (r) => {
    for (let t = 0; t < 50; t++) {
      const pairs: [number, number][] = [];
      while (pairs.length < 4) { const nn = r.int(3, 6), rr = r.int(2, nn); if (!pairs.some(([a, b]) => a === rr && b === nn)) pairs.push([rr, nn]); }
      const full = pairs.filter(([a, b]) => a === b).length;
      if (full >= 1 && full <= 3) return { pairs };
    }
    return { pairs: [[3, 3], [3, 4], [2, 3], [5, 5]] };
  },
  scene: () => scene2([-6, -3, 6, 3],
    poly([[-4.5, -1.6], [-0.5, -2.2], [0.8, 0.6], [-3.2, 1.2]], 'accent', true, 2, true),
    poly([[-4.5, -0.6], [-0.5, -1.2], [0.8, 1.6], [-3.2, 2.2]], 'fixed', false, 1.5, true, true),
    poly([[-4.5, -2.6], [-0.5, -3.2], [0.8, -0.4], [-3.2, 0.2]], 'fixed', false, 1.5, true, true),
    pt([-1.8, -0.5], 'given', 'q₀', 7), txt([3.4, 1.4], 'Δ̄ regular near q₀', 'given', 18), txt([3.4, 0.3], 'leaves of Δ̄', 'accent', 16)),
  widget: ({ pairs }) => ({ k: 'pick', options: pairs.map(([rr, nn]) => scene2([-2.4, -1.4, 2.4, 1.4],
    ...Array.from({ length: nn }, (_, j) => rect(-nn * 0.32 + j * 0.64, -0.1, -nn * 0.32 + j * 0.64 + 0.56, 0.5, j < rr ? 'accent' : 'fixed', j < rr)),
    txt([0, -0.75], `rank ${rr} in R${'⁰¹²³⁴⁵⁶'[nn]}`, 'given', 18))) }),
  truth: ({ pairs }) => pairs.map(([a, b], j) => (a === b ? j : -1)).filter((j) => j >= 0),
  reveal: () => [truthText([3.4, -1.0], 'need rank = n', 20)],
  hints: () => [
    [ring([-1.8, -0.5], 0.5)],
    [note([3.4, -0.6], 'compare rank, n', 15)],
    [note([3.4, -1.4], 'rank < n: leaf', 15)],
    [note([3.4, -2.2], 'leaves trap motion', 15)],
  ],
  misconceptions: [
    { test: (p, { pairs }) => p.some((j) => pairs[j]![0] < pairs[j]![1]), hint: () => [note([0, 2.6], 'rank below n: trapped', 15)] },
    { test: (p, { pairs }) => pairs.some(([a, b], j) => a === b && !p.includes(j)), hint: () => [note([0, 2.6], 'full rank: Chow applies', 15)] },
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
  generate: (r) => { const [Ib, Ia] = r.pick([[3, 1], [2, 1], [1, 1], [1, 2]] as [number, number][]); return { Ib, Ia, th0: r.pick([0, 30, 90, -60, 150]), psi0: r.pick([-90, 0, 90, 180]), dpsi: r.pick([90, 120, 180, -90, -120, -180]) }; },
  scene: (i) => scene2([-4.2, -3.3, 4.2, 3.3],
    ...floater(i.th0 * D, i.psi0 * D),
    ...curl([0, 0], 2.75, (i.th0 + i.psi0) * D, (i.th0 + i.psi0 + i.dpsi) * D, 'accent', `arm ${degS(i.dpsi)}`),
    txt([-3.2, 2.9], `I_body = ${i.Ib}`, 'given', 16), txt([-3.2, 2.35], `I_arm = ${i.Ia}`, 'given', 16), txt([3.2, 2.9], 'total L = 0', 'accent', 16)),
  widget: (i) => ({ k: 'angle', center: [0, 0], start: i.th0 * D, radius: 1.4 }),
  truth: armTruth,
  live: (i, p) => floater(p, (i.psi0 + i.dpsi) * D, 'pred'),
  reveal: (i) => [...floater(armTruth(i), (i.psi0 + i.dpsi) * D, 'truth'), truthText([3.2, -2.9], `Δθ = ${degS(-(i.Ia / (i.Ia + i.Ib)) * i.dpsi)}`, 18)],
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
    { test: (p, i) => angleDiff(p, (i.th0 - i.dpsi) * D) < 8 * D, hint: () => [note([0, -3.0], 'the arm keeps some', 15)] },
    { test: (p, i) => angleDiff(p, i.th0 * D) < 5 * D, hint: () => [note([0, -3.0], 'total momentum must stay zero', 15)] },
  ],
}));

const PF_TRUE = ['I₁θ̇₁ + I₂θ̇₂ = 0', 'm₁ẋ₁ + m₂ẋ₂ = 0', 'Iθ̇ + mr²(θ̇ + ψ̇) = 0', 'a(q) · q̇ = 0'];
const PF_FALSE = ['½I₁θ̇₁² + ½I₂θ̇₂² = E', 'ẋ² + ẏ² = 1', 'θ̇₁ θ̇₂ = 0', '½mv² + mgh = E'];
P.push(defineProbe<{ cards: string[]; ok: boolean[] }, number[]>({
  id: 'nonholonomic.momentum-constraint/which-are-pfaffian', concept: 'nonholonomic.momentum-constraint', pattern: 'pick-picture',
  prompt: 'Which equations act as Pfaffian constraints?', difficulty: 2,
  generate: (r) => {
    const nt = r.int(1, 3), t = r.shuffle([...PF_TRUE]).slice(0, nt), f = r.shuffle([...PF_FALSE]).slice(0, 4 - nt);
    const all = r.shuffle([...t.map((s) => ({ s, ok: true })), ...f.map((s) => ({ s, ok: false }))]);
    return { cards: all.map((c) => c.s), ok: all.map((c) => c.ok) };
  },
  scene: () => scene2([-6, -3, 6, 3],
    { k: 'body', pose: { t: 0, x: 0, y: 0 }, shape: rectPts(-0.7, -0.6, 0.7, 0.6), role: 'given' },
    seg([0.7, 0.2], [2.2, 1.1], 'given', 6), circ([2.2, 1.1], 0.2, 'given', true), ...curl([0.7, 0.2], 1.3, 0.2, 1.2, 'accent'),
    txt([-3.8, 1.8], 'floating, L = 0', 'given', 18), txt([-3.8, -1.6], 'Pfaffian: A(q) q̇ = 0', 'accent', 18)),
  widget: ({ cards }) => ({ k: 'pick', options: cards.map((s) => textCard(s, 20)) }),
  truth: ({ ok }) => ok.map((o, j) => (o ? j : -1)).filter((j) => j >= 0),
  reveal: () => [truthText([3.6, -2.3], 'linear in q̇', 20)],
  hints: () => [
    [box([-3.8, -1.6], 4.6, 0.7)],
    [note([3.6, -0.5], 'linear in velocities', 15)],
    [note([3.6, -1.2], 'squares are not', 15)],
    [note([3.6, 2.3], 'momentum: linear', 15)],
  ],
  misconceptions: [
    { test: (p, { ok }) => p.some((j) => !ok[j]), hint: () => [note([0, -2.6], 'squared velocities: not Pfaffian', 15)] },
    { test: (p, { ok }) => ok.some((o, j) => o && !p.includes(j)), hint: () => [note([0, -2.6], 'momentum is linear in q̇', 15)] },
  ],
}));

// ═════════════ 12. hopping robot in flight ═════════════
const hopK = (l: number) => (l + 0.5) ** 2 / (1 + (l + 0.5) ** 2);
interface HopCard { l: number; dp: number }
P.push(defineProbe<{ cards: HopCard[]; most: boolean }, number>({
  id: 'nonholonomic.hopping-robot-model/biggest-turn', concept: 'nonholonomic.hopping-robot-model', pattern: 'pick-picture',
  prompt: 'Which leg swing turns the body most?', difficulty: 3,
  promptFor: ({ most }) => `Which leg swing turns the body ${most ? 'most' : 'least'}?`,
  generate: (r) => {
    const most = r() < 0.6;
    for (let t = 0; t < 80; t++) {
      const ls = r.shuffle([0, 0.5, 1, 1.5]), dps = r.shuffle([30, 45, 60, 90]);
      const cards = ls.map((l, j) => ({ l, dp: dps[j]! })), v = cards.map((c) => hopK(c.l) * c.dp), s = [...v].sort((a, b) => b - a);
      const ok = most ? s[0]! > 1.15 * s[1]! : s[2]! > 1.15 * s[3]!;
      const best = v.indexOf(most ? s[0]! : s[3]!);
      // make it about both factors: the winner is not simply the biggest swing or the longest leg
      if (ok && (cards[best]!.dp !== (most ? 90 : 30) || cards[best]!.l !== (most ? 1.5 : 0))) return { cards, most };
    }
    return { cards: [{ l: 1.5, dp: 60 }, { l: 0, dp: 90 }, { l: 0.5, dp: 45 }, { l: 1, dp: 30 }], most };
  },
  scene: () => scene2([-6, -3.2, 6, 3.2],
    ...hopper([-3.6, 0.6], 0, 0.5, 1.0, 'given', 0.8), ...curl([-3.6, 0.6], 2.6, -PI / 2 + 0.5, -PI / 2 + 1.0, 'accent', 'ψ̇'),
    txt([2.2, 2.0], 'θ̇ = −k(l) ψ̇', 'given', 26), txt([2.2, 0.7], 'k = m(l+d)²/(I + m(l+d)²)', 'given', 18),
    txt([2.2, -0.5], 'I = 1, m = 1, d = 0.5', 'fixed', 16)),
  widget: ({ cards }) => ({ k: 'choice', options: cards.map((c) => scene2([-2.2, -2.6, 2.2, 1.8],
    ...hopper([0, 0.6], 0, 0, c.l, 'given', 0.55), arcR([0, 0.6], 1.5 + c.l * 0.5, -PI / 2, -PI / 2 + c.dp * D, 'accent', true),
    txt([0, -2.3], `l = ${n(c.l)}, Δψ = ${c.dp}°`, 'given', 15))) }),
  truth: ({ cards, most }) => { const v = cards.map((c) => hopK(c.l) * c.dp); return v.indexOf(most ? Math.max(...v) : Math.min(...v)); },
  reveal: ({ cards, most }) => { const v = cards.map((c) => hopK(c.l) * c.dp), j = v.indexOf(most ? Math.max(...v) : Math.min(...v)); return [truthText([2.2, -1.6], `|Δθ| = ${n(v[j]!, 0)}°`, 20)]; },
  hints: ({ cards }) => [
    [box([2.2, 1.35], 7.0, 2.2)],
    [note([2.2, -1.3], 'longer leg: bigger k', 15)],
    [note([2.2, -1.9], '|Δθ| = k · Δψ', 15)],
    [note([2.2, -2.6], `k: ${[0, 0.5, 1, 1.5].filter((l) => cards.some((c) => c.l === l)).map((l) => n(hopK(l), 2)).join(', ')}`, 15)],
  ],
  misconceptions: [
    { test: (p, { cards, most }) => cards[p]!.dp === (most ? 90 : 30), hint: () => [note([-3.6, -2.7], 'leg length matters too', 15)] },
    { test: (p, { cards, most }) => cards[p]!.l === (most ? 1.5 : 0), hint: () => [note([-3.6, -2.7], 'swing size matters too', 15)] },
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
interface SrI { th0: number; al: number }
const sr1 = (i: SrI) => srRun([0, 0, i.th0 * D, PI, 0], i.al * D, i.al * D);
P.push(defineProbe<SrI, number>({
  id: 'nonholonomic.space-robot-model/arms-there-and-back', concept: 'nonholonomic.space-robot-model', pattern: 'set-angle',
  prompt: 'Where does the body point after step 2?', difficulty: 3,
  generate: (r) => ({ th0: r.pick([0, 20, -20, 40]), al: r.pick([60, 90, 120, -60, -90, -120]) }),
  scene: (i) => {
    const s0: SRS = [0, 0, i.th0 * D, PI, 0], s1 = sr1(i);
    return scene2([-4.5, -3.4, 4.5, 3.4],
      ...srDraw(s0, 'fixed', true), ...srDraw(s1, 'given'),
      ...curl([0, 0], 0.32, s0[2] + PI / 2, s1[2] + PI / 2, 'given'),
      ...tiles(-4.3, 3.0, [`1: arms ${degS(i.al)} ✓`, `2: arms ${degS(-i.al)}`], 2.9, 'accent', 15),
      txt([-3.3, -3.0], 'dashed: start', 'fixed', 14), txt([3.3, -3.0], 'total L = 0', 'accent', 15));
  },
  widget: (i) => ({ k: 'angle', center: [0, 0], start: wrap(sr1(i)[2] + PI / 2), radius: 1.6 }),
  truth: (i) => wrap(i.th0 * D + PI / 2),
  live: (i, p) => { const s1 = sr1(i); return srDraw([s1[0], s1[1], p - PI / 2, PI, 0], 'pred'); },
  reveal: (i) => [...srDraw([0, 0, i.th0 * D, PI, 0], 'truth'), truthText([3.3, -2.4], 'back to start', 18)],
  hints: (i) => {
    const s1 = sr1(i), half = srRun(s1, -i.al * D / 2, -i.al * D / 2), a0 = i.th0 * D + PI / 2, a1 = s1[2] + PI / 2;
    return [
      [box([-1.3, 3.0], 6.1, 0.8)],
      [note([3.3, 1.6], 'same shape path', 14), note([3.3, 1.1], 'run backwards', 14)],
      [arcR([0, 0], 1.9, Math.min(a1, a0 + (a0 - a1) * 0.5), Math.max(a1, a0 + (a0 - a1) * 0.5), 'hint', true)],
      [...srDraw(half, 'hint', true), note([3.3, 0.4], 'halfway back', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => angleDiff(p, sr1(i)[2] + PI / 2) < 6 * D, hint: () => [note([0, -3.0], 'the arms moved back too', 15)] },
    { test: (p, i) => angleDiff(p, 2 * sr1(i)[2] - i.th0 * D + PI / 2) < 8 * D, hint: () => [note([0, -3.0], 'reverse motion undoes the turn', 15)] },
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
