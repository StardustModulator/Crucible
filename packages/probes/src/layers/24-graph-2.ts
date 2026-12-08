// Graph repair, part 2: rungs the prerequisite graph was missing, plus probes that train a step
// existing concepts only stated in a hint.
//   arith.divisors                — hops of length j land exactly on i
//   algebra.counting-triples      — m(m−1)(m−2)/6 triangles on m dots
//   algebra.induction             — the first case, and each case forcing the next
//   geometry.circle-area          — πr²; doubling r gives 4×
//   linalg.skew-normal-form       — a skew matrix spins ⌊m/2⌋ planes; odd m is singular
//   calculus.order-of-small-terms — εᵏ shrinks 2ᵏ-fold when ε halves; the lowest power wins
//   kinematics.absolute-link-angles — φᵢ from the horizontal: changing φᵢ swings only link i
//   kinematics.scara-ik           — how many elbow poses reach a target (how-many)
//   trig.inverse-trig             — arctan returns the angle right of the y-axis (arctan-slope)
//   stability.lasalle             — LaSalle needs a closed, bounded {V ≤ c} (bounded-trap)
//   constraints.rolling-disk-dynamics — the disk's energy: centre, roll spin, turn spin (energy-bars)
import {
  defineProbe, scene2, ring, note, nudge, truthPoint, truthText, truthArrow, hop, n, PI, DEG,
  type El2, type V2, type Role, type Scene2, type Rng,
} from '../kit.ts';
import { angleDiff, wrap } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type P2 = readonly number[];
const vv = (a: P2): V2 => [a[0]!, a[1]!];
const txt = (at: P2, text: string, role: Role = 'given', size = 17): El2 => ({ k: 'text', at: vv(at), text, role, size });
const seg = (a: P2, b: P2, role: Role = 'given', width = 2, dash = false): El2 =>
  ({ k: 'segment', a: vv(a), b: vv(b), role, width, ...(dash ? { dash } : {}) });
const arr = (from: P2, to: P2, role: Role = 'given', width = 2.5, label?: string): El2 =>
  ({ k: 'arrow', from: vv(from), to: vv(to), role, width, ...(label ? { label } : {}) });
const pt = (at: P2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at: vv(at), role, size, ...(label ? { label } : {}) });
const circ = (c: P2, r: number, role: Role = 'fixed', dash = false, fill = false, width = 2): El2 =>
  ({ k: 'circle', c: vv(c), r, role, width, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcEl = (c: P2, r: number, a0: number, a1: number, role: Role = 'given', label?: string, width = 2): El2 =>
  ({ k: 'arc', c: vv(c), r, a0, a1, role, width, ...(label ? { label } : {}) });
const poly = (pts: readonly P2[], role: Role = 'given', width = 2, closed = false, fill = false, dash = false): El2 =>
  ({ k: 'polyline', pts: pts.map(vv), role, width, closed, fill, ...(dash ? { dash } : {}) });
const bar = (x: number, h: number, role: Role = 'given', w = 0.6, y0 = 0): El2 => ({ k: 'bar', x, h, w, y0, role });
const P = (t: number, r = 1, c: P2 = [0, 0]): V2 => [c[0]! + r * Math.cos(t), c[1]! + r * Math.sin(t)];
const perp = (u: P2): V2 => [-u[1]!, u[0]!];
const add = (a: P2, b: P2): V2 => [a[0]! + b[0]!, a[1]! + b[1]!];
const sub = (a: P2, b: P2): V2 => [a[0]! - b[0]!, a[1]! - b[1]!];
const scale = (a: P2, k: number): V2 => [a[0]! * k, a[1]! * k];
const norm = (a: P2) => Math.hypot(a[0]!, a[1]!);
const normalize = (a: P2): V2 => scale(a, 1 / (norm(a) || 1));
const choose = (m: number, k: number): number => (k < 0 || k > m ? 0 : k === 0 ? 1 : (choose(m - 1, k - 1) * m) / k);

// ═════════════════════════ arith.divisors ═════════════════════════
const divs = (i: number) => Array.from({ length: i }, (_, k) => k + 1).filter((j) => i % j === 0);

// 1. Which hop lengths land exactly on i?
interface HopI { i: number; cards: number[] }
const landingHops = defineProbe<HopI, number[]>({
  id: 'arith.divisors/landing-hops', concept: 'arith.divisors', pattern: 'pick-picture', prompt: 'Pick every hop that lands exactly on i.', difficulty: 1,
  generate: (r) => ({ i: r.pick([6, 8, 9, 10, 12]), cards: r.shuffle([1, 2, 3, 4, 5, 6]) }),
  scene: ({ i }) => scene2([-0.8, -1.6, i + 0.8, 2.6], { k: 'numberline', from: 0, to: i, step: 1, role: 'fixed', labels: true },
    pt([i, 0], 'accent', 9), txt([i, 1.0], `i = ${i}`, 'accent', 18)),
  widget: ({ i, cards }) => ({
    k: 'pick', options: cards.map((j) => scene2([-0.6, -1.0, i + 0.6, 2.4], { k: 'numberline', from: 0, to: i, step: 1, role: 'fixed' },
      ...hop(0, j, 'given', `hop ${j}`), pt([i, 0], 'accent', 8))),
  }),
  truth: ({ i, cards }) => cards.map((j, k) => (i % j === 0 ? k : -1)).filter((k) => k >= 0),
  reveal: ({ i }) => [
    ...divs(i).filter((j) => j <= 6 && j > 1).flatMap((j, k) =>
      Array.from({ length: i / j }, (_, s) => hop(s * j, (s + 1) * j, 'truth', undefined, 0.3 + 0.35 * k)).flat()),
    truthText([i / 2, -1.1], `fits: ${divs(i).filter((j) => j <= 6).join(', ')}`, 18),
  ],
  hints: ({ i }) => [
    [ring([i, 0], 0.4)],
    [note([i / 2, 2.2], 'no leftover')],
    [...Array.from({ length: Math.floor(i / 2) }, (_, s) => hop(2 * s, 2 * s + 2, 'hint', undefined, 0.6)).flat(), note([1, -1.1], 'hops of 2')],
    [note([i / 2, -1.1], `${i} = j × whole`)],
  ],
  misconceptions: [
    { test: (p, { i, cards }) => p.some((k) => i % cards[k]! !== 0), hint: () => [note([0, 2.2], 'some hops overshoot i')] },
    { test: (p, { cards }) => !p.some((k) => cards[k] === 1), hint: () => [note([0, 2.2], 'hops of 1 always land')] },
  ],
});

// 2. In how many ways do i dots fill a whole rectangle (j rows)?
interface RectI { i: number }
const GAP = 0.55;
const rectDots = (i: number, rows: number, at: P2, role: Role): El2 => {
  const cols = Math.ceil(i / rows), pts: V2[] = [];
  for (let k = 0; k < i; k++) pts.push([at[0]! + (k % cols) * GAP, at[1]! - Math.floor(k / cols) * GAP]);
  return { k: 'dots', pts, role };
};
const dotRects = defineProbe<RectI, number>({
  id: 'arith.divisors/dot-rectangles', concept: 'arith.divisors', pattern: 'count', prompt: 'How many row counts fill a rectangle?', difficulty: 2,
  generate: (r) => ({ i: r.pick([6, 8, 9, 10, 12, 15, 16, 18]) }),
  scene: ({ i }) => scene2([-0.8, -5.2, i * GAP + 0.6, 1.4], rectDots(i, 1, [0, 0], 'given'), txt([1.2, 0.8], `${i} dots`)),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ i }) => divs(i).length,
  reveal: ({ i }) => [truthText([(i * GAP) / 2, -4.6], `rows: ${divs(i).join(', ')}`, 18)],
  hints: ({ i }) => [
    [poly([[-0.3, 0.3], [(i - 1) * GAP + 0.3, 0.3], [(i - 1) * GAP + 0.3, -0.3], [-0.3, -0.3]], 'hint', 2, true, false), note([Math.max(3, (i - 1) * GAP - 0.8), 0.8], '1 row works')],
    [note([(i * GAP) / 2, -0.8], `rows × cols = ${i}`)],
    [rectDots(i, 2, [0, -1.6], 'hint'), note([(i * GAP) / 2 + 0.6, -1.4], '2 rows?')],
    [rectDots(i, 3, [0, -3.0], 'hint'), note([(i * GAP) / 2 + 0.6, -2.8], '3 rows?')],
  ],
  misconceptions: [
    { test: (p, { i }) => p === divs(i).length - 2, hint: () => [note([2, -4.6], '1 row and i rows count')] },
    { test: (p, { i }) => p === Math.ceil(divs(i).length / 2), hint: () => [note([2, -4.6], '2 rows ≠ 2 columns')] },
  ],
});

// ═════════════════════════ algebra.counting-triples ═════════════════════════
const RD = 2;
const dotsOn = (m: number): V2[] => Array.from({ length: m }, (_, k) => P(PI / 2 + (2 * PI * k) / m, RD));
const tri = (a: P2, b: P2, c: P2, role: Role, width = 2, dash = false): El2 => poly([a, b, c], role, width, true, false, dash);

// 1. Count every triangle on m dots.
interface TriI { m: number }
const triangles = defineProbe<TriI, number>({
  id: 'algebra.counting-triples/triangles', concept: 'algebra.counting-triples', pattern: 'count', prompt: 'How many triangles have three dots as corners?', difficulty: 2,
  generate: (r) => ({ m: r.pick([4, 5, 6]) }),
  scene: ({ m }) => scene2([-3, -2.9, 3, 2.9], circ([0, 0], RD, 'fixed', true, false, 1), { k: 'dots', pts: dotsOn(m), role: 'given', size: 8 }),
  widget: () => ({ k: 'count', max: 25, start: 0 }),
  truth: ({ m }) => choose(m, 3),
  reveal: ({ m }) => {
    const d = dotsOn(m), els: El2[] = [];
    for (let a = 0; a < m; a++) for (let b = a + 1; b < m; b++) for (let c = b + 1; c < m; c++) els.push(tri(d[a]!, d[b]!, d[c]!, 'truth', 1));
    return [...els, truthText([0, -2.6], `${choose(m, 3)} triangles`)];
  },
  hints: ({ m }) => {
    const d = dotsOn(m), withFirst: El2[] = [];
    for (let b = 1; b < m; b++) for (let c = b + 1; c < m; c++) withFirst.push(tri(d[0]!, d[b]!, d[c]!, 'hint', 1.5, true));
    return [
      [ring(d[0]!, 0.35)],
      [tri(d[0]!, d[1]!, d[2]!, 'hint', 2.5)],
      [...withFirst, note([0, -2.6], `with it: ${choose(m - 1, 2)}`)],
      [note([0, 2.6], `${m}·${m - 1}·${m - 2} ordered`)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p === m * (m - 1) * (m - 2), hint: () => [note([0, -2.6], 'each counted 6 times')] },
    { test: (p, { m }) => p === choose(m, 2), hint: () => [note([0, -2.6], 'three corners, not two')] },
    { test: (p, { m }) => p === 3 * choose(m, 3), hint: () => [note([0, -2.6], 'each has 3 corners')] },
  ],
});

// 2. A new dot joins: how many triangles does it add?
const nextDot = defineProbe<TriI, number>({
  id: 'algebra.counting-triples/next-dot', concept: 'algebra.counting-triples', pattern: 'count', prompt: 'How many triangles does the new dot add?', difficulty: 3,
  generate: (r) => ({ m: r.pick([3, 4, 5, 6]) }),
  scene: ({ m }) => {
    const d = dotsOn(m + 1);
    return scene2([-3, -2.9, 3, 2.9], circ([0, 0], RD, 'fixed', true, false, 1), { k: 'dots', pts: d.slice(0, m), role: 'given', size: 8 },
      pt(d[m]!, 'accent', 10), txt(add(d[m]!, scale(normalize(d[m]!), 0.55)), 'new', 'accent', 16), txt([-2.1, 2.6], `${choose(m, 3)} before`, 'given', 16));
  },
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ m }) => choose(m, 2),
  reveal: ({ m }) => {
    const d = dotsOn(m + 1), els: El2[] = [];
    for (let a = 0; a < m; a++) for (let b = a + 1; b < m; b++) els.push(tri(d[m]!, d[a]!, d[b]!, 'truth', 1));
    return [...els, truthText([0, -2.6], `${choose(m, 2)} new`)];
  },
  hints: ({ m }) => {
    const d = dotsOn(m + 1);
    return [
      [ring(d[m]!, 0.35)],
      [tri(d[m]!, d[0]!, d[1]!, 'hint', 2.5)],
      [note([0, -2.6], 'one per pair')],
      [...Array.from({ length: m - 1 }, (_, k) => seg(d[0]!, d[k + 1]!, 'hint', 2, true)), note([2.0, 2.6], `from top: ${m - 1}`)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p === choose(m + 1, 3), hint: () => [note([0, -2.6], 'only the new ones')] },
    { test: (p, { m }) => p === m, hint: () => [note([0, -2.6], 'a triangle needs two old dots')] },
  ],
});

// ═════════════════════════ algebra.induction ═════════════════════════
// 1. Dominoes: one is pushed; a link k → k+1 means "if k falls, k+1 falls".
interface DomI { b: number; gap: number; junk: number }
const DN = 10;
const domEls = (k: number, role: Role, fallen = false): El2 =>
  fallen ? seg([k, 0], [k + 0.85, 0.5], role, 6) : seg([k, 0], [k, 1.1], role, 6);
const linkEl = (k: number, role: Role = 'accent'): El2[] => [
  { k: 'param', f: (s: number): V2 => [k + 0.1 + 0.8 * s, 1.3 + 1.2 * s * (1 - s)], from: 0, to: 0.95, role, width: 2 },
  arr([k + 0.86, 1.35], [k + 0.92, 1.3], role, 2),
];
const domFall = ({ b, gap }: DomI) => gap - b + 1;
const dominoes = defineProbe<DomI, number>({
  id: 'algebra.induction/dominoes', concept: 'algebra.induction', pattern: 'count', prompt: 'How many dominoes surely fall?', difficulty: 2,
  generate: (r) => {
    const b = r.int(1, 4);
    const gap = r() < 0.3 ? DN : r.int(b + 2, DN - 1);   // the last domino that surely falls: the link after it is missing
    const junk = b > 1 ? r.int(1, b - 1) : 0;            // a missing link left of the push (it does not matter)
    return { b, gap, junk };
  },
  scene: (i) => {
    const els: El2[] = [];
    for (let k = 1; k <= DN; k++) els.push(domEls(k, k === i.b ? 'accent' : 'given'), txt([k, -0.45], String(k), 'fixed', 13));
    for (let k = 1; k < DN; k++) if (k !== i.gap && k !== i.junk) els.push(...linkEl(k));
    return scene2([0, -1.2, DN + 1, 3.0], seg([0.5, 0], [DN + 0.5, 0], 'fixed', 2), ...els,
      arr([i.b - 0.9, 0.8], [i.b - 0.15, 0.8], 'accent', 2.5), txt([2.5, 2.6], 'arc: k ⇒ k+1', 'accent', 15));
  },
  widget: () => ({ k: 'count', max: DN, start: 0 }),
  truth: domFall,
  reveal: (i) => [...Array.from({ length: domFall(i) }, (_, s) => domEls(i.b + s, 'truth', true)), truthText([DN / 2 + 0.5, 2.6], `${domFall(i)} fall`)],
  hints: (i) => [
    [ring([i.b, 0.55], 0.6)],
    [nudge([i.b + 0.3, -0.8], [i.b + 2.3, -0.8], 'rightward only')],
    [i.gap < DN ? ring([i.gap + 0.5, 1.45], 0.45) : ring([DN, 0.55], 0.6), note([i.gap < DN ? i.gap + 0.5 : DN - 0.5, 2.2], i.gap < DN ? 'chain breaks' : 'no break')],
    [domEls(i.b, 'hint', true), domEls(i.b + 1, 'hint', true)],
  ],
  misconceptions: [
    { test: (p, i) => p === DN - i.b + 1 && i.gap < DN, hint: (i) => [note([i.gap + 0.5, 2.2], 'no arc: may stand')] },
    { test: (p, i) => p === i.gap, hint: () => [note([1.5, 2.2], 'left ones stay up')] },
    { test: (p, i) => p === domFall(i) - 1, hint: (i) => [note([i.b, 2.2], 'the pushed one falls')] },
  ],
});

// 2. Staircase totals: from 1 + … + k to 1 + … + (k+1).
interface StairI { k: number }
const HS = 0.35;
const tot = (k: number) => (k * (k + 1)) / 2;
const staircase = defineProbe<StairI, number>({
  id: 'algebra.induction/staircase', concept: 'algebra.induction', pattern: 'set-value', prompt: 'Set the total with one more step.', difficulty: 2,
  generate: (r) => ({ k: r.int(3, 9) }),
  scene: ({ k }) => scene2([-0.5, -1.2, 11.5, 4.6],
    seg([0.3, 0], [11.2, 0], 'fixed', 1.5),
    ...Array.from({ length: k }, (_, s) => bar(s + 1, (s + 1) * HS, 'given', 0.8)),
    txt([3.2, 4.1], `1 + … + ${k} = ${tot(k)}`, 'given', 17), txt([k + 1, 0.5], '?', 'accent', 20)),
  widget: ({ k }) => ({ k: 'value', min: 0, max: 60, step: 1, display: 'slider', start: tot(k) }),
  truth: ({ k }) => tot(k + 1),
  live: ({ k }, p) => [bar(k + 1, Math.max(0, Math.min(11, p - tot(k))) * HS, 'pred', 0.8)],
  reveal: ({ k }) => [bar(k + 1, (k + 1) * HS, 'truth', 0.8), truthText([7.5, 3.4], `${tot(k)} + ${k + 1} = ${tot(k + 1)}`, 18)],
  hints: ({ k }) => [
    [ring([k, k * HS + 0.2], 0.45)],
    [note([7.5, 3.4], 'add one step')],
    [note([7.5, 2.8], `more than ${tot(k)}`)],
    [poly([[k + 0.6, 0], [k + 0.6, (k + 1) * HS], [k + 1.4, (k + 1) * HS], [k + 1.4, 0]], 'hint', 2, false, false, true)],
  ],
  misconceptions: [
    { test: (p, { k }) => p === tot(k) + k, hint: () => [note([7.5, 2.2], 'one step taller')] },
    { test: (p, { k }) => p === 2 * tot(k), hint: () => [note([7.5, 2.2], 'add a step, not double')] },
    { test: (p, { k }) => p === tot(k), hint: () => [note([7.5, 2.2], 'add the new step')] },
  ],
});

// ═════════════════════════ geometry.circle-area ═════════════════════════
// 1. Set the area of a disc of radius r on a unit grid.
interface DiscI { r: number }
const discArea = defineProbe<DiscI, number>({
  id: 'geometry.circle-area/disc-area', concept: 'geometry.circle-area', pattern: 'set-value', prompt: 'How much area does the disc cover?', difficulty: 2,
  generate: (r) => ({ r: r.pick([1.5, 2.5, 3, 3.5]) }),
  scene: ({ r }) => {
    const h = r + 1.2;
    return scene2([-h, -h, h, h], { k: 'grid', step: 1, role: 'fixed', labels: 1 }, circ([0, 0], r, 'given', false, false, 2.5),
      arr([0, 0], [r, 0], 'accent', 2, `r = ${r}`));
  },
  widget: ({ r }) => ({ k: 'value', min: 0, max: Math.ceil(4 * r * r), step: 0.1, display: 'slider', start: 0 }),
  judge: (p, { r }) => { const t = PI * r * r, e = Math.abs(p - t); return { ok: e <= 0.035 * t, err: e }; },
  truth: ({ r }) => PI * r * r,
  live: (_i, p) => { const s = Math.sqrt(Math.max(0, p)) / 2; return [poly([[-s, -s], [s, -s], [s, s], [-s, s]], 'pred', 2, true, false, true)]; },
  reveal: ({ r }) => [circ([0, 0], r, 'truth', false, false, 3), truthText([0, -r - 0.6], `π·${r}² ≈ ${n(PI * r * r, 1)}`, 18)],
  hints: ({ r }) => [
    [ring([r / 2, 0], r / 2 + 0.2)],
    [poly([[-r, -r], [r, -r], [r, r], [-r, r]], 'hint', 2, true, false, true), note([0, r + 0.6], `less than ${n(4 * r * r)}`)],
    [poly([[r, 0], [0, r], [-r, 0], [0, -r]], 'hint', 2, true), note([0, -r - 0.6], `more than ${n(2 * r * r)}`)],
    [...Array.from({ length: 8 }, (_, k) => seg([0, 0], P((k * PI) / 4 + PI / 8, r), 'hint', 1.5)), note([0, 0.6], 'wedges: r by πr')],
  ],
  misconceptions: [
    { test: (p, { r }) => Math.abs(p - 2 * PI * r) < 0.5, hint: ({ r }) => [note([0, r + 0.2], 'that is the rim length')] },
    { test: (p, { r }) => Math.abs(p - r * r) < 0.5, hint: ({ r }) => [note([0, r + 0.2], 'several r² squares fit')] },
    { test: (p, { r }) => Math.abs(p - PI * r) < 0.5, hint: ({ r }) => [note([0, r + 0.2], 'r tall, πr wide')] },
  ],
});

// 2. Scale the radius by k: how many times the area?
interface ScaleI { k: number }
const discScale = defineProbe<ScaleI, number>({
  id: 'geometry.circle-area/scale-radius', concept: 'geometry.circle-area', pattern: 'count', prompt: 'How many times bigger is the big area?', difficulty: 2,
  generate: (r) => ({ k: r.pick([2, 3, 4]) }),
  scene: ({ k }) => {
    const c2: V2 = [2.5 + k, 0];
    return scene2([-1.6, -k - 0.9, 3.7 + 2 * k, k + 0.9], circ([0, 0], 1, 'given', false, false, 2.5), arr([0, 0], [1, 0], 'accent', 2, 'r'),
      circ(c2, k, 'given', false, false, 2.5), arr(c2, [c2[0] + k, 0], 'accent', 2, `${k}r`));
  },
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ k }) => k * k,
  reveal: ({ k }) => [truthText([2.5 + k, -k - 0.5], `${k}² = ${k * k}`, 18)],
  hints: ({ k }) => {
    const c: V2 = [2.5 + k, 0], sq = (o: P2, s: number) => poly([[o[0]! - s, o[1]! - s], [o[0]! + s, o[1]! - s], [o[0]! + s, o[1]! + s], [o[0]! - s, o[1]! + s]], 'hint', 2, true);
    return [
      [ring([0.5, 0], 0.7), ring([c[0] + k / 2, 0], k / 2 + 0.2)],
      [note([0, 1.5], 'wider and taller')],
      [sq([0, 0], 1), sq(c, k)],
      [...Array.from({ length: k - 1 }, (_, s) => [seg([c[0] - k + 2 * (s + 1), -k], [c[0] - k + 2 * (s + 1), k], 'hint', 1.5, true),
        seg([c[0] - k, -k + 2 * (s + 1)], [c[0] + k, -k + 2 * (s + 1)], 'hint', 1.5, true)]).flat()],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p === k, hint: () => [note([0, -1.5], 'it grows both ways')] },
    { test: (p, { k }) => p === 2 * k, hint: () => [note([0, -1.5], 'multiply, not add')] },
  ],
});

// ═════════════════════════ linalg.skew-normal-form ═════════════════════════
// 1. For which sizes m can a skew matrix be invertible?
interface SizeI { ms: number[] }
const gridCard = (m: number): Scene2 => {
  const s = 3 / m, els: El2[] = [];
  for (let a = 0; a <= m; a++) els.push(seg([a * s, 0], [a * s, 3], 'fixed', 1), seg([0, a * s], [3, a * s], 'fixed', 1));
  for (let a = 0; a < m; a++) els.push(poly([[a * s, 3 - a * s], [(a + 1) * s, 3 - a * s], [(a + 1) * s, 3 - (a + 1) * s], [a * s, 3 - (a + 1) * s]], 'given', 1, true, true));
  return scene2([-0.3, -0.9, 3.3, 3.3], ...els, txt([1.5, -0.5], `m = ${m}`, 'given', 18));
};
const invSizes = defineProbe<SizeI, number[]>({
  id: 'linalg.skew-normal-form/invertible-sizes', concept: 'linalg.skew-normal-form', pattern: 'pick-picture', prompt: 'Pick every size allowing an invertible skew matrix.', difficulty: 3,
  generate: (r) => ({ ms: r.shuffle([2, 3, 4, 5, 6, 7]) }),
  scene: () => scene2([-3, -2, 3, 2],
    txt([0, 1.6], 'Aᵀ = −A', 'given', 20), { k: 'matrix', at: [-1.2, 0.9], rows: [[0, '−c', 'b'], ['c', 0, '−a'], ['−b', 'a', 0]], role: 'given' }),
  widget: ({ ms }) => ({ k: 'pick', options: ms.map(gridCard) }),
  truth: ({ ms }) => ms.map((m, k) => (m % 2 === 0 ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -1.6], 'even m only', 18)],
  hints: () => [
    [ring([0, 0], 1.3), note([2.2, 0.9], 'zero diagonal')],
    [note([0, -1.0], 'det Aᵀ = det A')],
    [note([0, -1.5], 'det(−A) = (−1)ᵐ det A')],
    [note([0, -1.9], 'odd m: det = −det')],
  ],
  misconceptions: [
    { test: (p, { ms }) => p.some((k) => ms[k]! % 2 === 1), hint: () => [note([0, -1.9], 'odd m: det A = −det A')] },
    { test: (p, { ms }) => ms.some((m, k) => m % 2 === 0 && !p.includes(k)), hint: () => [note([0, -1.9], 'even m: spin in pairs')] },
  ],
});

// 2. How many planes can a skew m × m matrix spin?
interface SpinI { m: number }
const spokes = (m: number) => Array.from({ length: m }, (_, k) => P(PI / 2 - (2 * PI * k) / m, 2));
const spinPlanes = defineProbe<SpinI, number>({
  id: 'linalg.skew-normal-form/spin-planes', concept: 'linalg.skew-normal-form', pattern: 'count', prompt: 'At most how many planes can spin?', difficulty: 3,
  generate: (r) => ({ m: r.int(3, 9) }),
  scene: ({ m }) => scene2([-3, -3, 3, 3],
    ...spokes(m).flatMap((p, k) => [arr([0, 0], p, 'given', 2), txt(scale(p, 1.18), `e_${k + 1}`, 'given', 14)]),
    txt([-1.6, 2.7], `${m}×${m} skew`, 'accent', 17)),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ m }) => Math.floor(m / 2),
  reveal: ({ m }) => {
    const s = spokes(m);
    return [...Array.from({ length: Math.floor(m / 2) }, (_, k) => seg(s[2 * k]!, s[2 * k + 1]!, 'truth', 3)), truthText([0, -2.7], `${Math.floor(m / 2)} planes`, 18)];
  },
  hints: ({ m }) => {
    const s = spokes(m);
    return [
      [ring(s[0]!, 0.35), ring(s[1]!, 0.35)],
      [seg(s[0]!, s[1]!, 'hint', 2.5), note([1.6, -2.7], 'a plane: 2 axes')],
      [m >= 4 ? seg(s[2]!, s[3]!, 'hint', 2.5) : ring(s[2]!, 0.35), note([-1.6, -2.7], 'no axis shared')],
      [note([0, 0.4], m % 2 ? 'odd: one stays' : 'even: none left')],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => p === m, hint: () => [note([0, -2.2], 'each plane takes two axes')] },
    { test: (p, { m }) => m % 2 === 1 && p === (m + 1) / 2, hint: () => [note([0, -2.2], 'odd: one axis stays still')] },
  ],
});

// ═════════════════════════ calculus.order-of-small-terms ═════════════════════════
// 1. Bars a·ε, b·ε², c·ε³ at ε = 1; ε halves: set the asked bar.
interface ShrinkI { a: number; b: number; c: number; k: 2 | 3 }
const HB = 0.14;
const coefOf = (i: ShrinkI) => (i.k === 2 ? i.b : i.c);
const shrinkBars = defineProbe<ShrinkI, number>({
  id: 'calculus.order-of-small-terms/shrink-bars', concept: 'calculus.order-of-small-terms', pattern: 'set-value', prompt: 'ε halves: how tall is the marked bar?', difficulty: 2,
  generate: (r) => ({ a: r.pick([4, 8, 12]), b: r.pick([4, 8, 12, 16]), c: r.pick([8, 16, 24, 32]), k: r.pick([2, 3] as const) }),
  scene: (i) => {
    const hs = [i.a, i.b, i.c];
    return scene2([-0.5, -1.4, 9.5, 5.4], seg([0.3, 0], [9.2, 0], 'fixed', 1.5),
      ...hs.map((h, s) => bar(s + 1, h * HB, 'given', 0.7)),
      txt([1, -0.5], `${i.a}ε`, 'given', 15), txt([2, -0.5], `${i.b}ε²`, 'given', 15), txt([3, -0.5], `${i.c}ε³`, 'given', 15),
      txt([2, 5.0], 'ε = 1', 'given', 16), txt([7, 5.0], 'ε = ½', 'accent', 16),
      seg([4.6, 0], [4.6, 4.8], 'fixed', 1, true), txt([7, -0.5], `${coefOf(i)}ε${i.k === 2 ? '²' : '³'}`, 'accent', 15),
      txt([i.k, coefOf(i) * HB + 0.35], '?', 'accent', 18), txt([7, 0.5], '?', 'accent', 20));
  },
  widget: () => ({ k: 'value', min: 0, max: 32, step: 0.25, display: 'slider', start: 0 }),
  truth: (i) => coefOf(i) / 2 ** i.k,
  live: (_i, p) => [bar(7, p * HB, 'pred', 0.7)],
  reveal: (i) => [bar(7, (coefOf(i) / 2 ** i.k) * HB, 'truth', 0.7), truthText([7, 4.4], `${coefOf(i)} ÷ ${2 ** i.k} = ${n(coefOf(i) / 2 ** i.k)}`, 17)],
  hints: (i) => [
    [ring([i.k, coefOf(i) * HB / 2], Math.max(0.5, coefOf(i) * HB / 2 + 0.2))],
    [note([7, 3.8], `${i.k} factors of ε`)],
    [bar(6, (coefOf(i) / 2) * HB, 'hint', 0.5), note([6, (coefOf(i) / 2) * HB + 0.35], 'one halving')],
    i.k === 3
      ? [bar(8, (coefOf(i) / 4) * HB, 'hint', 0.5), note([8.3, (coefOf(i) / 4) * HB + 0.35], 'two halvings')]
      : [note([7, 2.6], 'ε² = ε × ε: halve twice')],
  ],
  misconceptions: [
    { test: (p, i) => p === coefOf(i) / 2, hint: () => [note([7, 3.2], 'each ε factor halves')] },
    { test: (p, i) => p === coefOf(i), hint: () => [note([7, 3.2], 'ε got smaller')] },
  ],
});

// 2. Which series hug c₂ε² near ε = 0? Exactly those with no ε term.
interface DomTermI { cs: [number, number, number][] }
const term = (c: number, pw: string, first: boolean) => {
  if (c === 0) return '';
  const s = c < 0 ? (first ? '−' : ' − ') : first ? '' : ' + ', a = Math.abs(c);
  return `${s}${a === 1 ? '' : a}ε${pw}`;
};
const series = ([c1, c2, c3]: [number, number, number]) => {
  let out = '', first = true;
  for (const [c, pw] of [[c1, ''], [c2, '²'], [c3, '³']] as const) { const t = term(c, pw, first); if (t) { out += t; first = false; } }
  return out;
};
const domCard = ([c1, c2, c3]: [number, number, number]): Scene2 => scene2([-0.2, -0.6, 1.2, 2.4],
  seg([0, 0], [1.1, 0], 'fixed', 1.2), seg([0, -0.3], [0, 2.2], 'fixed', 1.2),
  { k: 'curve', f: (x: number) => c2 * x * x, from: 0, to: Math.min(1, Math.sqrt(2 / c2)), role: 'fixed', width: 2, dash: true },
  txt([0.6, 2.0], series([c1, c2, c3]), 'given', 15));
const dominantTerm = defineProbe<DomTermI, number[]>({
  id: 'calculus.order-of-small-terms/dominant-term', concept: 'calculus.order-of-small-terms', pattern: 'pick-picture', prompt: 'Pick each series hugging its dashed parabola near 0.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const cs = Array.from({ length: 4 }, () => [r.pick([0, 0, 1, -1, 2]), r.int(1, 3), r.pick([-4, -1, 0, 1, 3, 5])] as [number, number, number]);
      const z = cs.filter((c) => c[0] === 0).length;
      if (z >= 1 && z <= 3 && new Set(cs.map(series)).size === 4) return { cs };
    }
  },
  scene: () => scene2([-0.3, -0.5, 1.6, 1.3], seg([0, 0], [1.2, 0], 'fixed', 1.5), seg([0, -0.2], [0, 1.15], 'fixed', 1.5),
    { k: 'curve', f: (x: number) => x, from: 0, to: 1, role: 'given', width: 2 },
    { k: 'curve', f: (x: number) => x * x, from: 0, to: 1, role: 'accent', width: 2 },
    { k: 'curve', f: (x: number) => x ** 3, from: 0, to: 1, role: 'fixed', width: 2 },
    txt([1.15, 1.0], 'ε', 'given', 16), txt([1.2, 0.75], 'ε²', 'accent', 16), txt([1.2, 0.45], 'ε³', 'fixed', 16), txt([1.2, -0.3], 'ε', 'fixed', 14)),
  widget: ({ cs }) => ({ k: 'pick', options: cs.map(domCard) }),
  truth: ({ cs }) => cs.map((c, k) => (c[0] === 0 ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0.65, 1.2], 'no ε term', 17)],
  hints: () => [
    [ring([0.08, 0.04], 0.15)],
    [note([0.6, 1.2], 'lowest power wins')],
    [note([0.6, -0.35], 'ε beats ε² there')],
    [seg([0.1, 0], [0.1, 0.1], 'hint', 3), note([0.45, 0.25], '0.1 vs 0.01')],
  ],
  misconceptions: [
    { test: (p, { cs }) => p.some((k) => cs[k]![0] !== 0), hint: () => [note([0.6, 1.2], 'an ε term outgrows ε²')] },
    { test: (p, { cs }) => cs.some((c, k) => c[0] === 0 && !p.includes(k)), hint: () => [note([0.6, 1.2], 'ε³ fades fastest near 0')] },
  ],
});

// ═════════════════════════ kinematics.absolute-link-angles ═════════════════════════
const LL = [1.6, 1.3, 1.0] as const;
const armPts = (ph: readonly number[]): V2[] => {
  const pts: V2[] = [[0, 0]];
  ph.forEach((a, k) => pts.push(add(pts[k]!, scale([Math.cos(a), Math.sin(a)], LL[k]!))));
  return pts;
};
const viewOf = (pts: readonly P2[], pad = 1.4): [number, number, number, number] => {
  const xs = pts.map((p) => p[0]!), ys = pts.map((p) => p[1]!);
  return [Math.min(...xs) - pad, Math.min(...ys) - pad, Math.max(...xs) + pad, Math.max(...ys) + pad];
};
const absArcs = (pts: readonly V2[], ph: readonly number[], role: Role = 'accent'): El2[] => ph.flatMap((a, k) => [
  seg(pts[k]!, add(pts[k]!, [0.7, 0]), 'fixed', 1.2, true),
  arcEl(pts[k]!, 0.45 + 0.05 * k, Math.min(0, wrap(a)), Math.max(0, wrap(a)), role, `φ${['₁', '₂', '₃'][k]}`, 1.8),
]);
interface AbsI { ph: [number, number, number] }
const genAbs = (r: Rng): AbsI => {
  for (;;) {
    const p1 = r.pick([15, 30, 45, 60]) * DEG, p2 = p1 + r.pick([-75, -60, -45, 45, 60, 75, 90]) * DEG, p3 = p2 + r.pick([-90, -60, -45, 45, 60, 90]) * DEG;
    const pts = armPts([p1, p2, p3]);
    if (norm(pts[3]!) > 1.2 && Math.abs(wrap(p2)) > 10 * DEG) return { ph: [p1, p2, p3] };
  }
};

// 1. Only φ₂ changes: draw the tip velocity.
const phi2Vel = defineProbe<AbsI, V2>({
  id: 'kinematics.absolute-link-angles/phi2-velocity', concept: 'kinematics.absolute-link-angles', pattern: 'place-vector', prompt: 'Only φ₂ grows: draw the tip velocity.', difficulty: 3,
  generate: genAbs,
  scene: ({ ph }) => {
    const pts = armPts(ph), v = viewOf([...pts, add(pts[3]!, [1.4, 1.4]), add(pts[3]!, [-1.4, -1.4])]);
    return scene2(v, { k: 'grid', step: 1, role: 'fixed' }, { k: 'arm', pts, role: 'given', width: 5 }, ...absArcs(pts, ph), txt([v[0] + 1.3, v[3] - 0.4], 'φ̇₂ = 1', 'accent', 16));
  },
  widget: ({ ph }) => ({ k: 'vector', from: armPts(ph)[3]!, snap: 0.1 }),
  tolerance: 0.2,
  judge: (p, { ph }) => { const t = add(armPts(ph)[3]!, scale(perp([Math.cos(ph[1]), Math.sin(ph[1])]), LL[1])); const e = norm(sub(p, t)); return { ok: e <= 0.2, err: e }; },
  truth: ({ ph }) => add(armPts(ph)[3]!, scale(perp([Math.cos(ph[1]), Math.sin(ph[1])]), LL[1])),
  reveal: ({ ph }) => {
    const pts = armPts(ph), t = add(pts[3]!, scale(perp([Math.cos(ph[1]), Math.sin(ph[1])]), LL[1]));
    return [truthArrow(pts[3]!, t, 'l₂(−sin φ₂, cos φ₂)')];
  },
  hints: ({ ph }) => {
    const pts = armPts(ph), g = armPts([ph[0], ph[1] + 20 * DEG, ph[2]]);
    return [
      [ring(scale(add(pts[1]!, pts[2]!), 0.5), LL[1] / 2 + 0.15)],
      [note(add(pts[3]!, [0, -0.7]), 'link 3 keeps heading')],
      [{ k: 'arm', pts: g, role: 'hint', width: 3, dash: true, base: false }],
      [arr(pts[3]!, add(pts[3]!, sub(pts[2]!, pts[1]!)), 'hint', 2), note(add(pts[3]!, scale(sub(pts[2]!, pts[1]!), 1.2)), 'turn this 90°')],
    ];
  },
  misconceptions: [
    { test: (p, { ph }) => { const pts = armPts(ph); return norm(sub(p, add(pts[3]!, perp(sub(pts[3]!, pts[1]!))))) < 0.3; }, hint: ({ ph }) => [note(add(armPts(ph)[3]!, [0, 0.8]), 'that is relative θ₂')] },
    { test: (p, { ph }) => { const pts = armPts(ph); return norm(sub(p, sub(pts[3]!, scale(perp([Math.cos(ph[1]), Math.sin(ph[1])]), LL[1])))) < 0.3; }, hint: ({ ph }) => [note(add(armPts(ph)[3]!, [0, 0.8]), 'φ₂ grows counter-clockwise')] },
  ],
});

// 2. Which picture shows only φ₂ changing?
type Motion = 'abs2' | 'rel2' | 'only3' | 'abs1';
interface WhichI extends AbsI { opts: Motion[] }
const moved = (ph: readonly number[], m: Motion): number[] => {
  const d = 35 * DEG;
  switch (m) {
    case 'abs2': return [ph[0]!, ph[1]! + d, ph[2]!];
    case 'rel2': return [ph[0]!, ph[1]! + d, ph[2]! + d];
    case 'only3': return [ph[0]!, ph[1]!, ph[2]! + d];
    case 'abs1': return [ph[0]! + d, ph[1]!, ph[2]!];
  }
};
const whichMotion = defineProbe<WhichI, number>({
  id: 'kinematics.absolute-link-angles/which-motion', concept: 'kinematics.absolute-link-angles', pattern: 'pick-picture', prompt: 'Which picture shows only φ₂ changing?', difficulty: 2,
  generate: (r) => ({ ...genAbs(r), opts: r.shuffle(['abs2', 'rel2', 'only3', 'abs1'] as Motion[]) }),
  scene: ({ ph }) => {
    const pts = armPts(ph);
    return scene2(viewOf(pts), { k: 'grid', step: 1, role: 'fixed' }, { k: 'arm', pts, role: 'given', width: 5 }, ...absArcs(pts, ph));
  },
  widget: ({ ph, opts }) => {
    const all = opts.flatMap((m) => armPts(moved(ph, m))).concat(armPts(ph));
    const v = viewOf(all, 0.5);
    return { k: 'choice', tall: true, options: opts.map((m) => scene2(v, { k: 'arm', pts: armPts(ph), role: 'fixed', width: 3, opacity: 0.5 }, { k: 'arm', pts: armPts(moved(ph, m)), role: 'given', width: 4 })) };
  },
  truth: ({ opts }) => opts.indexOf('abs2'),
  reveal: ({ ph }) => [{ k: 'arm', pts: armPts(moved(ph, 'abs2')), role: 'truth', width: 4 }],
  hints: ({ ph }) => {
    const pts = armPts(ph);
    return [
      [ring(pts[2]!, 0.6)],
      [note(add(pts[2]!, [0.9, 0.6]), 'φ₃ from horizontal')],
      [note(add(pts[3]!, [0, 0.6]), 'link 3 keeps heading')],
      [note(add(pts[1]!, [0.6, -0.5]), 'link 1 stays')],
    ];
  },
  misconceptions: [
    { test: (p, { opts }) => opts[p] === 'rel2', hint: ({ ph }) => [note(add(armPts(ph)[3]!, [0, 1.0]), 'that is θ₂ changing')] },
    { test: (p, { opts }) => opts[p] === 'only3', hint: ({ ph }) => [note(add(armPts(ph)[3]!, [0, 1.0]), 'link 2 must turn')] },
    { test: (p, { opts }) => opts[p] === 'abs1', hint: ({ ph }) => [note(add(armPts(ph)[3]!, [0, 1.0]), 'link 1 stays put')] },
  ],
});

// ═════════════════════════ kinematics.scara-ik: how many elbow poses? ═════════════════════════
type Reach = 'in' | 'outer' | 'inner' | 'out' | 'hole';
interface ReachI { l1: number; l2: number; d: number; a: number; kind: Reach }
const reachCount = ({ l1, l2, d }: ReachI) => {
  const lo = Math.abs(l1 - l2), hi = l1 + l2, eps = 1e-9;
  if (d > hi + eps || d < lo - eps) return 0;
  if (Math.abs(d - hi) < eps || Math.abs(d - lo) < eps) return 1;
  return 2;
};
const elbows = ({ l1, l2, d, a }: ReachI): V2[] => {
  const x = (d * d + l1 * l1 - l2 * l2) / (2 * d), h2 = l1 * l1 - x * x, h = Math.sqrt(Math.max(0, h2));
  const u: V2 = [Math.cos(a), Math.sin(a)], w = perp(u), base = scale(u, x);
  return h < 1e-6 ? [base] : [add(base, scale(w, h)), sub(base, scale(w, h))];
};
const howMany = defineProbe<ReachI, number>({
  id: 'kinematics.scara-ik/how-many', concept: 'kinematics.scara-ik', pattern: 'count', prompt: 'How many elbow poses reach the target?', difficulty: 2,
  generate: (r) => {
    const l1 = r.pick([2, 2.5, 3]), l2 = r.pick([1, 1.5]), kind = r.pick(['in', 'in', 'outer', 'inner', 'out', 'hole'] as Reach[]);
    const lo = l1 - l2, hi = l1 + l2;
    const d = kind === 'in' ? Math.round(r.uniform(lo + 0.4, hi - 0.4) * 10) / 10 : kind === 'outer' ? hi : kind === 'inner' ? lo : kind === 'out' ? hi + r.pick([0.5, 0.8]) : Math.round(lo * 0.4 * 10) / 10;
    return { l1, l2, d, a: r.pick([20, 50, 110, 150, 200, 300]) * DEG, kind };
  },
  scene: (i) => {
    const tgt = P(i.a, i.d), R = i.l1 + i.l2 + 1.4;
    return scene2([-R, -R, R + 2.6, R], { k: 'grid', step: 1, role: 'fixed' }, pt([0, 0], 'given', 9, 'base'), pt(tgt, 'accent', 9, 'target'),
      seg([R - 0.2, R - 0.8], [R - 0.2 + i.l1, R - 0.8], 'given', 5), txt([R + i.l1 / 2 - 0.2, R - 0.4], `l₁ = ${i.l1}`, 'given', 15),
      seg([R - 0.2, R - 1.8], [R - 0.2 + i.l2, R - 1.8], 'given', 5), txt([R + i.l2 / 2 - 0.2, R - 1.4], `l₂ = ${i.l2}`, 'given', 15));
  },
  widget: () => ({ k: 'count', max: 4, start: 3 }),
  truth: reachCount,
  reveal: (i) => [
    ...(reachCount(i) > 0 ? elbows(i).map((e): El2 => ({ k: 'arm', pts: [[0, 0], e, P(i.a, i.d)], role: 'truth', width: 3 })) : []),
    truthText([0, -i.l1 - i.l2 - 0.9], `${reachCount(i)} poses`, 18),
  ],
  hints: (i) => [
    [ring(P(i.a, i.d), 0.4)],
    [circ([0, 0], i.l1, 'hint', true), note(P(i.a + PI / 2, i.l1 + 0.4), 'elbow on here')],
    [circ(P(i.a, i.d), i.l2, 'hint', true), note(add(P(i.a, i.d), [0, i.l2 + 0.4]), 'and on here')],
    [note([0, -i.l1 - i.l2 - 0.9], 'count the crossings')],
  ],
  misconceptions: [
    { test: (p, i) => p === 2 && reachCount(i) === 1, hint: () => [note([0, 0.8], 'just touching: one elbow')] },
    { test: (p, i) => p === 1 && reachCount(i) === 2, hint: () => [note([0, 0.8], 'the elbow can mirror')] },
    { test: (p, i) => p > 0 && reachCount(i) === 0, hint: () => [note([0, 0.8], 'the circles never meet')] },
  ],
});

// ═════════════════════════ trig.inverse-trig: arctan picks the right half ═════════════════════════
interface AtI { m: number }
const arctanSlope = defineProbe<AtI, number>({
  id: 'trig.inverse-trig/arctan-slope', concept: 'trig.inverse-trig', pattern: 'set-angle', prompt: 'Aim the ray at the arctan angle.', difficulty: 2,
  generate: (r) => ({ m: r.pick([-3, -2, -1, -0.5, 0.5, 1, 2, 3]) }),
  scene: ({ m }) => scene2([-3.4, -3.4, 3.4, 3.4], { k: 'grid', step: 1, role: 'fixed', labels: 1 }, circ([0, 0], 1, 'fixed', true, false, 1.5),
    txt([-1.9, 3.0], `arctan(${n(m)})`, 'accent', 19)),
  widget: () => ({ k: 'angle', center: [0, 0], radius: 2.6, start: 0, snap: 5 * DEG }),
  judge: (p, { m }) => { const e = Math.abs(wrap(p) - Math.atan(m)); return { ok: e <= 4 * DEG, err: e }; },
  truth: ({ m }) => Math.atan(m),
  reveal: ({ m }) => [{ k: 'segment', a: [0, 0], b: P(Math.atan(m), 3), role: 'truth', width: 3 }, truthText(P(Math.atan(m) - 0.35, 2.3), `${n(Math.atan(m) / DEG, 1)}°`, 17)],
  hints: ({ m }) => {
    const lo = Math.abs(m) > 1 ? 45 : Math.abs(m) < 1 ? 0 : 30, hi = Math.abs(m) > 1 ? 90 : Math.abs(m) < 1 ? 45 : 60, s = Math.sign(m);
    return [
      [ring([1, 0], 0.3), note([1, -0.5], 'run 1')],
      [nudge([1.6, 0], [1.6, s * 1.2], m > 0 ? 'rise up' : 'rise down')],
      [arcEl([0, 0], 2.2, s > 0 ? lo * DEG : -hi * DEG, s > 0 ? hi * DEG : -lo * DEG, 'hint', undefined, 6)],
      [poly([[0, 0], [1, 0], [1, m]], 'hint', 2, true, false, true), note([1.6, m / 2], `rise ${n(m)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { m }) => Math.abs(angleDiff(p, Math.atan(m) + PI)) < 6 * DEG, hint: () => [note([-1.8, 2.4], 'arctan: right half only')] },
    { test: (p, { m }) => Math.abs(wrap(p) + Math.atan(m)) < 6 * DEG, hint: () => [note([-1.8, 2.4], 'mind the sign of m')] },
  ],
});

// ═════════════════════════ stability.lasalle: is the trap bounded? ═════════════════════════
// V = x₁² + k·x₂²/(1 + x₂²): {V ≤ c} is closed and bounded exactly for c < k.
interface TrapI { k: number }
const YM = 3.2;
const x2Of = (k: number, c: number, x1: number) => { const s = (c - x1 * x1) / k; return s >= 1 ? Infinity : Math.sqrt(Math.max(0, s / (1 - s))); };
const levelEls = (k: number, c: number, role: Role, width = 1.8): El2[] => {
  const N = 120, rc = Math.sqrt(c), up: V2[][] = [[]];
  for (let j = 0; j <= N; j++) {
    const x1 = -rc + (2 * rc * j) / N, y = x2Of(k, c, x1);
    if (y > YM) { if (up[up.length - 1]!.length) up.push([]); continue; }
    up[up.length - 1]!.push([x1, y]);
  }
  return up.filter((s) => s.length > 1).flatMap((s) => [poly(s, role, width), poly(s.map(([x, y]) => [x, -y]), role, width)]);
};
const boundedTrap = defineProbe<TrapI, number>({
  id: 'stability.lasalle/bounded-trap', concept: 'stability.lasalle', pattern: 'set-value', prompt: 'Set the c where the trap stops closing.', difficulty: 4,
  generate: (r) => ({ k: r.pick([0.5, 0.75, 1, 1.25, 1.5, 2]) }),
  scene: ({ k }) => {
    const cs = [0.25, 0.5, 1, 1.5, 2, 2.5].filter((c) => Math.abs(c - k) > 0.1);
    return scene2([-2.4, -YM, 3.4, YM], seg([-2.3, 0], [2.3, 0], 'fixed', 1), seg([0, -YM], [0, YM], 'fixed', 1),
      ...cs.flatMap((c, j) => [...levelEls(k, c, 'given'), txt([Math.sqrt(c) + 0.12, j % 2 ? -0.3 : 0.3], n(c), 'given', 12)]),
      txt([2.6, 2.9], `V = x₁² + ${n(k)}·x₂²/(1 + x₂²)`, 'given', 13));
  },
  widget: () => ({ k: 'value', min: 0, max: 2.5, step: 0.05, display: 'slider', start: 0 }),
  tolerance: 0.05 + 1e-9,
  truth: ({ k }) => k,
  live: ({ k }, p) => (p > 0.01 ? levelEls(k, p, 'pred', 3) : []),
  reveal: ({ k }) => [...levelEls(k, k - 0.02, 'truth', 3), truthText([2.6, -2.8], `c < ${n(k)}`, 18)],
  hints: ({ k }) => {
    const c = [0.25, 0.5, 1, 1.5, 2, 2.5].find((c) => c > k + 0.1) ?? 2.5, xa = Math.sqrt(Math.max(0, c - k));
    return [
      [ring([0, YM - 0.4], 0.45)],
      [note([2.6, 2.2], 'must close up')],
      [note([2.6, 1.6], 'x₂²/(1 + x₂²) < 1')],
      [seg([xa, -YM], [xa, YM], 'hint', 1.5, true), seg([-xa, -YM], [-xa, YM], 'hint', 1.5, true), note([2.6, 1.0], `c = ${n(c)}: open`)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => p > k + 0.05, hint: () => [note([2.6, -2.2], 'that set runs off')] },
    { test: (p, { k }) => p < k - 0.2, hint: () => [note([2.6, -2.2], 'still closed a bit higher')] },
  ],
});

// ═════════════════════════ constraints.rolling-disk-dynamics: three energies ═════════════════════════
interface DiskI { m: number; Ia: number; Iv: number; wp: number; wt: number; th: number }
const parts = (i: DiskI): [number, number, number] => [0.5 * i.m * i.wp * i.wp, 0.5 * i.Ia * i.wp * i.wp, 0.5 * i.Iv * i.wt * i.wt];  // ρ = 1
const BS = 0.25;
const energyBars = defineProbe<DiskI, number>({
  id: 'constraints.rolling-disk-dynamics/energy-bars', concept: 'constraints.rolling-disk-dynamics', pattern: 'set-value', prompt: 'Set the rolling disk’s kinetic energy.', difficulty: 3,
  generate: (r) => ({ m: r.int(1, 2), Ia: r.int(1, 2), Iv: r.int(1, 2), wp: r.int(1, 3), wt: r.int(1, 2), th: r.pick([0, 30, 60, 120]) * DEG }),
  scene: (i) => {
    const u: V2 = [Math.cos(i.th), Math.sin(i.th)], c: V2 = [-1.5, 0];
    return scene2([-4.2, -3, 4.4, 3.4], { k: 'grid', step: 1, role: 'fixed' },
      seg(sub(c, scale(u, 1)), add(c, scale(u, 1)), 'given', 7), pt(c, 'given', 6),
      arr(c, add(c, scale(u, i.wp)), 'accent', 2.5, 'v = ρφ̇'), arcEl(c, 0.6, i.th + 0.4, i.th + 2.4, 'accent', 'θ̇'),
      txt([2.6, 2.9], `m = ${i.m}, ρ = 1`, 'given', 15), txt([2.6, 2.3], `I_a = ${i.Ia}, I_v = ${n(i.Iv)}`, 'given', 15),
      txt([2.6, 1.7], `φ̇ = ${i.wp}, θ̇ = ${i.wt}`, 'given', 15), seg([1.2, -2.6], [4.2, -2.6], 'fixed', 1.5));
  },
  widget: () => ({ k: 'value', min: 0, max: 25, step: 0.5, display: 'slider', start: 0 }),
  truth: (i) => parts(i).reduce((a, b) => a + b, 0),
  live: (_i, p) => [bar(3.6, p * BS, 'pred', 0.6, -2.6)],
  reveal: (i) => {
    const [a, b, c] = parts(i);
    return [bar(2.0, a * BS, 'truth', 0.5, -2.6), bar(2.0, b * BS, 'truth', 0.5, -2.6 + a * BS), bar(2.0, c * BS, 'truth', 0.5, -2.6 + (a + b) * BS),
      truthText([2.4, 1.1], `${n(a)} + ${n(b)} + ${n(c)}`, 16)];
  },
  hints: (i) => {
    const [a, b] = parts(i);
    return [
      [ring([-1.5, 0], 0.4)],
      [note([2.6, 1.1], 'three energies')],
      [bar(1.4, a * BS, 'hint', 0.4, -2.6), note([1.4, -2.6 + a * BS + 0.3], `centre ${n(a)}`)],
      [bar(1.4, b * BS, 'hint', 0.4, -2.6 + a * BS), note([0.5, -2.6 + (a + b) * BS + 0.3], `roll ${n(b)}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const [, b, c] = parts(i); return p === b + c; }, hint: () => [note([-1.5, -1.5], 'the centre moves too')] },
    { test: (p, i) => { const [a, b] = parts(i); return p === a + b; }, hint: () => [note([-1.5, -1.5], 'turning stores energy')] },
    { test: (p, i) => { const [a, , c] = parts(i); return p === a + c; }, hint: () => [note([-1.5, -1.5], 'the wheel also spins')] },
  ],
});

export const probes = [landingHops, dotRects, triangles, nextDot, dominoes, staircase, discArea, discScale, invSizes, spinPlanes,
  shrinkBars, dominantTerm, phi2Vel, whichMotion, howMany, arctanSlope, boundedTrap, energyBars];
