// Arithmetic, second probe per concept. Each one looks at the concept from a different
// angle than 00-arith.ts (a different picture and, where it helps, a different widget).
import {
  defineProbe, lineScene, scene2, hop, hops, pile, ring, nudge, bracket, note, mark,
  truthPoint, truthText, truthArrow, distinct, scramble, shuffled, box, n, type El2, type V2, type Scene2,
} from '../kit.ts';

const sum = (xs: readonly number[]) => xs.reduce((s, x) => s + x, 0);
/** A closed rectangle [x0, x1] × [y0, y1]. */
const rect = (x0: number, y0: number, x1: number, y1: number, role: El2['role'], fill = false, width = 2): El2 =>
  ({ k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, fill, role, width });
const SUP = '⁰¹²³⁴⁵⁶⁷⁸⁹';
const sup = (k: number) => String(k).split('').map((c) => SUP[Number(c)]).join('');
const paren = (x: number) => (x < 0 ? `(${n(x)})` : n(x));

// ───────────── number line: read a position on an unlabelled stretch ─────────────
const linePlace = defineProbe<{ L: number; x: number }, number>({
  id: 'arith.number-line/place', concept: 'arith.number-line', pattern: 'place-point', prompt: 'Place the number on the line.', difficulty: 1,
  generate: (r) => { const L = 10 * r.int(1, 8); return { L, x: L + r.int(1, 9) }; },
  scene: ({ L, x }) => scene2([L - 0.8, -2.2, L + 10.8, 2.6],
    { k: 'numberline', from: L, to: L + 10, step: 1, role: 'fixed', labels: false },
    { k: 'text', at: [L, -0.55], text: String(L), size: 18 },
    { k: 'text', at: [L + 10, -0.55], text: String(L + 10), size: 18 },
    { k: 'text', at: [L + 5, 1.9], text: String(x), size: 30 }),
  widget: ({ L }) => ({ k: 'value', min: L, max: L + 10, step: 1, start: L, display: 'numberline' }),
  truth: ({ x }) => x,
  reveal: ({ L, x }) => [{ k: 'interval', a: L, b: x, y: 0.8, role: 'truth' }, truthText([(L + x) / 2, 1.3], `+${x - L}`, 16), truthPoint([x, 0], String(x))],
  hints: ({ L, x }) => [
    [ring([L, -0.3], 0.55)],                                                       // H1: start from the labelled end
    [nudge([L, 0.9], [L + 2.5, 0.9], 'count up')],                                  // H2: bigger is to the right
    [bracket(Math.max(L, x - 2), Math.min(L + 10, x + 2)), mark([L + 5, 0], String(L + 5))], // H3: narrow it
    Array.from({ length: 9 }, (_, k): El2 => note([L + k + 1, -0.55], String(L + k + 1), 12)), // H4: each tick is 1
  ],
  misconceptions: [
    { test: (p, { L, x }) => p === 2 * L + 10 - x && x !== L + 5, hint: ({ L }) => [note([L + 5, -1.3], 'count from left')] },
    { test: (p, { x }) => Math.abs(p - x) === 1, hint: ({ L }) => [note([L + 5, -1.9], 'each gap = 1')] },
  ],
});

// ───────────── absolute value: order by distance from zero ─────────────
const absOrder = defineProbe<{ xs: number[]; shown: number[] }, number[]>({
  id: 'arith.absolute-value/order-distance', concept: 'arith.absolute-value', pattern: 'order-steps', prompt: 'Order by distance from 0, nearest first.', difficulty: 2,
  generate: (r) => {
    let xs: number[];
    const byVal = (a: number[]) => [...a].sort((p, q) => p - q).join();
    const byAbs = (a: number[]) => [...a].sort((p, q) => Math.abs(p) - Math.abs(q)).join();
    do xs = distinct(r, 4, 1, 9).map((v) => r.sign() * v); while (byVal(xs) === byAbs(xs) || xs.filter((v) => v < 0).length < 2);
    let shown: number[];
    do shown = scramble(r, 4); while (shown.every((k, j) => j === 0 || Math.abs(xs[shown[j - 1]!]!) < Math.abs(xs[k]!)));
    return { xs, shown };
  },
  scene: ({ xs }) => lineScene(-10, 10,
    ...xs.map((x): El2 => ({ k: 'point', at: [x, 0], role: 'given', size: 8, label: n(x) })),
    { k: 'text', at: [0, 2.25], text: '|x|', size: 24 }),
  widget: ({ xs, shown }) => ({ k: 'order', tiles: shown.map((k) => n(xs[k]!)) }),
  truth: ({ xs, shown }) => shown.map((_, j) => j).sort((a, b) => Math.abs(xs[shown[a]!]!) - Math.abs(xs[shown[b]!]!)),
  reveal: ({ xs }) => {
    const rank = [...xs].sort((a, b) => Math.abs(a) - Math.abs(b));
    return rank.flatMap((x, k): El2[] => [
      { k: 'interval', a: Math.min(0, x), b: Math.max(0, x), y: 0.6 + k * 0.3, role: 'truth' },
      truthText([x + Math.sign(x) * 0.6, 0.6 + k * 0.3], String(Math.abs(x)), 13),
    ]);
  },
  hints: ({ xs }) => {
    const near = xs.reduce((a, b) => (Math.abs(b) < Math.abs(a) ? b : a));
    return [
      [ring([0, 0])],
      [nudge([0, -1.1], [-3, -1.1]), nudge([0, -1.1], [3, -1.1]), note([0, -1.75], 'both sides count')],
      [mark([near, 0]), note([near, 1.25], 'nearest', 14)],
      // H4: flip each negative onto the right side — same distance, now easy to compare
      xs.filter((x) => x < 0).map((x): El2 => mark([-x, 0], `|${n(x)}|`)),
    ];
  },
  misconceptions: [{
    test: (p, { xs, shown }) => p.map((j) => xs[shown[j]!]!).every((v, k, a) => k === 0 || a[k - 1]! < v),
    hint: () => [note([6, 2.0], 'distance, not value')],
  }],
});

// ───────────── compare: where is x greater (or less) than a? ─────────────
const compareRegion = defineProbe<{ a: number; gt: boolean }, [number, number]>({
  id: 'arith.compare/region', concept: 'arith.compare', pattern: 'mark-interval', prompt: 'Mark every x that makes it true.', difficulty: 2,
  generate: (r) => ({ a: r.int(-7, 7), gt: r() < 0.5 }),
  scene: ({ a, gt }) => lineScene(-10, 10,
    { k: 'point', at: [a, 0], role: 'given', size: 8, label: n(a) },
    { k: 'text', at: [0, 1.9], text: `x ${gt ? '>' : '<'} ${n(a)}`, size: 26 }),
  widget: () => ({ k: 'interval', min: -10, max: 10, step: 1 }),
  truth: ({ a, gt }) => (gt ? [a, 10] : [-10, a]),
  // x > a: the boundary may sit on a (open end) or on the first whole number past it.
  judge: ([lo, hi], { a, gt }) => {
    const e = gt
      ? Math.max(Math.min(Math.abs(lo - a), Math.abs(lo - (a + 1))), Math.abs(hi - 10))
      : Math.max(Math.abs(lo + 10), Math.min(Math.abs(hi - a), Math.abs(hi - (a - 1))));
    return { ok: e <= 0.5, err: e };
  },
  reveal: ({ a, gt }) => [
    // drawn above the line (not hidden under the learner's interval); the arrow says "and on forever"
    // open circle at a (a itself is not included), arrow running off the end of the line
    truthArrow([a + (gt ? 0.2 : -0.2), 0.7], [gt ? 10.75 : -10.75, 0.7]),
    { k: 'circle', c: [a, 0.7], r: 0.2, role: 'truth', width: 3 },
    truthText([gt ? (a + 10) / 2 : (a - 10) / 2, 1.35], gt ? 'all greater' : 'all less', 16),
  ],
  hints: ({ a, gt }) => {
    const s = gt ? 1 : -1, t = a + 2 * s, u = a - 2 * s;
    return [
      [ring([a, 0])],
      [nudge([a, 0.9], [a + 3 * s, 0.9], gt ? 'greater' : 'less')],
      [mark([t, 0]), note([t, -1.2], `${n(t)} ${gt ? '>' : '<'} ${n(a)} ✓`, 15)],
      [mark([u, 0]), note([u, -1.2], `${n(u)} ${gt ? '>' : '<'} ${n(a)} ✗`, 15)],
    ];
  },
  misconceptions: [{
    test: ([lo, hi], { a, gt }) => (gt ? Math.abs(lo + 10) <= 0.5 && Math.abs(hi - a) <= 1 : Math.abs(lo - a) <= 1 && Math.abs(hi - 10) <= 0.5),
    hint: ({ gt }) => [note([0, -1.9], gt ? 'greater = right' : 'less = left')],
  }],
});

// ───────────── divide: how many equal hops fit? ─────────────
const divHops = defineProbe<{ d: number; q: number; hi: number }, number>({
  id: 'arith.divide/hops-fit', concept: 'arith.divide', pattern: 'count', prompt: 'How many hops reach the dot?', difficulty: 1,
  generate: (r) => {
    const d = r.int(2, 5), q = r.int(2, Math.min(7, Math.floor(30 / d)));
    return { d, q, hi: Math.min(30, Math.ceil((d * q + 1) / 5) * 5) };
  },
  scene: ({ d, q, hi }) => lineScene(0, hi,
    ...hop(0, d, 'given', `+${d}`),
    { k: 'point', at: [d * q, 0], role: 'given', size: 9, label: 'here' },
    { k: 'text', at: [hi / 2, 2.2], text: `${d * q} ÷ ${d}`, size: 24 }),
  widget: () => ({ k: 'count', max: 15, start: 0 }),
  truth: ({ q }) => q,
  reveal: ({ d, q, hi }) => [...hops(0, d, q, 'truth'), truthText([hi / 2, -1.5], `${d * q} ÷ ${d} = ${q}`, 20)],
  hints: ({ d, q, hi }) => [
    [ring([d * q, 0])],
    [nudge([0, -0.9], [Math.min(2 * d, d * q), -0.9], 'same hops')],
    [note([hi / 2, -1.5], `${d} × ? = ${d * q}`)],
    [...hops(d, d, Math.min(2, q - 2), 'hint'), mark([d, 0]), mark([2 * d, 0])],
  ],
  misconceptions: [
    { test: (v, { d, q }) => v === d * q - d, hint: ({ hi }) => [note([hi / 2, -2.0], 'count the hops')] },
    { test: (v, { q }) => v === q + 1, hint: ({ hi }) => [note([hi / 2, -2.0], 'hops, not stops')] },
  ],
});

// ───────────── sign rules: continue the pattern past zero ─────────────
const signPattern = defineProbe<{ m: number; kt: number }, number>({
  id: 'arith.signed-multiply/pattern', concept: 'arith.signed-multiply', pattern: 'place-point', prompt: 'Keep the pattern going. Where?', difficulty: 3,
  generate: (r) => {
    const m = r.sign() * r.int(2, 4);
    return { m, kt: r.pick([-2, -3].filter((k) => Math.abs(k * m) <= 9)) };
  },
  scene: ({ m, kt }) => {
    const step = -m, lbl = `${step > 0 ? '+' : '−'}${Math.abs(step)}`;
    return lineScene(-10, 10,
      ...hop(2 * m, m, 'fixed', lbl), ...hop(m, 0, 'fixed', lbl),
      ...[2, 1, 0].flatMap((k): El2[] => [
        { k: 'point', at: [k * m, 0], role: 'given', size: 7 },
        { k: 'text', at: [k * m, -1.1], text: `${k}×${paren(m)}`, size: 14 },
      ]),
      { k: 'text', at: [0, 2.1], text: `${n(kt)} × ${paren(m)} = ?`, size: 24, role: 'accent' });
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: -10, display: 'numberline' }), // not on the given 0×m dot at 0
  truth: ({ m, kt }) => kt * m,
  reveal: ({ m, kt }) => [...hops(0, -m, -kt, 'truth'), truthPoint([kt * m, 0], n(kt * m))],
  hints: ({ m, kt }) => [
    [ring([0, 0])],
    [nudge([0, -1.75], [-Math.sign(m) * 2.5, -1.75], `${-m > 0 ? '+' : '−'}${Math.abs(m)} each`)],
    [bracket(kt * m > 0 ? 0 : -10, kt * m > 0 ? 10 : 0)],
    [...hop(0, -m, 'hint'), note([-m, -1.1], `−1×${paren(m)}`, 14)],
  ],
  misconceptions: [{ test: (v, { m, kt }) => v === -kt * m, hint: ({ m }) => [note([-Math.sign(m) * 6, 1.1], 'pattern keeps going')] }],
});

// ───────────── fractions: name a point past 1 ─────────────
const fracName = defineProbe<{ d: number; p: number }, number>({
  id: 'arith.fractions/name-point', concept: 'arith.fractions', pattern: 'count', prompt: 'How many parts up to the dot?', difficulty: 2,
  generate: (r) => {
    const d = r.pick([2, 3, 4, 5, 6]);
    let p = 0; do p = r.int(1, 3 * d - 1); while (p % d === 0);
    return { d, p };
  },
  scene: ({ d, p }) => scene2([-0.3, -1.15, 3.3, 1.4],
    { k: 'numberline', from: 0, to: 3, step: 1 / d, role: 'fixed', labels: false },
    ...[0, 1, 2, 3].flatMap((w): El2[] => [
      { k: 'segment', a: [w, -0.1], b: [w, 0.1], role: 'given', width: 2.5 },
      { k: 'text', at: [w, -0.32], text: String(w), size: 16 },
    ]),
    // no shaded cells: the learner counts the 1/d steps from 0 themselves
    { k: 'point', at: [p / d, 0], role: 'given', size: 8 },
    { k: 'text', at: [p / d, 0.85], text: `? / ${d}`, size: 22 }),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ p }) => p,
  reveal: ({ d, p }) => [
    ...Array.from({ length: p }, (_, k): El2 => rect(k / d, 0.3, (k + 1) / d, 0.55, 'truth', true, 1.5)),
    truthPoint([p / d, 0]), truthText([p / d, 1.2], `= ${p}/${d}`, 20),
  ],
  hints: ({ d, p }) => [
    [rect(0, -0.18, 1, 0.18, 'hint', false, 3)],                                                     // H1: look at one whole
    [...Array.from({ length: d }, (_, k): El2 => rect(k / d, 0.3, (k + 1) / d, 0.55, 'hint', k % 2 === 0, 1.5)), note([0.5, -0.65], `${d} parts`, 14)], // H2: 1 = d parts
    [bracket(Math.floor(p / d), Math.floor(p / d) + 1)],                                                // H3: which whole
    [1, 2, 3].map((w) => note([w, -0.65], `${w * d}/${d}`, 14)),                                       // H4: wholes in parts
  ],
  misconceptions: [
    { test: (v, { d, p }) => p > d && v === p % d, hint: () => [note([1.5, 1.2], 'count from 0')] },
    { test: (v, { p }) => v === p + 1, hint: () => [note([1.5, -1.0], 'parts, not ticks')] },
  ],
});

// ───────────── fractions: equal fractions, same length ─────────────
// Top bar: d1 parts, p1 shaded. Bottom bar of the same length: d2 = m·d1 smaller parts.
// How many small parts cover the same length? p1/d1 = (p1·m)/d2.
type EqI = { d1: number; p1: number; m: number };
const EQ_L = 10;
const eqCells = (d: number, y0: number, y1: number, role: El2['role'], fillTo: number, width = 1.5) =>
  Array.from({ length: d }, (_, k): El2 => rect((EQ_L * k) / d, y0, (EQ_L * (k + 1)) / d, y1, k < fillTo ? role : 'fixed', k < fillTo, width));
const fracEqual = defineProbe<EqI, number>({
  id: 'arith.fractions/equal-parts', concept: 'arith.fractions', pattern: 'count', prompt: 'Shade the same length below.', difficulty: 2,
  generate: (r) => {
    const d1 = r.pick([2, 3, 4, 5, 6]);
    return { d1, p1: r.int(1, d1 - 1), m: r.int(2, Math.floor(12 / d1)) };
  },
  scene: ({ d1, p1, m }) => scene2([-0.6, -2.0, 12.4, 4.6],
    ...eqCells(d1, 2.2, 3.2, 'accent', p1, 2),
    ...eqCells(d1 * m, 0, 1, 'accent', 0),
    { k: 'text', at: [11.3, 2.7], text: `${p1}/${d1}`, size: 22 },
    { k: 'text', at: [11.3, 0.5], text: `?/${d1 * m}`, size: 22 }),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  live: ({ d1, m }, v) => Array.from({ length: Math.min(v, d1 * m) }, (_, k): El2 => rect((EQ_L * k) / (d1 * m), 0, (EQ_L * (k + 1)) / (d1 * m), 1, 'pred', true, 1.5)),
  truth: ({ p1, m }) => p1 * m,
  reveal: ({ d1, p1, m }) => { const x = (EQ_L * p1) / d1; return [
    { k: 'segment', a: [x, -0.3], b: [x, 3.5], role: 'truth', width: 3, dash: true },
    rect(0, 0, x, 1, 'truth', false, 3.5),
    truthText([EQ_L / 2, 4.0], `${p1}/${d1} = ${p1 * m}/${d1 * m}`, 22),
  ]; },
  hints: ({ d1, p1, m }) => { const x = (EQ_L * p1) / d1; return [
    [rect(-0.1, 2.1, x + 0.1, 3.3, 'hint', false, 3)],                                           // H1: this length
    [{ k: 'segment', a: [x, 2.1], b: [x, -0.2], role: 'hint', width: 2.5, dash: true }, note([x, -0.6], 'same edge', 14)], // H2: drop the edge
    Array.from({ length: d1 - 1 }, (_, k): El2 => ({ k: 'segment', a: [(EQ_L * (k + 1)) / d1, 2.2], b: [(EQ_L * (k + 1)) / d1, -0.15], role: 'hint', width: 2, dash: true })), // H3: every big part over the small ones
    // H4: one big part = m small ones (when only one part is shaded that IS the answer, so just start the count)
    p1 > 1 ? [rect(0, -0.1, EQ_L / d1, 1.1, 'hint', false, 3.5), note([EQ_L / (2 * d1), -1.3], `1 part = ${m}`, 14)]
      : [rect(0, -0.1, EQ_L / (d1 * m), 1.1, 'hint', false, 3.5), note([EQ_L / (2 * d1 * m), -1.3], 'count: 1, …', 14)],
  ]; },
  misconceptions: [
    { test: (v, { p1 }) => v === p1, hint: () => [note([EQ_L / 2, -1.8], 'smaller parts below')] },
    { test: (v, { d1, p1, m }) => v === p1 + d1 * m - d1, hint: () => [note([EQ_L / 2, -1.8], 'match the lengths')] },
  ],
});

// ───────────── decimals: read a hundred-square ─────────────
const decGrid = defineProbe<{ a: number; b: number }, number>({
  id: 'arith.decimals/hundred-grid', concept: 'arith.decimals', pattern: 'set-value', prompt: 'What decimal is shaded?', difficulty: 2,
  generate: (r) => ({ a: r.int(0, 8), b: r.int(1, 9) }),
  scene: ({ a, b }) => scene2([-1.2, -3.6, 11.2, 11.2],
    a > 0 && rect(0, 0, a, 10, 'accent', true, 1),
    rect(a, 0, a + 1, b, 'accent', true, 1),
    ...Array.from({ length: 11 }, (_, k): El2[] => [
      { k: 'segment', a: [k, 0], b: [k, 10], role: 'fixed', width: k % 10 === 0 ? 2.5 : 1 },
      { k: 'segment', a: [0, k], b: [10, k], role: 'fixed', width: k % 10 === 0 ? 2.5 : 1 },
    ]).flat(),
    { k: 'text', at: [5, -0.7], text: 'whole square = 1', size: 18 }),
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.01, display: 'slider', start: 0 }),
  truth: ({ a, b }) => Number(((10 * a + b) / 100).toFixed(2)),
  tolerance: 0.004,
  reveal: ({ a, b }) => [truthText([5, 10.6], `${10 * a + b}/100 = ${((10 * a + b) / 100).toFixed(2)}`, 22)],
  hints: ({ a, b }) => [
    [rect(0, 0, 1, 10, 'hint', false, 3.5)],
    [note([5, -1.45], '1 column = 0.1')],
    [note([5, -2.15], `between ${(a / 10).toFixed(1)} and ${((a + 1) / 10).toFixed(1)}`)],
    [
      ...Array.from({ length: a }, (_, k): El2 => note([k + 0.5, 10.4], ((k + 1) / 10).toFixed(1), 11)),
      note([a + 0.5, b - 0.5], '0.01', 11),
    ],
  ],
  misconceptions: [
    { test: (v, { a, b }) => a !== b && Math.abs(v - (10 * b + a) / 100) < 0.004, hint: () => [note([5, -2.85], 'columns are tenths')] },
    { test: (v, { a, b }) => Math.abs(v - (a + b) / 10) < 0.004 && b > 0, hint: () => [note([5, -3.4], 'one cell = 0.01')] },
  ],
});

// ───────────── order of operations: which machine follows the rules? ─────────────
// Three operations, so three machines can work in three different orders: the right one, plain
// left-to-right (or brackets ignored) and "+ before ×". A guess passes only one time in three.
type OpsI = { form: 0 | 1 | 2; a: number; b: number; c: number; d: number; kinds: number[]; answer: number };
type OpsMachine = { steps: string[]; R: number; why: string };
const eq = (x: number, op: string, y: number, z: number) => `${x} ${op} ${y} = ${z}`;
/** The expression and its machines: [right, wrong 1, wrong 2], each three steps. */
function opsSteps({ form, a, b, c, d }: { form: 0 | 1 | 2; a: number; b: number; c: number; d: number }): { expr: string; m: OpsMachine[]; key: string; rule: string } {
  if (form === 0) {          // a × b + c × d
    const ab = a * b, cd = c * d, s = b + c;
    return { expr: `${a} × ${b} + ${c} × ${d}`, key: 'spot the ×', rule: '× before +', m: [
      { steps: [eq(a, '×', b, ab), eq(c, '×', d, cd), eq(ab, '+', cd, ab + cd)], R: ab + cd, why: '' },
      { steps: [eq(a, '×', b, ab), eq(ab, '+', c, ab + c), eq(ab + c, '×', d, (ab + c) * d)], R: (ab + c) * d, why: 'not left-to-right' },
      { steps: [eq(b, '+', c, s), eq(a, '×', s, a * s), eq(a * s, '×', d, a * s * d)], R: a * s * d, why: '× before +' },
    ] };
  }
  if (form === 1) {          // (a + b) × c + d
    const s = a + b, bc = b * c, t = c + d;
    return { expr: `(${a} + ${b}) × ${c} + ${d}`, key: 'spot the ( )', rule: '( ) go first', m: [
      { steps: [eq(a, '+', b, s), eq(s, '×', c, s * c), eq(s * c, '+', d, s * c + d)], R: s * c + d, why: '' },
      { steps: [eq(b, '×', c, bc), eq(a, '+', bc, a + bc), eq(a + bc, '+', d, a + bc + d)], R: a + bc + d, why: 'brackets go first' },
      { steps: [eq(a, '+', b, s), eq(c, '+', d, t), eq(s, '×', t, s * t)], R: s * t, why: '× before +' },
    ] };
  }
  const t = c + d, s = a + b, bc = b * c;   // a + b × (c + d)
  return { expr: `${a} + ${b} × (${c} + ${d})`, key: 'spot the ( )', rule: '( ) go first', m: [
    { steps: [eq(c, '+', d, t), eq(b, '×', t, b * t), eq(a, '+', b * t, a + b * t)], R: a + b * t, why: '' },
    { steps: [eq(a, '+', b, s), eq(s, '×', c, s * c), eq(s * c, '+', d, s * c + d)], R: s * c + d, why: 'not left-to-right' },
    { steps: [eq(b, '×', c, bc), eq(a, '+', bc, a + bc), eq(a + bc, '+', d, a + bc + d)], R: a + bc + d, why: 'brackets go first' },
  ] };
}
const machine = ({ steps, R }: OpsMachine): Scene2 => scene2([0, 0, 10, 9.4],
  rect(0.4, 0.3, 9.6, 9.1, 'fixed', false, 1.5),
  ...steps.flatMap((st, j): El2[] => [
    { k: 'text', at: [5, 8.2 - 2.0 * j], text: st, size: 18 },
    { k: 'arrow', from: [5, 7.6 - 2.0 * j], to: [5, 6.8 - 2.0 * j], role: 'fixed', width: 2 },
  ]),
  { k: 'text', at: [5, 1.4], text: String(R), size: 26, role: 'accent' });

const opsMachines = defineProbe<OpsI, number>({
  id: 'arith.order-ops/machines', concept: 'arith.order-ops', pattern: 'pick-picture', prompt: 'Which machine follows the rules?', difficulty: 2,
  generate: (r) => {
    let i: Omit<OpsI, 'kinds' | 'answer'>;
    // the three machines must end on three different numbers
    do i = { form: r.pick([0, 1, 2] as const), a: r.int(2, 5), b: r.int(2, 5), c: r.int(2, 5), d: r.int(2, 5) };
    while (new Set(opsSteps(i).m.map((x) => x.R)).size < 3);
    const { options, answer } = shuffled(r, 0, [1, 2]);
    return { ...i, kinds: options, answer };
  },
  scene: (i) => scene2([-1, -4.4, 9, 3.2], { k: 'text', at: [4, 1.4], text: opsSteps(i).expr, size: 36 }),
  widget: (i) => { const s = opsSteps(i); return { k: 'choice', tall: true, options: i.kinds.map((k) => machine(s.m[k]!)) }; },
  truth: ({ answer }) => answer,
  reveal: (i) => { const g = opsSteps(i).m[0]!; return g.steps.map((st, j) => truthText([4, -2.6 - 0.65 * j], st, 18)); },
  hints: (i) => {
    const s = opsSteps(i), g = s.m[0]!.steps;
    return [
      [note([4, 2.6], s.key)],                       // H1: what decides the order
      [note([4, 0.25], s.rule)],                     // H2: the rule
      [note([4, -0.45], `first: ${g[0]}`)],          // H3: rules out a machine
      [note([4, -1.15], `then: ${g[1]}`)],           // H4: second step
    ];
  },
  misconceptions: [1, 2].map((w) => ({
    test: (p: number, i: OpsI) => i.kinds[p] === w,
    hint: (i: OpsI) => [note([4, -1.85], opsSteps(i).m[w]!.why)],
  })),
});

// ───────────── powers: growth by a factor ─────────────
type PowI = { b: number; k: number };
const powGeom = ({ b, k }: PowI) => {
  const sy = 8 / b ** k, x = (j: number) => 1.3 * j, h = (j: number) => b ** j * sy;
  return { sy, x, h, W: 1.3 * k + 1.3 };
};
const powGrowth = defineProbe<PowI, number>({
  id: 'arith.powers/growth', concept: 'arith.powers', pattern: 'set-value', prompt: 'How tall is the next bar?', difficulty: 2,
  // 9 instances, 9 different answers: 2³…2⁷, 3³, 3⁴, 4³, 5³ (at least two bars always given)
  generate: (r) => r.pick<PowI>([{ b: 2, k: 3 }, { b: 2, k: 4 }, { b: 2, k: 5 }, { b: 2, k: 6 }, { b: 2, k: 7 }, { b: 3, k: 3 }, { b: 3, k: 4 }, { b: 4, k: 3 }, { b: 5, k: 3 }]),
  scene: (i) => {
    const { b, k } = i, { x, h, W } = powGeom(i);
    return scene2([0, -1.6, W, 10],
      { k: 'segment', a: [0.2, 0], b: [W - 0.2, 0], role: 'fixed', width: 1.5 },
      ...Array.from({ length: k - 1 }, (_, j): El2[] => [
        { k: 'bar', x: x(j + 1), h: h(j + 1), w: 0.9, role: 'given', label: String(b ** (j + 1)) },
        { k: 'text', at: [x(j + 1), -0.7], text: `${b}${sup(j + 1)}`, size: 20 },
      ]).flat(),
      { k: 'bar', x: x(k), h: 0.05, w: 0.9, role: 'ghost', label: '?' },
      { k: 'text', at: [x(k), -0.7], text: `${b}${sup(k)}`, size: 20, role: 'accent' });
  },
  widget: ({ b, k }) => ({ k: 'value', min: 0, max: Math.ceil((1.25 * b ** k) / 10) * 10, step: 1, display: 'slider', start: 0 }),
  live: (i, v) => { const { x, sy } = powGeom(i); return [{ k: 'bar', x: x(i.k), h: Math.max(0.05, v * sy), w: 0.9, role: 'pred', label: v > 0 ? String(v) : '' }]; },
  truth: ({ b, k }) => b ** k,
  reveal: (i) => { const { x, h } = powGeom(i); return [{ k: 'bar', x: x(i.k), h: h(i.k), w: 0.9, role: 'truth', label: String(i.b ** i.k) }]; },
  hints: (i) => {
    const { b, k } = i, { x, h } = powGeom(i), last = h(k - 1);
    return [
      [ring([x(k - 1), last], 0.6)],
      Array.from({ length: k - 2 }, (_, j): El2 => nudge([x(j + 1) + 0.15, h(j + 1) + 0.5], [x(j + 2) - 0.25, h(j + 2) + 0.9], `×${b}`)),
      [{ k: 'segment', a: [x(k - 1) - 0.45, last], b: [x(k) + 0.6, last], role: 'hint', width: 2, dash: true }, note([x(k) + 2.0, last], 'taller than this', 13)],
      Array.from({ length: b }, (_, j): El2 => ({ k: 'bar', x: x(k), y0: j * last, h: last, w: 0.9, role: 'hint', label: String(b ** (k - 1)) })),
    ];
  },
  misconceptions: [
    { test: (v, { b, k }) => v === b ** (k - 1) + b, hint: ({ b }) => [note([1.6, 9.5], `× ${b}, not + ${b}`)] },
    { test: (v, { b, k }) => v === b * k, hint: ({ b, k }) => [note([1.6, 8.8], `${k} times × ${b}`)] },
    { test: (v, { b, k }) => v === 2 * b ** (k - 1) - b ** (k - 2) && b ** (k - 1) + b !== v, hint: ({ b }) => [note([1.6, 8.1], `each bar × ${b}`)] },
  ],
});

// ───────────── square roots: tiles rearranged into a square ─────────────
const rootTiles = defineProbe<{ s: number }, number>({
  id: 'arith.square-root/tiles', concept: 'arith.square-root', pattern: 'count', prompt: 'How many tiles along each side?', difficulty: 2,
  generate: (r) => ({ s: r.int(3, 9) }),
  scene: ({ s }) => scene2([-0.6, -1.8, 11.6, 5.8],
    pile(s * s, [0.2, 4.8], 'given', 10, 0.42),
    { k: 'text', at: [2.1, 4.8 - (Math.ceil((s * s) / 10) - 1) * 0.42 - 0.75], text: `${s * s} tiles`, size: 20 },
    { k: 'arrow', from: [4.6, 3.0], to: [5.6, 3.0], role: 'fixed', width: 2.5 },
    { ...rect(6, 0.6, 10.4, 5.0, 'fixed', false, 2), dash: true },
    { k: 'text', at: [8.2, 5.4], text: 'make a square', size: 16 },
    { k: 'text', at: [8.2, 0.15], text: '?', size: 22, role: 'ghost' }),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ s }) => s,
  reveal: ({ s }) => {
    const g = 4.4 / s, pts: V2[] = [];
    for (let i = 0; i < s; i++) for (let j = 0; j < s; j++) pts.push([6 + g * (i + 0.5), 0.6 + g * (j + 0.5)]);
    return [{ k: 'dots', pts, role: 'truth', size: 6 }, truthText([8.2, -0.5], `${s} × ${s} = ${s * s}`, 20)];
  },
  hints: ({ s }) => {
    const A = s * s, rows = Math.ceil(A / 10), g = 4.4 / s, pts: V2[] = [];
    for (let i = 0; i < s - 1; i++) for (let j = 0; j < s - 1; j++) pts.push([6 + g * (i + 0.5), 0.6 + g * (j + 0.5)]);
    return [
      [box([0.2 + (Math.min(A, 10) - 1) * 0.21, 4.8 - (rows - 1) * 0.21], (Math.min(A, 10) - 1) * 0.42 + 0.5, (rows - 1) * 0.42 + 0.5)], // H1: all the tiles
      [note([8.2, -0.5], 'side × side')],
      [note([8.2, -1.2], `between ${s - 2} and ${s + 2}`)],
      [{ k: 'dots', pts, role: 'hint', size: 5 }, note([2.1, -0.5], `${s - 1}×${s - 1} = ${(s - 1) ** 2} < ${A}`, 16)],
    ];
  },
  misconceptions: [
    { test: (v, { s }) => v * 2 === s * s, hint: () => [note([2.1, -1.2], 'not half')] },
    { test: (v, { s }) => v * 4 === s * s, hint: () => [note([2.1, -1.2], 'side × side')] },
  ],
});

// ───────────── ratio: split a length a : b ─────────────
const ratioSplit = defineProbe<{ a: number; b: number; k: number }, number>({
  id: 'arith.ratio/split', concept: 'arith.ratio', pattern: 'place-point', prompt: 'Where does the cut go?', difficulty: 2,
  generate: (r) => {
    let a = 0, b = 0, k = 0;
    do { [a, b] = distinct(r, 2, 1, 4) as [number, number]; k = r.int(2, 4); } while ((a + b) * k > 20 || (a + b) * k < 8);
    return { a, b, k };
  },
  scene: ({ a, b, k }) => { const L = (a + b) * k; return lineScene(0, L,
    rect(0, 0.45, L, 0.95, 'given', true, 2),
    { k: 'text', at: [L / 2, 2.0], text: `left : right = ${a} : ${b}`, size: 22 }); },
  widget: ({ a, b, k }) => ({ k: 'value', min: 0, max: (a + b) * k, step: 1, start: Math.floor(((a + b) * k) / 2), display: 'numberline' }),
  truth: ({ a, k }) => a * k,
  reveal: ({ a, b, k }) => { const L = (a + b) * k; return [
    rect(0, 0.45, a * k, 0.95, 'truth', true, 2.5),
    { k: 'segment', a: [a * k, 0.2], b: [a * k, 1.2], role: 'truth', width: 3 },
    truthText([L / 2, -1.3], `${a * k} : ${b * k}`, 20),
  ]; },
  hints: ({ a, b, k }) => { const L = (a + b) * k; return [
    [rect(-0.15, 0.35, L + 0.15, 1.05, 'hint', false, 3)],
    [note([L / 2, -1.3], `${a + b} equal parts`)],
    [a < b ? bracket(0, L / 2) : bracket(L / 2, L)],
    Array.from({ length: a + b - 1 }, (_, j): El2 => ({ k: 'segment', a: [(j + 1) * k, 0.4], b: [(j + 1) * k, 1.0], role: 'hint', width: 3 })),
  ]; },
  misconceptions: [
    { test: (p, { a, k }) => p === a && k > 1, hint: ({ a, b, k }) => [note([((a + b) * k) / 2, -1.9], 'parts, not units')] },
    { test: (p, { a, b, k }) => p === b * k, hint: ({ a, b, k }) => [note([((a + b) * k) / 2, -1.9], 'left part first')] },
  ],
});

// ───────────── mean: level the bars ─────────────
type MeanI = { hs: number[] };
const meanX = (j: number) => 1.2 + 1.4 * j;
const median = (xs: readonly number[]) => { const q = [...xs].sort((a, b) => a - b), h = q.length >> 1; return q.length % 2 ? q[h]! : (q[h - 1]! + q[h]!) / 2; };
const meanLevel = defineProbe<MeanI, number>({
  id: 'arith.mean/level-bars', concept: 'arith.mean', pattern: 'set-value', prompt: 'Even them out: how tall is each?', difficulty: 2,
  generate: (r) => {
    const cnt = r.int(3, 5);
    let hs: number[];
    // whole-number mean, and neither "halfway between tallest and shortest" nor the middle bar lands on it
    const bad = (m: number) => Math.abs((Math.max(...hs) + Math.min(...hs)) / 2 - m) < 1 || Math.abs(median(hs) - m) < 1;
    do hs = Array.from({ length: cnt }, () => r.int(1, 8));
    while (sum(hs) % cnt !== 0 || Math.max(...hs) - Math.min(...hs) < 3 || bad(sum(hs) / cnt));
    return { hs };
  },
  scene: ({ hs }) => { const W = meanX(hs.length - 1) + 1.2; return scene2([-0.6, -1.2, W + 0.8, 10.6],
    ...Array.from({ length: 9 }, (_, y): El2[] => [
      { k: 'segment', a: [0.35, y + 1], b: [W - 0.3, y + 1], role: 'fixed', width: 1, opacity: 0.3 },
      { k: 'text', at: [0, y + 1], text: String(y + 1), size: 11, role: 'fixed' },
    ]).flat(),
    { k: 'segment', a: [0.35, 0], b: [W - 0.3, 0], role: 'fixed', width: 1.5 },
    ...hs.map((h, j): El2 => ({ k: 'bar', x: meanX(j), h, w: 0.9, role: 'given', label: String(h) }))); },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 1, display: 'slider', start: 0 }),
  live: ({ hs }, v) => { const W = meanX(hs.length - 1) + 1.2; return v > 0 ? [{ k: 'segment', a: [0.35, v], b: [W - 0.3, v], role: 'pred', width: 2.5, dash: true }] : []; },
  truth: ({ hs }) => sum(hs) / hs.length,
  // why: the parts sticking out above the level (filled) exactly fill the gaps below it (outlined)
  reveal: ({ hs }) => { const m = sum(hs) / hs.length, W = meanX(hs.length - 1) + 1.2; return [
    ...hs.flatMap((h, j): El2[] => (h === m ? [] : [rect(meanX(j) - 0.45, Math.min(h, m), meanX(j) + 0.45, Math.max(h, m), 'truth', h > m, 2.5)])),
    { k: 'segment', a: [0.35, m], b: [W - 0.3, m], role: 'truth', width: 3.5 },
    truthText([W / 2, 9.6], `${sum(hs)} ÷ ${hs.length} = ${m}`, 20),
  ]; },
  hints: ({ hs }) => {
    const m = sum(hs) / hs.length, W = meanX(hs.length - 1) + 1.2;
    const jMax = hs.indexOf(Math.max(...hs)), jMin = hs.indexOf(Math.min(...hs));
    const lo = Math.max(Math.min(...hs), m - 2), hi = Math.min(Math.max(...hs), m + 1);
    return [
      [ring([meanX(jMax), hs[jMax]!], 0.55), ring([meanX(jMin), hs[jMin]!], 0.55)],
      [nudge([meanX(jMax), hs[jMax]! + 0.6], [meanX(jMin), hs[jMin]! + 0.9], 'share')],
      [{ k: 'segment', a: [W - 0.45, lo], b: [W - 0.45, hi], role: 'hint', width: 7 }, note([W - 0.45, hi + 0.5], 'in here', 13)],
      [note([W / 2, 10.2], `total ${sum(hs)}, ${hs.length} bars`)],
    ];
  },
  misconceptions: [
    { test: (v, { hs }) => v === (Math.max(...hs) + Math.min(...hs)) / 2, hint: ({ hs }) => [note([(meanX(hs.length - 1) + 1.2) / 2, 9.5], 'use every bar')] },
    { test: (v, { hs }) => { const q = [...hs].sort((a, b) => a - b); return v === q[hs.length >> 1] || v === q[(hs.length - 1) >> 1]; }, hint: ({ hs }) => [note([(meanX(hs.length - 1) + 1.2) / 2, 8.9], 'level, not middle')] },
  ],
});

export const probes = [linePlace, absOrder, compareRegion, divHops, signPattern, fracName, fracEqual, decGrid, opsMachines, powGrowth, rootTiles, ratioSplit, meanLevel];
