// Arithmetic: the floor every concept in the book stands on.
// Gold-standard probes — later layers copy these patterns.
import {
  defineProbe, lineScene, scene2, hop, hops, pile, ring, box, nudge, bracket, note, mark,
  truthPoint, truthText, distinct, scramble, snapTo, n, type El2, type V2,
} from '../kit.ts';

/** Hop on the number line: a ± b. Shared by addition, subtraction, negatives. */
const hopProbe = (id: string, concept: string, gen: (r: import('../kit.ts').Rng) => { a: number; b: number; lo: number; hi: number }, difficulty: 1 | 2) =>
  defineProbe<{ a: number; b: number; lo: number; hi: number }, number>({
    id, concept, pattern: 'place-point', prompt: 'Where does the hop land?', difficulty,
    generate: gen,
    scene: ({ a, b, lo, hi }) => lineScene(lo, hi,
      { k: 'point', at: [a, 0], role: 'given', size: 8 },
      { k: 'arrow', from: [a, 0.9], to: [a + Math.sign(b) * 1.2, 0.9], role: 'given', width: 3 },
      { k: 'text', at: [a + Math.sign(b) * 0.6, 1.6], text: b > 0 ? `+${b}` : `−${-b}`, role: 'given', size: 22 }),
    // the ? waits at the left end, never on the given start dot (so "where you start" and "your guess" never share a spot)
    widget: ({ lo, hi }) => ({ k: 'value', min: lo, max: hi, step: 1, start: lo, display: 'numberline' }),
    truth: ({ a, b }) => a + b,
    reveal: ({ a, b }) => [...hop(a, a + b, 'truth'), truthPoint([a + b, 0], n(a + b))],
    hints: ({ a, b }) => [
      [ring([a, 0])],                                                     // H1: start here
      [nudge([a, -0.9], [a + Math.sign(b) * 2.2, -0.9], b > 0 ? 'right' : 'left')], // H2: which way
      [bracket(a + b - 2, a + b + 2)],                                     // H3: it lands in here
      hops(a, Math.sign(b), Math.abs(b), 'hint'),                          // H4: one step at a time
    ],
    misconceptions: [
      { test: (p, { a, b }) => p === a - b && b !== 0, hint: ({ a, b }) => [note([a, -1.7], b > 0 ? '+ goes right' : '− goes left')] },
      { test: (p, { a, b }) => Math.abs(p - (a + b)) === 1, hint: ({ a, b }) => [note([a + b / 2, -1.5], 'count hops'), ...hops(a, Math.sign(b), Math.abs(b), 'hint')] },
    ],
  });

const addHop = hopProbe('arith.add/hop', 'arith.add', (r) => ({ a: r.int(1, 9), b: r.int(2, 9), lo: 0, hi: 20 }), 1);
const subHop = hopProbe('arith.subtract/hop', 'arith.subtract', (r) => { const a = r.int(8, 18); return { a, b: -r.int(2, Math.min(7, a - 1)), lo: 0, hi: 20 }; }, 1);
const negHop = hopProbe('arith.negative/hop-past-zero', 'arith.negative', (r) => { const a = r.int(1, 5); return { a, b: -r.int(a + 1, a + 5), lo: -10, hi: 10 }; }, 2);

/** Two piles merge: how many dots? */
const addPiles = defineProbe<{ a: number; b: number }, number>({
  id: 'arith.add/piles', concept: 'arith.add', pattern: 'count', prompt: 'How many dots in all?', difficulty: 1,
  generate: (r) => ({ a: r.int(2, 9), b: r.int(2, 9) }),
  scene: ({ a, b }) => scene2([-5, -2.5, 5, 2],
    pile(a, [-4.4, 1.2], 'given'), { k: 'text', at: [-0.15, 0.6], text: '+', size: 30 }, pile(b, [0.6, 1.2], 'given')),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ a, b }) => a + b,
  reveal: ({ a, b }) => [pile(a + b, [-2.2, -0.6], 'truth', 10), truthText([0, -2], `${a} + ${b} = ${a + b}`)],
  hints: ({ a, b }) => [
    [pileBox(a, [-4.4, 1.2]), pileBox(b, [0.6, 1.2])],
    [note([-4.4 + (Math.min(a, 5) - 1) * 0.225, -0.2], `${a}`), note([0.6 + (Math.min(b, 5) - 1) * 0.225, -0.2], `${b}`)],
    [note([0, -1.6], `more than ${Math.max(a, b)}`)],
    [pile(a + b, [-2.2, -0.6], 'hint', 10)],
  ],
});

/** An amber box around a pile made by pile(n, at) (5 per row, 0.45 apart). */
function pileBox(n: number, at: V2): El2 {
  const cols = Math.min(n, 5), rows = Math.ceil(n / 5), w = (cols - 1) * 0.45 + 0.8, h = (rows - 1) * 0.45 + 0.8;
  return box([at[0] + ((cols - 1) * 0.45) / 2, at[1] - ((rows - 1) * 0.45) / 2], w, h);
}

/** A pile loses some dots: how many remain? */
const subPile = defineProbe<{ a: number; b: number }, number>({
  id: 'arith.subtract/pile', concept: 'arith.subtract', pattern: 'count', prompt: 'How many dots are left?', difficulty: 1,
  generate: (r) => { const a = r.int(6, 15); return { a, b: r.int(2, a - 2) }; },
  scene: ({ a, b }) => {
    const all = pile(a, [-2.2, 1.3], 'given', 10) as Extract<El2, { k: 'dots' }>;
    const gone = all.pts.slice(a - b);
    return scene2([-4, -2.5, 4, 2],
      { ...all, pts: all.pts.slice(0, a - b) },
      { k: 'dots', pts: gone, role: 'fixed', size: 7, opacity: 0.35 },
      ...gone.map((p): El2 => ({ k: 'segment', a: [p[0] - 0.16, p[1] - 0.16], b: [p[0] + 0.16, p[1] + 0.16], role: 'accent', width: 2.5 })),
      { k: 'text', at: [0, -0.6], text: `${a} − ${b}`, size: 24 });
  },
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ a, b }) => a - b,
  reveal: ({ a, b }) => [truthText([0, -1.7], `${a} − ${b} = ${a - b}`)],
  hints: ({ a, b }) => {
    const all = (pile(a, [-2.2, 1.3], 'hint', 10) as Extract<El2, { k: 'dots' }>).pts;
    return [
      [ring([(all[0]![0] + all[Math.min(a - b, 10) - 1]![0]) / 2, 1.1], 1.3)],
      [note([0, -1.6], 'skip crossed')],
      [note([0, -1.6], `fewer than ${a}`)],
      all.slice(0, a - b).map((p, k): El2 => ({ k: 'text', at: [p[0], p[1] + 0.35], text: String(k + 1), role: 'hint', size: 11 })),
    ];
  },
});

/** Gap between two marks. */
const gap = defineProbe<{ p: number; q: number }, number>({
  id: 'arith.number-line/gap', concept: 'arith.number-line', pattern: 'set-value', prompt: 'How far apart are they?', difficulty: 1,
  generate: (r) => { const [p, q] = distinct(r, 2, 0, 20).sort((x, y) => x - y); return { p: p!, q: q! }; },
  scene: ({ p, q }) => lineScene(0, 20, { k: 'point', at: [p, 0], role: 'given', size: 8, label: n(p) }, { k: 'point', at: [q, 0], role: 'accent', size: 8, label: n(q) }),
  widget: () => ({ k: 'value', min: 0, max: 20, step: 1, display: 'slider', start: 0 }),
  truth: ({ p, q }) => q - p,
  reveal: ({ p, q }) => [{ k: 'interval', a: p, b: q, y: 0.9, role: 'truth' }, truthText([(p + q) / 2, 1.6], `${q} − ${p} = ${q - p}`)],
  hints: ({ p, q }) => [
    [ring([p, 0]), ring([q, 0])],
    [nudge([p, 0.9], [q, 0.9])],
    [note([(p + q) / 2, 1.6], `${q} − ${p}`)],
    hops(p, 1, q - p, 'hint'),
  ],
  misconceptions: [{ test: (v, { p, q }) => v === q - p + 1, hint: ({ p, q }) => [note([(p + q) / 2, 1.6], 'count hops'), ...hops(p, 1, q - p, 'hint')] }],
});

/** Mirror across zero. */
const mirror = defineProbe<{ x: number }, number>({
  id: 'arith.negative/mirror', concept: 'arith.negative', pattern: 'place-point', prompt: 'Place its opposite.', difficulty: 1,
  generate: (r) => ({ x: r.sign() * r.int(2, 9) }),
  scene: ({ x }) => lineScene(-10, 10, { k: 'point', at: [x, 0], role: 'given', size: 8, label: n(x) }, { k: 'text', at: [0, 1.7], text: `−(${n(x)})`, size: 22 }),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, display: 'numberline', start: 0 }), // not on the given dot (|x| ≥ 2)
  truth: ({ x }) => -x,
  reveal: ({ x }) => [truthPoint([-x, 0], n(-x)), { k: 'interval', a: Math.min(x, -x), b: Math.max(x, -x), y: 0.8, role: 'truth' }],
  hints: ({ x }) => [
    [ring([0, 0])],
    [nudge([x, 0.9], [0, 0.9], 'flip')],
    [bracket(x > 0 ? -10 : 0, x > 0 ? 0 : 10)],
    [{ k: 'interval', a: Math.min(0, x), b: Math.max(0, x), y: 0.9, role: 'hint' }, note([x / 2, 1.5], `${Math.abs(x)} away`)],
  ],
});

/** Distance from zero. */
const absDist = defineProbe<{ x: number }, number>({
  id: 'arith.absolute-value/distance', concept: 'arith.absolute-value', pattern: 'set-value', prompt: 'How far is it from 0?', difficulty: 1,
  generate: (r) => ({ x: r.sign() * r.int(1, 9) }),
  scene: ({ x }) => lineScene(-10, 10, { k: 'point', at: [x, 0], role: 'accent', size: 8, label: n(x) }, { k: 'text', at: [0, 1.7], text: `|${n(x)}|`, size: 24 }),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 1, display: 'slider', start: 0 }),
  truth: ({ x }) => Math.abs(x),
  reveal: ({ x }) => [{ k: 'interval', a: Math.min(0, x), b: Math.max(0, x), y: 0.8, role: 'truth' }, truthText([x / 2, 1.5], String(Math.abs(x)))],
  hints: ({ x }) => [
    [ring([0, 0]), ring([x, 0])],
    [nudge([x, -0.9], [0, -0.9])],
    [note([x / 2, 1.0], 'never negative')],
    hops(0, Math.sign(x), Math.abs(x), 'hint'),
  ],
  misconceptions: [{ test: (v, { x }) => v === 0, hint: ({ x }) => [note([x / 2, 1.0], 'count steps'), ...hops(0, Math.sign(x), Math.abs(x), 'hint')] }],
});

/** Order four numbers from smallest to largest. */
const compareOrder = defineProbe<{ xs: number[]; shown: number[] }, number[]>({
  id: 'arith.compare/order', concept: 'arith.compare', pattern: 'order-steps', prompt: 'Order from smallest to largest.', difficulty: 2,
  generate: (r) => { const xs = distinct(r, 4, -9, 9); return { xs, shown: scramble(r, 4) }; },
  scene: ({ xs }) => lineScene(-10, 10, ...xs.map((x): El2 => ({ k: 'text', at: [-6 + (xs.indexOf(x)) * 4, 1.6], text: n(x), size: 22 }))),
  widget: ({ xs, shown }) => ({ k: 'order', tiles: shown.map((k) => n(xs[k]!)) }),
  // tiles show xs[shown[j]]; the answer lists tile indices from smallest value to largest
  truth: ({ xs, shown }) => shown.map((_, j) => j).sort((a, b) => xs[shown[a]!]! - xs[shown[b]!]!),
  reveal: ({ xs }) => xs.map((x) => truthPoint([x, 0], n(x))),
  hints: ({ xs }) => [
    [ring([0, 0])],
    [nudge([0, -0.9], [-4, -0.9], 'smaller'), nudge([0, -1.6], [4, -1.6], 'larger')],
    [mark([Math.min(...xs), 0], 'smallest')],
    xs.map((x) => mark([x, 0], n(x))),
  ],
});

/** Multiplication as an array of dots. */
const mulArray = defineProbe<{ r: number; c: number }, number>({
  id: 'arith.multiply/array', concept: 'arith.multiply', pattern: 'set-value', prompt: 'How many dots in all?', difficulty: 1,
  generate: (r) => ({ r: r.int(2, 6), c: r.int(3, 9) }),
  scene: ({ r, c }) => scene2([-0.8, -1.6, 10, 4.2],
    { k: 'dots', pts: Array.from({ length: r * c }, (_, k): V2 => [(k % c) * 0.9 + 0.5, 3.4 - Math.floor(k / c) * 0.7]), role: 'given', size: 7 },
    { k: 'text', at: [4.6, -0.9], text: `${r} × ${c}`, size: 24 }),
  widget: () => ({ k: 'value', min: 0, max: 60, step: 1, display: 'slider', start: 0 }),
  truth: ({ r, c }) => r * c,
  reveal: ({ r, c }) => [truthText([4.6, -0.9], `${r} × ${c} = ${r * c}`)],
  hints: ({ r, c }) => [
    [{ k: 'polyline', pts: [[0.1, 3.75], [c * 0.9 + 0.0, 3.75], [c * 0.9, 3.05], [0.1, 3.05]], closed: true, role: 'hint' }],
    [note([c * 0.9 + 0.7, 3.4], `${c}`), nudge([-0.4, 3.4], [-0.4, 3.4 - (r - 1) * 0.7], `${r}`)],
    [note([4.6, -0.2], `${c} + ${c} …`)],
    Array.from({ length: r }, (_, k): El2 => note([c * 0.9 + 0.8, 3.4 - k * 0.7], String(c * (k + 1)), 13)),
  ],
  misconceptions: [{ test: (v, { r, c }) => v === r + c, hint: ({ r, c }) => [note([4.6, -0.2], `${r} rows of ${c}`)] }],
});

/** Repeated hops = multiplication. */
const mulHops = defineProbe<{ k: number; m: number }, number>({
  id: 'arith.multiply/hops', concept: 'arith.multiply', pattern: 'place-point', prompt: 'Where do the hops end?', difficulty: 1,
  generate: (r) => ({ k: r.int(2, 5), m: r.int(2, 6) }),
  scene: ({ k, m }) => lineScene(0, 30, ...hop(0, k, 'given', `+${k}`), { k: 'text', at: [k + 3, 2.2], text: `${m} hops`, size: 20 }),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, display: 'numberline', start: 0 }),
  truth: ({ k, m }) => k * m,
  reveal: ({ k, m }) => [...hops(0, k, m, 'truth'), truthPoint([k * m, 0], `${m} × ${k}`)],
  hints: ({ k, m }) => [
    [ring([k, 0])],
    [nudge([k, -0.9], [k * 2, -0.9], `+${k}`)],
    [bracket(k * m - k, k * m + k)],
    hops(0, k, m, 'hint'),
  ],
  misconceptions: [{ test: (v, { k, m }) => v === k + m, hint: ({ k, m }) => [note([k * m / 2, 2.2], `${m} times +${k}`), ...hops(0, k, m, 'hint')] }],
});

/** Sharing dots equally into bins. */
const divShare = defineProbe<{ q: number; d: number }, number>({
  id: 'arith.divide/share', concept: 'arith.divide', pattern: 'set-value', prompt: 'How many in each bin?', difficulty: 1,
  generate: (r) => ({ q: r.int(2, 7), d: r.int(2, 4) }),
  scene: ({ q, d }) => scene2([-0.5, -1.5, 9.5, 6],
    pile(q * d, [0.2, 5.4], 'given', 12, 0.55),
    ...Array.from({ length: d }, (_, k): El2 => ({ k: 'polyline', pts: [[0.5 + k * 2.3, 2.4], [0.5 + k * 2.3, -0.2], [2.3 + k * 2.3, -0.2], [2.3 + k * 2.3, 2.4]], role: 'fixed', width: 2 })),
    { k: 'text', at: [4.5, -0.9], text: `${q * d} ÷ ${d}`, size: 22 }),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 1, display: 'slider', start: 0 }),
  truth: ({ q }) => q,
  reveal: ({ q, d }) => Array.from({ length: d }, (_, k) => pile(q, [0.8 + k * 2.3, 0.1 + 0.45 * Math.ceil(q / 3) - 0.45], 'truth', 3)).concat([truthText([4.5, -0.9], `${q * d} ÷ ${d} = ${q}`)]),
  hints: ({ q, d }) => [
    Array.from({ length: d }, (_, k) => ring([1.4 + k * 2.3, 1.1], 1.0)),
    [note([4.5, 3.2], `${d} equal bins`)],
    [note([4.5, 3.2], `? × ${d} = ${q * d}`)],
    Array.from({ length: d }, (_, k) => pile(Math.min(q, 2), [0.8 + k * 2.3, 0.1], 'hint', 3)),
  ],
});

/** Scaling by a negative flips the arrow. */
const signScale = defineProbe<{ a: number; k: number }, number>({
  id: 'arith.signed-multiply/scale', concept: 'arith.signed-multiply', pattern: 'place-point', prompt: 'Where does the tip land?', difficulty: 2,
  generate: (r) => { const a = r.sign() * r.int(1, 3); const k = r.pick([-3, -2, 2, 3].filter((k) => Math.abs(k * a) <= 9)); return { a, k: k! }; },
  scene: ({ a, k }) => lineScene(-10, 10, { k: 'arrow', from: [0, 0.5], to: [a, 0.5], role: 'given', width: 3, label: n(a) }, { k: 'text', at: [0, 1.9], text: `${n(k)} × ${n(a)}`, size: 22 }),
  widget: ({ a }) => ({ k: 'value', min: -10, max: 10, step: 1, display: 'numberline', start: a }),
  truth: ({ a, k }) => a * k,
  reveal: ({ a, k }) => [{ k: 'arrow', from: [0, -0.5], to: [a * k, -0.5], role: 'truth', width: 3 }, truthPoint([a * k, 0], n(a * k))],
  hints: ({ a, k }) => [
    [ring([0, 0])],
    [nudge([0, -0.9], [Math.sign(a * k) * 3, -0.9], k < 0 ? 'flipped' : 'same way')],
    [bracket(Math.sign(a * k) > 0 ? 0 : -10, Math.sign(a * k) > 0 ? 10 : 0)],
    hops(0, a * Math.sign(k), Math.abs(k), 'hint'),
  ],
  misconceptions: [{ test: (v, { a, k }) => v === -a * k, hint: ({ a, k }) => [note([0, -1.6], k < 0 ? 'negative flips' : 'no flip')] }],
});

/** Fractions as points on the line. */
const fracPlace = defineProbe<{ p: number; d: number }, number>({
  id: 'arith.fractions/place', concept: 'arith.fractions', pattern: 'place-point', prompt: 'Where does the fraction sit?', difficulty: 2,
  generate: (r) => { const d = r.pick([3, 4, 5, 6, 8]); return { d, p: r.int(1, d - 1) }; },
  scene: ({ p, d }) => scene2([-0.15, -0.8, 1.15, 1.1],
    { k: 'numberline', from: 0, to: 1, step: 1 / d, role: 'fixed', labels: false },
    { k: 'text', at: [0, -0.28], text: '0', size: 16 }, { k: 'text', at: [1, -0.28], text: '1', size: 16 },
    ...Array.from({ length: d }, (_, k): El2 => ({ k: 'polyline', pts: [[k / d, 0.45], [(k + 1) / d, 0.45], [(k + 1) / d, 0.7], [k / d, 0.7]], closed: true, fill: k < p, role: k < p ? 'accent' : 'fixed', width: 1.5 })),
    { k: 'text', at: [0.5, 0.92], text: `${p}/${d}`, size: 22 }),
  widget: ({ d }) => ({ k: 'value', min: 0, max: 1, step: 1 / d, display: 'numberline', start: 0 }),
  truth: ({ p, d }) => p / d,
  tolerance: 0.01,
  reveal: ({ p, d }) => [truthPoint([p / d, 0], `${p}/${d}`)],
  hints: ({ p, d }) => [
    [ring([p / (2 * d), 0.58], 0.12)],
    [nudge([p / d, 0.42], [p / d, 0.05])],
    [bracket((p - 1) / d, (p + 1) / d)],
    Array.from({ length: p }, (_, k) => mark([(k + 1) / d, 0])),
  ],
});

/** Decimals between 0 and 1. */
const decPlace = defineProbe<{ x: number }, number>({
  id: 'arith.decimals/place', concept: 'arith.decimals', pattern: 'place-point', prompt: 'Place the decimal.', difficulty: 2,
  generate: (r) => { let x = 0; do x = r.int(5, 95) / 100; while (Math.abs(x - 0.5) < 0.08); return { x }; },
  scene: ({ x }) => scene2([-0.12, -0.6, 1.12, 0.8],
    { k: 'numberline', from: 0, to: 1, step: 0.1, role: 'fixed', labels: false },
    { k: 'text', at: [0, -0.25], text: '0', size: 16 }, { k: 'text', at: [1, -0.25], text: '1', size: 16 },
    { k: 'text', at: [0.5, 0.55], text: String(x), size: 26 }),
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.01, display: 'numberline', start: 0.5 }),
  truth: ({ x }) => x,
  tolerance: 0.025,
  reveal: ({ x }) => [truthPoint([x, 0], String(x))],
  hints: ({ x }) => [
    [ring([Math.floor(x * 10) / 10 + 0.05, 0], 0.07)],
    [nudge([0.5, 0.25], [x < 0.5 ? 0.3 : 0.7, 0.25])],
    [bracket(Math.floor(x * 10) / 10, Math.floor(x * 10) / 10 + 0.1)],
    [note([Math.floor(x * 10) / 10, 0.3], (Math.floor(x * 10) / 10).toFixed(1)), mark([Math.floor(x * 10) / 10, 0])],
  ],
});

/** Order of operations with bars: a + b × c. */
const orderOps = defineProbe<{ a: number; b: number; c: number }, number>({
  id: 'arith.order-ops/value', concept: 'arith.order-ops', pattern: 'set-value', prompt: 'What does it equal?', difficulty: 2,
  generate: (r) => ({ a: r.int(1, 9), b: r.int(2, 5), c: r.int(2, 5) }),
  scene: ({ a, b, c }) => scene2([-1, -1.5, 9, 3], { k: 'text', at: [4, 1.2], text: `${a} + ${b} × ${c}`, size: 36 }),
  widget: () => ({ k: 'value', min: 0, max: 60, step: 1, display: 'slider', start: 0 }),
  truth: ({ a, b, c }) => a + b * c,
  reveal: ({ a, b, c }) => [truthText([4, -0.4], `${a} + ${b * c} = ${a + b * c}`, 26)],
  hints: ({ a, b, c }) => [
    [{ k: 'polyline', pts: [[4.4, 0.6], [7.0, 0.6], [7.0, 1.8], [4.4, 1.8]], closed: true, role: 'hint' }],
    [note([5.7, 2.4], '× first')],
    [note([4, -0.4], `${a} + ?`)],
    [note([5.7, -0.4], `${b} × ${c} = ${b * c}`)],
  ],
  misconceptions: [{ test: (v, { a, b, c }) => v === (a + b) * c, hint: () => [note([5.7, 2.4], '× before +')] }],
});

/** Powers: a square of side s holds s² tiles. */
const square = defineProbe<{ s: number }, number>({
  id: 'arith.powers/square-tiles', concept: 'arith.powers', pattern: 'set-value', prompt: 'How many tiles fill it?', difficulty: 1,
  generate: (r) => ({ s: r.int(3, 9) }),
  scene: ({ s }) => scene2([-1.5, -1.5, 10.5, 10.5],
    { k: 'polyline', pts: [[0, 0], [s, 0], [s, s], [0, s]], closed: true, role: 'given', width: 2.5 },
    { k: 'polyline', pts: [[0, 0], [1, 0], [1, 1], [0, 1]], closed: true, fill: true, role: 'accent' },
    { k: 'text', at: [s / 2, -0.7], text: String(s), size: 20 }, { k: 'text', at: [-0.7, s / 2], text: String(s), size: 20 },
    { k: 'text', at: [s / 2, s + 0.8], text: `${s}²`, size: 26 }),
  widget: () => ({ k: 'value', min: 0, max: 100, step: 1, display: 'slider', start: 0 }),
  truth: ({ s }) => s * s,
  reveal: ({ s }) => [...Array.from({ length: s + 1 }, (_, k): El2[] => [{ k: 'segment', a: [k, 0], b: [k, s], role: 'truth', width: 1 }, { k: 'segment', a: [0, k], b: [s, k], role: 'truth', width: 1 }]).flat(), truthText([s / 2, s / 2], String(s * s), 30)],
  hints: ({ s }) => [
    [ring([0.5, 0.5], 0.8)],
    [{ k: 'polyline', pts: [[0, 0], [s, 0], [s, 1], [0, 1]], closed: true, role: 'hint', width: 2 }, note([s + 0.8, 0.5], String(s))],
    [note([s / 2, s / 2], `${s} rows`)],
    [note([s / 2, s / 2], `${s} × ${s}`)],
  ],
  misconceptions: [{ test: (v, { s }) => v === 2 * s || v === 4 * s, hint: ({ s }) => [note([s / 2, s / 2], 'fill, not edge')] }],
});

/** Square roots: side of a square of given area. */
const root = defineProbe<{ A: number }, number>({
  id: 'arith.square-root/side', concept: 'arith.square-root', pattern: 'set-value', prompt: 'How long is each side?', difficulty: 2,
  generate: (r) => { let A = 0; do A = r.int(5, 80); while (Number.isInteger(Math.sqrt(A))); return { A }; },
  scene: ({ A }) => { const s = Math.sqrt(A); return scene2([-1.5, -1.5, 10.5, 10.5],
    { k: 'polyline', pts: [[0, 0], [s, 0], [s, s], [0, s]], closed: true, fill: true, role: 'given', width: 2.5 },
    { k: 'text', at: [s / 2, s / 2], text: `area ${A}`, size: 22 }, { k: 'text', at: [s / 2, -0.7], text: '?', size: 22, role: 'ghost' }); },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.1, display: 'slider', start: 0 }),
  truth: ({ A }) => snapTo(Math.sqrt(A), 0.1),
  tolerance: 0.15,
  reveal: ({ A }) => [truthText([Math.sqrt(A) / 2, -0.7], `√${A} ≈ ${Math.sqrt(A).toFixed(1)}`)],
  hints: ({ A }) => { const f = Math.floor(Math.sqrt(A)); return [
    [ring([Math.sqrt(A) / 2, -0.7], 0.6)],
    [note([Math.sqrt(A) / 2, Math.sqrt(A) + 0.7], 'side × side')],
    [note([Math.sqrt(A) / 2, Math.sqrt(A) + 0.7], `${f}² < ${A} < ${f + 1}²`)],
    [{ k: 'polyline', pts: [[0, 0], [f, 0], [f, f], [0, f]], closed: true, role: 'hint', width: 2 }, note([f / 2, f - 0.5], `${f}² = ${f * f}`, 13)],
  ]; },
  misconceptions: [{ test: (v, { A }) => Math.abs(v - A / 2) < 0.2, hint: () => [note([4, 9.5], 'not half')] }],
});

/** Ratios as bars. */
const ratio = defineProbe<{ a: number; b: number; k: number }, number>({
  id: 'arith.ratio/scale-bars', concept: 'arith.ratio', pattern: 'set-value', prompt: 'How tall is the new bar?', difficulty: 2,
  generate: (r) => { const [a, b] = distinct(r, 2, 1, 4); return { a: a!, b: b!, k: r.int(2, 3) }; },
  scene: ({ a, b, k }) => scene2([-0.5, -1.4, 7, 13.5],
    { k: 'bar', x: 1, h: a, role: 'given', label: String(a) }, { k: 'bar', x: 2, h: b, role: 'given', label: String(b) },
    { k: 'bar', x: 4.5, h: a * k, role: 'accent', label: String(a * k) }, { k: 'bar', x: 5.5, h: 0.05, role: 'ghost', label: '?' },
    { k: 'text', at: [1.5, -0.8], text: `${a} : ${b}`, size: 20 }, { k: 'text', at: [5, -0.8], text: `${a * k} : ?`, size: 20 }),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 1, display: 'slider', start: 0 }),
  truth: ({ b, k }) => b * k,
  reveal: ({ b, k }) => [{ k: 'bar', x: 5.5, h: b * k, role: 'truth', label: String(b * k) }],
  hints: ({ a, b, k }) => [
    [ring([1, a / 2], 0.8), ring([4.5, (a * k) / 2], 0.8)],
    [note([3.2, a * k + 1], `× ${k}`)],
    [note([5.5, 12.5], 'same × for both')],
    Array.from({ length: k }, (_, j): El2 => ({ k: 'bar', x: 5.5, y0: j * b, h: b, role: 'hint', label: String(b) })),
  ],
  misconceptions: [{ test: (v, { a, b, k }) => v === b + (a * k - a), hint: ({ k }) => [note([5.5, 12.5], `times ${k}, not plus`)] }],
});

/** The mean as a balance point. */
const balance = defineProbe<{ xs: number[] }, number>({
  id: 'arith.mean/balance', concept: 'arith.mean', pattern: 'place-point', prompt: 'Where does the ruler balance?', difficulty: 2,
  generate: (r) => { let xs: number[]; do xs = distinct(r, r.int(3, 4), 0, 10).sort((a, b) => a - b); while (Math.abs(xs.reduce((s, x) => s + x, 0) / xs.length - 5) < 0.6); return { xs }; },
  scene: ({ xs }) => scene2([-0.8, -2.2, 10.8, 2.6],
    { k: 'numberline', from: 0, to: 10, step: 1, role: 'fixed' },
    ...xs.map((x): El2 => ({ k: 'polyline', pts: [[x - 0.25, 0.15], [x + 0.25, 0.15], [x + 0.25, 0.65], [x - 0.25, 0.65]], closed: true, fill: true, role: 'given' }))),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, display: 'numberline', start: 5 }),
  truth: ({ xs }) => snapTo(xs.reduce((s, x) => s + x, 0) / xs.length, 0.25),
  tolerance: 0.3,
  reveal: ({ xs }) => { const m = xs.reduce((s, x) => s + x, 0) / xs.length; return [{ k: 'polyline', pts: [[m, 0], [m - 0.3, -0.6], [m + 0.3, -0.6]], closed: true, fill: true, role: 'truth' }, truthText([m, 1.4], `mean ${n(m)}`)]; },
  hints: ({ xs }) => { const s = xs.reduce((a, x) => a + x, 0); return [
    xs.map((x) => ring([x, 0.4], 0.4)),
    [nudge([5, 1.6], [s / xs.length < 5 ? 3.5 : 6.5, 1.6], 'heavier side')],
    [bracket(Math.floor(s / xs.length) - 1, Math.ceil(s / xs.length) + 1)],
    [note([5, 1.9], `${s} ÷ ${xs.length}`)],
  ]; },
});

export const probes = [addHop, addPiles, subHop, subPile, gap, negHop, mirror, absDist, compareOrder, mulArray, mulHops, divShare, signScale, fracPlace, decPlace, orderOps, square, root, ratio, balance];
