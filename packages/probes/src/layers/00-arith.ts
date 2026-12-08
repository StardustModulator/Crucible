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
  scene: ({ a, b }) => scene2([-5, -3, 5, 2],
    pile(a, [-4.4, 1.2], 'given'), { k: 'text', at: [-0.15, 0.6], text: '+', size: 30 }, pile(b, [0.6, 1.2], 'given')),
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ a, b }) => a + b,
  // the two piles side by side again, a solid then b faded, with the count carried on over the b dots
  reveal: ({ a, b }) => {
    const pa = pile(a, [-3.2, -0.9], 'truth'), pb = pile(b, [0.4, -0.9], 'truth') as Extract<El2, { k: 'dots' }>;
    return [pa, { ...pb, opacity: 0.55 },
      ...pb.pts.map((q, k): El2 => ({ k: 'text', at: [q[0], q[1] + 0.25], text: String(a + k + 1), role: 'truth', size: 11 })),
      truthText([0, -2.4], `${a} + ${b} = ${a + b}`)];
  },
  hints: ({ a, b }) => {
    const pb = (pile(b, [0.6, 1.2], 'hint') as Extract<El2, { k: 'dots' }>).pts;
    return [
      [pileBox(a, [-4.4, 1.2]), pileBox(b, [0.6, 1.2])],
      [note([-4.4 + (Math.min(a, 5) - 1) * 0.225, -0.2], `${a}`), note([0.6 + (Math.min(b, 5) - 1) * 0.225, -0.2], `${b}`)],
      [note([-0.15, -0.9], `more than ${Math.max(a, b)}`)],
      // count on from a over the second pile; the last dot stays a ?
      pb.map((q, k): El2 => note([q[0], q[1] + 0.27], k === b - 1 ? '?' : String(a + k + 1), 11)),
    ];
  },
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
    // taken dots keep their full size (so the starting total is still countable), drawn hollow and slashed
    return scene2([-4, -3, 4, 2.2],
      { ...all, pts: all.pts.slice(0, a - b) },
      ...gone.map((p): El2 => ({ k: 'circle', c: p, r: 0.13, role: 'fixed', width: 2, opacity: 0.7 })),
      ...gone.map((p): El2 => ({ k: 'segment', a: [p[0] - 0.19, p[1] - 0.19], b: [p[0] + 0.19, p[1] + 0.19], role: 'accent', width: 2.5 })),
      { k: 'text', at: [0, -0.4], text: `${a} − ${b}`, size: 24 });
  },
  widget: () => ({ k: 'count', max: 20, start: 0 }),
  truth: ({ a, b }) => a - b,
  reveal: ({ a, b }) => {
    const left = (pile(a, [-2.2, 1.3], 'truth', 10) as Extract<El2, { k: 'dots' }>).pts.slice(0, a - b);
    return [{ k: 'dots', pts: left, role: 'truth' },
      ...left.map((p, k): El2 => ({ k: 'text', at: [p[0], p[1] + 0.3], text: String(k + 1), role: 'truth', size: 11 })),
      truthText([0, -2.4], `${a} − ${b} = ${a - b}`)];
  },
  hints: ({ a, b }) => {
    const m = a - b, all = (pile(a, [-2.2, 1.3], 'hint', 10) as Extract<El2, { k: 'dots' }>).pts;
    // one box per row around the dots that stay (10 per row, 0.45 apart)
    const boxes = Array.from({ length: Math.ceil(m / 10) }, (_, row): El2 => {
      const cols = Math.min(10, m - row * 10);
      return box([-2.2 + ((cols - 1) * 0.45) / 2, 1.3 - row * 0.45], (cols - 1) * 0.45 + 0.42, 0.42);
    });
    return [
      boxes,
      [note([0, -1.0], 'skip crossed')],
      [note([0, -1.6], `fewer than ${a}`)],
      // count the kept dots, but leave the last one as ?
      all.slice(0, m).map((p, k): El2 => note([p[0], p[1] + 0.3], k === m - 1 ? '?' : String(k + 1), 11)),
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
  reveal: ({ p, q }) => [{ k: 'interval', a: p, b: q, y: 0.9, role: 'truth' }, truthText([(p + q) / 2, -1.5], `${q} − ${p} = ${q - p}`)],
  hints: ({ p, q }) => [
    [ring([p, 0]), ring([q, 0])],
    [nudge([p, 0.9], [q, 0.9])],
    [note([(p + q) / 2, 1.6], `${q} − ${p}`)],
    hops(p, 1, q - p, 'hint'),
  ],
  misconceptions: [{ test: (v, { p, q }) => v === q - p + 1, hint: ({ p, q }) => [note([(p + q) / 2, 2.2], 'count hops, not dots'), ...hops(p, 1, q - p, 'hint')] }],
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
  // mostly negative: the case where |x| differs from the label is the one that teaches
  generate: (r) => ({ x: (r.int(0, 3) === 0 ? 1 : -1) * r.int(2, 9) }),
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
  misconceptions: [{ test: (v, { x }) => v === 0, hint: ({ x }) => [note([x / 2, -1.6], 'count steps'), ...hops(0, Math.sign(x), Math.abs(x), 'hint')] }],
});

/** Order four numbers from smallest to largest. */
const compareOrder = defineProbe<{ xs: number[]; shown: number[] }, number[]>({
  id: 'arith.compare/order', concept: 'arith.compare', pattern: 'order-steps', prompt: 'Order from smallest to largest.', difficulty: 2,
  generate: (r) => {
    const xs = distinct(r, 4, -9, 9);
    let shown: number[];
    do shown = scramble(r, 4); while (shown.every((k, j) => j === 0 || xs[shown[j - 1]!]! < xs[k]!)); // never starts sorted
    return { xs, shown };
  },
  // the bare line: the numbers live only on the tiles, the reveal puts them where they belong
  scene: () => lineScene(-10, 10),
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
  misconceptions: [{
    // negatives ordered by size, ignoring the sign: e.g. −3 placed before −8
    test: (p, { xs, shown }) => { const v = p.map((j) => xs[shown[j]!]!); return v.some((u, i) => u < 0 && v.slice(i + 1).some((w) => w < 0 && w < u)); },
    hint: ({ xs }) => {
      const negs = xs.filter((x) => x < 0).sort((u, w) => u - w);
      const lo = negs[0] ?? Math.min(...xs), hi = negs[negs.length - 1] ?? Math.max(...xs);
      return [mark([lo, 0], n(lo)), mark([hi, 0], n(hi)), note([lo, 1.3], 'left = smaller')];
    },
  }],
});

/** Multiplication as an array of dots. */
const mulArray = defineProbe<{ r: number; c: number }, number>({
  id: 'arith.multiply/array', concept: 'arith.multiply', pattern: 'set-value', prompt: 'How many dots in all?', difficulty: 1,
  generate: (r) => ({ r: r.int(2, 6), c: r.int(3, 9) }),
  scene: ({ r, c }) => scene2([-0.8, -2.2, 10.6, 4.2],
    { k: 'dots', pts: Array.from({ length: r * c }, (_, k): V2 => [(k % c) * 0.9 + 0.5, 3.4 - Math.floor(k / c) * 0.7]), role: 'given', size: 7 },
    { k: 'text', at: [4.6, -0.9], text: `${r} × ${c}`, size: 24 }),
  widget: () => ({ k: 'value', min: 0, max: 60, step: 1, display: 'slider', start: 0 }),
  truth: ({ r, c }) => r * c,
  // the running total at the end of every row: c, 2c, … rc
  reveal: ({ r, c }) => [
    ...Array.from({ length: r }, (_, k): El2 => ({ k: 'text', at: [c * 0.9 + 1.6, 3.4 - k * 0.7], text: String(c * (k + 1)), role: 'truth', size: 13 })),
    truthText([4.6, -1.6], `${r} × ${c} = ${r * c}`)],
  hints: ({ r, c }) => [
    [{ k: 'polyline', pts: [[0.1, 3.75], [c * 0.9 + 0.0, 3.75], [c * 0.9, 3.05], [0.1, 3.05]], closed: true, role: 'hint' }],
    [note([c * 0.9 + 0.7, 3.4], `${c}`), nudge([-0.4, 3.4], [-0.4, 3.4 - (r - 1) * 0.7], `${r}`)],
    [note([4.6, -0.2], `${c} + ${c} …`)],
    // running totals row by row; the last row stays a ?
    Array.from({ length: r }, (_, k): El2 => note([c * 0.9 + 1.6, 3.4 - k * 0.7], k === r - 1 ? '?' : String(c * (k + 1)), 13)),
  ],
  misconceptions: [{ test: (v, { r, c }) => v === r + c, hint: ({ r, c }) => [note([4.6, 0.4], `${r} rows of ${c}`)] }],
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
  misconceptions: [
    { test: (v, { k, m }) => v === k + m, hint: ({ k, m }) => [note([k * m / 2, -1.6], `${m} times +${k}`), ...hops(0, k, m, 'hint')] },
    // the drawn sample hop is the first of the m, not an extra one
    { test: (v, { k, m }) => v === k * (m + 1), hint: ({ k, m }) => [note([k * m / 2, -1.6], 'that hop counts'), ...hops(0, k, m, 'hint')] },
  ],
});

/** Sharing dots equally into bins. */
const divShare = defineProbe<{ q: number; d: number }, number>({
  id: 'arith.divide/share', concept: 'arith.divide', pattern: 'set-value', prompt: 'How many in each bin?', difficulty: 1,
  generate: (r) => ({ q: r.int(2, 7), d: r.int(2, 4) }),
  scene: ({ q, d }) => scene2([-0.5, -2.0, 9.5, 6],
    pile(q * d, [0.2, 5.4], 'given', 12, 0.55),
    ...Array.from({ length: d }, (_, k): El2 => ({ k: 'polyline', pts: [[0.5 + k * 2.3, 2.4], [0.5 + k * 2.3, -0.2], [2.3 + k * 2.3, -0.2], [2.3 + k * 2.3, 2.4]], role: 'fixed', width: 2 })),
    { k: 'text', at: [4.5, -0.9], text: `${q * d} ÷ ${d}`, size: 22 }),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 1, display: 'slider', start: 0 }),
  truth: ({ q }) => q,
  reveal: ({ q, d }) => Array.from({ length: d }, (_, k) => pile(q, [0.8 + k * 2.3, 0.1 + 0.45 * Math.ceil(q / 3) - 0.45], 'truth', 3)).concat([truthText([4.5, -1.5], `${q * d} ÷ ${d} = ${q}`)]),
  hints: ({ q, d }) => [
    Array.from({ length: d }, (_, k) => ring([1.4 + k * 2.3, 1.1], 1.0)),
    [note([4.5, 3.2], `${d} equal bins`)],
    [note([4.5, 2.75], `? × ${d} = ${q * d}`)],
    Array.from({ length: d }, (_, k) => pile(Math.min(q, 2), [0.8 + k * 2.3, 0.1], 'hint', 3)),
  ],
});

/** Scaling by a negative flips the arrow. */
const signScale = defineProbe<{ a: number; k: number }, number>({
  id: 'arith.signed-multiply/scale', concept: 'arith.signed-multiply', pattern: 'place-point', prompt: 'Where does the tip land?', difficulty: 2,
  // at least one factor negative, |a| ≥ 2 (a = ±1 only copies the sign)
  generate: (r) => { let a: number, k: number; do { a = r.sign() * r.int(2, 3); k = r.pick([-3, -2, 2, 3].filter((k) => Math.abs(k * a) <= 9))!; } while (a > 0 && k > 0); return { a, k }; },
  scene: ({ a, k }) => lineScene(-10, 10, { k: 'arrow', from: [0, 0.5], to: [a, 0.5], role: 'given', width: 3, label: n(a) }, { k: 'text', at: [0, 1.9], text: `${n(k)} × ${n(a)}`, size: 22 }),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, display: 'numberline', start: 0 }), // not on the labelled tip of the given arrow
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
  scene: ({ p, d }) => scene2([-0.06, -0.3, 1.06, 0.8],
    { k: 'numberline', from: 0, to: 1, step: 1 / d, role: 'fixed', labels: false },
    { k: 'text', at: [-0.035, 0], text: '0', size: 16 }, { k: 'text', at: [1.035, 0], text: '1', size: 16 },
    ...Array.from({ length: d }, (_, k): El2 => ({ k: 'polyline', pts: [[k / d, 0.3], [(k + 1) / d, 0.3], [(k + 1) / d, 0.5], [k / d, 0.5]], closed: true, fill: k < p, role: k < p ? 'accent' : 'fixed', width: 1.5 })),
    { k: 'text', at: [0.5, 0.67], text: `${p}/${d}`, size: 22 }),
  widget: ({ d }) => ({ k: 'value', min: 0, max: 1, step: 1 / d, display: 'numberline', start: 0 }),
  truth: ({ p, d }) => p / d,
  tolerance: 0.01,
  reveal: ({ p, d }) => [truthPoint([p / d, 0], `${p}/${d}`)],
  hints: ({ p, d }) => [
    [ring([p / (2 * d), 0.4], 0.12)],
    [nudge([p / d, 0.27], [p / d, 0.05])],
    [bracket((p - 1) / d, (p + 1) / d)],
    Array.from({ length: p }, (_, k) => mark([(k + 1) / d, 0])),
  ],
});

/** Decimals between 0 and 1. */
const decPlace = defineProbe<{ x: number }, number>({
  id: 'arith.decimals/place', concept: 'arith.decimals', pattern: 'place-point', prompt: 'Place the decimal.', difficulty: 2,
  generate: (r) => { let x = 0; do x = r.int(5, 95) / 100; while (Math.abs(x - 0.5) < 0.08); return { x }; },
  scene: ({ x }) => scene2([-0.06, -0.3, 1.06, 0.45],
    { k: 'numberline', from: 0, to: 1, step: 0.1, role: 'fixed', labels: false },
    { k: 'text', at: [-0.035, 0], text: '0', size: 16 }, { k: 'text', at: [1.035, 0], text: '1', size: 16 },
    { k: 'text', at: [0.5, 0.36], text: String(x), size: 26 }),
  widget: () => ({ k: 'value', min: 0, max: 1, step: 0.01, display: 'numberline', start: 0.5 }),
  truth: ({ x }) => x,
  tolerance: 0.025,
  // x = t tenths + h hundredths: the tenth steps from 0, then the small hundredth ticks inside the next tenth
  reveal: ({ x }) => {
    const t = Math.floor(snapTo(x * 10, 1e-6)), h = Math.round(x * 100) - 10 * t;
    return [
      ...(t > 0 ? [{ k: 'interval', a: 0, b: t / 10, y: 0.07, role: 'truth' } as El2, truthText([t / 20, 0.12], `${t} ${t === 1 ? 'tenth' : 'tenths'}`, 14)] : []),
      ...hundredths(t, 'truth'),
      truthPoint([x, 0]), ...(h > 0 ? [truthText([x, -0.12], `${h} ${h === 1 ? 'hundredth' : 'hundredths'}`, 14)] : [])];
  },
  hints: ({ x }) => { const t = Math.floor(snapTo(x * 10, 1e-6)), h = Math.round(x * 100) - 10 * t; return [
    [box([0.5, 0.36], 0.16, 0.08), note([0.5, 0.28], 'read the tenths', 14)],
    [nudge([0, 0.2], [0.3, 0.2], 'count tenths')],
    [bracket(t / 10, (t + 1) / 10)],
    [...hundredths(t, 'hint'), note([(t + 0.5) / 10, -0.06], h > 0 ? `+${h} small` : 'no small steps', 13)],
  ]; },
});

/** Ten small hundredth ticks inside the tenth [t/10, (t+1)/10]. */
const hundredths = (t: number, role: 'hint' | 'truth'): El2[] =>
  Array.from({ length: 9 }, (_, j): El2 => ({ k: 'segment', a: [t / 10 + (j + 1) / 100, -0.02], b: [t / 10 + (j + 1) / 100, 0.02], role, width: 1.5 }));

/** Order of operations: seven expression shapes, so no positional habit ("do the right pair first") passes. */
type OpsForm = {
  toks: string[];            // the expression, one token per number / operator / bracket
  first: [number, number][]; // token spans worked out first
  firstVal: number[];        // their values
  why: string;               // H2: the rule that picks them
  rest: string;              // H3: what is left once they are done
  truth: number;
  wrong: { v: number; note: string }[]; // a wrong order of work and its targeted note
};
function opsForm(f: number, x: number[]): OpsForm {
  const [a, b, c, d] = x as [number, number, number, number];
  switch (f) {
    case 0: return { toks: [`${a}`, '+', `${b}`, '×', `${c}`], first: [[2, 4]], firstVal: [b * c], why: '× first', rest: `${a} + ?`, truth: a + b * c, wrong: [{ v: (a + b) * c, note: '× before +' }] };
    case 1: return { toks: [`${b}`, '×', `${c}`, '+', `${a}`], first: [[0, 2]], firstVal: [b * c], why: '× first', rest: `? + ${a}`, truth: b * c + a, wrong: [{ v: b * (c + a), note: '× before +' }] };
    case 2: return { toks: [`${a}`, '×', `${b}`, '+', `${c}`, '×', `${d}`], first: [[0, 2], [4, 6]], firstVal: [a * b, c * d], why: 'both × first', rest: '? + ?', truth: a * b + c * d, wrong: [{ v: (a * b + c) * d, note: '× before +' }, { v: a * (b + c * d), note: '× before +' }, { v: a * (b + c) * d, note: '× before +' }] };
    case 3: return { toks: [`${a}`, '×', `${b}`, '−', `${c}`], first: [[0, 2]], firstVal: [a * b], why: '× first', rest: `? − ${c}`, truth: a * b - c, wrong: [{ v: a * (b - c), note: '× before −' }] };
    case 4: return { toks: ['(', `${a}`, '+', `${b}`, ')', '×', `${c}`], first: [[0, 4]], firstVal: [a + b], why: 'brackets first', rest: `? × ${c}`, truth: (a + b) * c, wrong: [{ v: a + b * c, note: 'brackets come first' }] };
    case 5: return { toks: [`${a}`, '−', `${b}`, '+', `${c}`], first: [[0, 2]], firstVal: [a - b], why: 'left to right', rest: `? + ${c}`, truth: a - b + c, wrong: [{ v: a - (b + c), note: 'left to right' }] };
    default: return { toks: [`${a}`, '÷', `${b}`, '×', `${c}`], first: [[0, 2]], firstVal: [a / b], why: 'left to right', rest: `? × ${c}`, truth: (a / b) * c, wrong: [{ v: a / (b * c), note: 'left to right' }] };
  }
}
/** The H3 line with each ? replaced, in turn, by the first-step values. */
const fillIn = (rest: string, vals: number[]) => { let i = 0; return rest.replace(/\?/g, () => String(vals[i++])); };
/** x position of token j of a row of `count` tokens centred on x = 4. */
const tokX = (j: number, count: number) => 4 + (j - (count - 1) / 2) * 0.5;
const spanX = (sp: [number, number], count: number) => (tokX(sp[0], count) + tokX(sp[1], count)) / 2;

const orderOps = defineProbe<{ f: number; x: number[] }, number>({
  id: 'arith.order-ops/value', concept: 'arith.order-ops', pattern: 'set-value', prompt: 'What does it equal?', difficulty: 2,
  generate: (r) => {
    const f = r.int(0, 6);
    switch (f) {
      // a, c ≥ 2 keep every wrong order at least 2 away from the truth
      case 0: case 1: return { f, x: [r.int(2, 9), r.int(2, 5), r.int(2, 5), 0] };
      case 2: return { f, x: [r.int(2, 5), r.int(2, 5), r.int(2, 5), r.int(2, 5)] };
      case 3: { const a = r.int(2, 6), b = r.int(3, 6); return { f, x: [a, b, r.int(2, Math.min(9, a * b - 1)), 0] }; }
      case 4: return { f, x: [r.int(2, 6), r.int(1, 6), r.int(2, 5), 0] };
      // a − b − c ≥ 0, so the right-to-left slip stays on the slider
      case 5: { const a = r.int(7, 15), b = r.int(1, a - 5); return { f, x: [a, b, r.int(2, a - b - 2), 0] }; }
      default: { const b = r.int(2, 5); return { f, x: [b * r.int(2, 5), b, r.int(2, 5), 0] }; }
    }
  },
  scene: ({ f, x }) => { const o = opsForm(f, x); return scene2([-1, -2, 9, 3.6],
    ...o.toks.map((t, j): El2 => ({ k: 'text', at: [tokX(j, o.toks.length), 1.2], text: t, size: 36 }))); },
  widget: () => ({ k: 'value', min: 0, max: 80, step: 1, display: 'slider', start: 0 }),
  truth: ({ f, x }) => opsForm(f, x).truth,
  // step 1 under the part done first, step 2 below
  reveal: ({ f, x }) => { const o = opsForm(f, x), N = o.toks.length;
    return [...o.first.map((sp, i): El2 => truthText([spanX(sp, N), 0.2], `${o.toks.slice(sp[0], sp[1] + 1).filter((t) => t !== '(' && t !== ')').join(' ')} = ${o.firstVal[i]}`, 20)),
      truthText([4, -1.1], `${fillIn(o.rest, o.firstVal)} = ${o.truth}`, 26)]; },
  hints: ({ f, x }) => { const o = opsForm(f, x), N = o.toks.length; return [
    o.first.map((sp) => box([spanX(sp, N), 1.2], tokX(sp[1], N) - tokX(sp[0], N) + 0.6, 1.1)),
    [note([4, 2.25], o.why)],
    [note([4, 3.1], o.rest)],
    o.first.map((sp, i) => note([spanX(sp, N), 0.2], `${o.toks.slice(sp[0], sp[1] + 1).filter((t) => t !== '(' && t !== ')').join(' ')} = ${o.firstVal[i]}`)),
  ]; },
  misconceptions: [{
    test: (v, { f, x }) => { const o = opsForm(f, x); return o.wrong.some((w) => w.v !== o.truth && Math.abs(v - w.v) < 1e-9); },
    hint: ({ f, x }) => { const o = opsForm(f, x); return [note([4, -0.5], o.wrong[0]!.note), ...o.first.map((sp) => box([spanX(sp, o.toks.length), 1.2], tokX(sp[1], o.toks.length) - tokX(sp[0], o.toks.length) + 0.6, 1.1))]; },
  }],
});

/** Powers: a square of side s holds s² tiles. */
const square = defineProbe<{ s: number }, number>({
  id: 'arith.powers/square-tiles', concept: 'arith.powers', pattern: 'set-value', prompt: 'How many tiles fill it?', difficulty: 1,
  generate: (r) => ({ s: r.int(3, 9) }),
  scene: ({ s }) => scene2([-1.5, -2, 10.5, 10.5],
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
    [note([s / 2, s / 2 + 0.8], `${s} rows`)],
    [note([s / 2, s / 2 - 0.8], `${s} × ${s}`)],
  ],
  misconceptions: [{ test: (v, { s }) => v === 2 * s || v === 4 * s, hint: ({ s }) => [note([s / 2, -1.4], 'fill, not edge')] }],
});

/** Square roots: side of a square of given area. */
const root = defineProbe<{ A: number }, number>({
  id: 'arith.square-root/side', concept: 'arith.square-root', pattern: 'set-value', prompt: 'How long is each side?', difficulty: 2,
  generate: (r) => { let A = 0; do A = r.int(5, 80); while (Number.isInteger(Math.sqrt(A))); return { A }; },
  scene: ({ A }) => { const s = Math.sqrt(A); return scene2([-1.5, -2.2, 11.5, 11.5],
    { k: 'polyline', pts: [[0, 0], [s, 0], [s, s], [0, s]], closed: true, fill: true, role: 'given', width: 2.5 },
    { k: 'text', at: [s / 2, s / 2], text: `area ${A}`, size: 22 }, { k: 'text', at: [s / 2, -0.7], text: '?', size: 22, role: 'ghost' }); },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.1, display: 'slider', start: 0 }),
  // the learner's square of side p, with its area, so too big / too small shows while dragging
  live: (_, p) => (p <= 0 ? [] : [
    { k: 'polyline', pts: [[0, 0], [p, 0], [p, p], [0, p]], closed: true, role: 'pred', width: 2 },
    { k: 'text', at: [p + 0.9, p - 0.3], text: `area ${n(p * p, 1)}`, role: 'pred', size: 14 }]),
  truth: ({ A }) => snapTo(Math.sqrt(A), 0.1),
  tolerance: 0.15,
  reveal: ({ A }) => { const s = Math.sqrt(A); return [
    { k: 'segment', a: [0, -0.25], b: [s, -0.25], role: 'truth', width: 3 },
    truthText([s / 2, -1.6], `√${A} ≈ ${s.toFixed(1)}`)]; },
  hints: ({ A }) => { const s = Math.sqrt(A), f = Math.floor(s), extra = A - f * f;
    // the L-shaped border that grows the f-square into the (f+1)-square: 2f+1 unit cells, A − f² of them needed
    const cells: V2[] = [...Array.from({ length: f + 1 }, (_, j): V2 => [f, j]), ...Array.from({ length: f }, (_, j): V2 => [f - 1 - j, f])];
    return [
      [ring([s / 2, -0.7], 0.6)],
      [note([s / 2, f + 1.5], 'side × side')],
      [note([s / 2, f + 2.2], `${f}² < ${A} < ${f + 1}²`)],
      [{ k: 'polyline', pts: [[0, 0], [f, 0], [f, f], [0, f]], closed: true, role: 'hint', width: 2 }, note([f / 2, f - 0.5], `${f}² = ${f * f}`, 13),
        ...cells.map(([cx, cy], j): El2 => ({ k: 'polyline', pts: [[cx, cy], [cx + 1, cy], [cx + 1, cy + 1], [cx, cy + 1]], closed: true, fill: j < extra, role: 'hint', width: 1 })),
        { k: 'dots', pts: cells.slice(0, extra).map(([cx, cy]): V2 => [cx + 0.5, cy + 0.5]), role: 'hint', size: 6 },
        note([f + 1.8, 0.5], `+${extra} of ${2 * f + 1}`, 14)],
    ]; },
  misconceptions: [{ test: (v, { A }) => Math.abs(v - A / 2) < 0.2, hint: ({ A }) => [note([Math.sqrt(A) + 1.4, Math.sqrt(A) / 2 + 0.6], 'not half')] }],
});

/** Ratios as bars. */
const ratio = defineProbe<{ a: number; b: number; k: number }, number>({
  id: 'arith.ratio/scale-bars', concept: 'arith.ratio', pattern: 'set-value', prompt: 'How tall is the new bar?', difficulty: 2,
  generate: (r) => { const [a, b] = distinct(r, 2, 1, 4); return { a: a!, b: b!, k: r.int(2, 3) }; },
  scene: ({ a, b, k }) => scene2([-0.5, -1.4, 7, 15],
    { k: 'bar', x: 1, h: a, role: 'given', label: String(a) }, { k: 'bar', x: 2, h: b, role: 'given', label: String(b) },
    { k: 'bar', x: 4.5, h: a * k, role: 'accent', label: String(a * k) }, { k: 'bar', x: 5.5, h: 0.05, role: 'ghost', label: '?' },
    { k: 'text', at: [1.5, -0.8], text: `${a} : ${b}`, size: 20 }, { k: 'text', at: [5, -0.8], text: `${a * k} : ?`, size: 20 }),
  widget: () => ({ k: 'value', min: 0, max: 12, step: 1, display: 'slider', start: 0 }),
  truth: ({ b, k }) => b * k,
  reveal: ({ b, k }) => [{ k: 'bar', x: 5.5, h: b * k, role: 'truth', label: String(b * k) }],
  hints: ({ a, b, k }) => [
    [ring([1, a / 2], 0.8), ring([4.5, (a * k) / 2], 0.8)],
    [note([3.2, a * k + 1], `× ${k}`)],
    [note([3.25, 14.4], 'same × for both')],
    Array.from({ length: k }, (_, j): El2 => ({ k: 'bar', x: 5.5, y0: j * b, h: b, role: 'hint', label: String(b) })),
  ],
  misconceptions: [{ test: (v, { a, b, k }) => v === b + (a * k - a), hint: ({ k }) => [note([3.25, 13.7], `times ${k}, not plus`)] }],
});

/** The mean as a balance point. */
const balance = defineProbe<{ xs: number[] }, number>({
  id: 'arith.mean/balance', concept: 'arith.mean', pattern: 'place-point', prompt: 'Where does the ruler balance?', difficulty: 2,
  generate: (r) => { let xs: number[]; do xs = distinct(r, r.int(3, 4), 0, 10).sort((a, b) => a - b); while (xs.reduce((s, x) => s + x, 0) % xs.length !== 0 || Math.abs(xs.reduce((s, x) => s + x, 0) / xs.length - 5) < 0.6); return { xs }; },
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
