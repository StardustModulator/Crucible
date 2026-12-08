// Algebra I: letters for numbers, lines, parabolas, maps, growth, sums, sets, regions, logs.
// Each probe predicts on a picture built from the concept's prerequisites only.
import {
  defineProbe, scene2, lineScene, hop, hops, ring, nudge, bracket, note, mark,
  truthPoint, truthText, truthArrow, distinct, shuffled, scramble, snapTo, n, PI,
  type El2, type V2, type Rng, type Scene2,
} from '../kit.ts';
import { solve, mulV, rot2, dist, clamp } from '@crucible/math';

// ───────────── helpers (local to this layer) ─────────────
type View = readonly [number, number, number, number];
type P2 = readonly [number, number];
const sgn = (b: number) => (b < 0 ? ` − ${n(-b)}` : ` + ${n(b)}`);
const coef = (a: number, v = 'x') => (a === 1 ? v : a === -1 ? `−${v}` : `${n(a)}${v}`);
/** "3x − 1", "−x", "2x" … */
const lin = (a: number, b: number, v = 'x') => (a === 0 ? n(b) : b === 0 ? coef(a, v) : `${coef(a, v)}${sgn(b)}`);
/** "x² − 2x − 8" */
const quad = (b: number, c: number) => `x²${b === 0 ? '' : b === 1 ? ' + x' : b === -1 ? ' − x' : sgn(b) + 'x'}${c === 0 ? '' : sgn(c)}`;
/** A bracket hint clamped to the drawn line [lo, hi]. */
const brk = (lo: number, hi: number, a: number, b: number, y = 0) => bracket(Math.max(a, lo), Math.min(b, hi), y);
/** H3 bracket of half-width w around the answer, shifted by an offset derived from the instance (`key`), so the
 *  answer is never the bracket's midpoint (clicking the middle must not be a free answer). */
function offRange(lo: number, hi: number, ans: number, w: number, key: number): [number, number] {
  const offs = w >= 3 ? [-2, -1, 1, 2] : [-1, 1], k0 = Math.abs(Math.round(key)) % offs.length;
  for (let j = 0; j < offs.length; j++) {
    const s = offs[(k0 + j) % offs.length]!;
    let a = ans - w + s, b = ans + w + s;
    if (b > hi) { a -= b - hi; b = hi; }             // slide back inside the line instead of clipping (clipping can re-centre it)
    if (a < lo) { b += lo - a; a = lo; }
    a = Math.max(a, lo); b = Math.min(b, hi);
    if (ans >= a && ans <= b && Math.abs((a + b) / 2 - ans) > 1e-9) return [a, b];
  }
  return [Math.max(lo, ans - w), Math.min(hi, ans + w)];
}
const offBrk = (lo: number, hi: number, ans: number, w: number, key: number, y = 0) => { const [a, b] = offRange(lo, hi, ans, w, key); return bracket(a, b, y); };
/** A complex number as text: "3 − 2i", "−1 + i", "−i", "4". */
const cx = (a: number, b: number) => {
  const bi = Math.abs(b) === 1 ? 'i' : `${n(Math.abs(b))}i`;
  if (b === 0) return n(a);
  if (a === 0) return b < 0 ? `−${bi}` : bi;
  return `${n(a)}${b < 0 ? ' − ' : ' + '}${bi}`;
};
const sum = (xs: readonly number[]) => xs.reduce((s, x) => s + x, 0);
const range = (a: number, b: number) => Array.from({ length: b - a + 1 }, (_, k) => a + k);
const SUP = '⁰¹²³⁴⁵⁶⁷⁸⁹';
const sup = (k: number) => (k < 0 ? '⁻' : '') + String(Math.abs(k)).split('').map((d) => SUP[Number(d)]).join('');

/** Grid + labelled x-axis (number line) + small y labels. */
function axes(v: View): El2[] {
  const [x0, y0, x1, y1] = v;
  const els: El2[] = [
    { k: 'grid', step: 1, role: 'fixed' },
    { k: 'numberline', from: Math.ceil(x0 + 0.3), to: Math.floor(x1 - 0.3), step: 1, role: 'fixed', opacity: 0.6 },
  ];
  for (let y = Math.ceil(y0 + 0.3); y <= y1 - 0.3; y++) if (y !== 0) els.push({ k: 'point', at: [0, y], size: 0, role: 'fixed', label: n(y) });
  return els;
}
/** Grid and unlabelled x ticks: axes for small choice thumbnails. */
const thumb = (v: View): El2[] => [{ k: 'grid', step: 1, role: 'fixed' },
  { k: 'numberline', from: Math.ceil(v[0] + 0.3), to: Math.floor(v[2] - 0.3), step: 1, role: 'fixed', opacity: 0.6, labels: false }];
const plot = (v: View, ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(v, ...axes(v), ...els);
/** A plain grid with axes but no labels: for picture-choice thumbnails. */
const mini = (v: View, ...els: (El2 | false | null | undefined)[]): Scene2 =>
  scene2(v, { k: 'grid', step: 1, role: 'fixed' }, ...els);
const curve = (f: (x: number) => number, from: number, to: number, role: El2['role'] = 'given', label?: string): El2 =>
  ({ k: 'curve', f, from, to, role, width: 2.5, ...(label ? { label } : {}) });
const seg = (a: P2, b: P2, role: El2['role'] = 'hint', dash = false, width = 2): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const box = (x0: number, y0: number, x1: number, y1: number, role: El2['role'] = 'given', fill = false): El2 =>
  ({ k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, role, ...(fill ? { fill } : {}) });
const lbl = (at: P2, text: string, role: El2['role'] = 'given'): El2 => ({ k: 'point', at, size: 0, role, label: text });
/** H1 frame around a line of scene text (20px bold); `choice` probes get a shorter stage. */
const tbox = (v: View, at: P2, text: string, choice = false): El2 => {
  const k = Math.min(1380 / (v[2] - v[0]), (choice ? 488 : 680) / (v[3] - v[1])), hw = (text.length * 5.8 + 16) / k, hh = 20 / k;
  return box(at[0] - hw, at[1] - hh, at[0] + hw, at[1] + hh, 'hint');
};
/** Evenly spaced samples. */
const xsOf = (from: number, to: number, k: number) => Array.from({ length: k }, (_, i) => from + ((to - from) * i) / (k - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(sum(a.map((x, k) => (x - b[k]!) ** 2)) / a.length);
/** Draw y = f(x); far off-screen values are capped (the stage clips them) so every number stays finite. */
const clipCurve = (f: (x: number) => number, from: number, to: number, ylo: number, yhi: number, role: El2['role'], label?: string): El2 =>
  ({ k: 'param', f: (s) => [s, clamp(f(s), ylo - 30, yhi + 30)], from, to, role, width: 2.5, ...(label ? { label } : {}) });
/** Zeros of f on [a, b] (sign changes and exact zeros), de-duplicated. */
function zerosOf(f: (x: number) => number, a: number, b: number, h = 0.005): number[] {
  const out: number[] = [];
  for (let x = a; x < b; x += h) {
    const p = f(x), q = f(x + h);
    const z = p === 0 ? x : p * q < 0 ? x + (h * p) / (p - q) : null;
    if (z !== null && (out.length === 0 || z - out[out.length - 1]! > 0.05)) out.push(z);
  }
  return out;
}
/** Polygon of the part of box [x0,x1]×[y0,y1] where a·x + b·y > c (one-plane clip). */
function halfBox(a: number, b: number, c: number, v: View): V2[] {
  const [x0, y0, x1, y1] = v, poly: V2[] = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], out: V2[] = [];
  const g = (p: V2) => a * p[0] + b * p[1] - c;
  for (let i = 0; i < 4; i++) {
    const P = poly[i]!, Q = poly[(i + 1) % 4]!, gp = g(P), gq = g(Q);
    if (gp > 0) out.push(P);
    if ((gp > 0) !== (gq > 0)) { const t = gp / (gp - gq); out.push([P[0] + (Q[0] - P[0]) * t, P[1] + (Q[1] - P[1]) * t]); }
  }
  return out;
}
/** The visible piece of the line a·x + b·y = c inside view v. */
function lineIn(a: number, b: number, c: number, v: View): [V2, V2] {
  const [x0, y0, x1, y1] = v;
  if (Math.abs(b) < 1e-9) return [[c / a, y0], [c / a, y1]];
  if (Math.abs(a) < 1e-9) return [[x0, c / b], [x1, c / b]];
  const pts: V2[] = [];
  for (const x of [x0, x1]) { const y = (c - a * x) / b; if (y >= y0 - 1e-9 && y <= y1 + 1e-9) pts.push([x, y]); }
  for (const y of [y0, y1]) { const x = (c - b * y) / a; if (x > x0 + 1e-9 && x < x1 - 1e-9) pts.push([x, y]); }
  return [pts[0] ?? [x0, y0], pts[1] ?? [x1, y1]];
}

// ═════════════ algebra.variables ═════════════
const varShift = defineProbe<{ x: number; k: number }, number>({
  id: 'algebra.variables/shift', concept: 'algebra.variables', pattern: 'place-point', prompt: 'Where does the expression sit?', difficulty: 1,
  generate: (r) => { const x = r.int(-6, 6); let k = 0; do k = r.sign() * r.int(1, 4); while (Math.abs(x + k) > 9); return { x, k }; },
  scene: ({ x, k }) => lineScene(-10, 10,
    { k: 'point', at: [x, 0], role: 'accent', size: 8, label: 'x' },
    { k: 'text', at: [-6, 1.9], text: `x = ${n(x)}` },
    { k: 'text', at: [6, 1.9], text: `x ${k > 0 ? '+' : '−'} ${Math.abs(k)} = ?` }),
  widget: ({ x }) => ({ k: 'value', min: -10, max: 10, step: 1, start: x > 0 ? -10 : 10, display: 'numberline' }),
  truth: ({ x, k }) => x + k,
  reveal: ({ x, k }) => [...hop(x, x + k, 'truth'), truthPoint([x + k, 0], n(x + k))],
  hints: ({ x, k }) => [
    [ring([x, 0])],
    [nudge([x, -0.9], [x + Math.sign(k) * 2.2, -0.9], k > 0 ? 'right' : 'left')],
    [offBrk(-10, 10, x + k, 3, x - k)],
    hops(x, Math.sign(k), Math.abs(k), 'hint'),
  ],
  misconceptions: [
    { test: (p, { x, k }) => p === x - k, hint: ({ x, k }) => [note([x, -1.7], k > 0 ? '+ goes right' : '− goes left')] },
    { test: (p, { x, k }) => p === k && x !== 0, hint: ({ x }) => [ring([x, 0]), note([x, -1.7], 'start at x')] },
  ],
});

const varFollow = defineProbe<{ a: number; b: number; k: number }, number>({
  id: 'algebra.variables/follow', concept: 'algebra.variables', pattern: 'place-point', prompt: 'x moved. Where is x + k now?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.int(-7, 7), b = r.int(-7, 7), k = r.sign() * r.int(2, 4);
      if (Math.abs(b - a) >= 3 && Math.abs(a + k) <= 9 && Math.abs(b + k) <= 9 && b + k !== a + k) return { a, b, k };
    }
  },
  cause: 1.2,
  scene: ({ a, b, k }, t) => {
    const x = a + (b - a) * Math.min(1, t * 1.25);
    return lineScene(-10, 10,
      { k: 'point', at: [a, 0], role: 'fixed', size: 6, label: 'old x', opacity: 0.6 },
      { k: 'point', at: [a + k, 0], role: 'fixed', size: 6, label: `old x${k > 0 ? '+' : '−'}${Math.abs(k)}`, opacity: 0.6 },
      { k: 'arrow', from: [a, 0.8], to: [x, 0.8], role: 'accent', width: 2.5 },
      { k: 'point', at: [x, 0], role: 'accent', size: 8, label: 'x' },
      { k: 'text', at: [-8, 2.0], text: `k = ${n(k)}` });
  },
  widget: ({ b }) => ({ k: 'value', min: -10, max: 10, step: 1, start: b > 0 ? -10 : 10, display: 'numberline' }),
  truth: ({ b, k }) => b + k,
  reveal: ({ b, k }) => [...hop(b, b + k, 'truth'), truthPoint([b + k, 0], n(b + k))],
  hints: ({ a, b, k }) => [
    [ring([b, 0])],
    [{ k: 'interval', a: Math.min(a, a + k), b: Math.max(a, a + k), y: -0.8, role: 'hint' }, note([a + k / 2, -1.5], 'same gap')],
    [offBrk(-10, 10, b + k, 3, a + b)],
    hops(b, Math.sign(k), Math.abs(k), 'hint'),
  ],
  misconceptions: [
    { test: (p, { a, k }) => p === a + k, hint: ({ b }) => [ring([b, 0]), note([b, 1.6], 'x is here now')] },
    { test: (p, { b, k }) => p === b - k, hint: ({ b, k }) => [note([b, 1.6], k > 0 ? '+ goes right' : '− goes left')] },
  ],
});

// ═════════════ algebra.expressions ═════════════
const exprLine = defineProbe<{ a: number; b: number; x: number }, number>({
  id: 'algebra.expressions/evaluate-line', concept: 'algebra.expressions', pattern: 'place-point', prompt: 'Where is the value on the line?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.pick([2, 3, -2, -3]), x = r.sign() * r.int(1, 3), b = r.int(-5, 5), v = a * x + b;
      if (b !== 0 && Math.abs(v) <= 11 && v !== x) return { a, b, x };
    }
  },
  scene: ({ a, b, x }) => lineScene(-12, 12,
    { k: 'point', at: [x, 0], role: 'accent', size: 8, label: 'x' },
    { k: 'text', at: [-6, 1.9], text: `x = ${n(x)}` },
    { k: 'text', at: [6, 1.9], text: lin(a, b) }),
  widget: ({ x }) => ({ k: 'value', min: -12, max: 12, step: 1, start: x > 0 ? -12 : 12, display: 'numberline' }),
  truth: ({ a, b, x }) => a * x + b,
  reveal: ({ a, b, x }) => [{ k: 'point', at: [a * x, 0], role: 'truth', size: 5, label: `${n(a)}x` }, ...hop(a * x, a * x + b, 'truth'), truthPoint([a * x + b, 0], n(a * x + b))],
  hints: ({ a, b, x }) => [
    [tbox([-12.8, -2.2, 12.8, 2.6], [6, 1.9], lin(a, b))],
    [note([6, 1.0], '× before +'), nudge([0, -0.9], [Math.sign(a * x) * 3, -0.9], a * x < 0 ? `${n(a)}x < 0` : `${n(a)}x > 0`)],
    [offBrk(-12, 12, a * x + b, 3, a + b + x)],
    [mark([a * x, 0], `${n(a)} × ${n(x)}`)],
  ],
  misconceptions: [
    { test: (p, { a, b, x }) => p === a * x - b, hint: ({ b }) => [note([-6, 1.0], b > 0 ? `then + ${b}` : `then − ${-b}`)] },
    { test: (p, { a, b, x }) => p === a + x + b, hint: ({ a }) => [note([-6, 1.0], `${n(a)}x = ${n(a)} × x`)] },
    { test: (p, { a, b, x }) => p === -a * x + b, hint: ({ a, x }) => [note([-6, 1.0], a * x < 0 ? '+ × − is −' : '− × − is +')] },
  ],
});

const exprSquare = defineProbe<{ x: number; c: number }, number>({
  id: 'algebra.expressions/square-value', concept: 'algebra.expressions', pattern: 'set-value', prompt: 'What is the value?', difficulty: 2,
  generate: (r) => { const x = (r() < 0.7 ? -1 : 1) * r.int(2, 4); let c = 0; do c = r.int(-6, 6); while (c === 0); return { x, c }; },
  scene: ({ x, c }) => {
    const s = Math.abs(x), els: El2[] = [box(0, 0, s, s, 'given')];
    for (let k = 1; k < s; k++) els.push(seg([k, 0], [k, s], 'fixed', false, 1), seg([0, k], [s, k], 'fixed', false, 1));
    // The tiles show the size |x|·|x| (a side is a length, never negative); the sign rule is written beside them.
    return scene2([-1.5, -2.4, 9.5, 5.4], ...els,
      { k: 'text', at: [s / 2, -0.7], text: String(s) }, { k: 'text', at: [-0.8, s / 2], text: String(s) },
      x < 0 && { k: 'text', at: [s / 2, -1.6], text: `x² = (${n(x)})·(${n(x)})`, size: 16, role: 'fixed' },
      { k: 'text', at: [6.8, 3.2], text: `x = ${n(x)}` },
      { k: 'text', at: [6.8, 1.6], text: `x²${sgn(c)}` });
  },
  widget: () => ({ k: 'value', min: -10, max: 25, step: 1, display: 'slider', start: -10 }),
  truth: ({ x, c }) => x * x + c,
  reveal: ({ x, c }) => [truthText([6.8, 0.2], `${x * x}${sgn(c)} = ${x * x + c}`)],
  hints: ({ x, c }) => [
    [box(-0.18, -0.18, Math.abs(x) + 0.18, Math.abs(x) + 0.18, 'hint')],
    [note([6.8, 4.6], x < 0 ? '− × − = +' : 'x × x')],
    [note([6.8, 0.2], c > 0 ? `tiles, then + ${c}` : `tiles, then − ${-c}`)],
    [note([Math.abs(x) / 2, Math.abs(x) + 0.65], `${x < 0 ? `(${n(x)})` : n(x)}² = ${x * x}`)],
  ],
  misconceptions: [
    { test: (p, { x, c }) => p === -x * x + c, hint: () => [note([6.8, -0.9], 'square is positive')] },
    { test: (p, { x, c }) => p === 2 * x + c || p === 2 * Math.abs(x) + c, hint: () => [note([6.8, -0.9], 'x² = x · x')] },
  ],
});

// −3² squares first (−9); (−3)² squares the bracket (9). The same rule makes −x² at x = −3 equal −9.
type BrForm = 'neg-sq' | 'sq-neg' | 'neg-x';
const brText = (s: number, f: BrForm) => (f === 'neg-sq' ? `−${s}²` : f === 'sq-neg' ? `(−${s})²` : '−x²');
const brVal = (s: number, f: BrForm) => (f === 'sq-neg' ? s * s : -s * s);
const exprBrackets = defineProbe<{ s: number; form: BrForm }, number>({
  id: 'algebra.expressions/brackets-matter', concept: 'algebra.expressions', pattern: 'place-point', prompt: 'Where is the value on the line?', difficulty: 2,
  generate: (r) => ({ s: r.int(2, 4), form: r.pick(['neg-sq', 'sq-neg', 'neg-x'] as const) }),
  scene: ({ s, form }) => lineScene(-16, 16,
    { k: 'text', at: [form === 'neg-x' ? 3 : 0, 1.9], text: brText(s, form), size: 24 },
    form === 'neg-x' && { k: 'text', at: [-3, 1.9], text: `x = −${s}`, role: 'accent' }),
  widget: () => ({ k: 'value', min: -16, max: 16, step: 1, start: 0, display: 'numberline' }),
  truth: ({ s, form }) => brVal(s, form),
  reveal: ({ s, form }) => [truthPoint([brVal(s, form), 0], n(brVal(s, form))),
    truthText([0, -1.6], form === 'sq-neg' ? `(−${s})·(−${s}) = ${s * s}` : form === 'neg-sq' ? `−(${s}·${s}) = −${s * s}` : `−(−${s})² = −${s * s}`, 18)],
  hints: ({ s, form }) => [
    [tbox([-16.8, -2.2, 16.8, 2.6], [form === 'neg-x' ? 3 : 0, 1.9], `${brText(s, form)}  `)],
    [note([0, 1.0], form === 'sq-neg' ? 'bracket first' : 'square first')],
    [offBrk(-16, 16, brVal(s, form), 3, s + form.length)],
    [note([0, -2.6], form === 'sq-neg' ? `(−${s})·(−${s}): − × − = +` : `${s} · ${s} = ${s * s}, then −`)],
  ],
  misconceptions: [
    { test: (p, { s, form }) => p === -brVal(s, form), hint: ({ form }) => [note([0, -1.6], form === 'sq-neg' ? '− × − = +' : 'square first, then −')] },
    { test: (p, { s }) => Math.abs(p) === 2 * s, hint: ({ s }) => [note([0, -1.6], `${s}² = ${s} × ${s}`)] },
  ],
});

// ═════════════ algebra.distribute ═════════════
const distArea = defineProbe<{ a: number; b: number; c: number }, number>({
  id: 'algebra.distribute/area-split', concept: 'algebra.distribute', pattern: 'set-value', prompt: 'How many tiles in the whole rectangle?', difficulty: 1,
  generate: (r) => ({ a: r.int(2, 5), b: r.int(2, 6), c: r.int(1, 4) }),
  scene: ({ a, b, c }) => scene2([-1.4, -2.3, 11.4, 7.6],
    box(0, 0, b, a, 'given', true), box(b, 0, b + c, a, 'accent', true),
    { k: 'text', at: [-0.7, a / 2], text: String(a) }, { k: 'text', at: [b / 2, a + 0.6], text: String(b) }, { k: 'text', at: [b + c / 2, a + 0.6], text: String(c) },
    { k: 'text', at: [(b + c) / 2, a + 1.7], text: `${a}(${b} + ${c})` }),
  widget: () => ({ k: 'value', min: 0, max: 60, step: 1, display: 'slider', start: 0 }),
  truth: ({ a, b, c }) => a * (b + c),
  reveal: ({ a, b, c }) => [
    ...range(1, a - 1).map((k) => seg([0, k], [b + c, k], 'truth', false, 1)),
    ...range(1, b + c - 1).map((k) => seg([k, 0], [k, a], 'truth', false, 1)),
    truthText([b / 2, a / 2], String(a * b)), truthText([b + c / 2, a / 2], String(a * c)),
    truthText([(b + c) / 2, -0.7], `${a * b} + ${a * c} = ${a * (b + c)}`)],
  hints: ({ a, b, c }) => [
    [box(0.12, 0.12, b - 0.12, a - 0.12, 'hint'), box(b + 0.12, 0.12, b + c - 0.12, a - 0.12, 'hint')],
    [note([b / 2, a + 1.15], `${a} × ${b}`)],
    [note([b + c / 2, a / 2 - 0.9], `${a}×${c}`)],
    [...range(1, a - 1).map((k) => seg([0, k], [b, k], 'hint', false, 1)), ...range(1, b - 1).map((k) => seg([k, 0], [k, a], 'hint', false, 1)), note([b / 2, -0.7], `${a * b} + …`)],
  ],
  misconceptions: [
    { test: (p, { a, b, c }) => p === a * b + c, hint: ({ a, b, c }) => [note([(b + c) / 2, -1.7], `right part: ${a} rows`)] },
    { test: (p, { a, b, c }) => p === a + b + c, hint: ({ b, c }) => [note([(b + c) / 2, -1.7], 'area = tall × wide')] },
  ],
});

const distExpand = defineProbe<{ a: number; c: number }, number>({
  id: 'algebra.distribute/expand-x', concept: 'algebra.distribute', pattern: 'set-value', prompt: 'How big is the right piece?', difficulty: 2,
  generate: (r) => ({ a: r.int(2, 5), c: r.int(2, 5) }),
  scene: ({ a, c }) => scene2([-1.4, -2.4, 11.4, 7.8],
    box(0, 0, 5, a, 'given', true), box(5, 0, 5 + c, a, 'accent', true),
    { k: 'text', at: [-0.7, a / 2], text: String(a) }, { k: 'text', at: [2.5, a + 0.6], text: 'x' }, { k: 'text', at: [5 + c / 2, a + 0.6], text: String(c) },
    { k: 'text', at: [2.5, a / 2], text: `${a}x` }, { k: 'text', at: [5 + c / 2, a / 2], text: '?' },
    { k: 'text', at: [(5 + c) / 2, a + 1.8], text: `${a}(x + ${c}) = ${a}x + ?` }),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, display: 'slider', start: 0 }),
  truth: ({ a, c }) => a * c,
  reveal: ({ a, c }) => [truthText([5 + c / 2, -0.7], `${a} × ${c} = ${a * c}`)],
  hints: ({ a, c }) => [
    [ring([5 + c / 2, a / 2], Math.min(c, a) * 0.6)],
    [nudge([5 + c + 0.5, 0], [5 + c + 0.5, a], `${a} tall`)],
    range(1, a - 1).map((k) => seg([5, k], [5 + c, k], 'hint', false, 1.5)),
    [note([5 + c / 2, -0.7], `${a} rows of ${c}`)],
  ],
  misconceptions: [
    { test: (p, { c }) => p === c, hint: ({ a, c }) => [note([(5 + c) / 2, -1.8], `${a} rows, not 1`)] },
    { test: (p, { a, c }) => p === a + c, hint: ({ c }) => [note([(5 + c) / 2, -1.8], 'area = tall × wide')] },
  ],
});

// a(x − c) with a signed multiplier: a box grid (row a, columns x and −c); the '?' cell is a × (−c).
const distSigned = defineProbe<{ a: number; c: number }, number>({
  id: 'algebra.distribute/signed-grid', concept: 'algebra.distribute', pattern: 'place-point', prompt: 'What goes in the empty box?', difficulty: 2,
  generate: (r) => ({ a: r.pick([-3, -2, 2, 3]), c: r.int(1, 5) }),
  scene: ({ a, c }) => scene2([-15.8, -2.2, 15.8, 8.6], { k: 'numberline', from: -15, to: 15, step: 1, role: 'fixed' },
    box(-7, 3, -2, 5.4, 'given'), box(-2, 3, 3, 5.4, 'accent'),
    { k: 'text', at: [-8.2, 4.2], text: n(a) }, { k: 'text', at: [-4.5, 6.1], text: 'x' }, { k: 'text', at: [0.5, 6.1], text: `−${c}`, role: 'accent' },
    { k: 'text', at: [-4.5, 4.2], text: `${n(a)}x` }, { k: 'text', at: [0.5, 4.2], text: '?', role: 'accent' },
    { k: 'text', at: [0, 7.6], text: `${n(a)}(x − ${c}) = ${n(a)}x + ?` }),
  widget: () => ({ k: 'value', min: -15, max: 15, step: 1, start: 0, display: 'numberline' }),
  truth: ({ a, c }) => -a * c,
  reveal: ({ a, c }) => [truthText([0.5, 2.2], `${n(a)} × (−${c}) = ${n(-a * c)}`, 18), truthPoint([-a * c, 0], n(-a * c)),
    truthText([8.6, 4.2], `${n(a)}x ${a > 0 ? '−' : '+'} ${Math.abs(a * c)}`)],
  hints: ({ a, c }) => [
    [box(-1.8, 3.2, 2.8, 5.2, 'hint')],
    [note([0.5, 2.2], `${n(a)} × (−${c})`)],
    [offBrk(-15, 15, -a * c, 3, a + c)],
    [note([6.6, 4.7], a < 0 ? '− × − = +' : '+ × − = −'), note([6.6, 3.7], `${Math.abs(a)} × ${c} = ${Math.abs(a * c)}`)],
  ],
  misconceptions: [
    { test: (p, { a, c }) => p === a * c, hint: ({ a }) => [note([6.6, 5.8], a < 0 ? '− × − = +' : 'part is negative')] },
    { test: (p, { c }) => Math.abs(p) === c, hint: () => [note([6.6, 5.8], 'multiply both parts')] },
  ],
});

// ═════════════ algebra.solve-linear ═════════════
const solveBalance = defineProbe<{ k: number; x: number; m: number }, number>({
  id: 'algebra.solve-linear/balance', concept: 'algebra.solve-linear', pattern: 'set-value', prompt: 'How heavy is one x box?', difficulty: 2,
  generate: (r) => { for (;;) { const k = r.int(2, 4), x = r.int(1, 5), m = r.int(1, 6); if (k * x + m <= 20) return { k, x, m }; } },
  scene: ({ k, x, m }) => {
    const R = k * x + m, els: El2[] = [];
    for (let j = 0; j < k; j++) { const x0 = -6 + j * 0.95; els.push(box(x0, 1.6, x0 + 0.8, 2.4, 'accent', true), { k: 'text', at: [x0 + 0.4, 2.0], text: 'x', role: 'accent' }); }
    const left: V2[] = range(0, m - 1).map((j) => [-1.9 + (j % 3) * 0.45, 1.85 + Math.floor(j / 3) * 0.45]);
    const right: V2[] = range(0, R - 1).map((j) => [1.4 + (j % 5) * 0.45, 1.85 + Math.floor(j / 5) * 0.45]);
    return scene2([-7, -1, 7, 6],
      { k: 'polyline', pts: [[0, 1.5], [-0.7, 0], [0.7, 0]], closed: true, fill: true, role: 'fixed' },
      seg([-6.3, 1.5], [6.3, 1.5], 'given', false, 4),
      ...els, { k: 'dots', pts: left, role: 'given', size: 7 }, { k: 'dots', pts: right, role: 'given', size: 7 },
      { k: 'text', at: [0, 5.2], text: `${k}x + ${m} = ${R}` });
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 1, display: 'slider', start: 0 }),
  truth: ({ k, x, m }) => solve([[k]], [k * x + m - m])![0]!,
  reveal: ({ k, x, m }) => [truthText([0, 4.2], `x = (${k * x + m} − ${m}) ÷ ${k} = ${x}`)],
  hints: ({ k, x, m }) => {
    const cross = (p: V2): El2[] => [seg([p[0] - 0.17, p[1] - 0.17], [p[0] + 0.17, p[1] + 0.17], 'hint', false, 2.5), seg([p[0] - 0.17, p[1] + 0.17], [p[0] + 0.17, p[1] - 0.17], 'hint', false, 2.5)];
    return [
      [ring([-1.45, 2.1], 0.9)],
      [note([-3.6, 4.2], `− ${m} both sides`)],
      [...range(0, m - 1).flatMap((j) => [...cross([-1.9 + (j % 3) * 0.45, 1.85 + Math.floor(j / 3) * 0.45]), ...cross([1.4 + (j % 5) * 0.45, 1.85 + Math.floor(j / 5) * 0.45])]), note([3.6, 4.2], `${k}x = ${k * x}`)],
      [note([0, 3.5], `${k * x} ÷ ${k} = ?`)],
    ];
  },
  misconceptions: [
    { test: (p, { k, x, m }) => p === (k * x + 2 * m) / k, hint: ({ m }) => [note([0, -0.55], `take ${m} away`)] },
    { test: (p, { k, x }) => p === k * x, hint: ({ k }) => [note([0, -0.55], `share into ${k}`)] },
  ],
});

const solveUndo = defineProbe<{ a: number; x: number; b: number }, number>({
  id: 'algebra.solve-linear/undo-line', concept: 'algebra.solve-linear', pattern: 'place-point', prompt: 'Which x makes it true?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const a = r.pick([2, 3, 4, -2, -3]), x = r.int(-6, 6), b = r.sign() * r.int(1, 8);
      if (x !== 0 && Math.abs(a * x + b) <= 20) return { a, x, b };
    }
  },
  scene: ({ a, x, b }) => lineScene(-10, 10, { k: 'text', at: [0, 1.9], text: `${lin(a, b)} = ${n(a * x + b)}` }),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'numberline' }),
  truth: ({ a, x, b }) => solve([[a]], [a * x + b - b])![0]!,
  reveal: ({ x }) => [truthPoint([x, 0], `x = ${n(x)}`)],
  hints: ({ a, x, b }) => [
    [tbox([-10.8, -2.2, 10.8, 2.6], [0, 1.9], `${lin(a, b)} = ${n(a * x + b)}`)],
    [note([0, 1.0], b > 0 ? `− ${b} both sides` : `+ ${-b} both sides`)],
    [offBrk(-10, 10, x, 3, a + b + x)],
    [note([0, -1.6], `${n(a)}x = ${n(a * x)}`)],
  ],
  misconceptions: [
    { test: (p, { a, x, b }) => p === (a * x + 2 * b) / a, hint: ({ b }) => [note([-6.5, -1.6], b > 0 ? 'undo + with −' : 'undo − with +')] },
    { test: (p, { x }) => p === -x, hint: ({ a }) => [note([-6.5, -1.6], a < 0 ? `÷ (${n(a)}) flips sign` : 'check the sign')] },
  ],
});

// ═════════════ algebra.inequalities ═════════════
const ineqPaint = defineProbe<{ a: number; b: number; t: number; op: '>' | '<' }, [number, number]>({
  id: 'algebra.inequalities/paint', concept: 'algebra.inequalities', pattern: 'mark-interval', prompt: 'Paint where it is true.', difficulty: 2,
  generate: (r) => ({ a: r.pick([2, 3, -2, -3, -1]), b: r.int(-5, 5), t: r.int(-6, 6), op: r.pick(['>', '<'] as const) }),
  scene: ({ a, b, t, op }) => lineScene(-10, 10, { k: 'text', at: [0, 1.9], text: `${lin(a, b)} ${op} ${n(a * t + b)}` }),
  widget: () => ({ k: 'interval', min: -10, max: 10, step: 1 }),
  truth: ({ a, t, op }) => ((a > 0) === (op === '>') ? [t, 10] : [-10, t]),
  reveal: ({ a, t, op }) => { const right = (a > 0) === (op === '>'); return [{ k: 'arrow', from: [t, 0.7], to: [right ? 10.4 : -10.4, 0.7], role: 'truth', width: 7 }, { k: 'interval', a: t, b: t, y: 0.7, role: 'truth', openA: true, openB: true }, truthText([t, 1.4], `x ${right ? '>' : '<'} ${n(t)}`)]; },
  hints: ({ a, b, t, op }) => {
    const right = (a > 0) === (op === '>'), tp = t === 0 ? 3 : 0, val = a * tp + b;
    return [
      [tbox([-10.8, -2.2, 10.8, 2.6], [0, 1.9], `${lin(a, b)} ${op} ${n(a * t + b)}`)],
      [note([0, 1.0], a < 0 ? '÷ negative flips' : 'boundary first')],
      [offBrk(-10, 10, t, 2, a + b + t)],
      [mark([tp, 0], `x = ${tp}: ${n(val)}`), note([tp, -1.6], (op === '>' ? val > a * t + b : val < a * t + b) ? 'true here' : 'false here')],
    ];
  },
  misconceptions: [
    { test: (p, { a, t, op }) => { const right = (a > 0) === (op === '>'); return right ? p[1] === t && p[0] === -10 : p[0] === t && p[1] === 10; },
      hint: ({ t }) => { const tp = t === 0 ? 3 : 0; return [mark([tp, 0], 'test a point')]; } },
  ],
});

const ineqCount = defineProbe<{ a: number; b: number; t: number; op: '<' | '≤' | '>' | '≥' }, number>({
  id: 'algebra.inequalities/count-dots', concept: 'algebra.inequalities', pattern: 'count', prompt: 'How many dots make it true?', difficulty: 2,
  generate: (r) => ({ a: r.pick([2, 3]), b: r.int(-4, 4), t: r.int(2, 8), op: r.pick(['<', '≤', '>', '≥'] as const) }),
  scene: ({ a, b, t, op }) => lineScene(0, 10,
    { k: 'dots', pts: range(0, 10).map((x): V2 => [x, 0]), role: 'given', size: 6 },
    { k: 'text', at: [5, 1.9], text: `${lin(a, b)} ${op} ${a * t + b}` }),
  widget: () => ({ k: 'count', max: 11, start: 0 }),
  truth: ({ a, b, t, op }) => range(0, 10).filter((x) => { const v = a * x + b, c = a * t + b; return op === '<' ? v < c : op === '≤' ? v <= c : op === '>' ? v > c : v >= c; }).length,
  reveal: ({ t, op }) => {
    const ok = range(0, 10).filter((x) => (op === '<' ? x < t : op === '≤' ? x <= t : op === '>' ? x > t : x >= t));
    return [{ k: 'dots', pts: ok.map((x): V2 => [x, 0]), role: 'truth', size: 8 }, truthText([5, -1.6], `x ${op} ${t}`)];
  },
  hints: ({ a, b, t, op }) => {
    const c = a * t + b, ok0 = op === '<' ? b < c : op === '≤' ? b <= c : op === '>' ? b > c : b >= c;
    return [
      [tbox([-0.8, -2.2, 10.8, 2.6], [5, 1.9], `${lin(a, b)} ${op} ${c}`)],
      [mark([0, 0], `x = 0: ${n(b)} ${op} ${c}`), note([0.9, 0.55], ok0 ? 'true' : 'false', 15)],
      [ring([t, 0], 0.3), nudge([t, -0.9], [t + (op === '<' || op === '≤' ? -2 : 2), -0.9], op === '<' || op === '≤' ? 'smaller x' : 'bigger x')],
      [mark([t, 0]), note([t, 0.6], `${a}·${t}${sgn(b)} = ${c}`, 15), note([t, 1.15], op === '≤' || op === '≥' ? `${t} counts` : `${t} does not`)],
    ];
  },
  misconceptions: [
    { test: (p, { t, op }) => { const strict = op === '<' || op === '>'; const cnt = op === '<' || op === '≤' ? t + (strict ? 0 : 1) : 10 - t + (strict ? 0 : 1); return Math.abs(p - cnt) === 1; },
      hint: ({ t }) => [ring([t, 0]), note([5, -1.6], `check x = ${t}`)] },
  ],
});

// ═════════════ algebra.sum-notation ═════════════
interface Term { t: string; f: (i: number) => number; alt: (i: number) => number }
const TERMS: Term[] = [
  { t: '2i', f: (i) => 2 * i, alt: (i) => i + 2 },
  { t: 'i + 1', f: (i) => i + 1, alt: (i) => i },
  { t: 'i²', f: (i) => i * i, alt: (i) => 2 * i },
  { t: '3i − 1', f: (i) => 3 * i - 1, alt: (i) => 3 * i },
  { t: '5 − i', f: (i) => 5 - i, alt: (i) => i - 5 },
];
const sumStack = defineProbe<{ term: number; n: number }, number>({
  id: 'algebra.sum-notation/stack', concept: 'algebra.sum-notation', pattern: 'place-point', prompt: 'Where does the stacked sum end?', difficulty: 2,
  generate: (r) => { for (;;) { const term = r.int(0, 3), nn = r.int(3, 5), T = TERMS[term]!; const s = sum(range(1, nn).map(T.f)); if (s <= 30 && s >= 8) return { term, n: nn }; } },
  scene: ({ term, n: N }) => {
    const T = TERMS[term]!, els: El2[] = [];
    range(1, N).forEach((i) => {
      const y = 0.8 + 0.7 * (i - 1), v = T.f(i);
      els.push({ k: 'segment', a: [0, y], b: [v, y], role: i % 2 ? 'given' : 'accent', width: 9 }, lbl([-2.4, y + 0.05], `i = ${i}`, 'fixed'));
    });
    return scene2([-3, -2.2, 31, 6.3], { k: 'numberline', from: 0, to: 30, step: 1, role: 'fixed' }, ...els,
      { k: 'text', at: [20, 5.4], text: `Σ ${T.t},  i = 1…${N}` });
  },
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, start: 0, display: 'numberline' }),
  truth: ({ term, n: N }) => sum(range(1, N).map(TERMS[term]!.f)),
  reveal: ({ term, n: N }) => {
    const f = TERMS[term]!.f; let s = 0; const out: El2[] = [];
    range(1, N).forEach((i) => { out.push({ k: 'segment', a: [s, 0.25], b: [s + f(i), 0.25], role: 'truth', width: 6 }); s += f(i); });
    return [...out, truthPoint([s, 0], String(s))];
  },
  hints: ({ term, n: N }) => {
    const f = TERMS[term]!.f, s = sum(range(1, N).map(f));
    return [
      [ring([f(1) / 2, 0.8], Math.max(0.6, f(1) / 2))],
      [note([20, 4.4], 'add every bar')],
      [offBrk(0, 30, s, 3, s + N)],
      [...hop(0, f(1), 'hint'), ...hop(f(1), f(1) + f(2), 'hint'), note([f(1) + f(2), -1.6], `${f(1)} + ${f(2)} + …`)],
    ];
  },
  misconceptions: [
    { test: (p, { term, n: N }) => p === TERMS[term]!.f(N), hint: () => [note([25, 3.2], 'all bars, not last')] },
    { test: (p, { term, n: N }) => p === sum(range(2, N).map(TERMS[term]!.f)), hint: () => [note([25, 3.2], 'start at i = 1')] },
  ],
});

type SumKind = 'right' | 'shift' | 'term' | 'short';
const sumPick = defineProbe<{ term: number; s: number; e: number; order: SumKind[] }, number>({
  id: 'algebra.sum-notation/pick-bars', concept: 'algebra.sum-notation', pattern: 'pick-picture', prompt: 'Which bars are its terms?', difficulty: 2,
  generate: (r) => {
    const term = r.int(0, 4), s = r.int(1, 2), e = s + r.int(2, 3);
    return { term, s, e, order: r.shuffle(['right', 'shift', 'term', 'short'] as SumKind[]) };
  },
  scene: ({ term, s, e }) => scene2([-5, -3.4, 5, 3.6],
    { k: 'text', at: [0, 1.0], text: `Σ (${TERMS[term]!.t})` },
    { k: 'text', at: [0, -0.4], text: `i = ${s} … ${e}` }),
  widget: ({ term, s, e, order }) => {
    const T = TERMS[term]!;
    const vals: Record<SumKind, number[]> = {
      right: range(s, e).map(T.f), shift: range(s + 1, e + 1).map(T.f), term: range(s, e).map(T.alt), short: range(s, e - 1).map(T.f),
    };
    return {
      k: 'choice', options: order.map((kind) => {
        const v = vals[kind], hi = Math.max(4, ...v), lo = Math.min(0, ...v);
        return scene2([-0.3, lo - (hi - lo) * 0.2 - 0.4, 6, hi + (hi - lo) * 0.25 + 0.4], seg([-0.2, 0], [5.6, 0], 'fixed', false, 1.5),
          ...v.map((h, k): El2 => ({ k: 'bar', x: k * 1.3 + 0.7, h, w: 0.8, role: 'given', label: n(h) })));
      }),
    };
  },
  truth: ({ order }) => order.indexOf('right'),
  reveal: ({ term, s, e }) => [truthText([0, -1.8], range(s, e).map(TERMS[term]!.f).join(' + '))],
  hints: ({ term, s, e }) => {
    const T = TERMS[term]!;
    return [
      [tbox([-5, -3.4, 5, 3.6], [0, -0.4], `i = ${s} … ${e}`, true)],
      [note([0, -1.6], `first i = ${s}`)],
      [note([0, 2.1], `${e - s + 1} terms`)],
      [note([0, -2.6], `i = ${s}: ${T.f(s)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 'shift', hint: ({ s }) => [note([0, 3.0], `start at i = ${s}`)] },
    { test: (p, { order }) => order[p] === 'short', hint: ({ s, e }) => [note([0, 3.0], `${s} to ${e}: count`)] },
    { test: (p, { order }) => order[p] === 'term', hint: ({ term }) => [note([0, 3.0], `put i into ${TERMS[term]!.t}`)] },
  ],
});

// ═════════════ algebra.sets ═════════════
type Reg = 'A' | 'B' | 'AB' | 'O';
const VA: V2 = [-0.85, 0.85], VB: V2 = [0.85, -0.85], VR = 1.7, UB = 3.6;
const SLOTS: Record<Reg, V2[]> = {
  A: [[-1.6, 1.6], [-2.2, 0.9], [-0.9, 2.2], [-0.4, 1.75]],
  B: [[1.6, -1.6], [2.2, -0.9], [0.9, -2.2], [0.4, -1.75]],
  AB: [[0, 0], [0.45, 0.45], [-0.45, -0.45]],
  O: [[2.6, 2.6], [-2.8, -2.8], [2.9, 0.9], [-2.9, -0.9]],
};
const regionOf = (p: V2): Reg | null => {
  if (Math.abs(p[0]) > UB || Math.abs(p[1]) > UB) return null;
  const a = dist(p, VA) < VR, b = dist(p, VB) < VR;
  return a && b ? 'AB' : a ? 'A' : b ? 'B' : 'O';
};
const venn = (): El2[] => [
  box(-UB, -UB, UB, UB, 'fixed'),
  { k: 'circle', c: VA, r: VR, role: 'given', fill: true }, { k: 'circle', c: VB, r: VR, role: 'accent', fill: true },
  { k: 'text', at: [-2.55, 2.75], text: 'A' }, { k: 'text', at: [2.55, -2.75], text: 'B', role: 'accent' },
];
const regionCentre: Record<Reg, V2> = { A: [-1.5, 1.5], B: [1.5, -1.5], AB: [0, 0], O: [2.7, 2.7] };

const setsDrop = defineProbe<{ A: number[]; B: number[]; e: number; target: Reg; others: Record<Reg, number[]> }, V2>({
  id: 'algebra.sets/venn-drop', concept: 'algebra.sets', pattern: 'place-point', prompt: 'Drop the number into its region.', difficulty: 1,
  generate: (r) => {
    const nums = distinct(r, 9, 1, 15), target = r.pick(['A', 'B', 'AB', 'O'] as const);
    const e = nums[0]!, counts: Record<Reg, number> = { A: r.int(1, 2), B: r.int(1, 2), AB: r.int(1, 2), O: r.int(1, 2) };
    let k = 1; const others = {} as Record<Reg, number[]>;
    for (const g of ['A', 'B', 'AB', 'O'] as Reg[]) { others[g] = nums.slice(k, k + counts[g]); k += counts[g]; }
    const inA = [...others.A, ...others.AB, ...(target === 'A' || target === 'AB' ? [e] : [])].sort((x, y) => x - y);
    const inB = [...others.B, ...others.AB, ...(target === 'B' || target === 'AB' ? [e] : [])].sort((x, y) => x - y);
    return { A: inA, B: inB, e, target, others };
  },
  scene: ({ A, B, e, target, others }) => scene2([-8, -4.4, 8, 4.4], ...venn(),
    ...(['A', 'B', 'AB', 'O'] as Reg[]).flatMap((g) => others[g]!.map((v, j): El2 => ({ k: 'point', at: SLOTS[g]![(g === target ? 1 : 0) + j]!, role: 'given', size: 5, label: String(v) }))),
    { k: 'text', at: [-5.9, 1.4], text: `A = {${A.join(', ')}}` },
    { k: 'text', at: [-5.9, -1.4], text: `B = {${B.join(', ')}}`, role: 'accent' },
    { k: 'text', at: [5.8, -2.2], text: `drop ${e}` }),
  widget: () => ({ k: 'point', start: [5.8, -3.2], snap: 0.1 }),
  truth: ({ target }) => SLOTS[target][0]!,
  judge: (p, { target }) => { const ok = regionOf(p) === target; return { ok, err: ok ? 0 : 1 }; },
  reveal: ({ e, target }) => [truthPoint(SLOTS[target][0]!, String(e)), { k: 'circle', c: regionCentre[target], r: 0.55, role: 'truth' }],
  hints: ({ e, A, B }) => [
    [box(-7.5, 0.95, -4.3, 1.85, 'hint'), box(-7.5, -1.85, -4.3, -0.95, 'hint')],
    [note([-5.9, 2.5], A.includes(e) ? `${e} ∈ A` : `${e} ∉ A`)],
    [note([-5.9, -2.5], B.includes(e) ? `${e} ∈ B` : `${e} ∉ B`)],
    [A.includes(e) ? { k: 'circle', c: VA, r: VR + 0.08, role: 'hint' } : note([-2.6, 3.2], 'outside A'),
      B.includes(e) ? { k: 'circle', c: VB, r: VR + 0.08, role: 'hint' } : note([2.6, -3.2], 'outside B')],
  ],
  misconceptions: [
    { test: (p, { target }) => target === 'AB' && (regionOf(p) === 'A' || regionOf(p) === 'B'), hint: () => [ring([0, 0], 0.6), note([0, 3.95], 'in both: middle')] },
    { test: (p, { target }) => target === 'O' && regionOf(p) !== 'O', hint: () => [note([2.7, 3.2], 'in neither')] },
  ],
});

const setsCount = defineProbe<{ c: Record<Reg, number> }, number>({
  id: 'algebra.sets/count-in-a', concept: 'algebra.sets', pattern: 'count', prompt: 'How many dots are in A?', difficulty: 1,
  generate: (r) => ({ c: { A: r.int(1, 4), AB: r.int(1, 3), B: r.int(1, 4), O: r.int(0, 3) } }),
  scene: ({ c }) => scene2([-5, -5, 5, 5], ...venn(),
    ...(['A', 'B', 'AB', 'O'] as Reg[]).map((g): El2 => ({ k: 'dots', pts: SLOTS[g].slice(0, c[g]), role: 'given', size: 6 }))),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ c }) => c.A + c.AB,
  reveal: ({ c }) => [{ k: 'dots', pts: [...SLOTS.A.slice(0, c.A), ...SLOTS.AB.slice(0, c.AB)], role: 'truth', size: 8 }, truthText([0, 3.95], `${c.A} + ${c.AB} = ${c.A + c.AB}`)],
  hints: ({ c }) => [
    [{ k: 'circle', c: VA, r: VR + 0.08, role: 'hint' }],
    [ring([0, 0], 0.75), note([0, 3.95], 'middle is in A')],
    [note([0, -3.95], `at least ${c.A}`)],
    [{ k: 'dots', pts: SLOTS.A.slice(0, c.A), role: 'hint', size: 8 }],
  ],
  misconceptions: [
    { test: (p, { c }) => p === c.A, hint: () => [ring([0, 0], 0.75), note([0, 4.6], 'middle counts too')] },
    { test: (p, { c }) => p === c.A + c.AB + c.B, hint: () => [ring(VB, 1.8), note([0, 4.6], 'only inside A')] },
  ],
});

// ⊂ "is a subset of": every member of the left set is also in the right set (its circle sits inside).
type SubKind = 'AinB' | 'BinA' | 'overlap' | 'apart';
function subCard(kind: SubKind, j: number): Scene2 {
  const V: View = [-3, -2.2, 3, 2.2], dx = [0.1, 0.35, -0.1, 0.25][j % 4]!, dy = [-0.3, -0.1, -0.35, 0.05][j % 4]!;
  const circ = (c: V2, r: number, set: 'A' | 'B'): El2 => ({ k: 'circle', c, r, role: set === 'A' ? 'given' : 'accent', fill: true });
  const letter = (at: V2, set: 'A' | 'B'): El2 => ({ k: 'text', at, text: set, role: set === 'A' ? 'given' : 'accent', size: 20 });
  if (kind === 'AinB' || kind === 'BinA') {
    const [outer, inner] = kind === 'AinB' ? ['B', 'A'] as const : ['A', 'B'] as const, ci: V2 = [0.3 + dx, dy];
    return scene2(V, circ([0, 0], 1.9, outer), circ(ci, 0.75, inner), letter([-1.05, 1.05], outer), letter(ci, inner));
  }
  if (kind === 'overlap') return scene2(V, circ([-0.8 - dx * 0.3, dy * 0.5], 1.25, 'A'), circ([0.8, -dy * 0.5], 1.25, 'B'), letter([-1.5, 0.95], 'A'), letter([1.5, 0.95], 'B'));
  return scene2(V, circ([-1.55, dy * 0.5], 1.1, 'A'), circ([1.55, -dy * 0.5], 1.1, 'B'), letter([-1.55, dy * 0.5], 'A'), letter([1.55, -dy * 0.5], 'B'));
}
const setsSubset = defineProbe<{ inner: 'A' | 'B'; order: SubKind[]; j: number }, number>({
  id: 'algebra.sets/subset-pick', concept: 'algebra.sets', pattern: 'pick-picture', prompt: 'Which picture fits the statement?', difficulty: 1,
  generate: (r) => ({ inner: r.pick(['A', 'B'] as const), order: r.shuffle(['AinB', 'BinA', 'overlap', 'apart'] as SubKind[]), j: r.int(0, 3) }),
  scene: ({ inner }) => scene2([-6, -3, 6, 3], { k: 'text', at: [0, 1.6], text: `${inner} ⊂ ${inner === 'A' ? 'B' : 'A'}`, size: 34 }),
  widget: ({ order, j }) => ({ k: 'choice', options: order.map((k, i) => subCard(k, j + i)) }),
  truth: ({ inner, order }) => order.indexOf(inner === 'A' ? 'AinB' : 'BinA'),
  reveal: ({ inner }) => [truthText([0, -1.9], `all of ${inner} inside ${inner === 'A' ? 'B' : 'A'}`)],
  hints: ({ inner }) => {
    const outer = inner === 'A' ? 'B' : 'A';
    return [
      [box(-1.6, 1.0, 1.6, 2.2, 'hint')],
      [note([0, 0.3], `x ∈ ${inner} ⇒ x ∈ ${outer}`)],
      [note([0, -0.7], `no ${inner} outside ${outer}`)],
      [note([0, -1.7], `${inner} sits inside`)],
    ];
  },
  misconceptions: [
    { test: (p, { inner, order }) => order[p] === (inner === 'A' ? 'BinA' : 'AinB'), hint: ({ inner }) => [note([0, -2.6], `all of ${inner} in ${inner === 'A' ? 'B' : 'A'}`)] },
    { test: (p, { order }) => order[p] === 'overlap', hint: ({ inner }) => [note([0, -2.6], `part of ${inner} sticks out`)] },
    { test: (p, { order }) => order[p] === 'apart', hint: ({ inner }) => [note([0, -2.6], `${inner} must be in ${inner === 'A' ? 'B' : 'A'}`)] },
  ],
});

// Set-builder notation {x : condition} and ∩ ("in both") on a number line.
type MeetKind = 'between' | 'right' | 'left';
interface Ray { dir: 1 | -1; at: number; strict: boolean }
const rayText = (name: string, k: Ray) => `${name} = {x : x ${k.dir > 0 ? (k.strict ? '>' : '≥') : k.strict ? '<' : '≤'} ${n(k.at)}}`;
const rayEnds = (k: Ray): [number, number] => (k.dir > 0 ? [k.at, 10] : [-10, k.at]);
const meetOf = (A: Ray, B: Ray): [number, number] => { const [a0, a1] = rayEnds(A), [b0, b1] = rayEnds(B); return [Math.max(a0, b0), Math.min(a1, b1)]; };
const setsMeet = defineProbe<{ A: Ray; B: Ray }, [number, number]>({
  id: 'algebra.sets/shade-meet', concept: 'algebra.sets', pattern: 'mark-interval', prompt: 'Paint the asked set on the line.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const kind = r.pick(['between', 'between', 'right', 'left'] as MeetKind[]), [p, q] = distinct(r, 2, -7, 7);
      if (Math.abs(p! - q!) < 3) continue;
      const lo = Math.min(p!, q!), hi = Math.max(p!, q!), s1 = r() < 0.7, s2 = r() < 0.7;
      const rays: [Ray, Ray] = kind === 'between' ? [{ dir: 1, at: lo, strict: s1 }, { dir: -1, at: hi, strict: s2 }]
        : kind === 'right' ? [{ dir: 1, at: p!, strict: s1 }, { dir: 1, at: q!, strict: s2 }] : [{ dir: -1, at: p!, strict: s1 }, { dir: -1, at: q!, strict: s2 }];
      const [A, B] = r() < 0.5 ? rays : [rays[1], rays[0]], [ta, tb] = meetOf(A, B);
      if (ta === -4 && tb === 2) continue;           // the untouched interval widget starts at [−4, 2]
      return { A, B };
    }
  },
  scene: ({ A, B }) => scene2([-10.8, -3.3, 10.8, 2.8], { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' },
    { k: 'text', at: [-6.2, 2.0], text: rayText('A', A) }, { k: 'text', at: [6.2, 2.0], text: rayText('B', B), role: 'accent' },
    { k: 'text', at: [0, 2.0], text: 'A ∩ B', size: 24 }),
  widget: () => ({ k: 'interval', min: -10, max: 10, step: 1 }),
  truth: ({ A, B }) => meetOf(A, B),
  reveal: ({ A, B }) => {
    const [a, b] = meetOf(A, B), k = (x: number) => (x === A.at ? A : B);
    return [{ k: 'interval', a, b, y: 0.7, role: 'truth', openA: a > -10 && k(a).strict, openB: b < 10 && k(b).strict },
      truthText([(a + b) / 2, 1.3], 'in A and B', 18)];
  },
  hints: ({ A, B }) => {
    const ray = (k: Ray, name: 'A' | 'B', y: number): El2[] => [
      { k: 'interval', a: rayEnds(k)[0], b: rayEnds(k)[1], y, role: name === 'A' ? 'given' : 'accent', openA: k.dir > 0 && k.strict, openB: k.dir < 0 && k.strict },
      note([k.dir > 0 ? k.at - 0.8 : k.at + 0.8, y], name, 18)];
    return [
      [box(-1.3, 1.55, 1.3, 2.45, 'hint')],
      [note([0, 1.1], '∩: in both')],
      ray(A, 'A', -1.3),
      ray(B, 'B', -2.1),
    ];
  },
  misconceptions: [
    { test: (p, { A }) => p[0] === rayEnds(A)[0] && p[1] === rayEnds(A)[1], hint: () => [note([0, -2.9], 'B must hold too')] },
    { test: (p, { B }) => p[0] === rayEnds(B)[0] && p[1] === rayEnds(B)[1], hint: () => [note([0, -2.9], 'A must hold too')] },
    { test: (p, { A, B }) => { const [a0, a1] = rayEnds(A), [b0, b1] = rayEnds(B); return p[0] === Math.min(a0, b0) && p[1] === Math.max(a1, b1); }, hint: () => [note([0, -2.9], '∩: in both, not either')] },
  ],
});

// ═════════════ algebra.coordinates ═════════════
const PV: View = [-6.5, -6.5, 6.5, 6.5];
const coordPlace = defineProbe<{ x: number; y: number }, V2>({
  id: 'algebra.coordinates/place', concept: 'algebra.coordinates', pattern: 'place-point', prompt: 'Place the point on the grid.', difficulty: 1,
  generate: (r) => ({ x: r.sign() * r.int(1, 5), y: r.sign() * r.int(1, 5) }),
  scene: ({ x, y }) => plot(PV, { k: 'text', at: [-4.3, 5.6], text: `(${n(x)}, ${n(y)})` }, lbl([6.0, 0.15], 'x', 'fixed'), lbl([0.45, 6.15], 'y', 'fixed')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 1 }),
  truth: ({ x, y }) => [x, y],
  reveal: ({ x, y }) => [truthArrow([0, 0], [x, 0]), truthArrow([x, 0], [x, y]), truthPoint([x, y], `(${n(x)}, ${n(y)})`)],
  hints: ({ x, y }) => [
    [ring([0, 0])],
    [nudge([0, -1.5], [Math.sign(x) * 2, -1.5]), note([-Math.sign(x) * 1.3, -1.5], x > 0 ? 'right first' : 'left first')],
    [seg([x, -6.5], [x, 6.5], 'hint', true)],
    [nudge([0, 0], [x, 0], n(x)), nudge([x, 0], [x, Math.sign(y) * 1.2], y > 0 ? 'then up' : 'then down')],
  ],
  misconceptions: [
    { test: (p, { x, y }) => x !== y && p[0] === y && p[1] === x, hint: () => [note([-4.3, 4.6], 'x first, across')] },
    { test: (p, { x, y }) => (p[0] === -x && p[1] === y) || (p[0] === x && p[1] === -y), hint: () => [note([-4.3, 4.6], 'check the signs')] },
  ],
});

const coordRead = defineProbe<{ x: number; y: number }, number>({
  id: 'algebra.coordinates/read-x', concept: 'algebra.coordinates', pattern: 'place-point', prompt: 'Slide to the x of P.', difficulty: 1,
  generate: (r) => { const x = r.sign() * r.int(1, 5); let y = 0; do y = r.sign() * r.int(1, 5); while (y === x); return { x, y }; },
  scene: ({ x, y }) => plot(PV, { k: 'point', at: [x, y], role: 'accent', size: 8, label: 'P' }),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, start: 0, display: 'numberline' }),
  truth: ({ x }) => x,
  reveal: ({ x, y }) => [seg([x, y], [x, 0], 'truth', true, 2.5), truthPoint([x, 0], `x = ${n(x)}`)],
  hints: ({ x, y }) => [
    [ring([x, y])],
    [nudge([x, y], [x, y - Math.sign(y) * 1.5], y > 0 ? 'straight down' : 'straight up')],
    [offBrk(-6, 6, x, 2, x + y)],
    [seg([x, y], [x, 0], 'hint', true)],
  ],
  misconceptions: [{ test: (p, { y }) => p === y, hint: ({ x, y }) => [note([x, y + Math.sign(y) * 0.9], 'that is y'), nudge([x, y], [x, y - Math.sign(y) * 1.5])] }],
});

// ═════════════ algebra.functions ═════════════
const fnMachine = defineProbe<{ a: number; b: number; x: number }, number>({
  id: 'algebra.functions/machine', concept: 'algebra.functions', pattern: 'place-point', prompt: 'What comes out of the machine?', difficulty: 1,
  generate: (r) => { for (;;) { const a = r.pick([2, 3, -2]), b = r.sign() * r.int(1, 5), x = r.int(-4, 4); const v = a * x + b; if (x !== 0 && v !== 0 && Math.abs(v) <= 12 && v !== x) return { a, b, x }; } },
  scene: ({ a, b, x }) => scene2([-13, -2.2, 13, 6.4], { k: 'numberline', from: -12, to: 12, step: 1, role: 'fixed' },
    box(-3, 2.6, 3, 5, 'given', true), { k: 'text', at: [0, 4.2], text: `× ${n(a)}` }, { k: 'text', at: [0, 3.3], text: `then ${b > 0 ? '+' : '−'} ${Math.abs(b)}` },
    { k: 'arrow', from: [-7.5, 3.8], to: [-3.1, 3.8], role: 'given' }, { k: 'text', at: [-8.6, 3.8], text: n(x), role: 'accent' },
    { k: 'arrow', from: [3.1, 3.8], to: [7.5, 3.8], role: 'given' }, { k: 'text', at: [8.6, 3.8], text: '?' }),
  widget: () => ({ k: 'value', min: -12, max: 12, step: 1, start: 0, display: 'numberline' }),
  truth: ({ a, b, x }) => a * x + b,
  reveal: ({ a, b, x }) => [truthPoint([a * x + b, 0], n(a * x + b)), truthText([8.6, 2.6], n(a * x + b))],
  hints: ({ a, b, x }) => [
    [ring([-8.6, 3.8], 0.8)],
    [note([0, 5.7], `first × ${n(a)}`)],
    [offBrk(-12, 12, a * x + b, 3, a + b - x)],
    [mark([a * x, 0], `${n(a)} × ${n(x)}`), ...hop(a * x, a * x + b, 'hint')],
  ],
  misconceptions: [
    { test: (p, { a, b, x }) => p === a * (x + b), hint: () => [note([0, 1.8], '× happens first')] },
    { test: (p, { a, x }) => p === a * x, hint: ({ b }) => [note([0, 1.8], `then ${b > 0 ? '+' : '−'} ${Math.abs(b)}`)] },
  ],
});

const RULES: { t: string; f: (x: number) => number }[] = [
  { t: 'f(x) = x + 2', f: (x) => x + 2 }, { t: 'f(x) = 2x − 1', f: (x) => 2 * x - 1 }, { t: 'f(x) = 3 − x', f: (x) => 3 - x },
  { t: 'f(x) = −2x + 1', f: (x) => -2 * x + 1 }, { t: 'f(x) = |x| − 2', f: (x) => Math.abs(x) - 2 },
];
const fnPlot = defineProbe<{ rule: number; x: number }, V2>({
  id: 'algebra.functions/plot-point', concept: 'algebra.functions', pattern: 'place-point', prompt: 'Place the point (x, f(x)).', difficulty: 2,
  generate: (r) => { for (;;) { const rule = r.int(0, RULES.length - 1), x = r.sign() * r.int(1, 3), y = RULES[rule]!.f(x); if (Math.abs(y) <= 5 && y !== x && y !== 0) return { rule, x }; } },
  scene: ({ rule, x }) => plot(PV, { k: 'text', at: [-3.4, 5.6], text: RULES[rule]!.t }, { k: 'text', at: [3.6, 5.6], text: `x = ${n(x)}` }),
  widget: () => ({ k: 'point', start: [0, 0], snap: 1 }),
  truth: ({ rule, x }) => [x, RULES[rule]!.f(x)],
  reveal: ({ rule, x }) => { const y = RULES[rule]!.f(x); return [truthArrow([x, 0], [x, y]), truthPoint([x, y], `(${n(x)}, ${n(y)})`)]; },
  hints: ({ rule, x }) => { const y = RULES[rule]!.f(x); return [
    [ring([x, 0])],
    [nudge([x, 0], [x, Math.sign(y) * 1.5], y > 0 ? 'up' : 'down')],
    [seg([x, -6.5], [x, 6.5], 'hint', true)],
    [note([3.6, 4.6], `f(${n(x)}) = ?`), seg([x, y - 1.5], [x, y + 1.5], 'hint', false, 6)],
  ]; },
  misconceptions: [{ test: (p, { rule, x }) => p[0] === RULES[rule]!.f(x) && p[1] === x, hint: () => [note([3.6, 3.6], 'input goes across')] }],
});

// One output per input: a curve is the graph of a function of x when no upright line meets it twice.
interface Shape1 { name: string; fn: boolean; el: (role: El2['role']) => El2 }
const SV: View = [-3, -3, 3, 3];
const SHAPES1: Shape1[] = [
  { name: 'line', fn: true, el: (role) => clipCurve((x) => 0.6 * x + 0.5, -3, 3, -3, 3, role) },
  { name: 'para', fn: true, el: (role) => clipCurve((x) => x * x - 2, -3, 3, -3, 3, role) },
  { name: 'flat', fn: true, el: (role) => clipCurve(() => 1.2, -3, 3, -3, 3, role) },
  { name: 'vee', fn: true, el: (role) => clipCurve((x) => Math.abs(x) - 1.5, -3, 3, -3, 3, role) },
  { name: 'cubic', fn: true, el: (role) => clipCurve((x) => 0.4 * x ** 3 - 1.2 * x, -3, 3, -3, 3, role) },
  { name: 'wave', fn: true, el: (role) => clipCurve((x) => 1.5 * Math.sin(1.6 * x), -3, 3, -3, 3, role) },
  { name: 'side', fn: false, el: (role) => ({ k: 'param', f: (s) => [s * s - 2, s], from: -2.2, to: 2.2, role, width: 2.5 }) },
  { name: 'circle', fn: false, el: (role) => ({ k: 'circle', c: [0, 0], r: 2, role, width: 2.5 }) },
  { name: 'upright', fn: false, el: (role) => ({ k: 'segment', a: [1, -3], b: [1, 3], role, width: 2.5 }) },
  { name: 'sideV', fn: false, el: (role) => ({ k: 'param', f: (s) => [Math.abs(s) - 1.5, s], from: -3, to: 3, role, width: 2.5 }) },
  { name: 'sideS', fn: false, el: (role) => ({ k: 'param', f: (s) => [0.4 * s ** 3 - 1.2 * s, s], from: -2.6, to: 2.6, role, width: 2.5 }) },
];
const fnOneOut = defineProbe<{ ids: number[] }, number[]>({
  id: 'algebra.functions/one-output', concept: 'algebra.functions', pattern: 'pick-picture', prompt: 'Pick every curve that is a function.', difficulty: 2,
  generate: (r) => {
    const fns = SHAPES1.map((s, k) => (s.fn ? k : -1)).filter((k) => k >= 0), non = SHAPES1.map((s, k) => (s.fn ? -1 : k)).filter((k) => k >= 0);
    const nf = r.int(1, 3);
    return { ids: r.shuffle([...r.shuffle(fns).slice(0, nf), ...r.shuffle(non).slice(0, 4 - nf)]) };
  },
  scene: () => scene2([-6, -3.2, 6, 3.2], { k: 'grid', step: 1, role: 'fixed' }, { k: 'text', at: [-3.6, 2.6], text: 'function of x?' }),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => scene2(SV, ...thumb(SV), SHAPES1[k]!.el('given'))) }),
  truth: ({ ids }) => ids.map((k, i) => (SHAPES1[k]!.fn ? i : -1)).filter((i) => i >= 0),
  reveal: () => [truthText([3, 2.6], 'one y for each x')],
  hints: ({ ids }) => [
    [seg([1, -3.2], [1, 3.2], 'hint', true), note([1.8, -2.7], 'one x')],
    [note([3.4, 2.6], 'one x → one y')],
    [{ k: 'param', f: (t) => [1.9 * Math.cos(t) - 1.5, 1.3 * Math.sin(t)], from: 0, to: 2 * PI, role: 'hint', width: 2 },
      seg([-0.5, -3.2], [-0.5, 3.2], 'hint', true), mark([-0.5, 1.3 * Math.sin(Math.acos(1 / 1.9))]), mark([-0.5, -1.3 * Math.sin(Math.acos(1 / 1.9))]), note([-4.4, -2.6], 'two y: no')],
    [note([3.4, -2.6], `${ids.filter((k) => SHAPES1[k]!.fn).length} of 4 pass`)],
  ],
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => SHAPES1[ids[i]!]!.name === 'upright'), hint: () => [note([3.4, 1.6], 'x = 1: many y')] },
    { test: (p, { ids }) => p.some((i) => !SHAPES1[ids[i]!]!.fn), hint: () => [note([3.4, 1.6], 'an upright line hits twice')] },
    { test: (p, { ids }) => ids.some((k, i) => SHAPES1[k]!.name === 'flat' && !p.includes(i)), hint: () => [note([3.4, 1.6], 'flat: one y each')] },
    { test: (p, { ids }) => ids.some((k, i) => SHAPES1[k]!.fn && !p.includes(i)), hint: () => [note([3.4, 1.6], 'bends are fine')] },
  ],
});

// ═════════════ algebra.graphs ═════════════
const GV: View = [-4.5, -6.5, 4.5, 6.5];
/** Sketch range: steep lines get a narrower x-range so they stay inside the view. */
const lineL = (m: number) => (Math.abs(m) >= 2 ? 2.5 : 4);
const lineXs = (m: number) => xsOf(-lineL(m), lineL(m), 33);
/** The f(0) label sits left of the upright axis (clear of its tick labels and of the step arrow), off the line and the hint marks. */
const f0At = (m: number, b: number): V2 => [-2.4, m > 0 ? b : m < 0 ? b - 0.55 : b + 0.3];
const graphLine = defineProbe<{ m: number; b: number }, number[]>({
  id: 'algebra.graphs/sketch-line', concept: 'algebra.graphs', pattern: 'sketch-curve', prompt: 'Sketch the graph of f.', difficulty: 2,
  generate: (r) => { for (;;) { const m = r.pick([2, -2, 1, -1, 0.5, -0.5, 0]), b = r.int(-3, 3); if (Math.abs(m) * lineL(m) + Math.abs(b) <= 6 && (m !== 0 || b !== 0)) return { m, b }; } },
  scene: ({ m, b }) => plot(GV, { k: 'text', at: [-2.2, 5.7], text: `f(x) = ${lin(m, b)}` }),
  widget: ({ m }) => ({ k: 'sketch', from: -lineL(m), to: lineL(m), samples: 33, yMin: -6.5, yMax: 6.5 }),
  // RMS 0.45: a careful line through the points passes; a slope off by ¼ or a flat line does not.
  tolerance: 0.45,
  truth: ({ m, b }) => lineXs(m).map((x) => m * x + b),
  reveal: ({ m, b }) => [curve((x) => m * x + b, -lineL(m), lineL(m), 'truth')],
  hints: ({ m, b }) => [
    [ring([0, b]), lbl(f0At(m, b), `f(0) = ${n(b)}`, 'hint')],
    [mark([1, m + b], `f(1) = ${n(m + b)}`), nudge([0, b], [1, m + b])],
    [mark([-Math.min(2, lineL(m)), -Math.min(2, lineL(m)) * m + b]), mark([Math.min(2, lineL(m)), Math.min(2, lineL(m)) * m + b])],
    range(-Math.floor(lineL(m)), Math.floor(lineL(m))).map((x) => mark([x, m * x + b])),
  ],
  misconceptions: [
    { test: (p, { m, b }) => m !== 0 && rms(p, lineXs(m).map((x) => -m * x + b)) < 1, hint: ({ m, b }) => [mark([1, m + b], `f(1) = ${n(m + b)}`)] },
    { test: (p, { m, b }) => b !== 0 && rms(p, lineXs(m).map((x) => m * x - b)) < 1, hint: ({ m, b }) => [ring([0, b]), lbl(f0At(m, b), `f(0) = ${n(b)}`, 'hint')] },
    { test: (p, { m, b }) => m !== 0 && rms(p, lineXs(m).map(() => b)) < 0.6, hint: ({ m, b }) => [mark([2, 2 * m + b], `f(2) = ${n(2 * m + b)}`), note([2.2, -5.6], 'f changes with x')] },
    { test: (p, { m }) => m === 0 && Math.max(...p) - Math.min(...p) > 1.5, hint: ({ b }) => [note([2.2, -5.6], `f is ${n(b)} everywhere`)] },
  ],
});

type AbsKind = 'right' | 'hflip' | 'upside' | 'vflip';
const absF = (kind: AbsKind, h: number, k: number) => (x: number) =>
  kind === 'right' ? Math.abs(x - h) + k : kind === 'hflip' ? Math.abs(x + h) + k : kind === 'upside' ? -Math.abs(x - h) + k : Math.abs(x - h) - k;
const AV: View = [-5, -4, 5, 4];
const graphAbs = defineProbe<{ h: number; k: number; order: AbsKind[] }, number>({
  id: 'algebra.graphs/pick-abs', concept: 'algebra.graphs', pattern: 'pick-picture', prompt: 'Which picture is the graph of f?', difficulty: 2,
  generate: (r) => { const h = r.sign() * r.int(1, 3); let k = 0; do k = r.int(-2, 2); while (k === 0); return { h, k, order: r.shuffle(['right', 'hflip', 'upside', 'vflip'] as AbsKind[]) }; },
  scene: ({ h, k }) => plot(AV, curve((x) => Math.abs(x), -4, 4, 'fixed', '|x|'),
    { k: 'text', at: [-2.0, 3.5], text: `f(x) = |x ${h > 0 ? '−' : '+'} ${Math.abs(h)}|${sgn(k)}` }),
  widget: ({ h, k, order }) => ({ k: 'choice', options: order.map((kind) => scene2(AV, ...thumb(AV), clipCurve(absF(kind, h, k), -5, 5, -4, 4, 'given'))) }),
  truth: ({ order }) => order.indexOf('right'),
  reveal: ({ h, k }) => [curve(absF('right', h, k), -5, 5, 'truth'), truthPoint([h, k], `(${n(h)}, ${n(k)})`)],
  // The graph is the points (x, f(x)): plot a few of them, starting where the inside of |…| is 0.
  // Notes sit on the side away from h, where no hint marks land.
  hints: ({ h, k }) => [
    [seg([h, -4], [h, 4], 'hint', true), note([h - Math.sign(h) * 1.6, -3.5], `x = ${n(h)}: |0|`)],
    [mark([h, k], `f(${n(h)}) = ${n(k)}`), note([-Math.sign(h) * 3.3, -1.6], '|0| is smallest')],
    [mark([h - 1, k + 1]), mark([h + 1, k + 1], `f(${n(h + 1)}) = ${n(k + 1)}`)],
    [...(k + 2 <= 3.8 ? [mark([h - 2, k + 2]), mark([h + 2, k + 2])] : []), nudge([0, 0], [h, k]), note([-Math.sign(h) * 3.3, -2.4], 'tip moved')],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'hflip', hint: ({ h }) => [note([0, 2.4], `zero at x = ${n(h)}`)] },
    { test: (p, { order }) => order[p] === 'upside', hint: () => [note([0, 2.4], '|…| opens up')] },
    { test: (p, { order }) => order[p] === 'vflip', hint: ({ k }) => [note([0, 2.4], k > 0 ? '+ lifts it' : '− drops it')] },
  ],
});

// ═════════════ algebra.slope ═════════════
const slopeRise = defineProbe<{ P: V2; run: number; rise: number }, number>({
  id: 'algebra.slope/rise-per-run', concept: 'algebra.slope', pattern: 'set-value', prompt: 'How much does it rise per 1 across?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const run = r.pick([1, 2, 4]), m = (r.sign() * r.int(1, 3 * run)) / run, rise = m * run;
      const P: V2 = [r.int(-5, 5 - run), r.int(-5, 5)];
      if (Math.abs(P[1] + rise) <= 5 && Math.abs(m) <= 3 && Number.isInteger(rise)) return { P, run, rise };
    }
  },
  scene: ({ P, run, rise }) => {
    const m = rise / run, f = (x: number) => P[1] + m * (x - P[0]);
    return plot(PV, clipCurve(f, -6.5, 6.5, -6.5, 6.5, 'given'),
      { k: 'point', at: P, role: 'accent', size: 7, label: 'P' }, { k: 'point', at: [P[0] + run, P[1] + rise], role: 'accent', size: 7, label: 'Q' });
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.25, display: 'slider', start: 0 }),
  truth: ({ run, rise }) => rise / run,
  reveal: ({ P, run, rise }) => [seg(P, [P[0] + 1, P[1]], 'truth', false, 2.5), truthArrow([P[0] + 1, P[1]], [P[0] + 1, P[1] + rise / run], n(rise / run))],
  hints: ({ P, run, rise }) => [
    [ring(P), ring([P[0] + run, P[1] + rise])],
    [nudge([P[0] - 0.8, P[1]], [P[0] - 0.8, P[1] + Math.sign(rise) * 1.3], rise > 0 ? 'rises' : 'falls')],
    [seg(P, [P[0] + run, P[1]], 'hint', true), seg([P[0] + run, P[1]], [P[0] + run, P[1] + rise], 'hint', true)],
    [lbl([P[0] + run / 2, P[1] - 0.5], `run ${run}`, 'hint'), lbl([P[0] + run + 0.2, P[1] + rise / 2], `rise ${n(rise)}`, 'hint')],
  ],
  misconceptions: [
    { test: (p, { run, rise }) => run !== Math.abs(rise) && Math.abs(p - run / rise) < 0.13, hint: () => [note([-3.5, 5.6], 'rise over run')] },
    { test: (p, { run, rise }) => Math.abs(p + rise / run) < 0.13, hint: ({ rise }) => [note([-3.5, 5.6], rise > 0 ? 'it goes up' : 'it goes down')] },
    { test: (p, { run, rise }) => run > 1 && Math.abs(p - rise) < 0.13, hint: ({ run }) => [note([-3.5, 5.6], `÷ ${run} for 1 across`)] },
  ],
});

const slopeNext = defineProbe<{ P: V2; p: number; q: number; k: number }, V2>({
  id: 'algebra.slope/place-next', concept: 'algebra.slope', pattern: 'place-point', prompt: 'Place the line’s point on the dashes.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const q = r.pick([1, 2, 3]), p = r.sign() * r.int(1, 3), k = q === 1 ? r.int(2, 3) : 2;
      if (q > 1 && Math.abs(p) % q === 0) continue;
      const P: V2 = [r.int(-5, 5 - q * k), r.int(-4, 4)];
      if (Math.abs(P[1] + p * k) <= 5) return { P, p, q, k };
    }
  },
  scene: ({ P, p, q, k }) => plot(PV,
    { k: 'point', at: P, role: 'accent', size: 7, label: 'P' }, seg([P[0] + q * k, -6.5], [P[0] + q * k, 6.5], 'fixed', true, 2),
    { k: 'text', at: [-3.2, 5.6], text: `slope ${q === 1 ? n(p) : `${n(p)}/${q}`}` }),
  widget: ({ P }) => ({ k: 'point', start: P, snap: 1 }),
  truth: ({ P, p, q, k }) => [P[0] + q * k, P[1] + p * k],
  reveal: ({ P, p, q, k }) => [clipCurve((x) => P[1] + (p / q) * (x - P[0]), -6.5, 6.5, -6.5, 6.5, 'truth'), truthPoint([P[0] + q * k, P[1] + p * k])],
  hints: ({ P, p, q, k }) => [
    [ring(P)],
    [nudge(P, [P[0] + 1, P[1] + Math.sign(p) * 1.2], p > 0 ? 'up-hill' : 'down-hill')],
    [seg(P, [P[0] + q, P[1]], 'hint'), seg([P[0] + q, P[1]], [P[0] + q, P[1] + p], 'hint'), lbl([P[0] + q / 2, P[1] - 0.5], `${q} across`, 'hint')],
    [mark([P[0] + q, P[1] + p], 'one step'), note([-3.2, 4.6], `${k} steps of it`)],
  ],
  misconceptions: [
    { test: (pt, { P, p, q, k }) => pt[0] === P[0] + q * k && pt[1] === P[1] + p, hint: ({ q, k }) => [note([-3.2, 3.6], `${q * k} across: × ${k}`)] },
    { test: (pt, { P, p, q, k }) => pt[0] === P[0] + q * k && pt[1] === P[1] - p * k, hint: ({ p }) => [note([-3.2, 3.6], p > 0 ? 'positive: up' : 'negative: down')] },
  ],
});

// ═════════════ algebra.linear-functions ═════════════
/** Rows for the at-x hint texts: never on the x-axis tick labels (y ≈ −0.35), never on each other. */
const tickRowHit = (lo: number, hi: number) => hi > -0.6 && lo < -0.1;
const atLabelY = (b: number) => (tickRowHit(b + 0.45, b + 0.7) ? b - 0.65 : b + 0.3);
const atNoteY = (b: number) => {
  const L = atLabelY(b);
  return [b - 1.1, b + 1.1, b - 1.6].find((y) => !tickRowHit(y - 0.18, y + 0.18) && (y + 0.18 < L + 0.15 || y - 0.18 > L + 0.4))!;
};
const linAt = defineProbe<{ m: number; b: number; x0: number }, V2>({
  id: 'algebra.linear-functions/at-x', concept: 'algebra.linear-functions', pattern: 'place-point', prompt: 'Where does the line cross the dashes?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const m = r.pick([-2, -1, -0.5, 0.5, 1, 2]), b = r.int(-3, 3), x0 = r.sign() * r.int(1, 4), y = m * x0 + b;
      if (Math.abs(y) <= 5.5 && y !== 0 && Number.isInteger(y * 2) && b !== m) return { m, b, x0 };
    }
  },
  scene: ({ m, b, x0 }) => plot(PV, seg([x0, -6.5], [x0, 6.5], 'fixed', true), lbl([x0 + 0.1, -6.1], `x = ${n(x0)}`, 'given'),
    { k: 'text', at: [x0 < 0 ? 3.4 : -3.4, 5.6], text: `y = ${lin(m, b)}` }),
  widget: ({ x0 }) => ({ k: 'point', start: [x0, 0], snap: 0.5 }),
  truth: ({ m, b, x0 }) => [x0, m * x0 + b],
  reveal: ({ m, b, x0 }) => [clipCurve((x) => m * x + b, -6.5, 6.5, -6.5, 6.5, 'truth'), truthPoint([x0, m * x0 + b], `(${n(x0)}, ${n(m * x0 + b)})`)],
  hints: ({ m, b, x0 }) => [
    // The step arrow and staircase head toward x0; the labels sit on the other side of the y-axis, clear of the tick-label row.
    [ring([0, b]), lbl([x0 > 0 ? -2.0 : 0.35, atLabelY(b)], `b = ${n(b)}`, 'hint')],
    [nudge([0, b], [Math.sign(x0), b + Math.sign(x0) * m]),
      note([x0 > 0 ? -1.7 : 1.9, atNoteY(b)], x0 > 0 ? `${m > 0 ? '+' : ''}${n(m)} per step` : `${m < 0 ? '+' : ''}${n(-m)} per step left`)],
    [seg([x0, m * x0 + b - 1], [x0, m * x0 + b + 1], 'hint', false, 6)],
    range(0, Math.abs(x0) - 1).flatMap((j) => { const s = Math.sign(x0), xa = s * j, xb = s * (j + 1); return [seg([xa, m * xa + b], [xb, m * xa + b], 'hint', true), seg([xb, m * xa + b], [xb, m * xb + b], 'hint', true)]; }),
  ],
  misconceptions: [
    { test: (p, { m, b, x0 }) => p[0] === x0 && p[1] === b * x0 + m, hint: ({ x0 }) => [note([x0 < 0 ? 3.4 : -3.4, 4.6], 'b is the crossing')] },
    { test: (p, { m, b, x0 }) => p[0] === x0 && p[1] === -m * x0 + b, hint: ({ m, x0 }) => [note([x0 < 0 ? 3.4 : -3.4, 4.6], m > 0 ? 'm > 0: rises' : 'm < 0: falls')] },
  ],
});

type LineKind = 'right' | 'swap' | 'neg' | 'shift';
const linPick = defineProbe<{ m: number; b: number; order: LineKind[] }, number>({
  id: 'algebra.linear-functions/pick-line', concept: 'algebra.linear-functions', pattern: 'pick-picture', prompt: 'Which picture shows this line?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const m = r.pick([-2, -1, 1, 2, 3, -3]), b = r.sign() * r.int(1, 3);
      if (b !== m && -m !== b) return { m, b, order: r.shuffle(['right', 'swap', 'neg', 'shift'] as LineKind[]) };
    }
  },
  scene: ({ m, b }) => plot([-4.5, -4.5, 4.5, 4.5], { k: 'text', at: [-2, 3.8], text: `y = ${lin(m, b)}` }),
  widget: ({ m, b, order }) => {
    const V: View = [-4, -4, 4, 4];
    const mb: Record<LineKind, [number, number]> = { right: [m, b], swap: [b, m], neg: [-m, b], shift: [m, -b] };
    return { k: 'choice', options: order.map((kind) => { const [mm, bb] = mb[kind]; return scene2(V, ...thumb(V), clipCurve((x) => mm * x + bb, -4, 4, -4, 4, 'given')); }) };
  },
  truth: ({ order }) => order.indexOf('right'),
  reveal: ({ m, b }) => [clipCurve((x) => m * x + b, -4.5, 4.5, -4.5, 4.5, 'truth'), truthPoint([0, b])],
  hints: ({ m, b }) => [
    [ring([0, b]), lbl([0.3, b + 0.3], `crosses ${n(b)}`, 'hint')],
    [nudge([0, b], [0.85, b + 0.85 * m], m > 0 ? 'rises' : 'falls')],
    [mark([1, b + m], `(1, ${n(b + m)})`)],
    [seg([0, b], [1, b + m], 'hint', false, 3)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'swap', hint: () => [note([-2, 2.8], 'b is the crossing')] },
    { test: (p, { order }) => order[p] === 'neg', hint: ({ m }) => [note([-2, 2.8], m > 0 ? 'm > 0: rises' : 'm < 0: falls')] },
    { test: (p, { order }) => order[p] === 'shift', hint: ({ b }) => [note([-2, 2.8], `crosses at ${n(b)}`)] },
  ],
});

// ═════════════ algebra.systems ═════════════
const sysCross = defineProbe<{ m1: number; m2: number; X: number; Y: number }, V2>({
  id: 'algebra.systems/cross', concept: 'algebra.systems', pattern: 'place-point', prompt: 'Where would the two lines cross?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [i1, i2] = distinct(r, 2, 0, 6), S = [-2, -1, -0.5, 0.5, 1, 2, 3];
      const m1 = S[i1!]!, m2 = S[i2!]!, X = r.int(-3, 3), Y = r.int(-3, 3);
      const b1 = Y - m1 * X, b2 = Y - m2 * X;
      if (Math.abs(b1) <= 6 && Math.abs(b2) <= 6 && Math.abs(m1 - m2) >= 1 && !(X === -5 && Y === 5)) return { m1, m2, X, Y };
    }
  },
  cause: 1.0,
  scene: ({ m1, m2, X, Y }, t) => {
    const b1 = Y - m1 * X, b2 = Y - m2 * X, f1 = (x: number) => m1 * x + b1, f2 = (x: number) => m2 * x + b2;
    const L = -6.5 + (X - 2 - -6.5) * t, Rr = 6.5 - (6.5 - (X + 2)) * t;
    return plot(PV,
      clipCurve(f1, -6.5, Math.max(-6.4, L), -6.5, 6.5, 'given', `y = ${lin(m1, b1)}`),
      clipCurve(f2, Math.min(6.4, Rr), 6.5, -6.5, 6.5, 'accent', `y = ${lin(m2, b2)}`));
  },
  widget: () => ({ k: 'point', start: [-5, 5], snap: 0.5 }),
  truth: ({ m1, m2, X, Y }) => { const s = solve([[m1, -1], [m2, -1]], [-(Y - m1 * X), -(Y - m2 * X)])!; return [snapTo(s[0]!, 0.5), snapTo(s[1]!, 0.5)]; },
  reveal: ({ m1, m2, X, Y }) => [clipCurve((x) => m1 * x + Y - m1 * X, -6.5, 6.5, -6.5, 6.5, 'truth'), clipCurve((x) => m2 * x + Y - m2 * X, -6.5, 6.5, -6.5, 6.5, 'truth'), truthPoint([X, Y], `(${n(X)}, ${n(Y)})`)],
  hints: ({ m1, m2, X, Y }) => {
    const f1 = (x: number) => m1 * x + Y - m1 * X, f2 = (x: number) => m2 * x + Y - m2 * X;
    return [
      [ring([X - 2, f1(X - 2)]), ring([X + 2, f2(X + 2)])],
      [clipCurve(f1, X - 2, X - 1, -6.5, 6.5, 'hint'), clipCurve(f2, X + 1, X + 2, -6.5, 6.5, 'hint')],
      [box(X - 1.5, Y - 1.5, X + 1.5, Y + 1.5, 'hint')],
      [clipCurve(f1, X - 2, X - 0.5, -6.5, 6.5, 'hint'), clipCurve(f2, X + 0.5, X + 2, -6.5, 6.5, 'hint')],
    ];
  },
  misconceptions: [{ test: (p, { X, Y }) => X !== Y && p[0] === Y && p[1] === X, hint: () => [note([-3.5, 5.6], 'x across, y up')] }],
});

const sysTowers = defineProbe<{ a0: number; da: number; b0: number; db: number }, number>({
  id: 'algebra.systems/towers', concept: 'algebra.systems', pattern: 'count', prompt: 'After how many steps are they equal?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const da = r.int(2, 4), db = r.int(0, da - 1), s = r.int(2, 6), a0 = r.int(0, 3), b0 = a0 + s * (da - db);
      if (b0 + db * s <= 24 && b0 > a0 + da) return { a0, da, b0, db };
    }
  },
  scene: ({ a0, da, b0, db }) => {
    const H = b0 + (db * (b0 - a0)) / (da - db), sc = 6.5 / H;
    const els: El2[] = [];
    for (let k = 0; k <= 8; k++) {
      if (k <= 1) els.push(
        { k: 'bar', x: k - 0.18, h: (a0 + da * k) * sc, w: 0.32, role: 'given', label: String(a0 + da * k) },
        { k: 'bar', x: k + 0.18, h: (b0 + db * k) * sc, w: 0.32, role: 'accent', label: String(b0 + db * k) });
      else els.push({ k: 'bar', x: k, h: 0.15, w: 0.7, role: 'ghost' });
    }
    return scene2([-0.9, -1.6, 8.9, 9.2], { k: 'numberline', from: 0, to: 8, step: 1, role: 'fixed' }, ...els,
      { k: 'text', at: [2.4, 8.4], text: `A: +${da} each`, role: 'given' }, { k: 'text', at: [6.4, 8.4], text: `B: +${db} each`, role: 'accent' });
  },
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ a0, da, b0, db }) => solve([[da - db]], [b0 - a0])![0]!,
  reveal: ({ a0, da, b0, db }) => {
    const s = (b0 - a0) / (da - db), H = b0 + (db * (b0 - a0)) / (da - db), sc = 6.5 / H;
    return [{ k: 'bar', x: s - 0.18, h: (a0 + da * s) * sc, w: 0.32, role: 'truth', label: String(a0 + da * s) }, { k: 'bar', x: s + 0.18, h: (b0 + db * s) * sc, w: 0.32, role: 'truth' }, truthText([s, -1.1], `step ${s}`)];
  },
  hints: ({ a0, da, b0, db }) => {
    const H = b0 + (db * (b0 - a0)) / (da - db), sc = 6.5 / H;
    return [
      [box(-0.5, -0.15, 0.5, b0 * sc + 0.7, 'hint')],
      [note([4.4, 7.3], `gap: ${b0 - a0}, then ${b0 - a0 - (da - db)}`)],
      [note([4.4, 6.3], `closes ${da - db} per step`)],
      [{ k: 'bar', x: 2 - 0.18, h: (a0 + da * 2) * sc, w: 0.32, role: 'hint', label: String(a0 + da * 2) }, { k: 'bar', x: 2 + 0.18, h: (b0 + db * 2) * sc, w: 0.32, role: 'hint', label: String(b0 + db * 2) }],
    ];
  },
  misconceptions: [{ test: (p, { a0, b0 }) => p === b0 - a0, hint: ({ da, db }) => [note([4.4, 5.3], `gap ÷ ${da - db}`)] }],
});

// ═════════════ algebra.quadratics ═════════════
const QV: View = [-6.5, -5.5, 6.5, 7.5];
const quadVertex = defineProbe<{ h: number; k: number }, V2>({
  id: 'algebra.quadratics/vertex', concept: 'algebra.quadratics', pattern: 'place-point', prompt: 'Mark the lowest point of the parabola.', difficulty: 2,
  generate: (r) => { for (;;) { const h = r.int(-3, 3), k = r.int(-4, 3); if (k !== 0) return { h, k }; } },
  scene: ({ h, k }) => plot(QV, { k: 'text', at: [-3.4, 6.6], text: `y = ${h === 0 ? 'x²' : `(x ${h > 0 ? '−' : '+'} ${Math.abs(h)})²`}${sgn(k)}` }),
  widget: () => ({ k: 'point', start: [0, 5], snap: 1 }),
  truth: ({ h, k }) => [h, k],
  reveal: ({ h, k }) => [
    { ...clipCurve((x) => x * x, -6.5, 6.5, -5.5, 7.5, 'fixed'), dash: true },
    clipCurve((x) => (x - h) ** 2 + k, -6.5, 6.5, -5.5, 7.5, 'truth'),
    h !== 0 && truthArrow([0, 0], [h, 0]), truthArrow([h, 0], [h, k]),
    truthPoint([h, k], `(${n(h)}, ${n(k)})`),
  ].filter(Boolean) as El2[],
  hints: ({ h, k }) => [
    [{ ...clipCurve((x) => x * x, -6.5, 6.5, -5.5, 7.5, 'hint'), dash: true }, ring([0, 0], 0.5), lbl([0.6, 2.6], 'y = x²', 'hint')],
    [h === 0 ? note([-3.4, 5.6], 'no sideways shift') : nudge([0, k > 0 ? -0.8 : 0.8], [h, k > 0 ? -0.8 : 0.8], h > 0 ? 'shift right' : 'shift left')],
    [seg([h, -5.5], [h, 7.5], 'hint', true)],
    [clipCurve((x) => (x - h) ** 2, -6.5, 6.5, -5.5, 7.5, 'hint'), mark([h, 0]), nudge([h + 0.4, 0], [h + 0.4, Math.sign(k)], k > 0 ? '+k lifts' : '−k drops')],
  ],
  misconceptions: [
    { test: (p, { h, k }) => h !== 0 && p[0] === -h && p[1] === k, hint: ({ h }) => [note([-3.4, 4.6], `zero when x = ${n(h)}`)] },
    { test: (p, { h, k }) => p[0] === h && p[1] === -k, hint: ({ k }) => [note([-3.4, 4.6], k > 0 ? '+ lifts it' : '− drops it')] },
  ],
});

const quadSketch = defineProbe<{ a: number; c: number }, number[]>({
  id: 'algebra.quadratics/sketch', concept: 'algebra.quadratics', pattern: 'sketch-curve', prompt: 'Sketch the parabola.', difficulty: 2,
  generate: (r) => { for (;;) { const a = r.pick([1, -1, 0.5, -0.5]), c = r.int(-4, 4); if (Math.abs(a * 9 + c) <= 8.5) return { a, c }; } },
  scene: ({ a, c }) => plot([-3.6, -9.2, 3.6, 9.2], { k: 'text', at: [-1.6, 8.3], text: `y = ${a === 1 ? '' : a === -1 ? '−' : n(a)}x²${c === 0 ? '' : sgn(c)}` }),
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: 31, yMin: -9, yMax: 9 }),
  // RMS alone lets a V or a parabola of the wrong width through: also pin the bottom (x = 0), x = ±1 and the left end.
  judge: (p, { a, c }) => {
    const t = xsOf(-3, 3, 31).map((x) => a * x * x + c), e = rms(p, t);
    return { ok: e <= 1.3 && Math.abs(p[15]! - c) <= 0.6 && Math.abs(p[0]! - t[0]!) <= 1.5 && Math.abs(p[10]! - t[10]!) <= 0.6 && Math.abs(p[20]! - t[20]!) <= 0.6, err: e };
  },
  truth: ({ a, c }) => xsOf(-3, 3, 31).map((x) => a * x * x + c),
  reveal: ({ a, c }) => [curve((x) => a * x * x + c, -3, 3, 'truth'), truthPoint([0, c])],
  hints: ({ a, c }) => [
    [ring([0, c]), lbl([0.3, c], 'x = 0', 'hint')],
    [nudge([0, c], [0, c + Math.sign(a) * 2], a > 0 ? 'opens up' : 'opens down')],
    [mark([-1, a + c]), mark([1, a + c])],
    [mark([-2, 4 * a + c]), mark([2, 4 * a + c]), mark([-3, 9 * a + c]), mark([3, 9 * a + c])],
  ],
  misconceptions: [
    { test: (p, { a, c }) => rms(p, xsOf(-3, 3, 31).map((x) => -a * x * x + c)) < 1.3, hint: ({ a }) => [note([1.6, 8.3], a > 0 ? 'x² ≥ 0: up' : '−x²: down')] },
  ],
});

// ═════════════ algebra.quadratic-formula ═════════════
const qfCount = defineProbe<{ b: number; c: number }, number>({
  id: 'algebra.quadratic-formula/root-count', concept: 'algebra.quadratic-formula', pattern: 'count', prompt: 'How many times does it touch the x-axis?', difficulty: 2,
  generate: (r) => {
    const b = r.pick([-4, -2, 2, 4]), v = (b * b) / 4, kind = r.int(0, 2);
    const c = kind === 0 ? v + r.int(1, 2) : kind === 1 ? v : r.pick(range(-2, v - 1).filter((x) => x !== 0));
    return { b, c };
  },
  scene: ({ b, c }) => {
    const vx = -b / 2, vy = -(b * b) / 4;
    return plot([-6.5, -5.5, 6.5, 6.5],
      clipCurve((x) => x * x + b * x, -6.5, 6.5, -5.5, 6.5, 'fixed', `y = ${quad(b, 0)}`),
      { k: 'arrow', from: [vx, vy], to: [vx, vy + c], role: 'accent', width: 3, label: `${c > 0 ? '+' : '−'} ${Math.abs(c)}` },
      { k: 'text', at: [-3.2, 5.6], text: `y = ${quad(b, c)}` });
  },
  widget: () => ({ k: 'count', max: 3, start: 3 }),
  truth: ({ b, c }) => { const D = b * b - 4 * c; return D > 0 ? 2 : D === 0 ? 1 : 0; },
  reveal: ({ b, c }) => {
    const D = b * b - 4 * c, rts = D > 0 ? [(-b - Math.sqrt(D)) / 2, (-b + Math.sqrt(D)) / 2] : D === 0 ? [-b / 2] : [];
    return [clipCurve((x) => x * x + b * x + c, -6.5, 6.5, -5.5, 6.5, 'truth'), ...rts.map((x) => truthPoint([x, 0])), truthText([3.4, 5.6], `${rts.length} root${rts.length === 1 ? '' : 's'}`)];
  },
  hints: ({ b, c }) => {
    const vx = -b / 2, vy = -(b * b) / 4;
    return [
      [ring([vx, vy]), lbl([vx + 0.3, vy - 0.4], 'bottom', 'hint')],
      [nudge([vx + 0.8, vy], [vx + 0.8, vy + c]), note([3.4, 4.4], 'whole curve moves')],
      [seg([-6.5, 0], [6.5, 0], 'hint', false, 3)],
      [mark([vx, vy + c], `new bottom ${n(vy + c)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { b, c }) => p === 2 && b * b - 4 * c < 0, hint: ({ b, c }) => [mark([-b / 2, c - (b * b) / 4], 'above the axis')] },
    { test: (p, { b, c }) => p !== 1 && b * b - 4 * c === 0, hint: ({ b }) => [mark([-b / 2, 0], 'just touches')] },
  ],
});

const QR: View = [-8.8, -5.2, 8.8, 2.6];
const qfRoot = defineProbe<{ r1: number; r2: number }, number>({
  id: 'algebra.quadratic-formula/larger-root', concept: 'algebra.quadratic-formula', pattern: 'place-point', prompt: 'Place the larger root.', difficulty: 3,
  generate: (r) => { for (;;) { const [a, b] = distinct(r, 2, -6, 6).sort((x, y) => x - y); if (b !== 0 && Math.abs(a! + b!) <= 8) return { r1: a!, r2: b! }; } },
  scene: ({ r1, r2 }) => scene2(QR, { k: 'numberline', from: -8, to: 8, step: 1, role: 'fixed' }, { k: 'text', at: [0, 1.9], text: `${quad(-(r1 + r2), r1 * r2)} = 0` }),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 0, display: 'numberline' }),
  truth: ({ r1, r2 }) => { const b = -(r1 + r2), c = r1 * r2; return (-b + Math.sqrt(b * b - 4 * c)) / 2; },
  // Why: the parabola (drawn 1/8 as tall) crosses zero half the gap √(b² − 4c)/2 either side of its centre −b/2.
  reveal: ({ r1, r2 }) => {
    const m = (r1 + r2) / 2;
    return [
      clipCurve((x) => ((x - r1) * (x - r2)) / 8, -8.8, 8.8, -5.2, 2.6, 'truth'),
      seg([m, -0.35], [m, 0.35], 'truth', false, 3), truthArrow([m, -0.8], [r1, -0.8]), truthArrow([m, -0.8], [r2, -0.8]),
      truthPoint([r1, 0], n(r1)), truthPoint([r2, 0], n(r2)), truthText([m, -1.5], `half-gap ${n((r2 - r1) / 2)}`, 16),
    ];
  },
  hints: ({ r1, r2 }) => {
    const b = -(r1 + r2), D = b * b - 4 * r1 * r2;
    return [
      [mark([-b / 2, 0], `−b/2 = ${n(-b / 2)}`)],
      [nudge([-b / 2, -0.9], [-b / 2 + 2, -0.9], 'larger: right')],
      [offBrk(-8, 8, r2, 3, Math.abs(r1) + Math.abs(r2))],
      [seg([-b / 2, -1.6], [-b / 2 + 1, -1.6], 'hint', true, 3), note([-b / 2 + 0.5, -2.2], `half-gap √${D}/2`)],
    ];
  },
  misconceptions: [
    { test: (p, { r1 }) => p === r1, hint: () => [note([5, -3.2], 'the larger one')] },
    { test: (p, { r1, r2 }) => p === -r1 && r1 + r2 !== 0, hint: () => [note([5, -3.2], 'centre is −b/2')] },
  ],
});

// Stepping stone: the vertex form says how far down the bottom is; a depth d puts the roots √d either side.
const drView = (d: number): View => [-7.5, -d - 1.6, 7.5, 3.4];
const qfDepth = defineProbe<{ h: number; d: number }, number>({
  id: 'algebra.quadratic-formula/depth-roots', concept: 'algebra.quadratic-formula', pattern: 'place-point', prompt: 'Place the larger root.', difficulty: 2,
  generate: (r) => { for (;;) { const h = r.int(-4, 4), d = r.pick([1, 4, 9]); if (h + Math.sqrt(d) <= 7 && h + Math.sqrt(d) !== 0) return { h, d }; } },
  scene: ({ h, d }) => plot(drView(d),
    { k: 'point', at: [h, -d], role: 'accent', size: 7, label: `(${n(h)}, −${d})` },
    { k: 'text', at: [-3.6, 2.6], text: `y = ${h === 0 ? 'x²' : `(x ${h > 0 ? '−' : '+'} ${Math.abs(h)})²`} − ${d}` }),
  widget: () => ({ k: 'value', min: -7, max: 7, step: 1, start: 0, display: 'numberline' }),
  truth: ({ h, d }) => h + Math.sqrt(d),
  reveal: ({ h, d }) => [
    clipCurve((x) => (x - h) ** 2 - d, -7.5, 7.5, -d - 1.6, 3.4, 'truth'),
    truthArrow([h, 0.6], [h + Math.sqrt(d), 0.6], `√${d} = ${Math.sqrt(d)}`), truthPoint([h + Math.sqrt(d), 0], n(h + Math.sqrt(d))),
  ],
  hints: ({ h, d }) => [
    [ring([h, -d], 0.5)],
    [nudge([h, -d], [h, -0.3], `up ${d}`)],
    [offBrk(-7, 7, h + Math.sqrt(d), 2, h + d)],
    [note([3.8, 2.6], `${h === 0 ? 'x²' : `(x ${h > 0 ? '−' : '+'} ${Math.abs(h)})²`} = ${d}`)],
  ],
  misconceptions: [
    { test: (p, { h, d }) => d !== 1 && p === h + d, hint: ({ d }) => [note([3.8, 1.6], `square = ${d}, not x`)] },
    { test: (p, { h, d }) => p === h - Math.sqrt(d), hint: () => [note([3.8, 1.6], 'the larger one')] },
    { test: (p, { h, d }) => h !== 0 && p === -h + Math.sqrt(d), hint: ({ h }) => [note([3.8, 1.6], `centre is x = ${n(h)}`)] },
  ],
});

// ═════════════ algebra.polynomials ═════════════
interface Poly { t: string; f: (x: number) => number; d: number; s: 1 | -1 }
const POLYS: Poly[] = [
  { t: 'x³ − x', f: (x) => x ** 3 - x, d: 3, s: 1 },
  { t: '−x³ + 2x', f: (x) => -(x ** 3) + 2 * x, d: 3, s: -1 },
  { t: 'x² − 2', f: (x) => x * x - 2, d: 2, s: 1 },
  { t: '2 − x²', f: (x) => 2 - x * x, d: 2, s: -1 },
  { t: 'x⁴ − 3x²', f: (x) => x ** 4 - 3 * x * x, d: 4, s: 1 },
  { t: '−x⁴ + 3x²', f: (x) => -(x ** 4) + 3 * x * x, d: 4, s: -1 },
  { t: 'x³', f: (x) => x ** 3, d: 3, s: 1 },
];
const polyPick = defineProbe<{ target: number; opts: number[]; answer: number }, number>({
  id: 'algebra.polynomials/pick-shape', concept: 'algebra.polynomials', pattern: 'pick-picture', prompt: 'Which picture is its graph?', difficulty: 3,
  generate: (r) => {
    const target = r.int(0, 5), T = POLYS[target]!;
    const neg = POLYS.findIndex((p, k) => k !== target && p.d === T.d && p.s !== T.s && k < 6);
    const others = r.shuffle(range(0, 6).filter((k) => k !== target && k !== neg && POLYS[k]!.d !== T.d)).slice(0, 2);
    const { options, answer } = shuffled(r, target, [neg, ...others]);
    return { target, opts: options, answer };
  },
  scene: ({ target }) => plot([-3.5, -3.5, 3.5, 3.5], { k: 'text', at: [-1.6, 2.9], text: `y = ${POLYS[target]!.t}` }),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((k) => scene2([-2.6, -3.2, 2.6, 3.2], ...thumb([-2.6, -3.2, 2.6, 3.2]), clipCurve(POLYS[k]!.f, -2.6, 2.6, -3.2, 3.2, 'given'))) }),
  truth: ({ answer }) => answer,
  reveal: ({ target }) => [clipCurve(POLYS[target]!.f, -3.5, 3.5, -3.5, 3.5, 'truth')],
  hints: ({ target }) => {
    const T = POLYS[target]!, zs = zerosOf(T.f, -3, 3);
    return [
      [tbox([-3.5, -3.5, 3.5, 3.5], [-1.6, 2.9], `y = ${T.t}`, true)],
      [nudge([2.4, 0], [2.4, T.s * 1.8], T.s > 0 ? 'right end up' : 'right end down')],
      [nudge([-2.4, 0], [-2.4, (T.d % 2 ? -T.s : T.s) * 1.8], T.d % 2 ? 'odd: ends split' : 'even: ends match')],
      zs.map((x) => mark([x, 0])),
    ];
  },
  misconceptions: [
    { test: (p, { opts, target }) => { const P = POLYS[opts[p]!]!, T = POLYS[target]!; return P.d === T.d && P.s !== T.s; }, hint: ({ target }) => [note([1.6, -2.9], `sign of x${sup(POLYS[target]!.d)}`)] },
    { test: (p, { opts, target }) => POLYS[opts[p]!]!.d % 2 !== POLYS[target]!.d % 2, hint: () => [note([1.6, -2.9], 'odd or even?')] },
  ],
});

/** The peak |p(x)| of each gap between neighbouring roots of p(x) = Π(x − r), and where it sits. */
const archPeaks = (roots: readonly number[]) => {
  const raw = (x: number) => roots.reduce((p, r) => p * (x - r), 1);
  return roots.slice(1).map((r1, j) => { const r0 = roots[j]!; let best = 0, at = (r0 + r1) / 2; for (const x of xsOf(r0, r1, 60)) if (Math.abs(raw(x)) > best) { best = Math.abs(raw(x)); at = x; } return { at, h: best, raw: raw(at) }; });
};
const polyBends = defineProbe<{ roots: number[] }, number>({
  id: 'algebra.polynomials/bends', concept: 'algebra.polynomials', pattern: 'count', prompt: 'How many times does the graph turn?', difficulty: 3,
  // Keep every arch visible in the reveal (the smallest at least 12% of the largest), so each turn can be seen.
  generate: (r) => { const cnt = r.int(2, 5); for (;;) { const roots = distinct(r, cnt, -4, 4).sort((a, b) => a - b), hs = archPeaks(roots).map((p) => p.h); if (Math.min(...hs) >= 0.12 * Math.max(...hs)) return { roots }; } },
  scene: ({ roots }) => scene2([-5.5, -3.3, 5.5, 3.3], { k: 'numberline', from: -5, to: 5, step: 1, role: 'fixed' },
    { k: 'dots', pts: roots.map((x): V2 => [x, 0]), role: 'accent', size: 7 },
    { k: 'text', at: [0, 2.4], text: `y = ${roots.map((x) => (x === 0 ? 'x' : `(x ${x > 0 ? '−' : '+'} ${Math.abs(x)})`)).join('')}` }),
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ roots }) => roots.length - 1,
  reveal: ({ roots }) => {
    const raw = (x: number) => roots.reduce((p, r) => p * (x - r), 1), a = roots[0]! - 0.6, b = roots[roots.length - 1]! + 0.6;
    const pk = archPeaks(roots), M = Math.max(...pk.map((p) => p.h)) || 1;
    return [clipCurve((x) => (1.6 * raw(x)) / M, a, b, -3.2, 3.2, 'truth'), ...pk.map((p) => truthPoint([p.at, (1.6 * p.raw) / M])), truthText([0, -2.6], `${roots.length - 1} turns`)];
  },
  hints: ({ roots }) => {
    // Between the first two zeros all factors but one are negative: the first arch goes up for an odd count, down for an even one.
    const sg = roots.length % 2 ? 1 : -1, m = (roots[0]! + roots[1]!) / 2;
    return [
      roots.map((x) => ring([x, 0], 0.35)),
      [nudge([roots[0]!, 0.6 * sg], [m, 1.4 * sg], sg > 0 ? 'up …' : 'down …'), nudge([m, 1.4 * sg], [roots[1]!, 0.6 * sg], '… back')],
      [{ k: 'param', f: (s: number): V2 => [roots[0]! + (roots[1]! - roots[0]!) * s, sg * 1.4 * Math.sin(PI * s)], from: 0, to: 1, role: 'hint', width: 2.5 },
        roots.length > 2 && { k: 'param', f: (s: number): V2 => [roots[1]! + (roots[2]! - roots[1]!) * s, -sg * 0.9 * Math.sin(PI * s)], from: 0, to: 1, role: 'hint', width: 2, dash: true }].filter(Boolean) as El2[],
      [note([0, -2.4], `${roots.length} zeros, gaps?`)],
    ];
  },
  misconceptions: [
    { test: (p, { roots }) => p === roots.length, hint: () => [note([0, -1.6], 'turns sit between zeros')] },
  ],
});

// ═════════════ algebra.composition ═════════════
type Op = { k: '×' | '+' | '−'; v: number };
const apply = (o: Op, x: number) => (o.k === '×' ? o.v * x : o.k === '+' ? x + o.v : x - o.v);
const opText = (o: Op) => `${o.k} ${n(o.v)}`;
const compMachines = defineProbe<{ ops: [Op, Op]; x: number }, number>({
  id: 'algebra.composition/two-machines', concept: 'algebra.composition', pattern: 'place-point', prompt: 'What comes out the far end?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const mul: Op = { k: '×', v: r.pick([2, 3, -2]) }, add: Op = { k: r.pick(['+', '−'] as const), v: r.int(1, 5) };
      const ops: [Op, Op] = r() < 0.5 ? [mul, add] : [add, mul], x = r.int(-4, 4);
      const out = apply(ops[1], apply(ops[0], x)), swap = apply(ops[0], apply(ops[1], x));
      if (x !== 0 && out !== 0 && Math.abs(out) <= 14 && out !== swap && out !== x) return { ops, x };
    }
  },
  scene: ({ ops, x }) => scene2([-15.5, -2.2, 15.5, 6.4], { k: 'numberline', from: -15, to: 15, step: 1, role: 'fixed' },
    box(-7, 2.8, -2, 5, 'given', true), { k: 'text', at: [-4.5, 3.9], text: opText(ops[0]) },
    box(2, 2.8, 7, 5, 'given', true), { k: 'text', at: [4.5, 3.9], text: opText(ops[1]) },
    { k: 'text', at: [-12.5, 3.9], text: n(x), role: 'accent' }, { k: 'arrow', from: [-11.4, 3.9], to: [-7.1, 3.9], role: 'given' },
    { k: 'arrow', from: [-1.9, 3.9], to: [1.9, 3.9], role: 'given' },
    { k: 'arrow', from: [7.1, 3.9], to: [11.4, 3.9], role: 'given' }, { k: 'text', at: [12.5, 3.9], text: '?' }),
  widget: () => ({ k: 'value', min: -15, max: 15, step: 1, start: 0, display: 'numberline' }),
  truth: ({ ops, x }) => apply(ops[1], apply(ops[0], x)),
  // Reveal the two hops: x → middle (first box), middle → out (second box).
  reveal: ({ ops, x }) => {
    const m = apply(ops[0], x), o = apply(ops[1], m);
    return [{ k: 'point', at: [x, 0], role: 'truth', size: 5 }, ...hop(x, m, 'truth', opText(ops[0])), ...hop(m, o, 'truth', opText(ops[1])),
      { k: 'point', at: [m, 0], role: 'truth', size: 5, ...(Math.abs(m - o) >= 2 ? { label: n(m) } : {}) }, truthPoint([o, 0], n(o)), truthText([12.5, 2.6], n(o))];
  },
  hints: ({ ops, x }) => {
    const m = apply(ops[0], x), o = apply(ops[1], m);
    return [
      [ring([-4.5, 3.9], 1.6)],
      [note([-4.5, 5.8], 'this box first')],
      [offBrk(-15, 15, o, 3, Math.abs(x) + Math.abs(o))],
      [mark([m, 0], `middle ${n(m)}`)],
    ];
  },
  misconceptions: [{ test: (p, { ops, x }) => p === apply(ops[0], apply(ops[1], x)), hint: () => [note([4.5, 5.8], 'left box first'), nudge([-1.9, 5.4], [1.9, 5.4])] }],
});

const CN_V: View = [-8, -4.2, 8, 3.4];
const fnText = (name: 'f' | 'g', o: Op) => (o.k === '×' ? `${name}(x) = ${o.v}x` : `${name}(x) = x ${opText(o)}`);
/** x → [g] → [f] → ?: the two machines of f(g(x)), the inner one first. */
const pipeline = (f: Op, g: Op, x: number, mode: 'hint' | 'given'): El2[] => {
  const ar = mode === 'hint' ? 'hint' : 'given', y = -2.4;
  return [
    { k: 'text', at: [-6.7, y], text: String(x), role: 'accent', size: 22 },
    { k: 'arrow', from: [-6.1, y], to: [-4.6, y], role: ar },
    box(-4.5, y - 0.7, -1.5, y + 0.7, 'accent', true), { k: 'text', at: [-3, y], text: fnText('g', g), role: 'accent', size: 16 },
    { k: 'arrow', from: [-1.4, y], to: [1.4, y], role: ar },
    box(1.5, y - 0.7, 4.5, y + 0.7, 'given', true), { k: 'text', at: [3, y], text: fnText('f', f), size: 16 },
    { k: 'arrow', from: [4.6, y], to: [6.1, y], role: ar },
    ...(mode === 'hint' ? [{ k: 'text', at: [6.7, y], text: '?', size: 22 } as El2, note([-3, y + 1.05], 'first', 15), note([3, y + 1.05], 'then', 15)] : []),
  ];
};
const compNotation = defineProbe<{ f: Op; g: Op; x: number }, number>({
  id: 'algebra.composition/inside-first', concept: 'algebra.composition', pattern: 'set-value', prompt: 'What is f(g(x)) here?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const f: Op = r() < 0.5 ? { k: '×', v: r.pick([2, 3]) } : { k: r.pick(['+', '−'] as const), v: r.int(1, 6) };
      const g: Op = f.k === '×' ? { k: r.pick(['+', '−'] as const), v: r.int(1, 6) } : { k: '×', v: r.pick([2, 3]) };
      const x = r.int(1, 6), o = apply(f, apply(g, x)), w = apply(g, apply(f, x));
      if (o !== w && o >= -8 && o <= 30) return { f, g, x };
    }
  },
  scene: ({ f, g, x }) => scene2(CN_V, { k: 'text', at: [-3.6, 2.6], text: fnText('f', f) }, { k: 'text', at: [3.6, 2.6], text: fnText('g', g), role: 'accent' },
    { k: 'text', at: [0, 1.0], text: `f(g(${x}))`, size: 28 }),
  widget: () => ({ k: 'value', min: -10, max: 30, step: 1, display: 'slider', start: -10 }),
  truth: ({ f, g, x }) => apply(f, apply(g, x)),
  // The notation as machines: the inner letter is the first box.
  reveal: ({ f, g, x }) => {
    const m = apply(g, x), o = apply(f, m);
    return [...pipeline(f, g, x, 'given'), truthText([0, -1.45], `g(${x}) = ${m}`, 16), truthText([6.7, -2.4], n(o), 22), truthText([0, -0.2], `f(${m}) = ${o}`, 18)];
  },
  hints: ({ f, g, x }) => [
    [box(-0.27, 0.62, 0.37, 1.38, 'hint')],
    pipeline(f, g, x, 'hint'),
    [note([0, -1.45], `${x} ${g.k} ${g.v} = ?`, 16)],
    [note([0, -3.45], `g(${x}) = ${apply(g, x)}`, 16)],
  ],
  misconceptions: [{ test: (p, { f, g, x }) => p === apply(g, apply(f, x)), hint: () => [note([0, -0.2], 'g acts first')] }],
});

// ═════════════ algebra.inverse-functions ═════════════
const opT = (k: '×' | '÷' | '+' | '−', v: number) => `${k} ${v < 0 ? `(${n(v)})` : n(v)}`;
const addT = (b: number) => (b < 0 ? `− ${n(-b)}` : `+ ${n(b)}`);
/** f(x) = a·x + b drawn as two machines in a row: × a, then + b. */
const invRow = (a: number, b: number, y: number): El2[] => [
  { k: 'text', at: [-9.2, 3.9], text: '?', role: 'accent' }, { k: 'arrow', from: [-8.5, 3.9], to: [-6.3, 3.9], role: 'given' },
  box(-6.2, 3.0, -2.8, 4.8, 'given', true), { k: 'text', at: [-4.5, 3.9], text: opT('×', a) },
  { k: 'arrow', from: [-2.7, 3.9], to: [1.6, 3.9], role: 'given' },
  box(1.7, 3.0, 5.1, 4.8, 'given', true), { k: 'text', at: [3.4, 3.9], text: addT(b) },
  { k: 'arrow', from: [5.2, 3.9], to: [7.6, 3.9], role: 'given' }, { k: 'text', at: [8.8, 3.9], text: n(y) },
  { k: 'text', at: [0, 5.7], text: `f(x) = ${lin(a, b)}`, size: 18 },
];
const invInput = defineProbe<{ a: number; b: number; x: number }, number>({
  id: 'algebra.inverse-functions/find-input', concept: 'algebra.inverse-functions', pattern: 'place-point', prompt: 'Which input gives this output?', difficulty: 2,
  generate: (r) => { for (;;) { const a = r.pick([2, 3, -2]), b = r.sign() * r.int(1, 6), x = r.int(-6, 6); const y = a * x + b; if (x !== 0 && Math.abs(y) <= 15 && a * y + b !== x) return { a, b, x }; } },
  scene: ({ a, b, x }) => scene2([-10.8, -2.2, 10.8, 6.4], { k: 'numberline', from: -10, to: 10, step: 1, role: 'fixed' }, ...invRow(a, b, a * x + b)),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'numberline' }),
  truth: ({ a, b, x }) => solve([[a]], [a * x + b - b])![0]!,
  // Why: f⁻¹ runs the machines backwards in reverse order — first undo + b, then undo × a.
  reveal: ({ a, b, x }) => [
    truthArrow([8.4, 2.1], [1.0, 2.1], addT(-b)), truthText([-0.55, 2.1], n(a * x), 18),
    truthArrow([-2.0, 2.1], [-8.4, 2.1], opT('÷', a)), truthText([-9.2, 2.1], n(x), 18),
    truthPoint([x, 0], `x = ${n(x)}`),
  ],
  hints: ({ a, b, x }) => [
    [ring([8.8, 3.9], 0.9)],
    [nudge([7.6, 2.1], [-7.6, 2.1], 'run it backwards')],
    [offBrk(-10, 10, x, 3, Math.abs(x) + Math.abs(a * x + b))],
    [nudge([8.4, 1.2], [1.0, 1.2], `undo: ${addT(-b)}`), note([-0.55, 1.2], n(a * x), 18)],
  ],
  misconceptions: [
    { test: (p, { a, b, x }) => p === a * (a * x + b) + b, hint: () => [note([-6.5, 1.0], 'undo, do not redo')] },
    { test: (p, { a, b, x }) => p === (a * x + 2 * b) / a, hint: ({ b }) => [note([-6.5, 1.0], b > 0 ? `undo + ${b}: − ${b}` : `undo − ${-b}: + ${-b}`)] },
    { test: (p, { a, b, x }) => p === (a * x + b) / a - b, hint: () => [note([-6.5, 1.0], 'undo the last first')] },
  ],
});

// f⁻¹ as a machine: undo every step, starting from the last one.
type Step = { k: '×' | '+'; v: number };
// Only alternating patterns: two adds (or two multiplies) in a row commute, so their undo order would not matter.
const STEP_PATTERNS: Step['k'][][] = [['+', '×', '+'], ['×', '+', '×']];
const VX = [-7.85, -2.6, 2.6, 7.7];
const stepT = (s: Step) => (s.k === '×' ? opT('×', s.v) : addT(s.v));
const undoT = (s: Step) => (s.k === '×' ? opT('÷', s.v) : addT(-s.v));
const doStep = (s: Step, x: number) => (s.k === '×' ? s.v * x : x + s.v);
const invOrder = defineProbe<{ steps: Step[]; x0: number; shown: number[] }, number[]>({
  id: 'algebra.inverse-functions/undo-order', concept: 'algebra.inverse-functions', pattern: 'order-steps', prompt: 'Order the steps that undo f.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const pat = r.pick(STEP_PATTERNS), adds = distinct(r, 2, 1, 9), muls = distinct(r, 2, 2, 5);
      let ia = 0, im = 0;
      const steps = pat.map((k): Step => (k === '×' ? { k, v: muls[im++]! } : { k, v: r.sign() * adds[ia++]! }));
      const x0 = r.int(1, 4);
      let y = x0; for (const st of steps) y = doStep(st, y);
      const vals = [x0]; for (const st of steps) vals.push(doStep(st, vals[vals.length - 1]!));
      if (Math.abs(y) <= 99 && vals.every((v) => v !== 0) && new Set(vals).size === 4) return { steps, x0, shown: scramble(r, 3) };
    }
  },
  scene: ({ steps, x0 }) => {
    const vals = [x0]; for (const st of steps) vals.push(doStep(st, vals[vals.length - 1]!));
    const cx = [-5.2, 0, 5.2];
    return scene2([-10.6, -3.2, 10.6, 3.6],
      { k: 'text', at: [0, 3.0], text: 'f does:', size: 18 },
      { k: 'text', at: [-9.4, 0.6], text: 'x', size: 22 }, { k: 'text', at: [9.4, 0.6], text: 'f(x)', size: 22 },
      ...cx.flatMap((c, j): El2[] => [box(c - 1.5, -0.2, c + 1.5, 1.4, 'given', true), { k: 'text', at: [c, 0.6], text: stepT(steps[j]!) }]),
      ...([[-8.9, -6.8], [-3.6, -1.6], [1.6, 3.6], [6.8, 8.6]] as const).map(([u, w]): El2 => ({ k: 'arrow', from: [u, 0.6], to: [w, 0.6], role: 'given' })),
      ...vals.map((v, j): El2 => ({ k: 'text', at: [VX[j]!, 1.5], text: n(v), size: 15, role: 'fixed' })),
      lbl([-10.3, 2.0], 'e.g.', 'fixed'));
  },
  widget: ({ steps, shown }) => ({ k: 'order', tiles: shown.map((k) => undoT(steps[2 - k]!)) }),
  truth: ({ shown }) => [0, 1, 2].map((k) => shown.indexOf(k)),
  reveal: ({ steps, x0 }) => {
    const vals = [x0]; for (const st of steps) vals.push(doStep(st, vals[vals.length - 1]!));
    return [
      ...[2, 1, 0].map((j): El2 => truthArrow([VX[j + 1]! - 0.6, -1.4], [VX[j]! + 1.1, -1.4], undoT(steps[j]!))),
      ...vals.map((v, j): El2 => truthText([VX[j]!, -1.4], n(v), 15)),
    ];
  },
  hints: ({ steps }) => [
    [ring([5.2, 0.6], 1.8)],
    [nudge([8.6, -0.75], [-8.6, -0.75], 'undo backwards')],
    [note([-5.2, -2.3], 'undone last')],
    [note([5.2, -2.3], `first: ${undoT(steps[2]!)}`)],
  ],
  misconceptions: [{ test: (o, { shown }) => o.map((j) => shown[j]).join() === '2,1,0', hint: () => [note([0, -2.8], 'start from the end')] }],
});

const invMirror = defineProbe<{ m: number; c: number; p: number }, V2>({
  id: 'algebra.inverse-functions/mirror-point', concept: 'algebra.inverse-functions', pattern: 'place-point', prompt: 'Where is this point on the inverse?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const m = r.pick([2, 3, 0.5]), c = r.int(-3, 3), p = m === 0.5 ? 2 * r.int(-2, 2) : r.int(-2, 2), q = m * p + c;
      if (Math.abs(q) <= 5 && q !== p && q !== -p) return { m, c, p };   // q = −p: the origin flip would land on the answer
    }
  },
  scene: ({ m, c, p }) => plot(PV, seg([-6.5, -6.5], [6.5, 6.5], 'fixed', true), lbl([5, 5.3], 'y = x', 'fixed'),
    clipCurve((x) => m * x + c, -6.5, 6.5, -6.5, 6.5, 'given', 'f'), { k: 'point', at: [p, m * p + c], role: 'accent', size: 7, label: `(${n(p)}, ${n(m * p + c)})` }),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.5 }),
  truth: ({ m, c, p }) => [m * p + c, p],
  reveal: ({ m, c, p }) => {
    const q = m * p + c, M: V2 = [(p + q) / 2, (p + q) / 2], u: V2 = [0.25, 0.25], w: V2 = [0.25 * Math.sign(q - p), -0.25 * Math.sign(q - p)];
    return [clipCurve((x) => (x - c) / m, -6.5, 6.5, -6.5, 6.5, 'truth', 'f⁻¹'), seg([p, q], [q, p], 'truth', true),
      { k: 'polyline', pts: [[M[0] + w[0], M[1] + w[1]], [M[0] + w[0] + u[0], M[1] + w[1] + u[1]], [M[0] + u[0], M[1] + u[1]]], role: 'truth', width: 1.5 },
      truthPoint([q, p], `(${n(q)}, ${n(p)})`)];
  },
  hints: ({ m, c, p }) => {
    const q = m * p + c, mid: V2 = [(p + q) / 2, (p + q) / 2];
    return [
      [ring([p, q])],
      [seg([-6.5, -6.5], [6.5, 6.5], 'hint', false, 3), note([-4, 5.6], 'mirror: y = x')],
      [seg([p, q], mid, 'hint', true)],
      [note([-4, 4.6], 'swap x and y')],
    ];
  },
  misconceptions: [
    { test: (pt, { m, c, p }) => pt[0] === -p && pt[1] === -(m * p + c), hint: () => [note([-4, 3.6], 'mirror in y = x')] },
    { test: (pt, { m, c, p }) => pt[0] === p && pt[1] === -(m * p + c), hint: () => [note([-4, 3.6], 'not the x-axis')] },
  ],
});

// ═════════════ algebra.increasing ═════════════
type IncKind = 'up' | 'dip' | 'hill' | 'drop';
const incF = (kind: IncKind, a: number, b: number) => (x: number) =>
  kind === 'up' ? 0.6 * x + a * Math.sin(1.6 * x) * 0.35 + b : kind === 'dip' ? 0.5 * x + 1.4 * Math.sin(1.6 * x + a) + b
    : kind === 'hill' ? 2.5 - 0.55 * (x - 2 - a * 0.3) ** 2 + b : 0.8 * x - 0.06 * Math.exp(1.4 * x) + b;
const incPick = defineProbe<{ a: number; b: number; order: IncKind[] }, number>({
  id: 'algebra.increasing/pick-curve', concept: 'algebra.increasing', pattern: 'pick-picture', prompt: 'Which curve never comes back down?', difficulty: 1,
  generate: (r) => ({ a: r.uniform(0.4, 1), b: r.uniform(-0.6, 0.2), order: r.shuffle(['up', 'dip', 'hill', 'drop'] as IncKind[]) }),
  scene: () => scene2([-1, -2.4, 5, 3.4], { k: 'arrow', from: [0, 0], to: [4.5, 0], role: 'fixed', label: 'input grows' },
    { k: 'arrow', from: [0, 0], to: [0, 3], role: 'fixed', label: 'output' }),
  widget: ({ a, b, order }) => ({ k: 'choice', options: order.map((kind) => scene2([-0.3, -2.4, 4.3, 3.6], seg([0, -2.3], [0, 3.5], 'fixed', false, 1.5), seg([-0.2, -2.2], [4.2, -2.2], 'fixed', false, 1.5),
    clipCurve(incF(kind, a, b), 0, 4, -2.2, 3.5, 'given'))) }),
  truth: ({ order }) => order.indexOf('up'),
  reveal: ({ a, b }) => [clipCurve(incF('up', a, b), 0, 4, -2.2, 3.2, 'truth'), truthText([2.6, -1.4], 'only goes up')],
  hints: ({ a, b }) => {
    // This instance's dipping curve, with its first top: after it, the curve comes back down.
    const f = incF('dip', a, b), xs = xsOf(0, 4, 201), k = xs.findIndex((x, j) => j > 0 && j < 200 && f(x) >= f(xs[j - 1]!) && f(x) >= f(xs[j + 1]!));
    const top: V2 = k > 0 ? [xs[k]!, f(xs[k]!)] : [2, f(2)];
    return [
      [nudge([0.2, -0.5], [4.3, -0.5], 'left to right')],
      [nudge([0.6, 0.8], [3.6, 2.4], 'rightward: up')],
      [note([2.2, 2.8], 'any dip? reject')],
      [clipCurve(f, 0, 4, -2.2, 3.2, 'hint'), ring(top, 0.35), note([top[0], top[1] - 0.8], 'comes back down', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 'dip', hint: () => [note([2.2, -1.9], 'that one dips')] },
    { test: (p, { order }) => order[p] === 'hill' || order[p] === 'drop', hint: () => [note([2.2, -1.9], 'that one falls')] },
  ],
});

const incBetween = defineProbe<{ a: number; b: number; c: number; p: number; q: number }, [number, number]>({
  id: 'algebra.increasing/between', concept: 'algebra.increasing', pattern: 'mark-interval', prompt: 'Where can f(b) land?', difficulty: 2,
  generate: (r) => {
    const [a, b, c] = distinct(r, 3, 1, 9).sort((x, y) => x - y);
    // [4, 7] is where the interval widget starts (3.6…7.2): never make that the answer.
    for (;;) { const [p, q] = distinct(r, 2, 1, 11).sort((x, y) => x - y); if (q! - p! >= 3 && !(p === 4 && q === 7)) return { a: a!, b: b!, c: c!, p: p!, q: q! }; }
  },
  scene: ({ a, b, c, p, q }) => scene2([-1.6, -2.2, 12.8, 5.4],
    { k: 'numberline', from: 0, to: 10, step: 1, y: 3.6, role: 'fixed', labels: false }, lbl([-1.4, 3.75], 'in', 'fixed'),
    { k: 'numberline', from: 0, to: 12, step: 1, role: 'fixed' }, lbl([-1.4, 0.15], 'out', 'fixed'),
    { k: 'point', at: [a, 3.6], role: 'given', size: 7, label: `a = ${a}` }, { k: 'point', at: [b, 3.6], role: 'accent', size: 7, label: `b = ${b}` }, { k: 'point', at: [c, 3.6], role: 'given', size: 7, label: `c = ${c}` },
    { k: 'arrow', from: [a, 3.4], to: [p, 0.25], role: 'given' }, { k: 'arrow', from: [c, 3.4], to: [q, 0.25], role: 'given' },
    { k: 'point', at: [p, 0], role: 'given', size: 6, label: 'f(a)' }, { k: 'point', at: [q, 0], role: 'given', size: 6, label: 'f(c)' },
    { k: 'text', at: [6, 4.9], text: 'f increasing' }),
  widget: () => ({ k: 'interval', min: 0, max: 12, step: 1 }),
  truth: ({ p, q }) => [p, q],
  reveal: ({ p, q }) => [{ k: 'interval', a: p, b: q, y: 0.8, role: 'truth', openA: true, openB: true }, truthText([(p + q) / 2, 1.6], 'f(b) here')],
  hints: ({ a, b, c }) => [
    [ring([b, 3.6])],
    [nudge([a, 2.6], [c, 2.6], 'bigger in →')],
    [note([b, 2.0], 'bigger out too')],
    [note([b, 1.3], 'above f(a), below f(c)')],
  ],
  misconceptions: [
    { test: (v, { q }) => v[0] >= q, hint: () => [note([6, -1.6], 'b < c, so f(b) < f(c)')] },
    { test: (v, { p }) => v[1] <= p, hint: () => [note([6, -1.6], 'a < b, so f(a) < f(b)')] },
  ],
});

// ═════════════ algebra.maps ═════════════
const MAPRULES: { t: string; f: (x: number) => number }[] = [
  { t: 'f(x) = x²', f: (x) => x * x }, { t: 'f(x) = 2x + 1', f: (x) => 2 * x + 1 }, { t: 'f(x) = 3 − x', f: (x) => 3 - x }, { t: 'f(x) = |x| + 1', f: (x) => Math.abs(x) + 1 },
];
const mapArrow = defineProbe<{ rule: number; dom: number[]; e: number }, number>({
  id: 'algebra.maps/new-arrow', concept: 'algebra.maps', pattern: 'place-point', prompt: 'Where does the last arrow land?', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const rule = r.int(0, 3), dom = distinct(r, 4, -3, 3).sort((a, b) => a - b), e = r.pick(dom), f = MAPRULES[rule]!.f;
      if (dom.every((x) => f(x) >= -4 && f(x) <= 10) && f(e) !== e) return { rule, dom, e };
    }
  },
  scene: ({ rule, dom, e }) => {
    const f = MAPRULES[rule]!.f;
    return scene2([-5.4, -2.2, 10.8, 5.6],
      { k: 'numberline', from: -4, to: 10, step: 1, role: 'fixed' }, lbl([-5.2, 0.2], 'B', 'given'),
      { k: 'numberline', from: -3, to: 3, step: 1, y: 3.6, role: 'fixed' }, lbl([-5.2, 3.8], 'A', 'given'),
      ...dom.map((x): El2 => ({ k: 'point', at: [x, 3.6], role: x === e ? 'accent' : 'given', size: 7 })),
      ...dom.filter((x) => x !== e).map((x): El2 => ({ k: 'arrow', from: [x, 3.4], to: [f(x), 0.2], role: 'given', width: 2 })),
      { k: 'text', at: [7, 4.6], text: MAPRULES[rule]!.t });
  },
  widget: ({ e }) => ({ k: 'value', min: -4, max: 10, step: 1, start: e, display: 'numberline' }),
  truth: ({ rule, e }) => MAPRULES[rule]!.f(e),
  reveal: ({ rule, e }) => [truthArrow([e, 3.4], [MAPRULES[rule]!.f(e), 0.2]), truthPoint([MAPRULES[rule]!.f(e), 0], n(MAPRULES[rule]!.f(e)))],
  hints: ({ rule, e }) => [
    [ring([e, 3.6])],
    [note([7, 3.6], `f(${n(e)}) = ?`)],
    [offBrk(-4, 10, MAPRULES[rule]!.f(e), 3, Math.abs(e) + Math.abs(MAPRULES[rule]!.f(e)))],
    [note([7, 2.6], MAPRULES[rule]!.t.replace('f(x)', `f(${n(e)})`).replace(/x/g, `(${n(e)})`))],
  ],
  misconceptions: [{ test: (p, { e }) => p === e, hint: () => [note([7, 1.6], 'apply the rule')] }],
});

type MapKind = 'fn' | 'two' | 'none' | 'both';
const MA: V2[] = [[0, 2.4], [0, 1.4], [0, 0.4]], MB: V2[] = [[3.8, 2.7], [3.8, 1.9], [3.8, 1.1], [3.8, 0.3]];
const mapArrows = (kind: MapKind, tg: number[], extra: number): [number, number][] => {
  const arrows: [number, number][] = tg.map((t, k) => [k, t]);
  if (kind === 'two') arrows.push([1, extra]);
  if (kind === 'none') arrows.splice(2, 1);
  if (kind === 'both') { arrows.splice(2, 1); arrows.push([0, extra]); }
  return arrows;
};
const mapSets = (): El2[] => [{ k: 'circle', c: [0, 1.4], r: 1.35, role: 'fixed' }, { k: 'circle', c: [3.8, 1.5], r: 1.55, role: 'fixed' },
  { k: 'dots', pts: MA, role: 'given', size: 6 }, { k: 'dots', pts: MB, role: 'accent', size: 6 }];
const mapArrowEls = (arrows: [number, number][], role: El2['role'], width = 2.5): El2[] =>
  arrows.map(([a, b]): El2 => ({ k: 'arrow', from: [MA[a]![0] + 0.15, MA[a]![1]], to: [MB[b]![0] - 0.2, MB[b]![1]], role, width }));
const mapPic = (kind: MapKind, tg: number[], extra: number): Scene2 => scene2([-1.5, -0.4, 5.6, 3.4], ...mapSets(), ...mapArrowEls(mapArrows(kind, tg, extra), 'given'));
const mapWhich = defineProbe<{ tg: number[]; extra: number; order: MapKind[] }, number>({
  id: 'algebra.maps/which-function', concept: 'algebra.maps', pattern: 'pick-picture', prompt: 'Which picture is a function A → B?', difficulty: 1,
  generate: (r) => {
    const tg = [r.int(0, 3), r.int(0, 3), r.int(0, 3)];
    let extra = 0; do extra = r.int(0, 3); while (extra === tg[1] || extra === tg[0]);
    return { tg, extra, order: r.shuffle(['fn', 'two', 'none', 'both'] as MapKind[]) };
  },
  scene: () => scene2([-3, -1.6, 6.8, 3.8], ...mapSets(), { k: 'text', at: [-1.9, 1.4], text: 'A' }, { k: 'text', at: [5.9, 1.5], text: 'B', role: 'accent' }),
  widget: ({ tg, extra, order }) => ({ k: 'choice', options: order.map((kind) => mapPic(kind, tg, extra)) }),
  truth: ({ order }) => order.indexOf('fn'),
  reveal: ({ tg, extra }) => [...mapArrowEls(mapArrows('fn', tg, extra), 'truth', 3), ...MA.map((p): El2 => truthText([p[0] - 0.55, p[1]], '1', 18)), truthText([1.9, -0.6], 'one arrow each')],
  hints: () => [
    [ring([0, 1.4], 1.5)],
    [note([1.9, 3.3], 'look at A’s dots')],
    [note([1.9, -0.5], 'exactly one each')],
    [{ k: 'dots', pts: MA, role: 'hint', size: 9 }, note([-1.9, -0.5], 'count per dot')],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'two' || order[p] === 'both', hint: () => [note([1.9, -1.2], 'two outputs?')] },
    { test: (p, { order }) => order[p] === 'none', hint: () => [note([1.9, -1.2], 'a dot sends nothing')] },
  ],
});

// ═════════════ algebra.exponentials ═════════════
const EB_SC = 8 / 100;
const expBars = defineProbe<{ h0: number; a: number; nn: number }, number>({
  id: 'algebra.exponentials/bars', concept: 'algebra.exponentials', pattern: 'set-value', prompt: 'How tall is the last bar?', difficulty: 2,
  generate: (r) => { for (;;) { const a = r.pick([2, 3]), h0 = r.int(1, 3), nn = r.pick([4, 5]); if (h0 * a ** nn <= 100) return { h0, a, nn }; } },
  // One fixed scale (the slider's 0…100), so the picture never encodes the answer; the last bar follows the slider.
  scene: ({ h0, a, nn }) => {
    const sc = EB_SC;
    return scene2([-1.9, -1.4, nn + 1, 9.6], seg([-0.6, 0], [nn + 0.6, 0], 'fixed', false, 1.5),
      seg([-0.6, 0], [-0.6, 100 * sc], 'fixed', false, 1.5),
      ...range(1, 5).flatMap((j): El2[] => [seg([-0.7, 20 * j * sc], [-0.5, 20 * j * sc], 'fixed', false, 1.5), lbl([-1.75, 20 * j * sc - 0.15], String(20 * j), 'fixed')]),
      ...range(0, 2).map((k): El2 => ({ k: 'bar', x: k, h: Math.max(0.05, h0 * a ** k * sc), w: 0.6, role: 'given', label: String(h0 * a ** k) })),
      ...range(3, nn - 1).map((k): El2 => ({ k: 'bar', x: k, h: 0.06, w: 0.6, role: 'ghost' })),
      ...range(0, nn).map((k): El2 => lbl([k - 0.25, -0.55], `t=${k}`, 'fixed')),
      { k: 'text', at: [nn / 2, 8.9], text: `× ${a} each step` });
  },
  widget: () => ({ k: 'value', min: 0, max: 100, step: 1, display: 'slider', start: 0 }),
  live: ({ nn }, v) => [{ k: 'bar', x: nn, h: Math.max(0.06, v * EB_SC), w: 0.6, role: 'pred', label: v === 0 ? '?' : String(v) }],
  truth: ({ h0, a, nn }) => h0 * a ** nn,
  reveal: ({ h0, a, nn }) => range(3, nn).map((k): El2 => ({ k: 'bar', x: k, h: h0 * a ** k * EB_SC, w: 0.6, role: 'truth', label: String(h0 * a ** k) })),
  hints: ({ h0, a, nn }) => {
    const sc = EB_SC;
    return [
      [box(0.55, -0.1, 2.45, h0 * a * a * sc + 0.75, 'hint')],
      [note([nn / 2, 7.9], `${h0 * a} → ${h0 * a * a}: × ${a}`)],
      [note([nn / 2, 6.9], `more than ${h0 * a ** (nn - 1)}`)],
      [{ k: 'bar', x: 3, h: h0 * a ** 3 * sc, w: 0.6, role: 'hint', label: String(h0 * a ** 3) }],
    ];
  },
  misconceptions: [
    { test: (p, { h0, a, nn }) => p === h0 + nn * (h0 * a - h0), hint: ({ a, nn }) => [note([nn / 2, 5.9], `× ${a}, not + same`)] },
    { test: (p, { h0, a, nn }) => p === h0 * a * nn, hint: ({ a, nn }) => [note([nn / 2, 5.9], `× ${a} again and again`)] },
  ],
});

const expSketch = defineProbe<{ base: 2 | 0.5; k: number }, number[]>({
  id: 'algebra.exponentials/sketch', concept: 'algebra.exponentials', pattern: 'sketch-curve', prompt: 'Sketch the curve.', difficulty: 2,
  generate: (r) => ({ base: r.pick([2, 0.5] as const), k: r.pick([0, 1, -1, 2]) }),
  scene: ({ base, k }) => plot([-3.6, -1.8, 3.6, 11.4], { k: 'text', at: [base === 2 ? -1.8 : 1.8, 10.4], text: `y = ${base === 2 ? '2' : '(½)'}ˣ${k === 0 ? '' : sgn(k)}` }),
  widget: () => ({ k: 'sketch', from: -3, to: 3, samples: 31, yMin: -1.5, yMax: 11 }),
  truth: ({ base, k }) => xsOf(-3, 3, 31).map((x) => base ** x + k),
  // The shape matters: close overall, through (0, 1 + k), and hugging y = k on the flat side (a parabola or a shifted copy fails).
  judge: (p, { base, k }) => {
    const t = xsOf(-3, 3, 31).map((x) => base ** x + k), e = rms(p, t);
    const flat = range(0, 30).filter((i) => (base === 2 ? i <= 10 : i >= 20)), flatErr = sum(flat.map((i) => Math.abs(p[i]! - t[i]!))) / flat.length;
    return { ok: e <= 0.8 && Math.abs(p[15]! - (1 + k)) <= 0.4 && flatErr <= 0.35, err: e };
  },
  reveal: ({ base, k }) => [curve((x) => base ** x + k, -3, 3, 'truth')],
  hints: ({ base, k }) => [
    [ring([0, 1 + k]), lbl([0.3, 1 + k], 'x = 0', 'hint')],
    [mark([1, base + k]), nudge([0, 1 + k], [base === 2 ? 1.5 : -1.5, (base === 2 ? 2.8 : 2.8) + k], base === 2 ? 'grows right' : 'grows left')],
    [mark([2, base ** 2 + k]), mark([-2, base ** -2 + k]), mark([-1, base ** -1 + k])],
    [seg([-3.6, k], [3.6, k], 'hint', true), lbl([2.2, k - 0.5], 'never below', 'hint'), mark([3, base ** 3 + k]), mark([-3, base ** -3 + k])],
  ],
  misconceptions: [
    { test: (p, { base, k }) => rms(p, xsOf(-3, 3, 31).map((x) => (1 / base) ** x + k)) < 1.2, hint: ({ base }) => [note([0, 7], base === 2 ? '× 2: up to the right' : '× ½: down to the right')] },
    { test: (p, { base, k }) => k !== 0 && rms(p, xsOf(-3, 3, 31).map((x) => base ** x)) < 0.8, hint: ({ k }) => [note([0, 7], k > 0 ? `+ ${k}: lift it up` : `− ${-k}: drop it down`)] },
    { test: (p, { k }) => Math.abs(p[15]! - (1 + k)) > 0.4, hint: ({ k }) => [mark([0, 1 + k], `(0, ${n(1 + k)})`), note([0, 7], `x = 0 gives ${n(1 + k)}`)] },
    { test: (p, { base, k }) => { const fl = range(0, 30).filter((i) => (base === 2 ? i <= 10 : i >= 20)); return sum(fl.map((i) => Math.abs(p[i]! - (base ** (-3 + i / 5) + k)))) / fl.length > 0.35; },
      hint: ({ k }) => [seg([-3.6, k], [3.6, k], 'hint', true), note([0, 7], `flat side hugs y = ${n(k)}`)] },
  ],
});

// ═════════════ algebra.euler-e ═════════════
/** Bar height for a value of (1 + 1/n)ⁿ: the axis starts at 1.8. */
const eY = (v: number) => (v - 1.8) * 8;
const eulerLimit = defineProbe<{ ns: number[] }, number>({
  id: 'algebra.euler-e/limit', concept: 'algebra.euler-e', pattern: 'set-value', prompt: 'Where do the bars settle?', difficulty: 2,
  // The largest drawn n is at most 20 (2.65), so reading the last bar is not enough: the settling value is extrapolated.
  generate: (r) => ({ ns: [1, 2, ...r.shuffle([3, 4, 5, 6]).slice(0, 2).sort((a, b) => a - b), r.pick([10, 12, 20])] }),
  scene: ({ ns }) => {
    const Y = eY, k = ns.length;
    return scene2([-1.9, -1.4, k + 3.2, 10.7],
      seg([-0.6, 0], [k + 0.6, 0], 'fixed', false, 1.5),
      // the bars start at 1.8, not 0: an upright axis with a break mark says so
      seg([-0.6, 0], [-0.6, 0.2], 'fixed', false, 1.5), { k: 'polyline', pts: [[-0.6, 0.2], [-0.75, 0.35], [-0.45, 0.55], [-0.75, 0.75], [-0.6, 0.9]], role: 'fixed', width: 1.5 },
      seg([-0.6, 0.9], [-0.6, Y(3)], 'fixed', false, 1.5), lbl([-1.55, -0.1], '1.8', 'fixed'),
      ...[2, 2.2, 2.4, 2.6, 2.8, 3].map((v): El2 => seg([-0.6, Y(v)], [k + 0.6, Y(v)], 'fixed', true, 1)),
      ...[2, 2.2, 2.4, 2.6, 2.8, 3].map((v): El2 => lbl([-1.55, Y(v) - 0.1], v.toFixed(1), 'fixed')),
      ...ns.map((N, j): El2 => ({ k: 'bar', x: j, h: Y((1 + 1 / N) ** N), w: 0.6, role: 'given' })),
      ...ns.map((N, j): El2 => lbl([j - 0.3, -0.6], `n=${N}`, 'fixed')), lbl([k - 0.3, -0.6], 'n → ∞', 'fixed'),
      { k: 'text', at: [k / 2, 10.2], text: '(1 + 1/n)ⁿ' });
  },
  widget: () => ({ k: 'value', min: 2, max: 3, step: 0.01, display: 'slider', start: 2 }),
  // The n → ∞ bar follows the slider.
  live: ({ ns }, v) => [{ k: 'bar', x: ns.length, h: Math.max(0.08, eY(v)), w: 0.6, role: 'pred' }],
  tolerance: 0.04,
  truth: () => snapTo(Math.E, 0.01),
  reveal: ({ ns }) => {
    const k = ns.length;
    return [{ k: 'bar', x: k + 0.9, h: eY(1.01 ** 100), w: 0.3, role: 'truth', label: 'n=100' }, { k: 'bar', x: k + 1.8, h: eY(1.001 ** 1000), w: 0.3, role: 'truth', label: 'n=1000' },
      { k: 'segment', a: [-0.6, eY(Math.E)], b: [k + 2.2, eY(Math.E)], role: 'truth', width: 2, dash: true }, truthText([k + 3.5, eY(Math.E)], 'e ≈ 2.718', 16)];
  },
  hints: ({ ns }) => {
    const Y = eY, k = ns.length;
    return [
      [ring([k - 1, Y((1 + 1 / ns[k - 1]!) ** ns[k - 1]!) / 2], 0.9)],
      [note([k / 2, 7.4], 'gains shrink')],
      [seg([-0.6, Y(2.6)], [k + 0.6, Y(2.6)], 'hint', false, 2), seg([-0.6, Y(3)], [k + 0.6, Y(3)], 'hint', false, 2), note([k + 2.4, Y(2.8)], 'in here', 15)],
      [{ k: 'bar', x: k + 0.9, h: Y(1.01 ** 100), w: 0.3, role: 'hint', label: 'n=100' }],
    ];
  },
  misconceptions: [
    { test: (p) => p >= 2.9, hint: ({ ns }) => [note([ns.length + 2.3, 3.5], 'slows: never 3')] },
    { test: (p, { ns }) => Math.abs(p - (1 + 1 / ns[ns.length - 1]!) ** ns[ns.length - 1]!) < 0.03, hint: ({ ns }) => [note([ns.length + 2.3, 3.5], 'n keeps growing')] },
    { test: (p) => p <= 2.6, hint: ({ ns }) => [note([ns.length + 2.3, 3.5], 'still climbing')] },
  ],
});

const eulerCompound = defineProbe<{ N: number }, number>({
  id: 'algebra.euler-e/compound', concept: 'algebra.euler-e', pattern: 'set-value', prompt: 'How tall after all the steps?', difficulty: 2,
  generate: (r) => ({ N: r.int(2, 8) }),
  scene: ({ N }) => {
    const Y = (v: number) => v * 2.6, g = 1 + 1 / N;
    return scene2([-1.6, -1.2, N + 3.4, 9.4], seg([-0.6, 0], [N + 0.6, 0], 'fixed', false, 1.5),
      ...[1, 2, 3].map((v): El2 => seg([-0.6, Y(v)], [N + 0.6, Y(v)], 'fixed', true, 1)), ...[1, 2, 3].map((v): El2 => lbl([-1.4, Y(v)], String(v), 'fixed')),
      { k: 'bar', x: 0, h: Y(1), w: 0.6, role: 'given', label: '1' }, { k: 'bar', x: 1, h: Y(g), w: 0.6, role: 'given', label: n(g) },
      ...range(2, N - 1).map((k): El2 => ({ k: 'bar', x: k, h: 0.08, w: 0.6, role: 'ghost' })),
      { k: 'text', at: [N / 2 + 0.9, 8.8], text: `× (1 + 1/${N}), ${N} times` });
  },
  widget: () => ({ k: 'value', min: 1, max: 3, step: 0.01, display: 'slider', start: 1 }),
  // The last bar follows the slider.
  live: ({ N }, v) => [{ k: 'bar', x: N, h: Math.max(0.08, v * 2.6), w: 0.6, role: 'pred', label: v <= 1 ? '?' : '' }],
  tolerance: 0.025,
  truth: ({ N }) => snapTo((1 + 1 / N) ** N, 0.01),
  // The steps creep toward e: more, smaller steps land closer to 2.718 (the dashed line).
  reveal: ({ N }) => [...range(2, N).map((k): El2 => ({ k: 'bar', x: k, h: (1 + 1 / N) ** k * 2.6, w: 0.6, role: 'truth', label: n((1 + 1 / N) ** k) })),
    { k: 'segment', a: [-0.6, Math.E * 2.6], b: [N + 0.6, Math.E * 2.6], role: 'truth', width: 2, dash: true }, truthText([N + 1.9, Math.E * 2.6 + 0.5], 'n → ∞: e', 16)],
  hints: ({ N }) => [
    [ring([1, (1 + 1 / N) * 1.3], 0.8)],
    [note([N + 1.9, 5.6], `each × ${n(1 + 1 / N)}`)],
    [note([N + 1.9, 4.6], 'more than 2')],
    [{ k: 'bar', x: 2, h: (1 + 1 / N) ** 2 * 2.6, w: 0.6, role: 'hint', label: n((1 + 1 / N) ** 2) }],
  ],
  misconceptions: [{ test: (p) => Math.abs(p - 2) < 0.03, hint: ({ N }) => [note([N + 1.9, 2.2], 'growth grows too')] }],
});

// ═════════════ algebra.sequences ═════════════
const seqA = (L: number, c: number, alt: boolean, k: number) => L + (alt ? (k % 2 ? -c : c) : c) / k;
const seqLimit = defineProbe<{ L: number; c: number; alt: boolean }, number>({
  id: 'algebra.sequences/limit', concept: 'algebra.sequences', pattern: 'place-point', prompt: 'Where are the dots heading?', difficulty: 2,
  // aₙ = L + c/n (one side) or L + c(−1)ⁿ/n (jumping across); L may be a half.
  generate: (r) => { for (;;) { const L = r.int(-6, 6) / 2, c = r.sign() * r.int(2, 4), alt = r() < 0.4; if (Math.abs(L) + Math.abs(c) <= 6) return { L, c, alt }; } },
  scene: ({ L, c, alt }) => scene2([-6.8, -2.2, 6.8, 2.6], { k: 'numberline', from: -6, to: 6, step: 0.5, role: 'fixed' },
    { k: 'dots', pts: range(1, 12).map((k): V2 => [seqA(L, c, alt, k), 0.35]), role: 'accent', size: 5 },
    ...[1, 2, 3].map((k) => lbl([seqA(L, c, alt, k), 0.35], `a${'₀₁₂₃'[k]}`, 'accent'))),
  widget: ({ L }) => ({ k: 'value', min: -6, max: 6, step: 0.5, start: L > 0 ? -6 : 6, display: 'numberline' }),
  truth: ({ L }) => L,
  reveal: ({ L, c, alt }) => [truthPoint([L, 0], `limit ${n(L)}`), ...range(1, 4).map((k): El2 => seg([seqA(L, c, alt, k), 0.35], [L, 0.05], 'truth', true, 1.5))],
  hints: ({ L, c, alt }) => [
    [ring([seqA(L, c, alt, 1), 0.35]), ring([seqA(L, c, alt, 2), 0.35])],
    alt ? [nudge([seqA(L, c, alt, 1), 1.3], [seqA(L, c, alt, 3), 1.3]), nudge([seqA(L, c, alt, 2), 1.3], [seqA(L, c, alt, 4), 1.3]), note([L, 2.0], 'closing in')]
      : [nudge([L + c, 1.3], [L + c / 3, 1.3], 'heading this way')],
    [note([alt ? -4.5 : 0, alt ? 2.0 : 2.0], 'gaps shrink')],
    [note([0, -1.6], (alt ? `aₙ = ${n(L)} + ${n(c)}(−1)ⁿ/n` : `aₙ = ${n(L)} + ${n(c)}/n`).replace('+ −', '− '))],
  ],
  misconceptions: [
    { test: (p, { L }) => p === 0 && L !== 0, hint: () => [note([4.5, -1.6], 'not always 0')] },
    { test: (p, { L, c }) => p === snapTo(L + c / 12, 0.5) && p !== L, hint: () => [note([4.5, -1.6], 'keep going: n → ∞')] },
    { test: (p, { L, c, alt }) => alt && (p === seqA(L, c, alt, 1) || p === seqA(L, c, alt, 2)), hint: () => [note([4.5, -1.6], 'both sides close in')] },
  ],
});

// Which lists settle? A list settles when its dots end up (and stay) as close as you like to one number.
type SettleKind = 'inv' | 'altInv' | 'inv2' | 'half' | 'flip' | 'grow' | 'cycle';
const SETTLES: Record<SettleKind, boolean> = { inv: true, altInv: true, inv2: true, half: true, flip: false, grow: false, cycle: false };
const settleA = (kind: SettleKind, L: number, c: number, k: number) =>
  kind === 'inv' ? L + c / k : kind === 'altInv' ? L + (k % 2 ? -c : c) / k : kind === 'inv2' ? L + c / (k * k) : kind === 'half' ? L + c * 0.5 ** k
    : kind === 'flip' ? L + (k % 2 ? -1 : 1) * Math.abs(c) * 0.6 : kind === 'grow' ? L - 2.6 * Math.sign(c) + Math.sign(c) * 0.45 * k : L + [-1.4, 0, 1.4][k % 3]!;
const settleRow = (kind: SettleKind, L: number, c: number): El2[] => [
  seg([0.4, 0], [12.6, 0], 'fixed', false, 1.2),
  { k: 'dots', pts: range(1, 12).map((k): V2 => [k, clamp(settleA(kind, L, c, k), -3.2, 3.2)]), role: 'accent', size: 5 },
];
const seqSettles = defineProbe<{ kinds: SettleKind[]; L: number[]; c: number[] }, number[]>({
  id: 'algebra.sequences/settles', concept: 'algebra.sequences', pattern: 'pick-picture', prompt: 'Pick every list that settles down.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const yes = r.shuffle(['inv', 'altInv', 'inv2', 'half'] as SettleKind[]), no = r.shuffle(['flip', 'grow', 'cycle'] as SettleKind[]);
      const k = r.int(1, 3), kinds = r.shuffle([...yes.slice(0, k), ...no.slice(0, 4 - k)]);
      if (kinds.length === 4) return { kinds, L: kinds.map(() => r.int(-2, 2) * 0.5), c: kinds.map(() => r.sign() * r.pick([1.5, 2])) };
    }
  },
  scene: () => scene2([-0.8, -3.6, 13.4, 3.6], seg([0.4, 0], [12.6, 0], 'fixed', false, 1.2),
    { k: 'dots', pts: range(1, 12).map((k): V2 => [k, 1 + 2 / k]), role: 'given', size: 5 },
    seg([0.4, 1], [12.6, 1], 'fixed', true, 1.2), lbl([12.6, 1], 'settles', 'fixed'),
    { k: 'text', at: [6.5, -2.6], text: 'n = 1, 2, 3 …', size: 16 }),
  widget: ({ kinds, L, c }) => ({ k: 'pick', options: kinds.map((kind, j) => scene2([0, -3.6, 13, 3.6], ...settleRow(kind, L[j]!, c[j]!))) }),
  truth: ({ kinds }) => kinds.map((k, j) => (SETTLES[k] ? j : -1)).filter((j) => j >= 0),
  reveal: () => [{ k: 'polyline', pts: [[8, 0.75], [12.8, 0.75], [12.8, 1.25], [8, 1.25]], closed: true, role: 'truth', fill: true }, truthText([10.4, 2.0], 'stays in band', 16)],
  hints: () => [
    [ring([10.5, 1.2], 1.2)],
    [note([10.5, 2.9], 'watch the tail')],
    [{ k: 'polyline', pts: [[8, 0.75], [12.8, 0.75], [12.8, 1.25], [8, 1.25]], closed: true, role: 'hint' }, note([4, -1.4], 'stays in a band')],
    [note([4, 2.9], 'flips, grows: no')],
  ],
  misconceptions: [
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'flip' || kinds[j] === 'cycle'), hint: () => [note([6.5, -3.2], 'it keeps jumping')] },
    { test: (p, { kinds }) => p.some((j) => kinds[j] === 'grow'), hint: () => [note([6.5, -3.2], 'it keeps growing')] },
    { test: (p, { kinds }) => kinds.some((k, j) => k === 'altInv' && !p.includes(j)), hint: () => [note([6.5, -3.2], 'a zigzag can settle')] },
  ],
});

type SeqKind = 'add' | 'double' | 'halve';
/** a is the first term (for 'halve' the start 16, 32 or 48), d the step of an 'add' list. */
const seqTerm = (k: SeqKind, a: number, d: number, i: number) => (k === 'add' ? a + d * (i - 1) : k === 'double' ? a * 2 ** (i - 1) : a / 2 ** (i - 1));
/** World y per value: tall lists (up to 48) are drawn ¼ as tall, so the picture keeps its shape; labels show values. */
const seqScale = (k: SeqKind, a: number) => (k === 'add' || (k === 'halve' && a === 16) || (k === 'double' && a === 1) ? 1 : 4);
const seqView = (s: number): View => (s === 1 ? [-0.8, -1.4, 6.8, 17.2] : [-0.8, -0.6, 6.8, 13.4]);
const seqNext = defineProbe<{ kind: SeqKind; a: number; d: number }, V2>({
  id: 'algebra.sequences/next-term', concept: 'algebra.sequences', pattern: 'place-point', prompt: 'Place the fifth term.', difficulty: 2,
  generate: (r) => {
    const kind = r.pick(['add', 'add', 'double', 'halve'] as SeqKind[]);
    for (;;) {
      const d = r.sign() * r.int(1, 3);
      const a = kind === 'double' ? r.pick([1, 2, 3]) : kind === 'halve' ? r.pick([16, 32, 48]) : r.int(0, 8);
      const t5 = seqTerm(kind, a, d, 5);
      if (kind !== 'add' || (t5 > 0 && t5 <= 16 && range(1, 5).every((i) => seqTerm(kind, a, d, i) >= 0 && seqTerm(kind, a, d, i) <= 16))) return { kind, a, d };
    }
  },
  scene: ({ kind, a, d }) => {
    const s = seqScale(kind, a), V = seqView(s), y1 = V[3];
    const ylab = range(1, Math.floor(y1 - 0.3)).filter((y) => s === 1 || y % 2 === 0).map((y): El2 => ({ k: 'point', at: [0, y], size: 0, role: 'fixed', label: n(y * s) }));
    return scene2(V, { k: 'grid', step: 1, role: 'fixed' }, { k: 'numberline', from: 0, to: 6, step: 1, role: 'fixed', opacity: 0.6 }, ...ylab,
      seg([5, V[1]], [5, y1], 'fixed', true), lbl([5.1, y1 - 0.6], 'n = 5', 'given'),
      { k: 'dots', pts: range(1, 4).map((i): V2 => [i, seqTerm(kind, a, d, i) / s]), role: 'accent', size: 6 },
      ...range(1, 4).map((i): El2 => lbl([i, seqTerm(kind, a, d, i) / s], `a${'₀₁₂₃₄₅'[i]} = ${n(seqTerm(kind, a, d, i))}`, 'accent')));
  },
  widget: ({ kind, a }) => ({ k: 'point', start: [5.5, 8.5], snap: 1 / seqScale(kind, a) }),
  truth: ({ kind, a, d }) => [5, seqTerm(kind, a, d, 5) / seqScale(kind, a)],
  reveal: ({ kind, a, d }) => {
    const s = seqScale(kind, a), t = (i: number) => seqTerm(kind, a, d, i) / s;
    return [truthArrow([4, t(4)], [5, t(5)]), truthPoint([5, t(5)], `a₅ = ${n(seqTerm(kind, a, d, 5))}`)];
  },
  hints: ({ kind, a, d }) => {
    const s = seqScale(kind, a), y1 = seqView(s)[3], t = (i: number) => seqTerm(kind, a, d, i) / s;
    return [
      [ring([3, t(3)]), ring([4, t(4)])],
      [nudge([4, t(4)], [4.8, t(4) + Math.sign(t(4) - t(3)) * 1.5], t(4) > t(3) ? 'up' : 'down')],
      (() => { const [y0, yb] = offRange(-0.5, y1 - 0.2, t(5), 3 / s, a + Math.abs(d) + t(5)); return [seg([5, y0], [5, yb], 'hint', false, 6)]; })(),
      [note([2.5, y1 - 1.7], kind === 'add' ? `${d > 0 ? '+' : '−'}${Math.abs(d)} each time` : kind === 'double' ? '× 2 each time' : '÷ 2 each time')],
    ];
  },
  misconceptions: [{ test: (p, { kind, a, d }) => kind !== 'add' && Math.abs(p[1] * seqScale(kind, a) - (2 * seqTerm(kind, a, d, 4) - seqTerm(kind, a, d, 3))) < 0.5, hint: ({ kind, a }) => [note([2.5, seqView(seqScale(kind, a))[3] - 3], kind === 'double' ? '× 2, not + same' : '÷ 2, not − same')] }],
});

// ═════════════ algebra.series ═════════════
const FRAC: Record<string, string> = { '1/2': '½', '1/3': '⅓', '1/4': '¼', '1/8': '⅛', '1/9': '⅑', '2/3': '⅔', '1/16': '1/16' };
const fr = (p: number, q: number) => { const g = (a: number, b: number): number => (b ? g(b, a % b) : a), k = g(p, q); const s = `${p / k}/${q / k}`; return q / k === 1 ? String(p / k) : FRAC[s] ?? s; };
/** Pieces drawn before the learner predicts: few enough that the stack top is still clearly short of the total. */
const stackShown = (q: number) => (q <= 3 ? 3 : 2);
const seriesStack = defineProbe<{ a: number; q: number }, number>({
  id: 'algebra.series/geometric-stack', concept: 'algebra.series', pattern: 'set-value', prompt: 'What total do the pieces approach?', difficulty: 2,
  generate: (r) => ({ a: r.pick([1, 2, 3]), q: r.pick([2, 3, 4, 5]) }),
  scene: ({ a, q }) => {
    const S = a / (1 - 1 / q), top = Math.ceil(S) + 1, sc = 7 / top, els: El2[] = [];
    let y = 0;
    for (let k = 0; k < stackShown(q); k++) { const h = a / q ** k; els.push({ k: 'bar', x: 1, y0: y * sc, h: h * sc, w: 1.2, role: k % 2 ? 'accent' : 'given' }); y += h; }
    const ticks = range(0, top * 2).map((j) => j / 2);
    return scene2([-2.4, -1, 7.4, 8.4], seg([-0.6, 0], [2.6, 0], 'fixed', false, 1.5),
      seg([-0.3, 0], [-0.3, top * sc], 'fixed', false, 1.5),
      ...ticks.map((v): El2 => seg([Number.isInteger(v) ? -0.5 : -0.4, v * sc], [-0.15, v * sc], 'fixed', false, 1.5)),
      ...ticks.filter((v) => Number.isInteger(v) || top <= 3).map((v): El2 => lbl([-1.3, v * sc], n(v), 'fixed')),
      ...els, { k: 'text', at: [4.9, 7.7], text: `${a} + ${fr(a, q)} + ${fr(a, q * q)} + …` });
  },
  widget: () => ({ k: 'value', min: 0, max: 6, step: 0.05, display: 'slider', start: 0 }),
  tolerance: 0.03,
  truth: ({ a, q }) => a / (1 - 1 / q),
  reveal: ({ a, q }) => {
    const S = a / (1 - 1 / q), sc = 7 / (Math.ceil(S) + 1), els: El2[] = [];
    let y = 0;
    for (let k = 0; k < 10; k++) { const h = a / q ** k; if (k >= stackShown(q)) els.push({ k: 'bar', x: 1, y0: y * sc, h: h * sc, w: 1.2, role: 'truth' }); y += h; }
    return [...els, seg([0, S * sc], [2.2, S * sc], 'truth', false, 3), truthText([4.9, S * sc], `total ${fr(a * q, q - 1)}`),
      seg([2.5, a * sc], [2.5, S * sc], 'truth', false, 4), truthText([4.9, (a + S) * sc / 2], `rest = total ÷ ${q}`, 16)];
  },
  hints: ({ a, q }) => {
    const S = a / (1 - 1 / q), sc = 7 / (Math.ceil(S) + 1), shown = stackShown(q);
    let y = 0; const tops: number[] = [];
    for (let k = 0; k < shown + 2; k++) { y += a / q ** k; tops.push(y); }
    return [
      [ring([1, tops[shown - 1]! * sc], 0.7)],
      [note([4.9, 6.8], `each piece ÷ ${q}`)],
      [{ k: 'bar', x: 1, y0: tops[shown - 1]! * sc, h: (a / q ** shown) * sc, w: 1.2, role: 'hint' }, { k: 'bar', x: 1, y0: tops[shown]! * sc, h: (a / q ** (shown + 1)) * sc, w: 1.2, role: 'hint' }, note([4.9, 5.8], 'smaller each time')],
      [note([4.9, 2.2], `rest = total ÷ ${q}`)],
    ];
  },
  misconceptions: [
    { test: (p, { a, q }) => [2, 3].some((m) => Math.abs(p - a * (1 - q ** -m) / (1 - 1 / q)) < 0.05), hint: () => [note([4.9, 1.2], 'keep adding pieces')] },
    { test: (p, { a, q }) => p > a / (1 - 1 / q) + 0.3, hint: () => [note([4.9, 1.2], 'pieces shrink fast')] },
  ],
});

const seriesZigzag = defineProbe<{ a: number; q: number }, number>({
  id: 'algebra.series/zigzag', concept: 'algebra.series', pattern: 'place-point', prompt: 'Where do the hops settle?', difficulty: 3,
  generate: (r) => ({ a: r.pick([1, 2, 3]), q: r.pick([2, 3]) }),
  // Three hops only: after them the landing is still a/(q²(q+1)) ≥ 0.028a from the total, outside the 0.02a tolerance.
  scene: ({ a, q }) => {
    const ps: number[] = [0]; let t = a;
    for (let k = 0; k < 3; k++) { ps.push(ps[k]! + t); t = -t / q; }
    return scene2([-0.12 * a, -0.7 * a, 1.17 * a, 0.8 * a], { k: 'numberline', from: 0, to: a, step: 0.1, role: 'fixed' },
      ...(a === 1 ? [lbl([0.5, 0.05], '0.5', 'fixed')] : []),
      ...range(0, 2).flatMap((k) => hop(ps[k]!, ps[k + 1]!, k === 0 ? 'given' : 'accent', undefined, 0.12 * a + 0.15 * Math.abs(ps[k + 1]! - ps[k]!))),
      { k: 'text', at: [0.55 * a, 0.68 * a], text: `${a} − ${fr(a, q)} + ${fr(a, q * q)} − …` });
  },
  widget: ({ a }) => ({ k: 'value', min: 0, max: a, step: 0.01, start: 0, display: 'numberline' }),
  judge: (p, { a, q }) => { const e = Math.abs(p - a / (1 + 1 / q)); return { ok: e <= 0.02 * a, err: e }; },
  truth: ({ a, q }) => a / (1 + 1 / q),
  // Why: the total cuts the 2nd hop (back) 1 : q from the 2nd landing — it sits one (q+1)-th of the way up from it.
  reveal: ({ a, q }) => {
    const p1 = a, p2 = a - a / q, S = a / (1 + 1 / q);
    return [...range(1, q).map((j): El2 => seg([p2 + (j * (p1 - p2)) / (q + 1), -0.06 * a], [p2 + (j * (p1 - p2)) / (q + 1), 0.06 * a], 'truth', false, 2)),
      { k: 'interval', a: p2, b: p1, y: -0.22 * a, role: 'truth' }, truthPoint([S, 0], `total ${fr(a * q, q + 1)}`)];
  },
  hints: ({ a, q }) => {
    const p1 = a, p2 = a - a / q, p3 = p2 + a / q / q, p4 = p3 - a / q ** 3, p5 = p4 + a / q ** 4;
    return [
      [ring([p1, 0], 0.05 * a), ring([p2, 0], 0.05 * a)],
      [note([0.55 * a, 0.5 * a], `hops shrink ÷ ${q}`)],
      [bracket(Math.min(p2, p3), Math.max(p2, p3), -0.3 * a)],
      [...hop(p3, p4, 'hint', undefined, 0.06 * a), ...hop(p4, p5, 'hint', undefined, 0.05 * a)],
    ];
  },
  misconceptions: [
    { test: (p, { a }) => Math.abs(p - a) < 0.02 * a, hint: ({ a }) => [note([0.55 * a, -0.5 * a], 'it hops back')] },
    { test: (p, { a, q }) => Math.abs(p - (a - a / q + a / q / q)) < 0.02 * a, hint: ({ a }) => [note([0.55 * a, -0.5 * a], 'it hops on')] },
  ],
});

// ═════════════ algebra.complex-numbers ═════════════
const CV: View = [-5.5, -5.5, 5.5, 5.5];
/** A centred label for the complex point p, pushed outward from 0 so neither its arrow nor the arrowhead covers it. */
/** A centred label pushed away from the origin; on an axis it sits off the axis (above Re, left of Im, clear of the tick labels). `lift` adds distance. */
const cxLabel = (p: V2, text: string, role: El2['role'], size = 16, lift = 0): El2 => {
  const hw = text.length * 0.075;
  if (p[1] === 0 && p[0] !== 0) return { k: 'text', at: [clamp(p[0], -5.45 + hw, 5.45 - hw), 0.7 + lift], text, role, size };
  if (p[0] === 0 && p[1] !== 0) return { k: 'text', at: [-(0.6 + hw + lift), clamp(p[1], -5.25, 5.25)], text, role, size };
  const r = Math.hypot(p[0], p[1]) || 1, u: V2 = [p[0] / r, p[1] / r], d = 0.3 + lift + hw * Math.abs(u[0]) + 0.2 * Math.abs(u[1]);
  return { k: 'text', at: [clamp(p[0] + u[0] * d, -5.45 + hw, 5.45 - hw), clamp(p[1] + u[1] * d, -5.25, 5.25)], text, role, size };
};
const cxAxes = (): El2[] => [lbl([4.9, 0.1], 'Re', 'fixed'), lbl([-0.75, 4.95], 'Im', 'fixed')];
const cxTimesI = defineProbe<{ a: number; b: number }, V2>({
  id: 'algebra.complex-numbers/times-i', concept: 'algebra.complex-numbers', pattern: 'place-point', prompt: 'Where does i · z land?', difficulty: 2,
  generate: (r) => { for (;;) { const a = r.int(-4, 4), b = r.int(-4, 4); if (a !== 0 && b !== 0 && a !== b && a !== -b) return { a, b }; } },
  scene: ({ a, b }) => plot(CV, ...cxAxes(),
    { k: 'arrow', from: [0, 0], to: [a, b], role: 'accent', width: 2 }, { k: 'point', at: [a, b], role: 'accent', size: 7 }, cxLabel([a, b], `z = ${cx(a, b)}`, 'accent')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 1 }),
  truth: ({ a, b }) => { const w = mulV(rot2(PI / 2), [a, b]); return [Math.round(w[0]!), Math.round(w[1]!)]; },
  reveal: ({ a, b }) => [{ k: 'arc', c: [0, 0], r: Math.hypot(a, b), a0: Math.atan2(b, a), a1: Math.atan2(b, a) + PI / 2, role: 'truth' }, truthArrow([0, 0], [-b, a]), truthPoint([-b, a]), cxLabel([-b, a], cx(-b, a), 'truth', 18)],
  hints: ({ a, b }) => {
    const t = Math.atan2(b, a), R = Math.hypot(a, b);
    return [
      [ring([a, b]), ring([0, 0], 0.3)],
      [{ k: 'arc', c: [0, 0], r: R * 0.45, a0: t, a1: t + 0.6, role: 'hint', label: '↺' }],
      [note([-3.3, 4.8], 'quarter turn ↺')],
      [{ k: 'arc', c: [0, 0], r: R, a0: t, a1: t + PI / 4, role: 'hint' }, note([3.3, -4.8], 'i² = −1')],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => p[0] === b && p[1] === -a, hint: () => [note([3.3, 4.8], '× i turns ↺')] },
    { test: (p, { a, b }) => p[0] === -a && p[1] === -b, hint: () => [note([3.3, 4.8], 'that is i²: half')] },
    { test: (p, { a, b }) => p[0] === b && p[1] === a, hint: () => [note([3.3, 4.8], 'i · bi = −b')] },
  ],
});

const cxPowers = defineProbe<{ k: number }, V2>({
  id: 'algebra.complex-numbers/powers-of-i', concept: 'algebra.complex-numbers', pattern: 'place-point', prompt: 'Place this power of i.', difficulty: 2,
  generate: (r) => ({ k: r.int(2, 11) }),
  scene: ({ k }) => plot([-2.6, -2.6, 2.6, 2.6], { k: 'circle', c: [0, 0], r: 1, role: 'fixed' },
    { k: 'point', at: [1, 0], role: 'given', size: 6, label: '1' }, { k: 'point', at: [0, 1], role: 'given', size: 6, label: 'i' },
    { k: 'text', at: [-1.7, 2.1], text: `i${sup(k)}` }),
  widget: () => ({ k: 'point', start: [1.5, 1.5], snap: 1 }),
  truth: ({ k }) => { const w = mulV(rot2((k * PI) / 2), [1, 0]); return [Math.round(w[0]!), Math.round(w[1]!)]; },
  reveal: ({ k }) => { const w = mulV(rot2((k * PI) / 2), [1, 0]); return [{ k: 'param', f: (u) => [(1.12 + 0.05 * u) * Math.cos(u), (1.12 + 0.05 * u) * Math.sin(u)], from: 0, to: (k * PI) / 2, role: 'truth', width: 2 }, truthPoint([Math.round(w[0]!), Math.round(w[1]!)], `i${sup(k)}`)]; },
  hints: ({ k }) => [
    [ring([1, 0], 0.25), ring([0, 1], 0.25)],
    [{ k: 'arc', c: [0, 0], r: 1.3, a0: 0, a1: PI / 2, role: 'hint', label: '× i' }],
    [note([1.7, 2.1], `${k} quarter turns`)],
    [note([1.7, -2.1], `i² = −1, i⁴ = 1`)],
  ],
  misconceptions: [{ test: (p, { k }) => p[0] === Math.round(Math.cos(((k - 1) * PI) / 2)) && p[1] === Math.round(Math.sin(((k - 1) * PI) / 2)), hint: () => [note([-1.7, -2.1], 'count turns ↺')] }],
});

// z · w by distributing: (a + bi)·w = a·w + bi·w, where bi·w is w turned a quarter (× i) and scaled by b.
const CX_W: V2[] = [[1, 1], [2, 0], [-1, 0], [0, 2], [1, -1]];
const cxMul = (z: V2, w: V2): V2 => [z[0] * w[0] - z[1] * w[1], z[0] * w[1] + z[1] * w[0]];
const cxProduct = defineProbe<{ a: number; b: number; w: number }, V2>({
  id: 'algebra.complex-numbers/product', concept: 'algebra.complex-numbers', pattern: 'place-point', prompt: 'Where does z · w land?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const a = r.pick([-2, -1, 1, 2]), b = r.pick([-2, -1, 1, 2]), w = r.int(0, CX_W.length - 1), [c, d] = CX_W[w]!, P = cxMul([a, b], [c, d]);
      if (a * d - b * c !== 0 && Math.max(Math.abs(P[0]), Math.abs(P[1])) <= 5) return { a, b, w };
    }
  },
  scene: ({ a, b, w }) => {
    const [c, d] = CX_W[w]!;
    return plot(CV, ...cxAxes(), { k: 'arrow', from: [0, 0], to: [a, b], role: 'accent', width: 2 }, { k: 'point', at: [a, b], role: 'accent', size: 7 }, cxLabel([a, b], `z = ${cx(a, b)}`, 'accent'),
      { k: 'arrow', from: [0, 0], to: [c, d], role: 'given', width: 2 }, { k: 'point', at: [c, d], role: 'given', size: 6 }, cxLabel([c, d], `w = ${cx(c, d)}`, 'given'),
      { k: 'text', at: [-3.6, 4.8], text: 'z · w = ?' });
  },
  widget: () => ({ k: 'point', start: [0, 0], snap: 1 }),
  truth: ({ a, b, w }) => cxMul([a, b], CX_W[w]!),
  reveal: ({ a, b, w }) => {
    const W = CX_W[w]!, aw: V2 = [a * W[0], a * W[1]], P = cxMul([a, b], W), t0 = Math.atan2(b, a);
    // The turn by w's angle (none when w is a positive real: then z·w only stretches z).
    const turn = Math.atan2(W[1], W[0]);
    return [truthArrow([0, 0], aw), truthArrow(aw, P), truthPoint(P), cxLabel(P, `z·w = ${cx(P[0], P[1])}`, 'truth', 17),
      ...(Math.abs(turn) > 1e-9 ? [{ k: 'arc', c: [0, 0], r: 0.9, a0: t0, a1: t0 + turn, role: 'truth', label: '+ angle of w' } as El2] : [])];
  },
  hints: ({ a, b, w }) => {
    const W = CX_W[w]!, biw: V2 = [-b * W[1], b * W[0]];
    return [
      [ring([a, b]), ring(W)],
      [note([-3.6, 3.8], `${n(a)}·w ${b < 0 ? '−' : '+'} ${cx(0, Math.abs(b))}·w`)],
      [mark([a * W[0], a * W[1]]), cxLabel([a * W[0], a * W[1]], `${n(a)}·w`, 'hint', 15, 0.45)],
      [nudge([0, 0], biw), cxLabel(biw, `${cx(0, b)}·w`, 'hint', 15, 0.45)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, w }) => { const [c, d] = CX_W[w]!; return b * d !== 0 && p[0] === a * c + b * d && p[1] === a * d + b * c; }, hint: () => [note([3.4, -4.8], 'i · i = −1')] },
    { test: (p, { a, b, w }) => { const [c, d] = CX_W[w]!; return p[0] === a + c && p[1] === b + d; }, hint: () => [note([3.4, -4.8], 'that is z + w')] },
    { test: (p, { a, b, w }) => { const [c, d] = CX_W[w]!; return p[0] === a * c && p[1] === b * d; }, hint: () => [note([3.4, -4.8], 'multiply out: 4 parts')] },
  ],
});

// The conjugate z̄ = a − bi: the mirror image of z in the Re axis.
const cxConj = defineProbe<{ a: number; b: number }, V2>({
  id: 'algebra.complex-numbers/conjugate', concept: 'algebra.complex-numbers', pattern: 'place-point', prompt: 'Where is the conjugate z̄?', difficulty: 1,
  generate: (r) => ({ a: r.sign() * r.int(1, 4), b: r.sign() * r.int(1, 4) }),
  // Texts sit on the side away from z (x opposite to a), so they never cover z, z̄ or their labels.
  scene: ({ a, b }) => plot(CV, ...cxAxes(), { k: 'arrow', from: [0, 0], to: [a, b], role: 'accent', width: 2 }, { k: 'point', at: [a, b], role: 'accent', size: 7 },
    cxLabel([a, b], `z = ${cx(a, b)}`, 'accent'), { k: 'text', at: [-Math.sign(a) * 3.4, Math.sign(b) * 4.6], text: 'z̄ = ?' }),
  widget: () => ({ k: 'point', start: [0, 0], snap: 1 }),
  truth: ({ a, b }) => [a, -b],
  reveal: ({ a, b }) => [seg([a, b], [a, -b], 'truth', true, 2), truthArrow([0, 0], [a, -b]), truthPoint([a, -b]), cxLabel([a, -b], `z̄ = ${cx(a, -b)}`, 'truth', 17),
    truthText([-Math.sign(a) * 3.4, -Math.sign(b) * 4.6], `z + z̄ = ${n(2 * a)}`, 16)],
  hints: ({ a, b }) => [
    [seg([-5.5, 0], [5.5, 0], 'hint', false, 3), note([-Math.sign(a) * 3.6, Math.sign(b) * 0.5], 'mirror line', 15)],
    [seg([a, b], [a, -Math.sign(b) * 5.5], 'hint', true)],
    [mark([a, 0], `Re = ${n(a)}`)],
    [nudge([a, 0], [a, -b * 0.6], b > 0 ? 'down' : 'up')],
  ],
  misconceptions: [
    { test: (p, { a, b }) => p[0] === -a && p[1] === b, hint: ({ a, b }) => [note([-Math.sign(a) * 3.4, -Math.sign(b) * 4.6], 'mirror in Re, not Im')] },
    { test: (p, { a, b }) => p[0] === -a && p[1] === -b, hint: ({ a, b }) => [note([-Math.sign(a) * 3.4, -Math.sign(b) * 4.6], 'only the i part flips')] },
  ],
});

// z · z̄ = (a + bi)(a − bi) = a² + b²: always a real number (the squared length of z).
const cxTimesConj = defineProbe<{ a: number; b: number }, number>({
  id: 'algebra.complex-numbers/times-conjugate', concept: 'algebra.complex-numbers', pattern: 'set-value', prompt: 'What real number is z times z̄?', difficulty: 2,
  generate: (r) => ({ a: r.sign() * r.int(1, 4), b: r.sign() * r.int(1, 4) }),
  scene: ({ a, b }) => plot(CV, ...cxAxes(),
    { k: 'arrow', from: [0, 0], to: [a, b], role: 'accent', width: 2 }, cxLabel([a, b], `z = ${cx(a, b)}`, 'accent'),
    { k: 'arrow', from: [0, 0], to: [a, -b], role: 'given', width: 2 }, cxLabel([a, -b], `z̄ = ${cx(a, -b)}`, 'given'),
    { k: 'text', at: [a > 0 ? -3.4 : 3.4, 4.8], text: 'z · z̄ = ?' }),
  widget: () => ({ k: 'value', min: 0, max: 32, step: 1, display: 'slider', start: 0 }),
  truth: ({ a, b }) => a * a + b * b,
  reveal: ({ a, b }) => [seg([0, 0], [a, 0], 'truth', true, 2), seg([a, 0], [a, b], 'truth', true, 2),
    truthText([a / 2, b > 0 ? -0.85 : 0.6], String(Math.abs(a)), 16), truthText([a + (a > 0 ? 0.45 : -0.45), b / 2], String(Math.abs(b)), 16),
    truthText([a > 0 ? -3.4 : 3.4, 3.7], `${a * a} + ${b * b} = ${a * a + b * b}`, 18)],
  hints: ({ a, b }) => [
    [ring([a, b]), ring([a, -b])],
    [note([a > 0 ? -3.4 : 3.4, 3.8], `(${cx(a, b)})(${cx(a, -b)})`, 16)],
    [note([a > 0 ? -3.4 : 3.4, 2.9], 'middle terms cancel', 16)],
    [note([a > 0 ? -3.4 : 3.4, 2.0], `−(${cx(0, b)})² = ${b * b}`, 16)],
  ],
  misconceptions: [
    { test: (p, { a, b }) => p === Math.abs(a * a - b * b) && a * a !== b * b, hint: ({ a }) => [note([a > 0 ? -3.4 : 3.4, -4.8], 'i² = −1 flips it', 16)] },
    { test: (p, { a, b }) => p === Math.abs(2 * a) || p === 2 * Math.abs(b), hint: ({ a }) => [note([a > 0 ? -3.4 : 3.4, -4.8], 'times, not plus', 16)] },
  ],
});

// ═════════════ algebra.onto-one-to-one ═════════════
type MapProp = 'ontoNot' | 'oneNot' | 'both' | 'neither';
const PROP_TEXT: Record<MapProp, string> = { ontoNot: 'onto, not one-to-one', oneNot: 'one-to-one, not onto', both: 'onto and one-to-one', neither: 'neither' };
function propPic(kind: MapProp, r: number): Scene2 {
  const nA = kind === 'ontoNot' ? 4 : 3, nB = kind === 'oneNot' ? 4 : 3;
  const yA = (k: number) => 2.6 - (k * 2.2) / (nA - 1), yB = (k: number) => 2.6 - (k * 2.2) / (nB - 1);
  const perm = [[0, 1, 2], [1, 2, 0], [2, 0, 1], [0, 2, 1], [2, 1, 0], [1, 0, 2]][r % 6]!;
  const skip = r % 4, four = [0, 1, 2, 3].filter((t) => t !== skip);
  const tg = kind === 'ontoNot' ? [...perm, perm[r % 3]!]           // all hit, one shared
    : kind === 'oneNot' ? perm.map((j) => four[j]!)                  // no sharing, one missed
      : kind === 'both' ? perm : [perm[0]!, perm[0]!, perm[1]!];     // shared and missed
  return scene2([-1, -0.6, 4, 3.4],
    { k: 'polyline', pts: [[-0.5, -0.2], [0.5, -0.2], [0.5, 3], [-0.5, 3]], closed: true, role: 'fixed' },
    { k: 'polyline', pts: [[2.5, -0.2], [3.5, -0.2], [3.5, 3], [2.5, 3]], closed: true, role: 'fixed' },
    { k: 'dots', pts: range(0, nA - 1).map((k): V2 => [0, yA(k)]), role: 'given', size: 6 },
    { k: 'dots', pts: range(0, nB - 1).map((k): V2 => [3, yB(k)]), role: 'accent', size: 6 },
    ...tg.map((t, k): El2 => ({ k: 'arrow', from: [0.15, yA(k)], to: [2.8, yB(t)], role: 'given', width: 2 })));
}
/** A worked example in the stage (never a card's kind): one right dot is hit twice, one is missed. */
const ONTO_EX = { A: [[1.6, 1.4], [1.6, 0.4], [1.6, -0.6]] as V2[], B: [[4.4, 1.4], [4.4, 0.4], [4.4, -0.6]] as V2[] };
const ontoEx = (seed: number) => { const s = seed % 3; return { arrows: [[0, s], [1, s], [2, (s + 1) % 3]] as [number, number][], shared: s, unhit: (s + 2) % 3 }; };
const ontoPick = defineProbe<{ target: MapProp; order: MapProp[]; seed: number }, number>({
  id: 'algebra.onto-one-to-one/pick-map', concept: 'algebra.onto-one-to-one', pattern: 'pick-picture', prompt: 'Which map has this property?', difficulty: 2,
  generate: (r) => ({ target: r.pick(['ontoNot', 'oneNot', 'both'] as MapProp[]), order: r.shuffle(['ontoNot', 'oneNot', 'both', 'neither'] as MapProp[]), seed: r.int(0, 11) }),
  scene: ({ target, seed }) => scene2([-5, -2.4, 5, 2.4], { k: 'text', at: [-2.2, 1.2], text: PROP_TEXT[target] },
    lbl([-4.8, -0.4], 'onto: all hit', 'fixed'), lbl([-4.8, -1.1], 'one-to-one: no sharing', 'fixed'),
    { k: 'polyline', pts: [[1.1, -1.0], [2.1, -1.0], [2.1, 1.8], [1.1, 1.8]], closed: true, role: 'fixed' },
    { k: 'polyline', pts: [[3.9, -1.0], [4.9, -1.0], [4.9, 1.8], [3.9, 1.8]], closed: true, role: 'fixed' },
    { k: 'dots', pts: ONTO_EX.A, role: 'given', size: 5 }, { k: 'dots', pts: ONTO_EX.B, role: 'fixed', size: 5 },
    ...ontoEx(seed).arrows.map(([i, j]): El2 => ({ k: 'arrow', from: [ONTO_EX.A[i]![0] + 0.15, ONTO_EX.A[i]![1]], to: [ONTO_EX.B[j]![0] - 0.2, ONTO_EX.B[j]![1]], role: 'fixed', width: 1.8 })),
    { k: 'text', at: [3, 2.15], text: 'example', size: 14, role: 'fixed' }),
  widget: ({ order, seed }) => ({ k: 'choice', options: order.map((k, j) => propPic(k, seed + j)) }),
  truth: ({ target, order }) => order.indexOf(target),
  reveal: ({ target }) => [truthText([-2.2, 0.5], PROP_TEXT[target], 18)],
  hints: ({ target, seed }) => {
    const ex = ontoEx(seed);
    return [
      [tbox([-5, -2.4, 5, 2.4], [-2.2, 1.2], PROP_TEXT[target], true)],
      [ring(ONTO_EX.B[ex.unhit]!, 0.3), lbl([4.7, ONTO_EX.B[ex.unhit]![1] - 0.05], 'unhit: not onto', 'hint')],
      [ring(ONTO_EX.B[ex.shared]!, 0.3), lbl([4.7, ONTO_EX.B[ex.shared]![1] - 0.05], 'shared: not 1-1', 'hint')],
      ONTO_EX.B.map((b, j): El2 => note([b[0], b[1] - 0.38], String(ex.arrows.filter((x) => x[1] === j).length), 14)),
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 'neither', hint: () => [note([-2.2, -1.9], 'a right dot is missed')] },
    { test: (p, { order, target }) => order[p] !== target && order[p] !== 'neither', hint: ({ target }) => [note([-2.2, -1.9], target === 'both' ? 'needs both' : 'check each half')] },
  ],
});

const ontoSquare = defineProbe<{ c: number }, number>({
  id: 'algebra.onto-one-to-one/square-hits', concept: 'algebra.onto-one-to-one', pattern: 'count', prompt: 'How many inputs land on this output?', difficulty: 2,
  generate: (r) => ({ c: r.pick([-4, -1, 0, 1, 4, 9, 2, 4]) }),
  // Example arrows never start at ±√c (that would hand over half the answer).
  scene: ({ c }) => scene2([-5, -2.4, 10, 5.4],
    { k: 'numberline', from: -4, to: 4, step: 1, role: 'fixed' }, lbl([-4.9, 0.2], 'x', 'fixed'),
    { k: 'numberline', from: -4, to: 9, step: 1, y: 3.6, role: 'fixed' }, lbl([-4.9, 3.8], 'x²', 'fixed'),
    ...(c === 9 ? [0, 1, 2] : c === 1 ? [0, 2, 3] : [0, 1, 3]).map((x): El2 => ({ k: 'arrow', from: [x, 0.2], to: [x * x, 3.4], role: 'given', width: 1.5 })),
    { k: 'point', at: [c, 3.6], role: 'accent', size: 8 }, { k: 'text', at: [c, 4.55], text: `x² = ${c}`, role: 'accent', size: 18 }),
  widget: () => ({ k: 'count', max: 4, start: 3 }),
  truth: ({ c }) => (c > 0 ? 2 : c === 0 ? 1 : 0),
  reveal: ({ c }) => c < 0 ? [truthText([5, 1.6], 'none: x² ≥ 0')] : c === 0 ? [truthPoint([0, 0], '0')] :
    [truthPoint([Math.sqrt(c), 0], n(Math.sqrt(c))), truthPoint([-Math.sqrt(c), 0], n(-Math.sqrt(c))), truthArrow([-Math.sqrt(c), 0.2], [c, 3.4]), truthArrow([Math.sqrt(c), 0.2], [c, 3.4])],
  hints: ({ c }) => [
    [ring([c, 3.6])],
    [note([5, 1.8], 'negatives square too')],
    [c > 0 ? mark([Math.sqrt(c), 0], `${n(Math.sqrt(c))}² = ${c}`) : note([5, 1.0], 'x² is never < 0')],
    [c > 0 ? nudge([Math.sqrt(c), -0.9], [-Math.sqrt(c), -0.9], 'mirror?') : c === 0 ? mark([0, 0], '0² = 0') : note([6.5, 0.4], 'can any x work?')],
  ],
  misconceptions: [
    { test: (p, { c }) => c > 0 && p === 1, hint: ({ c }) => [mark([-Math.sqrt(c), 0], `(${n(-Math.sqrt(c))})² = ${c}`)] },
    { test: (p, { c }) => c < 0 && p > 0, hint: () => [note([-2.6, 1.8], 'no square is < 0')] },
    { test: (p, { c }) => c === 0 && p === 2, hint: () => [note([-2.6, 1.8], '−0 = 0')] },
  ],
});

// Many-to-one with whole numbers only: hours 0…35 wrap onto a 12-mark dial (h ↦ the remainder of h ÷ 12).
// (Angles wrapping onto a circle are trained where radians are known: rigid.so2/same-rotation.)
const DIAL: V2 = [17.5, 7.6], DR_ = 3.2;
const dialAt = (m: number): V2 => [DIAL[0] + DR_ * Math.sin((m * PI) / 6), DIAL[1] + DR_ * Math.cos((m * PI) / 6)];
const ontoClock = defineProbe<{ m: number; lo: number; hi: number }, number>({
  id: 'algebra.onto-one-to-one/clock-wrap', concept: 'algebra.onto-one-to-one', pattern: 'count', prompt: 'How many hours land on the marked spot?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const m = r.int(0, 11), lo = r.int(0, 14), hi = r.int(lo + 8, 35), cnt = range(lo, hi).filter((h) => h % 12 === m).length;
      if (cnt >= 1) return { m, lo, hi };
    }
  },
  scene: ({ m, lo, hi }) => {
    const ex = [1, 14, 28].filter((h) => h % 12 !== m).slice(0, 2);
    return scene2([-1.4, -2.2, 36.4, 11.6],
      { k: 'numberline', from: 0, to: 35, step: 1, role: 'fixed' },
      { k: 'segment', a: [lo, 0.45], b: [hi, 0.45], role: 'given', width: 4 }, { k: 'point', at: [lo, 0.45], role: 'given', size: 4 }, { k: 'point', at: [hi, 0.45], role: 'given', size: 4 },
      lbl([hi + 0.2, 0.7], 'hours', 'given'),
      { k: 'circle', c: DIAL, r: DR_, role: 'fixed' },
      ...range(0, 11).map((k): El2 => ({ k: 'text', at: [DIAL[0] + (DR_ + 0.8) * Math.sin((k * PI) / 6), DIAL[1] + (DR_ + 0.8) * Math.cos((k * PI) / 6)], text: String(k), size: 14, role: 'fixed' })),
      { k: 'dots', pts: range(0, 11).filter((k) => k !== m).map(dialAt), role: 'fixed', size: 3 },
      ...ex.map((h): El2 => ({ k: 'arrow', from: [h, 0.3], to: dialAt(h % 12), role: 'fixed', width: 1.2, dash: true })),
      { k: 'point', at: dialAt(m), role: 'accent', size: 8 },
      { k: 'text', at: [29.5, 9.5], text: '12 marks', size: 16 });
  },
  widget: () => ({ k: 'count', max: 6, start: 0 }),
  truth: ({ m, lo, hi }) => range(lo, hi).filter((h) => h % 12 === m).length,
  reveal: ({ m, lo, hi }) => {
    const hs = range(lo, hi).filter((h) => h % 12 === m);
    return [...hs.map((h): El2 => truthPoint([h, 0])), ...hs.map((h): El2 => ({ k: 'arrow', from: [h, 0.3], to: dialAt(m), role: 'truth', width: 1.8 })),
      truthText([29.5, 7.6], `${hs.length} inputs → 1`, 18)];
  },
  hints: ({ m, lo }) => {
    const first = range(lo, 35).find((h) => h % 12 === m)!;
    return [
      [ring(dialAt(m), 0.8)],
      [nudge([m, -1.1], [m + 12, -1.1], '+12: same spot')],
      [mark([first, 0])],
      [...hop(first, first + 12, 'hint', '+12', 1.6)],
    ];
  },
  misconceptions: [
    { test: (p) => p === 1, hint: () => [note([29.5, 5.6], 'it wraps round')] },
    { test: (p, { m, lo, hi }) => Math.abs(p - range(lo, hi).filter((h) => h % 12 === m).length) === 1, hint: () => [note([29.5, 4.6], 'check both ends')] },
  ],
});

// ═════════════ algebra.parametric-paths ═════════════
const parPlace = defineProbe<{ p: number; q: number; s: number; t0: number }, V2>({
  id: 'algebra.parametric-paths/place-at-t', concept: 'algebra.parametric-paths', pattern: 'place-point', prompt: 'Where is the point at this t?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const p = r.int(-3, 2), q = r.pick([1, 2, -1]), s = r.int(-3, 1), t0 = r.pick([0.5, 1, 1.5, 2, -1, -1.5]);
      const x = p + q * t0, y = t0 * t0 + s;
      if (Math.abs(x) <= 5.5 && Math.abs(y) <= 5.5 && !(x === 0 && y === 0) && x !== t0) return { p, q, s, t0 };
    }
  },
  scene: ({ p, q, s, t0 }) => plot(PV,
    { k: 'param', f: (t) => [p + q * t, t * t + s], from: -3, to: 3, role: 'fixed', dash: true, width: 1.5 },
    { k: 'point', at: [p, s], role: 'given', size: 6, label: 't = 0' },
    { k: 'text', at: [-3.6, 5.6], text: `x = ${lin(q, p, 't')}` }, { k: 'text', at: [-3.6, 4.6], text: `y = t²${s === 0 ? '' : sgn(s)}` },
    { k: 'text', at: [3.8, 5.6], text: `t = ${n(t0)}`, role: 'accent' }),
  widget: () => ({ k: 'point', start: [5.5, -5.5], snap: 0.25 }),
  truth: ({ p, q, s, t0 }) => [p + q * t0, t0 * t0 + s],
  reveal: ({ p, q, s, t0 }) => [{ k: 'param', f: (t) => [p + q * t, t * t + s], from: 0, to: t0, role: 'truth', width: 3 }, truthPoint([p + q * t0, t0 * t0 + s], `(${n(p + q * t0)}, ${n(t0 * t0 + s)})`)],
  hints: ({ p, q, s, t0 }) => [
    [ring([p, s])],
    [nudge([p, s], [p + q * 0.6 * Math.sign(t0), s + 0.4], t0 > 0 ? 't grows' : 't shrinks')],
    [mark([p + q * t0, 0], `x = ${n(p + q * t0)}`), seg([p + q * t0, -6.5], [p + q * t0, 6.5], 'hint', true)],
    [note([3.8, 4.6], `t² = ${n(t0 * t0)}`)],
  ],
  misconceptions: [
    { test: (pt, { p, q, s, t0 }) => pt[0] === t0 && pt[1] === t0 * t0 + s, hint: ({ p, q }) => [note([-3.6, 3.6], `x is ${lin(q, p, 't')}`)] },
    { test: (pt, { p, q, s, t0 }) => pt[0] === t0 * t0 + s && pt[1] === p + q * t0, hint: () => [note([-3.6, 3.6], 'x across, y up')] },
  ],
});

const parSketch = defineProbe<{ p: number; q: number; A: number; B: number; T: number }, number[]>({
  id: 'algebra.parametric-paths/sketch-path', concept: 'algebra.parametric-paths', pattern: 'sketch-curve', prompt: 'Sketch the path as t runs.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q = r.pick([1, 2]), T = q === 1 ? 4 : 3, p = r.int(-3, 6 - q * T - 3), A = r.pick([1, -1]), B = r.int(-3, 3);
      const ys = xsOf(0, T, 13).map((t) => A * (t - T / 2) ** 2 + B);
      if (ys.every((y) => Math.abs(y) <= 5.5) && p + q * T <= 5) return { p, q, A, B, T };
    }
  },
  scene: ({ p, q, A, B, T }) => {
    const yS = A === 1 ? `(t − ${n(T / 2)})²` : `−(t − ${n(T / 2)})²`;
    return plot(PV, { k: 'point', at: [p, A * (T / 2) ** 2 + B], role: 'accent', size: 7, label: 't = 0' },
      { k: 'text', at: [-3.4, 5.6], text: `x = ${lin(q, p, 't')}` }, { k: 'text', at: [-3.4, 4.6], text: `y = ${yS}${B === 0 ? '' : sgn(B)}` },
      { k: 'text', at: [3.6, 5.6], text: `0 ≤ t ≤ ${T}` },
      seg([p, -6.5], [p, 6.5], 'fixed', true, 1), seg([p + q * T, -6.5], [p + q * T, 6.5], 'fixed', true, 1));
  },
  widget: ({ p, q, T }) => ({ k: 'sketch', from: p, to: p + q * T, samples: 25, yMin: -6, yMax: 6 }),
  truth: ({ p, q, A, B, T }) => xsOf(p, p + q * T, 25).map((x) => { const t = (x - p) / q; return A * (t - T / 2) ** 2 + B; }),
  reveal: ({ p, q, A, B, T }) => [{ k: 'param', f: (t) => [p + q * t, A * (t - T / 2) ** 2 + B], from: 0, to: T, role: 'truth', width: 3 }],
  hints: ({ p, q, A, B, T }) => {
    const P = (t: number): V2 => [p + q * t, A * (t - T / 2) ** 2 + B];
    return [
      [ring(P(0))],
      [mark(P(1), 't = 1'), nudge(P(0), P(1))],
      [mark(P(2), 't = 2')],
      range(0, T).map((t) => mark(P(t))),
    ];
  },
  misconceptions: [{ test: (y, { p, q, A, B, T }) => rms(y, xsOf(p, p + q * T, 25).map((x) => { const t = (x - p) / q; return -A * (t - T / 2) ** 2 + B; })) < 1.2, hint: ({ A }) => [note([3.6, 4.6], A > 0 ? 'square ≥ 0: up' : '−square: down')] }],
});

interface Path { t: string; f: (t: number) => V2; from: number; to: number }
const PATHS: Path[] = [
  { t: '(t, t²)', f: (t) => [t, t * t], from: -1.7, to: 1.7 },
  { t: '(t², t)', f: (t) => [t * t, t], from: -1.7, to: 1.7 },
  { t: '(cos t, sin t)', f: (t) => [Math.cos(t), Math.sin(t)], from: 0, to: 2 * PI },
  { t: '(2 cos t, sin t)', f: (t) => [2 * Math.cos(t), Math.sin(t)], from: 0, to: 2 * PI },
  { t: '(t, −t)', f: (t) => [t, -t], from: -2.5, to: 2.5 },
  { t: '(t, 2 − t²)', f: (t) => [t, 2 - t * t], from: -2.2, to: 2.2 },
];
const parMatch = defineProbe<{ target: number; opts: number[]; answer: number }, number>({
  id: 'algebra.parametric-paths/match', concept: 'algebra.parametric-paths', pattern: 'pick-picture', prompt: 'Which picture is this path?', difficulty: 2,
  generate: (r) => {
    const target = r.int(0, PATHS.length - 1), others = r.shuffle(range(0, PATHS.length - 1).filter((k) => k !== target)).slice(0, 3);
    const { options, answer } = shuffled(r, target, others);
    return { target, opts: options, answer };
  },
  scene: ({ target }) => plot([-3, -3, 3, 3], { k: 'text', at: [-1, 2.5], text: `(x, y) = ${PATHS[target]!.t}` }),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((k) => { const P = PATHS[k]!; return scene2([-3, -3, 3, 3], ...thumb([-3, -3, 3, 3]), { k: 'param', f: P.f, from: P.from, to: P.to, role: 'given', width: 2.5 }); }) }),
  truth: ({ answer }) => answer,
  reveal: ({ target }) => { const P = PATHS[target]!; return [{ k: 'param', f: P.f, from: P.from, to: P.to, role: 'truth', width: 3 }]; },
  hints: ({ target }) => {
    const P = PATHS[target]!, ts = P.from === 0 ? [0, PI / 2, PI] : [0, 1, -1];
    return [
      [mark(P.f(ts[0]!), ts[0] === 0 ? 't = 0' : '')],
      [mark(P.f(ts[1]!), P.from === 0 ? 't = π/2' : 't = 1')],
      [mark(P.f(ts[2]!), P.from === 0 ? 't = π' : 't = −1')],
      [note([1.2, -2.5], 'join the dots')],
    ];
  },
  misconceptions: [{ test: (p, { opts, target }) => (PATHS[opts[p]!]!.t === '(t², t)' && PATHS[target]!.t === '(t, t²)') || (PATHS[opts[p]!]!.t === '(t, t²)' && PATHS[target]!.t === '(t², t)'), hint: () => [note([1.2, -1.8], 'first one is x')] }],
});

// ═════════════ algebra.cartesian-product ═════════════
// A few pairs of A × B are drawn at scattered places, plus one dot that is NOT a pair (one coordinate is outside
// its set): finding it means checking "first from A, second from B" for each dot, not spotting a hole in a grid.
const cpMissing = defineProbe<{ A: number[]; B: number[]; shown: V2[]; odd: V2 }, V2>({
  id: 'algebra.cartesian-product/missing-pair', concept: 'algebra.cartesian-product', pattern: 'place-point', prompt: 'Drag onto the dot not in A × B.', difficulty: 1,
  generate: (r) => {
    for (;;) {
      const A = distinct(r, 3, 1, 5).sort((a, b) => a - b), B = distinct(r, r.int(2, 3), 1, 4).sort((a, b) => a - b);
      const all = A.flatMap((a) => B.map((b): V2 => [a, b])), shown = r.shuffle(all).slice(0, r.int(3, Math.min(5, all.length - 1)));
      const notA = range(1, 5).filter((x) => !A.includes(x)), notB = range(1, 4).filter((y) => !B.includes(y));
      const odd: V2 = notB.length > 0 && (r() < 0.5 || notA.length === 0) ? [r.pick(A), r.pick(notB)] : [r.pick(notA), r.pick(B)];
      // the odd dot sits among the pairs (its column or row is used), never alone at the edge
      if (shown.some((p) => p[0] === odd[0] || p[1] === odd[1])) return { A, B, shown, odd };
    }
  },
  scene: ({ A, B, shown, odd }) => plot([-1.4, -1.4, 9.4, 5.4],
    ...A.map((a): El2 => ({ k: 'point', at: [a, 0], role: 'accent', size: 7 })), ...B.map((b): El2 => ({ k: 'point', at: [0, b], role: 'accent', size: 7 })),
    { k: 'dots', pts: [...shown, odd].sort((p, q) => p[0] - q[0] || p[1] - q[1]), role: 'given', size: 7 },
    { k: 'text', at: [3.2, 4.9], text: `A = {${A.join(', ')}}` }, { k: 'text', at: [-0.6, 4.9], text: `B = {${B.join(', ')}}`, role: 'accent' }),
  widget: () => ({ k: 'point', start: [7.5, 0.6], snap: 1 }),
  truth: ({ odd }) => odd,
  reveal: ({ A, B, odd }) => [{ k: 'dots', pts: A.flatMap((a) => B.map((b): V2 => [a, b])), role: 'truth', size: 4 }, { k: 'circle', c: odd, r: 0.35, role: 'truth' },
    truthText([7.4, 2.4], A.includes(odd[0]) ? `${odd[1]} ∉ B` : `${odd[0]} ∉ A`)],
  hints: ({ A, B, odd }) => [
    [...A.map((a) => ring([a, 0], 0.3)), ...B.map((b) => ring([0, b], 0.3))],
    [note([7.4, 3.6], '(a, b): a ∈ A, b ∈ B')],
    [...A.map((a) => seg([a, -1.4], [a, 4.55], 'hint', true, 1)), ...B.map((b) => seg([-1.4, b], [9.4, b], 'hint', true, 1))],
    [A.includes(odd[0]) ? mark([0, odd[1]], `${odd[1]} ∉ B`) : mark([odd[0], 0], `${odd[0]} ∉ A`)],
  ],
  misconceptions: [{ test: (p, { A, B }) => A.includes(p[0]) && B.includes(p[1]), hint: (_i, p) => [note([7.4, 1.4], p ? `(${p[0]}, ${p[1]}) is a pair` : 'that is a pair')] }],
});

type RectKind = 'right' | 'swap' | 'strip' | 'corners';
const cpRect = defineProbe<{ a: number; b: number; c: number; d: number; order: RectKind[] }, number>({
  id: 'algebra.cartesian-product/rectangle', concept: 'algebra.cartesian-product', pattern: 'pick-picture', prompt: 'Which picture shows the product region?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const [a, b] = distinct(r, 2, 0, 4).sort((x, y) => x - y), [c, d] = distinct(r, 2, 0, 4).sort((x, y) => x - y);
      if (a !== c || b !== d) return { a: a!, b: b!, c: c!, d: d!, order: r.shuffle(['right', 'swap', 'strip', 'corners'] as RectKind[]) };
    }
  },
  scene: ({ a, b, c, d }) => plot([-1, -1, 5.4, 5.4], { k: 'text', at: [2.2, 4.9], text: `[${a}, ${b}] × [${c}, ${d}]` }),
  widget: ({ a, b, c, d, order }) => {
    const V: View = [-0.8, -0.8, 5, 5];
    const pic = (k: RectKind): El2[] => k === 'right' ? [box(a, c, b, d, 'given', true)] : k === 'swap' ? [box(c, a, d, b, 'given', true)]
      : k === 'strip' ? [box(a, -0.8, b, 5, 'given', true)] : [{ k: 'dots', pts: [[a, c], [b, d]], role: 'given', size: 7 }];
    return { k: 'choice', options: order.map((k) => scene2(V, ...thumb(V), ...pic(k))) };
  },
  truth: ({ order }) => order.indexOf('right'),
  reveal: ({ a, b, c, d }) => [box(a, c, b, d, 'truth', true)],
  hints: ({ a, b, c, d }) => [
    [tbox([-1, -1, 5.4, 5.4], [2.2, 4.9], `[${a}, ${b}] × [${c}, ${d}]`, true)],
    [box(a, -1, b, 5.4, 'hint'), lbl([b + 0.1, -0.6], `x in [${a}, ${b}]`, 'hint')],
    [box(-1, c, 5.4, d, 'hint'), lbl([-0.9, d + 0.2], `y in [${c}, ${d}]`, 'hint')],
    [mark([a, c], `(${a}, ${c})`)],
  ],
  misconceptions: [
    { test: (p, { order }) => order[p] === 'swap', hint: () => [note([2.2, 3.9], 'first set: x')] },
    { test: (p, { order }) => order[p] === 'strip', hint: () => [note([2.2, 3.9], 'y is limited too')] },
    { test: (p, { order }) => order[p] === 'corners', hint: () => [note([2.2, 3.9], 'all pairs, filled')] },
  ],
});

const cpCount = defineProbe<{ m: number; k: number }, number>({
  id: 'algebra.cartesian-product/count-pairs', concept: 'algebra.cartesian-product', pattern: 'set-value', prompt: 'How many pairs are in A × B?', difficulty: 1,
  generate: (r) => ({ m: r.int(2, 6), k: r.int(2, 5) }),
  scene: ({ m, k }) => scene2([-1.6, -1.6, 7.4, 7.4], seg([0, 0], [m + 0.6, 0], 'fixed', false, 1.5), seg([0, 0], [0, k + 0.6], 'fixed', false, 1.5),
    { k: 'dots', pts: range(1, m).map((a): V2 => [a, 0]), role: 'given', size: 7 }, { k: 'dots', pts: range(1, k).map((b): V2 => [0, b]), role: 'accent', size: 7 },
    { k: 'text', at: [(m + 1) / 2, -0.9], text: `A: ${m}` }, { k: 'text', at: [-0.9, (k + 1) / 2], text: `B: ${k}`, role: 'accent' }),
  widget: () => ({ k: 'value', min: 0, max: 30, step: 1, display: 'slider', start: 0 }),
  truth: ({ m, k }) => m * k,
  reveal: ({ m, k }) => [{ k: 'dots', pts: range(1, m).flatMap((a) => range(1, k).map((b): V2 => [a, b])), role: 'truth', size: 6 }, truthText([(m + 1) / 2, k + 1.1], `${m} × ${k} = ${m * k}`)],
  hints: ({ m, k }) => [
    [ring([1, 0], 0.35)],
    [nudge([1, 0.3], [1, k], `${k} pairs each`)],
    [{ k: 'dots', pts: range(1, k).map((b): V2 => [1, b]), role: 'hint', size: 6 }],
    [note([(m + 1) / 2, k + 1.1], `${m} columns`)],
  ],
  misconceptions: [{ test: (p, { m, k }) => p === m + k, hint: ({ m, k }) => [note([(m + 1) / 2, k + 1.9], 'pairs, not dots')] }],
});

// ═════════════ algebra.polynomial-systems ═════════════
// Circle x² + y² = R and parabola y = s(x² − c), R = c + t(1 + t): putting x² = sy + c into the circle leaves
// y² + sy − t(1 + t) = 0, so the crossings sit at heights y = st and y = −s(1 + t) (where sy + c > 0).
const PSV: View = [-5.5, -5.5, 5.5, 5.5];
const psHeights = (c: number, t: number, s: 1 | -1) => [s * t, -s * (1 + t)].filter((y) => s * y + c >= 1).sort((a, b) => a - b);
const psCross = defineProbe<{ c: number; t: number; s: 1 | -1; up: boolean }, V2>({
  id: 'algebra.polynomial-systems/circle-parabola', concept: 'algebra.polynomial-systems', pattern: 'place-point', prompt: 'Place the right-hand common point.', difficulty: 2,
  promptFor: ({ c, t, s, up }) => (psHeights(c, t, s).length > 1 ? (up ? 'Place the upper right common point.' : 'Place the lower right common point.') : 'Place the right-hand common point.'),
  generate: (r) => {
    for (;;) {
      const c = r.int(2, 7), t = r.int(1, 3), s = r.sign() as 1 | -1, up = r() < 0.5, ys = psHeights(c, t, s);
      if (c + t * (1 + t) <= 25 && ys.length > 0) return { c, t, s, up: ys.length > 1 ? up : s * ys[0]! > 0 };
    }
  },
  scene: ({ c, t, s }) => {
    const R = c + t * (1 + t);
    return plot(PSV, { k: 'circle', c: [0, 0], r: Math.sqrt(R), role: 'given' }, clipCurve((x) => s * (x * x - c), -5.5, 5.5, -5.5, 5.5, 'accent'),
      { k: 'text', at: [-3.3, s > 0 ? -4.9 : 4.9], text: `x² + y² = ${R}` }, { k: 'text', at: [3.3, s > 0 ? -4.9 : 4.9], text: s > 0 ? `y = x² − ${c}` : `y = ${c} − x²`, role: 'accent' });
  },
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.05 }),
  tolerance: 0.15,
  truth: ({ c, t, s, up }) => { const ys = psHeights(c, t, s), y = ys.length > 1 ? (up ? ys[1]! : ys[0]!) : ys[0]!; return [Math.sqrt(s * y + c), y]; },
  reveal: ({ c, t, s, up }) => {
    const ys = psHeights(c, t, s), y = ys.length > 1 ? (up ? ys[1]! : ys[0]!) : ys[0]!, x = Math.sqrt(s * y + c);
    return [...ys.map((h): El2 => seg([-5.5, h], [5.5, h], 'truth', true, 1.5)),
      ...ys.flatMap((h) => [truthPoint([Math.sqrt(s * h + c), h]), truthPoint([-Math.sqrt(s * h + c), h])]),
      truthPoint([x, y], `(√${s * y + c}, ${n(y)})`)];
  },
  hints: ({ c, t, s }) => {
    const ys = psHeights(c, t, s), side = s > 0 ? 3.6 : -3.6;
    return [
      [tbox(PSV, [3.3, s > 0 ? -4.9 : 4.9], s > 0 ? `y = x² − ${c}` : `y = ${c} − x²`)],
      [note([-3.3, side], s > 0 ? `x² = y + ${c}` : `x² = ${c} − y`)],
      [note([-3.3, side + (s > 0 ? -0.9 : 0.9)], `y² ${s > 0 ? '+' : '−'} y − ${t * (1 + t)} = 0`)],
      ys.map((h): El2 => seg([-5.5, h], [5.5, h], 'hint', true, 1.5)),
    ];
  },
  misconceptions: [
    { test: (p) => p[0] < 0, hint: () => [note([2.5, 0.5], 'right side: x > 0')] },
    { test: (p, { c, t, s, up }) => { const ys = psHeights(c, t, s); return ys.length > 1 && Math.abs(p[1] - (up ? ys[0]! : ys[1]!)) < 0.3; }, hint: ({ up }) => [note([2.5, 0.5], up ? 'the upper one' : 'the lower one')] },
  ],
});

const psSub = defineProbe<{ x1: number; x2: number }, number>({
  id: 'algebra.polynomial-systems/substitute', concept: 'algebra.polynomial-systems', pattern: 'place-point', prompt: 'Mark the positive x that solves both.', difficulty: 3,
  generate: (r) => { for (;;) { const x1 = r.int(1, 4), x2 = -r.int(1, 4), m = -(x1 + x2); if (m * m - 2 * x1 * x2 <= 25) return { x1, x2 }; } },
  scene: ({ x1, x2 }) => { const m = -(x1 + x2), R = m * m - 2 * x1 * x2; return plot([-5.5, -5.5, 5.5, 5.5], { k: 'circle', c: [0, 0], r: Math.sqrt(R), role: 'given' },
    { k: 'text', at: [-3.4, 4.9], text: `x² + y² = ${R}` }, { k: 'text', at: [3.4, 4.9], text: `y = ${lin(1, m)}`, role: 'accent' }); },
  widget: () => ({ k: 'value', min: -5, max: 5, step: 0.5, start: 0, display: 'numberline' }),
  truth: ({ x1, x2 }) => { const m = -(x1 + x2), R = m * m - 2 * x1 * x2; return (-2 * m + Math.sqrt(4 * m * m - 8 * (m * m - R))) / 4; },
  // Why: the roots of the one-unknown equation are exactly the x of the two crossings.
  reveal: ({ x1, x2 }) => {
    const m = -(x1 + x2);
    return [clipCurve((x) => x + m, -5.5, 5.5, -5.5, 5.5, 'truth'),
      ...[x1, x2].flatMap((x): El2[] => [truthPoint([x, x + m]), seg([x, x + m], [x, 0], 'truth', true)]),
      truthPoint([x2, 0], n(x2)), truthPoint([x1, 0], `x = ${x1}`), truthText([0, -4.9], `2(x − ${x1})(x + ${-x2}) = 0`, 18)];
  },
  hints: ({ x1, x2 }) => {
    const m = -(x1 + x2), R = m * m - 2 * x1 * x2;
    return [
      [tbox([-5.5, -5.5, 5.5, 5.5], [3.4, 4.9], `y = ${lin(1, m)}`)],
      [note([0, 3.9], `x² + (${lin(1, m)})² = ${R}`)],
      [offBrk(-5, 5, x1, 2, x1 - x2)],
      [note([0, -4.9], `2x²${m === 0 ? '' : ` ${m > 0 ? '+' : '−'} ${Math.abs(2 * m)}x`} − ${Math.abs(m * m - R)} = 0`)],
    ];
  },
  misconceptions: [
    { test: (p, { x2 }) => p === x2, hint: () => [note([-3.4, 3.0], 'the positive one')] },
    { test: (p, { x1, x2 }) => p === -x2 && -x2 !== x1, hint: () => [note([-3.4, 3.0], 'x, not y')] },
  ],
});

// At most m·n common points: a degree-d graph against a sliding line, a line against a circle, a parabola against a circle.
type MCKind = 'poly' | 'circLine' | 'circPar';
const MCV: View = [-4.5, -4.5, 4.5, 4.5];
const mcPoly = (roots: readonly number[]) => {
  const raw = (x: number) => roots.reduce((p, r) => p * (x - r), 1), M = Math.max(...xsOf(roots[0]!, roots[roots.length - 1]!, 120).map((x) => Math.abs(raw(x)))) || 1;
  return (x: number) => (2.2 * raw(x)) / M;
};
const psMax = defineProbe<{ kind: MCKind; roots: number[]; R: number }, number>({
  id: 'algebra.polynomial-systems/max-common', concept: 'algebra.polynomial-systems', pattern: 'count', prompt: 'At most how many common points?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick(['poly', 'poly', 'poly', 'circLine', 'circPar'] as MCKind[]);
    if (kind !== 'poly') return { kind, roots: [], R: r.pick([5, 13]) };
    const cnt = r.int(2, 5);
    for (;;) {
      const roots = distinct(r, cnt, -6, 6).map((x) => x / 2).sort((a, b) => a - b);
      if (roots[roots.length - 1]! - roots[0]! >= 2.5 && roots.every((x, j) => j === 0 || x - roots[j - 1]! >= 0.9)) return { kind, roots, R: 0 };
    }
  },
  scene: ({ kind, roots, R }) => {
    const lab = (t1: string, t2: string): El2[] => [{ k: 'text', at: [-2.4, 4.0], text: t1, size: 17 }, { k: 'text', at: [2.4, 4.0], text: t2, role: 'accent', size: 17 }];
    if (kind === 'poly') {
      const f = mcPoly(roots);
      return scene2(MCV, { k: 'grid', step: 1, role: 'fixed' }, clipCurve(f, -4.5, 4.5, -4.5, 4.5, 'given'), clipCurve(() => (roots.length % 2 ? 3.3 : -3.3), -4.5, 4.5, -4.5, 4.5, 'accent'),
        ...lab(`degree ${roots.length}`, 'line: degree 1'), { k: 'text', at: [0, 4.0], text: 'curves can move', size: 14 });
    }
    const c = R === 5 ? 3 : 7;
    return scene2(MCV, { k: 'grid', step: 1, role: 'fixed' }, { k: 'circle', c: [0, 0], r: Math.sqrt(R), role: 'given' },
      kind === 'circLine' ? clipCurve(() => Math.sqrt(R) + 0.6, -4.5, 4.5, -4.5, 4.5, 'accent') : clipCurve((x) => x * x - c + (R === 5 ? 2.6 : 5), -4.5, 4.5, -4.5, 4.5, 'accent'),
      ...lab(`x² + y² = ${R}`, kind === 'circLine' ? 'line: degree 1' : 'parabola: degree 2'), { k: 'text', at: [0, 4.0], text: 'curves can move', size: 14 });
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ kind, roots }) => (kind === 'poly' ? roots.length : kind === 'circLine' ? 2 : 4),
  reveal: ({ kind, roots, R }) => {
    if (kind === 'poly') return [clipCurve(() => 0, -4.5, 4.5, -4.5, 4.5, 'truth'), ...roots.map((x) => truthPoint([x, 0])), truthText([0, -4.0], `${roots.length} × 1 = ${roots.length}`)];
    if (kind === 'circLine') return [clipCurve(() => 0.5, -4.5, 4.5, -4.5, 4.5, 'truth'), truthPoint([Math.sqrt(R - 0.25), 0.5]), truthPoint([-Math.sqrt(R - 0.25), 0.5]), truthText([0, -4.0], '2 × 1 = 2')];
    const c = R === 5 ? 3 : 7, P = R === 5 ? [[2, 1], [1, -2]] : [[3, 2], [2, -3]];
    return [clipCurve((x) => x * x - c, -4.5, 4.5, -4.5, 4.5, 'truth'), ...P.flatMap(([x, y]): El2[] => [truthPoint([x!, y!]), truthPoint([-x!, y!])]), truthText([0, -4.0], '2 × 2 = 4')];
  },
  hints: ({ kind, roots, R }) => {
    // H3: slide until the curves just touch (one fewer crossing than the most): the largest arch's top, the circle's top, the circle's bottom.
    const big = kind === 'poly' ? archPeaks(roots).reduce((p, q) => (q.h > p.h ? q : p)) : null;
    const yTouch = big ? (2.2 * Math.sign(big.raw)) : 0, lineY = roots.length % 2 ? 3.3 : -3.3;
    return [
      [ring([-2.4, 4.0], 0.6), ring([2.4, 4.0], 0.6)],
      [kind === 'circPar' ? nudge([0, 2.2], [0, 0.6], 'lower it') : kind === 'poly' ? nudge([3.6, lineY], [3.6, lineY * 0.45], 'slide it') : nudge([3.6, Math.sqrt(R) + 0.6], [3.6, 1.4], 'slide it')],
      [kind === 'poly' ? clipCurve(() => yTouch, -4.5, 4.5, -4.5, 4.5, 'hint')
        : kind === 'circLine' ? clipCurve(() => Math.sqrt(R), -4.5, 4.5, -4.5, 4.5, 'hint') : clipCurve((x) => x * x - Math.sqrt(R), -4.5, 4.5, -4.5, 4.5, 'hint')],
      [note([0, -4.0], kind === 'poly' ? `p(x) = c: degree ${roots.length}` : kind === 'circLine' ? 'degree 2 × 1' : 'degree 2 × 2')],
    ];
  },
  misconceptions: [
    { test: (p, { kind, roots }) => p === (kind === 'poly' ? roots.length + 1 : 3) && kind !== 'circPar', hint: () => [note([0, 3.2], 'multiply the degrees')] },
    { test: (p, { kind, roots }) => p <= 2 && (kind === 'poly' ? roots.length : kind === 'circLine' ? 2 : 4) > 2, hint: () => [note([0, 3.2], 'move a curve: more?')] },
  ],
});

// ═════════════ algebra.half-plane ═════════════
type HPKind = 'right' | 'wrongSide' | 'flipA' | 'flipB';
const HV: View = [-4, -4, 4, 4];
/** Rough world box of a centred note: [x0, y0, x1, y1]. `k` is world units per 54 px of stage (1 for a 9-unit-tall choice stage). */
type Bx = [number, number, number, number];
type Ln = [number, number, number];
const noteBox = (at: V2, text: string, size = 16, k = 1): Bx => { const w = [...text].length * 0.08 * k * (size / 16), h = 0.17 * k * (size / 16); return [at[0] - w, at[1] - h, at[0] + w, at[1] + h]; };
const boxesMeet = (p: Bx, q: Bx) => p[0] < q[2] && q[0] < p[2] && p[1] < q[3] && q[1] < p[3];
const lineMisses = ([a, b, c]: Ln, q: Bx, m = 0.12) => { const s = ([[q[0], q[1]], [q[2], q[1]], [q[0], q[3]], [q[2], q[3]]] as V2[]).map((p) => (a * p[0] + b * p[1] - c) / Math.hypot(a, b)); return s.every((v) => v > m) || s.every((v) => v < -m); };
const tickLabelHit = (q: Bx, k = 1) => [-4, -3, -2, -1, 1, 2, 3, 4].some((t) => boxesMeet(q, [t - 0.2 * k, -0.55 * k, t + 0.2 * k, -0.15 * k]) || boxesMeet(q, [0.05 * k, t + 0.05 * k, 0.55 * k, t + 0.45 * k]));
const segHitsBox = (A: V2, B: V2, q: Bx) => Array.from({ length: 21 }, (_, t) => t / 20).some((t) => { const x = A[0] + (B[0] - A[0]) * t, y = A[1] + (B[1] - A[1]) * t; return x > q[0] && x < q[2] && y > q[1] && y < q[3]; });
/** The first spot whose note clears the lines, the tick labels, the view (|y| < lim), the boxes in use and the segments `avoid`. */
function clearSpot(cands: V2[], text: string, lines: Ln[], used: Bx[], o: { avoid?: [V2, V2][]; size?: number; k?: number; lim?: number } = {}): V2 {
  const { avoid = [], size = 16, k = 1, lim = 4.4 } = o;
  const ok = (p: V2) => { const q = noteBox(p, text, size, k); return q[1] > -lim && q[3] < lim && Math.abs(p[0]) < lim + 1 && lines.every((L) => lineMisses(L, q)) && !tickLabelHit(q, k) && !used.some((u) => boxesMeet(u, q)) && !avoid.some(([A, B]) => segHitsBox(A, B, q)); };
  return cands.find(ok) ?? cands[0]!;
}
/** Where pick-side talks: [misconception note, H3 check], in the first bottom corner the boundary leaves clear. */
const hpTalk = (a: number, b: number, c: number): [V2, V2] => {
  const side = ([2.4, -2.4, 0] as number[]).find((x) => lineMisses([a, b, c], noteBox([x, -3.2], 'check the line’s tilt')) && lineMisses([a, b, c], noteBox([x, -3.9], '−10 > −10? yes'))) ?? 2.4;
  return [[side, -3.2], [side, -3.9]];
};
const hpPick = defineProbe<{ a: number; b: number; c: number; op: '>' | '<'; order: HPKind[] }, number>({
  id: 'algebra.half-plane/pick-side', concept: 'algebra.half-plane', pattern: 'pick-picture', prompt: 'Which picture shades where it holds?', difficulty: 2,
  generate: (r) => ({ a: r.pick([1, 2, -1, -2]), b: r.pick([1, -1]), c: r.int(-2, 2), op: r.pick(['>', '<'] as const), order: r.shuffle(['right', 'wrongSide', 'flipA', 'flipB'] as HPKind[]) }),
  scene: ({ a, b, c, op }) => plot([-4.5, -4.5, 4.5, 4.5], { k: 'text', at: [-1.8, 3.9], text: `${lin(a, 0)}${b > 0 ? ' + y' : ' − y'} ${op} ${n(c)}` }),
  widget: ({ a, b, c, op, order }) => {
    const s = op === '>' ? 1 : -1;
    const pic = (k: HPKind): El2[] => {
      const [aa, sg] = k === 'right' ? [a, s] : k === 'wrongSide' ? [a, -s] : k === 'flipA' ? [-a, s] : [-a, -s];
      const [P, Q] = lineIn(aa, b, c, HV);
      return [{ k: 'polyline', pts: halfBox(sg * aa, sg * b, sg * c, HV), closed: true, fill: true, role: 'accent', width: 0.5 }, seg(P, Q, 'given', false, 2.5)];
    };
    return { k: 'choice', options: order.map((k) => scene2(HV, ...thumb(HV), ...pic(k))) };
  },
  truth: ({ order }) => order.indexOf('right'),
  reveal: ({ a, b, c, op }) => { const s = op === '>' ? 1 : -1, [P, Q] = lineIn(a, b, c, [-4.5, -4.5, 4.5, 4.5]); return [{ k: 'polyline', pts: halfBox(s * a, s * b, s * c, [-4.5, -4.5, 4.5, 4.5]), closed: true, fill: true, role: 'truth' }, seg(P, Q, 'truth', false, 2.5)]; },
  hints: ({ a, b, c, op }) => {
    const [P, Q] = lineIn(a, b, c, [-4.5, -4.5, 4.5, 4.5]);
    const tp: V2 = ([[0, 0], [1, 0], [0, 1], [2, 2]] as V2[]).find((p) => a * p[0] + b * p[1] !== c)!;
    const v = a * tp[0] + b * tp[1], ok = op === '>' ? v > c : v < c;
    // H4 arrow from the test point well into the true side (unit normal toward where it holds), label beyond its tip.
    const nn = Math.hypot(a, b), s = op === '>' ? 1 : -1, u: V2 = [(s * a) / nn, (s * b) / nn], dist = Math.abs(v - c) / nn;
    const go = ok ? 1.2 : dist + 1.2, T: V2 = [clamp(tp[0] + u[0] * go, -3.8, 3.8), clamp(tp[1] + u[1] * go, -3.8, 3.8)];
    // Every note picks the first spot that keeps clear of the boundary, the tick labels and the notes before it.
    const scene: Bx = noteBox([-1.8, 3.9], 'x x x x x x x', 18), talk = hpTalk(a, b, c);
    const used: Bx[] = [scene, noteBox(talk[0], 'check the line’s tilt'), noteBox(talk[1], '−10 > −10? yes')];
    const Lx = (c + 2.2 * b) / a; // where the boundary crosses y = −2.2: its label sits beside it there
    const bAt = clearSpot([[Lx + (Lx > 2 ? -1.05 : 1.05), -2.2], [Lx + (Lx > 2 ? 1.05 : -1.05), -2.2], [(c - 1.6 * b) / a + 1.05, 1.6], [(c - 1.6 * b) / a - 1.05, 1.6]], 'boundary', [[a, b, c]], used);
    used.push(noteBox(bAt, 'boundary'));
    const tText = `test (${tp[0]}, ${tp[1]})`;
    const tAt = clearSpot([[tp[0] + 0.85, tp[1] + 0.32], [tp[0] - 0.85, tp[1] + 0.32], [tp[0] - 0.85, tp[1] - 0.75], [tp[0] + 0.85, tp[1] - 0.75], [tp[0] + 1.45, tp[1] - 0.75], [tp[0] + 1.45, tp[1] + 0.32], [tp[0] - 1.45, tp[1] + 0.32]], tText, [[a, b, c]], used, { avoid: [[tp, T]], size: 14 });
    used.push(noteBox(tAt, tText, 14));
    const sAt = clearSpot([0, 0.45, -0.45, 0.9, -0.9].flatMap((dy) => [0.75, 1.3].map((g): V2 => [clamp(T[0] + u[0] * g, -3.2, 3.2), clamp(T[1] + u[1] * g + dy, -4.0, 4.0)])), 'shade this side', [[a, b, c]], used, { avoid: [[tp, T]] });
    return [
      [seg(P, Q, 'hint', true), note(bAt, 'boundary')],
      [mark(tp), note(tAt, tText, 14)],
      [note(talk[1], `${n(v)} ${op} ${n(c)}? ${ok ? 'yes' : 'no'}`)],
      [nudge(tp, T), note(sAt, 'shade this side')],
    ];
  },
  misconceptions: [
    { test: (p, { order }) => order[p] === 'wrongSide', hint: ({ a, b, c }) => [note(hpTalk(a, b, c)[0], 'test a point')] },
    { test: (p, { order }) => order[p] === 'flipA' || order[p] === 'flipB', hint: ({ a, b, c }) => [note(hpTalk(a, b, c)[0], 'check the line’s tilt')] },
  ],
});

/** Three constraints a·x + b·y ≥ c (stored with sign so ≥ always), and their display labels. */
interface Cons { a: number; b: number; c: number; t: string }
const holds = (k: Cons, p: V2) => k.a * p[0] + k.b * p[1] >= k.c - 1e-9;
function triangle(r: Rng): { cons: Cons[]; verts: V2[] } {
  const flip = r() < 0.5, L = r.int(3, 4);
  // p, q ≠ 0: no boundary may lie on a plot axis, where it would read as part of the axis
  if (!flip) {
    const p = r.int(-3, -1), q = r.int(-3, -1), s = p + q + L;
    return { cons: [{ a: 1, b: 0, c: p, t: `x ≥ ${n(p)}` }, { a: 0, b: 1, c: q, t: `y ≥ ${n(q)}` }, { a: -1, b: -1, c: -s, t: `x + y ≤ ${n(s)}` }], verts: [[p, q], [p + L, q], [p, q + L]] };
  }
  const p = r.int(1, 3), q = r.int(1, 3), s = p + q - L;
  return { cons: [{ a: -1, b: 0, c: -p, t: `x ≤ ${n(p)}` }, { a: 0, b: -1, c: -q, t: `y ≤ ${n(q)}` }, { a: 1, b: 1, c: s, t: `x + y ≥ ${n(s)}` }], verts: [[p, q], [p - L, q], [p, q - L]] };
}
const centroid = (v: V2[]): V2 => [sum(v.map((p) => p[0])) / 3, sum(v.map((p) => p[1])) / 3];
const HP5: View = [-5, -5, 5, 5];
const consLines = (cons: Cons[], role: El2['role'] = 'given', labels = true): El2[] => cons.flatMap((k) => {
  const [P, Q] = lineIn(k.a, k.b, k.c, HP5), Pm: V2 = [P[0] * 0.92 + Q[0] * 0.08, P[1] * 0.92 + Q[1] * 0.08];
  return [seg(P, Q, role, false, 2.2), ...(labels ? [lbl(Pm, k.t, role)] : [])];
});
/** Boxes of the line labels consLines draws (left-anchored at Pm), at `k` world units per 54 px. */
const consLabelBoxes = (cons: Cons[], k: number): Bx[] => cons.map((c) => {
  const [P, Q] = lineIn(c.a, c.b, c.c, HP5), Pm: V2 = [P[0] * 0.92 + Q[0] * 0.08, P[1] * 0.92 + Q[1] * 0.08];
  return [Pm[0] + 0.1 * k, Pm[1] - 0.05 * k, Pm[0] + (0.15 + [...c.t].length * 0.11) * k, Pm[1] + 0.4 * k];
});
const hpRegion = defineProbe<{ cons: Cons[]; verts: V2[] }, V2>({
  id: 'algebra.half-plane/feasible-region', concept: 'algebra.half-plane', pattern: 'place-point', prompt: 'Drop the point where all three hold.', difficulty: 2,
  generate: (r) => triangle(r),
  scene: ({ cons }) => plot(HP5, ...consLines(cons)),
  widget: () => ({ k: 'point', start: [4.5, 4.5], snap: 0.25 }),
  truth: ({ verts }) => centroid(verts),
  judge: (p, { cons, verts }) => { const ok = cons.every((k) => holds(k, p)); return { ok, err: ok ? 0 : dist(p, centroid(verts)) }; },
  reveal: ({ verts }) => [{ k: 'polyline', pts: verts, closed: true, fill: true, role: 'truth' }],
  hints: ({ cons, verts }) => [
    cons.map((k) => { const [P, Q] = lineIn(k.a, k.b, k.c, HP5); return ring([P[0] * 0.92 + Q[0] * 0.08, P[1] * 0.92 + Q[1] * 0.08], 0.6); }),
    cons.map((k) => { const [P, Q] = lineIn(k.a, k.b, k.c, HP5), M: V2 = [(P[0] + Q[0]) / 2, (P[1] + Q[1]) / 2], nn = Math.hypot(k.a, k.b); return nudge(M, [M[0] + (k.a / nn) * 0.9, M[1] + (k.b / nn) * 0.9]); }),
    [{ k: 'polyline', pts: halfBox(cons[0]!.a, cons[0]!.b, cons[0]!.c - 1e-6, HP5), closed: true, fill: true, role: 'hint', opacity: 0.5 }],
    [mark(verts[0]!, 'corner')],
  ],
  misconceptions: [0, 1, 2].map((j) => ({
    test: (p: V2, { cons }: { cons: Cons[] }) => !holds(cons[j]!, p) && cons.every((k, i) => i === j || holds(k, p)),
    hint: ({ cons }: { cons: Cons[] }) => {
      const [P, Q] = lineIn(cons[j]!.a, cons[j]!.b, cons[j]!.c, HP5), t = `check ${cons[j]!.t}`;
      const at = clearSpot([[0, -4.4], [0, 4.4], [-2.6, -4.4], [2.6, -4.4], [-2.6, 4.4], [2.6, 4.4]], t, cons.map((k): Ln => [k.a, k.b, k.c]), consLabelBoxes(cons, 0.79), { k: 0.79, lim: 4.9 });
      return [seg(P, Q, 'hint', false, 4), note(at, t)];
    },
  })),
});

/** Flip layout: P inside the triangle (off the axes and their tick labels), the arrow end P2 just past line j, X where it crosses. */
const FK = 1.11; // world units per 54 px on the flip stage (10 units over a short choice stage)
function flipLay(cons: Cons[], verts: V2[], j: number) {
  const C = centroid(verts), k = cons[j]!, nn = Math.hypot(k.a, k.b), nu: V2 = [k.a / nn, k.b / nn];
  const inside = (p: V2) => cons.every((q) => (q.a * p[0] + q.b * p[1] - q.c) / Math.hypot(q.a, q.b) > 0.4);
  const P0 = ([[0, 0], [0.3, 0], [-0.3, 0], [0, 0.3], [0, -0.3], [0.3, 0.3], [-0.3, -0.3], [0.3, -0.3], [-0.3, 0.3]] as V2[])
    .map((d): V2 => [C[0] + d[0], C[1] + d[1]]).find((p) => inside(p) && Math.abs(p[0]) > 0.25 && Math.abs(p[1]) > 0.25) ?? C;
  const d = (k.a * P0[0] + k.b * P0[1] - k.c) / nn, X: V2 = [P0[0] - nu[0] * d, P0[1] - nu[1] * d], P2: V2 = [X[0] - nu[0] * 0.9, X[1] - nu[1] * 0.9];
  const lines = cons.map((q): Ln => [q.a, q.b, q.c]);
  const pBox: Bx = [P0[0] - 0.25, P0[1] - 0.25, P0[0] + 0.25, P0[1] + 0.25], xBox: Bx = [X[0] - 0.45, X[1] - 0.45, X[0] + 0.45, X[1] + 0.45];
  const corners: V2[] = [[2.5, 4.5], [-2.5, 4.5], [2.5, -4.5], [-2.5, -4.5], [2.5, 3.75], [-2.5, 3.75], [2.5, -3.75], [-2.5, -3.75]];
  const o = { k: FK, lim: 4.95, avoid: [[P0, P2]] as [V2, V2][] };
  const pAt = clearSpot(([[-0.38, 0.32], [0.38, 0.32], [-0.38, -0.32], [0.38, -0.32], [0, 0.42], [0, -0.42]] as V2[]).map((d): V2 => [P0[0] + d[0], P0[1] + d[1]]), 'P', lines, [], { ...o, size: 17 });
  const used: Bx[] = [pBox, xBox, noteBox(pAt, 'P', 17, FK)];
  const askAt = clearSpot(corners, 'which line crossed?', lines, used, o); used.push(noteBox(askAt, 'which line crossed?', 16, FK));
  const missAt = clearSpot(corners, 'one line crossed', lines, used, o); used.push(noteBox(missAt, 'one line crossed', 16, FK));
  const pr: V2 = [-nu[1], nu[0]];
  const failAt = clearSpot([1.7, 2.3, 2.9, 1.2, 3.5].flatMap((g) => [0, 0.8, -0.8, 1.6, -1.6, 2.4, -2.4].map((t): V2 => [X[0] - nu[0] * g + pr[0] * t, X[1] - nu[1] * g + pr[1] * t])), 'fails here', lines, used, o);
  used.push(noteBox(failAt, 'fails here', 16, FK));
  const [A, B] = lineIn(k.a, k.b, k.c, HP5);
  const nb = noteBox([0, 0], k.t, 15, FK), off = nb[2] * Math.abs(nu[0]) + nb[3] * Math.abs(nu[1]) + 0.25;
  const nameAt = clearSpot([0.7, 0.3, 0.85, 0.15, 0.5, 0.6, 0.4].flatMap((t) => [off, -off].map((g): V2 => [A[0] + (B[0] - A[0]) * t + nu[0] * g, A[1] + (B[1] - A[1]) * t + nu[1] * g])), k.t, lines, used, { ...o, size: 15 });
  return { P0, P2, X, pAt, askAt, missAt, failAt, nameAt };
}
const hpFlip = defineProbe<{ cons: Cons[]; verts: V2[]; j: number; order: number[] }, number>({
  id: 'algebra.half-plane/flip', concept: 'algebra.half-plane', pattern: 'pick-picture', prompt: 'Which inequality turns false?', difficulty: 3,
  generate: (r) => { const T = triangle(r); return { ...T, j: r.int(0, 2), order: r.shuffle([0, 1, 2]) }; },
  scene: ({ cons, verts, j }) => {
    const { P0, P2, pAt } = flipLay(cons, verts, j);
    return plot(HP5, ...consLines(cons, 'given', false), { k: 'point', at: P0, role: 'accent', size: 7 }, { k: 'text', at: pAt, text: 'P', role: 'accent', size: 17 }, { k: 'arrow', from: P0, to: P2, role: 'accent', width: 2.5 });
  },
  widget: ({ cons, order }) => ({ k: 'choice', options: order.map((i) => scene2([-3, -1.2, 3, 1.2], { k: 'text', at: [0, 0], text: cons[i]!.t })) }),
  truth: ({ j, order }) => order.indexOf(j),
  reveal: ({ cons, verts, j }) => { const [P, Q] = lineIn(cons[j]!.a, cons[j]!.b, cons[j]!.c, HP5); return [seg(P, Q, 'truth', false, 4), truthText(flipLay(cons, verts, j).nameAt, cons[j]!.t, 16)]; },
  hints: ({ cons, verts, j }) => {
    // H3 shades (unnamed) the side of the crossed line where its inequality fails; H4 names the line.
    const k = cons[j]!, L = flipLay(cons, verts, j), [P, Q] = lineIn(k.a, k.b, k.c, HP5);
    return [
      [ring(L.P0)],
      [ring(L.X, 0.4), note(L.askAt, 'which line crossed?')],
      [{ k: 'polyline', pts: halfBox(-k.a, -k.b, -k.c, HP5), closed: true, fill: true, role: 'hint', opacity: 0.35 }, note(L.failAt, 'fails here')],
      [seg(P, Q, 'hint', true), note(L.nameAt, k.t, 15)],
    ];
  },
  misconceptions: [{ test: (p, { j, order }) => order[p] !== j, hint: ({ cons, verts, j }) => [note(flipLay(cons, verts, j).missAt, 'one line crossed')] }],
});

// ═════════════ algebra.logarithm ═════════════
const logSketch = defineProbe<{ k: number }, number[]>({
  id: 'algebra.logarithm/reflect-sketch', concept: 'algebra.logarithm', pattern: 'sketch-curve', prompt: 'Sketch the mirror image across y = x.', difficulty: 3,
  generate: (r) => ({ k: r.pick([0, 0, 1, -1]) }),
  scene: ({ k }) => plot([-3.5, -3.5, 7, 7], seg([-3.5, -3.5], [7, 7], 'fixed', true), lbl([5.6, 6.2], 'y = x', 'fixed'),
    clipCurve((x) => Math.exp(x) + k, -3.5, Math.log(7 - k), -3.5, 7, 'given'), { k: 'text', at: [Math.log(5.5 - k) - 1.4, 5.5], text: `y = eˣ${k === 0 ? '' : sgn(k)}` }),
  widget: ({ k }) => ({ k: 'sketch', from: k + 0.2, to: 6.8, samples: 30, yMin: -3.5, yMax: 3 }),
  truth: ({ k }) => xsOf(k + 0.2, 6.8, 30).map((x) => Math.log(x - k)),
  // Why: each point (t, eᵗ + k) has its mirror (eᵗ + k, t) on the new curve, straight across y = x.
  reveal: ({ k }) => [curve((x) => Math.log(x - k), k + 0.03, 6.8, 'truth', k === 0 ? 'ln x' : `ln(x${sgn(-k)})`),
    ...[-1, 0, 1].flatMap((t): El2[] => [seg([t, Math.exp(t) + k], [Math.exp(t) + k, t], 'truth', true, 1.5), { k: 'point', at: [t, Math.exp(t) + k], role: 'truth', size: 4 }, { k: 'point', at: [Math.exp(t) + k, t], role: 'truth', size: 4 }])],
  hints: ({ k }) => [
    [ring([0, 1 + k])],
    [mark([1 + k, 0], `(${1 + k}, 0)`), nudge([0, 1 + k], [1 + k, 0])],
    [mark([Math.E + k, 1]), mark([Math.exp(-1) + k, -1])],
    [mark([Math.exp(2) + k > 6.8 ? 6.5 : Math.exp(2) + k, Math.log((Math.exp(2) + k > 6.8 ? 6.5 : Math.exp(2) + k) - k)]), seg([k, -3.5], [k, 3], 'hint', true), lbl([k + 0.1, -3.1], 'never reaches', 'hint')],
  ],
  misconceptions: [{ test: (p, { k }) => rms(p, xsOf(k + 0.2, 6.8, 30).map((x) => -Math.log(x - k))) < 0.8, hint: () => [note([2.5, -2.6], 'mirror in y = x')] }],
});

// Two kinds: ln(eᵃ · eᵇ) on an integer line, and ln(a·b) for plain numbers given ln a and ln b (the rule itself).
const LNV = [2, 3, 5, 0.5] as const;
const lnT = (x: number) => (x === 0.5 ? '½' : String(x));
const logProduct = defineProbe<{ gen: boolean; a: number; b: number }, number>({
  id: 'algebra.logarithm/product-sum', concept: 'algebra.logarithm', pattern: 'place-point', prompt: 'Where does ln of the product sit?', difficulty: 2,
  generate: (r) => {
    if (r() < 0.5) {
      for (;;) { const [a, b] = [r.pick(LNV), r.pick(LNV)]; const S = Math.log(a) + Math.log(b); if (!(a === 0.5 && b === 0.5) && Math.abs(Math.log(a) * Math.log(b) - S) > 0.15 && Math.abs(Math.log(a + b) - S) > 0.15 && S > 0.2) return { gen: true, a, b }; }
    }
    for (;;) { const a = r.int(1, 5), b = r.sign() * r.int(1, 4); if (a + b >= 1 && a + b <= 9 && a * b !== a + b) return { gen: false, a, b }; }
  },
  scene: ({ gen, a, b }) => gen
    ? scene2([-1.5, -2.2, 4.5, 2.8], { k: 'numberline', from: -1, to: 4, step: 0.1, role: 'fixed' },
      ...[...new Set([a, b])].sort((u, w) => u - w).flatMap((x, j): El2[] => [{ k: 'point', at: [Math.log(x), 0], role: 'accent', size: 6 }, { k: 'text', at: [Math.log(x), -0.7 - 0.45 * j], text: `ln ${lnT(x)} = ${n(Math.log(x))}`, role: 'accent', size: 15 }]),
      { k: 'text', at: [1.5, 2.2], text: `ln(${lnT(a)} · ${lnT(b)})` })
    : scene2([-3.8, -2.6, 10.8, 3.0], { k: 'numberline', from: -3, to: 10, step: 1, role: 'fixed' },
      ...range(-2, 9).map((k): El2 => ({ k: 'text', at: [k, -0.8], text: k === 0 ? '1' : k === 1 ? 'e' : `e${sup(k)}`, role: 'fixed', size: 14 })),
      { k: 'text', at: [-3.2, -0.8], text: 'ln of:', role: 'fixed', size: 14 },
      { k: 'text', at: [3.5, 2.2], text: `ln(e${sup(a)} · e${sup(b)})` }),
  widget: ({ gen }) => (gen ? { k: 'value', min: -1, max: 4, step: 0.01, start: 0, display: 'numberline' } : { k: 'value', min: -3, max: 10, step: 1, start: 0, display: 'numberline' }),
  judge: (p, { gen, a, b }) => { const t = gen ? Math.log(a) + Math.log(b) : a + b, e = Math.abs(p - t); return { ok: e <= (gen ? 0.05 : 0.5), err: e }; },
  truth: ({ gen, a, b }) => (gen ? Math.log(a) + Math.log(b) : a + b),
  // Why: the two logs laid end to end.
  reveal: ({ gen, a, b }) => gen
    ? [...hop(0, Math.log(a), 'truth', `ln ${lnT(a)}`, 0.5), ...hop(Math.log(a), Math.log(a) + Math.log(b), 'truth', `ln ${lnT(b)}`, 0.5),
      truthPoint([Math.log(a * b), 0]), truthText([clamp(Math.log(a * b), -0.4, 3.6), -1.8], `ln ${n(a * b)} = ${n(Math.log(a * b))}`, 16)]
    : [...hop(0, a, 'truth', `+${a}`), ...hop(a, a + b, 'truth', b > 0 ? `+${b}` : `−${-b}`), truthPoint([a + b, 0], n(a + b))],
  hints: ({ gen, a, b }) => gen
    ? [
      [ring([Math.log(a), 0], 0.15), ring([Math.log(b), 0], 0.15)],
      [note([1.5, 1.5], '× becomes +')],
      (() => { const [lo, hi] = offRange(-1, 4, Math.log(a) + Math.log(b), 0.3, a * 10 + b); return [bracket(lo, hi)]; })(),
      [...hop(0, Math.log(b), 'hint', undefined, 0.4), nudge([Math.log(b) / 2, 1.1], [Math.log(a) + Math.log(b) / 2, 1.1], `slide to ln ${lnT(a)}`)],
    ]
    : [
      [mark([a, 0], `ln e${sup(a)} = ${a}`)],
      [note([3.5, 1.2], '× becomes +')],
      [offBrk(-3, 10, a + b, 3, a * b)],
      [...hop(0, b, 'hint'), nudge([b / 2, -1.7], [a + b / 2, -1.7], `start at ${a}`)],
    ],
  misconceptions: [
    { test: (p, { gen, a, b }) => (gen ? Math.abs(p - Math.log(a) * Math.log(b)) < 0.05 : p === a * b), hint: ({ gen }) => [note(gen ? [3.2, 1.4] : [8.5, 1.4], 'ln: × becomes +')] },
    { test: (p, { gen, a, b }) => gen && Math.abs(p - Math.log(a + b)) < 0.05, hint: () => [note([3.2, 1.4], 'that is ln of a sum')] },
    { test: (p, { gen, a, b }) => !gen && p === a - b, hint: ({ b }) => [note([8.5, 1.4], b > 0 ? 'add, not subtract' : 'add a negative')] },
  ],
});

const logDomain = defineProbe<{ h: number; flip: boolean }, [number, number]>({
  id: 'algebra.logarithm/domain', concept: 'algebra.logarithm', pattern: 'mark-interval', prompt: 'Paint where ln is defined.', difficulty: 2,
  generate: (r) => ({ h: r.int(-3, 3), flip: r() < 0.35 }),
  scene: ({ h, flip }) => lineScene(-6, 6, { k: 'text', at: [0, 1.9], text: flip ? (h === 0 ? 'ln(−x)' : `ln(${n(h)} − x)`) : h === 0 ? 'ln x' : `ln(x${sgn(-h)})` }),
  widget: () => ({ k: 'interval', min: -6, max: 6, step: 1 }),
  truth: ({ h, flip }) => (flip ? [-6, h] : [h, 6]),
  reveal: ({ h, flip }) => [{ k: 'interval', a: flip ? -6 : h, b: flip ? h : 6, y: 0.7, role: 'truth', openA: !flip, openB: flip }, truthText([flip ? h - 2 : h + 2, 1.3], flip ? `x < ${n(h)}` : `x > ${n(h)}`)],
  hints: ({ h, flip }) => {
    const tp = flip ? h - 2 : h + 2;
    return [
      [tbox([-6.8, -2.2, 6.8, 2.6], [0, 1.9], 'ln(−3 − x)')],
      [note([0, 1.0], 'inside must be > 0')],
      [mark([h, 0], 'inside = 0')],
      [mark([tp, 0], `x = ${n(tp)}: ok`)],
    ];
  },
  misconceptions: [{ test: (p, { h, flip }) => (flip ? p[0] === h && p[1] === 6 : p[0] === -6 && p[1] === h), hint: ({ h, flip }) => [mark([flip ? h + 2 : h - 2, 0], 'inside < 0 here')] }],
});

void scramble;
export const probes = [
  varShift, varFollow, exprLine, exprSquare, exprBrackets, distArea, distExpand, distSigned, solveBalance, solveUndo, ineqPaint, ineqCount,
  sumStack, sumPick, setsDrop, setsCount, setsSubset, setsMeet, coordPlace, coordRead, fnMachine, fnPlot, fnOneOut, graphLine, graphAbs,
  slopeRise, slopeNext, linAt, linPick, sysCross, sysTowers, quadVertex, quadSketch, qfCount, qfRoot, qfDepth,
  polyPick, polyBends, compMachines, compNotation, invInput, invOrder, invMirror, incPick, incBetween, mapArrow, mapWhich,
  expBars, expSketch, eulerLimit, eulerCompound, seqLimit, seqSettles, seqNext, seriesStack, seriesZigzag, cxTimesI, cxPowers, cxProduct, cxConj, cxTimesConj,
  ontoPick, ontoSquare, ontoClock, parPlace, parSketch, parMatch, cpMissing, cpRect, cpCount, psCross, psSub, psMax,
  hpPick, hpRegion, hpFlip, logSketch, logProduct, logDomain,
];
