// Groups I: moves you can combine and undo. Everything is shown on a square (and a few dials):
// an asymmetric F inside the square makes every turn and flip visible, and combining moves is
// computed with real matrix products, so the pictures and the truths always agree.
import {
  defineProbe, scene2, ring, nudge, bracket, note, mark, truthPoint, truthText, shuffled, n, v2, DEG,
  type El2, type V2, type Role, type Scene2,
} from '../kit.ts';
import { mul, mulV, rot2, maxAbsDiff, angleDiff, chain, type Mat } from '@crucible/math';

// ───────────── small 2D helpers ─────────────
type Mx = number[][];
type P2 = readonly number[];
const add2 = (a: P2, b: P2): V2 => [a[0]! + b[0]!, a[1]! + b[1]!];
const sub2 = (a: P2, b: P2): V2 => [a[0]! - b[0]!, a[1]! - b[1]!];
const sc2 = (a: P2, s: number): V2 => [a[0]! * s, a[1]! * s];
const unit = (t: number): V2 => [Math.cos(t), Math.sin(t)];
const clean = (x: number) => (Math.abs(x - Math.round(x)) < 1e-9 ? Math.round(x) + 0 : x);
const ap = (A: Mat, p: P2): V2 => { const q = mulV(A, p); return [clean(q[0]!), clean(q[1]!)]; };
const near = (p: P2, q: P2, tol = 0.2) => Math.hypot(p[0]! - q[0]!, p[1]! - q[1]!) <= tol;
const same = (A: Mat, B: Mat) => maxAbsDiff(A, B) < 1e-9;
const seg = (a: P2, b: P2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a: v2(a), b: v2(b), role, width, dash });
const arr = (from: P2, to: P2, role: Role = 'given', label?: string, width = 2.5): El2 => ({ k: 'arrow', from: v2(from), to: v2(to), role, width, ...(label ? { label } : {}) });
const txt = (at: P2, text: string, role: Role = 'given', size = 18): El2 => ({ k: 'text', at: v2(at), text, role, size });
const dot = (at: P2, role: Role = 'given', label?: string, size = 7): El2 => ({ k: 'point', at: v2(at), role, size, ...(label ? { label } : {}) });
const mat = (at: P2, A: Mat, role: Role = 'given', cell = 30): El2 =>
  ({ k: 'matrix', at: v2(at), rows: A.map((r) => r.map((x) => n(clean(x)))), role, cell });
const sqr = (c: P2, s: number, role: Role = 'fixed', dash = false, width = 2, fill = false): El2 =>
  ({ k: 'polyline', pts: [add2(c, [-s, -s]), add2(c, [s, -s]), add2(c, [s, s]), add2(c, [-s, s])], closed: true, role, dash, width, fill });
/** An arc around c from angle a0 to a1 (radians) with an arrow head at a1. */
function turnArrow(c: P2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2[] {
  const sg = Math.sign(a1 - a0) || 1, back = a1 - sg * Math.min(0.25, Math.abs(a1 - a0) * 0.5);
  return [
    { k: 'arc', c: v2(c), r, a0, a1: back, role, ...(label ? { label } : {}) },
    arr(add2(c, sc2(unit(back), r)), add2(c, sc2(unit(a1), r)), role, undefined, 2.5),
  ];
}
const wedge = (c: P2, r: number, a0: number, a1: number): El2 => ({ k: 'arc', c: v2(c), r, a0, a1, wedge: true, role: 'hint' });
const gcd = (a: number, b: number): number => (b === 0 ? Math.abs(a) : gcd(b, a % b));
const L = (k: number) => String.fromCharCode(65 + k);
const plural = (k: number, one: string, many: string) => `${k} ${k === 1 ? one : many}`;
const sgnDeg = (d: number) => (Math.abs(d) === 180 ? '180°' : `${d > 0 ? '+' : d < 0 ? '−' : ''}${Math.abs(d)}°`);

// ───────────── the 8 moves of a square (as matrices) ─────────────
interface Move { M: Mx; kind: 'stay' | 'turn' | 'flip'; deg: number } // deg: turn angle, or mirror-line angle
const D4: Move[] = [
  { M: [[1, 0], [0, 1]], kind: 'stay', deg: 0 },
  { M: [[0, -1], [1, 0]], kind: 'turn', deg: 90 },
  { M: [[-1, 0], [0, -1]], kind: 'turn', deg: 180 },
  { M: [[0, 1], [-1, 0]], kind: 'turn', deg: -90 },
  { M: [[1, 0], [0, -1]], kind: 'flip', deg: 0 },
  { M: [[-1, 0], [0, 1]], kind: 'flip', deg: 90 },
  { M: [[0, 1], [1, 0]], kind: 'flip', deg: 45 },
  { M: [[0, -1], [-1, 0]], kind: 'flip', deg: 135 },
];
const E = 0, R1 = 1, R2 = 2, R3 = 3, FH = 4, FV = 5, FD = 6, FA = 7;
const idx = (M: Mat) => D4.findIndex((m) => same(m.M, M));
/** Move i first, then move j. */
const then = (i: number, j: number) => idx(mul(D4[j]!.M, D4[i]!.M));
const inverse = (i: number) => D4.findIndex((_, j) => then(i, j) === E);
const isTurn = (i: number) => D4[i]!.kind !== 'flip';
const FLIPSYM: Record<number, string> = { 0: '—', 90: '|', 45: '/', 135: '\\' };
const moveName = (i: number) => { const m = D4[i]!; return m.kind === 'stay' ? 'stay' : m.kind === 'turn' ? sgnDeg(m.deg) : `flip ${FLIPSYM[m.deg]}`; };
/** Closure of a set of moves under combining (the smallest group holding them). */
function closure(gen: readonly number[]): number[] {
  const s = new Set<number>([E, ...gen]);
  for (let grew = true; grew;) {
    grew = false;
    for (const a of [...s]) for (const b of [...s]) { const c = then(a, b); if (!s.has(c)) { s.add(c); grew = true; } }
  }
  return [...s].sort((a, b) => a - b);
}
/** A pair (a, b) in the set whose combination escapes it, or null when the set is closed. */
function escape(set: readonly number[]): [number, number, number] | null {
  for (const a of set) for (const b of set) { const c = then(a, b); if (!set.includes(c)) return [a, b, c]; }
  return null;
}
const isGroup = (set: readonly number[]) => set.includes(E) && escape(set) === null;

/** The letter F, centred in a square of half-size 1 — it has no symmetry, so every move shows. */
const FPTS: V2[] = [[-0.45, -0.7], [-0.15, -0.7], [-0.15, -0.05], [0.25, -0.05], [0.25, 0.22], [-0.15, 0.22], [-0.15, 0.4], [0.45, 0.4], [0.45, 0.7], [-0.45, 0.7]];
const FTIP: V2 = [0.45, 0.7];
const fShape = (M: Mat, c: P2, s: number, role: Role = 'given', fill = true, dash = false, width = 2): El2 =>
  ({ k: 'polyline', pts: FPTS.map((p) => add2(c, sc2(ap(M, p), s))), closed: true, fill, role, width, dash });
/** The square with the F after move M. */
const tile = (M: Mat, c: P2, s: number, role: Role = 'given'): El2[] => [sqr(c, s, 'fixed'), fShape(M, c, s, role)];
/** An icon for a move: a small square with its turn arrow or its mirror line. */
function moveIcon(i: number, c: P2, s: number, role: Role = 'accent', fs = 15): El2[] {
  const m = D4[i]!, box = sqr(c, s, role === 'hint' ? 'hint' : 'fixed', false, 1.5);
  if (m.kind === 'stay') return [box, txt(c, 'stay', role, fs)];
  if (m.kind === 'flip') { const u = unit(m.deg * DEG), Lh = s * (m.deg % 90 === 0 ? 1.15 : 1.5); return [box, seg(add2(c, sc2(u, -Lh)), add2(c, sc2(u, Lh)), role, 3, true)]; }
  const a0 = (90 - m.deg / 2) * DEG, a1 = a0 + m.deg * DEG;
  return [box, ...turnArrow(c, s * 0.72, a0, a1, role), txt(add2(c, [0, -s * 0.12]), sgnDeg(m.deg), role, fs)];
}
/** Faint lattice of segments over [-r, r]² (keeps legends outside the grid readable). */
function panelGrid(r: number): El2[] {
  const out: El2[] = [];
  for (let k = -r; k <= r; k++) {
    const op = k === 0 ? 0.75 : 0.25;
    out.push({ ...seg([k, -r], [k, r], 'fixed', 1), opacity: op }, { ...seg([-r, k], [r, k], 'fixed', 1), opacity: op });
  }
  return out;
}

// ═════════════ groups.group ═════════════
/** Two turns of a square in a row: where does corner A end up? */
const GC: V2 = [-1.6, 0], GS = 1.8;
const corner = (k: number, extra = 0): V2 => add2(GC, sc2(unit((45 + 90 * k + extra) * DEG), GS * Math.SQRT2));
const combineTurns = defineProbe<{ a: number; b: number; k: number }, V2>({
  id: 'groups.group/combine-turns', concept: 'groups.group', pattern: 'place-point', prompt: 'Both turns done: where is corner A?', difficulty: 1,
  generate: (r) => {
    let a: number, b: number;
    do { a = r.pick([90, -90, 180]); b = r.pick([90, -90, 180]); } while (((a + b) % 360 === 0) && r() < 0.7);
    return { a, b, k: r.int(0, 3) };
  },
  scene: ({ a, b, k }) => scene2([-5.2, -3.3, 6.6, 3.1],
    sqr(GC, GS, 'given', false, 2.5, true), dot(GC, 'fixed', undefined, 4),
    dot(corner(k), 'accent', 'A', 9),
    ...moveIcon(idx(rot2(a * DEG)), [2.6, 0.4], 0.95, 'accent', 16), txt([2.6, 1.85], '1st', 'given', 16),
    arr([3.75, 0.4], [4.35, 0.4], 'fixed'),
    ...moveIcon(idx(rot2(b * DEG)), [5.4, 0.4], 0.95, 'accent', 16), txt([5.4, 1.85], '2nd', 'given', 16)),
  widget: () => ({ k: 'point', start: GC, snap: 0.1 }),
  truth: ({ a, b, k }) => add2(GC, ap(mul(rot2(b * DEG), rot2(a * DEG)), sub2(corner(k), GC))),
  reveal: ({ a, b, k }) => {
    const t = add2(GC, ap(mul(rot2(b * DEG), rot2(a * DEG)), sub2(corner(k), GC))), a0 = 45 + 90 * k, net = ((a + b + 540) % 360) - 180;
    // both steps drawn one after the other (outer rings), the net turn inside the square only when it is not 0°
    return [
      ...turnArrow(GC, GS * 1.47, a0 * DEG, (a0 + a) * DEG, 'truth'), dot(corner(k, a), 'truth', undefined, 5),
      ...turnArrow(GC, GS * 1.66, (a0 + a) * DEG, (a0 + a + b) * DEG, 'truth'),
      ...(net !== 0 ? turnArrow(GC, GS * 0.55, a0 * DEG, (a0 + net) * DEG, 'truth') : []),
      truthPoint(t, 'A'), truthText([4.0, -1.55], `${sgnDeg(a)} then ${sgnDeg(b)}`, 17),
      truthText([4.0, -2.3], net === 0 ? '= 0°: stay' : `= ${sgnDeg(net)}`, 20),
    ];
  },
  hints: ({ a, b, k }) => {
    const t = add2(GC, ap(mul(rot2(b * DEG), rot2(a * DEG)), sub2(corner(k), GC)));
    const side = k % 2 === 0 ? 1 : -1, tk = Math.round((Math.atan2(t[1] - GC[1], t[0] - GC[0]) / DEG - 45) / 90);
    return [
      [ring(corner(k), 0.5)],
      [...turnArrow(GC, GS * 1.6, (45 + 90 * k) * DEG, (45 + 90 * k + Math.sign(a) * 40) * DEG, 'hint'), note([GC[0], -2.85], a > 0 ? '+ is ↺' : a === 180 ? 'half turn' : '− is ↻')],
      [seg(corner(tk), corner(tk + side), 'hint', 6)],
      [mark(corner(k, a), 'after 1st')],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, k }) => near(p, corner(k, a)) && (b % 360 !== 0), hint: ({ a, k }) => [mark(corner(k, a)), note([GC[0], 2.55], 'now the 2nd')] },
    { test: (p, { a, b, k }) => near(p, corner(k, -(a + b))) && ((2 * (a + b)) % 360 !== 0), hint: () => [note([GC[0], 2.55], '+ turns ↺')] },
    { test: (p, { a, b, k }) => near(p, corner(k)) && ((a + b) % 360 !== 0), hint: () => [note([GC[0], 2.55], 'A must move')] },
  ],
});

/** A square after one move: which move puts it back? */
const undoMove = defineProbe<{ m: number; opts: number[]; answer: number }, number>({
  id: 'groups.group/undo-move', concept: 'groups.group', pattern: 'pick-picture', prompt: 'Which move puts it back?', difficulty: 1,
  generate: (r) => {
    const m = r.pick([R1, R3, R2, FH, FV, FD, FA]), inv = inverse(m);
    const pref = [m !== inv ? m : -1, m !== R2 && inv !== R2 ? R2 : -1].filter((x) => x >= 0);
    const rest = r.shuffle([R1, R2, R3, FH, FV, FD, FA].filter((x) => x !== inv && !pref.includes(x)));
    const wrong = [...pref, ...rest].slice(0, 3);
    const { options, answer } = shuffled(r, inv, wrong);
    return { m, opts: options, answer };
  },
  scene: ({ m }) => scene2([-5.6, -2.7, 5.6, 2.5],
    ...tile(D4[E]!.M, [-3.6, 0], 1.4), txt([-3.6, 1.95], 'start', 'given', 16),
    arr([-1.95, 0], [-1.25, 0], 'fixed'), ...moveIcon(m, [0, 0], 0.8, 'accent', 15), arr([1.25, 0], [1.95, 0], 'fixed'),
    ...tile(D4[m]!.M, [3.6, 0], 1.4), txt([3.6, 1.95], 'now', 'given', 16)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((i) => scene2([-1.9, -1.4, 1.9, 1.4], ...moveIcon(i, [0, 0], 1.0, 'accent', 18))) }),
  truth: ({ answer }) => answer,
  reveal: ({ m }) => [fShape(D4[E]!.M, [3.6, 0], 1.4, 'truth', false, false, 3), truthText([0, -2.2], moveName(inverse(m)), 20)],
  hints: ({ m }) => {
    const tip = add2([3.6, 0], sc2(ap(D4[m]!.M, FTIP), 1.4)), home = add2([3.6, 0], sc2(FTIP, 1.4));
    return [
      [ring([3.6, 0], 1.75)],
      [nudge([2.2, -2.2], [-2.2, -2.2], 'back to start')],
      [note([0, 1.6], D4[inverse(m)]!.kind === 'flip' ? 'it is a flip' : 'it is a turn')],
      [mark(tip), { k: 'circle', c: home, r: 0.16, role: 'hint' }, arr(tip, home, 'hint', 'goes here', 2)],
    ];
  },
  misconceptions: [
    { test: (p, { m, opts }) => opts[p] === m && inverse(m) !== m, hint: () => [note([0, 1.6], 'that turns further')] },
    { test: (p, { m, opts }) => D4[m]!.kind === 'flip' && D4[opts[p]!]!.kind === 'turn', hint: () => [note([0, 1.6], 'flip undoes flip')] },
    { test: (p, { m, opts }) => D4[m]!.kind === 'turn' && D4[opts[p]!]!.kind === 'flip', hint: () => [note([0, 1.6], 'turn undoes turn')] },
  ],
});

/** Three moves in a row, bracketed two ways: (a then b) then c and a then (b then c). Which square do both rows end on? */
const TM_Y = 1.45, TM_G: V2 = [1.45, 0];
const tmRow = (y: number, ms: readonly number[], left: boolean): El2[] => {
  // left: "(a then b) then c" · right: "a then (b then c)"
  const xs = left ? [-4.75, -3.15, -1.3] : [-5.0, -3.1, -1.5], th = left ? [-3.95, -2.05] : [-4.2, -2.3], br = left ? [-5.3, -2.6] : [-3.65, -0.82];
  return [
    ...ms.flatMap((m, j) => moveIcon(m, [xs[j]!, y], 0.42, 'accent', 10)),
    ...th.map((x) => txt([x, y], 'then', 'fixed', 12)),
    txt([br[0]!, y], '(', 'given', 38), txt([br[1]!, y], ')', 'given', 38),
  ];
};
const threeMoves = defineProbe<{ ms: number[]; opts: number[]; answer: number }, number>({
  id: 'groups.group/three-moves', concept: 'groups.group', pattern: 'pick-picture', prompt: 'Which square do both rows end on?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const ms = [r.pick([R1, R2, R3, FH, FV, FD, FA]), r.pick([R1, R3, FH, FV, FD, FA]), r.pick([R1, R2, R3, FH, FV, FD, FA])];
      if (r() < 0.3) ms[r.int(0, 2)] = E;
      const [a, b, c] = ms as [number, number, number], t = then(then(a, b), c);
      if (t === E && r() < 0.6) continue;
      const cand = [then(a, b), then(then(c, b), a), then(then(b, a), c), then(b, c), then(a, c)];
      const wrong = [...new Set(cand.filter((x) => x !== t))];
      for (const x of r.shuffle([E, R1, R2, R3, FH, FV, FD, FA])) if (wrong.length < 3 && x !== t && !wrong.includes(x)) wrong.push(x);
      const { options, answer } = shuffled(r, t, wrong.slice(0, 3));
      return { ms, opts: options, answer };
    }
  },
  scene: ({ ms }) => scene2([-6.9, -2.9, 6.6, 2.9],
    ...tile(D4[E]!.M, [-6.15, 0], 0.55), txt([-6.15, 0.9], 'start', 'given', 13),
    arr([-5.95, 0.65], [-5.55, TM_Y - 0.5], 'fixed'), arr([-5.95, -0.65], [-5.55, -TM_Y + 0.5], 'fixed'),
    ...tmRow(TM_Y, ms, true), ...tmRow(-TM_Y, ms, false),
    arr([0.05, TM_Y], [0.55, TM_Y], 'fixed'), arr([0.05, -TM_Y], [0.55, -TM_Y], 'fixed'),
    sqr([TM_G[0], TM_Y], 0.72, 'ghost', true, 2), txt([2.5, TM_Y], '?', 'ghost', 26),
    sqr([TM_G[0], -TM_Y], 0.72, 'ghost', true, 2), txt([2.5, -TM_Y], '?', 'ghost', 26)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((i) => scene2([-1.5, -1.3, 1.5, 1.3], ...tile(D4[i]!.M, [0, 0], 1))) }),
  truth: ({ answer }) => answer,
  reveal: ({ ms }) => {
    const [a, b, c] = ms as [number, number, number], t = then(then(a, b), c);
    return [
      fShape(D4[t]!.M, [TM_G[0], TM_Y], 0.72, 'truth', true, false, 2.5), fShape(D4[t]!.M, [TM_G[0], -TM_Y], 0.72, 'truth', true, false, 2.5),
      truthText([TM_G[0], 0], '=', 30), truthText([4.6, 0.4], 'same square', 18), truthText([4.6, -0.4], 'brackets don’t matter', 15),
      ...(ms.includes(E) ? [truthText([4.6, -1.2], 'stay changes nothing', 15)] : []),
    ];
  },
  hints: ({ ms }) => {
    const [a, b, c] = ms as [number, number, number], t = then(then(a, b), c), ab = then(a, b);
    return [
      [{ k: 'polyline', pts: [[-5.5, TM_Y - 0.62], [-2.42, TM_Y - 0.62], [-2.42, TM_Y + 0.62], [-5.5, TM_Y + 0.62]], closed: true, role: 'hint', width: 2.5 }],
      [nudge([-5.3, 2.5], [-0.5, 2.5], 'left first')],
      [note([4.6, -2.3], D4[t]!.kind === 'flip' ? 'ends as a flip' : 'ends as a turn', 15)],
      [sqr([4.6, 1.6], 0.6, 'hint'), fShape(D4[ab]!.M, [4.6, 1.6], 0.6, 'hint', false), note([4.6, 2.5], 'after ( )', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { ms, opts }) => ms[2] !== E && opts[p] === then(ms[0]!, ms[1]!), hint: () => [note([4.6, -1.6], 'do the last move', 15)] },
    { test: (p, { ms, opts }) => opts[p] === then(then(ms[2]!, ms[1]!), ms[0]!) && opts[p] !== then(then(ms[0]!, ms[1]!), ms[2]!), hint: () => [note([4.6, -1.6], 'left move goes first', 15)] },
    { test: (p, { ms, opts }) => opts[p] === then(then(ms[1]!, ms[0]!), ms[2]!) && opts[p] !== then(then(ms[0]!, ms[1]!), ms[2]!), hint: () => [note([4.6, -1.6], 'keep the order', 15)] },
  ],
});

/** Keep repeating one turn of a regular polygon: how many turns until it is home? */
const PC: V2 = [-1.2, -0.1], PR = 2.1;
const vtx = (nG: number, j: number): V2 => add2(PC, sc2(unit((90 + (360 * j) / nG) * DEG), PR));
const stepOf = (nG: number, k: number) => (k <= nG / 2 ? k : k - nG);
const backHome = defineProbe<{ nG: number; k: number }, number>({
  id: 'groups.group/back-home', concept: 'groups.group', pattern: 'count', prompt: 'How many turns until it is home?', difficulty: 2,
  generate: (r) => {
    const nG = r.pick([4, 5, 6, 6, 8, 8]);
    let k: number; do k = r.int(1, nG - 1); while (nG === 4 && k === 2 && r() < 0.5);
    return { nG, k };
  },
  scene: ({ nG, k }) => {
    const st = stepOf(nG, k), deg = (360 * st) / nG;
    return scene2([-4.6, -3, 5.2, 3],
      { k: 'polyline', pts: Array.from({ length: nG }, (_, j) => vtx(nG, j)), closed: true, fill: true, role: 'given', width: 2.5 },
      ...Array.from({ length: nG }, (_, j) => dot(vtx(nG, j), 'fixed', undefined, 4)),
      dot(vtx(nG, 0), 'accent', undefined, 9), txt(add2(vtx(nG, 0), [0, -0.5]), 'home', 'accent', 15),
      ...turnArrow(PC, PR + 0.35, 90 * DEG, (90 + deg) * DEG, 'accent'),
      txt([3.4, 0.5], `turn ${sgnDeg(deg)}`, 'accent', 24), txt([3.4, -0.4], 'again and again', 'given', 16));
  },
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ nG, k }) => nG / gcd(nG, k),
  reveal: ({ nG, k }) => {
    const T = nG / gcd(nG, k), st = stepOf(nG, k);
    return [...Array.from({ length: T }, (_, j) => txt(add2(PC, sc2(unit((90 + (360 * st * (j + 1)) / nG) * DEG), PR + 0.5)), String(j + 1), 'truth', 16)),
      truthText([3.4, -1.6], `${T} turns`, 22)];
  },
  hints: ({ nG, k }) => {
    const st = stepOf(nG, k), deg = (360 * st) / nG;
    return [
      [ring(vtx(nG, 0), 0.42)],
      [...turnArrow(PC, PR + 0.65, (90 + deg) * DEG, (90 + 2 * deg) * DEG, 'hint'), note([3.4, -1.3], 'keep turning')],
      [note([3.4, -2.1], `at most ${nG}`)],
      [mark(vtx(nG, st), '1'), mark(vtx(nG, 2 * st), '2')],
    ];
  },
  misconceptions: [
    { test: (v, { nG, k }) => v === nG && gcd(nG, k) > 1, hint: () => [note([3.4, 2.3], 'home sooner?')] },
    { test: (v, { nG, k }) => v === nG / gcd(nG, k) - 1, hint: () => [note([3.4, 2.3], 'last turn counts')] },
    { test: (v, { nG, k }) => v === Math.abs(stepOf(nG, k)) && v !== nG / gcd(nG, k), hint: () => [note([3.4, 2.3], 'turns, not steps')] },
  ],
});

// ═════════════ groups.matrix-groups ═════════════
const I2: Mx = [[1, 0], [0, 1]], NI: Mx = [[-1, 0], [0, -1]], H2: Mx = [[1, 0], [0, -1]], V2m: Mx = [[-1, 0], [0, 1]], SW: Mx = [[0, 1], [1, 0]];
const T90: Mx = [[0, -1], [1, 0]], T270: Mx = [[0, 1], [-1, 0]];
const SETS: Mx[][] = [
  [I2, NI], [I2, H2], [I2, SW], [I2, T90, NI, T270], [I2, NI, H2, V2m], [I2, V2m], [NI, I2, SW, [[0, -1], [-1, 0]]],
  [I2, [[2, 0], [0, 2]]], [I2, T90], [I2, [[1, 1], [0, 1]]], [H2, V2m], [I2, NI, T90], [I2, H2, SW], [NI], [I2, NI, [[2, 0], [0, 1]]],
];
const missing = (S: readonly Mat[]): Mx | null => { for (const A of S) for (const B of S) { const P = mul(A, B); if (!S.some((X) => same(X, P))) return P; } return null; };
const closedSet = (S: readonly Mat[]) => missing(S) === null;
/** A 2 × 2 matrix drawn in world units (so it scales with a small card): centred at c, half-width 0.62·k. */
function wmat(c: P2, A: Mat, role: Role = 'given', k = 1, fs = 13): El2[] {
  const hx = 0.62 * k, hy = 0.5 * k, lip = 0.12 * k, out: El2[] = [];
  out.push({ k: 'polyline', pts: [add2(c, [-hx + lip, hy]), add2(c, [-hx, hy]), add2(c, [-hx, -hy]), add2(c, [-hx + lip, -hy])], role, width: 1.6 },
    { k: 'polyline', pts: [add2(c, [hx - lip, hy]), add2(c, [hx, hy]), add2(c, [hx, -hy]), add2(c, [hx - lip, -hy])], role, width: 1.6 });
  A.forEach((row, i) => row.forEach((x, j) => out.push(txt(add2(c, [(j - 0.5) * 0.6 * k, (0.5 - i) * 0.5 * k]), n(clean(x)), role, fs))));
  return out;
}
/** One card: the set in braces; up to 3 matrices in a row, 4 as a 2 × 2 block. */
function setCard(S: readonly Mat[]): Scene2 {
  const els: El2[] = [], m = S.length, cols = m === 4 ? 2 : m, rowsN = m === 4 ? 2 : 1, dx = 1.6;
  S.forEach((A, j) => {
    const cx = ((j % cols) - (cols - 1) / 2) * dx, cy = (rowsN === 2 ? (j < 2 ? 0.62 : -0.62) : 0);
    els.push(...wmat([cx, cy], A, 'given'));
  });
  const w = ((cols - 1) * dx) / 2 + 0.98;
  els.push(txt([-w, 0], '{', 'given', rowsN === 2 ? 64 : 40), txt([w, 0], '}', 'given', rowsN === 2 ? 64 : 40));
  return scene2([-3.1, -1.4, 3.1, 1.4], ...els);
}
/** A little multiplication table for a set of numbers (the 1 × 1 version of a matrix set). */
function numTable(c: P2, xs: number[], bad: boolean): El2[] {
  const out: El2[] = [txt(add2(c, [-0.9, 0.9]), '×', 'fixed', 18)];
  xs.forEach((x, j) => { out.push(txt(add2(c, [j * 0.9, 0.9]), n(x), 'given', 18), txt(add2(c, [-0.9, -j * 0.8]), n(x), 'given', 18)); });
  xs.forEach((x, i) => xs.forEach((y, j) => { const p = x * y; out.push(txt(add2(c, [j * 0.9, -i * 0.8]), n(p), bad && !xs.includes(p) ? 'accent' : 'fixed', 18)); }));
  out.push(seg(add2(c, [-1.3, 0.5]), add2(c, [xs.length * 0.9 - 0.4, 0.5]), 'fixed', 1), seg(add2(c, [-0.5, 1.2]), add2(c, [-0.5, -xs.length * 0.8 + 0.3]), 'fixed', 1));
  return out;
}
const closedSets = defineProbe<{ ids: number[] }, number[]>({
  id: 'groups.matrix-groups/closed-sets', concept: 'groups.matrix-groups', pattern: 'pick-picture', prompt: 'Pick every set closed under ×', difficulty: 2,
  generate: (r) => {
    const cl = SETS.map((S, k) => (closedSet(S) ? k : -1)).filter((k) => k >= 0), op = SETS.map((S, k) => (closedSet(S) ? -1 : k)).filter((k) => k >= 0);
    const nc = r.int(1, 3);
    return { ids: r.shuffle([...r.shuffle([...cl]).slice(0, nc), ...r.shuffle([...op]).slice(0, 4 - nc)]) };
  },
  scene: () => scene2([-6.5, -3.1, 6.5, 3.1],
    txt([-3.2, 2.5], '{1, −1}', 'given', 24), ...numTable([-3.2, 1.0], [1, -1], false), txt([-3.2, -1.6], 'closed ✓', 'given', 18),
    txt([3.2, 2.5], '{1, 2}', 'given', 24), ...numTable([3.2, 1.0], [1, 2], true), txt([3.2, -1.6], 'not closed', 'accent', 18),
    txt([0, -2.95], 'A·B must stay inside', 'fixed', 16)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => setCard(SETS[k]!)) }),
  truth: ({ ids }) => ids.map((k, i) => (closedSet(SETS[k]!) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => [truthText([0, 2.8], ids.map((k, i) => (closedSet(SETS[k]!) ? L(i) : '')).filter(Boolean).join(' · '), 24),
    // one slot per card: ✓ when closed, otherwise a product that escapes the set
    ...ids.flatMap((k, i) => { const x = -4.8 + i * 3.2, P = missing(SETS[k]!);
      return P ? [truthText([x - 1.0, -2.15], `${L(i)}:`, 17), mat([x - 0.6, -1.85], P, 'truth', 20), truthText([x + 0.75, -2.15], '∉', 20)]
        : [truthText([x - 0.2, -2.15], `${L(i)}: ✓`, 17)]; })],
  hints: ({ ids }) => {
    const first = ids.findIndex((k) => !closedSet(SETS[k]!)), P = missing(SETS[ids[first]!]!)!;
    return [
      [ring([3.2 + 0.9, 0.2], 0.42)],
      [note([-3.2, -2.2], 'A·A counts too', 15)],
      [note([0, 1.6], plural(ids.filter((k) => closedSet(SETS[k]!)).length, 'is closed', 'are closed'), 18)],
      [note([2.1, -2.2], `${L(first)}: makes`, 15), { ...mat([3.3, -1.8], P, 'hint', 22) }, note([4.6, -2.2], '∉', 20)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.length > 0 && p.some((i) => !closedSet(SETS[ids[i]!]!)) && p.every((i) => SETS[ids[i]!]!.some((A) => same(A, I2))), hint: () => [note([0, 1.0], 'I alone: not enough', 16)] },
    { test: (p) => p.length === 4, hint: () => [note([0, 1.0], 'some fail', 16)] },
  ],
});

/** Closed is not enough: a matrix group also needs I and an undo A⁻¹ for every A, inside the set. */
const PS: Mx = [[1, 0], [0, 0]], NPS: Mx = [[-1, 0], [0, 0]], ZM: Mx = [[0, 0], [0, 0]], NSW: Mx = [[0, -1], [-1, 0]];
const GSETS: Mx[][] = [[I2, NI], [I2, T90, NI, T270], [I2, H2, V2m, NI], [I2, H2], [I2, SW], [I2, NI, SW, NSW]];
const CLOSED_NOT: Mx[][] = [[PS], [I2, PS], [I2, NI, PS, NPS], [ZM], [I2, ZM]];
const OPEN_SETS: Mx[][] = [[I2, T90], [H2, V2m], [I2, NI, T90], [I2, [[2, 0], [0, 2]]]];
const hasI = (S: readonly Mat[]) => S.some((A) => same(A, I2));
const noUndo = (S: readonly Mat[]) => S.find((A) => !S.some((X) => same(mul(A, X), I2)));
const matGroup = (S: readonly Mat[]) => hasI(S) && closedSet(S) && !noUndo(S);
/** Why a set fails (first rule broken), or null for a group. */
const whyNotGroup = (S: readonly Mat[]): 'no I' | 'no undo' | Mx | null =>
  (!hasI(S) ? 'no I' : missing(S) ?? (noUndo(S) ? 'no undo' : null));
const pickGroups = defineProbe<{ sets: Mx[][] }, number[]>({
  id: 'groups.matrix-groups/pick-groups', concept: 'groups.matrix-groups', pattern: 'pick-picture', prompt: 'Pick every matrix group', difficulty: 3,
  generate: (r) => {
    const ng = r.int(1, 2), nc = r.int(1, 2);
    return { sets: r.shuffle([...r.shuffle([...GSETS]).slice(0, ng), ...r.shuffle([...CLOSED_NOT]).slice(0, nc), ...r.shuffle([...OPEN_SETS]).slice(0, 4 - ng - nc)]) };
  },
  scene: () => scene2([-6.5, -3.0, 6.5, 3.0],
    txt([0, 2.55], 'a group needs', 'given', 20),
    txt([-4.2, 1.7], 'A·B ∈ set', 'given', 22), txt([-4.2, 1.05], 'closed', 'fixed', 15),
    txt([0, 1.7], 'I ∈ set', 'given', 22), txt([0, 1.05], 'do-nothing', 'fixed', 15),
    txt([4.2, 1.7], 'A⁻¹ ∈ set', 'given', 22), txt([4.2, 1.05], 'undo each A', 'fixed', 15)),
  widget: ({ sets }) => ({ k: 'pick', options: sets.map((S) => setCard(S)) }),
  truth: ({ sets }) => sets.map((S, i) => (matGroup(S) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ sets }) => [
    truthText([0, -0.6], sets.map((S, i) => (matGroup(S) ? L(i) : '')).filter(Boolean).join(' · '), 24),
    ...sets.flatMap((S, i) => {
      const x = -4.8 + i * 3.2, w = whyNotGroup(S);
      if (w === null) return [truthText([x, -2.2], `${L(i)}: ✓`, 18)];
      if (typeof w === 'string') return [truthText([x, -2.2], `${L(i)}: ${w}`, 18)];
      return [truthText([x - 1.0, -2.2], `${L(i)}:`, 18), mat([x - 0.6, -1.9], w, 'truth', 20), truthText([x + 0.75, -2.2], '∉', 20)];
    }),
  ],
  hints: ({ sets }) => {
    const bad = sets.findIndex((S) => !matGroup(S)), w = whyNotGroup(sets[bad]!)!;
    return [
      [{ k: 'polyline', pts: [[-6.1, 0.65], [6.1, 0.65], [6.1, 2.15], [-6.1, 2.15]], closed: true, role: 'hint', width: 2.5 }],
      [note([0, 0.25], 'find I first', 16)],
      [{ k: 'matrix', at: [-4.6, -0.55], rows: [['1', '0'], ['0', '0']], role: 'hint', cell: 24 }, note([-3.35, -0.8], '·', 22),
        { k: 'matrix', at: [-3.1, -0.55], rows: [['a', 'b'], ['c', 'd']], role: 'hint', cell: 24 }, note([-1.85, -0.8], '=', 20),
        { k: 'matrix', at: [-1.6, -0.55], rows: [['a', 'b'], ['0', '0']], role: 'hint', cell: 24 }, note([1.0, -0.8], 'never I: no undo', 15)],
      typeof w === 'string' ? [note([3.6, -1.6], `${L(bad)}: ${w}`, 17)]
        : [note([2.6, -1.6], `${L(bad)}:`, 17), { k: 'matrix', at: [3.0, -1.3], rows: w.map((row) => row.map((x) => n(clean(x)))), role: 'hint', cell: 20 }, note([4.4, -1.6], '∉', 20)],
    ];
  },
  misconceptions: [
    { test: (p, { sets }) => p.some((i) => !matGroup(sets[i]!) && hasI(sets[i]!) && closedSet(sets[i]!)), hint: (i, p) => [note([0, 0.25], `${L(p!.find((x) => !matGroup(i.sets[x]!) && hasI(i.sets[x]!) && closedSet(i.sets[x]!))!)}: some A has no undo`, 15)] },
    { test: (p, { sets }) => p.some((i) => !hasI(sets[i]!)), hint: (i, p) => [note([0, 0.25], `${L(p!.find((x) => !hasI(i.sets[x]!))!)}: I is missing`, 15)] },
    { test: (p, { sets }) => p.some((i) => !closedSet(sets[i]!)), hint: (i, p) => [note([0, 0.25], `${L(p!.find((x) => !closedSet(i.sets[x]!))!)}: a product escapes`, 15)] },
  ],
});

/** A matrix moves the F; which matrix undoes it? Square moves (A⁻¹ = Aᵀ) and shears or stretches (A⁻¹ ≠ Aᵀ). */
const MT: V2 = [2.6, -0.1];
const inv2 = (A: Mat): Mx => { const d = A[0]![0]! * A[1]![1]! - A[0]![1]! * A[1]![0]!; return [[A[1]![1]! / d, -A[0]![1]! / d], [-A[1]![0]! / d, A[0]![0]! / d]].map((r) => r.map((x) => clean(x) + 0)); };
const tr2 = (A: Mat): Mx => [[A[0]![0]!, A[1]![0]!], [A[0]![1]!, A[1]![1]!]];
const neg2 = (A: Mat): Mx => A.map((r) => r.map((x) => (x === 0 ? 0 : -x)));
const OTHER_MATS: Mx[] = [[[1, 1], [0, 1]], [[1, -1], [0, 1]], [[1, 0], [1, 1]], [[1, 0], [-1, 1]], [[2, 0], [0, 1]], [[1, 0], [0, 2]]];
const isOrth = (A: Mat) => same(mul(tr2(A), A), I2);
/** How big to draw the unit square so the moved F stays on the stage. */
const mtScale = (A: Mat) => (isOrth(A) ? 1.75 : 1.05);
const kindOf = (A: Mat) => { const i = idx(A); return i >= 0 ? (D4[i]!.kind === 'flip' ? 'a flip' : 'a turn') : Math.abs(A[0]![1]! + A[1]![0]!) > 0 ? 'a shear' : 'a stretch'; };
const inverseMatrix = defineProbe<{ A: Mx; opts: Mx[]; answer: number }, number>({
  id: 'groups.matrix-groups/inverse-matrix', concept: 'groups.matrix-groups', pattern: 'pick-picture', prompt: 'Which matrix is A⁻¹?', difficulty: 2,
  generate: (r) => {
    const A = r() < 0.35 ? r.pick(OTHER_MATS) : D4[r.pick([R1, R3, R1, R3, FD, FA, FH, R2])]!.M, inv = inv2(A);
    // wrong options: A itself, Aᵀ, −A⁻¹, then other square moves; never a copy of A⁻¹ or of each other
    const wrong: Mx[] = [];
    for (const W of [A, tr2(A), neg2(inv), ...r.shuffle(D4.slice(1).map((m) => m.M)), [[1, 0], [0, 0.5]] as Mx])
      if (wrong.length < 3 && !same(W, inv) && !wrong.some((X) => same(X, W))) wrong.push(W);
    const { options, answer } = shuffled(r, inv, wrong);
    return { A, opts: options, answer };
  },
  scene: ({ A }) => {
    const s = mtScale(A), corners: V2[] = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
    return scene2([-6, -2.9, 5.2, 2.9],
      txt([-4.6, 0], 'A =', 'given', 26), mat([-3.75, 0.55], A, 'given', 40),
      sqr(MT, s, 'fixed', true), fShape(I2, MT, s, 'fixed', false, true),
      { k: 'polyline', pts: corners.map((c) => add2(MT, sc2(ap(A, c), s))), closed: true, role: 'given', width: 2 }, fShape(A, MT, s, 'given'),
      txt([MT[0], 2.45], 'dashed: before A', 'fixed', 14));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((M) => scene2([-1.6, -1.2, 1.6, 1.2], mat([-0.72, 0.62], M, 'given', 36))) }),
  truth: ({ answer }) => answer,
  reveal: ({ A }) => [txt([-4.6, -1.8], 'A⁻¹ =', 'truth', 22), mat([-3.75, -1.25], inv2(A), 'truth', 34), fShape(I2, MT, mtScale(A), 'truth', false, false, 3),
    truthText([-3.2, -2.6], 'A⁻¹A = I', 16)],
  hints: ({ A }) => {
    const s = mtScale(A), tip = add2(MT, sc2(ap(A, FTIP), s)), home = add2(MT, sc2(FTIP, s)), inv = inv2(A);
    return [
      [ring(MT, 2.1)],
      [arr(tip, home, 'hint', 'undo', 2)],
      [note([-3.2, -1.6], `A⁻¹ is ${kindOf(inv)}`)],
      [arr(MT, add2(MT, sc2(ap(inv, [1, 0]), 1.2)), 'hint', 'A⁻¹ x̂', 3), note([-3.2, -2.3], 'column 1 = A⁻¹ x̂', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { A, opts }) => same(opts[p]!, A) && !same(A, inv2(A)), hint: () => [note([-3.2, 2.2], 'A·A ≠ I')] },
    { test: (p, { A, opts }) => same(opts[p]!, tr2(A)) && !same(tr2(A), inv2(A)), hint: () => [note([-3.2, 2.2], 'here Aᵀ ≠ A⁻¹', 15)] },
    { test: (p, { A, opts }) => same(opts[p]!, neg2(inv2(A))), hint: () => [note([-3.2, 2.2], 'sign flipped: check A⁻¹A', 15)] },
    { test: (p, { A, opts }) => !same(opts[p]!, A) && !same(opts[p]!, inv2(A)), hint: () => [note([-3.2, 2.2], 'need A⁻¹A = I')] },
  ],
});

/** Two rotation matrices: their product is again a rotation. Aim where AB sends x̂. */
const rotEntries = (deg: number): Mx => rot2(deg * DEG).map((r) => r.map(clean));
const rotationProduct = defineProbe<{ a: number; b: number }, number>({
  id: 'groups.matrix-groups/rotation-product', concept: 'groups.matrix-groups', pattern: 'set-angle', prompt: 'Aim the arrow AB x̂.', difficulty: 2,
  generate: (r) => {
    let a: number, b: number;
    do { a = r.sign() * 30 * r.int(1, 5); b = r.sign() * 30 * r.int(1, 5); } while (Math.abs(a + b) > 180 || a + b === 0 || a === b);
    return { a, b };
  },
  scene: ({ a, b }) => {
    // bare dials: only x̂ is drawn; where A and B send x̂ must be read from the matrices (column 1)
    const dial = (c: V2): El2[] => [{ k: 'circle', c, r: 1, role: 'fixed' }, arr(c, add2(c, [1, 0]), 'fixed', 'x̂')];
    return scene2([-7.4, -3.2, 7.4, 3.2],
      txt([-6.6, 2.35], 'A =', 'given', 20), mat([-6.05, 2.75], rotEntries(a), 'given', 34), ...dial([-5.3, -0.9]),
      txt([4.3, 2.35], 'B =', 'given', 20), mat([4.85, 2.75], rotEntries(b), 'given', 34), ...dial([5.4, -0.9]),
      { k: 'circle', c: [0, 0], r: 2, role: 'fixed' }, arr([0, 0], [2, 0], 'given', 'x̂'), txt([0, 2.65], 'AB x̂ = ?', 'given', 22));
  },
  widget: () => ({ k: 'angle', center: [0, 0], radius: 2, start: 0, snap: 15 * DEG }),
  truth: ({ a, b }) => { const P = mul(rot2(a * DEG), rot2(b * DEG)); return Math.atan2(P[1]![0]!, P[0]![0]!); },
  reveal: ({ a, b }) => [arr([0, 0], sc2(unit((a + b) * DEG), 2), 'truth', 'AB x̂', 3), ...turnArrow([0, 0], 0.8, 0, (a + b) * DEG, 'truth'),
    arr([-5.3, -0.9], add2([-5.3, -0.9], unit(a * DEG)), 'truth', sgnDeg(a), 2.5), arr([5.4, -0.9], add2([5.4, -0.9], unit(b * DEG)), 'truth', sgnDeg(b), 2.5),
    truthText([-3.0, -2.55], `${sgnDeg(b)} then ${sgnDeg(a)}`, 17), txt([-0.3, -2.55], 'AB =', 'truth', 18), mat([0.2, -1.95], rotEntries(a + b), 'truth', 30)],
  hints: ({ a, b }) => {
    const t = a + b, off = (b > 0 ? 1 : -1) * 15;
    return [
      // H1: column 1 of each matrix is where x̂ goes: draw it on its dial
      [arr([-5.3, -0.9], add2([-5.3, -0.9], unit(a * DEG)), 'hint', 'Ax̂', 2.5), arr([5.4, -0.9], add2([5.4, -0.9], unit(b * DEG)), 'hint', 'Bx̂', 2.5),
        note([-5.3, 0.65], 'column 1 = Ax̂', 14)],
      [...turnArrow([0, 0], 1.2, 0, b * DEG, 'hint'), note(sc2(unit((b / 2) * DEG), 0.75), 'B first', 14)],
      [wedge([0, 0], 2.3, (t - 45 + off) * DEG, (t + 45 + off) * DEG)],
      [arr([0, 0], sc2(unit(b * DEG), 2), 'hint', 'B x̂', 2.5), ...turnArrow([0, 0], 2.45, b * DEG, (b + Math.sign(a) * 25) * DEG, 'hint')],
    ];
  },
  misconceptions: [
    { test: (p, { a, b }) => angleDiff(p, (a - b) * DEG) < 8 * DEG || angleDiff(p, (b - a) * DEG) < 8 * DEG, hint: () => [note([0, -2.6], 'turns add up')] },
    { test: (p, { a, b }) => angleDiff(p, a * DEG) < 8 * DEG || angleDiff(p, b * DEG) < 8 * DEG, hint: () => [note([0, -2.6], 'use both turns')] },
    { test: (p, { a, b }) => angleDiff(p, -(a + b) * DEG) < 8 * DEG, hint: () => [note([0, -2.6], '+ means ↺')] },
  ],
});

// ═════════════ groups.commutative ═════════════
const PAIRS: [number, number][] = [];
for (let i = 1; i < 8; i++) for (let j = i + 1; j < 8; j++) if (!(i === R1 && j === FH)) PAIRS.push([i, j]);
const commutes = ([i, j]: readonly number[]) => then(i!, j!) === then(j!, i!);
/** One row of the worked example: start → move → tile → move → tile. */
function exampleRow(y: number, i: number, j: number): El2[] {
  return [
    arr([-4.65, y * 0.25], [-4.05, y * 0.8], 'fixed'),
    ...moveIcon(i, [-3.35, y], 0.5, 'accent', 12), arr([-2.75, y], [-2.2, y], 'fixed'),
    ...tile(D4[i]!.M, [-1.3, y], 0.75), arr([-0.4, y], [0.15, y], 'fixed'),
    ...moveIcon(j, [0.75, y], 0.5, 'accent', 12), arr([1.35, y], [1.9, y], 'fixed'),
    ...tile(D4[then(i, j)]!.M, [2.8, y], 0.75),
  ];
}
const pickCommuting = defineProbe<{ pairs: number[] }, number[]>({
  id: 'groups.commutative/pick-commuting', concept: 'groups.commutative', pattern: 'pick-picture', prompt: 'Pick every pair where order doesn’t matter', difficulty: 2,
  generate: (r) => {
    const c = PAIRS.map((p, k) => (commutes(p) ? k : -1)).filter((k) => k >= 0), nc = PAIRS.map((p, k) => (commutes(p) ? -1 : k)).filter((k) => k >= 0);
    const m = r.int(1, 3);
    return { pairs: r.shuffle([...r.shuffle([...c]).slice(0, m), ...r.shuffle([...nc]).slice(0, 4 - m)]) };
  },
  scene: () => scene2([-5.9, -3.2, 9.5, 3.2],
    ...tile(D4[E]!.M, [-5.1, 0], 0.7), txt([-5.1, 1.05], 'start', 'given', 14),
    ...exampleRow(1.6, R1, FH), ...exampleRow(-1.6, FH, R1),
    txt([2.8, 0.05], '≠', 'accent', 34), txt([4.9, 0.05], 'order matters', 'accent', 16)),
  widget: ({ pairs }) => ({ k: 'pick', options: pairs.map((k) => { const [i, j] = PAIRS[k]!; return scene2([-2.5, -1.25, 2.5, 1.25], ...moveIcon(i, [-1.25, 0], 0.75, 'accent', 15), txt([0, 0], '&', 'fixed', 18), ...moveIcon(j, [1.25, 0], 0.75, 'accent', 15)); }) }),
  truth: ({ pairs }) => pairs.map((k, i) => (commutes(PAIRS[k]!) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ pairs }) => [truthText([4.9, -1.0], pairs.map((k, i) => (commutes(PAIRS[k]!) ? L(i) : '')).filter(Boolean).join(' · '), 22),
    // every card justified: its two end squares side by side, = or ≠
    ...pairs.flatMap((k, i) => { const [a, b] = PAIRS[k]!, y = 2.25 - i * 1.5, ok = commutes(PAIRS[k]!);
      return [truthText([6.55, y], L(i), 18), ...tile(D4[then(a, b)]!.M, [7.3, y], 0.5), truthText([8.1, y], ok ? '=' : '≠', 24), ...tile(D4[then(b, a)]!.M, [8.9, y], 0.5)]; })],
  hints: ({ pairs }) => {
    const bad = Math.max(0, pairs.findIndex((k) => !commutes(PAIRS[k]!))), [a, b] = PAIRS[pairs[bad]!]!;
    const row = (y: number, i: number, j: number): El2[] => [...moveIcon(i, [6.55, y], 0.32, 'hint', 8), ...moveIcon(j, [7.3, y], 0.32, 'hint', 8),
      arr([7.7, y], [8.1, y], 'hint', undefined, 2), sqr([8.75, y], 0.5, 'hint'), fShape(D4[then(i, j)]!.M, [8.75, y], 0.5, 'hint', false)];
    return [
      [ring([2.8, 1.6], 1.05), ring([2.8, -1.6], 1.05)],
      [note([4.9, 1.0], 'same end: ✓', 15)],
      [note([4.9, -2.0], plural(pairs.filter((k) => commutes(PAIRS[k]!)).length, 'pair commutes', 'pairs commute'), 16)],
      [note([7.7, 2.5], `try ${L(bad)}`, 16), ...row(1.3, a, b), ...row(-0.3, b, a), note([8.75, 0.5], commutes([a, b]) ? '=' : '≠', 22)],
    ];
  },
  misconceptions: [
    { test: (p) => p.length === 4, hint: () => [note([4.9, -2.7], 'not every pair', 15)] },
    { test: (p, { pairs }) => p.some((i) => !commutes(PAIRS[pairs[i]!]!)), hint: (i, p) => [note([4.9, -2.7], `${L(p!.find((x) => !commutes(PAIRS[i.pairs[x]!]!))!)}: orders differ`, 15)] },
  ],
});

/** A whole set is commutative when every pair in it commutes. Pick the sets where order never matters. */
const ABEL_BASES = [[R1, R2, R3], [FH, FV, R2], [FD, FA, R2]];
const clash = (S: readonly number[]): [number, number] | null => {
  for (const a of S) for (const b of S) if (!commutes([a, b])) return [a, b];
  return null;
};
const whichCommutative = defineProbe<{ sets: number[][] }, number[]>({
  id: 'groups.commutative/which-commutative', concept: 'groups.commutative', pattern: 'pick-picture', prompt: 'Pick every set where order never matters', difficulty: 2,
  generate: (r) => {
    const sets: number[][] = [], key = (S: number[]) => [...S].sort().join(',');
    const abel = (): number[] => {
      const base = r.pick(ABEL_BASES), S = r.shuffle([...base]).slice(0, r.int(2, 3));
      return r() < 0.35 ? [E, ...S] : S;
    };
    const m = r.int(1, 3);
    while (sets.length < 4) {
      let S = abel();
      if (sets.length >= m) {
        // spoil one move with a move from outside its little group, so one pair clashes
        const j = S.findIndex((x) => x !== E && x !== R2), out = [R1, R3, FH, FV, FD, FA].filter((x) => !S.includes(x));
        if (j < 0) continue;
        S = S.map((x, k) => (k === j ? r.pick(out) : x));
        if (!clash(S)) continue;
      }
      if (!sets.some((T) => key(T) === key(S))) sets.push(S);
    }
    return { sets: r.shuffle(sets) };
  },
  scene: () => scene2([-6.8, -3.0, 6.8, 3.0],
    txt([-2.6, 2.45], 'order never matters', 'given', 20), txt([-2.6, 1.7], 'a then b = b then a', 'given', 17), txt([-2.6, 1.05], 'for every pair', 'fixed', 15),
    ...moveIcon(R1, [-5.6, -0.6], 0.45, 'accent', 10), ...moveIcon(FH, [-4.55, -0.6], 0.45, 'accent', 10),
    arr([-3.95, -0.6], [-3.45, -0.6], 'fixed'),
    ...tile(D4[then(R1, FH)]!.M, [-2.6, -0.6], 0.6), txt([-1.55, -0.6], '≠', 'accent', 26), ...tile(D4[then(FH, R1)]!.M, [-0.5, -0.6], 0.6),
    txt([-2.6, -1.6], 'one clash: no', 'accent', 15)),
  widget: ({ sets }) => ({ k: 'pick', options: sets.map((S) => subsetCard(S)) }),
  truth: ({ sets }) => sets.map((S, i) => (clash(S) ? -1 : i)).filter((i) => i >= 0),
  reveal: ({ sets }) => sets.flatMap((S, i) => {
    const y = 2.2 - i * 1.25, c = clash(S);
    return c ? [truthText([2.6, y], `${L(i)}:`, 18), ...moveIcon(c[0], [3.5, y], 0.4, 'truth', 9), ...moveIcon(c[1], [4.45, y], 0.4, 'truth', 9), truthText([5.5, y], '≠ order', 16)]
      : [truthText([2.6, y], `${L(i)}:`, 18), truthText([4.0, y], '✓ all pairs', 16)];
  }),
  hints: ({ sets }) => {
    const bad = sets.findIndex((S) => clash(S) !== null), [a, b] = clash(sets[bad]!)!;
    return [
      [{ k: 'polyline', pts: [[-5.3, 1.35], [0.1, 1.35], [0.1, 2.05], [-5.3, 2.05]], closed: true, role: 'hint', width: 2.5 }],
      [note([-2.6, -2.35], 'test every pair', 16)],
      [note([4.0, 2.4], plural(sets.filter((S) => !clash(S)).length, 'set passes', 'sets pass'), 16)],
      [note([2.6, 0.9], `${L(bad)}:`, 18), ...moveIcon(a, [3.5, 0.9], 0.4, 'hint', 9), ...moveIcon(b, [4.45, 0.9], 0.4, 'hint', 9),
        sqr([3.5, -0.6], 0.55, 'hint'), fShape(D4[then(a, b)]!.M, [3.5, -0.6], 0.55, 'hint', false),
        sqr([5.2, -0.6], 0.55, 'hint'), fShape(D4[then(b, a)]!.M, [5.2, -0.6], 0.55, 'hint', false), note([4.35, -0.6], '?', 20)],
    ];
  },
  misconceptions: [
    { test: (p, { sets }) => p.some((i) => clash(sets[i]!) !== null), hint: (i, p) => [note([-2.6, -2.35], `${L(p!.find((x) => clash(i.sets[x]!) !== null)!)}: one pair clashes`, 15)] },
    { test: (p, { sets }) => sets.some((S, i) => !clash(S) && S.some((x) => D4[x]!.kind === 'flip') && !p.includes(i)), hint: () => [note([-2.6, -2.35], 'flips can commute too', 15)] },
  ],
});

/** "a then b" is shown; pick the square after "b then a". */
const otherOrder = defineProbe<{ a: number; b: number; opts: number[]; answer: number }, number>({
  id: 'groups.commutative/other-order', concept: 'groups.commutative', pattern: 'pick-picture', prompt: 'Swap the order: which square results?', difficulty: 2,
  generate: (r) => {
    const want = r() < 0.45, pool = PAIRS.concat([[R1, FH]]).filter((p) => commutes(p) === want);
    const pr = r.pick(pool), [a, b] = r() < 0.5 ? pr : [pr[1], pr[0]];
    const t = then(b, a), top = then(a, b);
    const rest = r.shuffle([E, R1, R2, R3, FH, FV, FD, FA].filter((x) => x !== t && x !== top));
    const { options, answer } = shuffled(r, t, [...(top !== t ? [top] : []), ...rest].slice(0, 3));
    return { a, b, opts: options, answer };
  },
  scene: ({ a, b }) => scene2([-6.6, -3.0, 6.0, 3.0],
    ...tile(D4[E]!.M, [-5.6, 0], 0.8), txt([-5.6, 1.15], 'start', 'given', 14),
    arr([-4.7, 0.3], [-4.1, 1.2], 'fixed'), arr([-4.7, -0.3], [-4.1, -1.2], 'fixed'),
    ...moveIcon(a, [-3.4, 1.6], 0.55, 'accent', 12), txt([-2.45, 1.6], 'then', 'fixed', 13), ...moveIcon(b, [-1.5, 1.6], 0.55, 'accent', 12),
    arr([-0.8, 1.6], [-0.1, 1.6], 'fixed'), ...tile(D4[then(a, b)]!.M, [0.9, 1.6], 0.85),
    ...moveIcon(b, [-3.4, -1.6], 0.55, 'accent', 12), txt([-2.45, -1.6], 'then', 'fixed', 13), ...moveIcon(a, [-1.5, -1.6], 0.55, 'accent', 12),
    arr([-0.8, -1.6], [-0.1, -1.6], 'fixed'), sqr([0.9, -1.6], 0.85, 'ghost', true, 2), txt([2.1, -1.6], '?', 'ghost', 30)),
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((i) => scene2([-1.5, -1.3, 1.5, 1.3], ...tile(D4[i]!.M, [0, 0], 1))) }),
  truth: ({ answer }) => answer,
  reveal: ({ a, b }) => [fShape(D4[then(b, a)]!.M, [0.9, -1.6], 0.85, 'truth', true, false, 2.5), truthText([4.0, 0], then(a, b) === then(b, a) ? 'same: they commute' : 'different', 18)],
  hints: ({ a, b }) => {
    const mid = then(b, E), t = then(b, a);
    return [
      [ring([0.9, -1.6], 1.15)],
      [note([4.0, -0.4], `${moveName(b)} goes first`, 15)],
      [note([4.0, -2.6], D4[t]!.kind === 'flip' ? 'ends as a flip' : 'ends as a turn', 15)],
      [sqr([4.0, 1.4], 0.75, 'hint'), fShape(D4[mid]!.M, [4.0, 1.4], 0.75, 'hint', false), note([4.0, 2.5], 'after 1st', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, opts }) => then(a, b) !== then(b, a) && opts[p] === then(a, b), hint: () => [note([4.0, 0.5], 'order matters here', 15)] },
    { test: (p, { a, b, opts }) => then(a, b) === then(b, a) && opts[p] !== then(a, b), hint: () => [note([4.0, 0.5], 'compare with top', 15)] },
  ],
});

/** Plane moves: a shift and a turn about O. One order is drawn; place the other order. */
type PMove = { t: 'shift'; v: V2; name: string } | { t: 'turn'; deg: number; name: string };
const doMove = (m: PMove, p: P2): V2 => (m.t === 'shift' ? add2(p, m.v) : ap(rot2(m.deg * DEG), p));
const inBox = (p: P2, r = 4) => Math.abs(p[0]!) <= r && Math.abs(p[1]!) <= r;
/** The path a point takes under one move (straight for shifts, an arc about O for turns). */
function movePath(m: PMove, p: P2, role: Role, dash = true): El2[] {
  if (m.t === 'shift') return [{ ...arr(p, doMove(m, p), role, undefined, 2), dash }];
  const r0 = Math.hypot(p[0]!, p[1]!), a0 = Math.atan2(p[1]!, p[0]!);
  return turnArrow([0, 0], r0, a0, a0 + m.deg * DEG, role).map((e) => ({ ...e, dash }));
}
const shiftTurn = defineProbe<{ p: V2; m1: PMove; m2: PMove }, V2>({
  id: 'groups.commutative/shift-turn', concept: 'groups.commutative', pattern: 'place-point', prompt: 'Swap the order: where does p land?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const kind = r.pick(['mix', 'mix', 'mix', 'shifts', 'turns']);
      const shift = (name: string): PMove => { let v: V2; do v = [r.int(-3, 3), r.int(-3, 3)]; while (Math.abs(v[0]) + Math.abs(v[1]) < 2 || Math.abs(v[0]) + Math.abs(v[1]) > 4); return { t: 'shift', v, name }; };
      const turn = (name: string, deg?: number): PMove => ({ t: 'turn', deg: deg ?? r.pick([90, -90, 180]), name });
      let m1: PMove, m2: PMove;
      if (kind === 'mix') { const s = shift('T'), t = turn('R'); [m1, m2] = r() < 0.5 ? [s, t] : [t, s]; }
      else if (kind === 'shifts') { m1 = shift('S'); m2 = shift('T'); }
      else { const d1 = r.pick([90, -90]); m1 = turn('R', d1); m2 = turn('Q', r.pick([180, d1])); }
      const p: V2 = [r.int(-3, 3), r.int(-3, 3)];
      if (p[0] === 0 && p[1] === 0) continue;
      const pts = [doMove(m1, p), doMove(m2, doMove(m1, p)), doMove(m2, p), doMove(m1, doMove(m2, p))];
      if (!pts.every((q) => inBox(q))) continue;
      if (near(pts[3]!, p, 0.5) || near(pts[2]!, pts[3]!, 0.5) || near(pts[0]!, pts[3]!, 0.5)) continue;
      if (m1.t === 'shift' && m2.t === 'shift' && (near(m1.v, m2.v, 0.1))) continue;
      return { p, m1, m2 };
    }
  },
  scene: ({ p, m1, m2 }) => {
    const legend = (m: PMove, y: number): El2[] => m.t === 'shift'
      ? [txt([5.4, y], `${m.name}: shift`, 'accent', 16), arr([8.0 - m.v[0] * 0.5, y - m.v[1] * 0.5], [8.0 + m.v[0] * 0.5, y + m.v[1] * 0.5], 'accent')]
      : [txt([6.4, y], `${m.name}: turn ${sgnDeg(m.deg)} about O`, 'accent', 16)];
    const q1 = doMove(m1, p), q = doMove(m2, q1);
    return scene2([-4.6, -4.6, 9.8, 4.6], ...panelGrid(4),
      dot([0, 0], 'fixed', 'O', 5), dot(p, 'given', 'p', 8),
      ...movePath(m1, p, 'fixed'), ...movePath(m2, q1, 'fixed'), dot(q, 'fixed', `${m1.name} then ${m2.name}`, 7),
      ...legend(m1, 3.4), ...legend(m2, 1.6),
      txt([6.6, -0.2], `${m2.name} then ${m1.name} = ?`, 'given', 22));
  },
  widget: ({ p }) => ({ k: 'point', start: p, snap: 0.5 }),
  truth: ({ p, m1, m2 }) => doMove(m1, doMove(m2, p)),
  reveal: ({ p, m1, m2 }) => [...movePath(m2, p, 'truth', false), ...movePath(m1, doMove(m2, p), 'truth', false), truthPoint(doMove(m1, doMove(m2, p)), `${m2.name} then ${m1.name}`)],
  hints: ({ p, m1, m2 }) => {
    const t = doMove(m1, doMove(m2, p)), cx = t[0] + (t[0] > 0 ? -0.5 : 0.5), cy = t[1] + (t[1] > 0 ? 0.5 : -0.5);
    return [
      [ring(p, 0.45)],
      [m2.t === 'shift' ? nudge(p, add2(p, sc2(m2.v, 0.4))) : turnArrow([0, 0], Math.hypot(p[0], p[1]), Math.atan2(p[1], p[0]), Math.atan2(p[1], p[0]) + Math.sign(m2.deg) * 0.45, 'hint')[0]!, ...(m2.t === 'turn' ? [turnArrow([0, 0], Math.hypot(p[0], p[1]), Math.atan2(p[1], p[0]), Math.atan2(p[1], p[0]) + Math.sign(m2.deg) * 0.45, 'hint')[1]!] : []), note([6.6, -1.1], `${m2.name} goes first`, 15)],
      [{ k: 'polyline', pts: [[cx - 1.5, cy - 1.5], [cx + 1.5, cy - 1.5], [cx + 1.5, cy + 1.5], [cx - 1.5, cy + 1.5]], closed: true, role: 'hint', dash: true, width: 2 }],
      [mark(doMove(m2, p), `after ${m2.name}`)],
    ];
  },
  misconceptions: [
    { test: (q, { p, m1, m2 }) => near(q, doMove(m2, doMove(m1, p))), hint: ({ m2 }) => [note([6.6, -2.0], `${m2.name} first now`, 15)] },
    { test: (q, { p, m2 }) => near(q, doMove(m2, p)), hint: ({ m1 }) => [note([6.6, -2.0], `then do ${m1.name}`, 15)] },
    { test: (q, { p, m1 }) => near(q, doMove(m1, p)), hint: ({ m2 }) => [note([6.6, -2.0], `start with ${m2.name}`, 15)] },
  ],
});

// ═════════════ groups.actions ═════════════
const PLANE = [R1, R2, R3, FH, FV, FD];
/** How a move of the square acts on the whole plane: mirror line or turn arc at O. */
function planeMoveEls(i: number, role: Role, label: string, rr: number, other = -1): El2[] {
  const m = D4[i]!;
  if (m.kind === 'flip') { const u = unit(m.deg * DEG); return [seg(sc2(u, -4.3), sc2(u, 4.3), role, 2.5, true), txt(add2(sc2(u, 3.7), sc2(unit((m.deg + 90) * DEG), 0.4)), label, role, 15)]; }
  const at = add2(sc2(unit((15 + m.deg / 2) * DEG), rr + 0.35), [0, other === FH ? 0.35 : 0]);
  return [...turnArrow([0, 0], rr, 15 * DEG, (15 + m.deg) * DEG, role), txt(at, label, role, 15)];
}
/** (g h)·p means: h acts first, then g (the right-hand move touches p first). */
const twoMoves = defineProbe<{ p: V2; g: number; h: number; v: number }, V2>({
  id: 'groups.actions/two-moves', concept: 'groups.actions', pattern: 'place-point', prompt: 'Where does the combined move send p?', difficulty: 2,
  promptFor: ({ v }) => (v ? 'Where is (g h)·p?' : 'Where is (h g)·p?'),
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-3, 3), r.int(-3, 3)];
      if (p[0] === 0 || p[1] === 0 || Math.abs(p[0]) === Math.abs(p[1])) continue;
      const g = r.pick(PLANE), h = r.pick(PLANE), v = r.int(0, 1);
      if (g === h) continue;
      const gh = ap(mul(D4[g]!.M, D4[h]!.M), p), hg = ap(mul(D4[h]!.M, D4[g]!.M), p), t = v ? gh : hg;
      if (near(gh, hg) && r() < 0.8) continue;    // mostly pairs where the order shows
      if (near(t, p)) continue;
      return { p, g, h, v };
    }
  },
  scene: ({ p, g, h, v }) => scene2([-4.5, -4.5, 8.6, 4.5], ...panelGrid(4),
    ...planeMoveEls(g, 'accent', 'g', 0.8, h), ...planeMoveEls(h, 'given', 'h', 1.6, g),
    dot([0, 0], 'fixed', 'O', 5), dot(p, 'given', 'p', 9),
    txt([5.6, 3.6], 'g', 'accent', 18), ...moveIcon(g, [5.6, 2.3], 0.8, 'accent', 14),
    txt([7.5, 3.6], 'h', 'given', 18), ...moveIcon(h, [7.5, 2.3], 0.8, 'given', 14),
    txt([6.55, 0.6], v ? '(g h)·p = ?' : '(h g)·p = ?', 'given', 20)),
  widget: () => ({ k: 'point', start: [5.6, -3.6], snap: 0.5 }),
  truth: ({ p, g, h, v }) => (v ? ap(mul(D4[g]!.M, D4[h]!.M), p) : ap(mul(D4[h]!.M, D4[g]!.M), p)),
  reveal: ({ p, g, h, v }) => {
    const [f, s2] = v ? [h, g] : [g, h], q = ap(D4[f]!.M, p), t = ap(D4[s2]!.M, q);
    return [arr(p, q, 'truth', undefined, 2), arr(q, t, 'truth', undefined, 2), truthPoint(t, v ? 'g·(h·p)' : 'h·(g·p)'),
      truthText([6.55, -0.3], v ? 'h first' : 'g first', 17)];
  },
  hints: ({ p, g, h, v }) => {
    const [f, s2] = v ? [h, g] : [g, h], q = ap(D4[f]!.M, p), t = ap(D4[s2]!.M, q), m = D4[f]!;
    const dir: El2[] = m.kind === 'flip'
      ? [nudge(p, add2(p, sc2(sub2(q, p), 0.3)), 'across')]
      : turnArrow([0, 0], Math.hypot(p[0], p[1]), Math.atan2(p[1], p[0]), Math.atan2(p[1], p[0]) + Math.sign(m.deg) * 0.5, 'hint');
    const sx = Math.sign(t[0]), sy = Math.sign(t[1]);
    return [
      [ring(p, 0.45)],
      [...dir, note([6.55, -0.3], 'right one first', 15)],
      [{ k: 'polyline', pts: [[0, 0], [4 * sx, 0], [4 * sx, 4 * sy], [0, 4 * sy]], closed: true, fill: true, role: 'hint', opacity: 0.35 }],
      [mark(q, v ? 'h·p' : 'g·p')],
    ];
  },
  misconceptions: [
    { test: (x, { p, g, h, v }) => near(x, ap(D4[v ? h : g]!.M, p)), hint: ({ v }) => [note([6.55, -1.2], v ? 'now apply g' : 'now apply h', 15)] },
    { test: (x, { p, g, h, v }) => { const other = v ? ap(mul(D4[h]!.M, D4[g]!.M), p) : ap(mul(D4[g]!.M, D4[h]!.M), p); return near(x, other) && !near(other, v ? ap(mul(D4[g]!.M, D4[h]!.M), p) : ap(mul(D4[h]!.M, D4[g]!.M), p)); }, hint: () => [note([6.55, -1.2], 'right one acts first', 15)] },
    { test: (x, { p, g, h, v }) => near(x, ap(D4[v ? g : h]!.M, p)), hint: () => [note([6.55, -1.2], 'do both moves', 15)] },
  ],
});

/** All 8 moves act on one point: how many different spots can it reach? */
const ORB_BASE: V2[] = [[0, 0], [2, 2], [2, 2], [2, 0], [2, 0], [1, 1], [1, 1], [1, 0], [2, 1], [2, 1], [1, 2], [2, 1], [0.5, 1.5]];
const orbitOf = (p: P2) => { const out: V2[] = []; for (const m of D4) { const q = ap(m.M, p); if (!out.some((o) => near(o, q, 1e-6))) out.push(q); } return out; };
const orbitSize = defineProbe<{ p: V2 }, number>({
  id: 'groups.actions/orbit-size', concept: 'groups.actions', pattern: 'count', prompt: 'How many spots can the 8 moves reach?', difficulty: 2,
  generate: (r) => ({ p: ap(r.pick(D4).M, r.pick(ORB_BASE)) }),
  scene: ({ p }) => scene2([-3.4, -2.9, 7.4, 2.9],
    sqr([0, 0], 2, 'given', false, 2.5, true),
    ...[-1, 0, 1].flatMap((x) => [-1, 0, 1].map((y) => dot([x, y], 'fixed', undefined, 2.5))),
    dot(p, 'accent', 'p', 9),
    txt([4.9, 2.45], 'all 8 moves', 'given', 15),
    ...D4.flatMap((_, i) => moveIcon(i, [3.55 + (i % 4) * 1.12, 1.15 - Math.floor(i / 4) * 1.4], 0.46, 'accent', 11)),
    txt([4.9, -1.75], 'p goes where?', 'given', 16)),
  widget: () => ({ k: 'count', max: 10, start: 0 }),
  truth: ({ p }) => orbitOf(p).length,
  reveal: ({ p }) => [...orbitOf(p).map((q) => truthPoint(q)), truthText([4.9, -2.45], `${orbitOf(p).length} spots`, 20)],
  hints: ({ p }) => [
    [ring(p, 0.4)],
    [0, 90, 45, 135].map((d) => { const u = unit(d * DEG), Lh = d % 90 === 0 ? 2.5 : 2.9; return seg(sc2(u, -Lh), sc2(u, Lh), 'hint', 1.5, true); }),
    [note([4.9, -2.45], '1, 4 or 8', 18)],
    [R1, R2, R3].map((i) => mark(ap(D4[i]!.M, p))),
  ],
  misconceptions: [
    { test: (v, { p }) => v === 8 && orbitOf(p).length < 8, hint: () => [note([0, 2.55], 'some spots repeat', 15)] },
    { test: (v, { p }) => v === 4 && orbitOf(p).length === 8, hint: () => [note([0, 2.55], 'flips add spots', 15)] },
    { test: (v, { p }) => v === 1 && orbitOf(p).length > 1, hint: () => [note([0, 2.55], 'moves carry p', 15)] },
  ],
});

/** One move acts on the square: pick every point it leaves where it was. */
const FIXCANDS: V2[] = [[0, 0], [2, 2], [-2, 2], [2, -2], [-2, -2], [2, 0], [-2, 0], [0, 2], [0, -2], [1, 1], [-1, -1], [1, -1], [-1, 1], [1, 0], [-1, 0], [0, 1], [0, -1], [2, 1], [1, 2], [-2, 1], [-1, -2]];
const fixedBy = (m: number, q: P2) => near(ap(D4[m]!.M, q), q, 1e-6);
function moveOnSquare(m: number, s: number, role: Role): El2[] {
  const d = D4[m]!;
  if (d.kind === 'flip') { const u = unit(d.deg * DEG), Lh = s * (d.deg % 90 === 0 ? 1.25 : 1.5); return [seg(sc2(u, -Lh), sc2(u, Lh), role, 2.5, true)]; }
  return turnArrow([0, 0], s * 0.4, 20 * DEG, (20 + d.deg) * DEG, role);
}
/** Pairs (a, b) whose combination "a then b" is a flip or a half turn: the learner must combine before finding what stays. */
const FIX_PAIRS: [number, number][] = [];
for (let a = 1; a < 8; a++) for (let b = 1; b < 8; b++) if (a !== b && [FD, FA, FH, FV, R2].includes(then(a, b)) && !(isTurn(a) && isTurn(b))) FIX_PAIRS.push([a, b]);
const FXC: V2 = [-2.4, 0];
const shiftEl = (e: El2, d: V2): El2 => (e.k === 'segment' ? { ...e, a: add2(e.a, d), b: add2(e.b, d) } : e.k === 'arc' ? { ...e, c: add2(e.c, d) } : e.k === 'arrow' ? { ...e, from: add2(e.from, d), to: add2(e.to, d) } : e);
const fixedPoints = defineProbe<{ m: number; pair: number[]; pts: V2[] }, number[]>({
  id: 'groups.actions/fixed-points', concept: 'groups.actions', pattern: 'pick-picture', prompt: 'Pick every point this move leaves still', difficulty: 2,
  generate: (r) => {
    const pair = r() < 0.4 ? [...r.pick(FIX_PAIRS)] : [];
    const m = pair.length ? then(pair[0]!, pair[1]!) : r.pick([FH, FV, FD, FA, FD, R1, R2, R3]);
    const fix = FIXCANDS.filter((q) => fixedBy(m, q)), mov = FIXCANDS.filter((q) => !fixedBy(m, q));
    const nf = r.int(1, Math.min(3, fix.length));
    return { m, pair, pts: r.shuffle([...r.shuffle([...fix]).slice(0, nf), ...r.shuffle([...mov]).slice(0, 4 - nf)]) };
  },
  scene: ({ m, pair }) => scene2([-5.8, -2.8, 6.2, 2.8],
    sqr(FXC, 2, 'given', false, 2.5, true),
    fShape(I2, FXC, 2, 'fixed', false, true), fShape(D4[m]!.M, FXC, 2, 'given', true),
    // one move: its mirror line or turn is drawn; two moves: only the result, the learner combines them
    ...(pair.length ? [] : moveOnSquare(m, 2, 'accent').map((e) => shiftEl(e, FXC))),
    txt([3.0, 1.55], 'the move:', 'given', 16),
    ...(pair.length
      ? [...moveIcon(pair[0]!, [1.9, 0.2], 0.6, 'accent', 12), txt([3.0, 0.2], 'then', 'fixed', 14), ...moveIcon(pair[1]!, [4.1, 0.2], 0.6, 'accent', 12)]
      : [txt([3.0, 0.2], moveName(m), 'accent', 28)]),
    txt([3.0, -1.1], 'dashed F: before', 'fixed', 14)),
  widget: ({ pts }) => ({ k: 'pick', options: pts.map((q) => scene2([-2.7, -2.7, 2.7, 2.7], sqr([0, 0], 2, 'given', false, 2, true), dot(q, 'accent', undefined, 9))) }),
  truth: ({ m, pts }) => pts.map((q, i) => (fixedBy(m, q) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ m, pts }) => [
    ...moveOnSquare(m, 2, 'truth').map((e) => shiftEl(e, FXC)),
    ...pts.map((q, i) => ({ ...dot(add2(FXC, q), fixedBy(m, q) ? 'truth' : 'fixed', L(i), fixedBy(m, q) ? 8 : 5) })),
    truthText([3.0, -2.1], pts.map((q, i) => (fixedBy(m, q) ? L(i) : '')).filter(Boolean).join(' · '), 22)],
  hints: ({ m, pair, pts }) => {
    const d = D4[m]!;
    const off = add2(FXC, d.kind === 'flip' ? sc2(unit((d.deg + 90) * DEG), 1.1) : [1.2, 0.6]);
    const offImg = add2(FXC, ap(d.M, sub2(off, FXC)));
    const onPt = d.kind === 'flip' ? add2(FXC, sc2(unit(d.deg * DEG), 1.3)) : FXC;
    return [
      [mark(off), arr(off, offImg, 'hint', 'moves', 2)],
      [pair.length ? note([3.0, 2.3], d.kind === 'flip' ? 'one flip overall' : 'one turn overall', 15) : note([3.0, 2.3], d.kind === 'flip' ? 'the line?' : 'the centre?', 15)],
      [d.kind === 'flip' ? seg(add2(FXC, sc2(unit(d.deg * DEG), -2.6)), add2(FXC, sc2(unit(d.deg * DEG), 2.6)), 'hint', 5) : ring(FXC, 0.4)],
      [mark(onPt, 'stays'), note([3.0, -1.75], plural(pts.filter((q) => fixedBy(m, q)).length, 'stays put', 'stay put'), 16)],
    ];
  },
  misconceptions: [
    { test: (p) => p.length === 4, hint: () => [note([3.0, -2.6], 'most points move', 15)] },
    { test: (p, { m, pts }) => D4[m]!.kind === 'turn' && p.some((i) => !near(pts[i]!, [0, 0])), hint: () => [note([3.0, -2.6], 'only the centre stays', 15)] },
    { test: (p, { m, pts }) => D4[m]!.kind === 'flip' && p.some((i) => !fixedBy(m, pts[i]!)), hint: () => [note([3.0, -2.6], 'off the line: moves', 15)] },
    { test: (p, { m, pts }) => D4[m]!.kind === 'flip' && pts.some((q, i) => fixedBy(m, q) && !p.includes(i)), hint: () => [note([3.0, -2.6], 'on the line: stays', 15)] },
  ],
});

// ═════════════ groups.subgroups ═════════════
const SUBSETS: number[][] = [
  [E, R2], [E, R1, R2, R3], [E, FH], [E, FV], [E, FD], [E, FA], [E, FH, FV, R2], [E, FD, FA, R2],
  [E, R1], [R1, R3], [E, FH, FV], [E, FH, FD], [E, R1, R2], [FH, FV, R2], [E, R2, FH], [E, R1, R3], [FD], [E, FD, FH, R2],
];
/** A card: the moves of a subset in a row. */
const subsetCard = (S: readonly number[]) => scene2([-2.75, -1.1, 2.75, 1.1],
  ...S.flatMap((i, j) => moveIcon(i, [(j - (S.length - 1) / 2) * 1.3, 0], 0.52, 'accent', 11)));
/** Why a set of moves is not a group, drawn in one row: "X: a then b = c ∉" or "X: no stay". */
function whyRow(S: readonly number[], letter: string, c: V2, role: Role): El2[] {
  const t = (at: V2, s: string, size = 16): El2 => ({ k: 'text', at, text: s, role, size });
  if (!S.includes(E)) return [t(add2(c, [-0.6, 0]), `${letter}:`, 17), t(add2(c, [0.5, 0]), 'no stay', 16)];
  const [a, b, x] = escape(S)!;
  return [t(add2(c, [-2.5, 0]), `${letter}:`, 17), ...moveIcon(a, add2(c, [-1.7, 0]), 0.36, role, 8), t(add2(c, [-0.85, 0]), 'then', 12),
    ...moveIcon(b, add2(c, [0, 0]), 0.36, role, 8), t(add2(c, [0.7, 0]), '=', 18), ...moveIcon(x, add2(c, [1.4, 0]), 0.36, role, 8), t(add2(c, [2.1, 0]), '∉', 18)];
}
const pickSubgroups = defineProbe<{ ids: number[] }, number[]>({
  id: 'groups.subgroups/pick-subgroups', concept: 'groups.subgroups', pattern: 'pick-picture', prompt: 'Pick every set that is a group', difficulty: 2,
  generate: (r) => {
    const g = SUBSETS.map((S, k) => (isGroup(S) ? k : -1)).filter((k) => k >= 0), ng = SUBSETS.map((S, k) => (isGroup(S) ? -1 : k)).filter((k) => k >= 0);
    const m = r.int(2, 3);
    return { ids: r.shuffle([...r.shuffle([...g]).slice(0, m), ...r.shuffle([...ng]).slice(0, 6 - m)]) };
  },
  scene: () => scene2([-11.3, -2.6, 11.3, 2.6],
    txt([0, 1.95], 'all 8 moves', 'given', 18),
    ...D4.flatMap((_, i) => moveIcon(i, [(i - 3.5) * 1.6, 0.4], 0.6, 'accent', 13)),
    txt([0, -1.3], 'stay + combos + undos', 'given', 18)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => subsetCard(SUBSETS[k]!)) }),
  truth: ({ ids }) => ids.map((k, i) => (isGroup(SUBSETS[k]!) ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => {
    const bads = ids.map((k, i) => [k, i] as const).filter(([k]) => !isGroup(SUBSETS[k]!));
    return [truthText([0, -2.15], ids.map((k, i) => (isGroup(SUBSETS[k]!) ? L(i) : '')).filter(Boolean).join(' · '), 22),
      ...bads.flatMap(([k, i], j) => whyRow(SUBSETS[k]!, L(i), [j % 2 === 0 ? -8.6 : 9.0, j < 2 ? 0.9 : -0.9], 'truth'))];
  },
  hints: ({ ids }) => {
    const bad = ids.findIndex((k) => !isGroup(SUBSETS[k]!));
    return [
      [ring([-5.6, 0.4], 0.85)],
      [note([-4.2, -2.1], 'combos stay inside', 15)],
      [note([4.6, -2.1], `${ids.filter((k) => isGroup(SUBSETS[k]!)).length} are groups`, 15)],
      whyRow(SUBSETS[ids[bad]!]!, L(bad), [9.0, 0], 'hint'),
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => !SUBSETS[ids[i]!]!.includes(E)), hint: ({ ids }, p) => [note([0, -2.15], `${L(p!.find((x) => !SUBSETS[ids[x]!]!.includes(E))!)} has no stay`, 15)] },
    { test: (p, { ids }) => p.some((i) => !isGroup(SUBSETS[ids[i]!]!)), hint: () => [note([0, -2.15], 'combine two of them', 15)] },
  ],
});

/** A 12-step dial: two turns make a group of turns. How many turns does it hold? */
const DR = 2.3;
const tickAt = (j: number, rr = DR): V2 => sc2(unit((90 + 30 * j) * DEG), rr);
const turnsMade = (s1: number, s2: number) => 12 / gcd(gcd(Math.abs(s1), Math.abs(s2)), 12);
const ordOf = (s: number) => 12 / gcd(Math.abs(s), 12);
const clockTurns = defineProbe<{ s1: number; s2: number }, number>({
  id: 'groups.subgroups/clock-turns', concept: 'groups.subgroups', pattern: 'count', prompt: 'How many turns does this group hold?', difficulty: 3,
  generate: (r) => {
    // ~60%: neither turn alone makes the group, so the two must be combined (answers 12 or 6);
    // the rest: one turn already makes it (answers 4, 3 or 6). No answer value above ~35%.
    const sg = () => r.sign();
    const pairs: [number, number][] = [
      [sg() * 3, sg() * 4], [sg() * 3, sg() * 4], [sg() * 3, sg() * 4], [sg() * 2, sg() * 3], [sg() * 2, sg() * 3], // 12, combined
      [4, 6], [-4, 6], [sg() * 4, 6], [sg() * 4, 6],                                                             // 6, combined
      [3, 6], [-3, 6], [3, -3],                                                                                  // 4, one turn is enough
      [4, -4], [-4, 4],                                                                                            // 3
      [sg() * 2, r.pick([6, -4, 4, -2 * sg()])],                                                                 // 6, one turn is enough
    ];
    for (;;) {
      const [a, b] = r.pick(pairs), [s1, s2] = r() < 0.5 ? [a, b] : [b, a];
      if (s1 === s2) continue;
      return { s1, s2 };
    }
  },
  scene: ({ s1, s2 }) => scene2([-3.9, -3.3, 7.4, 3.3],
    { k: 'circle', c: [0, 0], r: DR, role: 'fixed' },
    ...Array.from({ length: 12 }, (_, j) => dot(tickAt(j), 'given', undefined, 4)),
    dot(tickAt(0), 'accent', undefined, 9), txt(add2(tickAt(0), [0, 0.5]), '0°', 'accent', 14),
    ...turnArrow([0, 0], DR - 0.55, 90 * DEG, (90 + 30 * s1) * DEG, 'accent', sgnDeg(30 * s1)),
    ...turnArrow([0, 0], DR - 1.05, 90 * DEG, (90 + 30 * s2) * DEG, 'accent', sgnDeg(30 * s2)),
    txt([5.0, 1.5], 'made from', 'given', 16), txt([5.0, 0.6], `${sgnDeg(30 * s1)} and ${sgnDeg(30 * s2)}`, 'accent', 22),
    txt([5.0, -0.5], '0° counts', 'fixed', 14)),
  widget: () => ({ k: 'count', max: 12, start: 0 }),
  truth: ({ s1, s2 }) => turnsMade(s1, s2),
  reveal: ({ s1, s2 }) => { const T = turnsMade(s1, s2), st = 12 / T; return [...Array.from({ length: T }, (_, j) => truthPoint(tickAt(j * st))), truthText([5.0, -1.6], `${T} turns, ${sgnDeg(30 * st).replace('+', '')} apart`, 18)]; },
  hints: ({ s1, s2 }) => [
    [ring(tickAt(0), 0.45)],
    [...turnArrow([0, 0], DR + 0.4, (90 + 30 * s1) * DEG, (90 + 30 * (s1 + s2)) * DEG, 'hint'), note([5.0, -1.6], 'combine them', 15)],
    [note([5.0, -2.3], turnsMade(s1, s2) > Math.max(ordOf(s1), ordOf(s2)) ? `at least ${Math.max(ordOf(s1), ordOf(s2))}` : 'one turn enough?', 16)],
    [s1, s2, s1 + s2, 2 * s1].map((s) => mark(tickAt(s, DR))),
  ],
  misconceptions: [
    { test: (v, { s1, s2 }) => (v === 2 || v === 3) && turnsMade(s1, s2) > 3, hint: () => [note([5.0, 2.5], 'combos count too', 15)] },
    { test: (v, { s1, s2 }) => v === Math.max(ordOf(s1), ordOf(s2)) && turnsMade(s1, s2) > v, hint: () => [note([5.0, 2.5], 'mix both turns', 15)] },
    { test: (v, { s1, s2 }) => v === turnsMade(s1, s2) - 1, hint: () => [note([5.0, 2.5], 'count 0° too', 15)] },
  ],
});

/** Three moves of a 4-move group are shown: which move completes it? */
const FOURS: number[][] = [[E, R1, R2, R3], [E, FH, FV, R2], [E, FD, FA, R2]];
const completeGroup = defineProbe<{ g: number; hid: number; opts: number[]; answer: number }, number>({
  id: 'groups.subgroups/complete-group', concept: 'groups.subgroups', pattern: 'pick-picture', prompt: 'Which move completes the group?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const g = r.int(0, 2), hid = r.pick(FOURS[g]!.filter((x) => x !== E));
      // one wrong option is a move already shown, so the missing one must be found by combining
      const shown = r.pick(FOURS[g]!.filter((x) => x !== E && x !== hid));
      const others = r.shuffle([R1, R2, R3, FH, FV, FD, FA].filter((x) => !FOURS[g]!.includes(x)));
      if (g > 0 && !others.slice(0, 2).some((x) => x === R1 || x === R3)) continue;
      const wrong = [shown, ...others.slice(0, 2)];
      if (!wrong.some((x) => isTurn(x) === isTurn(hid))) continue;   // the answer is never the odd one out
      const { options, answer } = shuffled(r, hid, wrong);
      return { g, hid, opts: options, answer };
    }
  },
  scene: ({ g, hid }) => {
    const shown = FOURS[g]!.filter((x) => x !== hid);
    return scene2([-6, -2.6, 6, 2.6],
      txt([0, 2.0], 'make it a group', 'given', 18),
      txt([-5.1, 0], '{', 'given', 80), txt([5.1, 0], '}', 'given', 80),
      ...shown.flatMap((i, j) => moveIcon(i, [-3.45 + j * 2.3, 0], 0.85, 'accent', 16)),
      sqr([3.45, 0], 0.85, 'ghost', true, 2), txt([3.45, 1.25], '?', 'ghost', 28));
  },
  widget: ({ opts }) => ({ k: 'choice', options: opts.map((i) => scene2([-1.9, -1.4, 1.9, 1.4], ...moveIcon(i, [0, 0], 1.0, 'accent', 18))) }),
  truth: ({ answer }) => answer,
  reveal: ({ hid }) => moveIcon(hid, [3.45, 0], 0.85, 'truth', 16).map((e) => (e.role === 'fixed' ? { ...e, role: 'truth' as Role } : e)),
  hints: ({ g, hid }) => {
    const shown = FOURS[g]!.filter((x) => x !== hid && x !== E);
    let pair: [number, number] = [shown[0]!, shown[0]!];
    for (const x of shown) for (const y of shown) if (then(x, y) === hid) { pair = [x, y]; }
    return [
      [ring([3.45, 0], 1.25)],
      [note([-4.3, -1.95], 'combine two shown', 15)],
      [note([4.3, -1.95], D4[hid]!.kind === 'flip' ? 'it is a flip' : 'it is a turn', 15)],
      [...moveIcon(pair[0], [-1.2, -1.95], 0.36, 'hint', 9), note([0, -1.95], 'then', 14), ...moveIcon(pair[1], [1.2, -1.95], 0.36, 'hint', 9), note([2.1, -1.95], '= ?', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { g, hid, opts }) => FOURS[g]!.includes(opts[p]!) && opts[p] !== hid, hint: () => [note([0, 1.4], 'already in it', 15)] },
    { test: (p, { g, opts }) => g > 0 && (opts[p] === R1 || opts[p] === R3), hint: () => [note([0, 1.4], '±90° breaks it', 15)] },
    { test: (p, { g, opts }) => g === 0 && D4[opts[p]!]!.kind === 'flip', hint: () => [note([0, 1.4], 'turns + turns = turns', 15)] },
  ],
});

// ═════════════ groups.homomorphism ═════════════
interface HMap { label: string; f?: (x: number) => number; rotOff?: number; ok: boolean }
const HMAPS: HMap[] = [
  { label: 'x ↦ 2x', f: (x) => 2 * x, ok: true },
  { label: 'x ↦ −x', f: (x) => -x, ok: true },
  { label: 'x ↦ 3x', f: (x) => 3 * x, ok: true },
  { label: 'x ↦ x/2', f: (x) => x / 2, ok: true },
  { label: 'θ ↦ R(θ)', rotOff: 0, ok: true },
  { label: 'x ↦ x + 1', f: (x) => x + 1, ok: false },
  { label: 'x ↦ x²', f: (x) => x * x, ok: false },
  { label: 'x ↦ |x|', f: (x) => Math.abs(x), ok: false },
  { label: 'x ↦ 2x − 1', f: (x) => 2 * x - 1, ok: false },
  { label: 'x ↦ x³', f: (x) => x * x * x, ok: false },
  { label: 'θ ↦ R(θ + 90°)', rotOff: 90, ok: false },
];
const ROT_OK = 4, ROT_BAD = 10;
/** A card: the rule, a little graph (or a dial for turn maps) showing where 0 goes. */
function mapCard(m: HMap): Scene2 {
  const els: El2[] = [txt([0, 2.45], m.label, 'given', 18)];
  if (m.f) {
    const f = m.f, xs = Array.from({ length: 81 }, (_, k) => -2 + k * 0.05).filter((x) => Math.abs(f(x)) <= 1.9);
    els.push(seg([-2.1, 0], [2.1, 0], 'fixed', 1.2), seg([0, -1.95], [0, 1.95], 'fixed', 1.2),
      { k: 'param', f: (s) => [s, f(s)], from: xs[0]!, to: xs[xs.length - 1]!, role: 'accent', width: 2.5 },
      dot([0, f(0)], 'given', undefined, 5));
  } else {
    els.push({ k: 'circle', c: [0, 0], r: 1.6, role: 'fixed' }, arr([0, 0], [1.6, 0], 'fixed'),
      arr([0, 0], sc2(unit((m.rotOff ?? 0) * DEG), 1.6), 'accent', 'φ(0)', 3));
  }
  return scene2([-2.4, -2.1, 2.4, 2.9], ...els);
}
/** Why a map breaks φ(a + b) = φ(a) + φ(b): φ(0) is not the do-nothing, or φ(1 + 1) ≠ φ(1) + φ(1). */
const homWhy = (m: HMap, letter: string) => (m.f
  ? (Math.abs(m.f(0)) > 1e-9 ? `${letter}: φ(0) = ${n(m.f(0))}` : `${letter}: φ(2) = ${n(m.f(2))}, not ${n(2 * m.f(1))}`)
  : `${letter}: φ(0) turns`);
const pickHoms = defineProbe<{ ids: number[] }, number[]>({
  id: 'groups.homomorphism/pick-homs', concept: 'groups.homomorphism', pattern: 'pick-picture', prompt: 'Pick every map that keeps the rule', difficulty: 3,
  generate: (r) => {
    const okIds = [0, 1, 2, 3], badIds = [5, 6, 7, 8, 9];
    const withRot = r() < 0.75, withBadRot = r() < 0.5;
    const nOk = r.int(2, 3) - (withRot ? 1 : 0), nBad = 6 - nOk - (withRot ? 1 : 0) - (withBadRot ? 1 : 0);
    const ids = [...r.shuffle([...okIds]).slice(0, nOk), ...(withRot ? [ROT_OK] : []), ...(withBadRot ? [ROT_BAD] : []), ...r.shuffle([...badIds]).slice(0, nBad)];
    return { ids: r.shuffle(ids) };
  },
  scene: () => scene2([-7, -4.4, 7, 3.1],
    txt([0, 2.55], 'φ(a + b) = φ(a) + φ(b)', 'given', 24),
    { k: 'numberline', from: 0, to: 5, step: 1, y: 0.9, role: 'fixed', labels: false },
    { k: 'numberline', from: 0, to: 5, step: 1, y: -1.2, role: 'fixed', labels: false },
    txt([-0.9, 0.9], 'x', 'given', 18), txt([-0.9, -1.2], 'φ', 'given', 18),
    ...[[0, 1, 'a'], [1, 3, 'b']].flatMap(([s, e, l]) => [arr([s as number, 1.15], [e as number, 1.15], 'given', undefined, 2.5), txt([((s as number) + (e as number)) / 2, 1.5], l as string, 'given', 15)]),
    ...[[0, 1.5, 'φ(a)'], [1.5, 4.5, 'φ(b)']].flatMap(([s, e, l]) => [arr([s as number, -0.95], [e as number, -0.95], 'accent', undefined, 2.5), txt([((s as number) + (e as number)) / 2, -0.55], l as string, 'accent', 15)]),
    seg([3, 0.75], [4.5, -1.05], 'fixed', 1.5, true), txt([4.8, 0.2], 'x ↦ 1.5x ✓', 'given', 15),
    txt([-4.6, 0.6], 'turn maps:', 'given', 16), txt([-4.6, -0.2], 'R(a)R(b) = R(a + b)', 'given', 16),
    txt([0, -2.55], 'φ(0) is the do-nothing', 'fixed', 14)),
  widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => mapCard(HMAPS[k]!)) }),
  truth: ({ ids }) => ids.map((k, i) => (HMAPS[k]!.ok ? i : -1)).filter((i) => i >= 0),
  reveal: ({ ids }) => [truthText([4.6, -2.0], ids.map((k, i) => (HMAPS[k]!.ok ? L(i) : '')).filter(Boolean).join(' · '), 22),
    // every card's verdict: ✓, or the test it fails
    ...ids.map((k, i) => truthText([-4.6 + (i % 3) * 4.6, i < 3 ? -3.3 : -4.0], HMAPS[k]!.ok ? `${L(i)}: ✓` : homWhy(HMAPS[k]!, L(i)), 16))],
  hints: ({ ids }) => {
    const bad = ids.findIndex((k) => !HMAPS[k]!.ok), why = homWhy(HMAPS[ids[bad]!]!, L(bad));
    return [
      [seg([-2.6, 2.1], [2.6, 2.1], 'hint', 3), seg([-0.15, -1.75], [4.65, -1.75], 'hint', 3)],
      [note([-4.6, -1.3], 'test a = 0 first', 15)],
      [note([-4.6, -2.0], `${ids.filter((k) => HMAPS[k]!.ok).length} keep the rule`, 16)],
      [note([4.6, -2.65], why, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ids }) => p.some((i) => ids[i] === 5 || ids[i] === 8), hint: () => [note([-4.6, 2.0], 'shifts break φ(0)', 15)] },
    { test: (p, { ids }) => p.some((i) => ids[i] === 6 || ids[i] === 7 || ids[i] === 9), hint: () => [note([-4.6, 2.0], 'try a = b = 1', 15)] },
    { test: (p, { ids }) => ids.includes(ROT_OK) && !p.includes(ids.indexOf(ROT_OK)), hint: () => [note([-4.6, 2.0], 'turns add too', 15)] },
  ],
});

/** φ(t) = turn the frame by t·α. Given φ(1), place φ(n). */
const powRot = (al: number, k: number): Mat => (k === 0 ? rot2(0) : chain(...Array.from({ length: Math.abs(k) }, () => rot2(Math.sign(k) * al * DEG))));
const angOf = (A: Mat) => Math.atan2(A[1]![0]!, A[0]![0]!);
const framePower = defineProbe<{ al: number; k: number }, { t: number; x: number; y: number }>({
  id: 'groups.homomorphism/frame-power', concept: 'groups.homomorphism', pattern: 'place-frame', prompt: 'φ(1) is shown. Where is φ(n)?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const k = r.pick([3, 3, 4, -1, -2, 3]), al = r.sign() * r.pick([25, 30, 40, 45, 50, 60, 70]);
      if (Math.abs(k * al) > 170 || Math.abs(k * al) < 40) continue;
      return { al, k };
    }
  },
  scene: ({ al, k }) => scene2([-3.6, -3.4, 6.4, 2.6],
    { k: 'circle', c: [0, 0], r: 1.6, role: 'fixed', dash: true },
    { k: 'frame', pose: { t: 0, x: 0, y: 0 }, len: 1, role: 'fixed', dash: true }, txt(sc2(unit(0), 1.95), 'φ(0)', 'fixed', 14),
    { k: 'frame', pose: { t: al * DEG, x: 0, y: 0 }, len: 1, role: 'given' }, txt(sc2(unit(al * DEG), 1.95), 'φ(1)', 'given', 15),
    ...turnArrow([0, 0], 0.55, 0, al * DEG, 'accent'), txt(sc2(unit((al / 2) * DEG), 0.95), sgnDeg(al), 'accent', 13),
    { k: 'numberline', from: -2, to: 4, step: 1, y: -2.6, role: 'fixed' },
    dot([0, -2.6], 'fixed', undefined, 6), dot([1, -2.6], 'given', undefined, 7), dot([k, -2.6], 'accent', `n = ${k}`, 8),
    txt([4.0, 1.9], `φ(${k}) = ?`, 'accent', 26), txt([4.0, 1.0], 'φ(s + t) = φ(s)φ(t)', 'given', 15)),
  widget: () => ({ k: 'frame', start: { t: 0, x: 0, y: 0 }, snap: { pos: 0.5, ang: 5 * DEG } }),
  truth: ({ al, k }) => ({ t: angOf(powRot(al, k)), x: 0, y: 0 }),
  reveal: ({ al, k }) => [{ k: 'frame', pose: { t: angOf(powRot(al, k)), x: 0, y: 0 }, len: 1, role: 'truth' }, txt(sc2(unit(angOf(powRot(al, k))), 1.95), `φ(${k})`, 'truth', 15),
    truthText([4.0, -0.2], `${k} × ${sgnDeg(al)} = ${sgnDeg(k * al)}`, 18)],
  hints: ({ al, k }) => {
    const t = k * al, off = (t > 0 ? 1 : -1) * 12;
    const step = k === 4 ? 2 : k === 3 ? 2 : k === -2 ? -1 : 0;
    return [
      [ring(sc2(unit(al * DEG), 1.0), 0.35)],
      k > 0 ? [...turnArrow([0, 0], 1.35, al * DEG, (al + al * 0.8) * DEG, 'hint'), note([4.0, 0.2], 'same turn again', 15)]
        : [...turnArrow([0, 0], 1.35, 0, -al * 0.8 * DEG, 'hint'), note([4.0, 0.2], 'undo the turn', 15)],
      [wedge([0, 0], 1.8, (t - 30 + off) * DEG, (t + 30 + off) * DEG)],
      step !== 0
        ? [{ k: 'frame', pose: { t: step * al * DEG, x: 0, y: 0 }, len: 1, role: 'hint' }, note(sc2(unit(step * al * DEG), 2.0), `φ(${step})`, 14)]
        : [note([4.0, -0.6], 'φ(1)φ(−1) = φ(0)', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { al, k }) => angleDiff(p.t, -k * al * DEG) < 10 * DEG, hint: ({ k }) => [note([4.0, -1.4], k > 0 ? 'turn the same way' : 'n < 0: turn back', 15)] },
    { test: (p, { al }) => angleDiff(p.t, al * DEG) < 10 * DEG, hint: ({ k }) => [note([4.0, -1.4], `${k} turns, not 1`, 15)] },
    { test: (p, { al, k }) => angleDiff(p.t, (k + 1) * al * DEG) < 10 * DEG || angleDiff(p.t, (k - 1) * al * DEG) < 10 * DEG, hint: ({ k, al }) => [note([4.0, -1.4], `${k} turns of ${sgnDeg(al)}`, 15)] },
  ],
});

/** A map from (numbers, +) to (positive numbers, ×): φ(a + b) = φ(a)·φ(b). */
const XD = 6; // domain stretch: t sits at x = 6t
const plusToTimes = defineProbe<{ c: number; a: number; b: number }, number>({
  id: 'groups.homomorphism/plus-to-times', concept: 'groups.homomorphism', pattern: 'place-point', prompt: 'Where does φ send a + b?', difficulty: 3,
  generate: (r) => {
    const [c, a, b] = r.pick([[2, 1, 2], [2, 2, 1], [2, 1, 3], [2, 3, 1], [2, 2, 2], [3, 1, 1], [3, 1, 2], [3, 2, 1]] as const);
    return { c, a, b };
  },
  scene: ({ c, a, b }) => {
    const P = c ** a, Q = c ** b, map = (t: number, v: number, role: Role): El2 => ({ ...arr([XD * t, 2.05], [v, 0.25], role, undefined, 1.8), dash: true });
    return scene2([-1.6, -2.5, 29.6, 3.5],
      { k: 'numberline', from: 0, to: 28, step: 1, role: 'fixed' },
      seg([-0.5, 2.3], [24.5, 2.3], 'fixed', 2),
      ...[0, 1, 2, 3, 4].flatMap((t) => [seg([XD * t, 2.15], [XD * t, 2.45], 'fixed', 2), txt([XD * t, 2.85], String(t), 'given', 16)]),
      txt([-1.0, 2.3], 'x', 'given', 18), txt([-1.0, 0.5], 'φ', 'given', 18),
      map(0, 1, 'fixed'), dot([0, 2.3], 'fixed', undefined, 6), txt([1.4, 0.55], 'φ(0) = 1', 'fixed', 13),
      map(a, P, 'given'), dot([XD * a, 2.3], 'given', a === b ? 'a = b' : 'a', 7),
      ...(a !== b ? [map(b, Q, 'given'), dot([XD * b, 2.3], 'given', 'b', 7)] : []),
      dot([XD * (a + b), 2.3], 'accent', 'a + b', 8),
      txt([18, -1.4], 'φ(s + t) = φ(s) · φ(t)', 'given', 20),
      txt([5, -1.4], a === b ? `φ(a) = ${P}` : `φ(a) = ${P}, φ(b) = ${Q}`, 'given', 17));
  },
  widget: () => ({ k: 'value', min: 0, max: 28, step: 1, start: 0, display: 'numberline' }),
  truth: ({ c, a, b }) => c ** a * c ** b,
  reveal: ({ c, a, b }) => [{ ...arr([XD * (a + b), 2.05], [c ** (a + b), 0.25], 'truth', undefined, 2.2) }, truthPoint([c ** (a + b), 0], String(c ** (a + b))), truthText([26, 1.3], `${c ** a} × ${c ** b}`, 18)],
  hints: ({ c, a, b }) => {
    const T = c ** (a + b), lo = Math.max(0, T - (T % 2 === 0 ? 3 : 2)), hi = Math.min(28, lo + 5);
    return [
      [ring([XD * (a + b), 2.3], 0.7)],
      [note([26, 2.9], '+ becomes ×', 16)],
      [bracket(lo, hi)],
      [note([26, 2.1], `${c ** a} × ${c ** b} = ?`, 16)],
    ];
  },
  misconceptions: [
    { test: (v, { c, a, b }) => v === c ** a + c ** b && c ** a + c ** b !== c ** (a + b), hint: () => [note([12, 1.2], '× not +', 16)] },
    { test: (v, { a, b }) => v === a + b, hint: () => [note([12, 1.2], 'φ moves numbers', 16)] },
    { test: (v, { c, a, b }) => v === c * (a + b), hint: () => [note([12, 1.2], 'φ(2) = φ(1)·φ(1)', 16)] },
  ],
});

export const probes = [
  combineTurns, undoMove, backHome, threeMoves,
  closedSets, pickGroups, inverseMatrix, rotationProduct,
  pickCommuting, whichCommutative, otherOrder, shiftTurn,
  twoMoves, orbitSize, fixedPoints,
  pickSubgroups, clockTurns, completeGroup,
  pickHoms, framePower, plusToTimes,
];
