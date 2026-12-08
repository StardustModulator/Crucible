// Stability, part 1: rest points, Lyapunov's definitions, energy bowls and level sets, the direct
// and indirect methods, damped oscillators, ω-limit and invariant sets, LaSalle.
// Every probe is a picture: phase portraits, level sets, decaying or growing curves to sketch.
import {
  defineProbe, scene2, ring, nudge, bracket, note, mark, box,
  truthPoint, truthArrow, truthText, truthFrame, scramble, n, PI, DEG,
  type El2, type V2, type Role, type Scene2, type Rng,
} from '../kit.ts';
import { rk4, clamp, angleDiff, eig2, solve, type Mat } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type Box4 = readonly [number, number, number, number];
type F2 = (p: V2) => V2;
interface Ex { dash?: boolean; opacity?: number }
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, ex: Ex = {}): El2 => ({ k: 'segment', a, b, role, width, ...ex });
const arr = (from: V2, to: V2, role: Role = 'given', width = 2.5, label?: string): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, size = 16, role: Role = 'given'): El2 => ({ k: 'text', at, text, size, role });
const pt = (at: V2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const poly = (pts: readonly V2[], role: Role = 'given', width = 2, ex: Ex & { closed?: boolean; fill?: boolean } = {}): El2 => ({ k: 'polyline', pts, role, width, ...ex });
const area = (pts: readonly V2[], role: Role = 'accent', opacity = 0.3): El2 => ({ k: 'polyline', pts, role, width: 1.5, closed: true, fill: true, opacity });
const circ = (c: V2, r: number, role: Role = 'given', ex: Ex & { fill?: boolean; label?: string } = {}): El2 => ({ k: 'circle', c, r, role, ...ex });
const fld = (f: F2, step = 1, ex: Ex & { scale?: number; region?: Box4; role?: Role; ticks?: boolean } = {}): El2 => ({ k: 'field', f, step, role: 'fixed', ...ex });
/** Direction-only field with readable shafts (for small cards): every arrow 0.7·step long. */
const dirFld = (f: F2, step: number, ex: Ex & { region?: Box4; role?: Role } = {}): El2 =>
  fld((p) => { const d = f(p), m = Math.hypot(d[0], d[1]); return m < 1e-9 ? [0, 0] : [d[0] / m, d[1] / m]; }, step, { scale: 0.7 * step, ...ex });
const inBox = (p: V2, b: Box4) => p[0] >= b[0] - 1e-9 && p[0] <= b[2] + 1e-9 && p[1] >= b[1] - 1e-9 && p[1] <= b[3] + 1e-9;
/** Split a polyline into the pieces that stay inside the box. */
function clipPts(pts: readonly V2[], b: Box4, role: Role = 'given', width = 2.5, ex: Ex = {}): El2[] {
  const out: El2[] = [];
  let cur: V2[] = [];
  const flush = () => { if (cur.length > 1) out.push(poly(cur, role, width, ex)); cur = []; };
  for (const p of pts) { if (Number.isFinite(p[0]) && Number.isFinite(p[1]) && inBox(p, b)) cur.push(p); else flush(); }
  flush();
  return out;
}
/** y = f(x) on [x0, x1], clipped to the box. */
const plot = (f: (x: number) => number, x0: number, x1: number, b: Box4, role: Role = 'given', width = 2.5, ex: Ex = {}, N = 80) =>
  clipPts(Array.from({ length: N + 1 }, (_, k): V2 => { const x = x0 + ((x1 - x0) * k) / N; return [x, f(x)]; }), b, role, width, ex);
const xsOf = (from: number, to: number, count: number) => Array.from({ length: count }, (_, k) => from + ((to - from) * k) / (count - 1));
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);
const sketchJudge = <I,>(truth: (i: I) => number[], tol: number) => (p: number[], i: I) => { const e = rms(p, truth(i)); return { ok: e <= tol, err: e }; };
const last = <T,>(xs: readonly T[]): T => xs[xs.length - 1]!;
const lineErr = (p: number, ang: number) => Math.min(angleDiff(p, ang), angleDiff(p, ang + PI));
/** Follow a planar field from p0 for time T (RK4) and return the path. */
function flowPath(F: F2, p0: V2, T: number, N = 160): V2[] {
  const h = T / N, out: V2[] = [p0]; let x = [p0[0], p0[1]];
  for (let k = 0; k < N; k++) { x = rk4((_t, y) => { const d = F([y[0]!, y[1]!]); return [d[0], d[1]]; }, 0, x, h); out.push([x[0]!, x[1]!]); }
  return out;
}
/** Integrate ẋ = f(x) and return every state. */
function simStates(f: (x: number[]) => number[], x0: number[], T: number, N: number): number[][] {
  const h = T / N, out = [x0]; let x = x0;
  for (let k = 0; k < N; k++) { x = rk4((_t, y) => f(y), 0, x, h); out.push(x); }
  return out;
}
/** `count` evenly spaced picks from a list. */
const every = <T,>(xs: readonly T[], count: number): T[] => Array.from({ length: count }, (_, k) => xs[Math.round((k * (xs.length - 1)) / (count - 1))]!);
/** A trajectory drawn until it leaves the box, with an arrowhead at fraction `at` of its drawn length. */
function trajEls(F: F2, p0: V2, T: number, b: Box4, role: Role = 'given', width = 2, N = 90, at = 0.35): El2[] {
  const fw = flowPath(F, p0, T, N), cut = fw.findIndex((p) => !inBox(p, b)), pts = cut < 0 ? fw : fw.slice(0, cut);
  if (pts.length < 3) return [];
  // place the head by arc length, so a path that starts slowly (a source) still shows its head away from the start
  const cum = [0]; for (let k = 1; k < pts.length; k++) cum.push(cum[k - 1]! + Math.hypot(pts[k]![0] - pts[k - 1]![0], pts[k]![1] - pts[k - 1]![1]));
  const j = Math.min(pts.length - 1, Math.max(1, cum.findIndex((L) => L >= at * last(cum)))), a = pts[j - 1]!, c = pts[j]!;
  return [poly(pts, role, width), arr(a, [a[0] + (c[0] - a[0]) * 0.05, a[1] + (c[1] - a[1]) * 0.05], role, width)];
}
/** Time-plot axes: t along y = 0 from 0 (world X = S·t), value axis at X = 0. */
function tAxes(Xmax: number, y0: number, y1: number, tl = 't', yl = 'x', ticks: { at: number; label: string }[] = []): El2[] {
  return [
    arr([0, 0], [Xmax + 0.6, 0], 'fixed', 1.8), arr([0, y0], [0, y1], 'fixed', 1.8),
    txt([Xmax + 0.6, -0.45], tl, 15, 'fixed'), txt([-0.5, y1 - 0.1], yl, 15, 'fixed'),
    ...ticks.flatMap((k): El2[] => [seg([k.at, -0.1], [k.at, 0.1], 'fixed', 1.5), txt([k.at, -0.45], k.label, 13, 'fixed')]),
  ];
}
const intTicks = (T: number, S: number, step = 1) => Array.from({ length: Math.floor(T / step + 1e-9) }, (_, k) => ({ at: (k + 1) * step * S, label: n((k + 1) * step) }));
/** Value ticks on the y-axis at world heights `ys` with labels. */
const yTicks = (ys: readonly [number, string][], x = 0): El2[] => ys.flatMap(([y, l]): El2[] => [seg([x - 0.1, y], [x + 0.1, y], 'fixed', 1.5), txt([x - 0.5, y], l, 12, 'fixed')]);
/** Phase-plane axes through the origin of a box. */
const axes2 = (b: Box4, xl = 'x₁', yl = 'x₂', c: V2 = [0, 0]): El2[] => [
  arr([b[0] + 0.1, c[1]], [b[2] - 0.1, c[1]], 'fixed', 1.4), arr([c[0], b[1] + 0.1], [c[0], b[3] - 0.1], 'fixed', 1.4),
  txt([b[2] - 0.35, c[1] - 0.4], xl, 14, 'fixed'), txt([c[0] + 0.45, b[3] - 0.3], yl, 14, 'fixed'),
];
/** Points of the level set V = c, found along rays from `o` (V must grow along each ray). Open pieces where a ray never reaches c. */
function levelPieces(V: (p: V2) => number, c: number, rMax: number, N = 72, o: V2 = [0, 0]): V2[][] {
  const at = (th: number): V2 | null => {
    const u: V2 = [Math.cos(th), Math.sin(th)], P = (r: number): V2 => [o[0] + r * u[0], o[1] + r * u[1]];
    if (V(P(rMax)) < c) return null;
    let lo = 0, hi = rMax;
    for (let k = 0; k < 40; k++) { const m = (lo + hi) / 2; if (V(P(m)) < c) lo = m; else hi = m; }
    return P((lo + hi) / 2);
  };
  const ps = Array.from({ length: N }, (_, k) => at((2 * PI * k) / N));
  if (ps.every(Boolean)) return [[...(ps as V2[]), ps[0]!]];
  const start = ps.findIndex((p) => !p), out: V2[][] = [];
  let cur: V2[] = [];
  for (let k = 1; k <= N; k++) { const p = ps[(start + k) % N]; if (p) cur.push(p); else { if (cur.length > 1) out.push(cur); cur = []; } }
  if (cur.length > 1) out.push(cur);
  return out;
}
const levelEls = (V: (p: V2) => number, c: number, rMax: number, role: Role = 'fixed', width = 1.5, ex: Ex = {}, b?: Box4): El2[] =>
  levelPieces(V, c, rMax).flatMap((pc) => (b ? clipPts(pc, b, role, width, ex) : [poly(pc, role, width, ex)]));
const ellipsePts = (c: V2, a: number, b: number, rot = 0, N = 64): V2[] => Array.from({ length: N + 1 }, (_, k) => {
  const s = (2 * PI * k) / N, x = a * Math.cos(s), y = b * Math.sin(s);
  return [c[0] + x * Math.cos(rot) - y * Math.sin(rot), c[1] + x * Math.sin(rot) + y * Math.cos(rot)];
});
const circlePts = (c: V2, r: number, N = 64) => ellipsePts(c, r, r, 0, N);
const linF = (A: Mat): F2 => ([x, y]) => [A[0]![0]! * x + A[0]![1]! * y, A[1]![0]! * x + A[1]![1]! * y];
const sum = (xs: readonly number[]) => xs.reduce((s, x) => s + x, 0);
/** Shuffle 0..k-1 and keep `count`. */
const pickSome = <T,>(r: Rng, xs: readonly T[], count: number): T[] => r.shuffle([...xs]).slice(0, count);
/** Choose `count` cards from a pool of {ok} entries with at least one right and one wrong. */
function pickCards(r: Rng, okFlags: readonly boolean[], count = 4): number[] {
  for (;;) {
    const ids = pickSome(r, okFlags.map((_, k) => k), count);
    const k = ids.filter((j) => okFlags[j]).length;
    if (k >= 1 && k < count) return ids;
  }
}

// Linear phase-portrait thumbnails.
type Kind = 'sink' | 'spiralIn' | 'center' | 'saddle' | 'source' | 'spiralOut';
const KA: Record<Kind, Mat[]> = {
  sink: [[[-1.2, 0], [0, -0.6]], [[-1, 0.6], [0, -1.4]]],
  spiralIn: [[[-0.35, 1.4], [-1.4, -0.35]], [[-0.3, 2], [-1, -0.3]]],
  center: [[[0, 1.3], [-1.3, 0]], [[0, 1.8], [-0.9, 0]]],
  saddle: [[[1, 0], [0, -1]], [[0, 1], [1, 0]]],
  source: [[[1.2, 0], [0, 0.6]], [[1, 0.6], [0, 1.4]]],
  spiralOut: [[[0.3, 1.4], [-1.4, 0.3]], [[0.25, 2], [-1, 0.25]]],
};
const MINI: Box4 = [-3, -3, 3, 3];
/** `nl` adds the quadratic terms nl·(y², −x²) in units where the card's half-width is 1 (a nonlinear system with this linearization). */
function kindEls(k: Kind, v = 0, b: Box4 = MINI, role: Role = 'given', nl = 0): El2[] {
  const A = KA[k][v]!, L = linF(A), h = nl / b[2], F: F2 = nl ? (p) => { const d = L(p); return [d[0] + h * p[1] * p[1], d[1] - h * p[0] * p[0]]; } : L, R = b[2] * 0.92;
  const ringOf = (rad: number, m: number, off = 0.3) => Array.from({ length: m }, (_, j): V2 => [rad * Math.cos(off + (2 * PI * j) / m), rad * Math.sin(off + (2 * PI * j) / m)]);
  let starts: V2[] = [], T = 5;
  if (k === 'sink') { starts = ringOf(R, 8); T = 5; }
  if (k === 'spiralIn') { starts = [[R, 0], [-R, 0]]; T = 11; }
  if (k === 'center') { starts = [[0.8, 0], [1.6, 0], [2.5, 0]]; T = 5.2; }
  if (k === 'saddle') { starts = ringOf(R, 12, 0.13); T = 4; }
  if (k === 'source') { starts = ringOf(0.5, 8); T = 5; }
  if (k === 'spiralOut') { starts = [[0.25, 0], [-0.25, 0]]; T = 11; }
  const out = k === 'source' || k === 'spiralOut';
  return [
    seg([b[0], 0], [b[2], 0], 'fixed', 1), seg([0, b[1]], [0, b[3]], 'fixed', 1),
    ...starts.flatMap((s) => trajEls(F, s, T, b, role, 2, k === 'spiralIn' || k === 'spiralOut' ? 150 : 80, out ? 0.6 : 0.35)),
    pt([0, 0], role, 4),
  ];
}
const kindCard = (k: Kind, v = 0, extra: El2[] = [], nl = 0): Scene2 => scene2(MINI, ...kindEls(k, v, MINI, 'given', nl), ...extra);

// ═════════════════════════ stability.equilibrium-at-origin ═════════════════════════
// Three rest points on the x-axis; put the new origin at the named one.
interface ShI { a: number; b: number; c: number; s: 1 | -1; k: 0 | 1 | 2 }
const SH_VIEW: Box4 = [-6, -3.6, 6, 3.6];
const shF = ({ a, b, c, s }: ShI): F2 => ([x, y]) => [(s * (x - a) * (x - b) * (x - c)) / 10, -0.5 * y];
const shRests = (i: ShI) => [i.a, i.b, i.c];
const shKind = (i: ShI, k: number) => ((i.s === -1) === (k !== 1) ? 'sink' : 'saddle');
const shName = (i: ShI) => { const kd = shKind(i, i.k); return i.k === 1 ? `the ${kd}` : `${i.k === 0 ? 'left' : 'right'} ${kd}`; };
const shiftOrigin = defineProbe<ShI, V2>({
  id: 'stability.equilibrium-at-origin/place-origin', concept: 'stability.equilibrium-at-origin', pattern: 'place-point', prompt: 'Place the new origin at the named rest.', difficulty: 2,
  generate: (r) => ({ a: r.pick([-4.5, -4, -3.5]), b: r.pick([-1.5, -1, 1, 1.5]), c: r.pick([3, 3.5, 4]), s: r.sign() as 1 | -1, k: r.pick([0, 1, 2] as const) }),
  scene: (i) => scene2(SH_VIEW, { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 }, fld(shF(i), 0.75, { role: 'given', opacity: 0.85, scale: 0.45 }),
    txt([0, 3.15], `study: ${shName(i)}`, 20, 'accent')),
  widget: () => ({ k: 'point', start: [0, 2.5], snap: 0.5 }),
  truth: (i) => [shRests(i)[i.k]!, 0],
  tolerance: 0.3,
  reveal: (i) => [truthFrame({ t: 0, x: shRests(i)[i.k]!, y: 0 }, 'new 0'), truthText([shRests(i)[i.k]!, -1.6], `x − (${n(shRests(i)[i.k]!)}, 0)`, 16)],
  hints: (i) => {
    const xs = shRests(i), x = xs[i.k]!, kd = shKind(i, i.k);
    return [
      xs.map((u) => ring([u, 0], 0.4)),
      [note([0, -2.6], kd === 'sink' ? 'sink: arrows in' : 'saddle: in, out', 15)],
      // the phase line along the x-axis: which way does x move between the rests?
      [-5.5, (xs[0]! + xs[1]!) / 2, (xs[1]! + xs[2]!) / 2, 5.5].map((u): El2 => {
        const d = Math.sign(shF(i)([u, 0])[0]);
        return nudge([u - 0.35 * d, -0.6], [u + 0.35 * d, -0.6]);
      }),
      [seg([x - 1, 0], [x + 1, 0], 'hint', 6, { opacity: 0.6 })],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.abs(p[1]) < 0.3 && shRests(i).some((u, k) => k !== i.k && Math.abs(p[0] - u) < 0.3), hint: () => [note([0, -3.2], 'arrows in or out?', 14)] },
    { test: (p, i) => shRests(i).every((u) => Math.hypot(p[0] - u, p[1]) > 0.6), hint: () => [note([0, -3.2], 'rests: arrows vanish', 14)] },
  ],
});

// Shift the studied rest x* to the origin: where does another marked point land in z = x − x*?
interface ShpI { a: number; b: number; c: number; s: 1 | -1; k: 0 | 1 | 2; tgt: number }
const SP_Y = 3.1, SP_VIEW: Box4 = [-9.6, -2.2, 9.6, 5.4];
const spRests = (i: ShpI) => [i.a, i.b, i.c];
const spStar = (i: ShpI) => spRests(i)[i.k]!;
/** The target: another rest, or the old origin (tgt = 3). */
const spTarget = (i: ShpI) => (i.tgt === 3 ? 0 : spRests(i)[i.tgt]!);
const shiftPlane = defineProbe<ShpI, number>({
  id: 'stability.equilibrium-at-origin/shift-plane', concept: 'stability.equilibrium-at-origin', pattern: 'place-point', prompt: 'Shift the studied rest to 0. Where does P land?', difficulty: 2,
  generate: (r) => {
    const a = r.pick([-4.5, -4, -3.5]), b = r.pick([-1.5, -1, 1, 1.5]), c = r.pick([3, 3.5, 4]), k = r.pick([0, 1, 2] as const);
    return { a, b, c, s: r.sign() as 1 | -1, k, tgt: r.pick([0, 1, 2, 3].filter((j) => j !== k)) };
  },
  scene: (i) => { const xs = spStar(i), P = spTarget(i); return scene2(SP_VIEW,
    // the original plane, drawn above; the z line below is where the answer goes
    seg([-6.6, SP_Y], [6.6, SP_Y], 'fixed', 1.4), seg([0, SP_Y - 1.9], [0, SP_Y + 1.9], 'fixed', 1.4), txt([6.9, SP_Y - 0.35], 'x', 14, 'fixed'),
    ...[-6, -4, -2, 2, 4, 6].map((u): El2 => txt([u, SP_Y - 0.4], n(u), 11, 'fixed')),
    fld((p) => shF(i)([p[0], p[1] - SP_Y]), 0.75, { role: 'given', opacity: 0.7, scale: 0.45, region: [-6.4, SP_Y - 1.5, 6.4, SP_Y + 1.8] }),
    ...spRests(i).filter((u) => u !== xs && u !== P).map((u): El2 => pt([u, SP_Y], 'given', 5)),
    pt([xs, SP_Y], 'accent', 8), txt([xs, SP_Y + 0.55], 'new 0', 14, 'accent'),
    pt([P, SP_Y], 'given', 8), txt([P, SP_Y - 0.75], i.tgt === 3 ? 'P (old 0)' : 'P', 14),
    { k: 'numberline', from: -9, to: 9, step: 1, role: 'fixed' }, txt([9.3, 0.35], 'z', 14, 'fixed'),
    txt([-8.1, SP_Y + 1.2], 'x-plane', 14, 'fixed'), txt([-7.6, 1.1], 'z = x − x*', 15), txt([-7.6, 0.55], 'x* = new 0', 12, 'accent')); },
  widget: () => ({ k: 'value', min: -9, max: 9, step: 0.5, start: -9, display: 'numberline' }),
  truth: (i) => spTarget(i) - spStar(i),
  tolerance: 0.3,
  // where the learner's z sits in the original plane
  live: (i, z) => [pt([z + spStar(i), SP_Y], 'fixed', 6), seg([z, 0.25], [z + spStar(i), SP_Y - 0.25], 'fixed', 1.2, { dash: true })],
  reveal: (i) => { const xs = spStar(i), z = spTarget(i) - xs;
    return [fld((p) => shF(i)([p[0] + xs, p[1]]), 0.75, { role: 'truth', opacity: 0.6, scale: 0.45, region: [-8.8, -1.6, 8.8, 0.8] }),
      truthPoint([0, 0], 'rest at 0'), truthPoint([z, 0], `z = ${n(z)}`)]; },
  hints: (i) => { const xs = spStar(i), P = spTarget(i), z = P - xs;
    return [
      [ring([xs, SP_Y], 0.45), ring([P, SP_Y], 0.45)],
      [nudge([xs, SP_Y - 0.4], [0.15 * Math.sign(xs), 0.5], 'goes to z = 0')],
      [bracket(z - 1.5, z + 1.5, -0.7)],
      [seg([xs, SP_Y + 1.1], [P, SP_Y + 1.1], 'hint', 4), note([(xs + P) / 2, SP_Y + 1.5], `gap ${n(Math.abs(z))}`, 14)],
    ]; },
  misconceptions: [
    { test: (p, i) => Math.abs(p - spTarget(i)) <= 0.3, hint: () => [note([0, -1.6], 'subtract x*: shift it', 14)] },
    { test: (p, i) => Math.abs(p + spTarget(i) - spStar(i)) <= 0.3, hint: () => [note([0, -1.6], 'z = x − x*, not x* − x', 14)] },
  ],
});

// Which marked points are rest points? Each card zooms in on one mark.
interface PrI { a: number; b: number; c: number; marks: V2[] }
const prF = ({ a, b, c }: PrI): F2 => ([x, y]) => [y, -((x - a) * (x - b) * (x - c)) / 4 - 0.6 * y];
const PR_VIEW: Box4 = [-5.5, -3, 5.5, 3];
const prIsRest = (i: PrI, p: V2) => { const d = prF(i)(p); return Math.hypot(d[0], d[1]) < 1e-9; };
const pickRests = defineProbe<PrI, number[]>({
  id: 'stability.equilibrium-at-origin/pick-rests', concept: 'stability.equilibrium-at-origin', pattern: 'pick-picture', prompt: 'Pick every marked point where the flow rests.', difficulty: 2,
  generate: (r) => {
    const a = r.pick([-3.5, -3]), b = r.pick([-0.5, 0.5]), c = r.pick([2.5, 3]);
    const rests: V2[] = [[a, 0], [b, 0], [c, 0]];
    const others: V2[] = [[a, 1.5], [(b + c) / 2, 0], [b, -1.5], [(a + b) / 2, 0], [c, 1.25]];
    const kR = r.int(1, 3);
    return { a, b, c, marks: r.shuffle([...pickSome(r, rests, kR), ...pickSome(r, others, 4 - kR)]) };
  },
  scene: (i) => scene2(PR_VIEW, { k: 'grid', step: 1, role: 'fixed', opacity: 0.5 }, fld(prF(i), 0.5, { role: 'given', opacity: 0.75 }),
    ...i.marks.map((m, k) => pt(m, 'accent', 7, 'ABCD'[k]))),
  widget: (i) => ({ k: 'pick', options: i.marks.map((m) => scene2([m[0] - 1.6, m[1] - 0.85, m[0] + 1.6, m[1] + 0.85],
    fld(prF(i), 0.25, { role: 'given', scale: 0.1, region: [m[0] - 1.55, m[1] - 0.8, m[0] + 1.55, m[1] + 0.8] }), circ(m, 0.2, 'accent'), pt(m, 'accent', 4))) }),
  truth: (i) => i.marks.map((m, k) => (prIsRest(i, m) ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => i.marks.filter((m) => prIsRest(i, m)).map((m) => truthPoint(m, 'rest')),
  hints: (i) => [
    i.marks.map((m) => ring(m, 0.45)),
    [note([0, 2.6], 'rest: ẋ = 0 and ẏ = 0', 15)],
    [seg([-5.5, 0], [5.5, 0], 'hint', 2.5, { dash: true }), note([4.3, 0.35], 'ẋ = 0', 14)],
    plot((x) => -((x - i.a) * (x - i.b) * (x - i.c)) / 2.4, -5.5, 5.5, PR_VIEW, 'hint', 2.5, { dash: true }).concat([note([-4.6, -2.6], 'ẏ = 0 curve', 14)]),
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => { const m = i.marks[k]!; return m[1] === 0 && !prIsRest(i, m); }), hint: () => [note([0, -2.6], 'ẏ must vanish too', 15)] },
    { test: (p, i) => p.some((k) => i.marks[k]![1] !== 0), hint: () => [note([0, -2.6], 'off the axis: ẋ = y ≠ 0', 15)] },
  ],
});

// Time-varying ẋ = f(x, t): a line x = c is a rest only if the arrows on it are flat at EVERY t.
const RT_POOL: { f: (t: number, x: number) => number; c: number; ok: boolean }[] = [
  { f: (_t, x) => -x, c: 0, ok: true },
  { f: (t, x) => -x / (1 + t), c: 0, ok: true },
  { f: (t, x) => 0.4 * t * (x - 1), c: 1, ok: true },
  { f: (t, x) => -(x + 1) * (1 + 0.5 * Math.sin(t)), c: -1, ok: true },
  { f: (t, x) => -x + Math.sin(t), c: 0, ok: false },
  { f: (t, x) => -x + Math.exp(-t), c: 0, ok: false },
  { f: (t, x) => -(x - 1) + 0.7 * Math.cos(t), c: 1, ok: false },
];
const RT_MINI: Box4 = [-0.5, -2.4, 6.6, 2.4];
/** Slope marks (1, f) along the candidate line, every half second. */
const rtLineMarks = (f: (t: number, x: number) => number, c: number, role: Role = 'accent'): El2[] => xsOf(0.4, 5.6, 8).map((t): El2 => {
  const d = f(t, c), m = Math.hypot(1, d), h = 0.3;
  return seg([t - h / m, c - (h * d) / m], [t + h / m, c + (h * d) / m], role, 3);
});
const rtCard = (j: number): Scene2 => { const e = RT_POOL[j]!; return scene2(RT_MINI,
  seg([0, 0], [6.2, 0], 'fixed', 1), seg([0, -2.2], [0, 2.2], 'fixed', 1), txt([6.35, -0.3], 't', 12, 'fixed'), txt([-0.3, 2.15], 'x', 12, 'fixed'),
  dirFld(([t, x]) => [1, e.f(t, x)], 0.7, { role: 'given', opacity: 0.45, region: [0.3, -2.1, 6, 2.1] }),
  seg([0, e.c], [6.2, e.c], 'accent', 1.5, { dash: true }), ...rtLineMarks(e.f, e.c)); };
interface RtI { ids: number[] }
const restForAllT = defineProbe<RtI, number[]>({
  id: 'stability.equilibrium-at-origin/rest-for-all-t', concept: 'stability.equilibrium-at-origin', pattern: 'pick-picture', prompt: 'Pick every dashed line that is a rest.', difficulty: 2,
  generate: (r) => ({ ids: pickCards(r, RT_POOL.map((e) => e.ok)) }),
  scene: () => scene2([-1, -2.6, 9.6, 2.6], seg([0, 0], [6.2, 0], 'fixed', 1.2), seg([0, -2.2], [0, 2.2], 'fixed', 1.2), txt([6.4, -0.3], 't', 14, 'fixed'), txt([-0.4, 2.1], 'x', 14, 'fixed'),
    seg([0, 1], [6.2, 1], 'accent', 2, { dash: true }), ...rtLineMarks(() => 0, 1),
    txt([8, 1.6], 'ẋ = f(x, t)', 16), txt([8, 0.9], 'rest x = c:', 15, 'accent'), txt([8, 0.3], 'f(c, t) = 0', 15, 'accent'), txt([8, -0.3], 'at every t', 15, 'accent'),
    txt([3, -1.6], 'arrows over (t, x)', 13, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.ids.map(rtCard) }),
  truth: (i) => i.ids.map((j, k) => (RT_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([8, -1.2], 'flat all along', 15), seg([0, 1], [6.2, 1], 'truth', 3)],
  hints: () => [
    [ring([3, 1], 0.6), ring([5, 1], 0.6)],
    [note([3, -1.0], 'flat along it?', 14)],
    [note([8, -1.0], 'at every t', 14)],
    [note([8, -1.8], 'one tilt ⇒ no', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !RT_POOL[i.ids[k]!]!.ok), hint: () => [note([3, 2.2], 'tilts at some t', 14)] },
    { test: (p, i) => i.ids.some((j, k) => RT_POOL[j]!.ok && !p.includes(k)), hint: () => [note([3, 2.2], 'flat all along it', 14)] },
  ],
});

// ═════════════════════════ stability.pendulum-equilibria ═════════════════════════
const pendIcon = (piv: V2, th: number, L = 1.3, role: Role = 'given'): El2[] => {
  const bob: V2 = [piv[0] + L * Math.sin(th), piv[1] - L * Math.cos(th)];
  return [seg([piv[0] - 0.45, piv[1]], [piv[0] + 0.45, piv[1]], 'fixed', 3), seg(piv, bob, role, 2.5), circ(bob, 0.17, role, { fill: true })];
};
const G = 9.81;
// Nudged from upright: θ(t) over 3 s.
interface UpI { s: 1 | -1; phi: number }
const UP_S = 4, UP_T = 3, UP_VIEW: Box4 = [-5, -4.4, 13.6, 4.6];
const upStates = ({ s, phi }: UpI) => simStates(([th, om]) => [om!, -G * Math.sin(th!)], [s * (PI - phi), 0], UP_T, 600);
const upTruth = (i: UpI) => every(upStates(i), 31).map((x) => clamp(x[0]!, -3.6, 3.6));
const upCross = (i: UpI) => { const xs = upTruth(i); const k = xs.findIndex((y) => Math.sign(y) !== i.s); return ((k < 0 ? 30 : k) / 30) * UP_T * UP_S; };
const uprightNudge = defineProbe<UpI, number[]>({
  id: 'stability.pendulum-equilibria/upright-nudge', concept: 'stability.pendulum-equilibria', pattern: 'sketch-curve', prompt: 'Nudged from upright: sketch θ(t).', difficulty: 3,
  generate: (r) => ({ s: r.sign() as 1 | -1, phi: r.pick([0.05, 0.1, 0.15]) }),
  scene: (i) => scene2(UP_VIEW,
    ...tAxes(UP_T * UP_S, -4, 4, 't', 'θ', intTicks(UP_T, UP_S)),
    ...yTicks([[PI, 'π'], [-PI, '−π']]),
    seg([0, PI], [12.4, PI], 'fixed', 1.2, { dash: true }), seg([0, -PI], [12.4, -PI], 'fixed', 1.2, { dash: true }),
    txt([11.4, PI + 0.4], 'upright', 13, 'fixed'), txt([11.4, -PI - 0.4], 'upright', 13, 'fixed'),
    ...pendIcon([-3, -0.8], i.s * (PI - 0.2)), txt([-3, -1.5], 'nudged', 14, 'accent'), txt([-3, 2.6], 'no friction', 13),
    pt([0, i.s * (PI - i.phi)], 'accent', 7)),
  widget: () => ({ k: 'sketch', from: 0, to: UP_T * UP_S, samples: 31, yMin: -3.6, yMax: 3.6 }),
  truth: upTruth,
  judge: sketchJudge(upTruth, 0.75),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, upTruth(i)[k]!]), 'truth', 3), truthText([upCross(i) + 1.6, 0.5], 'falls through', 15)],
  hints: (i) => {
    const y0 = i.s * (PI - i.phi), X = upCross(i);
    return [
      [ring([0, y0], 0.5), note([2.2, y0 - i.s * 0.6], 'starts upright', 14)],
      [nudge([0.6, y0], [2.6, y0 - i.s * 1.4], 'falls away')],
      [seg([X - 1.2, 0], [X + 1.2, 0], 'hint', 6, { opacity: 0.6 }), note([X, i.s * -0.6], 'bottom near here', 13)],
      [seg([X + 1, -y0], [12.4, -y0], 'hint', 2.5, { dash: true }), note([X + 3.4, -y0 + i.s * 0.45], 'other side', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.max(...p.map((y) => Math.abs(y - i.s * (PI - i.phi)))) < 1, hint: () => [note([6, 0.7], 'upright is unstable', 15)] },
    { test: (p) => Math.abs(last(p)) < 0.6, hint: () => [note([6, 0.7], 'no friction: swings over', 15)] },
  ],
});

// Hanging, damped, nudged: θ(t) over 4 s.
interface DhI { th0: number; b: number }
const DH_S = 3, DH_T = 4, DH_Y = 3, DH_VIEW: Box4 = [-5, -3.2, 13.6, 3.6];
const dhTruth = ({ th0, b }: DhI) => every(simStates(([th, om]) => [om!, -G * Math.sin(th!) - b * om!], [th0, 0], DH_T, 800), 31).map((x) => DH_Y * x[0]!);
/** Judged on shape, not exact timing: starts at θ₀, crosses 0 at least twice, each swing smaller, nearly still in the last second. */
const dhShape = (p: number[], i: DhI) => {
  const y0 = DH_Y * i.th0, e = rms(p, dhTruth(i));
  const sig = p.filter((y) => Math.abs(y) > 0.06), flips = sig.slice(1).filter((y, k) => Math.sign(y) !== Math.sign(sig[k]!)).length;
  const lobes: number[] = []; let cur = 0, sgn = 0;
  for (const y of sig) { if (Math.sign(y) !== sgn) { if (sgn) lobes.push(cur); cur = 0; sgn = Math.sign(y); } cur = Math.max(cur, Math.abs(y)); }
  lobes.push(cur);
  const shrinking = lobes.every((L, k) => k === 0 || L <= lobes[k - 1]! + 0.1);
  const tail = Math.max(...p.slice(Math.round(30 * (1 - 1 / DH_T))).map(Math.abs));
  const ok = Math.abs(p[0]! - y0) <= 0.3 && flips >= 2 && shrinking && tail < 0.35 * Math.abs(y0);
  return { ok, err: e };
};
const dampedHanging = defineProbe<DhI, number[]>({
  id: 'stability.pendulum-equilibria/damped-hanging', concept: 'stability.pendulum-equilibria', pattern: 'sketch-curve', prompt: 'Damped, hanging, nudged: sketch θ(t).', difficulty: 2,
  generate: (r) => ({ th0: r.sign() * r.pick([0.5, 0.7, 0.8]), b: r.pick([1, 1.5]) }),
  scene: (i) => scene2(DH_VIEW,
    ...tAxes(DH_T * DH_S, -2.8, 2.8, 't', 'θ', intTicks(DH_T, DH_S)),
    ...yTicks([[1.5, '0.5'], [-1.5, '−0.5']]),
    ...pendIcon([-3, 1.6], i.th0), txt([-3, -0.4], 'released', 14, 'accent'), txt([-3, -1.1], `b = ${n(i.b)}`, 14), txt([-3, -1.8], 'L = 1 m', 14),
    pt([0, DH_Y * i.th0], 'accent', 7),
    // one full swing of a 1 m pendulum takes about 2 s: a timing reference with no formula
    seg([0, 3.1], [2 * DH_S, 3.1], 'fixed', 1.5), seg([0, 2.95], [0, 3.25], 'fixed', 1.5), seg([2 * DH_S, 2.95], [2 * DH_S, 3.25], 'fixed', 1.5),
    txt([DH_S, 3.4], 'one swing ≈ 2 s', 13, 'fixed')),
  widget: () => ({ k: 'sketch', from: 0, to: DH_T * DH_S, samples: 31, yMin: -2.7, yMax: 2.7 }),
  truth: dhTruth,
  judge: dhShape,
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, dhTruth(i)[k]!]), 'truth', 3), truthText([9, 2.2], 'swings die out', 15)],
  hints: (i) => {
    const w = Math.sqrt(G), y0 = DH_Y * i.th0, env = (X: number) => Math.abs(y0) * Math.exp((-i.b * X) / DH_S / 2);
    return [
      [ring([0, y0], 0.45)],
      [nudge([0.3, y0], [3 * 1.02, -y0 * 0.6], 'swings back')],
      [...plot(env, 0, 12, DH_VIEW, 'hint', 2, { dash: true }), ...plot((X) => -env(X), 0, 12, DH_VIEW, 'hint', 2, { dash: true })],
      [mark([(PI / w) * DH_S, -y0 * Math.exp((-i.b * PI) / w / 2)], 'half swing')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.max(...p.slice(20).map(Math.abs)) > 0.8 * Math.abs(DH_Y * i.th0), hint: () => [note([6, -2.5], 'damping drains energy', 15)] },
    { test: (p) => p.every((y) => y >= -0.1) || p.every((y) => y <= 0.1), hint: () => [note([6, -2.5], 'it overshoots 0', 15)] },
  ],
});

// Which portrait fits this rest of the pendulum?
type PCase = 'free' | 'damped' | 'up';
const PE_KIND: Record<PCase, Kind> = { free: 'center', damped: 'spiralIn', up: 'saddle' };
interface PpI { c: PCase; order: Kind[] }
const pendPortrait = defineProbe<PpI, number>({
  id: 'stability.pendulum-equilibria/pick-portrait', concept: 'stability.pendulum-equilibria', pattern: 'pick-picture', prompt: 'Which phase portrait fits this rest?', difficulty: 2,
  generate: (r) => ({ c: r.pick(['free', 'damped', 'up'] as const), order: r.shuffle(['center', 'spiralIn', 'saddle', 'spiralOut'] as Kind[]) }),
  scene: ({ c }) => scene2([-4, -3, 4, 3],
    ...pendIcon([0, c === 'up' ? -1.2 : 1.6], c === 'up' ? PI : 0, 1.9), txt([0, -2.4], c === 'damped' ? 'damped: b > 0' : 'no friction: b = 0', 18),
    txt([2.6, 2.4], c === 'up' ? 'upright rest' : 'hanging rest', 16, 'accent')),
  widget: ({ order }) => ({ k: 'choice', options: order.map((k) => kindCard(k)) }),
  truth: ({ c, order }) => order.indexOf(PE_KIND[c]),
  reveal: ({ c }) => [truthText([0, 2.7], c === 'free' ? 'closed loops' : c === 'damped' ? 'spirals in' : 'saddle', 20)],
  hints: ({ c }) => [
    [ring(c === 'up' ? [0, 0.7] : [0, -0.3], 0.5)],
    [note([2.6, 0.6], c === 'up' ? 'it falls away' : 'pulled back', 15)],
    [note([2.6, -0.2], c === 'damped' ? 'loops shrink' : c === 'free' ? 'energy kept' : 'away from here', 15)],
    [note([2.6, -1.0], c === 'up' ? 'one line in' : c === 'free' ? 'same loop forever' : 'ends at rest', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.c === 'free' && i.order[p] === 'spiralIn', hint: () => [note([-2.6, 0.6], 'no friction: no loss', 14)] },
    { test: (p, i) => i.c === 'damped' && i.order[p] === 'center', hint: () => [note([-2.6, 0.6], 'damping shrinks loops', 14)] },
    { test: (p, i) => i.c === 'up' && i.order[p] !== 'saddle', hint: () => [note([-2.6, 0.6], 'upright: it falls', 14)] },
  ],
});

// ═════════════════════════ stability.lyapunov-stability ═════════════════════════
// Orbits are tall ellipses; how big may the δ-disk be so nothing leaves the ε-circle?
interface LdI { eps: number; k: number }
const LD_VIEW: Box4 = [-5, -4.5, 5, 4.5];
const ldF = ({ k }: LdI): F2 => ([x, y]) => [-y / k, k * x];
const largestDelta = defineProbe<LdI, number>({
  id: 'stability.lyapunov-stability/largest-delta', concept: 'stability.lyapunov-stability', pattern: 'set-value', prompt: 'Drag the largest δ keeping orbits in ε.', difficulty: 3,
  generate: (r) => r.pick([{ eps: 3, k: 1.5 }, { eps: 3, k: 2 }, { eps: 3, k: 2.5 }, { eps: 3, k: 3 }, { eps: 4, k: 2 }, { eps: 4, k: 2.5 }]),
  scene: (i) => scene2(LD_VIEW, { k: 'grid', step: 1, role: 'fixed', opacity: 0.45 }, fld(ldF(i), 1, { opacity: 0.5 }),
    ...[0.6, 1.2, 1.8].flatMap((r0) => clipPts(ellipsePts([0, 0], r0, r0 * i.k), LD_VIEW, 'given', 1.5, { opacity: 0.6 })),
    circ([0, 0], i.eps, 'accent'), txt([i.eps * 0.72 + 0.5, i.eps * 0.72 + 0.3], 'ε', 20, 'accent'),
    txt([-3.6, 4.1], 'orbits', 14, 'given')),
  widget: (i) => ({ k: 'value', min: 0, max: i.eps, step: 0.1, start: i.eps, display: 'numberline' }),
  truth: (i) => Number((i.eps / i.k).toFixed(1)),
  tolerance: 0.1,
  // the δ disc and the orbit through (δ, 0) follow the handle: the orbit pokes out of ε once δ is too big
  live: (i, p) => p > 0.05 ? [circ([0, 0], p, 'pred', { dash: true }), ...clipPts(ellipsePts([0, 0], p, p * i.k, 0, 96), LD_VIEW, 'pred', 1.5, { opacity: 0.6 })] : [],
  reveal: (i) => [circ([0, 0], i.eps / i.k, 'truth'), poly(ellipsePts([0, 0], i.eps / i.k, i.eps), 'truth', 2.5), truthPoint([0, i.eps], 'touches ε'), truthText([i.eps / i.k / 2, -0.5], `δ = ${n(i.eps / i.k)}`, 16)],
  hints: (i) => [
    [ring([0, i.eps], 0.5), note([2.2, i.eps - 0.2], 'tallest point', 14)],
    [note([0, -i.eps - 0.6 < -4.3 ? -4.1 : -i.eps - 0.6], `height = ${n(i.k)} × width`, 14)],
    [bracket(Math.max(0, i.eps / i.k - 0.5), Math.min(i.eps, i.eps / i.k + 0.5))],
    [poly(ellipsePts([0, 0], 0.5, 0.5 * i.k), 'hint', 2.5), mark([0.5, 0], '0.5'), mark([0, 0.5 * i.k], n(0.5 * i.k))],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.eps) < 0.15, hint: () => [note([0, -3.6], 'start inside ε is not enough', 14)] },
    { test: (p, i) => Math.abs(p - i.eps / (2 * i.k)) < 0.15, hint: () => [note([0, -3.6], 'largest one that works', 14)] },
  ],
});

// Which portrait is stable but never settles?
interface SnI { order: Kind[]; v: number }
const stableNotConv = defineProbe<SnI, number>({
  id: 'stability.lyapunov-stability/stable-not-convergent', concept: 'stability.lyapunov-stability', pattern: 'pick-picture', prompt: 'Which is stable but not convergent?', difficulty: 2,
  generate: (r) => ({ order: r.shuffle(['center', 'spiralIn', 'saddle', r.pick(['spiralOut', 'source'] as Kind[])]), v: r.int(0, 1) }),
  scene: () => scene2([-4, -2.6, 4, 2.6],
    circ([0, 0], 2, 'accent', { dash: true }), circ([0, 0], 0.7, 'given', { dash: true }), pt([0, 0], 'given', 5),
    txt([1.95, 1.95], 'ε', 18, 'accent'), txt([0.75, 0.75], 'δ', 16), txt([0, -2.35], 'stays inside ε', 15)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => kindCard(k, k === 'center' ? i.v : 0)) }),
  truth: (i) => i.order.indexOf('center'),
  reveal: () => [truthText([0, 2.35], 'loops never arrive', 16)],
  hints: () => [
    [ring([0, 0], 2.2)],
    [note([-2.7, 1.2], 'stays near ✓', 14)],
    [note([-2.7, 0.5], 'never reaches 0', 14)],
    [note([-2.7, -0.2], 'closed loops', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'spiralIn', hint: () => [note([2.7, -1.2], 'that one converges', 14)] },
    { test: (p, i) => i.order[p] === 'saddle' || i.order[p] === 'spiralOut' || i.order[p] === 'source', hint: () => [note([2.7, -1.2], 'that one leaves ε', 14)] },
  ],
});

// ═════════════════════════ stability.asymptotic ═════════════════════════
// Sketch ‖x(t)‖ for a start near an asymptotically stable rest point (a lopsided spiral).
interface AnI { a: number; sk: 0 | 1; ang: number }
const AN_C: V2 = [-5, 2.5], AN_S = 2, AN_T = 6, AN_Y = 1.5, AN_VIEW: Box4 = [-8.2, -1, 13.6, 5.8];
const anA = ({ a, sk }: AnI): Mat => (sk ? [[-a, 2], [-0.5, -a]] : [[-a, 0.5], [-2, -a]]);
const anX0 = ({ ang }: AnI): V2 => [2.2 * Math.cos(ang), 2.2 * Math.sin(ang)];
const anStates = (i: AnI) => flowPath(linF(anA(i)), anX0(i), AN_T, 300);
const anTruth = (i: AnI) => every(anStates(i), 31).map((p) => AN_Y * Math.hypot(p[0], p[1]));
/** A small phase-plane panel centred at c (world = c + k·state). */
const panelEls = (c: V2, R: number, F: F2, k = 1): El2[] => [
  poly([[c[0] - R, c[1] - R], [c[0] + R, c[1] - R], [c[0] + R, c[1] + R], [c[0] - R, c[1] + R]], 'fixed', 1, { closed: true }),
  seg([c[0] - R, c[1]], [c[0] + R, c[1]], 'fixed', 1), seg([c[0], c[1] - R], [c[0], c[1] + R], 'fixed', 1),
  fld((p) => F([(p[0] - c[0]) / k, (p[1] - c[1]) / k]), 0.5, { opacity: 0.55, region: [c[0] - R + 0.2, c[1] - R + 0.2, c[0] + R - 0.2, c[1] + R - 0.2] }),
];
const AN_K = 0.9;
const anW = (p: V2): V2 => [AN_C[0] + AN_K * p[0], AN_C[1] + AN_K * p[1]];
const asymNorm = defineProbe<AnI, number[]>({
  id: 'stability.asymptotic/sketch-norm', concept: 'stability.asymptotic', pattern: 'sketch-curve', prompt: 'Sketch the distance ‖x(t)‖ from 0.', difficulty: 3,
  generate: (r) => ({ a: r.pick([0.3, 0.45]), sk: r.pick([0, 1] as const), ang: r.pick([0, 90, 180, 270, 45, 225]) * DEG }),
  scene: (i) => { const x0 = anX0(i), path = anStates(i); return scene2(AN_VIEW, ...panelEls(AN_C, 2.8, linF(anA(i)), AN_K),
    // distance rings ‖x‖ = 1, 2, 3 and the path itself, faint, with a dot each second: read each dot's ring
    ...[1, 2, 3].flatMap((r): El2[] => [circ(AN_C, AN_K * r, 'accent', { dash: true, opacity: 0.7 }), txt([AN_C[0] - AN_K * r * 0.71 - 0.15, AN_C[1] - AN_K * r * 0.71 - 0.15], String(r), 11, 'accent')]),
    poly(path.map(anW), 'given', 1.6, { opacity: 0.45 }),
    ...[1, 2, 3, 4, 5, 6].flatMap((t): El2[] => { const q = anW(path[t * 50]!); return [pt(q, 'given', 4), txt([q[0] + 0.28, q[1] + 0.28], String(t), 11)]; }),
    pt(anW(x0), 'accent', 7, 'x₀'), txt([AN_C[0], -0.6], 'dots: t = 1…6', 13, 'fixed'),
    ...tAxes(AN_T * AN_S, -0.2, 5.4, 't', '‖x‖', intTicks(AN_T, AN_S)), ...yTicks([[1.5, '1'], [3, '2'], [4.5, '3']]),
    ...[1.5, 3, 4.5].map((y) => seg([0, y], [12, y], 'fixed', 0.8, { opacity: 0.35 })),
    pt([0, AN_Y * 2.2], 'accent', 6)); },
  widget: () => ({ k: 'sketch', from: 0, to: AN_T * AN_S, samples: 31, yMin: 0, yMax: 5.2 }),
  truth: anTruth,
  judge: sketchJudge(anTruth, 0.5),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, anTruth(i)[k]!]), 'truth', 3),
    poly(anStates(i).map(anW), 'truth', 2), truthText([8, 4.4], 'wobbles down to 0', 15)],
  hints: (i) => {
    const x0 = anX0(i), tr = anTruth(i);
    return [
      [ring(anW(x0), 0.45), ring([0, AN_Y * 2.2], 0.45)],
      [note([AN_C[0], 5.55], 'read dot rings', 14)],
      [seg([12, 0], [12, 1.2], 'hint', 6, { opacity: 0.6 }), note([10.6, 1.6], 'ends near 0', 13)],
      [mark([4, tr[10]!]), mark([8, tr[20]!])],
    ];
  },
  misconceptions: [
    { test: (p) => last(p) > 0.8 * p[0]!, hint: () => [note([6, 4.9], 'it is attracted to 0', 14)] },
    { test: (p) => Math.min(...p) < 0.05 && p.findIndex((y) => y < 0.05) < 15, hint: () => [note([6, 4.9], 'never exactly 0', 14)] },
  ],
});

// Pick every portrait that is asymptotically stable.
// 'loopBack' is a flow on a ring, θ̇ = 1 − cos θ, resting at θ = 0: a start just past the rest runs the whole
// way round before it creeps back, so it is attractive but leaves every small ε: not stable.
type AsK = Kind | 'loopBack';
const AS_POOL: AsK[] = ['sink', 'spiralIn', 'center', 'saddle', 'source', 'spiralOut', 'loopBack'];
const asOk = (k: AsK) => k === 'sink' || k === 'spiralIn';
const LB_R = 2, LB_TH0 = 0.35;
/** θ(t) on the ring: cot(θ/2) = cot(θ₀/2) − t. */
const lbTheta = (t: number) => { const c = 1 / Math.tan(LB_TH0 / 2) - t; return 2 * (PI / 2 - Math.atan(c)); };
const ringPt = (th: number, r = LB_R): V2 => [r * Math.cos(th), r * Math.sin(th)];
function loopBackEls(): El2[] {
  const rest = ringPt(0), path = xsOf(LB_TH0, 2 * PI - 0.12, 80).map((th) => ringPt(th));
  const heads = [0.9, 1.9, 2.9, 3.9, 4.9, 5.7].map((th): El2 => arr(ringPt(th - 0.06), ringPt(th), 'given', 2));
  const TS = [0, 4, 5.2, 5.9, 6.6, 7.8];
  const dots = TS.map((t, k): El2 => { const q = ringPt(lbTheta(t)), o = ringPt(lbTheta(t), LB_R + 0.45); return k === 0 ? pt(q, 'accent', 6) : txt(o, String(k), 12); });
  return [
    circ([0, 0], LB_R, 'fixed', { dash: true }), poly(path, 'given', 2), ...heads,
    ...TS.slice(1).map((t): El2 => pt(ringPt(lbTheta(t)), 'given', 4)),
    ...dots, circ(rest, 0.55, 'accent', { dash: true }), pt(rest, 'given', 6), txt([rest[0] - 0.85, rest[1]], 'ε', 15, 'accent'),
    txt([0, 0.2], 'flow on', 13, 'fixed'), txt([0, -0.35], 'a ring', 13, 'fixed'),
  ];
}
const asCard = (k: AsK, v: number): Scene2 => (k === 'loopBack' ? scene2(MINI, ...loopBackEls()) : kindCard(k, v));
interface PbI { kinds: AsK[]; vs: number[] }
const pickBoth = defineProbe<PbI, number[]>({
  id: 'stability.asymptotic/pick-both', concept: 'stability.asymptotic', pattern: 'pick-picture', prompt: 'Pick every portrait that is asymptotically stable.', difficulty: 2,
  generate: (r) => { const ids = pickCards(r, AS_POOL.map(asOk)); return { kinds: ids.map((j) => AS_POOL[j]!), vs: ids.map(() => r.int(0, 1)) }; },
  scene: () => scene2([-4, -2.4, 4, 2.4], txt([0, 1.4], 'stable  +  attractive', 24), txt([-1.7, 0.4], 'stays near', 14), txt([1.8, 0.4], 'converges', 14),
    circ([0, -1.2], 0.6, 'accent', { dash: true }), pt([0, -1.2], 'given', 5)),
  widget: (i) => ({ k: 'pick', options: i.kinds.map((k, j) => asCard(k, i.vs[j]!)) }),
  truth: (i) => i.kinds.map((k, j) => (asOk(k) ? j : -1)).filter((j) => j >= 0),
  reveal: () => [truthText([0, -2.1], 'stay near, reach 0', 16)],
  hints: () => [
    [box([0, 1.4], 5.6, 0.8)],
    [note([0, -0.4], 'need both', 15)],
    [note([2.8, -1.2], 'loops: not attractive', 13)],
    [note([-2.8, -1.2], 'leaving: not stable', 13)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((j) => i.kinds[j] === 'center'), hint: () => [note([0, 2.2], 'loops never arrive', 14)] },
    { test: (p, i) => p.some((j) => i.kinds[j] === 'saddle'), hint: () => [note([0, 2.2], 'a saddle sends most away', 14)] },
    { test: (p, i) => p.some((j) => i.kinds[j] === 'loopBack'), hint: () => [note([0, 2.2], 'big detour: not stable', 14)] },
  ],
});

// ═════════════════════════ stability.unstable ═════════════════════════
// Aim the start: which direction escapes the ε-circle fastest?
interface LfI { phi: number; lu: number; ls: number }
const lfA = ({ phi, lu, ls }: LfI): Mat => {
  const c = Math.cos(phi), s = Math.sin(phi);
  return [[lu * c * c - ls * s * s, (lu + ls) * c * s], [(lu + ls) * c * s, lu * s * s - ls * c * c]];
};
const LF_VIEW: Box4 = [-4.2, -3.6, 4.2, 3.6];
const leaveFastest = defineProbe<LfI, number>({
  id: 'stability.unstable/leave-fastest', concept: 'stability.unstable', pattern: 'set-angle', prompt: 'Aim the start to escape fastest.', difficulty: 3,
  generate: (r) => ({ phi: r.pick([20, 35, 50, 70, 110, 130, 145, 160]) * DEG, lu: r.pick([0.8, 1]), ls: r.pick([0.8, 1.2]) }),
  scene: (i) => scene2(LF_VIEW, fld(linF(lfA(i)), 0.6, { opacity: 0.7, role: 'given' }),
    circ([0, 0], 3.2, 'accent', { dash: true }), txt([2.5, 2.5], 'ε', 20, 'accent'), circ([0, 0], 0.4, 'given'), pt([0, 0], 'given', 5), txt([0.75, -0.55], 'δ', 15)),
  widget: () => ({ k: 'angle', center: [0, 0], start: 0, radius: 2.2 }),
  truth: (i) => i.phi,
  judge: (p, i) => { const e = lineErr(p, i.phi); return { ok: e <= 10 * DEG, err: e }; },
  reveal: (i) => [seg([-3.2 * Math.cos(i.phi), -3.2 * Math.sin(i.phi)], [3.2 * Math.cos(i.phi), 3.2 * Math.sin(i.phi)], 'truth', 3), truthText([0, -3.35], 'outgoing line', 15)],
  hints: (i) => {
    const u: V2 = [Math.cos(i.phi), Math.sin(i.phi)], w: V2 = [-u[1], u[0]];
    return [
      [ring([0, 0], 1.2)],
      [note([-2.6, 3.2], 'follow arrows outward', 14)],
      [seg([-3 * w[0], -3 * w[1]], [3 * w[0], 3 * w[1]], 'hint', 2.5, { dash: true }), note([2.6 * w[0], 2.6 * w[1] + 0.4], 'not this: in', 13)],
      [nudge([1.6 * u[0] + 0.5 * w[0], 1.6 * u[1] + 0.5 * w[1]], [2.6 * u[0] + 0.25 * w[0], 2.6 * u[1] + 0.25 * w[1]])],
    ];
  },
  misconceptions: [{ test: (p, i) => lineErr(p, i.phi + PI / 2) < 15 * DEG, hint: () => [note([0, 3.3], 'arrows come in there', 14)] }],
});

// Distance from a saddle for a tiny off-axis start: comes in, then leaves.
interface SdI { x0: number; y0: number }
const SD_S = 2.4, SD_T = 5, SD_Y = 1.4, SD_VIEW: Box4 = [-7.3, -1, 13.6, 5.6];
const sdNorm = ({ x0, y0 }: SdI) => (t: number) => Math.hypot(x0 * Math.exp(t), y0 * Math.exp(-t));
const sdTruth = (i: SdI) => xsOf(0, SD_T, 31).map((t) => Math.min(SD_Y * sdNorm(i)(t), 5.2));
const SD_C: V2 = [-4.4, 2.6];
const saddleDistance = defineProbe<SdI, number[]>({
  id: 'stability.unstable/sketch-distance', concept: 'stability.unstable', pattern: 'sketch-curve', prompt: 'Sketch the distance from the saddle.', difficulty: 3,
  generate: (r) => ({ x0: r.pick([0.015, 0.02, 0.03]), y0: r.pick([1.6, 2, 2.4]) }),
  scene: (i) => scene2(SD_VIEW, ...panelEls(SD_C, 2.6, ([x, y]) => [x, -y]),
    pt([SD_C[0] + i.x0 * 20, SD_C[1] + i.y0], 'accent', 7, 'start'), txt([SD_C[0], -0.5], 'ẋ = x, ẏ = −y', 14),
    ...tAxes(SD_T * SD_S, -0.2, 5.4, 't', '‖x‖', intTicks(SD_T, SD_S)), ...yTicks([[SD_Y, '1'], [2 * SD_Y, '2'], [3 * SD_Y, '3']]),
    pt([0, SD_Y * sdNorm(i)(0)], 'accent', 6)),
  widget: () => ({ k: 'sketch', from: 0, to: SD_T * SD_S, samples: 31, yMin: 0, yMax: 5.2 }),
  truth: sdTruth,
  judge: sketchJudge(sdTruth, 0.55),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, sdTruth(i)[k]!]), 'truth', 3), truthText([6, 4.6], 'in, then out', 16)],
  hints: (i) => {
    const tm = 0.5 * Math.log(i.y0 / i.x0), X = tm * SD_S;
    return [
      [ring([SD_C[0] + i.x0 * 20, SD_C[1] + i.y0], 0.45)],
      [nudge([SD_C[0] + 0.5, SD_C[1] + 2], [SD_C[0] + 0.5, SD_C[1] + 0.8], 'first in'), nudge([SD_C[0] + 0.6, SD_C[1] + 0.3], [SD_C[0] + 2, SD_C[1] + 0.3], 'then out')],
      [seg([X - 1.2, 0], [X + 1.2, 0], 'hint', 6, { opacity: 0.6 }), note([X, -0.75], 'closest here', 13)],
      [mark([X, SD_Y * sdNorm(i)(tm)], 'low point')],
    ];
  },
  misconceptions: [
    { test: (p) => p.every((y, k) => k === 0 || y <= p[k - 1]! + 0.05), hint: () => [note([6, 5.2], 'x grows like eᵗ', 14)] },
    { test: (p) => p.every((y, k) => k === 0 || y >= p[k - 1]! - 0.05), hint: () => [note([6, 5.2], 'y shrinks first', 14)] },
  ],
});

// ═════════════════════════ stability.uniform ═════════════════════════
// Pick every δ(t₀) curve that allows one δ for all start times.
const DT_POOL: { f: (t: number) => number; ok: boolean }[] = [
  { f: () => 1, ok: true },
  { f: (t) => 1.6 / (1 + t), ok: false },
  { f: (t) => 0.5 + 1.1 * Math.exp(-t / 2), ok: true },
  { f: (t) => 1.6 * Math.exp(-t / 3), ok: false },
  { f: (t) => 0.9 + 0.4 * Math.sin(t), ok: true },
  { f: (t) => 1.7 / Math.sqrt(1 + t), ok: false },
  { f: (t) => 0.4 + 0.12 * t, ok: true },
];
const DT_MINI: Box4 = [-0.8, -0.5, 9, 2.2];
const dtCard = (f: (t: number) => number): Scene2 => scene2(DT_MINI, ...tAxes(8, 0, 2, 't₀', 'δ'), ...plot(f, 0, 8, DT_MINI, 'given', 3, {}, 40));
interface DtI { ids: number[] }
const pickDelta = defineProbe<DtI, number[]>({
  id: 'stability.uniform/pick-delta', concept: 'stability.uniform', pattern: 'pick-picture', prompt: 'Pick every δ(t₀) that gives uniform stability.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, DT_POOL.map((d) => d.ok)) }),
  scene: () => scene2([-1, -0.8, 9.5, 2.6], ...tAxes(8, 0, 2.2, 't₀', 'δ'), seg([0, 0.6], [8, 0.6], 'accent', 2.5, { dash: true }),
    txt([4, 0.95], 'one δ for every t₀', 16, 'accent'), txt([4, 2.1], 'start time t₀ →', 14)),
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => dtCard(DT_POOL[j]!.f)) }),
  truth: (i) => i.ids.map((j, k) => (DT_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([4, 1.6], 'stays above floor', 15)],
  hints: () => [
    [ring([7.6, 0.6], 0.6)],
    [note([4, -0.55], 'late t₀ matters most', 14)],
    [seg([0, 0.3], [8, 0.3], 'hint', 2.5, { dash: true }), note([8.6, 0.3], 'floor', 13)],
    [note([4, 1.6], 'shrinks to 0 ⇒ no', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !DT_POOL[i.ids[k]!]!.ok), hint: () => [note([4, -0.55], 'that δ heads to 0', 14)] },
    { test: (p, i) => i.ids.some((j, k) => DT_POOL[j]!.ok && j !== 0 && !p.includes(k)), hint: () => [note([4, -0.55], 'shrinking to a floor is fine', 14)] },
  ],
});

// Which system can need a start-time-dependent δ? Its arrows change along t.
const WV_POOL: { t: string; g: (t: number, x: number) => number; tv: boolean }[] = [
  { t: 'ẋ = −x', g: (_t, x) => -x, tv: false },
  { t: 'ẋ = −x³', g: (_t, x) => -(x ** 3), tv: false },
  { t: 'ẋ = −sin x', g: (_t, x) => -Math.sin(x), tv: false },
  { t: 'ẋ = x − x³', g: (_t, x) => x - x ** 3, tv: false },
  { t: 'ẋ = −x/(1+t)', g: (t, x) => -x / (1 + t), tv: true },
  { t: 'ẋ = −t x', g: (t, x) => -0.4 * t * x, tv: true },
];
const WV_MINI: Box4 = [-0.4, -1.9, 6.4, 2.4];
const wvCard = (j: number): Scene2 => { const w = WV_POOL[j]!; return scene2(WV_MINI, seg([0, 0], [6, 0], 'fixed', 1), seg([0, -1.6], [0, 1.6], 'fixed', 1),
  dirFld(([t, x]) => [1, w.g(t, x)], 0.75, { role: 'given', region: [0.3, -1.5, 6, 1.5] }),
  txt([3, 2.0], w.t, 18), txt([6.1, -0.35], 't', 12, 'fixed')); };
interface WvI { ids: number[] }
const whichVaries = defineProbe<WvI, number>({
  id: 'stability.uniform/which-system', concept: 'stability.uniform', pattern: 'pick-picture', prompt: 'Which system can need a t₀-dependent δ?', difficulty: 2,
  generate: (r) => ({ ids: r.shuffle([...pickSome(r, [0, 1, 2, 3], 3), r.pick([4, 5])]) }),
  scene: () => scene2([-3, -2, 3, 2], txt([0, 0.9], 'same δ for every t₀?', 20), txt([0, -0.4], 'arrows over (t, x)', 15)),
  widget: (i) => ({ k: 'choice', options: i.ids.map(wvCard) }),
  truth: (i) => i.ids.findIndex((j) => WV_POOL[j]!.tv),
  reveal: () => [truthText([0, -1.4], 't appears: time-varying', 16)],
  hints: () => [
    [note([0, -1.4], 'compare left, right', 15)],
    [note([0, 1.7], 'shift t: same arrows?', 15)],
    [note([0, -1.9], 'look for t in f', 14)],
    [note([-2, 1.4], 'ẋ = f(x) ⇒ free', 14)],
  ],
  misconceptions: [{ test: (p, i) => !WV_POOL[i.ids[p]!]!.tv, hint: () => [note([0, 1.9], 'no t: uniform for free', 14)] }],
});

// Basins at start times 0, 5, 10, 15, 20: which keep a common disc?
const BS_POOL: { rs: number[]; ok: boolean }[] = [
  { rs: [1.6, 1.6, 1.6, 1.6, 1.6], ok: true },
  { rs: [1.8, 0.9, 0.45, 0.22, 0.11], ok: false },
  { rs: [1.9, 1.3, 1.05, 0.95, 0.9], ok: true },
  { rs: [0.8, 1.1, 1.4, 1.7, 1.9], ok: true },
  { rs: [1.8, 1.35, 0.9, 0.45, 0.08], ok: false },
  { rs: [1.9, 1.0, 0.6, 0.35, 0.2], ok: false },
];
const BS_MINI: Box4 = [-1.2, -2.4, 19.2, 2.6];
const bsCard = (rs: number[]): Scene2 => scene2(BS_MINI, ...rs.flatMap((rad, k): El2[] => [circ([4 * k, 0], rad, 'accent', { fill: true }), pt([4 * k, 0], 'given', 3), txt([4 * k, -2.15], String(5 * k), 13, 'fixed')]));
interface BsI { ids: number[] }
const basinsUniform = defineProbe<BsI, number[]>({
  id: 'stability.uniform/basins', concept: 'stability.uniform', pattern: 'pick-picture', prompt: 'Pick every basin row with uniform attraction.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, BS_POOL.map((b) => b.ok)) }),
  scene: () => scene2([-2, -2.6, 20, 3.2], ...[1.8, 0.9, 0.45].flatMap((rad, k): El2[] => [circ([4 * k, 0], rad, 'accent', { fill: true }), pt([4 * k, 0], 'given', 3), txt([4 * k, -2.2], `t₀ = ${5 * k}`, 13)]),
    txt([14, 0.6], 'basin per t₀', 16), txt([14, -0.4], 'shrinking …', 15)),
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => bsCard(BS_POOL[j]!.rs)) }),
  truth: (i) => i.ids.map((j, k) => (BS_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([14, 2.4], 'one disc fits', 16)],
  hints: () => [
    [ring([8, 0], 0.8)],
    [note([14, 2.4], 'one common disc', 14)],
    [circ([0, 0], 0.3, 'hint'), circ([4, 0], 0.3, 'hint'), circ([8, 0], 0.3, 'hint'), note([14, 1.6], 'floor > 0?', 14)],
    [note([14, -1.4], 'halving forever ⇒ 0', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !BS_POOL[i.ids[k]!]!.ok), hint: () => [note([14, -2.1], 'that row shrinks to 0', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 2 && !p.includes(k)), hint: () => [note([14, -2.1], 'levelling off is fine', 14)] },
  ],
});

// ═════════════════════════ stability.global ═════════════════════════
// ẋ = x(x − a)(x + b)/D: which starts reach 0?
interface GbI { a: number; b: number }
const gbF = ({ a, b }: GbI) => (x: number) => (x * (x - a) * (x + b)) / 6;
const GB_VIEW: Box4 = [-6.4, -3.2, 6.4, 3.6];
const twoWell = defineProbe<GbI, [number, number]>({
  id: 'stability.global/basin-interval', concept: 'stability.global', pattern: 'mark-interval', prompt: 'Mark every start that reaches 0.', difficulty: 2,
  generate: (r) => { const [a, b] = pickSome(r, [1.5, 2, 2.5, 3, 3.5, 4], 2) as [number, number]; return { a, b }; },
  scene: (i) => scene2(GB_VIEW, { k: 'numberline', from: -6, to: 6, step: 1, role: 'fixed' },
    ...plot(gbF(i), -6, 6, GB_VIEW, 'given', 2.5), txt([-4.2, 3.1], 'ẋ = f(x)', 20), txt([5.6, 0.45], 'x', 14, 'fixed'), pt([0, 0], 'accent', 6)),
  widget: () => ({ k: 'interval', min: -6, max: 6, step: 0.5 }),
  truth: (i) => [-i.b, i.a],
  tolerance: 0.3,
  reveal: (i) => [{ k: 'interval', a: -i.b, b: i.a, y: 0, role: 'truth', openA: true, openB: true }, truthText([(i.a - i.b) / 2, -1.2], 'basin of 0', 16)],
  hints: (i) => [
    [ring([-i.b, 0], 0.4), ring([0, 0], 0.4), ring([i.a, 0], 0.4)],
    [note([2.8, -2.4], 'f < 0 ⇒ move left', 14)],
    [bracket(-i.b - 0.5, i.a + 0.5, -0.6)],
    [nudge([-0.25 * i.b - 0.4, -1.4], [-0.25 * i.b + 0.4, -1.4]), nudge([0.25 * i.a + 0.4, -1.4], [0.25 * i.a - 0.4, -1.4]),
      nudge([i.a + 0.6, -1.4], [i.a + 1.4, -1.4]), nudge([-i.b - 0.6, -1.4], [-i.b - 1.4, -1.4])],
  ],
  misconceptions: [
    { test: ([lo, hi]) => lo <= -5.5 && hi >= 5.5, hint: () => [note([0, 3.2], 'not every start: local', 14)] },
    { test: ([lo, hi], i) => Math.abs(lo + i.a) < 0.3 && Math.abs(hi - i.b) < 0.3 && i.a !== i.b, hint: () => [note([0, 3.2], 'read each side', 14)] },
  ],
});

// Which portrait is globally asymptotically stable?
type GK = 'global' | 'twoSinks' | 'cycle' | 'center';
const gkF: Record<GK, F2> = {
  global: ([x, y]) => [-0.4 * x + 1.2 * y, -1.2 * x - 0.4 * y],
  // 0 is a local sink, but saddles at ±1 split the line: starts beyond them go to the other sinks at ±2
  twoSinks: ([x, y]) => [(-x * (x * x - 1) * (x * x - 4)) / 4, -y],
  cycle: ([x, y]) => { const r2 = x * x + y * y, g = -0.5 * (1 - r2 / 4); return [g * x + y, g * y - x]; },
  center: ([x, y]) => [y, -x],
};
const gkEls = (k: GK): El2[] => {
  const F = gkF[k], b = MINI;
  const starts: V2[] = k === 'twoSinks' ? [[-0.6, 2.6], [0.6, -2.6], [1.4, 2.6], [-1.4, -2.6], [2.8, 2.6], [-2.8, -2.6], [0.8, 2.6], [-0.8, -2.6]]
    : k === 'cycle' ? [[0, 1.6], [0, -1.2], [0, 2.1], [0, -2.15]] : k === 'center' ? [[0.8, 0], [1.6, 0], [2.4, 0]] : [[2.8, 0], [-2.8, 0]];
  const T = k === 'twoSinks' ? 8 : k === 'center' ? 6.4 : 12;
  return [seg([-3, 0], [3, 0], 'fixed', 1), seg([0, -3], [0, 3], 'fixed', 1), ...starts.flatMap((s) => trajEls(F, s, T, b, 'given', 2, 150)), pt([0, 0], 'given', 4),
    ...(k === 'cycle' ? [poly(circlePts([0, 0], 2), 'given', 1.2, { dash: true })] : []), ...(k === 'twoSinks' ? [pt([2, 0], 'given', 4), pt([-2, 0], 'given', 4), circ([1, 0], 0.09, 'given'), circ([-1, 0], 0.09, 'given')] : [])];
};
interface GgI { order: GK[] }
const pickGlobal = defineProbe<GgI, number>({
  id: 'stability.global/pick-global', concept: 'stability.global', pattern: 'pick-picture', prompt: 'Which portrait is globally asymptotically stable?', difficulty: 2,
  generate: (r) => ({ order: r.shuffle(['global', 'twoSinks', 'cycle', 'center'] as GK[]) }),
  scene: () => scene2([-4, -2.4, 4, 2.4], txt([0, 1], 'every start → 0', 24), txt([0, -0.4], 'not only nearby', 16)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => scene2(MINI, ...gkEls(k))) }),
  truth: (i) => i.order.indexOf('global'),
  reveal: () => [truthText([0, -1.6], 'one sink only', 16)],
  hints: () => [
    [box([0, 1], 5.6, 0.9)],
    [note([0, -1.3], 'check far starts', 15)],
    [note([0, -1.9], 'second rest blocks', 14)],
    [note([0, 2.0], 'a ring blocks it', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'cycle', hint: () => [note([0, -2.2], 'outside the ring: escapes', 14)] },
    { test: (p, i) => i.order[p] === 'twoSinks', hint: () => [note([0, -2.2], 'some end elsewhere', 14)] },
  ],
});

// ═════════════════════════ stability.exponential ═════════════════════════
// Given m and α, sketch the envelope m e^(−αt)‖x₀‖.
interface EnI { m: number; x0: number; al: number }
const EN_S = 2.4, EN_T = 5, EN_VIEW: Box4 = [-1.6, -1, 13.6, 6.4];
const enEnv = ({ m, x0, al }: EnI) => (X: number) => m * x0 * Math.exp((-al * X) / EN_S);
const enTraj = ({ m, x0, al }: EnI) => (X: number) => { const t = X / EN_S; return x0 * Math.exp(-al * t) * (1 + 0.9 * (m - 1) * Math.sin(1.6 * t) ** 2); };
const enTruth = (i: EnI) => xsOf(0, EN_S * EN_T, 31).map(enEnv(i));
const envelope = defineProbe<EnI, number[]>({
  id: 'stability.exponential/envelope', concept: 'stability.exponential', pattern: 'sketch-curve', prompt: 'Sketch the bound m e^(−αt)‖x₀‖.', difficulty: 2,
  generate: (r) => ({ m: r.pick([1.5, 2, 3]), x0: r.pick([1, 1.5]), al: r.pick([0.4, 0.6, 1]) }),
  scene: (i) => scene2(EN_VIEW, ...tAxes(EN_S * EN_T, -0.2, 5.6, 't', '‖x‖', intTicks(EN_T, EN_S)), ...yTicks([[1, '1'], [2, '2'], [3, '3'], [4, '4']]),
    ...plot(enTraj(i), 0, 12, EN_VIEW, 'given', 2), pt([0, i.x0], 'given', 6, '‖x₀‖'),
    txt([9, 5.4], `m = ${n(i.m)},  α = ${n(i.al)}`, 20, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: EN_S * EN_T, samples: 31, yMin: 0, yMax: 5.2 }),
  truth: enTruth,
  judge: sketchJudge(enTruth, 0.3),
  reveal: (i) => [...plot(enEnv(i), 0, 12, EN_VIEW, 'truth', 3), truthText([7, enEnv(i)(7) + 0.6], 'envelope', 15)],
  hints: (i) => [
    [ring([0, i.m * i.x0], 0.4), ring([0, i.x0], 0.3)],
    [note([4, 4.6], `starts at m·‖x₀‖`, 15)],
    [seg([0, i.m * i.x0], [0.6, i.m * i.x0], 'hint', 4), note([1.6, i.m * i.x0 + 0.4], n(i.m * i.x0), 14)],
    [mark([(Math.log(2) / i.al) * EN_S, (i.m * i.x0) / 2], 'half')],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[0]! - i.x0) < 0.25 && i.m > 1, hint: (i) => [note([6, 3.6], `× m = ${n(i.m)} at t = 0`, 14)] },
    { test: (p, i) => rms(p, xsOf(0, 12, 31).map((X) => i.m * i.x0 * Math.exp((-i.al * X) / EN_S / 3))) < 0.3, hint: () => [note([6, 3.6], 'decays faster: α', 14)] },
  ],
});

// Which decay is exponential? Equal halving times. Every card shows 3 halvings inside t ≤ 10.
const DC_POOL: { f: (t: number) => number; exp: boolean }[] = [
  { f: (t) => Math.exp(-0.35 * t), exp: true }, { f: (t) => Math.exp(-0.5 * t), exp: true }, { f: (t) => Math.exp(-0.7 * t), exp: true },
  { f: (t) => 1 / (1 + t), exp: false }, { f: (t) => 1 / (1 + t) ** 2, exp: false }, { f: (t) => (1 + t) ** -1.5, exp: false }, { f: (t) => 1 / (1 + t / 2) ** 2, exp: false },
];
const DC_MINI: Box4 = [-0.6, -1.45, 10.6, 3.6], DC_H = 3;
const halfTimes = (f: (t: number) => number) => [0.5, 0.25, 0.125].map((lv) => { let lo = 0, hi = 10; if (f(hi) > lv) return -1; for (let k = 0; k < 40; k++) { const m = (lo + hi) / 2; if (f(m) > lv) lo = m; else hi = m; } return lo; }).filter((t) => t > 0);
const dcCard = (f: (t: number) => number): Scene2 => { const hs = halfTimes(f), ts = [0, ...hs];
  return scene2(DC_MINI, arr([0, 0], [10.2, 0], 'fixed', 1.4), arr([0, 0], [0, 3.4], 'fixed', 1.4),
    ...plot((t) => DC_H * f(t), 0, 10, DC_MINI, 'given', 2.5, {}, 60),
    ...hs.flatMap((t): El2[] => [pt([t, DC_H * f(t)], 'accent', 6), seg([t, 0], [t, DC_H * f(t)], 'accent', 1, { dash: true })]),
    // each halving gap as a bracket under the axis, with its length
    ...hs.flatMap((t, k): El2[] => { const a = ts[k]!, y = -0.35; return [seg([a + 0.05, y], [t - 0.05, y], 'accent', 2), seg([a + 0.05, y - 0.15], [a + 0.05, y + 0.15], 'accent', 1.5), seg([t - 0.05, y - 0.15], [t - 0.05, y + 0.15], 'accent', 1.5), txt([(a + t) / 2, y - (k % 2 && t - a < 1.2 ? 0.78 : 0.45)], n(t - a, 1), 12, 'accent')]; })); };
interface DcI { ids: number[] }
const pickExp = defineProbe<DcI, number>({
  id: 'stability.exponential/pick-exponential', concept: 'stability.exponential', pattern: 'pick-picture', prompt: 'Which decay is exponential?', difficulty: 2,
  generate: (r) => ({ ids: r.shuffle([r.int(0, 2), ...pickSome(r, [3, 4, 5, 6], 3)]) }),
  scene: () => scene2([-3, -2, 3, 2], txt([0, 0.8], '‖x‖ ≤ m e^(−αt)', 26), txt([0, -0.6], 'dots: halving times', 15, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.ids.map((j) => dcCard(DC_POOL[j]!.f)) }),
  truth: (i) => i.ids.findIndex((j) => DC_POOL[j]!.exp),
  reveal: () => [truthText([0, -1.5], 'equal halving gaps', 18)],
  hints: () => [
    [note([0, -1.5], 'compare dot gaps', 15)],
    [note([0, 1.7], 'halves on a clock', 14)],
    [note([0, -1.8], 'growing gaps: slower', 14)],
    [note([-2, 1.4], 'equal gaps ✓', 14)],
  ],
  misconceptions: [{ test: (p, i) => !DC_POOL[i.ids[p]!]!.exp, hint: () => [note([2, 1.2], 'its gaps keep growing', 14)] }],
});

// Global exponential stability: one rate for EVERY start. Cards plot x(t)/x₀ from x₀ = 0.2, 1, 5 (thin → thick).
const FS_POOL: { f: (x: number) => number; ok: boolean; why: 'far' | 'near' | '' }[] = [
  { f: (x) => -x, ok: true, why: '' },
  { f: (x) => -0.6 * x, ok: true, why: '' },
  { f: (x) => -x - x ** 3, ok: true, why: '' },
  { f: (x) => -x / (1 + x * x), ok: false, why: 'far' },
  { f: (x) => -(x ** 3), ok: false, why: 'near' },
  { f: (x) => -x / (1 + Math.abs(x)), ok: false, why: 'far' },
];
const FS_X0 = [0.2, 1, 5], FS_T = 8, FS_SX = 1.2, FS_H = 2.6, FS_MINI: Box4 = [-0.5, -0.5, 10.2, 3.1];
const fsMemo = new Map<number, number[][]>();
/** Normalised curves x(t)/x₀ (201 samples over [0, FS_T]) for each start. */
const fsCurves = (j: number) => { const hit = fsMemo.get(j); if (hit) return hit;
  const out = FS_X0.map((x0) => simStates((x) => [FS_POOL[j]!.f(x[0]!)], [x0], FS_T, 800).filter((_, k) => k % 4 === 0).map((x) => x[0]! / x0));
  fsMemo.set(j, out); return out; };
const fsHalves = (c: number[]) => [0.5, 0.25, 0.125].map((lv) => c.findIndex((y) => y <= lv)).filter((k) => k > 0).map((k) => (k / 200) * FS_T);
const fsCard = (j: number): Scene2 => scene2(FS_MINI, arr([0, 0], [9.9, 0], 'fixed', 1.2), arr([0, 0], [0, 2.95], 'fixed', 1.2), txt([9.9, -0.3], 't', 11, 'fixed'),
  ...fsCurves(j).flatMap((c, s): El2[] => [
    poly(c.map((y, k): V2 => [(k / 200) * FS_T * FS_SX, FS_H * y]), 'given', 1 + 1.3 * s, { opacity: 0.5 + 0.2 * s }),
    ...fsHalves(c).map((t): El2 => pt([t * FS_SX, FS_H * c[Math.round((t / FS_T) * 200)]!], 'accent', 3 + s)),
  ]));
interface FstI { ids: number[] }
const farStart = defineProbe<FstI, number[]>({
  id: 'stability.exponential/far-start', concept: 'stability.exponential', pattern: 'pick-picture', prompt: 'Pick every system exponential from every start.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, FS_POOL.map((e) => e.ok)) }),
  scene: () => scene2([-0.6, -2.4, 10.6, 3.2], ...[0, 1, 2].flatMap((s): El2[] => [seg([0.3, 2.6 - 0.7 * s], [1.6, 2.6 - 0.7 * s], 'given', 1 + 1.3 * s, { opacity: 0.5 + 0.2 * s }), txt([2.9, 2.6 - 0.7 * s], `x₀ = ${n(FS_X0[s]!)}`, 14)]),
    txt([7.4, 2.5], 'curves: x(t)/x₀', 15), txt([7.4, 1.8], 'dots: halvings', 14, 'accent'), txt([5, 0.3], 'one m, one α', 18, 'accent'), txt([5, -0.5], 'for every start', 15, 'accent')),
  widget: (i) => ({ k: 'pick', options: i.ids.map(fsCard) }),
  truth: (i) => i.ids.map((j, k) => (FS_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([5, -1.4], 'no start crawls', 16)],
  hints: () => [
    [ring([1, 1.2], 0.7), ring([1, 2.6], 0.5)],
    [note([5, -1.3], 'near versus far', 14)],
    [note([5, -1.9], 'growing gaps ⇒ no', 14)],
    [note([8.6, 1.1], 'faster far: fine', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => FS_POOL[i.ids[k]!]!.why === 'far'), hint: () => [note([5, -2.2], 'far starts crawl', 14)] },
    { test: (p, i) => p.some((k) => FS_POOL[i.ids[k]!]!.why === 'near'), hint: () => [note([5, -2.2], 'near 0 it crawls', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 2 && !p.includes(k)), hint: () => [note([5, -2.2], 'faster far is fine', 14)] },
  ],
});

// The largest rate α for which SOME bound m e^(−αt) holds over a wobbly decay (m absorbs the bumps).
// Path x(t) = x₀ e^(−αt) g(t), with g periodic (period FR_P), so its peaks shrink by e^(−α·FR_P) each period.
interface FrI { al: number; m: number }
const FR_S = 2, FR_T = 6, FR_X0 = 1.2, FR_W = 2.5, FR_P = PI / FR_W, FR_VIEW: Box4 = [-1.6, -1, 13.6, 5.2];
const frPath = ({ al, m }: FrI) => (t: number) => FR_X0 * Math.exp(-al * t) * (1 + 0.9 * (m - 1) * Math.sin(FR_W * t) ** 2);
const FR_TS = xsOf(0, FR_T, 601);
/** Peaks of the path (local maxima), as (t, x). */
const frPeaks = (i: FrI): V2[] => { const x = FR_TS.map(frPath(i)); return FR_TS.flatMap((t, k): V2[] => (k > 0 && k < 600 && x[k]! >= x[k - 1]! && x[k]! > x[k + 1]! ? [[t, x[k]!]] : [])); };
/** The live bound M e^(−p t), pinned so it just covers the first period of the path. */
const frM = (i: FrI, p: number) => Math.max(...FR_TS.filter((t) => t <= 1.5 * FR_P).map((t) => frPath(i)(t) * Math.exp(p * t)));
const fitRate = defineProbe<FrI, number>({
  id: 'stability.exponential/fit-rate', concept: 'stability.exponential', pattern: 'set-value', prompt: 'Set the largest rate α any bound allows.', difficulty: 3,
  generate: (r) => ({ al: r.pick([0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5]), m: r.pick([2, 3]) }),
  scene: (i) => scene2(FR_VIEW, ...tAxes(FR_S * FR_T, -0.2, 4.6, 't', '‖x‖', intTicks(FR_T, FR_S)), ...yTicks([[1, '1'], [2, '2'], [3, '3'], [4, '4']]),
    ...[1, 2, 3, 4].map((y) => seg([0, y], [12, y], 'fixed', 0.8, { opacity: 0.4 })),
    ...plot((X) => frPath(i)(X / FR_S), 0, 12, FR_VIEW, 'given', 3, {}, 240), txt([8.5, 4.6], '‖x‖ ≤ m e^(−αt)‖x₀‖', 17), txt([8.5, 3.9], 'dashed: your bound', 13, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 1.2, step: 0.02, start: 1.2, display: 'slider' }),
  truth: (i) => i.al,
  tolerance: 0.06,
  live: (i, p) => { const M = frM(i, p); return plot((X) => M * Math.exp((-p * X) / FR_S), 0, 12, FR_VIEW, 'fixed', 2, { dash: true }, 80); },
  reveal: (i) => { const M = frM(i, i.al); return [...plot((X) => M * Math.exp((-i.al * X) / FR_S), 0, 12, FR_VIEW, 'truth', 3, {}, 80),
    ...frPeaks(i).map((q): El2 => ({ k: 'point', at: [q[0] * FR_S, q[1]], role: 'truth', size: 6 })), truthText([8.5, 3.2], `touches every peak: α = ${n(i.al)}`, 14)]; },
  hints: (i) => { const pk = frPeaks(i), p0 = pk[0]!, p1 = pk[1]!;
    return [
      [ring([p0[0] * FR_S, p0[1]], 0.4), ring([last(pk)[0] * FR_S, last(pk)[1]], 0.35)],
      [note([8.5, 3.2], 'peaks stay under', 14)],
      [...pk.map((q) => mark([q[0] * FR_S, q[1]]))],
      [note([8.5, 2.5], `peak ×${n(p1[1] / p0[1])} every ${n(p1[0] - p0[0], 2)} s`, 14), note([8.5, 1.8], 'that ratio = e^(−α·gap)', 13)],
    ]; },
  misconceptions: [
    { test: (p, i) => p > i.al + 0.06, hint: () => [note([8.5, 2.5], 'later peaks poke out', 14)] },
    { test: (p, i) => p < i.al - 0.06, hint: () => [note([8.5, 2.5], 'a steeper bound fits', 14)] },
  ],
});

// ═════════════════════════ stability.lpdf ═════════════════════════
// Pick every V that is locally positive definite (an energy bowl near 0).
const LP_POOL: { f: (x: number) => number; ok: boolean }[] = [
  { f: (x) => x * x, ok: true },
  { f: (x) => 1.2 * (1 - Math.cos(2 * x)), ok: true },
  { f: (x) => x * x - (x ** 4) / 3, ok: true },
  { f: (x) => (x ** 4) / 4, ok: true },
  { f: (x) => (x - 0.8) ** 2, ok: false },
  { f: (x) => x * x + 0.6, ok: false },
  { f: (x) => -0.6 * x * x, ok: false },
  { f: (x) => (x ** 3) / 2, ok: false },
  { f: (x) => (x > 0 ? x * x : 0), ok: false },
];
const LP_MINI: Box4 = [-2.3, -1.6, 2.3, 3.2];
const lpCard = (f: (x: number) => number): Scene2 => scene2(LP_MINI, seg([-2.2, 0], [2.2, 0], 'fixed', 1), seg([0, -1.5], [0, 3.1], 'fixed', 1),
  ...plot(f, -2.2, 2.2, LP_MINI, 'given', 3, {}, 60), pt([0, 0], 'accent', 4));
interface LpI { ids: number[] }
const pickBowls = defineProbe<LpI, number[]>({
  id: 'stability.lpdf/pick-bowls', concept: 'stability.lpdf', pattern: 'pick-picture', prompt: 'Pick every V that is locally positive definite.', difficulty: 2,
  generate: (r) => ({ ids: pickCards(r, LP_POOL.map((d) => d.ok)) }),
  scene: () => scene2([-4, -1.6, 4, 3.2], seg([-3.6, 0], [3.6, 0], 'fixed', 1.2), seg([0, -1.2], [0, 3], 'fixed', 1.2),
    ...plot((x) => 0.5 * x * x * (1.2 + Math.sin(2 * x)), -2.2, 2.2, [-4, -1.6, 4, 3.2], 'given', 2.5),
    circ([0, 0], 1.1, 'accent', { dash: true }), txt([2.6, 2.6], 'V(0) = 0', 18), txt([2.6, 1.9], 'V > 0 nearby', 16)),
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => lpCard(LP_POOL[j]!.f)) }),
  truth: (i) => i.ids.map((j, k) => (LP_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([-2.4, 2.6], 'bowl at 0', 18)],
  hints: () => [
    [ring([0, 0], 1.2)],
    [note([-2.4, 2.6], 'zero at 0?', 15)],
    [note([-2.4, 1.9], 'rises both sides?', 15)],
    [note([-2.4, 1.2], 'far away: ignore', 15)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => [4, 5].includes(i.ids[k]!)), hint: () => [note([2.6, -1.0], 'V(0) must be 0', 14)] },
    { test: (p, i) => p.some((k) => [6, 7, 8].includes(i.ids[k]!)), hint: () => [note([2.6, -1.0], 'needs V > 0 near 0', 14)] },
    { test: (p, i) => i.ids.some((j, k) => (j === 1 || j === 2) && !p.includes(k)), hint: () => [note([2.6, -1.0], 'only near 0 counts', 14)] },
  ],
});

// Draw a rising lower bound α(‖x‖) under a wavy bowl.
interface LbI { ph: number; c: number }
const LB_VIEW: Box4 = [-6.6, -0.8, 6.8, 6.6];
const lbV = ({ ph, c }: LbI) => (x: number) => c * x * x * (1.5 + Math.sin(2.5 * x + ph));
const lbM = (i: LbI) => (r: number) => Math.min(lbV(i)(r), lbV(i)(-r));
const LB_RS = xsOf(0, 3, 31);
const lbRun = (i: LbI) => { const m = LB_RS.map(lbM(i)); return m.map((_, k) => Math.min(...m.slice(k))); };
const lbTruth = (i: LbI) => lbRun(i).map((v) => 0.85 * v);
const lbJudge = (p: number[], i: LbI) => {
  const m = LB_RS.map(lbM(i)), run = lbRun(i);
  let e = p[0]! - 0.35;
  p.forEach((y, k) => { e = Math.max(e, y - (m[k]! + 0.25)); if (k) e = Math.max(e, p[k - 1]! - y - 0.15); });
  e = Math.max(e, 0.25 * last(run) - last(p));
  return { ok: e <= 0, err: Math.max(0, e) };
};
const lowerBound = defineProbe<LbI, number[]>({
  id: 'stability.lpdf/lower-bound', concept: 'stability.lpdf', pattern: 'sketch-curve', prompt: 'Draw a rising curve under V.', difficulty: 3,
  generate: (r) => ({ ph: r.pick([0, 1, 2, 3, 4, 5]), c: r.pick([0.24, 0.26]) }),
  scene: (i) => scene2(LB_VIEW, arr([-6.4, 0], [6.6, 0], 'fixed', 1.5), arr([0, -0.3], [0, 6.4], 'fixed', 1.5),
    txt([6.5, -0.45], '‖x‖', 14, 'fixed'), txt([-6.2, -0.45], 'x < 0', 13, 'fixed'),
    ...plot((X) => lbV(i)(X / 2), -6, 6, LB_VIEW, 'given', 2.5), ...plot((X) => lbV(i)(-X / 2), 0, 6, LB_VIEW, 'given', 1.5, { dash: true }),
    txt([-3.5, 5.8], 'V(x)', 18), txt([4.6, 6.2], 'dashed: V(−x)', 13)),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 31, yMin: 0, yMax: 6 }),
  truth: lbTruth,
  judge: lbJudge,
  reveal: (i) => [poly(xsOf(0, 6, 31).map((X, k): V2 => [X, lbTruth(i)[k]!]), 'truth', 3), truthText([3.4, -0.5], 'α(‖x‖) below both', 14)],
  hints: (i) => {
    const m = LB_RS.map(lbM(i)), kMin = m.slice(8).reduce((b, v, k) => (v < m[b]! ? k + 8 : b), 8);
    return [
      [ring([0, 0], 0.45), note([-1.4, 0.7], 'starts at 0', 13)],
      [note([3, 5.6], 'under both curves', 14)],
      [poly(xsOf(0, 6, 31).map((X, k): V2 => [X, m[k]!]), 'hint', 3, { opacity: 0.6 })],
      [ring([2 * LB_RS[kMin]!, m[kMin]!], 0.4), note([2 * LB_RS[kMin]!, m[kMin]! - 0.6], 'stay below dips', 13)],
    ];
  },
  misconceptions: [
    { test: (p) => p.some((y, k) => k > 0 && y < p[k - 1]! - 0.15), hint: () => [note([3, 4.8], 'never go down', 14)] },
    { test: (p, i) => p.some((y, k) => y > LB_RS.map(lbM(i))[k]! + 0.25), hint: () => [note([3, 4.8], 'stay under V', 14)] },
  ],
});

// ═════════════════════════ stability.pdf-function ═════════════════════════
const PD_POOL: { f: (x: number) => number; ok: boolean }[] = [
  { f: (x) => (x * x) / 2, ok: true }, { f: (x) => Math.log(1 + x * x), ok: true }, { f: (x) => 0.35 * Math.abs(x) ** 1.5, ok: true }, { f: (x) => (x ** 4) / 30, ok: true },
  { f: (x) => (2 * x * x) / (1 + x * x), ok: false }, { f: (x) => 2 * (1 - Math.exp((-x * x) / 2)), ok: false }, { f: (x) => 1.2 * Math.atan(x * x), ok: false }, { f: (x) => (2.4 * x * x) / (3 + x * x), ok: false },
];
const PD_MINI: Box4 = [-4.3, -0.4, 4.3, 3.2];
const pdCard = (f: (x: number) => number): Scene2 => scene2(PD_MINI, seg([-4.2, 0], [4.2, 0], 'fixed', 1), seg([0, -0.3], [0, 3.1], 'fixed', 1), ...plot(f, -4.2, 4.2, PD_MINI, 'given', 3, {}, 60));
interface PdI { ids: number[] }
const pickUnbounded = defineProbe<PdI, number[]>({
  id: 'stability.pdf-function/bounded-levels', concept: 'stability.pdf-function', pattern: 'pick-picture', prompt: 'Pick every V whose levels all stay bounded.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, PD_POOL.map((d) => d.ok)) }),
  scene: () => scene2([-4.4, -0.9, 4.4, 3.4], seg([-4.2, 0], [4.2, 0], 'fixed', 1.2), seg([0, -0.3], [0, 3.2], 'fixed', 1.2),
    ...plot((x) => (x * x) / 3, -3.1, 3.1, [-4.4, -0.9, 4.4, 3.4], 'given', 2.5), seg([-4.2, 1.5], [4.2, 1.5], 'accent', 1.5, { dash: true }), txt([3.7, 1.8], 'V = c', 15, 'accent'),
    { k: 'interval', a: -Math.sqrt(4.5), b: Math.sqrt(4.5), y: 0, role: 'accent' }, txt([0, -0.55], '{V ≤ c}', 15, 'accent')),
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => pdCard(PD_POOL[j]!.f)) }),
  truth: (i) => i.ids.map((j, k) => (PD_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([-2.6, 2.9], 'grows forever', 16)],
  hints: () => [
    [ring([3.2, 1.5], 0.5)],
    [note([-2.6, 2.9], 'try a high c', 15)],
    [seg([-4.2, 2.8], [4.2, 2.8], 'hint', 2, { dash: true }), note([-2.6, 2.4], 'still crosses?', 14)],
    [note([2.2, 0.6], 'flat top ⇒ unbounded', 13)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !PD_POOL[i.ids[k]!]!.ok), hint: () => [note([0, 3.2], 'it levels off: open', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 1 && !p.includes(k)), hint: () => [note([0, 3.2], 'slow growth still grows', 14)] },
  ],
});

// Which curve is the level set V = 1?
const LV: { t: string; V: (p: V2) => number }[] = [
  { t: 'V = x²/4 + y²', V: ([x, y]) => (x * x) / 4 + y * y },
  { t: 'V = x² + y²/2', V: ([x, y]) => x * x + (y * y) / 2 },
  { t: 'V = x²/(1+x²) + y²', V: ([x, y]) => (x * x) / (1 + x * x) + y * y },
  { t: 'V = x² + y²/(1+y²)', V: ([x, y]) => x * x + (y * y) / (1 + y * y) },
];
const LV_MINI: Box4 = [-4.2, -2.6, 4.2, 2.6];
const lvCard = (j: number): Scene2 => scene2(LV_MINI, seg([-4.2, 0], [4.2, 0], 'fixed', 1), seg([0, -2.6], [0, 2.6], 'fixed', 1), ...levelEls(LV[j]!.V, 1, 9, 'given', 3, {}, LV_MINI), pt([0, 0], 'given', 3));
interface LvI { v: number; order: number[] }
const whichLevel = defineProbe<LvI, number>({
  id: 'stability.pdf-function/which-level', concept: 'stability.pdf-function', pattern: 'pick-picture', prompt: 'Which curve is V = 1?', difficulty: 3,
  generate: (r) => ({ v: r.int(0, 3), order: r.shuffle([0, 1, 2, 3]) }),
  scene: (i) => scene2([-5, -2.8, 5, 2.8], seg([-4.8, 0], [4.8, 0], 'fixed', 1), seg([0, -2.6], [0, 2.6], 'fixed', 1),
    ...levelEls(LV[i.v]!.V, 0.25, 9, 'given', 2), ...levelEls(LV[i.v]!.V, 0.5, 9, 'given', 2),
    txt([-3, 2.3], LV[i.v]!.t, 22), txt([3.3, 2.3], 'V = ¼, ½ drawn', 14)),
  widget: (i) => ({ k: 'choice', options: i.order.map(lvCard) }),
  truth: (i) => i.order.indexOf(i.v),
  reveal: (i) => levelEls(LV[i.v]!.V, 1, 9, 'truth', 3, {}, [-5, -2.8, 5, 2.8]).concat([truthText([3.3, -2.3], 'V = 1', 18)]),
  hints: (i) => {
    const V = LV[i.v]!.V, onX = V([9, 0]) >= 1, onY = V([0, 9]) >= 1;
    // where V = 1 crosses each axis, by bisection along that axis
    const cross = (u: V2) => { let lo = 0, hi = 9; for (let k = 0; k < 40; k++) { const m = (lo + hi) / 2; if (V([m * u[0], m * u[1]]) < 1) lo = m; else hi = m; } return (lo + hi) / 2; };
    const cx = onX ? cross([1, 0]) : 0, cy = onY ? cross([0, 1]) : 0;
    return [
      [box([-3, 2.3], 4.4, 0.8)],
      [note([-3, 1.5], onX ? 'y = 0: solve x' : 'y = 0: never 1', 14)],
      [...(onY ? [mark([0, cy]), mark([0, -cy])] : []), ...(onX ? [mark([cx, 0]), mark([-cx, 0])] : []), note([3.3, 1.5], 'axis crossings', 14)],
      [note([-3, -2.3], onX && onY ? 'closed loop' : 'open: rays miss 1', 14)],
    ];
  },
  misconceptions: [{ test: (p, i) => (i.order[p]! >= 2) !== (i.v >= 2), hint: () => [note([0, -2.6], 'closed or open?', 14)] }],
});

// ═════════════════════════ stability.decrescent ═════════════════════════
const DE_POOL: { f: (x: number, t: number) => number; ok: boolean }[] = [
  { f: (x, t) => ((1 + t) * x * x) / 2, ok: false },
  { f: (x, t) => ((1 + Math.exp(-t)) * x * x) / 2, ok: true },
  { f: (x, t) => ((2 + Math.sin(2 * t)) * x * x) / 2.5, ok: true },
  { f: (x, t) => (Math.exp(t / 2) * x * x) / 3, ok: false },
  { f: (x, t) => (1.5 * x * x) / (1 + t), ok: true },
  { f: (x, t) => ((1 + (t * t) / 4) * x * x) / 2, ok: false },
];
const DE_TS = [0, 1, 2, 4];
// Each card: the bowls V(x, t) at t = 0, 1, 2, 4 (bolder = later) and, below, a strip of the steepness
// c(t) = V(1, t) for t ∈ [0, 12]: a bounded wiggle, a level-off and unbounded growth look different there.
const DE_MINI: Box4 = [-2.3, -2.9, 2.3, 4.2];
const DE_SY0 = -2.6, DE_SH = 0.6, DE_ST = 12, DE_SX = (t: number) => -2.1 + (4.2 * t) / DE_ST;
/** Strip geometry: t ∈ [0, 12] across, c ∈ [0, 3] up (clipped). */
const deStrip = (c: (t: number) => number, role: Role = 'given', ex: Ex = {}, width = 2): El2[] => [
  ...plot((X) => DE_SY0 + DE_SH * Math.min(3, c(((X + 2.1) / 4.2) * DE_ST)), -2.1, 2.1, [-2.2, DE_SY0 - 0.1, 2.2, DE_SY0 + DE_SH * 3 + 0.05], role, width, ex, 80),
];
const deStripAxes = (y0 = DE_SY0): El2[] => [arr([-2.1, y0], [2.25, y0], 'fixed', 1), arr([-2.1, y0], [-2.1, y0 + DE_SH * 3 + 0.15], 'fixed', 1)];
const deCard = (f: (x: number, t: number) => number): Scene2 => scene2(DE_MINI, seg([-2.2, 0], [2.2, 0], 'fixed', 1), seg([0, -0.3], [0, 4.1], 'fixed', 1),
  ...DE_TS.flatMap((t, k) => plot((x) => f(x, t), -2.2, 2.2, DE_MINI, 'given', 1.2 + 0.6 * k, { opacity: 0.35 + 0.2 * k }, 40)),
  ...deStripAxes(), ...deStrip((t) => f(1, t), 'given', {}, 2),
  ...DE_TS.map((t, k): El2 => ({ k: 'point', at: [DE_SX(t), DE_SY0 + DE_SH * Math.min(3, f(1, t))], role: 'given', size: 3 + k, opacity: 0.45 + 0.18 * k })));
interface DeI { ids: number[] }
const DE_EX = (t: number) => (1 + t) / 2;
const pickDecrescent = defineProbe<DeI, number[]>({
  id: 'stability.decrescent/pick-decrescent', concept: 'stability.decrescent', pattern: 'pick-picture', prompt: 'Pick every V that stays under one bowl.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, DE_POOL.map((d) => d.ok)) }),
  cause: 2.5,
  scene: (_i, t) => { const tt = 6 * t, b: Box4 = [-4, -3.2, 4, 4.6]; return scene2(b, seg([-3.6, 0], [3.6, 0], 'fixed', 1.2), seg([0, -0.3], [0, 4.4], 'fixed', 1.2),
    ...plot((x) => x * x, -2.1, 2.1, b, 'accent', 2, { dash: true }), txt([2.6, 4.2], 'one bowl β', 14, 'accent'),
    ...plot((x) => DE_EX(tt) * x * x, -2.1, 2.1, b, 'given', 3), txt([-2.6, 4.2], `t = ${n(tt, 1)}`, 18), txt([-2.6, 3.5], '(1 + t)x²/2', 16),
    txt([0, -0.35], 'bold = later t', 13, 'fixed'),
    // the example's steepness strip: c(t) = V(1, t) against the cap c = 1 of β = x²
    ...deStripAxes(), ...deStrip((u) => (u <= tt * 2 ? DE_EX(u) : NaN), 'given', {}, 2.5),
    seg([-2.1, DE_SY0 + DE_SH], [2.1, DE_SY0 + DE_SH], 'accent', 1.5, { dash: true }), txt([3.1, DE_SY0 + DE_SH], 'cap of β', 12, 'accent'),
    txt([3.1, DE_SY0 + 1.5], 'c(t) = V(1, t)', 12, 'fixed'), txt([2.35, DE_SY0 - 0.3], 't → 12', 11, 'fixed')); },
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => deCard(DE_POOL[j]!.f)) }),
  truth: (i) => i.ids.map((j, k) => (DE_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: (i) => [truthText([2.6, 3.4], 'strip stays capped', 15),
    // 1.5x²/(1+t) passes the cap but has no floor: decrescent, yet not lpdf
    ...(i.ids.includes(4) ? [truthText([-2.6, 1.0], '1.5x²/(1+t): no floor', 12)] : [])],
  hints: () => [
    [ring([0, DE_SY0 + 0.9], 1.2)],
    [note([2.6, 3.4], 'lower strips: c(t)', 15)],
    [note([2.6, 2.7], 'under a flat cap?', 15)],
    [note([2.6, 2.0], 'bounded: fine', 15), note([2.6, 1.3], 'rising forever: no', 15)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !DE_POOL[i.ids[k]!]!.ok), hint: () => [note([-2.6, 2.4], 'that strip keeps rising', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 4 && !p.includes(k)), hint: () => [note([-2.6, 2.4], 'falling with t is fine', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 2 && !p.includes(k)), hint: () => [note([-2.6, 1.7], 'a bounded wiggle is fine', 14)] },
  ],
});

// ═════════════════════════ stability.lpdf (time-varying) ═════════════════════════
// V(x, t) must stay above ONE fixed bowl α(‖x‖) for every t ≥ 0. Each card: V at t = 0, 2, π, 9 (bolder = later)
// and the strip c(t) = V(1, t): a floor shows as a strip that never sinks to 0.
const LT_POOL: { f: (x: number, t: number) => number; ok: boolean }[] = [
  { f: (x, t) => ((1 + Math.exp(-t)) * x * x) / 2, ok: true },
  { f: (x, t) => ((2 + Math.sin(2 * t)) * x * x) / 2.5, ok: true },
  { f: (x, t) => ((1 + t) * x * x) / 2, ok: true },
  { f: (x, t) => (1.5 * x * x) / (1 + t), ok: false },
  { f: (x, t) => Math.exp(-t / 2) * x * x, ok: false },
  { f: (x, t) => (x * x * (1 + Math.cos(t))) / 2, ok: false },
];
const LT_TS = [0, 2, PI, 9];
const ltEls = (f: (x: number, t: number) => number, b: Box4 = DE_MINI): El2[] => [
  seg([-2.2, 0], [2.2, 0], 'fixed', 1), seg([0, -0.3], [0, 4.1], 'fixed', 1),
  ...LT_TS.flatMap((t, k) => plot((x) => f(x, t), -2.2, 2.2, b, 'given', 1.2 + 0.6 * k, { opacity: 0.35 + 0.2 * k }, 40)),
  ...deStripAxes(), ...deStrip((t) => f(1, t), 'given', {}, 2),
  ...LT_TS.map((t, k): El2 => ({ k: 'point', at: [DE_SX(t), DE_SY0 + DE_SH * Math.min(3, f(1, t))], role: 'given', size: 3 + k, opacity: 0.45 + 0.18 * k })),
];
const LT_EX = (x: number, t: number) => ((1.5 + Math.cos(t)) * x * x) / 2;
const LT_VIEW: Box4 = [-6.4, -3.2, 6.4, 4.6];
interface LtI { ids: number[] }
const pickTimeBowls = defineProbe<LtI, number[]>({
  id: 'stability.lpdf/pick-time-bowls', concept: 'stability.lpdf', pattern: 'pick-picture', prompt: 'Pick every V(x,t) staying above one bowl.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, LT_POOL.map((d) => d.ok)) }),
  scene: () => scene2(LT_VIEW, ...ltEls(LT_EX, LT_VIEW),
    txt([-4.4, 3.9], '(1.5 + cos t)x²/2', 15), txt([-4.4, 3.2], 't = 0, 2, π, 9', 13, 'fixed'), txt([-4.4, 2.6], 'bold = later t', 13, 'fixed'),
    txt([4.2, DE_SY0 + 1.3], 'c(t) = V(1, t)', 12, 'fixed'), txt([2.5, DE_SY0 - 0.3], 't → 12', 11, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => scene2(DE_MINI, ...ltEls(LT_POOL[j]!.f))) }),
  truth: (i) => i.ids.map((j, k) => (LT_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [...plot((x) => 0.2 * x * x, -2.2, 2.2, LT_VIEW, 'truth', 2.5, { dash: true }),
    seg([-2.1, DE_SY0 + DE_SH * 0.2], [2.1, DE_SY0 + DE_SH * 0.2], 'truth', 2, { dash: true }), truthText([4.4, 1.2], 'floor α = 0.2x²', 14), truthText([4.4, 0.5], 'strip stays above', 14)],
  hints: () => [
    [ring([0.6, 0.15], 0.7), note([4.4, 3.4], 'boldest = latest', 14)],
    [note([4.4, 2.7], 'one floor, every t', 14)],
    [...plot((x) => 0.2 * x * x, -2.2, 2.2, LT_VIEW, 'hint', 2.5, { dash: true }), seg([-2.1, DE_SY0 + DE_SH * 0.2], [2.1, DE_SY0 + DE_SH * 0.2], 'hint', 2, { dash: true }), note([4.4, 2.0], 'dashed: a floor', 14)],
    [note([4.4, -0.4], 'strip sinks to 0?', 14), note([4.4, -1.1], 'then: no floor', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => i.ids[k] === 3 || i.ids[k] === 4), hint: () => [note([-4.4, 1.6], 'flattens toward 0 later', 14)] },
    { test: (p, i) => p.some((k) => i.ids[k] === 5), hint: () => [note([-4.4, 1.6], 'flat at t = π', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 2 && !p.includes(k)), hint: () => [note([-4.4, 0.9], 'growing stays above', 14)] },
  ],
});

// Sketch an upper bound over a family that rises toward a limit.
interface UbI { s: number }
const UB_X = 3, UB_VIEW: Box4 = [-1.4, -0.9, 9.6, 11.6];
const ubTs = [0, 0.5, 1, 2];
const ubV = (s: number, t: number) => (r: number) => (s - (s - 1) * Math.exp(-t)) * r * r;
const UB_RS = xsOf(0, 2, 31);
const ubTruth = ({ s }: UbI) => UB_RS.map((r) => Math.min(11, 1.1 * s * r * r));
const ubJudge = (p: number[], { s }: UbI) => {
  let e = p[0]! - 0.6;
  p.forEach((y, k) => { e = Math.max(e, s * UB_RS[k]! ** 2 - 0.35 - y); if (k) e = Math.max(e, p[k - 1]! - y - 0.3); });
  return { ok: e <= 0, err: Math.max(0, e) };
};
const ubFormula = (s: number) => (s === 2 ? '(2 − e^(−t)) r²' : `(${n(s)} − ${n(s - 1)}e^(−t)) r²`);
const upperBound = defineProbe<UbI, number[]>({
  id: 'stability.decrescent/upper-bound', concept: 'stability.decrescent', pattern: 'sketch-curve', prompt: 'Draw one curve above V for all t.', difficulty: 3,
  generate: (r) => ({ s: r.pick([1.5, 2, 2.5]) }),
  scene: ({ s }) => scene2(UB_VIEW, ...tAxes(6, -0.2, 11, 'r = ‖x‖', 'V'), ...yTicks([[2, '2'], [4, '4'], [6, '6'], [8, '8'], [10, '10']]),
    ...[1, 2].map((r): El2 => txt([UB_X * r, -0.45], String(r), 13, 'fixed')),
    ...ubTs.flatMap((t, k) => plot((X) => ubV(s, t)(X / UB_X), 0, 6, UB_VIEW, 'given', 1.4 + 0.5 * k, { opacity: 0.4 + 0.2 * k }, 40)),
    txt([2.4, 10.4], `V = ${ubFormula(s)}`, 18), txt([2.4, 9.3], 't = 0, ½, 1, 2', 14, 'fixed')),
  widget: () => ({ k: 'sketch', from: 0, to: 6, samples: 31, yMin: 0, yMax: 11 }),
  truth: ubTruth,
  judge: ubJudge,
  reveal: ({ s }) => [...plot((X) => s * (X / UB_X) ** 2, 0, 6, UB_VIEW, 'truth', 3), truthText([7.6, Math.min(10.5, s * 4)], `${n(s)}r² cap`, 15)],
  hints: ({ s }) => [
    [ring([6, ubV(s, 2)(2)], 0.5)],
    [note([2.4, 8.3], 't → ∞: e^(−t) → 0', 14)],
    [mark([UB_X, s], `r = 1: ${n(s)}`)],
    [...plot((X) => s * (X / UB_X) ** 2, 0, 6, UB_VIEW, 'hint', 2, { dash: true })],
  ],
  misconceptions: [
    { test: (p, { s }) => p.some((y, k) => y < s * UB_RS[k]! ** 2 - 0.35) && p.every((y, k) => y >= ubV(s, 2)(UB_RS[k]!) - 0.3), hint: () => [note([2.4, 7.3], 'later t sits higher', 14)] },
    { test: (p) => p[0]! > 0.6, hint: () => [note([2.4, 7.3], 'bound must start at 0', 14)] },
  ],
});

// ═════════════════════════ stability.derivative-along-flow ═════════════════════════
// Where does V = x² + y² fall? Arrows cross circles inward.
interface BdI { a: number; b: number; w: number }
const bdF = ({ a, b, w }: BdI): F2 => ([x, y]) => { const r = Math.hypot(x, y), g = 0.25 * (r - a) * (r - b); return [g * x - w * y, g * y + w * x]; };
const BD_VIEW: Box4 = [-7.6, -4.8, 7.6, 4.8];
const bandFalls = defineProbe<BdI, [number, number]>({
  id: 'stability.derivative-along-flow/where-falls', concept: 'stability.derivative-along-flow', pattern: 'mark-interval', prompt: 'Mark the radii where V falls.', difficulty: 3,
  // (1.5, 2.5) is excluded: the untouched interval handles already sit there
  generate: (r) => { for (;;) { const a = r.pick([0.5, 1, 1.5]), b = r.pick([2.5, 3, 3.5, 4]), w = r.pick([0.5, -0.5]); if (!(a === 1.5 && b === 2.5)) return { a, b, w }; } },
  scene: (i) => scene2(BD_VIEW, fld(bdF(i), 0.6, { role: 'given', opacity: 0.75, scale: 0.6 }),
    ...[1, 2, 3, 4].flatMap((r): El2[] => [circ([0, 0], r, 'accent', { dash: true }), txt([-r * 0.71 - 0.25, r * 0.71 + 0.25], `V = ${r * r}`, 13, 'accent')]),
    ...[0.5, 1.5, 2.5, 3.5].map((r): El2 => circ([0, 0], r, 'accent', { dash: true, opacity: 0.35 })),
    { k: 'numberline', from: 0, to: 4.5, step: 0.5, role: 'fixed' }, txt([5.9, 4.3], 'V = x² + y²', 18)),
  widget: () => ({ k: 'interval', min: 0, max: 4.5, step: 0.25 }),
  truth: (i) => [i.a, i.b],
  tolerance: 0.26,
  reveal: (i) => [{ k: 'interval', a: i.a, b: i.b, y: 0, role: 'truth' }, circ([0, 0], i.a, 'truth'), circ([0, 0], i.b, 'truth'), truthText([5.9, -4.3], 'V̇ < 0 between', 15)],
  hints: (i) => {
    const m = (i.a + i.b) / 2;
    return [
      [ring([m, 0], 0.5)],
      [note([5.9, 3.5], 'V̇ < 0: arrows cross in', 14)],
      [bracket(Math.max(0, i.a - 0.75), Math.min(4.5, i.b + 0.75), -0.7)],
      [i.a / 2, m, Math.min(4.4, i.b + 0.4)].map((r): El2 => { const d = Math.sign(bdF(i)([r, 0])[0]); return nudge([r - 0.25 * d, 0.6], [r + 0.25 * d, 0.6]); }),
    ];
  },
  misconceptions: [
    { test: ([lo, hi], i) => Math.abs(lo - i.b) < 0.3 && hi > 4.2, hint: () => [note([5.9, 2.7], 'outward = V rising', 14)] },
    { test: ([lo, hi]) => lo < 0.2 && hi > 4.3, hint: () => [note([5.9, 2.7], 'not everywhere', 14)] },
  ],
});

// Sketch V(x(t)) along a drawn trajectory: read the circle it crosses at each dot.
interface VtI { A: number; p0: V2 }
const VT_AS: Mat[] = [[[-0.25, 1.5], [-0.6, -0.25]], [[-0.25, 0.6], [-1.5, -0.25]], [[-0.3, 1.2], [-0.8, -0.3]]];
const VT_C: V2 = [-5, 5], VT_S = 2, VT_T = 6, VT_VIEW: Box4 = [-8.6, -1, 13.6, 10.8];
const vtPath = (i: VtI) => flowPath(linF(VT_AS[i.A]!), i.p0, VT_T, 300);
const vtTruth = (i: VtI) => every(vtPath(i), 31).map((p) => p[0] * p[0] + p[1] * p[1]);
const sketchVt = defineProbe<VtI, number[]>({
  id: 'stability.derivative-along-flow/sketch-v', concept: 'stability.derivative-along-flow', pattern: 'sketch-curve', prompt: 'Sketch V along the trajectory.', difficulty: 3,
  generate: (r) => ({ A: r.int(0, 2), p0: r.pick([[0, 2.8], [2.8, 0], [0, -2.8], [-2.8, 0], [2, 2], [-2, -2]] as V2[]) }),
  scene: (i) => {
    const path = vtPath(i), sh = (p: V2): V2 => [VT_C[0] + p[0], VT_C[1] + p[1]];
    return scene2(VT_VIEW,
      ...[1, 2, 3].flatMap((r): El2[] => [circ(VT_C, r, 'accent', { dash: true }), txt([VT_C[0] + r * 0.71 + 0.35, VT_C[1] - r * 0.71 - 0.3], `V = ${r * r}`, 12, 'accent')]),
      seg([VT_C[0] - 3.4, VT_C[1]], [VT_C[0] + 3.4, VT_C[1]], 'fixed', 1), seg([VT_C[0], VT_C[1] - 3.4], [VT_C[0], VT_C[1] + 3.4], 'fixed', 1),
      poly(path.map(sh), 'given', 2.2), ...[0, 1, 2, 3, 4, 5, 6].flatMap((t): El2[] => { const q = sh(path[t * 50]!); return [pt(q, 'given', 4), txt([q[0] + 0.3, q[1] + 0.3], String(t), 11)]; }),
      ...tAxes(VT_S * VT_T, -0.2, 10.4, 't', 'V', intTicks(VT_T, VT_S)), ...yTicks([[1, '1'], [4, '4'], [9, '9']]),
      ...[1, 4, 9].map((y) => seg([0, y], [12, y], 'fixed', 0.8, { opacity: 0.35 })));
  },
  widget: () => ({ k: 'sketch', from: 0, to: VT_S * VT_T, samples: 31, yMin: 0, yMax: 10 }),
  truth: vtTruth,
  judge: sketchJudge(vtTruth, 0.7),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, vtTruth(i)[k]!]), 'truth', 3), truthText([8, 8.5], 'V(x(t))', 16)],
  hints: (i) => {
    const path = vtPath(i), v = (t: number) => { const p = path[t * 50]!; return p[0] * p[0] + p[1] * p[1]; };
    return [
      [ring([VT_C[0] + i.p0[0], VT_C[1] + i.p0[1]], 0.45), ring([0, v(0)], 0.4)],
      [note([VT_C[0], 9.3], 'read each circle', 13)],
      [seg([12, 0], [12, 1.5], 'hint', 6, { opacity: 0.6 }), note([11, 2.1], 'ends low', 13)],
      [mark([VT_S, v(1)], 't = 1'), mark([2 * VT_S, v(2)], 't = 2')],
    ];
  },
  misconceptions: [
    { test: (p) => last(p) > p[0]!, hint: () => [note([6, 9.6], 'it spirals inward', 14)] },
    { test: (p, i) => rms(p, vtTruth(i)) > 0.7 && rms(p, xsOf(0, 6, 31).map((t) => vtTruth(i)[0]! * Math.exp(-0.5 * t))) < 0.7, hint: () => [note([6, 9.6], 'V can rise briefly', 14)] },
  ],
});

// V̇ = ∂V/∂t + ∇V · f at a point (half the instances have a V that also changes with time).
interface VdI { g: V2; f: V2; dt: number }
const vdFlow = ({ g, f }: VdI) => g[0] * f[0] + g[1] * f[1];
const vdDot = (i: VdI) => i.dt + vdFlow(i);
const VD_BS = 0.22, VD_BX = 4.6;
/** An arrow label set off to the side of its tip, so it clears the head and the grid numbers. */
const tipLabel = (v: V2, text: string, side = 1, role: Role = 'given'): El2 => {
  const m = Math.hypot(v[0], v[1]), u: V2 = [v[0] / m, v[1] / m];
  return txt([v[0] + 0.35 * u[0] - side * 0.5 * u[1], v[1] + 0.35 * u[1] + side * 0.5 * u[0]], text, 14, role);
};
const vdotValue = defineProbe<VdI, number>({
  id: 'stability.derivative-along-flow/vdot-value', concept: 'stability.derivative-along-flow', pattern: 'set-value', prompt: 'Set V̇ at the dot.', difficulty: 2,
  generate: (r) => {
    const timed = r.int(0, 1) === 1;
    for (;;) {
      const g: V2 = [r.int(-3, 3), r.int(-3, 3)], f: V2 = [r.int(-3, 3), r.int(-3, 3)], dt = timed ? r.sign() * r.int(1, 3) : 0, d = g[0] * f[0] + g[1] * f[1] + dt;
      if ((g[0] || g[1]) && (f[0] || f[1]) && d !== 0 && Math.abs(d) <= 10 && Math.abs(d - dt) <= 10 && d !== g[0] * f[1] - g[1] * f[0] + dt && Math.hypot(...g) >= 1.4) return { g, f, dt };
    }
  },
  scene: (i) => {
    const { g, f } = i, u: V2 = [-g[1] / Math.hypot(...g), g[0] / Math.hypot(...g)], cr = g[0] * f[1] - g[1] * f[0];
    return scene2([-5.5, -3.6, 5.5, 3.6], { k: 'grid', step: 1, role: 'fixed', opacity: 0.5, labels: 1 },
      seg([-4 * u[0], -4 * u[1]], [4 * u[0], 4 * u[1]], 'fixed', 2, { dash: true }), txt([3.2 * u[0] + 0.4, 3.2 * u[1] + 0.4], 'level set', 13, 'fixed'),
      arr([0, 0], g, 'accent', 3), tipLabel(g, `∇V = (${n(g[0])}, ${n(g[1])})`, cr >= 0 ? -1 : 1, 'accent'),
      arr([0, 0], f, 'given', 3), tipLabel(f, `f = (${n(f[0])}, ${n(f[1])})`, cr >= 0 ? 1 : -1), pt([0, 0], 'given', 6),
      txt([-3.3, 3.1], 'V̇ = ∂V/∂t + ∇V · f', 20),
      // the time part: V's own change at this point, drawn as a bar
      seg([VD_BX - 0.5, 0], [VD_BX + 0.5, 0], 'fixed', 1.5),
      ...(i.dt ? [{ k: 'bar', x: VD_BX, h: VD_BS * i.dt, w: 0.5, role: 'accent' } as El2] : []),
      txt([VD_BX, i.dt >= 0 ? -0.45 : 0.45], `∂V/∂t = ${n(i.dt)}`, 14, 'accent'));
  },
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: vdDot,
  reveal: (i) => {
    // a waterfall: g₁f₁, then g₂f₂, then ∂V/∂t, landing on V̇
    const a = i.g[0] * i.f[0], b = i.g[1] * i.f[1], X = -4.9;
    const bar = (x: number, y0: number, h: number, label: string): El2[] => (h ? [{ k: 'bar', x, y0: VD_BS * y0, h: VD_BS * h, w: 0.45, role: 'truth' } as El2, txt([x, VD_BS * (y0 + h) + (h > 0 ? 0.3 : -0.3)], `${label} ${h > 0 ? '+' : '−'}${n(Math.abs(h))}`, 12, 'truth')] : []);
    return [...bar(X, 0, a, 'g₁f₁'), ...bar(X + 0.9, a, b, 'g₂f₂'), ...bar(X + 1.8, a + b, i.dt, '∂V/∂t'),
      seg([X - 0.4, VD_BS * vdDot(i)], [X + 2.2, VD_BS * vdDot(i)], 'truth', 2.5), truthText([-3.3, -3.1], `V̇ = ${n(vdDot(i))}`, 20)];
  },
  hints: (i) => {
    const d = vdFlow(i), g2 = i.g[0] ** 2 + i.g[1] ** 2, pr: V2 = [(i.g[0] * d) / g2, (i.g[1] * d) / g2];
    return [
      [box([-3.3, 3.1], 5, 0.8)],
      [note([3.4, -3.1], d > 0 ? 'f crosses outward' : 'f crosses inward', 14), ...(i.dt ? [ring([VD_BX, (VD_BS * i.dt) / 2], 0.6)] : [])],
      [note([-3.3, 2.3], d > 0 ? '∇V · f > 0' : '∇V · f < 0', 14)],
      [seg(i.f, pr, 'hint', 2, { dash: true }), arr([0, 0], pr, 'hint', 3), note([-3.3, -2.3], `${n(i.dt)} + ${n(i.g[0])}·${n(i.f[0])} + …`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p === -vdDot(i), hint: () => [note([3.4, 3.1], 'check the sign', 14)] },
    { test: (p, i) => i.dt !== 0 && p === vdFlow(i), hint: () => [note([3.4, 3.1], 'add ∂V/∂t', 14)] },
    { test: (p, i) => p === i.g[0] * i.f[1] - i.g[1] * i.f[0] + i.dt, hint: () => [note([3.4, 3.1], 'dot, not cross', 14)] },
  ],
});

// V(x, t) changes with time too: V̇ = ∂V/∂t + (∂V/∂x)·ẋ on a line.
// V = (2 + s·e^(−t))x² (s = 1: the bowl flattens; s = −1: it steepens), ẋ = −c·x.
interface VwI { s: 1 | -1; c: number; t: number; x: number }
const VW_E: Record<number, number> = { 0: 1, 0.25: 0.78, 0.5: 0.61, 1: 0.37 };
const vwK = (i: VwI, dtt = 0) => 2 + i.s * (dtt ? Math.exp(-(i.t + dtt)) : VW_E[i.t]!);
const vwParts = (i: VwI) => { const E = VW_E[i.t]!, k = 2 + i.s * E; return { bowl: -i.s * E * i.x * i.x, flow: 2 * k * i.x * (-i.c * i.x) }; };
const vwTruth = (i: VwI) => { const p = vwParts(i); return Number((p.bowl + p.flow).toFixed(2)); };
const VW_VIEW: Box4 = [-3.6, -4.2, 6.8, 5.6], VW_YS = 0.45;
const vwBowl = (k: number) => (x: number) => VW_YS * k * x * x;
const vdotWithTime = defineProbe<VwI, number>({
  id: 'stability.derivative-along-flow/vdot-with-time', concept: 'stability.derivative-along-flow', pattern: 'set-value', prompt: 'The bowl moves too. Set V̇ at the dot.', difficulty: 3,
  generate: (r) => { for (;;) { const i: VwI = { s: r.sign() as 1 | -1, c: r.pick([0.25, 0.5]), t: r.pick([0, 0.25, 0.5, 1]), x: r.sign() * r.pick([1, 1.5]) }; if (Math.abs(vwTruth(i)) >= 0.5 && Math.abs(vwParts(i).bowl) >= 0.45) return i; } },
  scene: (i) => { const k = vwK(i), k2 = vwK(i, 1), y = vwBowl(k)(i.x); return scene2(VW_VIEW,
    arr([-3.2, 0], [3.3, 0], 'fixed', 1.4), txt([3.3, -0.4], 'x', 14, 'fixed'), arr([0, -0.2], [0, 5.2], 'fixed', 1.4), txt([-0.45, 5.2], 'V', 14, 'fixed'),
    ...[-2, -1, 1, 2].map((u): El2 => txt([u, -0.4], n(u), 12, 'fixed')),
    ...plot(vwBowl(k), -3, 3, [-3.3, -0.1, 3.3, 5.3], 'given', 2.5), ...plot(vwBowl(k2), -3, 3, [-3.3, -0.1, 3.3, 5.3], 'given', 1.5, { dash: true }),
    txt([4.9, 0.7], 'solid: now', 12), txt([4.9, 0.2], 'dashed: 1 s later', 12),
    pt([i.x, y], 'accent', 7), pt([i.x, 0], 'given', 6), arr([i.x, 0], [i.x - Math.sign(i.x) * 0.9, 0], 'accent', 3), txt([i.x - Math.sign(i.x) * 0.5, 0.4], 'ẋ', 14, 'accent'),
    txt([4.9, 4.9], i.s > 0 ? 'V = (2 + e^(−t))x²' : 'V = (2 − e^(−t))x²', 16), txt([4.9, 4.1], `ẋ = −${n(i.c)}x`, 16, 'accent'),
    txt([4.9, 3.3], `t = ${n(i.t)},  x = ${n(i.x)}`, 15), txt([4.9, 2.5], `e^(−${n(i.t)}) ≈ ${n(VW_E[i.t]!)}`, 14, 'fixed'),
    txt([4.9, 1.4], 'V̇ = ∂V/∂t + ∂V/∂x · ẋ', 14)); },
  widget: () => ({ k: 'value', min: -10, max: 4, step: 0.1, start: 0, display: 'slider' }),
  truth: vwTruth,
  tolerance: 0.15,
  reveal: (i) => { const { bowl, flow } = vwParts(i), X = 4.4, S = 0.3, Y = -0.8;
    return [{ k: 'bar', x: X, y0: Y, h: S * bowl, w: 0.5, role: 'truth' } as El2, txt([X - 0.75, Y + (S * bowl) / 2], 'bowl', 11, 'truth'),
      { k: 'bar', x: X + 0.7, y0: Y + S * bowl, h: S * flow, w: 0.5, role: 'truth' } as El2, txt([X + 1.45, Y + S * (bowl + flow / 2)], 'flow', 11, 'truth'),
      seg([X - 0.4, Y], [X + 1.1, Y], 'fixed', 1), seg([X - 0.4, Y + S * (bowl + flow)], [X + 1.1, Y + S * (bowl + flow)], 'truth', 2),
      truthText([4.9, -3.9], `V̇ = ${n(bowl)} + (${n(flow)}) = ${n(vwTruth(i))}`, 15)]; },
  hints: (i) => { const k = vwK(i), k2 = vwK(i, 1), { bowl, flow } = vwParts(i);
    return [
      [ring([i.x, vwBowl(k)(i.x)], 0.4)],
      [seg([i.x, vwBowl(k)(i.x)], [i.x, vwBowl(k2)(i.x)], 'hint', 5), note([i.x + Math.sign(i.x) * 1.1, (vwBowl(k)(i.x) + vwBowl(k2)(i.x)) / 2], i.s > 0 ? 'bowl sinks' : 'bowl rises', 13)],
      [note([-1.3, -1.1], `∂V/∂t = ${i.s > 0 ? '−' : ''}e^(−t)x²`, 14), note([-1.3, -1.8], `∂V/∂x = 2(2 ${i.s > 0 ? '+' : '−'} e^(−t))x`, 13)],
      [note([-1.3, -2.5], `∂V/∂t ≈ ${n(bowl)}`, 14), note([-1.3, -3.2], `∂V/∂x·ẋ ≈ ${n(flow)}`, 14)],
    ]; },
  misconceptions: [
    { test: (p, i) => Math.abs(p - vwParts(i).flow) <= 0.15, hint: () => [note([1.9, -3.9], 'bowl moves too', 14)] },
    { test: (p, i) => Math.abs(p - vwParts(i).bowl) <= 0.15, hint: () => [note([1.9, -3.9], 'add the flow part', 14)] },
    { test: (p, i) => Math.abs(p + vwTruth(i)) <= 0.15, hint: () => [note([1.9, -3.9], 'check the signs', 14)] },
  ],
});

// ═════════════════════════ stability.lyapunov-direct ═════════════════════════
// V̇ ≤ 0: which path on the level-set map can happen?
type PathK = 'down' | 'out' | 'bump' | 'wave';
const rhoOf: Record<PathK, (s: number) => number> = {
  down: (s) => Math.exp(-0.09 * s),
  out: (s) => Math.exp(0.05 * s),
  bump: (s) => Math.exp(-0.09 * s) * (1 + 0.35 * Math.sin(0.5 * s)),
  wave: (s) => 0.82 + 0.18 * Math.cos(1.3 * s),
};
interface WpI { a: number; th0: number; order: PathK[] }
const WP_MINI: Box4 = [-3.8, -2.3, 3.8, 2.3];
const wpPts = (k: PathK, a: number, th0: number): V2[] => xsOf(0, 3 * PI, 90).map((s): V2 => { const r0 = rhoOf[k](s); return [a * r0 * Math.cos(th0 + s), r0 * Math.sin(th0 + s)]; });
const wpEls = (a: number, th0: number, k?: PathK, role: Role = 'given'): El2[] => [
  poly(ellipsePts([0, 0], a * 0.5, 0.5), 'fixed', 1.2), poly(ellipsePts([0, 0], a, 1), 'accent', 2, { dash: true }), pt([0, 0], 'fixed', 3),
  ...(k ? clipPts(wpPts(k, a, th0), WP_MINI, role, 2.2) : []), pt([a * Math.cos(th0), Math.sin(th0)], 'accent', 5),
];
const whichPath = defineProbe<WpI, number>({
  id: 'stability.lyapunov-direct/which-path', concept: 'stability.lyapunov-direct', pattern: 'pick-picture', prompt: 'V̇ ≤ 0. Which path can happen?', difficulty: 3,
  generate: (r) => ({ a: r.pick([1.6, 2]), th0: r.pick([0, 60, 120, 180, 240, 300]) * DEG, order: r.shuffle(['down', 'out', 'bump', 'wave'] as PathK[]) }),
  scene: (i) => scene2([-4.6, -2.6, 4.6, 2.6], ...wpEls(i.a, i.th0), txt([3.6, 2.2], 'start: V = 1', 15, 'accent'), txt([-3.6, 2.2], 'V̇ ≤ 0', 20)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => scene2(WP_MINI, ...wpEls(i.a, i.th0, k))) }),
  truth: (i) => i.order.indexOf('down'),
  reveal: (i) => [...clipPts(wpPts('down', i.a, i.th0), [-4.6, -2.6, 4.6, 2.6], 'truth', 2.5), truthText([0, -2.35], 'never climbs a level', 15)],
  hints: (i) => [
    [ring([i.a * Math.cos(i.th0), Math.sin(i.th0)], 0.4)],
    [note([-3.6, 1.4], 'V never goes up', 15)],
    [area(ellipsePts([0, 0], i.a, 1), 'hint', 0.2)],
    [note([-3.6, 0.7], 'cross levels inward', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'wave', hint: () => [note([0, 2.4], 'down then up: V rose', 14)] },
    { test: (p, i) => i.order[p] === 'bump' || i.order[p] === 'out', hint: () => [note([0, 2.4], 'it climbs above start', 14)] },
  ],
});

// Pick every (V, V̇) pair that proves stability.
const PP_POOL: { V: (x: number) => number; D: (x: number) => number; ok: boolean }[] = [
  { V: (x) => x * x, D: (x) => -x * x, ok: true },
  { V: (x) => x * x, D: () => 0, ok: true },
  { V: (x) => (x ** 4) / 2, D: (x) => -(x ** 4), ok: true },
  { V: (x) => x * x, D: (x) => -x * x + (x ** 4) / 2, ok: true },
  { V: (x) => x * x, D: (x) => x * x, ok: false },
  { V: (x) => -x * x, D: (x) => -x * x, ok: false },
  { V: (x) => x * x, D: (x) => (x ** 3) / 2, ok: false },
  { V: (x) => (x - 0.7) ** 2, D: (x) => -x * x, ok: false },
];
const PP_MINI: Box4 = [-2.6, -2.5, 2.4, 2.7];
const ppCard = (j: number): Scene2 => { const c = PP_POOL[j]!, top: Box4 = [-2.2, 0.1, 2.2, 2.65], bot: Box4 = [-2.2, -2.45, 2.2, -0.15];
  // the shaded band |x| ≤ 1 is "near 0": only there do the two tests have to pass
  const band = (y0: number, y1: number): El2[] => [area([[-1, y0], [1, y0], [1, y1], [-1, y1]], 'accent', 0.22),
    seg([-1, y0], [-1, y1], 'accent', 1, { dash: true }), seg([1, y0], [1, y1], 'accent', 1, { dash: true })];
  return scene2(PP_MINI, ...band(0.15, 2.6), ...band(-2.4, -0.2), seg([-2.1, 0.3], [2.1, 0.3], 'fixed', 1), seg([-2.1, -1.3], [2.1, -1.3], 'fixed', 1), seg([0, 0.15], [0, 2.6], 'fixed', 1), seg([0, -2.4], [0, -0.2], 'fixed', 1),
    txt([-2.35, 1.6], 'V', 14), txt([-2.35, -0.6], 'V̇', 14), ...plot((x) => 0.3 + 0.55 * c.V(x), -1.9, 1.9, top, 'given', 2.5, {}, 40), ...plot((x) => -1.3 + 0.55 * c.D(x), -1.9, 1.9, bot, 'accent', 2.5, {}, 40)); };
interface PpairI { ids: number[] }
const pickPairs = defineProbe<PpairI, number[]>({
  id: 'stability.lyapunov-direct/pick-pairs', concept: 'stability.lyapunov-direct', pattern: 'pick-picture', prompt: 'Pick every (V, V̇) pair that proves stability.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, PP_POOL.map((c) => c.ok)) }),
  scene: () => scene2([-4, -2, 4, 2], txt([0, 1.1], 'V: bowl at 0', 20), txt([0, 0.1], 'V̇ ≤ 0 near 0', 20, 'accent'), txt([0, -1.0], '⇒ stable', 20),
    area([[2.6, 0.95], [3.2, 0.95], [3.2, 1.55], [2.6, 1.55]], 'accent', 0.22), txt([2.9, 0.6], 'band: near 0', 12, 'accent')),
  widget: (i) => ({ k: 'pick', options: i.ids.map(ppCard) }),
  truth: (i) => i.ids.map((j, k) => (PP_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -1.8], 'both tests pass', 16)],
  hints: () => [
    [box([0, 1.1], 3.6, 0.7), box([0, 0.1], 3.6, 0.7)],
    [note([-2.8, -1.6], 'top: bowl?', 14)],
    [note([2.8, -1.6], 'in band: V̇ ≤ 0?', 13)],
    [note([0, 1.8], 'V̇ = 0 is allowed', 14), note([-2.8, 1.8], 'outside band: ignore', 13)],
  ],
  misconceptions: [
    { test: (p, i) => i.ids.some((j, k) => j === 1 && !p.includes(k)), hint: () => [note([0, -1.6], 'V̇ ≡ 0 still works', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 3 && !p.includes(k)), hint: () => [note([0, -1.6], 'only near 0 counts', 14)] },
    { test: (p, i) => p.some((k) => !PP_POOL[i.ids[k]!]!.ok), hint: () => [note([0, -1.6], 'one test fails there', 14)] },
  ],
});

// ẋ = −x with V(x, t) = (1 + t)x² ≥ x² (a bowl, but no cap: it steepens with t). The trap argument certifies the
// δ with (1 + t₀)δ² = ε²: start under the level ε² of today's bowl and V (so x²) stays under ε². That δ sinks as t₀
// grows; a capped (decrescent) V gives one δ for every t₀, which is what uniform stability needs.
interface DvI { eps: number; t0: number }
const DV_VIEW: Box4 = [-1.0, -1.2, 13.0, 4.4];
const dvY = (i: DvI) => (v: number) => (3 * v) / (i.eps * i.eps);
const dvDelta = (i: DvI) => i.eps / Math.sqrt(1 + i.t0);
/** Reveal inset: δ against t₀ ∈ [0, 16], at X ∈ [7.6, 12.4], height 3 = ε. */
const DV_IX = (t: number) => 7.6 + (4.8 * t) / 16, DV_IY = (d: number, eps: number) => (3 * d) / eps;
const deltaVsStart = defineProbe<DvI, number>({
  id: 'stability.lyapunov-direct/delta-vs-start', concept: 'stability.lyapunov-direct', pattern: 'set-value', prompt: 'Set the δ this V certifies at t₀.', difficulty: 3,
  generate: (r) => ({ eps: r.pick([1.5, 2, 2.4]), t0: r.pick([1, 3, 8, 15]) }),
  scene: (i) => { const Y = dvY(i), e = i.eps; return scene2(DV_VIEW,
    arr([-0.2, 0], [3.3, 0], 'fixed', 1.5), arr([0, -0.2], [0, 4.1], 'fixed', 1.5), txt([3.3, -0.45], 'x', 14, 'fixed'), txt([-0.45, 4.0], 'V', 14, 'fixed'),
    seg([0, 3], [3.2, 3], 'accent', 2, { dash: true }), txt([3.75, 3], 'level ε²', 13, 'accent'),
    seg([e, -0.15], [e, 0.15], 'accent', 2), txt([e, -0.5], 'ε', 16, 'accent'),
    ...plot((x) => Y(x * x), 0, 3.2, DV_VIEW, 'fixed', 1.8, { dash: true }), txt([Math.min(3, e + 0.35), Math.min(3.9, Y((e + 0.3) ** 2))], 'x²', 13, 'fixed'),
    ...plot((x) => Y((1 + i.t0) * x * x), 0, 3.2, [-1, -1, 3.3, 4.2], 'given', 3), txt([1.0, 3.9], `V(x, t₀)`, 14),
    txt([5.4, 3.8], 'ẋ = −x', 16), txt([5.4, 3.1], 'V = (1 + t)x²', 16), txt([5.4, 2.4], `t₀ = ${i.t0}`, 18, 'accent'), txt([5.4, 1.7], `ε = ${n(i.eps)}`, 16, 'accent'),
    txt([5.4, 1.0], 'δ this V proves', 13)); },
  widget: () => ({ k: 'value', min: 0, max: 3.2, step: 0.01, start: 0, display: 'numberline' }),
  truth: (i) => Number(dvDelta(i).toFixed(2)),
  tolerance: 0.06,
  live: (i, p) => p > 0.02 ? [seg([p, 0], [p, Math.min(4.2, dvY(i)((1 + i.t0) * p * p))], 'pred', 1.5, { dash: true }), pt([p, Math.min(4.2, dvY(i)((1 + i.t0) * p * p))], 'pred', 5)] : [],
  reveal: (i) => { const d = dvDelta(i), e = i.eps; return [
    seg([d, 0], [d, 3], 'truth', 2, { dash: true }), truthPoint([d, 3]), truthText([d, -0.95], `δ = ${n(d)}`, 14),
    arr([7.6, 0], [12.7, 0], 'fixed', 1.2), arr([7.6, 0], [7.6, 3.4], 'fixed', 1.2), txt([12.6, -0.4], 't₀', 13, 'fixed'), txt([7.25, 3], 'ε', 13, 'fixed'), txt([7.25, 3.5], 'δ', 13, 'fixed'),
    ...plot((X) => DV_IY(e / Math.sqrt(1 + ((X - 7.6) * 16) / 4.8), e), 7.6, 12.4, DV_VIEW, 'truth', 2.5),
    seg([7.6, 3], [12.4, 3], 'given', 2, { dash: true }), txt([11.2, 3.35], 'V = x²: flat', 12),
    truthPoint([DV_IX(i.t0), DV_IY(d, e)]), truthText([10.4, 1.6], 'no cap: δ sinks', 13)]; },
  hints: (i) => { const d = dvDelta(i); return [
    [ring([i.eps, 3], 0.35), note([i.eps + 0.2, 2.45], 'x² = ε² here', 12)],
    [note([1.6, -0.6], 'start under level', 13)],
    [bracket(Math.max(0, d - 0.3), d + 0.3), note([1.6, 3.5], 'bowl meets level', 13)],
    [note([5.4, 0.3], `(1 + ${i.t0})δ² = ${n(i.eps * i.eps)}`, 14)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.t0 > 0 && Math.abs(p - i.eps) < 0.08, hint: () => [note([5.4, -0.5], 'V is steeper at t₀', 14)] },
    { test: (p, i) => i.t0 > 0 && Math.abs(p - i.eps / (1 + i.t0)) < 0.06, hint: () => [note([5.4, -0.5], 'V grows like x²', 14)] },
  ],
});

// ═════════════════════════ stability.lyapunov-asymptotic ═════════════════════════
// Read the rate graph −V̇ = g(V); sketch V(t).
const RA_G: { t: string; g: (v: number) => number }[] = [
  { t: '−V̇ = V/2', g: (v) => v / 2 }, { t: '−V̇ = V', g: (v) => v }, { t: '−V̇ = V²/4', g: (v) => (v * v) / 4 }, { t: '−V̇ = √V', g: (v) => Math.sqrt(Math.max(v, 0)) },
];
interface RaI { g: number; V0: number }
const RA_S = 2, RA_T = 6, RA_VIEW: Box4 = [-9.4, -1, 13.6, 6.4];
const raTruth = (i: RaI) => every(simStates(([v]) => [-RA_G[i.g]!.g(v!)], [i.V0], RA_T, 600), 31).map((x) => Math.max(0, x[0]!));
const raPanelX = (v: number) => -8 + 1.1 * v, raPanelY = (gv: number) => 0.8 * gv;
const sketchVFall = defineProbe<RaI, number[]>({
  id: 'stability.lyapunov-asymptotic/sketch-v', concept: 'stability.lyapunov-asymptotic', pattern: 'sketch-curve', prompt: 'Sketch V(t) from this falling rate.', difficulty: 3,
  generate: (r) => ({ g: r.int(0, 3), V0: r.pick([4, 5]) }),
  scene: (i) => scene2(RA_VIEW,
    arr([-8, 0], [-1.8, 0], 'fixed', 1.4), arr([-8, 0], [-8, 5.6], 'fixed', 1.4), txt([-2, -0.45], 'V', 14, 'fixed'), txt([-7.2, 5.6], '−V̇', 14, 'fixed'),
    ...plot((X) => raPanelY(RA_G[i.g]!.g((X + 8) / 1.1)), -8, -2.2, [-8.2, -0.2, -1.6, 5.6], 'accent', 2.5), txt([-5, 5.2], RA_G[i.g]!.t, 18, 'accent'),
    ...[1, 2, 3, 4, 5].map((v) => txt([raPanelX(v), -0.4], String(v), 11, 'fixed')),
    ...tAxes(RA_S * RA_T, -0.2, 5.8, 't', 'V', intTicks(RA_T, RA_S)), ...yTicks([[1, '1'], [2, '2'], [3, '3'], [4, '4'], [5, '5']]),
    pt([0, i.V0], 'accent', 7, `V₀ = ${i.V0}`)),
  widget: () => ({ k: 'sketch', from: 0, to: RA_S * RA_T, samples: 31, yMin: 0, yMax: 5.6 }),
  truth: raTruth,
  judge: sketchJudge(raTruth, 0.45),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, raTruth(i)[k]!]), 'truth', 3), truthText([8, 4.6], 'drains toward 0', 15)],
  hints: (i) => {
    const s0 = -RA_G[i.g]!.g(i.V0) / RA_S, d = Math.hypot(1, s0);
    return [
      [ring([0, i.V0], 0.4), ring([raPanelX(i.V0), raPanelY(RA_G[i.g]!.g(i.V0))], 0.35)],
      [nudge([0.3, i.V0 + 0.3], [1.5, i.V0 + 0.3 + 1.2 * s0], 'falling')],
      [note([7, 2.4], 'slower as V shrinks', 14)],
      [seg([0, i.V0], [1.6 / d, i.V0 + (1.6 * s0) / d], 'hint', 3), note([2.4, i.V0 + 0.45], `slope −${n(RA_G[i.g]!.g(i.V0), 1)}`, 13)],
    ];
  },
  misconceptions: [
    { test: (p) => Math.min(...p) < -0.01 || p.some((y, k) => k > 0 && y > p[k - 1]! + 0.2), hint: () => [note([7, 5.4], 'V only falls, stays ≥ 0', 14)] },
    { test: (p, i) => last(p) > 0.6 * i.V0, hint: () => [note([7, 5.4], '−V̇ > 0 keeps draining', 14)] },
  ],
});

// Which V̇ sign map proves convergence? Three encodings: V̇ < 0 violet, V̇ = 0 white cut-out or a thick black line
// (labelled 0), V̇ > 0 dark grey (labelled +). The right card is either strict everywhere, or strict near 0 with a
// V̇ = 0 ring far out (local convergence is still proved), so it is not always the blank disc.
type MapK = 'strict' | 'localStrict' | 'line' | 'wedge' | 'core';
interface MpI { order: MapK[]; ang: number }
const MP_MINI: Box4 = [-3, -2.7, 3, 2.7];
const mapEls = (k: MapK, ang: number): El2[] => {
  const u: V2 = [Math.cos(ang), Math.sin(ang)], disc = circlePts([0, 0], 2.5, 48);
  const lbl = (at: V2, t: string): El2 => txt(at, t, 15, 'given');
  return [
    // fills are soft in the renderer: stacking copies makes V̇ < 0 a clear violet and V̇ > 0 a dark grey
    ...[0, 1].map((): El2 => (k === 'core' ? { k: 'polyline', pts: disc, closed: true, fill: true, role: 'accent', opacity: 1, width: 1.5, holes: [circlePts([0, 0], 0.8, 32)] } : area(disc, 'accent', 1))),
    poly(disc, 'accent', 1.5),
    ...(k === 'line' ? [seg([-2.5 * u[0], -2.5 * u[1]], [2.5 * u[0], 2.5 * u[1]], 'given', 4), lbl([1.6 * u[0] - 0.35 * u[1], 1.6 * u[1] + 0.35 * u[0]], '0')] : []),
    ...(k === 'localStrict' ? [{ k: 'circle', c: [0, 0], r: 2.05, role: 'given', width: 4 } as El2, lbl([1.65 * Math.cos(ang + 0.5), 1.65 * Math.sin(ang + 0.5)], '0')] : []),
    ...(k === 'wedge' ? [...[0, 1, 2, 3, 4].map(() => area([[0, 0], ...xsOf(ang - 0.35, ang + 0.35, 8).map((a): V2 => [2.5 * Math.cos(a), 2.5 * Math.sin(a)])], 'given', 1)), txt([2.75 * u[0], clamp(2.75 * u[1], -2.45, 2.45)], '+', 22, 'given')] : []),
    ...(k === 'core' ? [poly(circlePts([0, 0], 0.8, 32), 'given', 2), lbl([0.35, 0.3], '0')] : []),
    pt([0, 0], 'given', 4)];
};
const pickMap = defineProbe<MpI, number>({
  id: 'stability.lyapunov-asymptotic/pick-map', concept: 'stability.lyapunov-asymptotic', pattern: 'pick-picture', prompt: 'Which V̇ map proves convergence to 0?', difficulty: 3,
  generate: (r) => ({ order: r.shuffle([r.pick(['strict', 'localStrict'] as MapK[]), 'line', 'wedge', 'core']), ang: r.pick([0, 30, 60, 90, 120, 150]) * DEG }),
  scene: () => scene2([-4, -2, 4, 2],
    ...[0, 1].map(() => area([[-3.4, 0.9], [-2.8, 0.9], [-2.8, 1.5], [-3.4, 1.5]], 'accent', 1)), txt([-1.6, 1.2], 'V̇ < 0', 16),
    poly([[-3.4, -0.3], [-2.8, -0.3], [-2.8, 0.3], [-3.4, 0.3]], 'given', 1.5, { closed: true }), seg([-3.4, 0], [-2.8, 0], 'given', 4), txt([-3.1, 0.15], '0', 12), txt([-1.6, 0], 'V̇ = 0', 16),
    ...[0, 1, 2, 3, 4].map(() => area([[-3.4, -1.5], [-2.8, -1.5], [-2.8, -0.9], [-3.4, -0.9]], 'given', 1)), txt([-2.55, -1.0], '+', 16), txt([-1.6, -1.2], 'V̇ > 0', 16),
    txt([2.2, 0.4], 'V: a bowl', 18), txt([2.2, -0.5], 'near 0', 14)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => scene2(MP_MINI, ...mapEls(k, i.ang))) }),
  truth: (i) => i.order.findIndex((k) => k === 'strict' || k === 'localStrict'),
  reveal: (i) => [truthText([2.2, 1.4], i.order.includes('strict') ? 'V̇ < 0 off 0' : 'V̇ < 0 near 0', 16)],
  hints: () => [
    [ring([-3.1, 1.2], 0.5)],
    [note([2.2, 1.4], 'strictly < 0', 15)],
    [note([2.2, -1.2], 'near 0, except 0', 14)],
    [note([2.2, -1.8], 'zeros near 0 trap', 13)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'line' || i.order[p] === 'core', hint: () => [note([0, 1.9], 'V̇ = 0 near 0: may stall', 14)] },
    { test: (p, i) => i.order[p] === 'wedge', hint: () => [note([0, 1.9], 'V̇ > 0 there', 14)] },
  ],
});

// ═════════════════════════ stability.lyapunov-global ═════════════════════════
// Match each row of conditions to its conclusion. Rows 0–3 are the four rows of the table of conclusions; a fifth
// row misses one needed test (no bowl, or no V̇ condition) and buys nothing. Its ✓ count equals that of a real row,
// so counting ✓ cannot order the tiles: the learner must know which condition buys which conclusion.
const LG_COLS = ['V lpdf', 'V̇ ≤ 0', 'decrescent', '−V̇ lpdf', 'pdf, all x'];
const LG_ROWS = [[1, 1, 0, 0, 0], [1, 1, 1, 0, 0], [1, 1, 1, 1, 0], [1, 1, 1, 1, 1]];
/** Rows that miss a needed test: ✓ counts 2, 4, 3 collide with rows 0, 2, 1. */
const LG_BAD = [[1, 0, 1, 0, 0], [0, 1, 1, 1, 1], [0, 1, 1, 0, 0]];
const LG_TILES = ['stable', 'uniformly stable', 'uniform asymptotic', 'global uniform asymptotic', 'no conclusion'];
const LG_SHORT = ['S', 'US', 'UAS', 'GUAS', 'none'];
const LG_X = (j: number) => 2 + 1.9 * j;
interface LgI { rows: number[]; shown: number[]; d: number }
const lgRow = (i: LgI, c: number) => (c === 4 ? LG_BAD[i.d]! : LG_ROWS[c]!);
const lgTruth = ({ rows, shown }: LgI) => rows.map((c) => shown.indexOf(c));
const matchConclusions = defineProbe<LgI, number[]>({
  id: 'stability.lyapunov-global/match-conclusions', concept: 'stability.lyapunov-global', pattern: 'order-steps', prompt: 'Order the conclusions to match rows 1–5.', difficulty: 3,
  generate: (r) => {
    const d = r.int(0, 2);
    for (;;) { const rows = r.shuffle([0, 1, 2, 3, 4]), shown = scramble(r, 5); const t = lgTruth({ rows, shown, d }); if (t.some((x, k) => x !== k)) return { rows, shown, d }; }
  },
  scene: (i) => scene2([-1.2, -2.0, 12.6, 5.6],
    ...LG_COLS.map((c, j): El2 => txt([LG_X(j), 5.0], c, 13, 'fixed')),
    ...i.rows.flatMap((c, k): El2[] => [txt([0, 4 - k], `${k + 1}`, 18), ...lgRow(i, c).map((on, j): El2 => txt([LG_X(j), 4 - k], on ? '✓' : '·', on ? 22 : 18, on ? 'accent' : 'fixed'))]),
    seg([-0.6, 4.55], [10.4, 4.55], 'fixed', 1)),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((c) => LG_TILES[c]!) }),
  truth: lgTruth,
  reveal: ({ rows }) => rows.map((c, k): El2 => truthText([11.6, 4 - k], LG_SHORT[c]!, 15)),
  hints: (i) => {
    const kb = i.rows.indexOf(4), miss = lgRow(i, 4).findIndex((on, j) => j < 2 && !on);
    return [
      [box([5.8, 5.0], 10.4, 0.6)],
      [box([LG_X(2), 2], 1.8, 5.0), note([LG_X(2), -0.6], 'decrescent ⇒ uniform', 13)],
      [ring([LG_X(miss), 4 - kb], 0.4), note([LG_X(miss) + 1.6, 4.35 - kb], miss === 0 ? 'no bowl' : 'no V̇ test', 12)],
      [box([LG_X(3), 2], 1.8, 5.0), note([LG_X(3) + 0.3, -1.1], 'strict ⇒ asymptotic', 13), note([LG_X(4) + 0.6, -1.6], 'all x ⇒ global', 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => p[i.rows.indexOf(4)] !== i.shown.indexOf(4), hint: () => [note([2.0, -1.6], 'a test missing: nothing follows', 14)] },
    { test: (p, i) => p.every((x, k) => x === lgTruth(i)[4 - k]), hint: () => [note([2.0, -1.6], 'reversed: check row 1', 14)] },
  ],
});

// Which V's level sets are all closed (so the result is global)?
const GV: { t: string; V: (p: V2) => number; ok: boolean }[] = [
  { t: 'x² + y²/2', V: ([x, y]) => x * x + (y * y) / 2, ok: true },
  { t: 'x⁴/4 + y²', V: ([x, y]) => (x ** 4) / 4 + y * y, ok: true },
  { t: 'x²/(1+x²) + y²', V: ([x, y]) => (x * x) / (1 + x * x) + y * y, ok: false },
  { t: 'x² + y²/(1+y²)', V: ([x, y]) => x * x + (y * y) / (1 + y * y), ok: false },
  { t: 'x²/(1+x²) + y²/(1+y²)', V: ([x, y]) => (x * x) / (1 + x * x) + (y * y) / (1 + y * y), ok: false },
];
const GV_MINI: Box4 = [-4, -2.8, 4, 2.8];
const gvCard = (j: number): Scene2 => scene2(GV_MINI, seg([-4, 0], [4, 0], 'fixed', 1), seg([0, -2.8], [0, 2.8], 'fixed', 1),
  ...[0.4, 0.8, 1.2, 1.6].flatMap((c) => levelEls(GV[j]!.V, c, 9, 'given', 1.8, {}, GV_MINI)), txt([0, 2.45], `V = ${GV[j]!.t}`, 14, 'accent'));
interface GvI { order: number[] }
const closedLevels = defineProbe<GvI, number>({
  id: 'stability.lyapunov-global/closed-levels', concept: 'stability.lyapunov-global', pattern: 'pick-picture', prompt: 'Which V makes the result global?', difficulty: 3,
  generate: (r) => ({ order: r.shuffle([r.int(0, 1), 2, 3, 4]) }),
  scene: () => scene2([-4, -2, 4, 2], txt([0, 1.0], 'V > 0, −V̇ > 0 everywhere', 18), txt([0, -0.2], 'every level closed?', 16, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.order.map(gvCard) }),
  truth: (i) => i.order.findIndex((j) => GV[j]!.ok),
  reveal: () => [truthText([0, -1.3], 'all loops closed', 18)],
  hints: () => [
    [note([0, -1.3], 'check outer levels', 14)],
    [note([0, 1.8], 'open level ⇒ escape', 14)],
    [note([-2.4, -1.8], 'V must → ∞', 14)],
    [note([2.4, -1.8], 'term < 1 ⇒ capped', 14)],
  ],
  misconceptions: [{ test: (p, i) => !GV[i.order[p]!]!.ok, hint: () => [note([0, -1.9], 'its outer levels open', 14)] }],
});

// ═════════════════════════ stability.converse-lyapunov ═════════════════════════
const CV_AS: Mat[] = [[[-1, 4], [0, -1]], [[-1, 0], [4, -1]], [[-1, -4], [0, -1]], [[-1, 0], [-3.5, -1]]];
const exitArcs = (A: Mat, r: number): V2[][] => {
  const F = linF(A), out: V2[][] = []; let cur: V2[] = [];
  for (let k = 0; k <= 96; k++) { const a = (2 * PI * k) / 96, p: V2 = [r * Math.cos(a), r * Math.sin(a)], d = F(p); if (p[0] * d[0] + p[1] * d[1] > 0) cur.push(p); else { if (cur.length > 1) out.push(cur); cur = []; } }
  if (cur.length > 1) out.push(cur);
  return out;
};
type CvK = 'unstable' | 'loops' | 'nothing' | 'proved';
// Systems where the circles do work: Aᵀ + A is negative definite, so V̇ = xᵀ(Aᵀ + A)x < 0 off 0.
const CV_OK: Mat[] = [[[-1, 1], [0, -1]], [[-1, 0], [-1, -1]], [[-1, 1.5], [-1.5, -1]], [[-2, 1], [-1, -1]]];
const cvA = (i: CfI): Mat => (i.ok ? CV_OK : CV_AS)[i.A]!;
interface CfI { ok: boolean; A: number; order: CvK[] }
const cfCard = (k: CvK): Scene2 => scene2([-3, -2, 3, 2.2],
  ...(k === 'unstable' ? [0, 1, 2, 3, 4, 5].map((j): El2 => { const a = (j * PI) / 3; return arr([0.4 * Math.cos(a), 0.4 * Math.sin(a)], [1.3 * Math.cos(a), 1.3 * Math.sin(a)], 'given', 2); })
    : k === 'loops' ? [circ([0, 0], 1.1, 'given'), arr([1.1, -0.05], [1.1, 0.1], 'given', 2)]
      : k === 'nothing' ? [txt([0, 0.2], '?', 48)] : [...plot((x) => 0.5 * x * x - 1, -1.8, 1.8, [-3, -2, 3, 2.2], 'given', 2.5), txt([0, 0.9], '✓', 30)]),
  txt([0, -1.7], k === 'unstable' ? 'origin unstable' : k === 'loops' ? 'not attractive' : k === 'nothing' ? 'no conclusion' : 'stability proved', 15));
const whatFollows = defineProbe<CfI, number>({
  id: 'stability.converse-lyapunov/what-follows', concept: 'stability.converse-lyapunov', pattern: 'pick-picture', prompt: 'Test V with these circles. What follows?', difficulty: 3,
  generate: (r) => ({ ok: r.int(0, 1) === 1, A: r.int(0, 3), order: r.shuffle(['unstable', 'loops', 'nothing', 'proved'] as CvK[]) }),
  // the learner checks the crossings themselves: do the arrows cross every circle inward?
  scene: (i) => scene2([-6, -3.4, 6, 3.4], fld(linF(cvA(i)), 0.6, { role: 'given', opacity: 0.7, region: [-3.4, -3.4, 3.4, 3.4] }),
    ...[1, 2, 3].map((r) => circ([0, 0], r, 'accent', { dash: true })), txt([4.8, 2.6], 'V = x² + y²', 15, 'accent'), txt([4.8, 1.8], 'circles: V = c', 14, 'accent'),
    { k: 'matrix', at: [3.9, 0.6], rows: cvA(i), cell: 30 }, txt([3.15, 0.1], 'A =', 15), txt([4.8, -2.4], 'ẋ = A x', 18)),
  widget: (i) => ({ k: 'choice', options: i.order.map(cfCard) }),
  truth: (i) => i.order.indexOf(i.ok ? 'proved' : 'nothing'),
  reveal: (i) => (i.ok
    ? [...[1, 2, 3].map((r): El2 => circ([0, 0], r, 'truth')), truthText([-4.8, -2.8], 'all crossings inward', 15)]
    : [...exitArcs(cvA(i), 3).map((pc) => poly(pc, 'truth', 5)), truthText([-4.8, -2.8], 'only this V failed', 15)]),
  hints: (i) => {
    const arcs = exitArcs(cvA(i), 3);
    return [
      [ring([0, 0], 3.3), note([-4.8, 2.8], 'check each circle', 14)],
      [note([-4.8, 2.1], 'arrows cross in?', 14)],
      arcs.length ? [...arcs.map((pc) => poly(pc, 'hint', 5)), note([-4.8, 1.4], 'V̇ > 0 here', 14)]
        : [...[0, 1, 2, 3, 4, 5, 6, 7].map((k): El2 => { const a = (k * PI) / 4 + 0.2, d = linF(cvA(i))([3 * Math.cos(a), 3 * Math.sin(a)]), m = Math.hypot(d[0], d[1]); return nudge([3 * Math.cos(a), 3 * Math.sin(a)], [3 * Math.cos(a) + (0.8 * d[0]) / m, 3 * Math.sin(a) + (0.8 * d[1]) / m]); }), note([-4.8, 1.4], 'all point in', 14)],
      [note([-4.8, 0.7], arcs.length ? 'a test, not a verdict' : 'V̇ < 0 off 0', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => !i.ok && (i.order[p] === 'unstable' || i.order[p] === 'loops'), hint: () => [note([-4.8, -2.2], 'failing proves nothing', 14)] },
    { test: (p, i) => !i.ok && i.order[p] === 'proved', hint: () => [note([-4.8, -2.2], 'V̇ > 0 somewhere', 14)] },
    { test: (p, i) => i.ok && i.order[p] === 'nothing', hint: () => [note([-4.8, -2.2], 'every crossing is inward', 14)] },
    { test: (p, i) => i.ok && (i.order[p] === 'unstable' || i.order[p] === 'loops'), hint: () => [note([-4.8, -2.2], 'V falls along paths', 14)] },
  ],
});

// Two (three) candidate bowls for one system: which proves stability?
const lyapP = (A: Mat): Mat => { const a = A[0]![0]!, b = A[0]![1]!, c = A[1]![0]!, d = A[1]![1]!; const s = solve([[2 * a, 2 * c, 0], [b, a + d, c], [0, 2 * b, 2 * d]], [-1, 0, -1])!; return [[s[0]!, s[1]!], [s[1]!, s[2]!]]; };
const quadV = (P: Mat) => ([x, y]: V2) => P[0]![0]! * x * x + 2 * P[0]![1]! * x * y + P[1]![1]! * y * y;
const minEig = (P: Mat) => { const t = P[0]![0]! + P[1]![1]!, dt = P[0]![0]! * P[1]![1]! - P[0]![1]! ** 2; return t / 2 - Math.sqrt(Math.max(0, (t * t) / 4 - dt)); };
// Card 0 solves AᵀP + PA = −I (a true Lyapunov bowl). Card 1 is the same ellipse turned 90° (diagonal swapped),
// card 2 the plain circles: for every A in CV_AS both leak, i.e. AᵀP + PA is not negative definite.
const tbPs = (A: Mat): Mat[] => { const P = lyapP(A); return [P, [[P[1]![1]!, P[0]![1]!], [P[0]![1]!, P[0]![0]!]], [[1, 0], [0, 1]]]; };
/** Pieces of the level set pᵀPp = c where the flow ẋ = Ax crosses outward (pᵀPAp > 0). */
const quadExit = (P: Mat, A: Mat, c: number): V2[][] => {
  const F = linF(A), out: V2[][] = [];
  for (const pc of levelPieces(quadV(P), c, 12)) {
    let cur: V2[] = [];
    for (const p of pc) { const d = F(p), g: V2 = [P[0]![0]! * p[0] + P[0]![1]! * p[1], P[0]![1]! * p[0] + P[1]![1]! * p[1]]; if (g[0] * d[0] + g[1] * d[1] > 1e-9) cur.push(p); else { if (cur.length > 1) out.push(cur); cur = []; } }
    if (cur.length > 1) out.push(cur);
  }
  return out;
};
const TB_MINI: Box4 = [-3.2, -2.6, 3.2, 2.6];
const tbCard = (A: Mat, P: Mat): Scene2 => { const lm = minEig(P), V = quadV(P);
  return scene2(TB_MINI, dirFld(linF(A), 0.8, { role: 'given', opacity: 0.45, region: [-3.1, -2.5, 3.1, 2.5] }), ...[2.4, 1.6, 0.8].flatMap((rr) => levelEls(V, lm * rr * rr, 12, 'accent', 2, {}, TB_MINI)), pt([0, 0], 'given', 3)); };
interface TbI { A: number; order: number[] }
const twoBowls = defineProbe<TbI, number>({
  id: 'stability.converse-lyapunov/two-bowls', concept: 'stability.converse-lyapunov', pattern: 'pick-picture', prompt: 'Which bowl proves stability?', difficulty: 3,
  generate: (r) => ({ A: r.int(0, 3), order: r.shuffle([0, 1, 2]) }),
  scene: (i) => scene2([-6, -3.2, 6, 3.2], fld(linF(CV_AS[i.A]!), 0.6, { role: 'given', opacity: 0.7, region: [-3.2, -3.2, 3.2, 3.2] }),
    { k: 'matrix', at: [4.3, 1.6], rows: CV_AS[i.A]!, cell: 30 }, txt([3.8, 1.1], 'A =', 15), txt([4.8, -0.6], 'ẋ = A x', 18), txt([4.8, -1.6], 'bowls in cards', 14, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.order.map((j) => tbCard(CV_AS[i.A]!, tbPs(CV_AS[i.A]!)[j]!)) }),
  truth: (i) => i.order.indexOf(0),
  reveal: (i) => { const A = CV_AS[i.A]!, [P, Ps] = tbPs(A) as [Mat, Mat];
    return [...levelEls(quadV(P), minEig(P) * 4, 12, 'truth', 2.5, {}, [-6, -3.2, 6, 3.2]), truthText([-4.8, -2.8], 'all crossings inward', 15),
      ...levelEls(quadV(Ps), minEig(Ps) * 4, 12, 'fixed', 1.5, { dash: true }, [-6, -3.2, 6, 3.2]),
      ...quadExit(Ps, A, minEig(Ps) * 4).flatMap((pc) => clipPts(pc, [-6, -3.2, 6, 3.2], 'accent', 5)), txt([-4.8, -2.2], 'turned: leaks', 14, 'accent')]; },
  hints: (i) => [
    [note([-4.8, 2.8], 'check each edge', 14)],
    [note([-4.8, 2.1], 'arrows point in', 14)],
    [note([-4.8, 1.4], 'everywhere on it', 14)],
    [...exitArcs(CV_AS[i.A]!, 2.2).map((pc) => poly(pc, 'hint', 5)), note([-4.8, -2.2], 'circles leak here', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 2, hint: () => [note([-4.8, -2.8], 'circles leak outward', 14)] },
    { test: (p, i) => i.order[p] === 1, hint: () => [note([-4.8, -2.8], 'stretched the wrong way', 14)] },
  ],
});

// ═════════════════════════ stability.exponential-lyapunov ═════════════════════════
// V along several rays: read the band α₁‖x‖² ≤ V ≤ α₂‖x‖² at ‖x‖ = 1.
interface BnI { a: number; b: number }
const BN_VIEW: Box4 = [-1.4, -1.2, 6.6, 5.9];
const bnY = (v: number) => 1.3 + 0.75 * v;
const bnRays = ({ a, b }: BnI) => [0, 20, 40, 55, 70, 90].map((d) => a * Math.cos(d * DEG) ** 2 + b * Math.sin(d * DEG) ** 2);
const bandProbe = defineProbe<BnI, [number, number]>({
  id: 'stability.exponential-lyapunov/band', concept: 'stability.exponential-lyapunov', pattern: 'mark-interval', prompt: 'Mark the tightest α₁ to α₂.', difficulty: 3,
  generate: (r) => { for (;;) { const a = r.pick([0.5, 1, 1.5]), b = r.pick([2.5, 3, 3.5, 4]); if (!(a === 1.5 && b === 3)) return { a, b }; } },
  scene: (i) => scene2(BN_VIEW,
    { k: 'numberline', from: 0, to: 5, step: 0.5, role: 'fixed' }, txt([5.6, 0], 'c', 16, 'fixed'),
    arr([0, 1.3], [5.4, 1.3], 'fixed', 1.4), arr([0, 1.3], [0, 5.7], 'fixed', 1.4), txt([5.4, 0.95], '‖x‖', 13, 'fixed'), txt([-0.5, 5.6], 'V', 14, 'fixed'),
    ...[1, 2, 3, 4].flatMap((v): El2[] => [seg([-0.1, bnY(v)], [0.1, bnY(v)], 'fixed', 1.5), txt([-0.4, bnY(v)], String(v), 12, 'fixed')]),
    seg([4, 1.3], [4, 5.7], 'fixed', 1.2, { dash: true }), txt([4, 1.0], '1', 12, 'fixed'),
    ...bnRays(i).flatMap((c) => plot((X) => bnY(c * (X / 4) ** 2), 0, 5.2, [-1, 1.25, 6.6, 5.9], 'given', 1.8, {}, 30)),
    txt([2, 5.5], 'V along 6 rays', 14)),
  widget: () => ({ k: 'interval', min: 0, max: 5, step: 0.25 }),
  truth: (i) => [i.a, i.b],
  reveal: (i) => [{ k: 'interval', a: i.a, b: i.b, y: 0, role: 'truth' }, ...plot((X) => bnY(i.a * (X / 4) ** 2), 0, 5.2, BN_VIEW, 'truth', 2.5, {}, 30), ...plot((X) => bnY(i.b * (X / 4) ** 2), 0, 5.2, BN_VIEW, 'truth', 2.5, {}, 30)],
  hints: (i) => [
    [ring([4, bnY(i.a)], 0.35), ring([4, bnY(i.b)], 0.35)],
    [note([2, 4.9], 'read heights at ‖x‖ = 1', 13)],
    [bracket(Math.max(0, i.a - 0.5), Math.min(5, i.b + 0.5), -0.6)],
    [seg([4, bnY(i.a)], [0, bnY(i.a)], 'hint', 1.5, { dash: true }), mark([0, bnY(i.a)], 'lowest')],
  ],
  misconceptions: [
    { test: ([lo, hi], i) => lo < i.a - 0.2 && hi > i.b + 0.2, hint: () => [note([2, 4.3], 'valid, not tightest', 14)] },
    { test: ([lo, hi], i) => Math.abs(hi - i.b) > 0.2 && Math.abs(lo - i.a) < 0.2, hint: () => [note([2, 4.3], 'top curve sets α₂', 14)] },
  ],
});

// Which V̇ bound forces exponential decay? Each card plots the worst-case ln V(t): exponential ⇔ a straight line.
type PbE = { t: string; f: (t: number) => number };
const PB_OK: PbE[] = [
  { t: 'V̇ ≤ −‖x‖²', f: (t) => Math.exp(-t) }, { t: 'V̇ ≤ −2V', f: (t) => Math.exp(-2 * t) }, { t: 'V̇ ≤ −‖x‖² − ‖x‖⁴', f: (t) => 1 / (2 * Math.exp(t) - 1) },
];
// groups of bad bounds; one per group so no two cards share a curve
const PB_BAD: PbE[][] = [
  [{ t: 'V̇ ≤ −‖x‖³', f: (t) => 1 / (1 + t / 2) ** 2 }],
  [{ t: 'V̇ ≤ −‖x‖⁴', f: (t) => 1 / (1 + t) }, { t: 'V̇ ≤ −V²', f: (t) => 1 / (1 + t) }],
  [{ t: 'V̇ ≤ 0', f: () => 1 }],
  [{ t: 'V̇ < 0', f: (t) => (1 + t) ** -0.4 }],
];
const PB_MINI: Box4 = [-0.9, -0.5, 7, 2.3];
const pbY = (v: number) => 1.6 + 0.5 * Math.log(v);
const pbCard = (e: PbE): Scene2 => scene2(PB_MINI, arr([0, 0.1], [6.6, 0.1], 'fixed', 1.2), arr([0, 0.1], [0, 1.95], 'fixed', 1.2),
  txt([6.6, -0.2], 't', 11, 'fixed'), txt([0.55, 2.05], 'ln V', 11, 'fixed'), seg([-0.1, 1.6], [0.1, 1.6], 'fixed', 1.2), txt([-0.35, 1.6], '0', 10, 'fixed'), seg([-0.1, 0.6], [0.1, 0.6], 'fixed', 1.2), txt([-0.4, 0.6], '−2', 10, 'fixed'),
  ...plot((t) => pbY(e.f(t)), 0, 6.4, [-0.1, 0.1, 6.6, 2], 'given', 2.5, {}, 60), txt([3.8, 2.05], e.t, 14, 'accent'));
interface PbndI { cards: { ok: boolean; g: number; j: number }[] }
const pbE = (c: { ok: boolean; g: number; j: number }) => (c.ok ? PB_OK[c.j]! : PB_BAD[c.g]![c.j]!);
const pickBound = defineProbe<PbndI, number>({
  id: 'stability.exponential-lyapunov/pick-bound', concept: 'stability.exponential-lyapunov', pattern: 'pick-picture', prompt: 'Which V̇ bound gives exponential decay?', difficulty: 3,
  generate: (r) => {
    const good = { ok: true, g: -1, j: r.int(0, PB_OK.length - 1) };
    const bad = pickSome(r, [0, 1, 2, 3], 3).map((g) => ({ ok: false, g, j: r.int(0, PB_BAD[g]!.length - 1) }));
    return { cards: r.shuffle([good, ...bad]) };
  },
  scene: () => scene2([-4, -2, 4, 2], txt([0, 1.0], 'α₁‖x‖² ≤ V ≤ α₂‖x‖²', 22), txt([0, -0.2], 'so ‖x‖² ≈ V', 16, 'accent'), txt([0, -1.2], 'cards: worst ln V(t)', 14, 'fixed')),
  widget: (i) => ({ k: 'choice', options: i.cards.map((c) => pbCard(pbE(c))) }),
  truth: (i) => i.cards.findIndex((c) => c.ok),
  reveal: () => [truthText([0, -1.8], 'V̇ ≤ −cV ⇒ e^(−ct)', 18)],
  hints: () => [
    [box([0, -0.2], 3, 0.6)],
    [note([0, 1.7], 'rewrite with V', 15)],
    [note([-2.6, -1.8], 'exponential ⇔ straight', 14)],
    [note([2.6, -1.8], '‖x‖⁴ ≈ V²: bends', 14)],
  ],
  misconceptions: [
    { test: (p, i) => { const c = i.cards[p]!; return !c.ok && (c.g === 0 || c.g === 1); }, hint: () => [note([0, 1.7], 'too weak near 0', 14)] },
    { test: (p, i) => { const c = i.cards[p]!; return !c.ok && c.g === 2; }, hint: () => [note([0, 1.7], 'it may never decay', 14)] },
    { test: (p, i) => { const c = i.cards[p]!; return !c.ok && c.g === 3; }, hint: () => [note([0, 1.7], 'falls, but no rate', 14)] },
  ],
});

// The slope bound ‖∂V/∂x‖ ≤ α₄‖x‖ for a quadratic bowl: on ‖x‖ = 1 the longest gradient arrow sets α₄.
interface GcI { a: number; b: number; rot: number }
const GC_VIEW: Box4 = [-7.6, -5.6, 7.6, 5.6];
const gcGrad = ({ a, b, rot }: GcI) => (p: V2): V2 => {
  const c = Math.cos(rot), s = Math.sin(rot), u = c * p[0] + s * p[1], w = -s * p[0] + c * p[1];
  return [2 * (a * u * c - b * w * s), 2 * (a * u * s + b * w * c)];
};
const gcV = ({ a, b, rot }: GcI) => (p: V2) => { const c = Math.cos(rot), s = Math.sin(rot), u = c * p[0] + s * p[1], w = -s * p[0] + c * p[1]; return a * u * u + b * w * w; };
const gcBase = (i: GcI): V2[] => [0, 1, 2, 3, 4, 5, 6, 7].map((k): V2 => [Math.cos(i.rot + (k * PI) / 4), Math.sin(i.rot + (k * PI) / 4)]);
const gcTip = (i: GcI, p: V2): V2 => { const g = gcGrad(i)(p); return [p[0] + g[0], p[1] + g[1]]; };
const gcLen = (i: GcI, p: V2) => Math.hypot(...gcGrad(i)(p));
const gradientCone = defineProbe<GcI, number>({
  id: 'stability.exponential-lyapunov/gradient-cone', concept: 'stability.exponential-lyapunov', pattern: 'set-value', prompt: 'Set the smallest α₄ bounding every slope arrow.', difficulty: 3,
  generate: (r) => { const [a, b] = pickSome(r, [0.5, 0.75, 1, 1.25, 1.5, 1.75, 2], 2) as [number, number]; return { a, b, rot: r.pick([0, 30, 60, 90, 120, 150]) * DEG }; },
  scene: (i) => scene2(GC_VIEW, { k: 'grid', step: 1, role: 'fixed', opacity: 0.4, labels: 1 },
    ...[0.5, 2].flatMap((c) => levelEls(gcV(i), c, 8, 'fixed', 1.2, { dash: true }, GC_VIEW)),
    circ([0, 0], 1, 'accent', { dash: true }), txt([0.95, -1.1], '‖x‖ = 1', 12, 'accent'),
    ...gcBase(i).flatMap((p): El2[] => [pt(p, 'given', 4), arr(p, gcTip(i, p), 'given', 2.2)]),
    txt([-5, 5], '‖∂V/∂x‖ ≤ α₄‖x‖', 16, 'accent'), txt([-5, 4.3], 'arrows: ∂V/∂x', 13), txt([5, 5], 'dashed: V levels', 12, 'fixed')),
  widget: () => ({ k: 'value', min: 0, max: 5, step: 0.1, start: 0, display: 'slider' }),
  truth: (i) => 2 * Math.max(i.a, i.b),
  tolerance: 0.15,
  // a bar across each arrow's line at length α₄ from its base: every arrow must end before its bar
  live: (i, p) => gcBase(i).flatMap((q): El2[] => { const g = gcGrad(i)(q), m = Math.hypot(...g), u: V2 = [g[0] / m, g[1] / m], c: V2 = [q[0] + p * u[0], q[1] + p * u[1]];
    return [seg([c[0] - 0.35 * u[1], c[1] + 0.35 * u[0]], [c[0] + 0.35 * u[1], c[1] - 0.35 * u[0]], 'fixed', 3), seg(q, c, 'fixed', 1, { dash: true })]; }),
  reveal: (i) => { const ps = gcBase(i), q = ps.reduce((m, x) => (gcLen(i, x) > gcLen(i, m) ? x : m), ps[0]!);
    return [arr(q, gcTip(i, q), 'truth', 3.5), circ(q, 2 * Math.max(i.a, i.b), 'truth', { dash: true }), truthText([5, -5], `α₄ = 2·${n(Math.max(i.a, i.b))} = ${n(2 * Math.max(i.a, i.b))}`, 16)]; },
  hints: (i) => { const ps = gcBase(i), q = ps.reduce((m, x) => (gcLen(i, x) > gcLen(i, m) ? x : m), ps[0]!), L = gcLen(i, q), T = gcTip(i, q);
    return [
      [box([-5, 5], 4.2, 0.7)],
      [ring(T, 0.45), note([5, 4.3], 'longest arrow counts', 13)],
      [note([5, -4.3], `between ${n(Math.max(0, Math.floor(L) - 0.5))} and ${n(Math.floor(L) + 1.5)}`, 14)],
      [seg(q, T, 'hint', 5, { opacity: 0.6 }), note([5, -5], `tip (${n(T[0], 1)}, ${n(T[1], 1)})`, 13)],
    ]; },
  misconceptions: [
    { test: (p, i) => Math.abs(p - Math.max(i.a, i.b)) <= 0.15, hint: () => [note([-5, -5], 'measure the arrow itself', 14)] },
    { test: (p, i) => Math.abs(p - 2 * Math.min(i.a, i.b)) <= 0.15, hint: () => [note([-5, -5], 'the longest one counts', 14)] },
  ],
});

// ═════════════════════════ stability.rate-bounds ═════════════════════════
interface SrI { a1: number; a2: number; a3: number }
const SR_COMBOS: [number, number][] = [[1, 1], [1, 2], [1, 3], [2, 1], [2, 2], [2, 3], [2, 4], [4, 2], [4, 4], [4, 6]];
const SR_VIEW: Box4 = [-1, -1, 12.6, 5.6];
const setRate = defineProbe<SrI, number>({
  id: 'stability.rate-bounds/set-rate', concept: 'stability.rate-bounds', pattern: 'set-value', prompt: 'Set the guaranteed decay rate α.', difficulty: 3,
  generate: (r) => { const [a2, a3] = r.pick(SR_COMBOS); return { a1: r.pick([0.5, 1].filter((x) => x <= a2)), a2, a3 }; },
  scene: (i) => scene2(SR_VIEW, arr([0, 0], [5.4, 0], 'fixed', 1.4), arr([0, 0], [0, 5.3], 'fixed', 1.4), txt([5.4, -0.4], '‖x‖', 13, 'fixed'), txt([-0.45, 5.2], 'V', 14, 'fixed'),
    ...plot((X) => (i.a1 * (X / 2.5) ** 2) * 1.2, 0, 5, SR_VIEW, 'given', 2), ...plot((X) => (i.a2 * (X / 2.5) ** 2) * 1.2, 0, 5, SR_VIEW, 'given', 2),
    txt([4.6, Math.min(5.2, i.a2 * 4 * 1.2 * 0.92) - 0.1], 'α₂‖x‖²', 13), txt([5.4, Math.min(4.6, i.a1 * 4 * 1.2) + 0.3], 'α₁‖x‖²', 13),
    txt([9, 4.4], `α₁ = ${n(i.a1)},  α₂ = ${n(i.a2)}`, 20), txt([9, 3.2], `V̇ ≤ −${n(i.a3)}‖x‖²`, 20, 'accent'), txt([9, 1.8], '‖x(t)‖ ≤ m e^(−αt)‖x₀‖', 16)),
  widget: () => ({ k: 'value', min: 0, max: 2, step: 0.05, start: 0, display: 'slider' }),
  truth: (i) => i.a3 / (2 * i.a2),
  reveal: (i) => [truthText([9, 0.6], `α = ${n(i.a3)} / (2·${n(i.a2)}) = ${n(i.a3 / (2 * i.a2))}`, 18)],
  hints: (i) => [
    [box([9, 3.2], 3.6, 0.8), box([9, 4.4], 4.2, 0.8)],
    [note([9, 0.6], `V̇ ≤ −(${n(i.a3)}/${n(i.a2)}) V`, 15)],
    [note([9, -0.4], '‖x‖ ~ √V: half', 15)],
    [note([2.5, 5.2], `V rate ${n(i.a3 / i.a2)}`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - i.a3 / i.a2) < 0.03 && i.a3 / i.a2 <= 2, hint: () => [note([2.6, 4.4], 'that is V’s rate', 14)] },
    { test: (p, i) => i.a1 !== i.a2 && Math.abs(p - i.a3 / (2 * i.a1)) < 0.03, hint: () => [note([2.6, 4.4], 'use α₂, not α₁', 14)] },
  ],
});

// Make the bowl more lopsided: sketch the new envelope.
interface LoI { a3: number; a2: number }
const LO_S = 2, LO_T = 6, LO_X0 = 1.5, LO_VIEW: Box4 = [-1.6, -1, 13.6, 5.4];
const loEnv = (a2: number, a3: number) => (X: number) => Math.sqrt(a2) * LO_X0 * Math.exp((-a3 / (2 * a2)) * (X / LO_S));
const loTruth = (i: LoI) => xsOf(0, LO_S * LO_T, 31).map(loEnv(i.a2, i.a3));
const lopsided = defineProbe<LoI, number[]>({
  id: 'stability.rate-bounds/lopsided-envelope', concept: 'stability.rate-bounds', pattern: 'sketch-curve', prompt: 'α₂ grows. Sketch the new envelope.', difficulty: 3,
  generate: (r) => ({ a3: r.pick([2, 3]), a2: r.pick([2.25, 4]) }),
  scene: (i) => scene2(LO_VIEW, ...tAxes(LO_S * LO_T, -0.2, 4.8, 't', '‖x‖', intTicks(LO_T, LO_S)), ...yTicks([[1, '1'], [2, '2'], [3, '3'], [4, '4']]),
    ...plot(loEnv(1, i.a3), 0, 12, LO_VIEW, 'given', 2, { dash: true }), txt([3.4, 0.75], 'old: α₂ = 1', 13),
    pt([0, LO_X0], 'given', 6, '‖x₀‖'), txt([8.4, 4.5], `α₁ = 1,  α₃ = ${n(i.a3)}`, 18), txt([8.4, 3.6], `α₂: 1 → ${n(i.a2)}`, 18, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: LO_S * LO_T, samples: 31, yMin: 0, yMax: 4.6 }),
  truth: loTruth,
  judge: sketchJudge(loTruth, 0.3),
  reveal: (i) => [...plot(loEnv(i.a2, i.a3), 0, 12, LO_VIEW, 'truth', 3), truthText([8.4, 2.6], `m = ${n(Math.sqrt(i.a2))}, α = ${n(i.a3 / (2 * i.a2))}`, 15)],
  hints: (i) => [
    [ring([0, LO_X0], 0.35)],
    [nudge([0.4, LO_X0], [0.4, LO_X0 * Math.sqrt(i.a2) - 0.1], 'higher start'), note([8.4, 2.6], 'and slower decay', 14)],
    [seg([0, LO_X0 * Math.sqrt(i.a2) - 0.4], [0, LO_X0 * Math.sqrt(i.a2) + 0.4], 'hint', 7, { opacity: 0.6 })],
    [note([8.4, 1.8], `m = √(α₂/α₁) = ${n(Math.sqrt(i.a2))}`, 14)],
  ],
  misconceptions: [
    { test: (p) => Math.abs(p[0]! - LO_X0) < 0.3, hint: (i) => [note([8.4, 1.0], `start at ${n(Math.sqrt(i.a2))}·‖x₀‖`, 14)] },
    { test: (p, i) => p[15]! < loEnv(1, i.a3)(6) + 0.2, hint: () => [note([8.4, 1.0], 'decay slows, not speeds', 14)] },
  ],
});

// ═════════════════════════ stability.linearization-remainder ═════════════════════════
const RM: { t: string; f: (x: number) => number }[] = [
  { t: 'f = sin x', f: Math.sin }, { t: 'f = x + x²/4', f: (x) => x + (x * x) / 4 }, { t: 'f = x + 1 − cos x', f: (x) => x + 1 - Math.cos(x) }, { t: 'f = x − x³/8', f: (x) => x - (x ** 3) / 8 },
];
interface RmI { f: number }
const RM_XS = 3, RM_YS = 1.5, RM_VIEW: Box4 = [-7, -3.6, 7, 3.8];
const rmTruth = ({ f }: RmI) => xsOf(-2, 2, 25).map((x) => RM_YS * (RM[f]!.f(x) - x));
const sketchRemainder = defineProbe<RmI, number[]>({
  id: 'stability.linearization-remainder/sketch-remainder', concept: 'stability.linearization-remainder', pattern: 'sketch-curve', prompt: 'Sketch the leftover f(x) − A x.', difficulty: 2,
  generate: (r) => ({ f: r.int(0, 3) }),
  scene: ({ f }) => scene2(RM_VIEW, arr([-6.6, 0], [6.8, 0], 'fixed', 1.4), arr([0, -3.4], [0, 3.6], 'fixed', 1.4), txt([6.8, -0.4], 'x', 14, 'fixed'),
    ...[-2, -1, 1, 2].map((x): El2 => txt([RM_XS * x, -0.4], n(x), 12, 'fixed')),
    ...plot((X) => RM_YS * RM[f]!.f(X / RM_XS), -6.6, 6.6, RM_VIEW, 'given', 2.5), ...plot((X) => (RM_YS * X) / RM_XS, -6.6, 6.6, RM_VIEW, 'accent', 2, { dash: true }),
    txt([-4.4, 3.2], RM[f]!.t, 20), txt([-4.4, 2.4], 'A x = x', 16, 'accent')),
  widget: () => ({ k: 'sketch', from: -6, to: 6, samples: 25, yMin: -3, yMax: 3 }),
  truth: rmTruth,
  judge: sketchJudge(rmTruth, 0.3),
  reveal: (i) => [poly(xsOf(-6, 6, 25).map((X, k): V2 => [X, rmTruth(i)[k]!]), 'truth', 3), truthText([4.2, -2.8], 'flat at 0', 15)],
  hints: (i) => [
    [ring([0, 0], 0.5), note([1.4, 0.6], 'gap = 0 here', 13)],
    [note([4.4, 3.2], 'curve minus line', 15)],
    [...[-2, -1, 1, 2].map((x) => seg([RM_XS * x, (RM_YS * x)], [RM_XS * x, RM_YS * RM[i.f]!.f(x)], 'hint', 4))],
    [mark([6, RM_YS * (RM[i.f]!.f(2) - 2)], 'at x = 2'), mark([-6, RM_YS * (RM[i.f]!.f(-2) + 2)], 'at −2')],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, xsOf(-2, 2, 25).map((x) => RM_YS * RM[i.f]!.f(x))) < 0.35, hint: () => [note([4.4, 2.4], 'subtract the line', 14)] },
    { test: (p) => Math.abs(p[12]!) > 0.4, hint: () => [note([4.4, 2.4], 'leftover is 0 at 0', 14)] },
  ],
});

// Zoom in at 0: which linear field remains?
const ZM_JS: Mat[] = [[[1, 1], [0, -1]], [[-1, 2], [0, -1]], [[2, 0], [1, -1]], [[0.5, 2], [-1, -1]]];
const zmOpts = (J: Mat): Mat[] => [J, [[-J[0]![0]!, -J[0]![1]!], [-J[1]![0]!, -J[1]![1]!]], [[J[0]![0]!, J[1]![0]!], [J[0]![1]!, J[1]![1]!]], [[J[0]![0]!, -J[0]![1]!], [-J[1]![0]!, J[1]![1]!]]];
const zmF = (J: Mat): F2 => ([x, y]) => { const l = linF(J)([x, y]); return [l[0] + 0.5 * y * y - 0.4 * x * x, l[1] + 0.6 * x * y + 0.3 * x * x]; };
interface ZmI { J: number; order: number[] }
const ZM_C: V2 = [-4.2, 0], ZM_C2: V2 = [4.2, 0], ZM_BOX: Box4 = [1.6, -2.4, 6.8, 2.4];
/** A linear field drawn around `c` inside box `b`: arrows with shafts. */
const zmLin = (A: Mat, c: V2, b: Box4, role: Role): El2 => fld((p) => linF(A)([p[0] - c[0], p[1] - c[1]]), 0.8, { role, scale: 0.15, region: b });
const zmCard = (A: Mat): Scene2 => scene2(MINI, seg([-3, 0], [3, 0], 'fixed', 1), seg([0, -3], [0, 3], 'fixed', 1),
  fld(linF(A), 1.2, { role: 'fixed', scale: 0.4 }), ...([[2.2, 1.0], [-1.0, 2.2]] as V2[]).flatMap((s0) => trajEls(linF(A), s0, 4, MINI, 'given', 2.2, 80, 0.3)));
const zoomLinear = defineProbe<ZmI, number>({
  id: 'stability.linearization-remainder/zoom-linear', concept: 'stability.linearization-remainder', pattern: 'pick-picture', prompt: 'Zoom in at 0. Which field remains?', difficulty: 3,
  generate: (r) => ({ J: r.int(0, 3), order: r.shuffle([0, 1, 2, 3]) }),
  scene: (i) => scene2([-8, -3.8, 8, 3.8], fld((p) => zmF(ZM_JS[i.J]!)([p[0] - ZM_C[0], p[1] - ZM_C[1]]), 0.6, { role: 'given', opacity: 0.8, region: [-7.2, -3, -1.2, 3] }),
    // a denser look right around 0 (still the full nonlinear field)
    fld((p) => zmF(ZM_JS[i.J]!)([p[0] - ZM_C[0], p[1] - ZM_C[1]]), 0.4, { role: 'accent', scale: 0.12, region: [ZM_C[0] - 1.1, -1.1, ZM_C[0] + 1.1, 1.1] }),
    pt(ZM_C, 'accent', 5), circ(ZM_C, 1.2, 'accent', { dash: true }), txt([4.2, 3.45], 'ẋ = A x + (x², xy terms)', 15), txt([-4.2, 3.45], 'zoom in at 0', 16, 'accent'),
    poly([[ZM_BOX[0], ZM_BOX[1]], [ZM_BOX[2], ZM_BOX[1]], [ZM_BOX[2], ZM_BOX[3]], [ZM_BOX[0], ZM_BOX[3]]], 'fixed', 1, { closed: true, dash: true })),
  widget: (i) => ({ k: 'choice', options: i.order.map((j) => zmCard(zmOpts(ZM_JS[i.J]!)[j]!)) }),
  truth: (i) => i.order.indexOf(0),
  reveal: (i) => [zmLin(ZM_JS[i.J]!, ZM_C2, ZM_BOX, 'truth'), { k: 'matrix', at: [-0.5, -1.6], rows: ZM_JS[i.J]!, cell: 26, role: 'truth' }, truthText([0.1, -0.4], 'A =', 15)],
  hints: (i) => [
    [ring(ZM_C, 1.3)],
    [note([4.2, -2.75], 'near 0: x² ≪ x', 15)],
    [note([-4.2, -3.45], 'match arrow directions', 14)],
    [fld((p) => { const sc = 0.05, q = zmF(ZM_JS[i.J]!)([(p[0] - ZM_C2[0]) * sc, (p[1] - ZM_C2[1]) * sc]); return [q[0] / sc, q[1] / sc]; }, 0.8, { role: 'hint', scale: 0.15, region: ZM_BOX }), note([4.2, 2.75], '×20 zoom', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 1, hint: () => [note([4.2, -3.45], 'arrows point the other way', 14)] },
    { test: (p, i) => i.order[p] === 2 || i.order[p] === 3, hint: () => [note([4.2, -3.45], 'check the off-diagonal', 14)] },
  ],
});

// Uniform in time: the leftover f₁(x, t) must shrink faster than ‖x‖ with ONE bound for every t. Each card plots the
// ratio |f₁|/|x| against |x| ∈ (0, 1] at t = 0, 1, 5, 20 (bolder = later), clipped at 2.
const UR_POOL: { t: string; f: (x: number, t: number) => number; ok: boolean }[] = [
  { t: 'f₁ = x²', f: (x) => x * x, ok: true },
  { t: 'f₁ = x² sin t', f: (x, t) => x * x * Math.sin(t), ok: true },
  { t: 'f₁ = x²/(1+t)', f: (x, t) => (x * x) / (1 + t), ok: true },
  { t: 'f₁ = t x²', f: (x, t) => t * x * x, ok: false },
  { t: 'f₁ = x² e^t', f: (x, t) => x * x * Math.exp(t), ok: false },
  { t: 'f₁ = x sin t', f: (x, t) => x * Math.sin(t), ok: false },
];
const UR_TS = [0, 1, 5, 20];
const UR_MINI: Box4 = [-0.4, -0.4, 2.4, 2.75];
/** Card geometry: |x| ∈ [0, 1] → X ∈ [0, 2]; ratio y ∈ [0, 2] → Y = y. */
const urEls = (f: (x: number, t: number) => number, label: string | null): El2[] => [
  arr([0, 0], [2.25, 0], 'fixed', 1), arr([0, 0], [0, 2.2], 'fixed', 1), txt([2.15, -0.25], '|x|', 11, 'fixed'),
  ...UR_TS.flatMap((t, k) => plot((X) => Math.min(2.05, Math.abs(f(X / 2, t)) / Math.max(1e-9, X / 2)), 0.01, 2, [-0.1, -0.1, 2.3, 2.1], 'given', 1.2 + 0.6 * k, { opacity: 0.35 + 0.2 * k }, 40)),
  ...(label ? [txt([1.1, 2.5], label, 13, 'accent')] : []),
  pt([0, 0], 'given', 3),
];
const UR_EX = (x: number, t: number) => x * x * x * (1 + Math.exp(-t));
const UR_VIEW: Box4 = [-2.6, -0.8, 6.6, 2.9];
interface UrI { ids: number[] }
const uniformRatio = defineProbe<UrI, number[]>({
  id: 'stability.linearization-remainder/uniform-ratio', concept: 'stability.linearization-remainder', pattern: 'pick-picture', prompt: 'Pick every leftover that shrinks uniformly in t.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, UR_POOL.map((d) => d.ok)) }),
  scene: () => scene2(UR_VIEW, ...urEls(UR_EX, 'f₁ = x³(1 + e^(−t))'),
    txt([-1.4, 1.9], '|f₁| / |x|', 15), txt([-1.4, 1.2], 'up: ratio', 12, 'fixed'),
    txt([4.6, 2.3], 't = 0, 1, 5, 20', 14, 'fixed'), txt([4.6, 1.7], 'bold = later t', 13, 'fixed'), txt([4.6, 1.0], 'clipped at 2', 12, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => scene2(UR_MINI, ...urEls(UR_POOL[j]!.f, UR_POOL[j]!.t))) }),
  truth: (i) => i.ids.map((j, k) => (UR_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [...plot((X) => 2 * (X / 2) ** 2, 0, 2, UR_VIEW, 'truth', 2.5, { dash: true }), truthText([4.6, 0.3], 'one bound → 0', 14)],
  hints: () => [
    [ring([0, 0], 0.35), note([1.0, -0.5], '|x| → 0', 13)],
    [note([4.6, -0.3], 'same bound, every t?', 13)],
    [...plot((X) => 2 * (X / 2) ** 2, 0, 2, UR_VIEW, 'hint', 2.5, { dash: true }), note([3.0, 0.6], 'one curve above', 12)],
    [note([4.6, -0.3 - 0.6], 'steepens with t: no', 13)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => i.ids[k] === 3 || i.ids[k] === 4), hint: () => [note([-1.2, 0.4], 'steeper each t: not uniform', 13)] },
    { test: (p, i) => p.some((k) => i.ids[k] === 5), hint: () => [note([-1.2, 0.4], 'ratio never reaches 0', 13)] },
    { test: (p, i) => i.ids.some((j, k) => (j === 1 || j === 2) && !p.includes(k)), hint: () => [note([-1.2, -0.3], 'one curve bounds every t', 13)] },
  ],
});

// ═════════════════════════ stability.indirect-method ═════════════════════════
const EB: Record<Kind, { re: number; im: number }[][]> = {
  sink: [[{ re: -1, im: 0 }, { re: -2.5, im: 0 }], [{ re: -0.5, im: 0 }, { re: -2, im: 0 }]],
  spiralIn: [[{ re: -0.5, im: 1.5 }, { re: -0.5, im: -1.5 }], [{ re: -1, im: 2 }, { re: -1, im: -2 }]],
  saddle: [[{ re: 1, im: 0 }, { re: -2, im: 0 }], [{ re: 2, im: 0 }, { re: -0.5, im: 0 }]],
  spiralOut: [[{ re: 0.5, im: 2 }, { re: 0.5, im: -2 }], [{ re: 1, im: 1.5 }, { re: 1, im: -1.5 }]],
  source: [[{ re: 1, im: 0 }, { re: 2, im: 0 }], [{ re: 0.5, im: 0 }, { re: 1.5, im: 0 }]],
  center: [[{ re: 0, im: 1 }, { re: 0, im: -1 }]],
};
const EB_KINDS: Kind[] = ['sink', 'spiralIn', 'saddle', 'spiralOut', 'source'];
interface EbI { k: Kind; v: number; order: Kind[] }
const eigBehavior = defineProbe<EbI, number>({
  id: 'stability.indirect-method/eig-behavior', concept: 'stability.indirect-method', pattern: 'pick-picture', prompt: 'Which local picture fits these eigenvalues?', difficulty: 2,
  generate: (r) => { const k = r.pick(EB_KINDS); return { k, v: r.int(0, 1), order: r.shuffle([k, ...pickSome(r, EB_KINDS.filter((x) => x !== k), 3)]) }; },
  scene: (i) => scene2([-5, -3, 5, 3], { k: 'grid', step: 1, role: 'fixed', opacity: 0.5, labels: 1 }, txt([4.6, -0.4], 'Re', 13, 'fixed'), txt([0.5, 2.7], 'Im', 13, 'fixed'),
    ...EB[i.k][i.v]!.map((e) => pt([e.re, e.im], 'accent', 8)), txt([-3.2, 2.4], 'eig of ∂f/∂x', 16, 'accent'), txt([3.2, 2.4], 'cards: nonlinear f', 14, 'fixed')),
  // the cards are the NONLINEAR systems J x + 0.3(y², −x²) near 0: their local picture follows the eigenvalues of J
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => kindCard(k, 0, [], 0.3)) }),
  truth: (i) => i.order.indexOf(i.k),
  reveal: (i) => [truthText([-3.2, -2.4], ({ sink: 'node in', spiralIn: 'spiral in', saddle: 'saddle', spiralOut: 'spiral out', source: 'node out', center: 'loops' } as Record<Kind, string>)[i.k], 18)],
  hints: (i) => {
    const es = EB[i.k][i.v]!;
    return [
      es.map((e) => ring([e.re, e.im], 0.4)),
      [area([[-5, -3], [0, -3], [0, 3], [-5, 3]], 'hint', 0.12), note([-2.5, -1.4], 'Re < 0: shrinks', 14)],
      [note([2.5, -1.4], es[0]!.im !== 0 ? 'complex: spins' : 'real: no spin', 14)],
      [note([2.5, -2.2], es.every((e) => e.re < 0) ? 'all Re < 0' : es.every((e) => e.re > 0) ? 'all Re > 0' : 'signs differ', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => (i.order[p] === 'spiralIn' || i.order[p] === 'spiralOut') !== (i.k === 'spiralIn' || i.k === 'spiralOut'), hint: () => [note([0, -2.6], 'spin ⇔ complex pair', 14)] },
    { test: (p, i) => ['sink', 'spiralIn'].includes(i.order[p]!) !== ['sink', 'spiralIn'].includes(i.k), hint: () => [note([0, -2.6], 'read the Re signs', 14)] },
  ],
});

// The nonlinear pendulum θ̈ = −w² sin θ − bθ̇ near its hanging rest: predict θ(t) from the linearization J.
interface LsI { w2: number; b: number; th0: number }
const LS_S = 2, LS_T = 6, LS_Y = 4, LS_VIEW: Box4 = [-1.6, -2.6, 13.6, 2.8];
const lsMemo = new Map<string, number[]>();
const lsSim = ({ w2, b, th0 }: LsI, lin: boolean) => { const key = `${w2},${b},${th0},${lin}`, hit = lsMemo.get(key); if (hit) return hit;
  const out = every(simStates(([x, v]) => [v!, -w2 * (lin ? x! : Math.sin(x!)) - b * v!], [th0, 0], LS_T, 600), 31).map((s) => LS_Y * s[0]!); lsMemo.set(key, out); return out; };
const lsTruth = (i: LsI) => lsSim(i, false);
const lsWd = (i: LsI) => Math.sqrt(i.w2 - (i.b * i.b) / 4);
/** RMS close AND swings through 0: the first undershoot must reach a quarter of its true depth. */
const lsJudge = (p: number[], i: LsI) => {
  const e = rms(p, lsTruth(i)), y0 = LS_Y * i.th0, dip = Math.min(...p.map((y) => y * Math.sign(y0)));
  return { ok: e <= 0.4 && dip <= -0.25 * Math.abs(y0) * Math.exp((-i.b * PI) / (2 * lsWd(i))), err: e };
};
const eigTxt = (w2: number, b: number) => `λ = −${n(b / 2)} ± ${n(Math.sqrt(w2 - (b * b) / 4), 1)}i`;
const linearSketch = defineProbe<LsI, number[]>({
  id: 'stability.indirect-method/linear-sketch', concept: 'stability.indirect-method', pattern: 'sketch-curve', prompt: 'Small nudge: sketch θ(t) from J.', difficulty: 3,
  generate: (r) => ({ w2: r.pick([4, 9]), b: r.pick([0.4, 0.8]), th0: r.sign() * r.pick([0.3, 0.4]) }),
  scene: (i) => scene2(LS_VIEW, ...tAxes(LS_S * LS_T, -2.2, 2.4, 't', 'θ', intTicks(LS_T, LS_S)), ...yTicks([[1.2, '0.3'], [-1.2, '−0.3']]),
    txt([2.6, 2.55], `θ̈ = −${n(i.w2)} sin θ − ${n(i.b)}θ̇`, 15),
    { k: 'matrix', at: [7.4, 2.55], rows: [[0, 1], [-i.w2, -i.b]], cell: 26 }, txt([6.4, 2.1], 'J =', 15), txt([11.2, 2.1], eigTxt(i.w2, i.b), 15, 'accent'),
    pt([0, LS_Y * i.th0], 'accent', 7)),
  widget: () => ({ k: 'sketch', from: 0, to: LS_S * LS_T, samples: 31, yMin: -2, yMax: 2 }),
  truth: lsTruth,
  judge: lsJudge,
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, lsTruth(i)[k]!]), 'truth', 3),
    poly(xsOf(0, 12, 31).map((X, k): V2 => [X, lsSim(i, true)[k]!]), 'fixed', 2, { dash: true }), truthText([9.6, -2.3], 'dashed: linear model', 13)],
  hints: (i) => {
    const w = lsWd(i), y0 = LS_Y * i.th0, env = (X: number) => Math.abs(y0) * Math.exp((-i.b / 2) * (X / LS_S));
    return [
      [ring([0, y0], 0.4), box([11.2, 2.1], 3.8, 0.6)],
      [note([10.6, -2.3], 'Re λ < 0: decays', 14), note([4.4, -2.3], 'Im λ: it swings', 14)],
      [...plot(env, 0, 12, LS_VIEW, 'hint', 2, { dash: true }), ...plot((X) => -env(X), 0, 12, LS_VIEW, 'hint', 2, { dash: true })],
      [mark([(PI / w) * LS_S, -y0 * Math.exp((-i.b / 2) * (PI / w))], 'half period')],
    ];
  },
  misconceptions: [
    { test: (p, i) => Math.max(...p.slice(22).map(Math.abs)) > 0.95 * Math.abs(LS_Y * i.th0), hint: () => [note([6, -2.3], 'Re λ < 0: shrinks', 14)] },
    { test: (p, i) => Math.min(...p.map((y) => y * Math.sign(i.th0))) > -0.25 * Math.abs(LS_Y * i.th0) * Math.exp((-i.b * PI) / (2 * lsWd(i))), hint: () => [note([6, -2.3], 'Im λ ≠ 0: swings', 14)] },
  ],
});

// Far from the rest the linear model stops working: which curve is the real pendulum from a big start?
type LoK = 'real' | 'linear' | 'fast' | 'over';
interface LoclI { th0: number; order: LoK[] }
const LC_W2 = 4, LC_B = 0.3, LC_T = 8, LC_MINI: Box4 = [-0.6, -3.8, 9, 9.2];
const lcCurve = (k: LoK, th0: number): V2[] => {
  const F = k === 'linear' ? (x: number) => x : k === 'fast' ? (x: number) => 1.6 * x : (x: number) => Math.sin(x);
  const v0 = k === 'over' ? 1.6 : 0;
  return simStates(([x, v]) => [v!, -LC_W2 * F(x!) - LC_B * v!], [th0, v0], LC_T, 800).filter((_, j) => j % 8 === 0).map((s, j): V2 => [(j / 100) * LC_T, Math.max(-3.6, Math.min(9, s[0]!))]);
};
const lcCard = (k: LoK, th0: number): Scene2 => scene2(LC_MINI, arr([0, 0], [8.7, 0], 'fixed', 1.2), arr([0, -3.4], [0, 9], 'fixed', 1.2),
  seg([0, PI], [8.4, PI], 'fixed', 1, { dash: true }), seg([0, -PI], [8.4, -PI], 'fixed', 1, { dash: true }), txt([-0.3, PI], 'π', 11, 'fixed'),
  seg([0, 2 * PI], [8.4, 2 * PI], 'fixed', 1, { dash: true, opacity: 0.5 }), txt([-0.35, 2 * PI], '2π', 11, 'fixed'), txt([8.7, -0.35], 't', 11, 'fixed'),
  poly(lcCurve(k, th0), 'given', 2.5));
const localOnly = defineProbe<LoclI, number>({
  id: 'stability.indirect-method/local-only', concept: 'stability.indirect-method', pattern: 'pick-picture', prompt: 'Released far from rest: which curve is real?', difficulty: 3,
  generate: (r) => ({ th0: r.pick([2.6, 2.9]), order: r.shuffle(['real', 'linear', 'fast', 'over'] as LoK[]) }),
  scene: (i) => scene2([-4.6, -2.6, 4.6, 2.6], ...pendIcon([-3, 0.9], i.th0, 1.1), txt([-3, -0.6], `θ₀ = ${n(i.th0)}`, 15, 'accent'),
    txt([1.4, 2.1], 'θ̈ = −4 sin θ − 0.3θ̇', 15), txt([1.4, 1.3], 'linear: θ̈ = −4θ − 0.3θ̇', 13, 'fixed'), txt([1.4, 0.5], 'λ = −0.15 ± 2i', 14, 'accent'),
    txt([1.4, -0.5], 'released at rest', 13)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => lcCard(k, i.th0)) }),
  truth: (i) => i.order.indexOf('real'),
  reveal: () => [truthText([1.4, -1.4], 'slow near top', 15), truthText([1.4, -2.1], 'linear: near 0 only', 14)],
  hints: (i) => [
    [ring([-3, 0.9 - 1.1 * Math.cos(i.th0)], 0.5), note([-3, -1.3], 'far from 0', 14)],
    [note([1.4, -1.3], `sin ${n(i.th0)} ≈ ${n(Math.sin(i.th0))}, not ${n(i.th0)}`, 14)],
    [note([1.4, -1.9], 'weak pull ⇒ slow', 14)],
    [note([1.4, -2.4], 'cannot flip over', 13)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'linear', hint: () => [note([-2.4, -2.2], 'linear holds near 0', 14)] },
    { test: (p, i) => i.order[p] === 'fast', hint: () => [note([-2.4, -2.2], 'sin θ < θ: weaker', 14)] },
    { test: (p, i) => i.order[p] === 'over', hint: () => [note([-2.4, -2.2], 'at rest: cannot go over', 14)] },
  ],
});

// Which rests of a nonlinear system are locally asymptotically stable? Decide each with its Jacobian.
// ẋ = y, ẏ = −sin(x − s) − b y + c: a shifted, pushed, damped pendulum.
interface NvI { b: number; c: number; s: number; order: number[] }
const nvF = ({ b, c, s }: NvI): F2 => ([x, y]) => [y, -Math.sin(x - s) - b * y + c];
/** Rests on y = 0 where sin(x − s) = c, inside the view. */
const nvRests = ({ c, s }: { c: number; s: number }) => { const a = Math.asin(c);
  return [-2, -1, 0, 1].flatMap((k) => [s + a + 2 * PI * k, s + PI - a + 2 * PI * k]).filter((x) => x > -5.2 && x < 5.2).sort((u, v) => u - v); };
const nvJ = (x: number, i: NvI): Mat => [[0, 1], [-Math.cos(x - i.s), -i.b]];
const nvOk = (x: number, i: NvI) => eig2(nvJ(x, i)).every((e) => e.re < 0);
const nvSTxt = (s: number) => (s === 0 ? 'sin x' : s === PI ? 'sin(x − π)' : s > 0 ? `sin(x − ${n(s)})` : `sin(x + ${n(-s)})`);
const NV_VIEW: Box4 = [-5.6, -3.4, 5.6, 3.4], NV_MINI: Box4 = [-1.4, -1.1, 1.4, 1.1];
const nonlinearVerdict = defineProbe<NvI, number[]>({
  id: 'stability.indirect-method/nonlinear-verdict', concept: 'stability.indirect-method', pattern: 'pick-picture', prompt: 'Pick every rest that is locally asymptotically stable.', difficulty: 3,
  generate: (r) => { const b = r.pick([0.3, 0.6]), c = r.pick([0, 0.3, 0.5]), s = r.pick([0, 1.5, -1.5, PI]), m = nvRests({ c, s }).length; return { b, c, s, order: r.shuffle(Array.from({ length: m }, (_, k) => k)) }; },
  scene: (i) => { const rs = nvRests(i); return scene2(NV_VIEW, ...axes2(NV_VIEW, 'x', 'y'), fld(nvF(i), 0.6, { role: 'given', opacity: 0.55, scale: 0.35 }),
    ...i.order.map((j, k): El2 => pt([rs[j]!, 0], 'accent', 7, 'ABCD'[k])),
    txt([-2.2, 3.05], `ẏ = −${nvSTxt(i.s)} − ${n(i.b)}y + ${n(i.c)}`, 15), txt([-4.6, 3.05], 'ẋ = y,', 15),
    txt([3.3, -3.05], `J₂₁ = −${nvSTxt(i.s).replace('sin', 'cos').replace('x', 'x*')}`, 13, 'fixed')); },
  widget: (i) => { const rs = nvRests(i); return { k: 'pick', options: i.order.map((j) => { const x = rs[j]!; return scene2(NV_MINI,
    seg([-1.35, 0], [1.35, 0], 'fixed', 1), dirFld((p) => nvF(i)([x + p[0], p[1]]), 0.36, { role: 'given', opacity: 0.6, region: [-1.3, -1, 1.3, 1] }), pt([0, 0], 'accent', 5)); }) }; },
  truth: (i) => { const rs = nvRests(i); return i.order.map((j, k) => (nvOk(rs[j]!, i) ? k : -1)).filter((k) => k >= 0); },
  reveal: (i) => nvRests(i).flatMap((x): El2[] => (nvOk(x, i)
    ? [truthPoint([x, 0]), ...clipPts(flowPath(nvF(i), [x + 0.5, 0.3], 14, 300), NV_VIEW, 'truth', 2)]
    : [truthText([x, -0.6], 'saddle', 12)])),
  hints: (i) => { const rs = nvRests(i), ok = rs.filter((x) => nvOk(x, i));
    return [
      rs.map((x) => ring([x, 0], 0.4)),
      rs.map((x) => note([x, 1.0], `J₂₁ = ${n(-Math.cos(x - i.s), 2)}`, 12)),
      [note([0, -2.3], 'J₂₁ < 0 ⇒ Re λ < 0', 14)],
      [...ok.flatMap((x) => clipPts(flowPath(nvF(i), [x + 0.25, 0], 12, 240), NV_VIEW, 'hint', 2)),
        ...ok.flatMap((x) => clipPts(flowPath(nvF(i), [x + 2.6, 0], 12, 240), NV_VIEW, 'hint', 1.5, { dash: true })), note([0, -2.9], 'only locally', 13)],
    ]; },
  misconceptions: [
    { test: (p, i) => { const rs = nvRests(i); return p.some((k) => !nvOk(rs[i.order[k]!]!, i)); }, hint: () => [note([0, 2.4], 'J₂₁ > 0: a saddle', 14)] },
    { test: (p, i) => { const rs = nvRests(i); return i.order.some((j, k) => nvOk(rs[j]!, i) && !p.includes(k)); }, hint: () => [note([0, 2.4], 'all Re λ < 0 there', 14)] },
  ],
});

// ═════════════════════════ stability.region-of-attraction ═════════════════════════
// Damped pendulum starting with speed ω₀: which starting angles settle at the hanging rest?
interface PbsI { b: number; w0: number }
const pbsMemo = new Map<string, [number, number]>();
const pbsTruth = ({ b, w0 }: PbsI): [number, number] => {
  const key = `${b},${w0}`, hit = pbsMemo.get(key); if (hit) return hit;
  const ins: number[] = [];
  for (let k = -60; k <= 60; k++) { const xs = simStates(([t, w]) => [w!, -Math.sin(t!) - b * w!], [k / 10, w0], 40, 800); if (Math.round(last(xs)[0]! / (2 * PI)) === 0) ins.push(k / 10); }
  const out: [number, number] = [Math.min(...ins), Math.max(...ins)]; pbsMemo.set(key, out); return out;
};
const pbsF = ({ b, w0 }: PbsI): F2 => ([x, y]) => [y + w0, -Math.sin(x) - b * (y + w0)];
const pendBasin = defineProbe<PbsI, [number, number]>({
  id: 'stability.region-of-attraction/pendulum-basin', concept: 'stability.region-of-attraction', pattern: 'mark-interval', prompt: 'Which starts on this line settle at 0?', difficulty: 4,
  generate: (r) => ({ b: r.pick([0.3, 0.5]), w0: r.sign() * r.pick([1, 1.5, 2]) }),
  scene: (i) => scene2([-6.8, -3 - i.w0, 6.8, 3 - i.w0], fld(pbsF(i), 0.6, { opacity: 0.55 }),
    seg([-6.6, -i.w0], [6.6, -i.w0], 'fixed', 1.5), txt([6.3, -i.w0 + 0.35], 'ω = 0', 13, 'fixed'),
    ...[-2, -1, 0, 1, 2].map((k) => pt([k * PI, -i.w0], k === 0 ? 'accent' : 'given', k === 0 ? 7 : 5)), txt([0, -i.w0 + (i.w0 > 0 ? -0.5 : 0.5)], 'hanging', 14, 'accent'),
    seg([-6.6, 0], [6.6, 0], 'accent', 2, { dash: true }), txt([-5.4, i.w0 > 0 ? 0.4 : -0.4], `ω₀ = ${n(i.w0)}`, 15, 'accent'),
    ...[-2, -1, 1, 2].map((k): El2 => txt([k * PI, -i.w0 - (i.w0 > 0 ? 0.45 : -0.45)], `${k > 0 ? '' : '−'}${Math.abs(k) === 1 ? '' : 2}π`, 12, 'fixed')),
    txt([-4.6, 2.6 - i.w0], 'θ̈ = −sin θ − b θ̇', 15)),
  widget: () => ({ k: 'interval', min: -6, max: 6, step: 0.1 }),
  truth: pbsTruth,
  tolerance: 0.25,
  reveal: (i) => { const [lo, hi] = pbsTruth(i); return [{ k: 'interval', a: lo, b: hi, y: 0, role: 'truth' }, truthText([(lo + hi) / 2, 0.5 * Math.sign(-i.w0) + 0.0], 'settles at 0', 14)]; },
  hints: (i) => {
    const [lo, hi] = pbsTruth(i), box4: Box4 = [-6.8, -3 - i.w0, 6.8, 3 - i.w0];
    const tr = (th: number) => clipPts(flowPath(pbsF(i), [th, 0], 14, 280), box4, 'hint', 2);
    return [
      [ring([0, -i.w0], 0.5)],
      [nudge([-1, 0.5 * Math.sign(i.w0)], [1, 0.5 * Math.sign(i.w0)]), note([2.6, 0.9 * Math.sign(i.w0)], i.w0 > 0 ? 'moving right' : 'moving left', 13)],
      [bracket(Math.max(-6, lo - 0.7), Math.min(6, hi + 0.7), 0)],
      [...tr((lo + hi) / 2), ...tr(i.w0 > 0 ? Math.min(6, hi + 0.6) : Math.max(-6, lo - 0.6))],
    ];
  },
  misconceptions: [
    { test: ([lo, hi]) => Math.abs(lo + PI) < 0.35 && Math.abs(hi - PI) < 0.35, hint: () => [note([0, 2.4], 'speed shifts the basin', 14)] },
    { test: ([lo, hi], i) => { const [a, b] = pbsTruth(i); return Math.abs(lo + b) < 0.3 && Math.abs(hi + a) < 0.3; }, hint: () => [note([0, 2.4], 'mirror image: wrong way', 14)] },
  ],
});

// The largest circle V = c that fits inside a rectangular basin.
interface LlI { a: number; b: number }
const llF = ({ a, b }: LlI): F2 => ([x, y]) => [-x * (1 - (x * x) / (a * a)), -y * (1 - (y * y) / (b * b))];
const largestLevel = defineProbe<LlI, number>({
  id: 'stability.region-of-attraction/largest-level', concept: 'stability.region-of-attraction', pattern: 'set-value', prompt: 'Drag the largest circle inside the basin.', difficulty: 3,
  generate: (r) => { const big = r.pick([3, 3.5]), small = r.pick([1.5, 2, 2.5]); return r() < 0.7 ? { a: big, b: small } : { a: small, b: big }; },
  scene: (i) => scene2([-6, -4.2, 6, 4.2], fld(llF(i), 0.6, { opacity: 0.6, scale: 0.5 }),
    area([[-i.a, -i.b], [i.a, -i.b], [i.a, i.b], [-i.a, i.b]], 'accent', 0.15), poly([[-i.a, -i.b], [i.a, -i.b], [i.a, i.b], [-i.a, i.b]], 'accent', 2, { closed: true }),
    txt([i.a - 0.6, i.b + 0.35], 'basin', 14, 'accent'), seg([-5.8, 0], [5.8, 0], 'fixed', 1), seg([0, -4], [0, 4], 'fixed', 1),
    ...[1, 2, 3].map((x): El2 => txt([x, -0.35], String(x), 12, 'fixed')), txt([-4.4, 3.8], 'V = x² + y²', 18)),
  widget: () => ({ k: 'value', min: 0, max: 4, step: 0.1, start: 4, display: 'numberline' }),
  truth: (i) => Math.min(i.a, i.b),
  tolerance: 0.1,
  reveal: (i) => [circ([0, 0], Math.min(i.a, i.b), 'truth'), truthText([-4.4, -3.6], `V ≤ ${n(Math.min(i.a, i.b) ** 2)}`, 18)],
  hints: (i) => {
    const m = Math.min(i.a, i.b);
    return [
      [ring(i.a < i.b ? [i.a, 0] : [0, i.b], 0.45)],
      [note([-4.4, -2.8], 'equal radius everywhere', 14)],
      [bracket(Math.max(0, m - 0.6), Math.min(4, m + 0.6), -0.7)],
      [circ([0, 0], m - 0.5, 'hint'), note([-4.4, -3.5], 'nearest wall decides', 14)],
    ];
  },
  misconceptions: [{ test: (p, i) => Math.abs(p - Math.max(i.a, i.b)) < 0.15, hint: () => [note([4.4, -3.6], 'it pokes out', 14)] }],
});

// ═════════════════════════ stability.oscillator-poles ═════════════════════════
const OP_CASES: { K: number; B: [number, number] }[] = [{ K: 5, B: [2, 4] }, { K: 10, B: [2, 6] }, { K: 13, B: [4, 6] }, { K: 25, B: [6, 8] }, { K: 17, B: [2, 8] }];
const poleOf = (K: number, B: number): V2 => [-B / 2, Math.sqrt(Math.max(0, K - (B * B) / 4))];
interface OpI { c: number }
const OP_VIEW: Box4 = [-6, -5.6, 3.5, 5.6];
const polesMove = defineProbe<OpI, V2>({
  id: 'stability.oscillator-poles/poles-move', concept: 'stability.oscillator-poles', pattern: 'place-point', prompt: 'B rises. Where does the top pole go?', difficulty: 3,
  generate: (r) => ({ c: r.int(0, OP_CASES.length - 1) }),
  scene: ({ c }) => { const C = OP_CASES[c]!, p = poleOf(C.K, C.B[0]); return scene2(OP_VIEW, { k: 'grid', step: 1, role: 'fixed', opacity: 0.5, labels: 1 },
    txt([3.25, 0.35], 'Re', 13, 'fixed'), txt([0.5, 5.3], 'Im', 13, 'fixed'),
    pt(p, 'given', 7), pt([p[0], -p[1]], 'given', 7), txt([p[0] + 0.5, p[1] + 0.35], `B = ${C.B[0]}`, 13),
    txt([2.2, 4.3], `M = 1, K = ${C.K}`, 16), txt([2.2, 3.6], `B: ${C.B[0]} → ${C.B[1]}`, 18, 'accent')); },
  widget: () => ({ k: 'point', start: [1, 1], snap: 0.5 }),
  truth: ({ c }) => poleOf(OP_CASES[c]!.K, OP_CASES[c]!.B[1]),
  judge: (q, { c }) => { const p = poleOf(OP_CASES[c]!.K, OP_CASES[c]!.B[1]), e = Math.min(Math.hypot(q[0] - p[0], q[1] - p[1]), Math.hypot(q[0] - p[0], q[1] + p[1])); return { ok: e <= 0.3, err: e }; },
  reveal: ({ c }) => { const p = poleOf(OP_CASES[c]!.K, OP_CASES[c]!.B[1]); return [truthPoint(p, `B = ${OP_CASES[c]!.B[1]}`), truthPoint([p[0], -p[1]])]; },
  hints: ({ c }) => { const C = OP_CASES[c]!, p = poleOf(C.K, C.B[0]), R = Math.sqrt(C.K); return [
    [ring(p, 0.45), ring([p[0], -p[1]], 0.45)],
    [nudge([p[0], p[1] + 0.6], [p[0] - 1, p[1] + 0.6], 'Re = −B/2')],
    [{ k: 'arc', c: [0, 0], r: R, a0: PI / 2, a1: 3 * PI / 2, role: 'hint' }, note([-R * 0.7 - 0.6, R * 0.7 + 0.3], `|λ| = √${C.K}`, 13)],
    [seg([-C.B[1] / 2, -5.4], [-C.B[1] / 2, 5.4], 'hint', 2, { dash: true })],
  ]; },
  misconceptions: [
    { test: (q, { c }) => q[0] > poleOf(OP_CASES[c]!.K, OP_CASES[c]!.B[0])[0] + 0.2, hint: () => [note([1.6, -4.3], 'more B: further left', 14)] },
    { test: (q, { c }) => { const C = OP_CASES[c]!, p = poleOf(C.K, C.B[0]); return Math.abs(Math.abs(q[1]) - p[1]) < 0.3 && Math.abs(q[0] + C.B[1] / 2) < 0.3; }, hint: () => [note([1.6, -4.3], '|λ| stays √(K/M)', 14)] },
  ],
});

// Given M, B, K: sketch q(t) from a released start.
const OQ: { M: number; B: number; K: number }[] = [{ M: 1, B: 0.6, K: 4 }, { M: 1, B: 4, K: 4 }, { M: 1, B: 6, K: 4 }, { M: 1, B: 1, K: 9 }, { M: 2, B: 1, K: 8 }];
interface OqI { c: number; q0: number }
const OQ_S = 2, OQ_T = 6, OQ_VIEW: Box4 = [-1.6, -2.8, 13.6, 3];
const oqTruth = ({ c, q0 }: OqI) => { const { M, B, K } = OQ[c]!; return every(simStates(([q, v]) => [v!, (-B * v! - K * q!) / M], [q0, 0], OQ_T, 600), 31).map((s) => s[0]!); };
const sketchQ = defineProbe<OqI, number[]>({
  id: 'stability.oscillator-poles/sketch-q', concept: 'stability.oscillator-poles', pattern: 'sketch-curve', prompt: 'Released at rest: sketch q(t).', difficulty: 3,
  generate: (r) => ({ c: r.int(0, OQ.length - 1), q0: r.sign() * r.pick([1.5, 2]) }),
  scene: (i) => { const { M, B, K } = OQ[i.c]!; return scene2(OQ_VIEW, ...tAxes(OQ_S * OQ_T, -2.4, 2.6, 't', 'q', intTicks(OQ_T, OQ_S)), ...yTicks([[1, '1'], [2, '2'], [-1, '−1'], [-2, '−2']]),
    txt([8.4, 2.5], `${M === 1 ? '' : M}q̈ + ${B}q̇ + ${K}q = 0`, 18), pt([0, i.q0], 'accent', 7)); },
  widget: () => ({ k: 'sketch', from: 0, to: OQ_S * OQ_T, samples: 31, yMin: -2.4, yMax: 2.4 }),
  truth: oqTruth,
  // close in RMS AND the right shape: under-damped must swing through 0 (a quarter of the first dip), over-damped must not
  judge: (p, i) => {
    const { M, B, K } = OQ[i.c]!, e = rms(p, oqTruth(i)), dip = Math.min(...p.map((y) => y * Math.sign(i.q0)));
    const shape = B * B < 4 * K * M ? dip <= -0.25 * Math.abs(i.q0) * Math.exp((-(B / (2 * M)) * PI) / Math.sqrt(K / M - (B * B) / (4 * M * M))) : dip >= -0.2;
    return { ok: e <= 0.4 && shape, err: e };
  },
  reveal: (i) => { const { M, B, K } = OQ[i.c]!, d = B * B - 4 * K * M; return [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, oqTruth(i)[k]!]), 'truth', 3), truthText([8.4, -2.2], d < 0 ? 'decaying swings' : d === 0 ? 'fastest, no swing' : 'slow creep in', 15)]; },
  hints: (i) => { const { M, B, K } = OQ[i.c]!, d = B * B - 4 * K * M; return [
    [ring([0, i.q0], 0.4), box([8.4, 2.5], 5, 0.7)],
    [note([8.4, 1.7], d < 0 ? 'B² < 4KM: swings' : 'B² ≥ 4KM: no swing', 14)],
    [seg([12, -0.4], [12, 0.4], 'hint', 6, { opacity: 0.6 }), note([10.8, 0.8], 'ends at 0', 13)],
    [mark([OQ_S, oqTruth(i)[5]!], 't = 1')],
  ]; },
  misconceptions: [
    { test: (p, i) => Math.abs(last(p)) > 0.6 * Math.abs(i.q0), hint: () => [note([8.4, -1.6], 'B > 0 drains it', 14)] },
    { test: (p, i) => { const { M, B, K } = OQ[i.c]!; return B * B >= 4 * K * M && p.some((y) => y * i.q0 < -0.3); }, hint: () => [note([8.4, -1.6], 'too damped to swing', 14)] },
  ],
});

// Set B so the two poles just meet on the real axis.
const CB: [number, number][] = [[1, 1], [4, 1], [1, 4], [9, 1], [4, 4], [16, 1], [25, 1], [9, 4]];
interface CbI { K: number; M: number }
const criticalB = defineProbe<CbI, number>({
  id: 'stability.oscillator-poles/critical-b', concept: 'stability.oscillator-poles', pattern: 'set-value', prompt: 'Set B so the poles just meet.', difficulty: 3,
  generate: (r) => { const [K, M] = r.pick(CB); return { K, M }; },
  scene: ({ K, M }) => { const R = Math.sqrt(K / M), p: V2 = [-1 / (2 * M), Math.sqrt(Math.max(0, K / M - 1 / (4 * M * M)))], s = 2.6 / Math.max(R, 1);
    return scene2([-5, -3.2, 5, 3.2], seg([-4.6, 0], [2, 0], 'fixed', 1.4), seg([0, -3], [0, 3], 'fixed', 1.4), txt([1.8, -0.35], 'Re', 13, 'fixed'), txt([0.4, 2.9], 'Im', 13, 'fixed'),
      pt([p[0] * s, p[1] * s], 'given', 7), pt([p[0] * s, -p[1] * s], 'given', 7), txt([p[0] * s + 0.9, p[1] * s], 'B = 1', 13),
      txt([3.6, 1.6], `M = ${M}`, 18), txt([3.6, 0.8], `K = ${K}`, 18), txt([3.6, -0.6], 'B = ?', 20, 'accent')); },
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ K, M }) => 2 * Math.sqrt(K * M),
  reveal: ({ K, M }) => [truthText([3.6, -1.6], `B = 2√(KM) = ${n(2 * Math.sqrt(K * M))}`, 16)],
  hints: ({ K, M }) => [
    [ring([0, 0], 2.8)],
    [note([-2.6, -2.6], 'poles slide left', 13)],
    [note([3.6, -2.3], `between ${n(Math.max(0, 2 * Math.sqrt(K * M) - 2))} and ${n(2 * Math.sqrt(K * M) + 2)}`, 14)],
    [note([3.6, -2.9], 'meet: B² = 4KM', 14)],
  ],
  misconceptions: [
    { test: (p, { K, M }) => Math.abs(p - Math.sqrt(K * M)) < 0.3, hint: () => [note([-2.6, 2.6], 'B² = 4KM, not KM', 14)] },
    { test: (p, { K, M }) => K !== M && Math.abs(p - 2 * Math.sqrt(K / M)) < 0.3, hint: () => [note([-2.6, 2.6], 'K times M', 14)] },
  ],
});

// ═════════════════════════ stability.energy-lyapunov ═════════════════════════
interface GzI { K: number; B: number; qm: number }
const gzF = ({ K, B }: GzI): F2 => ([q, v]) => [v, -K * q - B * v];
const GZ_VIEW: Box4 = [-4.6, -3.9, 4.6, 3.9];
const grazePoint = defineProbe<GzI, V2>({
  id: 'stability.energy-lyapunov/graze-point', concept: 'stability.energy-lyapunov', pattern: 'place-point', prompt: 'Where does the flow graze this ellipse?', difficulty: 3,
  generate: (r) => { for (;;) { const K = r.pick([0.5, 1, 2]), qm = r.pick([1.5, 2, 2.5]); if (Math.sqrt(K) * qm <= 3.5) return { K, B: r.pick([0.3, 0.6]), qm }; } },
  scene: (i) => scene2(GZ_VIEW, fld(gzF(i), 0.6, { opacity: 0.6 }), ...axes2(GZ_VIEW, 'q', 'q̇'),
    ...[1, 2, 3].filter((m) => Math.abs(m - i.qm) > 0.3).map((m) => poly(ellipsePts([0, 0], m, Math.sqrt(i.K) * m), 'fixed', 1.2)),
    poly(ellipsePts([0, 0], i.qm, Math.sqrt(i.K) * i.qm), 'accent', 2.5), txt([-3, 3.5], 'V = ½q̇² + ½Kq²', 15), txt([2.8, 3.5], `V̇ = −${n(i.B)}q̇²`, 15, 'accent'), txt([2.8, -3.5], `K = ${n(i.K)}`, 15)),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  truth: (i) => [i.qm, 0],
  judge: (p, i) => { const e = Math.min(Math.hypot(p[0] - i.qm, p[1]), Math.hypot(p[0] + i.qm, p[1])); return { ok: e <= 0.25, err: e }; },
  reveal: (i) => [truthPoint([i.qm, 0], 'V̇ = 0'), truthPoint([-i.qm, 0], 'V̇ = 0')],
  hints: (i) => [
    [box([2.8, 3.5], 2.6, 0.6)],
    [note([-3, 2.8], 'graze ⇔ V̇ = 0', 14)],
    [seg([-4.4, 0], [4.4, 0], 'hint', 3, { opacity: 0.7 }), note([-3.4, 0.4], 'q̇ = 0 line', 13)],
    [arr([0, Math.sqrt(i.K) * i.qm], [0.6, Math.sqrt(i.K) * i.qm - 0.6 * i.B], 'hint', 2.5, 'crosses in')],
  ],
  misconceptions: [{ test: (p, i) => Math.abs(p[0]) < 0.4 && Math.abs(Math.abs(p[1]) - Math.sqrt(i.K) * i.qm) < 0.4, hint: () => [note([-3, -3.5], 'there V̇ is most negative', 13)] }],
});

// V(t) along a damped trajectory: flat moments when q̇ = 0.
interface EvI { B: number; q0: number }
const EV_K = 4, EV_S = 2, EV_T = 6, EV_VIEW: Box4 = [-1.6, -1, 13.6, 9.6];
const evStates = ({ B, q0 }: EvI) => simStates(([q, v]) => [v!, -EV_K * q! - B * v!], [q0, 0], EV_T, 600);
const evTruth = (i: EvI) => every(evStates(i), 31).map((s) => 0.5 * s[1]! ** 2 + 0.5 * EV_K * s[0]! ** 2);
/** The smooth decay with no pauses (the misconception): 2q₀²e^(−Bt). */
const evSmooth = (i: EvI) => xsOf(0, EV_T, 31).map((t) => 2 * i.q0 ** 2 * Math.exp(-i.B * t));
/** q̇ = 0 (V flat) at t = kπ/ω_d. */
const evWd = (i: EvI) => Math.sqrt(EV_K - (i.B * i.B) / 4);
const evFlats = (i: EvI) => [1, 2, 3, 4, 5].map((k) => (k * PI) / evWd(i)).filter((t) => t < EV_T);
const sketchEnergy = defineProbe<EvI, number[]>({
  id: 'stability.energy-lyapunov/sketch-energy', concept: 'stability.energy-lyapunov', pattern: 'sketch-curve', prompt: 'Sketch the energy V(t) along the motion.', difficulty: 3,
  generate: (r) => ({ B: r.pick([1, 1.2]), q0: r.pick([1.6, 2]) }),
  scene: (i) => scene2(EV_VIEW, ...tAxes(EV_S * EV_T, -0.2, 9, 't', 'V', intTicks(EV_T, EV_S)), ...yTicks([[2, '2'], [4, '4'], [6, '6'], [8, '8']]),
    txt([8.6, 8.6], `q̈ = −4q − ${n(i.B)}q̇`, 18), txt([8.6, 7.7], 'V̇ = −B q̇²', 16, 'accent'), pt([0, 2 * i.q0 * i.q0], 'accent', 7, 'V₀')),
  widget: () => ({ k: 'sketch', from: 0, to: EV_S * EV_T, samples: 31, yMin: 0, yMax: 8.6 }),
  truth: evTruth,
  // closer to the staircase than to the smooth exponential: the pauses must be drawn
  judge: (p, i) => { const e = rms(p, evTruth(i)); return { ok: e <= 0.5 && e < rms(p, evSmooth(i)), err: e }; },
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, evTruth(i)[k]!]), 'truth', 3), truthText([8.6, 6.6], 'flat-spotted steps', 14),
    ...evFlats(i).map((t): El2 => seg([t * EV_S, 0], [t * EV_S, 8.6], 'fixed', 1.2, { dash: true }))],
  hints: (i) => [
    [ring([0, 2 * i.q0 * i.q0], 0.45), box([8.6, 7.7], 3, 0.6)],
    [note([8.6, 5.8], 'never rises', 14)],
    [...evFlats(i).map((t) => seg([t * EV_S, 0], [t * EV_S, 8.6], 'hint', 1.5, { dash: true })), note([6, 5.0], 'q̇ = 0 here: flat', 13)],
    [mark([(PI / evWd(i)) * EV_S, 0.5 * EV_K * evStates(i)[Math.round((PI / evWd(i) / EV_T) * 600)]![0]! ** 2], 'flat')],
  ],
  misconceptions: [
    { test: (p) => p.some((y, k) => k > 0 && y > p[k - 1]! + 0.4), hint: () => [note([6, 4.2], 'V̇ ≤ 0: no rises', 14)] },
    { test: (p, i) => rms(p, evSmooth(i)) <= rms(p, evTruth(i)), hint: () => [note([6, 4.2], 'it pauses when q̇ = 0', 14)] },
  ],
});

// ═════════════════════════ stability.skewed-lyapunov ═════════════════════════
const SK_C: { B: number; K: number }[] = [{ B: 1, K: 1 }, { B: 2, K: 1 }, { B: 1, K: 4 }, { B: 0.5, K: 1 }, { B: 0.5, K: 4 }];
const skMax = ({ B, K }: { B: number; K: number }) => 0.98 * Math.min((4 * B * K) / (4 * K + B * B), Math.sqrt(K));
const skV = (K: number, e: number) => ([q, v]: V2) => 0.5 * v * v + 0.5 * K * q * q + e * q * v;
const skF = (B: number, K: number): F2 => ([q, v]) => [v, -K * q - B * v];
interface SeI { c: number }
const SE_VIEW: Box4 = [-5.4, -3.6, 5.4, 3.6];
const setEps = defineProbe<SeI, number>({
  id: 'stability.skewed-lyapunov/set-eps', concept: 'stability.skewed-lyapunov', pattern: 'set-value', prompt: 'Set ε so V falls strictly everywhere.', difficulty: 4,
  generate: (r) => ({ c: r.int(0, SK_C.length - 1) }),
  scene: ({ c }) => { const { B, K } = SK_C[c]!; return scene2(SE_VIEW, fld(skF(B, K), 0.6, { opacity: 0.55 }), ...axes2([-3.4, -3.4, 3.4, 3.4], 'q', 'q̇'),
    ...[1, 2, 3].map((m) => poly(ellipsePts([0, 0], m / Math.sqrt(K), m), 'given', 1.5)), pt([3 / Math.sqrt(K), 0], 'accent', 6), pt([-3 / Math.sqrt(K), 0], 'accent', 6),
    txt([4.2, 3.1], `q̈ = −${n(K)}q − ${n(B)}q̇`, 15), txt([4.2, 2.2], 'V = E + ε q q̇', 16, 'accent'), txt([4.2, -2.6], 'ε = 0 shown', 14)); },
  widget: () => ({ k: 'value', min: 0, max: 2.5, step: 0.05, start: 0, display: 'slider' }),
  truth: ({ c }) => Math.round(skMax(SK_C[c]!) / 2 / 0.05) * 0.05,
  judge: (p, { c }) => { const m = skMax(SK_C[c]!), e = p <= 0.03 ? 0.03 - p + 1e-3 : p >= m - 0.02 ? p - (m - 0.02) + 1e-3 : 0; return { ok: e === 0, err: e }; },
  reveal: ({ c }) => { const { K } = SK_C[c]!, e = Math.round(skMax(SK_C[c]!) / 2 / 0.05) * 0.05; return [...[1, 2].flatMap((m) => levelEls(skV(K, e), m * m * 0.5, 8, 'truth', 2.5)), truthText([4.2, -1.6], `0 < ε < ${n(skMax(SK_C[c]!), 2)}`, 15)]; },
  hints: ({ c }) => { const { K } = SK_C[c]!; return [
    [ring([3 / Math.sqrt(K), 0], 0.4), ring([-3 / Math.sqrt(K), 0], 0.4), note([4.2, 1.3], 'ε = 0 grazes here', 13)],
    [note([4.2, 0.5], 'ε > 0 tilts them', 14)],
    [note([4.2, -0.3], 'too big: breaks', 14)],
    [note([4.2, -1.1], `small: ε < √K = ${n(Math.sqrt(K))}`, 13)],
  ]; },
  misconceptions: [
    { test: (p) => p <= 0.03, hint: () => [note([-4.2, 3.2], 'ε = 0 still grazes', 14)] },
    { test: (p, { c }) => p >= skMax(SK_C[c]!), hint: () => [note([-4.2, 3.2], 'too much tilt', 14)] },
  ],
});

// Which level-set picture makes V decrease strictly?
type SkK = 'upright' | 'good' | 'wrong' | 'broken';
const SK_E: Record<SkK, number> = { upright: 0, good: 0.4, wrong: -0.4, broken: 1.3 };
interface SpI { order: SkK[] }
const SP_MINI: Box4 = [-3.4, -2.6, 3.4, 2.6];
const pickTilted = defineProbe<SpI, number>({
  id: 'stability.skewed-lyapunov/pick-tilted', concept: 'stability.skewed-lyapunov', pattern: 'pick-picture', prompt: 'Which level sets make V fall strictly?', difficulty: 3,
  generate: (r) => ({ order: r.shuffle(['upright', 'good', 'wrong', 'broken'] as SkK[]) }),
  scene: () => scene2([-4, -2, 4, 2], txt([0, 1.1], 'q̈ = −q − q̇', 22), txt([0, 0], 'V = E + ε q q̇', 20, 'accent'), txt([0, -1.1], 'flow crosses in', 15)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => scene2(SP_MINI, fld(skF(1, 1), 0.8, { role: 'given', opacity: 0.5, scale: 0.35, region: [-3.3, -2.5, 3.3, 2.5] }),
    ...[0.6, 1.4, 2.4].flatMap((c) => levelEls(skV(1, SK_E[k]), c, 8, 'accent', 2, {}, SP_MINI)), pt([0, 0], 'given', 3))) }),
  truth: (i) => i.order.indexOf('good'),
  reveal: () => [truthText([0, -1.8], 'tilted with ε > 0', 16)],
  hints: () => [
    [note([0, 1.8], 'compare on q-axis', 14)],
    [note([-2.8, -1.8], 'upright: grazes', 14)],
    [note([2.8, -1.8], 'open: not a bowl', 14)],
    [note([0, -1.8], 'tilt with flow', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'upright', hint: () => [note([0, 2.0], 'V̇ = 0 on q-axis', 14)] },
    { test: (p, i) => i.order[p] === 'wrong', hint: () => [note([0, 2.0], 'tilted the wrong way', 14)] },
    { test: (p, i) => i.order[p] === 'broken', hint: () => [note([0, 2.0], 'ε too big: open', 14)] },
  ],
});

// Sketch the skewed V along the same trajectory.
interface SsI { q0: number }
const SS_K = 4, SS_B = 0.5, SS_E = 0.25;
const ssStates = ({ q0 }: SsI) => simStates(([q, v]) => [v!, -SS_K * q! - SS_B * v!], [q0, 0], EV_T, 600);
// Both curves depend only on q0, and the scene is drawn every frame: compute each once per q0.
const ssCache = new Map<number, { truth: number[]; energy: number[] }>();
const ssCurves = (i: SsI) => {
  let c = ssCache.get(i.q0);
  if (!c) {
    const st = every(ssStates(i), 31);
    c = { truth: st.map((s) => skV(SS_K, SS_E)([s[0]!, s[1]!])), energy: st.map((s) => skV(SS_K, 0)([s[0]!, s[1]!])) };
    ssCache.set(i.q0, c);
  }
  return c;
};
const ssTruth = (i: SsI) => ssCurves(i).truth;
const ssEnergy = (i: SsI) => ssCurves(i).energy;
const sketchSkew = defineProbe<SsI, number[]>({
  id: 'stability.skewed-lyapunov/sketch-skew', concept: 'stability.skewed-lyapunov', pattern: 'sketch-curve', prompt: 'Sketch the skewed V(t) instead.', difficulty: 3,
  generate: (r) => ({ q0: r.pick([1.6, 1.8, 2]) }),
  scene: (i) => scene2(EV_VIEW, ...tAxes(EV_S * EV_T, -0.2, 9, 't', 'V', intTicks(EV_T, EV_S)), ...yTicks([[2, '2'], [4, '4'], [6, '6'], [8, '8']]),
    poly(xsOf(0, 12, 31).map((X, k): V2 => [X, ssEnergy(i)[k]!]), 'fixed', 2, { dash: true }), txt([3.4, ssEnergy(i)[8]! + 0.9], 'energy (ε = 0)', 13, 'fixed'),
    txt([8.6, 8.6], 'q̈ = −4q − ½q̇', 18), txt([8.6, 7.7], `V = E + ${SS_E} q q̇`, 16, 'accent'), pt([0, 2 * i.q0 * i.q0], 'accent', 7)),
  widget: () => ({ k: 'sketch', from: 0, to: EV_S * EV_T, samples: 31, yMin: 0, yMax: 8.6 }),
  truth: ssTruth,
  judge: sketchJudge(ssTruth, 0.5),
  reveal: (i) => [poly(xsOf(0, 12, 31).map((X, k): V2 => [X, ssTruth(i)[k]!]), 'truth', 3), truthText([8.6, 6.6], 'always falling', 14)],
  hints: (i) => [
    [ring([0, 2 * i.q0 * i.q0], 0.45)],
    [note([8.6, 5.8], 'no flat spots', 14)],
    [...plot((X) => 2 * i.q0 * i.q0 * Math.exp((-SS_E * 2 * X) / EV_S) * 1.1, 0, 12, EV_VIEW, 'hint', 2, { dash: true }), note([8.6, 5.0], 'near the energy', 13)],
    [mark([4, ssTruth(i)[10]!], 't = 2')],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, ssEnergy(i)) < 0.3 && rms(p, ssTruth(i)) > 0.5, hint: () => [note([6, 4.2], 'cross term removes pauses', 14)] },
    { test: (p) => p.some((y, k) => k > 0 && y > p[k - 1]! + 0.4), hint: () => [note([6, 4.2], 'strictly falling', 14)] },
  ],
});

// ═════════════════════════ stability.passive-spring-damper ═════════════════════════
// Passive (near 0): inside a band |σ| ≤ σ₀ (here 2) the force has the sign of the stretch, σ·g(σ) > 0 for σ ≠ 0
// (quadrants I and III, never on the axis). Outside the band nothing is asked.
const PS_BAND = 2;
const PS_POOL: { f: (s: number) => number; ok: boolean }[] = [
  { f: (s) => s ** 3 / 20, ok: true },
  { f: (s) => 1.5 * Math.tanh(s), ok: true },
  { f: (s) => 0.8 * Math.sign(s) * Math.max(Math.abs(s) - 1, 0), ok: false },
  { f: (s) => (3 * s) / (1 + s * s), ok: true },
  { f: (s) => -s / 2, ok: false },
  { f: (s) => s - s ** 3 / 8, ok: true },
  { f: (s) => s / 2 + 0.8, ok: false },
  { f: (s) => 1.2 * Math.sin(s), ok: true },
  { f: (s) => s ** 3 / 4 - s, ok: false },
  { f: (s) => (s * s) / 2, ok: false },
  { f: (s) => 0.6 * s, ok: true },
];
const PS_MINI: Box4 = [-4.4, -2.7, 4.4, 2.7];
const psBand = (y0: number, y1: number, role: Role = 'fixed'): El2[] => [area([[-PS_BAND, y0], [PS_BAND, y0], [PS_BAND, y1], [-PS_BAND, y1]], role, 0.14),
  seg([-PS_BAND, y0], [-PS_BAND, y1], role, 1, { dash: true }), seg([PS_BAND, y0], [PS_BAND, y1], role, 1, { dash: true })];
const psCard = (f: (s: number) => number): Scene2 => scene2(PS_MINI, ...psBand(-2.6, 2.6), seg([-4.3, 0], [4.3, 0], 'fixed', 1), seg([0, -2.6], [0, 2.6], 'fixed', 1),
  ...plot(f, -4.2, 4.2, PS_MINI, 'given', 3, {}, 80), txt([4.0, -0.45], 'σ', 13, 'fixed'));
const PS_VIEW: Box4 = [-6, -3.4, 6, 3.4];
interface PsI { ids: number[] }
const pickPassive = defineProbe<PsI, number[]>({
  id: 'stability.passive-spring-damper/pick-passive', concept: 'stability.passive-spring-damper', pattern: 'pick-picture', prompt: 'Pick every passive spring force g(σ).', difficulty: 2,
  generate: (r) => ({ ids: pickCards(r, PS_POOL.map((d) => d.ok)) }),
  scene: () => scene2(PS_VIEW, ...psBand(-3, 3), area([[0, 0], [PS_BAND, 0], [PS_BAND, 2.8], [0, 2.8]], 'accent', 0.3), area([[0, 0], [-PS_BAND, 0], [-PS_BAND, -2.8], [0, -2.8]], 'accent', 0.3),
    arr([-4.8, 0], [4.8, 0], 'fixed', 1.5), arr([0, -3], [0, 3], 'fixed', 1.5), txt([4.9, -0.4], 'σ', 15, 'fixed'), txt([0.6, 3.0], 'g', 15, 'fixed'),
    txt([1.0, 1.6], 'σ·g > 0', 16, 'accent'), txt([-1.0, -1.6], 'σ·g > 0', 16, 'accent'), pt([0, 0], 'given', 5),
    txt([-4.0, 2.4], 'stretch → pull back', 14), txt([3.6, -2.6], 'band: |σ| ≤ 2', 14, 'fixed'), txt([3.6, 2.4], 'outside: free', 13, 'fixed')),
  widget: (i) => ({ k: 'pick', options: i.ids.map((j) => psCard(PS_POOL[j]!.f)) }),
  truth: (i) => i.ids.map((j, k) => (PS_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([-3.6, -2.2], 'in band: σ·g > 0', 15)],
  hints: () => [
    [ring([0, 0], 0.6)],
    [note([-4.0, 1.7], 'same sign as σ', 14)],
    [area([[0, 0], [-PS_BAND, 0], [-PS_BAND, 2.8], [0, 2.8]], 'hint', 0.35), area([[0, 0], [PS_BAND, 0], [PS_BAND, -2.8], [0, -2.8]], 'hint', 0.35),
      seg([-PS_BAND, 0], [PS_BAND, 0], 'hint', 4, { opacity: 0.5 }), note([-4.0, 1.0], 'never here', 14), note([-4.0, 0.4], 'not on axis', 13)],
    [note([3.6, -1.9], 'check σ < 0 too', 14), note([3.6, 1.8], 'far out: ignore', 13)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => i.ids[k] === 2), hint: () => [note([0, -3.1], 'flat part: not passive', 14)] },
    { test: (p, i) => p.some((k) => i.ids[k] === 4), hint: () => [note([0, -3.1], 'pushes the wrong way', 14)] },
    { test: (p, i) => p.some((k) => i.ids[k] === 8), hint: () => [note([0, -3.1], 'wrong sign near 0', 14)] },
    { test: (p, i) => p.some((k) => [6, 9].includes(i.ids[k]!)), hint: () => [note([0, -3.1], 'wrong sign left of 0', 14)] },
    { test: (p, i) => i.ids.some((j, k) => (j === 5 || j === 7) && !p.includes(k)), hint: () => [note([0, -3.1], 'only near 0 counts', 14)] },
  ],
});

// Spring energy: V(σ) = ∫₀^σ g is the area under g; it is a bowl when g is passive.
const SI_POOL: ((s: number) => number)[] = [
  (s) => s / 1.5,
  (s) => s ** 3 / 6,
  (s) => 1.5 * Math.tanh(s),
  (s) => 1.2 * Math.sign(s) * Math.sqrt(Math.abs(s)),
  (s) => clamp(1.5 * s, -1.5, 1.5),
];
interface SiI { j: number; k: number }
const siG = ({ j, k }: SiI) => (s: number) => k * SI_POOL[j]!(s);
const siV = (i: SiI) => (s: number) => { const g = siG(i), N = 200, h = s / N; let a = 0; for (let m = 0; m < N; m++) a += (h / 6) * (g(m * h) + 4 * g((m + 0.5) * h) + g((m + 1) * h)); return a; };
const SI_XS = xsOf(-6, 6, 25);
const siTruth = (i: SiI) => SI_XS.map((X) => clamp(siV(i)(X / 2), 0, 5));
const SI_VIEW: Box4 = [-6.8, -3.4, 6.8, 5.8];
const sketchIntegral = defineProbe<SiI, number[]>({
  id: 'stability.passive-spring-damper/sketch-integral', concept: 'stability.passive-spring-damper', pattern: 'sketch-curve', prompt: 'Sketch V(σ), the area under g.', difficulty: 3,
  generate: (r) => ({ j: r.int(0, SI_POOL.length - 1), k: r.pick([1, 1.3]) }),
  scene: (i) => scene2(SI_VIEW, arr([-6.6, 0], [6.6, 0], 'fixed', 1.5), arr([0, -3.2], [0, 5.6], 'fixed', 1.5), txt([6.5, -0.45], 'σ', 15, 'fixed'),
    ...[-3, -2, -1, 1, 2, 3].map((s): El2 => txt([2 * s, -0.45], n(s), 12, 'fixed')), ...yTicks([[2, '2'], [4, '4']]),
    ...plot((X) => siG(i)(X / 2), -6, 6, SI_VIEW, 'given', 2, { dash: true }, 120), txt([-4.6, -2.6], 'g(σ)', 16),
    txt([-4, 5.2], 'V(σ) = ∫₀^σ g', 18, 'accent')),
  widget: () => ({ k: 'sketch', from: -6, to: 6, samples: 25, yMin: 0, yMax: 5 }),
  truth: siTruth,
  // the overall shape (RMS) and the height at σ = ±2 (samples 4 and 20): a generic parabola fails the springs that saturate or start slowly
  judge: (p, i) => { const T = siTruth(i), e = rms(p, T); return { ok: e <= 0.3 && Math.abs(p[4]! - T[4]!) <= 0.4 && Math.abs(p[20]! - T[20]!) <= 0.4, err: e }; },
  reveal: (i) => [poly(SI_XS.map((X, k): V2 => [X, siTruth(i)[k]!]), 'truth', 3), truthText([3.6, 5.2], 'a bowl at 0', 16)],
  hints: (i) => {
    const g = siG(i), pts: V2[] = xsOf(0, 3, 16).map((X): V2 => [X, g(X / 2)]);
    return [
      [ring([0, 0], 0.5), note([1.4, 0.6], 'V(0) = 0', 13)],
      [note([3.6, 4.4], 'slope of V is g', 14)],
      [area([[0, 0], ...pts, [3, 0]], 'hint', 0.35), note([1.6, -0.8], 'area so far', 13)],
      [mark([4, clamp(siV(i)(2), 0, 5)], `V(2) = ${n(siV(i)(2))}`)],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, SI_XS.map((X) => clamp(siG(i)(X / 2), 0, 5))) < 0.6 && rms(p, siTruth(i)) > 0.6, hint: () => [note([3.6, 3.6], 'area, not height', 14)] },
    { test: (p) => p[0]! < 0.3 && p[24]! > 1, hint: () => [note([3.6, 3.6], 'negative σ: area positive', 14)] },
  ],
});

// Spring g(x₁) = x₁ and damper f(x₂): V = x₁²/2 + x₂²/2, V̇ = −x₂ f(x₂). Where in the phase plane is V̇ = 0?
// Half the dampers are passive (f = 0 only at 0: the whole x₁-axis); half have a dead zone (a horizontal band).
// The damper graph is drawn sideways, x₂ up, so its flat part lines up with the phase plane.
type VzK = 'line' | 'band' | 'yaxis' | 'origin';
interface VzI { kind: number; c: number; d1: number; d2: number; order: VzK[] }
const VZ_F = ['c x₂', 'x₂³/4', '1.5 tanh x₂'];
const vzF = ({ kind, c, d1, d2 }: VzI) => (v: number) => {
  if (kind === 3) return v > d2 ? c * (v - d2) : v < -d1 ? c * (v + d1) : 0;
  return kind === 0 ? c * v : kind === 1 ? (v ** 3) / 4 : 1.5 * Math.tanh(v);
};
const vzBand = (i: VzI): [number, number] => (i.kind === 3 ? [-i.d1, i.d2] : [-1, 1]);
const VZ_C: V2 = [-3.4, 0], VZ_B: Box4 = [-6.6, -3.2, -0.2, 3.2], VZ_DC: V2 = [3.6, 0];
const vzField = (i: VzI): F2 => ([x1, x2]) => [x2, -vzF(i)(x2) - x1];
/** One marked set on a phase plane centred at c (half-width 3). */
const vzSet = (k: VzK, i: VzI, c: V2, role: Role): El2[] => {
  const [lo, hi] = vzBand(i);
  if (k === 'line') return [seg([c[0] - 3, c[1]], [c[0] + 3, c[1]], role, 5)];
  if (k === 'yaxis') return [seg([c[0], c[1] - 3], [c[0], c[1] + 3], role, 5)];
  if (k === 'origin') return [pt(c, role, 9)];
  const pts: V2[] = [[c[0] - 3, c[1] + lo], [c[0] + 3, c[1] + lo], [c[0] + 3, c[1] + hi], [c[0] - 3, c[1] + hi]];
  return [area(pts, role, 1), area(pts, role, 1), poly(pts, role, 2, { closed: true })];
};
const vzPlane = (i: VzI, c: V2, b: Box4, op = 0.7, card = false): El2[] => [
  seg([b[0], c[1]], [b[2], c[1]], 'fixed', 1), seg([c[0], b[1]], [c[0], b[3]], 'fixed', 1),
  card ? dirFld((p) => vzField(i)([p[0] - c[0], p[1] - c[1]]), 1, { role: 'fixed', opacity: op })
    : fld((p) => vzField(i)([p[0] - c[0], p[1] - c[1]]), 0.8, { role: 'fixed', scale: 0.12, region: b, opacity: op }),
];
const vdotZeroSet = defineProbe<VzI, number>({
  id: 'stability.passive-spring-damper/vdot-zero-set', concept: 'stability.passive-spring-damper', pattern: 'pick-picture', prompt: 'Where in the plane is V̇ = 0?', difficulty: 3,
  generate: (r) => {
    const kind = r.pick([0, 1, 2, 3, 3, 3]);
    let d1 = 0, d2 = 0;
    if (kind === 3) { d1 = r.pick([0.5, 1, 1.5]); d2 = r.pick([0.5, 1, 1.5]); }
    return { kind, c: r.pick([0.8, 1.2]), d1, d2, order: r.shuffle(['line', 'band', 'yaxis', 'origin'] as VzK[]) };
  },
  scene: (i) => scene2([-6.8, -3.6, 6.8, 3.9], ...vzPlane(i, VZ_C, VZ_B),
    ...[1, 2, 2.8].map((r0) => circ(VZ_C, r0, 'given', { dash: true, opacity: 0.5 })),
    txt([VZ_C[0] + 3.0, -0.4], 'x₁', 13, 'fixed'), txt([VZ_C[0] + 0.45, 3.0], 'x₂', 13, 'fixed'),
    // the damper, sideways: x₂ up, f(x₂) across
    arr([VZ_DC[0] - 2.4, 0], [VZ_DC[0] + 2.6, 0], 'fixed', 1.2), arr([VZ_DC[0], -3.2], [VZ_DC[0], 3.2], 'fixed', 1.2), txt([VZ_DC[0] + 2.5, -0.4], 'f', 13, 'fixed'), txt([VZ_DC[0] + 0.45, 3.0], 'x₂', 13, 'fixed'),
    ...clipPts(xsOf(-3, 3, 121).map((y): V2 => [VZ_DC[0] + 0.8 * vzF(i)(y), y]), [VZ_DC[0] - 2.4, -3.2, VZ_DC[0] + 2.4, 3.2], 'given', 3),
    txt([VZ_DC[0] - 1.4, 2.4], i.kind === 3 ? 'damper f' : `f = ${VZ_F[i.kind]!.replace('c', n(i.c))}`, 13),
    txt([0.9, 3.6], 'V̇ = −x₂ f(x₂)', 16, 'accent')),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => scene2(MINI, ...vzPlane(i, [0, 0], MINI, 0.5, true), ...vzSet(k, i, [0, 0], 'accent'))) }),
  truth: (i) => i.order.indexOf(i.kind === 3 ? 'band' : 'line'),
  reveal: (i) => [...vzSet(i.kind === 3 ? 'band' : 'line', i, VZ_C, 'truth'),
    ...[-2, -1, 1, 2].map((x1): El2 => truthArrow([VZ_C[0] + x1, 0], [VZ_C[0] + x1, -0.45 * x1])), truthText([VZ_C[0] - 1.6, -2.9], 'V̇ = 0 here', 14)],
  hints: (i) => {
    const [lo, hi] = vzBand(i);
    return [
      [box([0.9, 3.6], 3.4, 0.6)],
      [note([0.9, -2.9], 'zero if x₂ f = 0', 13)],
      [i.kind === 3 ? seg([VZ_DC[0], lo], [VZ_DC[0], hi], 'hint', 6, { opacity: 0.6 }) : ring(VZ_DC, 0.4), note([VZ_DC[0] + 1.6, -2.9], 'where is f = 0?', 13), ring([VZ_C[0] - 2, 0], 0.3), ring([VZ_C[0] + 2, 0], 0.3)],
      [...[-2, -1, 1, 2].map((x1): El2 => nudge([VZ_C[0] + x1, 0], [VZ_C[0] + x1, -0.45 * x1])), note([VZ_C[0], -3.4], 'any x₁ works', 12)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.order[p] === 'origin', hint: () => [note([0.9, -3.4], 'x₁ is free there', 14)] },
    { test: (p, i) => i.order[p] === 'yaxis', hint: () => [note([0.9, -3.4], 'that is x₁ = 0', 14)] },
    { test: (p, i) => i.kind !== 3 && i.order[p] === 'band', hint: () => [note([0.9, -3.4], 'f > 0 off 0', 14)] },
    { test: (p, i) => i.kind === 3 && i.order[p] === 'line', hint: () => [note([0.9, -3.4], 'flat damper too', 14)] },
  ],
});

// ═════════════════════════ stability.omega-limit-set ═════════════════════════
// Two spirals squeeze onto one circle: its radius is where both end up.
interface CrI { a: number; th: number }
const crF = ({ a }: CrI): F2 => ([x, y]) => { const r = Math.hypot(x, y); if (r < 1e-9) return [0, 0]; const rd = 0.5 * r * (1 - r / a); return [(rd * x) / r - y, (rd * y) / r + x]; };
const crR = (a: number, r0: number, t: number) => a / (1 + (a / r0 - 1) * Math.exp(-0.5 * t));
const CR_IN = 0.3, CR_TIN = 10, CR_TOUT = 5;
const CR_VIEW: Box4 = [-6.4, -5.2, 6.4, 5.2];
const crPath = (i: CrI, r0: number, T: number, th: number) => flowPath(crF(i), [r0 * Math.cos(th), r0 * Math.sin(th)], T, 240);
const cycleRadius = defineProbe<CrI, number>({
  id: 'stability.omega-limit-set/cycle-radius', concept: 'stability.omega-limit-set', pattern: 'set-value', prompt: 'Both paths end on a circle. Radius?', difficulty: 3,
  generate: (r) => ({ a: r.pick([1.5, 2, 2.5, 3, 3.5]), th: r.pick([0, 1, 2, 3, 4, 5]) }),
  scene: (i) => {
    const pin = crPath(i, CR_IN, CR_TIN, i.th), pout = crPath(i, i.a + 1.2, CR_TOUT, i.th + PI);
    const head = (ps: V2[]): El2 => { const a = ps[ps.length - 2]!, b = last(ps); return arr(a, [b[0] + (b[0] - a[0]) * 2, b[1] + (b[1] - a[1]) * 2], 'given', 2.5); };
    return scene2(CR_VIEW, fld(crF(i), 1, { opacity: 0.35, scale: 0.3 }), seg([-6.2, 0], [6.2, 0], 'fixed', 1), seg([0, -5], [0, 5], 'fixed', 1),
      ...[1, 2, 3, 4].map((x): El2 => txt([x, -0.4], String(x), 12, 'fixed')),
      poly(pin, 'given', 2), head(pin), pt(pin[0]!, 'accent', 6), poly(pout, 'given', 2), head(pout), pt(pout[0]!, 'accent', 6), txt([-4.6, 4.6], 'long-run limit?', 16, 'accent'));
  },
  widget: () => ({ k: 'value', min: 0, max: 4.5, step: 0.1, start: 0, display: 'numberline' }),
  truth: (i) => i.a,
  tolerance: 0.2,
  reveal: (i) => [circ([0, 0], i.a, 'truth'), truthText([-4.6, -4.6], `r = ${n(i.a)}`, 18)],
  hints: (i) => {
    const ri = crR(i.a, CR_IN, CR_TIN), ro = crR(i.a, i.a + 1.2, CR_TOUT), pi = last(crPath(i, CR_IN, CR_TIN, i.th)), po = last(crPath(i, i.a + 1.2, CR_TOUT, i.th + PI));
    return [
      [ring(pi, 0.45), ring(po, 0.45)],
      [note([-4.6, 3.8], 'squeezed between paths', 14)],
      [circ([0, 0], ri, 'hint', { dash: true }), circ([0, 0], ro, 'hint', { dash: true })],
      // the radial speed ṙ along the +x axis: outward inside the cycle, inward outside, zero on it
      [...xsOf(0.5, 4.5, 9).map((r0): El2 => { const rd = 0.5 * r0 * (1 - r0 / i.a), L = clamp(1.2 * rd, -0.9, 0.9); return Math.abs(L) < 0.05 ? pt([r0, 0.45], 'hint', 4) : arr([r0, 0.45], [r0 + L, 0.45], 'hint', 2.5); }),
        note([-4.6, -3.8], 'ṙ along the x-axis', 14)],
    ];
  },
  misconceptions: [
    { test: (p) => p < 0.3, hint: () => [note([3.8, 4.6], 'origin pushes out', 14)] },
    { test: (p, i) => Math.abs(p - crR(i.a, CR_IN, CR_TIN)) < 0.15, hint: () => [note([3.8, 4.6], 'still growing there', 14)] },
    { test: (p, i) => Math.abs(p - crR(i.a, i.a + 1.2, CR_TOUT)) < 0.15, hint: () => [note([3.8, 4.6], 'still shrinking there', 14)] },
  ],
});

// Which set does the path come back near at ever later times?
interface PlI { cyc: boolean; out: boolean; order: number[] }
const plF = (cyc: boolean): F2 => (cyc
  ? ([x, y]) => { const r = Math.hypot(x, y); if (r < 1e-9) return [0, 0]; const rd = 0.6 * r * (1 - r / 1.8); return [(rd * x) / r - 1.5 * y, (rd * y) / r + 1.5 * x]; }
  : linF([[-0.25, 1.5], [-1.5, -0.25]]));
const plStart = ({ cyc, out }: PlI): V2 => (cyc ? (out ? [2.8, 0] : [0.3, 0]) : [2.6, 0]);
const plPath = (i: PlI) => flowPath(plF(i.cyc), plStart(i), i.cyc ? 9 : 14, 360);
const PL_TXT = ['the origin', 'the circle', 'start point', 'whole path'];
const plCard = (i: PlI, k: number): Scene2 => {
  const path = plPath(i), set: El2[] = k === 0 ? [pt([0, 0], 'accent', 8)] : k === 1 ? [circ([0, 0], 1.8, 'accent')] : k === 2 ? [pt(plStart(i), 'accent', 8)] : [poly(path, 'accent', 3)];
  return scene2(MINI, ...clipPts(path, MINI, 'fixed', 1.5, { opacity: 0.6 }), ...set, txt([0, 2.7], PL_TXT[k]!, 14));
};
const PL_VIEW: Box4 = [-4.4, -3.4, 4.4, 3.4];
const pickLimit = defineProbe<PlI, number>({
  id: 'stability.omega-limit-set/pick-limit', concept: 'stability.omega-limit-set', pattern: 'pick-picture', prompt: 'Where does this path end up long-run?', difficulty: 2,
  generate: (r) => ({ cyc: r() < 0.5, out: r() < 0.5, order: r.shuffle([0, 1, 2, 3]) }),
  scene: (i) => { const path = plPath(i), a = path[20]!, b = path[21]!;
    return scene2(PL_VIEW, fld(plF(i.cyc), 0.8, { opacity: 0.3, scale: 0.3 }), seg([-4.2, 0], [4.2, 0], 'fixed', 1), seg([0, -3.2], [0, 3.2], 'fixed', 1),
      ...clipPts(path, PL_VIEW, 'given', 2), arr(a, [a[0] + (b[0] - a[0]) * 3, a[1] + (b[1] - a[1]) * 3], 'given', 2.5), pt(plStart(i), 'accent', 7, 'x₀')); },
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => plCard(i, k)) }),
  truth: (i) => i.order.indexOf(i.cyc ? 1 : 0),
  reveal: (i) => [i.cyc ? circ([0, 0], 1.8, 'truth') : truthPoint([0, 0], 'ω-limit'), truthText([-2.8, -3], i.cyc ? 'the circle' : 'the origin', 18)],
  hints: (i) => { const path = plPath(i); return [
    [ring(last(path), 0.5)],
    [note([-2.8, 2.9], 'late times only', 14)],
    [poly(path.slice(Math.floor(path.length * 0.6)), 'hint', 3.5)],
    [note([2.8, -2.9], 'keeps coming back', 14)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.order[p] === 3, hint: () => [note([2.8, 2.9], 'only late times count', 14)] },
    { test: (p, i) => i.order[p] === 2, hint: () => [note([2.8, 2.9], 'the start is forgotten', 14)] },
    { test: (p, i) => !i.cyc && i.order[p] === 1, hint: () => [note([2.8, 2.9], 'loops keep shrinking', 14)] },
    { test: (p, i) => i.cyc && i.order[p] === 0, hint: () => [note([2.8, 2.9], 'it never reaches 0', 14)] },
  ],
});

// ═════════════════════════ stability.invariant-set ═════════════════════════
// A region is invariant when the flow never points out across its edge.
const IR_A: Mat = [[-0.3, 2], [-0.5, -0.3]];
const IR_F = linF(IR_A);
const IR_P = lyapP(IR_A);
const irEllipse = (P: Mat, R: number): V2[] => { const V = quadV(P), c = minEig(P) * R * R;
  return Array.from({ length: 97 }, (_, k): V2 => { const a = (2 * PI * k) / 96, u: V2 = [Math.cos(a), Math.sin(a)], s = Math.sqrt(c / V(u)); return [s * u[0], s * u[1]]; }); };
const IR_SHAPES: { pts: V2[] | null }[] = [
  { pts: irEllipse(IR_P, 2.6) },
  { pts: irEllipse(IR_P, 1.4) },
  { pts: null },
  { pts: circlePts([0, 0], 2, 96) },
  { pts: circlePts([0.9, 0.6], 1.5, 96) },
  { pts: [[-1.6, -1.6], [1.6, -1.6], [1.6, 1.6], [-1.6, 1.6], [-1.6, -1.6]] },
  { pts: ellipsePts([0, 0], 1.2, 2.6, 0, 96) },
  { pts: ellipsePts([0, 0], 2.6, 1.2, 0, 96) },
];
/** Counter-clockwise boundary: the flow never crosses outward (sampled densely). */
const irInvariant = (pts: V2[] | null) => {
  if (!pts) return true;
  for (let k = 0; k + 1 < pts.length; k++) {
    const a = pts[k]!, b = pts[k + 1]!;
    for (const s of [0, 0.25, 0.5, 0.75]) {
      const p: V2 = [a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])], d = IR_F(p), nrm: V2 = [b[1] - a[1], a[0] - b[0]];
      if (d[0] * nrm[0] + d[1] * nrm[1] > 1e-9 * Math.hypot(...d) * Math.hypot(...nrm)) return false;
    }
  }
  return true;
};
const IR_OK = IR_SHAPES.map((s) => irInvariant(s.pts));
const irCard = (j: number): Scene2 => { const s = IR_SHAPES[j]!.pts;
  return scene2(MINI, fld(IR_F, 0.8, { role: 'given', opacity: 0.5, scale: 0.35, region: [-2.9, -2.9, 2.9, 2.9] }),
    ...(s ? [area(s, 'accent', 0.3), poly(s, 'accent', 2, { closed: true })] : [pt([0, 0], 'accent', 9)])); };
interface IrI { ids: number[] }
const IR_VIEW: Box4 = [-4.6, -3.4, 4.6, 3.4];
const pickRegions = defineProbe<IrI, number[]>({
  id: 'stability.invariant-set/pick-regions', concept: 'stability.invariant-set', pattern: 'pick-picture', prompt: 'Pick every set no path can leave.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, IR_OK) }),
  scene: () => scene2(IR_VIEW, fld(IR_F, 0.6, { opacity: 0.5 }), seg([-4.4, 0], [4.4, 0], 'fixed', 1), seg([0, -3.2], [0, 3.2], 'fixed', 1),
    ...trajEls(IR_F, [3, 0], 14, IR_VIEW, 'given', 2, 300, 0.1), txt([-3.4, 3.0], 'ẋ = Ax', 18), txt([3.0, 3.0], 'in stays in', 16, 'accent')),
  widget: (i) => ({ k: 'pick', options: i.ids.map(irCard) }),
  truth: (i) => i.ids.map((j, k) => (IR_OK[j] ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([0, -3.0], 'arrows never exit', 18)],
  hints: () => [
    [circ([0, 0], 2, 'hint', { dash: true })],
    [note([-3.2, -2.4], 'check the edge', 14)],
    [...exitArcs(IR_A, 2).map((ps) => poly(ps, 'hint', 5)), note([2.8, 2.3], 'leaks here', 14)],
    [note([3.2, -2.4], 'all arrows inward?', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => i.ids[k] === 3), hint: () => [note([-3.2, 2.3], 'flow exits the circle', 14)] },
    { test: (p, i) => p.some((k) => [4, 5].includes(i.ids[k]!)), hint: () => [note([-3.2, 2.3], 'some edge leaks', 14)] },
    { test: (p, i) => p.some((k) => i.ids[k] === 6), hint: () => [note([-3.2, 2.3], 'its sides leak', 14)] },
    { test: (p, i) => i.ids.some((j, k) => [0, 1, 7].includes(j) && !p.includes(k)), hint: () => [note([-3.2, 2.3], 'no arrow exits it', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 2 && !p.includes(k)), hint: () => [note([-3.2, 2.3], 'a rest stays put', 14)] },
  ],
});

// Around a limit cycle: which sets keep every path that starts in them?
const IS_S = 1.2;
const isF: F2 = ([x, y]) => { const ux = x / IS_S, uy = y / IS_S, r = Math.hypot(ux, uy); if (r < 1e-9) return [0, 0]; const rd = 0.8 * r * (1 - r); return [IS_S * ((rd * ux) / r - uy), IS_S * ((rd * uy) / r + ux)]; };
const ringPts = (r1: number, r2: number): V2[] => [...circlePts([0, 0], r2, 72), ...circlePts([0, 0], r1, 72).reverse()];
const IS_POOL: { els: () => El2[]; ok: boolean }[] = [
  { els: () => [pt([0, 0], 'accent', 9)], ok: true },
  { els: () => [circ([0, 0], IS_S, 'accent')], ok: true },
  { els: () => [area(circlePts([0, 0], IS_S), 'accent', 0.35), circ([0, 0], IS_S, 'accent')], ok: true },
  { els: () => [area(ringPts(0.5 * IS_S, 2 * IS_S), 'accent', 0.35), circ([0, 0], 0.5 * IS_S, 'accent'), circ([0, 0], 2 * IS_S, 'accent')], ok: true },
  { els: () => [seg([-2 * IS_S, 0], [2 * IS_S, 0], 'accent', 5)], ok: false },
  { els: () => [circ([0, 0], 0.5 * IS_S, 'accent')], ok: false },
  { els: () => [area(circlePts([0, 0], 0.5 * IS_S), 'accent', 0.35), circ([0, 0], 0.5 * IS_S, 'accent')], ok: false },
];
const isCard = (j: number): Scene2 => scene2(MINI, fld(isF, 0.75, { role: 'given', opacity: 0.4, scale: 0.35, region: [-2.9, -2.9, 2.9, 2.9] }),
  circ([0, 0], IS_S, 'fixed', { dash: true }), ...IS_POOL[j]!.els());
interface IsI { ids: number[] }
const IS_VIEW: Box4 = [-4.8, -3.4, 4.8, 3.4];
const pickSets = defineProbe<IsI, number[]>({
  id: 'stability.invariant-set/pick-sets', concept: 'stability.invariant-set', pattern: 'pick-picture', prompt: 'Pick every invariant set.', difficulty: 3,
  generate: (r) => ({ ids: pickCards(r, IS_POOL.map((d) => d.ok)) }),
  scene: () => scene2(IS_VIEW, fld(isF, 0.6, { opacity: 0.45, scale: 0.35 }), seg([-4.6, 0], [4.6, 0], 'fixed', 1), seg([0, -3.2], [0, 3.2], 'fixed', 1),
    circ([0, 0], IS_S, 'accent', { dash: true }), txt([1.5, 1.35], 'ṙ = 0', 14, 'accent'),
    ...trajEls(isF, [0.25, 0], 9, IS_VIEW, 'given', 2, 200, 0.5), ...trajEls(isF, [2.9, 0], 6, IS_VIEW, 'given', 2, 160, 0.3),
    txt([-3.2, 3.0], 'ṙ = 0.8r(1 − r)', 16), txt([-3.2, 2.4], 'θ̇ = 1', 16)),
  widget: (i) => ({ k: 'pick', options: i.ids.map(isCard) }),
  truth: (i) => i.ids.map((j, k) => (IS_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([2.8, -3.0], 'no path escapes', 18)],
  hints: () => [
    [ring([0.5 * IS_S, 0], 0.35)],
    [note([3.2, 2.9], 'can a path leave?', 14)],
    [nudge([0.5 * IS_S, -0.5], [0.95 * IS_S, -0.5]), nudge([-2 * IS_S, 0.5], [-1.45 * IS_S, 0.5]), note([3.2, 2.3], 'toward r = 1', 14)],
    [note([3.2, -2.3], 'inside r = 1: grows', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => [5, 6].includes(i.ids[k]!)), hint: () => [note([-3.2, -2.9], 'r grows below 1', 14)] },
    { test: (p, i) => p.some((k) => i.ids[k] === 4), hint: () => [note([-3.2, -2.9], 'paths turn off axis', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 0 && !p.includes(k)), hint: () => [note([-3.2, -2.9], 'a rest stays put', 14)] },
    { test: (p, i) => i.ids.some((j, k) => j === 3 && !p.includes(k)), hint: () => [note([-3.2, -2.9], 'both edges push inward', 14)] },
  ],
});

// ═════════════════════════ stability.lasalle ═════════════════════════
// On the line q̇ = 0 (where V̇ = 0) the flow leaves unless the spring balances the push.
interface ReI { K: number; qs: number; B: number }
const reF = ({ K, qs, B }: ReI): F2 => ([q, v]) => [v, -K * q - B * v + K * qs];
const RE_VIEW: Box4 = [-4.6, -3.9, 4.6, 3.9];
const restEnd = defineProbe<ReI, V2>({
  id: 'stability.lasalle/rest-end', concept: 'stability.lasalle', pattern: 'place-point', prompt: 'Where does every motion come to rest?', difficulty: 3,
  generate: (r) => ({ K: r.pick([1, 2]), qs: r.sign() * r.pick([1, 1.5, 2, 2.5, 3]), B: r.pick([0.4, 0.7]) }),
  scene: (i) => scene2(RE_VIEW, fld(reF(i), 0.65, { opacity: 0.5 }), ...axes2(RE_VIEW, 'q', 'q̇'),
    seg([-4.4, 0], [4.4, 0], 'accent', 3, { opacity: 0.6 }), txt([-3.6, -0.4], 'V̇ = 0', 14, 'accent'),
    ...trajEls(reF(i), [-i.qs, 2.6 * Math.sign(i.qs)], 1.3, RE_VIEW, 'given', 2.5, 60, 0.5), pt([-i.qs, 2.6 * Math.sign(i.qs)], 'given', 6),
    txt([-2.6, 3.5], 'q̈ = −Kq − Bq̇ + F', 16), txt([2.8, 3.5], `K = ${i.K}, F = ${n(i.K * i.qs)}`, 16), txt([2.8, -3.1], 'V̇ = −Bq̇²', 15, 'accent'), txt([2.8, -3.6], 'energy about rest', 12, 'accent')),
  widget: () => ({ k: 'point', start: [0, 0], snap: 0.1 }),
  truth: (i) => [i.qs, 0],
  tolerance: 0.25,
  reveal: (i) => [truthPoint([i.qs, 0], 'rest'), truthText([i.qs, -0.8], 'q = F/K', 16)],
  hints: (i) => [
    [box([-3.6, -0.4], 1.6, 0.6)],
    [note([-2.6, 2.8], 'stay on line', 14)],
    [bracket(Math.max(-4.4, i.qs - 1), Math.min(4.4, i.qs + 1), 0), nudge([0, 0], [0, i.qs > 0 ? 1 : -1], 'q̈ ≠ 0')],
    // on the line q̇ = 0 the flow is straight up or down, q̈ = −K(q − F/K): it vanishes only at one q
    [...[-3, -2, -1, 0, 1, 2, 3].filter((q) => q !== 0).map((q): El2 => { const L = clamp(-0.3 * i.K * (q - i.qs), -1.5, 1.5); return Math.abs(L) < 0.05 ? pt([q, 0], 'hint', 5) : arr([q, 0], [q, L], 'hint', 2.5); }),
      note([-2.6, -2.8], 'arrows: q̈ on line', 13)],
  ],
  misconceptions: [
    { test: (p) => Math.hypot(p[0], p[1]) < 0.4, hint: () => [note([-2.6, -3.5], 'F shifts the rest', 14)] },
    { test: (p, i) => i.K !== 1 && Math.hypot(p[0] - i.K * i.qs, p[1]) < 0.4, hint: () => [note([-2.6, -3.5], 'balance: Kq = F', 14)] },
    { test: (p, i) => Math.hypot(p[0] + i.qs, p[1]) < 0.4, hint: () => [note([-2.6, -3.5], 'F pushes the other way', 14)] },
  ],
});

// LaSalle needs a system whose rule does not drift with t: autonomous (every column of the (t, x) slope field the
// same) or periodic in t (the columns repeat; a version of the principle holds). A t-trend that never repeats rules it out.
// Every card has V = x²/2 with V̇ ≤ 0 (no forcing: 0 stays a rest).
const LA_POOL: { g: (t: number, x: number) => number; ok: boolean; per?: boolean }[] = [
  { g: (_t, x) => -x, ok: true },
  { g: (_t, x) => -(x ** 3), ok: true },
  { g: (_t, x) => -Math.sin(1.5 * x), ok: true },
  { g: (_t, x) => (-2 * x) / (1 + x * x), ok: true },
  { g: (t, x) => -x / (1 + t), ok: false },
  { g: (t, x) => -(1 + 0.8 * Math.sin(3 * t)) * x, ok: true, per: true },
  { g: (t, x) => -(1 + 0.6 * Math.cos(2.5 * t)) * x ** 3, ok: true, per: true },
  { g: (t, x) => -0.4 * t * x, ok: false },
  { g: (t, x) => -x * Math.exp(-t / 3), ok: false },
  { g: (t, x) => -(1 + t / 2) * x, ok: false },
];
const LA_MINI: Box4 = [-0.4, -1.8, 6.4, 1.8];
/** Solution of ẋ = g(t, x) from x(0) = x0 over t ∈ [0, 6]. */
const laSol = (g: (t: number, x: number) => number, x0: number): V2[] => {
  const N = 120, h = 6 / N, out: V2[] = [[0, x0]]; let x = [x0];
  for (let k = 0; k < N; k++) { x = rk4((t, y) => [g(t, y[0]!)], k * h, x, h); out.push([(k + 1) * h, x[0]!]); }
  return out;
};
const laCard = (j: number): Scene2 => { const g = LA_POOL[j]!.g; return scene2(LA_MINI, seg([0, 0], [6.2, 0], 'fixed', 1), seg([0, -1.6], [0, 1.6], 'fixed', 1),
  fld(([t, x]) => [1, g(t, x)], 0.6, { role: 'fixed', ticks: true, region: [0.3, -1.5, 6, 1.5] }),
  ...[1.2, -1.2].flatMap((x0) => clipPts(laSol(g, x0), LA_MINI, 'given', 2.2)), txt([6.1, -0.35], 't', 12, 'fixed')); };
interface LaI { ids: number[] }
const LA_VIEW: Box4 = [-1, -2.4, 8, 2.6];
const pickApplies = defineProbe<LaI, number[]>({
  id: 'stability.lasalle/pick-applies', concept: 'stability.lasalle', pattern: 'pick-picture', prompt: 'Pick every system where LaSalle applies.', difficulty: 2,
  generate: (r) => ({ ids: pickCards(r, LA_POOL.map((d) => d.ok)) }),
  scene: () => scene2(LA_VIEW, arr([0, 0], [7.4, 0], 'fixed', 1.5), arr([0, -2], [0, 2.2], 'fixed', 1.5), txt([7.5, -0.4], 't', 15, 'fixed'), txt([-0.4, 2.1], 'x', 15, 'fixed'),
    fld(([, x]) => { const d = -0.7 * x, m = Math.hypot(1, d); return [1 / m, d / m]; }, 0.6, { region: [0.3, -1.5, 7, 1.5], opacity: 0.7 }),
    txt([3.6, 2.3], 'example: ẋ = −0.7x', 17), txt([3.6, -2.0], 'each card: V̇ ≤ 0', 15, 'accent')),
  widget: (i) => ({ k: 'pick', options: i.ids.map(laCard) }),
  truth: (i) => i.ids.map((j, k) => (LA_POOL[j]!.ok ? k : -1)).filter((k) => k >= 0),
  reveal: () => [truthText([5.6, 1.9], 't-free or periodic', 16)],
  hints: () => [
    [ring([3.5, 0], 0.5)],
    [note([3.6, 0.9], 'rule drifts with t?', 15)],
    [seg([1.2, -1.4], [1.2, 1.4], 'hint', 3), seg([4.8, -1.4], [4.8, 1.4], 'hint', 3), note([3.0, -0.6], 'compare columns', 14)],
    [note([6.2, -0.6], 'match or repeat', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((k) => !LA_POOL[i.ids[k]!]!.ok), hint: () => [note([3.6, 2.4], 't-trend never repeats', 14)] },
    { test: (p, i) => i.ids.some((j, k) => LA_POOL[j]!.per && !p.includes(k)), hint: () => [note([3.6, 2.4], 'periodic: a version holds', 14)] },
    { test: (p, i) => i.ids.some((j, k) => LA_POOL[j]!.ok && !LA_POOL[j]!.per && !p.includes(k)), hint: () => [note([3.6, 2.4], 'no t: it applies', 14)] },
  ],
});

// ═════════════════════════ stability.largest-invariant-set ═════════════════════════
// On x₂ = 0 the flow is (0, −g(x₁)): it leaves the line unless g(x₁) = 0.
const AL_G: { g: (x: number) => number; t: string; xs: number[] }[] = [
  { g: (x) => x, t: 'g(x₁) = x₁', xs: [1, 1.5, 2, 2.5] },
  { g: (x) => 2 * x, t: 'g(x₁) = 2x₁', xs: [0.5, 1, 1.5] },
  { g: (x) => x ** 3 / 4, t: 'g(x₁) = x₁³/4', xs: [2] },
];
interface AlI { j: number; x1: number }
const AL_VIEW: Box4 = [-4.6, -3.7, 4.6, 3.7];
const arrowOnLine = defineProbe<AlI, V2>({
  id: 'stability.largest-invariant-set/arrow-on-line', concept: 'stability.largest-invariant-set', pattern: 'place-vector', prompt: 'Draw the flow arrow at the dot.', difficulty: 3,
  generate: (r) => { const j = r.int(0, AL_G.length - 1); return { j, x1: r.sign() * r.pick(AL_G[j]!.xs) }; },
  scene: (i) => scene2(AL_VIEW, { k: 'grid', step: 0.5, role: 'fixed', opacity: 0.3 }, ...axes2(AL_VIEW),
    ...[-4, -3, -2, -1, 1, 2, 3, 4].map((x): El2 => txt([x, -0.35], String(x), 11, 'fixed')),
    seg([-4.4, 0], [4.4, 0], 'accent', 3, { opacity: 0.6 }), txt([-3.8, 0.35], 'V̇ = 0', 13, 'accent'), pt([i.x1, 0], 'given', 7),
    txt([-2.9, 3.3], 'ẋ₁ = x₂', 15), txt([-2.9, 2.7], 'ẋ₂ = −g(x₁) − f(x₂)', 15), txt([2.9, 3.3], AL_G[i.j]!.t, 15), txt([2.9, 2.7], 'f(0) = 0', 15)),
  widget: (i) => ({ k: 'vector', from: [i.x1, 0], snap: 0.5 }),
  truth: (i) => [i.x1, -AL_G[i.j]!.g(i.x1)],
  tolerance: 0.3,
  reveal: (i) => [truthArrow([i.x1, 0], [i.x1, -AL_G[i.j]!.g(i.x1)], 'leaves line')],
  hints: (i) => [
    [ring([i.x1, 0], 0.4)],
    [note([2.9, -2.7], 'x₂ = 0 ⇒ ẋ₁ = 0', 14)],
    [seg([i.x1, -3.5], [i.x1, 3.5], 'hint', 2, { dash: true }), note([i.x1 > 0 ? i.x1 - 1.2 : i.x1 + 1.2, -3.2], 'vertical only', 13)],
    [note([2.9, -3.3], `ẋ₂ = −g(${n(i.x1)})`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p[1]) < 0.3 && Math.abs(i.x1) > 0, hint: () => [note([-2.9, -3.3], 'spring still pushes', 14)] },
    { test: (p, i) => Math.abs(p[1] - AL_G[i.j]!.g(i.x1)) < 0.4, hint: () => [note([-2.9, -3.3], 'spring pulls back', 14)] },
    { test: (p, i) => Math.abs(p[0] - i.x1) > 0.4, hint: () => [note([-2.9, -3.3], 'x₂ = 0: no drift', 14)] },
  ],
});

// A spring with a flat dead zone: every point with g(x₁) = 0 can sit still forever.
interface FsI { a: number; b: number }
const fsG = ({ a, b }: FsI) => (x: number) => (x > b ? 0.8 * (x - b) : x < a ? 0.8 * (x - a) : 0);
const FS_VIEW: Box4 = [-6.8, -3.4, 6.8, 3.8];
const flatSpring = defineProbe<FsI, [number, number]>({
  id: 'stability.largest-invariant-set/flat-spring', concept: 'stability.largest-invariant-set', pattern: 'mark-interval', prompt: 'Where on x₁ can it rest forever?', difficulty: 3,
  generate: (r) => ({ a: r.pick([-0.5, -1, -1.5, -2]), b: r.pick([0.5, 1, 1.5, 2]) }),
  scene: (i) => scene2(FS_VIEW, arr([-6.6, 0], [6.6, 0], 'fixed', 1.5), arr([0, -3.2], [0, 3.6], 'fixed', 1.5), txt([6.5, -0.45], 'x₁', 15, 'fixed'),
    ...[-3, -2, -1, 1, 2, 3].map((s): El2 => txt([2 * s, -0.45], n(s), 12, 'fixed')),
    ...plot((X) => fsG(i)(X / 2), -6, 6, FS_VIEW, 'given', 3, {}, 120), txt([4.6, 2.6], 'spring g(x₁)', 15),
    txt([-3.6, 3.3], 'ẋ₂ = −g(x₁) − f(x₂)', 16), txt([-3.6, 2.6], 'V̇ = 0 ⇔ x₂ = 0', 15, 'accent')),
  widget: () => ({ k: 'interval', min: -6, max: 6, step: 0.5 }),
  truth: (i) => [2 * i.a, 2 * i.b],
  tolerance: 0.25,
  reveal: (i) => [{ k: 'interval', a: 2 * i.a, b: 2 * i.b, y: 0, role: 'truth' }, truthText([i.a + i.b, 0.6], 'g = 0: stays', 15), truthText([i.a + i.b, 1.3], 'not passive', 14)],
  hints: (i) => [
    [ring([0, 0], 0.5)],
    [note([3.6, -1.6], 'needs g(x₁) = 0', 14)],
    [bracket(Math.max(-6, 2 * i.a - 1), Math.min(6, 2 * i.b + 1), 0)],
    // on the axis x₂ = 0 the flow is (0, −g(x₁)): zero-length exactly on the flat part
    [...xsOf(-3, 3, 13).map((x1): El2 => { const L = -0.7 * fsG(i)(x1); return Math.abs(L) < 0.03 ? pt([2 * x1, 0], 'hint', 5) : arr([2 * x1, 0], [2 * x1, L], 'hint', 2.5); }),
      note([3.6, -2.0], 'arrows: ẋ₂ on axis', 13)],
  ],
  misconceptions: [
    { test: ([lo, hi]) => hi - lo < 0.6, hint: () => [note([3.6, -2.6], 'whole flat part rests', 14)] },
    { test: ([lo, hi], i) => lo < 2 * i.a - 0.9 || hi > 2 * i.b + 0.9, hint: () => [note([3.6, -2.6], 'g ≠ 0: it moves', 14)] },
  ],
});

// ═════════════════════════ stability.sublevel-trap ═════════════════════════
// Starting on V = 2 with V̇ ≤ 0: the state can only stay in {V ≤ 2}.
const MG_AB: V2[] = [[2.5, 1.3], [1.4, 2.5], [2.3, 1.7]];
interface MgI { j: number; ang: number; order: number[] }
const mgX0 = ({ j, ang }: MgI): V2 => [MG_AB[j]![0] * Math.cos(ang), MG_AB[j]![1] * Math.sin(ang)];
const MG_TXT = ['V ≤ 2', 'V ≥ 2', 'V ≤ 1', 'V = 2 only'];
const mgCard = (i: MgI, k: number): Scene2 => {
  const [a, b] = MG_AB[i.j]!, e2 = ellipsePts([0, 0], a, b), e1 = ellipsePts([0, 0], a / Math.SQRT2, b / Math.SQRT2);
  const rect: V2[] = [[2.9, 0], [2.9, 2.9], [-2.9, 2.9], [-2.9, -2.9], [2.9, -2.9], [2.9, 0]];
  const set: El2[] = k === 0 ? [area(e2, 'accent', 0.35)] : k === 1 ? [area([...rect, ...[...e2].reverse()], 'accent', 0.35)] : k === 2 ? [area(e1, 'accent', 0.35)] : [poly(e2, 'accent', 4)];
  return scene2(MINI, ...set, poly(e2, 'fixed', 1.2, { dash: true }), pt(mgX0(i), 'given', 6), txt([-2.1, -2.7], MG_TXT[k]!, 14));
};
const MG_VIEW: Box4 = [-4.6, -3.4, 4.6, 3.4];
const mayGo = defineProbe<MgI, number>({
  id: 'stability.sublevel-trap/may-go', concept: 'stability.sublevel-trap', pattern: 'pick-picture', prompt: 'V̇ ≤ 0. Where can the state go?', difficulty: 2,
  generate: (r) => ({ j: r.int(0, MG_AB.length - 1), ang: r.pick([0.4, 1.1, 2.2, 3.6, 4.4, 5.5]), order: r.shuffle([0, 1, 2, 3]) }),
  scene: (i) => { const [a, b] = MG_AB[i.j]!;
    return scene2(MG_VIEW, seg([-4.4, 0], [4.4, 0], 'fixed', 1), seg([0, -3.2], [0, 3.2], 'fixed', 1),
      ...[0.5, 1, 1.5].map((c) => poly(ellipsePts([0, 0], a * Math.sqrt(c / 2), b * Math.sqrt(c / 2)), 'fixed', 1.2)),
      poly(ellipsePts([0, 0], a, b), 'accent', 2.5), ...clipPts(ellipsePts([0, 0], a * Math.sqrt(1.5), b * Math.sqrt(1.5)), MG_VIEW, 'fixed', 1.2),
      pt(mgX0(i), 'given', 7, 'x₀'), txt([-3.4, 3.0], 'V(x₀) = 2', 16, 'accent'), txt([3.4, 3.0], 'V̇ ≤ 0', 18)); },
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => mgCard(i, k)) }),
  truth: (i) => i.order.indexOf(0),
  reveal: (i) => [area(ellipsePts([0, 0], MG_AB[i.j]![0], MG_AB[i.j]![1]), 'truth', 0.25), truthText([3.4, -3.0], 'V ≤ 2: trapped', 18)],
  hints: (i) => { const x0 = mgX0(i); return [
    [ring(x0, 0.45)],
    [note([-3.4, -2.4], "V can't rise", 15)],
    [nudge(x0, [x0[0] * 0.7, x0[1] * 0.7]), nudge(x0, [x0[0] - 0.6 * x0[1] / 2, x0[1] + 0.6 * x0[0] / 2])],
    [note([-3.4, -3.0], 'V(t) ≤ V(x₀)', 15)],
  ]; },
  misconceptions: [
    { test: (p, i) => i.order[p] === 1, hint: () => [note([3.4, 2.3], 'that means climbing V', 14)] },
    { test: (p, i) => i.order[p] === 2, hint: () => [note([3.4, 2.3], 'it need not drop', 14)] },
    { test: (p, i) => i.order[p] === 3, hint: () => [note([3.4, 2.3], 'it may go inside', 14)] },
  ],
});

// V̇ ≤ 0 is known only inside a disk: the largest trap {V ≤ c} must fit inside it.
const LC_CASES: V2[] = [[1, 0.5], [0.5, 1], [2, 1], [1, 2]];
interface LcI { j: number; R: number }
const lcC = ({ j, R }: LcI) => (R / Math.max(...LC_CASES[j]!)) ** 2;
const LC_VIEW: Box4 = [-5.2, -3.8, 5.2, 3.8];
const largestC = defineProbe<LcI, number>({
  id: 'stability.sublevel-trap/largest-c', concept: 'stability.sublevel-trap', pattern: 'set-value', prompt: 'Largest trap {V ≤ c} in the disk?', difficulty: 3,
  generate: (r) => ({ j: r.int(0, 3), R: r.pick([2, 3]) }),
  scene: (i) => { const [p, q] = LC_CASES[i.j]!;
    return scene2(LC_VIEW, circ([0, 0], i.R, 'accent', { fill: true, opacity: 0.12 }), circ([0, 0], i.R, 'accent'), txt([i.R * 0.75 + 0.9, i.R * 0.75 + 0.3], 'V̇ ≤ 0 inside', 14, 'accent'),
      seg([-5, 0], [5, 0], 'fixed', 1), seg([0, -3.6], [0, 3.6], 'fixed', 1), ...[1, 2, 3].map((x): El2 => txt([x, -0.35], String(x), 12, 'fixed')),
      poly(ellipsePts([0, 0], p / 2, q / 2), 'given', 2), txt([p / 2 + 0.3, q / 2 + 0.2], 'V = ¼', 13),
      txt([-3.6, 3.3], `V = (x/${n(p)})² + (y/${n(q)})²`, 16)); },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 0, display: 'slider' }),
  truth: lcC,
  tolerance: 0.15,
  reveal: (i) => { const [p, q] = LC_CASES[i.j]!, s = Math.sqrt(lcC(i)); return [poly(ellipsePts([0, 0], p * s, q * s), 'truth', 3), truthText([-3.6, -3.3], `c = ${n(lcC(i))}`, 18)]; },
  hints: (i) => { const [p, q] = LC_CASES[i.j]!; return [
    [ring(p >= q ? [i.R, 0] : [0, i.R], 0.45)],
    [note([3.6, -2.6], 'whole set inside', 14)],
    [note([3.6, -3.2], 'size grows as √c', 14)],
    [note([-3.6, -2.6], `long axis: ${n(Math.max(p, q))}√c`, 14)],
  ]; },
  misconceptions: [
    { test: (v, i) => Math.abs(v - i.R * i.R) < 0.2 && Math.abs(v - lcC(i)) > 0.2, hint: () => [note([-3.6, 2.6], 'long axis pokes out', 14)] },
    { test: (v, i) => Math.abs(v - (i.R / Math.min(...LC_CASES[i.j]!)) ** 2) < 0.2, hint: () => [note([-3.6, 2.6], 'long axis touches first', 14)] },
    { test: (v, i) => Math.abs(v - i.R / Math.max(...LC_CASES[i.j]!)) < 0.2 && Math.abs(v - lcC(i)) > 0.2, hint: () => [note([-3.6, 2.6], 'size goes as √c', 14)] },
  ],
});

// Tilted level sets inside the ε-circle: the δ-disk sits inside the largest one that fits.
const ED_CASES: V2[] = [[3, 0.5], [4, 0.5], [3, 1 / 3], [3, 2 / 3], [4, 0.75]];
interface EdI { c: number; rot: number }
const edDelta = ({ c }: EdI) => Number((ED_CASES[c]![0] * ED_CASES[c]![1]).toFixed(1));
const ED_VIEW: Box4 = [-5.4, -4.6, 5.4, 4.6];
const edAxisCross = ({ c, rot }: EdI) => { const [e, k] = ED_CASES[c]!; return 1 / Math.sqrt(Math.cos(rot) ** 2 / (e * e) + Math.sin(rot) ** 2 / (e * k) ** 2); };
const epsDelta = defineProbe<EdI, number>({
  id: 'stability.sublevel-trap/eps-delta', concept: 'stability.sublevel-trap', pattern: 'set-value', prompt: 'Largest δ so starts stay inside ε?', difficulty: 4,
  generate: (r) => ({ c: r.int(0, ED_CASES.length - 1), rot: r.pick([30, 45, 60, -30, -45, -60]) * DEG }),
  scene: (i) => { const [e, k] = ED_CASES[i.c]!;
    return scene2(ED_VIEW, seg([-5.2, 0], [5.2, 0], 'fixed', 1), seg([0, -4.4], [0, 4.4], 'fixed', 1), ...[1, 2, 3, 4].map((x): El2 => txt([x, -0.35], String(x), 12, 'fixed')),
      ...[1.2, 2.4, 3.6, 4.8, 6].flatMap((L) => clipPts(ellipsePts([0, 0], L, L * k, i.rot, 96), ED_VIEW, 'fixed', 1.3, { opacity: 0.7 })),
      circ([0, 0], e, 'accent'), txt([e * 0.72 + 0.4, -e * 0.72 - 0.2], 'ε', 20, 'accent'), txt([-3.8, 4.1], 'levels of V', 15), txt([3.8, 4.1], 'V̇ ≤ 0', 17)); },
  widget: (i) => ({ k: 'value', min: 0, max: ED_CASES[i.c]![0], step: 0.1, start: ED_CASES[i.c]![0], display: 'numberline' }),
  truth: edDelta,
  tolerance: 0.1,
  reveal: (i) => { const [e, k] = ED_CASES[i.c]!; return [poly(ellipsePts([0, 0], e, e * k, i.rot, 96), 'truth', 2.5), circ([0, 0], e * k, 'truth', { fill: true, opacity: 0.25 }), truthText([-3.8, -4.1], `δ = ${n(edDelta(i))}`, 18)]; },
  hints: (i) => { const [e, k] = ED_CASES[i.c]!; return [
    [ring([e * Math.cos(i.rot), e * Math.sin(i.rot)], 0.45)],
    [note([-3.8, -3.4], 'largest level inside ε', 14)],
    [poly(ellipsePts([0, 0], e, e * k, i.rot, 96), 'hint', 3)],
    [note([3.8, -4.1], 'disk inside it', 14)],
  ]; },
  misconceptions: [
    { test: (p, i) => Math.abs(p - ED_CASES[i.c]![0]) < 0.15, hint: () => [note([3.8, -3.4], 'some starts escape ε', 14)] },
    { test: (p, i) => Math.abs(p - edAxisCross(i)) < 0.1 && Math.abs(p - edDelta(i)) > 0.15, hint: () => [note([3.8, -3.4], 'use the nearest point', 14)] },
  ],
});

// ═════════════════════════ stability.linearization-inconclusive ═════════════════════════
// ẋ = ±x³: the same flat linearization, opposite fates.
interface CuI { s: number; x0: number }
const CU_S = 4, CU_T = 3, CU_Y = 3, CU_VIEW: Box4 = [-1.6, -1, 13.6, 7];
const cuX = ({ s, x0 }: CuI) => (t: number) => { const d = 1 - 2 * s * x0 * x0 * t; return d <= 0 ? Infinity : x0 / Math.sqrt(d); };
const cuTruth = (i: CuI) => xsOf(0, CU_T, 31).map((t) => Math.min(6, CU_Y * cuX(i)(t)));
const cubicSketch = defineProbe<CuI, number[]>({
  id: 'stability.linearization-inconclusive/cubic', concept: 'stability.linearization-inconclusive', pattern: 'sketch-curve', prompt: 'Sketch x(t) from this start.', difficulty: 3,
  generate: (r) => { const s = r.sign(); return { s, x0: s > 0 ? r.pick([0.5, 0.6]) : r.pick([1, 1.5]) }; },
  scene: (i) => scene2(CU_VIEW, ...tAxes(CU_S * CU_T, -0.2, 6.6, 't', 'x', intTicks(CU_T, CU_S)), ...yTicks([[1.5, '0.5'], [3, '1'], [4.5, '1.5'], [6, '2']]),
    seg([0, CU_Y * i.x0], [12.4, CU_Y * i.x0], 'fixed', 1.5, { dash: true }), txt([10.6, CU_Y * i.x0 + 0.4], 'linearized: flat', 13, 'fixed'),
    pt([0, CU_Y * i.x0], 'accent', 7, 'x₀'), txt([6, 6.6], i.s > 0 ? 'ẋ = x³' : 'ẋ = −x³', 22, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: CU_S * CU_T, samples: 31, yMin: 0, yMax: 6 }),
  truth: cuTruth,
  // the exact solution (not the clamped samples): x = ∞ at t* = 1/(2x₀²) for ẋ = x³, so it ends in an arrow, not a plateau;
  // the other sign from the same x₀ is drawn dashed for contrast
  reveal: (i) => {
    const other: CuI = { s: -i.s, x0: i.x0 }, tStar = (c: CuI) => (c.s > 0 ? 1 / (2 * c.x0 * c.x0) : Infinity), B: Box4 = [0, -0.2, CU_S * CU_T, 6.6];
    const curve = (c: CuI, role: Role, ex: Ex = {}) => plot((X) => CU_Y * cuX(c)(Math.min(X / CU_S, tStar(c) - 1e-6)), 0, Math.min(CU_S * CU_T, CU_S * tStar(c)), B, role, 3, ex, 400);
    const up = (c: CuI, role: Role): El2[] => { const X = CU_S * tStar(c); return X < CU_S * CU_T ? [role === 'truth' ? truthArrow([X, 5.6], [X, 6.9]) : arr([X, 5.6], [X, 6.9], role, 2), txt([X + 0.7, 6.5], '→ ∞', 15, role)] : []; };
    const lastPt = (c: CuI): V2 => { const X = Math.min(CU_S * CU_T, CU_S * tStar(c) - 0.6); return [X, Math.min(6, CU_Y * cuX(c)(X / CU_S))]; };
    const lo = lastPt(other);
    return [...curve(other, 'given', { dash: true, opacity: 0.7 }), ...up(other, 'given'), txt([Math.max(1.2, lo[0] - (other.s > 0 ? 1.2 : 2.4)), lo[1] + (other.s > 0 ? 0.2 : -0.45)], other.s > 0 ? 'ẋ = x³' : 'ẋ = −x³', 14),
      ...curve(i, 'truth'), ...up(i, 'truth'), truthText([9, 5.6], i.s > 0 ? 'blows up' : 'creeps to 0', 18)];
  },
  hints: (i) => [
    [ring([0, CU_Y * i.x0], 0.45)],
    [note([6, 5.4], i.s > 0 ? 'x³ > 0: rises' : '−x³ < 0: falls', 15)],
    [note([6, 4.8], i.s > 0 ? 'faster and faster' : 'slower and slower', 15)],
    [mark([CU_S, cuTruth(i)[10]!], `x(1) = ${n(cuTruth(i)[10]! / CU_Y)}`)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, p.map(() => CU_Y * i.x0)) < 0.72, hint: () => [note([6, 3.8], 'x³ is not zero', 14)] },
    { test: (p, i) => i.s > 0 && last(p) < CU_Y * i.x0 - 0.3, hint: () => [note([6, 3.8], 'x³ > 0 pushes up', 14)] },
    { test: (p, i) => i.s < 0 && last(p) > CU_Y * i.x0 + 0.3, hint: () => [note([6, 3.8], '−x³ pulls down', 14)] },
    { test: (p, i) => i.s < 0 && p[10]! < cuTruth(i)[10]! - 0.8, hint: () => [note([6, 3.8], 'decay slows near 0', 14)] },
  ],
});

// Do these eigenvalues settle the rest point? Not when any sits on the imaginary axis.
const LI_EIGS: { ev: V2[]; ans: number }[] = [
  { ev: [[-1, 0], [-2, 0]], ans: 0 },
  { ev: [[-0.5, 2], [-0.5, -2]], ans: 0 },
  { ev: [[0, 0], [-1, 0]], ans: 1 },
  { ev: [[0, 1.5], [0, -1.5]], ans: 1 },
  { ev: [[0, 2], [0, -2]], ans: 1 },
  { ev: [[1, 0], [-1, 0]], ans: 2 },
  { ev: [[0.5, 1], [0.5, -1]], ans: 2 },
];
const LI_TXT = ['stable', "can't tell", 'unstable'];
const liCard = (k: number): Scene2 => k === 1
  ? scene2(MINI, txt([0, 0.4], '?', 64), txt([0, -2.4], LI_TXT[k]!, 16))
  : scene2(MINI, ...kindEls(k === 0 ? 'sink' : 'source', 0, [-2.4, -2, 2.4, 2.8]), txt([0, -2.5], LI_TXT[k]!, 16));
interface LiI { c: number; order: number[] }
const LI_VIEW: Box4 = [-3.4, -2.8, 3.4, 2.8];
const decides = defineProbe<LiI, number>({
  id: 'stability.linearization-inconclusive/decides', concept: 'stability.linearization-inconclusive', pattern: 'pick-picture', prompt: 'What do these eigenvalues decide?', difficulty: 2,
  generate: (r) => ({ c: r.int(0, LI_EIGS.length - 1), order: r.shuffle([0, 1, 2]) }),
  scene: (i) => scene2(LI_VIEW, { k: 'grid', step: 1, role: 'fixed', opacity: 0.4, labels: 1 }, txt([3.0, -0.35], 'Re', 13, 'fixed'), txt([0.4, 2.6], 'Im', 13, 'fixed'),
    ...LI_EIGS[i.c]!.ev.map((p) => pt(p, 'accent', 8)), txt([-2.0, 2.4], 'eig of ∂f/∂x', 15)),
  widget: (i) => ({ k: 'choice', options: i.order.map(liCard) }),
  truth: (i) => i.order.indexOf(LI_EIGS[i.c]!.ans),
  reveal: (i) => [truthText([-2.0, -2.3], LI_TXT[LI_EIGS[i.c]!.ans]!, 20)],
  hints: (i) => { const ev = LI_EIGS[i.c]!.ev, rm = ev.reduce((b, p) => (p[0] > b[0] ? p : b), ev[0]!); return [
    [ring(rm, 0.4)],
    [note([2.0, 2.0], 'real parts decide', 14)],
    [area([[-3.2, -2.6], [-0.05, -2.6], [-0.05, 2.6], [-3.2, 2.6]], 'hint', 0.12), note([-1.8, 1.6], 'all left: stable', 14)],
    [seg([0, -2.6], [0, 2.6], 'hint', 3), note([1.4, -1.6], 'on the axis?', 14)],
  ]; },
  misconceptions: [
    { test: (p, i) => LI_EIGS[i.c]!.ans === 1 && i.order[p] === 0, hint: () => [note([2.0, 1.4], 'on the axis: undecided', 14)] },
    { test: (p, i) => LI_EIGS[i.c]!.ans === 1 && i.order[p] === 2, hint: () => [note([2.0, 1.4], 'none to the right', 14)] },
    { test: (p, i) => LI_EIGS[i.c]!.ans === 2 && i.order[p] === 1, hint: () => [note([2.0, 1.4], 'one right root decides', 14)] },
    { test: (p, i) => LI_EIGS[i.c]!.ans === 0 && i.order[p] === 1, hint: () => [note([2.0, 1.4], 'all left: it decides', 14)] },
  ],
});

// θ̈ = −sin θ − cθ̇³: the linearization is a frictionless center, yet the swing dies slowly.
interface AmI { c: number; A0: number }
const AM_S = 0.3, AM_T = 40, AM_Y = 3, AM_VIEW: Box4 = [-1.6, -1, 13.6, 5];
const amMemo = new Map<string, number[]>();
const amTruth = ({ c, A0 }: AmI) => {
  const key = `${c}|${A0}`, hit = amMemo.get(key); if (hit) return hit;
  const xs = every(simStates(([th, w]) => [w!, -Math.sin(th!) - c * w! ** 3], [A0, 0], AM_T, 6000), 31)
    .map(([th, w]) => AM_Y * Math.acos(clamp(1 - (0.5 * w! ** 2 + 1 - Math.cos(th!)), -1, 1)));
  amMemo.set(key, xs); return xs;
};
const amplitude = defineProbe<AmI, number[]>({
  id: 'stability.linearization-inconclusive/amplitude', concept: 'stability.linearization-inconclusive', pattern: 'sketch-curve', prompt: 'Sketch the swing size over time.', difficulty: 4,
  generate: (r) => ({ c: r.pick([0.5, 1]), A0: r.pick([1, 1.2]) }),
  scene: (i) => scene2(AM_VIEW, ...tAxes(AM_S * AM_T, -0.2, 4.6, 't', 'A', intTicks(AM_T, AM_S, 10)), ...yTicks([[1.5, '0.5'], [3, '1']]),
    seg([0, AM_Y * i.A0], [12.4, AM_Y * i.A0], 'fixed', 1.5, { dash: true }), txt([9.6, AM_Y * i.A0 + 0.35], 'linearized: no loss', 13, 'fixed'),
    pt([0, AM_Y * i.A0], 'accent', 7, 'A₀'), txt([6.4, 4.6], i.c === 1 ? 'θ̈ = −sin θ − θ̇³' : `θ̈ = −sin θ − ${n(i.c)} θ̇³`, 18, 'accent')),
  widget: () => ({ k: 'sketch', from: 0, to: AM_S * AM_T, samples: 31, yMin: 0, yMax: 4 }),
  truth: amTruth,
  reveal: (i) => [poly(xsOf(0, AM_S * AM_T, 31).map((X, k): V2 => [X, amTruth(i)[k]!]), 'truth', 3), truthText([8, 2.4], 'slow decay', 18)],
  hints: (i) => [
    [ring([0, AM_Y * i.A0], 0.4)],
    [note([6.4, 3.9], 'V̇ = −cθ̇⁴ ≤ 0', 15)],
    [note([6.4, 3.3], 'fast, then slow', 15)],
    [mark([xsOf(0, AM_S * AM_T, 31)[5]!, amTruth(i)[5]!], `A ≈ ${n(amTruth(i)[5]! / AM_Y)}`)],
  ],
  misconceptions: [
    { test: (p, i) => rms(p, p.map(() => AM_Y * i.A0)) < 0.48, hint: () => [note([8, 1.6], 'cubic friction still drains', 14)] },
    { test: (p) => last(p) < 0.15, hint: () => [note([8, 1.6], 'it slows as θ̇ shrinks', 14)] },
  ],
});

export const probes = [
  shiftOrigin, shiftPlane, pickRests, restForAllT, uprightNudge, dampedHanging, pendPortrait, largestDelta, stableNotConv, asymNorm, pickBoth,
  leaveFastest, saddleDistance, pickDelta, whichVaries, basinsUniform, twoWell, pickGlobal, envelope, pickExp, farStart, fitRate,
  pickBowls, lowerBound, pickTimeBowls, pickUnbounded, whichLevel, pickDecrescent, upperBound, bandFalls, sketchVt, vdotValue, vdotWithTime,
  whichPath, pickPairs, deltaVsStart, sketchVFall, pickMap, matchConclusions, closedLevels, whatFollows, twoBowls,
  bandProbe, pickBound, gradientCone, setRate, lopsided, sketchRemainder, zoomLinear, uniformRatio, eigBehavior, linearSketch, localOnly, nonlinearVerdict, pendBasin, largestLevel,
  polesMove, sketchQ, criticalB, grazePoint, sketchEnergy, setEps, pickTilted, sketchSkew,
  pickPassive, sketchIntegral, vdotZeroSet, cycleRadius, pickLimit, pickRegions, pickSets, restEnd, pickApplies,
  arrowOnLine, flatSpring, mayGo, largestC, epsDelta, cubicSketch, decides, amplitude,
];
void solve; void eig2; void sum; void scramble; void truthArrow;
