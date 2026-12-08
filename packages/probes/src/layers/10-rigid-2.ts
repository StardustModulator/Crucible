// Chapter 2, part 2: the exponential of a skew matrix, Rodrigues, axis–angle, Euler angles
// and quaternions. Every probe is a picture of frames turning and points being carried.
import {
  defineProbe, scene2, scene3, ring, nudge, note, mark, ring3, nudge3, note3, box,
  truthPoint, truthArrow, truthText, shuffled, scramble, n, PI, DEG, v3,
  type El2, type El3, type V2, type V3, type Role, type Rng, type Scene2, type Scene3, type ProbeDef,
} from '../kit.ts';
import {
  rotX, rotY, rotZ, mul, mulV, transpose, homog, identity, expSO3, logSO3, rotationAngle, trace, hat,
  cross, dot, norm, scale, add, sub, normalize, qmul, qconj, qFromAxisAngle, qRotate, qToR, wrap, angleDiff,
  eulerZYZ, eulerZYX, rotOf, type Mat, type M, type Quat,
} from '@crucible/math';

// ═════════════ shared helpers ═════════════
type Ax = 'x' | 'y' | 'z';
const AXES: readonly Ax[] = ['x', 'y', 'z'];
const E: Record<Ax, V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const O3: V3 = [0, 0, 0];
const I3: M = identity(3);
const rAx = (ax: Ax, deg: number): M => (ax === 'x' ? rotX(deg * DEG) : ax === 'y' ? rotY(deg * DEG) : rotZ(deg * DEG));
const P3 = (x: readonly number[]): V3 => [x[0]!, x[1]!, x[2]!];
const add3 = (a: readonly number[], b: readonly number[]): V3 => P3(add(a, b));
const sc3 = (a: readonly number[], s: number): V3 => P3(scale(a, s));
const rot3 = (R: Mat, p: readonly number[]): V3 => P3(mulV(R, p));
const colsOf = (R: Mat): [V3, V3, V3] => [0, 1, 2].map((j) => P3([R[0]![j]!, R[1]![j]!, R[2]![j]!])) as [V3, V3, V3];
const rnd = (x: number, d = 2) => Number(x.toFixed(d)) + 0;
const fmtV = (v: readonly number[], d = 2) => `(${v.map((x) => n(Math.abs(x) < 5e-3 ? 0 : rnd(x, d), d)).join(', ')})`;
const angDeg = (R: Mat) => rotationAngle(R) / DEG;
const rotErr = (A: Mat, B: Mat) => rotationAngle(mul(transpose(A), B)) / DEG;
const SUP: Record<string, string> = { 0: '⁰', 1: '¹', 2: '²', 3: '³', 4: '⁴', 5: '⁵', 6: '⁶', 7: '⁷', 8: '⁸', 9: '⁹', '-': '⁻' };
const sup = (k: number) => String(k).split('').map((c) => SUP[c] ?? c).join('');
const degS = (d: number) => `${n(d)}°`;
const sgnDeg = (d: number) => `${d > 0 ? '+' : ''}${n(d)}°`;
const axName = (w: readonly number[]) => {
  const k = w.findIndex((x) => Math.abs(Math.abs(x) - 1) < 1e-9);
  return k >= 0 && w.filter((x) => Math.abs(x) > 1e-9).length === 1 ? `${w[k]! < 0 ? '−' : ''}${'xyz'[k]}` : fmtV(w);
};

// ── 2D ──
const seg = (a: V2, b: V2, role: Role = 'given', width = 2, dash = false): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const arr = (from: V2, to: V2, role: Role = 'given', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const pt = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const circ = (c: V2, r: number, role: Role = 'fixed', dash = false): El2 => ({ k: 'circle', c, r, role, ...(dash ? { dash } : {}) });
const arc = (c: V2, r: number, a0: number, a1: number, role: Role = 'given'): El2 => ({ k: 'arc', c, r, a0, a1, role });
const add2 = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const pol = (r: number, t: number, c: V2 = [0, 0]): V2 => [c[0] + r * Math.cos(t), c[1] + r * Math.sin(t)];
const rot2v = (v: V2, t: number): V2 => [v[0] * Math.cos(t) - v[1] * Math.sin(t), v[0] * Math.sin(t) + v[1] * Math.cos(t)];
/** A curved arrow from angle a0 to a1 on a circle (head at a1). */
const curl = (c: V2, r: number, a0: number, a1: number, role: Role = 'given', label?: string): El2[] => {
  const s = Math.sign(a1 - a0) || 1, back = a1 - s * Math.min(0.25, Math.abs(a1 - a0) * 0.3);
  return [arc(c, r, Math.min(a0, back), Math.max(a0, back), role), arr(pol(r, back, c), pol(r, a1, c), role, label)];
};
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'hint', fill = false): El2 =>
  ({ k: 'polyline', pts: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true, role, fill, width: 2 });
/** A matrix drawn cell by cell so hints can ring single entries. Top-left at `at`. */
interface Mx { at: V2; dx: number; dy: number; rows: number; cols: number }
const mxCell = (m: Mx, i: number, j: number): V2 => [m.at[0] + (j + 0.5) * m.dx, m.at[1] - (i + 0.5) * m.dy];
const mxEls = (m: Mx, vals: readonly (readonly (number | string)[])[], role: Role = 'given', size = 17, d = 2): El2[] => {
  const h = m.rows * m.dy, w = m.cols * m.dx, [x, y] = m.at;
  const br = (x0: number, s: number): El2 => ({ k: 'polyline', pts: [[x0 + s * 0.12, y], [x0, y], [x0, y - h], [x0 + s * 0.12, y - h]], role, width: 1.6 });
  return [br(x, 1), br(x + w, -1), ...vals.flatMap((row, i) => row.map((v, j) => txt(mxCell(m, i, j), typeof v === 'number' ? n(rnd(v, d) + 0, d) : v, role, size)))];
};
const mx = (at: V2, rows: number, cols: number, dx = 0.85, dy = 0.5): Mx => ({ at, dx, dy, rows, cols });
/** Plot frame for sketches: x-axis on y = 0 from x0 to x1, y from y0 to y1, with ticks. */
const plotAxes = (x0: number, x1: number, y0: number, y1: number, xt: [number, string][], yt: [number, string][], xl: string, yl: string): El2[] => [
  seg([x0, 0], [x1 + 0.25, 0], 'fixed', 1.4), seg([x0, y0], [x0, y1], 'fixed', 1.4),
  ...xt.flatMap(([x, s]): El2[] => [seg([x, -0.08], [x, 0.08], 'fixed', 1.2), txt([x, y0 < -0.3 ? y0 - 0.25 : -0.3], s, 'fixed', 13)]),
  ...yt.flatMap(([y, s]): El2[] => [seg([x0 - 0.08, y], [x0 + 0.08, y], 'fixed', 1.2), seg([x0, y], [x1, y], 'fixed', 0.6, true), txt([x0 - 0.4, y], s, 'fixed', 13)]),
  txt([x1 + 0.45, 0.25], xl, 'fixed', 15), txt([x0, y1 + 0.3], yl, 'given', 16),
];
const samples = (from: number, to: number, k: number, f: (x: number) => number) => Array.from({ length: k }, (_, i) => f(from + ((to - from) * i) / (k - 1)));
const rms = (p: readonly number[], q: readonly number[]) => Math.sqrt(p.reduce((s, x, i) => s + (x - q[i]!) ** 2, 0) / p.length);

// ── 3D ──
const floor3 = (size = 4): El3 => ({ k: 'floor', size, step: 0.5 });
const ar3 = (from: V3, to: V3, role: Role = 'given', label?: string, width = 3): El3 => ({ k: 'arrow3', from, to, role, width, ...(label ? { label } : {}) });
const pt3 = (at: V3, role: Role = 'given', label?: string, size = 0.07): El3 => ({ k: 'point3', at, role, size, ...(label ? { label } : {}) });
const seg3 = (a: V3, b: V3, role: Role = 'hint', dash = false, width = 2.5): El3 => ({ k: 'segment3', a, b, role, width, ...(dash ? { dash } : {}) });
const path3 = (pts: readonly V3[], role: Role = 'hint', closed = false): El3 => ({ k: 'path3', pts, role, closed });
const t3 = (at: V3, text: string, role: Role = 'given'): El3 => ({ k: 'text3', at, text, role });
const line3 = (dir: readonly number[], role: Role = 'accent', length = 4.4, point: V3 = O3): El3 => ({ k: 'axis3', point, dir: P3(dir), length, role });
const fr3 = (R: Mat, role: Role = 'given', label?: string, len = 1, p: V3 = O3): El3 => ({ k: 'frame3', g: homog(R, p), len, role, ...(label ? { label } : {}) });
/** Three labelled axis arrows of a frame (colours x/y/z, or one role for all). */
const axes3 = (R: Mat, len = 1, role?: Role, names: readonly string[] = ['x', 'y', 'z'], o: V3 = O3, width = 3): El3[] =>
  colsOf(R).map((c, j) => ar3(o, add3(o, sc3(c, len)), role ?? AXES[j]!, names[j], width));
/** The path a point takes when turned about axis w (through the origin) from angle 0 to th (radians). */
const turnPath = (w: readonly number[], p: readonly number[], th: number, k = 28): V3[] => Array.from({ length: k + 1 }, (_, i) => rot3(expSO3(normalize(w), (th * i) / k), p));
/** A small curl arrow about axis w at its tip: shows the positive turning sense. */
const curl3 = (w: readonly number[], at: number, r = 0.35, role: Role = 'accent', sense = 1): El3[] => {
  const u = normalize(w), a = Math.abs(u[2]!) < 0.9 ? cross(u, [0, 0, 1]) : cross(u, [1, 0, 0]), p0 = sc3(normalize(a), r), c = sc3(u, at);
  const pts = turnPath(u, p0, sense * 1.6 * PI, 24).map((q) => add3(q, c));
  return [path3(pts.slice(0, -2), role), ar3(pts[pts.length - 3]!, pts[pts.length - 1]!, role, undefined, 2.5)];
};
type View3 = { distance: number; target: V3; yaw: number; pitch: number };
const CAM: View3 = { distance: 6.2, target: [0, 0, 0.35], yaw: 0.5, pitch: 0.4 };
const cam = (o: Partial<View3> = {}): View3 => ({ ...CAM, ...o });
/** The world point that shows at screen offset (sx, sy) ∈ [−1, 1]² of a 3D view (main stage, ~2.2 : 1). */
function scr(v: View3, sx: number, sy: number): V3 {
  const h = v.distance * Math.tan(20 * DEG), y = v.yaw, p = v.pitch;
  const right = [-Math.sin(y), Math.cos(y), 0], up = [-Math.sin(p) * Math.cos(y), -Math.sin(p) * Math.sin(y), Math.cos(p)];
  return add3(add3(v.target, sc3(right, sx * h * 2.1)), sc3(up, sy * h));
}
/** Screen-anchored labels: a left column for hint notes, a right column for given read-outs. */
const tagL = (v: View3, row: number, text: string, role: Role = 'hint'): El3 => t3(scr(v, -0.93, 0.8 - row * 0.17), text, role);
const tagR = (v: View3, row: number, text: string, role: Role = 'given'): El3 => t3(scr(v, 0.5, 0.8 - row * 0.17), text, role);
const CARD: View3 = { distance: 3.7, target: [0, 0, 0.3], yaw: 0.5, pitch: 0.4 };
const card3 = (els: (El3 | false | null | undefined)[], o: Partial<View3> = {}): Scene3 => scene3(els, { ...CARD, ...o });
const card2 = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 => scene2(view, ...els);
/** Every product of two quarter/half turns about different fixed axes: 120° and 180° spins about diagonals. */
const TWO_TURNS: { a: Ax; al: number; b: Ax; be: number }[] = AXES.flatMap((a) => AXES.filter((b) => b !== a).flatMap((b) =>
  [90, -90].flatMap((al) => [90, -90, 180].map((be) => ({ a, al, b, be })))));
const twoR = (t: { a: Ax; al: number; b: Ax; be: number }) => mul(rAx(t.a, t.al), rAx(t.b, t.be));
/** A pool of "nice" rotations: single-axis turns and two-turn products (all reachable with 15° buttons). */
function niceR(r: Rng, kinds: ('one' | 'two')[] = ['one', 'two']): M {
  if (r.pick(kinds) === 'one') return rAx(r.pick(AXES), r.pick([45, 60, 90, 120, 135, -45, -60, -90, -120]));
  return twoR(r.pick(TWO_TURNS));
}
const isFrameClose = (P: Mat, R: Mat, deg = 12) => rotErr(rotOf(P), R) <= deg;
const mirror = (R: Mat, k: number): M => R.map((row) => row.map((x, j) => (j === k ? -x : x)));

export const probes: ProbeDef[] = [];

// ═════════════ rigid.so3-algebra ═════════════
/** The hat of a vector lying in the xy-plane. */
const hatRows = (w: readonly number[]) => hat(w).map((r) => r.map((x) => rnd(x, 2)));
{
  type I = { a: V2; b: V2 };
  const MA = mx([5.6, 3.2], 3, 3, 0.95, 0.55), MB = mx([5.6, 0.5], 3, 3, 0.95, 0.55);
  const mxCentre = (m: Mx): V2 => [m.at[0] + (m.cols * m.dx) / 2, m.at[1] - (m.rows * m.dy) / 2];
  const base = ({ a, b }: I): El2[] => [
    ...[-3, -2, -1, 1, 2, 3].flatMap((k): El2[] => [seg([k, -3.3], [k, 3.3], 'fixed', 0.7), seg([-3.3, k], [3.3, k], 'fixed', 0.7)]),
    arr([-3.4, 0], [3.5, 0], 'x', 'x', 1.4), arr([0, -3.4], [0, 3.5], 'y', 'y', 1.4),
    txt([4.9, 3.2 - 0.82], 'â =', 'given', 20), ...mxEls(MA, hatRows([a[0], a[1], 0])),
    txt([4.9, 0.5 - 0.82], 'b̂ =', 'given', 20), ...mxEls(MB, hatRows([b[0], b[1], 0])),
    arr([0, 0], a, 'given', 'a', 3),
    txt([7.0, -2.6], 'arrow of â + b̂ ?', 'accent', 20),
  ];
  probes.push(defineProbe<I, V2>({
    id: 'rigid.so3-algebra/sum-arrow', concept: 'rigid.so3-algebra', pattern: 'place-vector', prompt: 'Draw the arrow of â + b̂.', difficulty: 2,
    generate: (r) => {
      for (;;) {
        const a: V2 = [r.int(-2, 2), r.int(-2, 2)], b: V2 = [r.int(-2, 2), r.int(-2, 2)], s = [a[0] + b[0], a[1] + b[1]];
        if (norm(a) < 1 || norm(b) < 1 || norm(s) < 1 || Math.abs(s[0]!) > 3 || Math.abs(s[1]!) > 3) continue;
        if (Math.abs(a[0] * b[1] - a[1] * b[0]) < 1e-9) continue;
        return { a, b };
      }
    },
    scene: (i) => scene2([-4.2, -3.7, 11.4, 3.7], ...base(i)),
    widget: () => ({ k: 'vector', from: [0, 0], start: [-1.5, -2.5], snap: 0.5 }),
    truth: ({ a, b }) => [a[0] + b[0], a[1] + b[1]],
    tolerance: 0.2,
    reveal: ({ a, b }) => [arr(a, [a[0] + b[0], a[1] + b[1]], 'truth', 'b', 2), truthArrow([0, 0], [a[0] + b[0], a[1] + b[1]], 'a + b')],
    hints: ({ a, b }) => {
      const s: V2 = [a[0] + b[0], a[1] + b[1]];
      return [
        [box(mxCentre(MB), MB.cols * MB.dx + 0.35, MB.rows * MB.dy + 0.3)],
        [ring(mxCell(MB, 2, 1), 0.3), note([mxCell(MB, 2, 1)[0] + 0.05, mxCell(MB, 2, 1)[1] - 0.55], 'b₁', 14), ring(mxCell(MB, 0, 2), 0.3), note([mxCell(MB, 0, 2)[0] + 0.55, mxCell(MB, 0, 2)[1] + 0.1], 'b₂', 14)],
        [rect(s[0] - 0.9 + 0.25, s[1] - 0.9 - 0.2, s[0] + 0.9 + 0.25, s[1] + 0.9 - 0.2, 'hint', true)],
        [arr(a, s, 'hint', 'b', 2.5)],
      ];
    },
    misconceptions: [
      { test: (p, { a, b }) => Math.hypot(p[0] - a[0] + b[0], p[1] - a[1] + b[1]) < 0.3, hint: () => [note([7.0, -3.3], 'add b, not subtract', 15)] },
      { test: (p, { a, b }) => Math.hypot(p[0] + a[0] + b[0], p[1] + a[1] + b[1]) < 0.3, hint: () => [note([7.0, -3.3], 'b₁ sits at row 3', 15)] },
      { test: (p, { b }) => Math.hypot(p[0] - b[0], p[1] - b[1]) < 0.3, hint: () => [note([7.0, -3.3], 'add a as well', 15)] },
    ],
  }));
}
{
  type I = { nn: number; vals: number[][] };
  const at = (nn: number): Mx => mx([0.6, 0.6 + nn * 0.55], nn, nn, 1.15, 0.8);
  probes.push(defineProbe<I, number>({
    id: 'rigid.so3-algebra/free-entries', concept: 'rigid.so3-algebra', pattern: 'count', prompt: 'How many numbers can you choose freely?', difficulty: 2,
    generate: (r) => {
      const nn = r.pick([2, 3, 3, 4]);
      const vals = Array.from({ length: nn }, () => new Array(nn).fill(0) as number[]);
      for (let i = 0; i < nn; i++) for (let j = i + 1; j < nn; j++) { const v = r.sign() * r.int(1, 5); vals[i]![j] = v; vals[j]![i] = -v; }
      return { nn, vals };
    },
    scene: ({ nn, vals }) => scene2([-0.6, -2.8, 11.4, 3.2],
      ...mxEls(at(nn), vals, 'given', 21),
      txt([7.6, 2.0], 'Aᵀ = −A', 'given', 30), txt([7.6, 1.0], `${nn} × ${nn} skew`, 'given', 18),
      txt([7.6, -0.4], 'free numbers?', 'accent', 22)),
    widget: () => ({ k: 'count', max: 16, start: 0 }),
    truth: ({ nn }) => (nn * (nn - 1)) / 2,
    reveal: ({ nn }) => [
      ...Array.from({ length: nn }, (_, i) => Array.from({ length: nn }, (_, j) => j)).flatMap((row, i) => row.filter((j) => j > i).map((j): El2 => ({ k: 'circle', c: mxCell(at(nn), i, j), r: 0.3, role: 'truth' }))),
      truthText([7.6, -1.5], `${(nn * (nn - 1)) / 2} free`, 22),
    ],
    hints: ({ nn }) => {
      const m = at(nn);
      return [
        Array.from({ length: nn }, (_, i) => ring(mxCell(m, i, i), 0.28)),
        [note([m.at[0] + (nn * m.dx) / 2, m.at[1] - nn * m.dy - 0.45], 'mirror, flip sign', 15), seg([m.at[0] + 0.1, m.at[1] - 0.05], [m.at[0] + nn * m.dx - 0.1, m.at[1] - nn * m.dy + 0.05], 'hint', 2.5, true)],
        Array.from({ length: nn }, (_, i) => Array.from({ length: i }, (_, j) => note(mxCell(m, i, j), '✕', 26))).flat(),
        [box([m.at[0] + ((nn + 1) * m.dx) / 2, mxCell(m, 0, 0)[1]], (nn - 1) * m.dx + 0.2, m.dy + 0.05), note([m.at[0] + nn * m.dx + 0.9, mxCell(m, 0, 0)[1]], `row 1: ${nn - 1}`, 14)],
      ];
    },
    misconceptions: [
      { test: (p, { nn }) => p === nn * nn, hint: () => [note([7.6, -2.3], 'diagonal must be 0', 15)] },
      { test: (p, { nn }) => p === (nn * (nn + 1)) / 2, hint: () => [note([7.6, -2.3], 'diagonal is forced', 15)] },
      { test: (p, { nn }) => p === nn * (nn - 1) && nn > 2, hint: () => [note([7.6, -2.3], 'below copies above', 15)] },
    ],
  }));
}
{
  type I = { k: number; s: number; opts: number[][]; answer: number };
  const MV = cam({ distance: 6 });
  probes.push(defineProbe<I, number>({
    id: 'rigid.so3-algebra/match-axis', concept: 'rigid.so3-algebra', pattern: 'pick-picture', prompt: 'Which matrix is ω̂?', difficulty: 2,
    generate: (r) => {
      const k = r.int(0, 2), s = r.pick([1, -1, 2]), w = [0, 0, 0]; w[k] = s;
      const others = [0, 1, 2].filter((j) => j !== k).map((j) => { const u = [0, 0, 0]; u[j] = s; return u; });
      const { options, answer } = shuffled(r, w, [scale(w, -1), ...others]);
      return { k, s, opts: options, answer };
    },
    scene: ({ k, s }) => {
      const w = [0, 0, 0]; w[k] = s;
      return scene3([floor3(4), ...axes3(I3, 1.1, 'fixed'), ar3(O3, sc3(w, 1.25), 'accent', `ω = ${fmtV(w)}`, 4), tagR(MV, 0, 'ω̂ = ?', 'accent')], MV);
    },
    widget: ({ opts }) => ({ k: 'choice', options: opts.map((w) => card2([-1.75, -1.0, 1.75, 1.0], ...mxEls(mx([-1.3, 0.78], 3, 3, 0.87, 0.52), hatRows(w), 'given', 17))) }),
    truth: ({ answer }) => answer,
    reveal: ({ k, s }) => { const w = [0, 0, 0]; w[k] = s; const nx = E[AXES[(k + 1) % 3]!]; return [ar3(O3, sc3(cross(w, nx), 1.1), 'truth', `ω̂${AXES[(k + 1) % 3]} = ω × ${AXES[(k + 1) % 3]}`)]; },
    hints: ({ k, s }) => {
      const w = [0, 0, 0]; w[k] = s;
      const j = (k + 1) % 3, c = cross(w, E[AXES[j]!]);
      return [
        [ring3(sc3(w, 1.25), 0.22)],
        [tagL(MV, 0, 'ω̂ v = ω × v')],
        [ar3(O3, E[AXES[j]!], 'hint', AXES[j]!, 4), ar3(O3, sc3(c, 1.1), 'hint', `ω × ${AXES[j]}`, 4)],
        [tagL(MV, 1, `column ${j + 1} = ${fmtV(c)}`)],
      ];
    },
    misconceptions: [{ test: (p, i) => norm(add(i.opts[p]!, (() => { const w = [0, 0, 0]; w[i.k] = i.s; return w; })())) < 1e-9, hint: () => [tagL(MV, 2, 'that is −ω̂: flip')] }],
  }));
}

// ═════════════ rigid.hat-powers ═════════════
{
  type I = { a: V3; x: V3 };
  const SV = cam();
  const parts = ({ a, x }: I) => { const along = sc3(a, dot(a, x)); return { foot: along, perp: P3(sub(x, along)) }; };
  probes.push(defineProbe<I, V3>({
    id: 'rigid.hat-powers/square-point', concept: 'rigid.hat-powers', pattern: 'place-point', prompt: 'Where does â² send x?', difficulty: 3,
    generate: (r) => {
      const ax = r.pick(AXES), a = sc3(E[ax], r.sign());
      for (;;) {
        const x: V3 = [r.pick([-1, -0.5, 0.5, 1]), r.pick([-1, -0.5, 0.5, 1]), r.pick([0.5, 1])];
        const along = dot(a, x), perp = norm(sub(x, scale(a, along)));
        if (perp >= 0.7 && Math.abs(along) >= 0.5) return { a, x };
      }
    },
    scene: (i) => {
      const { foot } = parts(i);
      return scene3([floor3(4), ...axes3(I3, 1.5, 'fixed', ['x', 'y', 'z'], O3, 1.5), line3(i.a), ar3(O3, i.a, 'accent', 'a', 4),
        ar3(O3, i.x, 'given', 'x', 2), pt3(i.x), seg3(i.x, foot, 'fixed', true, 2), pt3(foot, 'fixed', undefined, 0.04),
        tagR(SV, 0, '‖a‖ = 1'), tagR(SV, 1, 'â² x = ?', 'accent')], SV);
    },
    widget: () => ({ k: 'point3', start: [0, 0, 1.6], snap: 0.05 }),
    truth: ({ a, x }) => rot3(mul(hat(a), hat(a)), x),
    tolerance: 0.2,
    reveal: (i) => [ar3(O3, rot3(mul(hat(i.a), hat(i.a)), i.x), 'truth', 'â²x = −x⊥', 3)],
    hints: (i) => {
      const { foot, perp } = parts(i), r0 = norm(perp), u = normalize(perp), v = cross(i.a, u);
      return [
        [seg3(foot, i.x, 'hint', false, 5), note3(add3(foot, sc3(perp, 0.5)), 'x⊥')],
        [tagL(SV, 0, 'lose a-part, flip')],
        [path3(Array.from({ length: 33 }, (_, k) => add3(sc3(u, r0 * Math.cos((2 * PI * k) / 32)), sc3(v, r0 * Math.sin((2 * PI * k) / 32)))), 'hint', true)],
        [ar3(O3, rot3(hat(i.a), i.x), 'hint', 'âx = a × x', 3)],
      ];
    },
    misconceptions: [
      { test: (p, i) => norm(sub(p, parts(i).perp)) < 0.25, hint: () => [tagL(SV, 1, 'â² flips it')] },
      { test: (p, i) => norm(add(p, i.x)) < 0.25, hint: () => [tagL(SV, 1, 'a-part vanishes')] },
      { test: (p, i) => norm(sub(p, rot3(hat(i.a), i.x))) < 0.25, hint: () => [tagL(SV, 1, 'that is â once')] },
    ],
  }));
}
{
  type I = { r0: number; ph: number; k: number };
  const xOf = ({ r0, ph }: I): V2 => pol(r0, ph * DEG);
  probes.push(defineProbe<I, V2>({
    id: 'rigid.hat-powers/spiral', concept: 'rigid.hat-powers', pattern: 'place-vector', prompt: 'Draw âᵏ x for x ⟂ a.', difficulty: 2,
    generate: (r) => ({ r0: r.pick([2, 2.4]), ph: r.pick([0, 30, 60, 120, 150, 210, 240, 300, 330]), k: r.pick([3, 4, 5, 6, 7]) }),
    scene: (i) => {
      const x = xOf(i), ax = rot2v(x, PI / 2);
      return scene2([-6.8, -3.1, 6.8, 3.1],
        circ([0, 0], i.r0, 'fixed', true), pt([0, 0], 'given', undefined, 4),
        arr([0, 0], x, 'given', 'x', 3), arr([0, 0], ax, 'accent', 'âx', 3),
        txt([-5.0, 2.3], 'a ⊙ (unit)', 'given', 18), txt([-5.0, 1.4], 'x ⟂ a', 'given', 18),
        txt([4.9, 2.3], `â${sup(i.k)} x = ?`, 'accent', 26));
    },
    widget: () => ({ k: 'vector', from: [0, 0], start: [0.8, -0.6], snap: 0.1 }),
    truth: (i) => rot2v(xOf(i), (i.k * PI) / 2),
    tolerance: 0.3,
    reveal: (i) => [truthArrow([0, 0], rot2v(xOf(i), (i.k * PI) / 2), `â${sup(i.k)}x`)],
    hints: (i) => {
      const x = xOf(i), t0 = i.ph * DEG;
      return [
        [ring(rot2v(x, PI / 2), 0.35)],
        [...curl([0, 0], i.r0 * 0.55, t0 + 0.15, t0 + PI / 2 - 0.15, 'hint'), note(pol(i.r0 * 0.55 + 0.6, t0 + PI / 4), '+90° each', 15)],
        [note([4.9, 1.4], 'â⁴ x = x', 18)],
        [arr([0, 0], rot2v(x, PI), 'hint', 'â²x = −x', 3)],
      ];
    },
    misconceptions: [
      { test: (p, i) => norm(sub(p, rot2v(xOf(i), (-i.k * PI) / 2))) < 0.3 && i.k % 2 === 1, hint: () => [note([4.9, -2.3], 'a faces you: CCW', 15)] },
      { test: (p, i) => norm(sub(p, rot2v(xOf(i), ((i.k - 1) * PI) / 2))) < 0.3, hint: () => [note([4.9, -2.3], 'count all k turns', 15)] },
    ],
  }));
}
{
  // a is given as a vector: the learner computes ‖a‖² and sees that two more hats turn by 180° and scale by ‖a‖².
  type I = { a: V3 };
  const POOL: V3[] = [[0, 0, 2], [1, 2, 2], [0, 1.5, 2], [1, 1, 0], [0, 1, 2], [1, 0, 1], [2, 1, 2], [2, 0, 1]];
  const O: V2 = [-1.6, -0.5], U = 0.9;
  const sq = ({ a }: I) => rnd(dot(a, a), 4);
  const len = (i: I) => Math.sqrt(sq(i));
  const up = (i: I): V2 => [O[0], O[1] + len(i) * U];
  probes.push(defineProbe<I, number>({
    id: 'rigid.hat-powers/cube-factor', concept: 'rigid.hat-powers', pattern: 'set-value', prompt: 'â³ = c · â. What is c?', difficulty: 3,
    generate: (r) => ({ a: r.pick(POOL) }),
    scene: (i) => scene2([-6.2, -2.9, 7.4, 3.2],
      pt(O, 'given', undefined, 4), arr(O, [O[0] + U, O[1]], 'given', 'x', 3), arr(O, up(i), 'accent', 'âx', 3),
      txt([-4.6, 2.5], 'a ⊙, x ⟂ a', 'given', 16), txt([-4.6, 1.8], '‖x‖ = 1', 'given', 16),
      txt([4.6, 2.2], `a = ${fmtV(i.a)}`, 'given', 24), txt([4.6, 0.9], 'â³ = c · â', 'given', 24), txt([4.6, -0.4], 'c = ?', 'accent', 26)),
    widget: () => ({ k: 'value', min: -10, max: 10, step: 0.25, start: 0, display: 'slider' }),
    truth: (i) => -sq(i),
    reveal: (i) => [truthText([4.6, -1.7], `c = −‖a‖² = −${n(sq(i))}`, 22),
      arr(O, [O[0] - Math.min(sq(i) * U, 4.4), O[1]], 'fixed', 'â²x', 2),
      arr(O, [O[0], O[1] - 2.1], 'truth', `â³x = −${n(sq(i))} âx`, 3)],
    hints: (i) => [
      [box([4.6, 2.2], 3.6, 0.8)],
      [...curl(O, 0.5, 0.15, PI / 2 - 0.15, 'hint'), note([O[0] + 1.6, O[1] + 1.1], 'turn 90°, × ‖a‖', 15)],
      [note([4.6, -1.7], '‖a‖² = a₁² + a₂² + a₃²', 15), note([4.6, -2.4], 'c is negative', 15)],
      [arr(O, [O[0] - Math.min(sq(i) * U, 4.4), O[1]], 'hint', 'â²x = −‖a‖² x', 3)],
    ],
    misconceptions: [
      { test: (p, i) => Math.abs(p - sq(i)) < 0.2, hint: () => [note([0.6, 2.7], 'two more turns: flip', 15)] },
      { test: (p, i) => Math.abs(p + len(i)) < 0.2 && Math.abs(len(i) - sq(i)) > 0.3, hint: () => [note([0.6, 2.7], 'two extra â: ‖a‖²', 15)] },
      { test: (p, i) => Math.abs(p + sq(i) * len(i)) < 0.2 && sq(i) * len(i) <= 10, hint: () => [note([0.6, 2.7], 'â³ vs â: two more', 15)] },
      { test: (p, i) => Math.abs(p + i.a.reduce((s, x) => s + Math.abs(x), 0)) < 0.2 && Math.abs(i.a.reduce((s, x) => s + Math.abs(x), 0) - sq(i)) > 0.3, hint: () => [note([0.6, 2.7], 'square each entry', 15)] },
    ],
  }));
}

// ═════════════ rigid.rodrigues ═════════════
{
  type I = { r0: number; ph: number; h: number; th: number };
  const V = cam({ distance: 6, target: [0, 0, 0.6] });
  const W: V3 = [0, 0, 1];
  const xOf = ({ r0, ph, h }: I): V3 => [r0 * Math.cos(ph * DEG), r0 * Math.sin(ph * DEG), h];
  const parts = (i: I) => { const x = xOf(i), wx = rot3(hat(W), x), wwx = rot3(mul(hat(W), hat(W)), x); return { x, wx, wwx }; };
  probes.push(defineProbe<I, V3>({
    id: 'rigid.rodrigues/place-point', concept: 'rigid.rodrigues', pattern: 'place-point', prompt: 'Where does e^(ω̂θ) carry x?', difficulty: 3,
    generate: (r) => ({ r0: r.pick([1, 1.5]), ph: r.pick([0, 45, 90, 135, 180, 225, 270, 315]), h: r.pick([0.5, 1]), th: r.pick([30, 60, 90, 120, 150, -60, -90]) }),
    scene: (i) => {
      const { x, wx, wwx } = parts(i);
      return scene3([floor3(4), ...axes3(I3, 1.2, 'fixed', ['x', 'y', ''], O3, 1.5), line3(W, 'accent', 5), ar3([0, 0, 1.9], [0, 0, 2.2], 'accent', 'ω'),
        pt3(x, 'given', 'x', 0.08), pt3([0, 0, i.h], 'fixed', undefined, 0.04),
        ar3(x, add3(x, wx), 'given', 'ω̂x', 2.5), ar3(x, add3(x, wwx), 'given', 'ω̂²x', 2.5),
        tagR(V, 0, `θ = ${sgnDeg(i.th)}`, 'accent'), tagR(V, 1, 'ω unit, up')], V);
    },
    widget: (i) => ({ k: 'point3', start: add3(xOf(i), [0, 0, 0.8]), snap: 0.05 }),
    truth: (i) => rot3(expSO3(W, i.th * DEG), xOf(i)),
    tolerance: 0.2,
    reveal: (i) => [pt3(rot3(expSO3(W, i.th * DEG), xOf(i)), 'truth', 'e^(ω̂θ)x', 0.1), path3(turnPath(W, xOf(i), i.th * DEG), 'truth')],
    hints: (i) => {
      const { x, wx, wwx } = parts(i), s = Math.sin(i.th * DEG), c1 = 1 - Math.cos(i.th * DEG);
      return [
        [ring3([0, 0, i.h], 0.2), tagL(V, 0, 'x circles ω')],
        [nudge3(x, add3(x, sc3(normalize(wx), Math.sign(s) * 0.6))), tagL(V, 1, 'x + sin θ ω̂x + …')],
        [path3(turnPath(W, x, 2 * PI, 40), 'hint', true)],
        [pt3(add3(x, sc3(wx, s)), 'hint', `+ ${n(rnd(s))} ω̂x`, 0.06), tagL(V, 2, `then + ${n(rnd(c1))} ω̂²x`)],
      ];
      void wwx;
    },
    misconceptions: [
      { test: (p, i) => norm(sub(p, rot3(expSO3(W, -i.th * DEG), xOf(i)))) < 0.2, hint: () => [tagL(V, 3, 'θ > 0 turns along ω̂x')] },
      { test: (p, i) => { const { x, wx } = parts(i); return norm(sub(p, add3(x, sc3(wx, Math.sin(i.th * DEG))))) < 0.2; }, hint: () => [tagL(V, 3, 'add the ω̂²x part')] },
    ],
  }));
}
{
  type I = { th: number; which: 'a' | 'b' };
  const R0 = 2.2;
  const wOf = ({ th, which }: I) => (which === 'a' ? Math.sin(th * DEG) : 1 - Math.cos(th * DEG));
  probes.push(defineProbe<I, number>({
    id: 'rigid.rodrigues/weights', concept: 'rigid.rodrigues', pattern: 'set-value', prompt: 'Read the weight off the turn.', difficulty: 3,
    generate: (r) => {
      const which = r.pick(['a', 'b'] as const);
      return { which, th: r.pick(which === 'a' ? [30, 60, 90, 120, 150, 210, 240, 270, 300] : [60, 90, 120, 150, 180, 210, 240, 270]) };
    },
    scene: ({ th, which }) => scene2([-4.0, -3.0, 9.4, 3.0],
      circ([0, 0], R0, 'fixed', true), pt([0, 0], 'given', undefined, 4), txt([-0.35, -0.35], 'ω ⊙', 'given', 15),
      pt([R0, 0], 'given', 'x', 6), arr([R0, 0], [R0, R0], 'given', 'ω̂x', 2.5), arr([R0, 0], [0.05, 0], 'given', 'ω̂²x', 2.5),
      ...curl([0, 0], 0.7, 0, th * DEG, 'accent', `θ = ${th}°`), pt(pol(R0, th * DEG), 'accent', 'Rx', 7),
      txt([6.3, 1.6], 'Rx = x + a ω̂x + b ω̂²x', 'given', 18), txt([6.3, 0.4], `${which} = ?`, 'accent', 26)),
    widget: () => ({ k: 'value', min: -1, max: 2, step: 0.05, start: 0, display: 'slider' }),
    truth: wOf,
    tolerance: 0.07,
    reveal: (i) => [truthText([6.3, -0.8], `${i.which} = ${n(rnd(wOf(i)))}`, 24),
      i.which === 'a' ? truthArrow([R0, 0], [R0, R0 * Math.sin(i.th * DEG)]) : truthArrow([R0, 0], [R0 * Math.cos(i.th * DEG), 0])],
    hints: ({ th, which }) => {
      const p = pol(R0, th * DEG);
      return [
        [box([6.3, 1.6], 4.4, 0.7), which === 'a' ? ring([R0, R0], 0.4) : ring([0.05, 0], 0.4)],
        [which === 'a' ? nudge([R0 + 0.5, 0.2], [R0 + 0.5, 1.4], 'along ω̂x') : nudge([R0 - 0.2, -0.85], [R0 - 1.4, -0.85], 'along ω̂²x')],
        [which === 'a' ? seg([p[0], p[1]], [R0, p[1]], 'hint', 2, true) : seg([p[0], p[1]], [p[0], 0], 'hint', 2, true)],
        which === 'a'
          ? [0.5, 1, -0.5, -1].map((f) => note([R0 + 0.45, f * R0], n(f), 13))
          : [0.5, 1, 1.5, 2].map((f) => note([R0 - f * R0, -0.3], n(f), 13)),
      ];
    },
    misconceptions: [
      { test: (p, { th, which }) => which === 'b' && Math.abs(p - Math.cos(th * DEG)) < 0.07 && Math.abs(Math.cos(th * DEG) - 0.5) > 0.01, hint: () => [note([6.3, -2.1], 'b = 1 − cos θ', 16)] },
      { test: (p, { th, which }) => which === 'a' && Math.abs(p - Math.cos(th * DEG)) < 0.07 && Math.abs(Math.cos(th * DEG) - Math.sin(th * DEG)) > 0.1, hint: () => [note([6.3, -2.1], 'a goes with sin θ', 16)] },
      { test: (p, { th, which }) => which === 'a' && Math.abs(p + Math.sin(th * DEG)) < 0.07, hint: () => [note([6.3, -2.1], 'up is +ω̂x', 16)] },
    ],
  }));
}
{
  // Which weight, where the sweep starts and how far θ runs all vary, so the curve must be read off the turn.
  type W = 'a' | 'b';
  type I = { which: W; k: number; s0: number };
  const N = 30, W0 = 2 * PI, f = (w: W) => (t: number) => (w === 'a' ? Math.sin(t) : 1 - Math.cos(t));
  const thOf = (i: I, x: number) => i.s0 + (x * i.k * PI) / 2 / W0;   // plot x ∈ [0, 2π] ↦ θ ∈ [s0, s0 + kπ/2]
  const xOf = (i: I, th: number) => ((th - i.s0) * W0 * 2) / (i.k * PI);
  const g = (i: I, w: W = i.which) => (x: number) => f(w)(thOf(i, x));
  const C: V2 = [8.8, 0.4];
  const TL: Record<string, string> = { '-2': '−π', '-1': '−π/2', 0: '0', 1: 'π/2', 2: 'π', 3: '3π/2', 4: '2π', 5: '5π/2' };
  const ticks = (i: I): [number, string][] => { const j0 = Math.round((i.s0 * 2) / PI); return Array.from({ length: i.k + 1 }, (_, j) => j0 + j).filter((j) => j !== 0 || i.s0 !== 0).map((j) => [xOf(i, (j * PI) / 2), TL[j]!]); };
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.rodrigues/sketch-weight', concept: 'rigid.rodrigues', pattern: 'sketch-curve', prompt: 'Sketch the weight as θ sweeps a turn.', difficulty: 3,
    promptFor: () => 'Sketch the weight as θ sweeps.',
    generate: (r) => ({ which: r.pick(['a', 'b'] as const), k: r.pick([2, 3, 4]), s0: r.pick([0, 0, -PI / 2, -PI]) }),
    scene: (i) => scene2([-1.4, -1.9, 10.6, 2.9],
      ...plotAxes(0, W0, -1.3, 2.3, ticks(i), [[1, '1'], [2, '2'], [-1, '−1']], 'θ', i.which === 'a' ? 'a on ω̂x' : 'b on ω̂²x'),
      i.s0 !== 0 && seg([xOf(i, 0), -1.3], [xOf(i, 0), 2.3], 'fixed', 1, true),
      circ(C, 0.9, 'fixed', true), pt(C, 'given', undefined, 3), pt([C[0] + 0.9, C[1]], 'given', 'x', 5),
      arr([C[0] + 0.9, C[1]], [C[0] + 0.9, C[1] + 0.9], i.which === 'a' ? 'accent' : 'fixed', 'ω̂x', 2), arr([C[0] + 0.9, C[1]], [C[0] + 0.05, C[1]], i.which === 'b' ? 'accent' : 'fixed', 'ω̂²x', 2),
      txt([C[0], C[1] - 1.4], 'Rx = x + a ω̂x + b ω̂²x', 'given', 13)),
    widget: () => ({ k: 'sketch', from: 0, to: W0, samples: N, yMin: -1.3, yMax: 2.3 }),
    truth: (i) => samples(0, W0, N, g(i)),
    reveal: (i) => [{ k: 'curve', f: g(i), from: 0, to: W0, role: 'truth', width: 3 }, truthText([C[0], 2.4], i.which === 'a' ? 'a = sin θ' : 'b = 1 − cos θ', 18)],
    hints: (i) => {
      const x0 = xOf(i, 0), end = i.s0 + (i.k * PI) / 2;
      return [
        [ring([x0, 0], 0.25), note([x0 + 0.9, -0.75], 'θ = 0: R = I', 14)],
        [i.which === 'b' ? nudge([x0 + 0.1, 0.15], [x0 + 1.2, 0.35], 'flat at 0') : nudge([x0 + 0.1, 0.1], [x0 + 0.9, 0.8], 'rises at 0')],
        [mark([0, f(i.which)(i.s0)], n(rnd(f(i.which)(i.s0)))), mark([W0, f(i.which)(end)], n(rnd(f(i.which)(end))))],
        [{ k: 'curve', f: g(i), from: x0, to: Math.min(W0, x0 + W0 / 4), role: 'hint', width: 3 }, note([C[0], 2.4], i.which === 'a' ? 'height on ω̂x' : 'drop along ω̂²x', 14)],
      ];
    },
    misconceptions: [
      { test: (p, i) => i.which === 'b' && rms(p, samples(0, W0, N, (x) => Math.cos(thOf(i, x)))) < 0.4, hint: () => [note([PI, 2.6], 'b = 1 − cos θ', 15)] },
      { test: (p, i) => i.which === 'a' && rms(p, samples(0, W0, N, g(i, 'b'))) < 0.4, hint: () => [note([PI, 2.6], 'a is the sine part', 15)] },
    ],
  }));
}
{
  // One entry of e^(ω̂θ): R₁₁ = x · x′ where x′ = R x. The part of x along ω is kept (ω₁²), the part across it shrinks by cos θ.
  type I = { w: V3; th: number };
  const V = cam({ distance: 5.4, target: [0.2, 0, 0.3], yaw: -1.2, pitch: 0.38 });   // x runs across the screen
  const WP: V3[] = [[0, 1, 0], [0, 0, 1], P3(normalize([1, 1, 0])), P3(normalize([1, 0, 1])), P3(normalize([0, 1, 1])), P3(normalize([1, 1, 1])), P3(normalize([1, -1, 1])), P3(normalize([-1, 0, 1]))];
  const r11 = ({ w, th }: I) => w[0] * w[0] * (1 - Math.cos(th * DEG)) + Math.cos(th * DEG);
  const X1: V3 = [1, 0, 0];
  probes.push(defineProbe<I, number>({
    id: 'rigid.rodrigues/diag-entry', concept: 'rigid.rodrigues', pattern: 'set-value', prompt: 'Set R₁₁ for this turn.', difficulty: 3,
    generate: (r) => ({ w: r.pick(WP), th: r.pick([45, 60, 90, 120, 135, 180]) }),
    scene: (i) => {
      const xp = rot3(expSO3(i.w, i.th * DEG), X1);
      return scene3([floor3(3), ...axes3(I3, 1.3, 'fixed', ['', 'y', 'z'], O3, 1.4), line3(i.w, 'accent', 4), ar3(O3, sc3(i.w, 1.6), 'accent', `ω = ${fmtV(i.w)}`, 2.5),
        ar3(O3, X1, 'given', 'x', 3.5), ar3(O3, xp, 'accent', 'x′ = R x', 3.5), path3(turnPath(i.w, X1, i.th * DEG), 'accent'), seg3(xp, [xp[0], 0, 0], 'fixed', true, 1.5),
        tagR(V, 0, `θ = ${i.th}°`, 'accent'), tagR(V, 1, 'R₁₁ = ?', 'accent')], V);
    },
    widget: () => ({ k: 'value', min: -1, max: 1, step: 0.05, start: 0.9, display: 'slider' }),
    live: (_i, p) => [pt3([p, 0, 0], 'pred', undefined, 0.06)],
    truth: r11,
    tolerance: 0.035,
    reveal: (i) => [pt3([r11(i), 0, 0], 'truth', `R₁₁ = ${n(rnd(r11(i)))}`, 0.08), seg3(rot3(expSO3(i.w, i.th * DEG), X1), [r11(i), 0, 0], 'truth', true, 2)],
    hints: (i) => {
      const xp = rot3(expSO3(i.w, i.th * DEG), X1), along = sc3(i.w, i.w[0]);
      return [
        [ring3([xp[0], 0, 0], 0.15), tagL(V, 0, 'foot on x-axis')],
        [tagL(V, 1, 'R₁₁ = x · x′')],
        [ar3(O3, along, 'hint', 'along ω', 3), seg3(along, X1, 'hint', true, 2), tagL(V, 2, `along ω: ω₁² = ${n(rnd(i.w[0] ** 2))}`), tagL(V, 3, 'across: × cos θ')],
        [tagL(V, 4, `cos θ = ${n(rnd(Math.cos(i.th * DEG)))}`)],
      ];
    },
    misconceptions: [
      { test: (p, i) => Math.abs(i.w[0]) > 0.1 && Math.abs(p - Math.cos(i.th * DEG)) < 0.03, hint: () => [tagL(V, 5, 'the along-ω part stays')] },
      { test: (p, i) => Math.abs(i.w[0]) > 0.1 && Math.abs(p - i.w[0] ** 2) < 0.03 && Math.abs(Math.cos(i.th * DEG)) > 0.1, hint: () => [tagL(V, 5, 'across part: × cos θ')] },
    ],
  }));
}

{
  // Where does the series term θᵏ/k! ω̂ᵏ go? ω̂³ = −ω̂ folds every power back to ±ω̂ (odd k) or ±ω̂² (even k),
  // which is how the series sorts into a sine part and a 1 − cos part.
  type I = { k: number };
  const C: V2 = [-3.4, -0.1], RR = 1.6;
  const CARDS = ['+ ω̂', '− ω̂', '+ ω̂²', '− ω̂²'];
  const keep = (k: number) => (k % 2 ? 1 : 2);
  const sgn = (k: number) => ((k - keep(k)) / 2) % 2 === 0 ? 1 : -1;
  const ans = (k: number) => (keep(k) === 1 ? 0 : 2) + (sgn(k) > 0 ? 0 : 1);
  const dirOf = (k: number): V2 => pol(RR, (k * PI) / 2, C);
  const NAMES = ['x', 'ω̂x', 'ω̂²x = −x', 'ω̂³x = −ω̂x'];
  probes.push(defineProbe<I, number>({
    id: 'rigid.rodrigues/term-bucket', concept: 'rigid.rodrigues', pattern: 'pick-picture', prompt: 'Which part does this series term join?', difficulty: 3,
    generate: (r) => ({ k: r.int(3, 9) }),
    scene: ({ k }) => scene2([-6.6, -3.0, 7.6, 3.0],
      circ(C, RR, 'fixed', true), pt(C, 'given', undefined, 4), txt([C[0] - 0.45, C[1] - 0.4], 'ω ⊙', 'given', 14),
      ...[0, 1, 2, 3].map((j) => arr(C, dirOf(j), j === 0 ? 'given' : 'fixed', NAMES[j], 2.5)),
      txt([3.4, 2.2], 'e^(ω̂θ) = I + θ ω̂ + θ²/2! ω̂² + …', 'given', 15),
      txt([3.4, 1.4], 'I + (…) ω̂ + (…) ω̂²', 'fixed', 15),
      txt([3.4, 0.1], `θ${sup(k)}/${k}! ω̂${sup(k)}`, 'accent', 30), txt([3.4, -1.0], 'joins which part?', 'accent', 18)),
    widget: () => ({ k: 'choice', options: CARDS.map((c) => card2([-1.6, -0.9, 1.6, 0.9], txt([0, 0], c, 'given', 32))) }),
    truth: ({ k }) => ans(k),
    reveal: ({ k }) => [truthArrow(C, dirOf(k), `ω̂${sup(k)}x`),
      truthText([3.4, -2.2], `${sgn(k) > 0 ? '+' : '−'} θ${sup(k)}/${k}! into ${keep(k) === 1 ? 'sin θ' : '1 − cos θ'}`, 18)],
    hints: ({ k }) => {
      const r0 = keep(k), pairs = (k - r0) / 2, X0 = 0.6, dx = 0.62, y = -1.95;
      return [
        [ring(dirOf(k), 0.4), note([C[0], 2.3], `ω̂${sup(k)}x is here`, 14)],
        [note([6.3, 0.9], 'ω̂³ = −ω̂', 16)],
        [...Array.from({ length: k }, (_, j) => txt([X0 + j * dx, y], 'ω̂', j < r0 ? 'given' : 'hint', 17)),
          ...Array.from({ length: pairs }, (_, j): El2[] => {
            const a0 = X0 + (r0 + 2 * j) * dx - 0.2, a1 = a0 + dx + 0.4;
            return [seg([a0, y - 0.32], [a1, y - 0.32], 'hint', 2), note([(a0 + a1) / 2, y - 0.65], '−', 22)];
          }).flat()],
        [note([6.3, 0.1], `ω̂${sup(k)} = ± ω̂${r0 === 2 ? '²' : ''}`, 16)],
      ];
    },
    misconceptions: [
      { test: (p, { k }) => p !== ans(k) && (p < 2) === (keep(k) === 1), hint: () => [note([-3.4, -2.6], 'each ω̂² flips', 15)] },
      { test: (p, { k }) => (p < 2) !== (keep(k) === 1), hint: ({ k }) => [note([-3.4, -2.6], k % 2 ? 'odd k: one ω̂ left' : 'even k: ω̂² left', 15)] },
    ],
  }));
}

// ═════════════ rigid.rodrigues-nonunit ═════════════
{
  type I = { ax: Ax; sg: number; m: number; th: number };
  const V = cam({ distance: 6.6, target: [0, 0, 0.5] });
  const wOf = ({ ax, sg, m }: I): V3 => sc3(E[ax], sg * m);
  const R = ({ ax, sg, m, th }: I) => rAx(ax, sg * m * th);
  probes.push(defineProbe<I, Mat>({
    id: 'rigid.rodrigues-nonunit/frame-turn', concept: 'rigid.rodrigues-nonunit', pattern: 'place-frame', prompt: 'Turn the frame to e^(ω̂θ).', difficulty: 3,
    generate: (r) => { const m = r.pick([2, 3]); return { ax: r.pick(AXES), sg: r.sign(), m, th: r.pick(m === 2 ? [30, 45, 60] : [15, 30, 45]) }; },
    scene: (i) => {
      const w = wOf(i), tip = sc3(w, 0.6);
      return scene3([floor3(4), fr3(I3, 'fixed', 'A', 1), ar3(O3, tip, 'accent', `ω = ${fmtV(w)}`, 4), ...curl3(w, 0.6 * i.m * 0.75, 0.3, 'accent'),
        tagR(V, 0, `θ = ${i.th}°`, 'accent'), tagR(V, 1, 'arrow drawn × 0.6', 'fixed')], V);
    },
    widget: () => ({ k: 'frame3', start: homog(I3, O3) }),
    truth: (i) => homog(R(i), O3),
    reveal: (i) => [fr3(R(i), 'truth', 'e^(ω̂θ)', 1.1)],
    hints: (i) => {
      const w = wOf(i), u = E[AXES[(AXES.indexOf(i.ax) + 1) % 3]!];
      return [
        [ring3(sc3(w, 0.6), 0.22), tagL(V, 0, `‖ω‖ = ${i.m}`)],
        [...curl3(w, 0.6 * i.m + 0.3, 0.4, 'hint'), tagL(V, 1, 'turn about ω/‖ω‖')],
        [tagL(V, 2, 'angle = ‖ω‖ θ')],
        // ‖ω‖ arcs of θ each, laid end to end on a spoke across ω, with a tick at each step
        [ar3(O3, u, 'hint', 'spoke', 2),
          ...Array.from({ length: i.m }, (_, k) => path3(turnPath(E[i.ax], rot3(rAx(i.ax, i.sg * i.th * k), u), i.sg * i.th * DEG, 12), 'hint')),
          ...Array.from({ length: i.m }, (_, k) => pt3(rot3(rAx(i.ax, i.sg * i.th * (k + 1)), u), 'hint', k === i.m - 1 ? `θ × ${i.m}` : undefined, 0.05))],
      ];
    },
    misconceptions: [
      { test: (p, i) => isFrameClose(p, rAx(i.ax, i.sg * i.th)), hint: (i) => [tagL(V, 3, `θ × ${i.m}, not θ`)] },
      { test: (p, i) => isFrameClose(p, rAx(i.ax, -i.sg * i.m * i.th)), hint: () => [tagL(V, 3, 'right-hand curl')] },
    ],
  }));
}
{
  type I = { w: number[]; th: number };
  const LIST: [number[], number][] = [[[0, 0, 2], 30], [[0, 0, 2], 45], [[0, 0, 2], 60], [[1, 2, 2], 20], [[1, 2, 2], 30], [[1, 2, 2], 50], [[2, 1, 2], 40],
    [[2, -1, 2], 30], [[0, 3, 4], 12], [[0, 3, 4], 24], [[0, 3, 4], 30], [[3, 0, 4], 18], [[0, -3, 0], 40], [[2, 0, 0], 75]];
  const tot = ({ w, th }: I) => norm(w) * th;
  probes.push(defineProbe<I, number>({
    id: 'rigid.rodrigues-nonunit/turn-angle', concept: 'rigid.rodrigues-nonunit', pattern: 'set-angle', prompt: 'How far does the point really turn?', difficulty: 2,
    generate: (r) => { const [w, th] = r.pick(LIST); return { w, th }; },
    scene: ({ w, th }) => scene2([-3.4, -2.9, 9.8, 3.1],
      circ([0, 0], 2.2, 'fixed', true), pt([0, 0], 'given', undefined, 4), txt([0.2, -0.45], 'ω̂ ⊙', 'given', 14),
      seg([0, 0], [2.2, 0], 'given', 2.5), pt([2.2, 0], 'given', 'start', 6),
      arc([0, 0], 0.75, 0, th * DEG, 'fixed'), txt(pol(1.05, (th * DEG) / 2), 'θ', 'fixed', 14),
      txt([6.4, 1.9], `ω = ${fmtV(w)}`, 'given', 24), txt([6.4, 0.8], `θ = ${th}°`, 'given', 24), txt([6.4, -0.4], 'turn = ?', 'accent', 22)),
    widget: () => ({ k: 'angle', center: [0, 0], radius: 2.2, start: -0.6 }),
    truth: (i) => wrap(tot(i) * DEG),
    reveal: (i) => [...curl([0, 0], 1.5, 0, tot(i) * DEG, 'truth'), truthText([6.4, -1.5], `‖ω‖θ = ${n(tot(i))}°`, 22)],
    hints: (i) => [
      [box([6.4, 1.9], 3.6, 0.75)],
      [...curl([0, 0], 1.25, 0.1, Math.min(2.6, i.th * DEG * 2), 'hint'), note([-2.3, 2.5], 'more than θ', 15)],
      Array.from({ length: Math.floor(180 / i.th) }, (_, k) => mark(pol(2.2, (k + 1) * i.th * DEG))),
      [note([6.4, -1.5], `‖ω‖ = ${n(norm(i.w))}`, 18)],
    ],
    misconceptions: [
      { test: (p, i) => angleDiff(p, i.th * DEG) < 8 * DEG, hint: (i) => [note([6.4, -2.3], `× ‖ω‖ = ${n(norm(i.w))}`, 16)] },
      { test: (p, i) => angleDiff(p, -tot(i) * DEG) < 8 * DEG, hint: () => [note([6.4, -2.3], 'counter-clockwise', 16)] },
    ],
  }));
}
{
  type I = { w: V3 };
  const POOL: V3[] = [[1, 2, 2], [2, 1, 2], [2, 2, 1], [2, -1, 2], [-1, 2, 2], [2, -2, 1], [-2, 1, 2], [0, 0, 2], [0, 2, 0], [2, 0, 0], [0, -2, 0], [0, 3, 0]];
  const V = cam({ distance: 7.6, target: [0.3, 0.3, 0.7] });
  probes.push(defineProbe<I, V3>({
    id: 'rigid.rodrigues-nonunit/unit-axis', concept: 'rigid.rodrigues-nonunit', pattern: 'place-point', prompt: 'Place the tip of the true axis.', difficulty: 2,
    generate: (r) => ({ w: r.pick(POOL) }),
    scene: ({ w }) => scene3([floor3(5), ...axes3(I3, 1.2, 'fixed', ['x', 'y', 'z'], O3, 1.5), { k: 'sphere3', c: O3, r: 1, role: 'fixed', opacity: 0.08 },
      ar3(O3, w, 'accent', `ω = ${fmtV(w)}`, 4), tagR(V, 0, 'axis: unit length', 'given')], V),
    widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.05 }),
    truth: ({ w }) => P3(normalize(w)),
    tolerance: 0.15,
    reveal: ({ w }) => [ar3(O3, P3(normalize(w)), 'truth', 'ω/‖ω‖', 4)],
    hints: ({ w }) => [
      [ring3(w, 0.25), tagL(V, 0, `‖ω‖ = ?`)],
      [nudge3(w, sc3(w, 0.62), 'shrink'), tagL(V, 1, 'same direction')],
      [{ k: 'sphere3', c: O3, r: 1, role: 'hint', opacity: 0.15 }, tagL(V, 2, 'on unit ball')],
      [tagL(V, 3, `‖ω‖ = ${n(norm(w))}: ÷ ${n(norm(w))}`)],
    ],
    misconceptions: [
      { test: (p, { w }) => norm(sub(p, w)) < 0.3, hint: () => [tagL(V, 4, 'too long: divide')] },
      { test: (p, { w }) => norm(add(p, normalize(w))) < 0.2, hint: () => [tagL(V, 4, 'same way as ω')] },
    ],
  }));
}

// ═════════════ rigid.exp-is-rotation ═════════════
{
  // A cube that moves as θ runs over one turn: a plain spin, a mirror then a spin, a spin that grows, or a spin
  // that squashes z flat and through. det is the signed volume factor, so only the plain spin stays at +1.
  type Fam = 'spin' | 'mirror' | 'grow' | 'squash';
  type I = { fam: Fam; w: V3 };
  const N = 25, Y0 = -1.6, Y1 = 2.3;
  const detOf = (fam: Fam) => (t: number) => (fam === 'mirror' ? -1 : fam === 'grow' ? 1 + t / (2 * PI) : fam === 'squash' ? 1 - t / PI : 1);
  const Mof = ({ fam, w }: I, t: number): M => {
    const S = expSO3(w, t);
    if (fam === 'mirror') return mul(S, [[1, 0, 0], [0, 1, 0], [0, 0, -1]]);
    if (fam === 'grow') return S.map((row) => row.map((x) => x * Math.cbrt(1 + t / (2 * PI))));
    if (fam === 'squash') return mul(S, [[1, 0, 0], [0, 1, 0], [0, 0, 1 - t / PI]]);
    return S;
  };
  const LAB: Record<Fam, [string, string]> = { spin: ['spin only', ''], mirror: ['mirror z,', 'then spin'], grow: ['spin and grow:', 'volume → 2×'], squash: ['spin, squash z', 'through 0'] };
  // A cube drawn in a fixed oblique view (2D), with its own x, y, z arrows so mirroring and squashing show.
  const prj = (p: readonly number[], c: V2, s: number): V2 => {
    const y = 0.55, q = 0.4, right = [-Math.sin(y), Math.cos(y), 0], up = [-Math.sin(q) * Math.cos(y), -Math.sin(q) * Math.sin(y), Math.cos(q)];
    return [c[0] + s * dot(p, right), c[1] + s * dot(p, up)];
  };
  const cube = (A: Mat, c: V2, s: number, role: Role = 'given'): El2[] => {
    const v = (x: number, y: number, z: number) => prj(mulV(A, [x - 0.5, y - 0.5, z - 0.5]), c, s);
    const ed: [number[], number[]][] = [];
    for (const a of [0, 1]) for (const b of [0, 1]) ed.push([[0, a, b], [1, a, b]], [[a, 0, b], [a, 1, b]], [[a, b, 0], [a, b, 1]]);
    return [...ed.map(([p, q]) => seg(v(p[0]!, p[1]!, p[2]!), v(q[0]!, q[1]!, q[2]!), role, 1.4)),
      ...colsOf(A).map((col, j) => arr(c, prj(sc3(col, 0.8), c, s), AXES[j]!, undefined, 2))];
  };
  const SNAP: [number, string][] = [[0, 'θ = 0'], [2 * PI / 3, '2π/3'], [4 * PI / 3, '4π/3']];
  const at = (k: number): V2 => [8.7, 1.5 - k * 1.65];
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.exp-is-rotation/det-sketch', concept: 'rigid.exp-is-rotation', pattern: 'sketch-curve', prompt: 'Sketch det over this motion.', difficulty: 2,
    generate: (r) => ({ fam: r.pick(['spin', 'mirror', 'grow', 'squash'] as const), w: r.pick([[0, 0, 1], P3(normalize([1, 0, 2])), P3(normalize([0, 1, 2]))] as V3[]) }),
    scene: (i) => scene2([-1.4, -2.75, 12.0, 3.0],
      ...plotAxes(0, 2 * PI, Y0, Y1 - 0.2, [[PI / 2, 'π/2'], [PI, 'π'], [3 * PI / 2, '3π/2'], [2 * PI, '2π']], [[2, '2'], [1, '1'], [-1, '−1']], 'θ', 'det'),
      ...SNAP.flatMap(([t, s], k) => [...cube(Mof(i, t), at(k), 0.78, k === 0 ? 'fixed' : 'given'), txt([at(k)[0] + 1.45, at(k)[1]], s, 'fixed', 13)]),
      txt([10.2, 2.75], LAB[i.fam][0], 'accent', 15), LAB[i.fam][1] !== '' && txt([10.2, 2.3], LAB[i.fam][1], 'accent', 15)),
    widget: () => ({ k: 'sketch', from: 0, to: 2 * PI, samples: N, yMin: Y0, yMax: Y1 }),
    truth: ({ fam }) => samples(0, 2 * PI, N, detOf(fam)),
    reveal: ({ fam }) => [{ k: 'curve', f: detOf(fam), from: 0, to: 2 * PI, role: 'truth', width: 3 },
      truthText([PI, detOf(fam)(PI) + (fam === 'mirror' || fam === 'grow' ? -0.45 : 0.45)], fam === 'spin' ? 'always +1' : fam === 'mirror' ? 'always −1' : fam === 'grow' ? 'volume grows' : 'flat at π', 15)],
    hints: ({ fam }) => [
      [box(at(0), 1.7, 1.45), note([1.0, Y0 - 0.85], 'start: θ = 0', 14)],
      [note([3.6, Y0 - 0.85], 'det = signed volume', 14), note([10.2, 1.85], fam === 'mirror' ? 'mirror: sign −' : fam === 'spin' ? 'spin: volume kept' : 'spin keeps volume', 13)],
      [mark([PI, detOf(fam)(PI)], 'θ = π')],
      [{ k: 'curve', f: detOf(fam), from: 0, to: PI / 3, role: 'hint', width: 3 }],
    ],
    misconceptions: [
      { test: (p) => rms(p, samples(0, 2 * PI, N, Math.cos)) < 0.45, hint: () => [note([PI, Y1 - 0.1], 'det, not cos θ', 14)] },
      { test: (p, { fam }) => fam === 'spin' && Math.min(...p) < -0.5, hint: () => [note([PI, Y1 - 0.1], 'no jump to −1', 14)] },
      { test: (p, { fam }) => fam === 'mirror' && rms(p, samples(0, 2 * PI, N, () => 1)) < 0.47, hint: () => [note([PI, Y1 - 0.1], 'mirror flips the sign', 14)] },
      { test: (p, { fam }) => fam === 'grow' && rms(p, samples(0, 2 * PI, N, () => 1)) < 0.4, hint: () => [note([PI, Y1 - 0.1], 'growing changes volume', 14)] },
      { test: (p, { fam }) => fam === 'squash' && rms(p, samples(0, 2 * PI, N, () => 1)) < 0.4, hint: () => [note([PI, Y1 - 0.1], 'squashing shrinks volume', 14)] },
    ],
  }));
}
{
  type I = { ax: Ax; th: number; x: V3 };
  const V = cam({ distance: 6, target: [0, 0, 0.4] });
  const R = ({ ax, th }: I) => rAx(ax, th);
  probes.push(defineProbe<I, V3>({
    id: 'rigid.exp-is-rotation/undo', concept: 'rigid.exp-is-rotation', pattern: 'place-point', prompt: 'Where does e^(−ω̂θ) send y?', difficulty: 2,
    generate: (r) => {
      const ax = r.pick(AXES), th = r.pick([45, 60, 90, 120, -45, -60, -90, -120]);
      for (;;) {
        const x: V3 = [r.pick([-1, -0.5, 0.5, 1]), r.pick([-1, -0.5, 0.5, 1]), r.pick([0.5, 1])];
        if (norm(sub(x, sc3(E[ax], dot(x, E[ax])))) >= 0.8) return { ax, th, x };
      }
    },
    scene: (i) => {
      const y = rot3(R(i), i.x);
      return scene3([floor3(4), ...axes3(I3, 1.2, 'fixed', ['x', 'y', 'z'], O3, 1.5), line3(E[i.ax]), ...curl3(E[i.ax], 1.6, 0.3, 'accent', Math.sign(i.th)),
        t3(sc3(E[i.ax], 1.95), `ω: θ = ${i.th}°`, 'accent'), pt3(y, 'accent', 'y = e^(ω̂θ)x', 0.09), seg3(y, [y[0], y[1], 0], 'fixed', true, 1.5)], V);
    },
    widget: (i) => ({ k: 'point3', start: add3(rot3(R(i), i.x), [0, 0, 0.7]), snap: 0.05 }),
    truth: (i) => i.x,
    tolerance: 0.2,
    reveal: (i) => [pt3(i.x, 'truth', 'x', 0.1), path3(turnPath(E[i.ax], i.x, i.th * DEG), 'truth')],
    hints: (i) => {
      const y = rot3(R(i), i.x), tang = rot3(hat(E[i.ax]), y);
      return [
        [ring3(y, 0.22)],
        [nudge3(y, add3(y, sc3(normalize(tang), -Math.sign(i.th) * 0.6)), 'turn back'), tagL(V, 0, 'e^(−ω̂θ) = Rᵀ')],
        [path3(turnPath(E[i.ax], y, 2 * PI, 40), 'hint', true)],
        [path3(turnPath(E[i.ax], y, (-i.th * DEG) / 2), 'hint'), tagL(V, 1, 'halfway back')],
      ];
    },
    misconceptions: [{ test: (p, i) => norm(sub(p, rot3(R(i), rot3(R(i), i.x)))) < 0.2, hint: () => [tagL(V, 2, '−θ: the other way')] }],
  }));
}
{
  type I = { Rs: M[]; answer: number };
  const V = cam({ distance: 5, target: [0, 0, 0.4] });
  probes.push(defineProbe<I, number>({
    id: 'rigid.exp-is-rotation/never-reached', concept: 'rigid.exp-is-rotation', pattern: 'pick-picture', prompt: 'Which frame can no spin reach?', difficulty: 2,
    generate: (r) => {
      const Rs: M[] = [];
      while (Rs.length < 4) { const R = niceR(r); if (Rs.every((Q) => rotErr(Q, R) > 20)) Rs.push(R); }
      const answer = r.int(0, 3);
      Rs[answer] = mirror(Rs[answer]!, r.int(0, 2));
      return { Rs, answer };
    },
    scene: () => scene3([floor3(3), ...axes3(I3, 1.1), tagR(V, 0, 'start frame'), tagR(V, 1, 'spun by e^(ω̂θ)', 'accent')], V),
    widget: ({ Rs }) => ({ k: 'choice', options: Rs.map((R) => card3([floor3(2.5), ...axes3(R, 1)])) }),
    truth: ({ answer }) => answer,
    reveal: ({ Rs, answer }) => {
      const [x1, y1] = colsOf(Rs[answer]!), arc = Array.from({ length: 13 }, (_, k) => sc3(normalize(add(scale(x1, 1 - k / 12), scale(y1, k / 12))), 0.6));
      return [...axes3(Rs[answer]!, 1.25, 'truth', ['x′', 'y′', 'z′'], O3, 3), path3(arc, 'truth'), ar3(O3, sc3(cross(x1, y1), 1.7), 'truth', 'x′×y′ = −z′', 2),
        tagR(V, 2, 'mirror: det −1', 'truth')];
    },
    hints: () => [
      [tagL(V, 0, 'spins keep handedness')],
      [path3(Array.from({ length: 13 }, (_, k) => P3([0.55 * Math.cos((k * PI) / 24), 0.55 * Math.sin((k * PI) / 24), 0])), 'hint'), ar3([0, 0, 0], [0, 0, 1.35], 'hint', 'x→y curls up z', 4)],
      [tagL(V, 1, 'one has det −1')],
      [...axes3([[1, 0, 0], [0, 1, 0], [0, 0, -1]], 0.9, 'hint', ['', '', 'mirror z']), tagL(V, 2, 'like this mirror')],
    ],
    misconceptions: [{
      test: (p, { answer }) => p !== answer,
      hint: ({ Rs }, p) => { const L = logSO3(Rs[p as number]!); return [line3(L.w, 'hint', 3.6), ar3(O3, sc3(L.w, 1.5), 'hint', `spin ${Math.round(L.theta / DEG)}°`, 3), tagL(V, 3, 'a spin reaches it')]; },
    }],
  }));
}

// ═════════════ rigid.exp-onto-so3 ═════════════
/** A random "nice" rotation with its axis and angle (θ in degrees, 0 < θ ≤ 180). */
function niceSpin(r: Rng, single = [45, 60, 90, 135]): { R: M; w: V3; th: number } {
  const R = r() < 0.65 ? twoR(r.pick(TWO_TURNS)) : rAx(r.pick(AXES), r.pick(single) * r.sign());
  const L = logSO3(R);
  return { R, w: P3(L.w.map((x) => rnd(x, 6))), th: Math.round(L.theta / DEG) };
}
/** The default camera's line of sight (towards the viewer). */
const SIGHT: V3 = P3(normalize([Math.cos(CAM.yaw) * Math.cos(CAM.pitch), Math.sin(CAM.yaw) * Math.cos(CAM.pitch), Math.sin(CAM.pitch)]));
/** Same as niceSpin, but the axis never points (nearly) at the camera, so its direction stays readable. */
function niceSpinV(r: Rng, single?: number[]): { R: M; w: V3; th: number } {
  for (;;) { const s = niceSpin(r, single); if (Math.abs(dot(s.w, SIGHT)) <= 0.85) return s; }
}
/** The coordinate axis most nearly perpendicular to w (a good spoke to watch turn). */
const spokeOf = (w: readonly number[]): V3 => E[AXES.reduce((b, a) => (Math.abs(dot(E[a], w)) < Math.abs(dot(E[b], w)) ? a : b), 'x' as Ax)];
/** The start frame (long, grey) and the turned frame (short, coloured): both stay visible when axes overlap. */
const twoFrames = (R: Mat, len = 1.0): El3[] => [...axes3(I3, len * 1.55, 'fixed', ['x', 'y', 'z'], O3, 1.6), ...axes3(R, len, undefined, ['x′', 'y′', 'z′'], O3, 4)];
{
  type I = { R: M; w: V3; th: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  probes.push(defineProbe<I, number>({
    id: 'rigid.exp-onto-so3/spin-angle', concept: 'rigid.exp-onto-so3', pattern: 'set-angle', prompt: 'How far to spin about this axis?', difficulty: 3,
    generate: (r) => niceSpinV(r),
    scene: ({ R, w }) => scene3([floor3(3), ...twoFrames(R), line3(w, 'accent', 4.2), tagR(V, 0, 'grey → colour'), tagR(V, 1, 'spin θ = ?', 'accent')], V),
    widget: () => ({ k: 'value', min: 0, max: 180, step: 15, start: 0, display: 'slider' }),
    truth: ({ th }) => th,
    reveal: ({ R, w, th }) => { const s = spokeOf(w); return [path3(turnPath(w, s, th * DEG), 'truth'), t3(rot3(R, s), `θ = ${th}°`, 'truth')]; },
    hints: ({ R, w, th }) => {
      const s = spokeOf(w), foot = sc3(w, dot(w, s));
      return [
        [ring3(s, 0.15), ring3(rot3(R, s), 0.15)],
        [tagL(V, 0, 'measure around axis')],
        [path3(turnPath(w, s, 2 * PI, 40), 'hint', true)],
        [seg3(foot, s, 'hint', false, 4), seg3(foot, rot3(R, s), 'hint', false, 4), tagL(V, 1, 'angle between spokes')],
      ];
      void th;
    },
    misconceptions: [{
      test: (p, { R, w, th }) => { const s = spokeOf(w), sp = Math.acos(Math.max(-1, Math.min(1, dot(s, rot3(R, s))))) / DEG; return Math.abs(sp - th) > 10 && Math.abs(p - sp) <= 7.5; },
      hint: () => [tagL(V, 2, 'around, not straight')],
    }],
  }));
}
{
  type Sp = { w: V3; th: number };
  type I = { R: M; opts: Sp[]; answer: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  const Rof = (s: Sp) => expSO3(s.w, s.th * DEG);
  probes.push(defineProbe<I, number>({
    id: 'rigid.exp-onto-so3/which-spin', concept: 'rigid.exp-onto-so3', pattern: 'pick-picture', prompt: 'Which single spin makes the colour frame?', difficulty: 3,
    generate: (r) => {
      const { R, w, th } = niceSpinV(r, [90, 120]);
      const flip = (k: number): V3 => P3(w.map((x, j) => (j === k ? -x : x)));
      const cands: Sp[] = [{ w: sc3(w, -1), th }, { w, th: th - 60 }, { w, th: Math.min(180, th + 60) }, { w: flip(0), th }, { w: flip(1), th }, { w: flip(2), th }, { w: [w[2], w[0], w[1]], th }];
      const wrong: Sp[] = [];
      for (const c of r.shuffle(cands)) if (norm(c.w) > 0.5 && Math.abs(dot(normalize(c.w), SIGHT)) <= 0.85 && rotErr(Rof(c), R) > 20 && wrong.every((q) => rotErr(Rof(q), Rof(c)) > 20)) wrong.push(c);
      const { options, answer } = shuffled(r, { w, th }, wrong.slice(0, 3));
      return { R, opts: options, answer };
    },
    scene: ({ R }) => scene3([floor3(3), ...twoFrames(R), tagR(V, 0, 'grey → colour')], V),
    widget: ({ opts }) => ({ k: 'choice', options: opts.map((s) => card3([floor3(2.4), ...axes3(I3, 0.75, 'fixed', ['x', 'y', 'z'], O3, 1.5), line3(s.w, 'fixed', 3), ar3(O3, sc3(s.w, 1.3), 'accent', `ω, ${s.th}°`, 4), ...curl3(s.w, 1.0, 0.28, 'accent')])) }),
    truth: ({ answer }) => answer,
    reveal: ({ opts, answer }) => [line3(opts[answer]!.w, 'truth', 4.2), ar3(O3, sc3(opts[answer]!.w, 1.4), 'truth', `${opts[answer]!.th}°`, 4)],
    hints: ({ R, opts, answer }) => {
      const w = opts[answer]!.w, s = spokeOf(w);
      return [
        [tagL(V, 0, 'what stays put?')],
        colsOf(I3).map((c, j) => seg3(c, colsOf(R)[j]!, 'hint', true, 2)),
        [line3(w, 'hint', 4.2), tagL(V, 1, 'spin axis')],
        [path3(turnPath(w, s, opts[answer]!.th * DEG), 'hint'), ring3(s, 0.12)],
      ];
    },
  }));
}
{
  type I = { R: M; w: V3; th: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  const chords = (R: Mat) => colsOf(I3).map((c, j) => ({ a: c, b: colsOf(R)[j]!, d: P3(sub(colsOf(R)[j]!, c)) })).sort((p, q) => norm(q.d) - norm(p.d));
  probes.push(defineProbe<I, V3>({
    id: 'rigid.exp-onto-so3/find-axis', concept: 'rigid.exp-onto-so3', pattern: 'place-point', prompt: 'Place the tip of the spin axis.', difficulty: 3,
    generate: (r) => niceSpinV(r, [90, 120]),
    scene: ({ R }) => scene3([floor3(3), ...twoFrames(R), { k: 'sphere3', c: O3, r: 1, role: 'fixed', opacity: 0.06 }, tagR(V, 0, 'grey → colour'), tagR(V, 1, 'axis tip, length 1', 'accent')], V),
    widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.05 }),
    truth: ({ w }) => (dot(w, [1, -1, 1]) >= 0 ? w : sc3(w, -1)),   // either end of the axis is right
    judge: (p, { w }) => { const e = Math.min(norm(sub(p, w)), norm(add(p, w))); return { ok: e <= 0.25, err: e }; },
    reveal: ({ w }) => [line3(w, 'truth', 4.2), ar3(O3, w, 'truth', 'ω', 4)],
    hints: ({ R }) => {
      const ch = chords(R);
      return [
        [tagL(V, 0, 'what stays put?')],
        ch.filter((c) => norm(c.d) > 0.3).map((c) => seg3(c.a, c.b, 'hint', false, 3)),
        [{ k: 'plane3', point: O3, normal: ch[0]!.d, size: 2.6, role: 'hint', opacity: 0.16 }, tagL(V, 1, 'axis ⟂ every chord')],
        [{ k: 'plane3', point: O3, normal: ch[1]!.d, size: 2.6, role: 'hint', opacity: 0.16 }, tagL(V, 2, 'where planes meet')],
      ];
    },
    misconceptions: [{
      test: (p, { R, w }) => colsOf(R).some((c) => norm(sub(p, c)) < 0.25 && Math.abs(dot(c, w)) < 0.9),
      hint: () => [tagL(V, 3, 'that axis moved')],
    }],
  }));
}

// ═════════════ rigid.rotation-angle-from-trace ═════════════
const AXPOOL: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1], P3(normalize([1, 1, 0])), P3(normalize([1, 0, 1])), P3(normalize([0, 1, 1])), P3(normalize([1, 1, 1])), P3(normalize([1, -1, 1]))];
{
  type I = { w: V3; th: number };
  const M0 = mx([1.0, 1.6], 3, 3, 1.25, 0.65), C: V2 = [9.2, -1.4], RD = 2.4;
  const Rof = ({ w, th }: I) => expSO3(w, th * DEG);
  const trOf = (i: I) => Rof(i).reduce((s, row, k) => s + rnd(row[k]!, 2), 0);
  probes.push(defineProbe<I, number>({
    id: 'rigid.rotation-angle-from-trace/angle-from-matrix', concept: 'rigid.rotation-angle-from-trace', pattern: 'set-angle', prompt: 'Set the turning angle of R.', difficulty: 3,
    generate: (r) => ({ w: r.pick(AXPOOL), th: r.pick([30, 45, 60, 90, 120, 135, 150, 180]) }),
    scene: (i) => scene2([-0.6, -3.4, 13.2, 2.8],
      txt([0.45, 0.62], 'R =', 'given', 20), ...mxEls(M0, Rof(i), 'given', 18),
      arc(C, RD, 0, PI, 'fixed'), seg([C[0] - RD - 0.2, C[1]], [C[0] + RD + 0.2, C[1]], 'fixed', 1.2),
      ...[0, 30, 60, 90, 120, 150, 180].map((d) => seg(pol(RD - 0.12, d * DEG, C), pol(RD + 0.12, d * DEG, C), 'fixed', 1.4)),
      txt(pol(RD + 0.45, 0, C), '0°', 'fixed', 13), txt(pol(RD + 0.4, PI / 2, C), '90°', 'fixed', 13), txt(pol(RD + 0.55, PI, C), '180°', 'fixed', 13),
      txt([C[0], C[1] - 0.6], 'θ = ?', 'accent', 20)),
    widget: () => ({ k: 'angle', center: C, radius: RD, start: 1.85 }),
    truth: ({ th }) => th * DEG,
    reveal: (i) => { const c = Math.cos(i.th * DEG), foot: V2 = [C[0] + RD * c, C[1]];
      return [truthArrow(C, pol(RD, i.th * DEG, C), `θ = ${i.th}°`), truthText([2.9, -2.6], `tr R = ${n(rnd(1 + 2 * c))}`, 18),
        seg(foot, pol(RD, i.th * DEG, C), 'truth', 2, true), truthPoint(foot), { k: 'text', at: [foot[0] + 0.5, C[1] + 0.25], text: 'cos θ', role: 'truth', size: 13 }]; },
    hints: (i) => {
      const tr = trOf(i), c = Math.max(-1, Math.min(1, (tr - 1) / 2)), foot: V2 = [C[0] + RD * c, C[1]];
      return [
        [0, 1, 2].map((k) => ring(mxCell(M0, k, k), 0.42)),
        [note([2.9, -1.0], 'tr R = 1 + 2cos θ', 18)],
        Math.abs(tr - 1) < 0.05 ? [note([2.9, -1.8], 'tr = 1: cos θ = 0', 16), seg([C[0] - RD, C[1]], [C[0] + RD, C[1]], 'hint', 3)]
          : [arc(C, RD * 0.6, tr > 1 ? 0 : PI / 2, tr > 1 ? PI / 2 : PI, 'hint'), arc(C, RD * 0.64, tr > 1 ? 0 : PI / 2, tr > 1 ? PI / 2 : PI, 'hint'), note(pol(RD * 0.35, tr > 1 ? PI / 4 : (3 * PI) / 4, C), tr > 1 ? 'tr > 1' : 'tr < 1', 14)],
        [Math.abs(tr - 1) < 0.05 ? note([2.9, -2.4], 'base line: cos θ', 14) : note([2.9, -1.8], `cos θ = ${n(rnd(c))}`, 18),
          mark(foot), seg(foot, [foot[0], C[1] + RD * Math.sqrt(1 - c * c)], 'hint', 2, true), note([foot[0] + 0.5, C[1] + 0.25], 'cos θ', 13)],
      ];
    },
    misconceptions: [{
      test: (p, i) => { const t2 = trOf(i) / 2; return Math.abs(t2) <= 1 && Math.abs(Math.acos(t2) - i.th * DEG) > 12 * DEG && Math.abs(Math.abs(wrap(p)) - Math.acos(t2)) < 8 * DEG; },
      hint: () => [note([2.9, -2.6], 'the axis adds the 1', 15)],
    }],
  }));
}
{
  type I = { from0: number };
  const N = 31, f = (t: number) => 1 + 2 * Math.cos(t);
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.rotation-angle-from-trace/sketch-trace', concept: 'rigid.rotation-angle-from-trace', pattern: 'sketch-curve', prompt: 'Sketch tr R over a full turn.', difficulty: 2,
    generate: (r) => ({ from0: r.pick([0, -PI]) }),
    scene: ({ from0 }) => {
      const xt: [number, string][] = from0 === 0 ? [[PI / 2, 'π/2'], [PI, 'π'], [3 * PI / 2, '3π/2'], [2 * PI, '2π']] : [[-PI, '−π'], [-PI / 2, '−π/2'], [0, '0'], [PI / 2, 'π/2'], [PI, 'π']];
      const X = from0 + 2 * PI + 3.4;
      return scene2([from0 - 1.4, -2.3, from0 + 2 * PI + 6.0, 4.3],
        ...plotAxes(from0, from0 + 2 * PI, -1.6, 3.6, xt, [[3, '3'], [2, '2'], [1, '1'], [-1, '−1']], 'θ', 'tr R'),
        from0 !== 0 && seg([0, -1.6], [0, 3.6], 'fixed', 1),
        txt([X, 2.6], 'turn θ about ω', 'given', 16), txt([X, 1.7], 'tr R = R₁₁ + R₂₂ + R₃₃', 'given', 15));
    },
    widget: ({ from0 }) => ({ k: 'sketch', from: from0, to: from0 + 2 * PI, samples: N, yMin: -1.6, yMax: 3.6 }),
    truth: ({ from0 }) => samples(from0, from0 + 2 * PI, N, f),
    reveal: ({ from0 }) => [{ k: 'curve', f, from: from0, to: from0 + 2 * PI, role: 'truth', width: 3 }],
    hints: ({ from0 }) => [
      [ring([0, 3], 0.3), note([0.9, 3.35], 'R = I: tr 3', 14)],
      [mark([PI, -1], 'half-turn')],
      [seg([from0, 3], [from0 + 2 * PI, 3], 'hint', 2, true), seg([from0, -1], [from0 + 2 * PI, -1], 'hint', 2, true), note([from0 + 2 * PI + 3.4, 0.6], 'stays in [−1, 3]', 15)],
      [{ k: 'curve', f, from: Math.max(from0, -PI / 3), to: PI / 3, role: 'hint', width: 3 }],
    ],
    misconceptions: [
      { test: (p, { from0 }) => rms(p, samples(from0, from0 + 2 * PI, N, (t) => 2 * Math.cos(t))) < 0.5, hint: ({ from0 }) => [note([from0 + 2 * PI + 3.4, -0.4], '+1 from the axis', 15)] },
      { test: (p, { from0 }) => rms(p, samples(from0, from0 + 2 * PI, N, (t) => 3 * Math.cos(t))) < 0.5, hint: ({ from0 }) => [note([from0 + 2 * PI + 3.4, -0.4], 'axis part stays 1', 15)] },
    ],
  }));
}
{
  type I = { R: M; w: V3; th: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  probes.push(defineProbe<I, number>({
    id: 'rigid.rotation-angle-from-trace/trace-of-turn', concept: 'rigid.rotation-angle-from-trace', pattern: 'set-value', prompt: 'What is tr R for this turn?', difficulty: 2,
    generate: (r) => {
      if (r() < 0.5) { const L = logSO3(twoR(r.pick(TWO_TURNS))); const th = Math.round(L.theta / DEG); return { R: expSO3(L.w, th * DEG), w: P3(L.w), th }; }
      const ax = r.pick(AXES), th = r.pick([60, 90, 120, 180]);
      return { R: rAx(ax, th), w: E[ax], th };
    },
    scene: ({ R, w, th }) => scene3([floor3(3), ...twoFrames(R), line3(w, 'accent', 4.2), ...curl3(w, 1.55, 0.3, 'accent'), tagR(V, 0, `θ = ${th}° about ω`, 'accent'), tagR(V, 1, 'tr R = ?', 'accent')], V),
    widget: () => ({ k: 'value', min: -1, max: 3, step: 0.5, start: 3, display: 'slider' }),
    truth: ({ th }) => rnd(1 + 2 * Math.cos(th * DEG), 6),
    reveal: ({ th }) => [tagR(V, 2, `tr R = 1 + 2cos ${th}° = ${n(rnd(1 + 2 * Math.cos(th * DEG)))}`, 'truth')],
    hints: ({ R, w, th }) => {
      const cols = colsOf(R), s = spokeOf(w), u = P3(normalize(sub(s, scale(w, dot(s, w))))), Ru = rot3(R, u), foot = sc3(u, dot(Ru, u));
      return [
        // each diagonal entry is the shadow of a coloured tip on its grey partner axis
        [tagL(V, 0, 'tr R = x·x′ + y·y′ + z·z′'),
          ...cols.flatMap((c, j): El3[] => [seg3(c, sc3(E[AXES[j]!], c[j]!), 'hint', true, 1.5), seg3(O3, sc3(E[AXES[j]!], c[j]!), 'hint', false, 5)])],
        [ring3(sc3(w, 1.2), 0.2), tagL(V, 1, 'along ω: 1')],
        [ar3(O3, u, 'hint', 'u ⟂ ω', 2.5), ar3(O3, Ru, 'hint', 'R u', 2.5), seg3(Ru, foot, 'hint', true, 1.5), seg3(O3, foot, 'hint', false, 5), tagL(V, 2, 'across ω: cos θ, twice')],
        [tagL(V, 3, `cos ${th}° = ${n(rnd(Math.cos(th * DEG)))}`)],
      ];
    },
    misconceptions: [
      { test: (p, { th }) => Math.abs(p - 2 * Math.cos(th * DEG)) < 0.2 && Math.abs(Math.cos(th * DEG) + 1) > 0.1, hint: () => [tagL(V, 4, 'the axis adds 1')] },
      { test: (p, { th }) => Math.abs(p - 3 * Math.cos(th * DEG)) < 0.2 && th !== 90, hint: () => [tagL(V, 4, 'the axis stays: 1')] },
    ],
  }));
}

// ═════════════ rigid.log-rotation ═════════════
const diffs = (R: Mat): V3 => [R[2]![1]! - R[1]![2]!, R[0]![2]! - R[2]![0]!, R[1]![0]! - R[0]![1]!];
const rowTxt = (row: readonly number[]) => `[ ${row.map((x) => n(rnd(x, 2) + 0)).join('   ')} ]`;
{
  type I = { w: V3; th: number };
  const V = cam({ distance: 5.4, target: [0, 0, 0.2] });
  const Rof = ({ w, th }: I) => expSO3(w, th * DEG);
  probes.push(defineProbe<I, V3>({
    id: 'rigid.log-rotation/axis-from-matrix', concept: 'rigid.log-rotation', pattern: 'place-point', prompt: 'Place the tip of ω for this R.', difficulty: 3,
    generate: (r) => ({ w: r.pick(AXPOOL.map((a) => sc3(a, r.sign()))), th: r.pick([60, 90, 120]) }),
    scene: (i) => { const R = Rof(i); return scene3([floor3(3), ...axes3(I3, 1.3, 'fixed', ['x', 'y', 'z'], O3, 1.6), { k: 'sphere3', c: O3, r: 1, role: 'fixed', opacity: 0.06 },
      tagR(V, 0, `θ = ${i.th}°,  R =`), tagR(V, 1, rowTxt(R[0]!)), tagR(V, 2, rowTxt(R[1]!)), tagR(V, 3, rowTxt(R[2]!))], V); },
    widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.05 }),
    truth: ({ w }) => w,
    tolerance: 0.25,
    reveal: (i) => [ar3(O3, i.w, 'truth', `ω = ${fmtV(i.w)}`, 4), ...axes3(Rof(i), 1, undefined, ['x′', 'y′', 'z′'], O3, 2.5),
      ...colsOf(I3).map((c) => path3(turnPath(i.w, c, i.th * DEG, 20), 'truth'))],
    hints: (i) => { const d = diffs(Rof(i)), s2 = 2 * Math.sin(i.th * DEG); return [
      [tagL(V, 0, 'use R − Rᵀ')],
      [tagL(V, 1, 'ω₁ = (R₃₂ − R₂₃) / 2 sin θ')],
      [tagL(V, 2, `2 sin θ = ${n(rnd(s2))}`)],
      [tagL(V, 3, `R − Rᵀ gives ${fmtV(d)}`)],
    ]; },
    misconceptions: [{ test: (p, { w }) => norm(add(p, w)) < 0.25, hint: () => [tagL(V, 4, 'R₃₂ − R₂₃, not reverse')] }],
  }));
}
{
  type I = { to: number };
  const N = 25, f = (t: number) => 2 * Math.sin(t);
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.log-rotation/shrinking-differences', concept: 'rigid.log-rotation', pattern: 'sketch-curve', prompt: 'Sketch R₂₁ − R₁₂ as θ grows.', difficulty: 3,
    generate: (r) => ({ to: r.pick([PI, 2 * PI]) }),
    scene: ({ to }) => {
      const M0 = mx([to + 2.0, 1.9], 3, 3, 0.75, 0.55), X = to + 3.1;
      const xt: [number, string][] = to === PI ? [[PI / 2, 'π/2'], [PI, 'π']] : [[PI / 2, 'π/2'], [PI, 'π'], [3 * PI / 2, '3π/2'], [2 * PI, '2π']];
      return scene2([-1.2, -2.8, to + 5.4, 2.9],
        ...plotAxes(0, to, -2.3, 2.4, xt, [[2, '2'], [1, '1'], [-1, '−1'], [-2, '−2']], 'θ', 'R₂₁ − R₁₂'),
        txt([to + 1.6, 1.35], 'R =', 'given', 16), ...mxEls(M0, [['c', '−s', '0'], ['s', 'c', '0'], ['0', '0', '1']], 'given', 16),
        txt([X, -0.5], 'turn θ about z', 'given', 14), txt([X, -1.1], 'c = cos θ, s = sin θ', 'given', 13));
    },
    widget: ({ to }) => ({ k: 'sketch', from: 0, to, samples: N, yMin: -2.3, yMax: 2.3 }),
    truth: ({ to }) => samples(0, to, N, f),
    reveal: ({ to }) => [{ k: 'curve', f, from: 0, to, role: 'truth', width: 3 }, truthText([PI, -2.55], 'formula fails at 0, π', 13), { k: 'point', at: [PI, 0], role: 'truth', size: 6, label: 'only ±ω' }],
    hints: ({ to }) => [
      [ring([0, 0], 0.25), note([0.9, -0.5], 'R = I: 0', 14)],
      [note([to + 3.1, 0.4], 's − (−s) = 2s', 15)],
      [mark([PI / 2, 2], 'θ = π/2'), mark([PI, 0], 'θ = π')],
      [{ k: 'curve', f, from: 0, to: PI / 4, role: 'hint', width: 3 }],
    ],
    misconceptions: [{ test: (p, { to }) => rms(p, samples(0, to, N, (t) => 2 * Math.cos(t))) < 0.5, hint: ({ to }) => [note([to + 3.1, -1.8], 'R₂₁ is sin θ', 15)] }],
  }));
}
{
  type I = { w: V3; th: number; opts: V3[]; answer: number };
  const M0 = mx([1.0, 1.8], 3, 3, 1.3, 0.7);
  const Rof = ({ w, th }: { w: V3; th: number }) => expSO3(w, th * DEG);
  probes.push(defineProbe<I, number>({
    id: 'rigid.log-rotation/axis-sign', concept: 'rigid.log-rotation', pattern: 'pick-picture', prompt: 'Which arrow is the axis ω?', difficulty: 3,
    generate: (r) => {
      const w = sc3(r.pick(AXPOOL), r.sign()), th = r.pick([60, 90, 120]);
      const cands: V3[] = r.shuffle([sc3(w, -1), [w[1], w[2], w[0]], [w[2], w[0], w[1]], [-w[0], w[1], w[2]], [w[0], -w[1], w[2]], [w[0], w[1], -w[2]]]);
      const wrong: V3[] = [];
      for (const c of cands) if (norm(sub(c, w)) > 0.4 && wrong.every((q) => norm(sub(q, c)) > 0.4)) wrong.push(c);
      wrong.unshift(sc3(w, -1)); const uniq = wrong.filter((c, k) => wrong.findIndex((q) => norm(sub(q, c)) < 0.4) === k).slice(0, 3);
      const { options, answer } = shuffled(r, w, uniq);
      return { w, th, opts: options, answer };
    },
    scene: (i) => scene2([-0.6, -2.8, 12.4, 2.8], txt([0.45, 0.75], 'R =', 'given', 20), ...mxEls(M0, Rof(i), 'given', 18),
      txt([9.0, 1.4], `θ = ${i.th}°`, 'given', 26), txt([9.0, 0.2], 'axis ω = ?', 'accent', 22)),
    widget: ({ opts }) => ({ k: 'choice', options: opts.map((w) => card3([floor3(2.4), ...axes3(I3, 1, 'fixed', ['x', 'y', 'z'], O3, 1.6), ar3(O3, sc3(w, 1.3), 'accent', fmtV(w), 4)])) }),
    truth: ({ answer }) => answer,
    reveal: (i) => [truthText([9.0, -1.0], `ω = ${fmtV(i.w)}`, 20)],
    hints: (i) => { const d = diffs(Rof(i)); return [
      [ring(mxCell(M0, 2, 1), 0.4), ring(mxCell(M0, 1, 2), 0.4)],
      [note([2.9, -0.8], 'ω₁ ∝ R₃₂ − R₂₃', 16)],
      [ring(mxCell(M0, 1, 0), 0.4), ring(mxCell(M0, 0, 1), 0.4), note([2.9, -1.5], 'ω₃ ∝ R₂₁ − R₁₂', 16)],
      [note([2.9, -2.3], `R − Rᵀ → ${fmtV(d)}`, 16)],
    ]; },
    misconceptions: [{ test: (p, i) => norm(add(i.opts[p]!, i.w)) < 1e-6, hint: () => [note([9.0, -2.2], 'sign flipped: R₃₂ − R₂₃', 15)] }],
  }));
}

// ═════════════ rigid.rotation-eigen ═════════════
{
  type I = { R: M; w: V3; cards: V3[]; good: boolean[] };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.rotation-eigen/unchanged-arrows', concept: 'rigid.rotation-eigen', pattern: 'pick-picture', prompt: 'Pick every arrow the turn leaves unchanged.', difficulty: 3,
    generate: (r) => {
      const { R, w } = niceSpin(r, [90, 120]);
      const s = spokeOf(w), perp = P3(normalize(sub(s, scale(w, dot(s, w))))), other = P3(normalize(add(w, perp)));
      const pool: [V3, boolean][] = [[w, true], [sc3(w, -1), true], [sc3(w, 1.6), true], [perp, false], [other, false], [rot3(R, perp), false]];
      const pickTrue = r.int(1, 2), goods = r.shuffle(pool.filter((p) => p[1])).slice(0, pickTrue), bads = r.shuffle(pool.filter((p) => !p[1])).slice(0, 4 - pickTrue);
      const all = r.shuffle([...goods, ...bads]);
      return { R, w, cards: all.map((p) => p[0]), good: all.map((p) => p[1]) };
    },
    scene: ({ R }) => scene3([floor3(3), ...twoFrames(R), tagR(V, 0, 'grey → colour'), tagR(V, 1, 'R v = v ?', 'accent')], V),
    widget: ({ cards }) => ({ k: 'pick', options: cards.map((v) => card3([floor3(2.4), ...axes3(I3, 1, 'fixed', ['x', 'y', 'z'], O3, 1.4), ar3(O3, sc3(v, 1.15), 'accent', 'v', 5)])) }),
    truth: ({ good }) => good.map((g, k) => (g ? k : -1)).filter((k) => k >= 0),
    reveal: ({ w }) => [line3(w, 'truth', 4.4), tagR(V, 2, 'the axis: λ = 1', 'truth')],
    hints: ({ R, w }) => [
      [tagL(V, 0, 'R v = v: unmoved')],
      colsOf(I3).map((c, j) => seg3(c, colsOf(R)[j]!, 'hint', true, 2)),
      [line3(w, 'hint', 4.4), tagL(V, 1, 'only this line')],
      [tagL(V, 2, '±, any length')],
    ],
    misconceptions: [
      { test: (p, i) => i.good.some((g, k) => g && !p.includes(k) && dot(i.cards[k]!, i.w) < 0), hint: () => [tagL(V, 3, '−ω stays put too')] },
      { test: (p, i) => p.some((k) => !i.good[k]), hint: () => [tagL(V, 3, 'off-axis arrows swing')] },
    ],
  }));
}
{
  // The turn is shown, not told: a top view of the plane across ω with a spoke v and its image Rv.
  // Rv is v turned by θ, which is what multiplying by e^(iθ) does in the complex plane.
  type I = { th: number; v0: number };
  const K = 1.9, IC: V2 = [-3.7, -0.3], IR = 1.05;
  probes.push(defineProbe<I, V2>({
    id: 'rigid.rotation-eigen/eigen-plane', concept: 'rigid.rotation-eigen', pattern: 'place-point', prompt: 'Place the eigenvalue e^(iθ).', difficulty: 3,
    generate: (r) => ({ th: r.pick([30, 45, 60, 90, 120, 135, 150]), v0: r.pick([-40, 20, 100, 160, 210]) }),
    scene: ({ th, v0 }) => scene2([-5.4, -2.3, 5.0, 2.4],
      seg([-2.4, 0], [2.7, 0], 'fixed', 1.4), seg([0, -2.2], [0, 2.3], 'fixed', 1.4), txt([2.95, 0.25], 'Re', 'fixed', 14), txt([0.3, 2.25], 'Im', 'fixed', 14),
      circ([0, 0], K, 'fixed', true), pt([K, 0], 'given', '1', 6), txt([K + 0.2, -0.4], '(axis)', 'given', 13),
      circ(IC, IR, 'fixed', true), pt(IC, 'given', undefined, 4), txt([IC[0] - 0.45, IC[1] - 0.35], 'ω ⊙', 'given', 13),
      arr(IC, pol(IR, v0 * DEG, IC), 'given', 'v', 2.5), arr(IC, pol(IR, (v0 + th) * DEG, IC), 'accent', 'Rv', 2.5),
      ...curl(IC, 0.5, v0 * DEG, (v0 + th) * DEG, 'accent'),
      txt([IC[0], 1.75], 'across ω', 'given', 15), txt([IC[0], -1.85], 'R turns v', 'given', 14)),
    widget: () => ({ k: 'point', start: [-0.8, -1.2], snap: 0.05 }),
    truth: ({ th }) => pol(K, th * DEG),
    tolerance: 0.2,
    reveal: ({ th }) => [truthText([IC[0], 1.3], `θ = ${th}°`, 16), truthPoint(pol(K, th * DEG), 'e^(iθ)'), { k: 'point', at: pol(K, -th * DEG), role: 'truth', size: 6, label: 'e^(−iθ)' }, ...curl([0, 0], 0.7, 0, th * DEG, 'truth')],
    hints: ({ th }) => [
      [ring([K, 0], 0.35), note([K + 0.75, 0.85], 'axis: unmoved', 13)],
      [circ([0, 0], K, 'hint'), arr([0, 0], [K - 0.1, 0], 'hint', undefined, 2.5), note([K / 2, -0.35], 'v ↔ 1', 14), note([4.0, 1.7], '|λ| = 1', 16)],
      [arc([0, 0], K + 0.25, th > 90 ? PI / 2 : 0, th > 90 ? PI : PI / 2, 'hint'), note([4.0, 1.0], th > 90 ? 'past i' : 'before i', 15)],
      [...curl([0, 0], 0.8, 0, th * DEG * 0.5, 'hint'), note([4.0, -0.6], 'same turn as v', 15)],
    ],
    misconceptions: [
      { test: (p, { th }) => Math.abs(p[1]) < 0.2 && Math.abs(p[0] - K * Math.cos(th * DEG)) < 0.25, hint: () => [note([3.8, -1.5], 'λ is complex: lift it', 15)] },
      { test: (p, { th }) => norm(sub(p, pol(K, -th * DEG))) < 0.2, hint: () => [note([3.8, -1.5], 'that is e^(−iθ)', 15)] },
    ],
  }));
}
{
  // What is summed and which turns are allowed vary, so the interval must be built from the eigenvalues each time.
  type Mode = 'tr' | 'z2' | 'band';
  type I = { lo: number; th: number; mode: Mode; a0: number; a1: number };
  const BANDS: [number, number][] = [[60, 120], [0, 90], [90, 180], [0, 120], [60, 180], [0, 60], [120, 180]];
  const val = (i: I, t: number) => (i.mode === 'z2' ? 2 * Math.cos(t) : 1 + 2 * Math.cos(t));
  const ends = (i: I): [number, number] => i.mode === 'band' ? [rnd(val(i, i.a1 * DEG), 6), rnd(val(i, i.a0 * DEG), 6)] : [rnd(val(i, PI), 6), rnd(val(i, 0), 6)];
  const thOfV = (i: I, x: number) => { const c = i.mode === 'z2' ? x / 2 : (x - 1) / 2; return Math.abs(c) <= 1 ? Math.acos(c) : null; };
  probes.push(defineProbe<I, [number, number]>({
    id: 'rigid.rotation-eigen/trace-range', concept: 'rigid.rotation-eigen', pattern: 'mark-interval', prompt: 'Mark every value tr R can take.', difficulty: 3,
    promptFor: (i) => (i.mode === 'tr' ? 'Mark every value tr R can take.' : i.mode === 'z2' ? 'Mark every value R₁₁ + R₂₂ can take.' : 'Mark every tr R for these turns.'),
    generate: (r) => {
      const mode = r.pick(['tr', 'z2', 'band', 'band'] as const), [a0, a1] = r.pick(BANDS);
      return { lo: r.pick([-4, -3]), th: r.pick([45, 120, 150]), mode, a0, a1 };
    },
    scene: (i) => {
      const e1 = pol(1, i.th * DEG), e2 = pol(1, -i.th * DEG), v = val(i, i.th * DEG);
      return scene2([i.lo - 0.6, -2.3, 5.6, 2.5],
        { k: 'numberline', from: i.lo, to: 5, step: 1, role: 'fixed' }, seg([0, -1.6], [0, 1.6], 'fixed', 1), txt([0.3, 1.5], 'Im', 'fixed', 13),
        circ([0, 0], 1, 'fixed', true), pt([1, 0], i.mode === 'z2' ? 'fixed' : 'given', '1', 6), pt(e1, 'given', 'e^(iθ)', 6), pt(e2, 'given', 'e^(−iθ)', 6),
        pt([v, 0], 'accent', `at ${i.th}°`, 7),
        i.mode === 'z2' ? txt([3.4, 1.8], 'turn about z', 'given', 16) : txt([3.4, 1.8], 'tr R = sum of λ', 'given', 16),
        i.mode === 'z2' && txt([3.4, 1.2], 'R₁₁ + R₂₂ = ?', 'accent', 16),
        i.mode === 'band' && txt([3.4, 1.2], `θ: ${i.a0}° to ${i.a1}°`, 'accent', 16),
        i.mode === 'tr' && txt([3.4, 1.2], 'any θ', 'accent', 16));
    },
    widget: ({ lo }) => ({ k: 'interval', min: lo, max: 5, step: 0.5 }),
    live: (i, p) => p.flatMap((x): El2[] => { const t = thOfV(i, x); return t === null ? [] : [pt(pol(1, t), 'pred', undefined, 4), pt(pol(1, -t), 'pred', undefined, 4)]; }),
    truth: (i) => ends(i),
    reveal: (i) => { const [a, b] = ends(i), ts = i.mode === 'band' ? [i.a0, i.a1] : [0, 180];
      return [{ k: 'interval', a, b, y: 0, role: 'truth' }, ...ts.flatMap((t) => [pol(1, t * DEG), pol(1, -t * DEG)]).map((q): El2 => ({ k: 'point', at: q, role: 'truth', size: 5 })),
      truthText([1, -1.6], `${n(rnd(a))} ≤ ${i.mode === 'z2' ? 'R₁₁ + R₂₂' : 'tr R'} ≤ ${n(rnd(b))}`, 18)]; },
    hints: (i) => [
      i.mode === 'z2' ? [ring(pol(1, i.th * DEG), 0.3), ring(pol(1, -i.th * DEG), 0.3), note([1.5, -0.6], 'this pair only', 14)] : [ring([1, 0], 0.3), note([1.5, -0.6], 'always 1', 14)],
      [note([3.4, 0.5], i.mode === 'z2' ? 'sum = 2cos θ' : 'tr = 1 + 2cos θ', 16)],
      [note([3.4, -1.0], i.mode === 'band' ? 'bigger θ: smaller' : 'largest at θ = 0', 15)],
      [i.mode === 'band' ? note([3.4, -1.6], `ends: θ = ${i.a0}°, ${i.a1}°`, 15) : note([3.4, -1.6], 'smallest at θ = π', 15)],
    ],
    misconceptions: [
      { test: ([a, b], i) => i.mode !== 'z2' && Math.abs(a - (ends(i)[0] - 1)) < 0.3 && Math.abs(b - (ends(i)[1] - 1)) < 0.3, hint: () => [note([-1, 1.9], 'add the 1 of the axis', 15)] },
      { test: ([a, b], i) => i.mode === 'tr' && Math.abs(a + 3) < 0.3 && Math.abs(b - 3) < 0.3, hint: () => [note([-1, 1.9], 'axis part is just 1', 15)] },
      { test: ([a, b], i) => i.mode === 'z2' && Math.abs(a + 1) < 0.3 && Math.abs(b - 3) < 0.3, hint: () => [note([-1, 1.9], 'no axis term here', 15)] },
      { test: ([a, b], i) => i.mode === 'band' && Math.abs(a + 1) < 0.3 && Math.abs(b - 3) < 0.3, hint: () => [note([-1, 1.9], 'only these turns', 15)] },
    ],
  }));
}
{
  // ω̂ sends ω to 0 and turns every spoke across ω by a quarter turn, stretched by ‖ω‖: eigenvalues 0 and ±i‖ω‖.
  type I = { k: number; a0: number; cards: V2[] };
  const L0: V2 = [-3.9, -0.3], P0: V2 = [3.9, -0.1], SP = 1.0, CS = 0.8;
  const cstr = ([re, im]: V2) => {
    if (Math.abs(im) < 1e-9) return n(re);
    const m = Math.abs(im) === 1 ? '' : n(Math.abs(im));
    return `${Math.abs(re) < 1e-9 ? (im < 0 ? '−' : '') : `${n(re)} ${im < 0 ? '−' : '+'} `}${m}i`;
  };
  const isEig = ([re, im]: V2, k: number) => Math.abs(re) < 1e-9 && (Math.abs(im) < 1e-9 || Math.abs(Math.abs(im) - k) < 1e-9);
  const plane = (c: V2, R: number, s: number, role: Role = 'fixed'): El2[] => [
    arr([c[0] - R, c[1]], [c[0] + R + 0.2, c[1]], role, undefined, 1.2), arr([c[0], c[1] - R], [c[0], c[1] + R + 0.2], role, undefined, 1.2),
    txt([c[0] + R + 0.15, c[1] - 0.32], 'Re', role, 12), txt([c[0] + 0.35, c[1] + R + 0.1], 'Im', role, 12),
    ...[-1, 1].flatMap((t): El2[] => [seg([c[0] + t * s, c[1] - 0.08], [c[0] + t * s, c[1] + 0.08], role, 1.2), seg([c[0] - 0.08, c[1] + t * s], [c[0] + 0.08, c[1] + t * s], role, 1.2)]),
  ];
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.rotation-eigen/hat-eigen', concept: 'rigid.rotation-eigen', pattern: 'pick-picture', prompt: 'Pick every eigenvalue of ω̂.', difficulty: 3,
    generate: (r) => {
      const k = r.pick([0.5, 1, 1.5, 2]), good: V2[] = [[0, 0], [0, k], [0, -k]];
      const badPool: V2[] = [[k, 0], [-k, 0], [1, 0], [0, 1], [0, -1], [0, k * k], [k, k], [-1, 0]];
      const bad = badPool.filter((b, j) => !isEig(b, k) && Math.abs(b[1]) <= 2 && badPool.findIndex((q) => q[0] === b[0] && q[1] === b[1]) === j);
      const nGood = r.int(1, 3);
      return { k, a0: r.pick([10, 25, 40, -20]) * DEG, cards: r.shuffle([...r.shuffle(good).slice(0, nGood), ...r.shuffle(bad).slice(0, 5 - nGood)]) };
    },
    scene: ({ k, a0 }) => scene2([-6.6, -2.9, 6.6, 2.9],
      circ(L0, 0.2, 'given'), pt(L0, 'given', undefined, 4), txt([L0[0] - 0.75, L0[1] - 0.4], 'ω ⊙', 'accent', 16), circ(L0, SP, 'fixed', true),
      arr(L0, pol(SP, a0, L0), 'given', 'v', 3), arr(L0, pol(SP * k, a0 + PI / 2, L0), 'accent', 'ω̂v', 3.2),
      txt([L0[0] - 1.9, 2.5], `‖ω‖ = ${n(k)}`, 'accent', 17), txt([0.1, 1.4], 'ω̂v = ω × v', 'given', 16), txt([0.1, 0.6], 'ω̂v = λv ?', 'given', 16),
      ...plane(P0, 2.4, 1), txt([P0[0] + 1.7, 2.3], 'λ plane', 'fixed', 13)),
    widget: ({ cards }) => ({ k: 'pick', options: cards.map((v) => card2([-2.7, -2.3, 2.7, 2.3], ...plane([0, 0], 2.0, CS), pt([v[0] * CS, v[1] * CS], 'accent', undefined, 7), txt([v[0] * CS + (v[0] > 0 ? 0.2 : 0.75), v[1] * CS + (v[1] > 0 ? -0.45 : 0.42)], cstr(v), 'given', 18))) }),
    truth: ({ k, cards }) => cards.map((v, j) => (isEig(v, k) ? j : -1)).filter((j) => j >= 0),
    reveal: ({ k }) => [
      ...([[0, 0], [0, k], [0, -k]] as V2[]).map((v) => ({ k: 'point', at: [P0[0] + v[0], P0[1] + v[1]], role: 'truth', size: 7, label: cstr(v) }) as El2),
      truthText([0.1, -1.6], 'ω: λ = 0', 15), truthText([0.1, -2.3], 'turn 90° = ×i', 15)],
    hints: ({ k, a0 }) => [
      [ring(L0, 0.4), note([L0[0] + 0.1, -2.55], 'ω̂ω = ω × ω', 14)],
      [...curl(L0, 0.7, a0, a0 + PI / 2, 'hint'), note([0.1, -0.2], 'ω̂v ⟂ v', 15)],
      [note([0.1, -0.95], 'quarter turn = ×i', 15)],
      [note([0.1, -1.7], `length ×${n(k)}`, 15), circ(P0, k, 'hint', true)],
    ],
    misconceptions: [
      { test: (p, { cards }) => p.some((j) => Math.abs(cards[j]![1]) < 1e-9 && Math.abs(cards[j]![0]) > 1e-9), hint: () => [note([0.1, 2.3], 'ω̂v ⟂ v: not real', 15)] },
      { test: (p, { k, cards }) => k !== 1 && p.some((j) => Math.abs(cards[j]![0]) < 1e-9 && Math.abs(Math.abs(cards[j]![1]) - 1) < 1e-9), hint: () => [note([0.1, 2.3], 'stretched by ‖ω‖', 15)] },
      { test: (p, { cards }) => cards.some((v, j) => Math.hypot(v[0], v[1]) < 1e-9 && !p.includes(j)), hint: () => [note([0.1, 2.3], 'ω̂ω = 0: λ = 0', 15)] },
    ],
  }));
}

// ═════════════ rigid.exp-coords-rotation ═════════════
{
  type I = { w: V3; th: number; show: boolean };
  const V = cam({ distance: 6.6, target: [0, 0, 0.4] });
  const R = ({ w, th }: I) => expSO3(w, th * DEG);
  /** Tick marks every 15° along the path of spoke s turned about w. */
  const ticks = (w: V3, s: V3, th: number): El3[] => {
    const f = sc3(w, dot(w, s));
    return Array.from({ length: Math.floor(th / 15) + 1 }, (_, k) => { const q = rot3(expSO3(w, k * 15 * DEG), s), d = sub(q, f); return seg3(add3(f, sc3(d, 0.88)), add3(f, sc3(d, 1.14)), 'hint', false, 2); });
  };
  probes.push(defineProbe<I, V3>({
    id: 'rigid.exp-coords-rotation/draw-r', concept: 'rigid.exp-coords-rotation', pattern: 'place-point', prompt: 'Place the tip of r = ωθ.', difficulty: 3,
    generate: (r) => {
      const w = r() < 0.75 ? sc3(E[r.pick(AXES)], r.sign()) : sc3(r.pick(AXPOOL.slice(3, 6)), r.sign());
      return { w: w[2] < -0.5 ? sc3(w, -1) : w, th: r.pick([45, 60, 90, 120, 135]), show: r() < 0.5 };
    },
    scene: (i) => scene3([floor3(4), ...twoFrames(R(i)), tagR(V, 0, 'grey → colour'), tagR(V, 1, '‖r‖ = θ in rad', 'accent'), i.show && tagR(V, 2, `turn θ = ${i.th}°`)], V),
    widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.05 }),
    truth: ({ w, th }) => sc3(w, th * DEG),
    tolerance: 0.2,
    reveal: ({ w, th }) => [ar3(O3, sc3(w, th * DEG), 'truth', `r, ‖r‖ = ${n(rnd(th * DEG))}`, 4)],
    hints: (i) => { const s = spokeOf(i.w); return [
      [tagL(V, 0, 'axis: what stays')],
      [nudge3(O3, sc3(i.w, 0.7), 'thumb along r'), ...curl3(i.w, 0.7, 0.3, 'hint')],
      [path3(turnPath(i.w, s, i.th * DEG), 'hint'), ring3(s, 0.12), ...ticks(i.w, s, i.th), tagL(V, 1, 'ticks: every 15°')],
      [tagL(V, 2, `turn = ${i.th}° = ${n(rnd(i.th * DEG))} rad`)],
    ]; },
    misconceptions: [
      { test: (p, { w, th }) => Math.abs(th * DEG - 1) > 0.3 && norm(sub(p, w)) < 0.2, hint: () => [tagL(V, 3, 'length = angle, not 1')] },
      { test: (p, { w, th }) => norm(add(p, sc3(w, th * DEG))) < 0.2, hint: () => [tagL(V, 3, 'curl the other way')] },
    ],
  }));
}
{
  type I = { r: V3; lab: string };
  const Vof = (r: V3) => (norm(r) > 2.5 ? cam({ distance: 8, target: [0, 0, 0.9] }) : cam({ distance: 6.4, target: [0, 0, 0.45] }));
  const POOL: [V3, number, string][] = [[[0, 0, 1], 90, 'π/2'], [[0, 0, 1], 45, 'π/4'], [[1, 0, 0], 90, 'π/2'], [[0, 1, 0], 90, 'π/2'], [[0, -1, 0], 90, 'π/2'],
    [[-1, 0, 0], 90, 'π/2'], [[0, 0, 1], 180, 'π'], [[1, 0, 0], 135, '3π/4'], [[0, 1, 0], 45, 'π/4'], [P3(normalize([1, 1, 1])), 120, '2π/3']];
  const Rof = (r: V3) => expSO3(r);
  probes.push(defineProbe<I, Mat>({
    id: 'rigid.exp-coords-rotation/frame-from-r', concept: 'rigid.exp-coords-rotation', pattern: 'place-frame', prompt: 'Turn the frame by this r.', difficulty: 3,
    generate: (g) => { const [w, d, lab] = g.pick(POOL); return { r: sc3(w, d * DEG), lab }; },
    scene: ({ r, lab }) => scene3([floor3(4), ...axes3(I3, 1.5, 'fixed', ['x', 'y', 'z'], O3, 1.6), ar3(O3, r, 'accent', `r = ${fmtV(r)}`, 4), ...curl3(r, norm(r) * 0.75, 0.28, 'accent'),
      tagR(Vof(r), 0, `‖r‖ = ${lab}`, 'accent')], Vof(r)),
    widget: () => ({ k: 'frame3', start: homog(I3, O3) }),
    truth: ({ r }) => homog(Rof(r), O3),
    reveal: ({ r }) => [fr3(Rof(r), 'truth', 'e^(r̂)', 1.1)],
    hints: ({ r, lab }) => { const w = normalize(r), s = spokeOf(w), V = Vof(r); return [
      [ring3(r, 0.2), tagL(V, 0, 'axis along r')],
      [...curl3(w, 1.1, 0.5, 'hint'), tagL(V, 1, 'right-hand curl')],
      [tagL(V, 2, `angle ${lab} rad`)],
      [path3(turnPath(w, s, norm(r) / 2), 'hint'), ring3(rot3(expSO3(w, norm(r) / 2), s), 0.12), tagL(V, 3, 'halfway there')],
    ]; },
    misconceptions: [{ test: (p, { r }) => isFrameClose(p, Rof(sc3(r, -1))) && norm(r) < 3, hint: ({ r }) => [tagL(Vof(r), 4, 'turn the other way')] }],
  }));
}
{
  type I = { ax: 'y' | 'z'; th: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.2] });
  const P0: V3 = [1, 0, 0];
  probes.push(defineProbe<I, V3>({
    id: 'rigid.exp-coords-rotation/double-r', concept: 'rigid.exp-coords-rotation', pattern: 'place-point', prompt: 'Double r. Where does (1, 0, 0) land?', difficulty: 2,
    generate: (r) => ({ ax: r.pick(['y', 'z'] as const), th: r.pick([30, 45, 60, 75, 90]) }),
    scene: ({ ax, th }) => {
      const r = sc3(E[ax], th * DEG), q = rot3(expSO3(E[ax], th * DEG), P0);
      return scene3([floor3(3), ...axes3(I3, 1.4, 'fixed', ['x', 'y', 'z'], O3, 1.4), ar3(O3, r, 'accent', `r = ${fmtV(r)}`, 4),
        pt3(P0, 'given', '(1, 0, 0)', 0.08), path3(turnPath(E[ax], P0, th * DEG), 'given'), pt3(q, 'given', 'with r', 0.07),
        tagR(V, 0, 'now use 2r', 'accent')], V);
    },
    widget: () => ({ k: 'point3', start: [0.5, 0.5, 1.2], snap: 0.05 }),
    truth: ({ ax, th }) => rot3(expSO3(E[ax], 2 * th * DEG), P0),
    tolerance: 0.15,
    reveal: ({ ax, th }) => [pt3(rot3(expSO3(E[ax], 2 * th * DEG), P0), 'truth', 'with 2r', 0.1), path3(turnPath(E[ax], P0, 2 * th * DEG), 'truth')],
    hints: ({ ax, th }) => [
      [ring3(rot3(expSO3(E[ax], th * DEG), P0), 0.15)],
      [tagL(V, 0, 'twice the angle')],
      [path3(turnPath(E[ax], P0, 2 * PI, 40), 'hint', true), tagL(V, 1, 'same circle')],
      [path3(turnPath(E[ax], rot3(expSO3(E[ax], th * DEG), P0), (th * DEG) / 2), 'hint'), tagL(V, 2, 'keep going')],
    ],
    misconceptions: [
      { test: (p, { ax, th }) => norm(sub(p, sc3(rot3(expSO3(E[ax], th * DEG), P0), 2))) < 0.2, hint: () => [tagL(V, 3, 'angle doubles, not reach')] },
      { test: (p, { ax, th }) => norm(sub(p, rot3(expSO3(E[ax], th * DEG), P0))) < 0.12, hint: () => [tagL(V, 3, 'turn θ more')] },
    ],
  }));
}

// ═════════════ rigid.exp-many-to-one ═════════════
{
  type I = { w: V3; th: number };
  // a vertical axis needs a taller view: the second r is up to 3π/2 long
  const Vof = (w: V3) => (Math.abs(w[2]) > 0.5 ? cam({ distance: 10.5, target: sc3(w, -1.1), pitch: 0.3 }) : cam({ distance: 8.2, target: [0, 0, 0.3], pitch: 0.45 }));
  const spoke = (w: V3) => sc3(spokeOf(w), 1.2);
  const back = (w: V3, th: number, role: Role): El3 => ({ k: 'path3', pts: turnPath(sc3(w, -1), spoke(w), 2 * PI - th * DEG, 40), role, dash: true, width: 2.5 });
  const Rof = (p: readonly number[]) => expSO3(p);
  probes.push(defineProbe<I, V3>({
    id: 'rigid.exp-many-to-one/second-arrow', concept: 'rigid.exp-many-to-one', pattern: 'place-point', prompt: 'Place another r giving the same frame.', difficulty: 4,
    generate: (r) => ({ w: sc3(E[r.pick(AXES)], r.sign()), th: r.pick([90, 120, 135, 150]) }),
    scene: ({ w, th }) => scene3([floor3(7), ...axes3(I3, 1.6, 'fixed', ['x', 'y', 'z'], O3, 1.4), ...axes3(expSO3(w, th * DEG), 1.3, undefined, ['x′', 'y′', 'z′']),
      ar3(O3, sc3(w, th * DEG), 'accent', `r = ωθ, θ = ${th}°`, 4), tagR(Vof(w), 0, 'grey → colour'), tagR(Vof(w), 1, 'another r, same turn?', 'accent')], Vof(w)),
    widget: () => ({ k: 'point3', start: [0, 0, 0], snap: 0.05 }),
    truth: ({ w, th }) => sc3(w, -(2 * PI - th * DEG)),
    judge: (p, { w, th }) => {
      const r = sc3(w, th * DEG), e = rotErr(Rof(p), Rof(r));
      return { ok: e <= 12 && norm(sub(p, r)) > 0.6, err: norm(sub(p, r)) > 0.6 ? e / 12 : 99 };
    },
    reveal: ({ w, th }) => [ar3(O3, sc3(w, -(2 * PI - th * DEG)), 'truth', `−ω (2π − θ)`, 4), path3(turnPath(w, spoke(w), th * DEG), 'truth'), back(w, th, 'truth'),
      pt3(spoke(w), 'truth', 'spoke', 0.06), { k: 'sphere3', c: rot3(expSO3(w, th * DEG), spoke(w)), r: 0.14, role: 'truth', opacity: 0.35 }, tagR(Vof(w), 2, 'both: same spot', 'truth')],
    hints: ({ w, th }) => [
      [ring3(sc3(w, th * DEG), 0.25), tagL(Vof(w), 0, 'this turns θ')],
      [nudge3(O3, sc3(w, -1), 'other way'), tagL(Vof(w), 1, 'flip the axis…')],
      [tagL(Vof(w), 2, '…then turn 2π − θ'), back(w, th, 'hint'), ring3(rot3(expSO3(w, th * DEG), spoke(w)), 0.14)],
      [tagL(Vof(w), 3, `2π − θ = ${n(rnd(2 * PI - th * DEG))} rad`)],
    ],
    misconceptions: [{ test: (p, { w, th }) => norm(add(p, sc3(w, th * DEG))) < 0.3, hint: ({ w }) => [tagL(Vof(w), 4, '−ω alone turns back')] }],
  }));
}
{
  type Cd = { ax: Ax; th: number };
  type I = { cards: Cd[] };
  const ID = [0, 360, -360, 720], NOT = [90, 180, -180, 270, 540, 120, -90];
  const spiral = (th: number) => (s: number): V2 => { const r0 = 0.42 + (0.13 * s) / (2 * PI); return [r0 * Math.cos(Math.sign(th) * s), r0 * Math.sin(Math.sign(th) * s) - 0.05]; };
  const cardOf = ({ ax, th }: Cd): Scene2 => {
    const T = Math.abs(th * DEG), f = spiral(th);
    return card2([-1.5, -1.35, 1.5, 1.35], txt([0, 1.05], `about ${ax}`, 'given', 15), txt([0, -1.1], `θ = ${th}°`, 'given', 17), pt([0, -0.05], 'given', undefined, 3),
      T > 0 && { k: 'param', f, from: 0, to: T * 0.96, role: 'accent', width: 2.5 }, T > 0 && arr(f(T * 0.93), f(T), 'accent', undefined, 2.5),
      T === 0 && pt([0.42, -0.05], 'accent', undefined, 5));
  };
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.exp-many-to-one/pick-identity', concept: 'rigid.exp-many-to-one', pattern: 'pick-picture', prompt: 'Pick every turn that changes nothing.', difficulty: 2,
    generate: (r) => {
      const k = r.int(2, 3), ids = r.shuffle([...ID]).slice(0, k), nots = r.shuffle([...NOT]).slice(0, 6 - k);
      return { cards: r.shuffle([...ids, ...nots]).map((th) => ({ ax: r.pick(AXES), th })) };
    },
    scene: () => scene2([-6, -2.6, 6, 2.6], { k: 'frame', pose: { t: 0, x: -1.5, y: -0.6 }, len: 1.2, role: 'given', label: 'frame' },
      ...curl([-1.5, -0.6], 1.6, 0.3, 2 * PI - 0.2, 'accent'), txt([3.2, 1.2], 'e^(ω̂θ) = I ?', 'given', 26), txt([3.2, 0.1], 'lands back home?', 'accent', 18)),
    widget: ({ cards }) => ({ k: 'pick', options: cards.map(cardOf) }),
    truth: ({ cards }) => cards.map((c, k) => (ID.includes(c.th) ? k : -1)).filter((k) => k >= 0),
    reveal: () => [truthText([3.2, -1.2], 'θ = whole turns', 20)],
    hints: ({ cards }) => {
      const ids = cards.filter((c) => ID.includes(c.th));
      return [
        [note([3.2, -0.8], 'full turns: home', 16)],
        [note([3.2, -1.4], 'θ = k · 360°, any axis', 16)],
        [note([3.2, -2.0], `${ids.length} cards fit`, 16)],
        [note([-4.2, 1.9], ids.some((c) => c.th === 0) ? 'θ = 0 counts' : ids.some((c) => c.th < 0) ? '−360° counts' : '720° counts', 16)],
      ];
    },
    misconceptions: [
      { test: (p, { cards }) => p.some((k) => Math.abs(cards[k]!.th) === 180), hint: () => [note([-4.2, 1.3], 'half-turn flips', 16)] },
      { test: (p, { cards }) => cards.some((c, k) => c.th === 0 && !p.includes(k)), hint: () => [note([-4.2, 1.3], 'no turn is I too', 16)] },
    ],
  }));
}
{
  type I = { to: number };
  const N = 31, f = (t: number) => { const m = ((t % (2 * PI)) + 2 * PI) % (2 * PI); return Math.min(m, 2 * PI - m); };
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.exp-many-to-one/shortest-length', concept: 'rigid.exp-many-to-one', pattern: 'sketch-curve', prompt: 'Sketch the shortest ‖r‖ as the turn grows.', difficulty: 3,
    generate: (r) => ({ to: r.pick([2 * PI, 3 * PI]) }),
    scene: ({ to }) => {
      const xt: [number, string][] = [[PI, 'π'], [2 * PI, '2π'], ...(to > 2 * PI ? [[3 * PI, '3π'] as [number, string]] : [])];
      return scene2([-1.4, -1.0, to + 4.8, 4.2],
        ...plotAxes(0, to, -0.3, 3.7, xt, [[PI, 'π'], [PI / 2, 'π/2']], 'φ', 'shortest ‖r‖'),
        txt([to + 2.6, 2.6], 'turn φ about ω', 'given', 16), txt([to + 2.6, 1.8], '‖r‖ ≤ π always?', 'accent', 16));
    },
    widget: ({ to }) => ({ k: 'sketch', from: 0, to, samples: N, yMin: -0.3, yMax: 3.7 }),
    truth: ({ to }) => samples(0, to, N, f),
    reveal: ({ to }) => [{ k: 'curve', f, from: 0, to, role: 'truth', width: 3 }],
    hints: ({ to }) => [
      [ring([0, 0], 0.25), note([0.9, 0.5], 'φ = 0: r = 0', 14)],
      [nudge([0.2, 0.3], [1.3, 1.4], 'grows like φ')],
      [mark([PI, PI], 'peak at π'), mark([2 * PI, 0], 'back to 0')],
      [{ k: 'curve', f, from: PI, to: 1.4 * PI, role: 'hint', width: 3 }, note([to + 2.6, 0.6], 'past π: go back', 15)],
    ],
    misconceptions: [{ test: (p, { to }) => rms(p, samples(0, to, N, (t) => Math.min(t, 3.7))) < 0.5, hint: ({ to }) => [note([to + 2.6, 1.0], 'turn the short way', 15)] }],
  }));
}
{
  // r(t) = (t, ε, 0) runs past r = 0 (the frame passes I). The frames hardly change, but the unit axis ω = r/‖r‖
  // swings across in a tiny stretch of t: near I the axis is not a smooth function of the rotation.
  type I = { eps: number; comp: 'x' | 'y' };
  const N = 33, T = 0.4, G = 5.2, CR: V2 = [-4.5, -0.35], X0 = 3.4, XS = 7.5;
  const X = (t: number) => X0 + t * XS, tOf = (x: number) => (x - X0) / XS;
  const om = ({ eps, comp }: I) => (x: number) => { const t = tOf(x), m = Math.hypot(t, eps); return comp === 'x' ? t / m : eps / m; };
  const rp = (t: number, eps: number): V2 => [CR[0] + t * G, CR[1] + eps * G];
  const lab = (c: I['comp']) => `ω_${c}`;
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.exp-many-to-one/axis-jump', concept: 'rigid.exp-many-to-one', pattern: 'sketch-curve', prompt: 'Sketch the axis as the frame passes I.', difficulty: 4,
    promptFor: ({ comp }) => `Sketch ${lab(comp)} as the frame passes I.`,
    generate: (r) => ({ eps: r.pick([0.03, 0.05]) * r.sign(), comp: r.pick(['x', 'x', 'y'] as const) }),
    scene: (i) => scene2([-7.4, -2.9, 7.6, 2.9],
      // the r-plane (top view of r = ωθ): the path is a straight line passing just beside r = 0
      arr([CR[0] - 2.5, CR[1]], [CR[0] + 2.6, CR[1]], 'fixed', undefined, 1.2), arr([CR[0], CR[1] - 1.6], [CR[0], CR[1] + 1.9], 'fixed', undefined, 1.2),
      txt([CR[0] + 2.85, CR[1] - 0.05], 'r_x', 'fixed', 13), txt([CR[0] + 0.35, CR[1] + 2.05], 'r_y', 'fixed', 13),
      pt(CR, 'given', undefined, 5), txt([CR[0] - 0.3, CR[1] - 0.35 * Math.sign(i.eps)], 'I', 'given', 15),
      arr(rp(-T, i.eps), rp(T, i.eps), 'accent', undefined, 2.5), txt([rp(-T, i.eps)[0], rp(-T, i.eps)[1] + 0.4 * Math.sign(i.eps)], 't = −0.4', 'accent', 12),
      txt([rp(T, i.eps)[0] - 0.1, rp(T, i.eps)[1] + 0.4 * Math.sign(i.eps)], '0.4', 'accent', 12),
      txt([CR[0], 2.55], `r(t) = (t, ${n(i.eps)}, 0)`, 'given', 15), txt([CR[0], -2.45], 'every frame ≈ I', 'fixed', 13),
      // the plot of the asked component of ω against t
      seg([X(-T) - 0.1, 0], [X(T) + 0.3, 0], 'fixed', 1.4), seg([X(0), -1.35], [X(0), 1.45], 'fixed', 1.2),
      ...[-1, 1].flatMap((y): El2[] => [seg([X(-T), y], [X(T), y], 'fixed', 0.6, true), txt([X(-T) - 0.35, y], y > 0 ? '1' : '−1', 'fixed', 12)]),
      ...[-T, -T / 2, T / 2, T].flatMap((t): El2[] => [seg([X(t), -0.08], [X(t), 0.08], 'fixed', 1.2), txt([X(t), -0.32], n(t), 'fixed', 11)]),
      txt([X(T) + 0.55, 0.2], 't', 'fixed', 14), txt([X(0) + 0.5, 1.7], lab(i.comp), 'accent', 17), txt([X(0), 2.45], 'ω = unit axis', 'given', 14)),
    widget: () => ({ k: 'sketch', from: X(-T), to: X(T), samples: N, yMin: -1.4, yMax: 1.4 }),
    truth: (i) => samples(X(-T), X(T), N, om(i)),
    judge: (p, i) => {
      const t = samples(X(-T), X(T), N, om(i)), e = rms(p, t);
      const ends = Math.abs(p[0]! - t[0]!) <= 0.35 && Math.abs(p[N - 1]! - t[N - 1]!) <= 0.35;
      const near = [N / 2 - 4, N / 2 + 3].every((k) => Math.abs(p[Math.round(k)]! - t[Math.round(k)]!) <= 0.4);
      return { ok: e <= 0.3 && ends && near, err: e };
    },
    reveal: (i) => [{ k: 'curve', f: om(i), from: X(-T), to: X(T), role: 'truth', width: 3 },
      ...[-T, -0.1, 0, 0.1, T].map((t) => ({ k: 'segment', a: CR, b: rp(t, i.eps), role: 'truth', width: 1.4 }) as El2), truthText([X(0), -1.75], 'axis swings fast', 15)],
    hints: (i) => [
      [ring(rp(0, i.eps), 0.35), note([CR[0] + 1.3, CR[1] - 0.85], 'closest to I', 14)],
      [note([X(0), -2.3], 'ω = r/‖r‖', 15)],
      [...[-T, -0.1, 0, 0.1, T].map((t) => seg(CR, rp(t, i.eps), 'hint', 1.6)), mark([X(-T), om(i)(X(-T))]), mark([X(T), om(i)(X(T))])],
      [{ k: 'curve', f: om(i), from: X(-T), to: X(-0.12), role: 'hint', width: 3 }],
    ],
    misconceptions: [
      { test: (p, i) => i.comp === 'x' && rms(p, samples(X(-T), X(T), N, (x) => tOf(x) / T)) < 0.25, hint: () => [note([X(0), 2.1], 'tiny turn, big axis jump', 14)] },
      { test: (p, i) => i.comp === 'y' && rms(p, samples(X(-T), X(T), N, () => 0)) < 0.25, hint: () => [note([X(0), 2.1], 'ω stays unit length', 14)] },
    ],
  }));
}

// ═════════════ rigid.euler-theorem ═════════════
const stepTxt = (k: number, ax: string, d: number, extra = '') => `${k}: about ${ax}${extra} ${sgnDeg(d)}`;
{
  type I = { t: { a: Ax; al: number; b: Ax; be: number }; w: V3 };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  probes.push(defineProbe<I, V3>({
    id: 'rigid.euler-theorem/single-axis', concept: 'rigid.euler-theorem', pattern: 'place-point', prompt: 'Place the one axis that does both.', difficulty: 4,
    generate: (r) => { const t = r.pick(TWO_TURNS.filter((q) => q.be !== 180)); return { t, w: P3(logSO3(twoR(t)).w) }; },
    scene: ({ t }) => scene3([floor3(3), ...twoFrames(twoR(t)), ...axes3(rAx(t.b, t.be), 0.55, 'fixed', ['', '', ''], O3, 1.2),
      tagR(V, 0, stepTxt(1, t.b, t.be)), tagR(V, 1, stepTxt(2, t.a, t.al)), tagR(V, 2, '(fixed axes)', 'fixed'), tagR(V, 3, 'one axis tip?', 'accent')], V),
    widget: () => ({ k: 'point3', start: [0.6, 0, 0.15], snap: 0.05 }),
    // (on the (1, −1, 1) line the stored point is −(1.2, −1.2, 1.2), so that a far-off point is never on the same line)
    truth: ({ w }) => (Math.abs(dot(w, normalize([1, -1, 1]))) > 0.99 ? [-1.2, 1.2, -1.2] : dot(w, [1, -1, 1]) >= 0 ? w : sc3(w, -1)),
    // the axis is a direction: any point along it (either end, any length) is right
    judge: (p, { w }) => { const m = norm(p); if (m < 0.4) return { ok: false, err: 99 }; const e = Math.acos(Math.min(1, Math.abs(dot(p, w)) / m)); return { ok: e <= 12 * DEG, err: e / (12 * DEG) }; },
    reveal: ({ w, t }) => [line3(w, 'truth', 4.2), ar3(O3, w, 'truth', `ω, θ = ${Math.round(logSO3(twoR(t)).theta / DEG)}°`, 4)],
    hints: ({ t }) => {
      const R = twoR(t), ch = colsOf(I3).map((c, j) => P3(sub(colsOf(R)[j]!, c))).sort((p, q) => norm(q) - norm(p));
      return [
        [tagL(V, 0, 'what stays put?')],
        colsOf(I3).map((c, j) => seg3(c, colsOf(R)[j]!, 'hint', false, 3)),
        [{ k: 'plane3', point: O3, normal: ch[0]!, size: 2.6, role: 'hint', opacity: 0.16 }, tagL(V, 1, 'axis ⟂ every chord')],
        [{ k: 'plane3', point: O3, normal: ch[1]!, size: 2.6, role: 'hint', opacity: 0.16 }, tagL(V, 2, 'where planes meet')],
      ];
    },
    misconceptions: [{ test: (p, { t }) => norm(p) >= 0.4 && [E[t.a], E[t.b]].some((e) => Math.abs(dot(p, e)) / norm(p) > Math.cos(12 * DEG)), hint: () => [tagL(V, 3, 'not either turn axis')] }],
  }));
}
{
  type I = { a: Ax; al: number; b: Ax; be: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  const Rof = (i: I) => mul(rAx(i.a, i.al), rAx(i.b, i.be));
  const thOf = (i: I) => rotationAngle(Rof(i)) / DEG;
  probes.push(defineProbe<I, number>({
    id: 'rigid.euler-theorem/single-angle', concept: 'rigid.euler-theorem', pattern: 'set-angle', prompt: 'One turn replaces both. What angle?', difficulty: 3,
    generate: (r) => {
      const u = r();
      if (u < 0.2) return r.pick(TWO_TURNS);
      if (u < 0.45) {
        const ax = r.pick(AXES), sg = r.sign(); const [p, q] = r.pick([[30, 45], [45, 45], [60, 30], [90, 30], [45, 90], [60, 60], [90, -45], [120, -30]]);
        return { a: ax, al: sg * p!, b: ax, be: sg * q! };
      }
      for (;;) {   // two turns about different axes by assorted angles: the single angle is not a sum
        const a = r.pick(AXES), b = r.pick(AXES.filter((q) => q !== a)), al = r.pick([45, 60, 90, 120, 180, -45, -60, -90]), be = r.pick([45, 60, 90, 180, -45, -60, -90]);
        const th = thOf({ a, al, b, be });
        if (th > 20 && th < 178 && Math.abs(th - 120) > 2) return { a, al, b, be };
      }
    },
    scene: (i) => scene3([floor3(3), ...twoFrames(Rof(i)), ...axes3(rAx(i.b, i.be), 0.55, 'fixed', ['', '', ''], O3, 1.2),
      tagR(V, 0, stepTxt(1, i.b, i.be)), tagR(V, 1, stepTxt(2, i.a, i.al)), tagR(V, 2, '(fixed axes)', 'fixed'), tagR(V, 3, 'one turn: θ = ?', 'accent')], V),
    widget: () => ({ k: 'value', min: 0, max: 180, step: 5, start: 0, display: 'slider' }),
    truth: thOf,
    tolerance: 8,
    reveal: (i) => { const L = logSO3(Rof(i)), s = spokeOf(L.w); return [line3(L.w, 'truth', 4.2), path3(turnPath(L.w, s, L.theta), 'truth'), tagR(V, 4, `θ ≈ ${Math.round(thOf(i))}°`, 'truth')]; },
    hints: (i) => {
      const L = logSO3(Rof(i)), s = spokeOf(L.w), foot = sc3(L.w, dot(L.w, s));
      return [
        [tagL(V, 0, 'one axis, angle')],
        [line3(L.w, 'hint', 4.2), tagL(V, 1, 'the single axis')],
        [path3(turnPath(L.w, s, 2 * PI, 40), 'hint', true), ring3(s, 0.12), ring3(rot3(Rof(i), s), 0.12)],
        [seg3(foot, s, 'hint', false, 4), seg3(foot, rot3(Rof(i), s), 'hint', false, 4), tagL(V, 2, 'angle between spokes')],
      ];
    },
    misconceptions: [
      { test: (p, i) => i.a !== i.b && Math.abs(i.al) + Math.abs(i.be) <= 180 && Math.abs(p - Math.abs(i.al) - Math.abs(i.be)) <= 2.5 && Math.abs(p - thOf(i)) > 8, hint: () => [tagL(V, 3, 'different axes: no adding')] },
      { test: (p, i) => i.a === i.b && Math.abs(p - Math.abs(i.al) - Math.abs(i.be)) <= 2.5 && Math.abs(p - thOf(i)) > 8, hint: () => [tagL(V, 3, 'mind the signs')] },
    ],
  }));
}
{
  // Euler: three turns about fixed axes, however chosen, add up to ONE turn about ONE axis. Pick that spin.
  type Tn = { a: Ax; d: number };
  type Sp = { w: V3; th: number; kind: 'right' | 'step' | 'angle' | 'flip' };
  type I = { turns: Tn[]; opts: Sp[]; answer: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  const Rof3 = (ts: Tn[]) => ts.reduce<M>((R, t) => mul(rAx(t.a, t.d), R), I3);   // later turns act from the left (fixed axes)
  const Rsp = (s: { w: V3; th: number }) => expSO3(s.w, s.th * DEG);
  probes.push(defineProbe<I, number>({
    id: 'rigid.euler-theorem/pick-single', concept: 'rigid.euler-theorem', pattern: 'pick-picture', prompt: 'Which one spin does all three turns?', difficulty: 3,
    generate: (r) => {
      for (;;) {
        const turns: Tn[] = [];
        while (turns.length < 3) { const a = r.pick(AXES); if (turns.length && turns[turns.length - 1]!.a === a) continue; turns.push({ a, d: r.pick([90, -90, 90, 180]) }); }
        const R = Rof3(turns), L = logSO3(R), th = Math.round(L.theta / DEG), w = P3(L.w.map((x) => rnd(x, 6)));
        if (th < 30 || Math.abs(dot(w, SIGHT)) > 0.85) continue;
        const cands: Sp[] = r.shuffle([
          ...turns.map((t): Sp => ({ w: sc3(E[t.a], Math.sign(t.d)), th: Math.abs(t.d), kind: 'step' })),
          { w, th: th > 100 ? th - 60 : th + 60, kind: 'angle' }, { w: sc3(w, -1), th, kind: 'flip' },
        ]);
        const wrong: Sp[] = [];
        for (const c of cands) if (Math.abs(dot(c.w, SIGHT)) <= 0.9 && rotErr(Rsp(c), R) > 20 && wrong.every((q) => rotErr(Rsp(q), Rsp(c)) > 20)) wrong.push(c);
        if (wrong.length < 3) continue;
        const { options, answer } = shuffled(r, { w, th, kind: 'right' } as Sp, wrong.slice(0, 3));
        return { turns, opts: options, answer };
      }
    },
    scene: ({ turns }) => scene3([floor3(3), ...twoFrames(Rof3(turns)),
      ...turns.map((t, k) => tagR(V, k, stepTxt(k + 1, t.a, t.d))), tagR(V, 3, '(fixed axes)', 'fixed'), tagR(V, 4, 'grey → colour', 'accent')], V),
    widget: ({ opts }) => ({ k: 'choice', options: opts.map((s) => card3([floor3(2.4), ...axes3(I3, 0.75, 'fixed', ['x', 'y', 'z'], O3, 1.5), line3(s.w, 'fixed', 3),
      ar3(O3, sc3(s.w, 1.3), 'accent', `ω, ${s.th}°`, 4), ...curl3(s.w, 1.0, 0.28, 'accent')])) }),
    truth: ({ answer }) => answer,
    reveal: ({ turns, opts, answer }) => {
      const s = opts[answer]!, sp = spokeOf(s.w);
      return [line3(s.w, 'truth', 4.2), ar3(O3, sc3(s.w, 1.4), 'truth', `${s.th}°`, 4), path3(turnPath(s.w, sp, s.th * DEG), 'truth'), ring3(rot3(Rof3(turns), sp), 0.12)];
    },
    hints: ({ turns }) => {
      const R = Rof3(turns), ch = colsOf(I3).map((c, j) => P3(sub(colsOf(R)[j]!, c))).sort((p, q) => norm(q) - norm(p));
      return [
        [tagL(V, 0, 'what stays put?')],
        colsOf(I3).map((c, j) => seg3(c, colsOf(R)[j]!, 'hint', false, 3)),
        [{ k: 'plane3', point: O3, normal: ch[0]!, size: 2.6, role: 'hint', opacity: 0.16 }, tagL(V, 1, 'axis ⟂ every chord')],
        [{ k: 'plane3', point: O3, normal: ch[1]!, size: 2.6, role: 'hint', opacity: 0.16 }, tagL(V, 2, 'where planes meet')],
      ];
    },
    misconceptions: [
      { test: (p, { opts }) => opts[p]!.kind === 'step', hint: () => [tagL(V, 3, 'one step is not all')] },
      { test: (p, { opts }) => opts[p]!.kind === 'angle', hint: () => [tagL(V, 3, 'right axis, wrong angle')] },
      { test: (p, { opts }) => opts[p]!.kind === 'flip', hint: () => [tagL(V, 3, 'curl the other way')] },
    ],
  }));
}

// ═════════════ rigid.elementary-rotations ═════════════
{
  type I = { ax: Ax; p: V3; d: number };
  const V = cam({ distance: 5.4, target: [0, 0, 0.3] });
  probes.push(defineProbe<I, V3>({
    id: 'rigid.elementary-rotations/carry-point', concept: 'rigid.elementary-rotations', pattern: 'place-point', prompt: 'Where does the point land?', difficulty: 2,
    generate: (r) => {
      const ax = r.pick(AXES), o = r.pick(AXES.filter((a) => a !== ax));
      return { ax, p: sc3(E[o], r.sign()), d: r.pick([30, 45, 60, 90, 120, -30, -45, -60, -90]) };
    },
    scene: ({ ax, p, d }) => scene3([floor3(3), ...axes3(I3, 1.4, 'fixed', ['x', 'y', 'z'], O3, 1.5), line3(E[ax], 'accent', 4), ...curl3(E[ax], 1.5, 0.28, 'accent', Math.sign(d)),
      pt3(p, 'given', fmtV(p), 0.08), tagR(V, 0, `R_${ax}(${sgnDeg(d)})`, 'accent')], V),
    widget: () => ({ k: 'point3', start: [0.4, 0.4, 1.4], snap: 0.05 }),
    truth: ({ ax, p, d }) => rot3(rAx(ax, d), p),
    tolerance: 0.15,
    reveal: ({ ax, p, d }) => [pt3(rot3(rAx(ax, d), p), 'truth', fmtV(rot3(rAx(ax, d), p)), 0.09), path3(turnPath(E[ax], p, d * DEG), 'truth')],
    hints: ({ ax, p, d }) => {
      const tg = rot3(hat(E[ax]), p);
      return [
        [ring3(sc3(E[ax], 1.2), 0.18), tagL(V, 0, `${ax} stays fixed`)],
        [nudge3(p, add3(p, sc3(tg, Math.sign(d) * 0.5)), d > 0 ? 'positive way' : 'negative way')],
        [path3(turnPath(E[ax], p, 2 * PI, 40), 'hint', true)],
        [tagL(V, 1, `cos = ${n(rnd(Math.cos(d * DEG)))}, sin = ${n(rnd(Math.abs(Math.sin(d * DEG))))}`)],
      ];
    },
    misconceptions: [{ test: (q, { ax, p, d }) => norm(sub(q, rot3(rAx(ax, -d), p))) < 0.15, hint: () => [tagL(V, 2, 'thumb along axis, curl')] }],
  }));
}
{
  type I = { ax: Ax; d: number; order: Ax[]; answer: number };
  const M0 = mx([1.0, 1.7], 3, 3, 1.3, 0.75);
  probes.push(defineProbe<I, number>({
    id: 'rigid.elementary-rotations/which-axis', concept: 'rigid.elementary-rotations', pattern: 'pick-picture', prompt: 'Which axis does this R turn about?', difficulty: 2,
    generate: (r) => { const ax = r.pick(AXES), order = r.shuffle([...AXES]); return { ax, d: r.pick([30, 45, 60, 120, -30, -60]), order, answer: order.indexOf(ax) }; },
    scene: ({ ax, d }) => scene2([-0.6, -2.8, 12.4, 2.8], txt([0.45, 0.6], 'R =', 'given', 20), ...mxEls(M0, rAx(ax, d), 'given', 19),
      txt([9.0, 1.2], 'a single-axis turn', 'given', 18), txt([9.0, 0.2], 'about which axis?', 'accent', 20)),
    widget: ({ order }) => ({ k: 'choice', options: order.map((a) => card3([floor3(2.4), ...axes3(I3, 1.0, 'fixed', ['x', 'y', 'z'], O3, 1.4), ar3(O3, sc3(E[a], 1.35), 'accent', `about ${a}`, 5), ...curl3(E[a], 1.0, 0.3, 'accent')])) }),
    truth: ({ answer }) => answer,
    reveal: ({ ax }) => { const k = AXES.indexOf(ax); return [{ k: 'circle', c: mxCell(M0, k, k), r: 0.42, role: 'truth' }, truthText([9.0, -1.0], `about ${ax}`, 22)]; },
    hints: ({ ax }) => { const k = AXES.indexOf(ax), yc = M0.at[1] - 1.5 * M0.dy; return [
      [...AXES.flatMap((a, j): El2[] => [box([mxCell(M0, 0, j)[0], yc], M0.dx - 0.15, 3 * M0.dy + 0.1), note([mxCell(M0, 0, j)[0], M0.at[1] - 3 * M0.dy - 0.35], `${a} →`, 14)])],
      [note([9.0, -1.0], 'axis: stays put', 16)],
      [note([9.0, -1.7], 'one column: plain 1', 16)],
      [box([mxCell(M0, 0, k)[0], yc], M0.dx + 0.1, 3 * M0.dy + 0.3), box([M0.at[0] + 1.5 * M0.dx, mxCell(M0, k, k)[1]], 3 * M0.dx + 0.2, 0.6)],
    ]; },
    misconceptions: [{ test: (p, { answer }) => p !== answer, hint: () => [note([9.0, 2.2], 'sin, cos mix other axes', 15)] }],
  }));
}
{
  // Where the sines sit in R_x, R_y, R_z (and their signs, reversed in R_y): read them off where the other axes land.
  type I = { ax: Ax; d: number; opts: { M: M; kind: 'right' | 'back' | 'axis' }[]; answer: number };
  // look partly down the turn axis so the plane the other two axes turn in is not edge-on
  const VA: Record<Ax, View3> = { x: cam({ distance: 5.4, target: [0, 0, 0.3], yaw: 0.3, pitch: 0.35 }), y: cam({ distance: 5.4, target: [0, 0, 0.3], yaw: 1.25, pitch: 0.35 }), z: cam({ distance: 5.4, target: [0, 0, 0.3], yaw: 0.5, pitch: 0.85 }) };
  const NEXT: Record<Ax, Ax> = { x: 'y', y: 'z', z: 'x' };
  const cardM = mx([-1.3, 0.82], 3, 3, 0.86, 0.55);
  probes.push(defineProbe<I, number>({
    id: 'rigid.elementary-rotations/pick-matrix', concept: 'rigid.elementary-rotations', pattern: 'pick-picture', prompt: 'Which matrix makes this turn?', difficulty: 3,
    generate: (r) => {
      const ax = r.pick(['x', 'y', 'y', 'z'] as const), d = r.pick([30, 45, 60, 120, -30, -45, -60]), [o1, o2] = AXES.filter((a) => a !== ax);
      const { options, answer } = shuffled<I['opts'][number]>(r, { M: rAx(ax, d), kind: 'right' }, [{ M: rAx(ax, -d), kind: 'back' as const }, { M: rAx(o1!, d), kind: 'axis' as const }, { M: rAx(o2!, d), kind: 'axis' as const }]);
      return { ax, d, opts: options, answer };
    },
    scene: ({ ax, d }) => {
      const R = rAx(ax, d), b = NEXT[ax], c = NEXT[b];
      return scene3([floor3(3), ...axes3(I3, 1.35, 'fixed', ['x', 'y', 'z'], O3, 1.5), line3(E[ax], 'accent', 4), ...curl3(E[ax], 1.55, 0.28, 'accent', Math.sign(d)),
        ar3(O3, rot3(R, E[b]), b, `${b}′`, 4), ar3(O3, rot3(R, E[c]), c, `${c}′`, 4), tagR(VA[ax], 0, `turn ${sgnDeg(d)} about ${ax}`, 'accent'), tagR(VA[ax], 1, 'grey → colour')], VA[ax]);
    },
    widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => card2([-1.6, -1.15, 1.6, 1.15], ...mxEls(cardM, o.M, 'given', 15))) }),
    truth: ({ answer }) => answer,
    reveal: ({ ax, d }) => {
      const R = rAx(ax, d), b = NEXT[ax], c = NEXT[b];
      return [ar3(O3, rot3(R, E[b]), 'truth', `${b}′ = ${fmtV(rot3(R, E[b]))}`, 4), ar3(O3, rot3(R, E[c]), 'truth', `${c}′`, 4), tagR(VA[ax], 2, `column ${'xyz'.indexOf(b) + 1} = ${b}′`, 'truth')];
    },
    hints: ({ ax, d }) => {
      const R = rAx(ax, d), b = NEXT[ax], c = NEXT[b], bp = rot3(R, E[b]), sn = Math.sin(d * DEG), V = VA[ax];
      return [
        [ring3(bp, 0.2), tagL(V, 0, `watch ${b}′`)],
        [tagL(V, 1, `column ${'xyz'.indexOf(b) + 1} = ${b}′`)],
        [seg3(bp, sc3(E[b], Math.cos(d * DEG)), 'hint', true, 2.5), tagL(V, 2, `${c}-part of ${b}′: sin?`)],
        [tagL(V, 3, `${b}′ tips toward ${sn > 0 ? '+' : '−'}${c}`)],
      ];
    },
    misconceptions: [
      { test: (p, { opts }) => opts[p]!.kind === 'back', hint: ({ ax }) => [tagL(VA[ax], 4, 'that turns backwards')] },
      { test: (p, { opts }) => opts[p]!.kind === 'axis', hint: ({ ax }) => [tagL(VA[ax], 4, 'the 1 marks the axis')] },
    ],
  }));
}
{
  type I = { ax: Ax; src: 0 | 1; ph: number };
  // In-page plane for each axis (axis out of the page): [right, up].
  const PLANE: Record<Ax, [Ax, Ax]> = { x: ['y', 'z'], y: ['z', 'x'], z: ['x', 'y'] };
  probes.push(defineProbe<I, number>({
    id: 'rigid.elementary-rotations/send-to', concept: 'rigid.elementary-rotations', pattern: 'set-angle', prompt: 'Set φ so R(φ) sends the arrow there.', difficulty: 2,
    generate: (r) => {
      const ax = r.pick(AXES), src = r.pick([0, 1] as const);
      let ph = 0; do ph = r.pick([30, 45, 60, 90, 120, 135, 150, 180, -30, -45, -60, -90, -120, -135]); while (ph === 0);
      return { ax, src, ph };
    },
    scene: ({ ax, src, ph }) => {
      const [rt, up] = PLANE[ax], s0 = src === 0 ? 0 : PI / 2, sv = pol(2.2, s0), tv = pol(2.2, s0 + ph * DEG);
      return scene2([-5.6, -2.8, 7.0, 2.8],
        arr([-2.6, 0], [2.7, 0], rt, rt, 1.4), arr([0, -2.6], [0, 2.7], up, up, 1.4), pt([0, 0], 'given', undefined, 4), txt([-0.45, -0.4], `${ax} ⊙`, ax, 16),
        circ([0, 0], 2.2, 'fixed', true), arr([0, 0], sv, 'given', 'from', 3.5), arr([0, 0], tv, 'accent', 'to', 3.5),
        txt([4.8, 1.5], `R_${ax}(φ)`, 'given', 26), txt([4.8, 0.4], 'φ = ?', 'accent', 24), txt([-4.2, 2.2], `${ax} out of page`, 'given', 14));
    },
    widget: () => ({ k: 'value', min: -180, max: 180, step: 15, start: 0, display: 'slider' }),
    truth: ({ ph }) => ph,
    reveal: ({ src, ph }) => { const s0 = src === 0 ? 0 : PI / 2; return [...curl([0, 0], 1.3, s0, s0 + ph * DEG, 'truth'), truthText([4.8, -0.8], `φ = ${sgnDeg(ph)}`, 22)]; },
    judge: (p, { ph }) => { const e = Math.abs(p - ph) === 360 ? 0 : Math.min(Math.abs(p - ph), 360 - Math.abs(p - ph)); return { ok: e <= 7.5, err: e }; },
    hints: ({ ax, src, ph }) => { const s0 = src === 0 ? 0 : PI / 2; return [
      [ring(pol(2.2, s0), 0.35), ring(pol(2.2, s0 + ph * DEG), 0.35)],
      [...curl([0, 0], 0.9, 0.2, 1.4, 'hint'), note([-4.2, 1.4], `+φ: ${PLANE[ax][0]} → ${PLANE[ax][1]}`, 16)],
      [note([-4.2, 0.6], Math.abs(ph) === 180 ? 'half-turn: either way' : ph > 0 ? 'φ is positive' : 'φ is negative', 16)],
      [...curl([0, 0], 1.6, s0, s0 + (ph * DEG) / 2, 'hint'), note([-4.2, -0.2], 'halfway', 15)],
    ]; },
    misconceptions: [{ test: (p, { ph }) => Math.abs(p + ph) < 7.5 && Math.abs(ph) !== 180, hint: () => [note([4.8, -1.8], 'CCW seen from tip', 15)] }],
  }));
}

// ═════════════ rigid.moving-vs-fixed-axes ═════════════
type Seq2 = { a: Ax; al: number; b: Ax; be: number };
function seq2(r: Rng): Seq2 {
  const a = r.pick(AXES), b = r.pick(AXES.filter((q) => q !== a));
  return { a, al: r.pick([90, -90]), b, be: r.pick([90, -90, 90]) };
}
const movingR = (s: Seq2) => mul(rAx(s.a, s.al), rAx(s.b, s.be));
const fixedR = (s: Seq2) => mul(rAx(s.b, s.be), rAx(s.a, s.al));
{
  const V = cam({ distance: 5.4, target: [0, 0, 0.35] });
  probes.push(defineProbe<Seq2, Mat>({
    id: 'rigid.moving-vs-fixed-axes/moving', concept: 'rigid.moving-vs-fixed-axes', pattern: 'place-frame', prompt: 'Turn, then turn about the new axis.', difficulty: 3,
    generate: seq2,
    scene: (s) => scene3([floor3(3), ...axes3(I3, 1.5, 'fixed', ['x', 'y', 'z'], O3, 1.6), tagR(V, 0, stepTxt(1, s.a, s.al)), tagR(V, 1, stepTxt(2, `new ${s.b}`, s.be), 'accent'), tagR(V, 2, '(moving axes)', 'fixed')], V),
    widget: () => ({ k: 'frame3', start: homog(I3, O3) }),
    truth: (s) => homog(movingR(s), O3),
    reveal: (s) => [fr3(movingR(s), 'truth', 'final', 1.1)],
    hints: (s) => {
      const R1 = rAx(s.a, s.al), nb = rot3(R1, E[s.b]);
      return [
        [tagL(V, 0, `turn 2 uses moved ${s.b}`)],
        [ar3(O3, sc3(nb, 1.3), 'hint', `new ${s.b}`, 5)],
        [...curl3(nb, 1.1, 0.35, 'hint', Math.sign(s.be))],
        [fr3(R1, 'hint', 'after 1', 0.8)],
      ];
    },
    misconceptions: [{ test: (p, s) => isFrameClose(p, fixedR(s)), hint: (s) => [tagL(V, 1, `about the new ${s.b}`)] }],
  }));
  probes.push(defineProbe<Seq2, Mat>({
    id: 'rigid.moving-vs-fixed-axes/fixed', concept: 'rigid.moving-vs-fixed-axes', pattern: 'place-frame', prompt: 'Same turns, about fixed axes. Where?', difficulty: 3,
    generate: seq2,
    scene: (s) => scene3([floor3(3), ...axes3(I3, 1.5, 'fixed', ['x', 'y', 'z'], O3, 1.6), fr3(movingR(s), 'fixed', 'moving result', 0.6, [0, -2.2, 0]),
      tagR(V, 0, stepTxt(1, s.a, s.al)), tagR(V, 1, stepTxt(2, s.b, s.be), 'accent'), tagR(V, 2, '(fixed axes)', 'fixed')], V),
    widget: () => ({ k: 'frame3', start: homog(I3, O3) }),
    truth: (s) => homog(fixedR(s), O3),
    reveal: (s) => [fr3(fixedR(s), 'truth', 'final', 1.1)],
    hints: (s) => {
      const R1 = rAx(s.a, s.al);
      return [
        [tagL(V, 0, 'grey axes stay')],
        [ar3(O3, sc3(E[s.b], 1.7), 'hint', `fixed ${s.b}`, 5)],
        [...curl3(E[s.b], 1.4, 0.35, 'hint', Math.sign(s.be))],
        [fr3(R1, 'hint', 'after 1', 0.8)],
      ];
    },
    misconceptions: [{ test: (p, s) => isFrameClose(p, movingR(s)), hint: (s) => [tagL(V, 1, `about grey ${s.b}`)] }],
  }));
}
{
  type I = { mode: 'moving' | 'fixed'; axs: Ax[]; shown: number[] };
  const NAMES = ['α', 'β', 'γ'];
  const tileOf = (i: I, k: number) => `R_${i.axs[k]}(${NAMES[k]})`;
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.moving-vs-fixed-axes/order-tiles', concept: 'rigid.moving-vs-fixed-axes', pattern: 'order-steps', prompt: 'Order the factors of R, left to right.', difficulty: 3,
    generate: (r) => {
      const a = r.pick(AXES), b = r.pick(AXES.filter((q) => q !== a)), c = r.pick(AXES.filter((q) => q !== b));
      const mode = r.pick(['moving', 'fixed'] as const), want = mode === 'moving' ? [0, 1, 2] : [2, 1, 0];
      let shown = scramble(r, 3);
      while (want.every((k, j) => shown.indexOf(k) === j)) shown = r.shuffle(shown);
      return { mode, axs: [a, b, c], shown };
    },
    scene: (i) => scene2([-0.5, -2.6, 12.5, 2.6],
      ...[0, 1, 2].flatMap((k): El2[] => [rect(0.3 + k * 4, -0.6, 3.5 + k * 4, 1.0, 'fixed'), txt([1.9 + k * 4, 0.55], `${k + 1}${['st', 'nd', 'rd'][k]} turn`, 'given', 15),
        txt([1.9 + k * 4, -0.05], `about ${i.mode === 'moving' && k > 0 ? 'new ' : ''}${i.axs[k]}, ${NAMES[k]}`, 'given', 17), ...(k < 2 ? [arr([3.55 + k * 4, 0.2], [4.25 + k * 4, 0.2], 'fixed', undefined, 2)] : [])]),
      txt([6, 1.9], i.mode === 'moving' ? 'about moving axes' : 'about fixed axes', 'accent', 22), txt([6, -1.6], 'R = ? · ? · ?', 'given', 22)),
    widget: (i) => ({ k: 'order', tiles: i.shown.map((k) => tileOf(i, k)) }),
    truth: (i) => { const want = i.mode === 'moving' ? [0, 1, 2] : [2, 1, 0]; return want.map((k) => i.shown.indexOf(k)); },
    reveal: (i) => [truthText([6, -2.3], `R = ${(i.mode === 'moving' ? [0, 1, 2] : [2, 1, 0]).map((k) => tileOf(i, k)).join(' ')}`, 20)],
    hints: (i) => [
      [box([6, 1.9], 5.2, 0.75)],
      [note([6, -2.3], i.mode === 'moving' ? 'moving: append right' : 'fixed: append left', 16)],
      // two turns, built up step by step: where does the second factor go?
      [note([10.6, -0.95], 'after 1: R₁', 15), note([10.6, -1.65], i.mode === 'moving' ? 'after 2: R₁ R₂' : 'after 2: R₂ R₁', 15),
        nudge(i.mode === 'moving' ? [12.3, -2.2] : [8.9, -2.2], i.mode === 'moving' ? [11.9, -1.85] : [9.3, -1.85])],
      [note([1.9, -1.2], i.mode === 'moving' ? 'leftmost' : 'rightmost', 15)],
    ],
    misconceptions: [{
      test: (p, i) => { const rev = (i.mode === 'moving' ? [2, 1, 0] : [0, 1, 2]).map((k) => i.shown.indexOf(k)); return p.every((x, k) => x === rev[k]); },
      hint: (i) => [note([10.5, 1.9], i.mode === 'moving' ? 'moving: same order' : 'fixed: reversed', 15)],
    }],
  }));
}

// ═════════════ rigid.euler-angles-zyz ═════════════
{
  type I = { al: number; be: number; ga: number };
  const V = cam({ distance: 5.4, target: [0, 0, 0.35] });
  const R = ({ al, be, ga }: I) => eulerZYZ(al * DEG, be * DEG, ga * DEG);
  probes.push(defineProbe<I, Mat>({
    id: 'rigid.euler-angles-zyz/build-frame', concept: 'rigid.euler-angles-zyz', pattern: 'place-frame', prompt: 'Turn the frame to these ZYZ angles.', difficulty: 4,
    generate: (r) => ({ al: r.pick([30, 45, 90, -45, -90]), be: r.pick([30, 45, 60, 90, 120]), ga: r.pick([45, 90, -90, -45]) }),
    scene: (i) => scene3([floor3(3), ...axes3(I3, 1.5, 'fixed', ['x', 'y', 'z'], O3, 1.6),
      tagR(V, 0, `α = ${n(i.al)}°  β = ${n(i.be)}°  γ = ${n(i.ga)}°`, 'accent'), tagR(V, 1, 'R_z(α) R_y(β) R_z(γ)'), tagR(V, 2, 'z, new y, new z', 'fixed')], V),
    widget: () => ({ k: 'frame3', start: homog(I3, O3) }),
    truth: (i) => homog(R(i), O3),
    reveal: (i) => [fr3(R(i), 'truth', 'R', 1.1)],
    hints: (i) => {
      const R1 = rAx('z', i.al), R2 = mul(R1, rAx('y', i.be));
      return [
        [tagL(V, 0, 'moving axes: left→right')],
        [fr3(R1, 'hint', 'after α', 0.7), tagL(V, 1, 'buttons: fixed axes')],
        [ar3(O3, sc3(colsOf(R1)[1], 1.3), 'hint', 'tilt β here', 5), ...curl3(colsOf(R1)[1], 1.1, 0.3, 'hint', Math.sign(i.be)), tagL(V, 2, 'fixed: reverse order')],
        [fr3(R2, 'hint', 'after β', 0.85), tagL(V, 3, 'press γ, β, then α')],
      ];
    },
    misconceptions: [{ test: (p, i) => isFrameClose(p, eulerZYZ(i.ga * DEG, i.be * DEG, i.al * DEG)), hint: () => [tagL(V, 4, 'fixed buttons: reverse order')] }],
  }));
}
{
  type I = { al: number; be: number; ga: number };
  const R = ({ al, be, ga }: I) => eulerZYZ(al * DEG, be * DEG, ga * DEG);
  /** Unit vector in the plane of z and z′, tilted b degrees from z towards z′. */
  const tilt = (i: I, b: number): V3 => { const z2 = colsOf(R(i))[2], h = normalize([z2[0], z2[1], 0]); return P3(add(scale([0, 0, 1], Math.cos(b * DEG)), scale(h, Math.sin(b * DEG)))); };
  // Look square-on at the plane of z and z′ so the tilt shows at its true size.
  const view = (i: I): View3 => { const z2 = colsOf(R(i))[2]; return cam({ distance: 5.4, target: [0, 0, 0.35], yaw: Math.atan2(z2[1], z2[0]) - PI / 2, pitch: 0.15 }); };
  const arcTo = (i: I, b: number, rad: number) => Array.from({ length: 21 }, (_, k) => sc3(tilt(i, (b * k) / 20), rad));
  probes.push(defineProbe<I, number>({
    id: 'rigid.euler-angles-zyz/tilt-beta', concept: 'rigid.euler-angles-zyz', pattern: 'set-angle', prompt: 'Set β, the tilt of the new z.', difficulty: 2,
    generate: (r) => ({ al: r.pick([0, 30, 60, 120, -45, -90]), be: r.pick([30, 45, 60, 90, 120, 135, 150]), ga: r.pick([0, 45, 90, -60]) }),
    scene: (i) => scene3([floor3(3), ...twoFrames(R(i)), tagR(view(i), 0, 'R_z(α) R_y(β) R_z(γ)'), tagR(view(i), 1, 'β = ?', 'accent')], view(i)),
    widget: () => ({ k: 'value', min: 0, max: 180, step: 15, start: 0, display: 'slider' }),
    live: (i, p) => (p <= 0 ? [] : [ar3(O3, sc3(tilt(i, p), 1.25), 'pred', `${p}°`, 2.5), path3(arcTo(i, p, 0.55), 'pred')]),
    truth: ({ be }) => be,
    reveal: (i) => [path3(arcTo(i, i.be, 0.8), 'truth'), t3(sc3(tilt(i, i.be / 2), 0.95), `β = ${i.be}°`, 'truth')],
    hints: (i) => {
      const z2 = colsOf(R(i))[2], V = view(i);
      return [
        [ring3([0, 0, 1.55], 0.15), ring3(z2, 0.15)],
        [tagL(V, 0, 'β: angle from z to z′')],
        [{ k: 'plane3', point: O3, normal: P3(cross([0, 0, 1], z2)), size: 2.6, role: 'hint', opacity: 0.14 }, tagL(V, 1, i.be > 90 ? 'past the floor' : i.be < 90 ? 'above the floor' : 'on the floor')],
        [path3(arcTo(i, i.be, 0.8), 'hint'), tagL(V, 2, 'measure this arc')],
      ];
    },
    misconceptions: [{ test: (p, i) => i.be !== 90 && i.be !== 45 && p === Math.abs(90 - i.be), hint: (i) => [tagL(view(i), 3, 'from z, not the floor')] }],
  }));
}
{
  type I = { mode: 'moving' | 'fixed'; shown: number[] };
  const TILES = ['z by α', 'y by β', 'z by γ'];
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.euler-angles-zyz/order-turns', concept: 'rigid.euler-angles-zyz', pattern: 'order-steps', prompt: 'Order the turns as you do them.', difficulty: 3,
    generate: (r) => {
      const mode = r.pick(['moving', 'fixed'] as const), want = mode === 'moving' ? [0, 1, 2] : [2, 1, 0];
      let shown = scramble(r, 3);
      while (want.every((k, j) => shown.indexOf(k) === j)) shown = r.shuffle(shown);
      return { mode, shown };
    },
    scene: ({ mode }) => scene2([-0.5, -2.6, 12.5, 2.6], txt([6, 1.3], 'R = R_z(α) R_y(β) R_z(γ)', 'given', 30),
      txt([6, -0.2], mode === 'moving' ? 'about moving axes' : 'about fixed axes', 'accent', 22), txt([6, -1.4], 'tiles: first → last', 'given', 16)),
    widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => TILES[k]!) }),
    truth: ({ mode, shown }) => (mode === 'moving' ? [0, 1, 2] : [2, 1, 0]).map((k) => shown.indexOf(k)),
    reveal: ({ mode }) => [truthText([6, -2.2], (mode === 'moving' ? [0, 1, 2] : [2, 1, 0]).map((k) => TILES[k]).join(' → '), 18)],
    hints: ({ mode }) => [
      [box([6, -0.2], 6.4, 0.8)],
      [note([10.6, -0.9], mode === 'moving' ? 'moving: left→right' : 'fixed: right→left', 16)],
      [nudge(mode === 'moving' ? [3.4, 2.3] : [8.6, 2.3], mode === 'moving' ? [4.6, 1.75] : [7.4, 1.75], 'starts here')],
      [note([10.6, 0.6], mode === 'moving' ? 'first: z by α' : 'first: z by γ', 15)],
    ],
    misconceptions: [{
      test: (p, { mode, shown }) => (mode === 'moving' ? [2, 1, 0] : [0, 1, 2]).every((k, j) => p[j] === shown.indexOf(k)),
      hint: ({ mode }) => [note([6, 2.3], mode === 'moving' ? 'body axes: same order' : 'fixed axes: reverse it', 15)],
    }],
  }));
}

// ═════════════ rigid.euler-inverse ═════════════
{
  type I = { al: number; be: number; ga: number };
  const M0 = mx([0.9, 1.9], 3, 3, 1.2, 0.7), C: V2 = [9.6, -0.3], RD = 2.1;
  const R = ({ al, be, ga }: I) => eulerZYZ(al * DEG, be * DEG, ga * DEG);
  probes.push(defineProbe<I, number>({
    id: 'rigid.euler-inverse/alpha-from-column', concept: 'rigid.euler-inverse', pattern: 'set-angle', prompt: 'Set α from the third column.', difficulty: 3,
    generate: (r) => ({ al: r.pick([30, 60, 120, 150, -150, -120, -60, -30, 135, -135]), be: r.pick([45, 60, 90, 120]), ga: r.pick([0, 30, -45, 90]) }),
    scene: (i) => scene2([-0.6, -2.7, 12.8, 2.7], txt([0.4, 0.85], 'R =', 'given', 20), ...mxEls(M0, R(i), 'given', 17),
      txt([2.7, -0.8], 'ZYZ, sin β > 0', 'given', 15),
      arr([C[0] - 2.5, C[1]], [C[0] + 2.6, C[1]], 'x', 'x', 1.4), arr([C[0], C[1] - 2.4], [C[0], C[1] + 2.5], 'y', 'y', 1.4), circ(C, RD, 'fixed', true),
      txt([C[0] - 2.6, C[1] + 2.4], 'top view', 'given', 14), txt([C[0] + 2.4, C[1] + 2.0], 'α = ?', 'accent', 20)),
    widget: () => ({ k: 'angle', center: C, radius: RD, start: 0.2 }),
    truth: ({ al }) => wrap(al * DEG),
    reveal: (i) => { const Rm = R(i); return [truthArrow(C, pol(RD, i.al * DEG, C), `α = ${i.al}°`), { k: 'point', at: [C[0] + Rm[0]![2]! * RD, C[1] + Rm[1]![2]! * RD], role: 'truth', size: 5 }]; },
    hints: (i) => { const Rm = R(i), a = Rm[0]![2]!, b = Rm[1]![2]!; return [
      [box([M0.at[0] + 2.5 * M0.dx, M0.at[1] - 1.5 * M0.dy], M0.dx + 0.2, 3 * M0.dy + 0.3)],
      [note([2.7, -1.5], 'α = atan2(R₂₃, R₁₃)', 17)],
      [
        { k: 'arc', c: C, r: RD * 0.5, a0: Math.floor(Math.atan2(b, a) / (PI / 2)) * (PI / 2), a1: Math.floor(Math.atan2(b, a) / (PI / 2)) * (PI / 2) + PI / 2, role: 'hint', wedge: true },
        note([2.7, -2.2], `${a > 0 ? 'R₁₃ > 0' : 'R₁₃ < 0'}, ${b > 0 ? 'R₂₃ > 0' : 'R₂₃ < 0'}`, 15)],
      [seg(C, [C[0] + a * RD, C[1]], 'hint', 4), note([C[0] + a * RD, C[1] - 0.4], 'R₁₃', 14)],
    ]; },
    misconceptions: [{
      test: (p, i) => { const Rm = R(i), a = Rm[0]![2]!; return a < -0.05 && angleDiff(p, Math.atan(Rm[1]![2]! / a)) < 8 * DEG; },
      hint: () => [note([2.7, 2.4], 'atan2 keeps the quadrant', 15)],
    }],
  }));
}
{
  // γ comes from the third ROW: R₃₁ = −sin β cos γ, R₃₂ = sin β sin γ, so the first entry must be negated.
  type I = { al: number; be: number; ga: number };
  const M0 = mx([0.9, 1.9], 3, 3, 1.2, 0.7), C: V2 = [9.6, -0.3], RD = 2.1;
  const R = ({ al, be, ga }: I) => eulerZYZ(al * DEG, be * DEG, ga * DEG);
  const rowY = M0.at[1] - 2.5 * M0.dy, rowX = M0.at[0] + 1.5 * M0.dx;
  probes.push(defineProbe<I, number>({
    id: 'rigid.euler-inverse/gamma-from-row', concept: 'rigid.euler-inverse', pattern: 'set-angle', prompt: 'Set γ from the third row.', difficulty: 3,
    generate: (r) => ({ al: r.pick([0, 45, -60]), be: r.pick([45, 60, 90, 120]), ga: r.pick([30, -30, 60, -60, 120, -120, 150, -150]) }),
    scene: (i) => scene2([-0.6, -2.7, 12.8, 2.7], txt([0.4, 0.85], 'R =', 'given', 20), ...mxEls(M0, R(i), 'given', 17),
      txt([2.7, -0.8], 'ZYZ, sin β > 0', 'given', 15),
      arr([C[0] - 2.5, C[1]], [C[0] + 2.6, C[1]], 'fixed', 'x', 1.4), arr([C[0], C[1] - 2.4], [C[0], C[1] + 2.5], 'fixed', 'y', 1.4), circ(C, RD, 'fixed', true),
      txt([C[0] + 2.4, C[1] + 2.0], 'γ = ?', 'accent', 20)),
    widget: () => ({ k: 'angle', center: C, radius: RD, start: 0.2 }),
    truth: ({ ga }) => wrap(ga * DEG),
    reveal: (i) => {
      const Rm = R(i), sb = Math.sin(i.be * DEG);
      const tip: V2 = [C[0] - (Rm[2]![0]! / sb) * RD, C[1] + (Rm[2]![1]! / sb) * RD];
      return [truthArrow(C, pol(RD, i.ga * DEG, C), `γ = ${i.ga}°`), { k: 'point', at: tip, role: 'truth', size: 5 },
        seg(C, [tip[0], C[1]], 'truth', 2.5), seg([tip[0], C[1]], tip, 'truth', 2, true), txt([tip[0], C[1] + (tip[1] > C[1] ? -0.35 : 0.35)], '−R₃₁', 'truth', 13),
        truthText([2.7, 2.4], 'γ = atan2(R₃₂, −R₃₁)', 15)];
    },
    hints: (i) => {
      const Rm = R(i), a = -Rm[2]![0]!, b = Rm[2]![1]!, sb = Math.sin(i.be * DEG), q = Math.floor(Math.atan2(b, a) / (PI / 2)) * (PI / 2);
      return [
        [box([rowX, rowY], 3 * M0.dx + 0.2, M0.dy + 0.1)],
        [note([2.7, -1.5], 'R₃₁ = −sin β cos γ', 15), note([2.7, -2.1], 'R₃₂ = sin β sin γ', 15)],
        [{ k: 'arc', c: C, r: RD * 0.5, a0: q, a1: q + PI / 2, role: 'hint', wedge: true },
          note([C[0] - 1.6, C[1] - 2.35], `${a > 0 ? '−R₃₁ > 0' : '−R₃₁ < 0'}, ${b > 0 ? 'R₃₂ > 0' : 'R₃₂ < 0'}`, 14)],
        [seg([C[0], C[1] - 0.12], [C[0] + (a / sb) * RD, C[1] - 0.12], 'hint', 4), mark([C[0] + (a / sb) * RD, C[1] - 0.12]), note([C[0] + (a / sb) * RD, C[1] - 0.5], '−R₃₁/sin β', 13)],
      ];
    },
    misconceptions: [{
      test: (p, i) => { const Rm = R(i), w = Math.atan2(Rm[2]![1]!, Rm[2]![0]!); return angleDiff(p, w) < 8 * DEG && angleDiff(w, i.ga * DEG) > 16 * DEG; },
      hint: () => [note([6.0, 2.4], 'R₃₁ carries a minus', 15)],
    }],
  }));
}
{
  type I = { x: number; y: number };
  const S = 0.75, C: V2 = [0, 0];
  probes.push(defineProbe<I, number>({
    id: 'rigid.euler-inverse/plain-arctan', concept: 'rigid.euler-inverse', pattern: 'set-angle', prompt: 'Where does plain arctan(y/x) point?', difficulty: 3,
    generate: (r) => { for (;;) { const x = r() < 0.8 ? -r.int(1, 3) : r.int(1, 3), y = r.pick([-3, -2, -1, 1, 2, 3]); if (Math.abs(Math.abs(Math.atan2(y, x)) - PI / 2) > 0.2) return { x, y }; } },
    scene: ({ x, y }) => scene2([-6.2, -2.8, 6.2, 2.8],
      ...[-3, -2, -1, 1, 2, 3].flatMap((k): El2[] => [seg([k * S, -2.5], [k * S, 2.5], 'fixed', 0.6), seg([-2.5, k * S], [2.5, k * S], 'fixed', 0.6)]),
      arr([-2.6, 0], [2.7, 0], 'x', 'x', 1.4), arr([0, -2.6], [0, 2.7], 'y', 'y', 1.4),
      pt([x * S, y * S], 'given', `(${n(x)}, ${n(y)})`, 7), seg(C, [x * S, y * S], 'given', 2, true), txt([x * S / 2 - (y / Math.hypot(x, y)) * 0.75 * Math.sign(x * y || 1), y * S / 2 + (x / Math.hypot(x, y)) * 0.75 * Math.sign(x * y || 1)], 'atan2 ray', 'given', 14),
      txt([-4.6, 1.6], 'arctan(y/x)', 'accent', 22), txt([-4.6, 0.8], 'ray = ?', 'accent', 18)),
    widget: () => ({ k: 'angle', center: C, radius: 2.3, start: 2.0 }),
    truth: ({ x, y }) => Math.atan(y / x),
    reveal: ({ x, y }) => [truthArrow(C, pol(2.3, Math.atan(y / x)), `${n(rnd(Math.atan(y / x) / DEG, 0))}°`)],
    hints: ({ x, y }) => [
      [ring([x * S, y * S], 0.4), note([-4.6, -0.2], `y/x = ${n(rnd(y / x))}`, 16)],
      [note([-4.6, -0.9], 'arctan: −90° to 90°', 16)],
      [{ k: 'arc', c: C, r: 1.4, a0: -PI / 2, a1: PI / 2, role: 'hint', wedge: true }],
      [note([-4.6, -1.6], x < 0 ? 'x < 0: lost a π' : 'x > 0: they agree', 16)],
    ],
    misconceptions: [{ test: (p, { x, y }) => x < 0 && angleDiff(p, Math.atan2(y, x)) < 8 * DEG, hint: () => [note([4.6, -2.0], 'that is atan2', 16)] }],
  }));
}
{
  type I = { be: number; al: number };
  const C: V2 = [8.3, 0], RD = 1.95;
  const col = ({ be, al }: I): V3 => [Math.sin(be * DEG) * Math.cos(al * DEG), Math.sin(be * DEG) * Math.sin(al * DEG), Math.cos(be * DEG)];
  probes.push(defineProbe<I, number>({
    id: 'rigid.euler-inverse/beta-from-column', concept: 'rigid.euler-inverse', pattern: 'set-value', prompt: 'Set β from the third column.', difficulty: 3,
    generate: (r) => ({ be: r.pick([30, 45, 60, 90, 120, 135, 150]), al: r.pick([0, 45, 90, 150, -60, -120]) }),
    scene: (i) => { const c = col(i); return scene2([-0.6, -2.8, 12.2, 2.8],
      txt([1.0, 0.0], 'z′ =', 'given', 20), ...mxEls(mx([1.6, 0.9], 3, 1, 1.3, 0.62), c.map((v) => [v]), 'given', 18), txt([2.25, -1.55], '(column 3)', 'fixed', 13),
      txt([5.3, 1.4], 'R₁₃ = sin β cos α', 'given', 15), txt([5.3, 0.7], 'R₂₃ = sin β sin α', 'given', 15), txt([5.3, 0.0], 'R₃₃ = cos β', 'given', 15),
      arc(C, RD, -PI / 2, PI / 2, 'fixed'), arr([C[0], C[1] - RD - 0.2], [C[0], C[1] + RD + 0.45], 'z', 'z', 1.4),
      ...[0, 45, 90, 135, 180].map((d) => txt(pol(RD + 0.4, PI / 2 - d * DEG, C), `${d}°`, 'fixed', 12)),
      txt([C[0] - 0.9, C[1] + 0.3], 'β from z', 'given', 14), txt([11.3, 1.9], 'β = ?', 'accent', 20)); },
    widget: () => ({ k: 'value', min: 0, max: 180, step: 15, start: 0, display: 'slider' }),
    truth: ({ be }) => be,
    live: (_i, p) => [arr(C, pol(RD * 0.92, PI / 2 - p * DEG, C), 'pred', `${p}°`, 2.5)],
    reveal: ({ be }) => [truthArrow(C, pol(RD, PI / 2 - be * DEG, C), `β = ${be}°`)],
    hints: (i) => { const c = col(i), sb = Math.hypot(c[0], c[1]), h = C[1] + c[2] * RD; return [
      [box([2.25, 0.9 - 0.62 * 2.5], 1.5, 0.7)],
      [seg([C[0] - 0.3, h], [C[0] + RD + 0.3, h], 'hint', 2, true), note([C[0] - 1.05, h], 'height R₃₃', 13)],
      [note([5.3, -1.0], c[2] < -0.01 ? 'R₃₃ < 0: β > 90°' : c[2] > 0.01 ? 'R₃₃ > 0: β < 90°' : 'R₃₃ = 0: β = 90°', 16)],
      [mark([C[0] + sb * RD, h]), seg([C[0] + sb * RD, h], [C[0] + sb * RD, C[1]], 'hint', 1.6, true), note([5.3, -1.8], `sin β = ${n(rnd(sb))}`, 16)],
    ]; },
    misconceptions: [{ test: (p, { be }) => be !== 90 && p === 180 - be, hint: () => [note([8.6, 2.3], 'sign of R₃₃ decides', 15)] }],
  }));
}

// ═════════════ rigid.zyz-singularity ═════════════
{
  type Tr = { al: number; be: number; ga: number };
  type I = { ph: number; cards: Tr[] };
  const V = cam({ distance: 5, target: [0, 0, 0.35] });
  const ok = (t: Tr, ph: number) => t.be === 0 && t.al + t.ga === ph;
  const dial = (t: Tr): Scene2 => {
    const a = t.al * DEG, g = t.ga * DEG;
    return card2([-1.6, -1.35, 1.6, 1.35], circ([0, -0.05], 0.75, 'fixed', true), pt([0, -0.05], 'given', undefined, 3),
      ...curl([0, -0.05], 0.55, 0, a, 'given'), ...curl([0, -0.05], 0.85, a, a + g, 'accent'),
      txt([0, 1.05], `(${n(t.al)}°, ${n(t.be)}°, ${n(t.ga)}°)`, 'given', 15), txt([0, -1.15], 'α then γ', 'fixed', 12));
  };
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.zyz-singularity/pick-triples', concept: 'rigid.zyz-singularity', pattern: 'pick-picture', prompt: 'Pick every triple giving this frame.', difficulty: 3,
    generate: (r) => {
      const ph = r.pick([30, 60, 90, 120]);
      const good: Tr[] = r.shuffle([0, 15, 30, 45, 60, 75, 90, -30, -45, 120, 150].filter((a) => a !== ph && Math.abs(ph - a) <= 150)).slice(0, r.int(1, 2)).map((a) => ({ al: a, be: 0, ga: ph - a }));
      const nBad = 4 - good.length, a0 = r.pick([15, 30, 45]), a1 = r.pick([60, 75, 90]);
      const bad: Tr[] = [{ al: ph + a0, be: 0, ga: a0 }, { al: a1, be: 30, ga: ph - a1 }, { al: -a0, be: 0, ga: ph - a0 }].slice(0, nBad);
      return { ph, cards: r.shuffle([...good, ...bad]) };
    },
    scene: ({ ph }) => scene3([floor3(3), ...twoFrames(rAx('z', ph)), ...curl3([0, 0, 1], 1.65, 0.35, 'accent'), tagR(V, 0, `turned ${ph}° about z`), tagR(V, 1, 'which ZYZ triples?', 'accent')], V),
    widget: ({ cards }) => ({ k: 'pick', options: cards.map(dial) }),
    truth: ({ ph, cards }) => cards.map((t, k) => (ok(t, ph) ? k : -1)).filter((k) => k >= 0),
    reveal: ({ ph }) => [tagR(V, 2, `β = 0, α + γ = ${ph}°`, 'truth')],
    hints: ({ ph, cards }) => [
      [tagL(V, 0, 'β = 0: both turns about z')],
      [tagL(V, 1, 'angles add')],
      [tagL(V, 2, `need α + γ = ${ph}°`)],
      [tagL(V, 3, (cards.filter((t) => ok(t, ph)).length === 1 ? '1 card fits' : `${cards.filter((t) => ok(t, ph)).length} cards fit`))],
    ],
    misconceptions: [
      { test: (p, { cards }) => p.some((k) => cards[k]!.be !== 0), hint: () => [tagL(V, 4, 'β ≠ 0 tilts z')] },
      { test: (p, { ph, cards }) => p.some((k) => cards[k]!.be === 0 && cards[k]!.al + cards[k]!.ga !== ph), hint: () => [tagL(V, 4, 'add α and γ')] },
    ],
  }));
}
{
  type I = { s: number; opts: string[]; answer: number };
  const V = cam({ distance: 5, target: [0, 0, 0.35] });
  probes.push(defineProbe<I, number>({
    id: 'rigid.zyz-singularity/meaningful', concept: 'rigid.zyz-singularity', pattern: 'pick-picture', prompt: 'At β = 0, which number still matters?', difficulty: 3,
    generate: (r) => { const { options, answer } = shuffled(r, 'α + γ', ['α − γ', 'α alone', 'γ alone']); return { s: r.pick([45, 60, 90, 120]), opts: options, answer }; },
    scene: ({ s }) => scene3([floor3(3), ...twoFrames(rAx('z', s)), ...curl3([0, 0, 1], 1.65, 0.35, 'accent'), tagR(V, 0, 'R_z(α) R_y(0) R_z(γ)'), tagR(V, 1, 'β = 0', 'accent')], V),
    widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => card2([-1.6, -0.9, 1.6, 0.9], txt([0, 0], o, 'given', 30))) }),
    truth: ({ answer }) => answer,
    reveal: ({ s }) => [tagR(V, 2, `R_z(α + γ) = R_z(${s}°)`, 'truth')],
    hints: () => [
      [tagL(V, 0, 'R_y(0) = I')],
      [path3(turnPath([0, 0, 1], [1, 0, 0], 2 * PI, 40), 'hint', true), tagL(V, 1, 'both turns about z')],
      [tagL(V, 2, 'R_z(α) R_z(γ) = R_z(?)')],
      [tagL(V, 3, 'R_z(30°) R_z(40°) = ?')],
    ],
    misconceptions: [{ test: (p, { opts }) => opts[p] === 'α − γ', hint: () => [tagL(V, 4, 'same direction: add')] }],
  }));
}
{
  type I = { ph: number };
  const N = 25;
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.zyz-singularity/line-sketch', concept: 'rigid.zyz-singularity', pattern: 'sketch-curve', prompt: 'Sketch γ against α for this frame.', difficulty: 3,
    generate: (r) => ({ ph: r.pick([0, 30, 60, 90]) }),
    scene: ({ ph }) => scene2([-4.6, -4.4, 8.6, 4.6],
      seg([-3, 0], [3.2, 0], 'fixed', 1.4), seg([0, -4], [0, 4.2], 'fixed', 1.4), txt([3.5, 0.3], 'α', 'fixed', 15), txt([0.35, 4.3], 'γ', 'given', 16),
      ...[-3, -2, -1, 1, 2, 3].flatMap((k): El2[] => [seg([k, -0.08], [k, 0.08], 'fixed', 1.2), txt([k, -0.35], `${k * 30}°`, 'fixed', 11)]),
      ...[-3, -2, -1, 1, 2, 3, 4].flatMap((k): El2[] => [seg([-0.08, k], [0.08, k], 'fixed', 1.2), txt([-0.5, k], `${k * 30}°`, 'fixed', 11)]),
      txt([6.0, 2.6], `R = R_z(${ph}°)`, 'given', 22), txt([6.0, 1.6], 'β = 0', 'accent', 20), txt([6.0, 0.7], 'all (α, γ) that work', 'given', 14)),
    widget: () => ({ k: 'sketch', from: -3, to: 3, samples: N, yMin: -4, yMax: 4.2 }),
    truth: ({ ph }) => samples(-3, 3, N, (a) => Math.max(-4, Math.min(4.2, ph / 30 - a))),
    reveal: ({ ph }) => [{ k: 'curve', f: (a) => ph / 30 - a, from: Math.max(-3, ph / 30 - 4.2), to: 3, role: 'truth', width: 3 }, truthText([6.0, -0.6], `α + γ = ${ph}°`, 20)],
    hints: ({ ph }) => [
      [ring([0, ph / 30], 0.3), note([1.6, ph / 30 + 0.5], `α = 0: γ = ${ph}°`, 14)],
      [nudge([0.3, ph / 30 - 0.6], [1.3, ph / 30 - 1.6], 'α up, γ down')],
      [mark([ph / 30, 0], 'γ = 0 here')],
      [{ k: 'curve', f: (a) => ph / 30 - a, from: -1, to: 0, role: 'hint', width: 3 }],
    ],
    misconceptions: [{ test: (p, { ph }) => rms(p, samples(-3, 3, N, (a) => Math.max(-4, Math.min(4.2, ph / 30 + a)))) < 0.8, hint: () => [note([6.0, -1.6], 'they must add up', 15)] }],
  }));
}

// ═════════════ aircraft helpers ═════════════
/** A stick aircraft in body frame R: nose along x′, wings along y′, fin along z′. */
const plane3 = (R: Mat, role: Role = 'given', s = 1, o: V3 = O3): El3[] => {
  const P = (v: number[]) => add3(o, rot3(R, sc3(v, s)));
  return [
    ar3(P([-0.95, 0, 0]), P([1.25, 0, 0]), role, undefined, 5),
    path3([P([0.3, 0, 0]), P([-0.25, 1.05, 0]), P([-0.45, 1.05, 0]), P([-0.2, 0, 0]), P([-0.45, -1.05, 0]), P([-0.25, -1.05, 0])], role, true),
    path3([P([-0.6, 0, 0]), P([-0.88, 0, 0.5]), P([-1.0, 0, 0.5]), P([-0.95, 0, 0])], role, true),
  ];
};
/** Side view of an aircraft pitched by θ (z up, so nose-up is θ < 0). */
const side2 = (c: V2, th: number, s: number, role: Role = 'given'): El2[] => {
  const a = -th * DEG, P = (x: number, y: number): V2 => { const q = rot2v([x * s, y * s], a); return [c[0] + q[0], c[1] + q[1]]; };
  return [arr(P(-0.95, 0), P(1.25, 0), role, undefined, 3), { k: 'polyline', pts: [P(-0.6, 0), P(-0.9, 0.5), P(-1.02, 0.5), P(-0.95, 0)], role, width: 2 },
    { k: 'polyline', pts: [P(0.25, -0.02), P(-0.35, -0.02)], role, width: 5 }];
};

// ═════════════ rigid.euler-angles-zyx ═════════════
{
  type I = { ps: number; th: number; ph: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  const R = ({ ps, th, ph }: I) => eulerZYX(ps * DEG, th * DEG, ph * DEG);
  probes.push(defineProbe<I, Mat>({
    id: 'rigid.euler-angles-zyx/fly-pose', concept: 'rigid.euler-angles-zyx', pattern: 'place-frame', prompt: 'Turn the aircraft frame to this pose.', difficulty: 4,
    generate: (r) => ({ ps: r.pick([45, 90, -45, -90, 135]), th: r.pick([-30, -45, 30, 45, -60]), ph: r.pick([30, 45, 90, -90, -45, 60]) }),
    scene: (i) => scene3([floor3(3), ...axes3(I3, 1.6, 'fixed', ['x', 'y', 'z'], O3, 1.6), ...plane3(I3, 'fixed', 0.7),
      tagR(V, 0, `yaw ψ = ${n(i.ps)}°`, 'accent'), tagR(V, 1, `pitch θ = ${n(i.th)}°`, 'accent'), tagR(V, 2, `roll φ = ${n(i.ph)}°`, 'accent'), tagR(V, 3, 'R_z(ψ) R_y(θ) R_x(φ)')], V),
    widget: () => ({ k: 'frame3', start: homog(I3, O3) }),
    truth: (i) => homog(R(i), O3),
    reveal: (i) => [fr3(R(i), 'truth', 'R', 1.1), ...plane3(R(i), 'truth', 0.7)],
    hints: (i) => {
      const R1 = rAx('z', i.ps), R2 = mul(R1, rAx('y', i.th));
      return [
        [tagL(V, 0, 'yaw → pitch → roll'), tagL(V, 1, 'buttons: fixed axes')],
        [...plane3(R1, 'hint', 0.45, [0.4, -2.3, 0.5]), t3([0.4, -2.3, 1.25], 'after yaw', 'hint'), tagL(V, 2, 'fixed: reverse order')],
        [...plane3(R2, 'hint', 0.45, [0.4, 2.3, 0.5]), t3([0.4, 2.3, 1.25], 'after pitch', 'hint')],
        [line3(colsOf(R2)[0], 'hint', 3.6), tagL(V, 3, 'roll about nose'), tagL(V, 4, 'press φ, θ, then ψ')],
      ];
    },
    misconceptions: [{ test: (p, i) => isFrameClose(p, mul(mul(rAx('x', i.ph), rAx('y', i.th)), rAx('z', i.ps))), hint: () => [tagL(V, 5, 'fixed buttons: reverse order')] }],
  }));
}
{
  type I = { ps: number; th: number };
  const view = (ps: number): View3 => cam({ distance: 5.2, target: [0, 0, 0.25], yaw: ps * DEG - PI / 2 + 0.35, pitch: 0.18 });
  const R = ({ ps, th }: I) => mul(rAx('z', ps), rAx('y', th));
  probes.push(defineProbe<I, number>({
    id: 'rigid.euler-angles-zyx/set-pitch', concept: 'rigid.euler-angles-zyx', pattern: 'set-angle', prompt: 'Set the pitch θ of this aircraft.', difficulty: 3,
    generate: (r) => ({ ps: r.pick([0, 30, 60, 90, 135, -45, -120]), th: r.pick([-75, -60, -45, -30, 30, 45, 60]) }),
    scene: (i) => { const V = view(i.ps), Rm = R(i), h: V3 = [Math.cos(i.ps * DEG), Math.sin(i.ps * DEG), 0];
      return scene3([floor3(3), ...plane3(Rm, 'given', 1.0), seg3(sc3(h, -1.6), sc3(h, 1.9), 'fixed', true, 1.5), t3(sc3(h, 2.0), 'level', 'fixed'),
        ar3(O3, sc3(colsOf(Rm)[1], 1.5), 'y', 'y′', 2.5), ...curl3(colsOf(Rm)[1], 1.35, 0.25, 'y'),
        tagR(V, 0, 'R_z(ψ) R_y(θ)'), tagR(V, 1, 'θ = ?', 'accent')], V); },
    widget: () => ({ k: 'value', min: -90, max: 90, step: 15, start: 0, display: 'slider' }),
    truth: ({ th }) => th,
    reveal: (i) => { const h: V3 = [Math.cos(i.ps * DEG), Math.sin(i.ps * DEG), 0], nose = colsOf(R(i))[0];
      return [path3(Array.from({ length: 17 }, (_, k) => sc3(normalize(add(scale(h, 1 - k / 16), scale(nose, k / 16))), 1.5)), 'truth'), t3(sc3(normalize(add(h, nose)), 1.75), `θ = ${i.th}°`, 'truth')]; },
    hints: (i) => { const V = view(i.ps), nose = colsOf(R(i))[0], h: V3 = [Math.cos(i.ps * DEG), Math.sin(i.ps * DEG), 0];
      return [
        [ring3(sc3(nose, 1.25), 0.2)],
        [tagL(V, 0, 'pitch: about y′'), tagL(V, 1, 'thumb along y′')],
        [tagL(V, 2, i.th < 0 ? 'nose up: θ < 0' : 'nose down: θ > 0')],
        [path3(Array.from({ length: 17 }, (_, k) => sc3(normalize(add(scale(h, 1 - k / 16), scale(nose, k / 16))), 1.5)), 'hint'), tagL(V, 3, 'measure this arc')],
      ]; },
    misconceptions: [{ test: (p, { th }) => p === -th, hint: (i) => [tagL(view(i.ps), 4, 'right-hand rule')] }],
  }));
}
{
  type I = { seq: Ax[]; mode: 'moving' | 'fixed'; opts: string[]; answer: number };
  const SEQS: Ax[][] = [['y', 'z', 'x'], ['x', 'y', 'z'], ['z', 'x', 'y'], ['x', 'z', 'y'], ['y', 'x', 'z']];
  const V = cam({ distance: 5.6 });
  const f = (s: Ax[]) => s.map((a) => `R_${a}`).join(' ');
  probes.push(defineProbe<I, number>({
    id: 'rigid.euler-angles-zyx/axis-order', concept: 'rigid.euler-angles-zyx', pattern: 'pick-picture', prompt: 'Which product builds these three turns?', difficulty: 3,
    generate: (r) => {
      const seq = r.pick(SEQS), mode = r.pick(['moving', 'fixed'] as const), want = mode === 'moving' ? seq : [...seq].reverse();
      const others = [['x', 'y', 'z'], ['x', 'z', 'y'], ['y', 'x', 'z'], ['y', 'z', 'x'], ['z', 'x', 'y'], ['z', 'y', 'x']].map((s) => f(s as Ax[])).filter((s) => s !== f(want) && s !== f([...want].reverse()));
      const { options, answer } = shuffled(r, f(want), [f([...want].reverse()), ...r.shuffle(others).slice(0, 2)]);
      return { seq, mode, opts: options, answer };
    },
    scene: ({ seq, mode }) => scene3([floor3(3), ...axes3(I3, 1.25, undefined, ['x', 'y', 'z'], O3, 2), ...plane3(I3, 'fixed', 0.6),
      ...seq.flatMap((a, k) => [...curl3(E[a], 1.45, 0.22, 'accent'), t3(sc3(E[a], 1.85), mode === 'moving' && k > 0 ? `${k + 1}: new ${a}` : `${k + 1}: ${a}`, 'accent')]),
      tagR(V, 0, mode === 'moving' ? 'about moving axes' : 'about fixed axes', 'accent'), tagR(V, 1, `${seq.join(' → ')}`)], V),
    widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => card2([-1.6, -0.9, 1.6, 0.9], txt([0, 0], o, 'given', 28))) }),
    truth: ({ answer }) => answer,
    reveal: ({ seq, mode }) => [tagR(V, 2, `R = ${f(mode === 'moving' ? seq : [...seq].reverse())}`, 'truth')],
    hints: ({ seq, mode }) => [
      [ring3(sc3(E[seq[0]!], 1.45), 0.3), tagL(V, 0, 'turn 1 here')],
      [tagL(V, 1, mode === 'moving' ? 'moving: left→right' : 'fixed: right→left')],
      [tagL(V, 2, mode === 'moving' ? 'turn 1 leftmost' : 'turn 1 rightmost')],
      [tagL(V, 3, mode === 'moving' ? `R_${seq[0]} R_? R_?` : `R_? R_? R_${seq[0]}`)],
    ],
    misconceptions: [{ test: (p, { opts, seq, mode }) => opts[p] === f(mode === 'moving' ? [...seq].reverse() : seq), hint: ({ mode }) => [tagL(V, 4, mode === 'moving' ? 'body axes: as read' : 'fixed: reversed')] }],
  }));
}

// ═════════════ rigid.gimbal-singularity ═════════════
{
  type I = { ps: number; th: number; cards: V3[]; answer: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.4] });
  const R = ({ ps, th }: { ps: number; th: number }) => mul(rAx('z', ps), rAx('y', th));
  probes.push(defineProbe<I, number>({
    id: 'rigid.gimbal-singularity/roll-axis', concept: 'rigid.gimbal-singularity', pattern: 'pick-picture', prompt: 'At this pitch, where is the roll axis?', difficulty: 3,
    generate: (r) => {
      const ps = r.pick([0, 30, 45, 90, -60]), th = r.pick([-90, 90]), h: V3 = [Math.cos(ps * DEG), Math.sin(ps * DEG), 0];
      const nose = colsOf(R({ ps, th }))[0];
      const { options, answer } = shuffled(r, P3(nose.map((x) => rnd(x, 6))), [sc3(nose, -1), h, P3([-h[1], h[0], 0])]);
      return { ps, th, cards: options, answer };
    },
    scene: (i) => { const R0 = rAx('z', i.ps); return scene3([floor3(3), line3([0, 0, 1], 'fixed', 4.2), t3([0.15, 0.1, 2.05], 'yaw axis', 'fixed'), ...plane3(R0, 'given', 0.85),
      ar3(O3, sc3(colsOf(R0)[1], 1.45), 'y', 'y′', 2.5),
      tagR(V, 0, `pitch θ = ${n(i.th)}°`, 'accent'), tagR(V, 1, `yaw ψ = ${n(i.ps)}°`), tagR(V, 2, 'roll: about nose')], V); },
    widget: ({ cards }) => ({ k: 'choice', options: cards.map((d) => card3([line3([0, 0, 1], 'fixed', 3), ...axes3(I3, 0.7, 'fixed', ['x', 'y', 'z'], O3, 1.2),
      ar3(O3, sc3(d, 1.25), 'accent', 'roll', 5)])) }),
    truth: ({ answer }) => answer,
    reveal: (i) => [...plane3(R(i), 'truth', 0.85), line3(colsOf(R(i))[0], 'truth', 3.2), tagR(V, 3, i.th < 0 ? 'roll axis = +z' : 'roll axis = −z', 'truth')],
    hints: (i) => { const R0 = rAx('z', i.ps), nose0 = colsOf(R0)[0], y1 = colsOf(R0)[1]; return [
      [ring3(sc3(nose0, 1.05), 0.22), tagL(V, 0, 'track the nose')],
      [...curl3(y1, 1.25, 0.25, 'hint', Math.sign(i.th)), tagL(V, 1, 'pitch: about y′')],
      [tagL(V, 2, i.th < 0 ? 'θ < 0: nose up' : 'θ > 0: nose down')],
      [path3(turnPath(y1, sc3(nose0, 1.3), (i.th * DEG) / 2, 14), 'hint'), tagL(V, 3, 'halfway there')],
    ]; },
    misconceptions: [
      { test: (p, i) => Math.abs(i.cards[p]![2]!) < 0.1, hint: () => [tagL(V, 4, 'pitch moved the nose')] },
      { test: (p, i) => dot(i.cards[p]!, colsOf(R(i))[0]) < -0.9, hint: () => [tagL(V, 4, 'up or down?')] },
    ],
  }));
}
{
  type I = { pitches: number[] };
  const V = cam({ distance: 5.6, target: [0, 0, 0.4] });
  const R0 = eulerZYX(-60 * DEG, -30 * DEG, 0);
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.gimbal-singularity/lock-pitches', concept: 'rigid.gimbal-singularity', pattern: 'pick-picture', prompt: 'Pick every pitch where ZYX angles lock.', difficulty: 3,
    generate: (r) => {
      const good = r.shuffle([-90, 90]).slice(0, r.int(1, 2));
      return { pitches: r.shuffle([...good, ...r.shuffle([-60, -45, -30, 0, 30, 45, 60]).slice(0, 4 - good.length)]) };
    },
    scene: () => scene3([floor3(3), line3([0, 0, 1], 'fixed', 4.2), t3([0.15, 0.1, 2.05], 'yaw axis', 'fixed'), ...plane3(R0, 'given', 0.9),
      line3(colsOf(R0)[0], 'accent', 3.4), t3(sc3(colsOf(R0)[0], 1.75), 'roll axis', 'accent'), tagR(V, 0, 'R_z(ψ) R_y(θ) R_x(φ)'), tagR(V, 1, 'side views below')], V),
    widget: ({ pitches }) => ({ k: 'pick', options: pitches.map((th) => card2([-1.7, -1.35, 1.7, 1.35], seg([-1.5, -1.1], [1.5, -1.1], 'fixed', 1.2), seg([0, -1.25], [0, 1.25], 'fixed', 1.2, true),
      txt([0.45, 1.15], 'z', 'fixed', 12), ...side2([0, 0], th, 0.85))) }),
    truth: ({ pitches }) => pitches.map((t, k) => (Math.abs(t) === 90 ? k : -1)).filter((k) => k >= 0),
    reveal: () => [tagR(V, 2, 'θ = ±90°: nose ∥ z', 'truth')],
    hints: ({ pitches }) => [
      [tagL(V, 0, 'watch the nose')],
      [tagL(V, 1, 'yaw axis: vertical')],
      [tagL(V, 2, 'nose ∥ yaw axis?')],
      [tagL(V, 3, pitches.filter((t) => Math.abs(t) === 90).length === 1 ? '1 card locks' : '2 cards lock')],
    ],
    misconceptions: [
      { test: (p, { pitches }) => p.some((k) => pitches[k] === 0), hint: () => [tagL(V, 4, 'level is fine')] },
      { test: (p, { pitches }) => p.some((k) => pitches[k] !== 0 && Math.abs(pitches[k]!) !== 90), hint: () => [tagL(V, 4, 'only vertical noses')] },
    ],
  }));
}
{
  // At θ = ∓90° the nose lies on the yaw axis, so roll turns about the same line as yaw: only ψ ± φ matters.
  type Tr = { ps: number; th: number; ph: number; kind: 'same' | 'sign' | 'tilt' | 'roll' };
  type I = { ps0: number; th0: number; cards: Tr[] };
  const V = cam({ distance: 5.6, target: [0, 0, 0.4] });
  const Rz = (t: { ps: number; th: number; ph: number }) => eulerZYX(t.ps * DEG, t.th * DEG, t.ph * DEG);
  const same = (t: Tr, i: { ps0: number; th0: number }) => rotErr(Rz(t), Rz({ ps: i.ps0, th: i.th0, ph: 0 })) < 1;
  const dial = (c: V2, a: number, role: Role, name: string): El2[] => [circ(c, 0.5, 'fixed', true), pt(c, 'given', undefined, 3), seg(c, [c[0] + 0.62, c[1]], 'fixed', 1),
    ...(Math.abs(a) > 1e-9 ? curl(c, 0.42, 0, a * DEG, role) : []), txt([c[0], c[1] - 0.82], name, 'fixed', 12)];
  const card = (t: Tr): Scene2 => card2([-1.7, -1.35, 1.7, 1.35], txt([0, 1.05], `(${n(t.ps)}°, ${n(t.th)}°, ${n(t.ph)}°)`, 'given', 15),
    ...dial([-0.8, -0.05], t.ps, 'given', 'yaw ψ'), ...dial([0.8, -0.05], t.ph, 'accent', 'roll φ'));
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.gimbal-singularity/same-pose', concept: 'rigid.gimbal-singularity', pattern: 'pick-picture', prompt: 'Pick every triple giving this same pose.', difficulty: 4,
    generate: (r) => {
      for (;;) {
        const th0 = r.pick([-90, 90]), ps0 = r.pick([30, 60, 90, -45, 120]), s = th0 < 0 ? 1 : -1;   // −90°: ψ + φ = ψ0;  +90°: ψ − φ = ψ0
        const phs = r.shuffle([30, 45, 60, 90, -30, -45, -60]);
        const nGood = r.int(1, 2), cards: Tr[] = phs.slice(0, nGood).map((ph) => ({ ps: ps0 - s * ph, th: th0, ph, kind: 'same' }));
        const bad: Tr[] = r.shuffle([
          { ps: ps0 + s * phs[2]!, th: th0, ph: phs[2]!, kind: 'sign' },
          { ps: ps0 - s * phs[3]!, th: th0 + (th0 < 0 ? 15 : -15), ph: phs[3]!, kind: 'tilt' },
          { ps: ps0, th: th0, ph: phs[4]!, kind: 'roll' },
        ]);
        const all = r.shuffle([...cards, ...bad.slice(0, 4 - nGood)]);
        if (all.every((c) => Math.abs(c.ps) <= 180) && all.filter((c) => same(c, { ps0, th0 })).length === nGood) return { ps0, th0, cards: all };
      }
    },
    scene: ({ ps0, th0 }) => { const R0 = Rz({ ps: ps0, th: th0, ph: 0 }); return scene3([floor3(3), line3([0, 0, 1], 'fixed', 4.2), t3([0.15, 0.1, 2.05], 'yaw axis', 'fixed'),
      ...plane3(R0, 'given', 0.85), tagR(V, 0, `ψ = ${n(ps0)}°  θ = ${n(th0)}°  φ = 0`, 'accent'), tagR(V, 1, 'R_z(ψ) R_y(θ) R_x(φ)'), tagR(V, 2, 'same pose?')], V); },
    widget: ({ cards }) => ({ k: 'pick', options: cards.map(card) }),
    truth: (i) => i.cards.map((c, k) => (same(c, i) ? k : -1)).filter((k) => k >= 0),
    reveal: ({ ps0, th0 }) => [...plane3(Rz({ ps: ps0, th: th0, ph: 0 }), 'truth', 0.85), tagR(V, 3, th0 < 0 ? 'only ψ + φ counts' : 'only ψ − φ counts', 'truth')],
    hints: (i) => { const nose = colsOf(Rz({ ps: i.ps0, th: i.th0, ph: 0 }))[0]; return [
      [ring3(sc3(nose, 1.1), 0.22), tagL(V, 0, 'nose ∥ yaw axis')],
      [...curl3(nose, 1.35, 0.3, 'hint'), tagL(V, 1, 'roll spins about z')],
      [tagL(V, 2, i.th0 < 0 ? 'θ = −90°: ψ + φ' : 'θ = 90°: ψ − φ')],
      [tagL(V, 3, `${i.th0 < 0 ? 'ψ + φ' : 'ψ − φ'} = ${n(i.ps0)}°?`)],
    ]; },
    misconceptions: [
      { test: (p, { cards }) => p.some((k) => cards[k]!.kind === 'sign'), hint: ({ th0 }) => [tagL(V, 4, th0 < 0 ? 'nose up: angles add' : 'nose down: angles subtract')] },
      { test: (p, { cards }) => p.some((k) => cards[k]!.kind === 'tilt'), hint: () => [tagL(V, 4, 'only ±90° locks')] },
      { test: (p, { cards }) => p.some((k) => cards[k]!.kind === 'roll'), hint: () => [tagL(V, 4, 'roll also turns heading')] },
    ],
  }));
}
{
  type I = { ep: number };
  const N = 25;
  const yaw = (ep: number, x: number) => Math.atan2(Math.sin(ep * DEG) * Math.sin(x * 15 * DEG), Math.cos(x * 15 * DEG)) / DEG / 30;
  // Top view of the nose's shadow on the floor (cos θ, sin ε sin θ): it shrinks and swings sideways as θ → −90°.
  const IC: V2 = [2.5, -2.2];
  const shadows = (ep: number): El2[] => [seg([IC[0] - 0.3, IC[1]], [IC[0] + 1.6, IC[1]], 'hint', 1, true), txt([IC[0] + 2.9, IC[1] + 0.2], 'nose heading', 'hint', 12), txt([IC[0] + 2.9, IC[1] - 0.15], '(top view)', 'hint', 12),
    ...[-30, -60, -84].flatMap((th): El2[] => { const h = Math.atan2(Math.sin(ep * DEG) * Math.sin(th * DEG), Math.cos(th * DEG)), tip = pol(1.0, h, IC);
      return [arr(IC, tip, 'hint', undefined, 2), txt(pol(1.32, h, IC), `${th}°`, 'hint', 11)]; })];
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.gimbal-singularity/yaw-blowup', concept: 'rigid.gimbal-singularity', pattern: 'sketch-curve', prompt: 'Sketch the yaw as pitch nears −90°.', difficulty: 4,
    generate: (r) => ({ ep: r.pick([10, 20, -10, -20]) }),
    scene: ({ ep }) => scene2([-7.4, -3.7, 7.6, 3.7],
      seg([-6.3, 0], [0.4, 0], 'fixed', 1.4), seg([0, -3.3], [0, 3.4], 'fixed', 1.4), txt([-6.7, 0], 'θ', 'fixed', 15), txt([0.4, 3.5], 'yaw', 'given', 14),
      ...[-6, -4, -2].flatMap((k): El2[] => [seg([k, -0.08], [k, 0.08], 'fixed', 1.2), txt([k, -0.35], `${k * 15}°`, 'fixed', 11)]),
      ...[-3, -2, -1, 1, 2, 3].flatMap((k): El2[] => [seg([-0.08, k], [0.08, k], 'fixed', 1.2), txt([0.5, k], `${k * 30}°`, 'fixed', 11)]),
      seg([-6, -3.2], [-6, 3.2], 'fixed', 1, true),
      txt([4.3, 2.5], `R = R_x(${n(ep)}°) R_y(θ)`, 'given', 20), txt([4.3, 1.5], 'yaw = atan2(R₂₁, R₁₁)', 'given', 15),
      txt([4.3, 0.8], 'R₂₁ = sin ε sin θ', 'given', 15), txt([4.3, 0.1], 'R₁₁ = cos θ', 'given', 15)),
    widget: () => ({ k: 'sketch', from: -6, to: 0, samples: N, yMin: -3.3, yMax: 3.3 }),
    truth: ({ ep }) => samples(-6, 0, N, (x) => yaw(ep, x)),
    // the shape matters: the end must reach ±90° AND the middle must stay small (a straight ramp is wrong)
    judge: (p, { ep }) => {
      const t = samples(-6, 0, N, (x) => yaw(ep, x)), e = rms(p, t);
      return { ok: e <= 0.12 * 6.6 && Math.abs(p[0]! - t[0]!) <= 0.6 && Math.abs(p[12]! - t[12]!) <= 0.5, err: e };
    },
    reveal: ({ ep }) => [{ k: 'curve', f: (x) => yaw(ep, x), from: -6, to: 0, role: 'truth', width: 3 }, truthText([4.3, -1.2], 'huge yaw swing', 18)],
    hints: ({ ep }) => [
      [box([4.3, 0.45], 4.2, 1.5)],
      [note([4.3, -0.7], 'cos θ → 0 at −90°', 15)],
      [mark([-6, yaw(ep, -6)], 'θ = −90°'), mark([0, 0], 'θ = 0'), ...shadows(ep)],
      [{ k: 'curve', f: (x) => yaw(ep, x), from: -3, to: 0, role: 'hint', width: 3 }],
    ],
    misconceptions: [
      { test: (p) => rms(p, samples(-6, 0, N, () => 0)) < 0.5, hint: () => [note([4.3, 3.3], 'not flat near −90°', 15)] },
      { test: (p, { ep }) => rms(p, samples(-6, 0, N, (x) => (yaw(ep, -6) * x) / -6)) < 0.5, hint: () => [note([4.3, 3.3], 'small until nose vertical', 15)] },
    ],
  }));
}

// ═════════════ rigid.no-global-chart ═════════════
/** Lat-long lines about pole axis a on a sphere of radius rad. */
function globe3(a: readonly number[], rad: number, role: Role = 'fixed', lats = [-60, -30, 0, 30, 60], lons = 8): El3[] {
  const u = normalize(a), e1 = normalize(cross(u, Math.abs(u[2]!) < 0.9 ? [0, 0, 1] : [1, 0, 0])), e2 = cross(u, e1);
  const at = (lat: number, lon: number): V3 => sc3(add(scale(u, Math.sin(lat)), add(scale(e1, Math.cos(lat) * Math.cos(lon)), scale(e2, Math.cos(lat) * Math.sin(lon)))), rad);
  return [
    ...lats.map((d) => path3(Array.from({ length: 41 }, (_, k) => at(d * DEG, (2 * PI * k) / 40)), role, true)),
    ...Array.from({ length: lons }, (_, j) => path3(Array.from({ length: 31 }, (_, k) => at(-PI / 2 + (PI * k) / 30, (2 * PI * j) / lons)), role)),
  ];
}
/** Split each path3 into the part facing the camera and the part behind the ball (drawn faint), so a globe reads as a globe. */
function frontBack(els: El3[], camDir: V3, c: V3 = O3): El3[] {
  return els.flatMap((e): El3[] => {
    if (e.k !== 'path3') return [e];
    const pts = e.closed ? [...e.pts, e.pts[0]!] : [...e.pts], out: El3[] = [];
    let run: V3[] = [], front = dot(sub(pts[0]!, c), camDir) >= 0;
    const flush = () => { if (run.length > 1) out.push({ ...e, closed: false, pts: run, ...(front ? {} : { opacity: 0.3, role: 'fixed' as Role }) }); };
    for (const q of pts) {
      const f = dot(sub(q, c), camDir) >= 0;
      if (f !== front) { run.push(q); flush(); run = [q]; front = f; } else run.push(q);
    }
    flush();
    return out;
  });
}
{
  // Every 3-number label breaks somewhere; only the 9-number matrix covers every rotation smoothly. Which cards show varies.
  type I = { cards: number[] };
  const V = cam({ distance: 5.6, target: [0, 0, 0.2] });
  const OPTS: { s: string; brk: string | null }[] = [
    { s: 'ZYZ (α, β, γ)', brk: 'ZYZ: β = 0' }, { s: 'ZYX (ψ, θ, φ)', brk: 'ZYX: θ = ±90°' }, { s: 'ZXZ angles', brk: 'ZXZ: middle 0' },
    { s: 'XYZ angles', brk: 'XYZ: middle ±90°' }, { s: 'r = ω θ', brk: 'r: ‖r‖ = π' }, { s: 'matrix R (9)', brk: null }];
  const good = (i: I) => i.cards.map((c, k) => (OPTS[c]!.brk ? k : -1)).filter((k) => k >= 0);
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.no-global-chart/no-break', concept: 'rigid.no-global-chart', pattern: 'pick-picture', prompt: 'Pick every description that breaks somewhere.', difficulty: 3,
    generate: (r) => ({ cards: r.shuffle(Array.from({ length: OPTS.length }, (_, k) => k)).slice(0, 4) }),
    scene: () => scene3([{ k: 'sphere3', c: [0, 0, 0.2], r: 1.2, role: 'fixed', opacity: 0.08 }, ...globe3([0, 0, 1], 1.2, 'fixed').map((e) => ({ ...e, ...(e.k === 'path3' ? { pts: e.pts.map((p) => add3(p, [0, 0, 0.2])) } : {}) }) as El3),
      tagR(V, 0, 'every rotation'), tagR(V, 1, 'needs a label'), tagL(V, 0, 'globe ↔ flat map', 'given')], V),
    widget: ({ cards }) => ({ k: 'pick', options: cards.map((c) => card2([-1.6, -0.9, 1.6, 0.9], txt([0, 0], OPTS[c]!.s, 'given', 22))) }),
    truth: good,
    reveal: (i) => [tagR(V, 2, '3 numbers: breaks', 'truth'), ...i.cards.filter((c) => OPTS[c]!.brk).slice(0, 3).map((c, k) => tagR(V, 3 + k, OPTS[c]!.brk!, 'truth'))],
    hints: (i) => [
      [tagL(V, 1, 'count the numbers')],
      [tagL(V, 2, '3 numbers: map')],
      [tagL(V, 3, 'flat maps tear')],
      [tagL(V, 4, OPTS[i.cards.find((c) => OPTS[c]!.brk)!]!.brk!)],
    ],
    misconceptions: [
      { test: (p, i) => p.some((k) => !OPTS[i.cards[k]!]!.brk), hint: () => [tagL(V, 5, '9 numbers: no tear')] },
      { test: (p, i) => good(i).some((k) => !p.includes(k)), hint: (i, p) => { const k = good(i).find((g) => !(p ?? []).includes(g)) ?? good(i)[0]!; return [tagL(V, 5, `missed ${OPTS[i.cards[k]!]!.brk!}`)]; } },
    ],
  }));
}
{
  type I = { a: V3 };
  const RAD = 1.4, V = cam({ distance: 6.4, target: [0, 0, 0] });
  const camDir: V3 = [Math.cos(0.4) * Math.cos(0.5), Math.cos(0.4) * Math.sin(0.5), Math.sin(0.4)];
  const POLES: V3[] = [[1, 0, 1], [0, 1, 1], [1, -1, 1], [-1, 1, 1], [1, 1, 0], [1, 0, -1], [0, 1, 0]].map((v) => P3(normalize(v)));
  probes.push(defineProbe<I, V3>({
    id: 'rigid.no-global-chart/globe-pinch', concept: 'rigid.no-global-chart', pattern: 'place-point', prompt: 'Mark where this map must pinch.', difficulty: 2,
    generate: (r) => ({ a: r.pick(POLES) }),
    scene: ({ a }) => scene3([{ k: 'sphere3', c: O3, r: RAD, role: 'fixed', opacity: 0.1 }, ...frontBack(globe3(a, RAD, 'given'), camDir),
      tagR(V, 0, 'a globe map'), tagR(V, 1, 'lines = constant'), tagR(V, 2, 'latitude, longitude')], V),
    widget: () => ({ k: 'point3', start: [1.9, -1.9, -0.6], snap: 0.05 }),
    truth: ({ a }) => sc3(a, dot(a, camDir) >= 0 ? RAD : -RAD),
    judge: (p, { a }) => { const d = Math.min(norm(sub(p, sc3(a, RAD))), norm(sub(p, sc3(a, -RAD)))); return { ok: d <= 0.3, err: d }; },
    reveal: ({ a }) => [pt3(sc3(a, RAD), 'truth', 'pole'), pt3(sc3(a, -RAD), 'truth', 'pole'), line3(a, 'truth', 4), tagR(V, 3, 'pinch: like β = 0', 'truth'), tagR(V, 4, 'or ω at θ = 0', 'truth')],
    hints: ({ a }) => {
      const u = P3(a), e1 = normalize(cross(u, Math.abs(u[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]));
      const mer = (lon: number) => path3(Array.from({ length: 31 }, (_, k) => { const t = -PI / 2 + (PI * k) / 30, e2 = cross(u, e1);
        return sc3(add(scale(u, Math.sin(t)), add(scale(e1, Math.cos(t) * Math.cos(lon)), scale(e2, Math.cos(t) * Math.sin(lon)))), RAD * 1.01); }), 'hint');
      return [
        [tagL(V, 0, 'follow the meridians')],
        [mer(0), tagL(V, 1, 'one meridian')],
        [mer(PI / 2), tagL(V, 2, 'they meet where?')],
        [line3(u, 'hint', 4), tagL(V, 3, 'map axis')],
      ];
    },
    misconceptions: [{ test: (p, { a }) => Math.abs(dot(p, a)) < 0.4 * RAD, hint: () => [tagL(V, 4, 'equator is smooth')] }],
  }));
}
{
  type I = { mode: 'ZYZ' | 'ZYX'; Rs: M[] };
  const V = cam({ distance: 5.6 });
  const broken = (R: Mat, mode: 'ZYZ' | 'ZYX') => Math.abs(R[2]![mode === 'ZYZ' ? 2 : 0]!) > 0.99;
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.no-global-chart/break-frames', concept: 'rigid.no-global-chart', pattern: 'pick-picture', prompt: 'Pick every frame where these angles break.', difficulty: 4,
    generate: (r) => {
      const mode = r.pick(['ZYZ', 'ZYX'] as const), a = () => r.pick([30, 45, 60, 90, 120, -45, -90]);
      const brk = (m: 'ZYZ' | 'ZYX'): M => (m === 'ZYZ' ? (r() < 0.5 ? rAx('z', a()) : mul(rAx('x', 180), rAx('z', a()))) : mul(mul(rAx('z', a()), rAx('y', r.pick([90, -90]))), rAx('x', a())));
      const good = Array.from({ length: r.int(1, 2) }, () => brk(mode));
      const gen = () => mul(mul(rAx('z', a()), rAx('y', r.pick([0, 15, -15, 30, -30]))), rAx('x', r.pick([45, 60, -60, 90])));
      const bad = [brk(mode === 'ZYZ' ? 'ZYX' : 'ZYZ'), gen(), gen()].slice(0, 4 - good.length);
      return { mode, Rs: r.shuffle([...good, ...bad]) };
    },
    scene: ({ mode }) => scene3([floor3(3), ...axes3(I3, 1.5, undefined, ['x', 'y', 'z'], O3, 2.5), line3([0, 0, 1], 'fixed', 4.2),
      tagR(V, 0, mode === 'ZYZ' ? 'R_z(α) R_y(β) R_z(γ)' : 'R_z(ψ) R_y(θ) R_x(φ)', 'accent'), tagR(V, 1, `${mode} angles`)], V),
    widget: ({ Rs }) => ({ k: 'pick', options: Rs.map((R) => card3([line3([0, 0, 1], 'fixed', 3), ...axes3(R, 0.95, undefined, ['x′', 'y′', 'z′'], O3, 4)])) }),
    truth: ({ mode, Rs }) => Rs.map((R, k) => (broken(R, mode) ? k : -1)).filter((k) => k >= 0),
    reveal: ({ mode }) => [tagR(V, 2, mode === 'ZYZ' ? 'z′ along ±z' : 'x′ along ±z', 'truth')],
    hints: ({ mode, Rs }) => [
      [tagL(V, 0, mode === 'ZYZ' ? 'watch z′' : 'watch x′')],
      [tagL(V, 1, mode === 'ZYZ' ? 'β = 0 or 180°' : 'θ = ±90°')],
      [tagL(V, 2, mode === 'ZYZ' ? 'α, γ: one axis' : 'yaw ∥ roll')],
      [tagL(V, 3, Rs.filter((R) => broken(R, mode)).length === 1 ? '1 card breaks' : '2 cards break')],
    ],
    misconceptions: [{ test: (p, { mode, Rs }) => p.some((k) => broken(Rs[k]!, mode === 'ZYZ' ? 'ZYX' : 'ZYZ')), hint: ({ mode }) => [tagL(V, 4, mode === 'ZYZ' ? 'that breaks ZYX' : 'that breaks ZYZ')] }],
  }));
}

// ═════════════ quaternion helpers ═════════════
const qStr = (q: readonly number[], d = 2) => `(${q.map((x) => n(Math.abs(x) < 5e-3 ? 0 : rnd(x, d), d)).join(', ')})`;
const qPos = (q: readonly number[]): number[] => (q[0]! < -1e-9 || (Math.abs(q[0]!) < 1e-9 && q.slice(1).find((x) => Math.abs(x) > 1e-9)! < 0) ? q.map((x) => -x) : [...q]);
/** A slice of quaternion space: the plane (q₀, q_ax) with the unit circle drawn at radius K. */
const slice2 = (C: V2, K: number, yl: string): El2[] => [
  arr([C[0] - K - 0.5, C[1]], [C[0] + K + 0.6, C[1]], 'fixed', undefined, 1.4), arr([C[0], C[1] - K - 0.4], [C[0], C[1] + K + 0.5], 'fixed', undefined, 1.4),
  txt([C[0] + K + 0.85, C[1] - 0.05], 'q₀', 'fixed', 15), txt([C[0] + 0.45, C[1] + K + 0.45], yl, 'fixed', 15), circ(C, K, 'fixed', true),
  txt([C[0] + K + 0.15, C[1] - 0.3], '1', 'fixed', 12), txt([C[0] - K - 0.2, C[1] - 0.3], '−1', 'fixed', 12)];

// ═════════════ rigid.quaternion ═════════════
{
  type U = '1' | 'i' | 'j' | 'k';
  type I = { a: U; b: U; opts: string[]; answer: number };
  const CYC: U[] = ['i', 'j', 'k'];
  const prod = (a: U, b: U): string => {
    if (a === b) return '−1';
    const ia = CYC.indexOf(a), ib = CYC.indexOf(b), c = CYC[3 - ia - ib]!;
    return (ib - ia + 3) % 3 === 1 ? c : `−${c}`;
  };
  const P: Record<string, V2> = { i: pol(1.5, PI / 2, [-3.2, -0.3]), j: pol(1.5, -PI / 6, [-3.2, -0.3]), k: pol(1.5, (7 * PI) / 6, [-3.2, -0.3]) };
  probes.push(defineProbe<I, number>({
    id: 'rigid.quaternion/unit-product', concept: 'rigid.quaternion', pattern: 'pick-picture', prompt: 'Which unit is this product?', difficulty: 2,
    generate: (r) => {
      const [a, b] = r.pick<[U, U]>([['i', 'j'], ['j', 'k'], ['k', 'i'], ['j', 'i'], ['k', 'j'], ['i', 'k'], ['j', 'j'], ['k', 'k']]);
      const right = prod(a, b), neg = right.startsWith('−') ? right.slice(1) : `−${right}`;
      const rest = r.shuffle(['1', '−1', 'i', '−i', 'j', '−j', 'k', '−k'].filter((s) => s !== right && s !== neg)).slice(0, 2);
      const { options, answer } = shuffled(r, right, [neg, ...rest]);
      return { a, b, opts: options, answer };
    },
    scene: ({ a, b }) => scene2([-6.4, -2.9, 6.4, 2.9],
      ...curl([-3.2, -0.3], 1.5, PI / 2 - 0.35, -PI / 6 + 0.35, 'fixed'), ...curl([-3.2, -0.3], 1.5, -PI / 6 - 0.35, -PI / 2 - PI / 3 + 0.35, 'fixed'),
      ...curl([-3.2, -0.3], 1.5, (7 * PI) / 6 - 0.35, PI / 2 + 0.35, 'fixed'),
      ...CYC.map((u) => txt(P[u]!, u, 'given', 26)), txt([-3.2, -2.6], 'i → j → k → i', 'fixed', 13),
      txt([3.0, 1.6], 'i² = j² = k² = −1', 'given', 18), txt([3.0, 0.9], 'ijk = −1', 'given', 18), txt([3.0, -0.6], `${a} · ${b} = ?`, 'accent', 32)),
    widget: ({ opts }) => ({ k: 'choice', options: opts.map((o) => card2([-1.6, -0.9, 1.6, 0.9], txt([0, 0], o, 'given', 34))) }),
    truth: ({ answer }) => answer,
    reveal: ({ a, b }) => [truthText([3.0, -1.7], `${a} · ${b} = ${prod(a, b)}`, 26)],
    hints: ({ a, b }) => {
      if (a === b) return [[ring(P[a]!, 0.45)], [note([3.0, -1.7], 'a unit squared', 16)], [box([3.0, 1.6], 3.6, 0.6)], [note([3.0, -2.4], `${a}² is listed`, 16)]];
      const c = CYC[3 - CYC.indexOf(a) - CYC.indexOf(b)]!;
      return [
        [ring(P[a]!, 0.45), ring(P[b]!, 0.45)],
        [note([-3.2, 2.2], `${a} to ${b}: which way?`, 15)],
        [note([-3.2, -2.0], 'with arrow: +, against: −', 13)],
        [ring(P[c]!, 0.45), note([3.0, -1.7], `leftover: ${c}`, 16)],
      ];
    },
    misconceptions: [{ test: (p, { a, b, opts }) => { const r0 = prod(a, b); return opts[p] === (r0.startsWith('−') ? r0.slice(1) : `−${r0}`); }, hint: () => [note([3.0, -2.4], 'check arrow way', 15)] }],
  }));
}
{
  type I = { q: number[] };
  const BASE = [[1, 1, 1, 1], [1, 2, 2, 4], [2, 2, 2, 2], [1, 1, 3, 5], [2, 3, 6, 0], [1, 2, 2, 0], [3, 4, 0, 0], [2, 2, 4, 5]];
  const H = 0.5, X = (k: number) => 1.2 + k * 1.6;
  probes.push(defineProbe<I, number>({
    id: 'rigid.quaternion/length', concept: 'rigid.quaternion', pattern: 'set-value', prompt: 'Set the length of this quaternion.', difficulty: 2,
    generate: (r) => ({ q: r.shuffle([...r.pick(BASE)]).map((x) => (r() < 0.3 ? -x : x)) }),
    scene: ({ q }) => scene2([-1.5, -3.4, 13.5, 3.4],
      seg([0, 0], [6.6, 0], 'fixed', 1.4),
      ...q.flatMap((v, k): El2[] => [{ k: 'bar', x: X(k), h: v * H, w: 0.9, role: 'given' }, txt([X(k), v >= 0 ? -0.35 : 0.35], `q${'₀₁₂₃'[k]}`, 'fixed', 14), txt([X(k), v * H + (v >= 0 ? 0.35 : -0.35)], n(v), 'given', 16)]),
      txt([10.2, 1.2], `q = ${qStr(q)}`, 'given', 22), txt([10.2, 0.1], '|q| = ?', 'accent', 26)),
    widget: () => ({ k: 'value', min: 0, max: 10, step: 1, start: 0, display: 'slider' }),
    truth: ({ q }) => Math.round(Math.hypot(...q)),
    reveal: ({ q }) => [truthText([10.2, -1.2], `√${q.reduce((s, x) => s + x * x, 0)} = ${Math.round(Math.hypot(...q))}`, 24)],
    hints: ({ q }) => [
      [box([3.3, 0], 6.6, 4.4)],
      [note([10.2, -1.1], 'square, add, root', 16)],
      [note([10.2, -1.8], q.map((x) => `${x * x}`).join(' + '), 16)],
      [note([10.2, -2.5], `sum = ${q.reduce((s, x) => s + x * x, 0)}`, 16)],
    ],
    misconceptions: [
      { test: (p, { q }) => p === q.reduce((s, x) => s + Math.abs(x), 0) && p !== Math.round(Math.hypot(...q)), hint: () => [note([10.2, 2.4], 'not a plain sum', 15)] },
      { test: (p, { q }) => p === q.reduce((s, x) => s + x * x, 0) && p !== 1, hint: () => [note([10.2, 2.4], 'take the root', 15)] },
    ],
  }));
}
{
  // q is a full quaternion drawn as four bars. The conjugate keeps q₀ and flips all three imaginary parts;
  // the inverse is the conjugate divided by |q|² (not |q|). Cards are bar charts of the candidates.
  type I = { q: number[]; mode: 'conj' | 'inv'; opts: number[][]; answer: number };
  const BASE = [[1, 1, 1, 1], [1, 2, 2, 4], [2, 2, 2, 2], [1, 1, 3, 5], [2, 2, 4, 5], [2, 4, 5, 6]];
  const H = 0.4, X = (k: number) => 1.2 + k * 1.5;
  const sq = (q: readonly number[]) => q.reduce((s, x) => s + x * x, 0);
  const conjOf = (q: readonly number[]) => q.map((x, k) => (k ? -x : x));
  // a candidate is [divisor, ...4 numerators]
  const lab = (v: number, d: number) => (d === 1 ? n(v) : `${n(v)}/${d}`);
  const bars = (o: number[]): Scene2 => {
    const [d, ...v] = o, m = Math.max(...v.map(Math.abs));
    return card2([-1.7, -1.25, 1.7, 1.25], seg([-1.5, 0], [1.5, 0], 'fixed', 1.2),
      ...v.flatMap((x, k): El2[] => { const cx = -1.1 + k * 0.73, h = (x / m) * 0.7;
        return [{ k: 'bar', x: cx, h, w: 0.42, role: 'accent' }, txt([cx, h + (x >= 0 ? 0.25 : -0.25)], lab(x, d!), 'given', 11)]; }));
  };
  probes.push(defineProbe<I, number>({
    id: 'rigid.quaternion/conj-inverse', concept: 'rigid.quaternion', pattern: 'pick-picture', prompt: 'Pick the asked partner of q.', difficulty: 3,
    generate: (r) => {
      const q = r.shuffle([...r.pick(BASE)]).map((x) => (r() < 0.35 ? -x : x)), mode = r.pick(['conj', 'inv'] as const), s2 = sq(q), L = Math.round(Math.sqrt(s2));
      const c = conjOf(q), only1 = q.map((x, k) => (k === 1 ? -x : x)), neg = q.map((x) => -x);
      const right = mode === 'conj' ? [1, ...c] : [s2, ...c];
      const wrong = mode === 'conj' ? [[1, ...neg], [1, ...only1], [1, ...q]] : [[L, ...c], [s2, ...neg], [s2, ...q]];
      const { options, answer } = shuffled(r, right, wrong);
      return { q, mode, opts: options, answer };
    },
    scene: ({ q, mode }) => scene2([-1.5, -3.4, 13.5, 3.4],
      seg([0, 0], [6.2, 0], 'fixed', 1.4),
      ...q.flatMap((v, k): El2[] => [{ k: 'bar', x: X(k), h: v * H, w: 0.9, role: 'given' }, txt([X(k), v >= 0 ? -0.35 : 0.35], `q${'₀₁₂₃'[k]}`, 'fixed', 14), txt([X(k), v * H + (v >= 0 ? 0.35 : -0.35)], n(v), 'given', 16)]),
      txt([10.2, 1.4], `q = ${qStr(q)}`, 'given', 20), txt([10.2, 0.2], mode === 'conj' ? 'q* = ?' : 'q⁻¹ = ?', 'accent', 26)),
    widget: ({ opts }) => ({ k: 'choice', options: opts.map(bars) }),
    truth: ({ answer }) => answer,
    reveal: (i) => [truthText([10.2, -1.0], i.mode === 'conj' ? `q* = ${qStr(conjOf(i.q))}` : `q⁻¹ = q*/${sq(i.q)}`, 20),
      ...[1, 2, 3].map((k): El2 => ({ k: 'bar', x: X(k), h: -i.q[k]! * H, w: 0.5, role: 'truth', opacity: 0.6 }))],
    hints: (i) => [
      [ring([X(0), i.q[0]! * H / 2], 0.6), note([10.2, 2.7], 'q₀: scalar stays', 14)],
      [box([X(2), 0], 4.0, 5.4), note([10.2, 2.1], 'all three flip', 14)],
      [note([10.2, -1.0], i.mode === 'conj' ? 'q* = (q₀, −q₁, −q₂, −q₃)' : `|q|² = ${sq(i.q)}`, 16)],
      [i.mode === 'conj' ? { k: 'bar', x: X(1), h: -i.q[1]! * H, w: 0.5, role: 'hint', opacity: 0.7 } : note([10.2, -1.7], 'each bar ÷ |q|²', 15),
        i.mode === 'conj' ? note([10.2, -1.7], 'q₁ flipped: like this', 14) : note([10.2, -2.4], 'q⁻¹ = q* / |q|²', 15)],
    ],
    misconceptions: [
      { test: (p, i) => i.opts[p]!.slice(1).every((x, k) => x === -i.q[k]!), hint: () => [note([10.2, -3.0], 'keep the scalar part', 14)] },
      { test: (p, i) => i.mode === 'conj' && i.opts[p]![4] === i.q[3], hint: () => [note([10.2, -3.0], 'flip all three parts', 14)] },
      { test: (p, i) => i.mode === 'inv' && i.opts[p]![0] !== sq(i.q), hint: () => [note([10.2, -3.0], 'divide by |q|², squared', 14)] },
      { test: (p, i) => i.mode === 'inv' && i.opts[p]!.slice(1).every((x, k) => x === i.q[k]!), hint: () => [note([10.2, -3.0], 'flip the vector part', 14)] },
    ],
  }));
}

// ═════════════ rigid.quaternion-product ═════════════
type QP = { q0: number; qv: V3; p0: number; pv: V3 };
function genQP(r: Rng): QP {
  const [a, b] = r.shuffle([...AXES]).slice(0, 2) as [Ax, Ax];
  return { q0: r.pick([0, 1, 1]), qv: sc3(E[a], r.pick([1, -1])), p0: r.pick([0, 1, 1]), pv: sc3(E[b], r.pick([1, 1, -1])) };
}
/** For swap-order: a quarter of the seeds have v ∥ u, where the cross term vanishes and qp = pq. */
function genQP2(r: Rng): QP {
  const g = genQP(r);
  return r() < 0.25 ? { ...g, pv: sc3(g.qv, r.pick([1.5, -1])) } : g;
}
/** Dashed drop from a 3D point to the floor and its foot: makes the height and the floor position readable. */
const drop3 = (p: V3, role: Role = 'fixed'): El3[] => Math.abs(p[2]) < 0.03 ? [] : [seg3(p, [p[0], p[1], 0], role, true, 1.5), pt3([p[0], p[1], 0], role, undefined, 0.04)];
const vecPart = ({ q0, qv, p0, pv }: QP, sw = false): V3 => sw ? add3(add3(sc3(qv, p0), sc3(pv, q0)), cross(pv, qv)) : add3(add3(sc3(pv, q0), sc3(qv, p0)), cross(qv, pv));
{
  const V = cam({ distance: 6.4, target: [0, 0, 0.2] });
  probes.push(defineProbe<QP, V3>({
    id: 'rigid.quaternion-product/vector-part', concept: 'rigid.quaternion-product', pattern: 'place-point', prompt: 'Place the vector part of q·p.', difficulty: 4,
    generate: genQP,
    scene: (i) => scene3([floor3(3), ...axes3(I3, 1.6, 'fixed', ['x', 'y', 'z'], O3, 1.4), ar3(O3, i.qv, 'given', 'u', 4), ar3(O3, i.pv, 'accent', 'v', 4),
      tagR(V, 0, `q = (${i.q0}, u)`), tagR(V, 1, `p = (${i.p0}, v)`, 'accent'), tagR(V, 2, 'q₀v + p₀u + u×v')], V),
    widget: () => ({ k: 'point3', start: [-1.3, 1.4, 1.6], snap: 0.05 }),
    live: (_i, p) => drop3(p, 'pred'),
    truth: (i) => vecPart(i),
    reveal: (i) => {
      const a = sc3(i.pv, i.q0), b = add3(a, sc3(i.qv, i.p0)), c = vecPart(i);
      return [ar3(O3, c, 'truth', 'vec(qp)', 4), ...drop3(c, 'truth'),
        norm(a) > 0.01 && ar3(O3, a, 'truth', 'q₀v', 2), norm(sub(b, a)) > 0.01 && ar3(a, b, 'truth', 'p₀u', 2), norm(sub(c, b)) > 0.01 && ar3(b, c, 'truth', 'u×v', 2)]
        .filter(Boolean) as El3[];
    },
    hints: (i) => {
      const lin = add3(sc3(i.pv, i.q0), sc3(i.qv, i.p0)), cr = cross(i.qv, i.pv);
      return [
        [tagL(V, 0, 'three pieces, add')],
        [ar3(O3, P3(cr), 'hint', 'u×v', 3)],
        [norm(lin) > 0.01 ? ar3(O3, lin, 'hint', 'q₀v + p₀u', 3) : pt3(O3, 'hint', 'q₀v + p₀u = 0'), tagL(V, 1, 'scaled copies')],
        [seg3(P3(cr), add3(cr, lin), 'hint', true), tagL(V, 2, 'tip to tail')],
      ];
    },
    misconceptions: [
      { test: (p, i) => norm(sub(p, add3(sc3(i.pv, i.q0), sc3(i.qv, i.p0)))) < 0.2, hint: () => [tagL(V, 3, 'add u × v')] },
      { test: (p, i) => norm(sub(p, vecPart(i, true))) < 0.2, hint: () => [tagL(V, 3, 'u × v, not v × u')] },
    ],
  }));
}
{
  const V = cam({ distance: 6.4, target: [0, 0, 0.2] });
  probes.push(defineProbe<QP, V3>({
    id: 'rigid.quaternion-product/swap-order', concept: 'rigid.quaternion-product', pattern: 'place-point', prompt: 'Now place the vector part of p·q.', difficulty: 4,
    generate: genQP2,
    scene: (i) => scene3([floor3(3), ...axes3(I3, 1.6, 'fixed', ['x', 'y', 'z'], O3, 1.4), ar3(O3, i.qv, 'given', 'u', 4), ar3(O3, i.pv, 'accent', 'v', 4),
      ar3(O3, vecPart(i), 'fixed', 'vec(qp)', 3),
      tagR(V, 0, `q = (${i.q0}, u)`), tagR(V, 1, `p = (${i.p0}, v)`, 'accent'), tagR(V, 2, 'grey: vec(qp)')], V),
    widget: () => ({ k: 'point3', start: [-1.3, 1.4, 1.6], snap: 0.05 }),
    live: (_i, p) => drop3(p, 'pred'),
    truth: (i) => vecPart(i, true),
    reveal: (i) => { const c = vecPart(i, true), par = norm(cross(i.qv, i.pv)) < 1e-9;
      return [ar3(O3, c, 'truth', 'vec(pq)', 4), ...drop3(c, 'truth'), par ? tagR(V, 3, 'u ∥ v: qp = pq', 'truth') : tagR(V, 3, 'only u×v flips', 'truth')]; },
    hints: (i) => {
      const lin = add3(sc3(i.pv, i.q0), sc3(i.qv, i.p0)), cr = cross(i.pv, i.qv);
      return [
        [tagL(V, 0, 'one piece changes')],
        [tagL(V, 1, 'u×v becomes v×u')],
        [norm(cr) > 0.01 ? ar3(O3, P3(cr), 'hint', 'v×u', 3) : pt3(O3, 'hint', 'v×u = 0', 0.08)],
        [norm(lin) > 0.01 ? ar3(O3, lin, 'hint', 'same part', 3) : pt3(O3, 'hint', 'same part: 0'), tagL(V, 2, 'this part stays')],
      ];
    },
    misconceptions: [{ test: (p, i) => norm(cross(i.qv, i.pv)) > 1e-9 && norm(sub(p, vecPart(i))) < 0.2, hint: () => [tagL(V, 3, 'order matters here')] }],
  }));
}
{
  type I = { phi: number; L: number; a0: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.2], pitch: 1.15 });
  const val = ({ phi, L }: I) => -2 * L * Math.cos(phi * DEG);
  const uv = (i: I) => ({ u: [Math.cos(i.a0 * DEG), Math.sin(i.a0 * DEG), 0] as V3, w: [Math.cos((i.a0 + i.phi) * DEG), Math.sin((i.a0 + i.phi) * DEG), 0] as V3 });
  probes.push(defineProbe<I, number>({
    id: 'rigid.quaternion-product/scalar-part', concept: 'rigid.quaternion-product', pattern: 'set-value', prompt: 'Set the scalar part of q·p.', difficulty: 3,
    generate: (r) => ({ phi: r.pick([0, 60, 90, 120, 180, 60, 120]), L: r.pick([1, 1.5]), a0: r.pick([0, 30, 60, -30]) }),
    scene: (i) => { const u: V3 = [Math.cos(i.a0 * DEG), Math.sin(i.a0 * DEG), 0], w: V3 = [Math.cos((i.a0 + i.phi) * DEG), Math.sin((i.a0 + i.phi) * DEG), 0];
      return scene3([floor3(3), ar3(O3, sc3(u, 2), 'given', 'u', 4), ar3(O3, sc3(w, i.L), 'accent', 'v', 4),
        ...(i.phi > 0 && i.phi < 180 ? [path3(turnPath([0, 0, 1], sc3(u, 0.6), i.phi * DEG, 20), 'fixed'), t3(sc3(normalize(add(u, w)), 0.85), `${i.phi}°`, 'fixed')] : []),
        tagR(V, 0, 'q = (0, u), p = (0, v)'), tagR(V, 1, `|u| = 2, |v| = ${n(i.L)}`), tagR(V, 2, 'scalar of qp = ?', 'accent')], V); },
    widget: () => ({ k: 'value', min: -4, max: 4, step: 0.5, start: 4, display: 'slider' }),
    truth: (i) => rnd(val(i), 3),
    reveal: (i) => { const { u, w } = uv(i), sh = i.L * Math.cos(i.phi * DEG), foot = sc3(u, sh);
      return [tagR(V, 3, `−(2)(${n(rnd(sh))}) = ${n(rnd(val(i), 2))}`, 'truth'), seg3(O3, foot, 'truth', false, 5), seg3(sc3(w, i.L), foot, 'truth', true, 1.5)]; },
    hints: (i) => { const { u, w } = uv(i), sh = i.L * Math.cos(i.phi * DEG), foot = sc3(u, sh);
      return [
        [tagL(V, 0, 'q₀p₀ − u·v'), tagL(V, 1, 'q₀ = p₀ = 0')],
        [tagL(V, 2, i.phi < 90 ? 'acute: dot > 0' : i.phi > 90 ? 'obtuse: dot < 0' : 'right angle: dot?')],
        // u·v = |u| × (shadow of v on u's line)
        [{ k: 'axis3', point: O3, dir: u, length: 5, role: 'hint' }, seg3(sc3(w, i.L), foot, 'hint', true, 2), seg3(O3, foot, 'hint', false, 5), tagL(V, 3, 'shadow of v')],
        [pt3(foot, 'hint', `L cos φ = ${n(rnd(sh))}`, 0.06), tagL(V, 4, 'u·v = |u| × shadow')],
      ]; },
    misconceptions: [
      { test: (p, i) => Math.abs(val(i)) > 0.01 && Math.abs(p + val(i)) < 0.01, hint: () => [tagL(V, 5, 'minus the dot')] },
      { test: (p, i) => Math.abs(Math.abs(p) - 2 * i.L) < 0.01 && Math.abs(Math.abs(val(i)) - 2 * i.L) > 0.1, hint: () => [tagL(V, 5, 'only the shadow counts')] },
    ],
  }));
}

// ═════════════ rigid.unit-quaternion ═════════════
{
  type I = { th: number; ax: Ax };
  const C: V2 = [3.2, 0], K = 2;
  probes.push(defineProbe<I, V2>({
    id: 'rigid.unit-quaternion/half-angle-point', concept: 'rigid.unit-quaternion', pattern: 'place-point', prompt: 'Place this turn’s unit quaternion.', difficulty: 3,
    generate: (r) => ({ th: r.pick([60, 90, 120, 180, 240, 300, -90, -120]), ax: r.pick(AXES) }),
    scene: ({ th, ax }) => scene2([-6.0, -2.9, 6.6, 2.9], ...slice2(C, K, `q${'₁₂₃'[AXES.indexOf(ax)]}`),
      circ([-3.6, 0.2], 1.1, 'fixed', true), pt([-3.6, 0.2], 'given', undefined, 4), ...curl([-3.6, 0.2], 1.1, 0, th * DEG, 'accent'),
      txt([-3.6, 1.85], `${n(th)}° about ${ax}`, 'given', 18), txt([-3.6, -1.55], 'other parts: 0', 'fixed', 13), txt([-3.6, -2.25], 'Q = ?', 'accent', 22)),
    widget: () => ({ k: 'point', start: C, snap: 0.05 }),
    truth: ({ th }) => pol(K, (th * DEG) / 2, C),
    reveal: ({ th }) => [truthPoint(pol(K, (th * DEG) / 2, C), 'Q'), ...curl(C, 0.6, 0, (th * DEG) / 2, 'truth')],
    hints: ({ th }) => [
      [{ k: 'circle', c: C, r: K, role: 'hint' }],
      [note([0.0, 2.5], 'Q = (cos θ/2, ω sin θ/2)', 14)],
      [{ k: 'arc', c: C, r: 0.8, a0: Math.floor((th * DEG) / 2 / (PI / 2)) * (PI / 2), a1: Math.floor((th * DEG) / 2 / (PI / 2)) * (PI / 2) + PI / 2, role: 'hint', wedge: true }],
      [mark([C[0] + K * Math.cos((th * DEG) / 2), C[1]], `q₀ = ${n(rnd(Math.cos((th * DEG) / 2)))}`)],
    ],
    misconceptions: [{ test: (p, { th }) => Math.hypot(p[0] - pol(K, th * DEG, C)[0], p[1] - pol(K, th * DEG, C)[1]) < 0.2, hint: () => [note([0.0, -2.6], 'half the angle', 15)] }],
  }));
}
{
  type I = { R: M; Q: number[] };
  const V = cam({ distance: 5.2, target: [0, 0, 0.3] });
  probes.push(defineProbe<I, Mat>({
    id: 'rigid.unit-quaternion/frame-from-q', concept: 'rigid.unit-quaternion', pattern: 'place-frame', prompt: 'Turn the frame this quaternion describes.', difficulty: 4,
    generate: (r) => {
      if (r() < 0.5) { const ax = r.pick(AXES), d = r.pick([90, -90, 180, 120, 60]); return { R: rAx(ax, d), Q: qPos(qFromAxisAngle(E[ax], d * DEG)) }; }
      const t = r.pick(TWO_TURNS);
      return { R: twoR(t), Q: qPos(qmul(qFromAxisAngle(E[t.a], t.al * DEG), qFromAxisAngle(E[t.b], t.be * DEG))) };
    },
    scene: ({ Q }) => scene3([floor3(3), ...axes3(I3, 1.55, 'fixed', ['x', 'y', 'z'], O3, 1.6), tagR(V, 0, `Q = ${qStr(Q)}`, 'accent'), tagR(V, 1, '(q₀, q₁, q₂, q₃)')], V),
    widget: () => ({ k: 'frame3', start: homog(I3, O3) }),
    truth: ({ R }) => homog(R, O3),
    reveal: ({ R }) => [fr3(R, 'truth', 'R', 1.1)],
    hints: ({ Q }) => {
      const th = 2 * Math.acos(Math.min(1, Q[0]!)), w = normalize(Q.slice(1));
      return [
        [tagL(V, 0, 'q₀ = cos(θ/2)')],
        [line3(w, 'hint', 3.4), tagL(V, 1, 'axis ∥ (q₁, q₂, q₃)')],
        [tagL(V, 2, `θ/2 = ${n(Math.round(th / 2 / DEG))}°`)],
        [...curl3(w, 1.3, 0.3, 'hint'), tagL(V, 3, 'right-hand sense')],
      ];
    },
    misconceptions: [{
      test: (p, { Q }) => { const th = 2 * Math.acos(Math.min(1, Q[0]!)), w = normalize(Q.slice(1)); return isFrameClose(p, expSO3(w, th / 2)) && th > 0.6; },
      hint: () => [tagL(V, 4, 'Q holds θ/2')],
    }],
  }));
}
{
  type I = { part: 'q0' | 'qz' };
  const N = 33, K = 2, S = PI / 2;
  const f = (part: I['part'], x: number) => K * (part === 'q0' ? Math.cos((x * S) / 2) : Math.sin((x * S) / 2));
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.unit-quaternion/sketch-q0', concept: 'rigid.unit-quaternion', pattern: 'sketch-curve', prompt: 'Sketch this entry as θ runs to 4π.', difficulty: 3,
    generate: (r) => ({ part: r.pick(['q0', 'q0', 'qz'] as const) }),
    scene: ({ part }) => scene2([-1.0, -3.0, 13.4, 3.0],
      seg([0, 0], [8.4, 0], 'fixed', 1.4), seg([0, -2.6], [0, 2.7], 'fixed', 1.4), txt([8.75, 0], 'θ', 'fixed', 15),
      ...[2, 4, 6, 8].flatMap((k): El2[] => [seg([k, -0.08], [k, 0.08], 'fixed', 1.2), txt([k, -0.35], ['π', '2π', '3π', '4π'][k / 2 - 1]!, 'fixed', 12)]),
      seg([-0.08, K], [0.08, K], 'fixed', 1.2), txt([-0.4, K], '1', 'fixed', 12), seg([-0.08, -K], [0.08, -K], 'fixed', 1.2), txt([-0.45, -K], '−1', 'fixed', 12),
      txt([0.6, 2.75], part === 'q0' ? 'q₀' : 'q₃', 'accent', 18),
      txt([11.0, 1.6], 'turn θ about z', 'given', 18), txt([11.0, 0.7], 'Q = (q₀, 0, 0, q₃)', 'given', 15), txt([11.0, -0.4], part === 'q0' ? 'q₀(θ) = ?' : 'q₃(θ) = ?', 'accent', 22)),
    widget: () => ({ k: 'sketch', from: 0, to: 8, samples: N, yMin: -2.6, yMax: 2.6 }),
    truth: ({ part }) => samples(0, 8, N, (x) => f(part, x)),
    reveal: ({ part }) => [{ k: 'curve', f: (x) => f(part, x), from: 0, to: 8, role: 'truth', width: 3 }, truthText([11.0, -1.5], part === 'q0' ? 'cos(θ/2)' : 'sin(θ/2)', 22)],
    hints: ({ part }) => [
      [mark([0, f(part, 0)], part === 'q0' ? 'θ = 0: Q = 1' : 'θ = 0: q₃ = 0')],
      [note([11.0, -1.5], 'half-angle: slower', 15)],
      [seg([0, K], [8, K], 'hint', 2, true), seg([0, -K], [8, -K], 'hint', 2, true)],
      [mark([4, f(part, 4)], `θ = 2π: ${part === 'q0' ? '−1' : '0'}`)],
    ],
    misconceptions: [{ test: (p, { part }) => rms(p, samples(0, 8, N, (x) => K * (part === 'q0' ? Math.cos(x * S) : Math.sin(x * S)))) < 0.6, hint: () => [note([11.0, -2.3], 'θ/2, not θ', 15)] }],
  }));
}
{
  // Unit quaternions form a group: products and conjugates of unit ones stay unit; sums and multiples do not.
  type Op = { lab: string; f: (q: Quat, p: Quat) => Quat; prod: boolean };
  type I = { a: number; b: number; ops: number[] };
  const C: V2 = [3.1, 0], K = 2.5;
  const qmap = (q: Quat, f: (x: number, k: number) => number): Quat => [f(q[0], 0), f(q[1], 1), f(q[2], 2), f(q[3], 3)];
  const OPS: Op[] = [
    { lab: 'Q · P', f: (q, p) => qmul(q, p), prod: true }, { lab: 'P · Q', f: (q, p) => qmul(p, q), prod: true }, { lab: 'Q*', f: (q) => qconj(q), prod: true },
    { lab: 'Q · Q', f: (q) => qmul(q, q), prod: true }, { lab: 'Q* · P', f: (q, p) => qmul(qconj(q), p), prod: true }, { lab: '−Q', f: (q) => qmap(q, (x) => -x), prod: true },
    { lab: 'Q + P', f: (q, p) => qmap(q, (x, k) => x + p[k]!), prod: false }, { lab: '½Q', f: (q) => qmap(q, (x) => x / 2), prod: false },
    { lab: 'Q − P', f: (q, p) => qmap(q, (x, k) => x - p[k]!), prod: false }, { lab: '½(Q + P)', f: (q, p) => qmap(q, (x, k) => (x + p[k]!) / 2), prod: false },
  ];
  const Qz = (d: number): Quat => qFromAxisAngle([0, 0, 1], d * DEG);
  const val = (i: I, k: number) => OPS[k]!.f(Qz(i.a), Qz(i.b));
  const isUnit = (q: Quat) => Math.abs(Math.hypot(...q) - 1) < 0.02;
  const at = (q: Quat): V2 => [C[0] + K * q[0], C[1] + K * q[3]];
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.unit-quaternion/group', concept: 'rigid.unit-quaternion', pattern: 'pick-picture', prompt: 'Pick every result that is a unit quaternion.', difficulty: 3,
    generate: (r) => {
      for (;;) {
        const a = r.pick([60, 90, 120, 180, -90, -120]), b = r.pick([60, 90, 150, -60, -90, -150]);
        if (a === b) continue;
        const i = { a, b, ops: r.shuffle(OPS.map((_, k) => k)).slice(0, 5) };
        const unit = i.ops.map((k) => isUnit(val(i, k)));
        if (i.ops.some((k, j) => !OPS[k]!.prod && unit[j])) continue;       // no sum that happens to land on the circle
        if (i.ops.every((k) => Math.hypot(...val(i, k)) <= 1.2) && unit.some(Boolean) && unit.some((u) => !u)) return i;
      }
    },
    scene: (i) => scene2([-5.0, -3.2, 6.6, 3.2], ...slice2(C, K, 'q₃'),
      pt(at(Qz(i.a)), 'given', 'Q', 7), pt(at(Qz(i.b)), 'accent', 'P', 7),
      txt([-2.5, 1.9], 'Q, P: unit', 'given', 18), txt([-2.5, 1.1], `Q: ${n(i.a)}° about z`, 'given', 14), txt([-2.5, 0.5], `P: ${n(i.b)}° about z`, 'accent', 14),
      txt([-2.5, -0.4], '‖·‖ = 1 ?', 'accent', 20)),
    widget: ({ ops }) => ({ k: 'pick', options: ops.map((k) => card2([-1.6, -0.9, 1.6, 0.9], txt([0, 0], OPS[k]!.lab, 'given', 26))) }),
    truth: (i) => i.ops.map((k, j) => (isUnit(val(i, k)) ? j : -1)).filter((j) => j >= 0),
    reveal: (i) => i.ops.map((k) => ({ k: 'point', at: at(val(i, k)), role: 'truth', size: 6, label: OPS[k]!.lab }) as El2),
    hints: (i) => {
      const s = val(i, 9);
      return [
        [{ k: 'circle', c: C, r: K, role: 'hint' }, note([-2.5, -1.1], 'circle: length 1', 14)],
        [note([-2.5, -1.7], '‖Q·P‖ = ‖Q‖ ‖P‖', 14)],
        [note([-2.5, -2.3], '‖Q*‖ = ‖Q‖', 14)],
        [mark(at(s), '½(Q + P)'), seg(at(Qz(i.a)), at(Qz(i.b)), 'hint', 1.5, true)],
      ];
    },
    misconceptions: [
      { test: (p, i) => p.some((j) => !OPS[i.ops[j]!]!.prod), hint: () => [note([-2.5, 2.75], 'sums change the length', 14)] },
      { test: (p, i) => i.ops.some((k, j) => OPS[k]!.prod && !p.includes(j)), hint: () => [note([-2.5, 2.75], 'products keep length 1', 14)] },
    ],
  }));
}

// ═════════════ rigid.quaternion-compose ═════════════
{
  type I = { a1: Ax; d1: number; a2: Ax; d2: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.35] });
  const Q = (ax: Ax, d: number) => qStr(qFromAxisAngle(E[ax], d * DEG));
  probes.push(defineProbe<I, Mat>({
    id: 'rigid.quaternion-compose/chain-frame', concept: 'rigid.quaternion-compose', pattern: 'place-frame', prompt: 'Turn the frame to C, seen from A.', difficulty: 4,
    generate: (r) => { const [a1, a2] = r.shuffle([...AXES]).slice(0, 2) as [Ax, Ax]; return { a1, d1: r.pick([90, -90]), a2, d2: r.pick([90, -90]) }; },
    scene: (i) => { const Rab = rAx(i.a1, i.d1); return scene3([floor3(3), ...axes3(I3, 1.6, 'fixed', ['x_a', 'y_a', 'z_a'], O3, 1.5), ...axes3(Rab, 1.05, 'given', ['x_b', 'y_b', 'z_b'], O3, 2.5),
      tagR(V, 0, `Q_ab = ${Q(i.a1, i.d1)}`), tagR(V, 1, `Q_bc = ${Q(i.a2, i.d2)}`, 'accent'), tagR(V, 2, 'Q_ac = Q_ab Q_bc')], V); },
    widget: () => ({ k: 'frame3', start: homog(I3, O3) }),
    truth: (i) => homog(mul(rAx(i.a1, i.d1), rAx(i.a2, i.d2)), O3),
    reveal: (i) => { const q = qmul(qFromAxisAngle(E[i.a1], i.d1 * DEG), qFromAxisAngle(E[i.a2], i.d2 * DEG));
      return [fr3(mul(rAx(i.a1, i.d1), rAx(i.a2, i.d2)), 'truth', 'C', 1.15), tagR(V, 3, `Q_ac = ${qStr(q)}`, 'truth'), line3(q.slice(1), 'truth', 3.6)]; },
    hints: (i) => { const Rab = rAx(i.a1, i.d1), w = rot3(Rab, E[i.a2]); return [
      [tagL(V, 0, 'Q_bc: in b')],
      [tagL(V, 1, `Q_bc: ${n(i.d2)}° about ${i.a2}`)],
      [line3(w, 'hint', 3.4), tagL(V, 2, `axis: ${i.a2}_b`)],
      [...curl3(w, 1.35, 0.3, 'hint', Math.sign(i.d2)), tagL(V, 3, 'turn b about it')],
    ]; },
    misconceptions: [{ test: (p, i) => isFrameClose(p, mul(rAx(i.a2, i.d2), rAx(i.a1, i.d1))), hint: () => [tagL(V, 4, 'b’s axis, not a’s')] }],
  }));
}
{
  // The product itself: the vector part of Q_ac = Q_ab · Q_bc, built from q₀v + p₀u + u × v, is the axis of the composed turn.
  type I = { a1: Ax; s1: number; a2: Ax; s2: number };
  const V = cam({ distance: 4.4, target: [0, 0, 0.25] });
  const H = Math.SQRT1_2;
  const qa = (i: I) => qFromAxisAngle(E[i.a1], i.s1 * 90 * DEG), qb = (i: I) => qFromAxisAngle(E[i.a2], i.s2 * 90 * DEG);
  const vecAc = (i: I): V3 => P3(qmul(qa(i), qb(i)).slice(1));
  const u = (i: I) => sc3(E[i.a1], i.s1 * H), v = (i: I) => sc3(E[i.a2], i.s2 * H);
  probes.push(defineProbe<I, V3>({
    id: 'rigid.quaternion-compose/product-axis', concept: 'rigid.quaternion-compose', pattern: 'place-point', prompt: 'Place the vector part of Q_ab Q_bc.', difficulty: 4,
    generate: (r) => { const [a1, a2] = r.shuffle([...AXES]).slice(0, 2) as [Ax, Ax]; return { a1, s1: r.sign(), a2, s2: r.sign() }; },
    scene: (i) => scene3([floor3(2.4), ...axes3(I3, 1.25, 'fixed', ['x', 'y', 'z'], O3, 1.3), ar3(O3, u(i), 'given', 'u', 4), ar3(O3, v(i), 'accent', 'v', 4),
      tagR(V, 0, `Q_ab = ${qStr(qa(i))}`), tagR(V, 1, `Q_bc = ${qStr(qb(i))}`, 'accent'), tagR(V, 2, 'Q_ab = (q₀, u)'), tagR(V, 3, 'Q_bc = (p₀, v)', 'accent')], V),
    widget: () => ({ k: 'point3', start: [-0.9, 0.9, 1.1], snap: 0.05 }),
    live: (_i, p) => drop3(p, 'pred'),
    truth: vecAc,
    tolerance: 0.15,
    reveal: (i) => { const w = vecAc(i), R = mul(rAx(i.a1, i.s1 * 90), rAx(i.a2, i.s2 * 90));
      return [ar3(O3, w, 'truth', 'vec(Q_ac)', 4), ...drop3(w, 'truth'), line3(w, 'truth', 3.2), ...axes3(R, 0.9, undefined, ['x_c', 'y_c', 'z_c'], O3, 2),
        tagR(V, 4, 'q₀ = 0.5: θ = 120°', 'truth')]; },
    hints: (i) => {
      const a = sc3(v(i), H), b = add3(a, sc3(u(i), H)), cr = P3(cross(u(i), v(i)));
      return [
        [tagL(V, 0, 'q₀v + p₀u + u×v')],
        [ar3(O3, a, 'hint', 'q₀v', 3), tagL(V, 1, `q₀ = p₀ = ${n(rnd(H))}`)],
        [ar3(a, b, 'hint', 'p₀u', 3), tagL(V, 2, 'tip to tail')],
        [ar3(O3, cr, 'hint', 'u×v', 2.5), tagL(V, 3, 'u × v: order counts')],
      ];
    },
    misconceptions: [
      { test: (p, i) => norm(sub(p, P3(qmul(qb(i), qa(i)).slice(1)))) < 0.15, hint: () => [tagL(V, 4, 'Q_ab first: u × v')] },
      { test: (p, i) => norm(sub(p, add3(sc3(v(i), H), sc3(u(i), H)))) < 0.15, hint: () => [tagL(V, 4, 'add the u × v piece')] },
    ],
  }));
}
{
  type I = { names: string[]; back: boolean; shown: number[]; turns: number[] };
  const tile = (x: string, y: string) => `Q_${x}${y}`;
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.quaternion-compose/order-chain', concept: 'rigid.quaternion-compose', pattern: 'order-steps', prompt: 'Order the tiles to build this quaternion.', difficulty: 2,
    generate: (r) => {
      const names = r() < 0.5 ? ['a', 'b', 'c', 'd'] : ['a', 'b', 'c', 'd', 'e'], back = r() < 0.4, m = names.length - 1;
      let shown = scramble(r, m);
      while (shown.every((k, j) => k === j)) shown = r.shuffle(shown);
      return { names, back, shown, turns: Array.from({ length: m }, () => r.pick([30, 45, 60, -30, -45])) };
    },
    scene: ({ names, back, turns }) => {
      const m = names.length - 1, X = (k: number) => 1 + (k * 10) / m, seq = back ? [...names].reverse() : names;
      const cum = (k: number) => turns.slice(0, k).reduce((s, t) => s + t, 0) * DEG;
      return scene2([-0.5, -2.8, 12.5, 2.8],
        ...names.flatMap((nm, k): El2[] => { const o: V2 = [X(k) + 0.2, -0.7], t = cum(k);
          return [arr(o, add2(o, pol(0.8, t)), 'x', undefined, 2), arr(o, add2(o, pol(0.8, t + PI / 2)), 'y', undefined, 2), txt([X(k) - 0.2, -1.45], `{${nm}}`, 'given', 18)]; }),
        ...names.slice(0, -1).map((_, k) => ({ k: 'arrow', from: [X(k) + 1.0, 0.65], to: [X(k + 1) - 0.3, 0.65], role: 'given', width: 1.8, label: tile(names[k]!, names[k + 1]!) }) as El2),
        ...turns.map((t, k) => txt([(X(k) + X(k + 1)) / 2 + 0.35, 0.2], sgnDeg(t), 'accent', 13)),
        txt([6, 2.0], `${tile(seq[0]!, seq[m]!)} = ? · ? ${m === 4 ? '· ? ' : ''}· ?`, 'accent', 26),
        txt([6, -2.1], 'tiles: left → right', 'fixed', 14));
    },
    widget: ({ names, back, shown }) => {
      const tiles = names.slice(0, -1).map((_, k) => (back ? tile(names[k + 1]!, names[k]!) : tile(names[k]!, names[k + 1]!)));
      return { k: 'order', tiles: shown.map((k) => tiles[k]!) };
    },
    truth: ({ names, back, shown }) => { const m = names.length - 1, want = back ? Array.from({ length: m }, (_, j) => m - 1 - j) : Array.from({ length: m }, (_, j) => j); return want.map((k) => shown.indexOf(k)); },
    reveal: ({ names, back }) => { const m = names.length - 1, seq = back ? [...names].reverse() : names;
      const ts = seq.slice(0, -1).map((x, k) => tile(x, seq[k + 1]!));
      return ts.map((t, k) => ({ k: 'text', at: [6 + (k - (m - 1) / 2) * 1.9, -1.5], text: k < m - 1 ? `${t} ·` : t, role: 'truth', size: 20 }) as El2); },
    hints: ({ names, back }) => { const seq = back ? [...names].reverse() : names; return [
      [box([6, 2.0], 7.4, 0.8)],
      [note([2.2, 1.35], 'inner letters match', 14)],
      [note([9.8, 1.35], `starts Q_${seq[0]}…`, 14)],
      [note([6, 1.3], `first: ${tile(seq[0]!, seq[1]!)}`, 15)],
    ]; },
    misconceptions: [{
      test: (p, { names, back, shown }) => { const m = names.length - 1, wrong = back ? Array.from({ length: m }, (_, j) => j) : Array.from({ length: m }, (_, j) => m - 1 - j); return wrong.every((k, j) => p[j] === shown.indexOf(k)); },
      hint: () => [note([6, -2.5], 'chain the letters', 14)],
    }],
  }));
}
{
  // Count the work of a product: quaternion · quaternion, matrix · matrix or matrix · vector, multiplications or additions.
  type Kind = 'quat' | 'mat' | 'matvec';
  type I = { kind: Kind; op: 'mult' | 'add' };
  const ENT: Record<Kind, number> = { quat: 4, mat: 9, matvec: 3 }, TERMS: Record<Kind, number> = { quat: 4, mat: 3, matvec: 3 };
  const val = ({ kind, op }: I) => ENT[kind] * (op === 'mult' ? TERMS[kind] : TERMS[kind] - 1);
  // matrix cells: x0 + 0.4 + j·0.7, row y 1.5 − i·0.6
  const cellA = (x: number, i: number, j: number): V2 => [x + 0.4 + j * 0.7, 1.5 - i * 0.6];
  const M = (x: number, role: Role, s: string, cols = 3): El2[] => [seg([x, 1.9], [x, -0.1], role, 2), seg([x + 0.7 * cols + 0.1, 1.9], [x + 0.7 * cols + 0.1, -0.1], role, 2),
    ...[0, 1, 2].flatMap((i) => Array.from({ length: cols }, (_, j) => txt(cellA(x, i, j), cols === 1 ? `${s}${i + 1}` : `${s}${i + 1}${j + 1}`, role, 12)))];
  const qCell = (k: number, p: boolean): V2 => [(p ? 5.6 : 0.8) + k * 0.9, 0.8];
  probes.push(defineProbe<I, number>({
    id: 'rigid.quaternion-compose/count-mults', concept: 'rigid.quaternion-compose', pattern: 'count', prompt: 'How many multiplications does this product need?', difficulty: 3,
    promptFor: (i) => (i.op === 'mult' ? 'How many multiplications does this product need?' : 'How many additions does this product need?'),
    generate: (r) => ({ kind: r.pick(['quat', 'mat', 'matvec'] as const), op: r.pick(['mult', 'mult', 'add'] as const) }),
    scene: ({ kind, op }) => {
      const ask = txt([5.5, -1.8], op === 'mult' ? 'multiplications = ?' : 'additions = ?', 'accent', 22);
      if (kind === 'quat') return scene2([-0.6, -2.9, 12.6, 2.9],
        ...[0, 1, 2, 3].flatMap((k): El2[] => [rect(0.4 + k * 0.9, 0.4, 1.2 + k * 0.9, 1.2, 'given'), txt(qCell(k, false), `q${'₀₁₂₃'[k]}`, 'given', 15),
          rect(5.2 + k * 0.9, 0.4, 6.0 + k * 0.9, 1.2, 'accent'), txt(qCell(k, true), `p${'₀₁₂₃'[k]}`, 'accent', 15)]),
        txt([4.6, 0.8], '·', 'given', 30), txt([10.2, 0.8], '= qp', 'given', 22), txt([5.5, -0.8], 'qp: 4 entries', 'fixed', 15), ask);
      if (kind === 'mat') return scene2([-0.6, -2.9, 12.6, 2.9], ...M(0.6, 'given', 'a'), txt([3.4, 0.9], '·', 'given', 30), ...M(4.0, 'accent', 'b'), txt([8.1, 0.9], '= AB', 'given', 22),
        txt([5.5, -0.8], 'AB: 3 × 3', 'fixed', 15), ask);
      return scene2([-0.6, -2.9, 12.6, 2.9], ...M(0.6, 'given', 'a'), txt([3.4, 0.9], '·', 'given', 30), ...M(4.0, 'accent', 'x', 1), txt([5.7, 0.9], '= Ax', 'given', 22),
        txt([5.5, -0.8], 'Ax: 3 entries', 'fixed', 15), ask);
    },
    widget: () => ({ k: 'count', max: 30, start: 0 }),
    truth: val,
    reveal: (i) => [truthText([10.6, -1.8], `${ENT[i.kind]} × ${i.op === 'mult' ? TERMS[i.kind] : TERMS[i.kind] - 1} = ${val(i)}`, 22)],
    hints: (i) => {
      const T = TERMS[i.kind];
      // one entry of the result: a row meets a column (or q₀ meets every p)
      const pairs: El2[] = i.kind === 'quat'
        ? [rect(0.35, 0.35, 1.25, 1.25, 'hint'), ...[0, 1, 2, 3].map((k): El2 => { const x1 = qCell(k, true)[0], h = 0.35 + 0.12 * k; return { k: 'param', f: (t) => [0.8 + (x1 - 0.8) * t, 1.25 + h * 4 * t * (1 - t)], from: 0, to: 1, role: 'hint', width: 1.6 }; })]
        : [rect(0.75, 1.25, 2.55, 1.75, 'hint'), rect(4.15, -0.05, 4.65, 1.75, 'hint'),
          ...[0, 1, 2].flatMap((k): El2[] => [note([cellA(0.6, 0, k)[0], 2.05], `${k + 1}`, 13), note([3.9, cellA(4.0, k, 0)[1]], `${k + 1}`, 13)])];
      return [
        [box([5.5, -0.8], 2.8, 0.7)],
        [...pairs, note([10.6, -0.6], i.kind === 'quat' ? 'q₀ meets every pⱼ' : 'row meets column', 14)],
        [note([10.6, 2.2], `one entry: ${T} products`, 14)],
        [note([10.6, 1.6], i.op === 'mult' ? `${ENT[i.kind]} entries` : `${T} terms: ${T - 1} additions`, 15)],
      ];
    },
    misconceptions: [
      { test: (p, i) => i.op === 'mult' && p === ENT[i.kind] && i.kind !== 'quat', hint: () => [note([10.6, -2.5], 'each entry: 3', 14)] },
      { test: (p, i) => i.op === 'mult' && i.kind === 'quat' && (p === 4 || p === 8), hint: () => [note([10.6, -2.5], 'all pairs count', 14)] },
      { test: (p, i) => i.op === 'add' && p === ENT[i.kind] * TERMS[i.kind], hint: () => [note([10.6, -2.5], 'n terms: n − 1 additions', 14)] },
    ],
  }));
}

// ═════════════ rigid.quaternion-rotate-point ═════════════
{
  type I = { ax: Ax; d: number; p: V3 };
  const V = cam({ distance: 6.0, target: [0, 0, 0.3] });
  probes.push(defineProbe<I, V3>({
    id: 'rigid.quaternion-rotate-point/place-rotated', concept: 'rigid.quaternion-rotate-point', pattern: 'place-point', prompt: 'Place the vector part of Q X Q*.', difficulty: 4,
    generate: (r) => {
      const ax = r.pick(AXES), b = r.pick(AXES.filter((a) => a !== ax)), d = r.pick([90, -90, 180, 90]);
      return { ax, d, p: add3(sc3(E[b], 1.3), sc3(E[ax], r.pick([0, 0, 0.6]))) };
    },
    scene: (i) => scene3([floor3(3), ...axes3(I3, 1.6, 'fixed', ['x', 'y', 'z'], O3, 1.4), pt3(i.p, 'given', 'X', 0.09), seg3(O3, i.p, 'given', true, 1.5),
      tagR(V, 0, `Q = ${qStr(qFromAxisAngle(E[i.ax], i.d * DEG))}`, 'accent'), tagR(V, 1, `X = (0, ${fmtV(i.p, 1).slice(1, -1)})`), tagR(V, 2, 'Q X Q* = ?')], V),
    widget: () => ({ k: 'point3', start: [-1.2, -1.2, 1.7], snap: 0.05 }),
    truth: (i) => P3(qRotate(qFromAxisAngle(E[i.ax], i.d * DEG), i.p)),
    reveal: (i) => [pt3(P3(qRotate(qFromAxisAngle(E[i.ax], i.d * DEG), i.p)), 'truth', 'QXQ*', 0.1), path3(turnPath(E[i.ax], i.p, i.d * DEG), 'truth')],
    hints: (i) => [
      [line3(E[i.ax], 'hint', 3.6), tagL(V, 0, `axis along ${i.ax}`)],
      [tagL(V, 1, 'q₀ = cos(θ/2)')],
      [...curl3(E[i.ax], 1.5, 0.3, 'hint', Math.sign(i.d)), tagL(V, 2, `θ = ${n(Math.abs(i.d))}°, this way`)],
      [path3(turnPath(E[i.ax], i.p, (i.d * DEG) / 2, 14), 'hint'), tagL(V, 3, 'halfway there')],
    ],
    misconceptions: [
      { test: (p, i) => norm(sub(p, qRotate(qFromAxisAngle(E[i.ax], (i.d * DEG) / 2), i.p))) < 0.2, hint: () => [tagL(V, 4, 'the turn is θ')] },
      { test: (p, i) => Math.abs(i.d) !== 180 && norm(sub(p, qRotate(qFromAxisAngle(E[i.ax], -i.d * DEG), i.p))) < 0.2, hint: () => [tagL(V, 4, 'right-hand sense')] },
    ],
  }));
}
{
  // The sandwich Q X Q* keeps X's scalar part; one-sided Q X does not (its scalar is q₀x₀ − q·x). The mode varies.
  type I = { x0: number; ax: Ax; d: number; x: V3; mode: 'qxq' | 'qx' };
  const V = cam({ distance: 5.6, target: [0, 0, 0.3] });
  const qOf = (i: I) => qFromAxisAngle(E[i.ax], i.d * DEG);
  const qxS = (i: I) => { const q = qOf(i); return q[0]! * i.x0 - dot(q.slice(1), i.x); };
  const val = (i: I) => (i.mode === 'qxq' ? i.x0 : rnd(qxS(i), 6));
  probes.push(defineProbe<I, number>({
    id: 'rigid.quaternion-rotate-point/scalar-part', concept: 'rigid.quaternion-rotate-point', pattern: 'set-value', prompt: 'Set the scalar part of Q X Q*.', difficulty: 3,
    promptFor: (i) => (i.mode === 'qxq' ? 'Set the scalar part of Q X Q*.' : 'Set the scalar part of Q X.'),
    generate: (r) => {
      for (;;) {
        const i: I = { x0: r.pick([0, 0, 1, -1, 2, 1.5]), ax: r.pick(AXES), d: r.pick([60, 90, 120, -90, 180]), x: r.pick<V3>([[1, 1, 0], [0, 1, 1], [1, 0, 1], [1, -1, 1]]), mode: r.pick(['qxq', 'qx'] as const) };
        if (i.mode === 'qxq' || Math.abs(qxS(i) - i.x0) > 0.2) return i;
      }
    },
    scene: (i) => { const q = qOf(i);
      return scene3([floor3(3), ar3(O3, i.x, 'given', 'vec X', 4), line3(E[i.ax], 'accent', 3.4), ...curl3(E[i.ax], 1.4, 0.3, 'accent', Math.sign(i.d)),
        tagR(V, 0, `Q = ${qStr(q)}`, 'accent'), tagR(V, 1, `X = (${n(i.x0)}, ${fmtV(i.x, 0).slice(1, -1)})`), tagR(V, 2, i.mode === 'qxq' ? 'scalar of QXQ* = ?' : 'scalar of QX = ?')], V); },
    widget: () => ({ k: 'value', min: -3, max: 3, step: 0.05, start: -3, display: 'slider' }),
    truth: val,
    tolerance: 0.06,
    reveal: (i) => i.mode === 'qxq'
      ? [ar3(O3, P3(qRotate(qOf(i), i.x)), 'truth', 'turned', 3), tagR(V, 3, `scalar = ${n(i.x0)}`, 'truth')]
      : [ar3(O3, P3(qOf(i).slice(1)), 'truth', 'q', 3), tagR(V, 3, `q₀x₀ − q·x = ${n(rnd(qxS(i)))}`, 'truth')],
    hints: (i) => {
      const q = qOf(i);
      return i.mode === 'qxq' ? [
        [tagL(V, 0, 'split X: x₀ + vec')],
        [tagL(V, 1, 'vec X: just turns')],
        [tagL(V, 2, 'Q x₀ Q* = x₀ Q Q*')],
        [tagL(V, 3, 'Q Q* = 1')],
      ] : [
        [tagL(V, 0, 'split X: x₀ + vec')],
        [tagL(V, 1, 'scalar: q₀x₀ − q·x')],
        [ar3(O3, P3(q.slice(1)), 'hint', 'q', 3), tagL(V, 2, `q₀ = ${n(rnd(q[0]!))}`)],
        [tagL(V, 3, `q·x = ${n(rnd(dot(q.slice(1), i.x)))}`)],
      ];
    },
    misconceptions: [
      { test: (p, i) => i.mode === 'qxq' && i.x0 !== 0 && p === 0, hint: () => [tagL(V, 4, 'scalar survives')] },
      { test: (p, i) => { const q0 = Math.cos((i.d * DEG) / 2); return i.mode === 'qxq' && Math.abs(p - rnd(q0, 1)) < 0.3 && Math.abs(i.x0 - p) > 0.25; }, hint: () => [tagL(V, 4, 'not q₀')] },
      { test: (p, i) => i.mode === 'qxq' && Math.abs(p - qxS(i)) < 0.06 && Math.abs(qxS(i) - i.x0) > 0.1, hint: () => [tagL(V, 4, 'Q* undoes that change')] },
      { test: (p, i) => i.mode === 'qx' && Math.abs(p - i.x0) < 0.06, hint: () => [tagL(V, 4, 'one side: no cancelling')] },
      { test: (p, i) => i.mode === 'qx' && Math.abs(dot(qOf(i).slice(1), i.x)) > 0.05 && Math.abs(p - (qOf(i)[0]! * i.x0 + dot(qOf(i).slice(1), i.x))) < 0.06, hint: () => [tagL(V, 4, 'minus q·x')] },
    ],
  }));
}
{
  type I = { coord: 'x' | 'y' };
  const N = 33, K = 2, S = PI / 4;
  const f = (c: I['coord'], x: number, k = 1) => K * (c === 'x' ? Math.cos(k * x * S) : Math.sin(k * x * S));
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.quaternion-rotate-point/sketch-coordinate', concept: 'rigid.quaternion-rotate-point', pattern: 'sketch-curve', prompt: 'Sketch this coordinate of the turned point.', difficulty: 3,
    generate: (r) => ({ coord: r.pick(['x', 'y'] as const) }),
    scene: ({ coord }) => scene2([-1.0, -3.0, 13.4, 3.0],
      seg([0, 0], [8.4, 0], 'fixed', 1.4), seg([0, -2.6], [0, 2.7], 'fixed', 1.4), txt([8.75, 0], 'θ', 'fixed', 15),
      ...[2, 4, 6, 8].flatMap((k): El2[] => [seg([k, -0.08], [k, 0.08], 'fixed', 1.2), txt([k, -0.35], ['π/2', 'π', '3π/2', '2π'][k / 2 - 1]!, 'fixed', 12)]),
      seg([-0.08, K], [0.08, K], 'fixed', 1.2), txt([-0.4, K], '1', 'fixed', 12), seg([-0.08, -K], [0.08, -K], 'fixed', 1.2), txt([-0.45, -K], '−1', 'fixed', 12),
      txt([0.6, 2.75], coord, 'accent', 18),
      txt([11.0, 1.8], 'Q = (cos θ/2, 0, 0, sin θ/2)', 'given', 14), txt([11.0, 1.0], 'X = (0, 1, 0, 0)', 'given', 15), txt([11.0, -0.2], `${coord} of QXQ*`, 'accent', 22)),
    widget: () => ({ k: 'sketch', from: 0, to: 8, samples: N, yMin: -2.6, yMax: 2.6 }),
    truth: ({ coord }) => samples(0, 8, N, (x) => f(coord, x)),
    reveal: ({ coord }) => [{ k: 'curve', f: (x) => f(coord, x), from: 0, to: 8, role: 'truth', width: 3 }, truthText([11.0, -1.3], coord === 'x' ? 'cos θ' : 'sin θ', 22)],
    hints: ({ coord }) => [
      [mark([0, f(coord, 0)], coord === 'x' ? 'θ = 0: x = 1' : 'θ = 0: y = 0')],
      [note([11.0, -1.3], 'Q X Q*: full θ', 15)],
      [mark([2, f(coord, 2)], `θ = π/2: ${coord === 'x' ? '0' : '1'}`)],
      [{ k: 'curve', f: (x) => f(coord, x), from: 0, to: 1, role: 'hint', width: 3 }],
    ],
    misconceptions: [{ test: (p, { coord }) => rms(p, samples(0, 8, N, (x) => f(coord, x, 0.5))) < 0.6, hint: () => [note([11.0, -2.2], 'half-angles double up', 14)] }],
  }));
}

// ═════════════ rigid.quaternion-double-cover ═════════════
{
  type I = { th: number; ax: Ax };
  const C: V2 = [3.0, 0], K = 2;
  probes.push(defineProbe<I, V2>({
    id: 'rigid.quaternion-double-cover/other-q', concept: 'rigid.quaternion-double-cover', pattern: 'place-point', prompt: 'Place the other Q for this rotation.', difficulty: 3,
    generate: (r) => ({ th: r.pick([60, 90, 120, 240, 300, -60, -120]), ax: r.pick(AXES) }),
    scene: ({ th, ax }) => scene2([-6.2, -2.9, 6.6, 2.9], ...slice2(C, K, `q${'₁₂₃'[AXES.indexOf(ax)]}`), pt(pol(K, (th * DEG) / 2, C), 'given', 'Q', 7),
      txt([-3.5, 1.4], `Q: ${n(th)}° about ${ax}`, 'given', 18), txt([-3.5, 0.4], 'same rotation,', 'given', 15), txt([-3.5, -0.3], 'other Q = ?', 'accent', 22)),
    widget: () => ({ k: 'point', start: C, snap: 0.05 }),
    truth: ({ th }) => pol(K, (th * DEG) / 2 + PI, C),
    reveal: ({ th }) => [truthPoint(pol(K, (th * DEG) / 2 + PI, C), '−Q'), seg(pol(K, (th * DEG) / 2, C), pol(K, (th * DEG) / 2 + PI, C), 'truth', 1.5, true)],
    hints: ({ th }) => [
      [ring(pol(K, (th * DEG) / 2, C), 0.35)],
      [note([-3.5, -1.2], 'θ + 360°: same turn', 15)],
      [note([-3.5, -1.9], 'half-angle + 180°', 15)],
      [seg(pol(K, (th * DEG) / 2, C), C, 'hint', 2.5, true), note([-3.5, -2.6], 'through the centre', 14)],
    ],
    misconceptions: [{ test: (p, { th }) => Math.hypot(p[0] - pol(K, -(th * DEG) / 2, C)[0], p[1] - pol(K, -(th * DEG) / 2, C)[1]) < 0.2, hint: () => [note([-3.5, 2.3], 'Q* turns back', 14)] }],
  }));
}
{
  type I = { k: number; ax: Ax; opts: V2[]; answer: number };
  const V = cam({ distance: 5.6, target: [0, 0, 0.35] });
  const dot2 = (p: V2): Scene2 => card2([-1.7, -1.35, 1.7, 1.35], arr([-1.3, 0.15], [1.35, 0.15], 'fixed', undefined, 1.2), arr([0, -0.85], [0, 1.25], 'fixed', undefined, 1.2),
    circ([0, 0.15], 0.85, 'fixed', true), pt([p[0] * 0.85, p[1] * 0.85 + 0.15], 'accent', undefined, 8), txt([1.45, 0.4], 'q₀', 'fixed', 12),
    txt([0, -1.18], `(${n(p[0])}, ${n(p[1])}, …)`, 'given', 13));
  probes.push(defineProbe<I, number>({
    id: 'rigid.quaternion-double-cover/full-turns', concept: 'rigid.quaternion-double-cover', pattern: 'pick-picture', prompt: 'After these full turns, where is Q?', difficulty: 3,
    generate: (r) => {
      const k = r.pick([1, 2, 3]), right: V2 = k % 2 ? [-1, 0] : [1, 0];
      const { options, answer } = shuffled(r, right, [[-right[0], 0] as V2, [0, 1] as V2, [0, -1] as V2]);
      return { k, ax: r.pick(AXES), opts: options, answer };
    },
    scene: ({ k, ax }) => scene3([floor3(3), ...twoFrames(I3), path3(turnPath(E[ax], sc3(spokeOf(E[ax]), 1.25), 2 * PI * 0.97, 60), 'accent'),
      line3(E[ax], 'accent', 3.6), tagR(V, 0, 'start: Q = (1, 0, 0, 0)'), tagR(V, 1, `${360 * k}° about ${ax}`, 'accent'), tagR(V, 2, 'frame: back home')], V),
    widget: ({ opts }) => ({ k: 'choice', options: opts.map(dot2) }),
    truth: ({ answer }) => answer,
    reveal: ({ k }) => [tagR(V, 3, k % 2 ? 'Q = −1: same frame' : 'Q = +1', 'truth')],
    hints: ({ k }) => [
      [tagL(V, 0, 'Q moves θ/2')],
      [tagL(V, 1, `θ/2 = ${180 * k}°`)],
      [tagL(V, 2, '180° on circle: −Q')],
      [tagL(V, 3, 'q₀ = cos(θ/2)')],
    ],
    misconceptions: [{ test: (p, { k, opts }) => k % 2 === 1 && opts[p]![0] === 1, hint: () => [tagL(V, 4, 'frame back, Q not')] }],
  }));
}
{
  type I = { cards: number[][] };
  const ID = [[1, 0, 0, 0], [-1, 0, 0, 0]];
  const OTH = [[0, 0, 0, 1], [0, 1, 0, 0], [0, 0, -1, 0], [0.71, 0, 0, 0.71], [-0.71, 0.71, 0, 0], [0, 0, 0, -1]];
  const card = (q: number[]): Scene2 => card2([-1.7, -1.35, 1.7, 1.35], arr([-1.35, 0.1], [1.4, 0.1], 'fixed', undefined, 1.2), arr([0, -0.85], [0, 1.25], 'fixed', undefined, 1.2),
    circ([0, 0.1], 0.85, 'fixed', true), pt([q[0]! * 0.85, (q.slice(1).find((x) => x !== 0) ?? 0) * 0.85 + 0.1], 'accent', undefined, 7), txt([0, -1.15], qStr(q), 'given', 13));
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.quaternion-double-cover/identity-qs', concept: 'rigid.quaternion-double-cover', pattern: 'pick-picture', prompt: 'Pick every Q that means no turn.', difficulty: 2,
    generate: (r) => { const good = r.shuffle([...ID]).slice(0, r.int(1, 2)); return { cards: r.shuffle([...good, ...r.shuffle([...OTH]).slice(0, 4 - good.length)]) }; },
    scene: () => scene2([-6.2, -2.8, 6.2, 2.8], txt([0, 1.6], 'R(Q) = I ?', 'accent', 32), txt([0, 0.3], 'Q = (cos θ/2, ω sin θ/2)', 'given', 20), txt([0, -0.7], 'dot: (q₀, other part)', 'fixed', 14)),
    widget: ({ cards }) => ({ k: 'pick', options: cards.map(card) }),
    truth: ({ cards }) => cards.map((q, k) => (Math.abs(Math.abs(q[0]!) - 1) < 1e-9 ? k : -1)).filter((k) => k >= 0),
    reveal: () => [truthText([0, -1.8], 'Q = ±1', 26)],
    hints: ({ cards }) => [
      [box([0, 0.3], 7.2, 0.8)],
      [note([-4.4, -1.6], 'no turn: θ = 0, 360°', 14)],
      [note([0, -1.6], 'sin θ/2 = 0', 15)],
      [note([4.4, -1.6], cards.filter((q) => Math.abs(q[0]!) === 1).length === 1 ? '1 card fits' : '2 cards fit', 15)],
    ],
    misconceptions: [
      { test: (p, { cards }) => p.some((k) => Math.abs(cards[k]![0]!) < 0.01 && Math.abs(cards[k]![3]!) === 1), hint: () => [note([0, 2.5], 'that is 180°', 14)] },
    ],
  }));
}

// ═════════════ rigid.quaternion-rate ═════════════
{
  type I = { w: number; part: 'q0' | 'q3' };
  const N = 33, K = 2, S = PI / 2;
  const f = (i: I, x: number, m = 1) => K * (i.part === 'q0' ? Math.cos((m * i.w * x * S) / 2) : Math.sin((m * i.w * x * S) / 2));
  probes.push(defineProbe<I, number[]>({
    id: 'rigid.quaternion-rate/sketch-q-of-t', concept: 'rigid.quaternion-rate', pattern: 'sketch-curve', prompt: 'Sketch this entry of Q over time.', difficulty: 3,
    generate: (r) => ({ w: r.pick([1, 1, 2, 0.5]), part: r.pick(['q0', 'q3'] as const) }),
    scene: (i) => scene2([-1.0, -3.0, 13.4, 3.0],
      seg([0, 0], [8.4, 0], 'fixed', 1.4), seg([0, -2.6], [0, 2.7], 'fixed', 1.4), txt([8.75, 0], 't', 'fixed', 15),
      ...[2, 4, 6, 8].flatMap((k): El2[] => [seg([k, -0.08], [k, 0.08], 'fixed', 1.2), txt([k, -0.35], ['π', '2π', '3π', '4π'][k / 2 - 1]!, 'fixed', 12)]),
      seg([-0.08, K], [0.08, K], 'fixed', 1.2), txt([-0.4, K], '1', 'fixed', 12), seg([-0.08, -K], [0.08, -K], 'fixed', 1.2), txt([-0.45, -K], '−1', 'fixed', 12),
      txt([0.6, 2.75], i.part === 'q0' ? 'q₀' : 'q₃', 'accent', 18),
      txt([11.0, 1.8], `spin ${n(i.w)} rad/s`, 'given', 18), txt([11.0, 1.0], 'about z, Q(0) = 1', 'given', 15), txt([11.0, -0.2], i.part === 'q0' ? 'q₀(t) = ?' : 'q₃(t) = ?', 'accent', 22)),
    widget: () => ({ k: 'sketch', from: 0, to: 8, samples: N, yMin: -2.6, yMax: 2.6 }),
    truth: (i) => samples(0, 8, N, (x) => f(i, x)),
    reveal: (i) => { const k = i.w / 2, x1 = Math.min(2, 2.4 / (K * k * S));
      const els: El2[] = [{ k: 'curve', f: (x: number) => f(i, x), from: 0, to: 8, role: 'truth', width: 3 }, truthText([11.0, -1.3], `${i.part === 'q0' ? 'cos' : 'sin'}(${k === 1 ? '' : n(k)}t)`, 22)];
      if (i.part === 'q3') els.push(seg([0, 0], [x1, K * k * S * x1], 'truth', 2, true), { k: 'text', at: [x1 + 0.3, K * k * S * x1 + 0.1], text: 'slope ω/2', role: 'truth', size: 13 });
      return els; },
    hints: (i) => [
      [mark([0, f(i, 0)], i.part === 'q0' ? 't = 0: q₀ = 1' : 't = 0: q₃ = 0')],
      [note([11.0, -1.3], 'θ = ωt, Q uses θ/2', 14)],
      [note([11.0, -2.0], `full Q cycle: ${n(4 / i.w)}π s`, 14)],
      [{ k: 'curve', f: (x) => f(i, x), from: 0, to: 1 / i.w, role: 'hint', width: 3 }],
    ],
    misconceptions: [{ test: (p, i) => rms(p, samples(0, 8, N, (x) => f(i, x, 2))) < 0.6, hint: () => [note([11.0, 2.5], 'half the angle', 14)] }],
  }));
}
{
  type I = { w: V3 };
  const V = cam({ distance: 6.2, target: [0, 0, 0.3] });
  const POOL: V3[] = [[0, 0, 2], [2, 0, 0], [0, 2, 0], [0, 0, 3], [2, 0, 2], [0, 2, 2], [-2, 0, 2], [2, 2, 0], [0, -2, 2]];
  probes.push(defineProbe<I, V3>({
    id: 'rigid.quaternion-rate/half-spin', concept: 'rigid.quaternion-rate', pattern: 'place-point', prompt: 'Place the vector part of Q̇ Q*.', difficulty: 3,
    generate: (r) => ({ w: r.pick(POOL) }),
    scene: ({ w }) => scene3([floor3(3), ...axes3(I3, 1.5, 'fixed', ['x', 'y', 'z'], O3, 1.4), ar3(O3, w, 'accent', 'ω', 4), ...curl3(w, norm(w) * 0.75, 0.28, 'accent'),
      tagR(V, 0, `ω = ${fmtV(w, 0)} rad/s`, 'accent'), tagR(V, 1, 'Q̇ Q* = (0, ?)')], V),
    widget: () => ({ k: 'point3', start: [1.4, -1.6, -0.4], snap: 0.05 }),
    truth: ({ w }) => sc3(w, 0.5),
    reveal: ({ w }) => [ar3(O3, sc3(w, 0.5), 'truth', 'ω/2', 5)],
    hints: ({ w }) => [
      [tagL(V, 0, 'Q = (cos θ/2, …)')],
      [line3(w, 'hint', 4), tagL(V, 1, 'along spin axis')],
      [...[0.25, 0.5, 0.75, 1].map((f) => pt3(sc3(w, f), 'hint', undefined, 0.05)), tagL(V, 2, 'half-angle: half rate')],
      [...[['¼', 0.25], ['½', 0.5], ['¾', 0.75]].map(([s, f]) => t3(add3(sc3(w, f as number), [0.12, 0.12, 0.1]), s as string, 'hint')), tagL(V, 3, 'Q uses θ/2')],
    ],
    misconceptions: [
      { test: (p, { w }) => norm(sub(p, w)) < 0.2, hint: () => [tagL(V, 4, 'half the spin')] },
      { test: (p, { w }) => norm(sub(p, sc3(w, -0.5))) < 0.2, hint: () => [tagL(V, 4, 'same direction')] },
    ],
  }));
}
{
  // q₀ = cos(θ/2) = cos(π·p·t) for p turns per second: it first comes back to 1 when p·t = 2. Faster spins (2k/T)
  // also hit 1 at T, but earlier first; the live curve follows the slider so "first" is visible.
  type I = { T: number };
  const X = 2;                                   // plot units per second
  const q0c = (p: number) => (x: number) => 2 * Math.cos((PI * p * x) / X);
  probes.push(defineProbe<I, number>({
    id: 'rigid.quaternion-rate/return-rate', concept: 'rigid.quaternion-rate', pattern: 'set-value', prompt: 'Set the spin so q₀ first returns to 1.', difficulty: 4,
    generate: (r) => ({ T: r.pick([1, 2, 4]) }),
    scene: ({ T }) => { const tx = T * X;
      return scene2([-1.0, -3.0, 13.4, 3.0],
        seg([0, 0], [8.4, 0], 'fixed', 1.4), seg([0, -2.6], [0, 2.7], 'fixed', 1.4), txt([8.75, 0], 't (s)', 'fixed', 14),
        ...[1, 2, 3, 4].flatMap((k): El2[] => [seg([k * X, -0.08], [k * X, 0.08], 'fixed', 1.2), txt([k * X, -0.35], `${k}`, 'fixed', 12)]),
        seg([-0.08, 2], [0.08, 2], 'fixed', 1.2), txt([-0.4, 2], '1', 'fixed', 12), seg([-0.08, -2], [0.08, -2], 'fixed', 1.2), txt([-0.45, -2], '−1', 'fixed', 12),
        pt([0, 2], 'given', 'q₀ = 1', 6), seg([tx, -2.5], [tx, 2.5], 'accent', 2, true), pt([tx, 2], 'accent', `T = ${T} s`, 7), txt([0.5, 2.75], 'q₀', 'given', 16),
        txt([11.0, 1.6], 'spin about z', 'given', 18), txt([11.0, 0.7], 'first return: T', 'accent', 16), txt([11.0, -0.4], 'turns per s = ?', 'accent', 20));
    },
    widget: () => ({ k: 'value', min: 0, max: 4, step: 0.5, start: 0, display: 'slider' }),
    live: (_i, p) => [{ k: 'curve', f: q0c(p), from: 0, to: 8, role: 'pred', width: 2 }],
    truth: ({ T }) => 2 / T,
    reveal: ({ T }) => [{ k: 'curve', f: q0c(2 / T), from: 0, to: 8, role: 'truth', width: 3 }, truthText([11.0, -1.5], `${n(2 / T)} turns/s`, 22),
      { k: 'point', at: [(T * X) / 2, -2], role: 'truth', size: 6, label: 'q₀ = −1' }],
    hints: ({ T }) => [
      [ring([T * X, 2], 0.35)],
      [note([11.0, -1.4], 'q₀ = cos(θ/2)', 15)],
      [note([11.0, -2.1], 'q₀ = 1: θ/2 = 360°', 14)],
      [note([11.0, 2.5], `so θ = 720° in ${T} s`, 14)],
    ],
    misconceptions: [
      { test: (p, { T }) => Math.abs(p - 1 / T) < 0.01, hint: () => [note([5.0, -2.6], 'there q₀ = −1', 14)] },
      { test: (p) => p === 0, hint: () => [note([5.0, -2.6], 'no spin: never leaves', 14)] },
      { test: (p, { T }) => { const k = (p * T) / 2; return k >= 2 && Math.abs(k - Math.round(k)) < 1e-9; },
        hint: ({ T }, p) => { const k = Math.round(((p ?? 0) * T) / 2); return [note([5.0, -2.6], 'returns earlier here', 14), mark([(T * X) / Math.max(k, 1), 2], 'first 1')]; } },
    ],
  }));
}
{
  // Q̇ as a velocity: in the (q₀, q₃) slice, Q(t) = (cos(ωt/2), sin(ωt/2)) runs round the unit circle at rate ω/2,
  // so Q̇ is tangent to the circle (⊥ the radius) with length |ω|/2, not |ω|.
  type I = { w: number; t0: number };
  const C: V2 = [3.0, 0], K = 2;
  const ang = ({ w, t0 }: I) => (w * t0) / 2;
  const Qp = (i: I): V2 => pol(K, ang(i), C);
  const vel = (i: I): V2 => { const a = ang(i), s = (K * i.w) / 2; return [-s * Math.sin(a), s * Math.cos(a)]; };
  const T0: [number, string][] = [[PI / 3, 'π/3'], [PI / 2, 'π/2'], [(2 * PI) / 3, '2π/3'], [PI, 'π']];
  probes.push(defineProbe<I, V2>({
    id: 'rigid.quaternion-rate/velocity-on-circle', concept: 'rigid.quaternion-rate', pattern: 'place-vector', prompt: 'Draw how fast Q moves right now.', difficulty: 3,
    generate: (r) => ({ w: r.pick([1, 1.5, -1, -1.5]), t0: r.pick(T0)[0] }),
    scene: (i) => scene2([-6.4, -3.0, 6.8, 3.0], ...slice2(C, K, 'q₃'), pt([C[0] + K, C[1]], 'fixed', 'Q(0)', 5), pt(Qp(i), 'given', 'Q(t₀)', 7),
      txt([-3.9, 1.9], 'spin about z', 'given', 16), txt([-3.9, 1.1], `ω = ${n(i.w)} rad/s`, 'accent', 20),
      txt([-3.9, 0.2], `t₀ = ${T0.find(([t]) => t === i.t0)![1]} s`, 'given', 18), txt([-3.9, -0.7], 'circle radius 1', 'fixed', 13)),
    widget: (i) => { const q = Qp(i), out = [(q[0] - C[0]) / K, (q[1] - C[1]) / K]; return { k: 'vector', from: q, start: [q[0] + 0.7 * out[0]!, q[1] + 0.7 * out[1]!], snap: 0.1 }; },
    truth: (i) => { const q = Qp(i), v = vel(i); return [q[0] + v[0], q[1] + v[1]]; },
    tolerance: 0.3,
    reveal: (i) => { const q = Qp(i), v = vel(i); return [truthArrow(q, [q[0] + v[0], q[1] + v[1]], 'Q̇'), truthText([-3.9, -2.2], 'Q̇ = (0, ω/2)·Q', 18), truthText([-3.9, -2.8], `|Q̇| = ${n(Math.abs(i.w) / 2)}`, 16)]; },
    hints: (i) => {
      const q = Qp(i), v = vel(i), a = ang(i), s = Math.sign(i.w);
      return [
        [ring(q, 0.35)],
        [seg(C, q, 'hint', 2, true), note(pol(K * 0.55, a + 0.35, C), '⊥ radius', 14)],
        [{ k: 'param', f: (t) => pol(K, a + s * t, C), from: 0, to: 0.6, role: 'hint', width: 3 }, note(pol(K + 0.45, a + s * 0.7, C), 'Q next', 14)],
        [arr(q, [q[0] + 2 * v[0], q[1] + 2 * v[1]], 'hint', 'rate ω: too long', 2.5)],
      ];
    },
    misconceptions: [
      { test: (p, i) => { const q = Qp(i), v = vel(i); return Math.hypot(p[0] - q[0] - 2 * v[0], p[1] - q[1] - 2 * v[1]) < 0.3; }, hint: () => [note([-3.9, 2.7], 'half the spin rate', 14)] },
      { test: (p, i) => { const q = Qp(i), v = vel(i); return Math.hypot(p[0] - q[0] + v[0], p[1] - q[1] + v[1]) < 0.3; }, hint: () => [note([-3.9, 2.7], 'θ grows this way', 14)] },
      { test: (p, i) => { const q = Qp(i), d: V2 = [p[0] - q[0], p[1] - q[1]], rr: V2 = [(q[0] - C[0]) / K, (q[1] - C[1]) / K];
        return Math.hypot(...d) > 0.3 && Math.abs(d[0] * rr[0] + d[1] * rr[1]) > 0.8 * Math.hypot(...d); }, hint: () => [note([-3.9, 2.7], '|Q| stays 1: tangent', 14)] },
    ],
  }));
}
