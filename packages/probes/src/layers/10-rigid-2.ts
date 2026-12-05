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
const CAM = { distance: 6.2, target: [0, 0, 0.35] as V3, yaw: -0.85, pitch: 0.42 };
const cam = (o: Partial<typeof CAM> = {}): Scene3['view'] => ({ ...CAM, ...o });
const CARD = { distance: 4.3, target: [0, 0, 0.25] as V3, yaw: -0.85, pitch: 0.42 };
const card3 = (els: (El3 | false | null | undefined)[], o: Partial<typeof CARD> = {}): Scene3 => scene3(els, { ...CARD, ...o });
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
  const at = (nn: number): Mx => mx([0.4, 1.2 + nn * 0.3], nn, nn, 1.0, 0.65);
  probes.push(defineProbe<I, number>({
    id: 'rigid.so3-algebra/free-entries', concept: 'rigid.so3-algebra', pattern: 'count', prompt: 'How many numbers can you choose freely?', difficulty: 2,
    generate: (r) => {
      const nn = r.pick([2, 3, 3, 4]);
      const vals = Array.from({ length: nn }, () => new Array(nn).fill(0) as number[]);
      for (let i = 0; i < nn; i++) for (let j = i + 1; j < nn; j++) { const v = r.sign() * r.int(1, 5); vals[i]![j] = v; vals[j]![i] = -v; }
      return { nn, vals };
    },
    scene: ({ nn, vals }) => scene2([-0.6, -2.8, 12.6, 3.2],
      ...mxEls(at(nn), vals, 'given', 19),
      txt([8.6, 1.6], 'Aᵀ = −A', 'given', 28), txt([8.6, 0.4], `${nn} × ${nn} skew`, 'given', 18),
      txt([8.6, -1.2], 'free numbers?', 'accent', 20)),
    widget: () => ({ k: 'count', max: 16, start: 0 }),
    truth: ({ nn }) => (nn * (nn - 1)) / 2,
    reveal: ({ nn }) => [
      ...Array.from({ length: nn }, (_, i) => Array.from({ length: nn }, (_, j) => j)).flatMap((row, i) => row.filter((j) => j > i).map((j): El2 => ({ k: 'circle', c: mxCell(at(nn), i, j), r: 0.3, role: 'truth' }))),
      truthText([8.6, -2.2], `${(nn * (nn - 1)) / 2} free`, 22),
    ],
    hints: ({ nn }) => {
      const m = at(nn);
      return [
        Array.from({ length: nn }, (_, i) => ring(mxCell(m, i, i), 0.28)),
        [note([m.at[0] + (nn * m.dx) / 2, m.at[1] - nn * m.dy - 0.45], 'diagonal is 0', 15), nudge(mxCell(m, 0, 1), mxCell(m, 1, 0), '−')],
        Array.from({ length: nn }, (_, i) => Array.from({ length: i }, (_, j) => note(mxCell(m, i, j), '✕', 26))).flat(),
        [box([m.at[0] + ((nn + 1) * m.dx) / 2, mxCell(m, 0, 0)[1]], (nn - 1) * m.dx + 0.2, m.dy + 0.05), note([m.at[0] + nn * m.dx + 0.9, mxCell(m, 0, 0)[1]], `row 1: ${nn - 1}`, 14)],
      ];
    },
    misconceptions: [
      { test: (p, { nn }) => p === nn * nn, hint: () => [note([8.6, -2.2], 'diagonal must be 0', 15)] },
      { test: (p, { nn }) => p === (nn * (nn + 1)) / 2, hint: () => [note([8.6, -2.2], 'diagonal is forced', 15)] },
      { test: (p, { nn }) => p === nn * (nn - 1) && nn > 2, hint: () => [note([8.6, -2.2], 'below copies above', 15)] },
    ],
  }));
}
{
  type I = { k: number; s: number; opts: number[][]; answer: number };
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
      return scene3([floor3(4), ...axes3(I3, 1.1, 'fixed'), ar3(O3, sc3(w, 1.25), 'accent', `ω = ${fmtV(w)}`, 4), t3([0, 0, 2.3], 'ω̂ = ?', 'accent')], cam({ distance: 6.5 }));
    },
    widget: ({ opts }) => ({ k: 'choice', options: opts.map((w) => card2([-1.75, -1.0, 1.75, 1.0], ...mxEls(mx([-1.3, 0.78], 3, 3, 0.87, 0.52), hatRows(w), 'given', 17))) }),
    truth: ({ answer }) => answer,
    reveal: ({ k, s }) => { const w = [0, 0, 0]; w[k] = s; const nx = E[AXES[(k + 1) % 3]!]; return [ar3(O3, sc3(cross(w, nx), 1.1), 'truth', `ω̂${AXES[(k + 1) % 3]} = ω × ${AXES[(k + 1) % 3]}`)]; },
    hints: ({ k, s }) => {
      const w = [0, 0, 0]; w[k] = s;
      const j = (k + 1) % 3, c = cross(w, E[AXES[j]!]);
      return [
        [ring3(sc3(w, 1.25), 0.22)],
        [note3([0, 0, 1.9], 'ω̂ v = ω × v')],
        [ar3(O3, E[AXES[j]!], 'hint', AXES[j]!, 4), ar3(O3, sc3(c, 1.1), 'hint', `ω × ${AXES[j]}`, 4)],
        [note3([0, 0, 1.55], `column ${j + 1}: ${fmtV(c)}`)],
      ];
    },
    misconceptions: [{ test: (p, i) => norm(add(i.opts[p]!, (() => { const w = [0, 0, 0]; w[i.k] = i.s; return w; })())) < 1e-9, hint: () => [note3([0, 0, 1.55], 'that is −ω̂: flip')] }],
  }));
}

// ═════════════ rigid.hat-powers ═════════════
{
  type I = { a: V3; x: V3 };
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
        t3([-0.3, 0.3, 2.3], 'unit a', 'accent')], cam());
    },
    widget: () => ({ k: 'point3', start: [0, 0, 1.6], snap: 0.05 }),
    truth: ({ a, x }) => rot3(mul(hat(a), hat(a)), x),
    tolerance: 0.2,
    reveal: (i) => [ar3(O3, rot3(mul(hat(i.a), hat(i.a)), i.x), 'truth', 'â²x = −x⊥', 3)],
    hints: (i) => {
      const { foot, perp } = parts(i), r0 = norm(perp), u = normalize(perp), v = cross(i.a, u);
      return [
        [seg3(foot, i.x, 'hint', false, 5), note3(add3(foot, sc3(perp, 0.5)), 'x⊥')],
        [note3([0, 0, 1.95], 'lose a-part, flip')],
        [path3(Array.from({ length: 33 }, (_, k) => add3(sc3(u, r0 * Math.cos((2 * PI * k) / 32)), sc3(v, r0 * Math.sin((2 * PI * k) / 32)))), 'hint', true)],
        [ar3(O3, rot3(hat(i.a), i.x), 'hint', 'âx = a × x', 3)],
      ];
    },
    misconceptions: [
      { test: (p, i) => norm(sub(p, parts(i).perp)) < 0.25, hint: () => [note3([0, 0, 1.6], 'â² flips it')] },
      { test: (p, i) => norm(add(p, i.x)) < 0.25, hint: () => [note3([0, 0, 1.6], 'the a-part vanishes')] },
      { test: (p, i) => norm(sub(p, rot3(hat(i.a), i.x))) < 0.25, hint: () => [note3([0, 0, 1.6], 'that is â once')] },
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
  type I = { s: number };
  const U = 1.3;
  probes.push(defineProbe<I, number>({
    id: 'rigid.hat-powers/cube-factor', concept: 'rigid.hat-powers', pattern: 'set-value', prompt: 'â³ = c · â. What is c?', difficulty: 3,
    generate: (r) => ({ s: r.pick([0.5, 1, 1.5, 2]) }),
    scene: ({ s }) => scene2([-6.2, -2.9, 7.2, 2.9],
      pt([0, 0], 'given', undefined, 4), arr([0, 0], [U, 0], 'given', 'x', 3), arr([0, 0], [0, s * U], 'accent', 'âx', 3),
      txt([-1.2, -1.2], 'a ⊙, x ⟂ a', 'given', 16), txt([-1.2, -1.9], '‖x‖ = 1', 'given', 16),
      txt([4.6, 2.0], `‖a‖ = ${n(s)}`, 'given', 26), txt([4.6, 0.6], 'â³ = c · â', 'given', 24), txt([4.6, -0.8], 'c = ?', 'accent', 26)),
    widget: () => ({ k: 'value', min: -5, max: 5, step: 0.25, start: 0, display: 'slider' }),
    truth: ({ s }) => -s * s,
    reveal: ({ s }) => [truthText([4.6, -2.0], `c = −${n(s * s)}`, 24), arr([0, 0], [-s * s * U, 0], 'truth', 'â²x', 2.5)],
    hints: ({ s }) => [
      [box([4.6, 2.0], 3.0, 0.8)],
      [...curl([0, 0], 0.7, 0.15, PI / 2 - 0.15, 'hint'), note([1.9, 1.3], `turn 90°, × ${n(s)}`, 15)],
      [note([4.6, -2.0], 'c is negative', 16)],
      [arr([0, 0], [-s * s * U, 0], 'hint', 'â²x', 3)],
    ],
    misconceptions: [
      { test: (p, { s }) => Math.abs(p - s * s) < 0.13, hint: () => [note([4.6, -2.0], 'two turns: flip', 16)] },
      { test: (p, { s }) => Math.abs(p + s) < 0.13 && s !== 1, hint: () => [note([4.6, -2.0], '‖a‖ per extra â', 16)] },
      { test: (p, { s }) => Math.abs(p + s * s * s) < 0.13 && s !== 1, hint: () => [note([4.6, -2.0], 'â³ vs â: two more', 16)] },
    ],
  }));
}
