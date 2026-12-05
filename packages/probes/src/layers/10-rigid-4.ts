// Rigid motion IV: screws ↔ twists, velocities (ω^s, ω^b, V^s, V^b), adjoints, chains and wrenches.
// Every probe is a picture: frames that move, points carried along, spin arrows, the screw axis
// as a ⊙ in a top view (axis ∥ z) or as a dashed line in 3D. Planar pictures use ω = (0, 0, w):
// then ω × q = w·(−q_y, q_x) and a revolute twist about q has v = w·(q_y, −q_x).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, scramble, n, DEG, PI, v3,
  type El2, type El3, type V2, type V3, type Scene2, type Scene3, type Role, type Pose2, type Rng,
} from '../kit.ts';
import {
  rotX, rotY, rotZ, homog, mul, mulV, adjoint, invSE3, applySE3, cross, norm, normalize, hat,
  expTwist, screwTwist, rotOf, transOf, angleDiff, type Mat, type Twist,
} from '@crucible/math';

// ───────────── small planar vector helpers ─────────────
const P = (x: number, y: number): V2 => [x, y];
const addP = (a: V2, b: V2): V2 => [a[0] + b[0], a[1] + b[1]];
const subP = (a: V2, b: V2): V2 => [a[0] - b[0], a[1] - b[1]];
const mulP = (a: V2, s: number): V2 => [a[0] * s, a[1] * s];
const lenP = (a: V2) => Math.hypot(a[0], a[1]);
const unitP = (a: V2): V2 => { const l = lenP(a) || 1; return [a[0] / l, a[1] / l]; };
const rotP = (t: number, a: V2): V2 => [Math.cos(t) * a[0] - Math.sin(t) * a[1], Math.sin(t) * a[0] + Math.cos(t) * a[1]];
/** ẑ × a (a quarter turn counter-clockwise). */
const perp = (a: V2): V2 => [-a[1], a[0]];
/** (w ẑ) × q. */
const wx = (w: number, q: V2): V2 => mulP(perp(q), w);
const cl = (x: number) => Number(x.toFixed(10)) + 0;
const clP = (a: V2): V2 => [cl(a[0]), cl(a[1])];
const near = (a: readonly number[], b: readonly number[], tol = 0.25) => Math.hypot(...a.map((x, k) => x - b[k]!)) <= tol;
const fmtV = (a: readonly number[]) => `(${a.map((x) => n(cl(x))).join(', ')})`;
/** Planar pose → 4×4. */
const g3 = (p: Pose2): Mat => homog(rotZ(p.t), [p.x, p.y, 0]);
/** Planar twist (v_x, v_y, w) → 6-vector. */
const tw = (v: V2, w: number): Twist => [v[0], v[1], 0, 0, 0, w];
/** Ad_g acting on a planar twist; returns (v, w). */
const adP = (g: Mat, v: V2, w: number): { v: V2; w: number } => { const r = mulV(adjoint(g), tw(v, w)); return { v: clP([r[0]!, r[1]!]), w: cl(r[5]!) }; };
const applyP = (p: Pose2, q: V2): V2 => addP(rotP(p.t, q), [p.x, p.y]);
const invApplyP = (p: Pose2, q: V2): V2 => rotP(-p.t, subP(q, [p.x, p.y]));

// ───────────── 2D drawing helpers ─────────────
const VIEW: [number, number, number, number] = [-7, -3.6, 7, 3.6];
const grid2 = (...els: (El2 | false | null | undefined)[]): Scene2 => scene2(VIEW, { k: 'grid', step: 1, role: 'fixed' }, ...els);
const arr = (from: V2, to: V2, role: Role = 'given', label?: string, width = 2.5): El2 => ({ k: 'arrow', from, to, role, width, ...(label ? { label } : {}) });
const seg = (a: V2, b: V2, role: Role = 'given', dash = false, width = 2): El2 => ({ k: 'segment', a, b, role, width, ...(dash ? { dash } : {}) });
const dot = (at: V2, role: Role = 'given', label?: string, size = 6): El2 => ({ k: 'point', at, role, size, ...(label ? { label } : {}) });
const txt = (at: V2, text: string, role: Role = 'given', size = 16): El2 => ({ k: 'text', at, text, role, size });
const fr = (p: Pose2, role: Role = 'given', label?: string, len = 0.8, dash = false): El2 => ({ k: 'frame', pose: p, role, len, ...(label ? { label } : {}), ...(dash ? { dash } : {}) });
const pose = (t: number, x: number, y: number): Pose2 => ({ t, x, y });
/** A curved spin arrow around c: counter-clockwise when w > 0. */
function spin2(c: V2, w: number, r = 0.5, role: Role = 'given', label?: string, start = 0.25 * PI): El2[] {
  const s = Math.sign(w) || 1, a1 = start + s * 1.5 * PI, at = (a: number): V2 => [c[0] + r * Math.cos(a), c[1] + r * Math.sin(a)];
  return [
    { k: 'arc', c, r, a0: start, a1: a1 - s * 0.2, role },
    arr(at(a1 - s * 0.45), at(a1), role, undefined, 2.5),
    ...(label ? [txt([c[0], c[1] + r + 0.38], label, role, 15)] : []),
  ];
}
/** A screw axis seen end-on (⊙): it points out of the page. */
const axisDot = (c: V2, role: Role = 'accent', label?: string): El2[] => [
  { k: 'circle', c, r: 0.2, role }, dot(c, role, label, 4),
];
/** A matrix drawn with text cells centred on `at` (world units), so hints can box single cells. */
function mat(at: V2, rows: readonly (readonly (string | number)[])[], role: Role = 'given', dx = 0.85, dy = 0.5, size = 17): El2[] {
  const R = rows.length, C = rows[0]!.length, w = (C - 1) * dx, h = (R - 1) * dy;
  const x0 = at[0] - w / 2, y0 = at[1] + h / 2, bx = w / 2 + dx * 0.55, by = h / 2 + dy * 0.6;
  const out: El2[] = [];
  rows.forEach((r, i) => r.forEach((v, j) => out.push(txt([x0 + j * dx, y0 - i * dy], typeof v === 'number' ? n(cl(v)) : v, role, size))));
  const br = (s: number): El2 => ({ k: 'polyline', role, width: 1.6, pts: [[at[0] + s * (bx - 0.12), at[1] + by], [at[0] + s * bx, at[1] + by], [at[0] + s * bx, at[1] - by], [at[0] + s * (bx - 0.12), at[1] - by]] });
  out.push(br(-1), br(1));
  return out;
}
/** World position of cell (i, j) of a matrix drawn by `mat`. */
const cellAt = (at: V2, R: number, C: number, i: number, j: number, dx = 0.85, dy = 0.5): V2 => [at[0] - ((C - 1) * dx) / 2 + j * dx, at[1] + ((R - 1) * dy) / 2 - i * dy];
/** A vertical divider and a frame at P0 for "drawn in B's axes" panels. */
const panel = (P0: V2, label: string, xDiv: number): El2[] => [
  seg([xDiv, VIEW[1] + 0.2], [xDiv, VIEW[3] - 0.2], 'fixed', true, 1.5),
  fr(pose(0, P0[0], P0[1]), 'given', undefined, 0.8),
  txt([P0[0], VIEW[3] - 0.45], label, 'given', 15),
];
/** A card that shows one or two lines of text (formulas, 6-vectors). */
const card = (...lines: string[]): Scene2 => scene2([-3, -1.4, 3, 1.4], ...lines.map((t, k) => txt([0, ((lines.length - 1) / 2 - k) * 0.95], t, 'accent', 22)));
/** Shuffle option kinds; kind 0 is the right one. */
const order = (r: Rng, k: number) => r.shuffle(Array.from({ length: k }, (_, i) => i));

// ───────────── 3D drawing helpers ─────────────
const I4: Mat = homog(rotZ(0), [0, 0, 0]);
const E: Record<'x' | 'y' | 'z', V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const axR = (ax: 'x' | 'y' | 'z', a: number) => (ax === 'x' ? rotX(a) : ax === 'y' ? rotY(a) : rotZ(a));
const add3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (a: readonly number[], s: number): V3 => [a[0]! * s, a[1]! * s, a[2]! * s];
const cl3 = (a: readonly number[]): V3 => [cl(a[0]!), cl(a[1]!), cl(a[2]!)];
const arr3 = (from: V3, to: V3, role: Role = 'given', label?: string, width = 3): El3 => ({ k: 'arrow3', from, to, role, width, ...(label ? { label } : {}) });
const t3 = (at: V3, text: string, role: Role = 'given'): El3 => ({ k: 'text3', at, text, role });
/** A spin arrow (¾ circle) around the line through c along d; right-handed for w > 0. */
function spin3(c: V3, d: V3, w: number, r = 0.45, role: Role = 'accent'): El3[] {
  const u = normalize(d), helper = Math.abs(u[2]!) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const e1 = normalize(cross(helper, u)), e2 = cross(u, e1), s = Math.sign(w) || 1;
  const at = (a: number): V3 => add3(c, add3(sc3(e1, r * Math.cos(a)), sc3(e2, r * Math.sin(a))));
  const end = s * 1.5 * PI;
  return [
    { k: 'path3', pts: Array.from({ length: 19 }, (_, k) => at((end - s * 0.25) * k / 18)), role },
    arr3(at(end - s * 0.5), at(end), role, undefined, 3),
  ];
}
const cam = (distance: number, target: V3, yaw = -0.9, pitch = 0.45): Scene3['view'] => ({ distance, target, yaw, pitch });

// ═════════════════════════ screws and twists ═════════════════════════

/** Zero-pitch screw about a vertical axis through q: draw v = −ω × q. */
const s2tDrawV = defineProbe<{ q: V2; w: number }, V2>({
  id: 'rigid.screw-to-twist/draw-v', concept: 'rigid.screw-to-twist', pattern: 'place-vector', prompt: 'Draw v for this hinge screw.', difficulty: 3,
  generate: (r) => { let q: V2; do q = [r.int(-3, 3), r.int(-2, 2)]; while (lenP(q) < 1.4); return { q, w: r.sign() }; },
  scene: ({ q, w }) => grid2(
    fr(pose(0, 0, 0), 'fixed', 'S'),
    ...axisDot(q, 'accent', 'q'), ...spin2(q, w, 0.55, 'accent'),
    txt([-5.2, 3.0], 'ξ = (v, ω)', 'given', 22), txt([-5.2, 2.25], `ω = (0, 0, ${n(w)})`, 'given', 16), txt([-5.2, 1.65], 'pitch 0', 'given', 16),
  ),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ q, w }) => clP(mulP(wx(w, q), -1)),
  tolerance: 0.2,
  reveal: ({ q, w }) => [truthArrow([0, 0], clP(mulP(wx(w, q), -1)), 'v = −ω×q')],
  hints: ({ q, w }) => {
    const v = mulP(wx(w, q), -1), u = unitP(v);
    return [
      [ring([0, 0], 0.4), note([0.2, -0.75], 'O rides along', 14)],
      [seg(q, [0, 0], 'hint', true), nudge([0, 0], mulP(u, 0.9), w > 0 ? '⟲ carries O' : '⟳ carries O')],
      [seg(mulP(u, -3.5), mulP(u, 3.5), 'hint', true), note([-5.2, 0.9], `|v| = |q| ≈ ${n(lenP(q), 1)}`, 15)],
      [note([-5.2, 0.2], `ω × q = ${fmtV(wx(w, q))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { q, w }) => near(p, wx(w, q)), hint: () => [note([-5.2, -0.6], 'v = −ω × q', 16)] },
    { test: (p, { q }) => near(p, q) || near(p, mulP(q, -1)), hint: () => [note([-5.2, -0.6], 'v ⟂ q', 16)] },
  ],
});

/** A body slides along one axis: pick its twist (v, 0). */
const s2tSlide = defineProbe<{ ax: 'x' | 'y' | 'z'; s: number; d: number; ord: number[] }, number>({
  id: 'rigid.screw-to-twist/pick-slide', concept: 'rigid.screw-to-twist', pattern: 'pick-picture', prompt: 'Which twist is this pure slide?', difficulty: 2,
  generate: (r) => ({ ax: r.pick(['x', 'y', 'z'] as const), s: r.sign(), d: r.pick([1, 2]), ord: order(r, 4) }),
  scene: ({ ax, s, d }) => {
    const u = sc3(E[ax], s), c: V3 = [0.6, 0.6, 0.5];
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.9, role: 'fixed', label: 'S' },
      { k: 'box3', g: homog(rotZ(0), c), half: [0.3, 0.3, 0.3], role: 'given', opacity: 0.3 },
      { k: 'box3', g: homog(rotZ(0), add3(c, sc3(u, 0.6))), half: [0.3, 0.3, 0.3], role: 'fixed', opacity: 0.12 },
      arr3(c, add3(c, sc3(u, 1.3)), 'accent', `speed ${d}`, 4),
      t3([-1.3, 1.5, 1.6], 'no turning'),
    ], cam(6.5, [0.3, 0.3, 0.4]));
  },
  widget: ({ ax, s, d, ord }) => {
    const u = sc3(E[ax], s * d), other = sc3(E[ax === 'x' ? 'y' : ax === 'y' ? 'z' : 'x'], s * d), z: V3 = [0, 0, 0];
    const kinds: [V3, V3][] = [[u, z], [z, u], [other, z], [u, u]];
    return { k: 'choice', options: ord.map((k) => card(`v = ${fmtV(kinds[k]![0])}`, `ω = ${fmtV(kinds[k]![1])}`)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ ax, s, d }) => [t3([0.6, 0.6, 2.0], `ξ = (${fmtV(sc3(E[ax], s * d))}, 0)`, 'truth')],
  hints: ({ ax, s }) => [
    [ring3([0.6, 0.6, 0.5], 0.5)],
    [note3([0.6, 0.6, 1.4], 'turning part ω = 0')],
    [nudge3([0.6, 0.6, 0.5], add3([0.6, 0.6, 0.5], sc3(E[ax], s * 0.9)), `along ${s > 0 ? '+' : '−'}${ax}`)],
    [note3([-1.3, 1.5, 1.1], 'slide sits in v')],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1, hint: () => [note3([-1.3, 1.5, 0.6], 'ω is for turning')] },
    { test: (p, { ord }) => ord[p] === 3, hint: () => [note3([-1.3, 1.5, 0.6], 'it does not turn')] },
  ],
});

/** Screw about a vertical axis through q with pitch h: place the tip of v = −ω × q + hω. */
const s2tScrewV = defineProbe<{ q: V3; s: number; h: number }, V3>({
  id: 'rigid.screw-to-twist/screw-v', concept: 'rigid.screw-to-twist', pattern: 'place-point', prompt: 'Place the tip of v.', difficulty: 3,
  generate: (r) => { let q: V3; do q = [r.int(-1, 1), r.int(-1, 1), 0]; while (q[0] === 0 && q[1] === 0); return { q, s: r.sign(), h: r.pick([0.5, 1, -0.5]) }; },
  scene: ({ q, s, h }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.7, role: 'fixed', label: 'S' },
    { k: 'axis3', point: q, dir: [0, 0, 1], length: 3.4, role: 'accent' },
    { k: 'point3', at: q, role: 'accent', size: 0.06, label: 'q' },
    arr3(add3(q, [0, 0, 0.9]), add3(q, [0, 0, 0.9 + 0.8 * s]), 'accent', 'ω', 3),
    ...spin3(add3(q, [0, 0, 0.5]), [0, 0, s], 1, 0.35),
    t3(add3(q, [0, 0, 1.9]), `pitch h = ${n(h)}`, 'accent'),
  ], cam(6, [0, 0, 0.4], -0.75, 0.5)),
  widget: () => ({ k: 'point3', start: [0, 0, 1.6], snap: 0.05 }),
  truth: ({ q, s, h }) => cl3([s * q[1], -s * q[0], s * h]),
  tolerance: 0.2,
  reveal: ({ q, s, h }) => [arr3([0, 0, 0], cl3([s * q[1], -s * q[0], s * h]), 'truth', 'v')],
  hints: ({ q, s, h }) => {
    const inPlane: V3 = [s * q[1], -s * q[0], 0];
    return [
      [ring3([0, 0, 0], 0.3)],
      [nudge3([0, 0, 0], sc3(inPlane, 0.6 / norm(inPlane)), 'turn part')],
      [nudge3([0, 0, 0], [0, 0, 0.6 * Math.sign(s * h)], 'slide part hω')],
      [arr3([0, 0, 0], inPlane, 'hint', '−ω×q')],
    ];
  },
  misconceptions: [
    { test: (p, { q, s }) => near(p, [s * q[1], -s * q[0], 0]), hint: () => [note3([0, 0, 2.2], 'add hω')] },
    { test: (p, { q, s, h }) => near(p, [-s * q[1], s * q[0], s * h]), hint: () => [note3([0, 0, 2.2], 'v = −ω × q + hω')] },
  ],
});

/** Given (v, ω) in the plane, where does the screw axis cross? q = ω × v / |ω|². */
const t2sAxis = defineProbe<{ v: V2; w: number }, V2>({
  id: 'rigid.twist-to-screw/axis-point', concept: 'rigid.twist-to-screw', pattern: 'place-point', prompt: 'Where does the screw axis cross?', difficulty: 3,
  generate: (r) => { let v: V2; do v = [r.int(-3, 3), r.int(-3, 3)]; while (lenP(v) < 1 || Math.abs(v[0]) > 3 || lenP(v) > 3.6); return { v, w: r.pick([1, -1, 2, -2]) }; },
  scene: ({ v, w }) => grid2(
    fr(pose(0, 0, 0), 'fixed', 'S'),
    arr([0, 0], v, 'accent', 'v', 3),
    txt([-5.2, 3.0], `v = (${n(v[0])}, ${n(v[1])}, 0)`, 'given', 18), txt([-5.2, 2.35], `ω = (0, 0, ${n(w)})`, 'given', 18),
  ),
  widget: () => ({ k: 'point', start: [5, -2.5], snap: 0.5 }),
  truth: ({ v, w }) => clP(mulP(perp(v), 1 / w)),
  tolerance: 0.2,
  reveal: ({ v, w }) => [...axisDot(clP(mulP(perp(v), 1 / w)), 'truth', 'axis'), seg(clP(mulP(perp(v), 1 / w)), [0, 0], 'truth', true)],
  hints: ({ v, w }) => {
    const u = unitP(perp(v)), R = lenP(v) / Math.abs(w);
    return [
      [ring([0, 0], 0.4), note([1.4, -0.7], 'O moves along v', 14)],
      [note([-5.2, 1.6], 'axis ⟂ v', 16), nudge(mulP(v, 0.5), addP(mulP(v, 0.5), mulP(u, Math.sign(w) * 0.9)))],
      [seg(mulP(u, -3.4), mulP(u, 3.4), 'hint', true)],
      [{ k: 'circle', c: [0, 0], r: R, role: 'hint' }, note([-5.2, 0.9], `|q| = |v|/|ω| = ${n(R, 2)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { v, w }) => near(p, mulP(perp(v), -1 / w)), hint: () => [note([-5.2, 0.1], 'spin must carry O along v', 14)] },
    { test: (p, { v }) => Math.abs(p[0] * v[1] - p[1] * v[0]) < 0.3 && lenP(p) > 0.3, hint: () => [note([-5.2, 0.1], 'axis ⟂ v', 16)] },
  ],
});

/** Set the pitch ωᵀv / |ω|² of a twist drawn as two arrows. */
const t2sPitch = defineProbe<{ ax: 'x' | 'y' | 'z'; m: number; v: V3 }, number>({
  id: 'rigid.twist-to-screw/set-pitch', concept: 'rigid.twist-to-screw', pattern: 'set-value', prompt: 'What is the pitch of this twist?', difficulty: 3,
  generate: (r) => {
    const ax = r.pick(['x', 'y', 'z'] as const), m = r.pick([1, 2]), v: number[] = [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)];
    const k = ax === 'x' ? 0 : ax === 'y' ? 1 : 2; v[k] = r.sign() * r.int(1, 2);
    return { ax, m, v: v3(v) };
  },
  scene: ({ ax, m, v }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.6, role: 'fixed' },
    { k: 'axis3', point: [0, 0, 0], dir: E[ax], length: 4.5, role: 'fixed' },
    arr3([0, 0, 0], sc3(E[ax], m), 'accent', 'ω', 4),
    arr3([0, 0, 0], v, 'given', 'v', 4),
    t3([-1.6, 1.6, 2.1], `v = ${fmtV(v)}`), t3([-1.6, 1.6, 1.7], `ω = ${fmtV(sc3(E[ax], m))}`),
  ], cam(6.2, [0, 0, 0.4])),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ ax, m, v }) => dot3(sc3(E[ax], m), v) / (m * m),
  reveal: ({ ax, m, v }) => [t3([-1.6, 1.6, 1.3], `h = ${n(dot3(sc3(E[ax], m), v) / (m * m))}`, 'truth')],
  hints: ({ ax, m, v }) => {
    const foot = sc3(E[ax], dot3(E[ax], v));
    return [
      [ring3(sc3(E[ax], m), 0.25)],
      [note3([-1.6, 1.6, 1.3], 'only v along ω counts')],
      [{ k: 'segment3', a: v, b: foot, role: 'hint', dash: true }, { k: 'point3', at: foot, role: 'hint', size: 0.07 }],
      [note3([-1.6, 1.6, 0.9], `ω·v = ${n(dot3(sc3(E[ax], m), v))}, |ω|² = ${m * m}`)],
    ];
  },
  misconceptions: [
    { test: (p, { ax, m, v }) => m === 2 && Math.abs(p - dot3(sc3(E[ax], m), v)) < 0.01, hint: () => [note3([-1.6, 1.6, 0.5], 'divide by |ω|²')] },
    { test: (p, { ax, m, v }) => Math.abs(p + dot3(sc3(E[ax], m), v) / (m * m)) < 0.01, hint: () => [note3([-1.6, 1.6, 0.5], 'check the sign')] },
  ],
});
function dot3(a: readonly number[], b: readonly number[]) { return a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]!; }

/** ω = 0: the screw is a slide along v with magnitude |v|. Pick axis + magnitude. */
const t2sSlide = defineProbe<{ v: V2; ord: number[] }, number>({
  id: 'rigid.twist-to-screw/pure-slide', concept: 'rigid.twist-to-screw', pattern: 'pick-picture', prompt: 'ω = 0: which screw is it?', difficulty: 2,
  generate: (r) => { const a = r.pick([3, 4]); return { v: [r.sign() * a, r.sign() * (7 - a)], ord: order(r, 4) }; },
  scene: ({ v }) => scene2([-9, -4.6, 9, 4.6], { k: 'grid', step: 1, role: 'fixed' },
    fr(pose(0, 0, 0), 'fixed', 'S'), arr([0, 0], v, 'accent', 'v', 3),
    txt([-6.5, 3.8], `v = (${n(v[0])}, ${n(v[1])}, 0)`, 'given', 18), txt([-6.5, 3.1], 'ω = (0, 0, 0)', 'given', 18)),
  widget: ({ v, ord }) => {
    const u = unitP(v), pp = perp(u), M = Math.abs(v[0]) + Math.abs(v[1]);
    const line = (d: V2): El2 => ({ k: 'segment', a: mulP(d, -2.6), b: mulP(d, 2.6), role: 'accent', dash: true, width: 2.5 });
    const kinds: El2[][] = [
      [line(u), arr([0, 0], mulP(u, 1.6), 'accent'), txt([2.0, -1.4], 'M = 5', 'given', 20)],
      [line(u), arr([0, 0], mulP(u, 1.6), 'accent'), txt([2.0, -1.4], `M = ${M}`, 'given', 20)],
      [line(pp), arr([0, 0], mulP(pp, 1.6), 'accent'), txt([2.0, -1.4], 'M = 5', 'given', 20)],
      [...axisDot([0, 0]), ...spin2([0, 0], 1, 0.7, 'accent'), txt([2.0, -1.4], 'M = 5', 'given', 20)],
    ];
    return { k: 'choice', options: ord.map((k) => scene2([-3.4, -2.2, 3.4, 2.2], fr(pose(0, 0, 0), 'fixed', undefined, 0.5), ...kinds[k]!)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ v }) => [seg(mulP(unitP(v), -6), mulP(unitP(v), 6), 'truth', true), truthText([5.5, -3.6], 'slide, M = 5')],
  hints: ({ v }) => [
    [box([-6.5, 3.1], 3.4, 0.6)],
    [note([-6.5, 2.3], 'no turning: a slide')],
    [nudge(mulP(unitP(v), 1.5), mulP(unitP(v), 3.2), 'along v')],
    [note([-6.5, 1.5], `|v| = √(${v[0] * v[0]} + ${v[1] * v[1]})`)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1, hint: () => [note([-6.5, 0.7], 'length, not |a| + |b|', 15)] },
    { test: (p, { ord }) => ord[p] === 3, hint: () => [note([-6.5, 0.7], 'ω = 0: nothing turns', 15)] },
  ],
});

/** Hinge or slider: which path and pitch go with it? */
const jsPitch = defineProbe<{ hinge: boolean; ord: number[] }, number>({
  id: 'rigid.joint-screws/pick-pitch', concept: 'rigid.joint-screws', pattern: 'pick-picture', prompt: 'Which motion and pitch fit this joint?', difficulty: 1,
  generate: (r) => ({ hinge: r() < 0.5, ord: order(r, 4) }),
  scene: ({ hinge }) => hinge
    ? scene2(VIEW,
      { k: 'polyline', pts: [[-3, -2.4], [-1, -2.4], [-1, -1.6], [-3, -1.6]], closed: true, fill: true, role: 'fixed' },
      { k: 'arm', pts: [[-2, -1.6], [-2, 0], [1.2, 1.6]], role: 'given' },
      ...spin2([-2, 0], 1, 0.75, 'accent'), txt([-4.3, 0.4], 'hinge', 'accent', 22))
    : scene2(VIEW,
      { k: 'polyline', pts: [[-5, -0.25], [5, -0.25], [5, 0.25], [-5, 0.25]], closed: true, fill: true, role: 'fixed' },
      { k: 'polyline', pts: [[-1, -0.6], [1, -0.6], [1, 0.6], [-1, 0.6]], closed: true, fill: true, role: 'given' },
      arr([1.2, 1.1], [3.4, 1.1], 'accent'), arr([-1.2, 1.1], [-3.4, 1.1], 'accent'), txt([0, 2.2], 'slider', 'accent', 22)),
  widget: ({ hinge, ord }) => {
    const circle = (): El2[] => [{ k: 'circle', c: [0, 0], r: 1.1, role: 'accent' }, dot([1.1, 0], 'given')];
    const line = (): El2[] => [seg([-2.4, 0], [2.4, 0], 'accent', false, 2.5), dot([0, 0], 'given')];
    const helix = (): El2[] => [{ k: 'param', f: (s) => [-2.4 + 4.8 * s, 0.8 * Math.sin(s * 6 * PI)], from: 0, to: 1, role: 'accent', width: 2.5 }];
    const lab = (t: string): El2 => txt([0, -1.75], t, 'given', 20);
    const kinds: El2[][] = [
      hinge ? [...circle(), lab('h = 0')] : [...line(), lab('h = ∞')],
      hinge ? [...line(), lab('h = ∞')] : [...circle(), lab('h = 0')],
      [...helix(), lab('h = 0.5')],
      hinge ? [...line(), lab('h = 0')] : [...circle(), lab('h = ∞')],
    ];
    return { k: 'choice', options: ord.map((k) => scene2([-3, -2.3, 3, 1.6], ...kinds[k]!)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ hinge }) => [truthText([4, -2.8], hinge ? 'circle, h = 0' : 'line, h = ∞', 22)],
  hints: ({ hinge }) => [
    [ring(hinge ? [-2, 0] : [0, 0], 0.9)],
    [note([4, 2.8], hinge ? 'it only turns' : 'it only slides', 18)],
    [hinge ? { k: 'circle', c: [-2, 0], r: 3.58, role: 'hint' } : seg([-6, 1.8], [6, 1.8], 'hint', true), note([4, 2.1], 'path of a point', 16)],
    [note([4, 1.3], 'h = slide ÷ turn', 18), note([4, 0.6], hinge ? 'slide = 0' : 'turn = 0', 18)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 3, hint: ({ hinge }) => [note([4, -0.3], hinge ? 'turning only: h = 0' : 'sliding only: h = ∞', 16)] },
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note([4, -0.3], 'a helix both turns and slides', 15)] },
  ],
});

/** A twist with ‖ω‖ = k (or ‖v‖ = k when ω = 0): which scale makes it a unit twist? */
const jsUnit = defineProbe<{ k: number; rev: boolean; dir: V2 }, number>({
  id: 'rigid.joint-screws/unit-scale', concept: 'rigid.joint-screws', pattern: 'set-value', prompt: 'Scale by what to make it unit?', difficulty: 2,
  generate: (r) => ({ k: r.pick([2, 4, 5, 0.5, 2.5]), rev: r() < 0.6, dir: r.pick([[1, 0], [0, 1], [-1, 0]] as V2[]) }),
  scene: ({ k, rev, dir }) => {
    const o: V2 = [-1, -1.5], tip = addP(o, mulP(dir, k));
    return grid2(
      arr(o, tip, 'accent', rev ? 'ω' : 'v', 3.5),
      { k: 'circle', c: o, r: 1, role: 'fixed', dash: true }, txt(addP(o, [0.0, -1.35]), 'unit circle', 'fixed', 14),
      txt([-5, 3.0], rev ? 'hinge twist' : 'slider twist', 'given', 20),
      txt([-5, 2.3], rev ? `‖ω‖ = ${n(k)}` : `ω = 0, ‖v‖ = ${n(k)}`, 'given', 18),
      txt([3.6, 3.0], 'ξ → s ξ', 'given', 22),
    );
  },
  widget: () => ({ k: 'value', min: 0, max: 2.5, step: 0.05, start: 1, display: 'slider' }),
  truth: ({ k }) => cl(1 / k),
  tolerance: 0.026,
  reveal: ({ k, dir }) => [arr([-1, -1.5], addP([-1, -1.5], dir), 'truth', 'unit', 4), truthText([3.6, 2.2], `s = 1/${n(k)} = ${n(1 / k)}`)],
  hints: ({ k, rev, dir }) => [
    [ring(addP([-1, -1.5], mulP(dir, k)), 0.4)],
    [note([3.6, 1.4], k > 1 ? 'shrink it' : 'stretch it', 18)],
    [note([3.6, 0.7], rev ? 'want ‖ω‖ = 1' : 'want ‖v‖ = 1', 16)],
    [note([3.6, 0.0], `s × ${n(k)} = 1`, 18)],
  ],
  misconceptions: [
    { test: (p, { k }) => Math.abs(p - k) < 0.03 && k !== 1, hint: () => [note([3.6, -0.8], 'divide, don’t multiply', 15)] },
  ],
});

/** Unit hinge twist about q, θ in radians: where does the link frame end up? */
const jsTurn = defineProbe<{ q: V2; a: number; th: number; t0: number }, Pose2>({
  id: 'rigid.joint-screws/turn-link', concept: 'rigid.joint-screws', pattern: 'place-frame', prompt: 'Turn the link by θ radians.', difficulty: 3,
  generate: (r) => ({ q: [r.int(-2, 2), r.int(-1, 0)], a: r.pick([0, 30, 60, 120, 150, 180]) * DEG, th: r.pick([1, -1, 1.5, 0.5, 2]), t0: r.pick([0, 90]) * DEG }),
  scene: ({ q, a, th, t0 }) => {
    const p = addP(q, mulP([Math.cos(a), Math.sin(a)], 2.2));
    return grid2(
      fr(pose(0, 0, 0), 'fixed', 'S', 0.6),
      { k: 'arm', pts: [q, p], role: 'given', width: 12 },
      ...axisDot(q, 'accent', 'q'),
      fr(pose(a + t0, p[0], p[1]), 'given', 'B'),
      txt([-5.2, 3.0], 'unit hinge twist', 'given', 18), txt([-5.2, 2.3], `θ = ${n(th)} rad`, 'accent', 20),
    );
  },
  widget: ({ q, a, t0 }) => { const p = addP(q, mulP([Math.cos(a), Math.sin(a)], 2.2)); return { k: 'frame', start: pose(a + t0, p[0], p[1]), snap: { pos: 0.05, ang: DEG } }; },
  truth: ({ q, a, th, t0 }) => { const p = addP(q, mulP([Math.cos(a + th), Math.sin(a + th)], 2.2)); return pose(a + t0 + th, cl(p[0]), cl(p[1])); },
  tolerance: 0.25,
  reveal: ({ q, a, th, t0 }) => { const p = addP(q, mulP([Math.cos(a + th), Math.sin(a + th)], 2.2)); return [{ k: 'arm', pts: [q, p], role: 'truth', width: 8 }, truthFrame(pose(a + t0 + th, p[0], p[1]), 'B′')]; },
  hints: ({ q, a, th }) => {
    const p = addP(q, mulP([Math.cos(a), Math.sin(a)], 2.2)), tang = mulP(perp(unitP(subP(p, q))), Math.sign(th));
    return [
      [ring(q, 0.45)],
      [nudge(p, addP(p, mulP(tang, 1.1)), th > 0 ? '⟲' : '⟳')],
      [{ k: 'arc', c: q, r: 2.2, a0: a + th - 0.2, a1: a + th + 0.2, role: 'hint' }, { k: 'arc', c: q, r: 2.2, a0: a, a1: a + th, role: 'hint', dash: true }],
      [{ k: 'arc', c: q, r: 0.9, a0: a, a1: a + Math.sign(th), role: 'hint', wedge: true }, note([-5.2, 1.5], '1 rad ≈ 57°', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { a, t0, th }) => angleDiff(p.t, a + t0 + th * DEG) < 5 * DEG, hint: () => [note([-5.2, 0.7], 'θ is in radians', 16)] },
    { test: (p, { q, a, th }) => { const p0 = addP(q, mulP([Math.cos(a), Math.sin(a)], 2.2)), o = rotP(th, p0); return Math.hypot(p.x - o[0], p.y - o[1]) < 0.3; }, hint: () => [note([-5.2, 0.7], 'turn about q, not O', 16)] },
  ],
});

/** Moving q along the axis changes nothing: the same final frame. */
const apSame = defineProbe<{ q: V3; c: number; th: number; p0: V3 }, Mat>({
  id: 'rigid.axis-point-choice/q-slides', concept: 'rigid.axis-point-choice', pattern: 'place-frame', prompt: 'Using q′ instead, where does it end?', difficulty: 3,
  generate: (r) => {
    const q: V3 = [r.int(-1, 0), r.int(-1, 0), 0];
    let p0: V3; do p0 = [q[0] + r.pick([-1, 1, 1.5]), q[1] + r.pick([-1, 0, 1]), 0.5]; while (Math.hypot(p0[0] - q[0], p0[1] - q[1]) < 0.9);
    return { q, c: r.pick([1, 1.5]), th: r.pick([90, -90, 180]), p0 };
  },
  scene: ({ q, c, th, p0 }) => {
    const g1 = mul(homog(rotZ(th * DEG), sub3(q, mulV(rotZ(th * DEG), q))), homog(rotZ(0), p0));
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'axis3', point: q, dir: [0, 0, 1], length: 4.5, role: 'accent' },
      { k: 'point3', at: q, role: 'accent', size: 0.07, label: 'q' },
      { k: 'point3', at: add3(q, [0, 0, c]), role: 'accent', size: 0.09, label: 'q′' },
      ...spin3(add3(q, [0, 0, 1.9]), [0, 0, th > 0 ? 1 : -1], 1, 0.35),
      t3(add3(q, [0, 0, 2.5]), `${th}°, h = 0`, 'accent'),
      { k: 'frame3', g: homog(rotZ(0), p0), len: 0.6, role: 'given', label: 'start' },
      { k: 'frame3', g: g1, len: 0.6, role: 'fixed', label: 'with q' },
    ], cam(7, [q[0], q[1], 0.6], -0.8, 0.55));
  },
  widget: ({ p0 }) => ({ k: 'frame3', start: homog(rotZ(0), p0) }),
  truth: ({ q, th, p0 }) => mul(homog(rotZ(th * DEG), sub3(q, mulV(rotZ(th * DEG), q))), homog(rotZ(0), p0)).map((r) => r.map(cl)),
  reveal: ({ q, th, p0 }) => [{ k: 'frame3', g: mul(homog(rotZ(th * DEG), sub3(q, mulV(rotZ(th * DEG), q))), homog(rotZ(0), p0)), len: 0.8, role: 'truth', label: 'same' }],
  hints: ({ q, c, th, p0 }) => {
    const arc = Array.from({ length: 13 }, (_, k) => cl3(add3(q, add3(mulV(rotZ((th * DEG * k) / 12), sub3(p0, q)), [0, 0, 0]))));
    return [
      [ring3(add3(q, [0, 0, c]), 0.2), ring3(q, 0.2)],
      [note3(add3(q, [0, 0, -0.5]), 'same axis line')],
      [nudge3(add3(q, [0.25, 0, 0]), add3(q, [0.25, 0, c]), 'slides along')],
      [{ k: 'path3', pts: arc, role: 'hint' }],
    ];
  },
  misconceptions: [
    { test: (p, { q, c, th, p0 }) => { const g1 = mul(homog(rotZ(th * DEG), sub3(q, mulV(rotZ(th * DEG), q))), homog(rotZ(0), p0)); return near(transOf(p), add3(transOf(g1), [0, 0, c]), 0.25); }, hint: ({ q }) => [note3(add3(q, [0, 0, 3.0]), 'q′ is on the axis')] },
  ],
});
function sub3(a: readonly number[], b: readonly number[]): V3 { return [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!]; }

/** A point on the axis just slides by hθ. */
const apOnAxis = defineProbe<{ ax: 'x' | 'y' | 'z'; s: number; h: number; th: number; p: V3 }, V3>({
  id: 'rigid.axis-point-choice/on-axis-lands', concept: 'rigid.axis-point-choice', pattern: 'place-point', prompt: 'Where does the on-axis point land?', difficulty: 2,
  generate: (r) => {
    const ax = r.pick(['x', 'y', 'z'] as const);
    const p: V3 = ax === 'z' ? [r.int(-1, 1), r.int(-1, 1), 0.2] : ax === 'x' ? [-0.8, r.int(-1, 1), 0.6] : [r.int(-1, 1), -0.8, 0.6];
    return { ax, s: 1, h: r.pick([0.3, 0.5, -0.3]), th: r.pick([PI, PI / 2, 2 * PI]), p };
  },
  scene: ({ ax, h, th, p }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'S' },
    { k: 'axis3', point: p, dir: E[ax], length: 5, role: 'accent' },
    arr3(p, add3(p, sc3(E[ax], 0.7)), 'accent', 'ω', 3),
    ...spin3(add3(p, sc3(E[ax], 1.4)), E[ax], 1, 0.35),
    { k: 'point3', at: p, role: 'given', size: 0.08, label: 'p' },
    t3([-1.8, 1.8, 2.3], `h = ${n(h)}`, 'accent'), t3([-1.8, 1.8, 1.9], `θ = ${th === PI ? 'π' : th === PI / 2 ? 'π/2' : '2π'}`, 'accent'),
  ], cam(7, [0, 0, 0.6])),
  widget: ({ ax, p }) => ({ k: 'point3', start: add3(p, ax === 'z' ? [0.7, 0, 0.4] : [0, 0, 0.8]), snap: 0.05 }),
  truth: ({ ax, h, th, p }) => cl3(add3(p, sc3(E[ax], h * th))),
  tolerance: 0.15,
  reveal: ({ ax, h, th, p }) => [{ k: 'point3', at: cl3(add3(p, sc3(E[ax], h * th))), role: 'truth', size: 0.09, label: 'p + hθω' }],
  hints: ({ ax, h, th, p }) => [
    [ring3(p, 0.25)],
    [nudge3(p, add3(p, sc3(E[ax], 0.5 * Math.sign(h))), 'slides only')],
    [{ k: 'segment3', a: add3(p, sc3(E[ax], h * th - 0.3)), b: add3(p, sc3(E[ax], h * th + 0.3)), role: 'hint', width: 6 }],
    [note3([-1.8, 1.8, 1.5], `hθ = ${n(h)} × ${n(th, 2)}`)],
  ],
  misconceptions: [
    { test: (q, { ax, h, p }) => near(q, add3(p, sc3(E[ax], h)), 0.12), hint: () => [note3([-1.8, 1.8, 1.1], 'slide = h × θ')] },
    { test: (q, { p }) => near(q, p, 0.12), hint: () => [note3([-1.8, 1.8, 1.1], 'it still slides')] },
  ],
});

/** Using an off-axis point q′ makes a different screw: place the new final frame. */
const apOff = defineProbe<{ q: V2; q2: V2; th: number; p0: Pose2 }, Pose2>({
  id: 'rigid.axis-point-choice/q-off-axis', concept: 'rigid.axis-point-choice', pattern: 'place-frame', prompt: 'Turn about q′ instead. Where now?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-3, -1), r.int(-1, 1)], q2: V2 = addP(q, [r.pick([2, 3]), r.pick([-1, 0, 1])]);
      const p0 = pose(r.pick([0, 90]) * DEG, q[0] + r.pick([-1, 1]), q[1] + r.pick([1, -1]) * 1.5), th = r.pick([90, -90, 180]) * DEG;
      const a = rotateAbout(q, th, p0), b = rotateAbout(q2, th, p0);
      if ([a, b, p0].every((f) => Math.abs(f.x) < 6.2 && Math.abs(f.y) < 3) && Math.hypot(a.x - b.x, a.y - b.y) > 1) return { q, q2, th, p0 };
    }
  },
  scene: ({ q, q2, th, p0 }) => grid2(
    ...axisDot(q, 'fixed', 'q'), ...axisDot(q2, 'accent', 'q′'),
    fr(p0, 'given', 'start'), fr(rotateAbout(q, th, p0), 'fixed', 'with q', 0.8, true),
    txt([-5, 3.0], `turn ${n(Math.round(th / DEG))}°`, 'accent', 20),
  ),
  widget: ({ p0 }) => ({ k: 'frame', start: p0, snap: { pos: 0.1, ang: 5 * DEG } }),
  truth: ({ q2, th, p0 }) => rotateAbout(q2, th, p0),
  reveal: ({ q2, th, p0 }) => [truthFrame(rotateAbout(q2, th, p0), 'about q′')],
  hints: ({ q2, th, p0 }) => {
    const rad = subP([p0.x, p0.y], q2), a0 = Math.atan2(rad[1], rad[0]), R = lenP(rad);
    return [
      [ring(q2, 0.45)],
      [nudge([p0.x, p0.y], addP([p0.x, p0.y], mulP(perp(unitP(rad)), Math.sign(th) * 1.0)), th > 0 ? '⟲' : '⟳')],
      [{ k: 'circle', c: q2, r: R, role: 'hint' }],
      [seg(q2, [p0.x, p0.y], 'hint', true), mark(addP(q2, mulP([Math.cos(a0 + th / 2), Math.sin(a0 + th / 2)], R)), 'half way')],
    ];
  },
  misconceptions: [
    { test: (p, { q, th, p0 }) => { const a = rotateAbout(q, th, p0); return Math.hypot(p.x - a.x, p.y - a.y) < 0.3; }, hint: () => [note([-5, 2.2], 'new axis, new screw', 16)] },
  ],
});
function rotateAbout(c: V2, th: number, p: Pose2): Pose2 { const o = addP(c, rotP(th, subP([p.x, p.y], c))); return pose(p.t + th, cl(o[0]), cl(o[1])); }

/** Start and end frames: find the point the move turns about (planar Chasles). */
const chCenter = defineProbe<{ c: V2; th: number; p0: Pose2 }, V2>({
  id: 'rigid.chasles/find-center', concept: 'rigid.chasles', pattern: 'place-point', prompt: 'Which point does this move turn about?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const c: V2 = [r.int(-3, 3), r.int(-2, 2)], th = r.pick([90, -90, 180, 120]) * DEG;
      const p0 = pose(r.pick([0, 45, 90, -30]) * DEG, r.int(-5, 5), r.int(-3, 2));
      const p1 = rotateAbout(c, th, p0);
      if (Math.abs(p1.x) < 5.8 && p1.y > -3.2 && p1.y < 2.6 && Math.hypot(p0.x - c[0], p0.y - c[1]) > 1.5 && Math.hypot(p0.x - p1.x, p0.y - p1.y) > 1.5) return { c, th, p0 };
    }
  },
  scene: ({ c, th, p0 }) => grid2(fr(p0, 'given', 'start'), fr(rotateAbout(c, th, p0), 'accent', 'end')),
  widget: () => ({ k: 'point', start: [6, 3], snap: 0.5 }),
  truth: ({ c }) => c,
  tolerance: 0.3,
  reveal: ({ c, th, p0 }) => [...axisDot(c, 'truth', 'axis'), { k: 'arc', c, r: Math.hypot(p0.x - c[0], p0.y - c[1]), a0: Math.atan2(p0.y - c[1], p0.x - c[0]), a1: Math.atan2(p0.y - c[1], p0.x - c[0]) + th, role: 'truth' }],
  hints: ({ c, th, p0 }) => {
    const p1 = rotateAbout(c, th, p0), a: V2 = [p0.x, p0.y], b: V2 = [p1.x, p1.y], m = mulP(addP(a, b), 0.5), d = unitP(perp(subP(b, a)));
    const xa = addP(a, [Math.cos(p0.t), Math.sin(p0.t)]), xb = addP(b, [Math.cos(p1.t), Math.sin(p1.t)]), m2 = mulP(addP(xa, xb), 0.5), d2 = unitP(perp(subP(xb, xa)));
    return [
      [ring(a, 0.4), ring(b, 0.4)],
      [seg(a, b, 'hint', true), note(addP(m, [0, 0.45]), 'same distance', 14)],
      [seg(addP(m, mulP(d, -8)), addP(m, mulP(d, 8)), 'hint')],
      [ring(xa, 0.3), ring(xb, 0.3), seg(addP(m2, mulP(d2, -8)), addP(m2, mulP(d2, 8)), 'hint', true)],
    ];
  },
  misconceptions: [
    { test: (p, { c, th, p0 }) => { const p1 = rotateAbout(c, th, p0); return near(p, [(p0.x + p1.x) / 2, (p0.y + p1.y) / 2], 0.3) && !near(c, [(p0.x + p1.x) / 2, (p0.y + p1.y) / 2], 0.3); }, hint: () => [note([-5, 3.0], 'not the midpoint', 16)] },
  ],
});

/** A screw about a drawn axis: how far did the frame slide along it? */
const chSlide = defineProbe<{ ax: 'x' | 'y' | 'z'; th: number; d: number; q: V3; p0: V3 }, number>({
  id: 'rigid.chasles/slide-distance', concept: 'rigid.chasles', pattern: 'set-value', prompt: 'How far does it slide along the axis?', difficulty: 3,
  generate: (r) => {
    const ax = r.pick(['x', 'y', 'z'] as const);
    const q: V3 = ax === 'z' ? [0, 0, 0] : [0, 0, 0.8];
    const p0: V3 = ax === 'z' ? [1, 0, 0.3] : ax === 'x' ? [-0.8, 0, 1.6] : [0, -0.8, 1.6];
    const d = r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]);
    return { ax, th: r.pick([90, -90, 180]), d, q, p0 };
  },
  scene: ({ ax, th, d, q, p0 }) => {
    const g1 = mul(expTwist(screwTwist(E[ax], q, d / (th * DEG)), th * DEG), homog(rotZ(0), p0));
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'axis3', point: q, dir: E[ax], length: 5.5, role: 'accent' },
      arr3(add3(q, sc3(E[ax], -2.4)), add3(q, sc3(E[ax], -1.7)), 'accent', `+${ax}`, 3),
      { k: 'frame3', g: homog(rotZ(0), p0), len: 0.6, role: 'given', label: 'start' },
      { k: 'frame3', g: g1, len: 0.6, role: 'accent', label: 'end' },
    ], cam(7.5, [0, 0, 0.6], -0.6, 0.4));
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ d }) => d,
  reveal: ({ ax, d, q }) => [arr3(add3(q, sc3(E[ax], 0)), add3(q, sc3(E[ax], d)), 'truth', `slide ${n(d)}`, 5)],
  hints: ({ ax, th, d, q, p0 }) => {
    const g1 = mul(expTwist(screwTwist(E[ax], q, d / (th * DEG)), th * DEG), homog(rotZ(0), p0)), p1 = transOf(g1);
    const foot = (p: readonly number[]) => add3(q, sc3(E[ax], dot3(sub3(p, q), E[ax])));
    return [
      [ring3(p0, 0.2), ring3(p1, 0.2)],
      [nudge3(add3(q, sc3(E[ax], 1.6)), add3(q, sc3(E[ax], 2.3)), 'count along +')],
      [{ k: 'segment3', a: p0, b: foot(p0), role: 'hint', dash: true }, { k: 'segment3', a: p1, b: foot(p1), role: 'hint', dash: true }],
      [{ k: 'point3', at: foot(p0), role: 'hint', size: 0.08 }, { k: 'point3', at: foot(p1), role: 'hint', size: 0.08 }, note3(add3(foot(p0), [0, 0, -0.35]), 'compare feet')],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => Math.abs(p + d) < 0.01, hint: ({ ax, q }) => [note3(add3(q, sc3(E[ax], -2.0)), 'sign: along +axis')] },
  ],
});

/** Which displacement is a pure slide (infinite pitch)? */
const chInfinite = defineProbe<{ shift: V2[]; turn: number[]; t0: number; ord: number[] }, number>({
  id: 'rigid.chasles/infinite-pitch', concept: 'rigid.chasles', pattern: 'pick-picture', prompt: 'Which move needs infinite pitch?', difficulty: 2,
  generate: (r) => ({
    shift: Array.from({ length: 4 }, () => [r.pick([-2, -1.5, 1.5, 2]), r.pick([-1, 0, 1])] as V2),
    turn: [0, r.pick([90, -90]), 180, r.pick([45, -45])],
    t0: r.pick([0, 30, 90]),
    ord: order(r, 4),
  }),
  scene: () => grid2(
    txt([0, 2.5], 'h = slide ÷ turn', 'given', 28),
    { k: 'param', f: (s) => [-4 + 8 * s, -0.8 + 0.6 * Math.sin(s * 8 * PI)], from: 0, to: 1, role: 'fixed', width: 2 },
    txt([0, -2.2], 'h = ∞ ?', 'accent', 24),
  ),
  widget: ({ shift, turn, t0, ord }) => ({
    k: 'choice', options: ord.map((k) => {
      const a = pose(t0 * DEG, -0.9, -0.4), b = pose((t0 + turn[k]!) * DEG, -0.9 + shift[k]![0] + 0.9, -0.4 + shift[k]![1] + 0.2);
      return scene2([-3, -2, 3, 2], fr(a, 'given', undefined, 0.9), fr(b, 'accent', undefined, 0.9));
    }),
  }),
  truth: ({ ord }) => ord.indexOf(0),
  reveal: () => [truthText([0, -3.0], "no turn: slide")],
  hints: () => [
    [box([0, 2.5], 5.6, 0.8)],
    [note([4.5, 1.2], 'turn = 0 → h = ∞', 16)],
    [note([4.5, 0.4], 'compare the axes', 16)],
    [note([4.5, -0.4], 'x stays parallel', 16)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note([-4.5, -3.0], 'half turn ≠ no turn', 16)] },
  ],
});

// @@MORE@@

export const probes = [
  s2tDrawV, s2tSlide, s2tScrewV,
  t2sAxis, t2sPitch, t2sSlide,
  jsPitch, jsUnit, jsTurn,
  apSame, apOnAxis, apOff,
  chCenter, chSlide, chInfinite,
];
void [hat, invSE3, applySE3, scramble, truthPoint, invApplyP, applyP, adP, g3, dot, P, mark];
