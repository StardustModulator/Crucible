// Rigid motion IV: screws ↔ twists, velocities (ωˢ, ωᵇ, Vˢ, Vᵇ), adjoints, chains and wrenches.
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
const axisDot = (c: V2, role: Role = 'given', label?: string): El2[] => [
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
const card = (...lines: string[]): Scene2 => scene2([-3, -1.4, 3, 1.4], ...lines.map((t, k) => txt([0, ((lines.length - 1) / 2 - k) * 0.95], t, 'given', 22)));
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
function spin3(c: V3, d: V3, w: number, r = 0.45, role: Role = 'given'): El3[] {
  const u = normalize(d), helper = Math.abs(u[2]!) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const e1 = normalize(cross(helper, u)), e2 = cross(u, e1), s = Math.sign(w) || 1;
  const at = (a: number): V3 => add3(c, add3(sc3(e1, r * Math.cos(a)), sc3(e2, r * Math.sin(a))));
  const end = s * 1.5 * PI;
  return [
    { k: 'path3', pts: Array.from({ length: 19 }, (_, k) => at((end - s * 0.25) * k / 18)), role },
    arr3(at(end - s * 0.75), at(end), role, undefined, 4),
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
    ...axisDot(q, 'given', 'q'), ...spin2(q, w, 0.55, 'given'),
    txt([-5.2, 3.0], 'ξ = (v, ω)', 'given', 22), txt([-5.2, 2.25], `ω = (0, 0, ${n(w)})`, 'given', 16), txt([-5.2, 1.65], 'pitch 0', 'given', 16),
  ),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ q, w }) => clP(mulP(wx(w, q), -1)),
  tolerance: 0.2,
  reveal: ({ q, w }) => [truthArrow([0, 0], clP(mulP(wx(w, q), -1)), 'v = −ω×q')],
  hints: ({ q, w }) => {
    const v = mulP(wx(w, q), -1), u = unitP(v);
    return [
      [ring([0, 0], 0.4), note([-5.2, 0.9], 'v = velocity at O', 15)],
      [seg(q, [0, 0], 'hint', true), nudge([0, 0], mulP(u, 0.9)), note([-5.2, 0.25], w > 0 ? '⟲ about q carries O' : '⟳ about q carries O', 15)],
      [seg(mulP(u, -3.5), mulP(u, 3.5), 'hint', true), note([-5.2, -0.4], `|v| = |q| ≈ ${n(lenP(q), 1)}`, 15)],
      [note([-5.2, -1.05], `ω × q = ${fmtV(wx(w, q))}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { q, w }) => near(p, wx(w, q)), hint: () => [note([-5.2, -1.7], 'v = −ω × q', 16)] },
    { test: (p, { q }) => near(p, q) || near(p, mulP(q, -1)), hint: () => [note([-5.2, -1.7], 'v ⟂ q', 16)] },
  ],
});

/** A body slides along one axis: pick its twist (v, 0). */
const s2tSlide = defineProbe<{ ax: 'x' | 'y' | 'z'; s: number; d: number; ord: number[] }, number>({
  id: 'rigid.screw-to-twist/pick-slide', concept: 'rigid.screw-to-twist', pattern: 'pick-picture', prompt: 'Which twist is this pure slide?', difficulty: 2,
  generate: (r) => ({ ax: r.pick(['x', 'y', 'z'] as const), s: r.sign(), d: r.pick([1, 2]), ord: order(r, 4) }),
  scene: ({ ax, s, d }) => {
    const u = sc3(E[ax], s), c: V3 = [1, 1, 0.35];
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.9, role: 'fixed', label: 'S' },
      { k: 'box3', g: homog(rotZ(0), c), half: [0.3, 0.3, 0.3], role: 'given', opacity: 0.3 },
      { k: 'box3', g: homog(rotZ(0), add3(c, sc3(u, 0.6))), half: [0.3, 0.3, 0.3], role: 'fixed', opacity: 0.12 },
      arr3(add3(c, sc3(u, 0.35)), add3(c, sc3(u, 1.5)), 'given', `speed ${d}`, 4),
      t3([1, 1, 1.4], 'no turning'),
    ], cam(6, [0.7, 0.7, 0.4]));
  },
  widget: ({ ax, s, d, ord }) => {
    const u = sc3(E[ax], s * d), other = sc3(E[ax === 'x' ? 'y' : ax === 'y' ? 'z' : 'x'], s * d), z: V3 = [0, 0, 0];
    const kinds: [V3, V3][] = [[u, z], [z, u], [other, z], [u, u]];
    return { k: 'choice', options: ord.map((k) => card(`v = ${fmtV(kinds[k]![0])}`, `ω = ${fmtV(kinds[k]![1])}`)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ ax, s, d }) => [t3([1, 1, 1.9], `ξ = (${fmtV(sc3(E[ax], s * d))}, 0)`, 'truth')],
  hints: ({ ax, s }) => [
    [ring3([1, 1, 0.35], 0.45)],
    [note3([-0.8, 1.2, 1.4], 'turning part ω = 0')],
    [nudge3([1, 1, 0.35], add3([1, 1, 0.35], sc3(E[ax], s * 0.9)), `along ${s > 0 ? '+' : '−'}${ax}`)],
    [note3([-0.8, 1.2, 1.0], 'slide sits in v')],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1, hint: () => [note3([-0.8, 1.2, 0.6], 'ω is for turning')] },
    { test: (p, { ord }) => ord[p] === 3, hint: () => [note3([-0.8, 1.2, 0.6], 'it does not turn')] },
  ],
});

/** Screw about a vertical axis through q with pitch h: place the tip of v = −ω × q + hω. */
const s2tScrewV = defineProbe<{ q: V3; s: number; h: number }, V3>({
  id: 'rigid.screw-to-twist/screw-v', concept: 'rigid.screw-to-twist', pattern: 'place-point', prompt: 'Place the tip of v.', difficulty: 3,
  generate: (r) => { let q: V3; do q = [r.int(-1, 1), r.int(-1, 1), 0]; while (q[0] === 0 && q[1] === 0); return { q, s: r.sign(), h: r.pick([0.5, 1, -0.5]) }; },
  scene: ({ q, s, h }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.7, role: 'fixed', label: 'S' },
    { k: 'axis3', point: q, dir: [0, 0, 1], length: 3.4, role: 'given' },
    { k: 'point3', at: q, role: 'given', size: 0.06, label: 'q' },
    arr3(add3(q, [0, 0, 0.9]), add3(q, [0, 0, 0.9 + 0.8 * s]), 'given', 'ω', 3),
    ...spin3(add3(q, [0, 0, 0.5]), [0, 0, s], 1, 0.35),
    t3(add3(q, [0, 0, 1.9]), `pitch h = ${n(h)}`, 'given'),
  ], cam(5, [0, 0, 0.4], -0.75, 0.45)),
  widget: () => ({ k: 'point3', start: [1.3, -1.3, 1.0], snap: 0.05 }),
  truth: ({ q, s, h }) => cl3([s * q[1], -s * q[0], s * h]),
  tolerance: 0.2,
  reveal: ({ q, s, h }) => [arr3([0, 0, 0], cl3([s * q[1], -s * q[0], s * h]), 'truth', 'v')],
  hints: ({ q, s, h }) => {
    const inPlane: V3 = [s * q[1], -s * q[0], 0];
    return [
      [ring3([0, 0, 0], 0.18), note3([0, 0, -0.35], 'v lives at O')],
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
    arr([0, 0], v, 'given', 'v', 3),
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
    arr3([0, 0, 0], sc3(E[ax], m), 'given', 'ω', 4),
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
    fr(pose(0, 0, 0), 'fixed', 'S'), arr([0, 0], v, 'given', 'v', 3),
    txt([-6.5, 3.8], `v = (${n(v[0])}, ${n(v[1])}, 0)`, 'given', 18), txt([-6.5, 3.1], 'ω = (0, 0, 0)', 'given', 18)),
  widget: ({ v, ord }) => {
    const u = unitP(v), pp = perp(u), M = Math.abs(v[0]) + Math.abs(v[1]);
    const line = (d: V2): El2 => ({ k: 'segment', a: mulP(d, -2.6), b: mulP(d, 2.6), role: 'given', dash: true, width: 2.5 });
    const kinds: El2[][] = [
      [line(u), arr([0, 0], mulP(u, 1.6), 'given'), txt([2.0, -1.4], 'M = 5', 'given', 20)],
      [line(u), arr([0, 0], mulP(u, 1.6), 'given'), txt([2.0, -1.4], `M = ${M}`, 'given', 20)],
      [line(pp), arr([0, 0], mulP(pp, 1.6), 'given'), txt([2.0, -1.4], 'M = 5', 'given', 20)],
      [...axisDot([0, 0]), ...spin2([0, 0], 1, 0.7, 'given'), txt([2.0, -1.4], 'M = 5', 'given', 20)],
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
      ...spin2([-2, 0], 1, 0.75, 'given'), txt([-4.3, 0.4], 'hinge', 'given', 22))
    : scene2(VIEW,
      { k: 'polyline', pts: [[-5, -0.25], [5, -0.25], [5, 0.25], [-5, 0.25]], closed: true, fill: true, role: 'fixed' },
      { k: 'polyline', pts: [[-1, -0.6], [1, -0.6], [1, 0.6], [-1, 0.6]], closed: true, fill: true, role: 'given' },
      arr([1.2, 1.1], [3.4, 1.1], 'given'), arr([-1.2, 1.1], [-3.4, 1.1], 'given'), txt([0, 2.2], 'slider', 'given', 22)),
  widget: ({ hinge, ord }) => {
    const circle = (): El2[] => [{ k: 'circle', c: [0, 0], r: 1.1, role: 'given' }, dot([1.1, 0], 'given')];
    const line = (): El2[] => [seg([-2.4, 0], [2.4, 0], 'given', false, 2.5), dot([0, 0], 'given')];
    const helix = (): El2[] => [{ k: 'param', f: (s) => [-2.4 + 4.8 * s, 0.8 * Math.sin(s * 6 * PI)], from: 0, to: 1, role: 'given', width: 2.5 }];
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
      arr(o, tip, 'given', rev ? 'ω' : 'v', 3.5),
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
      ...axisDot(q, 'given', 'q'),
      fr(pose(a + t0, p[0], p[1]), 'given', 'B'),
      txt([-5.2, 3.0], 'unit hinge twist', 'given', 18), txt([-5.2, 2.3], `θ = ${n(th)} rad`, 'given', 20),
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
      { k: 'axis3', point: q, dir: [0, 0, 1], length: 4.5, role: 'given' },
      { k: 'point3', at: q, role: 'given', size: 0.07, label: 'q' },
      { k: 'point3', at: add3(q, [0, 0, c]), role: 'given', size: 0.09, label: 'q′' },
      ...spin3(add3(q, [0, 0, 1.9]), [0, 0, th > 0 ? 1 : -1], 1, 0.35),
      t3(add3(q, [0, 0, 2.5]), `${th}°, h = 0`, 'given'),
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
    { k: 'axis3', point: p, dir: E[ax], length: 5, role: 'given' },
    arr3(p, add3(p, sc3(E[ax], 0.7)), 'given', 'ω', 3),
    ...spin3(add3(p, sc3(E[ax], 1.4)), E[ax], 1, 0.35),
    { k: 'point3', at: p, role: 'given', size: 0.08, label: 'p' },
    t3([-1.8, 1.8, 2.3], `h = ${n(h)}`, 'given'), t3([-1.8, 1.8, 1.9], `θ = ${th === PI ? 'π' : th === PI / 2 ? 'π/2' : '2π'}`, 'given'),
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
    ...axisDot(q, 'fixed', 'q'), ...axisDot(q2, 'given', 'q′'),
    fr(p0, 'given', 'start'), fr(rotateAbout(q, th, p0), 'fixed', 'with q', 0.8, true),
    txt([-5, 3.0], `turn ${n(Math.round(th / DEG))}°`, 'given', 20),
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
  scene: ({ c, th, p0 }) => grid2(fr(p0, 'given', 'start'), fr(rotateAbout(c, th, p0), 'given', 'end')),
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
      { k: 'axis3', point: q, dir: E[ax], length: 5.5, role: 'given' },
      arr3(add3(q, sc3(E[ax], -2.4)), add3(q, sc3(E[ax], -1.7)), 'given', `+${ax}`, 3),
      { k: 'frame3', g: homog(rotZ(0), p0), len: 0.6, role: 'given', label: 'start' },
      { k: 'frame3', g: g1, len: 0.6, role: 'given', label: 'end' },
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
    txt([0, -2.2], 'h = ∞ ?', 'given', 24),
  ),
  widget: ({ shift, turn, t0, ord }) => ({
    k: 'choice', options: ord.map((k) => {
      const a = pose(t0 * DEG, -0.9, -0.4), b = pose((t0 + turn[k]!) * DEG, -0.9 + shift[k]![0] + 0.9, -0.4 + shift[k]![1] + 0.2);
      return scene2([-3, -2, 3, 2], fr(a, 'given', undefined, 0.9), fr(b, 'given', undefined, 0.9));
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

// ═════════════════════════ angular velocity ═════════════════════════
const rms = (a: readonly number[], b: readonly number[]) => Math.sqrt(a.reduce((s, x, k) => s + (x - b[k]!) ** 2, 0) / a.length);

/** A body turns about z; draw the velocity Ṙ q_b of a body point. */
const rpVel = defineProbe<{ w: number; rr: number; phi: number }, V2>({
  id: 'rigid.rotating-point-velocity/draw-velocity', concept: 'rigid.rotating-point-velocity', pattern: 'place-vector', prompt: 'Draw the marked point’s velocity.', difficulty: 2,
  generate: (r) => { const [w, rr] = r.pick([[1, 1], [1, 1.5], [1, 2], [2, 1]] as const); return { w: w * r.sign(), rr, phi: r.int(0, 11) * 30 * DEG }; },
  scene: ({ w, rr, phi }) => {
    const p = mulP([Math.cos(phi), Math.sin(phi)], rr);
    return grid2(
      { k: 'body', pose: pose(phi, 0, 0), shape: [[-0.45, -0.35], [rr + 0.45, -0.35], [rr + 0.45, 0.35], [-0.45, 0.35]], role: 'fixed' },
      fr(pose(0, 0, 0), 'fixed', 'S', 0.6), fr(pose(phi, 0, 0), 'given', 'B', 0.7),
      ...spin2([0, 0], w, 0.45, 'given'),
      dot(p, 'given', 'q', 7),
      txt([-5.2, 3.0], `ω = ${n(w)} rad/s`, 'given', 20), txt([-5.2, 2.3], `q_b = (${n(rr)}, 0, 0)`, 'given', 17), txt([-5.2, 1.65], 'v = Ṙ q_b', 'given', 17),
    );
  },
  widget: ({ rr, phi }) => ({ k: 'vector', from: clP(mulP([Math.cos(phi), Math.sin(phi)], rr)), snap: 0.1 }),
  truth: ({ w, rr, phi }) => clP(addP(mulP([Math.cos(phi), Math.sin(phi)], rr), mulP([-Math.sin(phi), Math.cos(phi)], w * rr))),
  tolerance: 0.2,
  reveal: ({ w, rr, phi }) => { const p = mulP([Math.cos(phi), Math.sin(phi)], rr); return [truthArrow(p, addP(p, mulP([-Math.sin(phi), Math.cos(phi)], w * rr)), 'v')]; },
  hints: ({ w, rr, phi }) => {
    const p = mulP([Math.cos(phi), Math.sin(phi)], rr), t: V2 = mulP([-Math.sin(phi), Math.cos(phi)], Math.sign(w));
    return [
      [ring(p, 0.4)],
      [seg([0, 0], p, 'hint', true), note([-5.2, 0.9], 'v ⟂ radius', 16)],
      [nudge(p, addP(p, mulP(t, 0.8)), w > 0 ? '⟲' : '⟳')],
      [note([-5.2, 0.2], `|v| = |ω| r = ${n(Math.abs(w) * rr)}`, 16)],
    ];
  },
  misconceptions: [
    { test: (v, { w, rr, phi }) => { const p = mulP([Math.cos(phi), Math.sin(phi)], rr); return near(v, subP(p, mulP([-Math.sin(phi), Math.cos(phi)], w * rr))); }, hint: () => [note([-5.2, -0.6], 'ω > 0 turns ⟲', 16)] },
    { test: (v, { rr, phi }) => { const p = mulP([Math.cos(phi), Math.sin(phi)], rr), d = subP(v, p); return lenP(d) > 0.3 && Math.abs(d[0] * p[1] - d[1] * p[0]) < 0.25 * lenP(p); }, hint: () => [note([-5.2, -0.6], 'not along the radius', 15)] },
  ],
});

/** Ṙ has 9 (or 4) entries; how many numbers really describe the spin? */
const rpCount = defineProbe<{ d3: boolean; M: number[][] }, number>({
  id: 'rigid.rotating-point-velocity/count-numbers', concept: 'rigid.rotating-point-velocity', pattern: 'count', prompt: 'How many numbers really describe the spin?', difficulty: 2,
  generate: (r) => {
    const d3 = r() < 0.65, w = r.pick([1, 2, -1]), a = r.pick([30, 60, 120]) * DEG;
    if (!d3) return { d3, M: [[-Math.sin(a), -Math.cos(a)], [Math.cos(a), -Math.sin(a)]].map((row) => row.map((x) => cl(Number((w * x).toFixed(1))))) };
    const ax = normalize([r.int(-1, 1), 1, r.int(0, 1)]), R = mul(rotZ(a), rotX(a / 2));
    return { d3, M: mul(hat(sc3(ax, w)), R).map((row) => row.map((x) => cl(Number(x.toFixed(1))))) };
  },
  scene: ({ d3, M }) => scene2(VIEW,
    txt([-4.6, 0], 'Ṙ =', 'given', 28), ...mat([-1.6, 0], M, 'given', 1.05, 0.7, 20),
    txt([-1.6, d3 ? -1.6 : -1.3], d3 ? '9 entries' : '4 entries', 'fixed', 16),
    fr(pose(0.5, 4.2, -0.8), 'given', 'B', 1.1), ...spin2([4.2, -0.8], 1, 0.6, 'given'),
    txt([4.2, 1.5], d3 ? 'spins in 3D' : 'spins in plane', 'given', 17),
  ),
  widget: ({ d3 }) => ({ k: 'count', max: d3 ? 9 : 4, start: 0 }),
  truth: ({ d3 }) => (d3 ? 3 : 1),
  reveal: ({ d3 }) => [truthText([4.2, 2.5], d3 ? 'ω: 3 numbers' : 'ω_z: 1 number', 20)],
  hints: ({ d3, M }) => [
    [box([-1.6, 0], M.length === 3 ? 3.4 : 2.4, M.length === 3 ? 1.9 : 1.3)],
    [note([4.2, 3.2], 'spin = axis + rate', 16)],
    [note([-1.6, -2.4], d3 ? 'entries are linked' : 'axis is always z', 15)],
    [note([-1.6, -3.1], d3 ? 'axis: 2, rate: 1' : 'only the rate', 15)],
  ],
  misconceptions: [
    { test: (p, { M }) => p === M.length * M.length, hint: () => [note([4.2, -2.6], 'not all are free', 16)] },
    { test: (p, { d3 }) => d3 && p === 2, hint: () => [note([4.2, -2.6], 'add the rate', 16)] },
  ],
});

/** Sketch ẋ(t) of a point on a body spinning at a steady rate, over one turn. */
const rpSketch = defineProbe<{ rr: number; w: number; phi0: number }, number[]>({
  id: 'rigid.rotating-point-velocity/x-velocity', concept: 'rigid.rotating-point-velocity', pattern: 'sketch-curve', prompt: 'Sketch the point’s x-velocity over a turn.', difficulty: 3,
  generate: (r) => ({ rr: r.pick([1, 1.5, 2]), w: r.sign(), phi0: r.pick([0, 90, 180, 270]) * DEG }),
  scene: ({ rr, w, phi0 }) => {
    const c: V2 = [-2.7, 0], p = addP(c, mulP([Math.cos(phi0), Math.sin(phi0)], rr));
    return scene2([-5, -3, 7, 3],
      { k: 'circle', c, r: rr, role: 'fixed', dash: true }, seg(c, p, 'given', false, 3), dot(c, 'given'), dot(p, 'given', 'q', 7),
      ...spin2(c, w, 0.4, 'given'), arr(addP(c, [0, -2.55]), addP(c, [1.2, -2.55]), 'fixed', 'x', 2),
      seg([0, -2.7], [0, 2.7], 'fixed', false, 1.5), seg([0, 0], [6.6, 0], 'fixed', false, 1.5),
      txt([0.45, 2.75], 'ẋ', 'given', 18), txt([6.75, -0.35], 't', 'given', 16),
      txt([PI, -0.4], 'π', 'fixed', 14), txt([2 * PI, -0.4], '2π', 'fixed', 14),
      seg([-0.1, rr], [0.1, rr], 'fixed'), txt([-0.4, rr], n(rr), 'fixed', 13), seg([-0.1, -rr], [0.1, -rr], 'fixed'), txt([-0.45, -rr], n(-rr), 'fixed', 13),
      txt([-2.7, 2.6], `ω = ${n(w)} rad/s`, 'given', 16),
    );
  },
  widget: () => ({ k: 'sketch', from: 0, to: 2 * PI, samples: 25, yMin: -2.5, yMax: 2.5 }),
  truth: ({ rr, w, phi0 }) => Array.from({ length: 25 }, (_, k) => cl(-w * rr * Math.sin(phi0 + (w * 2 * PI * k) / 24))),
  reveal: ({ rr, w, phi0 }) => [{ k: 'curve', f: (t) => -w * rr * Math.sin(phi0 + w * t), from: 0, to: 2 * PI, role: 'truth', width: 3 }],
  hints: ({ rr, w, phi0 }) => {
    const c: V2 = [-2.7, 0], p = addP(c, mulP([Math.cos(phi0), Math.sin(phi0)], rr)), t0: V2 = mulP([-Math.sin(phi0), Math.cos(phi0)], w);
    const v0 = -w * rr * Math.sin(phi0), vq = -w * rr * Math.sin(phi0 + w * PI / 2);
    return [
      [ring(p, 0.35)],
      [nudge(p, addP(p, mulP(t0, 1.0)), 'at t = 0')],
      [mark([0, cl(v0)], `ẋ(0) = ${n(cl(v0))}`)],
      [mark([PI / 2, cl(vq)], 'quarter turn')],
    ];
  },
  misconceptions: [
    { test: (p, { rr, w, phi0 }) => rms(p, Array.from({ length: 25 }, (_, k) => w * rr * Math.sin(phi0 + (w * 2 * PI * k) / 24))) < 0.6, hint: () => [note([3.5, 2.6], 'check the spin direction', 15)] },
    { test: (p, { rr, w, phi0 }) => rms(p, Array.from({ length: 25 }, (_, k) => rr * Math.cos(phi0 + (w * 2 * PI * k) / 24))) < 0.6, hint: () => [note([3.5, 2.6], 'velocity, not position', 15)] },
  ],
});

/** ṘRᵀ is skew: fill the hidden entry from its mirror. */
const skewEntry = defineProbe<{ a: number; b: number; c: number; hi: number; hj: number }, number>({
  id: 'rigid.rdot-rinv-skew/missing-entry', concept: 'rigid.rdot-rinv-skew', pattern: 'set-value', prompt: 'Fill the hidden entry of ṘRᵀ.', difficulty: 2,
  generate: (r) => {
    const nz = () => r.sign() * r.int(1, 3);
    const cell = r() < 0.2 ? r.pick([[0, 0], [1, 1], [2, 2]] as const) : r.pick([[0, 1], [0, 2], [1, 0], [1, 2], [2, 0], [2, 1]] as const);
    return { a: nz(), b: nz(), c: nz(), hi: cell[0], hj: cell[1] };
  },
  scene: ({ a, b, c, hi, hj }) => {
    const S = skewOf(a, b, c).map((row, i) => row.map((x, j): string | number => (i === hi && j === hj ? '?' : x)));
    return scene2(VIEW, txt([-3.4, 0], 'ṘRᵀ =', 'given', 28), ...mat([0, 0], S, 'given', 1.1, 0.8, 24), txt([4.2, 2.4], 'R Rᵀ = I', 'fixed', 20));
  },
  widget: () => ({ k: 'value', min: -4, max: 4, step: 1, start: -4, display: 'slider' }),
  truth: ({ a, b, c, hi, hj }) => skewOf(a, b, c)[hi]![hj]!,
  reveal: ({ a, b, c, hi, hj }) => [txt(cellAt([0, 0], 3, 3, hi, hj, 1.1, 0.8), '', 'given'), { k: 'circle', c: cellAt([0, 0], 3, 3, hi, hj, 1.1, 0.8), r: 0.38, role: 'truth' }, truthText([4.2, -2.4], `? = ${n(skewOf(a, b, c)[hi]![hj]!)}`, 24)],
  hints: ({ hi, hj }) => {
    const diag = hi === hj;
    return [
      [box(cellAt([0, 0], 3, 3, hj, hi, 1.1, 0.8), 0.85, 0.65)],
      [note([4.2, 1.4], 'Sᵀ = −S', 20)],
      [note([4.2, 0.6], diag ? 'here x = −x' : 'mirror: same size', 16)],
      [note([4.2, -0.2], diag ? 'one number works' : 'opposite sign', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, c, hi, hj }) => hi !== hj && p === skewOf(a, b, c)[hj]![hi]!, hint: () => [note([4.2, -1.2], 'mirror flips the sign', 15)] },
    { test: (p, { hi, hj }) => hi === hj && p !== 0, hint: () => [note([4.2, -1.2], 'skew diagonal?', 16)] },
  ],
});
function skewOf(a: number, b: number, c: number): number[][] { return [[0, -c, b], [c, 0, -a], [-b, a, 0]].map((r) => r.map((x) => x + 0)); }

/** Pick every matrix that could be ṘRᵀ (skew-symmetric). */
const skewPick = defineProbe<{ Ms: number[][][]; good: number[] }, number[]>({
  id: 'rigid.rdot-rinv-skew/which-skew', concept: 'rigid.rdot-rinv-skew', pattern: 'pick-picture', prompt: 'Pick every matrix that could be ṘRᵀ.', difficulty: 2,
  generate: (r) => {
    const nz = () => r.sign() * r.int(1, 3);
    const k = r.int(1, 3), kinds = r.shuffle([0, 0, 0, 1, 2, 3].slice(3 - k, 3).concat(r.shuffle([1, 2, 3]).slice(0, 4 - k)));
    const Ms = kinds.map((kind) => {
      const S = skewOf(nz(), nz(), nz());
      if (kind === 1) return S.map((row, i) => row.map((x, j) => (i > j ? -x : x)));         // symmetric
      if (kind === 2) { S[1]![1] = nz(); return S; }                                        // non-zero diagonal
      if (kind === 3) { S[2]![0] = -S[2]![0]!; return S; }                                  // one pair same sign
      return S;
    });
    return { Ms, good: kinds.map((x, i) => (x === 0 ? i : -1)).filter((i) => i >= 0) };
  },
  scene: () => scene2(VIEW, txt([-3, 1.2], 'R Rᵀ = I', 'given', 30), txt([-3, -0.6], 'ṘRᵀ = ?', 'given', 30)),
  widget: ({ Ms }) => ({ k: 'pick', options: Ms.map((M) => scene2([-2.2, -1.3, 2.2, 1.3], ...mat([0, 0], M, 'given', 1.05, 0.7, 18))) }),
  truth: ({ good }) => good,
  reveal: () => [truthText([3.2, -2.6], 'Sᵀ = −S', 26)],
  hints: () => [
    [box([-3, 1.2], 4.2, 0.9)],
    [note([3.2, 2.4], 'differentiate both sides', 16)],
    [note([3.2, 1.5], 'ṘRᵀ + RṘᵀ = 0', 18)],
    [note([3.2, 0.6], 'diagonal 0', 18), note([3.2, -0.1], 'mirror pairs: −', 18)],
  ],
  misconceptions: [
    { test: (p, { Ms }) => p.some((i) => Ms[i]![1]![1] !== 0), hint: () => [note([-3, -2.4], 'diagonal must be 0', 16)] },
    { test: (p, { Ms }) => p.some((i) => Ms[i]![0]![1] === Ms[i]![1]![0] && Ms[i]![0]![1] !== 0), hint: () => [note([-3, -2.4], 'mirror pairs flip sign', 16)] },
  ],
});

/** A hat matrix is shown: place the arrow ω it comes from. */
const skewArrow = defineProbe<{ w: V3 }, V3>({
  id: 'rigid.rdot-rinv-skew/arrow-from-hat', concept: 'rigid.rdot-rinv-skew', pattern: 'place-point', prompt: 'Place the tip of ω for this ŵ.', difficulty: 3,
  generate: (r) => { let w: V3; do w = [r.int(-1, 1), r.int(-1, 1), r.int(-1, 1)]; while (w.filter((x) => x !== 0).length < 2); return { w }; },
  scene: ({ w }) => {
    const H = hat(w), row = (i: number) => `[\u2003${H[i]!.map((x) => n(cl(x)).padStart(2, '\u2007')).join('\u2003')}\u2003]`, at: V3 = [-1.4, 2.0, 1.5];
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'frame3', g: I4, len: 1.1, role: 'fixed' },
      t3([1.25, 0, 0], 'x', 'x'), t3([0, 1.25, 0], 'y', 'y'), t3([0, 0, 1.25], 'z', 'z'),
      t3(add3(at, [0, 0, 0.45]), 'ŵ ='), t3(at, row(0)), t3(add3(at, [0, 0, -0.3]), row(1)), t3(add3(at, [0, 0, -0.6]), row(2)),
    ], cam(6, [0, 0.3, 0.5], -0.9, 0.4));
  },
  widget: () => ({ k: 'point3', start: [1.2, -1.2, 1.2], snap: 0.05 }),
  truth: ({ w }) => w,
  tolerance: 0.2,
  reveal: ({ w }) => [arr3([0, 0, 0], w, 'truth', 'ω', 4)],
  hints: ({ w }) => [
    [note3([-1.4, 2.0, 0.55], 'below the diagonal')],
    [note3([-1.4, 2.0, 0.3], 'ω₁ = ŵ₃₂'), note3([-1.4, 2.0, 0.05], 'ω₂ = ŵ₁₃'), note3([-1.4, 2.0, -0.2], 'ω₃ = ŵ₂₁')],
    [nudge3([0, 0, 0], [w[0], 0, 0], 'ω₁')],
    [{ k: 'point3', at: [w[0], w[1], 0], role: 'hint', size: 0.07 }, { k: 'segment3', a: [w[0], 0, 0], b: [w[0], w[1], 0], role: 'hint', dash: true }],
  ],
  misconceptions: [{ test: (p, { w }) => near(p, sc3(w, -1), 0.2), hint: () => [note3([-1.4, 2.0, -0.5], 'read below diagonal')] }],
});

const DIRS: V3[] = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1], [Math.SQRT1_2, Math.SQRT1_2, 0], [0, Math.SQRT1_2, Math.SQRT1_2], [-Math.SQRT1_2, 0, Math.SQRT1_2]];
/** A body spins (curved arrow): place ωˢ by the right-hand rule. */
const wsDraw = defineProbe<{ d: V3; m: number }, V3>({
  id: 'rigid.spatial-angular-velocity/draw-ws', concept: 'rigid.spatial-angular-velocity', pattern: 'place-point', prompt: 'Place the tip of ωˢ.', difficulty: 2,
  generate: (r) => ({ d: r.pick(DIRS), m: r.pick([1, 1.5]) }),
  scene: ({ d, m }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'S' },
    { k: 'box3', g: I4, half: [0.35, 0.25, 0.18], role: 'given', opacity: 0.25 },
    ...spin3(sc3(d, 0.25), d, 1, 0.75, 'given'),
    t3(add3(sc3(d, 0.25), [0, 0, -0.95]), `${n(m)} rad/s`),
  ], cam(6, [0, 0, 0.2], -0.9, 0.42)),
  widget: () => ({ k: 'point3', start: [-1.4, 1.4, 1.4], snap: 0.05 }),
  truth: ({ d, m }) => cl3(sc3(d, m)),
  tolerance: 0.2,
  reveal: ({ d, m }) => [arr3([0, 0, 0], cl3(sc3(d, m)), 'truth', 'ωˢ', 4)],
  hints: ({ d, m }) => [
    [ring3(sc3(d, 0.25), 0.3)],
    [{ k: 'axis3', point: [0, 0, 0], dir: d, length: 4.5, role: 'hint' }, note3(sc3(d, 2.1), 'spin axis')],
    [nudge3([0, 0, 0], sc3(d, 0.6), 'right hand')],
    [{ k: 'segment3', a: sc3(d, m - 0.2), b: sc3(d, m + 0.2), role: 'hint', width: 7 }],
  ],
  misconceptions: [{ test: (p, { d, m }) => near(p, sc3(d, -m), 0.25), hint: () => [note3([-1, 1, 1.9], 'curl fingers with the spin')] }],
});

/** Given ωˢ, place the tip of the velocity ωˢ × q of a body point. */
const wsPoint = defineProbe<{ ax: 'x' | 'y' | 'z'; s: number; q: V3 }, V3>({
  id: 'rigid.spatial-angular-velocity/point-velocity', concept: 'rigid.spatial-angular-velocity', pattern: 'place-vector', prompt: 'Place the tip of q’s velocity.', difficulty: 3,
  generate: (r) => {
    const ax = r.pick(['x', 'y', 'z'] as const), s = r.sign();
    let q: V3; do q = [r.int(-1, 1), r.int(-1, 1), r.int(0, 1)]; while (norm(cross(E[ax], q)) < 0.9);
    return { ax, s, q };
  },
  scene: ({ ax, s, q }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.5, role: 'fixed', label: 'S' },
    { k: 'axis3', point: [0, 0, 0], dir: E[ax], length: 4.2, role: 'fixed' },
    arr3([0, 0, 0], sc3(E[ax], s), 'given', 'ωˢ', 4),
    { k: 'segment3', a: [0, 0, 0], b: q, role: 'fixed', dash: true },
    { k: 'point3', at: q, role: 'given', size: 0.08, label: 'q' },
    t3([-1.4, 1.5, 2.0], `ωˢ = ${fmtV(sc3(E[ax], s))}`),
  ], cam(6, [0, 0, 0.3])),
  widget: ({ q }) => ({ k: 'point3', start: q, snap: 0.05 }),
  truth: ({ ax, s, q }) => cl3(add3(q, cross(sc3(E[ax], s), q))),
  tolerance: 0.2,
  reveal: ({ ax, s, q }) => [arr3(q, cl3(add3(q, cross(sc3(E[ax], s), q))), 'truth', 'ω×q', 4)],
  hints: ({ ax, s, q }) => {
    const foot = sc3(E[ax], dot3(q, E[ax])), rad = sub3(q, foot), R = norm(rad), e2 = cross(E[ax], rad);
    return [
      [ring3(q, 0.2)],
      [{ k: 'segment3', a: foot, b: q, role: 'hint', width: 3 }, note3(foot, 'radius')],
      [{ k: 'path3', role: 'hint', pts: Array.from({ length: 25 }, (_, k) => cl3(add3(foot, add3(sc3(rad, Math.cos((k * PI) / 12)), sc3(e2, Math.sin((k * PI) / 12)))))) }],
      [nudge3(q, add3(q, sc3(e2, (0.5 * s) / R)), 'this way')],
    ];
  },
  misconceptions: [{ test: (p, { ax, s, q }) => near(p, add3(q, cross(q, sc3(E[ax], s))), 0.2), hint: () => [note3([-1.4, 1.5, 1.6], 'ω × q, not q × ω')] }],
});

/** A plate spins about an in-plane axis through O: pick every point that is still. */
const wsStill = defineProbe<{ d: V2; pts: V2[]; good: number[] }, number[]>({
  id: 'rigid.spatial-angular-velocity/still-points', concept: 'rigid.spatial-angular-velocity', pattern: 'pick-picture', prompt: 'Pick every point that is momentarily still.', difficulty: 2,
  generate: (r) => {
    const d = r.pick([[1, 0], [0, 1], [1, 1], [1, -1]] as V2[]);
    const on = r.shuffle([-2, -1, 1, 2]).slice(0, r.int(2, 3)).map((k): V2 => [k * Math.sign(d[0] || 0) * (d[0] ? 1 : 0), k * (d[1] ? Math.sign(d[1]) : 0)]);
    const off: V2[] = [];
    while (off.length < 6 - on.length) {
      const p: V2 = [r.int(-2, 2), r.int(-2, 2)];
      if (Math.abs(p[0] * d[1] - p[1] * d[0]) > 0.5 && !off.some((o) => o[0] === p[0] && o[1] === p[1])) off.push(p);
    }
    const all = r.shuffle([...on.map((p) => ({ p, ok: true })), ...off.map((p) => ({ p, ok: false }))]);
    return { d, pts: all.map((x) => x.p), good: all.map((x, i) => (x.ok ? i : -1)).filter((i) => i >= 0) };
  },
  scene: ({ d, pts }) => scene2(VIEW,
    { k: 'polyline', pts: [[-5.4, -2.9], [-0.6, -2.9], [-0.6, 1.9], [-5.4, 1.9]], closed: true, fill: true, role: 'fixed' },
    arr([-3, -0.5], addP([-3, -0.5], mulP(unitP(d), 1.6)), 'given', 'ωˢ', 3.5), dot([-3, -0.5], 'given', 'O', 5),
    ...pts.map((p, i) => dot(addP([-3, -0.5], p), 'given', 'ABCDEF'[i], 6)),
    txt([3.3, 2.2], 'spin axis through O', 'given', 18), txt([3.3, 1.4], 'v = ωˢ × q', 'given', 20),
  ),
  widget: ({ d, pts }) => ({
    k: 'pick', options: pts.map((p) => scene2([-3, -2.8, 3, 2.8],
      { k: 'polyline', pts: [[-2.5, -2.5], [2.5, -2.5], [2.5, 2.5], [-2.5, 2.5]], closed: true, fill: true, role: 'fixed' },
      arr([0, 0], mulP(unitP(d), 1.5), 'fixed', undefined, 2.5), dot(p, 'given', undefined, 7))),
  }),
  truth: ({ good }) => good,
  reveal: ({ d }) => [seg(addP([-3, -0.5], mulP(unitP(d), -3)), addP([-3, -0.5], mulP(unitP(d), 3)), 'truth', false, 4)],
  hints: ({ d }) => [
    [ring([-3, -0.5], 0.4)],
    [box([3.3, 1.4], 3.6, 0.8)],
    [note([3.3, 0.4], 'zero when q ∥ ω', 18)],
    [seg(addP([-3, -0.5], mulP(unitP(d), -3)), addP([-3, -0.5], mulP(unitP(d), 3)), 'hint', true)],
  ],
  misconceptions: [{ test: (p, { good }) => p.length < good.length && p.every((i) => good.includes(i)), hint: () => [note([3.3, -1.4], 'the whole axis line', 16)] }],
});

/** A banked aircraft turns about the world vertical. Drawn in its own axes: place ωᵇ. */
const wbAircraft = defineProbe<{ bank: number; s: number; m: number }, V3>({
  id: 'rigid.body-angular-velocity/aircraft', concept: 'rigid.body-angular-velocity', pattern: 'place-point', prompt: 'In the plane’s own axes, place ωᵇ.', difficulty: 3,
  generate: (r) => ({ bank: r.pick([30, 45, 60, 90, -30, -45, -60]), s: r.sign(), m: r.pick([1, 1.5]) }),
  scene: ({ bank, s }) => {
    const u: V3 = [0, Math.sin(bank * DEG), Math.cos(bank * DEG)];
    return scene3([
      { k: 'frame3', g: I4, len: 1.0, role: 'given', label: 'B' },
      t3([1.15, 0, 0], 'x_b', 'x'), t3([0, 1.15, 0], 'y_b', 'y'), t3([0, 0, 1.15], 'z_b', 'z'),
      { k: 'box3', g: I4, half: [0.9, 0.1, 0.1], role: 'fixed', opacity: 0.35 },
      { k: 'box3', g: homog(rotZ(0), [-0.1, 0, 0]), half: [0.22, 0.95, 0.03], role: 'fixed', opacity: 0.35 },
      { k: 'plane3', point: sc3(u, -1.1), normal: u, size: 4.2, role: 'fixed', opacity: 0.1 },
      t3(add3(sc3(u, -1.1), [0, 0.9 * Math.cos(bank * DEG), -0.9 * Math.sin(bank * DEG)]), 'ground'),
      { k: 'axis3', point: [0, 0, 0], dir: u, length: 4.4, role: 'given' },
      arr3(add3([-1.4, 0, 0], sc3(u, -0.4)), add3([-1.4, 0, 0], sc3(u, 0.5)), 'given', 'world up', 3),
      ...spin3(sc3(u, 1.45), u, s, 0.45, 'given'),
    ], cam(6.2, [0, 0, 0.2], -1.0, 0.35));
  },
  widget: () => ({ k: 'point3', start: [1.3, -1.3, -0.6], snap: 0.05 }),
  truth: ({ bank, s, m }) => cl3([0, s * m * Math.sin(bank * DEG), s * m * Math.cos(bank * DEG)]),
  tolerance: 0.2,
  reveal: ({ bank, s, m }) => [arr3([0, 0, 0], cl3([0, s * m * Math.sin(bank * DEG), s * m * Math.cos(bank * DEG)]), 'truth', 'ωᵇ', 4)],
  hints: ({ bank, s, m }) => {
    const u: V3 = [0, Math.sin(bank * DEG), Math.cos(bank * DEG)];
    return [
      [ring3(sc3(u, 1.45), 0.3)],
      [note3([0, -1.5, 1.6], `turning at ${n(m)} rad/s`)],
      [nudge3([0, 0, 0], sc3(u, 0.6 * s), 'right hand')],
      [{ k: 'segment3', a: sc3(u, s * (m - 0.2)), b: sc3(u, s * (m + 0.2)), role: 'hint', width: 7 }],
    ];
  },
  misconceptions: [
    { test: (p, { s, m }) => near(p, [0, 0, s * m], 0.2), hint: () => [note3([0, -1.5, 1.2], 'world up, not z_b')] },
    { test: (p, { bank, s, m }) => near(p, [0, -s * m * Math.sin(bank * DEG), -s * m * Math.cos(bank * DEG)], 0.2), hint: () => [note3([0, -1.5, 1.2], 'right-hand rule')] },
  ],
});

/** Drawn in body axes: given ωᵇ, draw a body point’s velocity ωᵇ × q_b. */
const wbPoint = defineProbe<{ w: number; q: V2; phi: number }, V2>({
  id: 'rigid.body-angular-velocity/body-point-velocity', concept: 'rigid.body-angular-velocity', pattern: 'place-vector', prompt: 'In B’s axes, draw q’s velocity.', difficulty: 2,
  generate: (r) => { let q: V2; do q = [r.int(-2, 2), r.int(-2, 2)]; while (lenP(q) < 1 || lenP(q) > 2.3); return { w: r.sign(), q, phi: r.pick([30, 60, 120, -45]) * DEG }; },
  scene: ({ w, q, phi }) => grid2(
    { k: 'polyline', pts: [[-2.6, -2.6], [2.6, -2.6], [2.6, 2.6], [-2.6, 2.6]], closed: true, fill: true, role: 'fixed' },
    fr(pose(0, 0, 0), 'given', 'B', 0.9), ...spin2([0, 0], w, 0.45, 'given'),
    dot(q, 'given', 'q_b', 7),
    fr(pose(-phi, -5.6, -2.6), 'fixed', 'S', 0.8),
    txt([-5.1, 3.0], 'drawn in B', 'given', 18), txt([-5.1, 2.3], `ωᵇ = (0, 0, ${n(w)})`, 'given', 17), txt([4.9, 3.0], 'v_b = ωᵇ × q_b', 'given', 17),
  ),
  widget: ({ q }) => ({ k: 'vector', from: q, snap: 0.5 }),
  truth: ({ w, q }) => clP(addP(q, wx(w, q))),
  tolerance: 0.2,
  reveal: ({ w, q }) => [truthArrow(q, addP(q, wx(w, q)), 'v_b')],
  hints: ({ w, q }) => [
    [ring(q, 0.4)],
    [seg([0, 0], q, 'hint', true), note([4.9, 2.2], 'v ⟂ q_b', 16)],
    [nudge(q, addP(q, mulP(unitP(wx(w, q)), 0.8)), w > 0 ? '⟲' : '⟳')],
    [note([4.9, 1.5], `|v| = |q_b| ≈ ${n(lenP(q), 1)}`, 15)],
  ],
  misconceptions: [
    { test: (p, { w, q, phi }) => near(p, addP(q, rotP(phi, wx(w, q)))) || near(p, addP(q, rotP(-phi, wx(w, q)))), hint: () => [note([4.9, 0.7], 'stay in B’s axes', 16)] },
    { test: (p, { w, q }) => near(p, subP(q, wx(w, q))), hint: () => [note([4.9, 0.7], 'ω > 0 turns ⟲', 16)] },
  ],
});

/** Turning the fixed frame does not change ωᵇ. */
const wbFixed = defineProbe<{ beta: number; dw: number; alpha: number; ord: number[] }, number>({
  id: 'rigid.body-angular-velocity/turn-fixed-frame', concept: 'rigid.body-angular-velocity', pattern: 'pick-picture', prompt: 'The fixed frame turns. ωᵇ is now?', difficulty: 2,
  generate: (r) => ({ beta: r.pick([20, 45, -30]) * DEG, dw: r.pick([0, 45, 90, 135]) * DEG, alpha: r.pick([60, 90, -60, -90]) * DEG, ord: order(r, 4) }),
  scene: ({ beta, dw, alpha }) => {
    const B = pose(beta, 1.5, -0.5), wv = rotP(beta, mulP([Math.cos(dw), Math.sin(dw)], 1.6));
    return grid2(
      fr(pose(0, -5, -2.2), 'fixed', 'S', 0.9), fr(pose(alpha, -5, -2.2), 'given', 'S′', 0.9, true),
      { k: 'arc', c: [-5, -2.2], r: 0.55, a0: 0, a1: alpha, role: 'given' },
      { k: 'body', pose: B, shape: [[-0.8, -0.5], [1.4, -0.5], [1.4, 0.5], [-0.8, 0.5]], role: 'fixed' },
      fr(B, 'given', 'B', 0.9), arr([B.x, B.y], addP([B.x, B.y], wv), 'given', 'ωᵇ', 3.5),
      txt([-4.6, 2.8], 'S turned to S′', 'given', 18), txt([-4.6, 2.1], 'B unchanged', 'given', 16),
    );
  },
  widget: ({ dw, alpha, ord }) => {
    const base = mulP([Math.cos(dw), Math.sin(dw)], 1.6);
    const kinds: El2[][] = [[arr([0, 0], base, 'given', 'ωᵇ', 3)], [arr([0, 0], rotP(alpha, base), 'given', 'ωᵇ', 3)], [arr([0, 0], rotP(-alpha, base), 'given', 'ωᵇ', 3)], [arr([0, 0], mulP(base, -1), 'given', 'ωᵇ', 3)]];
    return { k: 'choice', options: ord.map((k) => scene2([-2.6, -2, 2.6, 2], fr(pose(0, 0, 0), 'fixed', 'B', 0.8), ...kinds[k]!)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: () => [truthText([3.5, 2.6], 'same ωᵇ', 22)],
  hints: ({ beta }) => [
    [ring([1.5, -0.5], 0.5)],
    [note([3.5, 2.6], 'ωᵇ uses B’s axes', 16)],
    [note([3.5, 1.9], 'B did not move', 16), mark([1.5 + Math.cos(beta), -0.5 + Math.sin(beta)])],
    [note([3.5, 1.2], 'S plays no part', 16)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 1 || ord[p] === 2, hint: () => [note([3.5, 0.4], 'turning S moves nothing in B', 14)] }],
});

const TURNS: { R: Mat; name: string }[] = [
  { R: rotZ(PI / 2), name: 'Rz(90°)' }, { R: rotZ(-PI / 2), name: 'Rz(−90°)' }, { R: rotX(PI / 2), name: 'Rx(90°)' },
  { R: rotY(PI / 2), name: 'Ry(90°)' }, { R: rotX(-PI / 2), name: 'Rx(−90°)' }, { R: mul(rotZ(PI / 2), rotX(PI / 2)), name: 'Rz(90°)Rx(90°)' },
];
/** B is turned by R; ωᵇ is a B-axis. Place ωˢ = R ωᵇ. */
const avRotate = defineProbe<{ t: number; i: number }, V3>({
  id: 'rigid.angular-velocity-relation/rotate-wb', concept: 'rigid.angular-velocity-relation', pattern: 'place-point', prompt: 'Place the tip of ωˢ at S.', difficulty: 3,
  generate: (r) => ({ t: r.int(0, TURNS.length - 1), i: r.int(0, 2) }),
  scene: ({ t, i }) => {
    const R = TURNS[t]!.R, o: V3 = [1.8, 1.3, 1.1], e = v3([0, 1, 2].map((j) => (j === i ? 1 : 0)));
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.9, role: 'fixed', label: 'S' },
      { k: 'frame3', g: homog(R, o), len: 0.9, role: 'given', label: 'B' },
      arr3(o, add3(o, sc3(mulV(R, e), 1.4)), 'given', 'ωᵇ', 3),
      t3([-1.4, -1.4, 2.2], `R = ${TURNS[t]!.name}`), t3([-1.4, -1.4, 1.85], `ωᵇ = ${fmtV(e)}`),
    ], cam(7.5, [0.9, 0.6, 0.6]));
  },
  widget: () => ({ k: 'point3', start: [-1, 1, 1.3], snap: 0.05 }),
  truth: ({ t, i }) => cl3(TURNS[t]!.R.map((row) => row[i]!)),
  tolerance: 0.2,
  reveal: ({ t, i }) => [arr3([0, 0, 0], cl3(TURNS[t]!.R.map((row) => row[i]!)), 'truth', 'ωˢ', 4)],
  hints: ({ t, i }) => {
    const c = TURNS[t]!.R.map((row) => row[i]!), o: V3 = [1.8, 1.3, 1.1];
    return [
      [ring3(add3(o, sc3(c, 1.2)), 0.25)],
      [note3([-1.4, -1.4, 1.4], 'same spin arrow')],
      [note3([-1.4, -1.4, 1.05], `column ${i + 1} of R`)],
      [nudge3(o, [0.15, 0.1, 0.1], 'carry it to S')],
    ];
  },
  misconceptions: [
    { test: (p, { t, i }) => near(p, TURNS[t]!.R[i]!, 0.2) && !near(TURNS[t]!.R[i]!, TURNS[t]!.R.map((row) => row[i]!), 0.2), hint: () => [note3([-1.4, -1.4, 0.6], 'R, not Rᵀ')] },
    { test: (p, { t, i }) => { const e = v3([0, 1, 2].map((j) => (j === i ? 1 : 0))); return near(p, e, 0.2) && !near(e, TURNS[t]!.R.map((row) => row[i]!), 0.2); }, hint: () => [note3([-1.4, -1.4, 0.6], 'turn it with R')] },
  ],
});

/** One hinge about z: ωˢ and ωᵇ are both (0, 0, θ̇). */
const avHinge = defineProbe<{ th: number; k: number; s: boolean }, number>({
  id: 'rigid.angular-velocity-relation/hinge-rates', concept: 'rigid.angular-velocity-relation', pattern: 'set-value', prompt: 'One hinge about z: set this rate.', difficulty: 2,
  generate: (r) => ({ th: r.pick([30, 60, 120, 150, -60]) * DEG, k: r.sign() * r.pick([1, 1.5, 2, 3]), s: r() < 0.5 }),
  scene: ({ th, k, s }) => {
    const tip = mulP([Math.cos(th), Math.sin(th)], 2.6);
    return grid2(
      { k: 'arm', pts: [[0, 0], tip], role: 'given', width: 14 },
      fr(pose(0, 0, 0), 'fixed', 'S', 0.8), fr(pose(th, tip[0], tip[1]), 'given', 'B', 0.8),
      ...spin2([0, 0], k, 0.6, 'given'),
      txt([-5, 3.0], `θ̇ = ${n(k)} rad/s`, 'given', 20), txt([4.6, 3.0], `ω${s ? 'ˢ' : 'ᵇ'}_z = ?`, 'given', 24),
    );
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ k }) => k,
  reveal: ({ k, s }) => [truthText([4.6, 2.2], `ω${s ? 'ˢ' : 'ᵇ'} = (0, 0, ${n(k)})`, 20)],
  hints: ({ th }) => [
    [ring([0, 0], 0.7)],
    [note([4.6, 1.6], 'hinge axis = z', 16)],
    [note([4.6, 0.9], 'R e_z = e_z', 18)],
    [note([4.6, 0.2], 'ωˢ = R ωᵇ', 18), mark(mulP([Math.cos(th), Math.sin(th)], 2.6))],
  ],
  misconceptions: [
    { test: (p, { k, th }) => Math.abs(p - k * Math.cos(th)) < 0.26 && Math.abs(Math.cos(th)) < 0.95, hint: () => [note([4.6, -0.8], 'the angle θ does not matter', 14)] },
    { test: (p, { k }) => Math.abs(p + k) < 0.01, hint: () => [note([4.6, -0.8], '⟲ is positive', 16)] },
  ],
});

/** Which formula turns ωᵇ into ωˢ? Checked on a drawn example. */
const avOrder = defineProbe<{ phi: number; ord: number[] }, number>({
  id: 'rigid.angular-velocity-relation/r-or-rt', concept: 'rigid.angular-velocity-relation', pattern: 'pick-picture', prompt: 'Which formula gives ωˢ here?', difficulty: 2,
  generate: (r) => ({ phi: r.pick([90, -90]) * DEG, ord: order(r, 3) }),
  scene: ({ phi }) => {
    const B = pose(phi, 2.5, -0.5), ws = rotP(phi, [1.6, 0]);
    return grid2(
      fr(pose(0, -2.5, -0.5), 'fixed', 'S', 1), arr([-2.5, -0.5], addP([-2.5, -0.5], ws), 'given', 'ωˢ', 3.5),
      fr(B, 'given', 'B', 1), arr([B.x, B.y], addP([B.x, B.y], ws), 'given', 'ωᵇ', 3.5),
      txt([-4.6, 3.0], `R = Rz(${phi > 0 ? '90' : '−90'}°)`, 'given', 18),
      txt([4.6, 3.0], 'ωᵇ = (1, 0, 0)', 'given', 18), txt([-4.6, 2.3], `ωˢ = (0, ${phi > 0 ? '1' : '−1'}, 0)`, 'given', 18),
    );
  },
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => card(['ωˢ = R ωᵇ', 'ωˢ = Rᵀ ωᵇ', 'ωˢ = ωᵇ'][k]!)) }),
  truth: ({ ord }) => ord.indexOf(0),
  reveal: () => [truthText([4.6, -2.6], 'ωˢ = R ωᵇ', 24)],
  hints: ({ phi }) => [
    [box([4.6, 3.0], 3.4, 0.7), box([-4.6, 2.3], 3.4, 0.7)],
    [note([4.6, 2.2], 'B’s x, seen in S', 16)],
    [note([4.6, 1.5], `R(1,0,0) = (0, ${phi > 0 ? '1' : '−1'}, 0)`, 16)],
    [note([4.6, 0.8], `Rᵀ(1,0,0) = (0, ${phi > 0 ? '−1' : '1'}, 0)`, 16)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 1, hint: () => [note([4.6, 0.0], 'Rᵀ goes the other way', 15)] }],
});

// ═════════════════════════ spatial and body velocity ═════════════════════════
const PANEL: V2 = [4.3, 0], DIV = 1.5;
/** Square plate around a point. */
const plate = (c: V2, h = 0.7, role: Role = 'fixed'): El2 => ({ k: 'polyline', closed: true, fill: true, role, pts: [[c[0] - h, c[1] - h], [c[0] + h, c[1] - h], [c[0] + h, c[1] + h], [c[0] - h, c[1] + h]] });
const inView = (...ps: V2[]) => ps.every((p) => Math.abs(p[0]) < 6.4 && Math.abs(p[1]) < 3.2);

/** ω = 0: the body slides with ṗ; draw vˢ at S’s origin. */
const svTrans = defineProbe<{ p: V2; pd: V2; t: number }, V2>({
  id: 'rigid.spatial-velocity/pure-slide', concept: 'rigid.spatial-velocity', pattern: 'place-vector', prompt: 'ωˢ = 0: draw vˢ at O.', difficulty: 1,
  generate: (r) => { let pd: V2; do pd = [r.int(-2, 2), r.int(-2, 2)]; while (lenP(pd) < 1); return { p: [r.int(-5, -2), r.pick([-2, -1, 1, 2])], pd, t: r.pick([0, 30, 60]) * DEG }; },
  scene: ({ p, pd, t }) => grid2(
    { k: 'body', pose: pose(t, p[0], p[1]), shape: [[-0.7, -0.5], [0.7, -0.5], [0.7, 0.5], [-0.7, 0.5]], role: 'fixed' },
    fr(pose(t, p[0], p[1]), 'given', 'B', 0.7), arr(p, addP(p, pd), 'given', 'ṗ', 3),
    fr(pose(0, 0, 0), 'fixed', 'S', 0.7),
    txt([4.4, 3.0], 'ωˢ = 0', 'given', 20), txt([4.4, 2.3], 'vˢ = −ωˢ × p + ṗ', 'given', 16),
  ),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ pd }) => pd,
  tolerance: 0.2,
  reveal: ({ pd }) => [truthArrow([0, 0], pd, 'vˢ')],
  hints: ({ p, pd }) => [
    [ring([0, 0], 0.4), note([4.4, 1.4], 'vˢ sits at O', 16)],
    [note([4.4, 0.7], 'no turning', 16)],
    [note([4.4, 0.0], 'all points alike', 16), seg(p, [0, 0], 'hint', true)],
    [arr(p, addP(p, pd), 'hint', 'copy me', 3)],
  ],
  misconceptions: [
    { test: (v) => lenP(v) < 0.3, hint: () => [note([4.4, -1.0], 'O moves too', 16)] },
    { test: (v, { pd }) => near(v, mulP(pd, -1)), hint: () => [note([4.4, -1.0], 'same way as ṗ', 16)] },
  ],
});

/** Which of g, ġ, ġg⁻¹, g⁻¹ġ have the twist shape [ŵ v; 0 0]? */
const svShape = defineProbe<{ phi: number; p: V3; w: number; pd: V3; ord: number[] }, number[]>({
  id: 'rigid.spatial-velocity/twist-shape', concept: 'rigid.spatial-velocity', pattern: 'pick-picture', prompt: 'Pick every matrix shaped like a twist.', difficulty: 3,
  generate: (r) => ({ phi: r.pick([90, -90]) * DEG, p: [r.int(-1, 2), r.int(-1, 1), 0], w: r.sign(), pd: [r.int(-1, 1), r.int(1, 2), 0], ord: order(r, 4) }),
  scene: ({ phi, p, w, pd }) => grid2(
    fr(pose(0, -5, -2), 'fixed', 'S', 0.8),
    { k: 'body', pose: pose(phi, p[0] - 3, p[1]), shape: [[-0.6, -0.4], [0.6, -0.4], [0.6, 0.4], [-0.6, 0.4]], role: 'fixed' },
    fr(pose(phi, p[0] - 3, p[1]), 'given', 'g', 0.8), arr([p[0] - 3, p[1]], [p[0] - 3 + pd[0], p[1] + pd[1]], 'given', 'ṗ'),
    ...spin2([p[0] - 3, p[1]], w, 0.5, 'given'),
    txt([3.6, 2.9], 'twist shape?', 'given', 22),
  ),
  widget: ({ phi, p, w, pd, ord }) => {
    const g = homog(rotZ(phi), p), gd = mul(twistHat([...sub3(pd, cross([0, 0, w], p)), 0, 0, w] as unknown as Twist), g);
    const mats = [g, gd, mul(gd, invSE3(g)), mul(invSE3(g), gd)].map((M) => M.map((row) => row.map(cl)));
    const names = ['g', 'ġ', 'ġ g⁻¹', 'g⁻¹ ġ'];
    return { k: 'pick', options: ord.map((k) => scene2([-2.7, -1.9, 2.7, 1.9], txt([0, 1.55], names[k]!, 'given', 18), ...mat([0, -0.25], mats[k]!, 'given', 0.95, 0.52, 15))) };
  },
  truth: ({ ord }) => [ord.indexOf(2), ord.indexOf(3)].sort((a, b) => a - b),
  reveal: () => [truthText([3.6, -2.8], 'ġg⁻¹ and g⁻¹ġ', 20)],
  hints: () => [
    [box([3.6, 2.9], 3.6, 0.8)],
    [note([3.6, 2.1], 'bottom row: 0 0 0 0', 16)],
    [note([3.6, 1.4], 'top-left: skew ŵ', 16)],
    [...mat([3.6, -0.5], [['0', '−ω₃', 'ω₂', 'v₁'], ['ω₃', '0', '−ω₁', 'v₂'], ['−ω₂', 'ω₁', '0', 'v₃'], ['0', '0', '0', '0']], 'hint', 0.75, 0.5, 15), note([3.6, -1.75], 'twist', 15)],
  ],
  misconceptions: [
    { test: (p, { ord }) => p.includes(ord.indexOf(1)), hint: () => [note([-2.5, 2.9], 'ġ: top-left not skew', 15)] },
    { test: (p, { ord }) => p.includes(ord.indexOf(0)), hint: () => [note([-2.5, 2.9], 'g has a 1 in the corner', 14)] },
  ],
});
function twistHat(xi: Twist): number[][] { const W = hat([xi[3], xi[4], xi[5]]); return [[...W[0]!, xi[0]], [...W[1]!, xi[1]], [...W[2]!, xi[2]], [0, 0, 0, 0]]; }

/** Body at p moves with ṗ and spins: draw vˢ = −ω × p + ṗ at O. */
const svVector = defineProbe<{ p: V2; pd: V2; w: number; t: number }, V2>({
  id: 'rigid.spatial-velocity/draw-vs', concept: 'rigid.spatial-velocity', pattern: 'place-vector', prompt: 'Draw vˢ at S’s origin.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-5, -1), r.pick([-2, -1, 1, 2])], pd: V2 = [r.int(-1, 2), r.int(-2, 2)], w = r.sign();
      const vs = subP(pd, wx(w, p));
      if (lenP(pd) >= 1 && lenP(p) >= 1.5 && lenP(vs) <= 3.3 && lenP(vs) > 0.4) return { p, pd, w, t: r.pick([0, 45, 90]) * DEG };
    }
  },
  scene: ({ p, pd, w, t }) => grid2(
    { k: 'body', pose: pose(t, p[0], p[1]), shape: [[-0.7, -0.5], [0.7, -0.5], [0.7, 0.5], [-0.7, 0.5]], role: 'fixed' },
    fr(pose(t, p[0], p[1]), 'given', 'B', 0.7), arr(p, addP(p, pd), 'given', 'ṗ', 3), ...spin2(p, w, 0.75, 'given'),
    fr(pose(0, 0, 0), 'fixed', 'S', 0.7),
    txt([4.5, 3.0], `ωˢ = (0, 0, ${n(w)})`, 'given', 18), txt([4.5, 2.3], 'vˢ = −ωˢ × p + ṗ', 'given', 16),
  ),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ p, pd, w }) => clP(subP(pd, wx(w, p))),
  tolerance: 0.2,
  reveal: ({ p, pd, w }) => [truthArrow([0, 0], clP(subP(pd, wx(w, p))), 'vˢ')],
  hints: ({ p, pd, w }) => {
    const sp = mulP(wx(w, p), -1);
    return [
      [ring([0, 0], 0.4), box([4.5, 2.3], 4.0, 0.6)],
      [arr([0, 0], pd, 'hint', 'ṗ part', 2.5)],
      [nudge([0, 0], mulP(unitP(sp), 0.8), 'spin part')],
      [arr([0, 0], sp, 'hint', '−ω × p', 2.5)],
    ];
  },
  misconceptions: [
    { test: (v, { pd }) => near(v, pd), hint: () => [note([4.5, 1.4], 'add −ωˢ × p', 16)] },
    { test: (v, { p, pd, w }) => near(v, addP(pd, wx(w, p))), hint: () => [note([4.5, 1.4], 'mind the minus', 16)] },
  ],
});

/** A link turns about a joint away from O: vˢ is the velocity of the body point at O. */
const svmOrigin = defineProbe<{ c: V2; w: number; a: number }, V2>({
  id: 'rigid.spatial-velocity-meaning/vs-at-origin', concept: 'rigid.spatial-velocity-meaning', pattern: 'place-vector', prompt: 'Draw vˢ at A’s origin.', difficulty: 3,
  generate: (r) => { let c: V2; do c = [r.int(-3, 3), r.int(-2, 2)]; while (lenP(c) < 1.5 || lenP(c) > 3.3); return { c, w: r.sign(), a: Math.atan2(-c[1], -c[0]) + PI + r.pick([-40, 0, 40]) * DEG }; },
  scene: ({ c, w, a }) => {
    const tip = addP(c, mulP([Math.cos(a), Math.sin(a)], 2.2));
    return grid2(
      { k: 'circle', c, r: lenP(c) + 0.5, role: 'fixed', dash: true }, txt(addP(c, [0, -lenP(c) - 0.85]), 'body, extended', 'fixed', 14),
      { k: 'arm', pts: [c, tip], role: 'given', width: 12 }, ...axisDot(c, 'given', 'joint'), ...spin2(c, w, 0.6, 'given'),
      fr(pose(a, tip[0], tip[1]), 'given', 'B', 0.7), fr(pose(0, 0, 0), 'fixed', 'A', 0.7),
      txt([-5.3, 3.0], `ω = ${n(w)} rad/s`, 'given', 18),
    );
  },
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ c, w }) => clP(mulP(wx(w, c), -1)),
  tolerance: 0.25,
  reveal: ({ c, w }) => [truthArrow([0, 0], clP(mulP(wx(w, c), -1)), 'vˢ')],
  hints: ({ c, w }) => [
    [ring([0, 0], 0.4), note([-5.3, 2.2], 'body point at O', 15)],
    [seg(c, [0, 0], 'hint', true), note([-5.3, 1.5], 'radius from joint', 15)],
    [nudge([0, 0], mulP(unitP(mulP(wx(w, c), -1)), 0.8), w > 0 ? '⟲' : '⟳')],
    [note([-5.3, 0.8], `|vˢ| = |ω|·|c| ≈ ${n(lenP(c), 1)}`, 15)],
  ],
  misconceptions: [
    { test: (v, { c, w, a }) => near(v, wx(w, mulP([Math.cos(a), Math.sin(a)], 2.2))), hint: () => [note([-5.3, -0.2], 'at O, not at B', 16)] },
    { test: (v) => lenP(v) < 0.3, hint: () => [note([-5.3, -0.2], 'O is carried too', 16)] },
    { test: (v, { c, w }) => near(v, wx(w, c)), hint: () => [note([-5.3, -0.2], 'check the spin way', 16)] },
  ],
});

/** Given vˢ and ωˢ, draw the velocity ωˢ × q + vˢ of a body point q. */
const svmAny = defineProbe<{ vs: V2; w: number; q: V2 }, V2>({
  id: 'rigid.spatial-velocity-meaning/any-point', concept: 'rigid.spatial-velocity-meaning', pattern: 'place-vector', prompt: 'Draw the velocity of body point q.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const vs: V2 = [r.int(-2, 2), r.int(-1, 1)], w = r.sign(), q: V2 = [r.int(-4, 4), r.int(-2, 2)], u = addP(vs, wx(w, q));
      if (lenP(vs) >= 1 && lenP(q) >= 1.5 && lenP(u) <= 3 && lenP(u) > 0.4 && inView(addP(q, u)) && !near(u, vs, 0.6)) return { vs, w, q };
    }
  },
  scene: ({ vs, w, q }) => grid2(
    { k: 'polyline', closed: true, fill: true, role: 'fixed', pts: [[Math.min(0, q[0]) - 0.8, Math.min(0, q[1]) - 0.8], [Math.max(0, q[0]) + 0.8, Math.min(0, q[1]) - 0.8], [Math.max(0, q[0]) + 0.8, Math.max(0, q[1]) + 0.8], [Math.min(0, q[0]) - 0.8, Math.max(0, q[1]) + 0.8]] },
    fr(pose(0, 0, 0), 'fixed', 'A', 0.6), arr([0, 0], vs, 'given', 'vˢ', 3), dot(q, 'given', 'q', 7),
    txt([-5.2, 3.0], `ωˢ = (0, 0, ${n(w)})`, 'given', 18), txt([4.6, 3.0], 'body plate', 'fixed', 15),
  ),
  widget: ({ q }) => ({ k: 'vector', from: q, snap: 0.5 }),
  truth: ({ vs, w, q }) => clP(addP(q, addP(vs, wx(w, q)))),
  tolerance: 0.2,
  reveal: ({ vs, w, q }) => [truthArrow(q, addP(q, addP(vs, wx(w, q))), 'v_q')],
  hints: ({ vs, w, q }) => [
    [ring(q, 0.4)],
    [arr(q, addP(q, vs), 'hint', 'vˢ part', 2.5)],
    [nudge(addP(q, vs), addP(addP(q, vs), mulP(unitP(wx(w, q)), 0.7)), 'spin part')],
    [arr(q, addP(q, wx(w, q)), 'hint', 'ω × q', 2.5)],
  ],
  misconceptions: [
    { test: (v, { vs, q }) => near(v, addP(q, vs)), hint: () => [note([-5.2, 2.2], 'add ωˢ × q', 16)] },
    { test: (v, { vs, w, q }) => near(v, addP(q, subP(vs, wx(w, q)))), hint: () => [note([-5.2, 2.2], 'ω × q, not q × ω', 15)] },
  ],
});

/** Moving the body frame on the body does not change vˢ. */
const svmMove = defineProbe<{ c: V2; w: number; b1: V2; b2: V2; ord: number[] }, number>({
  id: 'rigid.spatial-velocity-meaning/move-origin', concept: 'rigid.spatial-velocity-meaning', pattern: 'pick-picture', prompt: 'B moves on the body. vˢ now?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const c: V2 = [r.int(-4, -2), r.int(-1, 1)], b1: V2 = addP(c, [r.pick([-1, 1]), 1]), b2: V2 = addP(c, [r.pick([1, 2]), -1]);
      const vs = mulP(wx(1, c), -1);
      if (lenP(vs) <= 3 && !near(wx(1, subP(b2, c)), vs, 0.6) && !near(wx(1, subP(b2, c)), mulP(vs, -1), 0.6)) return { c, w: r.sign(), b1, b2, ord: order(r, 4) };
    }
  },
  scene: ({ c, w, b1, b2 }) => grid2(
    { k: 'circle', c, r: lenP(c) + 0.6, role: 'fixed', fill: true },
    ...axisDot(c, 'given', 'joint'), ...spin2(c, w, 0.55, 'given'),
    fr(pose(0.3, b1[0], b1[1]), 'given', 'B', 0.7), fr(pose(-0.4, b2[0], b2[1]), 'given', 'B′', 0.7, true),
    arr(b1, addP(b1, mulP(subP(b2, b1), 0.8)), 'fixed', undefined, 1.5),
    fr(pose(0, 0, 0), 'fixed', 'A', 0.6), arr([0, 0], mulP(wx(w, c), -1), 'given', 'vˢ', 3),
    txt([4.4, 3.0], 'same motion', 'given', 18), txt([4.4, 2.3], 'B moved to B′', 'given', 16),
  ),
  widget: ({ c, w, b2, ord }) => {
    const vs = mulP(wx(w, c), -1);
    const kinds: El2[][] = [[arr([0, 0], vs, 'given', 'vˢ', 3)], [arr([0, 0], wx(w, subP(b2, c)), 'given', 'vˢ', 3)], [dot([0, 0], 'given', 'vˢ = 0', 7)], [arr([0, 0], mulP(vs, -1), 'given', 'vˢ', 3)]];
    return { k: 'choice', options: ord.map((k) => scene2([-3.6, -3.6, 3.6, 3.6], fr(pose(0, 0, 0), 'fixed', 'A', 0.8), ...kinds[k]!)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: () => [truthText([4.4, -2.6], 'vˢ unchanged', 22)],
  hints: () => [
    [ring([0, 0], 0.45)],
    [note([4.4, 1.4], 'vˢ lives at O', 16)],
    [note([4.4, 0.7], 'same body motion', 16)],
    [note([4.4, 0.0], 'B’s place unused', 16)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 1, hint: () => [note([4.4, -0.8], 'not B′’s velocity', 16)] }],
});

/** Two body points and their velocities: find the instantaneous axis (where the normals meet). */
const isTwo = defineProbe<{ c: V2; w: number; a: V2; b: V2 }, V2>({
  id: 'rigid.instantaneous-screw/two-velocities', concept: 'rigid.instantaneous-screw', pattern: 'place-point', prompt: 'Where is the instantaneous screw axis?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const c: V2 = [r.int(-4, 4), r.int(-2, 2)], w = r.pick([1, -1, 0.5, -0.5]), a: V2 = [r.int(-5, 5), r.int(-2, 2)], b: V2 = [r.int(-5, 5), r.int(-2, 2)];
      const va = wx(w, subP(a, c)), vb = wx(w, subP(b, c)), cr = (a[0] - c[0]) * (b[1] - c[1]) - (a[1] - c[1]) * (b[0] - c[0]);
      if (lenP(subP(a, c)) >= 1.5 && lenP(subP(b, c)) >= 1.5 && lenP(subP(a, b)) >= 2 && Math.abs(cr) > 2 && lenP(va) <= 2.6 && lenP(vb) <= 2.6 && inView(addP(a, va), addP(b, vb))) return { c, w, a, b };
    }
  },
  scene: ({ c, w, a, b }) => grid2(
    { k: 'polyline', closed: true, fill: true, role: 'fixed', pts: [addP(a, [-0.5, -0.5]), addP(a, [0.5, 0.5]), addP(b, [0.5, 0.5]), addP(b, [-0.5, -0.5])] },
    dot(a, 'given', 'a', 7), dot(b, 'given', 'b', 7),
    arr(a, addP(a, wx(w, subP(a, c))), 'given', 'v_a', 3), arr(b, addP(b, wx(w, subP(b, c))), 'given', 'v_b', 3),
  ),
  widget: () => ({ k: 'point', start: [6, 3], snap: 0.5 }),
  truth: ({ c }) => c,
  tolerance: 0.3,
  reveal: ({ c, a, b }) => [...axisDot(c, 'truth', 'axis'), seg(c, a, 'truth', true), seg(c, b, 'truth', true)],
  hints: ({ c, w, a, b }) => {
    const na = unitP(subP(a, c)), nb = unitP(subP(b, c));
    return [
      [ring(a, 0.4), ring(b, 0.4)],
      [note([-5, 3.0], 'axis ⟂ each velocity', 16)],
      [seg(addP(a, mulP(na, -9)), addP(a, mulP(na, 9)), 'hint', true)],
      [seg(addP(b, mulP(nb, -9)), addP(b, mulP(nb, 9)), 'hint', true)],
    ].map((h) => h) as [El2[], El2[], El2[], El2[]];
  },
  misconceptions: [{ test: (p, { a, b, c }) => near(p, mulP(addP(a, b), 0.5), 0.3) && !near(c, mulP(addP(a, b), 0.5), 0.3), hint: () => [note([-5, 2.3], 'not the midpoint', 16)] }],
});

/** A bolt turns and advances: pitch = advance per radian. */
const isPitch = defineProbe<{ s: number; w: number; a: number }, number>({
  id: 'rigid.instantaneous-screw/pitch', concept: 'rigid.instantaneous-screw', pattern: 'set-value', prompt: 'What is the instantaneous pitch?', difficulty: 3,
  generate: (r) => { const w = r.pick([1, 2]); let a: number; do a = r.sign() * r.pick([0.5, 1, 1.5, 2]); while (Math.abs(a / w) < 0.25); return { s: r.sign(), w, a }; },
  scene: ({ s, w, a }) => {
    const q: V3 = [0.5, 0.5, 0];
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'S' },
      { k: 'axis3', point: q, dir: [0, 0, 1], length: 4, role: 'fixed' },
      { k: 'box3', g: homog(rotZ(0.4), add3(q, [0, 0, 0.9])), half: [0.12, 0.12, 0.7], role: 'given', opacity: 0.35 },
      ...spin3(add3(q, [0, 0, 1.0]), [0, 0, s], 1, 0.45, 'given'),
      arr3(add3(q, [0.6, 0.6, 0.9]), add3(q, [0.6, 0.6, 0.9 + 0.7 * Math.sign(a)]), 'given', `${n(Math.abs(a))} per s`, 4),
      t3(add3(q, [-0.6, -0.6, 1.9]), `${w} rad/s`),
    ], cam(5.5, [0.5, 0.5, 0.8], -0.9, 0.3));
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ s, w, a }) => (s * a) / w,
  reveal: ({ s, w, a }) => [t3([0.5, 0.5, 2.5], `h = ${n((s * a) / w)}`, 'truth')],
  hints: ({ s, w, a }) => [
    [ring3([0.5, 0.5, 1.0], 0.3)],
    [note3([-0.8, -0.8, 2.3], 'h = advance ÷ turn rate')],
    [nudge3([0.5, 0.5, 2.0], [0.5, 0.5, 2.0 + 0.6 * s], 'ω this way')],
    [note3([-0.8, -0.8, 1.9], `${n(Math.abs(a))} ÷ ${w}, sign?`)],
  ],
  misconceptions: [
    { test: (p, { s, w, a }) => Math.abs(p + (s * a) / w) < 0.01, hint: () => [note3([-0.8, -0.8, 1.5], 'against ω: negative')] },
    { test: (p, { s, w, a }) => w === 2 && Math.abs(p - s * a * w) < 0.01, hint: () => [note3([-0.8, -0.8, 1.5], 'divide by the rate')] },
  ],
});

/** A wheel rolls without slipping: the instantaneous axis is at the contact point. */
const isWheel = defineProbe<{ cx: number; rr: number; s: number; sp: number }, V2>({
  id: 'rigid.instantaneous-screw/rolling-wheel', concept: 'rigid.instantaneous-screw', pattern: 'place-point', prompt: 'Where is the rolling wheel’s instantaneous axis?', difficulty: 2,
  generate: (r) => ({ cx: r.int(-3, 3), rr: r.pick([1, 1.5]), s: r.sign(), sp: r.int(0, 5) * 15 * DEG }),
  scene: ({ cx, rr, s, sp }) => {
    const c: V2 = [cx, -2.6 + rr];
    return grid2(
      seg([-7, -2.6], [7, -2.6], 'given', false, 3), txt([5.5, -3.1], 'ground', 'fixed', 14),
      { k: 'circle', c, r: rr, role: 'given', fill: true },
      ...[0, 1, 2].map((k) => seg(addP(c, mulP([Math.cos(sp + (k * PI) / 3), Math.sin(sp + (k * PI) / 3)], -rr)), addP(c, mulP([Math.cos(sp + (k * PI) / 3), Math.sin(sp + (k * PI) / 3)], rr)), 'fixed')),
      dot(c, 'given'), arr(c, addP(c, [1.5 * s, 0]), 'given', 'v', 3), ...spin2(c, -s, 0.4, 'given'),
      txt([-5, 3.0], 'rolls, no slip', 'given', 18),
    );
  },
  widget: () => ({ k: 'point', start: [5.5, 2.5], snap: 0.5 }),
  truth: ({ cx }) => [cx, -2.6 + 0] as V2,
  judge: (p, { cx }) => { const e = Math.hypot(p[0] - cx, p[1] + 2.6); return { ok: e <= 0.3, err: e }; },
  reveal: ({ cx }) => [...axisDot([cx, -2.6], 'truth', 'axis')],
  hints: ({ cx, rr, s }) => {
    const c: V2 = [cx, -2.6 + rr];
    return [
      [ring(c, 0.35)],
      [note([-5, 2.2], 'contact never slips', 15)],
      [arr(addP(c, [0, rr]), addP(c, [3 * s, rr]), 'hint', 'top: 2v', 2.5)],
      [seg(addP(c, [0, rr + 0.4]), [cx, -3.4], 'hint', true)],
    ];
  },
  misconceptions: [{ test: (p, { cx, rr }) => near(p, [cx, -2.6 + rr], 0.3), hint: () => [note([-5, 1.4], 'the center moves', 16)] }],
});

/** A link turns about its joint; draw vᵇ = Rᵀṗ in the link frame’s own axes. */
const bvLink = defineProbe<{ l: number; w: number; th: number; beta: number }, V2>({
  id: 'rigid.body-velocity/link-vb', concept: 'rigid.body-velocity', pattern: 'place-vector', prompt: 'Draw vᵇ in B’s own axes.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const [l, w] = r.pick([[1.5, 1], [2, 1], [2.5, 1], [1.5, 1.5]] as const), th = r.pick([0, 30, 60, 120, 150, -30]) * DEG, beta = r.pick([0, 90, -90, 180]) * DEG;
      if (angleDiff(th + beta, 0) > 0.3) return { l, w: w * r.sign(), th, beta };
    }
  },
  scene: ({ l, w, th, beta }) => {
    const J: V2 = [-4, -1.2], tip = addP(J, mulP([Math.cos(th), Math.sin(th)], l));
    return grid2(
      { k: 'arm', pts: [J, tip], role: 'given', width: 12 }, ...spin2(J, w, 0.55, 'given'),
      fr(pose(th + beta, tip[0], tip[1]), 'given', 'B', 0.8), fr(pose(0, -6.2, -3), 'fixed', 'S', 0.6),
      txt([-4.2, 3.0], `θ̇ = ${n(w)} rad/s`, 'given', 18),
      ...panel(PANEL, 'B’s own axes', DIV),
    );
  },
  widget: () => ({ k: 'vector', from: PANEL, snap: 0.1 }),
  truth: ({ l, w, beta }) => clP(addP(PANEL, rotP(-beta, [0, w * l]))),
  tolerance: 0.25,
  reveal: ({ l, w, beta }) => [truthArrow(PANEL, addP(PANEL, rotP(-beta, [0, w * l])), 'vᵇ')],
  hints: ({ l, w, th, beta }) => {
    const J: V2 = [-4, -1.2], tip = addP(J, mulP([Math.cos(th), Math.sin(th)], l)), pd = mulP([-Math.sin(th), Math.cos(th)], w * l);
    const a0 = th + beta, a1 = Math.atan2(pd[1], pd[0]);
    return [
      [ring(tip, 0.4)],
      [arr(tip, addP(tip, pd), 'hint', 'ṗ', 2.5)],
      [note([PANEL[0], -3.0], 'same arrow, B’s axes', 15), ring(PANEL, 0.5)],
      [{ k: 'arc', c: tip, r: 0.6, a0, a1: a0 + Math.atan2(Math.sin(a1 - a0), Math.cos(a1 - a0)), role: 'hint', wedge: true }, note(addP(tip, [0, -0.9]), 'angle from x_B', 14)],
    ];
  },
  misconceptions: [
    { test: (v, { l, w, th }) => near(v, addP(PANEL, mulP([-Math.sin(th), Math.cos(th)], w * l))), hint: () => [note([-4.2, 2.3], 'turn into B’s axes', 16)] },
    { test: (v, { l, w, beta }) => near(v, subP(PANEL, rotP(-beta, [0, w * l]))), hint: () => [note([-4.2, 2.3], 'check the spin way', 16)] },
  ],
});

/** A turned body slides: which arrow is vᵇ in its own axes? */
const bvSlide = defineProbe<{ phi: number; pd: V2; ord: number[] }, number>({
  id: 'rigid.body-velocity/sliding-body', concept: 'rigid.body-velocity', pattern: 'pick-picture', prompt: 'Which arrow is vᵇ in B’s axes?', difficulty: 2,
  generate: (r) => { let pd: V2; do pd = [r.int(-2, 2), r.int(-2, 2)]; while (lenP(pd) < 1.4 || pd[0] === 0 || pd[1] === 0); return { phi: r.pick([90, -90]) * DEG, pd, ord: order(r, 4) }; },
  scene: ({ phi, pd }) => grid2(
    { k: 'body', pose: pose(phi, -1, 0), shape: [[-0.9, -0.6], [0.9, -0.6], [0.9, 0.6], [-0.9, 0.6]], role: 'fixed' },
    fr(pose(phi, -1, 0), 'given', 'B', 1), arr([-1, 0], addP([-1, 0], pd), 'given', 'ṗ', 3),
    fr(pose(0, -5.5, -2.5), 'fixed', 'S', 0.8), txt([4.2, 3.0], 'no turning', 'given', 18),
  ),
  widget: ({ phi, pd, ord }) => {
    const kinds: El2[][] = [[arr([0, 0], rotP(-phi, pd), 'given', 'vᵇ', 3)], [arr([0, 0], pd, 'given', 'vᵇ', 3)], [dot([0, 0], 'given', 'vᵇ = 0', 7)], [arr([0, 0], rotP(phi, pd), 'given', 'vᵇ', 3)]];
    return { k: 'choice', options: ord.map((k) => scene2([-3, -2.6, 3, 2.6], fr(pose(0, 0, 0), 'fixed', 'B', 0.9), ...kinds[k]!)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ phi, pd }) => [truthText([4.2, -2.6], `vᵇ = Rᵀṗ = ${fmtV(rotP(-phi, pd))}`, 18)],
  hints: ({ phi, pd }) => [
    [ring([-1, 0], 0.5)],
    [note([4.2, 2.2], 'B moves: not 0', 16)],
    [note([4.2, 1.5], 'measure along B’s axes', 15)],
    [{ k: 'arc', c: [-1, 0], r: 0.7, a0: phi, a1: phi + Math.atan2(Math.sin(Math.atan2(pd[1], pd[0]) - phi), Math.cos(Math.atan2(pd[1], pd[0]) - phi)), role: 'hint', wedge: true }, note([4.2, 0.8], 'angle from x_B', 15)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note([4.2, 0.0], 'B is moving', 16)] },
    { test: (p, { ord }) => ord[p] === 1, hint: () => [note([4.2, 0.0], 'that is in S’s axes', 15)] },
  ],
});

/** |vᵇ| for a frame fixed on a turning link = distance × rate. */
const bvLen = defineProbe<{ l: number; mid: boolean; w: number; th: number }, number>({
  id: 'rigid.body-velocity/length', concept: 'rigid.body-velocity', pattern: 'set-value', prompt: 'How long is vᵇ?', difficulty: 2,
  generate: (r) => ({ l: r.pick([2, 3, 4]), mid: r() < 0.4, w: r.pick([1, 1.5, 2, 3]), th: r.pick([10, 25, 40, 160]) * DEG }),
  scene: ({ l, mid, w, th }) => {
    const J: V2 = [-3.5, -2], u: V2 = [Math.cos(th), Math.sin(th)], d = mid ? l / 2 : l, B = addP(J, mulP(u, d));
    return grid2(
      { k: 'arm', pts: [J, addP(J, mulP(u, l))], role: 'given', width: 12 }, ...spin2(J, 1, 0.6, 'given'),
      fr(pose(th, B[0], B[1]), 'given', 'B', 0.7),
      txt([-4.2, 3.0], `θ̇ = ${n(w)} rad/s`, 'given', 18), txt([-4.2, 2.3], `link l = ${l}`, 'given', 17), txt([-4.2, 1.6], mid ? 'B at mid-link' : 'B at the tip', 'given', 17),
    );
  },
  widget: () => ({ k: 'value', min: 0, max: 12, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ l, mid, w }) => (mid ? l / 2 : l) * w,
  reveal: ({ l, mid, w }) => [truthText([4, -2.6], `|vᵇ| = ${n(mid ? l / 2 : l)} × ${n(w)} = ${n((mid ? l / 2 : l) * w)}`, 20)],
  hints: ({ l, mid, th }) => {
    const J: V2 = [-3.5, -2], u: V2 = [Math.cos(th), Math.sin(th)], B = addP(J, mulP(u, mid ? l / 2 : l));
    return [
      [ring(B, 0.4)],
      [nudge(B, addP(B, mulP(perp(u), 1)), '⟂ link')],
      [seg(J, B, 'hint', false, 4), note([4, 2.2], 'radius = J to B', 16)],
      [note([4, 1.5], '|vᵇ| = |ṗ| = r θ̇', 16)],
    ];
  },
  misconceptions: [
    { test: (p, { l, mid, w }) => mid && Math.abs(p - l * w) < 0.13, hint: () => [note([4, 0.6], 'B is at mid-link', 16)] },
    { test: (p, { w }) => Math.abs(p - w) < 0.13, hint: () => [note([4, 0.6], 'times the radius', 16)] },
  ],
});

// ═════════════════════════ adjoint ═════════════════════════
const W0: V2 = [-4, -0.5];
const wpt = (p: V2): V2 => addP(W0, p);
/** Signed angle (radians) from a to b, in (−π, π]. */
const angTo = (a: number, b: number) => Math.atan2(Math.sin(b - a), Math.cos(b - a));

/** Given Vᵇ and the pose g, draw vˢ = R vᵇ + p × (R ωᵇ) at S’s origin. */
const adVbVs = defineProbe<{ phi: number; p: V2; vb: V2; w: number }, V2>({
  id: 'rigid.adjoint/vb-to-vs', concept: 'rigid.adjoint', pattern: 'place-vector', prompt: 'Draw vˢ at S’s origin.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const phi = r.pick([0, 90, 180, -90]) * DEG, p: V2 = [r.int(-5, -1), r.pick([-2, -1, 1, 2])], vb: V2 = [r.int(-2, 2), r.int(-1, 1)], w = r.sign();
      const vs = adP(g3(pose(phi, p[0], p[1])), vb, w).v;
      if (lenP(vb) >= 1 && lenP(vs) <= 3.3 && lenP(vs) > 0.4 && !near(vs, rotP(phi, vb), 0.6)) return { phi, p, vb, w };
    }
  },
  scene: ({ phi, p, vb, w }) => grid2(
    { k: 'body', pose: pose(phi, p[0], p[1]), shape: [[-0.6, -0.45], [0.6, -0.45], [0.6, 0.45], [-0.6, 0.45]], role: 'fixed' },
    fr(pose(phi, p[0], p[1]), 'given', 'B', 0.8), arr(p, addP(p, rotP(phi, vb)), 'given', 'vᵇ', 3), ...spin2(p, w, 0.7, 'given'),
    fr(pose(0, 0, 0), 'fixed', 'S', 0.7),
    txt([4.5, 3.0], `vᵇ = (${n(vb[0])}, ${n(vb[1])}, 0)`, 'given', 17), txt([4.5, 2.35], `ωᵇ = (0, 0, ${n(w)})`, 'given', 17), txt([4.5, 1.7], 'Vˢ = Ad_g Vᵇ', 'given', 17),
  ),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ phi, p, vb, w }) => adP(g3(pose(phi, p[0], p[1])), vb, w).v,
  tolerance: 0.2,
  reveal: ({ phi, p, vb, w }) => [truthArrow([0, 0], adP(g3(pose(phi, p[0], p[1])), vb, w).v, 'vˢ')],
  hints: ({ phi, p, vb, w }) => {
    const lever = subP(adP(g3(pose(phi, p[0], p[1])), vb, w).v, rotP(phi, vb));
    return [
      [ring([0, 0], 0.4), ring(p, 0.5)],
      [arr([0, 0], rotP(phi, vb), 'hint', 'R vᵇ', 2.5)],
      [nudge([0, 0], mulP(unitP(lever), 0.8), '+ p × Rω')],
      [arr([0, 0], lever, 'hint', 'p × Rω', 2.5)],
    ];
  },
  misconceptions: [
    { test: (v, { phi, vb }) => near(v, rotP(phi, vb)), hint: () => [note([4.5, 0.8], 'add the lever p × ω', 15)] },
    { test: (v, { phi, p, vb, w }) => near(v, addP(vb, subP(adP(g3(pose(phi, p[0], p[1])), vb, w).v, rotP(phi, vb)))) && phi !== 0, hint: () => [note([4.5, 0.8], 'rotate vᵇ by R', 16)] },
  ],
});

/** Draw a 6×6 adjoint with the top-right block hidden except one '?'. */
function adMat(A: number[][], i: number, j: number, at: V2): El2[] {
  const rows = A.map((row, r) => row.map((x, c): string | number => (r < 3 && c >= 3 ? (r === i && c === j ? '?' : '·') : cl(x))));
  return mat(at, rows, 'given', 0.78, 0.48, 16);
}
const hatRows = (p: readonly number[]) => hat(p).map((r) => r.map((x) => cl(x)));
const ADAT: V2 = [-0.9, 0];

/** Fill one entry of the p̂R block of Ad_g. */
const adBlock = defineProbe<{ phi: number; p: V3; i: number; j: number }, number>({
  id: 'rigid.adjoint/block-entry', concept: 'rigid.adjoint', pattern: 'set-value', prompt: 'Fill the ? in Ad_g.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const phi = r.pick([0, 90]) * DEG, p: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 1)];
      const A = adjoint(homog(rotZ(phi), p)), cells: [number, number][] = [];
      for (let i = 0; i < 3; i++) for (let j = 3; j < 6; j++) if (Math.abs(A[i]![j]!) > 0.5) cells.push([i, j]);
      if (cells.length >= 2) { const [i, j] = r.pick(cells); return { phi, p, i, j }; }
    }
  },
  scene: ({ phi, p, i, j }) => grid2(
    txt([-5.6, 0], 'Ad_g =', 'given', 24), ...adMat(adjoint(homog(rotZ(phi), p)), i, j, ADAT),
    txt([cellAt(ADAT, 6, 6, 0, 1, 0.78, 0.48)[0], 1.85], 'R', 'fixed', 15), txt([cellAt(ADAT, 6, 6, 0, 4, 0.78, 0.48)[0], 1.85], 'p̂R', 'fixed', 15),
    txt([4.9, 3.0], phi ? 'R = Rz(90°)' : 'R = I', 'given', 18), txt([4.9, 2.35], `p = ${fmtV(p)}`, 'given', 18),
  ),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 1, start: -3, display: 'slider' }),
  truth: ({ phi, p, i, j }) => cl(adjoint(homog(rotZ(phi), p))[i]![j]!),
  reveal: ({ phi, p, i, j }) => [{ k: 'circle', c: cellAt(ADAT, 6, 6, i, j, 0.78, 0.48), r: 0.3, role: 'truth' }, truthText([4.9, -3.0], `? = ${n(cl(adjoint(homog(rotZ(phi), p))[i]![j]!))}`, 22)],
  hints: ({ phi, p, i, j }) => [
    [box(cellAt(ADAT, 6, 6, 1, 4, 0.78, 0.48), 2.5, 1.5), box(cellAt(ADAT, 6, 6, i, j, 0.78, 0.48), 0.6, 0.45)],
    [note([4.9, 1.6], 'this block = p̂R', 16)],
    [note([3.6, 0.6], 'p̂ =', 15), ...mat([5.3, 0.6], hatRows(p), 'hint', 0.55, 0.42, 14)],
    [note([3.6, -1.3], 'R =', 15), ...mat([5.3, -1.3], rotZ(phi).map((r) => r.map(cl)), 'hint', 0.55, 0.42, 14), note([4.9, -2.3], `row ${i + 1} · col ${j - 2}`, 15)],
  ],
  misconceptions: [
    { test: (v, { phi, p, i, j }) => phi !== 0 && v === cl(hatRows(p)[i]![j - 3]!) && v !== cl(adjoint(homog(rotZ(phi), p))[i]![j]!), hint: () => [note([-0.9, -2.3], 'then multiply by R', 15)] },
    { test: (v, { phi, p, i, j }) => v === -cl(adjoint(homog(rotZ(phi), p))[i]![j]!), hint: () => [note([-0.9, -2.3], 'check the sign', 16)] },
  ],
});

/** p = 0: Ad_g just rotates both parts of the twist. */
const adPzero = defineProbe<{ phi: number; av: number; aw: number; ord: number[] }, number>({
  id: 'rigid.adjoint/p-zero', concept: 'rigid.adjoint', pattern: 'pick-picture', prompt: 'p = 0: which is Ad_g ξ?', difficulty: 2,
  generate: (r) => { const av = r.int(0, 7) * 45 * DEG; return { phi: r.pick([90, -90, 45, 135]) * DEG, av, aw: av + r.pick([90, 135, -90]) * DEG, ord: order(r, 4) }; },
  scene: ({ phi, av, aw }) => grid2(
    fr(pose(0, 0, 0), 'fixed', 'S', 0.7),
    arr([0, 0], mulP([Math.cos(av), Math.sin(av)], 2), 'given', 'v', 3), arr([0, 0], mulP([Math.cos(aw), Math.sin(aw)], 1.5), 'given', 'ω', 3),
    { k: 'arc', c: [0, 0], r: 0.6, a0: 0, a1: phi, role: 'given' }, txt([-4.8, 3.0], `g: turn ${n(Math.round(phi / DEG))}°`, 'given', 18), txt([-4.8, 2.3], 'p = 0', 'given', 18),
    txt([4.8, 3.0], 'ξ = (v, ω)', 'given', 18),
  ),
  widget: ({ phi, av, aw, ord }) => {
    const V = (a: number) => mulP([Math.cos(a), Math.sin(a)], 1.8), Wv = (a: number) => mulP([Math.cos(a), Math.sin(a)], 1.35);
    const kinds: [number, number][] = [[av + phi, aw + phi], [av + phi, aw], [av, aw + phi], [av, aw]];
    return { k: 'choice', options: ord.map((k) => scene2([-2.6, -2.3, 2.6, 2.3], fr(pose(0, 0, 0), 'fixed', undefined, 0.5), arr([0, 0], V(kinds[k]![0]), 'given', 'v', 3), arr([0, 0], Wv(kinds[k]![1]), 'given', 'ω', 3))) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ phi, av, aw }) => [truthArrow([0, 0], mulP([Math.cos(av + phi), Math.sin(av + phi)], 2), 'Rv'), truthArrow([0, 0], mulP([Math.cos(aw + phi), Math.sin(aw + phi)], 1.5), 'Rω')],
  hints: ({ phi, av }) => [
    [box([-4.8, 2.3], 2.0, 0.6)],
    [note([4.8, 2.2], 'no lever term', 16)],
    [note([4.8, 1.5], 'Ad = [R 0; 0 R]', 16)],
    [arr([0, 0], mulP([Math.cos(av + phi), Math.sin(av + phi)], 2), 'hint', 'R v', 2.5)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 1 || ord[p] === 2, hint: () => [note([4.8, 0.6], 'R turns both parts', 16)] }],
});

/** Given Vˢ and g, draw vᵇ in B’s axes: Vᵇ = Ad_(g⁻¹) Vˢ. */
const aiVsVb = defineProbe<{ phi: number; p: V2; vs: V2; w: number }, V2>({
  id: 'rigid.adjoint-inverse/vs-to-vb', concept: 'rigid.adjoint-inverse', pattern: 'place-vector', prompt: 'Draw vᵇ in B’s own axes.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const phi = r.pick([0, 90, -90, 180]) * DEG, p: V2 = [r.int(-2, 2), r.int(-2, 2)], vs: V2 = [r.int(-2, 2), r.int(-1, 1)], w = r.sign();
      const vb = adP(invSE3(g3(pose(phi, p[0], p[1]))), vs, w).v;
      if (lenP(p) >= 1 && lenP(vs) >= 1 && lenP(vb) <= 2.5 && lenP(vb) > 0.4 && Math.abs(wpt(addP(p, addP(vs, wx(w, p))))[1]) < 3.4) return { phi, p, vs, w };
    }
  },
  scene: ({ phi, p, vs, w }) => grid2(
    fr(pose(0, W0[0], W0[1]), 'fixed', 'S', 0.7), arr(W0, wpt(vs), 'given', 'vˢ', 3),
    fr(pose(phi, wpt(p)[0], wpt(p)[1]), 'given', 'B', 0.8), ...spin2(wpt(p), w, 0.55, 'given'),
    txt([-4.2, 3.0], `ωˢ = (0, 0, ${n(w)})`, 'given', 17),
    ...panel(PANEL, 'B’s own axes', DIV),
  ),
  widget: () => ({ k: 'vector', from: PANEL, snap: 0.5 }),
  truth: ({ phi, p, vs, w }) => clP(addP(PANEL, adP(invSE3(g3(pose(phi, p[0], p[1]))), vs, w).v)),
  tolerance: 0.2,
  reveal: ({ phi, p, vs, w }) => [truthArrow(PANEL, addP(PANEL, adP(invSE3(g3(pose(phi, p[0], p[1]))), vs, w).v), 'vᵇ')],
  hints: ({ phi, p, vs, w }) => {
    const pd = addP(vs, wx(w, p)), B = wpt(p), a1 = Math.atan2(pd[1], pd[0]);
    return [
      [ring(B, 0.45)],
      [arr(B, addP(B, pd), 'hint', 'vˢ + ω × p', 2.5)],
      [note([PANEL[0], -3.0], 'turn by Rᵀ', 15), ring(PANEL, 0.5)],
      [{ k: 'arc', c: B, r: 0.6, a0: phi, a1: phi + angTo(phi, a1), role: 'hint', wedge: true }, note(addP(B, [0, -0.9]), 'angle from x_B', 14)],
    ];
  },
  misconceptions: [
    { test: (v, { phi, vs }) => near(v, addP(PANEL, rotP(-phi, vs))), hint: () => [note([-4.2, 2.3], 'add ω × p first', 16)] },
    { test: (v, { p, vs, w, phi }) => phi !== 0 && near(v, addP(PANEL, addP(vs, wx(w, p)))), hint: () => [note([-4.2, 2.3], 'turn into B’s axes', 16)] },
  ],
});

/** Build Ad of a product (or of its inverse) from the factors’ adjoints. */
const aiOrder = defineProbe<{ inv: boolean; shown: number[] }, number[]>({
  id: 'rigid.adjoint-inverse/order-product', concept: 'rigid.adjoint-inverse', pattern: 'order-steps', prompt: 'Order the factors, left to right.', difficulty: 3,
  generate: (r) => { const inv = r() < 0.5, seq = inv ? [1, 0, 2] : [0, 1, 2]; let shown: number[]; do shown = scramble(r, 3); while (shown.every((k, j) => k === seq[j])); return { inv, shown }; },
  scene: ({ inv }) => grid2(
    fr(pose(0, -5.5, -2.2), 'fixed', 'A', 0.8), fr(pose(0.5, -2, -0.6), 'given', 'B', 0.8), fr(pose(1.1, 1.5, -2), 'given', 'C', 0.8),
    arr([-5.2, -1.9], [-2.3, -0.8], 'given', 'g1', 2), arr([-1.6, -0.8], [1.2, -1.8], 'given', 'g2', 2),
    txt([0, 2.6], inv ? 'Ad_((g1 g2)⁻¹) ξ = ?' : 'Ad_(g1 g2) ξ = ?', 'given', 26),
  ),
  widget: ({ inv, shown }) => ({ k: 'order', tiles: shown.map((k) => (inv ? ['Ad_(g1⁻¹)', 'Ad_(g2⁻¹)', 'ξ'] : ['Ad_g1', 'Ad_g2', 'ξ'])[k]!) }),
  truth: ({ inv, shown }) => (inv ? [1, 0, 2] : [0, 1, 2]).map((k) => shown.indexOf(k)),
  reveal: ({ inv }) => [truthText([0, 1.6], inv ? '= Ad_(g2⁻¹) Ad_(g1⁻¹) ξ' : '= Ad_g1 Ad_g2 ξ', 24)],
  hints: ({ inv }) => [
    [box([0, 2.6], 7.0, 0.9)],
    [note([4.8, 0.6], 'chains like poses', 15)],
    [note([4.8, -0.1], inv ? '(g1g2)⁻¹ = g2⁻¹g1⁻¹' : 'g1 g2: g1 first', 16)],
    [note([4.8, -0.8], 'ξ goes last', 16)],
  ],
  misconceptions: [{ test: (p, { inv, shown }) => p.map((j) => shown[j]).join() === (inv ? [0, 1, 2] : [1, 0, 2]).join(), hint: ({ inv }) => [note([4.8, -1.6], inv ? 'inverse flips the order' : 'keep g1 before g2', 15)] }],
});

/** Fill one entry of the top-right block −Rᵀp̂ of Ad_(g⁻¹). */
const aiBlock = defineProbe<{ phi: number; p: V3; i: number; j: number }, number>({
  id: 'rigid.adjoint-inverse/top-right-block', concept: 'rigid.adjoint-inverse', pattern: 'set-value', prompt: 'Fill the ? in Ad_(g⁻¹).', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const phi = r.pick([0, 90]) * DEG, p: V3 = [r.int(-2, 2), r.int(-2, 2), r.int(0, 1)];
      const A = adjoint(invSE3(homog(rotZ(phi), p))), B = adjoint(homog(rotZ(phi), p)), cells: [number, number][] = [];
      for (let i = 0; i < 3; i++) for (let j = 3; j < 6; j++) if (Math.abs(A[i]![j]!) > 0.5 && Math.abs(A[i]![j]! - B[i]![j]!) > 0.5) cells.push([i, j]);
      if (cells.length >= 1) { const [i, j] = r.pick(cells); return { phi, p, i, j }; }
    }
  },
  scene: ({ phi, p, i, j }) => grid2(
    txt([-5.6, 0], 'Ad_(g⁻¹) =', 'given', 22), ...adMat(adjoint(invSE3(homog(rotZ(phi), p))), i, j, ADAT),
    txt([4.9, 3.0], phi ? 'R = Rz(90°)' : 'R = I', 'given', 18), txt([4.9, 2.35], `p = ${fmtV(p)}`, 'given', 18),
  ),
  widget: () => ({ k: 'value', min: -3, max: 3, step: 1, start: -3, display: 'slider' }),
  truth: ({ phi, p, i, j }) => cl(adjoint(invSE3(homog(rotZ(phi), p)))[i]![j]!),
  reveal: ({ phi, p, i, j }) => [{ k: 'circle', c: cellAt(ADAT, 6, 6, i, j, 0.78, 0.48), r: 0.3, role: 'truth' }, truthText([4.9, -3.0], `? = ${n(cl(adjoint(invSE3(homog(rotZ(phi), p)))[i]![j]!))}`, 22)],
  hints: ({ p, i, j }) => [
    [box(cellAt(ADAT, 6, 6, 1, 4, 0.78, 0.48), 2.5, 1.5), box(cellAt(ADAT, 6, 6, i, j, 0.78, 0.48), 0.6, 0.45)],
    [note([4.9, 1.6], 'g⁻¹ = (Rᵀ, −Rᵀp)', 16)],
    [note([4.9, 0.9], 'block = −Rᵀ p̂', 16)],
    [note([3.6, -0.6], 'p̂ =', 15), ...mat([5.3, -0.6], hatRows(p), 'hint', 0.55, 0.42, 14), note([4.9, -1.7], `row ${i + 1} · col ${j - 2}`, 15)],
  ],
  misconceptions: [
    { test: (v, { phi, p, i, j }) => v === cl(adjoint(homog(rotZ(phi), p))[i]![j]!), hint: () => [note([-0.9, -2.3], 'that is Ad_g’s block', 15)] },
    { test: (v, { phi, p, i, j }) => v === -cl(adjoint(invSE3(homog(rotZ(phi), p)))[i]![j]!), hint: () => [note([-0.9, -2.3], 'check the sign', 16)] },
  ],
});

/** g moves a hinge axis (⊙ at q): where is the new axis g q? */
const conjAxis = defineProbe<{ q: V2; g: Pose2 }, V2>({
  id: 'rigid.adjoint-twist-conjugation/move-axis', concept: 'rigid.adjoint-twist-conjugation', pattern: 'place-point', prompt: 'g moves the axis. Where is it now?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-2, 2), r.int(-2, 2)], g = pose(r.pick([90, -90, 180]) * DEG, r.int(-4, 4), r.int(-2, 2)), nq = clP(applyP(g, q));
      if (lenP(q) >= 1 && inView(nq, [g.x, g.y]) && Math.hypot(g.x, g.y) >= 1.5 && !near(nq, q, 0.6) && !near(nq, addP(q, [g.x, g.y]), 0.6)) return { q, g };
    }
  },
  scene: ({ q, g }) => grid2(
    fr(pose(0, 0, 0), 'fixed', 'S', 0.8), fr(g, 'given', 'g', 0.8), arr([0, 0], mulP([g.x, g.y], 0.85), 'fixed', undefined, 1.5),
    ...axisDot(q, 'given', 'ξ axis'), txt([-5, 3.0], 'g ξ̂ g⁻¹ = ?', 'given', 20),
  ),
  widget: () => ({ k: 'point', start: [6, 3], snap: 0.5 }),
  truth: ({ q, g }) => clP(applyP(g, q)),
  tolerance: 0.2,
  reveal: ({ q, g }) => [...axisDot(clP(applyP(g, q)), 'truth', 'new axis'), seg([g.x, g.y], applyP(g, q), 'truth', true)],
  hints: ({ q, g }) => [
    [ring(q, 0.45), ring([0, 0], 0.45)],
    [note([-5, 2.2], 'q rides with S → g', 15)],
    [seg([0, 0], q, 'hint', true), arr([g.x, g.y], addP([g.x, g.y], q), 'hint', 'unturned', 2)],
    [{ k: 'arc', c: [g.x, g.y], r: lenP(q), a0: Math.atan2(q[1], q[0]), a1: Math.atan2(q[1], q[0]) + g.t, role: 'hint' }],
  ],
  misconceptions: [
    { test: (p, { q, g }) => near(p, addP(q, [g.x, g.y])), hint: () => [note([-5, 1.4], 'turn q with g too', 16)] },
    { test: (p, { q, g }) => near(p, rotP(g.t, q)), hint: () => [note([-5, 1.4], 'then shift by p', 16)] },
  ],
});

/** Coordinates of g ξ̂ g⁻¹ for a hinge twist: draw its v = −ω × (g q). */
const conjCoords = defineProbe<{ q: V2; g: Pose2; w: number }, V2>({
  id: 'rigid.adjoint-twist-conjugation/coords', concept: 'rigid.adjoint-twist-conjugation', pattern: 'place-vector', prompt: 'Draw v of the moved twist at O.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-2, 2), r.int(-2, 2)], g = pose(r.pick([90, -90, 180]) * DEG, r.int(-3, 3), r.int(-2, 2)), w = r.sign(), nq = applyP(g, q);
      if (lenP(q) >= 1 && lenP(nq) >= 1.2 && lenP(nq) <= 3.3 && inView([g.x, g.y]) && !near(nq, q, 0.6) && lenP(subP([g.x, g.y], [0, 0])) >= 1) return { q, g, w };
    }
  },
  scene: ({ q, g, w }) => grid2(
    fr(pose(0, 0, 0), 'fixed', 'S', 0.8), fr(g, 'given', 'g', 0.8),
    ...axisDot(q, 'given', 'q'), ...spin2(q, w, 0.5, 'given'),
    txt([-5, 3.0], `ξ: hinge, ω = ${n(w)}`, 'given', 17), txt([-5, 2.3], 'Ad_g ξ = ?', 'given', 20),
  ),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ q, g, w }) => adP(g3(g), mulP(wx(w, q), -1), w).v,
  tolerance: 0.2,
  reveal: ({ q, g, w }) => [truthArrow([0, 0], adP(g3(g), mulP(wx(w, q), -1), w).v, 'v′'), ...axisDot(clP(applyP(g, q)), 'truth', 'q′')],
  hints: ({ q, g }) => {
    const nq = clP(applyP(g, q));
    return [
      [ring(q, 0.45), ring([g.x, g.y], 0.45)],
      [note([-5, 1.5], 'move the axis', 15)],
      [mark(nq, 'q′ = g q')],
      [seg(nq, [0, 0], 'hint', true), note([-5, 0.8], 'v′ = −ω × q′', 16)],
    ];
  },
  misconceptions: [
    { test: (v, { q, w }) => near(v, mulP(wx(w, q), -1)), hint: () => [note([-5, 0.0], 'the axis moved', 16)] },
    { test: (v, { q, g, w }) => near(v, rotP(g.t, mulP(wx(w, q), -1))), hint: () => [note([-5, 0.0], 'shift counts too', 16)] },
  ],
});

/** Side view of a screw (wave spacing ∝ pitch) moved by g: pick the moved screw. */
const conjPitch = defineProbe<{ h: number; ord: number[] }, number>({
  id: 'rigid.adjoint-twist-conjugation/pitch-same', concept: 'rigid.adjoint-twist-conjugation', pattern: 'pick-picture', prompt: 'g moves this screw. Which is the result?', difficulty: 2,
  generate: (r) => ({ h: r.pick([0.5, 1]), ord: order(r, 4) }),
  scene: ({ h }) => grid2(
    seg([-4, -3.2], [-4, 3.2], 'given', false, 2), { k: 'param', f: (s) => [-4 + 0.45 * Math.sin((2 * PI * (6 * s - 3)) / (2.4 * h)), 6 * s - 3], from: 0, to: 1, role: 'given', width: 2 },
    txt([-5.6, 2.6], `h = ${n(h)}`, 'given', 20),
    arr([-3.2, 0.5], [0.6, 0.5], 'fixed', 'g: turn + shift', 2), seg([1, 0], [6.5, 0], 'fixed', true, 2), txt([3.8, -0.6], 'moved axis', 'fixed', 15),
  ),
  widget: ({ h, ord }) => {
    const wave = (hh: number): El2 => ({ k: 'param', f: (s) => [-2.7 + 5.4 * s, 0.45 * Math.sin((2 * PI * (5.4 * s)) / (2.4 * hh))], from: 0, to: 1, role: 'given', width: 2 });
    const kinds: El2[][] = [[wave(h), txt([0, -1.2], `h = ${n(h)}`, 'given', 18)], [wave(2 * h), txt([0, -1.2], `h = ${n(2 * h)}`, 'given', 18)], [wave(h / 2), txt([0, -1.2], `h = ${n(h / 2)}`, 'given', 18)], [...spin2([0, 0.2], 1, 0.5, 'given'), txt([0, -1.2], 'h = 0', 'given', 18)]];
    return { k: 'choice', options: ord.map((k) => scene2([-3, -1.7, 3, 1.2], seg([-2.8, 0], [2.8, 0], 'fixed', false, 1.5), ...kinds[k]!)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ h }) => [truthText([3.8, 2.4], `still h = ${n(h)}`, 22)],
  hints: () => [
    [ring([-4, 0], 0.9)],
    [note([3.8, 2.6], 'g is rigid', 18)],
    [note([3.8, 1.9], 'slide per turn', 16)],
    [note([3.8, -1.4], 'same spacing', 16)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] !== 0, hint: () => [note([3.8, -2.2], 'moving keeps the pitch', 15)] }],
});

/** g(θ) = e^(ξθ) g(0): Vˢ = ξ θ̇, the velocity of the body point at O. */
const smVs = defineProbe<{ q: V2; td: number; a: number }, V2>({
  id: 'rigid.screw-motion-velocity/vs', concept: 'rigid.screw-motion-velocity', pattern: 'place-vector', prompt: 'Draw vˢ at S’s origin.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-3, 3), r.int(-2, 2)], td = r.pick([1, -1, 2, -2]);
      if (lenP(q) >= 1.2 && lenP(q) * Math.abs(td) <= 3.3) return { q, td, a: r.int(0, 7) * 45 * DEG };
    }
  },
  scene: ({ q, td, a }) => {
    const B = addP(q, mulP([Math.cos(a), Math.sin(a)], 1.8));
    return grid2(
      { k: 'arm', pts: [q, B], role: 'given', width: 11 }, ...axisDot(q, 'given', 'q'), ...spin2(q, td, 0.55, 'given'),
      fr(pose(a, B[0], B[1]), 'given', 'B', 0.7), fr(pose(0, 0, 0), 'fixed', 'S', 0.7),
      txt([-5.1, 3.0], 'ξ: unit hinge at q', 'given', 16), txt([-5.1, 2.35], `θ̇ = ${n(td)}`, 'given', 18),
    );
  },
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ q, td }) => clP(mulP(wx(td, q), -1)),
  tolerance: 0.2,
  reveal: ({ q, td }) => [truthArrow([0, 0], clP(mulP(wx(td, q), -1)), 'vˢ')],
  hints: ({ q, td }) => [
    [ring([0, 0], 0.4)],
    [note([-5.1, 1.5], 'Vˢ = ξ θ̇', 18)],
    [seg(q, [0, 0], 'hint', true), nudge([0, 0], mulP(unitP(mulP(wx(td, q), -1)), 0.8))],
    [note([-5.1, 0.8], `|vˢ| = |θ̇|·|q| ≈ ${n(Math.abs(td) * lenP(q), 1)}`, 15)],
  ],
  misconceptions: [
    { test: (v, { q, td, a }) => near(v, wx(td, mulP([Math.cos(a), Math.sin(a)], 1.8))), hint: () => [note([-5.1, 0.0], 'at O, not at B', 16)] },
    { test: (v, { q, td }) => Math.abs(td) === 2 && near(v, mulP(wx(Math.sign(td), q), -1)), hint: () => [note([-5.1, 0.0], 'times θ̇', 16)] },
  ],
});

/** Vᵇ’s axis in the body frame is g(0)⁻¹ q. */
const smVbAxis = defineProbe<{ q: V2; g0: Pose2 }, V2>({
  id: 'rigid.screw-motion-velocity/vb-axis', concept: 'rigid.screw-motion-velocity', pattern: 'place-point', prompt: 'In B’s axes, where is the axis?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-2, 2), r.int(-2, 2)], g0 = pose(r.pick([90, -90, 180, 45]) * DEG, r.int(-2, 2), r.int(-2, 2)), qb = invApplyP(g0, q);
      if (Math.abs(qb[0]) <= 2.5 && Math.abs(qb[1]) <= 2.5 && lenP(qb) >= 1 && !near(qb, subP(q, [g0.x, g0.y]), 0.5) && !near(qb, q, 0.5) && Math.hypot(g0.x, g0.y) >= 1) return { q, g0 };
    }
  },
  scene: ({ q, g0 }) => grid2(
    fr(pose(0, W0[0], W0[1]), 'fixed', 'S', 0.7), ...axisDot(wpt(q), 'given', 'axis'),
    fr(pose(g0.t, wpt([g0.x, g0.y])[0], wpt([g0.x, g0.y])[1]), 'given', 'B = g(0)', 0.8),
    txt([-4.2, 3.0], 'Vᵇ = Ad_(g(0)⁻¹) ξθ̇', 'given', 16),
    ...panel(PANEL, 'B’s own axes', DIV),
  ),
  widget: () => ({ k: 'point', start: [6.6, -3], snap: 0.1 }),
  truth: ({ q, g0 }) => clP(addP(PANEL, invApplyP(g0, q))),
  tolerance: 0.2,
  reveal: ({ q, g0 }) => [...axisDot(clP(addP(PANEL, invApplyP(g0, q))), 'truth', 'axis in B')],
  hints: ({ q, g0 }) => {
    const B = wpt([g0.x, g0.y]), Q = wpt(q), ex: V2 = [Math.cos(g0.t), Math.sin(g0.t)], ey = perp(ex), qb = invApplyP(g0, q);
    return [
      [ring(Q, 0.45), ring(B, 0.45)],
      [arr(B, Q, 'hint', 'B to axis', 2.5)],
      [note([PANEL[0], -3.0], 'use B’s axes', 15), seg(addP(B, mulP(ex, -3)), addP(B, mulP(ex, 3)), 'hint', true), seg(addP(B, mulP(ey, -3)), addP(B, mulP(ey, 3)), 'hint', true)],
      [mark(addP(B, mulP(ex, qb[0])), `x_B: ${n(cl(qb[0]), 1)}`)],
    ];
  },
  misconceptions: [
    { test: (p, { q, g0 }) => near(p, addP(PANEL, subP(q, [g0.x, g0.y]))), hint: () => [note([-4.2, 2.3], 'turn into B’s axes', 16)] },
    { test: (p, { q }) => near(p, addP(PANEL, q)), hint: () => [note([-4.2, 2.3], 'measure from B', 16)] },
  ],
});

/** When are Vˢ and Vᵇ of a screw motion equal? When g(0) = I. */
const smCoincide = defineProbe<{ q: V2; t: V2; phi: number; c: V2; ord: number[] }, number>({
  id: 'rigid.screw-motion-velocity/coincide', concept: 'rigid.screw-motion-velocity', pattern: 'pick-picture', prompt: 'Where does B start so Vˢ = Vᵇ?', difficulty: 2,
  generate: (r) => {
    let q: V2; do q = [r.int(-1, 1), r.int(-1, 1)]; while (lenP(q) < 1);
    let c: V2; do c = [r.int(-1, 1), r.int(-1, 1)]; while (near(c, q, 0.5) || lenP(c) < 0.5);
    return { q, t: [r.pick([-1.5, 1.5]), r.pick([-1, 1])], phi: r.pick([90, -90]) * DEG, c, ord: order(r, 4) };
  },
  scene: ({ q }) => grid2(
    fr(pose(0, -2, -0.5), 'fixed', 'S', 0.9), ...axisDot(addP([-2, -0.5], q), 'given', 'axis'),
    txt([3.6, 2.6], 'Vˢ = ξ θ̇', 'given', 22), txt([3.6, 1.7], 'Vᵇ = Ad_(g(0)⁻¹) ξ θ̇', 'given', 18),
  ),
  widget: ({ q, t, phi, c, ord }) => {
    const gs: Pose2[] = [pose(0, 0, 0), pose(0, t[0], t[1]), pose(phi, 0, 0), rotateAbout(c, phi, pose(0, 0, 0))];
    return { k: 'choice', options: ord.map((k) => scene2([-2.8, -2.3, 2.8, 2.3], fr(pose(0, 0, 0), 'fixed', 'S', 0.9), ...axisDot(q, 'given'), fr(gs[k]!, 'given', 'B', 0.9, k === 0))) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: () => [truthText([3.6, -2.6], 'g(0) = I', 24)],
  hints: () => [
    [box([3.6, 1.7], 5.4, 0.7)],
    [note([3.6, 0.8], 'when is Ad = I?', 16)],
    [note([3.6, 0.1], 'Ad_I = I', 18)],
    [note([3.6, -0.6], 'B starts on S', 16)],
  ],
  misconceptions: [{ test: (p, { ord }) => ord[p] === 1, hint: () => [note([3.6, -1.4], 'a shift moves the axis', 15)] }],
});

// @@MORE@@

export const probes = [
  s2tDrawV, s2tSlide, s2tScrewV,
  t2sAxis, t2sPitch, t2sSlide,
  jsPitch, jsUnit, jsTurn,
  apSame, apOnAxis, apOff,
  chCenter, chSlide, chInfinite,
  rpVel, rpCount, rpSketch, skewEntry, skewPick, skewArrow, wsDraw, wsPoint, wsStill, wbAircraft, wbPoint, wbFixed, avRotate, avHinge, avOrder,
  svTrans, svShape, svVector, svmOrigin, svmAny, svmMove, isTwo, isPitch, isWheel, bvLink, bvSlide, bvLen,
  adVbVs, adBlock, adPzero, aiVsVb, aiOrder, aiBlock, conjAxis, conjCoords, conjPitch, smVs, smVbAxis, smCoincide,
  // @@NAMES@@
];
void [hat, invSE3, applySE3, scramble, truthPoint, invApplyP, applyP, adP, g3, dot, P, mark];
