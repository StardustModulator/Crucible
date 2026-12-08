// Rigid motion IV: screws ↔ twists, velocities (ωˢ, ωᵇ, Vˢ, Vᵇ), adjoints, chains and wrenches.
// Every probe is a picture: frames that move, points carried along, spin arrows, the screw axis
// as a ⊙ in a top view (axis ∥ z) or as a dashed line in 3D. Planar pictures use ω = (0, 0, w):
// then ω × q = w·(−q_y, q_x) and a revolute twist about q has v = w·(q_y, −q_x).
import {
  defineProbe, scene2, scene3, ring, nudge, note, box, mark, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, truthFrame, scramble, n, DEG, PI, v3,
  type El2, type El3, type V2, type V3, type Scene2, type Scene3, type Role, type Pose2, type Rng,
} from '../kit.ts';
import type { ProbeDef, El } from '@crucible/engine';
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
/** Distance from point p to the segment [a, b]. */
const segDist = (p: V2, a: V2, b: V2) => { const d = subP(b, a), L = d[0] * d[0] + d[1] * d[1], t = L ? Math.max(0, Math.min(1, ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / L)) : 0; return lenP(subP(p, addP(a, mulP(d, t)))); };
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

/** A twist with a slide part: only the flat part of v (⟂ ω) locates the axis, q = ω × v / |ω|². */
const t2sAxisPitch = defineProbe<{ a: number; b: number; c: number; w: number }, V3>({
  id: 'rigid.twist-to-screw/axis-with-pitch', concept: 'rigid.twist-to-screw', pattern: 'place-point', prompt: 'Place a point on the screw axis.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const a = r.int(-2, 2), b = r.int(-2, 2), c = r.sign() * r.pick([1, 2]), w = r.pick([1, -1, 2]), q: V2 = [-b / w, a / w];
      if (lenP(q) >= 0.9 && Math.max(Math.abs(q[0]), Math.abs(q[1])) <= 2) return { a, b, c, w };
    }
  },
  scene: ({ a, b, c, w }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'S' },
    arr3([0, 0, 0], [a, b, c], 'given', 'v', 4),
    arr3([0, 0, 0], [0, 0, w], 'accent', 'ω', 4),
    t3([-2.2, 2.2, 2.4], `v = (${n(a)}, ${n(b)}, ${n(c)})`), t3([-2.2, 2.2, 2.0], `ω = (0, 0, ${n(w)})`),
  ], cam(7, [0, 0, 0.5], -0.8, 0.5)),
  widget: () => ({ k: 'point3', start: [1.5, -1.5, 0], snap: 0.05 }),
  truth: ({ a, b, w }) => cl3([-b / w, a / w, 0]),
  // any point of the vertical axis line counts: judge the floor position only
  judge: (p, { a, b, w }) => { const e = Math.hypot(p[0] - -b / w, p[1] - a / w); return { ok: e <= 0.2, err: e }; },
  reveal: ({ a, b, c, w }) => {
    const q: V3 = cl3([-b / w, a / w, 0]), xi: Twist = [a, b, c, 0, 0, w], T = Math.min((2 * PI) / Math.abs(w), 1.7 / Math.abs(c));
    return [
      { k: 'axis3', point: q, dir: [0, 0, 1], length: 5, role: 'truth', width: 3 },
      { k: 'point3', at: q, role: 'truth', size: 0.09, label: 'q' },
      { k: 'path3', pts: Array.from({ length: 25 }, (_, k) => cl3(transOf(expTwist(xi, (T * k) / 24)))), role: 'truth', width: 3 },
      t3([-2.2, 2.2, 1.6], `pitch ${n(c / w)}`, 'truth'),
    ];
  },
  hints: ({ a, b, c, w }) => {
    const q: V3 = [-b / w, a / w, 0], u = sc3(q, 1 / norm(q)), R = norm(q);
    return [
      [ring3([a, b, c], 0.25), ring3([0, 0, w], 0.25)],
      [nudge3([0, 0, 0], sc3(u, 0.8), 'ω × v side')],
      [{ k: 'segment3', a: [a, b, c], b: [a, b, 0], role: 'hint', dash: true }, arr3([0, 0, 0], [a, b, 0], 'hint', 'flat part', 3), arr3([a, b, 0], [a, b, c], 'fixed', 'pitch part', 2)],
      [{ k: 'path3', pts: Array.from({ length: 41 }, (_, k): V3 => [R * Math.cos((k * PI) / 20), R * Math.sin((k * PI) / 20), 0]), role: 'hint', width: 3 },
        note3([-2.2, 2.2, 1.2], `|q| = ${n(Math.hypot(a, b), 2)} ÷ ${n(Math.abs(w))}`)],
    ];
  },
  misconceptions: [
    { test: (p, { a, b, w }) => Math.hypot(p[0] - b / w, p[1] + a / w) < 0.25, hint: () => [note3([-2.2, 2.2, 0.8], 'ω × v, not v × ω')] },
    { test: (p, { a, b, w }) => Math.abs(w) === 2 && (Math.hypot(p[0] + b * w, p[1] - a * w) < 0.25 || Math.hypot(p[0] + b, p[1] - a) < 0.25), hint: () => [note3([-2.2, 2.2, 0.8], 'divide by |ω|²')] },
    {
      test: (p, { a, b, c, w }) => {
        const q: V2 = [-b / w, a / w], far = mulP(unitP(q), Math.hypot(a, b, c) / Math.abs(w));
        return Math.hypot(p[0] - far[0], p[1] - far[1]) < 0.2 && lenP(subP(far, q)) > 0.3;
      },
      hint: () => [note3([-2.2, 2.2, 0.8], 'only flat v counts')],
    },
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

/** Moving q along the axis changes nothing: the same final frame. Screw about the vertical axis through q, pitch h. */
const apScrew = (q: readonly number[], th: number, h: number): Mat => { const R = rotZ(th * DEG); return homog(R, add3(sub3(q, mulV(R, q)), [0, 0, h * th * DEG])); };
const apEnd = (k: number, q: V3, c: number, th: number, h: number, p0: V3): Mat => {
  const g0 = homog(rotZ(0), p0), g = mul(apScrew(q, th, h), g0), up = (dz: number) => homog(rotOf(g), add3(transOf(g), [0, 0, dz]));
  if (k === 0) return g;
  if (k === 1) return up(c);
  if (k === 2) return up(-c);
  const q2 = add3(q, [0, 0, c]), Rx = rotX(th * DEG);   // turned about a horizontal line through q′
  return mul(homog(Rx, sub3(q2, mulV(Rx, q2))), g0);
};
const apSame = defineProbe<{ q: V3; c: number; th: number; h: number; p0: V3; ord: number[] }, number>({
  id: 'rigid.axis-point-choice/q-slides', concept: 'rigid.axis-point-choice', pattern: 'pick-picture', prompt: 'Using q′ instead, where does it end?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q: V3 = [r.int(-1, 0), r.int(-1, 0), 0], c = r.pick([1, 1.5]), th = r.pick([90, -90, 180]), h = r.pick([0, 0.25, 0.5]);
      const p0: V3 = [q[0] + r.pick([-1, 1, 1.5]), q[1] + r.pick([-1, 0, 1]), 0.9];
      const ends = [0, 1, 2, 3].map((k) => transOf(apEnd(k, q, c, th, h, p0)));
      if (Math.hypot(p0[0] - q[0], p0[1] - q[1]) >= 0.9 && ends.every((e) => e[2]! >= 0.1 && e[2]! <= 3.2)) return { q, c, th, h, p0, ord: order(r, 4) };
    }
  },
  scene: ({ q, c, th, h, p0 }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'axis3', point: q, dir: [0, 0, 1], length: 4.5, role: 'given' },
    { k: 'point3', at: q, role: 'given', size: 0.07, label: 'q' },
    { k: 'point3', at: add3(q, [0, 0, c]), role: 'given', size: 0.09, label: 'q′' },
    ...spin3(add3(q, [0, 0, 2.2]), [0, 0, th > 0 ? 1 : -1], 1, 0.35),
    t3(add3(q, [0, 0, 2.8]), `${th}°, h = ${n(h)}`, 'given'),
    { k: 'frame3', g: homog(rotZ(0), p0), len: 0.6, role: 'given', label: 'start' },
  ], cam(7, [q[0], q[1], 0.9], -0.8, 0.5)),
  widget: ({ q, c, th, h, p0, ord }) => ({
    k: 'choice', tall: true, options: ord.map((k) => scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'axis3', point: q, dir: [0, 0, 1], length: 4.5, role: 'fixed' },
      { k: 'point3', at: add3(q, [0, 0, c]), role: 'fixed', size: 0.08, label: 'q′' },
      { k: 'frame3', g: homog(rotZ(0), p0), len: 0.5, role: 'fixed', dash: true },
      { k: 'frame3', g: apEnd(k, q, c, th, h, p0), len: 0.7, role: 'given' },
    ], cam(7, [q[0], q[1], 1.0], -0.8, 0.5))),
  }),
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ q, c, th, h, p0 }) => {
    const path = (qq: V3) => Array.from({ length: 19 }, (_, k) => cl3(transOf(mul(apScrew(qq, (th * k) / 18, h), homog(rotZ(0), p0)))));
    return [
      { k: 'path3', pts: path(q), role: 'truth', width: 4 },
      { k: 'path3', pts: path(add3(q, [0, 0, c])), role: 'given', width: 1.5, dash: true },
      { k: 'frame3', g: apEnd(0, q, c, th, h, p0), len: 0.8, role: 'truth', label: 'same end' },
    ];
  },
  hints: ({ q, c, th, h, p0 }) => {
    const arc = Array.from({ length: 13 }, (_, k) => cl3(transOf(mul(apScrew(q, (th * k) / 12, h), homog(rotZ(0), p0)))));
    return [
      [ring3(add3(q, [0, 0, c]), 0.2), ring3(q, 0.2)],
      [note3(add3(q, [0, 0, -0.5]), 'same axis line')],
      [nudge3(add3(q, [0.25, 0, 0]), add3(q, [0.25, 0, c]), 'slides along')],
      [{ k: 'path3', pts: arc, role: 'hint', width: 3 }],
    ];
  },
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1 || ord[p] === 2, hint: ({ q }) => [note3(add3(q, [0, 0, 3.3]), 'q′ is on the axis')] },
    { test: (p, { ord }) => ord[p] === 3, hint: ({ q }) => [note3(add3(q, [0, 0, 3.3]), 'the axis stays vertical')] },
  ],
});
function sub3(a: readonly number[], b: readonly number[]): V3 { return [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!]; }

/** A point on the axis just slides by hθ. */
const apOnAxis = defineProbe<{ ax: 'x' | 'y' | 'z'; s: number; h: number; th: number; p: V3 }, V3>({
  id: 'rigid.axis-point-choice/on-axis-lands', concept: 'rigid.axis-point-choice', pattern: 'place-point', prompt: 'Where does the on-axis point land?', difficulty: 2,
  generate: (r) => {
    // |hθ| ≤ 1.6 so the landing point stays on screen; a full turn (2π) only with a small pitch
    const [h, th] = r.pick([[0.3, PI / 2], [0.5, PI / 2], [-0.3, PI / 2], [-0.5, PI / 2], [0.3, PI], [-0.3, PI], [0.5, PI], [-0.5, PI], [0.2, 2 * PI], [-0.2, 2 * PI]] as const);
    const ax = r.pick(['x', 'y', 'z'] as const), d = h * th;
    // the coordinate along the axis: the start and the landing point both stay above the floor / on the floor grid
    const along = r.pick((ax === 'z' ? [0.3, 0.8, 1.3, 1.8] : [-1, -0.5, 0, 0.5, 1]).filter((a) => (ax === 'z' ? a + d >= 0.1 && a + d <= 3.2 : Math.abs(a + d) <= 2.2)));
    const p: V3 = ax === 'z' ? [r.int(-1, 1), r.int(-1, 1), along] : ax === 'x' ? [along, r.int(-1, 1), 0.6] : [r.int(-1, 1), along, 0.6];
    return { ax, s: 1, h, th, p };
  },
  scene: ({ ax, h, th, p }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'S' },
    { k: 'axis3', point: p, dir: E[ax], length: 6, role: 'given' },
    arr3(p, add3(p, sc3(E[ax], 0.7)), 'given', 'ω', 3),
    ...spin3(add3(p, sc3(E[ax], 1.4)), E[ax], 1, 0.35),
    { k: 'point3', at: p, role: 'given', size: 0.08, label: 'p' },
    t3([-1.8, 1.8, 2.3], `h = ${n(h)}`, 'given'), t3([-1.8, 1.8, 1.9], `θ = ${th === PI ? 'π' : th === PI / 2 ? 'π/2' : '2π'}`, 'given'),
  ], cam(7.5, ax === 'z' ? [0, 0, 1.2] : [0, 0, 0.6])),
  widget: ({ ax, p }) => ({ k: 'point3', start: add3(p, ax === 'z' ? [0.7, 0, 0.4] : [0, 0, 0.8]), snap: 0.05 }),
  truth: ({ ax, h, th, p }) => cl3(add3(p, sc3(E[ax], h * th))),
  tolerance: 0.15,
  reveal: ({ ax, h, th, p }) => [arr3(p, cl3(add3(p, sc3(E[ax], h * th))), 'truth', undefined, 3), { k: 'point3', at: cl3(add3(p, sc3(E[ax], h * th))), role: 'truth', size: 0.09, label: 'p + hθω' }],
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
      const a = rotateAbout(q, th, p0), b = rotateAbout(q2, th, p0), rad = subP([p0.x, p0.y], q2), a0 = Math.atan2(rad[1], rad[0]);
      const half = addP(q2, mulP([Math.cos(a0 + th / 2), Math.sin(a0 + th / 2)], lenP(rad)));   // hint 4's 'half way' mark
      if ([a, b, p0].every((f) => Math.abs(f.x) < 6.2 && Math.abs(f.y) < 3) && Math.hypot(a.x - b.x, a.y - b.y) > 1
        && lenP(rad) <= 3 && Math.abs(half[0]) < 6.2 && Math.abs(half[1]) < 3) return { q, q2, th, p0 };
    }
  },
  scene: ({ q, q2, th, p0 }) => grid2(
    ...axisDot(q, 'fixed', 'q'), ...axisDot(q2, 'given', 'q′'),
    fr(p0, 'given', 'start'), fr(rotateAbout(q, th, p0), 'fixed', 'with q', 0.8, true),
    txt([-5, 3.0], `turn ${n(Math.round(th / DEG))}°`, 'given', 20),
  ),
  widget: ({ p0 }) => ({ k: 'frame', start: { x: -5.5, y: -2.5, t: p0.t }, snap: { pos: 0.1, ang: 5 * DEG } }),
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
const CH_Q = (ax: 'x' | 'y' | 'z'): V3 => (ax === 'z' ? [0, 0, 0] : [0, 0, 1.6]);
/** The start sits 1.5 from the axis, high enough that every turn and slide stays above the floor. */
const CH_P0 = (ax: 'x' | 'y' | 'z'): V3 => (ax === 'z' ? [1.5, 0, 1.6] : ax === 'x' ? [-0.8, 1.5, 1.6] : [1.5, -0.8, 1.6]);
const chSlideEnd = (ax: 'x' | 'y' | 'z', th: number, d: number, s = 1) => mul(expTwist(screwTwist(E[ax], CH_Q(ax), d / (th * DEG)), s * th * DEG), homog(rotZ(0), CH_P0(ax)));
const chSlide = defineProbe<{ ax: 'x' | 'y' | 'z'; th: number; d: number; q: V3; p0: V3 }, number>({
  id: 'rigid.chasles/slide-distance', concept: 'rigid.chasles', pattern: 'set-value', prompt: 'How far does it slide along the axis?', difficulty: 3,
  generate: (r) => {
    const ax = r.pick(['x', 'y', 'z'] as const);
    return { ax, th: r.pick([90, -90, 180]), d: r.pick([-1.5, -1, -0.5, 0.5, 1, 1.5]), q: CH_Q(ax), p0: CH_P0(ax) };
  },
  scene: ({ ax, th, d, q, p0 }) => scene3([
    { k: 'floor', size: 5, step: 0.5 },
    { k: 'axis3', point: q, dir: E[ax], length: 6, role: 'given' },
    ...Array.from({ length: 11 }, (_, k): El3 => ({ k: 'point3', at: add3(q, sc3(E[ax], (k - 5) * 0.5)), role: 'fixed', size: k % 2 === 1 ? 0.05 : 0.03 })),
    arr3(add3(q, sc3(E[ax], -2.9)), add3(q, sc3(E[ax], -2.3)), 'given', `+${ax}`, 3),
    { k: 'frame3', g: homog(rotZ(0), p0), len: 0.6, role: 'given', label: 'start' },
    { k: 'frame3', g: chSlideEnd(ax, th, d), len: 0.6, role: 'given', label: 'end' },
  ], cam(7, add3(q, ax === 'z' ? [0.6, 0, 1.2] : [0, 0.6, 0]), -0.6, 0.4)),
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ d }) => d,
  reveal: ({ ax, th, d, q, p0 }) => {
    const foot = (p: readonly number[]) => add3(q, sc3(E[ax], dot3(sub3(p, q), E[ax]))), p1 = transOf(chSlideEnd(ax, th, d));
    return [
      { k: 'path3', pts: Array.from({ length: 21 }, (_, k) => cl3(transOf(chSlideEnd(ax, th, d, k / 20)))), role: 'truth', width: 3 },
      { k: 'point3', at: foot(p0), role: 'truth', size: 0.07 }, { k: 'point3', at: foot(p1), role: 'truth', size: 0.07 },
      arr3(foot(p0), foot(p1), 'truth', `slide ${n(d)}`, 5),
    ];
  },
  hints: ({ ax, th, d, q, p0 }) => {
    const p1 = transOf(chSlideEnd(ax, th, d));
    const foot = (p: readonly number[]) => add3(q, sc3(E[ax], dot3(sub3(p, q), E[ax])));
    return [
      [ring3(p0, 0.2), ring3(p1, 0.2)],
      [nudge3(add3(q, sc3(E[ax], 1.9)), add3(q, sc3(E[ax], 2.6)), 'count along +')],
      [{ k: 'segment3', a: p0, b: foot(p0), role: 'hint', dash: true }, { k: 'segment3', a: p1, b: foot(p1), role: 'hint', dash: true }],
      [{ k: 'point3', at: foot(p0), role: 'hint', size: 0.08 }, { k: 'point3', at: foot(p1), role: 'hint', size: 0.08 }, note3(add3(foot(p0), [0, 0, -0.35]), 'compare feet')],
    ];
  },
  misconceptions: [
    { test: (p, { d }) => Math.abs(p + d) < 0.01, hint: ({ ax, q }) => [note3(add3(q, sc3(E[ax], -2.0)), 'sign: along +axis')] },
  ],
});

/** No axis drawn: a turn about some vertical axis plus a slide. Shared by find-screw-3d and slide-no-axis. */
type Ch3 = { q: V2; th: number; tz: number; p0: V3; a0: number };
const chEnd = ({ q, th, tz, p0, a0 }: Ch3): Mat => {
  const R = rotZ(th * DEG), q3: V3 = [q[0], q[1], 0];
  return homog(mul(R, rotZ(a0 * DEG)), add3(add3(mulV(R, sub3(p0, q3)), q3), [0, 0, tz]));
};
/** The axis, worked out from the two frames only: (I − R) q = (p1 − R p0) across the axis. */
const chAxis = (c: Ch3): V2 => {
  const R = rotZ(c.th * DEG), p1 = transOf(chEnd(c)), Rp0 = mulV(R, c.p0), t: V2 = [p1[0]! - Rp0[0]!, p1[1]! - Rp0[1]!];
  const a = 1 - R[0]![0]!, b = -R[0]![1]!, cc = -R[1]![0]!, dd = 1 - R[1]![1]!, det = a * dd - b * cc;
  return clP([(t[0] * dd - b * t[1]) / det, (a * t[1] - cc * t[0]) / det]);
};
const chHelix = (c: Ch3, s: number): V3 => {
  const R = rotZ(c.th * DEG * s), q3: V3 = [c.q[0], c.q[1], 0];
  return cl3(add3(add3(mulV(R, sub3(c.p0, q3)), q3), [0, 0, c.tz * s]));
};
function chGen(r: Rng): Ch3 {
  for (;;) {
    const q: V2 = [r.int(-4, 4) / 2, r.int(-4, 4) / 2], th = r.pick([90, -90, 180]), tz = r.pick([0.5, 1, -0.5, -1]), a0 = r.pick([0, 90]);
    const p0: V3 = [r.int(-5, 5) / 2, r.int(-5, 5) / 2, r.pick([0.5, 1, 1.5])], c = { q, th, tz, p0, a0 };
    const p1 = transOf(chEnd(c)), rr = Math.hypot(p0[0] - q[0], p0[1] - q[1]), mid: V2 = [(p0[0] + p1[0]!) / 2, (p0[1] + p1[1]!) / 2];
    if (rr >= 1.2 && rr <= 2.3 && Math.max(Math.abs(p1[0]!), Math.abs(p1[1]!)) <= 2.5 && p1[2]! >= 0.4 && p1[2]! <= 2.5
      && Math.hypot(p1[0]! - p0[0], p1[1]! - p0[1]) >= 1.5 && (th === 180 || !near(mid, q, 0.6))) return c;
  }
}
const chScene = (c: Ch3, poles: boolean): Scene3 => {
  const p1 = transOf(chEnd(c)), pole = (p: readonly number[]): El3[] => [
    { k: 'segment3', a: [p[0]!, p[1]!, 0], b: v3(p), role: 'fixed', dash: true },
    ...Array.from({ length: Math.round(p[2]! / 0.5) }, (_, k): El3 => ({ k: 'point3', at: [p[0]!, p[1]!, (k + 1) * 0.5], role: 'fixed', size: 0.04 })),
  ];
  return scene3([
    { k: 'floor', size: 6, step: 0.5 },
    { k: 'frame3', g: homog(rotZ(c.a0 * DEG), c.p0), len: 0.6, role: 'given', label: 'start' },
    { k: 'frame3', g: chEnd(c), len: 0.6, role: 'given', label: 'end' },
    ...(poles ? [...pole(c.p0), ...pole(p1)] : []),
    t3([-2.6, 2.6, 2.4], 'axis ∥ +z'), t3([-2.6, 2.6, 2.0], 'turn + slide'),
  ], cam(7.5, [0, 0, 0.7], -0.7, poles ? 0.45 : 0.75));
};

const chScrew3 = defineProbe<Ch3, V3>({
  id: 'rigid.chasles/find-screw-3d', concept: 'rigid.chasles', pattern: 'place-point', prompt: 'Where does the screw axis cross the floor?', difficulty: 5,
  generate: chGen,
  scene: (c) => chScene(c, false),
  widget: () => ({ k: 'point3', start: [2.6, -2.6, 0], snap: 0.05 }),
  truth: (c) => { const q = chAxis(c); return [q[0], q[1], 0]; },
  // any point of the vertical axis line counts: judge the floor position only
  judge: (p, c) => { const q = chAxis(c), e = Math.hypot(p[0] - q[0], p[1] - q[1]); return { ok: e <= 0.2, err: e }; },
  reveal: (c) => {
    const q = chAxis(c);
    return [
      { k: 'axis3', point: [q[0], q[1], 0], dir: [0, 0, 1], length: 5, role: 'truth', width: 3 },
      { k: 'point3', at: [q[0], q[1], 0], role: 'truth', size: 0.09, label: 'axis' },
      { k: 'path3', pts: Array.from({ length: 21 }, (_, k) => chHelix(c, k / 20)), role: 'truth', width: 3 },
    ];
  },
  hints: (c) => {
    const G1 = chEnd(c), p1 = transOf(G1), s0: V2 = [c.p0[0], c.p0[1]], s1: V2 = [p1[0]!, p1[1]!];
    const flat = (a: V2, b: V2) => { const m = mulP(addP(a, b), 0.5), d = unitP(perp(subP(b, a))); return { m, d }; };
    const bis = (a: V2, b: V2): El3 => { const { m, d } = flat(a, b); return { k: 'segment3', a: [...addP(m, mulP(d, -3.2)), 0] as V3, b: [...addP(m, mulP(d, 3.2)), 0] as V3, role: 'hint', width: 3 }; };
    // a second pair: the tips of the x (or y) axes, whichever bisector crosses the first one more steeply
    const tips = ([0, 1] as const).map((k) => {
      const e0 = mulV(homog(rotZ(c.a0 * DEG), c.p0), [k === 0 ? 1 : 0, k === 1 ? 1 : 0, 0, 1]), e1 = mulV(G1, [k === 0 ? 1 : 0, k === 1 ? 1 : 0, 0, 1]);
      const a: V2 = [e0[0]!, e0[1]!], b: V2 = [e1[0]!, e1[1]!];
      return { a, b, cross: Math.abs(perp(flat(s0, s1).d)[0] * flat(a, b).d[0] + perp(flat(s0, s1).d)[1] * flat(a, b).d[1]) };
    }).sort((u, w) => w.cross - u.cross)[0]!;
    return [
      [ring3(c.p0, 0.25), ring3(p1, 0.25)],
      [{ k: 'segment3', a: c.p0, b: [s0[0], s0[1], 0], role: 'hint', dash: true }, { k: 'segment3', a: p1, b: [s1[0], s1[1], 0], role: 'hint', dash: true },
        { k: 'point3', at: [s0[0], s0[1], 0], role: 'hint', size: 0.07 }, { k: 'point3', at: [s1[0], s1[1], 0], role: 'hint', size: 0.07 }, note3([-2.6, 2.6, 1.6], 'drop to floor')],
      [bis(s0, s1), note3([-2.6, 2.6, 1.2], 'same distance line')],
      [{ k: 'point3', at: [tips.a[0], tips.a[1], 0], role: 'hint', size: 0.06 }, { k: 'point3', at: [tips.b[0], tips.b[1], 0], role: 'hint', size: 0.06 }, bis(tips.a, tips.b), note3([-2.6, 2.6, 0.8], 'axis tips too')],
    ];
  },
  misconceptions: [
    { test: (p, c) => { const p1 = transOf(chEnd(c)), m: V2 = [(c.p0[0] + p1[0]!) / 2, (c.p0[1] + p1[1]!) / 2]; return Math.hypot(p[0] - m[0], p[1] - m[1]) < 0.3 && !near(m, chAxis(c), 0.3); }, hint: () => [note3([-2.6, 2.6, 0.4], 'not the midpoint')] },
  ],
});

const chRise = defineProbe<Ch3, number>({
  id: 'rigid.chasles/slide-no-axis', concept: 'rigid.chasles', pattern: 'set-value', prompt: 'How far does the screw slide?', difficulty: 4,
  generate: chGen,
  scene: (c) => chScene(c, true),
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.5, start: 0, display: 'slider' }),
  truth: (c) => cl(transOf(chEnd(c))[2]! - c.p0[2]),
  reveal: (c) => {
    const p1 = transOf(chEnd(c)), lvl: V3 = [p1[0]!, p1[1]!, c.p0[2]];
    return [
      { k: 'path3', pts: Array.from({ length: 21 }, (_, k) => chHelix(c, k / 20)), role: 'truth', width: 3 },
      { k: 'segment3', a: c.p0, b: lvl, role: 'truth', dash: true },
      arr3(lvl, v3(p1), 'truth', `slide ${n(cl(p1[2]! - c.p0[2]))}`, 5),
    ];
  },
  hints: (c) => {
    const p1 = transOf(chEnd(c)), lvl: V3 = [p1[0]!, p1[1]!, c.p0[2]];
    return [
      [ring3(c.p0, 0.25), ring3(p1, 0.25)],
      [nudge3(add3(c.p0, [0, 0, 0.3]), add3(c.p0, [0, 0, 0.9]), 'slide: along z')],
      [note3([-2.6, 2.6, 1.6], 'turning keeps height')],
      [{ k: 'segment3', a: c.p0, b: lvl, role: 'hint', dash: true, width: 3 }, { k: 'point3', at: lvl, role: 'hint', size: 0.07 }],
    ];
  },
  misconceptions: [
    {
      test: (p, c) => { const p1 = transOf(chEnd(c)), all = norm(sub3(p1, c.p0)), d = p1[2]! - c.p0[2]; return Math.abs(Math.abs(p) - all) < 0.26 && Math.abs(all - Math.abs(d)) > 0.3; },
      hint: () => [note3([-2.6, 2.6, 1.2], 'only the part along ω')],
    },
    { test: (p, c) => { const d = transOf(chEnd(c))[2]! - c.p0[2]; return Math.abs(p + d) < 0.01; }, hint: () => [note3([-2.6, 2.6, 1.2], 'up is +')] },
  ],
});

/** Which displacement is a pure slide (infinite pitch)? */
const chInfinite = defineProbe<{ shift: V2[]; turn: number[]; t0: number; ord: number[] }, number>({
  id: 'rigid.chasles/infinite-pitch', concept: 'rigid.chasles', pattern: 'pick-picture', prompt: 'Which move needs infinite pitch?', difficulty: 2,
  generate: (r) => ({
    shift: Array.from({ length: 4 }, () => [r.pick([1.5, 2.5]), r.pick([-0.5, 0, 0.5, 1])] as V2),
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
      const a = pose(t0 * DEG, -1.6, -0.6), b = pose((t0 + turn[k]!) * DEG, -1.6 + shift[k]![0], -0.6 + shift[k]![1]);
      return scene2([-3, -2, 3, 2], fr(a, 'fixed', 'start', 0.9, true), fr(b, 'given', 'end', 0.9));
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

/** ṘRᵀ (or RᵀṘ) is skew: fill the hidden entry from its mirror. */
const skewName = (tr: boolean) => (tr ? 'RᵀṘ' : 'ṘRᵀ');
const skewEntry = defineProbe<{ a: number; b: number; c: number; hi: number; hj: number; tr: boolean }, number>({
  id: 'rigid.rdot-rinv-skew/missing-entry', concept: 'rigid.rdot-rinv-skew', pattern: 'set-value', prompt: 'Fill the hidden entry of ṘRᵀ.', difficulty: 2,
  promptFor: ({ tr }) => `Fill the hidden entry of ${skewName(tr)}.`,
  generate: (r) => {
    const nz = () => r.sign() * r.int(1, 3);
    const cell = r() < 0.2 ? r.pick([[0, 0], [1, 1], [2, 2]] as const) : r.pick([[0, 1], [0, 2], [1, 0], [1, 2], [2, 0], [2, 1]] as const);
    return { a: nz(), b: nz(), c: nz(), hi: cell[0], hj: cell[1], tr: r() < 0.5 };
  },
  scene: ({ a, b, c, hi, hj, tr }) => {
    const S = skewOf(a, b, c).map((row, i) => row.map((x, j): string | number => (i === hi && j === hj ? '?' : x)));
    return scene2(VIEW, txt([-3.4, 0], `${skewName(tr)} =`, 'given', 28), ...mat([0, 0], S, 'given', 1.1, 0.8, 24), txt([4.2, 2.4], tr ? 'Rᵀ R = I' : 'R Rᵀ = I', 'fixed', 20));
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

/** R turns about one axis at rate θ̇; Ṙ and R are shown as numbers: compute one entry of ṘRᵀ (or RᵀṘ). */
const SK_R: V2 = [-3.6, 1.7], SK_RD: V2 = [-3.6, -1.4], SK_P: V2 = [4.0, 1.7], SK_T: V2 = [4.0, -1.5];
const skewMats = (ax: 'x' | 'y' | 'z', phi: number, td: number, tr: boolean) => {
  const R = axR(ax, phi * DEG).map((r) => r.map(cl)), Rd = mul(hat(sc3(E[ax], td)), R).map((r) => r.map(cl));
  const Rt = R[0]!.map((_, j) => R.map((r) => r[j]!));
  return { R, Rd, P: (tr ? mul(Rt, Rd) : mul(Rd, Rt)).map((r) => r.map(cl)) };
};
const paren = (x: number) => (x < 0 ? `(${n(x)})` : n(x));
const skewProduct = defineProbe<{ ax: 'x' | 'y' | 'z'; phi: number; td: number; tr: boolean; i: number; j: number }, number>({
  id: 'rigid.rdot-rinv-skew/product-entry', concept: 'rigid.rdot-rinv-skew', pattern: 'set-value', prompt: 'Multiply to fill the ? entry.', difficulty: 3,
  generate: (r) => {
    const ax = r.pick(['x', 'y', 'z'] as const), phi = r.pick([90, 180, -90]), td = r.sign() * r.pick([1, 2]), tr = r() < 0.5;
    const { P } = skewMats(ax, phi, td, tr), cells: [number, number][] = [], zero: [number, number][] = [];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) (Math.abs(P[i]![j]!) > 0.5 ? cells : zero).push([i, j]);
    const [i, j] = r() < 0.75 ? r.pick(cells) : r.pick(zero);
    return { ax, phi, td, tr, i, j };
  },
  scene: ({ ax, phi, td, tr, i, j }) => {
    const { R, Rd } = skewMats(ax, phi, td, tr), dots = [0, 1, 2].map((a) => [0, 1, 2].map((b) => (a === i && b === j ? '?' : '·')));
    return grid2(
      txt([-6.1, SK_R[1]], 'R =', 'given', 20), ...mat(SK_R, R, 'given', 0.85, 0.55, 18),
      txt([-6.1, SK_RD[1]], 'Ṙ =', 'given', 20), ...mat(SK_RD, Rd, 'given', 0.85, 0.55, 18),
      txt([1.3, SK_P[1]], `${skewName(tr)} =`, 'given', 22), ...mat(SK_P, dots, 'given', 0.85, 0.55, 20),
    );
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 1, start: -3, display: 'slider' }),
  truth: ({ ax, phi, td, tr, i, j }) => skewMats(ax, phi, td, tr).P[i]![j]!,
  reveal: ({ ax, phi, td, tr, i, j }) => {
    const { P } = skewMats(ax, phi, td, tr);
    return [
      { k: 'circle', c: cellAt(SK_P, 3, 3, i, j, 0.85, 0.55), r: 0.3, role: 'truth' },
      txt([SK_T[0] - 2.4, SK_T[1]], '=', 'truth', 22), ...mat(SK_T, P, 'truth', 0.85, 0.55, 18), truthText([SK_T[0], SK_T[1] - 1.25], 'skew: Sᵀ = −S', 16),
    ];
  },
  hints: ({ ax, phi, td, tr, i, j }) => {
    const { R, Rd } = skewMats(ax, phi, td, tr);
    // ṘRᵀ: row i of Ṙ · row j of R.   RᵀṘ: column i of R · column j of Ṙ.
    const rowBox = (at: V2, k: number) => box(cellAt(at, 3, 3, k, 1, 0.85, 0.55), 2.4, 0.48);
    const colBox = (at: V2, k: number) => box(cellAt(at, 3, 3, 1, k, 0.85, 0.55), 0.7, 1.55);
    const terms = [0, 1, 2].map((k) => (tr ? `${paren(R[k]![i]!)}·${paren(Rd[k]![j]!)}` : `${paren(Rd[i]![k]!)}·${paren(R[j]![k]!)}`)).join(' + ');
    return [
      [box(cellAt(SK_P, 3, 3, i, j, 0.85, 0.55), 0.6, 0.48), note([SK_P[0], 0.45], `row ${i + 1}, col ${j + 1}`, 15)],
      // each note sits under the matrix it names: R's note below R, Ṙ's note below Ṙ
      [tr ? colBox(SK_R, i) : rowBox(SK_RD, i), note([-3.6, tr ? 0.2 : -2.55], tr ? `col ${i + 1} of R` : `row ${i + 1} of Ṙ`, 15)],
      [tr ? colBox(SK_RD, j) : rowBox(SK_R, j), note([-3.6, tr ? -2.55 : 0.2], tr ? `· col ${j + 1} of Ṙ` : `· row ${j + 1} of R`, 15)],
      [note([-3.6, -3.2], terms, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { ax, phi, td, tr, i, j }) => { const t = skewMats(ax, phi, td, tr).P[i]![j]!; return t !== 0 && p === -t; }, hint: () => [note([SK_P[0], -0.3], 'check the sign', 15)] },
    { test: (p, { ax, phi, td, tr, i, j }) => { const { Rd, P } = skewMats(ax, phi, td, tr); return p === Rd[i]![j]! && p !== P[i]![j]!; }, hint: () => [note([SK_P[0], -0.3], 'multiply, don’t copy Ṙ', 15)] },
  ],
});

/** Why ṘRᵀ (or RᵀṘ) is skew: order the steps of the derivation. */
const SKEW_STEPS = (tr: boolean) => (tr
  ? ['Rᵀ R = I', 'differentiate', 'ṘᵀR + RᵀṘ = 0', 'ṘᵀR = (RᵀṘ)ᵀ', 'so Sᵀ = −S']
  : ['R Rᵀ = I', 'differentiate', 'ṘRᵀ + RṘᵀ = 0', 'RṘᵀ = (ṘRᵀ)ᵀ', 'so Sᵀ = −S']);
const skewWhy = defineProbe<{ tr: boolean; shown: number[] }, number[]>({
  id: 'rigid.rdot-rinv-skew/why-skew', concept: 'rigid.rdot-rinv-skew', pattern: 'order-steps', prompt: 'Order the steps that prove it is skew.', difficulty: 3,
  generate: (r) => ({ tr: r() < 0.5, shown: scramble(r, 5) }),
  scene: ({ tr }) => grid2(
    txt([-3.2, 2.3], `S = ${skewName(tr)}`, 'given', 28), txt([-3.2, 1.2], 'show: Sᵀ = −S', 'given', 22),
    txt([3.6, 2.5], 'skew pattern', 'fixed', 15), ...mat([3.6, 1.0], [['0', '−c', 'b'], ['c', '0', '−a'], ['−b', 'a', '0']], 'fixed', 0.85, 0.55, 18),
  ),
  widget: ({ tr, shown }) => ({ k: 'order', tiles: shown.map((k) => SKEW_STEPS(tr)[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3, 4].map((k) => shown.indexOf(k)),
  reveal: ({ tr }) => [truthText([3.6, -2.2], `${skewName(tr)} + (${skewName(tr)})ᵀ = 0`, 18), truthText([3.6, -3.0], 'so Sᵀ = −S', 18)],
  hints: ({ tr }) => [
    [box([-3.2, 1.2], 4.4, 0.8)],
    [note([-3.2, -0.3], 'start: R is a rotation', 15)],
    [note([-3.2, -1.0], 'd/dt of I is 0', 15)],
    [note([-3.2, -1.7], tr ? 'ṘᵀR = (RᵀṘ)ᵀ' : 'RṘᵀ = (ṘRᵀ)ᵀ', 15), note([-3.2, -2.4], 'then rearrange', 15)],
  ],
  misconceptions: [
    { test: (p, { shown }) => shown[p[0]!] === 1, hint: () => [note([3.6, -1.2], 'start from a fact', 15)] },
    { test: (p, { shown }) => p.map((j) => shown[j]).join() === '0,1,3,2,4', hint: () => [note([3.6, -1.2], 'differentiate first, then compare', 15)] },
  ],
});

const DIRS: V3[] = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1], [Math.SQRT1_2, Math.SQRT1_2, 0], [0, Math.SQRT1_2, Math.SQRT1_2], [-Math.SQRT1_2, 0, Math.SQRT1_2]];
/** A camera that sees the spin circle about d at a slant (30°–60° off the axis), as close to the usual view as it can. */
function slantCam(d: V3): { yaw: number; pitch: number } {
  let best = { yaw: -0.9, pitch: 0.42 }, cost = Infinity;
  for (let i = -31; i <= 31; i++) for (let j = 0; j <= 12; j++) {
    const yaw = -0.9 + i * 0.1, pitch = 0.3 + j * 0.05;
    const c = Math.abs(Math.cos(pitch) * Math.cos(yaw) * d[0] + Math.cos(pitch) * Math.sin(yaw) * d[1] + Math.sin(pitch) * d[2]);
    const k = Math.abs(yaw + 0.9) + Math.abs(pitch - 0.42);
    if (c >= 0.55 && c <= 0.8 && k < cost) { cost = k; best = { yaw, pitch }; }
  }
  return best;
}
/** The two box corners (p and −p) that move fastest under a spin about d, with their velocity directions. */
function spinCorners(d: V3, half: V3): { p: V3; v: V3 }[] {
  let best: V3 = half, bl = -1;
  for (const sx of [1, -1]) for (const sy of [1, -1]) for (const sz of [1, -1]) {
    const p: V3 = [sx * half[0], sy * half[1], sz * half[2]], l = norm(cross(d, p));
    if (l > bl + 1e-9) { bl = l; best = p; }
  }
  return [best, sc3(best, -1)].map((p) => ({ p, v: v3(normalize(cross(d, p))) }));
}
const WS_BOX: V3 = [0.35, 0.25, 0.18];
/** A body spins (curved arrow): place ωˢ by the right-hand rule. */
const wsDraw = defineProbe<{ d: V3; m: number }, V3>({
  id: 'rigid.spatial-angular-velocity/draw-ws', concept: 'rigid.spatial-angular-velocity', pattern: 'place-point', prompt: 'Place the tip of ωˢ.', difficulty: 2,
  generate: (r) => ({ d: r.pick(DIRS), m: r.pick([1, 1.5]) }),
  scene: ({ d, m }) => {
    const cv = slantCam(d);
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'S' },
      { k: 'axis3', point: [0, 0, 0], dir: d, length: 4.5, role: 'fixed', width: 1.5 },
      { k: 'box3', g: I4, half: WS_BOX, role: 'given', opacity: 0.25 },
      ...spin3(sc3(d, 0.25), d, 1, 0.9, 'given'),
      ...spinCorners(d, WS_BOX).map(({ p, v }) => arr3(p, add3(p, sc3(v, 0.45)), 'given', undefined, 2.5)),
      t3(add3(sc3(d, 0.25), [0, 0, -1.1]), `${n(m)} rad/s`),
    ], cam(6, [0, 0, 0.2], cv.yaw, cv.pitch));
  },
  widget: () => ({ k: 'point3', start: [-1.4, 1.4, 1.4], snap: 0.05 }),
  truth: ({ d, m }) => cl3(sc3(d, m)),
  tolerance: 0.2,
  reveal: ({ d, m }) => [arr3([0, 0, 0], cl3(sc3(d, m)), 'truth', 'ωˢ', 4), ...spin3(cl3(sc3(d, m)), d, 1, 0.3, 'truth')],
  hints: ({ d, m }) => [
    [ring3(spinCorners(d, WS_BOX)[0]!.p, 0.3), ring3(spinCorners(d, WS_BOX)[1]!.p, 0.3)],
    [note3(sc3(d, 2.1), 'along this line')],
    [nudge3([0, 0, 0], sc3(d, 0.6), 'right hand')],
    [{ k: 'segment3', a: sc3(d, m - 0.2), b: sc3(d, m + 0.2), role: 'hint', width: 7 }, note3(sc3(d, m + 0.45), `length ${n(m)}`)],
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
  scene: ({ bank, s, m }) => {
    const u: V3 = [0, Math.sin(bank * DEG), Math.cos(bank * DEG)];
    return scene3([
      { k: 'frame3', g: I4, len: 1.0, role: 'given', label: 'B' },
      t3([1.15, 0, 0], 'x_b', 'x'), t3([0, 1.15, 0], 'y_b', 'y'), t3([0, 0, 1.15], 'z_b', 'z'),
      { k: 'box3', g: I4, half: [0.9, 0.1, 0.1], role: 'fixed', opacity: 0.35 },
      { k: 'box3', g: homog(rotZ(0), [-0.1, 0, 0]), half: [0.22, 0.95, 0.03], role: 'fixed', opacity: 0.35 },
      { k: 'plane3', point: sc3(u, -1.1), normal: u, size: 4.2, role: 'fixed', opacity: 0.1 },
      t3(add3(sc3(u, -1.1), [0, 0.9 * Math.cos(bank * DEG), -0.9 * Math.sin(bank * DEG)]), 'ground'),
      arr3(add3([-1.4, 0, 0], sc3(u, -0.4)), add3([-1.4, 0, 0], sc3(u, 0.5)), 'given', 'world up', 3),
      ...spin3(sc3(u, 1.45), u, s, 0.45, 'given'),
      t3(add3(sc3(u, 1.45), [0, 0, 0.55]), `${n(m)} rad/s`),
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
      [ring3(add3(sc3(u, 1.45), [0, 0, 0.55]), 0.3), note3([0, -1.5, 1.6], 'length = rate')],
      [{ k: 'axis3', point: [0, 0, 0], dir: u, length: 4.4, role: 'hint' }, nudge3([0, 0, 0], sc3(u, 0.6 * s), 'right hand')],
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

/** Turning the fixed frame does not change ωᵇ; bolting B on turned does. */
const wbFixed = defineProbe<{ beta: number; dw: number; alpha: number; moveB: boolean; ord: number[] }, number>({
  id: 'rigid.body-angular-velocity/turn-fixed-frame', concept: 'rigid.body-angular-velocity', pattern: 'pick-picture', prompt: 'The fixed frame turns. ωᵇ is now?', difficulty: 2,
  promptFor: ({ moveB }) => (moveB ? 'B is re-bolted, turned. ωᵇ is now?' : 'The fixed frame turns. ωᵇ is now?'),
  generate: (r) => ({ beta: r.pick([20, 45, -30]) * DEG, dw: r.pick([0, 45, 90, 135]) * DEG, alpha: r.pick([60, 90, -60, -90]) * DEG, moveB: r() < 0.5, ord: order(r, 4) }),
  scene: ({ beta, dw, alpha, moveB }) => {
    const B = pose(beta, 1.5, -0.5), wv = rotP(beta, mulP([Math.cos(dw), Math.sin(dw)], 1.6));
    return grid2(
      fr(pose(0, -5, -2.2), 'fixed', 'S', 0.9),
      !moveB && fr(pose(alpha, -5, -2.2), 'given', undefined, 0.9, true), !moveB && txt([-4.45, -2.7], 'S′', 'given', 14),
      !moveB && { k: 'arc', c: [-5, -2.2], r: 0.55, a0: 0, a1: alpha, role: 'given' },
      { k: 'body', pose: B, shape: [[-0.8, -0.5], [1.4, -0.5], [1.4, 0.5], [-0.8, 0.5]], role: 'fixed' },
      fr(B, 'given', moveB ? undefined : 'B', 0.9, moveB), arr([B.x, B.y], addP([B.x, B.y], wv), 'given', 'ωᵇ', 3.5),
      moveB && fr(pose(beta + alpha, 1.5, -0.5), 'given', 'B′', 0.9), moveB && { k: 'arc', c: [1.5, -0.5], r: 0.55, a0: beta, a1: beta + alpha, role: 'given' },
      txt([-4.6, 2.8], moveB ? 'B re-bolted as B′' : 'S turned to S′', 'given', 18), txt([-4.6, 2.1], moveB ? 'same spin' : 'B unchanged', 'given', 16),
    );
  },
  widget: ({ dw, alpha, moveB, ord }) => {
    const base = mulP([Math.cos(dw), Math.sin(dw)], 1.6);
    const kinds: El2[][] = [[arr([0, 0], base, 'given', 'ωᵇ', 3)], [arr([0, 0], rotP(alpha, base), 'given', 'ωᵇ', 3)], [arr([0, 0], rotP(-alpha, base), 'given', 'ωᵇ', 3)], [arr([0, 0], mulP(base, -1), 'given', 'ωᵇ', 3)]];
    return { k: 'choice', options: ord.map((k) => scene2([-2.6, -2, 2.6, 2], fr(pose(0, 0, 0), 'fixed', moveB ? 'B′' : 'B', 0.8), ...kinds[k]!)) };
  },
  truth: ({ moveB, ord }) => ord.indexOf(moveB ? 2 : 0),
  reveal: ({ beta, dw, alpha, moveB }) => moveB
    ? [truthText([3.5, 2.6], 'turned by −α', 20), { k: 'arc', c: [1.5, -0.5], r: 1.1, a0: beta + alpha, a1: beta + alpha + angTo(beta + alpha, beta + dw), role: 'truth', wedge: true }]
    : [truthText([3.5, 2.6], 'same ωᵇ', 22), fr(pose(beta, 1.5, -0.5), 'truth', undefined, 1.1)],
  hints: ({ beta, dw, alpha, moveB }) => moveB
    ? [
      [ring([1.5, -0.5], 0.5)],
      [note([3.5, 2.6], 'ωᵇ uses B′’s axes', 16)],
      [note([3.5, 1.9], 'only axes turn', 16), mark([1.5 + Math.cos(beta + alpha), -0.5 + Math.sin(beta + alpha)])],
      [{ k: 'arc', c: [1.5, -0.5], r: 0.8, a0: beta + alpha, a1: beta + alpha + angTo(beta + alpha, beta + dw), role: 'hint', wedge: true }, note([3.5, 1.2], 'angle from x_B′', 16)],
    ]
    : [
      [ring([1.5, -0.5], 0.5)],
      [note([3.5, 2.6], 'ωᵇ uses B’s axes', 16)],
      [note([3.5, 1.9], 'B did not move', 16), mark([1.5 + Math.cos(beta), -0.5 + Math.sin(beta)])],
      [note([3.5, 1.2], 'S plays no part', 16)],
    ],
  misconceptions: [
    { test: (p, { moveB, ord }) => !moveB && (ord[p] === 1 || ord[p] === 2), hint: () => [note([3.5, 0.4], 'turning S moves nothing in B', 14)] },
    { test: (p, { moveB, ord }) => moveB && ord[p] === 0, hint: () => [note([3.5, 0.4], 'new axes: new numbers', 14)] },
    { test: (p, { moveB, ord }) => moveB && ord[p] === 1, hint: () => [note([3.5, 0.4], 'axes turned, arrow didn’t', 14)] },
  ],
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

/** One hinge about z: ωˢ = (0, 0, θ̇); ωᵇ = Rᵀωˢ is the same unless B is bolted on upside down (z_b into the page). */
const avTruth = (k: number, s: boolean, flip: boolean) => (s || !flip ? k : -k);
/** B drawn by hand so it can be mirrored: x, y and a ⊙ (z_b out of the page) or ⊗ (into the page). */
function frameZ(o: V2, th: number, flip: boolean, len = 0.8): El2[] {
  const x = dirP(th), y = mulP(perp(x), flip ? -1 : 1), r = 0.17, d = r * Math.SQRT1_2;
  return [
    arr(o, addP(o, mulP(x, len)), 'x', undefined, 3), arr(o, addP(o, mulP(y, len)), 'y', undefined, 3),
    { k: 'circle', c: o, r, role: 'given', width: 1.6 },
    ...(flip ? [seg(addP(o, [-d, -d]), addP(o, [d, d]), 'given', false, 1.6), seg(addP(o, [-d, d]), addP(o, [d, -d]), 'given', false, 1.6)] : [dot(o, 'given', undefined, 3)]),
  ];
}
const avHinge = defineProbe<{ th: number; k: number; s: boolean; flip: boolean }, number>({
  id: 'rigid.angular-velocity-relation/hinge-rates', concept: 'rigid.angular-velocity-relation', pattern: 'set-value', prompt: 'One hinge about z: set this rate.', difficulty: 2,
  generate: (r) => ({ th: r.pick([30, 60, 120, 150, -60]) * DEG, k: r.sign() * r.pick([1, 1.5, 2, 3]), s: r() < 0.5, flip: r() < 0.5 }),
  scene: ({ th, k, s, flip }) => {
    const tip = mulP([Math.cos(th), Math.sin(th)], 2.6), lab = addP(tip, mulP(dirP(th + (flip ? 1 : -1) * PI / 2), 0.55));
    return grid2(
      { k: 'arm', pts: [[0, 0], tip], role: 'given', width: 14 },
      ...frameZ([0, 0], 0, false), txt([-0.45, -0.45], 'S', 'fixed', 15),
      ...frameZ(tip, th, flip), txt(lab, 'B', 'given', 16),
      ...spin2([0, 0], k, 0.6, 'given'),
      txt([-5, 3.0], `θ̇ = ${n(k)} rad/s`, 'given', 20), txt([4.6, 3.0], `ω${s ? 'ˢ' : 'ᵇ'}_z = ?`, 'given', 24),
      txt([-5, 2.3], flip ? 'z_b into page' : 'z_b out of page', 'given', 15), txt([-5, 1.7], 'z_s out of page', 'fixed', 15),
    );
  },
  widget: () => ({ k: 'value', min: -3, max: 3, step: 0.5, start: 0, display: 'slider' }),
  truth: ({ k, s, flip }) => avTruth(k, s, flip),
  reveal: ({ th, k, s, flip }) => [
    truthText([4.6, 2.2], `ω${s ? 'ˢ' : 'ᵇ'} = (0, 0, ${n(avTruth(k, s, flip))})`, 20),
    { k: 'circle', c: s ? [0, 0] : mulP([Math.cos(th), Math.sin(th)], 2.6), r: 0.3, role: 'truth', width: 3 },
    truthText([4.6, -2.6], s ? 'S’s z: spin ⟲ +' : flip ? 'z_b flipped: −' : 'z_b = z_s', 16),
  ],
  hints: ({ th, s, flip }) => {
    const tip = mulP([Math.cos(th), Math.sin(th)], 2.6);
    return [
      [ring([0, 0], 0.7)],
      [note([4.6, 1.6], 'spin about z_s', 16)],
      [s ? note([4.6, 0.9], 'ωˢ: S’s axes', 16) : note([4.6, 0.9], 'ωᵇ: B’s axes', 16), ring(s ? [0, 0] : tip, 0.35)],
      [s ? note([4.6, 0.2], '⟲ about z_s: +', 16) : note([4.6, 0.2], flip ? 'z_b = −z_s' : 'z_b = z_s', 18)],
    ];
  },
  misconceptions: [
    { test: (p, { k, th, s, flip }) => Math.abs(p - k * Math.cos(th)) < 0.26 && Math.abs(p - avTruth(k, s, flip)) > 0.26, hint: () => [note([4.6, -0.8], 'the angle θ does not matter', 14)] },
    { test: (p, { k, s, flip }) => (s || !flip) && Math.abs(p + k) < 0.01, hint: ({ s, flip }) => [note([4.6, -0.8], s && flip ? 'ωˢ ignores B’s flip' : '⟲ is positive', 16)] },
    { test: (p, { k, s, flip }) => !s && flip && Math.abs(p - k) < 0.01, hint: () => [note([4.6, -0.8], 'z_b points into page', 16)] },
  ],
});

/** Which formula turns ωᵇ into ωˢ (or back)? Checked on a drawn example. */
const avOrder = defineProbe<{ phi: number; toB: boolean; ord: number[] }, number>({
  id: 'rigid.angular-velocity-relation/r-or-rt', concept: 'rigid.angular-velocity-relation', pattern: 'pick-picture', prompt: 'Which formula gives ωˢ here?', difficulty: 2,
  promptFor: ({ toB }) => (toB ? 'Which formula gives ωᵇ here?' : 'Which formula gives ωˢ here?'),
  generate: (r) => ({ phi: r.pick([90, -90]) * DEG, toB: r() < 0.5, ord: order(r, 3) }),
  scene: ({ phi, toB }) => {
    // the same physical spin arrow, drawn at S and at B; toB: it is S’s x axis, else B’s x axis
    const B = pose(phi, 2.5, -0.5), wdir = toB ? [1.6, 0] as V2 : rotP(phi, [1.6, 0]), sg = phi > 0 ? '' : '−', og = phi > 0 ? '−' : '';
    return grid2(
      fr(pose(0, -2.5, -0.5), 'fixed', 'S', 1), arr([-2.5, -0.5], addP([-2.5, -0.5], wdir), 'given', 'ωˢ', 3.5),
      fr(B, 'given', 'B', 1), arr([B.x, B.y], addP([B.x, B.y], wdir), 'given', 'ωᵇ', 3.5),
      txt([-4.6, 3.0], `R = Rz(${phi > 0 ? '90' : '−90'}°)`, 'given', 18),
      toB ? txt([-4.6, 2.3], 'ωˢ = (1, 0, 0)', 'given', 18) : txt([4.6, 3.0], 'ωᵇ = (1, 0, 0)', 'given', 18),
      toB ? txt([4.6, 3.0], `ωᵇ = (0, ${og}1, 0)`, 'given', 18) : txt([-4.6, 2.3], `ωˢ = (0, ${sg}1, 0)`, 'given', 18),
    );
  },
  widget: ({ toB, ord }) => ({ k: 'choice', options: ord.map((k) => card((toB ? ['ωᵇ = Rᵀ ωˢ', 'ωᵇ = R ωˢ', 'ωᵇ = ωˢ'] : ['ωˢ = R ωᵇ', 'ωˢ = Rᵀ ωᵇ', 'ωˢ = ωᵇ'])[k]!)) }),
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ phi, toB }) => [
    truthText([4.6, -2.6], toB ? 'ωᵇ = Rᵀ ωˢ' : 'ωˢ = R ωᵇ', 24),
    toB ? truthText([4.6, -1.8], `Rᵀ(1,0,0) = (0, ${phi > 0 ? '−1' : '1'}, 0)`, 16) : truthText([4.6, -1.8], `R(1,0,0) = (0, ${phi > 0 ? '1' : '−1'}, 0)`, 16),
  ],
  hints: ({ phi, toB }) => [
    [box([4.6, 3.0], 3.4, 0.7), box([-4.6, 2.3], 3.4, 0.7)],
    [note([4.6, 2.2], toB ? 'S’s x, seen in B' : 'B’s x, seen in S', 16)],
    [note([4.6, 1.5], 'test on (1, 0, 0)', 16)],
    [note([4.6, 0.8], `R(1,0,0) = (0, ${phi > 0 ? '1' : '−1'}, 0)`, 16), note([4.6, 0.1], `Rᵀ(1,0,0) = (0, ${phi > 0 ? '−1' : '1'}, 0)`, 16)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1, hint: ({ toB }) => [note([4.6, -0.6], toB ? 'Rᵀ undoes R' : 'Rᵀ goes the other way', 15)] },
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note([4.6, -0.6], 'new axes, new numbers', 15)] },
  ],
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
    ], cam(5.5, [0.5, 0.5, 0.8], -0.9, 0.6));
  },
  widget: () => ({ k: 'value', min: -2, max: 2, step: 0.25, start: 0, display: 'slider' }),
  truth: ({ s, w, a }) => (s * a) / w,
  reveal: ({ s, w, a }) => [
    arr3([-0.1, -0.1, 0.9], [-0.1, -0.1, 0.9 + 0.7 * s], 'truth', 'ω', 4),
    t3([-0.8, -0.8, 2.7], s * a > 0 ? 'with ω: h > 0' : 'against ω: h < 0', 'truth'),
    t3([-0.8, -0.8, 1.1], `h = ${n(Math.abs(a))} ÷ ${w} = ${n((s * a) / w)}`, 'truth'),
  ],
  hints: ({ s, w, a }) => [
    [ring3([0.5, 0.5, 1.0], 0.3)],
    [note3([-0.8, -0.8, 2.3], 'h = advance ÷ turn rate')],
    [nudge3([0.5, 0.5, 1.5], [0.5, 0.5, 1.5 + 0.6 * s], 'ω this way')],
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
  reveal: ({ cx, rr, s }) => {
    // the wheel turns about the contact C: every point moves ⟂ to its line to C, faster the farther it is
    const C: V2 = [cx, -2.6], k = 1.5 / rr, at = (P: V2) => [seg(P, C, 'truth', true, 1.5), truthArrow(P, addP(P, mulP(perp(subP(P, C)), -s * k)))];
    return [
      ...axisDot(C, 'truth', 'axis'),
      ...at([cx, -2.6 + rr]), ...at([cx, -2.6 + 2 * rr]), ...at([cx - rr, -2.6 + rr]), ...at([cx + rr, -2.6 + rr]),
    ];
  },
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
  hints: ({ phi, p, i, j }) => {
    const H = hatRows(p), R = rotZ(phi).map((r) => r.map(cl)), PH: V2 = [5.3, 0.6], PR: V2 = [5.3, -1.3];
    const terms = [0, 1, 2].map((k) => `${paren(H[i]![k]!)}·${paren(R[k]![j - 3]!)}`).join(' + ');
    return [
      [box(cellAt(ADAT, 6, 6, 1, 4, 0.78, 0.48), 2.5, 1.5), box(cellAt(ADAT, 6, 6, i, j, 0.78, 0.48), 0.6, 0.45)],
      [note([3.6, PH[1]], 'p̂ =', 15), ...mat(PH, H, 'hint', 0.55, 0.42, 14)],
      [note([3.6, PR[1]], 'R =', 15), ...mat(PR, R, 'hint', 0.55, 0.42, 14)],
      [box(cellAt(PH, 3, 3, i, 1, 0.55, 0.42), 1.65, 0.4), box(cellAt(PR, 3, 3, 1, j - 3, 0.55, 0.42), 0.48, 1.2), note([4.9, -2.3], terms, 15)],
    ];
  },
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
      if (lenP(p) >= 1 && lenP(vs) >= 1 && lenP(vb) <= 2.5 && lenP(vb) > 0.4 && Math.abs(wpt(addP(p, addP(vs, wx(w, p))))[1]) < 3.4 && segDist(p, [0, 0], vs) >= 0.8) return { phi, p, vs, w };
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
    arr([-5.2, -1.9], [-2.3, -0.8], 'given', undefined, 2), arr([-1.6, -0.8], [1.2, -1.8], 'given', undefined, 2),
    txt([-3.75, -0.95], 'g1', 'given', 15), txt([-0.2, -0.95], 'g2', 'given', 15),
    txt([0, 2.6], inv ? 'Ad_((g1 g2)⁻¹) ξ = ?' : 'Ad_(g1 g2) ξ = ?', 'given', 26),
  ),
  widget: ({ inv, shown }) => ({ k: 'order', tiles: shown.map((k) => (inv ? ['Ad_(g1⁻¹)', 'Ad_(g2⁻¹)', 'ξ'] : ['Ad_g1', 'Ad_g2', 'ξ'])[k]!) }),
  truth: ({ inv, shown }) => (inv ? [1, 0, 2] : [0, 1, 2]).map((k) => shown.indexOf(k)),
  reveal: ({ inv }) => [truthText([0, 1.6], inv ? '= Ad_(g2⁻¹) Ad_(g1⁻¹) ξ' : '= Ad_g1 Ad_g2 ξ', 24)],
  hints: ({ inv }) => [
    [box([0, 2.6], 7.0, 0.9)],
    [note([4.8, 0.6], 'chains like poses', 15)],
    [note([4.8, -0.1], inv ? '(g1g2)⁻¹ = g2⁻¹g1⁻¹' : 'A→B, then B→C', 16)],
    [note([4.8, -0.8], 'ξ goes last', 16)],
  ],
  misconceptions: [{ test: (p, { inv, shown }) => p.map((j) => shown[j]).join() === (inv ? [0, 1, 2] : [1, 0, 2]).join(), hint: ({ inv }) => [note([4.8, -1.6], inv ? 'inverse flips the order' : 'keep g1 before g2', 15)] }],
});

/** Ad_(g1 g2) on a hinge twist: the axis is carried A → B → C, i.e. the point with C-coordinates q. */
const A0: V2 = [-4.5, -1.8];
const compose = (a: Pose2, b: Pose2): Pose2 => { const o = applyP(a, [b.x, b.y]); return pose(a.t + b.t, cl(o[0]), cl(o[1])); };
const aw = (p: V2): V2 => addP(A0, p);
const aiTwo = defineProbe<{ g1: Pose2; g2: Pose2; q: V2 }, V2>({
  id: 'rigid.adjoint-inverse/two-moves', concept: 'rigid.adjoint-inverse', pattern: 'place-point', prompt: 'Both moves carry the axis. Where now?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const g1 = pose(r.pick([90, -90, 180]) * DEG, r.int(1, 4), r.int(-1, 3)), g2 = pose(r.pick([90, -90, 180]) * DEG, r.int(-2, 3), r.int(-2, 2));
      const q: V2 = [r.int(-2, 2), r.int(-2, 2)], g12 = compose(g1, g2), t = clP(applyP(g12, q)), wrong = applyP(compose(g2, g1), q), mid = applyP(g1, q);
      const pts = [[0, 0], [g1.x, g1.y], [g12.x, g12.y], q, t, mid] as V2[];
      if (lenP(q) >= 1 && lenP(q) <= 2.3 && Math.hypot(g1.x, g1.y) >= 1.8 && Math.hypot(g12.x - g1.x, g12.y - g1.y) >= 1.8 && Math.hypot(g12.x, g12.y) >= 1.8
        && pts.every((p) => Math.abs(aw(p)[0]) <= 6.3 && Math.abs(aw(p)[1]) <= 3.0)
        && ([[0, 0], [g1.x, g1.y], [g12.x, g12.y]] as V2[]).every((o) => !near(t, o, 0.7)) && !near(t, q, 0.9) && !near(t, wrong, 1) && !near(t, mid, 1)) return { g1, g2, q };
    }
  },
  scene: ({ g1, g2, q }) => {
    const B = aw([g1.x, g1.y]), C = aw([compose(g1, g2).x, compose(g1, g2).y]);
    return grid2(
      fr(pose(0, A0[0], A0[1]), 'fixed', 'A', 0.8), fr(pose(g1.t, B[0], B[1]), 'given', 'B', 0.8), fr(pose(g1.t + g2.t, C[0], C[1]), 'given', 'C', 0.8),
      arr(addP(A0, mulP(unitP(subP(B, A0)), 0.3)), addP(B, mulP(unitP(subP(B, A0)), -0.3)), 'fixed', undefined, 1.5),
      arr(addP(B, mulP(unitP(subP(C, B)), 0.3)), addP(C, mulP(unitP(subP(C, B)), -0.3)), 'fixed', undefined, 1.5),
      txt(addP(mulP(addP(A0, B), 0.5), [0, 0.35]), 'g1', 'fixed', 14), txt(addP(mulP(addP(B, C), 0.5), [0, 0.35]), 'g2', 'fixed', 14),
      ...axisDot(aw(q), 'given', 'ξ axis'), txt([-4.6, 3.0], 'Ad_(g1 g2) ξ', 'given', 20),
    );
  },
  widget: () => ({ k: 'point', start: [6, 3], snap: 0.5 }),
  truth: ({ g1, g2, q }) => clP(aw(applyP(compose(g1, g2), q))),
  tolerance: 0.2,
  reveal: ({ g1, g2, q }) => {
    const g12 = compose(g1, g2), B = aw([g1.x, g1.y]), C = aw([g12.x, g12.y]);
    return [
      seg(A0, aw(q), 'truth', true), seg(B, aw(applyP(g1, q)), 'truth', true),
      truthArrow(C, aw(applyP(g12, q))), ...axisDot(clP(aw(applyP(g12, q))), 'truth', 'new axis'),
    ];
  },
  hints: ({ g1, g2, q }) => {
    const g12 = compose(g1, g2), B = aw([g1.x, g1.y]), C = aw([g12.x, g12.y]), a = Math.atan2(q[1], q[0]);
    return [
      [ring(aw(q), 0.45), ring(A0, 0.45), arr(A0, aw(q), 'hint', undefined, 2)],
      [note([-4.6, 2.3], 'carry A→B→C', 15)],
      [arr(B, aw(applyP(g1, q)), 'hint', 'in B', 2)],
      [{ k: 'arc', c: C, r: 0.7, a0: g12.t, a1: g12.t + a, role: 'hint', wedge: true }, seg(C, addP(C, mulP(dirP(g12.t + a), lenP(q) + 1)), 'hint', true), note([-4.6, 1.6], `|q| ≈ ${n(lenP(q), 1)}`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { g1, g2, q }) => near(p, aw(applyP(compose(g2, g1), q)), 0.3), hint: () => [note([-4.6, 0.9], 'wrong order of moves', 15)] },
    { test: (p, { g1, q }) => near(p, aw(applyP(g1, q)), 0.3), hint: () => [note([-4.6, 0.9], 'carry on to C', 15)] },
  ],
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
    [note([4.9, 0.9], 'block = −Rᵀ p̂', 16), note([cellAt(ADAT, 6, 6, 0, 1, 0.78, 0.48)[0], 1.85], 'Rᵀ', 15)],
    [box(cellAt(ADAT, 6, 6, i, 1, 0.78, 0.48), 2.1, 0.42), note([3.6, -0.6], 'p̂ =', 15), ...mat([5.3, -0.6], hatRows(p), 'hint', 0.55, 0.42, 14),
      box(cellAt([5.3, -0.6], 3, 3, 1, j - 3, 0.55, 0.42), 0.48, 1.2), note([4.9, -1.7], '−(Rᵀ row)·(p̂ col)', 15)],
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
      if (lenP(q) >= 1 && inView(nq, [g.x, g.y]) && Math.hypot(g.x, g.y) >= 1.5 && !near(nq, q, 0.6) && !near(nq, addP(q, [g.x, g.y]), 0.6)
        && segDist(nq, [0, 0], mulP([g.x, g.y], 0.85)) >= 0.5) return { q, g };
    }
  },
  scene: ({ q, g }) => grid2(
    fr(pose(0, 0, 0), 'fixed', 'S', 0.8), fr(g, 'given', 'g', 0.8), arr([0, 0], mulP([g.x, g.y], 0.85), 'fixed', undefined, 1.5),
    ...axisDot(q, 'given', 'ξ axis'), txt([-5, 3.0], 'g ξ̂ g⁻¹ = ?', 'given', 20),
  ),
  widget: () => ({ k: 'point', start: [6, 3], snap: 0.5 }),
  truth: ({ q, g }) => clP(applyP(g, q)),
  tolerance: 0.2,
  reveal: ({ q, g }) => {
    // the stick S → q is carried rigidly: the same stick, turned by g, from g’s origin
    const a = Math.atan2(q[1], q[0]);
    return [
      seg([0, 0], q, 'truth', true), seg([g.x, g.y], applyP(g, q), 'truth', true),
      { k: 'arc', c: [g.x, g.y], r: 0.6, a0: a, a1: a + g.t, role: 'truth' },
      ...axisDot(clP(applyP(g, q)), 'truth', 'new axis'),
    ];
  },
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

/** Side view of a screw (wave spacing ∝ pitch) moved by g: pick the moved screw. Each card repeats the original as a faint reference. */
const PW = (h: number) => 2.4 * h;   // wave period (world units) for pitch h
const conjPitch = defineProbe<{ h: number; ord: number[] }, number>({
  id: 'rigid.adjoint-twist-conjugation/pitch-same', concept: 'rigid.adjoint-twist-conjugation', pattern: 'pick-picture', prompt: 'g moves this screw. Which is the result?', difficulty: 2,
  generate: (r) => ({ h: r.pick([0.5, 0.75, 1]), ord: order(r, 4) }),
  scene: ({ h }) => grid2(
    seg([-4, -3.2], [-4, 3.2], 'given', false, 2), { k: 'param', f: (s) => [-4 + 0.45 * Math.sin((2 * PI * (6 * s - 3)) / PW(h)), 6 * s - 3], from: 0, to: 1, role: 'given', width: 2 },
    txt([-5.6, 2.6], `h = ${n(h)}`, 'given', 20),
    arr([-3.2, 0.5], [0.6, 0.5], 'fixed', 'g: turn + shift', 2), seg([1, 0], [6.5, 0], 'fixed', true, 2), txt([3.8, -0.6], 'moved axis', 'fixed', 15),
  ),
  widget: ({ h, ord }) => {
    // same world scale as the scene: a card is 6 units wide, so its waves can be compared with the reference above them
    const wave = (hh: number, y: number, role: Role, width: number): El2 => ({ k: 'param', f: (s) => [-2.7 + 5.4 * s, y + 0.32 * Math.sin((2 * PI * (5.4 * s)) / PW(hh))], from: 0, to: 1, role, width });
    const ref: El2[] = [seg([-2.8, 1.0], [2.8, 1.0], 'fixed', false, 1), wave(h, 1.0, 'fixed', 1.5), txt([-2.4, 1.6], 'before', 'fixed', 12)];
    const kinds: El2[][] = [[wave(h, -0.6, 'given', 2.5)], [wave(2 * h, -0.6, 'given', 2.5)], [wave(h / 2, -0.6, 'given', 2.5)], [...spin2([0, -0.6], 1, 0.45, 'given')]];
    return { k: 'choice', options: ord.map((k) => scene2([-3, -1.8, 3, 1.9], ...ref, seg([-2.8, -0.6], [2.8, -0.6], 'given', false, 1.5), txt([-2.4, -1.45], 'after', 'given', 12), ...kinds[k]!)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ h }) => {
    const P = PW(h), y0 = -2.4, x0 = 1.6;
    const tickY = (y: number): El2 => seg([-4.45, y], [-3.55, y], 'truth', false, 3), tickX = (x: number): El2 => seg([x, -0.5], [x, 0.5], 'truth', false, 3);
    return [
      { k: 'param', f: (s) => [1 + 5.5 * s, 0.45 * Math.sin((2 * PI * (5.5 * s)) / P)], from: 0, to: 1, role: 'truth', width: 2.5 },
      tickY(y0), tickY(y0 + P), tickX(x0), tickX(x0 + P),
      truthText([3.8, 2.4], `still h = ${n(h)}`, 22), truthText([3.8, 1.6], 'same spacing', 16),
    ];
  },
  hints: () => [
    [ring([-4, 0], 0.9)],
    [note([3.8, 2.6], 'g is rigid', 18)],
    [note([3.8, 1.9], 'slide per turn', 16)],
    [note([3.8, -1.4], 'same spacing?', 16)],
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
      if (lenP(q) >= 1 && Math.abs(qb[0]) <= 2.5 && Math.abs(qb[1]) <= 2.5 && lenP(qb) >= 1 && !near(qb, subP(q, [g0.x, g0.y]), 0.5) && !near(qb, q, 0.5) && Math.hypot(g0.x, g0.y) >= 1) return { q, g0 };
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

// ═════════════════════════ velocity chains ═════════════════════════
const dirP = (a: number): V2 => [Math.cos(a), Math.sin(a)];
/** A two-joint planar chain: ⊙ joints at j1 and j2, links to the tip, optional spin arrows. */
function chain2(j1: V2, j2: V2, tip: V2, w1: number | null, w2: number | null, lab1?: string, lab2?: string): El2[] {
  return [
    { k: 'arm', pts: [j1, j2, tip], role: 'given', width: 9 },
    ...axisDot(j1, 'given'), ...axisDot(j2, 'given'),
    ...(w1 !== null ? spin2(j1, w1, 0.55, 'given', lab1) : []),
    ...(w2 !== null ? spin2(j2, w2, 0.55, 'given', lab2) : []),
  ];
}
/** A small anchor square: this frame is bolted down. */
const pin = (c: V2): El2 => ({ k: 'polyline', closed: true, fill: true, role: 'fixed', pts: [[c[0] - 0.2, c[1] - 0.5], [c[0] + 0.2, c[1] - 0.5], [c[0], c[1] - 0.18]] });

type SChain = { j1: V2; a1: number; a2: number; w1: number; w2: number };
const sj2 = (c: SChain): V2 => clP(addP(c.j1, mulP(dirP(c.a1), 2)));
const stip = (c: SChain): V2 => clP(addP(sj2(c), mulP(dirP(c.a1 + c.a2), 1.5)));
/** Vˢ_ac = Vˢ_ab + Ad_(g_ab) Vˢ_bc: joint 1 at j1 (in A), joint 2 at B’s origin. */
function vsChain(c: SChain) {
  const v1 = clP(mulP(wx(c.w1, c.j1), -1));
  const gab = pose(c.a1, sj2(c)[0], sj2(c)[1]), v2 = adP(g3(gab), [0, 0], c.w2).v;
  return { v1, v2, v: clP(addP(v1, v2)), w: c.w1 + c.w2 };
}
function genSChain(r: Rng, rates: () => [number, number], ok: (c: SChain) => boolean): SChain {
  for (;;) {
    const j1: V2 = [r.int(-3, 1), r.int(-2, 1)], a1 = r.int(0, 7) * 45 * DEG, a2 = r.pick([45, 90, -45, -90]) * DEG, [w1, w2] = rates();
    const c = { j1, a1, a2, w1, w2 }, j2 = sj2(c), tip = stip(c);
    if (lenP(j1) >= 1 && lenP(j2) >= 1 && [j1, j2, tip].every((p) => Math.abs(p[0]) <= 3.2 && Math.abs(p[1]) <= 2.6) && ok(c)) return c;
  }
}
const sChainScene = (c: SChain, lab1: string, lab2: string, ...extra: El2[]): Scene2 => {
  const j2 = sj2(c), tip = stip(c);
  return grid2(
    fr(pose(0, 0, 0), 'fixed', 'A', 0.7), pin([0, 0]),
    ...chain2(c.j1, j2, tip, c.w1, c.w2, lab1, lab2),
    fr(pose(c.a1, j2[0], j2[1]), 'given', 'B', 0.6), fr(pose(c.a1 + c.a2, tip[0], tip[1]), 'given', 'C', 0.6),
    ...extra,
  );
};

/** Both joints turn: draw vˢ_ac = joint-1 part + joint-2 part (its axis where it is now). */
const svcDraw = defineProbe<SChain, V2>({
  id: 'rigid.spatial-velocity-chain/draw-total', concept: 'rigid.spatial-velocity-chain', pattern: 'place-vector', prompt: 'Draw vˢ_ac at A’s origin.', difficulty: 4,
  generate: (r) => genSChain(r, () => [r.sign(), r.sign()], (c) => {
    const { v1, v2, v } = vsChain(c);
    return lenP(v) >= 0.7 && lenP(v) <= 3.3 && lenP(v1) >= 0.9 && lenP(v2) >= 0.9 && !near(v, v1, 0.7) && !near(v, v2, 0.7) && !near(v, subP(v1, v2), 0.7);
  }),
  scene: (c) => sChainScene(c, `θ̇1 = ${n(c.w1)}`, `θ̇2 = ${n(c.w2)}`,
    txt([5.3, 3.2], 'Vˢ_ac =', 'given', 15), txt([5.3, 2.75], 'Vˢ_ab + Ad_(g_ab) Vˢ_bc', 'given', 15)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: (c) => vsChain(c).v,
  tolerance: 0.2,
  reveal: (c) => [truthArrow([0, 0], vsChain(c).v, 'vˢ_ac')],
  hints: (c) => {
    const { v1, v2 } = vsChain(c);
    return [
      [ring([0, 0], 0.4), note([5.3, 2.2], 'body point at A', 14)],
      [arr([0, 0], v1, 'hint', 'joint 1', 2.5)],
      [seg(sj2(c), [0, 0], 'hint', true), note([5.3, 1.7], 'joint 2: axis now', 14)],
      [arr([0, 0], v2, 'hint', 'joint 2', 2.5), note([5.3, 1.0], 'add the two', 14)],
    ];
  },
  misconceptions: [
    { test: (p, c) => near(p, vsChain(c).v1), hint: () => [note([5.3, 0.2], 'add joint 2’s part', 15)] },
    { test: (p, c) => near(p, vsChain(c).v2), hint: () => [note([5.3, 0.2], 'add joint 1’s part', 15)] },
    { test: (p, c) => near(p, subP(vsChain(c).v1, vsChain(c).v2)), hint: () => [note([5.3, 0.2], 'check joint 2’s sign', 15)] },
  ],
});

/** The ω part of Vˢ_ac: spins add, Ad leaves a z-spin alone. */
const svcSpin = defineProbe<SChain, number>({
  id: 'rigid.spatial-velocity-chain/total-spin', concept: 'rigid.spatial-velocity-chain', pattern: 'set-value', prompt: 'Set the spin ω_z of Vˢ_ac.', difficulty: 2,
  generate: (r) => genSChain(r, () => {
    for (;;) { const w1 = r.pick([-3, -2, -1, 1, 2, 3]), w2 = r.pick([-3, -2, -1, 1, 2, 3]); if (w1 + w2 !== 0 && Math.abs(w1 + w2) <= 5) return [w1, w2]; }
  }, () => true),
  scene: (c) => sChainScene(c, `θ̇1 = ${n(c.w1)}`, `θ̇2 = ${n(c.w2)}`, txt([5.3, 3.1], 'ω part of Vˢ_ac', 'given', 15)),
  widget: () => ({ k: 'value', min: -6, max: 6, step: 1, start: 0, display: 'slider' }),
  truth: (c) => cl(c.w1 + adjointSpin(c)),
  reveal: (c) => [truthText([5.3, -3.0], `ω_z = ${n(c.w1 + c.w2)}`, 22)],
  hints: (c) => [
    [ring(c.j1, 0.75), ring(sj2(c), 0.75)],
    [note([5.3, 2.3], 'C turns at both', 15)],
    [note([5.3, 1.6], 'Ad_g: ω ↦ Rω', 15), note([5.3, 0.9], 'R keeps ẑ', 15)],
    [note([5.3, 0.2], `Ad keeps ${n(c.w2)}`, 15)],
  ],
  misconceptions: [
    { test: (p, c) => p === c.w2, hint: () => [note([5.3, -0.7], 'joint 1 turns C too', 15)] },
    { test: (p, c) => p === c.w1, hint: () => [note([5.3, -0.7], 'joint 2 adds spin', 15)] },
    { test: (p, c) => p === c.w1 - c.w2 && c.w2 !== 0, hint: () => [note([5.3, -0.7], 'spins simply add', 15)] },
  ],
});
/** z-spin of Ad_(g_ab) Vˢ_bc, read from the 6×6 adjoint. */
function adjointSpin(c: SChain) { const j2 = sj2(c); return cl(mulV(adjoint(g3(pose(c.a1, j2[0], j2[1]))), tw([0, 0], c.w2))[5]!); }

/** One joint is locked: which term of the chain rule drops out? (spatial or body version) */
function zeroTerm(body: boolean) {
  const terms = body ? ['Ad Vᵇ_ab', 'Vᵇ_bc'] : ['Vˢ_ab', 'Ad Vˢ_bc'];
  const fullEq = body ? ['Vᵇ_ac =', 'Ad_(g_bc⁻¹) Vᵇ_ab + Vᵇ_bc'] : ['Vˢ_ac =', 'Vˢ_ab + Ad_(g_ab) Vˢ_bc'];
  const kindsOf = (lockB: boolean) => [lockB ? terms[0]! : terms[1]!, lockB ? terms[1]! : terms[0]!, 'neither', 'both'];
  const J1: V2 = [-3.2, -1.8];
  return defineProbe<{ lockB: boolean; a1: number; a2: number; w: number; ord: number[] }, number>({
    id: `rigid.${body ? 'body' : 'spatial'}-velocity-chain/zero-term`, concept: `rigid.${body ? 'body' : 'spatial'}-velocity-chain`, pattern: 'pick-picture', prompt: 'Which term is zero now?', difficulty: 2,
    generate: (r) => ({ lockB: r() < 0.5, a1: r.pick([30, 60]) * DEG, a2: r.pick([-45, -75]) * DEG, w: r.sign(), ord: order(r, 4) }),
    scene: ({ lockB, a1, a2, w }) => {
      const j2 = addP(J1, mulP(dirP(a1), 2.6)), tip = addP(j2, mulP(dirP(a1 + a2), 2.2)), locked = lockB ? J1 : j2;
      return grid2(
        fr(pose(0, -5.4, -2.6), 'fixed', 'A', 0.7), pin([-5.4, -2.6]), seg([-5.4, -2.6], J1, 'fixed', false, 3),
        ...chain2(J1, j2, tip, lockB ? null : w, lockB ? w : null),
        fr(pose(a1, j2[0], j2[1]), 'given', 'B', 0.6), fr(pose(a1 + a2, tip[0], tip[1]), 'given', 'C', 0.6),
        plate(locked, 0.3, 'given'), txt(addP(locked, [0, -0.75]), 'locked', 'given', 16),
        txt([0.6, 3.15], fullEq[0]!, 'given', 20), txt([0.6, 2.5], fullEq[1]!, 'given', 20),
        txt([4.6, -1.6], lockB ? 'B fixed in A' : 'C fixed to B', 'given', 20),
      );
    },
    widget: ({ lockB, ord }) => ({ k: 'choice', options: ord.map((k) => card(kindsOf(lockB)[k]!)) }),
    truth: ({ ord }) => ord.indexOf(0),
    reveal: ({ lockB }) => [truthText([4.6, -2.6], `${kindsOf(lockB)[0]} = 0`, 22)],
    hints: ({ lockB, a1 }) => [
      [ring(lockB ? J1 : addP(J1, mulP(dirP(a1), 2.6)), 0.6)],
      [note([4.6, 1.9], lockB ? 'B never moves in A' : 'C never moves in B', 15)],
      [box([0.6, 2.8], 6.4, 1.4)],
      [note([4.6, 1.2], body ? 'Vᵇ_ab: B in A' : 'Vˢ_ab: B in A', 15), note([4.6, 0.5], body ? 'Vᵇ_bc: C in B' : 'Vˢ_bc: C in B', 15)],
    ],
    misconceptions: [
      { test: (p, { ord }) => ord[p] === 1, hint: () => [note([4.6, -0.4], 'which pair locked?', 15)] },
      { test: (p, { ord }) => ord[p] === 3, hint: () => [note([4.6, -0.4], 'other joint turns', 15)] },
      { test: (p, { ord }) => ord[p] === 2, hint: () => [note([4.6, -0.4], 'locked pair: V = 0', 15)] },
    ],
  });
}
const svcZero = zeroTerm(false);

// ── body-velocity chain: A at W0 = joint 1, B at joint 2, C at the tip ──
type BChain = { a1: number; a2: number; w1: number; w2: number };
const bj2 = (c: BChain): V2 => clP(addP(W0, mulP(dirP(c.a1), 2)));
const btip = (c: BChain): V2 => clP(addP(bj2(c), mulP(dirP(c.a1 + c.a2), 1.5)));
/** Vᵇ_ac = Ad_(g_bc⁻¹) Vᵇ_ab + Vᵇ_bc, everything with the math adjoint. */
function vbChain(c: BChain) {
  const gab = g3(pose(c.a1, 2 * Math.cos(c.a1), 2 * Math.sin(c.a1))), gbc = g3(pose(c.a2, 1.5, 0));
  const vab = adP(invSE3(gab), [0, 0], c.w1), vbc = adP(invSE3(gbc), [0, 0], c.w2), t1 = adP(invSE3(gbc), vab.v, vab.w);
  return { t1: t1.v, t2: vbc.v, v: clP(addP(t1.v, vbc.v)) };
}
/** Tip velocity (world) from each joint. */
const tipParts = (c: BChain): [V2, V2] => [wx(c.w1, subP(btip(c), W0)), wx(c.w2, subP(btip(c), bj2(c)))];

const bvcDraw = defineProbe<BChain, V2>({
  id: 'rigid.body-velocity-chain/draw-in-c', concept: 'rigid.body-velocity-chain', pattern: 'place-vector', prompt: 'Draw vᵇ_ac in C’s own axes.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const c = { a1: r.int(0, 7) * 45 * DEG, a2: r.pick([45, 90, 135, -45, -90, -135]) * DEG, w1: r.sign(), w2: r.sign() };
      const pts = [bj2(c), btip(c)], { t1, t2, v } = vbChain(c), u = addP(...tipParts(c));
      if (pts.every((p) => p[0] >= -6.2 && p[0] <= 0.6 && Math.abs(p[1]) <= 2.8) && lenP(v) >= 0.7 && lenP(v) <= 2.7
        && !near(v, u, 0.7) && !near(v, t1, 0.7) && !near(v, t2, 0.7)) return c;
    }
  },
  scene: (c) => {
    const j2 = bj2(c), tip = btip(c);
    return grid2(
      fr(pose(0, W0[0], W0[1]), 'fixed', 'A', 0.7), pin(W0),
      ...chain2(W0, j2, tip, c.w1, c.w2, `θ̇1 = ${n(c.w1)}`, `θ̇2 = ${n(c.w2)}`),
      fr(pose(c.a1, j2[0], j2[1]), 'given', 'B', 0.6), fr(pose(c.a1 + c.a2, tip[0], tip[1]), 'given', 'C', 0.7),
      ...panel(PANEL, 'C’s own axes', DIV),
    );
  },
  widget: () => ({ k: 'vector', from: PANEL, snap: 0.5 }),
  truth: (c) => clP(addP(PANEL, vbChain(c).v)),
  tolerance: 0.2,
  reveal: (c) => [truthArrow(PANEL, addP(PANEL, vbChain(c).v), 'vᵇ_ac')],
  hints: (c) => {
    const tip = btip(c), [u1, u2] = tipParts(c), th = c.a1 + c.a2, u = addP(u1, u2);
    return [
      [ring(tip, 0.45), note([PANEL[0], -3.0], 'vᵇ: C’s origin moving', 14)],
      [arr(tip, addP(tip, u1), 'hint', 'joint 1', 2.5)],
      [arr(tip, addP(tip, u2), 'hint', 'joint 2', 2.5)],
      [seg(addP(tip, mulP(dirP(th), -2)), addP(tip, mulP(dirP(th), 2.5)), 'hint', true), { k: 'arc', c: tip, r: 0.6, a0: th, a1: th + angTo(th, Math.atan2(u[1], u[0])), role: 'hint', wedge: true }, note([PANEL[0], 2.6], 'angle from x_C', 14)],
    ];
  },
  misconceptions: [
    { test: (p, c) => near(p, addP(PANEL, addP(...tipParts(c)))), hint: () => [note([PANEL[0], -2.3], 'turn into C’s axes', 15)] },
    { test: (p, c) => near(p, addP(PANEL, vbChain(c).t2)), hint: () => [note([PANEL[0], -2.3], 'joint 1 counts too', 15)] },
    { test: (p, c) => near(p, addP(PANEL, vbChain(c).t1)), hint: () => [note([PANEL[0], -2.3], 'joint 2 counts too', 15)] },
  ],
});

/** Order the tiles of the body chain rule (commuting the sum is fine). The frames get shuffled letters,
 *  so the learner must read which frame is the base, the middle and the tip from the picture. */
const bvLetters = (L: number[]) => ({ X: 'ABC'[L[0]!]!, Y: 'ABC'[L[1]!]!, Z: 'ABC'[L[2]!]!, x: 'abc'[L[0]!]!, y: 'abc'[L[1]!]!, z: 'abc'[L[2]!]! });
const bvTiles = (L: number[]) => { const { x, y, z } = bvLetters(L); return [`Ad_(g_${y}${z}⁻¹)`, `Vᵇ_${x}${y}`, '+', `Vᵇ_${y}${z}`]; };
/** Panel arrows are drawn at half size so the chain fits beside the arm. */
const BVS = 0.5;
const bvcOrder = defineProbe<BChain & { L: number[]; shown: number[] }, number[]>({
  id: 'rigid.body-velocity-chain/order-tiles', concept: 'rigid.body-velocity-chain', pattern: 'order-steps', prompt: 'Order the tiles to build the tip’s Vᵇ.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const c = { a1: r.int(0, 7) * 45 * DEG, a2: r.pick([45, 90, 135, -45, -90, -135]) * DEG, w1: r.sign(), w2: r.sign() };
      const pts = [bj2(c), btip(c)], { t1, t2 } = vbChain(c), e1 = addP(PANEL, mulP(t1, BVS)), e2 = addP(e1, mulP(t2, BVS));
      if (pts.every((p) => p[0] >= -6.2 && p[0] <= 0.6 && p[1] >= -2.8 && p[1] <= 1.6) && lenP(t1) >= 0.6 && lenP(t2) >= 0.6
        && [e1, e2].every((p) => p[0] >= DIV + 0.4 && p[0] <= 6.7 && Math.abs(p[1]) <= 2.6)) {
        let shown: number[]; do shown = scramble(r, 4); while (shown.join() === '0,1,2,3' || shown.join() === '3,2,0,1');
        return { ...c, L: r.shuffle([0, 1, 2]), shown };
      }
    }
  },
  scene: (c) => {
    const j2 = bj2(c), tip = btip(c), { X, Y, Z, x, z } = bvLetters(c.L);
    return grid2(
      fr(pose(0, W0[0], W0[1]), 'fixed', undefined, 0.7), pin(W0), txt(addP(W0, [-0.85, -0.3]), X, 'fixed', 15),
      ...chain2(W0, j2, tip, c.w1, c.w2),
      fr(pose(c.a1, j2[0], j2[1]), 'given', Y, 0.6), fr(pose(c.a1 + c.a2, tip[0], tip[1]), 'given', Z, 0.7),
      ...panel(PANEL, `${Z}’s own axes`, DIV),
      txt([-2.6, 3.0], `Vᵇ_${x}${z} = ? ? ? ?`, 'given', 22),
    );
  },
  widget: ({ L, shown }) => ({ k: 'order', tiles: shown.map((k) => bvTiles(L)[k]!) }),
  truth: ({ shown }) => [0, 1, 2, 3].map((k) => shown.indexOf(k)),
  judge: (p, { shown }) => {
    const ks = p.map((j) => shown[j]), e = Math.min(...[[0, 1, 2, 3], [3, 2, 0, 1]].map((s) => s.filter((k, i) => ks[i] !== k).length));
    return { ok: e === 0, err: e };
  },
  reveal: (c) => {
    const { t1, t2 } = vbChain(c), { x, y, z } = bvLetters(c.L), e1 = addP(PANEL, mulP(t1, BVS));
    return [
      truthText([-2.6, 2.3], `= Ad_(g_${y}${z}⁻¹) Vᵇ_${x}${y} + Vᵇ_${y}${z}`, 18),
      truthArrow(PANEL, e1), truthArrow(e1, addP(e1, mulP(t2, BVS)), `Vᵇ_${y}${z}`),
      truthText(addP(mulP(addP(PANEL, e1), 0.5), mulP(unitP([-t1[1], t1[0]]), -t1[1] * t2[0] + t1[0] * t2[1] > 0 ? -0.45 : 0.45)), `Ad Vᵇ_${x}${y}`, 14),
    ];
  },
  hints: (c) => {
    const tip = btip(c), [u1, u2] = tipParts(c), { t1 } = vbChain(c), { Z, x, y, z } = bvLetters(c.L);
    return [
      [box([-2.6, 3.0], 5.0, 0.8), ring(tip, 0.45)],
      [note([PANEL[0], -2.3], `Vᵇ_${x}${z}: ${Z}’s axes`, 15)],
      [arr(tip, addP(tip, u1), 'hint', 'joint 1', 2.5), arr(PANEL, addP(PANEL, mulP(t1, BVS)), 'hint', `Ad Vᵇ_${x}${y}`, 2.5)],
      [arr(tip, addP(tip, u2), 'hint', 'joint 2', 2.5), note([PANEL[0], -3.0], `then + Vᵇ_${y}${z}`, 15)],
    ];
  },
  misconceptions: [{ test: (p, { shown }) => p.map((j) => shown[j]).join() === '0,3,2,1', hint: ({ L }) => [note([-2.6, 1.6], `Ad acts on Vᵇ_${bvLetters(L).x}${bvLetters(L).y}`, 15)] }],
});
const bvcZero = zeroTerm(true);

// ═════════════════════════ fixed observers ═════════════════════════
const FF_KINDS = ['only Vˢ', 'only Vᵇ', 'both', 'neither'];
const ffPick = defineProbe<{ changes: boolean; ord: number[] }, number>({
  id: 'rigid.fixed-frames-velocity/which-changes', concept: 'rigid.fixed-frames-velocity', pattern: 'pick-picture', prompt: 'The observer moves from A to B.', difficulty: 2,
  generate: (r) => ({ changes: r() < 0.5, ord: order(r, 4) }),
  scene: ({ changes }) => grid2(
    fr(pose(0, -5, -2.2), 'fixed', 'A', 0.8), pin([-5, -2.2]), fr(pose(0.5, -1.5, 1.6), 'fixed', 'B', 0.8), pin([-1.5, 1.6]),
    arr([-4.6, -1.7], [-1.9, 1.2], 'fixed', undefined, 1.5), txt([-2.4, -0.6], 'observer moves', 'fixed', 14),
    { k: 'body', pose: pose(0.4, 3.2, -1.2), shape: [[-0.7, -0.45], [0.7, -0.45], [0.7, 0.45], [-0.7, 0.45]], role: 'given' },
    fr(pose(0.4, 3.2, -1.2), 'given', 'C', 0.7), ...spin2([3.2, -1.2], 1, 0.9, 'given'), arr([3.2, -1.2], [4.6, 0.2], 'given', undefined, 2.5),
    txt([3.6, 2.8], changes ? 'Which one changes?' : 'Which one stays?', 'given', 20),
  ),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => card(FF_KINDS[k]!)) }),
  truth: ({ changes, ord }) => ord.indexOf(changes ? 0 : 1),
  reveal: ({ changes }) => {
    // C moves with ṗ = (1.4, 1.4) at its origin and spins at ω = 0.3: vˢ seen by an observer is the velocity of the body point at its origin
    const C: V2 = [3.2, -1.2], pd: V2 = [1.4, 1.4], w = 0.3, at = (o: V2) => addP(pd, wx(w, subP(o, C))), IN: V2 = [5.3, 1.4];
    return [
      truthArrow([-5, -2.2], addP([-5, -2.2], at([-5, -2.2])), 'Vˢ from A'), truthArrow([-1.5, 1.6], addP([-1.5, 1.6], at([-1.5, 1.6])), 'Vˢ from B'),
      fr(pose(0, IN[0], IN[1]), 'fixed', undefined, 0.5), truthArrow(IN, addP(IN, mulP(rotP(-0.4, pd), 0.6))), truthText([5.6, 0.8], 'Vᵇ: same', 15),
      truthText([3.6, -3.0], changes ? 'Vˢ changes' : 'Vᵇ stays', 22),
    ];
  },
  hints: () => [
    [ring([3.2, -1.2], 1.0)],
    [note([-4.2, 3.0], 'Vᵇ: C’s own axes', 15)],
    [note([-4.2, 2.3], 'Vˢ: observer’s axes', 15)],
    [note([-4.2, 1.6], 'Vˢ_ac = Ad Vˢ_bc', 15)],
  ],
  misconceptions: [
    { test: (p, { changes, ord }) => ord[p] === (changes ? 1 : 0), hint: () => [note([-4.2, 0.8], 'C never sees A', 15)] },
    { test: (p, { ord }) => ord[p] === 2 || ord[p] === 3, hint: () => [note([-4.2, 0.8], 'only one depends', 15)] },
  ],
});

/** B is bolted at g_ab; Vˢ_bc is the velocity of C’s point at B. Draw vˢ_ac at A. */
const ffDraw = defineProbe<{ p: V2; phi: number; z: V2; w: number }, V2>({
  id: 'rigid.fixed-frames-velocity/draw-vs-a', concept: 'rigid.fixed-frames-velocity', pattern: 'place-vector', prompt: 'Draw vˢ_ac at A’s origin.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-2, 3), r.pick([-2, -1, 1, 2])], phi = r.pick([0, 90, 180, -90]) * DEG, z: V2 = [r.int(-3, 3), r.int(-2, 2)], w = r.sign();
      const vw = wx(w, subP(p, z)), truth = mulP(wx(w, z), -1);
      if (lenP(p) >= 1.5 && lenP(vw) >= 1 && lenP(vw) <= 2.5 && lenP(truth) >= 0.7 && lenP(truth) <= 3.2 && !near(truth, vw, 0.7) && !near(truth, rotP(-phi, vw), 0.7) && inView(addP(p, vw))) return { p, phi, z, w };
    }
  },
  scene: ({ p, phi, z, w }) => {
    const vw = wx(w, subP(p, z)), vb = clP(rotP(-phi, vw));
    return grid2(
      fr(pose(0, 0, 0), 'fixed', 'A', 0.7), pin([0, 0]), fr(pose(phi, p[0], p[1]), 'fixed', 'B', 0.8), pin(p),
      arr(p, addP(p, vw), 'given', 'vˢ_bc', 3), ...spin2(p, w, 0.6, 'given'),
      txt([-5.2, 3.0], `vˢ_bc = (${n(vb[0])}, ${n(vb[1])}, 0)`, 'given', 15), txt([-5.2, 2.4], `ω = (0, 0, ${n(w)})`, 'given', 15), txt([-5.2, 1.8], 'A, B bolted', 'given', 15),
    );
  },
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: ({ p, phi, z, w }) => adP(g3(pose(phi, p[0], p[1])), clP(rotP(-phi, wx(w, subP(p, z)))), w).v,
  tolerance: 0.2,
  reveal: ({ z, w }) => [truthArrow([0, 0], clP(mulP(wx(w, z), -1)), 'vˢ_ac')],
  hints: ({ p, z, w }) => {
    const vw = wx(w, subP(p, z));
    return [
      [ring([0, 0], 0.4), ring(p, 0.45)],
      [seg(p, [0, 0], 'hint', true), note([-5.2, 1.1], 'other body point', 14)],
      [arr([0, 0], vw, 'hint', 'copy', 2)],
      [arr([0, 0], wx(w, mulP(p, -1)), 'hint', 'ω × (A − B)', 2)],
    ];
  },
  misconceptions: [
    { test: (v, { p, z, w }) => near(v, wx(w, subP(p, z))), hint: () => [note([-5.2, 0.3], 'add ω × (A − B)', 15)] },
    { test: (v, { p, phi, z, w }) => phi !== 0 && near(v, rotP(-phi, wx(w, subP(p, z)))), hint: () => [note([-5.2, 0.3], 'turn into A’s axes', 15)] },
  ],
});

/** Body velocity does not care which bolted frame watches: Vᵇ_ac = Vᵇ_bc. */
const ffSame = defineProbe<{ pb: V2; phiB: number; pc: V2; phiC: number; vb: V2; w: number }, V2>({
  id: 'rigid.fixed-frames-velocity/vb-same', concept: 'rigid.fixed-frames-velocity', pattern: 'place-vector', prompt: 'From A: draw vᵇ_ac in C’s axes.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const pb: V2 = [r.int(-2, -1), r.int(2, 3)], phiB = r.pick([90, -90, 180]) * DEG, pc: V2 = [r.int(2, 3), r.int(-2, -1)], phiC = r.pick([45, 90, -45, 135]) * DEG;
      const vb: V2 = [r.int(-2, 2), r.int(-2, 2)];
      if (lenP(vb) >= 1 && lenP(vb) <= 2.5 && !near(rotP(phiB, vb), vb, 0.7) && !near(rotP(phiC, vb), vb, 0.7) && !near(rotP(phiB, vb), rotP(phiC, vb), 0.5)) return { pb, phiB, pc, phiC, vb, w: r.sign() };
    }
  },
  scene: ({ pb, phiB, pc, phiC, vb, w }) => {
    const C = wpt(pc);
    return grid2(
      fr(pose(0, W0[0], W0[1]), 'fixed', 'A', 0.7), pin(W0), fr(pose(phiB, wpt(pb)[0], wpt(pb)[1]), 'fixed', 'B', 0.7), pin(wpt(pb)),
      { k: 'body', pose: pose(phiC, C[0], C[1]), shape: [[-0.55, -0.4], [0.55, -0.4], [0.55, 0.4], [-0.55, 0.4]], role: 'given' },
      fr(pose(phiC, C[0], C[1]), 'given', 'C', 0.7), ...spin2(C, w, 0.8, 'given'), arr(C, addP(C, rotP(phiC, vb)), 'given', undefined, 2.5),
      txt([-3.0, 3.0], `from B: vᵇ_bc = (${n(vb[0])}, ${n(vb[1])}, 0)`, 'given', 15),
      ...panel(PANEL, 'C’s own axes', DIV),
    );
  },
  widget: () => ({ k: 'vector', from: PANEL, snap: 0.5 }),
  truth: ({ pb, phiB, pc, phiC, vb, w }) => {
    const gab = g3(pose(phiB, pb[0], pb[1])), gac = g3(pose(phiC, pc[0], pc[1])), gbc = mul(invSE3(gab), gac);
    const vsbc = adP(gbc, vb, w), vsac = adP(gab, vsbc.v, vsbc.w);
    return clP(addP(PANEL, adP(invSE3(gac), vsac.v, vsac.w).v));
  },
  tolerance: 0.2,
  reveal: ({ pc, phiC, vb }) => {
    const C = wpt(pc);
    return [
      truthArrow(PANEL, addP(PANEL, vb), 'vᵇ_ac'), truthArrow(C, addP(C, rotP(phiC, vb))),
      { k: 'arc', c: C, r: 0.55, a0: phiC, a1: phiC + Math.atan2(vb[1], vb[0]), role: 'truth' },
      { k: 'arc', c: PANEL, r: 0.55, a0: 0, a1: Math.atan2(vb[1], vb[0]), role: 'truth' },
    ];
  },
  hints: ({ pb, phiB, pc, phiC, vb }) => {
    const C = wpt(pc), B = wpt(pb);
    return [
      [ring(C, 0.9)],
      [note([PANEL[0], -2.2], 'Vᵇ: C’s own axes', 14)],
      [{ k: 'arc', c: C, r: 0.7, a0: phiC, a1: phiC + Math.atan2(vb[1], vb[0]), role: 'hint', wedge: true }, note(addP(C, [0, -1.25]), 'angle from x_C', 14)],
      [fr(pose(0, W0[0], W0[1]), 'hint', undefined, 0.9, true), fr(pose(phiB, B[0], B[1]), 'hint', undefined, 0.9, true),
        seg(W0, C, 'hint', true, 1.5), seg(B, C, 'hint', true, 1.5), note([PANEL[0], -2.8], 'same from A, B', 14)],
    ];
  },
  misconceptions: [
    { test: (p, { phiB, vb }) => near(p, addP(PANEL, rotP(phiB, vb))), hint: () => [note([PANEL[0], 2.7], 'no Ad for Vᵇ', 15)] },
    { test: (p, { phiC, vb }) => near(p, addP(PANEL, rotP(phiC, vb))), hint: () => [note([PANEL[0], 2.7], 'C’s axes, not A’s', 15)] },
  ],
});

// ═════════════════════════ moving a twist vs. changing frame ═════════════════════════
const HINGES: { R: Mat; name: string }[] = [{ R: rotZ(0), name: 'x' }, { R: rotZ(90 * DEG), name: 'y' }, { R: rotY(-90 * DEG), name: 'z' }];
/** g carries a hinge (frame H, x along the hinge axis): place g H. */
const mtFrame = defineProbe<{ q: V3; h: number; th: number; t: V3 }, Mat>({
  id: 'rigid.moving-a-twist/move-hinge', concept: 'rigid.moving-a-twist', pattern: 'place-frame', prompt: 'g moves the hinge. Place its frame.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q: V3 = [r.int(-1, 1), r.int(-1, 1), 0.5], h = r.int(0, 2), th = r.pick([90, -90, 180]), t: V3 = [r.int(-1, 1), r.int(-1, 1), r.pick([0, 0.5])];
      const nq = add3(mulV(rotZ(th * DEG), q), t);
      if (Math.hypot(q[0], q[1]) >= 1 && Math.hypot(t[0], t[1]) >= 1 && norm(sub3(nq, q)) >= 1 && norm(sub3(nq, add3(q, t))) >= 0.9 && norm(sub3(nq, mulV(rotZ(th * DEG), q))) >= 0.9) return { q, h, th, t };
    }
  },
  scene: ({ q, h, th, t }) => {
    const H = homog(HINGES[h]!.R, q), d = v3(mulV(HINGES[h]!.R, [1, 0, 0])), g = homog(rotZ(th * DEG), t);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'S' },
      { k: 'axis3', point: q, dir: d, length: 2.4, role: 'given' },
      { k: 'frame3', g: H, len: 0.6, role: 'given', label: 'hinge' },
      ...spin3(add3(q, sc3(d, 0.9)), d, 1, 0.3),
      { k: 'frame3', g, len: 0.6, role: 'fixed', label: 'g' },
      t3([-1.6, -1.6, 2.0], `g: Rz(${th}°), shift ${fmtV(t)}`),
    ], cam(6.2, [0.2, 0, 0.5], -0.85, 0.5));
  },
  widget: ({ q, h }) => ({ k: 'frame3', start: homog(HINGES[h]!.R, q) }),
  truth: ({ q, h, th, t }) => mul(homog(rotZ(th * DEG), t), homog(HINGES[h]!.R, q)).map((r) => r.map(cl)),
  reveal: ({ q, h, th, t }) => {
    const G = mul(homog(rotZ(th * DEG), t), homog(HINGES[h]!.R, q));
    return [{ k: 'frame3', g: G, len: 0.8, role: 'truth', label: 'moved' } as El3, { k: 'axis3', point: v3(transOf(G)), dir: v3(mulV(rotOf(G), [1, 0, 0])), length: 2.4, role: 'truth' } as El3];
  },
  hints: ({ q, h, th, t }) => {
    const unturned = add3(t, q), d = mulV(HINGES[h]!.R, [1, 0, 0]);
    return [
      [ring3(q, 0.25), ring3(t, 0.25)],
      [note3([-1.6, -1.6, 1.5], 'q rides from S to g')],
      [arr3(t, unturned, 'hint', 'unturned', 2), { k: 'point3', at: unturned, role: 'hint', size: 0.06 }],
      [note3([-1.6, -1.6, 1.0], `axis ${HINGES[h]!.name} → ${fmtV(cl3(mulV(rotZ(th * DEG), d)))}`)],
    ];
  },
  misconceptions: [
    { test: (p, { q, t }) => near(transOf(p), add3(q, t), 0.3), hint: () => [note3([-1.6, -1.6, 0.5], 'g turns it too')] },
    { test: (p, { q, th }) => near(transOf(p), mulV(rotZ(th * DEG), q), 0.3), hint: () => [note3([-1.6, -1.6, 0.5], 'then shift by g')] },
  ],
});

/** Which numbers are Ad_g ξ for a hinge at q? */
const mtCoords = defineProbe<{ q: V2; g: Pose2; w: number; ord: number[] }, number>({
  id: 'rigid.moving-a-twist/new-coords', concept: 'rigid.moving-a-twist', pattern: 'pick-picture', prompt: 'Which numbers are the moved twist?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-2, 2), r.int(-2, 2)], g = pose(r.pick([90, -90, 180]) * DEG, r.int(-3, 3), r.int(-2, 2)), w = r.sign();
      const vs = mtKinds(q, g, w);
      if (lenP(q) >= 1 && Math.hypot(g.x, g.y) >= 1.5 && inView([g.x, g.y]) && vs.every((a, i) => vs.every((b, j) => i >= j || !near(a, b, 0.5)))) return { q, g, w, ord: order(r, 4) };
    }
  },
  scene: ({ q, g, w }) => grid2(
    fr(pose(0, 0, 0), 'fixed', 'S', 0.8), fr(g, 'given', 'g', 0.8), arr([0, 0], mulP([g.x, g.y], 0.85), 'fixed', undefined, 1.5),
    ...axisDot(q, 'given', 'q'), ...spin2(q, w, 0.5, 'given'),
    txt([-5.2, 3.0], `ξ: v = ${fmtV([...mtKinds(q, g, w)[1]!, 0])}`, 'given', 15), txt([-5.2, 2.4], `ω = (0, 0, ${n(w)})`, 'given', 15),
  ),
  widget: ({ q, g, w, ord }) => ({ k: 'choice', options: ord.map((k) => card(`v = ${fmtV([...mtKinds(q, g, w)[k]!, 0])}`, `ω = (0, 0, ${n(w)})`)) }),
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ q, g }) => [...axisDot(clP(applyP(g, q)), 'truth', 'g q'), truthText([5.2, -3.0], 'Ad_g ξ', 22)],
  hints: ({ q, g }) => [
    [ring(q, 0.45), ring([g.x, g.y], 0.45)],
    [note([-5.2, 1.6], 'q rides to g q', 15)],
    [arr([g.x, g.y], addP([g.x, g.y], q), 'hint', 'unturned', 2)],
    [note([-5.2, 0.9], 'v′ = −ω × q′', 16)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1, hint: () => [note([-5.2, 0.1], 'the axis moved', 15)] },
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note([-5.2, 0.1], 'that undoes g', 15)] },
    { test: (p, { ord }) => ord[p] === 3, hint: () => [note([-5.2, 0.1], 'shift counts too', 15)] },
  ],
});
/** v-parts of [Ad_g ξ, ξ, Ad_(g⁻¹) ξ, (Rv, Rω)] for a hinge at q. */
function mtKinds(q: V2, g: Pose2, w: number): V2[] {
  const v = clP(mulP(wx(w, q), -1)), G = g3(g);
  return [adP(G, v, w).v, v, adP(invSE3(G), v, w).v, clP(rotP(g.t, v))];
}

/** Move a screw rigidly: pitch stays, axis rides along. */
const MT_KINDS = ['pitch same, axis moves', 'pitch changes, axis moves', 'pitch same, axis same', 'pitch changes, axis same'];
const mtPitch = defineProbe<{ h: number; ord: number[] }, number>({
  id: 'rigid.moving-a-twist/pitch-kept', concept: 'rigid.moving-a-twist', pattern: 'pick-picture', prompt: 'g moves this screw. What happens?', difficulty: 2,
  generate: (r) => ({ h: r.pick([0.15, 0.25]), ord: order(r, 4) }),
  scene: ({ h }) => {
    const q: V3 = [-0.6, -0.6, 0], helix = Array.from({ length: 73 }, (_, k): V3 => { const a = (k / 72) * (2.2 / h); return cl3([q[0] + 0.35 * Math.cos(a), q[1] + 0.35 * Math.sin(a), h * a]); });
    const g = homog(rotZ(90 * DEG), [1.4, 0.6, 0]);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.6, role: 'fixed', label: 'S' },
      { k: 'axis3', point: q, dir: [0, 0, 1], length: 3.2, role: 'given' },
      { k: 'path3', pts: helix, role: 'given' },
      t3(add3(q, [0, 0, 2.7]), `pitch ${n(h)}`),
      { k: 'frame3', g, len: 0.6, role: 'fixed', label: 'g' },
      arr3([0, 0, 0.05], [1.3, 0.55, 0.05], 'fixed', undefined, 2),
    ], cam(6.5, [0.3, 0, 0.8], -0.85, 0.4));
  },
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => { const [a, b] = MT_KINDS[k]!.split(', '); return card(a!, b!); }) }),
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ h }) => [t3([1.4, 0.6, 2.2], `axis rides, still ${n(h)}`, 'truth')],
  hints: () => [
    [ring3([-0.6, -0.6, 1.1], 0.6)],
    [note3([1.8, -1.4, 2.4], 'g is rigid')],
    [note3([1.8, -1.4, 1.9], 'slide per turn')],
    [note3([1.8, -1.4, 1.4], 'axis rides with g')],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1 || ord[p] === 3, hint: () => [note3([1.8, -1.4, 0.9], 'moving keeps spacing')] },
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note3([1.8, -1.4, 0.9], 'axis rides along')] },
  ],
});

/** Same axis, read from B: v_b = −ω × (g_ab⁻¹ q). */
const tcfVec = defineProbe<{ q: V2; p: V2; phi: number; w: number }, V2>({
  id: 'rigid.twist-change-frame/v-in-b', concept: 'rigid.twist-change-frame', pattern: 'place-vector', prompt: 'Draw this twist’s v in B’s axes.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-2, 2), r.int(-2, 2)], p: V2 = [r.int(-2, 2), r.int(-2, 2)], phi = r.pick([90, -90, 180]) * DEG, w = r.sign();
      const G = g3(pose(phi, p[0], p[1])), v = clP(mulP(wx(w, q), -1)), vb = adP(invSE3(G), v, w).v;
      if (lenP(p) >= 1 && lenP(subP(q, p)) >= 1 && lenP(vb) >= 0.8 && lenP(vb) <= 2.6 && !near(vb, mulP(wx(w, subP(q, p)), -1), 0.6) && !near(vb, v, 0.6) && !near(vb, adP(G, v, w).v, 0.6)) return { q, p, phi, w };
    }
  },
  scene: ({ q, p, phi, w }) => grid2(
    fr(pose(0, W0[0], W0[1]), 'fixed', 'A', 0.7), ...axisDot(wpt(q), 'given', 'axis'), ...spin2(wpt(q), w, 0.5, 'given'),
    fr(pose(phi, wpt(p)[0], wpt(p)[1]), 'given', 'B', 0.8),
    txt([-4.2, 3.0], `ξ_a: hinge, ω = ${n(w)}`, 'given', 15),
    ...panel(PANEL, 'B’s own axes', DIV),
  ),
  widget: () => ({ k: 'vector', from: PANEL, snap: 0.5 }),
  truth: ({ q, p, phi, w }) => clP(addP(PANEL, adP(invSE3(g3(pose(phi, p[0], p[1]))), clP(mulP(wx(w, q), -1)), w).v)),
  tolerance: 0.2,
  reveal: ({ q, p, phi, w }) => [truthArrow(PANEL, addP(PANEL, adP(invSE3(g3(pose(phi, p[0], p[1]))), clP(mulP(wx(w, q), -1)), w).v), 'v_b')],
  hints: ({ q, p, phi }) => [
    [ring(wpt(q), 0.45), ring(wpt(p), 0.45)],
    [arr(wpt(p), wpt(q), 'hint', 'B to axis', 2.5)],
    [note([PANEL[0], -2.4], 'v_b = −ω × q_b', 15)],
    [...axisDot(clP(addP(PANEL, invApplyP(pose(phi, p[0], p[1]), q))), 'hint', 'q_b')],
  ],
  misconceptions: [
    { test: (v, { q, p, w }) => near(v, addP(PANEL, mulP(wx(w, subP(q, p)), -1))), hint: () => [note([-4.2, 2.3], 'turn into B’s axes', 15)] },
    { test: (v, { q, w }) => near(v, addP(PANEL, mulP(wx(w, q), -1))), hint: () => [note([-4.2, 2.3], 'measure from B', 15)] },
    { test: (v, { q, p, phi, w }) => near(v, addP(PANEL, adP(g3(pose(phi, p[0], p[1])), clP(mulP(wx(w, q), -1)), w).v)), hint: () => [note([-4.2, 2.3], 'that moves it', 15)] },
  ],
});

/** Moved vs re-described: where is the axis afterwards? */
const tcfPick = defineProbe<{ q: V2; g: Pose2; moved: boolean; ord: number[] }, number>({
  id: 'rigid.twist-change-frame/moved-or-renamed', concept: 'rigid.twist-change-frame', pattern: 'pick-picture', prompt: 'Where is the axis afterwards?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const q: V2 = [r.int(-1, 1), r.int(-1, 1)], g = pose(r.pick([90, -90, 180]) * DEG, r.int(-2, 2), r.int(-1, 1));
      const ps = tcfKinds(q, g);
      if (lenP(q) >= 1 && Math.hypot(g.x, g.y) >= 2 && ps.every((a) => Math.abs(a[0]) <= 3.0 && Math.abs(a[1]) <= 1.5) && ps.every((a, i) => ps.every((b, j) => i >= j || !near(a, b, 0.8)))) return { q, g, moved: r() < 0.5, ord: order(r, 4) };
    }
  },
  scene: ({ q, g, moved }) => grid2(
    fr(pose(0, 0, 0), 'fixed', 'A', 0.7), fr(g, 'given', 'B', 0.7), ...axisDot(q, 'given', 'axis'), ...spin2(q, 1, 0.5, 'given'),
    txt([-4.6, 3.0], moved ? 'moved by g_ab' : 're-described in B', 'given', 22),
  ),
  widget: ({ q, g, ord }) => ({
    k: 'choice', options: ord.map((k) => scene2([-3.6, -1.95, 3.6, 1.95], fr(pose(0, 0, 0), 'fixed', 'A', 0.6), fr(g, 'fixed', 'B', 0.6), ...axisDot(tcfKinds(q, g)[k]!, 'given'))),
  }),
  truth: ({ moved, ord }) => ord.indexOf(moved ? 1 : 0),
  reveal: ({ q, g, moved }) => [...axisDot(moved ? clP(applyP(g, q)) : q, 'truth', moved ? 'g q' : 'same place')],
  hints: ({ q, g, moved }) => [
    [ring(q, 0.45)],
    [note([-4.6, 2.2], moved ? 'screw rides along' : 'same screw, renamed', 15)],
    [note([-4.6, 1.5], moved ? 'q rides with B' : 'only numbers change', 15)],
    moved ? [arr([g.x, g.y], addP([g.x, g.y], q), 'hint', 'unturned', 2)] : [note([-4.6, 0.8], 'Ad_(g_ab⁻¹): numbers', 15)],
  ],
  misconceptions: [
    { test: (p, { moved, ord }) => ord[p] === (moved ? 0 : 1), hint: () => [note([-4.6, 0.0], 'moved ≠ re-described', 15)] },
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note([-4.6, 0.0], 'that is g⁻¹', 15)] },
  ],
});
/** Axis places: [same, g q, g⁻¹ q, q + shift]. */
function tcfKinds(q: V2, g: Pose2): V2[] { return [q, clP(applyP(g, q)), clP(invApplyP(g, q)), clP(addP(q, [g.x, g.y]))]; }

/** ξ̂_b = g_ab⁻¹ ξ̂_a g_ab (re-describe) vs ξ̂′ = g_ab ξ̂_a g_ab⁻¹ (move). */
const TCF_TILES = ['g_ab⁻¹', 'ξ̂_a', 'g_ab'];
const tcfOrder = defineProbe<{ moved: boolean; shown: number[] }, number[]>({
  id: 'rigid.twist-change-frame/order-tiles', concept: 'rigid.twist-change-frame', pattern: 'order-steps', prompt: 'Order the tiles, left to right.', difficulty: 3,
  generate: (r) => { const moved = r() < 0.5, seq = moved ? '2,1,0' : '0,1,2'; let shown: number[]; do shown = scramble(r, 3); while (shown.join() === seq); return { moved, shown }; },
  scene: ({ moved }) => grid2(
    fr(pose(0, -5.2, -2.4), 'fixed', 'A', 0.8), fr(pose(0.7, -1.6, -1.6), 'given', 'B', 0.8), ...axisDot([-3.6, -0.6], 'given', 'axis'),
    txt([0.8, 2.6], moved ? 'moved: ξ̂′ = ? ? ?' : 'in B: ξ̂_b = ? ? ?', 'given', 28),
  ),
  widget: ({ shown }) => ({ k: 'order', tiles: shown.map((k) => TCF_TILES[k]!) }),
  truth: ({ moved, shown }) => (moved ? [2, 1, 0] : [0, 1, 2]).map((k) => shown.indexOf(k)),
  reveal: ({ moved }) => [truthText([0.8, 1.5], moved ? '= g_ab ξ̂_a g_ab⁻¹' : '= g_ab⁻¹ ξ̂_a g_ab', 24)],
  hints: ({ moved }) => [
    [box([0.8, 2.6], 7.4, 1.0)],
    [note([4.6, 0.4], moved ? 'axis rides to B' : 'same axis, B’s view', 15)],
    [note([4.6, -0.3], moved ? 'ξ′ = Ad_(g_ab) ξ_a' : 'ξ_b = Ad_(g_ab⁻¹) ξ_a', 15)],
    [note([4.6, -1.0], 'Ad_g ξ ↔ g ξ̂ g⁻¹', 15)],
  ],
  misconceptions: [{ test: (p, { moved, shown }) => p.map((j) => shown[j]).join() === (moved ? '0,1,2' : '2,1,0'), hint: ({ moved }) => [note([4.6, -1.9], moved ? 'that re-describes it' : 'that moves it', 15)] }],
});

// ═════════════════════════ two-link arm ═════════════════════════
const TL1 = 2, TL2 = 1.6;
type TLArm = { j1: V2; th1: number; th2: number };
/** Rotation about joint 1 by θ1 (a 4×4). */
const tlG1 = (a: TLArm) => homog(rotZ(a.th1), sub3([a.j1[0], a.j1[1], 0], mulV(rotZ(a.th1), [a.j1[0], a.j1[1], 0])));
const tlHome = (a: TLArm): [V2, V2] => [addP(a.j1, [TL1, 0]), addP(a.j1, [TL1 + TL2, 0])];
const tlElbow = (a: TLArm): V2 => { const e = applySE3(tlG1(a), [tlHome(a)[0][0], tlHome(a)[0][1], 0]); return clP([e[0], e[1]]); };
const tlTip = (a: TLArm): V2 => clP(addP(tlElbow(a), mulP(dirP(a.th1 + a.th2), TL2)));
/** v-part of ξ1 θ̇1 and of ξ2′ θ̇2 = Ad_(g1) ξ2 θ̇2 (home axis carried by joint 1). */
const tlV1 = (a: TLArm, w1: number) => clP(mulP(wx(w1, a.j1), -1));
const tlV2 = (a: TLArm, w2: number) => adP(tlG1(a), clP(mulP(wx(w2, tlHome(a)[0]), -1)), w2).v;
const tlFits = (a: TLArm) => [a.j1, tlElbow(a), tlTip(a), ...tlHome(a)].every((p) => p[0] >= -4.2 && p[0] <= 3.4 && Math.abs(p[1]) <= 2.7);
function tlArmEls(a: TLArm, w1: number | null, w2: number | null, lab1?: string, lab2?: string): El2[] {
  const [eh, th] = tlHome(a), e = tlElbow(a), t = tlTip(a);
  return [
    seg(a.j1, eh, 'fixed', true, 1.5), seg(eh, th, 'fixed', true, 1.5), txt(addP(th, [0.55, 0]), 'home', 'fixed', 13),
    ...chain2(a.j1, e, t, w1, w2, lab1, lab2), fr(pose(a.th1 + a.th2, t[0], t[1]), 'given', 'T', 0.55),
    fr(pose(0, 0, 0), 'fixed', 'S', 0.7),
  ];
}
function genTL(r: Rng, ths: number[], ok: (a: TLArm) => boolean): TLArm {
  for (;;) {
    const a = { j1: [r.int(-3, -1), r.int(-2, 1)] as V2, th1: r.pick(ths) * DEG, th2: r.pick([45, 90, -45, -90]) * DEG };
    if (lenP(a.j1) >= 1 && lenP(tlElbow(a)) >= 1 && tlFits(a) && ok(a)) return a;
  }
}

/** One joint moves at ±1: Vˢ = ξ_k θ̇_k with joint 2’s axis where the elbow is now. */
const tlvOne = defineProbe<TLArm & { k: number; w: number }, V2>({
  id: 'rigid.two-link-velocity/one-joint', concept: 'rigid.two-link-velocity', pattern: 'place-vector', prompt: 'Draw vˢ of the tip frame.', difficulty: 3,
  generate: (r) => {
    const k = r.pick([1, 2, 2]), w = r.sign();
    const a = genTL(r, [90, -90, 180], (a) => {
      const v = k === 1 ? tlV1(a, w) : tlV2(a, w), jk = k === 1 ? a.j1 : tlElbow(a), tipV = wx(w, subP(tlTip(a), jk));
      return lenP(v) >= 0.8 && lenP(v) <= 3.3 && !near(v, tipV, 0.7) && (k === 1 || !near(v, mulP(wx(w, tlHome(a)[0]), -1), 0.7));
    });
    return { ...a, k, w };
  },
  scene: (a) => grid2(...tlArmEls(a, a.k === 1 ? a.w : null, a.k === 2 ? a.w : null, `θ̇1 = ${n(a.w)}`, `θ̇2 = ${n(a.w)}`),
    txt([5.3, 3.0], a.k === 1 ? 'θ̇2 = 0' : 'θ̇1 = 0', 'given', 17)),
  widget: () => ({ k: 'vector', from: [0, 0], snap: 0.5 }),
  truth: (a) => (a.k === 1 ? tlV1(a, a.w) : tlV2(a, a.w)),
  tolerance: 0.2,
  reveal: (a) => [truthArrow([0, 0], a.k === 1 ? tlV1(a, a.w) : tlV2(a, a.w), 'vˢ')],
  hints: (a) => {
    const jk = a.k === 1 ? a.j1 : tlElbow(a), v = a.k === 1 ? tlV1(a, a.w) : tlV2(a, a.w);
    return [
      [ring(jk, 0.7), ring([0, 0], 0.4)],
      [note([5.3, 2.3], 'body point at S', 14), nudge([0, 0], mulP(unitP(v), 0.9))],
      [seg(jk, [0, 0], 'hint', true), note([5.3, 1.6], 'axis: elbow now', 14)],
      [note([5.3, 0.9], `|vˢ| = ${n(lenP(jk), 2)} · |θ̇|`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, a) => near(p, wx(a.w, subP(tlTip(a), a.k === 1 ? a.j1 : tlElbow(a)))), hint: () => [note([5.3, 0.1], 'not tip velocity', 15)] },
    { test: (p, a) => a.k === 2 && near(p, mulP(wx(a.w, tlHome(a)[0]), -1)), hint: () => [note([5.3, 0.1], 'elbow moved: Ad_g1', 15)] },
    { test: (p, a) => near(p, mulP(a.k === 1 ? tlV1(a, a.w) : tlV2(a, a.w), -1)), hint: () => [note([5.3, 0.1], 'check the sign', 15)] },
  ],
});

/** Joint 1 turns by θ1: the second axis rides to g1 · q2. */
const tlvAxis = defineProbe<{ j1: V2; th1: number }, V2>({
  id: 'rigid.two-link-velocity/carry-axis', concept: 'rigid.two-link-velocity', pattern: 'place-point', prompt: 'Joint 1 turns. Where is axis 2?', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const j1: V2 = [r.int(-2, 1), r.int(-1, 0)], th1 = r.pick([90, -90, 180, 45, -45, 135]) * DEG, a = { j1, th1, th2: 0 };
      const e = tlElbow(a), wrong = clP(addP(j1, rotP(-th1, [TL1, 0]))), aboutS = rotP(th1, tlHome(a)[0]);
      if (lenP(j1) >= 1 && inView(e) && !near(e, wrong, 0.7) && !near(e, aboutS, 0.7)) return { j1, th1 };
    }
  },
  scene: ({ j1, th1 }) => {
    const [eh, th] = tlHome({ j1, th1, th2: 0 }), s = Math.sign(th1), end = addP(j1, mulP(dirP(th1), 0.75));
    return grid2(
      fr(pose(0, 0, 0), 'fixed', 'S', 0.7),
      { k: 'arm', pts: [j1, eh, th], role: 'given', width: 9 }, ...axisDot(j1, 'given', 'axis 1'), ...axisDot(eh, 'given', 'axis 2'),
      { k: 'arc', c: j1, r: 0.75, a0: 0, a1: th1 - s * 0.15, role: 'given' }, arr(addP(j1, mulP(dirP(th1 - s * 0.45), 0.75)), end, 'given', undefined, 2.5),
      txt([-5.2, 3.0], `θ1: ${n(Math.round(th1 / DEG))}°`, 'given', 20),
    );
  },
  widget: () => ({ k: 'point', start: [5.5, -2.8], snap: 0.1 }),
  truth: (a) => tlElbow({ ...a, th2: 0 }),
  tolerance: 0.25,
  reveal: (a) => [...axisDot(tlElbow({ ...a, th2: 0 }), 'truth', 'axis 2′'), seg(a.j1, tlElbow({ ...a, th2: 0 }), 'truth', false, 3)],
  hints: ({ j1, th1 }) => {
    const eh = tlHome({ j1, th1, th2: 0 })[0];
    return [
      [ring(eh, 0.45), ring(j1, 0.45)],
      [nudge(eh, addP(eh, [0, Math.sign(th1) * 0.9])), note([-5.2, 2.3], 'rides on link 1', 15)],
      [{ k: 'circle', c: j1, r: TL1, role: 'hint', dash: true }],
      [note([-5.2, 1.6], `turn ${n(Math.round(th1 / DEG))}° about axis 1`, 15)],
    ];
  },
  misconceptions: [
    { test: (p, { j1, th1 }) => near(p, addP(j1, rotP(-th1, [TL1, 0])), 0.3), hint: () => [note([-5.2, 0.8], 'check turn sense', 15)] },
    { test: (p, { j1, th1 }) => near(p, rotP(th1, tlHome({ j1, th1, th2: 0 })[0]), 0.3), hint: () => [note([-5.2, 0.8], 'about axis 1, not S', 15)] },
  ],
});

/** Both joints move: pick Vˢ = ξ1 θ̇1 + ξ2′ θ̇2. */
const tlvBoth = defineProbe<TLArm & { w1: number; w2: number; ord: number[] }, number>({
  id: 'rigid.two-link-velocity/both-joints', concept: 'rigid.two-link-velocity', pattern: 'pick-picture', prompt: 'Both joints move: which Vˢ?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const w1 = r.pick([1, -1, 2, -2]), w2 = r.pick([1, -1]);
      if (w1 + w2 === 0) continue;
      const a = genTL(r, [90, -90, 180], (a) => Math.abs(Math.abs(a.th2) - PI / 2) < 1e-9 && lenP(tlV1(a, w1)) <= 3.3), ks = tlKinds(a, w1, w2);
      if (ks.every((x, i) => ks.every((y, j) => i >= j || !near(x.v, y.v, 0.4) || x.w !== y.w))) return { ...a, w1, w2, ord: order(r, 4) };
    }
  },
  scene: (a) => grid2(...tlArmEls(a, a.w1, a.w2, `θ̇1 = ${n(a.w1)}`, `θ̇2 = ${n(a.w2)}`), txt([5.3, 3.0], 'Vˢ = (v, ω)', 'given', 18)),
  widget: (a) => ({ k: 'choice', options: a.ord.map((k) => { const x = tlKinds(a, a.w1, a.w2)[k]!; return card(`v = ${fmtV([...x.v, 0])}`, `ω = (0, 0, ${n(x.w)})`); }) }),
  truth: (a) => a.ord.indexOf(0),
  reveal: (a) => {
    const v1 = tlV1(a, a.w1), v = tlKinds(a, a.w1, a.w2)[0]!.v;
    return [arr([0, 0], v1, 'truth', 'joint 1', 1.5), arr(v1, v, 'truth', 'joint 2', 1.5), truthArrow([0, 0], v, 'vˢ'), truthText([5.3, -2.6], `ω = ${n(a.w1)} + ${n(a.w2)}`, 16)];
  },
  hints: (a) => [
    [ring(a.j1, 0.7), ring(tlElbow(a), 0.7)],
    [note([5.3, 2.2], 'each joint: ξ θ̇', 15)],
    [note([5.3, 1.5], 'ξ2′ uses elbow now', 15), seg(tlElbow(a), [0, 0], 'hint', true)],
    [arr([0, 0], tlV1(a, a.w1), 'hint', 'joint 1', 2.5), arr(tlV1(a, a.w1), clP(addP(tlV1(a, a.w1), tlV2(a, a.w2))), 'hint', 'joint 2', 2.5), note([5.3, 0.8], 'add them', 15)],
  ],
  misconceptions: [
    { test: (p, a) => a.ord[p] === 1, hint: () => [note([5.3, 0.0], 'use elbow now', 15)] },
    { test: (p, a) => a.ord[p] === 2, hint: () => [note([5.3, 0.0], 'add both spins', 15)] },
    { test: (p, a) => a.ord[p] === 3, hint: () => [note([5.3, 0.0], 'check joint 2 sign', 15)] },
  ],
});
/** [right, home axis 2, ω from joint 1 only, joint 2 with the wrong sign]. */
function tlKinds(a: TLArm, w1: number, w2: number): { v: V2; w: number }[] {
  const v1 = tlV1(a, w1), right = clP(addP(v1, tlV2(a, w2))), home = clP(addP(v1, mulP(wx(w2, tlHome(a)[0]), -1)));
  return [{ v: right, w: w1 + w2 }, { v: home, w: w1 + w2 }, { v: right, w: w1 }, { v: clP(subP(v1, tlV2(a, w2))), w: w1 + w2 }];
}

// ═════════════════════════ velocity identities ═════════════════════════
/** Vˢ_ba drawn at B: draw Vᵇ_ab in B’s axes (= −Vˢ_ba). */
const viDraw = defineProbe<{ phi: number; ga: Pose2; v: V2; w: number }, V2>({
  id: 'rigid.velocity-identities/vb-ab', concept: 'rigid.velocity-identities', pattern: 'place-vector', prompt: 'Draw vᵇ_ab in B’s own axes.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const phi = r.pick([90, -90, 45, 135, -45]) * DEG, ga = pose(r.pick([0, 90, -90]) * DEG, r.int(-1, 1), r.pick([-2, 2])), v: V2 = [r.int(-2, 2), r.int(-2, 2)], w = r.sign();
      const Bw = W0, Aw = addP(Bw, rotP(phi, [ga.x, ga.y]));
      if (lenP(v) >= 1 && lenP(v) <= 2.5 && Aw[0] <= 0.5 && Aw[0] >= -6.2 && Math.abs(Aw[1]) <= 3 && !near(rotP(phi, v), v, 0.7) && !near(rotP(phi, v), mulP(v, -1), 0.7)) return { phi, ga, v, w };
    }
  },
  scene: ({ phi, ga, v, w }) => {
    const A = addP(W0, rotP(phi, [ga.x, ga.y]));
    return grid2(
      fr(pose(phi, W0[0], W0[1]), 'given', 'B', 0.8), fr(pose(phi + ga.t, A[0], A[1]), 'given', 'A', 0.8),
      arr(W0, addP(W0, rotP(phi, v)), 'given', 'vˢ_ba', 3), ...spin2(W0, w, 0.5, 'given'),
      txt([-4.2, 3.0], `ωˢ_ba = (0, 0, ${n(w)})`, 'given', 15),
      ...panel(PANEL, 'B’s own axes', DIV),
    );
  },
  widget: () => ({ k: 'vector', from: PANEL, snap: 0.5 }),
  truth: ({ ga, v, w }) => {
    const gab = invSE3(g3(ga)), vsab = adP(gab, mulP(v, -1), -w);
    return clP(addP(PANEL, adP(invSE3(gab), vsab.v, vsab.w).v));
  },
  tolerance: 0.2,
  reveal: ({ phi, v }) => [truthArrow(PANEL, addP(PANEL, mulP(v, -1)), 'vᵇ_ab'), truthArrow(W0, addP(W0, rotP(phi, mulP(v, -1))), '−vˢ_ba')],
  hints: ({ phi, v }) => {
    const cx = addP(W0, rotP(phi, [v[0], 0])), tip = addP(W0, rotP(phi, v));
    return [
      [ring(W0, 0.5)],
      [note([-4.2, 2.3], 'roles swap', 16)],
      [v[0] !== 0 && { ...seg(W0, cx, 'hint', true, 2.5), label: `x_B: ${n(v[0])}` }, v[1] !== 0 && { ...seg(cx, tip, 'hint', true, 2.5), label: `y_B: ${n(v[1])}` },
        note([PANEL[0], -2.6], 'read in B’s axes', 15)].filter((e): e is El2 => !!e),
      [{ ...arr(PANEL, addP(PANEL, v), 'hint', 'vˢ_ba', 2), dash: true }, note([PANEL[0], -3.2], 'swap: flip', 15)],
    ];
  },
  misconceptions: [
    { test: (p, { v }) => near(p, addP(PANEL, v)), hint: () => [note([PANEL[0], 2.6], 'swap flips sign', 15)] },
    { test: (p, { phi, v }) => near(p, addP(PANEL, rotP(phi, mulP(v, -1)))), hint: () => [note([PANEL[0], 2.6], 'use B’s own axes', 15)] },
    { test: (p, { phi, v }) => near(p, addP(PANEL, rotP(phi, v))), hint: () => [note([PANEL[0], 2.6], 'flip, in B’s axes', 15)] },
  ],
});

/** Pick the identity that ties the two frames’ velocities together. */
const VI_KINDS = ['Vᵇ_ab = −Vˢ_ba', 'Vᵇ_ab = Vˢ_ba', 'Vᵇ_ab = −Vᵇ_ba', 'Vᵇ_ab = Ad Vˢ_ba'];
const viPick = defineProbe<{ ord: number[]; ta: number; tb: number }, number>({
  id: 'rigid.velocity-identities/pick-sign', concept: 'rigid.velocity-identities', pattern: 'pick-picture', prompt: 'Which identity ties these together?', difficulty: 2,
  generate: (r) => ({ ord: order(r, 4), ta: r.pick([0, 30, -30]) * DEG, tb: r.pick([60, 90, 120]) * DEG }),
  scene: ({ ta, tb }) => grid2(
    fr(pose(ta, -3.5, -1.2), 'given', 'A', 1.0), ...spin2([-3.5, -1.2], 1, 0.55, 'given'),
    fr(pose(tb, 2.5, -0.6), 'given', 'B', 1.0), ...spin2([2.5, -0.6], -1, 0.55, 'given'),
    arr([-2.8, -0.9], [1.8, -0.4], 'fixed', 'B seen from A', 1.5), arr([1.8, -1.0], [-2.8, -1.5], 'fixed', 'A seen from B', 1.5),
    txt([0, 2.8], 'Vᵇ_ab ↔ Vˢ_ba', 'given', 26),
  ),
  widget: ({ ord }) => ({ k: 'choice', options: ord.map((k) => card(VI_KINDS[k]!)) }),
  truth: ({ ord }) => ord.indexOf(0),
  reveal: () => [truthText([0, -3.0], 'Vᵇ_ab = −Vˢ_ba', 24)],
  hints: () => [
    [box([0, 2.8], 5.4, 0.9)],
    [note([-4.6, 1.9], 'Vᵇ_ab: B’s axes', 15)],
    [note([-4.6, 1.2], 'Vˢ_ba: B’s axes', 15)],
    [note([4.6, 1.9], 'g_ba g_ab = I', 15)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1, hint: () => [note([4.6, 1.1], 'swap flips sign', 15)] },
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note([4.6, 1.1], 'Vᵇ_ba is in A', 15)] },
    { test: (p, { ord }) => ord[p] === 3, hint: () => [note([4.6, 1.1], 'already in B', 15)] },
  ],
});

/** Vᵇ_ab = −Ad_(g_ba) Vᵇ_ba: carry A’s body velocity to B, then flip it. */
const viAd = defineProbe<{ p: V2; phi: number; v: V2; w: number }, V2>({
  id: 'rigid.velocity-identities/vb-from-vb', concept: 'rigid.velocity-identities', pattern: 'place-vector', prompt: 'Draw vᵇ_ab in B’s axes.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-2, 2), r.pick([-2, -1, 1, 2])], phi = r.pick([90, -90, 180]) * DEG, v: V2 = [r.int(-2, 2), r.int(-1, 1)], w = r.sign();
      const t = mulP(adP(g3(pose(phi, p[0], p[1])), v, w).v, -1);
      if (lenP(p) >= 1 && lenP(v) >= 1 && lenP(t) >= 0.8 && lenP(t) <= 2.6 && !near(t, mulP(rotP(phi, v), -1), 0.7) && !near(t, mulP(v, -1), 0.7) && inView(wpt(p), addP(wpt(p), rotP(phi, v))) && wpt(p)[0] + Math.abs(rotP(phi, v)[0]) < 1.0) return { p, phi, v, w };
    }
  },
  scene: ({ p, phi, v, w }) => {
    const A = wpt(p);
    return grid2(
      fr(pose(0, W0[0], W0[1]), 'given', 'B', 0.8), fr(pose(phi, A[0], A[1]), 'given', 'A', 0.8),
      arr(A, addP(A, rotP(phi, v)), 'given', 'vᵇ_ba', 3), ...spin2(A, w, 0.5, 'given'),
      txt([-4.2, 3.0], `vᵇ_ba = (${n(v[0])}, ${n(v[1])}, 0)`, 'given', 15), txt([-4.2, 2.4], `ωᵇ_ba = (0, 0, ${n(w)})`, 'given', 15),
      ...panel(PANEL, 'B’s own axes', DIV),
    );
  },
  widget: () => ({ k: 'vector', from: PANEL, snap: 0.5 }),
  truth: ({ p, phi, v, w }) => clP(addP(PANEL, mulP(adP(g3(pose(phi, p[0], p[1])), v, w).v, -1))),
  tolerance: 0.2,
  reveal: ({ p, phi, v, w }) => [truthArrow(PANEL, addP(PANEL, mulP(adP(g3(pose(phi, p[0], p[1])), v, w).v, -1)), 'vᵇ_ab')],
  hints: ({ p, phi, v, w }) => [
    [ring(W0, 0.45), ring(wpt(p), 0.45)],
    [arr(W0, addP(W0, rotP(phi, v)), 'hint', 'R vᵇ_ba', 2.5)],
    [arr(W0, addP(W0, wx(-w, p)), 'hint', 'p × Rω', 2.5)],
    [note([PANEL[0], -2.8], 'Ad first, then −', 15)],
  ],
  misconceptions: [
    { test: (q, { p, phi, v, w }) => near(q, addP(PANEL, adP(g3(pose(phi, p[0], p[1])), v, w).v)), hint: () => [note([PANEL[0], 2.6], 'flip the sign', 15)] },
    { test: (q, { phi, v }) => near(q, addP(PANEL, mulP(rotP(phi, v), -1))), hint: () => [note([PANEL[0], 2.6], 'add the lever p × ω', 15)] },
    { test: (q, { v }) => near(q, addP(PANEL, mulP(v, -1))), hint: () => [note([PANEL[0], 2.6], 'carry it to B', 15)] },
  ],
});

// ═════════════════════════ wrenches ═════════════════════════
const bodyAround = (pts: V2[], pad = 0.6): El2 => {
  const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
  const x0 = Math.min(...xs) - pad, x1 = Math.max(...xs) + pad, y0 = Math.min(...ys) - pad, y1 = Math.max(...ys) + pad;
  return { k: 'body', pose: pose(0, 0, 0), shape: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role: 'fixed' };
};
const crossP = (a: V2, b: V2) => cl(cross([a[0], a[1], 0], [b[0], b[1], 0])[2]!);

/** A push at r: set τ_z = r × f about B’s origin. */
const wrMoment = defineProbe<{ r: V2; f: V2 }, number>({
  id: 'rigid.wrench/moment-z', concept: 'rigid.wrench', pattern: 'set-value', prompt: 'Set the moment τ about B.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-2, 3), r.int(-2, 2)], f: V2 = [r.int(-2, 2), r.int(-2, 2)], t = crossP(p, f);
      if (lenP(p) >= 1 && lenP(f) >= 1 && t !== 0 && inView(addP(p, f)) && Math.abs(Math.abs(t) - lenP(p) * lenP(f)) > 0.6) return { r: p, f };
    }
  },
  scene: ({ r, f }) => grid2(
    bodyAround([[0, 0], r]), fr(pose(0, 0, 0), 'given', 'B', 0.8),
    dot(r, 'given', 'r', 7), arr(r, addP(r, f), 'given', 'f', 3.5),
    txt([-5.3, 3.0], `r = (${n(r[0])}, ${n(r[1])})`, 'given', 16), txt([-5.3, 2.4], `f = (${n(f[0])}, ${n(f[1])})`, 'given', 16),
  ),
  widget: () => ({ k: 'value', min: -8, max: 8, step: 1, start: 0, display: 'slider' }),
  truth: ({ r, f }) => crossP(r, f),
  reveal: ({ r, f }) => [...spin2([0, 0], crossP(r, f), 0.6, 'truth'), truthText([-5.3, -3.0], `τ = ${n(crossP(r, f))}`, 22)],
  hints: ({ r, f }) => [
    [ring(r, 0.4)],
    [seg([0, 0], r, 'hint', true), ...spin2([0, 0], crossP(r, f), 0.6, 'hint')],
    [note([-5.3, 1.7], `|τ| < |r||f| ≈ ${n(lenP(r) * lenP(f), 1)}`, 15)],
    [note([-5.3, 1.0], `r_x f_y = ${n(r[0] * f[1])}`, 15)],
  ],
  misconceptions: [
    { test: (p, { r, f }) => p === -crossP(r, f), hint: () => [note([-5.3, 0.2], 'τ = r × f, not f × r', 15)] },
    { test: (p, { r, f }) => Math.abs(Math.abs(p) - lenP(r) * lenP(f)) < 0.5, hint: () => [note([-5.3, 0.2], 'only f ⟂ r counts', 15)] },
  ],
});

/** Same push written at P: (f, r × f) with r measured from P. */
const wrMove = defineProbe<{ r: V2; f: V2; ord: number[] }, number>({
  id: 'rigid.wrench/same-push', concept: 'rigid.wrench', pattern: 'pick-picture', prompt: 'Same push, written at P: which?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-3, 3), r.int(-2, 2)], f: V2 = [r.int(-2, 2), r.int(-1, 1)];
      if (lenP(p) >= 1.5 && lenP(f) >= 1 && lenP(f) <= 2.3 && crossP(p, f) !== 0 && inView(addP(p, f))) return { r: p, f, ord: order(r, 4) };
    }
  },
  scene: ({ r, f }) => grid2(
    bodyAround([[0, 0], r]), dot([0, 0], 'given', 'P', 7), dot(r, 'given', undefined, 7), arr(r, addP(r, f), 'given', 'push f', 3.5),
  ),
  widget: ({ r, f, ord }) => {
    const t = crossP(r, f), kinds: [V2, number][] = [[f, t], [f, 0], [f, -t], [mulP(f, -1), t]];
    return {
      k: 'choice', options: ord.map((k) => {
        const [ff, tt] = kinds[k]!;
        return scene2([-2.4, -1.5, 2.4, 1.5], dot([0, 0], 'given', 'P', 6), arr([0, 0], mulP(unitP(ff), 1.3), 'given', 'f', 3), ...(tt ? spin2([0, 0], tt, 0.45, 'given') : []), txt([1.5, -1.1], `τ = ${n(tt)}`, 'given', 18));
      }),
    };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ r, f }) => [...spin2([0, 0], crossP(r, f), 0.6, 'truth'), truthText([-5.0, -3.0], `(f, ${n(crossP(r, f))}) at P`, 22)],
  hints: ({ r, f }) => [
    [ring(r, 0.4), ring([0, 0], 0.4)],
    [note([-5.0, 3.0], 'f stays unchanged', 15)],
    [seg([0, 0], r, 'hint', true), note([-5.0, 2.3], 'lever from P', 15)],
    [note([-5.0, 1.6], `τ = r × f, ${crossP(r, f) > 0 ? '⟲' : '⟳'}`, 15)],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1, hint: () => [note([-5.0, 0.8], 'off P: a moment', 15)] },
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note([-5.0, 0.8], 'check turning sense', 15)] },
    { test: (p, { ord }) => ord[p] === 3, hint: () => [note([-5.0, 0.8], 'f keeps direction', 15)] },
  ],
});

/** Read the six numbers (f, τ) of a drawn force and twisting moment. */
const wr6 = defineProbe<{ a1: 'x' | 'y' | 'z'; a2: 'x' | 'y' | 'z'; s1: number; s2: number; m1: number; m2: number; ord: number[] }, number>({
  id: 'rigid.wrench/six-numbers', concept: 'rigid.wrench', pattern: 'pick-picture', prompt: 'Which six numbers are this wrench?', difficulty: 2,
  generate: (r) => {
    const a1 = r.pick(['x', 'y', 'z'] as const), a2 = r.pick((['x', 'y', 'z'] as const).filter((a) => a !== a1));
    return { a1, a2, s1: r.sign(), s2: r.sign(), m1: r.pick([1, 2]), m2: r.pick([1, 2]), ord: order(r, 4) };
  },
  scene: ({ a1, a2, s1, s2, m1, m2 }) => {
    const f = sc3(E[a1], s1 * m1 * 0.8), t = sc3(E[a2], s2 * m2 * 0.8);
    return scene3([
      { k: 'floor', size: 4, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.5, role: 'fixed', label: 'B' },
      arr3([0, 0, 0], f, 'given', `f: ${m1}`, 4),
      arr3([0, 0, 0], t, 'given', `τ: ${m2}`, 4), ...spin3(sc3(t, 0.7), t, 1, 0.28),
      t3([-1.5, -1.5, 1.9], 'F = (f, τ)'),
    ], cam(5.5, [0, 0, 0.3]));
  },
  widget: ({ a1, a2, s1, s2, m1, m2, ord }) => {
    const f = sc3(E[a1], s1 * m1), t = sc3(E[a2], s2 * m2), z: V3 = [0, 0, 0];
    const kinds: [V3, V3][] = [[f, t], [t, f], [f, sc3(t, -1)], [f, z]];
    return { k: 'choice', options: ord.map((k) => card(`f = ${fmtV(kinds[k]![0])}`, `τ = ${fmtV(kinds[k]![1])}`)) };
  },
  truth: ({ ord }) => ord.indexOf(0),
  reveal: ({ a1, a2, s1, s2, m1, m2 }) => [t3([-1.5, -1.5, 1.5], `(${fmtV(sc3(E[a1], s1 * m1))}, ${fmtV(sc3(E[a2], s2 * m2))})`, 'truth')],
  hints: ({ a1, s1 }) => [
    [ring3([0, 0, 0], 0.3)],
    [note3([-1.5, -1.5, 1.5], 'force first, then τ')],
    [nudge3([0.1, 0.1, 0.1], add3([0.1, 0.1, 0.1], sc3(E[a1], s1 * 0.7)), `along ${s1 > 0 ? '+' : '−'}${a1}`)],
    [note3([-1.5, -1.5, 1.1], 'τ: right-hand spin')],
  ],
  misconceptions: [
    { test: (p, { ord }) => ord[p] === 1, hint: () => [note3([-1.5, -1.5, 0.7], 'force comes first')] },
    { test: (p, { ord }) => ord[p] === 2, hint: () => [note3([-1.5, -1.5, 0.7], 'right hand for τ')] },
    { test: (p, { ord }) => ord[p] === 3, hint: () => [note3([-1.5, -1.5, 0.7], 'the twist counts')] },
  ],
});

// ═════════════════════════ power and work ═════════════════════════
/** Power = v·f + ω τ (both in B). */
const wwPower = defineProbe<{ v: V2; w: number; f: V2; t: number }, number>({
  id: 'rigid.wrench-work/power', concept: 'rigid.wrench-work', pattern: 'set-value', prompt: 'Set the power P.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const v: V2 = [r.int(-2, 2), r.int(-2, 2)], f: V2 = [r.int(-2, 2), r.int(-2, 2)], w = r.pick([1, -1, 2, -2]), t = r.pick([1, -1, 2, -2, 3, -3]);
      const vf = v[0] * f[0] + v[1] * f[1], P = vf + w * t;
      if (lenP(v) >= 1 && lenP(f) >= 1 && vf !== 0 && P !== 0 && Math.abs(P) <= 10 && P !== vf - w * t) return { v, w, f, t };
    }
  },
  scene: ({ v, w, f, t }) => grid2(
    seg([0, -3.3], [0, 3.3], 'fixed', true, 1.5),
    txt([-3.5, 3.0], 'motion Vᵇ', 'given', 18), fr(pose(0, -3.5, -0.3), 'given', 'B', 0.7), arr([-3.5, -0.3], addP([-3.5, -0.3], v), 'given', 'v', 3), ...spin2([-3.5, -0.3], w, 0.5, 'given'), txt([-4.35, 0.35], 'ω', 'given', 16),
    txt([-3.5, -2.6], `v = (${n(v[0])}, ${n(v[1])}), ω = ${n(w)}`, 'given', 16),
    txt([3.5, 3.0], 'wrench Fᵇ', 'given', 18), fr(pose(0, 3.5, -0.3), 'given', 'B', 0.7), arr([3.5, -0.3], addP([3.5, -0.3], f), 'given', 'f', 3), ...spin2([3.5, -0.3], t, 0.5, 'given'), txt([2.65, 0.35], 'τ', 'given', 16),
    txt([3.5, -2.6], `f = (${n(f[0])}, ${n(f[1])}), τ = ${n(t)}`, 'given', 16),
  ),
  widget: () => ({ k: 'value', min: -10, max: 10, step: 1, start: 0, display: 'slider' }),
  truth: ({ v, w, f, t }) => cl(dot3([v[0], v[1], w], [f[0], f[1], t])),
  reveal: ({ v, w, f, t }) => [truthText([0, -3.3], `P = ${n(v[0] * f[0] + v[1] * f[1] + w * t)}`, 22)],
  hints: ({ v, f }) => [
    [box([-3.5, -2.6], 4.6, 0.6), box([3.5, -2.6], 4.6, 0.6)],
    [note([0, 2.3], 'pair v with f, ω with τ', 15)],
    [note([0, 1.6], 'P = v·f + ωτ', 16)],
    [note([0, 0.9], `v·f = ${n(v[0] * f[0] + v[1] * f[1])}`, 16)],
  ],
  misconceptions: [
    { test: (p, { v, f }) => p === v[0] * f[0] + v[1] * f[1], hint: () => [note([0, 0.1], 'add ωτ too', 15)] },
    { test: (p, { w, t }) => p === w * t, hint: () => [note([0, 0.1], 'add v·f too', 15)] },
  ],
});

/** Sketch W(t) = ∫P dt from the drawn power curve. */
const WW_T = 4, WW_N = 17, WP0: V2 = [-5.9, 0], WPS = 1.5;
const wwP = (k: number, s: number, t: number) => (k === 0 ? 0.5 * s : k === 1 ? (s * t) / 4 : s * (1 - t / 2));
const wwW = (k: number, s: number, t: number) => (k === 0 ? 0.5 * s * t : k === 1 ? (s * t * t) / 8 : s * (t - (t * t) / 4));
const wwSketch = defineProbe<{ k: number; s: number }, number[]>({
  id: 'rigid.wrench-work/sketch-work', concept: 'rigid.wrench-work', pattern: 'sketch-curve', prompt: 'Sketch the work W(t) done so far.', difficulty: 3,
  generate: (r) => ({ k: r.int(0, 2), s: r.sign() }),
  scene: ({ k, s }) => scene2([-6.6, -3.2, 6, 3.2],
    seg(WP0, addP(WP0, [WW_T + 0.4, 0]), 'fixed', false, 1.5), seg(addP(WP0, [0, -2.6]), addP(WP0, [0, 2.6]), 'fixed', false, 1.5),
    { k: 'param', f: (u) => addP(WP0, [u * WW_T, WPS * wwP(k, s, u * WW_T)]), from: 0, to: 1, role: 'given', width: 3 },
    txt(addP(WP0, [0.45, 2.75]), 'P(t)', 'given', 16), txt(addP(WP0, [WW_T + 0.55, -0.35]), 't', 'given', 15),
    seg(addP(WP0, [-0.1, WPS]), addP(WP0, [0.1, WPS]), 'fixed'), txt(addP(WP0, [-0.35, WPS]), '1', 'fixed', 13),
    seg(addP(WP0, [-0.1, -WPS]), addP(WP0, [0.1, -WPS]), 'fixed'), txt(addP(WP0, [-0.4, -WPS]), '−1', 'fixed', 13),
    txt(addP(WP0, [WW_T, -0.4]), '4', 'fixed', 13),
    seg([0, -2.8], [0, 2.8], 'fixed', false, 1.5), seg([0, 0], [WW_T + 0.4, 0], 'fixed', false, 1.5),
    txt([0.5, 2.9], 'W(t)', 'given', 16), txt([WW_T + 0.55, -0.35], 't', 'given', 15), txt([WW_T, -0.4], '4', 'fixed', 13),
    ...[-2, -1, 1, 2].flatMap((y) => [seg([-0.1, y], [0.1, y], 'fixed'), txt([-0.4, y], n(y), 'fixed', 13)]),
  ),
  widget: () => ({ k: 'sketch', from: 0, to: WW_T, samples: WW_N, yMin: -2.5, yMax: 2.5 }),
  truth: ({ k, s }) => Array.from({ length: WW_N }, (_, i) => cl(wwW(k, s, (WW_T * i) / (WW_N - 1)))),
  reveal: ({ k, s }) => [{ k: 'curve', f: (t) => wwW(k, s, t), from: 0, to: WW_T, role: 'truth', width: 3 }],
  hints: ({ k, s }) => [
    [box(addP(WP0, [WW_T / 2, 0]), WW_T + 0.8, 5.4)],
    [note([5.0, 2.6], 'W rises while P > 0', 14)],
    [mark([0, 0], 'W(0) = 0')],
    [mark([2, cl(wwW(k, s, 2))], `W(2) = ${n(cl(wwW(k, s, 2)))}`)],
  ],
  misconceptions: [
    { test: (p, { k, s }) => rms(p, Array.from({ length: WW_N }, (_, i) => wwP(k, s, (WW_T * i) / (WW_N - 1)))) < 0.3, hint: () => [note([5.0, -1.8], 'W adds up P', 15)] },
    { test: (p, { k, s }) => rms(p, Array.from({ length: WW_N }, (_, i) => -wwW(k, s, (WW_T * i) / (WW_N - 1)))) < 0.3, hint: () => [note([5.0, -1.8], 'check the sign', 15)] },
  ],
});

/** Turn the push at r until it does no work: f ⟂ u = v + ω × r. */
const wwZero = defineProbe<{ r: V2; v: V2; w: number }, number>({
  id: 'rigid.wrench-work/no-work', concept: 'rigid.wrench-work', pattern: 'set-angle', prompt: 'Turn the push until it does no work.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const p: V2 = [r.int(-2, 3), r.int(-2, 2)], v: V2 = [r.int(-2, 2), r.int(-1, 1)], w = r.sign(), u = addP(v, wx(w, p));
      const du = Math.atan2(u[1], u[0]), dv = Math.atan2(v[1], v[0]);
      if (lenP(p) >= 1.5 && lenP(v) >= 1 && lenP(u) >= 1 && Math.min(angleDiff(du, dv), angleDiff(du, dv + PI)) > 25 * DEG) return { r: p, v, w };
    }
  },
  scene: ({ r, v, w }) => grid2(
    bodyAround([[0, 0], r], 0.7), fr(pose(0, 0, 0), 'given', 'B', 0.8),
    arr([0, 0], v, 'given', 'v', 3), ...spin2([0, 0], w, 0.5, 'given'), txt([-0.85, 0.65], 'ω', 'given', 16), dot(r, 'given', 'push here', 7),
    txt([-5.3, 3.0], `v = (${n(v[0])}, ${n(v[1])})`, 'given', 16), txt([-5.3, 2.4], `ω = ${n(w)}`, 'given', 16),
  ),
  widget: ({ r, v, w }) => { const u = addP(v, wx(w, r)); return { k: 'angle', center: r, start: Math.atan2(u[1], u[0]), radius: 1.4 }; },
  truth: ({ r, v, w }) => { const u = addP(v, wx(w, r)); return Math.atan2(u[1], u[0]) + PI / 2; },
  judge: (p, { r, v, w }) => { const u = addP(v, wx(w, r)), t = Math.atan2(u[1], u[0]) + PI / 2, e = Math.min(angleDiff(p, t), angleDiff(p, t + PI)); return { ok: e <= 8 * DEG, err: e }; },
  reveal: ({ r, v, w }) => { const d = unitP(perp(addP(v, wx(w, r)))); return [seg(addP(r, mulP(d, -1.8)), addP(r, mulP(d, 1.8)), 'truth', true, 3), truthText([-5.3, -3.0], 'f ⟂ u', 22)]; },
  hints: ({ r, v, w }) => [
    [ring(r, 0.4)],
    [note([-5.3, 1.7], 'no work: f ⟂ u', 15), note([-5.3, 1.1], 'u: velocity of r', 14)],
    [arr(r, addP(r, v), 'hint', 'v part', 2.5)],
    [arr(r, addP(r, wx(w, r)), 'hint', 'ω × r', 2.5)],
  ],
  misconceptions: [
    { test: (p, { v }) => { const t = Math.atan2(v[1], v[0]) + PI / 2; return Math.min(angleDiff(p, t), angleDiff(p, t + PI)) < 10 * DEG; }, hint: () => [note([-5.3, 0.3], 'r also spins', 15)] },
    { test: (p, { r, v, w }) => { const u = addP(v, wx(w, r)), t = Math.atan2(u[1], u[0]); return Math.min(angleDiff(p, t), angleDiff(p, t + PI)) < 15 * DEG; }, hint: () => [note([-5.3, 0.3], 'max power', 15)] },
  ],
});

// @@MORE@@

/** Targeted hints pile up (each recognised mistake adds its note), so later notes step down the page. */
function spreadMis(d: ProbeDef<any, any>): ProbeDef<any, any> {
  const shift = (e: El, k: number): El => (e.k === 'text' && e.role === 'hint' ? { ...e, at: [e.at[0], e.at[1] - 0.5 * k] }
    : e.k === 'text3' && e.role === 'hint' ? { ...e, at: [e.at[0], e.at[1], e.at[2] - 0.4 * k] } : e);
  return { ...d, misconceptions: d.misconceptions?.map((m, k) => (k === 0 ? m : { ...m, hint: (i: unknown, p?: unknown) => m.hint(i, p).map((e) => shift(e, k)) })) };
}

export const probes = [
  s2tDrawV, s2tSlide, s2tScrewV,
  t2sAxis, t2sPitch, t2sSlide, t2sAxisPitch,
  jsPitch, jsUnit, jsTurn,
  apSame, apOnAxis, apOff,
  chCenter, chSlide, chInfinite, chScrew3, chRise,
  rpVel, rpCount, rpSketch, skewEntry, skewPick, skewArrow, skewProduct, skewWhy, wsDraw, wsPoint, wsStill, wbAircraft, wbPoint, wbFixed, avRotate, avHinge, avOrder,
  svTrans, svShape, svVector, svmOrigin, svmAny, svmMove, isTwo, isPitch, isWheel, bvLink, bvSlide, bvLen,
  adVbVs, adBlock, adPzero, aiVsVb, aiOrder, aiTwo, aiBlock, conjAxis, conjCoords, conjPitch, smVs, smVbAxis, smCoincide,
  svcDraw, svcSpin, svcZero, bvcDraw, bvcOrder, bvcZero, ffPick, ffDraw, ffSame, mtFrame, mtCoords, mtPitch, tcfVec, tcfPick, tcfOrder,
  tlvOne, tlvAxis, tlvBoth, viDraw, viPick, viAd, wrMoment, wrMove, wr6, wwPower, wwSketch, wwZero,
  // @@NAMES@@
].map(spreadMis);
void [hat, invSE3, applySE3, scramble, truthPoint, invApplyP, applyP, adP, g3, dot, P, mark];
